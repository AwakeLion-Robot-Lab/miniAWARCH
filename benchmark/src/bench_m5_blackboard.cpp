#include "mem_common.hpp"

#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iomanip>
#include <iostream>
#include <limits>
#include <malloc.h>
#include <memory>
#include <optional>
#include <pthread.h>
#include <signal.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>
#include <utility>
#include <vector>

#include "miniawarch/comm/blackboard.hpp"

using mar::comm::Blackboard;
using mar::osal::SHMOpenMode;

namespace {

constexpr std::size_t kM5ReadIters = 10'000U;
constexpr std::size_t kM5RecoveryCycles = 20U;
constexpr std::uint64_t kM5TimeoutNs = 15'000'000'000ULL;

struct alignas(64) Pod64 {
    std::uint64_t sequence { 0 };
    std::uint64_t timestamp_ns { 0 };
    std::array<std::uint8_t, 48> payload {};
};
static_assert(sizeof(Pod64) == 64U);

struct alignas(64) M5Coord {
    std::atomic<std::uint64_t> ready { 0 };
    std::atomic<std::uint64_t> start { 0 };
    std::atomic<std::uint64_t> stop { 0 };
    std::atomic<std::uint64_t> bench_done { 0 };
    std::atomic<std::uint64_t> p50_ns { 0 };
    std::atomic<std::uint64_t> p99_ns { 0 };
    std::atomic<std::uint64_t> p999_ns { 0 };
    std::atomic<std::uint64_t> max_ns { 0 };
    std::atomic<std::uint64_t> p99_first_ns { 0 };
    std::atomic<std::uint64_t> p99_last_ns { 0 };
};

struct PthreadKeyMeta {
    std::uint64_t key_hash { 0 };
    std::uint32_t value_bytes { 64 };
    std::uint32_t flags { 0 };
};

struct alignas(64) PthreadRegionHeader {
    std::uint32_t keys { 0 };
    std::uint32_t reserved { 0 };
    std::uint64_t value_offset { 0 };
    std::uint64_t metadata_offset { 0 };
    pthread_rwlock_t lock {};
};

std::uint64_t hashKey(std::string_view key) noexcept
{
    std::uint64_t h = 14695981039346656037ULL;
    for (const char ch: key)
    {
        h ^= static_cast<std::uint64_t>(static_cast<unsigned char>(ch));
        h *= 1099511628211ULL;
    }
    return h;
}

std::size_t pthreadRegionSize(std::size_t keys)
{
    constexpr std::size_t kHeaderAligned = (sizeof(PthreadRegionHeader) + 63U) & ~std::size_t(63U);
    constexpr std::size_t kPerKey = sizeof(Pod64) + sizeof(PthreadKeyMeta);
    const std::size_t max_keys =
        (std::numeric_limits<std::size_t>::max() - kHeaderAligned - 63U) / kPerKey;
    if (keys == 0U || keys > max_keys || keys > std::numeric_limits<std::uint32_t>::max())
    {
        throw std::runtime_error("pthread region key count out of range");
    }
    const std::size_t metadata_offset = kHeaderAligned + keys * sizeof(Pod64);
    return (metadata_offset + keys * sizeof(PthreadKeyMeta) + 63U) & ~std::size_t(63U);
}

class ScopedPthreadShm {
public:
    ScopedPthreadShm() = default;
    ScopedPthreadShm(const ScopedPthreadShm&) = delete;
    ScopedPthreadShm& operator=(const ScopedPthreadShm&) = delete;

    ScopedPthreadShm(ScopedPthreadShm&& other) noexcept
        : addr_(std::exchange(other.addr_, nullptr)),
          size_(std::exchange(other.size_, 0U)),
          name_(std::move(other.name_)),
          owner_(std::exchange(other.owner_, false)),
          lock_initialized_(std::exchange(other.lock_initialized_, false))
    {
    }

    ScopedPthreadShm& operator=(ScopedPthreadShm&& other) noexcept
    {
        if (this != &other)
        {
            reset();
            addr_ = std::exchange(other.addr_, nullptr);
            size_ = std::exchange(other.size_, 0U);
            name_ = std::move(other.name_);
            owner_ = std::exchange(other.owner_, false);
            lock_initialized_ = std::exchange(other.lock_initialized_, false);
        }
        return *this;
    }

    ~ScopedPthreadShm()
    {
        reset();
    }

    void reset() noexcept
    {
        if (addr_ != nullptr)
        {
            if (owner_ && lock_initialized_)
            {
                (void)::pthread_rwlock_destroy(&header()->lock);
                lock_initialized_ = false;
            }
            ::munmap(addr_, size_);
            addr_ = nullptr;
            size_ = 0U;
        }
        if (owner_ && !name_.empty())
        {
            ::shm_unlink(name_.c_str());
            owner_ = false;
        }
    }

    static ScopedPthreadShm create(const std::string& name, std::size_t keys)
    {
        const std::size_t region_size = pthreadRegionSize(keys);
        ::shm_unlink(name.c_str());
        const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        if (fd < 0)
        {
            throw std::runtime_error(
                "pthread shm_open create failed: " + std::string(std::strerror(errno))
            );
        }
        if (::ftruncate(fd, static_cast<off_t>(region_size)) != 0)
        {
            const int err = errno;
            ::close(fd);
            ::shm_unlink(name.c_str());
            throw std::runtime_error(
                "pthread ftruncate failed: " + std::string(std::strerror(err))
            );
        }
        void* addr = ::mmap(nullptr, region_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        const int mmap_err = errno;
        ::close(fd);
        if (addr == MAP_FAILED)
        {
            ::shm_unlink(name.c_str());
            throw std::runtime_error(
                "pthread mmap failed: " + std::string(std::strerror(mmap_err))
            );
        }
        std::memset(addr, 0, region_size);
        ScopedPthreadShm out(addr, region_size, name, true);
        auto* reg = out.header();
        reg->keys = static_cast<std::uint32_t>(keys);
        reg->value_offset = (sizeof(PthreadRegionHeader) + 63U) & ~std::size_t(63U);
        reg->metadata_offset = reg->value_offset + keys * sizeof(Pod64);
        bench::initProcessSharedRwLock(reg->lock);
        out.lock_initialized_ = true;
        auto* values = static_cast<std::uint8_t*>(addr) + reg->value_offset;
        auto* meta = reinterpret_cast<PthreadKeyMeta*>(
            static_cast<std::uint8_t*>(addr) + reg->metadata_offset
        );
        for (std::size_t i = 0U; i < keys; ++i)
        {
            Pod64 init {};
            init.sequence = i + 1U;
            std::memcpy(values + i * sizeof(Pod64), &init, sizeof(Pod64));
            meta[i].key_hash = hashKey("key" + std::to_string(i));
            meta[i].value_bytes = sizeof(Pod64);
        }
        return out;
    }

    static ScopedPthreadShm open(const std::string& name)
    {
        const int fd = ::shm_open(name.c_str(), O_RDWR, 0600);
        if (fd < 0)
        {
            throw std::runtime_error(
                "pthread reader shm_open failed: " + std::string(std::strerror(errno))
            );
        }
        struct stat st {};
        if (::fstat(fd, &st) != 0 || st.st_size < static_cast<off_t>(sizeof(PthreadRegionHeader)))
        {
            ::close(fd);
            throw std::runtime_error("pthread reader fstat failed or region too small");
        }
        const auto region_size = static_cast<std::size_t>(st.st_size);
        void* addr = ::mmap(nullptr, region_size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        const int mmap_err = errno;
        ::close(fd);
        if (addr == MAP_FAILED)
        {
            throw std::runtime_error(
                "pthread reader mmap failed: " + std::string(std::strerror(mmap_err))
            );
        }
        ScopedPthreadShm out(addr, region_size, name, false);
        const auto* reg = out.header();
        const std::size_t keys = reg->keys;
        if (keys == 0U || reg->value_offset < sizeof(PthreadRegionHeader)
            || reg->value_offset > region_size
            || keys > (region_size - reg->value_offset) / sizeof(Pod64)
            || reg->metadata_offset < sizeof(PthreadRegionHeader)
            || reg->metadata_offset > region_size
            || keys > (region_size - reg->metadata_offset) / sizeof(PthreadKeyMeta))
        {
            throw std::runtime_error("pthread reader header geometry out of bounds");
        }
        return out;
    }

    PthreadRegionHeader* header() const noexcept
    {
        return static_cast<PthreadRegionHeader*>(addr_);
    }

    std::size_t size() const noexcept
    {
        return size_;
    }

    bool readKey(std::uint64_t target_hash, Pod64& out) const
    {
        auto* reg = header();
        bench::rwLockRead(reg->lock);
        const auto* meta = reinterpret_cast<const PthreadKeyMeta*>(
            static_cast<const std::uint8_t*>(addr_) + reg->metadata_offset
        );
        const auto* values = static_cast<const std::uint8_t*>(addr_) + reg->value_offset;
        bool found = false;
        for (std::size_t i = 0U; i < reg->keys; ++i)
        {
            if (meta[i].key_hash == target_hash)
            {
                std::memcpy(&out, values + i * sizeof(Pod64), sizeof(Pod64));
                found = true;
                break;
            }
        }
        bench::rwUnlock(reg->lock);
        return found;
    }

private:
    ScopedPthreadShm(void* addr, std::size_t size, std::string name, bool owner) noexcept
        : addr_(addr), size_(size), name_(std::move(name)), owner_(owner)
    {
    }

    void* addr_ { nullptr };
    std::size_t size_ { 0 };
    std::string name_;
    bool owner_ { false };
    bool lock_initialized_ { false };
};

template<typename ReadFn>
void runReaderLoop(
    const std::string& coord_path,
    bool measure,
    const char* err_msg,
    ReadFn&& read_fn
)
{
    auto cm = bench::mem::CoordMapping<M5Coord>::open(coord_path);
    auto* c = cm.get();
    bench::mem::LatencyRecorder recorder(kM5ReadIters, 2000U);
    c->ready.fetch_add(1U, std::memory_order_release);
    bench::mem::waitForStart(c->start, c->stop, false);
    if (measure && c->stop.load(std::memory_order_acquire) == 0U)
    {
        volatile std::uint64_t sink = 0U;
        Pod64 out {};
        for (std::size_t i = 0U; i < kM5ReadIters; ++i)
        {
            const auto start = bench::nowNs();
            const bool ok = read_fn(out);
            const auto end = bench::nowNs();
            if (!ok)
            {
                throw std::runtime_error(err_msg);
            }
            sink = out.sequence;
            recorder.record(end >= start ? end - start : 0ULL);
        }
        (void)sink;
        const auto s = recorder.summarize();
        c->p50_ns.store(s.p50_ns, std::memory_order_release);
        c->p99_ns.store(s.p99_ns, std::memory_order_release);
        c->p999_ns.store(s.p999_ns, std::memory_order_release);
        c->max_ns.store(s.max_ns, std::memory_order_release);
        c->p99_first_ns.store(s.p99_first_ns, std::memory_order_release);
        c->p99_last_ns.store(s.p99_last_ns, std::memory_order_release);
        c->bench_done.store(1U, std::memory_order_release);
    }
    Pod64 scratch {};
    while (c->stop.load(std::memory_order_acquire) == 0U)
    {
        (void)read_fn(scratch);
        ::usleep(500);
    }
}

void runMiniReader(const std::string& name, const std::string& coord_path, bool measure)
{
    Blackboard board(name, SHMOpenMode::OpenExisting);
    runReaderLoop(coord_path, measure, "miniAWARCH Blackboard get failed", [&](Pod64& out) {
        const auto got = board.get<Pod64>("key0");
        if (!got.has_value())
        {
            return false;
        }
        out = *got;
        return true;
    });
}

void runPthreadReader(const std::string& name, const std::string& coord_path, bool measure)
{
    auto shm = ScopedPthreadShm::open(name);
    const std::uint64_t key0_hash = hashKey("key0");
    runReaderLoop(coord_path, measure, "pthread_rwlock_shm key0 lookup failed", [&](Pod64& out) {
        return shm.readKey(key0_hash, out);
    });
}

int runM5bChild(int argc, char** argv)
{
    const std::string action = bench::mem::argString(argc, argv, "--m5b-child");
    if (action != "kill" && action != "replace")
    {
        throw std::runtime_error("unknown M5b child action: " + action);
    }
    const std::string name = bench::mem::argString(argc, argv, "--name");
    const std::uint64_t seq = bench::mem::argU64(argc, argv, "--seq", 0U);
    Blackboard writer(name, SHMOpenMode::OpenExisting);
    Pod64 value {};
    value.sequence = seq;
    value.timestamp_ns = bench::nowNs();
    writer.set("key0", value);
    if (action == "kill")
    {
        ::raise(SIGKILL);
    }
    return 0;
}

void printHeader()
{
    std::cout << "subscenario,transport,keys,procs,agg_pss_kb,pss_anon_kb,pss_file_kb,pss_shmem_kb,"
                 "agg_uss_kb,agg_rss_kb,agg_vmhwm_kb,shm_bytes,iceoryx2_root_bytes,shm_residual_bytes,"
                 "open_fds,hot_uordblks_delta_b,sigkill_recovery_ok,p50_ns,p99_ns,status,note\n";
}

void runM5a(
    const std::string& exe,
    const std::string& transport,
    std::size_t keys,
    std::size_t procs,
    bool handshake
)
{
    if (procs < 2U || keys == 0U)
    {
        throw std::runtime_error("M5a requires procs >= 2 and keys >= 1");
    }
    const std::vector<std::string_view> prefixes { "aw_bb_", "bench_m5_" };
    const auto before_shm = bench::mem::listShmFiles(prefixes);
    const std::string coord_path =
        bench::scratchDir() + "/coord/coord_m5a_" + std::to_string(::getpid()) + ".bin";
    auto cm = bench::mem::CoordMapping<M5Coord>::create(coord_path);
    auto* c = cm.get();

    std::uint64_t shm_bytes_live = 0U;
    std::uint64_t p50 = 0U;
    std::uint64_t p99 = 0U;
    std::uint64_t p999 = 0U;
    std::uint64_t max_ns = 0U;
    std::uint64_t p99_first = 0U;
    std::uint64_t p99_last = 0U;
    bool clean = false;

    {
        std::unique_ptr<Blackboard> mini_board;
        std::optional<ScopedPthreadShm> pthread_shm;
        std::string segment_name;
        if (transport == "miniAWARCH_blackboard")
        {
            segment_name = "bench/m5_" + std::to_string(::getpid()) + "_" + std::to_string(keys)
                + "_" + std::to_string(procs);
            mini_board = std::make_unique<Blackboard>(segment_name);
            Pod64 initial {};
            for (std::size_t i = 0U; i < keys; ++i)
            {
                initial.sequence = i + 1U;
                mini_board->add("key" + std::to_string(i), initial);
            }
            mini_board->create();
        }
        else if (transport == "pthread_rwlock_shm")
        {
            segment_name = "/bench_m5_rw_" + std::to_string(::getpid());
            pthread_shm.emplace(ScopedPthreadShm::create(segment_name, keys));
        }
        else
        {
            throw std::runtime_error("unknown M5a transport: " + transport);
        }

        bench::ChildReaper reaper(&c->stop);

        const auto disc_start = bench::nowNs();
        for (std::size_t i = 1U; i < procs; ++i)
        {
            reaper.add(bench::spawnSelf(
                exe,
                {
                    "--reader",
                    transport,
                    segment_name,
                    coord_path,
                    i == 1U ? "measure" : "idle",
                }
            ));
        }
        if (!bench::mem::waitAtomicGe(
                c->ready,
                procs - 1U,
                kM5TimeoutNs,
                &c->stop,
                &reaper,
                "m5a_reader_ready"
            ))
        {
            throw std::runtime_error("M5a reader startup timeout");
        }
        const double disc_ms = static_cast<double>(bench::nowNs() - disc_start) / 1e6;

        std::vector<pid_t> all_pids { ::getpid() };
        all_pids.insert(all_pids.end(), reaper.pids().begin(), reaper.pids().end());
        if (handshake)
        {
            std::cout << "CASE_READY pidlist=" << bench::mem::formatPidList(all_pids)
                      << " discovery_ms=" << std::fixed << std::setprecision(3) << disc_ms
                      << std::endl;
            bench::mem::expectHandshakeCommand("GO");
            std::cout << "CASE_ACTIVE" << std::endl;
        }
        c->start.store(1U, std::memory_order_release);
        if (!bench::mem::waitAtomicGe(
                c->bench_done,
                1U,
                kM5TimeoutNs,
                &c->stop,
                &reaper,
                "m5a_reader_measure"
            ))
        {
            throw std::runtime_error("M5a reader measurement timeout");
        }

        const auto owned = bench::mem::diffShmFiles(before_shm, bench::mem::listShmFiles(prefixes));
        shm_bytes_live =
            pthread_shm.has_value() ? pthread_shm->size() : bench::mem::sumShmBytes(owned);

        if (handshake)
        {
            std::cout << "CASE_STEADY_END pidlist=" << bench::mem::formatPidList(all_pids)
                      << std::endl;
            bench::mem::expectHandshakeCommand("STOP");
        }
        clean = reaper.reapGraceful();
        p50 = c->p50_ns.load(std::memory_order_acquire);
        p99 = c->p99_ns.load(std::memory_order_acquire);
        p999 = c->p999_ns.load(std::memory_order_acquire);
        max_ns = c->max_ns.load(std::memory_order_acquire);
        p99_first = c->p99_first_ns.load(std::memory_order_acquire);
        p99_last = c->p99_last_ns.load(std::memory_order_acquire);
    }

    const auto residual = bench::mem::diffShmFiles(before_shm, bench::mem::listShmFiles(prefixes));
    const auto residual_bytes = bench::mem::sumShmBytes(residual);
    const char* note = transport == "pthread_rwlock_shm" ? "dynamic_region" : "steady_reader";
    std::cout << "M5a," << transport << ',' << keys << ',' << procs << ",0,0,0,0,0,0,0,"
              << shm_bytes_live << ",0," << residual_bytes << ",0,0,0," << p50 << ',' << p99 << ','
              << (clean && residual.empty() ? "PASS" : "FAILED") << ',' << note << '\n'
              << std::flush;
    if (handshake)
    {
        std::cout << "CASE_DONE nodes_up=" << procs << " sent=" << kM5ReadIters
                  << " received=" << kM5ReadIters << " dropped=0 missed=0 missed_ticks=0"
                  << " p50_ns=" << p50 << " p99_ns=" << p99 << " p999_ns=" << p999
                  << " max_ns=" << max_ns << " p99_first_ns=" << p99_first
                  << " p99_last_ns=" << p99_last << std::endl;
    }
    if (!clean || !residual.empty())
    {
        throw std::runtime_error("M5a teardown or residual SHM check failed");
    }
}

void runM5b(const std::string& exe, bool handshake)
{
    const std::vector<std::string_view> prefixes { "aw_bb_" };
    const auto before_shm = bench::mem::listShmFiles(prefixes);
    const std::string name = "bench/m5b_" + std::to_string(::getpid());
    std::uint64_t heap_delta = 0U;
    std::uint64_t cycles_ok = 0U;
    std::uint64_t shm_bytes_live = 0U;
    bench::mem::LatencyRecorder recovery_lat(kM5RecoveryCycles, kM5RecoveryCycles);

    {
        Blackboard board(name);
        Pod64 initial {};
        board.add("key0", initial).create();
        bench::ChildReaper reaper;
        if (handshake)
        {
            std::cout << "CASE_READY pidlist=" << ::getpid() << " discovery_ms=0" << std::endl;
            bench::mem::expectHandshakeCommand("GO");
            std::cout << "CASE_ACTIVE" << std::endl;
        }
        const auto before_heap = mallinfo2().uordblks;
        for (std::size_t i = 0U; i < 100'000U; ++i)
        {
            initial.sequence = i + 1U;
            board.set("key0", initial);
            if (!board.get<Pod64>("key0").has_value())
            {
                throw std::runtime_error("M5b hot-loop get failed");
            }
        }
        const auto after_heap = mallinfo2().uordblks;
        heap_delta = after_heap >= before_heap ? after_heap - before_heap : 0U;
        board.releaseWrite("key0");

        for (std::size_t cycle = 0U; cycle < kM5RecoveryCycles; ++cycle)
        {
            const pid_t victim = bench::spawnSelf(
                exe,
                { "--m5b-child", "kill", "--name", name, "--seq", std::to_string(cycle + 1U) }
            );
            reaper.add(victim);
            int status = 0;
            (void)bench::waitPidRetry(victim, status);
            reaper.remove(victim);
            if (!WIFSIGNALED(status) || WTERMSIG(status) != SIGKILL)
            {
                throw std::runtime_error("M5b victim did not terminate via SIGKILL");
            }
            const auto t0 = bench::nowNs();
            const std::uint64_t expected_seq = cycle + 101U;
            const pid_t replacement = bench::spawnSelf(
                exe,
                { "--m5b-child", "replace", "--name", name, "--seq", std::to_string(expected_seq) }
            );
            reaper.add(replacement);
            reaper.waitAllOrThrow("M5b replacement writer");
            const auto got = board.get<Pod64>("key0");
            const auto t1 = bench::nowNs();
            if (!got.has_value() || got->sequence != expected_seq)
            {
                throw std::runtime_error("M5b parent readback mismatch after OFD recovery");
            }
            recovery_lat.record(t1 >= t0 ? t1 - t0 : 0ULL);
            ++cycles_ok;
        }

        const auto owned = bench::mem::diffShmFiles(before_shm, bench::mem::listShmFiles(prefixes));
        shm_bytes_live = bench::mem::sumShmBytes(owned);

        if (handshake)
        {
            std::cout << "CASE_STEADY_END pidlist=" << ::getpid() << std::endl;
            bench::mem::expectHandshakeCommand("STOP");
        }
    }

    const auto residual = bench::mem::diffShmFiles(before_shm, bench::mem::listShmFiles(prefixes));
    const auto summary = recovery_lat.summarize();
    const std::uint64_t recovery_ok = cycles_ok == kM5RecoveryCycles ? 1U : 0U;
    const std::string status = recovery_ok == 1U && residual.empty() ? "PASS" : "FAILED";
    const std::string note = "cycles=" + std::to_string(cycles_ok)
        + ";residual_files=" + std::to_string(residual.size());
    std::cout << "M5b,miniAWARCH_blackboard,1," << kM5RecoveryCycles << ",0,0,0,0,0,0,0,"
              << shm_bytes_live << ",0," << bench::mem::sumShmBytes(residual) << ",0,"
              << heap_delta << ',' << recovery_ok << ',' << summary.p50_ns << ','
              << summary.p99_ns << ',' << status << ',' << note << '\n'
              << std::flush;
    if (handshake)
    {
        std::cout << "CASE_DONE nodes_up=1 sent=" << kM5RecoveryCycles
                  << " received=" << cycles_ok << " dropped=0 missed=0 missed_ticks=0"
                  << " p50_ns=" << summary.p50_ns << " p99_ns=" << summary.p99_ns
                  << " p999_ns=" << summary.p999_ns << " max_ns=" << summary.max_ns
                  << " p99_first_ns=" << summary.p99_first_ns
                  << " p99_last_ns=" << summary.p99_last_ns << std::endl;
    }
    if (recovery_ok == 0U || !residual.empty())
    {
        throw std::runtime_error("M5b recovery or cleanup failed");
    }
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (bench::mem::hasArg(argc, argv, "--m5b-child"))
        {
            return runM5bChild(argc, argv);
        }
        if (argc >= 6 && std::string_view(argv[1]) == "--reader")
        {
            const std::string transport = argv[2];
            const std::string name = argv[3];
            const std::string coord_path = argv[4];
            const bool measure = std::string_view(argv[5]) == "measure";
            if (transport == "miniAWARCH_blackboard")
            {
                runMiniReader(name, coord_path, measure);
            }
            else if (transport == "pthread_rwlock_shm")
            {
                runPthreadReader(name, coord_path, measure);
            }
            else
            {
                throw std::runtime_error("unknown reader transport: " + transport);
            }
            return 0;
        }
        printHeader();
        const std::string mode = bench::mem::argString(argc, argv, "--mode", "m5a");
        const bool handshake = bench::mem::hasArg(argc, argv, "--handshake");
        if (mode == "m5b")
        {
            runM5b(argv[0], handshake);
            return 0;
        }
        if (mode != "m5a")
        {
            throw std::runtime_error("unknown M5 mode: " + mode);
        }
        const auto keys = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--keys", 16U));
        const auto procs = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--procs", 2U));
        const std::string transport =
            bench::mem::argString(argc, argv, "--transport", "miniAWARCH_blackboard");
        runM5a(argv[0], transport, keys, procs, handshake);
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "bench_m5_error=" << error.what() << '\n';
        return 1;
    }
    catch (...)
    {
        std::cerr << "bench_m5_error=unknown exception\n";
        return 1;
    }
}
