#include "common.hpp"

#include <atomic>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <pthread.h>
#include <string>
#include <sys/mman.h>
#include <tuple>
#include <unistd.h>
#include <vector>

#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/osal/time.hpp"

using miniawarch::comm::Blackboard;
using miniawarch::comm::BlackboardOption;
using miniawarch::osal::MonotonicTimePoint;
using miniawarch::osal::PeriodicTimer;

namespace {

using Pod64 = bench::PodPayload<64U>;

struct alignas(64) WriterCtrl {
    alignas(64) std::atomic<std::uint64_t> ready { 0 };
    alignas(64) std::atomic<std::uint64_t> stop { 0 };
    alignas(64) std::atomic<std::uint64_t> writes { 0 };
};

// ============================================================================
// Baseline: PTHREAD_PROCESS_SHARED pthread_rwlock_t + /dev/shm KV store
// ============================================================================
struct alignas(64) RwLockKvEntry {
    char key[64];
    Pod64 val;
    bool used;
};

struct alignas(64) RwLockKvShm {
    pthread_rwlock_t lock;
    std::uint32_t count;
    RwLockKvEntry entries[64];
};

void rwKvInit(RwLockKvShm* shm)
{
    std::memset(static_cast<void*>(shm), 0, sizeof(RwLockKvShm));
    pthread_rwlockattr_t attr;
    if (::pthread_rwlockattr_init(&attr) != 0)
    {
        throw std::runtime_error("pthread_rwlockattr_init failed");
    }
    if (::pthread_rwlockattr_setpshared(&attr, PTHREAD_PROCESS_SHARED) != 0)
    {
        ::pthread_rwlockattr_destroy(&attr);
        throw std::runtime_error("pthread_rwlockattr_setpshared failed");
    }
    if (::pthread_rwlock_init(&shm->lock, &attr) != 0)
    {
        ::pthread_rwlockattr_destroy(&attr);
        throw std::runtime_error("pthread_rwlock_init failed");
    }
    ::pthread_rwlockattr_destroy(&attr);
}

void rwKvSet(RwLockKvShm* shm, std::string_view key, const Pod64& val)
{
    ::pthread_rwlock_wrlock(&shm->lock);
    for (std::uint32_t i = 0; i < shm->count; ++i)
    {
        if (shm->entries[i].used && std::string_view(shm->entries[i].key) == key)
        {
            shm->entries[i].val = val;
            ::pthread_rwlock_unlock(&shm->lock);
            return;
        }
    }
    if (shm->count < 64U)
    {
        auto& e = shm->entries[shm->count++];
        std::memset(e.key, 0, sizeof(e.key));
        std::memcpy(e.key, key.data(), std::min(key.size(), sizeof(e.key) - 1U));
        e.val = val;
        e.used = true;
    }
    ::pthread_rwlock_unlock(&shm->lock);
}

bool rwKvGet(RwLockKvShm* shm, std::string_view key, Pod64& out)
{
    ::pthread_rwlock_rdlock(&shm->lock);
    for (std::uint32_t i = 0; i < shm->count; ++i)
    {
        if (shm->entries[i].used && std::string_view(shm->entries[i].key) == key)
        {
            out = shm->entries[i].val;
            ::pthread_rwlock_unlock(&shm->lock);
            return true;
        }
    }
    ::pthread_rwlock_unlock(&shm->lock);
    return false;
}

void runBbWriterWorker(const std::string& bb_name, const std::string& ctrl_name, double freq_hz)
{
    bench::pinToCore(1);
    BlackboardOption opt {};
    opt.open_mode = miniawarch::osal::SHMOpenMode::OpenExisting;
    Blackboard bb = Blackboard::create(bb_name, opt);

    int fd = ::shm_open(ctrl_name.c_str(), O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("S5 bb writer ctrl shm_open failed");
    }
    void* mem = ::mmap(nullptr, sizeof(WriterCtrl), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    auto* ctrl = reinterpret_cast<WriterCtrl*>(mem);

    Pod64 val {};
    std::uint64_t seq = 1;
    ctrl->ready.store(1ULL, std::memory_order_release);

    if (freq_hz <= 0.0)
    {
        while (ctrl->stop.load(std::memory_order_acquire) == 0ULL)
        {
            val.seq = seq++;
            val.send_ns = bench::nowNs();
            bb.set<Pod64>("state/pose", val);
            ctrl->writes.fetch_add(1ULL, std::memory_order_relaxed);
        }
    }
    else
    {
        PeriodicTimer timer = PeriodicTimer::fromFrequency(freq_hz);
        while (ctrl->stop.load(std::memory_order_acquire) == 0ULL)
        {
            (void)timer.wait();
            val.seq = seq++;
            val.send_ns = bench::nowNs();
            bb.set<Pod64>("state/pose", val);
            ctrl->writes.fetch_add(1ULL, std::memory_order_relaxed);
        }
    }

    ::munmap(mem, sizeof(WriterCtrl));
}

void runRwWriterWorker(const std::string& kv_name, const std::string& ctrl_name, double freq_hz)
{
    bench::pinToCore(1);
    int kfd = ::shm_open(kv_name.c_str(), O_RDWR, 0600);
    if (kfd < 0)
    {
        throw std::runtime_error("S5 rw writer kv shm_open failed");
    }
    void* kmem = ::mmap(nullptr, sizeof(RwLockKvShm), PROT_READ | PROT_WRITE, MAP_SHARED, kfd, 0);
    ::close(kfd);
    auto* kv = reinterpret_cast<RwLockKvShm*>(kmem);

    int cfd = ::shm_open(ctrl_name.c_str(), O_RDWR, 0600);
    if (cfd < 0)
    {
        throw std::runtime_error("S5 rw writer ctrl shm_open failed");
    }
    void* cmem = ::mmap(nullptr, sizeof(WriterCtrl), PROT_READ | PROT_WRITE, MAP_SHARED, cfd, 0);
    ::close(cfd);
    auto* ctrl = reinterpret_cast<WriterCtrl*>(cmem);

    Pod64 val {};
    std::uint64_t seq = 1;
    ctrl->ready.store(1ULL, std::memory_order_release);

    if (freq_hz <= 0.0)
    {
        while (ctrl->stop.load(std::memory_order_acquire) == 0ULL)
        {
            val.seq = seq++;
            val.send_ns = bench::nowNs();
            rwKvSet(kv, "state/pose", val);
            ctrl->writes.fetch_add(1ULL, std::memory_order_relaxed);
        }
    }
    else
    {
        PeriodicTimer timer = PeriodicTimer::fromFrequency(freq_hz);
        while (ctrl->stop.load(std::memory_order_acquire) == 0ULL)
        {
            (void)timer.wait();
            val.seq = seq++;
            val.send_ns = bench::nowNs();
            rwKvSet(kv, "state/pose", val);
            ctrl->writes.fetch_add(1ULL, std::memory_order_relaxed);
        }
    }

    ::munmap(cmem, sizeof(WriterCtrl));
    ::munmap(kmem, sizeof(RwLockKvShm));
}

void runMiniAwarchBlackboardSuite(const std::string& exe_path, const std::string& pid_str)
{
    constexpr std::size_t kWarmup = 10000U;
    constexpr std::size_t kIters = 500000U;

    bench::pinToCore(0);
    const std::string root_name = "bench/s5_root_" + pid_str;
    Blackboard root = Blackboard::create(root_name);
    Pod64 val {};
    val.seq = 42ULL;
    root.set<Pod64>("state/pose", val);

    // 1. Uncontended get<T>() (default clock_gettime inside get)
    {
        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, kIters);
        volatile std::uint64_t sink = 0;
        std::uint64_t t_start = 0;
        bench::RusageSnap ru_start {};
        for (std::size_t i = 0; i < kWarmup + kIters; ++i)
        {
            if (i == kWarmup)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            const std::uint64_t t0 = bench::nowNs();
            auto res = root.get<Pod64>("state/pose");
            const std::uint64_t t1 = bench::nowNs();
            if (!res.has_value())
            {
                throw std::runtime_error("S5 uncontended get returned nullopt");
            }
            sink += res->seq;
            if (i >= kWarmup) samples.push_back(t1 - t0);
        }
        const std::uint64_t elapsed = bench::nowNs() - t_start;
        const auto ru = bench::diffRusage(ru_start, bench::readRusage());
        (void)sink;

        bench::CsvRow row {};
        row.scenario = "S5_Blackboard";
        row.transport = "miniAWARCH_Blackboard";
        row.mode = "get_uncontended";
        row.payload_bytes = sizeof(Pod64);
        row.stats = bench::computeStats(samples, elapsed);
        row.sub_ru = ru;
        row.backend_note = "seqlock_default_now";
        bench::printCsvRow(row);
    }

    // 2. Uncontended get<T>(key, cached_now)
    {
        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, kIters);
        volatile std::uint64_t sink = 0;
        std::uint64_t t_start = 0;
        bench::RusageSnap ru_start {};
        const MonotonicTimePoint tick_now = MonotonicTimePoint::now();
        for (std::size_t i = 0; i < kWarmup + kIters; ++i)
        {
            if (i == kWarmup)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            const std::uint64_t t0 = bench::nowNs();
            auto res = root.get<Pod64>("state/pose", tick_now);
            const std::uint64_t t1 = bench::nowNs();
            if (!res.has_value())
            {
                throw std::runtime_error("S5 cached_now get returned nullopt");
            }
            sink += res->seq;
            if (i >= kWarmup) samples.push_back(t1 - t0);
        }
        const std::uint64_t elapsed = bench::nowNs() - t_start;
        const auto ru = bench::diffRusage(ru_start, bench::readRusage());
        (void)sink;

        bench::CsvRow row {};
        row.scenario = "S5_Blackboard";
        row.transport = "miniAWARCH_Blackboard";
        row.mode = "get_uncontended_cached_now";
        row.payload_bytes = sizeof(Pod64);
        row.stats = bench::computeStats(samples, elapsed);
        row.sub_ru = ru;
        row.backend_note = "seqlock_cached_now";
        bench::printCsvRow(row);
    }

    // 3. set<T>() overwrite latency (includes crash-safe F_OFD_SETLKW)
    {
        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, kIters);
        std::uint64_t t_start = 0;
        bench::RusageSnap ru_start {};
        for (std::size_t i = 0; i < kWarmup + kIters; ++i)
        {
            if (i == kWarmup)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            val.seq = i;
            const std::uint64_t t0 = bench::nowNs();
            root.set<Pod64>("state/pose", val);
            const std::uint64_t t1 = bench::nowNs();
            if (i >= kWarmup) samples.push_back(t1 - t0);
        }
        const std::uint64_t elapsed = bench::nowNs() - t_start;
        const auto ru = bench::diffRusage(ru_start, bench::readRusage());

        bench::CsvRow row {};
        row.scenario = "S5_Blackboard";
        row.transport = "miniAWARCH_Blackboard";
        row.mode = "set_overwrite";
        row.payload_bytes = sizeof(Pod64);
        row.stats = bench::computeStats(samples, elapsed);
        row.pub_ru = ru;
        row.backend_note = "seqlock_ofd_lock";
        bench::printCsvRow(row);
    }

    // 4 & 5. 4-level parent alias chain get<T>() (default now and cached_now)
    {
        Blackboard l1 = Blackboard::create("bench/s5_l1_" + pid_str, root_name);
        l1.set<Pod64>("state/pose", "alias_l1", val);
        Blackboard l2 = Blackboard::create("bench/s5_l2_" + pid_str, "bench/s5_l1_" + pid_str);
        l2.set<Pod64>("alias_l1", "alias_l2", val);
        Blackboard l3 = Blackboard::create("bench/s5_l3_" + pid_str, "bench/s5_l2_" + pid_str);
        l3.set<Pod64>("alias_l2", "alias_l3", val);
        Blackboard l4 = Blackboard::create("bench/s5_l4_" + pid_str, "bench/s5_l3_" + pid_str);
        l4.set<Pod64>("alias_l3", "alias_l4", val);

        for (bool use_cached_now: { false, true })
        {
            std::vector<std::uint64_t> samples;
            bench::preTouchSamples(samples, kIters);
            volatile std::uint64_t sink = 0;
            std::uint64_t t_start = 0;
            bench::RusageSnap ru_start {};
            const MonotonicTimePoint tick_now = MonotonicTimePoint::now();
            for (std::size_t i = 0; i < kWarmup + kIters; ++i)
            {
                if (i == kWarmup)
                {
                    ru_start = bench::readRusage();
                    t_start = bench::nowNs();
                }
                const std::uint64_t t0 = bench::nowNs();
                auto res = use_cached_now
                    ? l4.get<Pod64>("alias_l4", tick_now)
                    : l4.get<Pod64>("alias_l4");
                const std::uint64_t t1 = bench::nowNs();
                if (!res.has_value())
                {
                    throw std::runtime_error("S5 4-level alias get returned nullopt");
                }
                sink += res->seq;
                if (i >= kWarmup) samples.push_back(t1 - t0);
            }
            const std::uint64_t elapsed = bench::nowNs() - t_start;
            const auto ru = bench::diffRusage(ru_start, bench::readRusage());
            (void)sink;

            bench::CsvRow row {};
            row.scenario = "S5_Blackboard";
            row.transport = "miniAWARCH_Blackboard";
            row.mode = use_cached_now ? "get_4level_alias_cached_now" : "get_4level_alias";
            row.payload_bytes = sizeof(Pod64);
            row.stats = bench::computeStats(samples, elapsed);
            row.sub_ru = ru;
            row.backend_note = use_cached_now ? "alias_4hop_cached_now" : "alias_4hop_default_now";
            bench::printCsvRow(row);
        }
    }

    // 6 & 7. Contended get<T>() under 10 kHz writer and saturated busy writer
    for (const auto& [label, freq_arg, reads]: std::vector<std::tuple<std::string, std::string, std::size_t>> {
             { "get_contended_10kHz_writer", "10000", 500000U },
             { "get_contended_busy_writer", "0", 200000U },
         })
    {
        const std::string ctrl_name = "/bench_s5_bbctrl_" + pid_str + "_" + freq_arg;
        ::shm_unlink(ctrl_name.c_str());
        int cfd = ::shm_open(ctrl_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        if (cfd < 0 || ::ftruncate(cfd, sizeof(WriterCtrl)) != 0)
        {
            throw std::runtime_error("S5 ctrl shm setup failed");
        }
        void* cmem = ::mmap(nullptr, sizeof(WriterCtrl), PROT_READ | PROT_WRITE, MAP_SHARED, cfd, 0);
        ::close(cfd);
        auto* ctrl = new (cmem) WriterCtrl();

        pid_t writer = bench::spawnSelf(
            exe_path,
            { "--bb-writer", root_name, ctrl_name, freq_arg }
        );
        while (ctrl->ready.load(std::memory_order_acquire) == 0ULL)
        {
            ::usleep(500);
        }

        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, reads);
        std::uint64_t nullopt_count = 0;
        std::uint64_t ok_count = 0;
        volatile std::uint64_t sink = 0;
        std::uint64_t t_start = 0;
        bench::RusageSnap ru_start {};
        for (std::size_t i = 0; i < kWarmup + reads; ++i)
        {
            if (i == kWarmup)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            const std::uint64_t t0 = bench::nowNs();
            auto res = root.get<Pod64>("state/pose");
            const std::uint64_t t1 = bench::nowNs();
            if (res.has_value())
            {
                sink += res->seq;
                if (i >= kWarmup) ++ok_count;
            }
            else if (i >= kWarmup)
            {
                ++nullopt_count;
            }
            if (i >= kWarmup) samples.push_back(t1 - t0);
        }
        const std::uint64_t elapsed = bench::nowNs() - t_start;
        const auto ru = bench::diffRusage(ru_start, bench::readRusage());
        (void)sink;

        ctrl->stop.store(1ULL, std::memory_order_release);
        bench::waitChildOrThrow(writer, "s5_bb_writer");
        const std::uint64_t total_writes = ctrl->writes.load(std::memory_order_acquire);

        ::munmap(cmem, sizeof(WriterCtrl));
        ::shm_unlink(ctrl_name.c_str());

        if (ok_count == 0ULL)
        {
            throw std::runtime_error("S5 contended Blackboard had zero successful reads");
        }

        bench::CsvRow row {};
        row.scenario = "S5_Blackboard";
        row.transport = "miniAWARCH_Blackboard";
        row.mode = label;
        row.payload_bytes = sizeof(Pod64);
        row.stats = bench::computeStats(samples, elapsed);
        row.missed = nullopt_count;
        row.sub_ru = ru;
        row.backend_note = "writes=" + std::to_string(total_writes);
        bench::printCsvRow(row);
    }
}

void runPthreadRwlockSuite(const std::string& exe_path, const std::string& pid_str)
{
    constexpr std::size_t kWarmup = 10000U;
    constexpr std::size_t kIters = 500000U;

    bench::pinToCore(0);
    const std::string kv_name = "/bench_s5_rwkv_" + pid_str;
    ::shm_unlink(kv_name.c_str());
    int kfd = ::shm_open(kv_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (kfd < 0 || ::ftruncate(kfd, sizeof(RwLockKvShm)) != 0)
    {
        throw std::runtime_error("S5 rwkv shm setup failed");
    }
    void* kmem = ::mmap(nullptr, sizeof(RwLockKvShm), PROT_READ | PROT_WRITE, MAP_SHARED, kfd, 0);
    ::close(kfd);
    auto* kv = reinterpret_cast<RwLockKvShm*>(kmem);
    rwKvInit(kv);

    Pod64 val {};
    val.seq = 42ULL;
    rwKvSet(kv, "state/pose", val);

    // 1. Uncontended rdlock get
    {
        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, kIters);
        Pod64 out {};
        volatile std::uint64_t sink = 0;
        std::uint64_t t_start = 0;
        bench::RusageSnap ru_start {};
        for (std::size_t i = 0; i < kWarmup + kIters; ++i)
        {
            if (i == kWarmup)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            const std::uint64_t t0 = bench::nowNs();
            bool ok = rwKvGet(kv, "state/pose", out);
            const std::uint64_t t1 = bench::nowNs();
            if (!ok) throw std::runtime_error("rwKvGet failed");
            sink += out.seq;
            if (i >= kWarmup) samples.push_back(t1 - t0);
        }
        const std::uint64_t elapsed = bench::nowNs() - t_start;
        const auto ru = bench::diffRusage(ru_start, bench::readRusage());
        (void)sink;

        bench::CsvRow row {};
        row.scenario = "S5_Blackboard";
        row.transport = "pthread_rwlock_shm";
        row.mode = "get_uncontended";
        row.payload_bytes = sizeof(Pod64);
        row.stats = bench::computeStats(samples, elapsed);
        row.sub_ru = ru;
        row.backend_note = "pshared_rwlock";
        bench::printCsvRow(row);
    }

    // 2. wrlock overwrite
    {
        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, kIters);
        std::uint64_t t_start = 0;
        bench::RusageSnap ru_start {};
        for (std::size_t i = 0; i < kWarmup + kIters; ++i)
        {
            if (i == kWarmup)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            val.seq = i;
            const std::uint64_t t0 = bench::nowNs();
            rwKvSet(kv, "state/pose", val);
            const std::uint64_t t1 = bench::nowNs();
            if (i >= kWarmup) samples.push_back(t1 - t0);
        }
        const std::uint64_t elapsed = bench::nowNs() - t_start;
        const auto ru = bench::diffRusage(ru_start, bench::readRusage());

        bench::CsvRow row {};
        row.scenario = "S5_Blackboard";
        row.transport = "pthread_rwlock_shm";
        row.mode = "set_overwrite";
        row.payload_bytes = sizeof(Pod64);
        row.stats = bench::computeStats(samples, elapsed);
        row.pub_ru = ru;
        row.backend_note = "pshared_rwlock";
        bench::printCsvRow(row);
    }

    // 3 & 4. Contended rdlock get under 10 kHz writer and saturated busy writer
    for (const auto& [label, freq_arg, reads]: std::vector<std::tuple<std::string, std::string, std::size_t>> {
             { "get_contended_10kHz_writer", "10000", 500000U },
             { "get_contended_busy_writer", "0", 200000U },
         })
    {
        const std::string ctrl_name = "/bench_s5_rwctrl_" + pid_str + "_" + freq_arg;
        ::shm_unlink(ctrl_name.c_str());
        int cfd = ::shm_open(ctrl_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        if (cfd < 0 || ::ftruncate(cfd, sizeof(WriterCtrl)) != 0)
        {
            throw std::runtime_error("S5 rwctrl shm setup failed");
        }
        void* cmem = ::mmap(nullptr, sizeof(WriterCtrl), PROT_READ | PROT_WRITE, MAP_SHARED, cfd, 0);
        ::close(cfd);
        auto* ctrl = new (cmem) WriterCtrl();

        pid_t writer = bench::spawnSelf(
            exe_path,
            { "--rw-writer", kv_name, ctrl_name, freq_arg }
        );
        while (ctrl->ready.load(std::memory_order_acquire) == 0ULL)
        {
            ::usleep(500);
        }

        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, reads);
        Pod64 out {};
        volatile std::uint64_t sink = 0;
        std::uint64_t t_start = 0;
        bench::RusageSnap ru_start {};
        for (std::size_t i = 0; i < kWarmup + reads; ++i)
        {
            if (i == kWarmup)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            const std::uint64_t t0 = bench::nowNs();
            bool ok = rwKvGet(kv, "state/pose", out);
            const std::uint64_t t1 = bench::nowNs();
            if (!ok) throw std::runtime_error("rwKvGet contended failed");
            sink += out.seq;
            if (i >= kWarmup) samples.push_back(t1 - t0);
        }
        const std::uint64_t elapsed = bench::nowNs() - t_start;
        const auto ru = bench::diffRusage(ru_start, bench::readRusage());
        (void)sink;

        ctrl->stop.store(1ULL, std::memory_order_release);
        bench::waitChildOrThrow(writer, "s5_rw_writer");
        const std::uint64_t total_writes = ctrl->writes.load(std::memory_order_acquire);

        ::munmap(cmem, sizeof(WriterCtrl));
        ::shm_unlink(ctrl_name.c_str());

        bench::CsvRow row {};
        row.scenario = "S5_Blackboard";
        row.transport = "pthread_rwlock_shm";
        row.mode = label;
        row.payload_bytes = sizeof(Pod64);
        row.stats = bench::computeStats(samples, elapsed);
        row.sub_ru = ru;
        row.backend_note = "writes=" + std::to_string(total_writes);
        bench::printCsvRow(row);
    }

    ::pthread_rwlock_destroy(&kv->lock);
    ::munmap(kmem, sizeof(RwLockKvShm));
    ::shm_unlink(kv_name.c_str());
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc >= 5 && std::string_view(argv[1]) == "--bb-writer")
        {
            runBbWriterWorker(argv[2], argv[3], std::stod(argv[4]));
            return 0;
        }
        if (argc >= 5 && std::string_view(argv[1]) == "--rw-writer")
        {
            runRwWriterWorker(argv[2], argv[3], std::stod(argv[4]));
            return 0;
        }

        const std::string exe_path = argv[0];
        const std::string pid_str = std::to_string(::getpid());

        runMiniAwarchBlackboardSuite(exe_path, pid_str);
        runPthreadRwlockSuite(exe_path, pid_str);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "S5 ERROR: %s\n", e.what());
        return 1;
    }
}
