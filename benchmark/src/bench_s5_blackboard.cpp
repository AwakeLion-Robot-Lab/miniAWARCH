#include "common.hpp"

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <pthread.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <unistd.h>
#include <utility>
#include <vector>

#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/osal/time.hpp"

using mar::comm::Blackboard;
using mar::osal::MonotonicTimePoint;
using mar::osal::PeriodicTimer;

namespace {

using Pod64 = bench::PodPayload<64U>;

constexpr std::size_t kWarmup = 10000U;
constexpr std::size_t kIters = 500000U;
constexpr std::uint64_t kWriterReadyTimeoutNs = 10'000'000'000ULL;

struct alignas(64) WriterCtrl {
    alignas(64) std::atomic<std::uint64_t> ready { 0 };
    alignas(64) std::atomic<std::uint64_t> stop { 0 };
    alignas(64) std::atomic<std::uint64_t> writes { 0 };
};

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

class ScopedRwLockKv {
public:
    static ScopedRwLockKv create(const std::string& name)
    {
        auto shm = bench::PosixShmMapping<RwLockKvShm>::create(name);
        bench::initProcessSharedRwLock(shm->lock);
        return ScopedRwLockKv(std::move(shm), true);
    }

    static ScopedRwLockKv open(const std::string& name)
    {
        return ScopedRwLockKv(bench::PosixShmMapping<RwLockKvShm>::open(name), false);
    }

    ScopedRwLockKv(const ScopedRwLockKv&) = delete;
    ScopedRwLockKv& operator=(const ScopedRwLockKv&) = delete;

    ScopedRwLockKv(ScopedRwLockKv&& other) noexcept
        : shm_(std::move(other.shm_)), owner_(std::exchange(other.owner_, false))
    {
    }

    ~ScopedRwLockKv()
    {
        if (owner_ && shm_.get() != nullptr)
        {
            (void)::pthread_rwlock_destroy(&shm_->lock);
        }
    }

    void set(std::string_view key, const Pod64& val)
    {
        auto* shm = shm_.get();
        bench::rwLockWrite(shm->lock);
        for (std::uint32_t i = 0U; i < shm->count; ++i)
        {
            if (shm->entries[i].used && std::string_view(shm->entries[i].key) == key)
            {
                shm->entries[i].val = val;
                bench::rwUnlock(shm->lock);
                return;
            }
        }
        if (shm->count >= 64U)
        {
            bench::rwUnlock(shm->lock);
            throw std::runtime_error("RwLockKvShm key capacity exceeded");
        }
        auto& e = shm->entries[shm->count++];
        std::memset(e.key, 0, sizeof(e.key));
        std::memcpy(e.key, key.data(), std::min(key.size(), sizeof(e.key) - 1U));
        e.val = val;
        e.used = true;
        bench::rwUnlock(shm->lock);
    }

    bool get(std::string_view key, Pod64& out) const
    {
        auto* shm = shm_.get();
        bench::rwLockRead(shm->lock);
        bool found = false;
        for (std::uint32_t i = 0U; i < shm->count; ++i)
        {
            if (shm->entries[i].used && std::string_view(shm->entries[i].key) == key)
            {
                out = shm->entries[i].val;
                found = true;
                break;
            }
        }
        bench::rwUnlock(shm->lock);
        return found;
    }

private:
    ScopedRwLockKv(bench::PosixShmMapping<RwLockKvShm> shm, bool owner) noexcept
        : shm_(std::move(shm)), owner_(owner)
    {
    }

    bench::PosixShmMapping<RwLockKvShm> shm_;
    bool owner_ { false };
};

template<typename WriteFn>
void runWriterLoop(const std::string& ctrl_name, double freq_hz, WriteFn&& write_fn)
{
    auto ctrl = bench::PosixShmMapping<WriterCtrl>::open(ctrl_name);
    Pod64 val {};
    std::uint64_t seq = 1U;
    ctrl->ready.store(1ULL, std::memory_order_release);

    if (freq_hz <= 0.0)
    {
        while (ctrl->stop.load(std::memory_order_acquire) == 0ULL)
        {
            val.seq = seq++;
            val.send_ns = bench::nowNs();
            write_fn(val);
            ctrl->writes.fetch_add(1ULL, std::memory_order_relaxed);
        }
        return;
    }

    PeriodicTimer timer = PeriodicTimer::fromFrequency(freq_hz);
    while (ctrl->stop.load(std::memory_order_acquire) == 0ULL)
    {
        (void)timer.wait();
        val.seq = seq++;
        val.send_ns = bench::nowNs();
        write_fn(val);
        ctrl->writes.fetch_add(1ULL, std::memory_order_relaxed);
    }
}

void runBbWriterWorker(const std::string& bb_name, const std::string& ctrl_name, double freq_hz)
{
    bench::pinToCore(1);
    Blackboard bb(bb_name, mar::osal::SHMOpenMode::OpenExisting);
    runWriterLoop(ctrl_name, freq_hz, [&](const Pod64& val) { bb.set<Pod64>("state/pose", val); });
}

void runRwWriterWorker(const std::string& kv_name, const std::string& ctrl_name, double freq_hz)
{
    bench::pinToCore(1);
    auto kv = ScopedRwLockKv::open(kv_name);
    runWriterLoop(ctrl_name, freq_hz, [&](const Pod64& val) { kv.set("state/pose", val); });
}

void waitWriterReady(const WriterCtrl* ctrl, bench::ChildReaper& reaper, const char* label)
{
    const std::uint64_t deadline = bench::nowNs() + kWriterReadyTimeoutNs;
    while (ctrl->ready.load(std::memory_order_acquire) == 0ULL)
    {
        reaper.checkAllAlive(label);
        if (bench::nowNs() >= deadline)
        {
            throw std::runtime_error(std::string(label) + ": writer ready timeout");
        }
        ::usleep(500);
    }
}

struct TimedResult {
    bench::Stats stats {};
    bench::RusageSnap ru {};
};

template<typename CallFn, typename AfterFn>
TimedResult measureLoop(std::size_t warmup, std::size_t iters, CallFn&& call_fn, AfterFn&& after_fn)
{
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    std::uint64_t t_start = 0U;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 0U; i < warmup + iters; ++i)
    {
        if (i == warmup)
        {
            ru_start = bench::readRusage();
            t_start = bench::nowNs();
        }
        const std::uint64_t t0 = bench::nowNs();
        auto result = call_fn(i);
        const std::uint64_t t1 = bench::nowNs();
        after_fn(result, i >= warmup);
        if (i >= warmup)
        {
            samples.push_back(t1 >= t0 ? (t1 - t0) : 0ULL);
        }
    }
    const std::uint64_t elapsed = bench::nowNs() - t_start;
    const auto ru = bench::diffRusage(ru_start, bench::readRusage());
    return { bench::computeStats(samples, elapsed), ru };
}

void printS5Row(
    std::string transport,
    std::string mode,
    const TimedResult& res,
    bool is_pub,
    std::uint64_t missed,
    std::string backend_note
)
{
    bench::CsvRow row {};
    row.scenario = "S5_Blackboard";
    row.transport = std::move(transport);
    row.mode = std::move(mode);
    row.payload_bytes = sizeof(Pod64);
    row.stats = res.stats;
    row.missed = missed;
    if (is_pub)
    {
        row.pub_ru = res.ru;
    }
    else
    {
        row.sub_ru = res.ru;
    }
    row.backend_note = std::move(backend_note);
    bench::printCsvRow(row);
}

void runMiniAwarchBlackboardSuite(const std::string& exe_path, const std::string& pid_str)
{
    bench::pinToCore(0);
    const std::string root_name = "bench/s5_root_" + pid_str;
    Pod64 val {};
    val.seq = 42ULL;
    Blackboard root(root_name);
    root.add<Pod64>("state/pose", val).create();

    {
        volatile std::uint64_t sink = 0U;
        const auto res = measureLoop(
            kWarmup,
            kIters,
            [&](std::size_t) { return root.get<Pod64>("state/pose"); },
            [&](const auto& got, bool) {
                if (!got.has_value())
                {
                    throw std::runtime_error("S5 uncontended get returned nullopt");
                }
                sink += got->seq;
            }
        );
        (void)sink;
        printS5Row(
            "miniAWARCH_Blackboard",
            "get_uncontended",
            res,
            false,
            0U,
            "seqlock_lazy_now"
        );
    }

    {
        volatile std::uint64_t sink = 0U;
        const MonotonicTimePoint tick_now = MonotonicTimePoint::now();
        const auto res = measureLoop(
            kWarmup,
            kIters,
            [&](std::size_t) { return root.get<Pod64>("state/pose", tick_now); },
            [&](const auto& got, bool) {
                if (!got.has_value())
                {
                    throw std::runtime_error("S5 cached_now get returned nullopt");
                }
                sink += got->seq;
            }
        );
        (void)sink;
        printS5Row(
            "miniAWARCH_Blackboard",
            "get_uncontended_cached_now",
            res,
            false,
            0U,
            "seqlock_cached_now"
        );
    }

    {
        const auto res = measureLoop(
            kWarmup,
            kIters,
            [&](std::size_t i) {
                val.seq = i;
                root.set<Pod64>("state/pose", val);
                return 0;
            },
            [](int, bool) {}
        );
        root.releaseWrite("state/pose");
        printS5Row(
            "miniAWARCH_Blackboard",
            "set_overwrite",
            res,
            true,
            0U,
            "double_buf_lazy_ofd"
        );
    }

    {
        auto slot = root.resolve<Pod64>("state/pose");
        {
            volatile std::uint64_t sink = 0U;
            const auto res = measureLoop(
                kWarmup,
                kIters,
                [&](std::size_t) { return slot.read(); },
                [&](const auto& got, bool) {
                    if (!got.has_value())
                    {
                        throw std::runtime_error("S5 slot_read_uncontended returned nullopt");
                    }
                    sink += got->seq;
                }
            );
            (void)sink;
            printS5Row(
                "miniAWARCH_Blackboard",
                "slot_read_uncontended",
                res,
                false,
                0U,
                "slot_handle_lazy_now"
            );
        }

        {
            volatile std::uint64_t sink = 0U;
            std::uint64_t last_count = slot.getCount();
            const auto res = measureLoop(
                kWarmup,
                kIters,
                [&](std::size_t) { return slot.readIfChanged(last_count); },
                [&](const auto& got, bool) {
                    if (got.has_value())
                    {
                        throw std::runtime_error("S5 slot_read_if_changed saw unexpected change");
                    }
                    sink += last_count;
                }
            );
            (void)sink;
            printS5Row(
                "miniAWARCH_Blackboard",
                "slot_read_if_changed_unchanged",
                res,
                false,
                0U,
                "slot_handle_count_shortcircuit"
            );
        }

        {
            volatile std::uint64_t sink = 0U;
            const auto res = measureLoop(
                kWarmup,
                kIters,
                [&](std::size_t i) {
                    val.seq = i;
                    return slot.write(val);
                },
                [&](std::uint64_t count, bool) { sink += count; }
            );
            (void)sink;
            slot.releaseWrite();
            printS5Row(
                "miniAWARCH_Blackboard",
                "slot_write_overwrite",
                res,
                true,
                0U,
                "slot_handle_double_buf_ofd"
            );
        }
    }

    {
        Blackboard l1("bench/s5_l1_" + pid_str, root_name);
        l1.add("alias_l1", "state/pose").create();
        Blackboard l2("bench/s5_l2_" + pid_str, "bench/s5_l1_" + pid_str);
        l2.add("alias_l2", "alias_l1").create();
        Blackboard l3("bench/s5_l3_" + pid_str, "bench/s5_l2_" + pid_str);
        l3.add("alias_l3", "alias_l2").create();
        Blackboard l4("bench/s5_l4_" + pid_str, "bench/s5_l3_" + pid_str);
        l4.add("alias_l4", "alias_l3").create();

        for (const bool use_cached_now: { false, true })
        {
            volatile std::uint64_t sink = 0U;
            const MonotonicTimePoint tick_now = MonotonicTimePoint::now();
            const auto res = measureLoop(
                kWarmup,
                kIters,
                [&](std::size_t) {
                    return use_cached_now
                        ? l4.get<Pod64>("alias_l4", tick_now)
                        : l4.get<Pod64>("alias_l4");
                },
                [&](const auto& got, bool) {
                    if (!got.has_value())
                    {
                        throw std::runtime_error("S5 4-level alias get returned nullopt");
                    }
                    sink += got->seq;
                }
            );
            (void)sink;
            printS5Row(
                "miniAWARCH_Blackboard",
                use_cached_now ? "get_4level_alias_cached_now" : "get_4level_alias",
                res,
                false,
                0U,
                use_cached_now ? "alias_4hop_cached_now" : "alias_4hop_lazy_now"
            );
        }

        {
            const auto alias_slot = l4.resolve<const Pod64>("alias_l4");
            volatile std::uint64_t sink = 0U;
            const auto res = measureLoop(
                kWarmup,
                kIters,
                [&](std::size_t) { return alias_slot.read(); },
                [&](const auto& got, bool) {
                    if (!got.has_value())
                    {
                        throw std::runtime_error("S5 slot_read_4level_alias returned nullopt");
                    }
                    sink += got->seq;
                }
            );
            (void)sink;
            printS5Row(
                "miniAWARCH_Blackboard",
                "slot_read_4level_alias",
                res,
                false,
                0U,
                "slot_handle_alias_direct"
            );
        }
    }

    const std::vector<std::tuple<std::string, std::string, std::size_t>> contended_cases {
        { "get_contended_10kHz_writer", "10000", 500000U },
        { "get_contended_busy_writer", "0", 200000U },
    };
    for (const auto& [label, freq_arg, reads]: contended_cases)
    {
        const std::string ctrl_name = "/bench_s5_bbctrl_" + pid_str + "_" + freq_arg;
        auto ctrl = bench::PosixShmMapping<WriterCtrl>::create(ctrl_name);
        bench::ChildReaper reaper(&ctrl->stop);
        reaper.add(bench::spawnSelf(exe_path, { "--bb-writer", root_name, ctrl_name, freq_arg }));
        waitWriterReady(ctrl.get(), reaper, "s5_bb_writer");

        std::uint64_t nullopt_count = 0U;
        std::uint64_t ok_count = 0U;
        volatile std::uint64_t sink = 0U;
        const auto res = measureLoop(
            kWarmup,
            reads,
            [&](std::size_t) { return root.get<Pod64>("state/pose"); },
            [&](const auto& got, bool measured) {
                if (got.has_value())
                {
                    sink += got->seq;
                    if (measured)
                    {
                        ++ok_count;
                    }
                }
                else if (measured)
                {
                    ++nullopt_count;
                }
            }
        );
        (void)sink;

        ctrl->stop.store(1ULL, std::memory_order_release);
        reaper.waitAllOrThrow("s5_bb_writer");
        const std::uint64_t total_writes = ctrl->writes.load(std::memory_order_acquire);

        if (ok_count == 0ULL)
        {
            throw std::runtime_error("S5 contended Blackboard had zero successful reads");
        }
        printS5Row(
            "miniAWARCH_Blackboard",
            label,
            res,
            false,
            nullopt_count,
            "writes=" + std::to_string(total_writes)
        );
    }
}

void runPthreadRwlockSuite(const std::string& exe_path, const std::string& pid_str)
{
    bench::pinToCore(0);
    const std::string kv_name = "/bench_s5_rwkv_" + pid_str;
    auto kv = ScopedRwLockKv::create(kv_name);

    Pod64 val {};
    val.seq = 42ULL;
    kv.set("state/pose", val);

    {
        Pod64 out {};
        volatile std::uint64_t sink = 0U;
        const auto res = measureLoop(
            kWarmup,
            kIters,
            [&](std::size_t) { return kv.get("state/pose", out); },
            [&](bool ok, bool) {
                if (!ok)
                {
                    throw std::runtime_error("rwKvGet failed");
                }
                sink += out.seq;
            }
        );
        (void)sink;
        printS5Row("pthread_rwlock_shm", "get_uncontended", res, false, 0U, "pshared_rwlock");
    }

    {
        const auto res = measureLoop(
            kWarmup,
            kIters,
            [&](std::size_t i) {
                val.seq = i;
                kv.set("state/pose", val);
                return 0;
            },
            [](int, bool) {}
        );
        printS5Row("pthread_rwlock_shm", "set_overwrite", res, true, 0U, "pshared_rwlock");
    }

    const std::vector<std::tuple<std::string, std::string, std::size_t>> contended_cases {
        { "get_contended_10kHz_writer", "10000", 500000U },
        { "get_contended_busy_writer", "0", 200000U },
    };
    for (const auto& [label, freq_arg, reads]: contended_cases)
    {
        const std::string ctrl_name = "/bench_s5_rwctrl_" + pid_str + "_" + freq_arg;
        auto ctrl = bench::PosixShmMapping<WriterCtrl>::create(ctrl_name);
        bench::ChildReaper reaper(&ctrl->stop);
        reaper.add(bench::spawnSelf(exe_path, { "--rw-writer", kv_name, ctrl_name, freq_arg }));
        waitWriterReady(ctrl.get(), reaper, "s5_rw_writer");

        Pod64 out {};
        volatile std::uint64_t sink = 0U;
        const auto res = measureLoop(
            kWarmup,
            reads,
            [&](std::size_t) { return kv.get("state/pose", out); },
            [&](bool ok, bool) {
                if (!ok)
                {
                    throw std::runtime_error("rwKvGet contended failed");
                }
                sink += out.seq;
            }
        );
        (void)sink;

        ctrl->stop.store(1ULL, std::memory_order_release);
        reaper.waitAllOrThrow("s5_rw_writer");
        const std::uint64_t total_writes = ctrl->writes.load(std::memory_order_acquire);

        printS5Row(
            "pthread_rwlock_shm",
            label,
            res,
            false,
            0U,
            "writes=" + std::to_string(total_writes)
        );
    }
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
    catch (...)
    {
        std::fprintf(stderr, "S5 ERROR: unknown exception\n");
        return 1;
    }
}
