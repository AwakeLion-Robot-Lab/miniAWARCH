#include "common.hpp"

#include <atomic>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <memory>
#include <string>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"

using mar::comm::ReceivePolicy;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::Subscriber;

namespace {

std::string s3Dir()
{
    return bench::scratchDir() + "/s3";
}

struct alignas(64) FanoutCoord {
    alignas(64) std::atomic<std::uint64_t> ready_count { 0 };
    alignas(64) std::atomic<std::uint64_t> hold_phase { 0 };
    bench::PaddedAtomicU64 ack[16];
    bench::PaddedAtomicU64 missed[16];
    bench::PaddedAtomicU64 sub_minflt[16];
    bench::PaddedAtomicU64 sub_majflt[16];
    bench::PaddedAtomicU64 sub_nvcsw[16];
    bench::PaddedAtomicU64 sub_nivcsw[16];
};

template<std::size_t N>
void runFanoutCoordinator(
    const std::string& exe_path,
    std::size_t num_subs,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    using Msg = bench::PodPayload<N>;
    const std::string topic = "bench/s3_" + tag;
    const std::string coord_name = "/bench_s3_coord_" + tag;
    ::shm_unlink(coord_name.c_str());

    int fd = ::shm_open(coord_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("S3 coord shm_open failed");
    }
    if (::ftruncate(fd, sizeof(FanoutCoord)) != 0)
    {
        ::close(fd);
        ::shm_unlink(coord_name.c_str());
        throw std::runtime_error("S3 coord ftruncate failed");
    }
    void* mem = ::mmap(nullptr, sizeof(FanoutCoord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        ::shm_unlink(coord_name.c_str());
        throw std::runtime_error("S3 coord mmap failed");
    }
    std::memset(mem, 0, sizeof(FanoutCoord));
    auto* coord = new (mem) FanoutCoord();

    bench::pinToCore(0);
    Publisher<Msg> pub(topic);

    std::vector<pid_t> children;
    children.reserve(num_subs);
    for (std::size_t k = 0; k < num_subs; ++k)
    {
        children.push_back(bench::spawnSelf(
            exe_path,
            {
                "--sub",
                std::to_string(N),
                std::to_string(k),
                tag,
                std::to_string(warmup),
                std::to_string(iters),
            }
        ));
    }

    while (coord->ready_count.load(std::memory_order_acquire) < num_subs)
    {
        ::usleep(500);
    }

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};

    if constexpr (N <= 64U)
    {
        Msg msg {};
        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
                t_start_all = bench::nowNs();
            }
            msg.seq = i;
            msg.send_ns = bench::nowNs();
            while (!pub.publish(msg))
            {
                bench::cpuPause();
            }
            for (std::size_t k = 0; k < num_subs; ++k)
            {
                while (coord->ack[k].value.load(std::memory_order_acquire) < i)
                {
                    bench::cpuPause();
                }
            }
        }
    }
    else
    {
        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
                t_start_all = bench::nowNs();
            }
            auto wh = pub.tryLoan();
            while (!wh.has_value())
            {
                bench::cpuPause();
                wh = pub.tryLoan();
            }
            auto* p = wh->template as<Msg>();
            p->seq = i;
            if (i <= warmup)
            {
                for (std::size_t off = 0; off < N - 16U; off += 4096U)
                {
                    p->data[off] = static_cast<std::uint8_t>(i & 0xFFU);
                }
            }
            p->data[N - 17U] = static_cast<std::uint8_t>(i & 0xFFU);
            p->send_ns = bench::nowNs();
            if (!pub.publish(std::move(*wh)))
            {
                throw std::runtime_error("S3 RawPool publish failed");
            }
            for (std::size_t k = 0; k < num_subs; ++k)
            {
                while (coord->ack[k].value.load(std::memory_order_acquire) < i)
                {
                    bench::cpuPause();
                }
            }
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());

    // Snapshot aggregate PSS and RSS across publisher and all N subscribers while SHM is mapped
    const auto pub_mem = bench::readProcessMem(::getpid());
    std::uint64_t agg_pss_kb = pub_mem.pss_kb;
    std::uint64_t agg_rss_kb = pub_mem.rss_kb;
    for (pid_t pid: children)
    {
        const auto m = bench::readProcessMem(pid);
        agg_pss_kb += m.pss_kb;
        agg_rss_kb += m.rss_kb;
    }

    coord->hold_phase.store(1ULL, std::memory_order_release);
    for (pid_t pid: children)
    {
        bench::waitChildOrThrow(pid, "s3_sub");
    }

    std::uint64_t total_missed = 0;
    bench::RusageSnap sub_ru {};
    for (std::size_t k = 0; k < num_subs; ++k)
    {
        total_missed += coord->missed[k].value.load(std::memory_order_acquire);
        sub_ru.minflt += static_cast<long>(coord->sub_minflt[k].value.load(std::memory_order_acquire));
        sub_ru.majflt += static_cast<long>(coord->sub_majflt[k].value.load(std::memory_order_acquire));
        sub_ru.nvcsw += static_cast<long>(coord->sub_nvcsw[k].value.load(std::memory_order_acquire));
        sub_ru.nivcsw += static_cast<long>(coord->sub_nivcsw[k].value.load(std::memory_order_acquire));
    }

    // Aggregate per-frame max latency across all N subscribers (fan-out completion latency)
    std::vector<std::uint64_t> frame_max(iters, 0ULL);
    for (std::size_t k = 0; k < num_subs; ++k)
    {
        const std::string fpath = s3Dir() + "/s3_" + tag + "_" + std::to_string(k) + ".bin";
        std::ifstream ifs(fpath, std::ios::binary);
        if (!ifs.is_open())
        {
            throw std::runtime_error("S3: failed to read sample file " + fpath);
        }
        std::vector<std::uint64_t> part(iters);
        ifs.read(
            reinterpret_cast<char*>(part.data()),
            static_cast<std::streamsize>(iters * sizeof(std::uint64_t))
        );
        ifs.close();
        ::unlink(fpath.c_str());
        for (std::size_t idx = 0; idx < iters; ++idx)
        {
            if (part[idx] > frame_max[idx])
            {
                frame_max[idx] = part[idx];
            }
        }
    }

    ::munmap(mem, sizeof(FanoutCoord));
    ::shm_unlink(coord_name.c_str());

    bench::CsvRow row {};
    row.scenario = "S3_FanOut";
    row.transport = "miniAWARCH_ipc";
    row.mode = (N <= 64U) ? "Inline_ZeroCopy" : "RawPool_ZeroCopy";
    row.payload_bytes = N;
    row.subscribers = num_subs;
    row.stats = bench::computeStats(frame_max, t_end_all - t_start_all, iters);
    row.dropped = pub.getDroppedCount();
    row.missed = total_missed;
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.agg_pss_kb = agg_pss_kb;
    row.agg_rss_kb = agg_rss_kb;
    row.backend_note = (N <= 64U) ? "Inline_Ring" : "RawPool_SHM";
    bench::printCsvRow(row);
}

template<std::size_t N>
void runFanoutSubscriber(
    std::size_t sub_idx,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    using Msg = bench::PodPayload<N>;
    const std::string topic = "bench/s3_" + tag;
    const std::string coord_name = "/bench_s3_coord_" + tag;

    const int ncpus = bench::numCpus();
    const int sub_core =
        (ncpus > 1) ? (1 + static_cast<int>(sub_idx % static_cast<std::size_t>(ncpus - 1))) : 0;
    bench::pinToCore(sub_core);
    Subscriber<Msg> sub(topic, ReceivePolicy::Sequential);

    int fd = ::shm_open(coord_name.c_str(), O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("S3 sub coord shm_open failed");
    }
    void* mem = ::mmap(nullptr, sizeof(FanoutCoord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        throw std::runtime_error("S3 sub coord mmap failed");
    }
    auto* coord = reinterpret_cast<FanoutCoord*>(mem);

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    coord->ready_count.fetch_add(1ULL, std::memory_order_acq_rel);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    if constexpr (N <= 64U)
    {
        Msg rx {};
        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
            }
            while (!sub.subscribe(rx))
            {
                bench::cpuPause();
            }
            const std::uint64_t recv_ns = bench::nowNs();
            if (i > warmup)
            {
                samples.push_back(recv_ns >= rx.send_ns ? (recv_ns - rx.send_ns) : 0ULL);
            }
            coord->ack[sub_idx].value.store(i, std::memory_order_release);
        }
    }
    else
    {
        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
            }
            auto rh = sub.tryBorrow();
            while (!rh.has_value())
            {
                bench::cpuPause();
                rh = sub.tryBorrow();
            }
            const std::uint64_t recv_ns = bench::nowNs();
            const auto* rp = rh->template as<Msg>();
            const std::uint64_t send_ns = rp->send_ns;
            volatile std::uint8_t tail = rp->data[N - 17U];
            if (i <= warmup)
            {
                std::uint8_t acc = 0;
                for (std::size_t off = 0; off < N - 16U; off += 4096U)
                {
                    acc ^= rp->data[off];
                }
                tail = static_cast<std::uint8_t>(tail ^ acc);
            }
            (void)tail;
            rh.reset();
            if (i > warmup)
            {
                samples.push_back(recv_ns >= send_ns ? (recv_ns - send_ns) : 0ULL);
            }
            coord->ack[sub_idx].value.store(i, std::memory_order_release);
        }
    }

    const auto sub_ru = bench::diffRusage(ru_start, bench::readRusage());
    coord->missed[sub_idx].value.store(sub.getMissedCount(), std::memory_order_release);
    coord->sub_minflt[sub_idx].value.store(static_cast<std::uint64_t>(sub_ru.minflt), std::memory_order_release);
    coord->sub_majflt[sub_idx].value.store(static_cast<std::uint64_t>(sub_ru.majflt), std::memory_order_release);
    coord->sub_nvcsw[sub_idx].value.store(static_cast<std::uint64_t>(sub_ru.nvcsw), std::memory_order_release);
    coord->sub_nivcsw[sub_idx].value.store(static_cast<std::uint64_t>(sub_ru.nivcsw), std::memory_order_release);

    while (coord->hold_phase.load(std::memory_order_acquire) == 0ULL)
    {
        ::usleep(500);
    }

    const std::string fpath = s3Dir() + "/s3_" + tag + "_" + std::to_string(sub_idx) + ".bin";
    std::ofstream ofs(fpath, std::ios::binary);
    ofs.write(
        reinterpret_cast<const char*>(samples.data()),
        static_cast<std::streamsize>(samples.size() * sizeof(std::uint64_t))
    );
    ofs.close();

    ::munmap(mem, sizeof(FanoutCoord));
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc >= 7 && std::string_view(argv[1]) == "--sub")
        {
            const std::size_t sz = std::stoull(argv[2]);
            const std::size_t sub_idx = std::stoull(argv[3]);
            const std::string tag = argv[4];
            const std::size_t warmup = std::stoull(argv[5]);
            const std::size_t iters = std::stoull(argv[6]);
            if (sz == 64U)
            {
                runFanoutSubscriber<64U>(sub_idx, tag, warmup, iters);
            }
            else if (sz == 1048576U)
            {
                runFanoutSubscriber<1048576U>(sub_idx, tag, warmup, iters);
            }
            else
            {
                throw std::invalid_argument("Unsupported S3 size");
            }
            return 0;
        }

        const std::string exe_path = argv[0];
        const std::string pid_str = std::to_string(::getpid());
        const auto fanouts = bench::fanoutCountsForHost();

        for (std::size_t n: fanouts)
        {
            runFanoutCoordinator<64U>(
                exe_path,
                n,
                pid_str + "_64_n" + std::to_string(n),
                2000U,
                50000U
            );
        }
        for (std::size_t n: fanouts)
        {
            runFanoutCoordinator<1048576U>(
                exe_path,
                n,
                pid_str + "_1m_n" + std::to_string(n),
                200U,
                3000U
            );
        }
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "S3 ERROR: %s\n", e.what());
        return 1;
    }
    catch (...)
    {
        std::fprintf(stderr, "S3 ERROR: unknown exception\n");
        return 1;
    }
}
