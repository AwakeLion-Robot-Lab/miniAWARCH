#include "common.hpp"

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <span>
#include <string>
#include <system_error>
#include <sys/mman.h>
#include <unistd.h>
#include <vector>

#include "bench_nested_traits.hpp"
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/msg/log_traits.hpp"

using mar::bench::NestedFrame;
using mar::bench::NestedFrameT;
using mar::bench::SensorChunkT;
using mar::bench::Vec3;
using mar::comm::ReceivePolicy;
using mar::comm::Serializer;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::Subscriber;
using mar::msg::Log;
using mar::msg::LogSeverity;
using mar::msg::LogT;

namespace {

struct alignas(64) SerCoord {
    alignas(64) std::atomic<std::uint64_t> sub_ready { 0 };
    alignas(64) std::atomic<std::uint64_t> ack { 0 };
    alignas(64) std::atomic<std::uint64_t> wire_bytes { 0 };
    alignas(64) std::atomic<long> pub_minflt { 0 };
    alignas(64) std::atomic<long> pub_majflt { 0 };
    alignas(64) std::atomic<long> pub_nvcsw { 0 };
    alignas(64) std::atomic<long> pub_nivcsw { 0 };
};

LogT makeLogTemplate()
{
    LogT msg;
    msg.monotonic_us = 1735020000000000ULL;
    msg.realtime_us = 1735020000000000LL;
    msg.seq = 1ULL;
    msg.pid = static_cast<std::uint32_t>(::getpid());
    msg.tid = static_cast<std::uint32_t>(::getpid());
    msg.line = 142U;
    msg.level = mar::msg::LogSeverity_Info;
    msg.truncated = false;
    msg.hostname = "awarch-bench-node01";
    msg.tag = "comm.ipc.bench";
    msg.file = "benchmark/src/bench_s4_serialized.cpp";
    msg.function = "runSerializedBench";
    msg.message = "Periodic telemetry frame committed to zero-copy shared-memory pool slot";
    return msg;
}

NestedFrameT makeNested4KTemplate()
{
    NestedFrameT msg;
    msg.seq = 1ULL;
    msg.send_ns = 1735020000000000ULL;
    msg.frame_id = "sensor_fusion_frame_4kb";
    for (std::uint32_t c = 0; c < 4U; ++c)
    {
        auto chunk = std::make_unique<SensorChunkT>();
        chunk->sensor_id = c + 1U;
        chunk->label = "imu_lidar_chunk_" + std::to_string(c);
        chunk->samples.reserve(32U);
        for (std::uint32_t s = 0; s < 32U; ++s)
        {
            chunk->samples.emplace_back(
                static_cast<float>(c) + 0.1F,
                static_cast<float>(s) * 0.25F,
                -1.5F
            );
        }
        msg.chunks.push_back(std::move(chunk));
    }
    msg.blob.assign(2048U, 0x5AU);
    return msg;
}

template<typename MsgT>
void runSubReadOnlyMicrobench(
    const std::string& kind,
    bool use_try_view,
    std::size_t slot_capacity,
    std::size_t warmup,
    std::size_t iters
)
{
    MsgT tmpl = [&]() {
        if constexpr (std::is_same_v<MsgT, LogT>)
        {
            return makeLogTemplate();
        }
        else
        {
            return makeNested4KTemplate();
        }
    }();
    std::vector<std::byte> wire_buf(slot_capacity);
    const auto sz_opt = Serializer<MsgT>::serialize(tmpl, wire_buf);
    if (!sz_opt.has_value())
    {
        throw std::runtime_error("S4 SubReadOnly serialize failed");
    }
    const auto slice = *sz_opt;
    const std::span<const std::byte> wire_slice(
        wire_buf.data() + slice.offset,
        slice.serialized_size
    );

    std::vector<std::uint64_t> read_samples;
    bench::preTouchSamples(read_samples, iters);
    volatile std::uint64_t sink = 0;

    std::uint64_t t_start = 0;
    bench::RusageSnap ru_start {};
    MsgT decoded {};
    for (std::size_t i = 0; i < warmup + iters; ++i)
    {
        if (i == warmup)
        {
            ru_start = bench::readRusage();
            t_start = bench::nowNs();
        }
        const std::uint64_t r0 = bench::nowNs();
        if (use_try_view)
        {
            const auto* view = mar::comm::SerializerTraits<MsgT>::tryView(wire_slice);
            if (view == nullptr)
            {
                throw std::runtime_error("S4 tryView microbench failed");
            }
            if constexpr (std::is_same_v<MsgT, LogT>)
            {
                sink += view->seq() + (view->message() ? view->message()->size() : 0U);
            }
            else
            {
                sink += view->seq()
                    + (view->chunks() && view->chunks()->size() > 0 ? view->chunks()->Get(0)->samples()->size() : 0U)
                    + (view->blob() ? view->blob()->size() : 0U);
            }
        }
        else
        {
            if (!Serializer<MsgT>::deserialize(wire_slice, decoded))
            {
                throw std::runtime_error("S4 deserialize microbench failed");
            }
            if constexpr (std::is_same_v<MsgT, LogT>)
            {
                sink += decoded.seq + decoded.message.size();
            }
            else
            {
                sink += decoded.seq + decoded.chunks.size() + decoded.blob.size();
            }
        }
        const std::uint64_t r1 = bench::nowNs();
        if (i >= warmup)
        {
            read_samples.push_back(r1 >= r0 ? (r1 - r0) : 0ULL);
        }
    }
    const std::uint64_t t_end = bench::nowNs();
    const auto sub_ru = bench::diffRusage(ru_start, bench::readRusage());
    (void)sink;

    bench::CsvRow row {};
    row.scenario = "S4_Serialized";
    row.transport = "miniAWARCH_FlatBuffers";
    row.mode = kind + (use_try_view ? "_tryView_SubReadOnly" : "_deserialize_SubReadOnly");
    row.payload_bytes = slice.serialized_size;
    row.subscribers = 1U;
    row.stats = bench::computeStats(read_samples, t_end - t_start);
    row.sub_ru = sub_ru;
    row.backend_note = use_try_view ? "FlatBuffers_Verifier_ZeroCopy" : "FlatBuffers_Unpack_Heap";
    bench::printCsvRow(row);
}

template<typename MsgT>
void runSerSubscriber(
    const std::string& exe_path,
    const std::string& kind,
    bool use_try_view,
    std::size_t slot_capacity,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::string topic = "bench/s4_" + tag;
    const std::string coord_name = "/bench_s4_coord_" + tag;
    ::shm_unlink(coord_name.c_str());

    int fd = ::shm_open(coord_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("S4 coord shm_open failed");
    }
    if (::ftruncate(fd, sizeof(SerCoord)) != 0)
    {
        ::close(fd);
        ::shm_unlink(coord_name.c_str());
        throw std::runtime_error("S4 coord ftruncate failed");
    }
    void* mem = ::mmap(nullptr, sizeof(SerCoord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        ::shm_unlink(coord_name.c_str());
        throw std::runtime_error("S4 coord mmap failed");
    }
    auto* coord = new (mem) SerCoord();

    bench::pinToCore(1);

    pid_t pub_pid = bench::spawnSelf(
        exe_path,
        {
            "--pub",
            kind,
            std::to_string(slot_capacity),
            tag,
            std::to_string(warmup),
            std::to_string(iters),
        }
    );

    std::unique_ptr<Subscriber<MsgT>> sub;
    for (int attempt = 0; attempt < 5000; ++attempt)
    {
        try
        {
            sub = std::make_unique<Subscriber<MsgT>>(topic, ReceivePolicy::Sequential);
            break;
        }
        catch (const std::system_error& err)
        {
            if (err.code().value() != ENOENT)
            {
                throw;
            }
            ::usleep(1000);
        }
    }
    if (!sub)
    {
        throw std::runtime_error("S4: subscriber failed to attach");
    }

    std::vector<std::uint64_t> e2e_samples;
    bench::preTouchSamples(e2e_samples, iters);

    coord->sub_ready.store(1ULL, std::memory_order_release);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};
    std::size_t observed_wire_bytes = 0;
    volatile std::uint64_t sink = 0;

    if (use_try_view)
    {
        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
                t_start_all = bench::nowNs();
            }
            auto rh = sub->tryBorrow();
            while (!rh.has_value())
            {
                bench::cpuPause();
                rh = sub->tryBorrow();
            }
            observed_wire_bytes = rh->getSize();
            const auto* view = Serializer<MsgT>::tryView(*rh);
            if (view == nullptr)
            {
                throw std::runtime_error("S4 tryView verification failed");
            }
            std::uint64_t send_ns = 0;
            if constexpr (std::is_same_v<MsgT, LogT>)
            {
                send_ns = view->monotonic_us();
                sink += view->seq() + (view->message() ? view->message()->size() : 0U);
            }
            else
            {
                send_ns = view->send_ns();
                sink += view->seq()
                    + (view->chunks() && view->chunks()->size() > 0 ? view->chunks()->Get(0)->samples()->size() : 0U)
                    + (view->blob() ? view->blob()->size() : 0U);
            }
            rh.reset();
            const std::uint64_t t_done = bench::nowNs();
            if (i > warmup)
            {
                e2e_samples.push_back(t_done >= send_ns ? (t_done - send_ns) : 0ULL);
            }
            coord->ack.store(i, std::memory_order_release);
        }
    }
    else
    {
        MsgT out {};
        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
                t_start_all = bench::nowNs();
            }
            while (!sub->subscribe(out))
            {
                bench::cpuPause();
            }
            std::uint64_t send_ns = 0;
            if constexpr (std::is_same_v<MsgT, LogT>)
            {
                send_ns = out.monotonic_us;
                sink += out.seq + out.message.size();
            }
            else
            {
                send_ns = out.send_ns;
                sink += out.seq + out.chunks.size() + out.blob.size();
            }
            const std::uint64_t t_done = bench::nowNs();
            if (i > warmup)
            {
                e2e_samples.push_back(t_done >= send_ns ? (t_done - send_ns) : 0ULL);
            }
            coord->ack.store(i, std::memory_order_release);
        }
        observed_wire_bytes = coord->wire_bytes.load(std::memory_order_acquire);
    }
    (void)sink;

    const std::uint64_t t_end_all = bench::nowNs();
    const auto sub_ru = bench::diffRusage(ru_start, bench::readRusage());
    bench::waitChildOrThrow(pub_pid, "s4_pub");

    const std::size_t wire_sz =
        observed_wire_bytes > 0 ? observed_wire_bytes : coord->wire_bytes.load(std::memory_order_acquire);
    const bench::RusageSnap pub_ru {
        coord->pub_minflt.load(std::memory_order_acquire),
        coord->pub_majflt.load(std::memory_order_acquire),
        coord->pub_nvcsw.load(std::memory_order_acquire),
        coord->pub_nivcsw.load(std::memory_order_acquire),
    };
    ::munmap(mem, sizeof(SerCoord));
    ::shm_unlink(coord_name.c_str());

    bench::CsvRow row {};
    row.scenario = "S4_Serialized";
    row.transport = "miniAWARCH_FlatBuffers";
    row.mode = kind + (use_try_view ? "_tryView_ZeroCopy_E2E" : "_subscribe_Unpack_E2E");
    row.payload_bytes = wire_sz;
    row.subscribers = 1U;
    row.stats = bench::computeStats(e2e_samples, t_end_all - t_start_all);
    row.missed = sub->getMissedCount();
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = use_try_view ? "SerializedPool_tryView" : "SerializedPool_Unpack";
    bench::printCsvRow(row);

    runSubReadOnlyMicrobench<MsgT>(kind, use_try_view, slot_capacity, warmup, iters);
}

template<typename MsgT>
void runSerPublisher(
    MsgT msg,
    std::size_t slot_capacity,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::string topic = "bench/s4_" + tag;
    const std::string coord_name = "/bench_s4_coord_" + tag;

    bench::pinToCore(0);
    Publisher<MsgT> pub(topic, slot_capacity, 8U);

    int fd = ::shm_open(coord_name.c_str(), O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("S4 pub coord shm_open failed");
    }
    void* mem = ::mmap(nullptr, sizeof(SerCoord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        throw std::runtime_error("S4 pub coord mmap failed");
    }
    auto* coord = reinterpret_cast<SerCoord*>(mem);

    // Measure serialized wire size after non-zero stamp fields are populated
    {
        std::vector<std::byte> tmp(slot_capacity);
        const auto sz = Serializer<MsgT>::serialize(msg, tmp);
        coord->wire_bytes.store(sz.has_value() ? sz->serialized_size : 0U, std::memory_order_release);
    }

    while (coord->sub_ready.load(std::memory_order_acquire) == 0ULL)
    {
        ::usleep(500);
    }

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        const std::uint64_t t0 = bench::nowNs();
        if constexpr (std::is_same_v<MsgT, LogT>)
        {
            msg.seq = i;
            msg.monotonic_us = t0;
        }
        else
        {
            msg.seq = i;
            msg.send_ns = t0;
        }
        if (!pub.publish(msg))
        {
            throw std::runtime_error("S4 publish failed");
        }
        while (coord->ack.load(std::memory_order_acquire) < i)
        {
            bench::cpuPause();
        }
    }

    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    coord->pub_minflt.store(pub_ru.minflt, std::memory_order_release);
    coord->pub_majflt.store(pub_ru.majflt, std::memory_order_release);
    coord->pub_nvcsw.store(pub_ru.nvcsw, std::memory_order_release);
    coord->pub_nivcsw.store(pub_ru.nivcsw, std::memory_order_release);
    ::munmap(mem, sizeof(SerCoord));
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc >= 7 && std::string_view(argv[1]) == "--pub")
        {
            const std::string kind = argv[2];
            const std::size_t cap = std::stoull(argv[3]);
            const std::string tag = argv[4];
            const std::size_t warmup = std::stoull(argv[5]);
            const std::size_t iters = std::stoull(argv[6]);
            if (kind == "LogT")
            {
                runSerPublisher<LogT>(makeLogTemplate(), cap, tag, warmup, iters);
            }
            else if (kind == "Nested4K")
            {
                runSerPublisher<NestedFrameT>(makeNested4KTemplate(), cap, tag, warmup, iters);
            }
            else
            {
                throw std::invalid_argument("Unknown S4 kind");
            }
            return 0;
        }

        const std::string exe_path = argv[0];
        const std::string pid_str = std::to_string(::getpid());

        runSerSubscriber<LogT>(exe_path, "LogT", true, 1024U, pid_str + "_log_view", 2000U, 50000U);
        runSerSubscriber<LogT>(exe_path, "LogT", false, 1024U, pid_str + "_log_unpk", 2000U, 50000U);

        runSerSubscriber<NestedFrameT>(exe_path, "Nested4K", true, 8192U, pid_str + "_n4k_view", 2000U, 50000U);
        runSerSubscriber<NestedFrameT>(exe_path, "Nested4K", false, 8192U, pid_str + "_n4k_unpk", 2000U, 50000U);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "S4 ERROR: %s\n", e.what());
        return 1;
    }
    catch (...)
    {
        std::fprintf(stderr, "S4 ERROR: unknown exception\n");
        return 1;
    }
}
