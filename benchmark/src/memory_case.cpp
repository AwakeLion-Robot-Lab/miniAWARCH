#include "mem_common.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <pthread.h>
#include <signal.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <unistd.h>
#include <utility>
#include <vector>

#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/thread.hpp"

using mar::comm::ReceivePolicy;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::Subscriber;
using mar::comm::layout::RawVariable;

namespace {

constexpr std::size_t kMinPayload = 16U;
constexpr std::size_t kMaxPayload = 4U * 1024U * 1024U;
constexpr std::size_t kMaxSlots = 32U;
constexpr std::uint64_t kChurnConfirmFrames = 10U;
constexpr std::uint64_t kReadyTimeoutNs = 5'000'000'000ULL;
constexpr std::uint64_t kInitTimeoutNs = 15'000'000'000ULL;

struct Slot {
    std::atomic<std::uint64_t> p50_ns { 0 };
    std::atomic<std::uint64_t> p99_ns { 0 };
    std::atomic<std::uint64_t> p999_ns { 0 };
    std::atomic<std::uint64_t> max_ns { 0 };
    std::atomic<std::uint64_t> p99_first_ns { 0 };
    std::atomic<std::uint64_t> p99_last_ns { 0 };
    std::atomic<std::uint64_t> pub_minflt { 0 };
    std::atomic<std::uint64_t> sub_minflt { 0 };
    std::atomic<std::uint64_t> pub_majflt { 0 };
    std::atomic<std::uint64_t> sub_majflt { 0 };
    std::atomic<std::uint64_t> pub_uordblks_kb { 0 };
    std::atomic<std::uint64_t> pub_arena_kb { 0 };
    std::atomic<std::uint64_t> sub_uordblks_kb { 0 };
    std::atomic<std::uint64_t> sub_arena_kb { 0 };
};

struct alignas(64) Control {
    std::atomic<std::uint64_t> pub_ready { 0 };
    std::atomic<std::uint64_t> ready { 0 };
    std::atomic<std::uint64_t> start { 0 };
    std::atomic<std::uint64_t> stop { 0 };
    std::atomic<std::uint64_t> nodes_up { 0 };
    std::atomic<std::uint64_t> sent { 0 };
    std::atomic<std::uint64_t> received { 0 };
    std::atomic<std::uint64_t> dropped { 0 };
    std::atomic<std::uint64_t> missed { 0 };
    std::atomic<std::uint64_t> missed_ticks { 0 };
    std::atomic<std::uint64_t> churn_ready { 0 };
    std::atomic<std::uint64_t> churn_received { 0 };
    std::atomic<std::uint64_t> churn_done { 0 };
    std::atomic<std::uint64_t> churn_holding { 0 };
    std::atomic<std::uint64_t> churn_epoch_received { 0 };
    std::atomic<std::uint64_t> active_epoch { 0 };
    std::atomic<std::uint64_t> pool_starvation_events { 0 };
    std::array<Slot, kMaxSlots> slots {};
};
static_assert(sizeof(Control) <= 16384U);

struct alignas(8) Inline64 {
    std::uint64_t sequence { 0 };
    std::uint64_t send_ns { 0 };
    std::uint64_t epoch { 0 };
    std::array<std::uint8_t, 40> payload {};
};
static_assert(sizeof(Inline64) == 64U);

struct RawHeader {
    std::uint64_t sequence { 0 };
    std::uint64_t send_ns { 0 };
    std::uint64_t epoch { 0 };
    std::uint32_t payload_bytes { 0 };
    std::uint32_t reserved { 0 };
};
using VariableMessage = RawVariable<RawHeader>;

struct alignas(64) RawSeqlockRegion {
    std::atomic<std::uint64_t> seq { 0 };
    std::uint64_t sequence { 0 };
    std::uint64_t send_ns { 0 };
    std::array<std::uint8_t, 48> payload {};
};
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic_ref<std::uint64_t>::is_always_lock_free);
static_assert(std::atomic_ref<std::uint8_t>::is_always_lock_free);

struct alignas(64) PthreadShmRegion {
    pthread_rwlock_t lock {};
    std::uint64_t sequence { 0 };
    std::uint64_t send_ns { 0 };
    std::array<std::uint8_t, 48> payload {};
};

bool isMiniAwarchTransport(std::string_view transport) noexcept
{
    return transport == "miniAWARCH_ipc"
        || transport == "miniAWARCH_ipc_mlock"
        || transport == "miniAWARCH_ipc_latest"
        || transport == "miniAWARCH_ipc_seq";
}

bool isSupportedTransport(std::string_view transport) noexcept
{
    return isMiniAwarchTransport(transport)
        || transport == "raw_shm_seqlock"
        || transport == "pthread_rwlock_shm";
}

bool isValidChurnKind(std::string_view kind) noexcept
{
    return kind == "graceful" || kind == "sub_kill" || kind == "pub_kill";
}

ReceivePolicy parsePolicy(std::string_view policy_str)
{
    if (policy_str == "latest")
    {
        return ReceivePolicy::Latest;
    }
    if (policy_str == "sequential")
    {
        return ReceivePolicy::Sequential;
    }
    throw std::runtime_error("unsupported receive policy: " + std::string(policy_str));
}

void storePublisherMetrics(Control* c, std::size_t slot, const bench::RusageSnap& before) noexcept
{
    auto& s = c->slots[slot];
    const auto pm = bench::mem::captureProcessMetrics(before);
    s.pub_minflt.store(pm.minflt, std::memory_order_release);
    s.pub_majflt.store(pm.majflt, std::memory_order_release);
    s.pub_uordblks_kb.store(pm.uordblks_kb, std::memory_order_release);
    s.pub_arena_kb.store(pm.arena_kb, std::memory_order_release);
}

void storeSubscriberMetrics(
    Control* c,
    std::size_t slot,
    bench::mem::LatencyRecorder& recorder,
    const bench::RusageSnap& before
)
{
    auto& s = c->slots[slot];
    const auto summary = recorder.summarize();
    s.p50_ns.store(summary.p50_ns, std::memory_order_release);
    s.p99_ns.store(summary.p99_ns, std::memory_order_release);
    s.p999_ns.store(summary.p999_ns, std::memory_order_release);
    s.max_ns.store(summary.max_ns, std::memory_order_release);
    s.p99_first_ns.store(summary.p99_first_ns, std::memory_order_release);
    s.p99_last_ns.store(summary.p99_last_ns, std::memory_order_release);
    const auto pm = bench::mem::captureProcessMetrics(before);
    s.sub_minflt.store(pm.minflt, std::memory_order_release);
    s.sub_majflt.store(pm.majflt, std::memory_order_release);
    s.sub_uordblks_kb.store(pm.uordblks_kb, std::memory_order_release);
    s.sub_arena_kb.store(pm.arena_kb, std::memory_order_release);
}

void recordReceivedSample(
    Control* c,
    bench::mem::LatencyRecorder& recorder,
    std::uint64_t& last_seq,
    std::uint64_t seq,
    std::uint64_t send_ns
) noexcept
{
    const std::uint64_t now = bench::nowNs();
    if (now >= send_ns)
    {
        recorder.record(now - send_ns);
    }
    c->received.fetch_add(1U, std::memory_order_relaxed);
    if (last_seq > 0U && seq > last_seq + 1U)
    {
        c->missed.fetch_add(seq - last_seq - 1U, std::memory_order_relaxed);
    }
    last_seq = seq;
}

template<typename PublishFn>
void runPacedPublisher(
    Control* c,
    std::size_t slot,
    double rate,
    std::uint64_t duration_ns,
    PublishFn&& publish_fn
)
{
    c->pub_ready.store(1U, std::memory_order_release);
    c->ready.fetch_add(1U, std::memory_order_release);
    bench::mem::waitForStart(c->start, c->stop);
    const auto ru_before = bench::readRusage();
    bench::mem::PacedSchedule schedule(rate);
    const auto end = bench::nowNs() + duration_ns;
    std::uint64_t seq = 1U;
    while (c->stop.load(std::memory_order_acquire) == 0U && bench::nowNs() < end)
    {
        publish_fn(seq);
        ++seq;
        (void)schedule.waitNext(&c->stop);
    }
    c->missed_ticks.fetch_add(schedule.missedTicks(), std::memory_order_relaxed);
    storePublisherMetrics(c, slot, ru_before);
    bench::mem::waitForStop(c->stop);
}

bool waitPublisherReadyOrStop(Control* c, const std::string& label)
{
    if (bench::mem::waitAtomicGe(c->pub_ready, 1U, kReadyTimeoutNs, &c->stop))
    {
        return true;
    }
    if (c->stop.load(std::memory_order_acquire) != 0U)
    {
        return false;
    }
    throw std::runtime_error(label + " publisher ready timeout");
}

template<typename ReadFn>
void runPollingSubscriber(
    Control* c,
    std::size_t slot,
    std::uint64_t duration_ns,
    std::uint64_t slow_us,
    ReadFn&& read_fn
)
{
    bench::mem::LatencyRecorder recorder;
    c->ready.fetch_add(1U, std::memory_order_release);
    bench::mem::waitForStart(c->start, c->stop);
    const auto ru_before = bench::readRusage();
    std::uint64_t last_seq = 0U;
    const auto end = bench::nowNs() + duration_ns + kReadyTimeoutNs;
    while (c->stop.load(std::memory_order_acquire) == 0U && bench::nowNs() < end)
    {
        std::uint64_t seq = 0U;
        std::uint64_t send_ns = 0U;
        if (read_fn(seq, send_ns) && seq > last_seq && send_ns != 0U)
        {
            recordReceivedSample(c, recorder, last_seq, seq, send_ns);
            if (slow_us > 0U)
            {
                bench::mem::pauseUntil(bench::nowNs() + slow_us * 1000ULL, &c->stop);
            }
        }
        else
        {
            bench::cpuPause();
        }
    }
    storeSubscriberMetrics(c, slot, recorder, ru_before);
    bench::mem::waitForStop(c->stop);
}

void runRawSeqlockPublisher(
    Control* c,
    std::size_t slot,
    const std::string& id,
    double rate,
    std::uint64_t duration_ns
)
{
    auto shm = bench::PosixShmMapping<RawSeqlockRegion>::create("/aw_bench_memory_seq_" + id);
    auto* reg = shm.get();
    runPacedPublisher(c, slot, rate, duration_ns, [&](std::uint64_t seq) {
        const std::uint64_t ver = reg->seq.load(std::memory_order_relaxed);
        reg->seq.store(ver + 1U, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        const auto tag = static_cast<std::uint8_t>(seq);
        std::atomic_ref<std::uint64_t>(reg->sequence).store(seq, std::memory_order_relaxed);
        std::atomic_ref<std::uint8_t>(reg->payload[0]).store(tag, std::memory_order_relaxed);
        std::atomic_ref<std::uint8_t>(reg->payload[47]).store(tag, std::memory_order_relaxed);
        std::atomic_ref<std::uint64_t>(reg->send_ns)
            .store(bench::nowNs(), std::memory_order_relaxed);
        reg->seq.store(ver + 2U, std::memory_order_release);
        c->sent.fetch_add(1U, std::memory_order_relaxed);
    });
}

void runRawSeqlockSubscriber(
    Control* c,
    std::size_t slot,
    const std::string& id,
    std::uint64_t duration_ns,
    std::uint64_t slow_us
)
{
    if (!waitPublisherReadyOrStop(c, "raw_shm_seqlock"))
    {
        return;
    }
    auto shm = bench::PosixShmMapping<RawSeqlockRegion>::open("/aw_bench_memory_seq_" + id);
    auto* reg = shm.get();
    runPollingSubscriber(c, slot, duration_ns, slow_us, [&](std::uint64_t& seq, std::uint64_t& send) {
        const std::uint64_t s1 = reg->seq.load(std::memory_order_acquire);
        if ((s1 & 1U) != 0U || s1 == 0U)
        {
            return false;
        }
        const std::uint64_t cur_seq =
            std::atomic_ref<std::uint64_t>(reg->sequence).load(std::memory_order_relaxed);
        const std::uint64_t cur_send =
            std::atomic_ref<std::uint64_t>(reg->send_ns).load(std::memory_order_relaxed);
        const std::uint8_t head =
            std::atomic_ref<std::uint8_t>(reg->payload[0]).load(std::memory_order_relaxed);
        const std::uint8_t tail =
            std::atomic_ref<std::uint8_t>(reg->payload[47]).load(std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_acquire);
        const std::uint64_t s2 = reg->seq.load(std::memory_order_relaxed);
        if (s1 != s2)
        {
            return false;
        }
        const auto tag = static_cast<std::uint8_t>(cur_seq);
        if (head != tag || tail != tag)
        {
            throw std::runtime_error("raw_shm_seqlock payload integrity mismatch");
        }
        seq = cur_seq;
        send = cur_send;
        return true;
    });
}

void runPthreadPublisher(
    Control* c,
    std::size_t slot,
    const std::string& id,
    double rate,
    std::uint64_t duration_ns
)
{
    auto shm = bench::PosixShmMapping<PthreadShmRegion>::create("/aw_bench_memory_rw_" + id);
    auto* reg = shm.get();
    bench::initProcessSharedRwLock(reg->lock);
    runPacedPublisher(c, slot, rate, duration_ns, [&](std::uint64_t seq) {
        bench::rwLockWrite(reg->lock);
        reg->sequence = seq;
        reg->payload[0] = static_cast<std::uint8_t>(seq);
        reg->payload[47] = static_cast<std::uint8_t>(seq);
        reg->send_ns = bench::nowNs();
        bench::rwUnlock(reg->lock);
        c->sent.fetch_add(1U, std::memory_order_relaxed);
    });
}

void runPthreadSubscriber(
    Control* c,
    std::size_t slot,
    const std::string& id,
    std::uint64_t duration_ns,
    std::uint64_t slow_us
)
{
    if (!waitPublisherReadyOrStop(c, "pthread_rwlock_shm"))
    {
        return;
    }
    auto shm = bench::PosixShmMapping<PthreadShmRegion>::open("/aw_bench_memory_rw_" + id);
    auto* reg = shm.get();
    runPollingSubscriber(c, slot, duration_ns, slow_us, [&](std::uint64_t& seq, std::uint64_t& send) {
        bench::rwLockRead(reg->lock);
        seq = reg->sequence;
        send = reg->send_ns;
        bench::rwUnlock(reg->lock);
        return true;
    });
}

template<class Msg>
Publisher<Msg> makePublisher(std::string_view topic, std::size_t payload)
{
    if constexpr (std::is_same_v<Msg, VariableMessage>)
    {
        return Publisher<Msg>(topic, sizeof(RawHeader) + payload, 8U);
    }
    else
    {
        (void)payload;
        return Publisher<Msg>(topic, 8U);
    }
}

template<class Msg>
bool publishMessage(
    Publisher<Msg>& pub,
    std::uint64_t seq,
    std::uint64_t epoch,
    std::size_t payload
)
{
    if constexpr (std::is_same_v<Msg, Inline64>)
    {
        (void)payload;
        Msg msg {};
        msg.sequence = seq;
        msg.epoch = epoch;
        msg.payload[0] = static_cast<std::uint8_t>(seq);
        msg.payload[39] = static_cast<std::uint8_t>(seq);
        msg.send_ns = bench::nowNs();
        return pub.publish(msg);
    }
    else
    {
        auto handle = pub.tryLoan();
        if (!handle)
        {
            return false;
        }
        auto* header = handle->template as<RawHeader>();
        header->sequence = seq;
        header->epoch = epoch;
        header->payload_bytes = static_cast<std::uint32_t>(payload);
        auto* bytes = reinterpret_cast<std::uint8_t*>(handle->getData()) + sizeof(RawHeader);
        for (std::size_t i = 0U; i < payload; i += 4096U)
        {
            bytes[i] = static_cast<std::uint8_t>(seq);
        }
        bytes[payload - 1U] = static_cast<std::uint8_t>(seq);
        header->send_ns = bench::nowNs();
        return pub.publish(std::move(*handle), sizeof(RawHeader) + payload);
    }
}

template<class Msg>
void publishWithCleanup(
    Control* c,
    Publisher<Msg>& pub,
    std::uint64_t seq,
    std::uint64_t epoch,
    std::size_t payload,
    bool count_dropped
)
{
    if (publishMessage(pub, seq, epoch, payload))
    {
        c->sent.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    if constexpr (std::is_same_v<Msg, VariableMessage>)
    {
        const auto cleaned = pub.cleanupDeadSubscribers();
        if (cleaned.freed_slots == 0U)
        {
            c->pool_starvation_events.fetch_add(1U, std::memory_order_relaxed);
        }
    }
    if (count_dropped)
    {
        c->dropped.fetch_add(1U, std::memory_order_relaxed);
    }
}

template<class Msg>
void publisherLoop(
    Control* c,
    std::size_t slot,
    std::string_view topic,
    double rate,
    std::uint64_t duration_ns,
    std::size_t payload
)
{
    Publisher<Msg> pub = makePublisher<Msg>(topic, payload);
    runPacedPublisher(c, slot, rate, duration_ns, [&](std::uint64_t seq) {
        publishWithCleanup(c, pub, seq, 1U, payload, true);
    });
}

template<class Msg>
void subscriberLoop(
    Control* c,
    std::size_t slot,
    std::string_view topic,
    ReceivePolicy policy,
    std::uint64_t duration_ns,
    std::uint64_t slow_us
)
{
    if (!waitPublisherReadyOrStop(c, std::string(topic)))
    {
        return;
    }
    Subscriber<Msg> sub(topic, policy);
    runPollingSubscriber(c, slot, duration_ns, slow_us, [&](std::uint64_t& seq, std::uint64_t& send) {
        if constexpr (std::is_same_v<Msg, Inline64>)
        {
            Msg msg {};
            if (!sub.subscribe(msg))
            {
                return false;
            }
            seq = msg.sequence;
            send = msg.send_ns;
            return true;
        }
        else
        {
            auto handle = sub.tryBorrow();
            if (!handle)
            {
                return false;
            }
            const auto* header = handle->template as<RawHeader>();
            if (header == nullptr)
            {
                return false;
            }
            seq = header->sequence;
            send = header->send_ns;
            return true;
        }
    });
}

void runRingWorker(
    Control* c,
    std::size_t slot,
    std::size_t index,
    std::size_t nodes,
    const std::string& id,
    std::size_t payload,
    double rate,
    std::uint64_t duration_ns
)
{
    if (nodes < 2U || nodes > kMaxSlots || index >= nodes
        || payload < kMinPayload || payload > kMaxPayload)
    {
        throw std::runtime_error("invalid ring dimensions");
    }
    const auto out_topic = "bench/memory/" + id + "/ring_" + std::to_string(index);
    const auto in_topic =
        "bench/memory/" + id + "/ring_" + std::to_string((index + nodes - 1U) % nodes);
    Publisher<VariableMessage> pub = makePublisher<VariableMessage>(out_topic, payload);
    c->ready.fetch_add(1U, std::memory_order_release);
    if (!bench::mem::waitAtomicGe(c->ready, nodes, kInitTimeoutNs, &c->stop))
    {
        if (c->stop.load(std::memory_order_acquire) != 0U)
        {
            return;
        }
        throw std::runtime_error("ring publisher barrier timeout");
    }
    Subscriber<VariableMessage> sub(in_topic, ReceivePolicy::Sequential);
    bench::mem::LatencyRecorder recorder;
    c->ready.fetch_add(1U, std::memory_order_release);
    bench::mem::waitForStart(c->start, c->stop);
    const auto ru_before = bench::readRusage();
    bench::mem::PacedSchedule schedule(rate);
    const auto end = bench::nowNs() + duration_ns;
    std::uint64_t seq = 0U;
    std::uint64_t last_seq = 0U;
    while (bench::nowNs() < end && c->stop.load(std::memory_order_acquire) == 0U)
    {
        bool received_any = false;
        while (c->stop.load(std::memory_order_acquire) == 0U)
        {
            auto handle = sub.tryBorrow();
            if (!handle)
            {
                break;
            }
            received_any = true;
            const auto* header = handle->template as<RawHeader>();
            if (header != nullptr && header->sequence > last_seq && header->send_ns != 0U)
            {
                recordReceivedSample(c, recorder, last_seq, header->sequence, header->send_ns);
            }
            handle.reset();
        }
        const std::uint64_t now = bench::nowNs();
        if (now >= schedule.nextDeadline() && c->stop.load(std::memory_order_acquire) == 0U)
        {
            publishWithCleanup(c, pub, ++seq, 1U, payload, true);
            (void)schedule.advance(now);
        }
        if (!received_any && bench::nowNs() < schedule.nextDeadline())
        {
            ::usleep(50);
        }
    }
    if (recorder.count() > 0U)
    {
        c->nodes_up.fetch_add(1U, std::memory_order_relaxed);
    }
    c->missed_ticks.fetch_add(schedule.missedTicks(), std::memory_order_relaxed);
    storeSubscriberMetrics(c, slot, recorder, ru_before);
    bench::mem::waitForStop(c->stop);
}

int childMain(int argc, char** argv)
{
    const auto role = bench::mem::argString(argc, argv, "--role");
    const auto path = bench::mem::argString(argc, argv, "--coord");
    auto cm = bench::mem::CoordMapping<Control>::open(path);
    auto* c = cm.get();
    const auto transport = bench::mem::argString(argc, argv, "--transport", "miniAWARCH_ipc");
    if (!isSupportedTransport(transport))
    {
        throw std::runtime_error("unsupported transport: " + transport);
    }
    const auto topic = bench::mem::argString(argc, argv, "--topic");
    const auto id = bench::mem::argString(argc, argv, "--id");
    const auto payload = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--payload", 64U));
    const auto rate = bench::mem::argDouble(argc, argv, "--rate", 100.0);
    const auto duration = bench::mem::argDouble(argc, argv, "--duration-s", 1.0);
    const auto slot = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--slot", 0U));
    if (!(rate > 0.0) || duration < 0.0 || payload < kMinPayload || payload > kMaxPayload
        || slot >= kMaxSlots)
    {
        throw std::runtime_error("invalid child benchmark parameters");
    }
    const auto duration_ns = static_cast<std::uint64_t>(duration * 1e9);
    const auto slow_us = bench::mem::argU64(argc, argv, "--sub-delay-ms", 0U) * 1000ULL;
    if (transport == "miniAWARCH_ipc_mlock")
    {
        mar::osal::lockProcessMemory();
    }
    const std::string default_policy =
        transport == "miniAWARCH_ipc_latest" ? "latest" : "sequential";
    const auto policy = parsePolicy(bench::mem::argString(argc, argv, "--policy", default_policy));

    if (bench::mem::hasArg(argc, argv, "--ring-worker"))
    {
        if (!isMiniAwarchTransport(transport))
        {
            throw std::runtime_error("ring mode is unsupported for baseline transport: " + transport);
        }
        const auto index = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--index", 0U));
        const auto nodes = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--nodes", 2U));
        runRingWorker(c, slot, index, nodes, id, payload, rate, duration_ns);
        return 0;
    }

    if (transport == "raw_shm_seqlock" || transport == "pthread_rwlock_shm")
    {
        if (payload != 64U)
        {
            throw std::runtime_error(transport + " supports 64-byte baseline payloads only");
        }
        const bool seqlock = transport == "raw_shm_seqlock";
        if (role == "publisher")
        {
            if (seqlock)
            {
                runRawSeqlockPublisher(c, slot, id, rate, duration_ns);
            }
            else
            {
                runPthreadPublisher(c, slot, id, rate, duration_ns);
            }
            return 0;
        }
        if (role == "subscriber")
        {
            if (seqlock)
            {
                runRawSeqlockSubscriber(c, slot, id, duration_ns, slow_us);
            }
            else
            {
                runPthreadSubscriber(c, slot, id, duration_ns, slow_us);
            }
            return 0;
        }
        throw std::runtime_error("unknown worker role: " + role);
    }

    if (role == "publisher")
    {
        if (payload == 64U)
        {
            publisherLoop<Inline64>(c, slot, topic, rate, duration_ns, payload);
        }
        else
        {
            publisherLoop<VariableMessage>(c, slot, topic, rate, duration_ns, payload);
        }
        return 0;
    }
    if (role == "subscriber")
    {
        if (payload == 64U)
        {
            subscriberLoop<Inline64>(c, slot, topic, policy, duration_ns, slow_us);
        }
        else
        {
            subscriberLoop<VariableMessage>(c, slot, topic, policy, duration_ns, slow_us);
        }
        return 0;
    }
    throw std::runtime_error("unknown worker role: " + role);
}

template<class Msg>
void churnPublisherLoop(
    Control* c,
    std::string_view topic,
    double rate,
    std::size_t payload,
    std::uint64_t epoch
)
{
    Publisher<Msg> pub = makePublisher<Msg>(topic, payload);
    c->churn_ready.fetch_add(1U, std::memory_order_release);
    bench::mem::waitForStart(c->start, c->stop);
    bench::mem::PacedSchedule schedule(rate);
    std::uint64_t seq = 1U;
    while (c->stop.load(std::memory_order_acquire) == 0U)
    {
        publishWithCleanup(c, pub, seq++, epoch, payload, false);
        (void)schedule.waitNext(&c->stop);
    }
}

template<class Msg>
std::unique_ptr<Subscriber<Msg>> openChurnSubscriber(Control* c, std::string_view topic)
{
    const auto deadline = bench::nowNs() + kReadyTimeoutNs;
    while (bench::nowNs() < deadline && c->stop.load(std::memory_order_acquire) == 0U)
    {
        try
        {
            return std::make_unique<Subscriber<Msg>>(topic, ReceivePolicy::Sequential);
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
    return nullptr;
}

template<class Msg>
int churnSubscriberMain(
    Control* c,
    std::string_view topic,
    std::string_view mode,
    std::uint64_t target
)
{
    auto sub = openChurnSubscriber<Msg>(c, topic);
    if (!sub)
    {
        return c->stop.load(std::memory_order_acquire) == 0U ? 2 : 0;
    }
    c->churn_ready.fetch_add(1U, std::memory_order_release);
    bench::mem::waitForStart(c->start, c->stop);
    std::uint64_t received = 0U;
    while (c->stop.load(std::memory_order_acquire) == 0U)
    {
        if (!sub->isSessionOk())
        {
            (void)sub->tryReconnect();
        }
        std::uint64_t msg_epoch = 0U;
        bool got_msg = false;
        if constexpr (std::is_same_v<Msg, Inline64>)
        {
            Msg msg {};
            if (sub->subscribe(msg))
            {
                msg_epoch = msg.epoch;
                got_msg = true;
                if (mode == "hold")
                {
                    c->churn_holding.store(1U, std::memory_order_release);
                    bench::mem::waitForStop(c->stop);
                    return 0;
                }
            }
        }
        else
        {
            auto handle = sub->tryBorrow();
            if (handle)
            {
                const auto* header = handle->template as<RawHeader>();
                msg_epoch = header != nullptr ? header->epoch : 0U;
                got_msg = true;
                if (mode == "hold")
                {
                    c->churn_holding.store(1U, std::memory_order_release);
                    bench::mem::waitForStop(c->stop);
                    return 0;
                }
            }
        }
        if (got_msg)
        {
            ++received;
            c->churn_received.fetch_add(1U, std::memory_order_relaxed);
            c->received.fetch_add(1U, std::memory_order_relaxed);
            if (msg_epoch >= c->active_epoch.load(std::memory_order_acquire))
            {
                c->churn_epoch_received.fetch_add(1U, std::memory_order_release);
            }
            if (mode == "once" && received >= target)
            {
                c->churn_done.fetch_add(1U, std::memory_order_release);
                return 0;
            }
        }
        else
        {
            bench::cpuPause();
        }
    }
    return 0;
}

int churnChildMain(int argc, char** argv)
{
    auto cm = bench::mem::CoordMapping<Control>::open(bench::mem::argString(argc, argv, "--coord"));
    auto* c = cm.get();
    const auto transport = bench::mem::argString(argc, argv, "--transport", "miniAWARCH_ipc");
    if (!isMiniAwarchTransport(transport))
    {
        throw std::runtime_error("unsupported churn transport: " + transport);
    }
    if (transport == "miniAWARCH_ipc_mlock")
    {
        mar::osal::lockProcessMemory();
    }
    const auto topic = bench::mem::argString(argc, argv, "--topic");
    const auto payload =
        static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--payload", 1048576U));
    const auto rate = bench::mem::argDouble(argc, argv, "--rate", 100.0);
    const auto epoch = bench::mem::argU64(argc, argv, "--epoch", 1U);
    const auto role = bench::mem::argString(argc, argv, "--churn-role");
    if (payload < kMinPayload || payload > kMaxPayload || !(rate > 0.0))
    {
        throw std::runtime_error("invalid churn child parameters");
    }
    if (role == "pub")
    {
        if (payload <= 64U)
        {
            churnPublisherLoop<Inline64>(c, topic, rate, payload, epoch);
        }
        else
        {
            churnPublisherLoop<VariableMessage>(c, topic, rate, payload, epoch);
        }
        return 0;
    }
    if (role != "sub_hold" && role != "sub_once" && role != "live_sub")
    {
        throw std::runtime_error("unknown churn child role: " + role);
    }
    const auto target = bench::mem::argU64(argc, argv, "--target", kChurnConfirmFrames);
    const std::string_view sub_mode =
        role == "sub_hold" ? "hold" : (role == "sub_once" ? "once" : "live");
    if (payload <= 64U)
    {
        return churnSubscriberMain<Inline64>(c, topic, sub_mode, target);
    }
    return churnSubscriberMain<VariableMessage>(c, topic, sub_mode, target);
}

struct ChurnStats {
    std::uint64_t completed { 0 };
    std::uint64_t reclaimed { 0 };
    double reconnect_total_ms { 0.0 };
    double reconnect_max_ms { 0.0 };

    void recordSuccess(double cycle_ms) noexcept
    {
        ++completed;
        ++reclaimed;
        reconnect_total_ms += cycle_ms;
        reconnect_max_ms = std::max(reconnect_max_ms, cycle_ms);
    }
};

void runGracefulCycle(
    Control* c,
    const std::string& exe,
    const std::vector<std::string>& sub_args,
    ChurnStats& stats
)
{
    c->churn_received.store(0U, std::memory_order_release);
    c->churn_done.store(0U, std::memory_order_release);
    const auto started = bench::nowNs();
    const auto ready_before = c->churn_ready.load(std::memory_order_acquire);
    bench::ChildReaper local_reaper;
    const pid_t child = bench::spawnSelf(exe, sub_args);
    local_reaper.add(child);
    if (!bench::mem::waitAtomicGe(
            c->churn_ready,
            ready_before + 1U,
            kReadyTimeoutNs,
            &c->stop,
            &local_reaper,
            "churn_graceful_ready"
        ))
    {
        throw std::runtime_error("graceful subscriber startup timeout");
    }
    const bool done = bench::mem::waitAtomicGe(c->churn_done, 1U, kReadyTimeoutNs, &c->stop);
    if (!done)
    {
        local_reaper.killAndReapAll();
        return;
    }
    local_reaper.remove(child);
    int status = 0;
    (void)bench::waitPidRetry(child, status);
    if (WIFEXITED(status) && WEXITSTATUS(status) == 0
        && c->churn_received.load(std::memory_order_acquire) >= kChurnConfirmFrames)
    {
        stats.recordSuccess(static_cast<double>(bench::nowNs() - started) / 1e6);
    }
}

void runSubKillCycle(
    Control* c,
    const std::string& exe,
    const std::vector<std::string>& hold_args,
    const std::vector<std::string>& once_args,
    ChurnStats& stats
)
{
    c->churn_received.store(0U, std::memory_order_release);
    c->churn_holding.store(0U, std::memory_order_release);
    const auto started = bench::nowNs();
    const auto ready_before = c->churn_ready.load(std::memory_order_acquire);
    {
        bench::ChildReaper hold_reaper;
        const pid_t child = bench::spawnSelf(exe, hold_args);
        hold_reaper.add(child);
        if (!bench::mem::waitAtomicGe(
                c->churn_ready,
                ready_before + 1U,
                kReadyTimeoutNs,
                &c->stop,
                &hold_reaper,
                "churn_sub_hold_ready"
            )
            || !bench::mem::waitAtomicGe(
                c->churn_holding,
                1U,
                kReadyTimeoutNs,
                &c->stop,
                &hold_reaper,
                "churn_sub_hold_acquire"
            ))
        {
            throw std::runtime_error("holding subscriber did not acquire a slot");
        }
        hold_reaper.killAndReapAll();
    }

    c->churn_received.store(0U, std::memory_order_release);
    c->churn_done.store(0U, std::memory_order_release);
    const auto repl_ready = c->churn_ready.load(std::memory_order_acquire);
    bench::ChildReaper repl_reaper;
    const pid_t replacement = bench::spawnSelf(exe, once_args);
    repl_reaper.add(replacement);
    const bool ready_ok =
        bench::mem::waitAtomicGe(c->churn_ready, repl_ready + 1U, kReadyTimeoutNs, &c->stop);
    const bool recv_ok = ready_ok
        && bench::mem::waitAtomicGe(c->churn_done, 1U, kReadyTimeoutNs, &c->stop);
    if (!recv_ok)
    {
        repl_reaper.killAndReapAll();
        c->pool_starvation_events.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    repl_reaper.remove(replacement);
    int status = 0;
    (void)bench::waitPidRetry(replacement, status);
    if (WIFEXITED(status) && WEXITSTATUS(status) == 0
        && c->churn_received.load(std::memory_order_acquire) >= kChurnConfirmFrames)
    {
        stats.recordSuccess(static_cast<double>(bench::nowNs() - started) / 1e6);
    }
    else
    {
        c->pool_starvation_events.fetch_add(1U, std::memory_order_relaxed);
    }
}

void runPubKillCycle(
    Control* c,
    const std::string& exe,
    const std::function<std::vector<std::string>(std::uint64_t)>& make_pub_args,
    bench::ChildReaper& reaper,
    pid_t& pub,
    std::uint64_t& epoch,
    ChurnStats& stats
)
{
    const auto before = c->churn_received.load(std::memory_order_acquire);
    if (!bench::mem::waitAtomicGe(
            c->churn_received,
            before + 5U,
            kReadyTimeoutNs,
            &c->stop,
            &reaper,
            "churn_pub_kill_pre"
        ))
    {
        throw std::runtime_error("subscriber did not receive before publisher kill");
    }
    (void)::kill(pub, SIGKILL);
    int status = 0;
    (void)bench::waitPidRetry(pub, status);
    const auto started = bench::nowNs();
    ++epoch;
    c->churn_epoch_received.store(0U, std::memory_order_release);
    c->active_epoch.store(epoch, std::memory_order_release);
    const auto repl_ready = c->churn_ready.load(std::memory_order_acquire);
    const pid_t next_pub = bench::spawnSelf(exe, make_pub_args(epoch));
    reaper.replace(pub, next_pub);
    pub = next_pub;
    if (!bench::mem::waitAtomicGe(
            c->churn_ready,
            repl_ready + 1U,
            kReadyTimeoutNs,
            &c->stop,
            &reaper,
            "churn_pub_kill_ready"
        ))
    {
        throw std::runtime_error("replacement publisher startup timeout");
    }
    const bool ok = bench::mem::waitAtomicGe(
        c->churn_epoch_received,
        kChurnConfirmFrames,
        kReadyTimeoutNs,
        &c->stop,
        &reaper,
        "churn_pub_kill_reconnect"
    );
    const double reconnect_ms = static_cast<double>(bench::nowNs() - started) / 1e6;
    if (ok)
    {
        stats.recordSuccess(reconnect_ms);
    }
    else
    {
        c->pool_starvation_events.fetch_add(1U, std::memory_order_relaxed);
    }
}

int churnMain(int argc, char** argv, const std::string& exe)
{
    const auto id = bench::mem::argString(argc, argv, "--id", std::to_string(::getpid()));
    const auto transport = bench::mem::argString(argc, argv, "--transport", "miniAWARCH_ipc");
    const auto kind = bench::mem::argString(argc, argv, "--kind", "graceful");
    const auto cycles = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--cycles", 3U));
    const auto payload =
        static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--payload", 1048576U));
    const auto rate = bench::mem::argDouble(argc, argv, "--rate", 100.0);
    if (!isMiniAwarchTransport(transport))
    {
        throw std::runtime_error("unsupported churn transport: " + transport);
    }
    if (!isValidChurnKind(kind))
    {
        throw std::runtime_error("unknown churn kind: " + kind);
    }
    if (payload < kMinPayload || payload > kMaxPayload || !(rate > 0.0))
    {
        throw std::runtime_error("invalid churn dimensions");
    }
    const auto topic = "bench/memory/churn/" + id;
    const auto path = bench::scratchDir() + "/coord/coord_memory_churn_"
        + std::to_string(::getpid()) + "_" + id + ".bin";
    auto cm = bench::mem::CoordMapping<Control>::create(path);
    auto* c = cm.get();
    bench::ChildReaper reaper(&c->stop);

    auto make_pub_args = [&](std::uint64_t epoch) {
        return std::vector<std::string> {
            "--churn-child", "--churn-role", "pub", "--coord", path, "--transport", transport,
            "--topic", topic, "--payload", std::to_string(payload), "--rate", std::to_string(rate),
            "--epoch", std::to_string(epoch)
        };
    };
    auto make_sub_args = [&](std::string role, std::uint64_t target) {
        return std::vector<std::string> {
            "--churn-child", "--churn-role", std::move(role), "--coord", path,
            "--transport", transport, "--topic", topic, "--payload", std::to_string(payload),
            "--target", std::to_string(target)
        };
    };

    const auto disc_start = bench::nowNs();
    std::uint64_t epoch = 1U;
    c->active_epoch.store(epoch, std::memory_order_release);
    pid_t pub = bench::spawnSelf(exe, make_pub_args(epoch));
    reaper.add(pub);
    if (!bench::mem::waitAtomicGe(
            c->churn_ready,
            1U,
            kReadyTimeoutNs,
            &c->stop,
            &reaper,
            "churn_pub_init"
        ))
    {
        throw std::runtime_error("churn publisher startup timeout");
    }
    if (kind == "pub_kill")
    {
        reaper.add(bench::spawnSelf(exe, make_sub_args("live_sub", 0U)));
        if (!bench::mem::waitAtomicGe(
                c->churn_ready,
                2U,
                kReadyTimeoutNs,
                &c->stop,
                &reaper,
                "churn_sub_init"
            ))
        {
            throw std::runtime_error("churn subscriber startup timeout");
        }
    }
    const double disc_ms = static_cast<double>(bench::nowNs() - disc_start) / 1e6;
    std::cout << "CASE_READY pidlist=" << bench::mem::formatPidList(reaper.pids())
              << " discovery_ms=" << std::fixed << std::setprecision(3) << disc_ms << std::endl;

    const bool handshake = bench::mem::hasArg(argc, argv, "--handshake");
    if (handshake)
    {
        bench::mem::expectHandshakeCommand("GO");
    }
    std::cout << "CASE_ACTIVE" << std::endl;
    c->start.store(1U, std::memory_order_release);

    if (kind == "pub_kill"
        && !bench::mem::waitAtomicGe(
            c->sent,
            5U,
            kReadyTimeoutNs,
            &c->stop,
            &reaper,
            "churn_pub_send"
        ))
    {
        throw std::runtime_error("churn publisher did not publish after GO");
    }

    ChurnStats stats;
    const auto once_args = make_sub_args("sub_once", kChurnConfirmFrames);
    const auto hold_args = make_sub_args("sub_hold", 1U);
    for (std::size_t cycle = 0U; cycle < cycles; ++cycle)
    {
        if (kind == "graceful")
        {
            runGracefulCycle(c, exe, once_args, stats);
        }
        else if (kind == "sub_kill")
        {
            runSubKillCycle(c, exe, hold_args, once_args, stats);
        }
        else
        {
            runPubKillCycle(c, exe, make_pub_args, reaper, pub, epoch, stats);
        }
    }

    std::cout << "CASE_STEADY_END pidlist=" << bench::mem::formatPidList(reaper.pids()) << std::endl;
    if (handshake)
    {
        bench::mem::expectHandshakeCommand("STOP");
    }
    const bool clean = reaper.reapGraceful();
    const double success_pct = cycles == 0U
        ? 100.0
        : 100.0 * static_cast<double>(stats.reclaimed) / static_cast<double>(cycles);
    const double avg_ms = stats.completed == 0U
        ? 0.0
        : stats.reconnect_total_ms / static_cast<double>(stats.completed);
    std::cout << "CASE_DONE completed_cycles=" << stats.completed
              << " reclaim_success_pct=" << std::fixed << std::setprecision(2) << success_pct
              << " avg_reconnect_ms=" << std::setprecision(3) << avg_ms
              << " max_reconnect_ms=" << stats.reconnect_max_ms
              << " pool_starvation_events="
              << c->pool_starvation_events.load(std::memory_order_acquire)
              << " sent=" << c->sent.load(std::memory_order_acquire)
              << " received=" << c->received.load(std::memory_order_acquire) << std::endl;
    return clean && stats.completed == cycles ? 0 : 2;
}

void printDone(const Control* c, std::size_t slots)
{
    std::uint64_t p50 = 0U;
    std::uint64_t p99 = 0U;
    std::uint64_t p999 = 0U;
    std::uint64_t max = 0U;
    std::uint64_t first = 0U;
    std::uint64_t last = 0U;
    std::uint64_t pmin = 0U;
    std::uint64_t smin = 0U;
    std::uint64_t pmaj = 0U;
    std::uint64_t smaj = 0U;
    std::uint64_t pu = 0U;
    std::uint64_t pa = 0U;
    std::uint64_t su = 0U;
    std::uint64_t sa = 0U;
    for (std::size_t i = 0U; i < slots; ++i)
    {
        const auto& s = c->slots[i];
        p50 = std::max(p50, s.p50_ns.load(std::memory_order_acquire));
        p99 = std::max(p99, s.p99_ns.load(std::memory_order_acquire));
        p999 = std::max(p999, s.p999_ns.load(std::memory_order_acquire));
        max = std::max(max, s.max_ns.load(std::memory_order_acquire));
        first = std::max(first, s.p99_first_ns.load(std::memory_order_acquire));
        last = std::max(last, s.p99_last_ns.load(std::memory_order_acquire));
        pmin += s.pub_minflt.load(std::memory_order_acquire);
        smin += s.sub_minflt.load(std::memory_order_acquire);
        pmaj += s.pub_majflt.load(std::memory_order_acquire);
        smaj += s.sub_majflt.load(std::memory_order_acquire);
        pu += s.pub_uordblks_kb.load(std::memory_order_acquire);
        pa += s.pub_arena_kb.load(std::memory_order_acquire);
        su += s.sub_uordblks_kb.load(std::memory_order_acquire);
        sa += s.sub_arena_kb.load(std::memory_order_acquire);
    }
    std::cout << "CASE_DONE nodes_up=" << c->nodes_up.load(std::memory_order_acquire)
              << " sent=" << c->sent.load(std::memory_order_acquire)
              << " received=" << c->received.load(std::memory_order_acquire)
              << " dropped=" << c->dropped.load(std::memory_order_acquire)
              << " missed=" << c->missed.load(std::memory_order_acquire)
              << " missed_ticks=" << c->missed_ticks.load(std::memory_order_acquire)
              << " p50_ns=" << p50 << " p99_ns=" << p99 << " p999_ns=" << p999
              << " max_ns=" << max << " p99_first_ns=" << first << " p99_last_ns=" << last
              << " pub_minflt=" << pmin << " sub_minflt=" << smin
              << " pub_majflt=" << pmaj << " sub_majflt=" << smaj
              << " pub_uordblks_kb=" << pu << " pub_arena_kb=" << pa
              << " sub_uordblks_kb=" << su << " sub_arena_kb=" << sa << std::endl;
}

int parentMain(int argc, char** argv, const std::string& exe)
{
    if (bench::mem::hasArg(argc, argv, "--mem-churn"))
    {
        return churnMain(argc, argv, exe);
    }
    const bool ring = bench::mem::hasArg(argc, argv, "--mem-ring");
    const auto id = bench::mem::argString(argc, argv, "--id", std::to_string(::getpid()));
    const auto transport = bench::mem::argString(argc, argv, "--transport", "miniAWARCH_ipc");
    if (!isSupportedTransport(transport))
    {
        throw std::runtime_error("unsupported transport: " + transport);
    }
    const std::size_t count = ring
        ? static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--nodes", 2U))
        : static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--subs", 1U)) + 1U;
    const double duration = bench::mem::argDouble(argc, argv, "--duration-s", 1.0);
    const double rate = bench::mem::argDouble(argc, argv, "--rate", 100.0);
    const std::size_t payload =
        static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--payload", 64U));
    const std::string default_policy =
        transport == "miniAWARCH_ipc_latest" ? "latest" : "sequential";
    const auto policy = bench::mem::argString(argc, argv, "--policy", default_policy);
    (void)parsePolicy(policy);
    const auto sub_delay = bench::mem::argU64(argc, argv, "--sub-delay-ms", 0U);
    if (payload < kMinPayload || payload > kMaxPayload || count < 2U || count > kMaxSlots
        || !(rate > 0.0) || duration < 0.0)
    {
        throw std::runtime_error("invalid benchmark dimensions");
    }

    const auto path =
        bench::scratchDir() + "/coord/coord_" + std::to_string(::getpid()) + "_" + id + ".bin";
    auto cm = bench::mem::CoordMapping<Control>::create(path);
    auto* c = cm.get();
    bench::ChildReaper reaper(&c->stop);

    const auto disc_start = bench::nowNs();
    for (std::size_t i = 0U; i < count; ++i)
    {
        std::vector<std::string> child_args;
        if (ring)
        {
            child_args = {
                "--ring-worker", "--coord", path, "--transport", transport,
                "--payload", std::to_string(payload), "--rate", std::to_string(rate),
                "--duration-s", std::to_string(duration), "--slot", std::to_string(i),
                "--id", id, "--index", std::to_string(i), "--nodes", std::to_string(count)
            };
        }
        else
        {
            child_args = {
                "--role", i == 0U ? "publisher" : "subscriber", "--coord", path,
                "--transport", transport, "--topic", "bench/memory/" + id,
                "--payload", std::to_string(payload), "--rate", std::to_string(rate),
                "--duration-s", std::to_string(duration), "--slot", std::to_string(i),
                "--id", id, "--policy", policy
            };
            if (i != 0U)
            {
                child_args.push_back("--sub-delay-ms");
                child_args.push_back(std::to_string(sub_delay));
            }
        }
        reaper.add(bench::spawnSelf(exe, child_args));
    }

    const std::uint64_t expected_ready = ring ? count * 2U : count;
    if (!bench::mem::waitAtomicGe(
            c->ready,
            expected_ready,
            kInitTimeoutNs,
            &c->stop,
            &reaper,
            "worker_init"
        ))
    {
        throw std::runtime_error("worker initialization failed or timed out");
    }
    const double disc_ms = static_cast<double>(bench::nowNs() - disc_start) / 1e6;
    std::cout << "CASE_READY pidlist=" << bench::mem::formatPidList(reaper.pids())
              << " discovery_ms=" << std::fixed << std::setprecision(3) << disc_ms << std::endl;

    const bool handshake = bench::mem::hasArg(argc, argv, "--handshake");
    const bool active = bench::mem::awaitGoOrStop(handshake);
    if (active)
    {
        std::cout << "CASE_ACTIVE" << std::endl;
        c->start.store(1U, std::memory_order_release);
        bench::mem::pauseUntil(
            bench::nowNs() + static_cast<std::uint64_t>(duration * 1e9) + 100'000'000ULL,
            &c->stop
        );
        std::cout << "CASE_STEADY_END pidlist=" << bench::mem::formatPidList(reaper.pids())
                  << std::endl;
        if (handshake)
        {
            bench::mem::expectHandshakeCommand("STOP");
        }
    }

    const std::size_t live_workers = reaper.countAlive();
    const bool workers_clean = reaper.reapGraceful();
    if (!ring)
    {
        c->nodes_up.store(live_workers, std::memory_order_release);
    }
    printDone(c, count);
    return workers_clean ? 0 : 2;
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (bench::mem::hasArg(argc, argv, "--churn-child"))
        {
            return churnChildMain(argc, argv);
        }
        if (bench::mem::hasArg(argc, argv, "--role")
            || bench::mem::hasArg(argc, argv, "--ring-worker"))
        {
            return childMain(argc, argv);
        }
        return parentMain(argc, argv, argv[0]);
    }
    catch (const std::exception& e)
    {
        std::cerr << "memory_case_error=" << e.what() << std::endl;
        return 1;
    }
    catch (...)
    {
        std::cerr << "memory_case_error=unknown exception" << std::endl;
        return 1;
    }
}
