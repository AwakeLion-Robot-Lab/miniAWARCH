#include "mem_bench.hpp"
#include "mem_common.hpp"

#include <rcl/subscription.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/wait_set.hpp>
#include <ros2_bench_msgs/msg/pod1m.hpp>
#include <ros2_bench_msgs/msg/pod256.hpp>
#include <ros2_bench_msgs/msg/pod4m.hpp>
#include <ros2_bench_msgs/msg/pod64.hpp>
#include <ros2_bench_msgs/msg/pod64k.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <functional>
#include <iomanip>
#include <iostream>
#include <memory>
#include <signal.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <unistd.h>
#include <vector>

namespace {

using namespace std::chrono_literals;
using ros2_bench_msgs::msg::Pod1m;
using ros2_bench_msgs::msg::Pod256;
using ros2_bench_msgs::msg::Pod4m;
using ros2_bench_msgs::msg::Pod64;
using ros2_bench_msgs::msg::Pod64k;

constexpr std::size_t kMaxWorkers = 32U;
constexpr std::uint64_t kChurnConfirmFrames = 10U;
constexpr std::uint64_t kChurnTimeoutNs = 20'000'000'000ULL;
constexpr std::uint64_t kGracefulReapNs = 3'000'000'000ULL;

struct WorkerSlot {
    std::atomic<std::uint64_t> p50_ns { 0 };
    std::atomic<std::uint64_t> p99_ns { 0 };
    std::atomic<std::uint64_t> p999_ns { 0 };
    std::atomic<std::uint64_t> max_ns { 0 };
    std::atomic<std::uint64_t> p99_first_ns { 0 };
    std::atomic<std::uint64_t> p99_last_ns { 0 };
    std::atomic<std::uint64_t> minflt { 0 };
    std::atomic<std::uint64_t> majflt { 0 };
    std::atomic<std::uint64_t> uordblks_kb { 0 };
    std::atomic<std::uint64_t> arena_kb { 0 };
    std::atomic<std::uint64_t> done { 0 };
};

struct alignas(64) Coord {
    std::atomic<std::uint64_t> ready { 0 };
    std::atomic<std::uint64_t> start { 0 };
    std::atomic<std::uint64_t> stop { 0 };
    std::atomic<std::uint64_t> nodes_up { 0 };
    std::atomic<std::uint64_t> sent { 0 };
    std::atomic<std::uint64_t> received { 0 };
    std::atomic<std::uint64_t> dropped { 0 };
    std::atomic<std::uint64_t> missed { 0 };
    std::atomic<std::uint64_t> missed_ticks { 0 };
    std::atomic<std::uint64_t> churn_received { 0 };
    std::atomic<std::uint64_t> churn_epoch_received { 0 };
    std::atomic<std::uint64_t> active_epoch { 0 };
    std::atomic<std::uint64_t> sub_holding { 0 };
    std::atomic<std::uint64_t> pool_starvation_events { 0 };
    std::atomic<std::uint64_t> pub_minflt { 0 };
    std::atomic<std::uint64_t> pub_majflt { 0 };
    std::atomic<std::uint64_t> pub_uordblks_kb { 0 };
    std::atomic<std::uint64_t> pub_arena_kb { 0 };
    std::array<WorkerSlot, kMaxWorkers> workers {};
};
static_assert(sizeof(Coord) <= 16384U);

bool isValidChurnKind(std::string_view kind) noexcept
{
    return kind == "graceful" || kind == "sub_kill" || kind == "pub_kill";
}

template<class M>
void touchPayloadAndStamp(M& msg, std::uint64_t seq, std::uint64_t epoch) noexcept
{
    msg.seq = seq;
    const auto tag = static_cast<std::uint8_t>(seq & 0xFFU);
    for (std::size_t off = 0U; off < msg.data.size(); off += 4096U)
    {
        msg.data[off] = tag;
    }
    msg.data[msg.data.size() - 1U] = tag;
    std::memcpy(msg.data.data(), &epoch, sizeof(epoch));
    msg.send_ns = bench::nowNs();
}

template<class M>
std::uint64_t readEpoch(const M& msg) noexcept
{
    std::uint64_t epoch = 0U;
    std::memcpy(&epoch, msg.data.data(), sizeof(epoch));
    return epoch;
}

template<class M>
void publishTyped(
    const typename rclcpp::Publisher<M>::SharedPtr& pub,
    M& scratch_tx,
    bool loan,
    std::uint64_t seq,
    std::uint64_t epoch
)
{
    if (loan)
    {
        if (!pub->can_loan_messages())
        {
            throw std::runtime_error(
                "FastDDS loaned messages unavailable while --loan was requested"
            );
        }
        auto loaned = pub->borrow_loaned_message();
        touchPayloadAndStamp(loaned.get(), seq, epoch);
        pub->publish(std::move(loaned));
        return;
    }
    touchPayloadAndStamp(scratch_tx, seq, epoch);
    pub->publish(scratch_tx);
}

struct ReceivedFrame {
    std::uint64_t seq { 0 };
    std::uint64_t send_ns { 0 };
    std::uint64_t epoch { 0 };
};

template<class M>
bool tryTakeFrame(
    const typename rclcpp::Subscription<M>::SharedPtr& sub,
    M& scratch_rx,
    bool loan,
    ReceivedFrame& out
)
{
    if (loan)
    {
        if (!sub->can_loan_messages())
        {
            throw std::runtime_error(
                "subscriber loaned messages unavailable while --loan was requested"
            );
        }
        void* loaned_ptr = nullptr;
        rmw_message_info_t rmw_info = rmw_get_zero_initialized_message_info();
        const rcl_ret_t ret = ::rcl_take_loaned_message(
            sub->get_subscription_handle().get(),
            &loaned_ptr,
            &rmw_info,
            nullptr
        );
        if (ret == RCL_RET_SUBSCRIPTION_TAKE_FAILED)
        {
            return false;
        }
        if (ret != RCL_RET_OK || loaned_ptr == nullptr)
        {
            throw std::runtime_error(
                "rcl_take_loaned_message failed: rc=" + std::to_string(ret)
            );
        }
        const auto* msg = static_cast<const M*>(loaned_ptr);
        out.seq = msg->seq;
        out.send_ns = msg->send_ns;
        out.epoch = readEpoch(*msg);
        volatile std::uint8_t sink = msg->data[msg->data.size() - 1U];
        (void)sink;
        const rcl_ret_t rel = ::rcl_return_loaned_message_from_subscription(
            sub->get_subscription_handle().get(),
            loaned_ptr
        );
        if (rel != RCL_RET_OK)
        {
            throw std::runtime_error("rcl_return_loaned_message_from_subscription failed");
        }
        return true;
    }
    rclcpp::MessageInfo info;
    if (!sub->take(scratch_rx, info))
    {
        return false;
    }
    out.seq = scratch_rx.seq;
    out.send_ns = scratch_rx.send_ns;
    out.epoch = readEpoch(scratch_rx);
    return true;
}

void recordRos2Sample(
    Coord* c,
    bench::mem::LatencyRecorder& recorder,
    std::uint64_t& last_seq,
    const ReceivedFrame& frame
) noexcept
{
    const auto now = bench::nowNs();
    if (now >= frame.send_ns)
    {
        recorder.record(now - frame.send_ns);
    }
    c->received.fetch_add(1U, std::memory_order_relaxed);
    if (last_seq > 0U && frame.seq > last_seq + 1U)
    {
        c->missed.fetch_add(frame.seq - last_seq - 1U, std::memory_order_relaxed);
    }
    last_seq = frame.seq;
}

void storeWorkerSummary(
    Coord* c,
    std::size_t slot,
    bench::mem::LatencyRecorder& recorder,
    const bench::RusageSnap& ru_before
)
{
    auto& w = c->workers[slot];
    const auto s = recorder.summarize();
    w.p50_ns.store(s.p50_ns, std::memory_order_release);
    w.p99_ns.store(s.p99_ns, std::memory_order_release);
    w.p999_ns.store(s.p999_ns, std::memory_order_release);
    w.max_ns.store(s.max_ns, std::memory_order_release);
    w.p99_first_ns.store(s.p99_first_ns, std::memory_order_release);
    w.p99_last_ns.store(s.p99_last_ns, std::memory_order_release);
    const auto pm = bench::mem::captureProcessMetrics(ru_before);
    w.minflt.store(pm.minflt, std::memory_order_release);
    w.majflt.store(pm.majflt, std::memory_order_release);
    w.uordblks_kb.store(pm.uordblks_kb, std::memory_order_release);
    w.arena_kb.store(pm.arena_kb, std::memory_order_release);
}

void emitDone(const Coord& c, std::size_t worker_count)
{
    std::uint64_t p50 = 0U;
    std::uint64_t p99 = 0U;
    std::uint64_t p999 = 0U;
    std::uint64_t max_ns = 0U;
    std::uint64_t first = 0U;
    std::uint64_t last = 0U;
    std::uint64_t sub_min = 0U;
    std::uint64_t sub_maj = 0U;
    std::uint64_t sub_u = 0U;
    std::uint64_t sub_a = 0U;
    const std::size_t counted = std::min(worker_count, kMaxWorkers);
    for (std::size_t i = 0U; i < counted; ++i)
    {
        const auto& w = c.workers[i];
        p50 = std::max(p50, w.p50_ns.load(std::memory_order_acquire));
        p99 = std::max(p99, w.p99_ns.load(std::memory_order_acquire));
        p999 = std::max(p999, w.p999_ns.load(std::memory_order_acquire));
        max_ns = std::max(max_ns, w.max_ns.load(std::memory_order_acquire));
        first = std::max(first, w.p99_first_ns.load(std::memory_order_acquire));
        last = std::max(last, w.p99_last_ns.load(std::memory_order_acquire));
        sub_min += w.minflt.load(std::memory_order_acquire);
        sub_maj += w.majflt.load(std::memory_order_acquire);
        sub_u += w.uordblks_kb.load(std::memory_order_acquire);
        sub_a += w.arena_kb.load(std::memory_order_acquire);
    }
    if (counted > 0U)
    {
        sub_u /= counted;
        sub_a /= counted;
    }
    std::cout << "CASE_DONE nodes_up=" << c.nodes_up.load(std::memory_order_acquire)
              << " sent=" << c.sent.load(std::memory_order_acquire)
              << " received=" << c.received.load(std::memory_order_acquire)
              << " dropped=" << c.dropped.load(std::memory_order_acquire)
              << " missed=" << c.missed.load(std::memory_order_acquire)
              << " missed_ticks=" << c.missed_ticks.load(std::memory_order_acquire)
              << " p50_ns=" << p50 << " p99_ns=" << p99 << " p999_ns=" << p999
              << " max_ns=" << max_ns << " p99_first_ns=" << first << " p99_last_ns=" << last
              << " pub_minflt=" << c.pub_minflt.load(std::memory_order_acquire)
              << " pub_majflt=" << c.pub_majflt.load(std::memory_order_acquire)
              << " sub_minflt=" << sub_min << " sub_majflt=" << sub_maj
              << " pub_uordblks_kb=" << c.pub_uordblks_kb.load(std::memory_order_acquire)
              << " pub_arena_kb=" << c.pub_arena_kb.load(std::memory_order_acquire)
              << " sub_uordblks_kb=" << sub_u << " sub_arena_kb=" << sub_a << std::endl;
}

template<class M>
int runPubsubWorker(int argc, char** argv)
{
    const auto path = bench::mem::argString(argc, argv, "--coord");
    const auto topic = bench::mem::argString(argc, argv, "--topic");
    const auto delay_ms = bench::mem::argU64(argc, argv, "--sub-delay-ms", 0U);
    const auto slot = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--slot", 0U));
    const bool loan = bench::mem::hasArg(argc, argv, "--loan");
    if (slot >= kMaxWorkers)
    {
        throw std::runtime_error("ROS 2 pubsub worker slot out of range");
    }
    auto map = bench::mem::CoordMapping<Coord>::open(path);
    auto* c = map.get();

    ros2_bench::ScopedRclcpp rcl(argc, argv);
    {
        auto node = std::make_shared<rclcpp::Node>("ros2_mem_sub_" + std::to_string(::getpid()));
        auto sub = node->create_subscription<M>(
            topic,
            ros2_bench::benchQos(),
            [](typename M::ConstSharedPtr) {}
        );
        rclcpp::WaitSet wait_set;
        wait_set.add_subscription(sub);
        auto scratch_rx = std::make_unique<M>();
        bench::preTouchBuffer(scratch_rx.get(), sizeof(M));
        bench::mem::LatencyRecorder recorder;

        c->ready.fetch_add(1U, std::memory_order_release);
        bench::mem::waitForStart(c->start, c->stop, false);
        const auto ru_before = bench::readRusage();
        std::uint64_t last_seq = 0U;
        while (rclcpp::ok() && c->stop.load(std::memory_order_acquire) == 0U)
        {
            ReceivedFrame frame {};
            if (tryTakeFrame<M>(sub, *scratch_rx, loan, frame))
            {
                recordRos2Sample(c, recorder, last_seq, frame);
                if (delay_ms > 0U)
                {
                    bench::mem::pauseUntil(bench::nowNs() + delay_ms * 1'000'000ULL, &c->stop);
                }
            }
            else
            {
                const auto wait_res = wait_set.wait(5ms);
                (void)wait_res;
            }
        }
        storeWorkerSummary(c, slot, recorder, ru_before);
    }
    return 0;
}

template<class M>
int runRingWorker(int argc, char** argv)
{
    const auto path = bench::mem::argString(argc, argv, "--coord");
    const auto prefix = bench::mem::argString(argc, argv, "--topic");
    const auto index = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--index", 0U));
    const auto nodes = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--nodes", 2U));
    const double rate = bench::mem::argDouble(argc, argv, "--rate", 20.0);
    const double duration = bench::mem::argDouble(argc, argv, "--duration-s", 3.0);
    const bool loan = bench::mem::hasArg(argc, argv, "--loan");
    if (nodes < 2U || nodes > kMaxWorkers || index >= nodes || !(rate > 0.0) || duration < 0.0)
    {
        throw std::runtime_error("invalid ROS 2 ring worker parameters");
    }

    auto map = bench::mem::CoordMapping<Coord>::open(path);
    auto* c = map.get();

    ros2_bench::ScopedRclcpp rcl(argc, argv);
    {
        auto node = std::make_shared<rclcpp::Node>(
            "ros2_ring_" + std::to_string(index) + "_" + std::to_string(::getpid())
        );
        const std::string out_topic = prefix + "_" + std::to_string(index);
        const std::string in_topic = prefix + "_" + std::to_string((index + nodes - 1U) % nodes);
        auto pub = node->create_publisher<M>(out_topic, ros2_bench::benchQos());
        auto sub = node->create_subscription<M>(
            in_topic,
            ros2_bench::benchQos(),
            [](typename M::ConstSharedPtr) {}
        );
        rclcpp::WaitSet wait_set;
        wait_set.add_subscription(sub);
        auto scratch_tx = std::make_unique<M>();
        auto scratch_rx = std::make_unique<M>();
        bench::preTouchBuffer(scratch_tx.get(), sizeof(M));
        bench::preTouchBuffer(scratch_rx.get(), sizeof(M));
        bench::mem::LatencyRecorder recorder;

        const auto disc_deadline = std::chrono::steady_clock::now() + 25s;
        while ((pub->get_subscription_count() < 1U || sub->get_publisher_count() < 1U)
               && c->stop.load(std::memory_order_acquire) == 0U)
        {
            if (std::chrono::steady_clock::now() >= disc_deadline)
            {
                throw std::runtime_error("ROS 2 ring neighbor discovery timeout");
            }
            std::this_thread::sleep_for(2ms);
        }

        c->ready.fetch_add(1U, std::memory_order_release);
        bench::mem::waitForStart(c->start, c->stop, false);

        const auto ru_before = bench::readRusage();
        bench::mem::PacedSchedule schedule(rate);
        const auto end = bench::nowNs() + static_cast<std::uint64_t>(duration * 1e9);
        std::uint64_t seq = 0U;
        std::uint64_t last_seq = 0U;
        while (rclcpp::ok() && bench::nowNs() < end
               && c->stop.load(std::memory_order_acquire) == 0U)
        {
            ReceivedFrame frame {};
            while (tryTakeFrame<M>(sub, *scratch_rx, loan, frame))
            {
                recordRos2Sample(c, recorder, last_seq, frame);
            }
            const auto now = bench::nowNs();
            if (now >= schedule.nextDeadline())
            {
                publishTyped<M>(pub, *scratch_tx, loan, ++seq, 1U);
                c->sent.fetch_add(1U, std::memory_order_relaxed);
                (void)schedule.advance(now);
            }
            else
            {
                const auto wait_res = wait_set.wait(1ms);
                (void)wait_res;
            }
        }
        if (recorder.count() > 0U)
        {
            c->nodes_up.fetch_add(1U, std::memory_order_relaxed);
        }
        c->missed_ticks.fetch_add(schedule.missedTicks(), std::memory_order_relaxed);
        storeWorkerSummary(c, index, recorder, ru_before);
        bench::mem::waitForStop(c->stop);
    }
    return 0;
}

template<class M>
int runPubsubLauncher(int argc, char** argv)
{
    const bool loan = bench::mem::hasArg(argc, argv, "--loan");
    const auto payload = bench::mem::argU64(argc, argv, "--payload", 64U);
    const auto subs = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--subs", 1U));
    const double rate = bench::mem::argDouble(argc, argv, "--rate", 100.0);
    const double duration = bench::mem::argDouble(argc, argv, "--duration-s", 1.0);
    const auto delay_ms = bench::mem::argU64(argc, argv, "--sub-delay-ms", 0U);
    const auto id = bench::mem::argString(argc, argv, "--id", "mem");
    if (subs < 1U || subs > kMaxWorkers || !(rate > 0.0) || duration < 0.0)
    {
        throw std::runtime_error("invalid ROS 2 pubsub parameters");
    }

    const auto launcher = static_cast<std::uint64_t>(::getpid());
    const std::string topic = "/awakelion_mem_" + std::to_string(launcher) + "_" + id;
    const std::string path =
        bench::scratchDir() + "/coord/ros2_" + std::to_string(launcher) + "_" + id + ".bin";
    auto map = bench::mem::CoordMapping<Coord>::create(path);
    auto* c = map.get();
    bench::ChildReaper reaper(&c->stop);

    const auto disc_start = bench::nowNs();
    for (std::size_t i = 0U; i < subs; ++i)
    {
        std::vector<std::string> child_args {
            "--mem-worker-pubsub", "--coord", path, "--topic", topic,
            "--sub-delay-ms", std::to_string(delay_ms), "--slot", std::to_string(i),
            "--payload", std::to_string(payload)
        };
        if (loan)
        {
            child_args.push_back("--loan");
        }
        reaper.add(bench::spawnSelf(argv[0], child_args));
    }

    bool clean = false;
    {
        ros2_bench::ScopedRclcpp rcl(argc, argv);
        {
            auto node =
                std::make_shared<rclcpp::Node>("ros2_mem_pub_" + std::to_string(launcher));
            auto pub = node->create_publisher<M>(topic, ros2_bench::benchQos());
            auto scratch_tx = std::make_unique<M>();
            bench::preTouchBuffer(scratch_tx.get(), sizeof(M));

            const auto deadline = std::chrono::steady_clock::now() + 20s;
            while (c->ready.load(std::memory_order_acquire) < subs
                   || pub->get_subscription_count() < subs)
            {
                reaper.checkAllAlive("ros2_pubsub_disc");
                if (std::chrono::steady_clock::now() >= deadline)
                {
                    throw std::runtime_error("ROS 2 subscriber discovery timeout");
                }
                std::this_thread::sleep_for(2ms);
            }
            const double disc_ms = static_cast<double>(bench::nowNs() - disc_start) / 1e6;

            std::vector<pid_t> all_pids { ::getpid() };
            all_pids.insert(all_pids.end(), reaper.pids().begin(), reaper.pids().end());
            std::cout << "CASE_READY pidlist=" << bench::mem::formatPidList(all_pids)
                      << " discovery_ms=" << std::fixed << std::setprecision(3) << disc_ms
                      << std::endl;

            const bool handshake = bench::mem::hasArg(argc, argv, "--handshake");
            const bool active = bench::mem::awaitGoOrStop(handshake);
            std::size_t live = 1U + reaper.countAlive();

            if (active)
            {
                std::cout << "CASE_ACTIVE" << std::endl;
                c->start.store(1U, std::memory_order_release);
                const auto ru_before = bench::readRusage();
                bench::mem::PacedSchedule schedule(rate);
                const auto end = bench::nowNs() + static_cast<std::uint64_t>(duration * 1e9);
                std::uint64_t seq = 0U;
                while (rclcpp::ok() && bench::nowNs() < end
                       && c->stop.load(std::memory_order_acquire) == 0U)
                {
                    publishTyped<M>(pub, *scratch_tx, loan, ++seq, 1U);
                    c->sent.fetch_add(1U, std::memory_order_relaxed);
                    (void)schedule.waitNext(&c->stop);
                }
                const auto pm = bench::mem::captureProcessMetrics(ru_before);
                c->pub_minflt.store(pm.minflt, std::memory_order_release);
                c->pub_majflt.store(pm.majflt, std::memory_order_release);
                c->pub_uordblks_kb.store(pm.uordblks_kb, std::memory_order_release);
                c->pub_arena_kb.store(pm.arena_kb, std::memory_order_release);
                c->missed_ticks.fetch_add(schedule.missedTicks(), std::memory_order_relaxed);

                live = 1U + reaper.countAlive();
                std::cout << "CASE_STEADY_END pidlist=" << bench::mem::formatPidList(all_pids)
                          << std::endl
                          << "VERIFIED_LIVE " << live << "/" << all_pids.size() << std::endl;
                if (handshake)
                {
                    bench::mem::expectHandshakeCommand("STOP");
                }
            }

            c->nodes_up.store(live, std::memory_order_release);
            clean = reaper.reapGraceful(kGracefulReapNs);
            const std::uint64_t expected = c->sent.load(std::memory_order_acquire) * subs;
            const std::uint64_t got = c->received.load(std::memory_order_acquire);
            c->dropped.store(expected > got ? expected - got : 0U, std::memory_order_release);
        }
    }
    emitDone(*c, subs);
    return clean ? 0 : 2;
}

template<class M>
int runRingLauncher(int argc, char** argv)
{
    const bool loan = bench::mem::hasArg(argc, argv, "--loan");
    const auto payload = bench::mem::argU64(argc, argv, "--payload", 256U);
    const auto nodes = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--nodes", 2U));
    const double rate = bench::mem::argDouble(argc, argv, "--rate", 20.0);
    const double duration = bench::mem::argDouble(argc, argv, "--duration-s", 3.0);
    const auto id = bench::mem::argString(argc, argv, "--id", "ring");
    if (nodes < 2U || nodes > kMaxWorkers || !(rate > 0.0) || duration < 0.0)
    {
        throw std::runtime_error("invalid ROS 2 ring parameters");
    }

    const auto launcher = static_cast<std::uint64_t>(::getpid());
    const std::string prefix = "/awakelion_ring_" + std::to_string(launcher) + "_" + id;
    const std::string path =
        bench::scratchDir() + "/coord/ros2_ring_" + std::to_string(launcher) + "_" + id + ".bin";
    auto map = bench::mem::CoordMapping<Coord>::create(path);
    auto* c = map.get();
    bench::ChildReaper reaper(&c->stop);

    const auto disc_start = bench::nowNs();
    for (std::size_t i = 0U; i < nodes; ++i)
    {
        std::vector<std::string> child_args {
            "--mem-worker-ring", "--coord", path, "--topic", prefix,
            "--index", std::to_string(i), "--nodes", std::to_string(nodes),
            "--rate", std::to_string(rate), "--duration-s", std::to_string(duration),
            "--payload", std::to_string(payload)
        };
        if (loan)
        {
            child_args.push_back("--loan");
        }
        reaper.add(bench::spawnSelf(argv[0], child_args));
    }

    if (!bench::mem::waitAtomicGe(
            c->ready,
            nodes,
            30'000'000'000ULL,
            &c->stop,
            &reaper,
            "ros2_ring_init"
        ))
    {
        throw std::runtime_error("ROS 2 ring startup/discovery timeout");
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
    bench::mem::pauseUntil(
        bench::nowNs() + static_cast<std::uint64_t>(duration * 1e9) + 150'000'000ULL,
        &c->stop
    );

    const std::size_t live = reaper.countAlive();
    std::cout << "CASE_STEADY_END pidlist=" << bench::mem::formatPidList(reaper.pids())
              << std::endl
              << "VERIFIED_LIVE " << live << "/" << nodes << std::endl;
    if (handshake)
    {
        bench::mem::expectHandshakeCommand("STOP");
    }
    const bool clean = reaper.reapGraceful(kGracefulReapNs);
    emitDone(*c, nodes);
    return clean ? 0 : 2;
}

template<class M>
void runChurnPubChild(
    const rclcpp::Node::SharedPtr& node,
    Coord* c,
    const std::string& topic,
    bool loan,
    double rate,
    std::uint64_t epoch
)
{
    auto pub = node->create_publisher<M>(topic, ros2_bench::benchQos());
    auto scratch_tx = std::make_unique<M>();
    bench::preTouchBuffer(scratch_tx.get(), sizeof(M));
    bench::mem::PacedSchedule schedule(rate);
    std::uint64_t seq = 0U;
    while (rclcpp::ok() && c->stop.load(std::memory_order_acquire) == 0U)
    {
        try
        {
            publishTyped<M>(pub, *scratch_tx, loan, ++seq, epoch);
            c->sent.fetch_add(1U, std::memory_order_relaxed);
        }
        catch (const rclcpp::exceptions::RCLErrorBase&)
        {
            c->pool_starvation_events.fetch_add(1U, std::memory_order_relaxed);
        }
        (void)schedule.waitNext(&c->stop);
    }
}

template<class M>
void runChurnSubHoldChild(
    const rclcpp::Node::SharedPtr& node,
    Coord* c,
    const std::string& topic,
    bool loan
)
{
    if (loan)
    {
        auto sub = node->create_subscription<M>(
            topic,
            ros2_bench::benchQos(),
            [](typename M::ConstSharedPtr) {}
        );
        if (!sub->can_loan_messages())
        {
            throw std::runtime_error("loaned subscription requested in sub_hold but RMW cannot loan");
        }
        rclcpp::WaitSet wait_set;
        wait_set.add_subscription(sub);
        c->ready.fetch_add(1U, std::memory_order_release);
        void* held_ptr = nullptr;
        while (rclcpp::ok() && c->stop.load(std::memory_order_acquire) == 0U)
        {
            rmw_message_info_t rmw_info = rmw_get_zero_initialized_message_info();
            const rcl_ret_t ret = ::rcl_take_loaned_message(
                sub->get_subscription_handle().get(),
                &held_ptr,
                &rmw_info,
                nullptr
            );
            if (ret == RCL_RET_OK && held_ptr != nullptr)
            {
                c->sub_holding.store(1U, std::memory_order_release);
                while (rclcpp::ok() && c->stop.load(std::memory_order_acquire) == 0U)
                {
                    std::this_thread::sleep_for(50ms);
                }
                const rcl_ret_t rel = ::rcl_return_loaned_message_from_subscription(
                    sub->get_subscription_handle().get(),
                    held_ptr
                );
                if (rel != RCL_RET_OK)
                {
                    throw std::runtime_error("rcl_return_loaned_message_from_subscription failed");
                }
                break;
            }
            if (ret != RCL_RET_SUBSCRIPTION_TAKE_FAILED)
            {
                throw std::runtime_error(
                    "rcl_take_loaned_message in sub_hold failed: rc=" + std::to_string(ret)
                );
            }
            const auto wait_res = wait_set.wait(10ms);
            (void)wait_res;
        }
        return;
    }

    typename M::ConstSharedPtr held_msg;
    auto sub = node->create_subscription<M>(
        topic,
        ros2_bench::benchQos(),
        [&](typename M::ConstSharedPtr msg) {
            if (!held_msg)
            {
                held_msg = std::move(msg);
                c->sub_holding.store(1U, std::memory_order_release);
            }
        }
    );
    rclcpp::executors::SingleThreadedExecutor ex;
    ex.add_node(node);
    c->ready.fetch_add(1U, std::memory_order_release);
    while (rclcpp::ok() && c->stop.load(std::memory_order_acquire) == 0U)
    {
        if (!held_msg)
        {
            ex.spin_some(10ms);
        }
        else
        {
            std::this_thread::sleep_for(50ms);
        }
    }
}

template<class M>
void runChurnSubReceiveChild(
    const rclcpp::Node::SharedPtr& node,
    Coord* c,
    const std::string& topic,
    const std::string& role,
    bool loan,
    std::uint64_t target,
    std::size_t slot
)
{
    auto sub = node->create_subscription<M>(
        topic,
        ros2_bench::benchQos(),
        [](typename M::ConstSharedPtr) {}
    );
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub);
    auto scratch_rx = std::make_unique<M>();
    bench::preTouchBuffer(scratch_rx.get(), sizeof(M));
    c->ready.fetch_add(1U, std::memory_order_release);
    std::uint64_t local = 0U;
    while (rclcpp::ok() && c->stop.load(std::memory_order_acquire) == 0U)
    {
        ReceivedFrame frame {};
        if (tryTakeFrame<M>(sub, *scratch_rx, loan, frame))
        {
            ++local;
            c->churn_received.fetch_add(1U, std::memory_order_relaxed);
            c->received.fetch_add(1U, std::memory_order_relaxed);
            if (frame.epoch >= c->active_epoch.load(std::memory_order_acquire))
            {
                c->churn_epoch_received.fetch_add(1U, std::memory_order_release);
            }
            if (role == "sub_once" && local >= target)
            {
                c->workers[slot].done.store(1U, std::memory_order_release);
                break;
            }
        }
        else
        {
            const auto wait_res = wait_set.wait(10ms);
            (void)wait_res;
        }
    }
}

template<class M>
int churnChild(int argc, char** argv, bool publisher)
{
    const auto path = bench::mem::argString(argc, argv, "--coord");
    const auto topic = bench::mem::argString(argc, argv, "--topic");
    const auto role =
        bench::mem::argString(argc, argv, "--churn-role", publisher ? "pub" : "sub_live");
    const bool loan = bench::mem::hasArg(argc, argv, "--loan");
    const double rate = bench::mem::argDouble(argc, argv, "--rate", 100.0);
    const auto epoch = bench::mem::argU64(argc, argv, "--epoch", 1U);
    const auto slot = static_cast<std::size_t>(bench::mem::argU64(argc, argv, "--slot", 0U));
    if (publisher && !(rate > 0.0))
    {
        throw std::runtime_error("invalid ROS 2 churn publisher rate");
    }
    if (!publisher && slot >= kMaxWorkers)
    {
        throw std::runtime_error("ROS 2 churn subscriber slot out of range");
    }
    auto map = bench::mem::CoordMapping<Coord>::open(path);
    auto* c = map.get();

    ros2_bench::ScopedRclcpp rcl(argc, argv);
    {
        auto node = std::make_shared<rclcpp::Node>(
            "ros2_churn_" + role + "_" + std::to_string(::getpid())
        );
        if (publisher)
        {
            runChurnPubChild<M>(node, c, topic, loan, rate, epoch);
        }
        else if (role == "sub_hold")
        {
            runChurnSubHoldChild<M>(node, c, topic, loan);
        }
        else if (role == "sub_once" || role == "sub_live")
        {
            const auto target = bench::mem::argU64(argc, argv, "--target", kChurnConfirmFrames);
            runChurnSubReceiveChild<M>(node, c, topic, role, loan, target, slot);
        }
        else
        {
            throw std::runtime_error("unknown ROS 2 churn role: " + role);
        }
    }
    return 0;
}

struct Ros2ChurnStats {
    std::uint64_t completed { 0 };
    std::uint64_t reclaimed { 0 };
    double reconnect_total { 0.0 };
    double reconnect_max { 0.0 };
};

void runRos2GracefulCycle(
    Coord* c,
    std::size_t slot,
    const std::function<pid_t(const std::string&, std::uint64_t, std::size_t)>& spawn_sub,
    Ros2ChurnStats& stats
)
{
    c->workers[slot].done.store(0U, std::memory_order_release);
    bench::ChildReaper local_reaper;
    const pid_t child = spawn_sub("sub_once", kChurnConfirmFrames, slot);
    local_reaper.add(child);
    if (!bench::mem::waitAtomicGe(
            c->workers[slot].done,
            1U,
            kChurnTimeoutNs,
            &c->stop,
            &local_reaper,
            "ros2_churn_graceful"
        ))
    {
        throw std::runtime_error("graceful subscriber receive timeout");
    }
    local_reaper.remove(child);
    int st = 0;
    (void)bench::waitPidRetry(child, st);
    if (WIFEXITED(st) && WEXITSTATUS(st) == 0)
    {
        ++stats.completed;
        ++stats.reclaimed;
    }
}

void runRos2SubKillCycle(
    Coord* c,
    std::size_t slot,
    const std::function<pid_t(const std::string&, std::uint64_t, std::size_t)>& spawn_sub,
    Ros2ChurnStats& stats
)
{
    c->sub_holding.store(0U, std::memory_order_release);
    {
        bench::ChildReaper hold_reaper;
        const pid_t victim = spawn_sub("sub_hold", 1U, 0U);
        hold_reaper.add(victim);
        if (!bench::mem::waitAtomicGe(
                c->sub_holding,
                1U,
                kChurnTimeoutNs,
                &c->stop,
                &hold_reaper,
                "ros2_churn_sub_hold"
            ))
        {
            throw std::runtime_error("subscriber did not hold message");
        }
        hold_reaper.killAndReapAll();
    }

    c->workers[slot].done.store(0U, std::memory_order_release);
    bench::ChildReaper repl_reaper;
    const pid_t repl = spawn_sub("sub_once", kChurnConfirmFrames, slot);
    repl_reaper.add(repl);
    const bool ok = bench::mem::waitAtomicGe(c->workers[slot].done, 1U, kChurnTimeoutNs, &c->stop);
    if (!ok)
    {
        repl_reaper.killAndReapAll();
        c->pool_starvation_events.fetch_add(1U, std::memory_order_relaxed);
        return;
    }
    repl_reaper.remove(repl);
    int st = 0;
    (void)bench::waitPidRetry(repl, st);
    if (WIFEXITED(st) && WEXITSTATUS(st) == 0)
    {
        ++stats.completed;
        ++stats.reclaimed;
    }
    else
    {
        c->pool_starvation_events.fetch_add(1U, std::memory_order_relaxed);
    }
}

void runRos2PubKillCycle(
    Coord* c,
    const std::function<pid_t(std::uint64_t)>& spawn_pub,
    bench::ChildReaper& reaper,
    pid_t& pub,
    std::uint64_t& epoch,
    Ros2ChurnStats& stats
)
{
    const auto r = c->churn_received.load(std::memory_order_acquire);
    if (!bench::mem::waitAtomicGe(
            c->churn_received,
            r + 5U,
            kChurnTimeoutNs,
            &c->stop,
            &reaper,
            "ros2_churn_pub_pre"
        ))
    {
        throw std::runtime_error("subscriber frame timeout before publisher kill");
    }
    (void)::kill(pub, SIGKILL);
    int st = 0;
    (void)bench::waitPidRetry(pub, st);
    const auto t0 = bench::nowNs();
    ++epoch;
    c->churn_epoch_received.store(0U, std::memory_order_release);
    c->active_epoch.store(epoch, std::memory_order_release);
    const pid_t next_pub = spawn_pub(epoch);
    reaper.replace(pub, next_pub);
    pub = next_pub;
    if (!bench::mem::waitAtomicGe(
            c->churn_epoch_received,
            kChurnConfirmFrames,
            kChurnTimeoutNs,
            &c->stop,
            &reaper,
            "ros2_churn_pub_reconnect"
        ))
    {
        throw std::runtime_error("publisher reconnect timeout");
    }
    const double ms = static_cast<double>(bench::nowNs() - t0) / 1e6;
    stats.reconnect_total += ms;
    stats.reconnect_max = std::max(stats.reconnect_max, ms);
    ++stats.completed;
    ++stats.reclaimed;
}

template<class M>
int runChurn(int argc, char** argv)
{
    const auto kind = bench::mem::argString(argc, argv, "--kind", "graceful");
    const auto cycles = bench::mem::argU64(argc, argv, "--cycles", 3U);
    const auto payload = bench::mem::argU64(argc, argv, "--payload", 1048576U);
    const auto id = bench::mem::argString(argc, argv, "--id", "churn");
    const double rate = bench::mem::argDouble(argc, argv, "--rate", 100.0);
    const bool loan = bench::mem::hasArg(argc, argv, "--loan");
    if (!isValidChurnKind(kind))
    {
        throw std::runtime_error("unknown churn kind: " + kind);
    }
    if (!(rate > 0.0))
    {
        throw std::runtime_error("invalid ROS 2 churn rate");
    }

    const auto launcher = ::getpid();
    const std::string topic = "/awakelion_churn_" + std::to_string(launcher) + "_" + id;
    const auto path = bench::scratchDir() + "/coord/ros2_churn_" + std::to_string(launcher) + "_"
        + id + ".bin";
    auto map = bench::mem::CoordMapping<Coord>::create(path);
    auto* c = map.get();
    bench::ChildReaper reaper(&c->stop);

    auto spawn_pub = [&](std::uint64_t epoch) {
        std::vector<std::string> child_args {
            "--mem-churn-pub", "--coord", path, "--topic", topic,
            "--churn-role", "pub", "--rate", std::to_string(rate),
            "--epoch", std::to_string(epoch), "--payload", std::to_string(payload)
        };
        if (loan)
        {
            child_args.push_back("--loan");
        }
        return bench::spawnSelf(argv[0], child_args);
    };
    auto spawn_sub = [&](const std::string& role, std::uint64_t target, std::size_t slot) {
        std::vector<std::string> child_args {
            "--mem-churn-sub", "--coord", path, "--topic", topic,
            "--churn-role", role, "--target", std::to_string(target),
            "--slot", std::to_string(slot), "--payload", std::to_string(payload)
        };
        if (loan)
        {
            child_args.push_back("--loan");
        }
        return bench::spawnSelf(argv[0], child_args);
    };

    const auto disc_start = bench::nowNs();
    std::uint64_t epoch = 1U;
    c->active_epoch.store(epoch, std::memory_order_release);
    pid_t pub = spawn_pub(epoch);
    reaper.add(pub);
    if (kind == "pub_kill")
    {
        reaper.add(spawn_sub("sub_live", 0U, 0U));
        if (!bench::mem::waitAtomicGe(
                c->ready,
                1U,
                kChurnTimeoutNs,
                &c->stop,
                &reaper,
                "ros2_churn_boot_ready"
            )
            || !bench::mem::waitAtomicGe(
                c->sent,
                5U,
                kChurnTimeoutNs,
                &c->stop,
                &reaper,
                "ros2_churn_boot_sent"
            )
            || !bench::mem::waitAtomicGe(
                c->churn_received,
                5U,
                kChurnTimeoutNs,
                &c->stop,
                &reaper,
                "ros2_churn_boot_recv"
            ))
        {
            throw std::runtime_error("bootstrap discovery timeout");
        }
    }
    else if (!bench::mem::waitAtomicGe(
                 c->sent,
                 2U,
                 kChurnTimeoutNs,
                 &c->stop,
                 &reaper,
                 "ros2_churn_pub_start"
             ))
    {
        throw std::runtime_error("publisher startup timeout");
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

    Ros2ChurnStats stats;
    for (std::uint64_t i = 0U; i < cycles; ++i)
    {
        const std::size_t slot = static_cast<std::size_t>(i % kMaxWorkers);
        if (kind == "graceful")
        {
            runRos2GracefulCycle(c, slot, spawn_sub, stats);
        }
        else if (kind == "sub_kill")
        {
            runRos2SubKillCycle(c, slot, spawn_sub, stats);
        }
        else
        {
            runRos2PubKillCycle(c, spawn_pub, reaper, pub, epoch, stats);
        }
    }

    const std::size_t live = reaper.countAlive();
    std::cout << "CASE_STEADY_END pidlist=" << bench::mem::formatPidList(reaper.pids())
              << std::endl
              << "VERIFIED_LIVE " << live << "/" << reaper.pids().size() << std::endl;
    if (handshake)
    {
        bench::mem::expectHandshakeCommand("STOP");
    }
    const bool clean = reaper.reapGraceful(kGracefulReapNs);
    const double pct = cycles != 0U
        ? 100.0 * static_cast<double>(stats.reclaimed) / static_cast<double>(cycles)
        : 100.0;
    const double avg = stats.completed != 0U && kind == "pub_kill"
        ? stats.reconnect_total / static_cast<double>(stats.completed)
        : 0.0;
    std::cout << "CASE_DONE completed_cycles=" << stats.completed
              << " reclaim_success_pct=" << std::fixed << std::setprecision(2) << pct
              << " avg_reconnect_ms=" << std::setprecision(3) << avg
              << " max_reconnect_ms=" << stats.reconnect_max
              << " pool_starvation_events="
              << c->pool_starvation_events.load(std::memory_order_acquire)
              << " sent=" << c->sent.load(std::memory_order_acquire)
              << " received=" << c->received.load(std::memory_order_acquire) << std::endl;
    return clean && stats.completed == cycles ? 0 : 3;
}

template<typename Fn>
int dispatchPayload(std::uint64_t payload, Fn&& fn)
{
    if (payload <= 64U)
    {
        return fn(static_cast<Pod64*>(nullptr));
    }
    if (payload <= 256U)
    {
        return fn(static_cast<Pod256*>(nullptr));
    }
    if (payload <= 65536U)
    {
        return fn(static_cast<Pod64k*>(nullptr));
    }
    if (payload <= 1048576U)
    {
        return fn(static_cast<Pod1m*>(nullptr));
    }
    return fn(static_cast<Pod4m*>(nullptr));
}

} // namespace

int runRos2MemBench(int argc, char** argv)
{
    try
    {
        if (argc < 2)
        {
            throw std::runtime_error("missing --mem-* command");
        }
        const std::string_view cmd(argv[1]);
        if (cmd == "--mem-churn-pub")
        {
            const auto payload = bench::mem::argU64(argc, argv, "--payload", 1048576U);
            return dispatchPayload(payload, [&]([[maybe_unused]] auto* tag) {
                return churnChild<std::remove_pointer_t<decltype(tag)>>(argc, argv, true);
            });
        }
        if (cmd == "--mem-churn-sub")
        {
            const auto payload = bench::mem::argU64(argc, argv, "--payload", 1048576U);
            return dispatchPayload(payload, [&]([[maybe_unused]] auto* tag) {
                return churnChild<std::remove_pointer_t<decltype(tag)>>(argc, argv, false);
            });
        }
        if (cmd == "--mem-churn")
        {
            const auto payload = bench::mem::argU64(argc, argv, "--payload", 1048576U);
            return dispatchPayload(payload, [&]([[maybe_unused]] auto* tag) {
                return runChurn<std::remove_pointer_t<decltype(tag)>>(argc, argv);
            });
        }
        if (cmd == "--mem-worker-pubsub")
        {
            const auto payload = bench::mem::argU64(argc, argv, "--payload", 64U);
            return dispatchPayload(payload, [&]([[maybe_unused]] auto* tag) {
                return runPubsubWorker<std::remove_pointer_t<decltype(tag)>>(argc, argv);
            });
        }
        if (cmd == "--mem-worker-ring")
        {
            const auto payload = bench::mem::argU64(argc, argv, "--payload", 256U);
            return dispatchPayload(payload, [&]([[maybe_unused]] auto* tag) {
                return runRingWorker<std::remove_pointer_t<decltype(tag)>>(argc, argv);
            });
        }
        if (cmd == "--mem-pubsub")
        {
            const auto payload = bench::mem::argU64(argc, argv, "--payload", 64U);
            return dispatchPayload(payload, [&]([[maybe_unused]] auto* tag) {
                return runPubsubLauncher<std::remove_pointer_t<decltype(tag)>>(argc, argv);
            });
        }
        if (cmd == "--mem-ring")
        {
            const auto payload = bench::mem::argU64(argc, argv, "--payload", 256U);
            return dispatchPayload(payload, [&]([[maybe_unused]] auto* tag) {
                return runRingLauncher<std::remove_pointer_t<decltype(tag)>>(argc, argv);
            });
        }
        throw std::runtime_error("unknown ROS 2 memory benchmark command: " + std::string(cmd));
    }
    catch (const std::exception& e)
    {
        std::cerr << "ROS2 memory benchmark: " << e.what() << std::endl;
        return 2;
    }
    catch (...)
    {
        std::cerr << "ROS2 memory benchmark: unknown exception" << std::endl;
        return 2;
    }
}
