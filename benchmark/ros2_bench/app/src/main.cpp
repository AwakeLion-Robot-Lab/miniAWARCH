#include "common.hpp"
#include "mem_bench.hpp"

#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <unistd.h>
#include <vector>

#include <rcl/subscription.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rclcpp/wait_set.hpp>

#include "ros2_bench_msgs/msg/nested_frame.hpp"
#include "ros2_bench_msgs/msg/pod16.hpp"
#include "ros2_bench_msgs/msg/pod1m.hpp"
#include "ros2_bench_msgs/msg/pod256.hpp"
#include "ros2_bench_msgs/msg/pod4k.hpp"
#include "ros2_bench_msgs/msg/pod4m.hpp"
#include "ros2_bench_msgs/msg/pod64.hpp"
#include "ros2_bench_msgs/msg/pod64k.hpp"

namespace {

using ros2_bench_msgs::msg::NestedFrame;
using ros2_bench_msgs::msg::Pod16;
using ros2_bench_msgs::msg::Pod1m;
using ros2_bench_msgs::msg::Pod256;
using ros2_bench_msgs::msg::Pod4k;
using ros2_bench_msgs::msg::Pod4m;
using ros2_bench_msgs::msg::Pod64;
using ros2_bench_msgs::msg::Pod64k;
using ros2_bench_msgs::msg::SensorChunk;
using ros2_bench_msgs::msg::Vec3;

constexpr std::size_t kMaxFanoutSubs = 16U;
constexpr std::uint64_t kDiscTimeoutNs = 15'000'000'000ULL;
constexpr std::uint64_t kFanoutDiscTimeoutNs = 20'000'000'000ULL;
constexpr std::uint64_t kChildPeerTimeoutNs = 20'000'000'000ULL;
constexpr std::uint64_t kHoldPhaseTimeoutNs = 60'000'000'000ULL;

std::string rmwImplName()
{
    if (const char* env = std::getenv("RMW_IMPLEMENTATION"); env != nullptr && env[0] != '\0')
    {
        return std::string(env);
    }
    return "rmw_default";
}

std::string makeBackendNote(bool pub_loan, bool sub_loan)
{
    return rmwImplName()
        + ";pub_loan=" + (pub_loan ? "true" : "false")
        + ";sub_loan=" + (sub_loan ? "true" : "false")
        + ";qos=Reliable";
}

std::size_t parseSizeArg(const char* raw, const char* label)
{
    const std::string text(raw);
    if (text.empty() || !std::isdigit(static_cast<unsigned char>(text[0])))
    {
        throw std::invalid_argument(std::string("invalid unsigned integer for ") + label + ": " + text);
    }
    std::size_t pos = 0U;
    const auto val = std::stoull(text, &pos);
    if (pos != text.size())
    {
        throw std::invalid_argument(std::string("invalid unsigned integer for ") + label + ": " + text);
    }
    return static_cast<std::size_t>(val);
}

double parseDoubleArg(const char* raw, const char* label)
{
    const std::string text(raw);
    std::size_t pos = 0U;
    const double val = std::stod(text, &pos);
    if (pos != text.size() || !std::isfinite(val))
    {
        throw std::invalid_argument(std::string("invalid float for ") + label + ": " + text);
    }
    return val;
}

struct alignas(64) Ros2Coord {
    bench::PaddedAtomicU64 ready_count;
    bench::PaddedAtomicU64 hold_phase;
    bench::PaddedAtomicU64 pub_done;
    bench::PaddedAtomicU64 pub_missed_ticks;
    bench::PaddedAtomicU64 pub_elapsed_ns;
    bench::PaddedAtomicU64 pub_minflt;
    bench::PaddedAtomicU64 pub_majflt;
    bench::PaddedAtomicU64 pub_nvcsw;
    bench::PaddedAtomicU64 pub_nivcsw;
    bench::PaddedAtomicU64 wire_bytes;
    bench::PaddedAtomicU64 ack[kMaxFanoutSubs];
    bench::PaddedAtomicU64 sub_minflt[kMaxFanoutSubs];
    bench::PaddedAtomicU64 sub_majflt[kMaxFanoutSubs];
    bench::PaddedAtomicU64 sub_nvcsw[kMaxFanoutSubs];
    bench::PaddedAtomicU64 sub_nivcsw[kMaxFanoutSubs];
};

void storePubRusage(Ros2Coord* coord, const bench::RusageSnap& ru) noexcept
{
    coord->pub_minflt.value.store(static_cast<std::uint64_t>(ru.minflt), std::memory_order_release);
    coord->pub_majflt.value.store(static_cast<std::uint64_t>(ru.majflt), std::memory_order_release);
    coord->pub_nvcsw.value.store(static_cast<std::uint64_t>(ru.nvcsw), std::memory_order_release);
    coord->pub_nivcsw.value.store(static_cast<std::uint64_t>(ru.nivcsw), std::memory_order_release);
}

bench::RusageSnap loadPubRusage(const Ros2Coord* coord) noexcept
{
    return {
        static_cast<long>(coord->pub_minflt.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_majflt.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_nvcsw.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_nivcsw.value.load(std::memory_order_acquire)),
    };
}

class AbsPeriodicTimer {
public:
    explicit AbsPeriodicTimer(double freq_hz)
    {
        if (!std::isfinite(freq_hz) || !(freq_hz > 0.0))
        {
            throw std::invalid_argument("AbsPeriodicTimer requires finite positive frequency");
        }
        period_ns_ = std::max<std::uint64_t>(
            1ULL,
            static_cast<std::uint64_t>(std::llround(1e9 / freq_hz))
        );
        next_ns_ = bench::nowNs() + period_ns_;
    }

    void wait() noexcept
    {
        struct timespec ts {};
        ts.tv_sec = static_cast<time_t>(next_ns_ / 1000000000ULL);
        ts.tv_nsec = static_cast<long>(next_ns_ % 1000000000ULL);
        while (::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR)
        {
        }
        const std::uint64_t now = bench::nowNs();
        next_ns_ += period_ns_;
        if (now > next_ns_)
        {
            const std::uint64_t skipped = (now - next_ns_) / period_ns_ + 1ULL;
            missed_ticks_ += skipped;
            next_ns_ += skipped * period_ns_;
        }
    }

    std::uint64_t missedTicks() const noexcept
    {
        return missed_ticks_;
    }

private:
    std::uint64_t period_ns_ { 0 };
    std::uint64_t next_ns_ { 0 };
    std::uint64_t missed_ticks_ { 0 };
};

template<typename MsgT>
void setTailByte(MsgT& msg, std::uint8_t v) noexcept
{
    if constexpr (!std::is_same_v<MsgT, Pod16>)
    {
        msg.data.back() = v;
    }
    else
    {
        (void)msg;
        (void)v;
    }
}

template<typename MsgT>
std::uint8_t getTailByte(const MsgT& msg) noexcept
{
    if constexpr (!std::is_same_v<MsgT, Pod16>)
    {
        return msg.data.back();
    }
    else
    {
        return static_cast<std::uint8_t>(msg.seq & 0xFFU);
    }
}

template<typename MsgT>
void touchPages(MsgT& msg, std::uint8_t v) noexcept
{
    if constexpr (!std::is_same_v<MsgT, Pod16>)
    {
        for (std::size_t off = 0U; off < msg.data.size(); off += 4096U)
        {
            msg.data[off] = v;
        }
    }
    else
    {
        (void)msg;
        (void)v;
    }
}

struct ReceivedMeta {
    std::uint64_t seq { 0 };
    std::uint64_t send_ns { 0 };
    std::uint8_t tail { 0 };
};

template<typename MsgT>
bool takeNextMeta(
    rclcpp::WaitSet& wait_set,
    const typename rclcpp::Subscription<MsgT>::SharedPtr& sub,
    MsgT& scratch_rx,
    bool use_loan,
    bool touch_pages,
    ReceivedMeta& out,
    int timeout_ms = 5000
)
{
    const bool sub_loan = use_loan && sub->can_loan_messages();
    auto try_take = [&]() -> bool {
        if (sub_loan)
        {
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
            const auto* m = static_cast<const MsgT*>(loaned_ptr);
            out.seq = m->seq;
            out.send_ns = m->send_ns;
            out.tail = getTailByte(*m);
            if (touch_pages)
            {
                if constexpr (!std::is_same_v<MsgT, Pod16>)
                {
                    volatile std::uint8_t acc = 0U;
                    for (std::size_t off = 0U; off < m->data.size(); off += 4096U)
                    {
                        acc = static_cast<std::uint8_t>(acc ^ m->data[off]);
                    }
                    (void)acc;
                }
            }
            const rcl_ret_t ret_rel = ::rcl_return_loaned_message_from_subscription(
                sub->get_subscription_handle().get(),
                loaned_ptr
            );
            if (ret_rel != RCL_RET_OK)
            {
                throw std::runtime_error("rcl_return_loaned_message_from_subscription failed");
            }
            return true;
        }
        rclcpp::MessageInfo info;
        if (sub->take(scratch_rx, info))
        {
            out.seq = scratch_rx.seq;
            out.send_ns = scratch_rx.send_ns;
            out.tail = getTailByte(scratch_rx);
            return true;
        }
        return false;
    };

    if (try_take())
    {
        return true;
    }
    const auto res = wait_set.wait(std::chrono::milliseconds(timeout_ms));
    if (res.kind() == rclcpp::WaitResultKind::Ready)
    {
        return try_take();
    }
    return false;
}

template<typename MsgT>
bool takeNext(
    rclcpp::WaitSet& wait_set,
    const typename rclcpp::Subscription<MsgT>::SharedPtr& sub,
    MsgT& out,
    int timeout_ms = 5000
)
{
    rclcpp::MessageInfo info;
    if (sub->take(out, info))
    {
        return true;
    }
    const auto res = wait_set.wait(std::chrono::milliseconds(timeout_ms));
    if (res.kind() == rclcpp::WaitResultKind::Ready)
    {
        return sub->take(out, info);
    }
    return false;
}

template<typename MsgT>
void publishMsg(
    const typename rclcpp::Publisher<MsgT>::SharedPtr& pub,
    std::unique_ptr<MsgT>& tx_buf,
    std::uint64_t seq,
    std::uint64_t send_ns,
    bool use_loan,
    bool touch_all_pages
)
{
    const std::uint8_t tail = static_cast<std::uint8_t>(seq & 0xFFU);
    if (use_loan && pub->can_loan_messages())
    {
        auto loaned = pub->borrow_loaned_message();
        auto& m = loaned.get();
        if (touch_all_pages)
        {
            touchPages(m, tail);
        }
        m.seq = seq;
        m.send_ns = send_ns;
        setTailByte(m, tail);
        pub->publish(std::move(loaned));
    }
    else
    {
        if (touch_all_pages)
        {
            touchPages(*tx_buf, tail);
        }
        tx_buf->seq = seq;
        tx_buf->send_ns = send_ns;
        setTailByte(*tx_buf, tail);
        pub->publish(*tx_buf);
    }
}

template<typename MsgT, std::size_t N>
void runS1Initiator(
    const std::string& exe,
    const std::string& transport_label,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan
)
{
    bench::pinToCore(0);
    const std::string coord_name = "/bench_ros2_s1_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::create(coord_name);
    auto node = std::make_shared<rclcpp::Node>("bench_s1_init_" + tag);
    const std::string topic_ab = "/bench_s1_" + tag + "_ab";
    const std::string topic_ba = "/bench_s1_" + tag + "_ba";
    const std::string mpath = bench::scratchDir() + "/ros2_s1_ru_" + tag + ".txt";

    auto pub_ab = node->create_publisher<MsgT>(topic_ab, ros2_bench::benchQos());
    auto sub_ba = node->create_subscription<MsgT>(
        topic_ba,
        ros2_bench::benchQos(),
        [](typename MsgT::ConstSharedPtr) {}
    );

    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub_ba);

    bench::ChildReaper reaper;
    reaper.add(bench::spawnSelf(
        exe,
        {
            "--s1-worker",
            std::to_string(N),
            tag,
            std::to_string(warmup),
            std::to_string(iters),
            use_loan ? "1" : "0",
            mpath,
        }
    ));

    const std::uint64_t disc_deadline = bench::nowNs() + kDiscTimeoutNs;
    while (pub_ab->get_subscription_count() == 0U || sub_ba->get_publisher_count() == 0U
           || coord->ready_count.value.load(std::memory_order_acquire) == 0ULL)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S1 discovery timed out");
        }
        reaper.checkAllAlive("ros2_s1_disc");
        ::usleep(1000);
    }
    ::usleep(50000);

    const bool pub_loan = use_loan && pub_ab->can_loan_messages();
    const bool sub_loan = use_loan && sub_ba->can_loan_messages();
    const bool loan_active = pub_loan || sub_loan;
    auto tx = std::make_unique<MsgT>();
    auto rx = std::make_unique<MsgT>();
    bench::preTouchBuffer(tx.get(), sizeof(MsgT));
    bench::preTouchBuffer(rx.get(), sizeof(MsgT));
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0U;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1U; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start_all = bench::nowNs();
        }
        const std::uint64_t t0 = bench::nowNs();
        publishMsg<MsgT>(pub_ab, tx, i, t0, use_loan, i <= warmup);
        ReceivedMeta meta {};
        if (!takeNextMeta<MsgT>(wait_set, sub_ba, *rx, use_loan, i <= warmup, meta, 10000))
        {
            throw std::runtime_error("ROS 2 S1 wait timed out");
        }
        const std::uint64_t t1 = bench::nowNs();
        if (meta.seq != i || meta.tail != static_cast<std::uint8_t>(i & 0xFFU))
        {
            throw std::runtime_error("ROS 2 S1 sequence/tail mismatch");
        }
        if (i > warmup)
        {
            samples.push_back(t1 >= t0 ? (t1 - t0) : 0ULL);
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    reaper.waitAllOrThrow("ros2_s1");
    const auto sub_ru = bench::readRusageFile(mpath);

    bench::CsvRow row {};
    row.scenario = "S1_PingPong_RTT";
    row.transport = transport_label;
    row.mode = loan_active ? "LoanedMessage_WaitSet" : "Rclcpp_WaitSet";
    row.payload_bytes = N;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, t_end_all - t_start_all);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = makeBackendNote(pub_loan, sub_loan);
    bench::printCsvRow(row);
}

template<typename MsgT>
void runS1Worker(
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan,
    const std::string& mpath
)
{
    bench::pinToCore(1);
    const std::string coord_name = "/bench_ros2_s1_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::open(coord_name);
    auto node = std::make_shared<rclcpp::Node>("bench_s1_work_" + tag);
    const std::string topic_ab = "/bench_s1_" + tag + "_ab";
    const std::string topic_ba = "/bench_s1_" + tag + "_ba";

    auto sub_ab = node->create_subscription<MsgT>(
        topic_ab,
        ros2_bench::benchQos(),
        [](typename MsgT::ConstSharedPtr) {}
    );
    auto pub_ba = node->create_publisher<MsgT>(topic_ba, ros2_bench::benchQos());

    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub_ab);

    const std::uint64_t disc_deadline = bench::nowNs() + kDiscTimeoutNs;
    while (sub_ab->get_publisher_count() == 0U || pub_ba->get_subscription_count() == 0U)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S1 worker discovery timed out");
        }
        ::usleep(1000);
    }
    coord->ready_count.value.store(1ULL, std::memory_order_release);

    auto rx = std::make_unique<MsgT>();
    auto tx = std::make_unique<MsgT>();
    bench::preTouchBuffer(rx.get(), sizeof(MsgT));
    bench::preTouchBuffer(tx.get(), sizeof(MsgT));
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1U; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        ReceivedMeta meta {};
        if (!takeNextMeta<MsgT>(wait_set, sub_ab, *rx, use_loan, i <= warmup, meta, 15000))
        {
            throw std::runtime_error("ROS 2 S1 worker timed out");
        }
        publishMsg<MsgT>(pub_ba, tx, meta.seq, meta.send_ns, use_loan, i <= warmup);
    }

    bench::writeRusageFile(mpath, bench::diffRusage(ru_start, bench::readRusage()));
}

std::string s2ModeLabel(double freq_hz, std::size_t n, bool loan_active)
{
    const std::string prefix = (freq_hz >= 999.0 && n == 64U)
        ? "1kHz_64B_"
        : ((freq_hz >= 99.0 && n == 1048576U) ? "100Hz_1MB_" : "30Hz_4MB_");
    return prefix + (loan_active ? "LoanedMessage" : "Rclcpp_WaitSet");
}

template<typename MsgT, std::size_t N>
void runS2Subscriber(
    const std::string& exe,
    const std::string& transport_label,
    const std::string& tag,
    double freq_hz,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan
)
{
    bench::pinToCore(1);
    const std::string coord_name = "/bench_ros2_s2_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::create(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s2_sub_" + tag);
    const std::string topic = "/bench_s2_" + tag;
    auto sub = node->create_subscription<MsgT>(
        topic,
        ros2_bench::benchQos(),
        [](typename MsgT::ConstSharedPtr) {}
    );
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub);

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    auto rx = std::make_unique<MsgT>();
    bench::preTouchBuffer(rx.get(), sizeof(MsgT));

    bench::ChildReaper reaper;
    reaper.add(bench::spawnSelf(
        exe,
        {
            "--s2-pub",
            std::to_string(N),
            tag,
            std::to_string(freq_hz),
            std::to_string(warmup),
            std::to_string(iters),
            use_loan ? "1" : "0",
        }
    ));

    const std::uint64_t disc_deadline = bench::nowNs() + kDiscTimeoutNs;
    while (sub->get_publisher_count() == 0U)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S2 discovery timed out");
        }
        reaper.checkAllAlive("ros2_s2_disc");
        ::usleep(1000);
    }
    coord->ready_count.value.store(1ULL, std::memory_order_release);

    const std::size_t total = warmup + iters;
    std::uint64_t last_seq = 0U;
    std::uint64_t missed = 0U;
    bench::RusageSnap ru_start {};
    bool ru_started = false;

    while (last_seq < total)
    {
        ReceivedMeta meta {};
        if (takeNextMeta<MsgT>(wait_set, sub, *rx, use_loan, last_seq < warmup, meta, 500))
        {
            const std::uint64_t recv_ns = bench::nowNs();
            if (meta.seq > last_seq + 1ULL)
            {
                missed += (meta.seq - last_seq - 1ULL);
            }
            last_seq = meta.seq;
            if (meta.seq > warmup)
            {
                if (!ru_started)
                {
                    ru_start = bench::readRusage();
                    ru_started = true;
                }
                samples.push_back(recv_ns >= meta.send_ns ? (recv_ns - meta.send_ns) : 0ULL);
            }
        }
        else if (coord->pub_done.value.load(std::memory_order_acquire) != 0ULL)
        {
            break;
        }
        else
        {
            reaper.checkAllAlive("ros2_s2_recv");
        }
    }

    const auto sub_ru = ru_started ? bench::diffRusage(ru_start, bench::readRusage()) : bench::RusageSnap {};
    reaper.waitAllOrThrow("ros2_s2_pub");
    if (iters > 0U && samples.empty())
    {
        throw std::runtime_error("ROS 2 S2 received zero measured samples");
    }

    const auto pub_ru = loadPubRusage(coord.get());
    const bool pub_loan = coord->wire_bytes.value.load(std::memory_order_acquire) != 0ULL;
    const bool sub_loan = use_loan && sub->can_loan_messages();
    const bool loan_active = pub_loan || sub_loan;

    bench::CsvRow row {};
    row.scenario = "S2_Paced_OneWay";
    row.transport = transport_label;
    row.mode = s2ModeLabel(freq_hz, N, loan_active);
    row.payload_bytes = N;
    row.subscribers = 1U;
    row.stats =
        bench::computeStats(samples, coord->pub_elapsed_ns.value.load(std::memory_order_acquire));
    row.missed = missed;
    row.missed_ticks = coord->pub_missed_ticks.value.load(std::memory_order_acquire);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = makeBackendNote(pub_loan, sub_loan);
    bench::printCsvRow(row);
}

template<typename MsgT>
void runS2Publisher(
    const std::string& tag,
    double freq_hz,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan
)
{
    bench::pinToCore(0);
    const std::string coord_name = "/bench_ros2_s2_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::open(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s2_pub_" + tag);
    const std::string topic = "/bench_s2_" + tag;
    auto pub = node->create_publisher<MsgT>(topic, ros2_bench::benchQos());

    const std::uint64_t disc_deadline = bench::nowNs() + kChildPeerTimeoutNs;
    while (pub->get_subscription_count() == 0U
           || coord->ready_count.value.load(std::memory_order_acquire) == 0ULL)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S2 publisher discovery timed out");
        }
        ::usleep(1000);
    }
    ::usleep(50000);

    coord->wire_bytes.value.store(
        (use_loan && pub->can_loan_messages()) ? 1ULL : 0ULL,
        std::memory_order_release
    );

    auto tx = std::make_unique<MsgT>();
    bench::preTouchBuffer(tx.get(), sizeof(MsgT));
    AbsPeriodicTimer timer(freq_hz);
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    std::uint64_t t_start = 0U;

    for (std::size_t i = 1U; i <= total; ++i)
    {
        timer.wait();
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start = bench::nowNs();
        }
        publishMsg<MsgT>(pub, tx, i, bench::nowNs(), use_loan, i <= warmup);
    }

    const std::uint64_t t_end = bench::nowNs();
    const auto ru = bench::diffRusage(ru_start, bench::readRusage());
    coord->pub_missed_ticks.value.store(timer.missedTicks(), std::memory_order_release);
    storePubRusage(coord.get(), ru);
    coord->pub_elapsed_ns.value.store(t_end - t_start, std::memory_order_release);
    ::usleep(50000);
    coord->pub_done.value.store(1ULL, std::memory_order_release);
}

template<typename MsgT, std::size_t N>
void runS3Coordinator(
    const std::string& exe,
    const std::string& transport_label,
    std::size_t num_subs,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan
)
{
    if (num_subs == 0U || num_subs > kMaxFanoutSubs)
    {
        throw std::invalid_argument("ROS 2 S3 subscriber count out of bounds");
    }
    bench::pinToCore(0);
    const std::string coord_name = "/bench_ros2_s3_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::create(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s3_pub_" + tag);
    const std::string topic = "/bench_s3_" + tag;
    auto pub = node->create_publisher<MsgT>(topic, ros2_bench::benchQos());

    bench::ChildReaper reaper;
    for (std::size_t k = 0U; k < num_subs; ++k)
    {
        reaper.add(bench::spawnSelf(
            exe,
            {
                "--s3-sub",
                std::to_string(N),
                std::to_string(k),
                tag,
                std::to_string(warmup),
                std::to_string(iters),
                use_loan ? "1" : "0",
            }
        ));
    }

    const std::uint64_t disc_deadline = bench::nowNs() + kFanoutDiscTimeoutNs;
    while (pub->get_subscription_count() < num_subs
           || coord->ready_count.value.load(std::memory_order_acquire) < num_subs)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S3 discovery timed out");
        }
        reaper.checkAllAlive("ros2_s3_disc");
        ::usleep(1000);
    }
    ::usleep(50000);

    const bool pub_loan = use_loan && pub->can_loan_messages();
    const bool sub_loan = coord->wire_bytes.value.load(std::memory_order_acquire) != 0ULL;
    const bool loan_active = pub_loan || sub_loan;
    auto tx = std::make_unique<MsgT>();
    bench::preTouchBuffer(tx.get(), sizeof(MsgT));
    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0U;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1U; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start_all = bench::nowNs();
        }
        publishMsg<MsgT>(pub, tx, i, bench::nowNs(), use_loan, i <= warmup);
        for (std::size_t k = 0U; k < num_subs; ++k)
        {
            std::uint32_t spins = 0U;
            while (coord->ack[k].value.load(std::memory_order_acquire) < i)
            {
                if ((++spins & 0xFFFFFU) == 0U)
                {
                    reaper.checkAllAlive("ros2_s3_ack");
                }
                bench::cpuPause();
            }
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());

    const auto pub_mem = bench::readProcessMem(::getpid());
    std::uint64_t agg_pss_kb = pub_mem.pss_kb;
    std::uint64_t agg_rss_kb = pub_mem.rss_kb;
    for (const pid_t pid: reaper.pids())
    {
        const auto m = bench::readProcessMem(pid);
        agg_pss_kb += m.pss_kb;
        agg_rss_kb += m.rss_kb;
    }

    coord->hold_phase.value.store(1ULL, std::memory_order_release);
    reaper.waitAllOrThrow("ros2_s3_sub");

    bench::RusageSnap sub_ru {};
    std::vector<std::uint64_t> frame_max(iters, 0ULL);
    for (std::size_t k = 0U; k < num_subs; ++k)
    {
        sub_ru.minflt +=
            static_cast<long>(coord->sub_minflt[k].value.load(std::memory_order_acquire));
        sub_ru.majflt +=
            static_cast<long>(coord->sub_majflt[k].value.load(std::memory_order_acquire));
        sub_ru.nvcsw +=
            static_cast<long>(coord->sub_nvcsw[k].value.load(std::memory_order_acquire));
        sub_ru.nivcsw +=
            static_cast<long>(coord->sub_nivcsw[k].value.load(std::memory_order_acquire));

        const std::string fpath =
            bench::scratchDir() + "/s3/ros2_s3_" + tag + "_" + std::to_string(k) + ".bin";
        std::ifstream ifs(fpath, std::ios::binary);
        if (!ifs.is_open())
        {
            throw std::runtime_error("ROS 2 S3: failed to read " + fpath);
        }
        std::vector<std::uint64_t> part(iters);
        ifs.read(
            reinterpret_cast<char*>(part.data()),
            static_cast<std::streamsize>(iters * sizeof(std::uint64_t))
        );
        const bool ok_read = static_cast<bool>(ifs);
        ifs.close();
        ::unlink(fpath.c_str());
        if (!ok_read)
        {
            throw std::runtime_error("ROS 2 S3: truncated sample file " + fpath);
        }
        for (std::size_t idx = 0U; idx < iters; ++idx)
        {
            if (part[idx] > frame_max[idx])
            {
                frame_max[idx] = part[idx];
            }
        }
    }

    bench::CsvRow row {};
    row.scenario = "S3_FanOut";
    row.transport = transport_label;
    row.mode = loan_active ? "LoanedMessage_WaitSet" : "Rclcpp_WaitSet";
    row.payload_bytes = N;
    row.subscribers = num_subs;
    row.stats = bench::computeStats(frame_max, t_end_all - t_start_all, iters);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.agg_pss_kb = agg_pss_kb;
    row.agg_rss_kb = agg_rss_kb;
    row.backend_note = makeBackendNote(pub_loan, sub_loan);
    bench::printCsvRow(row);
}

template<typename MsgT>
void runS3Subscriber(
    std::size_t sub_idx,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan
)
{
    if (sub_idx >= kMaxFanoutSubs)
    {
        throw std::invalid_argument("ROS 2 S3 subscriber index out of bounds");
    }
    const int ncpus = bench::numCpus();
    const int core = (ncpus > 1)
        ? (1 + static_cast<int>(sub_idx % static_cast<std::size_t>(ncpus - 1)))
        : 0;
    bench::pinToCore(core);

    const std::string coord_name = "/bench_ros2_s3_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::open(coord_name);

    auto node =
        std::make_shared<rclcpp::Node>("bench_s3_sub_" + tag + "_" + std::to_string(sub_idx));
    const std::string topic = "/bench_s3_" + tag;
    auto sub = node->create_subscription<MsgT>(
        topic,
        ros2_bench::benchQos(),
        [](typename MsgT::ConstSharedPtr) {}
    );
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub);

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    auto rx = std::make_unique<MsgT>();
    bench::preTouchBuffer(rx.get(), sizeof(MsgT));

    const std::uint64_t disc_deadline = bench::nowNs() + kFanoutDiscTimeoutNs;
    while (sub->get_publisher_count() == 0U)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S3 subscriber discovery timed out");
        }
        ::usleep(1000);
    }
    if (sub_idx == 0U && use_loan && sub->can_loan_messages())
    {
        coord->wire_bytes.value.store(1ULL, std::memory_order_release);
    }
    coord->ready_count.value.fetch_add(1ULL, std::memory_order_acq_rel);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1U; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        ReceivedMeta meta {};
        if (!takeNextMeta<MsgT>(wait_set, sub, *rx, use_loan, i <= warmup, meta, 15000))
        {
            throw std::runtime_error("ROS 2 S3 sub timed out");
        }
        const std::uint64_t recv_ns = bench::nowNs();
        if (i > warmup)
        {
            samples.push_back(recv_ns >= meta.send_ns ? (recv_ns - meta.send_ns) : 0ULL);
        }
        coord->ack[sub_idx].value.store(i, std::memory_order_release);
    }

    const auto ru = bench::diffRusage(ru_start, bench::readRusage());
    coord->sub_minflt[sub_idx].value.store(
        static_cast<std::uint64_t>(ru.minflt),
        std::memory_order_release
    );
    coord->sub_majflt[sub_idx].value.store(
        static_cast<std::uint64_t>(ru.majflt),
        std::memory_order_release
    );
    coord->sub_nvcsw[sub_idx].value.store(
        static_cast<std::uint64_t>(ru.nvcsw),
        std::memory_order_release
    );
    coord->sub_nivcsw[sub_idx].value.store(
        static_cast<std::uint64_t>(ru.nivcsw),
        std::memory_order_release
    );

    const std::uint64_t hold_deadline = bench::nowNs() + kHoldPhaseTimeoutNs;
    while (coord->hold_phase.value.load(std::memory_order_acquire) == 0ULL)
    {
        if (bench::nowNs() > hold_deadline)
        {
            throw std::runtime_error("ROS 2 S3 subscriber hold phase timed out");
        }
        ::usleep(500);
    }

    const std::string fpath =
        bench::scratchDir() + "/s3/ros2_s3_" + tag + "_" + std::to_string(sub_idx) + ".bin";
    bench::ensureParentDirectory(fpath);
    std::ofstream ofs(fpath, std::ios::binary | std::ios::trunc);
    if (!ofs.is_open())
    {
        throw std::runtime_error("ROS 2 S3: failed to open sample output " + fpath);
    }
    ofs.write(
        reinterpret_cast<const char*>(samples.data()),
        static_cast<std::streamsize>(samples.size() * sizeof(std::uint64_t))
    );
    ofs.flush();
    if (!ofs)
    {
        throw std::runtime_error("ROS 2 S3: failed to write sample output " + fpath);
    }
}

NestedFrame makeNested4K()
{
    NestedFrame msg;
    msg.seq = 1ULL;
    msg.send_ns = 1735020000000000ULL;
    msg.frame_id = "sensor_fusion_frame_4kb";
    msg.chunks.resize(4U);
    for (std::uint32_t c = 0U; c < 4U; ++c)
    {
        auto& ch = msg.chunks[c];
        ch.sensor_id = c + 1U;
        ch.label = "imu_lidar_chunk_" + std::to_string(c);
        ch.samples.resize(32U);
        for (std::uint32_t s = 0U; s < 32U; ++s)
        {
            ch.samples[s].x = static_cast<float>(c) + 0.1F;
            ch.samples[s].y = static_cast<float>(s) * 0.25F;
            ch.samples[s].z = -1.5F;
        }
    }
    msg.blob.assign(2048U, 0x5AU);
    return msg;
}

void runS4Subscriber(
    const std::string& exe,
    const std::string& transport_label,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    bench::pinToCore(1);
    const std::string coord_name = "/bench_ros2_s4_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::create(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s4_sub_" + tag);
    const std::string topic = "/bench_s4_" + tag;
    auto sub = node->create_subscription<NestedFrame>(
        topic,
        ros2_bench::benchQos(),
        [](NestedFrame::ConstSharedPtr) {}
    );
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub);

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    NestedFrame rx;

    bench::ChildReaper reaper;
    reaper.add(bench::spawnSelf(
        exe,
        { "--s4-pub", tag, std::to_string(warmup), std::to_string(iters) }
    ));

    const std::uint64_t disc_deadline = bench::nowNs() + kDiscTimeoutNs;
    while (sub->get_publisher_count() == 0U)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S4 discovery timed out");
        }
        reaper.checkAllAlive("ros2_s4_disc");
        ::usleep(1000);
    }
    coord->ready_count.value.store(1ULL, std::memory_order_release);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0U;
    bench::RusageSnap ru_start {};
    volatile std::uint64_t sink = 0U;

    for (std::size_t i = 1U; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start_all = bench::nowNs();
        }
        if (!takeNext<NestedFrame>(wait_set, sub, rx, 10000))
        {
            throw std::runtime_error("ROS 2 S4 wait timed out");
        }
        const std::uint64_t t_done = bench::nowNs();
        sink += rx.seq + rx.chunks.size() + rx.blob.size();
        if (i > warmup)
        {
            samples.push_back(t_done >= rx.send_ns ? (t_done - rx.send_ns) : 0ULL);
        }
        coord->ack[0].value.store(i, std::memory_order_release);
    }
    (void)sink;

    const std::uint64_t t_end_all = bench::nowNs();
    const auto sub_ru = bench::diffRusage(ru_start, bench::readRusage());
    reaper.waitAllOrThrow("ros2_s4_pub");

    const std::size_t wire_sz =
        static_cast<std::size_t>(coord->wire_bytes.value.load(std::memory_order_acquire));

    bench::CsvRow row {};
    row.scenario = "S4_Serialized";
    row.transport = transport_label;
    row.mode = "Nested4K_CDR_E2E";
    row.payload_bytes = wire_sz;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, t_end_all - t_start_all);
    row.pub_ru = loadPubRusage(coord.get());
    row.sub_ru = sub_ru;
    row.backend_note = rmwImplName() + ";cdr";
    bench::printCsvRow(row);

    rclcpp::Serialization<NestedFrame> ser;
    NestedFrame tmpl = makeNested4K();
    rclcpp::SerializedMessage serialized;
    ser.serialize_message(&tmpl, &serialized);

    std::vector<std::uint64_t> read_samples;
    bench::preTouchSamples(read_samples, iters);
    NestedFrame decoded;
    std::uint64_t r_start = 0U;
    bench::RusageSnap r_ru_start {};
    volatile std::uint64_t rsink = 0U;
    for (std::size_t i = 0U; i < warmup + iters; ++i)
    {
        if (i == warmup)
        {
            r_ru_start = bench::readRusage();
            r_start = bench::nowNs();
        }
        const std::uint64_t r0 = bench::nowNs();
        ser.deserialize_message(&serialized, &decoded);
        rsink += decoded.seq + decoded.chunks.size() + decoded.blob.size();
        const std::uint64_t r1 = bench::nowNs();
        if (i >= warmup)
        {
            read_samples.push_back(r1 >= r0 ? (r1 - r0) : 0ULL);
        }
    }
    const std::uint64_t r_end = bench::nowNs();
    const auto r_ru = bench::diffRusage(r_ru_start, bench::readRusage());
    (void)rsink;

    bench::CsvRow rrow {};
    rrow.scenario = "S4_Serialized";
    rrow.transport = transport_label;
    rrow.mode = "Nested4K_CDR_SubReadOnly";
    rrow.payload_bytes = serialized.size();
    rrow.subscribers = 1U;
    rrow.stats = bench::computeStats(read_samples, r_end - r_start);
    rrow.sub_ru = r_ru;
    rrow.backend_note = rmwImplName() + ";rclcpp_Serialization_CDR";
    bench::printCsvRow(rrow);
}

void runS4Publisher(const std::string& tag, std::size_t warmup, std::size_t iters)
{
    bench::pinToCore(0);
    const std::string coord_name = "/bench_ros2_s4_" + tag;
    auto coord = bench::PosixShmMapping<Ros2Coord>::open(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s4_pub_" + tag);
    const std::string topic = "/bench_s4_" + tag;
    auto pub = node->create_publisher<NestedFrame>(topic, ros2_bench::benchQos());

    NestedFrame msg = makeNested4K();
    {
        rclcpp::Serialization<NestedFrame> ser;
        rclcpp::SerializedMessage serialized;
        ser.serialize_message(&msg, &serialized);
        coord->wire_bytes.value.store(serialized.size(), std::memory_order_release);
    }

    const std::uint64_t disc_deadline = bench::nowNs() + kChildPeerTimeoutNs;
    while (pub->get_subscription_count() == 0U
           || coord->ready_count.value.load(std::memory_order_acquire) == 0ULL)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S4 publisher discovery timed out");
        }
        ::usleep(1000);
    }
    ::usleep(50000);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1U; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        msg.seq = i;
        msg.send_ns = bench::nowNs();
        pub->publish(msg);
        const std::uint64_t ack_deadline = bench::nowNs() + kChildPeerTimeoutNs;
        while (coord->ack[0].value.load(std::memory_order_acquire) < i)
        {
            if (bench::nowNs() > ack_deadline)
            {
                throw std::runtime_error("ROS 2 S4 publisher ack timed out");
            }
            bench::cpuPause();
        }
    }

    storePubRusage(coord.get(), bench::diffRusage(ru_start, bench::readRusage()));
}

template<typename Fn>
void dispatchPodSize(std::size_t sz, Fn&& fn)
{
    switch (sz)
    {
        case 16U: fn.template operator()<Pod16, 16U>(); break;
        case 64U: fn.template operator()<Pod64, 64U>(); break;
        case 256U: fn.template operator()<Pod256, 256U>(); break;
        case 4096U: fn.template operator()<Pod4k, 4096U>(); break;
        case 65536U: fn.template operator()<Pod64k, 65536U>(); break;
        case 1048576U: fn.template operator()<Pod1m, 1048576U>(); break;
        case 4194304U: fn.template operator()<Pod4m, 4194304U>(); break;
        default: throw std::invalid_argument("Unsupported ROS 2 POD size: " + std::to_string(sz));
    }
}

bool handleWorkerCommand(int argc, char** argv)
{
    if (argc < 2)
    {
        return false;
    }
    const std::string_view cmd = argv[1];
    if (cmd == "--s1-worker" && argc >= 8)
    {
        const std::size_t sz = parseSizeArg(argv[2], "s1-size");
        const std::string tag = argv[3];
        const std::size_t warmup = parseSizeArg(argv[4], "s1-warmup");
        const std::size_t iters = parseSizeArg(argv[5], "s1-iters");
        const bool use_loan = (std::string_view(argv[6]) == "1");
        const std::string mpath = argv[7];
        dispatchPodSize(sz, [&]<typename MsgT, std::size_t>() {
            runS1Worker<MsgT>(tag, warmup, iters, use_loan, mpath);
        });
        return true;
    }
    if (cmd == "--s2-pub" && argc >= 8)
    {
        const std::size_t sz = parseSizeArg(argv[2], "s2-size");
        const std::string tag = argv[3];
        const double freq_hz = parseDoubleArg(argv[4], "s2-freq");
        const std::size_t warmup = parseSizeArg(argv[5], "s2-warmup");
        const std::size_t iters = parseSizeArg(argv[6], "s2-iters");
        const bool use_loan = (std::string_view(argv[7]) == "1");
        if (sz != 64U && sz != 1048576U && sz != 4194304U)
        {
            throw std::invalid_argument("Unsupported ROS 2 S2 size");
        }
        dispatchPodSize(sz, [&]<typename MsgT, std::size_t>() {
            runS2Publisher<MsgT>(tag, freq_hz, warmup, iters, use_loan);
        });
        return true;
    }
    if (cmd == "--s3-sub" && argc >= 8)
    {
        const std::size_t sz = parseSizeArg(argv[2], "s3-size");
        const std::size_t sub_idx = parseSizeArg(argv[3], "s3-sub-idx");
        const std::string tag = argv[4];
        const std::size_t warmup = parseSizeArg(argv[5], "s3-warmup");
        const std::size_t iters = parseSizeArg(argv[6], "s3-iters");
        const bool use_loan = (std::string_view(argv[7]) == "1");
        if (sz != 64U && sz != 1048576U)
        {
            throw std::invalid_argument("Unsupported ROS 2 S3 size");
        }
        dispatchPodSize(sz, [&]<typename MsgT, std::size_t>() {
            runS3Subscriber<MsgT>(sub_idx, tag, warmup, iters, use_loan);
        });
        return true;
    }
    if (cmd == "--s4-pub" && argc >= 5)
    {
        runS4Publisher(
            argv[2],
            parseSizeArg(argv[3], "s4-warmup"),
            parseSizeArg(argv[4], "s4-iters")
        );
        return true;
    }
    return false;
}

} // namespace

int main(int argc, char** argv)
{
    if (argc >= 2 && std::string_view(argv[1]).starts_with("--mem-"))
    {
        return runRos2MemBench(argc, argv);
    }

    try
    {
        ros2_bench::ScopedRclcpp rcl(argc, argv);
        if (handleWorkerCommand(argc, argv))
        {
            return 0;
        }

        const auto clean_args = rclcpp::remove_ros_arguments(argc, argv);
        std::string transport_label = "ros2_" + rmwImplName();
        std::string mode = "all";
        bool use_loan = false;
        for (std::size_t i = 1U; i < clean_args.size(); ++i)
        {
            const std::string_view a = clean_args[i];
            if (a == "--transport")
            {
                if (i + 1U >= clean_args.size())
                {
                    throw std::invalid_argument("missing value for --transport");
                }
                transport_label = clean_args[++i];
            }
            else if (a == "--mode")
            {
                if (i + 1U >= clean_args.size())
                {
                    throw std::invalid_argument("missing value for --mode");
                }
                mode = clean_args[++i];
            }
            else if (a == "--loan")
            {
                use_loan = true;
            }
            else
            {
                throw std::invalid_argument("unknown argument: " + std::string(a));
            }
        }
        if (mode != "all" && mode != "s1" && mode != "s2" && mode != "s3" && mode != "s4")
        {
            throw std::invalid_argument("unknown --mode: " + mode);
        }

        const std::string exe = argv[0];
        const std::string pid = std::to_string(::getpid());

        if (mode == "s1" || mode == "all")
        {
            const std::vector<std::size_t> sizes {
                16U, 64U, 256U, 4096U, 65536U, 1048576U, 4194304U
            };
            for (const std::size_t sz: sizes)
            {
                const std::size_t warmup = (sz >= 1048576U) ? 100U : 1000U;
                const std::size_t iters =
                    (sz >= 4194304U) ? 500U : ((sz >= 1048576U) ? 1000U : 10000U);
                dispatchPodSize(sz, [&]<typename MsgT, std::size_t N>() {
                    runS1Initiator<MsgT, N>(
                        exe,
                        transport_label,
                        pid + "_" + std::to_string(sz),
                        warmup,
                        iters,
                        use_loan
                    );
                });
            }
        }

        if (mode == "s2" || mode == "all")
        {
            runS2Subscriber<Pod64, 64U>(
                exe,
                transport_label,
                pid + "_64",
                1000.0,
                1000U,
                10000U,
                use_loan
            );
            runS2Subscriber<Pod1m, 1048576U>(
                exe,
                transport_label,
                pid + "_1m",
                100.0,
                100U,
                1000U,
                use_loan
            );
            runS2Subscriber<Pod4m, 4194304U>(
                exe,
                transport_label,
                pid + "_4m",
                30.0,
                30U,
                300U,
                use_loan
            );
        }

        if (mode == "s3" || mode == "all")
        {
            for (const std::size_t n: bench::fanoutCountsForHost())
            {
                runS3Coordinator<Pod64, 64U>(
                    exe,
                    transport_label,
                    n,
                    pid + "_64_n" + std::to_string(n),
                    500U,
                    5000U,
                    use_loan
                );
            }
            for (const std::size_t n: bench::fanoutCountsForHost())
            {
                runS3Coordinator<Pod1m, 1048576U>(
                    exe,
                    transport_label,
                    n,
                    pid + "_1m_n" + std::to_string(n),
                    100U,
                    500U,
                    use_loan
                );
            }
        }

        if ((mode == "s4" || mode == "all") && !use_loan)
        {
            runS4Subscriber(exe, transport_label + "_CDR", pid + "_n4k", 500U, 5000U);
        }
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "ROS2 BENCH ERROR: %s\n", e.what());
        return 1;
    }
    catch (...)
    {
        std::fprintf(stderr, "ROS2 BENCH ERROR: unknown exception\n");
        return 1;
    }
}
