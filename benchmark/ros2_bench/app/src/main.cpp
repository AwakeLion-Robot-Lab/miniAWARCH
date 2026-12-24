#include "common.hpp"

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <memory>
#include <string>
#include <string_view>
#include <sys/mman.h>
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

std::string rmwImplName()
{
    if (const char* env = std::getenv("RMW_IMPLEMENTATION"); env != nullptr && env[0] != '\0')
    {
        return std::string(env);
    }
    return "rmw_default";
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
    bench::PaddedAtomicU64 ack[16];
    bench::PaddedAtomicU64 sub_minflt[16];
    bench::PaddedAtomicU64 sub_majflt[16];
    bench::PaddedAtomicU64 sub_nvcsw[16];
    bench::PaddedAtomicU64 sub_nivcsw[16];
};

class CoordHandle {
public:
    static CoordHandle create(const std::string& name)
    {
        ::shm_unlink(name.c_str());
        int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        if (fd < 0)
        {
            throw std::runtime_error("ros2 coord shm_open create failed");
        }
        if (::ftruncate(fd, sizeof(Ros2Coord)) != 0)
        {
            ::close(fd);
            ::shm_unlink(name.c_str());
            throw std::runtime_error("ros2 coord ftruncate failed");
        }
        void* mem = ::mmap(nullptr, sizeof(Ros2Coord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        ::close(fd);
        if (mem == MAP_FAILED)
        {
            ::shm_unlink(name.c_str());
            throw std::runtime_error("ros2 coord mmap failed");
        }
        std::memset(mem, 0, sizeof(Ros2Coord));
        auto* ptr = new (mem) Ros2Coord();
        return CoordHandle(name, ptr, true);
    }

    static CoordHandle open(const std::string& name)
    {
        int fd = ::shm_open(name.c_str(), O_RDWR, 0600);
        if (fd < 0)
        {
            throw std::runtime_error("ros2 coord shm_open open failed");
        }
        void* mem = ::mmap(nullptr, sizeof(Ros2Coord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        ::close(fd);
        if (mem == MAP_FAILED)
        {
            throw std::runtime_error("ros2 coord mmap open failed");
        }
        return CoordHandle(name, reinterpret_cast<Ros2Coord*>(mem), false);
    }

    ~CoordHandle()
    {
        if (ptr_ != nullptr)
        {
            ::munmap(ptr_, sizeof(Ros2Coord));
            if (owner_)
            {
                ::shm_unlink(name_.c_str());
            }
        }
    }

    CoordHandle(CoordHandle&& other) noexcept
        : name_(std::move(other.name_))
        , ptr_(other.ptr_)
        , owner_(other.owner_)
    {
        other.ptr_ = nullptr;
        other.owner_ = false;
    }

    CoordHandle(const CoordHandle&) = delete;
    CoordHandle& operator=(const CoordHandle&) = delete;

    Ros2Coord* operator->() noexcept { return ptr_; }

private:
    CoordHandle(std::string name, Ros2Coord* ptr, bool owner)
        : name_(std::move(name))
        , ptr_(ptr)
        , owner_(owner)
    {}

    std::string name_;
    Ros2Coord* ptr_ { nullptr };
    bool owner_ { false };
};

class AbsPeriodicTimer {
public:
    explicit AbsPeriodicTimer(double freq_hz)
        : period_ns_(static_cast<std::uint64_t>(std::llround(1e9 / freq_hz)))
        , next_ns_(bench::nowNs() + period_ns_)
    {}

    void wait() noexcept
    {
        struct timespec ts {};
        ts.tv_sec = static_cast<time_t>(next_ns_ / 1000000000ULL);
        ts.tv_nsec = static_cast<long>(next_ns_ % 1000000000ULL);
        while (::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR)
        {}
        const std::uint64_t now = bench::nowNs();
        next_ns_ += period_ns_;
        if (now > next_ns_)
        {
            const std::uint64_t skipped = (now - next_ns_) / period_ns_ + 1ULL;
            missed_ticks_ += skipped;
            next_ns_ += skipped * period_ns_;
        }
    }

    std::uint64_t missedTicks() const noexcept { return missed_ticks_; }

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
        for (std::size_t off = 0; off < msg.data.size(); off += 4096U)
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

rclcpp::QoS benchQos()
{
    return rclcpp::QoS(rclcpp::KeepLast(16)).reliable().durability_volatile();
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
            if (ret == RCL_RET_OK && loaned_ptr != nullptr)
            {
                const auto* m = static_cast<const MsgT*>(loaned_ptr);
                out.seq = m->seq;
                out.send_ns = m->send_ns;
                out.tail = getTailByte(*m);
                if (touch_pages)
                {
                    if constexpr (!std::is_same_v<MsgT, Pod16>)
                    {
                        volatile std::uint8_t acc = 0;
                        for (std::size_t off = 0; off < m->data.size(); off += 4096U)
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
            return false;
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

// ============================================================================
// S1: ROS 2 Cross-Process Ping-Pong Full RTT
// ============================================================================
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
    auto coord = CoordHandle::create(coord_name);
    auto node = std::make_shared<rclcpp::Node>("bench_s1_init_" + tag);
    const std::string topic_ab = "/bench_s1_" + tag + "_ab";
    const std::string topic_ba = "/bench_s1_" + tag + "_ba";
    const std::string mpath = bench::scratchDir() + "/ros2_s1_ru_" + tag + ".txt";

    auto pub_ab = node->create_publisher<MsgT>(topic_ab, benchQos());
    auto sub_ba = node->create_subscription<MsgT>(topic_ba, benchQos(), [](typename MsgT::ConstSharedPtr) {});

    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub_ba);

    pid_t child = bench::spawnSelf(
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
    );

    const std::uint64_t disc_deadline = bench::nowNs() + 15000000000ULL;
    while (pub_ab->get_subscription_count() == 0U
        || sub_ba->get_publisher_count() == 0U
        || coord->ready_count.value.load(std::memory_order_acquire) == 0ULL)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S1 discovery timed out");
        }
        bench::checkChildAlive(child, "ros2_s1_disc");
        ::usleep(1000);
    }
    ::usleep(50000);

    const bool pub_loan = use_loan && pub_ab->can_loan_messages();
    const bool sub_loan = use_loan && sub_ba->can_loan_messages();
    const bool loan_active = pub_loan || sub_loan;
    auto tx = std::make_unique<MsgT>();
    auto rx = std::make_unique<MsgT>();
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1; i <= total; ++i)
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
            samples.push_back(t1 - t0);
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    bench::waitChildOrThrow(child, "ros2_s1");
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
    row.backend_note = rmwImplName()
        + ";pub_loan=" + (pub_loan ? "true" : "false")
        + ";sub_loan=" + (sub_loan ? "true" : "false")
        + ";qos=Reliable";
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
    auto coord = CoordHandle::open(coord_name);
    auto node = std::make_shared<rclcpp::Node>("bench_s1_work_" + tag);
    const std::string topic_ab = "/bench_s1_" + tag + "_ab";
    const std::string topic_ba = "/bench_s1_" + tag + "_ba";

    auto sub_ab = node->create_subscription<MsgT>(topic_ab, benchQos(), [](typename MsgT::ConstSharedPtr) {});
    auto pub_ba = node->create_publisher<MsgT>(topic_ba, benchQos());

    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub_ab);

    const std::uint64_t disc_deadline = bench::nowNs() + 15000000000ULL;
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
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1; i <= total; ++i)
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

// ============================================================================
// S2: ROS 2 Fixed-Rate Paced One-Way Latency
// ============================================================================
std::string s2ModeLabel(double freq_hz, std::size_t n, bool loan_active)
{
    std::string prefix = (freq_hz >= 999.0 && n == 64U)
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
    auto coord = CoordHandle::create(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s2_sub_" + tag);
    const std::string topic = "/bench_s2_" + tag;
    auto sub = node->create_subscription<MsgT>(topic, benchQos(), [](typename MsgT::ConstSharedPtr) {});
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub);

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    auto rx = std::make_unique<MsgT>();

    pid_t pub_pid = bench::spawnSelf(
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
    );

    const std::uint64_t disc_deadline = bench::nowNs() + 15000000000ULL;
    while (sub->get_publisher_count() == 0U)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S2 discovery timed out");
        }
        bench::checkChildAlive(pub_pid, "ros2_s2_disc");
        ::usleep(1000);
    }
    coord->ready_count.value.store(1ULL, std::memory_order_release);

    const std::size_t total = warmup + iters;
    std::uint64_t last_seq = 0;
    std::uint64_t missed = 0;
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
    }

    const auto sub_ru = bench::diffRusage(ru_start, bench::readRusage());
    bench::waitChildOrThrow(pub_pid, "ros2_s2_pub");

    const bench::RusageSnap pub_ru {
        static_cast<long>(coord->pub_minflt.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_majflt.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_nvcsw.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_nivcsw.value.load(std::memory_order_acquire)),
    };
    const bool pub_loan = coord->wire_bytes.value.load(std::memory_order_acquire) != 0ULL;
    const bool sub_loan = use_loan && sub->can_loan_messages();
    const bool loan_active = pub_loan || sub_loan;

    bench::CsvRow row {};
    row.scenario = "S2_Paced_OneWay";
    row.transport = transport_label;
    row.mode = s2ModeLabel(freq_hz, N, loan_active);
    row.payload_bytes = N;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, coord->pub_elapsed_ns.value.load(std::memory_order_acquire));
    row.missed = missed;
    row.missed_ticks = coord->pub_missed_ticks.value.load(std::memory_order_acquire);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = rmwImplName()
        + ";pub_loan=" + (pub_loan ? "true" : "false")
        + ";sub_loan=" + (sub_loan ? "true" : "false")
        + ";qos=Reliable";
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
    auto coord = CoordHandle::open(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s2_pub_" + tag);
    const std::string topic = "/bench_s2_" + tag;
    auto pub = node->create_publisher<MsgT>(topic, benchQos());

    while (pub->get_subscription_count() == 0U
        || coord->ready_count.value.load(std::memory_order_acquire) == 0ULL)
    {
        ::usleep(1000);
    }
    ::usleep(50000);

    coord->wire_bytes.value.store(
        (use_loan && pub->can_loan_messages()) ? 1ULL : 0ULL,
        std::memory_order_release
    );

    auto tx = std::make_unique<MsgT>();
    AbsPeriodicTimer timer(freq_hz);
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    std::uint64_t t_start = 0;

    for (std::size_t i = 1; i <= total; ++i)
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
    coord->pub_minflt.value.store(static_cast<std::uint64_t>(ru.minflt), std::memory_order_release);
    coord->pub_majflt.value.store(static_cast<std::uint64_t>(ru.majflt), std::memory_order_release);
    coord->pub_nvcsw.value.store(static_cast<std::uint64_t>(ru.nvcsw), std::memory_order_release);
    coord->pub_nivcsw.value.store(static_cast<std::uint64_t>(ru.nivcsw), std::memory_order_release);
    coord->pub_elapsed_ns.value.store(t_end - t_start, std::memory_order_release);
    ::usleep(50000);
    coord->pub_done.value.store(1ULL, std::memory_order_release);
}

// ============================================================================
// S3: ROS 2 1-to-N Fan-Out Scaling & Aggregate PSS/RSS
// ============================================================================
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
    bench::pinToCore(0);
    const std::string coord_name = "/bench_ros2_s3_" + tag;
    auto coord = CoordHandle::create(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s3_pub_" + tag);
    const std::string topic = "/bench_s3_" + tag;
    auto pub = node->create_publisher<MsgT>(topic, benchQos());

    std::vector<pid_t> children;
    children.reserve(num_subs);
    for (std::size_t k = 0; k < num_subs; ++k)
    {
        children.push_back(bench::spawnSelf(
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

    const std::uint64_t disc_deadline = bench::nowNs() + 20000000000ULL;
    while (pub->get_subscription_count() < num_subs
        || coord->ready_count.value.load(std::memory_order_acquire) < num_subs)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S3 discovery timed out");
        }
        ::usleep(1000);
    }
    ::usleep(50000);

    const bool pub_loan = use_loan && pub->can_loan_messages();
    const bool sub_loan = coord->wire_bytes.value.load(std::memory_order_acquire) != 0ULL;
    const bool loan_active = pub_loan || sub_loan;
    auto tx = std::make_unique<MsgT>();
    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start_all = bench::nowNs();
        }
        publishMsg<MsgT>(pub, tx, i, bench::nowNs(), use_loan, i <= warmup);
        for (std::size_t k = 0; k < num_subs; ++k)
        {
            while (coord->ack[k].value.load(std::memory_order_acquire) < i)
            {
                bench::cpuPause();
            }
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());

    const auto pub_mem = bench::readProcessMem(::getpid());
    std::uint64_t agg_pss_kb = pub_mem.pss_kb;
    std::uint64_t agg_rss_kb = pub_mem.rss_kb;
    for (pid_t pid: children)
    {
        const auto m = bench::readProcessMem(pid);
        agg_pss_kb += m.pss_kb;
        agg_rss_kb += m.rss_kb;
    }

    coord->hold_phase.value.store(1ULL, std::memory_order_release);
    for (pid_t pid: children)
    {
        bench::waitChildOrThrow(pid, "ros2_s3_sub");
    }

    bench::RusageSnap sub_ru {};
    std::vector<std::uint64_t> frame_max(iters, 0ULL);
    for (std::size_t k = 0; k < num_subs; ++k)
    {
        sub_ru.minflt += static_cast<long>(coord->sub_minflt[k].value.load(std::memory_order_acquire));
        sub_ru.majflt += static_cast<long>(coord->sub_majflt[k].value.load(std::memory_order_acquire));
        sub_ru.nvcsw += static_cast<long>(coord->sub_nvcsw[k].value.load(std::memory_order_acquire));
        sub_ru.nivcsw += static_cast<long>(coord->sub_nivcsw[k].value.load(std::memory_order_acquire));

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
    row.backend_note = rmwImplName()
        + ";pub_loan=" + (pub_loan ? "true" : "false")
        + ";sub_loan=" + (sub_loan ? "true" : "false")
        + ";qos=Reliable";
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
    const int ncpus = bench::numCpus();
    const int core =
        (ncpus > 1) ? (1 + static_cast<int>(sub_idx % static_cast<std::size_t>(ncpus - 1))) : 0;
    bench::pinToCore(core);

    const std::string coord_name = "/bench_ros2_s3_" + tag;
    auto coord = CoordHandle::open(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s3_sub_" + tag + "_" + std::to_string(sub_idx));
    const std::string topic = "/bench_s3_" + tag;
    auto sub = node->create_subscription<MsgT>(topic, benchQos(), [](typename MsgT::ConstSharedPtr) {});
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub);

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    auto rx = std::make_unique<MsgT>();

    while (sub->get_publisher_count() == 0U)
    {
        ::usleep(1000);
    }
    if (sub_idx == 0U && use_loan && sub->can_loan_messages())
    {
        coord->wire_bytes.value.store(1ULL, std::memory_order_release);
    }
    coord->ready_count.value.fetch_add(1ULL, std::memory_order_acq_rel);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1; i <= total; ++i)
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
    coord->sub_minflt[sub_idx].value.store(static_cast<std::uint64_t>(ru.minflt), std::memory_order_release);
    coord->sub_majflt[sub_idx].value.store(static_cast<std::uint64_t>(ru.majflt), std::memory_order_release);
    coord->sub_nvcsw[sub_idx].value.store(static_cast<std::uint64_t>(ru.nvcsw), std::memory_order_release);
    coord->sub_nivcsw[sub_idx].value.store(static_cast<std::uint64_t>(ru.nivcsw), std::memory_order_release);

    while (coord->hold_phase.value.load(std::memory_order_acquire) == 0ULL)
    {
        ::usleep(500);
    }

    const std::string fpath =
        bench::scratchDir() + "/s3/ros2_s3_" + tag + "_" + std::to_string(sub_idx) + ".bin";
    std::ofstream ofs(fpath, std::ios::binary);
    ofs.write(
        reinterpret_cast<const char*>(samples.data()),
        static_cast<std::streamsize>(samples.size() * sizeof(std::uint64_t))
    );
}

// ============================================================================
// S4: ROS 2 Structured CDR Serialization (Nested4K)
// ============================================================================
NestedFrame makeNested4K()
{
    NestedFrame msg;
    msg.seq = 1ULL;
    msg.send_ns = 1735020000000000ULL;
    msg.frame_id = "sensor_fusion_frame_4kb";
    msg.chunks.resize(4U);
    for (std::uint32_t c = 0; c < 4U; ++c)
    {
        auto& ch = msg.chunks[c];
        ch.sensor_id = c + 1U;
        ch.label = "imu_lidar_chunk_" + std::to_string(c);
        ch.samples.resize(32U);
        for (std::uint32_t s = 0; s < 32U; ++s)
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
    auto coord = CoordHandle::create(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s4_sub_" + tag);
    const std::string topic = "/bench_s4_" + tag;
    auto sub = node->create_subscription<NestedFrame>(topic, benchQos(), [](NestedFrame::ConstSharedPtr) {});
    rclcpp::WaitSet wait_set;
    wait_set.add_subscription(sub);

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    NestedFrame rx;

    pid_t pub_pid = bench::spawnSelf(
        exe,
        { "--s4-pub", tag, std::to_string(warmup), std::to_string(iters) }
    );

    const std::uint64_t disc_deadline = bench::nowNs() + 15000000000ULL;
    while (sub->get_publisher_count() == 0U)
    {
        if (bench::nowNs() > disc_deadline)
        {
            throw std::runtime_error("ROS 2 S4 discovery timed out");
        }
        ::usleep(1000);
    }
    coord->ready_count.value.store(1ULL, std::memory_order_release);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};
    volatile std::uint64_t sink = 0;

    for (std::size_t i = 1; i <= total; ++i)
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
    bench::waitChildOrThrow(pub_pid, "ros2_s4_pub");

    const std::size_t wire_sz = static_cast<std::size_t>(coord->wire_bytes.value.load(std::memory_order_acquire));
    const bench::RusageSnap pub_ru {
        static_cast<long>(coord->pub_minflt.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_majflt.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_nvcsw.value.load(std::memory_order_acquire)),
        static_cast<long>(coord->pub_nivcsw.value.load(std::memory_order_acquire)),
    };

    bench::CsvRow row {};
    row.scenario = "S4_Serialized";
    row.transport = transport_label;
    row.mode = "Nested4K_CDR_E2E";
    row.payload_bytes = wire_sz;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, t_end_all - t_start_all);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = rmwImplName() + ";cdr";
    bench::printCsvRow(row);

    // Symmetric SubReadOnly microbenchmark: CDR deserialize via rclcpp::Serialization
    rclcpp::Serialization<NestedFrame> ser;
    NestedFrame tmpl = makeNested4K();
    rclcpp::SerializedMessage serialized;
    ser.serialize_message(&tmpl, &serialized);

    std::vector<std::uint64_t> read_samples;
    bench::preTouchSamples(read_samples, iters);
    NestedFrame decoded;
    std::uint64_t r_start = 0;
    bench::RusageSnap r_ru_start {};
    volatile std::uint64_t rsink = 0;
    for (std::size_t i = 0; i < warmup + iters; ++i)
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
    auto coord = CoordHandle::open(coord_name);

    auto node = std::make_shared<rclcpp::Node>("bench_s4_pub_" + tag);
    const std::string topic = "/bench_s4_" + tag;
    auto pub = node->create_publisher<NestedFrame>(topic, benchQos());

    NestedFrame msg = makeNested4K();
    {
        rclcpp::Serialization<NestedFrame> ser;
        rclcpp::SerializedMessage serialized;
        ser.serialize_message(&msg, &serialized);
        coord->wire_bytes.value.store(serialized.size(), std::memory_order_release);
    }

    while (pub->get_subscription_count() == 0U
        || coord->ready_count.value.load(std::memory_order_acquire) == 0ULL)
    {
        ::usleep(1000);
    }
    ::usleep(50000);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        msg.seq = i;
        msg.send_ns = bench::nowNs();
        pub->publish(msg);
        while (coord->ack[0].value.load(std::memory_order_acquire) < i)
        {
            bench::cpuPause();
        }
    }

    const auto ru = bench::diffRusage(ru_start, bench::readRusage());
    coord->pub_minflt.value.store(static_cast<std::uint64_t>(ru.minflt), std::memory_order_release);
    coord->pub_majflt.value.store(static_cast<std::uint64_t>(ru.majflt), std::memory_order_release);
    coord->pub_nvcsw.value.store(static_cast<std::uint64_t>(ru.nvcsw), std::memory_order_release);
    coord->pub_nivcsw.value.store(static_cast<std::uint64_t>(ru.nivcsw), std::memory_order_release);
}

void dispatchS1Initiator(
    const std::string& exe,
    const std::string& transport,
    std::size_t sz,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan
)
{
    switch (sz)
    {
        case 16U: runS1Initiator<Pod16, 16U>(exe, transport, tag, warmup, iters, use_loan); break;
        case 64U: runS1Initiator<Pod64, 64U>(exe, transport, tag, warmup, iters, use_loan); break;
        case 256U: runS1Initiator<Pod256, 256U>(exe, transport, tag, warmup, iters, use_loan); break;
        case 4096U: runS1Initiator<Pod4k, 4096U>(exe, transport, tag, warmup, iters, use_loan); break;
        case 65536U: runS1Initiator<Pod64k, 65536U>(exe, transport, tag, warmup, iters, use_loan); break;
        case 1048576U: runS1Initiator<Pod1m, 1048576U>(exe, transport, tag, warmup, iters, use_loan); break;
        case 4194304U: runS1Initiator<Pod4m, 4194304U>(exe, transport, tag, warmup, iters, use_loan); break;
        default: throw std::invalid_argument("Unsupported ROS 2 S1 size");
    }
}

void dispatchS1Worker(
    std::size_t sz,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool use_loan,
    const std::string& mpath
)
{
    switch (sz)
    {
        case 16U: runS1Worker<Pod16>(tag, warmup, iters, use_loan, mpath); break;
        case 64U: runS1Worker<Pod64>(tag, warmup, iters, use_loan, mpath); break;
        case 256U: runS1Worker<Pod256>(tag, warmup, iters, use_loan, mpath); break;
        case 4096U: runS1Worker<Pod4k>(tag, warmup, iters, use_loan, mpath); break;
        case 65536U: runS1Worker<Pod64k>(tag, warmup, iters, use_loan, mpath); break;
        case 1048576U: runS1Worker<Pod1m>(tag, warmup, iters, use_loan, mpath); break;
        case 4194304U: runS1Worker<Pod4m>(tag, warmup, iters, use_loan, mpath); break;
        default: throw std::invalid_argument("Unsupported ROS 2 S1 worker size");
    }
}

} // namespace

int main(int argc, char** argv)
{
    rclcpp::init(argc, argv);
    int rc = 0;
    try
    {
        if (argc >= 2)
        {
            const std::string_view cmd = argv[1];
            if (cmd == "--s1-worker" && argc >= 8)
            {
                dispatchS1Worker(
                    std::stoull(argv[2]),
                    argv[3],
                    std::stoull(argv[4]),
                    std::stoull(argv[5]),
                    std::string_view(argv[6]) == "1",
                    argv[7]
                );
                rclcpp::shutdown();
                return 0;
            }
            if (cmd == "--s2-pub" && argc >= 8)
            {
                const std::size_t sz = std::stoull(argv[2]);
                const bool use_loan = (std::string_view(argv[7]) == "1");
                if (sz == 64U)
                {
                    runS2Publisher<Pod64>(argv[3], std::stod(argv[4]), std::stoull(argv[5]), std::stoull(argv[6]), use_loan);
                }
                else if (sz == 1048576U)
                {
                    runS2Publisher<Pod1m>(argv[3], std::stod(argv[4]), std::stoull(argv[5]), std::stoull(argv[6]), use_loan);
                }
                else if (sz == 4194304U)
                {
                    runS2Publisher<Pod4m>(argv[3], std::stod(argv[4]), std::stoull(argv[5]), std::stoull(argv[6]), use_loan);
                }
                else
                {
                    throw std::invalid_argument("Unsupported ROS 2 S2 size");
                }
                rclcpp::shutdown();
                return 0;
            }
            if (cmd == "--s3-sub" && argc >= 8)
            {
                const std::size_t sz = std::stoull(argv[2]);
                const bool use_loan = (std::string_view(argv[7]) == "1");
                if (sz == 64U)
                {
                    runS3Subscriber<Pod64>(std::stoull(argv[3]), argv[4], std::stoull(argv[5]), std::stoull(argv[6]), use_loan);
                }
                else if (sz == 1048576U)
                {
                    runS3Subscriber<Pod1m>(std::stoull(argv[3]), argv[4], std::stoull(argv[5]), std::stoull(argv[6]), use_loan);
                }
                else
                {
                    throw std::invalid_argument("Unsupported ROS 2 S3 size");
                }
                rclcpp::shutdown();
                return 0;
            }
            if (cmd == "--s4-pub" && argc >= 5)
            {
                runS4Publisher(argv[2], std::stoull(argv[3]), std::stoull(argv[4]));
                rclcpp::shutdown();
                return 0;
            }
        }

        std::string transport_label = "ros2_" + rmwImplName();
        std::string mode = "all";
        bool use_loan = false;
        for (int i = 1; i < argc; ++i)
        {
            const std::string_view a = argv[i];
            if (a == "--transport" && i + 1 < argc)
            {
                transport_label = argv[++i];
            }
            else if (a == "--mode" && i + 1 < argc)
            {
                mode = argv[++i];
            }
            else if (a == "--loan")
            {
                use_loan = true;
            }
        }

        const std::string exe = argv[0];
        const std::string pid = std::to_string(::getpid());

        if (mode == "s1" || mode == "all")
        {
            const std::vector<std::size_t> sizes {
                16U, 64U, 256U, 4096U, 65536U, 1048576U, 4194304U
            };
            for (std::size_t sz: sizes)
            {
                const std::size_t warmup = (sz >= 1048576U) ? 100U : 1000U;
                const std::size_t iters = (sz >= 4194304U) ? 500U : ((sz >= 1048576U) ? 1000U : 10000U);
                dispatchS1Initiator(
                    exe, transport_label, sz, pid + "_" + std::to_string(sz), warmup, iters, use_loan
                );
            }
        }

        if (mode == "s2" || mode == "all")
        {
            runS2Subscriber<Pod64, 64U>(exe, transport_label, pid + "_64", 1000.0, 1000U, 10000U, use_loan);
            runS2Subscriber<Pod1m, 1048576U>(exe, transport_label, pid + "_1m", 100.0, 100U, 1000U, use_loan);
            runS2Subscriber<Pod4m, 4194304U>(exe, transport_label, pid + "_4m", 30.0, 30U, 300U, use_loan);
        }

        if (mode == "s3" || mode == "all")
        {
            for (std::size_t n: bench::fanoutCountsForHost())
            {
                runS3Coordinator<Pod64, 64U>(
                    exe, transport_label, n, pid + "_64_n" + std::to_string(n), 500U, 5000U, use_loan
                );
            }
            for (std::size_t n: bench::fanoutCountsForHost())
            {
                runS3Coordinator<Pod1m, 1048576U>(
                    exe, transport_label, n, pid + "_1m_n" + std::to_string(n), 100U, 500U, use_loan
                );
            }
        }

        if ((mode == "s4" || mode == "all") && !use_loan)
        {
            runS4Subscriber(exe, transport_label + "_CDR", pid + "_n4k", 500U, 5000U);
        }
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "ROS2 BENCH ERROR: %s\n", e.what());
        rc = 1;
    }
    rclcpp::shutdown();
    return rc;
}
