// Copyright 2026 siyiovo
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//    http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// C++ standard library
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <sys/wait.h>
#include <unistd.h>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "utils.hpp"

namespace {

using miniawarch::comm::BasePublisher;
using miniawarch::comm::BaseSubscriber;
using miniawarch::comm::PublisherLike;
using miniawarch::comm::SubscriberLike;
using miniawarch::comm::ZeroCopyPublisherLike;
using miniawarch::comm::ZeroCopySubscriberLike;
using miniawarch::comm::ipc::Publisher;
using miniawarch::comm::ipc::Subscriber;
using miniawarch::test::uniqueTestName;

struct SmallImuMsg {
    std::uint64_t timestamp_ns;
    std::uint32_t seq;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accel_x;
    float accel_y;
    float accel_z;
};

struct SmallImuTwin {
    std::uint64_t timestamp_ns;
    std::uint32_t seq;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accel_x;
    float accel_y;
    float accel_z;
};

struct Boundary64Msg {
    std::uint8_t data[64];
};

struct Boundary65Msg {
    std::uint8_t data[65];
};

struct LargeImageMsg {
    std::uint64_t timestamp_ns;
    std::uint64_t frame_id;
    std::uint8_t pixels[512];
};

static_assert(sizeof(SmallImuMsg) <= 64);
static_assert(sizeof(SmallImuMsg) == sizeof(SmallImuTwin));
static_assert(sizeof(Boundary64Msg) == 64);
static_assert(sizeof(Boundary65Msg) == 65);
static_assert(sizeof(LargeImageMsg) > 64);

static_assert(std::is_final_v<Publisher<SmallImuMsg>>);
static_assert(std::is_final_v<Subscriber<SmallImuMsg>>);
static_assert(std::is_final_v<Publisher<LargeImageMsg>>);
static_assert(std::is_final_v<Subscriber<LargeImageMsg>>);
static_assert(!std::is_polymorphic_v<Publisher<SmallImuMsg>>);
static_assert(!std::is_polymorphic_v<Subscriber<SmallImuMsg>>);
static_assert(!std::is_polymorphic_v<Publisher<LargeImageMsg>>);
static_assert(!std::is_polymorphic_v<Subscriber<LargeImageMsg>>);
static_assert(!Publisher<Boundary64Msg>::kPoolMode);
static_assert(Publisher<Boundary65Msg>::kPoolMode);

static_assert(PublisherLike<Publisher<SmallImuMsg>>);
static_assert(SubscriberLike<Subscriber<SmallImuMsg>>);
static_assert(!ZeroCopyPublisherLike<Publisher<SmallImuMsg>>);
static_assert(!ZeroCopySubscriberLike<Subscriber<SmallImuMsg>>);
static_assert(!PublisherLike<int>);
static_assert(!SubscriberLike<int>);
static_assert(!ZeroCopyPublisherLike<int>);
static_assert(!ZeroCopySubscriberLike<int>);

static_assert(PublisherLike<Publisher<LargeImageMsg>>);
static_assert(SubscriberLike<Subscriber<LargeImageMsg>>);
static_assert(ZeroCopyPublisherLike<Publisher<LargeImageMsg>>);
static_assert(ZeroCopySubscriberLike<Subscriber<LargeImageMsg>>);

class DummyNetPub final: public BasePublisher<DummyNetPub, SmallImuMsg> {
public:
    using Base = BasePublisher<DummyNetPub, SmallImuMsg>;

    explicit DummyNetPub(std::string_view topic): Base(topic) {}

private:
    friend class BasePublisher<DummyNetPub, SmallImuMsg>;

    bool publishImpl(const SmallImuMsg&) noexcept
    {
        ++published_;
        return true;
    }

    std::uint64_t droppedCountImpl() const noexcept
    {
        return 0;
    }

    std::uint64_t published_ { 0 };
};

class DummyNetSub final: public BaseSubscriber<DummyNetSub, SmallImuMsg> {
public:
    using Base = BaseSubscriber<DummyNetSub, SmallImuMsg>;

    explicit DummyNetSub(std::string_view topic): Base(topic) {}

private:
    friend class BaseSubscriber<DummyNetSub, SmallImuMsg>;

    bool subscribeImpl(SmallImuMsg& out) noexcept
    {
        if (delivered_)
        {
            return false;
        }
        out = SmallImuMsg { 1000ULL, 1U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F };
        delivered_ = true;
        return true;
    }

    bool delivered_ { false };
};

class ThrowingDummyPub final: public BasePublisher<ThrowingDummyPub, SmallImuMsg> {
public:
    using Base = BasePublisher<ThrowingDummyPub, SmallImuMsg>;

    explicit ThrowingDummyPub(std::string_view topic): Base(topic) {}

private:
    friend class BasePublisher<ThrowingDummyPub, SmallImuMsg>;

    bool publishImpl(const SmallImuMsg&)
    {
        return true;
    }

    std::uint64_t droppedCountImpl() const
    {
        return 0;
    }
};

static_assert(PublisherLike<DummyNetPub>);
static_assert(!ZeroCopyPublisherLike<DummyNetPub>);
static_assert(PublisherLike<ThrowingDummyPub>);
static_assert(SubscriberLike<DummyNetSub>);
static_assert(!ZeroCopySubscriberLike<DummyNetSub>);

static_assert(!std::is_constructible_v<BasePublisher<DummyNetPub, SmallImuMsg>, std::string_view>);
static_assert(!std::is_destructible_v<BasePublisher<DummyNetPub, SmallImuMsg>>);
static_assert(!std::is_copy_constructible_v<DummyNetPub>);
static_assert(!std::is_copy_assignable_v<DummyNetPub>);
static_assert(std::is_nothrow_move_constructible_v<DummyNetPub>);
static_assert(std::is_nothrow_move_assignable_v<DummyNetPub>);

static_assert(!std::is_constructible_v<BaseSubscriber<DummyNetSub, SmallImuMsg>, std::string_view>);
static_assert(!std::is_destructible_v<BaseSubscriber<DummyNetSub, SmallImuMsg>>);
static_assert(!std::is_copy_constructible_v<DummyNetSub>);
static_assert(!std::is_copy_assignable_v<DummyNetSub>);
static_assert(std::is_nothrow_move_constructible_v<DummyNetSub>);
static_assert(std::is_nothrow_move_assignable_v<DummyNetSub>);

static_assert(noexcept(std::declval<Publisher<SmallImuMsg>&>().publish(
    std::declval<const SmallImuMsg&>()
)));
static_assert(noexcept(std::declval<const Publisher<SmallImuMsg>&>().droppedCount()));
static_assert(noexcept(std::declval<Publisher<LargeImageMsg>&>().tryLoan()));
static_assert(noexcept(std::declval<Subscriber<SmallImuMsg>&>().subscribe(
    std::declval<SmallImuMsg&>()
)));
static_assert(noexcept(std::declval<Subscriber<SmallImuMsg>&>().subscribe()));
static_assert(noexcept(std::declval<Subscriber<LargeImageMsg>&>().tryBorrow()));
static_assert(!noexcept(std::declval<ThrowingDummyPub&>().publish(
    std::declval<const SmallImuMsg&>()
)));
static_assert(!noexcept(std::declval<const ThrowingDummyPub&>().droppedCount()));

std::string uniqueTopic(const char* suffix)
{
    return "test_ipc/" + uniqueTestName("p") + "/" + suffix;
}

TEST(IpcPubSubTest, InlineChannelBasicAndLateJoinO1)
{
    const std::string topic = uniqueTopic("imu");
    Publisher<SmallImuMsg> pub(topic);
    EXPECT_FALSE(Publisher<SmallImuMsg>::isPoolMode());
    EXPECT_EQ(pub.topic(), topic);
    EXPECT_EQ(pub.depth(), 64U);
    EXPECT_EQ(pub.droppedCount(), 0U);

    Subscriber<SmallImuMsg> early_sub(topic);
    EXPECT_EQ(early_sub.topic(), topic);
    EXPECT_EQ(early_sub.depth(), 64U);
    EXPECT_FALSE(early_sub.subscribe().has_value());

    for (std::uint32_t i = 1; i <= 200; ++i)
    {
        SmallImuMsg m {
            static_cast<std::uint64_t>(i) * 1000ULL,
            i,
            1.0F,
            2.0F,
            3.0F,
            0.0F,
            0.0F,
            9.81F,
        };
        EXPECT_TRUE(pub.publish(m));
    }

    auto early_msg = early_sub.subscribe();
    ASSERT_TRUE(early_msg.has_value());
    EXPECT_EQ(early_msg->seq, 200U);
    EXPECT_FALSE(early_sub.subscribe().has_value());

    Subscriber<SmallImuMsg> late_sub(topic);
    SmallImuMsg late_msg {};
    ASSERT_TRUE(late_sub.subscribe(late_msg));
    EXPECT_EQ(late_msg.seq, 200U);
    EXPECT_FALSE(late_sub.subscribe(late_msg));

    DummyNetPub net_pub("net/imu");
    EXPECT_EQ(net_pub.topic(), "net/imu");
    EXPECT_TRUE(net_pub.publish(late_msg));
    EXPECT_EQ(net_pub.droppedCount(), 0U);
    DummyNetPub moved_pub(std::move(net_pub));
    EXPECT_EQ(moved_pub.topic(), "net/imu");

    DummyNetSub net_sub("net/imu");
    EXPECT_EQ(net_sub.topic(), "net/imu");
    DummyNetSub moved_sub(std::move(net_sub));
    EXPECT_EQ(moved_sub.topic(), "net/imu");
    auto net_msg = moved_sub.subscribe();
    ASSERT_TRUE(net_msg.has_value());
    EXPECT_EQ(net_msg->seq, 1U);
    EXPECT_FALSE(moved_sub.subscribe().has_value());
}

TEST(IpcPubSubTest, PoolChannelZeroCopyLoanBorrowCopyAndDrops)
{
    const std::string topic = uniqueTopic("camera/rgb");
    Publisher<LargeImageMsg> pub(topic, 2);
    EXPECT_TRUE(Publisher<LargeImageMsg>::isPoolMode());
    EXPECT_EQ(pub.depth(), 2U);

    Subscriber<LargeImageMsg> sub1(topic);
    Subscriber<LargeImageMsg> sub2(topic);
    EXPECT_FALSE(sub1.tryBorrow().has_value());

    auto wh1 = pub.tryLoan();
    ASSERT_TRUE(wh1.has_value());
    auto* img1 = wh1->as<LargeImageMsg>();
    ASSERT_NE(img1, nullptr);
    img1->timestamp_ns = 10'000;
    img1->frame_id = 1;
    std::memset(img1->pixels, 0x3C, sizeof(img1->pixels));
    ASSERT_TRUE(pub.publish(std::move(*wh1)));

    auto rh1 = sub1.tryBorrow();
    auto rh2 = sub2.tryBorrow();
    ASSERT_TRUE(rh1.has_value());
    ASSERT_TRUE(rh2.has_value());
    EXPECT_EQ(rh1->as<LargeImageMsg>()->frame_id, 1U);
    EXPECT_EQ(rh2->as<LargeImageMsg>()->pixels[511], 0x3C);
    EXPECT_FALSE(sub1.tryBorrow().has_value());

    LargeImageMsg frame2 { 20'000, 2, {} };
    std::memset(frame2.pixels, 0x5A, sizeof(frame2.pixels));
    ASSERT_TRUE(pub.publish(frame2));

    EXPECT_FALSE(pub.tryLoan().has_value());
    EXPECT_FALSE(pub.publish(frame2));
    EXPECT_EQ(pub.droppedCount(), 2U);

    rh1->reset();
    rh2->reset();
    auto wh3 = pub.tryLoan();
    ASSERT_TRUE(wh3.has_value());
    wh3->as<LargeImageMsg>()->frame_id = 3;
    std::memset(wh3->as<LargeImageMsg>()->pixels, 0x77, sizeof(wh3->as<LargeImageMsg>()->pixels));
    ASSERT_TRUE(pub.publish(std::move(*wh3)));

    Subscriber<LargeImageMsg> late_sub(topic);
    auto late_copy = late_sub.subscribe();
    ASSERT_TRUE(late_copy.has_value());
    EXPECT_EQ(late_copy->frame_id, 3U);
    EXPECT_EQ(late_copy->pixels[0], 0x77);
    EXPECT_FALSE(late_sub.tryBorrow().has_value());
}

TEST(IpcPubSubTest, ProtocolMismatchAndInvalidConfigRejected)
{
    const std::string topic = uniqueTopic("contract");
    Publisher<SmallImuMsg> pub(topic);

    /* SmallImuTwin matches sizeof(SmallImuMsg) but carries a distinct compile-time TypeId */
    EXPECT_THROW((Subscriber<SmallImuTwin>(topic)), std::runtime_error);
    EXPECT_THROW((Subscriber<LargeImageMsg>(topic)), std::runtime_error);

    try
    {
        Publisher<SmallImuMsg> duplicate(topic);
        FAIL() << "expected EWOULDBLOCK on duplicate live publisher";
    } catch (const std::system_error& ex)
    {
        EXPECT_TRUE(ex.code().value() == EWOULDBLOCK || ex.code().value() == EAGAIN);
    }

    EXPECT_THROW((Publisher<SmallImuMsg>(uniqueTopic("bad_depth"), 3)), std::invalid_argument);
    EXPECT_THROW((Publisher<SmallImuMsg>("/leading/slash")), std::invalid_argument);
    EXPECT_THROW((Publisher<SmallImuMsg>("bad//double")), std::invalid_argument);
    EXPECT_THROW((Subscriber<SmallImuMsg>(uniqueTopic("nonexistent"))), std::system_error);
}

TEST(IpcPubSubTest, ForkMultiProcessZeroCopyAndPublisherRestartRecovery)
{
    const std::string topic = uniqueTopic("fork_img");

    int ready_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0)
    {
        try
        {
            (void)::close(ready_pipe[0]);
            Publisher<LargeImageMsg> pub(topic, 8);
            auto wh = pub.tryLoan();
            if (wh)
            {
                wh->as<LargeImageMsg>()->timestamp_ns = 999'000;
                wh->as<LargeImageMsg>()->frame_id = 42;
                std::memset(wh->as<LargeImageMsg>()->pixels, 0x7E, 512);
                (void)pub.publish(std::move(*wh));
            }
            const char ok = 'K';
            (void)::write(ready_pipe[1], &ok, 1);
            (void)::close(ready_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        } catch (...)
        {
            ::_exit(1);
        }
    }

    (void)::close(ready_pipe[1]);
    char sig = 0;
    ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
    (void)::close(ready_pipe[0]);
    ASSERT_EQ(sig, 'K');

    Subscriber<LargeImageMsg> old_sub(topic);
    auto old_rh = old_sub.tryBorrow();
    ASSERT_TRUE(old_rh.has_value());
    EXPECT_EQ(old_rh->as<LargeImageMsg>()->frame_id, 42U);
    EXPECT_EQ(old_rh->as<LargeImageMsg>()->pixels[0], 0x7E);

    ASSERT_EQ(::kill(child, SIGKILL), 0);
    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFSIGNALED(status));

    Publisher<LargeImageMsg> recovered_pub(topic, 8);
    auto wh2 = recovered_pub.tryLoan();
    ASSERT_TRUE(wh2.has_value());
    wh2->as<LargeImageMsg>()->frame_id = 777;
    std::memset(wh2->as<LargeImageMsg>()->pixels, 0x11, 512);
    ASSERT_TRUE(recovered_pub.publish(std::move(*wh2)));

    EXPECT_EQ(old_rh->as<LargeImageMsg>()->frame_id, 42U);
    EXPECT_EQ(old_rh->as<LargeImageMsg>()->pixels[511], 0x7E);

    Subscriber<LargeImageMsg> new_sub(topic);
    auto new_rh = new_sub.tryBorrow();
    ASSERT_TRUE(new_rh.has_value());
    EXPECT_EQ(new_rh->as<LargeImageMsg>()->frame_id, 777U);
}

TEST(IpcPubSubTest, ConcurrentInlineMultiReaderStress)
{
    const std::string topic = uniqueTopic("inline_stress");
    Publisher<SmallImuMsg> pub(topic, 64);

    std::atomic<bool> done { false };
    std::atomic<int> ready_readers { 0 };
    std::atomic<std::uint64_t> reads { 0 };
    constexpr int kReaders = 3;
    std::vector<std::thread> readers;
    for (int r = 0; r < kReaders; ++r)
    {
        readers.emplace_back([&]() {
            Subscriber<SmallImuMsg> sub(topic);
            ready_readers.fetch_add(1, std::memory_order_release);
            std::uint32_t last_seq = 0;
            SmallImuMsg m {};
            while (!done.load(std::memory_order_acquire))
            {
                if (sub.subscribe(m))
                {
                    EXPECT_EQ(m.timestamp_ns, static_cast<std::uint64_t>(m.seq) * 1250ULL);
                    EXPECT_GE(m.seq, last_seq);
                    last_seq = m.seq;
                    reads.fetch_add(1, std::memory_order_relaxed);
                }
            }
        });
    }

    while (ready_readers.load(std::memory_order_acquire) < kReaders)
    {
        std::this_thread::yield();
    }

    for (std::uint32_t seq = 1; seq <= 20000; ++seq)
    {
        SmallImuMsg m {
            static_cast<std::uint64_t>(seq) * 1250ULL,
            seq,
            0.1F,
            0.2F,
            0.3F,
            0.0F,
            0.0F,
            9.81F,
        };
        ASSERT_TRUE(pub.publish(m));
    }

    done.store(true, std::memory_order_release);
    for (auto& t: readers)
    {
        t.join();
    }
    EXPECT_GT(reads.load(std::memory_order_relaxed), 0U);
}

} // namespace
