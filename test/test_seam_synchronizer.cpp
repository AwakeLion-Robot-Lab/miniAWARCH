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
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/osal/time.hpp"
#include "utils.hpp"

namespace {

using miniawarch::comm::BaseSynchronizer;
using miniawarch::comm::HasTimestampTraitsCpt;
using miniawarch::comm::ReceivePolicy;
using miniawarch::comm::SynchronizerLikeCpt;
using miniawarch::comm::TrySyncSynchronizerLikeCpt;
using miniawarch::comm::ipc::Publisher;
using miniawarch::comm::ipc::SEAMSynchronizer;
using miniawarch::comm::ipc::Subscriber;
using miniawarch::osal::Duration;
using miniawarch::osal::MonotonicTimePoint;
using miniawarch::osal::RealtimeTimePoint;
using miniawarch::test::uniqueTestName;

struct ImuMsg {
    std::uint64_t timestamp_us;
    std::uint32_t id;
};

struct CamMsg {
    std::int64_t timestamp_ns;
    std::uint32_t frame;
};

struct LidarMsg {
    MonotonicTimePoint timestamp;
    std::uint32_t scan;
};

struct WallMsg {
    RealtimeTimePoint timestamp;
    std::uint32_t tick;
};

struct BareMsg {
    std::uint32_t seq;
};

struct BoolStampMsg {
    bool timestamp;
};

struct CharStampMsg {
    char timestamp;
};

struct MoveOnlyMsg {
    std::unique_ptr<int> payload;
};

struct NarrowSignedMsg {
    std::int32_t timestamp_ns;
    std::uint32_t id;
};

struct NarrowUnsignedMsg {
    std::uint32_t timestamp_ns;
    std::uint32_t id;
};

struct CustomStampMsg {
    std::int64_t custom_ns;
    std::uint32_t id;
};

struct LargeZeroCopyFrame {
    std::uint64_t id;
    std::array<unsigned char, 1024> bytes;
};

struct ThrowOnCopyMsg {
    int value { 0 };
    bool throw_on_copy { false };

    ThrowOnCopyMsg() noexcept = default;
    ThrowOnCopyMsg(int v, bool should_throw) noexcept: value(v), throw_on_copy(should_throw) {}

    ThrowOnCopyMsg(const ThrowOnCopyMsg& other):
        value(other.value),
        throw_on_copy(other.throw_on_copy)
    {
        if (other.throw_on_copy)
        {
            throw std::runtime_error("copy failed");
        }
    }

    ThrowOnCopyMsg& operator=(const ThrowOnCopyMsg&) = default;
    ThrowOnCopyMsg(ThrowOnCopyMsg&&) noexcept = default;
    ThrowOnCopyMsg& operator=(ThrowOnCopyMsg&&) noexcept = default;
};

} // namespace

namespace miniawarch::comm {
template<>
struct TimestampTraits<CustomStampMsg> {
    static constexpr std::int64_t nanoseconds(const CustomStampMsg& msg) noexcept
    {
        return msg.custom_ns;
    }
};
} // namespace miniawarch::comm

namespace {

static_assert(HasTimestampTraitsCpt<ImuMsg>);
static_assert(HasTimestampTraitsCpt<CamMsg>);
static_assert(HasTimestampTraitsCpt<LidarMsg>);
static_assert(HasTimestampTraitsCpt<WallMsg>);
static_assert(HasTimestampTraitsCpt<NarrowSignedMsg>);
static_assert(HasTimestampTraitsCpt<NarrowUnsignedMsg>);
static_assert(HasTimestampTraitsCpt<CustomStampMsg>);
static_assert(!HasTimestampTraitsCpt<BareMsg>);
static_assert(!HasTimestampTraitsCpt<BoolStampMsg>);
static_assert(!HasTimestampTraitsCpt<CharStampMsg>);

static_assert(
    miniawarch::comm::TimestampTraits<NarrowSignedMsg>::nanoseconds(NarrowSignedMsg { -42, 1 })
    == -42LL
);
static_assert(
    miniawarch::comm::TimestampTraits<NarrowSignedMsg>::nanoseconds(NarrowSignedMsg { 12345, 2 })
    == 12345LL
);
static_assert(
    miniawarch::comm::TimestampTraits<NarrowUnsignedMsg>::nanoseconds(
        NarrowUnsignedMsg { 4'000'000'000U, 3 }
    )
    == 4'000'000'000LL
);

using SeamCopyable = SEAMSynchronizer<8, ImuMsg, CamMsg>;
using SeamMoveOnly = SEAMSynchronizer<2, MoveOnlyMsg, WallMsg>;
using SeamBare = SEAMSynchronizer<4, BareMsg, BareMsg>;

template<typename SyncT, typename MsgT>
concept CanOneArgPush0Cpt = requires(SyncT& s, MsgT&& m) { s.template push<0>(std::move(m)); };

template<typename SyncT, typename Sub0, typename Sub1>
concept CanPollTwoCpt = requires(SyncT& s, Sub0& a, Sub1& b) { s.poll(a, b); };

static_assert(std::is_final_v<SeamCopyable>);
static_assert(!std::is_polymorphic_v<SeamCopyable>);
static_assert(SynchronizerLikeCpt<SeamCopyable, ImuMsg, CamMsg>);
static_assert(TrySyncSynchronizerLikeCpt<SeamCopyable, ImuMsg, CamMsg>);
static_assert(SynchronizerLikeCpt<SeamMoveOnly, MoveOnlyMsg, WallMsg>);
static_assert(TrySyncSynchronizerLikeCpt<SeamMoveOnly, MoveOnlyMsg, WallMsg>);
static_assert(!SynchronizerLikeCpt<int, ImuMsg, CamMsg>);
static_assert(!TrySyncSynchronizerLikeCpt<int, ImuMsg, CamMsg>);
static_assert(!CanOneArgPush0Cpt<SeamBare, BareMsg>);
static_assert(!CanPollTwoCpt<SeamBare, Subscriber<BareMsg>, Subscriber<BareMsg>>);
static_assert(!std::is_constructible_v<BaseSynchronizer<SeamCopyable, ImuMsg, CamMsg>>);
static_assert(!std::is_destructible_v<BaseSynchronizer<SeamCopyable, ImuMsg, CamMsg>>);
static_assert(!std::is_copy_constructible_v<SeamCopyable>);
static_assert(!std::is_copy_assignable_v<SeamCopyable>);
static_assert(std::is_nothrow_move_constructible_v<SeamCopyable>);
static_assert(std::is_nothrow_move_assignable_v<SeamCopyable>);
static_assert(noexcept(std::declval<SeamCopyable&>().push<0>(std::declval<ImuMsg>())));
static_assert(noexcept(std::declval<SeamCopyable&>().trySync()));
static_assert(noexcept(std::declval<SeamCopyable&>().reset()));
static_assert(noexcept(std::declval<SeamCopyable&>().syncAll(
    std::declval<void (*)(const ImuMsg&, const CamMsg&) noexcept>()
)));

std::string uniqueSyncTopic(const char* name)
{
    return "test_seam/" + uniqueTestName("s") + "/" + name;
}

TEST(SEAMSynchronizerTest, BoundValidationAndZeroBoundExactMatch)
{
    EXPECT_THROW(
        (SEAMSynchronizer<8, BareMsg, BareMsg>(Duration::fromNanoseconds(-1))),
        std::invalid_argument
    );

    SEAMSynchronizer<8, BareMsg, BareMsg> sync(Duration::zero());
    EXPECT_EQ(sync.getMaxDisparity(), Duration::zero());
    EXPECT_THROW(sync.setMaxDisparity(Duration::fromMilliseconds(-5)), std::invalid_argument);

    ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, 1000));
    ASSERT_TRUE(sync.push<0>(BareMsg { 2 }, 2000));
    ASSERT_TRUE(sync.push<1>(BareMsg { 10 }, 2000));

    auto matched = sync.trySync();
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(std::get<0>(*matched).seq, 2U);
    EXPECT_EQ(std::get<1>(*matched).seq, 10U);
    EXPECT_EQ(sync.getDiscardedCount<0>(), 1U);
    EXPECT_EQ(sync.getSyncedCount(), 1U);
    EXPECT_FALSE(sync.trySync().has_value());
}

TEST(SEAMSynchronizerTest, CrossChannelArrivalSkewRespectsDisparityBound)
{
    SEAMSynchronizer<16, CamMsg, LidarMsg> sync(Duration::fromMilliseconds(10));

    ASSERT_TRUE(sync.push<1>(LidarMsg { MonotonicTimePoint::fromNanoseconds(100'000'000), 1 }));
    ASSERT_TRUE(sync.push<0>(CamMsg { 20'000'000, 1 }));
    ASSERT_TRUE(sync.push<0>(CamMsg { 95'000'000, 2 }));

    auto m = sync.trySync();
    ASSERT_TRUE(m.has_value());
    EXPECT_EQ(std::get<0>(*m).frame, 2U);
    EXPECT_EQ(std::get<1>(*m).scan, 1U);
    EXPECT_EQ(sync.getDiscardedCount<0>(), 1U);
    EXPECT_EQ(sync.getDiscardedCount<1>(), 0U);
}

TEST(SEAMSynchronizerTest, ThreeChannelMultiRateOptimalSync)
{
    /* 100 Hz IMU (10 ms), 25 Hz Camera (40 ms + 3 ms), 20 Hz LiDAR (50 ms + 5 ms), bound 15 ms */
    SEAMSynchronizer<32, ImuMsg, CamMsg, LidarMsg> sync(Duration::fromMilliseconds(15));

    for (std::uint32_t i = 0; i < 20; ++i)
    {
        ASSERT_TRUE(sync.push<0>(ImuMsg { static_cast<std::uint64_t>(i) * 10'000ULL, i }));
    }
    for (std::uint32_t c = 0; c < 5; ++c)
    {
        const std::int64_t ts = static_cast<std::int64_t>(c) * 40'000'000LL + 3'000'000LL;
        ASSERT_TRUE(sync.push<1>(CamMsg { ts, c }));
    }
    for (std::uint32_t l = 0; l < 4; ++l)
    {
        const std::int64_t ts = static_cast<std::int64_t>(l) * 50'000'000LL + 5'000'000LL;
        ASSERT_TRUE(sync.push<2>(LidarMsg { MonotonicTimePoint::fromNanoseconds(ts), l }));
    }

    std::vector<std::tuple<std::uint32_t, std::uint32_t, std::uint32_t>> pairs;
    const std::size_t n =
        sync.syncAll([&](const ImuMsg& imu, const CamMsg& cam, const LidarMsg& lid) {
            const std::int64_t t0 = static_cast<std::int64_t>(imu.timestamp_us) * 1000LL;
            const std::int64_t t1 = cam.timestamp_ns;
            const std::int64_t t2 = lid.timestamp.nanoseconds();
            const std::int64_t lo = std::min({ t0, t1, t2 });
            const std::int64_t hi = std::max({ t0, t1, t2 });
            EXPECT_LE(hi - lo, 15'000'000LL);
            pairs.emplace_back(imu.id, cam.frame, lid.scan);
        });

    EXPECT_EQ(n, pairs.size());
    EXPECT_EQ(sync.getSyncedCount(), pairs.size());
    /* optimal feasible triples: (0,0,0)@0..5ms, (4,1,1)@40..55ms, (15,4,3)@150..163ms */
    ASSERT_EQ(pairs.size(), 3U);
    EXPECT_EQ(pairs[0], std::make_tuple(0U, 0U, 0U));
    EXPECT_EQ(pairs[1], std::make_tuple(4U, 1U, 1U));
    EXPECT_EQ(pairs[2], std::make_tuple(15U, 4U, 3U));
}

TEST(SEAMSynchronizerTest, OverflowEqualTimestampsOutOfOrderAndExtremeBounds)
{
    SEAMSynchronizer<2, BareMsg, BareMsg> sync(Duration::fromMilliseconds(5));

    ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, 10'000'000));
    ASSERT_TRUE(sync.push<0>(BareMsg { 2 }, 20'000'000));
    ASSERT_TRUE(sync.push<0>(BareMsg { 3 }, 30'000'000));
    EXPECT_EQ(sync.getSize<0>(), 2U);
    EXPECT_EQ(sync.getDroppedCount<0>(), 1U);

    EXPECT_FALSE(sync.push<0>(BareMsg { 99 }, 25'000'000));
    EXPECT_EQ(sync.getOutOfOrderCount<0>(), 1U);

    /* equal timestamp on the same channel is accepted (non-decreasing monotonicity) */
    ASSERT_TRUE(sync.push<0>(BareMsg { 4 }, 30'000'000));
    EXPECT_EQ(sync.getDroppedCount<0>(), 2U);

    ASSERT_TRUE(sync.push<1>(BareMsg { 10 }, 31'000'000));
    auto matched = sync.trySync();
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(std::get<0>(*matched).seq, 3U);
    EXPECT_EQ(std::get<1>(*matched).seq, 10U);

    /* exact unsigned disparity rejects INT64_MAX - INT64_MIN even when max_disparity == Duration::max() */
    sync.reset();
    sync.setMaxDisparity(Duration::max());
    EXPECT_EQ(sync.getSize<0>(), 0U);
    EXPECT_EQ(sync.getSyncedCount(), 0U);
    ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, std::numeric_limits<std::int64_t>::min()));
    ASSERT_TRUE(sync.push<1>(BareMsg { 2 }, std::numeric_limits<std::int64_t>::max()));
    EXPECT_FALSE(sync.trySync().has_value());
    EXPECT_EQ(sync.getDiscardedCount<0>(), 1U);
}

TEST(SEAMSynchronizerTest, MoveOnlyHandlesAndCapacityOne)
{
    SEAMSynchronizer<1, MoveOnlyMsg, WallMsg> sync(Duration::fromMilliseconds(2));

    ASSERT_TRUE(sync.push<0>(MoveOnlyMsg { std::make_unique<int>(10) }, 1'000'000));
    ASSERT_TRUE(sync.push<0>(MoveOnlyMsg { std::make_unique<int>(20) }, 10'000'000));
    EXPECT_EQ(sync.getDroppedCount<0>(), 1U);

    ASSERT_TRUE(sync.push<1>(WallMsg { RealtimeTimePoint::fromNanoseconds(11'000'000), 5 }));

    int got_val = 0;
    std::uint32_t got_tick = 0;
    const std::size_t n = sync.syncAll([&](std::tuple<MoveOnlyMsg, WallMsg>&& tup) {
        got_val = *std::get<0>(tup).payload;
        got_tick = std::get<1>(tup).tick;
    });
    EXPECT_EQ(n, 1U);
    EXPECT_EQ(got_val, 20);
    EXPECT_EQ(got_tick, 5U);
}

TEST(SEAMSynchronizerTest, PollIntegrationWithIpcPubSub)
{
    const std::string t_imu = uniqueSyncTopic("imu");
    const std::string t_cam = uniqueSyncTopic("cam");

    Publisher<ImuMsg> pub_imu(t_imu);
    Publisher<CamMsg> pub_cam(t_cam);
    Subscriber<ImuMsg> sub_imu(t_imu);
    Subscriber<CamMsg> sub_cam(t_cam);

    SEAMSynchronizer<8, ImuMsg, CamMsg> sync(Duration::fromMilliseconds(5));

    ASSERT_TRUE(pub_imu.publish(ImuMsg { 100'000ULL, 7 }));
    ASSERT_TRUE(pub_cam.publish(CamMsg { 102'000'000LL, 3 }));

    std::uint32_t got_imu = 0;
    std::uint32_t got_cam = 0;
    const std::size_t synced = sync.pollAndSync(
        [&](const ImuMsg& imu, const CamMsg& cam) {
            got_imu = imu.id;
            got_cam = cam.frame;
        },
        sub_imu,
        sub_cam
    );

    EXPECT_EQ(synced, 1U);
    EXPECT_EQ(got_imu, 7U);
    EXPECT_EQ(got_cam, 3U);
}

TEST(SEAMSynchronizerTest, NarrowCustomTraitsMoveAndExceptionSafety)
{
    SEAMSynchronizer<4, NarrowSignedMsg, CustomStampMsg> sync(Duration::fromNanoseconds(100));
    ASSERT_TRUE(sync.push<0>(NarrowSignedMsg { -500, 1 }));
    ASSERT_TRUE(sync.push<1>(CustomStampMsg { -450, 2 }));

    auto moved = std::move(sync);
    SEAMSynchronizer<4, NarrowSignedMsg, CustomStampMsg> assigned(Duration::zero());
    assigned = std::move(moved);
    EXPECT_EQ(assigned.getMaxDisparity(), Duration::fromNanoseconds(100));

    auto matched = assigned.trySync();
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(std::get<0>(*matched).id, 1U);
    EXPECT_EQ(std::get<1>(*matched).id, 2U);

    /* throwing copy on a full queue leaves prior entry and monotonicity intact */
    SEAMSynchronizer<1, ThrowOnCopyMsg, BareMsg> safe_sync(Duration::fromMilliseconds(5));
    ASSERT_TRUE(safe_sync.push<0>(ThrowOnCopyMsg { 11, false }, 1'000'000));
    const ThrowOnCopyMsg poison { 99, true };
    EXPECT_THROW((void)safe_sync.push<0>(poison, 2'000'000), std::runtime_error);
    EXPECT_EQ(safe_sync.getSize<0>(), 1U);
    EXPECT_EQ(safe_sync.getDroppedCount<0>(), 0U);

    ASSERT_TRUE(safe_sync.push<1>(BareMsg { 7 }, 1'000'000));
    auto res = safe_sync.trySync();
    ASSERT_TRUE(res.has_value());
    EXPECT_EQ(std::get<0>(*res).value, 11);
    EXPECT_EQ(std::get<1>(*res).seq, 7U);
}

TEST(SEAMSynchronizerTest, ExplicitPruningRejectsDelayedSamplesUntilReset)
{
    SEAMSynchronizer<4, BareMsg, BareMsg> sync(
        Duration::fromNanoseconds(1),
        Duration::fromNanoseconds(30)
    );
    EXPECT_EQ(sync.pruneStale(131), 0U);
    EXPECT_EQ(sync.pruneStale(110), 0U);
    ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, 100));
    EXPECT_EQ(sync.getSize<0>(), 0U);
    EXPECT_EQ(sync.getDiscardedCount<0>(), 1U);
    ASSERT_TRUE(sync.push<0>(BareMsg { 2 }, 101));
    EXPECT_EQ(sync.getSize<0>(), 1U);
    sync.reset();
    ASSERT_TRUE(sync.push<0>(BareMsg { 3 }, 100));
    EXPECT_EQ(sync.getSize<0>(), 1U);
}

TEST(SEAMSynchronizerTest, StalledChannelZeroCopyPoolHeadroomSmallCapacityAndStalePrune)
{
    using Handle = Subscriber<LargeZeroCopyFrame>::ReadHandle;

    /* 1. default depth=8 pool: stalled channel 1 never starves active topic publisher */
    {
        const std::string topic = uniqueSyncTopic("left_d8");
        Publisher<LargeZeroCopyFrame> pub(topic);
        Subscriber<LargeZeroCopyFrame> sub(topic);
        SEAMSynchronizer<8, Handle, Handle> sync(Duration::fromMilliseconds(1));

        for (std::uint64_t i = 0; i < 8U; ++i)
        {
            auto wh = pub.tryLoan();
            ASSERT_TRUE(wh.has_value());
            wh->as<LargeZeroCopyFrame>()->id = i;
            ASSERT_TRUE(pub.publish(std::move(*wh)));
            auto rh = sub.tryBorrow();
            ASSERT_TRUE(rh.has_value());
            EXPECT_EQ(rh->getPoolSlotCount(), 8U);
            ASSERT_TRUE(sync.push<0>(std::move(*rh), static_cast<std::int64_t>(i) * 33'333'333LL));
            EXPECT_FALSE(sync.trySync().has_value());
        }

        EXPECT_EQ(sync.getSize<0>(), 6U);
        EXPECT_EQ(sync.getDroppedCount<0>(), 2U);
        for (int i = 0; i < 1000; ++i)
        {
            ASSERT_TRUE(pub.tryLoan().has_value());
            ASSERT_TRUE(
                pub.publish(LargeZeroCopyFrame { static_cast<std::uint64_t>(100 + i), {} })
            );
        }
        EXPECT_EQ(pub.getDroppedCount(), 0U);
    }

    /* 2. small depth=4 pool: caps held handles to 2 so back-to-back publishes never stall */
    {
        const std::string topic = uniqueSyncTopic("left_d4");
        Publisher<LargeZeroCopyFrame> pub(topic, 4U);
        Subscriber<LargeZeroCopyFrame> sub(topic);
        SEAMSynchronizer<8, Handle, Handle> sync(Duration::fromMilliseconds(1));

        for (std::uint64_t i = 0; i < 8U; ++i)
        {
            auto wh = pub.tryLoan();
            ASSERT_TRUE(wh.has_value());
            wh->as<LargeZeroCopyFrame>()->id = i;
            ASSERT_TRUE(pub.publish(std::move(*wh)));
            auto rh = sub.tryBorrow();
            ASSERT_TRUE(rh.has_value());
            ASSERT_TRUE(sync.push<0>(std::move(*rh), static_cast<std::int64_t>(i) * 20'000'000LL));
        }

        EXPECT_EQ(sync.getSize<0>(), 2U);
        EXPECT_EQ(sync.getDroppedCount<0>(), 6U);
        for (int i = 0; i < 1000; ++i)
        {
            ASSERT_TRUE(
                pub.publish(LargeZeroCopyFrame { static_cast<std::uint64_t>(200 + i), {} })
            );
        }
        EXPECT_EQ(pub.getDroppedCount(), 0U);
    }

    /* 3. minimal depth=2 pool: stalled peer + intermittent polling never blocks active commits */
    {
        const std::string topic_active = uniqueSyncTopic("left_d2_active");
        const std::string topic_stalled = uniqueSyncTopic("right_d2_stalled");
        Publisher<LargeZeroCopyFrame> pub_active(topic_active, 2U);
        Publisher<LargeZeroCopyFrame> pub_stalled(topic_stalled, 2U);
        Subscriber<LargeZeroCopyFrame> sub_active(topic_active);
        Subscriber<LargeZeroCopyFrame> sub_stalled(topic_stalled);
        Subscriber<LargeZeroCopyFrame> observer(topic_active);
        SEAMSynchronizer<8, Handle, Handle> sync(
            Duration::fromMilliseconds(5),
            Duration::fromMilliseconds(50)
        );
        EXPECT_EQ(sync.getMaxPendingSpan(), Duration::fromMilliseconds(50));

        /* intermittent polling: 20 rounds x 10 committed frames per poll while peer is stalled */
        std::uint64_t seq = 0;
        for (int round = 0; round < 20; ++round)
        {
            for (int f = 0; f < 5; ++f)
            {
                auto wh = pub_active.tryLoan();
                ASSERT_TRUE(wh.has_value());
                wh->as<LargeZeroCopyFrame>()->id = ++seq;
                wh->as<LargeZeroCopyFrame>()->bytes[0] = static_cast<unsigned char>(seq & 0xFFU);
                ASSERT_TRUE(pub_active.publish(std::move(*wh)));
            }
            for (int f = 0; f < 5; ++f)
            {
                LargeZeroCopyFrame frame { ++seq, {} };
                frame.bytes[0] = static_cast<unsigned char>(seq & 0xFFU);
                ASSERT_TRUE(pub_active.publish(frame));
            }

            auto rh0 = sub_active.tryBorrow();
            ASSERT_TRUE(rh0.has_value());
            EXPECT_EQ(rh0->getPoolSlotCount(), 2U);
            ASSERT_TRUE(
                sync.push<0>(std::move(*rh0), static_cast<std::int64_t>(seq) * 10'000'000LL)
            );
            EXPECT_FALSE(sub_stalled.tryBorrow().has_value());
            EXPECT_FALSE(sync.trySync().has_value());
            EXPECT_EQ(sync.getSize<0>(), 0U);
        }
        EXPECT_EQ(pub_active.getDroppedCount(), 0U);
        EXPECT_GE(sync.getDiscardedCount<0>(), 20U);

        /* verify an independent observer sees the newest committed frame */
        auto obs_rh = observer.tryBorrow();
        ASSERT_TRUE(obs_rh.has_value());
        EXPECT_EQ(obs_rh->as<LargeZeroCopyFrame>()->id, seq);
        obs_rh->reset();

        /* stalled peer recovers: same-poll depth=2 handles still match into a synced tuple */
        const std::uint64_t sync_id = ++seq;
        const std::int64_t sync_ts = static_cast<std::int64_t>(sync_id) * 10'000'000LL;
        ASSERT_TRUE(pub_active.publish(LargeZeroCopyFrame { sync_id, {} }));
        ASSERT_TRUE(pub_stalled.publish(LargeZeroCopyFrame { 9999U, {} }));
        auto rh0 = sub_active.tryBorrow();
        auto rh1 = sub_stalled.tryBorrow();
        ASSERT_TRUE(rh0.has_value());
        ASSERT_TRUE(rh1.has_value());
        ASSERT_TRUE(sync.push<0>(std::move(*rh0), sync_ts));
        ASSERT_TRUE(sync.push<1>(std::move(*rh1), sync_ts + 1'000'000LL));
        auto matched = sync.trySync();
        ASSERT_TRUE(matched.has_value());
        EXPECT_EQ(std::get<0>(*matched).as<LargeZeroCopyFrame>()->id, sync_id);
        EXPECT_EQ(std::get<1>(*matched).as<LargeZeroCopyFrame>()->id, 9999U);
        matched.reset();

        /* explicit pruneStale also releases a depth=2 handle held before trySync() */
        ASSERT_TRUE(pub_active.publish(LargeZeroCopyFrame { ++seq, {} }));
        auto stale_rh = sub_active.tryBorrow();
        ASSERT_TRUE(stale_rh.has_value());
        ASSERT_TRUE(sync.push<0>(std::move(*stale_rh), sync_ts + 20'000'000LL));
        EXPECT_EQ(sync.getSize<0>(), 1U);
        EXPECT_EQ(sync.pruneStale(sync_ts + 200'000'000LL), 1U);
        EXPECT_EQ(sync.getSize<0>(), 0U);
        for (int i = 0; i < 50; ++i)
        {
            ASSERT_TRUE(pub_active.publish(LargeZeroCopyFrame { ++seq, {} }));
        }
        EXPECT_EQ(pub_active.getDroppedCount(), 0U);
    }

    /* 4. config validation, setMaxBuffered<I>(), auto stale prune on push, and Sequential poll */
    {
        EXPECT_THROW(
            (SEAMSynchronizer<4, BareMsg, BareMsg>(
                Duration::fromMilliseconds(5),
                Duration::fromNanoseconds(-1)
            )),
            std::invalid_argument
        );

        SEAMSynchronizer<4, BareMsg, BareMsg> sync(Duration::fromMilliseconds(5));
        EXPECT_THROW(sync.setMaxPendingSpan(Duration::fromNanoseconds(-1)), std::invalid_argument);
        EXPECT_THROW(sync.setMaxBuffered<0>(0U), std::invalid_argument);
        EXPECT_THROW(sync.setMaxBuffered<0>(5U), std::invalid_argument);

        ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, 10'000'000));
        ASSERT_TRUE(sync.push<0>(BareMsg { 2 }, 20'000'000));
        ASSERT_TRUE(sync.push<0>(BareMsg { 3 }, 30'000'000));
        sync.setMaxBuffered<0>(2U);
        EXPECT_EQ(sync.getMaxBuffered<0>(), 2U);
        EXPECT_EQ(sync.getSize<0>(), 2U);
        EXPECT_EQ(sync.getDroppedCount<0>(), 1U);

        sync.setMaxPendingSpan(Duration::fromMilliseconds(15));
        ASSERT_TRUE(sync.push<0>(BareMsg { 4 }, 100'000'000));
        EXPECT_EQ(sync.getSize<0>(), 1U);
        EXPECT_EQ(sync.getDiscardedCount<0>(), 2U);

        /* delayed entry already lagging max_seen_ts_ns_ beyond max_pending_span is discarded */
        ASSERT_TRUE(sync.push<1>(BareMsg { 10 }, 50'000'000));
        EXPECT_EQ(sync.getSize<1>(), 0U);
        EXPECT_EQ(sync.getDiscardedCount<1>(), 1U);

        /* reset preserves configured bounds and max_buffered */
        sync.reset();
        EXPECT_EQ(sync.getMaxBuffered<0>(), 2U);
        EXPECT_EQ(sync.getMaxPendingSpan(), Duration::fromMilliseconds(15));
    }

    /* 5. SEAMSynchronizer::pollAndSync with Sequential subscribers drains multi-frame bursts */
    {
        const std::string t_imu = uniqueSyncTopic("seq_poll_imu");
        const std::string t_cam = uniqueSyncTopic("seq_poll_cam");
        Publisher<ImuMsg> pub_imu(t_imu);
        Publisher<CamMsg> pub_cam(t_cam);
        Subscriber<ImuMsg> sub_imu(t_imu, ReceivePolicy::Sequential);
        Subscriber<CamMsg> sub_cam(t_cam, ReceivePolicy::Sequential);
        SEAMSynchronizer<8, ImuMsg, CamMsg> sync(Duration::fromMilliseconds(2));

        for (std::uint32_t i = 1; i <= 4U; ++i)
        {
            ASSERT_TRUE(pub_imu.publish(ImuMsg { i * 10'000ULL, i }));
            ASSERT_TRUE(pub_cam.publish(CamMsg { static_cast<std::int64_t>(i) * 10'000'000LL, i }));
        }

        std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
        const std::size_t n = sync.pollAndSync(
            [&](const ImuMsg& imu, const CamMsg& cam) { pairs.emplace_back(imu.id, cam.frame); },
            sub_imu,
            sub_cam
        );
        EXPECT_EQ(n, 4U);
        ASSERT_EQ(pairs.size(), 4U);
        for (std::uint32_t i = 0; i < 4U; ++i)
        {
            EXPECT_EQ(pairs[i], std::make_pair(i + 1U, i + 1U));
        }
    }
}

} // namespace
