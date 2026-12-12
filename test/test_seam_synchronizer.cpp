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
using miniawarch::comm::HasTimestampTraits;
using miniawarch::comm::SynchronizerLike;
using miniawarch::comm::TrySyncSynchronizerLike;
using miniawarch::comm::ipc::Publisher;
using miniawarch::comm::ipc::SeamSynchronizer;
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

static_assert(HasTimestampTraits<ImuMsg>);
static_assert(HasTimestampTraits<CamMsg>);
static_assert(HasTimestampTraits<LidarMsg>);
static_assert(HasTimestampTraits<WallMsg>);
static_assert(HasTimestampTraits<NarrowSignedMsg>);
static_assert(HasTimestampTraits<NarrowUnsignedMsg>);
static_assert(HasTimestampTraits<CustomStampMsg>);
static_assert(!HasTimestampTraits<BareMsg>);
static_assert(!HasTimestampTraits<BoolStampMsg>);
static_assert(!HasTimestampTraits<CharStampMsg>);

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

using SeamCopyable = SeamSynchronizer<8, ImuMsg, CamMsg>;
using SeamMoveOnly = SeamSynchronizer<2, MoveOnlyMsg, WallMsg>;
using SeamBare = SeamSynchronizer<4, BareMsg, BareMsg>;

template<typename SyncT, typename MsgT>
concept CanOneArgPush0 = requires(SyncT& s, MsgT&& m) { s.template push<0>(std::move(m)); };

template<typename SyncT, typename Sub0, typename Sub1>
concept CanPollTwo = requires(SyncT& s, Sub0& a, Sub1& b) { s.poll(a, b); };

static_assert(std::is_final_v<SeamCopyable>);
static_assert(!std::is_polymorphic_v<SeamCopyable>);
static_assert(SynchronizerLike<SeamCopyable, ImuMsg, CamMsg>);
static_assert(TrySyncSynchronizerLike<SeamCopyable, ImuMsg, CamMsg>);
static_assert(SynchronizerLike<SeamMoveOnly, MoveOnlyMsg, WallMsg>);
static_assert(TrySyncSynchronizerLike<SeamMoveOnly, MoveOnlyMsg, WallMsg>);
static_assert(!SynchronizerLike<int, ImuMsg, CamMsg>);
static_assert(!TrySyncSynchronizerLike<int, ImuMsg, CamMsg>);
static_assert(!CanOneArgPush0<SeamBare, BareMsg>);
static_assert(!CanPollTwo<SeamBare, Subscriber<BareMsg>, Subscriber<BareMsg>>);
static_assert(!std::is_constructible_v<BaseSynchronizer<SeamCopyable, ImuMsg, CamMsg>>);
static_assert(!std::is_destructible_v<BaseSynchronizer<SeamCopyable, ImuMsg, CamMsg>>);
static_assert(!std::is_copy_constructible_v<SeamCopyable>);
static_assert(!std::is_copy_assignable_v<SeamCopyable>);
static_assert(std::is_nothrow_move_constructible_v<SeamCopyable>);
static_assert(std::is_nothrow_move_assignable_v<SeamCopyable>);
static_assert(noexcept(std::declval<SeamCopyable&>().push<0>(std::declval<ImuMsg>())));
static_assert(noexcept(std::declval<SeamCopyable&>().trySync()));
static_assert(noexcept(std::declval<SeamCopyable&>().reset()));
static_assert(
    noexcept(std::declval<SeamCopyable&>().syncAll(
        std::declval<void (*)(const ImuMsg&, const CamMsg&) noexcept>()
    ))
);

std::string uniqueSyncTopic(const char* name)
{
    return "test_seam/" + uniqueTestName("s") + "/" + name;
}

TEST(SeamSynchronizerTest, BoundValidationAndZeroBoundExactMatch)
{
    EXPECT_THROW(
        (SeamSynchronizer<8, BareMsg, BareMsg>(Duration::fromNanoseconds(-1))),
        std::invalid_argument
    );

    SeamSynchronizer<8, BareMsg, BareMsg> sync(Duration::zero());
    EXPECT_EQ(sync.bound(), Duration::zero());
    EXPECT_THROW(sync.setBound(Duration::fromMilliseconds(-5)), std::invalid_argument);

    ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, 1000));
    ASSERT_TRUE(sync.push<0>(BareMsg { 2 }, 2000));
    ASSERT_TRUE(sync.push<1>(BareMsg { 10 }, 2000));

    auto matched = sync.trySync();
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(std::get<0>(*matched).seq, 2U);
    EXPECT_EQ(std::get<1>(*matched).seq, 10U);
    EXPECT_EQ(sync.discardedCount<0>(), 1U);
    EXPECT_EQ(sync.syncedCount(), 1U);
    EXPECT_FALSE(sync.trySync().has_value());
}

TEST(SeamSynchronizerTest, CrossChannelArrivalSkewRespectsDisparityBound)
{
    SeamSynchronizer<16, CamMsg, LidarMsg> sync(Duration::fromMilliseconds(10));

    ASSERT_TRUE(sync.push<1>(LidarMsg { MonotonicTimePoint::fromNanoseconds(100'000'000), 1 }));
    ASSERT_TRUE(sync.push<0>(CamMsg { 20'000'000, 1 }));
    ASSERT_TRUE(sync.push<0>(CamMsg { 95'000'000, 2 }));

    auto m = sync.trySync();
    ASSERT_TRUE(m.has_value());
    EXPECT_EQ(std::get<0>(*m).frame, 2U);
    EXPECT_EQ(std::get<1>(*m).scan, 1U);
    EXPECT_EQ(sync.discardedCount<0>(), 1U);
    EXPECT_EQ(sync.discardedCount<1>(), 0U);
}

TEST(SeamSynchronizerTest, ThreeChannelMultiRateOptimalSync)
{
    /* 100 Hz IMU (10 ms), 25 Hz Camera (40 ms + 3 ms), 20 Hz LiDAR (50 ms + 5 ms), bound 15 ms */
    SeamSynchronizer<32, ImuMsg, CamMsg, LidarMsg> sync(Duration::fromMilliseconds(15));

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
    const std::size_t n = sync.syncAll(
        [&](const ImuMsg& imu, const CamMsg& cam, const LidarMsg& lid) {
            const std::int64_t t0 = static_cast<std::int64_t>(imu.timestamp_us) * 1000LL;
            const std::int64_t t1 = cam.timestamp_ns;
            const std::int64_t t2 = lid.timestamp.nanoseconds();
            const std::int64_t lo = std::min({ t0, t1, t2 });
            const std::int64_t hi = std::max({ t0, t1, t2 });
            EXPECT_LE(hi - lo, 15'000'000LL);
            pairs.emplace_back(imu.id, cam.frame, lid.scan);
        }
    );

    EXPECT_EQ(n, pairs.size());
    EXPECT_EQ(sync.syncedCount(), pairs.size());
    /* optimal feasible triples: (0,0,0)@0..5ms, (4,1,1)@40..55ms, (15,4,3)@150..163ms */
    ASSERT_EQ(pairs.size(), 3U);
    EXPECT_EQ(pairs[0], std::make_tuple(0U, 0U, 0U));
    EXPECT_EQ(pairs[1], std::make_tuple(4U, 1U, 1U));
    EXPECT_EQ(pairs[2], std::make_tuple(15U, 4U, 3U));
}

TEST(SeamSynchronizerTest, OverflowEqualTimestampsOutOfOrderAndExtremeBounds)
{
    SeamSynchronizer<2, BareMsg, BareMsg> sync(Duration::fromMilliseconds(5));

    ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, 10'000'000));
    ASSERT_TRUE(sync.push<0>(BareMsg { 2 }, 20'000'000));
    ASSERT_TRUE(sync.push<0>(BareMsg { 3 }, 30'000'000));
    EXPECT_EQ(sync.size<0>(), 2U);
    EXPECT_EQ(sync.droppedCount<0>(), 1U);

    EXPECT_FALSE(sync.push<0>(BareMsg { 99 }, 25'000'000));
    EXPECT_EQ(sync.outOfOrderCount<0>(), 1U);

    /* equal timestamp on the same channel is accepted (non-decreasing monotonicity) */
    ASSERT_TRUE(sync.push<0>(BareMsg { 4 }, 30'000'000));
    EXPECT_EQ(sync.droppedCount<0>(), 2U);

    ASSERT_TRUE(sync.push<1>(BareMsg { 10 }, 31'000'000));
    auto matched = sync.trySync();
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(std::get<0>(*matched).seq, 3U);
    EXPECT_EQ(std::get<1>(*matched).seq, 10U);

    /* exact unsigned disparity rejects INT64_MAX - INT64_MIN even when bound == Duration::max() */
    sync.reset();
    sync.setBound(Duration::max());
    EXPECT_EQ(sync.size<0>(), 0U);
    EXPECT_EQ(sync.syncedCount(), 0U);
    ASSERT_TRUE(sync.push<0>(BareMsg { 1 }, std::numeric_limits<std::int64_t>::min()));
    ASSERT_TRUE(sync.push<1>(BareMsg { 2 }, std::numeric_limits<std::int64_t>::max()));
    EXPECT_FALSE(sync.trySync().has_value());
    EXPECT_EQ(sync.discardedCount<0>(), 1U);
}

TEST(SeamSynchronizerTest, MoveOnlyHandlesAndCapacityOne)
{
    SeamSynchronizer<1, MoveOnlyMsg, WallMsg> sync(Duration::fromMilliseconds(2));

    ASSERT_TRUE(sync.push<0>(MoveOnlyMsg { std::make_unique<int>(10) }, 1'000'000));
    ASSERT_TRUE(sync.push<0>(MoveOnlyMsg { std::make_unique<int>(20) }, 10'000'000));
    EXPECT_EQ(sync.droppedCount<0>(), 1U);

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

TEST(SeamSynchronizerTest, PollIntegrationWithIpcPubSub)
{
    const std::string t_imu = uniqueSyncTopic("imu");
    const std::string t_cam = uniqueSyncTopic("cam");

    Publisher<ImuMsg> pub_imu(t_imu);
    Publisher<CamMsg> pub_cam(t_cam);
    Subscriber<ImuMsg> sub_imu(t_imu);
    Subscriber<CamMsg> sub_cam(t_cam);

    SeamSynchronizer<8, ImuMsg, CamMsg> sync(Duration::fromMilliseconds(5));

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

TEST(SeamSynchronizerTest, NarrowCustomTraitsMoveAndExceptionSafety)
{
    SeamSynchronizer<4, NarrowSignedMsg, CustomStampMsg> sync(Duration::fromNanoseconds(100));
    ASSERT_TRUE(sync.push<0>(NarrowSignedMsg { -500, 1 }));
    ASSERT_TRUE(sync.push<1>(CustomStampMsg { -450, 2 }));

    auto moved = std::move(sync);
    SeamSynchronizer<4, NarrowSignedMsg, CustomStampMsg> assigned(Duration::zero());
    assigned = std::move(moved);
    EXPECT_EQ(assigned.bound(), Duration::fromNanoseconds(100));

    auto matched = assigned.trySync();
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(std::get<0>(*matched).id, 1U);
    EXPECT_EQ(std::get<1>(*matched).id, 2U);

    /* throwing copy on a full queue leaves prior entry and monotonicity intact */
    SeamSynchronizer<1, ThrowOnCopyMsg, BareMsg> safe_sync(Duration::fromMilliseconds(5));
    ASSERT_TRUE(safe_sync.push<0>(ThrowOnCopyMsg { 11, false }, 1'000'000));
    const ThrowOnCopyMsg poison { 99, true };
    EXPECT_THROW((void)safe_sync.push<0>(poison, 2'000'000), std::runtime_error);
    EXPECT_EQ(safe_sync.size<0>(), 1U);
    EXPECT_EQ(safe_sync.droppedCount<0>(), 0U);

    ASSERT_TRUE(safe_sync.push<1>(BareMsg { 7 }, 1'000'000));
    auto res = safe_sync.trySync();
    ASSERT_TRUE(res.has_value());
    EXPECT_EQ(std::get<0>(*res).value, 11);
    EXPECT_EQ(std::get<1>(*res).seq, 7U);
}

} // namespace
