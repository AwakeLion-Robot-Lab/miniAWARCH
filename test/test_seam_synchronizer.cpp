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
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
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

using miniawarch::comm::ipc::HasTimestampTraits;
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

static_assert(HasTimestampTraits<ImuMsg>);
static_assert(HasTimestampTraits<CamMsg>);
static_assert(HasTimestampTraits<LidarMsg>);
static_assert(HasTimestampTraits<WallMsg>);
static_assert(!HasTimestampTraits<BareMsg>);
static_assert(!HasTimestampTraits<BoolStampMsg>);
static_assert(!HasTimestampTraits<CharStampMsg>);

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

} // namespace
