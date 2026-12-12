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
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>
#include <vector>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/osal/time.hpp"
#include "utils.hpp"

namespace {

using miniawarch::comm::BaseSynchronizer;
using miniawarch::comm::SynchronizerLike;
using miniawarch::comm::TrySyncSynchronizerLike;
using miniawarch::comm::ipc::LatestTimeSynchronizer;
using miniawarch::comm::ipc::Publisher;
using miniawarch::comm::ipc::Subscriber;
using miniawarch::osal::Duration;
using miniawarch::osal::sleepFor;
using miniawarch::test::uniqueTestName;

struct SeqMsg {
    std::size_t data { 0 };
};

struct ImuMsg {
    std::uint64_t timestamp_us { 0 };
    std::uint32_t seq { 0 };
};

struct CamMsg {
    std::int64_t timestamp_ns { 0 };
    std::uint32_t frame { 0 };
};

struct MoveOnlyMsg {
    std::unique_ptr<int> payload {};
};

struct NarrowSignedMsg {
    std::int32_t timestamp_ns { 0 };
    std::uint32_t seq { 0 };
};

struct CustomStampMsg {
    std::int64_t stamp_ns { 0 };
    std::uint32_t seq { 0 };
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
        return msg.stamp_ns;
    }
};
} // namespace miniawarch::comm

namespace {

using Latest3 = LatestTimeSynchronizer<SeqMsg, SeqMsg, SeqMsg>;
using LatestMoveOnly = LatestTimeSynchronizer<MoveOnlyMsg, SeqMsg>;

template<typename SyncT, typename CbT>
concept CanSyncAllWith = requires(SyncT& s, CbT&& cb) { s.syncAll(std::forward<CbT>(cb)); };

static_assert(std::is_final_v<Latest3>);
static_assert(!std::is_polymorphic_v<Latest3>);
static_assert(SynchronizerLike<Latest3, SeqMsg, SeqMsg, SeqMsg>);
static_assert(TrySyncSynchronizerLike<Latest3, SeqMsg, SeqMsg, SeqMsg>);
static_assert(SynchronizerLike<LatestMoveOnly, MoveOnlyMsg, SeqMsg>);
static_assert(!TrySyncSynchronizerLike<LatestMoveOnly, MoveOnlyMsg, SeqMsg>);
static_assert(CanSyncAllWith<LatestMoveOnly, void (*)(const MoveOnlyMsg&, const SeqMsg&)>);
static_assert(!CanSyncAllWith<LatestMoveOnly, void (*)(std::tuple<MoveOnlyMsg, SeqMsg>&&)>);
static_assert(!SynchronizerLike<int, SeqMsg, SeqMsg>);
static_assert(!std::is_constructible_v<BaseSynchronizer<Latest3, SeqMsg, SeqMsg, SeqMsg>>);
static_assert(!std::is_destructible_v<BaseSynchronizer<Latest3, SeqMsg, SeqMsg, SeqMsg>>);
static_assert(!std::is_copy_constructible_v<Latest3>);
static_assert(!std::is_copy_assignable_v<Latest3>);
static_assert(std::is_nothrow_move_constructible_v<Latest3>);
static_assert(std::is_nothrow_move_assignable_v<Latest3>);
static_assert(noexcept(std::declval<Latest3&>().push<0>(std::declval<SeqMsg>(), std::int64_t {})));
static_assert(noexcept(std::declval<Latest3&>().push<0>(std::declval<SeqMsg>())));
static_assert(noexcept(std::declval<Latest3&>().trySync()));
static_assert(noexcept(std::declval<Latest3&>().reset()));
static_assert(
    noexcept(std::declval<Latest3&>().syncAll(
        std::declval<void (*)(const SeqMsg&, const SeqMsg&, const SeqMsg&) noexcept>()
    ))
);
static_assert(
    noexcept(std::declval<Latest3&>().syncAll(std::declval<void (*)(Latest3::Tuple&&) noexcept>()))
);

struct Latest3Harness {
    Latest3 sync {};
    std::optional<Latest3::Tuple> last {};
    std::size_t count { 0 };

    template<std::size_t I>
    bool pushAndEmit(std::size_t value, std::int64_t ts)
    {
        if (!sync.push<I>(SeqMsg { value }, ts))
        {
            return false;
        }
        (void)sync.syncAll([this](const SeqMsg& p, const SeqMsg& q, const SeqMsg& r) noexcept {
            last.emplace(p, q, r);
            ++count;
        });
        return true;
    }
};

std::string uniqueLatestTopic(const char* name)
{
    return "test_latest/" + uniqueTestName("lt") + "/" + name;
}

TEST(LatestTimeSynchronizerTest, LeadingUpsamplesSlowerChannelsAtPivotRate)
{
    Latest3Harness h;

    for (std::size_t idx = 0; idx < 8U; ++idx)
    {
        const std::int64_t ts = static_cast<std::int64_t>(idx) * 20'000'000LL;
        if (idx % 2U == 0U)
        {
            ASSERT_TRUE(h.pushAndEmit<1>(idx, ts));
        }
        if (idx % 4U == 0U)
        {
            ASSERT_TRUE(h.pushAndEmit<2>(idx, ts));
        }
        ASSERT_TRUE(h.pushAndEmit<0>(idx, ts));

        EXPECT_EQ(h.count, idx);
        if (idx > 0U)
        {
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, idx);
            EXPECT_EQ(std::get<1>(*h.last).data, (idx / 2U) * 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, (idx / 4U) * 4U);
        }
        else
        {
            EXPECT_FALSE(h.last.has_value());
        }
    }

    EXPECT_EQ(h.sync.syncedCount(), 7U);
    EXPECT_EQ(h.sync.pivotChannel(), std::optional<std::size_t>(0U));
    EXPECT_NEAR(h.sync.estimatedRateHz<0>(), 50.0, 1e-6);
    EXPECT_NEAR(h.sync.estimatedRateHz<1>(), 25.0, 1e-6);
    EXPECT_NEAR(h.sync.estimatedRateHz<2>(), 12.5, 1e-6);
}

TEST(LatestTimeSynchronizerTest, TrailingWaitsUntilAllChannelsPresent)
{
    Latest3Harness h;

    for (std::size_t idx = 0; idx < 8U; ++idx)
    {
        const std::int64_t ts = static_cast<std::int64_t>(idx) * 20'000'000LL;
        if (idx % 2U == 1U)
        {
            ASSERT_TRUE(h.pushAndEmit<1>(idx - 1U, ts));
        }
        if (idx % 4U == 3U)
        {
            ASSERT_TRUE(h.pushAndEmit<2>(idx - 3U, ts));
        }
        ASSERT_TRUE(h.pushAndEmit<0>(idx, ts));

        if (idx > 2U)
        {
            EXPECT_EQ(h.count, idx - 2U);
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, idx);
            EXPECT_EQ(std::get<1>(*h.last).data, ((idx - 1U) / 2U) * 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, ((idx - 3U) / 4U) * 4U);
        }
        else
        {
            EXPECT_FALSE(h.last.has_value());
            EXPECT_FALSE(h.sync.pivotChannel().has_value());
        }
    }

    EXPECT_EQ(h.sync.droppedCount<0>(), 3U);
    EXPECT_EQ(h.sync.droppedCount<1>(), 1U);
    EXPECT_EQ(h.sync.droppedCount<2>(), 0U);
}

TEST(LatestTimeSynchronizerTest, ChangeRateLeadingSwitchesPivotAutomatically)
{
    Latest3Harness h;
    std::size_t p_idx = 3U;

    for (std::size_t idx = 0; idx < 12U; ++idx)
    {
        const std::int64_t ts = static_cast<std::int64_t>(idx) * 20'000'000LL;
        if (idx % 2U == 0U)
        {
            ASSERT_TRUE(h.pushAndEmit<1>(idx, ts));
        }
        if (idx % 4U == 0U)
        {
            ASSERT_TRUE(h.pushAndEmit<2>(idx, ts));
        }
        if (idx < 4U)
        {
            ASSERT_TRUE(h.pushAndEmit<0>(idx, ts));
        }
        else if (idx % 3U == 0U)
        {
            ASSERT_TRUE(h.pushAndEmit<0>(++p_idx, ts));
        }

        if (idx >= 1U && idx < 4U)
        {
            EXPECT_EQ(h.count, idx);
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, idx);
            EXPECT_EQ(std::get<1>(*h.last).data, (idx / 2U) * 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, (idx / 4U) * 4U);
        }
        else if (idx >= 4U && idx < 6U)
        {
            EXPECT_EQ(h.count, 3U);
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, 3U);
            EXPECT_EQ(std::get<1>(*h.last).data, 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, 0U);
        }
        else if (idx >= 6U)
        {
            EXPECT_EQ(h.count, (idx + 2U) / 2U);
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, idx / 2U);
            EXPECT_EQ(std::get<1>(*h.last).data, (idx / 2U) * 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, ((idx - 2U) / 4U) * 4U);
        }
        else
        {
            EXPECT_FALSE(h.last.has_value());
        }
    }

    EXPECT_EQ(h.sync.pivotChannel(), std::optional<std::size_t>(1U));
}

TEST(LatestTimeSynchronizerTest, ChangeRateTrailingSwitchesPivotAutomatically)
{
    Latest3Harness h;
    std::size_t p_idx = 3U;

    for (std::size_t idx = 0; idx < 12U; ++idx)
    {
        const std::int64_t ts = static_cast<std::int64_t>(idx) * 20'000'000LL;
        if (idx % 2U == 1U)
        {
            ASSERT_TRUE(h.pushAndEmit<1>(idx - 1U, ts));
        }
        if (idx % 4U == 3U)
        {
            ASSERT_TRUE(h.pushAndEmit<2>(idx - 3U, ts));
        }
        if (idx < 4U)
        {
            ASSERT_TRUE(h.pushAndEmit<0>(idx, ts));
        }
        else if (idx % 3U == 1U)
        {
            ASSERT_TRUE(h.pushAndEmit<0>(++p_idx, ts));
        }

        if (idx > 2U && idx <= 4U)
        {
            EXPECT_EQ(h.count, idx - 2U);
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, idx);
            EXPECT_EQ(std::get<1>(*h.last).data, ((idx - 1U) / 2U) * 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, ((idx - 3U) / 4U) * 4U);
        }
        else if (idx > 4U && idx < 7U)
        {
            EXPECT_EQ(h.count, 2U);
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, 4U);
            EXPECT_EQ(std::get<1>(*h.last).data, 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, 0U);
        }
        else if (idx >= 7U)
        {
            EXPECT_EQ(h.count, (idx - 1U) / 2U);
            ASSERT_TRUE(h.last.has_value());
            EXPECT_EQ(std::get<0>(*h.last).data, (idx + 1U) / 2U);
            EXPECT_EQ(std::get<1>(*h.last).data, ((idx - 1U) / 2U) * 2U);
            EXPECT_EQ(std::get<2>(*h.last).data, ((idx - 5U) / 4U) * 4U);
        }
        else
        {
            EXPECT_FALSE(h.last.has_value());
        }
    }

    EXPECT_EQ(h.sync.pivotChannel(), std::optional<std::size_t>(1U));
}

TEST(LatestTimeSynchronizerTest, RateConfigValidationEdgeCasesAndReset)
{
    using Config = Latest3::RateConfig;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_THROW((Latest3(Config { 0.0, 0.3, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Config { 1.1, 0.3, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Config { nan, 0.3, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Config { 0.9, 0.0, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Config { 0.9, 1.5, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Config { 0.9, 0.3, 0.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Config { 0.9, 0.3, inf })), std::invalid_argument);

    LatestTimeSynchronizer<SeqMsg, SeqMsg> sync(LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateConfig {
        0.8,
        0.25,
        5.0,
    });
    EXPECT_DOUBLE_EQ(sync.rateConfig<0>().rate_ema_alpha, 0.8);
    EXPECT_DOUBLE_EQ(sync.rateConfig<1>().rate_step_change_margin_factor, 5.0);

    /* strong exception safety: invalid entry in array leaves prior configs untouched */
    const std::array<LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateConfig, 2> bad_arr {
        LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateConfig { 0.5, 0.5, 4.0 },
        LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateConfig { 0.5, 0.5, -1.0 },
    };
    EXPECT_THROW(sync.setRateConfigs(bad_arr), std::invalid_argument);
    EXPECT_DOUBLE_EQ(sync.rateConfig<0>().rate_ema_alpha, 0.8);

    /* out-of-index first arrival (channel 1 before channel 0) and extreme negative timestamps */
    const std::int64_t t0 = std::numeric_limits<std::int64_t>::min();
    const std::int64_t t1 = t0 + 10'000'000LL;
    const std::int64_t t2 = t0 + 20'000'000LL;

    ASSERT_TRUE(sync.push<1>(SeqMsg { 10 }, t0));
    ASSERT_TRUE(sync.push<0>(SeqMsg { 1 }, t0));
    EXPECT_FALSE(sync.hasPendingSync());

    /* equal-timestamp update refreshes latest slot without div-by-zero or false trigger */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 2 }, t0));
    EXPECT_FALSE(sync.hasPendingSync());
    EXPECT_EQ(sync.droppedCount<0>(), 1U);

    /* timestamp regression rejected without overwriting cached message */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 3 }, t1));
    EXPECT_FALSE(sync.push<0>(SeqMsg { 99 }, t0));
    EXPECT_EQ(sync.outOfOrderCount<0>(), 1U);

    auto snap1 = sync.trySync();
    ASSERT_TRUE(snap1.has_value());
    EXPECT_EQ(std::get<0>(*snap1).data, 3U);
    EXPECT_EQ(std::get<1>(*snap1).data, 10U);
    EXPECT_FALSE(sync.trySync().has_value());

    /* equal-rate tie-break keeps lower channel index 0 as pivot */
    ASSERT_TRUE(sync.push<1>(SeqMsg { 11 }, t1));
    EXPECT_FALSE(sync.hasPendingSync());
    EXPECT_NEAR(sync.estimatedRateHz<0>(), 100.0, 1e-6);
    EXPECT_NEAR(sync.estimatedRateHz<1>(), 100.0, 1e-6);
    ASSERT_TRUE(sync.push<0>(SeqMsg { 4 }, t2));
    auto snap2 = sync.trySync();
    ASSERT_TRUE(snap2.has_value());
    EXPECT_EQ(std::get<0>(*snap2).data, 4U);
    EXPECT_EQ(std::get<1>(*snap2).data, 11U);
    EXPECT_EQ(sync.pivotChannel(), std::optional<std::size_t>(0U));

    /* reset clears state and slots while keeping configured EMA coefficients */
    sync.reset();
    EXPECT_FALSE(sync.isFull());
    EXPECT_FALSE(sync.hasPendingSync());
    EXPECT_EQ(sync.size<0>(), 0U);
    EXPECT_EQ(sync.size<1>(), 0U);
    EXPECT_EQ(sync.syncedCount(), 0U);
    EXPECT_EQ(sync.droppedCount<0>(), 0U);
    EXPECT_EQ(sync.outOfOrderCount<0>(), 0U);
    EXPECT_FALSE(sync.pivotChannel().has_value());
    EXPECT_DOUBLE_EQ(sync.rateConfig<0>().rate_ema_alpha, 0.8);
}

TEST(LatestTimeSynchronizerTest, MoveOnlyHandlesZeroCopyDispatchAndHeaderlessArrival)
{
    LatestMoveOnly sync;
    ASSERT_TRUE(sync.push<0>(MoveOnlyMsg { std::make_unique<int>(100) }, 10'000'000LL));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 1 }, 10'000'000LL));
    EXPECT_EQ(sync.syncAll([](const MoveOnlyMsg&, const SeqMsg&) {}), 0U);

    ASSERT_TRUE(sync.push<0>(MoveOnlyMsg { std::make_unique<int>(200) }, 20'000'000LL));
    std::vector<std::pair<int, std::size_t>> observed;
    const std::size_t n1 = sync.syncAll([&](const MoveOnlyMsg& m, const SeqMsg& s) {
        ASSERT_NE(m.payload, nullptr);
        observed.emplace_back(*m.payload, s.data);
    });
    EXPECT_EQ(n1, 1U);

    /* second pivot tick repeats held SeqMsg without moving out of MoveOnlyMsg slot */
    ASSERT_TRUE(sync.push<0>(MoveOnlyMsg { std::make_unique<int>(300) }, 30'000'000LL));
    const std::size_t n2 = sync.syncAll([&](const MoveOnlyMsg& m, const SeqMsg& s) {
        ASSERT_NE(m.payload, nullptr);
        observed.emplace_back(*m.payload, s.data);
    });
    EXPECT_EQ(n2, 1U);
    ASSERT_EQ(observed.size(), 2U);
    EXPECT_EQ(observed[0], std::make_pair(200, std::size_t { 1 }));
    EXPECT_EQ(observed[1], std::make_pair(300, std::size_t { 1 }));

    /* headerless 1-arg push stamps with MonotonicTimePoint::now() */
    LatestTimeSynchronizer<SeqMsg, SeqMsg> arrival_sync;
    ASSERT_TRUE(arrival_sync.push<0>(SeqMsg { 1 }));
    ASSERT_TRUE(arrival_sync.push<1>(SeqMsg { 10 }));
    sleepFor(Duration::fromMilliseconds(2));
    ASSERT_TRUE(arrival_sync.push<0>(SeqMsg { 2 }));
    auto res = arrival_sync.trySync();
    ASSERT_TRUE(res.has_value());
    EXPECT_EQ(std::get<0>(*res).data, 2U);
    EXPECT_EQ(std::get<1>(*res).data, 10U);
}

TEST(LatestTimeSynchronizerTest, PollAndSyncWithIpcPubSub)
{
    const std::string imu_topic = uniqueLatestTopic("imu");
    const std::string cam_topic = uniqueLatestTopic("cam");

    Publisher<ImuMsg> imu_pub(imu_topic);
    Publisher<CamMsg> cam_pub(cam_topic);
    Subscriber<ImuMsg> imu_sub(imu_topic);
    Subscriber<CamMsg> cam_sub(cam_topic);

    LatestTimeSynchronizer<ImuMsg, CamMsg> sync;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;

    for (std::uint32_t i = 0; i < 6U; ++i)
    {
        const std::uint64_t ts_us = static_cast<std::uint64_t>(i) * 10'000ULL;
        ASSERT_TRUE(imu_pub.publish(ImuMsg { ts_us, i }));
        if (i % 2U == 0U)
        {
            ASSERT_TRUE(cam_pub.publish(CamMsg { static_cast<std::int64_t>(ts_us) * 1000LL, i }));
        }
        (void)sync.pollAndSync(
            [&](const ImuMsg& imu, const CamMsg& cam) { pairs.emplace_back(imu.seq, cam.frame); },
            imu_sub,
            cam_sub
        );
    }

    ASSERT_EQ(pairs.size(), 5U);
    EXPECT_EQ(pairs[0], std::make_pair(1U, 0U));
    EXPECT_EQ(pairs[1], std::make_pair(2U, 2U));
    EXPECT_EQ(pairs[2], std::make_pair(3U, 2U));
    EXPECT_EQ(pairs[3], std::make_pair(4U, 4U));
    EXPECT_EQ(pairs[4], std::make_pair(5U, 4U));

    /* headerless IPC messages use monotonic arrival timestamps via pollAndSync */
    const std::string h0_topic = uniqueLatestTopic("raw0");
    const std::string h1_topic = uniqueLatestTopic("raw1");
    Publisher<SeqMsg> h0_pub(h0_topic);
    Publisher<SeqMsg> h1_pub(h1_topic);
    Subscriber<SeqMsg> h0_sub(h0_topic);
    Subscriber<SeqMsg> h1_sub(h1_topic);

    LatestTimeSynchronizer<SeqMsg, SeqMsg> raw_sync;
    ASSERT_TRUE(h0_pub.publish(SeqMsg { 10 }));
    ASSERT_TRUE(h1_pub.publish(SeqMsg { 20 }));
    EXPECT_EQ(raw_sync.pollAndSync([](const SeqMsg&, const SeqMsg&) {}, h0_sub, h1_sub), 0U);

    sleepFor(Duration::fromMilliseconds(2));
    ASSERT_TRUE(h0_pub.publish(SeqMsg { 11 }));
    std::pair<std::size_t, std::size_t> got_raw { 0U, 0U };
    const std::size_t raw_n = raw_sync.pollAndSync(
        [&](const SeqMsg& a, const SeqMsg& b) { got_raw = { a.data, b.data }; },
        h0_sub,
        h1_sub
    );
    EXPECT_EQ(raw_n, 1U);
    EXPECT_EQ(got_raw, std::make_pair(std::size_t { 11 }, std::size_t { 20 }));
}

TEST(LatestTimeSynchronizerTest, ConfigApisRateSpeedupStallRecoveryMoveAndExceptionSafety)
{
    using Latest2 = LatestTimeSynchronizer<SeqMsg, SeqMsg>;
    using Config = Latest2::RateConfig;

    /* per-channel array constructor, setRateConfig<I>(), valid setRateConfigs(), Tuple&& syncAll */
    const std::array<Config, 2> init_cfgs {
        Config { 0.8, 0.2, 6.0 },
        Config { 0.7, 0.4, 8.0 },
    };
    Latest2 sync(init_cfgs);
    EXPECT_DOUBLE_EQ(sync.rateConfig<0>().rate_ema_alpha, 0.8);
    EXPECT_DOUBLE_EQ(sync.rateConfig<1>().error_ema_alpha, 0.4);

    sync.setRateConfig<1>(Config { 0.85, 0.25, 7.0 });
    EXPECT_DOUBLE_EQ(sync.rateConfig<1>().rate_ema_alpha, 0.85);
    sync.setRateConfigs(std::array<Config, 2> {
        Config { 0.9, 0.3, 10.0 },
        Config { 0.9, 0.3, 10.0 },
    });

    /* channel 0 starts at 50 Hz (20 ms), channel 1 starts at 25 Hz (40 ms) */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 0 }, 0));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 0 }, 0));
    ASSERT_TRUE(sync.push<0>(SeqMsg { 1 }, 20'000'000));
    std::size_t tup_count = 0;
    Latest2::Tuple last_tup {};
    EXPECT_EQ(
        sync.syncAll([&](Latest2::Tuple&& t) noexcept {
            last_tup = std::move(t);
            ++tup_count;
        }),
        1U
    );
    EXPECT_EQ(tup_count, 1U);
    EXPECT_EQ(std::get<0>(last_tup).data, 1U);
    EXPECT_EQ(std::get<1>(last_tup).data, 0U);

    /* introduce jitter on channel 0 so rateErrorHz<0>() becomes positive */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 2 }, 41'000'000));
    (void)sync.trySync();
    ASSERT_TRUE(sync.push<0>(SeqMsg { 3 }, 60'000'000));
    (void)sync.trySync();
    EXPECT_GT(sync.rateErrorHz<0>(), 0.0);

    /* channel 0 stalls -> channel 1 (25 Hz) takes over pivot, then channel 0 resumes at 100 Hz */
    ASSERT_TRUE(sync.push<1>(SeqMsg { 1 }, 40'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 2 }, 80'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 3 }, 120'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 4 }, 200'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 5 }, 240'000'000));
    auto failover = sync.trySync();
    ASSERT_TRUE(failover.has_value());
    EXPECT_EQ(sync.pivotChannel(), std::optional<std::size_t>(1U));

    /* stall arrival triggers step-change reset (clearing stale error to 0.0) */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 4 }, 250'000'000));
    EXPECT_DOUBLE_EQ(sync.rateErrorHz<0>(), 0.0);

    /* resumed 100 Hz arrival raises estimated rate above channel 1 and reclaims pivot */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 5 }, 260'000'000));
    EXPECT_GT(sync.estimatedRateHz<0>(), 80.0);
    auto reclaimed = sync.trySync();
    ASSERT_TRUE(reclaimed.has_value());
    EXPECT_EQ(sync.pivotChannel(), std::optional<std::size_t>(0U));

    /* runtime move construction and assignment preserve buffered state and config */
    Latest2 moved_sync(std::move(sync));
    Latest2 assigned_sync;
    assigned_sync = std::move(moved_sync);
    EXPECT_TRUE(assigned_sync.isFull());
    EXPECT_EQ(assigned_sync.pivotChannel(), std::optional<std::size_t>(0U));

    /* narrow signed and custom TimestampTraits work cleanly with negative values */
    LatestTimeSynchronizer<NarrowSignedMsg, CustomStampMsg> traits_sync;
    ASSERT_TRUE(traits_sync.push<0>(NarrowSignedMsg { -20'000'000, 1 }));
    ASSERT_TRUE(traits_sync.push<1>(CustomStampMsg { -20'000'000, 10 }));
    ASSERT_TRUE(traits_sync.push<0>(NarrowSignedMsg { -10'000'000, 2 }));
    auto traits_res = traits_sync.trySync();
    ASSERT_TRUE(traits_res.has_value());
    EXPECT_EQ(std::get<0>(*traits_res).seq, 2U);
    EXPECT_EQ(std::get<1>(*traits_res).seq, 10U);

    /* strong exception safety on throwing copy in push() and trySync()/syncAll(Tuple&&) */
    LatestTimeSynchronizer<ThrowOnCopyMsg, SeqMsg> safe_sync;
    ASSERT_TRUE(safe_sync.push<0>(ThrowOnCopyMsg { 1, false }, 10'000'000));
    ASSERT_TRUE(safe_sync.push<1>(SeqMsg { 1 }, 10'000'000));
    const ThrowOnCopyMsg bad_push { 99, true };
    EXPECT_THROW((void)safe_sync.push<0>(bad_push, 20'000'000), std::runtime_error);
    EXPECT_EQ(safe_sync.droppedCount<0>(), 0U);
    EXPECT_FALSE(safe_sync.hasPendingSync());

    ASSERT_TRUE(safe_sync.push<0>(ThrowOnCopyMsg { 2, true }, 20'000'000));
    EXPECT_TRUE(safe_sync.hasPendingSync());
    EXPECT_THROW((void)safe_sync.trySync(), std::runtime_error);
    EXPECT_TRUE(safe_sync.hasPendingSync());
    EXPECT_EQ(safe_sync.syncedCount(), 0U);
    EXPECT_THROW(
        (void)safe_sync.syncAll([](std::tuple<ThrowOnCopyMsg, SeqMsg>&&) {}),
        std::runtime_error
    );
    EXPECT_TRUE(safe_sync.hasPendingSync());
    EXPECT_EQ(safe_sync.syncedCount(), 0U);

    /* zero-copy const-ref syncAll still succeeds without invoking throwing copy */
    int seen_val = 0;
    EXPECT_EQ(
        safe_sync.syncAll([&](const ThrowOnCopyMsg& m, const SeqMsg&) noexcept {
            seen_val = m.value;
        }),
        1U
    );
    EXPECT_EQ(seen_val, 2);
    EXPECT_FALSE(safe_sync.hasPendingSync());
    EXPECT_EQ(safe_sync.syncedCount(), 1U);
}

} // namespace
