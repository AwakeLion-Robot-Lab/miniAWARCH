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

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/osal/time.hpp"
#include "utils.hpp"

namespace {

using mar::comm::BaseSynchronizer;
using mar::comm::SynchronizerLikeCpt;
using mar::comm::TrySyncSynchronizerLikeCpt;
using mar::comm::ipc::LatestTimeSynchronizer;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::Subscriber;
using mar::osal::Duration;
using mar::osal::sleepFor;
using mar::test::uniqueTestName;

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

struct LargeLatestFrame {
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

namespace mar::comm {
template<>
struct TimestampTraits<CustomStampMsg> {
    static constexpr std::int64_t nanoseconds(const CustomStampMsg& msg) noexcept
    {
        return msg.stamp_ns;
    }
};
} // namespace mar::comm

namespace {

using Latest3 = LatestTimeSynchronizer<SeqMsg, SeqMsg, SeqMsg>;
using LatestMoveOnly = LatestTimeSynchronizer<MoveOnlyMsg, SeqMsg>;

template<typename SyncT, typename CbT>
concept CanSyncAllWithCpt = requires(SyncT& s, CbT&& cb) { s.syncAll(std::forward<CbT>(cb)); };

static_assert(std::is_final_v<Latest3>);
static_assert(!std::is_polymorphic_v<Latest3>);
static_assert(SynchronizerLikeCpt<Latest3, SeqMsg, SeqMsg, SeqMsg>);
static_assert(TrySyncSynchronizerLikeCpt<Latest3, SeqMsg, SeqMsg, SeqMsg>);
static_assert(SynchronizerLikeCpt<LatestMoveOnly, MoveOnlyMsg, SeqMsg>);
static_assert(!TrySyncSynchronizerLikeCpt<LatestMoveOnly, MoveOnlyMsg, SeqMsg>);
static_assert(CanSyncAllWithCpt<LatestMoveOnly, void (*)(const MoveOnlyMsg&, const SeqMsg&)>);
static_assert(!CanSyncAllWithCpt<LatestMoveOnly, void (*)(std::tuple<MoveOnlyMsg, SeqMsg>&&)>);
static_assert(!SynchronizerLikeCpt<int, SeqMsg, SeqMsg>);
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
static_assert(noexcept(std::declval<Latest3&>().syncAll(
    std::declval<void (*)(const SeqMsg&, const SeqMsg&, const SeqMsg&) noexcept>()
)));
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

    EXPECT_EQ(h.sync.getSyncedCount(), 7U);
    EXPECT_EQ(h.sync.getPivotChannel(), std::optional<std::size_t>(0U));
    EXPECT_NEAR(h.sync.getEstimatedRateHz<0>(), 50.0, 1e-6);
    EXPECT_NEAR(h.sync.getEstimatedRateHz<1>(), 25.0, 1e-6);
    EXPECT_NEAR(h.sync.getEstimatedRateHz<2>(), 12.5, 1e-6);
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
            EXPECT_FALSE(h.sync.getPivotChannel().has_value());
        }
    }

    EXPECT_EQ(h.sync.getDroppedCount<0>(), 3U);
    EXPECT_EQ(h.sync.getDroppedCount<1>(), 1U);
    EXPECT_EQ(h.sync.getDroppedCount<2>(), 0U);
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

    EXPECT_EQ(h.sync.getPivotChannel(), std::optional<std::size_t>(1U));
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

    EXPECT_EQ(h.sync.getPivotChannel(), std::optional<std::size_t>(1U));
}

TEST(LatestTimeSynchronizerTest, RateOptionValidationEdgeCasesAndReset)
{
    using Option = Latest3::RateOption;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    EXPECT_THROW((Latest3(Option { 0.0, 0.3, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Option { 1.1, 0.3, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Option { nan, 0.3, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Option { 0.9, 0.0, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Option { 0.9, 1.5, 10.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Option { 0.9, 0.3, 0.0 })), std::invalid_argument);
    EXPECT_THROW((Latest3(Option { 0.9, 0.3, inf })), std::invalid_argument);

    LatestTimeSynchronizer<SeqMsg, SeqMsg> sync(
        LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateOption {
            0.8,
            0.25,
            5.0,
        }
    );
    EXPECT_DOUBLE_EQ(sync.getRateOption<0>().rate_ema_alpha, 0.8);
    EXPECT_DOUBLE_EQ(sync.getRateOption<1>().rate_step_change_margin_factor, 5.0);

    /* strong exception safety: invalid entry in array leaves prior options untouched */
    const std::array<LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateOption, 2> bad_arr {
        LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateOption { 0.5, 0.5, 4.0 },
        LatestTimeSynchronizer<SeqMsg, SeqMsg>::RateOption { 0.5, 0.5, -1.0 },
    };
    EXPECT_THROW(sync.setRateOptions(bad_arr), std::invalid_argument);
    EXPECT_DOUBLE_EQ(sync.getRateOption<0>().rate_ema_alpha, 0.8);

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
    EXPECT_EQ(sync.getDroppedCount<0>(), 1U);

    /* timestamp regression rejected without overwriting cached message */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 3 }, t1));
    EXPECT_FALSE(sync.push<0>(SeqMsg { 99 }, t0));
    EXPECT_EQ(sync.getOutOfOrderCount<0>(), 1U);

    auto snap1 = sync.trySync();
    ASSERT_TRUE(snap1.has_value());
    EXPECT_EQ(std::get<0>(*snap1).data, 3U);
    EXPECT_EQ(std::get<1>(*snap1).data, 10U);
    EXPECT_FALSE(sync.trySync().has_value());

    /* equal-rate tie-break keeps lower channel index 0 as pivot */
    ASSERT_TRUE(sync.push<1>(SeqMsg { 11 }, t1));
    EXPECT_FALSE(sync.hasPendingSync());
    EXPECT_NEAR(sync.getEstimatedRateHz<0>(), 100.0, 1e-6);
    EXPECT_NEAR(sync.getEstimatedRateHz<1>(), 100.0, 1e-6);
    ASSERT_TRUE(sync.push<0>(SeqMsg { 4 }, t2));
    auto snap2 = sync.trySync();
    ASSERT_TRUE(snap2.has_value());
    EXPECT_EQ(std::get<0>(*snap2).data, 4U);
    EXPECT_EQ(std::get<1>(*snap2).data, 11U);
    EXPECT_EQ(sync.getPivotChannel(), std::optional<std::size_t>(0U));

    /* reset clears state and slots while keeping configured EMA coefficients */
    sync.reset();
    EXPECT_FALSE(sync.isAllReady());
    EXPECT_FALSE(sync.hasPendingSync());
    EXPECT_EQ(sync.getSize<0>(), 0U);
    EXPECT_EQ(sync.getSize<1>(), 0U);
    EXPECT_EQ(sync.getSyncedCount(), 0U);
    EXPECT_EQ(sync.getDroppedCount<0>(), 0U);
    EXPECT_EQ(sync.getOutOfOrderCount<0>(), 0U);
    EXPECT_FALSE(sync.getPivotChannel().has_value());
    EXPECT_DOUBLE_EQ(sync.getRateOption<0>().rate_ema_alpha, 0.8);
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

TEST(LatestTimeSynchronizerTest, OptionApisRateSpeedupStallRecoveryMoveAndExceptionSafety)
{
    using Latest2 = LatestTimeSynchronizer<SeqMsg, SeqMsg>;
    using Option = Latest2::RateOption;

    /* per-channel array constructor, setRateOption<I>(), valid setRateOptions(), Tuple&& syncAll */
    const std::array<Option, 2> init_opts {
        Option { 0.8, 0.2, 6.0 },
        Option { 0.7, 0.4, 8.0 },
    };
    Latest2 sync(init_opts);
    EXPECT_DOUBLE_EQ(sync.getRateOption<0>().rate_ema_alpha, 0.8);
    EXPECT_DOUBLE_EQ(sync.getRateOption<1>().error_ema_alpha, 0.4);

    sync.setRateOption<1>(Option { 0.85, 0.25, 7.0 });
    EXPECT_DOUBLE_EQ(sync.getRateOption<1>().rate_ema_alpha, 0.85);
    sync.setRateOptions(
        std::array<Option, 2> {
            Option { 0.9, 0.3, 10.0 },
            Option { 0.9, 0.3, 10.0 },
        }
    );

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

    /* introduce jitter on channel 0 so getRateErrorHz<0>() becomes positive */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 2 }, 41'000'000));
    (void)sync.trySync();
    ASSERT_TRUE(sync.push<0>(SeqMsg { 3 }, 60'000'000));
    (void)sync.trySync();
    EXPECT_GT(sync.getRateErrorHz<0>(), 0.0);

    /* channel 0 stalls -> channel 1 (25 Hz) takes over pivot, then channel 0 resumes at 100 Hz */
    ASSERT_TRUE(sync.push<1>(SeqMsg { 1 }, 40'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 2 }, 80'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 3 }, 120'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 4 }, 200'000'000));
    ASSERT_TRUE(sync.push<1>(SeqMsg { 5 }, 240'000'000));
    auto failover = sync.trySync();
    ASSERT_TRUE(failover.has_value());
    EXPECT_EQ(sync.getPivotChannel(), std::optional<std::size_t>(1U));

    /* stall arrival triggers step-change reset (clearing stale error to 0.0) */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 4 }, 250'000'000));
    EXPECT_DOUBLE_EQ(sync.getRateErrorHz<0>(), 0.0);

    /* resumed 100 Hz arrival raises estimated rate above channel 1 and reclaims pivot */
    ASSERT_TRUE(sync.push<0>(SeqMsg { 5 }, 260'000'000));
    EXPECT_GT(sync.getEstimatedRateHz<0>(), 80.0);
    auto reclaimed = sync.trySync();
    ASSERT_TRUE(reclaimed.has_value());
    EXPECT_EQ(sync.getPivotChannel(), std::optional<std::size_t>(0U));

    /* runtime move construction and assignment preserve buffered state and config */
    Latest2 moved_sync(std::move(sync));
    Latest2 assigned_sync;
    assigned_sync = std::move(moved_sync);
    EXPECT_TRUE(assigned_sync.isAllReady());
    EXPECT_EQ(assigned_sync.getPivotChannel(), std::optional<std::size_t>(0U));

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
    EXPECT_EQ(safe_sync.getDroppedCount<0>(), 0U);
    EXPECT_FALSE(safe_sync.hasPendingSync());

    ASSERT_TRUE(safe_sync.push<0>(ThrowOnCopyMsg { 2, true }, 20'000'000));
    EXPECT_TRUE(safe_sync.hasPendingSync());
    EXPECT_THROW((void)safe_sync.trySync(), std::runtime_error);
    EXPECT_TRUE(safe_sync.hasPendingSync());
    EXPECT_EQ(safe_sync.getSyncedCount(), 0U);
    EXPECT_THROW(
        (void)safe_sync.syncAll([](std::tuple<ThrowOnCopyMsg, SeqMsg>&&) {}),
        std::runtime_error
    );
    EXPECT_TRUE(safe_sync.hasPendingSync());
    EXPECT_EQ(safe_sync.getSyncedCount(), 0U);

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
    EXPECT_EQ(safe_sync.getSyncedCount(), 1U);
}

using Sync2 = LatestTimeSynchronizer<int, int>;

TEST(LatestTimeSynchronizerTest, PruneAdvancesTimeEvenWhenAllInputsStop)
{
    Sync2 sync;
    sync.setMaxAge<1>(Duration::fromNanoseconds(30));
    ASSERT_TRUE(sync.push<1>(1, 100));
    EXPECT_EQ(sync.pruneExpired(130), 0U);
    EXPECT_EQ(sync.pruneExpired(131), 1U);
    EXPECT_EQ(sync.pruneExpired(105), 0U);
    ASSERT_TRUE(sync.push<1>(2, 100));
    EXPECT_EQ(sync.getSize<1>(), 0U);
    EXPECT_EQ(sync.getExpiredCount<1>(), 2U);
    ASSERT_TRUE(sync.push<1>(3, 101));
    EXPECT_EQ(sync.getSize<1>(), 1U);
    sync.reset();
    ASSERT_TRUE(sync.push<1>(4, 0));
    EXPECT_EQ(sync.getSize<1>(), 1U);
}

TEST(LatestTimeSynchronizerTest, EqualRatesPreferLowerChannelIndex)
{
    Sync2 sync;
    ASSERT_TRUE(sync.push<0>(0, 0));
    ASSERT_TRUE(sync.push<1>(0, 0));
    ASSERT_TRUE(sync.push<0>(1, 100));
    ASSERT_TRUE(sync.trySync());
    ASSERT_TRUE(sync.push<1>(1, 100));
    EXPECT_FALSE(sync.trySync());
    EXPECT_EQ(sync.getPivotChannel(), 0U);
}

TEST(LatestTimeSynchronizerTest, RejectsInvalidTimeoutAndAgeLimits)
{
    using Option = Sync2::RateOption;

    EXPECT_THROW((Sync2(Option { 0.9, 0.3, 10.0, 1.0, 4.0, 0.01 })), std::invalid_argument);
    EXPECT_THROW((Sync2(Option { 0.9, 0.3, 10.0, 3.0, 2.0, 0.01 })), std::invalid_argument);
    EXPECT_THROW((Sync2(Option { 0.9, 0.3, 10.0, 2.0, 4.0, -0.1 })), std::invalid_argument);
    EXPECT_THROW(
        (Sync2(Option { 0.9, 0.3, 10.0, 2.0, 4.0, 0.01, Duration::zero(), Duration::max() })),
        std::invalid_argument
    );
    EXPECT_THROW(
        (Sync2(
            Option {
                0.9,
                0.3,
                10.0,
                2.0,
                4.0,
                0.01,
                Duration::max(),
                Duration::fromNanoseconds(-1),
            }
        )),
        std::invalid_argument
    );

    Sync2 cfg_sync;
    EXPECT_THROW(cfg_sync.setPivotTimeout(Duration::zero()), std::invalid_argument);
    EXPECT_THROW(cfg_sync.setPivotTimeout<0>(Duration::fromNanoseconds(-1)), std::invalid_argument);
    EXPECT_THROW(cfg_sync.setMaxAge(Duration::fromNanoseconds(-1)), std::invalid_argument);
    EXPECT_THROW(cfg_sync.setMaxAge<1>(Duration::fromNanoseconds(-1)), std::invalid_argument);
}

TEST(LatestTimeSynchronizerTest, SilentInputLosesTriggerDuringRateInitializationAndJitter)
{
    for (const int third_arrival_ns: { 0, 2000000, 2200000 })
    {
        SCOPED_TRACE(third_arrival_ns);
        Sync2 s;
        ASSERT_TRUE(s.push<1>(0, 0));
        ASSERT_TRUE(s.push<0>(0, 0));
        ASSERT_TRUE(s.push<0>(1, 1'000'000));
        ASSERT_TRUE(s.trySync().has_value());
        if (third_arrival_ns != 0)
        {
            ASSERT_TRUE(s.push<0>(2, third_arrival_ns));
            ASSERT_TRUE(s.trySync().has_value());
        }

        int outputs = 0;
        for (int i = 1; i <= 100; ++i)
        {
            ASSERT_TRUE(s.push<1>(i, static_cast<std::int64_t>(i) * 10'000'000LL));
            outputs += s.trySync().has_value() ? 1 : 0;
        }
        EXPECT_EQ(outputs, 100);
        EXPECT_EQ(s.getPivotChannel(), std::optional<std::size_t>(1U));
    }
}

TEST(LatestTimeSynchronizerTest, ExpiresStalledSamplesAndResumesWithFreshData)
{
    Sync2 aged;
    aged.setMaxAge(Duration::fromMilliseconds(50));
    EXPECT_EQ(aged.getMaxAge<0>(), Duration::fromMilliseconds(50));
    EXPECT_EQ(aged.getMaxAge<1>(), Duration::fromMilliseconds(50));

    ASSERT_TRUE(aged.push<1>(0, 0));
    int emitted = 0;
    for (int i = 0; i <= 1000; ++i)
    {
        ASSERT_TRUE(aged.push<0>(i, static_cast<std::int64_t>(i) * 1'000'000LL));
        auto res = aged.trySync();
        if (res)
        {
            EXPECT_LE(std::get<0>(*res) - std::get<1>(*res), 50);
            ++emitted;
        }
    }
    EXPECT_EQ(emitted, 50);
    EXPECT_EQ(aged.getExpiredCount<1>(), 1U);
    EXPECT_EQ(aged.getSize<1>(), 0U);
    EXPECT_FALSE(aged.isAllReady());

    ASSERT_TRUE(aged.push<1>(10, 100'000'000LL));
    EXPECT_EQ(aged.getSize<1>(), 0U);
    EXPECT_EQ(aged.getExpiredCount<1>(), 2U);

    ASSERT_TRUE(aged.push<1>(1000, 1'000'000'000LL));
    EXPECT_TRUE(aged.isAllReady());
    ASSERT_TRUE(aged.push<0>(1001, 1'001'000'000LL));
    auto recovered = aged.trySync();
    ASSERT_TRUE(recovered.has_value());
    EXPECT_EQ(std::get<0>(*recovered), 1001);
    EXPECT_EQ(std::get<1>(*recovered), 1000);
}

TEST(LatestTimeSynchronizerTest, ExplicitTimeoutCanPrecedeEstimatedDeadline)
{
    Sync2 timed;
    timed.setPivotTimeout<0>(Duration::fromMilliseconds(30));
    EXPECT_EQ(timed.getPivotTimeout<0>(), Duration::fromMilliseconds(30));

    ASSERT_TRUE(timed.push<0>(0, 0));
    ASSERT_TRUE(timed.push<1>(0, 0));
    ASSERT_TRUE(timed.push<0>(1, 100'000'000LL)); // 10 Hz (period 100 ms)
    ASSERT_TRUE(timed.trySync().has_value());

    ASSERT_TRUE(timed.push<1>(1, 140'000'000LL)); // ch0 silent 40 ms > 30 ms pivot_timeout
    auto failover = timed.trySync();
    ASSERT_TRUE(failover.has_value());
    EXPECT_EQ(timed.getPivotChannel(), std::optional<std::size_t>(1U));
}

TEST(LatestTimeSynchronizerTest, DistinguishesJitterFromRateChangeBeforeStall)
{
    Sync2 step_sync;
    ASSERT_TRUE(step_sync.push<1>(0, 0));
    ASSERT_TRUE(step_sync.push<0>(0, 0));
    ASSERT_TRUE(step_sync.push<0>(1, 10'000'000LL));
    ASSERT_TRUE(step_sync.trySync().has_value());
    ASSERT_TRUE(step_sync.push<0>(2, 20'000'000LL)); // error == 0.0
    ASSERT_TRUE(step_sync.trySync().has_value());
    EXPECT_DOUBLE_EQ(step_sync.getRateErrorHz<0>(), 0.0);

    /* 0.5% jitter (50 us on 10 ms period) stays within min_rate_error_ratio floor */
    ASSERT_TRUE(step_sync.push<0>(3, 30'050'000LL));
    ASSERT_TRUE(step_sync.trySync().has_value());
    EXPECT_GT(step_sync.getRateErrorHz<0>(), 0.0);
    EXPECT_GT(step_sync.getEstimatedRateHz<0>(), 95.0);

    /* genuine step jump to 500 Hz (2 ms) resets estimator, then immediate stall fails over */
    ASSERT_TRUE(step_sync.push<0>(4, 32'050'000LL));
    ASSERT_TRUE(step_sync.trySync().has_value());
    EXPECT_DOUBLE_EQ(step_sync.getRateErrorHz<0>(), 0.0);
    EXPECT_NEAR(step_sync.getEstimatedRateHz<0>(), 500.0, 1e-6);

    ASSERT_TRUE(step_sync.push<1>(1, 50'000'000LL));
    auto failover = step_sync.trySync();
    ASSERT_TRUE(failover.has_value());
    EXPECT_EQ(step_sync.getPivotChannel(), std::optional<std::size_t>(1U));
}

TEST(LatestTimeSynchronizerTest, TwoSlotInputsReleaseAfterDispatchAndResumeTogether)
{
    using Handle = Subscriber<LargeLatestFrame>::ReadHandle;
    const auto left = uniqueLatestTopic("lt_left");
    const auto right = uniqueLatestTopic("lt_right");
    Publisher<LargeLatestFrame> active(left, 2);
    Publisher<LargeLatestFrame> peer(right, 2);
    Subscriber<LargeLatestFrame> a(left);
    Subscriber<LargeLatestFrame> b(right);
    LatestTimeSynchronizer<Handle, Handle> sync;
    const auto check = [](const Handle& x, const Handle& y) {
        EXPECT_EQ(x.as<LargeLatestFrame>()->id, 101U);
        EXPECT_EQ(y.as<LargeLatestFrame>()->id, 42U);
    };
    for (std::uint64_t i = 1; i <= 100; ++i)
    {
        ASSERT_TRUE(active.publish(LargeLatestFrame { i, {} }));
        if (i % 5 == 0)
        {
            auto h = a.tryBorrow();
            ASSERT_TRUE(h);
            ASSERT_TRUE(sync.push<0>(std::move(*h), i));
            EXPECT_EQ(sync.syncAll(check), 0U);
        }
    }
    EXPECT_EQ(sync.getDroppedCount<0>(), 20U);
    ASSERT_TRUE(peer.publish(LargeLatestFrame { 42U, {} }));
    ASSERT_TRUE(active.publish(LargeLatestFrame { 101U, {} }));
    auto r = b.tryBorrow();
    auto l = a.tryBorrow();
    ASSERT_TRUE(r && l);
    ASSERT_TRUE(sync.push<1>(std::move(*r), 101));
    ASSERT_TRUE(sync.push<0>(std::move(*l), 101));
    EXPECT_EQ(sync.syncAll(check), 1U);
    EXPECT_EQ(sync.getSize<0>(), 0U);
    EXPECT_EQ(sync.getSize<1>(), 0U);
    EXPECT_EQ(sync.getDroppedCount<0>(), 20U);
    EXPECT_EQ(active.getDroppedCount(), 0U);
}

TEST(LatestTimeSynchronizerTest, PruneReleasesBorrowedFramesWhenAllChannelsStop)
{
    using Handle = Subscriber<LargeLatestFrame>::ReadHandle;
    const std::string t0 = uniqueLatestTopic("lt_zc0");
    const std::string t1 = uniqueLatestTopic("lt_zc1");
    Publisher<LargeLatestFrame> p0(t0, 2U);
    Publisher<LargeLatestFrame> p1(t1, 2U);
    Subscriber<LargeLatestFrame> s0(t0);
    Subscriber<LargeLatestFrame> s1(t1);

    LatestTimeSynchronizer<Handle, Handle> zc_sync;
    zc_sync.setMaxAge(Duration::fromMilliseconds(50));

    ASSERT_TRUE(p0.publish(LargeLatestFrame { 1U, {} }));
    ASSERT_TRUE(p1.publish(LargeLatestFrame { 10U, {} }));
    auto r0 = s0.tryBorrow();
    auto r1 = s1.tryBorrow();
    ASSERT_TRUE(r0.has_value());
    ASSERT_TRUE(r1.has_value());
    ASSERT_TRUE(zc_sync.push<0>(std::move(*r0), 0));
    ASSERT_TRUE(zc_sync.push<1>(std::move(*r1), 0));

    EXPECT_EQ(zc_sync.pruneExpired(100'000'000LL), 2U);
    EXPECT_EQ(zc_sync.getSize<0>(), 0U);
    EXPECT_EQ(zc_sync.getSize<1>(), 0U);
    for (std::uint64_t i = 2; i <= 50; ++i)
    {
        ASSERT_TRUE(p0.publish(LargeLatestFrame { i, {} }));
        ASSERT_TRUE(p1.publish(LargeLatestFrame { i, {} }));
    }
    EXPECT_EQ(p0.getDroppedCount(), 0U);
    EXPECT_EQ(p1.getDroppedCount(), 0U);
}

TEST(LatestTimeSynchronizerTest, PivotTimeoutAllChannelsSingleSampleAndUnsignedClamp)
{
    struct HugeUnsignedMsg {
        std::uint64_t timestamp_ns { 0 };
        std::uint32_t seq { 0 };
    };

    LatestTimeSynchronizer<HugeUnsignedMsg, CamMsg> sync;
    sync.setPivotTimeout(Duration::fromMilliseconds(500));
    EXPECT_EQ(sync.getPivotTimeout<0>(), Duration::fromMilliseconds(500));
    EXPECT_EQ(sync.getPivotTimeout<1>(), Duration::fromMilliseconds(500));

    ASSERT_TRUE(sync.push<0>(HugeUnsignedMsg { 10'000'000ULL, 1U }));
    ASSERT_TRUE(sync.push<1>(CamMsg { 10'000'000LL, 1U }));
    ASSERT_TRUE(sync.push<1>(CamMsg { 20'000'000LL, 2U }));
    const auto synced = sync.trySync();
    ASSERT_TRUE(synced.has_value());
    EXPECT_EQ(sync.getPivotChannel(), std::optional<std::size_t>(1U));

    ASSERT_TRUE(
        sync.push<0>(HugeUnsignedMsg { std::numeric_limits<std::uint64_t>::max(), 2U })
    );
    EXPECT_EQ(sync.getSize<0>(), 1U);
}

} // namespace
