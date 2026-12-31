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
#include <cmath>
#include <cstdint>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <utility>

// POSIX headers
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ticsync.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/param.hpp"
#include "utils.hpp"

namespace {

using mar::Blackboard;
using mar::CounterUnwrapper;
using mar::Duration;
using mar::MonotonicTimePoint;
using mar::Param;
using mar::SEAMSynchronizer;
using mar::TICSync;
using mar::TICSyncMode;
using mar::TICSyncOption;
using mar::TICSyncSnapshot;
using mar::TICSyncState;
using mar::TICSyncUpdateStatus;
using mar::osal::SHMOpenMode;

static_assert(mar::ParamValueCpt<TICSyncSnapshot>);
static_assert(TICSync<>::kCapacity == 64U);
static_assert(TICSync<16>::kCapacity == 16U);

static_assert(mar::toString(TICSyncMode::TwoWay) == "TwoWay");
static_assert(mar::toString(TICSyncMode::OneWay) == "OneWay");
static_assert(mar::toString(static_cast<TICSyncMode>(99U)) == "Unknown");
static_assert(mar::toString(TICSyncState::Uninitialized) == "Uninitialized");
static_assert(mar::toString(TICSyncState::Converging) == "Converging");
static_assert(mar::toString(TICSyncState::Synced) == "Synced");
static_assert(mar::toString(TICSyncState::Degraded) == "Degraded");
static_assert(mar::toString(static_cast<TICSyncState>(99U)) == "Unknown");
static_assert(mar::toString(TICSyncUpdateStatus::Accepted) == "Accepted");
static_assert(
    mar::toString(TICSyncUpdateStatus::RejectedNonMonotonic) == "RejectedNonMonotonic"
);
static_assert(mar::toString(TICSyncUpdateStatus::RejectedRTT) == "RejectedRTT");
static_assert(mar::toString(TICSyncUpdateStatus::RejectedSkew) == "RejectedSkew");
static_assert(mar::toString(TICSyncUpdateStatus::ResetReanchored) == "ResetReanchored");
static_assert(mar::toString(static_cast<TICSyncUpdateStatus>(99U)) == "Unknown");

static_assert(noexcept(std::declval<TICSync<>&>().updateTwoWay(
    MonotonicTimePoint::epoch(),
    std::int64_t { 0 },
    MonotonicTimePoint::epoch()
)));
static_assert(noexcept(std::declval<TICSync<>&>().updateTwoWay(
    MonotonicTimePoint::epoch(),
    std::int64_t { 0 },
    std::int64_t { 0 },
    MonotonicTimePoint::epoch()
)));
static_assert(noexcept(std::declval<TICSync<>&>().updateOneWay(
    std::int64_t { 0 },
    MonotonicTimePoint::epoch()
)));
static_assert(noexcept(std::declval<const TICSync<>&>().tryMap(std::int64_t { 0 })));
static_assert(noexcept(std::declval<const TICSync<>&>().tryMapSynced(std::int64_t { 0 })));
static_assert(noexcept(std::declval<const TICSync<>&>().tryGetUncertaintyAt(std::int64_t { 0 })));
static_assert(noexcept(std::declval<const TICSync<>&>().getSnapshot()));
static_assert(noexcept(std::declval<CounterUnwrapper<std::uint32_t>&>().unwrap(0U)));

struct SimClock {
    std::int64_t local_origin_ns { 120'000'000'000'000LL };
    std::int64_t remote_origin_ns { 1'750'000'000'000'000'000LL };
    double skew_ppm { 85.0 };

    [[nodiscard]] std::int64_t trueLocalNs(std::int64_t remote_ns) const noexcept
    {
        const std::int64_t dt = remote_ns - remote_origin_ns;
        const std::int64_t skew_ns = static_cast<std::int64_t>(
            std::llround(static_cast<double>(dt) * (skew_ppm * 1.0e-6))
        );
        return local_origin_ns + dt + skew_ns;
    }
};

struct Frame {
    std::int64_t timestamp_ns { 0LL };
    std::uint32_t seq { 0U };
};

template<std::size_t Capacity>
TICSyncUpdateStatus probeSymmetric(
    TICSync<Capacity>& sync,
    std::int64_t local_center_ns,
    std::int64_t remote_ns,
    std::int64_t half_rtt_ns = Duration::fromMicroseconds(50).nanoseconds()
) noexcept
{
    return sync.updateTwoWay(
        MonotonicTimePoint::fromNanoseconds(local_center_ns - half_rtt_ns),
        remote_ns,
        MonotonicTimePoint::fromNanoseconds(local_center_ns + half_rtt_ns)
    );
}

TEST(TICSyncTest, OptionValidationEmptyStateAndResetLifecycle)
{
    {
        TICSync<> sync;
        EXPECT_EQ(sync.getMode(), TICSyncMode::TwoWay);
        EXPECT_EQ(sync.getOption().mode, TICSyncMode::TwoWay);
        EXPECT_EQ(sync.getOption().fixed_delay, Duration::zero());
        EXPECT_EQ(sync.getState(), TICSyncState::Uninitialized);
        EXPECT_FALSE(sync.isSynced());
        EXPECT_DOUBLE_EQ(sync.getSkew(), 1.0);
        EXPECT_DOUBLE_EQ(sync.getSkewPPM(), 0.0);
        EXPECT_FALSE(sync.tryMap(1000LL).has_value());
        EXPECT_FALSE(sync.tryMapSynced(1000LL).has_value());
        EXPECT_FALSE(sync.tryGetUncertaintyAt(1000LL).has_value());
        EXPECT_FALSE(sync.getLastRTT().has_value());
        EXPECT_FALSE(sync.getLastResidual().has_value());
        EXPECT_EQ(sync.getUpperHullSize(), 0U);
        EXPECT_EQ(sync.getLowerHullSize(), 0U);
        EXPECT_THROW(sync.setFixedDelay(Duration::fromNanoseconds(-1)), std::invalid_argument);

        sync.setFixedDelay(Duration::fromMicroseconds(750));
        EXPECT_EQ(sync.getOption().fixed_delay, Duration::fromMicroseconds(750));

        EXPECT_EQ(probeSymmetric(sync, 10'000'000'000LL, 1'000'000'000LL),
                  TICSyncUpdateStatus::Accepted);
        EXPECT_EQ(sync.getState(), TICSyncState::Converging);
        EXPECT_TRUE(sync.tryMap(1'000'000'000LL).has_value());
        EXPECT_FALSE(sync.tryMapSynced(1'000'000'000LL).has_value());
        EXPECT_EQ(sync.getStats().accepted_count, 1ULL);

        sync.reset();
        EXPECT_EQ(sync.getState(), TICSyncState::Uninitialized);
        EXPECT_EQ(sync.getUpperHullSize(), 0U);
        EXPECT_EQ(sync.getLowerHullSize(), 0U);
        EXPECT_FALSE(sync.getLastRTT().has_value());
        EXPECT_FALSE(sync.tryMap(1'000'000'000LL).has_value());
        EXPECT_EQ(sync.getStats().accepted_count, 1ULL);

        sync.resetStats();
        EXPECT_EQ(sync.getStats().accepted_count, 0ULL);
    }

    auto expectInvalid = [](auto mutator) {
        TICSyncOption opt {};
        mutator(opt);
        EXPECT_THROW((void)TICSync<>(opt), std::invalid_argument);
    };

    expectInvalid([](TICSyncOption& o) { o.mode = static_cast<TICSyncMode>(7U); });
    expectInvalid([](TICSyncOption& o) { o.window = Duration::zero(); });
    expectInvalid([](TICSyncOption& o) { o.window = Duration::fromSeconds(-1); });
    expectInvalid([](TICSyncOption& o) { o.min_span = Duration::fromNanoseconds(-1); });
    expectInvalid([](TICSyncOption& o) { o.min_span = o.window + Duration::fromNanoseconds(1); });
    expectInvalid([](TICSyncOption& o) { o.max_rtt = Duration::zero(); });
    expectInvalid([](TICSyncOption& o) { o.fixed_delay = Duration::fromMicroseconds(-1); });
    expectInvalid([](TICSyncOption& o) { o.one_way_reset_jump = Duration::zero(); });
    expectInvalid([](TICSyncOption& o) { o.max_skew_ppm = 0.0; });
    expectInvalid([](TICSyncOption& o) { o.max_skew_ppm = -10.0; });
    expectInvalid([](TICSyncOption& o) { o.max_skew_ppm = 60'000.0; });
    expectInvalid([](TICSyncOption& o) {
        o.max_skew_ppm = std::numeric_limits<double>::quiet_NaN();
    });
    expectInvalid([](TICSyncOption& o) { o.min_samples = 1U; });
    expectInvalid([](TICSyncOption& o) { o.max_consecutive_violations = 0U; });
}

TEST(TICSyncTest, CounterUnwrapperHandlesMultiWrapAndOutOfOrder)
{
    CounterUnwrapper<std::uint16_t> u16;
    EXPECT_FALSE(u16.isInitialized());
    EXPECT_EQ(u16.getWrapCount(), 0ULL);

    EXPECT_EQ(u16.unwrap(65000U), 65000LL);
    EXPECT_TRUE(u16.isInitialized());
    EXPECT_EQ(u16.unwrap(500U), 66036LL);
    EXPECT_EQ(u16.getWrapCount(), 1ULL);
    EXPECT_EQ(u16.unwrap(65400U), 65400LL);
    EXPECT_EQ(u16.getWrapCount(), 1ULL);
    EXPECT_EQ(u16.unwrap(1000U), 66536LL);
    EXPECT_EQ(u16.getWrapCount(), 1ULL);

    u16.reset();
    EXPECT_FALSE(u16.isInitialized());
    EXPECT_EQ(u16.getWrapCount(), 0ULL);

    CounterUnwrapper<std::uint32_t> u32;
    std::uint64_t truth = 0xFFFF'F000ULL;
    for (int i = 0; i < 6; ++i)
    {
        const auto raw = static_cast<std::uint32_t>(truth & 0xFFFF'FFFFULL);
        EXPECT_EQ(u32.unwrap(raw), static_cast<std::int64_t>(truth));
        truth += 0x4000'0000ULL;
    }
    EXPECT_GE(u32.getWrapCount(), 1ULL);
}

TEST(TICSyncTest, TwoWayConvergesUnderJitterAndHonorsDeterministicUncertaintyBound)
{
    for (const double true_skew_ppm : { 85.0, -120.0 })
    {
        TICSyncOption opt {};
        opt.mode = TICSyncMode::TwoWay;
        opt.window = Duration::fromSeconds(30);
        opt.min_span = Duration::fromMilliseconds(500);
        opt.max_rtt = Duration::fromMilliseconds(50);
        opt.max_skew_ppm = 500.0;
        opt.min_samples = 5U;

        TICSync<64> sync(opt);
        const SimClock clk { 120'000'000'000'000LL, 1'750'000'000'000'000'000LL, true_skew_ppm };

        std::mt19937_64 rng(true_skew_ppm > 0.0 ? 0x11223344ULL : 0x55667788ULL);
        std::exponential_distribution<double> jitter_dist(1.0 / 600'000.0);

        const std::int64_t base_one_way_ns = Duration::fromMicroseconds(150).nanoseconds();
        const std::int64_t step_ns = Duration::fromMilliseconds(100).nanoseconds();
        const std::int64_t spike_ns = Duration::fromMilliseconds(80).nanoseconds();

        std::int64_t remote_t = clk.remote_origin_ns;
        for (int i = 0; i < 100; ++i)
        {
            const std::int64_t true_local = clk.trueLocalNs(remote_t);
            std::int64_t up_jitter = static_cast<std::int64_t>(jitter_dist(rng));
            std::int64_t down_jitter = static_cast<std::int64_t>(jitter_dist(rng));

            if (i % 15 == 0)
            {
                up_jitter = Duration::fromMicroseconds(5).nanoseconds();
                down_jitter = Duration::fromMicroseconds(5).nanoseconds();
            }
            else if (i % 20 == 7)
            {
                down_jitter = spike_ns;
            }

            const auto t_send =
                MonotonicTimePoint::fromNanoseconds(true_local - base_one_way_ns - up_jitter);
            const auto t_recv =
                MonotonicTimePoint::fromNanoseconds(true_local + base_one_way_ns + down_jitter);
            const auto status = sync.updateTwoWay(t_send, remote_t, t_recv);
            if (i % 20 == 7)
            {
                EXPECT_EQ(status, TICSyncUpdateStatus::RejectedRTT);
            }
            else
            {
                EXPECT_EQ(status, TICSyncUpdateStatus::Accepted);
            }
            remote_t += step_ns;
        }

        EXPECT_TRUE(sync.isSynced());
        EXPECT_NEAR(sync.getSkewPPM(), true_skew_ppm, 3.0);
        EXPECT_GT(sync.getStats().rejected_rtt_count, 0ULL);
        EXPECT_LE(sync.getUpperHullSize(), 24U);
        EXPECT_LE(sync.getLowerHullSize(), 24U);
        EXPECT_TRUE(sync.getLastRTT().has_value());

        for (const std::int64_t offset_ms : { -5000LL, -2000LL, 0LL, 1000LL, 5000LL })
        {
            const std::int64_t q_remote =
                (remote_t - step_ns) + Duration::fromMilliseconds(offset_ms).nanoseconds();
            const auto mapped = sync.tryMapSynced(q_remote);
            const auto bound = sync.tryGetUncertaintyAt(q_remote);
            ASSERT_TRUE(mapped.has_value());
            ASSERT_TRUE(bound.has_value());
            const std::int64_t err_ns =
                std::abs(mapped->nanoseconds() - clk.trueLocalNs(q_remote));
            EXPECT_LE(err_ns, bound->nanoseconds() + 1LL)
                << "skew=" << true_skew_ppm << " offset_ms=" << offset_ms;
            if (offset_ms == 0LL)
            {
                EXPECT_LT(err_ns, Duration::fromMicroseconds(200).nanoseconds());
            }
        }
    }
}

TEST(TICSyncTest, TwoWayFourTupleSubtractsRemoteDwellTimeAndRejectsAcausalInput)
{
    TICSyncOption opt {};
    opt.mode = TICSyncMode::TwoWay;
    opt.max_rtt = Duration::fromMilliseconds(5);
    opt.min_span = Duration::fromMilliseconds(200);
    opt.min_samples = 4U;

    TICSync<> sync(opt);
    const SimClock clk { 50'000'000'000LL, 10'000'000'000LL, -45.0 };

    const std::int64_t step_ns = Duration::fromMilliseconds(50).nanoseconds();
    const std::int64_t wire_half_rtt_ns = Duration::fromMicroseconds(100).nanoseconds();
    std::int64_t remote_rx = clk.remote_origin_ns;
    for (int i = 0; i < 40; ++i)
    {
        const std::int64_t dwell_ns = (i % 2 == 0)
            ? Duration::fromMilliseconds(25).nanoseconds()
            : Duration::fromMicroseconds(100).nanoseconds();
        const std::int64_t remote_tx = remote_rx + dwell_ns;
        const std::int64_t send_ns = clk.trueLocalNs(remote_rx) - wire_half_rtt_ns;
        const std::int64_t recv_ns = clk.trueLocalNs(remote_tx) + wire_half_rtt_ns;

        const auto st = sync.updateTwoWay(
            MonotonicTimePoint::fromNanoseconds(send_ns),
            remote_rx,
            remote_tx,
            MonotonicTimePoint::fromNanoseconds(recv_ns)
        );
        EXPECT_EQ(st, TICSyncUpdateStatus::Accepted);
        remote_rx += step_ns;
    }

    EXPECT_TRUE(sync.isSynced());
    EXPECT_NEAR(sync.getSkewPPM(), -45.0, 2.0);
    ASSERT_TRUE(sync.getLastRTT().has_value());
    EXPECT_NEAR(static_cast<double>(sync.getLastRTT()->nanoseconds()), 200'000.0, 5'000.0);

    const std::int64_t mid_remote = clk.remote_origin_ns + 19LL * step_ns;
    const auto mid_bound = sync.tryGetUncertaintyAt(mid_remote);
    ASSERT_TRUE(mid_bound.has_value());
    EXPECT_LT(mid_bound->nanoseconds(), Duration::fromMicroseconds(110).nanoseconds());

    const auto end_bound = sync.tryGetUncertaintyAt(remote_rx);
    ASSERT_TRUE(end_bound.has_value());
    EXPECT_LT(end_bound->nanoseconds(), Duration::fromMicroseconds(250).nanoseconds());

    const auto end_mapped = sync.tryMapSynced(remote_rx);
    ASSERT_TRUE(end_mapped.has_value());
    EXPECT_LT(
        std::abs(end_mapped->nanoseconds() - clk.trueLocalNs(remote_rx)),
        Duration::fromMicroseconds(20).nanoseconds()
    );

    const auto acausal = sync.updateTwoWay(
        MonotonicTimePoint::fromNanoseconds(clk.trueLocalNs(remote_rx)),
        remote_rx,
        remote_rx + Duration::fromMilliseconds(10).nanoseconds(),
        MonotonicTimePoint::fromNanoseconds(
            clk.trueLocalNs(remote_rx) + Duration::fromMilliseconds(1).nanoseconds()
        )
    );
    EXPECT_EQ(acausal, TICSyncUpdateStatus::RejectedRTT);

    EXPECT_EQ(
        sync.updateOneWay(remote_rx, MonotonicTimePoint::fromNanoseconds(1000LL)),
        TICSyncUpdateStatus::RejectedNonMonotonic
    );
}

TEST(TICSyncTest, TwoWayResistsSingleGlitchAndAdaptsAcrossThermalDriftAndRollovers)
{
    TICSyncOption opt {};
    opt.mode = TICSyncMode::TwoWay;
    opt.window = Duration::fromSeconds(10);
    opt.min_span = Duration::fromMilliseconds(500);
    opt.max_rtt = Duration::fromMilliseconds(20);
    opt.max_skew_ppm = 500.0;
    opt.min_samples = 4U;
    opt.max_consecutive_violations = 3U;

    TICSync<> sync(opt);

    const std::int64_t step_ns = Duration::fromMilliseconds(100).nanoseconds();
    std::int64_t remote_t = Duration::fromSeconds(1).nanoseconds();
    std::int64_t local_t = Duration::fromSeconds(50).nanoseconds();
    auto advance = [&](std::int64_t dt_ns, double skew_ppm) {
        remote_t += dt_ns;
        local_t += dt_ns + static_cast<std::int64_t>(std::llround(dt_ns * skew_ppm * 1.0e-6));
    };

    for (int i = 0; i < 30; ++i)
    {
        EXPECT_EQ(probeSymmetric(sync, local_t, remote_t), TICSyncUpdateStatus::Accepted);
        advance(step_ns, 60.0);
    }
    ASSERT_TRUE(sync.isSynced());
    EXPECT_NEAR(sync.getSkewPPM(), 60.0, 2.0);

    const std::int64_t glitch_offset_ns = Duration::fromMilliseconds(10).nanoseconds();
    EXPECT_EQ(
        probeSymmetric(sync, local_t - glitch_offset_ns, remote_t),
        TICSyncUpdateStatus::RejectedSkew
    );
    EXPECT_EQ(sync.getState(), TICSyncState::Degraded);
    EXPECT_EQ(sync.getStats().rejected_skew_count, 1ULL);
    EXPECT_TRUE(sync.tryMap(remote_t).has_value());
    EXPECT_FALSE(sync.tryMapSynced(remote_t).has_value());

    EXPECT_EQ(probeSymmetric(sync, local_t, remote_t), TICSyncUpdateStatus::Accepted);
    EXPECT_EQ(sync.getState(), TICSyncState::Synced);

    for (int i = 0; i < 120; ++i)
    {
        advance(step_ns, -40.0);
        const auto st = probeSymmetric(sync, local_t, remote_t);
        EXPECT_TRUE(
            st == TICSyncUpdateStatus::Accepted || st == TICSyncUpdateStatus::RejectedSkew
            || st == TICSyncUpdateStatus::ResetReanchored
        );
    }
    EXPECT_TRUE(sync.isSynced());
    EXPECT_NEAR(sync.getSkewPPM(), -40.0, 5.0);

    for (int i = 0; i < 250; ++i)
    {
        advance(step_ns, -40.0);
        EXPECT_EQ(probeSymmetric(sync, local_t, remote_t), TICSyncUpdateStatus::Accepted);
        EXPECT_TRUE(sync.isSynced());
    }
    EXPECT_NEAR(sync.getSkewPPM(), -40.0, 1.0);
}

TEST(TICSyncTest, TwoWayReanchorsOnRemoteRebootAndRecentersOverMultiHourUptime)
{
    TICSyncOption opt {};
    opt.mode = TICSyncMode::TwoWay;
    opt.window = Duration::fromSeconds(10);
    opt.min_span = Duration::fromMilliseconds(500);
    opt.max_rtt = Duration::fromMilliseconds(20);
    opt.max_skew_ppm = 500.0;
    opt.min_samples = 4U;
    opt.max_consecutive_violations = 3U;

    TICSync<> sync(opt);

    const std::int64_t step_ns = Duration::fromMilliseconds(100).nanoseconds();
    std::int64_t remote_t = Duration::fromSeconds(10).nanoseconds();
    std::int64_t local_t = Duration::fromSeconds(50).nanoseconds();
    for (int i = 0; i < 15; ++i)
    {
        EXPECT_EQ(probeSymmetric(sync, local_t, remote_t), TICSyncUpdateStatus::Accepted);
        remote_t += step_ns;
        local_t += step_ns;
    }
    ASSERT_TRUE(sync.isSynced());

    std::int64_t reboot_remote = Duration::fromMilliseconds(5).nanoseconds();
    for (int i = 0; i < 3; ++i)
    {
        local_t += step_ns;
        reboot_remote += step_ns;
        const auto expected =
            (i < 2) ? TICSyncUpdateStatus::RejectedNonMonotonic
                    : TICSyncUpdateStatus::ResetReanchored;
        EXPECT_EQ(probeSymmetric(sync, local_t, reboot_remote), expected);
    }
    EXPECT_EQ(sync.getStats().reset_count, 1ULL);
    EXPECT_EQ(sync.getSnapshot().reset_count, 1ULL);

    const std::int64_t long_step_ns = Duration::fromSeconds(5).nanoseconds();
    const double steady_skew_ppm = 25.0;
    const std::int64_t initial_ref = sync.getSnapshot().ref_remote_ns;
    for (int i = 0; i < 1100; ++i)
    {
        reboot_remote += long_step_ns;
        local_t += long_step_ns
            + static_cast<std::int64_t>(std::llround(long_step_ns * steady_skew_ppm * 1.0e-6));
        EXPECT_EQ(probeSymmetric(sync, local_t, reboot_remote), TICSyncUpdateStatus::Accepted);
    }
    EXPECT_TRUE(sync.isSynced());
    EXPECT_EQ(sync.getStats().reset_count, 1ULL);
    EXPECT_GT(sync.getSnapshot().ref_remote_ns, initial_ref);
    EXPECT_NEAR(sync.getSkewPPM(), steady_skew_ppm, 1.0);
    const auto mapped = sync.tryMapSynced(reboot_remote);
    ASSERT_TRUE(mapped.has_value());
    EXPECT_LT(
        std::abs(mapped->nanoseconds() - local_t),
        Duration::fromMicroseconds(100).nanoseconds()
    );
}

TEST(TICSyncTest, OneWayTracksSkewFiltersJitterAppliesFixedDelayAndHandlesJump)
{
    TICSyncOption opt {};
    opt.mode = TICSyncMode::OneWay;
    opt.window = Duration::fromSeconds(20);
    opt.min_span = Duration::fromMilliseconds(500);
    opt.fixed_delay = Duration::fromMicroseconds(4500);
    opt.one_way_reset_jump = Duration::fromMilliseconds(50);
    opt.max_skew_ppm = 500.0;
    opt.min_samples = 5U;
    opt.max_consecutive_violations = 3U;

    TICSync<> sync(opt);
    const SimClock clk { 80'000'000'000LL, 200'000'000'000LL, 110.0 };
    const std::int64_t true_physical_delay_ns = Duration::fromMicroseconds(4500).nanoseconds();
    const std::int64_t step_ns = Duration::fromMilliseconds(50).nanoseconds();

    std::mt19937_64 rng(0xCAFEBABEULL);
    std::uniform_int_distribution<std::int64_t> jitter_us(200, 10'000);

    std::int64_t remote_t = clk.remote_origin_ns;
    for (int i = 0; i < 200; ++i)
    {
        const std::int64_t true_event_local = clk.trueLocalNs(remote_t);
        const std::int64_t extra_jitter = (i % 12 == 0)
            ? Duration::fromMicroseconds(10).nanoseconds()
            : Duration::fromMicroseconds(jitter_us(rng)).nanoseconds();
        const std::int64_t local_recv = true_event_local + true_physical_delay_ns + extra_jitter;
        EXPECT_EQ(
            sync.updateOneWay(remote_t, MonotonicTimePoint::fromNanoseconds(local_recv)),
            TICSyncUpdateStatus::Accepted
        );
        remote_t += step_ns;
    }

    EXPECT_TRUE(sync.isSynced());
    EXPECT_NEAR(sync.getSkewPPM(), 110.0, 4.0);
    EXPECT_EQ(sync.getLowerHullSize(), 0U);
    EXPECT_FALSE(sync.tryGetUncertaintyAt(remote_t).has_value());
    EXPECT_TRUE(sync.getLastResidual().has_value());

    const std::int64_t probe_remote = remote_t - step_ns;
    const auto mapped = sync.tryMapSynced(probe_remote);
    ASSERT_TRUE(mapped.has_value());
    EXPECT_LT(
        std::abs(mapped->nanoseconds() - clk.trueLocalNs(probe_remote)),
        Duration::fromMicroseconds(150).nanoseconds()
    );

    sync.setFixedDelay(Duration::fromMicroseconds(6500));
    const auto shifted = sync.tryMapSynced(probe_remote);
    ASSERT_TRUE(shifted.has_value());
    EXPECT_EQ(
        mapped->nanoseconds() - shifted->nanoseconds(),
        Duration::fromMilliseconds(2).nanoseconds()
    );
    EXPECT_TRUE(sync.isSynced());

    sync.setFixedDelay(Duration::fromMicroseconds(4500));
    for (int i = 0; i < 500; ++i)
    {
        const std::int64_t local_recv = clk.trueLocalNs(remote_t) + true_physical_delay_ns;
        EXPECT_EQ(
            sync.updateOneWay(remote_t, MonotonicTimePoint::fromNanoseconds(local_recv)),
            TICSyncUpdateStatus::Accepted
        );
        EXPECT_TRUE(sync.isSynced());
        remote_t += step_ns;
    }
    EXPECT_NEAR(sync.getSkewPPM(), 110.0, 2.0);

    EXPECT_EQ(
        sync.updateTwoWay(
            MonotonicTimePoint::fromNanoseconds(1000LL),
            probe_remote,
            MonotonicTimePoint::fromNanoseconds(2000LL)
        ),
        TICSyncUpdateStatus::RejectedNonMonotonic
    );

    std::int64_t jumped_remote = remote_t + Duration::fromMilliseconds(500).nanoseconds();
    std::int64_t recv_ns = clk.trueLocalNs(remote_t) + true_physical_delay_ns;
    for (int i = 0; i < 3; ++i)
    {
        const auto expected =
            (i < 2) ? TICSyncUpdateStatus::RejectedSkew : TICSyncUpdateStatus::ResetReanchored;
        EXPECT_EQ(
            sync.updateOneWay(jumped_remote, MonotonicTimePoint::fromNanoseconds(recv_ns)),
            expected
        );
        jumped_remote += step_ns;
        recv_ns += step_ns;
    }
    EXPECT_EQ(sync.getStats().reset_count, 1ULL);
}

TEST(TICSyncTest, SnapshotSharesAcrossParamBlackboardForkAndDrivesSEAMSynchronizer)
{
    TICSyncOption opt {};
    opt.mode = TICSyncMode::TwoWay;
    opt.min_span = Duration::fromMilliseconds(200);
    opt.min_samples = 4U;
    opt.fixed_delay = Duration::fromMilliseconds(3);

    TICSync<> sync(opt);
    const SimClock clk { 10'000'000'000LL, 500'000'000'000LL, 95.0 };
    const std::int64_t fixed_delay_ns = opt.fixed_delay.nanoseconds();
    const std::int64_t probe_step_ns = Duration::fromMilliseconds(50).nanoseconds();

    std::int64_t remote_t = clk.remote_origin_ns;
    for (int i = 0; i < 20; ++i)
    {
        EXPECT_EQ(
            probeSymmetric(
                sync,
                clk.trueLocalNs(remote_t),
                remote_t,
                Duration::fromMicroseconds(40).nanoseconds()
            ),
            TICSyncUpdateStatus::Accepted
        );
        remote_t += probe_step_ns;
    }
    ASSERT_TRUE(sync.isSynced());

    const TICSyncSnapshot snap = sync.getSnapshot();

    Param<TICSyncSnapshot> param(snap);
    const TICSyncSnapshot from_param = param.read();
    EXPECT_TRUE(from_param.isSynced());
    const auto m1 = from_param.tryMapSynced(remote_t);
    ASSERT_TRUE(m1.has_value());
    EXPECT_LT(
        std::abs(m1->nanoseconds() - (clk.trueLocalNs(remote_t) - fixed_delay_ns)),
        Duration::fromMicroseconds(100).nanoseconds()
    );

    const std::string bb_name = "ticsync_bb_" + mar::test::uniqueTestName("fork");
    {
        Blackboard bb(bb_name);
        bb.add("sensor_b_clock", TICSyncSnapshot {}, Duration::max()).create();
        bb.set<TICSyncSnapshot>("sensor_b_clock", snap, Duration::max());
        bb.releaseWrite("sensor_b_clock");

        const pid_t pid = ::fork();
        ASSERT_GE(pid, 0);
        if (pid == 0)
        {
            int code = 0;
            {
                Blackboard child_bb(bb_name, SHMOpenMode::OpenExisting);
                const auto got = child_bb.get<TICSyncSnapshot>("sensor_b_clock");
                if (!got.has_value() || !got->isSynced())
                {
                    code = 1;
                }
                else
                {
                    const auto mapped = got->tryMapSynced(remote_t);
                    const std::int64_t expected = clk.trueLocalNs(remote_t) - fixed_delay_ns;
                    if (!mapped.has_value()
                        || std::abs(mapped->nanoseconds() - expected)
                            > Duration::fromMicroseconds(100).nanoseconds())
                    {
                        code = 2;
                    }
                }
            }
            ::_exit(code);
        }
        int status = 0;
        ASSERT_EQ(::waitpid(pid, &status, 0), pid);
        ASSERT_TRUE(WIFEXITED(status));
        EXPECT_EQ(WEXITSTATUS(status), 0);
    }

    SEAMSynchronizer<8, Frame, Frame> seam(Duration::fromMilliseconds(1));
    const std::int64_t frame_step_ns = Duration::fromMilliseconds(20).nanoseconds();
    std::uint32_t matched = 0U;
    std::int64_t frame_remote = remote_t;
    for (std::uint32_t seq = 1U; seq <= 25U; ++seq)
    {
        const std::int64_t true_event_local = clk.trueLocalNs(frame_remote) - fixed_delay_ns;
        const auto mapped_b = from_param.tryMapSynced(frame_remote);
        ASSERT_TRUE(mapped_b.has_value());

        seam.push<0>(Frame { true_event_local, seq });
        seam.push<1>(Frame { mapped_b->nanoseconds(), seq });

        const auto pair = seam.trySync();
        ASSERT_TRUE(pair.has_value());
        EXPECT_EQ(std::get<0>(*pair).seq, seq);
        EXPECT_EQ(std::get<1>(*pair).seq, seq);
        ++matched;
        frame_remote += frame_step_ns;
    }
    EXPECT_EQ(matched, 25U);
}

} // namespace
