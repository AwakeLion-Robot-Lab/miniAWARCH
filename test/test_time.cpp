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
#include <chrono>
#include <csignal>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <pthread.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/osal/time.hpp"

namespace {

using namespace std::chrono_literals;
using mar::osal::Duration;
using mar::osal::MonotonicTimePoint;
using mar::osal::PeriodicTimer;
using mar::osal::RealtimeTimePoint;
using mar::osal::Stopwatch;
using mar::osal::TickInfo;

template<typename A, typename B>
concept CanSubtractCpt = requires(A a, B b) { a - b; };

template<typename A, typename B>
concept CanCompareEqualCpt = requires(A a, B b) { a == b; };

template<typename A, typename B>
concept CanCompareLessCpt = requires(A a, B b) { a < b; };

static_assert(CanSubtractCpt<MonotonicTimePoint, MonotonicTimePoint>);
static_assert(CanSubtractCpt<RealtimeTimePoint, RealtimeTimePoint>);
static_assert(!CanSubtractCpt<MonotonicTimePoint, RealtimeTimePoint>);
static_assert(!CanSubtractCpt<RealtimeTimePoint, MonotonicTimePoint>);
static_assert(!CanCompareEqualCpt<MonotonicTimePoint, RealtimeTimePoint>);
static_assert(!CanCompareLessCpt<MonotonicTimePoint, RealtimeTimePoint>);
static_assert(!std::is_constructible_v<Duration, std::int64_t>);
static_assert(!std::is_constructible_v<MonotonicTimePoint, std::int64_t>);
static_assert(!std::is_constructible_v<RealtimeTimePoint, std::int64_t>);

static_assert(std::is_same_v<decltype(MonotonicTimePoint::epoch() + Duration::zero()),
                             MonotonicTimePoint>);
static_assert(std::is_same_v<decltype(Duration::zero() + MonotonicTimePoint::epoch()),
                             MonotonicTimePoint>);
static_assert(std::is_same_v<decltype(RealtimeTimePoint::epoch() - Duration::zero()),
                             RealtimeTimePoint>);
static_assert(std::is_same_v<decltype(MonotonicTimePoint::epoch() - MonotonicTimePoint::epoch()),
                             Duration>);

std::atomic<int> g_signal_hits{0};

void signalHandler(int) noexcept
{
    g_signal_hits.fetch_add(1, std::memory_order_relaxed);
}

TEST(TimeDurationTest, ConversionsAndChronoInterop)
{
    constexpr Duration d_ns = Duration::fromNanoseconds(1'500'000'000LL);
    static_assert(d_ns.nanoseconds() == 1'500'000'000LL);
    EXPECT_DOUBLE_EQ(d_ns.microseconds(), 1'500'000.0);
    EXPECT_DOUBLE_EQ(d_ns.milliseconds(), 1'500.0);
    EXPECT_DOUBLE_EQ(d_ns.seconds(), 1.5);
    EXPECT_EQ(d_ns.toChrono(), std::chrono::nanoseconds(1'500'000'000LL));

    constexpr Duration from_chrono(250us);
    static_assert(from_chrono == Duration::fromMicroseconds(250));
    EXPECT_EQ(Duration(5ms), Duration::fromMilliseconds(5));
    EXPECT_EQ(Duration::fromSeconds(2), Duration(2s));

    EXPECT_EQ(Duration::fromSecondsDouble(0.0025), Duration::fromMicroseconds(2500));
    EXPECT_EQ(Duration::fromSecondsDouble(-1.25), Duration::fromMilliseconds(-1250));
    EXPECT_EQ(Duration::fromFrequency(1000.0), Duration::fromMilliseconds(1));
    EXPECT_EQ(Duration::fromFrequency(500.0), Duration::fromMilliseconds(2));
}

TEST(TimeDurationTest, InvalidFloatingPointAndFrequencyThrow)
{
    const double kNan = std::numeric_limits<double>::quiet_NaN();
    const double kInf = std::numeric_limits<double>::infinity();

    EXPECT_THROW((void)Duration::fromSecondsDouble(kNan), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromSecondsDouble(kInf), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromSecondsDouble(-kInf), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromSecondsDouble(1e12), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromSecondsDouble(-1e12), std::invalid_argument);

    EXPECT_THROW((void)Duration::fromFrequency(0.0), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromFrequency(-100.0), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromFrequency(kNan), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromFrequency(kInf), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromFrequency(1e10), std::invalid_argument);
    EXPECT_THROW((void)Duration::fromFrequency(1e-12), std::invalid_argument);
}

TEST(TimeDurationTest, SaturatingArithmeticAndTimespecRoundTrip)
{
    constexpr Duration max_d = Duration::max();
    constexpr Duration min_d = Duration::min();
    static_assert(max_d + Duration::fromNanoseconds(1) == max_d);
    static_assert(min_d - Duration::fromNanoseconds(1) == min_d);
    static_assert(-min_d == max_d);
    static_assert(max_d * 2 == max_d);
    static_assert(min_d * 2 == min_d);
    static_assert(min_d * -1 == max_d);
    static_assert(max_d * -2 == min_d);
    static_assert(Duration::fromSeconds(std::numeric_limits<std::int64_t>::max()) == max_d);

    const Duration rt_min = Duration::fromNanoseconds(std::numeric_limits<std::int64_t>::min());
    EXPECT_EQ(-rt_min, Duration::max());

    const std::int64_t samples[] = {
        0,
        1,
        -1,
        999'999'999LL,
        -999'999'999LL,
        1'000'000'000LL,
        -1'000'000'000LL,
        -1'500'000'000LL,
        std::numeric_limits<std::int64_t>::max(),
        std::numeric_limits<std::int64_t>::min(),
    };
    for (const std::int64_t ns : samples)
    {
        const Duration d = Duration::fromNanoseconds(ns);
        const struct timespec ts = d.toTimespec();
        EXPECT_GE(ts.tv_nsec, 0);
        EXPECT_LT(ts.tv_nsec, 1'000'000'000L);
        EXPECT_EQ(Duration::fromTimespec(ts), d) << "failed round-trip for ns=" << ns;
    }
}

TEST(TimePointTest, ArithmeticAndLiveClocks)
{
    constexpr MonotonicTimePoint t1 = MonotonicTimePoint::fromNanoseconds(1'000'000);
    constexpr MonotonicTimePoint t2 = t1 + 500us;
    static_assert((t2 - t1).nanoseconds() == 500'000);
    static_assert(t2 > t1);
    static_assert(t1 == t2 - 500us);

    MonotonicTimePoint t3 = t1;
    t3 += 2ms;
    t3 -= 1ms;
    EXPECT_EQ((t3 - t1).nanoseconds(), 1'000'000);
    EXPECT_EQ(MonotonicTimePoint::fromTimespec(t3.toTimespec()), t3);
    EXPECT_EQ(t3.sinceEpoch().nanoseconds(), t3.nanoseconds());

    const MonotonicTimePoint m1 = MonotonicTimePoint::now();
    const MonotonicTimePoint m2 = MonotonicTimePoint::now();
    EXPECT_GT(m1.nanoseconds(), 0);
    EXPECT_GE(m2, m1);

    const RealtimeTimePoint r1 = RealtimeTimePoint::now();
    /* 2020-01-01T00:00:00Z in seconds */
    EXPECT_GT(r1.sinceEpoch().seconds(), 1577836800.0);
}

TEST(TimeWaitTest, SleepAndSpinBounds)
{
    const MonotonicTimePoint start = MonotonicTimePoint::now();
    mar::osal::sleepFor(Duration::zero());
    mar::osal::sleepFor(Duration::fromMilliseconds(-5));
    mar::osal::sleepUntil(start - 1ms);
    mar::osal::sleepUntil(MonotonicTimePoint::epoch());
    EXPECT_LT((MonotonicTimePoint::now() - start).milliseconds(), 100.0);

    const MonotonicTimePoint before_sleep = MonotonicTimePoint::now();
    mar::osal::sleepFor(5ms);
    const Duration slept = MonotonicTimePoint::now() - before_sleep;
    EXPECT_GE(slept, Duration(5ms));

    const MonotonicTimePoint spin_target = MonotonicTimePoint::now() + 500us;
    mar::osal::spinUntil(spin_target);
    EXPECT_GE(MonotonicTimePoint::now(), spin_target);
}

TEST(TimeWaitTest, SleepUntilRetriesOnEintr)
{
    struct sigaction new_action{};
    struct sigaction old_action{};
    new_action.sa_handler = signalHandler;
    sigemptyset(&new_action.sa_mask);
    new_action.sa_flags = 0;
    ASSERT_EQ(::sigaction(SIGUSR1, &new_action, &old_action), 0);

    g_signal_hits.store(0, std::memory_order_relaxed);
    const pthread_t main_tid = ::pthread_self();
    const MonotonicTimePoint target = MonotonicTimePoint::now() + 25ms;

    std::thread signaller([main_tid]() {
        mar::osal::sleepFor(5ms);
        ::pthread_kill(main_tid, SIGUSR1);
        mar::osal::sleepFor(5ms);
        ::pthread_kill(main_tid, SIGUSR1);
    });

    mar::osal::sleepUntil(target);
    const MonotonicTimePoint woke = MonotonicTimePoint::now();
    signaller.join();

    ::sigaction(SIGUSR1, &old_action, nullptr);

    EXPECT_GE(g_signal_hits.load(std::memory_order_relaxed), 1);
    EXPECT_GE(woke, target);
}

TEST(PeriodicTimerTest, ValidationPhaseGridOverrunAndReset)
{
    EXPECT_THROW((void)PeriodicTimer(Duration::zero()), std::invalid_argument);
    EXPECT_THROW((void)PeriodicTimer(Duration::fromMilliseconds(-1)), std::invalid_argument);
    EXPECT_THROW((void)PeriodicTimer::fromFrequency(0.0), std::invalid_argument);
    EXPECT_THROW((void)PeriodicTimer::fromFrequency(-50.0), std::invalid_argument);

    constexpr Duration kPeriod(40ms);
    constexpr Duration kQuarterPeriod(10ms);
    PeriodicTimer timer(kPeriod);
    EXPECT_EQ(timer.period(), kPeriod);
    EXPECT_EQ(timer.tickCount(), 0U);
    EXPECT_EQ(timer.missedTickCount(), 0U);

    const TickInfo t1 = timer.wait();
    EXPECT_FALSE(t1.overrun());
    EXPECT_EQ(t1.missed_ticks, 0U);
    EXPECT_GE(t1.actual_wakeup, t1.expected_wakeup);
    EXPECT_EQ(t1.jitter(), t1.actual_wakeup - t1.expected_wakeup);
    EXPECT_GT(t1.dt, Duration::zero());

    const TickInfo t2 = timer.wait();
    EXPECT_FALSE(t2.overrun());
    EXPECT_EQ(t2.expected_wakeup - t1.expected_wakeup, kPeriod);
    EXPECT_EQ(timer.tickCount(), 2U);

    /* Force a multi-period overrun while leaving margin before the next phase boundary */
    mar::osal::sleepUntil(timer.nextWakeup() + kPeriod * 2 + kQuarterPeriod);
    const TickInfo t3 = timer.wait();
    EXPECT_TRUE(t3.overrun());
    EXPECT_GE(t3.missed_ticks, 2U);
    EXPECT_EQ(t3.expected_wakeup - t2.expected_wakeup, kPeriod);
    EXPECT_GT(timer.nextWakeup(), t3.actual_wakeup);
    EXPECT_EQ((timer.nextWakeup() - t1.expected_wakeup).nanoseconds() % kPeriod.nanoseconds(), 0);
    EXPECT_EQ(timer.missedTickCount(), t3.missed_ticks);

    /* Next cycle recovers onto the phase grid without overrun */
    const TickInfo t4 = timer.wait();
    EXPECT_FALSE(t4.overrun());
    EXPECT_EQ(t4.missed_ticks, 0U);
    EXPECT_GE(t4.actual_wakeup, t4.expected_wakeup);

    /* Move semantics preserve counters and phase */
    PeriodicTimer moved = std::move(timer);
    EXPECT_EQ(moved.tickCount(), 4U);
    EXPECT_EQ(moved.missedTickCount(), t3.missed_ticks);

    /* Long pause followed by reset prevents spurious overrun */
    mar::osal::sleepFor(kPeriod * 2 + kQuarterPeriod);
    moved.reset();
    const TickInfo t5 = moved.wait();
    EXPECT_FALSE(t5.overrun());
    EXPECT_EQ(t5.missed_ticks, 0U);
}

TEST(StopwatchTest, ElapsedResetAndLap)
{
    Stopwatch sw;
    mar::osal::sleepFor(3ms);
    const Duration e1 = sw.elapsed();
    EXPECT_GE(e1, Duration(3ms));

    const Duration lap1 = sw.lap();
    EXPECT_GE(lap1, e1);

    mar::osal::sleepFor(3ms);
    const Duration lap2 = sw.lap();
    EXPECT_GE(lap2, Duration(3ms));
    EXPECT_LT(lap2, Duration(500ms));

    sw.reset();
    EXPECT_LT(sw.elapsed(), Duration(100ms));
}

TEST(TimeConcurrencyTest, ParallelClocksAndTimers)
{
    constexpr int kThreads = 4;
    std::vector<std::thread> workers;
    workers.reserve(kThreads);
    std::atomic<int> completed{0};

    for (int i = 0; i < kThreads; ++i)
    {
        workers.emplace_back([&completed]() {
            PeriodicTimer timer = PeriodicTimer::fromFrequency(250.0);
            MonotonicTimePoint prev = MonotonicTimePoint::now();
            for (int step = 0; step < 5; ++step)
            {
                const TickInfo info = timer.wait();
                EXPECT_GE(info.actual_wakeup, prev);
                prev = info.actual_wakeup;
                EXPECT_GT(RealtimeTimePoint::now().nanoseconds(), 0);
            }
            completed.fetch_add(1, std::memory_order_relaxed);
        });
    }

    for (auto& worker : workers)
    {
        worker.join();
    }
    EXPECT_EQ(completed.load(std::memory_order_relaxed), kThreads);
}

TEST(TimeDurationTest, SaturatingArithmeticOverflowAndUnderflow)
{
    constexpr std::int64_t kMax = std::numeric_limits<std::int64_t>::max();
    constexpr std::int64_t kMin = std::numeric_limits<std::int64_t>::min();

    EXPECT_EQ(Duration::max() + Duration::fromNanoseconds(1), Duration::max());
    EXPECT_EQ(Duration::min() + Duration::fromNanoseconds(-1), Duration::min());
    EXPECT_EQ(Duration::max() - Duration::fromNanoseconds(-1), Duration::max());
    EXPECT_EQ(Duration::min() - Duration::fromNanoseconds(1), Duration::min());

    EXPECT_EQ(Duration::fromNanoseconds(0) * 5, Duration::zero());
    EXPECT_EQ(Duration::fromNanoseconds(5) * 0, Duration::zero());
    EXPECT_EQ(Duration::fromNanoseconds(2) * (kMax / 2 + 1), Duration::max());
    EXPECT_EQ(Duration::fromNanoseconds(2) * (kMin / 2 - 1), Duration::min());
    EXPECT_EQ(Duration::fromNanoseconds(2) * -3, Duration::fromNanoseconds(-6));
    EXPECT_EQ(Duration::fromNanoseconds(-2) * (kMax / 2 + 1), Duration::min());
    EXPECT_EQ(Duration::fromNanoseconds(-2) * 3, Duration::fromNanoseconds(-6));
    EXPECT_EQ(Duration::fromNanoseconds(-2) * -3, Duration::fromNanoseconds(6));
    EXPECT_EQ(Duration::fromNanoseconds(-2) * (kMin / 2 - 1), Duration::max());
    EXPECT_EQ(Duration::fromNanoseconds(kMin) * -1, Duration::max());
}

} // namespace
