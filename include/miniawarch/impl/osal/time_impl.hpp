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

#ifndef IMPL__OSAL__TIME_IMPL_HPP
#define IMPL__OSAL__TIME_IMPL_HPP

// C++ standard library
#include <cerrno>
#include <chrono>
#include <cmath>
#include <compare>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <type_traits>

// POSIX headers
#include <time.h>

// miniAWARCH library
#include "miniawarch/osal/time.hpp"

namespace mar {
namespace osal {
    namespace details {
        inline constexpr std::int64_t kNsPerUs = 1'000LL;
        inline constexpr std::int64_t kNsPerMs = 1'000'000LL;
        inline constexpr std::int64_t kNsPerSec = 1'000'000'000LL;
        inline constexpr std::int64_t kInt64Max = INT64_MAX;
        inline constexpr std::int64_t kInt64Min = INT64_MIN;

        inline constexpr std::int64_t saturatingAdd(std::int64_t lhs, std::int64_t rhs) noexcept
        {
            if (rhs > 0 && lhs > kInt64Max - rhs)
            {
                return kInt64Max;
            }
            if (rhs < 0 && lhs < kInt64Min - rhs)
            {
                return kInt64Min;
            }
            return lhs + rhs;
        }

        inline constexpr std::int64_t saturatingSub(std::int64_t lhs, std::int64_t rhs) noexcept
        {
            if (rhs < 0 && lhs > kInt64Max + rhs)
            {
                return kInt64Max;
            }
            if (rhs > 0 && lhs < kInt64Min + rhs)
            {
                return kInt64Min;
            }
            return lhs - rhs;
        }

        inline constexpr std::int64_t saturatingMul(std::int64_t lhs, std::int64_t rhs) noexcept
        {
            if (lhs == 0 || rhs == 0)
            {
                return 0;
            }
            if (lhs > 0)
            {
                if (rhs > 0)
                {
                    return (lhs > kInt64Max / rhs) ? kInt64Max : (lhs * rhs);
                }
                return (rhs < kInt64Min / lhs) ? kInt64Min : (lhs * rhs);
            }
            if (rhs > 0)
            {
                return (lhs < kInt64Min / rhs) ? kInt64Min : (lhs * rhs);
            }
            return (lhs < kInt64Max / rhs) ? kInt64Max : (lhs * rhs);
        }

        inline constexpr struct timespec nsToTimespec(std::int64_t ns) noexcept
        {
            std::int64_t sec = ns / kNsPerSec;
            std::int64_t rem = ns % kNsPerSec;
            /* POSIX requires tv_nsec in [0, 999'999'999] even for negative timestamps */
            if (rem < 0)
            {
                rem += kNsPerSec;
                --sec;
            }
            if constexpr (sizeof(time_t) < sizeof(std::int64_t))
            {
                constexpr std::int64_t kMaxSec =
                    static_cast<std::int64_t>(std::numeric_limits<time_t>::max());
                constexpr std::int64_t kMinSec =
                    static_cast<std::int64_t>(std::numeric_limits<time_t>::min());
                if (sec > kMaxSec)
                {
                    sec = kMaxSec;
                    rem = kNsPerSec - 1;
                }
                else if (sec < kMinSec)
                {
                    sec = kMinSec;
                    rem = 0;
                }
            }
            return timespec {
                static_cast<time_t>(sec),
                static_cast<long>(rem),
            };
        }

        inline constexpr std::int64_t timespecToNs(const struct timespec& ts) noexcept
        {
            if (ts.tv_sec < 0 && ts.tv_nsec > 0 && ts.tv_nsec < kNsPerSec)
            {
                /* Shift negative tv_sec toward zero before multiplying so INT64_MIN round-trips */
                const std::int64_t sec_ns =
                    saturatingMul(static_cast<std::int64_t>(ts.tv_sec) + 1, kNsPerSec);
                return saturatingAdd(sec_ns, static_cast<std::int64_t>(ts.tv_nsec) - kNsPerSec);
            }
            const std::int64_t sec_ns =
                saturatingMul(static_cast<std::int64_t>(ts.tv_sec), kNsPerSec);
            return saturatingAdd(sec_ns, static_cast<std::int64_t>(ts.tv_nsec));
        }

        inline void sleepUntilAbsolute(MonotonicTimePoint target) noexcept
        {
            const struct timespec ts = target.toTimespec();
            while (::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) == EINTR)
            {}
        }

        inline std::int64_t clockNowNs(clockid_t clock_id) noexcept
        {
            struct timespec ts { 0, 0 };
            ::clock_gettime(clock_id, &ts);
            return timespecToNs(ts);
        }

        inline void cpuRelax() noexcept
        {
#if defined(__aarch64__) || defined(__arm__)
            __asm__ __volatile__("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#endif
        }
    } // namespace details

    inline constexpr Duration::Duration(std::int64_t nanoseconds) noexcept: ns_(nanoseconds) {}

    template<typename Rep, typename Period>
    inline constexpr Duration::Duration(std::chrono::duration<Rep, Period> value) noexcept:
        ns_(std::chrono::duration_cast<std::chrono::nanoseconds>(value).count())
    {}

    inline constexpr Duration Duration::zero() noexcept
    {
        return Duration(0);
    }

    inline constexpr Duration Duration::min() noexcept
    {
        return Duration(details::kInt64Min);
    }

    inline constexpr Duration Duration::max() noexcept
    {
        return Duration(details::kInt64Max);
    }

    inline constexpr Duration Duration::fromNanoseconds(std::int64_t ns) noexcept
    {
        return Duration(ns);
    }

    inline constexpr Duration Duration::fromMicroseconds(std::int64_t us) noexcept
    {
        return Duration(details::saturatingMul(us, details::kNsPerUs));
    }

    inline constexpr Duration Duration::fromMilliseconds(std::int64_t ms) noexcept
    {
        return Duration(details::saturatingMul(ms, details::kNsPerMs));
    }

    inline constexpr Duration Duration::fromSeconds(std::int64_t s) noexcept
    {
        return Duration(details::saturatingMul(s, details::kNsPerSec));
    }

    inline Duration Duration::fromSecondsDouble(double seconds)
    {
        if (!std::isfinite(seconds))
        {
            throw std::invalid_argument("Duration::fromSecondsDouble requires a finite value");
        }

        /* 2^63 - 1024 is the largest int64_t exactly representable in IEEE-754 double */
        constexpr double kMaxExactNs = 9223372036854774784.0;
        constexpr double kMinExactNs = -9223372036854775808.0;
        const double ns = seconds * static_cast<double>(details::kNsPerSec);
        if (ns > kMaxExactNs || ns < kMinExactNs)
        {
            throw std::invalid_argument(
                "Duration::fromSecondsDouble overflows int64_t nanoseconds"
            );
        }
        return Duration(static_cast<std::int64_t>(std::llround(ns)));
    }

    inline Duration Duration::fromFrequency(double hz)
    {
        if (!std::isfinite(hz) || hz <= 0.0)
        {
            throw std::invalid_argument("Duration::fromFrequency requires a positive finite Hz");
        }

        const Duration period = fromSecondsDouble(1.0 / hz);
        if (period <= Duration::zero())
        {
            throw std::invalid_argument("Duration::fromFrequency period underflows 1 ns");
        }
        return period;
    }

    inline constexpr Duration Duration::fromTimespec(const struct timespec& ts) noexcept
    {
        return Duration(details::timespecToNs(ts));
    }

    inline constexpr std::int64_t Duration::nanoseconds() const noexcept
    {
        return ns_;
    }

    inline constexpr double Duration::microseconds() const noexcept
    {
        return static_cast<double>(ns_) / static_cast<double>(details::kNsPerUs);
    }

    inline constexpr double Duration::milliseconds() const noexcept
    {
        return static_cast<double>(ns_) / static_cast<double>(details::kNsPerMs);
    }

    inline constexpr double Duration::seconds() const noexcept
    {
        return static_cast<double>(ns_) / static_cast<double>(details::kNsPerSec);
    }

    inline constexpr std::chrono::nanoseconds Duration::toChrono() const noexcept
    {
        return std::chrono::nanoseconds(ns_);
    }

    inline constexpr struct timespec Duration::toTimespec() const noexcept
    {
        return details::nsToTimespec(ns_);
    }

    inline constexpr Duration Duration::operator-() const noexcept
    {
        if (ns_ == details::kInt64Min)
        {
            return Duration::max();
        }
        return Duration(-ns_);
    }

    inline constexpr Duration& Duration::operator+=(Duration rhs) noexcept
    {
        ns_ = details::saturatingAdd(ns_, rhs.ns_);
        return *this;
    }

    inline constexpr Duration& Duration::operator-=(Duration rhs) noexcept
    {
        ns_ = details::saturatingSub(ns_, rhs.ns_);
        return *this;
    }

    inline constexpr Duration& Duration::operator*=(std::int64_t scale) noexcept
    {
        ns_ = details::saturatingMul(ns_, scale);
        return *this;
    }

    inline constexpr Duration operator+(Duration lhs, Duration rhs) noexcept
    {
        lhs += rhs;
        return lhs;
    }

    inline constexpr Duration operator-(Duration lhs, Duration rhs) noexcept
    {
        lhs -= rhs;
        return lhs;
    }

    inline constexpr Duration operator*(Duration lhs, std::int64_t scale) noexcept
    {
        lhs *= scale;
        return lhs;
    }

    inline constexpr Duration operator*(std::int64_t scale, Duration rhs) noexcept
    {
        rhs *= scale;
        return rhs;
    }

    template<typename Derived>
    inline constexpr BaseTimePoint<Derived>::BaseTimePoint(std::int64_t nanoseconds) noexcept:
        ns_(nanoseconds)
    {}

    template<typename Derived>
    inline constexpr Derived BaseTimePoint<Derived>::epoch() noexcept
    {
        return Derived(0);
    }

    template<typename Derived>
    inline constexpr Derived BaseTimePoint<Derived>::min() noexcept
    {
        return Derived(details::kInt64Min);
    }

    template<typename Derived>
    inline constexpr Derived BaseTimePoint<Derived>::max() noexcept
    {
        return Derived(details::kInt64Max);
    }

    template<typename Derived>
    inline constexpr Derived BaseTimePoint<Derived>::fromNanoseconds(std::int64_t ns) noexcept
    {
        return Derived(ns);
    }

    template<typename Derived>
    inline constexpr Derived BaseTimePoint<Derived>::fromTimespec(
        const struct timespec& ts
    ) noexcept
    {
        return Derived(details::timespecToNs(ts));
    }

    template<typename Derived>
    inline constexpr std::int64_t BaseTimePoint<Derived>::nanoseconds() const noexcept
    {
        return ns_;
    }

    template<typename Derived>
    inline constexpr Duration BaseTimePoint<Derived>::sinceEpoch() const noexcept
    {
        return Duration::fromNanoseconds(ns_);
    }

    template<typename Derived>
    inline constexpr struct timespec BaseTimePoint<Derived>::toTimespec() const noexcept
    {
        return sinceEpoch().toTimespec();
    }

    template<typename Derived>
    inline constexpr Derived& BaseTimePoint<Derived>::operator+=(Duration rhs) noexcept
    {
        ns_ = details::saturatingAdd(ns_, rhs.nanoseconds());
        return static_cast<Derived&>(*this);
    }

    template<typename Derived>
    inline constexpr Derived& BaseTimePoint<Derived>::operator-=(Duration rhs) noexcept
    {
        ns_ = details::saturatingSub(ns_, rhs.nanoseconds());
        return static_cast<Derived&>(*this);
    }

    template<typename Derived>
    inline constexpr Duration
    operator-(const BaseTimePoint<Derived>& lhs, const BaseTimePoint<Derived>& rhs) noexcept
    {
        return Duration::fromNanoseconds(
            details::saturatingSub(lhs.nanoseconds(), rhs.nanoseconds())
        );
    }

    template<typename Derived>
    inline constexpr Derived operator+(const BaseTimePoint<Derived>& lhs, Duration rhs) noexcept
    {
        return Derived::fromNanoseconds(
            details::saturatingAdd(lhs.nanoseconds(), rhs.nanoseconds())
        );
    }

    template<typename Derived>
    inline constexpr Derived operator+(Duration lhs, const BaseTimePoint<Derived>& rhs) noexcept
    {
        return Derived::fromNanoseconds(
            details::saturatingAdd(lhs.nanoseconds(), rhs.nanoseconds())
        );
    }

    template<typename Derived>
    inline constexpr Derived operator-(const BaseTimePoint<Derived>& lhs, Duration rhs) noexcept
    {
        return Derived::fromNanoseconds(
            details::saturatingSub(lhs.nanoseconds(), rhs.nanoseconds())
        );
    }

    template<typename Derived>
    inline constexpr bool
    operator==(const BaseTimePoint<Derived>& lhs, const BaseTimePoint<Derived>& rhs) noexcept
    {
        return lhs.nanoseconds() == rhs.nanoseconds();
    }

    template<typename Derived>
    inline constexpr std::strong_ordering
    operator<=>(const BaseTimePoint<Derived>& lhs, const BaseTimePoint<Derived>& rhs) noexcept
    {
        return lhs.nanoseconds() <=> rhs.nanoseconds();
    }

    inline constexpr MonotonicTimePoint::MonotonicTimePoint(std::int64_t nanoseconds) noexcept:
        BaseTimePoint<MonotonicTimePoint>(nanoseconds)
    {}

    inline MonotonicTimePoint MonotonicTimePoint::now() noexcept
    {
        return MonotonicTimePoint(details::clockNowNs(CLOCK_MONOTONIC));
    }

    inline constexpr RealtimeTimePoint::RealtimeTimePoint(std::int64_t nanoseconds) noexcept:
        BaseTimePoint<RealtimeTimePoint>(nanoseconds)
    {}

    inline RealtimeTimePoint RealtimeTimePoint::now() noexcept
    {
        return RealtimeTimePoint(details::clockNowNs(CLOCK_REALTIME));
    }

    static_assert(sizeof(Duration) == sizeof(std::int64_t), "Duration must be 8 bytes");
    static_assert(std::is_trivially_copyable_v<Duration>, "Duration must be trivially copyable");
    static_assert(
        sizeof(MonotonicTimePoint) == sizeof(std::int64_t),
        "MonotonicTimePoint must be 8 bytes"
    );
    static_assert(
        std::is_trivially_copyable_v<MonotonicTimePoint>,
        "MonotonicTimePoint must be trivially copyable"
    );
    static_assert(
        sizeof(RealtimeTimePoint) == sizeof(std::int64_t),
        "RealtimeTimePoint must be 8 bytes"
    );
    static_assert(
        std::is_trivially_copyable_v<RealtimeTimePoint>,
        "RealtimeTimePoint must be trivially copyable"
    );

    inline void sleepUntil(MonotonicTimePoint target) noexcept
    {
        if (target <= MonotonicTimePoint::epoch() || target <= MonotonicTimePoint::now())
        {
            return;
        }
        details::sleepUntilAbsolute(target);
    }

    inline void sleepFor(Duration duration) noexcept
    {
        if (duration <= Duration::zero())
        {
            return;
        }
        sleepUntil(MonotonicTimePoint::now() + duration);
    }

    inline void spinUntil(MonotonicTimePoint target) noexcept
    {
        while (MonotonicTimePoint::now() < target)
        {
            details::cpuRelax();
        }
    }

    inline constexpr Duration TickInfo::jitter() const noexcept
    {
        return actual_wakeup - expected_wakeup;
    }

    inline constexpr bool TickInfo::overrun() const noexcept
    {
        return missed_ticks > 0;
    }

    static_assert(std::is_trivially_copyable_v<TickInfo>, "TickInfo must be trivially copyable");

    inline PeriodicTimer::PeriodicTimer(Duration period): period_(period)
    {
        if (period_ <= Duration::zero())
        {
            throw std::invalid_argument("PeriodicTimer period must be strictly positive");
        }
        last_wakeup_ = MonotonicTimePoint::now();
        next_wakeup_ = last_wakeup_ + period_;
    }

    inline PeriodicTimer PeriodicTimer::fromFrequency(double hz)
    {
        return PeriodicTimer(Duration::fromFrequency(hz));
    }

    inline TickInfo PeriodicTimer::wait() noexcept
    {
        const MonotonicTimePoint expected = next_wakeup_;
        const MonotonicTimePoint now = MonotonicTimePoint::now();
        MonotonicTimePoint actual = now;
        std::uint64_t missed = 0;

        if (now < expected)
        {
            details::sleepUntilAbsolute(expected);
            actual = MonotonicTimePoint::now();
            const std::int64_t late_ns = (actual - expected).nanoseconds();
            const std::int64_t period_ns = period_.nanoseconds();
            if (late_ns >= period_ns)
            {
                const std::int64_t skip = late_ns / period_ns;
                missed = static_cast<std::uint64_t>(skip);
                next_wakeup_ = expected
                    + Duration::fromNanoseconds(details::saturatingMul(skip + 1, period_ns));
            }
            else
            {
                next_wakeup_ = expected + period_;
            }
        }
        else if (now == expected) // GCOVR_EXCL_BR_LINE
        {
            next_wakeup_ = expected + period_; // GCOVR_EXCL_LINE
        }
        else
        {
            const std::int64_t late_ns = (now - expected).nanoseconds();
            const std::int64_t period_ns = period_.nanoseconds();
            const std::int64_t advance = (late_ns / period_ns) + 1;
            missed = static_cast<std::uint64_t>(advance);
            next_wakeup_ =
                expected + Duration::fromNanoseconds(details::saturatingMul(advance, period_ns));
        }

        const Duration dt = actual - last_wakeup_;
        last_wakeup_ = actual;
        ++tick_count_;
        missed_tick_count_ += missed;

        return TickInfo { expected, actual, dt, missed };
    }

    inline void PeriodicTimer::reset() noexcept
    {
        last_wakeup_ = MonotonicTimePoint::now();
        next_wakeup_ = last_wakeup_ + period_;
    }

    inline Duration PeriodicTimer::period() const noexcept
    {
        return period_;
    }

    inline std::uint64_t PeriodicTimer::tickCount() const noexcept
    {
        return tick_count_;
    }

    inline std::uint64_t PeriodicTimer::missedTickCount() const noexcept
    {
        return missed_tick_count_;
    }

    inline MonotonicTimePoint PeriodicTimer::nextWakeup() const noexcept
    {
        return next_wakeup_;
    }

    inline Stopwatch::Stopwatch() noexcept: start_(MonotonicTimePoint::now()) {}

    inline void Stopwatch::reset() noexcept
    {
        start_ = MonotonicTimePoint::now();
    }

    inline Duration Stopwatch::elapsed() const noexcept
    {
        return MonotonicTimePoint::now() - start_;
    }

    inline Duration Stopwatch::lap() noexcept
    {
        const MonotonicTimePoint now = MonotonicTimePoint::now();
        const Duration dt = now - start_;
        start_ = now;
        return dt;
    }

} // namespace osal
} // namespace mar

#endif //! IMPL__OSAL__TIME_IMPL_HPP
