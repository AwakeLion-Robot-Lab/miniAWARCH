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

#ifndef OSAL__TIME_HPP
#define OSAL__TIME_HPP

// C++ standard library
#include <chrono>
#include <compare>
#include <cstdint>

// POSIX headers
#include <time.h>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief operating system abstraction layer for portable runtime primitives
 */
namespace osal {

    /***
     * @brief signed 64-bit nanosecond time interval value type
     * @details trivially copyable and constexpr-friendly; arithmetic saturates at int64_t bounds
     */
    class Duration {
    public:
        /***
         * @brief construct zero-length duration
         */
        constexpr Duration() noexcept = default;

        /***
         * @brief construct duration from raw signed nanoseconds
         * @param nanoseconds interval length in nanoseconds
         */
        constexpr explicit Duration(std::int64_t nanoseconds) noexcept;

        /***
         * @brief construct duration from any std::chrono::duration
         * @param value chrono duration truncated toward zero to nanoseconds
         */
        template<typename Rep, typename Period>
        constexpr Duration(std::chrono::duration<Rep, Period> value) noexcept;

        /***
         * @brief zero duration (0 ns)
         */
        [[nodiscard]] static constexpr Duration zero() noexcept;

        /***
         * @brief minimum representable duration (INT64_MIN ns)
         */
        [[nodiscard]] static constexpr Duration min() noexcept;

        /***
         * @brief maximum representable duration (INT64_MAX ns)
         */
        [[nodiscard]] static constexpr Duration max() noexcept;

        /***
         * @brief create duration from integer nanoseconds
         */
        [[nodiscard]] static constexpr Duration fromNanoseconds(std::int64_t ns) noexcept;

        /***
         * @brief create duration from integer microseconds with saturation
         */
        [[nodiscard]] static constexpr Duration fromMicroseconds(std::int64_t us) noexcept;

        /***
         * @brief create duration from integer milliseconds with saturation
         */
        [[nodiscard]] static constexpr Duration fromMilliseconds(std::int64_t ms) noexcept;

        /***
         * @brief create duration from integer seconds with saturation
         */
        [[nodiscard]] static constexpr Duration fromSeconds(std::int64_t s) noexcept;

        /***
         * @brief convert finite floating-point seconds to Duration
         * @throw std::invalid_argument if seconds is non-finite or overflows int64_t nanoseconds
         */
        [[nodiscard]] static Duration fromSecondsDouble(double seconds);

        /***
         * @brief convert positive finite frequency in Hz to cycle period
         * @throw std::invalid_argument if hz is non-finite, <= 0, or period cannot be represented
         */
        [[nodiscard]] static Duration fromFrequency(double hz);

        /***
         * @brief create duration from POSIX timespec with saturation
         */
        [[nodiscard]] static constexpr Duration fromTimespec(const struct timespec& ts) noexcept;

        /***
         * @brief get exact signed nanosecond count
         */
        [[nodiscard]] constexpr std::int64_t nanoseconds() const noexcept;

        /***
         * @brief convert interval to double-precision microseconds
         */
        [[nodiscard]] constexpr double microseconds() const noexcept;

        /***
         * @brief convert interval to double-precision milliseconds
         */
        [[nodiscard]] constexpr double milliseconds() const noexcept;

        /***
         * @brief convert interval to double-precision seconds
         */
        [[nodiscard]] constexpr double seconds() const noexcept;

        /***
         * @brief convert interval to std::chrono::nanoseconds
         */
        [[nodiscard]] constexpr std::chrono::nanoseconds toChrono() const noexcept;

        /***
         * @brief convert interval to normalized POSIX timespec (tv_nsec in [0, 999'999'999])
         */
        [[nodiscard]] constexpr struct timespec toTimespec() const noexcept;

        /***
         * @brief negate duration, saturating INT64_MIN to INT64_MAX
         */
        [[nodiscard]] constexpr Duration operator-() const noexcept;

        /***
         * @brief add rhs in place with saturation
         */
        constexpr Duration& operator+=(Duration rhs) noexcept;

        /***
         * @brief subtract rhs in place with saturation
         */
        constexpr Duration& operator-=(Duration rhs) noexcept;

        /***
         * @brief scale duration in place with saturation
         */
        constexpr Duration& operator*=(std::int64_t scale) noexcept;

        /***
         * @brief compare two durations for equality
         */
        [[nodiscard]] constexpr bool operator==(const Duration&) const noexcept = default;

        /***
         * @brief three-way compare two durations
         */
        [[nodiscard]] constexpr std::strong_ordering operator<=>(
            const Duration&
        ) const noexcept = default;

    private:
        /***
         * @brief signed nanosecond count
         */
        std::int64_t ns_ { 0 };
    };

    /***
     * @brief add two durations with saturation
     */
    [[nodiscard]] constexpr Duration operator+(Duration lhs, Duration rhs) noexcept;

    /***
     * @brief subtract two durations with saturation
     */
    [[nodiscard]] constexpr Duration operator-(Duration lhs, Duration rhs) noexcept;

    /***
     * @brief multiply duration by integer factor with saturation
     */
    [[nodiscard]] constexpr Duration operator*(Duration lhs, std::int64_t scale) noexcept;

    /***
     * @brief multiply integer factor by duration with saturation
     */
    [[nodiscard]] constexpr Duration operator*(std::int64_t scale, Duration rhs) noexcept;

    /***
     * @brief non-virtual CRTP base for clock-domain-isolated 64-bit nanosecond time points
     * @tparam Derived concrete time point domain type
     */
    template<typename Derived>
    class BaseTimePoint {
    public:
        /***
         * @brief clock epoch time point (0 ns)
         */
        [[nodiscard]] static constexpr Derived epoch() noexcept;

        /***
         * @brief minimum representable time point (INT64_MIN ns)
         */
        [[nodiscard]] static constexpr Derived min() noexcept;

        /***
         * @brief maximum representable time point (INT64_MAX ns)
         */
        [[nodiscard]] static constexpr Derived max() noexcept;

        /***
         * @brief create time point from nanoseconds since clock epoch
         */
        [[nodiscard]] static constexpr Derived fromNanoseconds(std::int64_t ns) noexcept;

        /***
         * @brief create time point from POSIX timespec with saturation
         */
        [[nodiscard]] static constexpr Derived fromTimespec(const struct timespec& ts) noexcept;

        /***
         * @brief get exact nanoseconds since clock epoch
         */
        [[nodiscard]] constexpr std::int64_t nanoseconds() const noexcept;

        /***
         * @brief convert timestamp since epoch to double-precision microseconds
         */
        [[nodiscard]] constexpr double microseconds() const noexcept;

        /***
         * @brief convert timestamp since epoch to double-precision milliseconds
         */
        [[nodiscard]] constexpr double milliseconds() const noexcept;

        /***
         * @brief convert timestamp since epoch to double-precision seconds
         */
        [[nodiscard]] constexpr double seconds() const noexcept;

        /***
         * @brief get elapsed Duration since clock epoch
         */
        [[nodiscard]] constexpr Duration sinceEpoch() const noexcept;

        /***
         * @brief convert timestamp to normalized POSIX timespec
         */
        [[nodiscard]] constexpr struct timespec toTimespec() const noexcept;

        /***
         * @brief advance time point in place by rhs with saturation
         */
        constexpr Derived& operator+=(Duration rhs) noexcept;

        /***
         * @brief shift time point backward in place by rhs with saturation
         */
        constexpr Derived& operator-=(Duration rhs) noexcept;

    protected:
        /***
         * @brief construct epoch time point (0 ns)
         */
        constexpr BaseTimePoint() noexcept = default;

        /***
         * @brief construct time point from raw nanoseconds since epoch
         */
        constexpr explicit BaseTimePoint(std::int64_t nanoseconds) noexcept;

        /***
         * @brief signed nanoseconds since clock epoch
         */
        std::int64_t ns_ { 0 };
    };

    /***
     * @brief compute signed Duration between two time points of the same clock domain
     */
    template<typename Derived>
    [[nodiscard]] constexpr Duration operator-(
        const BaseTimePoint<Derived>& lhs,
        const BaseTimePoint<Derived>& rhs
    ) noexcept;

    /***
     * @brief shift a time point forward by a Duration
     */
    template<typename Derived>
    [[nodiscard]] constexpr Derived operator+(
        const BaseTimePoint<Derived>& lhs,
        Duration rhs
    ) noexcept;

    /***
     * @brief shift a time point forward by a Duration (commutative form)
     */
    template<typename Derived>
    [[nodiscard]] constexpr Derived operator+(
        Duration lhs,
        const BaseTimePoint<Derived>& rhs
    ) noexcept;

    /***
     * @brief shift a time point backward by a Duration
     */
    template<typename Derived>
    [[nodiscard]] constexpr Derived operator-(
        const BaseTimePoint<Derived>& lhs,
        Duration rhs
    ) noexcept;

    /***
     * @brief compare two time points of the same clock domain for equality
     */
    template<typename Derived>
    [[nodiscard]] constexpr bool operator==(
        const BaseTimePoint<Derived>& lhs,
        const BaseTimePoint<Derived>& rhs
    ) noexcept;

    /***
     * @brief three-way compare two time points of the same clock domain
     */
    template<typename Derived>
    [[nodiscard]] constexpr std::strong_ordering operator<=>(
        const BaseTimePoint<Derived>& lhs,
        const BaseTimePoint<Derived>& rhs
    ) noexcept;

    /***
     * @brief steady time point backed by POSIX CLOCK_MONOTONIC
     */
    class MonotonicTimePoint final: public BaseTimePoint<MonotonicTimePoint> {
    public:
        /***
         * @brief construct epoch monotonic time point (0 ns)
         */
        constexpr MonotonicTimePoint() noexcept = default;

        /***
         * @brief construct monotonic time point from nanoseconds since clock epoch
         */
        constexpr explicit MonotonicTimePoint(std::int64_t nanoseconds) noexcept;

        /***
         * @brief read current CLOCK_MONOTONIC timestamp
         */
        [[nodiscard]] static MonotonicTimePoint now() noexcept;
    };

    /***
     * @brief wall-clock time point backed by POSIX CLOCK_REALTIME
     */
    class RealtimeTimePoint final: public BaseTimePoint<RealtimeTimePoint> {
    public:
        /***
         * @brief construct Unix epoch wall-clock time point (0 ns)
         */
        constexpr RealtimeTimePoint() noexcept = default;

        /***
         * @brief construct wall-clock time point from nanoseconds since Unix epoch
         */
        constexpr explicit RealtimeTimePoint(std::int64_t nanoseconds) noexcept;

        /***
         * @brief read current CLOCK_REALTIME timestamp
         */
        [[nodiscard]] static RealtimeTimePoint now() noexcept;
    };

    /***
     * @brief sleep until an absolute CLOCK_MONOTONIC time point, retrying on EINTR
     */
    void sleepUntil(MonotonicTimePoint target) noexcept;

    /***
     * @brief sleep for a relative duration on CLOCK_MONOTONIC
     */
    void sleepFor(Duration duration) noexcept;

    /***
     * @brief busy-wait with architecture pause hints until target is reached
     */
    void spinUntil(MonotonicTimePoint target) noexcept;

    /***
     * @brief timing observation returned by PeriodicTimer::wait()
     */
    struct TickInfo {
        /***
         * @brief scheduled phase-grid wakeup timestamp for this cycle
         */
        MonotonicTimePoint expected_wakeup {};

        /***
         * @brief actual monotonic timestamp when wait() returned
         */
        MonotonicTimePoint actual_wakeup {};

        /***
         * @brief elapsed duration since the previous cycle's actual_wakeup
         */
        Duration dt {};

        /***
         * @brief number of missed phase-grid deadlines skipped in this wait() call (0 on time)
         */
        std::uint64_t missed_ticks { 0 };

        /***
         * @brief scheduling deviation (actual_wakeup - expected_wakeup)
         */
        [[nodiscard]] constexpr Duration jitter() const noexcept;

        /***
         * @brief check whether at least one cycle deadline was missed
         */
        [[nodiscard]] constexpr bool overrun() const noexcept;
    };

    /***
     * @brief drift-free phase-locked periodic timer using skip-missed overrun recovery
     */
    class PeriodicTimer {
    public:
        /***
         * @brief construct periodic timer anchored to the current monotonic time
         * @param period strictly positive cycle period
         * @throw std::invalid_argument if period <= 0
         */
        explicit PeriodicTimer(Duration period);

        /***
         * @brief construct periodic timer from a positive finite frequency in Hz
         * @throw std::invalid_argument if hz is non-finite, <= 0, or period cannot be represented
         */
        [[nodiscard]] static PeriodicTimer fromFrequency(double hz);

        /***
         * @brief disable copy construction and copy assignment
         */
        PeriodicTimer(const PeriodicTimer&) = delete;
        PeriodicTimer& operator=(const PeriodicTimer&) = delete;

        /***
         * @brief transfer timer phase state and counters by move
         */
        PeriodicTimer(PeriodicTimer&&) noexcept = default;
        PeriodicTimer& operator=(PeriodicTimer&&) noexcept = default;

        /***
         * @brief wait until the next phase grid slot or skip missed slots on overrun
         * @return timing observation for this cycle
         */
        [[nodiscard]] TickInfo wait() noexcept;

        /***
         * @brief re-anchor the phase grid to the current monotonic time
         */
        void reset() noexcept;

        /***
         * @brief get configured cycle period
         */
        [[nodiscard]] Duration period() const noexcept;

        /***
         * @brief get cumulative completed wait() calls
         */
        [[nodiscard]] std::uint64_t tickCount() const noexcept;

        /***
         * @brief get cumulative missed cycle deadlines across all wait() calls
         */
        [[nodiscard]] std::uint64_t missedTickCount() const noexcept;

        /***
         * @brief get next scheduled phase-grid wakeup timestamp
         */
        [[nodiscard]] MonotonicTimePoint nextWakeup() const noexcept;

    private:
        /***
         * @brief configured positive cycle period
         */
        Duration period_ {};

        /***
         * @brief actual wakeup timestamp of the previous cycle (or initial anchor)
         */
        MonotonicTimePoint last_wakeup_ {};

        /***
         * @brief scheduled phase-grid wakeup timestamp for the upcoming wait()
         */
        MonotonicTimePoint next_wakeup_ {};

        /***
         * @brief total number of completed wait() calls
         */
        std::uint64_t tick_count_ { 0 };

        /***
         * @brief total number of skipped deadlines across overruns
         */
        std::uint64_t missed_tick_count_ { 0 };
    };

    /***
     * @brief lightweight monotonic interval timer for execution profiling
     */
    class Stopwatch {
    public:
        /***
         * @brief construct and immediately start the stopwatch at current monotonic time
         */
        Stopwatch() noexcept;

        /***
         * @brief reset start timestamp to current monotonic time
         */
        void reset() noexcept;

        /***
         * @brief get elapsed duration since construction or last reset()/lap()
         */
        [[nodiscard]] Duration elapsed() const noexcept;

        /***
         * @brief return elapsed duration and restart from the same clock reading
         */
        [[nodiscard]] Duration lap() noexcept;

    private:
        /***
         * @brief monotonic timestamp captured at start or last reset()/lap()
         */
        MonotonicTimePoint start_ {};
    };

} // namespace osal
} // namespace miniawarch

#include "miniawarch/impl/osal/time_impl.hpp"

#endif //! OSAL__TIME_HPP
