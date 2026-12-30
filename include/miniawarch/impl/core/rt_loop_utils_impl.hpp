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

#ifndef IMPL__CORE__RT_LOOP_UTILS_IMPL_HPP
#define IMPL__CORE__RT_LOOP_UTILS_IMPL_HPP

// C++ standard library
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <limits>
#include <string>
#include <system_error>
#include <utility>

// POSIX headers
#include <sys/timerfd.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/thread.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"

namespace mar {
namespace core {
    namespace details {
        inline void updateAtomicMax(std::atomic<std::int64_t>& target, std::int64_t value) noexcept
        {
            std::int64_t observed = target.load(std::memory_order_relaxed);
            while (value > observed
                   && !target.compare_exchange_weak(
                       observed,
                       value,
                       std::memory_order_relaxed,
                       std::memory_order_relaxed
                   ))
            {}
        }

        [[nodiscard]] inline std::int64_t absInt64(std::int64_t value) noexcept
        {
            if (value >= 0LL)
            {
                return value;
            }
            if (value == std::numeric_limits<std::int64_t>::min())
            {
                return std::numeric_limits<std::int64_t>::max();
            }
            return -value;
        }

        struct scoped_timer_fd_t {
            int fd { -1 };

            scoped_timer_fd_t() noexcept = default;

            ~scoped_timer_fd_t() noexcept
            {
                reset(-1);
            }

            scoped_timer_fd_t(const scoped_timer_fd_t&) = delete;
            scoped_timer_fd_t& operator=(const scoped_timer_fd_t&) = delete;

            void reset(int next_fd = -1) noexcept
            {
                const int prev = std::exchange(fd, next_fd);
                if (prev >= 0)
                {
                    (void)::close(prev);
                }
            }

            void createMonotonicOrThrow(const char* owner)
            {
                const int tfd = ::timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
                if (tfd < 0)
                {
                    throw std::system_error(
                        errno,
                        std::generic_category(),
                        std::string(owner) + ": timerfd_create failed"
                    );
                }
                reset(tfd);
            }

            void disarm() noexcept
            {
                if (fd >= 0)
                {
                    const struct itimerspec zero {};
                    (void)::timerfd_settime(fd, 0, &zero, nullptr);
                }
            }
        };

        struct rt_loop_telemetry_t {
            alignas(utils::kCacheLineSize) std::atomic<std::uint64_t> cycle_count { 0ULL };
            std::atomic<std::uint64_t> overrun_count { 0ULL };
            std::atomic<std::int64_t> max_jitter_ns { 0LL };
            std::atomic<std::int64_t> max_cycle_ns { 0LL };
            std::atomic<std::int64_t> minor_faults { 0LL };
            std::atomic<std::int64_t> major_faults { 0LL };
            std::atomic<std::uint64_t> stats_reset_epoch { 0ULL };

            template<typename StatsT>
            [[nodiscard]] StatsT snapshot() const noexcept
            {
                return StatsT {
                    cycle_count.load(std::memory_order_relaxed),
                    overrun_count.load(std::memory_order_relaxed),
                    max_jitter_ns.load(std::memory_order_relaxed),
                    max_cycle_ns.load(std::memory_order_relaxed),
                    osal::PageFaultStats {
                        minor_faults.load(std::memory_order_relaxed),
                        major_faults.load(std::memory_order_relaxed),
                    },
                };
            }

            void reset() noexcept
            {
                cycle_count.store(0ULL, std::memory_order_relaxed);
                overrun_count.store(0ULL, std::memory_order_relaxed);
                max_jitter_ns.store(0LL, std::memory_order_relaxed);
                max_cycle_ns.store(0LL, std::memory_order_relaxed);
                minor_faults.store(0LL, std::memory_order_relaxed);
                major_faults.store(0LL, std::memory_order_relaxed);
                stats_reset_epoch.fetch_add(1ULL, std::memory_order_release);
            }

            void storePageFaultDelta(const osal::PageFaultStats& baseline) noexcept
            {
                const osal::PageFaultStats current = osal::this_thread::getPageFaultsNum();
                const std::int64_t minor_delta = current.minor_faults - baseline.minor_faults;
                const std::int64_t major_delta = current.major_faults - baseline.major_faults;
                minor_faults.store(
                    minor_delta > 0LL ? minor_delta : 0LL,
                    std::memory_order_relaxed
                );
                major_faults.store(
                    major_delta > 0LL ? major_delta : 0LL,
                    std::memory_order_relaxed
                );
            }

            void storeExitPageFaultDelta(
                std::uint64_t local_reset_epoch,
                const osal::PageFaultStats& baseline
            ) noexcept
            {
                if (stats_reset_epoch.load(std::memory_order_acquire) == local_reset_epoch)
                {
                    storePageFaultDelta(baseline);
                }
            }

            void recordCycle(
                std::uint64_t missed_ticks,
                std::int64_t jitter_ns,
                std::int64_t cycle_ns,
                std::uint64_t sample_interval,
                std::uint64_t& local_reset_epoch,
                std::uint64_t& local_cycle_counter,
                osal::PageFaultStats& baseline
            ) noexcept
            {
                const std::uint64_t epoch = stats_reset_epoch.load(std::memory_order_acquire);
                if (epoch != local_reset_epoch)
                {
                    local_reset_epoch = epoch;
                    local_cycle_counter = 0ULL;
                    baseline = osal::this_thread::getPageFaultsNum();
                }

                ++local_cycle_counter;
                cycle_count.fetch_add(1ULL, std::memory_order_relaxed);
                if (missed_ticks > 0ULL)
                {
                    overrun_count.fetch_add(missed_ticks, std::memory_order_relaxed);
                }
                if (jitter_ns > 0LL)
                {
                    updateAtomicMax(max_jitter_ns, jitter_ns);
                }
                if (cycle_ns > 0LL)
                {
                    updateAtomicMax(max_cycle_ns, cycle_ns);
                }

                if (sample_interval > 0ULL && (local_cycle_counter % sample_interval) == 0ULL)
                {
                    storePageFaultDelta(baseline);
                }
            }
        };

        template<typename ContinuePred>
        [[nodiscard]] inline bool waitNextPeriodicTick(
            int timer_fd,
            osal::Event& wake_event,
            osal::WaitSet<2>& wait_set,
            osal::Duration period,
            osal::Duration spin_tail,
            osal::MonotonicTimePoint& last_wakeup,
            osal::MonotonicTimePoint& next_wakeup,
            osal::TickInfo& out_info,
            ContinuePred&& should_continue
        ) noexcept
        {
            const osal::MonotonicTimePoint expected = next_wakeup;
            const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
            osal::MonotonicTimePoint actual = now;
            std::uint64_t missed = 0ULL;

            if (now < expected)
            {
                const osal::MonotonicTimePoint sleep_target =
                    spin_tail > osal::Duration::zero() ? (expected - spin_tail) : expected;

                if (now < sleep_target)
                {
                    struct itimerspec its {};
                    its.it_value = sleep_target.toTimespec();
                    (void)::timerfd_settime(timer_fd, TFD_TIMER_ABSTIME, &its, nullptr);

                    while (should_continue())
                    {
                        const osal::WaitResult wr = wait_set.wait();
                        if (!should_continue())
                        {
                            return false;
                        }
                        bool timer_fired = false;
                        if (wr.status == osal::WaitStatus::Ready)
                        {
                            for (const osal::ReadyEvent& ev : wr.events)
                            {
                                if (ev.tag == 0ULL)
                                {
                                    (void)wake_event.tryWait();
                                }
                                else if (ev.tag == 1ULL)
                                {
                                    std::uint64_t exp = 0ULL;
                                    const ssize_t drained = ::read(timer_fd, &exp, sizeof(exp));
                                    (void)drained;
                                    timer_fired = true;
                                }
                            }
                        }
                        if (timer_fired || osal::MonotonicTimePoint::now() >= sleep_target)
                        {
                            break;
                        }
                    }

                    if (!should_continue())
                    {
                        return false;
                    }
                }

                if (spin_tail > osal::Duration::zero())
                {
                    while (should_continue() && osal::MonotonicTimePoint::now() < expected)
                    {
                        osal::details::cpuRelax();
                    }
                    if (!should_continue())
                    {
                        return false;
                    }
                }

                actual = osal::MonotonicTimePoint::now();
                const std::int64_t late_ns = (actual - expected).nanoseconds();
                const std::int64_t period_ns = period.nanoseconds();
                if (late_ns >= period_ns)
                {
                    const std::int64_t skip = late_ns / period_ns;
                    missed = static_cast<std::uint64_t>(skip);
                    next_wakeup = expected + period * (skip + 1LL);
                }
                else
                {
                    next_wakeup = expected + period;
                }
            }
            else if (now == expected)
            {
                next_wakeup = expected + period;
            }
            else
            {
                const std::int64_t late_ns = (now - expected).nanoseconds();
                const std::int64_t period_ns = period.nanoseconds();
                const std::int64_t advance = (late_ns / period_ns) + 1LL;
                missed = static_cast<std::uint64_t>(advance);
                next_wakeup = expected + period * advance;
            }

            out_info = osal::TickInfo { expected, actual, actual - last_wakeup, missed };
            last_wakeup = actual;
            return true;
        }
    } // namespace details
} // namespace core
} // namespace mar

#endif //! IMPL__CORE__RT_LOOP_UTILS_IMPL_HPP
