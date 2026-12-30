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

#ifndef IMPL__CORE__RT_NODE_IMPL_HPP
#define IMPL__CORE__RT_NODE_IMPL_HPP

// C++ standard library
#include <cstdint>
#include <stdexcept>
#include <utility>

// miniAWARCH library
#include "miniawarch/core/rt_node.hpp"

namespace mar {
namespace core {
    inline void RTNode::validateOption(const RTNodeOption& opt)
    {
        if (opt.period <= osal::Duration::zero())
        {
            throw std::invalid_argument("RTNode: period must be strictly positive");
        }
        if (opt.spin_tail < osal::Duration::zero() || opt.spin_tail >= opt.period)
        {
            throw std::invalid_argument("RTNode: spin_tail must be in [0, period)");
        }
        opt.thread_option.validate();
    }

    inline RTNode::RTNode(std::string_view name, RTNodeOption opt):
        RTNode(name, Lifecycle::Callbacks {}, TickCallback {}, std::move(opt))
    {}

    inline RTNode::RTNode(
        std::string_view name,
        Lifecycle::Callbacks callbacks,
        TickCallback on_tick,
        RTNodeOption opt
    ):
        Node(name, std::move(callbacks), std::move(on_tick), std::move(opt.node_option)),
        option_(std::move(opt))
    {
        validateOption(option_);
    }

    inline RTNode::~RTNode() noexcept
    {
        stopWorkerThread();
    }

    inline bool RTNode::isSelfDriven() const noexcept
    {
        return true;
    }

    inline osal::Duration RTNode::getPeriod() const noexcept
    {
        return option_.period;
    }

    inline osal::Duration RTNode::getSpinTail() const noexcept
    {
        return option_.spin_tail;
    }

    inline pid_t RTNode::getWorkerTID() const noexcept
    {
        return worker_tid_.load(std::memory_order_acquire);
    }

    inline RTNodeStats RTNode::getRTStats() const noexcept
    {
        return telemetry_.snapshot<RTNodeStats>();
    }

    inline void RTNode::resetRTStats() noexcept
    {
        telemetry_.reset();
    }

    inline void RTNode::pauseWorker() noexcept
    {
        run_enabled_.store(false, std::memory_order_release);
        wake_event_.notify();
    }

    inline bool RTNode::onBeforeInit()
    {
        stopWorkerThread();

        std::lock_guard<std::mutex> lock(worker_join_mtx_);
        timer_fd_.createMonotonicOrThrow("RTNode");
        run_enabled_.store(false, std::memory_order_relaxed);
        exit_requested_.store(false, std::memory_order_relaxed);
        wake_event_.reset();

        struct timer_rollback_guard_t {
            details::scoped_timer_fd_t& timer;
            bool committed { false };

            ~timer_rollback_guard_t() noexcept
            {
                if (!committed)
                {
                    timer.reset(-1);
                }
            }
        } timer_guard { timer_fd_ };

        worker_thread_ = osal::Thread([this]() { runWorkerLoop(); }, option_.thread_option);
        worker_tid_.store(worker_thread_.getTID(), std::memory_order_release);
        timer_guard.committed = true;
        return true;
    }

    inline void RTNode::onInitRollback() noexcept
    {
        stopWorkerThread();
    }

    inline void RTNode::onBeforeStop()
    {
        pauseWorker();
    }

    inline void RTNode::onBeforeError(LifecycleState)
    {
        pauseWorker();
    }

    inline void RTNode::onBeforeShutdown()
    {
        stopWorkerThread();
    }

    inline void RTNode::onAfterShutdown() noexcept
    {
        stopWorkerThread();
    }

    inline void RTNode::onAfterTransition(const TransitionResult& result)
    {
        if (result.ok() && result.to == LifecycleState::Running)
        {
            run_enabled_.store(true, std::memory_order_release);
            wake_event_.notify();
        }
    }

    inline void RTNode::stopWorkerThread() noexcept
    {
        run_enabled_.store(false, std::memory_order_release);
        exit_requested_.store(true, std::memory_order_release);

        const pid_t wtid = worker_tid_.load(std::memory_order_acquire);
        if (wtid != 0 && osal::this_thread::getTID() == wtid)
        {
            wake_event_.notify();
            return;
        }

        std::lock_guard<std::mutex> lock(worker_join_mtx_);
        if (worker_thread_.joinable())
        {
            wake_event_.notify();
            worker_thread_.join();
        }
        worker_tid_.store(0, std::memory_order_release);
        timer_fd_.reset(-1);
    }

    inline void RTNode::runWorkerLoop() noexcept
    {
        {
            osal::WaitSet<2> wait_set;
            (void)wait_set.add(wake_event_, 0ULL);
            (void)wait_set.addFD(timer_fd_.fd, osal::EventMask::Readable, 1ULL);

            std::uint64_t local_reset_epoch =
                telemetry_.stats_reset_epoch.load(std::memory_order_acquire);
            std::uint64_t local_cycle_counter = 0ULL;
            osal::PageFaultStats baseline = osal::this_thread::getPageFaultsNum();
            const osal::Duration period = option_.period;
            const osal::Duration spin_tail = option_.spin_tail;

            auto shouldRun = [this]() noexcept -> bool {
                return run_enabled_.load(std::memory_order_acquire)
                    && !exit_requested_.load(std::memory_order_acquire);
            };

            while (!exit_requested_.load(std::memory_order_acquire))
            {
                if (!shouldRun())
                {
                    timer_fd_.disarm();
                    (void)wake_event_.wait();
                    continue;
                }

                baseline = osal::this_thread::getPageFaultsNum();
                osal::MonotonicTimePoint last_wakeup = osal::MonotonicTimePoint::now();
                osal::MonotonicTimePoint next_wakeup = last_wakeup + period;

                while (shouldRun())
                {
                    osal::TickInfo info {};
                    if (!details::waitNextPeriodicTick(
                            timer_fd_.fd,
                            wake_event_,
                            wait_set,
                            period,
                            spin_tail,
                            last_wakeup,
                            next_wakeup,
                            info,
                            shouldRun
                        ))
                    {
                        break;
                    }

                    const osal::MonotonicTimePoint cycle_start = osal::MonotonicTimePoint::now();
                    const bool stepped = step(info);
                    const std::int64_t raw_cycle =
                        (osal::MonotonicTimePoint::now() - cycle_start).nanoseconds();

                    if (!stepped)
                    {
                        break;
                    }

                    telemetry_.recordCycle(
                        info.missed_ticks,
                        details::absInt64(info.jitter().nanoseconds()),
                        raw_cycle > 0LL ? raw_cycle : 0LL,
                        option_.page_fault_sample_interval,
                        local_reset_epoch,
                        local_cycle_counter,
                        baseline
                    );
                }

                telemetry_.storeExitPageFaultDelta(local_reset_epoch, baseline);
            }
        }

        timer_fd_.reset(-1);
        worker_tid_.store(0, std::memory_order_release);
    }

} // namespace core
} // namespace mar

#endif //! IMPL__CORE__RT_NODE_IMPL_HPP
