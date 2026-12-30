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

#ifndef CORE__RT_NODE_HPP
#define CORE__RT_NODE_HPP

// C++ standard library
#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string_view>

// POSIX headers
#include <sys/types.h>

// miniAWARCH library
#include "miniawarch/core/node.hpp"
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/thread.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief core runtime layer for node lifecycle, execution, and diagnostics
 */
namespace core {
    /***
     * @brief configuration options for a self-driven real-time `RTNode`
     */
    struct RTNodeOption {
        /***
         * @brief base `Node` options (optional logger, YAMLConfig, and local `LifecycleService`)
         */
        NodeOption node_option {};

        /***
         * @brief periodic execution interval (must be strictly positive)
         */
        osal::Duration period { osal::Duration::fromMilliseconds(10) };

        /***
         * @brief optional busy-spin tail before each deadline (`>= 0` and strictly less than
         *        `period`)
         */
        osal::Duration spin_tail {};

        /***
         * @brief Linux scheduling policy, priority, CPU affinity, stack size, and prefault options
         */
        osal::ThreadOption thread_option {};

        /***
         * @brief sample thread page-fault counters every N ticks (`0` skips per-tick
         *        `getrusage(RUSAGE_THREAD)` and captures the delta on stop unless reset with no
         *        subsequent tick)
         */
        std::uint64_t page_fault_sample_interval { 0ULL };
    };

    /***
     * @brief lock-free timing and page-fault telemetry snapshot for `RTNode`
     */
    struct RTNodeStats {
        /***
         * @brief total periodic cycles dispatched since initialization or `resetRTStats()`
         */
        std::uint64_t cycle_count { 0ULL };

        /***
         * @brief cumulative missed periodic slots since initialization or `resetRTStats()`
         */
        std::uint64_t overrun_count { 0ULL };

        /***
         * @brief maximum absolute periodic wakeup jitter in nanoseconds
         */
        std::int64_t max_jitter_ns { 0LL };

        /***
         * @brief maximum `step()` execution duration in nanoseconds
         */
        std::int64_t max_cycle_ns { 0LL };

        /***
         * @brief steady-state per-thread page-fault delta since start or `resetRTStats()`
         */
        osal::PageFaultStats page_faults {};

        /***
         * @brief compare two `RTNodeStats` snapshots for equality
         */
        [[nodiscard]] constexpr bool operator==(const RTNodeStats&) const noexcept = default;
    };

    /***
     * @brief self-driven real-time `Node` owning a dedicated `osal::Thread` and interruptible
     *        `CLOCK_MONOTONIC` periodic `timerfd` loop
     * @details reports `isSelfDriven() == true` so `Executor` manages it under
     *          `ExecMode::Supervised`. `initialize()` launches and prefaults the worker thread
     *          into an idle wait gate; `start()` enables phase-locked periodic `step()` dispatch;
     *          `stop()` and `fault()` wake the worker immediately and return it to the idle gate;
     *          `shutdown()` exits and joins the worker. Non-subclassed callback-driven `RTNode`
     *          instances safely stop and join the worker in `~RTNode()` without invoking user
     *          callbacks; derived subclasses overriding `tick()` or virtual lifecycle hooks must
     *          call `stop()` or `shutdown()` before derived destruction tears down members.
     */
    class RTNode: public Node {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<RTNode>;

        /***
         * @brief construct a self-driven real-time node with validated timing and thread options
         * @param name hierarchical node name
         * @param opt base node, periodic timing, spin-tail, and `osal::ThreadOption` settings
         * @throw std::invalid_argument invalid name, non-positive `period`, negative or
         *                              `>= period` `spin_tail`, or invalid `thread_option`
         * @throw std::system_error lifecycle service bind or `eventfd` creation failure
         */
        explicit RTNode(std::string_view name, RTNodeOption opt = {});

        /***
         * @brief construct a callback-driven self-driven real-time node
         * @param name hierarchical node name
         * @param callbacks lifecycle transition callbacks delegated by default virtual hooks
         * @param on_tick optional per-cycle callback invoked by default `tick()`
         * @param opt base node, periodic timing, spin-tail, and `osal::ThreadOption` settings
         * @throw std::invalid_argument invalid name, timing, or thread options
         * @throw std::system_error lifecycle service bind or `eventfd` creation failure
         */
        RTNode(
            std::string_view name,
            Lifecycle::Callbacks callbacks,
            TickCallback on_tick = {},
            RTNodeOption opt = {}
        );

        /***
         * @brief wake and join the worker thread without invoking user virtual callbacks
         */
        inline ~RTNode() noexcept override;

        RTNode(const RTNode&) = delete;
        RTNode& operator=(const RTNode&) = delete;
        RTNode(RTNode&&) = delete;
        RTNode& operator=(RTNode&&) = delete;

        /***
         * @brief always returns `true` to indicate self-driven thread execution
         */
        [[nodiscard]] inline bool isSelfDriven() const noexcept final;

        /***
         * @brief get configured periodic dispatch interval
         */
        [[nodiscard]] osal::Duration getPeriod() const noexcept;

        /***
         * @brief get configured busy-spin tail duration
         */
        [[nodiscard]] osal::Duration getSpinTail() const noexcept;

        /***
         * @brief get Linux TID of the active worker thread, or `0` when not launched
         */
        [[nodiscard]] pid_t getWorkerTID() const noexcept;

        /***
         * @brief read a lock-free telemetry snapshot of the periodic worker loop
         */
        [[nodiscard]] RTNodeStats getRTStats() const noexcept;

        /***
         * @brief reset periodic cycle, overrun, jitter, duration, and page-fault counters
         */
        void resetRTStats() noexcept;

    protected:
        inline bool onBeforeInit() override;
        inline void onInitRollback() noexcept override;
        inline void onBeforeStop() override;
        inline void onBeforeError(LifecycleState prev_state) override;
        inline void onBeforeShutdown() override;
        inline void onAfterShutdown() noexcept override;
        inline void onAfterTransition(const TransitionResult& result) override;

    private:
        static void validateOption(const RTNodeOption& opt);
        void pauseWorker() noexcept;
        void stopWorkerThread() noexcept;
        void runWorkerLoop() noexcept;

        static_assert(
            std::atomic<bool>::is_always_lock_free
                && std::atomic<std::uint64_t>::is_always_lock_free
                && std::atomic<std::int64_t>::is_always_lock_free
                && std::atomic<pid_t>::is_always_lock_free,
            "RTNode control and telemetry atomics must be lock-free"
        );

        RTNodeOption option_ {};
        std::mutex worker_join_mtx_ {};
        osal::Event wake_event_ { osal::EventMode::Nonblock, 0U };
        details::scoped_timer_fd_t timer_fd_ {};
        osal::Thread worker_thread_ {};

        alignas(utils::kCacheLineSize) std::atomic<bool> run_enabled_ { false };
        std::atomic<bool> exit_requested_ { false };
        std::atomic<pid_t> worker_tid_ { 0 };
        details::rt_loop_telemetry_t telemetry_ {};
    };

} // namespace core

using core::RTNode;
using core::RTNodeOption;
using core::RTNodeStats;
} // namespace mar

#include "miniawarch/impl/core/rt_node_impl.hpp"

#endif //! CORE__RT_NODE_HPP
