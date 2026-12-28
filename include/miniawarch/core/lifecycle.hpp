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

#ifndef CORE__LIFECYCLE_HPP
#define CORE__LIFECYCLE_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <mutex>
#include <string>
#include <string_view>
#include <type_traits>

// miniAWARCH library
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
     * @brief five-state lifecycle model aligned with scheduler-style node states
     */
    enum class LifecycleState : std::uint8_t {
        /***
         * @brief initial state after object construction with no runtime resources initialized
         */
        Constructed = 0U,

        /***
         * @brief initialized and standby state whose real-time outputs remain quiescent
         */
        Ready = 1U,

        /***
         * @brief active running state executing periodic or event-driven work
         */
        Running = 2U,

        /***
         * @brief fault state entered on initialization failure, callback exception, or `fault()`
         */
        Faulted = 3U,

        /***
         * @brief terminal state after shutdown from which all subsequent transitions are rejected
         */
        Finished = 4U,
    };

    /***
     * @brief lifecycle transition verbs and orthogonal in-progress transition state (`trans_state`)
     */
    enum class LifecycleTransition : std::uint8_t {
        /***
         * @brief settled indicator denoting that no transition callback is currently executing
         */
        None = 0U,

        /***
         * @brief initialize resources from `Constructed` to `Ready`
         */
        Initialize = 1U,

        /***
         * @brief enable execution from `Ready` to `Running`
         */
        Start = 2U,

        /***
         * @brief halt execution from `Running` back to `Ready`
         */
        Stop = 3U,

        /***
         * @brief attempt recovery from `Faulted` back to `Ready` (if initialized) or `Constructed`
         */
        Recover = 4U,

        /***
         * @brief enter `Faulted` directly from `Constructed`, `Ready`, or `Running`
         */
        Fault = 5U,

        /***
         * @brief tear down resources and transition from any non-`Finished` state to `Finished`
         */
        Shutdown = 6U,
    };

    /***
     * @brief outcome reported by a lifecycle transition call
     */
    enum class TransitionStatus : std::uint8_t {
        /***
         * @brief transition completed cleanly and reached its normal target state
         */
        Succeeded = 0U,

        /***
         * @brief boolean callback (`on_start` or `on_recover`) returned `false` and kept the state
         */
        Rejected = 1U,

        /***
         * @brief transition entered `Faulted` or encountered a callback exception during teardown
         */
        Faulted = 2U,

        /***
         * @brief requested `(state, transition)` edge is not permitted
         */
        InvalidTransition = 3U,

        /***
         * @brief non-blocking `tryTransition()` could not acquire the transition lock
         */
        Busy = 4U,

        /***
         * @brief same-instance transition was invoked re-entrantly from inside a callback or observer
         */
        ReentrantCall = 5U,
    };

    /***
     * @brief fixed-layout, trivially copyable snapshot of lifecycle state for hot reads and IPC
     * @details satisfies `RawPODMessageCpt` with explicit zeroed padding bytes for deterministic
     *          wire transfer over shared memory or `SOCK_SEQPACKET` services
     */
    struct LifecycleSnapshot {
        /***
         * @brief current primary lifecycle state
         */
        LifecycleState state { LifecycleState::Constructed };

        /***
         * @brief currently executing transition verb, or `LifecycleTransition::None` when settled
         */
        LifecycleTransition trans_state { LifecycleTransition::None };

        /***
         * @brief `true` after `on_init` succeeds and until `Shutdown` settles to `Finished`
         */
        bool initialized { false };

        /***
         * @brief explicit zero-initialized padding reserved for deterministic wire layout
         */
        std::uint8_t reserved[5] {};

        /***
         * @brief monotonic state publication epoch (48-bit packed counter)
         */
        std::uint64_t epoch { 0ULL };

        /***
         * @brief check whether the node is actively running and not executing a transition
         * @return `true` when `state == LifecycleState::Running && trans_state == LifecycleTransition::None`
         */
        [[nodiscard]] constexpr bool isRunning() const noexcept
        {
            return state == LifecycleState::Running && trans_state == LifecycleTransition::None;
        }

        /***
         * @brief check whether a transition callback is currently in progress
         * @return `true` when `trans_state != LifecycleTransition::None`
         */
        [[nodiscard]] constexpr bool isTransitioning() const noexcept
        {
            return trans_state != LifecycleTransition::None;
        }

        /***
         * @brief check whether the snapshot represents `LifecycleState::Faulted`
         * @return `true` when `state == LifecycleState::Faulted`
         */
        [[nodiscard]] constexpr bool isFaulted() const noexcept
        {
            return state == LifecycleState::Faulted;
        }

        /***
         * @brief check whether the snapshot represents `LifecycleState::Finished`
         * @return `true` when `state == LifecycleState::Finished`
         */
        [[nodiscard]] constexpr bool isFinished() const noexcept
        {
            return state == LifecycleState::Finished;
        }

        /***
         * @brief compare semantic snapshot fields (ignoring reserved padding bytes)
         */
        [[nodiscard]] constexpr bool operator==(const LifecycleSnapshot& other) const noexcept
        {
            return state == other.state && trans_state == other.trans_state
                && initialized == other.initialized && epoch == other.epoch;
        }
    };

    static_assert(sizeof(bool) == 1U, "bool must occupy 1 byte for LifecycleSnapshot wire layout");
    static_assert(sizeof(LifecycleSnapshot) == 16U, "LifecycleSnapshot must occupy 16 bytes");
    static_assert(alignof(LifecycleSnapshot) == 8U, "LifecycleSnapshot must be 8-byte aligned");
    static_assert(offsetof(LifecycleSnapshot, state) == 0U);
    static_assert(offsetof(LifecycleSnapshot, trans_state) == 1U);
    static_assert(offsetof(LifecycleSnapshot, initialized) == 2U);
    static_assert(offsetof(LifecycleSnapshot, epoch) == 8U);
    static_assert(
        std::is_trivially_copyable_v<LifecycleSnapshot>
            && std::is_standard_layout_v<LifecycleSnapshot>
            && (alignof(LifecycleSnapshot) <= utils::kCacheLineSize),
        "LifecycleSnapshot must be a trivially copyable standard-layout POD payload"
    );

    /***
     * @brief check whether `transition` is permitted from `from`
     * @param from current lifecycle state
     * @param transition requested lifecycle transition
     * @return `true` when `(from, transition)` is a valid state-machine edge
     */
    [[nodiscard]] constexpr bool
    isValidTransition(LifecycleState from, LifecycleTransition transition) noexcept;

    /***
     * @brief format a `LifecycleState` value as an ASCII name
     * @param state lifecycle state enum value
     * @return static string view naming `state`, or `"Unknown"`
     */
    [[nodiscard]] constexpr std::string_view toString(LifecycleState state) noexcept;

    /***
     * @brief format a `LifecycleTransition` value as an ASCII name
     * @param transition lifecycle transition enum value
     * @return static string view naming `transition`, or `"Unknown"`
     */
    [[nodiscard]] constexpr std::string_view toString(LifecycleTransition transition) noexcept;

    /***
     * @brief format a `TransitionStatus` value as an ASCII name
     * @param status transition status enum value
     * @return static string view naming `status`, or `"Unknown"`
     */
    [[nodiscard]] constexpr std::string_view toString(TransitionStatus status) noexcept;

    /***
     * @brief structured outcome returned by every lifecycle transition call
     */
    struct TransitionResult {
        /***
         * @brief final disposition of the transition request
         */
        TransitionStatus status { TransitionStatus::InvalidTransition };

        /***
         * @brief state observed when the transition request began
         */
        LifecycleState from { LifecycleState::Constructed };

        /***
         * @brief settled state after the transition request completed
         */
        LifecycleState to { LifecycleState::Constructed };

        /***
         * @brief requested transition verb
         */
        LifecycleTransition transition { LifecycleTransition::None };

        /***
         * @brief initialization flag observed at completion
         */
        bool initialized { false };

        /***
         * @brief monotonic state publication epoch observed at completion
         */
        std::uint64_t epoch { 0ULL };

        /***
         * @brief exception captured from the primary transition callback, if any
         */
        std::exception_ptr exception {};

        /***
         * @brief exception captured from `on_error`, or from `on_shutdown` when `on_stop`
         *        already threw during `Shutdown`
         */
        std::exception_ptr error_exception {};

        /***
         * @brief check whether the transition completed with `TransitionStatus::Succeeded`
         * @return `true` when `status == TransitionStatus::Succeeded`
         */
        [[nodiscard]] constexpr bool ok() const noexcept
        {
            return status == TransitionStatus::Succeeded;
        }

        /***
         * @brief rethrow the first captured callback exception, if present
         * @details prioritizes `exception` over `error_exception` when both are populated
         */
        void rethrowIfException() const;
    };

    /***
     * @brief deterministic five-state lifecycle machine with single-word atomic snapshot reads
     * @details packs `(state, trans_state, initialized, epoch)` into a single 64-bit atomic word
     *          on a cache line isolated from `transition_mtx_` and the callback table, giving
     *          wait-free, tear-free `getSnapshot()` and `isRunning()` queries for real-time loops.
     *          `on_shutdown` is strictly gated by `initialized == true`, and destroying a
     *          `Lifecycle` never invokes user callbacks.
     */
    class Lifecycle {
    public:
        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free,
            "uint64_t atomic must be always lock-free for wait-free lifecycle snapshot reads"
        );

        /***
         * @brief fallible transition callback returning `true` on success or `false` on refusal
         */
        using BoolCallback = std::function<bool()>;

        /***
         * @brief void transition callback for stop and shutdown hooks
         */
        using VoidCallback = std::function<void()>;

        /***
         * @brief error callback receiving the state immediately preceding fault entry
         */
        using ErrorCallback = std::function<void(LifecycleState)>;

        /***
         * @brief post-transition observer invoked under the transition lock after settling
         */
        using TransitionObserver = std::function<void(const TransitionResult&)>;

        /***
         * @brief optional user callback table installed on a `Lifecycle` instance
         * @details unset `on_init` and `on_start` default to returning `true`; unset `on_recover`
         *          defaults to returning `false`; unset `on_stop`, `on_shutdown`, `on_error`, and
         *          `on_transition` are no-ops.
         */
        struct Callbacks {
            /***
             * @brief invoked during `Initialize` from `Constructed`; sets `initialized = true`
             *        on `true`, or enters `Faulted` keeping `initialized = false` on `false`/throw
             */
            BoolCallback on_init {};

            /***
             * @brief invoked during `Start` from `Ready`; publishes `Running` on `true`, stays
             *        `Ready` (`Rejected`) on `false`, or enters `Faulted` on throw
             */
            BoolCallback on_start {};

            /***
             * @brief invoked during `Stop` (and `Shutdown` from `Running`) after `isRunning()`
             *        has already become `false`
             */
            VoidCallback on_stop {};

            /***
             * @brief invoked during `Shutdown` strictly when `isInitialized()` is `true`
             */
            VoidCallback on_shutdown {};

            /***
             * @brief invoked while entering `Faulted` after publishing `(Faulted, Fault)`,
             *        receiving the state active before the fault
             */
            ErrorCallback on_error {};

            /***
             * @brief invoked during `Recover` from `Faulted`; returns to `Ready` (if initialized)
             *        or `Constructed` on `true`, or stays `Faulted` on `false`/throw
             */
            BoolCallback on_recover {};

            /***
             * @brief optional observer invoked after every valid transition settles
             */
            TransitionObserver on_transition {};
        };

        /***
         * @brief construct a lifecycle machine in `LifecycleState::Constructed` with default callbacks
         * @param name optional human-readable node or component name
         */
        explicit Lifecycle(std::string_view name = "");

        /***
         * @brief construct a lifecycle machine in `LifecycleState::Constructed` with user callbacks
         * @param name human-readable node or component name
         * @param callbacks initial callback table
         */
        Lifecycle(std::string_view name, Callbacks callbacks);

        /***
         * @brief destroy the lifecycle state machine without invoking callbacks
         */
        ~Lifecycle() noexcept = default;

        Lifecycle(const Lifecycle&) = delete;
        Lifecycle& operator=(const Lifecycle&) = delete;
        Lifecycle(Lifecycle&&) = delete;
        Lifecycle& operator=(Lifecycle&&) = delete;

        /***
         * @brief replace the entire callback table under the transition lock (cold path)
         * @param callbacks new callback table
         * @throws std::logic_error if invoked re-entrantly from this instance's own callback or observer
         */
        void setCallbacks(Callbacks callbacks);

        /***
         * @brief replace only the post-transition observer under the transition lock (cold path)
         * @param observer new observer callback (empty clears the observer)
         * @throws std::logic_error if invoked re-entrantly from this instance's own callback or observer
         */
        void setTransitionObserver(TransitionObserver observer);

        /***
         * @brief execute `trans` serially under the transition lock (cold path)
         * @param trans requested lifecycle transition
         * @return structured `TransitionResult` capturing status, states, epoch, and callback exceptions
         * @details returns `TransitionStatus::ReentrantCall` without deadlocking if invoked from
         *          inside a callback or observer running on this same `Lifecycle` instance.
         *          Transitioning a different `Lifecycle` instance from a callback is permitted.
         */
        [[nodiscard]] TransitionResult transition(LifecycleTransition trans);

        /***
         * @brief attempt to execute `trans` without blocking on another active transition (cold path)
         * @param trans requested lifecycle transition
         * @return `TransitionStatus::Busy` if another thread holds the transition lock,
         *         `TransitionStatus::ReentrantCall` on same-instance re-entry, or the transition outcome
         */
        [[nodiscard]] TransitionResult tryTransition(LifecycleTransition trans);

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Initialize)`
         * @return transition outcome
         */
        [[nodiscard]] TransitionResult initialize();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Start)`
         * @return transition outcome
         */
        [[nodiscard]] TransitionResult start();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Stop)`
         * @return transition outcome
         */
        [[nodiscard]] TransitionResult stop();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Recover)`
         * @return transition outcome
         */
        [[nodiscard]] TransitionResult recover();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Fault)`
         * @return transition outcome
         */
        [[nodiscard]] TransitionResult fault();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Shutdown)`
         * @return transition outcome
         */
        [[nodiscard]] TransitionResult shutdown();

        /***
         * @brief return the immutable name assigned at construction (hot-path safe)
         * @return string view backed by this `Lifecycle` instance
         */
        [[nodiscard]] std::string_view getName() const noexcept;

        /***
         * @brief atomically load a tear-free snapshot with `memory_order_acquire` (hot path)
         * @return consistent `{state, trans_state, initialized, epoch}` snapshot
         */
        [[nodiscard]] LifecycleSnapshot getSnapshot() const noexcept;

        /***
         * @brief load the current primary lifecycle state with `memory_order_acquire` (hot path)
         * @return current `LifecycleState`
         */
        [[nodiscard]] LifecycleState getState() const noexcept;

        /***
         * @brief load the current orthogonal transition state with `memory_order_acquire` (hot path)
         * @return active `LifecycleTransition`, or `LifecycleTransition::None` when settled
         */
        [[nodiscard]] LifecycleTransition getTransState() const noexcept;

        /***
         * @brief check whether the node is actively running and settled (hot path)
         * @return `true` when `state == Running && trans_state == None`
         */
        [[nodiscard]] bool isRunning() const noexcept;

        /***
         * @brief check whether any transition callback is currently executing (hot path)
         * @return `true` when `trans_state != LifecycleTransition::None`
         */
        [[nodiscard]] bool isTransitioning() const noexcept;

        /***
         * @brief check whether runtime resources are currently initialized (hot path)
         * @return `true` after `on_init` succeeds and before `Shutdown` settles to `Finished`
         */
        [[nodiscard]] bool isInitialized() const noexcept;

        /***
         * @brief check whether the current state is `LifecycleState::Faulted` (hot path)
         * @return `true` when `getState() == LifecycleState::Faulted`
         */
        [[nodiscard]] bool isFaulted() const noexcept;

        /***
         * @brief check whether the current state is `LifecycleState::Finished` (hot path)
         * @return `true` when `getState() == LifecycleState::Finished`
         */
        [[nodiscard]] bool isFinished() const noexcept;

        /***
         * @brief load the monotonic state publication epoch with `memory_order_acquire` (hot path)
         * @return number of state publications performed since construction
         */
        [[nodiscard]] std::uint64_t getEpoch() const noexcept;

        /***
         * @brief load the count of completed valid transitions with `memory_order_acquire` (hot path)
         * @return number of valid transitions that settled
         */
        [[nodiscard]] std::uint64_t getTransitionCount() const noexcept;

        /***
         * @brief load the count of fault events with `memory_order_acquire` (hot path)
         * @return number of fault entries or callback exceptions recorded since construction
         */
        [[nodiscard]] std::uint64_t getErrorCount() const noexcept;

    private:
        /***
         * @brief execute a transition while holding `transition_mtx_`
         */
        [[nodiscard]] TransitionResult executeTransitionLocked(LifecycleTransition trans);

        /***
         * @brief publish `(next_state, next_trans, next_initialized)` and increment epoch with release ordering
         */
        [[nodiscard]] LifecycleSnapshot publishStateLocked(
            LifecycleState next_state,
            LifecycleTransition next_trans,
            bool next_initialized
        ) noexcept;

        /***
         * @brief invoke a boolean callback safely, capturing exceptions
         * @return `true` if callback returned `true`, `false` if it returned `false` or threw
         */
        [[nodiscard]] static bool invokeBoolCallback(
            const BoolCallback& cb,
            bool default_ret,
            std::exception_ptr& out_exception,
            bool& out_threw
        ) noexcept;

        /***
         * @brief invoke a void callback safely, capturing exceptions
         * @return `true` if callback completed without throwing
         */
        [[nodiscard]] static bool
        invokeVoidCallback(const VoidCallback& cb, std::exception_ptr& out_exception) noexcept;

        /***
         * @brief invoke `on_error(prev)` safely, capturing exceptions
         */
        static void invokeErrorCallback(
            const ErrorCallback& cb,
            LifecycleState prev,
            std::exception_ptr& out_exception
        ) noexcept;

        /***
         * @brief hot-path lock-free packed snapshot and counters isolated on their own cache line
         */
        alignas(utils::kCacheLineSize) std::atomic<std::uint64_t> packed_state_ { 0ULL };
        std::atomic<std::uint64_t> transition_count_ { 0ULL };
        std::atomic<std::uint64_t> error_count_ { 0ULL };

        /***
         * @brief cold-path transition mutex, name, and callback table isolated from hot reads
         */
        alignas(utils::kCacheLineSize) mutable std::mutex transition_mtx_;
        std::string name_;
        Callbacks callbacks_;
    };

} // namespace core

using core::isValidTransition;
using core::Lifecycle;
using core::LifecycleSnapshot;
using core::LifecycleState;
using core::LifecycleTransition;
using core::toString;
using core::TransitionResult;
using core::TransitionStatus;
} // namespace mar

#include "miniawarch/impl/core/lifecycle_impl.hpp"

#endif //! CORE__LIFECYCLE_HPP
