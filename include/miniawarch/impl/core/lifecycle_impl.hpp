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

#ifndef IMPL__CORE__LIFECYCLE_IMPL_HPP
#define IMPL__CORE__LIFECYCLE_IMPL_HPP

// C++ standard library
#include <stdexcept>
#include <utility>

namespace mar {
namespace core {
    namespace details {
        /* 64-bit packed snapshot layout:
         *   bits [0..3]   : LifecycleState (4 bits)
         *   bits [4..7]   : LifecycleTransition trans_state (4 bits)
         *   bit  [8]      : initialized flag (1 bit)
         *   bits [9..15]  : reserved (0)
         *   bits [16..63] : monotonic epoch counter (48 bits)
         */
        inline constexpr std::uint64_t kStateMask = 0x0FULL;
        inline constexpr unsigned int kTransShift = 4U;
        inline constexpr std::uint64_t kTransMask = 0x0FULL;
        inline constexpr std::uint64_t kStateAndTransMask = 0xFFULL;
        inline constexpr std::uint64_t kInitializedBit = 1ULL << 8U;
        inline constexpr unsigned int kEpochShift = 16U;
        inline constexpr std::uint64_t kEpochMask = (1ULL << 48U) - 1ULL;
        inline constexpr std::uint64_t kRunningSettledBits =
            static_cast<std::uint64_t>(LifecycleState::Running)
            | (static_cast<std::uint64_t>(LifecycleTransition::None) << kTransShift);

        /***
         * @brief pack `(state, trans_state, initialized, epoch)` into one 64-bit word
         */
        [[nodiscard]] constexpr std::uint64_t packLifecycleSnapshot(
            LifecycleState state,
            LifecycleTransition trans_state,
            bool initialized,
            std::uint64_t epoch
        ) noexcept
        {
            return (static_cast<std::uint64_t>(state) & kStateMask)
                | ((static_cast<std::uint64_t>(trans_state) & kTransMask) << kTransShift)
                | (initialized ? kInitializedBit : 0ULL) | ((epoch & kEpochMask) << kEpochShift);
        }

        /***
         * @brief unpack a 64-bit atomic snapshot word into `LifecycleSnapshot`
         */
        [[nodiscard]] constexpr LifecycleSnapshot unpackLifecycleSnapshot(
            std::uint64_t raw
        ) noexcept
        {
            return LifecycleSnapshot {
                static_cast<LifecycleState>(raw & kStateMask),
                static_cast<LifecycleTransition>((raw >> kTransShift) & kTransMask),
                (raw & kInitializedBit) != 0ULL,
                {},
                raw >> kEpochShift,
            };
        }

        static_assert(
            packLifecycleSnapshot(
                LifecycleState::Constructed,
                LifecycleTransition::None,
                false,
                0ULL
            ) == 0ULL,
            "Initial packed lifecycle snapshot must be zero-initialized"
        );

        /***
         * @brief intrusive thread-local node tracking active `Lifecycle` transitions on this thread
         */
        struct lifecycle_reentry_node_t {
            const void* owner { nullptr };
            lifecycle_reentry_node_t* prev { nullptr };
        };

        /***
         * @brief access the head of the current thread's active-transition list
         */
        inline lifecycle_reentry_node_t*& lifecycleReentryHead() noexcept
        {
            thread_local lifecycle_reentry_node_t* head = nullptr;
            return head;
        }

        /***
         * @brief check whether `owner` is already executing a callback or observer on this thread
         */
        [[nodiscard]] inline bool isLifecycleReentering(const void* owner) noexcept
        {
            for (const lifecycle_reentry_node_t* cur = lifecycleReentryHead(); cur != nullptr;
                 cur = cur->prev)
            {
                if (cur->owner == owner)
                {
                    return true;
                }
            }
            return false;
        }

        /***
         * @brief scoped RAII guard registering `owner` in the thread-local active-transition list
         */
        class lifecycle_reentry_guard_t {
        public:
            explicit lifecycle_reentry_guard_t(const void* owner) noexcept:
                node_ { owner, lifecycleReentryHead() }
            {
                lifecycleReentryHead() = &node_;
            }

            ~lifecycle_reentry_guard_t() noexcept
            {
                lifecycleReentryHead() = node_.prev;
            }

            lifecycle_reentry_guard_t(const lifecycle_reentry_guard_t&) = delete;
            lifecycle_reentry_guard_t& operator=(const lifecycle_reentry_guard_t&) = delete;
            lifecycle_reentry_guard_t(lifecycle_reentry_guard_t&&) = delete;
            lifecycle_reentry_guard_t& operator=(lifecycle_reentry_guard_t&&) = delete;

        private:
            lifecycle_reentry_node_t node_;
        };
    } // namespace details

    constexpr bool isValidTransition(LifecycleState from, LifecycleTransition transition) noexcept
    {
        switch (from)
        {
            case LifecycleState::Constructed:
                return transition == LifecycleTransition::Initialize
                    || transition == LifecycleTransition::Fault
                    || transition == LifecycleTransition::Shutdown;
            case LifecycleState::Ready:
                return transition == LifecycleTransition::Start
                    || transition == LifecycleTransition::Fault
                    || transition == LifecycleTransition::Shutdown;
            case LifecycleState::Running:
                return transition == LifecycleTransition::Stop
                    || transition == LifecycleTransition::Fault
                    || transition == LifecycleTransition::Shutdown;
            case LifecycleState::Faulted:
                return transition == LifecycleTransition::Recover
                    || transition == LifecycleTransition::Shutdown;
            default:
                return false;
        }
    }

    constexpr std::string_view toString(LifecycleState state) noexcept
    {
        switch (state)
        {
            case LifecycleState::Constructed:
                return "Constructed";
            case LifecycleState::Ready:
                return "Ready";
            case LifecycleState::Running:
                return "Running";
            case LifecycleState::Faulted:
                return "Faulted";
            case LifecycleState::Finished:
                return "Finished";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(LifecycleTransition transition) noexcept
    {
        switch (transition)
        {
            case LifecycleTransition::None:
                return "None";
            case LifecycleTransition::Initialize:
                return "Initialize";
            case LifecycleTransition::Start:
                return "Start";
            case LifecycleTransition::Stop:
                return "Stop";
            case LifecycleTransition::Recover:
                return "Recover";
            case LifecycleTransition::Fault:
                return "Fault";
            case LifecycleTransition::Shutdown:
                return "Shutdown";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(TransitionStatus status) noexcept
    {
        switch (status)
        {
            case TransitionStatus::Succeeded:
                return "Succeeded";
            case TransitionStatus::Rejected:
                return "Rejected";
            case TransitionStatus::Faulted:
                return "Faulted";
            case TransitionStatus::InvalidTransition:
                return "InvalidTransition";
            case TransitionStatus::Busy:
                return "Busy";
            case TransitionStatus::ReentrantCall:
                return "ReentrantCall";
            default:
                return "Unknown";
        }
    }

    inline void TransitionResult::rethrowIfException() const
    {
        if (exception != nullptr)
        {
            std::rethrow_exception(exception);
        }
        if (error_exception != nullptr)
        {
            std::rethrow_exception(error_exception);
        }
    }

    inline Lifecycle::Lifecycle(std::string_view name): name_(name) {}

    inline Lifecycle::Lifecycle(std::string_view name, Callbacks callbacks):
        name_(name),
        callbacks_(std::move(callbacks))
    {}

    inline void Lifecycle::setCallbacks(Callbacks callbacks)
    {
        if (details::isLifecycleReentering(this))
        {
            throw std::logic_error(
                "Lifecycle::setCallbacks: cannot re-entrantly mutate callbacks from inside a "
                "lifecycle callback or transition observer"
            );
        }
        std::unique_lock<std::mutex> lock(transition_mtx_);
        callbacks_ = std::move(callbacks);
    }

    inline void Lifecycle::setTransitionObserver(TransitionObserver observer)
    {
        if (details::isLifecycleReentering(this))
        {
            throw std::logic_error(
                "Lifecycle::setTransitionObserver: cannot re-entrantly mutate observer from inside "
                "a lifecycle callback or transition observer"
            );
        }
        std::unique_lock<std::mutex> lock(transition_mtx_);
        callbacks_.on_transition = std::move(observer);
    }

    inline TransitionResult Lifecycle::transition(LifecycleTransition trans)
    {
        if (details::isLifecycleReentering(this))
        {
            const LifecycleSnapshot snap = getSnapshot();
            return TransitionResult { TransitionStatus::ReentrantCall,
                                      snap.state,
                                      snap.state,
                                      trans,
                                      snap.initialized,
                                      snap.epoch,
                                      {},
                                      {} };
        }
        std::unique_lock<std::mutex> lock(transition_mtx_);
        return executeTransitionLocked(trans);
    }

    inline TransitionResult Lifecycle::tryTransition(LifecycleTransition trans)
    {
        if (details::isLifecycleReentering(this))
        {
            const LifecycleSnapshot snap = getSnapshot();
            return TransitionResult { TransitionStatus::ReentrantCall,
                                      snap.state,
                                      snap.state,
                                      trans,
                                      snap.initialized,
                                      snap.epoch,
                                      {},
                                      {} };
        }
        std::unique_lock<std::mutex> lock(transition_mtx_, std::try_to_lock);
        if (!lock.owns_lock())
        {
            const LifecycleSnapshot snap = getSnapshot();
            return TransitionResult { TransitionStatus::Busy, snap.state, snap.state, trans,
                                      snap.initialized,       snap.epoch, {},         {} };
        }
        return executeTransitionLocked(trans);
    }

    inline TransitionResult Lifecycle::initialize()
    {
        return transition(LifecycleTransition::Initialize);
    }

    inline TransitionResult Lifecycle::start()
    {
        return transition(LifecycleTransition::Start);
    }

    inline TransitionResult Lifecycle::stop()
    {
        return transition(LifecycleTransition::Stop);
    }

    inline TransitionResult Lifecycle::recover()
    {
        return transition(LifecycleTransition::Recover);
    }

    inline TransitionResult Lifecycle::fault()
    {
        return transition(LifecycleTransition::Fault);
    }

    inline TransitionResult Lifecycle::shutdown()
    {
        return transition(LifecycleTransition::Shutdown);
    }

    inline std::string_view Lifecycle::getName() const noexcept
    {
        return name_;
    }

    inline LifecycleSnapshot Lifecycle::getSnapshot() const noexcept
    {
        return details::unpackLifecycleSnapshot(packed_state_.load(std::memory_order_acquire));
    }

    inline LifecycleState Lifecycle::getState() const noexcept
    {
        return static_cast<LifecycleState>(
            packed_state_.load(std::memory_order_acquire) & details::kStateMask
        );
    }

    inline LifecycleTransition Lifecycle::getTransState() const noexcept
    {
        return static_cast<LifecycleTransition>(
            (packed_state_.load(std::memory_order_acquire) >> details::kTransShift)
            & details::kTransMask
        );
    }

    inline bool Lifecycle::isRunning() const noexcept
    {
        const std::uint64_t raw = packed_state_.load(std::memory_order_acquire);
        return (raw & details::kStateAndTransMask) == details::kRunningSettledBits;
    }

    inline bool Lifecycle::isTransitioning() const noexcept
    {
        return getTransState() != LifecycleTransition::None;
    }

    inline bool Lifecycle::isInitialized() const noexcept
    {
        return (packed_state_.load(std::memory_order_acquire) & details::kInitializedBit) != 0ULL;
    }

    inline bool Lifecycle::isFaulted() const noexcept
    {
        return getState() == LifecycleState::Faulted;
    }

    inline bool Lifecycle::isFinished() const noexcept
    {
        return getState() == LifecycleState::Finished;
    }

    inline std::uint64_t Lifecycle::getEpoch() const noexcept
    {
        return packed_state_.load(std::memory_order_acquire) >> details::kEpochShift;
    }

    inline std::uint64_t Lifecycle::getTransitionCount() const noexcept
    {
        return transition_count_.load(std::memory_order_acquire);
    }

    inline std::uint64_t Lifecycle::getErrorCount() const noexcept
    {
        return error_count_.load(std::memory_order_acquire);
    }

    inline LifecycleSnapshot Lifecycle::publishStateLocked(
        LifecycleState next_state,
        LifecycleTransition next_trans,
        bool next_initialized
    ) noexcept
    {
        const std::uint64_t prev_raw = packed_state_.load(std::memory_order_relaxed);
        const std::uint64_t next_epoch =
            ((prev_raw >> details::kEpochShift) + 1ULL) & details::kEpochMask;
        const std::uint64_t next_raw =
            details::packLifecycleSnapshot(next_state, next_trans, next_initialized, next_epoch);
        packed_state_.store(next_raw, std::memory_order_release);
        return LifecycleSnapshot { next_state, next_trans, next_initialized, {}, next_epoch };
    }

    inline bool Lifecycle::invokeBoolCallback(
        const BoolCallback& cb,
        bool default_ret,
        std::exception_ptr& out_exception,
        bool& out_threw
    ) noexcept
    {
        out_threw = false;
        if (!cb)
        {
            return default_ret;
        }
        try
        {
            return cb();
        } catch (...)
        {
            out_exception = std::current_exception();
            out_threw = true;
            return false;
        }
    }

    inline bool Lifecycle::invokeVoidCallback(
        const VoidCallback& cb,
        std::exception_ptr& out_exception
    ) noexcept
    {
        if (!cb)
        {
            return true;
        }
        try
        {
            cb();
            return true;
        } catch (...)
        {
            out_exception = std::current_exception();
            return false;
        }
    }

    inline void Lifecycle::invokeErrorCallback(
        const ErrorCallback& cb,
        LifecycleState prev,
        std::exception_ptr& out_exception
    ) noexcept
    {
        if (!cb)
        {
            return;
        }
        try
        {
            cb(prev);
        } catch (...)
        {
            out_exception = std::current_exception();
        }
    }

    inline TransitionResult Lifecycle::executeTransitionLocked(LifecycleTransition trans)
    {
        const LifecycleSnapshot start_snap =
            details::unpackLifecycleSnapshot(packed_state_.load(std::memory_order_relaxed));

        if (!isValidTransition(start_snap.state, trans))
        {
            return TransitionResult { TransitionStatus::InvalidTransition,
                                      start_snap.state,
                                      start_snap.state,
                                      trans,
                                      start_snap.initialized,
                                      start_snap.epoch,
                                      {},
                                      {} };
        }

        const details::lifecycle_reentry_guard_t reentry_guard(this);

        TransitionResult result {};
        result.from = start_snap.state;
        result.transition = trans;

        auto settle = [&](TransitionStatus status, LifecycleState final_state, bool final_init) {
            result.status = status;
            result.to = final_state;
            result.initialized = final_init;
            transition_count_.fetch_add(1ULL, std::memory_order_release);
            const LifecycleSnapshot settled =
                publishStateLocked(final_state, LifecycleTransition::None, final_init);
            result.epoch = settled.epoch;
        };

        auto enter_fault = [&](LifecycleState error_origin, bool fault_init) {
            error_count_.fetch_add(1ULL, std::memory_order_release);
            (void)
                publishStateLocked(LifecycleState::Faulted, LifecycleTransition::Fault, fault_init);
            invokeErrorCallback(callbacks_.on_error, error_origin, result.error_exception);
            settle(TransitionStatus::Faulted, LifecycleState::Faulted, fault_init);
        };

        switch (trans)
        {
            case LifecycleTransition::Initialize: {
                (void)publishStateLocked(start_snap.state, LifecycleTransition::Initialize, false);
                bool threw = false;
                const bool ok =
                    invokeBoolCallback(callbacks_.on_init, true, result.exception, threw);
                if (ok)
                {
                    settle(TransitionStatus::Succeeded, LifecycleState::Ready, true);
                }
                else
                {
                    enter_fault(start_snap.state, false);
                }
                break;
            }

            case LifecycleTransition::Start: {
                (void)publishStateLocked(
                    start_snap.state,
                    LifecycleTransition::Start,
                    start_snap.initialized
                );
                bool threw = false;
                const bool ok =
                    invokeBoolCallback(callbacks_.on_start, true, result.exception, threw);
                if (ok)
                {
                    settle(
                        TransitionStatus::Succeeded,
                        LifecycleState::Running,
                        start_snap.initialized
                    );
                }
                else if (threw)
                {
                    enter_fault(start_snap.state, start_snap.initialized);
                }
                else
                {
                    settle(
                        TransitionStatus::Rejected,
                        LifecycleState::Ready,
                        start_snap.initialized
                    );
                }
                break;
            }

            case LifecycleTransition::Stop: {
                (void)publishStateLocked(
                    start_snap.state,
                    LifecycleTransition::Stop,
                    start_snap.initialized
                );
                if (invokeVoidCallback(callbacks_.on_stop, result.exception))
                {
                    settle(
                        TransitionStatus::Succeeded,
                        LifecycleState::Ready,
                        start_snap.initialized
                    );
                }
                else
                {
                    enter_fault(start_snap.state, start_snap.initialized);
                }
                break;
            }

            case LifecycleTransition::Recover: {
                (void)publishStateLocked(
                    start_snap.state,
                    LifecycleTransition::Recover,
                    start_snap.initialized
                );
                bool threw = false;
                const bool ok =
                    invokeBoolCallback(callbacks_.on_recover, false, result.exception, threw);
                if (ok)
                {
                    const LifecycleState target = start_snap.initialized
                        ? LifecycleState::Ready
                        : LifecycleState::Constructed;
                    settle(TransitionStatus::Succeeded, target, start_snap.initialized);
                }
                else if (threw)
                {
                    error_count_.fetch_add(1ULL, std::memory_order_release);
                    settle(
                        TransitionStatus::Faulted,
                        LifecycleState::Faulted,
                        start_snap.initialized
                    );
                }
                else
                {
                    settle(
                        TransitionStatus::Rejected,
                        LifecycleState::Faulted,
                        start_snap.initialized
                    );
                }
                break;
            }

            case LifecycleTransition::Fault: {
                enter_fault(start_snap.state, start_snap.initialized);
                break;
            }

            case LifecycleTransition::Shutdown: {
                (void)publishStateLocked(
                    start_snap.state,
                    LifecycleTransition::Shutdown,
                    start_snap.initialized
                );

                bool had_error = false;
                if (start_snap.state == LifecycleState::Running)
                {
                    if (!invokeVoidCallback(callbacks_.on_stop, result.exception))
                    {
                        had_error = true;
                    }
                }
                if (start_snap.initialized)
                {
                    std::exception_ptr& target_slot =
                        (result.exception == nullptr) ? result.exception : result.error_exception;
                    if (!invokeVoidCallback(callbacks_.on_shutdown, target_slot))
                    {
                        had_error = true;
                    }
                }

                if (had_error)
                {
                    error_count_.fetch_add(1ULL, std::memory_order_release);
                    settle(TransitionStatus::Faulted, LifecycleState::Finished, false);
                }
                else
                {
                    settle(TransitionStatus::Succeeded, LifecycleState::Finished, false);
                }
                break;
            }

            default:
                break;
        }

        if (callbacks_.on_transition)
        {
            callbacks_.on_transition(result);
        }
        return result;
    }

} // namespace core
} // namespace mar

#endif //! IMPL__CORE__LIFECYCLE_IMPL_HPP
