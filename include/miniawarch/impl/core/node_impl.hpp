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

#ifndef IMPL__CORE__NODE_IMPL_HPP
#define IMPL__CORE__NODE_IMPL_HPP

// C++ standard library
#include <atomic>
#include <cerrno>
#include <cstdint>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

// POSIX headers
#include <sys/timerfd.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/core/node.hpp"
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

        struct node_access_t {
            static void setTransitionWakeup(Node& node, osal::Event* wakeup) noexcept
            {
                std::lock_guard<std::mutex> lk(node.transition_wakeup_mtx_);
                node.transition_wakeup_ = wakeup;
            }
        };

        [[nodiscard]] inline constexpr bool mapCommandToTransition(
            LifecycleCommand command,
            LifecycleTransition& out_transition
        ) noexcept
        {
            switch (command)
            {
                case LifecycleCommand::Initialize:
                    out_transition = LifecycleTransition::Initialize;
                    return true;
                case LifecycleCommand::Start:
                    out_transition = LifecycleTransition::Start;
                    return true;
                case LifecycleCommand::Stop:
                    out_transition = LifecycleTransition::Stop;
                    return true;
                case LifecycleCommand::Recover:
                    out_transition = LifecycleTransition::Recover;
                    return true;
                case LifecycleCommand::Fault:
                    out_transition = LifecycleTransition::Fault;
                    return true;
                case LifecycleCommand::Shutdown:
                    out_transition = LifecycleTransition::Shutdown;
                    return true;
                default:
                    return false;
            }
        }
    } // namespace details

    constexpr std::string_view toString(LifecycleCommand command) noexcept
    {
        switch (command)
        {
            case LifecycleCommand::GetState:
                return "GetState";
            case LifecycleCommand::Initialize:
                return "Initialize";
            case LifecycleCommand::Start:
                return "Start";
            case LifecycleCommand::Stop:
                return "Stop";
            case LifecycleCommand::Recover:
                return "Recover";
            case LifecycleCommand::Fault:
                return "Fault";
            case LifecycleCommand::Shutdown:
                return "Shutdown";
            default:
                return "Unknown";
        }
    }

    inline Node::Node(std::string_view name, NodeOption opt):
        Node(name, Lifecycle::Callbacks {}, TickCallback {}, std::move(opt))
    {}

    inline Node::Node(
        std::string_view name,
        Lifecycle::Callbacks callbacks,
        TickCallback on_tick,
        NodeOption opt
    ):
        logger_(opt.logger),
        lifecycle_(comm::layout::validateTopicPath(name, "Node: name"), makeLifecycleBridge()),
        config_(std::move(opt.config)),
        user_callbacks_(std::move(callbacks)),
        user_tick_(std::move(on_tick))
    {
        initLifecycleService(opt);
    }

    inline thread_local Node::tls_step_frames_t Node::tls_step_frames_ {};

    inline std::uint64_t Node::selfStepDepth() const noexcept
    {
        std::uint64_t depth = 0ULL;
        for (std::size_t i = 0U; i < tls_step_frames_.count; ++i)
        {
            if (tls_step_frames_.entries[i].node == this)
            {
                ++depth;
            }
        }
        return depth;
    }

    inline Node::step_execution_guard_t::step_execution_guard_t(Node& self) noexcept:
        self_(self)
    {
        if (tls_step_frames_.count >= kMaxTlsStepFrames)
        {
            return;
        }
        std::uint64_t gate = self_.step_gate_.load(std::memory_order_acquire);
        for (;;)
        {
            if ((gate & kStepDrainBit) != 0ULL || !self_.isRunning())
            {
                return;
            }
            if (self_.step_gate_.compare_exchange_weak(
                    gate,
                    gate + 1ULL,
                    std::memory_order_acq_rel,
                    std::memory_order_acquire
                ))
            {
                break;
            }
        }

        std::atomic_thread_fence(std::memory_order_seq_cst);
        if (!self_.isRunning())
        {
            const std::uint64_t prev = self_.step_gate_.fetch_sub(1ULL, std::memory_order_acq_rel);
            if ((prev & kStepDrainBit) != 0ULL)
            {
                self_.step_gate_.notify_all();
            }
            return;
        }

        slot_index_ = tls_step_frames_.count++;
        tls_step_frames_.entries[slot_index_] = tls_step_frame_t { &self_, false, false };
        acquired_ = true;
    }

    inline Node::step_execution_guard_t::~step_execution_guard_t() noexcept
    {
        if (!acquired_)
        {
            return;
        }
        if (slot_index_ < tls_step_frames_.count)
        {
            tls_step_frames_.count = slot_index_;
        }
        const std::uint64_t prev = self_.step_gate_.fetch_sub(1ULL, std::memory_order_acq_rel);
        if ((prev & kStepDrainBit) != 0ULL)
        {
            self_.step_gate_.notify_all();
        }
    }

    inline Node::step_drain_guard_t::step_drain_guard_t(Node& self) noexcept: self_(self)
    {
        std::atomic_thread_fence(std::memory_order_seq_cst);
        const std::uint64_t prev =
            self_.step_gate_.fetch_or(kStepDrainBit, std::memory_order_acq_rel);
        owns_drain_ = (prev & kStepDrainBit) == 0ULL;
        const std::uint64_t self_depth = self_.selfStepDepth();

        std::uint64_t gate = prev | kStepDrainBit;
        while ((gate & ~kStepDrainBit) > self_depth)
        {
            self_.step_gate_.wait(gate, std::memory_order_acquire);
            gate = self_.step_gate_.load(std::memory_order_acquire);
        }
    }

    inline Node::step_drain_guard_t::~step_drain_guard_t() noexcept
    {
        if (owns_drain_)
        {
            (void)self_.step_gate_.fetch_and(~kStepDrainBit, std::memory_order_release);
        }
    }

    inline Lifecycle::Callbacks Node::makeLifecycleBridge()
    {
        Lifecycle::Callbacks bridge {};
        bridge.on_init = [this]() {
            if (!onBeforeInit())
            {
                return false;
            }
            struct init_rollback_guard_t {
                Node& self;
                bool committed { false };

                ~init_rollback_guard_t() noexcept
                {
                    if (!committed)
                    {
                        self.onInitRollback();
                    }
                }
            } rollback_guard { *this };

            if (!onInit() || !onAfterInit())
            {
                return false;
            }
            rollback_guard.committed = true;
            return true;
        };
        bridge.on_start = [this]() {
            return onStart();
        };
        bridge.on_stop = [this]() {
            step_drain_guard_t drain(*this);
            onBeforeStop();
            onStop();
        };
        bridge.on_shutdown = [this]() {
            step_drain_guard_t drain(*this);
            onBeforeShutdown();
            onShutdown();
        };
        bridge.on_error = [this](LifecycleState prev_state) {
            step_drain_guard_t drain(*this);
            onBeforeError(prev_state);
            std::exception_ptr safe_ex {};
            try
            {
                enterSafeState();
            } catch (...)
            {
                safe_ex = std::current_exception();
            }
            onError(prev_state);
            if (safe_ex != nullptr)
            {
                std::rethrow_exception(safe_ex);
            }
        };
        bridge.on_recover = [this]() {
            return onRecover();
        };
        bridge.on_transition = [this](const TransitionResult& result) {
            if (result.ok())
            {
                std::lock_guard<std::mutex> lk(transition_wakeup_mtx_);
                if (transition_wakeup_ != nullptr)
                {
                    (void)transition_wakeup_->notify();
                }
            }
            onAfterTransition(result);
            onTransition(result);
        };
        return bridge;
    }

    inline void Node::initLifecycleService(const NodeOption& opt)
    {
        if (!opt.enable_lifecycle_service)
        {
            return;
        }
        const std::string service_name = opt.lifecycle_service_name.empty()
            ? resolveName(LifecycleService::kName)
            : opt.lifecycle_service_name;
        lifecycle_service_ = std::make_unique<comm::ipc::ServiceServer<LifecycleService>>(
            service_name,
            opt.lifecycle_service_option
        );
        lifecycle_service_->setHandler([this](const LifecycleServiceRequest& req) {
            return handleLifecycleRequest(req);
        });
    }

    inline comm::ipc::ServiceResult<LifecycleServiceResponse>
    Node::handleLifecycleRequest(const LifecycleServiceRequest& req)
    {
        if (req.command == LifecycleCommand::GetState)
        {
            return comm::ipc::ServiceResult<LifecycleServiceResponse>::ok(
                LifecycleServiceResponse {
                    getSnapshot(),
                    TransitionStatus::Succeeded,
                    isSafeState(),
                    {},
                }
            );
        }

        LifecycleTransition trans = LifecycleTransition::None;
        if (!details::mapCommandToTransition(req.command, trans))
        {
            return comm::ipc::ServiceResult<LifecycleServiceResponse>::fail(
                comm::ipc::ServiceError::ServiceFailed,
                "unknown lifecycle command"
            );
        }

        const TransitionResult res = transition(trans);
        return comm::ipc::ServiceResult<LifecycleServiceResponse>::ok(
            LifecycleServiceResponse { getSnapshot(), res.status, isSafeState(), {} }
        );
    }

    inline void Node::recordInTickFault(
        LifecycleTransition trans,
        const TransitionResult& res
    ) noexcept
    {
        const bool is_busy_fault =
            (trans == LifecycleTransition::Fault && res.status == TransitionStatus::Busy);
        const bool became_faulted = (res.to == LifecycleState::Faulted);
        if (!is_busy_fault && !became_faulted)
        {
            return;
        }
        for (std::size_t i = tls_step_frames_.count; i > 0U; --i)
        {
            if (tls_step_frames_.entries[i - 1U].node == this)
            {
                if (is_busy_fault)
                {
                    tls_step_frames_.entries[i - 1U].deferred_fault = true;
                }
                else
                {
                    tls_step_frames_.entries[i - 1U].self_faulted = true;
                }
                break;
            }
        }
    }

    inline TransitionResult Node::transition(LifecycleTransition trans)
    {
        if (selfStepDepth() > 0ULL)
        {
            const TransitionResult res = lifecycle_.tryTransition(trans);
            recordInTickFault(trans, res);
            return res;
        }
        const TransitionResult res = lifecycle_.transition(trans);
        if ((trans == LifecycleTransition::Stop || trans == LifecycleTransition::Shutdown)
            && isFinished())
        {
            onAfterShutdown();
        }
        return res;
    }

    inline TransitionResult Node::tryTransition(LifecycleTransition trans)
    {
        const TransitionResult res = lifecycle_.tryTransition(trans);
        if (selfStepDepth() > 0ULL)
        {
            recordInTickFault(trans, res);
        }
        return res;
    }

    inline TransitionResult Node::initialize()
    {
        return transition(LifecycleTransition::Initialize);
    }

    inline TransitionResult Node::start()
    {
        return transition(LifecycleTransition::Start);
    }

    inline TransitionResult Node::stop()
    {
        return transition(LifecycleTransition::Stop);
    }

    inline TransitionResult Node::recover()
    {
        return transition(LifecycleTransition::Recover);
    }

    inline TransitionResult Node::fault()
    {
        return transition(LifecycleTransition::Fault);
    }

    inline TransitionResult Node::shutdown()
    {
        return transition(LifecycleTransition::Shutdown);
    }

    inline std::string_view Node::getName() const noexcept
    {
        return lifecycle_.getName();
    }

    inline const Lifecycle& Node::getLifecycle() const noexcept
    {
        return lifecycle_;
    }

    inline LifecycleSnapshot Node::getSnapshot() const noexcept
    {
        return lifecycle_.getSnapshot();
    }

    inline LifecycleState Node::getState() const noexcept
    {
        return lifecycle_.getState();
    }

    inline LifecycleTransition Node::getTransState() const noexcept
    {
        return lifecycle_.getTransState();
    }

    inline bool Node::isRunning() const noexcept
    {
        return lifecycle_.isRunning();
    }

    inline bool Node::isTransitioning() const noexcept
    {
        return lifecycle_.isTransitioning();
    }

    inline bool Node::isInitialized() const noexcept
    {
        return lifecycle_.isInitialized();
    }

    inline bool Node::isFaulted() const noexcept
    {
        return lifecycle_.isFaulted();
    }

    inline bool Node::isFinished() const noexcept
    {
        return lifecycle_.isFinished();
    }

    inline std::uint64_t Node::getEpoch() const noexcept
    {
        return lifecycle_.getEpoch();
    }

    inline std::uint64_t Node::getTransitionCount() const noexcept
    {
        return lifecycle_.getTransitionCount();
    }

    inline std::uint64_t Node::getErrorCount() const noexcept
    {
        return lifecycle_.getErrorCount();
    }

    inline bool Node::isSafeState() const noexcept
    {
        return true;
    }

    inline bool Node::isSelfDriven() const noexcept
    {
        return false;
    }

    inline bool Node::step(const osal::TickInfo& info) noexcept
    {
        osal::MonotonicTimePoint start_tp {};
        bool faulted = false;
        bool deferred_fault = false;
        bool self_faulted = false;
        {
            step_execution_guard_t guard(*this);
            if (!guard.acquired())
            {
                return false;
            }

            start_tp = osal::MonotonicTimePoint::now();
            try
            {
                tick(info);
            } catch (const std::exception& ex)
            {
                log(utils::LogLevel::level::ERROR, ex.what());
                faulted = true;
            } catch (...)
            {
                log(utils::LogLevel::level::ERROR, "uncaught non-standard exception in Node::tick");
                faulted = true;
            }
            deferred_fault = guard.deferredFault();
            self_faulted = guard.selfFaulted();
        }

        if (faulted || deferred_fault)
        {
            while (!isFinished())
            {
                const TransitionResult fault_res = tryTransition(LifecycleTransition::Fault);
                if (fault_res.status != TransitionStatus::Busy
                    || getSnapshot().trans_state == LifecycleTransition::Shutdown)
                {
                    break;
                }
                osal::sleepFor(osal::Duration::fromMicroseconds(100));
            }
            return false;
        }

        if (self_faulted)
        {
            return false;
        }

        const std::int64_t raw_ns = (osal::MonotonicTimePoint::now() - start_tp).nanoseconds();
        const std::int64_t elapsed_ns = raw_ns > 0LL ? raw_ns : 0LL;

        tick_count_.fetch_add(1ULL, std::memory_order_relaxed);
        last_tick_ns_.store(elapsed_ns, std::memory_order_relaxed);
        details::updateAtomicMax(max_tick_ns_, elapsed_ns);

        return true;
    }

    inline NodeStats Node::getStats() const noexcept
    {
        return NodeStats {
            tick_count_.load(std::memory_order_relaxed),
            last_tick_ns_.load(std::memory_order_relaxed),
            max_tick_ns_.load(std::memory_order_relaxed),
        };
    }

    inline void Node::resetStats() noexcept
    {
        tick_count_.store(0ULL, std::memory_order_relaxed);
        last_tick_ns_.store(0LL, std::memory_order_relaxed);
        max_tick_ns_.store(0LL, std::memory_order_relaxed);
    }

    inline std::string Node::resolveName(std::string_view path) const
    {
        if (path.empty())
        {
            throw std::invalid_argument("Node::resolveName: path must not be empty");
        }
        if (path.front() == '/')
        {
            return std::string(
                comm::layout::validateTopicPath(path.substr(1U), "Node::resolveName: path")
            );
        }

        (void)comm::layout::validateTopicPath(path, "Node::resolveName: path");
        const std::string_view base = getName();
        std::string resolved;
        resolved.reserve(base.size() + 1U + path.size());
        resolved.append(base);
        resolved.push_back('/');
        resolved.append(path);
        return resolved;
    }

    inline bool Node::hasConfig() const noexcept
    {
        return config_.has_value();
    }

    inline const utils::YAMLConfig& Node::getConfig() const
    {
        if (!config_.has_value())
        {
            throw std::logic_error("Node::getConfig: no YAMLConfig attached to node");
        }
        return *config_;
    }

    inline const utils::YAMLConfig* Node::tryGetConfig() const noexcept
    {
        return config_.has_value() ? &(*config_) : nullptr;
    }

    inline utils::Logger* Node::getLogger() const noexcept
    {
        return logger_.load(std::memory_order_acquire);
    }

    inline void Node::setLogger(utils::Logger* logger) noexcept
    {
        logger_.store(logger, std::memory_order_release);
    }

    inline bool Node::hasLifecycleService() const noexcept
    {
        return lifecycle_service_ != nullptr;
    }

    inline int Node::getLifecycleServiceWaitFD() const noexcept
    {
        return lifecycle_service_ != nullptr ? lifecycle_service_->getWaitFD() : -1;
    }

    inline std::string_view Node::getLifecycleServiceName() const noexcept
    {
        return lifecycle_service_ != nullptr ? lifecycle_service_->getServiceName()
                                             : std::string_view {};
    }

    inline std::size_t Node::processLifecycleService(std::size_t max_batch) noexcept
    {
        if (lifecycle_service_ == nullptr)
        {
            return 0U;
        }
        return lifecycle_service_->process(max_batch);
    }

    inline bool Node::onInit()
    {
        return user_callbacks_.on_init ? user_callbacks_.on_init() : true;
    }

    inline bool Node::onStart()
    {
        return user_callbacks_.on_start ? user_callbacks_.on_start() : true;
    }

    inline void Node::tick(const osal::TickInfo& info)
    {
        if (user_tick_)
        {
            user_tick_(info);
        }
    }

    inline void Node::onStop()
    {
        if (user_callbacks_.on_stop)
        {
            user_callbacks_.on_stop();
        }
    }

    inline void Node::onShutdown()
    {
        if (user_callbacks_.on_shutdown)
        {
            user_callbacks_.on_shutdown();
        }
    }

    inline void Node::enterSafeState() {}

    inline void Node::onError(LifecycleState prev_state)
    {
        if (user_callbacks_.on_error)
        {
            user_callbacks_.on_error(prev_state);
        }
    }

    inline bool Node::onRecover()
    {
        return user_callbacks_.on_recover ? user_callbacks_.on_recover() : false;
    }

    inline void Node::onTransition(const TransitionResult& result)
    {
        if (user_callbacks_.on_transition)
        {
            user_callbacks_.on_transition(result);
        }
    }

    inline bool Node::onBeforeInit()
    {
        return true;
    }

    inline void Node::onInitRollback() noexcept {}

    inline bool Node::onAfterInit()
    {
        return true;
    }

    inline void Node::onBeforeStop() {}

    inline void Node::onBeforeError(LifecycleState) {}

    inline void Node::onBeforeShutdown() {}

    inline void Node::onAfterShutdown() noexcept {}

    inline void Node::onAfterTransition(const TransitionResult&) {}

    inline void Node::log(
        utils::LogLevel::level lvl,
        std::string_view msg,
        const std::source_location& loc
    ) const noexcept
    {
        utils::Logger* target = logger_.load(std::memory_order_acquire);
        if (target != nullptr)
        {
            (void)target->log(lvl, getName(), msg, loc);
        }
    }

} // namespace core
} // namespace mar

#endif //! IMPL__CORE__NODE_IMPL_HPP
