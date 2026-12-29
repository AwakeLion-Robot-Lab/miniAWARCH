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

#ifndef IMPL__CORE__EXECUTOR_IMPL_HPP
#define IMPL__CORE__EXECUTOR_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

// miniAWARCH library
#include "miniawarch/core/executor.hpp"

namespace mar {
namespace core {
    namespace details {
        [[nodiscard]] inline constexpr bool isValidExecMode(ExecMode mode) noexcept
        {
            return mode == ExecMode::Periodic || mode == ExecMode::EventDriven
                || mode == ExecMode::Supervised;
        }

        [[nodiscard]] inline constexpr bool isValidWaitStrategy(WaitStrategy strategy) noexcept
        {
            return strategy == WaitStrategy::WaitSet || strategy == WaitStrategy::PeriodicTimer;
        }

        [[nodiscard]] inline constexpr bool isValidFaultPolicy(FaultPolicy policy) noexcept
        {
            return policy == FaultPolicy::Isolate || policy == FaultPolicy::StopGroup
                || policy == FaultPolicy::ShutdownAll;
        }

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

        inline void advancePeriodicDeadline(
            osal::MonotonicTimePoint& next_wakeup,
            osal::Duration period,
            osal::MonotonicTimePoint now
        ) noexcept
        {
            const std::int64_t late_ns = (now - next_wakeup).nanoseconds();
            const std::int64_t period_ns = period.nanoseconds();
            if (late_ns < period_ns)
            {
                next_wakeup += period;
                return;
            }
            const std::int64_t advance = (late_ns / period_ns) + 1LL;
            next_wakeup += period * advance;
        }
    } // namespace details

    constexpr std::string_view toString(ExecMode mode) noexcept
    {
        switch (mode)
        {
            case ExecMode::Periodic:
                return "Periodic";
            case ExecMode::EventDriven:
                return "EventDriven";
            case ExecMode::Supervised:
                return "Supervised";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(WaitStrategy strategy) noexcept
    {
        switch (strategy)
        {
            case WaitStrategy::WaitSet:
                return "WaitSet";
            case WaitStrategy::PeriodicTimer:
                return "PeriodicTimer";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(FaultPolicy policy) noexcept
    {
        switch (policy)
        {
            case FaultPolicy::Isolate:
                return "Isolate";
            case FaultPolicy::StopGroup:
                return "StopGroup";
            case FaultPolicy::ShutdownAll:
                return "ShutdownAll";
            default:
                return "Unknown";
        }
    }

    inline void Executor::validateGroupOption(const ExecGroupOption& opt)
    {
        if (!details::isValidWaitStrategy(opt.wait_strategy))
        {
            throw std::invalid_argument("Executor: invalid WaitStrategy");
        }
        if (!details::isValidFaultPolicy(opt.fault_policy))
        {
            throw std::invalid_argument("Executor: invalid FaultPolicy");
        }
        if (opt.spin_tail < osal::Duration::zero())
        {
            throw std::invalid_argument("Executor: spin_tail must be non-negative");
        }
        opt.thread_option.validate();
    }

    inline Executor::Executor(ExecutorOption opt): option_(std::move(opt))
    {
        validateGroupOption(option_.default_group);
        option_.maintenance_thread_option.validate();
        if (option_.maintenance_poll_period <= osal::Duration::zero())
        {
            throw std::invalid_argument(
                "Executor: maintenance_poll_period must be strictly positive"
            );
        }
        if (option_.lifecycle_service_batch == 0U)
        {
            throw std::invalid_argument(
                "Executor: lifecycle_service_batch must be at least 1"
            );
        }

        auto default_group = std::make_unique<exec_group_state_t>();
        default_group->option = option_.default_group;
        exec_group_state_t* raw = default_group.get();
        groups_.push_back(std::move(default_group));
        group_ptrs_[0U].store(raw, std::memory_order_release);
        group_count_.store(1U, std::memory_order_release);
    }

    inline Executor::~Executor() noexcept
    {
        stop();
        while (!owned_nodes_.empty())
        {
            owned_nodes_.pop_back();
        }
    }

    inline std::size_t Executor::addGroup(ExecGroupOption opt)
    {
        std::lock_guard<std::mutex> lock(control_mtx_);
        if (state_ != ExecutorState::Idle)
        {
            throw std::logic_error("Executor::addGroup: cannot modify topology while running");
        }
        if (groups_.size() >= kMaxGroups)
        {
            throw std::length_error("Executor::addGroup: maximum execution group count reached");
        }
        validateGroupOption(opt);

        const std::size_t new_id = groups_.size();
        auto group = std::make_unique<exec_group_state_t>();
        group->option = std::move(opt);
        exec_group_state_t* raw = group.get();
        groups_.push_back(std::move(group));
        group_ptrs_[new_id].store(raw, std::memory_order_release);
        group_count_.store(groups_.size(), std::memory_order_release);
        return new_id;
    }

    inline void Executor::addNodeLocked(Node& node, const NodeExecOption& opt)
    {
        if (state_ != ExecutorState::Idle)
        {
            throw std::logic_error("Executor::addNode: cannot modify topology while running");
        }
        if (opt.group_id >= groups_.size())
        {
            throw std::invalid_argument("Executor::addNode: group_id out of range");
        }
        if (!details::isValidExecMode(opt.mode))
        {
            throw std::invalid_argument("Executor::addNode: invalid ExecMode");
        }
        if (opt.period < osal::Duration::zero())
        {
            throw std::invalid_argument("Executor::addNode: period must be non-negative");
        }
        for (const auto& existing : nodes_)
        {
            if (existing->node == &node)
            {
                throw std::invalid_argument("Executor::addNode: node is already registered");
            }
        }

        exec_group_state_t& group = *groups_[opt.group_id];
        if (node.isSelfDriven())
        {
            if (opt.mode != ExecMode::Supervised)
            {
                throw std::invalid_argument(
                    "Executor::addNode: self-driven node must use ExecMode::Supervised"
                );
            }
        }
        else if (opt.mode == ExecMode::Periodic)
        {
            if (opt.period <= osal::Duration::zero())
            {
                throw std::invalid_argument(
                    "Executor::addNode: Periodic mode requires strictly positive period"
                );
            }
            if (group.option.spin_tail >= opt.period)
            {
                throw std::invalid_argument(
                    "Executor::addNode: group spin_tail must be strictly less than node period"
                );
            }
            if (group.option.wait_strategy == WaitStrategy::PeriodicTimer && !group.slots.empty()
                && group.slots[0U].managed->period != opt.period)
            {
                throw std::invalid_argument(
                    "Executor::addNode: PeriodicTimer group requires identical periods"
                );
            }
        }
        else if (opt.mode == ExecMode::EventDriven
                 && group.option.wait_strategy == WaitStrategy::PeriodicTimer)
        {
            throw std::invalid_argument(
                "Executor::addNode: EventDriven mode requires WaitStrategy::WaitSet"
            );
        }

        auto rec = std::make_unique<managed_node_t>();
        rec->node = &node;
        rec->group_id = opt.group_id;
        rec->mode = opt.mode;
        rec->period = opt.period;
        rec->priority_order = opt.priority_order;
        rec->registration_index = nodes_.size();
        managed_node_t* raw = rec.get();
        nodes_.push_back(std::move(rec));
        node_count_.store(nodes_.size(), std::memory_order_release);

        if (opt.mode != ExecMode::Supervised)
        {
            group.slots.push_back(exec_node_slot_t { raw, {}, {} });
        }
    }

    inline void Executor::addNode(Node& node, NodeExecOption opt)
    {
        std::lock_guard<std::mutex> lock(control_mtx_);
        addNodeLocked(node, opt);
    }

    inline Node& Executor::addNode(Node::Ptr node, NodeExecOption opt)
    {
        if (node == nullptr)
        {
            throw std::invalid_argument("Executor::addNode: node pointer must not be null");
        }
        std::lock_guard<std::mutex> lock(control_mtx_);
        addNodeLocked(*node, opt);
        Node& ref = *node;
        owned_nodes_.push_back(std::move(node));
        return ref;
    }

    inline void Executor::addTriggerLocked(
        std::size_t group_id,
        int fd,
        osal::EventMask mask,
        osal::Event* event,
        Node& node
    )
    {
        if (state_ != ExecutorState::Idle)
        {
            throw std::logic_error("Executor: cannot modify triggers while running");
        }
        if (group_id >= groups_.size())
        {
            throw std::invalid_argument("Executor: trigger group_id out of range");
        }

        exec_group_state_t& group = *groups_[group_id];
        if (group.option.wait_strategy == WaitStrategy::PeriodicTimer)
        {
            throw std::invalid_argument(
                "Executor: fd/event triggers require WaitStrategy::WaitSet"
            );
        }

        bool found_in_group = false;
        for (const exec_node_slot_t& slot : group.slots)
        {
            if (slot.managed->node == &node)
            {
                found_in_group = true;
                break;
            }
        }
        if (!found_in_group)
        {
            throw std::invalid_argument(
                "Executor: trigger target node must be a non-supervised node in group_id"
            );
        }

        if (fd == group.stop_event.getFD())
        {
            throw std::invalid_argument("Executor: fd conflicts with internal stop event");
        }
        for (const exec_fd_trigger_t& trig : group.triggers)
        {
            if (trig.fd == fd)
            {
                throw std::invalid_argument("Executor: trigger fd already registered in group");
            }
        }
        if (1U + group.triggers.size() >= kMaxWaitEntries)
        {
            throw std::length_error("Executor: group wait set capacity reached");
        }

        group.triggers.push_back(exec_fd_trigger_t { fd, mask, event, &node, 0U });
    }

    inline void Executor::addEventTrigger(std::size_t group_id, osal::Event& event, Node& node)
    {
        if (!event.valid())
        {
            throw std::invalid_argument("Executor::addEventTrigger: event must be valid");
        }
        std::lock_guard<std::mutex> lock(control_mtx_);
        addTriggerLocked(group_id, event.getFD(), osal::EventMask::Readable, &event, node);
    }

    inline void
    Executor::addFDTrigger(std::size_t group_id, int fd, osal::EventMask mask, Node& node)
    {
        if (fd < 0)
        {
            throw std::invalid_argument("Executor::addFDTrigger: fd must be non-negative");
        }
        constexpr osal::EventMask kInputMask =
            osal::EventMask::Readable | osal::EventMask::Writable | osal::EventMask::Priority;
        if (!osal::hasAny(mask, kInputMask))
        {
            throw std::invalid_argument(
                "Executor::addFDTrigger: mask must include Readable, Writable, or Priority"
            );
        }
        std::lock_guard<std::mutex> lock(control_mtx_);
        addTriggerLocked(group_id, fd, mask, nullptr, node);
    }

    inline void Executor::addMaintenance(osal::Duration period, MaintenanceCallback callback)
    {
        if (period <= osal::Duration::zero())
        {
            throw std::invalid_argument(
                "Executor::addMaintenance: period must be strictly positive"
            );
        }
        if (!callback)
        {
            throw std::invalid_argument("Executor::addMaintenance: callback must not be empty");
        }
        std::lock_guard<std::mutex> lock(control_mtx_);
        if (state_ != ExecutorState::Idle)
        {
            throw std::logic_error("Executor::addMaintenance: cannot register while running");
        }
        maintenance_tasks_.push_back(maintenance_task_t { period, std::move(callback), {} });
    }

    inline bool Executor::hasMaintenanceWorkLocked() const noexcept
    {
        if (!maintenance_tasks_.empty())
        {
            return true;
        }
        for (const auto& rec : nodes_)
        {
            if (rec->mode == ExecMode::Supervised || rec->node->hasLifecycleService())
            {
                return true;
            }
        }
        return false;
    }

    inline bool Executor::canRunInlineLocked() const noexcept
    {
        if (groups_.size() != 1U)
        {
            return false;
        }
        if (groups_[0U]->option.wait_strategy == WaitStrategy::WaitSet)
        {
            return true;
        }
        return !hasMaintenanceWorkLocked();
    }

    inline void Executor::registerLifecycleServices(
        osal::WaitSet<kMaxWaitEntries>& target_wait_set,
        std::vector<managed_node_t*>& out_nodes,
        std::size_t base_tag,
        const char* overflow_message
    )
    {
        for (auto& rec : nodes_)
        {
            if (!rec->node->hasLifecycleService())
            {
                continue;
            }
            const int fd = rec->node->getLifecycleServiceWaitFD();
            const std::size_t idx = out_nodes.size();
            if (!target_wait_set.addFD(
                    fd,
                    osal::EventMask::Readable,
                    static_cast<std::uint64_t>(base_tag + idx)
                ))
            {
                throw std::length_error(overflow_message);
            }
            out_nodes.push_back(rec.get());
        }
    }

    inline void Executor::freezeTopologyLocked(bool inline_maintenance)
    {
        supervised_nodes_.clear();
        maint_lifecycle_nodes_.clear();
        maint_wait_set_.clear();

        for (auto& rec : nodes_)
        {
            rec->fault_handled.store(false, std::memory_order_relaxed);
            if (rec->mode == ExecMode::Supervised)
            {
                supervised_nodes_.push_back(rec.get());
            }
        }

        for (auto& group_ptr : groups_)
        {
            exec_group_state_t& group = *group_ptr;
            group.group_stopped.store(false, std::memory_order_relaxed);
            group.stop_event.reset();
            group.inline_lifecycle_nodes.clear();
            group.wait_set.clear();

            std::sort(
                group.slots.begin(),
                group.slots.end(),
                [](const exec_node_slot_t& lhs, const exec_node_slot_t& rhs) {
                    if (lhs.managed->priority_order != rhs.managed->priority_order)
                    {
                        return lhs.managed->priority_order < rhs.managed->priority_order;
                    }
                    return lhs.managed->registration_index < rhs.managed->registration_index;
                }
            );

            for (exec_fd_trigger_t& trig : group.triggers)
            {
                for (std::size_t idx = 0U; idx < group.slots.size(); ++idx)
                {
                    if (group.slots[idx].managed->node == trig.target_node)
                    {
                        trig.slot_index = idx;
                        break;
                    }
                }
            }

            if (group.option.wait_strategy == WaitStrategy::WaitSet)
            {
                group.wait_set.add(group.stop_event, 0ULL);
                for (std::size_t i = 0U; i < group.triggers.size(); ++i)
                {
                    const exec_fd_trigger_t& trig = group.triggers[i];
                    group.wait_set.addFD(trig.fd, trig.mask, 1ULL + i);
                }
            }
        }

        if (inline_maintenance)
        {
            exec_group_state_t& group0 = *groups_[0U];
            registerLifecycleServices(
                group0.wait_set,
                group0.inline_lifecycle_nodes,
                1U + group0.triggers.size(),
                "Executor: inline WaitSet capacity exceeded by LifecycleService fds"
            );
        }
        else if (hasMaintenanceWorkLocked())
        {
            maint_wait_set_.add(maint_stop_event_, 0ULL);
            registerLifecycleServices(
                maint_wait_set_,
                maint_lifecycle_nodes_,
                1U,
                "Executor: maintenance WaitSet capacity exceeded by LifecycleService fds"
            );
        }
    }

    inline void Executor::initializeNodesLocked()
    {
        for (std::size_t i = 0U; i < nodes_.size(); ++i)
        {
            Node& node = *nodes_[i]->node;
            const LifecycleState st = node.getState();
            if (st == LifecycleState::Ready)
            {
                continue;
            }
            if (st != LifecycleState::Constructed)
            {
                shutdownNodesRange(i);
                throw std::runtime_error(
                    std::string("Executor: node '") + std::string(node.getName())
                    + "' cannot initialize from state " + std::string(toString(st))
                );
            }
            const TransitionResult res = node.initialize();
            if (!res.ok())
            {
                shutdownNodesRange(i);
                throw std::runtime_error(
                    std::string("Executor: failed to initialize node '")
                    + std::string(node.getName()) + "' (" + std::string(toString(res.status)) + ")"
                );
            }
        }
    }

    inline void Executor::startNodesLocked()
    {
        for (std::size_t i = 0U; i < nodes_.size(); ++i)
        {
            Node& node = *nodes_[i]->node;
            const TransitionResult res = node.start();
            if (!res.ok())
            {
                throw std::runtime_error(
                    std::string("Executor: failed to start node '") + std::string(node.getName())
                    + "' (" + std::string(toString(res.status)) + ")"
                );
            }
        }
    }

    inline void Executor::shutdownNodesRange(std::size_t count) noexcept
    {
        for (std::size_t i = count; i > 0U; --i)
        {
            Node& node = *nodes_[i - 1U]->node;
            if (node.isRunning())
            {
                (void)node.stop();
            }
            if (!node.isFinished())
            {
                (void)node.shutdown();
            }
        }
    }

    inline void Executor::teardownAllNodes() noexcept
    {
        shutdownNodesRange(nodes_.size());
    }

    inline void Executor::joinThreads(
        std::vector<osal::Thread>& workers,
        osal::Thread& maintenance
    ) noexcept
    {
        for (osal::Thread& thread : workers)
        {
            if (thread.joinable())
            {
                thread.join();
            }
        }
        workers.clear();

        if (maintenance.joinable())
        {
            maintenance.join();
        }
    }

    inline void Executor::stopAndJoinLocked(
        std::unique_lock<std::mutex>& lock,
        bool teardown_nodes
    ) noexcept
    {
        state_ = ExecutorState::Stopping;
        running_.store(false, std::memory_order_release);
        std::vector<osal::Thread> workers_to_join = std::move(worker_threads_);
        worker_threads_.clear();
        osal::Thread maint_to_join = std::move(maintenance_thread_);
        lock.unlock();

        joinThreads(workers_to_join, maint_to_join);
        if (teardown_nodes)
        {
            teardownAllNodes();
        }

        lock.lock();
        owned_tids_.clear();
        state_ = ExecutorState::Idle;
        stop_done_cv_.notify_all();
    }

    inline bool Executor::isCallerOwnedThreadLocked() const noexcept
    {
        const pid_t self = osal::this_thread::getTID();
        if (inline_mode_ && inline_tid_ == self)
        {
            return true;
        }
        for (const pid_t tid : owned_tids_)
        {
            if (tid == self)
            {
                return true;
            }
        }
        return false;
    }

    inline void Executor::start()
    {
        std::unique_lock<std::mutex> lock(control_mtx_);
        if (state_ != ExecutorState::Idle)
        {
            throw std::logic_error("Executor::start: executor is already active");
        }

        inline_mode_ = false;
        inline_tid_ = 0;
        owned_tids_.clear();

        stop_requested_.store(false, std::memory_order_relaxed);
        launch_ready_.store(false, std::memory_order_relaxed);
        launch_event_.reset();
        spin_stop_event_.reset();
        maint_stop_event_.reset();

        bool nodes_initialized = false;
        try
        {
            freezeTopologyLocked(false);
            initializeNodesLocked();
            nodes_initialized = true;

            worker_threads_.reserve(groups_.size());
            owned_tids_.reserve(groups_.size() + 1U);
            for (auto& group_ptr : groups_)
            {
                exec_group_state_t& group = *group_ptr;
                worker_threads_.emplace_back(
                    [this, &group]() { runWorkerEntry(group); },
                    group.option.thread_option
                );
                owned_tids_.push_back(worker_threads_.back().getTID());
            }

            if (hasMaintenanceWorkLocked())
            {
                maintenance_thread_ = osal::Thread(
                    [this]() { runMaintenanceEntry(); },
                    option_.maintenance_thread_option
                );
                owned_tids_.push_back(maintenance_thread_.getTID());
            }

            startNodesLocked();
        } catch (...)
        {
            requestStop();
            stopAndJoinLocked(lock, nodes_initialized);
            throw;
        }

        running_.store(true, std::memory_order_release);
        state_ = ExecutorState::Running;
        launch_ready_.store(true, std::memory_order_release);
        launch_event_.notify();
    }

    inline void Executor::spin()
    {
        bool run_inline = false;
        {
            std::unique_lock<std::mutex> lock(control_mtx_);
            if (state_ != ExecutorState::Idle)
            {
                throw std::logic_error("Executor::spin: executor is already active");
            }
            run_inline = canRunInlineLocked();
            if (run_inline)
            {
                inline_mode_ = true;
                inline_tid_ = osal::this_thread::getTID();
                stop_requested_.store(false, std::memory_order_relaxed);

                const bool inline_maint =
                    groups_[0U]->option.wait_strategy == WaitStrategy::WaitSet;
                bool nodes_initialized = false;
                try
                {
                    freezeTopologyLocked(inline_maint);
                    if (!(groups_[0U]->option.thread_option == osal::ThreadOption {}))
                    {
                        osal::this_thread::setOption(groups_[0U]->option.thread_option);
                    }
                    initializeNodesLocked();
                    nodes_initialized = true;
                    startNodesLocked();
                } catch (...)
                {
                    state_ = ExecutorState::Stopping;
                    running_.store(false, std::memory_order_release);
                    lock.unlock();
                    if (nodes_initialized)
                    {
                        teardownAllNodes();
                    }
                    lock.lock();
                    inline_mode_ = false;
                    inline_tid_ = 0;
                    state_ = ExecutorState::Idle;
                    stop_done_cv_.notify_all();
                    throw;
                }

                running_.store(true, std::memory_order_release);
                state_ = ExecutorState::Running;
            }
        }

        if (run_inline)
        {
            const bool inline_maint = groups_[0U]->option.wait_strategy == WaitStrategy::WaitSet;
            runGroupLoop(*groups_[0U], inline_maint);

            {
                std::lock_guard<std::mutex> lock(control_mtx_);
                state_ = ExecutorState::Stopping;
                running_.store(false, std::memory_order_release);
            }
            teardownAllNodes();
            {
                std::lock_guard<std::mutex> lock(control_mtx_);
                inline_mode_ = false;
                inline_tid_ = 0;
                state_ = ExecutorState::Idle;
                stop_done_cv_.notify_all();
            }
            return;
        }

        start();
        while (!stop_requested_.load(std::memory_order_acquire))
        {
            (void)spin_stop_event_.wait();
        }
        stop();
    }

    inline void Executor::requestStop() noexcept
    {
        stop_requested_.store(true, std::memory_order_release);
        spin_stop_event_.notify();
        maint_stop_event_.notify();

        const std::size_t count = group_count_.load(std::memory_order_acquire);
        const std::size_t limit = count < kMaxGroups ? count : kMaxGroups;
        for (std::size_t i = 0U; i < limit; ++i)
        {
            exec_group_state_t* group = group_ptrs_[i].load(std::memory_order_acquire);
            if (group != nullptr)
            {
                group->stop_event.notify();
            }
        }
    }

    inline void Executor::stop() noexcept
    {
        requestStop();

        std::unique_lock<std::mutex> lock(control_mtx_);
        if (state_ == ExecutorState::Idle)
        {
            return;
        }
        if (isCallerOwnedThreadLocked())
        {
            return;
        }
        if (inline_mode_ || state_ == ExecutorState::Stopping)
        {
            stop_done_cv_.wait(lock, [this]() { return state_ == ExecutorState::Idle; });
            return;
        }

        stopAndJoinLocked(lock, true);
    }

    inline bool Executor::isRunning() const noexcept
    {
        return running_.load(std::memory_order_acquire);
    }

    inline bool Executor::isStopRequested() const noexcept
    {
        return stop_requested_.load(std::memory_order_acquire);
    }

    inline std::size_t Executor::getGroupCount() const noexcept
    {
        return group_count_.load(std::memory_order_acquire);
    }

    inline std::size_t Executor::getNodeCount() const noexcept
    {
        return node_count_.load(std::memory_order_acquire);
    }

    inline ExecutorGroupStats Executor::getGroupStats(std::size_t group_id) const noexcept
    {
        if (group_id >= kMaxGroups)
        {
            return ExecutorGroupStats {};
        }
        const exec_group_state_t* group = group_ptrs_[group_id].load(std::memory_order_acquire);
        if (group == nullptr)
        {
            return ExecutorGroupStats {};
        }
        return ExecutorGroupStats {
            group->cycle_count.load(std::memory_order_relaxed),
            group->overrun_count.load(std::memory_order_relaxed),
            group->max_jitter_ns.load(std::memory_order_relaxed),
            group->max_cycle_ns.load(std::memory_order_relaxed),
            osal::PageFaultStats {
                group->minor_faults.load(std::memory_order_relaxed),
                group->major_faults.load(std::memory_order_relaxed),
            },
        };
    }

    inline void Executor::resetStats() noexcept
    {
        const std::size_t count = group_count_.load(std::memory_order_acquire);
        const std::size_t limit = count < kMaxGroups ? count : kMaxGroups;
        for (std::size_t i = 0U; i < limit; ++i)
        {
            exec_group_state_t* group = group_ptrs_[i].load(std::memory_order_acquire);
            if (group == nullptr)
            {
                continue;
            }
            group->cycle_count.store(0ULL, std::memory_order_relaxed);
            group->overrun_count.store(0ULL, std::memory_order_relaxed);
            group->max_jitter_ns.store(0LL, std::memory_order_relaxed);
            group->max_cycle_ns.store(0LL, std::memory_order_relaxed);
            group->minor_faults.store(0LL, std::memory_order_relaxed);
            group->major_faults.store(0LL, std::memory_order_relaxed);
            group->stats_reset_epoch.fetch_add(1ULL, std::memory_order_release);
        }
    }

    inline bool Executor::waitLaunchGate(osal::Event& lane_stop_event) noexcept
    {
        osal::WaitSet<2> gate_wait;
        gate_wait.add(launch_event_, 1ULL);
        gate_wait.add(lane_stop_event, 0ULL);

        for (;;)
        {
            if (stop_requested_.load(std::memory_order_acquire))
            {
                return false;
            }
            if (launch_ready_.load(std::memory_order_acquire))
            {
                return true;
            }
            (void)gate_wait.wait();
        }
    }

    inline void Executor::runWorkerEntry(exec_group_state_t& group) noexcept
    {
        if (!waitLaunchGate(group.stop_event))
        {
            return;
        }
        runGroupLoop(group, false);
    }

    inline void Executor::runMaintenanceEntry() noexcept
    {
        if (!waitLaunchGate(maint_stop_event_))
        {
            return;
        }
        runMaintenanceLoop();
    }

    inline void Executor::runGroupLoop(exec_group_state_t& group, bool inline_maintenance) noexcept
    {
        if (group.option.wait_strategy == WaitStrategy::PeriodicTimer)
        {
            runPeriodicTimerGroup(group);
            return;
        }
        runWaitSetGroup(group, inline_maintenance);
    }

    inline bool Executor::shouldStopGroup(const exec_group_state_t& group) const noexcept
    {
        return stop_requested_.load(std::memory_order_acquire)
            || group.group_stopped.load(std::memory_order_acquire);
    }

    inline void Executor::spinWaitUntil(
        const exec_group_state_t& group,
        osal::MonotonicTimePoint target
    ) const noexcept
    {
        while (!shouldStopGroup(group) && osal::MonotonicTimePoint::now() < target)
        {
            osal::details::cpuRelax();
        }
    }

    inline void Executor::stepSlot(exec_node_slot_t& slot, const osal::TickInfo& info) noexcept
    {
        (void)slot.managed->node->step(info);
        checkNodeFault(*slot.managed);
    }

    inline void Executor::processLifecycleNode(managed_node_t& rec) noexcept
    {
        rec.node->processLifecycleService(option_.lifecycle_service_batch);
        checkNodeFault(rec);
    }

    inline osal::WaitResult Executor::waitForDeadline(
        osal::WaitSet<kMaxWaitEntries>& wait_set,
        bool has_deadline,
        osal::MonotonicTimePoint before_wait,
        osal::MonotonicTimePoint earliest
    ) noexcept
    {
        if (!has_deadline)
        {
            return wait_set.wait();
        }
        if (before_wait >= earliest)
        {
            return wait_set.tryWait();
        }
        return wait_set.waitUntil(earliest);
    }

    inline void Executor::dispatchPeriodicTimerCycle(
        exec_group_state_t& group,
        const osal::TickInfo& info,
        std::uint64_t& local_reset_epoch,
        osal::PageFaultStats& baseline_faults
    ) noexcept
    {
        const osal::MonotonicTimePoint cycle_start = osal::MonotonicTimePoint::now();
        for (exec_node_slot_t& slot : group.slots)
        {
            stepSlot(slot, info);
            if (shouldStopGroup(group))
            {
                break;
            }
        }
        const std::int64_t raw_cycle =
            (osal::MonotonicTimePoint::now() - cycle_start).nanoseconds();
        updateGroupStats(
            group,
            info.missed_ticks,
            details::absInt64(info.jitter().nanoseconds()),
            raw_cycle > 0LL ? raw_cycle : 0LL,
            local_reset_epoch,
            baseline_faults
        );
    }

    inline void Executor::updateMaintenanceDeadline(
        bool& has_deadline,
        osal::MonotonicTimePoint& earliest,
        osal::MonotonicTimePoint next_supervise
    ) const noexcept
    {
        for (const maintenance_task_t& task : maintenance_tasks_)
        {
            if (!has_deadline || task.next_wakeup < earliest)
            {
                earliest = task.next_wakeup;
                has_deadline = true;
            }
        }
        if (!supervised_nodes_.empty() && (!has_deadline || next_supervise < earliest))
        {
            earliest = next_supervise;
            has_deadline = true;
        }
    }

    inline void Executor::runDueMaintenance(
        osal::MonotonicTimePoint now,
        osal::MonotonicTimePoint& next_supervise
    ) noexcept
    {
        for (maintenance_task_t& task : maintenance_tasks_)
        {
            if (now < task.next_wakeup)
            {
                continue;
            }
            details::advancePeriodicDeadline(task.next_wakeup, task.period, now);
            try
            {
                task.callback();
            } catch (...)
            {
                requestStop();
                return;
            }
            if (stop_requested_.load(std::memory_order_acquire))
            {
                return;
            }
        }
        if (!supervised_nodes_.empty() && now >= next_supervise)
        {
            details::advancePeriodicDeadline(
                next_supervise,
                option_.maintenance_poll_period,
                now
            );
            checkSupervisedFaults();
        }
    }

    inline void Executor::checkNodeFault(managed_node_t& rec) noexcept
    {
        if (!rec.node->isFaulted())
        {
            rec.fault_handled.store(false, std::memory_order_relaxed);
            return;
        }
        if (!rec.fault_handled.exchange(true, std::memory_order_acq_rel))
        {
            applyFaultPolicy(rec.group_id);
        }
    }

    inline void Executor::applyFaultPolicy(std::size_t group_id) noexcept
    {
        exec_group_state_t* group = group_ptrs_[group_id].load(std::memory_order_acquire);
        switch (group->option.fault_policy)
        {
            case FaultPolicy::Isolate:
                return;
            case FaultPolicy::StopGroup:
                group->group_stopped.store(true, std::memory_order_release);
                group->stop_event.notify();
                return;
            case FaultPolicy::ShutdownAll:
                requestStop();
                return;
        }
    }

    inline void Executor::checkSupervisedFaults() noexcept
    {
        for (managed_node_t* rec : supervised_nodes_)
        {
            checkNodeFault(*rec);
            if (stop_requested_.load(std::memory_order_acquire))
            {
                return;
            }
        }
    }

    inline void Executor::updateGroupStats(
        exec_group_state_t& group,
        std::uint64_t missed_ticks,
        std::int64_t jitter_ns,
        std::int64_t cycle_ns,
        std::uint64_t& local_reset_epoch,
        osal::PageFaultStats& baseline_faults
    ) noexcept
    {
        const std::uint64_t epoch = group.stats_reset_epoch.load(std::memory_order_acquire);
        if (epoch != local_reset_epoch)
        {
            local_reset_epoch = epoch;
            baseline_faults = osal::this_thread::getPageFaultsNum();
        }

        group.cycle_count.fetch_add(1ULL, std::memory_order_relaxed);
        if (missed_ticks > 0ULL)
        {
            group.overrun_count.fetch_add(missed_ticks, std::memory_order_relaxed);
        }
        if (jitter_ns > 0LL)
        {
            details::updateAtomicMax(group.max_jitter_ns, jitter_ns);
        }
        if (cycle_ns > 0LL)
        {
            details::updateAtomicMax(group.max_cycle_ns, cycle_ns);
        }

        const osal::PageFaultStats current = osal::this_thread::getPageFaultsNum();
        const std::int64_t minor_delta = current.minor_faults - baseline_faults.minor_faults;
        const std::int64_t major_delta = current.major_faults - baseline_faults.major_faults;
        group.minor_faults.store(minor_delta > 0LL ? minor_delta : 0LL, std::memory_order_relaxed);
        group.major_faults.store(major_delta > 0LL ? major_delta : 0LL, std::memory_order_relaxed);
    }

    inline void Executor::runPeriodicTimerGroup(exec_group_state_t& group) noexcept
    {
        if (group.slots.empty())
        {
            while (!shouldStopGroup(group))
            {
                (void)group.stop_event.wait();
            }
            return;
        }

        const osal::Duration period = group.slots[0U].managed->period;
        const osal::Duration spin_tail = group.option.spin_tail;
        std::uint64_t local_reset_epoch = group.stats_reset_epoch.load(std::memory_order_acquire);
        osal::PageFaultStats baseline_faults = osal::this_thread::getPageFaultsNum();

        if (spin_tail == osal::Duration::zero())
        {
            osal::PeriodicTimer timer(period);
            while (!shouldStopGroup(group))
            {
                const osal::TickInfo info = timer.wait();
                if (shouldStopGroup(group))
                {
                    break;
                }
                dispatchPeriodicTimerCycle(group, info, local_reset_epoch, baseline_faults);
            }
            return;
        }

        osal::MonotonicTimePoint last_wakeup = osal::MonotonicTimePoint::now();
        osal::MonotonicTimePoint next_wakeup = last_wakeup + period;

        while (!shouldStopGroup(group))
        {
            const osal::MonotonicTimePoint expected = next_wakeup;
            const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
            osal::MonotonicTimePoint actual = now;
            std::uint64_t missed = 0ULL;

            if (now < expected)
            {
                const osal::MonotonicTimePoint sleep_target = expected - spin_tail;
                if (now < sleep_target)
                {
                    osal::sleepUntil(sleep_target);
                }
                spinWaitUntil(group, expected);
                if (shouldStopGroup(group))
                {
                    break;
                }
                actual = osal::MonotonicTimePoint::now();
                next_wakeup = expected + period;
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

            const osal::TickInfo info { expected, actual, actual - last_wakeup, missed };
            last_wakeup = actual;
            dispatchPeriodicTimerCycle(group, info, local_reset_epoch, baseline_faults);
        }
    }

    inline void
    Executor::runWaitSetGroup(exec_group_state_t& group, bool inline_maintenance) noexcept
    {
        const osal::MonotonicTimePoint anchor = osal::MonotonicTimePoint::now();
        for (exec_node_slot_t& slot : group.slots)
        {
            if (slot.managed->mode == ExecMode::Periodic)
            {
                slot.last_wakeup = anchor;
                slot.next_wakeup = anchor + slot.managed->period;
            }
            else
            {
                slot.last_wakeup = osal::MonotonicTimePoint::epoch();
            }
        }

        osal::MonotonicTimePoint next_supervise = anchor + option_.maintenance_poll_period;
        if (inline_maintenance)
        {
            for (maintenance_task_t& task : maintenance_tasks_)
            {
                task.next_wakeup = anchor + task.period;
            }
        }

        std::uint64_t local_reset_epoch = group.stats_reset_epoch.load(std::memory_order_acquire);
        osal::PageFaultStats baseline_faults = osal::this_thread::getPageFaultsNum();
        const std::size_t trigger_count = group.triggers.size();
        const osal::Duration spin_tail = group.option.spin_tail;

        while (!shouldStopGroup(group))
        {
            bool has_deadline = false;
            osal::MonotonicTimePoint earliest = osal::MonotonicTimePoint::max();

            for (const exec_node_slot_t& slot : group.slots)
            {
                if (slot.managed->mode == ExecMode::Periodic
                    && (!has_deadline || slot.next_wakeup < earliest))
                {
                    earliest = slot.next_wakeup;
                    has_deadline = true;
                }
            }

            if (inline_maintenance)
            {
                updateMaintenanceDeadline(has_deadline, earliest, next_supervise);
            }

            const osal::MonotonicTimePoint before_wait = osal::MonotonicTimePoint::now();
            osal::WaitResult wait_res {};

            if (has_deadline && before_wait < earliest && spin_tail > osal::Duration::zero())
            {
                const osal::MonotonicTimePoint sleep_target = earliest - spin_tail;
                wait_res = before_wait < sleep_target ? group.wait_set.waitUntil(sleep_target)
                                                      : group.wait_set.tryWait();
                if (wait_res.status == osal::WaitStatus::Timeout && !shouldStopGroup(group))
                {
                    spinWaitUntil(group, earliest);
                    wait_res = group.wait_set.tryWait();
                }
            }
            else
            {
                wait_res = waitForDeadline(group.wait_set, has_deadline, before_wait, earliest);
            }

            if (shouldStopGroup(group))
            {
                break;
            }

            bool ran_dispatch = false;
            std::uint64_t cycle_missed = 0ULL;
            std::int64_t cycle_max_jitter = 0LL;
            const osal::MonotonicTimePoint cycle_start = osal::MonotonicTimePoint::now();

            if (wait_res.status == osal::WaitStatus::Ready)
            {
                for (const osal::ReadyEvent& ev : wait_res.events)
                {
                    if (ev.tag == 0ULL)
                    {
                        continue;
                    }

                    const std::size_t idx = static_cast<std::size_t>(ev.tag - 1ULL);
                    if (idx < trigger_count)
                    {
                        exec_fd_trigger_t& trig = group.triggers[idx];
                        if (trig.event != nullptr)
                        {
                            (void)trig.event->tryWait();
                        }
                        exec_node_slot_t& slot = group.slots[trig.slot_index];
                        const osal::MonotonicTimePoint now_ev = osal::MonotonicTimePoint::now();
                        const osal::Duration dt =
                            slot.last_wakeup == osal::MonotonicTimePoint::epoch()
                            ? osal::Duration::zero()
                            : (now_ev - slot.last_wakeup);
                        slot.last_wakeup = now_ev;
                        stepSlot(slot, osal::TickInfo { now_ev, now_ev, dt, 0ULL });
                        ran_dispatch = true;
                        if (shouldStopGroup(group))
                        {
                            break;
                        }
                    }
                    else if (inline_maintenance)
                    {
                        const std::size_t lc_idx = idx - trigger_count;
                        if (lc_idx < group.inline_lifecycle_nodes.size())
                        {
                            processLifecycleNode(*group.inline_lifecycle_nodes[lc_idx]);
                            if (shouldStopGroup(group))
                            {
                                break;
                            }
                        }
                    }
                }
            }

            if (shouldStopGroup(group))
            {
                break;
            }

            const osal::MonotonicTimePoint now_periodic = osal::MonotonicTimePoint::now();
            for (exec_node_slot_t& slot : group.slots)
            {
                if (slot.managed->mode != ExecMode::Periodic || now_periodic < slot.next_wakeup)
                {
                    continue;
                }

                const osal::MonotonicTimePoint expected = slot.next_wakeup;
                const std::int64_t late_ns = (now_periodic - expected).nanoseconds();
                const std::int64_t period_ns = slot.managed->period.nanoseconds();
                std::uint64_t missed = 0ULL;

                if (before_wait >= expected)
                {
                    const std::int64_t advance = (late_ns / period_ns) + 1LL;
                    missed = static_cast<std::uint64_t>(advance);
                    slot.next_wakeup = expected + slot.managed->period * advance;
                }
                else if (late_ns >= period_ns)
                {
                    const std::int64_t skip = late_ns / period_ns;
                    missed = static_cast<std::uint64_t>(skip);
                    slot.next_wakeup = expected + slot.managed->period * (skip + 1LL);
                }
                else
                {
                    slot.next_wakeup = expected + slot.managed->period;
                }

                const osal::TickInfo info {
                    expected,
                    now_periodic,
                    now_periodic - slot.last_wakeup,
                    missed,
                };
                slot.last_wakeup = now_periodic;

                if (missed > cycle_missed)
                {
                    cycle_missed = missed;
                }
                const std::int64_t abs_jitter = details::absInt64(info.jitter().nanoseconds());
                if (abs_jitter > cycle_max_jitter)
                {
                    cycle_max_jitter = abs_jitter;
                }

                stepSlot(slot, info);
                ran_dispatch = true;
                if (shouldStopGroup(group))
                {
                    break;
                }
            }

            if (ran_dispatch)
            {
                const std::int64_t raw_cycle =
                    (osal::MonotonicTimePoint::now() - cycle_start).nanoseconds();
                updateGroupStats(
                    group,
                    cycle_missed,
                    cycle_max_jitter,
                    raw_cycle > 0LL ? raw_cycle : 0LL,
                    local_reset_epoch,
                    baseline_faults
                );
            }

            if (inline_maintenance && !shouldStopGroup(group))
            {
                runDueMaintenance(osal::MonotonicTimePoint::now(), next_supervise);
            }
        }
    }

    inline void Executor::runMaintenanceLoop() noexcept
    {
        const osal::MonotonicTimePoint anchor = osal::MonotonicTimePoint::now();
        for (maintenance_task_t& task : maintenance_tasks_)
        {
            task.next_wakeup = anchor + task.period;
        }
        osal::MonotonicTimePoint next_supervise = anchor + option_.maintenance_poll_period;

        while (!stop_requested_.load(std::memory_order_acquire))
        {
            bool has_deadline = false;
            osal::MonotonicTimePoint earliest = osal::MonotonicTimePoint::max();
            updateMaintenanceDeadline(has_deadline, earliest, next_supervise);

            const osal::WaitResult wait_res = waitForDeadline(
                maint_wait_set_,
                has_deadline,
                osal::MonotonicTimePoint::now(),
                earliest
            );

            if (stop_requested_.load(std::memory_order_acquire))
            {
                break;
            }

            if (wait_res.status == osal::WaitStatus::Ready)
            {
                for (const osal::ReadyEvent& ev : wait_res.events)
                {
                    if (ev.tag == 0ULL)
                    {
                        continue;
                    }
                    const std::size_t idx = static_cast<std::size_t>(ev.tag - 1ULL);
                    if (idx < maint_lifecycle_nodes_.size())
                    {
                        processLifecycleNode(*maint_lifecycle_nodes_[idx]);
                        if (stop_requested_.load(std::memory_order_acquire))
                        {
                            break;
                        }
                    }
                }
            }

            if (stop_requested_.load(std::memory_order_acquire))
            {
                break;
            }

            runDueMaintenance(osal::MonotonicTimePoint::now(), next_supervise);
        }
    }

} // namespace core
} // namespace mar

#endif //! IMPL__CORE__EXECUTOR_IMPL_HPP
