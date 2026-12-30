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

#ifndef CORE__EXECUTOR_HPP
#define CORE__EXECUTOR_HPP

// C++ standard library
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

// POSIX headers
#include <sys/types.h>

// miniAWARCH library
#include "miniawarch/core/node.hpp"
#include "miniawarch/impl/core/rt_loop_utils_impl.hpp"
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
     * @brief scheduling dispatch mode assigned to a node registered in `Executor`
     */
    enum class ExecMode : std::uint8_t {
        /***
         * @brief phase-locked periodic `step()` scheduling at `NodeExecOption::period`
         */
        Periodic = 0U,

        /***
         * @brief event-driven `step()` scheduling triggered by registered `Event` or fd readiness
         */
        EventDriven = 1U,

        /***
         * @brief lifecycle and fault supervision only; `Executor` never calls `step()` on this node
         */
        Supervised = 2U,
    };

    /***
     * @brief underlying wait mechanism used by an execution group lane
     */
    enum class WaitStrategy : std::uint8_t {
        /***
         * @brief `osal::WaitSet` multiplexer supporting multi-rate periodic timers and fd triggers
         */
        WaitSet = 0U,

        /***
         * @brief interruptible `CLOCK_MONOTONIC` `timerfd` multiplexed with `stop_event` for
         *        single-rate periodic loops
         */
        PeriodicTimer = 1U,
    };

    /***
     * @brief fault containment action applied when a node enters `LifecycleState::Faulted`
     */
    enum class FaultPolicy : std::uint8_t {
        /***
         * @brief isolate the faulted node while keeping sibling nodes and groups running
         */
        Isolate = 0U,

        /***
         * @brief stop the faulted node's execution group while peer groups keep running
         */
        StopGroup = 1U,

        /***
         * @brief request immediate stop of all execution groups and maintenance lanes
         */
        ShutdownAll = 2U,
    };

    /***
     * @brief format an `ExecMode` value as an ASCII name
     * @param mode execution mode enum value
     * @return static string view naming `mode`, or `"Unknown"`
     */
    [[nodiscard]] constexpr std::string_view toString(ExecMode mode) noexcept;

    /***
     * @brief format a `WaitStrategy` value as an ASCII name
     * @param strategy wait strategy enum value
     * @return static string view naming `strategy`, or `"Unknown"`
     */
    [[nodiscard]] constexpr std::string_view toString(WaitStrategy strategy) noexcept;

    /***
     * @brief format a `FaultPolicy` value as an ASCII name
     * @param policy fault policy enum value
     * @return static string view naming `policy`, or `"Unknown"`
     */
    [[nodiscard]] constexpr std::string_view toString(FaultPolicy policy) noexcept;

    /***
     * @brief configuration for one isolated execution group lane
     */
    struct ExecGroupOption {
        /***
         * @brief human-readable group name for diagnostics
         */
        std::string name {};

        /***
         * @brief Linux thread policy, priority, affinity, stack size, and prefault options
         */
        osal::ThreadOption thread_option {};

        /***
         * @brief wait primitive driving this execution group
         */
        WaitStrategy wait_strategy { WaitStrategy::WaitSet };

        /***
         * @brief containment action taken when any node assigned to this group faults
         */
        FaultPolicy fault_policy { FaultPolicy::Isolate };

        /***
         * @brief optional short busy-spin tail (`>= 0`, strictly less than periodic node periods)
         */
        osal::Duration spin_tail {};

        /***
         * @brief sample thread page-fault counters every N dispatch cycles (`0` skips per-cycle
         *        `getrusage(RUSAGE_THREAD)` and captures the delta on group stop unless reset
         *        with no subsequent cycle)
         */
        std::uint64_t page_fault_sample_interval { 0ULL };
    };

    /***
     * @brief per-node scheduling options passed to `Executor::addNode()`
     */
    struct NodeExecOption {
        /***
         * @brief target execution group index (`0` selects the built-in default group)
         */
        std::size_t group_id { 0U };

        /***
         * @brief scheduling dispatch mode (`isSelfDriven()` nodes require `ExecMode::Supervised`)
         */
        ExecMode mode { ExecMode::Periodic };

        /***
         * @brief periodic cycle interval (must be strictly positive for `ExecMode::Periodic`)
         */
        osal::Duration period {};

        /***
         * @brief deterministic intra-group dispatch order (lower runs first; ties keep add order)
         */
        int priority_order { 0 };
    };

    /***
     * @brief top-level configuration for `Executor`
     */
    struct ExecutorOption {
        /***
         * @brief options for the built-in default execution group (`group_id == 0`)
         */
        ExecGroupOption default_group {};

        /***
         * @brief thread options for the non-real-time maintenance lane in multi-lane execution
         */
        osal::ThreadOption maintenance_thread_option {};

        /***
         * @brief polling interval used to supervise `ExecMode::Supervised` nodes for faults
         */
        osal::Duration maintenance_poll_period { osal::Duration::fromMilliseconds(50) };

        /***
         * @brief maximum `LifecycleService` requests drained per readiness wakeup per node
         */
        std::size_t lifecycle_service_batch { 8U };
    };

    /***
     * @brief lock-free timing and page-fault telemetry snapshot for one execution group
     */
    struct ExecutorGroupStats {
        /***
         * @brief total dispatch cycles executed by this group since start or `resetStats()`
         */
        std::uint64_t cycle_count { 0ULL };

        /***
         * @brief cumulative missed periodic phase-grid slots observed by this group
         */
        std::uint64_t overrun_count { 0ULL };

        /***
         * @brief maximum absolute periodic wakeup jitter in nanoseconds
         */
        std::int64_t max_jitter_ns { 0LL };

        /***
         * @brief maximum cycle execution duration in nanoseconds
         */
        std::int64_t max_cycle_ns { 0LL };

        /***
         * @brief steady-state per-thread page-fault delta since group start or `resetStats()`
         */
        osal::PageFaultStats page_faults {};

        /***
         * @brief compare two execution group telemetry snapshots for equality
         */
        [[nodiscard]] constexpr bool operator==(const ExecutorGroupStats&) const noexcept = default;
    };

    /***
     * @brief static, zero-heap multi-group scheduler and lifecycle orchestrator for `Node`s
     * @details freezes all node, trigger, group, and maintenance registrations before entering
     *          the hot loop. Executes two-phase startup (`initialize()` in `0..N-1` order with
     *          reverse rollback on failure, thread startup handshake, then `start()` in `0..N-1`
     *          order) and reverse-order teardown (`stop()` then `shutdown()` in `N-1..0` order).
     *          A single-group `spin()` runs inline on the caller thread with zero extra threads
     *          when no maintenance work requires isolation (for example, a single `WaitSet` group
     *          with `SchedPolicy::FIFO` or `SchedPolicy::RR` alongside maintenance work runs in
     *          multi-lane mode so maintenance never executes on a real-time lane); multi-group
     *          configurations isolate each group onto its own `osal::Thread` and offload
     *          `LifecycleService`, maintenance callbacks, and `Supervised` fault checks to a
     *          non-real-time maintenance lane.
     */
    class Executor {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<Executor>;

        /***
         * @brief non-real-time periodic maintenance callback signature
         */
        using MaintenanceCallback = std::function<void()>;

        /***
         * @brief maximum execution groups supported by one `Executor` instance
         */
        static constexpr std::size_t kMaxGroups = 64U;

        /***
         * @brief maximum descriptors tracked by each group or maintenance `WaitSet`
         */
        static constexpr std::size_t kMaxWaitEntries = 32U;

        /***
         * @brief construct an `Executor` with a built-in default group (`group_id == 0`)
         * @param opt default group, maintenance thread, supervision period, and batch options
         * @throw std::invalid_argument invalid group option, thread option, period, or batch size
         * @throw std::system_error `eventfd(2)` or priority query failure
         */
        explicit Executor(ExecutorOption opt = {});

        /***
         * @brief stop execution, join all threads, shut down nodes in reverse order, and destroy
         *        owned `Node::Ptr` instances
         */
        ~Executor() noexcept;

        Executor(const Executor&) = delete;
        Executor& operator=(const Executor&) = delete;
        Executor(Executor&&) = delete;
        Executor& operator=(Executor&&) = delete;

        /***
         * @brief register an additional isolated execution group
         * @param opt scheduling, wait strategy, fault policy, and spin-tail options
         * @return assigned group index (`>= 1`)
         * @throw std::logic_error called while running
         * @throw std::length_error group count reached `kMaxGroups`
         * @throw std::invalid_argument invalid group or thread options
         * @throw std::system_error `eventfd(2)` or priority query failure
         */
        [[nodiscard]] std::size_t addGroup(ExecGroupOption opt);

        /***
         * @brief register a non-owning reference to a `Node` that must outlive this `Executor`
         * @param node node instance to orchestrate
         * @param opt group assignment, dispatch mode, period, and intra-group priority order
         * @throw std::logic_error called while running
         * @throw std::invalid_argument invalid group, duplicate node, incompatible mode/period,
         *                              or `spin_tail >= period`
         */
        void addNode(Node& node, NodeExecOption opt = {});

        /***
         * @brief transfer ownership of a `Node` into this `Executor` and register it
         * @param node non-null owning node pointer (destroyed after threads join and shutdown runs)
         * @param opt group assignment, dispatch mode, period, and intra-group priority order
         * @return reference to the registered node owned by this `Executor`
         * @throw std::logic_error called while running
         * @throw std::invalid_argument null pointer, invalid group, duplicate node, or
         *                              incompatible mode/period
         */
        Node& addNode(Node::Ptr node, NodeExecOption opt = {});

        /***
         * @brief bind an `osal::Event` readiness trigger in `group_id` to dispatch `node.step()`
         * @param group_id target `WaitStrategy::WaitSet` execution group
         * @param event live `Event` drained via `tryWait()` before invoking `node.step()`
         * @param node node previously registered in `group_id` (`Periodic` or `EventDriven`)
         * @throw std::logic_error called while running
         * @throw std::invalid_argument invalid group, invalid event, duplicate fd, node mismatch,
         *                              or `PeriodicTimer` group
         * @throw std::length_error wait set descriptor capacity reached
         */
        void addEventTrigger(std::size_t group_id, osal::Event& event, Node& node);

        /***
         * @brief bind a raw Linux file descriptor readiness trigger in `group_id` to `node.step()`
         * @param group_id target `WaitStrategy::WaitSet` execution group
         * @param fd non-negative file descriptor (read/drained by the node itself inside `tick()`)
         * @param mask non-empty input readiness bitmask (`Readable`, `Writable`, or `Priority`)
         * @param node node previously registered in `group_id` (`Periodic` or `EventDriven`)
         * @throw std::logic_error called while running
         * @throw std::invalid_argument invalid group, negative fd, empty/output-only mask,
         *                              duplicate fd, node mismatch, or `PeriodicTimer` group
         * @throw std::length_error wait set descriptor capacity reached
         */
        void addFDTrigger(std::size_t group_id, int fd, osal::EventMask mask, Node& node);

        /***
         * @brief register a periodic non-real-time maintenance callback
         * @param period strictly positive maintenance interval
         * @param callback non-empty callable executed on the maintenance lane (or inline `spin()`)
         * @throw std::logic_error called while running
         * @throw std::invalid_argument non-positive period or empty callback
         */
        void addMaintenance(osal::Duration period, MaintenanceCallback callback);

        /***
         * @brief freeze topology, initialize nodes, launch worker threads, start nodes, and return
         * @throw std::logic_error already running
         * @throw std::length_error descriptor count exceeds `kMaxWaitEntries`
         * @throw std::runtime_error any node fails `initialize()` or `start()` (with rollback)
         * @throw std::system_error thread creation or scheduling setup failure (with rollback)
         */
        void start();

        /***
         * @brief run until stopped, then join workers and shut down all nodes in reverse order
         * @details runs inline on the calling thread with zero extra threads when a single
         *          non-RT `WaitSet` group (or a standalone single group without maintenance,
         *          `LifecycleService`, or `Supervised` nodes) is configured; otherwise launches
         *          multi-lane execution via `start()` and blocks until `requestStop()`.
         * @throw std::logic_error already running
         * @throw std::length_error descriptor count exceeds `kMaxWaitEntries`
         * @throw std::runtime_error any node fails `initialize()` or `start()` (with rollback)
         * @throw std::system_error thread, timerfd, or option setup failure (with rollback)
         */
        void spin();

        /***
         * @brief async-signal-safe, lock-free stop request waking all active lanes immediately
         * @details preserves `errno`, performs no heap allocation, and acquires no locks.
         */
        void requestStop() noexcept;

        /***
         * @brief stop all active lanes, join all worker threads, and shut down nodes in reverse
         * @details idempotent; if invoked from a worker or inline `spin()` thread, signals stop
         *          without self-joining so teardown completes cleanly on unwind.
         */
        void stop() noexcept;

        /***
         * @brief check whether execution is currently active
         */
        [[nodiscard]] bool isRunning() const noexcept;

        /***
         * @brief check whether `requestStop()` has been signaled for the current or last run
         */
        [[nodiscard]] bool isStopRequested() const noexcept;

        /***
         * @brief return the total number of execution groups (including default group `0`)
         */
        [[nodiscard]] std::size_t getGroupCount() const noexcept;

        /***
         * @brief return the total number of registered nodes across all groups
         */
        [[nodiscard]] std::size_t getNodeCount() const noexcept;

        /***
         * @brief read a wait-free telemetry snapshot for `group_id` (zeroed if out of bounds)
         */
        [[nodiscard]] ExecutorGroupStats getGroupStats(std::size_t group_id = 0U) const noexcept;

        /***
         * @brief reset cycle, overrun, jitter, duration, and page-fault counters on all groups
         */
        void resetStats() noexcept;

    private:
        enum class ExecutorState : std::uint8_t {
            Idle = 0U,
            Running = 1U,
            Stopping = 2U,
        };

        struct managed_node_t {
            Node* node { nullptr };
            std::size_t group_id { 0U };
            ExecMode mode { ExecMode::Periodic };
            osal::Duration period {};
            int priority_order { 0 };
            std::size_t registration_index { 0U };
            std::atomic<bool> fault_handled { false };
        };

        struct exec_node_slot_t {
            managed_node_t* managed { nullptr };
            osal::MonotonicTimePoint next_wakeup {};
            osal::MonotonicTimePoint last_wakeup {};
        };

        struct exec_fd_trigger_t {
            int fd { -1 };
            osal::EventMask mask { osal::EventMask::Readable };
            osal::Event* event { nullptr };
            Node* target_node { nullptr };
            std::size_t slot_index { 0U };
        };

        struct maintenance_task_t {
            osal::Duration period {};
            MaintenanceCallback callback {};
            osal::MonotonicTimePoint next_wakeup {};
        };

        struct exec_group_state_t {
            details::rt_loop_telemetry_t telemetry {};
            std::atomic<bool> group_stopped { false };

            alignas(utils::kCacheLineSize) ExecGroupOption option {};
            osal::Event stop_event { osal::EventMode::Nonblock, 0U };
            details::scoped_timer_fd_t timer_fd {};
            std::vector<exec_node_slot_t> slots {};
            std::vector<exec_fd_trigger_t> triggers {};
            osal::WaitSet<kMaxWaitEntries> wait_set {};
            std::vector<managed_node_t*> inline_lifecycle_nodes {};
        };

        static_assert(
            std::atomic<bool>::is_always_lock_free
                && std::atomic<std::size_t>::is_always_lock_free
                && std::atomic<std::uint64_t>::is_always_lock_free
                && std::atomic<std::int64_t>::is_always_lock_free
                && std::atomic<exec_group_state_t*>::is_always_lock_free,
            "Executor hot-path and async-signal-safe atomics must be lock-free"
        );

        static void validateGroupOption(const ExecGroupOption& opt);
        void addNodeLocked(Node& node, const NodeExecOption& opt);
        void addTriggerLocked(
            std::size_t group_id,
            int fd,
            osal::EventMask mask,
            osal::Event* event,
            Node& node
        );
        [[nodiscard]] bool hasMaintenanceWorkLocked() const noexcept;
        [[nodiscard]] bool canRunInlineLocked() const noexcept;
        void freezeTopologyLocked(bool inline_maintenance);
        void initializeNodesLocked();
        void startNodesLocked();
        void shutdownNodesRange(std::size_t count) noexcept;
        void teardownAllNodes() noexcept;
        static void joinThreads(
            std::vector<osal::Thread>& workers,
            osal::Thread& maintenance
        ) noexcept;
        void stopAndJoinLocked(
            std::unique_lock<std::mutex>& lock,
            bool teardown_nodes
        ) noexcept;
        void registerLifecycleServices(
            osal::WaitSet<kMaxWaitEntries>& target_wait_set,
            std::vector<managed_node_t*>& out_nodes,
            std::size_t base_tag,
            const char* overflow_message
        );
        void processLifecycleNode(managed_node_t& rec) noexcept;
        [[nodiscard]] static osal::WaitResult waitForDeadline(
            osal::WaitSet<kMaxWaitEntries>& wait_set,
            bool has_deadline,
            osal::MonotonicTimePoint before_wait,
            osal::MonotonicTimePoint earliest
        ) noexcept;
        [[nodiscard]] bool isCallerOwnedThreadLocked() const noexcept;

        void runWorkerEntry(exec_group_state_t& group) noexcept;
        void runMaintenanceEntry() noexcept;
        [[nodiscard]] bool waitLaunchGate(osal::Event& lane_stop_event) noexcept;
        void runGroupLoop(exec_group_state_t& group, bool inline_maintenance) noexcept;
        void runPeriodicTimerGroup(exec_group_state_t& group) noexcept;
        void runWaitSetGroup(exec_group_state_t& group, bool inline_maintenance) noexcept;
        void runMaintenanceLoop() noexcept;

        [[nodiscard]] bool shouldStopGroup(const exec_group_state_t& group) const noexcept;
        void spinWaitUntil(
            const exec_group_state_t& group,
            osal::MonotonicTimePoint target
        ) const noexcept;
        void stepSlot(exec_node_slot_t& slot, const osal::TickInfo& info) noexcept;
        void syncRawTriggerStates(exec_group_state_t& group) noexcept;
        void dispatchPeriodicTimerCycle(
            exec_group_state_t& group,
            const osal::TickInfo& info,
            std::uint64_t& local_reset_epoch,
            std::uint64_t& local_cycle_counter,
            osal::PageFaultStats& baseline_faults
        ) noexcept;
        void updateMaintenanceDeadline(
            bool& has_deadline,
            osal::MonotonicTimePoint& earliest,
            osal::MonotonicTimePoint next_supervise
        ) const noexcept;
        void runDueMaintenance(
            osal::MonotonicTimePoint now,
            osal::MonotonicTimePoint& next_supervise
        ) noexcept;
        void checkNodeFault(managed_node_t& rec) noexcept;
        void applyFaultPolicy(std::size_t group_id) noexcept;
        void checkSupervisedFaults() noexcept;

        alignas(utils::kCacheLineSize) std::atomic<bool> running_ { false };
        std::atomic<bool> stop_requested_ { false };
        std::atomic<bool> launch_ready_ { false };
        std::atomic<std::size_t> group_count_ { 0U };
        std::atomic<std::size_t> node_count_ { 0U };

        std::array<std::atomic<exec_group_state_t*>, kMaxGroups> group_ptrs_ {};

        ExecutorOption option_ {};
        osal::Event launch_event_ { osal::EventMode::Nonblock, 0U };
        osal::Event spin_stop_event_ { osal::EventMode::Nonblock, 0U };
        osal::Event maint_stop_event_ { osal::EventMode::Nonblock, 0U };

        std::mutex control_mtx_ {};
        std::condition_variable stop_done_cv_ {};
        ExecutorState state_ { ExecutorState::Idle };
        bool inline_mode_ { false };
        pid_t inline_tid_ { 0 };

        std::vector<Node::Ptr> owned_nodes_ {};
        std::vector<std::unique_ptr<managed_node_t>> nodes_ {};
        std::vector<std::unique_ptr<exec_group_state_t>> groups_ {};
        std::vector<maintenance_task_t> maintenance_tasks_ {};
        std::vector<managed_node_t*> supervised_nodes_ {};
        std::vector<managed_node_t*> maint_lifecycle_nodes_ {};
        osal::WaitSet<kMaxWaitEntries> maint_wait_set_ {};
        std::vector<osal::Thread> worker_threads_ {};
        osal::Thread maintenance_thread_ {};
        std::vector<pid_t> owned_tids_ {};
    };

} // namespace core

using core::ExecGroupOption;
using core::ExecMode;
using core::Executor;
using core::ExecutorGroupStats;
using core::ExecutorOption;
using core::FaultPolicy;
using core::NodeExecOption;
using core::toString;
using core::WaitStrategy;
} // namespace mar

#include "miniawarch/impl/core/executor_impl.hpp"

#endif //! CORE__EXECUTOR_HPP
