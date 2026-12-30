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

#ifndef CORE__NODE_HPP
#define CORE__NODE_HPP

// C++ standard library
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <source_location>
#include <string>
#include <string_view>

// miniAWARCH library
#include "miniawarch/comm/ipc/service.hpp"
#include "miniawarch/core/lifecycle.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/logger.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
namespace osal {
    class Event;
} // namespace osal

/***
 * @brief core runtime layer for node lifecycle, execution, and diagnostics
 */
namespace core {
    namespace details {
        struct node_access_t;
    } // namespace details
    /***
     * @brief command verb accepted by the optional local IPC `LifecycleService`
     */
    enum class LifecycleCommand : std::uint8_t {
        /***
         * @brief query current `LifecycleSnapshot` and `isSafeState()` without transitioning
         */
        GetState = 0U,

        /***
         * @brief request `LifecycleTransition::Initialize`
         */
        Initialize = 1U,

        /***
         * @brief request `LifecycleTransition::Start`
         */
        Start = 2U,

        /***
         * @brief request `LifecycleTransition::Stop`
         */
        Stop = 3U,

        /***
         * @brief request `LifecycleTransition::Recover`
         */
        Recover = 4U,

        /***
         * @brief request `LifecycleTransition::Fault` (invokes `enterSafeState()` and `onError()`)
         */
        Fault = 5U,

        /***
         * @brief request `LifecycleTransition::Shutdown`
         */
        Shutdown = 6U,
    };

    /***
     * @brief format a `LifecycleCommand` value as an ASCII name
     * @param command lifecycle command enum value
     * @return static string view naming `command`, or `"Unknown"`
     */
    [[nodiscard]] constexpr std::string_view toString(LifecycleCommand command) noexcept;

    /***
     * @brief fixed 8-byte POD request payload for `LifecycleService`
     */
    struct LifecycleServiceRequest {
        /***
         * @brief requested lifecycle query or transition command
         */
        LifecycleCommand command { LifecycleCommand::GetState };

        /***
         * @brief explicit zero-initialized padding for deterministic wire layout
         */
        std::uint8_t reserved[7] {};

        /***
         * @brief compare semantic request fields (ignoring reserved padding bytes)
         */
        [[nodiscard]] constexpr bool operator==(const LifecycleServiceRequest& other) const noexcept
        {
            return command == other.command;
        }
    };

    static_assert(
        sizeof(LifecycleServiceRequest) == 8U,
        "LifecycleServiceRequest must occupy 8 bytes"
    );
    static_assert(
        alignof(LifecycleServiceRequest) == 1U,
        "LifecycleServiceRequest must have 1-byte alignment"
    );
    static_assert(offsetof(LifecycleServiceRequest, command) == 0U);
    static_assert(offsetof(LifecycleServiceRequest, reserved) == 1U);
    static_assert(
        comm::ipc::ServicePayloadCpt<LifecycleServiceRequest>,
        "LifecycleServiceRequest must satisfy ServicePayloadCpt"
    );

    /***
     * @brief fixed 24-byte POD response payload for `LifecycleService`
     */
    struct LifecycleServiceResponse {
        /***
         * @brief settled `LifecycleSnapshot` observed after serving the command
         */
        LifecycleSnapshot snapshot {};

        /***
         * @brief transition outcome (`TransitionStatus::Succeeded` for `GetState`)
         */
        TransitionStatus status { TransitionStatus::Succeeded };

        /***
         * @brief node safety indicator returned by `Node::isSafeState()`
         */
        bool safe_state { true };

        /***
         * @brief explicit zero-initialized padding for deterministic wire layout
         */
        std::uint8_t reserved[6] {};

        /***
         * @brief compare semantic response fields (ignoring reserved padding bytes)
         */
        [[nodiscard]] constexpr bool operator==(
            const LifecycleServiceResponse& other
        ) const noexcept
        {
            return snapshot == other.snapshot && status == other.status
                && safe_state == other.safe_state;
        }
    };

    static_assert(
        sizeof(LifecycleServiceResponse) == 24U,
        "LifecycleServiceResponse must occupy 24 bytes"
    );
    static_assert(
        alignof(LifecycleServiceResponse) == 8U,
        "LifecycleServiceResponse must be 8-byte aligned"
    );
    static_assert(offsetof(LifecycleServiceResponse, snapshot) == 0U);
    static_assert(offsetof(LifecycleServiceResponse, status) == 16U);
    static_assert(offsetof(LifecycleServiceResponse, safe_state) == 17U);
    static_assert(offsetof(LifecycleServiceResponse, reserved) == 18U);
    static_assert(
        comm::ipc::ServicePayloadCpt<LifecycleServiceResponse>,
        "LifecycleServiceResponse must satisfy ServicePayloadCpt"
    );

    /***
     * @brief local IPC service specification for querying and driving a `Node`'s `Lifecycle`
     */
    struct LifecycleService {
        /***
         * @brief default relative service name resolved to `"<node_name>/lifecycle"`
         */
        static constexpr std::string_view kName = "lifecycle";

        /***
         * @brief request payload type
         */
        using Request = LifecycleServiceRequest;

        /***
         * @brief response payload type
         */
        using Response = LifecycleServiceResponse;
    };

    static_assert(
        comm::ipc::ServiceSpecCpt<LifecycleService>,
        "LifecycleService must satisfy ServiceSpecCpt"
    );
} // namespace core

namespace comm {
    namespace layout {
        template<>
        struct TypeTag<core::LifecycleSnapshot> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.core.LifecycleSnapshot";
            }
        };

        template<>
        struct TypeTag<core::LifecycleServiceRequest> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.core.LifecycleServiceRequest";
            }
        };

        template<>
        struct TypeTag<core::LifecycleServiceResponse> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.core.LifecycleServiceResponse";
            }
        };
    } // namespace layout
} // namespace comm

namespace core {

    /***
     * @brief per-node execution counter and duration snapshot
     */
    struct NodeStats {
        /***
         * @brief total `step()` invocations whose `tick()` returned normally
         */
        std::uint64_t tick_count { 0ULL };

        /***
         * @brief most recent completed `tick()` duration in nanoseconds
         */
        std::int64_t last_tick_ns { 0LL };

        /***
         * @brief maximum observed `tick()` duration in nanoseconds since construction or reset
         */
        std::int64_t max_tick_ns { 0LL };

        /***
         * @brief compare two node statistics snapshots for equality
         */
        [[nodiscard]] constexpr bool operator==(const NodeStats&) const noexcept = default;
    };

    /***
     * @brief startup options for `Node`
     */
    struct NodeOption {
        /***
         * @brief optional non-owning diagnostic logger (`nullptr` disables node logging)
         */
        utils::Logger* logger { nullptr };

        /***
         * @brief optional immutable startup YAML configuration owned by the node
         */
        std::optional<utils::YAMLConfig> config {};

        /***
         * @brief bind a local IPC `ServiceServer<LifecycleService>` on construction
         */
        bool enable_lifecycle_service { false };

        /***
         * @brief explicit lifecycle service path override (empty defaults to
         *        `"<node_name>/lifecycle"`)
         */
        std::string lifecycle_service_name {};

        /***
         * @brief socket capacity and payload bounds when `enable_lifecycle_service` is `true`
         */
        comm::ipc::ServiceServer<LifecycleService>::Option lifecycle_service_option {};
    };

    /***
     * @brief base node composing `Lifecycle`, safety hooks, timing, optional `YAMLConfig`,
     *        optional `Logger*`, and optional local `LifecycleService`
     * @details provides virtual lifecycle hooks over `Lifecycle`. Subclasses own their
     *          `Publisher`, `Subscriber`, and `ServiceServer` instances directly as members.
     *          Entering `Faulted` drops `isRunning()` first, invokes `enterSafeState()`, and
     *          then invokes `onError()`. Destroying a `Node` never invokes user callbacks.
     */
    class Node {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<Node>;

        /***
         * @brief callable signature for callback-driven nodes
         */
        using TickCallback = std::function<void(const osal::TickInfo&)>;

        /***
         * @brief construct a node with a validated hierarchical `name` and optional `opt`
         * @param name hierarchical node name (for example `"controller"` or `"arm/motor"`)
         * @param opt startup configuration, optional logger, and optional lifecycle IPC service
         * @throw std::invalid_argument invalid node name or invalid lifecycle service options
         * @throw std::system_error lifecycle service socket bind failure when enabled
         */
        explicit Node(std::string_view name, NodeOption opt = {});

        /***
         * @brief construct a callback-driven node delegating default hooks to user callbacks
         * @param name hierarchical node name
         * @param callbacks lifecycle transition callbacks invoked by the default virtual hooks
         * @param on_tick optional callback invoked by the default `tick()` implementation
         * @param opt startup configuration, optional logger, and optional lifecycle IPC service
         * @throw std::invalid_argument invalid node name or invalid lifecycle service options
         * @throw std::system_error lifecycle service socket bind failure when enabled
         */
        Node(
            std::string_view name,
            Lifecycle::Callbacks callbacks,
            TickCallback on_tick = {},
            NodeOption opt = {}
        );

        /***
         * @brief destroy the node without invoking user lifecycle callbacks
         */
        virtual ~Node() noexcept = default;

        Node(const Node&) = delete;
        Node& operator=(const Node&) = delete;
        Node(Node&&) = delete;
        Node& operator=(Node&&) = delete;

        /***
         * @brief execute `trans` serially through the underlying `Lifecycle` machine
         */
        [[nodiscard]] TransitionResult transition(LifecycleTransition trans);

        /***
         * @brief attempt `trans` without blocking on another active transition
         */
        [[nodiscard]] TransitionResult tryTransition(LifecycleTransition trans);

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Initialize)`
         */
        [[nodiscard]] TransitionResult initialize();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Start)`
         */
        [[nodiscard]] TransitionResult start();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Stop)`
         */
        [[nodiscard]] TransitionResult stop();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Recover)`
         */
        [[nodiscard]] TransitionResult recover();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Fault)`
         */
        [[nodiscard]] TransitionResult fault();

        /***
         * @brief convenience wrapper for `transition(LifecycleTransition::Shutdown)`
         */
        [[nodiscard]] TransitionResult shutdown();

        /***
         * @brief return the immutable validated node name
         */
        [[nodiscard]] std::string_view getName() const noexcept;

        /***
         * @brief return read-only access to the underlying `Lifecycle` machine
         */
        [[nodiscard]] const Lifecycle& getLifecycle() const noexcept;

        /***
         * @brief atomically load a tear-free `{state, trans_state, initialized, epoch}` snapshot
         */
        [[nodiscard]] LifecycleSnapshot getSnapshot() const noexcept;

        /***
         * @brief load the current primary `LifecycleState`
         */
        [[nodiscard]] LifecycleState getState() const noexcept;

        /***
         * @brief load the active transition verb, or `LifecycleTransition::None` when settled
         */
        [[nodiscard]] LifecycleTransition getTransState() const noexcept;

        /***
         * @brief check whether the node is actively running and settled
         */
        [[nodiscard]] bool isRunning() const noexcept;

        /***
         * @brief check whether any lifecycle transition callback is currently executing
         */
        [[nodiscard]] bool isTransitioning() const noexcept;

        /***
         * @brief check whether runtime resources are currently initialized
         */
        [[nodiscard]] bool isInitialized() const noexcept;

        /***
         * @brief check whether the node is in `LifecycleState::Faulted`
         */
        [[nodiscard]] bool isFaulted() const noexcept;

        /***
         * @brief check whether the node is in `LifecycleState::Finished`
         */
        [[nodiscard]] bool isFinished() const noexcept;

        /***
         * @brief load the monotonic lifecycle publication epoch
         */
        [[nodiscard]] std::uint64_t getEpoch() const noexcept;

        /***
         * @brief load the count of completed valid lifecycle transitions
         */
        [[nodiscard]] std::uint64_t getTransitionCount() const noexcept;

        /***
         * @brief load the count of lifecycle fault events and callback exceptions
         */
        [[nodiscard]] std::uint64_t getErrorCount() const noexcept;

        /***
         * @brief query whether the node reports itself in a safe state (defaults to `true`)
         */
        [[nodiscard]] inline virtual bool isSafeState() const noexcept;

        /***
         * @brief query whether this node drives its own execution thread (defaults to `false`)
         */
        [[nodiscard]] inline virtual bool isSelfDriven() const noexcept;

        /***
         * @brief execute one gated `tick(info)` cycle when `isRunning()` is `true`
         * @param info timing observation supplied by the driving loop or caller
         * @return `true` if `tick(info)` executed without faulting; `false` if not running or if
         *         an uncaught exception or direct `fault()` call transitioned the node into
         *         `Faulted`
         * @details lock-free and heap-free on the normal running path; any uncaught exception from
         *          `tick()` triggers `fault()` (`enterSafeState()` then `onError()`) and emits an
         *          `ERROR` log when a logger is attached.
         */
        [[nodiscard]] bool step(const osal::TickInfo& info) noexcept;

        /***
         * @brief read a relaxed snapshot of completed tick count and execution timing
         */
        [[nodiscard]] NodeStats getStats() const noexcept;

        /***
         * @brief reset tick count and execution timing counters to zero
         */
        void resetStats() noexcept;

        /***
         * @brief resolve a relative or root-global (`'/'`-prefixed) hierarchical topic/service path
         * @param path relative path (prefixed with `<node_name>/`) or leading-`'/'` global path
         * @return validated hierarchical path without leading or trailing `'/'`
         * @throw std::invalid_argument empty path, invalid segment, or unsupported characters
         */
        [[nodiscard]] std::string resolveName(std::string_view path) const;

        /***
         * @brief check whether a startup `YAMLConfig` snapshot is attached
         */
        [[nodiscard]] bool hasConfig() const noexcept;

        /***
         * @brief access the immutable startup `YAMLConfig` snapshot
         * @throw std::logic_error when no configuration was provided in `NodeOption`
         */
        [[nodiscard]] const utils::YAMLConfig& getConfig() const;

        /***
         * @brief return pointer to the immutable startup `YAMLConfig`, or `nullptr` if absent
         */
        [[nodiscard]] const utils::YAMLConfig* tryGetConfig() const noexcept;

        /***
         * @brief return the currently attached non-owning logger pointer (`nullptr` if silent)
         */
        [[nodiscard]] utils::Logger* getLogger() const noexcept;

        /***
         * @brief attach or clear the non-owning logger pointer atomically
         */
        void setLogger(utils::Logger* logger) noexcept;

        /***
         * @brief check whether the optional local IPC `LifecycleService` is active
         */
        [[nodiscard]] bool hasLifecycleService() const noexcept;

        /***
         * @brief get the single aggregated `epoll` descriptor of `LifecycleService` for `WaitSet`
         * @return non-negative fd when enabled and running, or `-1` otherwise
         */
        [[nodiscard]] int getLifecycleServiceWaitFD() const noexcept;

        /***
         * @brief get the bound service name of `LifecycleService` (empty when disabled)
         */
        [[nodiscard]] std::string_view getLifecycleServiceName() const noexcept;

        /***
         * @brief accept and dispatch up to `max_batch` pending `LifecycleService` requests without
         *        blocking
         * @param max_batch maximum requests handled in this call
         * @return number of requests processed (`0` when disabled)
         */
        std::size_t processLifecycleService(std::size_t max_batch = 8U) noexcept;

    protected:
        /***
         * @brief resource initialization hook (`Constructed -> Ready`; defaults to `true`)
         */
        inline virtual bool onInit();

        /***
         * @brief execution enablement hook (`Ready -> Running`; defaults to `true`)
         */
        inline virtual bool onStart();

        /***
         * @brief primary per-cycle execution hook invoked by `step()` while `Running`
         */
        inline virtual void tick(const osal::TickInfo& info);

        /***
         * @brief output pause hook (`Running -> Ready`; defaults to no-op)
         */
        inline virtual void onStop();

        /***
         * @brief resource release hook (`-> Finished`, strictly gated by `isInitialized()`)
         */
        inline virtual void onShutdown();

        /***
         * @brief safety mitigation hook invoked ahead of `onError()` whenever entering `Faulted`
         */
        inline virtual void enterSafeState();

        /***
         * @brief fault handling hook receiving the state active immediately before fault entry
         */
        inline virtual void onError(LifecycleState prev_state);

        /***
         * @brief recovery hook (`Faulted -> Ready/Constructed`; defaults to `false`)
         */
        inline virtual bool onRecover();

        /***
         * @brief post-transition observer invoked under the lifecycle lock after every valid
         *        transition settles
         */
        inline virtual void onTransition(const TransitionResult& result);

        /***
         * @brief internal framework extension hook invoked before `onInit()` during `Initialize`
         * @details used by derived runtime classes to prepare execution primitives before user
         *          resources are acquired
         */
        inline virtual bool onBeforeInit();

        /***
         * @brief internal framework rollback hook invoked when `onInit()` or `onAfterInit()`
         *        returns `false` or throws after `onBeforeInit()` succeeded
         */
        inline virtual void onInitRollback() noexcept;

        /***
         * @brief internal framework extension hook invoked after `onInit()` returns `true`
         */
        inline virtual bool onAfterInit();

        /***
         * @brief internal framework extension hook invoked before `onStop()` after `isRunning()`
         *        has turned `false`
         */
        inline virtual void onBeforeStop();

        /***
         * @brief internal framework extension hook invoked before `enterSafeState()` and
         *        `onError()` after `isRunning()` has turned `false`
         */
        inline virtual void onBeforeError(LifecycleState prev_state);

        /***
         * @brief internal framework extension hook invoked before `onShutdown()` during teardown
         */
        inline virtual void onBeforeShutdown();

        /***
         * @brief internal framework extension hook invoked at the end of external
         *        `transition(Stop)` or `transition(Shutdown)` calls (including `stop()`,
         *        `shutdown()`, and `LifecycleService` requests) once `isFinished()` holds,
         *        allowing self-driven subclasses to join exited workers
         */
        inline virtual void onAfterShutdown() noexcept;

        /***
         * @brief internal framework extension hook invoked after settling and before
         *        `onTransition()`
         */
        inline virtual void onAfterTransition(const TransitionResult& result);

        /***
         * @brief emit a zero-heap log event tagged with `getName()` when a logger is attached
         */
        void log(
            utils::LogLevel::level lvl,
            std::string_view msg,
            const std::source_location& loc = std::source_location::current()
        ) const noexcept;

    private:
        friend struct details::node_access_t;

        /***
         * @brief build the internal `Lifecycle::Callbacks` forwarding table bound to `this`
         */
        [[nodiscard]] Lifecycle::Callbacks makeLifecycleBridge();

        /***
         * @brief handle one incoming local IPC `LifecycleService` request
         */
        [[nodiscard]] comm::ipc::ServiceResult<LifecycleServiceResponse>
        handleLifecycleRequest(const LifecycleServiceRequest& req);

        /***
         * @brief initialize optional local IPC `LifecycleService` from validated `NodeOption`
         */
        void initLifecycleService(const NodeOption& opt);

        static constexpr std::size_t kMaxTlsStepFrames = 32U;

        struct tls_step_frame_t {
            const Node* node { nullptr };
            bool deferred_fault { false };
            bool self_faulted { false };
        };

        struct tls_step_frames_t {
            std::array<tls_step_frame_t, kMaxTlsStepFrames> entries {};
            std::size_t count { 0U };
        };

        class step_execution_guard_t {
        public:
            explicit step_execution_guard_t(Node& self) noexcept;
            ~step_execution_guard_t() noexcept;

            step_execution_guard_t(const step_execution_guard_t&) = delete;
            step_execution_guard_t& operator=(const step_execution_guard_t&) = delete;

            [[nodiscard]] bool acquired() const noexcept
            {
                return acquired_;
            }

            [[nodiscard]] bool deferredFault() const noexcept
            {
                return slot_index_ < kMaxTlsStepFrames
                    && tls_step_frames_.entries[slot_index_].deferred_fault;
            }

            [[nodiscard]] bool selfFaulted() const noexcept
            {
                return slot_index_ < kMaxTlsStepFrames
                    && tls_step_frames_.entries[slot_index_].self_faulted;
            }

        private:
            Node& self_;
            std::size_t slot_index_ { kMaxTlsStepFrames };
            bool acquired_ { false };
        };

        class step_drain_guard_t {
        public:
            explicit step_drain_guard_t(Node& self) noexcept;
            ~step_drain_guard_t() noexcept;

            step_drain_guard_t(const step_drain_guard_t&) = delete;
            step_drain_guard_t& operator=(const step_drain_guard_t&) = delete;

        private:
            Node& self_;
            bool owns_drain_ { false };
        };

        [[nodiscard]] std::uint64_t selfStepDepth() const noexcept;
        void recordInTickFault(LifecycleTransition trans, const TransitionResult& res) noexcept;

        static constexpr std::uint64_t kStepDrainBit = std::uint64_t { 1 } << 63U;

        static thread_local tls_step_frames_t tls_step_frames_;

        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free
                && std::atomic<std::int64_t>::is_always_lock_free
                && std::atomic<utils::Logger*>::is_always_lock_free,
            "Node hot-path statistics and logger pointer atomics must be lock-free"
        );

        /***
         * @brief lock-free quiescent gate (MSB: draining flag; low 63 bits: in-flight `step()`)
         */
        alignas(utils::kCacheLineSize) std::atomic<std::uint64_t> step_gate_ { 0ULL };

        /***
         * @brief completed `step()` count, aligned to isolate hot-path stats and `logger_`
         */
        alignas(utils::kCacheLineSize) std::atomic<std::uint64_t> tick_count_ { 0ULL };

        /***
         * @brief most recent completed `tick()` duration in nanoseconds
         */
        std::atomic<std::int64_t> last_tick_ns_ { 0LL };

        /***
         * @brief maximum observed `tick()` duration in nanoseconds
         */
        std::atomic<std::int64_t> max_tick_ns_ { 0LL };

        /***
         * @brief non-owning diagnostic logger pointer (`nullptr` when silent)
         */
        std::atomic<utils::Logger*> logger_ { nullptr };

        /***
         * @brief cold-path mutex synchronizing `transition_wakeup_` updates and notifications
         */
        std::mutex transition_wakeup_mtx_ {};

        /***
         * @brief optional non-owning event notified after successful lifecycle transitions
         */
        osal::Event* transition_wakeup_ { nullptr };

        /***
         * @brief embedded lifecycle state machine (64-byte aligned internally)
         */
        Lifecycle lifecycle_;

        /***
         * @brief optional immutable startup YAML configuration
         */
        std::optional<utils::YAMLConfig> config_ {};

        /***
         * @brief optional user lifecycle callbacks invoked by default virtual hooks
         */
        Lifecycle::Callbacks user_callbacks_ {};

        /***
         * @brief optional tick callback invoked by the default `tick()` hook
         */
        TickCallback user_tick_ {};

        /***
         * @brief optional local IPC server bound when `NodeOption::enable_lifecycle_service` is set
         */
        comm::ipc::ServiceServer<LifecycleService>::Ptr lifecycle_service_ {};
    };

} // namespace core

using core::LifecycleCommand;
using core::LifecycleService;
using core::LifecycleServiceRequest;
using core::LifecycleServiceResponse;
using core::Node;
using core::NodeOption;
using core::NodeStats;
using core::toString;
} // namespace mar

#include "miniawarch/impl/core/node_impl.hpp"

#endif //! CORE__NODE_HPP
