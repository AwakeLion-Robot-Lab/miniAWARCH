# Core runtime design (`miniawarch-core`)

English | [简体中文](core.zh_CN.md) | [Design Index](README.md)

## Terminology

- **`LifecycleState`**: Five-value primary state enum (`Constructed`, `Ready`, `Running`, `Faulted`, `Finished`) aligned with scheduler-style execution states.
- **`trans_state` (`LifecycleTransition`)**: Orthogonal transition verb published while a lifecycle callback executes (`Initialize`, `Start`, `Stop`, `Recover`, `Fault`, `Shutdown`), or `None` when settled.
- **`LifecycleSnapshot`**: Fixed-layout 16-byte trivially copyable snapshot (`state`, `trans_state`, `initialized`, 5 zeroed `reserved` bytes, 48-bit `epoch`) satisfying `RawPODMessageCpt` for wait-free queries and IPC transfer.
- **Publication `epoch`**: Monotonically incremented 48-bit counter stored inside the packed atomic state word on every state or `trans_state` change.
- **`initialized` gate**: Boolean bit set only after `on_init` returns `true` and cleared when `Shutdown` settles to `Finished`, governing whether `on_shutdown` runs and whether `Recover` returns to `Ready` or `Constructed`.
- **Intrusive re-entrancy guard**: Thread-local linked list of stack-allocated frames (`details::lifecycle_reentry_guard_t`) that detects same-instance re-entrant calls without heap allocation.
- **`Node`**: Shallow virtual-hook base class composing `Lifecycle`, ordered safety mitigation (`enterSafeState()` before `onError()`), gated `step(const osal::TickInfo&)` timing stats (`NodeStats`), hierarchical `resolveName()`, optional `YAMLConfig`, optional non-owning `Logger*`, and optional local IPC `LifecycleService`.
- **`LifecycleService`**: Local `AF_UNIX` `SOCK_SEQPACKET` service specification (`LifecycleServiceRequest` 8 B, `LifecycleServiceResponse` 24 B) bound on demand under `"<node_name>/lifecycle"` (or an explicit override) for cross-process lifecycle queries and transitions.

## Overview

`miniawarch-core` composes `miniawarch-al`, `miniawarch-utils`, and `miniawarch-comm-ipc` into structured robotics runtime primitives, aggregated through [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp). Public symbols live in `mar::core` and are re-exported one hop into `mar::`:

- **Implemented**:
  - [core/lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) and [impl/core/lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp) provide the deterministic five-state `Lifecycle` machine for nodes, executors, and standalone device drivers.
  - [core/node.hpp](../../include/miniawarch/core/node.hpp) and [impl/core/node_impl.hpp](../../include/miniawarch/impl/core/node_impl.hpp) provide the composable base `Node`, `NodeOption`, `NodeStats`, and optional local IPC `LifecycleService`.
- **Planned (Phase 2)**: `core/rt_node.hpp` (`RTNode`), `core/executor.hpp` (`Executor`), and a lock-free double-buffered atomic parameter channel seeded from `YAMLConfig`.

The module boundary keeps `core/lifecycle.hpp` and `core/node.hpp` strictly generic: `Lifecycle` owns state transitions, tear-free hot-path snapshot reads, initialization gating, callback exception capture, and re-entrancy safety; `Node` binds virtual lifecycle hooks, ordered `enterSafeState()` fault mitigation, execution statistics, hierarchical path resolution, and optional config, logger, and lifecycle IPC plumbing. Subclasses own their `Publisher`, `Subscriber`, and `ServiceServer` instances directly as members. Hardware power-down actions, actuator zero-torque outputs, communication liveness probes (`isSessionOk()`, `tryReconnect()`), and mission policies live in downstream nodes and board adapters.

## Design thinking

### Five scheduler-style states with orthogonal `trans_state`

Real-time nodes need two distinct non-running phases before execution: uninitialized construction (`Constructed`) and initialized standby (`Ready`), where buffers, shared-memory handles, and peripherals are ready while outputs stay silent. During startup, a coordinator can initialize every node to `Ready` before enabling outputs with `Start`, and during a pause or fault, `Stop` or `Fault` halts outputs without tearing down allocated resources.

Encoding active transitions in an orthogonal `trans_state` field keeps the primary state enum at five values while giving observers exact visibility into every in-progress callback:

- **`isRunning()` requires a settled `Running` state (`state == Running && trans_state == None`)**: `Start` keeps `state == Ready` and publishes `trans_state == Start` while `on_start` executes, flipping to `(Running, None)` only after `on_start` returns `true`. Conversely, `Stop`, `Fault`, and `Shutdown` publish their transition verb before invoking callbacks, making `isRunning()` turn `false` immediately so real-time threads halt outputs ahead of teardown hooks.
- **Simple boolean and void callbacks**: Fallible forward hooks (`on_init`, `on_start`, `on_recover`) return `bool` (`on_init` and `on_start` default to `true`, `on_recover` defaults to `false`), while teardown and error hooks (`on_stop`, `on_shutdown`, `on_error(LifecycleState prev)`) return `void`.

### Single-word 64-bit `packed_state_` and cache-line isolation

High-rate control loops (500 Hz to 1 kHz) query `isRunning()` or `getSnapshot()` on every cycle while cold-path management calls (`initialize()`, `start()`, `stop()`, `fault()`, `shutdown()`) execute under a mutex. Storing `state`, `trans_state`, `initialized`, and `epoch` in separate variables would allow concurrent readers to observe torn combinations (for example, `Running` paired with a stale `epoch`), and placing hot atomics next to `transition_mtx_` would trigger cross-core false sharing.

`Lifecycle` packs `(state, trans_state, initialized, epoch)` into a single 64-bit `std::atomic<std::uint64_t>` (`packed_state_`) verified lock-free via `static_assert(std::atomic<std::uint64_t>::is_always_lock_free)`. Hot-path atomics (`packed_state_`, `transition_count_`, `error_count_`) occupy one `alignas(64)` cache line, while `transition_mtx_`, `name_`, and `callbacks_` occupy a separate `alignas(64)` cache line. Every state mutation stores with `memory_order_release`, and every hot query reads with `memory_order_acquire` in one instruction with zero locks and zero heap allocations.

### Strict `initialized` gate and zero-callback destruction

Running cleanup code on half-initialized devices or memory handles is a common source of crashes during bring-up failures. `Lifecycle` sets `initialized = true` strictly when `on_init` returns `true`:

- If `on_init` returns `false` or throws an exception, `Lifecycle` enters `Faulted` with `initialized = false` and invokes `on_error(Constructed)`.
- Calling `shutdown()` from `Constructed` or from a failed-init `Faulted` state skips `on_shutdown` completely and settles to `Finished`.
- Calling `shutdown()` from `Running` runs `on_stop` first (after `isRunning()` has turned `false`) and then `on_shutdown`.
- Calling `recover()` from `Faulted` returns to `Ready` when `initialized == true`, or back to `Constructed` when `initialized == false` so initialization can be retried cleanly.
- Destroying a `Lifecycle` object (`~Lifecycle() noexcept = default`) never invokes user callbacks, preventing virtual-dispatch or dangling-capture hazards when a subclass tears down.

### Zero-heap re-entrancy protection and exception capture

A user callback or transition observer that inadvertently calls back into the same `Lifecycle` instance would deadlock on `transition_mtx_`. `details::lifecycle_reentry_guard_t` links stack-allocated frames on a `thread_local` intrusive singly linked list keyed by `const void* owner`. Before acquiring `transition_mtx_`:

- `transition()` and `tryTransition()` detect same-instance re-entry and return `TransitionStatus::ReentrantCall` immediately with the unchanged snapshot.
- `setCallbacks()` and `setTransitionObserver()` detect same-instance re-entry and throw `std::logic_error`.
- Calling transitions on a distinct `Lifecycle` instance from inside a callback succeeds normally, enabling parent-child node orchestration.

Every transition callback executes inside a `try/catch (...)` wrapper that records thrown exceptions into `TransitionResult::exception` and `TransitionResult::error_exception` (rethrown on demand via `TransitionResult::rethrowIfException()`), guaranteeing deterministic state settlement even under callback failure.

### Shallow virtual `Node` with direct endpoint ownership and extension hooks

`Node` composes `Lifecycle` behind a single virtual-hook interface (`onInit()`, `onStart()`, `tick(const osal::TickInfo&)`, `onStop()`, `onShutdown()`, `enterSafeState()`, `onError(LifecycleState)`, `onRecover()`, `onTransition(const TransitionResult&)`) alongside a callback constructor (`Node(name, callbacks, on_tick, opt)`) for concise inline nodes. Subclasses declare their `Publisher`, `Subscriber`, `Blackboard`, and `ServiceServer` handles directly as member variables (`std::optional<Publisher<T>>` initialized inside `onInit()` and released inside `onShutdown()`), keeping full access to zero-copy `tryLoan()` / `tryBorrow()`, `tryView()`, and `WaitSet` descriptors.

Derived runtime classes (such as `RTNode`) extend lifecycle transitions through dedicated `protected` Template-Method hooks (`onAfterInit()`, `onBeforeStop()`, `onBeforeError()`, `onBeforeShutdown()`, `onAfterTransition()`, `isSelfDriven()`):

- `onInit()` executes first; only when it returns `true` does `onAfterInit()` run to start derived execution primitives before `Initialize` settles to `Ready`.
- `onBeforeStop()`, `onBeforeError()`, and `onBeforeShutdown()` execute after `isRunning()` has turned `false` and ahead of user teardown or error hooks.
- `onAfterTransition()` runs after the state settles and ahead of user `onTransition()`.

### Ordered `enterSafeState()` fault mitigation and exception-safe `step()`

Whenever `Node` enters `Faulted` (from explicit `fault()`, failed `initialize()`, callback exception, or an uncaught exception in `tick()`), `Lifecycle` drops `isRunning()` first and invokes the bridged error callback:

1. `onBeforeError(prev_state)` stops any derived execution machinery.
2. `enterSafeState()` runs inside a `try/catch (...)` guard so actuator disarming or safe output publication completes first; if `enterSafeState()` throws, the exception pointer is saved.
3. `onError(prev_state)` runs unconditionally for fault logging or recovery preparation.
4. Any exception saved from `enterSafeState()` is rethrown so `Lifecycle` records it in `TransitionResult::error_exception`.

`Node::step(const osal::TickInfo& info) noexcept` gates execution on `isRunning()`, invokes `tick(info)`, catches both `std::exception` and non-standard exceptions (logging at `LogLevel::level::ERROR` when a `Logger*` is attached and calling `fault()`), and records monotonic elapsed nanoseconds into cache-line-isolated relaxed atomics (`tick_count_`, `last_tick_ns_`, and CAS-updated `max_tick_ns_`).

### Shared path validation and optional config, logging, and IPC lifecycle service

Node names and `resolveName(path)` delegate hierarchical validation to `comm::layout::validateTopicPath()` (`include/miniawarch/comm/layout.hpp`), enforcing identical path rules across topics, local services, and nodes (`resolveName("state")` yields `"<node_name>/state"`, while `resolveName("/sensors/imu")` yields `"sensors/imu"`).

Optional runtime services stay pay-as-you-go:

- **`YAMLConfig`**: owned via `std::optional<utils::YAMLConfig>` when supplied in `NodeOption::config`; `hasConfig()`, `tryGetConfig()`, and `getConfig()` provide zero-overhead read access.
- **`Logger*`**: stored in a lock-free `std::atomic<utils::Logger*>` (`nullptr` by default); `Node::log()` loads with `memory_order_acquire` and forwards directly to `Logger::log(lvl, getName(), msg, loc)`, preserving global thresholds and per-tag level overrides.
- **`LifecycleService`**: bound only when `NodeOption::enable_lifecycle_service == true`, creating a local `comm::ipc::ServiceServer<LifecycleService>` under `"<node_name>/lifecycle"` (or `NodeOption::lifecycle_service_name`). Callers integrate `getLifecycleServiceWaitFD()` into a single `WaitSet` slot and drain pending requests non-blockingly via `processLifecycleService()`.

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-RT-04`, `R-RT-08`, `R-CORE-01`, `R-CORE-02`.

- **Hot path (`noexcept`, lock-free, zero heap)**:
  - `Lifecycle`: `getName()`, `getSnapshot()`, `getState()`, `getTransState()`, `isRunning()`, `isTransitioning()`, `isInitialized()`, `isFaulted()`, `isFinished()`, `getEpoch()`, `getTransitionCount()`, `getErrorCount()`, `isValidTransition()`, and `toString()`.
  - `Node`: all forwarded `Lifecycle` queries, `isSafeState()`, `isSelfDriven()`, `step()` (normal running path without throwing), `getStats()`, `resetStats()`, `hasConfig()`, `tryGetConfig()`, `getLogger()`, `setLogger()`, `log()`, `hasLifecycleService()`, `getLifecycleServiceWaitFD()`, `getLifecycleServiceName()`, and `toString(LifecycleCommand)`.
- **Cold path**:
  - `Lifecycle`: mutex-serialized `transition()`, `tryTransition()`, `initialize()`, `start()`, `stop()`, `recover()`, `fault()`, `shutdown()`, `setCallbacks()`, and `setTransitionObserver()`. `tryTransition()` returns `TransitionStatus::Busy` without blocking when another thread holds `transition_mtx_`.
  - `Node`: construction (`NodeOption`, optional `ServiceServer` bind), `resolveName()`, `getConfig()`, `processLifecycleService()`, and forwarded lifecycle transitions.
- **Exception contract**: Transition calls capture callback exceptions into `TransitionResult` and settle cleanly. `setCallbacks()` and `setTransitionObserver()` throw `std::logic_error` on same-instance re-entry. `Node` throws `std::invalid_argument` on invalid node names or paths, `std::logic_error` in `getConfig()` when no config is attached, and `std::system_error` when an enabled `LifecycleService` fails to bind.

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Synchronized multi-node startup | All nodes constructed in `Constructed` with resource allocation in `onInit()` and output gating in `onStart()`. | Coordinator runs `initialize()` across all nodes, verifies `Ready`, then runs `start()`. | Buffers and peripherals initialize before any loop observes `isRunning() == true`. |
| Half-initialized hardware failure | Device open fails inside `onInit()` or `onAfterInit()` (returns `false` or throws). | Process teardown calls `shutdown()`. | Node enters `Faulted` (`initialized == false`), executes `enterSafeState()` then `onError(Constructed)`, and `shutdown()` skips `onShutdown()` before settling to `Finished`. |
| Runtime fault and safe-state output | Actuator node owning `Publisher<MotorState>` throws inside `tick()` during `step()`. | `step()` catches the exception and invokes `fault()`. | `isRunning()` drops immediately, `enterSafeState()` publishes a zero-torque frame and sets `isSafeState() == true`, `onError(Running)` executes, and `step()` returns `false`. |
| Cross-process supervisor control | Worker node enables `NodeOption::enable_lifecycle_service = true` and registers `getLifecycleServiceWaitFD()` in `WaitSet`. | External supervisor sends `Initialize`, `Start`, `Fault`, and `Shutdown` over `ServiceClient<LifecycleService>`. | Each request executes the requested transition and replies with the settled `LifecycleSnapshot`, `TransitionStatus`, and `isSafeState()`. |

## Usage and public API

Headers: [lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp), [lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp), [node.hpp](../../include/miniawarch/core/node.hpp), and [node_impl.hpp](../../include/miniawarch/impl/core/node_impl.hpp) (all included via [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)). All public types and functions live in `mar::core` and are re-exported into `mar::`.

```cpp
#include <optional>
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/core/node.hpp"

struct DriveCmd {
    float torque { 0.0F };
};

class ActuatorNode final: public mar::Node {
public:
    explicit ActuatorNode(std::string_view name, mar::NodeOption opt = {}):
        mar::Node(name, std::move(opt))
    {}

protected:
    bool onInit() override
    {
        pub_.emplace(resolveName("cmd"));
        return true;
    }

    void tick(const mar::TickInfo&) override
    {
        (void)pub_->publish(DriveCmd { 1.5F });
    }

    void enterSafeState() override
    {
        if (pub_.has_value())
        {
            (void)pub_->publish(DriveCmd { 0.0F });
        }
    }

    void onShutdown() override
    {
        pub_.reset();
    }

private:
    std::optional<mar::Publisher<DriveCmd>> pub_ {};
};
```

## Implementation and memory layout

### State transition graph

```mermaid
stateDiagram-v2
    [*] --> Constructed
    Constructed --> Ready : "Initialize [on_init true]"
    Constructed --> Faulted : "Initialize [false or throw] / Fault"
    Constructed --> Finished : "Shutdown [skip on_shutdown]"

    Ready --> Running : "Start [on_start true]"
    Ready --> Ready : "Start [on_start false -> Rejected]"
    Ready --> Faulted : "Start [throw] / Fault"
    Ready --> Finished : "Shutdown [on_shutdown]"

    Running --> Ready : "Stop [on_stop]"
    Running --> Faulted : "Stop [throw] / Fault"
    Running --> Finished : "Shutdown [on_stop then on_shutdown]"

    Faulted --> Ready : "Recover [initialized and true]"
    Faulted --> Constructed : "Recover [uninitialized and true]"
    Faulted --> Faulted : "Recover [false or throw]"
    Faulted --> Finished : "Shutdown [on_shutdown if initialized]"
```

### 64-bit `packed_state_` bitfield layout

| Bits | Width | Field | Notes |
| --- | --- | --- | --- |
| `0..3` | 4 bits | `state` | `LifecycleState` (`0..4`), mask `0x0F`. |
| `4..7` | 4 bits | `trans_state` | `LifecycleTransition` (`0..6`), shifted by `4`, mask `0x0F`. |
| `8` | 1 bit | `initialized` | Bit `1ULL << 8U`, set after `on_init` succeeds, cleared on `Finished`. |
| `9..15` | 7 bits | Reserved | Zero-initialized; initial packed value `(Constructed, None, false, 0)` equals `0ULL`. |
| `16..63` | 48 bits | `epoch` | Monotonic publication counter, incremented on every `publishStateLocked()` store. |

### 16-byte `LifecycleSnapshot` POD layout

Locked via `static_assert` for `sizeof == 16`, `alignof == 8`, `std::is_trivially_copyable_v`, and `std::is_standard_layout_v` (compatible with `RawPODMessageCpt` for direct shared-memory or IPC transfer):

| Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 B | `state` | Current primary `LifecycleState`. |
| `1` | 1 B | `trans_state` | Active `LifecycleTransition` verb, or `None` when settled. |
| `2` | 1 B | `initialized` | Current initialization gate flag (`sizeof(bool) == 1`). |
| `3..7` | 5 B | `reserved[5]` | Explicit zero-initialized wire padding. |
| `8..15` | 8 B | `epoch` | Unpacked 48-bit publication counter. |

### Cache-line partitioning inside `Lifecycle` and `Node`

| Owner | Cache line | Members | Access pattern |
| --- | --- | --- | --- |
| `Lifecycle` | Hot line (`alignas(64)`) | `packed_state_`, `transition_count_`, `error_count_` | Wait-free `memory_order_acquire` loads from real-time threads; `memory_order_release` stores on transitions. |
| `Lifecycle` | Cold line (`alignas(64)`) | `transition_mtx_`, `name_`, `callbacks_` | Mutex-serialized cold-path transitions and callback management. |
| `Node` | Hot line (`alignas(64)`) | `tick_count_`, `last_tick_ns_`, `max_tick_ns_`, `logger_` | Relaxed timing updates in `step()` and lock-free `acquire`/`release` logger pointer reads/updates, isolated ahead of `Lifecycle`. |
| `Node` | Cold members | `lifecycle_` (64-byte aligned internally), `config_`, `user_callbacks_`, `user_tick_`, `lifecycle_service_` | Lifecycle management, immutable startup config, callback table, and optional local IPC service server. |

### `LifecycleService` POD wire layouts

Locked via `static_assert` against `ServicePayloadCpt` and `ServiceSpecCpt` (`kName = "lifecycle"`):

- **`LifecycleServiceRequest`** (`sizeof == 8`, `alignof == 1`):

| Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0` | 1 B | `command` | `LifecycleCommand` (`GetState = 0`, `Initialize = 1`, `Start = 2`, `Stop = 3`, `Recover = 4`, `Fault = 5`, `Shutdown = 6`). |
| `1..7` | 7 B | `reserved[7]` | Explicit zero-initialized wire padding. |

- **`LifecycleServiceResponse`** (`sizeof == 24`, `alignof == 8`):

| Offset | Size | Field | Description |
| --- | --- | --- | --- |
| `0..15` | 16 B | `snapshot` | Settled `LifecycleSnapshot` observed after serving the command. |
| `16` | 1 B | `status` | `TransitionStatus` (`Succeeded` for `GetState`). |
| `17` | 1 B | `safe_state` | Current boolean returned by `Node::isSafeState()`. |
| `18..23` | 6 B | `reserved[6]` | Explicit zero-initialized wire padding. |

## Verification

Covered by [test_lifecycle.cpp](../../test/test_lifecycle.cpp), [test_node.cpp](../../test/test_node.cpp), [test_namespace_facade.cpp](../../test/test_namespace_facade.cpp), and [bench_m2_sanitizer.cpp](../../benchmark/src/bench_m2_sanitizer.cpp):

- **Lifecycle (`test_lifecycle.cpp`)**: compile-time `static_assert` checks on `LifecycleSnapshot` size/alignment/offsets/`RawPODMessageCpt` compatibility, non-copyable/non-movable `Lifecycle`, `noexcept` destructors and hot getters, exhaustive `constexpr isValidTransition()` / `toString()` checks, happy-path transitions, `initialized`-gated `Shutdown` and `Recover`, callback refusal and exception capture (`rethrowIfException()`), transition observer ordering, zero-heap same-instance re-entrancy guards (`ReentrantCall` / `std::logic_error`), cross-instance nested transitions, zero-callback destruction, `tryTransition()` `Busy` contention, and concurrent snapshot readers.
- **Node (`test_node.cpp`)**: compile-time checks on `Node` traits, lock-free atomics, `LifecycleServiceRequest` / `LifecycleServiceResponse` wire layouts, and `noexcept` queries; hierarchical name validation and `resolveName()`; subclass and callback-driven lifecycles; `onInit()` and `onAfterInit()` failure gating; `enterSafeState()` ordering and exception forwarding into `error_exception`; zero-callback destruction; `step()` gating, `NodeStats` timing, standard and non-standard exception faulting, and voluntary `stop()` inside `tick()`; `YAMLConfig` and `Logger` attachment (including per-tag severity overrides); direct `Publisher` / `Subscriber` member ownership with safe-state zero-torque publishing; local and multi-process `fork()` `LifecycleService` + `WaitSet` control (including duplicate bind rejection and unknown command error handling); and multi-threaded concurrent stats/snapshot readers verified under GCC Debug + `gcovr`, GCC Release, Clang Release, ASan + LSan + UBSan, and TSan.
