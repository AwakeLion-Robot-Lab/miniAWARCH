# Core runtime design (`miniawarch-core`)

English | [简体中文](core.zh_CN.md) | [Design Index](README.md)

## Terminology

- **`LifecycleState`**: Five-value primary state enum (`Constructed`, `Ready`, `Running`, `Faulted`, `Finished`) aligned with scheduler-style execution states.
- **`trans_state` (`LifecycleTransition`)**: Orthogonal transition verb published while a lifecycle callback executes (`Initialize`, `Start`, `Stop`, `Recover`, `Fault`, `Shutdown`), or `None` when settled.
- **`LifecycleSnapshot`**: Fixed-layout 16-byte trivially copyable snapshot (`state`, `trans_state`, `initialized`, 5 zeroed `reserved` bytes, 48-bit `epoch`) satisfying `RawPODMessageCpt` for wait-free queries and IPC transfer.
- **Publication `epoch`**: Monotonically incremented 48-bit counter stored inside the packed atomic state word on every state or `trans_state` change.
- **`initialized` gate**: Boolean bit set only after `on_init` returns `true` and cleared when `Shutdown` settles to `Finished`, governing whether `on_shutdown` runs and whether `Recover` returns to `Ready` or `Constructed`.
- **Intrusive re-entrancy guard**: Thread-local linked list of stack-allocated frames (`details::lifecycle_reentry_guard_t`) that detects same-instance re-entrant calls without heap allocation.

## Overview

`miniawarch-core` composes `miniawarch-al`, `miniawarch-utils`, and `miniawarch-comm-ipc` into structured robotics runtime primitives, aggregated through [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp). Public symbols live in `mar::core` and are re-exported one hop into `mar::`:

- **Implemented**: [core/lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) and [impl/core/lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp) provide the deterministic five-state `Lifecycle` machine for nodes, executors, and standalone device drivers.
- **Planned (Phase 2)**: `core/node.hpp`, `core/rt_node.hpp`, `core/executor.hpp`, and a lock-free double-buffered atomic parameter channel seeded from `YAMLConfig`.

The module boundary keeps `core/lifecycle.hpp` strictly generic: `Lifecycle` owns state transitions, tear-free hot-path snapshot reads, initialization gating, callback exception capture, and re-entrancy safety. Hardware power-down actions, actuator zero-torque outputs, communication liveness probes (`isSessionOk()`, `tryReconnect()`), and mission policies live in downstream nodes and board adapters.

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

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-RT-04`, `R-RT-08`, `R-CORE-01`.

- **Hot path (`noexcept`, wait-free, zero heap)**: `getName()`, `getSnapshot()`, `getState()`, `getTransState()`, `isRunning()`, `isTransitioning()`, `isInitialized()`, `isFaulted()`, `isFinished()`, `getEpoch()`, `getTransitionCount()`, `getErrorCount()`, `isValidTransition()`, and `toString()`.
- **Cold path (mutex-serialized)**: `transition()`, `tryTransition()`, `initialize()`, `start()`, `stop()`, `recover()`, `fault()`, `shutdown()`, `setCallbacks()`, and `setTransitionObserver()`. `tryTransition()` returns `TransitionStatus::Busy` without blocking when another thread holds `transition_mtx_`.
- **Exception contract**: Transition calls capture callback exceptions into `TransitionResult` and settle the state machine cleanly. `setCallbacks()` and `setTransitionObserver()` throw `std::logic_error` on same-instance re-entry.

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Synchronized multi-node startup | All nodes constructed in `Constructed` with resource allocation in `on_init` and output gating in `on_start`. | Coordinator runs `initialize()` across all nodes, verifies `Ready`, then runs `start()`. | Buffers and peripherals initialize before any loop observes `isRunning() == true`. |
| Half-initialized hardware failure | Device open fails inside `on_init` (returns `false` or throws). | Process teardown calls `shutdown()`. | Node enters `Faulted` (`initialized == false`), executes `on_error(Constructed)`, and `shutdown()` skips `on_shutdown` before settling to `Finished`. |
| Runtime fault and recovery | Node running at 500 Hz detects link loss or callback exception. | Maintenance tick invokes `fault()`, then `recover()` once hardware resets. | `isRunning()` drops immediately before `on_error(Running)`; successful `on_recover` restores `Ready` (`initialized == true`). |

## Usage and public API

Headers: [lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) and [lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp) (also included via [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)). All public types and functions live in `mar::core` and are re-exported into `mar::`.

```cpp
#include "miniawarch/core/lifecycle.hpp"

mar::Lifecycle::Callbacks cbs {};
cbs.on_init = []() { return true; };
cbs.on_start = []() { return true; };
cbs.on_stop = []() {};
cbs.on_shutdown = []() {};
cbs.on_error = [](mar::LifecycleState) {};
cbs.on_recover = []() { return true; };

mar::Lifecycle lc("controller", std::move(cbs));
if (!lc.initialize().ok() || !lc.start().ok())
{
    return 1;
}

// Hot real-time loop: single wait-free acquire load
if (const auto snap = lc.getSnapshot(); snap.isRunning())
{
    // Execute periodic control step
}

const auto stop_res = lc.shutdown();
stop_res.rethrowIfException();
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

### Cache-line partitioning inside `Lifecycle`

| Cache line | Members | Access pattern |
| --- | --- | --- |
| Hot line (`alignas(64)`) | `packed_state_`, `transition_count_`, `error_count_` | Wait-free `memory_order_acquire` loads from real-time threads; `memory_order_release` stores on transitions. |
| Cold line (`alignas(64)`) | `transition_mtx_`, `name_`, `callbacks_` | Mutex-serialized cold-path transitions and callback management. |

## Verification

Covered by [test_lifecycle.cpp](../../test/test_lifecycle.cpp), [test_namespace_facade.cpp](../../test/test_namespace_facade.cpp), and [bench_m2_sanitizer.cpp](../../benchmark/src/bench_m2_sanitizer.cpp):

- Compile-time `static_assert` checks on `LifecycleSnapshot` size/alignment/offsets/`RawPODMessageCpt` compatibility, non-copyable/non-movable `Lifecycle`, `noexcept` destructors and hot getters, and exhaustive `constexpr isValidTransition()` / `toString()` checks.
- Happy-path lifecycle (`Constructed -> Ready -> Running -> Ready -> Finished`), default no-op callbacks, and `Shutdown` from every non-`Finished` state verifying the `initialized` gate (`on_shutdown` skipped from `Constructed` and failed-init `Faulted`; `on_stop` then `on_shutdown` from `Running`).
- `on_init` failure/throw, `on_start` refusal (`Rejected`) and throw, `on_stop` throw, explicit `fault()`, `on_error` exception capture into `error_exception`, dual exception capture during `Shutdown`, `rethrowIfException()` precedence, and `on_recover` targeting `Ready` vs `Constructed`.
- Transition observer ordering, `setCallbacks()` / `setTransitionObserver()` updates, same-instance re-entrancy rejection (`ReentrantCall` / `std::logic_error`), cross-instance nested transitions, destructor zero-callback guarantee, non-blocking `tryTransition()` `Busy` contention, and multi-threaded concurrent snapshot readers verified under GCC Debug, Release, Clang Release, and ASan + LSan + UBSan.
