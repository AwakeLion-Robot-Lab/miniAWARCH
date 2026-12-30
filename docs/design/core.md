# Core runtime design (`miniawarch-core`)

English | [简体中文](core.zh_CN.md) | [Design Index](README.md)

## Terminology

| Term | Meaning |
| --- | --- |
| **`LifecycleState` and `trans_state`** | Five-value scheduler-style primary state enum (`Constructed`, `Ready`, `Running`, `Faulted`, `Finished`) paired with an orthogonal transition verb `trans_state` published while callbacks execute (`None` when settled). |
| **`LifecycleSnapshot` and `epoch`** | Fixed 16-byte trivially copyable snapshot (`state`, `trans_state`, `initialized`, 5 zeroed `reserved` bytes, 48-bit monotonic publication `epoch`) satisfying `RawPODMessageCpt` for wait-free queries and IPC transfer. |
| **`initialized` gate** | Boolean bit set strictly after `on_init` returns `true` and cleared when `Shutdown` settles to `Finished`, governing whether `on_shutdown` runs and whether `Recover` targets `Ready` or `Constructed`. |
| **Intrusive re-entrancy guard** | Thread-local linked list of call-frame-allocated nodes (`details::lifecycle_reentry_guard_t`) that detects same-instance re-entrant calls with zero heap allocations. |
| **`Node` and `LifecycleService`** | Shallow virtual-hook base class composing `Lifecycle`, ordered fault safety mitigation (`enterSafeState()` before `onError()`), gated `step(const osal::TickInfo&)` timing (`NodeStats`), hierarchical `resolveName()`, optional `YAMLConfig` and `Logger*`, and an optional local `AF_UNIX` `SOCK_SEQPACKET` service (8 B request / 24 B response). |
| **Scheduling classes and three-stage latency** | Linux selects threads (`task_struct`, scheduled by `gettid()` TID) strictly along `stop -> deadline -> RT -> fair -> idle`. Any slow control cycle decomposes into three segments: event-to-wakeup (`sched_wakeup`), wakeup-to-CPU (`sch delay`), and on-CPU execution. |
| **Execution group (`ExecGroup`) and maintenance lane** | A set of managed nodes inside `Executor` sharing one worker thread and `osal::ThreadOption` (policy, priority, `CPUSet`, bounded thread memory, prefaulting); the non-real-time maintenance lane isolates `LifecycleService`, reconnects, and dead-subscriber cleanup away from real-time cores. |
| **Self-driven node (`isSelfDriven` / `RTNode`)** | A `Node` subclass (`isSelfDriven() == true`) owning its own real-time thread and `PeriodicTimer`. When registered with `Executor`, the executor coordinates two-phase startup/shutdown, `LifecycleService` forwarding, and fault supervision without calling `step()` on an executor lane. |
| **Fault policy (`FaultPolicy`)** | Containment action applied by `Executor` when `Node::step()` faults a node: `Isolate` (skip the faulted node), `StopGroup` (stop peers in the same group), or `ShutdownAll` (ordered shutdown across the entire executor). |

## Overview

`miniawarch-core` composes `miniawarch-al` (`osal/thread.hpp`, `osal/time.hpp`, `osal/event.hpp`), `miniawarch-utils` (`logger.hpp`, `yaml_parser.hpp`), and `miniawarch-comm-ipc` (`comm/layout.hpp`, `comm/ipc/service.hpp`) into structured robotics runtime primitives aggregated through [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp). Public symbols live in `mar::core` and are re-exported one hop into `mar::`:

- **Implemented**:
  - [core/lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) and [impl/core/lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp): deterministic five-state `Lifecycle` machine reusable across nodes, executors, and standalone device drivers.
  - [core/node.hpp](../../include/miniawarch/core/node.hpp) and [impl/core/node_impl.hpp](../../include/miniawarch/impl/core/node_impl.hpp): shallow virtual-hook base `Node`, lock-free quiescent `step_gate_` barrier, `NodeOption`, `NodeStats`, and optional local IPC `LifecycleService`.
  - [core/executor.hpp](../../include/miniawarch/core/executor.hpp) and [impl/core/executor_impl.hpp](../../include/miniawarch/impl/core/executor_impl.hpp): static multi-group scheduler and lifecycle orchestrator (`Executor`, `ExecutorOption`, `ExecGroupOption`, `NodeExecOption`, `ExecMode`, `WaitStrategy`, `FaultPolicy`, `ExecutorGroupStats`) with zero-extra-thread inline `spin()`, multi-core isolated worker threads, non-real-time maintenance lane, two-phase startup/reverse teardown, and async-signal-safe `requestStop()`.
  - [core/rt_node.hpp](../../include/miniawarch/core/rt_node.hpp) and [impl/core/rt_node_impl.hpp](../../include/miniawarch/impl/core/rt_node_impl.hpp): self-driven real-time `RTNode` (`RTNodeOption`, `RTNodeStats`) owning a dedicated `osal::Thread`, interruptible `CLOCK_MONOTONIC` periodic `timerfd` loop with optional `spin_tail`, and lock-free timing and page-fault telemetry, supervised by `Executor` under `ExecMode::Supervised`.

The runtime layer enforces a clean split between single-thread Linux primitives (`miniawarch-al`), multi-node orchestration (`miniawarch-core`), and application or board-adapter policy:

```mermaid
flowchart TB
    subgraph App["Application / Board Adapter"]
        A1["Control laws / rates & priorities / isolcpus & IRQ affinity / enterSafeState() actions"]
    end

    subgraph Core["miniawarch-core (Multi-node runtime and orchestration)"]
        C1["core/executor.hpp · ExecGroup topology / Periodic & WaitSet loops / Maintenance lane / Two-phase start-stop / FaultPolicy"]
        C2["core/rt_node.hpp · Self-driven RTNode (isSelfDriven == true)"]
        C3["core/node.hpp · Virtual Node / enterSafeState() / step() stats / LifecycleService"]
        C4["core/lifecycle.hpp · Five-state machine / Single-word atomic snapshot / initialized gate / Re-entrancy guard"]
    end

    subgraph Comm["miniawarch-comm-ipc (Owned directly by node subclasses)"]
        M1["Publisher / Subscriber / Blackboard / Synchronizer / ServiceServer"]
    end

    subgraph AL["miniawarch-al (Per-thread and process-wide kernel primitives)"]
        L1["osal/thread.hpp · Thread / ThreadOption / CPUSet / Prefault / lockProcessMemory()"]
        L2["osal/time.hpp · Duration / MonotonicTimePoint / PeriodicTimer / TickInfo"]
        L3["osal/event.hpp · Event (signal-safe wakeup) / WaitSet (zero-heap ppoll)"]
    end

    App --> C1
    App --> C2
    App --> C3
    C1 --> C3
    C1 --> L1
    C1 --> L2
    C1 --> L3
    C2 --> C3
    C2 --> L1
    C2 --> L2
    C3 --> C4
    C3 --> M1
    App --> M1
```

## Design thinking

### Part 0: Linux kernel scheduling fundamentals behind a real-time executor

When sensor acquisition, state estimation, closed-loop control, and logging share one Linux board over long runs, sudden multi-millisecond stalls on an otherwise idle CPU almost always trace back to how user-space loops interact with the Linux kernel scheduler. Four plain-language mental models from the kernel scheduler anchor the boundary across `osal/thread`, `core/node`, and `core/executor`:

1. **Service counters, queued customers, and three-stage latency: measure where time goes first**
   - **What it is**: Think of each logical CPU as one service counter (executing one instruction stream at a time), each thread as a customer waiting in line (Linux manages processes and threads uniformly via `task_struct`, scheduling individual threads by `gettid()` TID alongside process group TGID from `getpid()`), and the kernel scheduler as the queue dispatcher choosing who runs next, preempting when urgent work wakes, and placing threads across cores. Whenever a control tick misses its deadline, aligning four timestamps on `CLOCK_MONOTONIC` isolates the fault layer immediately:

   ```mermaid
   flowchart LR
       T1["1. Event occurs (IRQ / timer expiry)"]
       T2["2. Thread runnable (sched_wakeup)"]
       T3["3. Thread on CPU (sched_switch)"]
       T4["4. Cycle finishes"]

       T1 -->|"Driver / IRQ / wakeup path"| T2
       T2 -->|"Scheduler queue delay (sch delay)"| T3
       T3 -->|"Locks / page faults / I/O / compute"| T4
   ```

   - **Why it shapes the design**: Real-time scheduling policies do not speed up single-core arithmetic; they bound stage 2-to-3 queueing latency (`sch delay`). Stage 1-to-2 belongs to drivers and IRQs, and stage 3-to-4 belongs to hot-path code. For a 1 kHz actuator loop, 999 cycles at 80 µs still fail if cycle 1,000 stalls for 12 ms on a page fault or preemption. Accordingly, per-thread and process-wide kernel parameters (`SchedPolicy`, priority, `CPUSet`, bounded thread memory, prefaulting, `mlockall`) live in `miniawarch-al` ([osal/thread.hpp](../../include/miniawarch/osal/thread.hpp)), while multi-node thread grouping, blocking dispatch loops, cold-path isolation, and coordinated startup/shutdown live in `miniawarch-core` (`core/executor.hpp`).

2. **Scheduling classes come before intra-class rules: why `nice -20` never preempts a real-time thread**
   - **What it is**: Mainline Linux 6.12 evaluates scheduling classes strictly from top to bottom: `stop` (kernel migration/hotplug) -> `deadline` (`SCHED_DEADLINE` EDF + CBS bandwidth control) -> `RT` (`SCHED_FIFO` / `SCHED_RR`) -> `fair` (time-sharing) -> `idle` (per-core idle placeholder). Whenever a runnable real-time thread with remaining budget exists on a core, a `fair` thread at `nice -20` waits. Inside `fair`, classic CFS (picking the lowest weighted `vruntime += delta_exec * 1024 / weight`) evolved into Linux 6.6–6.12 **EEVDF** (checking eligibility via `lag >= 0` first, then picking the earliest virtual deadline so short requests respond promptly). Three practical pitfalls govern robotics deployment:
     - **Opposite priority directions**: user-space `nice` runs `-20..+19` (smaller gets higher weight; kernel `static_prio = 120 + nice`), while real-time `sched_priority` runs `1..99` (larger is higher; kernel `prio = 99 - sched_priority` in `0..98`, smaller runs first).
     - **`SCHED_FIFO` runs until it blocks or is preempted**: a runaway `SCHED_FIFO` loop starves every lower-priority thread on that core, including watchdogs and SSH; `SCHED_RR` rotates equal-priority threads per quantum (queried dynamically via `sched_rr_get_interval()`).
     - **Quota throttling creates periodic spikes**: under containers or `systemd`, Cgroup v2 `cpu.max` aggregates usage across cores (four busy cores exhaust a `200 ms / 100 ms` quota in 50 ms and freeze the whole group even on idle CPUs), and legacy RT throttling (`950 ms / 1 s` default) stalls real-time tasks coarsely (mitigated in Linux 6.12 by the fine-grained Fair Deadline Server).
   - **Why it shapes the design**: Packing a 1 kHz controller, a 30 Hz perception front-end, and file logging onto one thread lets slow work block urgent loops, while busy-polling inside `SCHED_FIFO` starves housekeeping. `Executor` splits nodes into explicit `ExecGroup` lanes following Rate-Monotonic ordering (higher frequency receives higher `SCHED_FIFO` priority inside `1..80`, reserving top priorities for watchdogs and critical IRQs), and every real-time lane blocks cleanly via `PeriodicTimer` or `WaitSet` at the end of every cycle.

3. **Three kernel sources of tail latency: priority inversion, demand paging, and non-preemptible sections**
   - **What it is**: Even with a high priority, three mechanisms inject multi-millisecond outliers:
     - **Priority inversion**: high-priority thread H waits on a plain mutex held by low-priority thread L while medium-priority thread M preempts L indefinitely, blocking H behind M.
     - **Demand paging and hot-path allocation**: Linux allocates physical pages lazily. First writes to a new thread's memory trigger minor page faults (which escalate to millisecond direct reclaim under memory pressure); cold code pages or swapped pages trigger millisecond major faults; `malloc`/`new` contend on allocator locks and invoke `brk`/`mmap`.
     - **Kernel critical sections**: on standard kernels, non-preemptible spinlocks and long interrupt handlers delay wakeup dispatch until exit. `PREEMPT_RT` (merged into mainline Linux 6.12) converts most spinlocks into priority-inheriting sleeping `rt_mutex` locks and threads hardware interrupts for tens-of-microseconds determinism.
   - **Why it shapes the design**: Applications lock process pages once during startup via `mar::lockProcessMemory()` (`mlockall(MCL_CURRENT | MCL_FUTURE)`); `osal::Thread` bounds per-thread memory (`512 KiB` default, avoiding 8 MiB glibc defaults per thread), prefaults requested pages ahead of returning from construction (preserving `64 KiB` guard margin), and applies `SCHED_RESET_ON_FORK` to `FIFO`/`RR` threads. Inside `Executor`, hot dispatch loops stay strictly free of heap allocations, mutexes, and blocking I/O, and report `this_thread::getPageFaultsNum()` to verify zero steady-state faults.

4. **Blocking without lost wakeups and the CPU-affinity isolation trap**
   - **What it is**: Sleeping on an event requires registering on the wait queue and setting sleep state before re-checking the condition with a barrier; reversing that order causes **lost wakeups** and permanent hangs, while spinning with `sched_yield()` leaves the thread `TASK_RUNNING` with unpredictable `fair` latency. Across SMP cores, thread migration cools L1/L2 caches, flushes TLBs, and worsens false sharing, yet setting `CPUSet` (`pthread_setaffinity_np`) restricts only where *this* thread runs; it does **not** evict other processes or hardware IRQs from that core (true core isolation requires `isolcpus`, `nohz_full`, `rcu_nocbs`, and `/proc/irq/*/smp_affinity_list` at the OS deployment layer). Single-core boards such as SG2002 LicheeRV Nano have no spare cores to isolate and rely on priority layering plus minimal cycle budgets.
   - **Why it shapes the design**: Every `Executor` wait path builds directly on Linux kernel wait queues (`osal::PeriodicTimer` `TIMER_ABSTIME` and `osal::WaitSet` `ppoll` paired with async-signal-safe `osal::Event`), eliminating lost wakeups and busy-waiting while waking immediately on shutdown. `Executor` accepts optional per-group `CPUSet` placement while keeping kernel boot/IRQ isolation in deployment configs, and supports zero-extra-thread `spin()` on the caller thread for single-core boards.

### Part 1: Deterministic five-state `Lifecycle` state machine

#### Five scheduler-style states with orthogonal `trans_state`

Real-time nodes need two distinct non-running phases before execution: uninitialized construction (`Constructed`) and initialized standby (`Ready`), where buffers, shared-memory handles, and peripherals are ready while outputs stay silent. During startup, a coordinator can initialize every node to `Ready` before enabling outputs with `Start`, and during a pause or fault, `Stop` or `Fault` halts outputs without tearing down allocated resources.

Encoding active transitions in an orthogonal `trans_state` field keeps the primary state enum at five values while giving observers exact visibility into every in-progress callback:

- **`isRunning()` requires a settled `Running` state (`state == Running && trans_state == None`)**: `Start` keeps `state == Ready` and publishes `trans_state == Start` while `on_start` executes, flipping to `(Running, None)` only after `on_start` returns `true`. Conversely, `Stop`, `Fault`, and `Shutdown` publish their transition verb before invoking callbacks, making `isRunning()` turn `false` immediately so real-time threads halt outputs ahead of teardown hooks.
- **Simple boolean and void callbacks**: Fallible forward hooks (`on_init`, `on_start`, `on_recover`) return `bool` (`on_init` and `on_start` default to `true`, `on_recover` defaults to `false`), while teardown and error hooks (`on_stop`, `on_shutdown`, `on_error(LifecycleState prev)`) return `void`.

#### Single-word 64-bit `packed_state_` and cache-line isolation

High-rate control loops (500 Hz to 1 kHz) query `isRunning()` or `getSnapshot()` on every cycle while cold-path management calls (`initialize()`, `start()`, `stop()`, `fault()`, `shutdown()`) execute under a mutex. Storing `state`, `trans_state`, `initialized`, and `epoch` in separate variables would allow concurrent readers to observe torn combinations (for example, `Running` paired with a stale `epoch`), and placing hot atomics next to `transition_mtx_` would trigger cross-core false sharing.

`Lifecycle` packs `(state, trans_state, initialized, epoch)` into a single 64-bit `std::atomic<std::uint64_t>` (`packed_state_`) verified lock-free via `static_assert(std::atomic<std::uint64_t>::is_always_lock_free)`. Hot-path atomics (`packed_state_`, `transition_count_`, `error_count_`) occupy one `alignas(64)` cache line, while `transition_mtx_`, `name_`, and `callbacks_` occupy a separate `alignas(64)` cache line. Every state mutation stores with `memory_order_release`, and every hot query reads with `memory_order_acquire` in one instruction with zero locks and zero heap allocations.

#### Strict `initialized` gate, zero-heap re-entrancy guard, and exception capture

Running cleanup code on half-initialized devices or memory handles is a common source of crashes during bring-up failures. `Lifecycle` sets `initialized = true` strictly when `on_init` returns `true`:

- If `on_init` returns `false` or throws an exception, `Lifecycle` enters `Faulted` with `initialized = false` and invokes `on_error(Constructed)`.
- Calling `shutdown()` from `Constructed` or from a failed-init `Faulted` state skips `on_shutdown` completely and settles to `Finished`.
- Calling `shutdown()` from `Running` runs `on_stop` first (after `isRunning()` has turned `false`) and then `on_shutdown`.
- Calling `recover()` from `Faulted` returns to `Ready` when `initialized == true`, or back to `Constructed` when `initialized == false` so initialization can be retried cleanly.
- Destroying a `Lifecycle` object (`~Lifecycle() noexcept = default`) never invokes user callbacks, preventing virtual-dispatch or dangling-capture hazards when a subclass tears down.

To prevent self-deadlock when a callback or observer calls back into the same instance, `details::lifecycle_reentry_guard_t` links call-frame-allocated entries onto a `thread_local` intrusive singly linked list keyed by `const void* owner`: same-instance `transition()` / `tryTransition()` return `TransitionStatus::ReentrantCall`, `setCallbacks()` / `setTransitionObserver()` throw `std::logic_error`, and cross-instance transitions proceed normally. Every callback executes inside a `try/catch (...)` guard recording thrown exceptions into `TransitionResult::exception` and `TransitionResult::error_exception` (rethrown on demand via `rethrowIfException()`).

### Part 2: Shallow virtual `Node`, direct endpoint ownership, and ordered safe-state mitigation

#### Virtual hooks, direct endpoint ownership, and Template-Method extension points

`Node` composes `Lifecycle` behind a single virtual-hook interface (`onInit()`, `onStart()`, `tick(const osal::TickInfo&)`, `onStop()`, `onShutdown()`, `enterSafeState()`, `onError(LifecycleState)`, `onRecover()`, `onTransition(const TransitionResult&)`) alongside a callback constructor (`Node(name, callbacks, on_tick, opt)`) for concise inline nodes. Subclasses declare their `Publisher`, `Subscriber`, `Blackboard`, `Synchronizer`, and `ServiceServer` handles directly as member variables (`std::optional<Publisher<T>>` initialized inside `onInit()` and released inside `onShutdown()`), keeping full access to zero-copy `tryLoan()` / `tryBorrow()`, `tryView()`, and `WaitSet` descriptors.

Derived runtime classes (such as `RTNode`) extend lifecycle transitions through dedicated `protected` Template-Method hooks (`onBeforeInit()`, `onInitRollback()`, `onAfterInit()`, `onBeforeStop()`, `onBeforeError()`, `onBeforeShutdown()`, `onAfterShutdown()`, `onAfterTransition()`, `isSelfDriven()`):

- `onBeforeInit()` executes first to prepare derived runtime resources; `onInit()` and `onAfterInit()` follow, and if either returns `false` or throws, `onInitRollback()` tears down pre-initialized framework resources before `Lifecycle` settles to `Faulted` (`initialized == false`).
- `onBeforeStop()`, `onBeforeError()`, and `onBeforeShutdown()` execute after `isRunning()` has turned `false` and ahead of user teardown or error hooks; `onAfterShutdown()` executes at the end of external `transition(Stop)` and `transition(Shutdown)` calls (including `stop()`, `shutdown()`, and `LifecycleService` requests) whenever `isFinished()` holds so external callers join self-shutting-down workers cleanly.
- `onAfterTransition()` runs after the state settles and ahead of user `onTransition()`. When an `Executor` binds a raw-descriptor trigger to the node, `Node::transition_wakeup_` (synchronized on the cold path by `transition_wakeup_mtx_`) notifies the group's `stop_event` on successful transitions so pure `EventDriven` raw fd triggers unmute immediately after direct C++ `recover()` + `start()`.

#### Ordered `enterSafeState()` fault mitigation and exception-safe `step()`

Whenever `Node` enters `Faulted` (from explicit `fault()`, failed `initialize()`, callback exception, or an uncaught exception in `tick()`), `Lifecycle` drops `isRunning()` first and invokes the bridged error callback:

1. `onBeforeError(prev_state)` stops any derived execution machinery.
2. `enterSafeState()` runs inside a `try/catch (...)` guard so actuator disarming or safe output publication completes first; if `enterSafeState()` throws, the exception pointer is saved.
3. `onError(prev_state)` runs unconditionally for fault logging or recovery preparation.
4. Any exception saved from `enterSafeState()` is rethrown so `Lifecycle` records it in `TransitionResult::error_exception`.

`Node::step(const osal::TickInfo& info) noexcept` guards every `tick(info)` invocation with a lock-free quiescent barrier (`step_gate_`, MSB `kStepDrainBit` + low 63-bit in-flight counter, paired with `std::atomic_thread_fence(std::memory_order_seq_cst)` against `Lifecycle::packed_state_`). Before `onStop()`, `onShutdown()`, or `enterSafeState()` execute, `step_drain_guard_t` sets `kStepDrainBit` and waits for all foreign in-flight `step()` calls to finish; transitions triggered from inside `tick()` (`selfStepDepth() > 0`) use `lifecycle_.tryTransition()` (recording `deferred_fault` on `Busy` `Fault` requests and `self_faulted` whenever an in-`tick()` `transition()` or `tryTransition()` settles to `LifecycleState::Faulted`, including direct `fault()`, `tryTransition(Fault)`, and throwing `stop()`) to eliminate AB-BA deadlocks against concurrent external stops and ensure `step()` returns `false` without incrementing `tick_count_` on any in-`tick()` fault. `step()` catches both `std::exception` and non-standard exceptions (logging at `LogLevel::level::ERROR` when a `Logger*` is attached and calling `fault()`) and records monotonic elapsed nanoseconds into cache-line-isolated relaxed atomics (`tick_count_`, `last_tick_ns_`, and `details::updateAtomicMax(max_tick_ns_, ...)`).

#### Shared path validation and pay-as-you-go config, logging, and IPC lifecycle service

Node names and `resolveName(path)` delegate hierarchical validation to `comm::layout::validateTopicPath()` ([comm/layout.hpp](../../include/miniawarch/comm/layout.hpp)), enforcing identical path rules across topics, local services, and nodes (`resolveName("state")` yields `"<node_name>/state"`, while `resolveName("/sensors/imu")` yields `"sensors/imu"`).

Optional runtime services stay pay-as-you-go:

- **`YAMLConfig`**: owned via `std::optional<utils::YAMLConfig>` when supplied in `NodeOption::config`; `hasConfig()`, `tryGetConfig()`, and `getConfig()` provide zero-overhead read access.
- **`Logger*`**: stored in a lock-free `std::atomic<utils::Logger*>` (`nullptr` by default); `Node::log()` loads with `memory_order_acquire` and forwards directly to `Logger::log(lvl, getName(), msg, loc)`, preserving global thresholds and per-tag level overrides.
- **`LifecycleService`**: bound only when `NodeOption::enable_lifecycle_service == true`, creating a local `comm::ipc::ServiceServer<LifecycleService>` under `"<node_name>/lifecycle"` (or `NodeOption::lifecycle_service_name`). Callers integrate `getLifecycleServiceWaitFD()` into a single `WaitSet` slot and drain pending requests non-blockingly via `processLifecycleService()`.

### Part 3: User-space `core/executor.hpp` orchestrator aligned with `osal` and `core/node` primitives

Building on Part 0 and [osal/thread.hpp](../../include/miniawarch/osal/thread.hpp), [osal/time.hpp](../../include/miniawarch/osal/time.hpp), [osal/event.hpp](../../include/miniawarch/osal/event.hpp), [comm/ipc/service.hpp](../../include/miniawarch/comm/ipc/service.hpp), [core/lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp), and [core/node.hpp](../../include/miniawarch/core/node.hpp), [core/executor.hpp](../../include/miniawarch/core/executor.hpp) implements four concrete engineering decisions:

1. **Scheduling `Node*` units directly and cooperating cleanly with `RTNode`**
   - **Current foundation**: [core/node.hpp](../../include/miniawarch/core/node.hpp) keeps communication endpoints (`Publisher`, `Subscriber`, `Blackboard`, `Synchronizer`, `ServiceServer`) directly inside user subclasses and exposes uniform `step(const osal::TickInfo&) noexcept`, `isSelfDriven()`, and `getLifecycleServiceWaitFD()` / `processLifecycleService()` entry points. Meanwhile, [osal/thread.hpp](../../include/miniawarch/osal/thread.hpp) already delivers `Thread`, `ThreadOption` (`Other`/`Batch`/`Idle`/`FIFO`/`RR`, `SCHED_RESET_ON_FORK`, `CPUSet`, bounded thread memory, `prefault_bytes`, zero-heap startup handshake), and `lockProcessMemory()`.
   - **Settled mechanism**: `Executor` schedules `Node*` instances, explicit `Event`/fd triggers, and cold-path maintenance callbacks directly. Passive nodes (`isSelfDriven() == false`) are stepped on their assigned execution group lane; self-driven nodes (`isSelfDriven() == true`, such as `RTNode`) participate in two-phase lifecycle startup/shutdown, `LifecycleService` forwarding, and fault supervision without being stepped by an executor thread.

2. **One `Executor` spanning single-core inline execution and multi-core isolated groups (frozen registry, zero hot heap)**
   - **Field problem**: On single-core boards such as SG2002 LicheeRV Nano, spawning extra worker threads wastes context switches and locked thread memory; on 4-core or 6-core ARM64 boards, 1 kHz actuator control (`SCHED_FIFO 70`), 500 Hz IMU filtering (`SCHED_FIFO 60`), 30 Hz perception (`SCHED_OTHER`), and syscall-bearing maintenance tasks need separate scheduling policies and CPU affinity masks.
   - **Settled mechanism**: Following the creation-time schema freeze in `Blackboard::create()`, `Executor` splits cold registration from frozen execution:
     - **Cold configuration (before `spin()` / `start()`)**: `addGroup(ExecGroupOption)` declares named execution groups (up to `kMaxGroups = 64`, each carrying an `osal::ThreadOption`, `WaitStrategy`, `FaultPolicy`, and optional `spin_tail`); `addNode(Node&, NodeExecOption)` registers a borrowed node and `addNode(Node::Ptr, NodeExecOption)` transfers ownership into `Executor` (destroyed in reverse order only after worker threads join and reverse shutdown completes); `addEventTrigger(group_id, osal::Event&, Node&)` drains `Event` via `tryWait()` before stepping, while `addFDTrigger(group_id, fd, mask, Node&)` dispatches raw Linux descriptors whose reads stay owned by the node; `addMaintenance(period, fn)` registers non-real-time maintenance tasks (`Subscriber::tryReconnect()`, `Publisher::cleanupDeadSubscribers()`, detached `session_t` reclamation). Null pointers, duplicate nodes, invalid periods, unknown group IDs, capacity overflows, and mutations while running throw `std::invalid_argument`, `std::length_error`, or `std::logic_error`.
     - **Frozen runtime layout**: `start()` / `spin()` freezes every group's node list, phase grid, and trigger map into contiguous fixed-capacity arrays so hot dispatch paths perform zero heap allocations and zero mutex locks.
     - **Unified zero-extra-thread and multi-lane execution**: calling `spin()` with all nodes on the default group runs inline on the calling thread with zero extra threads; declaring additional `ExecGroup` lanes or maintenance tasks spawns dedicated `osal::Thread` workers whose zero-heap startup handshakes settle policies, affinity, and prefaulting before any node enters `Running`.

3. **Dual wait engines: direct `PeriodicTimer` for pure single-rate RT lanes, `WaitSet::waitUntil()` for hybrid and event lanes**
   - **Field problem**: Pure high-rate control loops require minimal `clock_nanosleep(TIMER_ABSTIME)` jitter, whereas multi-rate groups or groups monitoring CAN/UART sockets, `Event`, and `LifecycleService` descriptors must block on both the earliest upcoming deadline and descriptor readiness while waking immediately on `SIGINT`/`SIGTERM` even when a 1 Hz node is registered.
   - **Settled mechanism**: Each execution group owns an async-signal-safe `osal::Event stop_event_` and an inline `osal::WaitSet`:
     - **Single-rate RT fast path (`WaitStrategy::PeriodicTimer`)**: when a group runs same-rate periodic nodes with no attached descriptors, the worker drives an interruptible `CLOCK_MONOTONIC` `timerfd` (`TFD_TIMER_ABSTIME`) multiplexed with `stop_event_` in `WaitSet<2>` via shared `details::waitNextPeriodicTick()` (producing `TickInfo` with O(1) overrun skipping, optional short `spin_tail` compensation, and immediate `requestStop()` wakeup even during multi-second periods).
     - **Unified hybrid path (`WaitStrategy::WaitSet`, default)**: registers `stop_event_` and all group descriptors (including node `getLifecycleServiceWaitFD()` on the maintenance lane) into `WaitSet`. Inactive raw fd triggers are muted in O(1) via `WaitSet::setFDEnabled()` whenever their target node leaves `Running` (preventing level-triggered `ppoll` busy-spins); `Executor` binds each raw-fd-triggered node's `transition_wakeup_` to `group->stop_event` (cleared synchronously under `transition_wakeup_mtx_` during teardown) so both `LifecycleService` RPCs and direct C++ `recover()` + `start()` calls wake the group and re-enable the descriptor immediately. Each iteration computes `earliest = min(next_wakeup_i)` across periodic nodes and calls `wait_set.waitUntil(earliest)` (or `wait_set.wait()` if event-only):
       - `stop_event_` ready: exits the loop immediately;
       - fd or `LifecycleService` ready: O(1) dispatch via `ReadyEvent::tag` to `processLifecycleService()` or `node.step(info)`;
       - periodic node due (`now >= next_wakeup_i`): advances its monotonic phase grid with O(1) overrun skip and invokes `node.step(info)` in deterministic priority/registration order.
     - **Hot-path observability**: each group updates shared `details::rt_loop_telemetry_t` lock-free atomics on a dedicated `alignas(64)` cache line (`ExecutorGroupStats`: `cycle_count`, `overrun_count`, `max_jitter_ns`, `max_cycle_ns`, and `page_faults`). Per-cycle `getrusage(RUSAGE_THREAD)` sampling is opt-in via `ExecGroupOption::page_fault_sample_interval` (default `0`, skipping per-cycle syscalls and recording the exit delta on group stop unless reset with no subsequent cycle).
     - **RT maintenance isolation**: `canRunInlineLocked()` automatically switches a single `WaitSet` group with `SchedPolicy::FIFO` or `SchedPolicy::RR` to multi-lane execution whenever maintenance work is present, keeping `AF_UNIX` `LifecycleService` and maintenance callbacks off real-time lanes.

4. **Two-phase startup, async-signal-safe stop, non-RT maintenance isolation, and explicit `FaultPolicy`**
   - **Two-phase startup**: **Phase 1** calls `initialize()` on every managed node in registration order; if any node fails, already-initialized nodes execute `shutdown()` in reverse order and startup fails fast without launching threads. Once every node reaches `Ready`, group and maintenance `osal::Thread` workers start and finish their zero-heap handshakes. **Phase 2** calls `start()` in registration order so loops observe `isRunning() == true` only after all memory, IPC handles, and thread parameters are settled.
   - **Non-real-time maintenance lane**: whenever any node enables `LifecycleService` or maintenance callbacks are registered in multi-lane mode, a dedicated low-priority lane (`SchedPolicy::Other`, optionally pinned to a housekeeping core) polls all `getLifecycleServiceWaitFD()` descriptors and executes periodic maintenance callbacks, isolating `fcntl`, `shm_open`, and `AF_UNIX` I/O from real-time cores.
   - **Async-signal-safe stop and reverse teardown**: `requestStop() noexcept` sets `stop_requested_` with `memory_order_release` and calls `stop_event_.notify()` on every lane (safe inside `SIGINT`/`SIGTERM` handlers). After every worker exits and joins, `stop()` invokes `stop()` and `shutdown()` in **reverse registration order** so downstream actuators disarm before upstream sensors release.
   - **Explicit `FaultPolicy`**: when `Node::step()` leaves `isFaulted() == true` (or maintenance supervision observes a faulted `Supervised` node, guarded by a per-node atomic `fault_handled` flag so policy fires once per fault entry), `Executor` applies `Isolate` (skip the faulted node while keeping healthy peers running and resuming automatically after `Recover` + `Start`), `StopGroup` (stop that group's dispatch lane via `group_stopped` + `stop_event.notify()` while peer groups continue), or `ShutdownAll` (invoke `requestStop()` for ordered full-executor shutdown).

#### Reference multi-core ARM64 `PREEMPT_RT` priority and group layout

Mapping Part 0's kernel scheduling rules and Rate-Monotonic layering onto a 4-core ARM64 `PREEMPT_RT` board using `Executor` and `osal::ThreadOption`:

| Role / execution group | Component | Suggested `SchedPolicy` | Suggested priority / `nice` | Affinity and memory guidance |
| --- | --- | --- | --- | --- |
| System watchdog / e-stop handler | System or critical `RTNode` | `SchedPolicy::FIFO` | `85–95` | Keep off heavy compute cores |
| Critical sensor IRQ threads (`irq/*` SPI / IMU) | Kernel threads (deployment layer) | `SCHED_FIFO` | `75–80` | Co-locate with or share L2 cache with acquisition lane |
| 1 kHz actuator control loop | Self-driven `RTNode` or dedicated `ExecGroup` | `SchedPolicy::FIFO` | `70` | Pin to isolated core (`isolcpus`), `lockProcessMemory()` + prefault |
| 500–800 Hz IMU acquisition & state estimation | Dedicated `ExecGroup` (`PeriodicTimer`) | `SchedPolicy::FIFO` | `60` | Pin to RT core, ordered below 1 kHz loop by Rate-Monotonic rule |
| 30–60 Hz vision / multi-sensor fusion | Dedicated `ExecGroup` (`WaitSet`) | `SchedPolicy::Other` or `RR` | `nice -5` or `RR 20` | Place on non-RT cores; nodes own `Subscriber` / `SEAMSynchronizer` directly |
| Maintenance lane / async `Logger` / `zenoh-pico` bridge | `Executor` maintenance lane + background threads | `SchedPolicy::Other` or `Batch` | `nice +5` | Pin to housekeeping core (e.g. CPU 0), bound thread memory (`256–512 KiB`) |

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-RT-04`, `R-RT-06`, `R-RT-07`, `R-RT-08`, `R-CORE-01`, `R-CORE-02`, `R-CORE-03`, `R-CORE-04`.

- **Hot path (`noexcept`, lock-free, zero heap)**:
  - `Lifecycle`: `getName()`, `getSnapshot()`, `getState()`, `getTransState()`, `isRunning()`, `isTransitioning()`, `isInitialized()`, `isFaulted()`, `isFinished()`, `getEpoch()`, `getTransitionCount()`, `getErrorCount()`, `isValidTransition()`, and `toString()`.
  - `Node`: all forwarded `Lifecycle` queries, `isSafeState()`, `isSelfDriven()`, `step()` (normal running path without throwing), `getStats()`, `resetStats()`, `hasConfig()`, `tryGetConfig()`, `getLogger()`, `setLogger()`, `log()`, `hasLifecycleService()`, `getLifecycleServiceWaitFD()`, `getLifecycleServiceName()`, and `toString(LifecycleCommand)`.
  - `Executor`: `requestStop()` (async-signal-safe), `isRunning()`, `isStopRequested()`, `getGroupCount()`, `getNodeCount()`, `getGroupStats()`, `resetStats()`, and the steady-state worker wait and `node.step(info)` dispatch loop.
  - `RTNode`: `isSelfDriven()`, `getPeriod()`, `getSpinTail()`, `getWorkerTID()`, `getRTStats()`, `resetRTStats()`, and the steady-state `timerfd` + `WaitSet<2>` periodic worker loop.
- **Cold path**:
  - `Lifecycle`: mutex-serialized `transition()`, `tryTransition()`, `initialize()`, `start()`, `stop()`, `recover()`, `fault()`, `shutdown()`, `setCallbacks()`, and `setTransitionObserver()`. `tryTransition()` returns `TransitionStatus::Busy` without blocking when another thread holds `transition_mtx_`.
  - `Node`: construction (`NodeOption`, optional `ServiceServer` bind), `resolveName()`, `getConfig()`, `processLifecycleService()`, and forwarded lifecycle transitions.
  - `Executor`: `addGroup()`, `addNode()`, `addEventTrigger()`, `addFDTrigger()`, `addMaintenance()`, `start()`, `spin()`, `stop()`, and maintenance-lane `processLifecycleService()` / user maintenance callbacks (uncaught exceptions in maintenance callbacks trigger `requestStop()` for ordered safe teardown).
- **Exception contract**: Transition calls capture callback exceptions into `TransitionResult` and settle cleanly. `setCallbacks()` and `setTransitionObserver()` throw `std::logic_error` on same-instance re-entry. `Node` throws `std::invalid_argument` on invalid node names or paths, `std::logic_error` in `getConfig()` when no config is attached, and `std::system_error` when an enabled `LifecycleService` fails to bind. `Executor` throws `std::invalid_argument` on invalid groups, periods, triggers, or duplicate/null registrations, `std::length_error` when `kMaxGroups` or `kMaxWaitEntries` is exceeded, `std::logic_error` on mutation while running or double start, `std::runtime_error` on node `initialize()` / `start()` failure (with rollback), and propagates `std::system_error` from `osal::Thread` on kernel scheduling failures.

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Synchronized multi-node startup | All nodes constructed in `Constructed` with resource allocation in `onInit()` and output gating in `onStart()`. | Coordinator or `Executor` runs `initialize()` across all nodes, verifies `Ready`, then runs `start()`. | Buffers and peripherals initialize before any loop observes `isRunning() == true`. |
| Half-initialized hardware failure | Device open fails inside `onInit()` or `onAfterInit()` (returns `false` or throws). | Process teardown or `Executor` startup rollback calls `shutdown()`. | Node enters `Faulted` (`initialized == false`), executes `enterSafeState()` then `onError(Constructed)`, and `shutdown()` skips `onShutdown()` before settling to `Finished`. |
| Runtime fault and safe-state output | Actuator node owning `Publisher<MotorState>` throws inside `tick()` during `step()`. | `step()` catches the exception and invokes `fault()`, and `Executor` applies `FaultPolicy`. | `isRunning()` drops immediately, `enterSafeState()` publishes a zero-torque frame and sets `isSafeState() == true`, `onError(Running)` executes, and `step()` returns `false`. |
| Cross-process supervisor control | Worker node enables `NodeOption::enable_lifecycle_service = true` and registers `getLifecycleServiceWaitFD()` in `WaitSet` or the `Executor` maintenance lane. | External supervisor sends `Initialize`, `Start`, `Fault`, and `Shutdown` over `ServiceClient<LifecycleService>`. | Each request executes the transition on the non-RT lane and replies with the settled `LifecycleSnapshot`, `TransitionStatus`, and `isSafeState()`. |
| Multi-core RT isolation and single-core deployment (`Executor`) | Multi-core board configures a `FIFO 70` control group, `Other` perception group, and CPU 0 maintenance lane; single-core board runs zero-extra-thread `spin()` multiplexing a CAN fd and 50 Hz node in one `WaitSet`. | Periodic operation followed by `SIGINT` invoking `requestStop()`. | Multi-core RT group maintains zero steady-state page faults and zero maintenance syscall interference; single-core board spawns zero extra threads; shutdown wakes immediately and tears down in reverse order. |

## Usage and public API

### Implemented API: `core/lifecycle.hpp`, `core/node.hpp`, `core/executor.hpp`, and `core/rt_node.hpp`

Headers: [lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp), [lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp), [node.hpp](../../include/miniawarch/core/node.hpp), [node_impl.hpp](../../include/miniawarch/impl/core/node_impl.hpp), [executor.hpp](../../include/miniawarch/core/executor.hpp), [executor_impl.hpp](../../include/miniawarch/impl/core/executor_impl.hpp), [rt_node.hpp](../../include/miniawarch/core/rt_node.hpp), and [rt_node_impl.hpp](../../include/miniawarch/impl/core/rt_node_impl.hpp) (all included via [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)). All public types and functions live in `mar::core` and are re-exported one hop into `mar::`.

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

### `core/executor.hpp` API summary

Public types live in `mar::core` and re-export one hop into `mar::`:

- `enum class ExecMode : std::uint8_t { Periodic, EventDriven, Supervised };` (`Supervised` applies to self-driven nodes with `isSelfDriven() == true` such as `RTNode`, and may also manage external-thread nodes).
- `enum class WaitStrategy : std::uint8_t { WaitSet, PeriodicTimer };`
- `enum class FaultPolicy : std::uint8_t { Isolate, StopGroup, ShutdownAll };`
- `constexpr std::string_view toString(ExecMode / WaitStrategy / FaultPolicy) noexcept;`
- `struct ExecGroupOption`: `std::string name`, `osal::ThreadOption thread_option`, `WaitStrategy wait_strategy`, `FaultPolicy fault_policy`, `osal::Duration spin_tail` (optional short `spinUntil()` tail compensation, default `0`, strictly less than periodic node periods), `std::uint64_t page_fault_sample_interval { 0ULL }` (`0` skips per-cycle `getrusage(RUSAGE_THREAD)`).
- `struct NodeExecOption`: `std::size_t group_id { 0 }`, `ExecMode mode { ExecMode::Periodic }`, `osal::Duration period {}`, `int priority_order { 0 }` (deterministic dispatch order within the same group and tick).
- `struct ExecutorOption`: `ExecGroupOption default_group`, `osal::ThreadOption maintenance_thread_option`, `osal::Duration maintenance_poll_period { 50 ms }`, `std::size_t lifecycle_service_batch { 8 }`.
- `struct ExecutorGroupStats`: `std::uint64_t cycle_count`, `std::uint64_t overrun_count`, `std::int64_t max_jitter_ns`, `std::int64_t max_cycle_ns`, `osal::PageFaultStats page_faults`.
- `class Executor` (`using Ptr = std::unique_ptr<Executor>;`, `kMaxGroups = 64`, `kMaxWaitEntries = 32`, non-copyable, non-movable, auto-stopping destructor):
  - Cold registration (frozen before running): `addGroup(ExecGroupOption)`, `addNode(Node&, NodeExecOption)`, `addNode(Node::Ptr, NodeExecOption)`, `addEventTrigger(std::size_t group_id, osal::Event&, Node&)`, `addFDTrigger(std::size_t group_id, int fd, osal::EventMask, Node&)`, `addMaintenance(osal::Duration period, MaintenanceCallback)`.
  - Lifecycle & control: `spin()` (inline zero-extra-thread when single-lane, or blocking multi-lane until stop), `start()` (non-blocking thread launch with zero-heap handshake and launch gate), `requestStop() noexcept` (async-signal-safe), `stop() noexcept` (idempotent; joins workers and shuts down in reverse order; safe from owned threads without self-join deadlock).
  - Observability: `isRunning() const noexcept`, `isStopRequested() const noexcept`, `getGroupCount() const noexcept`, `getNodeCount() const noexcept`, `getGroupStats(std::size_t group_id = 0) const noexcept`, `resetStats() noexcept`.

```cpp
#include <memory>
#include "miniawarch/core/executor.hpp"

mar::Executor exec;

mar::ExecGroupOption ctrl_group {};
ctrl_group.name = "rt_ctrl";
ctrl_group.wait_strategy = mar::WaitStrategy::PeriodicTimer;
ctrl_group.fault_policy = mar::FaultPolicy::ShutdownAll;
ctrl_group.thread_option.name = "rt_ctrl";
ctrl_group.thread_option.policy = mar::SchedPolicy::FIFO;
ctrl_group.thread_option.priority = 70;
ctrl_group.thread_option.affinity = mar::CPUSet::single(2);
ctrl_group.thread_option.prefault_bytes = 64U * 1024U;
const std::size_t rt_gid = exec.addGroup(ctrl_group);

exec.addNode(
    std::make_unique<ActuatorNode>("arm/actuator"),
    mar::NodeExecOption {
        .group_id = rt_gid,
        .mode = mar::ExecMode::Periodic,
        .period = mar::Duration::fromFrequency(1000.0),
    }
);

exec.addMaintenance(mar::Duration::fromMilliseconds(200), [&]() {
    // Non-real-time maintenance lane: tryReconnect() or cleanupDeadSubscribers()
});

// Signal handlers may invoke exec.requestStop() directly
exec.spin();
```

### `core/rt_node.hpp` API summary

- `struct RTNodeOption`: `NodeOption node_option`, `osal::Duration period { 10 ms }`, `osal::Duration spin_tail {}`, `osal::ThreadOption thread_option`, `std::uint64_t page_fault_sample_interval { 0ULL }`.
- `struct RTNodeStats`: `std::uint64_t cycle_count`, `std::uint64_t overrun_count`, `std::int64_t max_jitter_ns`, `std::int64_t max_cycle_ns`, `osal::PageFaultStats page_faults`.
- `class RTNode : public Node` (`using Ptr = std::unique_ptr<RTNode>;`, non-copyable, non-movable, `isSelfDriven() == true`):
  - `onBeforeInit()` creates a `CLOCK_MONOTONIC` `timerfd` via `details::scoped_timer_fd_t` and launches the dedicated `osal::Thread` into an idle `wake_event_` wait gate before user `onInit()` runs; `onInitRollback()` stops and joins the worker whenever `onInit()` or `onAfterInit()` returns `false` or throws.
  - `onAfterTransition()` enables `run_enabled_` and notifies `wake_event_` when entering `Running`; `onBeforeStop()` and `onBeforeError()` pause and wake the worker immediately; `onBeforeShutdown()` and `onAfterShutdown()` exit and join the worker thread on external calls, while self-`shutdown()` inside `tick()` defers closing `timer_fd_` and clearing `worker_tid_` until `runWorkerLoop()` exits.
  - Worker loop shares `details::waitNextPeriodicTick()` and `details::rt_loop_telemetry_t` with `Executor` (`run_enabled_` is mutated strictly by lifecycle hooks and `stopWorkerThread()`, preventing lost wakeups on rapid `stop()` -> `start()`). Derived subclasses overriding `tick()` or virtual hooks must call `stop()` or `shutdown()` before derived destruction; non-subclassed callback-driven `RTNode` instances stop and join cleanly in `~RTNode()` without invoking callbacks.

## Implementation and memory layout

### `Lifecycle` state transition graph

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
| `Node` | Quiescent line (`alignas(64)`) | `step_gate_` | Lock-free in-flight `step()` gate (MSB `kStepDrainBit`, low 63 bits count active `step()` calls) synchronized with `Lifecycle::packed_state_` via `seq_cst` fences. |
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

### `Executor` internal layout and startup/shutdown sequence

After freezing registrations at startup, each execution group resides in one stable heap-allocated `exec_group_state_t` record indexed through the lock-free `std::array<std::atomic<exec_group_state_t*>, kMaxGroups> group_ptrs_` table:

- **Hot statistics cache line (`alignas(64)`)**: lock-free atomics `cycle_count`, `overrun_count`, `max_jitter_ns`, `max_cycle_ns`, `minor_faults`, `major_faults`, `stats_reset_epoch`, and `group_stopped`, isolated from `option`, `stop_event`, and `wait_set`.
- **Frozen dispatch tables**: pre-sorted flat array of `exec_node_slot_t` records (sorted by `priority_order` then registration order, referencing `managed_node_t*` with per-node atomic `fault_handled`), an inline `osal::WaitSet<kMaxWaitEntries>`, and O(1) `tag -> trigger / lifecycle_node` index lookups (`tag 0` reserved for `stop_event`), performing zero dynamic allocation during steady-state execution.
- **Race-free stop coordination**: `start()` records spawned kernel TIDs in `owned_tids_` under `control_mtx_`; `stop()` moves `worker_threads_` and `maintenance_thread_` into local variables under `control_mtx_` before unlocking to join, preventing concurrent `stop()` callers from racing on thread handles while preserving self-join detection via `owned_tids_`.

Two-phase startup and async-signal-safe reverse-order shutdown flow:

```mermaid
sequenceDiagram
    participant Caller as Caller / Signal Handler
    participant Exec as Executor
    participant Nodes as Managed Nodes (0..N-1)
    participant Lanes as Group Lanes (osal::Thread)
    participant Maint as Non-RT Maintenance Lane

    Caller->>Exec: start() / spin()
    Exec->>Nodes: Phase 1: initialize() in 0..N-1 order
    Note over Exec,Nodes: On any failure, shut down initialized nodes in reverse and fail fast
    Exec->>Lanes: Spawn osal::Thread workers (zero-heap handshake settles policy/affinity/prefault)
    Exec->>Maint: Spawn maintenance lane and register node LifecycleService fds
    Exec->>Nodes: Phase 2: start() in 0..N-1 order
    Note over Lanes: Workers observe isRunning() == true and enter zero-heap dispatch

    Caller-->>Exec: requestStop() [async-signal-safe: atomic + Event::notify]
    Exec-->>Lanes: stop_event_.notify() wakes blocked WaitSets immediately
    Exec-->>Maint: stop_event_.notify() wakes maintenance lane
    Exec->>Lanes: join() all execution group threads
    Exec->>Maint: join() maintenance lane thread
    Exec->>Nodes: stop() then shutdown() in reverse N-1..0 order
```

## Verification

Covered by [test_lifecycle.cpp](../../test/test_lifecycle.cpp), [test_node.cpp](../../test/test_node.cpp), [test_executor.cpp](../../test/test_executor.cpp), [test_rt_node.cpp](../../test/test_rt_node.cpp), [test_namespace_facade.cpp](../../test/test_namespace_facade.cpp), and [bench_m2_sanitizer.cpp](../../benchmark/src/bench_m2_sanitizer.cpp):

- **Lifecycle (`test_lifecycle.cpp`)**: compile-time `static_assert` checks on `LifecycleSnapshot` size/alignment/offsets/`RawPODMessageCpt` compatibility, non-copyable/non-movable `Lifecycle`, `noexcept` destructors and hot getters, exhaustive `constexpr isValidTransition()` / `toString()` checks, happy-path transitions, `initialized`-gated `Shutdown` and `Recover`, callback refusal and exception capture (`rethrowIfException()`), transition observer ordering, zero-heap same-instance re-entrancy guards (`ReentrantCall` / `std::logic_error`), cross-instance nested transitions, zero-callback destruction, `tryTransition()` `Busy` contention, and concurrent snapshot readers.
- **Node (`test_node.cpp`)**: compile-time checks on `Node` traits, lock-free atomics, `LifecycleServiceRequest` / `LifecycleServiceResponse` wire layouts, and `noexcept` queries; hierarchical name validation and `resolveName()`; subclass and callback-driven lifecycles; `onInit()` and `onAfterInit()` failure gating; `enterSafeState()` ordering and exception forwarding into `error_exception`; zero-callback destruction; `step()` gating, `NodeStats` timing, standard and non-standard exception faulting, and voluntary `stop()` inside `tick()`; `YAMLConfig` and `Logger` attachment (including per-tag severity overrides); direct `Publisher` / `Subscriber` member ownership with safe-state zero-torque publishing; local and multi-process `fork()` `LifecycleService` + `WaitSet` control (including duplicate bind rejection and unknown command error handling); and multi-threaded concurrent stats/snapshot readers verified under GCC Debug + `gcovr`, GCC Release, Clang Release, ASan + LSan + UBSan, and TSan.
- **Executor (`test_executor.cpp`)**: compile-time checks on non-copyable/non-movable `Executor`, `Executor::Ptr`, `Logger::Ptr`, `noexcept` `requestStop()` / `stop()` / stats queries, and `toString()` formatting; cold-path validation of `ExecutorOption`, `ExecGroupOption`, `NodeExecOption`, `kMaxGroups`, `kMaxWaitEntries`, `PeriodicTimer` constraints, `isSelfDriven()` mode enforcement, and runtime mutation guards; two-phase startup ordering and rollback on `onInit()` / `onStart()` failures; reverse-order `stop()` / `shutdown()` and reverse `Node::Ptr` destruction after joining threads; zero-extra-thread inline `spin()` (multi-rate phase grid, `priority_order`, O(1) overrun skipping, `spin_tail`, inline `PeriodicTimer`, and inline self-`stop()`); coalescing `Event`, semaphore `Event`, and raw `pipe2()` fd triggers (including non-running mute and recovery); inline and dedicated maintenance `LifecycleService` + `addMaintenance()` (including cross-process `fork()` control and ordered shutdown on maintenance exceptions); multi-group thread isolation (`getTID()`, `CPUSet`, thread name) and non-stepping supervision of `Supervised` self-driven nodes; all three `FaultPolicy` modes (`Isolate` with `Recover` + `Start`, `StopGroup`, `ShutdownAll`); fast `requestStop()` wakeup during 2-second periodic blocks (`errno` preservation) and real POSIX `SIGUSR1` signal delivery; `ExecutorGroupStats`, `resetStats()`, concurrent stats readers, concurrent `stop()`, and worker self-`stop()`.
- **RTNode (`test_rt_node.cpp`)**: compile-time traits (`isSelfDriven() == true`, non-copyable/non-movable, `RTNode::Ptr`), cold-path option validation, full worker lifecycle (`initialize()`/`start()`/`stop()`/`fault()`/`recover()`/`shutdown()`), `RTNodeStats` and `resetRTStats()`, immediate `stop()` wakeup during 10-second periods, zero-callback callback-driven destruction, rapid `stop()`/`start()` cycles, worker rollback on `onInit()` failure, self-`shutdown()` joining through `shutdown()`, direct `transition(Stop/Shutdown)`, and remote `LifecycleService` `Shutdown`, plus `Executor` `ExecMode::Supervised` `FaultPolicy` enforcement across GCC Debug, GCC Release, Clang 18 Release, ASan + LSan + UBSan, and TSan.
