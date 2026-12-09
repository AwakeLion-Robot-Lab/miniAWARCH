# miniAWARCH layered architecture and design

This document describes the four-layer unidirectional dependency structure of `miniAWARCH`, internal module pipelines, shared-memory layouts, lock-free synchronization mechanisms, and verification strategy. For product positioning, target environments, system-wide engineering contracts, and release milestones, see [Product requirements](PRD.md).

## Layer boundaries and dependencies

Dependencies flow strictly upward from `miniawarch-al` to `miniawarch-core`. Core headers under `include/miniawarch/` contain generic Linux abstractions; board-specific vendor SDK integrations, hardware pinouts, and robot control policies live in external adapters or downstream applications.

```mermaid
flowchart TB
    App["Downstream applications and board adapters"]
    Core["miniawarch-core · Planned: Node, RtNode, Executor, Lifecycle"]
    Comm["miniawarch-comm · layout, Publisher, Subscriber, SeamSynchronizer; Phase 1: comm/msg, zenoh-pico"]
    Utils["miniawarch-utils · Align, MpmcQueue, SpscQueue, Seqlock, MemPool, PacketBuffer, Logger, YamlConfig; Phase 1: CRC"]
    AL["miniawarch-al · SHM, Time; Planned: Event, RtThread, Linux HAL"]

    App --> Core
    App --> Comm
    Core --> Comm
    Core --> Utils
    Core --> AL
    Comm --> Utils
    Comm --> AL
    Utils --> AL
```

## OSAL and HAL layer `miniawarch-al`

The `miniawarch-al` layer encapsulates POSIX Linux primitives behind type-safe C++20 interfaces.

### Shared memory `osal/shm`

> [!TIP]
> **Module highlights**
>
> - `SHMOpenMode` paired with the publisher's exclusive file lock separates active publisher contention from crashed-process leftovers.
> - A restarted publisher recovers stale `/dev/shm` segments automatically while live subscribers mapped to the previous backing pages continue reading safely.

[shm.hpp](../include/miniawarch/osal/shm.hpp) and [shm_impl.hpp](../include/miniawarch/impl/osal/shm_impl.hpp) provide `SHM<SHMType>` with three mapping modes:

- `SHMType::Normal`: POSIX shared memory mapped under `/dev/shm/aw_<name>`.
- `SHMType::Persistent`: file-backed shared memory retained across restarts.
- `SHMType::Anonymous`: anonymous shared mapping created via `memfd_create()` with size sealing (`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`) and shared between parent and child processes.

`isOwner()` and `isCreated()` report segment ownership and creation state, and `SHMOpenMode` offers `CreateExclusive`, `CreateOrRecover`, and `OpenExisting` modes. Owners acquire a non-blocking exclusive file lock before sizing the segment and recover stale leftovers automatically on collision: `SHMType::Normal` unlinks and recreates the segment while existing subscriber mappings stay valid under POSIX, and `SHMType::Persistent` takes over the persisted file bytes. Subscribers attach with `OpenExisting` so publisher recovery proceeds immediately.

### Time primitives and periodic waiting `osal/time`

> [!TIP]
> **Module highlights**
>
> - Distinct 8-byte types isolate monotonic and wall-clock domains at compile time.
> - `Duration` uses saturating integer arithmetic at 64-bit bounds.
> - `PeriodicTimer` retries signal interruptions, snaps back onto the absolute phase grid in O(1) on overrun, and reports jitter and missed ticks through `TickInfo`.

![miniAWARCH real-time clocks and periodic timer pipeline](assets/diagrams/osal-time-pipeline.svg)

[time.hpp](../include/miniawarch/osal/time.hpp) and [time_impl.hpp](../include/miniawarch/impl/osal/time_impl.hpp) provide deterministic clock, duration, sleep, and periodic loop primitives:

- **Saturating 8-byte `Duration`**: Stores signed 64-bit nanoseconds as a trivially copyable value. Addition, subtraction, scaling, and negation saturate at 64-bit integer bounds. Floating-point factories `fromSecondsDouble()` and `fromFrequency()` validate finiteness and representable integer limits before rounding.
- **Compile-time clock-domain isolation**: Template base `TimePointBase<Derived>` produces two distinct 8-byte types, `MonotonicTimePoint` for `CLOCK_MONOTONIC` and `RealtimeTimePoint` for `CLOCK_REALTIME`. Subtracting or comparing timestamps across domains fails at compile time.
- **Exact POSIX `timespec` round-trip**: `nsToTimespec()` normalizes nanoseconds into `[0, 999'999'999]` for negative timestamps, and `timespecToNs()` shifts negative seconds toward zero before multiplying by `10^9` so extreme 64-bit values convert without overflow.
- **Signal-safe waiting**: `sleepUntil()` sleeps on absolute `CLOCK_MONOTONIC` deadlines and retries on `EINTR`. `sleepFor()` computes an absolute monotonic deadline and calls `sleepUntil()`. `spinUntil()` polls the monotonic clock using architecture pause hints (`yield` on ARM/AArch64 and `__builtin_ia32_pause()` on x86/x86_64).
- **Phase-locked `PeriodicTimer` and `Stopwatch`**: `PeriodicTimer` schedules wakeups on integer multiples of the period. On overrun, `wait()` computes skipped ticks in O(1), advances to the next grid boundary, returns `TickInfo` with expected time, actual time, delta, and missed ticks, and updates `tickCount()` and `missedTickCount()`. Upper layers decide how to react to overruns. `Stopwatch` provides monotonic `elapsed()` and single-sample `lap()` timing.

### Planned OSAL and Linux HAL modules

Phase 1 adds `osal/event.hpp` and `osal/rt_thread.hpp` for event waiting, real-time `SCHED_FIFO` scheduling, CPU affinity pinning, memory locking, and configurable thread memory reservation. Phase 3 adds generic Linux peripheral interfaces under `include/miniawarch/hal/` (`gpio.hpp`, `pwm.hpp`, `spi.hpp`, and `uart.hpp`) alongside ARM64 target board bring-up.

## Utilities layer `miniawarch-utils`

The `miniawarch-utils` layer supplies alignment utilities, lock-free queues, seqlock synchronization mechanisms, cross-process shared-memory pooling, asynchronous logging, and thread-safe YAML configuration management.

### Alignment, lock-free queues, seqlock synchronization, and shared-memory pool

> [!TIP]
> **Module highlights**
>
> - `utils/align` centralizes `kCacheLineSize`, overflow-checked power-of-2 capacity and alignment calculations, and pointer alignment validation shared across `utils` and `comm`.
> - `MpmcQueue`, `SpscQueue`, and `Seqlock` combine power-of-2 bitmask indexing with 64-byte cache-line isolation for lock-free, heap-free hot paths.
> - `MemPool` lays out its free slot ring and payload slots contiguously in shared memory and validates slot generations while updating cross-process reference counts in one atomic compare-and-swap.
> - `WriteHandle` and `ReadHandle` are process-local memory view objects built by each process's `MemPool` view from its mapped virtual base, reclaiming slots automatically on scope exit.

![miniAWARCH lock-free concurrency primitives](assets/diagrams/utils-lockfree-primitives.svg)

- **`utils/align`**: Defined in [align.hpp](../include/miniawarch/utils/align.hpp), providing `kCacheLineSize` (64 bytes), `isPow2()` and `isPow2Capacity()` restricted to standard unsigned integer types, overflow-checked `alignUp()` and `roundUpPow2()`, and `isAligned()`. Lock-free rings, shared-memory pools, packet buffers, logger counters, and topic wire layouts call these helpers directly.
- **`MpmcQueue<DataT, Allocator>`**: Defined in [mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) and [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp). This bounded multi-producer multi-consumer lock-free ring rounds capacity to a power of 2 for bitmask indexing. Each cell carries an atomic sequence tag for write-ready, read-ready, and recycle states, while write and read indices occupy separate 64-byte cache lines. Compile-time assertions verify lock-free and nothrow-assignable traits, and `getWritePosition()` exposes monotonic write progress for flush barriers.
- **`SpscQueue<DataT>`**: Defined in [spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp) and [spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp). This single-producer single-consumer lock-free ring isolates read and write indices on separate 64-byte cache lines and supports in-place construction and explicit `std::launder`-guarded destruction over aligned storage.
- **`Seqlock` synchronization mechanism**: Defined in [seqlock.hpp](../include/miniawarch/utils/seqlock.hpp), providing `seqlock_write()`, `seqlock_read()`, `seqlock_batch_read()`, and C++20 `std::atomic_ref` atomic byte-copy helpers. Writers mark a slot odd before writing and even after finishing; readers verify matching even sequence numbers before and after copying, discard torn copies, advance to the latest slot when lapped, and cap retries at 16 attempts. It serves both small-payload inline rings and cross-process `PacketBuffer` descriptor exchange for acquiring `MemPool` handles.
- **`MemPool`**: Defined in [mempool.hpp](../include/miniawarch/utils/mempool.hpp) and [mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp). Over caller-provided 64-byte-aligned memory, it lays out four contiguous regions: `PoolHeader` storing dimensions and stride, a fixed-layout lock-free `FreeSlotRing` holding free slot indices, a 64-byte-aligned `SlotMetaTable` packing generation and reference count into one 64-bit atomic word per slot, and a 64-byte-aligned payload storage region `SlotData`. It provides two move-only handles: `WriteHandle` from `tryAlloc()` with `data()` and `as<T>()` that auto-reclaims if dropped uncommitted, and read-only `ReadHandle` from `tryAcquire()` that decrements the reference count on destruction and returns the slot index to the free ring at zero.

### Asynchronous logger `utils/logger`

> [!TIP]
> **Module highlights**
>
> - Fixed-capacity inline `LogEvent` records and dual priority queues keep real-time log submission free of heap allocation while protecting `ERROR` and `FATAL` records during diagnostic bursts.
> - Runtime filters switch atomically through a lock-free double buffer without locking producers.
> - `FileAppender` batches writes in a fixed buffer with `fsync()` on critical severities to limit SD/eMMC write amplification while preserving crash logs.

![miniAWARCH dual-queue async logging pipeline](assets/diagrams/utils-logger-pipeline.svg)

[logger.hpp](../include/miniawarch/utils/logger.hpp) and [logger_impl.hpp](../include/miniawarch/impl/utils/logger_impl.hpp) decouple real-time log producers from terminal and flash I/O:

- **Fixed-capacity inline `LogEvent`**: Stores monotonic and wall-clock microsecond timestamps, cached process and thread IDs, source location, sequence number, and fixed inline arrays for host, tag, and message text. Events live inside queue cells with zero heap allocation and mark overflow via `isTruncated()`.
- **Dual priority queues**: `VERBOSE` through `WARN` route into `normal_queue_`, while `ERROR` and `FATAL` route into `critical_queue_`. Diagnostic bursts drop only inside the normal queue, and the worker drains the critical queue first in every batch. Each queue maintains a 64-byte-isolated atomic drop counter.
- **Lock-free double-buffered runtime configuration**: Hostname, per-tag severity overrides, tag substring filters, and keyword filters live in two configuration slots. Producers pin the active slot with atomic reference counting without locking. Writers serialize under a mutex, wait until the inactive slot has zero active readers, update it, and flip the active slot atomically.
- **Single-pass admission and deterministic lifecycle**: `LOG_*`, `LOG_PRINTF_*`, and `LOG_FMT_*` macros strip messages below the compile-time level and check enablement and threshold before evaluating arguments. Producers construct each event in place under atomic admission tracking. `stop()` closes admission, waits for active producers to finish, drains both rings, joins the worker, and flushes appenders. `flush()` records write positions and waits via C++20 atomic wait until prior records finish draining.
- **Flash-conscious appenders**: `BaseAppender` formats events using a field bitmask and optional ANSI colors. `ConsoleAppender` writes to standard output, standard error, or a serial tty descriptor. `FileAppender` buffers writes in a fixed array, rotates files from `<path>` to `<path>.N-1` on size limits, and calls `fsync()` on `flush()` or critical severities. The module also provides `hexdump()` and `AssertHook`.

### YAML configuration manager `utils/yaml_parser`

> [!TIP]
> **Module highlights**
>
> - `fromFile()` and `reload()` parse and validate into an isolated tree before swapping active state, leaving live parameters intact on malformed files.
> - `save()` writes a sibling temporary file, flushes with `fsync()`, replaces the target atomically with `rename()`, and flushes the parent directory to survive power loss.
> - `onChange()` dispatches watchers after releasing the exclusive lock so callbacks can read, update, or unsubscribe safely.

![miniAWARCH thread-safe YAML configuration pipeline](assets/diagrams/utils-yaml-pipeline.svg)

[yaml_parser.hpp](../include/miniawarch/utils/yaml_parser.hpp) and [yaml_parser_impl.hpp](../include/miniawarch/impl/utils/yaml_parser_impl.hpp) provide thread-safe typed access over `rapidyaml 0.16.0`:

- **Read/write locking and dot-path indexing**: A `std::shared_mutex` allows concurrent reads and exclusive writes. Dot-separated paths such as `sensors.imu.0.rate_hz` traverse nested mappings and sequences, automatically creating intermediate mapping nodes on write while validating existing sequence indices.
- **Strict typed conversion**: `get<T>()` and `set<T>()` support `bool`, signed and unsigned integers, floating-point values including `.inf`, `-.inf`, and `.nan`, `std::string`, `std::vector<T>`, and `std::array<T, N>`. Malformed text and range overflows throw typed exceptions immediately.
- **Strong exception safety on load and reload**: `fromFile()` and `reload()` parse into an isolated tree before constructing or swapping state under the write lock.
- **Power-loss-safe file persistence**: `save()` serializes to a temporary file in the target directory, calls `fsync()`, replaces the target atomically with `rename()`, and flushes the parent directory.
- **Unlocked re-entrant callback dispatch**: `onChange()` and `offChange()` subscribe to key-prefix updates. Matching callbacks are snapshotted under the write lock and invoked after releasing the lock so watchers can safely query, mutate, or unsubscribe. Phase 2 pairs this with a lock-free double-buffered atomic snapshot primitive to deliver validated parameter structs to real-time control loops.

### Planned checksum and math utilities

Cyclic redundancy check helpers (`utils/crc.hpp`) are scheduled for Phase 1. Fixed-size SIMD matrix helpers (`utils/eigen.hpp`) and rigid-body transform utilities (`utils/tf.hpp`) are scheduled for Phase 2.

## Communication layer `miniawarch-comm`

The `miniawarch-comm` layer builds local shared-memory topics and standard fixed-width messages on top of `osal/shm`, `utils/seqlock`, `utils/mempool`, and `utils/packet_buffer`.

### Dual-channel shared-memory IPC

> [!TIP]
> **Module highlights**
>
> - Compile-time dispatch splits traffic at 64 bytes (one CPU cache line): payloads up to 64 bytes use an inline `/dev/shm` seqlock ring, and larger payloads use `PacketBuffer` plus `MemPool`.
> - `PacketBuffer` and `MemPool` act as per-process local views mapped onto the same physical RAM segment: processes exchange only a 24-byte integer descriptor in the three-cache-line control block, then construct process-local `WriteHandle` and `ReadHandle` view objects from their own virtual bases for concurrent zero-copy reads through per-process page tables.
> - Large payloads expose `tryLoan()`, `publish()`, and `tryBorrow()`, with O(1) late-joining attachment at the latest frame.

[layout.hpp](../include/miniawarch/comm/layout.hpp), [base_publisher.hpp](../include/miniawarch/comm/base_publisher.hpp), [base_subscriber.hpp](../include/miniawarch/comm/base_subscriber.hpp), [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp), [publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp), and [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) implement latest-wins single-writer multi-reader topics over POSIX shared memory, built on CRTP bases `BasePublisher<Derived, MsgT>` and `BaseSubscriber<Derived, MsgT>` that own the shared logical `topic_` state and enforce static dispatch across local IPC, real-time, and remote bridge subclasses.

![miniAWARCH shared-memory IPC pipeline](assets/diagrams/comm-ipc-pipeline.svg)

CPUs fetch RAM into per-core caches in 64-byte cache lines; concurrent updates to neighboring variables on the same line trigger repeated cache invalidations across cores. The communication layer uses 64 bytes as both the cache-line isolation boundary and the compile-time dual-channel threshold: messages with `sizeof(MsgT) <= 64` bytes travel over an inline `/dev/shm` seqlock ring, while larger messages use `PacketBuffer` plus `MemPool`.

Large payloads flow across independent processes in six lock-free steps:

1. **Loan a writable slot**: The publisher calls `Publisher<MsgT>::tryLoan()`, routing through `PacketBuffer::tryReserve()` and `MemPool::tryAlloc()`, which pops a free slot index from the free ring, bumps generation, sets refcount to 1, and returns `MemPool::WriteHandle`. When saturated, `PacketBuffer` increments `dropped_` on its isolated cache line and returns empty.
2. **Write payload in place**: The publisher writes `MsgT` via `handle.as<MsgT>()` or `handle.data()` into its virtual address, which its process page table maps into the physical `/dev/shm` page.
3. **Publish descriptor via seqlock**: `publisher.publish(std::move(handle))` invokes `PacketBuffer::commit()`, updating the 24-byte latest descriptor through a seqlock, advancing the publish index, and releasing the previous frame's writer pin. Uncommitted `WriteHandle` objects return their slot automatically on scope exit.
4. **Poll and verify descriptor**: Each subscriber calls `Subscriber<MsgT>::tryBorrow()`, checks for a newer frame, and reads the 24-byte descriptor through `PacketBuffer::tryAcquire()` with before-and-after even seqlock verification.
5. **Pin slot and read in place**: `MemPool::tryAcquire()` verifies the generation and increments refcount in one atomic compare-and-swap, constructing a process-local read-only `MemPool::ReadHandle` view from the subscriber's mapped virtual base. Subscribers and `zenoh-pico` bridges read the same physical RAM page concurrently through their own page tables.
6. **Reclaim on scope exit**: When a `ReadHandle` leaves scope, its destructor atomically decrements refcount; whichever holder drops the count from 1 to 0 pushes the slot index back into the free ring.

The three contiguous sections of a shared-memory topic segment are organized as follows:

| Section | Header | Layout and responsibility |
| --- | --- | --- |
| Topic header `TopicHeader` | [layout.hpp](../include/miniawarch/comm/layout.hpp) | 256-byte aligned header. Cache line 0 stores the `"AWIPC"` ready magic, version, message size and alignment, type identity, channel mode, depth, and mapped byte size; cache line 1 isolates `head`. Also provides deterministic `<namespace>/<topic>` shared-memory name encoding. |
| Control block `PacketBuffer` | [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp) | 192-byte control block split across three 64-byte cache lines: line 0 for read-only config, line 1 for seqlock sequence, publish progress, and the 24-byte atomic descriptor words, and line 2 for the `dropped` counter. Tracks the latest committed frame's writer handle and releases it on the next commit or destruction. |
| Pool or inline ring | [mempool.hpp](../include/miniawarch/utils/mempool.hpp) | Large-payload topics place `PoolHeader`, `FreeSlotRing`, `SlotMetaTable`, and `SlotData` right after the control block with default depth 8. Small-payload topics place a 64-byte-aligned inline seqlock ring (`seq_array_` and `data_`) right after `TopicHeader` with default depth 64 using relaxed C++20 `std::atomic_ref` payload transfers; each subscriber keeps a private cursor and uses `publish(const MsgT&)` and `subscribe(MsgT&)`. |

### Multi-channel message synchronization `comm/ipc/seam_synchronizer`

> [!TIP]
> **Module highlights**
>
> - Implements the IEEE RTSS 2023 optimal bounded-disparity SEAM algorithm across any `N >= 2` channels using C++20 variadic fold expressions and zero heap allocation.
> - Enforces exact unsigned nanosecond disparity comparison against `osal::Duration`, per-channel non-decreasing timestamp monotonicity, and immediate slot destruction on prune or pop for move-only handle types.

[seam_synchronizer.hpp](../include/miniawarch/comm/ipc/seam_synchronizer.hpp) and [seam_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp) provide `SeamSynchronizer<QueueCapacity, MsgTs...>`:

- **Optimal front pruning**: While all `N` channel rings are non-empty, `trySync()` computes `(t_min, t_max)` across channel fronts. When `t_max - t_min <= bound`, all fronts pop together into a synchronized tuple; when `t_max - t_min > bound`, every front lagging behind `t_max` by more than `bound` is pruned without losing any feasible future match, handling cross-channel transport skew cleanly.
- **Zero-allocation inline rings and telemetry**: Each channel stores an inline `std::array` of `QueueCapacity` timestamped `std::optional<MsgT>` slots, immediately releasing pinned handles on pop or prune and tracking `droppedCount<I>()`, `discardedCount<I>()`, `outOfOrderCount<I>()`, and `syncedCount()`.
- **Unified subscriber integration**: `TimestampTraits<MsgT>` extracts timestamps automatically from `timestamp_ns`, `timestamp_us`, `MonotonicTimePoint`, `RealtimeTimePoint`, or custom specializations, and `poll()` / `pollAndSync()` work with any `SubscriberLike` transport.

### Standard messages and planned remote bridge

- **Built-in `.proto` schemas**: `include/miniawarch/comm/msg/imu.proto`, `servo.proto`, and Phase 1 `log.proto` define fixed-width standard message types compiled via `nanopb` into `miniawarch-comm-msgs`.
- **Planned remote telemetry and real-time extensions**: Phase 1 integrates `zenoh-pico` C++ wrappers and `IpcLogAppender`, reusing local topic names and payloads for external visualization tools (`PlotJuggler`, `Foxglove`, `rqt`, `awakelion-viewer`), alongside `rt_publisher.hpp` and `rt_subscriber.hpp`.

## Core runtime layer `miniawarch-core`

`include/miniawarch/core/` (`node.hpp`, `rt_node.hpp`, `executor.hpp`, `lifecycle.hpp`) is scheduled for Phase 2. It composes timing, real-time threading, events, logging, configuration, and communication into lifecycle nodes, executors, and lock-free parameter updates.

## Verification strategy

All implemented modules have automated GoogleTest suites under `test/` sharing [test/utils.hpp](../test/utils.hpp):

| Test suite | Verified behavior |
| --- | --- |
| [test_align.cpp](../test/test_align.cpp) | Compile-time and runtime validation of `kCacheLineSize`, `isPow2()`, `isPow2Capacity()` (excluding `bool`, signed, and character types), overflow-safe `alignUp()` and `roundUpPow2()`, `isAligned()`, and `MpmcQueue`/`SpscQueue` capacity rounding and bounds. |
| [test_time.cpp](../test/test_time.cpp) | `Duration` saturation and floating-point bounds, compile-time clock isolation, extreme `timespec` round-trips, signal-interruption retry, `PeriodicTimer` phase grid and overrun skip, `Stopwatch`, and multi-threaded concurrency. |
| [test_logger.cpp](../test/test_logger.cpp) | Compile-time stripping, dual-queue critical isolation and drop accounting, concurrent runtime filter updates, `ConsoleAppender` descriptor output, `FileAppender` buffering and rotation, `hexdump`, `AssertHook`, and multi-producer stress tests. |
| [test_yaml_parser.cpp](../test/test_yaml_parser.cpp) | Dot-path and sequence traversal, typed scalar and container parsing, `null`/`.inf`/`.nan` round-trips, strong exception safety on invalid reload, atomic `save()`, `onChange`/`offChange` re-entrancy, and multi-threaded reader/writer contention. |
| [test_shm.cpp](../test/test_shm.cpp) | `Normal`, `Persistent`, and `memfd_create()` size-sealed `Anonymous` mappings, `SHMOpenMode` modes, `EWOULDBLOCK` active-owner protection, `fork()` sharing, and `SIGKILL` crash recovery preserving surviving subscriber mappings. |
| [test_mempool.cpp](../test/test_mempool.cpp) | 64-byte alignment and layout validation, `WriteHandle`/`ReadHandle` RAII lifecycle, uncommitted slot auto-reclaim, pool saturation, 48-bit generation ABA rejection, and multi-threaded acquire/release stress with zero slot leaks. |
| [test_packet_buffer.cpp](../test/test_packet_buffer.cpp) | Three-cache-line `ControlBlock` validation, `<namespace>/<topic>` encoding, `tryReserve()`/`commit()`/`tryAcquire()`, drop accounting, destructor pin release, and single-writer multi-reader concurrency. |
| [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp) | CRTP `BasePublisher`/`BaseSubscriber` concepts, `final` derived types, protected lifecycle and `noexcept` propagation, compile-time 64-byte dual-channel dispatch, O(1) late joining, `TypeId` and wire contract validation, `fork()` cross-process zero-copy transfer, `SIGKILL` publisher recovery, and multi-reader stress. |
| [test_seam_synchronizer.cpp](../test/test_seam_synchronizer.cpp) | Bound validation, zero-bound exact sync, cross-channel skew pruning, 3-channel multi-rate optimal matching, overflow eviction, equal timestamps, out-of-order rejection, extreme 64-bit timestamps, move-only handles, and `comm::ipc` `pollAndSync()` integration. |

GitHub Actions ([ci.yml](../.github/workflows/ci.yml)) builds (`xmake build -g tests`) and executes (`xmake test -g tests -v`) all test targets on `ubuntu-22.04` and `ubuntu-24.04` across `release`, `debug`, and AddressSanitizer + UndefinedBehaviorSanitizer configurations on every push and pull request targeting `main`.

## Next steps

- [miniAWARCH overview](../README.md)
- [Product requirements](PRD.md)
- [Set up the development environment](DEV_SETUP.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [View changelog](../CHANGELOG.md)
