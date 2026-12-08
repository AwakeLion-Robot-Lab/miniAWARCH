<p align="right">
  English | <a href="ARCHITECTURE.zh_CN.md">简体中文</a>
</p>

# miniAWARCH layered architecture and design

`miniAWARCH` separates real-time embedded robotics infrastructure into four unidirectional layers so control hot paths remain deterministic while initialization, configuration, and storage paths remain safe and observable.

## Layer boundaries and engineering invariants

Dependencies flow strictly upward from `miniawarch-al` to `miniawarch-core`. Core headers under `include/miniawarch/` contain generic Linux abstractions; board-specific vendor SDK integrations, hardware pinouts, and robot control policies live in external adapters or downstream applications.

```mermaid
flowchart TB
    App["Downstream applications and board adapters"]
    Core["miniawarch-core (planned: Node, RtNode, Executor, Lifecycle)"]
    Comm["miniawarch-comm (PacketBuffer, Publisher, Subscriber, comm/msg, zenoh-pico)"]
    Utils["miniawarch-utils (MpmcQueue, SpscQueue, Seqlock, MemPool, Logger, YamlConfig)"]
    AL["miniawarch-al (OSAL: SHM, Time; planned: Event, RtThread, Linux HAL)"]

    App --> Core
    App --> Comm
    Core --> Comm
    Core --> Utils
    Core --> AL
    Comm --> Utils
    Comm --> AL
    Utils --> AL
```

Every layer adheres to three system-wide invariants:

| Concern | Design rule |
| --- | --- |
| Real-time hot paths | Publishing, subscribing, log event submission, and periodic waiting stay lock-free, free of heap allocation, `noexcept`, and separated onto 64-byte cache lines where atomic counters are shared. |
| Initialization and cold paths | Configuration parsing, POSIX system calls, and wire-layout checks fail immediately through typed exceptions (`std::invalid_argument`, `std::runtime_error`, `std::system_error`). File persistence uses atomic temporary-file replacement with `fsync()`. |
| Explicit drop and overrun visibility | Full memory pools, saturated logger queues, and missed periodic ticks report losses through explicit return values, structured tick reports, and monotonic atomic counters. |

## OSAL and HAL layer (`miniawarch-al`)

The `miniawarch-al` layer encapsulates POSIX Linux primitives behind type-safe C++20 interfaces.

### Shared memory (`osal/shm`)

[shm.hpp](../include/miniawarch/osal/shm.hpp) and [shm_impl.hpp](../include/miniawarch/impl/osal/shm_impl.hpp) provide `SHM<SHMType>` with three mapping modes:

- `SHMType::Normal`: POSIX shared memory mapped under `/dev/shm/aw_<name>`.
- `SHMType::Persistent`: file-backed shared memory retained across restarts.
- `SHMType::Anonymous`: anonymous shared mapping shared between parent and child processes.

Ownership is tracked explicitly through `is_owner()`. The creating process initializes the region and unlinks it during RAII destruction; joining processes map the existing backing object and unmap without removing the shared name.

### Time primitives and periodic waiting (`osal/time`)

[time.hpp](../include/miniawarch/osal/time.hpp) and [time_impl.hpp](../include/miniawarch/impl/osal/time_impl.hpp) provide deterministic clock, duration, sleep, and periodic loop primitives:

- **Saturating 8-byte `Duration`**: Stores signed 64-bit nanoseconds (`sizeof(Duration) == 8`, trivially copyable). Addition, subtraction, scaling, and unary negation of `INT64_MIN` saturate at `INT64_MIN` and `INT64_MAX` (`detail::kInt64Min`, `detail::kInt64Max`), eliminating signed-overflow undefined behavior on control paths. Floating-point factories (`fromSecondsDouble()`, `fromFrequency()`) validate finiteness and exact IEEE-754 double bounds (`[-2^63, 2^63 - 1024]`) before rounding.
- **Compile-time clock-domain isolation**: CRTP `TimePointBase<Derived>` produces distinct 8-byte types `MonotonicTimePoint` (`CLOCK_MONOTONIC`) and `RealtimeTimePoint` (`CLOCK_REALTIME`). Subtracting or comparing timestamps across different clock domains fails at compile time.
- **Exact POSIX `timespec` round-trip**: `nsToTimespec()` normalizes `tv_nsec` into `[0, 999'999'999]` for negative timestamps, and `timespecToNs()` shifts negative `tv_sec` toward zero before multiplying by `10^9` so `INT64_MIN` converts back without intermediate overflow.
- **Interrupt-resilient waiting**: `sleepUntil()` calls `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` in a retry loop on `EINTR` to avoid relative wakeup drift. `sleepFor()` computes an absolute monotonic deadline and delegates to `sleepUntil()`. `spinUntil()` polls `CLOCK_MONOTONIC` with architecture-specific pause hints (`yield` on ARM/AArch64 and `__builtin_ia32_pause()` on x86/x86_64).
- **Phase-locked `PeriodicTimer` and `Stopwatch`**: `PeriodicTimer` schedules wakeups on an integer multiple phase grid (`expected_wakeup + k * period`). On deadline overrun, `wait()` calculates missed ticks in O(1) via `(late_ns / period_ns) + 1`, advances `next_wakeup_` to the next grid boundary, returns `TickInfo` (`expected_wakeup`, `actual_wakeup`, `dt`, `missed_ticks`, `jitter()`, `overrun()`), and updates `tickCount()` and `missedTickCount()`. Upper layers decide how to react to overruns using `TickInfo`. `Stopwatch` provides monotonic `elapsed()` and atomic-baseline `lap()` measurements.

### Planned OSAL and Linux HAL modules

`osal/event.hpp` and `osal/rt_thread.hpp` (real-time `SCHED_FIFO` scheduling, CPU affinity pinning, and `mlockall`) are scheduled for Phase 1. Generic Linux peripheral interfaces under `include/miniawarch/hal/` (`gpio.hpp`, `pwm.hpp`, `spi.hpp`, `uart.hpp`) are scheduled for Phase 2.

## Utilities layer (`miniawarch-utils`)

The `miniawarch-utils` layer supplies lock-free concurrency primitives, asynchronous logging, and thread-safe YAML configuration management.

### Lock-free concurrency primitives

- **`MpmcQueue<DataT, Allocator>`** ([mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp), [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp)): Bounded Vyukov multi-producer multi-consumer ring buffer with power-of-2 capacity rounding and bitmask slot indexing. Each cell stores an atomic `sequence_` tag encoding write-ready, read-ready, and next-lap states; `wIdx_` and `rIdx_` sit on separate 64-byte cache lines. Compile-time `static_assert` checks enforce `is_always_lock_free` and `is_nothrow_assignable_v`. `getWritePosition()` exposes the monotonic producer ticket used for flush barriers.
- **`SpscQueue<DataT>`** ([spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp), [spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp)): Power-of-2 single-producer single-consumer ring buffer with 64-byte isolated atomic indices.
- **`Seqlock` helpers** ([seqlock.hpp](../include/miniawarch/utils/seqlock.hpp)): `seqlock_write()`, `seqlock_read()`, and `seqlock_batch_read()` coordinate non-blocking single-writer multi-reader ring slots. Writers mark slots odd before writing payloads and even after publishing with release fences; readers validate sequence consistency before and after reading with acquire fences, discard torn copies, skip ahead to the latest slot when lapped, and cap retries at `seqlock_max_attempts` (`16`).
- **`MemPool`** ([mempool.hpp](../include/miniawarch/utils/mempool.hpp), [mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp)): Fixed-size cross-process reference-counted pool laid out inside caller-owned 64-byte-aligned memory. The owner initializes the embedded free ring and slot table and publishes the `"POOL"` `magic` field last with a release store. Each slot maintains an atomic `(refcount, generation)` pair to reject stale descriptors (ABA protection) and double releases. Readers hold move-only RAII `Borrow` tokens that return slots to the free ring when the final reference drops to zero.

### Asynchronous logger (`utils/logger`)

[logger.hpp](../include/miniawarch/utils/logger.hpp) and [logger_impl.hpp](../include/miniawarch/impl/utils/logger_impl.hpp) decouple real-time log producers from terminal and flash I/O:

```mermaid
flowchart LR
    Prod["Producers (LOG_* / log / logPrintf / logFormat)"]
    Pre["Compile-time strip + atomic fast check + double-buffered config"]
    Crit["critical_queue_ (MpmcQueue: ERROR / FATAL)"]
    Norm["normal_queue_ (MpmcQueue: VERBOSE - WARN)"]
    Worker["Background worker thread (critical-first batch drain)"]
    Console["ConsoleAppender (POSIX fd / tty)"]
    File["FileAppender (fixed buffer + size rotation + fsync)"]

    Prod --> Pre
    Pre --> Crit
    Pre --> Norm
    Crit --> Worker
    Norm --> Worker
    Worker --> Console
    Worker --> File
```

- **Fixed-capacity inline `LogEvent`**: Stores `CLOCK_MONOTONIC` and `CLOCK_REALTIME` microsecond timestamps, cached PID and Linux TID, `std::source_location`, sequence number, and inline fixed-capacity `host_`, `tag_`, and `msg_` arrays. Instances live directly inside `MpmcQueue<LogEvent>` with zero heap allocation and record overflow via `isTruncated()`.
- **Dual MPMC priority rings**: `normal_queue_` (`VERBOSE` through `WARN`) and `critical_queue_` (`ERROR` and `FATAL`) operate independently. High-volume diagnostic traffic saturates only `normal_queue_` while preserving room for fault messages, and the worker drains `critical_queue_` before `normal_queue_`. Both rings maintain 64-byte-isolated atomic drop counters (`getNormalDroppedCount()`, `getCriticalDroppedCount()`).
- **Double-buffered lock-free runtime configuration**: Hostname, per-tag severity overrides (`setTagLevel()`), tag substring filters (`setFilterTag()`), and keyword filters (`setFilterKeyword()`) reside in two `config_slot_t` snapshots (`config_slots_[2]`). Producers acquire the active slot with atomic `fetch_add` without locking. Writers serialize on `config_mtx_`, wait until the inactive slot has zero active readers, mutate the snapshot, and flip `active_config_slot_`.
- **Single-pass admission and deterministic lifecycle**: `LOG_*`, `LOG_PRINTF_*`, and `LOG_FMT_*` macros strip messages below `MINIAWARCH_LOG_COMPILE_LEVEL` at compile time and check output enablement and global threshold before evaluating formatting arguments. `log()`, `logPrintf()`, and `logFormat()` construct one `LogEvent` via `makeEvent()` and pass it by reference into `submitValidated()` to avoid extra copies. Admission uses a single atomic word `submission_state_` packing `kStoppedMask` (MSB) and a 63-bit in-flight producer count so `stop()` closes admission, waits for active producers to finish, drains both rings, joins the worker, and flushes appenders. A thread-local `active_worker_logger_` guard rejects re-entrant `stop()` calls from inside appender callbacks. `flush()` snapshots monotonic write positions and waits on `flush_seq_` via C++20 `std::atomic::wait`.
- **Flash-conscious appenders**: `BaseAppender` formats events into a fixed line buffer using the `LogFormat` bitmask and optional ANSI colors. `ConsoleAppender` writes directly to `STDOUT_FILENO`, `STDERR_FILENO`, or an explicit POSIX descriptor such as a serial tty. `FileAppender` buffers formatted lines inside a fixed `MINIAWARCH_LOG_FILE_BUF_SIZE` array, rotates files as `<path>` -> `<path>.0` .. `<path>.N-1` when crossing `max_file_size_`, and calls `fsync()` on `flush()` and whenever event severity reaches `sync_level_` (default `ERROR`).

### YAML configuration manager (`utils/yaml_parser`)

[yaml_parser.hpp](../include/miniawarch/utils/yaml_parser.hpp) and [yaml_parser_impl.hpp](../include/miniawarch/impl/utils/yaml_parser_impl.hpp) provide thread-safe typed access over `rapidyaml 0.16.0`:

- **Read/write locking and dot-path indexing**: A `std::shared_mutex` allows concurrent reads (`get()`, `has()`, `isNull()`, `keys()`, `toString()`) and exclusive writes (`set()`, `erase()`, `clear()`, `reload()`). Dot-separated paths (`a.b.0.c`) traverse nested maps and sequences, creating intermediate map nodes automatically on `set()` while validating numeric sequence indices on existing sequences.
- **Strict typed conversion**: `get<T>()` and `set<T>()` support `bool`, signed/unsigned integers, floating-point numbers (including YAML `.inf`, `-.inf`, `.nan`), `std::string`, `std::vector<T>`, and `std::array<T, N>`. Integer parsing rejects trailing garbage and out-of-range values with typed exceptions.
- **Strong exception safety on load and reload**: `fromFile()` and `reload()` read and parse the entire file into an isolated `ryml::Tree` before constructing or swapping internal state under exclusive lock. Parse failures leave the active configuration unchanged.
- **Power-loss-safe file persistence**: `save()` serializes into a temporary file created in the target file's directory, writes all bytes, calls `fsync()` on the file descriptor, atomically replaces the destination path with `rename()`, and `fsync()`s the parent directory.
- **Lock-free callback dispatch**: `onChange()` and `offChange()` register key-prefix watchers fired on value changes during `set()`, `erase()`, `clear()`, and `reload()`. Matching callbacks are snapshotted under the write lock and executed after releasing the lock so watchers can safely read, mutate, or unsubscribe without deadlocking.

### Planned math utilities

Fixed-size SIMD matrix and state-estimation helpers (`utils/eigen.hpp`) and rigid-body transform utilities (`utils/tf.hpp`) are scheduled for Phase 2.

## Communication layer (`miniawarch-comm`)

The `miniawarch-comm` layer builds local shared-memory topics and standard fixed-width messages on top of `osal/shm`, `utils/seqlock`, and `utils/mempool`.

### Dual-channel shared-memory IPC

[packet.hpp](../include/miniawarch/comm/packet.hpp), [publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp), and [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) implement latest-wins single-writer multi-reader topics over POSIX shared memory:

```mermaid
flowchart LR
    Pub["Publisher::publish()"]
    Check{"sizeof(MsgT) <= 64 or pool_slots == 0?"}
    Inline["Inline Seqlock Ring (header + seq_array + data)"]
    Pool["PacketBuffer (single-slot descriptor seqlock + MemPool)"]
    SubCopy["Subscriber::try_recv(out)"]
    SubZero["Subscriber::try_recv_frame() (Borrow)"]

    Pub --> Check
    Check -- "Small payload" --> Inline
    Check -- "Large payload" --> Pool
    Inline --> SubCopy
    Pool --> SubCopy
    Pool --> SubZero
```

- **Validated wire header (`comm::layout`)**: Every topic starts with a 256-byte header containing `magic` (`"AWIPC"`, published last with a release store), `version`, `type_size`, `is_pod`, `pool_mode`, ring `capacity`/`mask`/`stride`, and pool metadata. Subscribers acquire `magic` and validate type size and layout fields before attaching.
- **Inline ring mode**: Topics with `sizeof(MsgT) <= 64` bytes (or `pool_slots == 0`) store payloads directly inside a per-slot seqlock ring. Each `Subscriber` maintains a private local `tail_` index so multiple independent subscribers read concurrently at their own pace without mutating shared consumer state.
- **Zero-copy pool mode**: Topics with `sizeof(MsgT) > 64` bytes and `pool_slots >= 2` embed a `PacketBuffer` immediately after the 256-byte header. `Publisher::publish()` allocates a free slot via `begin()`, writes into the slot, publishes the `(slot, generation, size)` descriptor through a single-slot seqlock via `commit()`, and releases its previous writer pin. If readers currently pin every slot, `publish()` returns `false` and increments the shared `dropped()` counter. Readers either copy out via `try_recv()` (tracking `last_pos_` to detect new frames) or borrow the shared-memory buffer directly without copying via `try_recv_frame()`.

### Standard messages and planned remote bridge

- **Built-in `.proto` schemas**: `include/miniawarch/comm/msg/imu.proto` and `servo.proto` define fixed-width standard message types; `nanopb` build target integration (`miniawarch-comm-msgs`) is scheduled for Phase 1.
- **Planned remote telemetry and real-time extensions**: Phase 1 integrates `zenoh-pico` C++ wrappers (`zenoh_session.hpp`, `zenoh_publisher.hpp`, `zenoh_subscriber.hpp`, `bridge.hpp`) that share local topic names and payloads for external visualization tools (`rqt`, `Foxglove`), alongside `rt_publisher.hpp`, `rt_subscriber.hpp`, `crc.hpp`, and `seam_synchronizer.hpp`.

## Core runtime layer (`miniawarch-core`, planned)

`include/miniawarch/core/` (`node.hpp`, `rt_node.hpp`, `executor.hpp`, `lifecycle.hpp`) is scheduled for Phase 2. It composes `osal/time`, `osal/rt_thread`, `utils/logger`, `utils/yaml_parser`, and `comm` into structured lifecycle nodes and executors, accompanied by a double-buffered atomic parameter reconfigure channel so runtime updates parsed in cold threads reach real-time control loops without locking.

## Verification strategy

All implemented modules are verified through automated GoogleTest suites under `test/` sharing [test/utils.hpp](../test/utils.hpp):

| Test suite | Verified behavior |
| --- | --- |
| [test_time.cpp](../test/test_time.cpp) | `Duration` saturation and IEEE-754 bounds, compile-time clock isolation (`requires`), `timespec` round-trip including `INT64_MIN`/`INT64_MAX`, `SIGUSR1` `EINTR` retry, `PeriodicTimer` phase grid and overrun catch-up, `Stopwatch`, and multi-threaded concurrency. |
| [test_logger.cpp](../test/test_logger.cpp) | Compile-time stripping, dual-queue critical isolation and drop accounting, concurrent runtime filter updates, `ConsoleAppender` fd output, `FileAppender` buffering and rotation, `hexdump`, `AssertHook`, and multi-producer stress tests. |
| [test_yaml_parser.cpp](../test/test_yaml_parser.cpp) | Dot-path and sequence traversal, typed scalar and container parsing, `null`/`.inf`/`.nan` round-trips, strong exception safety on invalid reload, atomic `save()`, `onChange`/`offChange` re-entrancy, and multi-threaded reader/writer contention. |

GitHub Actions ([ci.yml](../.github/workflows/ci.yml)) runs `xmake test` on `ubuntu-22.04` and `ubuntu-24.04` across `release`, `debug`, and AddressSanitizer + UndefinedBehaviorSanitizer configurations on every push and pull request targeting `main`.

## Next steps

- [miniAWARCH overview](../README.md)
- [Set up the development environment](DEV_SETUP.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [View changelog](../CHANGELOG.md)
