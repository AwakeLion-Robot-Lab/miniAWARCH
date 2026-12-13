# miniAWARCH layered architecture and design

This document describes the four-layer unidirectional dependency structure of `miniAWARCH`, internal module pipelines, shared-memory layouts, lock-free synchronization mechanisms, and verification strategy. For product positioning, target environments, system-wide engineering requirements, and release milestones, see [Product requirements](PRD.md).

## Layer boundaries and dependencies

Dependencies flow strictly upward from `miniawarch-al` to `miniawarch-core`. Core headers under `include/miniawarch/` contain generic Linux abstractions; board-specific vendor SDK integrations, hardware pinouts, and robot control policies live in external adapters or downstream applications.

```mermaid
flowchart TB
    App["Downstream applications and board adapters"]
    Core["miniawarch-core · Planned: Node, RtNode, Executor, Lifecycle"]
    Comm["miniawarch-comm · layout, Serializer, Publisher, Subscriber, comm/msg, BaseSynchronizer, SeamSynchronizer, LatestTimeSynchronizer; Phase 1: zenoh-pico"]
    Utils["miniawarch-utils · Align, Crc, MpmcQueue, SpscQueue, Seqlock, MemPool, PacketBuffer, Logger, YamlConfig"]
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

The `miniawarch-al` layer wraps POSIX Linux system interfaces behind type-safe C++20 APIs.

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

### Clocks and periodic waiting `osal/time`

> [!TIP]
> **Module highlights**
>
> - Distinct 8-byte types isolate monotonic and wall-clock domains at compile time.
> - `Duration` uses saturating integer arithmetic at 64-bit bounds.
> - `PeriodicTimer` retries signal interruptions, snaps back onto the absolute phase grid in O(1) on overrun, and reports jitter and missed ticks through `TickInfo`.

![miniAWARCH real-time clocks and periodic timer pipeline](assets/diagrams/osal-time-pipeline.svg)

[time.hpp](../include/miniawarch/osal/time.hpp) and [time_impl.hpp](../include/miniawarch/impl/osal/time_impl.hpp) provide deterministic clock, duration, sleep, and periodic loop utilities:

- **Saturating 8-byte `Duration`**: Stores signed 64-bit nanoseconds as a trivially copyable value. Addition, subtraction, scaling, and negation saturate at 64-bit integer bounds. Floating-point factories `fromSecondsDouble()` and `fromFrequency()` validate finiteness and representable integer limits before rounding.
- **Compile-time clock-domain isolation**: Template base `TimePointBase<Derived>` produces two distinct 8-byte types, `MonotonicTimePoint` for `CLOCK_MONOTONIC` and `RealtimeTimePoint` for `CLOCK_REALTIME`. Subtracting or comparing timestamps across domains fails at compile time.
- **Exact POSIX `timespec` round-trip**: `nsToTimespec()` normalizes nanoseconds into `[0, 999'999'999]` for negative timestamps, and `timespecToNs()` shifts negative seconds toward zero before multiplying by `10^9` so extreme 64-bit values convert without overflow.
- **Signal-safe waiting**: `sleepUntil()` sleeps on absolute `CLOCK_MONOTONIC` deadlines and retries on `EINTR`. `sleepFor()` computes an absolute monotonic deadline and calls `sleepUntil()`. `spinUntil()` polls the monotonic clock using architecture pause hints (`yield` on ARM/AArch64 and `__builtin_ia32_pause()` on x86/x86_64).
- **Phase-locked `PeriodicTimer` and `Stopwatch`**: `PeriodicTimer` schedules wakeups on integer multiples of the period. On overrun, `wait()` computes skipped ticks in O(1), advances to the next grid boundary, returns `TickInfo` with expected time, actual time, delta, and missed ticks, and updates `tickCount()` and `missedTickCount()`. Upper layers decide how to react to overruns. `Stopwatch` provides monotonic `elapsed()` and single-sample `lap()` timing.

### Planned OSAL and Linux HAL modules

Phase 1 adds `osal/event.hpp` and `osal/rt_thread.hpp` for event waiting, real-time `SCHED_FIFO` scheduling, CPU affinity pinning, memory locking, and configurable thread memory reservation. Phase 3 adds generic Linux peripheral interfaces under `include/miniawarch/hal/` (`gpio.hpp`, `pwm.hpp`, `spi.hpp`, and `uart.hpp`) alongside ARM64 target board bring-up.

## Utilities layer `miniawarch-utils`

The `miniawarch-utils` layer supplies alignment utilities, compile-time CRC checksum engines, lock-free queues, seqlock synchronization mechanisms, cross-process shared-memory pooling, asynchronous logging, and thread-safe YAML configuration management.

### Alignment, lock-free queues, seqlock synchronization, and shared-memory pool

> [!TIP]
> **Module highlights**
>
> - `utils/align` centralizes `kCacheLineSize`, overflow-checked power-of-2 capacity and alignment calculations, and pointer alignment validation shared across `utils` and `comm`.
> - `MpmcQueue`, `SpscQueue`, and `Seqlock` combine power-of-2 bitmask indexing with 64-byte cache-line isolation for lock-free, heap-free hot paths.
> - `MemPool` lays out its free slot ring and payload slots contiguously in shared memory and validates slot generations while updating cross-process reference counts in one atomic compare-and-swap.
> - `WriteHandle` and `ReadHandle` are process-local memory view objects built by each process's `MemPool` view from its mapped virtual base, reclaiming slots automatically on scope exit.

![miniAWARCH lock-free queues and seqlock synchronization](assets/diagrams/utils-lockfree-primitives.svg)

- **`utils/align`**: Defined in [align.hpp](../include/miniawarch/utils/align.hpp), providing `kCacheLineSize` (64 bytes), `isPow2()` and `isPow2Capacity()` restricted to standard unsigned integer types, overflow-checked `alignUp()` and `roundUpPow2()`, and `isAligned()`. Lock-free rings, shared-memory pools, packet buffers, logger counters, and topic wire layouts call these helpers directly.
- **`MpmcQueue<DataT, Allocator>`**: Defined in [mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) and [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp). This bounded multi-producer multi-consumer lock-free ring rounds capacity to a power of 2 for bitmask indexing. Each cell carries an atomic sequence tag for write-ready, read-ready, and recycle states, while write and read indices occupy separate 64-byte cache lines. Compile-time assertions verify lock-free and nothrow-assignable traits, and `getWritePosition()` exposes monotonic write progress for flush barriers.
- **`SpscQueue<DataT>`**: Defined in [spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp) and [spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp). This single-producer single-consumer lock-free ring isolates read and write indices on separate 64-byte cache lines and supports in-place construction and explicit `std::launder`-guarded destruction over aligned storage.
- **`Seqlock` synchronization mechanism**: Defined in [seqlock.hpp](../include/miniawarch/utils/seqlock.hpp), providing `seqlock_write()`, `seqlock_read()`, `seqlock_batch_read()`, and C++20 `std::atomic_ref` atomic byte-copy helpers. Writers mark a slot odd before writing and even after finishing; readers verify matching even sequence numbers before and after copying, discard torn copies, advance to the latest slot when lapped, and cap retries at 16 attempts. It serves both small-payload inline rings and cross-process `PacketBuffer` descriptor exchange for acquiring `MemPool` handles.
- **`MemPool`**: Defined in [mempool.hpp](../include/miniawarch/utils/mempool.hpp) and [mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp). Over caller-provided 64-byte-aligned memory, it lays out four contiguous regions: `PoolHeader` storing dimensions and stride, a fixed-layout lock-free `FreeSlotRing` holding free slot indices, a 64-byte-aligned `SlotMetaTable` packing generation and reference count into one 64-bit atomic word per slot, and a 64-byte-aligned payload storage region `SlotData`. It provides two move-only handles: `WriteHandle` from `tryAlloc()` with `data()`, `size()`, and `as<T>()` that auto-reclaims if dropped uncommitted, and read-only `ReadHandle` (32 bytes) from `tryAcquire(slot, generation, size, offset)` carrying `(offset, size)` slice coordinates with overflow-checked bounds validation, `data()` returning `slot_base + offset`, `as<T>()` for trivially copyable types, and automatic slot recycling when the last reference exits scope.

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
- **Dual priority queues and lazy async allocation**: `VERBOSE` through `WARN` route into `normal_queue`, while `ERROR` and `FATAL` route into `critical_queue`. Diagnostic bursts drop only inside the normal queue, and the worker drains the critical queue first in every batch. All async queues, cache-line-isolated drop/completion counters, and POSIX worker handles reside inside `async_state_`, which is allocated only when `Options::async == true`; synchronous loggers skip `MpmcQueue` allocation completely.
- **Compact footprint and `mlockall`-safe worker bounds**: Moving double-buffered `config_slots_[2]` out of line and marking unused `tag_level_entry_t` entries via `tag_len == 0` keeps inline `sizeof(Logger) <= 512` bytes. Asynchronous workers launch via POSIX `pthread_create` with page-aligned `Options::worker_stack_size` (`kDefaultWorkerStackSize = 256 KiB`, validated against `minWorkerStackSize()`) so processes calling `mlockall` avoid pinning an 8 MB default thread reservation. `getStats()` returns a structured `Logger::Stats` snapshot of normal/critical drops and completions.
- **Lock-free double-buffered runtime configuration**: Hostname, per-tag severity overrides, tag substring filters, and keyword filters live in two configuration slots. Producers pin the active slot with atomic reference counting without locking. Writers serialize under a mutex, wait until the inactive slot has zero active readers, update it, and flip the active slot atomically.
- **Single-pass admission and deterministic lifecycle**: `LOG_*`, `LOG_PRINTF_*`, and `LOG_FMT_*` macros strip messages below the compile-time level and check enablement and threshold before evaluating arguments. Producers construct each event in place under atomic admission tracking. `stop()` closes admission under `lifecycle_mtx`, waits for active producers to finish, drains both rings, joins the worker, and flushes appenders. `flush()` records write positions and waits via C++20 atomic wait until prior records finish draining, while a thread-local dispatch guard keeps re-entrant callbacks free of deadlocks in both sync and async modes.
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
- **Unlocked re-entrant callback dispatch**: `onChange()` and `offChange()` subscribe to key-prefix updates. Matching callbacks are snapshotted under the write lock and invoked after releasing the lock so watchers can safely query, mutate, or unsubscribe. Phase 2 pairs this with a lock-free double-buffered atomic snapshot structure to deliver validated parameter structs to real-time control loops.

### Cyclic redundancy check utilities `utils/crc`

[crc.hpp](../include/miniawarch/utils/crc.hpp) and [crc_impl.hpp](../include/miniawarch/impl/utils/crc_impl.hpp) provide a header-only, hardware-accelerated and compile-time `constexpr` cyclic redundancy check engine `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>` covering 8-, 16-, and 32-bit unsigned widths (`std::uint8_t`, `std::uint16_t`, `std::uint32_t`) with zero heap allocation and `noexcept` execution:

- **Runtime hardware dispatch without global ISA flags**: Detects CPU capabilities once into a relaxed atomic cache (`__builtin_cpu_supports` on x86_64 and `getauxval(AT_HWCAP)` on Linux AArch64) and compiles hardware kernels with function-level `target` attributes. On x86_64, `Crc32c` routes through AVX-512 + `VPCLMULQDQ` + `SSE4.2` vector-scalar fusion (`corsix/fast-crc32`) and 3-way interleaved `SSE4.2` lanes (`Kronuz/crc32c`), while `Crc32` routes through `VPCLMULQDQ` / `PCLMULQDQ` parallel folding and two-stage Barrett reduction (`zlib-ng`). On AArch64, both `Crc32` and `Crc32c` run 3-way interleaved ARMv8 `+crc` lanes (`__crc32d` and `__crc32cd`) merged with compact 512-byte 4-bit nibble GF(2) skip tables (`google/crc32c`).
- **Deduplicated Slicing-by-8 and `constexpr` evaluation**: Generates compile-time `8 x 256` Slicing-by-8 tables shared across presets with identical `(WidthT, Poly, RefIn)` for all 8-, 16-, and 32-bit widths, reflected or non-reflected polynomials, non-palindromic seeds, and asymmetric reflection (`RefIn != RefOut`), while evaluating `constexpr` spans directly at compile time via `std::is_constant_evaluated()`.
- **One-shot, streaming, and `combine()` APIs**: Exposes `compute()` over `std::span<const std::byte>` (`constexpr`) and `(const void*, std::size_t)` buffers, incremental `init()`, `update()`, and `finalize()` methods for chunked bus frames, and `constexpr` `combine()` (`crc32Combine()`, `crc32cCombine()`) for joining split-buffer checksums without rereading payloads. Ships `Crc8` (SMBUS), `Crc8Maxim` (1-Wire), `Crc16Ccitt` (CCITT-FALSE), `Crc16Modbus`, `Crc32` (IEEE 802.3), and `Crc32c` (Castagnoli) alongside matching free helpers.

### Planned math utilities

Fixed-size SIMD matrix helpers (`utils/eigen.hpp`) and rigid-body transform utilities (`utils/tf.hpp`) are scheduled for Phase 2.

## Communication layer `miniawarch-comm`

The `miniawarch-comm` layer builds local shared-memory topics, FlatBuffers non-POD serialization, and multi-channel synchronizers on top of `osal/shm`, `utils/seqlock`, `utils/mempool`, and `utils/packet_buffer`.

### Tri-channel shared-memory IPC

> [!TIP]
> **Module highlights**
>
> - Compile-time `consteval layout::getChannelMode<MsgT>()` reads `channel_mode_v<MsgT>` to dispatch fixed raw POD payloads up to 64 bytes (`ChannelMode::Inline`), larger fixed or variable-length POD payloads (`ChannelMode::RawPool`), and non-POD C++ messages serialized directly into pre-allocated pool slots via FlatBuffers (`ChannelMode::SerializedPool`).
> - Build rule `miniawarch.flatbuffers` in [xmake.lua](../xmake.lua) pairs `flatc` with the header-only reflection generator [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) to emit `*_traits.hpp` from `.bfbs` metadata (`is_raw_variable_v`, `channel_mode_v`, and `FlatBuffersTableMeta` carrying root `file_identifier` and recursive `force_align` alignment), while [serializer.hpp](../include/miniawarch/comm/serializer.hpp) binds all `FlatBuffersNativeTable` types automatically.
> - `PacketBuffer` and `MemPool` act as per-process local views mapped onto one physical RAM segment: processes exchange only a 24-byte integer descriptor (`slot`, `generation`, and packed `(offset << 32) | size`) in the three-cache-line control block, then construct process-local 32-byte `ReadHandle` views from their own virtual bases for concurrent zero-copy reads.
> - Single-template-parameter `Publisher<MsgT>` and `Subscriber<MsgT>` prune unsupported operations at compile time and reject mismatched `channel_mode_v` specializations or accidental FlatBuffers wire table view parameters (such as passing `Foo` where `FooT` is required) during compilation.

[layout.hpp](../include/miniawarch/comm/layout.hpp), [serializer.hpp](../include/miniawarch/comm/serializer.hpp), [base_publisher.hpp](../include/miniawarch/comm/base_publisher.hpp), [base_subscriber.hpp](../include/miniawarch/comm/base_subscriber.hpp), [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp), [publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp), and [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) implement latest-wins single-writer multi-reader topics over POSIX shared memory on top of CRTP bases `BasePublisher<Derived, MsgT>` and `BaseSubscriber<Derived, MsgT>`.

#### Fixed-size POD pipeline (`Inline` and fixed `RawPool`)

![miniAWARCH fixed-size POD shared-memory IPC pipeline](assets/diagrams/comm-ipc-pipeline.svg)

CPUs fetch RAM into per-core caches in 64-byte cache lines; concurrent updates to neighboring variables on the same line cause repeated cache invalidations across cores. The communication layer uses 64 bytes as both the cache-line isolation unit and the compile-time threshold separating fixed raw POD channels:

- **`ChannelMode::Inline` (`sizeof(MsgT) <= 64` bytes)**: Fixed `RawPodMessage` types travel over a 64-byte-aligned inline `/dev/shm` seqlock ring (default depth 64) using relaxed C++20 `std::atomic_ref` payload transfers and `publish(const MsgT&)` / `subscribe(MsgT&)`.
- **Fixed `ChannelMode::RawPool` (`sizeof(MsgT) > 64` bytes)**: Fixed `RawPodMessage` types reserve slots via `Publisher<MsgT>::tryLoan()`, write directly into physical `/dev/shm` pages through `WriteHandle`, commit via `publish(std::move(handle))` (`offset = 0`, `size = sizeof(MsgT)`), and allow concurrent zero-copy reads through `Subscriber<MsgT>::tryBorrow()` and `ReadHandle::as<MsgT>()`.

#### Variable-length and non-POD pipeline (variable `RawPool` and `SerializedPool`)

![miniAWARCH variable-length and non-POD shared-memory IPC pipeline](assets/diagrams/comm-ipc-variable-pipeline.svg)

Variable-length raw POD payloads and non-POD FlatBuffers messages share the same `PacketBuffer` plus `MemPool` backing plane while constructing explicit-capacity publishers via `Publisher<MsgT>(topic, capacity, depth)`.

The three contiguous sections of a shared-memory topic segment are organized as follows:

| Section                      | Header                                                             | Layout and responsibility                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| ---------------------------- | ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Topic header `TopicHeader`   | [layout.hpp](../include/miniawarch/comm/layout.hpp)                | 256-byte aligned header (`kVersion = 3`). Cache line 0 stores the `"AWIPC"` ready magic, version, `type_size` (`0` in `SerializedPool`), `type_align` (`Serializer::kSlotAlignment` in `SerializedPool`), `depth`, compile-time `type_id` (`typeId`, `rawVariableTypeId`, or `serializedTypeId`), `total_bytes`, `inline_stride`, `channel_mode`, `serializer_id`, and per-slot byte `capacity`; cache line 1 isolates `head`. Also provides `channel_mode_v<MsgT>`, `consteval getChannelMode<MsgT>()`, automatic `TypeTag<MsgT>`, and `<namespace>/<topic>` shared-memory name encoding. |
| Control block `PacketBuffer` | [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp) | 192-byte control block (`kVersion = 3`) split across three 64-byte cache lines: line 0 for read-only config, line 1 for seqlock sequence, publish progress, and the 24-byte atomic descriptor words (`slot`, `generation`, and packed `offset` and `size` bits), and line 2 for the `dropped` counter. Tracks the latest committed frame's writer handle, exposes `discard()` for aborted writes, and releases previous pins on the next commit or destruction. |
| Pool or inline ring          | [mempool.hpp](../include/miniawarch/utils/mempool.hpp)             | Pool topics (`RawPool` and `SerializedPool`) place `PoolHeader`, `FreeSlotRing`, `SlotMetaTable`, and `SlotData` right after the control block with default depth 8 (`Publisher(topic, capacity, depth)` for variable `RawPool` and `SerializedPool`). Inline topics (`ChannelMode::Inline`) place a 64-byte-aligned inline seqlock ring (`seq_array_` and `data_`) right after `TopicHeader` with default depth 64 using relaxed C++20 `std::atomic_ref` payload transfers.                                                                                                               |

### How I designed it: from fixed-size POD to variable-length POD, non-POD, and compile-time traits

Communication is **the most critical module in this framework because of its strict real-time demands**, so I want to share the thinking behind its design. The initial `comm/ipc` design focused on fixed-size POD messages such as sensor samples and actuator commands: payloads up to 64 bytes go through an inline seqlock ring, and larger payloads borrow fixed-stride `MemPool` slots by slot index and generation for zero-copy reading. Moving into perception and planning workloads exposed two practical gaps: many messages change length per frame, and upper-layer libraries routinely pass non-POD objects such as `pcl::PointCloud` carrying `std::vector` and `std::string`, which cannot always be rewritten as fixed arrays.

Splitting those two needs makes the data paths straightforward:

- **Variable-length POD payloads**: The fixed-stride `MemPool` handles them directly. A topic allocates slots sized for the per-frame upper bound (`capacity`); the publisher writes a fixed header followed by contiguous element bytes, then commits the actual byte `size` from the slot start inside `PacketBuffer::Descriptor`. Subscribers borrow a `ReadHandle` and read that exact slice in place with no serialization.
- **Non-POD payloads**: Objects holding process-private heap pointers cannot be dereferenced from another process address space. They must be flattened before entering shared memory and reconstructed or viewed on the receiving side.

An early idea was to pair on-board non-POD topics with a C++-only binary serializer such as `zpp_bits` for near-memory-bandwidth throughput, and to add a channel-mode flag inside `MemPool`. Closer inspection showed that `MemPool` performs the exact same raw-block allocation and reference counting in all pool modes; channel mode, serializer identity, and capacity validation belong in `TopicHeader` at the communication layer so `miniawarch-utils` stays focused on raw memory blocks.

The real trade-off appeared when local IPC and remote TCP (`zenoh-pico`) were considered together. Local IPC favors zero-copy transfers and minimal latency, while remote telemetry must stay directly decodable by host tools such as Foxglove, PlotJuggler, and `rqt`. Storing a C++-only wire format in shared memory forces the on-board bridge process to decode the local format, rebuild C++ objects, and encode again into a cross-language wire format for TCP before the host decodes once more. Two encodes and two decodes directly inflate host observation latency and board CPU usage.

Another idea explored along the way was splitting two `ReadHandle` objects after writing to shared memory (one for local IPC and one for `zenoh_pub`), hoping to add only one handle of overhead. Checking the physical memory layout showed this holds in two cases: fixed-size or contiguous variable-length POD payloads (where `MemPool` reference counting already lets local subscribers and `zenoh_pub` borrow the same physical slot so local reads stay zero-copy while the remote bridge encodes once), and non-POD payloads where local IPC and remote transport share the exact same cross-language wire bytes. Whenever local IPC and remote transport use two different byte layouts, the board still pays for two encodings and two payload slots.

Following that constraint to its conclusion left one lever: keep a single cross-language wire format and pick a faster standard serializer. To ground that choice in measurements, `zpp_bits v4.7.7`, `flatbuffers v25.12.19`, `fast-cdr v2.4.0`, and `protobuf-cpp 36.2` were benchmarked on the same machine (AMD Ryzen 9 7945HX, MSVC 14.50 `/O2` Release, pre-allocated 512 KB fixed slot, median of 7 runs) across 40 B `Imu`, 4 KB nested `PathPlan`, and 160 KB variable-length `PointCloud` payloads:

![miniAWARCH serializer round-trip latency benchmark](assets/diagrams/comm-serializer-benchmark.svg)

On the 4 KB nested non-POD payload, `FlatBuffers` encode plus zero-copy verify-and-read completed in `380.3 ns` (`29.2 ns` on read), outperforming `Fast-CDR` (`2337.6 ns`) and `Protobuf` (`2548.9 ns` on native generated messages, `3166.1 ns` through C++ structs). On the 160 KB point cloud, right-aligned in-slot construction plus zero-copy read took `2.65 μs` total (`18.9 ns` per reader), while integrating natively with Foxglove and MCAP without on-board transcoding. `comm/serializer.hpp` therefore implements `FlatBuffers` (`v25.12.19`) directly for `ChannelMode::SerializedPool` via `FixedSlotAllocator`, `SerializerTraits<MsgT>`, and `Serializer<MsgT>`, carrying tail-aligned `(offset, size)` slices inside the existing 24-byte `PacketBuffer::Descriptor` and 32-byte `MemPool::ReadHandle` with zero handle growth.

Once the three channels and wire format were in place, integrating `.fbs` schemas exposed a second engineering problem: moving channel dispatch and metadata maintenance to build time and compile time to cut manual boilerplate and prevent misconfiguration. Wrapping variable-length headers in `RawVariable<HeaderT>` at every call site, manually specializing `is_raw_variable_v<HeaderT>` or `SerializerTraits<FooT>`, repeating `file_identifier` and `force_align` constraints in C++, or accidentally passing a generated FlatBuffers wire table view `Foo` into `Publisher<Foo>` leaves room for drift between C++ call sites and `.fbs` definitions.

An initial thought was to add a plain `bool` field inside a `.fbs` `struct` so the C++ compiler could deduce variable-length channels directly after `flatc` generated the header. Checking `flatc --cpp` code generation uncovered two hard limits: FlatBuffers forbids default values on `struct` fields (so a runtime `bool` field cannot be evaluated at compile time and occupies real payload bytes), and standard `flatc --cpp` omits custom `.fbs` attributes such as `(raw_variable)`, root `file_identifier` strings, and recursive `force_align` requirements from the generated C++ type traits.

Drawing from ROS 2 `rosidl_generator_traits` (build-time schema-to-traits header generation) alongside compile-time concept matching, the workflow splits cleanly into two cooperating stages while keeping existing header boundaries intact:

- **Build-time reflection traits generation**: `rule("miniawarch.flatbuffers")` in [xmake.lua](../xmake.lua) runs `flatc --cpp --gen-object-api --gen-name-strings` and `flatc -b --schema --bfbs-filenames` on each `.fbs` file, then invokes the header-only host tool [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) on the binary `.bfbs` schema to emit a paired `*_traits.hpp` header carrying `is_raw_variable_v<T>`, `channel_mode_v<T>`, `FlatBuffersTableMeta<FooT>` (root `file_identifier` and recursive `force_align`), and cross-check `static_assert` statements. Annotating `(raw_variable)` on a `table` or exceeding 64-byte alignment fails the build immediately.
- **Compile-time lookup and automatic binding**: [layout.hpp](../include/miniawarch/comm/layout.hpp) exposes `consteval layout::getChannelMode<MsgT>()` reading `channel_mode_v<MsgT>` and auto-binds `TypeTag<MsgT>` from `GetFullyQualifiedName()` for cross-compiler identity stability. [serializer.hpp](../include/miniawarch/comm/serializer.hpp) provides a generic `FlatBuffersNativeTable<MsgT>` partial specialization (unpacking into a clean temporary before move-assigning `out` to reset absent fields with strong exception safety) while `TopicContract<MsgT>` rejects accidental wire-view `Foo` parameters and conflicting mode specializations at compile time. In parallel, `TimestampTraits<MsgT>` in [base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) auto-detects `flatc`-generated `const` accessors (`timestamp_ns()`, `timestamp_us()`, `timestamp()`), letting generated structs plug directly into `SeamSynchronizer` and `LatestTimeSynchronizer`.

With that boundary in place, every payload class maps to a deterministic path:

- Small fixed-size POD (`ChannelMode::Inline`), large fixed-size POD (`ChannelMode::RawPool`), and contiguous variable-length POD (`ChannelMode::RawPool`, generated from `.fbs` `(raw_variable)` or declared via `RawVariable<HeaderT>` / `is_raw_variable_v<MsgT>`) stay serialization-free and zero-copy on the local real-time hot path.
- Non-POD payloads (`ChannelMode::SerializedPool`, bound automatically for `FlatBuffersNativeTable` or via custom `SerializerTraits<MsgT>`) serialize once directly into pre-allocated shared-memory slots via `Serializer<MsgT>` (`FlatBuffers`), letting local subscribers inspect verified tables in place via `Serializer<MsgT>::tryView(*handle)` or unpack via `subscribe(out)`, while the `zenoh-pico` bridge borrows a `ReadHandle` to forward the exact `(data(), size())` wire slice with one encode end to end.

### Multi-channel message synchronization `comm/base_synchronizer`

> [!TIP]
> **Module highlights**
>
> - CRTP `BaseSynchronizer<Derived, MsgTs...>` unifies timestamp extraction, `push()`, `trySync()`, `syncAll()`, `poll()`, `pollAndSync()`, `reset()`, and per-channel telemetry across synchronization policies with static dispatch and `noexcept` propagation.
> - `TimestampTraits<MsgT>` auto-detects both data fields (`timestamp_ns`, `timestamp_us`, `timestamp`) and `flatc`-generated `const` accessor methods (`timestamp_ns()`, `timestamp_us()`, `timestamp()`).
> - `SeamSynchronizer` implements the IEEE RTSS 2023 optimal bounded-disparity SEAM algorithm across any `N >= 2` channels with zero heap allocation and immediate handle destruction on prune or pop.
> - `LatestTimeSynchronizer` ports the ROS 2 `message_filters::LatestTime` online EMA rate-tracking, late-pivot failover, and zero-order hold policy to zero-allocation C++20 with zero-copy `(const MsgTs&...)` dispatch for move-only handles.

![miniAWARCH SEAM and Latest Time synchronizer principles](assets/diagrams/comm-synchronizer-overview.svg)

[base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) provides the shared synchronization foundation in `miniawarch::comm`:

- **Unified CRTP base and concepts**: `BaseSynchronizer<Derived, MsgTs...>` owns `synced_count_`, implements explicit-timestamp and `TimestampTraits`-driven `push<I>()`, sequences `poll()` across `SubscriberLike` channels in ascending index order up to `Derived::kMaxPollBatch`, provides exact unsigned `nonNegativeDiffNs()` arithmetic, and exposes `SynchronizerLike` and `TrySyncSynchronizerLike` concepts alongside `TimestampTraits<MsgT>` (supporting fields, `const` accessor methods, `MonotonicTimePoint`, `RealtimeTimePoint`, and custom specializations with safe signed/unsigned clamping).
- **Bounded-disparity optimal sync (`SeamSynchronizer`)**: Defined in [seam_synchronizer.hpp](../include/miniawarch/comm/ipc/seam_synchronizer.hpp) and [seam_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp). Each channel holds an inline `std::array` ring of `QueueCapacity` timestamped `std::optional<MsgT>` slots. While all `N` queues are non-empty, `trySync()` computes `(t_min, t_max)` across fronts, pops all fronts together when `t_max - t_min <= bound`, and prunes every front lagging behind `t_max` by more than `bound` to preserve optimal matching under cross-channel arrival skew while tracking `droppedCount<I>()`, `discardedCount<I>()`, `outOfOrderCount<I>()`, and `syncedCount()`.
- **Rate-driven zero-order hold sync (`LatestTimeSynchronizer`)**: Defined in [latest_time_synchronizer.hpp](../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp) and [latest_time_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/latest_time_synchronizer_impl.hpp). Stores one latest `std::optional<MsgT>` slot and one fixed `rate_state_t` per channel indexed directly by channel ID, estimates arrival frequency and mean absolute error with configurable EMA parameters (`RateConfig`), resets immediately on rate step changes, selects the fastest active non-late pivot via an in-place zero-heap stable insertion sort, and upsamples slower channels via zero-order hold. Supports explicit timestamps, `TimestampTraits`, monotonic arrival stamping for headerless messages, copyable `trySync()`, and zero-copy `syncAll(const MsgTs&...)` for move-only handles.

#### Policy selection and applicable scenarios

| Dimension                  | `SeamSynchronizer` (SEAM)                                                                                                                                                  | `LatestTimeSynchronizer` (Latest Time)                                                                                                                                                           |
| -------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Temporal guarantee         | Strict bounded disparity (`t_max - t_min <= bound`) on every emitted tuple.                                                                                                | Zero-order hold pairing of the latest cached frame from each slower channel at the active pivot tick.                                                                                            |
| Output cadence             | Driven by the slowest active channel; pauses when any channel stalls.                                                                                                      | Tracks the fastest healthy channel; automatically fails over to the next fastest channel if the current pivot stalls.                                                                            |
| Frame reuse and buffering  | Fixed `QueueCapacity` inline ring per channel; each frame is emitted at most once, and skewed stale fronts are pruned immediately.                                         | Single latest slot per channel with minimal buffering latency; slower channel frames repeat across faster pivot ticks.                                                                           |
| Typical robotics scenarios | Stereo camera pairs, RGB-D alignment, LiDAR-camera geometric fusion, VIO/SLAM keyframes, and multi-sensor calibration where stale frame reuse causes geometric distortion. | High-rate closed-loop control combining fast IMU or joint encoders with slower vision or planning commands, mixed-rate state estimation resilient to sensor dropouts, and telemetry aggregation. |

### Standard messages, install export, and planned remote bridge

- **Built-in standard schemas and install export**: `include/miniawarch/comm/msg/` provides four FlatBuffers schemas: [header.fbs](../include/miniawarch/comm/msg/header.fbs) (`Header`, 16 bytes, `Inline`), [imu.fbs](../include/miniawarch/comm/msg/imu.fbs) (`Imu`, 40 bytes, `Inline`), [servo.fbs](../include/miniawarch/comm/msg/servo.fbs) (`Servo`, 32 bytes, `Inline`), and [log.fbs](../include/miniawarch/comm/msg/log.fbs) (`Log`/`LogT`, `file_identifier "MLOG"`, `SerializedPool`, mirroring `utils::LogEvent`). The `miniawarch-comm-msgs` target compiles all four into `miniawarch/comm/msg/*_generated.h` and `*_traits.hpp`. Executing `xmake install -o <prefix>` runs `rule("miniawarch.flatbuffers")` (`install_headers = true`) and `rule("miniawarch.install_export")` to install all public and generated headers, component-aware `miniAWARCHConfig.cmake`, architecture-independent `miniAWARCHConfigVersion.cmake`, per-target `*Targets.cmake` (`cxx_std_20` and inter-target links, supporting custom `--libdir`), and `pkg-config` `.pc` files.
- **Planned remote telemetry and real-time extensions**: Phase 1 integrates `zenoh-pico` C++ wrappers and `IpcLogAppender`, reusing local topic names and payloads for external visualization tools (`PlotJuggler`, `Foxglove`, `rqt`, `awakelion-viewer`), alongside `rt_publisher.hpp` and `rt_subscriber.hpp`.

## Core runtime layer `miniawarch-core`

`include/miniawarch/core/` (`node.hpp`, `rt_node.hpp`, `executor.hpp`, `lifecycle.hpp`) is scheduled for Phase 2. It composes timing, real-time threading, events, logging, configuration, and communication into lifecycle nodes, executors, and lock-free parameter updates.

## Verification strategy

All implemented modules have automated GoogleTest suites under `test/` sharing [test/utils.hpp](../test/utils.hpp):

| Test suite                                                                     | Verified behavior                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                             |
| ------------------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [test_align.cpp](../test/test_align.cpp)                                       | Compile-time and runtime validation of `kCacheLineSize`, `isPow2()`, `isPow2Capacity()` (excluding `bool`, signed, and character types), overflow-safe `alignUp()` and `roundUpPow2()`, `isAligned()`, and `MpmcQueue`/`SpscQueue` capacity rounding and bounds.                                                                                                                                                                                                                                                                                                                                              |
| [test_crc.cpp](../test/test_crc.cpp)                                           | Compile-time (`static_assert`) and runtime verification of `Crc8`, `Crc8Maxim`, `Crc16Ccitt`, `Crc16Modbus`, `Crc32`, `Crc32c`, and non-reflected `Crc32Mpeg2`; exhaustive size and unaligned-offset cross-checks of every Slicing-by-8, `SSE4.2`, `PCLMULQDQ`, and `AVX-512` `VPCLMULQDQ` backend against the byte-by-byte reference with non-zero seeds; `combine()` verification (`crc32Combine`, `crc32cCombine`, custom `Init`/`XorOut`); non-palindromic reflected seeds (`TMS37157`, `ISO-IEC-14443-3-A`); asymmetric `RefIn != RefOut` configurations; chunked streaming equivalence; and single-bit flip sensitivity. |
| [test_time.cpp](../test/test_time.cpp)                                         | `Duration` saturation and floating-point bounds, compile-time clock isolation, extreme `timespec` round-trips, signal-interruption retry, `PeriodicTimer` phase grid and overrun skip, `Stopwatch`, and multi-threaded concurrency.                                                                                                                                                                                                                                                                                                                                                                           |
| [test_logger.cpp](../test/test_logger.cpp)                                     | Compile-time stripping, dual-queue critical isolation and drop accounting, compact `sizeof(Logger) <= 512`, synchronous mode skipping `MpmcQueue` allocation, bounded page-aligned POSIX worker memory reservation (`pthread_getattr_np`), structured `Logger::Stats`, re-entrant callback deadlock guards, concurrent runtime filter updates, `ConsoleAppender` descriptor output, `FileAppender` buffering and rotation, `hexdump`, `AssertHook`, and multi-producer stress tests.                                                                                                                                |
| [test_yaml_parser.cpp](../test/test_yaml_parser.cpp)                           | Dot-path and sequence traversal, typed scalar and container parsing, `null`/`.inf`/`.nan` round-trips, strong exception safety on invalid reload, atomic `save()`, `onChange`/`offChange` re-entrancy, and multi-threaded reader/writer contention.                                                                                                                                                                                                                                                                                                                                                           |
| [test_shm.cpp](../test/test_shm.cpp)                                           | `Normal`, `Persistent`, and `memfd_create()` size-sealed `Anonymous` mappings, `SHMOpenMode` modes, `EWOULDBLOCK` active-owner protection, `fork()` sharing, and `SIGKILL` crash recovery preserving surviving subscriber mappings.                                                                                                                                                                                                                                                                                                                                                                           |
| [test_mempool.cpp](../test/test_mempool.cpp)                                   | 64-byte alignment and layout validation, `WriteHandle`/`ReadHandle` (`sizeof == 32`) RAII lifecycle, `(offset, size)` slice arithmetic and overflow rejection, `as<T>()` alignment and default-initialized trivially copyable checks, uncommitted slot auto-reclaim, pool saturation, 48-bit generation ABA rejection, and multi-threaded acquire/release stress with zero slot leaks.                                                                                                                                                                                                                        |
| [test_packet_buffer.cpp](../test/test_packet_buffer.cpp)                       | Three-cache-line `ControlBlock` (`kVersion = 3`) layout and version mismatch validation, `<namespace>/<topic>` encoding, `tryReserve()`/`commit(handle, size, offset)`/`discard()`/`tryAcquire()`, slice bounds checks, drop accounting, destructor pin release, and single-writer multi-reader concurrency.                                                                                                                                                                                                                                                                                                  |
| [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp)                             | CRTP `BasePublisher`/`BaseSubscriber` concepts, `final` derived types, protected lifecycle and `noexcept` propagation, compile-time tri-channel dispatch (`Inline`, fixed and variable `RawPool` via `RawVariable<HeaderT>` / `is_raw_variable_v`, and FlatBuffers `SerializedPool`), zero-heap `FixedSlotAllocator`, `force_align: 16` alignment checks, `Serializer<MsgT>::tryView(*handle)`, `serializeErrorCount()`/`deserializeErrorCount()`, O(1) late joining, `TopicHeader` v3 header validation, `fork()` cross-process zero-copy transfer, `SIGKILL` publisher recovery, and multi-reader stress. |
| [test_fbs_pubsub.cpp](../test/test_fbs_pubsub.cpp)                             | End-to-end `miniawarch.flatbuffers` rule and `fbs_traits_gen` reflection workflow over `test/fbs/*.fbs` and built-in `miniawarch-comm-msgs` (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`): cross-file `.fbs` includes, `channel_mode_v` and `consteval getChannelMode<MsgT>()`, automatic `TypeTag` from `GetFullyQualifiedName()`, automatic `FlatBuffersNativeTable` `SerializerTraits`, root `file_identifier` (`"MLOG"`, `"TMSG"`) and recursive `force_align: 16` via `FlatBuffersTableMeta`, empty-field reset on reused `subscribe(out)` targets, `TimestampTraits` const accessor detection on generated structs (`Header`, `Imu`, `Servo`), and multi-process IPC round-trips. |
| [test_seam_synchronizer.cpp](../test/test_seam_synchronizer.cpp)               | CRTP `BaseSynchronizer` concepts and `noexcept` propagation, narrow and custom `TimestampTraits`, bound validation, zero-bound exact sync, cross-channel skew pruning, 3-channel multi-rate optimal matching, overflow eviction, out-of-order rejection, extreme 64-bit timestamps, move-only handles, strong exception safety, and `comm::ipc` `pollAndSync()` integration.                                                                                                                                                                                                                                  |
| [test_latest_time_synchronizer.cpp](../test/test_latest_time_synchronizer.cpp) | CRTP `BaseSynchronizer` concepts and conditional `trySync()`/`syncAll()` pruning for move-only handles, leading and trailing multi-rate upsampling, rate slowdown/speedup/stall pivot failover, `RateConfig` validation and strong exception safety, out-of-index first arrival, extreme timestamps, headerless arrival stamping, and `comm::ipc` `pollAndSync()` integration.                                                                                                                                                                                                                                |

GitHub Actions ([ci.yml](../.github/workflows/ci.yml)) builds (`xmake build -g tests`) and executes (`xmake test -g tests -v`) all test targets on `ubuntu-22.04` and `ubuntu-24.04` across `release`, `debug`, and AddressSanitizer + UndefinedBehaviorSanitizer configurations on every push and pull request targeting `main`.

## Next steps

- [miniAWARCH overview](../README.md)
- [Product requirements](PRD.md)
- [Set up the development environment](DEV_SETUP.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [View changelog](../CHANGELOG.md)
