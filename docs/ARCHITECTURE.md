# miniAWARCH layered architecture and design

An acquisition process can publish one image for an estimator, a recorder, and a monitor to borrow independently. The [product requirements](PRD.md) specify deployment targets, timing constraints, and release milestones for these workloads.

## Layer boundaries and dependencies

Arrows point to dependencies. Dashed arrows show planned integrations. Independent Linux processes can use the communication layer directly. The headers in `include/miniawarch/` expose generic interfaces. Board adapters handle vendor SDKs and pin assignments. Applications choose sampling periods, control policies, and responses to failures.

```mermaid
flowchart TB
    App["Downstream applications and board adapters"]
    Core["miniawarch-core · Planned: Node, RtNode, Executor, Lifecycle"]
    Comm["miniawarch-comm · layout, Serializer, Publisher, Subscriber, BaseSynchronizer, SEAMSynchronizer, LatestTimeSynchronizer; Phase 1: zenoh-pico"]
    Utils["miniawarch-utils · Align, Crc, MpmcQueue, SpscQueue, Seqlock, MemPool, PacketBuffer, Logger, YamlConfig"]
    AL["miniawarch-al · SHM, Time, Event; Planned: RtThread, Linux HAL"]

    App -.-> Core
    App --> Comm
    Core -.-> Comm
    Core -.-> Utils
    Core -.-> AL
    Comm --> Utils
    Comm --> AL
    Msgs["miniawarch-comm-msgs · comm/msg"] --> Comm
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

`SharedObjectIdentity` identifies a mapped object by device and inode. A restarted publisher can reuse a name while the old object remains mapped. See [how a subscriber reconnects](#recover-after-a-process-exits).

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

### Event notification and wait set `osal/event`

> [!TIP]
> **Module highlights**
>
> - `Event` wraps Linux `eventfd` with `EFD_NONBLOCK | EFD_CLOEXEC`, preserving `errno` across `notify()` so signal handlers can wake waiting loops directly.
> - `WaitSet<MaxEntries>` multiplexes `Event` instances and arbitrary Linux file descriptors over `ppoll(2)` in fixed inline storage with nanosecond `CLOCK_MONOTONIC` deadlines.
> - `WaitResult::events` exposes a read-only span over an internal snapshot buffer, so callers can add, modify, or remove registrations while iterating ready entries.

[event.hpp](../include/miniawarch/osal/event.hpp) and [event_impl.hpp](../include/miniawarch/impl/osal/event_impl.hpp) provide zero-allocation event notification and descriptor multiplexing:

- **`Event` (`EventMode::Nonblock` and `EventMode::Semaphore`)**: Creates a move-only `eventfd` descriptor or adopts an existing open descriptor via `adoptFd()` (enforcing `O_NONBLOCK` and `FD_CLOEXEC`). `EventMode::Nonblock` coalesces notifications and clears the kernel counter on each read; `EventMode::Semaphore` sets `EFD_SEMAPHORE` so each read consumes one unit. `notify()` validates `1 <= count < UINT64_MAX`, retries `EINTR`, restores `errno`, and returns `false` on saturation (`EAGAIN`) without blocking. `tryWait()`, `wait()`, `waitFor(Duration)`, `waitUntil(MonotonicTimePoint)`, and `reset()` handle `EINTR`, recompute remaining monotonic wait time across multi-waiter contention, and exit cleanly on permanent read errors.
- **`WaitSet<MaxEntries>`**: Stores up to `MaxEntries` (default `32`) `pollfd` entries, caller `tag` values, and a decoupled 16-byte `ReadyEvent` snapshot buffer inline. `add()`, `addFd()`, `modifyFd()`, `remove()`, and `removeFd()` validate capacity and uniqueness with O(1) swap removal. `tryWait()`, `wait()`, `waitFor(Duration)`, and `waitUntil(MonotonicTimePoint)` return `WaitResult` with `WaitStatus` (`Ready`, `Timeout`, `Empty`, or `Error`), `events`, and `error_code`. Kernel `POLLERR`, `POLLHUP`, and `POLLNVAL` flags are preserved verbatim in `ReadyEvent::events`.

### Planned OSAL and Linux HAL modules

Phase 1 adds `osal/rt_thread.hpp` for regular threads, real-time `SCHED_FIFO` scheduling, CPU affinity pinning, memory locking, and configurable thread memory reservation. Phase 3 adds generic Linux peripheral interfaces under `include/miniawarch/hal/` (`gpio.hpp`, `pwm.hpp`, `spi.hpp`, and `uart.hpp`) alongside ARM64 target board bring-up.

## Utilities layer `miniawarch-utils`

The `miniawarch-utils` layer supplies alignment utilities, compile-time CRC checksum engines, lock-free queues, seqlock synchronization mechanisms, cross-process shared-memory pooling, asynchronous logging, and thread-safe YAML configuration management.

### Alignment, lock-free queues, seqlock synchronization, and shared-memory pool

> [!TIP]
> **Module highlights**
>
> - `utils/align` centralizes `kCacheLineSize`, overflow-checked power-of-2 capacity and alignment calculations, and pointer alignment validation shared across `utils` and `comm`.
> - `MpmcQueue`, `SpscQueue`, and `Seqlock` combine power-of-2 bitmask indexing with 64-byte cache-line isolation for lock-free, heap-free hot paths.
> - `MemPool` tracks each slot's generation and owners. A publisher can clear a dead reader's references while preserving other readers' access to the same frame.
> - Each process builds `WriteHandle` and `ReadHandle` objects from its own mapping. Destruction releases the corresponding reference. The slot becomes reusable when its last owner releases it.

![miniAWARCH lock-free queues and seqlock synchronization](assets/diagrams/utils-lockfree-primitives.svg)

- **`utils/align`**: Defined in [align.hpp](../include/miniawarch/utils/align.hpp), providing `kCacheLineSize` (64 bytes), `isPow2()` and `isPow2Capacity()` restricted to standard unsigned integer types, overflow-checked `alignUp()` and `roundUpPow2()`, and `isAligned()`. Lock-free rings, shared-memory pools, packet buffers, logger counters, and topic wire layouts call these helpers directly.
- **`MpmcQueue<DataT, Allocator>`**: Defined in [mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) and [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp). This bounded multi-producer multi-consumer lock-free ring rounds capacity to a power of 2 for bitmask indexing. Each cell carries an atomic sequence tag for write-ready, read-ready, and recycle states, while write and read indices occupy separate 64-byte cache lines. Compile-time assertions verify lock-free and nothrow-assignable traits, and `getWritePosition()` exposes monotonic write progress for flush barriers.
- **`SpscQueue<DataT>`**: Defined in [spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp) and [spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp). This single-producer single-consumer lock-free ring isolates read and write indices on separate 64-byte cache lines and supports in-place construction and explicit `std::launder`-guarded destruction over aligned storage.
- **`Seqlock`**: [seqlock.hpp](../include/miniawarch/utils/seqlock.hpp) provides `seqlock_write()`, `seqlock_read()`, and `seqlock_batch_read()`. A writer marks a slot odd, copies inline bytes with C++20 `std::atomic_ref` or writes the three atomic descriptor fields, then marks the slot even and advances `head`. A reader checks for the expected even sequence before and after copying. On overwrite, a latest reader retries at the newest commit and a sequential reader retries at the earliest available position. A seqlock read allows up to 16 attempts.
- **`MemPool`**: [mempool.hpp](../include/miniawarch/utils/mempool.hpp) and [mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp) divide 64-byte-aligned storage into `PoolHeader`, `AllocState`, `SlotMetaTable`, and `SlotData`. `tryAlloc()` starts at a rotating cursor and checks at most `depth` slots. On claiming a free slot it advances the 48-bit generation and returns a move-only `WriteHandle` with `data()`, `size()`, and `as<T>()`. Destruction releases an uncommitted loan. `tryAcquire(slot, generation, size, offset)` checks for slice overflow and verifies the generation before and after registering ownership. The move-only 32-byte `ReadHandle` exposes `slot_base + offset` through `data()` and checks alignment, bounds, and type requirements for `as<T>()`. Each mapping keeps a local atomic word per slot with a 48-bit generation and a 16-bit handle count. The last local release clears that mapping's shared bit.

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
> - Each process maps the same physical pages and constructs its own `PacketBuffer` and `MemPool` views. The ring after the pool carries 24-byte descriptors (`slot`, `generation`, and packed `(offset << 32) | size`). Subscribers construct 32-byte `ReadHandle` objects from their own virtual bases.
> - Single-template-parameter `Publisher<MsgT>` and `Subscriber<MsgT>` prune unsupported operations at compile time and reject mismatched `channel_mode_v` specializations or accidental FlatBuffers wire table view parameters (such as passing `Foo` where `FooT` is required) during compilation.

[layout.hpp](../include/miniawarch/comm/layout.hpp), [serializer.hpp](../include/miniawarch/comm/serializer.hpp), [base_publisher.hpp](../include/miniawarch/comm/base_publisher.hpp), [base_subscriber.hpp](../include/miniawarch/comm/base_subscriber.hpp), [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp), [publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp), and [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) implement single-writer, multi-reader topics over POSIX shared memory. The CRTP bases `BasePublisher<Derived, MsgT>` and `BaseSubscriber<Derived, MsgT>` expose the operations available to each message type. Subscribers choose their own reading order.

Topics accept a single name such as `imu` or a path such as `robot/sensors/imu`. `layout::encodeTopicShmName()` validates each segment, replaces slashes with underscores in the first 200 characters, and appends the full name's FNV-1a digest as 16 hexadecimal digits. `SHMType::Normal` adds the `aw_` prefix under `/dev/shm`. The names `robot/imu` and `robot_imu` identify separate objects.

Use `Publisher<MsgT>(topic, depth)` for fixed messages. Variable and serialized messages also take a per-slot byte capacity before `depth`. The depth must be a power of two of at least 2. Inline rings default to 64 slots and pools to 8. Subscribers read these settings from the topic header.

#### Fixed-size POD pipeline (`Inline` and fixed `RawPool`)

![miniAWARCH fixed-size POD shared-memory IPC pipeline](assets/diagrams/comm-ipc-pipeline.svg)

Concurrent updates to independent variables on the same cache line can repeatedly invalidate copies on other cores. The communication layer uses 64 bytes for cache-line isolation and as the compile-time threshold for fixed POD channels:

- **`ChannelMode::Inline` (`sizeof(MsgT) <= 64` bytes)**: Fixed `RawPodMessage` types travel over a 64-byte-aligned inline `/dev/shm` seqlock ring (default depth 64) using relaxed C++20 `std::atomic_ref` payload transfers and `publish(const MsgT&)` / `subscribe(MsgT&)`.
- **Fixed `ChannelMode::RawPool` (`sizeof(MsgT) > 64` bytes)**: Fixed `RawPodMessage` types reserve slots via `Publisher<MsgT>::tryLoan()`, write directly into physical `/dev/shm` pages through `WriteHandle`, commit via `publish(std::move(handle))` (`offset = 0`, `size = sizeof(MsgT)`), and allow concurrent zero-copy reads through `Subscriber<MsgT>::tryBorrow()` and `ReadHandle::as<MsgT>()`.

#### Variable-length and non-POD pipeline (variable `RawPool` and `SerializedPool`)

![miniAWARCH variable-length and non-POD shared-memory IPC pipeline](assets/diagrams/comm-ipc-variable-pipeline.svg)

Variable-length raw POD payloads and non-POD FlatBuffers messages share the same `PacketBuffer` plus `MemPool` backing plane while constructing explicit-capacity publishers via `Publisher<MsgT>(topic, capacity, depth)`.

Offsets start at the base of the topic mapping. Inline topics place the ring directly after the header. Pool topics place the control block, pool, and descriptor ring in that order.

| Section                      | Header                                                             | Layout and responsibility                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                  |
| ---------------------------- | ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `TopicHeader` | [layout.hpp](../include/miniawarch/comm/layout.hpp) | Version 4, 256 bytes, 64-byte alignment. Line 0 stores the `AWIPC` ready marker, version, `type_size` (0 for serialized objects), `type_align` (`Serializer::kSlotAlignment` for serialized objects), `depth`, `type_id` (from `typeId`, `rawVariableTypeId`, or `serializedTypeId`), `total_bytes`, `inline_stride`, `channel_mode`, `serializer_id`, and `capacity`. Line 1 isolates the inline `head`. Line 2 holds `lifecycle_state` and `active_readers_mask`. The publisher locks byte 191 and readers lock bytes 192 through 253. |
| `PacketBuffer` control block | [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp) | Version 4, offsets 256 through 447. Three 64-byte lines hold configuration, the pool's `head`, and `dropped`. `tryReserve()` obtains a write handle. `commit()` retains it in the publisher's local `retained_` history. `discard()` releases an aborted loan and counts the drop. |
| `MemPool` and slots | [mempool.hpp](../include/miniawarch/utils/mempool.hpp) | Version 3, starting at offset 448. The pool header and allocation cursor each occupy 64 bytes. Each slot has 64 bytes of metadata and a payload stride of `alignUp(capacity, 64)`. |
| Descriptor ring | [packet_buffer_impl.hpp](../include/miniawarch/impl/utils/packet_buffer_impl.hpp) | The pool is followed by `depth` 8-byte sequence numbers and `depth` 24-byte descriptors. Each descriptor holds `slot`, `generation`, and `(offset << 32) \| size`. The publisher advances `head` after writing the entry. |
| Inline ring | [seqlock.hpp](../include/miniawarch/utils/seqlock.hpp) | At depth 64, the header precedes 512 bytes of sequence numbers and 4,096 bytes of data. Slot 0 starts at offset 768. The mapping occupies 4,864 bytes. Subscribers use `std::atomic_ref` to copy the selected sample. |

### How I designed it: from fixed-size POD to variable-length POD, non-POD, and compile-time traits

When I started `comm/ipc`, I used sensor samples and actuator commands to work out the cost of each transfer. Both had fixed sizes. I could copy up to 64 bytes through an inline seqlock ring and let readers borrow larger messages from `MemPool` by slot index and generation. Point clouds raised two questions. How many points would I get in the next scan? And what would a reader make of the `std::vector` inside a `pcl::PointCloud`? Copying the object would give the reader a pointer into the publisher's address space. The same problem can arise with `std::string`.

Splitting those two needs makes the data paths straightforward:

- **Variable-length POD payloads**: The fixed-stride `MemPool` handles them directly. A topic allocates slots sized for the per-frame upper bound (`capacity`); the publisher writes a fixed header followed by contiguous element bytes, then commits the actual byte `size` from the slot start inside `PacketBuffer::Descriptor`. Subscribers borrow a `ReadHandle` and read that exact slice in place with no serialization.
- **Non-POD payloads**: Objects holding process-private heap pointers cannot be dereferenced from another process address space. They must be flattened before entering shared memory and reconstructed or viewed on the receiving side.

I considered a C++ binary serializer such as `zpp_bits` and a channel-mode flag in `MemPool`. Tracing a loan from allocation to release showed me what the pool needs: the slot size, its generation, and its owners. `TopicHeader` records the channel mode, serializer identity, and capacity contract. That lets `miniawarch-utils` manage the storage for both raw and encoded bytes.

I also wanted to inspect the data in Foxglove, PlotJuggler, or `rqt`. I counted the conversions along the proposed `zenoh-pico` TCP path. A C++-only format would mean one encode at the publisher, a decode and another encode on the board to produce a cross-language format, and a final decode on the host. That puts two of the four operations in the bridge.

What would a second `ReadHandle` buy me? A local reader and `zenoh_pub` could borrow one slot and release their handles independently. For fixed or contiguous variable-length POD, local readers could read in place and the bridge could encode once. For objects with dynamic members, the bridge could forward the slice directly if local readers and the host understood the same bytes. A different wire layout would still require storage for a second encoding. The handles determine how long the frame stays alive. The format determines who can read it directly.

I measured round trips with `zpp_bits v4.7.7`, `flatbuffers v25.12.19`, `fast-cdr v2.4.0`, and `protobuf-cpp 36.2` on an AMD Ryzen 9 7945HX with MSVC 14.50, `/O2` Release, and a preallocated 512 KB slot. Each result is the median of seven runs. The inputs were a 40 B `Imu`, a nested 4 KB `PathPlan`, and a variable-length 160 KB `PointCloud`.

![miniAWARCH serializer round-trip latency benchmark](assets/diagrams/comm-serializer-benchmark.svg)

For the 4 KB `PathPlan`, FlatBuffers took `380.3 ns` to encode, verify, and read, including `29.2 ns` on the read side. Fast-CDR took `2337.6 ns`. Protobuf took `2548.9 ns` with generated messages and `3166.1 ns` through C++ structs. The 160 KB point cloud took `2.65 μs` with FlatBuffers, including `18.9 ns` per reader. A control loop also has to budget for acquisition, scheduling, inter-process waiting, and processing. With Foxglove and MCAP in mind, I used `FlatBuffers v25.12.19` for `SerializedPool` in [serializer.hpp](../include/miniawarch/comm/serializer.hpp). `FixedSlotAllocator`, `SerializerTraits<MsgT>`, and `Serializer<MsgT>` let the builder work backward from the end of a slot. The 24-byte `PacketBuffer::Descriptor` and 32-byte `MemPool::ReadHandle` carry the resulting `(offset, size)` slice.

Once the three channels and wire format were in place, integrating `.fbs` schemas exposed a second engineering problem: moving channel dispatch and metadata maintenance to build time and compile time to cut manual boilerplate and prevent misconfiguration. Wrapping variable-length headers in `RawVariable<HeaderT>` at every call site, manually specializing `is_raw_variable_v<HeaderT>` or `SerializerTraits<FooT>`, repeating `file_identifier` and `force_align` constraints in C++, or accidentally passing a generated FlatBuffers wire table view `Foo` into `Publisher<Foo>` leaves room for drift between C++ call sites and `.fbs` definitions.

An initial thought was to add a plain `bool` field inside a `.fbs` `struct` so the C++ compiler could deduce variable-length channels directly after `flatc` generated the header. Checking `flatc --cpp` code generation uncovered two hard limits: FlatBuffers forbids default values on `struct` fields (so a runtime `bool` field cannot be evaluated at compile time and occupies real payload bytes), and standard `flatc --cpp` omits custom `.fbs` attributes such as `(raw_variable)`, root `file_identifier` strings, and recursive `force_align` requirements from the generated C++ type traits.

Drawing from ROS 2 `rosidl_generator_traits` (build-time schema-to-traits header generation) alongside compile-time concept matching, the workflow splits cleanly into two cooperating stages while keeping existing header boundaries intact:

- **Build-time reflection traits generation**: `rule("miniawarch.flatbuffers")` in [xmake.lua](../xmake.lua) runs `flatc --cpp --gen-object-api --gen-name-strings` and `flatc -b --schema --bfbs-filenames` on each `.fbs` file, then invokes the header-only host tool [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) on the binary `.bfbs` schema to emit a paired `*_traits.hpp` header carrying `is_raw_variable_v<T>`, `channel_mode_v<T>`, `FlatBuffersTableMeta<FooT>` (root `file_identifier` and recursive `force_align`), and cross-check `static_assert` statements. Annotating `(raw_variable)` on a `table` or exceeding 64-byte alignment fails the build immediately.
- **Compile-time lookup and automatic binding**: [layout.hpp](../include/miniawarch/comm/layout.hpp) exposes `consteval layout::getChannelMode<MsgT>()` reading `channel_mode_v<MsgT>` and auto-binds `TypeTag<MsgT>` from `GetFullyQualifiedName()` for cross-compiler identity stability. [serializer.hpp](../include/miniawarch/comm/serializer.hpp) provides a generic `FlatBuffersNativeTable<MsgT>` partial specialization (unpacking into a clean temporary before move-assigning `out` to reset absent fields with strong exception safety) while `TopicContract<MsgT>` rejects accidental wire-view `Foo` parameters and conflicting mode specializations at compile time. In parallel, `TimestampTraits<MsgT>` in [base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) auto-detects `flatc`-generated `const` accessors (`timestamp_ns()`, `timestamp_us()`, `timestamp()`), letting generated structs plug directly into `SEAMSynchronizer` and `LatestTimeSynchronizer`.

With that boundary in place, every payload class maps to a deterministic path:

- `Inline` copies small fixed POD values. `RawPool` lets a subscriber borrow large fixed POD values and contiguous variable-length data. Declare the latter through `.fbs` `(raw_variable)`, `RawVariable<HeaderT>`, or `is_raw_variable_v<MsgT>`.
- `SerializedPool` encodes a `FlatBuffersNativeTable` or a type with custom `SerializerTraits<MsgT>` directly into a slot. While holding a `ReadHandle`, a reader can verify and inspect a table through `Serializer<MsgT>::tryView(*handle)`. `subscribe(out)` unpacks the object and may allocate strings or vectors. The planned `zenoh-pico` bridge can borrow the same frame and forward its `(data(), size())` slice.

### Design notes: What does a running subscriber see after a restart?

Once I could trace an image from the first write to the last read, I asked AI to review `comm`. It found five cases I had missed. The first was right there in the restart test: restart the driver, open a monitor, and new images appear. What happens to the subscriber that was running the whole time?

In the [restart test](../test/test_ipc_pubsub.cpp), the subscriber borrows frame 103 and keeps the handle. The new publisher uses the same topic name but writes to a different shared-memory object. After `tryReconnect()`, the original subscriber reads frame 203 from the new object. The first handle still points to the intact pixels of frame 103. The subscriber needs to switch where it reads new frames while keeping the old mapping alive for outstanding handles.

If a reader exits while holding frame 103, the publisher needs to know [which references to release](#recover-after-a-process-exits). A second reader may still be processing that frame, or it may be suspended. Even with both processes running, one silent input can leave [enough frames waiting for a match to exhaust another input's pool](#reserve-space-for-the-next-write). Reusing samples also calls for [separate limits on trigger timeouts and sample age](#trigger-on-input-rate).

The last case can arise even when every publish succeeds. An estimator reads sample 9, then sample 14. What happened to the four samples it needed for integration? The answer depends on [how the subscriber reads and how much history remains](#read-successive-samples-and-identify-gaps).

### Read successive samples and identify gaps

A subscriber starts at the latest message available when it attaches. The default `ReceivePolicy::Latest` suits current state. To process consecutive samples, attach before sampling begins and select `ReceivePolicy::Sequential`. Each subscriber tracks its own position.

Suppose a subscriber reads sequence 9 and the publisher then commits sequences 10 through 14. A sequential reader can retrieve all five samples while they remain available. A latest reader gets `ReceiveInfo::sequence` 14 and `missed` 4 on its next read.

- Successful `subscribe(out, info)` and `tryBorrow(info)` calls report a zero-based publish sequence and the number of intervening commits skipped. `missedCount()` accumulates skips for that subscriber. An application field such as `seq` is independent of this counter.
- `Publisher::droppedCount()` tracks losses at the publisher. Check subscriber gaps for committed samples overwritten before the reader caught up.
- For `Inline`, `retentionCapacity()` equals `depth`. At 800 Hz, a sample arrives every 1.25 ms and the default 64 slots span 80 ms of production. During a concurrent write, at most 63 complete samples remain readable. Allow extra room for scheduling jitter and processing backlogs.
- Pool topics default to eight slots. `retentionCapacity()` gives the upper bound of `depth - 1` retained frames. Outstanding loans and borrows affect available space. Under pressure the publisher can release its references to older frames early. Drain sequential readers promptly and check `missed` on each delivery.

### Recover after a process exits

The application schedules maintenance outside the periodic read and write operations. Serialize `tryReconnect()` with reads on the same subscriber. The check can open and map a new object, validate its layout, and allocate a local view. Include the interval between checks in the recovery budget.

`isConnected()` reports whether the subscriber holds a local `Session`. `isPublisherReplaced()` checks the lifecycle state, the publisher's lock, and the device and inode of the named object. `tryReconnect()` performs this check itself.

#### Read frames across a publisher restart

The application numbers its frames 103, 201, 202, and 203. The new publisher starts its commit sequence at 0. In this example all three new frames are still available.

```mermaid
sequenceDiagram
    participant A as Old object A
    participant S as Original subscriber process
    participant B as New object B, same name
    S->>A: tryBorrow()
    A-->>S: ReadHandle for frame 103
    Note over A,S: Publisher exits. The handle keeps A mapped.
    Note over B: New publisher commits 201, 202, 203
    S->>B: tryReconnect() validates the layout and registers a reader
    B-->>S: Reconnected
    alt Latest
        B-->>S: 203, sequence = 2
    else Sequential
        B-->>S: 201, 202, 203 in order, sequence = 0, 1, 2
    end
    S->>A: Read 103 through the old handle, then release it
    Note over A,S: The last old reference releases the mapping of A.
```

| `sub.tryReconnect()` result | What to do |
| --- | --- |
| `UpToDate` | Keep reading the current mapping. |
| `Unavailable` | Retry at the next maintenance interval. The publisher may still be starting, or all reader registrations may be occupied. |
| `ContractMismatch` | Check the protocol version, message type, serializer, and layout. `contractErrorCount()` records rejected attempts. |
| `Reconnected` | `Latest` starts at the newest commit. `Sequential` starts at sequence 0 of the new publisher and reports gaps if earlier samples have expired. `reconnectCount()` increases and the first delivery sets `ReceiveInfo::reconnected`. |

`missedCount()` accumulates known gaps within each mapping. The restart boundary has no shared sequence from which to infer missing samples. An outstanding `ReadHandle` retains its mapping and local pool view across reconnection and subscriber destruction. Releasing the last handle to a detached mapping can destroy that view and unmap the region. Arrange this release outside time-critical work. Finish using a `WriteHandle` before destroying its publisher.

#### Release the references of a terminated reader

Each pool topic has 62 reader registrations. A mapping holds an exclusive Linux open file description (OFD) lock on its registration byte. Two independent opens in one process use two registrations. In each slot's `owners` bitmap, bit 0 belongs to the publisher, bits 1 through 62 to readers, and bit 63 marks allocation in progress. Several borrows in one mapping share a bit. Its last local handle clears that bit.

Here two processes hold one frame after the publisher has released its history reference. The diagram shows the three low bits of `owners`.

```mermaid
sequenceDiagram
    participant R as Reader 0
    participant P as Publisher
    participant L as Reader 1
    Note over R,L: Both readers hold one frame, owners = 0b110
    Note over R: SIGKILL terminates reader 0. Linux releases its OFD lock.
    P->>P: reclaimDeadReaders() acquires registration 0's lock
    P->>P: Clear bit 1, owners = 0b100
    Note over P,L: Reader 1 keeps its lock even while suspended.
    L->>L: Release the last local handle
    Note over P,L: owners = 0. The slot is reusable.
```

`pub.reclaimDeadReaders()` attempts each registered lock without waiting and clears residual bits only while holding that lock. `readers` counts registrations, `cleared_pins` counts references, and `freed_slots` counts slots whose last owner was removed. Here the call returns `readers = 1`, `cleared_pins = 1`, and `freed_slots = 0`. The [multi-process tests](../test/test_ipc_pubsub.cpp) also cover seven terminated readers holding seven distinct slots.

Create endpoints after `fork()` or after `exec()`. A child that inherits a file description can keep its lock alive. Each process should open its own endpoints. The shared-memory layouts use topic version 4, `PacketBuffer` version 4, and `MemPool` version 3. Rebuild all processes sharing a topic and restart them together when upgrading.

### Multi-channel message synchronization `comm/base_synchronizer`

> [!TIP]
> **Module highlights**
>
> - CRTP `BaseSynchronizer<Derived, MsgTs...>` unifies timestamp extraction, `push()`, `trySync()`, `syncAll()`, `poll()`, `pollAndSync()`, `reset()`, and per-channel telemetry across synchronization policies with static dispatch and `noexcept` propagation.
> - `TimestampTraits<MsgT>` auto-detects both data fields (`timestamp_ns`, `timestamp_us`, `timestamp`) and `flatc`-generated `const` accessor methods (`timestamp_ns()`, `timestamp_us()`, `timestamp()`).
> - `SEAMSynchronizer` implements the IEEE RTSS 2023 bounded-disparity SEAM algorithm for `N >= 2` inputs. Each queue uses fixed storage. Pruning releases handles and a successful match transfers them to the caller.
> - `LatestTimeSynchronizer` ports the ROS 2 `message_filters::LatestTime` online EMA rate-tracking, late-pivot failover, and zero-order hold policy to zero-allocation C++20 with zero-copy `(const MsgTs&...)` dispatch for move-only handles.

![miniAWARCH SEAM and Latest Time synchronizer principles](assets/diagrams/comm-synchronizer-overview.svg)

[base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) provides the shared synchronization foundation in `miniawarch::comm`:

- **Unified CRTP base and concepts**: `BaseSynchronizer<Derived, MsgTs...>` owns `synced_count_`, implements explicit-timestamp and `TimestampTraits`-driven `push<I>()`, sequences `poll()` across `SubscriberLike` channels in ascending index order up to `Derived::kMaxPollBatch`, provides exact unsigned `nonNegativeDiffNs()` arithmetic, and exposes `SynchronizerLike` and `TrySyncSynchronizerLike` concepts alongside `TimestampTraits<MsgT>` (supporting fields, `const` accessor methods, `MonotonicTimePoint`, `RealtimeTimePoint`, and custom specializations with safe signed/unsigned clamping).
- **Bounded-disparity optimal sync (`SEAMSynchronizer`)**: Defined in [seam_synchronizer.hpp](../include/miniawarch/comm/ipc/seam_synchronizer.hpp) and [seam_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp). Each channel holds an inline `std::array` ring of `QueueCapacity` timestamped `std::optional<MsgT>` slots. While all `N` queues are non-empty, `trySync()` computes `(t_min, t_max)` across fronts, pops all fronts together when `t_max - t_min <= bound`, and prunes every front lagging behind `t_max` by more than `bound` to preserve optimal matching under cross-channel arrival skew while tracking `droppedCount<I>()`, `discardedCount<I>()`, `outOfOrderCount<I>()`, and `syncedCount()`.
- **Rate-driven zero-order hold (`LatestTimeSynchronizer`)**: [latest_time_synchronizer.hpp](../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp) and [its implementation](../include/miniawarch/impl/comm/ipc/latest_time_synchronizer_impl.hpp) store one `std::optional<MsgT>` and a `rate_state_t` per input. `RateConfig` sets the exponential moving averages for frequency and absolute error. A step change restarts estimation with the new interval. One O(N) pass selects the trigger without allocating memory. Copyable samples support `trySync()`. Move-only handles use the `syncAll(const MsgTs&...)` callback.

#### Reserve space for the next write

When one input stops, matching pauses. For an eight-slot image pool, the [synchronizer](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp) queues up to six handles, leaving room for the latest frame and the next write. Other readers, application queues, and returned tuples can also hold slots. Use `setMaxBuffered<I>()` to set a lower limit.

With two slots, call `push()` for each available input and then `trySync()` in the same round. An unsuccessful match releases pending handles from two-slot pools. Release a matched tuple as soon as you finish processing it. Use at least four slots to hold frames across rounds.

Use `setMaxPendingSpan()` to limit waiting time. Call `pruneStale(now)` during silence. Delayed samples are checked against the greatest timestamp supplied since `reset()`. `droppedCount<I>()` counts queue overflows, `discardedCount<I>()` counts removals due to timing or two-slot limits, and `outOfOrderCount<I>()` counts timestamp regressions.

#### Trigger on input rate

[LatestTimeSynchronizer](../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp) keeps one sample per input and estimates frequency and error from the intervals between successive timestamps. Each new triggering sample can reuse valid samples from slower inputs. For example, a control loop can read the same pose between two pose updates.

- `setPivotTimeout<I>()` limits how long a silent input can remain the trigger. Once two distinct timestamps establish a rate, the [selection logic](../include/miniawarch/impl/comm/ipc/latest_time_synchronizer_impl.hpp) also checks a deadline of two to four estimated periods by default. The first deadline exceeded disqualifies the input. The fastest eligible input triggers output. Ties go to the lowest channel index.
- `setMaxAge<I>()` limits sample reuse. Exceeding the limit clears the sample and increments `expiredCount<I>()`. Output pauses until all required inputs have a valid value. The default `Duration::max()` allows indefinite reuse.
- `push<I>(msg)` uses `TimestampTraits` when available and monotonic arrival time for messages without timestamps. Use the same time base for every input and for `pruneExpired(now)`. Call it during silence to release expired handles. A 30 ms limit accepts a sample aged exactly 30 ms. Delayed arrivals are checked against the greatest time supplied since `reset()`.
- For borrowed frames, call `syncAll()` after each batch and take const references in the callback. It releases handles from two-slot pools at the end of the batch. Use at least four slots to reuse a frame across batches.

#### Policy selection and applicable scenarios

| Dimension                  | `SEAMSynchronizer` (SEAM)                                                                                                                                                  | `LatestTimeSynchronizer` (Latest Time)                                                                                                                                                           |
| -------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Temporal guarantee         | Strict bounded disparity (`t_max - t_min <= bound`) on every emitted tuple.                                                                                                | Zero-order hold pairing of the latest cached frame from each slower channel at the active pivot tick.                                                                                            |
| Output cadence | Matching pauses when any input stops. The other topics can keep publishing. | Another eligible input can take over after a trigger timeout. An expired sample pauses output until all inputs have valid samples. |
| Frame reuse and buffering | `QueueCapacity`, the pool depth, the per-input limit, and the pending span bound the queue. A frame appears in at most one tuple. | One sample per input. Reuse ends at the age limit. `syncAll()` releases two-slot borrows before returning. |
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
| [test_shm.cpp](../test/test_shm.cpp) | `Normal`, `Persistent`, and `memfd_create()` size-sealed `Anonymous` mappings, `SHMOpenMode` modes, `EWOULDBLOCK` active-owner protection, `fork()` sharing, OFD ownership, and replacement of the named object after `SIGKILL` while preserving existing mappings. |
| [test_mempool.cpp](../test/test_mempool.cpp)                                   | 64-byte alignment and layout validation, 24-byte `WriteHandle` and 32-byte `ReadHandle` lifetimes, `(offset, size)` slice arithmetic and overflow rejection, `as<T>()` alignment and default-initialized trivially copyable checks, uncommitted slot auto-reclaim, pool saturation, 48-bit generation ABA rejection, and multi-threaded acquire/release stress with zero slot leaks.                                                                                                                                                                                                                        |
| [test_packet_buffer.cpp](../test/test_packet_buffer.cpp) | Three-cache-line `ControlBlock` (`kVersion = 4`), version mismatch detection, `<namespace>/<topic>` encoding, `tryReserve()`/`commit(handle, size, offset)`/`discard()`/`tryAcquire()`, slice bounds, drop accounting, destructor pin release, single-writer multi-reader concurrency, concurrent overwrites, and transient acquisition failures during sequential reads. |
| [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp) | CRTP `BasePublisher`/`BaseSubscriber` concepts, `final` derived types, protected lifecycle and `noexcept` propagation, compile-time dispatch (`Inline`, fixed and variable `RawPool` via `RawVariable<HeaderT>` / `is_raw_variable_v`, and FlatBuffers `SerializedPool`), zero-heap `FixedSlotAllocator`, `force_align: 16` alignment checks, `Serializer<MsgT>::tryView(*handle)`, `serializeErrorCount()`/`deserializeErrorCount()`, O(1) initial cursor selection, `TopicHeader` v4 validation, `fork()` cross-process zero-copy transfer, `SIGKILL` publisher recovery, and multi-reader stress. Tests verify repeated reconnection, outstanding borrows, dead and suspended readers, registration reuse, delivery order, and gap counts. |
| [test_fbs_pubsub.cpp](../test/test_fbs_pubsub.cpp)                             | End-to-end `miniawarch.flatbuffers` rule and `fbs_traits_gen` reflection workflow over `test/fbs/*.fbs` and built-in `miniawarch-comm-msgs` (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`): cross-file `.fbs` includes, `channel_mode_v` and `consteval getChannelMode<MsgT>()`, automatic `TypeTag` from `GetFullyQualifiedName()`, automatic `FlatBuffersNativeTable` `SerializerTraits`, root `file_identifier` (`"MLOG"`, `"TMSG"`) and recursive `force_align: 16` via `FlatBuffersTableMeta`, empty-field reset on reused `subscribe(out)` targets, `TimestampTraits` const accessor detection on generated structs (`Header`, `Imu`, `Servo`), and multi-process IPC round-trips. |
| [test_seam_synchronizer.cpp](../test/test_seam_synchronizer.cpp) | CRTP `BaseSynchronizer` concepts and `noexcept` propagation, narrow and custom `TimestampTraits`, bound validation, zero-bound exact sync, cross-channel skew pruning, 3-channel multi-rate optimal matching, overflow eviction, out-of-order rejection, extreme 64-bit timestamps, move-only handles, strong exception safety, and `comm::ipc` `pollAndSync()` integration. Tests cover stalled inputs, pool capacity, per-input limits, and idle pruning. |
| [test_latest_time_synchronizer.cpp](../test/test_latest_time_synchronizer.cpp) | CRTP `BaseSynchronizer` concepts and conditional `trySync()`/`syncAll()` support for move-only handles, leading and trailing multi-rate upsampling, pivot changes after rate changes and stalls, `RateConfig` validation and strong exception safety, out-of-index first arrival, extreme timestamps, headerless arrival stamping, and `comm::ipc` `pollAndSync()` integration. Tests cover explicit pivot deadlines, initialization stalls, age boundaries, and expiry after the last input. |

GitHub Actions ([ci.yml](../.github/workflows/ci.yml)) builds (`xmake build -g tests`) and executes (`xmake test -g tests -v`) all test targets on `ubuntu-22.04` and `ubuntu-24.04` across `release`, `debug`, and AddressSanitizer + UndefinedBehaviorSanitizer configurations on every push and pull request targeting `main`.

## Next steps

- [miniAWARCH overview](../README.md)
- [Product requirements](PRD.md)
- [Set up the development environment](DEV_SETUP.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [View changelog](../CHANGELOG.md)
