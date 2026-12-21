# Utilities Layer Design (`miniawarch-utils`)

[English](utils.md) | [简体中文](utils.zh_CN.md) | [Design Index](README.md)

## Terminology

- **False Sharing**: Performance degradation caused when multiple CPU cores update unrelated variables residing on the same 64-byte cache line.
- **Seqlock**: Single-writer, multi-reader optimistic concurrency primitive where readers validate an even sequence tag before and after copying payload bytes.
- **Slot Generation**: Monotonically incremented 48-bit tag stored in each `MemPool` slot to reject ABA reuse when a reader validates a descriptor.
- **Double-Buffered Config**: Two configuration slots switched atomically under reference counting so real-time producers read active rules without locks while rare updates run under a mutex on the inactive slot.
- **Slicing-by-8**: Software CRC algorithm processing 8 bytes per loop iteration using an `8 x 256` compile-time lookup table.

## Overview

`miniawarch-utils` supplies the core lock-free building blocks, cross-process shared-memory storage, logging, configuration, and checksum primitives used by `miniawarch-comm` and downstream robotics applications:

- **Alignment and lock-free primitives**: [align.hpp](../../include/miniawarch/utils/align.hpp), [spsc_queue.hpp](../../include/miniawarch/utils/spsc_queue.hpp), [mpmc_queue.hpp](../../include/miniawarch/utils/mpmc_queue.hpp), [seqlock.hpp](../../include/miniawarch/utils/seqlock.hpp).
- **Shared-memory storage**: [mempool.hpp](../../include/miniawarch/utils/mempool.hpp), [packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp).
- **Logging, YAML 1.2 config, and CRC**: [logger.hpp](../../include/miniawarch/utils/logger.hpp), [yaml_parser.hpp](../../include/miniawarch/utils/yaml_parser.hpp), [crc.hpp](../../include/miniawarch/utils/crc.hpp).
- **Planned Phase 2 math utilities**: `utils/eigen.hpp` (fixed-size SIMD helpers over `eigen 5.0.0`) and `utils/tf.hpp` (rigid-body coordinate transforms).

## Design Thinking

### Lock-free rings and `Seqlock`: eliminating false sharing and C++ data races

Writing fast ring buffers and seqlocks for ARM64 and x86_64 runs into three classic traps: placing producer and consumer indices adjacent in memory triggers continuous cache-line ping-pong; rounding user capacities up to a power of two can overflow `std::size_t` near the upper bit; and calling plain `std::memcpy` inside a seqlock introduces C++20 data races flagged by ThreadSanitizer when a writer overwrites a slot concurrently.

`utils/align.hpp` centralizes `kCacheLineSize = 64` and overflow-checked `isPow2()`, `isPow2Capacity()`, `alignUp()`, `roundUpPow2()`, and `isAligned()`. `SpscQueue` and `MpmcQueue` place producer and consumer indices on separate `alignas(64)` cache lines and enforce `is_always_lock_free` and `is_nothrow_assignable_v` with `static_assert`. `Seqlock` copies inline payload bytes using relaxed C++20 `std::atomic_ref` transfers and bounds reader retries to 16 attempts.

### `MemPool` and `PacketBuffer`: keeping storage protocol-agnostic and crash-safe

`MemPool` (v3) and `PacketBuffer` (v4) serve raw fixed POD frames, variable-length POD frames, and FlatBuffers payloads identically because they track raw byte ranges (`offset`, `size`), 48-bit slot generations, and 64-bit owner bitmaps without knowing about message schemas. Replacing aggregate reference counts and a free-index queue with per-owner bits (`owners`) plus a lock-free per-process `local_handles_` table made `SIGKILL` reclamation idempotent, while moving the descriptor ring behind `MemPool` preserved a fixed 448-byte `MemPool` offset across all pool depths (see the full walkthrough in [comm-ipc.md](comm-ipc.md#part-3-from-lab-bring-up-to-long-running-robots-wire-protocol-v3-to-v4)).

### `Logger`: isolating critical events, flash wear, and `mlockall` footprint

On an embedded board, logging directly to a serial console or SD/eMMC file inside a 1 kHz control thread causes multi-millisecond stalls. Moving I/O to a background thread helps, yet introduces four subtle problems:

1. **Debug bursts drowning crash diagnostics**: a single ring lets `DEBUG`/`INFO` spam fill the queue and drop `ERROR`/`FATAL` events right before a crash.
2. **Dynamic heap allocations on hot ticks**: constructing `std::string` messages inside a control thread breaks real-time determinism.
3. **Oversized object and worker footprint under `mlockall`**: inline config tables inflate `sizeof(Logger)`, a synchronous logger would waste memory allocating unused MPMC rings, and glibc's default 8 MB thread stack locks 8 MB of board RAM per logger under `mlockall`.
4. **Runtime filter locking**: taking a mutex to read per-tag levels on every log call contends across real-time threads.

`utils/logger` solves all four cleanly: fixed-capacity inline `LogEvent` records live inside queue cells with zero heap allocation; `VERBOSE..WARN` route to `normal_queue` while `ERROR`/`FATAL` route to `critical_queue` (drained first every batch); all async queues, cache-line-isolated counters, and POSIX worker handles live in `async_state_` allocated only when `Options::async == true`; out-of-line double-buffered `config_slots_[2]` keep `sizeof(Logger) <= 512` bytes and let hot producers read filters lock-free; the worker launches via `pthread_create` with page-aligned `Options::worker_stack_size` (`kDefaultWorkerStackSize = 256 KiB`, checked against `getMinWorkerStackSize()`); and `FileAppender` batches writes in a fixed buffer, rotates by size, and calls `fsync()` on `flush()` or critical severities.

### `YamlConfig`: startup configuration clarity and power-loss-safe saves

Parsing text and writing files belong strictly to startup, tooling, and maintenance paths. `YamlConfig` wraps `rapidyaml 0.16.0` as a clean value-semantic document (`copy`, `noexcept move`, lock-free concurrent reads through `const YamlConfig`) with zero-allocation dot-path traversal (`sensors.imu.0.rate_hz` sliced over `std::string_view`), lazy parent-link path formatting on errors, strict YAML 1.2 typed `get<T>()`/`set<T>()`, direct native read-only `getRoot()` (`ryml::ConstNodeRef`), and automatic internal arena compaction on `set()`/`erase()`.

Embedded boards also suffer sudden power cuts during config saves. Truncating a config file in place risks leaving a zero-byte file on reboot. `save()` writes a sibling temporary file, calls `fsync()` retrying `EINTR`, swaps the target atomically with POSIX `rename()`, and calls `fsync()` on the parent directory. (Runtime parameter hot-updates to real-time control loops are planned separately for Phase 2 via a lock-free double-buffered atomic snapshot channel seeded from `YamlConfig`.)

### `Crc`: portable runtime hardware dispatch with zero global ISA flags

Hardware CRC instructions (`SSE4.2`, `PCLMULQDQ`, `AVX-512 VPCLMULQDQ` on x86_64; ARMv8 `+crc` on AArch64) run an order of magnitude faster than byte-by-byte loops, yet enabling them globally with `-mavx512f` or `-march=armv8-a+crc` breaks binaries on older boards.

`utils/crc` compiles each hardware kernel behind function-level `target` attributes and probes CPU support once into a relaxed atomic cache (`__builtin_cpu_supports` on x86_64, `getauxval(AT_HWCAP)` on Linux AArch64). Boards lacking a given instruction fall back automatically to deduplicated compile-time `8 x 256` `Slicing-by-8` tables shared across presets with identical `(WidthT, Poly, RefIn)`, while `std::is_constant_evaluated()` enables full `constexpr` compile-time evaluation and `combine()` merges split-buffer checksums without rereading payloads.

## Requirements and Real-Time Boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-RT-05`, `R-RT-06`, `R-RT-07`, `R-UTILS-01` through `R-UTILS-06`.

- **Hot path (`noexcept`, lock-free, zero heap)**: `utils/align` helpers, `SpscQueue` and `MpmcQueue` push/pop, `Seqlock` read/write, `MemPool` `tryAlloc()`/`tryAcquire()`/handle destruction, `PacketBuffer` `tryReserve()`/`commit()`/`discard()`/`tryAcquire()`, `Logger` event submission and `getStats()`, `const YamlConfig` dot-path `has()`/`isNull()` and scalar `get<T>()`, and all `Crc` `compute()`/`init()`/`update()`/`finalize()`/`combine()` calls.
- **Cold path (fail-fast)**: Queue/pool/logger initialization, `YamlConfig::fromFile()`/`fromString()`/`set()`/`save()`, and invalid capacity or alignment configurations throw typed exceptions immediately.

## Use Cases

### Use Case 1: Dual-queue async logging in a memory-locked control process

- **As a** robotics systems developer running `mlockall` on a 512 MB board
- **I want** real-time threads to emit `LOG_INFO` and `LOG_ERROR` without heap allocations while bounding worker thread memory to 256 KiB
- **So that** critical faults reach flash storage even during verbose debug bursts
- **Given** a `Logger` configured with `Options::async = true`, `worker_stack_size = 256 KiB`, and a rotating `FileAppender`
- **When** high-rate `INFO` traffic saturates `normal_queue` and a thread emits `LOG_ERROR`
- **Then** `critical_queue` delivers and `fsync()`s the error record while `getStats()` reports exact normal-queue drops

### Use Case 2: Power-loss-safe robot calibration persistence

- **As a** calibration tool author
- **I want** strict YAML 1.2 typed reads and atomic file saves
- **So that** invalid types fail loudly at load time and sudden power loss never leaves a corrupted calibration file
- **Given** a `YamlConfig::fromFile("calib.yaml")` instance
- **When** updating `sensors.imu.0.bias` via `set()` and calling `save()`
- **Then** the file updates atomically through temp file, `fsync()`, `rename()`, and parent directory `fsync()`

## Usage and Public API

```cpp
#include "miniawarch/utils/crc.hpp"
#include "miniawarch/utils/logger.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

using namespace miniawarch::utils;

// 1. YAML 1.2 config load, strict typed read, and atomic save
auto cfg = YamlConfig::fromString("sensors:\n  imu:\n    rate_hz: 800\n");
const int rate = cfg.get<int>("sensors.imu.rate_hz");
cfg.set("sensors.imu.rate_hz", 1000);

// 2. Hardware-accelerated one-shot and streaming CRC-32C
const char payload[] = "123456789";
const auto sum = crc32c(payload, 9);

// 3. Async logger stats inspection
Logger::Options opts {};
opts.async = true;
Logger logger(opts);
const auto stats = logger.getStats();
(void)rate;
(void)sum;
(void)stats;
```

## Implementation

### Alignment, queues, and seqlock

![miniAWARCH lock-free queues and seqlock synchronization](../assets/diagrams/utils-lockfree-primitives.svg)

- **`utils/align`**: `kCacheLineSize` (64 B), `UnsignedIntegerCpt`-constrained `isPow2()` and `isPow2Capacity()`, overflow-checked `alignUp()` and `roundUpPow2()`, and `isAligned()`.
- **`MpmcQueue<DataT, Allocator>`**: power-of-2 bounded ring with per-cell atomic sequence tags, cache-line-isolated read/write indices, `getSize()`, and monotonic `getWritePosition()` for flush barriers.
- **`SpscQueue<DataT>`**: power-of-2 single-producer single-consumer ring with `std::launder`-guarded aligned storage and `getSize()`.
- **`Seqlock`**: `seqlockWrite()`, `seqlockReadSequential()`, and `seqlockReadLatest()` using `std::atomic_ref` payload copies and up to 16 retry attempts.

### Shared-memory pool (`utils/mempool`) and packet buffer (`utils/packet_buffer`)

- **`MemPool` (v3)**: divides 64-byte-aligned memory into `PoolHeader`, `FreeAllocRing` (rotating `idx`), `SlotMetaTable` (64 B/slot: 48-bit `generation` + 64-bit `owners` bitmap), and `SlotData`. Returns 24-byte `WriteHandle` (`getData()`, `getCapacity()`, `getSlot()`, `getGeneration()`, `as<T>()`) and 32-byte `ReadHandle` (`getData()`, `getSize()`, `getOffset()`, `getSlot()`, `getGeneration()`, `getPoolSlotCount()`, `as<T>()`). Pool metadata getters: `getSlotCount()`, `getSlotSize()`, `getSlotStride()`, `getTotalSize()`, `getAlignedSlotStride()`.
- **`PacketBuffer` (v4)**: three 64-byte cache lines (`ControlBlock`: config, `head`, `dropped`) followed by `MemPool` and trailing `ring_seq_` / `ring_desc_` arrays. Exposes `tryReserve()`, `commit()`, `discard()`, `tryAcquire()`, `getHistoryCapacity()`, `getDroppedCount()`, `getPosition()`, `getSlotSize()`, `getSlotCount()`, `getSlotStride()`, and `getRegionSize()`.

### Asynchronous logger (`utils/logger`)

![miniAWARCH dual-queue async logging pipeline](../assets/diagrams/utils-logger-pipeline.svg)

- Fixed-capacity inline `LogEvent` (monotonic + wall microsecond timestamps, cached PID/TID, source location, sequence, inline `host_`/`tag_`/`msg_`, `isTruncated()`).
- Lazy `async_state_` (skipped when `Options::async == false`), `sizeof(Logger) <= 512`, page-aligned `worker_stack_size` (`kDefaultWorkerStackSize = 256 KiB`, `getMinWorkerStackSize()`), `Logger::Stats` via `getStats()`, lock-free double-buffered runtime filters, thread-local re-entrant dispatch guard, `ConsoleAppender` (`setColorEnabled()`), buffered rotating `FileAppender`, `hexdump()`, and `AssertHook`.

### YAML configuration (`utils/yaml_parser`)

![miniAWARCH YAML configuration pipeline](../assets/diagrams/utils-yaml-pipeline.svg)

- `YamlConfig`: `fromFile()`, `fromString()`, `getRoot()`, `getFilePath()`, `getKeys()`, `has()`, `isNull()`, `empty()`, typed `get<T>()` / `set<T>()` (scalars, `.inf`/`-.inf`/`.nan`, `std::string`, `std::vector<T>`, `std::array<T, N>`, `std::optional<T>`, `std::nullopt_t`), `erase()`, `clear()`, `save()`, and `toString()`.

### Hardware-accelerated CRC (`utils/crc`)

- `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>` covering 8-, 16-, and 32-bit widths (`CrcWidthCpt`): presets `Crc8`, `Crc8Maxim`, `Crc16Ccitt`, `Crc16Modbus`, `Crc32`, `Crc32c`; x86_64 AVX-512 `VPCLMULQDQ`/`PCLMULQDQ`/`SSE4.2` and AArch64 ARMv8 `+crc` runtime dispatch; `constexpr` `Slicing-by-8` fallback; `compute()`, streaming `init()`/`update()`/`finalize()`, and `combine()` (`crc32Combine()`, `crc32cCombine()`).

## Verification

Covered by [test_align.cpp](../../test/test_align.cpp), [test_mempool.cpp](../../test/test_mempool.cpp), [test_packet_buffer.cpp](../../test/test_packet_buffer.cpp), [test_logger.cpp](../../test/test_logger.cpp), [test_yaml_parser.cpp](../../test/test_yaml_parser.cpp), and [test_crc.cpp](../../test/test_crc.cpp):

- Alignment/overflow bounds, queue concurrency, 48-bit generation ABA rejection, and zero-leak multi-threaded pool stress.
- `PacketBuffer` v4 cache-line layout, version checks, concurrent overwrite retries, and drop accounting.
- Logger compile-time stripping, critical-queue isolation, `sizeof(Logger) <= 512`, sync-mode zero-queue allocation, `pthread_getattr_np` stack verification, deadlock guards, and rotating file output.
- YAML 1.2 anchor/alias expansion, `VALNIL` overwrite clearing, auto compaction, atomic `save()`, and concurrent lock-free `const` reads.
- Exhaustive CRC backend cross-checks across all lengths and unaligned offsets against byte-by-byte references, `constexpr` vectors, asymmetric reflection, and `combine()`.
