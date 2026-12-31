# Utilities layer design (`miniawarch-utils`)

English | [简体中文](utils.zh_CN.md) | [Design Index](README.md)

## Terminology

- **False Sharing**: Performance degradation caused when multiple CPU cores update unrelated variables residing on the same 64-byte cache line.
- **Seqlock**: Single-writer, multi-reader optimistic concurrency primitive where readers validate an even sequence tag before and after copying payload bytes.
- **Slot Generation**: Monotonically incremented 48-bit tag stored in each `MemPool` slot to reject ABA reuse when a reader validates a descriptor.
- **Double-Buffered Config**: Two configuration slots switched atomically under reference counting so real-time producers read active rules without locks while rare updates run under a mutex on the inactive slot.
- **Slicing-by-8**: Software CRC algorithm processing 8 bytes per loop iteration using an `8 x 256` compile-time lookup table.
- **Hamilton Quaternion**: Unit quaternion laid out scalar-first as `(w, x, y, z)` under Hamilton algebra (`i^2 = j^2 = k^2 = ijk = -1`) and ROS REP-0103 right-handed rotation rules.
- **Lowest Common Ancestor (LCA)**: Deepest shared coordinate frame between two nodes in a single-parent ROS REP-0105 transform tree, resolved at compile time via `LCAT<FromT, ToT>`.

## Overview

`miniawarch-utils` supplies lock-free concurrency helpers, cross-process shared-memory storage, logging, configuration, URDF 1.0 parsing, checksum routines, and compile-time coordinate transforms used by `miniawarch-comm-ipc` and downstream robotics applications, aggregated by [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp). General utilities live in `mar::utils` with one-hop re-exports into `mar::`, URDF 1.0 DOM types live in `mar::utils::urdf` (aliased as `mar::urdf`), and coordinate transforms in `utils/tf_traits.hpp` live directly in `mar::tf`:

- **Alignment and lock-free helpers**: [align.hpp](../../include/miniawarch/utils/align.hpp), [spsc_queue.hpp](../../include/miniawarch/utils/spsc_queue.hpp), [mpmc_queue.hpp](../../include/miniawarch/utils/mpmc_queue.hpp), [seqlock.hpp](../../include/miniawarch/utils/seqlock.hpp).
- **Shared-memory storage**: [mempool.hpp](../../include/miniawarch/utils/mempool.hpp), [packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp).
- **Logging, configuration, parameters, URDF 1.0, and CRC**: [param.hpp](../../include/miniawarch/utils/param.hpp), [logger.hpp](../../include/miniawarch/utils/logger.hpp), [yaml_parser.hpp](../../include/miniawarch/utils/yaml_parser.hpp), [urdf_parser.hpp](../../include/miniawarch/utils/urdf_parser.hpp), [crc.hpp](../../include/miniawarch/utils/crc.hpp).
- **Coordinate transforms**: [tf_traits.hpp](../../include/miniawarch/utils/tf_traits.hpp) (compile-time contiguous POD coordinate trees and rigid-body transforms over `eigen 5.0.1` and `manif 0.0.5`, paired with shared-memory [comm/tf.hpp](../../include/miniawarch/comm/tf.hpp) and built with `EIGEN_DONT_PARALLELIZE` and debug `EIGEN_RUNTIME_NO_MALLOC`).

## Design thinking

### Lock-free rings and `Seqlock`: eliminating false sharing and C++ data races

Writing fast ring buffers and seqlocks for ARM64 and x86_64 runs into three classic traps: placing producer and consumer indices adjacent in memory triggers continuous cache-line ping-pong; rounding user capacities up to a power of two can overflow `std::size_t` near the upper bit; and calling plain `std::memcpy` inside a seqlock introduces C++20 data races flagged by ThreadSanitizer when a writer overwrites a slot concurrently.

`utils/align.hpp` centralizes `kCacheLineSize = 64` and overflow-checked `isPow2()`, `isPow2Capacity()`, `alignUp()`, `roundUpPow2()`, and `isAligned()`. `SPSCQueue` groups its immutable buffer pointer and `mask_` on one cache line ahead of `alignas(64)` `wIdx_` and `rIdx_` (3 cache lines total), while `MPMCQueue` places producer and consumer indices on separate `alignas(64)` cache lines; both enforce `is_always_lock_free` and `is_nothrow_assignable_v` with `static_assert`. `Seqlock` copies inline payload bytes using relaxed C++20 `std::atomic_ref` transfers and bounds reader retries to 16 attempts.

### `MemPool` and `PacketBuffer`: keeping storage protocol-agnostic and crash-safe

`MemPool` and `PacketBuffer` serve raw fixed POD frames, variable-length POD frames, and FlatBuffers payloads identically because they track raw byte ranges (`offset`, `size`), 48-bit slot generations, and 64-bit owner bitmaps without knowing about message schemas. Replacing aggregate reference counts and a free-index queue with per-owner bits (`owners`) plus a lock-free per-process `local_handles_` table made `SIGKILL` reclamation idempotent, while moving the descriptor ring behind `MemPool` preserved a fixed 448-byte `MemPool` offset across all pool depths (see the full walkthrough in [comm-ipc.md](comm-ipc.md#part-3-from-lab-bring-up-to-long-running-robots)).

### `Logger`: isolating critical events, flash wear, and `mlockall` footprint

On an embedded board, logging directly to a serial console or SD/eMMC file inside a 1 kHz control thread causes multi-millisecond stalls. Moving I/O to a background thread helps, yet introduces four subtle problems:

1. **Debug bursts drowning crash diagnostics**: a single ring lets `DEBUG`/`INFO` spam fill the queue and drop `ERROR`/`FATAL` events right before a crash.
2. **Dynamic heap allocations on hot ticks**: constructing `std::string` messages inside a control thread breaks real-time determinism.
3. **Oversized object and worker footprint under `mlockall`**: inline config tables inflate `sizeof(Logger)`, a synchronous logger would waste memory allocating unused MPMC rings, and glibc's default 8 MB thread stack locks 8 MB of board RAM per logger under `mlockall`.
4. **Runtime filter locking**: taking a mutex to read per-tag levels on every log call contends across real-time threads.

`utils/logger` addresses all four:

- Fixed-capacity inline `LogEvent` records live inside queue cells with zero heap allocation.
- `VERBOSE..WARN` route to `normal_queue` while `ERROR` and `FATAL` route to `critical_queue`, which the worker drains first on every batch.
- All async queues, cache-line-isolated counters, and POSIX worker handles live in `async_state_`, allocated only when `Option::async == true`. Out-of-line double-buffered `config_slots_[2]` keep `sizeof(Logger) <= 512` bytes and let hot producers read filters without locks.
- The worker launches via `pthread_create` with page-aligned `Option::worker_stack_size` (`kDefaultWorkerStackSize = 256 KiB`, checked against `getMinWorkerStackSize()`). `FileAppender` batches writes in a fixed buffer, rotates by size, and calls `fsync()` on `flush()` or critical severities. `TCPAppender` streams formatted lines or zero-heap RFC 8259 NDJSON (`TCPLogFormat::JSONLine` / `PlainText`) over non-blocking POSIX TCP sockets (`TCP_NODELAY`, `MSG_NOSIGNAL`) with pre-resolved multi-address endpoints, bounded connect and send timeouts, and rate-limited automatic reconnection so offline receivers never stall the logger worker.

### `YAMLConfig`: startup configuration clarity and power-loss-safe saves

Parsing text and writing files belong strictly to startup, tooling, and maintenance paths. `YAMLConfig` wraps `rapidyaml 0.16.0` as a value-semantic document supporting copy, `noexcept` move, and lock-free concurrent reads through `const YAMLConfig`. Dot-path traversal (`sensors.imu.0.rate_hz`) slices `std::string_view` with zero heap allocation and formats full error paths lazily along parent links. The API provides strict YAML 1.2 typed `get<T>()`/`set<T>()`, native read-only `getRoot()` (`ryml::ConstNodeRef`), and automatic internal arena compaction on `set()`/`erase()`.

Embedded boards also suffer sudden power cuts during config saves. Truncating a config file in place risks leaving a zero-byte file on reboot. `save()` writes a sibling temporary file, calls `fsync()` retrying `EINTR`, swaps the target atomically with POSIX `rename()`, and calls `fsync()` on the parent directory. Subtree cloning during arena compaction and `---` document unwrapping preserves `ryml::KEY_STYLE` and `ryml::VAL_STYLE` flags so multiline `|` and `>` block scalars survive round-trip writes cleanly.

### Real-time parameter snapshots (`utils/param`): lock-free double-buffered reads with validated cold writes

Control loops read tuning parameters at 1 kHz while parameter updates arrive infrequently from YAML reloaders or IPC services. Sharing a mutex between a non-real-time writer and a `SCHED_FIFO` reader causes priority inversion, while overwriting a single slot in place stalls readers if the writer is preempted mid-copy.

`Param<T>` (`utils/param.hpp`, `impl/utils/param_impl.hpp`) constrains `T` with `ParamValueCpt<T>` (unqualified trivially copyable standard-layout structs, including non-default-constructible types reconstructed via `std::bit_cast<T>`), isolates `version_`, `rejected_count_`, `slots_[0..1]`, `slot_t::seq`/`slot_t::version`, and `slot_t::bytes` on separate 64-byte cache lines, serializes cold-path writers under `write_mtx_`, validates candidates before mutating the inactive slot `(version_ + 1) & 1`, and copies bytes through `details::seqlockAtomicStoreBytes()` / `seqlockAtomicLoadBytes()`. Because each slot carries its own `seq` and `version`, a reader copying the active slot finishes tear-free without spurious retry when a writer concurrently updates the inactive slot, and `fromYAML()` / `tryReloadFromYAML()` integrate directly with `YAMLConfig`.

### URDF 1.0 parser (`utils/urdf_parser`): single XML dependency, logger integration, and strict tree validation

Importing standard robot descriptions on an embedded Linux board requires XML parsing without pulling in ROS runtime libraries, `console_bridge`, or dynamics solvers. Upstream `urdfdomcpp` removes ROS dependencies and targets `tinyxml2`, yet prints diagnostics directly to `std::cout`/`std::cerr`, leaves `parseLink`/`parseMaterial` boolean failures unchecked in `parseURDF`, and leaves `parseRay`/`parseModelState` returning `false` unconditionally.

`utils/urdf_parser` adapts the shallow URDF 1.0 DOM from `ros/urdfdom` and `BenjaminNavarro/urdfdomcpp` (BSD-3-Clause) into a header-only `mar::utils::urdf` namespace (aliased as `mar::urdf`) depending only on `tinyxml2 11.0.0` and `utils/logger.hpp`, keeping `mar::urdf::Link`, `Joint`, and `Rotation` isolated from `mar::tf` in `utils/tf_traits.hpp`:

- **Structured diagnostics**: every warning, default notice, and parse error routes through a caller-supplied `mar::utils::Logger*` (defaulting to `nullptr` for silent parsing so callers do not implicitly initialize the global async logger, and logging under tag `"urdf"` when supplied). Explicit `Rotation::fromXYZW()`/`fromWXYZ()` and `toTFRotation()`/`fromTFRotation()`/`toTFTransform()`/`fromTFTransform()` helpers guard conversions between URDF `(x, y, z, w)` and `mar::tf` Hamilton `(w, x, y, z)` conventions.
- **Fail-fast parsing and topology checks**: `Model::fromString()` and `Model::fromFile()` reject embedded NUL bytes, trailing top-level closing tags via an end-of-document comment marker check, unsupported URDF versions, duplicate top-level names, conflicting inline `<visual><material>` definitions (while reusing identical repeated inline materials across links), undefined material or mimic references, self-mimic and cyclic mimic graphs, missing joint limits, multiple parents, multiple roots, and cyclic link graphs with `ParseError`.
- **Cycle-free ownership**: `Model` owns `links_`, `joints_`, `materials_`, and `root_link_` through `std::shared_ptr`, while each `Link` stores its parent back-reference as a `std::weak_ptr<Link>` (`getParent()`/`setParent()`).

### `CRC`: portable runtime hardware dispatch with zero global ISA flags

Hardware CRC instructions (`SSE4.2`, `PCLMULQDQ`, `AVX-512 VPCLMULQDQ` on x86_64; ARMv8 `+crc` on AArch64) run an order of magnitude faster than byte-by-byte loops, yet enabling them globally with `-mavx512f` or `-march=armv8-a+crc` breaks binaries on older boards.

`utils/crc` compiles each hardware kernel behind function-level `target` attributes and probes CPU support once into a relaxed atomic cache (`__builtin_cpu_supports` on x86_64, `getauxval(AT_HWCAP)` on Linux AArch64). Boards lacking an instruction fall back to deduplicated compile-time `8 x 256` `Slicing-by-8` tables shared across presets with identical `(WidthT, Poly, RefIn)`. `std::is_constant_evaluated()` enables full `constexpr` compile-time evaluation, and `combine()` merges split-buffer checksums without rereading payloads.

### Coordinate transforms (`utils/tf_traits`): contiguous POD storage and compile-time topology

Robotics pipelines on embedded Linux boards require both fast in-process rigid-body math and direct shared-memory exchange across processes. Storing `Translation<Scalar>` (`x, y, z` in meters) and Hamilton `Rotation<Scalar>` (`w, x, y, z`) as plain fields inside `BaseJoint` and laying out unique edges inside composition-based `details::contiguous_pack_t` keeps `Transform<double>` (`56 B`), `Transform<float>` (`28 B`), `StampedTransform<double>` (`64 B`), `StampedTransform<float>` (`40 B` with explicit zero-initialized 4-byte `reserved`), `BaseJoint`, and `TransformTree<ChildTs...>` trivially copyable and standard-layout (`RawPODMessageCpt`). `ScalarCpt` restricts scalars to unqualified `float` and `double` so every stamped payload remains padding-free.

Following ROS REP-0103 (right-handed SI units), ROS REP-0105 (single-parent trees with canonical `Parent -> Child` edges mapping `p_parent = R * p_child + t`), and compile-time frame modeling inspired by [FastTF](https://github.com/qzhhhi/FastTF), each frame inherits CRTP `Link<Derived, Scalar>` and attaches to at most one parent by specializing `Joint<ChildT>` (`FixedJoint<Parent, Child>` or `DynamicJoint<Parent, Child>`, with `NullLink` marking roots). `LCAT<FromT, ToT>` computes the lowest common ancestor at compile time up to `details::kMaxTreeDepth` (`64`), eliminating runtime string hashing and graph search. Multi-hop `lookupTransform()`, `lookupSE3()`, and `cast()` compose edges directly in POD quaternion-vector arithmetic (`Rotation::rotate()`, `Rotation::operator*`, `Transform::inverse()`, `Transform::operator*`), widen mixed `float`/`double` edges via `details::promoteTransform()` with unit renormalization, normalize multi-hop outputs once under `details::kPathNeedsNormalize`, and materialize `manif::SE3<Scalar>` on demand via direct coefficient fills (`details::toSE3Unchecked()`). For the full frame-convention, POD-layout, and multi-hop performance rationale across `utils/tf_traits` and `comm/tf`, see [comm-ipc.md](comm-ipc.md#part-5-cross-process-coordinate-transforms-tf-frame-conventions-compact-pod-and-multi-hop-trade-offs).

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-RT-05`, `R-RT-06`, `R-RT-07`, `R-UTILS-01` through `R-UTILS-09`.

- **Hot path (`noexcept`, lock-free, zero heap)**: `utils/align` helpers, `SPSCQueue` and `MPMCQueue` push/pop, `Seqlock` read/write, `MemPool` `tryAlloc()`/`tryAcquire()`/handle destruction, `PacketBuffer` `tryReserve()`/`commit()`/`discard()`/`tryAcquire()`, `Param<T>` `getVersion()`/`getRejectedCount()`/`read()`/`readIfChanged()`/`tryReadIfChanged()`, `Logger` event submission and `getStats()`, `const YAMLConfig` dot-path `has()`/`isNull()` and scalar `get<T>()`, all `CRC` `compute()`/`init()`/`update()`/`finalize()`/`combine()` calls, `JointKinematics::evaluate()`/`isWithinLimits()` in `utils/urdf_parser`, and `utils/tf_traits` POD accessors and conditional-`noexcept` mutators (`getTransform()`, `getTranslation()`, `getRotation()`, `setTransform()`, `setState()`, `getRawData()`) plus heap-free `lookupSE3()`, `lookupTransform()`, and `cast()` (`noexcept` when `NDEBUG` or `MANIF_NO_DEBUG` is defined, verified with `Eigen::internal::set_is_malloc_allowed(false)` under `EIGEN_RUNTIME_NO_MALLOC`).
- **Cold path (fail-fast)**: Queue/pool/logger initialization, `Param<T>` construction (`fromYAML()`) and serialized updates (`tryUpdate()`, `tryReloadFromYAML()`), `YAMLConfig::fromFile()`/`fromString()`/`set()`/`save()`, `urdf::Model::fromFile()`/`fromString()`, `parseDouble()`, `extractJointKinematics()`, `computeJointTransform()`, and `makeStaticTreeFromURDF()` (concurrent reads on a `const urdf::Model` are thread-safe once constructed), and invalid capacity or alignment configurations throw typed exceptions immediately.

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Dual-queue async logging under `mlockall` | `Logger` configured with `Option::async = true`, `worker_stack_size = 256 KiB`, and a rotating `FileAppender` on a memory-locked board. | High-rate `INFO` traffic saturates `normal_queue` while a real-time thread emits `LOG_ERROR`. | `critical_queue` delivers and `fsync()`s the error record with zero heap allocation while `getStats()` reports exact normal-queue drops. |
| Power-loss-safe calibration persistence | Calibration document opened via `YAMLConfig::fromFile("calib.yaml")`. | Tool updates `sensors.imu.0.bias` via `set()` and calls `save()`. | Strict YAML 1.2 typing rejects invalid types at load time, and `save()` updates the target atomically through temp file, `fsync()`, `rename()`, and parent directory `fsync()`. |

## Usage and public API

Include [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) for all modules at once, or include individual leaf headers. General utility symbols are re-exported one hop into `mar::`; coordinate transforms live under `mar::tf::` and URDF 1.0 types live under `mar::urdf::` (`mar::utils::urdf`).

```cpp
#include "miniawarch/utils/crc.hpp"
#include "miniawarch/utils/logger.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

// 1. YAML 1.2 config load, strict typed read, and atomic save
auto cfg = mar::YAMLConfig::fromString("sensors:\n  imu:\n    rate_hz: 800\n");
const int rate = cfg.get<int>("sensors.imu.rate_hz");
cfg.set("sensors.imu.rate_hz", 1000);

// 2. Hardware-accelerated one-shot and streaming CRC-32C
const char payload[] = "123456789";
const auto sum = mar::crc32c(payload, 9);

// 3. Async logger stats inspection
mar::Logger::Option opts {};
opts.async = true;
mar::Logger logger("app", mar::LogLevel::level::INFO, opts);
const auto stats = logger.getStats();
(void)rate;
(void)sum;
(void)stats;
```

## Implementation

### Alignment, queues, and seqlock

![miniAWARCH lock-free queues and seqlock synchronization](../assets/diagrams/utils-lockfree-primitives.svg)

- **`utils/align`**: `kCacheLineSize` (64 B), `UnsignedIntegerCpt`-constrained `isPow2()` and `isPow2Capacity()`, overflow-checked `alignUp()` and `roundUpPow2()`, and `isAligned()`.
- **`MPMCQueue<DataT, Allocator>`**: power-of-2 bounded ring with per-cell atomic sequence tags, cache-line-isolated read/write indices, `getSize()`, and monotonic `getWritePosition()` for flush barriers.
- **`SPSCQueue<DataT>`**: power-of-2 single-producer single-consumer ring packing immutable `buffer_`/`mask_` onto cache line 0 ahead of `alignas(64)` `wIdx_` and `rIdx_` (`sizeof == 3 * kCacheLineSize`), with `std::launder`-guarded aligned storage, move-aware `pop()` supporting move-only payloads, and `getSize()`.
- **`Seqlock`**: `seqlockWrite()`, `seqlockReadSequential()`, and `seqlockReadLatest()` using `std::atomic_ref` payload copies and up to 16 retry attempts.

### Shared-memory pool (`utils/mempool`) and packet buffer (`utils/packet_buffer`)

- **`MemPool`**: divides 64-byte-aligned memory into `PoolHeader`, `FreeAllocRing` (rotating `idx`), `SlotMetaTable` (64 B/slot: 48-bit `generation` + 64-bit `owners` bitmap), and `SlotData`. Returns 24-byte `WriteHandle` (`getData()`, `getCapacity()`, `getSlot()`, `getGeneration()`, `as<T>()`) and 32-byte `ReadHandle` (`getData()`, `getSize()`, `getOffset()`, `getSlot()`, `getGeneration()`, `getPoolSlotCount()`, `as<T>()`). Pool metadata getters: `getSlotCount()`, `getSlotSize()`, `getSlotStride()`, `getTotalSize()`, `getAlignedSlotStride()`.
- **`PacketBuffer`**: three 64-byte cache lines (`ControlBlock`: config, `head`, `dropped`) followed by `MemPool` and trailing `ring_seq_` / `ring_desc_` arrays (`descDataOffset()` aligns `ring_desc_` to `kCacheLineSize` even for `slot_count < 8`). Exposes `tryReserve()`, `commit()`, `discard()`, `tryAcquire()`, `getHistoryCapacity()`, `getDroppedCount()`, `getPosition()`, `getSlotSize()`, `getSlotCount()`, `getSlotStride()`, and `getRegionSize()`.

### Asynchronous logger (`utils/logger`)

![miniAWARCH dual-queue async logging pipeline](../assets/diagrams/utils-logger-pipeline.svg)

- Fixed-capacity inline `LogEvent` (monotonic + wall microsecond timestamps, cached PID/TID, source location, sequence, inline `host_`/`tag_`/`msg_`, `isTruncated()`).
- Lazy `async_state_` (skipped when `Option::async == false`), `sizeof(Logger) <= 512`, cache-line isolation across `config_slot_t::data`, `async_state_t::running`, and `appender_list_mtx_`, `Acquire-Release` wakeup ordering on `work_seq`/`flush_seq` (with Dekker `seq_cst` preserved on `active_config_slot_`/`readers` and `flush()` reading `flush_seq` before checking `worker_active`), strict `lifecycle_mtx -> appender_call_mtx_ -> appender_list_mtx_` lock ordering preventing use-after-remove during `drainBatch()`, `pthread_atfork` child `fork_epoch` refreshing cached PID/TID and guarding post-fork `start()` (`std::runtime_error`), `flush()`, and `stop()` via `invalidateIfForked()` on atomic `owner_fork_epoch` and `worker_joinable`, page-aligned `worker_stack_size` (`kDefaultWorkerStackSize = 256 KiB`, `getMinWorkerStackSize()`), `Logger::Stats` via `getStats()`, lock-free double-buffered runtime filters, thread-local re-entrant dispatch guard, `ConsoleAppender` (`setColorEnabled()`), buffered rotating `FileAppender`, non-blocking POSIX `TCPAppender` (`Option`, `TCPLogFormat::JSONLine` / `PlainText`, pre-resolved multi-address connect, bounded timeouts, rate-limited reconnect, `getDroppedCount()` / `getWriteErrors()` / `getReconnectCount()` / `isConnected()`), `hexdump()`, and `AssertHook`.

### Validated parameter snapshots (`utils/param`)

Headers: [param.hpp](../../include/miniawarch/utils/param.hpp) and [param_impl.hpp](../../include/miniawarch/impl/utils/param_impl.hpp). Re-exported as `mar::Param` and `mar::ParamValueCpt`.

- `ParamValueCpt<T>`: unqualified, non-array, trivially copyable, standard-layout structs.
- `Param<T>` (`using ValueType = T;`, `using Ptr = std::unique_ptr<Param<T>>;`, `using Validator = std::function<bool(const T&)>;`, non-copyable, non-movable):
  - Construction: `Param(initial, validator)` and `Param::fromYAML(config, parser, validator)` throwing `std::invalid_argument` when the validator rejects the initial snapshot.
  - Lock-free reads (`noexcept`): `getVersion()`, `getRejectedCount()`, `read()`, `read(out_version)`, `readIfChanged(last_version, out)` (`requires std::is_copy_assignable_v<T>`), and `tryReadIfChanged(last_version)`.
  - Serialized cold-path updates: `tryUpdate(candidate)`, `tryUpdate(mutator)`, and `tryReloadFromYAML(config, parser)`, incrementing `rejected_count_` and leaving the active slot untouched on validation rejection.

### YAML configuration (`utils/yaml_parser`)

![miniAWARCH YAML configuration pipeline](../assets/diagrams/utils-yaml-pipeline.svg)

- `YAMLConfig`: `fromFile()`, `fromString()`, `getRoot()`, `getFilePath()`, `getKeys()`, `has()`, `isNull()`, `empty()`, typed `get<T>()` / `set<T>()` (scalars, `.inf`/`-.inf`/`.nan`, `std::string`, `std::vector<T>`, `std::array<T, N>`, `std::optional<T>`, `std::nullopt_t`), `erase()`, `clear()`, `save()`, and `toString()`.

### URDF 1.0 parser (`utils/urdf_parser`)

Headers: [urdf_parser.hpp](../../include/miniawarch/utils/urdf_parser.hpp) and [urdf_parser_impl.hpp](../../include/miniawarch/impl/utils/urdf_parser_impl.hpp).

- **Model and DOM types (`mar::utils::urdf`, aliased as `mar::urdf`)**: `ParseError`, `Version`, `Vector3`, `Rotation` (`x, y, z, w`, `getRPY()`/`setFromRPY()` with gimbal-lock handling, `getInverse()`, quaternion and vector multiplication), `Pose`, `Color`, `Twist`, `Geometry` (`Sphere`, `Box`, `Cylinder`, `Mesh`), `Material`, `Inertial`, `Visual`, `Collision`, `JointDynamics`, `JointLimits`, `JointSafety`, `JointCalibration`, `JointMimic`, `Joint` (`Revolute`, `Continuous`, `Prismatic`, `Floating`, `Planar`, `Fixed`), `Link`, `Model` (`fromString()`, `fromFile()`, `getName()`, `getFilePath()`, `getRoot()`, `getLink()`, `getLinks()`, `getJoint()`, `getJoints()`, `getMaterial()`, `getMaterials()`, `initTree()`, `initRoot()`, `clear()`), `VisualSensor` (`Camera`, `Ray`), `Sensor`, `Time`, `JointState`, and `ModelState`.
- **Standalone helpers**: `parsePose()`, `parseTwist()`, `parseSensor()`, `parseModelState()` (logging errors through `Logger*` and leaving output unchanged on failure), and classic-locale `parseDouble()`.

### URDF-to-TF bridge (`utils/urdf_parser` and `tools/urdf_tf_gen.cpp`)

Headers: [urdf_parser.hpp](../../include/miniawarch/utils/urdf_parser.hpp) and [urdf_parser_impl.hpp](../../include/miniawarch/impl/utils/urdf_parser_impl.hpp); build-time generator: [urdf_tf_gen.cpp](../../tools/urdf_tf_gen.cpp) with XMake rule [urdf_tf.lua](../../xmake/rules/urdf_tf.lua).

- **Build-time topology generation (`urdf_tf_gen` / `miniawarch.urdf_tf`)**: parses `.urdf` files via `urdf_parser.hpp` and emits a minimal C++20 header declaring CRTP `Link` tags (`kName`), `mar::tf::Joint<ChildT>` specializations (`FixedJoint` for `fixed`, `DynamicJoint` for `continuous`, `revolute`, and `prismatic`), and `RootLink`, `StaticTree`, `StaticTf`, `DynamicTree`, and `DynamicTf` aliases. Generated `*_tf_generated.hpp` headers include `miniawarch/comm/tf.hpp`, so targets applying `miniawarch.urdf_tf` require `miniawarch-comm-ipc`. Invalid axes, limits, unsupported joint types (`floating`/`planar`), reserved `mar` / `mar::*` namespaces, and identifier collisions fail at build time.
- **Runtime value loading and kinematics (`mar::urdf` and `mar::tf`)**: `makeStaticTreeFromURDF<ChildTs...>(model)` and `StaticTransform::fromURDF()` validate and populate fixed extrinsic transforms directly from a runtime `mar::urdf::Model`, allowing extrinsic calibration edits without recompiling the topology. `JointKinematics<ScalarT>` caches validated origin, normalized axis, motion type, and limits (checking finiteness after narrowing to `ScalarT`) in a trivially copyable POD so `evaluate(position)` and `isWithinLimits(position)` execute without heap allocation on real-time paths alongside one-shot `computeJointTransform()`.

### Hardware-accelerated CRC (`utils/crc`)

- `CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>` covering 8-, 16-, and 32-bit widths (`CRCWidthCpt`): presets `CRC8`, `CRC8Maxim`, `CRC16CCITT`, `CRC16Modbus`, `CRC32`, `CRC32C`; x86_64 AVX-512 `VPCLMULQDQ` (with explicit `_mm512_zextsi128_si512` state zero-extension) / `PCLMULQDQ` / `SSE4.2` and AArch64 ARMv8 `+crc` runtime dispatch; `constexpr` `Slicing-by-8` fallback; `compute()`, streaming `init()`/`update()`/`finalize()`, and `combine()` (`crc32Combine()`, `crc32cCombine()`).

### Coordinate transforms (`utils/tf_traits`)

Headers: [tf_traits.hpp](../../include/miniawarch/utils/tf_traits.hpp) and [tf_traits_impl.hpp](../../include/miniawarch/impl/utils/tf_traits_impl.hpp). All symbols below live directly in `namespace mar::tf`.

- **Primitives**: `ScalarCpt` (`float`, `double`), `Translation<Scalar>` (`24 B` / `12 B`), Hamilton `Rotation<Scalar>` (`32 B` / `16 B` with `norm()`, overflow-guarded `normalized()`, `inverse()`, `rotate()`, `operator*`, `fromEigen()`, `fromSO3()`, `toEigen()`, `toSO3()`), `Transform<Scalar>` (`56 B` / `28 B` with `normalized()`, `inverse()`, `operator*`, `fromSE3()`, `fromIsometry()`, `toSE3()`, `toSO3()`, `toIsometry()`), and padding-free `StampedTransform<Scalar>` (`64 B` for `double`, `40 B` with explicit `reserved` field for `float`), locked by `static_assert` for `std::is_trivially_copyable_v`, `std::is_standard_layout_v`, and exact `sizeof`.
- **Links and typed poses**: `NullLink` root sentinel and CRTP `Link<LinkT, ScalarT>` providing nested frame-tagged `Pose` constrained by `LinkCpt` and `PoseCpt`.
- **Joints**: `JointType` (`Fixed`, `Dynamic`), `BaseJoint<ParentT, ChildT, Type>` (compile-time write pruning via `requires(kIsDynamic)`), `FixedJoint<ParentT, ChildT>`, `DynamicJoint<ParentT, ChildT>`, primary `Joint<ChildT>` (defaulting `Parent` to `NullLink`), and concepts `RootLinkCpt`, `ChildLinkCpt`, `JointEdgeCpt`, `FixedJointCpt`, `DynamicJointCpt`, `WritableJointCpt`, `StatefulJointCpt`, and `TrackableJointCpt`.
- **Trees, views, and operations**: `TransformTree<ChildTs...>` (backed by `details::contiguous_pack_t`, exposing `kJointCount`, `kIsContiguousPOD`, `kContainsJoint`, `kJointIndex`, `getRawData()`, `getRawByteSize()`, `getJoint()`, `getTransform()`, `getSE3()`, `getTranslation()`, `getRotation()`, `setTransform()`, `setState()`, `forEach()`, `forEachModified()`, `clearModified()`, `lookupSE3()`, `lookupTransform()`, `cast()`, and `asView<SubTreeT>()`), non-owning `TransformTreeView<SourceTreeT, SubTreeT>`, and multi-tree free functions `getTransform()`, `getSE3()`, `lookupSE3()`, `lookupTransform()`, and `cast()` constrained by `ConnectedLinksCpt`, `TransformTreeCpt`, `TreeSubsetCpt`, `TreesContainUniqueEdgeCpt`, and `TreesContainPathCpt`.

## Verification

Covered by [test_align.cpp](../../test/test_align.cpp), [test_mempool.cpp](../../test/test_mempool.cpp), [test_packet_buffer.cpp](../../test/test_packet_buffer.cpp), [test_param.cpp](../../test/test_param.cpp), [test_logger.cpp](../../test/test_logger.cpp), [test_yaml_parser.cpp](../../test/test_yaml_parser.cpp), [test_urdf_parser.cpp](../../test/test_urdf_parser.cpp), [test_urdf_tf.cpp](../../test/test_urdf_tf.cpp), [test_crc.cpp](../../test/test_crc.cpp), and [test_tf_traits.cpp](../../test/test_tf_traits.cpp):

- Alignment/overflow bounds, `SPSCQueue` three-cache-line `static_assert` layout and move-only `pop()`, queue concurrency, 48-bit generation ABA rejection, and zero-leak multi-threaded pool stress.
- `Param<T>` compile-time `ParamValueCpt` and `noexcept` traits, non-default-constructible POD round-trips, validator acceptance/rejection and `getRejectedCount()`, `fromYAML()` / `tryReloadFromYAML()`, `readIfChanged()` / `tryReadIfChanged()`, in-place mutator updates, and multi-writer/multi-reader tear-free monotonic version stress.
- `PacketBuffer` cache-line layout, 64-byte `ring_desc_` alignment across `slot_count < 8`, control-block metadata checks, concurrent overwrite retries, and drop accounting.
- Logger compile-time stripping, critical-queue isolation, `sizeof(Logger) <= 512`, sync-mode zero-queue allocation, `pthread_getattr_np` stack verification, deadlock guards, rotating file output, and loopback `TCPAppender` (`JSONLine` NDJSON escaping, `PlainText`, offline drop accounting, delayed server start and auto-reconnect, and async concurrent stress).
- YAML 1.2 anchor/alias expansion, `VALNIL` overwrite clearing, auto compaction, atomic `save()`, and concurrent lock-free `const` reads.
- URDF 1.0 version and classic-locale whitespace-trimmed number checks, `Rotation` gimbal-lock RPY round-trips and non-finite/subnormal guards, full `Model::fromString()`/`fromFile()` link/joint/material/geometry/inertial/mimic wiring, repeated inline material deduplication and conflict rejection, weak parent back-link cleanup, fail-fast rejection of malformed XML, duplicates, undefined references, self/cyclic mimic chains, and cyclic link graphs, `parseSensor()`/`parseModelState()`, `Logger` `"urdf"` routing and `nullptr` silence, and concurrent `const Model` reads.
- URDF-to-TF code generation (`urdf_tf_gen` via `miniawarch.urdf_tf`), `makeStaticTreeFromURDF()` and `StaticTransform::fromURDF()`, runtime extrinsic updates without recompiling topology, oblique-axis `Continuous`/`Revolute` and `Prismatic` kinematics verified against `Eigen::Isometry3d`, `float`/`double` precision consistency, limit validation, wire `packTransformBatch()` round-trips, and fail-fast rejection of topology mismatches, zero axes, inverted limits, non-finite coordinates, and unsupported joint types.
- Exhaustive CRC backend cross-checks across all lengths and unaligned offsets against byte-by-byte references, `constexpr` vectors, asymmetric reflection, and `combine()`.
- Contiguous POD layout and `RawPODMessageCpt` verification for `Translation`, `Rotation`, `Transform`, `StampedTransform`, `Joint`, and `TransformTree`; direct `Blackboard` POD round-trips; compile-time `LCAT` and empty-pack concept checks; POD quaternion-vector rotation/inversion/composition and overflow-safe `Rotation::normalized()`; `manif::SE3` and `Eigen::Isometry` round-trips; typed `Pose` `cast()`; mixed `float`/`double` precision promotion; `TransformTreeView` subset views; stateful and trackable joints; debug unit-quaternion assertions; and active `Eigen::internal::set_is_malloc_allowed(false)` checks under `EIGEN_RUNTIME_NO_MALLOC`.
