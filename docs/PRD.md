# miniAWARCH product requirements document

`miniAWARCH` is a lightweight C++20 real-time robotics framework for resource-constrained embedded Linux boards, providing zero-copy inter-process communication, deterministic real-time runtime building blocks, and generic peripheral hardware abstractions. This document defines product positioning, target platforms and dependencies, system-wide engineering requirements, layered functional requirements and acceptance criteria, and release milestones. For internal module pipelines and memory layouts, see [Layered architecture and design](ARCHITECTURE.md).

> [!NOTE]
> `miniAWARCH` is at version `0.0.1-alpha`. Implementation statuses in this document reflect the current repository state and planned release phases.

## Product definition and scope

### Target users and deployment scenarios

`miniAWARCH` serves embedded C++ developers and robotics engineering teams building applications on resource-constrained Linux single-board computers. Primary workloads include:

- **On-board multi-process data exchange**: Low-latency, zero-copy publishing and subscribing of sensor streams, state estimates, and actuator commands across independent Linux processes.
- **High-frequency sensing and closed-loop control**: Deterministic periodic control loops with bounded scheduling jitter and explicit overrun reporting.
- **Headless field recording and remote telemetry**: Local log recording to SD cards or eMMC storage with controlled write amplification, serial console diagnostics, and network telemetry through `zenoh-pico` for external visualization tools such as `PlotJuggler`, `Foxglove`, `rqt`, and `awakelion-viewer`.
- **Multi-device batch testing**: Concurrent observation of topics and structured logs from multiple boards connected to one workstation using hierarchical `<namespace>/<topic>` and `<hostname>/<topic>` paths.
- **Peripheral driver integration**: Portable access to standard Linux peripheral buses for downstream sensor and actuator adapters.

### Framework generality and isolation boundaries

Core headers under `include/miniawarch/` contain generic Linux mechanisms and runtime abstractions. Hardware pinouts, board vendor SDK symbols, sensor part numbers, robot morphologies, control laws, and third-party visualization plugins live in external board adapters or downstream application repositories.

Any proposal to add or modify core APIs under `include/miniawarch/` in response to an application scenario passes four design checks defined in [AGENTS.md](../AGENTS.md):

1. Two-column decomposition separating generic framework mechanisms from scenario-specific logic.
2. Interface simplicity, cross-scenario reuse, and ergonomics review.
3. Cross-checking against three structurally distinct embedded scenarios.
4. Core boundary enforcement keeping core headers free of domain nouns, vendor SDK symbols, and fixed topologies.

## Target platforms and dependencies

### Runtime environments

| Platform | Role | Kernel requirement |
| --- | --- | --- |
| `aarch64` Linux | Primary embedded target deployment | Runs on standard Linux kernels; `PREEMPT_RT` is recommended when scheduling `rt_thread` workloads. |
| `x86_64` Linux | Host development, unit and multi-process testing, cross-compilation | Standard Linux kernel; Windows hosts are supported via WSL2 or Linux containers. |

### Toolchain and third-party dependencies

| Category | Requirement | Scope |
| --- | --- | --- |
| Build system | `xmake >= 2.9.8` | Configured in [xmake.lua](../xmake.lua) under namespace `fosu-awakelion`. |
| Compiler | GCC or Clang supporting `C17` and `C++20` | Cross-compilation targets `aarch64-linux-gnu`. |
| System libraries | `pthread`, `rt`, `m`, `dl` | Standard POSIX Linux runtime libraries. |
| Package repositories | `awakelion-xmake-repo` and `xmake-repo` | Pinned versions `eigen 5.0.0`, `rapidyaml 0.16.0`, `flatbuffers v25.12.19`, and `gtest 1.17.0` for tests. |
| Schema compiler and traits generator | `flatc` and `tools/fbs_traits_gen.cpp` | `xmake` fetches `flatbuffers v25.12.19` automatically; `rule("miniawarch.flatbuffers")` compiles `.fbs` schemas into `*_generated.h` and `*_traits.hpp` using `flatc` and `tools/fbs_traits_gen.cpp`. |
| Remote transport | `zenoh-pico` (required dependency, Phase 1) | Wrapped in C++ classes reusing local shared-memory topic names and payload paths for zero-copy remote observation. |

## Real-time and engineering requirements

Every module in `miniAWARCH` satisfies the following system-wide requirements:

| Requirement area | Engineering requirement |
| --- | --- |
| Real-time hot paths | Publishing, subscribing, log submission, and periodic waiting stay lock-free, free of heap allocation, `noexcept`, and separated onto 64-byte cache lines wherever atomic counters are shared across threads or processes. |
| Latest-wins broadcast semantics | Local IPC topics deliver the newest committed frame to independent subscribers, letting each reader run at its own pace. |
| Cold-path fail-fast validation | Configuration parsing, system calls, and protocol consistency checks fail immediately during initialization with typed exceptions. |
| Power-loss-safe persistence | Configuration saving writes a sibling temporary file, flushes with `fsync()`, replaces the target atomically with `rename()`, and calls `fsync()` on the parent directory. Critical log events (`ERROR` and above) flush to storage with `fsync()`. |
| Explicit drop and overrun visibility | Saturated memory pools, full logger rings, and periodic deadline overruns report losses explicitly through return values, structured `TickInfo` values, and monotonic atomic counters. |
| Memory-lock compatibility | Real-time data structures use fixed-capacity inline storage. Asynchronous worker threads support bounded thread memory reservation for processes using `mlockall`. |
| Code and API consistency | Public types use `PascalCase`, public methods use `camelCase`, private members use `snake_case_`, internal types use `snake_case_t`, and layout and lock-free guarantees are verified with compile-time assertions. |

## Functional requirements by layer

Dependencies flow upward through four layers: `miniawarch-al` -> `miniawarch-utils` -> `miniawarch-comm` -> `miniawarch-core`. Detailed module pipelines and internal layouts are documented in [Layered architecture and design](ARCHITECTURE.md).

### OSAL and HAL layer `miniawarch-al`

| Module | Status | Functional requirements and acceptance criteria |
| --- | --- | --- |
| `osal/shm` | Implemented | Provide RAII `SHM<SHMType>` covering POSIX `/dev/shm`, file-backed persistent, and `memfd_create()` size-sealed anonymous mappings with `SHMOpenMode` modes, ownership and creation queries, automatic stale segment recovery for crashed publishers, and unit plus multi-process tests. |
| `osal/time` | Implemented | Provide 8-byte saturating `Duration`, compile-time isolated monotonic and wall-clock time points, lossless POSIX `timespec` round-trips across 64-bit bounds, signal-safe sleep and spin functions, phase-locked `PeriodicTimer` returning `TickInfo` with O(1) missed-tick advancement, and `Stopwatch`. |
| `osal/rt_thread` and threads | Planned (Phase 1) | Provide regular and real-time thread abstractions supporting `SCHED_FIFO` priority, CPU affinity pinning, memory locking, and configurable thread memory reservation reusable by logging and runtime layers. |
| `osal/event` | Planned (Phase 1) | Provide event notification and timed waiting accepting `MonotonicTimePoint` absolute deadlines and `Duration` timeout overloads. |
| `hal` | Planned (Phase 3) | Provide generic Linux peripheral abstractions (`gpio`, `pwm`, `spi`, `uart`) over standard kernel interfaces. |

### Utilities layer `miniawarch-utils`

| Module | Status | Functional requirements and acceptance criteria |
| --- | --- | --- |
| `align`, `mpmc_queue`, `spsc_queue`, `seqlock` | Implemented | Provide unified 64-byte cache-line and overflow-checked power-of-2 alignment helpers (`utils/align.hpp`), lock-free `MpmcQueue` and `SpscQueue`, and single-writer multi-reader `Seqlock` synchronization mechanisms. |
| `utils/mempool` | Implemented | Provide a fixed-size cross-process reference-counted shared-memory pool over 64-byte-aligned memory with `PoolHeader`, `FreeSlotRing`, `SlotMetaTable`, `SlotData`, RAII `WriteHandle` and 32-byte slice-aware `ReadHandle` (`(offset, size)`), and unit plus multi-process tests. |
| `utils/logger` | Implemented | Provide zero-heap dual-queue asynchronous logging with fixed-capacity inline `LogEvent`, bounded page-aligned POSIX worker stack reservation (`pthread_attr_setstacksize`, `mlockall`-compatible), skipped `MpmcQueue` ring allocation in synchronous mode, compact inline `sizeof(Logger) <= 512` footprint, structured `Logger::Stats` drop/completion diagnostics, lock-free double-buffered runtime filters, compile-time level stripping, `ConsoleAppender`, buffered rotating `FileAppender` with `fsync()`, `hexdump()`, and `AssertHook`. |
| `utils/yaml_parser` | Implemented (Phase 2 extension) | Provide thread-safe `YamlConfig` over `rapidyaml 0.16.0` supporting concurrent reads, exclusive writes, dot-path traversal, strict typed conversions, strong-exception-safe hot reload, power-loss-safe atomic saving, and unlocked re-entrant `onChange()` callbacks. Phase 2 adds a lock-free double-buffered atomic snapshot structure for real-time loops. |
| `utils/crc` | Implemented | Provide header-only hardware-accelerated and compile-time `constexpr` `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>` covering 8-, 16-, and 32-bit standard algorithms (`Crc8`, `Crc8Maxim`, `Crc16Ccitt`, `Crc16Modbus`, `Crc32`, `Crc32c`), runtime CPU dispatch across x86_64 (`AVX-512` `VPCLMULQDQ`, `PCLMULQDQ`, `SSE4.2`) and AArch64 (`ARMv8 +crc`) without global ISA flags, Slicing-by-8 fallback, one-shot helpers, streaming `init()`/`update()`/`finalize()`, and `combine()` (`crc32Combine`, `crc32cCombine`). |
| `utils/eigen`, `utils/tf` | Planned (Phase 2) | Provide fixed-size SIMD matrix helpers built on `eigen 5.0.0` and rigid-body coordinate transform utilities. |

### Communication layer `miniawarch-comm`

| Module | Status | Functional requirements and acceptance criteria |
| --- | --- | --- |
| `comm/layout`, `comm/serializer`, `tools/fbs_traits_gen`, and `utils/packet_buffer` | Implemented | Define the 256-byte `TopicHeader` (`kVersion = 3`, `ChannelMode`, `serializer_id`, `capacity`), `RawPodMessage`/`RawVariable`/`is_raw_variable_v`, `channel_mode_v`/`getChannelMode`, `GetFullyQualifiedName()`-aware `TypeTag`, and `<namespace>/<topic>` encoding in `comm/layout.hpp`. Implement zero-heap FlatBuffers (`v25.12.19`) in-slot serialization (`FixedSlotAllocator`, `SerializerTraits<MsgT>`, `FlatBuffersNativeTable` automatic specialization, `FlatBuffersTableMeta`, `Serializer<MsgT>`, `tryView`) in `comm/serializer.hpp`. Provide `tools/fbs_traits_gen.cpp` and `rule("miniawarch.flatbuffers")` to generate `*_traits.hpp` from `.bfbs` schemas. Implement `PacketBuffer` (`kVersion = 3`) with a three-cache-line control block packing `(offset, size)` slices, `commit()`, `discard()`, and drop counts using `MemPool::WriteHandle` and `MemPool::ReadHandle`. |
| `comm/ipc` | Implemented | Built on CRTP bases `BasePublisher` and `BaseSubscriber`, provide compile-time tri-channel POSIX shared-memory pub/sub routed via `layout::getChannelMode<MsgT>()`: inline `/dev/shm` seqlock ring (`Inline`) for small fixed POD (`<= 64` bytes), `PacketBuffer` plus `MemPool` (`RawPool`) for large fixed and variable-length POD, and `SerializedPool` for FlatBuffers-serialized non-POD C++ messages. Expose `publish()`, `subscribe()`, `tryLoan()`, `tryBorrow()`, and error counters with compile-time API pruning, protocol validation, stale recovery, O(1) late joining, and multi-process tests. |
| `comm/base_synchronizer` and `comm/ipc` synchronizers | Implemented | Provide CRTP `BaseSynchronizer` with `TimestampTraits` (supporting public fields and `const` `timestamp_ns()`/`timestamp_us()`/`timestamp()` accessor methods), `SynchronizerLike`/`TrySyncSynchronizerLike` concepts, and `SubscriberLike` `poll()`/`pollAndSync()` integration, backed by zero-allocation `SeamSynchronizer` (IEEE RTSS 2023 optimal bounded-disparity SEAM) and `LatestTimeSynchronizer` (ROS 2 `LatestTime` online EMA rate tracking, late-pivot failover, and zero-order hold). |
| `comm/msg` | Implemented | Provide built-in FlatBuffers schemas (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`) under `include/miniawarch/comm/msg/` compiled by `miniawarch-comm-msgs` into `miniawarch/comm/msg/*_generated.h` and `*_traits.hpp`, with full header, CMake (`miniAWARCHConfig.cmake`, `*Targets.cmake`), and `pkg-config` (`.pc`) export during `xmake install`. |
| `comm/web` | Planned (Phase 1) | Wrap `zenoh-pico` C++ clients and bridges reusing local shared-memory topic names and payload paths for external visualization tools, and provide `IpcLogAppender` forwarding structured `LogEvent` records with namespace or hostname prefixes. |
| `comm` real-time extensions | Planned (Phase 1) | Provide `rt_publisher.hpp` and `rt_subscriber.hpp`. |

### Core runtime layer `miniawarch-core`

| Module | Status | Functional requirements and acceptance criteria |
| --- | --- | --- |
| `core` | Planned (Phase 2) | Compose `osal`, `utils`, and `comm` layers into `Node`, `RtNode`, `Executor`, and `Lifecycle` with deterministic periodic execution and lock-free parameter reconfiguration. |

## Build, packaging, and verification requirements

### Build system and packaging

- **Command-line build options**: [xmake.lua](../xmake.lua) provides three command-line build options: `--target_cpu`, `--sysroot`, and `--static_link`. Standard messages, runnable examples, and test suites are selected through `xmake` targets.
- **Debug build profile**: Debug mode (`xmake f -m debug`) compiles with `-g` and `-O0`.
- **Downstream consumption**: Support three integration paths:
  1. Direct package consumption via `awakelion-xmake-repo` (`add_requires("miniawarch")`).
  2. CMake consumption via `xrepo-cmake` (`xrepo_package("miniawarch")`).
  3. Prefix installation via `xmake install -o <prefix>` exporting public headers, `*Config.cmake`, and `.pc` files.

### Verification and continuous integration

- **Header self-containment**: Every public and implementation header compiles standalone under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`.
- **Automated GoogleTest suites**: Test sources under `test/*.cpp` share [test/utils.hpp](../test/utils.hpp), register automatically as `miniawarch-test-*` targets in group `tests`, build with `xmake build -g tests`, and execute with `xmake test -g tests -v`.
- **Sanitizer and concurrency matrix**: GitHub Actions ([ci.yml](../.github/workflows/ci.yml)) builds and runs all test targets on `ubuntu-22.04` and `ubuntu-24.04` in `release`, `debug`, and AddressSanitizer + UndefinedBehaviorSanitizer modes on every push and pull request to `main`. Concurrency-sensitive modules are also verified under ThreadSanitizer and multi-process test scenarios.
- **Runnable examples and ReadTheDocs**: Provide two-process `Imu` shared-memory publish and subscribe binaries under `examples/` in Phase 1, followed by periodic `Node` execution and `zenoh-pico` telemetry bridge examples. Close Phase 2 with ReadTheDocs hosting both the generated API reference and a practical cookbook featuring an accessible `comm` pipeline walkthrough.

## Release roadmap and milestones

1. **Phase 1 · Communication and infrastructure**
   - Implement remaining `osal` modules (regular threads, `rt_thread`, and `event`).
   - Complete `zenoh-pico` C++ wrappers, `IpcLogAppender`, `rt_publisher`/`rt_subscriber`, zero-copy topic bridging, and runnable `examples/` targets.
2. **Phase 2 · Host framework, math, and ReadTheDocs**
   - Implement `utils/eigen` and `utils/tf` to support perception and VIO communication pipelines on Linux hosts.
   - Implement `miniawarch-core` node lifecycle management and executor scheduling, plus the lock-free double-buffered atomic parameter reconfigure channel bridging `YamlConfig::onChange` to real-time loops.
   - Publish complete ReadTheDocs documentation combining the API reference with a concise cookbook of runnable examples, centered on an accessible `comm` pipeline walkthrough.
3. **Phase 3 · Generic Linux HAL and target board validation**
   - Implement generic Linux `hal` peripheral interfaces (`gpio`, `pwm`, `spi`, `uart`).
   - Complete end-to-end deployment and timing verification on ARM64 Cortex-A hardware targets, including the SG2002-based LicheeRV Nano and Galaxy-Pi.
4. **Phase 4 · Architecture expansion**
   - Extend build, toolchain, and runtime verification to 32-bit ARM and RISC-V Linux targets.

## Next steps

- [miniAWARCH overview](../README.md)
- [Layered architecture and design](ARCHITECTURE.md)
- [Set up the development environment](DEV_SETUP.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [View changelog](../CHANGELOG.md)
