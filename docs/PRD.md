# miniAWARCH product requirements document

On a resource-constrained Linux board, acquisition, estimation, control, and recording can run in separate processes and share the same frames. The [architecture guide](ARCHITECTURE.md) explains how each process accesses the data and how long the frames remain available.

> [!NOTE]
> `miniAWARCH` is at version `0.0.1-alpha`. Implementation statuses in this document reflect the current repository state and planned release phases.

## Product definition and scope

### Target users and deployment scenarios

`miniAWARCH` serves embedded C++ developers and robotics engineering teams building applications on resource-constrained Linux single-board computers. Primary workloads include:

- **On-board multi-process data exchange**: Low-latency, zero-copy publishing and subscribing of sensor streams, state estimates, and actuator commands across independent Linux processes.
- **High-frequency sensing and closed-loop control**: An estimator integrates successive samples. A periodic controller reads the latest state. Applications track skipped samples, sample age, scheduling jitter, and missed periods separately.
- **Headless field recording and remote telemetry**: Batch and rotate logs on SD cards or eMMC storage and send diagnostics to a serial console. Phase 1 includes a `zenoh-pico` bridge that borrows local frames and forwards topics and logs to `PlotJuggler`, `Foxglove`, `rqt`, and `awakelion-viewer`.
- **Multi-device batch testing**: Concurrent observation of topics and structured logs from multiple boards connected to one workstation using hierarchical `<namespace>/<topic>` and `<hostname>/<topic>` paths.
- **Peripheral driver integration**: Portable access to standard Linux peripheral buses for downstream sensor and actuator adapters.

### Framework generality and isolation boundaries

Core headers under `include/miniawarch/` contain generic Linux mechanisms and runtime abstractions. Hardware pinouts, board vendor SDK symbols, sensor part numbers, robot morphologies, control laws, and third-party visualization plugins live in external board adapters or downstream application repositories.

| Framework responsibility | Application or board adapter responsibility |
| --- | --- |
| Manage mappings, slots, and handles. Report publish results and skipped commits. | Size buffers using peak rates, the longest read interval, frame sizes, and the memory budget. Decide how to handle missing samples. |
| Group samples by timestamp or arrival time and enforce configured limits. | Select clocks, allowed timestamp spread, timeouts, maximum age, and expiry policies. |
| Check publisher status, reconnect to a named topic, and reclaim abandoned references. | Schedule maintenance and decide when to pause, resume, or reinitialize processing. |
| Wrap Linux calls and report timing deviations and runtime errors. | Configure pins, use vendor SDKs, and own device selection, control laws, and visualization plugins. |

Proposals for application-driven changes to `include/miniawarch/` pass four checks defined in [AGENTS.md](../AGENTS.md):

1. List framework mechanisms and application-specific logic in two columns and obtain user confirmation before coding.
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

Under the expected load on the target board, record scheduled wakeup, actual wakeup, capture, and consumption times. Use a common time base and unit to measure scheduling jitter, sample age, and communication latency separately. Check tail latency and missed deadlines against application requirements.

| Requirement area | Engineering requirement |
| --- | --- |
| Periodic operations | For each message type and operation used in a real-time loop, verify that publishing, subscribing, log submission, and periodic waits are lock-free, free of heap allocation, and `noexcept`. Isolate independently updated counters on 64-byte cache lines. Unpacking a FlatBuffers object with dynamic fields can allocate. A reader can inspect a verified table view in place. |
| Delivery order | Each subscriber tracks its own position. `Latest` reads the newest commit. `Sequential` reads retained messages in order. Count skipped commits at the subscriber and failed publications at the publisher. |
| Recovery time | Schedule reconnection, subscriber reclamation, and final release of detached mappings outside periodic operations. Budget for detection, publisher initialization, the next maintenance check, remapping, and the first successful read. |
| Cold-path fail-fast validation | Configuration parsing, system calls, and protocol consistency checks fail immediately during initialization with typed exceptions. |
| Power-loss-safe persistence | Configuration saving writes a sibling temporary file, flushes with `fsync()`, replaces the target atomically with `rename()`, and calls `fsync()` on the parent directory. Critical log events (`ERROR` and above) flush to storage with `fsync()`. |
| Explicit drop and overrun visibility | Saturated memory pools, full logger rings, and periodic deadline overruns report losses explicitly through return values, structured `TickInfo` values, and monotonic atomic counters. |
| Memory-lock compatibility | Real-time data structures use fixed-capacity inline storage. Asynchronous worker threads support bounded thread memory reservation for processes using `mlockall`. |
| Code and API consistency | Public types use `PascalCase`, public methods use `camelCase`, private members use `snake_case_`, internal types use `snake_case_t`, and layout and lock-free guarantees are verified with compile-time assertions. |

## Functional requirements by layer

`miniawarch-comm` depends on `miniawarch-al` and `miniawarch-utils`. The planned `miniawarch-core` runtime will combine the three layers for scheduling, node lifecycles, and periodic execution. Independent Linux processes can use IPC directly. See [layer boundaries and dependencies](ARCHITECTURE.md#layer-boundaries-and-dependencies).

### OSAL and HAL layer `miniawarch-al`

| Module | Status | Functional requirements and acceptance criteria |
| --- | --- | --- |
| `osal/shm` | Implemented | Provide RAII `SHM<SHMType>` covering POSIX `/dev/shm`, file-backed persistent, and `memfd_create()` size-sealed anonymous mappings with `SHMOpenMode` modes, ownership and creation queries, automatic stale segment recovery for crashed publishers, and unit plus multi-process tests. |
| `osal/time` | Implemented | Provide 8-byte saturating `Duration`, compile-time isolated monotonic and wall-clock time points, lossless POSIX `timespec` round-trips across 64-bit bounds, signal-safe sleep and spin functions, phase-locked `PeriodicTimer` returning `TickInfo` with O(1) missed-tick advancement, and `Stopwatch`. |
| `osal/rt_thread` and threads | Planned (Phase 1) | Provide regular and real-time thread abstractions supporting `SCHED_FIFO` priority, CPU affinity pinning, memory locking, and configurable thread memory reservation reusable by logging and runtime layers. |
| `osal/event` | Implemented | Provide RAII Linux `eventfd` notification (`Event` in `Nonblock` coalescing and `Semaphore` unit-consumption modes, explicit-mode `adoptFd(fd, mode)`, `duplicate()`, `SCM_RIGHTS` `sendTo()`/`receiveFrom()` with validated `EventTransferHeader`, `errno`-preserving async-signal-safe `notify()`, `reset()`, and `MonotonicTimePoint`/`Duration` timed waits) and fixed-capacity zero-allocation `ppoll(2)` multiplexing (`WaitSet<MaxEntries>`) with multi-thread, signal, and multi-process tests. |
| `hal` | Planned (Phase 3) | Provide generic Linux peripheral abstractions (`gpio`, `pwm`, `spi`, `uart`) over standard kernel interfaces. |

### Utilities layer `miniawarch-utils`

| Module | Status | Functional requirements and acceptance criteria |
| --- | --- | --- |
| `align`, `mpmc_queue`, `spsc_queue`, `seqlock` | Implemented | Provide unified 64-byte cache-line and overflow-checked power-of-2 alignment helpers (`utils/align.hpp`), lock-free `MpmcQueue` and `SpscQueue`, and single-writer multi-reader `Seqlock` synchronization mechanisms. |
| `utils/mempool` | Implemented | Version 3 lays out `PoolHeader`, `FreeAllocRing`, `SlotMetaTable`, and `SlotData` in 64-byte-aligned memory. Allocation starts at a rotating start index `idx`. Each slot records its generation and owners. Each mapping counts its own borrows. `WriteHandle` and the 32-byte `ReadHandle` with `(offset, size)` release references on destruction. Unit and multi-process tests check concurrent borrows, generations, and recovered capacity. |
| `utils/logger` | Implemented | Provide zero-heap dual-queue asynchronous logging with fixed-capacity inline `LogEvent`, bounded page-aligned POSIX worker stack reservation (`pthread_attr_setstacksize`, `mlockall`-compatible), skipped `MpmcQueue` ring allocation in synchronous mode, compact inline `sizeof(Logger) <= 512` footprint, structured `Logger::Stats` drop/completion diagnostics, lock-free double-buffered runtime filters, compile-time level stripping, `ConsoleAppender`, buffered rotating `FileAppender` with `fsync()`, `hexdump()`, and `AssertHook`. |
| `utils/yaml_parser` | Implemented (Phase 2 extension) | Provide thread-safe `YamlConfig` over `rapidyaml 0.16.0` supporting concurrent reads, exclusive writes, dot-path traversal, strict typed conversions, strong-exception-safe hot reload, power-loss-safe atomic saving, and unlocked re-entrant `onChange()` callbacks. Phase 2 adds a lock-free double-buffered atomic snapshot structure for real-time loops. |
| `utils/crc` | Implemented | Provide header-only hardware-accelerated and compile-time `constexpr` `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>` covering 8-, 16-, and 32-bit standard algorithms (`Crc8`, `Crc8Maxim`, `Crc16Ccitt`, `Crc16Modbus`, `Crc32`, `Crc32c`), runtime CPU dispatch across x86_64 (`AVX-512` `VPCLMULQDQ`, `PCLMULQDQ`, `SSE4.2`) and AArch64 (`ARMv8 +crc`) without global ISA flags, Slicing-by-8 fallback, one-shot helpers, streaming `init()`/`update()`/`finalize()`, and `combine()` (`crc32Combine`, `crc32cCombine`). |
| `utils/eigen`, `utils/tf` | Planned (Phase 2) | Provide fixed-size SIMD matrix helpers built on `eigen 5.0.0` and rigid-body coordinate transform utilities. |

### Communication layer `miniawarch-comm`

| Module | Status | Functional requirements and acceptance criteria |
| --- | --- | --- |
| `comm/layout` | Implemented | The 256-byte `TopicHeader` (`kVersion = 4`) records `ChannelMode`, `serializer_id`, `capacity`, topic state, and subscriber registrations. Provide `RawPodMessageCpt`, `RawVariable`, `is_raw_variable_v`, `channel_mode_v`, `getChannelMode`, `TypeTag` with `GetFullyQualifiedName()` support, and `<namespace>/<topic>` encoding. |
| `comm/serializer` and `tools/fbs_traits_gen` | Implemented | Encode `FlatBuffers v25.12.19` messages in preallocated slots with `FixedSlotAllocator`, `SerializerTraits<MsgT>`, automatic `FlatBuffersNativeTableCpt` specialization, `FlatBuffersTableMeta`, `Serializer<MsgT>`, and `tryView`. `tools/fbs_traits_gen.cpp` and `rule("miniawarch.flatbuffers")` generate `*_traits.hpp` from `.bfbs` schemas. |
| `utils/packet_buffer` | Implemented | `PacketBuffer` version 4 isolates configuration, publish progress, and drops on three 64-byte lines. A ring after the pool stores sequence numbers and 24-byte descriptors. `commit()` records the slot, generation, and `(offset, size)`. `discard()` releases abandoned writes. Both endpoints reuse `MemPool::WriteHandle` and `MemPool::ReadHandle`. |
| `comm/ipc` | Implemented | Built on CRTP bases `BasePublisher` and `BaseSubscriber`, provide compile-time tri-channel POSIX shared-memory pub/sub routed via `layout::getChannelMode<MsgT>()`: inline `/dev/shm` seqlock ring (`Inline`) for small fixed POD (`<= 64` bytes), `PacketBuffer` plus `MemPool` (`RawPool`) for large fixed and variable-length POD, and `SerializedPool` for FlatBuffers-serialized non-POD C++ messages. Expose `publish()`, `subscribe()`, `tryLoan()`, `tryBorrow()`, and error counters with compile-time API pruning, protocol validation, stale recovery, O(1) late joining, and multi-process tests. |
| `comm/base_synchronizer` and `comm/ipc` synchronizers | Implemented | CRTP `BaseSynchronizer` provides `TimestampTraits` for fields and `const` accessors (`timestamp_ns()`, `timestamp_us()`, `timestamp()`), `SynchronizerLikeCpt` and `TrySyncSynchronizerLikeCpt` concepts, and `SubscriberLikeCpt` polling via `poll()` and `pollAndSync()`. `SEAMSynchronizer` implements the IEEE RTSS 2023 optimal bounded-disparity SEAM algorithm. `LatestTimeSynchronizer` uses ROS 2 `LatestTime` online EMA rate estimation, trigger failover, and zero-order hold. Both algorithms use fixed storage. |
| `comm/msg` | Implemented | Provide built-in FlatBuffers schemas (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`) under `include/miniawarch/comm/msg/` compiled by `miniawarch-comm-msgs` into `miniawarch/comm/msg/*_generated.h` and `*_traits.hpp`, with full header, CMake (`miniAWARCHConfig.cmake`, `*Targets.cmake`), and `pkg-config` (`.pc`) export during `xmake install`. |
| `comm/web` | Planned (Phase 1) | Wrap `zenoh-pico` C++ clients and bridges reusing local shared-memory topic names and payload paths for external visualization tools, and provide `IpcLogAppender` forwarding structured `LogEvent` records with namespace or hostname prefixes. |
| `comm` real-time extensions | Planned (Phase 1) | Provide `rt_publisher.hpp` and `rt_subscriber.hpp`. |

#### Acceptance criteria for process failures and consecutive sampling

| Priority | Exercise | Expected result |
| --- | --- | --- |
| P0 | Keep the same subscriber process and object alive through repeated publisher restarts. | After each successful `tryReconnect()`, the subscriber receives new frames. Existing handles still read the original frames. An incompatible type or protocol returns `ContractMismatch`. |
| P0 | Have several processes borrow one frame. Terminate one and suspend another. Then terminate seven processes holding distinct older frames in an eight-slot pool. | `cleanupDeadSubscribers()` preserves the suspended subscriber's reference. In the second case, once the publisher releases history references, all seven cleared slots can be loaned simultaneously. |
| P0 | Stop one input with pools of depth 2, 4, and 8. Keep publishing on the remaining topics. | Call SEAM `trySync()` or LatestTime `syncAll()` each round and release application results promptly. Other publishers continue while matching waits. SEAM queues at most six handles per eight-slot input. |
| P1 | Interrupt an input after its first sample, change rates, and then stop all inputs. | `setPivotTimeout<I>()` limits trigger eligibility and `setMaxAge<I>()` limits reuse. A sample is valid at the age boundary. Later input or `pruneExpired(now)` removes it beyond that boundary. Missing samples pause output. |
| P1 | Attach two subscribers before sampling. After both read sequence 9, publish 10 through 14. Then exceed retention. | While retained, `Sequential` reads 10 through 14 in order. `Latest` reads 14 with `missed = 4`. Check `missedCount()` against actual gaps after overwrite. The first delivery after reconnection sets `reconnected`. |

Applications that need every sample size buffers for the peak rate and longest read interval and check [delivery gaps](ARCHITECTURE.md#read-successive-samples-and-identify-gaps). One inline slot is in use during a concurrent write. Pools retain at most `depth - 1` frames. Other subscribers can force early eviction. Use capture timestamps to detect gaps across publisher restarts.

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
- **Sanitizers and concurrency**: [GitHub Actions](../.github/workflows/ci.yml) builds and runs all test targets on Ubuntu 22.04 and 24.04 in `release`, `debug`, and AddressSanitizer + UndefinedBehaviorSanitizer modes on every push and pull request targeting `main`. Run ThreadSanitizer separately in a supported environment and exercise concurrent modules in multiple processes.
- **Runnable examples and ReadTheDocs**: Provide two-process `Imu` shared-memory publish and subscribe binaries under `examples/` in Phase 1, followed by periodic `Node` execution and `zenoh-pico` telemetry bridge examples. Close Phase 2 with ReadTheDocs hosting both the generated API reference and a practical cookbook featuring an accessible `comm` pipeline walkthrough.

## Release roadmap and milestones

1. **Phase 1 · Communication and infrastructure**
   - Implement remaining `osal` thread wrappers (regular threads and `rt_thread`).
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
