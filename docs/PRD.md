# miniAWARCH Product Requirements Document

[English](PRD.md) | [简体中文](PRD.zh_CN.md)

On a resource-constrained Linux board, acquisition, estimation, control, and recording run in separate processes and share frames directly over memory. See the [design index](design/README.md) for layered architecture, wire layouts, and module design rationale.

> [!NOTE]
> `miniAWARCH` is at version `0.0.1-alpha`. Requirement statuses reflect the current repository state and planned release phases.

## Scope and Isolation Boundaries

Core headers under `include/miniawarch/` contain generic Linux mechanisms and runtime abstractions. Hardware pinouts, vendor SDK symbols, sensor part numbers, robot morphologies, control laws, and third-party visualization plugins stay in external board adapters or downstream applications.

| Framework responsibility | Application or board adapter responsibility |
| --- | --- |
| Manage shared mappings, slots, and RAII handles; report publish drops and skipped commits. | Size buffers from peak rates, longest read intervals, frame sizes, and memory budgets; decide how to handle missing samples. |
| Group samples by timestamp or arrival rate and enforce configured bounds. | Select clocks, allowed disparity, timeouts, maximum sample age, and expiry actions. |
| Probe publisher liveness, reconnect to named topics, and reclaim terminated subscribers. | Schedule maintenance intervals and decide when to pause, resume, or reinitialize processing. |
| Wrap Linux system calls and report timing jitter, page faults, and runtime errors. | Configure pins, call vendor SDKs, select devices, implement control laws, and maintain visualization plugins. |

Changes to `include/miniawarch/` driven by concrete application scenarios pass the four gates in [AGENTS.md](../AGENTS.md): two-column decomposition, Ousterhout interface check, three-scenario stress test, and core boundary enforcement.

## Target Platforms and Dependencies

| Category | Requirement | Scope |
| --- | --- | --- |
| `aarch64` Linux | Primary embedded target | Runs on standard Linux kernels; evaluate `PREEMPT_RT` when scheduling real-time `osal/thread` (`SchedPolicy::Fifo` / `SchedPolicy::RR`) workloads. |
| `x86_64` Linux | Host development, testing, cross-compilation | Standard Linux kernel; Windows hosts work via WSL2 or Linux containers. |
| Build system | `xmake >= 2.9.8` | Configured in [xmake.lua](../xmake.lua) under namespace `fosu-awakelion`. |
| Compiler | GCC or Clang (`gnu17`, `gnuxx20`) | Cross-compilation targets `aarch64-linux-gnu`. |
| System libraries | `pthread`, `rt`, `m`, `dl` | Standard POSIX Linux runtime libraries. |
| Pinned packages | `eigen 5.0.0`, `rapidyaml 0.16.0`, `flatbuffers v25.12.19`, `gtest 1.17.0` | Fetched from `awakelion-xmake-repo` and `xmake-repo`. |
| Schema & traits tooling | `flatc` and [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) | `rule("miniawarch.flatbuffers")` generates `*_generated.h` and `*_traits.hpp` on the host. |
| Remote transport | `zenoh-pico` (Phase 1) | C++ wrappers reusing local shared-memory topic names and borrowed payload slices. |

## Real-Time and Engineering Requirements

Measure scheduled wakeup, actual wakeup, capture, and consumption times under expected board load on one common time base to separate scheduling jitter, sample age, and transport latency.

| ID | Area | Engineering requirement |
| --- | --- | --- |
| `R-RT-01` | Periodic hot paths | Publishing, subscribing (`Inline` and `RawPool`), `tryView()`, log submission, `WaitSet` polling, CRC computation, and timer waits are lock-free, heap-free, and `noexcept`. Independently updated counters occupy separate 64-byte cache lines. |
| `R-RT-02` | Delivery order | Each subscriber tracks its own cursor: `Latest` reads the newest commit and `Sequential` drains retained commits in order. Report publisher drops (`getDroppedCount()`) and subscriber skips (`getMissedCount()`, `ReceiveInfo::missed`) separately. |
| `R-RT-03` | Recovery budget | Schedule `tryReconnect()`, `cleanupDeadSubscribers()`, and final detached `ReadHandle` release outside periodic loops. Budget for failure detection, publisher startup, maintenance cadence, remapping, and first successful read. |
| `R-RT-04` | Fail-fast cold paths | Configuration parsing, system calls, and wire-contract checks throw typed exceptions immediately on failure during initialization. |
| `R-RT-05` | Power-loss-safe persistence | `YamlConfig::save()` writes a sibling temp file, calls `fsync()`, replaces the target via atomic `rename()`, and calls `fsync()` on the parent directory. `FileAppender` calls `fsync()` on `ERROR` and `FATAL` logs. |
| `R-RT-06` | Drop and overrun visibility | Saturated pools, full logger rings, and timer overruns report losses explicitly through return values, `TickInfo`, and monotonic atomic counters. |
| `R-RT-07` | Memory-lock compatibility | Real-time structures use fixed inline storage. Background worker threads (`Logger`, `osal::Thread`) bound thread memory reservations cleanly for processes calling `mlockall`. |
| `R-RT-08` | API and code consistency | Public types use `PascalCase`; public accessors and mutators use explicit `get*`/`set*` prefixes (`osal/time.hpp` preserves `std::chrono`-style time APIs); private members use `snake_case_`; internal types use `snake_case_t`; lock-free and layout invariants are enforced with `static_assert`. |

## Functional Requirements by Layer

### OSAL and HAL (`miniawarch-al`)

Design reference: [docs/design/osal.md](design/osal.md).

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-OSAL-01` | `osal/shm` | Implemented | Provide RAII `SHM<SHMType>` for POSIX `/dev/shm`, persistent files, and size-sealed `memfd_create()` anonymous mappings with `SHMOpenMode`, `(st_dev, st_ino)` `getId()`/`probeId()`, OFD byte locks, and stale publisher recovery. |
| `R-OSAL-02` | `osal/time` | Implemented | Provide saturating 8-byte `Duration`, compile-time isolated `MonotonicTimePoint` and `RealtimeTimePoint`, exact 64-bit `timespec` round-trips, `EINTR`-safe sleeps and spin waits, phase-locked `PeriodicTimer` with O(1) overrun skipping, and `Stopwatch`. |
| `R-OSAL-03` | `osal/event` | Implemented | Provide RAII Linux `eventfd` (`EventMode::Nonblock` and `Semaphore`), explicit-mode `adoptFd(fd, mode)`, `duplicate()`, `SCM_RIGHTS` `sendTo()`/`receiveFrom()` with `EventTransferHeader`, async-signal-safe `notify()`, monotonic timed waits, and zero-allocation `WaitSet<MaxEntries>`. |
| `R-OSAL-04` | `osal/thread` | Implemented | Provide auto-joining RAII `Thread` with zero-heap startup handshake, `SchedPolicy` (`Other`, `Batch`, `Idle`, `Fifo`, `RR` with automatic `SCHED_RESET_ON_FORK`), `CPUSet`, `ThreadConfig`, `PageFaultStats`, `this_thread` helpers, and `lockProcessMemory()`/`unlockProcessMemory()`. |
| `R-OSAL-05` | `hal` | Planned (Phase 3) | Provide generic Linux peripheral abstractions (`gpio`, `pwm`, `spi`, `uart`) over standard kernel interfaces. |

### Utilities (`miniawarch-utils`)

Design reference: [docs/design/utils.md](design/utils.md).

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-UTILS-01` | `align`, `mpmc_queue`, `spsc_queue`, `seqlock` | Implemented | Provide 64-byte cache-line constants, overflow-checked power-of-2 alignment helpers, lock-free `MpmcQueue` and `SpscQueue`, and `std::atomic_ref`-based `Seqlock`. |
| `R-UTILS-02` | `utils/mempool` | Implemented | Version 3 layout (`PoolHeader`, `FreeAllocRing`, `SlotMetaTable`, `SlotData`) with rotating scan `idx`, 48-bit generations, 64-bit `owners` bitmaps, lock-free per-mapping `local_handles_`, 24-byte `WriteHandle`, and 32-byte `(offset, size)` `ReadHandle`. |
| `R-UTILS-03` | `utils/packet_buffer` | Implemented | Version 4 three-cache-line `ControlBlock` (config, `head`, `dropped`) plus trailing `ring_seq_` / `ring_desc_` behind `MemPool`, exposing `tryReserve()`, `commit()`, `discard()`, and `tryAcquire()`. |
| `R-UTILS-04` | `utils/logger` | Implemented | Provide zero-heap dual-queue async logging with inline `LogEvent`, lazy `async_state_` (skipped in sync mode), compact `sizeof(Logger) <= 512`, page-aligned `worker_stack_size` (`256 KiB` default), `Logger::Stats`, double-buffered lock-free filters, `ConsoleAppender`, rotating `FileAppender`, `hexdump()`, and `AssertHook`. |
| `R-UTILS-05` | `utils/yaml_parser` | Implemented | Provide value-semantic `YamlConfig` over `rapidyaml 0.16.0` with lock-free concurrent `const` reads, zero-allocation dot-path traversal, strict YAML 1.2 typed `get<T>()`/`set<T>()`, native `getRoot()` (`ryml::ConstNodeRef`), auto arena compaction, and atomic `save()`. |
| `R-UTILS-06` | `utils/crc` | Implemented | Provide header-only `constexpr` and runtime hardware-dispatched `Crc` (8/16/32-bit presets, x86_64 `AVX-512` `VPCLMULQDQ`/`PCLMULQDQ`/`SSE4.2`, AArch64 ARMv8 `+crc`, `Slicing-by-8` fallback, streaming API, and `combine()`). |
| `R-UTILS-07` | `utils/eigen`, `utils/tf` | Planned (Phase 2) | Provide fixed-size SIMD matrix helpers over `eigen 5.0.0` and rigid-body coordinate transform utilities. |

### Communication (`miniawarch-comm` and `miniawarch-comm-msgs`)

Design references: [docs/design/comm-ipc.md](design/comm-ipc.md) and [docs/design/comm-synchronizer.md](design/comm-synchronizer.md).

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-COMM-01` | `comm/layout` | Implemented | 256-byte `TopicHeader` v4 recording `ChannelMode`, `serializer_id`, `capacity`, `topic_state`, `active_sub`, and OFD lock bytes; `RawPodMessageCpt`, `RawVariable`, `getChannelMode()`, `TypeTag`, and `<namespace>/<topic>` FNV-1a encoding. |
| `R-COMM-02` | `comm/serializer`, `tools/fbs_traits_gen` | Implemented | Tail-aligned in-slot FlatBuffers `v25.12.19` encoding via `FixedSlotAllocator`, `SerializerTraits`, automatic `FlatBuffersNativeTableCpt` specialization, `tryView()`, and build-time `*_traits.hpp` generation from `.bfbs`. |
| `R-COMM-03` | `comm/ipc` | Implemented | CRTP `BasePublisher` and `BaseSubscriber` backing compile-time tri-channel `Publisher` and `Subscriber` (`Inline`, `RawPool`, `SerializedPool`) with `ReceivePolicy::Latest`/`Sequential`, `tryReconnect()`, `cleanupDeadSubscribers()`, and error counters. |
| `R-COMM-04` | `comm/base_synchronizer`, `comm/ipc` synchronizers | Implemented | CRTP `BaseSynchronizer` with `TimestampTraits` and `pollAndSync()`, heap-free `SEAMSynchronizer` (pool headroom reservation and two-slot release), and `LatestTimeSynchronizer` (EMA rate tracking, period-domain pivot failover, and `setMaxAge<I>()`). |
| `R-COMM-05` | `comm/msg` | Implemented | Built-in schemas (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`) compiled by `miniawarch-comm-msgs` and exported via `xmake install` with CMake and `pkg-config` metadata. |
| `R-COMM-06` | `comm/web`, `comm/ipc/rt_*`, `comm/blackboard` | Planned (Phase 1) | `zenoh-pico` C++ wrappers and `IpcLogAppender` forwarding borrowed local slices to visualization tools, plus `rt_publisher.hpp`, `rt_subscriber.hpp`, and `blackboard.hpp`. |

#### Acceptance criteria for process failures and consecutive sampling

| Priority | Exercise | Expected result |
| --- | --- | --- |
| P0 | Keep one subscriber process and object alive across repeated publisher restarts. | After each `tryReconnect()`, the subscriber receives new frames while existing handles read old frames cleanly. Incompatible contracts return `ContractMismatch`. |
| P0 | Have multiple processes borrow one frame, kill one (`SIGKILL`) and suspend another (`SIGSTOP`); also kill 7 processes holding 7 distinct frames in an 8-slot pool. | `cleanupDeadSubscribers()` preserves the suspended subscriber's pin; in the second case, once publisher history releases, all 7 freed slots can be loaned simultaneously. |
| P0 | Stop one input on pools of depth 2, 4, and 8 while publishing on remaining topics. | Calling SEAM `trySync()` or LatestTime `syncAll()` each round keeps healthy publishers running; SEAM queues at most 6 handles on an 8-slot pool. |
| P1 | Interrupt an input after its first frame, change rates, and stop all inputs. | `setPivotTimeout<I>()` and period-domain bounds trigger failover; `setMaxAge<I>()` accepts samples at the boundary and expires older samples on arrival or `pruneExpired(now)`. |
| P1 | Attach `Sequential` and `Latest` subscribers before sampling, read sequence 9, publish 10..14, then exceed retention. | While retained, `Sequential` reads 10..14 in order and `Latest` reads 14 with `missed = 4`. After overwrite, `getMissedCount()` matches actual skips; post-reconnect reads set `ReceiveInfo::reconnected`. |

### Core Runtime (`miniawarch-core`)

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-CORE-01` | `core` | Planned (Phase 2) | Compose `osal`, `utils`, and `comm` into `Node`, `RtNode`, `Executor`, `Lifecycle`, and a lock-free double-buffered atomic parameter distribution channel seeded from `YamlConfig`. |

## Build, Packaging, and Verification Requirements

| ID | Area | Requirement |
| --- | --- | --- |
| `R-BUILD-01` | Build options | [xmake.lua](../xmake.lua) keeps options scoped to `--target_cpu`, `--sysroot`, and `--static_link`; debug mode compiles with `-g -O0`. |
| `R-BUILD-02` | Downstream integration | Support `awakelion-xmake-repo` (`add_requires("miniawarch")`), `xrepo-cmake`, and `xmake install -o <prefix>` exporting headers, CMake packages, and `.pc` files. |
| `R-CI-01` | Header self-containment | Every public and implementation header compiles standalone under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`. |
| `R-CI-02` | Automated tests & CI | GoogleTest suites under `test/*.cpp` build via `xmake build -g tests` and run via `xmake test -g tests -v` on Ubuntu 22.04 and 24.04 in `release`, `debug`, and ASan + UBSan modes in [ci.yml](../.github/workflows/ci.yml); run TSan separately for concurrent changes. |
| `R-CI-03` | Examples & ReadTheDocs | Ship runnable multi-process `examples/` in Phase 1 and close Phase 2 with ReadTheDocs hosting API references and a practical cookbook centered on the `comm` pipeline. |

## Release Roadmap

1. **Phase 1 — Communication and infrastructure**: Complete `zenoh-pico` C++ wrappers, `IpcLogAppender`, `rt_publisher`/`rt_subscriber`, `blackboard`, zero-copy topic bridging, and runnable `examples/`.
2. **Phase 2 — Host framework, math, and ReadTheDocs**: Implement `utils/eigen`, `utils/tf`, `miniawarch-core` (`Node`, `RtNode`, `Executor`, `Lifecycle`), lock-free atomic parameter updates, and ReadTheDocs API reference + cookbook.
3. **Phase 3 — Generic Linux HAL and board bring-up**: Implement `hal` (`gpio`, `pwm`, `spi`, `uart`) and complete hardware timing verification on ARM64 Cortex-A targets (SG2002 LicheeRV Nano and Galaxy-Pi).
4. **Phase 4 — Architecture expansion**: Extend toolchain and runtime verification to 32-bit ARM and RISC-V Linux targets.

## Next steps

- [miniAWARCH overview](../README.md)
- [Design and architecture guide](design/README.md)
- [Development setup](DEV_SETUP.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [Changelog](../CHANGELOG.md)
