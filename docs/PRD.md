# miniAWARCH product requirements document

English | [简体中文](PRD.zh_CN.md)

On a resource-constrained Linux board, acquisition, estimation, control, and recording run in separate processes and share frames directly over memory. See the [design index](design/README.md) for layered architecture, wire layouts, and module design rationale.

> [!NOTE]
> `miniAWARCH` is at version `0.0.1-alpha`. Requirement statuses reflect the current repository state and planned release phases.

## Scope and isolation boundaries

Core headers under `include/miniawarch/` contain generic Linux mechanisms and runtime abstractions. Hardware pinouts, vendor SDK symbols (such as SoC adapters planned for the companion `miniAWARCH-plugins` repository), sensor part numbers, robot morphologies, control laws, and third-party visualization plugins stay in external board adapters or downstream applications.

| Framework responsibility | Application or board adapter responsibility |
| --- | --- |
| Manage shared mappings, slots, and RAII handles; report publish drops and skipped commits. | Size buffers from peak rates, longest read intervals, frame sizes, and memory budgets; decide how to handle missing samples. |
| Group samples by timestamp or arrival rate and enforce configured bounds. | Select clocks, allowed disparity, timeouts, maximum sample age, and expiry actions. |
| Probe publisher liveness, reconnect to named topics, and reclaim terminated subscribers. | Schedule maintenance intervals and decide when to pause, resume, or reinitialize processing. |
| Wrap Linux system calls and report timing jitter, page faults, and runtime errors. | Configure pins, call vendor SDKs, select devices, implement control laws, and maintain visualization plugins. |

Changes to `include/miniawarch/` driven by concrete application scenarios pass the four gates in [AGENTS.md](../AGENTS.md): two-column decomposition, Ousterhout interface check, three-scenario stress test, and core boundary enforcement.

## Target platforms and dependencies

| Category | Requirement | Scope |
| --- | --- | --- |
| `aarch64` Linux | Primary embedded target | Runs on standard Linux kernels; evaluate `PREEMPT_RT` for real-time FIFO or round-robin control workloads. |
| `x86_64` Linux | Host development, testing, and cross-compilation | Standard Linux kernel; Windows hosts work via WSL2 or Linux containers. |
| Build system | `xmake >= 2.9.8` | Configured in [xmake.lua](../xmake.lua) under namespace `fosu-awakelion`. |
| Compiler | GCC or Clang (`gnu17`, `gnuxx20`) | Cross-compilation targets `aarch64-linux-gnu`. |
| System libraries | `pthread`, `rt`, `m`, `dl` | Standard POSIX Linux runtime libraries. |
| Pinned packages | `eigen 5.0.1`, `manif 0.0.5`, `rapidyaml 0.16.0`, `tinyxml2 11.0.0`, `flatbuffers v25.12.19`, `zenoh-pico 1.10.2`, `gtest 1.17.0` | Fetched from `awakelion-xmake-repo` and `xmake-repo`. |
| Schema and traits tooling | `flatc` and [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) | `rule("miniawarch.flatbuffers")` generates `*_generated.h` and `*_traits.hpp` on the host. |
| Remote transport | `miniawarch-comm-web` over `zenoh-pico 1.10.2` | Shallow C++ wrappers reusing local shared-memory topic names and borrowed payload slices. |

## Real-time and engineering requirements

Measure scheduled wakeup, actual wakeup, capture, and consumption times under expected board load on one common time base to separate scheduling jitter, sample age, and transport latency.

| ID | Area | Engineering requirement |
| --- | --- | --- |
| `R-RT-01` | Periodic hot paths | Publishing, subscribing, blackboard reads, validated parameter snapshot reads (`Param<T>`), coordinate transform lookups, lifecycle snapshot reads, node step gating and stats, executor and `RTNode` worker dispatch and stop requests, HAL data I/O (`UART`/`GPIO`/`SPI`/`PWM`), in-place FlatBuffers verification, log submission, event wait-set polling, CRC computation, and periodic waits stay lock-free, heap-free, and `noexcept` where applicable, with independently updated counters isolated to prevent false sharing. |
| `R-RT-02` | Delivery order | Each subscriber maintains its own read position (`Latest` reads the newest commit; `Sequential` drains retained commits in order) and reports publisher drops separately from subscriber skips. |
| `R-RT-03` | Recovery budget | Run reconnection, terminated-subscriber cleanup, and final detached handle release outside periodic loops; account for failure detection, restart, maintenance cadence, remapping, and first successful read in system timing budgets. |
| `R-RT-04` | Fail-fast cold paths | Configuration parsing, OS initialization, and attach-time contract checks fail immediately with typed exceptions. |
| `R-RT-05` | Power-loss-safe persistence | Configuration saves replace target files atomically with full disk sync; error and fatal file logs flush durably to storage. |
| `R-RT-06` | Drop and overrun visibility | Saturated pools, full log queues, and missed timer deadlines report losses explicitly via return values and monotonic counters. |
| `R-RT-07` | Memory-lock compatibility | Real-time structures use fixed inline storage, and background or real-time threads bound memory reservations cleanly for processes locking memory into RAM. |
| `R-RT-08` | API and code consistency | Public types, namespaces (`mar::`, `mar::hal::`, `mar::core::`, `mar::tf::`, `mar::urdf::`), accessors, and compile-time layout invariants follow [CONTRIBUTING.md](../CONTRIBUTING.md) conventions across every header. |

## Functional requirements by layer

### OSAL and HAL (`miniawarch-al`)

Design reference: [docs/design/osal.md](design/osal.md).

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-OSAL-01` | `osal/shm` | Implemented | Provide RAII shared memory for named `/dev/shm` segments, persistent files, and parent-child anonymous mappings with backing-object identity probing, kernel-backed crash ownership, and stale-segment recovery. |
| `R-OSAL-02` | `osal/time` | Implemented | Provide saturating nanosecond durations, compile-time isolated monotonic and wall-clock time points, signal-safe sleeps and spin waits, phase-locked periodic timers with O(1) overrun skipping, and stopwatches. |
| `R-OSAL-03` | `osal/event` | Implemented | Provide RAII event notifications (coalescing and semaphore modes), cross-process event descriptor transfer, signal-safe signaling, monotonic timed waits, and fixed-capacity zero-allocation wait sets. |
| `R-OSAL-04` | `osal/thread` | Implemented | Provide auto-joining real-time threads with zero-heap startup, standard and real-time Linux scheduling policies, CPU affinity masks, page-fault accounting, and process memory locking. |
| `R-OSAL-05` | `hal` | Implemented | Provide generic Linux peripheral abstractions (`gpio`, `pwm`, `spi`, `uart`) over standard kernel interfaces with zero external library dependencies and zero-heap hot-path I/O. |
| `R-OSAL-06` | `osal/rpmsg` | Planned (Phase 4) | Wrap standard Linux `rpmsg` endpoints for non-blocking inter-processor messaging and wait-set multiplexing. |

### Utilities (`miniawarch-utils`)

Design reference: [docs/design/utils.md](design/utils.md).

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-UTILS-01` | `align`, `mpmc_queue`, `spsc_queue`, `seqlock` | Implemented | Provide overflow-checked alignment helpers, lock-free single- and multi-producer queues, and atomic-access sequence locks. |
| `R-UTILS-02` | `utils/mempool` | Implemented | Provide fixed-stride shared memory pools with generation tracking, per-subscriber ownership masks, and move-only write/read handles covering arbitrary byte slices. |
| `R-UTILS-03` | `utils/packet_buffer` | Implemented | Provide lock-free reserve/commit/discard and sequential or latest read acquisition on top of shared memory pools with drop accounting. |
| `R-UTILS-04` | `utils/logger` | Implemented | Provide zero-heap dual-queue async logging with isolated critical traffic, synchronous zero-queue mode, bounded worker memory, live tag/keyword filtering, console, rotating file, and non-blocking TCP remote streaming outputs, hex dumps, and assertion hooks. |
| `R-UTILS-05` | `utils/yaml_parser` | Implemented | Provide value-semantic YAML 1.2 configuration with lock-free concurrent reads, zero-allocation dot-path traversal, strict typed access, read-only tree inspection, and power-loss-safe atomic saves. |
| `R-UTILS-06` | `utils/crc` | Implemented | Provide compile-time and runtime hardware-accelerated 8/16/32-bit CRC presets with streaming updates and parallel chunk combination. |
| `R-UTILS-07` | `utils/tf_traits` | Implemented | Provide compile-time 3D coordinate transform trees, strongly-typed frame poses, and subset views over `eigen 5.0.1` and `manif 0.0.5` following ROS REP-0103, REP-0105, and Hamilton quaternion conventions. |
| `R-UTILS-08` | `utils/urdf_parser` | Implemented | Provide a header-only URDF 1.0 XML parser over `tinyxml2 11.0.0` with fail-fast tree validation, weak parent back-links, standalone pose/twist/sensor/state helpers, a URDF-to-TF bridge (`JointKinematics`, `makeStaticTreeFromURDF()`, `StaticTransform::fromURDF()`, build-time `urdf_tf_gen` / `miniawarch.urdf_tf`), and optional diagnostics routed through `mar::Logger`. |
| `R-UTILS-09` | `utils/param` | Implemented | Provide lock-free double-buffered validated parameter snapshots (`Param<T>`) with serialized cold-path updates, `YAMLConfig` initial load and hot reload, change-detection reads, and rejection accounting. |

### Communication (`miniawarch-comm-ipc`, `miniawarch-comm-web`, and `miniawarch-comm-msgs`)

Design references: [docs/design/comm-ipc.md](design/comm-ipc.md) and [docs/design/comm-synchronizer.md](design/comm-synchronizer.md).

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-COMM-01` | `comm/layout` | Implemented | Define shared-memory topic contracts, compile-time payload classification (`Inline`, fixed/variable zero-copy pools, serialized pools), stable type identity, and hierarchical topic naming. |
| `R-COMM-02` | `comm/serializer`, `tools/fbs_traits_gen` | Implemented | Encode FlatBuffers messages in place inside preallocated pool slots with runtime verification and build-time schema-to-traits header generation. |
| `R-COMM-03` | `comm/ipc` | Implemented | Provide compile-time tri-channel publishers and subscribers sharing a unified static interface with `Latest` and `Sequential` policies, explicit reconnection, dead-subscriber slot reclamation, and error counters. |
| `R-COMM-04` | `comm/base_synchronizer`, `comm/ipc` synchronizers | Implemented | Provide heap-free bounded-disparity (`SEAMSynchronizer`) and rate-tracking latest-time (`LatestTimeSynchronizer`) multi-channel synchronization with pool headroom reservation, trigger failover, and sample-age limits. |
| `R-COMM-05` | `comm/msg` | Implemented | Ship built-in standard message schemas (`header`, `imu`, `servo`, `log`, `tf`) compiled and exported with CMake and `pkg-config` metadata. |
| `R-COMM-06` | `comm/web` | Implemented | Provide shallow `zenoh-pico` C++ wrappers (`miniawarch-comm-web`) supporting FlatBuffers, fixed and variable raw binary frames, byte vectors, UTF-8 text, borrowed shared-memory slice forwarding, pull (`Latest` and `Sequential`) and wildcard push-callback delivery, and raw handle borrowing. |
| `R-COMM-07` | `comm/amp` | Planned (Phase 4) | Provide heterogeneous inter-processor pub/sub with a freestanding cross-architecture wire layout, pluggable transports (`rpmsg` and shared-memory SPSC rings), reset-epoch recovery, and cross-core timestamp hooks. |
| `R-COMM-08` | `comm/blackboard` | Implemented | Provide a hierarchical shared-memory key-value blackboard with lock-free zero-allocation reads, pre-resolved direct slot handles, per-key monotonic expiration, immutable parent-child alias forwarding, and crash-safe recovery. |
| `R-COMM-09` | `comm/tf` | Implemented | Provide shared-memory static and dynamic coordinate transform trees over `comm/blackboard` with per-edge crash-recoverable write isolation, count-short-circuit synchronization, path-selective expiration checks, cross-tree queries, and edge snapshot packing into `comm/msg/tf.fbs`. |
| `R-COMM-10` | `comm/ipc/bridge` | Planned (Phase 1) | Provide zero-copy local-to-remote topic bridging. |
| `R-COMM-11` | `comm/ipc/service` | Implemented | Provide broker-free local request/response IPC services supporting fixed POD and FlatBuffers payloads, compile-time contract checks, single-descriptor wait-set integration, synchronous, optional, exponential-backoff resilient, and pipelined asynchronous calls, peer identity queries, and automatic address reclamation after process termination. |
| `R-COMM-12` | `comm/ticsync` | Implemented | Provide zero-heap clock synchronization mapping independent remote hardware or network timestamps into local monotonic time across bidirectional probe and unidirectional passive stream models, with unsigned counter unwrapping, deterministic two-way uncertainty bounds, reboot recovery, and lock-free snapshot sharing over `Param<T>` and `Blackboard`. |

#### Acceptance criteria for process failures and consecutive sampling

| Priority | Exercise | Expected result |
| --- | --- | --- |
| P0 | Keep one subscriber process and object alive across repeated publisher restarts. | After each `tryReconnect()`, the subscriber receives new frames while existing handles read old frames cleanly. Incompatible contracts return `ContractMismatch`. |
| P0 | Have multiple processes borrow one frame, kill one (`SIGKILL`) and suspend another (`SIGSTOP`); also kill 7 processes holding 7 distinct frames in an 8-slot pool. | `cleanupDeadSubscribers()` preserves the suspended subscriber's pin; in the second case, once publisher history releases, all 7 freed slots can be loaned simultaneously. |
| P0 | Stop one input on pools of depth 2, 4, and 8 while publishing on remaining topics. | Calling SEAM `trySync()` or LatestTime `syncAll()` each round keeps healthy publishers running; SEAM queues at most 6 handles on an 8-slot pool. |
| P1 | Interrupt an input after its first frame, change rates, and stop all inputs. | `setPivotTimeout<I>()` and period-domain bounds trigger failover; `setMaxAge<I>()` accepts samples at the boundary and expires older samples on arrival or `pruneExpired(now)`. |
| P1 | Attach `Sequential` and `Latest` subscribers before sampling, read sequence 9, publish 10..14, then exceed retention. | While retained, `Sequential` reads 10..14 in order and `Latest` reads 14 with `missed = 4`. After overwrite, `getMissedCount()` matches actual skips; post-reconnect reads set `ReceiveInfo::reconnected`. |

### Core runtime (`miniawarch-core`)

Design reference: [docs/design/core.md](design/core.md).

| ID | Module | Status | Functional requirement |
| --- | --- | --- | --- |
| `R-CORE-01` | `core/lifecycle` | Implemented | Provide a deterministic five-state lifecycle machine (`Lifecycle`) with orthogonal transition tracking, tear-free wait-free snapshot reads, initialization-gated teardown and recovery, callback exception capture, non-blocking transition attempts, and same-instance re-entrancy guards. |
| `R-CORE-02` | `core/node` | Implemented | Provide a shallow virtual-hook base node (`Node`) composing `Lifecycle`, ordered fault safety mitigation (`enterSafeState()` before `onError()`), zero-heap `step()` execution with timing statistics, hierarchical `resolveName()`, optional startup `YAMLConfig`, optional non-owning `Logger*`, and an optional local IPC `LifecycleService`. |
| `R-CORE-03` | `core/executor` | Implemented | Provide a static, zero-heap multi-group scheduler and lifecycle orchestrator (`Executor`) supporting zero-extra-thread inline `spin()`, multi-core isolated worker lanes (`WaitSet` and `PeriodicTimer`), explicit event and descriptor triggers, a non-real-time maintenance lane for `LifecycleService` and user maintenance callbacks, self-driven node supervision, two-phase startup with rollback, reverse-order shutdown, async-signal-safe `requestStop()`, explicit `FaultPolicy` containment, and per-group telemetry stats. |
| `R-CORE-04` | `core/rt_node` | Implemented | Provide a self-driven real-time `Node` subclass (`RTNode`) owning a dedicated `osal::Thread`, interruptible periodic timer loop, spin-tail compensation, and lock-free timing and page-fault telemetry, supervised by `Executor` under `ExecMode::Supervised`. |

## Build, packaging, and verification requirements

| ID | Area | Requirement |
| --- | --- | --- |
| `R-BUILD-01` | Build options | [xmake.lua](../xmake.lua) keeps options scoped to `--target_cpu`, `--sysroot`, and `--static_link`; debug mode compiles with `-g -O0`. |
| `R-BUILD-02` | Downstream integration | Support `awakelion-xmake-repo` (`add_requires("miniawarch")`), `xrepo-cmake`, and `xmake install -o <prefix>` exporting headers, CMake packages, and `.pc` files. |
| `R-CI-01` | Header self-containment | Every public and implementation header compiles standalone under `-std=c++20 -pedantic-errors -Wall -Wextra -Werror`. |
| `R-CI-02` | Automated tests and CI | GoogleTest suites under `test/*.cpp` build via `xmake build -g tests` and run via `xmake test -g tests -v` in [ci.yml](../.github/workflows/ci.yml) across GCC (`release`, `debug`, ASan + UBSan, TSan), Clang 18, `aarch64` cross-compilation, standalone header self-containment checks, GCC/Clang cross-compiler IPC contract interop, and CMake/`pkg-config` install smoke tests. |
| `R-CI-03` | Examples and ReadTheDocs | Ship runnable multi-process `examples/` in Phase 1 and close Phase 2 with ReadTheDocs hosting API references and a practical cookbook centered on the `comm` pipeline. |

## Release roadmap

1. **Phase 1: Communication and infrastructure.** Complete zero-copy local-to-remote topic bridging (`comm/ipc/bridge`) and runnable `examples/`.
2. **Phase 2: Host framework and ReadTheDocs.** Complete the ReadTheDocs API reference and practical cookbook on top of the implemented `Lifecycle`, `Node`, `Executor`, `RTNode`, and `Param<T>` components.
3. **Phase 3: Target board bring-up.** Complete hardware timing verification of the implemented `hal` (`gpio`, `pwm`, `spi`, `uart`) drivers on ARM64 Cortex-A targets (SG2002 LicheeRV Nano and Galaxy-Pi).
4. **Phase 4: Architecture expansion and inter-processor communication.** Extend toolchain and runtime verification to 32-bit ARM and RISC-V Linux targets, and add heterogeneous multi-core communication (`osal/rpmsg` and `comm/amp`) linking Linux with companion real-time cores.
5. **Companion repository (`miniAWARCH-plugins`).** Maintain vendor-specific SoC adapters outside core headers, including Rockchip `RK`/`RV` `DMA-BUF` + `RGA` pipelines and Sophgo `CVI` media and buffer components.

## Next steps

- [miniAWARCH overview](../README.md)
- [Design and architecture guide](design/README.md)
- [Development setup](DEV_SETUP.md)
- [Contribute to miniAWARCH](../CONTRIBUTING.md)
- [Changelog](../CHANGELOG.md)
