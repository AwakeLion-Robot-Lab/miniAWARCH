# Changelog

English | [简体中文](docs/CHANGELOG.zh_CN.md)

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Local publishers and subscribers for small inline samples, fixed or variable-length shared-memory frames, and FlatBuffers tables with in-place verification.
- Hierarchical shared-memory blackboard (`Blackboard` in `comm/blackboard`) with creation-time static schema freezing (`add()` / `create()`), move-only independent descriptors, lazy per-slot Linux OFD write locks with `releaseWrite()`, double-buffered `slot_ctrl_t` slots, lock-free zero-allocation reads (`get()`, `getVersion()`, `has()`, `isExpired()`), per-key monotonic expiration, parent-child alias forwarding, and crash-safe recovery.
- `ReceivePolicy::Sequential` for ordered consumption of retained samples, `ReceiveInfo` reporting sequence numbers, skipped commits, and reconnection events, and `getMissedCount()` per subscriber.
- Multi-channel synchronizers: `SEAMSynchronizer` (bounded timestamp disparity with `setMaxBuffered()` and `setMaxPendingSpan()`) and `LatestTimeSynchronizer` (rate-driven synchronization with `setPivotTimeout()` and `setMaxAge()`).
- Build-time schema generation via `miniawarch.flatbuffers` and built-in standard messages (`Header`, `Imu`, `Servo`, and `Log`) under `miniawarch-comm-msgs`.
- Auto-joining real-time threads (`Thread`) with zero-heap startup, Linux scheduling policies, CPU affinity masks (`CPUSet`), page-fault accounting, and process memory locking (`lockProcessMemory()` / `unlockProcessMemory()`) in `osal/thread`.
- Event notifications (`Event` in coalescing and semaphore modes with cross-process transfer, signal-safe signaling, and monotonic timed waits) and fixed-capacity zero-allocation wait sets (`WaitSet`) in `osal/event`.
- Monotonic and wall-clock time types, a phase-locked periodic timer reporting jitter and missed ticks, and a stopwatch in `osal/time`.
- Value-semantic YAML 1.2 configuration (`YamlConfig`) with strict typed dot-path access, `std::optional` support, read-only root inspection, and power-loss-safe atomic saves.
- Overflow-checked alignment and power-of-two capacity helpers, plus streaming and one-shot CRCs with hardware acceleration on supported x86_64 and AArch64 processors.
- Repository [Agent Skills](skills/README.md) (`miniawarch-explore`, `miniawarch-design-module`, `miniawarch-rt-review`, `miniawarch-docs-sync`, and `miniawarch-paper-figures`) for navigating, extending, auditing, documenting, and plotting benchmarks for the codebase.
- GoogleTest suites covering OSAL, utilities, local IPC, hierarchical blackboards, generated messages, and multi-channel synchronizers, verified on Ubuntu 22.04 and 24.04 across release, debug, and ASan/UBSan builds.

### Changed

- Unified `SEAMSynchronizer` and `LatestTimeSynchronizer` on `BaseSynchronizer` with generated timestamp accessor support and direct subscriber polling.
- Standardized variable-capacity publisher constructors on `(topic, capacity, depth)` and enforced layout, type, capacity, and serializer validation at attach time.
- Updated shared-memory topics, `PacketBuffer`, and `MemPool` to validate layout and type metadata on attach with support for 62 concurrent pool subscribers; rebuild and restart all processes sharing a topic together after layout changes.
- Switched `MemPool` and `PacketBuffer` to move-only handles tracking slot generations and byte ranges, added capacity-rounding overflow checks to queues, and moved seqlock payload copies onto atomic accesses.
- Separated critical events from regular traffic in the asynchronous logger, exposed drop and completion counters through `getStats()`, and skipped queue allocation in synchronous mode.
- Exported public headers, generated message headers, CMake components, and `pkg-config` metadata via `xmake install`, running schema tools on the host during cross-builds.
- Unified public accessor and mutator naming on explicit `get*` / `set*` prefixes across `osal`, `utils`, and `comm` (preserving `std::chrono`-style time APIs in `osal/time.hpp`, and standardizing identity queries on `getID()` / `getFileID()`).
- Unified option struct and accessor naming on singular `Option` across modules (`ThreadOption` with `this_thread::setOption()` / `getOption()`, `RateOption` with `setRateOption()` / `getRateOption()`, and `Logger::Option`).
- Added blocking `SHM::lockRange()` for shared-memory byte-range locking, standardized raw nanosecond construction on `fromNanoseconds()` with floating-point unit accessors on `Duration`, and standardized event readiness checks on `Event::valid()` and `WaitResult::status`.
- Reorganized documentation across the [setup guide](docs/DEV_SETUP.md), [PRD](docs/PRD.md), and modular [design guide](docs/design/README.md) covering `osal`, `utils`, `comm-ipc`, and `comm-synchronizer`.

### Removed

- Draft `imu.proto` and `servo.proto` schemas (replaced by [FlatBuffers schemas](include/miniawarch/comm/msg/)).
- Unused `maths/pid.hpp` and `maths/rt_eigen.hpp` headers, obsolete hardware diagrams, and the EasyLogger design draft.

### Fixed

- `SHM` now rejects invalid `SHMOpenMode` values with `std::invalid_argument`, retries interrupted shared-memory open and resize operations, and guards file-size conversions across 32-bit and 64-bit targets.
- `osal/time` `toTimespec()` now clamps timestamps safely on 32-bit targets, and `YamlConfig::save()` fails immediately when a file write makes no progress.
- `Subscriber::tryReconnect()` reattaches surviving subscribers across repeated publisher restarts while outstanding read handles keep prior mappings readable.
- `Publisher::cleanupDeadSubscribers()` reclaims slot references left by terminated subscribers without disturbing frames held by live subscribers.
- Pool starvation when one synchronizer input stalls: `SEAMSynchronizer` reserves pool headroom for active writers, and 2-slot pools release unmatched handles per round in `trySync()` and `syncAll()`.
- Sequential reads retry the oldest retained sample after a concurrent overwrite and preserve the cursor when a retained frame is temporarily unavailable.
- `LatestTimeSynchronizer` switches pivot channels when the fastest input stalls during initialization or rate shifts, and enforces explicit sample-age expiration on delayed arrivals.

[Unreleased]: https://github.com/AwakeLion-Robot-Lab/miniAWARCH/commits/main
