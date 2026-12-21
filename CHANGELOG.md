# Changelog

All notable changes to miniAWARCH are documented here. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/). The project uses [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- Local publishers and subscribers for small inline samples, fixed or variable-length frames in shared memory, and FlatBuffers tables. Pool subscribers can borrow a frame and inspect a verified table in place.
- `ReceivePolicy::Sequential` reads retained samples in order. `ReceiveInfo` reports the sequence, skipped commits, and the first delivery after reconnection. `getMissedCount()` tracks gaps for each subscriber.
- `setMaxBuffered()` and `setMaxPendingSpan()` bound pending SEAM samples. `setPivotTimeout()` and `setMaxAge()` control trigger selection and sample reuse in `LatestTimeSynchronizer`.
- `SEAMSynchronizer` groups samples within a specified timestamp spread. `LatestTimeSynchronizer` combines the most recent samples at the rate of a selected input.
- The `miniawarch.flatbuffers` build rule generates C++ types and channel metadata from `.fbs` files. The `miniawarch-comm-msgs` target provides `Header`, `Imu`, `Servo`, and `Log`.
- RAII auto-joining Linux POSIX threads (`Thread`) with zero-heap startup handshake, `SchedPolicy` (`Other`, `Batch`, `Idle`, `Fifo`, `RR` with automatic `SCHED_RESET_ON_FORK`), `CPUSet`, `ThreadConfig`, `PageFaultStats`, `this_thread` configuration and inspection helpers, and `lockProcessMemory()`/`unlockProcessMemory()` in `osal/thread`.
- RAII Linux `eventfd` notifications (`Event` with `EventMode::Nonblock` and `EventMode::Semaphore`, explicit-mode `adoptFd(fd, mode)`, `duplicate()`, `SCM_RIGHTS` `sendTo()`/`receiveFrom()` with `EventTransferHeader` validation, `errno`-preserving async-signal-safe `notify()`, and monotonic `waitFor()`/`waitUntil()`) and fixed-capacity zero-allocation `ppoll(2)` multiplexing (`WaitSet<MaxEntries>`) in `osal/event`.
- Monotonic and wall-clock time types, a periodic timer that reports jitter and missed ticks, and a stopwatch.
- Value-semantic YAML 1.2 configuration (`YamlConfig`) with strict typed dot-path access, `std::optional` support, direct read-only `ryml::ConstNodeRef` root access, automatic internal arena compaction, and power-loss-safe atomic saves.
- Checked alignment and capacity helpers, plus streaming and one-shot CRCs with hardware acceleration on supported x86_64 and AArch64 processors.
- GoogleTest coverage for shared memory, event notification and wait sets, concurrent access, generated messages, and synchronization. CI runs release, debug, and ASan/UBSan builds on Ubuntu 22.04 and 24.04.

### Changed

- Use `SEAMSynchronizer` with the existing `seam_synchronizer.hpp` header. Both synchronizers share `BaseSynchronizer`, accept generated timestamp accessors, and support subscriber polling.
- Publishers with explicit slot sizes take `(topic, capacity, depth)`. Subscribers validate the topic layout, type, capacity, and serializer when opening the mapping.
- Shared-memory topics and `PacketBuffer` use layout version 4. `MemPool` uses version 3. Rebuild and restart all processes sharing a topic together. Pool topics support 62 concurrent subscriber registrations.
- `MemPool` and `PacketBuffer` use move-only handles that track slot generations and byte ranges. Queues check capacity rounding for overflow, and sequence locks copy payloads with atomic accesses.
- The asynchronous logger separates critical events from regular traffic and reports drops and completions through `getStats()`. Synchronous mode skips queue allocation.
- `xmake install` exports generated headers, CMake components, and `pkg-config` metadata. Cross-builds run the schema tools on the host.
- Unified public accessor and mutator naming on explicit `get*` / `set*` prefixes across `osal`, `utils`, and `comm` (preserving `std::chrono`-style time APIs in `osal/time.hpp`, and unifying identity queries on `getId()` / `probeId()` / `getFileId()`).
- The [setup guide](docs/DEV_SETUP.md) covers native testing and deployment of cross-compiled tests. The modular [design guide](docs/design/README.md) documents layer boundaries, design walkthroughs, data ownership, and timing limits across `osal`, `utils`, `comm-ipc`, and `comm-synchronizer`.

### Removed

- Draft `imu.proto` and `servo.proto` schemas. Use the [FlatBuffers schemas](include/miniawarch/comm/msg/) for generated message types.
- Unused `maths/pid.hpp` and `maths/rt_eigen.hpp` headers, obsolete hardware diagrams, and the EasyLogger design draft.

### Fixed

- `Subscriber::tryReconnect()` attaches the original subscriber to a replacement publisher after repeated restarts. Outstanding read handles keep the old mapping alive.
- `Publisher::cleanupDeadSubscribers()` releases slot references left by terminated subscribers while preserving frames held by live subscribers.
- A stalled input could exhaust another publisher’s pool. SEAM reserves room for writes. With two slots, `trySync()` releases unmatched SEAM handles and `LatestTimeSynchronizer::syncAll()` releases handles at the end of each batch.
- Sequential reads now retry the oldest available sample after a concurrent overwrite and preserve the cursor when a retained frame is temporarily unavailable.
- `LatestTimeSynchronizer` can select another trigger when the fastest input stops during rate initialization or after a rate change. Explicit expiration also bounds the age of delayed arrivals.

[Unreleased]: https://github.com/AwakeLion-Robot-Lab/miniAWARCH/commits/main
