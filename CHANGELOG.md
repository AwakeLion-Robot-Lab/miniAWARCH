# Changelog

All notable changes to this project are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `comm/layout` shared-memory wire protocol ([layout.hpp](include/miniawarch/comm/layout.hpp)) defining the 256-byte `TopicHeader`, compile-time `TypeTag`/`typeId<MsgT>()`, 64-byte inline threshold constants, and deterministic `<namespace>/<topic>` FNV-1a shared-memory name encoding (`encodeTopicShmName`).
- CRTP static publish and subscribe bases ([publisher_base.hpp](include/miniawarch/comm/publisher_base.hpp), [subscriber_base.hpp](include/miniawarch/comm/subscriber_base.hpp)) with C++20 concepts `PublisherLike`, `ZeroCopyPublisherLike`, `SubscriberLike`, and `ZeroCopySubscriberLike`.
- `comm/ipc/seam_synchronizer` multi-channel optimal message synchronizer ([seam_synchronizer.hpp](include/miniawarch/comm/ipc/seam_synchronizer.hpp), [seam_synchronizer_impl.hpp](include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp)) implementing the IEEE RTSS 2023 bounded-disparity SEAM algorithm with fixed inline storage, exact unsigned nanosecond disparity bounds, `TimestampTraits`, move-only handle support, and `SubscriberLike` `poll()`/`pollAndSync()` integration.
- `osal/time` header-only timing module ([time.hpp](include/miniawarch/osal/time.hpp), [time_impl.hpp](include/miniawarch/impl/osal/time_impl.hpp)) with 8-byte trivially copyable `Duration`, CRTP `TimePointBase`, clock-domain-isolated `MonotonicTimePoint` (`CLOCK_MONOTONIC`) and `RealtimeTimePoint` (`CLOCK_REALTIME`), `EINTR`-retrying `sleepUntil` / `sleepFor` / `spinUntil`, phase-locked `PeriodicTimer` returning `TickInfo` with skip-missed overrun recovery, and `Stopwatch`.
- `utils/yaml_parser` thread-safe YAML configuration module ([yaml_parser.hpp](include/miniawarch/utils/yaml_parser.hpp), [yaml_parser_impl.hpp](include/miniawarch/impl/utils/yaml_parser_impl.hpp)) backed by `rapidyaml 0.16.0`, supporting dot-path traversal, typed scalar and container serialization, atomic POSIX file persistence, strong-exception-safe hot reload, and `onChange` / `offChange` notifications.
- GoogleTest unit, concurrency, and multi-process test suites ([test_time.cpp](test/test_time.cpp), [test_logger.cpp](test/test_logger.cpp), [test_yaml_parser.cpp](test/test_yaml_parser.cpp), [test_shm.cpp](test/test_shm.cpp), [test_mempool.cpp](test/test_mempool.cpp), [test_packet_buffer.cpp](test/test_packet_buffer.cpp), [test_ipc_pubsub.cpp](test/test_ipc_pubsub.cpp), [test_seam_synchronizer.cpp](test/test_seam_synchronizer.cpp)) and shared test utilities ([utils.hpp](test/utils.hpp), including `AlignedBuffer` and `uniqueTestName`), auto-registered as `miniawarch-test-*` targets in [xmake.lua](xmake.lua).
- GitHub Actions CI workflow ([ci.yml](.github/workflows/ci.yml)) running `xmake build -g tests` and `xmake test -g tests -v` across `release`, `debug`, and ASan + UBSan builds on `ubuntu-22.04` and `ubuntu-24.04`.
- Repository governance, product requirements, layered design docs with bilingual SVG pipeline diagrams, and brand assets: [CONTRIBUTING.md](CONTRIBUTING.md), [AGENTS.md](AGENTS.md), [CHANGELOG.md](CHANGELOG.md), [docs/PRD.md](docs/PRD.md), [docs/PRD.zh_CN.md](docs/PRD.zh_CN.md), [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), [docs/ARCHITECTURE.zh_CN.md](docs/ARCHITECTURE.zh_CN.md), and light/dark SVG logos under `docs/assets/logo/`.

### Changed

- Hardened `osal/shm` ([shm.hpp](include/miniawarch/osal/shm.hpp), [shm_impl.hpp](include/miniawarch/impl/osal/shm_impl.hpp)) with self-contained header inclusion, `ShmOpenMode` (`CreateExclusive`, `CreateOrRecover`, `OpenExisting`), `memfd_create()` with size sealing (`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`) for `SHMType::Anonymous`, exclusive file-lock stale-owner recovery for `Normal` and `Persistent`, `isOwner()`/`isCreated()`/`name()`/`fd()`, and deadline-bounded sizing waits.
- Refactored `utils/mempool` ([mempool.hpp](include/miniawarch/utils/mempool.hpp), [mempool_impl.hpp](include/miniawarch/impl/utils/mempool_impl.hpp)) to lay out `PoolHeader`, embedded `FreeSlotRing`, 64-byte-isolated `SlotMetaTable` with packed `[48-bit generation | 16-bit refcount]` single-word CAS, and 64-byte-strided `SlotData` with move-only RAII `WriteHandle` and `ReadHandle` views.
- Moved `packet_buffer` and `crc` headers under `include/miniawarch/utils/` and refactored `utils/packet_buffer` ([packet_buffer.hpp](include/miniawarch/utils/packet_buffer.hpp), [packet_buffer_impl.hpp](include/miniawarch/impl/utils/packet_buffer_impl.hpp)) around a 192-byte three-cache-line `ControlBlock` with relaxed atomic descriptor words and `tryReserve()`/`commit()`/`tryAcquire()` reusing `MemPool` handles.
- Updated `utils/seqlock` ([seqlock.hpp](include/miniawarch/utils/seqlock.hpp)) with C++20 `std::atomic_ref` relaxed payload copy helpers and bounded O(1) latest-wins `seqlock_batch_read()`.
- Refactored `comm/ipc` ([publisher.hpp](include/miniawarch/comm/ipc/publisher.hpp), [publisher_impl.hpp](include/miniawarch/impl/comm/ipc/publisher_impl.hpp), [subscriber.hpp](include/miniawarch/comm/ipc/subscriber.hpp), [subscriber_impl.hpp](include/miniawarch/impl/comm/ipc/subscriber_impl.hpp)) onto CRTP `PublisherBase`/`SubscriberBase` with compile-time 64-byte dual-channel dispatch, `tryLoan()`/`publish()`/`tryBorrow()`/`subscribe()`, full `TopicHeader` contract validation, and O(1) late joining.
- Refactored `utils/logger` ([logger.hpp](include/miniawarch/utils/logger.hpp), [logger_impl.hpp](include/miniawarch/impl/utils/logger_impl.hpp)) into a zero-heap dual-queue (`MpmcQueue`) asynchronous logger featuring `ConsoleAppender`, rotating `FileAppender`, compile-time level stripping, per-tag/substring/keyword filtering, `hexdump`, assertion hooks, and `LOG_*` / `LOG_PRINTF_*` / `LOG_FMT_*` macros.
- Hardened `utils/mpmc_queue` ([mpmc_queue.hpp](include/miniawarch/utils/mpmc_queue.hpp), [mpmc_queue_impl.hpp](include/miniawarch/impl/utils/mpmc_queue_impl.hpp)) with allocator support, compile-time lock-free validation, and monotonic write-position inspection.
- Reorganized built-in `.proto` schemas (`imu.proto`, `servo.proto`) under `include/miniawarch/comm/msg/` and math headers (`eigen.hpp`, `tf.hpp`) under `include/miniawarch/utils/`.
- Updated [xmake.lua](xmake.lua) to pin `eigen 5.0.0`, `rapidyaml 0.16.0`, `nanopb 0.4.9.3`, and `gtest 1.17.0` with `aarch64` cross-compilation options (`--target_cpu`, `--sysroot`, `--static_link`).
- Rewrote [README.md](README.md), [docs/README.zh_CN.md](docs/README.zh_CN.md), [docs/DEV_SETUP.md](docs/DEV_SETUP.md), and [docs/DEV_SETUP.zh_CN.md](docs/DEV_SETUP.zh_CN.md) in Microsoft Learn / Azure Markdown format.

### Removed

- Legacy architecture diagrams, hardware pinout images under `docs/assets/`, and the superseded EasyLogger draft design specification under `docs/superpowers/specs/`.
- Unused math placeholder headers `include/miniawarch/utils/maths/pid.hpp` and `include/miniawarch/utils/maths/rt_eigen.hpp`.

[Unreleased]: https://github.com/AwakeLion-Robot-Lab/miniAWARCH/commits/main
