# Changelog

All notable changes to this project are documented in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

- `osal/time` header-only timing module ([time.hpp](include/miniawarch/osal/time.hpp), [time_impl.hpp](include/miniawarch/impl/osal/time_impl.hpp)) with 8-byte trivially copyable `Duration`, CRTP `TimePointBase`, clock-domain-isolated `MonotonicTimePoint` (`CLOCK_MONOTONIC`) and `RealtimeTimePoint` (`CLOCK_REALTIME`), `EINTR`-retrying `sleepUntil` / `sleepFor` / `spinUntil`, phase-locked `PeriodicTimer` returning `TickInfo` with skip-missed overrun recovery, and `Stopwatch`.
- `utils/yaml_parser` thread-safe YAML configuration module ([yaml_parser.hpp](include/miniawarch/utils/yaml_parser.hpp), [yaml_parser_impl.hpp](include/miniawarch/impl/utils/yaml_parser_impl.hpp)) backed by `rapidyaml 0.16.0`, supporting dot-path traversal, typed scalar and container serialization, atomic POSIX file persistence, strong-exception-safe hot reload, and `onChange` / `offChange` notifications.
- GoogleTest unit and concurrency test suites ([test_time.cpp](test/test_time.cpp), [test_logger.cpp](test/test_logger.cpp), [test_yaml_parser.cpp](test/test_yaml_parser.cpp)) and shared test utilities ([utils.hpp](test/utils.hpp)), auto-registered as `miniawarch-test-*` targets in [xmake.lua](xmake.lua).
- GitHub Actions CI workflow ([ci.yml](.github/workflows/ci.yml)) running `xmake test` across `release`, `debug`, and ASan + UBSan builds on `ubuntu-22.04` and `ubuntu-24.04`.
- Repository governance, layered design docs, and brand assets: [CONTRIBUTING.md](CONTRIBUTING.md), [AGENTS.md](AGENTS.md), [CHANGELOG.md](CHANGELOG.md), [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md), [docs/ARCHITECTURE.zh_CN.md](docs/ARCHITECTURE.zh_CN.md), and light/dark SVG logos under `docs/assets/logo/`.

### Changed

- Refactored `utils/logger` ([logger.hpp](include/miniawarch/utils/logger.hpp), [logger_impl.hpp](include/miniawarch/impl/utils/logger_impl.hpp)) into a zero-heap dual-queue (`MpmcQueue`) asynchronous logger featuring `ConsoleAppender`, rotating `FileAppender`, compile-time level stripping, per-tag/substring/keyword filtering, `hexdump`, assertion hooks, and `LOG_*` / `LOG_PRINTF_*` / `LOG_FMT_*` macros.
- Hardened `utils/mpmc_queue` ([mpmc_queue.hpp](include/miniawarch/utils/mpmc_queue.hpp), [mpmc_queue_impl.hpp](include/miniawarch/impl/utils/mpmc_queue_impl.hpp)) with allocator support, compile-time lock-free validation, and monotonic write-position inspection.
- Reorganized built-in `.proto` schemas (`imu.proto`, `servo.proto`) under `include/miniawarch/comm/msg/` and math headers (`eigen.hpp`, `tf.hpp`) under `include/miniawarch/utils/`.
- Updated [xmake.lua](xmake.lua) to pin `eigen 5.0.0`, `rapidyaml 0.16.0`, `nanopb 0.4.9.3`, and `gtest 1.17.0` with `aarch64` cross-compilation options (`--target_cpu`, `--sysroot`, `--static_link`).
- Rewrote [README.md](README.md), [docs/README.zh_CN.md](docs/README.zh_CN.md), [docs/DEV_SETUP.md](docs/DEV_SETUP.md), and [docs/DEV_SETUP.zh_CN.md](docs/DEV_SETUP.zh_CN.md) in Microsoft Learn / Azure Markdown format.

### Removed

- Legacy architecture diagrams, hardware pinout images under `docs/assets/`, and the superseded EasyLogger draft design specification under `docs/superpowers/specs/`.
- Unused math placeholder headers `include/miniawarch/utils/maths/pid.hpp` and `include/miniawarch/utils/maths/rt_eigen.hpp`.

[Unreleased]: https://github.com/AwakeLion-Robot-Lab/miniAWARCH/commits/main
