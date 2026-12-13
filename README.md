<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="docs/assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="docs/assets/logo/logo.svg" width="420" />
</picture>

*Lightweight C++20 real-time robotics framework for resource-constrained Linux boards*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&label=CI&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache%202.0-0078D4?style=flat-square&labelColor=2B2B2B)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-005A9E?style=flat-square&labelColor=2B2B2B)](xmake.lua)
[![Platform](https://img.shields.io/badge/Platform-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&labelColor=2B2B2B)](docs/DEV_SETUP.md)
[![Kernel](https://img.shields.io/badge/Kernel-PREEMPT__RT-D83B01?style=flat-square&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start)
[![Build](https://img.shields.io/badge/Build-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&labelColor=2B2B2B)](xmake.lua)

English | [简体中文](docs/README.zh_CN.md)

</div>

> [!NOTE]
> `miniAWARCH` is at version `0.0.1-alpha`; modules outside the implemented set remain under development.

## Target users and scenarios

`miniAWARCH` serves embedded C++ developers building robotics applications on resource-constrained Linux single-board computers. Typical workloads include multi-process zero-copy data exchange on the board, high-frequency sensor estimation, closed-loop actuator control, peripheral driver integration, and lightweight remote debugging.

## Highlights

- **On-board vision, planning, and control over one pub/sub API**: Small fixed POD samples (`<= 64` bytes) travel over inline `/dev/shm` seqlock rings, large fixed or variable-length POD frames (`RawVariable<HeaderT>` / `is_raw_variable_v`) share `/dev/shm` zero-copy pools in place, and non-POD C++ structures serialize directly into pre-allocated pool slots via FlatBuffers (`comm/serializer.hpp`) with zero-copy table views, automatic build-time `.fbs` traits generation (`rule("miniawarch.flatbuffers")`), and single-encode remote forwarding.
- **Self-healing publisher restarts**: When a driver or node exits unexpectedly, restarting the publisher automatically cleans up stale `/dev/shm` segments and resumes publishing while running subscribers keep reading safely.
- **Bounded-disparity and rate-driven multi-sensor sync**: Unified under CRTP `BaseSynchronizer`, `SeamSynchronizer` pairs multi-rate streams within a strict nanosecond disparity bound while `LatestTimeSynchronizer` tracks online channel arrival rates with automatic late-pivot failover and zero-order hold upsampling.
- **Steady real-time loops with visible overruns**: Publishing, subscribing, logging, and periodic waiting stay lock-free, heap-allocation-free, and `noexcept`, while `PeriodicTimer` wakes on a monotonic phase grid and reports exact jitter and missed ticks on overrun.
- **Field-ready logging and power-loss-safe configuration**: `utils/logger` isolates `ERROR` and `FATAL` events in a dedicated queue while batching writes to reduce SD/eMMC wear, and `utils/yaml_parser` validates hot reloads before applying them and saves files atomically against sudden power loss.
- **Multi-board isolation and clear diagnostics**: `<namespace>/<topic>` names separate streams across boards and match the Phase 1 `zenoh-pico` remote bridge, startup mismatches fail immediately, and drops or overruns are tracked through atomic counters.

## Architecture and module boundaries

`miniAWARCH` follows a bottom-up unidirectional dependency hierarchy. Core libraries contain generic Linux abstractions, while board-specific vendor SDK adapters and robot application logic live in external adapters or downstream repositories.

```mermaid
flowchart TB
    App["Downstream applications and board adapters"]
    Core["miniawarch-core (Node, RtNode, Executor, Lifecycle)"]
    Comm["miniawarch-comm (SHM IPC, miniawarch-comm-msgs, zenoh-pico bridge)"]
    Utils["miniawarch-utils (Lock-free queues, MemPool, Seqlock, Logger, YAML, Maths)"]
    AL["miniawarch-al (OSAL and Linux HAL)"]

    App --> Core
    App --> Comm
    Core --> Comm
    Core --> Utils
    Core --> AL
    Comm --> Utils
    Comm --> AL
    Utils --> AL
```

| Build target           | Kind                     | Header directory                                      | Scope                                                                                                                                        |
| ---------------------- | ------------------------ | ----------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| `miniawarch-al`        | Header-only              | `include/miniawarch/osal/`, `include/miniawarch/hal/` | POSIX shared memory, threads and real-time threads, clocks, events, and generic Linux GPIO, PWM, SPI, and UART interfaces.                   |
| `miniawarch-utils`     | Header-only              | `include/miniawarch/utils/`                           | Alignment helpers, lock-free `SpscQueue`, `MpmcQueue`, `Seqlock`, `MemPool`, `PacketBuffer`, CRC utilities, logger, YAML parser, and math utilities. |
| `miniawarch-comm`      | Header-only              | `include/miniawarch/comm/`                            | Shared-memory `Publisher`, `Subscriber`, wire layout, FlatBuffers `Serializer`, multi-channel synchronizers, and planned `zenoh-pico` C++ remote wrappers. |
| `miniawarch-comm-msgs` | Header-only              | `include/miniawarch/comm/msg/`                        | Built-in standard FlatBuffers `.fbs` schemas (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`) compiled into `miniawarch/comm/msg/*_generated.h` and `*_traits.hpp` via `rule("miniawarch.flatbuffers")` and exported by `xmake install`. |
| `miniawarch-core`      | Header-only              | `include/miniawarch/core/`                            | Node lifecycle management, regular and real-time node abstractions, and executors.                                                           |

## Hardware platforms and software dependencies

### Runtime environments

| Platform                  | Role                                           | Kernel guidance                                                                                            |
| ------------------------- | ---------------------------------------------- | ---------------------------------------------------------------------------------------------------------- |
| `aarch64` (ARMv8-A) Linux | Embedded target deployment                     | Compatible with standard Linux kernels; `PREEMPT_RT` is recommended when scheduling `rt_thread` workloads. |
| `x86_64` (`amd64`) Linux  | Host development, unit testing, and simulation | Standard Linux kernel (WSL2 or Linux containers are supported on Windows hosts).                           |

### Toolchain and third-party dependencies

| Category           | Requirement                                                     | Notes                                                                                                                                            |
| ------------------ | --------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| Build system       | `xmake >= 2.9.8`                                                | Configured in [xmake.lua](xmake.lua) under namespace `fosu-awakelion`.                                                                           |
| Compiler           | GCC or Clang supporting `C17` (`gnu17`) and `C++20` (`gnuxx20`) | Cross-compilation targets `aarch64-linux-gnu`.                                                                                                   |
| System libraries   | `pthread`, `rt`, `m`, `dl`                                      | Standard POSIX Linux libraries.                                                                                                                  |
| Package repository | `awakelion-xmake-repo` & `xmake-repo`                           | Supplies pinned versions `eigen 5.0.0`, `rapidyaml 0.16.0`, `flatbuffers v25.12.19`, and `gtest 1.17.0` (test suites).                           |
| Schema compiler    | `flatc` and `tools/fbs_traits_gen.cpp`                          | `xmake` fetches `flatbuffers v25.12.19` automatically; `rule("miniawarch.flatbuffers")` runs `flatc` and compiles `tools/fbs_traits_gen.cpp` on the host to emit `*_generated.h` and `*_traits.hpp` headers. |
| Remote telemetry   | `zenoh-pico` (required dependency, integration in Phase 1)      | Wrapped in C++ classes that reuse local IPC shared-memory topic names and payloads for zero-copy exposure to tools such as `rqt` and `Foxglove`. |

## Quick start

For complete toolchain installation on Linux, WSL2, or cross-compilation hosts, see [Set up the development environment](docs/DEV_SETUP.md).

### amd64 (x86_64) Linux

1. Clone the repository:

   ```bash
   git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
   cd miniAWARCH
   ```
2. Configure and build in release mode:

   ```bash
   xmake f -m release
   xmake
   ```
3. Build and run the two-process `Imu` shared-memory publish and subscribe example under `examples/` once Phase 1 example targets are added:

   ```bash
   xmake build miniawarch-example-imu-pub miniawarch-example-imu-sub
   ```

### arm64 (aarch64) Linux

- **Native build on an `aarch64` board**:

  ```bash
  git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
  cd miniAWARCH
  xmake f -m release
  xmake
  ```
- **Cross-compilation from an `x86_64` Linux host**:

  ```bash
  xmake f -p linux -a arm64 -m release \
      --sdk=/usr \
      --cross=aarch64-linux-gnu- \
      --target_cpu=cortex-a53 \
      --sysroot=/path/to/aarch64-sysroot
  xmake
  ```

  Copy the built example binaries to the target board and run the publisher and subscriber processes in two shells.

### Minimal publish and subscribe snippet

The snippet below shows the `Publisher` and `Subscriber` interface in [publisher.hpp](include/miniawarch/comm/ipc/publisher.hpp) and [subscriber.hpp](include/miniawarch/comm/ipc/subscriber.hpp):

```cpp
#include <cstdint>
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"

struct ImuSample {
    std::uint64_t timestamp_us;
    std::uint32_t seq;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accel_x;
    float accel_y;
    float accel_z;
};

// Process A: publish latest IMU frames over shared memory
miniawarch::comm::ipc::Publisher<ImuSample> pub("sensors/imu");
ImuSample tx { 1000, 1, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F };
pub.publish(tx);

// Process B: read the latest IMU frame
miniawarch::comm::ipc::Subscriber<ImuSample> sub("sensors/imu");
ImuSample rx {};
if (sub.subscribe(rx))
{
    // Process rx.seq and sensor fields
}
```

For fixed POD payloads larger than 64 bytes, `Publisher` switches at compile time via `layout::getChannelMode<MsgT>()` to a zero-copy `RawPool` topic: `Publisher::tryLoan()` reserves a writable `MemPool::WriteHandle`, `Publisher::publish(std::move(handle))` commits it, and `Subscriber::tryBorrow()` returns a read-only `MemPool::ReadHandle` pointing directly into shared memory. Variable-length POD payloads (`RawVariable<HeaderT>` or `is_raw_variable_v<MsgT>`) construct `Publisher<MsgT>(topic, capacity, depth)` and commit exact frame sizes via `publish(std::move(handle), size)`. Non-POD C++ messages serialize directly into pre-allocated `SerializedPool` slots via FlatBuffers with zero heap allocation, supporting both `subscribe(out)` unpacking and verified zero-copy views via `tryBorrow()` and `Serializer<MsgT>::tryView(*handle)`. Targets attaching `add_rules("miniawarch.flatbuffers")` compile `.fbs` schemas into `*_generated.h` and `*_traits.hpp` automatically (emitting `is_raw_variable_v`, `channel_mode_v`, and `FlatBuffersTableMeta` so `FlatBuffersNativeTable` types work with `Publisher<FooT>` and `Subscriber<FooT>` directly), while custom C++ types can specialize `SerializerTraits<MsgT>` in [serializer.hpp](include/miniawarch/comm/serializer.hpp).

## Development and integration

### Repository layout

| Path                               | Purpose                                                                                                          |
| ---------------------------------- | ---------------------------------------------------------------------------------------------------------------- |
| `include/miniawarch/<layer>/`      | Public headers (`osal`, `hal`, `utils`, `comm`, `core`).                                                         |
| `include/miniawarch/impl/<layer>/` | Template and inline implementation headers paired with public headers.                                           |
| `include/miniawarch/comm/msg/`     | Built-in standard FlatBuffers message schemas (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`) compiled and exported by `miniawarch-comm-msgs`. |
| `tools/`                           | Host build-time code generators (`fbs_traits_gen.cpp` emits `*_traits.hpp` from FlatBuffers `.bfbs` schemas).    |
| `docs/`                            | Bilingual documentation and visual assets.                                                                       |
| `examples/`                        | Runnable example programs (added in Phase 1, built via explicit `xmake` targets).                                |
| `test/`                            | GoogleTest unit and concurrency tests (`utils.hpp`, `fbs/*.fbs`, and `*.cpp`, auto-registered as `miniawarch-test-*` targets). |
| `xmake.lua`                        | Build targets, pinned packages, and cross-compilation configuration.                                             |

### Build options and code style

`xmake.lua` exposes three command-line build options:

| Option          | Default | Effect                                                                    |
| --------------- | ------- | ------------------------------------------------------------------------- |
| `--target_cpu`  | `""`    | Sets `-mcpu=<cpu>` on `arm64`/`aarch64` (falls back to `-march=armv8-a`). |
| `--sysroot`     | `""`    | Passes `--sysroot=<path>` to compiler, assembler, and linker flags.       |
| `--static_link` | `false` | Passes `-static` when linking executables.                                |

- Debug mode (`xmake f -m debug`) compiles with `-g` and `-O0`.
- Standard messages, examples, and tests (`xmake build -g tests` and `xmake test -g tests -v`) are controlled through `xmake` targets.
- Code formatting and comment style follow [.clang-format](.clang-format) and the reference implementations in [mpmc_queue.hpp](include/miniawarch/utils/mpmc_queue.hpp) and [mpmc_queue_impl.hpp](include/miniawarch/impl/utils/mpmc_queue_impl.hpp).

### Downstream integration

Downstream projects can consume `miniAWARCH` through three paths:

- **`xmake` package repository**: Declare `awakelion-xmake-repo` and `add_requires("miniawarch")` to link only the required module targets.
- **`xrepo-cmake` in CMake projects**: Include `xrepo.cmake` and call `xrepo_package("miniawarch")` to inherit the package definition and transitive dependencies directly from `awakelion-xmake-repo`.
- **Installed prefix for CMake and `pkg-config`**: Run `xmake install -o <prefix>` to install all public and generated message headers (`miniawarch/comm/msg/*_generated.h`, `*_traits.hpp`), an aggregated component-aware `miniAWARCHConfig.cmake`, an architecture-independent `miniAWARCHConfigVersion.cmake`, per-target `*Targets.cmake` files (`cxx_std_20` and inter-target links), and `.pc` files via `rule("miniawarch.install_export")`.

## Project status, roadmap, and contributing

### Module status (`0.0.1-alpha`)

| Module                      | Files                                                                                                    | Status                                      |
| --------------------------- | -------------------------------------------------------------------------------------------------------- | ------------------------------------------- |
| `osal/shm`                  | `shm.hpp`, `shm_impl.hpp`                                                                                | Implemented                                 |
| `osal/time`                 | `time.hpp`, `time_impl.hpp`                                                                              | Implemented                                 |
| `utils` alignment, CRC, and lock-free queues | `align.hpp`, `crc.hpp`, `crc_impl.hpp`, `seqlock.hpp`, `spsc_queue.hpp`, `mpmc_queue.hpp`                      | Implemented                                 |
| `utils/logger`              | `logger.hpp`, `logger_impl.hpp`                                                                          | Implemented                                 |
| `utils/yaml_parser`         | `yaml_parser.hpp`, `yaml_parser_impl.hpp`                                                                | Implemented                                 |
| `utils/mempool` and `packet_buffer` | `mempool.hpp`, `packet_buffer.hpp` | Implemented |
| `comm` local IPC, serialization, and sync | `layout.hpp`, `serializer.hpp`, `base_publisher.hpp`, `base_subscriber.hpp`, `base_synchronizer.hpp`, `publisher.hpp`, `subscriber.hpp`, `seam_synchronizer.hpp`, `latest_time_synchronizer.hpp` | Implemented |
| `tools/fbs_traits_gen`      | `tools/fbs_traits_gen.cpp`, `rule("miniawarch.flatbuffers")` in `xmake.lua`                              | Implemented                                 |
| `comm/msg` standard schemas and install | `header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs` (`miniawarch-comm-msgs`), `rule("miniawarch.install_export")` | Implemented                                 |
| `osal` threads and events   | `event.hpp`, `rt_thread.hpp`                                                                             | Planned                                     |
| `comm` remote and real-time | `bridge.hpp`, `zenoh_*.hpp`, `rt_publisher.hpp`, `rt_subscriber.hpp`                                     | Planned                                     |
| `core` runtime              | `node.hpp`, `rt_node.hpp`, `executor.hpp`, `lifecycle.hpp`                                               | Planned                                     |
| `hal` and `utils` math      | `gpio.hpp`, `pwm.hpp`, `spi.hpp`, `uart.hpp`, `eigen.hpp`, `tf.hpp`                                      | Planned                                     |

### Roadmap

1. **Phase 1: Communication and infrastructure**: Implement remaining `osal` modules (regular threads, `rt_thread`, and `event`); integrate `zenoh-pico` C++ wrappers with shared-memory zero-copy topic bridging and `IpcLogAppender`; add `rt_publisher`/`rt_subscriber`; and add runnable `examples/` targets.
2. **Phase 2: Host framework, math, and ReadTheDocs**: Implement `utils/eigen` and `utils/tf` to support perception and VIO communication workloads, `miniawarch-core` (`Node`, `RtNode`, `Executor`, `Lifecycle`), and a lock-free double-buffered atomic parameter reconfigure channel for real-time loops; close the phase with ReadTheDocs documentation covering both the API reference and a practical cookbook built around runnable examples (starting with an accessible `comm` pipeline walkthrough).
3. **Phase 3: Generic Linux HAL and target board validation**: Implement generic Linux `hal` drivers (GPIO, PWM, SPI, UART) and complete full-system validation on ARM64 Cortex-A boards, including the SG2002-based LicheeRV Nano and Galaxy-Pi.
4. **Phase 4: Architecture expansion**: Extend platform support to 32-bit ARM and RISC-V Linux targets.

### License and contributing

`miniAWARCH` is licensed under the [Apache License 2.0](LICENSE). To report bugs, propose features, or submit pull requests, see [Contribute to miniAWARCH](CONTRIBUTING.md).

## Acknowledgments

`miniAWARCH` draws design inspiration from the following open-source projects:

| Project                                                                     | License      | Referenced design                                                                                                                                                                                                                                                 |
| --------------------------------------------------------------------------- | ------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0   | `LogLevel`, `LogEvent`, `BaseAppender`, `ConsoleAppender`, `FileAppender`, `Logger`, and `LoggerManager` class hierarchy in `utils/logger`, plus `TicToc` and `Latency` test utilities in `test/utils.hpp`.                                                       |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib   | x86_64 AVX-512 + `VPCLMULQDQ` + `SSE4.2` `CRC-32C` fusion kernel (`v3s1_s3`) and `xnmodp` GF(2) shift-folding helper adapted in `utils/crc`.                                                                                                                      |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause | Fixed-size pre-allocated memory pool (`MemPool`), embedded lock-free `FreeSlotRing`, 64-byte cache-line isolation, and reference-counted zero-copy packet handles (`PacketBuffer`, `WriteHandle`, and `ReadHandle`) inspired by `rte_mempool`, `rte_ring`, and `rte_mbuf`. |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT          | Compile-time log level stripping, per-tag/substring/keyword filtering, bitmask metadata formatting, ANSI level coloring, `hexdump`, and size-based rotating file naming in `utils/logger`.                                                                        |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0   | Zero-copy cross-language binary serialization format, custom `Allocator` in-slot tail-aligned construction, and runtime `Verifier` backing `ChannelMode::SerializedPool` in `comm/serializer.hpp`.                                                                 |
| [google/crc32c](https://github.com/google/crc32c)                           | BSD-3-Clause | Compact 4-bit nibble GF(2) skip-table layout (`[8][16]`) adapted in `utils/crc` to keep multi-lane shift tables compact in L1 data cache.                                                                                                                         |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0   | `CLOCK_MONOTONIC` + `TIMER_ABSTIME` phase-locked periodic waiting, O(1) missed-tick advancement, and separation between OS timing helpers and upper-layer scheduling policies in `osal/time`.                                                                  |
| [Kronuz/crc32c](https://github.com/Kronuz/crc32c)                           | MIT          | Single-header C++20 runtime-dispatched CRC architecture with function-level `target` attributes, 3-way interleaved `SSE4.2` and `ARMv8` `CRC32` lanes, compile-time GF(2) shift arithmetic, `Slicing-by-8` fallback, and `constexpr` `combine()` adapted in `utils/crc`. |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause | `LatestTime` online EMA arrival-rate estimation, automatic late-pivot failover, and zero-order hold upsampling ported to zero-allocation C++20 on top of `BaseSynchronizer` in `comm/ipc/latest_time_synchronizer.hpp`.                                           |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0   | Loaned-message zero-copy publishing workflow (`tryLoan()` and `publish(std::move(handle))`), hierarchical `<namespace>/<topic>` topic addressing in `comm`, and the `Node`/`Executor`/`Lifecycle` runtime model planned for `miniawarch-core`.                    |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0   | Build-time schema-to-traits header generation pattern (`rosidl_generator_traits`) adapted in `tools/fbs_traits_gen.cpp` and `rule("miniawarch.flatbuffers")` to emit compile-time `channel_mode_v`, `is_raw_variable_v`, and `FlatBuffersTableMeta` traits from `.bfbs` schemas. |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause | IEEE RTSS 2023 optimal bounded-disparity multi-channel message synchronization algorithm ported to zero-allocation variadic C++20 in `comm/ipc/seam_synchronizer.hpp`.                                                                                           |
| [zlib-ng](https://github.com/zlib-ng/zlib-ng)                               | zlib         | x86_64 `PCLMULQDQ` and `VPCLMULQDQ` parallel folding and two-stage Barrett reduction for IEEE `CRC-32` adapted in `utils/crc`.                                                                                                                                    |

## Next steps

- [Product requirements](docs/PRD.md)
- [Layered architecture and design](docs/ARCHITECTURE.md)
- [Set up the development environment](docs/DEV_SETUP.md)
- [Contribute to miniAWARCH](CONTRIBUTING.md)
- [View changelog](CHANGELOG.md)
