<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="docs/assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="docs/assets/logo/logo.svg" width="420" />
</picture>

*Lightweight C++20 real-time robotics framework for resource-constrained Linux boards*

[![CI](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml/badge.svg)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache%202.0-blue.svg)](LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-00599C.svg)](xmake.lua)
[![Platform](https://img.shields.io/badge/Platform-aarch64%20%7C%20x86__64%20Linux-green.svg)](docs/DEV_SETUP.md)
[![Kernel](https://img.shields.io/badge/Kernel-PREEMPT__RT-orange.svg)](https://wiki.linuxfoundation.org/realtime/start)
[![Build](https://img.shields.io/badge/Build-xmake%20%3E%3D%202.9.8-22b573.svg)](xmake.lua)

English | [简体中文](docs/README.zh_CN.md)

</div>

> [!NOTE]
> `miniAWARCH` is currently at version `0.0.1-alpha`, please just stay tuned.

## Target users and scenarios

`miniAWARCH` serves embedded C++ developers building robotics applications on resource-constrained Linux single-board computers. Typical workloads include multi-process zero-copy data exchange on the board, high-frequency sensor estimation, closed-loop actuator control, peripheral driver integration, and lightweight remote debugging.

## Highlights

- **On-board vision and control over one pub/sub API**: Camera, LiDAR, estimation, and control processes share large frames (`> 64` bytes) in place through `/dev/shm` zero-copy pools and small high-rate messages (`<= 64` bytes) through inline seqlock rings using the same `Publisher` and `Subscriber` interface.
- **Self-healing publisher restarts**: When a driver or node exits unexpectedly, restarting the publisher automatically cleans up stale `/dev/shm` segments and resumes publishing while running subscribers keep reading safely.
- **Time-bounded multi-sensor sync**: Stereo cameras, LiDAR, and IMU streams with different rates and jitter pair up within a strict nanosecond disparity bound via `SeamSynchronizer`, consuming each frame once and releasing zero-copy handles immediately.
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
| `miniawarch-comm`      | Static library           | `include/miniawarch/comm/`                            | Shared-memory `Publisher`, `Subscriber`, wire layout, and `zenoh-pico` C++ remote channel wrappers.                               |
| `miniawarch-comm-msgs` | Static library (planned) | `include/miniawarch/comm/msg/`                        | Standard fixed-width `.proto` messages generated via `nanopb`, compiled by default and installed with generated `*.pb.h` and `.proto` files. |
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
| Package repository | `awakelion-xmake-repo` & `xmake-repo`                           | Supplies pinned versions `eigen 5.0.0`, `rapidyaml 0.16.0`, `nanopb 0.4.9.3`, and `gtest 1.17.0` (test suites).                                  |
| Message generation | `protoc` and `nanopb` generator                                 | Required when compiling `.proto` definitions in `include/miniawarch/comm/msg/`.                                                                  |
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

For payloads larger than 64 bytes, `Publisher` switches at compile time to a zero-copy pool topic: `Publisher::tryLoan()` reserves a writable `MemPool::WriteHandle`, `Publisher::publish(std::move(handle))` commits it, and `Subscriber::tryBorrow()` returns a read-only `MemPool::ReadHandle` pointing directly into shared memory.

## Development and integration

### Repository layout

| Path                               | Purpose                                                                                                          |
| ---------------------------------- | ---------------------------------------------------------------------------------------------------------------- |
| `include/miniawarch/<layer>/`      | Public headers (`osal`, `hal`, `utils`, `comm`, `core`).                                                         |
| `include/miniawarch/impl/<layer>/` | Template and inline implementation headers paired with public headers.                                           |
| `include/miniawarch/comm/msg/`     | Built-in `.proto` standard message definitions (`imu.proto`, `servo.proto`).                                     |
| `docs/`                            | Bilingual documentation and visual assets.                                                                       |
| `examples/`                        | Runnable example programs (added in Phase 1, built via explicit `xmake` targets).                                |
| `test/`                            | GoogleTest unit and concurrency tests (`utils.hpp` and `*.cpp`, auto-registered as `miniawarch-test-*` targets). |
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
- **Installed prefix for CMake and `pkg-config`**: Run `xmake install -o <prefix>` with `utils.install.cmake_importfiles` and `utils.install.pkgconfig_importfiles` enabled on library targets to export headers (including generated `*.pb.h` and `.proto` files), `*Config.cmake`, and `.pc` files for standard `find_package` discovery.

## Project status, roadmap, and contributing

### Module status (`0.0.1-alpha`)

| Module                      | Files                                                                                                    | Status                                      |
| --------------------------- | -------------------------------------------------------------------------------------------------------- | ------------------------------------------- |
| `osal/shm`                  | `shm.hpp`, `shm_impl.hpp`                                                                                | Implemented                                 |
| `osal/time`                 | `time.hpp`, `time_impl.hpp`                                                                              | Implemented                                 |
| `utils` alignment and lock-free queues | `align.hpp`, `seqlock.hpp`, `spsc_queue.hpp`, `mpmc_queue.hpp`                                     | Implemented                                 |
| `utils/logger`              | `logger.hpp`, `logger_impl.hpp`                                                                          | Implemented                                 |
| `utils/yaml_parser`         | `yaml_parser.hpp`, `yaml_parser_impl.hpp`                                                                | Implemented                                 |
| `utils/mempool` and `packet_buffer` | `mempool.hpp`, `packet_buffer.hpp` | Implemented |
| `comm` local IPC and sync | `layout.hpp`, `base_publisher.hpp`, `base_subscriber.hpp`, `publisher.hpp`, `subscriber.hpp`, `seam_synchronizer.hpp` | Implemented |
| `comm/msg` standard schemas | `imu.proto`, `servo.proto`                                                                               | Schema defined (`nanopb` target in Phase 1) |
| `osal` runtime primitives   | `event.hpp`, `rt_thread.hpp`                                                                             | Planned                                     |
| `comm` remote and real-time | `bridge.hpp`, `zenoh_*.hpp`, `rt_publisher.hpp`, `rt_subscriber.hpp`                                     | Planned                                     |
| `core` runtime              | `node.hpp`, `rt_node.hpp`, `executor.hpp`, `lifecycle.hpp`                                               | Planned                                     |
| `hal` and `utils` extras    | `gpio.hpp`, `pwm.hpp`, `spi.hpp`, `uart.hpp`, `crc.hpp`, `eigen.hpp`, `tf.hpp`                           | Planned                                     |

### Roadmap

1. **Phase 1: Communication and infrastructure**: Complete remaining `osal` primitives (regular threads, `rt_thread`, and `event`) and `utils/crc`; wire `comm/msg` `nanopb` generation and header installation; integrate `zenoh-pico` C++ wrappers with shared-memory zero-copy topic bridging; add `rt_publisher`/`rt_subscriber`; and add runnable `examples/` targets.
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
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause | Fixed-size pre-allocated memory pool (`MemPool`), embedded lock-free `FreeSlotRing`, 64-byte cache-line isolation, and reference-counted zero-copy packet handles (`PacketBuffer`, `WriteHandle`, and `ReadHandle`) inspired by `rte_mempool`, `rte_ring`, and `rte_mbuf`. |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT          | Compile-time log level stripping, per-tag/substring/keyword filtering, bitmask metadata formatting, ANSI level coloring, `hexdump`, and size-based rotating file naming in `utils/logger`.                                                                        |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0   | `CLOCK_MONOTONIC` + `TIMER_ABSTIME` phase-locked periodic waiting, O(1) missed-tick advancement, and separation between OS timing primitives and upper-layer scheduling policies in `osal/time`.                                                                  |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0   | Loaned-message zero-copy publishing workflow (`tryLoan()` and `publish(std::move(handle))`), hierarchical `<namespace>/<topic>` topic addressing in `comm`, and the `Node`/`Executor`/`Lifecycle` runtime model planned for `miniawarch-core`.                    |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause | IEEE RTSS 2023 optimal bounded-disparity multi-channel message synchronization algorithm ported to zero-allocation variadic C++20 in `comm/ipc/seam_synchronizer.hpp`.                                                                                           |

## Next steps

- [Product requirements](docs/PRD.md)
- [Layered architecture and design](docs/ARCHITECTURE.md)
- [Set up the development environment](docs/DEV_SETUP.md)
- [Contribute to miniAWARCH](CONTRIBUTING.md)
- [View changelog](CHANGELOG.md)
