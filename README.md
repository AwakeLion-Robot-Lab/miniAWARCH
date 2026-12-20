<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="docs/assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="docs/assets/logo/logo.svg" width="420" />
</picture>

*Lightweight C++20 real-time robotics framework for resource-constrained Linux boards*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&logo=githubactions&logoColor=white&label=&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/-Apache%202.0-0078D4?style=flat-square&logo=apache&logoColor=white&labelColor=2B2B2B)](LICENSE)
[![C++20](https://img.shields.io/badge/-C%2B%2B20-005A9E?style=flat-square&logo=cplusplus&logoColor=white&labelColor=2B2B2B)](xmake.lua)
[![Platform](https://img.shields.io/badge/-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&logo=linux&logoColor=white&labelColor=2B2B2B)](docs/DEV_SETUP.md)
[![Kernel](https://img.shields.io/badge/-PREEMPT__RT-D83B01?style=flat-square&logo=linuxfoundation&logoColor=white&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start)
[![Build](https://img.shields.io/badge/-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCA2NCA2NCI%2BPGRlZnM%2BPGNsaXBQYXRoIGlkPSJjIj48Y2lyY2xlIGN4PSIzMiIgY3k9IjMyIiByPSIyNCIvPjwvY2xpcFBhdGg%2BPC9kZWZzPjxjaXJjbGUgY3g9IjMyIiBjeT0iMzIiIHI9IjI5IiBmaWxsPSJub25lIiBzdHJva2U9IiNmZmYiIHN0cm9rZS13aWR0aD0iNSIvPjxnIGNsaXAtcGF0aD0idXJsKCNjKSI%2BPHBvbHlnb24gcG9pbnRzPSIwLDY0IDY0LDY0IDY0LDU1IDQsMTggMCwxOCIgZmlsbD0iI2ZmZiIgZmlsbC1vcGFjaXR5PSIuNTUiLz48cG9seWdvbiBwb2ludHM9IjY0LDkgNjQsNjQgMCw2NCAwLDQ1IDYwLDgiIGZpbGw9IiNmZmYiIGZpbGwtb3BhY2l0eT0iLjg1Ii8%2BPC9nPjwvc3ZnPg%3D%3D&labelColor=2B2B2B)](xmake.lua)

English | [简体中文](docs/README.zh_CN.md)

</div>

> [!NOTE]
> `miniAWARCH` is at version `0.0.1-alpha`; modules outside the implemented set remain under development.

## Target users and scenarios

On a Linux board, one process can publish sensor readings while several others use them at different rates. An estimator might integrate every sample, while a monitor refreshes 50 times a second. With `miniAWARCH`, both can read the same topic and track their own progress.

`miniAWARCH` is for embedded C++ developers building robotics applications on resource-constrained Linux single-board computers. Typical workloads include multi-process image processing, state estimation, closed-loop actuator control, peripheral drivers, and remote diagnostics.

## Highlights

- **Read a sample.** A topic such as `sensors/imu` has one publisher and can have several subscribers. Each subscriber reads the latest value by default. For consecutive samples, select `ReceivePolicy::Sequential` and check `ReceiveInfo::missed` on each read.
- **Share a frame.** Small fixed POD messages travel by value through an inline `/dev/shm` ring. For large or variable-length frames, write directly into a pool slot with `tryLoan()` and read it with `tryBorrow()`. A reader can verify and inspect a FlatBuffers table in the slot where the publisher encoded it.
- **Recover from a process exit.** After a driver restarts, an existing subscriber calls `tryReconnect()` to receive new frames. Its outstanding handles still keep older frames readable. A publisher can use `cleanupDeadSubscribers()` to release references left by terminated subscribers.
- **Group inputs.** Both synchronizers share `BaseSynchronizer`. `SEAMSynchronizer` pairs images within a nanosecond timestamp bound and limits how many borrows can wait. `LatestTimeSynchronizer` estimates input rates, selects a new trigger after a timeout, and reuses slower samples within an age limit.
- **Measure timing and wait for events.** `PeriodicTimer` schedules deadlines against a monotonic clock and records `TickInfo::jitter()` and `missed_ticks`. `Event` wraps Linux `eventfd` for coalescing and semaphore notifications, and `WaitSet` multiplexes events and file descriptors with monotonic deadlines.
- **Record field data.** The logger queues `ERROR` and `FATAL` events separately and batches writes to SD or eMMC storage. The YAML parser validates changes before applying them. Saving synchronizes the file, replaces it atomically, and synchronizes the parent directory.
- **Identify devices and diagnose failures.** Use `<namespace>/<topic>` to distinguish streams from several boards. Startup checks the protocol and type. At runtime, track publish drops, skipped commits, and missed deadlines separately. The planned `zenoh-pico` bridge will reuse the topic names and encoded payloads for remote inspection.

## Architecture and module boundaries

Arrows point to dependencies. Dashed arrows show planned integrations. The headers in `include/miniawarch/` provide generic interfaces. Board adapters handle vendor SDKs and pin assignments. Applications define control policies.

```mermaid
flowchart TB
    App["Downstream applications and board adapters"]
    Core["miniawarch-core (planned: Node, RtNode, Executor, Lifecycle)"]
    Msgs["miniawarch-comm-msgs (generated messages)"]
    Comm["miniawarch-comm (shared-memory IPC, synchronization; planned: zenoh-pico bridge)"]
    Utils["miniawarch-utils (lock-free queues, MemPool, Seqlock, logging, YAML; planned: math)"]
    AL["miniawarch-al (shared memory, clocks, events; planned: threads, Linux HAL)"]

    App -.-> Core
    Core -.-> Comm
    Core -.-> Utils
    Core -.-> AL
    App --> Msgs
    App --> Comm
    Msgs --> Comm
    Comm --> Utils
    Comm --> AL
```

| Build target           | Kind            | Header directory               | Scope                                                                                                                                                                                                                                     |
| ---------------------- | --------------- | ------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `miniawarch-al`        | Header-only     | `include/miniawarch/osal/`     | POSIX shared memory, clocks, periodic timers, and Linux event waiting.                                                                                                                                                                    |
| `miniawarch-utils`     | Header-only     | `include/miniawarch/utils/`    | Alignment helpers, queues, `Seqlock`, `MemPool`, `PacketBuffer`, CRCs, logging, and YAML configuration.                                                                                                                                   |
| `miniawarch-comm`      | Header-only     | `include/miniawarch/comm/`     | Shared-memory `Publisher`, `Subscriber`, wire layout, FlatBuffers `Serializer`, multi-channel synchronizers, and planned `zenoh-pico` C++ remote wrappers.                                                                                |
| `miniawarch-comm-msgs` | Header-only     | `include/miniawarch/comm/msg/` | Built-in standard FlatBuffers `.fbs` schemas (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`) compiled into `miniawarch/comm/msg/*_generated.h` and `*_traits.hpp` via `rule("miniawarch.flatbuffers")` and exported by `xmake install`. |
| `miniawarch-core`      | Reserved target | `include/miniawarch/core/`     | Planned node lifecycle management and executors.                                                                                                                                                                                          |

## Hardware platforms and software dependencies

### Runtime environments

| Platform                  | Role                                           | Kernel guidance                                                                                                      |
| ------------------------- | ---------------------------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| `aarch64` (ARMv8-A) Linux | Embedded deployment                            | Local IPC runs on a standard kernel. Measure scheduling jitter on the board under load when evaluating `PREEMPT_RT`. |
| `x86_64` (`amd64`) Linux  | Host development, unit testing, and simulation | Standard Linux kernel (WSL2 or Linux containers are supported on Windows hosts).                                     |

### Toolchain and third-party dependencies

| Category           | Requirement                                                     | Notes                                                                                                                                                                                                        |
| ------------------ | --------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| Build system       | `xmake >= 2.9.8`                                                | Configured in [xmake.lua](xmake.lua) under namespace `fosu-awakelion`.                                                                                                                                       |
| Compiler           | GCC or Clang supporting `C17` (`gnu17`) and `C++20` (`gnuxx20`) | Cross-compilation targets `aarch64-linux-gnu`.                                                                                                                                                               |
| System libraries   | `pthread`, `rt`, `m`, `dl`                                      | Standard POSIX Linux libraries.                                                                                                                                                                              |
| Package repository | `awakelion-xmake-repo` & `xmake-repo`                           | Supplies pinned versions `eigen 5.0.0`, `rapidyaml 0.16.0`, `flatbuffers v25.12.19`, and `gtest 1.17.0` (test suites).                                                                                       |
| Schema compiler    | `flatc` and `tools/fbs_traits_gen.cpp`                          | `xmake` fetches `flatbuffers v25.12.19` automatically; `rule("miniawarch.flatbuffers")` runs `flatc` and compiles `tools/fbs_traits_gen.cpp` on the host to emit `*_generated.h` and `*_traits.hpp` headers. |
| Remote telemetry   | `zenoh-pico` (required for the Phase 1 bridge)                  | The proposed C++ bridge will borrow local frames and forward the payload to tools such as Foxglove, PlotJuggler, `rqt`, and `awakelion-viewer`.                                                              |

## Quick start

### Build and test on amd64 (x86_64) Linux

On `x86_64` or `aarch64` Linux, install [the development tools](docs/DEV_SETUP.md) and check that your user can write to `/dev/shm`. For cross-compilation, follow [the board build instructions](docs/DEV_SETUP.md#cross-compile-for-aarch64).

```bash
git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
cd miniAWARCH
xmake f -m release -y
xmake
xmake build -g tests
xmake test -g tests -v
```

See [test_ipc_pubsub.cpp](test/test_ipc_pubsub.cpp) for communication between processes and [test_fbs_pubsub.cpp](test/test_fbs_pubsub.cpp) for generated message types.

### Run on arm64 (aarch64) Linux

For a native build, run these commands on the board:

```bash
git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
cd miniAWARCH
xmake f -m release -y
xmake
xmake build -g tests
xmake test -g tests -v
```

To cross-compile from an `x86_64` host, enter the repository and set the CPU and `sysroot` to match the board:

```bash
xmake f -p linux -a arm64 -m release \
    --sdk=/usr \
    --cross=aarch64-linux-gnu- \
    --target_cpu=cortex-a53 \
    --sysroot=/path/to/aarch64-sysroot
xmake
xmake build -g tests
```

Copy the test executables and their runtime dependencies to the board and run them there. Phase 1 includes two planned targets in `examples/`, `miniawarch-example-imu-pub` and `miniawarch-example-imu-sub`, for running the publisher and subscriber in separate terminals.

### Publish and read an IMU sample

This program uses [Publisher](include/miniawarch/comm/ipc/publisher.hpp) and [Subscriber](include/miniawarch/comm/ipc/subscriber.hpp) to send and receive one six-axis sample in the same process. Save it as `sample.cpp` in the repository root. When splitting the example into separate processes, start the publisher first so the subscriber can open `sensors/imu`.

```cpp
#include <cstdint>
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"

struct ImuSample {
    std::uint64_t timestamp_us;
    std::uint32_t seq;
    float gyro_x, gyro_y, gyro_z;
    float accel_x, accel_y, accel_z;

    bool operator==(const ImuSample&) const = default;
};

int main()
{
    using namespace miniawarch::comm;
    ipc::Publisher<ImuSample> pub("sensors/imu");
    ipc::Subscriber<ImuSample> sub("sensors/imu", ReceivePolicy::Sequential);
    const ImuSample sent{1000, 1, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F};
    if (!pub.publish(sent))
    {
        return 1;
    }
    ImuSample received{};
    ReceiveInfo info{};
    if (!sub.subscribe(received, info) || received != sent)
    {
        return 2;
    }
    return info.sequence == 0 && info.missed == 0 ? 0 : 3;
}
```

Set `FLATBUFFERS_INCLUDE` to the directory containing `flatbuffers/flatbuffers.h` from FlatBuffers `v25.12.19`. Exit status `0` means the sample and delivery information matched, `1` means publication failed, `2` means the sample was missing or incorrect, and `3` indicates an unexpected sequence or skip count. The application sets `seq` to 1. The first commit has `sequence` 0.

```bash
g++ -std=c++20 -Iinclude -I"$FLATBUFFERS_INCLUDE" sample.cpp -pthread -lrt -o sample
./sample
```

### Select a message type

- **Fixed data.** `Inline` copies messages that satisfy `RawPodMessageCpt` and fit in 64 bytes. Larger fixed messages use `RawPool`. To avoid copying, fill a slot from `tryLoan()`, commit it with `publish(std::move(handle))`, and read it with `tryBorrow()`.
- **Variable data.** Mark the header with `RawVariable<HeaderT>` or `is_raw_variable_v`. Pass `(topic, capacity, depth)` to the publisher and commit the number of bytes written with `publish(std::move(handle), size)`.
- **FlatBuffers tables.** Use the generated native type, such as `LogT`. A borrowed handle keeps the verified `Serializer<MsgT>::tryView(*handle)` view valid. Unpacking into a C++ object with `subscribe(out)` can allocate memory for strings and vectors. See [serializer.hpp](include/miniawarch/comm/serializer.hpp) for custom `SerializerTraits`.

`layout::getChannelMode<MsgT>()` selects the channel at compile time. `RawPool` uses `MemPool::WriteHandle` for a writable slot and `MemPool::ReadHandle` for a read-only slice. In `SerializedPool`, `FixedSlotAllocator` lets FlatBuffers build backward from the end of a preallocated slot.

Add `add_rules("miniawarch.flatbuffers")` and the `.fbs` files to the target. On the host, `flatc` emits `*_generated.h` and `.bfbs`. [fbs_traits_gen.cpp](tools/fbs_traits_gen.cpp) reads the binary schema and writes `is_raw_variable_v`, `channel_mode_v`, and `FlatBuffersTableMeta` into `*_traits.hpp`. Native objects satisfying `FlatBuffersNativeTableCpt` work directly with `Publisher<FooT>` and `Subscriber<FooT>`. The rule processes root identifiers, nested alignment requirements, and `(raw_variable)` annotations.

### Recover after a process exits

Schedule these checks outside the periodic data path. The application controls the check interval.

- Call `sub.tryReconnect()` on the subscriber thread after an interruption. On `ReconnectStatus::Reconnected`, the existing subscriber reads from the replacement publisher. Previously borrowed frames keep their original mapping.
- For a pool topic, call `pub.cleanupDeadSubscribers()` to release references left by terminated subscribers. The result reports cleaned registrations, cleared references, and slots available for reuse.

See [process recovery](docs/ARCHITECTURE.md#recover-after-a-process-exits) for missing publishers, incompatible types, and inherited file descriptors.

## Development and integration

### Repository layout

| Path                               | Purpose                                                                                                                                          |
| ---------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| `include/miniawarch/<layer>/`      | Public headers (`osal`, `hal`, `utils`, `comm`, `core`).                                                                                         |
| `include/miniawarch/impl/<layer>/` | Template and inline implementation headers paired with public headers.                                                                           |
| `include/miniawarch/comm/msg/`     | Built-in standard FlatBuffers message schemas (`header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs`) compiled and exported by `miniawarch-comm-msgs`. |
| `tools/`                           | Host build-time code generators (`fbs_traits_gen.cpp` emits `*_traits.hpp` from FlatBuffers `.bfbs` schemas).                                    |
| `docs/`                            | Bilingual documentation and visual assets.                                                                                                       |
| `test/`                            | GoogleTest unit and concurrency tests (`utils.hpp`, `fbs/*.fbs`, and `*.cpp`, auto-registered as `miniawarch-test-*` targets).                   |
| `xmake.lua`                        | Build targets, pinned packages, and cross-compilation configuration.                                                                             |

### Build options and code style

`xmake.lua` exposes three command-line build options:

| Option          | Default | Effect                                                                    |
| --------------- | ------- | ------------------------------------------------------------------------- |
| `--target_cpu`  | `""`    | Sets `-mcpu=<cpu>` on `arm64`/`aarch64` (falls back to `-march=armv8-a`). |
| `--sysroot`     | `""`    | Passes `--sysroot=<path>` to compiler, assembler, and linker flags.       |
| `--static_link` | `false` | Passes `-static` when linking executables.                                |

- Debug mode (`xmake f -m debug`) compiles with `-g` and `-O0`.
- `miniawarch-comm-msgs` generates the standard messages. The `tests` group builds all GoogleTest targets.
- Code formatting and comment style follow [.clang-format](.clang-format) and the reference implementations in [mpmc_queue.hpp](include/miniawarch/utils/mpmc_queue.hpp) and [mpmc_queue_impl.hpp](include/miniawarch/impl/utils/mpmc_queue_impl.hpp).

### Downstream integration

- **xmake.** Register `awakelion-xmake-repo`, then call `add_requires("miniawarch")` and link the modules you use.
- **CMake with `xrepo-cmake`.** Include `xrepo.cmake` and call `xrepo_package("miniawarch")` to use the package and its dependencies.
- **Local installation.** Run `xmake install -o <prefix>`. The `miniawarch.install_export` and `miniawarch.flatbuffers` rules install public headers, `miniawarch/comm/msg/*_generated.h`, and `*_traits.hpp`. CMake's `find_package` uses `miniAWARCHConfig.cmake` for component lookup and `miniAWARCHConfigVersion.cmake` for version checks. Each `*Targets.cmake` declares `cxx_std_20` and module dependencies. Projects using `pkg-config` can load the `.pc` files. See [installation options](docs/DEV_SETUP.md#install-the-configured-build) for multiarch directories.

## Project status, roadmap, and contributing

### Module status (`0.0.1-alpha`)

| Module                                       | Files                                                                                                                                                                                            | Status      |
| -------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ----------- |
| `osal/shm`                                   | `shm.hpp`, `shm_impl.hpp`                                                                                                                                                                        | Implemented |
| `osal/time`                                  | `time.hpp`, `time_impl.hpp`                                                                                                                                                                      | Implemented |
| `osal/event`                                 | `event.hpp`, `event_impl.hpp`                                                                                                                                                                    | Implemented |
| `utils` alignment, CRC, and lock-free queues | `align.hpp`, `crc.hpp`, `crc_impl.hpp`, `seqlock.hpp`, `spsc_queue.hpp`, `mpmc_queue.hpp`                                                                                                        | Implemented |
| `utils/logger`                               | `logger.hpp`, `logger_impl.hpp`                                                                                                                                                                  | Implemented |
| `utils/yaml_parser`                          | `yaml_parser.hpp`, `yaml_parser_impl.hpp`                                                                                                                                                        | Implemented |
| `utils/mempool` and `packet_buffer`          | `mempool.hpp`, `packet_buffer.hpp`                                                                                                                                                               | Implemented |
| `comm` local IPC, serialization, and sync    | `layout.hpp`, `serializer.hpp`, `base_publisher.hpp`, `base_subscriber.hpp`, `base_synchronizer.hpp`, `publisher.hpp`, `subscriber.hpp`, `seam_synchronizer.hpp`, `latest_time_synchronizer.hpp` | Implemented |
| `tools/fbs_traits_gen`                       | `tools/fbs_traits_gen.cpp`, `rule("miniawarch.flatbuffers")` in `xmake.lua`                                                                                                                      | Implemented |
| `comm/msg` standard schemas and install      | `header.fbs`, `imu.fbs`, `servo.fbs`, `log.fbs` (`miniawarch-comm-msgs`), `rule("miniawarch.install_export")`                                                                                    | Implemented |
| `osal/rt_thread`                             | `rt_thread.hpp`                                                                                                                                                                                  | Planned     |
| `comm` remote and real-time                  | `bridge.hpp`, `zenoh_*.hpp`, `rt_publisher.hpp`, `rt_subscriber.hpp`                                                                                                                             | Planned     |
| `core` runtime                               | `node.hpp`, `rt_node.hpp`, `executor.hpp`, `lifecycle.hpp`                                                                                                                                       | Planned     |
| `hal` and `utils` math                       | `gpio.hpp`, `pwm.hpp`, `spi.hpp`, `uart.hpp`, `eigen.hpp`, `tf.hpp`                                                                                                                              | Planned     |

### Roadmap

1. **Phase 1: Communication and infrastructure**: Implement remaining `osal` thread wrappers (regular threads and `rt_thread`); integrate `zenoh-pico` C++ wrappers with shared-memory zero-copy topic bridging and `IpcLogAppender`; add `rt_publisher`/`rt_subscriber`; and add runnable `examples/` targets.
2. **Phase 2: Host framework, math, and ReadTheDocs**: Implement `utils/eigen` and `utils/tf` to support perception and VIO communication workloads, `miniawarch-core` (`Node`, `RtNode`, `Executor`, `Lifecycle`), and a lock-free double-buffered atomic parameter reconfigure channel for real-time loops; close the phase with ReadTheDocs documentation covering both the API reference and a practical cookbook built around runnable examples (starting with an accessible `comm` pipeline walkthrough).
3. **Phase 3: Generic Linux HAL and target board validation**: Implement generic Linux `hal` drivers (GPIO, PWM, SPI, UART) and complete full-system validation on ARM64 Cortex-A boards, including the SG2002-based LicheeRV Nano and Galaxy-Pi.
4. **Phase 4: Architecture expansion**: Extend platform support to 32-bit ARM and RISC-V Linux targets.

### License and contributing

`miniAWARCH` is licensed under the [Apache License 2.0](LICENSE). To report bugs, propose features, or submit pull requests, see [Contribute to miniAWARCH](CONTRIBUTING.md).

## Acknowledgments

`miniAWARCH` draws design inspiration from the following open-source projects:

| Project                                                                     | License          | Referenced design                                                                                                                                                                                                                                                                                                                        |
| --------------------------------------------------------------------------- | ---------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0       | `LogLevel`, `LogEvent`, `BaseAppender`, `ConsoleAppender`, `FileAppender`, `Logger`, and `LoggerManager` class hierarchy in `utils/logger`, plus `TicToc` and `Latency` test utilities in `test/utils.hpp`.                                                                                                                              |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib       | x86_64 AVX-512 + `VPCLMULQDQ` + `SSE4.2` `CRC-32C` fusion kernel (`v3s1_s3`) and `xnmodp` GF(2) shift-folding helper adapted in `utils/crc`.                                                                                                                                                                                             |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause     | `rte_mempool`, `rte_ring`, and `rte_mbuf` informed the design of fixed-stride slots, cache-line isolation, and zero-copy packet handles.                                                                                                                                                                                                 |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT              | Compile-time log level stripping, per-tag/substring/keyword filtering, bitmask metadata formatting, ANSI level coloring, `hexdump`, and size-based rotating file naming in `utils/logger`.                                                                                                                                               |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)             | Apache-2.0 / MIT | Unified `WaitSet` multiplexing across native event notifications and raw operating-system file descriptors informed `osal/event`.                                                                                                                                                                                                        |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0       | Zero-copy cross-language binary serialization format, custom `Allocator` in-slot tail-aligned construction, and runtime `Verifier` backing `ChannelMode::SerializedPool` in `comm/serializer.hpp`.                                                                                                                                       |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0       | `CLOCK_MONOTONIC` + `TIMER_ABSTIME` phase-locked periodic waiting, O(1) missed-tick advancement, and separation between OS timing helpers and upper-layer scheduling policies in `osal/time`.                                                                                                                                            |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause     | `LatestTimeSynchronizer` adapts the rate estimator, trigger selection, and reuse of slower samples from `LatestTime`.                                                                                                                                                                                                                    |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0       | Loaned-message zero-copy publishing workflow (`tryLoan()` and `publish(std::move(handle))`), hierarchical `<namespace>/<topic>` topic addressing in `comm`, static `WaitSet`/`GuardCondition` separation and `waitUntil()` semantics in `osal/event`, and the `Node`/`Executor`/`Lifecycle` runtime model planned for `miniawarch-core`. |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0       | Build-time schema-to-traits header generation pattern (`rosidl_generator_traits`) adapted in `tools/fbs_traits_gen.cpp` and `rule("miniawarch.flatbuffers")` to emit compile-time `channel_mode_v`, `is_raw_variable_v`, and `FlatBuffersTableMeta` traits from `.bfbs` schemas.                                                         |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause     | IEEE RTSS 2023 optimal bounded-disparity multi-channel message synchronization algorithm ported to zero-allocation variadic C++20 in `comm/ipc/seam_synchronizer.hpp`.                                                                                                                                                                   |

## Next steps

- [Product requirements](docs/PRD.md)
- [Layered architecture and design](docs/ARCHITECTURE.md)
- [Set up the development environment](docs/DEV_SETUP.md)
- [Contribute to miniAWARCH](CONTRIBUTING.md)
- [View changelog](CHANGELOG.md)
