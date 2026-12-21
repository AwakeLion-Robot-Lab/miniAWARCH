<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="docs/assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="docs/assets/logo/logo.svg" width="420" />
</picture>

*Lightweight C++20 real-time robotics framework for resource-constrained Linux boards*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&logo=githubactions&logoColor=white&label=&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml) [![License](https://img.shields.io/badge/-Apache%202.0-0078D4?style=flat-square&logo=apache&logoColor=white&labelColor=2B2B2B)](LICENSE) [![C++20](https://img.shields.io/badge/-C%2B%2B20-005A9E?style=flat-square&logo=cplusplus&logoColor=white&labelColor=2B2B2B)](xmake.lua) [![Platform](https://img.shields.io/badge/-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&logo=linux&logoColor=white&labelColor=2B2B2B)](docs/DEV_SETUP.md) [![Kernel](https://img.shields.io/badge/-PREEMPT__RT-D83B01?style=flat-square&logo=linuxfoundation&logoColor=white&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start) [![Build](https://img.shields.io/badge/-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCA2NCA2NCI%2BPGRlZnM%2BPGNsaXBQYXRoIGlkPSJjIj48Y2lyY2xlIGN4PSIzMiIgY3k9IjMyIiByPSIyNCIvPjwvY2xpcFBhdGg%2BPC9kZWZzPjxjaXJjbGUgY3g9IjMyIiBjeT0iMzIiIHI9IjI5IiBmaWxsPSJub25lIiBzdHJva2U9IiNmZmYiIHN0cm9rZS13aWR0aD0iNSIvPjxnIGNsaXAtcGF0aD0idXJsKCNjKSI%2BPHBvbHlnb24gcG9pbnRzPSIwLDY0IDY0LDY0IDY0LDU1IDQsMTggMCwxOCIgZmlsbD0iI2ZmZiIgZmlsbC1vcGFjaXR5PSIuNTUiLz48cG9seWdvbiBwb2ludHM9IjY0LDkgNjQsNjQgMCw2NCAwLDQ1IDYwLDgiIGZpbGw9IiNmZmYiIGZpbGwtb3BhY2l0eT0iLjg1Ii8%2BPC9nPjwvc3ZnPg%3D%3D&labelColor=2B2B2B)](xmake.lua)

English | [简体中文](docs/README.zh_CN.md)

</div>

> [!NOTE]
> `miniAWARCH` (`0.0.1-alpha`) is still in an early development phase — please stay tuned! We hope you enjoy using it once we ship the first stable release. :>

## Contents

- [Contents](#contents)
- [Introduction](#introduction)
  - [What is miniAWARCH?](#what-is-miniawarch)
  - [Can and Can not](#can-and-can-not)
  - [Where does it fit?](#where-does-it-fit)
- [Supported Platforms](#supported-platforms)
- [Quickstart](#quickstart)
  - [Build and run tests](#build-and-run-tests)
  - [Your first zero-copy Pub/Sub](#your-first-zero-copy-pubsub)
  - [Drop it into your own project](#drop-it-into-your-own-project)
- [Architecture](#architecture)
- [Roadmap](#roadmap)
- [Documentation](#documentation)
- [Contributing](#contributing)
- [Acknowledgments](#acknowledgments)
- [License](#license)

## Introduction

### What is miniAWARCH?

Welcome to `miniAWARCH`, a header-only C++20 real-time robotics framework built for resource-constrained Linux single-board computers.

If you run acquisition, state estimation, closed-loop control, and recording as separate Linux processes on one board, `miniAWARCH` lets them share data directly over POSIX shared memory with no central broker daemon. Hot paths stay lock-free, free of heap allocations, and `noexcept`, while Linux OFD file locks let surviving processes recover cleanly when a publisher or subscriber crashes.

### Can and Can not

**What `miniAWARCH` can do today:**

- **Share data across processes over three compile-time channels**: small fixed POD samples (`<= 64 B`) travel through an inline `/dev/shm` seqlock ring; large fixed and variable-length POD frames share physical RAM pages via zero-copy `tryLoan()` / `tryBorrow()` handles; non-POD FlatBuffers tables encode in place from the slot tail and verify directly via `tryView()`.
- **Serve mixed readers on one topic**: each subscriber picks `ReceivePolicy::Latest` or `ReceivePolicy::Sequential` independently and tracks skipped commits through `ReceiveInfo::missed` and `getMissedCount()`.
- **Recover from crashed processes**: `Subscriber::tryReconnect()` moves readers onto a restarted publisher while keeping existing `ReadHandle` mappings readable; `Publisher::cleanupDeadSubscribers()` reclaims slots pinned by `SIGKILL`-terminated subscribers while leaving live readers untouched.
- **Synchronize multi-sensor streams with zero heap allocation**: `SEAMSynchronizer` enforces a strict nanosecond disparity bound while reserving pool headroom; `LatestTimeSynchronizer` tracks arrival rates online, fails over silent trigger channels, and bounds zero-order hold reuse with `setMaxAge<I>()`.
- **Handle Linux real-time primitives and utilities out of the box**: POSIX shared memory (`osal/shm`), isolated monotonic and wall clocks with phase-locked `PeriodicTimer` (`osal/time`), `eventfd` plus zero-allocation `WaitSet` (`osal/event`), auto-joining real-time `Thread` with `CPUSet` and `lockProcessMemory()` (`osal/thread`), lock-free queues, dual-queue async logging, power-loss-safe YAML 1.2 config, and hardware-accelerated CRC.

**What `miniAWARCH` stays out of:**

- **No central broker daemon**: local IPC runs peer-to-peer through `/dev/shm` and kernel locks.
- **No vendor board SDKs or robot-specific policies in core headers**: pinouts, sensor part numbers, kinematics, and control laws stay in external board adapters and downstream apps.
- **No heavy distributed DDS middleware**: remote debugging and telemetry stay scoped to a lightweight `zenoh-pico` bridge (Phase 1) that forwards local shared-memory slices.

### Where does it fit?

- **High-rate control loops**: pair `osal/thread`, `PeriodicTimer`, and inline 64-byte seqlock topics for 1 kHz IMU and actuator loops where heap allocations and lock contention hurt tail latency.
- **Multi-process perception and estimation**: publish one camera frame or LiDAR cloud so perception, VIO, and recording processes borrow the same physical pages concurrently and survive individual process crashes.
- **Tight ARM64 single-board computers**: keep binary footprint, memory overhead, and `mlockall` reservations predictable on compact embedded Linux boards.

## Supported Platforms

| Platform / Tool  | Requirement                                                                | Notes                                                                                                               |
| ---------------- | -------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------- |
| `aarch64` Linux  | Primary embedded target                                                    | Runs on standard kernels; evaluate `PREEMPT_RT` when scheduling `SchedPolicy::Fifo` or `SchedPolicy::RR` workloads. |
| `x86_64` Linux   | Host development and CI                                                    | Tested on Ubuntu 22.04 and 24.04; Windows hosts work via WSL2 or Linux containers.                                  |
| Compiler         | GCC or Clang (`gnu17`, `gnuxx20`)                                          | Cross-compilation uses the `aarch64-linux-gnu` toolchain.                                                           |
| Build system     | `xmake >= 2.9.8`                                                           | Configured in [xmake.lua](xmake.lua) under namespace `fosu-awakelion`.                                              |
| System libraries | `pthread`, `rt`, `m`, `dl`                                                 | Standard POSIX Linux runtime libraries.                                                                             |
| Pinned packages  | `eigen 5.0.0`, `rapidyaml 0.16.0`, `flatbuffers v25.12.19`, `gtest 1.17.0` | Fetched automatically from `awakelion-xmake-repo` and `xmake-repo`.                                                 |

## Quickstart

### Build and run tests

Make sure you are on `x86_64` or `aarch64` Linux with `xmake >= 2.9.8` and write access to `/dev/shm` (full tool installation, `aarch64` cross-compilation, and `PREEMPT_RT` permissions live in [docs/DEV_SETUP.md](docs/DEV_SETUP.md)):

```bash
git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
cd miniAWARCH
xmake f -m release -y
xmake build -g tests
xmake test -g tests -v
```

### Your first zero-copy Pub/Sub

Save this snippet as `sample.cpp` in the repository root. When you split the publisher and subscriber into two separate processes, start the publisher first so the topic mapping exists under `/dev/shm`.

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

    const ImuSample sent { 1000, 1, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F };
    if (!pub.publish(sent))
    {
        return 1;
    }

    ImuSample received {};
    ReceiveInfo info {};
    if (!sub.subscribe(received, info) || received != sent)
    {
        return 2;
    }

    return info.sequence == 0 && sub.getMissedCount() == 0 ? 0 : 3;
}
```

Compile and run with `FLATBUFFERS_INCLUDE` pointing to FlatBuffers `v25.12.19`:

```bash
g++ -std=c++20 -Iinclude -I"$FLATBUFFERS_INCLUDE" sample.cpp -pthread -lrt -o sample
./sample
```

`ImuSample` is 40 bytes (`<= 64 B`), so `layout::getChannelMode<ImuSample>()` routes it automatically to `ChannelMode::Inline`. Larger fixed structs and variable-length frames route to zero-copy `RawPool` (`tryLoan()` / `tryBorrow()`), while FlatBuffers native tables route to `SerializedPool`. See [test/test_ipc_pubsub.cpp](test/test_ipc_pubsub.cpp) and [test/test_fbs_pubsub.cpp](test/test_fbs_pubsub.cpp) for full multi-process examples.

### Drop it into your own project

Install headers, generated standard messages, CMake packages, and `pkg-config` files into any prefix:

```bash
xmake install -o /path/to/prefix
```

Then pull the components you need in CMake:

```cmake
find_package(miniAWARCH REQUIRED COMPONENTS miniawarch-comm miniawarch-comm-msgs)
target_link_libraries(your_app PRIVATE miniAWARCH::miniawarch-comm miniAWARCH::miniawarch-comm-msgs)
```

You can also consume `miniAWARCH` directly through `awakelion-xmake-repo` (`add_requires("miniawarch")`), `xrepo-cmake`, or `pkg-config`.

## Architecture

Arrows point toward dependencies; dashed arrows mark planned integrations.

```mermaid
flowchart TB
    App["Downstream applications and board adapters"]
    Core["miniawarch-core (Planned: Node, RtNode, Executor, Lifecycle)"]
    Msgs["miniawarch-comm-msgs (Generated standard messages)"]
    Comm["miniawarch-comm (Tri-channel IPC, synchronizers; Phase 1: zenoh-pico)"]
    Utils["miniawarch-utils (Queues, Seqlock, MemPool, PacketBuffer, Logger, YAML, CRC)"]
    AL["miniawarch-al (SHM, Time, Event, Thread; Planned: Linux HAL)"]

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

| Target                 | Header directory               | Responsibility                                                                                               |
| ---------------------- | ------------------------------ | ------------------------------------------------------------------------------------------------------------ |
| `miniawarch-al`        | `include/miniawarch/osal/`     | POSIX shared memory, clocks, periodic timers, Linux events and `WaitSet`, real-time threads.                 |
| `miniawarch-utils`     | `include/miniawarch/utils/`    | Alignment helpers, CRC, lock-free queues, seqlock, `MemPool`, `PacketBuffer`, async logger, YAML 1.2 config. |
| `miniawarch-comm`      | `include/miniawarch/comm/`     | Wire layout, FlatBuffers slot serializer, tri-channel IPC pub/sub, `SEAM` and `LatestTime` synchronizers.    |
| `miniawarch-comm-msgs` | `include/miniawarch/comm/msg/` | Built-in `.fbs` schemas (`Header`, `Imu`, `Servo`, `Log`) compiled into headers and compile-time traits.     |
| `miniawarch-core`      | `include/miniawarch/core/`     | Planned runtime layer for node lifecycles, executors, and lock-free parameter updates.                       |

Want to follow the design reasoning behind every layer, memory layout, and protocol evolution? Head over to [docs/design/README.md](docs/design/README.md).

## Roadmap

| Module                                                                                           | Status  | Highlights                                                                                                                |
| ------------------------------------------------------------------------------------------------ | ------- | ------------------------------------------------------------------------------------------------------------------------- |
| `osal/shm`, `osal/time`, `osal/event`, `osal/thread`                                             | Ready   | Shared memory with OFD locks, saturating clocks, `eventfd` + `WaitSet`, auto-joining RT `Thread` and `CPUSet`.            |
| `utils` (`align`, `crc`, queues, `seqlock`, `mempool`, `packet_buffer`, `logger`, `yaml_parser`) | Ready   | Lock-free primitives, v3 pool and v4 packet buffer, dual-queue async logger, YAML 1.2 atomic save, hardware CRC.          |
| `comm` local IPC, FlatBuffers traits, synchronizers, `comm/msg`                                  | Ready   | Tri-channel pub/sub (`TopicHeader` v4), `fbs_traits_gen`, `SEAMSynchronizer`, `LatestTimeSynchronizer`, standard schemas. |
| `comm/web` (`zenoh-pico` bridge, `IpcLogAppender`), `rt_publisher`/`rt_subscriber`, `examples/`  | Phase 1 | Zero-copy remote observation for Foxglove, PlotJuggler, `rqt`, and runnable multi-process examples.                       |
| `utils/eigen`, `utils/tf`, `miniawarch-core`, ReadTheDocs                                        | Phase 2 | Host framework for perception and VIO, node lifecycle and executor, atomic parameter channel, API reference and cookbook. |
| Linux `hal` (`gpio`, `pwm`, `spi`, `uart`) and ARM64 board bring-up                              | Phase 3 | Generic Linux peripheral drivers verified on SG2002 LicheeRV Nano and Galaxy-Pi.                                          |
| 32-bit ARM and RISC-V Linux                                                                      | Phase 4 | Expanded target architecture toolchain and runtime support.                                                               |

See [.todo](.todo) and [docs/PRD.md](docs/PRD.md) for detailed milestones and acceptance criteria.

## Documentation

| Document                                                                                                 | Audience                      | What you'll find                                                                                                     |
| -------------------------------------------------------------------------------------------------------- | ----------------------------- | -------------------------------------------------------------------------------------------------------------------- |
| [Development Setup](docs/DEV_SETUP.md) ([中文](docs/DEV_SETUP.zh_CN.md))                                 | New users and integrators     | Toolchain install, native and `aarch64` cross-builds, `xmake install`, `PREEMPT_RT` permissions, `pre-commit`.       |
| [Design Index](docs/design/README.md) ([中文](docs/design/README.zh_CN.md))                              | Readers and reviewers         | Layer map, source directory index, cross-layer invariants, verification matrix, and links to all module design docs. |
| [Comm IPC Design](docs/design/comm-ipc.md) ([中文](docs/design/comm-ipc.zh_CN.md))                       | IPC users and contributors    | Guided design walkthrough (1–3), serializer benchmarks, wire layouts, sequential gaps, and crash recovery.           |
| [Synchronizer Design](docs/design/comm-synchronizer.md) ([中文](docs/design/comm-synchronizer.zh_CN.md)) | Multi-sensor pipeline authors | `BaseSynchronizer`, `SEAMSynchronizer`, `LatestTimeSynchronizer`, pool headroom, and period-domain failover.         |
| [OSAL Design](docs/design/osal.md) ([中文](docs/design/osal.zh_CN.md))                                   | Systems developers            | Design rationale and implementation of `shm`, `time`, `event`, and `thread`.                                         |
| [Utilities Design](docs/design/utils.md) ([中文](docs/design/utils.zh_CN.md))                            | Systems developers            | Design rationale and implementation of lock-free rings, `MemPool`, `Logger`, `YamlConfig`, and `Crc`.                |
| [Design Doc Template](docs/design/template.md) ([中文](docs/design/template.zh_CN.md))                   | Feature authors               | Template for proposing and documenting new modules.                                                                  |
| [Product Requirements](docs/PRD.md) ([中文](docs/PRD.zh_CN.md))                                          | Maintainers                   | Numbered real-time, functional, and CI requirements plus release phases.                                             |
| [Changelog](CHANGELOG.md)                                                                                | All users                     | Notable changes following Keep a Changelog.                                                                          |

## Contributing

Contributions, bug reports, design discussions, and pull requests are welcome. Before opening a PR, please check [CONTRIBUTING.md](CONTRIBUTING.md) for code style, testing rules, and local CI checks. If you are proposing a new core module or wire-protocol change, start a design note using [docs/design/template.md](docs/design/template.md).

## Acknowledgments

`miniAWARCH` builds on ideas and engineering lessons from these open-source projects:

| Project                                                                     | License          | What inspired `miniAWARCH`                                                                                                                                                 |
| --------------------------------------------------------------------------- | ---------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0       | `utils/logger` class hierarchy (`LogLevel`, `LogEvent`, appenders, `LoggerManager`) and `test/utils.hpp` timing helpers.                                                   |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib       | x86_64 AVX-512 + `VPCLMULQDQ` + `SSE4.2` `CRC-32C` fusion kernel and `xnmodp` GF(2) folding helpers in `utils/crc`.                                                        |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause     | Fixed-stride pools, cache-line isolation, and zero-copy packet handles (`rte_mempool`, `rte_ring`, `rte_mbuf`).                                                            |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT              | Compile-time level stripping, tag/keyword filtering, format bitmasks, ANSI colors, `hexdump`, and size-based log rotation.                                                 |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)             | Apache-2.0 / MIT | Unified `WaitSet` multiplexing for native events and raw file descriptors, plus living design-document structure.                                                          |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0       | Cross-language zero-copy wire format, tail-aligned slot encoding via custom `Allocator`, and runtime `Verifier`.                                                           |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0       | `CLOCK_MONOTONIC` phase-locked waiting with O(1) overrun skipping and separation between OSAL timing and scheduling policies.                                              |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause     | Online EMA rate tracking, trigger selection, and zero-order hold semantics in `LatestTimeSynchronizer`.                                                                    |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0       | Loaned-message ownership transfer (`tryLoan` / `publish`), hierarchical topic names, static `WaitSet` separation, and planned `Node`/`Executor`/`Lifecycle` runtime model. |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0       | Build-time schema-to-traits header generation pattern (`tools/fbs_traits_gen.cpp`).                                                                                        |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause     | IEEE RTSS 2023 optimal bounded-disparity multi-channel synchronization algorithm ported to zero-allocation C++20.                                                          |

## License

`miniAWARCH` is licensed under the [Apache License 2.0](LICENSE).
