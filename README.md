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

- [Introduction](#introduction)
  - [What is miniAWARCH?](#what-is-miniawarch)
  - [Highlights and Limitations](#highlights-and-limitations)
  - [Where does it fit?](#where-does-it-fit)
- [Supported Platforms](#supported-platforms)
- [Quickstart](#quickstart)
  - [Build and run tests](#build-and-run-tests)
  - [Your first zero-copy Pub/Sub](#your-first-zero-copy-pubsub)
  - [Drop it into your own project](#drop-it-into-your-own-project)
- [Architecture](#architecture)
- [Benchmarks](#benchmarks)
- [Roadmap](#roadmap)
- [Documentation](#documentation)
- [Contributing](#contributing)
- [Acknowledgments](#acknowledgments)
- [License](#license)

## Introduction

### What is miniAWARCH?

Welcome to `miniAWARCH`, a header-only C++20 real-time robotics framework built for resource-constrained Linux single-board computers.

If you run acquisition, state estimation, closed-loop control, and recording as separate Linux processes on one board, `miniAWARCH` lets them share data directly over shared memory with no central broker daemon. Hot paths stay lock-free and free of heap allocations, and surviving processes recover cleanly when a publisher or subscriber exits unexpectedly.

### Highlights and Limitations

**Highlights**

- Processes on the same board exchange data peer-to-peer over shared memory with no central broker daemon. The transport path is chosen at compile time by message shape: small fixed structures write inline, large fixed and variable-length frames share physical memory pages with zero copies, and dynamic FlatBuffers messages encode and verify in place.
- One topic serves mixed readers without duplicating streams. Control loops read the latest state by default, while estimators and recorders drain consecutive historical samples and inspect exact skip counts on each read.
- A crashed process does not wedge the rest of the pipeline. After a publisher restarts, surviving subscribers switch cleanly to the replacement channel while frames already in use remain readable. When a subscriber terminates unexpectedly, the kernel releases its ownership automatically so the publisher can reclaim leftover slots without disturbing live readers.
- Multi-sensor time synchronization and real-time system utilities follow the same lock-free, zero-heap hot-path contract with bounded memory locking. Everything ships as header-only C++20 targets, keeping vendor board SDKs and application control policies outside core headers.

**Limitations**

- Linux only. The framework relies on Linux kernel IPC and real-time facilities, so Windows, macOS, and bare-metal RTOS targets are unsupported.
- Single-host foundation only at this stage. Remote visualization bridging, the node and executor runtime, and generic board peripheral drivers are still under development, so applications currently manage their own processes and main loops.
- Shared-memory capacity and fan-out limits are fixed at creation. Channels preallocate worst-case frame size and queue depth upfront with no runtime resizing, and each pool topic accepts up to 62 concurrent subscribers.
- Reconnection and slot cleanup require explicit maintenance calls. The framework starts no hidden background watchdog threads, so applications trigger reconnection after a publisher restarts and reclaim slots after a subscriber exits unexpectedly.
- Early alpha (`0.0.1-alpha`). Building requires a modern C++20 compiler (GCC or Clang), and shared-memory layouts carry no cross-version compatibility guarantees; rebuild and restart all processes sharing a topic together after layout changes.

### Where does it fit?

- **High-rate control loops**: run 1 kHz IMU and actuator loops with phase-locked timing, real-time thread scheduling, and lock-free channels free of heap allocations.
- **Multi-process perception and estimation**: publish one camera frame or LiDAR cloud so perception, VIO, and recording processes borrow the same physical memory concurrently and survive individual process crashes.
- **Compact ARM64 boards**: keep binary footprint, resident memory, and memory-locking overhead predictable on resource-constrained Linux single-board computers.

## Supported Platforms

| Platform / Tool  | Requirement                                                                | Notes                                                                                                 |
| ---------------- | -------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------- |
| `aarch64` Linux  | Primary embedded target                                                    | Runs on standard kernels; evaluate `PREEMPT_RT` for real-time FIFO or round-robin control workloads.  |
| `x86_64` Linux   | Host development and CI                                                    | Tested on Ubuntu 22.04 and 24.04; Windows hosts work via WSL2 or Linux containers.                    |
| Compiler         | GCC or Clang (`gnu17`, `gnuxx20`)                                          | Cross-compilation uses the `aarch64-linux-gnu` toolchain.                                             |
| Build system     | `xmake >= 2.9.8`                                                           | Configured in [xmake.lua](xmake.lua) under namespace `fosu-awakelion`.                                |
| System libraries | `pthread`, `rt`, `m`, `dl`                                                 | Standard POSIX Linux runtime libraries.                                                               |
| Pinned packages  | `eigen 5.0.0`, `rapidyaml 0.16.0`, `flatbuffers v25.12.19`, `gtest 1.17.0` | Fetched automatically from `awakelion-xmake-repo` and `xmake-repo`.                                   |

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

`ImuSample` is 40 bytes, so the framework routes it through the inline channel automatically. Larger fixed structs and variable-length frames use zero-copy shared pools (`tryLoan()` / `tryBorrow()`), while FlatBuffers messages encode directly inside pool slots. See [test/test_ipc_pubsub.cpp](test/test_ipc_pubsub.cpp), [test/test_fbs_pubsub.cpp](test/test_fbs_pubsub.cpp), and [Comm IPC Design](docs/design/comm-ipc.md) for multi-process examples and channel internals.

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

Solid arrows show active dependencies; dashed arrows mark planned targets.

```mermaid
flowchart TB
    App["Application / Board Adapter"]
    Core["miniawarch-core"]
    Msgs["miniawarch-comm-msgs"]
    Comm["miniawarch-comm"]
    Utils["miniawarch-utils"]
    AL["miniawarch-al"]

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

| Target                 | Header directory               | Responsibility                                                                                          |
| ---------------------- | ------------------------------ | ------------------------------------------------------------------------------------------------------- |
| `miniawarch-al`        | `include/miniawarch/osal/`     | Shared memory, monotonic and wall clocks, periodic timers, event wait sets, real-time threads.          |
| `miniawarch-utils`     | `include/miniawarch/utils/`    | Alignment helpers, hardware-accelerated CRC, lock-free rings and pools, async logging, YAML 1.2 config. |
| `miniawarch-comm`      | `include/miniawarch/comm/`     | Wire layout, FlatBuffers slot serialization, tri-channel local IPC, shared blackboards, multi-sensor synchronizers. |
| `miniawarch-comm-msgs` | `include/miniawarch/comm/msg/` | Built-in FlatBuffers schemas compiled into headers and compile-time traits.                             |
| `miniawarch-core`      | `include/miniawarch/core/`     | Planned runtime layer for node lifecycles, executors, and lock-free parameter updates.                  |

See [docs/design/README.md](docs/design/README.md) for the complete header map, memory layouts, and concurrency invariants.

## Benchmarks

Measured on a bare-metal NVIDIA Jetson Orin Nano Super (`aarch64`, 6× Cortex-A78AE across 2×3 clusters, Linux `5.15.148-tegra`, `MAXN_SUPER`, `schedutil` at `1.73 GHz`, standard `SCHED_OTHER` kernel) running independent OS processes pinned to dedicated cores via Docker `--ipc=host --net=host --pid=host`. All frameworks were compiled in Release mode on the same host (GCC `13.3.0`, `rustc 1.100.1`, FlatBuffers `25.12.19`, `libzmq 4.3.5`): `miniAWARCH` (`76829b2`), `Eclipse iceoryx2 v0.11.0`, `HORUS v0.4.1`, and `ROS 2 Jazzy` (`rmw_fastrtps_cpp` default, bidirectional Fast DDS DataSharing `LoanedMessage`, and `rmw_cyclonedds_cpp`).

![miniAWARCH vs. Eclipse iceoryx2, HORUS, and ROS 2 Bare-Metal ARM64 IPC Benchmark](docs/assets/diagrams/comm-ipc-benchmark.svg)

| Scenario | `miniAWARCH` | `iceoryx2 v0.11.0` | `HORUS v0.4.1` | `ROS 2 Jazzy` (`Loan` / `FastDDS` / `CycloneDDS`) | OS baseline |
| --- | --- | --- | --- | --- | --- |
| **S1** `16 B` / `64 B` full RTT (`p50`) | `480` / `608 ns` | `1.44` / `1.44 µs` | `416` / `480 ns` | `114` / `260` / `175 µs` (`16 B`) | `raw_shm` `576`/`640 ns` · `AF_UNIX` `20.7`/`21.8 µs` · `ZeroMQ` `95.1`/`96.1 µs` |
| **S1** `4 MiB` zero-copy full RTT (`p50` / `p99`) | `993 ns` / `1.12 µs` | `1.41` / `1.73 µs` | `2.50` / `3.07 µs` | `164 µs` / `9.94 ms` / `15.3 ms` (`p50`) | `raw_shm` `449 ns` · `AF_UNIX` `2.41 ms` · `ZeroMQ` `5.71 ms` |
| **S2** `1 kHz × 64 B` paced one-way (`p50` / `p99.9`) | `0.32` / `0.64 µs` | `0.38` / `2.82 µs` | `0.26` / `1.06 µs` | `85.1` / `129` / `84.2 µs` (`p50`) | `AF_UNIX` `16.8 µs` / `2.44 ms` |
| **S2** `100 Hz × 1 MiB` paced one-way (`p50` / `p99.9`) | `0.51` / `2.50 µs` | `0.67` / `11.9 µs` | `0.67` / `2.98 µs` | `147 µs` / `1.25 ms` / `2.53 ms` (`p50`) | `AF_UNIX` `483 µs` / `2.38 ms` |
| **S2** `30 Hz × 4 MiB` paced one-way (`p50` / `p99.9`) | `0.54` / `1.57 µs` | `0.83` / `15.5 µs` | `0.90` / `3.49 µs` | `195 µs` / `4.45 ms` / `9.05 ms` (`p50`) | `AF_UNIX` `1.78` / `2.69 ms` |
| **S3** `1 MiB` fan-out `N = 1 → 5` (`p50` · `PSS`) | `0.42 → 2.11 µs` · `10.7 → 11.8 MiB` | `0.38 → 1.47 µs` · `5.5 → 9.3 MiB` | `0.48 → 3.23 µs` · `73.5 → 74.5 MiB` | `Loan`: `52 → 77 µs` · `56 → 106 MiB` (`FastDDS`: `1.39 ms` · `101 MiB`) | — |
| **S4** `Nested4K` (~`3.8 KiB`) E2E / SubRead (`p50`) | `1.50 µs` / `192 ns` (`tryView`) | `3.23 µs` / `768 ns` (`Flatbuffer`) | `12.6 µs` / `8.90 µs` (`Bincode`) | `FastDDS`: `61.8` / `9.57 µs` · `Cyclone`: `39.2` / `10.6 µs` (`CDR`) | `miniAWARCH` unpack: `2.88` / `1.12 µs` |
| **S5** `Blackboard` `64 B` idle / busy read (`p50` · `p99`) | `96 ns` / `128 ns` · `288 ns`* | `64 ns` / `288 ns` · `320 ns`** | — | — | `pthread_rwlock` busy: `2.24 µs` / `17.5 µs` (`p99.9` `102 µs`) |

- **Practical boundaries**:
  - `S1` reports full `A → B → A` round-trip times without halving; all shared-memory transports recorded `0` dropped frames and `0/0` steady-state page faults. Above `4 KiB`, value copy degrades linearly (`2.21 ms` in `miniAWARCH`, `2.23 ms` in `iceoryx2` at `4 MiB`), and fresh zero-scrubbed `HORUS` `Image::new` allocation takes `107 µs` at `1 MiB`.
  - `S5` `*` `miniAWARCH` busy-writer read records `2,270 / 200k` (`1.14%`) bounded-retry misses while supporting crash-safe multi-writer `set()` (`2.18 µs`, `18.8k` writes); `**` `iceoryx2 v0.11.0` uses a single-writer atomic contract (`set()` `64 ns`, `0` misses across `390.7k` writes).
  - Under standard `SCHED_OTHER` (`schedutil`), `p50` and `p99` reflect transport overhead while `p99.9` and `max` include host preemption.

Reproduce the full suite on any `aarch64` or `x86_64` Linux host using [benchmark/README.md](benchmark/README.md):

```bash
docker build -f benchmark/Dockerfile -t miniawarch-bench:jazzy benchmark/
docker run --rm --ipc=host --net=host --pid=host -v "$PWD:/work" miniawarch-bench:jazzy bash /work/benchmark/run_benchmarks.sh
```

See [Comm IPC Design](docs/design/comm-ipc.md) for wire layouts, channel selection boundaries, and concurrency details.

## Roadmap

| Scope                                                         | Status  | Highlights                                                                                                           |
| ------------------------------------------------------------- | ------- | -------------------------------------------------------------------------------------------------------------------- |
| OS abstraction (`miniawarch-al`)                              | Ready   | Crash-recoverable shared memory, monotonic timers, zero-allocation event wait sets, and real-time threads.           |
| Utilities (`miniawarch-utils`)                                | Ready   | Lock-free queues, zero-copy memory pools, dual-queue async logging, power-loss-safe YAML 1.2 config, hardware CRC.   |
| Local IPC & standard messages (`miniawarch-comm`)             | Ready   | Compile-time tri-channel pub/sub, FlatBuffers schema generation, shared blackboards, synchronizers, built-in messages. |
| Remote bridge, RT pub/sub, `examples/`                        | Phase 1 | Zero-copy remote observation (`zenoh-pico`) for Foxglove, PlotJuggler, and `rqt`, real-time pub/sub, runnable demos. |
| Math utilities, `miniawarch-core`, ReadTheDocs                | Phase 2 | Eigen and rigid-body transform helpers, node lifecycle and executor runtime, atomic parameter updates, cookbook.     |
| Linux peripheral HAL and ARM64 board bring-up                 | Phase 3 | Generic Linux `gpio`, `pwm`, `spi`, and `uart` drivers verified on SG2002 LicheeRV Nano and Galaxy-Pi.               |
| 32-bit ARM, RISC-V Linux, and inter-processor communication   | Phase 4 | Expanded target architecture support and heterogeneous multi-core links between Linux and companion real-time cores. |

See [.todo](.todo) and [docs/PRD.md](docs/PRD.md) for numbered requirements and acceptance criteria.

## Documentation

| Document                                                                                                 | Audience                      | Scope                                                                                       |
| -------------------------------------------------------------------------------------------------------- | ----------------------------- | ------------------------------------------------------------------------------------------- |
| [Development Setup](docs/DEV_SETUP.md) ([中文](docs/DEV_SETUP.zh_CN.md))                                 | New users and integrators     | Toolchain setup, native and `aarch64` cross-builds, installation, real-time permissions.    |
| [Design Index](docs/design/README.md) ([中文](docs/design/README.zh_CN.md))                              | Readers and reviewers         | Layer architecture, full header map, cross-layer invariants, and test verification matrix.  |
| [Comm IPC Design](docs/design/comm-ipc.md) ([中文](docs/design/comm-ipc.zh_CN.md))                       | IPC users and contributors    | Design walkthrough, serializer benchmarks, wire layouts, sequential delivery, recovery, and shared blackboards. |
| [Synchronizer Design](docs/design/comm-synchronizer.md) ([中文](docs/design/comm-synchronizer.zh_CN.md)) | Multi-sensor pipeline authors | Bounded-disparity and latest-time synchronization, pool headroom, and trigger failover.     |
| [OSAL Design](docs/design/osal.md) ([中文](docs/design/osal.zh_CN.md))                                   | Systems developers            | Shared memory, clocks, events, and real-time thread internals.                              |
| [Utilities Design](docs/design/utils.md) ([中文](docs/design/utils.zh_CN.md))                            | Systems developers            | Lock-free rings, shared memory pools, async logger, YAML 1.2 config, and hardware CRC.      |
| [Design Doc Template](docs/design/template.md) ([中文](docs/design/template.zh_CN.md))                   | Feature authors               | Template for proposing and documenting new modules.                                         |
| [Agent Skills](skills/README.md)                                                                         | Contributors and AI tools     | Repository skills for exploring, extending, auditing, and documenting the codebase.         |
| [Product Requirements](docs/PRD.md) ([中文](docs/PRD.zh_CN.md))                                          | Maintainers                   | Numbered real-time, functional, and CI requirements plus release phases.                    |
| [Changelog](CHANGELOG.md)                                                                                | All users                     | Notable changes following Keep a Changelog.                                                 |

## Contributing

Contributions, bug reports, design discussions, and pull requests are welcome. Before opening a PR, please check [CONTRIBUTING.md](CONTRIBUTING.md) for code style, testing rules, and local CI checks. If you are proposing a new core module or wire-protocol change, start a design note using [docs/design/template.md](docs/design/template.md).

## Acknowledgments

`miniAWARCH` builds on ideas and engineering lessons from these open-source projects:

| Project                                                                     | License          | Inspiration                                                                                               |
| --------------------------------------------------------------------------- | ---------------- | --------------------------------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0       | Logger architecture, appender hierarchy, and test timing helpers.                                         |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib       | Hardware-accelerated `CRC-32C` kernels and parallel CRC combination math.                                 |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause     | Fixed-stride pools, cache-line isolation, and zero-copy buffer handles.                                   |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT              | Compile-time log stripping, dynamic tag/keyword filters, ANSI formatting, `hexdump`, and log rotation.    |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)             | Apache-2.0 / MIT | Unified event and descriptor multiplexing in `WaitSet`, plus modular living design docs.                  |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0       | Cross-language zero-copy wire format, tail-aligned slot encoding, and runtime buffer verification.        |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0       | Monotonic phase-locked periodic waits with O(1) overrun skipping and policy-free timing primitives.       |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause     | Online rate estimation, trigger failover, and zero-order hold synchronization.                            |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0       | Loaned zero-copy publishing, hierarchical topics, static wait sets, and planned node/executor model.      |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0       | Build-time schema-to-traits code generation.                                                              |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause     | IEEE RTSS 2023 optimal bounded-disparity multi-channel synchronization ported to zero-allocation C++20.   |

## License

`miniAWARCH` is licensed under the [Apache License 2.0](LICENSE).
