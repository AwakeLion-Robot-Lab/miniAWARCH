<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="docs/assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="docs/assets/logo/logo.svg" width="420" />
</picture>

*Lightweight C++20 real-time robotics framework for resource-constrained, weakly ordered multi-core Linux boards*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&logo=githubactions&logoColor=white&label=&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml) [![Codecov](https://img.shields.io/codecov/c/github/AwakeLion-Robot-Lab/miniAWARCH/main?style=flat-square&logo=codecov&logoColor=white&label=&labelColor=2B2B2B)](https://codecov.io/gh/AwakeLion-Robot-Lab/miniAWARCH) [![License](https://img.shields.io/badge/-Apache%202.0-0078D4?style=flat-square&logo=apache&logoColor=white&labelColor=2B2B2B)](LICENSE) [![C++20](https://img.shields.io/badge/-C%2B%2B20-005A9E?style=flat-square&logo=cplusplus&logoColor=white&labelColor=2B2B2B)](xmake.lua) [![Platform](https://img.shields.io/badge/-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&logo=linux&logoColor=white&labelColor=2B2B2B)](docs/DEV_SETUP.md) [![Kernel](https://img.shields.io/badge/-PREEMPT__RT-D83B01?style=flat-square&logo=linuxfoundation&logoColor=white&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start) [![Build](https://img.shields.io/badge/-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCA2NCA2NCI%2BPGRlZnM%2BPGNsaXBQYXRoIGlkPSJjIj48Y2lyY2xlIGN4PSIzMiIgY3k9IjMyIiByPSIyNCIvPjwvY2xpcFBhdGg%2BPC9kZWZzPjxjaXJjbGUgY3g9IjMyIiBjeT0iMzIiIHI9IjI5IiBmaWxsPSJub25lIiBzdHJva2U9IiNmZmYiIHN0cm9rZS13aWR0aD0iNSIvPjxnIGNsaXAtcGF0aD0idXJsKCNjKSI%2BPHBvbHlnb24gcG9pbnRzPSIwLDY0IDY0LDY0IDY0LDU1IDQsMTggMCwxOCIgZmlsbD0iI2ZmZiIgZmlsbC1vcGFjaXR5PSIuNTUiLz48cG9seWdvbiBwb2ludHM9IjY0LDkgNjQsNjQgMCw2NCAwLDQ1IDYwLDgiIGZpbGw9IiNmZmYiIGZpbGwtb3BhY2l0eT0iLjg1Ii8%2BPC9nPjwvc3ZnPg%3D%3D&labelColor=2B2B2B)](xmake.lua)

English | [简体中文](docs/README.zh_CN.md)

</div>

> [!NOTE]
> `miniAWARCH` (`0.0.1-alpha`) is still in an early development phase. Stay tuned! We hope you enjoy using it once we ship the first stable release. :>

## Contents

- [Introduction](#introduction)
  - [What is miniAWARCH?](#what-is-miniawarch)
  - [What it can and cannot do](#what-it-can-and-cannot-do)
    - [What it can do](#what-it-can-do)
    - [What it cannot do](#what-it-cannot-do)
  - [Where does it fit?](#where-does-it-fit)
- [Supported platforms](#supported-platforms)
- [Quickstart](#quickstart)
  - [Build and run tests](#build-and-run-tests)
  - [Your first zero-copy Pub/Sub](#your-first-zero-copy-pubsub)
  - [Drop it into your own project](#drop-it-into-your-own-project)
- [Architecture](#architecture)
- [Benchmarks](#benchmarks)
  - [Latency and serialization (S1–S5)](#latency-and-serialization-s1s5)
  - [Memory, leak, and stress (M0–M5)](#memory-leak-and-stress-m0m5)
  - [Linux peripheral drivers (H0–H5)](#linux-peripheral-drivers-h0h5)
- [Roadmap](#roadmap)
- [Documentation](#documentation)
- [Contributing](#contributing)
  - [Contributors](#contributors)
- [Acknowledgments](#acknowledgments)
- [License](#license)

## Introduction

### What is miniAWARCH?

Picture a 1 kHz control loop that runs cleanly on an `x86_64` workstation, yet still gets intermittent sensor data the moment it runs on a multi-core `ARM64` robot board. On weakly ordered SMP hardware, CPU cores reorder memory reads and writes out of sight, and contended cache lines turn quiet concurrency into millisecond jitter.

Welcome to `miniAWARCH`, a header-only C++20 real-time robotics framework for resource-constrained Linux single-board computers. Every lock-free channel, shared blackboard, and runtime hot path is engineered explicitly around weak-memory-order visibility and cache-line isolation on multi-core SMP hardware; see the [Design Index](docs/design/README.md) for memory-ordering and layout details.

### What it can and cannot do

#### What it can do

- **Build real-time Linux control loops with header-only C++20 components, including generic Linux peripheral drivers**: access non-blocking serial ports at arbitrary baud rates (`UART`), character-device digital lines and edge events (`GPIO`), synchronous `SPI` buses, and pre-opened `PWM` channels with zero external library dependencies, wiring serial and GPIO descriptors directly into event wait sets and executors.
- **Compose and orchestrate robotics nodes on a deterministic five-state lifecycle machine**: build passive or self-driven real-time nodes (`Node` and `RTNode`) via subclassing or callbacks with safety-state hooks, zero-heap periodic stepping and timing, hierarchical topic resolution, optional YAML startup config, optional diagnostic logging, and optional local IPC lifecycle control; run single-core zero-extra-thread loops or isolated multi-core execution groups with a non-real-time maintenance lane, two-phase startup, reverse-order shutdown, explicit fault containment, and signal-safe stop requests.
- **Exchange data directly over shared memory between independent processes on one Linux board, with no central broker daemon.**
- **Serve control loops and recorders from the same topic**: each subscriber reads either the latest frame or consecutive retained history frames in order, matching ROS 2 QoS semantics.
- **Run local request/response services between independent processes with no central broker daemon**: call services synchronously, with optional fallback, with bounded exponential-backoff retries, or asynchronously in pipelines, and wait on servers or clients directly inside `WaitSet`.
- **Share typed state data and runtime parameters across processes through a shared-memory blackboard and in-process validated parameter snapshots (`Param<T>`)**: real-time threads read values on a lock-free, heap-free path and resolve inherited keys across parent-child blackboards, **enabling live debug parameter tuning**.
- **Share static and dynamic 3D coordinate frames across processes with compile-time topology checks**: rigid-body transform trees follow ROS REP-0103, REP-0105, and Hamilton quaternion conventions, isolate concurrent writers per edge, pack edge snapshots into the built-in `tf.fbs` message schema for wire transport, and evaluate path lookups with zero heap allocations.
- **Synchronize frames across multiple topics and independent hardware clocks with zero heap allocations**: map external sensor or MCU timestamps into local monotonic time with bounded frequency skew and reboot recovery (`TICSync`), then pair frames across topics within a fixed timestamp disparity bound or follow the fastest active topic with automatic failover when an input stalls.
- **Recover links after a publisher restarts or a subscriber is force-terminated without blocking live processes**: surviving subscribers reconnect to the restarted publisher, and already-borrowed frames stay readable until released.
- **Forward local topics over the network and stream asynchronous logs over TCP**: shallow `zenoh-pico` wrappers reuse local topic names and borrowed shared-memory frames for remote pub/sub, while the asynchronous logger streams structured NDJSON or plain-text records to remote collectors.

#### What it cannot do

- **Run on Windows, macOS, or bare-metal RTOS targets**: the framework depends directly on Linux shared memory, file locking, and real-time scheduling interfaces. On Windows hosts, develop and test inside WSL2 or a Linux container. You can still build a serial host-to-MCU communication link using the framework's `uart.hpp` driver.
- **Guarantee cross-version shared-memory layout compatibility or build with pre-C++20 compilers**: during `0.0.1-alpha`, shared-memory layouts may change between versions. Rebuild and restart all processes sharing a topic or blackboard after any layout change. Building requires a GCC or Clang compiler supporting C++20.

### Where does it fit?

- **High-rate control loops**: run 1 kHz IMU and actuator loops with phase-locked timing, real-time thread scheduling, and lock-free channels free of heap allocations.
- **Multi-process perception and estimation**: publish one camera frame or LiDAR cloud so perception, VIO, and recording processes borrow the same physical memory concurrently and survive individual process crashes.
- **Compact ARM64 boards**: keep binary footprint, resident memory, and memory-locking overhead predictable on resource-constrained Linux single-board computers.

## Supported platforms

| Platform / Tool | Requirement | Notes |
| --- | --- | --- |
| `aarch64` Linux | Primary embedded target | Runs on standard kernels; evaluate `PREEMPT_RT` for real-time FIFO or round-robin control workloads. |
| `x86_64` Linux | Host development and CI | Tested on Ubuntu 22.04 and 24.04; Windows hosts work via WSL2 or Linux containers. |
| Compiler | GCC or Clang (`gnu17`, `gnuxx20`) | Cross-compilation uses the `aarch64-linux-gnu` toolchain. |
| Build system | `xmake >= 2.9.8` | Configured in [xmake.lua](xmake.lua) under namespace `fosu-awakelion`. |
| System libraries | `pthread`, `rt`, `m`, `dl` | Standard POSIX Linux runtime libraries. |
| Pinned packages | `eigen 5.0.1`, `manif 0.0.5`, `rapidyaml 0.16.0`, `tinyxml2 11.0.0`, `flatbuffers v25.12.19`, `zenoh-pico 1.10.2`, `gtest 1.17.0` | Fetched automatically from `awakelion-xmake-repo` and `xmake-repo`. |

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
    mar::Publisher<ImuSample> pub("sensors/imu");
    mar::Subscriber<ImuSample> sub("sensors/imu", mar::ReceivePolicy::Sequential);

    const ImuSample sent { 1000, 1, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F };
    if (!pub.publish(sent))
    {
        return 1;
    }

    ImuSample received {};
    mar::ReceiveInfo info {};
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
find_package(miniAWARCH REQUIRED COMPONENTS miniawarch-comm-ipc miniawarch-comm-msgs)
target_link_libraries(your_app PRIVATE miniAWARCH::miniawarch-comm-ipc miniAWARCH::miniawarch-comm-msgs)
```

You can also consume `miniAWARCH` directly through `awakelion-xmake-repo` (`add_requires("miniawarch")`), `xrepo-cmake`, or `pkg-config`.

Once integrated through CMake, `xmake`, or `pkg-config`, include `#include "miniawarch/miniawarch.hpp"` for all modules (including `zenoh-pico` remote wrappers when `miniawarch-comm-web` is linked), or include individual leaf headers under `miniawarch/<layer>/`. Public types and functions are exported directly under `mar::`, with coordinate transforms under `mar::tf::` and URDF 1.0 parsing under `mar::urdf::`.

## Architecture

Arrows show active target dependencies.

```mermaid
flowchart TB
    App["Application / Board Adapter"]
    Core["miniawarch-core"]
    Msgs["miniawarch-comm-msgs"]
    CommWeb["miniawarch-comm-web"]
    CommIpc["miniawarch-comm-ipc"]
    Utils["miniawarch-utils"]
    AL["miniawarch-al"]

    App --> Core
    Core --> CommIpc
    Core --> Utils
    Core --> AL
    App --> Msgs
    App --> CommWeb
    App --> CommIpc
    Msgs --> CommIpc
    CommWeb --> CommIpc
    CommIpc --> Utils
    CommIpc --> AL
```

| Target | Header directory | Responsibility |
| --- | --- | --- |
| `miniawarch-al` | `include/miniawarch/osal/`, `include/miniawarch/hal/` | Shared memory, monotonic and wall clocks, periodic timers, event wait sets, real-time threads, and generic Linux peripheral drivers (`UART`, `GPIO`, `SPI`, `PWM`). |
| `miniawarch-utils` | `include/miniawarch/utils/` | Alignment helpers, hardware-accelerated CRC, lock-free rings and pools, validated real-time parameter snapshots (`Param<T>`), async logging (console, rotating file, TCP streaming), YAML 1.2 config, URDF 1.0 parsing, and compile-time coordinate transform trees. |
| `miniawarch-comm-ipc` | `include/miniawarch/comm/` | Wire layout, FlatBuffers slot serialization, tri-channel local IPC, local request/response services, shared blackboards, shared-memory coordinate transforms, and multi-sensor synchronizers. |
| `miniawarch-comm-web` | `include/miniawarch/comm/web/` | Shallow `zenoh-pico` remote pub/sub wrappers reusing local topic names and borrowed shared-memory slices. |
| `miniawarch-comm-msgs` | `include/miniawarch/comm/msg/` | Built-in FlatBuffers schemas (`Header`, `Imu`, `Servo`, `Log`, `TransformBatch`) compiled into headers and compile-time traits. |
| `miniawarch-core` | `include/miniawarch/core/`, `include/miniawarch/miniawarch.hpp` | Deterministic five-state lifecycle management (`Lifecycle`), composable base node (`Node`) with safety hooks, timing stats, and optional local IPC lifecycle control, multi-group scheduler/orchestrator (`Executor`), self-driven real-time node (`RTNode`), and unified umbrella facade. |

See [docs/design/README.md](docs/design/README.md) for the complete header map, memory layouts, and concurrency invariants.

## Benchmarks

Measured on a bare-metal NVIDIA Jetson Orin Nano Super (`aarch64`, 6× Cortex-A78AE across 2×3 clusters, Linux `5.15.148-tegra`, `MAXN_SUPER`, `schedutil` at `1.73 GHz`, standard `SCHED_OTHER` kernel, `7.44 GiB` RAM, `16.0 GiB` swap, `3.72 GiB` `/dev/shm`) running independent OS processes via Docker `--ipc=host --net=host --pid=host`. All frameworks were compiled in Release mode on the same host (GCC `13.3.0`, Clang `18.1.3`, `rustc 1.100.1`, FlatBuffers `25.12.19`, `libzmq 4.3.5`): `miniAWARCH` (`9edc66b`, `v0.0.1-alpha`), `Eclipse iceoryx2 v0.11.0`, `HORUS v0.4.1`, and `ROS 2 Jazzy` (`rmw_fastrtps_cpp` default, Fast DDS DataSharing `LoanedMessage`, and `rmw_cyclonedds_cpp`).

### Latency and serialization (S1–S5)

![miniAWARCH vs. Eclipse iceoryx2, HORUS, and ROS 2 Bare-Metal ARM64 IPC Benchmark](docs/assets/diagrams/comm-ipc-benchmark.svg)

| Scenario | `miniAWARCH` | `iceoryx2 v0.11.0` | `HORUS v0.4.1` | `ROS 2 Jazzy` (`Loan` / `FastDDS` / `CycloneDDS`) | OS baseline |
| --- | --- | --- | --- | --- | --- |
| **S1** `16 B` / `64 B` full RTT (`p50`) | `512` / `576 ns` | `1.41` / `1.41 µs` | `544` / `544 ns` | `135` / `277` / `181 µs` (`16 B`) | `raw_shm` `576`/`672 ns` · `AF_UNIX` `22.6`/`23.8 µs` · `ZeroMQ` `97.4`/`101 µs` |
| **S1** `4 MiB` zero-copy full RTT (`p50` / `p99`) | `992 ns` / `1.12 µs` | `1.41` / `1.70 µs` | `1.63` / `1.95 µs` | `191 µs` / `9.14 ms` / `19.5 ms` (`p50`) | `raw_shm` `544 ns` · `AF_UNIX` `2.42 ms` · `ZeroMQ` `5.94 ms` |
| **S2** `1 kHz × 64 B` paced one-way (`p50` / `p99.9`) | `0.29` / `0.67 µs` | `0.42` / `1.57 µs` | `0.26` / `1.18 µs` | `82.8` / `136` / `85.7 µs` (`p50`) | `AF_UNIX` `17.0` / `508 µs` |
| **S2** `100 Hz × 1 MiB` paced one-way (`p50` / `p99.9`) | `0.51` / `1.47 µs` | `0.77` / `4.26 µs` | `0.67` / `3.33 µs` | `130 µs` / `1.23 ms` / `2.61 ms` (`p50`) | `AF_UNIX` `475 µs` / `10.5 ms` |
| **S2** `30 Hz × 4 MiB` paced one-way (`p50` / `p99.9`) | `0.58` / `4.24 µs` | `1.22` / `5.22 µs` | `0.90` / `4.95 µs` | `184 µs` / `4.39 ms` / `10.0 ms` (`p50`) | `AF_UNIX` `2.04` / `4.13 ms` |
| **S3** `1 MiB` fan-out `N = 1 → 5` (`p50` · `PSS`) | `0.42 → 2.11 µs` · `10.5 → 11.6 MiB` | `0.54 → 1.41 µs` · `5.7 → 9.6 MiB` | `0.58 → 2.75 µs` · `82.6 → 83.6 MiB` | `Loan`: `61.5 → 82.6 µs` · `58.3 → 98.5 MiB` (`FastDDS`: `1.44 ms` · `93.7 MiB`) | — |
| **S4** `Nested4K` (~`3.8 KiB`) E2E / SubRead (`p50`) | `1.47 µs` / `192 ns` (`tryView`) | `3.26 µs` / `768 ns` (`Flatbuffer`) | `8.22 µs` / `4.54 µs` (`Bincode`) | `FastDDS`: `56.6` / `10.5 µs` · `Cyclone`: `39.6` / `13.0 µs` (`CDR`) | `miniAWARCH` unpack: `2.85` / `1.12 µs` |
| **S5** `Blackboard` `64 B` idle / busy read (`p50` · `p99`) | `96 ns` / `256 ns` · `416 ns`* | `64 ns` / `192 ns` · `320 ns`** | — | — | `pthread_rwlock` busy: `1.38 µs` / `16.9 µs` (`p99.9` `31.1 µs`) |

- **Practical boundaries**:
  - `S1` reports full `A → B → A` round-trip times without halving; all shared-memory transports recorded `0` dropped frames and `0/0` steady-state page faults. Above `4 KiB`, value copy degrades linearly (`2.27 ms` in `miniAWARCH`, `2.25 ms` in `iceoryx2` at `4 MiB`), and fresh zero-scrubbed `HORUS` `Image::new` allocation takes `107 µs` at `1 MiB`.
  - `S5` `*` `miniAWARCH` records `0 / 200k` misses under saturated concurrent writes (`359.9k` writes), with pre-resolved slot handles reading 4-level aliases in `65 ns` (`7.40M ops/s`), unchanged change-detection checks in `64 ns` (`9.78M ops/s`), slot writes in `96 ns` (`5.83M ops/s`), and keyed double-buffered `set()` in `128 ns` (`5.07M ops/s`) backed by a lazy per-slot crash-recoverable write lock; `**` `iceoryx2 v0.11.0` uses a single-writer atomic contract (`set()` `64 ns`, `0` misses across `343.4k` writes).
  - Under standard `SCHED_OTHER` (`schedutil`), `p50` and `p99` reflect transport overhead while `p99.9` and `max` include host preemption.

### Memory, leak, and stress (M0–M5)

![Bare-Metal ARM64 Memory and Stress Benchmark](docs/assets/diagrams/comm-ipc-memory-benchmark.svg)

| Scenario | `miniAWARCH` | `iceoryx2 v0.11.0` | `HORUS v0.4.1` | `ROS 2 Jazzy` (`Loan` / `FastDDS` / `CycloneDDS`) | OS baseline |
| --- | --- | --- | --- | --- | --- |
| **M1b** `256 B` 32-process ring (`PSS` · `/dev/shm` · threads) | `14.5 MiB` · `122 KiB` · `32` | `38.1 MiB` · `442 KiB` · `32` | `13.4 MiB` · `1.05 MiB` · `32` | `410` / `405` / `201 MiB` (`384–512` threads) | — |
| **M1c** `4 MiB` fan-out `N = 1 → 8` (`/dev/shm` · `PSS` · residual) | `32.0 MiB` · `34.2 → 37.5 MiB` · `0 B` | `152 → 656 MiB` · `7.42 → 15.7 MiB` · `16 B` | `1,024 MiB` · `81.9 → 84.7 MiB` · `1,024 MiB` | `Loan`: `73.8 MiB` · `109 → 208 MiB` · `FastDDS 173` · `Cyclone 169 MiB` | — |
| **M2a / M2b** `90 s` soak (`1 MiB @ 100 Hz` `PSS` · `p99`) & sanitizers | `10.1 MiB` (`Δ0 B`) · `2.18 µs` (`0` ASan/LSan/UBSan errors, `0 B` residual) | `4.38 MiB` (`Δ0 B`) · `4.48 µs` (`38.0 MiB` `/dev/shm`) | `131 MiB` (`Δ0 B`) · `4.90 µs` (`1,024 MiB` residual) | `Loan`: `51.5 MiB` · `299 µs` · `FastDDS`: `43.6 MiB` · `11.4 ms` · `Cyclone`: `51.9 MiB` · `115 ms` | — |
| **M3** `1 MiB` `SIGKILL` recovery (`sub_kill` 20× · `pub_kill` 15× · residual) | `20/20` · `15/15` (`94.7 ms`* · `0 B`) | `20/20` · `15/15` (`100.3 ms`* · `16 B`) | `20/20` · `15/15` (`283 ms` · `1,024 MiB` residual) | `Loan`: `20/20`, `1.01 s`, `258 MiB` res. · `FastDDS`: `sub_kill` `0/20`, `738 ms` · `Cyclone`: `20/20`, `143 ms` | — |
| **M4b** `1 MiB @ 100 Hz` under memory pressure (`p50` / `p99` / `p99.9` / `max`) | `mlock`: `1.60 µs` / `1.66 ms` / `11.7 ms` / `21.7 ms` (`12.1 MiB` locked) · default: `1.18 µs` / `2.84 ms` / `8.02 ms` / `16.4 ms` | `3.30 µs` / `1.89 ms` / `4.47 ms` / `8.41 ms` | `3.30 µs` / `343 µs` / `3.47 ms` / `8.35 ms` | `Loan`: `189 µs` / `4.94` / `13.7` / `21.9 ms` (`8` drops) · `FastDDS`: `1.46` / `51.8` / `119` / `123 ms` · `Cyclone`: `113` / `189` / `245` / `259 ms` | — |
| **M5a / M5b** `Blackboard` `1024` keys × `16` procs (`PSS` · `/dev/shm` · `p99`) | `7.85 MiB` · `270 KiB` · `128 ns` (`20/20` writer crash recovery, `0 B` hot heap) | `10.5 MiB` · `570 KiB` · `320 ns` (`16 B` residual) | — | — | `pthread_rwlock`: `7.48 MiB` · `80.1 KiB` · `320 ns` |

- **Practical boundaries**:
  - In `M1c`, `M2a`, `M4a`, and `M4b`, both `miniAWARCH` and `iceoryx2` write every `4 KiB` page of `1 MiB` and `4 MiB` frames. `miniAWARCH` cycles through its fixed 8-slot pool (`8 MiB` / `32 MiB`) so resident `PSS` includes all 8 frame slots while `/dev/shm` stays constant across subscriber counts; `iceoryx2` recycles hot slots inside a subscriber-scaled `/dev/shm` pool (`152 → 656 MiB` at `4 MiB`) and faults additional pool pages in when subscribers stall (`20.4 MiB` `PSS` in `M4a` `1 MiB`).
  - `M3` `*` publisher-kill durations include a uniform `10`-frame confirmation window at `100 Hz` across all transports, giving sub-10 ms net reconnection for `miniAWARCH` and `iceoryx2`.
  - Memory locking (`M4b`) requires `CAP_IPC_LOCK` and unlimited `memlock`; under `~2.4 GiB` concurrent anonymous memory pressure on `SCHED_OTHER`, locking `12.1 MiB` cuts `1 MiB` publisher major page faults by `32.5×` (`2,112 → 65`) and lowers `p99` from `2.84 ms` to `1.66 ms` with `0` drops, while `p99.9` and `max` reflect host scheduler preemption.

### Linux peripheral drivers (H0–H5)

Measured directly on bare-metal NVIDIA Jetson Orin Nano Super (`aarch64`, Linux `5.15.148-tegra`, `schedutil`, standard `SCHED_OTHER`, GCC `13.4.0`, commit `9edc66b`, `v0.0.1-alpha`) against `libgpiod v2.3.2` (C and C++), `c-periphery v2.5.2`, `Asio 1.32.0`, and raw Linux kernel uAPI baselines on real `/dev/gpiochip0`, `/dev/spidev0.0` (`10 MHz`), `/sys/class/pwm/pwmchip0/pwm0`, and `openpty` (`termios2`) endpoints.

![Bare-Metal ARM64 Linux HAL Benchmark](docs/assets/diagrams/hal-benchmark.svg)

| Scenario | `miniAWARCH` (`mar::hal`) | `libgpiod v2.3.2` (`C` / `C++`) | `c-periphery v2.5.2` | `Asio 1.32.0` / Naive | Raw kernel uAPI |
| --- | --- | --- | --- | --- | --- |
| **H1d** UART `64 B` buffered drain (`p50` / `p99`) | `1.60` / `2.78 µs` (`1` fd, `0 B` alloc) | — | `3.84` / `4.51 µs` (`2` syscalls) | `Asio`: `2.43` / `2.62 µs` (`4` fds) | `2.37` / `2.78 µs` |
| **H1b** UART `1 kHz × 64 B` paced wait (`p50` / `p99`) | `25.0` / `57.2 µs` (`WaitSet`, `1` fd) | — | `33.9` / `341 µs` (`select`) | `Asio`: `32.6` / `212 µs` (`epoll`) | `20.8` / `128 µs` |
| **H2a** GPIO `16`-line atomic read (`p50` · FDs · allocs) | `33.9 µs` · `1` fd · `0 B` | `C`: `34.1 µs` (`0 B`) · `C++`: `34.1 µs` (`1.22–1.83 MiB`*) | `40.4 µs` · `32` fds · `0 B` | — | `33.9 µs` · `1` fd |
| **H2c / H2d** GPIO reconfigure / open-close (`p50`) | `4.80` / `27.2 µs` (`0 B` alloc) | `C`: `4.87` / `57.1 µs` · `C++`: `4.90` / `60.6 µs` | `17.5` / `22.8 µs` (`2` fds) | — | `4.80 µs` (`H2c`) |
| **H3b** SPI `16×16 B` atomic batch (`p50` · allocs) | `1.08 ms` · `0 B` (`6.81×` vs unbatched `7.36 ms`) | — | `1.07 ms` · `0 B` (C99 VLA) | `calloc`: `1.08 ms` · `500 KiB` | `1.08 ms` · `0 B` |
| **H4c / H4a** PWM readback / duty update (`p50`) | `1.31` / `294 µs` (`0 B`, `4` fds) | — | `17.3` / `322 µs` (`open/close`) | `ofstream`: `332 µs` (`78.1 MiB`*) | `1.25` / `293 µs` |
| **H5a / H5b** Audit & 4-peripheral tick (`ASan/LSan/UBSan`) | `0 B` hot allocs across all 4 HALs · `978 µs` `p50` (`7` fds, `0` leaks) | `C++` `4L`: `31.3–46.9 KiB` / `1k` | `GPIO 4L`: `8` fds | `ofstream`: `7.81 MiB` / `1k` | — |

- **Practical boundaries**:
  - `*` `libgpiod v2.3.2` C++ bindings allocate on every `get_values()` call even when given a preallocated buffer (`20,000` calls / `1.22 MiB` over `10k` `16`-line reads; `30,000` calls / `1.83 MiB` for the vector overload), and `std::ofstream` allocates `78.1 MiB` over `10k` PWM updates (`7.81 MiB` per `1k`); all four `miniAWARCH` HAL drivers keep hot-path heap allocations at `0 B` and pass `ASan + LSan + UBSan`.
  - On Jetson Orin Nano Linux `5.15`, Tegra `pwm-tegra` register synchronization sets a `~293 µs` write floor (`H4a`), so pre-opened descriptors remove the `~29 µs` per-tick VFS `open`/`close` overhead on writes and deliver `13.2×` faster readback (`H4c`). Combined single-thread 4-peripheral loops (`H5b`, `978 µs` median) therefore belong split across separate `Executor` groups rather than serialized inside one `1 kHz` IMU thread.

Reproduce all benchmark suites on any `aarch64` or `x86_64` Linux host using [benchmark/README.md](benchmark/README.md) (which also lists complete per-scenario tables and methodological notes):

```bash
docker build -f benchmark/Dockerfile -t miniawarch-bench:jazzy benchmark/
docker run --rm --ipc=host --net=host --pid=host -v "$PWD:/work" miniawarch-bench:jazzy bash /work/benchmark/run_benchmarks.sh
docker run --rm --ipc=host --net=host --pid=host --cap-add=IPC_LOCK --ulimit memlock=-1:-1 -v "$PWD:/work" miniawarch-bench:jazzy bash /work/benchmark/run_memory_benchmarks.sh --phase all
bash benchmark/run_hal_benchmarks.sh
```

See [Comm IPC Design](docs/design/comm-ipc.md) and [OSAL and HAL Design](docs/design/osal.md) for wire layouts, kernel uAPI boundaries, and concurrency details.

## Roadmap

| Scope | Status | Highlights |
| --- | --- | --- |
| OS and hardware abstraction (`miniawarch-al`) | Ready | Crash-recoverable shared memory, monotonic timers, zero-allocation event wait sets, real-time threads, and generic Linux `uart`, `gpio`, `spi`, and `pwm` drivers. |
| Utilities (`miniawarch-utils`) | Ready | Lock-free queues, zero-copy memory pools, validated real-time parameter snapshots (`Param<T>`), dual-queue async logging, power-loss-safe YAML 1.2 config, URDF 1.0 parsing, hardware CRC, and compile-time coordinate transform trees. |
| Local IPC, remote transport, and standard messages (`miniawarch-comm-ipc`, `miniawarch-comm-web`, `miniawarch-comm-msgs`) | Ready | Compile-time tri-channel local pub/sub, local request/response services, FlatBuffers schema generation, shared blackboards, shared-memory coordinate transforms, synchronizers, shallow `zenoh-pico` remote pub/sub, and built-in messages (`Header`, `Imu`, `Servo`, `Log`, `TransformBatch`). |
| Topic bridge and `examples/` | Phase 1 | Zero-copy local-to-remote topic bridging and runnable multi-process demos. |
| `miniawarch-core` and ReadTheDocs | Phase 2 | Five-state `Lifecycle` machine, base `Node`, multi-group `Executor`, and self-driven `RTNode` ready; ReadTheDocs API reference and cookbook closing Phase 2. |
| ARM64 board bring-up | Phase 3 | End-to-end hardware timing verification of generic Linux `gpio`, `pwm`, `spi`, and `uart` drivers on SG2002 LicheeRV Nano and Galaxy-Pi. |
| 32-bit ARM, RISC-V Linux, and inter-processor communication | Phase 4 | Expanded target architecture support and heterogeneous multi-core links between Linux and companion real-time cores. |
| Multi-vendor SoC adapters (`miniAWARCH-plugins`) | Companion repo | Vendor SDK integrations kept outside core headers, including Rockchip `RK`/`RV` `DMA-BUF` + `RGA` and Sophgo `CVI` components. |

See [.todo](.todo) ([中文](docs/zh_CN.todo)) and [docs/PRD.md](docs/PRD.md) for numbered requirements and acceptance criteria.

## Documentation

| Document                                                                                                 | Audience                      | Scope                                                                                       |
| -------------------------------------------------------------------------------------------------------- | ----------------------------- | ------------------------------------------------------------------------------------------- |
| [Development Setup](docs/DEV_SETUP.md) ([中文](docs/DEV_SETUP.zh_CN.md))                                 | New users and integrators     | Toolchain setup, native and `aarch64` cross-builds, installation, real-time permissions.    |
| [Design Index](docs/design/README.md) ([中文](docs/design/README.zh_CN.md))                              | Readers and reviewers         | Layer architecture, full header map, cross-layer invariants, and test verification matrix.  |
| [Comm IPC Design](docs/design/comm-ipc.md) ([中文](docs/design/comm-ipc.zh_CN.md))                       | IPC users and contributors    | Design walkthrough, serializer benchmarks, wire layouts, sequential delivery, recovery, local request/response services, shared blackboards, shared-memory transforms, and remote `zenoh-pico` wrappers. |
| [Synchronizer Design](docs/design/comm-synchronizer.md) ([中文](docs/design/comm-synchronizer.zh_CN.md)) | Multi-sensor pipeline authors | Bounded-disparity and latest-time synchronization, pool headroom, and trigger failover.     |
| [OSAL and HAL Design](docs/design/osal.md) ([中文](docs/design/osal.zh_CN.md))                          | Systems developers            | Shared memory, clocks, events, real-time threads, and generic Linux peripheral driver internals. |
| [Utilities Design](docs/design/utils.md) ([中文](docs/design/utils.zh_CN.md))                            | Systems developers            | Lock-free rings, shared memory pools, validated parameter snapshots (`Param<T>`), async logger, YAML 1.2 config, URDF 1.0 parser, hardware CRC, and coordinate transform trees. |
| [Core Runtime Design](docs/design/core.md) ([中文](docs/design/core.zh_CN.md))                           | Runtime and node authors      | Linux scheduling fundamentals, five-state `Lifecycle` machine, composable `Node`, multi-group `Executor`, and self-driven `RTNode`. |
| [Design Doc Template](docs/design/template.md) ([中文](docs/design/template.zh_CN.md))                   | Feature authors               | Template for proposing and documenting new modules.                                         |
| [Agent Skills](skills/README.md)                                                                         | Contributors and AI tools     | Repository skills for exploring, extending, auditing, and documenting the codebase.         |
| [Product Requirements](docs/PRD.md) ([中文](docs/PRD.zh_CN.md))                                          | Maintainers                   | Numbered real-time, functional, and CI requirements plus release phases.                    |
| [Changelog](CHANGELOG.md) ([中文](docs/CHANGELOG.zh_CN.md))                                              | All users                     | Notable changes following Keep a Changelog.                                                 |

## Contributing

Contributions, bug reports, design discussions, and pull requests are welcome. Before opening a PR, check [CONTRIBUTING.md](CONTRIBUTING.md) for code style, testing rules, and local CI checks. If you are proposing a new core module or wire-protocol change, start a design note using [docs/design/template.md](docs/design/template.md).

### Contributors

<a href="https://github.com/AwakeLion-Robot-Lab/miniAWARCH/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=AwakeLion-Robot-Lab/miniAWARCH" alt="miniAWARCH contributors" />
</a>

## Acknowledgments

`miniAWARCH` builds on ideas and engineering lessons from these open-source projects:

| Project                                                                     | License          | Inspiration                                                                                               |
| --------------------------------------------------------------------------- | ---------------- | --------------------------------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0       | Logger architecture, appender hierarchy, and test timing helpers.                                         |
| [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP)        | MIT              | Scoped parent-child blackboard key resolution and remapping concepts.                                     |
| [c-periphery](https://github.com/vsergeev/c-periphery)                      | MIT              | Minimal Linux userspace peripheral APIs across GPIO character devices, SPI, PWM sysfs, and serial ports.  |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib       | Hardware-accelerated `CRC-32C` kernels and parallel CRC combination math.                                 |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause     | Fixed-stride pools, cache-line isolation, and zero-copy buffer handles.                                   |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT              | Compile-time log stripping, dynamic tag/keyword filters, ANSI formatting, `hexdump`, and log rotation.    |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)             | Apache-2.0 / MIT | Unified event and descriptor multiplexing in `WaitSet`, shared-memory blackboard design, and modular living design docs. |
| [Eclipse Zenoh-Pico](https://github.com/eclipse-zenoh/zenoh-pico)           | EPL-2.0 / Apache-2.0 | Lightweight C transport backing remote pub/sub in `miniawarch-comm-web`.                              |
| [Eigen](https://eigen.tuxfamily.org/)                                       | MPL-2.0          | Fixed-size linear algebra, 3D geometry, and Hamilton quaternion arithmetic.                               |
| [FastTF](https://github.com/qzhhhi/FastTF)                                  | GPL-3.0-only     | Compile-time coordinate frame tags, single-parent joint traits, lowest-common-ancestor traversal, typed pose casting, and subset tree views. |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0       | Cross-language zero-copy wire format, tail-aligned slot encoding, and runtime buffer verification.        |
| [GoogleTest](https://github.com/google/googletest)                          | BSD-3-Clause     | Unit and multi-process test harness powering all automated verification suites.                           |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0       | Monotonic phase-locked periodic waits with O(1) overrun skipping, policy-free timing primitives, composable node hooks (`init`/`tick`/`enter_safe_state`/`on_error`), broker-free local service call patterns, and Linux hardware peripheral layering. |
| [libgpiod](https://git.kernel.org/pub/scm/libs/libgpiod/libgpiod.git/)      | LGPL-2.1-or-later | Linux GPIO character device v2 uAPI line request, runtime reconfiguration, and edge-event patterns.      |
| [linux-embedded-hal](https://github.com/rust-embedded/linux-embedded-hal)   | Apache-2.0 / MIT | Linux peripheral driver boundaries across GPIO character devices, `spidev`, and sysfs PWM.                |
| [manif](https://github.com/artivis/manif)                                   | MIT              | `SE(3)` and `SO(3)` Lie-group composition and rigid-body action math.                                     |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause     | Online rate estimation, trigger failover, and zero-order hold synchronization.                            |
| [RapidYAML](https://github.com/biojppm/rapidyaml)                           | MIT              | Fast YAML 1.2 parsing and emission backing `utils/yaml_parser`.                                           |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0       | Loaned zero-copy publishing, hierarchical topics, static wait sets, managed lifecycle semantics, and node/executor runtime separation. |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0       | Build-time schema-to-traits code generation.                                                              |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause     | IEEE RTSS 2023 optimal bounded-disparity multi-channel synchronization ported to zero-allocation C++20.   |
| [TinyXML-2](https://github.com/leethomason/tinyxml2)                        | zlib             | Lightweight C++ XML DOM parsing backing `utils/urdf_parser`.                                              |
| [urdfdom](https://github.com/ros/urdfdom) / [urdfdomcpp](https://github.com/BenjaminNavarro/urdfdomcpp) | BSD-3-Clause     | URDF 1.0 DOM model and TinyXML-2 XML parser structure adapted into header-only `utils/urdf_parser`.       |

## License

`miniAWARCH` is licensed under the [Apache License 2.0](LICENSE).
