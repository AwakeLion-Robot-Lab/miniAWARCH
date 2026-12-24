<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="assets/logo/logo.svg" width="420" />
</picture>

*面向资源受限 Linux 开发板的轻量级 C++20 实时机器人框架*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&logo=githubactions&logoColor=white&label=&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml) [![License](https://img.shields.io/badge/-Apache%202.0-0078D4?style=flat-square&logo=apache&logoColor=white&labelColor=2B2B2B)](../LICENSE) [![C++20](https://img.shields.io/badge/-C%2B%2B20-005A9E?style=flat-square&logo=cplusplus&logoColor=white&labelColor=2B2B2B)](../xmake.lua) [![Platform](https://img.shields.io/badge/-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&logo=linux&logoColor=white&labelColor=2B2B2B)](DEV_SETUP.zh_CN.md) [![Kernel](https://img.shields.io/badge/-PREEMPT__RT-D83B01?style=flat-square&logo=linuxfoundation&logoColor=white&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start) [![Build](https://img.shields.io/badge/-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCA2NCA2NCI%2BPGRlZnM%2BPGNsaXBQYXRoIGlkPSJjIj48Y2lyY2xlIGN4PSIzMiIgY3k9IjMyIiByPSIyNCIvPjwvY2xpcFBhdGg%2BPC9kZWZzPjxjaXJjbGUgY3g9IjMyIiBjeT0iMzIiIHI9IjI5IiBmaWxsPSJub25lIiBzdHJva2U9IiNmZmYiIHN0cm9rZS13aWR0aD0iNSIvPjxnIGNsaXAtcGF0aD0idXJsKCNjKSI%2BPHBvbHlnb24gcG9pbnRzPSIwLDY0IDY0LDY0IDY0LDU1IDQsMTggMCwxOCIgZmlsbD0iI2ZmZiIgZmlsbC1vcGFjaXR5PSIuNTUiLz48cG9seWdvbiBwb2ludHM9IjY0LDkgNjQsNjQgMCw2NCAwLDQ1IDYwLDgiIGZpbGw9IiNmZmYiIGZpbGwtb3BhY2l0eT0iLjg1Ii8%2BPC9nPjwvc3ZnPg%3D%3D&labelColor=2B2B2B)](../xmake.lua)

[English](../README.md) | 简体中文

</div>

> [!NOTE]
> `miniAWARCH`（`0.0.1-alpha`）目前仍处在早期开发阶段，欢迎持续关注！等首个稳定版本发布后，希望它能给你带来顺手的开发体验。:>

## 目录

- [简介](#简介)
  - [miniAWARCH 是什么](#miniawarch-是什么)
  - [亮点与不足](#亮点与不足)
  - [适合哪些场景](#适合哪些场景)
- [支持的平台](#支持的平台)
- [快速上手](#快速上手)
  - [编译并运行测试](#编译并运行测试)
  - [跑通第一个零拷贝发布与订阅示例](#跑通第一个零拷贝发布与订阅示例)
  - [集成到你的工程](#集成到你的工程)
- [架构概览](#架构概览)
- [性能实测](#性能实测)
- [路线图](#路线图)
- [文档导航](#文档导航)
- [参与贡献](#参与贡献)
- [致谢](#致谢)
- [开源协议](#开源协议)

## 简介

### miniAWARCH 是什么

欢迎使用 `miniAWARCH`，一套面向资源受限 Linux 单板计算机的纯头文件 C++20 实时机器人框架。

如果你在同一块 Linux 开发板上把采集、状态估计、闭环控制和现场记录拆成多个独立进程运行，`miniAWARCH` 可以让它们直接通过共享内存交换数据，无需常驻中心代理进程。高频热路径全程保持无锁和零堆内存分配，遇到发布者重启或订阅者异常退出时，其余进程可以平稳恢复。

### 亮点与不足

**亮点**

- 本机进程之间直接通过共享内存点对点通信，无需常驻中心代理进程。框架在编译期按消息形态自动选择传输方式：小定长消息直接内联写入，大定长与变长帧零拷贝共享物理内存页，动态结构化消息（FlatBuffers）在槽位原地编码并直接访问。
- 同一个话题可以同时服务两类订阅者：控制循环默认读取最新一帧，预积分或录包程序按顺序消费连续历史帧，并在每次读取时获取确切的跳过计数。
- 单个进程异常退出不会锁死整条链路。发布者重启后，订阅者可以平滑切换到新通道，手里仍在处理的旧帧数据依然可读；订阅者意外终止后，由内核自动回收持有状态，发布者可以定向清理遗留槽位，不影响其他正常读取的进程。
- 多传感器时间同步与底层实时基础组件共用同一套无锁、零堆内存分配的热路径和可控的内存锁定上限。全库以纯头文件 C++20 形式交付，核心不绑定厂商板级 SDK 或具体控制算法。

**不足与限制**

- 仅支持 Linux。实现直接依赖 Linux 内核通信与实时特性，无法运行在 Windows、macOS 或裸机 RTOS 上。
- 目前仅覆盖单机通信与基础系统组件。跨机可视化桥接、节点与执行器运行时以及通用板级外设驱动仍在开发中，现阶段需要调用方自行组织进程与主循环。
- 共享内存容量与订阅数量上限在创建期固定。通道按最大单帧体积与缓存深度一次性预分配，运行期不支持动态扩容；单个池话题最多同时接入 62 个订阅者。
- 故障重连与遗留槽位清理不会在后台自动执行。框架不会隐式启动看门狗线程，发布者重启后的重连以及订阅者异常退出后的清理需要应用在维护周期显式触发。
- 仍处于 `0.0.1-alpha` 早期阶段，需要支持 C++20 的较新编译器（GCC 或 Clang），且不保证跨版本共享内存布局兼容；协议结构变化后需要统一重新编译并重启共享同一话题的所有进程。

### 适合哪些场景

- **高频闭环控制**：配合相位锁定定时、实时线程调度与无锁共享内存通道，运行 1 kHz IMU 采集与执行器控制循环，避免堆内存分配和锁竞争。
- **多进程感知与状态估计**：相机驱动或雷达驱动发布一份图像与点云，感知、VIO 和录包进程并发借用同一物理内存，单个进程异常退出时不会影响整条链路。
- **内存和算力吃紧的 ARM64 开发板**：控制二进制体积、常驻内存和内存锁定开销，适合在紧凑型嵌入式 Linux 单板机上长期稳定运行。

## 支持的平台

| 平台与工具      | 要求                                                                       | 说明                                                                                |
| --------------- | -------------------------------------------------------------------------- | ----------------------------------------------------------------------------------- |
| `aarch64` Linux | 首要嵌入式目标平台                                                         | 标准内核即可运行；调度强实时 FIFO 或轮转任务时建议搭配 `PREEMPT_RT`。               |
| `x86_64` Linux  | 主机开发与持续集成                                                         | 已在 Ubuntu 22.04 和 24.04 验证；Windows 主机可通过 WSL2 或 Linux 容器开发与交叉编译。 |
| 编译器          | 支持 `gnu17` 与 `gnuxx20` 的 GCC 或 Clang                                  | 交叉编译使用 `aarch64-linux-gnu` 工具链。                                           |
| 构建工具        | `xmake >= 2.9.8`                                                           | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。               |
| 系统运行库      | `pthread`、`rt`、`m`、`dl`                                                 | 标准 POSIX Linux 运行库。                                                           |
| 固定版本依赖    | `eigen 5.0.0`、`rapidyaml 0.16.0`、`flatbuffers v25.12.19`、`gtest 1.17.0` | 由 `xmake` 自动从 `awakelion-xmake-repo` 与 `xmake-repo` 拉取。                     |

## 快速上手

### 编译并运行测试

在装有 `xmake >= 2.9.8` 且当前用户可写入 `/dev/shm` 的 `x86_64` 或 `aarch64` Linux 环境中执行以下命令即可跑通全套测试（完整工具安装、`aarch64` 交叉编译与 `PREEMPT_RT` 权限配置见[开发环境配置指南](DEV_SETUP.zh_CN.md)）：

```bash
git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
cd miniAWARCH
xmake f -m release -y
xmake build -g tests
xmake test -g tests -v
```

### 跑通第一个零拷贝发布与订阅示例

把下面的代码保存为仓库根目录下的 `sample.cpp`。拆到两个独立进程运行时，先启动发布者进程，让 `/dev/shm` 下的话题对象先就绪。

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

将 `FLATBUFFERS_INCLUDE` 指向 FlatBuffers `v25.12.19` 头文件目录后编译运行：

```bash
g++ -std=c++20 -Iinclude -I"$FLATBUFFERS_INCLUDE" sample.cpp -pthread -lrt -o sample
./sample
```

`ImuSample` 大小为 40 字节，框架会自动走内联共享通道。较大的定长结构体与变长帧自动走零拷贝共享内存池（`tryLoan()` / `tryBorrow()`），FlatBuffers 消息则在池槽位中原地编码。完整多进程示例与通道实现细节见 [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp)、[test_fbs_pubsub.cpp](../test/test_fbs_pubsub.cpp) 和[通信 IPC 设计](design/comm-ipc.zh_CN.md)。

### 集成到你的工程

将公共头文件、生成的标准消息、CMake 配置与 `pkg-config` 文件安装到指定前缀目录：

```bash
xmake install -o /path/to/prefix
```

在 CMake 工程中按需引入组件即可：

```cmake
find_package(miniAWARCH REQUIRED COMPONENTS miniawarch-comm miniawarch-comm-msgs)
target_link_libraries(your_app PRIVATE miniAWARCH::miniawarch-comm miniAWARCH::miniawarch-comm-msgs)
```

也可以通过 `awakelion-xmake-repo`（`add_requires("miniawarch")`）、`xrepo-cmake` 或 `pkg-config` 直接接入。

## 架构概览

实线表示当前依赖关系，虚线表示规划中的目标。

```mermaid
flowchart TB
    App["下游应用与板级适配"]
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

| 构建目标               | 头文件目录                     | 职责范围                                                                      |
| ---------------------- | ------------------------------ | ----------------------------------------------------------------------------- |
| `miniawarch-al`        | `include/miniawarch/osal/`     | 共享内存、单调与墙上时钟、周期定时器、事件等待集与实时线程封装。              |
| `miniawarch-utils`     | `include/miniawarch/utils/`    | 对齐工具、硬件加速 CRC、无锁队列与内存池、异步日志与 YAML 1.2 配置。          |
| `miniawarch-comm`      | `include/miniawarch/comm/`     | 协议布局、FlatBuffers 槽内序列化、三通道本地共享内存通信、层级共享黑板与多传感器同步器。 |
| `miniawarch-comm-msgs` | `include/miniawarch/comm/msg/` | 内置 FlatBuffers 消息 Schema，在构建期生成头文件与编译期类型特征。            |
| `miniawarch-core`      | `include/miniawarch/core/`     | 规划中的节点生命周期管理、执行器调度与无锁参数更新运行时层。                  |

完整头文件清单、内存布局与跨层不变式见[设计文档总览](design/README.zh_CN.md)。

## 性能实测

以下数据实测于裸机 NVIDIA Jetson Orin Nano Super（`aarch64`、6 核 Cortex-A78AE `2×3` 双核簇、Linux `5.15.148-tegra`、`MAXN_SUPER`、`schedutil` `1.73 GHz`、常规 `SCHED_OTHER` 内核），所有框架通过 Docker `--ipc=host --net=host --pid=host` 在宿主机内核与独立物理核心上以独立操作系统进程运行。全部对标对象在同机同环境 Release 编译（GCC `13.3.0`、`rustc 1.100.1`、FlatBuffers `25.12.19`、`libzmq 4.3.5`）：`miniAWARCH`（`76829b2`）、`Eclipse iceoryx2 v0.11.0`、`HORUS v0.4.1` 与 `ROS 2 Jazzy`（`rmw_fastrtps_cpp` 默认传输、双向 Fast DDS DataSharing `LoanedMessage` 及 `rmw_cyclonedds_cpp`）。

![miniAWARCH、Eclipse iceoryx2、HORUS 与 ROS 2 裸机 ARM64 通信实测对比](assets/diagrams/comm-ipc-benchmark.zh_CN.svg)

| 测试场景 | `miniAWARCH` | `iceoryx2 v0.11.0` | `HORUS v0.4.1` | `ROS 2 Jazzy`（`Loan` / `FastDDS` / `CycloneDDS`） | 系统基线 |
| --- | --- | --- | --- | --- | --- |
| **S1** `16 B` / `64 B` 完整往返（`p50`） | `480` / `608 ns` | `1.44` / `1.44 µs` | `416` / `480 ns` | `114` / `260` / `175 µs`（`16 B`） | `raw_shm` `576`/`640 ns` · `AF_UNIX` `20.7`/`21.8 µs` · `ZeroMQ` `95.1`/`96.1 µs` |
| **S1** `4 MiB` 零拷贝完整往返（`p50` / `p99`） | `993 ns` / `1.12 µs` | `1.41` / `1.73 µs` | `2.50` / `3.07 µs` | `164 µs` / `9.94 ms` / `15.3 ms`（`p50`） | `raw_shm` `449 ns` · `AF_UNIX` `2.41 ms` · `ZeroMQ` `5.71 ms` |
| **S2** `1 kHz × 64 B` 定频单向（`p50` / `p99.9`） | `0.32` / `0.64 µs` | `0.38` / `2.82 µs` | `0.26` / `1.06 µs` | `85.1` / `129` / `84.2 µs`（`p50`） | `AF_UNIX` `16.8 µs` / `2.44 ms` |
| **S2** `100 Hz × 1 MiB` 定频单向（`p50` / `p99.9`） | `0.51` / `2.50 µs` | `0.67` / `11.9 µs` | `0.67` / `2.98 µs` | `147 µs` / `1.25 ms` / `2.53 ms`（`p50`） | `AF_UNIX` `483 µs` / `2.38 ms` |
| **S2** `30 Hz × 4 MiB` 定频单向（`p50` / `p99.9`） | `0.54` / `1.57 µs` | `0.83` / `15.5 µs` | `0.90` / `3.49 µs` | `195 µs` / `4.45 ms` / `9.05 ms`（`p50`） | `AF_UNIX` `1.78` / `2.69 ms` |
| **S3** `1 MiB` 一对多扇出 `N = 1 → 5`（`p50` · `PSS`） | `0.42 → 2.11 µs` · `10.7 → 11.8 MiB` | `0.38 → 1.47 µs` · `5.5 → 9.3 MiB` | `0.48 → 3.23 µs` · `73.5 → 74.5 MiB` | `Loan`：`52 → 77 µs` · `56 → 106 MiB`（`FastDDS`：`1.39 ms` · `101 MiB`） | — |
| **S4** `Nested4K`（约 `3.8 KiB`）端到端 / 纯读取（`p50`） | `1.50 µs` / `192 ns`（`tryView`） | `3.23 µs` / `768 ns`（`Flatbuffer`） | `12.6 µs` / `8.90 µs`（`Bincode`） | `FastDDS`：`61.8` / `9.57 µs` · `Cyclone`：`39.2` / `10.6 µs`（`CDR`） | `miniAWARCH` 解包：`2.88` / `1.12 µs` |
| **S5** `Blackboard` `64 B` 无竞争 / 持续写竞争读取（`p50` · `p99`） | `96 ns` / `128 ns` · `288 ns`* | `64 ns` / `288 ns` · `320 ns`** | — | — | `pthread_rwlock` 写竞争：`2.24 µs` / `17.5 µs`（`p99.9` `102 µs`） |

- **实测边界说明**：
  - `S1` 直接报告完整 `A → B → A` 往返耗时；所有共享内存通道均零丢帧且稳态缺页 `0/0`。超过 `4 KiB` 后值拷贝随内存拷贝线性退化（`4 MiB` 时 `miniAWARCH` 为 `2.21 ms`、`iceoryx2` 为 `2.23 ms`）；`HORUS` 每次新建清零的 `1 MiB` `Image::new` 耗时 `107 µs`。
  - `S5` `*` `miniAWARCH` 在持续写竞争下产生 `2,270 / 200k`（`1.14%`）有界重试空值，支持多写者崩溃自愈写入（`set()` `2.18 µs`，同期写入 `1.88 万`次）；`**` `iceoryx2 v0.11.0` 采用单写者原子契约（`set()` `64 ns`，同期 `39.07 万`次写入零空值）。
  - 常规 `SCHED_OTHER` 与 `schedutil` 条件下，`p50` 与 `p99` 反映传输路径耗时，`p99.9` 与 `max` 包含宿主机调度抢占。

在任意 `aarch64` 或 `x86_64` Linux 主机上按 [benchmark/README.md](../benchmark/README.md) 一键复现完整套件：

```bash
docker build -f benchmark/Dockerfile -t miniawarch-bench:jazzy benchmark/
docker run --rm --ipc=host --net=host --pid=host -v "$PWD:/work" miniawarch-bench:jazzy bash /work/benchmark/run_benchmarks.sh
```

共享内存布局、通道选择边界与并发机制详见[通信 IPC 设计](design/comm-ipc.zh_CN.md)。

## 路线图

| 范围                                   | 当前状态 | 主要内容                                                                             |
| -------------------------------------- | -------- | ------------------------------------------------------------------------------------ |
| 系统抽象层（`miniawarch-al`）          | 已就绪   | 支持崩溃恢复的共享内存、单调周期定时器、零堆分配事件等待集与实时线程封装。           |
| 基础工具层（`miniawarch-utils`）       | 已就绪   | 无锁队列、零拷贝共享内存池、双队列异步日志、防断电原子保存 YAML 1.2 与硬件加速 CRC。 |
| 本地共享内存通信（`miniawarch-comm`）  | 已就绪   | 编译期三通道发布与订阅、FlatBuffers 特征生成、层级共享黑板、多传感器同步器与内置标准消息。 |
| 远程桥接、实时通信与 `examples/`       | 阶段一   | 面向 Foxglove、PlotJuggler 与 `rqt` 的零拷贝远程观测（`zenoh-pico`）、实时发布订阅与示例。 |
| 数学工具、`miniawarch-core` 与文档站   | 阶段二   | Eigen 与刚体坐标变换辅助、节点生命周期与执行器、无锁参数通道及 ReadTheDocs 文档站。  |
| 通用 Linux 外设驱动与 ARM64 开发板验证 | 阶段三   | 通用 Linux `gpio`、`pwm`、`spi` 与 `uart` 驱动，在 SG2002 LicheeRV Nano 与银河派实测。 |
| 32 位 ARM、RISC-V Linux 与多核间通信   | 阶段四   | 扩展目标架构支持，提供 Linux 与协处理器实时核之间的异构多核通信链路。                |

详细编号需求与验收标准见 [.todo](../.todo) 和[产品需求文档](PRD.zh_CN.md)。

## 文档导航

| 文档                                                                                            | 面向读者             | 涵盖范围                                                             |
| ----------------------------------------------------------------------------------------------- | -------------------- | -------------------------------------------------------------------- |
| [开发环境配置](DEV_SETUP.zh_CN.md)（[English](DEV_SETUP.md)）                                   | 新手与集成者         | 工具链安装、本机与 `aarch64` 交叉编译、安装导出与实时运行权限配置。  |
| [设计文档总览](design/README.zh_CN.md)（[English](design/README.md)）                           | 读者与评审者         | 五层架构、完整源码地图、跨层不变式与自动化测试验证矩阵。             |
| [通信 IPC 设计](design/comm-ipc.zh_CN.md)（[English](design/comm-ipc.md)）                      | 通信层使用者与贡献者 | 设计推演、序列化实测对比、共享内存布局、连续采样、崩溃恢复与层级黑板。 |
| [多通道同步器设计](design/comm-synchronizer.zh_CN.md)（[English](design/comm-synchronizer.md)） | 多传感器融合开发者   | 有界时间差与最新时间同步、池槽位余量保留与枢轴通道超时切换。         |
| [OSAL 设计](design/osal.zh_CN.md)（[English](design/osal.md)）                                  | 系统层开发者         | 共享内存、时钟、事件与实时线程的底层设计与实现。                     |
| [基础工具层设计](design/utils.zh_CN.md)（[English](design/utils.md)）                           | 系统层开发者         | 无锁环形队列、共享内存池、异步日志、YAML 1.2 配置与硬件加速 CRC。    |
| [设计文档模板](design/template.zh_CN.md)（[English](design/template.md)）                       | 新功能作者           | 编写和评审新模块设计文档的参考模板。                                 |
| [仓库 Agent Skills](../skills/README.md)                                                        | 贡献者与 AI 工具     | 用于源码导读、模块设计、实时代码审查与双语文档同步的仓库内技能集。   |
| [产品需求文档](PRD.zh_CN.md)（[English](PRD.md)）                                               | 维护者               | 带编号的实时性、各层功能、构建 CI 要求与发布阶段规划。               |
| [更新日志](../CHANGELOG.md)                                                                     | 全体用户             | 按 Keep a Changelog 规范维护的变更记录。                             |

## 参与贡献

欢迎提交问题反馈、设计讨论和 Pull Request。动手修改前请先阅读[贡献指南](../CONTRIBUTING.md)，了解代码规范、测试要求和本地 CI 校验命令。如果计划新增核心模块或调整共享内存协议，请先参照[设计文档模板](design/template.zh_CN.md)整理设计说明。

## 致谢

`miniAWARCH` 在设计中借鉴了以下开源项目的思路与工程实践：

| 项目                                                                        | 开源协议         | 参考内容                                                                           |
| --------------------------------------------------------------------------- | ---------------- | ---------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0       | 日志器架构、多输出端层次设计与测试计时辅助工具。                                   |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib       | 硬件加速 `CRC-32C` 核心算法与分段 CRC 合并计算。                                   |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause     | 固定步长内存池、缓存行隔离与零拷贝报文句柄设计。                                   |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT              | 编译期级别裁剪、动态标签与关键字过滤、ANSI 着色、`hexdump` 及按体积轮转日志。      |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)             | Apache-2.0 / MIT | 在 `WaitSet` 中统一复用原生事件与文件描述符的接口设计，以及模块化演进式设计文档。  |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0       | 跨语言零拷贝线格式、槽内尾对齐原地构造与运行期缓冲区校验。                         |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0       | 单调相位锁定周期等待、O(1) 跳过超时周期及计时基础件与调度策略解耦。                |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause     | 在线频率估计、枢轴通道故障切换与低频样本零阶保持同步。                             |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0       | 借出式零拷贝发布、层级话题命名、静态等待集划分及规划中的节点与执行器运行时模型。   |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0       | 构建期从消息 Schema 自动生成编译期类型特征头文件的流程。                           |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause     | IEEE RTSS 2023 有界时间差最优多通道同步算法的零堆内存分配 C++20 实现。             |

## 开源协议

`miniAWARCH` 采用 [Apache License 2.0](../LICENSE) 协议开源。
