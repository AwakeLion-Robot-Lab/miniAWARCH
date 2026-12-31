<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="assets/logo/logo.svg" width="420" />
</picture>

*面向资源受限、多核弱内存序 Linux 开发板的轻量级 C++20 实时机器人框架*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&logo=githubactions&logoColor=white&label=&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml) [![Codecov](https://img.shields.io/codecov/c/github/AwakeLion-Robot-Lab/miniAWARCH/main?style=flat-square&logo=codecov&logoColor=white&label=&labelColor=2B2B2B)](https://codecov.io/gh/AwakeLion-Robot-Lab/miniAWARCH) [![License](https://img.shields.io/badge/-Apache%202.0-0078D4?style=flat-square&logo=apache&logoColor=white&labelColor=2B2B2B)](../LICENSE) [![C++20](https://img.shields.io/badge/-C%2B%2B20-005A9E?style=flat-square&logo=cplusplus&logoColor=white&labelColor=2B2B2B)](../xmake.lua) [![Platform](https://img.shields.io/badge/-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&logo=linux&logoColor=white&labelColor=2B2B2B)](DEV_SETUP.zh_CN.md) [![Kernel](https://img.shields.io/badge/-PREEMPT__RT-D83B01?style=flat-square&logo=linuxfoundation&logoColor=white&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start) [![Build](https://img.shields.io/badge/-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCA2NCA2NCI%2BPGRlZnM%2BPGNsaXBQYXRoIGlkPSJjIj48Y2lyY2xlIGN4PSIzMiIgY3k9IjMyIiByPSIyNCIvPjwvY2xpcFBhdGg%2BPC9kZWZzPjxjaXJjbGUgY3g9IjMyIiBjeT0iMzIiIHI9IjI5IiBmaWxsPSJub25lIiBzdHJva2U9IiNmZmYiIHN0cm9rZS13aWR0aD0iNSIvPjxnIGNsaXAtcGF0aD0idXJsKCNjKSI%2BPHBvbHlnb24gcG9pbnRzPSIwLDY0IDY0LDY0IDY0LDU1IDQsMTggMCwxOCIgZmlsbD0iI2ZmZiIgZmlsbC1vcGFjaXR5PSIuNTUiLz48cG9seWdvbiBwb2ludHM9IjY0LDkgNjQsNjQgMCw2NCAwLDQ1IDYwLDgiIGZpbGw9IiNmZmYiIGZpbGwtb3BhY2l0eT0iLjg1Ii8%2BPC9nPjwvc3ZnPg%3D%3D&labelColor=2B2B2B)](../xmake.lua)

[English](../README.md) | 简体中文

</div>

> [!NOTE]
> `miniAWARCH`（`0.0.1-alpha`）目前仍处在早期开发阶段，欢迎持续关注！等首个稳定版本发布后，希望它能给你带来顺手的开发体验。:>

## 目录

- [目录](#目录)
- [简介](#简介)
  - [miniAWARCH 是什么](#miniawarch-是什么)
  - [可以做什么和不可以做什么](#可以做什么和不可以做什么)
    - [可以做什么](#可以做什么)
    - [不可以做什么](#不可以做什么)
  - [适合哪些场景](#适合哪些场景)
- [支持的平台](#支持的平台)
- [快速上手](#快速上手)
  - [编译并运行测试](#编译并运行测试)
  - [跑通第一个零拷贝发布与订阅示例](#跑通第一个零拷贝发布与订阅示例)
  - [集成到你的工程](#集成到你的工程)
- [架构概览](#架构概览)
- [性能实测](#性能实测)
  - [延迟与序列化实测（S1–S5）](#延迟与序列化实测s1s5)
  - [内存占用、泄漏与压力实测（M0–M5）](#内存占用泄漏与压力实测m0m5)
  - [Linux 外设驱动实测（H0–H5）](#linux-外设驱动实测h0h5)
- [路线图](#路线图)
- [文档导航](#文档导航)
- [参与贡献](#参与贡献)
  - [贡献者](#贡献者)
- [致谢](#致谢)
- [开源协议](#开源协议)

## 简介

### miniAWARCH 是什么

设想这样一个场景：一套 1 kHz 控制循环在 `x86_64` 开发机上跑得滴水不漏，刚部署到多核 `ARM64` 机器人开发板，传感器数据还是会断断续续的。在弱内存序的对称多处理器（SMP）硬件上，不同核心会悄悄重排内存读写顺序，彼此争抢同一缓存行也会把无声的并发放大成毫秒级抖动。

欢迎使用 `miniAWARCH`，一套面向资源受限 Linux 单板计算机的纯头文件 C++20 实时机器人框架。框架从底层就将多核弱内存序可见性与缓存行隔离作为每条无锁通道、共享黑板与运行时热路径的基本前提，具体内存序与布局细节见[设计文档总览](design/README.zh_CN.md)。

### 可以做什么和不可以做什么

#### 可以做什么

- **使用纯头文件 C++20 组件搭建实时 Linux 控制循环与通用外设链路**：零第三方库依赖操作任意波特率非阻塞串口（`UART`）、字符设备数字输入输出与边沿中断（`GPIO`）、同步 `SPI` 总线与预打开 `PWM` 通道，并将串口与 GPIO 描述符直接接入事件等待集和执行器。
- **基于确定性五态生命周期状态机构建并编排机器人节点**：通过继承或回调组合被动节点（`Node`）与自驱动实时节点（`RTNode`），提供安全停机钩子、零堆内存分配的周期步进与耗时统计、层级话题路径解析、可选 YAML 启动配置、可选诊断日志与可选本地进程间生命周期控制服务；支持单核零额外线程循环与多核隔离执行组调度，并提供非实时维护通道、两阶段启动、逆序安全停机、显式故障策略与信号安全停机请求。
- **在同一块 Linux 开发板上的独立进程之间通过共享内存直接交换数据，无需常驻中心代理进程。**
- **用同一个话题同时服务控制循环和录包程序**：每个订阅者可以读取最新一帧，也可以按顺序消费连续保留的历史帧，也就是 ROS 2 的 QoS。
- **在独立进程之间提供无中心代理进程的本地请求应答服务**：支持同步调用、可选调用、有界指数退避重试与流水线异步调用，服务端与客户端均可直接接入等待集。
- **通过共享内存黑板与进程内校验参数快照（`Param<T>`）共享状态数据与运行期参数**：实时线程在无锁且零堆内存分配的路径上获取数值，并沿父子黑板层级解析继承的键，**也就是实时的 Debug 调参**。
- **通过编译期拓扑校验在多进程之间共享静态与动态三维坐标系**：刚体坐标变换树遵循 ROS REP-0103、REP-0105 与 Hamilton 四元数约定，按边隔离并发写入权限，支持将坐标边快照打包至内置 `tf.fbs` 消息 Schema 用于网络或进程间传输，并在零堆内存分配的路径上完成路径组合查询。
- **同步多路话题数据帧并换算外部独立硬件时钟，全程零堆内存分配**：通过有界频偏与重启自动重新锚定将外部传感器或下位机时间戳映射至本地单调时钟（`TICSync`），再按固定时间差上限配对多路数据帧或跟踪当前最快的活跃话题，在输入停滞时自动完成故障切换。
- **在发布者重启或订阅者被强制终止后恢复链路，不阻塞其余存活进程**：存活的订阅者可以重新连接到重启后的发布者，已经借出的旧帧在释放前依然可读。
- **将本地话题跨网络转发并通过 TCP 流式输出异步日志**：浅层 `zenoh-pico` 封装直接复用本地话题名与共享内存借用切片完成远程发布与订阅，异步日志器支持以结构化 NDJSON 或纯文本向远端采集服务实时推送日志。

#### 不可以做什么

- **在 Windows、macOS 或裸机 RTOS 上运行**：框架直接依赖 Linux 共享内存、文件锁和实时调度接口。使用 Windows 主机时，需要在 WSL2 或 Linux 容器中开发和测试。不过你可以自己根据本框架已有的`uart.hpp`做一个通过串口通信的上下位机通信系统。
- **保证跨版本的共享内存布局兼容，或在 C++20 之前的编译器上构建**：在 `0.0.1-alpha` 阶段，共享内存布局可能随版本调整。布局变更后，需要统一重新编译并重启共享同一话题或黑板的所有进程。构建环境需要支持 C++20 的 GCC 或 Clang 编译器。

### 适合哪些场景

- **高频闭环控制**：配合相位锁定定时、实时线程调度与无锁共享内存通道，运行 1 kHz IMU 采集与执行器控制循环，避免堆内存分配和锁竞争。
- **多进程感知与状态估计**：相机驱动或雷达驱动发布一份图像与点云，感知、VIO 和录包进程并发借用同一物理内存，单个进程异常退出时不会影响整条链路。
- **内存和算力吃紧的 ARM64 开发板**：控制二进制体积、常驻内存和内存锁定开销，适合在紧凑型嵌入式 Linux 单板机上长期稳定运行。

## 支持的平台

| 平台与工具      | 要求                                                                                                                              | 说明                                                                                   |
| --------------- | --------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------- |
| `aarch64` Linux | 首要嵌入式目标平台                                                                                                                | 标准内核即可运行；调度强实时 FIFO 或轮转任务时建议搭配 `PREEMPT_RT`。                  |
| `x86_64` Linux  | 主机开发与持续集成                                                                                                                | 已在 Ubuntu 22.04 和 24.04 验证；Windows 主机可通过 WSL2 或 Linux 容器开发与交叉编译。 |
| 编译器          | 支持 `gnu17` 与 `gnuxx20` 的 GCC 或 Clang                                                                                         | 交叉编译使用 `aarch64-linux-gnu` 工具链。                                              |
| 构建工具        | `xmake >= 2.9.8`                                                                                                                  | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。                  |
| 系统运行库      | `pthread`、`rt`、`m`、`dl`                                                                                                        | 标准 POSIX Linux 运行库。                                                              |
| 固定版本依赖    | `eigen 5.0.1`、`manif 0.0.5`、`rapidyaml 0.16.0`、`tinyxml2 11.0.0`、`flatbuffers v25.12.19`、`zenoh-pico 1.10.2`、`gtest 1.17.0` | 由 `xmake` 自动从 `awakelion-xmake-repo` 与 `xmake-repo` 拉取。                        |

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
find_package(miniAWARCH REQUIRED COMPONENTS miniawarch-comm-ipc miniawarch-comm-msgs)
target_link_libraries(your_app PRIVATE miniAWARCH::miniawarch-comm-ipc miniAWARCH::miniawarch-comm-msgs)
```

也可以通过 `awakelion-xmake-repo`（`add_requires("miniawarch")`）、`xrepo-cmake` 或 `pkg-config` 直接接入。

通过 CMake、`xmake` 或 `pkg-config` 接入工程后，可直接包含统一总入口头文件 `#include "miniawarch/miniawarch.hpp"`（链接 `miniawarch-comm-web` 时自动引入远程 `zenoh-pico` 封装），或按需包含 `miniawarch/<layer>/` 下的单个叶头文件。公共类型与函数直接导出在 `mar::` 命名空间下，坐标变换位于 `mar::tf::`，URDF 1.0 解析位于 `mar::urdf::`。

## 架构概览

箭头表示当前的有效目标依赖关系。

```mermaid
flowchart TB
    App["下游应用与板级适配"]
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

| 构建目标               | 头文件目录                                            | 职责范围                                                                                                                                                                                           |
| ---------------------- | ----------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `miniawarch-al`        | `include/miniawarch/osal/`、`include/miniawarch/hal/` | 共享内存、单调与墙上时钟、周期定时器、事件等待集、实时线程与通用 Linux 外设驱动（`UART`、`GPIO`、`SPI`、`PWM`）。                                                                                  |
| `miniawarch-utils`     | `include/miniawarch/utils/`                           | 对齐工具、硬件加速 CRC、无锁队列与内存池、经校验的实时参数快照（`Param<T>`）、异步日志（终端、轮转文件与 TCP 流推送）、YAML 1.2 配置、URDF 1.0 解析与编译期坐标变换树。                                           |
| `miniawarch-comm-ipc`  | `include/miniawarch/comm/`                            | 协议布局、FlatBuffers 槽内序列化、三通道本地共享内存通信、本地请求应答服务、层级共享黑板、共享内存坐标变换与多传感器同步器。                                                                       |
| `miniawarch-comm-web`  | `include/miniawarch/comm/web/`                        | 基于 `zenoh-pico` 的浅层远程发布订阅封装，复用本地话题名与共享内存借用切片。                                                                                                                       |
| `miniawarch-comm-msgs` | `include/miniawarch/comm/msg/`                        | 内置 FlatBuffers 消息 Schema（`Header`、`Imu`、`Servo`、`Log`、`TransformBatch`），在构建期生成头文件与编译期类型特征。                                                                            |
| `miniawarch-core`      | `include/miniawarch/core/`、`include/miniawarch/miniawarch.hpp` | 确定性五态生命周期状态机（`Lifecycle`）、可组合基础节点（`Node`，含安全停机钩子、执行耗时统计与可选本地生命周期控制服务）、多执行组调度编排器（`Executor`）、自驱动实时节点（`RTNode`）以及统一聚合门面。 |

完整头文件清单、内存布局与跨层不变式见[设计文档总览](design/README.zh_CN.md)。

## 性能实测

以下数据实测于裸机 NVIDIA Jetson Orin Nano Super（`aarch64`、6 核 Cortex-A78AE `2×3` 双核簇、Linux `5.15.148-tegra`、`MAXN_SUPER`、`schedutil` `1.73 GHz`、常规 `SCHED_OTHER` 内核、`7.44 GiB` 物理内存、`16.0 GiB` 交换空间、`3.72 GiB` `/dev/shm`），所有框架通过 Docker `--ipc=host --net=host --pid=host` 在宿主机内核上以独立操作系统进程运行。全部对标对象在同机同环境 Release 编译（GCC `13.3.0`、Clang `18.1.3`、`rustc 1.100.1`、FlatBuffers `25.12.19`、`libzmq 4.3.5`）：`miniAWARCH`（`9edc66b`，`v0.0.1-alpha`）、`Eclipse iceoryx2 v0.11.0`、`HORUS v0.4.1` 与 `ROS 2 Jazzy`（`rmw_fastrtps_cpp` 默认传输、Fast DDS DataSharing `LoanedMessage` 及 `rmw_cyclonedds_cpp`）。

### 延迟与序列化实测（S1–S5）

![miniAWARCH、Eclipse iceoryx2、HORUS 与 ROS 2 裸机 ARM64 通信实测对比](assets/diagrams/comm-ipc-benchmark.zh_CN.svg)

| 测试场景                                                            | `miniAWARCH`                         | `iceoryx2 v0.11.0`                   | `HORUS v0.4.1`                       | `ROS 2 Jazzy`（`Loan` / `FastDDS` / `CycloneDDS`）                             | 系统基线                                                                           |
| ------------------------------------------------------------------- | ------------------------------------ | ------------------------------------ | ------------------------------------ | ------------------------------------------------------------------------------ | ---------------------------------------------------------------------------------- |
| **S1** `16 B` / `64 B` 完整往返（`p50`）                            | `512` / `576 ns`                     | `1.41` / `1.41 µs`                   | `544` / `544 ns`                     | `135` / `277` / `181 µs`（`16 B`）                                             | `raw_shm` `576`/`672 ns` · `AF_UNIX` `22.6`/`23.8 µs` · `ZeroMQ` `97.4`/`101 µs`   |
| **S1** `4 MiB` 零拷贝完整往返（`p50` / `p99`）                      | `992 ns` / `1.12 µs`                 | `1.41` / `1.70 µs`                   | `1.63` / `1.95 µs`                   | `191 µs` / `9.14 ms` / `19.5 ms`（`p50`）                                      | `raw_shm` `544 ns` · `AF_UNIX` `2.42 ms` · `ZeroMQ` `5.94 ms`                      |
| **S2** `1 kHz × 64 B` 定频单向（`p50` / `p99.9`）                   | `0.29` / `0.67 µs`                   | `0.42` / `1.57 µs`                   | `0.26` / `1.18 µs`                   | `82.8` / `136` / `85.7 µs`（`p50`）                                            | `AF_UNIX` `17.0` / `508 µs`                                                        |
| **S2** `100 Hz × 1 MiB` 定频单向（`p50` / `p99.9`）                 | `0.51` / `1.47 µs`                   | `0.77` / `4.26 µs`                   | `0.67` / `3.33 µs`                   | `130 µs` / `1.23 ms` / `2.61 ms`（`p50`）                                      | `AF_UNIX` `475 µs` / `10.5 ms`                                                     |
| **S2** `30 Hz × 4 MiB` 定频单向（`p50` / `p99.9`）                  | `0.58` / `4.24 µs`                   | `1.22` / `5.22 µs`                   | `0.90` / `4.95 µs`                   | `184 µs` / `4.39 ms` / `10.0 ms`（`p50`）                                      | `AF_UNIX` `2.04` / `4.13 ms`                                                       |
| **S3** `1 MiB` 一对多扇出 `N = 1 → 5`（`p50` · `PSS`）              | `0.42 → 2.11 µs` · `10.5 → 11.6 MiB` | `0.54 → 1.41 µs` · `5.7 → 9.6 MiB`   | `0.58 → 2.75 µs` · `82.6 → 83.6 MiB` | `Loan`：`61.5 → 82.6 µs` · `58.3 → 98.5 MiB`（`FastDDS`：`1.44 ms` · `93.7 MiB`） | —                                                                                  |
| **S4** `Nested4K`（约 `3.8 KiB`）端到端 / 纯读取（`p50`）           | `1.47 µs` / `192 ns`（`tryView`）    | `3.26 µs` / `768 ns`（`Flatbuffer`） | `8.22 µs` / `4.54 µs`（`Bincode`）   | `FastDDS`：`56.6` / `10.5 µs` · `Cyclone`：`39.6` / `13.0 µs`（`CDR`）         | `miniAWARCH` 解包：`2.85` / `1.12 µs`                                              |
| **S5** `Blackboard` `64 B` 无竞争 / 持续写竞争读取（`p50` · `p99`） | `96 ns` / `256 ns` · `416 ns`*       | `64 ns` / `192 ns` · `320 ns`**      | —                                    | —                                                                              | `pthread_rwlock` 写竞争：`1.38 µs` / `16.9 µs`（`p99.9` `31.1 µs`）                |

- **实测边界说明**：
  - `S1` 直接报告完整 `A → B → A` 往返耗时；所有共享内存通道均零丢帧且稳态缺页 `0/0`。超过 `4 KiB` 后值拷贝随内存拷贝线性退化（`4 MiB` 时 `miniAWARCH` 为 `2.27 ms`、`iceoryx2` 为 `2.25 ms`）；`HORUS` 每次新建清零的 `1 MiB` `Image::new` 耗时 `107 µs`。
  - `S5` `*` `miniAWARCH` 在持续写竞争下对 `20 万`次读取保持零空值（同期写入 `36.0 万`次），预解析槽位句柄读取 4 级别名耗时 `65 ns`（`7.40M ops/s`）、未变化短路检测耗时 `64 ns`（`9.78M ops/s`）、槽位写入耗时 `96 ns`（`5.83M ops/s`），键名双缓冲 `set()` 耗时 `128 ns`（`5.07M ops/s`），并保留单槽惰性崩溃可恢复写锁；`**` `iceoryx2 v0.11.0` 采用单写者原子契约（`set()` `64 ns`，同期 `34.3 万`次写入零空值）。
  - 常规 `SCHED_OTHER` 与 `schedutil` 条件下，`p50` 与 `p99` 反映传输路径耗时，`p99.9` 与 `max` 包含宿主机调度抢占。

### 内存占用、泄漏与压力实测（M0–M5）

![裸机 ARM64 内存占用与压力实测](assets/diagrams/comm-ipc-memory-benchmark.zh_CN.svg)

| 测试场景                                                                       | `miniAWARCH`                                                                                                               | `iceoryx2 v0.11.0`                                    | `HORUS v0.4.1`                                       | `ROS 2 Jazzy`（`Loan` / `FastDDS` / `CycloneDDS`）                                                                            | 系统基线                                             |
| ------------------------------------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------- | ---------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------- |
| **M1b** `256 B` 32 进程环形拓扑（`PSS` · `/dev/shm` · 线程数）                 | `14.5 MiB` · `122 KiB` · `32`                                                                                              | `38.1 MiB` · `442 KiB` · `32`                         | `13.4 MiB` · `1.05 MiB` · `32`                       | `410` / `405` / `201 MiB`（`384–512` 线程）                                                                                   | —                                                    |
| **M1c** `4 MiB` 一对多扇出 `N = 1 → 8`（`/dev/shm` · `PSS` · 退出残留）        | `32.0 MiB` · `34.2 → 37.5 MiB` · `0 B`                                                                                     | `152 → 656 MiB` · `7.42 → 15.7 MiB` · `16 B`          | `1,024 MiB` · `81.9 → 84.7 MiB` · `1,024 MiB`        | `Loan`：`73.8 MiB` · `109 → 208 MiB` · `FastDDS 173` · `Cyclone 169 MiB`                                                      | —                                                    |
| **M2a / M2b** `90 s` 浸泡（`1 MiB @ 100 Hz` `PSS` · `p99`）与 Sanitizer 验证   | `10.1 MiB`（`Δ0 B`）· `2.18 µs`（`ASan/LSan/UBSan` 零泄漏零报错，`0 B` 残留）                                              | `4.38 MiB`（`Δ0 B`）· `4.48 µs`（`38.0 MiB` 共享内存） | `131 MiB`（`Δ0 B`）· `4.90 µs`（`1,024 MiB` 残留）    | `Loan`：`51.5 MiB` · `299 µs` · `FastDDS`：`43.6 MiB` · `11.4 ms` · `Cyclone`：`51.9 MiB` · `115 ms`                          | —                                                    |
| **M3** `1 MiB` 强制终止恢复（`sub_kill` 20× · `pub_kill` 15× · 残留）          | `20/20` · `15/15`（`94.7 ms`* · `0 B`）                                                                                    | `20/20` · `15/15`（`100.3 ms`* · `16 B`）             | `20/20` · `15/15`（`283 ms` · `1,024 MiB` 残留）     | `Loan`：`20/20`、`1.01 s`（残留 `258 MiB`）· `FastDDS`：`sub_kill` `0/20`、`738 ms` · `Cyclone`：`20/20`、`143 ms`            | —                                                    |
| **M4b** `1 MiB @ 100 Hz` 内存压力尾延迟（`p50` / `p99` / `p99.9` / `max`）     | `mlock`：`1.60 µs` / `1.66 ms` / `11.7 ms` / `21.7 ms`（锁定 `12.1 MiB`）· 默认：`1.18 µs` / `2.84 ms` / `8.02 ms` / `16.4 ms` | `3.30 µs` / `1.89 ms` / `4.47 ms` / `8.41 ms`         | `3.30 µs` / `343 µs` / `3.47 ms` / `8.35 ms`         | `Loan`：`189 µs` / `4.94` / `13.7` / `21.9 ms`（丢帧 `8`）· `FastDDS`：`1.46` / `51.8` / `119` / `123 ms` · `Cyclone`：`113` / `189` / `245` / `259 ms` | —                                                    |
| **M5a / M5b** `Blackboard` `1024` 键 × `16` 进程（`PSS` · `/dev/shm` · `p99`） | `7.85 MiB` · `270 KiB` · `128 ns`（写者崩溃恢复 `20/20`，热路径零堆增长）                                                  | `10.5 MiB` · `570 KiB` · `320 ns`（`16 B` 残留）      | —                                                    | —                                                                                                                             | `pthread_rwlock`：`7.48 MiB` · `80.1 KiB` · `320 ns` |

- **实测边界说明**：
  - 在 `M1c`、`M2a`、`M4a` 与 `M4b` 中，`miniAWARCH` 与 `iceoryx2` 均逐页写入 `1 MiB` 与 `4 MiB` 数据帧的每个 `4 KiB` 页。`miniAWARCH` 轮转使用固定 8 槽共享内存池（`8 MiB` / `32 MiB`），实测 `PSS` 完整包含全部 8 槽常驻帧缓冲，且 `/dev/shm` 占用不随订阅者数量增长；`iceoryx2` 在随订阅者扩展的 `/dev/shm` 池（`4 MiB` 场景为 `152 → 656 MiB`）中复用热槽位，当订阅者处理滞后时按需触页并使物理内存上升（`M4a` `1 MiB` 下 `PSS` 升至 `20.4 MiB`）。
  - `M3` `*` 发布者终止恢复耗时在全部传输上统一包含 `100 Hz` 下的 `10` 帧确认窗口，扣除窗口后 `miniAWARCH` 与 `iceoryx2` 净重连均低于 `10 ms`。
  - `M4b` 启用内存锁定需要 `CAP_IPC_LOCK` 与无上限 `memlock` 权限；在 `SCHED_OTHER` 下约 `2.4 GiB` 并发匿名内存压力中，锁定 `12.1 MiB` 使 `1 MiB` 负载的发布者主缺页次数降低 `32.5×`（`2,112 → 65`）、`p99` 从 `2.84 ms` 降至 `1.66 ms` 且零丢帧，`p99.9` 与 `max` 包含宿主机调度抢占。

### Linux 外设驱动实测（H0–H5）

以下数据直接在裸机 NVIDIA Jetson Orin Nano Super（`aarch64`、Linux `5.15.148-tegra`、`schedutil`、常规 `SCHED_OTHER`、GCC `13.4.0`、提交 `9edc66b`、`v0.0.1-alpha`）上基于真实 `/dev/gpiochip0`、`/dev/spidev0.0`（`10 MHz`）、`/sys/class/pwm/pwmchip0/pwm0` 与 `openpty`（`termios2`）路径测得，对标 `libgpiod v2.3.2`（C 与 C++ 接口）、`c-periphery v2.5.2`、`Asio 1.32.0` 及原始内核接口基线。

![裸机 ARM64 Linux 外设驱动实测](assets/diagrams/hal-benchmark.zh_CN.svg)

| 测试场景 | `miniAWARCH`（`mar::hal`） | `libgpiod v2.3.2`（`C` / `C++`） | `c-periphery v2.5.2` | `Asio 1.32.0` / 常规写法 | 原始内核基线 |
| --- | --- | --- | --- | --- | --- |
| **H1d** UART `64 B` 缓冲直读（`p50` / `p99`） | `1.60` / `2.78 µs`（`1` 描述符，`0 B` 堆分配） | — | `3.84` / `4.51 µs`（`2` 次系统调用） | `Asio`：`2.43` / `2.62 µs`（`4` 描述符） | `2.37` / `2.78 µs` |
| **H1b** UART `1 kHz × 64 B` 唤醒等待（`p50` / `p99`） | `25.0` / `57.2 µs`（`WaitSet`，`1` 描述符） | — | `33.9` / `341 µs`（`select`） | `Asio`：`32.6` / `212 µs`（`epoll`） | `20.8` / `128 µs` |
| **H2a** GPIO `16` 线原子读取（`p50` · 描述符 · 堆分配） | `33.9 µs` · `1` 描述符 · `0 B` | `C`：`34.1 µs`（`0 B`）· `C++`：`34.1 µs`（`1.22–1.83 MiB`*） | `40.4 µs` · `32` 描述符 · `0 B` | — | `33.9 µs` · `1` 描述符 |
| **H2c / H2d** GPIO 重配置 / 申请释放（`p50`） | `4.80` / `27.2 µs`（`0 B` 堆分配） | `C`：`4.87` / `57.1 µs` · `C++`：`4.90` / `60.6 µs` | `17.5` / `22.8 µs`（`2` 描述符） | — | `4.80 µs`（`H2c`） |
| **H3b** SPI `16×16 B` 原子批量传输（`p50` · 堆分配） | `1.08 ms` · `0 B`（较未合批 `7.36 ms` 快 `6.81×`） | — | `1.07 ms` · `0 B`（C99 变长数组） | `calloc`：`1.08 ms` · `500 KiB` | `1.08 ms` · `0 B` |
| **H4c / H4a** PWM 回读 / 占空比更新（`p50`） | `1.31` / `294 µs`（`0 B`，`4` 描述符） | — | `17.3` / `322 µs`（每次开关文件） | `ofstream`：`332 µs`（`78.1 MiB`*） | `1.25` / `293 µs` |
| **H5a / H5b** 热路径审计与四外设组合拍（`ASan/LSan/UBSan`） | 四驱动热路径均 `0 B` 堆分配 · 组合拍 `978 µs`（`7` 描述符，零泄漏） | `C++` `4` 线：`31.3–46.9 KiB` / 千次 | `GPIO 4` 线：`8` 描述符 | `ofstream`：`7.81 MiB` / 千次 | — |

- **实测边界说明**：
  - `*` `libgpiod v2.3.2` C++ 封装即便传入预分配缓冲，每次 `get_values()` 仍产生堆分配（`1` 万次 `16` 线读取分配 `2 万`次 / `1.22 MiB`，返回向量重载分配 `3 万`次 / `1.83 MiB`）；`std::ofstream` 每次打开写出在 `1` 万次 PWM 更新中分配 `78.1 MiB`（千次 `7.81 MiB`）。`miniAWARCH` 全部四类外设驱动热路径均保持 `0 B` 堆分配，并通过 `ASan + LSan + UBSan` 验证。
  - Jetson Orin Nano Linux `5.15` 下，`pwm-tegra` 驱动的硬件寄存器同步将单次写入底噪限定在约 `293 µs`（`H4a`），预打开描述符消除每次约 `29 µs` 的文件系统开关开销，并在无硬件寄存器等待的 `H4c` 回读路径取得 `13.2×` 提速。单线程串行执行全部四类真实板卡驱动时中位耗时约 `978 µs`（`H5b`），实际工程应通过 `Executor` 将低频 PWM 与多段 SPI 隔离到独立执行组。

在任意 `aarch64` 或 `x86_64` Linux 主机上按 [benchmark/README.md](../benchmark/README.md) 复现全部基准测试（完整分项数据表与方法学边界说明亦收录于该文档）：

```bash
docker build -f benchmark/Dockerfile -t miniawarch-bench:jazzy benchmark/
docker run --rm --ipc=host --net=host --pid=host -v "$PWD:/work" miniawarch-bench:jazzy bash /work/benchmark/run_benchmarks.sh
docker run --rm --ipc=host --net=host --pid=host --cap-add=IPC_LOCK --ulimit memlock=-1:-1 -v "$PWD:/work" miniawarch-bench:jazzy bash /work/benchmark/run_memory_benchmarks.sh --phase all
bash benchmark/run_hal_benchmarks.sh
```

共享内存布局、内核外设接口边界与并发机制详见[通信 IPC 设计](design/comm-ipc.zh_CN.md)与[OSAL 与 HAL 设计](design/osal.zh_CN.md)。

## 路线图

| 范围                                                                                                     | 当前状态 | 主要内容                                                                                                                                                           |
| -------------------------------------------------------------------------------------------------------- | -------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| 系统与硬件抽象层（`miniawarch-al`）                                                                      | 已就绪   | 支持崩溃恢复的共享内存、单调周期定时器、零堆分配事件等待集、实时线程与通用 Linux `uart`、`gpio`、`spi`、`pwm` 驱动。                                               |
| 基础工具层（`miniawarch-utils`）                                                                         | 已就绪   | 无锁队列、零拷贝共享内存池、经校验的实时参数快照（`Param<T>`）、双队列异步日志、防断电原子保存 YAML 1.2、URDF 1.0 解析、硬件加速 CRC 与编译期坐标变换树。                                              |
| 本地共享内存、远程通信与标准消息（`miniawarch-comm-ipc`、`miniawarch-comm-web`、`miniawarch-comm-msgs`） | 已就绪   | 编译期三通道本地发布与订阅、本地请求应答服务、FlatBuffers 特征生成、层级共享黑板、共享内存坐标变换、多传感器同步器、浅层 `zenoh-pico` 远程发布订阅与内置标准消息（`Header`、`Imu`、`Servo`、`Log`、`TransformBatch`）。 |
| 话题桥接与 `examples/`                                                                                   | 阶段一   | 本地到远程零拷贝话题桥接与可运行多进程示例。                                                                                                                                                       |
| `miniawarch-core` 与文档站                                                                               | 阶段二   | 五态生命周期状态机 `Lifecycle`、基础节点 `Node`、多执行组编排器 `Executor` 与自驱动 `RTNode` 已就绪；ReadTheDocs 文档站作为阶段二收尾交付。                                                        |
| ARM64 开发板端到端验证                                                                                   | 阶段三   | 在 SG2002 LicheeRV Nano 与银河派上完成通用 Linux `gpio`、`pwm`、`spi` 与 `uart` 驱动实板硬件时序实测。                                                             |
| 32 位 ARM、RISC-V Linux 与多核间通信                                                                     | 阶段四   | 扩展目标架构支持，提供 Linux 与协处理器实时核之间的异构多核通信链路。                                                                                              |
| 多厂商 SoC 适配伴生仓库（`miniAWARCH-plugins`）                                                          | 伴生规划 | 在核心头文件之外维护芯片厂商 SDK 适配，涵盖瑞芯微 `RK`/`RV` 的 `DMA-BUF` 与 `RGA` 以及算能 `CVI` 组件。                                                            |

详细编号需求与验收标准见[待办清单](zh_CN.todo)（[English](../.todo)）和[产品需求文档](PRD.zh_CN.md)。

## 文档导航

| 文档                                                                                            | 面向读者             | 涵盖范围                                                                                                                           |
| ----------------------------------------------------------------------------------------------- | -------------------- | ---------------------------------------------------------------------------------------------------------------------------------- |
| [开发环境配置](DEV_SETUP.zh_CN.md)（[English](DEV_SETUP.md)）                                   | 新手与集成者         | 工具链安装、本机与 `aarch64` 交叉编译、安装导出与实时运行权限配置。                                                                |
| [设计文档总览](design/README.zh_CN.md)（[English](design/README.md)）                           | 读者与评审者         | 五层架构、完整源码地图、跨层不变式与自动化测试验证矩阵。                                                                           |
| [通信 IPC 设计](design/comm-ipc.zh_CN.md)（[English](design/comm-ipc.md)）                      | 通信层使用者与贡献者 | 设计推演、序列化实测对比、共享内存布局、连续采样、崩溃恢复、本地请求应答服务、层级黑板、共享内存坐标变换与远程 `zenoh-pico` 封装。 |
| [多通道同步器设计](design/comm-synchronizer.zh_CN.md)（[English](design/comm-synchronizer.md)） | 多传感器融合开发者   | 有界时间差与最新时间同步、池槽位余量保留与枢轴通道超时切换。                                                                       |
| [OSAL 与 HAL 设计](design/osal.zh_CN.md)（[English](design/osal.md)）                           | 系统层开发者         | 共享内存、时钟、事件、实时线程与通用 Linux 外设驱动的底层设计与实现。                                                              |
| [基础工具层设计](design/utils.zh_CN.md)（[English](design/utils.md)）                           | 系统层开发者         | 无锁环形队列、共享内存池、实时参数快照（`Param<T>`）、异步日志、YAML 1.2 配置、URDF 1.0 解析、硬件加速 CRC 与编译期坐标变换树。                                    |
| [核心运行时设计](design/core.zh_CN.md)（[English](design/core.md)）                             | 运行时与节点开发者   | Linux 内核调度直觉、五态生命周期状态机、可组合基础节点 `Node`、多执行组编排器 `Executor` 与自驱动 `RTNode`。                                                       |
| [设计文档模板](design/template.zh_CN.md)（[English](design/template.md)）                       | 新功能作者           | 编写和评审新模块设计文档的参考模板。                                                                                               |
| [仓库 Agent Skills](../skills/README.md)                                                        | 贡献者与 AI 工具     | 用于源码导读、模块设计、实时代码审查与双语文档同步的仓库内技能集。                                                                 |
| [产品需求文档](PRD.zh_CN.md)（[English](PRD.md)）                                               | 维护者               | 带编号的实时性、各层功能、构建 CI 要求与发布阶段规划。                                                                             |
| [更新日志](CHANGELOG.zh_CN.md)（[English](../CHANGELOG.md)）                                    | 全体用户             | 按 Keep a Changelog 规范维护的变更记录。                                                                                           |

## 参与贡献

欢迎提交问题反馈、设计讨论和 Pull Request。动手修改前阅读[贡献指南](../CONTRIBUTING.md)，了解代码规范、测试要求和本地 CI 校验命令。如果计划新增核心模块或调整共享内存协议，参照[设计文档模板](design/template.zh_CN.md)整理设计说明。

### 贡献者

<a href="https://github.com/AwakeLion-Robot-Lab/miniAWARCH/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=AwakeLion-Robot-Lab/miniAWARCH" alt="miniAWARCH contributors" />
</a>

## 致谢

`miniAWARCH` 在设计中借鉴了以下开源项目的思路与工程实践：

| 项目                                                                                                    | 开源协议             | 参考内容                                                                                                                                                                         |
| ------------------------------------------------------------------------------------------------------- | -------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger)                             | Apache-2.0           | 日志器架构、多输出端层次设计与测试计时辅助工具。                                                                                                                                 |
| [BehaviorTree.CPP](https://github.com/BehaviorTree/BehaviorTree.CPP)                                    | MIT                  | 带作用域的父子黑板层级键解析与重映射思路。                                                                                                                                       |
| [c-periphery](https://github.com/vsergeev/c-periphery)                                                  | MIT                  | 精简的 Linux 用户态外设接口设计，涵盖 GPIO 字符设备、SPI、PWM sysfs 与串口。                                                                                                     |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                                               | MIT / zlib           | 硬件加速 `CRC-32C` 核心算法与分段 CRC 合并计算。                                                                                                                                 |
| [DPDK](https://github.com/DPDK/dpdk)                                                                    | BSD-3-Clause         | 固定步长内存池、缓存行隔离与零拷贝报文句柄设计。                                                                                                                                 |
| [EasyLogger](https://github.com/armink/EasyLogger)                                                      | MIT                  | 编译期级别裁剪、动态标签与关键字过滤、ANSI 着色、`hexdump` 及按体积轮转日志。                                                                                                    |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)                                         | Apache-2.0 / MIT     | 在 `WaitSet` 中统一复用原生事件与文件描述符的接口设计、共享内存黑板思路，以及模块化演进式设计文档。                                                                              |
| [Eclipse Zenoh-Pico](https://github.com/eclipse-zenoh/zenoh-pico)                                       | EPL-2.0 / Apache-2.0 | 支撑 `miniawarch-comm-web` 远程发布订阅封装的轻量级 C 传输库。                                                                                                                   |
| [Eigen](https://eigen.tuxfamily.org/)                                                                   | MPL-2.0              | 固定维度线性代数、三维几何与 Hamilton 四元数运算。                                                                                                                               |
| [FastTF](https://github.com/qzhhhi/FastTF)                                                              | GPL-3.0-only         | 编译期坐标系标签、单父节点关节特征、最近公共祖先遍历、强类型位姿转换与子树视图思路。                                                                                             |
| [FlatBuffers](https://github.com/google/flatbuffers)                                                    | Apache-2.0           | 跨语言零拷贝线格式、槽内尾对齐原地构造与运行期缓冲区校验。                                                                                                                       |
| [GoogleTest](https://github.com/google/googletest)                                                      | BSD-3-Clause         | 支撑全仓自动化单元测试与多进程验证套件的测试框架。                                                                                                                               |
| [HORUS](https://github.com/softmata/horus)                                                              | Apache-2.0           | 单调相位锁定周期等待、O(1) 跳过超时周期、计时基础件与调度策略解耦、可组合节点生命周期钩子（`init`/`tick`/`enter_safe_state`/`on_error`）、无中心代理进程的本地服务调用模式，以及 Linux 硬件外设分层思路。 |
| [libgpiod](https://git.kernel.org/pub/scm/libs/libgpiod/libgpiod.git/)                                  | LGPL-2.1-or-later    | Linux GPIO 字符设备 v2 uAPI 的引脚申请、运行期重配置与边沿事件处理模式。                                                                                                         |
| [linux-embedded-hal](https://github.com/rust-embedded/linux-embedded-hal)                               | Apache-2.0 / MIT     | Linux 外设驱动边界划分，涵盖字符设备 GPIO、`spidev` 与 sysfs PWM。                                                                                                               |
| [manif](https://github.com/artivis/manif)                                                               | MIT                  | `SE(3)` 与 `SO(3)` 李群组合和刚体作用运算。                                                                                                                                      |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)                                      | BSD-3-Clause         | 在线频率估计、枢轴通道故障切换与低频样本零阶保持同步。                                                                                                                           |
| [RapidYAML](https://github.com/biojppm/rapidyaml)                                                       | MIT                  | 支撑 `utils/yaml_parser` 的高性能 YAML 1.2 解析与写出库。                                                                                                                        |
| [rclcpp](https://github.com/ros2/rclcpp)                                                                | Apache-2.0           | 借出式零拷贝发布、层级话题命名、静态等待集划分、受管生命周期状态语义，以及节点与执行器解耦的运行时模型。                                                                         |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                                                        | Apache-2.0           | 构建期从消息 Schema 自动生成编译期类型特征头文件的流程。                                                                                                                         |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)                              | BSD-3-Clause         | IEEE RTSS 2023 有界时间差最优多通道同步算法的零堆内存分配 C++20 实现。                                                                                                           |
| [TinyXML-2](https://github.com/leethomason/tinyxml2)                                                    | zlib                 | 面向 `utils/urdf_parser` 的轻量级 C++ XML DOM 解析后端。                                                                                                                         |
| [urdfdom](https://github.com/ros/urdfdom) / [urdfdomcpp](https://github.com/BenjaminNavarro/urdfdomcpp) | BSD-3-Clause         | 适配为仅头文件 `utils/urdf_parser` 的 URDF 1.0 数据模型与 TinyXML-2 解析结构。                                                                                                   |

## 开源协议

`miniAWARCH` 采用 [Apache License 2.0](../LICENSE) 协议开源。
