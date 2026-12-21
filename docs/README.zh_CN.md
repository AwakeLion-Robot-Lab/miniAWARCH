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

- [目录](#目录)
- [简介](#简介)
  - [miniAWARCH 是什么](#miniawarch-是什么)
  - [能做什么与不做哪些事](#能做什么与不做哪些事)
  - [适合哪些场景](#适合哪些场景)
- [支持的平台](#支持的平台)
- [快速上手](#快速上手)
  - [编译并运行测试](#编译并运行测试)
  - [跑通第一个零拷贝发布与订阅示例](#跑通第一个零拷贝发布与订阅示例)
  - [集成到你的工程](#集成到你的工程)
- [架构概览](#架构概览)
- [路线图](#路线图)
- [文档导航](#文档导航)
- [参与贡献](#参与贡献)
- [致谢](#致谢)
- [开源协议](#开源协议)

## 简介

### miniAWARCH 是什么

欢迎使用 `miniAWARCH`，一套面向资源受限 Linux 单板计算机的纯头文件 C++20 实时机器人框架。

如果你在同一块 Linux 开发板上把采集、状态估计、闭环控制和现场记录拆成多个独立进程来跑，`miniAWARCH` 可以让它们直接通过 POSIX 共享内存交换数据，无需常驻中心代理进程。高频热路径全程保持无锁、零堆内存分配和 `noexcept`，遇到发布端重启或订阅端异常退出时，也能依靠 Linux OFD 字节锁稳妥恢复。

### 能做什么与不做哪些事

**当前已经能做的事：**

- **按消息形态自动选择三类共享内存通道**：不超过 64 字节的小定长 POD 走 `/dev/shm` 内联顺序锁环；大定长和变长 POD 通过 `tryLoan()` / `tryBorrow()` 共享同一份物理内存页；含动态成员的 FlatBuffers 表直接在槽位末尾原地编码，读取端通过 `tryView()` 原地校验并访问字段。
- **同一主题同时满足最新状态与连续采样**：每个订阅端独立选择 `ReceivePolicy::Latest` 或 `ReceivePolicy::Sequential`，并通过 `ReceiveInfo::missed` 和 `getMissedCount()` 准确统计跳过的提交数。
- **在进程崩溃或重启后恢复通信**：发布端重启后，原订阅端调用 `tryReconnect()` 即可切到新对象，手上未释放的旧 `ReadHandle` 依然可读；订阅端被 `SIGKILL` 强制终止后，发布端调用 `cleanupDeadSubscribers()` 定向释放遗留占位，不影响仍在读取同一帧的其他进程。
- **零堆内存分配的多传感器同步**：`SEAMSynchronizer` 严守纳秒级时间差上限并自动为发布端预留池槽位；`LatestTimeSynchronizer` 在线估计各路频率，触发通道静默时自动切换，并通过 `setMaxAge<I>()` 限制旧样本复用时长。
- **开箱可用的 Linux 实时基础件**：POSIX 共享内存（`osal/shm`）、编译期隔离的单调/墙上时钟与相位锁定 `PeriodicTimer`（`osal/time`）、`eventfd` 与固定容量 `WaitSet`（`osal/event`）、自动回收的实时 `Thread` 与 `CPUSet` 和 `lockProcessMemory()`（`osal/thread`）、无锁队列、双队列异步日志、防断电损坏的 YAML 1.2 配置以及硬件加速 CRC。

**明确不纳入核心框架的事：**

- **不引入中心代理守护进程**：本机 IPC 在进程之间通过 `/dev/shm` 与内核文件锁点对点完成。
- **核心头文件不耦合厂商板级 SDK 与具体业务**：引脚定义、传感器型号、机器人构型和控制算法放在外部板级适配层或下游应用中。
- **不做重型分布式 DDS 中间件**：远程调试和可视化观测由阶段一规划的轻量 `zenoh-pico` 桥接完成，直接复用本机共享内存切片。

### 适合哪些场景

- **高频闭环控制**：把 `osal/thread`、`PeriodicTimer` 和 64 字节内联顺序锁通道组合起来，适合 1 kHz IMU 采集与执行器控制这类对堆内存分配和锁竞争敏感的任务。
- **多进程感知与状态估计**：相机驱动或雷达驱动发布一份图像与点云，感知、VIO 和录包进程并发借用同一物理页，单个进程异常退出时不会拖垮整条链路。
- **内存和算力吃紧的 ARM64 开发板**：控制二进制体积、常驻内存和 `mlockall` 锁定空间，适合在紧凑型嵌入式 Linux 单板机上长期稳定运行。

## 支持的平台

| 平台与工具      | 要求                                                                       | 说明                                                                                                    |
| --------------- | -------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| `aarch64` Linux | 首要嵌入式目标平台                                                         | 标准内核即可运行；使用 `SchedPolicy::Fifo` 或 `SchedPolicy::RR` 调度强实时任务时建议搭配 `PREEMPT_RT`。 |
| `x86_64` Linux  | 主机开发与持续集成                                                         | 已在 Ubuntu 22.04 和 24.04 验证；Windows 主机可通过 WSL2 或 Linux 容器开发与交叉编译。                  |
| 编译器          | 支持 `gnu17` 与 `gnuxx20` 的 GCC 或 Clang                                  | 交叉编译使用 `aarch64-linux-gnu` 工具链。                                                               |
| 构建工具        | `xmake >= 2.9.8`                                                           | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。                                   |
| 系统运行库      | `pthread`、`rt`、`m`、`dl`                                                 | 标准 POSIX Linux 运行库。                                                                               |
| 固定版本依赖    | `eigen 5.0.0`、`rapidyaml 0.16.0`、`flatbuffers v25.12.19`、`gtest 1.17.0` | 由 `xmake` 自动从 `awakelion-xmake-repo` 与 `xmake-repo` 拉取。                                         |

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

把下面的代码保存为仓库根目录下的 `sample.cpp`。拆到两个独立进程运行时，先启动发布端进程，让 `/dev/shm` 下的主题对象先就绪。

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

`ImuSample` 大小为 40 字节（不超过 64 字节），`layout::getChannelMode<ImuSample>()` 会在编译期把它分派到 `ChannelMode::Inline`。较大的定长结构体和变长帧会自动走零拷贝 `RawPool`（`tryLoan()` / `tryBorrow()`），FlatBuffers 原生表对象则自动走 `SerializedPool`。完整多进程示例可参考 [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp) 和 [test_fbs_pubsub.cpp](../test/test_fbs_pubsub.cpp)。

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

箭头从调用方指向被依赖的目标，虚线表示规划中的依赖关系。

```mermaid
flowchart TB
    App["下游应用与板级适配"]
    Core["miniawarch-core（规划中：Node、RtNode、Executor、Lifecycle）"]
    Msgs["miniawarch-comm-msgs（生成的内置标准消息）"]
    Comm["miniawarch-comm（三通道 IPC、同步器；阶段一：zenoh-pico）"]
    Utils["miniawarch-utils（队列、Seqlock、MemPool、PacketBuffer、日志、YAML、CRC）"]
    AL["miniawarch-al（SHM、Time、Event、Thread；规划中：Linux HAL）"]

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

| 构建目标               | 头文件目录                     | 职责范围                                                                                    |
| ---------------------- | ------------------------------ | ------------------------------------------------------------------------------------------- |
| `miniawarch-al`        | `include/miniawarch/osal/`     | POSIX 共享内存、时钟与周期定时器、Linux 事件与 `WaitSet`、实时线程调度封装。                |
| `miniawarch-utils`     | `include/miniawarch/utils/`    | 对齐工具、CRC、无锁队列、顺序锁、`MemPool`、`PacketBuffer`、异步日志与 YAML 1.2 配置。      |
| `miniawarch-comm`      | `include/miniawarch/comm/`     | 协议布局、FlatBuffers 槽内序列化、三通道共享内存发布与订阅、`SEAM` 与 `LatestTime` 同步器。 |
| `miniawarch-comm-msgs` | `include/miniawarch/comm/msg/` | 内置 `.fbs` 模式文件（`Header`、`Imu`、`Servo`、`Log`），编译期生成头文件与编译期特征。     |
| `miniawarch-core`      | `include/miniawarch/core/`     | 规划中的节点生命周期管理、执行器调度与无锁参数更新运行时层。                                |

想跟着完整的设计推演了解每一层的内存布局、并发语义和协议演进？直接查看[设计文档总览](design/README.zh_CN.md)。

## 路线图

| 模块                                                                                            | 当前状态 | 主要内容                                                                                                             |
| ----------------------------------------------------------------------------------------------- | -------- | -------------------------------------------------------------------------------------------------------------------- |
| `osal/shm`、`osal/time`、`osal/event`、`osal/thread`                                            | 已就绪   | 带 OFD 锁的共享内存、饱和时钟、`eventfd` 与 `WaitSet`、自动回收的实时 `Thread` 与 `CPUSet`。                         |
| `utils`（`align`、`crc`、队列、`seqlock`、`mempool`、`packet_buffer`、`logger`、`yaml_parser`） | 已就绪   | 无锁基础件、v3 内存池与 v4 报文缓冲、双队列异步日志、防断电原子保存 YAML 1.2、硬件加速 CRC。                         |
| `comm` 本地 IPC、FlatBuffers 特征生成、同步器、`comm/msg`                                       | 已就绪   | 三通道发布与订阅（`TopicHeader` v4）、`fbs_traits_gen`、`SEAMSynchronizer`、`LatestTimeSynchronizer`、内置标准消息。 |
| `comm/web`（`zenoh-pico` 桥接、`IpcLogAppender`）、`rt_publisher`/`rt_subscriber`、`examples/`  | 阶段一   | 面向 Foxglove、PlotJuggler、`rqt` 的零拷贝远程观测，以及可运行的多进程最小示例。                                     |
| `utils/eigen`、`utils/tf`、`miniawarch-core`、ReadTheDocs                                       | 阶段二   | 支撑感知与 VIO 的上位机框架、节点生命周期与执行器、双原子缓冲参数通道、API 参考与 Cookbook。                         |
| 通用 Linux `hal`（`gpio`、`pwm`、`spi`、`uart`）与 ARM64 开发板验证                             | 阶段三   | 通用 Linux 外设驱动，在基于 SG2002 的 LicheeRV Nano 与银河派上完成实测验证。                                         |
| 32 位 ARM 与 RISC-V Linux                                                                       | 阶段四   | 扩展工具链与多架构运行时支持。                                                                                       |

详细里程碑与验收标准见 [.todo](../.todo) 和[产品需求文档](PRD.zh_CN.md)。

## 文档导航

| 文档                                                                                            | 面向读者             | 内容说明                                                                                       |
| ----------------------------------------------------------------------------------------------- | -------------------- | ---------------------------------------------------------------------------------------------- |
| [开发环境配置](DEV_SETUP.zh_CN.md)（[English](DEV_SETUP.md)）                                   | 新手与集成者         | 工具链安装、本机与 `aarch64` 交叉编译、`xmake install`、`PREEMPT_RT` 权限与 `pre-commit`。     |
| [设计文档总览](design/README.zh_CN.md)（[English](design/README.md)）                           | 读者与评审者         | 五层依赖图、全仓源码地图、跨层硬不变式、验证矩阵与各专题设计入口。                             |
| [通信 IPC 设计](design/comm-ipc.zh_CN.md)（[English](design/comm-ipc.md)）                      | 通信层使用者与贡献者 | 完整设计思考（一至三）、序列化实测对比、共享内存布局、连续采样与崩溃恢复。                     |
| [多通道同步器设计](design/comm-synchronizer.zh_CN.md)（[English](design/comm-synchronizer.md)） | 多传感器融合开发者   | `BaseSynchronizer`、`SEAMSynchronizer`、`LatestTimeSynchronizer`、池槽位余量与周期域超时切换。 |
| [OSAL 设计](design/osal.zh_CN.md)（[English](design/osal.md)）                                  | 系统层开发者         | `shm`、`time`、`event`、`thread` 的设计推演、接口与实现说明。                                  |
| [基础工具层设计](design/utils.zh_CN.md)（[English](design/utils.md)）                           | 系统层开发者         | 无锁环形队列、`MemPool`、`Logger`、`YamlConfig` 与 `Crc` 的设计推演与实现说明。                |
| [设计文档模板](design/template.zh_CN.md)（[English](design/template.md)）                       | 新功能作者           | 编写和评审新模块设计文档的参考模板。                                                           |
| [产品需求文档](PRD.zh_CN.md)（[English](PRD.md)）                                               | 维护者               | 带编号的实时性、各层功能、构建 CI 要求以及发布阶段规划。                                       |
| [更新日志](../CHANGELOG.md)                                                                     | 全体用户             | 按 Keep a Changelog 规范维护的变更记录。                                                       |

## 参与贡献

欢迎提交问题反馈、设计讨论和 Pull Request。动手修改前请先阅读[贡献指南](../CONTRIBUTING.md)，了解代码规范、测试要求和本地 CI 校验命令。如果计划新增核心模块或调整共享内存协议，请先参照[设计文档模板](design/template.zh_CN.md)整理设计说明。

## 致谢

`miniAWARCH` 在设计中借鉴了以下开源项目的思路与工程实践：

| 项目                                                                        | 开源协议         | 参考内容                                                                                                                                  |
| --------------------------------------------------------------------------- | ---------------- | ----------------------------------------------------------------------------------------------------------------------------------------- |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0       | `utils/logger` 中的 `LogLevel`、`LogEvent`、各输出端、`Logger` 与 `LoggerManager` 类层次，以及 `test/utils.hpp` 计时工具。                |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib       | 移植 x86_64 AVX-512 + `VPCLMULQDQ` + `SSE4.2` `CRC-32C` 向量与标量融合内核及 `xnmodp` GF(2) 移位折叠函数至 `utils/crc`。                  |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause     | 固定步长内存池、缓存行隔离和零拷贝报文句柄参考了 `rte_mempool`、`rte_ring` 与 `rte_mbuf`。                                                |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT              | 编译期级别裁剪、分标签与关键字过滤、位掩码格式控制、ANSI 着色、`hexdump` 及按体积轮转日志命名。                                           |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)             | Apache-2.0 / MIT | 将原生事件通知与原始文件描述符统一纳入 `WaitSet` 多路复用的接口设计，以及模块化演进式设计文档体系。                                       |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0       | 跨语言零拷贝线格式、基于自定义 `Allocator` 的槽内尾对齐原地构造与运行期 `Verifier` 校验。                                                 |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0       | 基于 `CLOCK_MONOTONIC` 的绝对周期网格等待、O(1) 跳过超时周期及底层计时与上层调度策略分离。                                                |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause     | `LatestTimeSynchronizer` 中的在线 EMA 频率估计、触发通道选择与低频样本零阶保持复用。                                                      |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0       | 借出式零拷贝发布（`tryLoan()` / `publish()`）、层级主题命名、静态 `WaitSet` 职责划分及规划中的 `Node`/`Executor`/`Lifecycle` 运行时模型。 |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0       | 构建期从模式定义自动生成特征头文件的机制（`tools/fbs_traits_gen.cpp`）。                                                                  |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause     | IEEE RTSS 2023 有界时间差最优多通道同步算法，移植为零堆内存分配的可变模板参数 C++20 实现。                                                |

## 开源协议

`miniAWARCH` 采用 [Apache License 2.0](../LICENSE) 协议开源。
