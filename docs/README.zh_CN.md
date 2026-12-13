<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="assets/logo/logo.svg" width="420" />
</picture>

*面向资源受限 Linux 开发板的轻量级 C++20 实时机器人框架*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&label=CI&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/License-Apache%202.0-0078D4?style=flat-square&labelColor=2B2B2B)](../LICENSE)
[![C++20](https://img.shields.io/badge/C%2B%2B-20-005A9E?style=flat-square&labelColor=2B2B2B)](../xmake.lua)
[![Platform](https://img.shields.io/badge/Platform-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&labelColor=2B2B2B)](DEV_SETUP.zh_CN.md)
[![Kernel](https://img.shields.io/badge/Kernel-PREEMPT__RT-D83B01?style=flat-square&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start)
[![Build](https://img.shields.io/badge/Build-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&labelColor=2B2B2B)](../xmake.lua)

[English](../README.md) | 简体中文

</div>

> [!NOTE]
> `miniAWARCH` 当前处于 `0.0.1-alpha` 开发阶段，尚未实现的模块接口仍在持续完善。

## 目标用户与使用场景

`miniAWARCH` 面向嵌入式 C++ 开发者，服务资源受限 Linux 单板计算机上的开发板端多进程零拷贝通信、高频传感器数据处理与执行器闭环控制、外设驱动开发及轻量远程调试场景。

## 核心亮点

- **同一开发板上感知、规划与控制共用一套收发接口**：不超过 64 字节的定长 POD 消息通过内联顺序锁环传输，大载荷定长与变长 POD（`RawVariable<HeaderT>` / `is_raw_variable_v`）在共享内存池原地零拷贝读写，非 POD C++ 结构体经 FlatBuffers（`comm/serializer.hpp`）直接编码入预分配槽位，支持 `rule("miniawarch.flatbuffers")` 构建期自动生成 `.fbs` 通道特征头文件、本机零拷贝视图读取与远程单次编码直接转发。
- **单个驱动或节点崩溃重启自动恢复通信**：发布进程异常退出后重新启动即可自动清理残留共享内存并恢复发送，正在读取旧数据的存活订阅进程继续安全运行。
- **多传感器按时间窗配对与快通道零阶保持同步**：基于统一的 CRTP `BaseSynchronizer` 接口，`SeamSynchronizer` 在纳秒级时间差上限内成组输出多路传感器帧，`LatestTimeSynchronizer` 通过在线速率估计、快通道主轴自动切换与零阶保持上采样按最活跃通道节拍驱动输出。
- **高频控制循环节拍稳定，超时抖动直观可见**：发布、订阅、日志与周期等待高频实时路径全程无锁、无堆内存分配且 `noexcept`，`PeriodicTimer` 按单调时钟准时唤醒并在超时后直接上报抖动与错过周期计数。
- **野外无人值守留住关键故障日志，保存配置防止断电损坏**：`utils/logger` 将 `ERROR` 与 `FATAL` 放入独立队列避免被常规日志淹没，并聚合写入保护板载 SD 卡与 eMMC；`utils/yaml_parser` 热重载先校验再切换生效，保存文件时采用原子替换防止突然断电损坏配置。
- **多台开发板联调清晰隔离，异常与丢帧方便排查**：`<namespace>/<topic>` 层级主题便于区分多台设备数据并衔接阶段一 `zenoh-pico` 远程通道，启动错误直接抛出异常，运行期丢帧与超时经原子计数器随时可查。

## 架构分层与模块边界

框架按自底向上单向依赖划分四个层次。核心库仅包含通用 Linux 抽象，板级私有 SDK 适配与机器人业务逻辑置于外围扩展或下游应用仓库。

```mermaid
flowchart TB
    App["下游应用与板级私有适配"]
    Core["miniawarch-core（Node、RtNode、Executor、Lifecycle）"]
    Comm["miniawarch-comm（共享内存 IPC、miniawarch-comm-msgs、zenoh-pico 桥接）"]
    Utils["miniawarch-utils（无锁队列、MemPool、Seqlock、Logger、YAML、数学工具）"]
    AL["miniawarch-al（OSAL 与通用 Linux HAL）"]

    App --> Core
    App --> Comm
    Core --> Comm
    Core --> Utils
    Core --> AL
    Comm --> Utils
    Comm --> AL
    Utils --> AL
```

| 构建目标               | 类型             | 头文件目录                                            | 职责范围                                                                                                       |
| ---------------------- | ---------------- | ----------------------------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `miniawarch-al`        | 纯头文件         | `include/miniawarch/osal/`、`include/miniawarch/hal/` | POSIX 共享内存、普通线程与实时线程、时钟、事件以及通用 Linux GPIO、PWM、SPI、UART 抽象。                       |
| `miniawarch-utils`     | 纯头文件         | `include/miniawarch/utils/`                           | 内存对齐与 2 的幂工具、无锁 `SpscQueue`、`MpmcQueue`、`Seqlock`、`MemPool`、`PacketBuffer`、CRC 校验、日志、YAML 配置解析与数学工具。 |
| `miniawarch-comm`      | 纯头文件         | `include/miniawarch/comm/`                            | 本地共享内存 `Publisher`、`Subscriber`、线格式约定、FlatBuffers `Serializer`、多通道同步器及规划中的 `zenoh-pico` C++ 远程通道封装。 |
| `miniawarch-comm-msgs` | 纯头文件         | `include/miniawarch/comm/msg/`                        | 内置标准 FlatBuffers `.fbs` 消息模式（`header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`），由 `rule("miniawarch.flatbuffers")` 编译生成 `miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp` 并通过 `xmake install` 导出。 |
| `miniawarch-core`      | 纯头文件         | `include/miniawarch/core/`                            | 节点生命周期、普通节点与实时节点抽象以及执行器调度。                                                           |

## 硬件平台与软件依赖

### 运行环境

| 架构平台                  | 定位                     | 内核说明                                                                               |
| ------------------------- | ------------------------ | -------------------------------------------------------------------------------------- |
| `aarch64`（ARMv8-A）Linux | 嵌入式开发板部署目标     | 兼容标准 Linux 内核；使用 `rt_thread` 执行强实时调度任务时推荐搭配 `PREEMPT_RT` 内核。 |
| `x86_64`（`amd64`）Linux  | 主机开发、单元测试与仿真 | 支持标准 Linux 内核，Windows 主机可通过 WSL2 或 Linux 容器开展开发与交叉编译。         |

### 工具链与第三方依赖

| 类别         | 要求                                                        | 说明                                                                                                        |
| ------------ | ----------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
| 构建工具     | `xmake >= 2.9.8`                                            | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。                                       |
| 编译器       | 支持 `C17`（`gnu17`）与 `C++20`（`gnuxx20`）的 GCC 或 Clang | 交叉编译使用 `aarch64-linux-gnu` 工具链。                                                                   |
| 系统库       | `pthread`、`rt`、`m`、`dl`                                  | 标准 POSIX Linux 运行库。                                                                                   |
| 依赖包仓库   | `awakelion-xmake-repo` 与 `xmake-repo`                      | 固定版本引入 `eigen 5.0.0`、`rapidyaml 0.16.0`、`flatbuffers v25.12.19` 及测试框架 `gtest 1.17.0`。          |
| 模式编译器与特征生成 | `flatc` 与 `tools/fbs_traits_gen.cpp`                       | `flatbuffers v25.12.19` 由 `xmake` 自动下载；`rule("miniawarch.flatbuffers")` 自动调用 `flatc` 并在主机端编译运行 `tools/fbs_traits_gen.cpp`，生成 `*_generated.h` 与 `*_traits.hpp`。 |
| 远程遥测通道 | `zenoh-pico`（必需依赖，阶段一集成）                        | 通过 C++ 类封装并共用本地 IPC 共享内存主题名称与数据路径，向 `rqt` 或 `Foxglove` 等外部工具提供零拷贝访问。 |

## 快速开始

完整的环境安装与交叉编译配置步骤见 [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)。

### amd64（x86_64）Linux

1. 克隆仓库：

   ```bash
   git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
   cd miniAWARCH
   ```
2. 以发布模式配置并编译：

   ```bash
   xmake f -m release
   xmake
   ```
3. 阶段一增加 `examples/` 目录后，编译并运行 `Imu` 两个独立进程共享内存发布与订阅最小示例：

   ```bash
   xmake build miniawarch-example-imu-pub miniawarch-example-imu-sub
   ```

### arm64（aarch64）Linux

- **在 `aarch64` 开发板上本机编译**：

  ```bash
  git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
  cd miniAWARCH
  xmake f -m release
  xmake
  ```
- **在 `x86_64` Linux 主机交叉编译**：

  ```bash
  xmake f -p linux -a arm64 -m release \
      --sdk=/usr \
      --cross=aarch64-linux-gnu- \
      --target_cpu=cortex-a53 \
      --sysroot=/path/to/aarch64-sysroot
  xmake
  ```

  将编译生成的可执行文件复制至目标开发板，在两个终端窗口分别启动发布端与订阅端进程。

### 最小发布与订阅示例片段

以下代码演示 [publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp) 与 [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) 提供的共享内存发布与订阅接口：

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

// 进程 A：通过共享内存发布最新 IMU 数据帧
miniawarch::comm::ipc::Publisher<ImuSample> pub("sensors/imu");
ImuSample tx { 1000, 1, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F };
pub.publish(tx);

// 进程 B：读取最新 IMU 数据帧
miniawarch::comm::ipc::Subscriber<ImuSample> sub("sensors/imu");
ImuSample rx {};
if (sub.subscribe(rx))
{
    // 处理 rx.seq 与传感器数据字段
}
```

当定长 POD 消息超过 64 字节时，`Publisher` 在编译期通过 `layout::getChannelMode<MsgT>()` 切换至零拷贝 `RawPool` 模式：`Publisher::tryLoan()` 申请可写 `MemPool::WriteHandle`，`Publisher::publish(std::move(handle))` 提交发布，订阅端经 `Subscriber::tryBorrow()` 获取指向共享内存的只读 `MemPool::ReadHandle` 视图句柄。变长 POD 消息（使用 `RawVariable<HeaderT>` 或特化 `is_raw_variable_v<MsgT>`）按 `Publisher<MsgT>(topic, capacity, depth)` 构造，原地写入并通过 `publish(std::move(handle), size)` 提交实际有效字节长度。非 POD C++ 对象进入 `SerializedPool` 模式，零堆内存分配地将 FlatBuffers 线字节直接写入预分配槽位，订阅端可调用 `subscribe(out)` 还原 C++ 对象，或通过 `tryBorrow()` 与 `Serializer<MsgT>::tryView(*handle)` 完成校验后的原地零拷贝读取。构建目标挂载 `add_rules("miniawarch.flatbuffers")` 后可自动将 `.fbs` 编译为 `*_generated.h` 与 `*_traits.hpp`（自动生成 `is_raw_variable_v`、`channel_mode_v` 与 `FlatBuffersTableMeta`，使 `FlatBuffersNativeTable` 原生对象可直接用于 `Publisher<FooT>` 与 `Subscriber<FooT>`），自定义 C++ 类型也可在 [serializer.hpp](../include/miniawarch/comm/serializer.hpp) 中特化 `SerializerTraits<MsgT>`。

## 开发与集成规范

### 仓库目录结构

| 路径                               | 用途                                                                                                         |
| ---------------------------------- | ------------------------------------------------------------------------------------------------------------ |
| `include/miniawarch/<layer>/`      | 公共头文件（`osal`、`hal`、`utils`、`comm`、`core`）。                                                       |
| `include/miniawarch/impl/<layer>/` | 与公共头文件配对的模板与内联实现文件。                                                                       |
| `include/miniawarch/comm/msg/`     | 内置标准 FlatBuffers 消息模式（`header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`），由 `miniawarch-comm-msgs` 编译并安装导出。 |
| `tools/`                           | 主机构建期代码生成工具（`fbs_traits_gen.cpp` 解析 FlatBuffers `.bfbs` 模式并生成 `*_traits.hpp`）。            |
| `docs/`                            | 中英文文档与图标资源。                                                                                       |
| `examples/`                        | 可运行示例程序（阶段一建立，通过显式 `xmake` 目标构建）。                                                    |
| `test/`                            | 基于 GoogleTest 的单元测试与并发验证套件（含 `utils.hpp`、`fbs/*.fbs` 与 `*.cpp`，自动注册为 `miniawarch-test-*` 目标）。 |
| `xmake.lua`                        | 模块目标、固定版本依赖与交叉编译配置。                                                                       |

### 构建选项与代码风格

[xmake.lua](../xmake.lua) 提供以下三个命令行构建选项：

| 选项            | 默认值  | 作用                                                                         |
| --------------- | ------- | ---------------------------------------------------------------------------- |
| `--target_cpu`  | `""`    | 在 `arm64`/`aarch64` 架构下指定 `-mcpu=<cpu>`（留空默认 `-march=armv8-a`）。 |
| `--sysroot`     | `""`    | 为编译器、汇编器与链接器传入 `--sysroot=<path>`。                            |
| `--static_link` | `false` | 链接可执行文件时附加 `-static`。                                             |

- 调试模式（`xmake f -m debug`）使用 `-g` 与 `-O0` 编译。
- 内置标准消息、示例与单元测试（`xmake build -g tests` 与 `xmake test -g tests -v`）均通过 `xmake` 目标控制编译。
- 代码排版与注释风格以 [.clang-format](../.clang-format)、[mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) 及 [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp) 为基准。

### 下游项目集成方式

下游工程可通过以下方式集成 `miniAWARCH`：

- **`xmake` 私有包仓库引入**：声明 `awakelion-xmake-repo` 并通过 `add_requires("miniawarch")` 按模块选择链接目标。
- **CMake 工程通过 `xrepo-cmake` 集成**：引入 `xrepo.cmake` 并调用 `xrepo_package("miniawarch")`，直接复用 `awakelion-xmake-repo` 中的包定义及全部传递依赖。
- **通过 `xmake install` 安装导出**：执行 `xmake install -o <prefix>`，由 `rule("miniawarch.install_export")` 与 `miniawarch.flatbuffers` 自动向目标前缀目录安装全部公共头文件、生成的标准消息头文件（`miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp`）、聚合支持组件查找的 `miniAWARCHConfig.cmake`、跨架构 `miniAWARCHConfigVersion.cmake`、带 `cxx_std_20` 与模块依赖的 `*Targets.cmake` 以及 `.pc` 导入文件，供下游 CMake（`find_package`）或 `pkg-config` 工程直接查找链接。

## 项目状态、路线图与贡献指引

### 模块进度（`0.0.1-alpha`）

| 模块                     | 文件                                                                                                     | 当前状态                               |
| ------------------------ | -------------------------------------------------------------------------------------------------------- | -------------------------------------- |
| `osal/shm`               | `shm.hpp`、`shm_impl.hpp`                                                                                | 已实现                                 |
| `osal/time`              | `time.hpp`、`time_impl.hpp`                                                                              | 已实现                                 |
| `utils` 对齐、CRC 与无锁队列 | `align.hpp`、`crc.hpp`、`crc_impl.hpp`、`seqlock.hpp`、`spsc_queue.hpp`、`mpmc_queue.hpp`                      | 已实现                                 |
| `utils/logger`           | `logger.hpp`、`logger_impl.hpp`                                                                          | 已实现                                 |
| `utils/yaml_parser`      | `yaml_parser.hpp`、`yaml_parser_impl.hpp`                                                                | 已实现                                 |
| `utils/mempool` 与 `packet_buffer` | `mempool.hpp`、`packet_buffer.hpp` | 已实现 |
| `comm` 本地 IPC、序列化与同步 | `layout.hpp`、`serializer.hpp`、`base_publisher.hpp`、`base_subscriber.hpp`、`base_synchronizer.hpp`、`publisher.hpp`、`subscriber.hpp`、`seam_synchronizer.hpp`、`latest_time_synchronizer.hpp` | 已实现 |
| `tools/fbs_traits_gen`   | `tools/fbs_traits_gen.cpp`、`xmake.lua` 中的 `rule("miniawarch.flatbuffers")`                             | 已实现                                 |
| `comm/msg` 标准消息与安装导出 | `header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`（`miniawarch-comm-msgs`）、`rule("miniawarch.install_export")` | 已实现                                 |
| `osal` 线程与事件封装    | `event.hpp`、`rt_thread.hpp`                                                                             | 规划中                                 |
| `comm` 远程与实时扩展    | `bridge.hpp`、`zenoh_*.hpp`、`rt_publisher.hpp`、`rt_subscriber.hpp`                                     | 规划中                                 |
| `core` 运行时            | `node.hpp`、`rt_node.hpp`、`executor.hpp`、`lifecycle.hpp`                                               | 规划中                                 |
| `hal` 与数学工具         | `gpio.hpp`、`pwm.hpp`、`spi.hpp`、`uart.hpp`、`eigen.hpp`、`tf.hpp`                                      | 规划中                                 |

### 路线图

1. **阶段一（通信与基础设施完善）**：实现剩余 `osal` 组件（普通线程、`rt_thread` 与 `event`）；完成 `zenoh-pico` C++ 封装、`IpcLogAppender` 及与共享内存同主题零拷贝桥接；增加 `rt_publisher`、`rt_subscriber` 与 `examples/` 最小示例目标。
2. **阶段二（上位机核心框架、数学工具与 ReadTheDocs 文档）**：先完成无外设依赖的上位机框架，实现 `utils/eigen` 与 `utils/tf`（支撑感知与 VIO 通信场景）、`miniawarch-core`（`Node`、`RtNode`、`Executor`、`Lifecycle`）以及基于双原子缓冲的实时参数热更新通道；最后完成 ReadTheDocs 文档站，包含完整 API 参考与简明 Cookbook，重点提供浅显易懂的 `comm` 流水线示例帮助读者掌握核心原理。
3. **阶段三（通用 Linux HAL 与目标开发板验证）**：实现通用 Linux `hal` 外设驱动（GPIO、PWM、SPI、UART），并在 ARM64 Cortex-A 目标开发板上完成完整系统运行验证，包括基于 SG2002 的 LicheeRV Nano 与银河派（Galaxy-Pi）。
4. **阶段四（多架构扩展）**：扩展 32 位 ARM 与 RISC-V Linux 平台支持。

### 开源许可与参与贡献

仓库采用 [Apache License 2.0](../LICENSE) 协议开源。提交缺陷报告、功能建议或 Pull Request 前，请阅读 [贡献指南](../CONTRIBUTING.md)。

## 致谢

`miniAWARCH` 在设计中参考了以下开源项目：

| 项目                                                                        | 开源协议     | 参考内容                                                                                                                                                                                                                                               |
| --------------------------------------------------------------------------- | ------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0   | `utils/logger` 中的 `LogLevel`、`LogEvent`、`BaseAppender`、`ConsoleAppender`、`FileAppender`、`Logger` 与 `LoggerManager` 类层次，以及 `test/utils.hpp` 中的 `TicToc` 与 `Latency` 测试计时工具。                                                   |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib   | 移植 x86_64 AVX-512 + `VPCLMULQDQ` + `SSE4.2` `CRC-32C` 向量与标量融合内核（`v3s1_s3`）及 `xnmodp` GF(2) 移位折叠辅助函数至 `utils/crc`。                                                                                                              |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause | 借鉴 `rte_mempool`、`rte_ring` 与 `rte_mbuf` 设计，在 `utils/mempool`、`utils/packet_buffer` 与 `utils/align` 中实现定长预分配共享内存池（`MemPool`）、内嵌无锁空闲槽位环（`FreeSlotRing`）、64 字节缓存行隔离与带引用计数的零拷贝报文句柄（`PacketBuffer`、`WriteHandle` 与 `ReadHandle`）。 |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT          | `utils/logger` 中的编译期级别裁剪、分标签/子串/关键字过滤、位掩码格式控制、ANSI 级别着色、`hexdump` 及按体积轮转的文件命名方式。                                                                                                                       |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0   | `comm/serializer.hpp` 中用于 `ChannelMode::SerializedPool` 的跨语言零拷贝二进制线格式、基于自定义 `Allocator` 的槽内尾对齐原地构造与运行期 `Verifier` 校验。                                                                                          |
| [google/crc32c](https://github.com/google/crc32c)                           | BSD-3-Clause | 借鉴紧凑的 4 位半字节 GF(2) 跳跃查表布局（`[8][16]`，单表 512 字节）用于 `utils/crc`，降低多路移位表在嵌入式 ARM64 处理器 L1 数据缓存中的占用。                                                                                                       |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0   | `osal/time` 中基于 `CLOCK_MONOTONIC` 与 `TIMER_ABSTIME` 的绝对周期时间网格等待、O(1) 跳过错过周期的计数方式，以及操作系统基础计时接口与上层实时调度策略的职责划分。                                                                                    |
| [Kronuz/crc32c](https://github.com/Kronuz/crc32c)                           | MIT          | 移植纯头文件 C++20 运行期硬件分派架构（函数级 `target` 属性免全局指令集参数）、三路交错 `SSE4.2` 与 `ARMv8` `CRC32` 流水线、编译期 GF(2) 移位运算、`Slicing-by-8` 软件回退与 `constexpr` `combine()` 至 `utils/crc`。                               |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause | `LatestTime` 在线指数移动平均速率估计、超时主轴自动切换与零阶保持多通道同步算法，在 `comm/ipc/latest_time_synchronizer.hpp` 中基于 `BaseSynchronizer` 移植为零堆内存分配的 C++20 实现。                                                              |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0   | `comm` 中的借出式零拷贝发布流程（`tryLoan()` 与 `publish(std::move(handle))`）、层级 `<namespace>/<topic>` 主题命名，以及 `miniawarch-core` 规划的 `Node`/`Executor`/`Lifecycle` 运行时模型。                                                           |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0   | 借鉴构建期特征头文件代码生成机制（`rosidl_generator_traits`），在 `tools/fbs_traits_gen.cpp` 与 `rule("miniawarch.flatbuffers")` 中由 `.bfbs` 二进制模式自动输出编译期 `channel_mode_v`、`is_raw_variable_v` 与 `FlatBuffersTableMeta` 特征。       |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause | IEEE RTSS 2023 有界时间差最优多通道消息同步算法，并在 `comm/ipc/seam_synchronizer.hpp` 中移植优化为零堆内存分配的可变模板参数 C++20 实现。                                                                                                             |
| [zlib-ng](https://github.com/zlib-ng/zlib-ng)                               | zlib         | 移植 x86_64 `PCLMULQDQ` 与 `VPCLMULQDQ` 并行折叠及两阶段 Barrett 规约算法至 `utils/crc`，用于加速 IEEE `CRC-32` 计算。                                                                                                                                  |

## 下一步

- [产品需求文档](PRD.zh_CN.md)
- [分层架构与设计方案](ARCHITECTURE.zh_CN.md)
- [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
