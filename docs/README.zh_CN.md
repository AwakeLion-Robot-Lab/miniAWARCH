<div align="center">

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="assets/logo/logo-dark.svg" />
  <source media="(prefers-color-scheme: light)" srcset="assets/logo/logo.svg" />
  <img alt="miniAWARCH logo" src="assets/logo/logo.svg" width="420" />
</picture>

*面向资源受限 Linux 开发板的轻量级 C++20 实时机器人框架*

[![CI](https://img.shields.io/github/actions/workflow/status/AwakeLion-Robot-Lab/miniAWARCH/ci.yml?branch=main&style=flat-square&logo=githubactions&logoColor=white&label=&labelColor=2B2B2B)](https://github.com/AwakeLion-Robot-Lab/miniAWARCH/actions/workflows/ci.yml)
[![License](https://img.shields.io/badge/-Apache%202.0-0078D4?style=flat-square&logo=apache&logoColor=white&labelColor=2B2B2B)](../LICENSE)
[![C++20](https://img.shields.io/badge/-C%2B%2B20-005A9E?style=flat-square&logo=cplusplus&logoColor=white&labelColor=2B2B2B)](../xmake.lua)
[![Platform](https://img.shields.io/badge/-aarch64%20%7C%20x86__64%20Linux-107C10?style=flat-square&logo=linux&logoColor=white&labelColor=2B2B2B)](DEV_SETUP.zh_CN.md)
[![Kernel](https://img.shields.io/badge/-PREEMPT__RT-D83B01?style=flat-square&logo=linuxfoundation&logoColor=white&labelColor=2B2B2B)](https://wiki.linuxfoundation.org/realtime/start)
[![Build](https://img.shields.io/badge/-xmake%20%3E%3D%202.9.8-0078D4?style=flat-square&logo=data%3Aimage%2Fsvg%2Bxml%3Bbase64%2CPHN2ZyB4bWxucz0iaHR0cDovL3d3dy53My5vcmcvMjAwMC9zdmciIHZpZXdCb3g9IjAgMCA2NCA2NCI%2BPGRlZnM%2BPGNsaXBQYXRoIGlkPSJjIj48Y2lyY2xlIGN4PSIzMiIgY3k9IjMyIiByPSIyNCIvPjwvY2xpcFBhdGg%2BPC9kZWZzPjxjaXJjbGUgY3g9IjMyIiBjeT0iMzIiIHI9IjI5IiBmaWxsPSJub25lIiBzdHJva2U9IiNmZmYiIHN0cm9rZS13aWR0aD0iNSIvPjxnIGNsaXAtcGF0aD0idXJsKCNjKSI%2BPHBvbHlnb24gcG9pbnRzPSIwLDY0IDY0LDY0IDY0LDU1IDQsMTggMCwxOCIgZmlsbD0iI2ZmZiIgZmlsbC1vcGFjaXR5PSIuNTUiLz48cG9seWdvbiBwb2ludHM9IjY0LDkgNjQsNjQgMCw2NCAwLDQ1IDYwLDgiIGZpbGw9IiNmZmYiIGZpbGwtb3BhY2l0eT0iLjg1Ii8%2BPC9nPjwvc3ZnPg%3D%3D&labelColor=2B2B2B)](../xmake.lua)

[English](../README.md) | 简体中文

</div>

> [!NOTE]
> `miniAWARCH` 当前处于 `0.0.1-alpha` 开发阶段，尚未实现的模块接口仍在持续完善。

## 目标用户与使用场景

同一块 Linux 开发板上，状态估计程序要逐个读取传感器样本来计算积分，监控程序可能每秒只刷新 50 次画面。用 `miniAWARCH` 发布一次采样数据，两个 C++ 进程就能订阅同一主题，按各自的进度读取。

`miniAWARCH` 面向在资源受限的 Linux 单板计算机上开发机器人应用的嵌入式 C++ 开发者。典型应用包括多进程图像处理、状态估计、执行器闭环控制、外设驱动集成和远程调试。

## 功能特点

- **读取采样数据**。每个主题（如 `sensors/imu`）允许一个发布端和多个订阅端。订阅端默认读取最新消息。需要连续采样时，选择 `ReceivePolicy::Sequential`，每次读取后检查 `ReceiveInfo::missed`。
- **共享图像帧**。小型定长 POD 消息通过 `/dev/shm` 内联环按值传递。大帧和变长数据可以用 `tryLoan()` 直接写入内存池槽位，订阅端通过 `tryBorrow()` 读取同一份数据。FlatBuffers 表在槽位内编码，读取者可以原地校验和访问表中的字段。
- **从进程异常退出中恢复**。驱动重启后，原订阅端通过 `tryReconnect()` 接收新帧，先前借用的帧在句柄释放前仍可读取。订阅进程异常退出后，发布端通过 `cleanupDeadSubscribers()` 清理遗留引用。
- **组合多路输入**。两个同步器共用 `BaseSynchronizer`。`SEAMSynchronizer` 按纳秒级时间差上限给图像配对，并限制等待配对的句柄数量。`LatestTimeSynchronizer` 跟踪各路频率，触发通道超时后重新选择，低频样本在指定年龄内可以重复使用。
- **测量控制周期并等待事件**。`PeriodicTimer` 按单调时钟计算每次唤醒的目标时间，通过 `TickInfo::jitter()` 和 `missed_ticks` 检查唤醒偏差与错过周期数。`Event` 封装 Linux `eventfd` 提供合并计数与信号量唤醒，`WaitSet` 按单调时钟截止时刻同时等待多个事件与文件描述符。
- **记录现场数据**。日志模块为 `ERROR` 和 `FATAL` 事件保留独立队列，批量写入 SD 卡或 eMMC。YAML 配置模块先校验新配置再应用，保存时同步文件和父目录，并原子替换文件。
- **区分设备和故障来源**。用 `<namespace>/<topic>` 区分多台设备的同名主题。初始化时检查类型和协议，运行期间分别查看发布丢弃、订阅遗漏和定时器超时。规划中的 `zenoh-pico` 桥接会复用主题名和已编码的数据，供主机远程调试。

## 架构分层与模块边界

箭头从调用方指向它依赖的模块，虚线表示规划中的依赖。通用接口放在 `include/miniawarch/`，板级适配层负责调用厂商 SDK 和配置引脚，应用程序负责制定控制策略。

```mermaid
flowchart TB
    App["下游应用与板级适配"]
    Core["miniawarch-core（规划中：Node、RtNode、Executor、Lifecycle）"]
    Msgs["miniawarch-comm-msgs（生成的消息类型）"]
    Comm["miniawarch-comm（共享内存 IPC、同步器；规划中：zenoh-pico 桥接）"]
    Utils["miniawarch-utils（无锁队列、MemPool、Seqlock、日志、YAML；规划中：数学工具）"]
    AL["miniawarch-al（共享内存、时钟、事件；规划中：线程、Linux HAL）"]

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

| 构建目标               | 类型             | 头文件目录                                            | 职责范围                                                                                                       |
| ---------------------- | ---------------- | ----------------------------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `miniawarch-al` | 纯头文件 | `include/miniawarch/osal/` | POSIX 共享内存、时钟、周期定时器与 Linux 事件等待。 |
| `miniawarch-utils` | 纯头文件 | `include/miniawarch/utils/` | 内存对齐、队列、`Seqlock`、`MemPool`、`PacketBuffer`、CRC 校验、日志和 YAML 配置。 |
| `miniawarch-comm` | 纯头文件 | `include/miniawarch/comm/` | 共享内存布局、发布与订阅、FlatBuffers 序列化和多通道同步。 |
| `miniawarch-comm-msgs` | 纯头文件         | `include/miniawarch/comm/msg/`                        | 内置标准 FlatBuffers `.fbs` 消息模式（`header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`），由 `rule("miniawarch.flatbuffers")` 编译生成 `miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp` 并通过 `xmake install` 导出。 |
| `miniawarch-core` | 预留目标 | `include/miniawarch/core/` | 规划中的节点生命周期管理和执行器调度。 |

## 硬件平台与软件依赖

### 运行环境

| 架构平台                  | 定位                     | 内核说明                                                                               |
| ------------------------- | ------------------------ | -------------------------------------------------------------------------------------- |
| `aarch64`（ARMv8-A）Linux | 嵌入式开发板部署 | 标准内核支持本机通信。评估 `PREEMPT_RT` 时，请在目标开发板上按实际负载测量调度抖动。 |
| `x86_64`（`amd64`）Linux  | 主机开发、单元测试与仿真 | 支持标准 Linux 内核，Windows 主机可通过 WSL2 或 Linux 容器开展开发与交叉编译。         |

### 工具链与第三方依赖

| 类别         | 要求                                                        | 说明                                                                                                        |
| ------------ | ----------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------- |
| 构建工具     | `xmake >= 2.9.8`                                            | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。                                       |
| 编译器       | 支持 `C17`（`gnu17`）与 `C++20`（`gnuxx20`）的 GCC 或 Clang | 交叉编译使用 `aarch64-linux-gnu` 工具链。                                                                   |
| 系统库       | `pthread`、`rt`、`m`、`dl`                                  | 标准 POSIX Linux 运行库。                                                                                   |
| 依赖包仓库   | `awakelion-xmake-repo` 与 `xmake-repo`                      | 固定版本引入 `eigen 5.0.0`、`rapidyaml 0.16.0`、`flatbuffers v25.12.19` 及测试框架 `gtest 1.17.0`。          |
| 模式编译器与特征生成 | `flatc` 与 `tools/fbs_traits_gen.cpp`                       | `flatbuffers v25.12.19` 由 `xmake` 自动下载；`rule("miniawarch.flatbuffers")` 自动调用 `flatc` 并在主机端编译运行 `tools/fbs_traits_gen.cpp`，生成 `*_generated.h` 与 `*_traits.hpp`。 |
| 远程遥测通道 | `zenoh-pico`（阶段一桥接所需） | 桥接进程将通过 C++ 接口借用本机消息，向 Foxglove、PlotJuggler、`rqt` 和 `awakelion-viewer` 等工具转发有效数据。 |

## 快速开始

### 在 amd64（x86_64）Linux 上编译和测试

在 `x86_64` 或 `aarch64` Linux 上[安装开发工具](DEV_SETUP.zh_CN.md)，确认当前用户可以写入 `/dev/shm`。在主机上为开发板编译时，请按[开发环境指南](DEV_SETUP.zh_CN.md)中的交叉编译步骤操作。

```bash
git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
cd miniAWARCH
xmake f -m release -y
xmake
xmake build -g tests
xmake test -g tests -v
```

[test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp) 演示了进程间通信，[test_fbs_pubsub.cpp](../test/test_fbs_pubsub.cpp) 演示了如何使用生成的消息类型。

### 在 arm64（aarch64）Linux 上运行

在开发板上直接编译时，使用本机工具链：

```bash
git clone https://github.com/AwakeLion-Robot-Lab/miniAWARCH.git
cd miniAWARCH
xmake f -m release -y
xmake
xmake build -g tests
xmake test -g tests -v
```

在 `x86_64` 主机上交叉编译时，进入仓库目录，将 CPU 型号和 `sysroot` 路径设为开发板的实际值：

```bash
xmake f -p linux -a arm64 -m release \
    --sdk=/usr \
    --cross=aarch64-linux-gnu- \
    --target_cpu=cortex-a53 \
    --sysroot=/path/to/aarch64-sysroot
xmake
xmake build -g tests
```

将测试程序和运行时依赖复制到开发板后执行。阶段一计划在 `examples/` 中提供 `miniawarch-example-imu-pub` 和 `miniawarch-example-imu-sub` 两个目标，分别在两个终端启动发布与订阅进程。

### 发布并读取一个 IMU 样本

以下程序使用 [Publisher](../include/miniawarch/comm/ipc/publisher.hpp) 和 [Subscriber](../include/miniawarch/comm/ipc/subscriber.hpp) 在同一进程里收发一个六轴样本。将程序保存到仓库根目录的 `sample.cpp`。拆分到两个进程时，先启动发布端，让订阅端能打开 `sensors/imu`。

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

将 `FLATBUFFERS_INCLUDE` 设为 FlatBuffers `v25.12.19` 中包含 `flatbuffers/flatbuffers.h` 的目录。返回 `0` 表示样本和接收信息均符合预期，`1` 表示发布失败，`2` 表示未收到样本或字段不符，`3` 表示发布序号或遗漏数量不符。示例中应用填写的 `seq` 是 1，通信层记录的第一条 `sequence` 是 0。

```bash
g++ -std=c++20 -Iinclude -I"$FLATBUFFERS_INCLUDE" sample.cpp -pthread -lrt -o sample
./sample
```

### 选择消息类型

- **定长数据**。满足 `RawPodMessageCpt` 且不超过 64 字节的消息通过 `Inline` 按值复制。较大的定长消息使用 `RawPool`。需要零拷贝时，调用 `tryLoan()` 申请槽位，写入后通过 `publish(std::move(handle))` 提交，订阅端调用 `tryBorrow()` 读取。
- **变长数据**。使用 `RawVariable<HeaderT>` 或 `is_raw_variable_v` 标记消息类型。构造发布端时传入 `(topic, capacity, depth)`，调用 `publish(std::move(handle), size)` 提交实际写入的字节数。
- **FlatBuffers 表**。使用生成的 C++ 对象类型，如 `LogT`。借用槽位后，调用 `Serializer<MsgT>::tryView(*handle)` 获取通过校验的视图。读取视图期间请保留句柄。`subscribe(out)` 还原对象时可能为字符串和数组分配内存。自定义类型的 `SerializerTraits` 见 [serializer.hpp](../include/miniawarch/comm/serializer.hpp)。

`layout::getChannelMode<MsgT>()` 在编译期决定通道。`RawPool` 用 `MemPool::WriteHandle` 和 `MemPool::ReadHandle` 分别表示可写槽位和只读切片。`SerializedPool` 通过 `FixedSlotAllocator` 从预分配槽位末尾向前构造 FlatBuffers 数据。

为构建目标添加 `add_rules("miniawarch.flatbuffers")` 并指定 `.fbs` 文件后，主机上的 `flatc` 生成 `*_generated.h` 与 `.bfbs`。[fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) 读取 `.bfbs`，将 `is_raw_variable_v`、`channel_mode_v` 和 `FlatBuffersTableMeta` 写入 `*_traits.hpp`。符合 `FlatBuffersNativeTableCpt` 的原生对象可直接用于 `Publisher<FooT>` 和 `Subscriber<FooT>`。生成规则会检查根表标识、嵌套类型的对齐要求和 `(raw_variable)` 标注。

### 进程退出后如何恢复通信

应用在周期收发之外安排维护操作，并决定检查间隔。

- 通信中断后，在订阅线程中调用 `sub.tryReconnect()`。返回 `ReconnectStatus::Reconnected` 时，原订阅端可以读取新发布端的消息。此前借用的帧仍然保留原映射。
- 使用内存池的主题可以调用 `pub.cleanupDeadSubscribers()`，清除已终止订阅进程遗留的引用。返回结果分别记录清理的登记项、清除的引用和恢复可用的槽位数量。

发布端暂时不可用、消息类型不兼容和文件描述符继承的处理方法见[进程退出后的通信恢复](ARCHITECTURE.zh_CN.md#进程退出后的通信恢复)。

## 开发与集成规范

### 仓库目录结构

| 路径                               | 用途                                                                                                         |
| ---------------------------------- | ------------------------------------------------------------------------------------------------------------ |
| `include/miniawarch/<layer>/`      | 公共头文件（`osal`、`hal`、`utils`、`comm`、`core`）。                                                       |
| `include/miniawarch/impl/<layer>/` | 与公共头文件配对的模板与内联实现文件。                                                                       |
| `include/miniawarch/comm/msg/`     | 内置标准 FlatBuffers 消息模式（`header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`），由 `miniawarch-comm-msgs` 编译并安装导出。 |
| `tools/`                           | 主机构建期代码生成工具（`fbs_traits_gen.cpp` 解析 FlatBuffers `.bfbs` 模式并生成 `*_traits.hpp`）。            |
| `docs/`                            | 中英文文档与图标资源。                                                                                       |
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
- `miniawarch-comm-msgs` 负责生成标准消息，`tests` 分组包含全部 GoogleTest 测试目标。
- 代码排版与注释风格以 [.clang-format](../.clang-format)、[mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) 及 [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp) 为基准。

### 下游项目集成方式

- **xmake**。声明 `awakelion-xmake-repo`，调用 `add_requires("miniawarch")`，然后链接项目需要的模块。
- **配合 `xrepo-cmake` 使用 CMake**。引入 `xrepo.cmake`，调用 `xrepo_package("miniawarch")` 获取软件包及其依赖。
- **安装到本地目录**。执行 `xmake install -o <prefix>`。`miniawarch.install_export` 和 `miniawarch.flatbuffers` 安装公共头文件、`miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp`。CMake 的 `find_package` 通过 `miniAWARCHConfig.cmake` 查找组件，通过 `miniAWARCHConfigVersion.cmake` 校验版本。各模块的 `*Targets.cmake` 声明 `cxx_std_20` 和模块依赖。使用 `pkg-config` 的工程可以读取 `.pc` 文件。多架构目录见[安装说明](DEV_SETUP.zh_CN.md#安装当前构建目标)。

## 项目状态、路线图与贡献指引

### 模块进度（`0.0.1-alpha`）

| 模块                     | 文件                                                                                                     | 当前状态                               |
| ------------------------ | -------------------------------------------------------------------------------------------------------- | -------------------------------------- |
| `osal/shm`               | `shm.hpp`、`shm_impl.hpp`                                                                                | 已实现                                 |
| `osal/time`              | `time.hpp`、`time_impl.hpp`                                                                              | 已实现                                 |
| `osal/event`             | `event.hpp`、`event_impl.hpp`                                                                            | 已实现                                 |
| `utils` 对齐、CRC 与无锁队列 | `align.hpp`、`crc.hpp`、`crc_impl.hpp`、`seqlock.hpp`、`spsc_queue.hpp`、`mpmc_queue.hpp`                      | 已实现                                 |
| `utils/logger`           | `logger.hpp`、`logger_impl.hpp`                                                                          | 已实现                                 |
| `utils/yaml_parser`      | `yaml_parser.hpp`、`yaml_parser_impl.hpp`                                                                | 已实现                                 |
| `utils/mempool` 与 `packet_buffer` | `mempool.hpp`、`packet_buffer.hpp` | 已实现 |
| `comm` 本地 IPC、序列化与同步 | `layout.hpp`、`serializer.hpp`、`base_publisher.hpp`、`base_subscriber.hpp`、`base_synchronizer.hpp`、`publisher.hpp`、`subscriber.hpp`、`seam_synchronizer.hpp`、`latest_time_synchronizer.hpp` | 已实现 |
| `tools/fbs_traits_gen`   | `tools/fbs_traits_gen.cpp`、`xmake.lua` 中的 `rule("miniawarch.flatbuffers")`                             | 已实现                                 |
| `comm/msg` 标准消息与安装导出 | `header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`（`miniawarch-comm-msgs`）、`rule("miniawarch.install_export")` | 已实现                                 |
| `osal/rt_thread`         | `rt_thread.hpp`                                                                                          | 规划中                                 |
| `comm` 远程与实时扩展    | `bridge.hpp`、`zenoh_*.hpp`、`rt_publisher.hpp`、`rt_subscriber.hpp`                                     | 规划中                                 |
| `core` 运行时            | `node.hpp`、`rt_node.hpp`、`executor.hpp`、`lifecycle.hpp`                                               | 规划中                                 |
| `hal` 与数学工具         | `gpio.hpp`、`pwm.hpp`、`spi.hpp`、`uart.hpp`、`eigen.hpp`、`tf.hpp`                                      | 规划中                                 |

### 路线图

1. **阶段一（通信与基础设施完善）**：实现剩余 `osal` 线程封装（普通线程与 `rt_thread`）；完成 `zenoh-pico` C++ 封装、`IpcLogAppender` 及与共享内存同主题零拷贝桥接；增加 `rt_publisher`、`rt_subscriber` 与 `examples/` 最小示例目标。
2. **阶段二（上位机核心框架、数学工具与 ReadTheDocs 文档）**：先完成无外设依赖的上位机框架，实现 `utils/eigen` 与 `utils/tf`（支撑感知与 VIO 通信场景）、`miniawarch-core`（`Node`、`RtNode`、`Executor`、`Lifecycle`）以及基于双原子缓冲的实时参数热更新通道；最后完成 ReadTheDocs 文档站，包含完整 API 参考与简明 Cookbook，重点提供浅显易懂的 `comm` 流水线示例帮助读者掌握核心原理。
3. **阶段三（通用 Linux HAL 与目标开发板验证）**：实现通用 Linux `hal` 外设驱动（GPIO、PWM、SPI、UART），并在 ARM64 Cortex-A 目标开发板上完成完整系统运行验证，包括基于 SG2002 的 LicheeRV Nano 与银河派（Galaxy-Pi）。
4. **阶段四（多架构扩展）**：扩展 32 位 ARM 与 RISC-V Linux 平台支持。

### 开源许可与参与贡献

仓库采用 [Apache License 2.0](../LICENSE) 协议开源。提交缺陷报告、功能建议或 Pull Request 前，请阅读 [贡献指南](../CONTRIBUTING.md)。

## 致谢

`miniAWARCH` 在设计中参考了以下开源项目：

| 项目                                                                        | 开源协议         | 参考内容                                                                                                                                                                                                                                               |
| --------------------------------------------------------------------------- | ---------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger) | Apache-2.0       | `utils/logger` 中的 `LogLevel`、`LogEvent`、`BaseAppender`、`ConsoleAppender`、`FileAppender`、`Logger` 与 `LoggerManager` 类层次，以及 `test/utils.hpp` 中的 `TicToc` 与 `Latency` 测试计时工具。                                                   |
| [corsix/fast-crc32](https://github.com/corsix/fast-crc32)                   | MIT / zlib       | 移植 x86_64 AVX-512 + `VPCLMULQDQ` + `SSE4.2` `CRC-32C` 向量与标量融合内核（`v3s1_s3`）及 `xnmodp` GF(2) 移位折叠辅助函数至 `utils/crc`。                                                                                                              |
| [DPDK](https://github.com/DPDK/dpdk)                                        | BSD-3-Clause     | 内存池的固定步长槽位、缓存行隔离和零拷贝报文句柄借鉴了 `rte_mempool`、`rte_ring` 与 `rte_mbuf` 的设计。                                                                                                                                               |
| [EasyLogger](https://github.com/armink/EasyLogger)                          | MIT              | `utils/logger` 中的编译期级别裁剪、分标签/子串/关键字过滤、位掩码格式控制、ANSI 级别着色、`hexdump` 及按体积轮转的文件命名方式。                                                                                                                       |
| [Eclipse iceoryx2](https://github.com/eclipse-iceoryx/iceoryx2)             | Apache-2.0 / MIT | `osal/event` 借鉴了将原生事件通知与原始操作系统文件描述符统一纳入 `WaitSet` 多路复用的接口设计。                                                                                                                                                       |
| [FlatBuffers](https://github.com/google/flatbuffers)                        | Apache-2.0       | `comm/serializer.hpp` 中用于 `ChannelMode::SerializedPool` 的跨语言零拷贝二进制线格式、基于自定义 `Allocator` 的槽内尾对齐原地构造与运行期 `Verifier` 校验。                                                                                          |
| [HORUS](https://github.com/softmata/horus)                                  | Apache-2.0       | `osal/time` 中基于 `CLOCK_MONOTONIC` 与 `TIMER_ABSTIME` 的绝对周期时间网格等待、O(1) 跳过错过周期的计数方式，以及操作系统基础计时接口与上层实时调度策略的职责划分。                                                                                    |
| [message_filters (ROS 2)](https://github.com/ros2/message_filters)          | BSD-3-Clause     | `LatestTimeSynchronizer` 借鉴了 `LatestTime` 的频率估计方法、触发通道选择规则和低频样本复用方式。                                                                                                                                                      |
| [rclcpp](https://github.com/ros2/rclcpp)                                    | Apache-2.0       | `comm` 中的借出式零拷贝发布流程（`tryLoan()` 与 `publish(std::move(handle))`）、层级 `<namespace>/<topic>` 主题命名，`osal/event` 中借鉴静态容量 `WaitSet`、`GuardCondition` 职责分离与 `waitUntil()` 语义，以及 `miniawarch-core` 规划的 `Node`/`Executor`/`Lifecycle` 运行时模型。 |
| [rosidl (ROS 2)](https://github.com/ros2/rosidl)                            | Apache-2.0       | 借鉴构建期特征头文件代码生成机制（`rosidl_generator_traits`），在 `tools/fbs_traits_gen.cpp` 与 `rule("miniawarch.flatbuffers")` 中由 `.bfbs` 二进制模式自动输出编译期 `channel_mode_v`、`is_raw_variable_v` 与 `FlatBuffersTableMeta` 特征。       |
| [SEAM Synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer)  | BSD-3-Clause     | IEEE RTSS 2023 有界时间差最优多通道消息同步算法，并在 `comm/ipc/seam_synchronizer.hpp` 中移植优化为零堆内存分配的可变模板参数 C++20 实现。                                                                                                             |

## 下一步

- [产品需求文档](PRD.zh_CN.md)
- [分层架构与设计方案](ARCHITECTURE.zh_CN.md)
- [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
