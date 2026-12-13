# miniAWARCH 产品需求文档

`miniAWARCH` 是面向资源受限嵌入式 Linux 开发板的轻量级 C++20 实时机器人框架，提供零拷贝进程间通信、确定性实时运行基础组件与通用外设硬件抽象。本文档定义产品定位、平台与依赖约束、系统级工程要求、各层功能需求与验收标准以及发布路线图；各模块内部流水线图与内存布局设计见 [分层架构与设计方案](ARCHITECTURE.zh_CN.md)。

> [!NOTE]
> `miniAWARCH` 当前处于 `0.0.1-alpha` 阶段，本文档中的模块状态反映当前仓库实际进度与规划路线。

## 产品定位与边界

### 目标用户与部署场景

`miniAWARCH` 面向嵌入式 C++ 开发者与机器人工程团队，服务资源受限 Linux 单板计算机上的研发与部署需求：

- **开发板端多进程零拷贝数据交换**：在独立 Linux 进程之间低延迟发布与订阅传感器数据流、状态估计结果及执行器控制指令。
- **高频传感器数据处理与执行器闭环控制**：提供可控调度抖动的确定性周期执行循环与显式超时上报机制。
- **无外接显示屏现场记录与远程遥测调试**：支持面向 SD 卡或 eMMC 的低写入放大本地日志轮转记录、串口控制台输出，以及在联网环境下通过 `zenoh-pico` 将主题与日志零拷贝提供给 `PlotJuggler`、`Foxglove`、`rqt` 与 `awakelion-viewer` 等外部监视工具。
- **多设备小批量试产监控**：通过 `<namespace>/<topic>` 与 `<hostname>/<topic>` 层级路径区分设备来源，使单台主机可同时观测多台开发板的主题与结构化日志。
- **外设驱动开发**：通过通用 Linux 外设接口支撑下游传感器与执行器驱动适配。

### 框架泛化性与隔离边界

`include/miniawarch/` 核心目录存放通用 Linux 抽象与运行时机制。特定开发板的引脚定义、芯片厂商私有 SDK 符号、具体传感器型号、机器人构型、业务控制策略以及外部监视工具的界面插件，放置在外部板级适配层或下游应用仓库中。

任何由具体应用场景触发的 `include/miniawarch/` 核心接口设计或变更，均须依次通过 [AGENTS.md](../AGENTS.md) 规定的四项设计检查：

1. 双栏需求拆解：将场景需求拆分为框架通用机制与下游应用或板级适配专属逻辑。
2. 接口审查：核查接口简洁度、跨场景复用范围与当前场景调用体验。
3. 三场景检验：以当前场景及两类结构特征差异明显的嵌入式场景交叉验证核心抽象。
4. 核心边界检查：确保核心头文件、命名空间、类型与构建目标保持通用。

## 目标平台与依赖约束

### 运行环境

| 架构平台 | 定位 | 内核要求 |
| --- | --- | --- |
| `aarch64` Linux | 首要嵌入式目标部署平台 | 兼容标准 Linux 内核；使用 `rt_thread` 调度强实时任务时推荐搭配 `PREEMPT_RT` 内核。 |
| `x86_64` Linux | 主机开发、单元与多进程测试、交叉编译 | 标准 Linux 内核，Windows 主机支持通过 WSL2 或 Linux 容器运行。 |

### 工具链与第三方依赖

| 类别 | 要求 | 用途说明 |
| --- | --- | --- |
| 构建工具 | `xmake >= 2.9.8` | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。 |
| 编译器 | 支持 `C17` 与 `C++20` 的 GCC 或 Clang | 交叉编译使用 `aarch64-linux-gnu` 工具链。 |
| 系统运行库 | `pthread`、`rt`、`m`、`dl` | 标准 POSIX Linux 运行库。 |
| 依赖包仓库 | `awakelion-xmake-repo` 与 `xmake-repo` | 固定版本引入 `eigen 5.0.0`、`rapidyaml 0.16.0`、`flatbuffers v25.12.19` 及测试框架 `gtest 1.17.0`。 |
| 模式编译器与特征生成 | `flatc` 与 `tools/fbs_traits_gen.cpp` | `flatbuffers v25.12.19` 由 `xmake` 自动下载；`rule("miniawarch.flatbuffers")` 调用 `flatc` 与 `tools/fbs_traits_gen.cpp` 将 `.fbs` 编译为 `*_generated.h` 与 `*_traits.hpp`。 |
| 远程传输组件 | `zenoh-pico`（必需依赖，阶段一集成） | 通过 C++ 类封装并复用本地共享内存主题名称与数据路径，实现零拷贝远程观测。 |

## 实时性与工程约束

`miniAWARCH` 全部模块遵循以下系统级工程要求：

| 约束类别 | 具体要求 |
| --- | --- |
| 实时高频路径确定性 | 发布、订阅、日志提交与周期等待保持无锁、零堆内存分配与 `noexcept`，跨线程或跨进程共享写入的原子计数器按 64 字节缓存行隔离。 |
| 最新帧广播语义 | 本地 IPC 主题向多个独立订阅端投递最新已提交数据帧，各订阅端按自身节拍读取。 |
| 初始化阶段立即失败校验 | 初始化阶段的配置解析、系统调用与协议一致性校验在出错位置立即抛出类型化异常。 |
| 防止断电损坏的持久化保存 | 配置文件保存先写入同目录临时文件并执行 `fsync()`，再通过 `rename()` 原子替换目标文件并对父目录调用 `fsync()`。日志系统在遇到 `ERROR` 及以上级别事件时执行 `fsync()` 写入存储介质。 |
| 丢帧与超时显式可观测 | 内存池满载、日志队列饱和及周期任务超时均通过显式返回值、结构化 `TickInfo` 与单调递增原子计数器上报。 |
| 内存锁定兼容性 | 实时数据结构采用定长内联存储；异步后台工作线程支持约束线程调用内存上限，兼容调用 `mlockall` 的实时进程。 |
| 接口与编码风格一致 | 公共类型采用 `PascalCase`，公共方法采用 `camelCase`，私有成员采用 `snake_case_`，内部类型采用 `snake_case_t`，通过编译期断言校验内存布局与无锁属性。 |

## 分层功能需求与验收标准

模块依赖沿四个层次自底向上单向流动：`miniawarch-al` -> `miniawarch-utils` -> `miniawarch-comm` -> `miniawarch-core`。各模块内部数据流水线图与实现机制见 [分层架构与设计方案](ARCHITECTURE.zh_CN.md)。

### 操作系统与硬件抽象层 `miniawarch-al`

| 模块 | 当前状态 | 功能需求与验收标准 |
| --- | --- | --- |
| `osal/shm` | 已实现 | 提供模板类 `SHM<SHMType>`，支持标准 POSIX 共享内存、持久化文件映射与基于 `memfd_create()` 尺寸封存的匿名映射，提供 `SHMOpenMode` 打开语义、所有权与创建状态查询、发布端崩溃残留自动恢复及单元与多进程测试。 |
| `osal/time` | 已实现 | 提供 8 字节饱和时长 `Duration`、编译期隔离的单调与墙上时钟点、覆盖 64 位极值的 POSIX `timespec` 互转、可重试信号中断的等待函数、按固定周期时间网格锁定并以 O(1) 跳过超时周期的 `PeriodicTimer` 与 `TickInfo`，以及 `Stopwatch`。 |
| `osal/rt_thread` 与普通线程封装 | 规划中（阶段一） | 提供普通线程与实时线程抽象，支持 `SCHED_FIFO` 优先级、CPU 亲和性绑定、内存锁定与可配置的线程调用内存上限，供日志系统与运行时层复用。 |
| `osal/event` | 规划中（阶段一） | 提供事件通知与限时等待接口，支持 `MonotonicTimePoint` 绝对截止时刻与 `Duration` 超时重载。 |
| `hal` | 规划中（阶段三） | 基于标准 Linux 内核接口提供 `gpio`、`pwm`、`spi` 与 `uart` 通用外设抽象。 |

### 基础工具层 `miniawarch-utils`

| 模块 | 当前状态 | 功能需求与验收标准 |
| --- | --- | --- |
| `align`、`mpmc_queue`、`spsc_queue`、`seqlock` | 已实现 | 提供统一的 64 字节缓存行常量与带溢出检查的 2 的幂对齐工具（`utils/align.hpp`）、无锁 `MpmcQueue` 与 `SpscQueue` 以及单写入端多读取端 `Seqlock` 顺序锁同步机制。 |
| `utils/mempool` | 已实现 | 提供定长跨进程引用计数共享内存池，在 64 字节对齐共享内存中排布 `PoolHeader`、`FreeSlotRing`、`SlotMetaTable` 与 `SlotData`，提供自动回收句柄 `WriteHandle` 与携带 `(offset, size)` 切片坐标的 32 字节 `ReadHandle`，并配套单元与跨进程测试。 |
| `utils/logger` | 已实现 | 提供零堆内存分配双优先级队列异步日志器、定长内联 `LogEvent`、按页对齐的受限 POSIX 工作线程内存上限（`pthread_attr_setstacksize`，兼容 `mlockall`）、同步模式跳过 `MpmcQueue` 环形队列分配、紧凑内联对象尺寸（`sizeof(Logger) <= 512`）、结构化 `Logger::Stats` 丢弃与完成诊断计数、无锁双缓冲动态过滤配置、编译期级别裁剪、`ConsoleAppender`、按体积轮转并支持 `fsync()` 的 `FileAppender`、`hexdump()` 与 `AssertHook`。 |
| `utils/yaml_parser` | 已实现（阶段二扩展） | 基于 `rapidyaml 0.16.0` 提供线程安全 `YamlConfig`，支持读写并发、点分路径遍历、严格标量与容器类型转换、强异常安全热重载、防止断电损坏的原子保存以及锁外重入安全变更回调。阶段二配套双原子缓冲无锁快照结构桥接实时控制循环。 |
| `utils/crc` | 已实现 | 提供纯头文件运行期硬件加速与编译期 `constexpr` 循环冗余校验模板 `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>`，覆盖 8/16/32 位标准预设（`Crc8`、`Crc8Maxim`、`Crc16Ccitt`、`Crc16Modbus`、`Crc32`、`Crc32c`）、免全局指令集参数的 x86_64（`AVX-512` `VPCLMULQDQ`、`PCLMULQDQ`、`SSE4.2`）与 AArch64（`ARMv8 +crc`）运行期分派、`Slicing-by-8` 软件路径、单次便捷函数、流式 `init()`/`update()`/`finalize()` 及 `combine()`（`crc32Combine`、`crc32cCombine`）接口。 |
| `utils/eigen`、`utils/tf` | 规划中（阶段二） | 基于 `eigen 5.0.0` 提供固定维度 SIMD 矩阵运算辅助与刚体坐标变换工具。 |

### 通信层 `miniawarch-comm`

| 模块 | 当前状态 | 功能需求与验收标准 |
| --- | --- | --- |
| `comm/layout`、`comm/serializer`、`tools/fbs_traits_gen` 与 `utils/packet_buffer` | 已实现 | 由 `comm/layout.hpp` 定义 256 字节主题头部（`kVersion = 3`、`ChannelMode`、`serializer_id`、`capacity`）、`RawPodMessage`/`RawVariable`/`is_raw_variable_v`、`channel_mode_v`/`getChannelMode`、自动识别 `GetFullyQualifiedName()` 的 `TypeTag` 与 `<namespace>/<topic>` 编码规则；`comm/serializer.hpp` 基于 `FlatBuffers v25.12.19` 提供零堆内存槽内原地序列化（`FixedSlotAllocator`、`SerializerTraits<MsgT>`、`FlatBuffersNativeTable` 自动偏特化、`FlatBuffersTableMeta`、`Serializer<MsgT>`、`tryView`）；`tools/fbs_traits_gen.cpp` 与 `rule("miniawarch.flatbuffers")` 从 `.bfbs` 模式自动生成 `*_traits.hpp`；`PacketBuffer`（`kVersion = 3`）采用三条 64 字节缓存行隔离控制块打包 `(offset, size)` 切片、管理 `commit()`/`discard()` 与丢帧计数，复用 `MemPool::WriteHandle` 与 `MemPool::ReadHandle`。 |
| `comm/ipc` | 已实现 | 基于 CRTP 基类 `BasePublisher` 与 `BaseSubscriber`，经 `layout::getChannelMode<MsgT>()` 提供编译期三通道共享内存发布与订阅：不超过 64 字节定长 POD 通过内联顺序锁环（`Inline`）传输，大载荷定长与变长 POD 通过 `PacketBuffer` 与 `MemPool` 零拷贝池（`RawPool`）传输，非 POD C++ 对象通过 FlatBuffers 槽内序列化池（`SerializedPool`）传输。提供 `publish()`、`subscribe()`、`tryLoan()`、`tryBorrow()` 与错误计数接口，支持编译期接口裁剪、协议校验、残留恢复、O(1) 中途接入与多进程测试。 |
| `comm/base_synchronizer` 与 `comm/ipc` 同步器 | 已实现 | 提供 CRTP `BaseSynchronizer`、`TimestampTraits`（支持公共字段与 `const` 成员访问函数 `timestamp_ns()`/`timestamp_us()`/`timestamp()`）、`SynchronizerLike`/`TrySyncSynchronizerLike` 概念与 `SubscriberLike` 轮询同步集成，配套零堆内存分配的 `SeamSynchronizer`（IEEE RTSS 2023 有界时间差最优同步算法 SEAM）与 `LatestTimeSynchronizer`（ROS 2 `LatestTime` 在线速率估计、超时主轴自动切换与零阶保持上采样）。 |
| `comm/msg` | 已实现 | 在 `include/miniawarch/comm/msg/` 中提供内置 FlatBuffers 模式文件（`header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`），由 `miniawarch-comm-msgs` 目标编译生成 `miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp`，并在 `xmake install` 时完整导出头文件、CMake（`miniAWARCHConfig.cmake`、`*Targets.cmake`）与 `pkg-config`（`.pc`）导入文件。 |
| `comm/web` | 规划中（阶段一） | 封装 `zenoh-pico` C++ 客户端与桥接组件，复用本地共享内存主题名称与载荷路径向外部可视化工具提供零拷贝远程观测；提供 `IpcLogAppender` 携带命名空间或主机名前缀转发结构化日志。 |
| `comm` 实时通道扩展 | 规划中（阶段一） | 增加 `rt_publisher.hpp` 与 `rt_subscriber.hpp`。 |

### 核心运行时层 `miniawarch-core`

| 模块 | 当前状态 | 功能需求与验收标准 |
| --- | --- | --- |
| `core` | 规划中（阶段二） | 组合 `osal`、`utils` 与 `comm` 层模块，提供 `Node`、`RtNode`、`Executor` 与 `Lifecycle` 节点生命周期状态机、确定性周期执行以及无锁参数热更新集成。 |

## 构建、分发与验证要求

### 构建系统与下游分发

- **命令行构建选项**：[xmake.lua](../xmake.lua) 提供 `--target_cpu`、`--sysroot` 与 `--static_link` 三个命令行参数；内置标准消息、示例程序与测试套件通过 `xmake` 目标控制。
- **调试构建配置**：调试模式（`xmake f -m debug`）使用 `-g` 与 `-O0` 编译。
- **下游集成方式**：支持三条标准消费路径：
  1. 通过 `awakelion-xmake-repo` 包仓库引入（`add_requires("miniawarch")`）。
  2. 在 CMake 工程中通过 `xrepo-cmake` 引入（`xrepo_package("miniawarch")`）。
  3. 执行 `xmake install -o <prefix>` 导出公共头文件、`*Config.cmake` 与 `.pc` 导入文件。

### 自动化验证与持续集成

- **头文件自包含编译检查**：每个公共头文件与实现头文件须在 `-std=c++20 -pedantic-errors -Wall -Wextra -Werror` 下独立通过编译。
- **GoogleTest 测试套件**：`test/*.cpp` 复用 [test/utils.hpp](../test/utils.hpp)，自动注册为 `tests` 分组下的 `miniawarch-test-*` 目标，通过 `xmake build -g tests` 编译并由 `xmake test -g tests -v` 执行。
- **多环境与内存检测矩阵**：GitHub Actions（[ci.yml](../.github/workflows/ci.yml)）在每次推送与合并至 `main` 的 Pull Request 上，于 `ubuntu-22.04` 与 `ubuntu-24.04` 环境中执行 `release`、`debug` 与 AddressSanitizer + UndefinedBehaviorSanitizer 三组验证；涉及并发的模块同时覆盖 ThreadSanitizer 与多进程测试。
- **可运行最小示例与 ReadTheDocs 文档**：阶段一在 `examples/` 目录下提供两个独立进程的 `Imu` 共享内存发布与订阅示例目标；核心运行时与 `zenoh-pico` 桥接完成后在同一目录补充节点周期执行与远程可视化桥接示例。阶段二最后完成 ReadTheDocs 文档站，整合自动生成的 API 参考与简明 Cookbook，并以浅显易懂的 `comm` 流水线示例引导读者掌握核心通信机制。

## 发布路线图与阶段里程碑

1. **阶段一 · 通信与基础设施完善**
   - 实现剩余 `osal` 组件（普通线程、`rt_thread` 与 `event`）。
   - 完成 `zenoh-pico` C++ 封装、`IpcLogAppender`、`rt_publisher`/`rt_subscriber`、共享内存零拷贝桥接及 `examples/` 最小示例目标。
2. **阶段二 · 上位机核心框架、数学工具与 ReadTheDocs 文档**
   - 实现 `utils/eigen` 与 `utils/tf`，优先完成无外设依赖的上位机通信与感知框架以支撑 VIO 等应用。
   - 实现 `miniawarch-core` 节点生命周期与执行器调度，以及连接 `YamlConfig::onChange` 与实时控制循环的双原子缓冲无锁参数热更新通道。
   - 完成 ReadTheDocs 文档站，提供完整 API 参考与简明 Cookbook，重点包含浅显易懂的 `comm` 流水线示例与使用指南。
3. **阶段三 · 通用 Linux HAL 与目标开发板验证**
   - 实现通用 Linux `hal` 外设接口（`gpio`、`pwm`、`spi`、`uart`）。
   - 在 ARM64 Cortex-A 目标开发板上完成端到端部署与实时性验证，覆盖基于 SG2002 的 LicheeRV Nano 与银河派。
4. **阶段四 · 多架构扩展**
   - 将构建、工具链与运行时验证扩展至 32 位 ARM 与 RISC-V Linux 目标平台。

## 下一步

- [miniAWARCH 项目概览](README.zh_CN.md)
- [分层架构与设计方案](ARCHITECTURE.zh_CN.md)
- [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
