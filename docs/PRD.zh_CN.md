# miniAWARCH 产品需求文档

`miniAWARCH` 面向资源受限的 Linux 开发板。采集、状态估计、控制与记录程序各自在独立进程中运行，通过共享内存传递数据。各进程如何访问同一帧，以及通信层如何管理数据寿命，见[分层架构与设计方案](ARCHITECTURE.zh_CN.md)。

> [!NOTE]
> `miniAWARCH` 当前处于 `0.0.1-alpha` 阶段，本文档中的模块状态反映当前仓库实际进度与规划路线。

## 产品定位与边界

### 目标用户与部署场景

`miniAWARCH` 面向嵌入式 C++ 开发者与机器人工程团队，服务资源受限 Linux 单板计算机上的研发与部署需求：

- **开发板端多进程零拷贝数据交换**：在独立 Linux 进程之间低延迟发布与订阅传感器数据流、状态估计结果及执行器控制指令。
- **高频传感器数据处理与执行器闭环控制**：状态估计进程按采样顺序积分，控制进程按周期读取最新状态。应用分别记录订阅遗漏、样本年龄、调度抖动和错过的控制周期数。
- **无外接显示屏时的现场记录与远程调试**：批量写入 SD 卡或 eMMC，按文件大小轮转日志，并支持串口控制台输出。阶段一计划通过 `zenoh-pico` 借用本地帧，向 `PlotJuggler`、`Foxglove`、`rqt` 和 `awakelion-viewer` 等工具转发主题与日志。
- **多设备小批量试产监控**：通过 `<namespace>/<topic>` 与 `<hostname>/<topic>` 层级路径区分设备来源，使单台主机可同时观测多台开发板的主题与结构化日志。
- **外设驱动开发**：通过通用 Linux 外设接口支撑下游传感器与执行器驱动适配。

### 框架泛化性与隔离边界

`include/miniawarch/` 核心目录存放通用 Linux 抽象与运行时机制。特定开发板的引脚定义、芯片厂商私有 SDK 符号、具体传感器型号、机器人构型、业务控制策略以及外部监视工具的界面插件，放置在外部板级适配层或下游应用仓库中。

| 框架职责 | 应用或板级适配职责 |
| --- | --- |
| 管理共享内存、槽位和读取句柄，提供发布结果和订阅遗漏统计。 | 根据峰值频率、最长读取间隔、单帧大小和内存预算配置容量，决定怎样处理缺失样本。 |
| 按时间戳或到达时间组合消息，检查配置的时限。 | 选择时钟来源、时间差上限、超时时间、最大数据年龄和过期处理策略。 |
| 检查发布端状态，重新连接同名主题，回收终止进程遗留的引用。 | 安排维护周期，决定通信中断后何时暂停计算、恢复输出或重新初始化。 |
| 封装 Linux 系统调用，报告周期偏差和运行错误。 | 配置引脚、调用厂商 SDK、选择设备型号、制定控制策略并维护外部监视工具插件。 |

由应用场景引出的核心接口设计或变更须通过 [AGENTS.md](../AGENTS.md) 规定的四项检查：

1. 双栏需求拆解：列出框架通用机制与下游应用或板级适配专属逻辑，在编写代码前取得用户确认。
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

在目标开发板的预期负载下，记录计划唤醒时刻、实际唤醒时刻、样本采集时刻与使用时刻。统一时钟来源和单位后，分别计算调度抖动、数据年龄和通信延迟，按应用时限检查高分位延迟与超时次数。

| 约束类别 | 具体要求 |
| --- | --- |
| 周期执行 | 对进入实时循环的发布、订阅、日志提交与周期等待，按实际类型和调用方式核查无锁、零堆内存分配与 `noexcept` 要求。独立更新的原子计数器按 64 字节缓存行隔离。还原带有动态成员的 FlatBuffers 对象可能分配内存，实时读取可使用已校验的表视图。 |
| 订阅读取顺序 | 每个订阅端维护自己的读取位置。`Latest` 返回最新提交，`Sequential` 按顺序读取仍保留的消息。订阅端记录跳过的提交，发布端记录未成功提交的消息。 |
| 恢复时限 | 在周期收发之外安排重连、异常引用回收和最后一个旧映射的释放。恢复时间包括故障发现、发布端初始化、等待下一次检查、重新映射与首次成功读取所需的时间。 |
| 初始化阶段立即失败校验 | 初始化阶段的配置解析、系统调用与协议一致性校验在出错位置立即抛出类型化异常。 |
| 防止断电损坏的持久化保存 | 配置文件保存先写入同目录临时文件并执行 `fsync()`，再通过 `rename()` 原子替换目标文件并对父目录调用 `fsync()`。日志系统在遇到 `ERROR` 及以上级别事件时执行 `fsync()` 写入存储介质。 |
| 丢帧与超时显式可观测 | 内存池满载、日志队列饱和及周期任务超时均通过显式返回值、结构化 `TickInfo` 与单调递增原子计数器上报。 |
| 内存锁定兼容性 | 实时数据结构采用定长内联存储；异步后台工作线程支持约束线程调用内存上限，兼容调用 `mlockall` 的实时进程。 |
| 接口与编码风格一致 | 公共类型采用 `PascalCase`，公共方法采用 `camelCase`，私有成员采用 `snake_case_`，内部类型采用 `snake_case_t`，通过编译期断言校验内存布局与无锁属性。 |

## 分层功能需求与验收标准

`miniawarch-comm` 依赖 `miniawarch-al` 和 `miniawarch-utils`。规划中的 `miniawarch-core` 将组合这三层，负责线程调度、节点生命周期和周期执行。独立 Linux 进程可以直接调用通信接口。具体依赖见[分层架构与设计方案](ARCHITECTURE.zh_CN.md#分层边界与依赖关系)。

### 操作系统与硬件抽象层 `miniawarch-al`

| 模块 | 当前状态 | 功能需求与验收标准 |
| --- | --- | --- |
| `osal/shm` | 已实现 | 提供模板类 `SHM<SHMType>`，支持标准 POSIX 共享内存、持久化文件映射与基于 `memfd_create()` 尺寸封存的匿名映射，提供 `SHMOpenMode` 打开语义、所有权与创建状态查询、发布端崩溃残留自动恢复及单元与多进程测试。 |
| `osal/time` | 已实现 | 提供 8 字节饱和时长 `Duration`、编译期隔离的单调与墙上时钟点、覆盖 64 位极值的 POSIX `timespec` 互转、可重试信号中断的等待函数、按固定周期时间网格锁定并以 O(1) 跳过超时周期的 `PeriodicTimer` 与 `TickInfo`，以及 `Stopwatch`。 |
| `osal/rt_thread` 与普通线程封装 | 规划中（阶段一） | 提供普通线程与实时线程抽象，支持 `SCHED_FIFO` 优先级、CPU 亲和性绑定、内存锁定与可配置的线程调用内存上限，供日志系统与运行时层复用。 |
| `osal/event` | 已实现 | 提供基于 Linux `eventfd` 的 RAII 事件通知（`Event` 支持 `Nonblock` 合并计数与 `Semaphore` 信号量模式、显式模式 `adoptFd(fd, mode)`、`duplicate()`、携带 `EventTransferHeader` 校验的 `SCM_RIGHTS` `sendTo()`/`receiveFrom()`、保存 `errno` 且满足异步信号安全的 `notify()`、`reset()` 及 `MonotonicTimePoint`/`Duration` 限时等待）与固定容量零堆内存分配 `ppoll(2)` 多路复用（`WaitSet<MaxEntries>`），覆盖多线程、信号中断与跨进程测试。 |
| `hal` | 规划中（阶段三） | 基于标准 Linux 内核接口提供 `gpio`、`pwm`、`spi` 与 `uart` 通用外设抽象。 |

### 基础工具层 `miniawarch-utils`

| 模块 | 当前状态 | 功能需求与验收标准 |
| --- | --- | --- |
| `align`、`mpmc_queue`、`spsc_queue`、`seqlock` | 已实现 | 提供统一的 64 字节缓存行常量与带溢出检查的 2 的幂对齐工具（`utils/align.hpp`）、无锁 `MpmcQueue` 与 `SpscQueue` 以及单写入端多读取端 `Seqlock` 顺序锁同步机制。 |
| `utils/mempool` | 已实现 | 版本 3 在 64 字节对齐的共享内存中依次放置 `PoolHeader`、`FreeAllocRing`、`SlotMetaTable` 和 `SlotData`。分配时从轮转起点索引 `idx` 开始查找空闲槽位。每个槽位记录代次和持有者，每个映射独立统计本地借用数量。`WriteHandle` 和携带 `(offset, size)` 的 32 字节 `ReadHandle` 在析构时释放引用。单元与跨进程测试核查并发借用、代次和容量恢复。 |
| `utils/logger` | 已实现 | 提供零堆内存分配双优先级队列异步日志器、定长内联 `LogEvent`、按页对齐的受限 POSIX 工作线程内存上限（`pthread_attr_setstacksize`，兼容 `mlockall`）、同步模式跳过 `MpmcQueue` 环形队列分配、紧凑内联对象尺寸（`sizeof(Logger) <= 512`）、结构化 `Logger::Stats` 丢弃与完成诊断计数、无锁双缓冲动态过滤配置、编译期级别裁剪、`ConsoleAppender`、按体积轮转并支持 `fsync()` 的 `FileAppender`、`hexdump()` 与 `AssertHook`。 |
| `utils/yaml_parser` | 已实现（阶段二扩展） | 基于 `rapidyaml 0.16.0` 提供线程安全 `YamlConfig`，支持读写并发、点分路径遍历、严格标量与容器类型转换、强异常安全热重载、防止断电损坏的原子保存以及锁外重入安全变更回调。阶段二配套双原子缓冲无锁快照结构桥接实时控制循环。 |
| `utils/crc` | 已实现 | 提供纯头文件运行期硬件加速与编译期 `constexpr` 循环冗余校验模板 `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>`，覆盖 8/16/32 位标准预设（`Crc8`、`Crc8Maxim`、`Crc16Ccitt`、`Crc16Modbus`、`Crc32`、`Crc32c`）、免全局指令集参数的 x86_64（`AVX-512` `VPCLMULQDQ`、`PCLMULQDQ`、`SSE4.2`）与 AArch64（`ARMv8 +crc`）运行期分派、`Slicing-by-8` 软件路径、单次便捷函数、流式 `init()`/`update()`/`finalize()` 及 `combine()`（`crc32Combine`、`crc32cCombine`）接口。 |
| `utils/eigen`、`utils/tf` | 规划中（阶段二） | 基于 `eigen 5.0.0` 提供固定维度 SIMD 矩阵运算辅助与刚体坐标变换工具。 |

### 通信层 `miniawarch-comm`

| 模块 | 当前状态 | 功能需求与验收标准 |
| --- | --- | --- |
| `comm/layout` | 已实现 | 256 字节 `TopicHeader`（`kVersion = 4`）记录 `ChannelMode`、`serializer_id`、`capacity`、主题状态和订阅端登记状态。提供 `RawPodMessageCpt`、`RawVariable`、`is_raw_variable_v`、`channel_mode_v`、`getChannelMode`、自动识别 `GetFullyQualifiedName()` 的 `TypeTag` 和 `<namespace>/<topic>` 编码规则。 |
| `comm/serializer`、`tools/fbs_traits_gen` | 已实现 | `FlatBuffers v25.12.19` 在预分配槽位中编码。提供 `FixedSlotAllocator`、`SerializerTraits<MsgT>`、`FlatBuffersNativeTableCpt` 自动偏特化、`FlatBuffersTableMeta`、`Serializer<MsgT>` 和 `tryView`。`tools/fbs_traits_gen.cpp` 与 `rule("miniawarch.flatbuffers")` 从 `.bfbs` 生成 `*_traits.hpp`。 |
| `utils/packet_buffer` | 已实现 | `PacketBuffer` 版本 4 用三个 64 字节缓存行隔离配置、发布进度与丢弃计数。内存池之后的环形缓冲区保存顺序号与 24 字节描述符。`commit()` 记录槽位、代次与 `(offset, size)`，`discard()` 释放未完成的写入。两端复用 `MemPool::WriteHandle` 与 `MemPool::ReadHandle`。 |
| `comm/ipc` | 已实现 | 基于 CRTP 基类 `BasePublisher` 与 `BaseSubscriber`，经 `layout::getChannelMode<MsgT>()` 提供编译期三通道共享内存发布与订阅：不超过 64 字节定长 POD 通过内联顺序锁环（`Inline`）传输，大载荷定长与变长 POD 通过 `PacketBuffer` 与 `MemPool` 零拷贝池（`RawPool`）传输，非 POD C++ 对象通过 FlatBuffers 槽内序列化池（`SerializedPool`）传输。提供 `publish()`、`subscribe()`、`tryLoan()`、`tryBorrow()` 与错误计数接口，支持编译期接口裁剪、协议校验、残留恢复、O(1) 中途接入与多进程测试。 |
| `comm/base_synchronizer` 与 `comm/ipc` 同步器 | 已实现 | CRTP `BaseSynchronizer` 提供 `TimestampTraits`（公共字段与 `const` 访问函数 `timestamp_ns()`、`timestamp_us()`、`timestamp()`）、`SynchronizerLikeCpt`、`TrySyncSynchronizerLikeCpt` 和 `SubscriberLikeCpt` 轮询集成。`SEAMSynchronizer` 实现 IEEE RTSS 2023 的有界时间差最优同步算法 SEAM。`LatestTimeSynchronizer` 采用 ROS 2 `LatestTime` 的在线频率估计和零阶保持，支持触发通道超时切换。两种算法使用固定容量存储。 |
| `comm/msg` | 已实现 | 在 `include/miniawarch/comm/msg/` 中提供内置 FlatBuffers 模式文件（`header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`），由 `miniawarch-comm-msgs` 目标编译生成 `miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp`，并在 `xmake install` 时完整导出头文件、CMake（`miniAWARCHConfig.cmake`、`*Targets.cmake`）与 `pkg-config`（`.pc`）导入文件。 |
| `comm/web` | 规划中（阶段一） | 封装 `zenoh-pico` C++ 客户端与桥接组件，复用本地共享内存主题名称与载荷路径向外部可视化工具提供零拷贝远程观测；提供 `IpcLogAppender` 携带命名空间或主机名前缀转发结构化日志。 |
| `comm` 实时通道扩展 | 规划中（阶段一） | 增加 `rt_publisher.hpp` 与 `rt_subscriber.hpp`。 |

#### 进程故障和连续采样的验收条件

| 优先级 | 操作 | 验收结果 |
| --- | --- | --- |
| P0 | 保持订阅进程和同一订阅对象存活，反复终止并重启发布端。 | 每次 `tryReconnect()` 成功后都能读取新帧。旧句柄仍可访问原帧。新对象的类型或协议不兼容时返回 `ContractMismatch`。 |
| P0 | 让多个进程借用同一帧，终止其中一个并挂起另一个。再让 7 个进程分别持有深度为 8 的池中的不同旧帧并终止。 | `cleanupDeadSubscribers()` 保留挂起进程的引用。第二组测试中，发布端释放历史引用后，清理出的 7 个槽位可以同时借出。 |
| P0 | 在深度为 2、4、8 的池上停止一路输入，持续向其他主题发布。 | 每轮调用 SEAM 的 `trySync()` 或 LatestTime 的 `syncAll()` 并及时释放应用持有的结果。配对等待期间其他主题仍能发布。深度为 8 时，SEAM 每路最多缓存 6 个池句柄。 |
| P1 | 在首次采样后中断输入，改变频率，再停止全部输入。 | `setPivotTimeout<I>()` 限制触发资格，`setMaxAge<I>()` 限制样本复用。达到年龄上限时样本仍然有效，超过上限后由新输入或 `pruneExpired(now)` 清除。缺少有效样本时暂停组合输出。 |
| P1 | 采样前建立两个订阅端，让两者先读到序号 9，随后提交 10 至 14。再让写入超过保留容量。 | 在样本仍保留时，`Sequential` 依次读到 10 至 14，`Latest` 读到 14 并报告 `missed = 4`。发生覆盖后按实际跳过的提交检查 `missedCount()`。重连后的首条消息标记 `reconnected`。 |

需要完整采样序列的应用应按峰值频率和最长读取间隔核算容量，并持续检查[订阅遗漏](ARCHITECTURE.zh_CN.md#连续采样与遗漏统计)。内联环在并发写入期间有一个槽位正在更新。池通道最多保留 `depth - 1` 帧，其他订阅端占用的槽位可能使历史帧提前释放。跨越发布端重启的时间间隔由应用用采样时间戳核查。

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
- **多环境与内存检查**：[GitHub Actions](../.github/workflows/ci.yml) 在向 `main` 推送或提交以 `main` 为目标的拉取请求时，分别在 Ubuntu 22.04 和 24.04 上运行 `release`、`debug` 与 AddressSanitizer + UndefinedBehaviorSanitizer 三组验证。并发模块还需在支持 ThreadSanitizer 的环境中单独检查，并执行多进程测试。
- **可运行最小示例与 ReadTheDocs 文档**：阶段一在 `examples/` 目录下提供两个独立进程的 `Imu` 共享内存发布与订阅示例目标；核心运行时与 `zenoh-pico` 桥接完成后在同一目录补充节点周期执行与远程可视化桥接示例。阶段二最后完成 ReadTheDocs 文档站，整合自动生成的 API 参考与简明 Cookbook，并以浅显易懂的 `comm` 流水线示例引导读者掌握核心通信机制。

## 发布路线图与阶段里程碑

1. **阶段一 · 通信与基础设施完善**
   - 实现剩余 `osal` 线程组件（普通线程与 `rt_thread`）。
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
