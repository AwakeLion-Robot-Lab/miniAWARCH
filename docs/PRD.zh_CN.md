# miniAWARCH 产品需求文档

[English](PRD.md) | 简体中文

在资源受限的 Linux 开发板上，采集、状态估计、控制与记录运行在独立进程中，直接通过共享内存交换数据。分层架构、共享内存布局与各模块设计推演见[设计文档总览](design/README.zh_CN.md)。

> [!NOTE]
> `miniAWARCH` 当前处于 `0.0.1-alpha` 阶段，本文档中的需求状态反映仓库实际进度与后续规划。

## 产品边界与隔离规则

`include/miniawarch/` 核心目录只存放通用 Linux 抽象与运行时机制。硬件引脚定义、芯片厂商私有 SDK 符号、具体传感器型号、机器人构型、控制律以及外部监视工具界面插件放在外部板级适配层或下游应用仓库中。

| 框架职责 | 应用或板级适配职责 |
| --- | --- |
| 管理共享内存映射、槽位与 RAII 句柄，报告发布丢弃与订阅遗漏统计。 | 按峰值频率、最长读取间隔、单帧大小和内存预算配置容量，决定缺失样本处理方式。 |
| 按时间戳或到达频率组合样本并执行配置的时限约束。 | 选择时钟源、允许时间差、超时时间、最大样本年龄和过期动作。 |
| 检测发布端存活、重新连接同名主题并回收异常退出订阅端的占位。 | 安排维护检查周期，决定通信中断后何时暂停、恢复或重新初始化。 |
| 封装 Linux 系统调用，报告定时抖动、缺页计数与运行错误。 | 配置引脚、调用厂商 SDK、选择外设型号、编写控制律并维护可视化插件。 |

由具体应用场景引出的 `include/miniawarch/` 核心接口改动须通过 [AGENTS.md](../AGENTS.md) 规定的四项检查：双栏需求拆解、Ousterhout 接口审查、三场景压力测试与核心边界检查。

## 目标平台与依赖约束

| 类别 | 要求 | 说明 |
| --- | --- | --- |
| `aarch64` Linux | 首要嵌入式目标平台 | 标准内核即可运行；使用 `osal/thread`（`SchedPolicy::Fifo` / `SchedPolicy::RR`）调度强实时任务时建议评估 `PREEMPT_RT`。 |
| `x86_64` Linux | 主机开发、测试与交叉编译 | 标准 Linux 内核；Windows 主机通过 WSL2 或 Linux 容器运行。 |
| 构建工具 | `xmake >= 2.9.8` | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。 |
| 编译器 | 支持 `gnu17` 与 `gnuxx20` 的 GCC 或 Clang | 交叉编译使用 `aarch64-linux-gnu` 工具链。 |
| 系统运行库 | `pthread`、`rt`、`m`、`dl` | 标准 POSIX Linux 运行库。 |
| 固定版本依赖 | `eigen 5.0.0`、`rapidyaml 0.16.0`、`flatbuffers v25.12.19`、`gtest 1.17.0` | 由 `awakelion-xmake-repo` 与 `xmake-repo` 自动拉取。 |
| 模式与特征工具 | `flatc` 与 [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) | `rule("miniawarch.flatbuffers")` 在主机生成 `*_generated.h` 与 `*_traits.hpp`。 |
| 远程传输组件 | `zenoh-pico`（阶段一） | 以 C++ 类封装并复用本地共享内存主题名与借用切片。 |

## 实时性与工程需求

在目标开发板的预期负载下，基于同一时间基准分别记录计划唤醒、实际唤醒、采样采集与消费时刻，拆分测量调度抖动、样本年龄和传输延迟。

| 编号 | 类别 | 具体要求 |
| --- | --- | --- |
| `R-RT-01` | 周期热路径 | 发布、订阅（`Inline` 与 `RawPool`）、`tryView()`、日志提交、`WaitSet` 轮询、CRC 计算与周期等待保持无锁、零堆内存分配且 `noexcept`。独立更新的计数器按 64 字节缓存行隔离。 |
| `R-RT-02` | 订阅读取顺序 | 每个订阅端独立维护读取游标：`Latest` 读取最新提交，`Sequential` 按顺序读取仍保留的历史提交。发布端丢弃（`getDroppedCount()`）与订阅端遗漏（`getMissedCount()`、`ReceiveInfo::missed`）分开统计。 |
| `R-RT-03` | 恢复时间预算 | 将 `tryReconnect()`、`cleanupDeadSubscribers()` 与最后一个旧映射 `ReadHandle` 的释放安排在周期循环之外，综合核算故障发现、发布端启动、维护间隔、重新映射与首次读取耗时。 |
| `R-RT-04` | 冷路径立即失败 | 初始化阶段的配置解析、系统调用与协议校验在出错位置立即抛出类型化异常。 |
| `R-RT-05` | 防断电损坏持久化 | `YamlConfig::save()` 依次写入同目录临时文件、执行 `fsync()`、通过 `rename()` 原子替换目标并对父目录执行 `fsync()`；`FileAppender` 在 `ERROR` 及 `FATAL` 日志时执行 `fsync()`。 |
| `R-RT-06` | 丢帧与超时可观测 | 内存池饱和、日志队列满载与周期超时均通过返回值、`TickInfo` 与单调原子计数器显式上报。 |
| `R-RT-07` | 内存锁定兼容 | 实时数据结构采用定长内联存储；后台工作线程（`Logger`、`osal::Thread`）限制线程调用内存上限，兼容调用 `mlockall` 的实时进程。 |
| `R-RT-08` | 接口与代码风格一致 | 公共类型采用 `PascalCase`，公共读写方法统一采用显式 `get*`/`set*` 前缀（`osal/time.hpp` 保留 `std::chrono` 风格时间接口），私有成员采用 `snake_case_`，内部类型采用 `snake_case_t`，通过 `static_assert` 核验无锁与内存布局。 |

## 分层功能需求

### 操作系统与硬件抽象层（`miniawarch-al`）

设计文档：[docs/design/osal.zh_CN.md](design/osal.zh_CN.md)。

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-OSAL-01` | `osal/shm` | 已实现 | 提供 RAII `SHM<SHMType>` 覆盖 POSIX `/dev/shm`、持久文件与 `memfd_create()` 尺寸封存匿名映射，支持 `SHMOpenMode`、`(st_dev, st_ino)` `getId()`/`probeId()`、OFD 字节锁与发布端崩溃残留恢复。 |
| `R-OSAL-02` | `osal/time` | 已实现 | 提供 8 字节饱和 `Duration`、编译期隔离的 `MonotonicTimePoint` 与 `RealtimeTimePoint`、64 位极值 `timespec` 互转、`EINTR` 重试等待与自旋等待、O(1) 跳过超时的相位锁定 `PeriodicTimer` 与 `Stopwatch`。 |
| `R-OSAL-03` | `osal/event` | 已实现 | 提供 RAII Linux `eventfd`（`EventMode::Nonblock` 与 `Semaphore`）、显式模式 `adoptFd(fd, mode)`、`duplicate()`、携带 `EventTransferHeader` 的 `SCM_RIGHTS` `sendTo()`/`receiveFrom()`、异步信号安全 `notify()`、单调限时等待以及零堆分配 `WaitSet<MaxEntries>`。 |
| `R-OSAL-04` | `osal/thread` | 已实现 | 提供带零堆分配启动握手的自动回收 RAII `Thread`、`SchedPolicy`（`Other`、`Batch`、`Idle`、`Fifo`、`RR`，实时策略自动启用 `SCHED_RESET_ON_FORK`）、`CPUSet`、`ThreadConfig`、`PageFaultStats`、`this_thread` 辅助函数及 `lockProcessMemory()`/`unlockProcessMemory()`。 |
| `R-OSAL-05` | `hal` | 规划中（阶段三） | 基于标准 Linux 内核接口提供 `gpio`、`pwm`、`spi` 与 `uart` 通用外设抽象。 |

### 基础工具层（`miniawarch-utils`）

设计文档：[docs/design/utils.zh_CN.md](design/utils.zh_CN.md)。

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-UTILS-01` | `align`、`mpmc_queue`、`spsc_queue`、`seqlock` | 已实现 | 提供 64 字节缓存行常量、带溢出检查的 2 的幂对齐辅助、无锁 `MpmcQueue` 与 `SpscQueue` 以及基于 `std::atomic_ref` 的 `Seqlock`。 |
| `R-UTILS-02` | `utils/mempool` | 已实现 | 版本 3 布局（`PoolHeader`、`FreeAllocRing`、`SlotMetaTable`、`SlotData`），含轮转起点 `idx`、48 位代次、64 位 `owners` 位图、每映射本地无锁 `local_handles_`、24 字节 `WriteHandle` 与 32 字节 `(offset, size)` `ReadHandle`。 |
| `R-UTILS-03` | `utils/packet_buffer` | 已实现 | 版本 4 三缓存行 `ControlBlock`（配置、`head`、`dropped`）加位于 `MemPool` 之后的 `ring_seq_` / `ring_desc_`，提供 `tryReserve()`、`commit()`、`discard()` 与 `tryAcquire()`。 |
| `R-UTILS-04` | `utils/logger` | 已实现 | 提供零堆分配双队列异步日志器、内联 `LogEvent`、同步模式跳过队列分配的 `async_state_`、紧凑 `sizeof(Logger) <= 512`、按页对齐的 `worker_stack_size`（默认 `256 KiB`）、`Logger::Stats`、无锁双缓冲过滤器、`ConsoleAppender`、轮转 `FileAppender`、`hexdump()` 与 `AssertHook`。 |
| `R-UTILS-05` | `utils/yaml_parser` | 已实现 | 基于 `rapidyaml 0.16.0` 提供值语义 `YamlConfig`，支持 `const` 多线程无锁并发只读、零堆分配点分路径遍历、严格 YAML 1.2 强类型 `get<T>()`/`set<T>()`、原生 `getRoot()`（`ryml::ConstNodeRef`）、自动内存区整理与原子 `save()`。 |
| `R-UTILS-06` | `utils/crc` | 已实现 | 提供纯头文件编译期 `constexpr` 与运行期硬件分派 `Crc`（8/16/32 位预设、x86_64 `AVX-512` `VPCLMULQDQ`/`PCLMULQDQ`/`SSE4.2`、AArch64 ARMv8 `+crc`、`Slicing-by-8` 软件路径、流式接口与 `combine()`）。 |
| `R-UTILS-07` | `utils/eigen`、`utils/tf` | 规划中（阶段二） | 基于 `eigen 5.0.0` 提供固定维度 SIMD 矩阵运算辅助与刚体坐标变换工具。 |

### 通信层（`miniawarch-comm` 与 `miniawarch-comm-msgs`）

设计文档：[docs/design/comm-ipc.zh_CN.md](design/comm-ipc.zh_CN.md) 与 [docs/design/comm-synchronizer.zh_CN.md](design/comm-synchronizer.zh_CN.md)。

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-COMM-01` | `comm/layout` | 已实现 | 256 字节 `TopicHeader` v4 记录 `ChannelMode`、`serializer_id`、`capacity`、`topic_state`、`active_sub` 与 OFD 锁字节；提供 `RawPodMessageCpt`、`RawVariable`、`getChannelMode()`、`TypeTag` 与 `<namespace>/<topic>` FNV-1a 编码。 |
| `R-COMM-02` | `comm/serializer`、`tools/fbs_traits_gen` | 已实现 | 经 `FixedSlotAllocator` 在槽位末尾原地编码 FlatBuffers `v25.12.19`，提供 `SerializerTraits`、`FlatBuffersNativeTableCpt` 自动偏特化、`tryView()` 及构建期从 `.bfbs` 生成 `*_traits.hpp`。 |
| `R-COMM-03` | `comm/ipc` | 已实现 | 基于 CRTP `BasePublisher` 与 `BaseSubscriber` 实现编译期三通道 `Publisher` 与 `Subscriber`（`Inline`、`RawPool`、`SerializedPool`），支持 `ReceivePolicy::Latest`/`Sequential`、`tryReconnect()`、`cleanupDeadSubscribers()` 与错误计数。 |
| `R-COMM-04` | `comm/base_synchronizer`、`comm/ipc` 同步器 | 已实现 | CRTP `BaseSynchronizer` 提供 `TimestampTraits` 与 `pollAndSync()`，支撑零堆内存分配的 `SEAMSynchronizer`（池余量预留与双槽释放）和 `LatestTimeSynchronizer`（EMA 频率跟踪、周期域触发切换与 `setMaxAge<I>()`）。 |
| `R-COMM-05` | `comm/msg` | 已实现 | 内置模式（`header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`）由 `miniawarch-comm-msgs` 编译并通过 `xmake install` 连同 CMake 与 `pkg-config` 导出。 |
| `R-COMM-06` | `comm/web`、`comm/ipc/rt_*`、`comm/blackboard` | 规划中（阶段一） | `zenoh-pico` C++ 封装与 `IpcLogAppender` 借用本机切片向可视化工具转发，并补充 `rt_publisher.hpp`、`rt_subscriber.hpp` 与 `blackboard.hpp`。 |

#### 进程故障与连续采样验收标准

| 优先级 | 测试场景 | 验收结果 |
| --- | --- | --- |
| P0 | 保持同一订阅进程与订阅对象存活，反复终止并重启发布端。 | 每次 `tryReconnect()` 成功后读取新帧，旧句柄仍可完整读取旧帧；协议或类型不兼容返回 `ContractMismatch`。 |
| P0 | 多个进程借用同一帧，强杀其一（`SIGKILL`）并挂起另一进程（`SIGSTOP`）；另在 8 槽池中强杀持有 7 个不同旧帧的 7 个订阅进程。 | `cleanupDeadSubscribers()` 保留挂起进程的引用；第二组测试在发布端释放历史引用后，7 个槽位可同时重新借出。 |
| P0 | 在深度为 2、4、8 的池上停止一路输入，继续向其他主题发布。 | 每轮调用 SEAM `trySync()` 或 LatestTime `syncAll()` 时健康主题持续发布；8 槽池中 SEAM 每路最多缓存 6 个句柄。 |
| P1 | 首帧后中断输入、改变频率并停止全部输入。 | `setPivotTimeout<I>()` 与周期域边界按时触发切换；`setMaxAge<I>()` 在边界处仍有效，超界后经新输入或 `pruneExpired(now)` 清除。 |
| P1 | 采样前挂载 `Sequential` 与 `Latest` 订阅端，读完序号 9 后提交 10..14，随后超出保留容量。 | 保留期内 `Sequential` 按序读完 10..14，`Latest` 读到 14 且 `missed = 4`；发生覆盖后 `getMissedCount()` 与真实遗漏一致；重连首帧标记 `ReceiveInfo::reconnected`。 |

### 核心运行时层（`miniawarch-core`）

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-CORE-01` | `core` | 规划中（阶段二） | 组合 `osal`、`utils` 与 `comm` 实现 `Node`、`RtNode`、`Executor`、`Lifecycle`，以及启动时从 `YamlConfig` 灌入的双原子缓冲无锁参数分发通道。 |

## 构建、分发与验证需求

| 编号 | 类别 | 具体要求 |
| --- | --- | --- |
| `R-BUILD-01` | 构建选项 | [xmake.lua](../xmake.lua) 仅保留 `--target_cpu`、`--sysroot` 与 `--static_link` 三个选项；调试模式采用 `-g -O0` 编译。 |
| `R-BUILD-02` | 下游集成 | 支持 `awakelion-xmake-repo`（`add_requires("miniawarch")`）、`xrepo-cmake` 以及 `xmake install -o <prefix>` 导出头文件、CMake 配置与 `.pc` 文件。 |
| `R-CI-01` | 头文件自包含 | 每个公共头文件与实现头文件均在 `-std=c++20 -pedantic-errors -Wall -Wextra -Werror` 下独立通过编译。 |
| `R-CI-02` | 自动化测试与 CI | `test/*.cpp` 通过 `xmake build -g tests` 编译并由 `xmake test -g tests -v` 执行，[ci.yml](../.github/workflows/ci.yml) 在 Ubuntu 22.04 与 24.04 运行 `release`、`debug` 与 ASan + UBSan；并发变更另在支持环境中运行 TSan。 |
| `R-CI-03` | 示例与 ReadTheDocs | 阶段一提供可运行的多进程 `examples/`，阶段二收尾交付托管 API 参考与围绕 `comm` 流水线的实用 Cookbook 的 ReadTheDocs 文档站。 |

## 发布路线图

1. **阶段一 — 通信与基础设施完善**：完成 `zenoh-pico` C++ 封装、`IpcLogAppender`、`rt_publisher`/`rt_subscriber`、`blackboard`、共享内存零拷贝桥接与可运行 `examples/`。
2. **阶段二 — 上位机核心框架、数学工具与 ReadTheDocs**：实现 `utils/eigen`、`utils/tf`、`miniawarch-core`（`Node`、`RtNode`、`Executor`、`Lifecycle`）、无锁参数更新通道与 ReadTheDocs 文档站。
3. **阶段三 — 通用 Linux HAL 与开发板验证**：实现 `hal`（`gpio`、`pwm`、`spi`、`uart`）并在 ARM64 Cortex-A 开发板（SG2002 LicheeRV Nano 与银河派）完成端到端实测。
4. **阶段四 — 多架构扩展**：扩展工具链与运行时验证至 32 位 ARM 与 RISC-V Linux 平台。

## 下一步

- [miniAWARCH 项目概览](README.zh_CN.md)
- [设计与架构总览](design/README.zh_CN.md)
- [配置开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
