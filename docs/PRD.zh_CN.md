# miniAWARCH 产品需求文档

[English](PRD.md) | 简体中文

在资源受限的 Linux 开发板上，采集、状态估计、控制与记录运行在独立进程中，直接通过共享内存交换数据。分层架构、共享内存布局与各模块设计推演见[设计文档总览](design/README.zh_CN.md)。

> [!NOTE]
> `miniAWARCH` 当前处于 `0.0.1-alpha` 阶段，本文档中的需求状态反映仓库实际进度与后续规划。

## 产品边界与隔离规则

`include/miniawarch/` 核心目录只存放通用 Linux 抽象与运行时机制。硬件引脚定义、芯片厂商私有 SDK 符号（例如规划在独立伴生仓库 `miniAWARCH-plugins` 中维护的 SoC 适配）、具体传感器型号、机器人构型、控制律以及外部监视工具界面插件放在外部板级适配层或下游应用仓库中。

| 框架职责 | 应用或板级适配职责 |
| --- | --- |
| 管理共享内存映射、槽位与 RAII 句柄，报告发布丢弃与订阅遗漏统计。 | 按峰值频率、最长读取间隔、单帧大小和内存预算配置容量，决定缺失样本处理方式。 |
| 按时间戳或到达频率组合样本并执行配置的时限约束。 | 选择时钟源、允许时间差、超时时间、最大样本年龄和过期动作。 |
| 检测发布者存活、重新连接同名话题并回收异常退出订阅者的占位。 | 安排维护检查周期，决定通信中断后何时暂停、恢复或重新初始化。 |
| 封装 Linux 系统调用，报告定时抖动、缺页计数与运行错误。 | 配置引脚、调用厂商 SDK、选择外设型号、编写控制律并维护可视化插件。 |

由具体应用场景引出的 `include/miniawarch/` 核心接口改动须通过 [AGENTS.md](../AGENTS.md) 规定的四项检查：双栏需求拆解、Ousterhout 接口审查、三场景压力测试与核心边界检查。

## 目标平台与依赖约束

| 类别 | 要求 | 说明 |
| --- | --- | --- |
| `aarch64` Linux | 首要嵌入式目标平台 | 标准内核即可运行；调度强实时 FIFO 或轮转控制任务时建议评估 `PREEMPT_RT`。 |
| `x86_64` Linux | 主机开发、测试与交叉编译 | 标准 Linux 内核；Windows 主机通过 WSL2 或 Linux 容器运行。 |
| 构建工具 | `xmake >= 2.9.8` | 构建规则位于 [xmake.lua](../xmake.lua)，命名空间为 `fosu-awakelion`。 |
| 编译器 | 支持 `gnu17` 与 `gnuxx20` 的 GCC 或 Clang | 交叉编译使用 `aarch64-linux-gnu` 工具链。 |
| 系统运行库 | `pthread`、`rt`、`m`、`dl` | 标准 POSIX Linux 运行库。 |
| 固定版本依赖 | `eigen 5.0.1`、`manif 0.0.5`、`rapidyaml 0.16.0`、`tinyxml2 11.0.0`、`flatbuffers v25.12.19`、`zenoh-pico 1.10.2`、`gtest 1.17.0` | 由 `awakelion-xmake-repo` 与 `xmake-repo` 自动拉取。 |
| Schema 与特征工具 | `flatc` 与 [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) | `rule("miniawarch.flatbuffers")` 在主机生成 `*_generated.h` 与 `*_traits.hpp`。 |
| 远程传输组件 | `miniawarch-comm-web`（基于 `zenoh-pico 1.10.2`） | 浅层 C++ 封装，复用本地共享内存话题名与借用载荷切片。 |

## 实时性与工程需求

在目标开发板的预期负载下，基于同一时间基准分别记录计划唤醒、实际唤醒、采样采集与消费时刻，拆分测量调度抖动、样本年龄和传输延迟。

| 编号 | 类别 | 具体要求 |
| --- | --- | --- |
| `R-RT-01` | 周期热路径 | 发布、订阅、黑板读取、经校验的实时参数快照读取（`Param<T>`）、坐标变换查询、生命周期快照读取、节点步进门控与耗时统计、执行器与 `RTNode` 热路径派发与停机请求、外设数据读写（`UART`/`GPIO`/`SPI`/`PWM`）、原地 FlatBuffers 校验、日志提交、事件等待集轮询、CRC 计算与周期等待保持无锁与零堆内存分配（适用接口标明 `noexcept`），独立更新的计数器相互隔离以避免伪共享。 |
| `R-RT-02` | 订阅读取顺序 | 每个订阅者独立维护读取位置（`Latest` 读取最新提交，`Sequential` 按顺序读取保留的历史提交），并将发布者丢弃与订阅者遗漏分开统计。 |
| `R-RT-03` | 恢复时间预算 | 将重连、异常退出订阅者清理与最后一个旧映射句柄释放安排在周期循环之外，并综合核算故障发现、发布者启动、维护间隔、重新映射与首次读取耗时。 |
| `R-RT-04` | 冷路径立即失败 | 初始化阶段的配置解析、系统调用与接入期协议校验在出错位置立即抛出类型化异常。 |
| `R-RT-05` | 防断电损坏持久化 | 配置保存通过原子替换并同步写入磁盘防止断电损坏；错误与致命级别文件日志立即刷新并持久化到磁盘。 |
| `R-RT-06` | 丢帧与超时可观测 | 内存池饱和、日志队列满载与周期超时均通过返回值与单调计数器显式上报。 |
| `R-RT-07` | 内存锁定兼容 | 实时数据结构采用定长内联存储，后台与实时线程限制内存预留上限，兼容锁定进程内存的实时环境。 |
| `R-RT-08` | 接口与代码风格一致 | 公共类型、命名空间（`mar::`、`mar::hal::`、`mar::core::`、`mar::tf::`、`mar::urdf::`）、读写方法与编译期布局断言统一遵循 [CONTRIBUTING.md](../CONTRIBUTING.md) 规范。 |

## 分层功能需求

### 操作系统与硬件抽象层（`miniawarch-al`）

设计文档：[docs/design/osal.zh_CN.md](design/osal.zh_CN.md)。

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-OSAL-01` | `osal/shm` | 已实现 | 提供面向命名 `/dev/shm` 段、持久文件与父子进程匿名映射的 RAII 共享内存封装，支持底层对象标识探测、内核态崩溃回收与异常残留段恢复。 |
| `R-OSAL-02` | `osal/time` | 已实现 | 提供饱和纳秒时长、编译期隔离的单调与墙上时钟、抗中断等待与自旋等待、O(1) 跳过超时的相位锁定周期定时器以及计时器。 |
| `R-OSAL-03` | `osal/event` | 已实现 | 提供合并与信号量双模式事件通知、跨进程事件传递、异步信号安全唤醒、单调限时等待以及固定容量零堆分配事件等待集。 |
| `R-OSAL-04` | `osal/thread` | 已实现 | 提供零堆分配启动且自动回收的实时线程封装，支持常规与实时 Linux 调度策略、CPU 亲和性、缺页统计及进程内存锁定。 |
| `R-OSAL-05` | `hal` | 已实现 | 基于标准 Linux 内核接口提供零第三方库依赖、热路径零堆内存分配的 `gpio`、`pwm`、`spi` 与 `uart` 通用外设抽象。 |
| `R-OSAL-06` | `osal/rpmsg` | 规划中（阶段四） | 基于标准 Linux `rpmsg` 接口封装非阻塞多核端点收发，并直接接入事件等待集多路复用。 |

### 基础工具层（`miniawarch-utils`）

设计文档：[docs/design/utils.zh_CN.md](design/utils.zh_CN.md)。

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-UTILS-01` | `align`、`mpmc_queue`、`spsc_queue`、`seqlock` | 已实现 | 提供带溢出检查的内存对齐辅助、单/多生产者无锁环形队列以及原子访问顺序锁。 |
| `R-UTILS-02` | `utils/mempool` | 已实现 | 提供固定步长共享内存池，支持槽位代次校验、多订阅者引用位图与仅支持移动的任意字节切片读写句柄。 |
| `R-UTILS-03` | `utils/packet_buffer` | 已实现 | 在共享内存池之上提供无锁预留、提交、丢弃及顺序/最新读取接口，并记录丢弃统计。 |
| `R-UTILS-04` | `utils/logger` | 已实现 | 提供零堆分配双队列异步日志、关键日志隔离、无队列同步模式、受限工作线程内存、动态标签与关键字过滤、控制台、轮转文件与非阻塞 TCP 远程日志流输出、`hexdump()` 及断言钩子。 |
| `R-UTILS-05` | `utils/yaml_parser` | 已实现 | 提供值语义 YAML 1.2 配置管理，支持多线程无锁并发只读、零堆分配点分路径访问、严格强类型读写、只读树遍历与防断电原子保存。 |
| `R-UTILS-06` | `utils/crc` | 已实现 | 提供编译期与运行期硬件加速的 8/16/32 位 CRC 预设，支持流式更新与分段校验合并。 |
| `R-UTILS-07` | `utils/tf_traits` | 已实现 | 基于 `eigen 5.0.1` 与 `manif 0.0.5` 提供编译期三维坐标变换树、强类型坐标系位姿转换与子树视图，遵循 ROS REP-0103、REP-0105 与 Hamilton 四元数约定。 |
| `R-UTILS-08` | `utils/urdf_parser` | 已实现 | 基于 `tinyxml2 11.0.0` 提供仅头文件 URDF 1.0 XML 解析器，支持快速失败树拓扑校验、弱引用父连杆回指、位姿/速度/传感器/模型状态辅助解析、URDF 到 TF 桥接（`JointKinematics`、`makeStaticTreeFromURDF()`、`StaticTransform::fromURDF()` 与构建期 `urdf_tf_gen` / `miniawarch.urdf_tf`），以及可选接入 `mar::Logger` 的诊断输出。 |
| `R-UTILS-09` | `utils/param` | 已实现 | 提供无锁双缓冲经校验实时参数快照（`Param<T>`），支持互斥串行冷路径更新、`YAMLConfig` 初值加载与热重载、变更检测读取及拒绝更新计数。 |

### 通信层（`miniawarch-comm-ipc`、`miniawarch-comm-web` 与 `miniawarch-comm-msgs`）

设计文档：[docs/design/comm-ipc.zh_CN.md](design/comm-ipc.zh_CN.md) 与 [docs/design/comm-synchronizer.zh_CN.md](design/comm-synchronizer.zh_CN.md)。

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-COMM-01` | `comm/layout` | 已实现 | 定义共享内存话题协议、编译期消息通道分类（内联、定长/变长零拷贝池、序列化池）、稳定类型标识与层级话题命名规则。 |
| `R-COMM-02` | `comm/serializer`、`tools/fbs_traits_gen` | 已实现 | 在预分配池槽位中原地编码与校验 FlatBuffers 消息，并在构建期自动生成消息类型特征头文件。 |
| `R-COMM-03` | `comm/ipc` | 已实现 | 提供共享统一静态接口的编译期三通道发布者与订阅者，支持 `Latest` 与 `Sequential` 策略、显式重连、异常退出订阅者清理与错误统计。 |
| `R-COMM-04` | `comm/base_synchronizer`、`comm/ipc` 同步器 | 已实现 | 提供零堆内存分配的有界时间差（`SEAMSynchronizer`）与频率跟踪最新时间（`LatestTimeSynchronizer`）多通道同步器，支持池余量预留、枢轴通道故障切换与样本年龄上限。 |
| `R-COMM-05` | `comm/msg` | 已实现 | 提供内置标准消息 Schema（`header`、`imu`、`servo`、`log`、`tf`），构建期编译并随 CMake 与 `pkg-config` 元数据导出。 |
| `R-COMM-06` | `comm/web` | 已实现 | 提供基于 `zenoh-pico` 的浅层 C++ 封装（`miniawarch-comm-web`），支持 FlatBuffers、定长与变长原始二进制帧、字节向量、UTF-8 文本、借用共享内存切片转发、拉取（`Latest` 与 `Sequential`）及通配符回调推送投递，并支持借出底层原生句柄。 |
| `R-COMM-07` | `comm/amp` | 规划中（阶段四） | 提供异构多核间发布与订阅，包含无操作系统依赖的跨架构线格式、可插拔传输抽象（`rpmsg` 与共享内存单生产者单消费者环）、代次复位恢复与跨核时间戳同步钩子。 |
| `R-COMM-08` | `comm/blackboard` | 已实现 | 提供层级共享内存键值黑板，支持无锁零堆分配读取、预解析直接槽位句柄、单调时钟按条过期、不可变父子别名转发以及进程异常退出恢复。 |
| `R-COMM-09` | `comm/tf` | 已实现 | 基于 `comm/blackboard` 提供跨进程静态与动态坐标变换树，支持按边崩溃可恢复写权隔离、计数短路增量同步、按路径过期判定、跨树联合查询以及将坐标边快照打包至 `comm/msg/tf.fbs`。 |
| `R-COMM-10` | `comm/ipc/bridge` | 规划中（阶段一） | 提供本地到远程零拷贝话题桥接。 |
| `R-COMM-11` | `comm/ipc/service` | 已实现 | 提供无中心代理进程的本地请求应答服务，支持定长 POD 与 FlatBuffers 载荷、编译期契约校验、单描述符等待集集成、同步、可选、指数退避重试与流水线异步调用、对端进程凭据查询，以及进程异常终止后自动回收服务地址。 |
| `R-COMM-12` | `comm/ticsync` | 已实现 | 提供零堆内存分配的跨时钟域同步模块，支持双向探测与单向被动流两种模式将外部硬件或网络时间戳映射至本地单调时钟，附带无符号硬件计数器解回绕、双向确定性误差边界、重启自动重新锚定以及经 `Param<T>` 与 `Blackboard` 共享的无锁快照。 |

#### 进程故障与连续采样验收标准

| 优先级 | 测试场景 | 验收结果 |
| --- | --- | --- |
| P0 | 保持同一订阅进程与订阅者对象存活，反复终止并重启发布者。 | 每次 `tryReconnect()` 成功后读取新帧，旧句柄仍可完整读取旧帧；协议或类型不兼容返回 `ContractMismatch`。 |
| P0 | 多个进程借用同一帧，以 `SIGKILL` 强制终止其一并挂起另一进程（`SIGSTOP`）；另在 8 槽池中以 `SIGKILL` 强制终止持有 7 个不同旧帧的 7 个订阅进程。 | `cleanupDeadSubscribers()` 保留挂起进程的引用；第二组测试在发布者释放历史引用后，7 个槽位可同时重新借出。 |
| P0 | 在深度为 2、4、8 的池上停止一路输入，继续向其他话题发布。 | 每轮调用 SEAM `trySync()` 或 LatestTime `syncAll()` 时健康话题持续发布；8 槽池中 SEAM 每路最多缓存 6 个句柄。 |
| P1 | 首帧后中断输入、改变频率并停止全部输入。 | `setPivotTimeout<I>()` 与周期域边界按时执行枢轴切换；`setMaxAge<I>()` 在边界处仍有效，超界后经新输入或 `pruneExpired(now)` 清除。 |
| P1 | 采样前挂载 `Sequential` 与 `Latest` 订阅者，读完序号 9 后提交 10..14，随后超出保留容量。 | 保留期内 `Sequential` 按序读完 10..14，`Latest` 读到 14 且 `missed = 4`；发生覆盖后 `getMissedCount()` 与真实遗漏一致；重连首帧标记 `ReceiveInfo::reconnected`。 |

### 核心运行时层（`miniawarch-core`）

设计文档：[docs/design/core.zh_CN.md](design/core.zh_CN.md)。

| 编号 | 模块 | 状态 | 功能需求 |
| --- | --- | --- | --- |
| `R-CORE-01` | `core/lifecycle` | 已实现 | 提供确定性五态生命周期状态机（`Lifecycle`），支持正交过渡状态跟踪、无撕裂无等待快照读取、初始化门控的关闭与恢复、回调异常捕获、非阻塞切换尝试及同实例重入守卫。 |
| `R-CORE-02` | `core/node` | 已实现 | 提供浅层虚函数基础节点（`Node`），组合 `Lifecycle`、有序故障安全停机（先 `enterSafeState()` 后 `onError()`）、零堆内存分配的 `step()` 步进与耗时统计、层级路径解析 `resolveName()`、可选启动 `YAMLConfig`、可选非持有 `Logger*` 以及可选本地进程间 `LifecycleService`。 |
| `R-CORE-03` | `core/executor` | 已实现 | 提供静态冻结、热路径零堆内存分配的多执行组调度与生命周期编排器（`Executor`），支持单核零额外线程内联 `spin()`、多核独立工作线程组（`WaitSet` 与 `PeriodicTimer`）、显式事件与文件描述符触发、承载 `LifecycleService` 与维护回调的非实时维护通道、自驱动节点巡检、带回滚的两阶段启动、逆序安全停机、异步信号安全 `requestStop()`、显式故障策略 `FaultPolicy` 与按组统计。 |
| `R-CORE-04` | `core/rt_node` | 已实现 | 提供自驱动实时节点子类（`RTNode`），持有独立 `osal::Thread`、可中断周期定时循环、末尾自旋补偿及无锁定时与缺页统计，并在 `Executor` 下以 `ExecMode::Supervised` 受管。 |

## 构建、分发与验证需求

| 编号 | 类别 | 具体要求 |
| --- | --- | --- |
| `R-BUILD-01` | 构建选项 | [xmake.lua](../xmake.lua) 仅保留 `--target_cpu`、`--sysroot` 与 `--static_link` 三个选项；调试模式采用 `-g -O0` 编译。 |
| `R-BUILD-02` | 下游集成 | 支持 `awakelion-xmake-repo`（`add_requires("miniawarch")`）、`xrepo-cmake` 以及 `xmake install -o <prefix>` 导出头文件、CMake 配置与 `.pc` 文件。 |
| `R-CI-01` | 头文件自包含 | 每个公共头文件与实现头文件均在 `-std=c++20 -pedantic-errors -Wall -Wextra -Werror` 下独立通过编译。 |
| `R-CI-02` | 自动化测试与 CI | `test/*.cpp` 通过 `xmake build -g tests` 编译并由 `xmake test -g tests -v` 执行，[ci.yml](../.github/workflows/ci.yml) 覆盖 GCC（`release`、`debug`、ASan + UBSan、TSan）、Clang 18、`aarch64` 交叉编译、头文件独立编译检查、GCC/Clang 跨编译器 IPC 契约互操作及 CMake/`pkg-config` 安装消费验证。 |
| `R-CI-03` | 示例与 ReadTheDocs | 阶段一提供可运行的多进程 `examples/`，阶段二收尾交付托管 API 参考与围绕 `comm` 流水线的实用 Cookbook 的 ReadTheDocs 文档站。 |

## 发布路线图

1. **阶段一（通信与基础设施完善）**：完成共享内存零拷贝本地到远程话题桥接（`comm/ipc/bridge`）与可运行 `examples/`。
2. **阶段二（上位机核心框架与 ReadTheDocs）**：在已实现的 `Lifecycle`、`Node`、`Executor`、`RTNode` 与 `Param<T>` 基础之上交付 ReadTheDocs API 参考与实用 Cookbook。
3. **阶段三（目标开发板实测验证）**：在 ARM64 Cortex-A 开发板（SG2002 LicheeRV Nano 与银河派）完成已实现 `hal`（`gpio`、`pwm`、`spi`、`uart`）驱动的端到端硬件时序实测。
4. **阶段四（多架构扩展与多核间通信）**：扩展工具链与运行时验证至 32 位 ARM 与 RISC-V Linux 平台，并补充面向异构多核协处理器的通信支持（`osal/rpmsg` 与 `comm/amp`）。
5. **伴生仓库（`miniAWARCH-plugins`）**：在核心头文件之外维护多厂商 SoC 适配，涵盖瑞芯微 `RK`/`RV` 系列 `DMA-BUF` 与 `RGA` 管线以及算能 `CVI` 媒体与缓冲组件。

## 下一步

- [miniAWARCH 项目概览](README.zh_CN.md)
- [设计与架构总览](design/README.zh_CN.md)
- [配置开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](CHANGELOG.zh_CN.md)
