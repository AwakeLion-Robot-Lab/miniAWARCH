# miniAWARCH 设计与架构总览

[English](README.md) | 简体中文

本目录记录 `miniAWARCH` 的分层架构、跨层共享的工程不变式，以及各模块从工程约束出发的设计推演。平台范围、编号需求与发布阶段规划见[产品需求文档](../PRD.zh_CN.md)。

## 推荐阅读顺序

首次阅读本仓库代码时，顺着依赖方向从底层往上看：

1. [OSAL 与 HAL 设计文档](osal.zh_CN.md)：共享内存（`shm`）、时钟与周期定时器（`time`）、`eventfd` 与 `WaitSet`（`event`）、实时线程（`thread`）以及通用 Linux 外设驱动（`hal/uart`、`hal/gpio`、`hal/spi`、`hal/pwm`）。
2. [基础工具层设计文档](utils.zh_CN.md)：对齐工具、无锁环形队列、`Seqlock`、`MemPool`、`PacketBuffer`、经校验实时参数快照（`Param<T>`）、异步 `Logger`、`YAMLConfig`、URDF 1.0 解析器与 URDF 到 TF 桥接（`utils/urdf_parser`、`tools/urdf_tf_gen.cpp`）、硬件加速 `CRC` 与编译期 `TransformTree`（`utils/tf_traits`）。
3. [共享内存 IPC 设计文档](comm-ipc.zh_CN.md)：七节完整设计思考（设计思考零至六）、序列化实测对比、共享内存布局、连续采样、进程崩溃恢复、本地请求应答服务（`comm/ipc/service`）、层级共享内存黑板、共享内存坐标变换（`comm/tf`、`comm/msg/tf.fbs`）与远程 `zenoh-pico` 封装（`comm/web`）。
4. [多通道与跨时钟域同步器设计文档](comm-synchronizer.zh_CN.md)：`BaseSynchronizer`、`SEAMSynchronizer`、`LatestTimeSynchronizer`、`TICSync`（`comm/ticsync`）、池槽位余量保留与周期域超时切换。
5. [核心运行时设计文档](core.zh_CN.md)：Linux 内核调度原理（设计思考零）、`core/lifecycle` 五态生命周期状态机、`core/node` 可组合基础节点（`enterSafeState()`、静默期 `step_gate_` 屏障、零堆分配 `step()` 统计与可选本地进程间 `LifecycleService`）、`core/executor` 多执行组调度与生命周期编排器，以及 `core/rt_node` 自驱动实时节点 `RTNode`。
6. [设计文档模板](template.zh_CN.md)：新增核心模块或修改共享内存协议时的设计文档模板。

## 分层边界与依赖关系

实线表示 [xmake.lua](../../xmake.lua) 中当前的有效目标依赖关系。独立 Linux 进程可以直接链接 `miniawarch-comm-ipc` 使用通信能力，无需链接 `miniawarch-core`。`include/miniawarch/` 下只放通用 Linux 机制；厂商 SDK 调用与引脚定义放在外部板级适配层，采样频率、控制律和故障恢复周期由下游应用决定。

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

## 构建目标与源码地图

公共声明放在 `include/miniawarch/<layer>/`，统一聚合门面头文件（`miniawarch/miniawarch.hpp`）直接位于 `include/miniawarch/`，配对的模板与内联实现放在 `include/miniawarch/impl/<layer>/`，主机构建期代码生成工具放在 `tools/`。

| 构建目标 | 公共头文件 | 实现与生成工具 | 当前状态 | 设计文档 |
| --- | --- | --- | --- | --- |
| `miniawarch-al` | `osal/shm.hpp`、`osal/time.hpp`、`osal/event.hpp`、`osal/thread.hpp` | `impl/osal/*_impl.hpp` | 已实现 | [osal.zh_CN.md](osal.zh_CN.md) |
| `miniawarch-al`（HAL） | `hal/gpio.hpp`、`hal/pwm.hpp`、`hal/spi.hpp`、`hal/uart.hpp` | `impl/hal/*_impl.hpp` | 已实现 | [osal.zh_CN.md](osal.zh_CN.md) |
| `miniawarch-al`（AMP） | `osal/rpmsg.hpp` | `impl/osal/rpmsg_impl.hpp` | 规划中（阶段四） | — |
| `miniawarch-utils` | `utils/align.hpp`、`utils/crc.hpp`、`utils/spsc_queue.hpp`、`utils/mpmc_queue.hpp`、`utils/seqlock.hpp`、`utils/mempool.hpp`、`utils/packet_buffer.hpp`、`utils/param.hpp`、`utils/logger.hpp`、`utils/yaml_parser.hpp`、`utils/urdf_parser.hpp`、`utils/tf_traits.hpp` | `impl/utils/*_impl.hpp`、`tools/urdf_tf_gen.cpp` | 已实现 | [utils.zh_CN.md](utils.zh_CN.md) |
| `miniawarch-comm-ipc` | `comm/layout.hpp`、`comm/serializer.hpp`、`comm/blackboard.hpp`、`comm/tf.hpp`、`comm/ticsync.hpp`、`comm/base_publisher.hpp`、`comm/base_subscriber.hpp`、`comm/base_synchronizer.hpp`、`comm/ipc/publisher.hpp`、`comm/ipc/subscriber.hpp`、`comm/ipc/service.hpp`、`comm/ipc/seam_synchronizer.hpp`、`comm/ipc/latest_time_synchronizer.hpp` | `impl/comm/blackboard_impl.hpp`、`impl/comm/tf_impl.hpp`、`impl/comm/ticsync_impl.hpp`、`impl/comm/ipc/*_impl.hpp`、`tools/fbs_traits_gen.cpp` | 已实现 | [comm-ipc.zh_CN.md](comm-ipc.zh_CN.md)、[comm-synchronizer.zh_CN.md](comm-synchronizer.zh_CN.md) |
| `miniawarch-comm-ipc`（桥接） | `comm/ipc/bridge.hpp` | — | 规划中（阶段一） | [comm-ipc.zh_CN.md](comm-ipc.zh_CN.md) |
| `miniawarch-comm-web` | `comm/web/zenoh_session.hpp`、`comm/web/zenoh_publisher.hpp`、`comm/web/zenoh_subscriber.hpp` | `impl/comm/web/*_impl.hpp` | 已实现 | [comm-ipc.zh_CN.md](comm-ipc.zh_CN.md) |
| `miniawarch-comm-amp` | `comm/amp/wire.hpp`、`comm/amp/transport.hpp`、`comm/amp/publisher.hpp`、`comm/amp/subscriber.hpp` | `impl/comm/amp/*_impl.hpp` | 规划中（阶段四） | — |
| `miniawarch-comm-msgs` | `comm/msg/header.fbs`、`imu.fbs`、`servo.fbs`、`log.fbs`、`tf.fbs` | 生成 `*_generated.h`、`*_traits.hpp` | 已实现 | [comm-ipc.zh_CN.md](comm-ipc.zh_CN.md) |
| `miniawarch-core` | `miniawarch.hpp`、`core/lifecycle.hpp`、`core/node.hpp`、`core/executor.hpp`、`core/rt_node.hpp` | `impl/core/lifecycle_impl.hpp`、`impl/core/node_impl.hpp`、`impl/core/executor_impl.hpp`、`impl/core/rt_node_impl.hpp` | 已实现 | [core.zh_CN.md](core.zh_CN.md) |

## 跨层硬不变式

所有已实现模块共同遵守五条底层约束：

- **实时热路径无锁、零堆内存分配、不抛出异常**：发布、借用、黑板与坐标变换读取、`Lifecycle::getSnapshot()`/`isRunning()`、`Node::step()`/`getStats()`、`Executor::requestStop()`/`getGroupStats()` 与冻结工作派发循环、`UART`/`GPIO`/`SPI`/`PWM` 数据读写、日志提交、`WaitSet` 等待、CRC 计算与周期定时器等待全程不做堆内存分配、不加互斥锁。初始化、配置解析和协议校验在冷路径出错时立即抛出类型化异常。
- **64 字节缓存行隔离**：独立更新的原子计数器（`head`、`tail`、`dropped`、`SlotMetaTable` 条目、`Logger` 计数器、`Lifecycle::packed_state_`、`Node::tick_count_` 与执行耗时统计以及 `Executor` 各执行组统计计数）放在独立的 `alignas(64)` 缓存行（`mar::utils::kCacheLineSize`）上，避免多核伪共享。
- **基于 Linux 内核的崩溃隔离边界**：`SHMType::Normal` 话题与 `Blackboard` 在头部及 `ctrl_slot_t` 专用字节上加 Linux 开放文件描述（OFD）锁（`F_OFD_SETLK`），`comm/ipc/service` 绑定 Linux 抽象命名空间 `AF_UNIX` `SOCK_SEQPACKET` 套接字，进程被 `SIGKILL` 强制终止时由内核自动释放锁与地址。在 `fork()` 或 `exec()` 之后由各进程独立创建 `Publisher`、`Subscriber`、`Blackboard` 与 `ServiceServer`/`ServiceClient` 句柄，避免子进程继承文件描述符延长锁或监听地址的持有时间。
- **接入期严格布局校验**：`TopicHeader`、`Blackboard::header_t`、`PacketBuffer` 与 `MemPool` 在接入时校验魔数、布局偏移、类型标识、内存对齐与映射总字节数。发生不兼容布局改动时，统一重新编译并重启共享同一段的所有进程。
- **统一的接口命名与头文件自包含**：公共声明位于根命名空间 `mar::`（`mar::osal`、`mar::hal`、`mar::utils`、`mar::comm`、`mar::comm::ipc`、`mar::comm::web`、`mar::core`、`mar::tf` 以及别名为 `mar::urdf` 的 `mar::utils::urdf`），各叶头文件将公共符号一跳导出至 `mar::`（`comm/tf.hpp` 同时导出至 `mar::tf`），内置 FlatBuffers Schema 声明 `namespace mar.msg;`；公共属性读取与修改统一使用 `get*` / `set*` 前缀（`osal/time.hpp` 保留 `std::chrono` 风格时间接口），C++20 `concept` 就近定义在所属抽象旁，每个头文件均在 `-std=c++20 -pedantic-errors -Wall -Wextra -Werror` 下独立通过编译。

## 验证体系

已实现模块均在 `test/` 下配有自动化 GoogleTest 套件，共用 [test/utils.hpp](../../test/utils.hpp)。

| 测试套件 | 覆盖内容 |
| --- | --- |
| [test_align.cpp](../../test/test_align.cpp) | `kCacheLineSize`、`isPow2()`、`isPow2Capacity()`、带溢出检查的 `alignUp()` 与 `roundUpPow2()`、`isAligned()`、队列容量取整校验及 `SPSCQueue` 三缓存行布局不变式。 |
| [test_crc.cpp](../../test/test_crc.cpp) | 8/16/32 位预设的编译期 `static_assert` 与运行期标准向量；`Slicing-by-8`、`SSE4.2`、`PCLMULQDQ` 与 `AVX-512` `VPCLMULQDQ` 逐字节交叉核对；`combine()`、流式接口、非对称反射与单比特翻转敏感性。 |
| [test_time.cpp](../../test/test_time.cpp) | `Duration` 饱和运算与浮点边界、编译期时钟域隔离、`timespec` 极值双向往返、`EINTR` 重试、`PeriodicTimer` 绝对周期网格与超时跳过、`Stopwatch` 及多线程并发访问。 |
| [test_event.cpp](../../test/test_event.cpp) | `Event` 合并计数与信号量模式、`duplicate()`、`adoptFD()`、带 `EventTransferHeader` 的 `SCM_RIGHTS` 跨进程传递、信号安全 `notify()`、单调限时等待与 `WaitSet<MaxEntries>` 多路复用。 |
| [test_thread.cpp](../../test/test_thread.cpp) | `CPUSet` 操作、`ThreadOption` 校验与优先级边界、零堆分配启动握手、移动交换与自动回收 `Thread`、参数转发与尾随 `ThreadOption`、调度策略（含 `SCHED_RESET_ON_FORK`）、CPU 亲和性、`this_thread` 辅助函数、`PageFaultStats` 与 `lockProcessMemory()`/`unlockProcessMemory()`。 |
| [test_hal.cpp](../../test/test_hal.cpp) | `hal/{uart,gpio,spi,pwm}` 仅可移动/`noexcept`/`Ptr` 特征与 `toString()`；真实 Linux 伪终端（`openpty()`）`UART` 全 256 字节原始二进制收发与任意 `termios2` 波特率（`921.6 kbps`、`2 Mbps`、`3 Mbps`）、`WouldBlock` 与对端断开 `Disconnected` 区分、`WaitSet` 与 `Executor::addFDTrigger()` 集成及真实 sysfs 目录树 `resolveUSBTTY()`；真实 POSIX 文件树 `PWM` 安全顺序更新、`setDutyRatio()`、`disable_on_close`、无极性 `ENOTSUP` 及并发 `export`/`unexport`；`GPIO` v2 配置/事件 ABI 编码与元数据/句柄错误路径；`SPI` `mode32`/传输段/无变长数组 `SPI_IOC_MESSAGE(N)` 编码与句柄错误路径。 |
| [test_param.cpp](../../test/test_param.cpp) | `ParamValueCpt` 约束校验、无默认构造函数 POD 读写、校验器接受/拒绝与 `getRejectedCount()`、`fromYAML()` / `tryReloadFromYAML()`、`read()`、`readIfChanged()`、`tryReadIfChanged()`、原地 `tryUpdate(mutator)` 及多写多读无撕裂单调版本压测。 |
| [test_logger.cpp](../../test/test_logger.cpp) | 编译期日志裁剪、双队列关键日志隔离、`sizeof(Logger) <= 512`、同步模式跳过队列分配、受限 POSIX 工作线程内存（`pthread_getattr_np`）、`Logger::Stats`、重入防死锁守卫、并发移除输出端串行保护、`fork()` 后进程/线程标识刷新与异步安全退出、双缓冲动态过滤、`ConsoleAppender`、轮转 `FileAppender`、非阻塞回环 `TCPAppender`（`JSONLine` NDJSON 转义、`PlainText`、离线丢弃与限频自动重连、异步并发压测）、`hexdump` 与 `AssertHook`。 |
| [test_yaml_parser.cpp](../../test/test_yaml_parser.cpp) | YAML 1.2 文档形态与锚点别名展开、严格强类型 `get<T>()`/`set<T>()`、原生 `getRoot()` 遍历、`VALNIL` 覆写清除、内部自动内存区整理、YAML 1.2 引号转义、原子 `save()`、值语义深拷贝移动以及多线程 `const` 无锁并发只读。 |
| [test_urdf_parser.cpp](../../test/test_urdf_parser.cpp) | URDF 1.0 版本号与经典区域设置浮点解析、`Vector3`/`Rotation`（含万向锁 RPY 往返）/`Color`/`Pose`/`Twist`、`Model::fromString()`/`fromFile()` 完整连杆/关节/材质/几何/惯性/联动解析与弱引用父连杆回指、畸形 XML/重复名称/未定义引用/环路拓扑快速失败、`parseSensor()`/`parseModelState()`、`Logger` `"urdf"` 标签路由与 `nullptr` 静默以及多线程 `const Model` 并发只读。 |
| [test_urdf_tf.cpp](../../test/test_urdf_tf.cpp) | 构建期 `miniawarch.urdf_tf`（`urdf_tf_gen`）代码生成、`makeStaticTreeFromURDF()` 与 `StaticTransform::fromURDF()`、拓扑不变时的运行期外参热更新、在 `EIGEN_RUNTIME_NO_MALLOC` 下与 `Eigen::Isometry3d` 比对的斜轴 `Continuous`/`Revolute` 及 `Prismatic` `JointKinematics` 求值、`float`/`double` 精度一致性、限位校验、`packTransformBatch()` 打包往返以及非法拓扑、转轴、限位与命令行参数的快速失败拦截。 |
| [test_shm.cpp](../../test/test_shm.cpp) | `Normal`、`Persistent` 与 `memfd_create()` 尺寸封存 `Anonymous` 映射、`SHMOpenMode`、活跃持有者 `EWOULDBLOCK`、`fork()` 共享、OFD 字节锁与 `SIGKILL` 崩溃残留恢复且保持旧映射有效。 |
| [test_mempool.cpp](../../test/test_mempool.cpp) | 64 字节对齐、24 字节 `WriteHandle` 与 32 字节 `ReadHandle` 生命周期、`(offset, size)` 溢出拦截、`as<T>()` 校验、未提交槽位自动归还、48 位代次防 ABA 以及多线程压力测试。 |
| [test_packet_buffer.cpp](../../test/test_packet_buffer.cpp) | 三缓存行 `ControlBlock`、小深度（`slot_count < 8`）下 `ring_desc_` 64 字节对齐、元数据不匹配拦截、`tryReserve()`/`commit()`/`discard()`/`tryAcquire()`、切片边界、丢弃计数、并发覆盖与顺序读取暂时借用失败重试。 |
| [test_blackboard.cpp](../../test/test_blackboard.cpp) | 创建期静态键表注册（`add()` / `create()`）、`OpenExisting` 附着、`resolve()` 与 `SlotHandle` 无哈希热路径（`readIfChanged()` 短路与惰性时钟重载）、仅可移动语义、`RawPODMessageCpt` 编译期约束、无默认构造函数 POD 读写、类型安全、`getCount()`、单调时钟过期、`kMaxHierarchyDepth` 父子层级链、纯别名子黑板、单槽 OFD 写权互斥与 `releaseWrite()`、多线程并发压测、跨进程 `fork()` 共享、`SIGKILL` 检测恢复以及双缓冲写中崩溃保旧快照与奇数 `slot_seq` 自愈。 |
| [test_tf_traits.cpp](../../test/test_tf_traits.cpp) | 连续内存 POD `Translation`、Hamilton `Rotation`、`Transform`、`StampedTransform`、`BaseJoint` 与 `TransformTree` 布局不变式（`RawPODMessageCpt`）、编译期 `LCAT` 与概念约束、`manif::SE3` 与 `Eigen::Isometry` 双向往返、强类型 `Pose` `cast()`、`float`/`double` 混合精度提升、`TransformTreeView` 子树视图、状态与脏标记关节及调试模式单位四元数断言。 |
| [test_tf.cpp](../../test/test_tf.cpp) | 跨进程 `StaticTransform` 与 `DynamicTransform` 创建、全量与子集附着、移动句柄稳定性、按边独立 Linux OFD 写锁与 `releaseWrite()` 交接、单时钟缺省 `setTransform()`、惰性时钟与显式 `now` 查询重载、计数短路 `syncEdge()`、按路径 TTL 过期判定、跨树联合 `tryLookupSE3()`/`tryLookupTransform()`/`tryCast()` 以及 `fork()` 多写者并发与 `SIGKILL` 崩溃恢复。 |
| [test_ipc_pubsub.cpp](../../test/test_ipc_pubsub.cpp) | CRTP `BasePublisher`/`BaseSubscriber` 概念、三通道编译期分派、零堆内存 `FixedSlotAllocator`、`tryView()`、错误计数、`TopicHeader` 校验、`fork()` 跨进程零拷贝、发布者反复重启重连、终止与挂起订阅者清理以及顺序读取遗漏统计。 |
| [test_ipc_service.cpp](../../test/test_ipc_service.cpp) | `ServicePayloadCpt` 与 `ServiceSpecCpt` 概念、编译期 `kContractHash`、单双模板参数 `ServiceServer` 与 `ServiceClient`（覆盖含无默认构造函数 POD 与 `ServiceEmpty` 的 POD 载荷及 FlatBuffers `LogT`）、`SO_PEERCRED`、回调错误/异常/自停机、`call()`/`callOptional()`/`callResilient()`/`callAsync()` 与 `PendingCall`、单槽位 `WaitSet` 多客户端聚合、`max_clients` 与重连、线缆帧畸形注入、`fork()` 跨进程通信与 `SIGKILL` 即刻重绑恢复，以及 `EPIPE`/`EMSGSIZE`/`EAGAIN` 传输边界。 |
| [test_fbs_pubsub.cpp](../../test/test_fbs_pubsub.cpp) | `miniawarch.flatbuffers` 规则与 `fbs_traits_gen` 端到端测试（覆盖 `test/fbs/*.fbs` 与 `miniawarch-comm-msgs`）：跨文件引用、`channel_mode_v`、`TypeTag`、`FlatBuffersTableMeta`、`force_align: 16`、解包清空旧字段、`TimestampTraits` 自动探测以及多进程往返验证。 |
| [test_seam_synchronizer.cpp](../../test/test_seam_synchronizer.cpp) | CRTP `BaseSynchronizer` 概念、自定义 `TimestampTraits`、精确与有界同步、乱序裁剪、多速率最优配对、只移动句柄、一路停发、池余量留空、双槽释放与 `pollAndSync()`。 |
| [test_latest_time_synchronizer.cpp](../../test/test_latest_time_synchronizer.cpp) | 只移动句柄条件裁剪 `trySync()`/`syncAll()`、多速率零阶保持上采样、降频与停发枢轴切换、`RateOption` 校验、显式枢轴超时、样本年龄边界与 `pruneExpired()`。 |
| [test_ticsync.cpp](../../test/test_ticsync.cpp) | 88 字节 `TICSyncSnapshot` POD 布局不变式（`RawPODMessageCpt`、`ParamValueCpt`）、`kCapacity`、参数校验、`reset()`/`resetStats()`/`getOption()`、`Converging`/`Degraded` 状态 `tryMap()`、多轮回绕与乱序 `CounterUnwrapper`、三元组与四元组 `TwoWay` 精度与确定性不确定度边界、单包坏帧抑制、温漂自适应、跨多窗口无抖动连续滚转、远端重启重新锚定、无重置长运行时 `maybeRecenter()`、`OneWay` 包络与 `fixed_delay` 更新、`Param<TICSyncSnapshot>`、跨进程 `fork()` `Blackboard` 共享以及 `SEAMSynchronizer` 联动。 |
| [test_lifecycle.cpp](../../test/test_lifecycle.cpp) | 五态 `core::Lifecycle` 状态转移、16 字节 `LifecycleSnapshot` POD 布局不变式、受 `initialized` 门控的 `Shutdown` 与 `Recover`、回调拒绝与异常捕获（`rethrowIfException()`）、状态转移观察者、零堆分配同实例重入守卫、跨实例嵌套切换、非阻塞 `tryTransition()` 锁竞争 `Busy` 返回、析构零回调保证及多线程无锁快照读取。 |
| [test_node.cpp](../../test/test_node.cpp) | `Node` 与 `LifecycleService` 线缆载荷编译期契约（8 字节请求 / 24 字节应答）、层级节点名校验与 `resolveName()`、子类与回调驱动生命周期、`onInit()` 与 `onAfterInit()` 失败门控、有序 `enterSafeState()` / `onError()` 执行与异常保留、析构零回调、`step()` 门控、`NodeStats` 耗时统计与异常故障切换、`YAMLConfig` 与 `Logger` 挂载（含按标签覆盖）、直接成员持有 `Publisher` / `Subscriber`、本地与多进程 `fork()` `LifecycleService` + `WaitSet` 控制及多线程并发统计/快照读取。 |
| [test_executor.cpp](../../test/test_executor.cpp) | 编译期 `Executor` 类型特征、`Executor::Ptr`、`Logger::Ptr` 与 `toString()` 格式化；冷路径配置、容量上限（`kMaxGroups`、`kMaxWaitEntries`）、`PeriodicTimer`、`isSelfDriven()` 与运行期篡改校验；两阶段启动顺序及回滚；逆序关闭与 `Node::Ptr` 析构顺序；零额外线程内联 `spin()`（多频率相位网格、`priority_order`、O(1) 超时跳过、`spin_tail`、内联 `PeriodicTimer`）；合并/信号量 `Event` 与原始 `pipe2()` fd 触发；内联与独立维护通道 `LifecycleService` 及 `addMaintenance()`（含 `fork()` 跨进程控制）；多组线程隔离（`getTID()`、`CPUSet`、线程名）与自驱动 `Supervised` 节点巡检；`FaultPolicy`（`Isolate` 含 `Recover`、`StopGroup`、`ShutdownAll`）；`requestStop()` 快速唤醒（保留 `errno` 及 `SIGUSR1`）；`ExecutorGroupStats`、`resetStats()`、多线程并发读取、并发 `stop()` 与工作线程自调用 `stop()`。 |
| [test_rt_node.cpp](../../test/test_rt_node.cpp) | 自驱动 `RTNode` 编译期特征（`isSelfDriven() == true`）、参数校验、工作线程生命周期（`initialize()`/`start()`/`stop()`/`fault()`/`recover()`/`shutdown()`）、`onInit()` 前置工作线程准备与初始化失败回滚、`tick()` 内自调用 `shutdown()` 延迟清理及外部回收、`RTNodeStats` 与 `resetRTStats()`、10 秒长周期下 `stop()` 即时唤醒、回调驱动模式析构零回调、高频 `stop()`/`start()` 切换不卡顿以及 `Executor` `ExecMode::Supervised` `FaultPolicy` 联动。 |
| [test_namespace_facade.cpp](../../test/test_namespace_facade.cpp) | 统一聚合门面头文件（`miniawarch/miniawarch.hpp`）、OSAL/HAL/utils/comm/core（含 `Param`、`ParamValueCpt`、`TICSync`、`TICSyncMode`、`TICSyncState`、`TICSyncUpdateStatus`、`TICSyncOption`、`TICSyncStats`、`TICSyncSnapshot`、`CounterUnwrapper`、`RTNode`、`RTNodeOption`、`RTNodeStats`、`TransformEdgeSnapshot`、`UART`、`GPIO`、`SPI`、`PWM`、`resolveUSBTTY`、`queryGPIOChipInfo`、`queryGPIOLineInfo`、`findGPIOLineByName`、`ServiceServer`、`ServiceClient`、`PendingCall`、`Lifecycle`、`Node`、`NodeOption`、`NodeStats`、`LifecycleService`、`Executor`、`ExecutorOption`、`ExecGroupOption`、`NodeExecOption`、`ExecMode`、`WaitStrategy`、`FaultPolicy`、`ExecutorGroupStats`、`Logger::Ptr`、`TCPAppender` 与 `TCPLogFormat`）在 `mar::` 下的编译期与运行期一跳导出、统一 `mar::tf::` 本地与共享内存坐标变换，以及 `mar::urdf::` 别名与 `mar::tf::`（`Link`、`Joint`、`Rotation`）无冲突共存。 |
| [test_zenoh.cpp](../../test/test_zenoh.cpp) | `miniawarch/miniawarch.hpp` 远程门面导出、编译期 `ZenohPayloadType` 推导与 `BasePublisher`/`BaseSubscriber` 概念检查、`ZenohSession` 生命周期/`loan()`/`getZID()`、双会话回环 `RawPOD`、FlatBuffers `mar::msg::LogT`（工作区溢出、规范编码、损坏字节校验）、借用 `MemPool::ReadHandle` 零反序列化转发、`RawVariable`、分片 `ByteVector`、`UTF8String`、`Latest`/`Sequential` 拉取策略、通配符回调推送以及回调线程延迟 `close()`、订阅者与会话销毁安全。 |

[GitHub Actions](../../.github/workflows/ci.yml) 在每次向 `main` 推送或提交 Pull Request 时，在 `ubuntu-22.04` 与 `ubuntu-24.04` 上运行 GCC（`release`、`debug`、ASan + UBSan、ThreadSanitizer）、Clang 18、`aarch64` 交叉编译、GCC/Clang 独立头文件自包含检查、GCC/Clang 跨编译器 IPC 契约互操作以及 CMake/`pkg-config` 安装消费验证。

## 下一步

- [miniAWARCH 项目概览](../README.zh_CN.md)
- [产品需求文档](../PRD.zh_CN.md)
- [开发环境配置指南](../DEV_SETUP.zh_CN.md)
- [贡献指南](../../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.zh_CN.md)
