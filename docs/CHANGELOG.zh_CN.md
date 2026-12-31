# 更新日志

[English](../CHANGELOG.md) | 简体中文

本项目的所有重要变更都会记录在此文件中。

本文件遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/) 格式，项目版本遵循[语义化版本](https://semver.org/lang/zh-CN/)规范。

## [未发布]

### 新增

- 支持本地共享内存发布者与订阅者，覆盖小载荷内联传输、定长或变长共享内存帧，以及支持原地校验的 FlatBuffers 表格。
- 新增无中心代理进程的本地请求应答服务（`comm/ipc/service` 中的 `ServiceServer`、`ServiceClient`、`PendingCall`、`ServiceResult`、`ServiceError`、`RetryConfig`、`ServiceEmpty`、`ServicePeerInfo`、`ServicePayloadCpt` 与 `ServiceSpecCpt`，一跳导出至 `mar::` 并纳入 `miniawarch/miniawarch.hpp`），支持定长 POD 与 FlatBuffers 载荷、编译期契约校验、单描述符 `WaitSet` 集成、同步调用（`call()`）、可选调用（`callOptional()`）、指数退避重试（`callResilient()`）与流水线异步调用（`callAsync()`）、内核鉴权对端凭据查询，以及服务进程终止后自动回收地址（线缆协议与传输细节见[通信 IPC 设计](design/comm-ipc.zh_CN.md)）。
- 新增基于 `zenoh-pico 1.10.2` 的浅层远程通信封装（`miniawarch-comm-web`，命名空间 `mar::comm::web` 并导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`）：提供 `ZenohSession`、`ZenohPublisher<MsgT>` 与 `ZenohSubscriber<MsgT>`，支持编译期 `ZenohPayloadType` 分派（`FlatBuffers`、`RawPOD`、`RawVariable`、`ByteVector`、`UTF8String`）、覆盖类型值、借用 `MemPool::ReadHandle` 零反序列化转发、精确字节跨度、UTF-8 文本视图及可选附件的统一 `publish()`，以及拉取（`Latest` / `Sequential`）与通配符回调推送模式（详见[通信 IPC 设计](design/comm-ipc.zh_CN.md)）。
- 在 `utils/logger` 中新增非阻塞 POSIX TCP 远程日志推送输出端（`TCPAppender` 与 `TCPLogFormat`，导出至 `mar::`），支持零堆内存分配 RFC 8259 NDJSON（`JSONLine`）与 `PlainText` 格式化、防对端断开中断进程的低延迟发送、构造期多地址预解析、有界连接与发送超时以及限频自动重连（底层套接字细节见[基础工具层设计](design/utils.zh_CN.md)）。
- 在 `miniawarch-core` 中新增确定性五态节点生命周期状态机（`Lifecycle`、`LifecycleState`、`LifecycleTransition`、`LifecycleSnapshot`、`TransitionResult`、`TransitionStatus`，命名空间 `mar::core` 并导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`），支持无等待无撕裂快照读取、初始化门控的关闭与恢复、回调异常捕获、状态转移观察者、非阻塞 `tryTransition()` 与零堆分配同实例重入守卫（详见[核心运行时设计](design/core.zh_CN.md)）。
- 在 `miniawarch-core` 中新增可组合基础节点（`Node`、`NodeOption`、`NodeStats`、`LifecycleCommand`、`LifecycleService`、`LifecycleServiceRequest`、`LifecycleServiceResponse` 与 `toString(LifecycleCommand)`，命名空间 `mar::core` 并导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`），在 `Lifecycle` 之上提供虚函数生命周期钩子与回调构造、先于 `onError()` 执行的有序 `enterSafeState()` 安全停机、零堆内存分配的 `step()` 步进与 `NodeStats` 耗时统计、层级 `resolveName()`、可选不可变 `YAMLConfig` 与非持有 `Logger*`、受保护运行时扩展钩子以及可接入 `WaitSet` 的可选本地进程间 `LifecycleService`（详见[核心运行时设计](design/core.zh_CN.md)）。
- 在 `miniawarch-core` 中新增静态多执行组调度与生命周期编排器（`Executor`、`ExecutorOption`、`ExecGroupOption`、`NodeExecOption`、`ExecMode`、`WaitStrategy`、`FaultPolicy`、`ExecutorGroupStats` 与 `toString(ExecMode/WaitStrategy/FaultPolicy)`，命名空间 `mar::core` 并导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`，并在 `utils/logger` 中新增 `Logger::Ptr`），支持借用 `Node&` 与转移所有权 `Node::Ptr` 注册、单核零额外线程内联 `spin()`、多核独立 `osal::Thread` 执行组（`WaitSet` 多频率与事件复用以及支持可选 `spin_tail` 的 `PeriodicTimer` 单频循环）、显式 `Event` 与原始 fd 触发、承接 `LifecycleService`、用户维护回调与 `Supervised` 自驱动节点巡检的非实时维护通道、带回滚的两阶段启动、逆序停机与持有节点逆序析构、异步信号安全 `requestStop()`、显式 `FaultPolicy`（`Isolate`、`StopGroup`、`ShutdownAll`）以及缓存行隔离的按组耗时与缺页统计（详见[核心运行时设计](design/core.zh_CN.md)）。
- 新增层级共享内存黑板（`comm/blackboard` 中的 `Blackboard`），支持创建期静态键表冻结（`add()` / `create()`）、仅可移动独立文件描述符、崩溃可恢复的按槽写锁与 `releaseWrite()`、双缓冲按槽存储、无锁零堆分配读取（`get()`、`getCount()`、`has()`、`isExpired()`）、预解析直接槽位句柄（`resolve()` / `SlotHandle` / `SlotSnapshot` / `readIfChanged()`）、单键单调时钟过期判定、父子黑板别名转发与崩溃恢复。
- 基于 `eigen 5.0.1` 与 `manif 0.0.5` 新增编译期连续内存坐标变换树（`utils/tf_traits`），遵循 ROS REP-0103、REP-0105 与 Hamilton `(w, x, y, z)` 约定，提供 POD 原语（`Translation`、带 `inverse()`/`rotate()`/`operator*` 的 `Rotation`、带 `normalized()`/`inverse()`/`operator*` 的 `Transform` 以及无填充 `StampedTransform`）、CRTP `Link::Pose`、`FixedJoint` 与 `DynamicJoint`、`TransformTree`、`TransformTreeView`、编译期 `LCAT` 遍历、POD 多跳直接合成与按需 `manif::SE3` 构造、`float`/`double` 混合精度提升以及多树 `lookupTransform()` / `lookupSE3()` / `cast()`。
- 在 `comm/tf` 中基于按边分槽 `Blackboard` 新增跨进程共享内存坐标变换（`BaseTransform`、`StaticTransform`、`DynamicTransform`）与 `noexcept` 混合源 `tryLookupTransform()` / `tryLookupSE3()` / `tryCast()`，支持全量与子集附着、父子层级绑定、按边崩溃可恢复写权隔离、带前移单位四元数校验与两阶段无分支合成的计数短路增量同步、按路径过期判定及双语流水线架构图示（`docs/assets/diagrams/comm-tf-pipeline*.svg`）。
- 新增按序消费保留样本的 `ReceivePolicy::Sequential`、报告序列号、跳过提交数与重连事件的 `ReceiveInfo`，以及单订阅者遗漏计数 `getMissedCount()`。
- 新增多通道同步器：`SEAMSynchronizer`（通过 `setMaxBuffered()` 与 `setMaxPendingSpan()` 约束缓冲深度与时间差跨度）和 `LatestTimeSynchronizer`（通过 `setPivotTimeout()` 与 `setMaxAge()` 驱动高频枢轴通道同步）。
- 新增跨时钟域硬件时钟同步器（`comm/ticsync` 中的 `TICSync`、`TICSyncMode`、`TICSyncState`、`TICSyncUpdateStatus`、`TICSyncOption`、`TICSyncStats`、`TICSyncSnapshot`、`CounterUnwrapper` 与 `toString()` 重载，归属目标 `miniawarch-comm-ipc`，命名空间 `mar::comm` 并一跳导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`），以零堆内存分配路径将外部独立时间戳映射至本地单调时钟，支持三元组与四元组双向探测（附带确定性误差边界）及带可标定固定物理延迟的单向被动流、无符号硬件计数器解回绕、跨越温漂与远端重启及长时间运行的连续跟踪，以及经 `Param<T>` 与 `Blackboard` 共享的无锁快照（详见[多通道与跨时钟域同步器设计](design/comm-synchronizer.zh_CN.md)）。
- 新增构建期 Schema 代码生成规则 `miniawarch.flatbuffers`（支持跨目录 Schema 引用）与 `miniawarch-comm-msgs` 内置标准消息（`Header`、`Imu`、`Servo`、`Log`、`TransformBatch`）。
- 在 `miniawarch-al` 中新增零第三方库依赖的通用 Linux 硬件抽象层（`hal/uart`、`hal/gpio`、`hal/spi`、`hal/pwm`，命名空间 `mar::hal` 并一跳导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`）：非阻塞 `UART` 支持任意波特率、原始二进制收发、独占锁、`WaitSet`/`Executor` 描述符接入与 USB 串口发现（`resolveUSBTTY()`）；字符设备 v2 `GPIO` 支持最多 64 路原子位图、消抖/上下拉/驱动模式/低电平有效、运行期 `setConfig()`、单调时钟边沿事件与芯片/引脚元数据查询；`SPI` 支持单段与最多 16 段零堆原子批量传输（`transfer()`、`transferBatch()`、`write()`、`read()`、`writeThenRead()`）；`PWM` 支持幂等通道导出与就绪轮询、安全初始化与周期/占空比更新顺序、预打开持久描述符零堆更新以及关闭时默认安全停用输出（内核 uAPI 细节见 [OSAL 与 HAL 设计](design/osal.zh_CN.md)）。
- 在 `osal/thread` 中新增析构自动回收的实时线程（`Thread`），支持零堆分配启动、Linux 调度策略、CPU 亲和性掩码（`CPUSet`）、缺页统计与进程内存锁定（`lockProcessMemory()` / `unlockProcessMemory()`）。
- 在 `osal/event` 中新增事件通知（支持合并与信号量两种模式的 `Event`，提供跨进程传递、异步信号安全唤醒与单调时钟超时等待）以及固定容量零堆分配等待集（`WaitSet`）。
- 在 `osal/time` 中新增单调时钟与墙上时钟时间类型、报告抖动与错过拍数的锁相周期定时器，以及秒表计时器。
- 新增具备值语义的 YAML 1.2 配置模块（`YAMLConfig`），提供严格类型点路径访问、`std::optional` 查询、只读根节点查看与防断电原子保存。
- 新增基于 `tinyxml2 11.0.0` 的仅头文件 URDF 1.0 XML 解析器（`utils/urdf_parser`，命名空间 `mar::utils::urdf`，别名为 `mar::urdf`），提供 `Model::fromString()` 与 `Model::fromFile()`、快速失败树拓扑校验（重复名称、未定义引用、多根与环路）、弱引用父连杆回指、独立 `parsePose()`/`parseTwist()`/`parseSensor()`/`parseModelState()`/`parseDouble()` 辅助函数，以及接入 `mar::utils::Logger`（标签 `"urdf"`）的诊断输出。
- 新增带溢出检查的字节对齐与二次幂容量工具函数，以及支持 x86_64 与 AArch64 硬件加速的流式和单次 CRC 计算。
- 新增仓库内 [Agent Skills](../skills/README.md)（`miniawarch-explore`、`miniawarch-design-module`、`miniawarch-rt-review`、`miniawarch-docs-sync` 与 `miniawarch-paper-figures`），用于源码导读、模块设计、实时代码审查、双语文档同步与论文级指标图表绘制。
- 在 `benchmark/` 与 `docs/assets/diagrams/` 中新增多框架 IPC 延迟、序列化、内存占用、泄漏、崩溃恢复与内存压力基准测试套件（`S1`–`S5` 涵盖 `Blackboard` `SlotHandle` 直接读、`readIfChanged()`、直接写与 4 层别名句柄；`M0`–`M5` 涵盖针对 `SlotHandle` 与 `Lifecycle` 的 `M2b` Sanitizer 验证）及裸机 Linux HAL 外设基准测试套件（`H0`–`H5` 将 `UART`、`GPIO`、`SPI` 与 `PWM` 对标 `libgpiod v2.3.2`、`c-periphery v2.5.2`、`Asio 1.32.0` 与原始内核接口并附带 `ASan/LSan/UBSan` 热路径零堆审计）、可复现脚本及汇总 SVG 图表。
- 在 `miniawarch-core` 中新增自驱动实时节点（`RTNode`、`RTNodeOption`、`RTNodeStats`，命名空间 `mar::core` 并导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`），持有独立实时工作线程、支持末尾自旋补偿的可中断周期定时循环与无锁耗时及缺页统计，并在 `Executor` 下以 `ExecMode::Supervised` 受管（详见[核心运行时设计](design/core.zh_CN.md)）。
- 在 `utils/param` 中新增无锁双缓冲经校验实时参数快照（`Param<T>` 与 `ParamValueCpt<T>`，导出至 `mar::`，纳入 `miniawarch/miniawarch.hpp`），支持多写者串行校验、`YAMLConfig` 初值加载与热重载（`fromYAML()` / `tryReloadFromYAML()`）、无锁零堆读取（`read()`、`readIfChanged()`、`tryReadIfChanged()`）以及拒绝更新计数（详见[基础工具层设计](design/utils.zh_CN.md)）。
- 在 `miniawarch-comm-msgs` 中新增内置坐标变换线缆消息 Schema（`comm/msg/tf.fbs`：`mar::msg` 下的 `Vec3`、`Quat`、`TransformEdge`、`TransformBatch`），并在 `comm/tf` 中新增坐标边快照打包辅助函数（`TransformEdgeSnapshot`、`BaseTransform::forEachEdge()`、`appendTransformEdges()`、`packTransformBatch()`）（详见[通信 IPC 设计](design/comm-ipc.zh_CN.md)）。
- 新增仅头文件 URDF 到 TF 桥接模块（`utils/urdf_parser` 中的 `NamedLinkCpt`、`JointKinematics<ScalarT>`、`extractJointKinematics()`、`computeJointTransform()` 与 `makeStaticTreeFromURDF()`，导出至 `mar::urdf` 与 `mar::tf`，配合 `comm/tf` 中的 `StaticTransform::fromURDF()` 并纳入 `miniawarch/miniawarch.hpp`），以及构建期拓扑代码生成工具 `tools/urdf_tf_gen.cpp` 与 XMake 规则 `miniawarch.urdf_tf`（`xmake/rules/urdf_tf.lua`），并由 `test_urdf_tf.cpp` 验证。
- 在 `utils/urdf_parser` 中新增显式 URDF/TF 旋转与位姿转换辅助（`Rotation::fromXYZW()`、`Rotation::fromWXYZ()`、`toTFRotation()`、`fromTFRotation()`、`toTFTransform()`、`fromTFTransform()`），在 `osal/event` 中新增 `WaitSet::setFDEnabled()` / `setEventEnabled()` / `isFDEnabled()` 槽位静音，在 `comm/ipc/publisher` 中新增可选限频自动回收 `Publisher::setAutoReclaimCooldown()`，在 `comm/ipc/service` 中新增单次尝试超时上限与可选超时重试开关（`RetryConfig::attempt_timeout`、`RetryConfig::retry_on_timeout`），并在 `core/executor` 中新增 `ExecGroupOption::page_fault_sample_interval`。
- 扩展 `.github/workflows/ci.yml` 验证矩阵，覆盖 Clang 18、ThreadSanitizer（配合 `.github/tsan-suppressions.txt` 对第三方 `zenoh-pico` 内存栅栏做窄范围抑制）、`aarch64` 交叉编译、零空头文件安装检查、GCC 与 Clang 头文件独立编译、跨编译器 IPC 契约互操作及全组件 CMake/`pkg-config` 下游消费冒烟测试。
- 新增覆盖 OSAL、通用 Linux HAL（`test_hal.cpp`）、基础工具（`test_param.cpp`、`test_urdf_parser.cpp`、`test_yaml_parser.cpp`、`test_crc.cpp`、`test_logger.cpp`）、坐标变换（`test_tf_traits.cpp`、`test_tf.cpp`）、本地共享内存发布订阅与请求应答服务（`test_ipc_pubsub.cpp`、`test_ipc_service.cpp`）、远程 `zenoh-pico` 发布订阅（`test_zenoh.cpp`）、层级黑板、生成消息、多通道与跨时钟域同步器（`test_seam_synchronizer.cpp`、`test_latest_time_synchronizer.cpp`、`test_ticsync.cpp`）与核心生命周期、基础节点、执行器及自驱动实时节点运行时（`test_lifecycle.cpp`、`test_node.cpp`、`test_executor.cpp`、`test_rt_node.cpp`）的 GoogleTest 测试套件。

### 变更

- 将 C++ 根命名空间从 `miniawarch::` 迁移为 `mar::`、FlatBuffers 消息 Schema 命名空间从 `miniawarch.msg` 迁移为 `mar.msg`；将坐标变换置于 `mar::tf::`（`comm/tf` 同时导出到 `mar::comm::` 与 `mar::tf::`），为 `mar::utils::urdf` 提供 `mar::urdf` 别名，将各叶头文件公共符号直接导出至 `mar::`，并提供统一聚合门面头文件（`miniawarch/miniawarch.hpp`）。
- 将固定版本依赖 `eigen` 升级至 `5.0.1`，并统一公共类型、概念、枚举值、常量与方法中的大写缩写命名（`CRC`、`CRC8`..`CRC32C`、`MPMCQueue`、`SPSCQueue`、`YAMLConfig`、`TCPLogFormat::JSONLine`、`LCAT`、`RawPODMessageCpt`、`ZenohPayloadType::RawPOD`/`UTF8String`、`SchedPolicy::FIFO`、`kMaxCPUs`、`getFD()`、`adoptFD()`、`addFD()`、`modifyFD()`、`removeFD()`、`getPID()`、`getTID()`、`getCurrentCPU()`、`getZID()` 及 `encodeTopicSHMName()`）。
- 将 `SEAMSynchronizer` 与 `LatestTimeSynchronizer` 统一收敛至 `BaseSynchronizer`，支持生成时间戳访问器与直接轮询订阅者。
- 将变长容量发布者构造函数统一为 `(topic, capacity, depth)`，并在附着阶段强制校验布局、类型、容量与序列化器契约。
- 更新共享内存话题、`PacketBuffer` 与 `MemPool`，在附着时校验布局与类型元数据并支持最多 62 个并发池订阅者；布局变更后需同步重新编译并重启共享同一话题的全部进程。
- 将 `MemPool` 与 `PacketBuffer` 切换为仅可移动句柄以跟踪槽位代数与字节范围，为队列补充容量取整溢出检查，并将顺序锁载荷拷贝迁移至原子字节访问。
- 在异步日志中将关键级别事件与常规日志分流，通过 `getStats()` 暴露丢弃与完成计数，并在同步模式下跳过异步队列分配。
- 通过 `xmake install` 导出公共头文件、生成消息头文件、CMake 组件与 `pkg-config` 元数据，并在交叉编译期间在宿主机运行 Schema 生成工具。
- 在 `osal`、`utils` 与 `comm` 中统一公开访问器与修改器命名为显式 `get*` / `set*` 前缀（保留 `osal/time.hpp` 的 `std::chrono` 风格接口，并将身份查询统一为 `getID()` / `getFileID()`）。
- 跨模块统一配置结构体与访问器命名为单数 `Option`（`ThreadOption` 配合 `this_thread::setOption()` / `getOption()`、`RateOption` 配合 `setRateOption()` / `getRateOption()` 与 `Logger::Option`）。
- 新增共享内存字节范围阻塞加锁 `SHM::lockRange()`，将原始纳秒构造统一为 `fromNanoseconds()` 并为 `Duration` 提供浮点单位访问器，将事件就绪检查统一为 `Event::valid()` 与 `WaitResult::status`。
- 为 `Blackboard`（`get()`、`isExpired()`、`SlotHandle::read()`、`readWithMeta()`、`readIfChanged()`、`isExpired()`）与 `DynamicTransform`（`syncEdge()`、`syncAll()`、`isEdgeExpired()`、`tryLookupTransform()`、`tryLookupSE3()`、`tryCast()` 与跨树自由函数）提供无参惰性时钟与显式 `now` 双重载，在永不过期与零有效期条目上跳过单调时钟读取，并将缺省 `DynamicTransform::setTransform()` 重载统一为单次单调时钟采样。
- 优化 `SPSCQueue`、`PacketBuffer` 描述符环、`Logger` 工作线程唤醒与 `Blackboard::SlotHandle` 直接槽位访问的 SMP 缓存行隔离与原子内存序（弱内存序设计推演与布局详见[通信 IPC 设计](design/comm-ipc.zh_CN.md)与[基础工具层设计](design/utils.zh_CN.md)）。
- 抽离 `osal/thread` 非模板线程启动辅助、`comm/layout` 共享层级路径校验 `validateTopicPath()`（供 `core/node` 复用）与 `SEAMSynchronizer`、`LatestTimeSynchronizer` 按通道裁剪辅助，并扩充 OSAL、基础工具、通信与核心运行时模块的边界及异常路径单元测试覆盖。
- 重组文档结构，拆分为[开发环境配置](DEV_SETUP.zh_CN.md)、[产品需求文档](PRD.zh_CN.md)以及覆盖 `osal`、`utils`、`comm-ipc`、`comm-synchronizer` 与 `core` 的模块化[设计文档总览](design/README.zh_CN.md)。
- 将可写 `Blackboard::SlotHandle<T>` 收紧为仅可移动（只读句柄保持可拷贝），将 `utils/urdf_parser` 诊断默认改为静默（`nullptr`）避免隐式拉起全局日志线程，将 `SPSCQueue::pop()` 改为移动取出以支持仅可移动类型，将总入口头文件 `miniawarch/miniawarch.hpp` 划归 `miniawarch-core`，为交叉编译拆分宿主机 `flatc` 工具包（`flatbuffers~host`），为 `miniawarch-comm-web.pc` 补齐 `-DZENOH_LINUX` 宏定义，加固 `xmake install` 的 CMake 与可重定位 `pkg-config` 导出，并将未完成占位头文件排除在安装树之外。
- 统一 IPC、内存与 HAL 基准测试套件的对标口径：为 Rust 对标程序启用本机指令集优化（`RUSTFLAGS="-C target-cpu=native"`），在 `iceoryx2` 与 `HORUS` 中拉齐队列深度（`8`）、自旋等待、合规按页触达与循环外序列化准备，并在 HAL 基准中引入抵消动态调频偏差的交替轮次调度、CPU 频率预热、面向 H1/H3/H5 定频循环的 `--fifo` 选项、句柄与构造期堆分配拆分审计以及零额外堆分配的 `libgpiod` C 生命周期夹具。
- 更新 [CONTRIBUTING.md](../CONTRIBUTING.md) 与全仓头文件、工具及测试中的 `#include` 分组注释规范以按外部库逐一标注，统一 `utils` 命名空间简介，调整浅色与深色 Logo 文字对比度，并在致谢中补充 `Eigen`、`FastTF` 与 `manif`。

### 移除

- 移除按层拆分的聚合头文件 `include/miniawarch/osal.hpp`、`include/miniawarch/utils.hpp` 与 `include/miniawarch/comm.hpp`（已统一收拢至 `include/miniawarch/miniawarch.hpp`）。
- 移除草案 `imu.proto` 与 `servo.proto` Schema（已由 [FlatBuffers Schema](../include/miniawarch/comm/msg/) 替代）。
- 移除未使用的 `maths/pid.hpp` 与 `maths/rt_eigen.hpp` 草案头文件、空占位 `comm/ipc/rt_publisher.hpp` 与 `comm/ipc/rt_subscriber.hpp`、过时硬件架构图以及 EasyLogger 设计草案。

### 修复

- `SHM` 遇到非法 `SHMOpenMode` 时立刻抛出 `std::invalid_argument`，对被信号中断的共享内存打开与调整大小操作执行重试，并在 32 位与 64 位目标上防护文件大小转换溢出。
- `osal/time` 的 `toTimespec()` 在 32 位目标上安全钳位时间戳；`YAMLConfig::save()` 在文件写入无进展时立即报错失败。
- `Subscriber::tryReconnect()` 可在发布者反复重启后重新附着存活订阅者，同时未释放的读句柄继续保持旧映射可读。
- `Publisher::cleanupDeadSubscribers()` 可回收已终止订阅者遗留的槽位引用，同时不影响存活订阅者持有的帧。
- 修复单路同步器输入停滞导致的池槽位耗尽问题：`SEAMSynchronizer` 为活跃写入者预留池余量，双槽位池在 `trySync()` 与 `syncAll()` 的每轮检查中释放未匹配句柄。
- 修复按序读取遇到并发覆写时的处理逻辑，重试最旧保留样本并在保留帧暂时不可用时维持游标位置。
- 修复 `LatestTimeSynchronizer` 在初始化或频率切换期间最快输入停滞时的枢轴通道切换问题，并对延迟到达样本严格执行最大样本年龄过期检查。
- 修复 `Blackboard::readWithMeta()` 与 `isSlotExpired()` 在校验双缓冲一致性后的提交计数复核，防止高并发双缓冲回绕时将新缓冲区内容绑定到旧提交计数。
- 修复 `utils/tf_traits` 中 `TransformTree::forEach()` / `forEachModified()` 的类外约束匹配以及断开坐标系查询的 SFINAE 替换，兼容 Clang 18 与 GCC 13 严格编译。
- 修复 `Logger::flush()` 在检查后台线程活跃标志前先读取刷新序号，避免工作线程启动失败或并发退出时遗漏唤醒信号；同步加固 `Logger` 移除输出端时的并发串行顺序，在跨 `fork()` 后刷新进程与线程标识缓存、跳过无效的跨进程线程回收并拒绝重启继承异步日志（`Logger::start()` 抛出 `std::runtime_error`）；修复 `CRC` AVX-512 核显式零扩展初始 32 位状态，确保 GCC 与 Clang 在 Debug 与 Release 模式下结果一致。
- 为 `Node`、`RTNode` 与 `Executor` 增加无锁静默期屏障以消除在途 `step()` 与并发停机/故障切换的竞态且避免回调自触发死锁，确保 `tick()` 内任意直接故障（`fault()`、`tryTransition(Fault)` 或抛出异常的 `stop()`）均令 `Node::step()` 返回 `false` 且不累加 `tick_count`，将 `RTNode` 工作线程准备前移至 `onInit()` 之前并在失败时自动回滚、在自调用 `shutdown()` 时推迟定时器与线程标识清理并保证外部 `stop()`/`shutdown()` 可靠回收工作线程，支持周期等待即时响应 `requestStop()`、自动静音非运行态原始描述符触发器并在 C++ 直接调用 `recover()` + `start()` 时唤醒纯 `EventDriven` 组、在实时 FIFO/RR 执行组下自动隔离维护线程并默认跳过每拍缺页系统调用；`Lifecycle` 同步捕获状态转移观察者抛出的异常。
- 修复 `UART` 任意波特率配置同时清除输入与输出波特率位以避免收发速率失配；`this_thread::setOption()` 改为按当前剩余可用线程内存余量校验预触页大小；`PeriodicTimer::wait()` 补齐睡眠后被抢占导致的超拍核算。
- 修复 `Subscriber` 构造期校验发布者存活状态拒绝附着僵尸段；`ServiceServer` 补齐非阻塞发送排队与半关闭管线请求排空且消除忙等与超大响应静默丢弃；`ServiceClient::callResilient()` 保留单次完整剩余超时预算并默认关闭超时重试；`ZenohSession`、`ZenohPublisher` 与 `ZenohSubscriber` 同步会话关闭与 FlatBuffers 编码工作区，并在推送回调线程触发 `close()`、句柄销毁或末会话释放时安全延迟清理避免自死锁；`TypeTag` 统一 GCC 与 Clang 下的 FlatBuffers 及内置 IPC 契约标识；`YAMLConfig` 在子树克隆与内存区整理时保留多行块标量样式。

[未发布]: https://github.com/AwakeLion-Robot-Lab/miniAWARCH/commits/main
