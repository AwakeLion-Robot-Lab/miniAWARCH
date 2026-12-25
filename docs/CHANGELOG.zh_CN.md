# 更新日志

[English](../CHANGELOG.md) | 简体中文

本项目的所有重要变更都会记录在此文件中。

本文件遵循 [Keep a Changelog](https://keepachangelog.com/zh-CN/1.1.0/) 格式，项目版本遵循[语义化版本](https://semver.org/lang/zh-CN/)规范。

## [未发布]

### 新增

- 支持本地共享内存发布者与订阅者，覆盖小载荷内联传输、定长或变长共享内存帧，以及支持原地校验的 FlatBuffers 表格。
- 新增层级共享内存黑板（`comm/blackboard` 中的 `Blackboard`），支持创建期静态键表冻结（`add()` / `create()`）、仅可移动独立文件描述符、首次写入惰性单槽 Linux OFD 写锁与 `releaseWrite()`、`slot_ctrl_t` 双缓冲槽位、无锁零堆分配读取（`get()`、`getVersion()`、`has()`、`isExpired()`）、单键单调时钟过期判定、父子黑板别名转发与崩溃恢复。
- 新增按序消费保留样本的 `ReceivePolicy::Sequential`、报告序列号、跳过提交数与重连事件的 `ReceiveInfo`，以及单订阅者遗漏计数 `getMissedCount()`。
- 新增多通道同步器：`SEAMSynchronizer`（通过 `setMaxBuffered()` 与 `setMaxPendingSpan()` 约束缓冲深度与时间差跨度）和 `LatestTimeSynchronizer`（通过 `setPivotTimeout()` 与 `setMaxAge()` 驱动高频枢轴通道同步）。
- 新增构建期 Schema 代码生成规则 `miniawarch.flatbuffers` 与 `miniawarch-comm-msgs` 内置标准消息（`Header`、`Imu`、`Servo`、`Log`）。
- 在 `osal/thread` 中新增析构自动回收的实时线程（`Thread`），支持零堆分配启动、Linux 调度策略、CPU 亲和性掩码（`CPUSet`）、缺页统计与进程内存锁定（`lockProcessMemory()` / `unlockProcessMemory()`）。
- 在 `osal/event` 中新增事件通知（支持合并与信号量两种模式的 `Event`，提供跨进程传递、异步信号安全唤醒与单调时钟超时等待）以及固定容量零堆分配等待集（`WaitSet`）。
- 在 `osal/time` 中新增单调时钟与墙上时钟时间类型、报告抖动与错过拍数的锁相周期定时器，以及秒表计时器。
- 新增具备值语义的 YAML 1.2 配置模块（`YamlConfig`），提供严格类型点路径访问、`std::optional` 查询、只读根节点查看与防断电原子保存。
- 新增带溢出检查的字节对齐与二次幂容量工具函数，以及支持 x86_64 与 AArch64 硬件加速的流式和单次 CRC 计算。
- 新增仓库内 [Agent Skills](../skills/README.md)（`miniawarch-explore`、`miniawarch-design-module`、`miniawarch-rt-review`、`miniawarch-docs-sync` 与 `miniawarch-paper-figures`），用于源码导读、模块设计、实时代码审查、双语文档同步与论文级指标图表绘制。
- 新增覆盖 OSAL、基础工具、本地共享内存通信、层级黑板、生成消息与多通道同步器的 GoogleTest 测试套件，并在 Ubuntu 22.04 与 24.04 的 Release、Debug 及 ASan/UBSan 构建下完成验证。

### 变更

- 将 `SEAMSynchronizer` 与 `LatestTimeSynchronizer` 统一收敛至 `BaseSynchronizer`，支持生成时间戳访问器与直接轮询订阅者。
- 将变长容量发布者构造函数统一为 `(topic, capacity, depth)`，并在附着阶段强制校验布局、类型、容量与序列化器契约。
- 更新共享内存话题、`PacketBuffer` 与 `MemPool`，在附着时校验布局与类型元数据并支持最多 62 个并发池订阅者；布局变更后需同步重新编译并重启共享同一话题的全部进程。
- 将 `MemPool` 与 `PacketBuffer` 切换为仅可移动句柄以跟踪槽位代数与字节范围，为队列补充容量取整溢出检查，并将顺序锁载荷拷贝迁移至原子字节访问。
- 在异步日志中将关键级别事件与常规日志分流，通过 `getStats()` 暴露丢弃与完成计数，并在同步模式下跳过异步队列分配。
- 通过 `xmake install` 导出公共头文件、生成消息头文件、CMake 组件与 `pkg-config` 元数据，并在交叉编译期间在宿主机运行 Schema 生成工具。
- 在 `osal`、`utils` 与 `comm` 中统一公开访问器与修改器命名为显式 `get*` / `set*` 前缀（保留 `osal/time.hpp` 的 `std::chrono` 风格接口，并将身份查询统一为 `getID()` / `getFileID()`）。
- 跨模块统一配置结构体与访问器命名为单数 `Option`（`ThreadOption` 配合 `this_thread::setOption()` / `getOption()`、`RateOption` 配合 `setRateOption()` / `getRateOption()` 与 `Logger::Option`）。
- 新增共享内存字节范围阻塞加锁 `SHM::lockRange()`，将原始纳秒构造统一为 `fromNanoseconds()` 并为 `Duration` 提供浮点单位访问器，将事件就绪检查统一为 `Event::valid()` 与 `WaitResult::status`。
- 重组文档结构，拆分为[开发环境配置](DEV_SETUP.zh_CN.md)、[产品需求文档](PRD.zh_CN.md)以及覆盖 `osal`、`utils`、`comm-ipc` 与 `comm-synchronizer` 的模块化[设计文档总览](design/README.zh_CN.md)。

### 移除

- 移除草案 `imu.proto` 与 `servo.proto` Schema（已由 [FlatBuffers Schema](../include/miniawarch/comm/msg/) 替代）。
- 移除未使用的 `maths/pid.hpp` 与 `maths/rt_eigen.hpp` 头文件、过时硬件架构图以及 EasyLogger 设计草案。

### 修复

- `SHM` 遇到非法 `SHMOpenMode` 时立刻抛出 `std::invalid_argument`，对被信号中断的共享内存打开与调整大小操作执行重试，并在 32 位与 64 位目标上防护文件大小转换溢出。
- `osal/time` 的 `toTimespec()` 在 32 位目标上安全钳位时间戳；`YamlConfig::save()` 在文件写入无进展时立即报错失败。
- `Subscriber::tryReconnect()` 可在发布者反复重启后重新附着存活订阅者，同时未释放的读句柄继续保持旧映射可读。
- `Publisher::cleanupDeadSubscribers()` 可回收已终止订阅者遗留的槽位引用，同时不影响存活订阅者持有的帧。
- 修复单路同步器输入停滞导致的池槽位耗尽问题：`SEAMSynchronizer` 为活跃写入者预留池余量，双槽位池在 `trySync()` 与 `syncAll()` 的每轮检查中释放未匹配句柄。
- 修复按序读取遇到并发覆写时的处理逻辑，重试最旧保留样本并在保留帧暂时不可用时维持游标位置。
- 修复 `LatestTimeSynchronizer` 在初始化或频率切换期间最快输入停滞时的枢轴通道切换问题，并对延迟到达样本严格执行最大样本年龄过期检查。

[未发布]: https://github.com/AwakeLion-Robot-Lab/miniAWARCH/commits/main
