# miniAWARCH 分层架构与设计方案

本文档阐述 `miniAWARCH` 的四层单向依赖结构、各模块内部数据流水线、共享内存布局、并发同步机制与测试策略。产品定位、目标运行环境、系统级工程契约与发布路线图见 [产品需求文档](PRD.zh_CN.md)。

## 分层边界与依赖关系

依赖方向自底向上从 `miniawarch-al` 传递至 `miniawarch-core`。`include/miniawarch/` 目录存放通用 Linux 抽象；特定开发板的私有 SDK 适配、引脚定义与机器人控制策略放置在外部适配层或下游应用仓库中。

```mermaid
flowchart TB
    App["下游应用与板级私有适配"]
    Core["miniawarch-core · 规划中：Node、RtNode、Executor、Lifecycle"]
    Comm["miniawarch-comm · layout、Publisher、Subscriber、SeamSynchronizer；阶段一：comm/msg、zenoh-pico"]
    Utils["miniawarch-utils · Align、MpmcQueue、SpscQueue、Seqlock、MemPool、PacketBuffer、Logger、YamlConfig；阶段一：CRC"]
    AL["miniawarch-al · SHM、Time；规划中：Event、RtThread、Linux HAL"]

    App --> Core
    App --> Comm
    Core --> Comm
    Core --> Utils
    Core --> AL
    Comm --> Utils
    Comm --> AL
    Utils --> AL
```

## 操作系统与硬件抽象层 `miniawarch-al`

`miniawarch-al` 层以类型安全的 C++20 接口封装 Linux POSIX 原语。

### 共享内存 `osal/shm`

> [!TIP]
> **模块亮点**
>
> - 发布端结合 `SHMOpenMode` 与文件排他锁管理段生命周期，区分活跃写入竞争与进程异常退出残留。
> - 发布端异常终止后重启可自动清理并重建 `/dev/shm` 段，正在读取旧内存页的存活订阅端继续安全访问既有映射。

[shm.hpp](../include/miniawarch/osal/shm.hpp) 与 [shm_impl.hpp](../include/miniawarch/impl/osal/shm_impl.hpp) 提供模板类 `SHM<SHMType>`，支持三种映射模式：

- `SHMType::Normal`：映射至 `/dev/shm/aw_<name>` 的标准 POSIX 共享内存。
- `SHMType::Persistent`：依托持久文件映射并在系统重启后保留的共享内存。
- `SHMType::Anonymous`：基于 `memfd_create()` 与尺寸封存（`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`）创建、在父子进程之间共享的匿名内存映射。

`isOwner()` 与 `isCreated()` 报告共享内存的所有权与创建状态，`SHMOpenMode` 提供 `CreateExclusive`、`CreateOrRecover` 与 `OpenExisting` 三种打开模式。创建者在调整共享内存大小前获取非阻塞排他文件锁，遇到同名残留段时自动检测原持有进程状态并恢复：`SHMType::Normal` 解绑重建，POSIX 保证存活订阅端的既有映射页继续有效；`SHMType::Persistent` 保留持久化文件数据接管。订阅端使用 `OpenExisting` 映射读取，保证发布端重启恢复顺利完成。

### 时间原语与周期等待 `osal/time`

> [!TIP]
> **模块亮点**
>
> - 为单调时钟与墙上时钟定义独立的 8 字节类型，在编译期隔离两个时钟域。
> - `Duration` 全程采用饱和算术，在 64 位整数边界安全截断。
> - `PeriodicTimer` 自动重试信号中断，超时后以 O(1) 步长锁定绝对相位网格，并通过 `TickInfo` 上报抖动与丢拍数。

![miniAWARCH 实时时钟与周期定时器流水线](assets/diagrams/osal-time-pipeline.zh_CN.svg)

[time.hpp](../include/miniawarch/osal/time.hpp) 与 [time_impl.hpp](../include/miniawarch/impl/osal/time_impl.hpp) 提供面向高频控制与系统计时的时间抽象：

- **8 字节饱和时长 `Duration`**：保存有符号 64 位纳秒整数并满足可平凡复制。加减法、整数倍率缩放以及对最小值取反均在 64 位边界饱和截断。浮点工厂函数 `fromSecondsDouble()` 与 `fromFrequency()` 在取整前校验有限值与双精度可精确表示的整数范围。
- **编译期时钟域隔离**：模板基类 `TimePointBase<Derived>` 派生两个独立的 8 字节类型 `MonotonicTimePoint` 与 `RealtimeTimePoint`，分别对应 `CLOCK_MONOTONIC` 与 `CLOCK_REALTIME`。跨时钟域相减或比较会在编译期直接报错。
- **精确 POSIX `timespec` 互转**：`nsToTimespec()` 在负时间戳下将纳秒字段归一化至 `[0, 999'999'999]`，`timespecToNs()` 对负秒数先向零偏移 1 秒再换算，保证 64 位极值双向无损转换。
- **抗信号中断等待原语**：`sleepUntil()` 基于 `clock_nanosleep` 绝对时间模式等待并在收到 `EINTR` 时重试；`sleepFor()` 计算绝对单调截止时刻后复用 `sleepUntil()`；`spinUntil()` 轮询单调时钟并按架构发出退让指令，ARM/AArch64 执行 `yield`，x86/x86_64 执行 `__builtin_ia32_pause()`。
- **相位锁定 `PeriodicTimer` 与 `Stopwatch`**：`PeriodicTimer` 按固定周期整数倍推进目标唤醒时刻。发生超时时，`wait()` 在 O(1) 时间内计算跳过节拍数并前推至下一网格点，返回包含期望时刻、实际时刻、时间增量与丢拍数的 `TickInfo`，同时累计 `tickCount()` 与 `missedTickCount()`，把降频或告警策略交给上层决定。`Stopwatch` 提供单调耗时测量与基于单次采样的 `lap()` 分段计时。

### 规划中的 OSAL 与通用 Linux HAL 模块

阶段一补齐 `osal/event.hpp` 与 `osal/rt_thread.hpp`，提供事件等待、实时调度优先级、CPU 亲和性绑定、内存锁定与线程调用内存上限配置；阶段三结合 ARM64 目标开发板验证，在 `include/miniawarch/hal/` 中补齐 `gpio.hpp`、`pwm.hpp`、`spi.hpp` 与 `uart.hpp` 通用 Linux 外设驱动抽象。

## 基础工具层 `miniawarch-utils`

`miniawarch-utils` 层提供内存对齐与 2 的幂工具、无锁队列、顺序锁同步机制、跨进程共享内存池、异步日志系统与线程安全 YAML 配置管理。

### 内存对齐、无锁队列、顺序锁同步机制与共享内存池

> [!TIP]
> **模块亮点**
>
> - `utils/align` 统一提供 `kCacheLineSize`、防溢出的 2 的幂与向上对齐计算及地址对齐校验，供 `utils` 与 `comm` 两层复用。
> - `MpmcQueue`、`SpscQueue` 与 `Seqlock` 均采用 2 的幂位掩码寻址与 64 字节缓存行隔离，热路径全程无锁且零堆内存分配。
> - `MemPool` 将空闲编号环与载荷区连续排布在共享内存中，通过单次原子比较交换同时核对槽位代次并更新跨进程引用计数。
> - `WriteHandle` 与 `ReadHandle` 是各进程由本地 `MemPool` 视图结合本进程映射基址构造的私有内存视图对象，离开作用域时自动回收槽位，防止未提交或已读完的槽位泄漏。

![miniAWARCH 无锁队列与顺序锁同步机制](assets/diagrams/utils-lockfree-primitives.zh_CN.svg)

- **`utils/align`**：位于 [align.hpp](../include/miniawarch/utils/align.hpp)，提供 64 字节缓存行常量 `kCacheLineSize`、限定标准无符号整数类型的 `isPow2()` 与 `isPow2Capacity()`、带溢出保护的 `alignUp()` 与 `roundUpPow2()` 以及指针地址校验 `isAligned()`，被无锁队列、共享内存池、控制块、日志原子计数器与主题头部布局直接调用。
- **`MpmcQueue<DataT, Allocator>`**：位于 [mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) 与 [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp)。该有界多生产者多消费者无锁环形队列将容量向上取 2 的幂并用位掩码寻址，每个槽位携带原子序号区分可写入、可读取与复用状态，读写索引位于独立的 64 字节缓存行。编译期校验无锁与无异常赋值属性，并提供 `getWritePosition()` 支持刷新屏障。
- **`SpscQueue<DataT>`**：位于 [spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp) 与 [spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp)。该单生产者单消费者无锁环形队列将读写索引按 64 字节缓存行隔离，支持在对齐原始存储上原地构造与基于 `std::launder` 的显式析构。
- **`Seqlock` 顺序锁同步机制**：位于 [seqlock.hpp](../include/miniawarch/utils/seqlock.hpp)，提供 `seqlock_write()`、`seqlock_read()`、`seqlock_batch_read()` 与基于 C++20 `std::atomic_ref` 的原子拷贝机制。写入端先将槽位序号设为奇数，写入完成后翻转为偶数并递增写入索引；读取端在拷贝前后两次核对偶数序号一致，丢弃被并发覆盖的副本并在落后一圈后自动快进至最新槽位，单次读取最多重试 16 次。该同步机制既服务于小载荷内联环形槽位读写，也负责跨进程发布/订阅交换 `PacketBuffer` 描述符以获取 `MemPool` 句柄。
- **`MemPool`**：位于 [mempool.hpp](../include/miniawarch/utils/mempool.hpp) 与 [mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp)。它在调用方提供的 64 字节对齐内存上依次排布四个区域：记录池尺寸与步长的 `PoolHeader`、存放空闲槽位编号的定长无锁环 `FreeSlotRing`、按 64 字节缓存行隔离并打包代次与引用计数的槽位状态表 `SlotMetaTable`，以及按 64 字节对齐步长排列的载荷存储区 `SlotData`。池对象提供两类可移动句柄：`WriteHandle` 由 `tryAlloc()` 返回，提供 `data()` 与 `as<T>()`，未移交时析构自动归还槽位；`ReadHandle` 由 `tryAcquire()` 返回，提供只读 `data()` 与 `as<T>()`，析构递减引用计数并在归零时将槽位编号推回空闲环。

### 异步日志系统 `utils/logger`

> [!TIP]
> **模块亮点**
>
> - 日志事件采用定长内联结构并按常规与关键双队列分流，实时线程提交全程零堆内存分配，高频常规日志满载时仍保证 `ERROR` 与 `FATAL` 独立传输。
> - 运行时过滤配置通过无锁双缓冲原子切换，热路径无锁读取。
> - `FileAppender` 以定长缓冲聚合写入并在关键级别执行 `fsync()`，兼顾 SD 卡与 eMMC 寿命及崩溃日志持久化。

![miniAWARCH 双队列异步日志流水线](assets/diagrams/utils-logger-pipeline.zh_CN.svg)

[logger.hpp](../include/miniawarch/utils/logger.hpp) 与 [logger_impl.hpp](../include/miniawarch/impl/utils/logger_impl.hpp) 将实时线程中的日志产生路径与终端、闪存写入解耦：

- **定长内联 `LogEvent`**：封装单调与墙上微秒时间戳、线程局部缓存的进程号与线程号、源码位置、单调序号以及固定容量数组 `host_`、`tag_`、`msg_`。事件直接存放在队列槽位中，提交路径零堆内存分配，超长消息截断并标记 `isTruncated()`。
- **双优先级队列**：`VERBOSE` 至 `WARN` 写入 `normal_queue_`，`ERROR` 与 `FATAL` 写入 `critical_queue_`。高频常规日志仅在常规队列内丢弃，后台线程每批次优先排空关键队列。两套队列各自维护 64 字节隔离的原子丢弃计数器。
- **无锁双缓冲运行时配置**：主机名、分标签级别覆盖、标签子串过滤与关键字过滤存放在双槽位配置区中。生产者通过原子引用计数固定活跃槽位无锁读取；修改端在互斥锁保护下等待非活跃槽位读取归零，更新后原子切换活跃槽位。
- **单次构造提交与确定性启停**：`LOG_*`、`LOG_PRINTF_*` 与 `LOG_FMT_*` 宏在编译期消除低于阈值的日志调用，并在格式化参数求值前检查全局开关与级别。提交路径就地构造事件并经原子准入状态计数；`stop()` 关闭准入后等待在途生产者退出，随后排空两套队列、回收工作线程并刷新所有输出端。`flush()` 记录写入位置并借助 C++20 原子等待机制确认历史事件全部输出。
- **面向闪存优化的输出端**：`BaseAppender` 按位掩码与可选 ANSI 着色格式化日志；`ConsoleAppender` 直接写入标准输出、标准错误或串口描述符；`FileAppender` 通过定长缓冲区聚合写入，按 `<path>` 至 `<path>.N-1` 执行体积轮转，并在 `flush()` 或达到同步级别时调用 `fsync()` 持久化写入磁盘。模块同时提供 `hexdump()` 与 `AssertHook`。

### YAML 配置管理 `utils/yaml_parser`

> [!TIP]
> **模块亮点**
>
> - `fromFile()` 与 `reload()` 先在独立临时解析树完成全量校验再原子切换，配置文件损坏时原有生效参数保持完整。
> - `save()` 依次执行同目录临时文件写入、`fsync()`、`rename()` 与父目录 `fsync()`，防止写入中途断电造成配置截断。
> - `onChange()` 在释放独占锁后再触发回调，支持回调内部安全重入读写与注销监听。

![miniAWARCH 线程安全 YAML 配置与热更新流水线](assets/diagrams/utils-yaml-pipeline.zh_CN.svg)

[yaml_parser.hpp](../include/miniawarch/utils/yaml_parser.hpp) 与 [yaml_parser_impl.hpp](../include/miniawarch/impl/utils/yaml_parser_impl.hpp) 基于 `rapidyaml 0.16.0` 提供线程安全的强类型配置读写能力：

- **读写分离锁与点分路径导航**：内部通过 `std::shared_mutex` 支持多线程并发读取与独占修改。点号分隔路径（例如 `sensors.imu.0.rate_hz`）可导航嵌套映射与序列索引，写入时自动补齐中间映射节点并校验序列下标范围。
- **严格类型转换**：`get<T>()` 与 `set<T>()` 支持布尔值、有符号与无符号整数、浮点数（含 `.inf`、`-.inf` 与 `.nan`）、`std::string`、`std::vector<T>` 与 `std::array<T, N>`。非法格式与数值越界立即抛出异常。
- **强异常安全加载与热重载**：`fromFile()` 与 `reload()` 先在独立临时树中完成整文件读取与解析，验证通过后再构造实例或持有独占锁交换状态。
- **防断电损坏原子保存**：`save()` 先在目标文件同目录写入临时文件并调用 `fsync()`，随后以 POSIX `rename()` 原子替换目标文件并对父目录执行 `fsync()`。
- **锁外重入安全变更通知**：`onChange()` 与 `offChange()` 按键前缀监听值变更。模块在独占锁内复制匹配回调快照，释放锁后再逐一调用，回调内部可以安全读写配置或注销监听。阶段二配套双原子缓冲无锁快照原语，将已校验参数结构体同步至实时控制循环。

### 规划中的校验与数学工具

阶段一在 `utils/crc.hpp` 中补齐循环冗余校验工具；阶段二在 `utils/eigen.hpp` 与 `utils/tf.hpp` 中补齐固定维度 SIMD 线性代数与刚体位姿变换工具。

## 通信层 `miniawarch-comm`

`miniawarch-comm` 层在 `osal/shm`、`utils/seqlock`、`utils/mempool` 与 `utils/packet_buffer` 之上构建本地共享内存主题通信与标准消息定义。

### 双通道共享内存 IPC

> [!TIP]
> **模块亮点**
>
> - 以 64 字节（单条处理器缓存行宽度）为编译期分界自动分流：不超过 64 字节的消息使用 `/dev/shm` 内联顺序锁环，超过 64 字节的消息使用 `PacketBuffer` 与 `MemPool` 零拷贝池。
> - `PacketBuffer` 与 `MemPool` 在各进程中作为映射于同一共享物理内存的本地视图协作运行：跨进程在三缓存行控制块中仅交换 24 字节纯整数描述符，各进程结合本地映射基址构造私有 `WriteHandle` 与 `ReadHandle` 视图对象，经各自页表并发零拷贝访问同一物理内存页。
> - 大载荷路径对外提供 `tryLoan()`、`publish()` 与 `tryBorrow()` 接口，晚接入订阅端以 O(1) 步长读取最新已提交帧。

[layout.hpp](../include/miniawarch/comm/layout.hpp)、[base_publisher.hpp](../include/miniawarch/comm/base_publisher.hpp)、[base_subscriber.hpp](../include/miniawarch/comm/base_subscriber.hpp)、[packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp)、[publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp) 与 [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) 实现基于 POSIX 共享内存的单写入端多读取端最新帧广播，并由 CRTP 基类 `BasePublisher<Derived, MsgT>` 与 `BaseSubscriber<Derived, MsgT>` 统一持有公共逻辑主题名 `topic_` 及静态发布订阅分发接口，支撑共享内存 IPC、实时通道与远程桥接子类复用。

![miniAWARCH 共享内存跨进程通信流水线](assets/diagrams/comm-ipc-pipeline.zh_CN.svg)

处理器每次以 64 字节缓存行为单位从主存加载数据；不同核心高频读写同一缓存行中的变量会反复触发缓存失效。通信层因此以 64 字节作为缓存行隔离基准与编译期双通道分界：`sizeof(MsgT) <= 64` 字节的消息使用 `/dev/shm` 内联顺序锁环，`sizeof(MsgT) > 64` 字节的消息使用 `PacketBuffer` 与 `MemPool` 零拷贝共享内存池。

大载荷通道按六个步骤在多个独立进程之间完成零拷贝传输：

1. **申请可写槽位**：发布端调用 `Publisher<MsgT>::tryLoan()`，经 `PacketBuffer::tryReserve()` 与 `MemPool::tryAlloc()` 从空闲环取出槽位编号，递增该槽位代次并将引用计数设为 1，返回 `MemPool::WriteHandle`。内存池满载时在独立缓存行递增 `dropped_` 并返回空结果。
2. **原地写入载荷**：发布端通过 `handle.as<MsgT>()` 或 `handle.data()` 将消息写入本地虚拟地址，由进程页表映射到 `/dev/shm` 对应的物理内存页。
3. **顺序锁发布描述符**：发布端调用 `publisher.publish(std::move(handle))`，经 `PacketBuffer::commit()` 通过顺序锁更新 24 字节最新帧描述符并推进发布进度，同时接管最新帧句柄并自动释放上一帧的写入占用。未提交的 `WriteHandle` 离开作用域时自动归还槽位。
4. **轮询并核验描述符**：各订阅端调用 `Subscriber<MsgT>::tryBorrow()` 检查发布进度变化，经 `PacketBuffer::tryAcquire()` 与顺序锁读取 24 字节描述符，拷贝前后两次核对偶数序号一致以确认完整。
5. **固定槽位并只读访问**：`MemPool::tryAcquire()` 经单次原子比较交换验证代次一致并将引用计数加 1，结合本进程映射基址在本地构造只读 `MemPool::ReadHandle` 视图对象返回。各订阅端与 `zenoh-pico` 桥接进程在各自虚拟地址空间内通过页表并发只读访问同一物理内存页。
6. **自动回收槽位**：`ReadHandle` 离开作用域时原子递减引用计数，最后一个将计数从 1 降至 0 的持有方把槽位编号推回空闲环。

共享内存主题区域的三个连续段职责如下：

| 区域 | 所在头文件 | 内存布局与职责 |
| --- | --- | --- |
| 主题头部 `TopicHeader` | [layout.hpp](../include/miniawarch/comm/layout.hpp) | 256 字节对齐头部。前 64 字节存放就绪魔数 `"AWIPC"`、版本号、消息大小与对齐、类型标识、通道模式、深度与映射总字节数，后 64 字节独立存放发布进度 `head`；同时提供 `<namespace>/<topic>` 共享内存名称编码。 |
| 发布控制块 `PacketBuffer` | [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp) | 192 字节三缓存行隔离控制块：缓存行 0 存放只读配置，缓存行 1 存放顺序锁序号、发布进度与 24 字节原子最新帧描述符，缓存行 2 独立存放 `dropped` 计数器。控制对象托管最新已提交帧的写入句柄，在新帧提交或析构时自动释放。 |
| 共享内存池与内联数据区 | [mempool.hpp](../include/miniawarch/utils/mempool.hpp) | 大载荷通道在控制块后紧邻排布 `PoolHeader`、`FreeSlotRing`、`SlotMetaTable` 与 `SlotData`，默认深度 8；小载荷通道在主题头部后排布按 64 字节对齐的顺序锁环形槽位（`seq_array_` 与 `data_`），默认深度 64，借助 C++20 `std::atomic_ref` 原子拷贝机制完成无数据竞争的字节读写，各订阅端维护私有读取游标并通过 `publish(const MsgT&)` 与 `subscribe(MsgT&)` 收发。 |

### 多通道消息同步器 `comm/ipc/seam_synchronizer`

> [!TIP]
> **模块亮点**
>
> - 基于 IEEE RTSS 2023 有界时间差最优同步算法 SEAM，通过 C++20 可变参折叠表达式支持任意 `N >= 2` 路通道，全程零堆内存分配。
> - 以精确无符号纳秒差值比对 `osal::Duration` 上界，校验单通道时间戳单调不减，并在弹出或裁剪时立即释放槽位对象，兼容只移动句柄类型。

[seam_synchronizer.hpp](../include/miniawarch/comm/ipc/seam_synchronizer.hpp) 与 [seam_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp) 提供 `SeamSynchronizer<QueueCapacity, MsgTs...>`：

- **最优队首裁剪循环**：当全部 `N` 个通道队列均非空时，`trySync()` 计算各通道队首时间区间 `(t_min, t_max)`。当 `t_max - t_min <= bound` 时同时弹出各路队首组成同步元组；当差值超过上界时，裁剪全部落后 `t_max` 超过 `bound` 的队首消息，在跨通道到达乱序与传输延迟下保持结果最优且无可行匹配遗漏。
- **定长内联环形缓冲与可观测计数**：每个通道使用固定容量 `std::array` 内联保存 `std::optional<MsgT>` 带时间戳槽位，淘汰或匹配时立即析构释放持有的句柄资源，并提供 `droppedCount<I>()`、`discardedCount<I>()`、`outOfOrderCount<I>()` 与 `syncedCount()` 统计。
- **统一订阅接口集成**：`TimestampTraits<MsgT>` 自动提取 `timestamp_ns`、`timestamp_us`、`MonotonicTimePoint`、`RealtimeTimePoint` 或自定义特化时间戳，`poll()` 与 `pollAndSync()` 可直接对接任意满足 `SubscriberLike` 概念的订阅端。

### 标准消息与规划中的远程桥接

- **内置 `.proto` 标准消息**：`include/miniawarch/comm/msg/` 下的 `imu.proto`、`servo.proto` 及阶段一补充的 `log.proto` 定义固定宽度标准数据结构，经 `nanopb` 生成静态库 `miniawarch-comm-msgs`。
- **规划中的远程遥测与实时扩展**：阶段一集成 `zenoh-pico` C++ 封装与 `IpcLogAppender`，复用本地共享内存主题名称与数据路径对接 `PlotJuggler`、`Foxglove`、`rqt` 与 `awakelion-viewer`，并补齐 `rt_publisher.hpp` 与 `rt_subscriber.hpp`。

## 核心运行时层 `miniawarch-core`

`include/miniawarch/core/` 下的 `node.hpp`、`rt_node.hpp`、`executor.hpp` 与 `lifecycle.hpp` 计划于阶段二实现。该层组合时间、实时线程、事件、日志、配置与通信模块，提供节点生命周期状态机、执行器调度以及无锁参数热更新通道。

## 验证体系

已实现模块均在 `test/` 目录下配套 GoogleTest 套件并复用 [test/utils.hpp](../test/utils.hpp)：

| 测试套件 | 覆盖内容 |
| --- | --- |
| [test_align.cpp](../test/test_align.cpp) | `kCacheLineSize`、`isPow2()`、`isPow2Capacity()`（拦截布尔、有符号及字符类型）、防溢出 `alignUp()` 与 `roundUpPow2()`、`isAligned()` 以及 `MpmcQueue`/`SpscQueue` 容量取整与边界校验测试。 |
| [test_time.cpp](../test/test_time.cpp) | `Duration` 饱和运算与浮点边界校验、编译期跨时钟域隔离、`timespec` 极值双向往返、信号中断重试、`PeriodicTimer` 相位网格与超时跳过、`Stopwatch` 以及多线程并发测试。 |
| [test_logger.cpp](../test/test_logger.cpp) | 编译期日志裁剪、双队列关键日志隔离与丢弃计数、并发动态过滤配置切换、`ConsoleAppender` 描述符输出、`FileAppender` 缓冲与按体积轮转、`hexdump`、`AssertHook` 以及多生产者并发压力测试。 |
| [test_yaml_parser.cpp](../test/test_yaml_parser.cpp) | 点分路径与序列下标访问、标量与容器类型转换、`null`/`.inf`/`.nan` 往返、异常文件重载下的强异常安全、原子 `save()`、`onChange`/`offChange` 回调重入安全以及多线程读写并发测试。 |
| [test_shm.cpp](../test/test_shm.cpp) | `Normal`、`Persistent` 与基于 `memfd_create()` 尺寸封存的 `Anonymous` 映射、`SHMOpenMode` 三元模式、活跃持有者 `EWOULDBLOCK` 拦截、`fork()` 父子共享以及 `SIGKILL` 崩溃残留恢复与存活订阅映射保持。 |
| [test_mempool.cpp](../test/test_mempool.cpp) | 64 字节对齐与布局校验、`WriteHandle`/`ReadHandle` 生命周期管理、未提交槽位自动回收、内存池满载复用、48 位代次防 ABA 以及多线程并发压力零槽位泄漏测试。 |
| [test_packet_buffer.cpp](../test/test_packet_buffer.cpp) | 三缓存行 `ControlBlock` 布局校验、`<namespace>/<topic>` 编码、`tryReserve()`/`commit()`/`tryAcquire()` 零拷贝流程、丢帧统计、析构释放最新帧以及单写入端多读取端并发一致性测试。 |
| [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp) | CRTP `BasePublisher`/`BaseSubscriber` 概念校验、`final` 派生类与受保护生命周期及 `noexcept` 传播、编译期 64 字节双通道分流、O(1) 晚接入、`TypeId` 与头部契约校验、`fork()` 跨进程零拷贝传输、`SIGKILL` 发布端重启恢复及多线程并发压力测试。 |
| [test_seam_synchronizer.cpp](../test/test_seam_synchronizer.cpp) | 时间差上界校验、零上界精确匹配、跨通道到达乱序裁剪、三通道异频最优同步、满队列淘汰、等时间戳接收、乱序拒绝、64 位极值差值、只移动句柄以及与 `comm::ipc` 联合轮询同步测试。 |

GitHub Actions 工作流（[ci.yml](../.github/workflows/ci.yml)）在每次推送与 Pull Request 合并至 `main` 时，在 `ubuntu-22.04` 与 `ubuntu-24.04` 环境下通过 `xmake build -g tests` 与 `xmake test -g tests -v` 自动执行 `release`、`debug` 与 AddressSanitizer + UndefinedBehaviorSanitizer 三组验证。

## 下一步

- [miniAWARCH 概览](README.zh_CN.md)
- [产品需求文档](PRD.zh_CN.md)
- [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
