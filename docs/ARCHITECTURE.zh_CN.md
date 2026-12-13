# miniAWARCH 分层架构与设计方案

本文档阐述 `miniAWARCH` 的四层单向依赖结构、各模块内部数据流水线、共享内存布局、并发同步机制与测试策略。产品定位、目标运行环境、系统级工程要求与发布路线图见 [产品需求文档](PRD.zh_CN.md)。

## 分层边界与依赖关系

依赖方向自底向上从 `miniawarch-al` 传递至 `miniawarch-core`。`include/miniawarch/` 目录存放通用 Linux 抽象；特定开发板的私有 SDK 适配、引脚定义与机器人控制策略放置在外部适配层或下游应用仓库中。

```mermaid
flowchart TB
    App["下游应用与板级私有适配"]
    Core["miniawarch-core · 规划中：Node、RtNode、Executor、Lifecycle"]
    Comm["miniawarch-comm · layout、Serializer、Publisher、Subscriber、comm/msg、BaseSynchronizer、SeamSynchronizer、LatestTimeSynchronizer；阶段一：zenoh-pico"]
    Utils["miniawarch-utils · Align、Crc、MpmcQueue、SpscQueue、Seqlock、MemPool、PacketBuffer、Logger、YamlConfig"]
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

`miniawarch-al` 层以类型安全的 C++20 接口封装 Linux POSIX 系统接口。

### 共享内存 `osal/shm`

> [!TIP]
> **模块亮点**
>
> - 发布端结合 `SHMOpenMode` 与文件排他锁管理段生命周期，区分活跃写入竞争与进程异常退出残留。
> - 发布端异常终止后重启可自动清理并重建 `/dev/shm` 段，正在读取旧内存页的存活订阅端继续安全访问既有映射。

[shm.hpp](../include/miniawarch/osal/shm.hpp) 与 [shm_impl.hpp](../include/miniawarch/impl/osal/shm_impl.hpp) 提供模板类 `SHM<SHMType>`，支持三种映射模式：

- `SHMType::Normal`：映射至 `/dev/shm/aw_<name>` 的标准 POSIX 共享内存。
- `SHMType::Persistent`：基于持久文件映射并在系统重启后保留的共享内存。
- `SHMType::Anonymous`：基于 `memfd_create()` 与尺寸封存（`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`）创建、在父子进程之间共享的匿名内存映射。

`isOwner()` 与 `isCreated()` 报告共享内存的所有权与创建状态，`SHMOpenMode` 提供 `CreateExclusive`、`CreateOrRecover` 与 `OpenExisting` 三种打开模式。创建者在调整共享内存大小前获取非阻塞排他文件锁，遇到同名残留段时自动检测原持有进程状态并恢复：`SHMType::Normal` 解绑重建，POSIX 保证存活订阅端的既有映射页继续有效；`SHMType::Persistent` 保留持久化文件数据接管。订阅端使用 `OpenExisting` 映射读取，保证发布端重启恢复顺利完成。

### 时钟与周期等待 `osal/time`

> [!TIP]
> **模块亮点**
>
> - 为单调时钟与墙上时钟定义独立的 8 字节类型，在编译期隔离两个时钟域。
> - `Duration` 全程采用饱和算术，在 64 位整数边界安全截断。
> - `PeriodicTimer` 自动重试信号中断，超时后以 O(1) 步长锁定绝对周期时间网格，并通过 `TickInfo` 上报抖动与错过的周期数。

![miniAWARCH 实时时钟与周期定时器流水线](assets/diagrams/osal-time-pipeline.zh_CN.svg)

[time.hpp](../include/miniawarch/osal/time.hpp) 与 [time_impl.hpp](../include/miniawarch/impl/osal/time_impl.hpp) 提供面向高频控制与系统计时的时间抽象：

- **8 字节饱和时长 `Duration`**：保存有符号 64 位纳秒整数并满足可平凡复制。加减法、整数倍率缩放以及对最小值取反均在 64 位边界饱和截断。浮点工厂函数 `fromSecondsDouble()` 与 `fromFrequency()` 在取整前校验有限值与双精度可精确表示的整数范围。
- **编译期时钟域隔离**：模板基类 `TimePointBase<Derived>` 派生两个独立的 8 字节类型 `MonotonicTimePoint` 与 `RealtimeTimePoint`，分别对应 `CLOCK_MONOTONIC` 与 `CLOCK_REALTIME`。跨时钟域相减或比较会在编译期直接报错。
- **精确 POSIX `timespec` 互转**：`nsToTimespec()` 在负时间戳下将纳秒字段归一化至 `[0, 999'999'999]`，`timespecToNs()` 对负秒数先向零偏移 1 秒再转换，保证 64 位极值双向无损转换。
- **可重试信号中断的等待函数**：`sleepUntil()` 基于 `clock_nanosleep` 绝对时间模式等待并在收到 `EINTR` 时重试；`sleepFor()` 计算绝对单调截止时刻后复用 `sleepUntil()`；`spinUntil()` 轮询单调时钟并按架构发出退让指令，ARM/AArch64 执行 `yield`，x86/x86_64 执行 `__builtin_ia32_pause()`。
- **固定周期锁定 `PeriodicTimer` 与 `Stopwatch`**：`PeriodicTimer` 按固定周期整数倍推进目标唤醒时刻。发生超时时，`wait()` 在 O(1) 时间内计算跳过节拍数并前推至下一网格点，返回包含期望时刻、实际时刻、时间增量与错过周期数的 `TickInfo`，同时累计 `tickCount()` 与 `missedTickCount()`，把降频或告警策略交给上层决定。`Stopwatch` 提供单调耗时测量与基于单次采样的 `lap()` 分段计时。

### 规划中的 OSAL 与通用 Linux HAL 模块

阶段一实现 `osal/event.hpp` 与 `osal/rt_thread.hpp`，提供事件等待、实时调度优先级、CPU 亲和性绑定、内存锁定与线程调用内存上限配置；阶段三结合 ARM64 目标开发板验证，在 `include/miniawarch/hal/` 中实现 `gpio.hpp`、`pwm.hpp`、`spi.hpp` 与 `uart.hpp` 通用 Linux 外设驱动抽象。

## 基础工具层 `miniawarch-utils`

`miniawarch-utils` 层提供内存对齐与 2 的幂工具、编译期查表 CRC 校验引擎、无锁队列、顺序锁同步机制、跨进程共享内存池、异步日志系统与线程安全 YAML 配置管理。

### 内存对齐、无锁队列、顺序锁同步机制与共享内存池

> [!TIP]
> **模块亮点**
>
> - `utils/align` 统一提供 `kCacheLineSize`、带溢出检查的 2 的幂与向上对齐计算及地址对齐校验，供 `utils` 与 `comm` 两层复用。
> - `MpmcQueue`、`SpscQueue` 与 `Seqlock` 均采用 2 的幂位掩码寻址与 64 字节缓存行隔离，高频实时路径全程无锁且零堆内存分配。
> - `MemPool` 将空闲编号环与载荷区连续排布在共享内存中，通过单次原子比较交换同时核对槽位代次并更新跨进程引用计数。
> - `WriteHandle` 与 `ReadHandle` 是各进程由本地 `MemPool` 视图结合本进程映射基址构造的私有内存视图对象，离开作用域时自动回收槽位，防止未提交或已读完的槽位泄漏。

![miniAWARCH 无锁队列与顺序锁同步机制](assets/diagrams/utils-lockfree-primitives.zh_CN.svg)

- **`utils/align`**：位于 [align.hpp](../include/miniawarch/utils/align.hpp)，提供 64 字节缓存行常量 `kCacheLineSize`、限定标准无符号整数类型的 `isPow2()` 与 `isPow2Capacity()`、带溢出保护的 `alignUp()` 与 `roundUpPow2()` 以及指针地址校验 `isAligned()`，被无锁队列、共享内存池、控制块、日志原子计数器与主题头部布局直接调用。
- **`MpmcQueue<DataT, Allocator>`**：位于 [mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) 与 [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp)。该有界多生产者多消费者无锁环形队列将容量向上取 2 的幂并用位掩码寻址，每个槽位携带原子序号区分可写入、可读取与复用状态，读写索引位于独立的 64 字节缓存行。编译期校验无锁与无异常赋值属性，并提供 `getWritePosition()` 支持刷新屏障。
- **`SpscQueue<DataT>`**：位于 [spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp) 与 [spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp)。该单生产者单消费者无锁环形队列将读写索引按 64 字节缓存行隔离，支持在对齐原始存储上原地构造与基于 `std::launder` 的显式析构。
- **`Seqlock` 顺序锁同步机制**：位于 [seqlock.hpp](../include/miniawarch/utils/seqlock.hpp)，提供 `seqlock_write()`、`seqlock_read()`、`seqlock_batch_read()` 与基于 C++20 `std::atomic_ref` 的原子拷贝机制。写入端先将槽位序号设为奇数，写入完成后翻转为偶数并递增写入索引；读取端在拷贝前后两次核对偶数序号一致，丢弃被并发覆盖的副本并在落后一圈后自动快进至最新槽位，单次读取最多重试 16 次。该同步机制既服务于小载荷内联环形槽位读写，也负责跨进程发布/订阅交换 `PacketBuffer` 描述符以获取 `MemPool` 句柄。
- **`MemPool`**：位于 [mempool.hpp](../include/miniawarch/utils/mempool.hpp) 与 [mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp)。它在调用方提供的 64 字节对齐内存上依次排布四个区域：记录池尺寸与步长的 `PoolHeader`、存放空闲槽位编号的定长无锁环 `FreeSlotRing`、按 64 字节缓存行隔离并打包代次与引用计数的槽位状态表 `SlotMetaTable`，以及按 64 字节对齐步长排列的载荷存储区 `SlotData`。池对象提供两类只移动句柄：`WriteHandle` 由 `tryAlloc()` 返回，提供 `data()`、`size()` 与 `as<T>()`，未移交时析构自动归还槽位；32 字节只读 `ReadHandle` 由 `tryAcquire(slot, generation, size, offset)` 返回，携带经溢出校验的 `(offset, size)` 切片坐标，`data()` 返回 `slot_base + offset`，`as<T>()` 面向可平凡复制类型并校验对齐与边界，析构递减引用计数并在计数降为零时将槽位编号推回空闲环。

### 异步日志系统 `utils/logger`

> [!TIP]
> **模块亮点**
>
> - 日志事件采用定长内联结构并按常规与关键双队列分开投递，实时线程提交全程零堆内存分配，高频常规日志满载时仍保证 `ERROR` 与 `FATAL` 独立传输。
> - 运行时过滤配置通过无锁双缓冲原子切换，高频实时路径无锁读取。
> - `FileAppender` 以定长缓冲聚合写入并在关键级别执行 `fsync()`，兼顾 SD 卡与 eMMC 寿命及崩溃日志持久化。

![miniAWARCH 双队列异步日志流水线](assets/diagrams/utils-logger-pipeline.zh_CN.svg)

[logger.hpp](../include/miniawarch/utils/logger.hpp) 与 [logger_impl.hpp](../include/miniawarch/impl/utils/logger_impl.hpp) 将实时线程中的日志产生路径与终端、闪存写入解耦：

- **定长内联 `LogEvent`**：封装单调与墙上微秒时间戳、线程局部缓存的进程号与线程号、源码位置、单调序号以及固定容量数组 `host_`、`tag_`、`msg_`。事件直接存放在队列槽位中，提交路径零堆内存分配，超长消息截断并标记 `isTruncated()`。
- **双优先级队列与同步模式按需分配**：`VERBOSE` 至 `WARN` 写入 `normal_queue`，`ERROR` 与 `FATAL` 写入 `critical_queue`。高频常规日志仅在常规队列内丢弃，后台线程每批次优先处理完关键队列。两套异步队列、按 64 字节缓存行隔离的丢弃与完成计数器以及 POSIX 工作线程状态集中存放在 `async_state_` 中，仅当 `Options::async == true` 时分配；同步日志器完全跳过 `MpmcQueue` 环形队列分配。
- **紧凑对象尺寸与 `mlockall` 友好工作线程上限**：将双槽位配置区 `config_slots_[2]` 移出内联布局并以 `tag_len == 0` 标识空闲标签表项，将 `sizeof(Logger)` 控制在 512 字节以内。异步后台线程通过 POSIX `pthread_create` 与按页向上对齐的 `Options::worker_stack_size`（默认 `kDefaultWorkerStackSize = 256 KiB`，构造期对照 `minWorkerStackSize()` 校验）启动，避免调用 `mlockall` 的实时进程锁定 8 MB 默认线程预留空间；`getStats()` 返回包含常规/关键丢弃与完成计数的 `Logger::Stats` 结构化诊断快照。
- **无锁双缓冲运行时配置**：主机名、分标签级别覆盖、标签子串过滤与关键字过滤存放在双槽位配置区中。生产者通过原子引用计数固定活跃槽位无锁读取；修改端在互斥锁保护下等待非活跃槽位读取计数降为零，更新后原子切换活跃槽位。
- **单次构造提交与有序启停**：`LOG_*`、`LOG_PRINTF_*` 与 `LOG_FMT_*` 宏在编译期消除低于阈值的日志调用，并在格式化参数求值前检查全局开关与级别。提交路径原地构造事件并经原子准入状态计数；`stop()` 在 `lifecycle_mtx` 保护下关闭准入、等待正在提交的生产者完成退出、处理完两套队列中剩余的事件、回收工作线程并刷新所有输出端。`flush()` 记录写入位置并借助 C++20 原子等待机制确认历史事件全部输出，线程局部派发守卫同时保障同步与异步回调重入不死锁。
- **面向闪存优化的输出端**：`BaseAppender` 按位掩码与可选 ANSI 着色格式化日志；`ConsoleAppender` 直接写入标准输出、标准错误或串口描述符；`FileAppender` 通过定长缓冲区聚合写入，按 `<path>` 至 `<path>.N-1` 执行体积轮转，并在 `flush()` 或达到同步级别时调用 `fsync()` 持久化写入磁盘。模块同时提供 `hexdump()` 与 `AssertHook`。

### YAML 配置管理 `utils/yaml_parser`

> [!TIP]
> **模块亮点**
>
> - `fromFile()` 与 `reload()` 先在独立临时解析树完成全量校验再原子切换，配置文件损坏时原有生效参数保持完整。
> - `save()` 依次执行同目录临时文件写入、`fsync()`、`rename()` 与父目录 `fsync()`，防止写入中途断电造成配置截断。
> - `onChange()` 在释放独占锁后再触发回调，支持回调内部安全重入读写与注销监听。

![miniAWARCH 线程安全 YAML 配置与热更新流水线](assets/diagrams/utils-yaml-pipeline.zh_CN.svg)

[yaml_parser.hpp](../include/miniawarch/utils/yaml_parser.hpp) 与 [yaml_parser_impl.hpp](../include/miniawarch/impl/utils/yaml_parser_impl.hpp) 基于 `rapidyaml 0.16.0` 提供线程安全的强类型配置读写功能：

- **读写分离锁与点分路径导航**：内部通过 `std::shared_mutex` 支持多线程并发读取与独占修改。点号分隔路径（例如 `sensors.imu.0.rate_hz`）可导航嵌套映射与序列索引，写入时自动创建缺失的中间映射节点并校验序列下标范围。
- **严格类型转换**：`get<T>()` 与 `set<T>()` 支持布尔值、有符号与无符号整数、浮点数（含 `.inf`、`-.inf` 与 `.nan`）、`std::string`、`std::vector<T>` 与 `std::array<T, N>`。非法格式与数值越界立即抛出异常。
- **强异常安全加载与热重载**：`fromFile()` 与 `reload()` 先在独立临时树中完成整文件读取与解析，验证通过后再构造实例或持有独占锁交换状态。
- **防止断电损坏的原子保存**：`save()` 先在目标文件同目录写入临时文件并调用 `fsync()`，随后以 POSIX `rename()` 原子替换目标文件并对父目录执行 `fsync()`。
- **锁外重入安全变更通知**：`onChange()` 与 `offChange()` 按键前缀监听值变更。模块在独占锁内复制匹配回调快照，释放锁后再逐一调用，回调内部可以安全读写配置或注销监听。阶段二配套双原子缓冲无锁快照结构，将已校验参数结构体同步至实时控制循环。

### 循环冗余校验工具 `utils/crc`

[crc.hpp](../include/miniawarch/utils/crc.hpp) 与 [crc_impl.hpp](../include/miniawarch/impl/utils/crc_impl.hpp) 提供纯头文件、支持运行期硬件加速与编译期 `constexpr` 求值的循环冗余校验引擎 `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>`，支持 8/16/32 位无符号位宽（`std::uint8_t`、`std::uint16_t`、`std::uint32_t`），全程零堆内存分配且 `noexcept`：

- **免全局指令集参数的运行期硬件分派**：首次调用时探测处理器能力并缓存于松弛原子标志（x86_64 使用 `__builtin_cpu_supports`，Linux AArch64 使用 `getauxval(AT_HWCAP)`），各硬件内核通过函数级 `target` 属性独立编译。在 x86_64 平台，`Crc32c` 支持 AVX-512 + `VPCLMULQDQ` + `SSE4.2` 向量与标量融合（`corsix/fast-crc32`）及三路交错 `SSE4.2` 流水线（`Kronuz/crc32c`），`Crc32` 支持 `VPCLMULQDQ` / `PCLMULQDQ` 并行折叠与两阶段 Barrett 规约（`zlib-ng`）；在 AArch64 平台，`Crc32` 与 `Crc32c` 均运行三路交错 ARMv8 `+crc` 硬件流水线（`__crc32d` 与 `__crc32cd`），并采用紧凑的 512 字节 4 位半字节 GF(2) 跳跃表（`google/crc32c`）合并多路状态。
- **去重 `Slicing-by-8` 与 `constexpr` 编译期求值**：按 `(WidthT, Poly, RefIn)` 共享编译期生成的 `8 x 256` `Slicing-by-8` 查找表，覆盖全部 8/16/32 位宽、反射与非反射多项式、非回文初始值以及输入输出非对称反射（`RefIn != RefOut`），并在编译期通过 `std::is_constant_evaluated()` 直接求值。
- **单次、流式与合并接口**：提供面向 `std::span<const std::byte>`（`constexpr`）与 `(const void*, std::size_t)` 的 `compute()` 单次求值、适配分片总线的 `init()`/`update()`/`finalize()` 流式接口，以及无需重读载荷即可拼接两段校验和的 `constexpr` `combine()`（`crc32Combine()`、`crc32cCombine()`）。内置 `Crc8`（SMBUS）、`Crc8Maxim`（1-Wire）、`Crc16Ccitt`（CCITT-FALSE）、`Crc16Modbus`、`Crc32`（IEEE 802.3）与 `Crc32c`（Castagnoli）预设及配套自由函数。

### 规划中的数学工具

阶段二在 `utils/eigen.hpp` 与 `utils/tf.hpp` 中实现固定维度 SIMD 线性代数与刚体位姿变换工具。

## 通信层 `miniawarch-comm`

`miniawarch-comm` 层在 `osal/shm`、`utils/seqlock`、`utils/mempool` 与 `utils/packet_buffer` 之上构建本地共享内存主题通信、FlatBuffers 非 POD 序列化与多通道消息同步器。

### 三通道共享内存 IPC

> [!TIP]
> **模块亮点**
>
> - 编译期通过 `consteval layout::getChannelMode<MsgT>()` 读取 `channel_mode_v<MsgT>` 分派三类通道：不超过 64 字节的定长 POD 消息使用 `/dev/shm` 内联顺序锁环（`ChannelMode::Inline`）；超过 64 字节的定长 POD 与变长 POD 使用 `PacketBuffer` 与 `MemPool` 零拷贝池（`ChannelMode::RawPool`）；非 POD C++ 对象经 FlatBuffers（`comm/serializer.hpp`）直接零堆内存分配地编码写入预分配池槽位（`ChannelMode::SerializedPool`）。
> - [xmake.lua](../xmake.lua) 中的 `miniawarch.flatbuffers` 规则组合 `flatc` 与纯头文件宿主机反射生成器 [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp)，从 `.bfbs` 元数据自动生成 `*_traits.hpp`（生成 `is_raw_variable_v`、`channel_mode_v` 以及携带根表 `file_identifier` 与递归 `force_align` 内存对齐要求的 `FlatBuffersTableMeta`）；[serializer.hpp](../include/miniawarch/comm/serializer.hpp) 通过通用偏特化自动适配所有 `FlatBuffersNativeTable` 类型。
> - `PacketBuffer` 与 `MemPool` 在各进程中作为映射于同一共享物理内存的本地视图协作运行：跨进程在三缓存行控制块中仅交换 24 字节纯整数描述符（`slot`、`generation` 与打包字段 `(offset << 32) | size`），各进程结合本地映射基址构造私有 32 字节 `ReadHandle` 视图，经各自页表并发零拷贝访问同一物理内存页。
> - 单模板参数 `Publisher<MsgT>` 与 `Subscriber<MsgT>` 在编译期裁剪不适用接口，并在编译阶段拦截矛盾的 `channel_mode_v` 特化以及误传 FlatBuffers 线格式视图类（如传入 `Foo` 应改用 `FooT`）的调用错误。

[layout.hpp](../include/miniawarch/comm/layout.hpp)、[serializer.hpp](../include/miniawarch/comm/serializer.hpp)、[base_publisher.hpp](../include/miniawarch/comm/base_publisher.hpp)、[base_subscriber.hpp](../include/miniawarch/comm/base_subscriber.hpp)、[packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp)、[publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp) 与 [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) 在 CRTP 基类 `BasePublisher<Derived, MsgT>` 与 `BaseSubscriber<Derived, MsgT>` 之上实现基于 POSIX 共享内存的单写入端多读取端最新帧广播。

#### 定长 POD 流水线（`Inline` 与定长 `RawPool`）

![miniAWARCH 定长 POD 共享内存跨进程通信流水线](assets/diagrams/comm-ipc-pipeline.zh_CN.svg)

处理器每次以 64 字节缓存行为单位从主存加载数据；不同核心高频读写同一缓存行中的变量会反复触发缓存失效。通信层以 64 字节作为缓存行隔离基准与定长 POD 通道分界：

- **`ChannelMode::Inline`（`sizeof(MsgT) <= 64` 字节）**：满足 `RawPodMessage` 的小定长结构体通过按 64 字节内存对齐的 `/dev/shm` 内联顺序锁环（默认深度 64）传输，使用 C++20 `std::atomic_ref` 原子字节读写与值语义 `publish(const MsgT&)` / `subscribe(MsgT&)` 收发。
- **定长 `ChannelMode::RawPool`（`sizeof(MsgT) > 64` 字节）**：大定长结构体经 `Publisher<MsgT>::tryLoan()` 申请可写槽位，通过 `WriteHandle` 原地写入 `/dev/shm` 物理内存页，经 `publish(std::move(handle))` 提交（`offset = 0`、`size = sizeof(MsgT)`），订阅端经 `Subscriber<MsgT>::tryBorrow()` 与 `ReadHandle::as<MsgT>()` 并发零拷贝读取。

#### 变长与非 POD 流水线（变长 `RawPool` 与 `SerializedPool`）

![miniAWARCH 变长与非 POD 共享内存跨进程通信流水线](assets/diagrams/comm-ipc-variable-pipeline.zh_CN.svg)

变长原始 POD 与非 POD FlatBuffers 消息复用同一套 `PacketBuffer` 与 `MemPool` 存储平面，统一按 `Publisher<MsgT>(topic, capacity, depth)` 构造显式容量发布端。

共享内存主题区域的三个连续段职责如下：

| 区域                      | 所在头文件                                                         | 内存布局与职责                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            |
| ------------------------- | ------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 主题头部 `TopicHeader`    | [layout.hpp](../include/miniawarch/comm/layout.hpp)                | 256 字节对齐头部（`kVersion = 3`）。前 64 字节存放就绪魔数 `"AWIPC"`、版本号、`type_size`（`SerializedPool` 为 `0`）、`type_align`（`SerializedPool` 为 `Serializer::kSlotAlignment`）、`depth`、编译期 `type_id`（`typeId`、`rawVariableTypeId` 或 `serializedTypeId`）、`total_bytes`、`inline_stride`、`channel_mode`、`serializer_id` 与单个槽位容量 `capacity`；后 64 字节独立存放发布进度 `head`。同时提供 `channel_mode_v<MsgT>`、`consteval getChannelMode<MsgT>()`、自动 `TypeTag<MsgT>` 与 `<namespace>/<topic>` 共享内存名称编码。 |
| 发布控制块 `PacketBuffer` | [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp) | 192 字节三缓存行隔离控制块（`kVersion = 3`）：缓存行 0 存放只读配置，缓存行 1 存放顺序锁序号、发布进度与 24 字节原子最新帧描述符（`slot`、`generation` 与打包的 `offset` 和 `size` 字段），缓存行 2 独立存放 `dropped` 计数器。控制对象持有最新已提交帧的写入句柄，提供 `discard()` 归还中止写入的槽位，并在新帧提交或析构时自动释放上一帧占用。 |
| 共享内存池与内联数据区    | [mempool.hpp](../include/miniawarch/utils/mempool.hpp)             | 内存池通道（`RawPool` 与 `SerializedPool`）在控制块后紧邻排布 `PoolHeader`、`FreeSlotRing`、`SlotMetaTable` 与 `SlotData`，默认深度 8（变长 `RawPool` 与 `SerializedPool` 统一按 `Publisher(topic, capacity, depth)` 构造）；内联通道（`ChannelMode::Inline`）在主题头部后排布按 64 字节对齐的顺序锁环形槽位（`seq_array_` 与 `data_`），默认深度 64，借助 C++20 `std::atomic_ref` 完成无数据竞争的字节读写。                                                                                                                             |

### 设计思考：从定长 POD 到变长 POD、非 POD 与编译期特征生成

通信模块对实时性要求最高，是**整个框架中最核心的部分**，下面记录这部分设计演进的思考过程。最开始设计 `comm/ipc` 时，考虑的对象主要是传感器采样和控制指令这类定长 POD：不超过 64 字节使用内联顺序锁环，超过 64 字节就按槽号和代次从 `MemPool` 借出槽位做零拷贝读取。这套机制处理定长消息很直接，等到把场景往感知、规划方向延伸，才发现有两个绕不开的现实问题：一是实际数据经常是变长的，二是很多上层算法直接使用 `pcl::PointCloud` 这种带 `std::vector`、`std::string` 的非 POD 对象，不可能要求所有业务代码全部改为定长数组。

把这两类需求拆开来看，各自的数据路径其实很清楚：

- **变长 POD 大消息**：底层沿用固定步长 `MemPool`。创建内存池时按单帧上限 `capacity` 划分槽位，发布端在槽位里先写入定长头，再紧跟着写入连续元素字节，提交时在描述符中记录从槽位起点算起的实际有效字节数 `size`。订阅端获取 `ReadHandle` 后直接按这段长度原地读取，全程不需要序列化。
- **非 POD 消息**：对象内部持有发布进程的私有堆指针，跨进程地址空间无法直接读取。写入共享内存前必须先做一次扁平化编码，读取端再按需原地视图读取或还原回 C++ 对象。

顺着这个思路，最初想给板内非 POD 搭配一个极速的纯 C++ 二进制序列化器（如 `zpp_bits`），编解码几乎可以接近内存带宽上限；也考虑过直接在 `MemPool` 上增加枚举区分通道类型。后来仔细考虑发现，内存池在所有池模式下承担的工作完全相同，只是管理原始字节块和引用计数，通道模式、序列化器标识与容量校验留在协议层的 `TopicHeader` 才合适，底层 `utils` 应该保持单纯。

真正需要权衡的地方，出现在把本机 IPC 和跨机 TCP（`zenoh-pico`）放在一起考量的时候。极致 IPC 看重零拷贝和最低延迟，跨机通信则要照顾主机端（Foxglove、PlotJuggler、`rqt` 等工具）的直接解码和易用性。如果板内非 POD 槽位里存放的是只有 C++ 能够解码的私有格式，等到需要向主机发送数据时，板上的桥接进程就得先反序列化重建对象，再重新编码成跨语言格式发往 TCP，主机端还要再解码一次。整个传输过程经历两次编码和两次解码，主机观测延时和板卡 CPU 开销都会明显升高。

中间还设想过“双句柄分发”的做法：数据写入共享内存后，如果存在 `zenoh_pub` 订阅，就直接给出两个 `ReadHandle`，一个给本地 IPC，一个给 Zenoh 外发，以为这样只多占用一个句柄的内存就能同时兼顾两边。按物理内存仔细核对后发现，这套办法只对两类载荷成立：一是定长 POD 或槽内连续布局的变长 POD（`MemPool` 本身带有原子引用计数，本地订阅端和 `zenoh_pub` 各自借出 `ReadHandle` 指向同一块物理内存，本地零拷贝读取，外发端单独编码一次）；二是本地 IPC 和 Zenoh 共用同一份跨进程与跨设备通用的线格式的非 POD 载荷。只要板内和外发采用两套不同的字节排布，就必须执行两次编码、占用两份槽位内存，这笔开销省不掉。

顺着这个结论继续思考，能够优化的方向只剩一条：在统一跨进程与跨设备线格式的前提下，直接选用更快的通用序列化器。为了拿到真实对比依据，在同一台机器环境（AMD Ryzen 9 7945HX、MSVC 14.50 `/O2` Release、预分配 512 KB 固定槽位、7 轮中位数）下实测了 `zpp_bits v4.7.7`、`flatbuffers v25.12.19`、`fast-cdr v2.4.0` 与 `protobuf-cpp 36.2` 在 40 字节 `Imu`、4 KB 嵌套 `PathPlan` 与 160 KB 变长 `PointCloud` 三类载荷下的往返耗时：

![miniAWARCH 序列化器往返耗时实测对比](assets/diagrams/comm-serializer-benchmark.zh_CN.svg)

实测结果表明，在 4 KB 嵌套非 POD 载荷上，`FlatBuffers` 编码加零拷贝校验读取总耗时仅 `380.3 ns`（读取仅 `29.2 ns`），快于 `Fast-CDR`（`2337.6 ns`）与 `Protobuf`（原生生成对象 `2548.9 ns`，经 C++ 结构体转换 `3166.1 ns`）；在 160 KB 变长点云上，尾对齐原地写入加零拷贝读取总耗时 `2.65 μs`（单次读取 `18.9 ns`），同时原生对接 Foxglove 与 MCAP，板卡桥接进程不再产生二次转码。因此 [serializer.hpp](../include/miniawarch/comm/serializer.hpp) 直接基于 `FlatBuffers`（`v25.12.19`）实现 `FixedSlotAllocator`、`SerializerTraits<MsgT>` 与 `Serializer<MsgT>`，并借助 24 字节 `PacketBuffer::Descriptor` 与 32 字节 `MemPool::ReadHandle` 在不增加句柄体积的前提下保存尾对齐 `(offset, size)` 切片。

通道与线格式确定后，实际使用 `.fbs` 消息时又遇到另一层工程问题：如何把通道分派与元信息维护前移到构建期和编译期，减少手写样板并规避调用方配置失误。如果每次发布或订阅变长 POD 都需要手工套用 `RawVariable<HeaderT>` 或补写 `is_raw_variable_v<HeaderT>`，每次新增非 POD 表都要手工特化 `SerializerTraits<FooT>`、重复填写 `file_identifier` 与 `force_align` 内存对齐要求，或者不小心把 `flatc` 生成的线格式只读视图类 `Foo` 误传进 `Publisher<Foo>`，业务代码与 `.fbs` 模式定义之间就很容易出现脱节。

最初考虑过在 `.fbs` 的 `struct` 中直接加一个 `bool` 字段，期待由 `flatc` 生成头文件后让 C++ 编译器直接推导变长通道。顺着 `flatc --cpp` 的代码生成机制仔细核对后，会遇到两处明确限制：一方面，FlatBuffers 语法不允许为 `struct` 字段设置默认值，普通 `bool` 成员既无法在编译期按值求值，还会真实占用消息载荷字节；另一方面，标准 `flatc --cpp` 不会把自定义 `.fbs` 属性（如 `(raw_variable)`）、根表 `file_identifier` 以及嵌套表递归引入的 `force_align` 内存对齐要求导出为 C++ 编译期特征。

参考 ROS 2 `rosidl_generator_traits` 在构建期直接从模式语法树生成配对特征头文件的思路，并结合编译期概念自动识别机制，最终在保持现有头文件边界清晰的前提下将整个流程拆分为两层协作：

- **构建期反射生成配对特征头文件**：[xmake.lua](../xmake.lua) 中的 `rule("miniawarch.flatbuffers")` 对每个 `.fbs` 同步运行 `flatc --cpp --gen-object-api --gen-name-strings` 与 `flatc -b --schema --bfbs-filenames`，并由纯头文件宿主机工具 [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) 读取 `.bfbs` 二进制反射模式自动生成 `*_traits.hpp`，统一输出 `is_raw_variable_v<T>`、`channel_mode_v<T>`、携带根表 `file_identifier` 与递归 `force_align` 的 `FlatBuffersTableMeta<FooT>` 以及交叉校验 `static_assert`；一旦在 `table` 上标注 `(raw_variable)` 或声明超过 64 字节的内存对齐，构建阶段即直接报错终止。
- **编译期统一读取与自动适配**：[layout.hpp](../include/miniawarch/comm/layout.hpp) 提供 `consteval layout::getChannelMode<MsgT>()` 统一读取 `channel_mode_v<MsgT>`，并让 `TypeTag<MsgT>` 自动读取 `GetFullyQualifiedName()` 以保证跨编译器类型标识一致；[serializer.hpp](../include/miniawarch/comm/serializer.hpp) 通过 `FlatBuffersNativeTable<MsgT>` 偏特化自动适配所有生成的原生表对象（解包时先写入全新临时对象再移动赋值，兼顾默认字段重置与强异常安全），同时在 `TopicContract<MsgT>` 中拦截误传视图类 `Foo` 或矛盾通道特化；[base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) 的 `TimestampTraits<MsgT>` 也同步支持识别生成结构体的只读访问函数（`timestamp_ns()`、`timestamp_us()`、`timestamp()`），让 `.fbs` 生成消息可直接用于 `SeamSynchronizer` 与 `LatestTimeSynchronizer`。

确定这一实现边界后，各类载荷的通道分工保持清晰：

- 定长小消息（`ChannelMode::Inline`）、定长大消息（`ChannelMode::RawPool`）以及槽内连续布局的变长 POD 大消息（`ChannelMode::RawPool`，由 `.fbs` `(raw_variable)` 自动生成或经 `RawVariable<HeaderT>` / `is_raw_variable_v<MsgT>` 声明），全部保持零序列化与零拷贝直接读取，保留本机高频实时路径性能。
- 非 POD 消息（`ChannelMode::SerializedPool`，由 `FlatBuffersNativeTable` 自动适配或自定义特化 `SerializerTraits<MsgT>`）经 `Serializer<MsgT>`（`FlatBuffers`）直接写入预分配共享内存槽位；本机订阅端通过 `Serializer<MsgT>::tryView(*handle)` 校验后原地零拷贝读取或按需调用 `subscribe(out)` 还原，`zenoh-pico` 桥接进程直接借出同一个槽位的 `ReadHandle` 直接转发精确 `(data(), size())` 字节切片，全程仅编码一次。

### 多通道消息同步器 `comm/base_synchronizer`

> [!TIP]
> **模块亮点**
>
> - CRTP 基类 `BaseSynchronizer<Derived, MsgTs...>` 统一提供时间戳提取、`push()`、`trySync()`、`syncAll()`、`poll()`、`pollAndSync()`、`reset()` 与通道统计接口，保持静态分发与 `noexcept` 传播。
> - `TimestampTraits<MsgT>` 同时自动识别成员变量（`timestamp_ns`、`timestamp_us`、`timestamp`）与 `flatc` 生成结构体的只读访问函数（`timestamp_ns()`、`timestamp_us()`、`timestamp()`）。
> - `SeamSynchronizer` 实现 IEEE RTSS 2023 有界时间差最优同步算法 SEAM，支持任意 `N >= 2` 路通道，全程零堆内存分配并在裁剪或弹出时立即释放句柄资源。
> - `LatestTimeSynchronizer` 移植 ROS 2 `message_filters::LatestTime` 在线速率估计、超时主轴自动切换与零阶保持算法，全程零堆内存分配，并通过 `(const MsgTs&...)` 零拷贝回调兼容只移动句柄。

![miniAWARCH SEAM 与 Latest Time 多通道同步器原理总览](assets/diagrams/comm-synchronizer-overview.zh_CN.svg)

[base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) 在 `miniawarch::comm` 命名空间中提供多通道同步公共基类与概念约束：

- **统一 CRTP 基类与概念约束**：`BaseSynchronizer<Derived, MsgTs...>` 统一持有 `synced_count_` 计数，提供显式时间戳与 `TimestampTraits` 自动提取重载的 `push<I>()`，在 `poll()` 中按通道下标升序逐路读取最多 `Derived::kMaxPollBatch` 条消息，提供精确无符号纳秒差值计算 `nonNegativeDiffNs()`，并导出 `SynchronizerLike`、`TrySyncSynchronizerLike` 概念与支持有符号/无符号整数安全边界裁剪的 `TimestampTraits<MsgT>`（自动识别字段、只读成员函数、`MonotonicTimePoint`、`RealtimeTimePoint` 及自定义特化）。
- **有界时间差最优同步器（`SeamSynchronizer`）**：位于 [seam_synchronizer.hpp](../include/miniawarch/comm/ipc/seam_synchronizer.hpp) 与 [seam_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp)。每个通道使用固定容量 `std::array` 内联保存 `QueueCapacity` 个带时间戳的 `std::optional<MsgT>` 槽位。全部 `N` 路队列非空时，`trySync()` 计算各路队首时间区间 `(t_min, t_max)`：当 `t_max - t_min <= bound` 时同时弹出组成同步元组；当差值超过上界时裁剪全部落后 `t_max` 超过 `bound` 的队首，并维护 `droppedCount<I>()`、`discardedCount<I>()`、`outOfOrderCount<I>()` 与 `syncedCount()` 统计。
- **速率驱动零阶保持同步器（`LatestTimeSynchronizer`）**：位于 [latest_time_synchronizer.hpp](../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp) 与 [latest_time_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/latest_time_synchronizer_impl.hpp)。按通道编号直接索引定长单个槽位与在线速率状态，使用可配置参数 `RateConfig` 的指数移动平均估计到达频率与绝对误差，检测到频率阶跃时立即重置重估，通过零堆内存分配的原地稳定插入排序选取最快活跃未超时主轴，对低频通道以零阶保持方式按主轴节拍输出。支持显式时间戳、`TimestampTraits`、为无时间戳消息按单调时钟记录到达时刻、可拷贝类型的 `trySync()` 以及兼容只移动句柄的零拷贝 `syncAll(const MsgTs&...)`。

#### 同步策略选型与适用场景

| 对比项             | `SeamSynchronizer`（SEAM）                                                                                              | `LatestTimeSynchronizer`（Latest Time）                                                                                     |
| ------------------ | ----------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| 时间一致性约束     | 每组输出严格保证各通道队首时间差满足 `t_max - t_min <= bound`。                                                         | 在主轴通道到达新帧时，将低频通道当前最新缓存以零阶保持方式组合输出。                                                        |
| 输出节拍与容错     | 输出节拍由最慢活跃通道决定；任意一路停止发送时暂停输出等待配对。                                                        | 输出节拍跟随最快健康通道；主轴停止发送超过容忍阈值时自动切换至次快活跃通道。                                                |
| 缓冲与帧复用策略   | 每通道维护固定容量 `QueueCapacity` 环形队列；每帧最多消费一次，超出时间差上限的滞后帧立即裁剪销毁。                     | 每通道仅保留 1 帧最新缓存，无排队延迟；低频通道帧会在高频主轴节拍间重复输出。                                               |
| 典型机器人适用场景 | 双目相机、RGB-D 深度同步、激光雷达与相机几何融合、VIO/SLAM 关键帧构造以及多传感器标定等禁止复用旧帧引发几何畸变的场景。 | 高频 IMU 或关节编码器搭配低频视觉位姿与规划指令的闭环控制、对单路传感器中断发送具备容错要求的不同频率状态估计以及异步遥测状态汇总。 |

### 标准消息、安装导出与规划中的远程桥接

- **内置标准消息与安装导出**：`include/miniawarch/comm/msg/` 提供四份内置 FlatBuffers 模式文件：[header.fbs](../include/miniawarch/comm/msg/header.fbs)（`Header`，16 字节，`Inline`）、[imu.fbs](../include/miniawarch/comm/msg/imu.fbs)（`Imu`，40 字节，`Inline`）、[servo.fbs](../include/miniawarch/comm/msg/servo.fbs)（`Servo`，32 字节，`Inline`）以及 [log.fbs](../include/miniawarch/comm/msg/log.fbs)（`Log`/`LogT`，`file_identifier "MLOG"`，`SerializedPool`，字段与 `utils::LogEvent` 一一对应）。`miniawarch-comm-msgs` 目标统一编译生成 `miniawarch/comm/msg/*_generated.h` 与 `*_traits.hpp`。执行 `xmake install -o <prefix>` 时，`rule("miniawarch.flatbuffers")`（`install_headers = true`）与 `rule("miniawarch.install_export")` 自动安装全部公共头文件、生成的标准消息头文件、支持组件查找的聚合 `miniAWARCHConfig.cmake`、跨架构 `miniAWARCHConfigVersion.cmake`、含 `cxx_std_20` 与目标依赖的 `*Targets.cmake`（适配自定义 `--libdir`）以及 `pkg-config` `.pc` 文件。
- **规划中的远程遥测与实时扩展**：阶段一集成 `zenoh-pico` C++ 封装与 `IpcLogAppender`，复用本地共享内存主题名称与数据路径对接 `PlotJuggler`、`Foxglove`、`rqt` 与 `awakelion-viewer`，并实现 `rt_publisher.hpp` 与 `rt_subscriber.hpp`。

## 核心运行时层 `miniawarch-core`

`include/miniawarch/core/` 下的 `node.hpp`、`rt_node.hpp`、`executor.hpp` 与 `lifecycle.hpp` 计划于阶段二实现。该层组合时间、实时线程、事件、日志、配置与通信模块，提供节点生命周期状态机、执行器调度以及无锁参数热更新通道。

## 验证体系

已实现模块均在 `test/` 目录下配套 GoogleTest 套件并复用 [test/utils.hpp](../test/utils.hpp)：

| 测试套件                                                                       | 覆盖内容                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                               |
| ------------------------------------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [test_align.cpp](../test/test_align.cpp)                                       | `kCacheLineSize`、`isPow2()`、`isPow2Capacity()`（拦截布尔、有符号及字符类型）、带溢出检查的 `alignUp()` 与 `roundUpPow2()`、`isAligned()` 以及 `MpmcQueue`/`SpscQueue` 容量取整与边界校验测试。                                                                                                                                                                                                                                                                                                                   |
| [test_crc.cpp](../test/test_crc.cpp)                                           | `Crc8`、`Crc8Maxim`、`Crc16Ccitt`、`Crc16Modbus`、`Crc32`、`Crc32c` 与非反射 `Crc32Mpeg2` 的编译期（`static_assert`）与运行期标准向量验证；跨全长度与非对齐偏移的 `Slicing-by-8`、`SSE4.2`、`PCLMULQDQ` 与 `AVX-512` `VPCLMULQDQ` 后端非零初值逐字节交叉核对；`combine()` 拼接校验（`crc32Combine`、`crc32cCombine` 及自定义 `Init`/`XorOut`）；非回文反射初值（`TMS37157`、`ISO-IEC-14443-3-A`）、非对称 `RefIn != RefOut` 组合、分片流式等价性及短帧与大载荷单比特翻转敏感性测试。 |
| [test_time.cpp](../test/test_time.cpp)                                         | `Duration` 饱和运算与浮点边界校验、编译期跨时钟域隔离、`timespec` 极值双向往返、信号中断重试、`PeriodicTimer` 固定周期时间网格与超时跳过、`Stopwatch` 以及多线程并发测试。                                                                                                                                                                                                                                                                                                                                             |
| [test_logger.cpp](../test/test_logger.cpp)                                     | 编译期日志裁剪、双队列关键日志隔离与丢弃计数、紧凑尺寸（`sizeof(Logger) <= 512`）、同步模式跳过 `MpmcQueue` 分配、按页对齐的受限 POSIX 工作线程内存上限（`pthread_getattr_np`）、`Logger::Stats` 结构化诊断、同步回调重入防死锁、并发动态过滤配置切换、`ConsoleAppender` 描述符输出、`FileAppender` 缓冲与按体积轮转、`hexdump`、`AssertHook` 以及多生产者并发压力测试。                                                                                                                                                    |
| [test_yaml_parser.cpp](../test/test_yaml_parser.cpp)                           | 点分路径与序列下标访问、标量与容器类型转换、`null`/`.inf`/`.nan` 往返、异常文件重载下的强异常安全、原子 `save()`、`onChange`/`offChange` 回调重入安全以及多线程读写并发测试。                                                                                                                                                                                                                                                                                                                                          |
| [test_shm.cpp](../test/test_shm.cpp)                                           | `Normal`、`Persistent` 与基于 `memfd_create()` 尺寸封存的 `Anonymous` 映射、`SHMOpenMode` 三元模式、活跃持有者 `EWOULDBLOCK` 拦截、`fork()` 父子共享以及 `SIGKILL` 崩溃残留恢复与存活订阅映射保持。                                                                                                                                                                                                                                                                                                                    |
| [test_mempool.cpp](../test/test_mempool.cpp)                                   | 64 字节对齐与布局校验、`WriteHandle`/`ReadHandle`（`sizeof == 32`）生命周期管理、`(offset, size)` 切片运算与溢出拦截、`as<T>()` 对齐及带默认初始化可平凡复制结构体校验、未提交槽位自动回收、内存池满载复用、48 位代次防 ABA 以及多线程并发压力零槽位泄漏测试。                                                                                                                                                                                                                                                         |
| [test_packet_buffer.cpp](../test/test_packet_buffer.cpp)                       | 三缓存行 `ControlBlock`（`kVersion = 3`）布局与版本不匹配校验、`<namespace>/<topic>` 编码、`tryReserve()`/`commit(handle, size, offset)`/`discard()`/`tryAcquire()` 流程、切片边界校验、丢帧统计、析构释放最新帧以及单写入端多读取端并发一致性测试。                                                                                                                                                                                                                                                                   |
| [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp)                             | CRTP `BasePublisher`/`BaseSubscriber` 概念校验、`final` 派生类与受保护生命周期及 `noexcept` 传播、编译期三通道分派（`Inline`、通过 `RawVariable<HeaderT>` / `is_raw_variable_v` 声明的定长与变长 `RawPool`，以及 FlatBuffers `SerializedPool`）、零堆内存 `FixedSlotAllocator`、`force_align: 16` 对齐校验、`Serializer<MsgT>::tryView(*handle)`、`serializeErrorCount()`/`deserializeErrorCount()`、O(1) 中途接入、`TopicHeader` v3 格式校验、`fork()` 跨进程零拷贝传输、`SIGKILL` 发布端重启恢复及多线程并发压力测试。 |
| [test_fbs_pubsub.cpp](../test/test_fbs_pubsub.cpp)                             | `miniawarch.flatbuffers` 构建规则与 `fbs_traits_gen` 反射生成端到端测试（覆盖 `test/fbs/*.fbs` 与内置 `miniawarch-comm-msgs` 的 `header.fbs`/`imu.fbs`/`servo.fbs`/`log.fbs`）：跨文件 `.fbs` 引用、`channel_mode_v` 与 `consteval getChannelMode<MsgT>()`、自动读取 `GetFullyQualifiedName()` 的 `TypeTag`、`FlatBuffersNativeTable` 自动序列化适配、经 `FlatBuffersTableMeta` 传递的根表 `file_identifier`（`"MLOG"`、`"TMSG"`）与递归 `force_align: 16`、复用目标对象解包时的默认字段清空、生成结构体只读时间戳访问函数自动探测（含 `Header`、`Imu` 与 `Servo` 同步）以及跨进程往返验证。 |
| [test_seam_synchronizer.cpp](../test/test_seam_synchronizer.cpp)               | CRTP `BaseSynchronizer` 概念与 `noexcept` 传播、窄整型与自定义 `TimestampTraits`、时间差上界校验、零上界精确匹配、跨通道到达乱序裁剪、三通道不同频率最优同步、满队列淘汰、乱序拒绝、64 位极值差值、只移动句柄、强异常安全及与 `comm::ipc` 联合轮询同步测试。                                                                                                                                                                                                                                                               |
| [test_latest_time_synchronizer.cpp](../test/test_latest_time_synchronizer.cpp) | CRTP `BaseSynchronizer` 概念与只移动句柄条件裁剪、快慢通道前导与后随零阶保持上采样、降频/升频/停止发送后的主轴切换与恢复、`RateConfig` 参数校验与强异常安全、非零下标通道首次到达、极值时间戳、无时间戳消息单调到达记录及与 `comm::ipc` 联合轮询同步测试。                                                                                                                                                                                                                                                                             |

GitHub Actions 工作流（[ci.yml](../.github/workflows/ci.yml)）在每次推送与 Pull Request 合并至 `main` 时，在 `ubuntu-22.04` 与 `ubuntu-24.04` 环境下通过 `xmake build -g tests` 与 `xmake test -g tests -v` 自动执行 `release`、`debug` 与 AddressSanitizer + UndefinedBehaviorSanitizer 三组验证。

## 下一步

- [miniAWARCH 概览](README.zh_CN.md)
- [产品需求文档](PRD.zh_CN.md)
- [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
