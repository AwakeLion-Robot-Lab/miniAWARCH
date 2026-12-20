# miniAWARCH 分层架构与设计方案

采集进程把图像发布到共享内存后，状态估计、记录和监控进程可以各自借用同一帧。[产品需求文档](PRD.zh_CN.md)列出了这些场景的时限、平台要求和发布计划。

## 分层边界与依赖关系

箭头从调用方指向它依赖的模块，虚线表示规划中的依赖。应用可以在独立的 Linux 进程里直接使用通信层。`include/miniawarch/` 提供通用接口，板级适配层负责厂商 SDK 和引脚定义，下游应用决定采集频率、控制策略和故障处理方式。

```mermaid
flowchart TB
    App["下游应用与板级私有适配"]
    Core["miniawarch-core · 规划中：Node、RtNode、Executor、Lifecycle"]
    Comm["miniawarch-comm · layout、Serializer、Publisher、Subscriber、BaseSynchronizer、SEAMSynchronizer、LatestTimeSynchronizer；阶段一：zenoh-pico"]
    Utils["miniawarch-utils · Align、Crc、MpmcQueue、SpscQueue、Seqlock、MemPool、PacketBuffer、Logger、YamlConfig"]
    AL["miniawarch-al · SHM、Time、Event；规划中：RtThread、Linux HAL"]

    App -.-> Core
    App --> Comm
    Core -.-> Comm
    Core -.-> Utils
    Core -.-> AL
    Comm --> Utils
    Comm --> AL
    Msgs["miniawarch-comm-msgs · comm/msg"] --> Comm
```

## 操作系统与硬件抽象层 `miniawarch-al`

`miniawarch-al` 层以类型安全的 C++20 接口封装 Linux POSIX 系统接口。

### 共享内存 `osal/shm`

> [!TIP]
> **模块亮点**
>
> - 一套接口统一支持常规共享内存、断电持久化映射与父子匿名映射，进程在用户态直接访问同一组共享物理页，无需经过内核缓冲区拷贝。
> - 借助排他文件锁区分活跃写入与崩溃残留，发布端异常退出重启时自动清理并重建共享内存段，同时不影响仍在读取旧物理页的存活订阅端。
> - 提供 `(st_dev, st_ino)` 对象身份核验与非阻塞 Linux OFD 字节锁，为跨进程存活检测、重连与异常清理提供内核级依据。

[shm.hpp](../include/miniawarch/osal/shm.hpp) 与 [shm_impl.hpp](../include/miniawarch/impl/osal/shm_impl.hpp) 提供模板类 `SHM<SHMType>`，支持三种映射模式：

- `SHMType::Normal`：映射至 `/dev/shm/aw_<name>` 的标准 POSIX 共享内存。
- `SHMType::Persistent`：基于持久文件映射并在系统重启后保留的共享内存。
- `SHMType::Anonymous`：基于 `memfd_create()` 与尺寸封存（`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`）创建、在父子进程之间共享的匿名内存映射。

`isOwner()` 和 `isCreated()` 分别报告所有权和创建状态。`SHMOpenMode` 支持 `CreateExclusive`、`CreateOrRecover` 和 `OpenExisting`。创建者先取得非阻塞排他文件锁，再调整对象大小。原持有者退出后，`Normal` 解除旧名称绑定并创建同名对象，`Persistent` 接管原文件并保留数据。订阅端以 `OpenExisting` 接入，旧映射在发布端重启后仍然有效。`SharedObjectIdentity` 用设备号和 inode 标识映射对象。订阅端通过 `tryReconnect()` 重新打开同名主题，详见[进程退出后的通信恢复](#进程退出后的通信恢复)。

### 时钟与周期等待 `osal/time`

> [!TIP]
> **模块亮点**
>
> - 用独立类型在编译期隔离单调时钟与墙上时钟，防止系统时间跳变干扰控制周期计算。
> - 64 位 `Duration` 全程采用饱和算术，在整数边界安全截断，避免时间差溢出回绕。
> - `PeriodicTimer` 自动重试信号中断，任务超时后以 O(1) 步长锁定绝对周期时间网格，并通过 `TickInfo` 准确上报调度抖动与错过的周期数。

![miniAWARCH 实时时钟与周期定时器流水线](assets/diagrams/osal-time-pipeline.zh_CN.svg)

[time.hpp](../include/miniawarch/osal/time.hpp) 与 [time_impl.hpp](../include/miniawarch/impl/osal/time_impl.hpp) 提供面向高频控制与系统计时的时间抽象：

- **8 字节饱和时长 `Duration`**：保存有符号 64 位纳秒整数并满足可平凡复制。加减法、整数倍率缩放以及对最小值取反均在 64 位边界饱和截断。浮点工厂函数 `fromSecondsDouble()` 与 `fromFrequency()` 在取整前校验有限值与双精度可精确表示的整数范围。
- **编译期时钟域隔离**：模板基类 `TimePointBase<Derived>` 派生两个独立的 8 字节类型 `MonotonicTimePoint` 与 `RealtimeTimePoint`，分别对应 `CLOCK_MONOTONIC` 与 `CLOCK_REALTIME`。跨时钟域相减或比较会在编译期直接报错。
- **精确 POSIX `timespec` 互转**：`nsToTimespec()` 在负时间戳下将纳秒字段归一化至 `[0, 999'999'999]`，`timespecToNs()` 对负秒数先向零偏移 1 秒再转换，保证 64 位极值双向无损转换。
- **可重试信号中断的等待函数**：`sleepUntil()` 基于 `clock_nanosleep` 绝对时间模式等待并在收到 `EINTR` 时重试；`sleepFor()` 计算绝对单调截止时刻后复用 `sleepUntil()`；`spinUntil()` 轮询单调时钟并按架构发出退让指令，ARM/AArch64 执行 `yield`，x86/x86_64 执行 `__builtin_ia32_pause()`。
- **固定周期锁定 `PeriodicTimer` 与 `Stopwatch`**：`PeriodicTimer` 按固定周期整数倍推进目标唤醒时刻。发生超时时，`wait()` 在 O(1) 时间内计算跳过节拍数并前推至下一网格点，返回包含期望时刻、实际时刻、时间增量与错过周期数的 `TickInfo`，同时累计 `tickCount()` 与 `missedTickCount()`，把降频或告警策略交给上层决定。`Stopwatch` 提供单调耗时测量与基于单次采样的 `lap()` 分段计时。

### 事件通知与等待集合 `osal/event`

> [!TIP]
> **模块亮点**
>
> - `Event` 封装非阻塞 Linux `eventfd`，`notify()` 自动保存并恢复 `errno`，可在信号处理函数中安全唤醒等待循环。
> - `WaitSet<MaxEntries>` 采用编译期固定数组，零堆内存分配，可同时等待 `Event` 与任意 Linux 文件描述符，并支持纳秒级单调绝对截止时刻。
> - `WaitResult::events` 指向内部独立快照数组，遍历就绪事件期间可安全增删或修改已注册描述符。

[event.hpp](../include/miniawarch/osal/event.hpp) 与 [event_impl.hpp](../include/miniawarch/impl/osal/event_impl.hpp) 提供零堆内存分配的事件唤醒与多路复用等待能力：

- **`Event`（`EventMode::Nonblock` 与 `EventMode::Semaphore`）**：创建只允许移动的 `eventfd` 对象，通过 `duplicate()`（`F_DUPFD_CLOEXEC`）在同进程内复制句柄，通过 `sendTo()` 与 `receiveFrom()` 携带 8 字节 `EventTransferHeader` 经 Unix 域套接字以 `SCM_RIGHTS` 跨进程传递并核验事件模式（启用 `MSG_NOSIGNAL` 与 `MSG_CMSG_CLOEXEC`），或通过 `adoptFd(fd, mode)` 显式指定模式接管已打开描述符并统一启用 `O_NONBLOCK` 与 `FD_CLOEXEC`。`EventMode::Nonblock` 将多次通知合并并在读取时归零返回累计值；`EventMode::Semaphore` 启用 `EFD_SEMAPHORE`，每次读取递减 1 并返回 `1`。`notify()` 校验 `1 <= count < UINT64_MAX`、在 `EINTR` 时重试、保持 `errno` 不变，计数器饱和（`EAGAIN`）时立即返回 `false`。`tryWait()`、`wait()`、`waitFor(Duration)`、`waitUntil(MonotonicTimePoint)` 与 `reset()` 自动处理信号中断、按绝对单调截止时刻重算剩余时间，并在多线程竞争消耗或永久读取错误下保持行为确定。
- **`WaitSet<MaxEntries>`**：以编译期容量 `MaxEntries`（默认 `32`）内联保存 `pollfd` 数组、调用方 `tag` 与 16 字节 `ReadyEvent` 快照缓冲区。`add()`、`addFd()`、`modifyFd()`、`remove()` 与 `removeFd()` 校验容量上限和唯一性，移除操作以 O(1) 尾部交换完成。`tryWait()`、`wait()`、`waitFor(Duration)` 与 `waitUntil(MonotonicTimePoint)` 返回包含 `WaitStatus`（`Ready`、`Timeout`、`Empty`、`Error`）、就绪切片 `events` 与错误码 `error_code` 的 `WaitResult`，并原样保留内核上报的 `POLLERR`、`POLLHUP` 与 `POLLNVAL` 状态位。

### 规划中的 OSAL 与通用 Linux HAL 模块

阶段一实现 `osal/rt_thread.hpp`，提供普通线程与实时调度优先级、CPU 亲和性绑定、内存锁定与线程调用内存上限配置；阶段三结合 ARM64 目标开发板验证，在 `include/miniawarch/hal/` 中实现 `gpio.hpp`、`pwm.hpp`、`spi.hpp` 与 `uart.hpp` 通用 Linux 外设驱动抽象。

## 基础工具层 `miniawarch-utils`

`miniawarch-utils` 层提供内存对齐与 2 的幂工具、编译期查表 CRC 校验引擎、无锁队列、顺序锁同步机制、跨进程共享内存池、异步日志系统与线程安全 YAML 配置管理。

### 内存对齐、无锁队列、顺序锁同步机制与共享内存池

> [!TIP]
> **模块亮点**
>
> - 无锁队列、顺序锁与共享内存池在热路径全程无锁、零堆内存分配，按 64 字节缓存行隔离消除多核伪共享。
> - `MemPool` 为每个槽位记录 48 位代次与 64 位所有权位图，配合进程本地无锁句柄计数 `local_handles_`，支持定向回收异常退出读取端的占位且不影响其他活跃读取端。
> - 只允许移动的 `WriteHandle` 与 `ReadHandle` 类型分离，编译期阻止订阅端误写共享内存，离开作用域自动归还槽位。

![miniAWARCH 无锁队列与顺序锁同步机制](assets/diagrams/utils-lockfree-primitives.zh_CN.svg)

- **`utils/align`**：位于 [align.hpp](../include/miniawarch/utils/align.hpp)，提供 64 字节缓存行常量 `kCacheLineSize`、限定标准无符号整数类型的 `isPow2()` 与 `isPow2Capacity()`、带溢出保护的 `alignUp()` 与 `roundUpPow2()` 以及指针地址校验 `isAligned()`，被无锁队列、共享内存池、控制块、日志原子计数器与主题头部布局直接调用。
- **`MpmcQueue<DataT, Allocator>`**：位于 [mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp) 与 [mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp)。该有界多生产者多消费者无锁环形队列将容量向上取 2 的幂并用位掩码寻址，每个槽位携带原子序号区分可写入、可读取与复用状态，读写索引位于独立的 64 字节缓存行。编译期校验无锁与无异常赋值属性，并提供 `getWritePosition()` 支持刷新屏障。
- **`SpscQueue<DataT>`**：位于 [spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp) 与 [spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp)。该单生产者单消费者无锁环形队列将读写索引按 64 字节缓存行隔离，支持在对齐原始存储上原地构造与基于 `std::launder` 的显式析构。
- **`Seqlock` 顺序锁**：[seqlock.hpp](../include/miniawarch/utils/seqlock.hpp) 提供 `seqlockWrite()`、`seqlockReadSequential()` 和 `seqlockReadLatest()`。发布端将槽位顺序号写成奇数，通过 `std::atomic_ref` 复制内联消息或写入三个原子描述符字段，随后写入偶数并推进 `head`。订阅端在复制前后核对目标顺序号。发生并发覆盖时，最新读取重新定位到最新提交，顺序读取从仍可用的最早位置重试。单次顺序锁读取最多尝试 16 次。
- **`MemPool` 共享内存池**：[mempool.hpp](../include/miniawarch/utils/mempool.hpp) 和 [mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp) 将 64 字节对齐的区域分为 `PoolHeader`、`FreeAllocRing`、`SlotMetaTable` 和 `SlotData`。`tryAlloc()` 从轮转起点索引 `idx` 开始查找，最多检查 `depth` 个槽位。成功占用空闲槽位后更新 48 位代次，返回只允许移动的 `WriteHandle`。`data()`、`size()` 和 `as<T>()` 用于写入，未提交的句柄析构时自动释放引用。`tryAcquire(slot, generation, size, offset)` 检查字节范围和代次，在登记持有位后再次核对代次，返回 32 字节的 `ReadHandle`。`data()` 指向 `slot_base + offset`，`as<T>()` 检查类型、对齐和边界。同一映射的每个槽位用一个本地原子字记录 48 位代次和 16 位句柄数，最后一个本地句柄释放时才清除共享位图中对应的标记。

### 异步日志系统 `utils/logger`

> [!TIP]
> **模块亮点**
>
> - 实时线程写入定长内联 `LogEvent` 全程零堆内存分配；常规与关键双队列分开投递，高频普通日志满载时仍保障 `ERROR` 与 `FATAL` 独立传输。
> - 运行时标签与关键字过滤配置通过无锁双缓冲原子切换，高频日志提交路径完全无锁读取。
> - `FileAppender` 以定长缓冲聚合写入、按体积轮转并在关键级别强制 `fsync()`，兼顾 SD 卡与 eMMC 寿命及崩溃日志持久化；紧凑对象尺寸与 256 KiB 默认工作线程内存预留兼容 `mlockall`。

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
> - `fromFile()` 与 `reload()` 先在独立临时解析树完成全量校验再原子切换，配置文件损坏时当前生效参数保持完整。
> - `save()` 依次执行同目录临时文件写入、`fsync()`、`rename()` 与父目录 `fsync()`，防止写入中途断电造成配置文件截断。
> - 读写分离锁支持点分路径与容器强类型访问，`onChange()` 在释放独占锁后再触发回调，支持回调内部安全重入读写与注销监听。

![miniAWARCH 线程安全 YAML 配置与热更新流水线](assets/diagrams/utils-yaml-pipeline.zh_CN.svg)

[yaml_parser.hpp](../include/miniawarch/utils/yaml_parser.hpp) 与 [yaml_parser_impl.hpp](../include/miniawarch/impl/utils/yaml_parser_impl.hpp) 基于 `rapidyaml 0.16.0` 提供线程安全的强类型配置读写功能：

- **读写分离锁与点分路径导航**：内部通过 `std::shared_mutex` 支持多线程并发读取与独占修改。点号分隔路径（例如 `sensors.imu.0.rate_hz`）可导航嵌套映射与序列索引，写入时自动创建缺失的中间映射节点并校验序列下标范围。
- **严格类型转换**：`get<T>()` 与 `set<T>()` 支持布尔值、有符号与无符号整数、浮点数（含 `.inf`、`-.inf` 与 `.nan`）、`std::string`、`std::vector<T>` 与 `std::array<T, N>`。非法格式与数值越界立即抛出异常。
- **强异常安全加载与热重载**：`fromFile()` 与 `reload()` 先在独立临时树中完成整文件读取与解析，验证通过后再构造实例或持有独占锁交换状态。
- **防止断电损坏的原子保存**：`save()` 先在目标文件同目录写入临时文件并调用 `fsync()`，随后以 POSIX `rename()` 原子替换目标文件并对父目录执行 `fsync()`。
- **锁外重入安全变更通知**：`onChange()` 与 `offChange()` 按键前缀监听值变更。模块在独占锁内复制匹配回调快照，释放锁后再逐一调用，回调内部可以安全读写配置或注销监听。阶段二配套双原子缓冲无锁快照结构，将已校验参数结构体同步至实时控制循环。

### 循环冗余校验工具 `utils/crc`

> [!TIP]
> **模块亮点**
>
> - 无需配置全局指令集编译参数，首次调用自动探测并分派 CPU 硬件加速路径（x86_64 AVX-512/`VPCLMULQDQ`/`SSE4.2` 与 AArch64 ARMv8 `+crc`），无对应指令时自动运行去重 `Slicing-by-8` 查表实现。
> - 单套纯头文件模板同时覆盖编译期 `constexpr` 求值、适配分片总线的流式更新与免重读载荷的校验和拼接 `combine()`，全程零堆内存分配且 `noexcept`。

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
> - **大载荷与变长数据采用轻量句柄零拷贝共享，优于整块内存拷贝**：图像、点云等载荷在物理内存中只存一份，跨进程仅传递 24 字节纯整数描述符，多订阅进程按各自页表并发直接读取，传输耗时不随载荷体积线性增长。
> - **编译期按消息体积与结构自动分派三类通道**：统一使用 `Publisher<MsgT>` 与 `Subscriber<MsgT>`，不超过 64 字节的小定长 POD 走内联顺序锁环，大定长与变长 POD 走零拷贝内存池，含动态容器的非 POD 走序列化池。
> - **非 POD 槽内零堆尾对齐编码，兼顾板内直接读取与跨机外发**：`FixedSlotAllocator` 在共享内存槽位末尾原地编码且无字节搬移，本机可通过 `tryView()` 原地零拷贝读取，规划中的 `zenoh-pico` 桥接可直接借用同一句柄转发切片，无需板端二次转码并直接对接 Foxglove 与 MCAP。
> - **构建期从 `.fbs` 自动生成协议特征并在编译期拦截误用**：自动导出通道模式、`file_identifier` 与递归内存对齐约束，按通道类型裁剪不适用接口，编译期拦截误传只读视图类 `Foo` 等常见调用错误。
> - **进程异常退出定向回收、发布端重启重连与旧句柄保活**：Linux OFD 字节锁与位图可定向清理 `SIGKILL` 订阅端占位；发布端重启后调用 `tryReconnect()` 切换新段，已借出的旧句柄数据仍完整可读。
> - **同一主题同时支持最新状态与连续采样**：每个订阅端独立选择 `Latest` 或 `Sequential`，并通过 `ReceiveInfo::missed` 精确汇报跳过的提交数量。

[layout.hpp](../include/miniawarch/comm/layout.hpp)、[serializer.hpp](../include/miniawarch/comm/serializer.hpp)、[base_publisher.hpp](../include/miniawarch/comm/base_publisher.hpp)、[base_subscriber.hpp](../include/miniawarch/comm/base_subscriber.hpp)、[packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp)、[publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp) 与 [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) 在 CRTP 基类 `BasePublisher<Derived, MsgT>` 与 `BaseSubscriber<Derived, MsgT>` 之上实现基于 POSIX 共享内存的单写入端多读取端主题通信。每个订阅端可独立选择读取最新值或顺序读取。

主题可以用 `imu` 这样的单段名称，也可以用 `robot/sensors/imu`。`layout::encodeTopicShmName()` 逐段校验路径，将前 200 个字符内的 `/` 替换为 `_`，再附上完整名称的 16 位十六进制 FNV-1a 校验值。`SHMType::Normal` 在 `/dev/shm` 下为对象添加 `aw_` 前缀。这样，`robot/imu` 和 `robot_imu` 各自拥有独立的共享内存对象。

创建定长消息发布端时使用 `Publisher<MsgT>(topic, depth)`。变长消息和序列化对象还需要在 `depth` 前指定单个槽位的最大字节数 `capacity`。`depth` 必须是大于等于 2 的二次幂，内联环默认有 64 个槽位，池通道默认有 8 个。订阅端从主题头部读取这些参数。

#### 定长 POD 流水线（`Inline` 与定长 `RawPool`）

![miniAWARCH 定长 POD 共享内存跨进程通信流水线](assets/diagrams/comm-ipc-pipeline.zh_CN.svg)

不同核心频繁更新同一缓存行中的独立变量，会反复使其他核心中的缓存副本失效。通信层以 64 字节作为缓存行隔离单位，也用它划分两种定长 POD 通道：

- **`ChannelMode::Inline`（`sizeof(MsgT) <= 64` 字节）**：满足 `RawPodMessageCpt` 的小定长结构体通过按 64 字节内存对齐的 `/dev/shm` 内联顺序锁环（默认深度 64）传输，使用 C++20 `std::atomic_ref` 原子字节读写与值语义 `publish(const MsgT&)` / `subscribe(MsgT&)` 收发。
- **定长 `ChannelMode::RawPool`（`sizeof(MsgT) > 64` 字节）**：大定长结构体经 `Publisher<MsgT>::tryLoan()` 申请可写槽位，通过 `WriteHandle` 原地写入 `/dev/shm` 物理内存页，经 `publish(std::move(handle))` 提交（`offset = 0`、`size = sizeof(MsgT)`），订阅端经 `Subscriber<MsgT>::tryBorrow()` 与 `ReadHandle::as<MsgT>()` 并发零拷贝读取。

#### 变长与非 POD 流水线（变长 `RawPool` 与 `SerializedPool`）

![miniAWARCH 变长与非 POD 共享内存跨进程通信流水线](assets/diagrams/comm-ipc-variable-pipeline.zh_CN.svg)

变长原始 POD 与非 POD FlatBuffers 消息复用同一套 `PacketBuffer` 与 `MemPool` 存储平面，统一按 `Publisher<MsgT>(topic, capacity, depth)` 构造显式容量发布端。

共享内存中的偏移量从主题映射的起点算起。内联通道在头部后直接排列顺序号和消息。池通道按以下顺序放置控制块、槽位及描述符：

| 区域                      | 所在头文件                                                         | 内存布局与职责                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                            |
| ------------------------- | ------------------------------------------------------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| 主题头部 `TopicHeader` | [layout.hpp](../include/miniawarch/comm/layout.hpp) | 版本 4，大小 256 字节，按 64 字节对齐。缓存行 0 保存就绪标记 `AWIPC`、版本、`type_size`、`type_align`、`depth`、`type_id`、`total_bytes`、`inline_stride`、`channel_mode`、`serializer_id` 和 `capacity`。序列化对象的 `type_size` 为 0，`type_align` 来自 `Serializer::kSlotAlignment`。`typeId`、`rawVariableTypeId` 或 `serializedTypeId` 生成类型标识。缓存行 1 隔离内联 `head`，缓存行 2 保存 `topic_state` 和 `active_sub`。字节 191 用作发布端 OFD 锁坐标，192 至 253 分配给 62 个订阅端。 |
| `PacketBuffer` 控制块 | [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp) | 版本 4，位于偏移量 256 至 447。三条 64 字节缓存行依次存放配置、池通道发布进度 `head` 和丢弃计数 `dropped`。`tryReserve()` 借出写入句柄，`commit()` 提交后把它保留在发布端本地的 `handles_`（`handle_ring_t`）中，`discard()` 释放中止写入的槽位并记录丢弃。 |
| `MemPool` 与数据槽位 | [mempool.hpp](../include/miniawarch/utils/mempool.hpp) | 版本 3，从偏移量 448 开始。池头部和 `FreeAllocRing` 各占 64 字节，每个槽位的状态占 64 字节，数据步长为 `alignUp(capacity, 64)`。池深度默认为 8；变长 `RawPool` 和 `SerializedPool` 以 `Publisher(topic, capacity, depth)` 构造。 |
| 描述符环 | [packet_buffer_impl.hpp](../include/miniawarch/impl/utils/packet_buffer_impl.hpp) | 内存池后依次存放 `depth` 个 8 字节顺序号和 `depth` 个 24 字节描述符。每个描述符含 `slot`、`generation` 和 `(offset << 32) \| size`。发布端写完条目后推进 `head`。 |
| 内联环 | [seqlock.hpp](../include/miniawarch/utils/seqlock.hpp) | 默认深度 64，`TopicHeader` 后面是 512 字节顺序号和 4096 字节数据区。槽位 0 从偏移量 768 开始，整个对象占 4864 字节。订阅端通过 `std::atomic_ref` 复制指定样本。 |

### 设计思考（一）：定长 POD 的双通道、共享货架与本地视图

通信模块对实时性要求最高，是**整个框架中最核心的部分**。最初设计 `comm/ipc` 时，只面向传感器采样、执行器指令与相机图像这类定长 POD 消息，参考了 Intel DPDK `mbuf` 内存池与共享内存传递坐标的思路，先确立了整套通信框架的四个基础边界：

1. **三层底层角色分工：`SHM`、`MemPool` 与 `PacketBuffer`**
   - **`osal::SHM`（原始共享字节区）**：向 Linux 申请一段无结构连续物理内存（`/dev/shm`），多个进程各自调用 `mmap(MAP_SHARED)` 建立页表映射。普通读写请求直接经由处理器 MMU 与页表命中同一组物理 RAM 内存页，全程在用户态完成，无需经过内核态缓冲区二次拷贝。
   - **`utils::MemPool`（共享货架）**：把无结构字节区规范为固定数量、按 64 字节边界对齐的定长槽位区 `SlotData`，并配齐每个槽位的状态表 `SlotMetaTable`，统一记录槽位代次 `generation` 与使用状态。
   - **`utils::PacketBuffer`（到货公告栏）**：架在内存池之上，通过顺序锁向外公布 24 字节纯整数描述符，告知所有订阅进程当前可用帧位于哪个槽位、属于哪个代次以及有效字节长度。

2. **为什么以 64 字节为界划分编译期双通道**
   - 处理器在主存与核心私有缓存之间搬运数据的最小单位是一条 64 字节缓存行；不同核心高频修改同一缓存行内的独立变量会反复使对方缓存失效（伪共享）。因此通信层既要求高频原子字段按 `alignas(64)` 独占缓存行，也直接以 64 字节作为编译期双通道分界线：
     - **不超过 64 字节的小定长 POD（`ChannelMode::Inline`）**：以 800 Hz、每帧 40 字节的 `Imu` 为例，单帧刚好落入一条缓存行，直接在 `/dev/shm` 的内联顺序锁环形数组（默认 64 槽，覆盖 80 毫秒）中通过 `std::atomic_ref` 完成原子读写。如果将这类小消息放入 `MemPool` + `PacketBuffer`，每 1.25 毫秒都要执行槽位分配、代次更新、状态表修改与描述符发布，多个高频订阅端还会聚集在最新槽位的同一条元数据缓存行上互相触发缓存失效，单槽占用体积增加，默认 8 槽容错窗口也会缩窄至 8.75 毫秒。
     - **超过 64 字节的大定长 POD（`ChannelMode::RawPool`）**：以 2 MB 相机图像为例，如果允许退回内联顺序锁环，每帧整块拷贝会显著拉长顺序锁写入区间，导致订阅端反复校验失败并丢帧。因此编译期按 `sizeof(MsgT) > 64` 严格分流，取消大载荷降级内联路径，非法 `depth`（非 2 的幂或小于 2）在构造函数入口立即抛出 `std::invalid_argument`。

3. **共享物理内存、进程本地视图与进程私有句柄的边界**
   - **载荷在 `/dev/shm` 物理内存中始终只有一份**：对于 8 个槽位、每帧 2 MB 的图像主题，即使同时连接 10 个订阅进程，物理内存中也只占用 1 份 16 MB 载荷。
   - **各进程中的 `Publisher` / `Subscriber`、`PacketBuffer` 与 `MemPool` 都是轻量本地视图**：Linux 开启地址空间布局随机化（ASLR）后，同一段 `/dev/shm` 映射到进程 A 的虚拟基址可能是 `0x7f1a0000`，映射到进程 B 可能是 `0x7f820000`。每个进程必须在私有内存中保存几十至两百字节的指针视图对象（类似 `std::span`），才能将槽位编号换算为当前进程合法的虚拟地址。
   - **跨进程只交换 24 字节整数描述符，`WriteHandle` 与 `ReadHandle` 属于进程私有句柄**：裸指针与句柄对象本身无法跨进程传递。参照 ROS 2 `rclcpp::LoanedMessage` 的所有权转移语义，发布端调用 `tryLoan()` 获取本进程构造的可写 `WriteHandle`，原地写入物理槽位后通过 `publish(std::move(handle))` 移交所有权（未移交的句柄析构时自动归还槽位）；订阅端读取整数描述符后，由本进程 `MemPool` 视图按自身映射基址重建只读 `ReadHandle`，离开作用域自动释放。将可写与只读句柄拆为两个独立类型，可在编译期阻断订阅端误写共享内存。

4. **共享内存介质选择、模块拆分与 CRTP 静态基类**
   - `memfd_create(2)` 具备进程退出自动回收与尺寸封存优势，但内核不建立全局名称表，独立进程之间必须引入中心守护进程或额外的 `AF_UNIX` + `SCM_RIGHTS` 监听线程传递文件描述符。为了保持无中心守护进程与零额外后台线程，`SHMType::Normal` 继续采用 `shm_open()` 搭配 `SHMOpenMode` 三元打开模式（`CreateExclusive`、`CreateOrRecover`、`OpenExisting`）与发布端独占 `flock` 实现异常退出后自动清理重建（订阅端不持有 `flock`，避免阻断发布端重启恢复）；`SHMType::Anonymous` 采用 `memfd_create()` 加尺寸封存服务父子进程共享；`SHMType::Persistent` 依托磁盘文件持久化。
   - 同步完成三项结构划分：将线格式契约与 `<namespace>/<topic>` 编码拆分至 [layout.hpp](../include/miniawarch/comm/layout.hpp)；将通用 `PacketBuffer` 下沉至 [packet_buffer.hpp](../include/miniawarch/utils/packet_buffer.hpp)；为发布端与订阅端建立 CRTP 静态基类 `BasePublisher` 与 `BaseSubscriber`，在零虚函数表开销下支撑本地 IPC、实时通道与未来远程桥接复用，并在编译期按通道类型裁剪不适用接口。

### 设计思考（二）：从定长 POD 到变长 POD、非 POD 与编译期特征生成

定长 POD 双通道定型之后，把场景往感知、规划方向延伸，马上遇到两个绕不开的现实问题：一是实际数据经常是变长的（例如点云点数或图像特征点数逐帧变化），二是很多上层算法直接使用 `pcl::PointCloud` 这类包含 `std::vector`、`std::string` 的非 POD 对象，不可能要求所有业务代码全部改为定长数组。

把这两类需求拆开来看，各自的数据路径其实很清楚：

- **变长 POD 大消息**：底层沿用固定步长 `MemPool`。创建内存池时按单帧上限 `capacity` 划分槽位，发布端在槽位里先写入定长头，再紧跟着写入连续元素字节，提交时在描述符中记录从槽位起点算起的实际有效字节数 `size`。订阅端获取 `ReadHandle` 后直接按这段长度原地读取，全程不需要序列化。
- **非 POD 消息**：对象内部持有发布进程的私有堆指针，跨进程地址空间无法直接读取。写入共享内存前必须先做一次扁平化编码，读取端再按需原地视图读取或还原回 C++ 对象。

顺着这个思路，最初想给板内非 POD 搭配一个极速的纯 C++ 二进制序列化器（如 `zpp_bits`），编解码几乎可以接近内存带宽上限；也考虑过直接在 `MemPool` 上增加枚举区分通道类型。后来仔细考虑发现，内存池在所有池模式下承担的工作完全相同，只是管理原始字节块和所有权状态，通道模式、序列化器标识与容量校验留在协议层的 `TopicHeader` 才合适，底层 `utils` 应该保持单纯。

真正需要权衡的地方，出现在把本机 IPC 和跨机 TCP（`zenoh-pico`）放在一起考量的时候。极致 IPC 看重零拷贝和最低延迟，跨机通信则要照顾主机端（Foxglove、PlotJuggler、`rqt` 等工具）的直接解码和易用性。如果板内非 POD 槽位里存放的是只有 C++ 能够解码的私有格式，等到需要向主机发送数据时，板上的桥接进程就得先反序列化重建对象，再重新编码成跨语言格式发往 TCP，主机端还要再解码一次。整个传输过程经历两次编码和两次解码，主机观测延时和板卡 CPU 开销都会明显升高。

中间还设想过“双句柄分发”的做法：数据写入共享内存后，如果存在 `zenoh_pub` 订阅，就直接给出两个 `ReadHandle`，一个给本地 IPC，一个给 Zenoh 外发，以为这样只多占用一个句柄的内存就能同时兼顾两边。按物理内存仔细核对后发现，这套办法只对两类载荷成立：一是定长 POD 或槽内连续布局的变长 POD（`MemPool` 本身带有原子所有权追踪，本地订阅端和 `zenoh_pub` 各自借出 `ReadHandle` 指向同一块物理内存，本地零拷贝读取，外发端单独编码一次）；二是本地 IPC 和 Zenoh 共用同一份跨进程与跨设备通用的线格式的非 POD 载荷。只要板内和外发采用两套不同的字节排布，就必须执行两次编码、占用两份槽位内存，这笔开销省不掉。

顺着这个结论继续思考，能够优化的方向只剩一条：在统一跨进程与跨设备线格式的前提下，直接选用更快的通用序列化器。为了拿到真实对比依据，在同一台机器环境（AMD Ryzen 9 7945HX、MSVC 14.50 `/O2` Release、预分配 512 KB 固定槽位、7 轮中位数）下实测了 `zpp_bits v4.7.7`、`flatbuffers v25.12.19`、`fast-cdr v2.4.0` 与 `protobuf-cpp 36.2` 在 40 字节 `Imu`、4 KB 嵌套 `PathPlan` 与 160 KB 变长 `PointCloud` 三类载荷下的往返耗时：

![miniAWARCH 序列化器往返耗时实测对比](assets/diagrams/comm-serializer-benchmark.zh_CN.svg)

实测结果表明，在 4 KB 嵌套非 POD 载荷上，`FlatBuffers` 编码加零拷贝校验读取总耗时仅 `380.3 ns`（读取仅 `29.2 ns`），快于 `Fast-CDR`（`2337.6 ns`）与 `Protobuf`（原生生成对象 `2548.9 ns`，经 C++ 结构体转换 `3166.1 ns`）；在 160 KB 变长点云上，尾对齐原地写入加零拷贝读取总耗时 `2.65 μs`（单次读取 `18.9 ns`），同时原生对接 Foxglove 与 MCAP，板卡桥接进程不再产生二次转码。因此 [serializer.hpp](../include/miniawarch/comm/serializer.hpp) 直接基于 `FlatBuffers`（`v25.12.19`）实现 `FixedSlotAllocator`、`SerializerTraits<MsgT>` 与 `Serializer<MsgT>`，并借助 24 字节 `PacketBuffer::Descriptor` 与 32 字节 `MemPool::ReadHandle` 在不增加句柄体积的前提下保存尾对齐 `(offset, size)` 切片。

通道与线格式确定后，实际使用 `.fbs` 消息时又遇到另一层工程问题：如何把通道分派与元信息维护前移到构建期和编译期，减少手写样板并规避调用方配置失误。如果每次发布或订阅变长 POD 都需要手工套用 `RawVariable<HeaderT>` 或补写 `is_raw_variable_v<HeaderT>`，每次新增非 POD 表都要手工特化 `SerializerTraits<FooT>`、重复填写 `file_identifier` 与 `force_align` 内存对齐要求，或者不小心把 `flatc` 生成的线格式只读视图类 `Foo` 误传进 `Publisher<Foo>`，业务代码与 `.fbs` 模式定义之间就很容易出现脱节。

最初考虑过在 `.fbs` 的 `struct` 中直接加一个 `bool` 字段，期待由 `flatc` 生成头文件后让 C++ 编译器直接推导变长通道。顺着 `flatc --cpp` 的代码生成机制仔细核对后，会遇到两处明确限制：一方面，FlatBuffers 语法不允许为 `struct` 字段设置默认值，普通 `bool` 成员既无法在编译期按值求值，还会真实占用消息载荷字节；另一方面，标准 `flatc --cpp` 不会把自定义 `.fbs` 属性（如 `(raw_variable)`）、根表 `file_identifier` 以及嵌套表递归引入的 `force_align` 内存对齐要求导出为 C++ 编译期特征。

参考 ROS 2 `rosidl_generator_traits` 在构建期直接从模式语法树生成配对特征头文件的思路，并结合编译期概念自动识别机制，最终在保持现有头文件边界清晰的前提下将整个流程拆分为两层协作：

- **构建期反射生成配对特征头文件**：[xmake.lua](../xmake.lua) 中的 `rule("miniawarch.flatbuffers")` 对每个 `.fbs` 同步运行 `flatc --cpp --gen-object-api --gen-name-strings` 与 `flatc -b --schema --bfbs-filenames`，并由纯头文件宿主机工具 [fbs_traits_gen.cpp](../tools/fbs_traits_gen.cpp) 读取 `.bfbs` 二进制反射模式自动生成 `*_traits.hpp`，统一输出 `is_raw_variable_v<T>`、`channel_mode_v<T>`、携带根表 `file_identifier` 与递归 `force_align` 的 `FlatBuffersTableMeta<FooT>` 以及交叉校验 `static_assert`；一旦在 `table` 上标注 `(raw_variable)` 或声明超过 64 字节的内存对齐，构建阶段即直接报错终止。
- **编译期统一读取与自动适配**：[layout.hpp](../include/miniawarch/comm/layout.hpp) 提供 `consteval layout::getChannelMode<MsgT>()` 统一读取 `channel_mode_v<MsgT>`，并让 `TypeTag<MsgT>` 自动读取 `GetFullyQualifiedName()` 以保证跨编译器类型标识一致；[serializer.hpp](../include/miniawarch/comm/serializer.hpp) 通过 `FlatBuffersNativeTableCpt<MsgT>` 偏特化自动适配所有生成的原生表对象（解包时先写入全新临时对象再移动赋值，兼顾默认字段重置与强异常安全），同时在 `TopicContract<MsgT>` 中拦截误传视图类 `Foo` 或矛盾通道特化；[base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) 的 `TimestampTraits<MsgT>` 也同步支持识别生成结构体的只读访问函数（`timestamp_ns()`、`timestamp_us()`、`timestamp()`），让 `.fbs` 生成消息可直接用于 `SEAMSynchronizer` 与 `LatestTimeSynchronizer`。

确定这一实现边界后，各类载荷的通道分工保持清晰：

- 定长小消息（`ChannelMode::Inline`）、定长大消息（`ChannelMode::RawPool`）以及槽内连续布局的变长 POD 大消息（`ChannelMode::RawPool`，由 `.fbs` `(raw_variable)` 自动生成或经 `RawVariable<HeaderT>` / `is_raw_variable_v<MsgT>` 声明），全部保持零序列化与零拷贝直接读取，保留本机高频实时路径性能。
- 非 POD 消息（`ChannelMode::SerializedPool`，由 `FlatBuffersNativeTableCpt` 自动适配或自定义特化 `SerializerTraits<MsgT>`）经 `Serializer<MsgT>`（`FlatBuffers`）直接写入预分配共享内存槽位；本机订阅端通过 `Serializer<MsgT>::tryView(*handle)` 校验后原地零拷贝读取或按需调用 `subscribe(out)` 还原，`zenoh-pico` 桥接进程直接借出同一个槽位的 `ReadHandle` 直接转发精确 `(data(), size())` 字节切片，全程仅编码一次。

### 设计思考（三）：从实验室跑通到真机长期运行，协议为何从 v3 演进到 v4

三类通道全部跑通后，如果把这套通信放进真机里长时间运行，会发生什么？设想一台正在工作的机器人：相机进程持续往一个 8 槽共享内存池里发布图像，感知、录包和监控进程各自连上来读取；同时，IMU 以 800 Hz 往内联通道发送采样，同步器把多路传感器拼在一起送给上层算法。在所有进程按预期启动和退出的实验室环境里，v3 协议（`TopicHeader` v3、`PacketBuffer` v3、`MemPool` v2）可以平稳运行。把真机里常见的进程崩溃、重启、采样积压和单路停发逐一放进去推演并用多进程实验验证，整条链路就会一步步引出五处不得不改的底层设计。

先从最常见的一种意外问起：**如果某个订阅进程正在读取图像，突然因为内存超限被 Linux 用 `SIGKILL` 强制终止，共享内存池会怎样？** 在 v3（`MemPool` v2）里，`SlotMetaTable` 为每个槽位保存一个汇总引用计数 `ref`，另外维护一条无锁环形队列 `FreeSlotRing` 存放空闲槽位编号。假设发布端、进程 B 和进程 C 同时在使用 0 号槽位，该槽位的 `ref` 为 `3`；每当一个持有方销毁句柄，就把 `ref` 减 1，减到 `0` 再把槽位编号推回 `FreeSlotRing`。一旦进程 B 在持有 `ReadHandle` 期间被 `SIGKILL` 强制终止，它的析构函数根本来不及运行，它占用的那份引用就永远留在 `ref` 中。在默认 8 槽 `RawPool` 上连续启动 7 个订阅进程，各自借用不同帧后依次被 `SIGKILL` 强制终止，7 个槽位的 `ref` 全部停在 `1`，加上发布端本地保留的最新 1 帧，8 个槽位瞬间占满，发布端随后的 **1,000 次发布全部失败**（`droppedCount() == 1000`）。

看到这个现象，很自然会想到一个补救办法：让发布端检查哪个订阅进程退出了，把对应的 `ref` 减 1 行不行？顺着这个思路往下推，马上会撞上两道墙。第一，`ref = 3` 只记录了总数，无法分辨哪一份来自已终止的进程 B；强行扣减可能会把正在读取同一帧的进程 C 的引用减掉，让槽位被提前覆盖。第二，“把 `ref` 减到 `0`”和“把槽位编号推回 `FreeSlotRing`”分两步执行，进程恰好卡在两步之间被终止会让该槽位永久失踪，`FreeSlotRing` 入队做到一半崩溃还会阻塞后续所有槽位分配。

要同时拆掉这两道墙，最直接的思路是把“谁在占用”与“槽位是否空闲”合二为一。`MemPool` v3 取消了汇总计数 `ref` 和 `FreeSlotRing`，把每个槽位的元数据拆成 8 字节代次 `generation` 与 8 字节所有权位图 `owners`：第 0 位固定属于发布端，第 1 至 62 位分别属于最多 62 个读取端，第 63 位标记正在分配（发布端、进程 B 和进程 C 同时占用 0 号槽位时，`owners = 0b111 = 7`）。只要 `owners == 0`，该槽位自然空闲，仅保留一个 64 字节的 `FreeAllocRing` 保存轮询起点索引 `idx`。至于怎样可靠地判定哪一路订阅进程真的已经退出，把这件事交给 Linux 内核最稳妥：`TopicHeader` v4 在字节 `192..253` 划出 62 个锁坐标（配合 `active_sub` 掩码），每个订阅映射用自己独立打开的文件描述符加上 Linux 开放文件描述锁（OFD 锁，`F_OFD_SETLK`）。进程一旦被 `SIGKILL` 终止（哪怕还停留在僵尸态），内核立刻释放对应字节锁；存活的订阅进程即使被 `SIGSTOP` 挂起，这把锁依然归它持有。发布端在常规收发之外定期调用 `cleanupDeadSubscribers()`，取得已释放的字节锁后，只需一条原子 `fetch_and(~bit)` 就能幂等清零异常退出订阅端的占位，同一槽位上的其他正常订阅端完全不受影响（详见[进程退出后的通信恢复](#进程退出后的通信恢复)）。同一订阅进程内部可能同时借出同一槽位的多份 `ReadHandle`，因此在本地维护无锁原子数组 `local_handles_[slot]`（高 48 位代次、低 16 位计数），仅在本地计数从 `0` 变 `1` 时设置共享位、从 `1` 变 `0` 时清除共享位，全程不使用自旋锁。

订阅端崩溃回收理顺之后，顺着反方向继续问：**如果崩溃重启的是相机驱动（发布端），一直运行着的原订阅进程会发生什么？** 在 v3 里，新启动的相机进程清理旧名称后，在 `/dev/shm` 下以相同主题名创建了全新的共享内存对象（在内核中对应新的 inode），并连续发出第 201、202、203 帧共 1,000 帧图像。此时新打开的监控程序可以收齐全部 1,000 帧，一直运行的原订阅端收到的却是 **0 / 1,000 帧**，因为它只在构造时打开过一次共享内存，此后一直停留在已解绑目录名的旧内核对象上。

你可能会接着想到：那订阅端发现旧发布端退出，直接解除旧映射并重新打开同名共享内存不就解决了？再往前推一步就能看到风险：如果算法线程还持有重启前借出的第 103 帧 `ReadHandle` 正在计算，此刻直接解除旧映射，后续访问第 103 帧的像素指针就会立刻触发非法内存访问并导致进程崩溃。因此必须把“新帧去哪里读取”与“旧映射保留多久”分开管理。v4 在 `osal::SHM` 中增加 `(st_dev, st_ino)` 对象身份与非阻塞探测，在 `TopicHeader` v4 缓存行 2 加入 `topic_state`（正常退出时写入 `Closed`）并把字节 `191` 划作发布端 OFD 锁，让订阅端调用 `isSessionOk()` 就能准确识别发布端退出或对象已被替换。同时，`Subscriber` 将共享内存映射、`header`、`PacketBuffer` 与订阅端编号打包进带引用计数的 `session_t`，并向 `MemPool` 注册句柄获取与释放回调（`addRef()` 与 `releaseRef()`）。应用在维护周期调用 `tryReconnect()` 后，新的读取立即转向新对象；手里尚未释放的第 103 帧旧句柄依然持有旧 `session_t` 的引用，哪怕原 `Subscriber` 本身已经析构，旧像素数据仍然完整可读，直到最后一个旧句柄销毁后才解除旧映射。

现在发布端和订阅端的崩溃恢复都已补齐。继续往前想：**假设所有进程全程存活、没有一次崩溃，把 800 Hz 的 IMU 采样送给预积分或录包程序，是否就能一帧不漏地收齐？** 实测中连续发布 10 帧 IMU，v3 订阅端第一次读取直接拿到第 10 帧，再次读取返回空；如果上次读到序号 9、发布端接着提交了序号 10 至 14，下一次读取会直接跳到序号 14。更令人困惑的是，发布端的 `droppedCount()` 始终显示 `0`，说明每一帧都提交成功了。查看 v3 内存布局就能看到原因：`PacketBuffer` v3 在 `ControlBlock` 缓存行 1 内仅放置了唯一 1 组 24 字节最新描述符（`seq`、`head`、`desc_slot`、`desc_generation`、`desc_slice`），发布端本地也只用单个成员 `prev_` 保留最新 1 帧，每次提交都会覆盖上一帧描述符并立即释放 `prev_`；`Inline` 通道的 `subscribe()` 同样只跳转读取最新槽位。这种行为适合只关心当前状态的控制环，却让 IMU 预积分、里程计累计和录包程序既读不回中间样本，也无从得知跳过了几帧。

顺着这个缺口往底层推，既然内存池本来就有 `depth` 个槽位，能不能保留多帧历史描述符，让不同订阅端按自身需求选择读取方式？这里要兼顾内存布局：如果在 `ControlBlock` 中间塞入随池深度变化的数组，`MemPool` 的起始偏移就会跟着浮动。v4 的做法是在 `ControlBlock` 缓存行 1 中只保留递增发布进度 `head`，把长度为 `slot_count` 的 8 字节顺序号数组 `ring_seq_` 与 24 字节描述符数组 `ring_desc_` 放到 `MemPool` 末尾，既保持 `MemPool` 起始偏移恒定为 448 字节并满足 64 字节边界对齐，又能记录最近 `depth` 帧历史坐标。写入端本地 `pos_` 保存下一帧将要写入的从 0 开始的帧号（提交完成后等于 `ctrl_->head`），本地 `prev_` 扩展为最多保留 `depth - 1` 帧的弹性历史环 `handles_`（封装于 `handle_ring_t`）；内存池槽位紧张时，发布端按先进先出顺序释放最旧历史句柄并调用 `pool_.tryAllocSlot(slot)` 直接复用该槽位，至少保留最新 1 帧，保证发布继续非阻塞。两类通道的订阅端游标统一命名为 `next_pos_`，构造 `Subscriber` 时可选择默认 `ReceivePolicy::Latest`（读取最新帧）或 `ReceivePolicy::Sequential`（按顺序读取缓冲区中仍保留的历史样本），读取入口统一保持 `subscribe()` / `tryBorrow()`，并通过 `ReceiveInfo { sequence, missed, reconnected }`、`missedCount()` 与 `historyCapacity()`（`Inline` 为 `depth`，池通道为 `depth - 1`）准确汇报跳过的提交数（例如读完序号 9 后发布端提交 10 至 14，`Latest` 读取到 14 并汇报 `missed = 4`，`Sequential` 依次读完 10 至 14 且 `missed = 0`）。若单进程本地句柄达到 `kMaxRefCount` 上限导致暂时借用失败，通过 `pool_.isSlotInUse()` 确认该帧仍在池中后保持 `next_pos_` 不变等待重试（详见[连续采样与遗漏统计](#连续采样与遗漏统计)）。

单条通道具备了抗崩溃、可重连和连续采样能力之后，把视角拉高一层：**把多路传感器送进多通道同步器一起运行，还会出现新的边界问题吗？** 先看双目相机接入 `SEAMSynchronizer` 的场景。假设左、右相机各自使用默认 8 槽 `RawPool`，并把零拷贝 `ReadHandle` 直接送入默认每路容量 8 的 `SEAMSynchronizer`。运行中如果右相机突然停止发送、左相机持续拍照，同步器为了等待右相机配对，会把左相机送来的句柄逐帧存入队列，攒满 8 帧后就把左相机共享内存池的 8 个槽位全部占满。结果健康的左相机随后的 **1,000 次 `tryLoan()` 全部失败**，而且同步器自己的 `droppedCount()` 显示为 `0`，丢帧全部落在了正常运行的左相机发布端。

问题出在同步器占掉了发布端周转所需的最后两个槽位。v4 通过公共概念 `HasPoolSlotCountCpt` 让 `SEAMSynchronizer` 自动读取底层池深度，将零拷贝单路缓存上限收紧到 `min(max_buffered, max(1, pool_slots - 2))`，也就是 8 槽池最多缓存 6 帧，始终为最新帧和下一次写入各保留 1 个槽位，并配合 `setMaxBuffered<I>()`、`setMaxPendingSpan()` 与单调推进时间水印的 `pruneStale(now)` 清理滞留样本。针对只有 2 个槽位的极限小池（跨轮余量为 0），`SEAMSynchronizer::trySync()` 在未配对返回前主动释放双槽池句柄，`LatestTimeSynchronizer::syncAll()` 在每轮批次结束时通过 `finishBatch()` 释放双槽池句柄，确保一路停发不会阻塞正常通道继续发布（详见[长时间等待配对时如何保留写入空间](#长时间等待配对时如何保留写入空间)）。

最后再看另一种常见组合：**用 `LatestTimeSynchronizer` 将高频 IMU（触发通道）与低频视觉位姿融合送入控制环，在遇到微小时间抖动和单路静默时会怎样？** v3 的触发通道超时公式写在频率域上：$f_{\mathrm{estimated}} - 1 / \Delta t > k \cdot e$（默认 $k = 10$）。在实验里，高频通道仅仅在 `0 ms`、`1 ms`、`2.2 ms` 发送三帧后停发，0.2 毫秒的普通抖动让估计频率成为 `850 Hz`、估计误差成为 `166.7 Hz`，不等式右侧 $k \cdot e = 1666.7\text{ Hz}$ 已经大于估计频率 `850 Hz`。此后无论等待多久，不等式永远无法成立，同步器再也不会切换触发通道，低频通道随后发来的 100 帧产生 **0 组同步输出**。顺着这条路径继续排查，还暴露出同类边界问题：最快通道只发送 1 帧就停发会长期占用触发资格；零抖动输入遇到极小抖动会被误判为频率突变；低频位姿通道开机发完 1 帧就停发，经过整整 1 秒仍会被零阶保持反复复用，生成第 1,000 组过期数据送进控制环。

既然频率域的误差倍率在抖动下容易发散，v4 将触发通道超时判定放回更直观的周期域，默认按估计周期的 2 至 4 倍设定有界超时窗口，并配齐显式硬超时 `setPivotTimeout<I>()`（启动后即使只收到 1 帧也能按时切换触发通道）；为频率突变检测补充相对误差下限 `min_rate_error_ratio = 0.01`，消除零抖动流的误重置；同时增加样本年龄上限 `setMaxAge<I>()`、`expiredCount<I>()` 与全停发时的单调时间水印清理 `pruneExpired(now)`，防止陈旧位姿持续流进控制环（详见[按输入频率触发输出](#按输入频率触发输出)）。

| 演进维度 | v3（`TopicHeader` v3 / `PacketBuffer` v3 / `MemPool` v2） | v4（`TopicHeader` v4 / `PacketBuffer` v4 / `MemPool` v3） |
| --- | --- | --- |
| 槽位占用与空闲管理 | 汇总计数 `ref` + 无锁队列 `FreeSlotRing` | 64 位所有权位图 `owners` + 64 字节轮转起点 `FreeAllocRing` + 本地无锁 `local_handles_` |
| 进程存活检测与异常回收 | 依赖析构函数；`SIGKILL` 导致槽位永久占满 | 发布端（字节 `191`）与 62 路订阅端（字节 `192..253`）Linux OFD 字节锁 + 幂等 `cleanupDeadSubscribers()` |
| 订阅端重连与旧句柄 | 构造时单次映射，发布端重启后原订阅端收不到新帧 | `SharedObjectIdentity` + `topic_state` + 引用计数 `session_t` + 显式 `tryReconnect()` |
| 描述符与历史窗口 | `ControlBlock` CL1 仅存 1 组最新描述符 + 写入端单个 `prev_` | `ControlBlock` CL1 只存 `head` + 池末尾 `ring_seq_` / `ring_desc_` + 写入端弹性 `handles_`（`handle_ring_t`，最多 `depth - 1` 帧） |
| 订阅策略与同步器保护 | 仅最新帧读取；同步器无池余量与样本年龄上限 | `Latest` / `Sequential` 双策略 + `ReceiveInfo::missed` + 池余量自动留空、双槽释放、周期域超时与 `setMaxAge<I>()` |

### 连续采样与遗漏统计

订阅端接入时从当前最新消息开始。默认的 `ReceivePolicy::Latest` 适合读取当前状态。要处理接入后的每个样本，请在采集开始前创建订阅端并指定 `ReceivePolicy::Sequential`。每个订阅端独立记录读取位置。

例如，订阅端上次读到序号 9，随后发布端连续提交了序号 10 到 14。按顺序读取时，只要这些消息还在缓冲区，订阅端就能依次读出这 5 个样本。按最新消息读取时，下一条消息的 `ReceiveInfo::sequence` 为 14，`missed` 为 4。

- `subscribe(out, info)` 和 `tryBorrow(info)` 成功时提供从 0 开始的发布序号和此次遗漏数量。`missedCount()` 累计当前订阅端跳过的提交。业务消息中的 `seq` 由应用填写。
- `Publisher::droppedCount()` 记录发布端的丢弃。已经提交但尚未读取的样本被覆盖时，查看订阅端的遗漏统计。
- `Inline` 的 `historyCapacity()` 等于 `depth`。800 Hz 的输入每 1.25 毫秒产生一个样本，默认的 64 个槽位对应 80 毫秒。并发写入期间有一个槽位正在更新，最多能读取 63 个完整样本。配置容量时还要为调度抖动和处理积压留出空间。
- 池通道默认有 8 个槽位，`historyCapacity()` 给出保留帧数的上限 `depth - 1`。借用中的槽位会影响可用容量。空间不足时，发布端可提前释放旧帧的保留引用。连续采样程序应持续读取，并检查每次返回的 `missed`。

### 进程退出后的通信恢复

应用决定多久检查一次连接，并在有严格时限的收发循环之外安排维护操作。同一订阅端的读取和 `tryReconnect()` 应按顺序执行。重连需要打开并映射新对象、校验布局和分配本地视图。估算恢复时间时还要计入两次检查之间的间隔。独立进程可以直接调用这些接口。

`isConnected()` 表示订阅端已经持有本地会话。要检查当前会话是否仍然有效，调用 `isSessionOk()`。它核对主题状态、发布端的锁以及同名对象的设备号和 inode。`tryReconnect()` 会自行执行这项检查。

#### 同一进程如何读到重启前后的帧

图中 103、201、202、203 是应用写入的帧编号。新发布端从发布序号 0 重新计数。假设新对象仍保留全部三帧，两个读取策略会得到以下结果。

```mermaid
sequenceDiagram
    participant A as 旧对象 A
    participant S as 原订阅进程
    participant B as 同名新对象 B
    S->>A: tryBorrow()
    A-->>S: 第 103 帧的 ReadHandle
    Note over A,S: 发布端退出，句柄保留 A 的映射
    Note over B: 新发布端提交 201、202、203
    S->>B: tryReconnect() 校验布局并登记订阅端
    B-->>S: Reconnected
    alt Latest
        B-->>S: 203，sequence = 2
    else Sequential
        B-->>S: 依次读取 201、202、203，sequence = 0、1、2
    end
    S->>A: 通过旧句柄读取 103，随后释放句柄
    Note over A,S: 最后一个旧引用释放后解除 A 的映射
```

| `sub.tryReconnect()` 返回值 | 应用如何处理 |
| --- | --- |
| `UpToDate` | 继续读取当前映射。 |
| `Unavailable` | 在下一个维护周期重试。发布端可能仍在初始化，订阅端登记项也可能已经用完。 |
| `ContractMismatch` | 检查协议版本、消息类型、序列化器和内存布局。`contractErrorCount()` 记录校验失败的次数。 |
| `Reconnected` | `Latest` 从新发布端当前最新的消息开始读取。`Sequential` 从新发布端的序号 0 开始追赶，早期样本已被覆盖时报告遗漏数量。`reconnectCount()` 增加一次，首条消息的 `ReceiveInfo::reconnected` 为真。 |

`missedCount()` 累计各次连接期间可以确定的遗漏数量。发布端重启前后的序号各自独立，应用需要单独处理跨越重启的采样中断。订阅端重新连接或销毁后，原有 `ReadHandle` 仍保留对应的映射和本地内存池视图。释放最后一个旧句柄时可能销毁视图并解除映射，请将这次释放安排在有严格时限的操作之外。销毁发布端前应先结束对 `WriteHandle` 的使用。

#### 如何回收异常退出的订阅端留下的引用

每个池通道有 62 个订阅端登记项。每个订阅映射通过 Linux 的开放文件描述锁（OFD 锁）独占一个登记字节。同一进程独立打开两次主题，就会占用两个登记项。每个槽位的 `owners` 位图用第 0 位记录发布端，第 1 至 62 位记录各个订阅端，第 63 位表示正在分配。一个映射可以多次借用同一槽位，最后一个本地句柄释放时才会清除对应的标记。

以两个进程同时借用一帧为例。发布端已释放这帧的历史引用，图中只显示 `owners` 的最低三位。

```mermaid
sequenceDiagram
    participant R as 订阅端 0
    participant P as 发布端
    participant L as 订阅端 1
    Note over R,L: 两个订阅端持有同一帧，owners = 0b110
    Note over R: SIGKILL 终止订阅端 0，内核释放其 OFD 锁
    P->>P: cleanupDeadSubscribers() 取得登记项 0 的锁
    P->>P: 清除第 1 位，owners = 0b100
    Note over P,L: 订阅端 1 即使挂起也持有锁，槽位继续保留
    L->>L: 释放最后一个本地句柄
    Note over P,L: owners = 0，槽位可以再次分配
```

`pub.cleanupDeadSubscribers()` 逐项尝试取得锁，取得锁后才清除遗留标记。`subscribers` 记录回收的登记项数量，`cleared_pins` 记录清除的引用数量，`freed_slots` 记录最后一个引用已释放的槽位数量。图中这次调用返回 `subscribers = 1`、`cleared_pins = 1`、`freed_slots = 0`。[多进程测试](../test/test_ipc_pubsub.cpp)还覆盖了 7 个订阅端各自占用一个槽位后同时终止的情况。

请在 `fork()` 或 `exec()` 之后由各进程独立创建发布端和订阅端。子进程继承的文件描述符可能延长锁的持有时间。当前共享内存布局采用主题协议版本 4、`PacketBuffer` 版本 4 和 `MemPool` 版本 3。升级时请重新编译并统一重启使用同一主题的各个进程。

### 多通道消息同步器 `comm/base_synchronizer`

> [!TIP]
> **模块亮点**
>
> - 两类零堆内存分配同步器覆盖主流机器人传感器组合：`SEAMSynchronizer` 严守纳秒级时间差上限且每帧最多配对一次，`LatestTimeSynchronizer` 结合在线频率估计与零阶保持适配异频控制融合。
> - 防止单路异常影响健康通道：自动感知底层池深度为最新帧与下次写入保留槽位（含双槽池即时释放），配合周期域触发超时与 `setMaxAge<I>()` 避免健康通道阻塞或持续复用陈旧位姿。
> - 统一 CRTP 静态接口与自动时间戳提取（兼容结构体字段与 `.fbs` 只读访问函数），常量引用回调直接支持只允许移动的零拷贝 `ReadHandle`。

![miniAWARCH SEAM 与 Latest Time 多通道同步器原理总览](assets/diagrams/comm-synchronizer-overview.zh_CN.svg)

[base_synchronizer.hpp](../include/miniawarch/comm/base_synchronizer.hpp) 在 `miniawarch::comm` 命名空间中提供多通道同步公共基类与概念约束：

- **统一 CRTP 基类与概念约束**：`BaseSynchronizer<Derived, MsgTs...>` 统一持有 `synced_count_` 计数，提供显式时间戳与 `TimestampTraits` 自动提取重载的 `push<I>()`，在 `poll()` 中按通道下标升序逐路读取最多 `Derived::kMaxPollBatch` 条消息，提供精确无符号纳秒差值计算 `nonNegativeDiffNs()`，并导出 `SynchronizerLikeCpt`、`TrySyncSynchronizerLikeCpt` 概念与支持有符号/无符号整数安全边界裁剪的 `TimestampTraits<MsgT>`（自动识别字段、只读成员函数、`MonotonicTimePoint`、`RealtimeTimePoint` 及自定义特化）。
- **有界时间差最优同步器（`SEAMSynchronizer`）**：位于 [seam_synchronizer.hpp](../include/miniawarch/comm/ipc/seam_synchronizer.hpp) 与 [seam_synchronizer_impl.hpp](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp)。每个通道使用固定容量 `std::array` 内联保存 `QueueCapacity` 个带时间戳的 `std::optional<MsgT>` 槽位。全部 `N` 路队列非空时，`trySync()` 计算各路队首时间区间 `(t_min, t_max)`：当 `t_max - t_min <= max_disparity` 时同时弹出组成同步元组；当差值超过上界时裁剪全部落后 `t_max` 超过 `max_disparity` 的队首，并维护 `droppedCount<I>()`、`discardedCount<I>()`、`outOfOrderCount<I>()` 与 `syncedCount()` 统计。
- **按频率触发与零阶保持（`LatestTimeSynchronizer`）**：[latest_time_synchronizer.hpp](../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp) 和 [实现](../include/miniawarch/impl/comm/ipc/latest_time_synchronizer_impl.hpp) 为各路保留一个槽位。`RateConfig` 控制频率和绝对误差的指数移动平均。识别出频率突变时，估计器以新间隔重新计算。每次选择触发通道只需顺序检查一次各路状态，耗时为 O(N)。可复制类型可以调用 `trySync()`，只允许移动的读取句柄通过 `syncAll()` 的常量引用回调访问。

#### 长时间等待配对时如何保留写入空间

一路停发时，配对暂停。以深度为 8 的图像池为例，[同步器](../include/miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp)最多缓存 6 个读取句柄，给最新帧和下一次写入各留一个槽位。其他订阅端、应用队列和已返回的配对结果也可能占用槽位。需要进一步限制等待数量时，调用 `setMaxBuffered<I>()`。

只有两个槽位时，请在每轮把各路可用句柄传给 `push()`，随即调用 `trySync()`。配对失败会释放本轮未匹配的双槽池句柄。配对成功后，应用处理完结果就应释放句柄。需要跨轮等待配对时，池深度至少设为 4。

`setMaxPendingSpan()` 限制等待跨度。全部输入停发时，调用 `pruneStale(now)` 清理过期消息。后续到达的消息也按上次 `reset()` 以来的最大时间值检查。`droppedCount<I>()` 记录队列容量不足造成的丢弃，`discardedCount<I>()` 记录因时间限制或双槽池限制移除的消息，`outOfOrderCount<I>()` 记录时间戳倒退的消息。

#### 按输入频率触发输出

[LatestTimeSynchronizer](../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp) 为每路保存最近一个样本，根据相邻时间戳的间隔估计频率和误差。触发通道有新消息时，可以重复使用低频通道的有效样本。例如，控制循环可以在两次位姿更新之间继续读取同一个位姿。

- `setPivotTimeout<I>()` 限制通道停止发送后还能保持触发资格的时间。收到两个不同的时间戳并估计出频率后，[触发通道选择逻辑](../include/miniawarch/impl/comm/ipc/latest_time_synchronizer_impl.hpp) 默认还会在估计周期的 2 至 4 倍之间确定超时界限。超过其中任一时限，该通道就失去触发资格。满足条件的通道中，频率最高的一路触发输出。同频时选择编号最小的通道。
- `setMaxAge<I>()` 限制样本的使用期限。超过上限就清除该样本，并增加 `expiredCount<I>()`。缺少任意一路有效样本时暂停组合输出。默认 `Duration::max()` 允许持续复用。
- `push<I>(msg)` 通过 `TimestampTraits` 读取消息时间戳。没有时间戳的消息使用单调时钟记录到达时间。显式传入时间戳时，各路输入和 `pruneExpired(now)` 应使用同一时间基准。全部输入停发时，调用该方法释放过期句柄。年龄上限为 30 毫秒时，年龄恰好为 30 毫秒的样本仍然有效。迟到的样本按上次 `reset()` 以来的最大时间值检查。
- 使用零拷贝句柄时，每轮输入结束后调用 `syncAll()`，在回调中通过常量引用读取数据。`syncAll()` 返回前会释放双槽池的句柄。需要在下一轮继续使用同一帧时，池深度至少设为 4。

#### 同步策略选型与适用场景

| 对比项             | `SEAMSynchronizer`（SEAM）                                                                                              | `LatestTimeSynchronizer`（Latest Time）                                                                                     |
| ------------------ | ----------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| 时间一致性约束     | 每组输出严格保证各通道队首时间差满足 `t_max - t_min <= max_disparity`。                                                 | 在主轴通道到达新帧时，将低频通道当前最新缓存以零阶保持方式组合输出。                                                        |
| 输出与停发 | 等待各路都有可配对的帧。一路停发时暂停输出，其他主题仍可发布。 | 原触发通道超时后，其他符合条件的通道可以触发。任意一路样本过期时暂停输出，直至各路都具备有效样本。 |
| 缓冲与复用 | 每路最多占用 `QueueCapacity` 个位置，实际缓存还受池深度、`setMaxBuffered<I>()` 和等待跨度限制。每帧最多配对一次。 | 每路保留一个最新样本。低频样本可在年龄上限内复用。双槽池的句柄保留到 `syncAll()` 返回。 |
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
| [test_mempool.cpp](../test/test_mempool.cpp) | 64 字节对齐与布局校验、24 字节 `WriteHandle` 和 32 字节 `ReadHandle` 的生命周期、`(offset, size)` 切片运算与溢出拦截、`as<T>()` 对齐及带默认初始化的可平凡复制结构体校验、未提交槽位自动回收、内存池满载复用、48 位代次防 ABA，以及多线程并发借用与释放后的容量检查。 |
| [test_packet_buffer.cpp](../test/test_packet_buffer.cpp) | 三缓存行 `ControlBlock` v4、版本校验、主题编码、`tryReserve()`、`commit(handle, size, offset)`、`discard()`、`tryAcquire()`、切片边界、历史回收、丢弃统计、析构释放以及单写多读并发一致性。还覆盖顺序读取时并发覆盖与暂时借用失败。 |
| [test_ipc_pubsub.cpp](../test/test_ipc_pubsub.cpp)                             | CRTP `BasePublisher`/`BaseSubscriber` 概念校验、`final` 派生类与受保护生命周期及 `noexcept` 传播、编译期三通道分派（`Inline`、通过 `RawVariable<HeaderT>` / `is_raw_variable_v` 声明的定长与变长 `RawPool`，以及 FlatBuffers `SerializedPool`）、零堆内存 `FixedSlotAllocator`、`force_align: 16` 对齐校验、`Serializer<MsgT>::tryView(*handle)`、`serializeErrorCount()`/`deserializeErrorCount()`、O(1) 中途接入、`TopicHeader` v4 格式校验、`fork()` 跨进程零拷贝传输、`SIGKILL` 发布端重启恢复及多线程并发压力测试。 |
| [test_fbs_pubsub.cpp](../test/test_fbs_pubsub.cpp)                             | `miniawarch.flatbuffers` 构建规则与 `fbs_traits_gen` 反射生成端到端测试（覆盖 `test/fbs/*.fbs` 与内置 `miniawarch-comm-msgs` 的 `header.fbs`/`imu.fbs`/`servo.fbs`/`log.fbs`）：跨文件 `.fbs` 引用、`channel_mode_v` 与 `consteval getChannelMode<MsgT>()`、自动读取 `GetFullyQualifiedName()` 的 `TypeTag`、`FlatBuffersNativeTableCpt` 自动序列化适配、经 `FlatBuffersTableMeta` 传递的根表 `file_identifier`（`"MLOG"`、`"TMSG"`）与递归 `force_align: 16`、复用目标对象解包时的默认字段清空、生成结构体只读时间戳访问函数自动探测（含 `Header`、`Imu` 与 `Servo` 同步）以及跨进程往返验证。 |
| [test_seam_synchronizer.cpp](../test/test_seam_synchronizer.cpp)               | CRTP `BaseSynchronizer` 概念与 `noexcept` 传播、窄整型与自定义 `TimestampTraits`、时间差上界校验、零上界精确匹配、跨通道到达乱序裁剪、三通道不同频率最优同步、满队列淘汰、乱序拒绝、64 位极值差值、只移动句柄、强异常安全及与 `comm::ipc` 联合轮询同步测试。                                                                                                                                                                                                                                                               |
| [test_latest_time_synchronizer.cpp](../test/test_latest_time_synchronizer.cpp) | CRTP `BaseSynchronizer` 概念与只移动句柄条件裁剪、快慢通道前导与后随零阶保持上采样、降频/升频/停止发送后的主轴切换与恢复、`RateConfig` 参数校验与强异常安全、非零下标通道首次到达、极值时间戳、无时间戳消息单调到达记录及与 `comm::ipc` 联合轮询同步测试。                                                                                                                                                                                                                                                                             |

跨进程恢复测试让原订阅端跨越多次发布端重启，并在重连后读取旧句柄。异常退出测试分别覆盖多个读取者共用一帧、读取者挂起、进程终止后尚未由父进程回收，以及登记项再次分配。连续采样测试按发布序号逐条核对消息和遗漏数量。同步器测试覆盖一路停发、双槽池释放、等待跨度、初始化中断和样本年龄边界。

[GitHub Actions](../.github/workflows/ci.yml) 在向 `main` 推送代码或发起以 `main` 为目标的拉取请求时，在 Ubuntu 22.04 和 24.04 上通过 `xmake build -g tests` 与 `xmake test -g tests -v` 执行 `release`、`debug` 和 ASan + UBSan 验证。

## 下一步

- [miniAWARCH 概览](README.zh_CN.md)
- [产品需求文档](PRD.zh_CN.md)
- [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
