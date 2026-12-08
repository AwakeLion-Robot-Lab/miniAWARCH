<p align="right">
  <a href="ARCHITECTURE.md">English</a> | 简体中文
</p>

# miniAWARCH 分层架构与设计方案

`miniAWARCH` 将资源受限嵌入式 Linux 机器人框架划分为四个自底向上单向依赖的层次，使实时控制热路径保持确定性，同时保证初始化、配置加载与持久化路径的安全性与可观测性。

## 分层边界与工程约束

依赖方向严格从 `miniawarch-al` 向上传递至 `miniawarch-core`。`include/miniawarch/` 目录仅包含通用 Linux 抽象；特定开发板的私有 SDK 适配、引脚定义与机器人控制策略放置在外部适配层或下游应用仓库中。

```mermaid
flowchart TB
    App["下游应用与板级私有适配"]
    Core["miniawarch-core（规划中：Node、RtNode、Executor、Lifecycle）"]
    Comm["miniawarch-comm（PacketBuffer、Publisher、Subscriber、comm/msg、zenoh-pico）"]
    Utils["miniawarch-utils（MpmcQueue、SpscQueue、Seqlock、MemPool、Logger、YamlConfig）"]
    AL["miniawarch-al（OSAL：SHM、Time；规划中：Event、RtThread、Linux HAL）"]

    App --> Core
    App --> Comm
    Core --> Comm
    Core --> Utils
    Core --> AL
    Comm --> Utils
    Comm --> AL
    Utils --> AL
```

各层共同遵守以下三项工程约束：

| 关注维度 | 设计约束 |
| --- | --- |
| 实时热路径 | 发布、订阅、日志提交与周期等待保持无锁、无堆内存分配与 `noexcept`，存在跨线程共享写入的原子计数器按 64 字节缓存行隔离。 |
| 初始化与冷路径 | 配置解析、POSIX 系统调用与共享内存布局校验在错误发生位置立即抛出异常（`std::invalid_argument`、`std::runtime_error`、`std::system_error`）。文件持久化采用同目录临时文件配合 `fsync()` 与原子重命名。 |
| 丢帧与超时可观测性 | 内存池满载、日志队列饱和及周期任务超时均通过显式返回值、结构化节拍信息与单调递增原子计数器上报。 |

## 操作系统与硬件抽象层（`miniawarch-al`）

`miniawarch-al` 层以类型安全的 C++20 接口封装 Linux POSIX 原语。

### 共享内存（`osal/shm`）

[shm.hpp](../include/miniawarch/osal/shm.hpp) 与 [shm_impl.hpp](../include/miniawarch/impl/osal/shm_impl.hpp) 提供模板类 `SHM<SHMType>`，支持三种映射模式：

- `SHMType::Normal`：映射至 `/dev/shm/aw_<name>` 的标准 POSIX 共享内存。
- `SHMType::Persistent`：依托持久文件映射并在系统重启后保留的共享内存。
- `SHMType::Anonymous`：仅在父子进程之间共享的匿名内存映射。

`is_owner()` 显式区分共享内存创建者与接入者：创建者负责初始化区域并在 RAII 析构阶段解除链接，接入者仅映射已有对象并在析构阶段解除映射，不删除共享名称。

### 时间原语与周期等待（`osal/time`）

[time.hpp](../include/miniawarch/osal/time.hpp) 与 [time_impl.hpp](../include/miniawarch/impl/osal/time_impl.hpp) 提供面向高频控制与系统计时的时间抽象：

- **8 字节饱和运算 `Duration`**：内部仅保存有符号 64 位纳秒整数（`sizeof(Duration) == 8`，满足可平凡复制）。加减法、整数倍率缩放以及对 `INT64_MIN` 取反均在 `INT64_MIN` 与 `INT64_MAX`（`detail::kInt64Min`、`detail::kInt64Max`）处饱和截断，消除热路径上的有符号整数溢出未定义行为。浮点工厂函数 `fromSecondsDouble()` 与 `fromFrequency()` 在取整前校验有限值与 IEEE-754 双精度可精确表示的整数范围（`[-2^63, 2^63 - 1024]`）。
- **编译期时钟域隔离**：通过 CRTP 基类 `TimePointBase<Derived>` 派生独立的 8 字节类型 `MonotonicTimePoint`（`CLOCK_MONOTONIC`）与 `RealtimeTimePoint`（`CLOCK_REALTIME`）。跨时钟域相减或比较在编译期直接报错，避免将受 NTP 跳变影响的墙上时钟混入实时控制周期计算。
- **精确 POSIX `timespec` 互转**：`nsToTimespec()` 在负时间戳下仍将 `tv_nsec` 归一化至 `[0, 999'999'999]`；`timespecToNs()` 对负 `tv_sec` 先向零偏移 1 秒再乘以 `10^9`，确保 `INT64_MIN` 双向往返转换不发生中间乘法溢出。
- **抗信号中断等待原语**：`sleepUntil()` 调用 `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, ...)` 并在返回 `EINTR` 时循环重试，避免相对休眠累积相位漂移；`sleepFor()` 计算绝对单调截止时间后复用 `sleepUntil()`；`spinUntil()` 轮询 `CLOCK_MONOTONIC` 并按架构发出低功耗退让指令（ARM/AArch64 执行 `yield`，x86/x86_64 执行 `__builtin_ia32_pause()`）。
- **相位锁定 `PeriodicTimer` 与 `Stopwatch`**：`PeriodicTimer` 按整数倍周期网格（`expected_wakeup + k * period`）推进唤醒点。发生超时时，`wait()` 通过 `(late_ns / period_ns) + 1` 在 O(1) 时间内计算跳过节拍数并将 `next_wakeup_` 前推至下一有效网格点，返回包含 `expected_wakeup`、`actual_wakeup`、`dt`、`missed_ticks`、`jitter()`、`overrun()` 的 `TickInfo`，同时累计 `tickCount()` 与 `missedTickCount()`，把超时处理策略交给上层决定。`Stopwatch` 提供单调时钟耗时测量与 `lap()` 分段计时。

### 规划中的 OSAL 与通用 Linux HAL 模块

阶段一规划补齐 `osal/event.hpp` 与 `osal/rt_thread.hpp`（`SCHED_FIFO` 实时优先级、CPU 亲和性绑定与 `mlockall`）；阶段二规划在 `include/miniawarch/hal/` 中补齐通用 Linux 外设驱动抽象（`gpio.hpp`、`pwm.hpp`、`spi.hpp`、`uart.hpp`）。

## 基础工具层（`miniawarch-utils`）

`miniawarch-utils` 层提供无锁并发原语、异步日志系统与线程安全 YAML 配置管理。

### 无锁并发原语

- **`MpmcQueue<DataT, Allocator>`**（[mpmc_queue.hpp](../include/miniawarch/utils/mpmc_queue.hpp)、[mpmc_queue_impl.hpp](../include/miniawarch/impl/utils/mpmc_queue_impl.hpp)）：基于 Vyukov 算法的有界多生产者多消费者无锁环形缓冲，容量向上取 2 的幂并用位掩码寻址。每个槽位携带原子 `sequence_` 序号区分可写、可读与下一轮复用状态；`wIdx_` 与 `rIdx_` 位于独立的 64 字节缓存行。编译期通过 `static_assert` 校验 `is_always_lock_free` 与 `is_nothrow_assignable_v`，并提供 `getWritePosition()` 暴露单调写入位置以支持刷新屏障。
- **`SpscQueue<DataT>`**（[spsc_queue.hpp](../include/miniawarch/utils/spsc_queue.hpp)、[spsc_queue_impl.hpp](../include/miniawarch/impl/utils/spsc_queue_impl.hpp)）：2 的幂容量单生产者单消费者无锁环形队列，读写索引按 64 字节缓存行隔离。
- **`Seqlock` 读写原语**（[seqlock.hpp](../include/miniawarch/utils/seqlock.hpp)）：`seqlock_write()`、`seqlock_read()` 与 `seqlock_batch_read()` 用于无阻塞单写多读环形缓冲。写端在写入载荷前写入奇数序号并施加 release 屏障，写入完成后写入偶数序号；读端以 acquire 屏障前后校验序号一致性，丢弃撕裂读取结果，被写端覆盖后自动快进至最新槽位，并将单次调用重试上限约束在 `seqlock_max_attempts`（`16`）。
- **`MemPool`**（[mempool.hpp](../include/miniawarch/utils/mempool.hpp)、[mempool_impl.hpp](../include/miniawarch/impl/utils/mempool_impl.hpp)）：运行于调用方提供的 64 字节边界对齐内存上的跨进程定长引用计数内存池。创建者初始化空闲环与槽位元数据后，以 release 存储发布 `"POOL"` 魔数。每个槽位维护原子 `(refcount, generation)` 组合以防止 ABA 重用与重复释放；读端持有仅可移动的 RAII `Borrow` 句柄，最后一个引用释放时将槽位归还空闲环。

### 异步日志系统（`utils/logger`）

[logger.hpp](../include/miniawarch/utils/logger.hpp) 与 [logger_impl.hpp](../include/miniawarch/impl/utils/logger_impl.hpp) 将实时线程中的日志产生路径与终端、闪存 I/O 彻底解耦：

```mermaid
flowchart LR
    Prod["生产者（LOG_* / log / logPrintf / logFormat）"]
    Pre["编译期裁剪 + 原子快路径判断 + 双缓冲配置读取"]
    Crit["critical_queue_（MpmcQueue：ERROR / FATAL）"]
    Norm["normal_queue_（MpmcQueue：VERBOSE - WARN）"]
    Worker["后台工作线程（关键队列优先批量排空）"]
    Console["ConsoleAppender（POSIX 文件描述符 / 串口 tty）"]
    File["FileAppender（定长内存缓冲 + 按体积轮转 + fsync）"]

    Prod --> Pre
    Pre --> Crit
    Pre --> Norm
    Crit --> Worker
    Norm --> Worker
    Worker --> Console
    Worker --> File
```

- **定长内联 `LogEvent`**：封装 `CLOCK_MONOTONIC` 与 `CLOCK_REALTIME` 微秒时间戳、线程局部缓存的 PID 与 Linux TID、`std::source_location`、单调序号以及固定容量内联数组 `host_`、`tag_`、`msg_`。事件直接存放于 `MpmcQueue<LogEvent>` 槽位中，提交路径零堆内存分配，消息超长时置位 `isTruncated()`。
- **双 MPMC 优先级队列**：常规日志（`VERBOSE` 至 `WARN`）写入 `normal_queue_`，关键故障日志（`ERROR` 与 `FATAL`）写入 `critical_queue_`。常规高频日志爆发时仅在常规队列内发生丢弃，不影响故障日志记录；后台线程每批次优先排空关键队列。两套队列各自维护 64 字节缓存行隔离的原子丢弃计数器（`getNormalDroppedCount()`、`getCriticalDroppedCount()`）。
- **无锁双缓冲运行时配置**：主机名、分标签级别覆盖（`setTagLevel()`）、标签子串过滤（`setFilterTag()`）与关键字过滤（`setFilterKeyword()`）存放在双槽 `config_slots_[2]` 中。生产者通过原子 `fetch_add` 固定当前槽位读取配置，无需加锁；写端在 `config_mtx_` 保护下等待非活动槽位读计数归零，完成修改后原子切换 `active_config_slot_`。
- **单次构造提交与确定性启停**：`LOG_*`、`LOG_PRINTF_*`、`LOG_FMT_*` 宏依据 `MINIAWARCH_LOG_COMPILE_LEVEL` 在编译期消除低级别调用，并在运行期格式化参数求值前检查全局开关与阈值。`log()`、`logPrintf()`、`logFormat()` 统一由 `makeEvent()` 就地构造事件并传入 `submitValidated()`，减少整块事件拷贝。准入控制将关闭标志（最高位 `kStoppedMask`）与 63 位在途生产者计数合并至同一原子字 `submission_state_`：`stop()` 关闭准入后等待在途生产者全部退出，排空两套队列、回收工作线程并刷新所有输出端；线程局部指针 `active_worker_logger_` 拦截输出端回调内重入调用 `stop()` 导致的自身死锁。`flush()` 记录当前写入位置后借助 C++20 `std::atomic::wait` 在 `flush_seq_` 上精确等待历史事件处理完成。
- **面向闪存优化的输出端**：`BaseAppender` 按 `LogFormat` 位掩码与可选 ANSI 着色将事件格式化至定长局部缓冲区；`ConsoleAppender` 直接写入 `STDOUT_FILENO`、`STDERR_FILENO` 或指定串口文件描述符；`FileAppender` 通过定长成员缓冲区（`MINIAWARCH_LOG_FILE_BUF_SIZE`）聚合写入以降低 SD 卡与 eMMC 写放大，按 `<path>` -> `<path>.0` .. `<path>.N-1` 规则执行体积轮转，并在 `flush()` 或日志级别达到 `sync_level_`（默认 `ERROR`）时执行 `fsync()` 保障崩溃前关键日志持久化写入磁盘。模块同时提供 `hexdump()` 与 `AssertHook` 支持二进制协议排查与断言处理。

### YAML 配置管理（`utils/yaml_parser`）

[yaml_parser.hpp](../include/miniawarch/utils/yaml_parser.hpp) 与 [yaml_parser_impl.hpp](../include/miniawarch/impl/utils/yaml_parser_impl.hpp) 基于 `rapidyaml 0.16.0` 提供线程安全的强类型配置读写能力：

- **读写分离锁与点分路径导航**：内部使用 `std::shared_mutex` 支持多线程并发读取（`get()`、`has()`、`isNull()`、`keys()`、`toString()`）与独占修改（`set()`、`erase()`、`clear()`、`reload()`）。支持以点号分隔的嵌套映射与序列索引路径（例如 `sensors.imu.0.rate_hz`），写入时自动补齐中间映射节点，并对已有序列节点严格校验下标范围。
- **严格类型转换**：`get<T>()` 与 `set<T>()` 覆盖布尔值、有符号与无符号整数、浮点数（含 YAML `.inf`、`-.inf`、`.nan`）、`std::string`、`std::vector<T>` 与 `std::array<T, N>`。整数解析拒绝尾随非法字符与越界数值并抛出异常。
- **强异常安全加载与热重载**：`fromFile()` 与 `reload()` 先在独立临时 `ryml::Tree` 中完成整文件读取与解析，解析通过后再构造实例或持独占锁交换内部状态；配置文件损坏时原有生效配置保持不变。
- **防断电损坏原子保存**：`save()` 先在目标文件同目录下创建临时文件并完整写入，调用文件描述符 `fsync()`，再通过 POSIX `rename()` 原子替换目标路径，并对父目录执行 `fsync()`，避免写入中途掉电留下截断配置。
- **无锁重入安全变更通知**：`onChange()` 与 `offChange()` 监听指定键前缀在 `set()`、`erase()`、`clear()`、`reload()` 中的值变更。模块在独占锁内提取待触发回调快照，解锁后再逐一调用，允许回调内部安全执行 `get()`、`set()` 或注销监听而不会触发死锁。

### 规划中的数学工具

阶段二规划在 `utils/eigen.hpp` 与 `utils/tf.hpp` 中补齐固定维度 SIMD 线性代数与刚体位姿变换工具。

## 通信层（`miniawarch-comm`）

`miniawarch-comm` 层在 `osal/shm`、`utils/seqlock` 与 `utils/mempool` 之上构建本地共享内存主题通信与标准消息定义。

### 双通道共享内存 IPC

[packet.hpp](../include/miniawarch/comm/packet.hpp)、[publisher.hpp](../include/miniawarch/comm/ipc/publisher.hpp) 与 [subscriber.hpp](../include/miniawarch/comm/ipc/subscriber.hpp) 实现基于共享内存的单写多读最新帧广播：

```mermaid
flowchart LR
    Pub["Publisher::publish()"]
    Check{"sizeof(MsgT) <= 64 或 pool_slots == 0？"}
    Inline["内联顺序锁环形缓冲（头部 + 序号数组 + 数据区）"]
    Pool["PacketBuffer（单槽描述符顺序锁 + MemPool）"]
    SubCopy["Subscriber::try_recv(out)"]
    SubZero["Subscriber::try_recv_frame()（Borrow）"]

    Pub --> Check
    Check -- "小载荷消息" --> Inline
    Check -- "大载荷消息" --> Pool
    Inline --> SubCopy
    Pool --> SubCopy
    Pool --> SubZero
```

- **自校验共享头部（`comm::layout`）**：每个主题区域以 256 字节固定头部起始，包含最后以 release 存储发布的魔数 `"AWIPC"`、协议版本号、`type_size`、`is_pod`、`pool_mode`、环形缓冲容量掩码步长以及内存池参数。订阅端接入时通过 acquire 加载魔数并核对类型大小与布局一致性。
- **内联环形缓冲通道**：当 `sizeof(MsgT) <= 64` 字节（或显式传入 `pool_slots == 0`）时，消息体直接存放在头部之后的顺序锁环形区。每个 `Subscriber` 各自维护私有的 `tail_` 读游标，使多个进程内的订阅者按各自节奏并发读取最新帧且互不干扰。
- **零拷贝内存池通道**：当 `sizeof(MsgT) > 64` 字节且 `pool_slots >= 2` 时，256 字节头部之后紧接 `PacketBuffer`。发布端通过 `begin()` 申请空闲槽位就地写入载荷，通过 `commit()` 经由单槽顺序锁发布 `(slot, generation, size)` 描述符并释放上一帧的写端引用；当所有槽位均被慢读端持有时，`publish()` 返回 `false` 并递增共享 `dropped()` 计数器。订阅端既可通过 `try_recv()` 拷贝读取（借助 `last_pos_` 判断是否有新帧），也可通过 `try_recv_frame()` 直接借用共享内存中的零拷贝 RAII `PacketBuffer::Borrow` 视图。

### 标准消息与规划中的远程桥接

- **内置 `.proto` 标准消息**：`include/miniawarch/comm/msg/` 下的 `imu.proto` 与 `servo.proto` 定义固定宽度标准数据结构；对应的 `nanopb` 构建目标 `miniawarch-comm-msgs` 计划在阶段一接入 `xmake.lua`。
- **规划中的远程遥测与实时扩展**：阶段一规划集成 `zenoh-pico` C++ 封装（`zenoh_session.hpp`、`zenoh_publisher.hpp`、`zenoh_subscriber.hpp`、`bridge.hpp`），直接复用本地共享内存主题名称与数据路径对接 `rqt`、`Foxglove` 等远程工具，并补齐 `rt_publisher.hpp`、`rt_subscriber.hpp`、`crc.hpp` 与 `seam_synchronizer.hpp`。

## 核心运行时层（`miniawarch-core`，规划中）

`include/miniawarch/core/` 下的 `node.hpp`、`rt_node.hpp`、`executor.hpp` 与 `lifecycle.hpp` 计划于阶段二实现。该层组合 `osal/time`、`osal/rt_thread`、`utils/logger`、`utils/yaml_parser` 与 `comm`，提供节点生命周期状态机与执行器调度，并配套双原子缓冲参数热更新通道，将冷路径解析后的配置参数无锁同步至实时控制循环。

## 验证体系

已实现模块均在 `test/` 目录下配套 GoogleTest 套件并复用 [test/utils.hpp](../test/utils.hpp)：

| 测试套件 | 覆盖内容 |
| --- | --- |
| [test_time.cpp](../test/test_time.cpp) | `Duration` 饱和运算与 IEEE-754 边界校验、编译期跨时钟域隔离（`requires`）、`timespec` 含 `INT64_MIN`/`INT64_MAX` 双向往返、`SIGUSR1` 触发 `EINTR` 重试、`PeriodicTimer` 相位网格与超时追赶、`Stopwatch` 以及多线程并发测试。 |
| [test_logger.cpp](../test/test_logger.cpp) | 编译期日志裁剪、双队列关键日志隔离与丢弃计数、并发动态过滤配置切换、`ConsoleAppender` 描述符输出、`FileAppender` 缓冲与按体积轮转、`hexdump`、`AssertHook` 以及多生产者并发压力测试。 |
| [test_yaml_parser.cpp](../test/test_yaml_parser.cpp) | 点分路径与序列下标访问、标量与容器类型转换、`null`/`.inf`/`.nan` 往返、异常文件重载下的强异常安全、原子 `save()`、`onChange`/`offChange` 回调重入安全以及多线程读写并发测试。 |

GitHub Actions 工作流（[ci.yml](../.github/workflows/ci.yml)）在每次推送与 Pull Request 合并至 `main` 时，在 `ubuntu-22.04` 与 `ubuntu-24.04` 环境下通过 `xmake test` 自动执行 `release`、`debug` 与 AddressSanitizer + UndefinedBehaviorSanitizer 三组验证。

## 下一步

- [miniAWARCH 概览](README.zh_CN.md)
- [配置 miniAWARCH 开发环境](DEV_SETUP.zh_CN.md)
- [贡献指南](../CONTRIBUTING.md)
- [更新日志](../CHANGELOG.md)
