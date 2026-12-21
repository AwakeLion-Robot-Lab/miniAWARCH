# 基础工具层设计文档（`miniawarch-utils`）

[English](utils.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

- **伪共享（False Sharing）**：多核处理器同时高频修改位于同一条 64 字节缓存行上的无关变量，导致各核心缓存副本反复失效的性能退化现象。
- **顺序锁（Seqlock）**：单写入端、多读取端乐观并发原语；读取端在复制数据前后核对偶数序号，若中途被写入覆盖则重试。
- **槽位代次（Slot Generation）**：`MemPool` 每个槽位保存的单调递增 48 位标签，用于在读取端校验描述符时拒绝 ABA 复用。
- **双缓冲配置**：维护两份配置槽位并通过原子引用计数切换，让实时生产者无锁读取生效规则，低频修改者在互斥锁下更新非活跃槽位。
- **Slicing-by-8**：每次循环按 8 字节查 `8 x 256` 编译期表计算校验和的软件 CRC 算法。

## 概览与问题背景

`miniawarch-utils` 为 `miniawarch-comm` 及下游机器人应用提供核心无锁并发基础件、跨进程共享内存存储、异步日志、YAML 1.2 配置管理与硬件加速校验和：

- **对齐与无锁并发基础件**：[align.hpp](../../include/miniawarch/utils/align.hpp)、[spsc_queue.hpp](../../include/miniawarch/utils/spsc_queue.hpp)、[mpmc_queue.hpp](../../include/miniawarch/utils/mpmc_queue.hpp)、[seqlock.hpp](../../include/miniawarch/utils/seqlock.hpp)。
- **共享内存存储**：[mempool.hpp](../../include/miniawarch/utils/mempool.hpp)、[packet_buffer.hpp](../../include/miniawarch/utils/packet_buffer.hpp)。
- **日志、YAML 1.2 配置与 CRC**：[logger.hpp](../../include/miniawarch/utils/logger.hpp)、[yaml_parser.hpp](../../include/miniawarch/utils/yaml_parser.hpp)、[crc.hpp](../../include/miniawarch/utils/crc.hpp)。
- **阶段二规划数学工具**：`utils/eigen.hpp`（基于 `eigen 5.0.0` 的固定维度 SIMD 辅助）与 `utils/tf.hpp`（刚体位姿变换）。

## 设计思考

### 无锁环形队列与 `Seqlock`：消除伪共享与 C++ 数据竞争

在 ARM64 和 x86_64 上写高频环形队列与顺序锁，很容易踩中三个坑：读写索引紧挨着放会引发多核缓存行反复失效；把容量向上取 2 的幂在接近 `std::size_t` 上界时会发生无符号溢出；顺序锁里直接调用普通 `std::memcpy` 会在并发覆写时构成 C++20 数据竞争并被 ThreadSanitizer 报错。

`utils/align.hpp` 统一提供 `kCacheLineSize = 64` 及带溢出检查的 `isPow2()`、`isPow2Capacity()`、`alignUp()`、`roundUpPow2()` 与 `isAligned()`。`SpscQueue` 和 `MpmcQueue` 把读写索引分别隔离在独立的 `alignas(64)` 缓存行上，并用 `static_assert` 强制核对 `is_always_lock_free` 与 `is_nothrow_assignable_v`。`Seqlock` 采用 C++20 `std::atomic_ref` 原子复制内联字节，并将单次读取重试上限设为 16 次。

### 共享内存池（`utils/mempool`）与报文缓冲（`utils/packet_buffer`）：保持底层纯粹并支持崩溃回收

`MemPool`（v3）与 `PacketBuffer`（v4）统一承载定长大 POD、变长 POD 和 FlatBuffers 载荷，只管理原始字节切片 `(offset, size)`、48 位槽位代次和 64 位所有权位图，不耦合任何消息协议细节。用按持有者分位的 `owners` 位图与本地无锁 `local_handles_` 替代汇总引用计数与空闲队列，使 `SIGKILL` 清理保持幂等；把描述符环放到 `MemPool` 之后，则在任意深度下都保持 448 字节的固定池起始偏移（完整推演见[共享内存 IPC 设计文档](comm-ipc.zh_CN.md#设计思考三从实验室跑通到真机长期运行协议为何从-v3-演进到-v4)）。

### 异步日志（`utils/logger`）：隔离关键告警、闪存磨损与 `mlockall` 占用

在嵌入式开发板上，如果在 1 kHz 控制线程里直接往串口或 SD/eMMC 写日志，单次写入就可能造成数毫秒卡顿。把 I/O 挪到后台线程能解耦热路径，但紧接着会出现四个现实问题：

1. **常规日志洪峰淹没崩溃告警**：共用同一条队列时，高频 `DEBUG`/`INFO` 输出会塞满队列，把崩溃前最关键的 `ERROR`/`FATAL` 挤掉。
2. **热路径动态内存分配**：每次记录日志都拼接 `std::string` 会破坏实时确定性。
3. **`mlockall` 下的内存膨胀**：内联双配置表会拉大 `sizeof(Logger)`，同步日志器分配未使用的 MPMC 队列会白占内存，而 glibc 默认 8 MB 线程调用内存会在 `mlockall` 下把每条日志线程都锁定 8 MB 物理内存。
4. **运行期过滤规则加锁竞争**：如果每条日志提交都要加互斥锁读取标签过滤表，实时线程之间会互相阻塞。

`utils/logger` 逐项给出了直接解法：定长内联 `LogEvent` 直接构造在队列槽位中，零堆内存分配；`VERBOSE..WARN` 进入 `normal_queue`，`ERROR`/`FATAL` 进入 `critical_queue`（后台每批优先清空关键队列）；异步队列、缓存行隔离计数器和 POSIX 工作线程状态集中在 `async_state_` 中，仅在 `Options::async == true` 时分配；外置双缓冲 `config_slots_[2]` 把内联 `sizeof(Logger)` 压在 512 字节以内并让生产者无锁读取过滤规则；后台线程通过 `pthread_create` 搭配按页对齐的 `Options::worker_stack_size`（默认 `kDefaultWorkerStackSize = 256 KiB`，对照 `getMinWorkerStackSize()` 校验）启动；`FileAppender` 用定长缓冲聚合写入、按体积轮转并在 `flush()` 或关键级别调用 `fsync()`。

### YAML 配置管理（`utils/yaml_parser`）：启动配置清晰性与防断电原子保存

文本解析和磁盘写入属于启动、工具和维护路径。`YamlConfig` 基于 `rapidyaml 0.16.0` 提供清晰的值语义文档对象（支持深拷贝、`noexcept` 移动与 `const YamlConfig` 多线程无锁并发只读），通过 `std::string_view` 切片零堆分配遍历点分路径（如 `sensors.imu.0.rate_hz`），仅在报错时沿父链接惰性拼装完整路径，支持严格 YAML 1.2 强类型 `get<T>()`/`set<T>()`、原生只读 `getRoot()`（`ryml::ConstNodeRef`），并在 `set()`/`erase()` 超过死区阈值时于内部自动整理内存区。

嵌入式板卡经常在写配置中途意外断电，原地截断覆写容易留下空文件。`save()` 采用同目录临时文件写入、`fsync()`（自动重试 `EINTR`）、POSIX `rename()` 原子替换以及父目录 `fsync()`，确保断电后要么保留完整旧配置，要么生效完整新配置。（面向实时控制循环的运行期参数热更新规划在阶段二由独立的双原子缓冲无锁通道承担，启动时从 `YamlConfig` 灌入初始快照。）

### 硬件加速 CRC（`utils/crc`）：免全局指令集参数的便携加速

硬件 CRC 指令（x86_64 的 `SSE4.2`、`PCLMULQDQ`、`AVX-512 VPCLMULQDQ` 与 AArch64 的 ARMv8 `+crc`）速度远超逐字节计算，但在编译参数里全局打开 `-mavx512f` 或 `-march=armv8-a+crc` 会让二进制无法在老硬件上运行。

`utils/crc` 将各硬件内核放在独立的函数级 `target` 属性下，首次调用时探测处理器能力并缓存到松弛原子变量（x86_64 用 `__builtin_cpu_supports`，Linux AArch64 用 `getauxval(AT_HWCAP)`）。不支持对应指令集的平台自动执行按 `(WidthT, Poly, RefIn)` 去重的编译期 `8 x 256` `Slicing-by-8` 查表实现；同时通过 `std::is_constant_evaluated()` 支持编译期 `constexpr` 求值，并提供 `combine()` 在不重读载荷的前提下拼接分片校验和。

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01`、`R-RT-05`、`R-RT-06`、`R-RT-07`、`R-UTILS-01` 至 `R-UTILS-06`。

- **热路径（无锁、零堆内存分配、`noexcept`）**：`utils/align` 辅助函数、`SpscQueue` 与 `MpmcQueue` 入队出队、`Seqlock` 读写、`MemPool` 的 `tryAlloc()`/`tryAcquire()` 与句柄析构、`PacketBuffer` 的 `tryReserve()`/`commit()`/`discard()`/`tryAcquire()`、`Logger` 日志提交与 `getStats()`、`const YamlConfig` 点分路径 `has()`/`isNull()` 与标量 `get<T>()`，以及 `Crc` 的全部 `compute()`/`init()`/`update()`/`finalize()`/`combine()` 接口。
- **冷路径（出错即抛出异常）**：队列/内存池/日志器初始化、`YamlConfig::fromFile()`/`fromString()`/`set()`/`save()` 以及非法容量或内存对齐配置在入口立即抛出类型化异常。

## 使用场景

### 场景 1：锁定内存的控制进程中运行双队列异步日志

- **作为** 在 512 MB 内存开发板上启用 `mlockall` 的系统开发者
- **我希望** 实时线程零堆分配提交 `LOG_INFO` 和 `LOG_ERROR`，并把后台日志线程调用内存上限控制在 256 KiB
- **以便** 高频普通日志刷屏时，关键故障日志依然可靠落盘
- **已知** 配置了 `Options::async = true`、`worker_stack_size = 256 KiB` 与轮转 `FileAppender` 的 `Logger`
- **当** 高频 `INFO` 日志塞满 `normal_queue` 且某线程发出 `LOG_ERROR`
- **那么** `critical_queue` 立即送达并 `fsync()` 该错误日志，同时 `getStats()` 准确汇报常规队列丢弃数量

### 场景 2：防断电损坏的机器人标定参数持久化

- **作为** 编写标定工具的工程师
- **我希望** 使用严格 YAML 1.2 强类型读写和原子保存
- **以便** 类型错误在加载阶段立刻暴露，断电时也不会留下半截标定文件
- **已知** 通过 `YamlConfig::fromFile("calib.yaml")` 打开的标定文档
- **当** 调用 `set()` 修改 `sensors.imu.0.bias` 并执行 `save()`
- **那么** 文件经临时文件、`fsync()`、`rename()` 与父目录 `fsync()` 完成原子更新

## 接口与用法

```cpp
#include "miniawarch/utils/crc.hpp"
#include "miniawarch/utils/logger.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

using namespace miniawarch::utils;

// 1. YAML 1.2 配置加载、强类型读取与修改
auto cfg = YamlConfig::fromString("sensors:\n  imu:\n    rate_hz: 800\n");
const int rate = cfg.get<int>("sensors.imu.rate_hz");
cfg.set("sensors.imu.rate_hz", 1000);

// 2. 运行期硬件加速单次 CRC-32C 计算
const char payload[] = "123456789";
const auto sum = crc32c(payload, 9);

// 3. 异步日志诊断计数读取
Logger::Options opts {};
opts.async = true;
Logger logger(opts);
const auto stats = logger.getStats();
(void)rate;
(void)sum;
(void)stats;
```

## 实现细节

### 内存对齐、无锁队列与顺序锁（`utils/seqlock`）

![miniAWARCH 无锁队列与顺序锁同步机制](../assets/diagrams/utils-lockfree-primitives.zh_CN.svg)

- **`utils/align`**：64 字节缓存行常量 `kCacheLineSize`、受 `UnsignedIntegerCpt` 约束的 `isPow2()` 与 `isPow2Capacity()`、带溢出检查的 `alignUp()` 与 `roundUpPow2()` 以及 `isAligned()`。
- **`MpmcQueue<DataT, Allocator>`**：2 的幂有界多生产者多消费者无锁环，每槽带原子序号，读写索引按 64 字节隔离，提供 `getSize()` 与支持刷新屏障的单调 `getWritePosition()`。
- **`SpscQueue<DataT>`**：2 的幂单生产者单消费者无锁环，使用 `std::launder` 保护对齐原始存储并提供 `getSize()`。
- **顺序锁 `utils/seqlock`**：`seqlockWrite()`、`seqlockReadSequential()` 与 `seqlockReadLatest()`，通过 `std::atomic_ref` 复制内联数据，单次读取最多重试 16 次。

### 共享内存池（`utils/mempool`）与报文缓冲（`utils/packet_buffer`）

- **`MemPool`（v3）**：将 64 字节对齐区域依次划分为 `PoolHeader`、`FreeAllocRing`（轮转起点 `idx`）、`SlotMetaTable`（每槽 64 字节：48 位 `generation` + 64 位 `owners` 位图）与 `SlotData`。提供 24 字节 `WriteHandle`（`getData()`、`getCapacity()`、`getSlot()`、`getGeneration()`、`as<T>()`）与 32 字节 `ReadHandle`（`getData()`、`getSize()`、`getOffset()`、`getSlot()`、`getGeneration()`、`getPoolSlotCount()`、`as<T>()`）。池元信息读取：`getSlotCount()`、`getSlotSize()`、`getSlotStride()`、`getTotalSize()`、`getAlignedSlotStride()`。
- **`PacketBuffer`（v4）**：三条 64 字节缓存行组成 `ControlBlock`（配置、`head`、`dropped`），紧接 `MemPool` 与尾部 `ring_seq_` / `ring_desc_` 数组。提供 `tryReserve()`、`commit()`、`discard()`、`tryAcquire()`、`getHistoryCapacity()`、`getDroppedCount()`、`getPosition()`、`getSlotSize()`、`getSlotCount()`、`getSlotStride()` 与 `getRegionSize()`。

### 异步日志（`utils/logger`）

![miniAWARCH 双队列异步日志流水线](../assets/diagrams/utils-logger-pipeline.zh_CN.svg)

- 定长内联 `LogEvent`（单调与墙上微秒时间戳、缓存 PID/TID、源码位置、序号、内联 `host_`/`tag_`/`msg_`、`isTruncated()`）。
- 按需分配 `async_state_`（`Options::async == false` 时跳过队列分配）、`sizeof(Logger) <= 512`、按页对齐的 `worker_stack_size`（默认 `kDefaultWorkerStackSize = 256 KiB`、`getMinWorkerStackSize()`）、`getStats()` 返回 `Logger::Stats`、无锁双缓冲运行期过滤、线程局部重入防死锁守卫、`ConsoleAppender`（`setColorEnabled()`）、按体积轮转 `FileAppender`、`hexdump()` 与 `AssertHook`。

### YAML 配置（`utils/yaml_parser`）

![miniAWARCH YAML 配置流水线](../assets/diagrams/utils-yaml-pipeline.zh_CN.svg)

- `YamlConfig`：`fromFile()`、`fromString()`、`getRoot()`、`getFilePath()`、`getKeys()`、`has()`、`isNull()`、`empty()`、强类型 `get<T>()` / `set<T>()`（标量、`.inf`/`-.inf`/`.nan`、`std::string`、`std::vector<T>`、`std::array<T, N>`、`std::optional<T>`、`std::nullopt_t`）、`erase()`、`clear()`、`save()` 与 `toString()`。

### 硬件加速 CRC（`utils/crc`）

- 覆盖 8/16/32 位宽（`CrcWidthCpt`）的 `Crc<WidthT, Poly, Init, RefIn, RefOut, XorOut>`：内置 `Crc8`、`Crc8Maxim`、`Crc16Ccitt`、`Crc16Modbus`、`Crc32`、`Crc32c`；x86_64 AVX-512 `VPCLMULQDQ`/`PCLMULQDQ`/`SSE4.2` 与 AArch64 ARMv8 `+crc` 运行期自动分派；编译期 `constexpr` `Slicing-by-8` 软件路径；`compute()`、流式 `init()`/`update()`/`finalize()` 及 `combine()`（`crc32Combine()`、`crc32cCombine()`）。

## 验证方案

由 [test_align.cpp](../../test/test_align.cpp)、[test_mempool.cpp](../../test/test_mempool.cpp)、[test_packet_buffer.cpp](../../test/test_packet_buffer.cpp)、[test_logger.cpp](../../test/test_logger.cpp)、[test_yaml_parser.cpp](../../test/test_yaml_parser.cpp) 与 [test_crc.cpp](../../test/test_crc.cpp) 覆盖：

- 对齐与溢出边界、队列并发、48 位代次防 ABA 与零泄露多线程内存池压力测试。
- `PacketBuffer` v4 缓存行布局、版本校验、并发覆写重试与丢弃计数。
- 日志编译期裁剪、关键队列隔离、`sizeof(Logger) <= 512`、同步模式零队列分配、`pthread_getattr_np` 线程内存核验、重入防死锁守卫与文件轮转。
- YAML 1.2 锚点别名展开、`VALNIL` 覆写清除、自动内存区整理、原子 `save()` 与多线程 `const` 无锁并发只读。
- 全长度与非对齐偏移下的 CRC 多后端逐字节交叉核对、`constexpr` 标准向量、非对称反射与 `combine()`。
