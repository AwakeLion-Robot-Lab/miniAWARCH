# 操作系统与硬件抽象层设计文档（`miniawarch-al`）

[English](osal.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

- **OSAL**：操作系统抽象层，用类型安全的 RAII C++20 接口封装 Linux POSIX 系统调用。
- **OFD 锁**：Linux 开放文件描述（OFD）字节范围锁（`F_OFD_SETLK` / `F_OFD_SETLKW`），绑定到独立的打开文件描述，进程终止时由内核自动释放。
- **单调时钟**：`CLOCK_MONOTONIC`，持续递增且不受 NTP 或手动调整系统时间影响的时钟源。
- **启动握手**：`Thread` 构造期间的零堆内存分配同步流程，保证构造函数返回前已完成内核 `tid` 采集、线程命名、调度策略、CPU 亲和性绑定与线程内存预触页。
- **等待集（WaitSet）**：编译期固定容量、零堆内存分配的 `ppoll(2)` 多路复用器，同时监听 `Event` 与任意原始 Linux 文件描述符。

## 概览与问题背景

`miniawarch-al` 位于整个框架最底层，不依赖任何上层模块。当前包含四个已实现的 Linux OSAL 模块，声明于 `mar::osal` 并一跳导出至 `mar::`（`mar::this_thread` 为 `mar::osal::this_thread` 的别名）：共享内存（[shm.hpp](../../include/miniawarch/osal/shm.hpp)）、时钟与周期等待（[time.hpp](../../include/miniawarch/osal/time.hpp)）、事件通知与多路等待（[event.hpp](../../include/miniawarch/osal/event.hpp)）以及实时线程（[thread.hpp](../../include/miniawarch/osal/thread.hpp)），由统一聚合门面头文件 [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) 引入。后续规划在阶段三补充通用 Linux HAL（`gpio`、`pwm`、`spi`、`uart`），在阶段四补充 `osal/rpmsg` 异构多核端点封装。

## 设计思考

### 共享内存（`osal/shm`）：无中心代理命名与崩溃残留恢复

独立 Linux 进程要在用户态直接共享同一组物理内存页，同时不引入常驻中心代理进程，还要在某个进程被 `SIGKILL` 强制终止后能自动清理重建。

第一直觉容易想到 `memfd_create(2)`：它支持进程退出自动释放内存，也能做尺寸封存（`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`）。顺着往下推就会撞到限制：`memfd_create` 在内核里没有全局名称表，互无亲缘关系的独立进程必须借助中心代理进程或额外的 `AF_UNIX` + `SCM_RIGHTS` 监听线程才能传递文件描述符。

`SHM<SHMType>` 按使用场景把三种映射介质各归其位：

- `SHMType::Normal` 采用 POSIX `shm_open()` 映射到 `/dev/shm/aw_<name>`，搭配 `SHMOpenMode`（`CreateExclusive`、`CreateOrRecover`、`OpenExisting`）与创建者独占的非阻塞 `flock`。发布者崩溃后以 `CreateOrRecover` 重启时，能立即拿到 `flock`，解绑旧名称并重建同名对象，同时 POSIX 语义让仍在读取旧物理页的存活订阅者继续安全运行。订阅者以 `OpenExisting` 接入且不持有 `flock`，不会阻断发布者恢复。
- `SHMType::Anonymous` 使用带尺寸封存的 `memfd_create()`，服务父子进程 `fork()` 共享。
- `SHMType::Persistent` 映射常规磁盘文件，跨重启保留字节内容。
- `SharedObjectIdentity`（`getID()`）提供内核 `(st_dev, st_ino)` 对象身份，`lockRange()` / `tryLockRange()` / `unlockRange()` / `isRangeLocked()` 封装 Linux OFD 字节锁，为 `comm/ipc` 与 `comm/blackboard` 识别所有者替换、串行化写入和清理异常退出订阅者提供底层依据。

### 时钟与周期等待（`osal/time`）：编译期时钟隔离与 O(1) 绝对周期网格

高频控制循环直接写 POSIX 定时或混用 `std::chrono` 时常见三类隐蔽故障：NTP 校时导致 `CLOCK_REALTIME` 跳变破坏周期计算；64 位有符号纳秒差值在极值下溢出回绕；相对睡眠（`sleep_for`）逐周期累积漂移且会被信号中断（`EINTR`）提前唤醒。

`osal/time` 通过类型隔离和饱和算法避免这三类问题：

- `BaseTimePoint<Derived>` 把 `MonotonicTimePoint`（`CLOCK_MONOTONIC`）和 `RealtimeTimePoint`（`CLOCK_REALTIME`）拆为独立的 8 字节类型，跨时钟域相减或比较在编译期直接报错。
- 8 字节 `Duration` 的加减、缩放与取反均在 64 位整数边界饱和截断；`nsToTimespec()` 与 `timespecToNs()` 对负时间戳归一化处理，保证 64 位极值双向无损互转，并在 32 位 `time_t` 平台上安全钳制 `tv_sec`。
- `sleepUntil()` 基于 `clock_nanosleep` 与 `TIMER_ABSTIME` 等待并在 `EINTR` 时重试；`PeriodicTimer` 按周期整数倍推进目标唤醒时刻，超时后以 O(1) 跳过错过的节拍，通过 `TickInfo` 汇报期望时刻、实际时刻、调度抖动（`TickInfo::jitter()`）与 `missed_ticks`，把降频或告警策略交给上层决定。所有时间查询接口保留 `std::chrono` 风格命名（`nanoseconds()`、`milliseconds()`、`elapsed()`）。

### 事件通知与等待集（`osal/event`）：信号安全与显式模式校验

机器人执行器往往既要响应内部唤醒（包含 POSIX 信号处理函数里的唤醒），又要监听原始 Linux 文件描述符（CAN 套接字、串口、`timerfd`），且等待热路径不能做堆内存分配。

Linux `eventfd` 契合轻量唤醒需求：内核里只有一个 8 字节计数器，天然支持 `ppoll(2)`。不过内核有一个容易踩坑的细节：`EFD_SEMAPHORE` 信号量语义在 `eventfd(2)` 创建时固定，事后无法通过 `fcntl(2)` 查询。如果盲目接管裸描述符，调用方就可能把合并计数和信号量语义混用。因此 `Event::adoptFD(fd, mode)` 要求显式传入 `EventMode` 并强制打开 `O_NONBLOCK` 与 `FD_CLOEXEC`，同进程复制通过 `duplicate()`（`F_DUPFD_CLOEXEC`）保留 `getMode()`，跨进程则通过 `sendTo()` / `receiveFrom()` 随 `SCM_RIGHTS` 附带校验过的 8 字节 `EventTransferHeader`（`"MWEV"`、`MSG_NOSIGNAL`、`MSG_CMSG_CLOEXEC`），模式不匹配立即失败。

为了在信号处理函数中安全唤醒等待线程，`Event::notify()` 在 `EINTR` 时重试，并在 `write(2)` 前后保存并恢复 `errno`。多路复用器 `WaitSet<MaxEntries>` 用内联定长 `std::array` 保存 `pollfd`、调用方 `tag` 与独立的 `ReadyEvent` 快照数组，让调用方在遍历 `WaitResult::events` 期间可以安全增删或修改已注册描述符。

### 线程与实时调度（`osal/thread`）：零堆启动握手与 `mlockall` 内存边界

在嵌入式 Linux 上用 `std::thread` 启动实时线程并在线程函数体内配置调度，会立刻碰到三个现实问题：

1. **8 MB 默认线程内存预留**：glibc 默认为每条线程预留 8 MB 线程内存空间；一旦进程调用 `mlockall(MCL_CURRENT | MCL_FUTURE)`，每条线程都会把这 8 MB 全部锁定在紧张的板载内存里。
2. **启动竞态与缺页中断**：构造函数在子线程完成命名、调度策略、CPU 亲和性绑定和预触页之前就返回，外部可能读到尚未就绪的 `tid`，或让线程在进入实时循环后才触发缺页。
3. **跨 `fork()` 的实时优先级泄漏**：`SCHED_FIFO` 或 `SCHED_RR` 线程调用 `fork()` 时，若未启用 `SCHED_RESET_ON_FORK`，子进程会继承实时调度优先级。

`osal::Thread` 在构造函数返回前统一处理这三类问题：

- `ThreadOption::validate()` 提前校验全部参数，创建前通过 `pthread_attr_setstacksize` 按页限定 `stack_size`（默认 `512 KiB`，对照 `Thread::getMinStackSize()` 校验）。
- 实时策略（`SchedPolicy::FIFO`、`SchedPolicy::RR`）自动附加 `SCHED_RESET_ON_FORK`。
- 零堆内存分配的启动握手等待子线程完成内核 `tid` 采集、`pthread_setname_np` 命名、调度策略与 nice 配置、`CPUSet` CPU 亲和性绑定以及可选 `prefault_bytes` 预触页后再返回，任何一步失败均通过异常传回构造端。

析构可汇合 `Thread` 时自动调用 `join()`，自析构调用 `std::terminate()`。`this_thread` 辅助函数和 `lockProcessMemory()` / `unlockProcessMemory()` 为 `main()` 主线程和外部线程提供一致的配置与 `getPageFaultsNum()` 缺页诊断能力。

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01`、`R-RT-04`、`R-RT-07`、`R-OSAL-01` 至 `R-OSAL-06`。

- **热路径（无锁、零堆内存分配、`noexcept`）**：`Duration` 与时间点运算、`sleepUntil()`、`sleepFor()`、`spinUntil()`、`PeriodicTimer::wait()`、`Stopwatch::elapsed()`/`lap()`、`Event::notify()`/`tryWait()`/`wait()`/`waitFor()`/`waitUntil()`/`reset()`、`WaitSet` 注册与等待、`CPUSet` 查询、`this_thread::getTID()`/`getCurrentCPU()`/`getPageFaultsNum()`/`yield()` 以及非阻塞 `SHM` OFD 字节锁（`tryLockRange()`、`unlockRange()`、`isRangeLocked()`）。
- **冷路径（出错即抛出异常）**：`SHM` 构造、`lockRange()` 与 `tryOpenExisting()`、`Event` 构造/`duplicate()`/`adoptFD()`/`sendTo()`/`receiveFrom()`、`Thread` 构造/`join()`、`ThreadOption::validate()`、`this_thread::setOption()`/`getOption()` 与 `lockProcessMemory()`/`unlockProcessMemory()` 在参数错误或系统调用失败时立即抛出类型化异常。

## 使用场景

| 场景 | 前置配置 | 触发动作 | 预期行为 |
| --- | --- | --- | --- |
| 零缺页 1 kHz 实时控制线程 | 进程按 [DEV_SETUP.zh_CN.md](../DEV_SETUP.zh_CN.md) 配置 `rtprio` 与 `memlock` 权限，调用 `lockProcessMemory()` 并以 `ThreadOption` 启动绑定核心、512 KiB 空间且完成预触页的 `SCHED_FIFO` `osal::Thread`。 | 线程基于 `PeriodicTimer::fromFrequency(1000.0)` 循环运行。 | 线程构造返回即完全就绪，循环期间 `this_thread::getPageFaultsNum()` 保持不变，`TickInfo::jitter()` 给出精确唤醒偏差。 |
| 单线程同时等待事件与外设描述符 | `WaitSet<8>` 注册 `osal::Event` 与非阻塞 CAN 套接字描述符。 | 信号处理函数调用 `event.notify()`，或在截止时刻前收到 CAN 帧。 | `waitUntil(deadline)` 返回 `WaitStatus::Ready`，并通过 `WaitResult::events` 快照切片给出就绪项。 |

## 接口与用法

头文件：
- [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)（统一聚合门面头文件）
- [shm.hpp](../../include/miniawarch/osal/shm.hpp) 与 [shm_impl.hpp](../../include/miniawarch/impl/osal/shm_impl.hpp)
- [time.hpp](../../include/miniawarch/osal/time.hpp) 与 [time_impl.hpp](../../include/miniawarch/impl/osal/time_impl.hpp)
- [event.hpp](../../include/miniawarch/osal/event.hpp) 与 [event_impl.hpp](../../include/miniawarch/impl/osal/event_impl.hpp)
- [thread.hpp](../../include/miniawarch/osal/thread.hpp) 与 [thread_impl.hpp](../../include/miniawarch/impl/osal/thread_impl.hpp)

```cpp
#include "miniawarch/miniawarch.hpp"

mar::Event stop_event(mar::EventMode::Nonblock);
mar::ThreadOption opt {};
opt.name = "ctrl_loop";
opt.policy = mar::SchedPolicy::Other;
opt.affinity = mar::CPUSet::single(0);
opt.prefault_bytes = 64U * 1024U;

mar::Thread worker([&stop_event]() {
    mar::PeriodicTimer timer(mar::Duration::fromMilliseconds(1));
    while (!stop_event.tryWait().has_value())
    {
        const mar::TickInfo tick = timer.wait();
        const auto faults = mar::this_thread::getPageFaultsNum();
        (void)tick;
        (void)faults;
    }
}, opt);

stop_event.notify();
worker.join();
```

## 实现细节

### 共享内存（`osal/shm`）

- `SHM<SHMType>` 覆盖 `Normal`、`Persistent` 与 `Anonymous`（`memfd_create` 加 `F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`）。构造函数严格校验 `SHMOpenMode`（非法模式抛出 `std::invalid_argument`），对 `shm_open()`、`open()` 与 `ftruncate()` 自动重试 `EINTR`，并通过 `std::cmp_greater` 防护 `off_t` 与 `std::size_t` 跨位宽转换。
- 查询方法：`getData()`、`getSize()`、`getName()`、`getFD()`、`getID()`、`isOwner()`、`isCreated()`、`isBackingUnlinked()`、`isBackingReplaced()`。
- 非阻塞静态接口：`tryOpenExisting(name, min_size)`。
- OFD 字节锁：`lockRange(offset, length)`（`F_OFD_SETLKW`）、`tryLockRange(offset, length)`（`F_OFD_SETLK`）、`unlockRange(offset, length)`、`isRangeLocked(offset, length)`。

### 时钟与周期等待（`osal/time`）

![miniAWARCH 实时时钟与周期定时器流水线](../assets/diagrams/osal-time-pipeline.zh_CN.svg)

- `Duration`：8 字节有符号 64 位饱和纳秒值，支持 `std::chrono::duration` 转换，提供 `fromNanoseconds()` / `fromMicroseconds()` / `fromMilliseconds()` / `fromSeconds()` / `fromSecondsDouble()` / `fromFrequency()` / `fromTimespec()` 及 `nanoseconds()` / `microseconds()` / `milliseconds()` / `seconds()` / `toChrono()` / `toTimespec()`。
- `MonotonicTimePoint` 与 `RealtimeTimePoint`：派生自 `BaseTimePoint<Derived>` 的独立 8 字节时钟域类型（`epoch()`、`min()`、`max()`、`fromNanoseconds()`、`fromTimespec()`、`nanoseconds()`、`sinceEpoch()`、`toTimespec()`、`now()`）。
- 等待与计时：`sleepUntil()`、`sleepFor()`、`spinUntil()`（ARM/AArch64 执行 `yield`，x86/x86_64 执行 `__builtin_ia32_pause()`）、`PeriodicTimer`、`TickInfo` 与 `Stopwatch`。

### 事件通知与等待集（`osal/event`）

- `Event`：支持 `EventMode::Nonblock`（合并计数）与 `EventMode::Semaphore`（`EFD_SEMAPHORE`），只允许移动的 RAII 句柄，提供 `getFD()`、`getMode()`、`valid()`、`duplicate()`、`adoptFD(fd, mode)`、`sendTo()`/`receiveFrom()`（8 字节 `EventTransferHeader`）、`notify()`、`tryWait()`、`wait()`、`waitFor()`、`waitUntil()` 与 `reset()`。
- `WaitSet<MaxEntries = 32>`：内联保存 `pollfd`、`tags_` 与 16 字节 `ReadyEvent` 快照数组，提供 O(1) 尾部交换移除（`add()`、`addFD()`、`modifyFD()`、`remove()`、`removeFD()`、`clear()`、`getSize()`、`getCapacity()`），返回 `WaitResult { status, events, error_code }` 并原样保留内核 `POLLERR`、`POLLHUP` 与 `POLLNVAL` 位。

### 线程与实时调度（`osal/thread`）

- `CPUSet`：零堆内存 `cpu_set_t` 封装（`kMaxCPUs`、`single()`、`add()`、`contains()`、`getCount()`、`empty()`、`getNativeHandle()`）。
- `ThreadOption`：`name`（最多 15 字节）、`policy`（`SchedPolicy::Other`、`Batch`、`Idle`、`FIFO`、`RR`）、`priority`、`std::optional<int> nice`、`std::optional<CPUSet> affinity`、`stack_size`（默认 `512 KiB`）、`prefault_bytes`（保留 `kPrefaultGuardMargin = 64 KiB` 余量）、`getMinPriority()`、`getMaxPriority()` 与 `validate()`。
- `Thread`：支持变参 `Thread(fn, args..., [option])` 零堆启动握手，提供自动回收 `~Thread()`、`join()`、`swap()`、`joinable()`、`getTID()`、`getNativeHandle()`、`getMinStackSize()` 与 `getHardwareConcurrency()`。
- `this_thread` 与内存锁定：`setOption()`、`getOption()`、`getTID()`、`getCurrentCPU()`（返回 `int`，失败返回 `-1`）、`getPageFaultsNum()`（`PageFaultStats`）、`yield()`、`lockProcessMemory(flags)` 与 `unlockProcessMemory()`。

### 规划模块（阶段三与阶段四）

- **阶段三（`hal/`）**：结合 ARM64 Cortex-A 目标开发板验证，在 `include/miniawarch/hal/` 下实现通用 Linux 外设驱动抽象（`gpio.hpp`、`pwm.hpp`、`spi.hpp`、`uart.hpp`）。
- **阶段四（`osal/rpmsg.hpp`）**：封装 Linux 标准 `<linux/rpmsg.h>` 端点，提供非阻塞异构多核报文收发并直接接入 `WaitSet` 多路复用。

## 验证方案

由 [test_shm.cpp](../../test/test_shm.cpp)、[test_time.cpp](../../test/test_time.cpp)、[test_event.cpp](../../test/test_event.cpp) 与 [test_thread.cpp](../../test/test_thread.cpp) 覆盖：

- `SHM`：三种映射模式、`SHMOpenMode`、活跃持有者 `EWOULDBLOCK`、`fork()` 共享、阻塞与非阻塞 OFD 字节锁以及 `SIGKILL` 崩溃残留恢复与旧映射保活。
- `Time`：饱和运算、浮点边界、编译期时钟域隔离、`timespec` 极值往返、`EINTR` 重试、`PeriodicTimer` 相位网格与超时跳过、`Stopwatch`。
- `Event` 与 `WaitSet`：合并与信号量模式、`duplicate()`、`adoptFD()`、带 `EventTransferHeader` 校验的 `SCM_RIGHTS` 跨进程传递、信号安全 `notify()`、单调限时等待及遍历期安全修改注册表。
- `Thread`：`CPUSet`、`ThreadOption` 参数校验与优先级查询、零堆启动握手、移动交换与自动回收、变参转发与尾随 `ThreadOption`、调度策略与 `SCHED_RESET_ON_FORK`、CPU 亲和性、`this_thread` 查询与 `PageFaultStats` 以及 `lockProcessMemory()`/`unlockProcessMemory()`。
