# 核心运行时设计文档（`miniawarch-core`）

[English](core.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

| 术语 | 含义 |
| --- | --- |
| **`LifecycleState` 与 `trans_state`** | 贴合调度语义的五态主状态（`Constructed`、`Ready`、`Running`、`Faulted`、`Finished`），以及与主状态正交的过渡动作字段 `trans_state`（回调执行期间发布当前动词，稳态为 `None`）。 |
| **`LifecycleSnapshot` 与 `epoch`** | 固定 16 字节、满足 `RawPODMessageCpt` 的无撕裂状态快照（`state`、`trans_state`、`initialized`、5 字节清零 `reserved`、48 位单调发布代次 `epoch`）。 |
| **`initialized` 门控标志** | 仅在 `on_init` 返回 `true` 后置位、在 `Shutdown` 落定到 `Finished` 时清零的布尔位，决定 `Shutdown` 是否执行 `on_shutdown` 以及 `Recover` 恢复至 `Ready` 还是 `Constructed`。 |
| **侵入式重入守卫** | 基于线程局部变量维护的侵入式单向链表（`details::lifecycle_reentry_guard_t`），零堆内存分配地拦截同实例重入调用。 |
| **`Node` 与 `LifecycleService`** | 浅层虚函数基础节点，组合 `Lifecycle`、有序安全停机（先 `enterSafeState()` 后 `onError()`）、门控 `step(const osal::TickInfo&)` 耗时统计（`NodeStats`）、层级 `resolveName()`、可选 `YAMLConfig` 与 `Logger*`，以及按需绑定的本地 `AF_UNIX` `SOCK_SEQPACKET` 控制服务（8 字节请求 / 24 字节应答）。 |
| **调度类与三段延迟** | Linux 内核按 `stop -> deadline -> RT -> fair -> idle` 严格优先序选择线程（`task_struct`，调度编号为 `gettid()` 的 TID）。一次控制拍变慢可拆为事件到唤醒（`sched_wakeup`）、唤醒到上 CPU（调度排队延迟 `sch delay`）与上 CPU 后业务执行三段。 |
| **执行组（`ExecGroup`）与维护通道** | `Executor` 内共享同一条调度线程与 `osal::ThreadOption`（策略、优先级、`CPUSet`、线程内存上限与预触页）的一组受管节点；非实时维护通道专责处理 `LifecycleService`、断连重连、死订阅者清理等含系统调用的冷路径任务。 |
| **自驱动节点（`isSelfDriven` / `RTNode`）** | 自带独立实时线程与周期定时器的 `Node` 派生类（`isSelfDriven() == true`）。注册入 `Executor` 时由执行器统筹两阶段启停、控制服务转发与故障巡检，避免重复步进。 |
| **故障策略（`FaultPolicy`）** | `Node::step()` 捕获异常并进入 `Faulted` 后，`Executor` 执行的隔离与联动策略：`Isolate`（隔离单节点）、`StopGroup`（停止同组节点）或 `ShutdownAll`（全执行器有序停机）。 |

## 概览与问题背景

`miniawarch-core` 在 `miniawarch-al`（`osal/thread.hpp`、`osal/time.hpp`、`osal/event.hpp`）、`miniawarch-utils`（`logger.hpp`、`yaml_parser.hpp`）与 `miniawarch-comm-ipc`（`comm/layout.hpp`、`comm/ipc/service.hpp`）之上组合构建机器人运行时基础件，并纳入统一聚合门面头文件 [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)。公共符号声明于 `mar::core`，并一跳重导出至 `mar::`：

- **已实现**：
  - [core/lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) 与 [impl/core/lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp)：确定性五态生命周期状态机 `Lifecycle`，供节点、执行器及独立外设驱动复用。
  - [core/node.hpp](../../include/miniawarch/core/node.hpp) 与 [impl/core/node_impl.hpp](../../include/miniawarch/impl/core/node_impl.hpp)：浅层虚函数基础节点 `Node`、无锁静默期 `step_gate_` 屏障、`NodeOption`、`NodeStats` 与可选本地进程间 `LifecycleService`。
  - [core/executor.hpp](../../include/miniawarch/core/executor.hpp) 与 [impl/core/executor_impl.hpp](../../include/miniawarch/impl/core/executor_impl.hpp)：静态多执行组调度与生命周期编排器（`Executor`、`ExecutorOption`、`ExecGroupOption`、`NodeExecOption`、`ExecMode`、`WaitStrategy`、`FaultPolicy`、`ExecutorGroupStats`），支持零额外线程内联 `spin()`、多核独立执行组、非实时维护通道隔离、两阶段启停与逆序安全关闭，以及异步信号安全 `requestStop()`。
  - [core/rt_node.hpp](../../include/miniawarch/core/rt_node.hpp) 与 [impl/core/rt_node_impl.hpp](../../include/miniawarch/impl/core/rt_node_impl.hpp)：自驱动实时节点 `RTNode`（`RTNodeOption`、`RTNodeStats`），持有独立 `osal::Thread`、支持可选 `spin_tail` 的可中断 `CLOCK_MONOTONIC` 周期 `timerfd` 循环以及无锁耗时与缺页统计，在 `Executor` 下以 `ExecMode::Supervised` 受管。

整个运行时层按 `miniawarch-al` 与 `miniawarch-core` 两级解耦，并严守核心框架与下游应用的边界：

```mermaid
flowchart TB
    subgraph App["下游应用与板级适配"]
        A1["具体控制律 / 频率与优先级规划 / isolcpus 与 IRQ 亲和性 / enterSafeState() 动作"]
    end

    subgraph Core["miniawarch-core (多节点运行时与编排)"]
        C1["core/executor.hpp · ExecGroup 线程拓扑 / 周期与 WaitSet 派发 / 维护通道 / 两阶段启停 / FaultPolicy"]
        C2["core/rt_node.hpp · 自驱动 RTNode (isSelfDriven == true)"]
        C3["core/node.hpp · 虚函数 Node / enterSafeState() / step() 统计 / LifecycleService"]
        C4["core/lifecycle.hpp · 五态状态机 / 单字原子快照 / initialized 门控 / 重入守卫"]
    end

    subgraph Comm["miniawarch-comm-ipc (节点成员直接持有)"]
        M1["Publisher / Subscriber / Blackboard / Synchronizer / ServiceServer"]
    end

    subgraph AL["miniawarch-al (单线程与进程级内核原语)"]
        L1["osal/thread.hpp · Thread / ThreadOption / CPUSet / 预触页 / lockProcessMemory()"]
        L2["osal/time.hpp · Duration / MonotonicTimePoint / PeriodicTimer / TickInfo"]
        L3["osal/event.hpp · Event (信号安全唤醒) / WaitSet (零堆 ppoll)"]
    end

    App --> C1
    App --> C2
    App --> C3
    C1 --> C3
    C1 --> L1
    C1 --> L2
    C1 --> L3
    C2 --> C3
    C2 --> L1
    C2 --> L2
    C3 --> C4
    C3 --> M1
    App --> M1
```

## 设计思考

### 设计思考（零）：Linux 内核调度原理与实时执行器的大白话底层直觉

把多个传感器采集、状态估计、闭环控制与日志录包放进同一块 Linux 开发板长期运行时，很多“明明平均 CPU 很闲却突然卡住十几毫秒”的现场故障，根源都在用户态代码与 Linux 内核调度器的配合方式上。在拆解 `Lifecycle`、`Node` 与 `Executor` 的接口之前，先把四个内核底层机制讲透，它们直接决定了整套核心运行时的分层边界：

1. **办事窗口、排队顾客与三段延迟：先拆清“慢在哪里”，再谈调度设计**

   - **是什么**：用大白话理解 Linux 调度器，只需记住三个角色：**一颗逻辑 CPU 就是一个办事窗口**（同一微秒只能执行一条线程的指令），**每一条线程就是一位排队顾客**（嵌入式板上通常同时活跃着几十条采集、控制、日志、网络线程），**Linux 内核调度器就是叫号总管**，负责挑下一位上窗口的顾客、在更紧急的顾客到达时切出当前顾客，并决定新唤醒的顾客排到哪颗核的队列。内核对进程和线程共用同一个结构体 `task_struct`，调度器真正识别的单条线程编号是 `gettid()` 返回的 **TID**（`ps -L` 中的 `LWP`），与进程级编号 `getpid()`（TGID）区分开来。控制循环一旦出现超时毛刺，对照同一条 `CLOCK_MONOTONIC` 时间线上的四个时刻就能立刻分段归因：

   ```mermaid
   flowchart LR
       T1["① 事件发生 (中断 / 定时到达)"]
       T2["② 线程变就绪 (sched_wakeup)"]
       T3["③ 线程真上 CPU (sched_switch)"]
       T4["④ 本拍计算完成"]

       T1 -->|"驱动 / 中断 / 唤醒链路耗时"| T2
       T2 -->|"调度排队延迟 (sch delay)"| T3
       T3 -->|"业务锁等待 / 缺页 / I/O / 计算耗时"| T4
   ```

   - **为什么这样考虑**：实时调度策略不会让单颗 CPU 算得更快，它压缩的是 **② → ③** 的最坏排队上界；① → ② 归驱动与中断，③ → ④ 归业务热路径实现。对 1 kHz 控制环而言，即使 999 拍耗时 80 µs，只要第 1000 拍因缺页或抢占卡顿 12 ms，设备就可能失控。因此框架把单线程与进程级内核参数（调度策略、优先级、`CPUSet`、有界线程内存、预触页、`mlockall`）下沉到 `miniawarch-al` 的 [osal/thread.hpp](../../include/miniawarch/osal/thread.hpp)，把多节点线程分组、阻塞等待循环、维护隔离与启停协调上收到 `miniawarch-core` 的 `core/executor.hpp`。

2. **先看调度类阶梯，再看类内规则：为什么 `nice -20` 抢不过实时线程**

   - **是什么**：Linux 6.12 主线把不同调度规则排成严格的优先级阶梯：`stop（内核停机迁移） -> deadline（EDF + CBS 带宽隔离） -> RT（SCHED_FIFO / SCHED_RR） -> fair（普通公平类） -> idle（空闲占位）`。叫号总管每次从高到低依次查找，只要同核上有可运行且具备预算的实时线程，普通公平类就算把 `nice` 调到 `-20` 也无法越级抢占。普通公平类内部已从经典 CFS（按加权虚拟运行时间 `vruntime += delta_exec * 1024 / weight` 选最落后的线程）演进到 Linux 6.6–6.12 的 **EEVDF**（先用服务滞后量 `lag >= 0` 判定是否尚未透支算力，再在合格者中选虚拟截止时间最早的短请求任务）。同时需要注意三处工程边界：
     - **用户态与内核态优先级数值方向相反**：普通线程 `nice` 为 `-20..+19`（越小权重越高，内核 `static_prio = 120 + nice`），实时线程 `sched_priority` 为 `1..99`（越大越优先，内核 `prio = 99 - sched_priority` 落在 `0..98`，越小越靠前）。
     - **`SCHED_FIFO` 跑到主动阻塞才下台，死循环会饿死同核低优先级任务**：`SCHED_FIFO` 同级先到先跑，被更高实时级抢占后留在队头恢复；`SCHED_RR` 在同级之间按量子时间片轮转（量子由 `sched_rr_get_interval()` 动态查询）。
     - **配额限流会制造规律性周期毛刺**：在容器或 `systemd` 环境下，Cgroup v2 的 `cpu.max` 多核消耗叠加（4 核满载 50 ms 就能耗尽 100 ms 周期内的 200 ms 配额），耗尽后即便整机有空闲核也会全组挂起；传统实时防饿死限流（`/proc/sys/kernel/sched_rt_runtime_us` 默认 950 ms / 1 s）在粗粒度下也会造成 50 ms 集中停顿（Linux 6.12 引入细粒度 Fair Deadline Server 缓解）。
   - **为什么这样考虑**：把 1 kHz 控制节点、30 Hz 视觉节点和磁盘日志塞进同一条线程，高优先级任务无法抢占低优先级耗时计算；让 `SCHED_FIFO` 线程做忙等轮询，则会拖死同核上的看门狗与终端。因此 `Executor` 允许按频率与实时等级划分多个 `ExecGroup`（遵循单调速率原则：频率越高、实时优先级越高，工程上落在 `1..80` 为系统看门狗和关键硬件中断线程留出顶端区间），并要求每条实时执行循环每拍末尾都经由 `PeriodicTimer` 或 `WaitSet` 主动阻塞让出 CPU。

3. **实时尾延迟的三只“隐形拦路虎”：优先级反转、按需分页缺页与内核不可抢占区**

   - **是什么**：除了排队延迟，③ → ④ 与内核切换路径上有三类最常见的隐形尖刺：
     - **优先级反转**：高优先级线程 H 等待低优先级线程 L 持有的普通互斥锁，此时中优先级线程 M 抢占 L 并持续占用 CPU，导致优先级最高的 H 被中优先级的 M 无限期卡住。
     - **按需分页缺页与热路径堆分配**：Linux 默认按需分配物理页。新建线程的私有线程内存首次写入触发次缺页（内存紧张时甚至同步触发毫秒级直接回收 Direct Reclaim）；可执行文件、动态库首次读入或匿名页从 swap 换入触发毫秒级主缺页；热路径调用 `malloc`/`new` 还会争抢分配器锁并触发 `brk`/`mmap`。
     - **内核不可抢占临界区**：普通内核下若目标 CPU 正处于关抢占自旋锁或长硬件中断中，高优先级线程也必须等待退出临界区。合入 Linux 6.12 主线的 `PREEMPT_RT` 将绝大多数自旋锁转为支持优先级继承的睡眠锁并将硬中断线程化，把内核态抢占延迟压到数十微秒级。
   - **为什么这样考虑**：这三类延迟来源直接定下了整套运行时的工程红线。进程初始化阶段由应用显式调用 `mar::lockProcessMemory()`（`mlockall(MCL_CURRENT | MCL_FUTURE)`）；`osal::Thread` 在构造握手返回前设定有界线程内存（默认 `512 KiB`，防止 glibc 默认 8 MiB 乘以多条线程锁爆开发板内存）、按页预触页（保留 `64 KiB` 保护余量）并自动为 `FIFO`/`RR` 附加 `SCHED_RESET_ON_FORK`；进入 `Executor` 热路径后保持零堆内存分配、零互斥锁、零磁盘/网络系统调用，并由 `this_thread::getPageFaultsNum()` 持续核验稳态零缺页。

4. **主动阻塞防丢唤醒，以及多核绑核的“隔离错觉”**

   - **是什么**：线程进入睡眠等待事件时，内核必须遵守“先挂入等待队列并置为睡眠态 → 带屏障复查条件 → 仍不满足再调 `schedule()`”的固定顺序，反过来就会发生**丢唤醒（Lost Wakeup）**导致永久挂起；用 `sched_yield()` 忙轮询则会让线程停留在 `TASK_RUNNING` 态，在公平类下延迟完全不可控。在多核 SMP 上，频繁跨核迁移会打冷 L1/L2 私有缓存、冲刷 TLB 并加剧伪共享，但调用 `CPUSet` 绑核（`pthread_setaffinity_np`）只限制“本线程留在这颗核上”，**并不会把其他进程和网卡/USB 硬件中断赶出这颗核**；真正的核隔离须在系统部署层配合 `isolcpus`、`nohz_full`、`rcu_nocbs` 与 `/proc/irq/*/smp_affinity_list`。而在单核板卡（如 SG2002 LicheeRV Nano）上没有备用核可隔离，核心手段是合理的优先级分层与压缩单拍计算耗时。
   - **为什么这样考虑**：`Executor` 的全部阻塞等待均复用 Linux 内核等待队列原语（`osal::PeriodicTimer` 的绝对时间睡眠与 `osal::WaitSet` 的 `ppoll` 搭配异步信号安全 `osal::Event`），避免丢唤醒与忙等；`Executor` 通过 `ExecGroupOption::thread_option` 暴露可选绑核能力，把内核启动参数与中断亲和性留在部署层，同时支持 0 额外线程模式（主线程直接 `spin()`）直接适配单核开发板。

### 设计思考（一）：确定性五态 `Lifecycle` 状态机

#### 贴合调度语义的五态模型与正交 `trans_state`

实时节点在正式输出控制量之前存在两个不同阶段：对象刚构造但尚未分配运行期资源的 `Constructed`，以及内存池、共享内存句柄与外设均已备妥但输出静默的 `Ready`。系统启动时，编排器可先令全部节点经 `Initialize` 进入 `Ready`，确认全部就绪后再统一 `Start` 放行输出；运行期需要暂停或处置故障时，`Stop` 或 `Fault` 可立刻停用输出同时保留已分配资源。

通过与主状态正交的 `trans_state` 字段表示执行中的过渡动作，主状态枚举保持精简的 5 个值，同时向外部完整暴露正在执行的切换步骤：

- **`isRunning()` 要求同时处于稳态与运行态（`state == Running && trans_state == None`）**：执行 `Start` 期间保持 `(Ready, Start)`，仅在 `on_start` 返回 `true` 后才原子发布 `(Running, None)`，防止实时循环提前输出；执行 `Stop`、`Fault`、`Shutdown` 时先发布对应的 `trans_state`，使 `isRunning()` 在回调开始前即刻变为 `false`，让实时控制线程先停输出再执行清理钩子。
- **简洁的布尔与无返回值回调**：可能拒绝或失败的前向钩子（`on_init`、`on_start`、`on_recover`）返回 `bool`（`on_init` 与 `on_start` 缺省返回 `true`，`on_recover` 缺省返回 `false`），停止、关闭与错误处理钩子（`on_stop`、`on_shutdown`、`on_error(LifecycleState prev)`）返回 `void`。

#### 单字 64 位 `packed_state_` 与缓存行物理隔离

高频控制循环（500 Hz 至 1 kHz）每周期读取 `isRunning()` 或 `getSnapshot()`，而冷路径状态切换（`initialize()`、`start()`、`stop()`、`fault()`、`shutdown()`）在互斥锁下串行执行。如果将 `state`、`trans_state`、`initialized` 与 `epoch` 分散在多个变量中，并发读取会观测到错位组合（例如新状态配旧 `epoch`）；如果与 `transition_mtx_` 紧邻排布，冷路径加锁会引发跨核缓存行伪共享。

`Lifecycle` 将 `(state, trans_state, initialized, epoch)` 打包为单个 64 位原子整数 `packed_state_`（通过 `static_assert(std::atomic<std::uint64_t>::is_always_lock_free)` 锁定无锁要求）。热路径原子字段（`packed_state_`、`transition_count_`、`error_count_`）独占一条 `alignas(64)` 缓存行，冷路径的 `transition_mtx_`、`name_` 与 `callbacks_` 位于另一条 `alignas(64)` 缓存行。所有状态发布采用 `memory_order_release`，所有热路径查询采用单次 `memory_order_acquire` 加载，全程无锁、零堆内存分配且无撕裂。

#### 严格 `initialized` 门控、零堆重入守卫与异常捕获

对半初始化的外设句柄或缓冲区执行清理逻辑极易引发崩溃。`Lifecycle` 仅在 `on_init` 返回 `true` 时将 `initialized` 置为 `true`：

- `on_init` 返回 `false` 或抛出异常时，状态机保持 `initialized = false` 进入 `Faulted`，并调用 `on_error(Constructed)`。
- 从 `Constructed` 或初始化失败后的 `Faulted` 调用 `shutdown()` 时，跳过 `on_shutdown` 直接落定到 `Finished`。
- 从 `Running` 调用 `shutdown()` 时，在 `isRunning()` 变为 `false` 后按顺序先执行 `on_stop`，再执行 `on_shutdown`。
- 从 `Faulted` 调用 `recover()` 且 `on_recover` 返回 `true` 时，若 `initialized == true` 恢复至 `Ready`，若 `initialized == false` 退回 `Constructed` 以支持重新执行 `initialize()`。
- 析构函数（`~Lifecycle() noexcept = default`）绝不自动调用任何用户回调，避免子类析构阶段的悬空捕获或虚函数分派风险。

为防止回调或观察者内部再次调用同一实例造成自死锁，`details::lifecycle_reentry_guard_t` 在每个线程维护一条以 `const void* owner` 为键的 `thread_local` 侵入式单向链表（帧对象位于调用帧内，零堆内存分配）：同实例重入时 `transition()` / `tryTransition()` 立刻返回 `TransitionStatus::ReentrantCall`，`setCallbacks()` / `setTransitionObserver()` 抛出 `std::logic_error`，跨实例嵌套切换正常放行。所有转移回调均在 `try/catch (...)` 内执行，异常封存至 `TransitionResult::exception` 与 `TransitionResult::error_exception`（按需通过 `rethrowIfException()` 重抛）。

### 设计思考（二）：浅层虚函数 `Node`、直接端点所有权与有序安全停机

#### 虚函数封装、端点直接持有与模板方法扩展点

`Node` 在 `Lifecycle` 之上提供统一的虚函数钩子接口（`onInit()`、`onStart()`、`tick(const osal::TickInfo&)`、`onStop()`、`onShutdown()`、`enterSafeState()`、`onError(LifecycleState)`、`onRecover()`、`onTransition(const TransitionResult&)`），同时提供回调构造函数（`Node(name, callbacks, on_tick, opt)`）用于简洁的内联节点构建。子类直接将 `Publisher`、`Subscriber`、`Blackboard`、`Synchronizer` 与 `ServiceServer` 声明为自身成员（例如在 `onInit()` 中初始化 `std::optional<Publisher<T>>`，在 `onShutdown()` 中释放），保留对零拷贝 `tryLoan()` / `tryBorrow()`、`tryView()` 以及 `WaitSet` 文件描述符的直接访问能力。

派生运行时类（例如 `RTNode`）通过专用的 `protected` 模板方法钩子扩展生命周期转移（`onBeforeInit()`、`onInitRollback()`、`onAfterInit()`、`onBeforeStop()`、`onBeforeError()`、`onBeforeShutdown()`、`onAfterShutdown()`、`onAfterTransition()`、`isSelfDriven()`）：

- `onBeforeInit()` 最先执行以准备派生运行时资源；随后执行 `onInit()` 与 `onAfterInit()`，若其中任一步返回 `false` 或抛出异常，则调用 `onInitRollback()` 回滚前置框架资源，再由 `Lifecycle` 落定到 `Faulted`（`initialized == false`）。
- `onBeforeStop()`、`onBeforeError()` 与 `onBeforeShutdown()` 在 `isRunning()` 变为 `false` 之后、用户停机或故障钩子之前执行；`onAfterShutdown()` 在外部调用 `transition(Stop)` 与 `transition(Shutdown)`（含 `stop()`、`shutdown()` 及 `LifecycleService` 远程请求）尾部观测到 `isFinished()` 时执行，确保外部调用方能回收自关闭工作线程。
- `onAfterTransition()` 在状态落定之后、用户 `onTransition()` 之前执行。当 `Executor` 将原始描述符触发器绑定到节点时，`Node::transition_wakeup_`（由冷路径 `transition_wakeup_mtx_` 保护）在成功状态转移后通知对应执行组的 `stop_event`，使纯 `EventDriven` 原始描述符触发器在 C++ 直接调用 `recover()` + `start()` 后即时解除静音。

#### 有序 `enterSafeState()` 安全停机与异常安全的 `step()`

每当 `Node` 进入 `Faulted`（主动调用 `fault()`、`initialize()` 失败、回调抛出异常或 `tick()` 抛出未捕获异常），`Lifecycle` 先将 `isRunning()` 置为 `false`，再按固定顺序调用故障回调：

1. 执行 `onBeforeError(prev_state)` 停止派生执行设施。
2. 在 `try/catch (...)` 保护内执行 `enterSafeState()`，优先完成执行器卸力或安全帧发布；若 `enterSafeState()` 抛出异常，先保存异常指针。
3. 无条件执行 `onError(prev_state)` 完成故障记录或恢复准备。
4. 若第 2 步捕获到异常则重新抛出，由 `Lifecycle` 记录到 `TransitionResult::error_exception`。

`Node::step(const osal::TickInfo& info) noexcept` 通过无锁静默期屏障（`step_gate_`，最高位 `kStepDrainBit` 加低 63 位在途步进计数，并与 `Lifecycle::packed_state_` 之间配对 `std::atomic_thread_fence(std::memory_order_seq_cst)`）保护每次 `tick(info)` 执行。在 `onStop()`、`onShutdown()` 或 `enterSafeState()` 执行前，`step_drain_guard_t` 置位 `kStepDrainBit` 并等待所有外部线程上的在途 `step()` 退出；而在 `tick()` 内部自触发的状态转移（`selfStepDepth() > 0`）改走 `lifecycle_.tryTransition()`（遇到 `Busy` 且请求为 `Fault` 时记录 `deferred_fault` 并在退出守卫后补发；每当 `tick()` 内的 `transition()` 或 `tryTransition()` 落定到 `LifecycleState::Faulted`（含直接 `fault()`、`tryTransition(Fault)` 或抛出异常的 `stop()`），则记录 `self_faulted`），既消除与外部并发停机的 AB-BA 死锁，又保证任意步进内故障均令 `step()` 返回 `false` 且不累加 `tick_count_`。`step()` 捕获 `std::exception` 与非标准异常（挂载 `Logger*` 时以 `LogLevel::level::ERROR` 记录日志并触发 `fault()`），并将单调时钟测得的纳秒耗时写入独立缓存行的松弛原子统计字段（`tick_count_`、`last_tick_ns_` 与 `details::updateAtomicMax(max_tick_ns_, ...)`）。

#### 共享路径校验与按需启用的配置、日志和本地控制服务

节点名称与 `resolveName(path)` 复用 `comm::layout::validateTopicPath()`（[comm/layout.hpp](../../include/miniawarch/comm/layout.hpp)），使话题、本地服务与节点遵守同一套层级路径规则（`resolveName("state")` 解析为 `"<node_name>/state"`，`resolveName("/sensors/imu")` 解析为 `"sensors/imu"`）。

其余运行时设施均按需启用：

- **`YAMLConfig`**：通过 `NodeOption::config` 以 `std::optional<utils::YAMLConfig>` 持有；`hasConfig()`、`tryGetConfig()` 与 `getConfig()` 提供零额外开销的只读访问。
- **`Logger*`**：存于无锁 `std::atomic<utils::Logger*>`（默认 `nullptr`）；`Node::log()` 以 `memory_order_acquire` 读取指针并直接转发给 `Logger::log(lvl, getName(), msg, loc)`，完整保留全局级别阈值与按标签级别覆盖。
- **`LifecycleService`**：仅当 `NodeOption::enable_lifecycle_service == true` 时在 `"<node_name>/lifecycle"`（或 `NodeOption::lifecycle_service_name`）上绑定本地 `comm::ipc::ServiceServer<LifecycleService>`。调用方可将 `getLifecycleServiceWaitFD()` 注册到单个 `WaitSet` 槽位，并通过 `processLifecycleService()` 非阻塞分发待处理请求。

### 设计思考（三）：面向当前实现演进的 `core/executor.hpp` 执行器设计

结合设计思考（零）的内核调度规律，以及 [osal/thread.hpp](../../include/miniawarch/osal/thread.hpp)、[osal/time.hpp](../../include/miniawarch/osal/time.hpp)、[osal/event.hpp](../../include/miniawarch/osal/event.hpp)、[comm/ipc/service.hpp](../../include/miniawarch/comm/ipc/service.hpp)、[core/lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) 与 [core/node.hpp](../../include/miniawarch/core/node.hpp)，[core/executor.hpp](../../include/miniawarch/core/executor.hpp) 围绕四个具体工程问题实现：

1. **为什么 `Executor` 直接以 `Node*` 为调度单元，并与 `RTNode` 清晰分工？**

   - **现状依据**：[core/node.hpp](../../include/miniawarch/core/node.hpp) 已确定浅层封装边界：每个 `Node` 子类直接持有 `Publisher`、`Subscriber`、`Blackboard`、`Synchronizer` 与 `ServiceServer`，并对外暴露统一的 `bool step(const osal::TickInfo&) noexcept`、`isSelfDriven()` 与 `getLifecycleServiceWaitFD()` / `processLifecycleService()`。同时，[osal/thread.hpp](../../include/miniawarch/osal/thread.hpp) 已完整实现 `Thread`、`ThreadOption`（`Other`/`Batch`/`Idle`/`FIFO`/`RR`、`SCHED_RESET_ON_FORK`、`CPUSet`、有界线程内存、`prefault_bytes`、零堆启动握手）和 `lockProcessMemory()`。
   - **设计方案**：`Executor` 直接编排 `Node*`、显式 `Event`/fd 触发器以及冷路径维护任务。当节点为被动节点（`isSelfDriven() == false`）时，由所属执行组线程按周期或事件触发 `node.step(info)`；当节点为自驱动节点（`isSelfDriven() == true`，例如 `RTNode`）时，`Executor` 仅将其纳入两阶段生命周期协调、`LifecycleService` 转发与故障巡检，不在执行器线程上重复步进。

2. **如何用单一 `Executor` 同时适配单核开发板与多核实时隔离拓扑？**

   - **现场问题**：在 LicheeRV Nano 这类单核开发板上，额外开多条工作线程只会增加上下文切换与线程内存占用；而在 4 核或 6 核 Jetson / RK3588 上，1 kHz 执行器控制（`SCHED_FIFO 70`）、500 Hz IMU 滤波（`SCHED_FIFO 60`）、30 Hz 感知前端（`SCHED_OTHER`）与含系统调用的维护任务必须运行在独立调度属性和亲和性的线程上，才能避免跨优先级干扰。
   - **设计方案**：借鉴 `Blackboard::create()` 的创建期冻结思路，`Executor` 将注册与运行严格分开：
     - **冷路径配置阶段**（`spin()` / `start()` 之前）：通过 `addGroup(ExecGroupOption)` 创建命名执行组（上限 `kMaxGroups = 64`，绑定一份 `osal::ThreadOption`、`WaitStrategy`、`FaultPolicy` 与可选 `spin_tail`）；通过 `addNode(Node&, NodeExecOption)` 借用外部节点，或通过 `addNode(Node::Ptr, NodeExecOption)` 移交节点所有权（在全部工作线程回收与逆序 `shutdown()` 完毕后再按逆序析构）；通过 `addEventTrigger(group_id, osal::Event&, Node&)` 绑定事件触发（派发前自动调用 `tryWait()` 排空计数）或通过 `addFDTrigger(group_id, fd, mask, Node&)` 绑定原始 Linux 文件描述符（读写由节点在 `tick()` 内自行处理）；通过 `addMaintenance(period, callback)` 注册非实时维护回调（如 `Subscriber::tryReconnect()`、`Publisher::cleanupDeadSubscribers()`、旧 `session_t` 回收）。任何空指针、重复节点、非法周期、无效组编号、容量超限或运行期篡改均立即抛出 `std::invalid_argument`、`std::length_error` 或 `std::logic_error`。
     - **运行期冻结存储**：启动后将各执行组的节点表、相位网格与触发映射冻结为定长连续数组，工作热路径全程零堆内存分配、零互斥锁。
     - **0 额外线程模式与多组模式统一**：当所有节点留在默认组且调用 `executor.spin()` 时，直接在当前调用线程（如主线程）运行等待派发循环，零额外线程；当创建了多个 `ExecGroup` 或启用非实时维护通道时，每组由独立的 `osal::Thread` 驱动（通过启动握手保证调度策略、亲和性与预触页全部生效后再放行节点进入 `Running`）。

3. **周期驱动与事件/fd 驱动如何共用一套零丢唤醒、低抖动的等待主线？**

   - **现场问题**：高频单频控制循环追求最低 `clock_nanosleep(TIMER_ABSTIME)` 唤醒抖动；多频率混合组或需要监听 CAN/UART 套接字、`Event` 及 `LifecycleService` 描述符的组，则必须在一个阻塞点上同时等待“最近一个到期周期”和“任意就绪描述符”，且在收到 `SIGINT`/`SIGTERM` 时立刻唤醒，避免等待长周期（如 1 Hz 节点等满 1 秒）才退出。
   - **设计方案**：每个执行组内置一条异步信号安全的 `osal::Event stop_event_` 与一块定长 `osal::WaitSet`（单组上限由模板或固定配置决定，默认 `32` 槽），并按组内任务形态自动选择等待引擎：
     - **纯单频硬实时快速路径（`WaitStrategy::PeriodicTimer`）**：当执行组配置为 `WaitStrategy::PeriodicTimer` 且仅挂载同频周期节点、无外部 fd 时，循环通过共享 `details::waitNextPeriodicTick()` 驱动与 `stop_event_` 复用在 `WaitSet<2>` 中的可中断 `CLOCK_MONOTONIC` `timerfd`（`TFD_TIMER_ABSTIME`），以 O(1) 超时跳过与可选极短末尾 `spin_tail` 补偿产出 `TickInfo`，即便面对长周期也能即时响应 `requestStop()`。
     - **统一混合等待路径（默认 `WaitStrategy::WaitSet`）**：将 `stop_event_` 与本组全部 `Event`/原始 fd（含维护组自动接入的节点 `getLifecycleServiceWaitFD()`）注册进 `WaitSet`。目标节点离开 `Running` 时经 `WaitSet::setFDEnabled()` O(1) 静音原始描述符触发器（防止水平触发 `ppoll` 忙等）；`Executor` 将原始描述符触发节点的 `transition_wakeup_` 绑定至 `group->stop_event`（停机时在 `transition_wakeup_mtx_` 保护下同步清零），使 `LifecycleService` 远程指令与 C++ 直接调用 `recover()` + `start()` 均能即时唤醒执行组并恢复触发。每轮先扫描组内所有周期节点取最早到期时刻 `earliest = min(next_wakeup_i)`，再调用 `wait_set.waitUntil(earliest)`（若无周期节点则调用 `wait_set.wait()`）：
       - `stop_event_` 就绪：立刻退出等待循环，零延迟响应停机；
       - 外部 fd / `LifecycleService` fd 就绪：按 `ReadyEvent::tag` O(1) 定位目标节点，若为 `LifecycleService` 则调用 `processLifecycleService()`，若为事件驱动节点则构造 `TickInfo`（填充 `actual_wakeup` 与 `dt`）并调用 `node.step(info)`；
       - 周期节点到期（`now >= next_wakeup_i`）：按与 `PeriodicTimer` 相同的绝对相位网格计算 `missed_ticks`（O(1) 跳过已错过节拍，无累积漂移），按固定注册序调用 `node.step(info)`。
     - **热路径观测**：每条执行组在独立 `alignas(64)` 缓存行上通过共享 `details::rt_loop_telemetry_t` 维护无锁原子统计 `ExecutorGroupStats`（`cycle_count`、`overrun_count`、`max_jitter_ns`、`max_cycle_ns` 与 `page_faults`）。每拍调用 `getrusage(RUSAGE_THREAD)` 采样通过 `ExecGroupOption::page_fault_sample_interval` 按需开启（默认 `0`，跳过每拍系统调用并仅在组停机时记录差值，若停机前刚重置且未再运行则保留归零结果）。
     - **实时维护隔离**：当单组 `WaitSet` 配置为 `SchedPolicy::FIFO` 或 `SchedPolicy::RR` 且存在维护任务、`LifecycleService` 或 `Supervised` 节点时，`canRunInlineLocked()` 自动切换至多通道模式，将非实时系统调用移出实时执行组。

4. **两阶段启停、非实时维护通道与故障策略如何保证真机安全收尾？**

   - **两阶段启停**：`start()` / `spin()` 启动时，**阶段一**按注册顺序调用所有受管节点的 `initialize()`（含 `RTNode`）；一旦任一节点初始化失败，立即按逆序对已初始化节点调用 `shutdown()` 并返回错误结果或抛出异常，确保不会带着半初始化拓扑进入运行态。全部节点进入 `Ready` 后，拉起各执行组与维护通道的 `osal::Thread`（等待零堆握手完成）；**阶段二**再按注册顺序对全部节点调用 `start()`，确保缓冲、共享内存与调度属性全部就位后，实时线程才首次观测到 `isRunning() == true`。
   - **非实时维护通道**：当任意受管节点启用了 `LifecycleService` 或用户注册了冷路径维护回调时，多组模式下由专用低优先级维护通道（默认 `SchedPolicy::Other`、可绑至 housekeeping 核）统一经 `WaitSet` 轮询全部节点的 `getLifecycleServiceWaitFD()` 并定频触发维护回调，把 `fcntl` / `shm_open` / `AF_UNIX` 套接字读写彻底隔离在实时控制核之外。
   - **异步信号安全停机与逆序关闭**：`requestStop() noexcept` 仅执行 `stop_requested_.store(true, memory_order_release)` 并遍历调用各执行组 `stop_event_.notify()`（保留 `errno`，可直接放入 `SIGINT`/`SIGTERM` 信号处理函数）。各工作线程醒来后跳出循环并由 `stop()` 逐一 `join()`；全部线程退出后再按**注册逆序**依次调用每个受管节点的 `stop()` 与 `shutdown()`，保证下游执行器先停输出、上游采集与通信后释放。
   - **显式故障策略（`FaultPolicy`）**：`Node::step()` 捕获异常后会先落安全态（`enterSafeState()` → `onError()`）并置位 `Faulted`。执行组检测到 `node.isFaulted()`（或维护通道巡检发现自驱动 `Supervised` 节点进入 `Faulted`，经每节点原子标志 `fault_handled` 去重确保每次进入故障仅触发一次策略）时，按组策略执行：
     - `FaultPolicy::Isolate`（默认）：后续节拍跳过该故障节点，组内其余健康节点继续运行，外部经 `LifecycleService` 执行 `Recover` 与 `Start` 后自动恢复派发；
     - `FaultPolicy::StopGroup`：置位该执行组 `group_stopped` 标志并唤醒其 `stop_event` 停止本组派发，其余执行组保持运行，最终由 `Executor::stop()` 统一逆序关闭全部节点；
     - `FaultPolicy::ShutdownAll`：触发 `requestStop()`，经有序停机流程安全停止并关闭整个执行器。

#### 典型多核 ARM64 `PREEMPT_RT` 优先级与执行组规划参考

结合设计思考（零）的内核调度类与单调速率原则，在 4 核 ARM64 `PREEMPT_RT` 开发板上通过 `Executor` 编排执行组、经由 `osal::ThreadOption` 向内核配置单线程参数时，可参考下表分配（具体核号与优先级由下游应用按板卡核数与负载实测微调）：

| 角色 / 执行组 | 承载组件 | 建议 `SchedPolicy` | 建议优先级 / `nice` | 绑核与内存建议 |
| --- | --- | --- | --- | --- |
| 系统看门狗 / 急停中断线程 | 系统或高危 `RTNode` | `SchedPolicy::FIFO` | `85–95` | 避免与重计算同核 |
| 关键传感器硬中断线程（SPI / IMU `irq/*`） | 内核线程（部署层配置） | `SCHED_FIFO` | `75–80` | 与对应采集组同核或共享 L2 缓存核 |
| 1 kHz 执行器闭环控制 | 自驱动 `RTNode` 或独立 `ExecGroup` | `SchedPolicy::FIFO` | `70` | 绑定隔离核（配合 `isolcpus`），进程启用 `lockProcessMemory()` + 预触页 |
| 500–800 Hz IMU 采集与状态估计 | 独立 `ExecGroup`（`PeriodicTimer`） | `SchedPolicy::FIFO` | `60` | 绑定实时核，与控制组按单调速率分层 |
| 30–60 Hz 视觉感知 / 多路同步前端 | 独立 `ExecGroup`（`WaitSet`） | `SchedPolicy::Other` 或 `RR` | `nice -5` 或 `RR 20` | 分配至非实时大核群，节点直接持有 `Subscriber` / `SEAMSynchronizer` 零拷贝读帧 |
| 维护通道 / `Logger` 异步线程 / `zenoh-pico` 桥接 | `Executor` 维护通道 + 后台线程 | `SchedPolicy::Other` 或 `Batch` | `nice +5` | 绑定 housekeeping 核（如 CPU 0），限制线程内存（`256–512 KiB`），承接 `LifecycleService`、重连与磁盘/网络 I/O |

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01`、`R-RT-04`、`R-RT-06`、`R-RT-07`、`R-RT-08`、`R-CORE-01`、`R-CORE-02`、`R-CORE-03`、`R-CORE-04`。

- **热路径（无锁、零堆内存分配、`noexcept`）**：
  - `Lifecycle`：`getName()`、`getSnapshot()`、`getState()`、`getTransState()`、`isRunning()`、`isTransitioning()`、`isInitialized()`、`isFaulted()`、`isFinished()`、`getEpoch()`、`getTransitionCount()`、`getErrorCount()`、`isValidTransition()` 与 `toString()`。
  - `Node`：所有转发的 `Lifecycle` 查询、`isSafeState()`、`isSelfDriven()`、正常运行不抛异常的 `step()`、`getStats()`、`resetStats()`、`hasConfig()`、`tryGetConfig()`、`getLogger()`、`setLogger()`、`log()`、`hasLifecycleService()`、`getLifecycleServiceWaitFD()`、`getLifecycleServiceName()` 与 `toString(LifecycleCommand)`。
  - `Executor`：`requestStop()`（异步信号安全）、`isRunning()`、`isStopRequested()`、`getGroupCount()`、`getNodeCount()`、`getGroupStats()`、`resetStats()` 以及启动后的工作线程等待与 `node.step(info)` 派发主循环。
  - `RTNode`：`isSelfDriven()`、`getPeriod()`、`getSpinTail()`、`getWorkerTID()`、`getRTStats()`、`resetRTStats()` 以及稳态 `timerfd` + `WaitSet<2>` 周期工作循环。
- **冷路径**：
  - `Lifecycle`：互斥锁串行保护的 `transition()`、`tryTransition()`、`initialize()`、`start()`、`stop()`、`recover()`、`fault()`、`shutdown()`、`setCallbacks()` 与 `setTransitionObserver()`。当另一线程持有 `transition_mtx_` 时，`tryTransition()` 非阻塞返回 `TransitionStatus::Busy`。
  - `Node`：节点构造（`NodeOption`、可选 `ServiceServer` 绑定）、`resolveName()`、`getConfig()`、`processLifecycleService()` 与转发的生命周期切换接口。
  - `Executor`：`addGroup()`、`addNode()`、`addEventTrigger()`、`addFDTrigger()`、`addMaintenance()`、`start()`、`spin()`、`stop()` 与维护通道内的 `processLifecycleService()` 及用户维护回调（维护回调抛出未捕获异常时自动调用 `requestStop()` 触发有序安全停机）。
- **异常契约**：状态转移接口捕获回调异常并记录到 `TransitionResult`；`setCallbacks()` 与 `setTransitionObserver()` 在同实例重入时抛出 `std::logic_error`。`Node` 在非法节点名或路径时抛出 `std::invalid_argument`，未挂载配置调用 `getConfig()` 时抛出 `std::logic_error`，启用 `LifecycleService` 绑定失败时抛出 `std::system_error`。`Executor` 在非法组/周期/触发器/空指针或重复注册时抛出 `std::invalid_argument`，超出 `kMaxGroups` 或 `kMaxWaitEntries` 上限时抛出 `std::length_error`，运行期修改注册表或重复启动时抛出 `std::logic_error`，节点 `initialize()` / `start()` 失败时带回滚抛出 `std::runtime_error`，内核线程与调度配置失败时透传 `osal::Thread` 的 `std::system_error`。

## 使用场景

| 场景 | 前置配置 | 触发动作 | 预期行为 |
| --- | --- | --- | --- |
| 多节点同步拉起 | 各节点构造于 `Constructed`，资源初始化放入 `onInit()`，输出放行放入 `onStart()`。 | 编排器或 `Executor` 先对全部节点调用 `initialize()` 确认均进入 `Ready`，再统一调用 `start()`。 | 所有缓冲与外设在任一循环观测到 `isRunning() == true` 之前完成就绪。 |
| 外设半初始化失败 | 设备打开在 `onInit()` 或 `onAfterInit()` 中返回 `false` 或抛出异常。 | 进程退出流程或 `Executor` 启动回滚调用 `shutdown()`。 | 节点以 `initialized == false` 进入 `Faulted`，顺序执行 `enterSafeState()` 与 `onError(Constructed)`；随后 `shutdown()` 跳过 `onShutdown()` 直接收敛到 `Finished`。 |
| 运行期故障与安全帧输出 | 直接持有 `Publisher<MotorState>` 的执行器节点在 `step()` 执行 `tick()` 期间抛出异常。 | `step()` 捕获异常并调用 `fault()`，`Executor` 按 `FaultPolicy` 处置。 | `isRunning()` 立即变为 `false`，`enterSafeState()` 发布零力矩安全帧并置位 `isSafeState() == true`，`onError(Running)` 执行完毕，`step()` 返回 `false`。 |
| 跨进程监控器控制 | 工作节点开启 `NodeOption::enable_lifecycle_service = true` 并将 `getLifecycleServiceWaitFD()` 接入 `WaitSet` 或 `Executor` 维护通道。 | 外部监控进程通过 `ServiceClient<LifecycleService>` 发送 `Initialize`、`Start`、`Fault`、`Shutdown`。 | 每次请求在非实时线程上驱动对应状态切换，并返回落定后的 `LifecycleSnapshot`、`TransitionStatus` 与 `isSafeState()`。 |
| 多核实时隔离与单核单线程部署（`Executor`） | 多核板卡配置 `FIFO 70` 控制组 + `Other` 感知组 + CPU 0 维护通道；单核板卡零额外组直接调用 `executor.spin()` 复用 `WaitSet` 监听 CAN fd 与 50 Hz 周期节点。 | 正常周期运行并接收 `SIGINT` 调用 `requestStop()`。 | 多核控制组热路径零缺页、无维护系统调用干扰；单核单线程零额外线程；收到停机信号后立即唤醒并逆序安全关闭全部节点。 |

## 接口与用法

### 已实现接口：`core/lifecycle.hpp`、`core/node.hpp`、`core/executor.hpp` 与 `core/rt_node.hpp`

头文件：[lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp)、[lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp)、[node.hpp](../../include/miniawarch/core/node.hpp)、[node_impl.hpp](../../include/miniawarch/impl/core/node_impl.hpp)、[executor.hpp](../../include/miniawarch/core/executor.hpp)、[executor_impl.hpp](../../include/miniawarch/impl/core/executor_impl.hpp)、[rt_node.hpp](../../include/miniawarch/core/rt_node.hpp) 与 [rt_node_impl.hpp](../../include/miniawarch/impl/core/rt_node_impl.hpp)（均通过 [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) 统一引入）。公共类型与函数声明于 `mar::core`，并一跳重导出至 `mar::`。

```cpp
#include <optional>
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/core/node.hpp"

struct DriveCmd {
    float torque { 0.0F };
};

class ActuatorNode final: public mar::Node {
public:
    explicit ActuatorNode(std::string_view name, mar::NodeOption opt = {}):
        mar::Node(name, std::move(opt))
    {}

protected:
    bool onInit() override
    {
        pub_.emplace(resolveName("cmd"));
        return true;
    }

    void tick(const mar::TickInfo&) override
    {
        (void)pub_->publish(DriveCmd { 1.5F });
    }

    void enterSafeState() override
    {
        if (pub_.has_value())
        {
            (void)pub_->publish(DriveCmd { 0.0F });
        }
    }

    void onShutdown() override
    {
        pub_.reset();
    }

private:
    std::optional<mar::Publisher<DriveCmd>> pub_ {};
};
```

### `core/executor.hpp` 接口摘要

核心类型均声明于 `mar::core` 并一跳重导出至 `mar::`：

- `enum class ExecMode : std::uint8_t { Periodic, EventDriven, Supervised };`（`Supervised` 面向 `isSelfDriven() == true` 的 `RTNode` 及由外部线程驱动的节点）。
- `enum class WaitStrategy : std::uint8_t { WaitSet, PeriodicTimer };`
- `enum class FaultPolicy : std::uint8_t { Isolate, StopGroup, ShutdownAll };`
- `constexpr std::string_view toString(ExecMode / WaitStrategy / FaultPolicy) noexcept;`
- `struct ExecGroupOption`：`std::string name`、`osal::ThreadOption thread_option`、`WaitStrategy wait_strategy`、`FaultPolicy fault_policy`、`osal::Duration spin_tail`（可选末尾短自旋补偿，默认 `0`，须严格小于同组周期节点的周期）、`std::uint64_t page_fault_sample_interval { 0ULL }`（`0` 跳过每拍 `getrusage(RUSAGE_THREAD)`）。
- `struct NodeExecOption`：`std::size_t group_id { 0 }`、`ExecMode mode { ExecMode::Periodic }`、`osal::Duration period {}`、`int priority_order { 0 }`（同组同拍内的确定性派发顺序）。
- `struct ExecutorOption`：`ExecGroupOption default_group`、`osal::ThreadOption maintenance_thread_option`、`osal::Duration maintenance_poll_period { 50 ms }`、`std::size_t lifecycle_service_batch { 8 }`。
- `struct ExecutorGroupStats`：`std::uint64_t cycle_count`、`std::uint64_t overrun_count`、`std::int64_t max_jitter_ns`、`std::int64_t max_cycle_ns`、`osal::PageFaultStats page_faults`。
- `class Executor`（`using Ptr = std::unique_ptr<Executor>;`，`kMaxGroups = 64`，`kMaxWaitEntries = 32`，不可拷贝、不可移动，析构自动停机回收线程并逆序析构持有节点）：
  - 注册（冷路径，运行前冻结）：`addGroup(ExecGroupOption)`、`addNode(Node&, NodeExecOption)`、`addNode(Node::Ptr, NodeExecOption)`、`addEventTrigger(std::size_t group_id, osal::Event&, Node&)`、`addFDTrigger(std::size_t group_id, int fd, osal::EventMask, Node&)`、`addMaintenance(osal::Duration period, MaintenanceCallback)`。
  - 生命周期与调度：`spin()`（单组时在调用线程内联零额外线程运行，多组时阻塞运行至停机）、`start()`（非阻塞拉起全部执行组线程并经启动门控同步）、`requestStop() noexcept`（异步信号安全）、`stop() noexcept`（幂等；等待退出并逆序停机，从所属工作或内联线程调用时不触发自回收死锁）。
  - 观测：`isRunning() const noexcept`、`isStopRequested() const noexcept`、`getGroupCount() const noexcept`、`getNodeCount() const noexcept`、`getGroupStats(std::size_t group_id = 0) const noexcept`、`resetStats() noexcept`。

```cpp
#include <memory>
#include "miniawarch/core/executor.hpp"

mar::Executor exec;

mar::ExecGroupOption ctrl_group {};
ctrl_group.name = "rt_ctrl";
ctrl_group.wait_strategy = mar::WaitStrategy::PeriodicTimer;
ctrl_group.fault_policy = mar::FaultPolicy::ShutdownAll;
ctrl_group.thread_option.name = "rt_ctrl";
ctrl_group.thread_option.policy = mar::SchedPolicy::FIFO;
ctrl_group.thread_option.priority = 70;
ctrl_group.thread_option.affinity = mar::CPUSet::single(2);
ctrl_group.thread_option.prefault_bytes = 64U * 1024U;
const std::size_t rt_gid = exec.addGroup(ctrl_group);

exec.addNode(
    std::make_unique<ActuatorNode>("arm/actuator"),
    mar::NodeExecOption {
        .group_id = rt_gid,
        .mode = mar::ExecMode::Periodic,
        .period = mar::Duration::fromFrequency(1000.0),
    }
);

exec.addMaintenance(mar::Duration::fromMilliseconds(200), [&]() {
    // 非实时维护通道：执行 tryReconnect() 或 cleanupDeadSubscribers()
});

// 信号处理函数中可直接调用 exec.requestStop()
exec.spin();
```

### `core/rt_node.hpp` 接口摘要

- `struct RTNodeOption`：`NodeOption node_option`、`osal::Duration period { 10 ms }`、`osal::Duration spin_tail {}`、`osal::ThreadOption thread_option`、`std::uint64_t page_fault_sample_interval { 0ULL }`。
- `struct RTNodeStats`：`std::uint64_t cycle_count`、`std::uint64_t overrun_count`、`std::int64_t max_jitter_ns`、`std::int64_t max_cycle_ns`、`osal::PageFaultStats page_faults`。
- `class RTNode : public Node`（`using Ptr = std::unique_ptr<RTNode>;`，不可拷贝、不可移动，`isSelfDriven() == true`）：
  - `onBeforeInit()` 在用户 `onInit()` 执行之前经 `details::scoped_timer_fd_t` 创建 `CLOCK_MONOTONIC` `timerfd` 并拉起独立 `osal::Thread` 进入空闲 `wake_event_` 等待门控；若 `onInit()` 或 `onAfterInit()` 返回 `false` 或抛出异常，则由 `onInitRollback()` 停机并回收工作线程。
  - `onAfterTransition()` 在进入 `Running` 时置位 `run_enabled_` 并唤醒 `wake_event_`；`onBeforeStop()` 与 `onBeforeError()` 立即暂停并唤醒工作线程；`onBeforeShutdown()` 与 `onAfterShutdown()` 在外部调用路径退出并回收工作线程，而在 `tick()` 内自调用 `shutdown()` 时将关闭 `timer_fd_` 与清零 `worker_tid_` 推迟到 `runWorkerLoop()` 退出前执行。
  - 工作循环与 `Executor` 共用 `details::waitNextPeriodicTick()` 与 `details::rt_loop_telemetry_t`（`run_enabled_` 仅由生命周期钩子与 `stopWorkerThread()` 修改，防止高频 `stop()` -> `start()` 丢失启动唤醒）。重写 `tick()` 或虚钩子的派生类必须在派生类析构前显式调用 `stop()` 或 `shutdown()`；未派生的回调驱动 `RTNode` 可在 `~RTNode()` 中无回调安全停机并回收工作线程。

## 实现与内存布局

### `Lifecycle` 状态转移图

```mermaid
stateDiagram-v2
    [*] --> Constructed
    Constructed --> Ready : "Initialize [on_init 返回 true]"
    Constructed --> Faulted : "Initialize [失败或抛出] / Fault"
    Constructed --> Finished : "Shutdown [跳过 on_shutdown]"

    Ready --> Running : "Start [on_start 返回 true]"
    Ready --> Ready : "Start [on_start 返回 false -> Rejected]"
    Ready --> Faulted : "Start [抛出异常] / Fault"
    Ready --> Finished : "Shutdown [执行 on_shutdown]"

    Running --> Ready : "Stop [执行 on_stop]"
    Running --> Faulted : "Stop [抛出异常] / Fault"
    Running --> Finished : "Shutdown [先 on_stop 再 on_shutdown]"

    Faulted --> Ready : "Recover [已初始化且返回 true]"
    Faulted --> Constructed : "Recover [未初始化且返回 true]"
    Faulted --> Faulted : "Recover [失败或抛出]"
    Faulted --> Finished : "Shutdown [仅已初始化时执行 on_shutdown]"
```

### 64 位 `packed_state_` 位域布局

| 比特位 | 位宽 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..3` | 4 位 | `state` | `LifecycleState`（`0..4`），掩码 `0x0F`。 |
| `4..7` | 4 位 | `trans_state` | `LifecycleTransition`（`0..6`），左移 `4` 位，掩码 `0x0F`。 |
| `8` | 1 位 | `initialized` | 位标志 `1ULL << 8U`，`on_init` 成功后置位，`Finished` 时清零。 |
| `9..15` | 7 位 | 保留位 | 全零填充；初始打包值 `(Constructed, None, false, 0)` 恒为 `0ULL`。 |
| `16..63` | 48 位 | `epoch` | 单调发布代次，每次调用 `publishStateLocked()` 时递增。 |

### 16 字节 `LifecycleSnapshot` POD 布局

通过 `static_assert` 锁定 `sizeof == 16`、`alignof == 8`、`std::is_trivially_copyable_v` 与 `std::is_standard_layout_v`（满足 `RawPODMessageCpt`，可直接经共享内存或 IPC 传输）：

| 字节偏移 | 大小 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0` | 1 B | `state` | 当前主状态 `LifecycleState`。 |
| `1` | 1 B | `trans_state` | 当前执行中的 `LifecycleTransition`，稳态为 `None`。 |
| `2` | 1 B | `initialized` | 初始化门控标志（要求 `sizeof(bool) == 1`）。 |
| `3..7` | 5 B | `reserved[5]` | 显式清零的线格式填充字节。 |
| `8..15` | 8 B | `epoch` | 解包后的 48 位发布代次。 |

### `Lifecycle` 与 `Node` 缓存行隔离布局

| 所属类型 | 缓存行 | 成员 | 访问特征 |
| --- | --- | --- | --- |
| `Lifecycle` | 热路径缓存行（`alignas(64)`） | `packed_state_`、`transition_count_`、`error_count_` | 实时线程无等待 `memory_order_acquire` 读取；状态切换时以 `memory_order_release` 发布。 |
| `Lifecycle` | 冷路径缓存行（`alignas(64)`） | `transition_mtx_`、`name_`、`callbacks_` | 互斥锁保护下的冷路径状态切换与回调表维护。 |
| `Node` | 静默期缓存行（`alignas(64)`） | `step_gate_` | 无锁在途 `step()` 门控（最高位 `kStepDrainBit`，低 63 位记录在途 `step()` 计数），通过 `seq_cst` 屏障与 `Lifecycle::packed_state_` 配对。 |
| `Node` | 热路径缓存行（`alignas(64)`） | `tick_count_`、`last_tick_ns_`、`max_tick_ns_`、`logger_` | `step()` 松弛原子耗时更新与无锁 `acquire`/`release` 日志指针读写，与后续 `Lifecycle` 物理隔离。 |
| `Node` | 冷路径成员 | `lifecycle_`（内部自带 64 字节对齐）、`config_`、`user_callbacks_`、`user_tick_`、`lifecycle_service_` | 生命周期管理、不可变启动配置、用户回调表及可选本地进程间控制服务端。 |

### `LifecycleService` POD 线缆布局

通过 `static_assert` 锁定 `ServicePayloadCpt` 与 `ServiceSpecCpt` 契约（`kName = "lifecycle"`）：

- **`LifecycleServiceRequest`**（`sizeof == 8`，`alignof == 1`）：

| 字节偏移 | 大小 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0` | 1 B | `command` | `LifecycleCommand`（`GetState = 0`、`Initialize = 1`、`Start = 2`、`Stop = 3`、`Recover = 4`、`Fault = 5`、`Shutdown = 6`）。 |
| `1..7` | 7 B | `reserved[7]` | 显式清零的线格式填充字节。 |

- **`LifecycleServiceResponse`**（`sizeof == 24`，`alignof == 8`）：

| 字节偏移 | 大小 | 字段 | 说明 |
| --- | --- | --- | --- |
| `0..15` | 16 B | `snapshot` | 命令执行完毕后落定的 `LifecycleSnapshot`。 |
| `16` | 1 B | `status` | `TransitionStatus`（`GetState` 返回 `Succeeded`）。 |
| `17` | 1 B | `safe_state` | `Node::isSafeState()` 当前返回的布尔值。 |
| `18..23` | 6 B | `reserved[6]` | 显式清零的线格式填充字节。 |

### `Executor` 内部结构与启停时序

每个执行组在启动冻结后由地址稳定的 `exec_group_state_t` 承载，并通过无锁指针表 `std::array<std::atomic<exec_group_state_t*>, kMaxGroups> group_ptrs_` 提供信号安全与并发统计索引：

- **热路径统计缓存行（`alignas(64)`）**：`cycle_count`、`overrun_count`、`max_jitter_ns`、`max_cycle_ns`、`minor_faults`、`major_faults`、`stats_reset_epoch` 与 `group_stopped`（全部为无锁原子字段，与 `option`、`stop_event` 与 `wait_set` 物理隔离）。
- **冻结调度表**：按 `priority_order` 与注册序预排好的 `exec_node_slot_t` 数组（指向含每节点原子 `fault_handled` 的 `managed_node_t`），以及固定容量 `osal::WaitSet<kMaxWaitEntries>` 与 `tag -> 触发器 / 控制服务节点` 直接下标映射表（`tag 0` 保留给组内 `stop_event`），热路径查找复杂度为 O(1) 且零动态分配。
- **无竞争停机协调**：`start()` 在持有 `control_mtx_` 期间登记全部已启动线程内核 TID 至 `owned_tids_`；`stop()` 在持有 `control_mtx_` 期间将 `worker_threads_` 与 `maintenance_thread_` 移入局部变量再解锁回收，消除并发 `stop()` 对线程容器的竞态并保留基于 `owned_tids_` 的自回收防护。

两阶段启动与异步信号安全逆序停机时序如下：

```mermaid
sequenceDiagram
    participant Caller as 调用线程 / 信号处理函数
    participant Exec as Executor
    participant Nodes as 受管节点 (0..N-1)
    participant Lanes as 执行组线程 (osal::Thread)
    participant Maint as 非实时维护通道

    Caller->>Exec: start() / spin()
    Exec->>Nodes: 阶段一：按 0..N-1 顺序调用 initialize()
    Note over Exec,Nodes: 任一失败即按逆序 shutdown() 已初始化节点并返回错误
    Exec->>Lanes: 拉起各组 osal::Thread (零堆握手完成策略/绑核/预触页)
    Exec->>Maint: 拉起维护通道并注册节点 LifecycleService fd
    Exec->>Nodes: 阶段二：按 0..N-1 顺序调用 start()
    Note over Lanes: 线程首次观测到 isRunning() == true，进入零堆周期/事件派发

    Caller-->>Exec: requestStop() [异步信号安全: atomic + Event::notify]
    Exec-->>Lanes: stop_event_.notify() 立即唤醒所有 WaitSet
    Exec-->>Maint: stop_event_.notify() 唤醒维护通道
    Exec->>Lanes: join() 回收全部执行组线程
    Exec->>Maint: join() 回收维护通道线程
    Exec->>Nodes: 按 N-1..0 逆序调用 stop() 再调用 shutdown()
```

## 验证方案

由 [test_lifecycle.cpp](../../test/test_lifecycle.cpp)、[test_node.cpp](../../test/test_node.cpp)、[test_executor.cpp](../../test/test_executor.cpp)、[test_rt_node.cpp](../../test/test_rt_node.cpp)、[test_namespace_facade.cpp](../../test/test_namespace_facade.cpp) 与 [bench_m2_sanitizer.cpp](../../benchmark/src/bench_m2_sanitizer.cpp) 覆盖：

- **`Lifecycle`（`test_lifecycle.cpp`）**：编译期 `static_assert` 校验 `LifecycleSnapshot` 尺寸、对齐、偏移及 `RawPODMessageCpt` 兼容性，`Lifecycle` 不可复制/不可移动、析构与热路径读接口 `noexcept`，`constexpr isValidTransition()` 与 `toString()` 完备性，正常主流程、受 `initialized` 门控的 `Shutdown` 与 `Recover`、回调拒绝与异常捕获（`rethrowIfException()`）、状态转移观察者顺序、零堆分配同实例重入守卫（`ReentrantCall` 与 `std::logic_error`）、跨实例嵌套切换、析构零回调、`tryTransition()` 锁竞争 `Busy` 返回及多线程并发快照读取。
- **`Node`（`test_node.cpp`）**：编译期校验 `Node` 类型特征、无锁原子变量、`LifecycleServiceRequest` / `LifecycleServiceResponse` 线缆布局与 `noexcept` 查询；层级节点名校验与 `resolveName()`；子类与回调驱动生命周期；`onInit()` 与 `onAfterInit()` 失败门控；`enterSafeState()` 顺序与异常透传至 `error_exception`；析构零回调；`step()` 门控、`NodeStats` 耗时统计、标准与非标准异常触发故障及 `tick()` 内主动 `stop()`；`YAMLConfig` 与 `Logger` 挂载（含按标签级别覆盖）；直接成员持有 `Publisher` / `Subscriber` 并在故障时经 `enterSafeState()` 发布零力矩安全帧；本地与多进程 `fork()` `LifecycleService` + `WaitSet` 控制（含重名绑定拒绝与未知命令报错）；以及多线程并发统计与快照读取，在 GCC Debug + `gcovr`、GCC Release、Clang Release、ASan + LSan + UBSan 与 TSan 下全部通过。
- **`Executor`（`test_executor.cpp`）**：编译期校验 `Executor` 不可复制/不可移动、`Executor::Ptr`、`Logger::Ptr`、`requestStop()` / `stop()` / 统计查询 `noexcept` 与 `toString()` 格式化；冷路径校验 `ExecutorOption`、`ExecGroupOption`、`NodeExecOption`、`kMaxGroups`、`kMaxWaitEntries`、`PeriodicTimer` 约束、`isSelfDriven()` 模式强校验及运行期篡改拒绝；两阶段启动顺序及 `onInit()`、`onStart()` 中途失败回滚；逆序 `stop()` / `shutdown()` 与回收线程后的逆序 `Node::Ptr` 析构；单线程零额外线程内联 `spin()`（多频率相位网格、`priority_order` 顺序、O(1) 超时跳过、`spin_tail`、内联 `PeriodicTimer` 与内联自调用 `stop()`）；合并计数 `Event`、信号量 `Event` 与原始 `pipe2()` fd 触发（含非运行态自动静音与恢复）；内联与独立维护通道 `LifecycleService` 及 `addMaintenance()`（含跨进程 `fork()` 控制与维护回调异常有序停机）；多执行组线程隔离（核对 `getTID()`、`CPUSet` 与线程名）及自驱动 `Supervised` 节点不重复步进巡检；三种故障策略（`Isolate` 含 `Recover` + `Start` 恢复、`StopGroup`、`ShutdownAll`）；2 秒周期阻塞期间 `requestStop()` 快速唤醒（保留 `errno`）与真实 POSIX `SIGUSR1` 信号投递；`ExecutorGroupStats`、`resetStats()`、多线程并发统计读取、并发 `stop()` 与工作线程自调用 `stop()`。
- **`RTNode`（`test_rt_node.cpp`）**：编译期校验（`isSelfDriven() == true`、不可拷贝/不可移动、`RTNode::Ptr`）、冷路径参数校验、完整工作线程生命周期（`initialize()`/`start()`/`stop()`/`fault()`/`recover()`/`shutdown()`）、`RTNodeStats` 与 `resetRTStats()`、10 秒长周期下 `stop()` 即时唤醒、回调驱动模式析构零回调、高频 `stop()`/`start()` 切换、`onInit()` 失败工作线程回滚、自关闭工作线程经 `shutdown()`、直接 `transition(Stop/Shutdown)` 与远程 `LifecycleService` `Shutdown` 即时回收，以及 `Executor` `ExecMode::Supervised` `FaultPolicy` 联动，在 GCC Debug、GCC Release、Clang 18 Release、ASan + LSan + UBSan 与 TSan 下全部通过。
