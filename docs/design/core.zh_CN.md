# 核心运行时设计文档（`miniawarch-core`）

[English](core.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

- **`LifecycleState`**：贴合调度语义的五态主状态枚举（`Constructed`、`Ready`、`Running`、`Faulted`、`Finished`）。
- **`trans_state`（`LifecycleTransition`）**：与主状态正交的过渡动作字段；回调执行期间发布当前动作动词（`Initialize`、`Start`、`Stop`、`Recover`、`Fault`、`Shutdown`），稳态时为 `None`。
- **`LifecycleSnapshot`**：固定 16 字节、可平凡复制且标准布局的状态快照（`state`、`trans_state`、`initialized`、5 字节清零 `reserved`、48 位 `epoch`），满足 `RawPODMessageCpt`，适用于无等待热路径读取与跨进程传输。
- **发布代次 `epoch`**：打包在 64 位原子状态字中的 48 位单调递增计数，每次状态或 `trans_state` 变更时递增。
- **`initialized` 门控标志**：仅在 `on_init` 返回 `true` 后置位、并在 `Shutdown` 落定到 `Finished` 时清零的布尔位，决定 `Shutdown` 是否执行 `on_shutdown` 以及 `Recover` 恢复至 `Ready` 还是 `Constructed`。
- **侵入式重入守卫**：基于线程局部变量维护的侵入式单向链表（`details::lifecycle_reentry_guard_t`），零堆内存分配地拦截同实例重入调用。

## 概览与问题背景

`miniawarch-core` 在 `miniawarch-al`、`miniawarch-utils` 与 `miniawarch-comm-ipc` 之上组合构建结构化机器人运行时基础件，并纳入统一聚合门面头文件 [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)。公共符号声明于 `mar::core`，并一跳重导出至 `mar::`：

- **已实现**：[core/lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) 与 [impl/core/lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp) 提供确定性五态生命周期状态机 `Lifecycle`，供节点、执行器及独立外设驱动复用。
- **规划中（阶段二）**：`core/node.hpp`、`core/rt_node.hpp`、`core/executor.hpp`，以及启动时从 `YAMLConfig` 灌入初值的双原子缓冲无锁参数分发通道。

模块边界保持 `core/lifecycle.hpp` 的通用性：`Lifecycle` 负责状态转移校验、无撕裂热路径快照发布、初始化门控、回调异常捕获与同实例重入防护；具体硬件停机动作、执行器零力矩策略、通信探活（`isSessionOk()`、`tryReconnect()`）以及业务状态机留在下游节点与板级适配层。

## 设计思考

### 贴合调度语义的五态模型与正交 `trans_state`

实时节点在正式输出控制量之前存在两个不同阶段：对象刚构造但尚未分配运行期资源的 `Constructed`，以及内存池、共享内存句柄与外设均已备妥但输出静默的 `Ready`。系统启动时，编排器可先令全部节点经 `Initialize` 进入 `Ready`，确认全部就绪后再统一 `Start` 放行输出；运行期需要暂停或处置故障时，`Stop` 或 `Fault` 可立刻停用输出同时保留已分配资源。

通过与主状态正交的 `trans_state` 字段表示执行中的过渡动作，主状态枚举保持精简的 5 个值，同时向外部完整暴露正在执行的切换步骤：

- **`isRunning()` 要求同时处于稳态与运行态（`state == Running && trans_state == None`）**：执行 `Start` 期间保持 `(Ready, Start)`，仅在 `on_start` 返回 `true` 后才原子发布 `(Running, None)`，防止实时循环提前输出；执行 `Stop`、`Fault`、`Shutdown` 时先发布对应的 `trans_state`，使 `isRunning()` 在回调开始前即刻变为 `false`，让实时控制线程先停输出再执行清理钩子。
- **简洁的布尔与无返回值回调**：可能拒绝或失败的前向钩子（`on_init`、`on_start`、`on_recover`）返回 `bool`（`on_init` 与 `on_start` 缺省返回 `true`，`on_recover` 缺省返回 `false`），停止、关闭与错误处理钩子（`on_stop`、`on_shutdown`、`on_error(LifecycleState prev)`）返回 `void`。

### 单字 64 位 `packed_state_` 与缓存行物理隔离

高频控制循环（500 Hz 至 1 kHz）每周期读取 `isRunning()` 或 `getSnapshot()`，而冷路径状态切换（`initialize()`、`start()`、`stop()`、`fault()`、`shutdown()`）在互斥锁下串行执行。如果将 `state`、`trans_state`、`initialized` 与 `epoch` 分散在多个变量中，并发读取会观测到错位组合（例如新状态配旧 `epoch`）；如果与 `transition_mtx_` 紧邻排布，冷路径加锁会引发跨核缓存行伪共享。

`Lifecycle` 将 `(state, trans_state, initialized, epoch)` 打包为单个 64 位原子整数 `packed_state_`（通过 `static_assert(std::atomic<std::uint64_t>::is_always_lock_free)` 锁死无锁要求）。热路径原子字段（`packed_state_`、`transition_count_`、`error_count_`）独占一条 `alignas(64)` 缓存行，冷路径的 `transition_mtx_`、`name_` 与 `callbacks_` 位于另一条 `alignas(64)` 缓存行。所有状态发布采用 `memory_order_release`，所有热路径查询采用单次 `memory_order_acquire` 加载，全程无锁、零堆内存分配且绝无撕裂。

### 严格 `initialized` 门控与析构零回调

对半初始化的外设句柄或缓冲区执行清理逻辑极易引发崩溃。`Lifecycle` 仅在 `on_init` 返回 `true` 时将 `initialized` 置为 `true`：

- `on_init` 返回 `false` 或抛出异常时，状态机保持 `initialized = false` 进入 `Faulted`，并调用 `on_error(Constructed)`。
- 从 `Constructed` 或初始化失败后的 `Faulted` 调用 `shutdown()` 时，跳过 `on_shutdown` 直接落定到 `Finished`。
- 从 `Running` 调用 `shutdown()` 时，在 `isRunning()` 变为 `false` 后按顺序先执行 `on_stop`，再执行 `on_shutdown`。
- 从 `Faulted` 调用 `recover()` 且 `on_recover` 返回 `true` 时，若 `initialized == true` 恢复至 `Ready`，若 `initialized == false` 退回 `Constructed` 以支持重新执行 `initialize()`。
- 析构函数（`~Lifecycle() noexcept = default`）绝不自动调用任何用户回调，避免子类析构阶段的悬空捕获或虚函数分派风险。

### 零堆内存分配重入防护与异常捕获

若用户在回调或观察者内部再次调用同一 `Lifecycle` 实例的切换接口，直接加锁 `transition_mtx_` 会导致自死锁。`details::lifecycle_reentry_guard_t` 在每个线程维护一条以 `const void* owner` 为键的 `thread_local` 侵入式单向链表，帧对象直接位于当前调用帧内、零堆内存分配。在尝试加锁 `transition_mtx_` 之前：

- `transition()` 与 `tryTransition()` 发现同实例重入时立即返回 `TransitionStatus::ReentrantCall` 并保留当前快照不变。
- `setCallbacks()` 与 `setTransitionObserver()` 发现同实例重入时立即抛出 `std::logic_error`。
- 在实例 A 的回调中切换另一个实例 B 的状态正常放行，支持父子节点级联编排。

所有状态转移回调都在 `try/catch (...)` 保护内运行，抛出的异常被封存至 `TransitionResult::exception` 与 `TransitionResult::error_exception`（按需通过 `TransitionResult::rethrowIfException()` 重新抛出），确保状态机在回调异常时依然确定性收敛。

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01`、`R-RT-04`、`R-RT-08`、`R-CORE-01`。

- **热路径（无等待、零堆内存分配、`noexcept`）**：`getName()`、`getSnapshot()`、`getState()`、`getTransState()`、`isRunning()`、`isTransitioning()`、`isInitialized()`、`isFaulted()`、`isFinished()`、`getEpoch()`、`getTransitionCount()`、`getErrorCount()`、`isValidTransition()` 与 `toString()`。
- **冷路径（互斥锁串行保护）**：`transition()`、`tryTransition()`、`initialize()`、`start()`、`stop()`、`recover()`、`fault()`、`shutdown()`、`setCallbacks()` 与 `setTransitionObserver()`。当另一线程持有 `transition_mtx_` 时，`tryTransition()` 非阻塞返回 `TransitionStatus::Busy`。
- **异常契约**：状态转移接口捕获回调异常并记录到 `TransitionResult`；`setCallbacks()` 与 `setTransitionObserver()` 在同实例重入时抛出 `std::logic_error`。

## 使用场景

| 场景 | 前置配置 | 触发动作 | 预期行为 |
| --- | --- | --- | --- |
| 多节点同步拉起 | 各节点构造于 `Constructed`，资源初始化放入 `on_init`，输出放行放入 `on_start`。 | 编排器先对全部节点调用 `initialize()` 确认均进入 `Ready`，再统一调用 `start()`。 | 所有缓冲与外设在任一循环观测到 `isRunning() == true` 之前完成就绪。 |
| 外设半初始化失败 | 设备打开在 `on_init` 中返回 `false` 或抛出异常。 | 进程退出流程调用 `shutdown()`。 | 节点以 `initialized == false` 进入 `Faulted` 并触发 `on_error(Constructed)`；随后 `shutdown()` 跳过 `on_shutdown` 直接收敛到 `Finished`。 |
| 运行期故障停机与恢复 | 500 Hz 控制节点检测到链路断开或回调异常。 | 维护周期调用 `fault()`，硬件复位后调用 `recover()`。 | `isRunning()` 在 `on_error(Running)` 执行前即刻变为 `false`；`on_recover` 返回 `true` 后恢复至 `Ready`（`initialized == true`）。 |

## 接口与用法

头文件：[lifecycle.hpp](../../include/miniawarch/core/lifecycle.hpp) 与 [lifecycle_impl.hpp](../../include/miniawarch/impl/core/lifecycle_impl.hpp)（亦通过 [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) 统一引入）。公共类型与函数声明于 `mar::core`，并一跳重导出至 `mar::`。

```cpp
#include "miniawarch/core/lifecycle.hpp"

mar::Lifecycle::Callbacks cbs {};
cbs.on_init = []() { return true; };
cbs.on_start = []() { return true; };
cbs.on_stop = []() {};
cbs.on_shutdown = []() {};
cbs.on_error = [](mar::LifecycleState) {};
cbs.on_recover = []() { return true; };

mar::Lifecycle lc("controller", std::move(cbs));
if (!lc.initialize().ok() || !lc.start().ok())
{
    return 1;
}

// 高频实时循环：单次无等待 acquire 读取
if (const auto snap = lc.getSnapshot(); snap.isRunning())
{
    // 执行本周期控制计算
}

const auto stop_res = lc.shutdown();
stop_res.rethrowIfException();
```

## 实现与内存布局

### 状态转移图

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

### `Lifecycle` 缓存行隔离布局

| 缓存行 | 成员 | 访问特征 |
| --- | --- | --- |
| 热路径缓存行（`alignas(64)`） | `packed_state_`、`transition_count_`、`error_count_` | 实时线程无等待 `memory_order_acquire` 读取；状态切换时以 `memory_order_release` 发布。 |
| 冷路径缓存行（`alignas(64)`） | `transition_mtx_`、`name_`、`callbacks_` | 互斥锁保护下的冷路径状态切换与回调表维护。 |

## 验证方案

由 [test_lifecycle.cpp](../../test/test_lifecycle.cpp)、[test_namespace_facade.cpp](../../test/test_namespace_facade.cpp) 与 [bench_m2_sanitizer.cpp](../../benchmark/src/bench_m2_sanitizer.cpp) 覆盖：

- 编译期 `static_assert` 校验 `LifecycleSnapshot` 尺寸、对齐、偏移及 `RawPODMessageCpt` 兼容性，`Lifecycle` 不可复制/不可移动、析构与热路径读接口 `noexcept`，以及 `constexpr isValidTransition()` 与 `toString()` 完备性。
- 正常主流程（`Constructed -> Ready -> Running -> Ready -> Finished`）、缺省空回调行为，以及从每个非 `Finished` 状态调用 `Shutdown` 时的 `initialized` 门控验证（`Constructed` 与初始化失败的 `Faulted` 跳过 `on_shutdown`；`Running` 先 `on_stop` 再 `on_shutdown`）。
- `on_init` 失败/抛异常、`on_start` 拒绝（`Rejected`）与抛异常、`on_stop` 抛异常、主动 `fault()`、`on_error` 异常存入 `error_exception`、`Shutdown` 双异常捕获、`rethrowIfException()` 优先级，以及 `on_recover` 按 `initialized` 恢复至 `Ready` 或 `Constructed`。
- 状态转移观察者顺序、`setCallbacks()` 与 `setTransitionObserver()` 更新、同实例重入拦截（`ReentrantCall` 与 `std::logic_error`）、跨实例嵌套切换、析构零回调保证、非阻塞 `tryTransition()` 锁竞争返回 `Busy`，以及多线程并发快照读取压测，在 GCC Debug、Release、Clang Release 与 ASan + LSan + UBSan 下全部通过。
