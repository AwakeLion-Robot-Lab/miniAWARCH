# 多通道消息同步器设计文档（`comm/base_synchronizer`）

[English](comm-synchronizer.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

- **时间差（Disparity）**：同步输出元组中各通道最大与最小时间戳之差 `t_max - t_min`。
- **触发通道（Pivot Channel）**：`LatestTimeSynchronizer` 中频率最高且未超时的通道，其新样本到达时触发组合输出。
- **零阶保持（Zero-Order Hold）**：高频触发通道到达新帧时，继续复用低频通道当前有效缓存样本的策略，复用时长受 `setMaxAge<I>()` 限制。
- **SEAM**：IEEE RTSS 2023 提出的有界时间差最优多通道同步算法，每帧最多参与一次配对且严格满足 `max_disparity`。
- **池槽位余量（Pool Headroom）**：在共享内存池中为健康发布端预留的槽位数，确保配对等待期间发布端始终拥有最新帧和下一次写入所需的槽位。

## 概览与问题背景

机器人应用经常需要把多路异步传感器拼成一组输入：双目相机、激光雷达与相机标定，或者 800 Hz IMU 搭配 30 Hz 视觉位姿。`miniawarch-comm` 以 [base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp) 为统一 CRTP 基类，提供两套零堆内存分配的 C++20 同步器：

- **`SEAMSynchronizer`**（[seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)）：在任意 `N >= 2` 路通道上严守纳秒级 `max_disparity` 上界，每帧最多配对一次。
- **`LatestTimeSynchronizer`**（[latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)）：在线估计各路到达频率，在触发通道静默时自动切换，并以有界零阶保持组合低频通道。

> [!TIP]
> **模块亮点**
>
> - 两类同步器全部使用定长内联存储，全程零堆内存分配，直接支持只允许移动的零拷贝 `ReadHandle`。
> - 故障隔离保护健康通道：SEAM 自动感知底层池深度预留写入余量（并对双槽池每轮主动释放），LatestTime 使用周期域超时与 `setMaxAge<I>()` 防止静默通道阻塞输出或持续复用过期位姿。
> - `TimestampTraits<MsgT>` 同时识别普通字段与 `flatc` 生成的只读访问函数（`timestamp_ns()`、`timestamp_us()`、`timestamp()`），内置标准消息可直接接入两类同步器。

## 设计思考

### 问题一：为什么一路相机停发会拖垮另一路健康相机的共享内存池？

设想双目相机接入 `SEAMSynchronizer` 的场景：左、右相机各自使用默认 8 槽 `RawPool`，把零拷贝 `ReadHandle` 直接送入默认每路容量 8 的 `SEAMSynchronizer`。

运行中如果右相机突然停发、左相机持续拍照，同步器为了等待右相机配对，会把左相机送来的句柄逐帧存入队列，攒满 8 帧后就把左相机共享内存池的 8 个槽位全部占满。结果健康的左相机随后的 **1,000 次 `tryLoan()` 全部失败**，而且同步器自己的 `getDroppedCount()` 仍显示 `0`，丢帧全部落在了正常运行的左相机发布端。

根因很明确：同步器占掉了发布端周转所需的最后两个槽位——1 个用于保留最新提交，1 个用于下一次 `tryLoan()` 写入。

**最终方案**：通过公共概念 `HasPoolSlotCountCpt` 让 `SEAMSynchronizer` 自动读取句柄的底层池深度（`getPoolSlotCount()`），将零拷贝单路缓存上限自动收紧到 `min(max_buffered, max(1, pool_slots - 2))`——8 槽池最多缓存 6 帧，始终为最新帧和下一次写入各留 1 个槽位。调用方还可以通过 `setMaxBuffered<I>()` 进一步压低上限、通过 `setMaxPendingSpan()` 限制等待跨度，以及在全停发时调用 `pruneStale(now)` 清理滞留样本。针对只有 2 个槽位的极限小池（跨轮余量为 0），`SEAMSynchronizer::trySync()` 在未配对返回前主动释放双槽池句柄，`LatestTimeSynchronizer::syncAll()` 在每轮批次结束时通过 `finishBatch()` 释放双槽池句柄，确保一路停发不会阻塞健康通道继续发布。

### 问题二：为什么频率域触发超时会在 0.2 毫秒抖动下彻底失效？

再看用 `LatestTimeSynchronizer` 把高频 IMU（触发通道）和低频视觉位姿融合送入控制环的场景。

早期版本（v3）把触发通道超时判定写在频率域上：$f_{\mathrm{estimated}} - 1 / \Delta t > k \cdot e$（默认 $k = 10$）。在实验里，高频通道仅仅在 `0 ms`、`1 ms`、`2.2 ms` 发送三帧后停发，0.2 毫秒的普通抖动就让估计频率成为 `850 Hz`、估计误差成为 `166.7 Hz`，不等式右侧 $k \cdot e = 1666.7\text{ Hz}$ 已经大于估计频率 `850 Hz`。此后无论等待多久，不等式永远无法成立，同步器再也不会切换触发通道，低频通道随后发来的 100 帧产生 **0 组同步输出**。

顺着这条路径继续排查，还挖出三处同类边界问题：
1. 最快通道只发送 1 帧就停发时，尚未算出频率估计，会长期占用触发资格。
2. 零抖动输入在误差估计收敛为 `0` 后，遇到极小抖动就被误判为频率突变并反复重置估计器。
3. 低频位姿通道开机发完 1 帧就停发，经过整整 1 秒仍会被零阶保持反复复用，生成第 1,000 组过期数据送进控制环。

**最终方案**：把触发通道超时判定放回更直观的周期域，默认按估计周期的 2 至 4 倍设定有界超时窗口（`min_late_period_factor`、`max_late_period_factor`），并配齐显式硬超时 `setPivotTimeout<I>()`（即使启动后只收到 1 帧也能按时切换）；为频率突变检测补充相对误差下限 `min_rate_error_ratio = 0.01`，消除零抖动流的误重置；同时增加样本年龄上限 `setMaxAge<I>()`、`getExpiredCount<I>()` 与全停发时的单调时间水印清理 `pruneExpired(now)`，阻止陈旧位姿继续流入控制环。

### 问题三：一套静态接口如何同时服务可复制样本与只移动零拷贝句柄？

同步器既要处理 40 字节可复制的 `Imu` 值，又要零拷贝处理只允许移动的 `MemPool::ReadHandle`，同时避免虚函数表开销。`BaseSynchronizer<Derived, MsgTs...>` 借助 C++20 CRTP 与 `requires` 约束：可复制消息组合同时开放 `trySync()`（返回 `std::optional<Tuple>`）和 `syncAll(callback)`；`LatestTimeSynchronizer` 遇到含只移动句柄的组合时，在编译期裁剪 `trySync()`，只暴露按常量引用回调访问的 `syncAll(const MsgTs&...)`，保证零拷贝安全读取。

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01`、`R-COMM-05` 以及同步器 P0/P1 验收条件。

- **热路径（无锁、零堆内存分配、`noexcept`）**：`push<I>()`、`trySync()`、`syncAll()`、`poll()`、`pollAndSync()`、`pruneStale()`、`pruneExpired()` 以及全部 `get*` 计数接口均无堆分配。
- **冷路径（出错即抛出异常）**：构造函数与 `setMaxDisparity()`、`setMaxPendingSpan()`、`setMaxBuffered<I>()`、`setRateConfig<I>()`、`setPivotTimeout<I>()`、`setMaxAge<I>()` 在参数非法时立即抛出 `std::invalid_argument`。
- **统一时钟基准**：同一同步器实例内所有通道及 `pruneStale(now)` / `pruneExpired(now)` 须使用一致的单调时间基准。

## 使用场景

### 场景 1：双目相机几何配对（`SEAMSynchronizer`）

- **作为** 编写双目立体匹配节点的视觉开发者
- **我希望** 左右 `ReadHandle` 图像在 2 毫秒误差内严格配对且每帧只用一次
- **以便** 运动物体不产生几何畸变，且单路相机断线不会耗尽另一路的内存池
- **已知** 两个 8 槽 `RawPool` 订阅端接入 `SEAMSynchronizer<8, ReadHandle, ReadHandle>(Duration::fromMilliseconds(2))`
- **当** 右相机停止发布
- **那么** 同步器最多缓存 6 个左相机句柄、暂停输出，左相机继续正常发布

### 场景 2：高频 IMU 与低频位姿控制融合（`LatestTimeSynchronizer`）

- **作为** 飞控或移动机器人控制工程师
- **我希望** 500 Hz IMU 搭配最新 30 Hz 视觉位姿驱动控制环，IMU 静默时自动切换，位姿超过 100 毫秒未更新则停止输出
- **以便** 控制环保持高频运行，同时拒绝过期位姿
- **已知** `LatestTimeSynchronizer<Imu, Pose>` 配置 `setPivotTimeout<0>(5 ms)` 与 `setMaxAge<1>(100 ms)`
- **当** 视觉位姿静默超过 100 毫秒
- **那么** `getExpiredCount<1>()` 递增，输出暂停直到收到新位姿

## 接口与用法

头文件：
- [base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp)
- [seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)
- [latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)

```cpp
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/osal/time.hpp"

using miniawarch::osal::Duration;
using namespace miniawarch::comm::ipc;

// 1. 有界时间差 SEAM 双路同步
SEAMSynchronizer<8, LeftSample, RightSample> seam(
    Duration::fromMilliseconds(2),
    Duration::fromMilliseconds(50)
);
seam.setMaxBuffered<0>(6);
seam.pollAndSync(left_sub, right_sub, [](const LeftSample& left, const RightSample& right) {
    (void)left;
    (void)right;
});

// 2. 按频率触发的 LatestTime 同步（带硬超时与样本年龄上限）
LatestTimeSynchronizer<ImuSample, PoseSample> latest;
latest.setPivotTimeout<0>(Duration::fromMilliseconds(5));
latest.setMaxAge<1>(Duration::fromMilliseconds(100));
latest.pollAndSync(imu_sub, pose_sub, [](const ImuSample& imu, const PoseSample& pose) {
    (void)imu;
    (void)pose;
});
```

## 实现细节

![miniAWARCH SEAM 与 Latest Time 多通道同步器原理总览](../assets/diagrams/comm-synchronizer-overview.zh_CN.svg)

### `BaseSynchronizer` 与 `TimestampTraits`

`BaseSynchronizer<Derived, MsgTs...>` 统一维护 `synced_count_`，提供显式时间戳和 `TimestampTraits` 自动提取重载的 `push<I>()`，在 `poll()` 中按通道下标升序逐路读取最多 `Derived::kMaxPollBatch` 条消息，提供精确无符号纳秒差值 `nonNegativeDiffNs()`，并定义 `SynchronizerLikeCpt` 与 `TrySyncSynchronizerLikeCpt`。`TimestampTraits<MsgT>` 自动识别公共字段、`flatc` 生成的只读访问函数（`timestamp_ns()`、`timestamp_us()`、`timestamp()`）、`MonotonicTimePoint`、`RealtimeTimePoint` 以及自定义特化，并做有符号/无符号整数安全边界裁剪。

### `SEAMSynchronizer` 内部结构与池余量规则

每个通道用定长 `std::array` 内联保存 `QueueCapacity` 个带时间戳的 `std::optional<MsgT>` 槽位。全部 `N` 路队列非空时，`trySync()` 计算各路队首 `(t_min, t_max)`：满足 `t_max - t_min <= max_disparity` 时一起弹出组成元组；超出上界时丢弃全部落后 `t_max` 超过 `max_disparity` 的队首。

- **池槽位预留**：深度为 8 的内存池最多缓存 6 个读取句柄（`pool_slots - 2`）。应用处理完配对元组后应尽快释放句柄；多订阅端共用内存池时可用 `setMaxBuffered<I>()` 进一步收紧上限。
- **双槽极限小池**：每轮把各路可用句柄送入 `push()` 后随即调用 `trySync()`，配对失败会立刻释放本轮未匹配的双槽池句柄。需要跨轮等待配对时，池深度至少设为 4。
- **等待跨度与统计**：`setMaxPendingSpan()` 限制等待时间，`pruneStale(now)` 按上次 `reset()` 以来最大时间戳清理停发滞留样本；`getDroppedCount<I>()` 统计队列溢出，`getDiscardedCount<I>()` 统计因时间或双槽限制移除的样本，`getOutOfOrderCount<I>()` 统计时间戳倒退。

### `LatestTimeSynchronizer` 内部结构与触发切换

`LatestTimeSynchronizer` 为每路保存一个 `std::optional<MsgT>` 与一个 `rate_state_t`。`RateConfig` 控制频率 EMA（`rate_ema_alpha`）、绝对误差 EMA（`error_ema_alpha`）、频率突变检测（`rate_step_change_margin_factor`、`min_rate_error_ratio`）、周期域超时倍数（`min_late_period_factor`、`max_late_period_factor`）、`pivot_timeout` 与 `max_age`。

- **触发选择**：每次 O(N) 扫描同时核对 `setPivotTimeout<I>()` 与 2 至 4 倍估计周期窗口，超出任一时限即取消触发资格；在满足条件的通道中选频率最高的一路，同频取编号较小者。
- **样本过期**：年龄超过 `setMaxAge<I>()` 时清除样本并递增 `getExpiredCount<I>()`；年龄恰好等于上限时仍有效。任一通道缺少有效样本即暂停输出。全部输入停发时调用 `pruneExpired(now)` 释放借用句柄。
- **双槽池释放**：每轮输入后调用 `syncAll()` 并以常量引用读取，`finishBatch()` 在返回前释放双槽池句柄；需要跨批次复用同一帧时池深度至少设为 4。

### 同步策略选型对照

| 对比项 | `SEAMSynchronizer`（SEAM） | `LatestTimeSynchronizer`（Latest Time） |
| --- | --- | --- |
| 时间一致性约束 | 每组输出严格保证各通道时间差 `t_max - t_min <= max_disparity`。 | 触发通道到达新帧时，以零阶保持组合低频通道当前有效缓存。 |
| 输出与停发表现 | 任一路停发即暂停输出，其他健康主题继续正常发布。 | 原触发通道超时后自动切换至其他合格通道；任一路样本过期即暂停输出直至恢复。 |
| 缓冲与复用 | 受 `QueueCapacity`、池余量（`pool_slots - 2`）、`setMaxBuffered<I>()` 与等待跨度约束，每帧最多配对一次。 | 每路保留最新 1 帧，在 `setMaxAge<I>()` 内复用；`syncAll()` 每批释放双槽句柄。 |
| 典型机器人场景 | 双目相机、RGB-D 对齐、雷达相机几何融合、VIO/SLAM 关键帧与多传感器标定。 | 高频 IMU/编码器搭配低频视觉位姿或规划指令的闭环控制、抗单路断线的异频状态估计、遥测汇总。 |

## 验证方案

由 [test_seam_synchronizer.cpp](../../test/test_seam_synchronizer.cpp) 与 [test_latest_time_synchronizer.cpp](../../test/test_latest_time_synchronizer.cpp) 覆盖：

- CRTP 概念、`noexcept` 传播、窄整型与自定义 `TimestampTraits`，以及只移动句柄的 `trySync()`/`syncAll()` 条件裁剪。
- 精确与有界 SEAM 同步、到达乱序裁剪、三路异频最优匹配、64 位极值时间戳、2/4/8 槽池单路停发保护以及 `pollAndSync()` 集成。
- LatestTime 多速率上采样、首帧后停发切换、抖动下的周期域切换、频率突变重置、`setMaxAge<I>()` 精确边界与 `pruneExpired()` 清理。
