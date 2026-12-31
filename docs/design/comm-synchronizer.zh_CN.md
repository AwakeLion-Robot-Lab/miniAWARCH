# 多通道与跨时钟域同步器设计文档（`comm/base_synchronizer`、`comm/ticsync`）

[English](comm-synchronizer.md) | 简体中文 | [设计文档总览](README.zh_CN.md)

## 术语表

- **时间差（Disparity）**：同步输出元组中各通道最大与最小时间戳之差 `t_max - t_min`。
- **枢轴通道（Pivot Channel）**：`LatestTimeSynchronizer` 中频率最高且未超时的通道，其新样本到达时触发组合输出。
- **零阶保持（Zero-Order Hold）**：高频枢轴通道到达新帧时，继续复用低频通道当前有效缓存样本的策略，复用时长受 `setMaxAge<I>()` 限制。
- **SEAM**：IEEE RTSS 2023 提出的有界时间差最优多通道同步算法，每帧最多参与一次配对且严格满足 `max_disparity`。
- **池槽位余量（Pool Headroom）**：在共享内存池中为健康发布者预留的槽位数，确保配对等待期间发布者始终拥有最新帧和下一次写入所需的槽位。
- **TICSync**：增量凸包时间同步器（Harrison 与 Newman，ICRA 2011），用于将独立远端时钟域映射至本地 `CLOCK_MONOTONIC` 时间，并给出时钟频偏与偏移边界。
- **中心化残差坐标**：围绕整数锚点 `(ref_remote_ns, ref_local_ns)` 将观测写为 `x = t_remote - ref_remote_ns` 与 `y = (t_local - ref_local_ns) - x`，仅在 `double` 中拟合微小的频偏残差 `gamma = alpha - 1` 与偏移 `beta`。
- **双阶段凸包滚转**：当活跃凸包跨度达到滚转阈值后同步维护后备凸包对，使最旧窗口过期时直接切换为近期真实观测，避免低抖动数据流在窗口过期瞬间发生跨度塌陷。

## 概览与问题背景

机器人应用经常需要把来自本地与外部独立硬件时钟域的多路异步传感器拼成一组输入：双目相机、激光雷达与相机标定、800 Hz 下位机 IMU 搭配 30 Hz 上位机视觉，或远端遥测流。`miniawarch-comm-ipc` 以 [base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp) 为统一 CRTP 基类提供两套零堆内存分配的多通道同步器，并配套提供独立的零堆跨时钟域同步器 [ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp)：

- **`SEAMSynchronizer`**（[seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)）：在任意 `N >= 2` 路通道上严守纳秒级 `max_disparity` 上界，每帧最多配对一次，并自动感知底层池深度预留写入余量（双槽池每轮主动释放），避免单路静默阻塞健康发布者。
- **`LatestTimeSynchronizer`**（[latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)）：在线估计各路到达频率，在枢轴通道静默时经周期域超时自动切换，并以受 `setMaxAge<I>()` 限制的零阶保持组合低频通道。
- **`TICSync`**（[ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp)）：通过内联定长凸包将外部硬件或网络时钟时间戳零堆内存分配地映射至本地 `CLOCK_MONOTONIC` 时间，支持双向探测走廊（`TwoWay`）、单向最小延迟下包络（`OneWay`）、无符号硬件计数器解回绕（`CounterUnwrapper`）以及经 `Param<T>` 或 `Blackboard` 共享的 88 字节 POD 快照（`TICSyncSnapshot`）。

两类多通道同步器均采用定长内联存储、全程零堆内存分配，直接支持仅允许移动的零拷贝 `ReadHandle`，并通过 `TimestampTraits<MsgT>` 自动识别普通时间戳字段与 `flatc` 生成的只读访问函数（`timestamp_ns()`、`timestamp_us()`、`timestamp()`）。来自独立时钟域的数据帧在进入 `SEAMSynchronizer` 或 `LatestTimeSynchronizer` 之前，先由 `TICSync` 或 `TICSyncSnapshot` 换算至同一本地 `CLOCK_MONOTONIC` 时钟基准。

## 设计思考

### 问题一：为什么一路相机停发会拖垮另一路健康相机的共享内存池？

设想双目相机接入 `SEAMSynchronizer` 的场景：左、右相机各自使用默认 8 槽 `RawPool`，把零拷贝 `ReadHandle` 直接送入默认每路容量 8 的 `SEAMSynchronizer`。

运行中如果右相机突然停发、左相机持续拍照，同步器为了等待右相机配对，会把左相机送来的句柄逐帧存入队列，攒满 8 帧后就把左相机共享内存池的 8 个槽位全部占满。结果健康的左相机随后的 **1,000 次 `tryLoan()` 全部失败**，而且同步器自己的 `getDroppedCount()` 仍显示 `0`，丢帧全部落在了正常运行的左相机发布者。

根因很明确：同步器占掉了发布者周转所需的最后两个槽位，其中 1 个用于保留最新提交，1 个用于下一次 `tryLoan()` 写入。

**最终方案**：通过公共概念 `HasPoolSlotCountCpt` 让 `SEAMSynchronizer` 自动读取句柄的底层池深度（`getPoolSlotCount()`），将零拷贝单路缓存上限自动收紧到 `min(max_buffered, max(1, pool_slots - 2))`，即 8 槽池最多缓存 6 帧，始终为最新帧和下一次写入各留 1 个槽位。调用方还可以通过 `setMaxBuffered<I>()` 进一步压低上限、通过 `setMaxPendingSpan()` 限制等待跨度，以及在全停发时调用 `pruneStale(now)` 清理滞留样本。针对只有 2 个槽位的极限小池（跨轮余量为 0），`SEAMSynchronizer::trySync()` 在未配对返回前主动释放双槽池句柄，`LatestTimeSynchronizer::syncAll()` 在每轮批次结束时通过 `finishBatch()` 释放双槽池句柄，确保一路停发不会阻塞健康通道继续发布。

### 问题二：为什么频率域枢轴超时会在 0.2 毫秒抖动下彻底失效？

再看用 `LatestTimeSynchronizer` 把高频 IMU（枢轴通道）和低频视觉位姿融合送入控制环的场景。

早期实现把枢轴通道超时判定写在频率域上：$f_{\mathrm{estimated}} - 1 / \Delta t > k \cdot e$（默认 $k = 10$）。在实验里，高频通道仅仅在 `0 ms`、`1 ms`、`2.2 ms` 发送三帧后停发，0.2 毫秒的普通抖动就让估计频率成为 `850 Hz`、估计误差成为 `166.7 Hz`，不等式右侧 $k \cdot e = 1666.7\text{ Hz}$ 已经大于估计频率 `850 Hz`。此后无论等待多久，不等式永远无法成立，同步器再也不会切换枢轴通道，低频通道随后发来的 100 帧产生 **0 组同步输出**。

顺着这条路径继续排查，还挖出三处同类边界问题：
1. 最快通道只发送 1 帧就停发时，尚未算出频率估计，会长期占用枢轴资格。
2. 零抖动输入在误差估计收敛为 `0` 后，遇到极小抖动就被误判为频率突变并反复重置估计器。
3. 低频位姿通道开机发完 1 帧就停发，经过整整 1 秒仍会被零阶保持反复复用，生成第 1,000 组过期数据送进控制环。

**最终方案**：把枢轴通道超时判定放回更直观的周期域，默认按估计周期的 2 至 4 倍设定有界超时窗口（`min_late_period_factor`、`max_late_period_factor`），并配齐显式硬超时 `setPivotTimeout<I>()`（即使启动后只收到 1 帧也能按时切换）；为频率突变检测补充相对误差下限 `min_rate_error_ratio = 0.01`，消除零抖动流的误重置；同时增加样本年龄上限 `setMaxAge<I>()`、`getExpiredCount<I>()` 与全停发时的单调时间水印清理 `pruneExpired(now)`，阻止陈旧位姿继续流入控制环。

### 问题三：一套静态接口如何同时服务可复制样本与仅支持移动的零拷贝句柄？

同步器既要处理 40 字节可复制的 `Imu` 值，又要零拷贝处理仅支持移动的 `MemPool::ReadHandle`，同时避免虚函数表开销。`BaseSynchronizer<Derived, MsgTs...>` 借助 C++20 CRTP 与 `requires` 约束：可复制消息组合同时开放 `trySync()`（返回 `std::optional<Tuple>`）和 `syncAll(callback)`；`LatestTimeSynchronizer` 遇到含仅支持移动句柄的组合时，在编译期裁剪 `trySync()`，只暴露按常量引用回调访问的 `syncAll(const MsgTs&...)`，保证零拷贝安全读取。

### 问题四：直接线性拟合在 64 位纳秒时钟与低抖动流下为何会失效？

把外部传感器时钟映射到 Linux `CLOCK_MONOTONIC` 纳秒时间时，直接拟合会遇到三类实际数值与几何陷阱：

1. **53 位 `double` 精度抵消**：长时间运行后的绝对纳秒时间戳会逼近或超过 $2^{53}$ 纳秒（约 104 天），在 IEEE-754 `double` 中直接拟合 `t_local = alpha * t_remote + beta` 会把量级仅 $10^{-5}$ 的频偏淹没在 `1.0` 的有效位中。
2. **远端驻留时间污染**：串口、USB 或以太网探测往返中，下位机或传感器在收包与回包之间可能存在数毫秒处理延迟。若把总往返直接视为对称链路延迟，走廊不确定度会被放大半个驻留时间并频繁触发 `max_rtt` 拒绝。
3. **低抖动流在单凸包滑动窗口过期时的跨度塌陷**：硬件定时器抖动极小时，共线样本会让凸包化简为跨越 `[0, W]` 的 2 个端点。一旦最旧端点超出 `window` 被弹出，活跃跨度会从 `W` 骤降为单个采样周期（小于 `min_span`），导致同步状态周期性退回 `Converging` 且 `skew_bound` 骤增百倍。

**最终方案**：以整数锚点 `(ref_remote_ns, ref_local_ns)` 构建中心化残差坐标 `y = (t_local - ref_local_ns) - (t_remote - ref_remote_ns)` 并按小时执行 `maybeRecenter()`，在 `double` 中仅拟合微小频偏残差 `gamma = alpha - 1` 与偏移 `beta`，主时间步进 `delta_remote` 全程使用 64 位整数运算；支持四元组探测 `(local_send, remote_recv_ns, remote_send_ns, local_recv)` 直接扣除远端处理时间；并在跨度达到 `max(0.1 * window, min(0.5 * window, window - min_span))` 时启动后备凸包对（`stage_upper_`、`stage_lower_`），窗口滚转时直接提升近期真实观测，长期保持连续基线。

## 需求与实时边界

关联 [PRD.zh_CN.md](../PRD.zh_CN.md)：`R-RT-01`、`R-COMM-04`、`R-COMM-12` 以及同步器 P0/P1 验收条件。

- **热路径（无锁、零堆内存分配、`noexcept`）**：`push<I>()`、`trySync()`、`syncAll()`、`poll()`、`pollAndSync()`、`pruneStale()`、`pruneExpired()`、`TICSync::updateTwoWay()`、`TICSync::updateOneWay()`、`TICSync::tryMap()`、`TICSync::tryMapSynced()`、`TICSync::tryGetUncertaintyAt()`、`TICSync::getSnapshot()`、`CounterUnwrapper::unwrap()` 以及全部 `get*` 计数接口均无堆分配。
- **冷路径（出错即抛出异常）**：构造函数与 `setMaxDisparity()`、`setMaxPendingSpan()`、`setMaxBuffered<I>()`、`setRateOption<I>()`、`setPivotTimeout<I>()`、`setMaxAge<I>()`、`TICSync::setFixedDelay()` 在参数非法时立即抛出 `std::invalid_argument`。
- **统一时钟基准**：同一多通道同步器实例内所有通道及 `pruneStale(now)` / `pruneExpired(now)` 须使用一致的单调时间基准；来自独立外部时钟域的数据流先经 `TICSync` 或 `TICSyncSnapshot` 完成时间换算再送入多通道同步器。

## 使用场景

| 场景 | 前置配置 | 触发动作 | 预期行为 |
| --- | --- | --- | --- |
| 双目相机几何配对（`SEAMSynchronizer`） | 两个 8 槽 `RawPool` 订阅者接入 `SEAMSynchronizer<8, ReadHandle, ReadHandle>(Duration::fromMilliseconds(2))`。 | 右相机停止发布，左相机持续运行。 | 同步器最多保留 6 个左相机句柄并暂停输出，左相机继续正常发布。 |
| 高频 IMU 与低频位姿控制融合（`LatestTimeSynchronizer`） | `LatestTimeSynchronizer<Imu, Pose>` 配置 `setPivotTimeout<0>(5 ms)` 与 `setMaxAge<1>(100 ms)`。 | 视觉位姿静默超过 100 毫秒。 | `getExpiredCount<1>()` 递增，输出暂停直到收到新位姿。 |
| 远端下位机或传感器跨时钟域同步（`TICSync` 与 `SEAMSynchronizer`） | `TICSync<>`（`TwoWay` 或带标定 `fixed_delay` 的 `OneWay`）经 `Param<TICSyncSnapshot>` 或 `Blackboard` 发布 `TICSyncSnapshot`，消费端先调用 `tryMapSynced()` 再送入 `SEAMSynchronizer`。 | 远端晶振存在 `+/-100 ppm` 频偏、链路出现抖动尖峰或远端重启归零。 | 频偏收敛至 ppm 精度内，抖动下误差严格落于 `tryGetUncertaintyAt()` 边界内（`TwoWay`），重启触发 `ResetReanchored`，换算后时间戳与本地传感器精确配对。 |

## 接口与用法

头文件：
- [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp)（统一聚合门面头文件）
- [base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp)
- [seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)
- [latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)
- [ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp)

同步器类型、`TICSync`、`TICSyncSnapshot`、`CounterUnwrapper` 与 `Duration` 均已一跳导出至 `mar::`。

```cpp
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/comm/ticsync.hpp"
#include "miniawarch/osal/time.hpp"

// 1. 有界时间差 SEAM 双路同步
mar::SEAMSynchronizer<8, LeftSample, RightSample> seam(
    mar::Duration::fromMilliseconds(2),
    mar::Duration::fromMilliseconds(50)
);
seam.setMaxBuffered<0>(6);
seam.pollAndSync(left_sub, right_sub, [](const LeftSample& left, const RightSample& right) {
    (void)left;
    (void)right;
});

// 2. 按频率触发的 LatestTime 同步（带硬超时与样本年龄上限）
mar::LatestTimeSynchronizer<ImuSample, PoseSample> latest;
latest.setPivotTimeout<0>(mar::Duration::fromMilliseconds(5));
latest.setMaxAge<1>(mar::Duration::fromMilliseconds(100));
latest.pollAndSync(imu_sub, pose_sub, [](const ImuSample& imu, const PoseSample& pose) {
    (void)imu;
    (void)pose;
});

// 3. 使用 TICSync 将独立硬件时钟映射至本地单调时钟
mar::CounterUnwrapper<std::uint32_t> unwrap;
mar::TICSyncOption ts_opt {};
ts_opt.mode = mar::TICSyncMode::TwoWay;
ts_opt.fixed_delay = mar::Duration::fromMicroseconds(1200);
mar::TICSync<> clock_sync(ts_opt);

const std::int64_t remote_ns = unwrap.unwrap(raw_us_counter) * 1000LL;
(void)clock_sync.updateTwoWay(local_send_tp, remote_ns, local_recv_tp);
if (const auto mapped_tp = clock_sync.tryMapSynced(frame_remote_ns))
{
    const mar::TICSyncSnapshot snap = clock_sync.getSnapshot();
    (void)snap.tryGetUncertaintyAt(frame_remote_ns);
    (void)mapped_tp;
}
```

## 实现细节

![miniAWARCH SEAM 与 Latest Time 多通道同步器原理总览](../assets/diagrams/comm-synchronizer-overview.zh_CN.svg)

### `BaseSynchronizer` 与 `TimestampTraits`

`BaseSynchronizer<Derived, MsgTs...>` 统一维护 `synced_count_`，提供显式时间戳和 `TimestampTraits` 自动提取重载的 `push<I>()`，在 `poll()` 中按通道下标升序逐路读取最多 `Derived::kMaxPollBatch` 条消息，提供精确无符号纳秒差值 `nonNegativeDiffNs()`，并定义 `SynchronizerLikeCpt` 与 `TrySyncSynchronizerLikeCpt`。`TimestampTraits<MsgT>` 自动识别公共字段、`flatc` 生成的只读访问函数（`timestamp_ns()`、`timestamp_us()`、`timestamp()`）、`MonotonicTimePoint`、`RealtimeTimePoint` 以及自定义特化，并做有符号/无符号整数安全边界裁剪。

### `SEAMSynchronizer` 内部结构与池余量规则

每个通道用定长 `std::array` 内联保存 `QueueCapacity` 个带时间戳的 `std::optional<MsgT>` 槽位。全部 `N` 路队列非空时，`trySync()` 计算各路队首 `(t_min, t_max)`：满足 `t_max - t_min <= max_disparity` 时一起弹出组成元组；超出上界时丢弃全部落后 `t_max` 超过 `max_disparity` 的队首。

- **池槽位预留**：深度为 8 的内存池最多缓存 6 个读取句柄（`pool_slots - 2`）。应用处理完配对元组后应尽快释放句柄；多订阅者共用内存池时可用 `setMaxBuffered<I>()` 进一步收紧上限。
- **双槽极限小池**：每轮把各路可用句柄送入 `push()` 后随即调用 `trySync()`，配对失败会立刻释放本轮未匹配的双槽池句柄。需要跨轮等待配对时，池深度至少设为 4。
- **等待跨度与统计**：`setMaxPendingSpan()` 限制等待时间，`pruneStale(now)` 按上次 `reset()` 以来最大时间戳清理停发滞留样本；`getDroppedCount<I>()` 统计队列溢出，`getDiscardedCount<I>()` 统计因时间或双槽限制移除的样本，`getOutOfOrderCount<I>()` 统计时间戳倒退。

### `LatestTimeSynchronizer` 内部结构与枢轴切换

`LatestTimeSynchronizer` 为每路保存一个 `std::optional<MsgT>` 与一个 `rate_state_t`。`RateOption` 控制频率 EMA（`rate_ema_alpha`）、绝对误差 EMA（`error_ema_alpha`）、频率突变检测（`rate_step_change_margin_factor`、`min_rate_error_ratio`）、周期域超时倍数（`min_late_period_factor`、`max_late_period_factor`）、`pivot_timeout` 与 `max_age`。

- **枢轴选择**：每次 O(N) 扫描同时核对 `setPivotTimeout<I>()` 与 2 至 4 倍估计周期窗口，超出任一时限即取消枢轴资格；在满足条件的通道中选频率最高的一路，同频取编号较小者。
- **样本过期**：年龄超过 `setMaxAge<I>()` 时清除样本并递增 `getExpiredCount<I>()`；年龄恰好等于上限时仍有效。任一通道缺少有效样本即暂停输出。全部输入停发时调用 `pruneExpired(now)` 释放借用句柄。
- **双槽池释放**：每轮输入后调用 `syncAll()` 并以常量引用读取，`finishBatch()` 在返回前释放双槽池句柄；需要跨批次复用同一帧时池深度至少设为 4。

### `TICSync`、`TICSyncSnapshot` 与 `CounterUnwrapper`

`TICSync<Capacity>`（[ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp)、[ticsync_impl.hpp](../../include/miniawarch/impl/comm/ticsync_impl.hpp)）为单写入端估计器，内联持有两组活跃凸包环形双端队列（`upper_hull_`、`lower_hull_`）与两组滚转后备队列（`stage_upper_`、`stage_lower_`），单队列容量为 `Capacity`（`>= 4`，默认 `64`），全程零堆内存分配。

- **定长共享快照（`TICSyncSnapshot`）**：固定 88 字节、8 字节对齐、零隐式填充（显式 `reserved[6]`），在编译期以 `offsetof` 与 `RawPODMessageCpt<TICSyncSnapshot>` 锁定（兼容 `Param<T>` 与 `Blackboard`）。映射时以 `osal::details::saturatingAdd` / `saturatingSub` 计算 `ref_local_ns + delta_remote + round(skew_residual * delta_remote + offset_ns) - fixed_delay_ns`。
- **双向走廊模型（`TICSyncMode::TwoWay`）**：`updateTwoWay()` 支持三元组 `(local_send, remote_ns, local_recv)` 与四元组 `(local_send, remote_recv_ns, remote_send_ns, local_recv)` 探测。每次观测通过 `pushHullBound<IsUpper>()` 向 `upper_hull_`（下凸包）写入 `x_tx` 处上界 `local_recv - ref_local - x_tx`，向 `lower_hull_`（上凸包）写入 `x_rx` 处下界 `local_send - ref_local - x_rx`。`solveTwoWayCorridor()` 在所有凸包边斜率与 `{-max_gamma, 0, +max_gamma}` 断点上精确求解凹分段线性走廊宽度 `evalBetaBound<true>(upper, gamma) - evalBetaBound<false>(lower, gamma)`，得到最宽走廊斜率 `skew_residual`、居中截距 `offset_ns`、精确可行斜率区间 `[gamma_lo, gamma_hi]`（`skew_bound`）、中点半宽 `uncertainty_ns` 以及任意查询点的确定性误差半界 `uncertainty_ns + ceil(|remote_ns - mid_remote_ns| * skew_bound)`。
- **单向最小延迟包络（`TICSyncMode::OneWay`）**：`updateOneWay(remote_ns, local_recv)` 仅维护 `upper_hull_`（最小延迟下凸包），选取斜率落在 `[-max_gamma, +max_gamma]` 内跨度最长的包络线段斜率，并在映射时扣除已标定的 `fixed_delay`（支持 `setFixedDelay()` 在线调整）。由于单向流缺失双向延迟下界，`tryGetUncertaintyAt()` 返回 `std::nullopt`；收敛后出现超过 `one_way_reset_jump` 的负向偏移跳变会递增 `consecutive_violations_`，达到 `max_consecutive_violations` 后执行 `ResetReanchored`。
- **温漂、坏包、滚转与重新锚定**：`TwoWay` 模式下偶发坏包不会修改已提交凸包，状态由 `Synced` 转入 `Degraded` 并返回 `RejectedSkew`；缓慢温漂时先从最旧顶点裁剪至保留至少 2 个顶点再判定冲突，持续冲突或远端重启时间戳倒退达到 `max_consecutive_violations` 时触发 `ResetReanchored`；超过完整窗口静默间隙同样自动重新锚定。双阶段后备凸包在跨度达到 `max(0.1 * window, min(0.5 * window, window - min_span))` 时启用并在超过窗口时长时提升，保证长期连续基线；当 `|front_x| >= 3.6e12 ns`（1 小时）时 `maybeRecenter()` 同步平移整数锚点与凸包坐标，使浮点残差长期保持在低量级。
- **无符号计数器解回绕（`CounterUnwrapper<UintT>`）**：面向 32 位及以下无符号硬件计数器（如 `std::uint16_t`、`std::uint32_t`）的零堆分配 `constexpr` 解回绕器，基于高水位线有符号半程模差跟踪回绕次数，容忍小幅乱序回退且不会误增回绕计数。

### 同步策略选型对照

| 维度 | `SEAMSynchronizer` | `LatestTimeSynchronizer` |
| --- | --- | --- |
| 时间一致性约束 | 每组输出严格保证各通道时间差 `t_max - t_min <= max_disparity`。 | 枢轴通道到达新帧时，以零阶保持组合低频通道当前有效缓存。 |
| 输出与停发表现 | 任一路停发即暂停输出，其他健康话题继续正常发布。 | 原枢轴通道超时后自动切换至其他合格通道；任一路样本过期即暂停输出直至恢复。 |
| 缓冲与复用 | 受 `QueueCapacity`、池余量（`pool_slots - 2`）、`setMaxBuffered<I>()` 与等待跨度约束，每帧最多配对一次。 | 每路保留最新 1 帧，在 `setMaxAge<I>()` 内复用；`syncAll()` 每批释放双槽句柄。 |
| 典型机器人场景 | 双目相机、RGB-D 帧配准、雷达相机几何融合、VIO/SLAM 关键帧与多传感器标定。 | 高频 IMU/编码器搭配低频视觉位姿或规划指令的闭环控制、抗单路断线的异频状态估计、遥测汇总。 |

## 验证方案

由 [test_seam_synchronizer.cpp](../../test/test_seam_synchronizer.cpp)、[test_latest_time_synchronizer.cpp](../../test/test_latest_time_synchronizer.cpp) 与 [test_ticsync.cpp](../../test/test_ticsync.cpp) 覆盖：

- CRTP 概念、`noexcept` 传播、窄整型与自定义 `TimestampTraits`，以及仅支持移动句柄的 `trySync()`/`syncAll()` 条件裁剪。
- 精确与有界 SEAM 同步、到达乱序裁剪、三路异频最优匹配、64 位极值时间戳、2/4/8 槽池单路停发保护以及 `pollAndSync()` 集成。
- LatestTime 多速率上采样、首帧后停发切换、抖动下的周期域切换、频率突变重置、`setMaxAge<I>()` 精确边界与 `pruneExpired()` 清理。
- `TICSyncSnapshot` 88 字节 `RawPODMessageCpt` / `ParamValueCpt` 布局编译期断言、`kCapacity`、配置参数校验、`reset()`/`resetStats()`/`getOption()`、`Converging` 与 `Degraded` 状态下的 `tryMap()`、多轮回绕与乱序 `CounterUnwrapper`、三元组与四元组 `TwoWay` 精度与确定性不确定度边界、单包坏帧抑制、温漂自适应、跨多窗口无抖动连续滚转、远端重启重新锚定、无重置长运行时 `maybeRecenter()`、`OneWay` 抖动过滤与 `fixed_delay` 在线调整、`Param<TICSyncSnapshot>`、跨进程 `fork()` `Blackboard` 共享以及 `SEAMSynchronizer` 端到端配对。
