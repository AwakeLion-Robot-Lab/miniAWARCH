# Multi-channel message synchronizer design (`comm/base_synchronizer`)

English | [简体中文](comm-synchronizer.zh_CN.md) | [Design Index](README.md)

## Terminology

- **Disparity**: Difference `t_max - t_min` between the latest and earliest timestamps across all channels in a synchronized output tuple.
- **Pivot Channel**: The fastest eligible input channel in `LatestTimeSynchronizer` whose new arrivals trigger synchronized outputs.
- **Zero-Order Hold (ZOH)**: Reusing the latest valid sample from slower channels when a faster pivot channel triggers an output, bounded by `setMaxAge<I>()`.
- **SEAM**: Optimal bounded-disparity multi-channel synchronization algorithm (IEEE RTSS 2023) that matches each frame at most once within `max_disparity`.
- **Pool Headroom**: Slots reserved inside a shared-memory `MemPool` so healthy publishers always retain space for the latest committed frame and the next write while matching waits on a silent channel.

## Overview

Robotics pipelines regularly combine asynchronous sensor topics: stereo camera pairs, LiDAR-camera calibration, or an 800 Hz IMU fused with a 30 Hz visual pose. `miniawarch-comm-ipc` provides one CRTP foundation ([base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp)) backing two heap-free C++20 synchronizers:

- **`SEAMSynchronizer`** ([seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)): Enforces a strict nanosecond `max_disparity` across `N >= 2` channels, uses every frame at most once, and reserves pool headroom (with per-round release on 2-slot pools) so a silent input never starves healthy publishers.
- **`LatestTimeSynchronizer`** ([latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)): Estimates per-channel arrival rates online, fails over via bounded period-domain timeouts when the fastest channel goes silent, and pairs slower inputs via zero-order hold bounded by `setMaxAge<I>()`.

Both synchronizers store all buffers inline with zero heap allocation, accept move-only zero-copy `ReadHandle` objects directly, and auto-detect plain timestamp fields or `flatc`-generated `const` accessors (`timestamp_ns()`, `timestamp_us()`, `timestamp()`) through `TimestampTraits<MsgT>`.

## Design thinking

### Problem 1: Why one silent camera could starve a healthy camera's shared-memory pool

Picture a stereo camera pair feeding `SEAMSynchronizer`. Both cameras publish over default 8-slot `RawPool` topics and pass zero-copy `ReadHandle` objects straight into an 8-entry `SEAMSynchronizer`.

Now unplug the right camera while the left camera keeps running. Waiting for a match, the synchronizer queues left handles one by one until it holds all 8 slots of the left pool. At that moment, the healthy left camera's next **1,000 `tryLoan()` calls fail**, while the synchronizer's own `getDroppedCount()` still reads `0`, shifting every loss onto the healthy publisher.

Why did that happen? The synchronizer consumed the final two slots a `MemPool` publisher needs to keep rotating: 1 slot for its latest commit and 1 slot for the next `tryLoan()`.

**Settled mechanism**: `HasPoolSlotCountCpt` lets `SEAMSynchronizer` inspect the pool depth (`getPoolSlotCount()`) on pushed handles and automatically clamp per-channel buffering to `min(max_buffered, max(1, pool_slots - 2))`, retaining at most 6 handles in an 8-slot pool. Applications can tighten the cap further with `setMaxBuffered<I>()`, limit waiting span with `setMaxPendingSpan()`, and clear silent stalls with `pruneStale(now)`. For extreme 2-slot pools with zero cross-round headroom, `SEAMSynchronizer::trySync()` releases unmatched handles before returning and `LatestTimeSynchronizer::syncAll()` releases them inside `finishBatch()`, keeping healthy publishers running even when another channel goes silent.

### Problem 2: Why frequency-domain pivot timeouts diverged under 0.2 ms jitter

Now picture fusing a high-rate IMU (the trigger channel) with a low-rate visual pose through `LatestTimeSynchronizer`.

In the initial port, pivot timeout lived in frequency space: $f_{\mathrm{estimated}} - 1 / \Delta t > k \cdot e$ (with default $k = 10$). Feeding three timestamps at `0 ms`, `1 ms`, and `2.2 ms` (just 0.2 ms of normal jitter) before stopping produced an estimated rate of `850 Hz` and an error of `166.7 Hz`. That pushed $k \cdot e = 1666.7\text{ Hz}$ above `850 Hz`. No matter how long the fast channel stayed silent afterward, the inequality could never become true: pivot failover never triggered, and 100 subsequent slow-channel frames produced **0 synced outputs**.

Walking the same state machine exposed three related edge cases:
1. A fastest channel stopping after a single frame never initialized a rate estimate and kept pivot ownership indefinitely.
2. A perfectly steady zero-jitter stream developed an error estimate of `0`, causing tiny normal jitter to trigger repeated false rate-step resets.
3. A slow pose channel that published once at startup was still reused 1 full second later to emit the 1,000th stale output into the control loop.

**Settled mechanism**: Move pivot timeout into a bounded period-domain window (`2x` to `4x` the estimated period via `min_late_period_factor` and `max_late_period_factor`) paired with an explicit hard deadline `setPivotTimeout<I>()` so even a single-frame startup stall fails over on time. Add a relative error floor (`min_rate_error_ratio = 0.01`) to stabilize steady streams, and add `setMaxAge<I>()`, `getExpiredCount<I>()`, and monotonic `pruneExpired(now)` to cap how long a slow sample may be reused.

### Problem 3: One static interface for copyable values and move-only zero-copy handles

Synchronizers need to work identically for 40-byte `Imu` values and move-only `MemPool::ReadHandle` frames without virtual dispatch. `BaseSynchronizer<Derived, MsgTs...>` uses C++20 CRTP plus `requires` clauses: copyable message packs expose both `trySync()` (returning `std::optional<Tuple>`) and `syncAll(callback)`, while packs containing move-only handles in `LatestTimeSynchronizer` prune `trySync()` at compile time and expose `syncAll(const MsgTs&...)` so callbacks inspect borrowed handles by `const` reference with zero copies.

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-COMM-04`, and P0/P1 synchronizer acceptance criteria.

- **Hot path (`noexcept`, zero heap)**: `push<I>()`, `trySync()`, `syncAll()`, `poll()`, `pollAndSync()`, `pruneStale()`, `pruneExpired()`, and all `get*` counters allocate zero heap memory.
- **Cold path (fail-fast)**: Constructors and `setMaxDisparity()`, `setMaxPendingSpan()`, `setMaxBuffered<I>()`, `setRateOption<I>()`, `setPivotTimeout<I>()`, and `setMaxAge<I>()` validate bounds immediately and throw `std::invalid_argument` on invalid parameters.
- **Single time base**: Push timestamps from one consistent monotonic clock across all channels in an instance and pass that same clock into `pruneStale(now)` or `pruneExpired(now)`.

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Stereo camera geometric matching (`SEAMSynchronizer`) | Two 8-slot `RawPool` subscribers polled into `SEAMSynchronizer<8, ReadHandle, ReadHandle>(Duration::fromMilliseconds(2))`. | Right camera stops publishing while left camera continues. | Synchronizer retains at most 6 left handles, pauses output, and lets the left camera keep publishing cleanly. |
| High-rate IMU + low-rate pose fusion (`LatestTimeSynchronizer`) | `LatestTimeSynchronizer<Imu, Pose>` configured with `setPivotTimeout<0>(5 ms)` and `setMaxAge<1>(100 ms)`. | Visual pose stays silent past 100 ms. | `getExpiredCount<1>()` increments and output pauses until a fresh pose arrives. |

## Usage and public API

Headers:
- [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) (unified umbrella facade)
- [base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp)
- [seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)
- [latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)

Synchronizer types and `Duration` are re-exported one hop into `mar::`.

```cpp
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/osal/time.hpp"

// 1. Bounded-disparity SEAM sync across two channels
mar::SEAMSynchronizer<8, LeftSample, RightSample> seam(
    mar::Duration::fromMilliseconds(2),
    mar::Duration::fromMilliseconds(50)
);
seam.setMaxBuffered<0>(6);
seam.pollAndSync(left_sub, right_sub, [](const LeftSample& left, const RightSample& right) {
    (void)left;
    (void)right;
});

// 2. Rate-driven LatestTime sync with explicit timeout and age cap
mar::LatestTimeSynchronizer<ImuSample, PoseSample> latest;
latest.setPivotTimeout<0>(mar::Duration::fromMilliseconds(5));
latest.setMaxAge<1>(mar::Duration::fromMilliseconds(100));
latest.pollAndSync(imu_sub, pose_sub, [](const ImuSample& imu, const PoseSample& pose) {
    (void)imu;
    (void)pose;
});
```

## Implementation

![miniAWARCH SEAM and Latest Time synchronizer principles](../assets/diagrams/comm-synchronizer-overview.svg)

### `BaseSynchronizer` and `TimestampTraits`

`BaseSynchronizer<Derived, MsgTs...>` stores `synced_count_`, provides explicit-timestamp and `TimestampTraits`-driven `push<I>()`, polls `SubscriberLikeCpt` channels in ascending index order up to `Derived::kMaxPollBatch`, computes exact unsigned `nonNegativeDiffNs()`, and defines `SynchronizerLikeCpt` and `TrySyncSynchronizerLikeCpt`. `TimestampTraits<MsgT>` detects public timestamp fields, `flatc`-generated `const` accessors (`timestamp_ns()`, `timestamp_us()`, `timestamp()`), `MonotonicTimePoint`, `RealtimeTimePoint`, and custom specializations with safe integer clamping.

### `SEAMSynchronizer` internals and headroom rules

Each channel holds an inline `std::array` ring of `QueueCapacity` timestamped `std::optional<MsgT>` slots. While all `N` queues are non-empty, `trySync()` computes `(t_min, t_max)` across fronts, emits all fronts together when `t_max - t_min <= max_disparity`, and discards every front lagging behind `t_max` by more than `max_disparity`.

- **Pool reservation**: On an 8-slot pool, SEAM retains at most 6 handles (`pool_slots - 2`). Release returned tuples promptly after processing; use `setMaxBuffered<I>()` to tighten limits further when other readers share the pool.
- **Two-slot pools**: Push all available inputs and call `trySync()` in the same round so unmatched two-slot handles release immediately. Use at least 4 slots to retain frames across rounds.
- **Age and counters**: `setMaxPendingSpan()` bounds waiting time, `pruneStale(now)` clears silent stalls against the greatest timestamp seen since `reset()`, `getDroppedCount<I>()` counts queue overflows, `getDiscardedCount<I>()` counts timing or two-slot removals, and `getOutOfOrderCount<I>()` counts timestamp regressions.

### `LatestTimeSynchronizer` internals and pivot failover

`LatestTimeSynchronizer` stores one `std::optional<MsgT>` and one `rate_state_t` per channel. `RateOption` configures frequency EMA (`rate_ema_alpha`), absolute error EMA (`error_ema_alpha`), step-change detection (`rate_step_change_margin_factor`, `min_rate_error_ratio`), period-domain late bounds (`min_late_period_factor`, `max_late_period_factor`), `pivot_timeout`, and `max_age`.

- **Pivot selection**: One O(N) pass checks every channel against both `setPivotTimeout<I>()` and the `2x..4x` estimated-period window; the first exceeded deadline disqualifies the channel. The fastest eligible channel triggers output (ties go to the lowest index).
- **Expiration**: Exceeding `setMaxAge<I>()` clears the sample and increments `getExpiredCount<I>()`. A sample aged exactly equal to `max_age` remains valid. Output pauses until every channel holds a valid sample. Call `pruneExpired(now)` during total silence to release borrowed handles.
- **Two-slot pools**: Call `syncAll()` after each batch and read via `const MsgTs&...`; `finishBatch()` releases two-slot handles before returning. Use at least 4 slots to reuse a borrowed frame across batches.

### Policy selection guide

| Dimension | `SEAMSynchronizer` | `LatestTimeSynchronizer` |
| --- | --- | --- |
| Temporal guarantee | Strict bounded disparity (`t_max - t_min <= max_disparity`) on every emitted tuple. | Zero-order hold pairing of the latest cached frame from slower channels at the active pivot tick. |
| Output cadence | Pauses when any input stops while healthy topics keep publishing. | Fails over to another eligible trigger on timeout; pauses if any channel expires until valid input returns. |
| Frame reuse and buffering | Bounded by `QueueCapacity`, pool headroom (`pool_slots - 2`), `setMaxBuffered<I>()`, and pending span. Each frame appears at most once. | One cached sample per input, reused up to `setMaxAge<I>()`. `syncAll()` releases 2-slot borrows per batch. |
| Typical robotics scenarios | Stereo cameras, RGB-D alignment, LiDAR-camera geometric fusion, VIO/SLAM keyframes, multi-sensor calibration. | High-rate control loops fusing fast IMU/encoders with slower vision/planning, mixed-rate estimation resilient to dropouts, telemetry aggregation. |

## Verification

Covered by [test_seam_synchronizer.cpp](../../test/test_seam_synchronizer.cpp) and [test_latest_time_synchronizer.cpp](../../test/test_latest_time_synchronizer.cpp):

- CRTP concepts, `noexcept` propagation, narrow and custom `TimestampTraits`, and conditional `trySync()`/`syncAll()` availability for move-only handles.
- Exact and bounded SEAM sync, arrival skew pruning, 3-channel multi-rate optimal matching, extreme 64-bit timestamps, stalled inputs on 2/4/8-slot pools, and `pollAndSync()` integration.
- LatestTime multi-rate upsampling, single-frame startup stall failover, jitter-resilient period-domain failover, rate-step resets, exact `setMaxAge<I>()` boundaries, and `pruneExpired()` cleanup.
