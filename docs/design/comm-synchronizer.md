# Multi-channel and clock synchronization design (`comm/base_synchronizer`, `comm/ticsync`)

English | [简体中文](comm-synchronizer.zh_CN.md) | [Design Index](README.md)

## Terminology

- **Disparity**: Difference `t_max - t_min` between the latest and earliest timestamps across all channels in a synchronized output tuple.
- **Pivot Channel**: The fastest eligible input channel in `LatestTimeSynchronizer` whose new arrivals trigger synchronized outputs.
- **Zero-Order Hold (ZOH)**: Reusing the latest valid sample from slower channels when a faster pivot channel triggers an output, bounded by `setMaxAge<I>()`.
- **SEAM**: Optimal bounded-disparity multi-channel synchronization algorithm (IEEE RTSS 2023) that matches each frame at most once within `max_disparity`.
- **Pool Headroom**: Slots reserved inside a shared-memory `MemPool` so healthy publishers always retain space for the latest committed frame and the next write while matching waits on a silent channel.
- **TICSync**: Incremental convex-hull timing synchronizer (Harrison and Newman, ICRA 2011) that maps an independent remote clock domain into local `CLOCK_MONOTONIC` time while bounding frequency skew and offset.
- **Centered Residual Coordinates**: Representing observations around an integer anchor `(ref_remote_ns, ref_local_ns)` as `x = t_remote - ref_remote_ns` and `y = (t_local - ref_local_ns) - x`, fitting only the small frequency residual `gamma = alpha - 1` and offset `beta` in `double`.
- **Dual-Epoch Hull Rollover**: Maintaining a staging convex hull pair once the active hull spans the rollover threshold so expiring the oldest window swaps to real recent observations and keeps baseline span continuous on low-jitter streams.

## Overview

Robotics pipelines regularly combine asynchronous sensor topics from both local and external hardware clock domains: stereo camera pairs, LiDAR-camera calibration, an 800 Hz MCU IMU fused with a 30 Hz host camera, or remote telemetry streams. `miniawarch-comm-ipc` provides one CRTP foundation ([base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp)) backing two heap-free C++20 multi-channel synchronizers alongside a standalone zero-heap cross-domain clock synchronizer ([ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp)):

- **`SEAMSynchronizer`** ([seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)): Enforces a strict nanosecond `max_disparity` across `N >= 2` channels, uses every frame at most once, and reserves pool headroom (with per-round release on 2-slot pools) so a silent input never starves healthy publishers.
- **`LatestTimeSynchronizer`** ([latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)): Estimates per-channel arrival rates online, fails over via bounded period-domain timeouts when the fastest channel goes silent, and pairs slower inputs via zero-order hold bounded by `setMaxAge<I>()`.
- **`TICSync`** ([ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp)): Maps independent remote hardware or network timestamps into local `CLOCK_MONOTONIC` time via inline convex hulls with zero heap allocation, supporting bidirectional probe corridors (`TwoWay`), passive minimum-delay envelopes (`OneWay`), unsigned hardware counter unwrapping (`CounterUnwrapper`), and 88-byte POD snapshot sharing (`TICSyncSnapshot`) over `Param<T>` or `Blackboard`.

Both multi-channel synchronizers store all buffers inline with zero heap allocation, accept move-only zero-copy `ReadHandle` objects directly, and auto-detect plain timestamp fields or `flatc`-generated `const` accessors (`timestamp_ns()`, `timestamp_us()`, `timestamp()`) through `TimestampTraits<MsgT>`. `TICSync` translates external clock timestamps into that shared `CLOCK_MONOTONIC` domain before frames enter `SEAMSynchronizer` or `LatestTimeSynchronizer`.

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

### Problem 4: Why naive affine clock fitting breaks on 64-bit nanosecond clocks and low-jitter streams

Three numerical and geometric traps appear when mapping a remote sensor clock into Linux `CLOCK_MONOTONIC` nanoseconds:

1. **53-bit `double` cancellation**: Absolute nanosecond timestamps after hours or days of uptime exceed $2^{53}$ ns ($\approx 104$ days) or lose sub-microsecond slope resolution when fitting `t_local = alpha * t_remote + beta` directly in IEEE-754 `double`, where `alpha` differs from `1.0` by only $10^{-5}$.
2. **Remote turnaround contamination**: On UART, USB, or Ethernet probes, a microcontroller or sensor may take several milliseconds between receiving a probe and sending the reply. Treating the full round-trip as symmetric link delay inflates corridor uncertainty by half the dwell time and trips `max_rtt`.
3. **Collinear baseline collapse on sliding-window expiration**: On a low-jitter hardware timer, collinear observations simplify each convex hull down to 2 endpoints spanning `[0, W]`. When the oldest vertex ages past `window`, popping `front()` collapses the active span from `W` down to a single tick (`< min_span`), dropping the estimator out of `Synced` and widening `skew_bound` by orders of magnitude.

**Settled mechanism**: Center observations on integer anchors `(ref_remote_ns, ref_local_ns)` in residual coordinates `y = (t_local - ref_local_ns) - (t_remote - ref_remote_ns)` with hourly `maybeRecenter()`, fitting only `gamma = alpha - 1` and `beta` while adding `delta_remote` in exact 64-bit integer arithmetic. Support 4-tuple probes `(local_send, remote_recv_ns, remote_send_ns, local_recv)` so remote dwell `remote_send_ns - remote_recv_ns` is subtracted directly from wire RTT. Maintain dual-epoch staging hulls (`stage_upper_`, `stage_lower_`) starting at `max(0.1 * window, min(0.5 * window, window - min_span))` so window rollover promotes real recent observations and keeps baseline span continuous across arbitrary uptime.

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-COMM-04`, `R-COMM-12`, and P0/P1 synchronizer acceptance criteria.

- **Hot path (`noexcept`, zero heap)**: `push<I>()`, `trySync()`, `syncAll()`, `poll()`, `pollAndSync()`, `pruneStale()`, `pruneExpired()`, `TICSync::updateTwoWay()`, `TICSync::updateOneWay()`, `TICSync::tryMap()`, `TICSync::tryMapSynced()`, `TICSync::tryGetUncertaintyAt()`, `TICSync::getSnapshot()`, `CounterUnwrapper::unwrap()`, and all `get*` counters allocate zero heap memory.
- **Cold path (fail-fast)**: Constructors and `setMaxDisparity()`, `setMaxPendingSpan()`, `setMaxBuffered<I>()`, `setRateOption<I>()`, `setPivotTimeout<I>()`, `setMaxAge<I>()`, and `TICSync::setFixedDelay()` validate bounds immediately and throw `std::invalid_argument` on invalid parameters.
- **Single time base**: Push timestamps from one consistent monotonic clock across all channels in a multi-channel synchronizer instance and pass that same clock into `pruneStale(now)` or `pruneExpired(now)`. When a stream originates on an independent clock, map its timestamps through `TICSync` or `TICSyncSnapshot` first.

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Stereo camera geometric matching (`SEAMSynchronizer`) | Two 8-slot `RawPool` subscribers polled into `SEAMSynchronizer<8, ReadHandle, ReadHandle>(Duration::fromMilliseconds(2))`. | Right camera stops publishing while left camera continues. | Synchronizer retains at most 6 left handles, pauses output, and lets the left camera keep publishing cleanly. |
| High-rate IMU + low-rate pose fusion (`LatestTimeSynchronizer`) | `LatestTimeSynchronizer<Imu, Pose>` configured with `setPivotTimeout<0>(5 ms)` and `setMaxAge<1>(100 ms)`. | Visual pose stays silent past 100 ms. | `getExpiredCount<1>()` increments and output pauses until a fresh pose arrives. |
| Remote MCU or sensor clock alignment (`TICSync` + `SEAMSynchronizer`) | `TICSync<>` (`TwoWay` or `OneWay` with calibrated `fixed_delay`) exports `TICSyncSnapshot` through `Param<TICSyncSnapshot>` or `Blackboard`; consumers call `tryMapSynced()` before pushing into `SEAMSynchronizer`. | Remote clock drifts by `+/-100 ppm`, sees packet jitter, or reboots to `0`. | Skew converges within ppm bounds, jitter spikes stay inside `tryGetUncertaintyAt()` (`TwoWay`), reboots trigger `ResetReanchored`, and mapped timestamps match local streams. |

## Usage and public API

Headers:
- [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) (unified umbrella facade)
- [base_synchronizer.hpp](../../include/miniawarch/comm/base_synchronizer.hpp)
- [seam_synchronizer.hpp](../../include/miniawarch/comm/ipc/seam_synchronizer.hpp)
- [latest_time_synchronizer.hpp](../../include/miniawarch/comm/ipc/latest_time_synchronizer.hpp)
- [ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp)

Synchronizer types, `TICSync`, `TICSyncSnapshot`, `CounterUnwrapper`, and `Duration` are re-exported one hop into `mar::`.

```cpp
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/comm/ticsync.hpp"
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

// 3. Cross-domain hardware clock mapping with TICSync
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

### `TICSync`, `TICSyncSnapshot`, and `CounterUnwrapper`

`TICSync<Capacity>` ([ticsync.hpp](../../include/miniawarch/comm/ticsync.hpp), [ticsync_impl.hpp](../../include/miniawarch/impl/comm/ticsync_impl.hpp)) is a single-writer estimator storing two active inline convex-hull ring deques (`upper_hull_`, `lower_hull_`) and two rollover staging deques (`stage_upper_`, `stage_lower_`), each sized to `Capacity` (`>= 4`, default `64`) with zero heap allocation.

- **Fixed-layout shared snapshot (`TICSyncSnapshot`)**: 88 bytes, 8-byte aligned, zero implicit padding (`reserved[6]`), verified at compile time with `offsetof` and `RawPODMessageCpt<TICSyncSnapshot>` (and compatible with `Param<T>` and `Blackboard`). Evaluates `ref_local_ns + delta_remote + round(skew_residual * delta_remote + offset_ns) - fixed_delay_ns` with `osal::details::saturatingAdd` and `osal::details::saturatingSub`.
- **Bidirectional corridor (`TICSyncMode::TwoWay`)**: `updateTwoWay()` accepts 3-tuple `(local_send, remote_ns, local_recv)` and 4-tuple `(local_send, remote_recv_ns, remote_send_ns, local_recv)` probes. Each probe adds an upper bound at `x_tx` (`local_recv - ref_local - x_tx`) to the lower convex hull `upper_hull_` and a lower bound at `x_rx` (`local_send - ref_local - x_rx`) to the upper convex hull `lower_hull_` via `pushHullBound<IsUpper>()`. `solveTwoWayCorridor()` evaluates the exact concave piecewise-linear vertical gap `evalBetaBound<true>(upper, gamma) - evalBetaBound<false>(lower, gamma)` across all hull edge slopes and `{-max_gamma, 0, +max_gamma}` to compute the widest-corridor slope `skew_residual`, centered intercept `offset_ns`, exact feasible slope interval `[gamma_lo, gamma_hi]` (`skew_bound`), midpoint half-width `uncertainty_ns`, and deterministic query bound `uncertainty_ns + ceil(|remote_ns - mid_remote_ns| * skew_bound)`.
- **Unidirectional envelope (`TICSyncMode::OneWay`)**: `updateOneWay(remote_ns, local_recv)` maintains only `upper_hull_` (minimum-delay lower convex envelope) and selects the slope of the widest hull segment within `[-max_gamma, +max_gamma]` while subtracting calibrated `fixed_delay` (updatable online via `setFixedDelay()`). Because one-way streams lack a bilateral lower delay bound, `tryGetUncertaintyAt()` returns `std::nullopt`; downward steps exceeding `one_way_reset_jump` after convergence increment `consecutive_violations_` and trigger `ResetReanchored` once `max_consecutive_violations` is reached.
- **Drift, glitches, rollovers, and recentering**: In `TwoWay` mode, transient infeasible packets leave the committed hulls untouched, transition `Synced` to `Degraded`, and return `RejectedSkew`; gradual thermal drift prunes oldest hull vertices down to `size > 2` before declaring conflict, and sustained conflicts or backward clock reboots re-anchor cleanly at `max_consecutive_violations` (`ResetReanchored`). Full-window silence gaps (`> window`) also re-anchor. Dual-epoch staging starts at `max(0.1 * window, min(0.5 * window, window - min_span))` and promotes on window rollover to keep span continuous. `maybeRecenter()` shifts integer anchors and hull coordinates whenever `|front_x| >= 3.6e12 ns` (1 hour) so floating-point residuals stay small indefinitely.
- **Unsigned counter unwrapping (`CounterUnwrapper<UintT>`)**: Zero-allocation `constexpr` unwrapper for unsigned counters up to 32 bits (`std::uint16_t`, `std::uint32_t`). Uses signed half-range modular deltas around a high-water mark so small out-of-order backward readings never trigger false wraparound increments.

### Policy selection guide

| Dimension | `SEAMSynchronizer` | `LatestTimeSynchronizer` |
| --- | --- | --- |
| Temporal guarantee | Strict bounded disparity (`t_max - t_min <= max_disparity`) on every emitted tuple. | Zero-order hold pairing of the latest cached frame from slower channels at the active pivot tick. |
| Output cadence | Pauses when any input stops while healthy topics keep publishing. | Fails over to another eligible trigger on timeout; pauses if any channel expires until valid input returns. |
| Frame reuse and buffering | Bounded by `QueueCapacity`, pool headroom (`pool_slots - 2`), `setMaxBuffered<I>()`, and pending span. Each frame appears at most once. | One cached sample per input, reused up to `setMaxAge<I>()`. `syncAll()` releases 2-slot borrows per batch. |
| Typical robotics scenarios | Stereo cameras, RGB-D alignment, LiDAR-camera geometric fusion, VIO/SLAM keyframes, multi-sensor calibration. | High-rate control loops fusing fast IMU/encoders with slower vision/planning, mixed-rate estimation resilient to dropouts, telemetry aggregation. |

## Verification

Covered by [test_seam_synchronizer.cpp](../../test/test_seam_synchronizer.cpp), [test_latest_time_synchronizer.cpp](../../test/test_latest_time_synchronizer.cpp), and [test_ticsync.cpp](../../test/test_ticsync.cpp):

- CRTP concepts, `noexcept` propagation, narrow and custom `TimestampTraits`, and conditional `trySync()`/`syncAll()` availability for move-only handles.
- Exact and bounded SEAM sync, arrival skew pruning, 3-channel multi-rate optimal matching, extreme 64-bit timestamps, stalled inputs on 2/4/8-slot pools, and `pollAndSync()` integration.
- LatestTime multi-rate upsampling, single-frame startup stall failover, jitter-resilient period-domain failover, rate-step resets, exact `setMaxAge<I>()` boundaries, and `pruneExpired()` cleanup.
- `TICSyncSnapshot` 88-byte `RawPODMessageCpt` / `ParamValueCpt` layout `static_assert`s, `kCapacity`, option validation, `reset()`/`resetStats()`/`getOption()`, `tryMap()` in `Converging` and `Degraded` states, multi-wrap and out-of-order `CounterUnwrapper`, 3-tuple and 4-tuple `TwoWay` precision and deterministic uncertainty bounds, single-glitch rejection, thermal drift recovery, continuous multi-window zero-jitter rollover, reboot re-anchoring, reset-free multi-hour `maybeRecenter()`, `OneWay` jitter filtering and `fixed_delay` updates, `Param<TICSyncSnapshot>`, cross-process `fork()` `Blackboard` sharing, and `SEAMSynchronizer` end-to-end matching.
