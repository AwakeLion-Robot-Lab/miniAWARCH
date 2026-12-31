// Copyright 2026 siyiovo
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//    http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef COMM__TICSYNC_HPP
#define COMM__TICSYNC_HPP

// C++ standard library
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string_view>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/time.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief inter-process and remote communication layer
 */
namespace comm {
    /***
     * @brief timestamp observation model used by `TICSync`
     */
    enum class TICSyncMode : std::uint8_t {
        /***
         * @brief bidirectional probe model (`(local_send, remote_time, local_recv)` or 4-tuple)
         *        bounding offset and skew between upper and lower convex hulls
         */
        TwoWay = 0U,

        /***
         * @brief unidirectional passive stream model (`(remote_time, local_recv)`) tracking the
         *        minimum-delay lower convex envelope with an explicit `fixed_delay`
         */
        OneWay = 1U,
    };

    /***
     * @brief convergence and health state of a `TICSync` estimator
     */
    enum class TICSyncState : std::uint8_t {
        /***
         * @brief no valid timestamp observation has been accepted yet
         */
        Uninitialized = 0U,

        /***
         * @brief anchor established, collecting samples until `min_samples` and `min_span` are met
         */
        Converging = 1U,

        /***
         * @brief linear clock mapping is converged and within configured bounds
         */
        Synced = 2U,

        /***
         * @brief previously synced estimator observed consecutive violations short of reset
         */
        Degraded = 3U,
    };

    /***
     * @brief outcome reported by `TICSync::updateTwoWay()` and `TICSync::updateOneWay()`
     */
    enum class TICSyncUpdateStatus : std::uint8_t {
        /***
         * @brief observation was incorporated into the active convex hull(s)
         */
        Accepted = 0U,

        /***
         * @brief observation violated monotonicity (`local_recv < local_send`,
         *        `remote_send < remote_recv`, wrong mode, or regressed remote timestamp below
         *        reset threshold)
         */
        RejectedNonMonotonic = 1U,

        /***
         * @brief bidirectional round-trip time exceeded `max_rtt` or violated causality
         */
        RejectedRTT = 2U,

        /***
         * @brief observation conflicted with the feasible corridor within `max_skew_ppm`
         */
        RejectedSkew = 3U,

        /***
         * @brief consecutive violations or a clock step triggered automatic re-anchoring
         */
        ResetReanchored = 4U,
    };

    /***
     * @brief format a `TICSyncMode` enumerator as an ASCII name (or `"Unknown"`)
     */
    [[nodiscard]] constexpr std::string_view toString(TICSyncMode mode) noexcept;

    /***
     * @brief format a `TICSyncState` enumerator as an ASCII name (or `"Unknown"`)
     */
    [[nodiscard]] constexpr std::string_view toString(TICSyncState state) noexcept;

    /***
     * @brief format a `TICSyncUpdateStatus` enumerator as an ASCII name (or `"Unknown"`)
     */
    [[nodiscard]] constexpr std::string_view toString(TICSyncUpdateStatus status) noexcept;

    /***
     * @brief configuration parameters for `TICSync`
     */
    struct TICSyncOption {
        /***
         * @brief observation model (`TwoWay` bidirectional probes or `OneWay` passive envelope)
         */
        TICSyncMode mode { TICSyncMode::TwoWay };

        /***
         * @brief sliding horizon over which hull vertices remain active (`> 0`)
         */
        osal::Duration window { osal::Duration::fromSeconds(30) };

        /***
         * @brief minimum spanned remote time required before entering `TICSyncState::Synced`
         *        (`0 <= min_span <= window`)
         */
        osal::Duration min_span { osal::Duration::fromMilliseconds(500) };

        /***
         * @brief maximum accepted net round-trip time for `TwoWay` probes (`> 0`)
         */
        osal::Duration max_rtt { osal::Duration::fromMilliseconds(50) };

        /***
         * @brief constant calibrated physical latency subtracted from mapped local timestamps
         *        (`>= 0`, such as exposure midpoint, sensor filter group delay, or baseline link
         *        delay in `OneWay` mode)
         */
        osal::Duration fixed_delay { osal::Duration::zero() };

        /***
         * @brief downward offset jump threshold that flags an abrupt clock reset in `OneWay` mode
         *        once `Synced` (`> 0`)
         */
        osal::Duration one_way_reset_jump { osal::Duration::fromMilliseconds(50) };

        /***
         * @brief maximum physically admissible clock frequency skew in parts per million
         *        (`0 < max_skew_ppm <= 50000`)
         */
        double max_skew_ppm { 500.0 };

        /***
         * @brief minimum accepted samples required before transitioning to `TICSyncState::Synced`
         *        (`>= 2`)
         */
        std::size_t min_samples { 5U };

        /***
         * @brief consecutive conflicting or non-monotonic observations required to trigger
         *        automatic re-anchoring (`>= 1`)
         */
        std::uint32_t max_consecutive_violations { 3U };
    };

    /***
     * @brief monotonic diagnostic counters reported by `TICSync::getStats()`
     */
    struct TICSyncStats {
        /***
         * @brief total accepted observations (including samples that anchored or re-anchored)
         */
        std::uint64_t accepted_count { 0ULL };

        /***
         * @brief observations rejected for non-monotonic local or remote timestamps or wrong mode
         */
        std::uint64_t rejected_non_monotonic_count { 0ULL };

        /***
         * @brief bidirectional probes rejected for exceeding `max_rtt` or causality bounds
         */
        std::uint64_t rejected_rtt_count { 0ULL };

        /***
         * @brief observations rejected for corridor or skew conflict before reset threshold
         */
        std::uint64_t rejected_skew_count { 0ULL };

        /***
         * @brief automatic re-anchor events triggered by clock jumps or sustained drift conflict
         */
        std::uint64_t reset_count { 0ULL };

        /***
         * @brief hull vertices evicted due to `window` rollover, expiration, or `Capacity` cap
         */
        std::uint64_t evicted_vertex_count { 0ULL };
    };

    /***
     * @brief fixed-layout, trivially copyable clock mapping snapshot for lock-free sharing via
     *        `Param<T>`, `Blackboard`, or inline IPC topics
     * @details satisfies `mar::comm::layout::RawPODMessageCpt` with zero implicit padding.
     *          Encodes the centered affine model
     *          `t_local = ref_local_ns + (t_remote - ref_remote_ns) +
     *          round(skew_residual * (t_remote - ref_remote_ns) + offset_ns) - fixed_delay_ns`.
     */
    struct TICSyncSnapshot {
        /***
         * @brief centered integer anchor in the remote clock domain (nanoseconds)
         */
        std::int64_t ref_remote_ns { 0LL };

        /***
         * @brief centered integer anchor in the local `CLOCK_MONOTONIC` domain (nanoseconds)
         */
        std::int64_t ref_local_ns { 0LL };

        /***
         * @brief relative frequency skew residual `alpha - 1.0` (dimensionless)
         */
        double skew_residual { 0.0 };

        /***
         * @brief residual offset `beta` at `ref_remote_ns` (nanoseconds)
         */
        double offset_ns { 0.0 };

        /***
         * @brief worst-case feasible slope deviation bound around `skew_residual` (dimensionless)
         */
        double skew_bound { 0.0 };

        /***
         * @brief active hull midpoint offset relative to `ref_remote_ns` (nanoseconds)
         */
        std::int64_t mid_delta_ns { 0LL };

        /***
         * @brief deterministic corridor half-width bound at `ref_remote_ns + mid_delta_ns` in
         *        `TwoWay` mode (nanoseconds; `0` in `OneWay` mode)
         */
        std::int64_t uncertainty_ns { 0LL };

        /***
         * @brief calibrated constant physical delay subtracted during mapping (nanoseconds)
         */
        std::int64_t fixed_delay_ns { 0LL };

        /***
         * @brief number of accepted samples since the current anchor was established
         */
        std::uint64_t sample_count { 0ULL };

        /***
         * @brief cumulative automatic re-anchor count observed by the producing estimator
         */
        std::uint64_t reset_count { 0ULL };

        /***
         * @brief operating mode of the producing estimator
         */
        TICSyncMode mode { TICSyncMode::TwoWay };

        /***
         * @brief convergence state at the time this snapshot was exported
         */
        TICSyncState state { TICSyncState::Uninitialized };

        /***
         * @brief explicit zero-initialized padding reserved for deterministic wire layout
         */
        std::uint8_t reserved[6] {};

        /***
         * @brief check whether at least one sample has anchored the mapping
         *        (`state != TICSyncState::Uninitialized`)
         */
        [[nodiscard]] constexpr bool isReady() const noexcept;

        /***
         * @brief check whether the mapping has converged (`state == TICSyncState::Synced`)
         */
        [[nodiscard]] constexpr bool isSynced() const noexcept;

        /***
         * @brief get the estimated clock rate ratio `alpha = 1.0 + skew_residual`
         */
        [[nodiscard]] constexpr double getSkew() const noexcept;

        /***
         * @brief get the estimated clock frequency skew in parts per million
         */
        [[nodiscard]] constexpr double getSkewPPM() const noexcept;

        /***
         * @brief map a remote timestamp (nanoseconds) into local `CLOCK_MONOTONIC` time whenever
         *        an anchor exists (`isReady()`)
         * @param remote_ns remote timestamp in nanoseconds
         * @return mapped `MonotonicTimePoint`, or `std::nullopt` when uninitialized
         */
        [[nodiscard]] std::optional<osal::MonotonicTimePoint>
        tryMap(std::int64_t remote_ns) const noexcept;

        /***
         * @brief map a remote timestamp (nanoseconds) only when `state == TICSyncState::Synced`
         * @param remote_ns remote timestamp in nanoseconds
         * @return mapped `MonotonicTimePoint`, or `std::nullopt` unless converged
         */
        [[nodiscard]] std::optional<osal::MonotonicTimePoint>
        tryMapSynced(std::int64_t remote_ns) const noexcept;

        /***
         * @brief compute the deterministic two-way uncertainty half-bound at `remote_ns`
         * @param remote_ns query remote timestamp in nanoseconds
         * @return guaranteed symmetric-delay error half-bound in `TwoWay` mode when anchored, or
         *         `std::nullopt` in `OneWay` mode or when uninitialized
         */
        [[nodiscard]] std::optional<osal::Duration>
        tryGetUncertaintyAt(std::int64_t remote_ns) const noexcept;
    };

    static_assert(sizeof(TICSyncSnapshot) == 88U, "TICSyncSnapshot must occupy 88 bytes");
    static_assert(alignof(TICSyncSnapshot) == 8U, "TICSyncSnapshot must be 8-byte aligned");
    static_assert(offsetof(TICSyncSnapshot, ref_remote_ns) == 0U);
    static_assert(offsetof(TICSyncSnapshot, ref_local_ns) == 8U);
    static_assert(offsetof(TICSyncSnapshot, skew_residual) == 16U);
    static_assert(offsetof(TICSyncSnapshot, offset_ns) == 24U);
    static_assert(offsetof(TICSyncSnapshot, skew_bound) == 32U);
    static_assert(offsetof(TICSyncSnapshot, mid_delta_ns) == 40U);
    static_assert(offsetof(TICSyncSnapshot, uncertainty_ns) == 48U);
    static_assert(offsetof(TICSyncSnapshot, fixed_delay_ns) == 56U);
    static_assert(offsetof(TICSyncSnapshot, sample_count) == 64U);
    static_assert(offsetof(TICSyncSnapshot, reset_count) == 72U);
    static_assert(offsetof(TICSyncSnapshot, mode) == 80U);
    static_assert(offsetof(TICSyncSnapshot, state) == 81U);
    static_assert(offsetof(TICSyncSnapshot, reserved) == 82U);
    static_assert(
        layout::RawPODMessageCpt<TICSyncSnapshot>,
        "TICSyncSnapshot must satisfy RawPODMessageCpt for zero-copy IPC and Blackboard sharing"
    );

    /***
     * @brief zero-allocation signed half-range unwrapper for fixed-width unsigned hardware
     *        counters (such as 16-bit or 32-bit peripheral timers)
     * @tparam UintT unsigned integer counter type (`std::uint16_t` or `std::uint32_t`, up to 32
     *         bits)
     * @details tracks a monotonic high-water mark so small out-of-order backward deltas do not
     *          falsely trigger a wraparound increment.
     */
    template<std::unsigned_integral UintT>
        requires(!std::same_as<UintT, bool> && sizeof(UintT) <= sizeof(std::uint32_t))
    class CounterUnwrapper {
    public:
        constexpr CounterUnwrapper() noexcept = default;

        /***
         * @brief unwrap a raw unsigned counter reading into a continuous signed 64-bit count
         * @param raw current hardware counter value
         * @return unwrapped signed 64-bit tick count
         */
        [[nodiscard]] constexpr std::int64_t unwrap(UintT raw) noexcept;

        /***
         * @brief clear unwrapper state back to uninitialized
         */
        constexpr void reset() noexcept;

        /***
         * @brief check whether at least one sample has initialized the unwrapper
         */
        [[nodiscard]] constexpr bool isInitialized() const noexcept;

        /***
         * @brief get total forward wraparound transitions detected since construction or `reset()`
         */
        [[nodiscard]] constexpr std::uint64_t getWrapCount() const noexcept;

    private:
        std::int64_t high_water_ { 0LL };
        std::uint64_t wrap_count_ { 0ULL };
        UintT last_raw_ { 0U };
        bool initialized_ { false };
    };

    /***
     * @brief zero-heap incremental convex-hull clock synchronizer (TICSync) mapping independent
     *        remote hardware clocks into local `CLOCK_MONOTONIC` time
     * @tparam Capacity maximum active vertices retained per convex hull (`>= 4`, default `64`)
     * @details single-writer real-time estimator storing active and rollover-staging convex-hull
     *          vertices inline with zero dynamic allocation (`mlockall`-compatible). Supports both
     *          Harrison-Newman bidirectional corridor bounding (`TICSyncMode::TwoWay`) and
     *          unidirectional minimum-delay envelope tracking (`TICSyncMode::OneWay`). Export
     *          `TICSyncSnapshot` via `getSnapshot()` into `Param<T>` or `Blackboard` for lock-free
     *          multi-thread or multi-process reads.
     */
    template<std::size_t Capacity = 64U>
        requires(Capacity >= 4U)
    class TICSync {
    public:
        /***
         * @brief maximum inline vertex capacity per convex hull
         */
        static constexpr std::size_t kCapacity = Capacity;

        /***
         * @brief construct and validate a `TICSync` estimator
         * @param option configuration parameters
         * @throw std::invalid_argument if any configuration bound is invalid
         */
        explicit TICSync(const TICSyncOption& option = {});

        /***
         * @brief clear all hull vertices and reset synchronization state to `Uninitialized`
         * @details preserves cumulative diagnostic counters in `getStats()` and
         *          `TICSyncSnapshot::reset_count`
         */
        void reset() noexcept;

        /***
         * @brief incorporate a 3-tuple bidirectional timing probe
         *        `(local_send, remote_ns, local_recv)`
         * @param local_send local monotonic time when probe request was sent
         * @param remote_ns remote device timestamp sampled between send and receive (nanoseconds)
         * @param local_recv local monotonic time when probe response was received
         * @return update status (`Accepted`, rejection reason, or `ResetReanchored`)
         * @details valid only when configured with `TICSyncMode::TwoWay`; returns
         *          `RejectedNonMonotonic` if called in `OneWay` mode
         */
        [[nodiscard]] TICSyncUpdateStatus updateTwoWay(
            osal::MonotonicTimePoint local_send,
            std::int64_t remote_ns,
            osal::MonotonicTimePoint local_recv
        ) noexcept;

        /***
         * @brief incorporate a 4-tuple bidirectional timing probe subtracting remote dwell time
         *        `remote_send_ns - remote_recv_ns` from net wire RTT
         * @param local_send local monotonic time when probe request was sent
         * @param remote_recv_ns remote timestamp when request arrived (nanoseconds)
         * @param remote_send_ns remote timestamp when response departed (`>= remote_recv_ns`)
         * @param local_recv local monotonic time when probe response was received
         * @return update status (`Accepted`, rejection reason, or `ResetReanchored`)
         * @details valid only when configured with `TICSyncMode::TwoWay`; returns
         *          `RejectedNonMonotonic` if called in `OneWay` mode
         */
        [[nodiscard]] TICSyncUpdateStatus updateTwoWay(
            osal::MonotonicTimePoint local_send,
            std::int64_t remote_recv_ns,
            std::int64_t remote_send_ns,
            osal::MonotonicTimePoint local_recv
        ) noexcept;

        /***
         * @brief incorporate a unidirectional passive observation `(remote_ns, local_recv)`
         * @param remote_ns remote timestamp attached to the received frame (nanoseconds)
         * @param local_recv local monotonic timestamp captured when the frame arrived
         * @return update status (`Accepted`, rejection reason, or `ResetReanchored`)
         * @details valid only when configured with `TICSyncMode::OneWay`; returns
         *          `RejectedNonMonotonic` if called in `TwoWay` mode
         */
        [[nodiscard]] TICSyncUpdateStatus
        updateOneWay(std::int64_t remote_ns, osal::MonotonicTimePoint local_recv) noexcept;

        /***
         * @brief map `remote_ns` into local `CLOCK_MONOTONIC` time whenever an anchor exists
         * @param remote_ns remote timestamp in nanoseconds
         * @return mapped `MonotonicTimePoint`, or `std::nullopt` when `Uninitialized`
         */
        [[nodiscard]] std::optional<osal::MonotonicTimePoint>
        tryMap(std::int64_t remote_ns) const noexcept;

        /***
         * @brief map `remote_ns` into local `CLOCK_MONOTONIC` time only when `Synced`
         * @param remote_ns remote timestamp in nanoseconds
         * @return mapped `MonotonicTimePoint`, or `std::nullopt` unless `state == Synced`
         */
        [[nodiscard]] std::optional<osal::MonotonicTimePoint>
        tryMapSynced(std::int64_t remote_ns) const noexcept;

        /***
         * @brief compute the deterministic two-way uncertainty half-bound at `remote_ns`
         * @param remote_ns query remote timestamp in nanoseconds
         * @return error half-bound in `TwoWay` mode, or `std::nullopt` in `OneWay` mode or when
         *         `Uninitialized`
         */
        [[nodiscard]] std::optional<osal::Duration>
        tryGetUncertaintyAt(std::int64_t remote_ns) const noexcept;

        /***
         * @brief export a trivially copyable POD snapshot of the current clock mapping
         */
        [[nodiscard]] TICSyncSnapshot getSnapshot() const noexcept;

        /***
         * @brief get the active configuration option struct
         */
        [[nodiscard]] const TICSyncOption& getOption() const noexcept;

        /***
         * @brief update the calibrated constant physical delay subtracted during mapping
         * @param delay non-negative fixed latency (`>= 0`)
         * @throw std::invalid_argument if `delay < Duration::zero()`
         */
        void setFixedDelay(osal::Duration delay);

        /***
         * @brief get configured synchronization mode
         */
        [[nodiscard]] TICSyncMode getMode() const noexcept;

        /***
         * @brief get current convergence state
         */
        [[nodiscard]] TICSyncState getState() const noexcept;

        /***
         * @brief check whether the estimator is currently in `TICSyncState::Synced`
         */
        [[nodiscard]] bool isSynced() const noexcept;

        /***
         * @brief get estimated clock rate ratio `alpha = 1.0 + skew_residual`
         */
        [[nodiscard]] double getSkew() const noexcept;

        /***
         * @brief get estimated clock frequency skew in parts per million
         */
        [[nodiscard]] double getSkewPPM() const noexcept;

        /***
         * @brief get net round-trip time of the latest accepted `TwoWay` probe
         */
        [[nodiscard]] std::optional<osal::Duration> getLastRTT() const noexcept;

        /***
         * @brief get observed excess receive delay relative to the minimum-delay envelope on the
         *        latest accepted `OneWay` sample
         */
        [[nodiscard]] std::optional<osal::Duration> getLastResidual() const noexcept;

        /***
         * @brief get active vertex count in the upper-bound convex hull
         */
        [[nodiscard]] std::size_t getUpperHullSize() const noexcept;

        /***
         * @brief get active vertex count in the lower-bound convex hull (`0` in `OneWay` mode)
         */
        [[nodiscard]] std::size_t getLowerHullSize() const noexcept;

        /***
         * @brief get cumulative diagnostic counters
         */
        [[nodiscard]] TICSyncStats getStats() const noexcept;

        /***
         * @brief zero cumulative diagnostic counters without clearing synchronization state
         */
        void resetStats() noexcept;

    private:
        struct point_t {
            double x { 0.0 };
            double y { 0.0 };
        };

        struct hull_deque_t {
            std::array<point_t, Capacity> ring {};
            std::size_t head { 0U };
            std::size_t count { 0U };

            [[nodiscard]] bool empty() const noexcept;
            [[nodiscard]] bool full() const noexcept;
            [[nodiscard]] std::size_t size() const noexcept;
            void clear() noexcept;
            [[nodiscard]] const point_t& operator[](std::size_t idx) const noexcept;
            [[nodiscard]] point_t& operator[](std::size_t idx) noexcept;
            [[nodiscard]] const point_t& front() const noexcept;
            [[nodiscard]] const point_t& back() const noexcept;
            void pushBack(point_t pt) noexcept;
            void popBack() noexcept;
            void popFront() noexcept;
        };

        struct corridor_solution_t {
            double skew_residual { 0.0 };
            double offset_ns { 0.0 };
            double skew_bound { 0.0 };
            double mid_delta_ns { 0.0 };
            double uncertainty_ns { 0.0 };
        };

        static void validateOption(const TICSyncOption& option);
        [[nodiscard]] static double cross(point_t a, point_t b, point_t c) noexcept;
        template<bool IsUpper>
        [[nodiscard]] static std::uint64_t pushHullBound(hull_deque_t& hull, point_t pt) noexcept;
        [[nodiscard]] static std::uint64_t
        pruneOlderThan(hull_deque_t& hull, double min_x) noexcept;
        template<bool IsUpper>
        [[nodiscard]] static double
        evalBetaBound(const hull_deque_t& hull, double gamma) noexcept;
        [[nodiscard]] double getMaxSkewRatio() const noexcept;
        [[nodiscard]] double getStageStartSpanNs() const noexcept;
        [[nodiscard]] double getActiveMinX() const noexcept;
        [[nodiscard]] double getActiveMaxX() const noexcept;
        void clearHulls() noexcept;
        void commitAnchorCommon(bool is_reset) noexcept;
        [[nodiscard]] bool solveTwoWayCorridor(
            const hull_deque_t& upper,
            const hull_deque_t& lower,
            corridor_solution_t& out
        ) const noexcept;
        void solveOneWayEnvelope(
            const hull_deque_t& upper,
            corridor_solution_t& out
        ) const noexcept;
        void anchorTwoWay(
            std::int64_t local_send_ns,
            std::int64_t remote_recv_ns,
            std::int64_t remote_send_ns,
            std::int64_t local_recv_ns,
            std::int64_t net_rtt_ns,
            bool is_reset
        ) noexcept;
        void anchorOneWay(
            std::int64_t remote_ns,
            std::int64_t local_recv_ns,
            bool is_reset
        ) noexcept;
        void maybeRecenter() noexcept;
        void commitSolution(const corridor_solution_t& sol) noexcept;
        template<typename ReanchorFn>
        [[nodiscard]] TICSyncUpdateStatus reanchorOrReject(
            std::uint64_t& counter,
            TICSyncUpdateStatus reject_status,
            ReanchorFn&& reanchor
        ) noexcept;

        TICSyncOption option_ {};
        TICSyncSnapshot snapshot_ {};
        TICSyncStats stats_ {};
        hull_deque_t upper_hull_ {};
        hull_deque_t lower_hull_ {};
        hull_deque_t stage_upper_ {};
        hull_deque_t stage_lower_ {};
        std::int64_t last_remote_ns_ { 0LL };
        std::int64_t last_metric_ns_ { -1LL };
        std::uint32_t consecutive_violations_ { 0U };
    };

} // namespace comm

using comm::CounterUnwrapper;
using comm::TICSync;
using comm::TICSyncMode;
using comm::TICSyncOption;
using comm::TICSyncSnapshot;
using comm::TICSyncState;
using comm::TICSyncStats;
using comm::TICSyncUpdateStatus;
using comm::toString;
} // namespace mar

#include "miniawarch/impl/comm/ticsync_impl.hpp"

#endif //! COMM__TICSYNC_HPP
