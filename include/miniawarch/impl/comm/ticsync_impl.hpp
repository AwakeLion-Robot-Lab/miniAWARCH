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

#ifndef IMPL__COMM__TICSYNC_IMPL_HPP
#define IMPL__COMM__TICSYNC_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/ticsync.hpp"

namespace mar {
namespace comm {
    namespace details {
        inline constexpr double kTICSyncMaxSkewPPMLimit = 50'000.0;
        inline constexpr double kTICSyncFeasibilityEpsNs = 1.0e-6;
        inline constexpr double kTICSyncRecenterThresholdNs = 3.6e12;
        inline constexpr double kTICSyncMinInt64AsDouble = -9223372036854775808.0;
        inline constexpr double kTICSyncMaxInt64AsDouble = 9223372036854774784.0;

        [[nodiscard]] inline std::int64_t roundDoubleToI64(double value) noexcept
        {
            if (!std::isfinite(value))
            {
                return 0LL;
            }
            if (value >= kTICSyncMaxInt64AsDouble)
            {
                return std::numeric_limits<std::int64_t>::max();
            }
            if (value <= kTICSyncMinInt64AsDouble)
            {
                return std::numeric_limits<std::int64_t>::min();
            }
            return static_cast<std::int64_t>(std::llround(value));
        }

        [[nodiscard]] inline std::int64_t ceilNonNegativeToI64(double value) noexcept
        {
            if (!std::isfinite(value) || value <= 0.0)
            {
                return 0LL;
            }
            if (value >= kTICSyncMaxInt64AsDouble)
            {
                return std::numeric_limits<std::int64_t>::max();
            }
            return static_cast<std::int64_t>(std::ceil(value));
        }
    } // namespace details

    inline constexpr std::string_view toString(TICSyncMode mode) noexcept
    {
        switch (mode)
        {
            case TICSyncMode::TwoWay:
                return "TwoWay";
            case TICSyncMode::OneWay:
                return "OneWay";
        }
        return "Unknown";
    }

    inline constexpr std::string_view toString(TICSyncState state) noexcept
    {
        switch (state)
        {
            case TICSyncState::Uninitialized:
                return "Uninitialized";
            case TICSyncState::Converging:
                return "Converging";
            case TICSyncState::Synced:
                return "Synced";
            case TICSyncState::Degraded:
                return "Degraded";
        }
        return "Unknown";
    }

    inline constexpr std::string_view toString(TICSyncUpdateStatus status) noexcept
    {
        switch (status)
        {
            case TICSyncUpdateStatus::Accepted:
                return "Accepted";
            case TICSyncUpdateStatus::RejectedNonMonotonic:
                return "RejectedNonMonotonic";
            case TICSyncUpdateStatus::RejectedRTT:
                return "RejectedRTT";
            case TICSyncUpdateStatus::RejectedSkew:
                return "RejectedSkew";
            case TICSyncUpdateStatus::ResetReanchored:
                return "ResetReanchored";
        }
        return "Unknown";
    }

    inline constexpr bool TICSyncSnapshot::isReady() const noexcept
    {
        return state != TICSyncState::Uninitialized;
    }

    inline constexpr bool TICSyncSnapshot::isSynced() const noexcept
    {
        return state == TICSyncState::Synced;
    }

    inline constexpr double TICSyncSnapshot::getSkew() const noexcept
    {
        return 1.0 + skew_residual;
    }

    inline constexpr double TICSyncSnapshot::getSkewPPM() const noexcept
    {
        return skew_residual * 1.0e6;
    }

    inline std::optional<osal::MonotonicTimePoint>
    TICSyncSnapshot::tryMap(std::int64_t remote_ns) const noexcept
    {
        if (!isReady())
        {
            return std::nullopt;
        }
        const std::int64_t delta_remote = osal::details::saturatingSub(remote_ns, ref_remote_ns);
        const double residual_d = skew_residual * static_cast<double>(delta_remote) + offset_ns;
        const std::int64_t residual_ns = details::roundDoubleToI64(residual_d);
        const std::int64_t base_ns = osal::details::saturatingAdd(ref_local_ns, delta_remote);
        const std::int64_t shifted_ns = osal::details::saturatingAdd(base_ns, residual_ns);
        const std::int64_t final_ns = osal::details::saturatingSub(shifted_ns, fixed_delay_ns);
        return osal::MonotonicTimePoint::fromNanoseconds(final_ns);
    }

    inline std::optional<osal::MonotonicTimePoint>
    TICSyncSnapshot::tryMapSynced(std::int64_t remote_ns) const noexcept
    {
        if (!isSynced())
        {
            return std::nullopt;
        }
        return tryMap(remote_ns);
    }

    inline std::optional<osal::Duration>
    TICSyncSnapshot::tryGetUncertaintyAt(std::int64_t remote_ns) const noexcept
    {
        if (!isReady() || mode != TICSyncMode::TwoWay)
        {
            return std::nullopt;
        }
        const std::int64_t mid_remote_ns =
            osal::details::saturatingAdd(ref_remote_ns, mid_delta_ns);
        const std::int64_t dist_signed = osal::details::saturatingSub(remote_ns, mid_remote_ns);
        const double dist_abs = std::abs(static_cast<double>(dist_signed));
        const std::int64_t extrap_ns = details::ceilNonNegativeToI64(dist_abs * skew_bound);
        const std::int64_t total_ns = osal::details::saturatingAdd(uncertainty_ns, extrap_ns);
        return osal::Duration::fromNanoseconds(total_ns);
    }

    template<std::unsigned_integral UintT>
        requires(!std::same_as<UintT, bool> && sizeof(UintT) <= sizeof(std::uint32_t))
    inline constexpr std::int64_t CounterUnwrapper<UintT>::unwrap(UintT raw) noexcept
    {
        using SignedT = std::make_signed_t<UintT>;
        if (!initialized_)
        {
            initialized_ = true;
            last_raw_ = raw;
            high_water_ = static_cast<std::int64_t>(raw);
            return high_water_;
        }
        const UintT unsigned_diff = static_cast<UintT>(raw - last_raw_);
        const SignedT signed_diff = static_cast<SignedT>(unsigned_diff);
        if (signed_diff >= 0)
        {
            if (raw < last_raw_)
            {
                ++wrap_count_;
            }
            high_water_ =
                osal::details::saturatingAdd(high_water_, static_cast<std::int64_t>(signed_diff));
            last_raw_ = raw;
            return high_water_;
        }
        return osal::details::saturatingAdd(high_water_, static_cast<std::int64_t>(signed_diff));
    }

    template<std::unsigned_integral UintT>
        requires(!std::same_as<UintT, bool> && sizeof(UintT) <= sizeof(std::uint32_t))
    inline constexpr void CounterUnwrapper<UintT>::reset() noexcept
    {
        high_water_ = 0LL;
        wrap_count_ = 0ULL;
        last_raw_ = static_cast<UintT>(0U);
        initialized_ = false;
    }

    template<std::unsigned_integral UintT>
        requires(!std::same_as<UintT, bool> && sizeof(UintT) <= sizeof(std::uint32_t))
    inline constexpr bool CounterUnwrapper<UintT>::isInitialized() const noexcept
    {
        return initialized_;
    }

    template<std::unsigned_integral UintT>
        requires(!std::same_as<UintT, bool> && sizeof(UintT) <= sizeof(std::uint32_t))
    inline constexpr std::uint64_t CounterUnwrapper<UintT>::getWrapCount() const noexcept
    {
        return wrap_count_;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline bool TICSync<Capacity>::hull_deque_t::empty() const noexcept
    {
        return count == 0U;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline bool TICSync<Capacity>::hull_deque_t::full() const noexcept
    {
        return count == Capacity;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::size_t TICSync<Capacity>::hull_deque_t::size() const noexcept
    {
        return count;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::hull_deque_t::clear() noexcept
    {
        head = 0U;
        count = 0U;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline const typename TICSync<Capacity>::point_t&
    TICSync<Capacity>::hull_deque_t::operator[](std::size_t idx) const noexcept
    {
        return ring[(head + idx) % Capacity];
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline typename TICSync<Capacity>::point_t&
    TICSync<Capacity>::hull_deque_t::operator[](std::size_t idx) noexcept
    {
        return ring[(head + idx) % Capacity];
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline const typename TICSync<Capacity>::point_t&
    TICSync<Capacity>::hull_deque_t::front() const noexcept
    {
        return ring[head];
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline const typename TICSync<Capacity>::point_t&
    TICSync<Capacity>::hull_deque_t::back() const noexcept
    {
        return ring[(head + count - 1U) % Capacity];
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::hull_deque_t::pushBack(point_t pt) noexcept
    {
        ring[(head + count) % Capacity] = pt;
        ++count;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::hull_deque_t::popBack() noexcept
    {
        --count;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::hull_deque_t::popFront() noexcept
    {
        head = (head + 1U) % Capacity;
        --count;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::validateOption(const TICSyncOption& option)
    {
        if (option.mode != TICSyncMode::TwoWay && option.mode != TICSyncMode::OneWay)
        {
            throw std::invalid_argument("TICSync: invalid synchronization mode");
        }
        if (option.window <= osal::Duration::zero())
        {
            throw std::invalid_argument("TICSync: window must be strictly positive");
        }
        if (option.min_span < osal::Duration::zero() || option.min_span > option.window)
        {
            throw std::invalid_argument("TICSync: min_span must satisfy 0 <= min_span <= window");
        }
        if (option.max_rtt <= osal::Duration::zero())
        {
            throw std::invalid_argument("TICSync: max_rtt must be strictly positive");
        }
        if (option.fixed_delay < osal::Duration::zero())
        {
            throw std::invalid_argument("TICSync: fixed_delay must be non-negative");
        }
        if (option.one_way_reset_jump <= osal::Duration::zero())
        {
            throw std::invalid_argument("TICSync: one_way_reset_jump must be strictly positive");
        }
        if (!std::isfinite(option.max_skew_ppm) || option.max_skew_ppm <= 0.0
            || option.max_skew_ppm > details::kTICSyncMaxSkewPPMLimit)
        {
            throw std::invalid_argument(
                "TICSync: max_skew_ppm must be finite and within (0, 50000]"
            );
        }
        if (option.min_samples < 2U)
        {
            throw std::invalid_argument("TICSync: min_samples must be at least 2");
        }
        if (option.max_consecutive_violations == 0U)
        {
            throw std::invalid_argument(
                "TICSync: max_consecutive_violations must be at least 1"
            );
        }
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSync<Capacity>::TICSync(const TICSyncOption& option): option_(option)
    {
        validateOption(option_);
        snapshot_.mode = option_.mode;
        snapshot_.fixed_delay_ns = option_.fixed_delay.nanoseconds();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::clearHulls() noexcept
    {
        upper_hull_.clear();
        lower_hull_.clear();
        stage_upper_.clear();
        stage_lower_.clear();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::commitAnchorCommon(bool is_reset) noexcept
    {
        if (is_reset)
        {
            ++snapshot_.reset_count;
            ++stats_.reset_count;
        }
        snapshot_.skew_residual = 0.0;
        snapshot_.mid_delta_ns = 0LL;
        snapshot_.sample_count = 1ULL;
        snapshot_.state = TICSyncState::Converging;
        consecutive_violations_ = 0U;
        ++stats_.accepted_count;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::reset() noexcept
    {
        clearHulls();
        const std::uint64_t saved_resets = snapshot_.reset_count;
        snapshot_ = TICSyncSnapshot {};
        snapshot_.mode = option_.mode;
        snapshot_.fixed_delay_ns = option_.fixed_delay.nanoseconds();
        snapshot_.reset_count = saved_resets;
        last_remote_ns_ = 0LL;
        last_metric_ns_ = -1LL;
        consecutive_violations_ = 0U;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline double TICSync<Capacity>::cross(point_t a, point_t b, point_t c) noexcept
    {
        return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    template<bool IsUpper>
    inline std::uint64_t TICSync<Capacity>::pushHullBound(hull_deque_t& hull, point_t pt) noexcept
    {
        if (!hull.empty() && pt.x == hull.back().x)
        {
            const bool dominated = IsUpper ? (pt.y >= hull.back().y) : (pt.y <= hull.back().y);
            if (dominated)
            {
                return 0ULL;
            }
            hull.popBack();
        }
        while (hull.size() >= 2U)
        {
            const double turn = cross(hull[hull.size() - 2U], hull.back(), pt);
            const bool non_convex = IsUpper ? (turn <= 0.0) : (turn >= 0.0);
            if (!non_convex)
            {
                break;
            }
            hull.popBack();
        }
        std::uint64_t evicted = 0ULL;
        if (hull.full())
        {
            hull.popFront();
            evicted = 1ULL;
        }
        hull.pushBack(pt);
        return evicted;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::uint64_t
    TICSync<Capacity>::pruneOlderThan(hull_deque_t& hull, double min_x) noexcept
    {
        std::uint64_t evicted = 0ULL;
        while (hull.size() > 1U && hull.front().x < min_x)
        {
            hull.popFront();
            ++evicted;
        }
        return evicted;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    template<bool IsUpper>
    inline double TICSync<Capacity>::evalBetaBound(const hull_deque_t& hull, double gamma) noexcept
    {
        double best = hull[0U].y - gamma * hull[0U].x;
        for (std::size_t i = 1U; i < hull.size(); ++i)
        {
            const double val = hull[i].y - gamma * hull[i].x;
            if constexpr (IsUpper)
            {
                if (val < best)
                {
                    best = val;
                }
            }
            else
            {
                if (val > best)
                {
                    best = val;
                }
            }
        }
        return best;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline double TICSync<Capacity>::getMaxSkewRatio() const noexcept
    {
        return option_.max_skew_ppm * 1.0e-6;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline double TICSync<Capacity>::getStageStartSpanNs() const noexcept
    {
        const double window_ns = static_cast<double>(option_.window.nanoseconds());
        const double min_span_ns = static_cast<double>(option_.min_span.nanoseconds());
        const double target = std::min(0.5 * window_ns, window_ns - min_span_ns);
        return std::max(0.1 * window_ns, target);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline double TICSync<Capacity>::getActiveMinX() const noexcept
    {
        return lower_hull_.empty() ? upper_hull_.front().x
                                   : std::min(upper_hull_.front().x, lower_hull_.front().x);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline double TICSync<Capacity>::getActiveMaxX() const noexcept
    {
        return lower_hull_.empty() ? upper_hull_.back().x
                                   : std::max(upper_hull_.back().x, lower_hull_.back().x);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline bool TICSync<Capacity>::solveTwoWayCorridor(
        const hull_deque_t& upper,
        const hull_deque_t& lower,
        corridor_solution_t& out
    ) const noexcept
    {
        if (upper.empty() || lower.empty())
        {
            return false;
        }
        const double max_gamma = getMaxSkewRatio();
        constexpr std::size_t kMaxBreaks = 2U * Capacity + 3U;
        std::array<double, kMaxBreaks> breaks {};
        std::size_t n_breaks = 0U;

        breaks[n_breaks++] = -max_gamma;
        breaks[n_breaks++] = 0.0;
        breaks[n_breaks++] = max_gamma;

        auto collectEdgeSlopes = [&](const hull_deque_t& hull) noexcept {
            for (std::size_t i = 0U; i + 1U < hull.size(); ++i)
            {
                const double dx = hull[i + 1U].x - hull[i].x;
                if (dx > 0.0)
                {
                    const double slope = (hull[i + 1U].y - hull[i].y) / dx;
                    if (std::isfinite(slope) && slope > -max_gamma && slope < max_gamma)
                    {
                        breaks[n_breaks++] = slope;
                    }
                }
            }
        };
        collectEdgeSlopes(upper);
        collectEdgeSlopes(lower);

        std::sort(breaks.begin(), breaks.begin() + static_cast<std::ptrdiff_t>(n_breaks));
        auto end_it =
            std::unique(breaks.begin(), breaks.begin() + static_cast<std::ptrdiff_t>(n_breaks));
        n_breaks = static_cast<std::size_t>(end_it - breaks.begin());

        std::array<double, kMaxBreaks> widths {};
        double best_width = -std::numeric_limits<double>::infinity();
        for (std::size_t k = 0U; k < n_breaks; ++k)
        {
            const double w =
                evalBetaBound<true>(upper, breaks[k]) - evalBetaBound<false>(lower, breaks[k]);
            widths[k] = w;
            if (w > best_width)
            {
                best_width = w;
            }
        }
        if (best_width < -details::kTICSyncFeasibilityEpsNs)
        {
            return false;
        }

        const double plateau_tol = std::max(1.0e-6, std::abs(best_width) * 1.0e-12);
        std::size_t k_first = 0U;
        while (k_first < n_breaks && widths[k_first] < best_width - plateau_tol)
        {
            ++k_first;
        }
        std::size_t k_last = n_breaks - 1U;
        while (k_last > k_first && widths[k_last] < best_width - plateau_tol)
        {
            --k_last;
        }

        const double hat_gamma = 0.5 * (breaks[k_first] + breaks[k_last]);
        const double b_hi = evalBetaBound<true>(upper, hat_gamma);
        const double b_lo = evalBetaBound<false>(lower, hat_gamma);
        const double hat_beta = 0.5 * (b_hi + b_lo);

        auto findFeasibleSlopeBound =
            [&](std::size_t edge_idx, std::size_t stop_idx, std::ptrdiff_t step) noexcept {
                double bound = breaks[edge_idx];
                if (widths[edge_idx] >= 0.0)
                {
                    return bound;
                }
                for (std::size_t k = edge_idx; k != stop_idx;
                     k = static_cast<std::size_t>(static_cast<std::ptrdiff_t>(k) + step))
                {
                    const std::size_t next =
                        static_cast<std::size_t>(static_cast<std::ptrdiff_t>(k) + step);
                    if (widths[k] < 0.0 && widths[next] >= -details::kTICSyncFeasibilityEpsNs)
                    {
                        const double denom = widths[next] - widths[k];
                        if (denom > 0.0)
                        {
                            const double t = std::clamp(-widths[k] / denom, 0.0, 1.0);
                            bound = breaks[k] + t * (breaks[next] - breaks[k]);
                        }
                        else
                        {
                            bound = breaks[next];
                        }
                        break;
                    }
                }
                return bound;
            };

        const double gamma_lo = findFeasibleSlopeBound(0U, k_first, 1);
        const double gamma_hi = findFeasibleSlopeBound(n_breaks - 1U, k_last, -1);

        const double min_x = std::min(upper.front().x, lower.front().x);
        const double max_x = std::max(upper.back().x, lower.back().x);
        const double x_mid = 0.5 * (min_x + max_x);
        const double y_hat_mid = hat_gamma * x_mid + hat_beta;

        double y_min_mid = y_hat_mid;
        double y_max_mid = y_hat_mid;
        auto includeFeasibleGamma = [&](double g) noexcept {
            const double y_hi = g * x_mid + evalBetaBound<true>(upper, g);
            const double y_lo = g * x_mid + evalBetaBound<false>(lower, g);
            if (y_hi > y_max_mid)
            {
                y_max_mid = y_hi;
            }
            if (y_lo < y_min_mid)
            {
                y_min_mid = y_lo;
            }
        };

        includeFeasibleGamma(gamma_lo);
        includeFeasibleGamma(gamma_hi);
        for (std::size_t k = 0U; k < n_breaks; ++k)
        {
            if (breaks[k] > gamma_lo && breaks[k] < gamma_hi)
            {
                includeFeasibleGamma(breaks[k]);
            }
        }

        out.skew_residual = hat_gamma;
        out.offset_ns = hat_beta;
        out.skew_bound = std::clamp(
            std::max(hat_gamma - gamma_lo, gamma_hi - hat_gamma),
            0.0,
            max_gamma
        );
        out.mid_delta_ns = x_mid;
        out.uncertainty_ns = std::max(y_max_mid - y_hat_mid, y_hat_mid - y_min_mid);
        return true;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::solveOneWayEnvelope(
        const hull_deque_t& upper,
        corridor_solution_t& out
    ) const noexcept
    {
        const double max_gamma = getMaxSkewRatio();
        double hat_gamma = 0.0;

        if (upper.size() >= 2U)
        {
            double best_valid_span = -1.0;
            double best_valid_slope = 0.0;
            double best_any_span = -1.0;
            double best_any_slope = 0.0;
            for (std::size_t i = 0U; i + 1U < upper.size(); ++i)
            {
                const double dx = upper[i + 1U].x - upper[i].x;
                if (dx <= 0.0)
                {
                    continue;
                }
                const double slope = (upper[i + 1U].y - upper[i].y) / dx;
                if (!std::isfinite(slope))
                {
                    continue;
                }
                if (dx > best_any_span)
                {
                    best_any_span = dx;
                    best_any_slope = slope;
                }
                if (std::abs(slope) <= max_gamma && dx > best_valid_span)
                {
                    best_valid_span = dx;
                    best_valid_slope = slope;
                }
            }
            if (best_valid_span > 0.0)
            {
                hat_gamma = best_valid_slope;
            }
            else if (best_any_span > 0.0)
            {
                hat_gamma = std::clamp(best_any_slope, -max_gamma, max_gamma);
            }
        }

        out.skew_residual = hat_gamma;
        out.offset_ns = evalBetaBound<true>(upper, hat_gamma);
        out.skew_bound = 0.0;
        out.mid_delta_ns = 0.5 * (upper.front().x + upper.back().x);
        out.uncertainty_ns = 0.0;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::anchorTwoWay(
        std::int64_t local_send_ns,
        std::int64_t remote_recv_ns,
        std::int64_t remote_send_ns,
        std::int64_t local_recv_ns,
        std::int64_t net_rtt_ns,
        bool is_reset
    ) noexcept
    {
        clearHulls();

        const std::int64_t proc_ns = osal::details::saturatingSub(remote_send_ns, remote_recv_ns);
        const std::int64_t rtt_total_ns =
            osal::details::saturatingSub(local_recv_ns, local_send_ns);

        const std::int64_t ref_remote = osal::details::saturatingAdd(remote_recv_ns, proc_ns / 2LL);
        const std::int64_t ref_local =
            osal::details::saturatingAdd(local_send_ns, rtt_total_ns / 2LL);

        const double x_rx =
            static_cast<double>(osal::details::saturatingSub(remote_recv_ns, ref_remote));
        const double x_tx =
            static_cast<double>(osal::details::saturatingSub(remote_send_ns, ref_remote));
        const double l_val =
            static_cast<double>(osal::details::saturatingSub(local_send_ns, ref_local)) - x_rx;
        const double u_val =
            static_cast<double>(osal::details::saturatingSub(local_recv_ns, ref_local)) - x_tx;

        upper_hull_.pushBack(point_t { x_tx, u_val });
        lower_hull_.pushBack(point_t { x_rx, l_val });

        snapshot_.ref_remote_ns = ref_remote;
        snapshot_.ref_local_ns = ref_local;
        snapshot_.offset_ns = 0.5 * (u_val + l_val);
        snapshot_.skew_bound = getMaxSkewRatio();
        snapshot_.uncertainty_ns = details::ceilNonNegativeToI64(0.5 * (u_val - l_val));
        last_remote_ns_ = remote_send_ns;
        last_metric_ns_ = net_rtt_ns;
        commitAnchorCommon(is_reset);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::anchorOneWay(
        std::int64_t remote_ns,
        std::int64_t local_recv_ns,
        bool is_reset
    ) noexcept
    {
        clearHulls();
        upper_hull_.pushBack(point_t { 0.0, 0.0 });

        snapshot_.ref_remote_ns = remote_ns;
        snapshot_.ref_local_ns = local_recv_ns;
        snapshot_.offset_ns = 0.0;
        snapshot_.skew_bound = 0.0;
        snapshot_.uncertainty_ns = 0LL;
        last_remote_ns_ = remote_ns;
        last_metric_ns_ = 0LL;
        commitAnchorCommon(is_reset);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::maybeRecenter() noexcept
    {
        if (upper_hull_.empty())
        {
            return;
        }
        const double front_x = getActiveMinX();
        if (std::abs(front_x) < details::kTICSyncRecenterThresholdNs)
        {
            return;
        }

        const std::int64_t shift_x = details::roundDoubleToI64(front_x);
        const std::int64_t shift_y = details::roundDoubleToI64(
            snapshot_.skew_residual * static_cast<double>(shift_x) + snapshot_.offset_ns
        );
        const double shift_x_d = static_cast<double>(shift_x);
        const double shift_y_d = static_cast<double>(shift_y);

        for (hull_deque_t* hull : { &upper_hull_, &lower_hull_, &stage_upper_, &stage_lower_ })
        {
            for (std::size_t i = 0U; i < hull->size(); ++i)
            {
                (*hull)[i].x -= shift_x_d;
                (*hull)[i].y -= shift_y_d;
            }
        }
        snapshot_.ref_remote_ns = osal::details::saturatingAdd(snapshot_.ref_remote_ns, shift_x);
        snapshot_.ref_local_ns = osal::details::saturatingAdd(
            osal::details::saturatingAdd(snapshot_.ref_local_ns, shift_x),
            shift_y
        );
        snapshot_.offset_ns += snapshot_.skew_residual * shift_x_d - shift_y_d;
        snapshot_.mid_delta_ns = osal::details::saturatingSub(snapshot_.mid_delta_ns, shift_x);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::commitSolution(const corridor_solution_t& sol) noexcept
    {
        snapshot_.skew_residual = sol.skew_residual;
        snapshot_.offset_ns = sol.offset_ns;
        snapshot_.skew_bound = sol.skew_bound;
        snapshot_.mid_delta_ns = details::roundDoubleToI64(sol.mid_delta_ns);
        snapshot_.uncertainty_ns = details::ceilNonNegativeToI64(sol.uncertainty_ns);

        const double span_ns = getActiveMaxX() - getActiveMinX();
        if (snapshot_.sample_count >= option_.min_samples
            && span_ns >= static_cast<double>(option_.min_span.nanoseconds()))
        {
            snapshot_.state = TICSyncState::Synced;
        }
        else
        {
            snapshot_.state = TICSyncState::Converging;
        }
        maybeRecenter();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    template<typename ReanchorFn>
    inline TICSyncUpdateStatus TICSync<Capacity>::reanchorOrReject(
        std::uint64_t& counter,
        TICSyncUpdateStatus reject_status,
        ReanchorFn&& reanchor
    ) noexcept
    {
        ++consecutive_violations_;
        if (snapshot_.state == TICSyncState::Synced)
        {
            snapshot_.state = TICSyncState::Degraded;
        }
        if (consecutive_violations_ >= option_.max_consecutive_violations)
        {
            std::forward<ReanchorFn>(reanchor)();
            return TICSyncUpdateStatus::ResetReanchored;
        }
        ++counter;
        return reject_status;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSyncUpdateStatus TICSync<Capacity>::updateTwoWay(
        osal::MonotonicTimePoint local_send,
        std::int64_t remote_ns,
        osal::MonotonicTimePoint local_recv
    ) noexcept
    {
        return updateTwoWay(local_send, remote_ns, remote_ns, local_recv);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSyncUpdateStatus TICSync<Capacity>::updateTwoWay(
        osal::MonotonicTimePoint local_send,
        std::int64_t remote_recv_ns,
        std::int64_t remote_send_ns,
        osal::MonotonicTimePoint local_recv
    ) noexcept
    {
        if (option_.mode != TICSyncMode::TwoWay)
        {
            ++stats_.rejected_non_monotonic_count;
            return TICSyncUpdateStatus::RejectedNonMonotonic;
        }

        const std::int64_t send_ns = local_send.nanoseconds();
        const std::int64_t recv_ns = local_recv.nanoseconds();
        if (recv_ns < send_ns || remote_send_ns < remote_recv_ns)
        {
            ++stats_.rejected_non_monotonic_count;
            return TICSyncUpdateStatus::RejectedNonMonotonic;
        }

        const std::int64_t proc_ns = osal::details::saturatingSub(remote_send_ns, remote_recv_ns);
        const std::int64_t total_rtt_ns = osal::details::saturatingSub(recv_ns, send_ns);
        const double proc_min_local = static_cast<double>(proc_ns) * (1.0 - getMaxSkewRatio());
        if (static_cast<double>(total_rtt_ns) + details::kTICSyncFeasibilityEpsNs < proc_min_local)
        {
            ++stats_.rejected_rtt_count;
            return TICSyncUpdateStatus::RejectedRTT;
        }
        const std::int64_t net_rtt_ns =
            std::max<std::int64_t>(0LL, osal::details::saturatingSub(total_rtt_ns, proc_ns));
        if (net_rtt_ns > option_.max_rtt.nanoseconds())
        {
            ++stats_.rejected_rtt_count;
            return TICSyncUpdateStatus::RejectedRTT;
        }

        if (snapshot_.state == TICSyncState::Uninitialized)
        {
            anchorTwoWay(send_ns, remote_recv_ns, remote_send_ns, recv_ns, net_rtt_ns, false);
            return TICSyncUpdateStatus::Accepted;
        }

        auto reanchor = [&]() noexcept {
            anchorTwoWay(send_ns, remote_recv_ns, remote_send_ns, recv_ns, net_rtt_ns, true);
        };

        if (remote_recv_ns < last_remote_ns_)
        {
            return reanchorOrReject(
                stats_.rejected_non_monotonic_count,
                TICSyncUpdateStatus::RejectedNonMonotonic,
                reanchor
            );
        }

        const double window_ns = static_cast<double>(option_.window.nanoseconds());
        const double x_rx = static_cast<double>(
            osal::details::saturatingSub(remote_recv_ns, snapshot_.ref_remote_ns)
        );
        const double x_tx = static_cast<double>(
            osal::details::saturatingSub(remote_send_ns, snapshot_.ref_remote_ns)
        );

        if ((x_rx - upper_hull_.back().x) > window_ns)
        {
            reanchor();
            return TICSyncUpdateStatus::ResetReanchored;
        }

        const double l_val =
            static_cast<double>(osal::details::saturatingSub(send_ns, snapshot_.ref_local_ns))
            - x_rx;
        const double u_val =
            static_cast<double>(osal::details::saturatingSub(recv_ns, snapshot_.ref_local_ns))
            - x_tx;

        const bool rollover = (x_tx - getActiveMinX()) > window_ns && !stage_upper_.empty()
            && !stage_lower_.empty();

        hull_deque_t next_upper = rollover ? stage_upper_ : upper_hull_;
        hull_deque_t next_lower = rollover ? stage_lower_ : lower_hull_;
        std::uint64_t evicted =
            rollover ? static_cast<std::uint64_t>(upper_hull_.size() + lower_hull_.size()) : 0ULL;

        const double cutoff_x = x_tx - window_ns;
        evicted += pruneOlderThan(next_upper, cutoff_x);
        evicted += pruneOlderThan(next_lower, cutoff_x);
        evicted += pushHullBound<true>(next_upper, point_t { x_tx, u_val });
        evicted += pushHullBound<false>(next_lower, point_t { x_rx, l_val });

        corridor_solution_t sol {};
        bool feasible = solveTwoWayCorridor(next_upper, next_lower, sol);

        while (!feasible && (next_upper.size() > 2U || next_lower.size() > 2U))
        {
            const bool pop_upper = (next_upper.size() > 2U)
                && (next_lower.size() <= 2U || next_upper.front().x <= next_lower.front().x);
            if (pop_upper)
            {
                next_upper.popFront();
            }
            else
            {
                next_lower.popFront();
            }
            ++evicted;
            feasible = solveTwoWayCorridor(next_upper, next_lower, sol);
        }

        if (!feasible)
        {
            return reanchorOrReject(
                stats_.rejected_skew_count,
                TICSyncUpdateStatus::RejectedSkew,
                reanchor
            );
        }

        upper_hull_ = next_upper;
        lower_hull_ = next_lower;
        if (rollover)
        {
            stage_upper_.clear();
            stage_lower_.clear();
        }
        if (!stage_upper_.empty() || (x_tx - getActiveMinX()) >= getStageStartSpanNs())
        {
            (void)pruneOlderThan(stage_upper_, cutoff_x);
            (void)pruneOlderThan(stage_lower_, cutoff_x);
            (void)pushHullBound<true>(stage_upper_, point_t { x_tx, u_val });
            (void)pushHullBound<false>(stage_lower_, point_t { x_rx, l_val });
        }
        stats_.evicted_vertex_count += evicted;
        ++stats_.accepted_count;
        ++snapshot_.sample_count;
        last_remote_ns_ = remote_send_ns;
        last_metric_ns_ = net_rtt_ns;
        consecutive_violations_ = 0U;
        commitSolution(sol);
        return TICSyncUpdateStatus::Accepted;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSyncUpdateStatus TICSync<Capacity>::updateOneWay(
        std::int64_t remote_ns,
        osal::MonotonicTimePoint local_recv
    ) noexcept
    {
        if (option_.mode != TICSyncMode::OneWay)
        {
            ++stats_.rejected_non_monotonic_count;
            return TICSyncUpdateStatus::RejectedNonMonotonic;
        }

        const std::int64_t recv_ns = local_recv.nanoseconds();
        if (snapshot_.state == TICSyncState::Uninitialized)
        {
            anchorOneWay(remote_ns, recv_ns, false);
            return TICSyncUpdateStatus::Accepted;
        }

        auto reanchor = [&]() noexcept { anchorOneWay(remote_ns, recv_ns, true); };

        if (remote_ns < last_remote_ns_)
        {
            return reanchorOrReject(
                stats_.rejected_non_monotonic_count,
                TICSyncUpdateStatus::RejectedNonMonotonic,
                reanchor
            );
        }

        const double window_ns = static_cast<double>(option_.window.nanoseconds());
        const double x_new = static_cast<double>(
            osal::details::saturatingSub(remote_ns, snapshot_.ref_remote_ns)
        );
        if ((x_new - upper_hull_.back().x) > window_ns)
        {
            reanchor();
            return TICSyncUpdateStatus::ResetReanchored;
        }

        const double u_new =
            static_cast<double>(osal::details::saturatingSub(recv_ns, snapshot_.ref_local_ns))
            - x_new;

        if (snapshot_.state == TICSyncState::Synced || snapshot_.state == TICSyncState::Degraded)
        {
            const double predicted_y = snapshot_.skew_residual * x_new + snapshot_.offset_ns;
            const double jump_limit_ns =
                static_cast<double>(option_.one_way_reset_jump.nanoseconds());
            if ((predicted_y - u_new) > jump_limit_ns)
            {
                return reanchorOrReject(
                    stats_.rejected_skew_count,
                    TICSyncUpdateStatus::RejectedSkew,
                    reanchor
                );
            }
        }

        const double cutoff_x = x_new - window_ns;
        const bool rollover = (x_new - upper_hull_.front().x) > window_ns && !stage_upper_.empty();
        std::uint64_t evicted = 0ULL;
        if (rollover)
        {
            evicted += static_cast<std::uint64_t>(upper_hull_.size());
            upper_hull_ = stage_upper_;
            stage_upper_.clear();
        }
        evicted += pruneOlderThan(upper_hull_, cutoff_x);
        evicted += pushHullBound<true>(upper_hull_, point_t { x_new, u_new });
        if (!stage_upper_.empty() || (x_new - upper_hull_.front().x) >= getStageStartSpanNs())
        {
            (void)pruneOlderThan(stage_upper_, cutoff_x);
            (void)pushHullBound<true>(stage_upper_, point_t { x_new, u_new });
        }

        corridor_solution_t sol {};
        solveOneWayEnvelope(upper_hull_, sol);

        stats_.evicted_vertex_count += evicted;
        ++stats_.accepted_count;
        ++snapshot_.sample_count;
        last_remote_ns_ = remote_ns;
        const double residual_d =
            std::max(0.0, u_new - (sol.skew_residual * x_new + sol.offset_ns));
        last_metric_ns_ = details::roundDoubleToI64(residual_d);
        consecutive_violations_ = 0U;
        commitSolution(sol);
        return TICSyncUpdateStatus::Accepted;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::optional<osal::MonotonicTimePoint>
    TICSync<Capacity>::tryMap(std::int64_t remote_ns) const noexcept
    {
        return snapshot_.tryMap(remote_ns);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::optional<osal::MonotonicTimePoint>
    TICSync<Capacity>::tryMapSynced(std::int64_t remote_ns) const noexcept
    {
        return snapshot_.tryMapSynced(remote_ns);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::optional<osal::Duration>
    TICSync<Capacity>::tryGetUncertaintyAt(std::int64_t remote_ns) const noexcept
    {
        return snapshot_.tryGetUncertaintyAt(remote_ns);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSyncSnapshot TICSync<Capacity>::getSnapshot() const noexcept
    {
        return snapshot_;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline const TICSyncOption& TICSync<Capacity>::getOption() const noexcept
    {
        return option_;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::setFixedDelay(osal::Duration delay)
    {
        if (delay < osal::Duration::zero())
        {
            throw std::invalid_argument("TICSync::setFixedDelay: delay must be non-negative");
        }
        option_.fixed_delay = delay;
        snapshot_.fixed_delay_ns = delay.nanoseconds();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSyncMode TICSync<Capacity>::getMode() const noexcept
    {
        return option_.mode;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSyncState TICSync<Capacity>::getState() const noexcept
    {
        return snapshot_.state;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline bool TICSync<Capacity>::isSynced() const noexcept
    {
        return snapshot_.isSynced();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline double TICSync<Capacity>::getSkew() const noexcept
    {
        return snapshot_.getSkew();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline double TICSync<Capacity>::getSkewPPM() const noexcept
    {
        return snapshot_.getSkewPPM();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::optional<osal::Duration> TICSync<Capacity>::getLastRTT() const noexcept
    {
        if (option_.mode != TICSyncMode::TwoWay || last_metric_ns_ < 0LL)
        {
            return std::nullopt;
        }
        return osal::Duration::fromNanoseconds(last_metric_ns_);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::optional<osal::Duration> TICSync<Capacity>::getLastResidual() const noexcept
    {
        if (option_.mode != TICSyncMode::OneWay || last_metric_ns_ < 0LL)
        {
            return std::nullopt;
        }
        return osal::Duration::fromNanoseconds(last_metric_ns_);
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::size_t TICSync<Capacity>::getUpperHullSize() const noexcept
    {
        return upper_hull_.size();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline std::size_t TICSync<Capacity>::getLowerHullSize() const noexcept
    {
        return lower_hull_.size();
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline TICSyncStats TICSync<Capacity>::getStats() const noexcept
    {
        return stats_;
    }

    template<std::size_t Capacity>
        requires(Capacity >= 4U)
    inline void TICSync<Capacity>::resetStats() noexcept
    {
        stats_ = TICSyncStats {};
    }

} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__TICSYNC_IMPL_HPP
