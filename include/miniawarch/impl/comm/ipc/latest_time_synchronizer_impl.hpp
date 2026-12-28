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

#ifndef IMPL__COMM__IPC__LATEST_TIME_SYNCHRONIZER_IMPL_HPP
#define IMPL__COMM__IPC__LATEST_TIME_SYNCHRONIZER_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/osal/time.hpp"

namespace mar {
namespace comm {
    namespace ipc {
        template<typename... MsgTs>
        template<typename MsgT>
        inline void LatestTimeSynchronizer<MsgTs...>::channel_slot_t<MsgT>::clear() noexcept
        {
            msg.reset();
            timestamp_ns = 0;
            consumed = false;
            dropped = 0;
            out_of_order = 0;
            expired = 0;
        }

        template<typename... MsgTs>
        template<typename MsgT>
        inline void LatestTimeSynchronizer<MsgTs...>::channel_slot_t<MsgT>::finishBatch() noexcept
        {
            if constexpr (comm::details::HasPoolSlotCountCpt<MsgT>)
            {
                if (msg && msg->getPoolSlotCount() <= 2U)
                {
                    if (!consumed)
                    {
                        ++dropped;
                    }
                    msg.reset();
                }
            }
        }

        template<typename... MsgTs>
        template<typename MsgT>
        inline bool LatestTimeSynchronizer<MsgTs...>::channel_slot_t<MsgT>::pruneIfExpired(
            std::int64_t now_ns,
            osal::Duration max_age
        ) noexcept
        {
            if (msg.has_value() && max_age < osal::Duration::max()
                && Base::nonNegativeDiffNs(now_ns, timestamp_ns)
                    > static_cast<std::uint64_t>(max_age.nanoseconds()))
            {
                msg.reset();
                consumed = false;
                ++expired;
                return true;
            }
            return false;
        }

        template<typename... MsgTs>
        inline bool LatestTimeSynchronizer<MsgTs...>::rate_state_t::computeHz(
            std::int64_t now_ns,
            const RateOption& opt
        ) noexcept
        {
            if (now_ns <= prev_ns)
            {
                return false;
            }

            const std::uint64_t diff_ns = Base::nonNegativeDiffNs(now_ns, prev_ns);
            const double period = static_cast<double>(diff_ns) * 1e-9;
            const double inst_hz = 1.0 / period;
            const double delta = std::abs(hz - inst_hz);
            const double margin =
                opt.rate_step_change_margin_factor * std::max(error, opt.min_rate_error_ratio * hz);
            if (hz == 0.0 || (has_error && delta > margin))
            {
                hz = inst_hz;
                error = 0.0;
                has_error = false;
            }
            else
            {
                error = has_error
                    ? opt.error_ema_alpha * delta + (1.0 - opt.error_ema_alpha) * error
                    : delta;
                has_error = true;
                hz = opt.rate_ema_alpha * inst_hz + (1.0 - opt.rate_ema_alpha) * hz;
            }

            prev_ns = now_ns;
            return true;
        }

        template<typename... MsgTs>
        inline bool LatestTimeSynchronizer<MsgTs...>::rate_state_t::isLate(
            std::int64_t now_ns,
            const RateOption& opt
        ) const noexcept
        {
            if (!initialized || now_ns <= prev_ns)
            {
                return false;
            }

            const std::uint64_t elapsed_ns = Base::nonNegativeDiffNs(now_ns, prev_ns);
            if (opt.pivot_timeout < osal::Duration::max()
                && elapsed_ns > static_cast<std::uint64_t>(opt.pivot_timeout.nanoseconds()))
            {
                return true;
            }

            if (hz <= 0.0) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }

            double period_mult = opt.min_late_period_factor;
            if (error > 0.0)
            {
                const double margin_hz = opt.rate_step_change_margin_factor * error;
                if (margin_hz < hz)
                {
                    period_mult = std::clamp(
                        hz / (hz - margin_hz),
                        opt.min_late_period_factor,
                        opt.max_late_period_factor
                    );
                }
                else
                {
                    period_mult = opt.max_late_period_factor;
                }
            }

            const double elapsed_s = static_cast<double>(elapsed_ns) * 1e-9;
            return elapsed_s > (period_mult / hz);
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::validateRateOption(const RateOption& option)
        {
            if (!std::isfinite(option.rate_ema_alpha) || option.rate_ema_alpha <= 0.0
                || option.rate_ema_alpha > 1.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: rate_ema_alpha must be in (0.0, 1.0]"
                );
            }
            if (!std::isfinite(option.error_ema_alpha) || option.error_ema_alpha <= 0.0
                || option.error_ema_alpha > 1.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: error_ema_alpha must be in (0.0, 1.0]"
                );
            }
            if (!std::isfinite(option.rate_step_change_margin_factor)
                || option.rate_step_change_margin_factor <= 0.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: rate_step_change_margin_factor must be > 0.0"
                );
            }
            if (!std::isfinite(option.min_late_period_factor)
                || option.min_late_period_factor <= 1.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: min_late_period_factor must be > 1.0"
                );
            }
            if (!std::isfinite(option.max_late_period_factor)
                || option.max_late_period_factor < option.min_late_period_factor)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: max_late_period_factor must be >= "
                    "min_late_period_factor"
                );
            }
            if (!std::isfinite(option.min_rate_error_ratio) || option.min_rate_error_ratio < 0.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: min_rate_error_ratio must be >= 0.0"
                );
            }
            if (option.pivot_timeout <= osal::Duration::zero())
            {
                throw std::invalid_argument("LatestTimeSynchronizer: pivot_timeout must be > 0");
            }
            if (option.max_age < osal::Duration::zero())
            {
                throw std::invalid_argument("LatestTimeSynchronizer: max_age must be >= 0");
            }
        }

        template<typename... MsgTs>
        inline LatestTimeSynchronizer<MsgTs...>::LatestTimeSynchronizer(const RateOption& option)
        {
            setRateOption(option);
        }

        template<typename... MsgTs>
        inline LatestTimeSynchronizer<MsgTs...>::LatestTimeSynchronizer(
            const std::array<RateOption, sizeof...(MsgTs)>& options
        )
        {
            setRateOptions(options);
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::setRateOption(const RateOption& option)
        {
            validateRateOption(option);
            rate_options_.fill(option);
            (void)pruneExpired(max_seen_ts_ns_);
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline void LatestTimeSynchronizer<MsgTs...>::setRateOption(const RateOption& option)
            requires(I < sizeof...(MsgTs))
        {
            validateRateOption(option);
            rate_options_[I] = option;
            (void)pruneExpired(max_seen_ts_ns_);
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::setRateOptions(
            const std::array<RateOption, sizeof...(MsgTs)>& options
        )
        {
            /* validate all entries first for strong exception safety */
            for (const auto& opt: options)
            {
                validateRateOption(opt);
            }
            rate_options_ = options;
            (void)pruneExpired(max_seen_ts_ns_);
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline const typename LatestTimeSynchronizer<MsgTs...>::RateOption&
        LatestTimeSynchronizer<MsgTs...>::getRateOption() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return rate_options_[I];
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::setPivotTimeout(osal::Duration timeout)
        {
            if (timeout <= osal::Duration::zero())
            {
                throw std::invalid_argument("LatestTimeSynchronizer: pivot_timeout must be > 0");
            }
            for (auto& opt: rate_options_)
            {
                opt.pivot_timeout = timeout;
            }
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline void LatestTimeSynchronizer<MsgTs...>::setPivotTimeout(osal::Duration timeout)
            requires(I < sizeof...(MsgTs))
        {
            if (timeout <= osal::Duration::zero())
            {
                throw std::invalid_argument("LatestTimeSynchronizer: pivot_timeout must be > 0");
            }
            rate_options_[I].pivot_timeout = timeout;
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline osal::Duration LatestTimeSynchronizer<MsgTs...>::getPivotTimeout() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return rate_options_[I].pivot_timeout;
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::setMaxAge(osal::Duration max_age)
        {
            if (max_age < osal::Duration::zero())
            {
                throw std::invalid_argument("LatestTimeSynchronizer: max_age must be >= 0");
            }
            for (auto& opt: rate_options_)
            {
                opt.max_age = max_age;
            }
            (void)pruneExpired(max_seen_ts_ns_);
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline void LatestTimeSynchronizer<MsgTs...>::setMaxAge(osal::Duration max_age)
            requires(I < sizeof...(MsgTs))
        {
            if (max_age < osal::Duration::zero())
            {
                throw std::invalid_argument("LatestTimeSynchronizer: max_age must be >= 0");
            }
            rate_options_[I].max_age = max_age;
            (void)pruneExpired(max_seen_ts_ns_);
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline osal::Duration LatestTimeSynchronizer<MsgTs...>::getMaxAge() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return rate_options_[I].max_age;
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t LatestTimeSynchronizer<MsgTs...>::getExpiredCount() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return std::get<I>(slots_).expired;
        }

        template<typename... MsgTs>
        inline std::size_t LatestTimeSynchronizer<MsgTs...>::pruneExpired(
            std::int64_t now_ns
        ) noexcept
        {
            max_seen_ts_ns_ = std::max(max_seen_ts_ns_, now_ns);
            return pruneExpiredSlots(
                max_seen_ts_ns_,
                std::make_index_sequence<Base::kChannelCount> {}
            );
        }

        template<typename... MsgTs>
        inline std::size_t LatestTimeSynchronizer<MsgTs...>::pruneExpired(
            osal::MonotonicTimePoint now
        ) noexcept
        {
            return pruneExpired(now.nanoseconds());
        }

        template<typename... MsgTs>
        inline std::size_t LatestTimeSynchronizer<MsgTs...>::pruneExpired(
            osal::RealtimeTimePoint now
        ) noexcept
        {
            return pruneExpired(now.nanoseconds());
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline double LatestTimeSynchronizer<MsgTs...>::getEstimatedRateHz() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return rates_[I].hz;
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline double LatestTimeSynchronizer<MsgTs...>::getRateErrorHz() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return rates_[I].error;
        }

        template<typename... MsgTs>
        inline std::optional<std::size_t>
        LatestTimeSynchronizer<MsgTs...>::getPivotChannel() const noexcept
        {
            if (last_pivot_ >= Base::kChannelCount)
            {
                return std::nullopt;
            }
            return last_pivot_;
        }

        template<typename... MsgTs>
        inline bool LatestTimeSynchronizer<MsgTs...>::hasPendingSync() const noexcept
        {
            return pending_sync_;
        }

        template<typename... MsgTs>
        inline bool LatestTimeSynchronizer<MsgTs...>::isAllReady() const noexcept
        {
            return allPresent(std::make_index_sequence<Base::kChannelCount> {});
        }

        template<typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool LatestTimeSynchronizer<MsgTs...>::pushImpl(
            U&& msg,
            std::int64_t timestamp_ns
        ) noexcept(std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>)
        {
            auto& slot = std::get<I>(slots_);
            auto& rate = rates_[I];

            if (rate.initialized && timestamp_ns < rate.prev_ns)
            {
                ++slot.out_of_order;
                return false;
            }

            /* materialize first so throwing construction leaves slot state intact */
            ChannelMsg<I> value(std::forward<U>(msg));
            (void)pruneExpired(timestamp_ns);

            const osal::Duration channel_max_age = rate_options_[I].max_age;
            const bool arrived_expired = channel_max_age < osal::Duration::max()
                && Base::nonNegativeDiffNs(max_seen_ts_ns_, timestamp_ns)
                    > static_cast<std::uint64_t>(channel_max_age.nanoseconds());

            if (arrived_expired)
            {
                ++slot.expired;
                return true;
            }
            if (slot.msg.has_value() && !slot.consumed)
            {
                ++slot.dropped;
            }
            slot.msg.emplace(std::move(value));
            slot.timestamp_ns = timestamp_ns;
            slot.consumed = false;

            if (!rate.initialized)
            {
                /* wait for a second arrival on channel I before estimating rate */
                rate.prev_ns = timestamp_ns;
                rate.initialized = true;
                return true;
            }

            if (rate.computeHz(timestamp_ns, rate_options_[I]) && isAllReady()
                && findPivot(max_seen_ts_ns_) == I)
            {
                last_pivot_ = I;
                pending_sync_ = true;
            }
            return true;
        }

        template<typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool LatestTimeSynchronizer<MsgTs...>::pushDefaultImpl(
            U&& msg
        ) noexcept(std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>)
        {
            return pushImpl<I>(std::forward<U>(msg), osal::MonotonicTimePoint::now().nanoseconds());
        }

        template<typename... MsgTs>
        inline std::optional<typename LatestTimeSynchronizer<MsgTs...>::Tuple>
        LatestTimeSynchronizer<MsgTs...>::trySyncImpl() noexcept(
            (std::is_nothrow_copy_constructible_v<MsgTs> && ...)
        )
            requires(std::copy_constructible<MsgTs> && ...)
        {
            constexpr auto kIndices = std::make_index_sequence<Base::kChannelCount> {};
            if (!pending_sync_ || !allPresent(kIndices))
            {
                return std::nullopt;
            }
            /* copy before mutating state for strong exception safety */
            Tuple snapshot = copySnapshot(kIndices);
            consumePendingSync();
            return snapshot;
        }

        template<typename... MsgTs>
        template<typename Callback>
        inline bool LatestTimeSynchronizer<MsgTs...>::dispatchNextImpl(Callback& on_sync) noexcept(
            std::invocable<Callback&, const MsgTs&...>
                ? std::is_nothrow_invocable_v<Callback&, const MsgTs&...>
                : ((std::is_nothrow_copy_constructible_v<MsgTs> && ...)
                   && std::is_nothrow_invocable_v<Callback&, std::tuple<MsgTs...>&&>)
        )
            requires(
                std::invocable<Callback&, const MsgTs&...>
                || (std::invocable<Callback&, std::tuple<MsgTs...> &&>
                    && (std::copy_constructible<MsgTs> && ...))
            )
        {
            constexpr auto kIndices = std::make_index_sequence<Base::kChannelCount> {};
            if (!pending_sync_ || !allPresent(kIndices))
            {
                std::apply([](auto&... slot) { (slot.finishBatch(), ...); }, slots_);
                return false;
            }

            if constexpr (std::invocable<Callback&, const MsgTs&...>)
            {
                consumePendingSync();
                invokeConstRef(on_sync, kIndices);
            }
            else
            {
                /* copy before mutating state for strong exception safety */
                Tuple snapshot = copySnapshot(kIndices);
                consumePendingSync();
                std::invoke(on_sync, std::move(snapshot));
            }
            return true;
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::resetImpl() noexcept
        {
            std::apply([](auto&... slot) noexcept { (slot.clear(), ...); }, slots_);
            rates_ = {};
            pending_sync_ = false;
            last_pivot_ = kNoPivot;
            max_seen_ts_ns_ = std::numeric_limits<std::int64_t>::min();
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline std::size_t LatestTimeSynchronizer<MsgTs...>::sizeImpl() const noexcept
        {
            return std::get<I>(slots_).msg.has_value() ? 1U : 0U;
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t LatestTimeSynchronizer<MsgTs...>::droppedCountImpl() const noexcept
        {
            return std::get<I>(slots_).dropped;
        }

        template<typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t LatestTimeSynchronizer<MsgTs...>::outOfOrderCountImpl() const noexcept
        {
            return std::get<I>(slots_).out_of_order;
        }

        template<typename... MsgTs>
        inline std::size_t LatestTimeSynchronizer<MsgTs...>::findPivot(
            std::int64_t now_ns
        ) const noexcept
        {
            std::size_t pivot = kNoPivot;
            double fastest_hz = 0.0;
            for (std::size_t i = 0; i < Base::kChannelCount; ++i)
            {
                const auto& rate = rates_[i];
                if (rate.hz > fastest_hz && !rate.isLate(now_ns, rate_options_[i]))
                {
                    fastest_hz = rate.hz;
                    pivot = i;
                }
            }
            return pivot;
        }

        template<typename... MsgTs>
        template<std::size_t... Is>
        inline bool LatestTimeSynchronizer<MsgTs...>::allPresent(
            std::index_sequence<Is...>
        ) const noexcept
        {
            return (std::get<Is>(slots_).msg.has_value() && ...);
        }

        template<typename... MsgTs>
        template<std::size_t... Is>
        inline std::size_t LatestTimeSynchronizer<MsgTs...>::pruneExpiredSlots(
            std::int64_t now_ns,
            std::index_sequence<Is...>
        ) noexcept
        {
            std::size_t cleared = 0;
            (
                (cleared += std::get<Is>(slots_).pruneIfExpired(now_ns, rate_options_[Is].max_age)
                     ? 1U
                     : 0U),
                ...
            );
            if (cleared > 0U)
            {
                pending_sync_ = false;
            }
            return cleared;
        }

        template<typename... MsgTs>
        template<std::size_t... Is>
        inline void LatestTimeSynchronizer<MsgTs...>::markAllConsumed(
            std::index_sequence<Is...>
        ) noexcept
        {
            ((std::get<Is>(slots_).consumed = true), ...);
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::consumePendingSync() noexcept
        {
            pending_sync_ = false;
            markAllConsumed(std::make_index_sequence<Base::kChannelCount> {});
            ++this->synced_count_;
        }

        template<typename... MsgTs>
        template<std::size_t... Is>
        inline typename LatestTimeSynchronizer<MsgTs...>::Tuple
        LatestTimeSynchronizer<MsgTs...>::copySnapshot(std::index_sequence<Is...>) const noexcept(
            (std::is_nothrow_copy_constructible_v<MsgTs> && ...)
        )
            requires(std::copy_constructible<MsgTs> && ...)
        {
            return Tuple { (*std::get<Is>(slots_).msg)... };
        }

        template<typename... MsgTs>
        template<typename Callback, std::size_t... Is>
        inline void LatestTimeSynchronizer<MsgTs...>::invokeConstRef(
            Callback& on_sync,
            std::index_sequence<Is...>
        ) const noexcept(std::is_nothrow_invocable_v<Callback&, const MsgTs&...>)
        {
            std::invoke(on_sync, std::as_const(*std::get<Is>(slots_).msg)...);
        }

    } // namespace ipc
} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__IPC__LATEST_TIME_SYNCHRONIZER_IMPL_HPP
