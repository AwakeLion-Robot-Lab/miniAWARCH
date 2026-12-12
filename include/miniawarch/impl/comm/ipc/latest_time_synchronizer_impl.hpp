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
#include <array>
#include <cmath>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/osal/time.hpp"

namespace miniawarch {
namespace comm {
    namespace ipc {
        template<typename... MsgTs>
        template<typename MsgT>
        inline void LatestTimeSynchronizer<MsgTs...>::channel_slot_t<MsgT>::clear() noexcept
        {
            msg.reset();
            consumed = false;
            dropped = 0;
            out_of_order = 0;
        }

        template<typename... MsgTs>
        inline bool LatestTimeSynchronizer<MsgTs...>::rate_state_t::computeHz(
            std::int64_t now_ns,
            const RateConfig& cfg
        ) noexcept
        {
            if (now_ns <= prev_ns)
            {
                return false;
            }

            const std::uint64_t diff_ns = Base::nonNegativeDiffNs(now_ns, prev_ns);
            const double period = static_cast<double>(diff_ns) * 1e-9;
            const double inst_hz = 1.0 / period;
            bool step_change_detected = false;
            do
            {
                if (do_hz_init)
                {
                    hz = inst_hz;
                    do_hz_init = false;
                    step_change_detected = false;
                }
                else
                {
                    const double delta = std::abs(hz - inst_hz);
                    if (do_error_init)
                    {
                        error = delta;
                        do_error_init = false;
                    }
                    else
                    {
                        if (delta > cfg.rate_step_change_margin_factor * error)
                        {
                            /* step change in channel rate: reset estimator and reinitialize */
                            error = 0.0;
                            do_hz_init = true;
                            do_error_init = true;
                            step_change_detected = true;
                            continue;
                        }
                        error = cfg.error_ema_alpha * delta + (1.0 - cfg.error_ema_alpha) * error;
                    }
                    hz = cfg.rate_ema_alpha * inst_hz + (1.0 - cfg.rate_ema_alpha) * hz;
                }
            } while (step_change_detected);

            prev_ns = now_ns;
            return true;
        }

        template<typename... MsgTs>
        inline bool LatestTimeSynchronizer<MsgTs...>::rate_state_t::isLate(
            std::int64_t now_ns,
            const RateConfig& cfg
        ) const noexcept
        {
            /* channel at or ahead of now_ns (just updated or faster clock) is not late */
            if (now_ns <= prev_ns || do_error_init)
            {
                return false;
            }
            const std::uint64_t diff_ns = Base::nonNegativeDiffNs(now_ns, prev_ns);
            const double period = static_cast<double>(diff_ns) * 1e-9;
            const double rate_delta = hz - (1.0 / period);
            return rate_delta > cfg.rate_step_change_margin_factor * error;
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::rate_state_t::reset() noexcept
        {
            prev_ns = 0;
            hz = 0.0;
            error = 0.0;
            initialized = false;
            do_hz_init = true;
            do_error_init = true;
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::validateRateConfig(const RateConfig& config)
        {
            if (!std::isfinite(config.rate_ema_alpha) || config.rate_ema_alpha <= 0.0
                || config.rate_ema_alpha > 1.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: rate_ema_alpha must be in (0.0, 1.0]"
                );
            }
            if (!std::isfinite(config.error_ema_alpha) || config.error_ema_alpha <= 0.0
                || config.error_ema_alpha > 1.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: error_ema_alpha must be in (0.0, 1.0]"
                );
            }
            if (!std::isfinite(config.rate_step_change_margin_factor)
                || config.rate_step_change_margin_factor <= 0.0)
            {
                throw std::invalid_argument(
                    "LatestTimeSynchronizer: rate_step_change_margin_factor must be > 0.0"
                );
            }
        }

        template<typename... MsgTs>
        inline LatestTimeSynchronizer<MsgTs...>::LatestTimeSynchronizer(const RateConfig& config)
        {
            setRateConfig(config);
        }

        template<typename... MsgTs>
        inline LatestTimeSynchronizer<MsgTs...>::LatestTimeSynchronizer(
            const std::array<RateConfig, sizeof...(MsgTs)>& configs
        )
        {
            setRateConfigs(configs);
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::setRateConfig(const RateConfig& config)
        {
            validateRateConfig(config);
            rate_configs_.fill(config);
        }

        template<typename... MsgTs>
        template<std::size_t I>
            requires(I < sizeof...(MsgTs))
        inline void LatestTimeSynchronizer<MsgTs...>::setRateConfig(const RateConfig& config)
        {
            validateRateConfig(config);
            rate_configs_[I] = config;
        }

        template<typename... MsgTs>
        inline void LatestTimeSynchronizer<MsgTs...>::setRateConfigs(
            const std::array<RateConfig, sizeof...(MsgTs)>& configs
        )
        {
            /* validate all entries first for strong exception safety */
            for (const auto& cfg: configs)
            {
                validateRateConfig(cfg);
            }
            rate_configs_ = configs;
        }

        template<typename... MsgTs>
        template<std::size_t I>
            requires(I < sizeof...(MsgTs))
        inline const typename LatestTimeSynchronizer<MsgTs...>::RateConfig&
        LatestTimeSynchronizer<MsgTs...>::rateConfig() const noexcept
        {
            return rate_configs_[I];
        }

        template<typename... MsgTs>
        template<std::size_t I>
            requires(I < sizeof...(MsgTs))
        inline double LatestTimeSynchronizer<MsgTs...>::estimatedRateHz() const noexcept
        {
            return rates_[I].hz;
        }

        template<typename... MsgTs>
        template<std::size_t I>
            requires(I < sizeof...(MsgTs))
        inline double LatestTimeSynchronizer<MsgTs...>::rateErrorHz() const noexcept
        {
            return rates_[I].error;
        }

        template<typename... MsgTs>
        inline std::optional<std::size_t>
        LatestTimeSynchronizer<MsgTs...>::pivotChannel() const noexcept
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
        inline bool LatestTimeSynchronizer<MsgTs...>::isFull() const noexcept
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
            if (slot.msg.has_value() && !slot.consumed)
            {
                ++slot.dropped;
            }
            slot.msg.emplace(std::move(value));
            slot.consumed = false;

            if (!rate.initialized)
            {
                /* wait for a second arrival on channel I before estimating rate */
                rate.prev_ns = timestamp_ns;
                rate.initialized = true;
                return true;
            }

            const bool valid_rate = rate.computeHz(timestamp_ns, rate_configs_[I]);
            if (valid_rate)
            {
                const std::size_t pivot = findPivot(timestamp_ns);
                if (pivot == I && isFull())
                {
                    last_pivot_ = pivot;
                    pending_sync_ = true;
                }
            }
            return true;
        }

        template<typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool LatestTimeSynchronizer<MsgTs...>::pushDefaultImpl(U&& msg) noexcept(
            std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
        )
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
            requires(std::invocable<Callback&, const MsgTs&...>
                     || (std::invocable<Callback&, std::tuple<MsgTs...>&&>
                         && (std::copy_constructible<MsgTs> && ...)))
        inline bool LatestTimeSynchronizer<MsgTs...>::dispatchNextImpl(Callback& on_sync) noexcept(
            std::invocable<Callback&, const MsgTs&...>
                ? std::is_nothrow_invocable_v<Callback&, const MsgTs&...>
                : ((std::is_nothrow_copy_constructible_v<MsgTs> && ...)
                   && std::is_nothrow_invocable_v<Callback&, std::tuple<MsgTs...>&&>)
        )
        {
            constexpr auto kIndices = std::make_index_sequence<Base::kChannelCount> {};
            if (!pending_sync_ || !allPresent(kIndices))
            {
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
            for (auto& rate: rates_)
            {
                rate.reset();
            }
            pending_sync_ = false;
            last_pivot_ = kNoPivot;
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
        inline std::size_t
        LatestTimeSynchronizer<MsgTs...>::findPivot(std::int64_t now_ns) const noexcept
        {
            std::array<std::size_t, Base::kChannelCount> sorted_idx {};
            std::iota(sorted_idx.begin(), sorted_idx.end(), std::size_t { 0 });

            /* in-place stable insertion sort: zero heap allocation, preserves tie order */
            for (std::size_t i = 1; i < Base::kChannelCount; ++i)
            {
                const std::size_t key = sorted_idx[i];
                const double key_hz = rates_[key].hz;
                std::size_t j = i;
                while (j > 0 && key_hz > rates_[sorted_idx[j - 1U]].hz)
                {
                    sorted_idx[j] = sorted_idx[j - 1U];
                    --j;
                }
                sorted_idx[j] = key;
            }

            for (const std::size_t pivot: sorted_idx)
            {
                const auto& rate = rates_[pivot];
                if (!rate.initialized || rate.hz <= 0.0
                    || rate.isLate(now_ns, rate_configs_[pivot]))
                {
                    continue;
                }
                return pivot;
            }
            return kNoPivot;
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
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__LATEST_TIME_SYNCHRONIZER_IMPL_HPP
