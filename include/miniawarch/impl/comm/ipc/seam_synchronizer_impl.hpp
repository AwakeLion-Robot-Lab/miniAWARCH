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

#ifndef IMPL__COMM__IPC__SEAM_SYNCHRONIZER_IMPL_HPP
#define IMPL__COMM__IPC__SEAM_SYNCHRONIZER_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <tuple>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"

namespace miniawarch {
namespace comm {
    namespace ipc {
        namespace details {
            template<typename T>
            concept NumericTimestampInt = std::is_integral_v<T> && !std::same_as<T, bool>
                && !std::same_as<T, char> && !std::same_as<T, signed char>
                && !std::same_as<T, unsigned char> && !std::same_as<T, wchar_t>
                && !std::same_as<T, char8_t> && !std::same_as<T, char16_t>
                && !std::same_as<T, char32_t>;

            template<typename IntT>
            constexpr std::int64_t clampToInt64(IntT value) noexcept
            {
                constexpr std::int64_t kMaxI64 = std::numeric_limits<std::int64_t>::max();
                constexpr std::int64_t kMinI64 = std::numeric_limits<std::int64_t>::min();
                if constexpr (std::is_signed_v<IntT>)
                {
                    if (value > static_cast<IntT>(kMaxI64))
                    {
                        return kMaxI64;
                    }
                    if (value < static_cast<IntT>(kMinI64))
                    {
                        return kMinI64;
                    }
                    return static_cast<std::int64_t>(value);
                }
                else
                {
                    if (value > static_cast<IntT>(kMaxI64))
                    {
                        return kMaxI64;
                    }
                    return static_cast<std::int64_t>(value);
                }
            }

            template<typename T>
            concept HasTimestampNsField = requires(const T& m) {
                requires NumericTimestampInt<std::remove_cvref_t<decltype(m.timestamp_ns)>>;
            };

            template<typename T>
            concept HasTimestampUsField = requires(const T& m) {
                requires NumericTimestampInt<std::remove_cvref_t<decltype(m.timestamp_us)>>;
            };

            template<typename T>
            concept HasTimestampField = requires(const T& m) {
                requires std::same_as<
                             std::remove_cvref_t<decltype(m.timestamp)>,
                             osal::MonotonicTimePoint>
                    || std::same_as<
                        std::remove_cvref_t<decltype(m.timestamp)>,
                        osal::RealtimeTimePoint>
                    || NumericTimestampInt<std::remove_cvref_t<decltype(m.timestamp)>>;
            };
        } // namespace details

        template<typename MsgT>
        struct TimestampTraits {
            /***
             * @brief extract signed nanosecond timestamp from supported message fields
             * @param msg source message
             * @return signed nanosecond timestamp
             */
            static constexpr std::int64_t nanoseconds(const MsgT& msg) noexcept
                requires(details::HasTimestampNsField<MsgT> || details::HasTimestampUsField<MsgT>
                         || details::HasTimestampField<MsgT>)
            {
                if constexpr (details::HasTimestampNsField<MsgT>)
                {
                    return details::clampToInt64(msg.timestamp_ns);
                }
                else if constexpr (details::HasTimestampUsField<MsgT>)
                {
                    return osal::Duration::fromMicroseconds(details::clampToInt64(msg.timestamp_us))
                        .nanoseconds();
                }
                else
                {
                    using FieldT = std::remove_cvref_t<decltype(msg.timestamp)>;
                    if constexpr (std::same_as<FieldT, osal::MonotonicTimePoint>
                                  || std::same_as<FieldT, osal::RealtimeTimePoint>)
                    {
                        return msg.timestamp.nanoseconds();
                    }
                    else
                    {
                        return details::clampToInt64(msg.timestamp);
                    }
                }
            }
        };

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline bool SeamSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::empty()
            const noexcept
        {
            return count == 0;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline typename SeamSynchronizer<QueueCapacity, MsgTs...>::template entry_t<MsgT>&
        SeamSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::front() noexcept
        {
            return storage[head];
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline const typename SeamSynchronizer<QueueCapacity, MsgTs...>::template entry_t<MsgT>&
        SeamSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::front() const noexcept
        {
            return storage[head];
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        template<typename U>
        inline void
        SeamSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::pushOverwriteOldest(
            U&& msg,
            std::int64_t ts_ns
        ) noexcept(std::is_nothrow_constructible_v<MsgT, U&&>)
        {
            if (count == QueueCapacity)
            {
                storage[head].timestamp_ns = ts_ns;
                storage[head].msg.emplace(std::forward<U>(msg));
                head = (head + 1U) % QueueCapacity;
                ++dropped;
            }
            else
            {
                const std::size_t tail = (head + count) % QueueCapacity;
                storage[tail].timestamp_ns = ts_ns;
                storage[tail].msg.emplace(std::forward<U>(msg));
                ++count;
            }
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline void
        SeamSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::popFront() noexcept
        {
            /* destroy entry immediately so pinned handles are released on prune/pop */
            storage[head].msg.reset();
            head = (head + 1U) % QueueCapacity;
            --count;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline void
        SeamSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::clear() noexcept
        {
            for (std::size_t i = 0; i < count; ++i)
            {
                storage[(head + i) % QueueCapacity].msg.reset();
            }
            head = 0;
            count = 0;
            last_ts_ns = 0;
            has_last_ts = false;
            dropped = 0;
            discarded = 0;
            out_of_order = 0;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline SeamSynchronizer<QueueCapacity, MsgTs...>::SeamSynchronizer(
            osal::Duration max_disparity
        )
        {
            setBound(max_disparity);
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline void SeamSynchronizer<QueueCapacity, MsgTs...>::setBound(
            osal::Duration max_disparity
        )
        {
            if (max_disparity < osal::Duration::zero())
            {
                throw std::invalid_argument("SeamSynchronizer: max_disparity must be >= 0");
            }
            bound_ = max_disparity;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline osal::Duration SeamSynchronizer<QueueCapacity, MsgTs...>::bound() const noexcept
        {
            return bound_;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool SeamSynchronizer<QueueCapacity, MsgTs...>::push(
            U&& msg,
            std::int64_t timestamp_ns
        ) noexcept(std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>)
            requires std::constructible_from<ChannelMsg<I>, U&&>
        {
            static_assert(I < kChannelCount, "SeamSynchronizer: channel index out of range");
            auto& q = std::get<I>(queues_);
            if (q.has_last_ts && timestamp_ns < q.last_ts_ns)
            {
                ++q.out_of_order;
                return false;
            }
            q.last_ts_ns = timestamp_ns;
            q.has_last_ts = true;
            q.pushOverwriteOldest(std::forward<U>(msg), timestamp_ns);
            return true;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool SeamSynchronizer<QueueCapacity, MsgTs...>::push(
            U&& msg,
            osal::MonotonicTimePoint timestamp
        ) noexcept(std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>)
            requires std::constructible_from<ChannelMsg<I>, U&&>
        {
            return push<I>(std::forward<U>(msg), timestamp.nanoseconds());
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool SeamSynchronizer<QueueCapacity, MsgTs...>::push(
            U&& msg,
            osal::RealtimeTimePoint timestamp
        ) noexcept(std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>)
            requires std::constructible_from<ChannelMsg<I>, U&&>
        {
            return push<I>(std::forward<U>(msg), timestamp.nanoseconds());
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool SeamSynchronizer<QueueCapacity, MsgTs...>::push(U&& msg) noexcept(
            std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
        )
            requires(HasTimestampTraits<ChannelMsg<I>>
                     && std::same_as<std::remove_cvref_t<U>, ChannelMsg<I>>
                     && std::constructible_from<ChannelMsg<I>, U&&>)
        {
            const std::int64_t ts = TimestampTraits<ChannelMsg<I>>::nanoseconds(msg);
            return push<I>(std::forward<U>(msg), ts);
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline std::optional<typename SeamSynchronizer<QueueCapacity, MsgTs...>::Tuple>
        SeamSynchronizer<QueueCapacity, MsgTs...>::trySync() noexcept
        {
            constexpr auto kIndices = std::make_index_sequence<kChannelCount> {};
            const auto bound_ns = static_cast<std::uint64_t>(bound_.nanoseconds());
            while (allNonEmpty(kIndices))
            {
                const auto [min_ts, max_ts] = frontTimeRange(kIndices);
                if (nonNegativeDiffNs(max_ts, min_ts) <= bound_ns)
                {
                    ++synced_count_;
                    return popSyncedTuple(kIndices);
                }

                /* every front lagging behind max_ts by > bound_ can never join any valid tuple */
                pruneExpiredFronts(max_ts, kIndices);
            }
            return std::nullopt;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename Callback>
            requires SeamSyncCallback<Callback, MsgTs...>
        inline std::size_t SeamSynchronizer<QueueCapacity, MsgTs...>::syncAll(Callback&& on_sync)
        {
            std::size_t emitted = 0;
            while (auto matched = trySync())
            {
                if constexpr (std::invocable<Callback&, const MsgTs&...>)
                {
                    std::apply(on_sync, std::as_const(*matched));
                }
                else
                {
                    on_sync(std::move(*matched));
                }
                ++emitted;
            }
            return emitted;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename... SubTs>
            requires(sizeof...(SubTs) == sizeof...(MsgTs)
                     && (SubscriberLike<SubTs, MsgTs> && ...)
                     && (HasTimestampTraits<MsgTs> && ...)
                     && (std::default_initializable<MsgTs> && ...))
        inline std::size_t SeamSynchronizer<QueueCapacity, MsgTs...>::poll(
            SubTs&... subscribers
        ) noexcept(
            (std::is_nothrow_default_constructible_v<MsgTs> && ...)
            && (noexcept(std::declval<SubTs&>().subscribe(std::declval<MsgTs&>())) && ...)
        )
        {
            return [this, &subscribers...]<std::size_t... Is>(std::index_sequence<Is...>) {
                return (pollChannel<Is>(subscribers) + ...);
            }(std::make_index_sequence<kChannelCount> {});
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename Callback, typename... SubTs>
            requires(SeamSyncCallback<Callback, MsgTs...>
                     && sizeof...(SubTs) == sizeof...(MsgTs)
                     && (SubscriberLike<SubTs, MsgTs> && ...)
                     && (HasTimestampTraits<MsgTs> && ...)
                     && (std::default_initializable<MsgTs> && ...))
        inline std::size_t SeamSynchronizer<QueueCapacity, MsgTs...>::pollAndSync(
            Callback&& on_sync,
            SubTs&... subscribers
        )
        {
            (void)poll(subscribers...);
            return syncAll(std::forward<Callback>(on_sync));
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline void SeamSynchronizer<QueueCapacity, MsgTs...>::reset() noexcept
        {
            std::apply([](auto&... q) noexcept { (q.clear(), ...); }, queues_);
            synced_count_ = 0;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::size_t SeamSynchronizer<QueueCapacity, MsgTs...>::size() const noexcept
        {
            static_assert(I < kChannelCount, "SeamSynchronizer: channel index out of range");
            return std::get<I>(queues_).count;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SeamSynchronizer<QueueCapacity, MsgTs...>::droppedCount() const noexcept
        {
            static_assert(I < kChannelCount, "SeamSynchronizer: channel index out of range");
            return std::get<I>(queues_).dropped;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SeamSynchronizer<QueueCapacity, MsgTs...>::discardedCount() const noexcept
        {
            static_assert(I < kChannelCount, "SeamSynchronizer: channel index out of range");
            return std::get<I>(queues_).discarded;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SeamSynchronizer<QueueCapacity, MsgTs...>::outOfOrderCount() const noexcept
        {
            static_assert(I < kChannelCount, "SeamSynchronizer: channel index out of range");
            return std::get<I>(queues_).out_of_order;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline std::uint64_t SeamSynchronizer<QueueCapacity, MsgTs...>::syncedCount() const noexcept
        {
            return synced_count_;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline bool SeamSynchronizer<QueueCapacity, MsgTs...>::allNonEmpty(
            std::index_sequence<Is...>
        ) const noexcept
        {
            return (!std::get<Is>(queues_).empty() && ...);
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline std::pair<std::int64_t, std::int64_t>
        SeamSynchronizer<QueueCapacity, MsgTs...>::frontTimeRange(
            std::index_sequence<Is...>
        ) const noexcept
        {
            std::int64_t min_ts = std::numeric_limits<std::int64_t>::max();
            std::int64_t max_ts = std::numeric_limits<std::int64_t>::min();
            (
                [&]() noexcept {
                    const std::int64_t ts = std::get<Is>(queues_).front().timestamp_ns;
                    min_ts = std::min(min_ts, ts);
                    max_ts = std::max(max_ts, ts);
                }(),
                ...
            );
            return { min_ts, max_ts };
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline void SeamSynchronizer<QueueCapacity, MsgTs...>::pruneExpiredFronts(
            std::int64_t max_ts,
            std::index_sequence<Is...>
        ) noexcept
        {
            const auto bound_ns = static_cast<std::uint64_t>(bound_.nanoseconds());
            (
                [&]() noexcept {
                    auto& q = std::get<Is>(queues_);
                    while (!q.empty() && q.front().timestamp_ns < max_ts
                           && nonNegativeDiffNs(max_ts, q.front().timestamp_ns) > bound_ns)
                    {
                        q.popFront();
                        ++q.discarded;
                    }
                }(),
                ...
            );
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline typename SeamSynchronizer<QueueCapacity, MsgTs...>::Tuple
        SeamSynchronizer<QueueCapacity, MsgTs...>::popSyncedTuple(
            std::index_sequence<Is...>
        ) noexcept
        {
            auto pop_one = []<typename Q>(Q& q) noexcept {
                auto value = std::move(*q.front().msg);
                q.popFront();
                return value;
            };
            return Tuple { pop_one(std::get<Is>(queues_))... };
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I, typename SubT>
        inline std::size_t SeamSynchronizer<QueueCapacity, MsgTs...>::pollChannel(
            SubT& sub
        ) noexcept(
            std::is_nothrow_default_constructible_v<ChannelMsg<I>>
            && noexcept(std::declval<SubT&>().subscribe(std::declval<ChannelMsg<I>&>()))
        )
        {
            std::size_t pushed = 0;
            ChannelMsg<I> msg {};
            for (std::size_t n = 0; n < QueueCapacity; ++n)
            {
                if (!sub.subscribe(msg))
                {
                    break;
                }
                if (push<I>(std::move(msg)))
                {
                    ++pushed;
                }
            }
            return pushed;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline constexpr std::uint64_t
        SeamSynchronizer<QueueCapacity, MsgTs...>::nonNegativeDiffNs(
            std::int64_t newer_ns,
            std::int64_t older_ns
        ) noexcept
        {
            if (newer_ns <= older_ns)
            {
                return 0;
            }
            return static_cast<std::uint64_t>(newer_ns) - static_cast<std::uint64_t>(older_ns);
        }

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__SEAM_SYNCHRONIZER_IMPL_HPP
