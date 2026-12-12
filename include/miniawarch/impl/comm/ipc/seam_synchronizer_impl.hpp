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
#include "miniawarch/osal/time.hpp"

namespace miniawarch {
namespace comm {
    namespace ipc {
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
        inline void
        SeamSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::pushOverwriteOldest(
            MsgT&& msg,
            std::int64_t ts_ns
        ) noexcept
        {
            if (count == QueueCapacity)
            {
                storage[head].timestamp_ns = ts_ns;
                storage[head].msg.emplace(std::move(msg));
                head = (head + 1U) % QueueCapacity;
                ++dropped;
            }
            else
            {
                const std::size_t tail = (head + count) % QueueCapacity;
                storage[tail].timestamp_ns = ts_ns;
                storage[tail].msg.emplace(std::move(msg));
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
        template<std::size_t I>
            requires(I < sizeof...(MsgTs))
        inline std::uint64_t
        SeamSynchronizer<QueueCapacity, MsgTs...>::discardedCount() const noexcept
        {
            return std::get<I>(queues_).discarded;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool SeamSynchronizer<QueueCapacity, MsgTs...>::pushImpl(
            U&& msg,
            std::int64_t timestamp_ns
        ) noexcept(std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>)
        {
            auto& q = std::get<I>(queues_);
            if (q.has_last_ts && timestamp_ns < q.last_ts_ns)
            {
                ++q.out_of_order;
                return false;
            }
            /* materialize first so throwing construction leaves channel queue intact */
            ChannelMsg<I> value(std::forward<U>(msg));
            q.last_ts_ns = timestamp_ns;
            q.has_last_ts = true;
            q.pushOverwriteOldest(std::move(value), timestamp_ns);
            return true;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline std::optional<typename SeamSynchronizer<QueueCapacity, MsgTs...>::Tuple>
        SeamSynchronizer<QueueCapacity, MsgTs...>::trySyncImpl() noexcept
        {
            constexpr auto kIndices = std::make_index_sequence<Base::kChannelCount> {};
            const auto bound_ns = static_cast<std::uint64_t>(bound_.nanoseconds());
            while (allNonEmpty(kIndices))
            {
                const auto [min_ts, max_ts] = frontTimeRange(kIndices);
                if (Base::nonNegativeDiffNs(max_ts, min_ts) <= bound_ns)
                {
                    ++this->synced_count_;
                    return popSyncedTuple(kIndices);
                }

                /* every front lagging behind max_ts by > bound_ can never join any valid tuple */
                pruneExpiredFronts(max_ts, kIndices);
            }
            return std::nullopt;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline void SeamSynchronizer<QueueCapacity, MsgTs...>::resetImpl() noexcept
        {
            std::apply([](auto&... q) noexcept { (q.clear(), ...); }, queues_);
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::size_t SeamSynchronizer<QueueCapacity, MsgTs...>::sizeImpl() const noexcept
        {
            return std::get<I>(queues_).count;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SeamSynchronizer<QueueCapacity, MsgTs...>::droppedCountImpl() const noexcept
        {
            return std::get<I>(queues_).dropped;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SeamSynchronizer<QueueCapacity, MsgTs...>::outOfOrderCountImpl() const noexcept
        {
            return std::get<I>(queues_).out_of_order;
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
                    while (!q.empty()
                           && Base::nonNegativeDiffNs(max_ts, q.front().timestamp_ns) > bound_ns)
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

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__SEAM_SYNCHRONIZER_IMPL_HPP
