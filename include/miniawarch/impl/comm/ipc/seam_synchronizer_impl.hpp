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

namespace mar {
namespace comm {
    namespace ipc {
        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline bool
        SEAMSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::empty() const noexcept
        {
            return count == 0;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline typename SEAMSynchronizer<QueueCapacity, MsgTs...>::template entry_t<MsgT>&
        SEAMSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::front() noexcept
        {
            return storage[head];
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline const typename SEAMSynchronizer<QueueCapacity, MsgTs...>::template entry_t<MsgT>&
        SEAMSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::front() const noexcept
        {
            return storage[head];
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline void SEAMSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::pushBounded(
            MsgT&& msg,
            std::int64_t ts_ns,
            std::size_t limit
        ) noexcept
        {
            while (count >= limit)
            {
                popFront();
                ++dropped;
            }
            const std::size_t sum = head + count;
            const std::size_t tail = sum >= QueueCapacity ? sum - QueueCapacity : sum;
            storage[tail].timestamp_ns = ts_ns;
            storage[tail].msg.emplace(std::move(msg));
            ++count;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline void
        SEAMSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::popFront() noexcept
        {
            /* destroy entry immediately so pinned handles are released on prune/pop */
            storage[head].msg.reset();
            if (++head == QueueCapacity)
            {
                head = 0;
            }
            --count;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline std::size_t
        SEAMSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::pruneLagging(
            std::int64_t ref_ts,
            std::uint64_t span_ns
        ) noexcept
        {
            std::size_t removed = 0;
            while (!empty() && Base::nonNegativeDiffNs(ref_ts, front().timestamp_ns) > span_ns)
            {
                popFront();
                ++discarded;
                ++removed;
            }
            return removed;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<typename MsgT>
        inline void
        SEAMSynchronizer<QueueCapacity, MsgTs...>::channel_queue_t<MsgT>::clear() noexcept
        {
            std::size_t idx = head;
            for (std::size_t i = 0; i < count; ++i)
            {
                storage[idx].msg.reset();
                if (++idx == QueueCapacity)
                {
                    idx = 0;
                }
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
        inline SEAMSynchronizer<QueueCapacity, MsgTs...>::SEAMSynchronizer(
            osal::Duration max_disparity,
            osal::Duration max_pending_span
        )
        {
            setMaxDisparity(max_disparity);
            setMaxPendingSpan(max_pending_span);
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline void SEAMSynchronizer<QueueCapacity, MsgTs...>::setMaxDisparity(
            osal::Duration max_disparity
        )
        {
            if (max_disparity < osal::Duration::zero())
            {
                throw std::invalid_argument("SEAMSynchronizer: max_disparity must be >= 0");
            }
            max_disparity_ = max_disparity;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline osal::Duration
        SEAMSynchronizer<QueueCapacity, MsgTs...>::getMaxDisparity() const noexcept
        {
            return max_disparity_;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline void SEAMSynchronizer<QueueCapacity, MsgTs...>::setMaxPendingSpan(
            osal::Duration max_span
        )
        {
            if (max_span < osal::Duration::zero())
            {
                throw std::invalid_argument("SEAMSynchronizer: max_pending_span must be >= 0");
            }
            max_pending_span_ = max_span;
            if (max_pending_span_ < osal::Duration::max() && has_max_seen_ts_)
            {
                (void)pruneStale(max_seen_ts_ns_);
            }
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline osal::Duration
        SEAMSynchronizer<QueueCapacity, MsgTs...>::getMaxPendingSpan() const noexcept
        {
            return max_pending_span_;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline void SEAMSynchronizer<QueueCapacity, MsgTs...>::setMaxBuffered(std::size_t limit)
            requires(I < sizeof...(MsgTs))
        {
            if (limit == 0U || limit > QueueCapacity)
            {
                throw std::invalid_argument(
                    "SEAMSynchronizer: max_buffered must be in [1, QueueCapacity]"
                );
            }
            auto& q = std::get<I>(queues_);
            q.max_buffered = limit;
            while (q.count > limit)
            {
                q.popFront();
                ++q.dropped;
            }
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::size_t
        SEAMSynchronizer<QueueCapacity, MsgTs...>::getMaxBuffered() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return std::get<I>(queues_).max_buffered;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline std::size_t SEAMSynchronizer<QueueCapacity, MsgTs...>::pruneStale(
            std::int64_t now_ns
        ) noexcept
        {
            if (!has_max_seen_ts_ || now_ns > max_seen_ts_ns_)
            {
                max_seen_ts_ns_ = now_ns;
                has_max_seen_ts_ = true;
            }
            if (max_pending_span_ == osal::Duration::max())
            {
                return 0U;
            }
            return pruneLaggingFronts(
                max_seen_ts_ns_,
                static_cast<std::uint64_t>(max_pending_span_.nanoseconds()),
                std::make_index_sequence<Base::kChannelCount> {}
            );
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline std::size_t SEAMSynchronizer<QueueCapacity, MsgTs...>::pruneStale(
            osal::MonotonicTimePoint now
        ) noexcept
        {
            return pruneStale(now.nanoseconds());
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline std::size_t SEAMSynchronizer<QueueCapacity, MsgTs...>::pruneStale(
            osal::RealtimeTimePoint now
        ) noexcept
        {
            return pruneStale(now.nanoseconds());
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SEAMSynchronizer<QueueCapacity, MsgTs...>::getDiscardedCount() const noexcept
            requires(I < sizeof...(MsgTs))
        {
            return std::get<I>(queues_).discarded;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I, typename U>
        inline bool SEAMSynchronizer<QueueCapacity, MsgTs...>::pushImpl(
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
            std::size_t limit = q.max_buffered;
            if constexpr (comm::details::HasPoolSlotCountCpt<ChannelMsg<I>>)
            {
                const std::size_t pool_slots = static_cast<std::size_t>(value.getPoolSlotCount());
                if (pool_slots >= 2U)
                {
                    limit = std::min(limit, std::max<std::size_t>(1, pool_slots - 2));
                }
            }

            q.last_ts_ns = timestamp_ns;
            q.has_last_ts = true;
            pruneStale(timestamp_ns);
            if (max_pending_span_ < osal::Duration::max()
                && Base::nonNegativeDiffNs(max_seen_ts_ns_, timestamp_ns)
                    > static_cast<std::uint64_t>(max_pending_span_.nanoseconds()))
            {
                ++q.discarded;
                return true;
            }

            q.pushBounded(std::move(value), timestamp_ns, limit);
            return true;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline std::optional<typename SEAMSynchronizer<QueueCapacity, MsgTs...>::Tuple>
        SEAMSynchronizer<QueueCapacity, MsgTs...>::trySyncImpl() noexcept
        {
            constexpr auto kIndices = std::make_index_sequence<Base::kChannelCount> {};
            const auto max_disparity_ns = static_cast<std::uint64_t>(max_disparity_.nanoseconds());
            while (allNonEmpty(kIndices))
            {
                const auto [min_ts, max_ts] = frontTimeRange(kIndices);
                if (Base::nonNegativeDiffNs(max_ts, min_ts) <= max_disparity_ns)
                {
                    ++this->synced_count_;
                    return popSyncedTuple(kIndices);
                }

                /* fronts lagging behind max_ts by > max_disparity_ cannot join any valid tuple */
                (void)pruneLaggingFronts(max_ts, max_disparity_ns, kIndices);
            }
            /* two-slot pools need both slots between matching attempts */
            releaseZeroHeadroomEntries(kIndices);
            return std::nullopt;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        inline void SEAMSynchronizer<QueueCapacity, MsgTs...>::resetImpl() noexcept
        {
            std::apply([](auto&... q) noexcept { (q.clear(), ...); }, queues_);
            max_seen_ts_ns_ = 0;
            has_max_seen_ts_ = false;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::size_t SEAMSynchronizer<QueueCapacity, MsgTs...>::sizeImpl() const noexcept
        {
            return std::get<I>(queues_).count;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SEAMSynchronizer<QueueCapacity, MsgTs...>::droppedCountImpl() const noexcept
        {
            return std::get<I>(queues_).dropped;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t I>
        inline std::uint64_t
        SEAMSynchronizer<QueueCapacity, MsgTs...>::outOfOrderCountImpl() const noexcept
        {
            return std::get<I>(queues_).out_of_order;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline bool SEAMSynchronizer<QueueCapacity, MsgTs...>::allNonEmpty(
            std::index_sequence<Is...>
        ) const noexcept
        {
            return (!std::get<Is>(queues_).empty() && ...);
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline std::pair<std::int64_t, std::int64_t>
        SEAMSynchronizer<QueueCapacity, MsgTs...>::frontTimeRange(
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
        inline std::size_t SEAMSynchronizer<QueueCapacity, MsgTs...>::pruneLaggingFronts(
            std::int64_t ref_ts,
            std::uint64_t span_ns,
            std::index_sequence<Is...>
        ) noexcept
        {
            std::size_t removed = 0;
            ((removed += std::get<Is>(queues_).pruneLagging(ref_ts, span_ns)), ...);
            return removed;
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline void SEAMSynchronizer<QueueCapacity, MsgTs...>::releaseZeroHeadroomEntries(
            std::index_sequence<Is...>
        ) noexcept
        {
            (
                [&]() noexcept {
                    if constexpr (comm::details::HasPoolSlotCountCpt<ChannelMsg<Is>>)
                    {
                        auto& q = std::get<Is>(queues_);
                        while (!q.empty() && q.front().msg->getPoolSlotCount() <= 2U)
                        {
                            q.popFront();
                            ++q.discarded;
                        }
                    }
                }(),
                ...
            );
        }

        template<std::size_t QueueCapacity, typename... MsgTs>
        template<std::size_t... Is>
        inline typename SEAMSynchronizer<QueueCapacity, MsgTs...>::Tuple
        SEAMSynchronizer<QueueCapacity, MsgTs...>::popSyncedTuple(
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
} // namespace mar

#endif //! IMPL__COMM__IPC__SEAM_SYNCHRONIZER_IMPL_HPP
