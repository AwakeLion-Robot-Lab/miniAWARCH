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

#ifndef COMM__IPC__SEAM_SYNCHRONIZER_HPP
#define COMM__IPC__SEAM_SYNCHRONIZER_HPP

// C++ standard library
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <tuple>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/base_synchronizer.hpp"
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
     * @brief local POSIX shared-memory inter-process communication
     */
    namespace ipc {
        /***
         * @brief zero-allocation multi-channel optimal message synchronizer with bounded disparity
         * @tparam QueueCapacity fixed per-channel ring capacity (`>= 1`)
         * @tparam MsgTs synchronized message types (`sizeof...(MsgTs) >= 2`)
         * @details implements the IEEE RTSS 2023 SEAM algorithm (Sun et al.,
         *          [seam_synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer))
         *          for arbitrary `N >= 2` channels on top of CRTP `BaseSynchronizer`, using
         *          fixed inline storage, nanosecond `osal::Duration` disparity bounds,
         *          non-decreasing per-channel monotonicity checks, exact unsigned front
         *          pruning across skewed arrivals, and a configurable pending time span.
         *          Pool handles leave two slots for the latest frame and next write. For a
         *          two-slot pool, push all available inputs and call `trySync()` each round
         *          to release unmatched handles before the next publication burst.
         */
        template<std::size_t QueueCapacity, typename... MsgTs>
        class SEAMSynchronizer final:
            public BaseSynchronizer<SEAMSynchronizer<QueueCapacity, MsgTs...>, MsgTs...> {
        public:
            static_assert(QueueCapacity >= 1, "SEAMSynchronizer requires QueueCapacity >= 1");

            /***
             * @brief CRTP base class alias
             */
            using Base = BaseSynchronizer<SEAMSynchronizer<QueueCapacity, MsgTs...>, MsgTs...>;

            /***
             * @brief synchronized output tuple holding one message per channel
             */
            using Tuple = typename Base::Tuple;

            /***
             * @brief message type at channel index `I`
             * @tparam I zero-based channel index
             */
            template<std::size_t I>
            using ChannelMsg = typename Base::template ChannelMsg<I>;

            /***
             * @brief fixed ring capacity per channel
             */
            static constexpr std::size_t kQueueCapacity = QueueCapacity;

            /***
             * @brief maximum messages drained per channel in one `poll()` call
             */
            static constexpr std::size_t kMaxPollBatch = QueueCapacity;

            /***
             * @brief construct a SEAM synchronizer with disparity bound and optional retention span
             * @param max_disparity maximum allowed `max(ts) - min(ts)` across channels
             * @param max_pending_span optional maximum unmatched age before stale fronts are
             *                         pruned (`Duration::max()` disables age pruning)
             * @throw std::invalid_argument when `max_disparity < 0` or `max_pending_span < 0`
             */
            explicit SEAMSynchronizer(
                osal::Duration max_disparity,
                osal::Duration max_pending_span = osal::Duration::max()
            );

            /***
             * @brief destructor releasing any buffered entries immediately
             */
            ~SEAMSynchronizer() = default;

            /***
             * @brief move constructor transferring channel rings and max disparity
             */
            SEAMSynchronizer(SEAMSynchronizer&&) noexcept = default;

            /***
             * @brief move assignment transferring channel rings and max disparity
             */
            SEAMSynchronizer& operator=(SEAMSynchronizer&&) noexcept = default;

            /***
             * @brief disable copying
             */
            SEAMSynchronizer(const SEAMSynchronizer&) = delete;
            SEAMSynchronizer& operator=(const SEAMSynchronizer&) = delete;

            /***
             * @brief update the maximum allowed time disparity
             * @param max_disparity non-negative maximum disparity
             * @throw std::invalid_argument when `max_disparity < Duration::zero()`
             */
            void setMaxDisparity(osal::Duration max_disparity);

            /***
             * @brief get current maximum allowed time disparity
             * @return maximum disparity
             */
            [[nodiscard]] osal::Duration getMaxDisparity() const noexcept;

            /***
             * @brief update the maximum unmatched retention span across all channels
             * @param max_span non-negative span (`Duration::max()` disables age pruning)
             * @throw std::invalid_argument when `max_span < Duration::zero()`
             */
            void setMaxPendingSpan(osal::Duration max_span);

            /***
             * @brief get current maximum unmatched retention span
             * @return retention span (`Duration::max()` when disabled)
             */
            [[nodiscard]] osal::Duration getMaxPendingSpan() const noexcept;

            /***
             * @brief set an application occupancy cap for channel `I` within `[1, QueueCapacity]`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @param limit maximum buffered entries retained in channel `I`
             * @throw std::invalid_argument when `limit == 0` or `limit > QueueCapacity`
             */
            template<std::size_t I>
            void setMaxBuffered(std::size_t limit)
                requires(I < sizeof...(MsgTs));

            /***
             * @brief get configured application occupancy cap for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return occupancy cap in `[1, QueueCapacity]`
             */
            template<std::size_t I>
            [[nodiscard]] std::size_t getMaxBuffered() const noexcept
                requires(I < sizeof...(MsgTs));

            /***
             * @brief prune buffered fronts across all channels older than
             *        `now_ns - getMaxPendingSpan()`
             * @param now_ns reference timestamp in signed nanoseconds. The latest reference
             *               also applies to delayed arrivals until `reset()`.
             * @return total number of stale entries discarded across all channels
             */
            std::size_t pruneStale(std::int64_t now_ns) noexcept;

            /***
             * @brief prune buffered fronts older than `now - getMaxPendingSpan()`
             * @param now monotonic reference time point
             * @return total number of stale entries discarded across all channels
             */
            std::size_t pruneStale(osal::MonotonicTimePoint now) noexcept;

            /***
             * @brief prune buffered fronts older than `now - getMaxPendingSpan()`
             * @param now realtime reference time point
             * @return total number of stale entries discarded across all channels
             */
            std::size_t pruneStale(osal::RealtimeTimePoint now) noexcept;

            /***
             * @brief get SEAM disparity-pruned message count for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return unmatched messages removed by disparity, age, or two-slot pool limits
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t getDiscardedCount() const noexcept
                requires(I < sizeof...(MsgTs));

        private:
            friend class BaseSynchronizer<SEAMSynchronizer<QueueCapacity, MsgTs...>, MsgTs...>;

            /***
             * @brief timestamped queue element stored inline inside a channel ring
             */
            template<typename MsgT>
            struct entry_t {
                std::int64_t timestamp_ns { 0 };
                std::optional<MsgT> msg {};
            };

            /***
             * @brief fixed-capacity inline FIFO ring buffer for one sensor channel
             */
            template<typename MsgT>
            struct channel_queue_t {
                std::array<entry_t<MsgT>, QueueCapacity> storage {};
                std::size_t head { 0 };
                std::size_t count { 0 };
                std::size_t max_buffered { QueueCapacity };
                std::int64_t last_ts_ns { 0 };
                bool has_last_ts { false };
                std::uint64_t dropped { 0 };
                std::uint64_t discarded { 0 };
                std::uint64_t out_of_order { 0 };

                /***
                 * @brief check whether this channel ring holds no entries
                 */
                [[nodiscard]] bool empty() const noexcept;

                /***
                 * @brief access the oldest buffered entry
                 */
                [[nodiscard]] entry_t<MsgT>& front() noexcept;

                /***
                 * @brief read-only access to the oldest buffered entry
                 */
                [[nodiscard]] const entry_t<MsgT>& front() const noexcept;

                /***
                 * @brief append an entry while enforcing `limit` (`1 <= limit <= QueueCapacity`)
                 */
                void pushBounded(MsgT&& msg, std::int64_t ts_ns, std::size_t limit) noexcept;

                /***
                 * @brief destroy and remove the oldest buffered entry
                 */
                void popFront() noexcept;

                /***
                 * @brief discard leading entries older than `ref_ts - span_ns`
                 * @return number of entries removed from this channel
                 */
                std::size_t pruneLagging(std::int64_t ref_ts, std::uint64_t span_ns) noexcept;

                /***
                 * @brief destroy all buffered entries and reset channel counters
                 */
                void clear() noexcept;
            };

            /***
             * @brief CRTP explicit-timestamp push implementation
             */
            template<std::size_t I, typename U>
            bool pushImpl(U&& msg, std::int64_t timestamp_ns) noexcept(
                std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
            );

            /***
             * @brief CRTP SEAM optimal front-pruning and pop implementation
             */
            [[nodiscard]] std::optional<Tuple> trySyncImpl() noexcept;

            /***
             * @brief CRTP state reset implementation (keeps `max_disparity_`)
             */
            void resetImpl() noexcept;

            /***
             * @brief CRTP channel queue length query
             */
            template<std::size_t I>
            [[nodiscard]] std::size_t sizeImpl() const noexcept;

            /***
             * @brief CRTP channel overflow eviction count query
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t droppedCountImpl() const noexcept;

            /***
             * @brief CRTP channel out-of-order count query
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t outOfOrderCountImpl() const noexcept;

            /***
             * @brief check whether every channel currently holds at least one entry
             */
            template<std::size_t... Is>
            [[nodiscard]] bool allNonEmpty(std::index_sequence<Is...>) const noexcept;

            /***
             * @brief compute `(min_ts, max_ts)` across all channel fronts
             */
            template<std::size_t... Is>
            [[nodiscard]] std::pair<std::int64_t, std::int64_t> frontTimeRange(
                std::index_sequence<Is...>
            ) const noexcept;

            /***
             * @brief discard every channel front whose lag from `ref_ts` exceeds `span_ns`
             */
            template<std::size_t... Is>
            std::size_t pruneLaggingFronts(
                std::int64_t ref_ts,
                std::uint64_t span_ns,
                std::index_sequence<Is...>
            ) noexcept;

            /***
             * @brief release unmatched entries backed by 2-slot pools (`getPoolSlotCount() <= 2`)
             *        so active publishers retain both slots between intermittent polls
             */
            template<std::size_t... Is>
            void releaseZeroHeadroomEntries(std::index_sequence<Is...>) noexcept;

            /***
             * @brief pop one message from every channel front into a synchronized tuple
             */
            template<std::size_t... Is>
            [[nodiscard]] Tuple popSyncedTuple(std::index_sequence<Is...>) noexcept;

            /***
             * @brief maximum allowed inter-channel disparity
             */
            osal::Duration max_disparity_ { osal::Duration::zero() };

            /***
             * @brief optional maximum unmatched retention span (`Duration::max()` disables)
             */
            osal::Duration max_pending_span_ { osal::Duration::max() };

            /***
             * @brief highest timestamp observed across all channels since construction or reset
             */
            std::int64_t max_seen_ts_ns_ { 0 };

            /***
             * @brief whether any channel has received at least one message
             */
            bool has_max_seen_ts_ { false };

            /***
             * @brief fixed-capacity inline ring queues for all `N` channels
             */
            std::tuple<channel_queue_t<MsgTs>...> queues_ {};
        };

    } // namespace ipc
} // namespace comm

using comm::ipc::SEAMSynchronizer;
} // namespace mar

#include "miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp"

#endif //! COMM__IPC__SEAM_SYNCHRONIZER_HPP
