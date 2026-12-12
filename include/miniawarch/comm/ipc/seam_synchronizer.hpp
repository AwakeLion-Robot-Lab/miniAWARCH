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
namespace miniawarch {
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
         *          non-decreasing per-channel monotonicity checks, and exact unsigned front
         *          pruning across skewed arrivals. Supports both copyable and move-only
         *          message/handle types.
         */
        template<std::size_t QueueCapacity, typename... MsgTs>
        class SeamSynchronizer final:
            public BaseSynchronizer<SeamSynchronizer<QueueCapacity, MsgTs...>, MsgTs...> {
        public:
            static_assert(
                QueueCapacity >= 1,
                "SeamSynchronizer requires QueueCapacity >= 1"
            );

            /***
             * @brief CRTP base class alias
             */
            using Base = BaseSynchronizer<SeamSynchronizer<QueueCapacity, MsgTs...>, MsgTs...>;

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
             * @brief construct a SEAM synchronizer with a non-negative disparity bound
             * @param max_disparity maximum allowed `max(ts) - min(ts)` across channels
             * @throw std::invalid_argument when `max_disparity < Duration::zero()`
             */
            explicit SeamSynchronizer(osal::Duration max_disparity);

            /***
             * @brief destructor releasing any buffered entries immediately
             */
            ~SeamSynchronizer() = default;

            /***
             * @brief move constructor transferring channel rings and bound
             */
            SeamSynchronizer(SeamSynchronizer&&) noexcept = default;

            /***
             * @brief move assignment transferring channel rings and bound
             */
            SeamSynchronizer& operator=(SeamSynchronizer&&) noexcept = default;

            /***
             * @brief disable copying
             */
            SeamSynchronizer(const SeamSynchronizer&) = delete;
            SeamSynchronizer& operator=(const SeamSynchronizer&) = delete;

            /***
             * @brief update the maximum allowed time disparity bound
             * @param max_disparity non-negative disparity bound
             * @throw std::invalid_argument when `max_disparity < Duration::zero()`
             */
            void setBound(osal::Duration max_disparity);

            /***
             * @brief get current maximum allowed time disparity bound
             * @return disparity bound
             */
            [[nodiscard]] osal::Duration bound() const noexcept;

            /***
             * @brief get SEAM disparity-pruned message count for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return total messages discarded because `t_max - t_front > bound()`
             */
            template<std::size_t I>
                requires(I < sizeof...(MsgTs))
            [[nodiscard]] std::uint64_t discardedCount() const noexcept;

        private:
            friend class BaseSynchronizer<SeamSynchronizer<QueueCapacity, MsgTs...>, MsgTs...>;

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
                 * @brief append an entry, overwriting the oldest entry when full
                 */
                void pushOverwriteOldest(MsgT&& msg, std::int64_t ts_ns) noexcept;

                /***
                 * @brief destroy and remove the oldest buffered entry
                 */
                void popFront() noexcept;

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
             * @brief CRTP state reset implementation (keeps `bound_`)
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
            [[nodiscard]] std::pair<std::int64_t, std::int64_t>
            frontTimeRange(std::index_sequence<Is...>) const noexcept;

            /***
             * @brief discard every channel front whose lag from `max_ts` exceeds `bound_`
             */
            template<std::size_t... Is>
            void pruneExpiredFronts(std::int64_t max_ts, std::index_sequence<Is...>) noexcept;

            /***
             * @brief pop one message from every channel front into a synchronized tuple
             */
            template<std::size_t... Is>
            [[nodiscard]] Tuple popSyncedTuple(std::index_sequence<Is...>) noexcept;

            /***
             * @brief maximum allowed inter-channel disparity
             */
            osal::Duration bound_ { osal::Duration::zero() };

            /***
             * @brief fixed-capacity inline ring queues for all `N` channels
             */
            std::tuple<channel_queue_t<MsgTs>...> queues_ {};
        };

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp"

#endif //! COMM__IPC__SEAM_SYNCHRONIZER_HPP
