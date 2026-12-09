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
#include "miniawarch/comm/subscriber_base.hpp"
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
         * @brief customization point extracting a signed nanosecond timestamp from `MsgT`
         * @tparam MsgT message type
         * @details auto-detects fields in precedence order: `timestamp_ns`, `timestamp_us`
         *          (converted via saturating `Duration::fromMicroseconds`), then `timestamp`
         *          (`MonotonicTimePoint`, `RealtimeTimePoint`, or numeric integer nanoseconds).
         *          Specialize `TimestampTraits<MyMsg>` for custom message layouts.
         */
        template<typename MsgT>
        struct TimestampTraits;

        /***
         * @brief concept satisfied when `TimestampTraits<MsgT>::nanoseconds(msg)` returns `int64_t`
         * @tparam MsgT candidate message type
         */
        template<typename MsgT>
        concept HasTimestampTraits = requires(const MsgT& msg) {
            { TimestampTraits<MsgT>::nanoseconds(msg) } noexcept -> std::same_as<std::int64_t>;
        };

        /***
         * @brief concept matching a callback invoked with `(const MsgTs&...)` or `(std::tuple&&)`
         * @tparam Callback candidate callback type
         * @tparam MsgTs synchronized channel message types
         */
        template<typename Callback, typename... MsgTs>
        concept SeamSyncCallback = std::invocable<Callback&, const MsgTs&...>
            || std::invocable<Callback&, std::tuple<MsgTs...>&&>;

        /***
         * @brief zero-allocation multi-channel optimal message synchronizer with bounded disparity
         * @tparam QueueCapacity fixed per-channel ring capacity (`>= 1`)
         * @tparam MsgTs synchronized message types (`sizeof...(MsgTs) >= 2`)
         * @details implements the IEEE RTSS 2023 SEAM algorithm (Sun et al.,
         *          [seam_synchronizer](https://github.com/tianyiwanggithub/seam_synchronizer))
         *          for arbitrary `N >= 2` channels using fixed inline storage, nanosecond
         *          `osal::Duration` disparity bounds, non-decreasing per-channel monotonicity
         *          checks, and exact unsigned front pruning across skewed arrivals. Supports
         *          both copyable and move-only message/handle types.
         */
        template<std::size_t QueueCapacity, typename... MsgTs>
        class SeamSynchronizer {
        public:
            static_assert(
                QueueCapacity >= 1,
                "SeamSynchronizer requires QueueCapacity >= 1"
            );
            static_assert(
                sizeof...(MsgTs) >= 2,
                "SeamSynchronizer requires at least 2 message channels"
            );
            static_assert(
                (std::is_nothrow_move_constructible_v<MsgTs> && ...),
                "SeamSynchronizer requires nothrow move-constructible message types"
            );

            /***
             * @brief number of synchronized input channels
             */
            static constexpr std::size_t kChannelCount = sizeof...(MsgTs);

            /***
             * @brief fixed ring capacity per channel
             */
            static constexpr std::size_t kQueueCapacity = QueueCapacity;

            /***
             * @brief synchronized output tuple holding one message per channel
             */
            using Tuple = std::tuple<MsgTs...>;

            /***
             * @brief message type at channel index `I`
             * @tparam I zero-based channel index
             */
            template<std::size_t I>
            using ChannelMsg = std::tuple_element_t<I, Tuple>;

            /***
             * @brief construct a SEAM synchronizer with a non-negative disparity bound
             * @param max_disparity maximum allowed `max(ts) - min(ts)` across channels
             * @throw std::invalid_argument when `max_disparity < Duration::zero()`
             */
            explicit SeamSynchronizer(osal::Duration max_disparity);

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
             * @brief push a message with an explicit nanosecond timestamp into channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @tparam U message type convertible to `ChannelMsg<I>`
             * @param msg message value to buffer (copied or moved)
             * @param timestamp_ns signed nanosecond timestamp
             * @return `true` if accepted; `false` if rejected for timestamp regression
             */
            template<std::size_t I, typename U = ChannelMsg<I>>
            bool push(U&& msg, std::int64_t timestamp_ns) noexcept(
                std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
            )
                requires std::constructible_from<ChannelMsg<I>, U&&>;

            /***
             * @brief push a message with an explicit monotonic time point into channel `I`
             * @tparam I zero-based channel index
             * @tparam U message type convertible to `ChannelMsg<I>`
             * @param msg message value to buffer
             * @param timestamp monotonic timestamp
             * @return `true` if accepted; `false` if rejected as out of order
             */
            template<std::size_t I, typename U = ChannelMsg<I>>
            bool push(U&& msg, osal::MonotonicTimePoint timestamp) noexcept(
                std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
            )
                requires std::constructible_from<ChannelMsg<I>, U&&>;

            /***
             * @brief push a message with an explicit realtime time point into channel `I`
             * @tparam I zero-based channel index
             * @tparam U message type convertible to `ChannelMsg<I>`
             * @param msg message value to buffer
             * @param timestamp wall-clock timestamp
             * @return `true` if accepted; `false` if rejected as out of order
             */
            template<std::size_t I, typename U = ChannelMsg<I>>
            bool push(U&& msg, osal::RealtimeTimePoint timestamp) noexcept(
                std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
            )
                requires std::constructible_from<ChannelMsg<I>, U&&>;

            /***
             * @brief push a message into channel `I` using `TimestampTraits<ChannelMsg<I>>`
             * @tparam I zero-based channel index
             * @tparam U message type convertible to `ChannelMsg<I>`
             * @param msg message carrying a timestamp supported by `TimestampTraits`
             * @return `true` if accepted; `false` if rejected as out of order
             */
            template<std::size_t I, typename U = ChannelMsg<I>>
            bool push(U&& msg) noexcept(
                std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
            )
                requires(HasTimestampTraits<ChannelMsg<I>>
                         && std::same_as<std::remove_cvref_t<U>, ChannelMsg<I>>
                         && std::constructible_from<ChannelMsg<I>, U&&>);

            /***
             * @brief execute SEAM optimal front-pruning and pop one synchronized tuple if ready
             * @return synchronized tuple whose disparity is `<= bound()`, or `std::nullopt`
             */
            [[nodiscard]] std::optional<Tuple> trySync() noexcept;

            /***
             * @brief drain all currently matchable synchronized tuples and invoke `on_sync`
             * @tparam Callback callable satisfying `SeamSyncCallback<Callback, MsgTs...>`
             * @param on_sync callback invoked once per synchronized tuple
             * @return number of synchronized tuples emitted
             */
            template<typename Callback>
                requires SeamSyncCallback<Callback, MsgTs...>
            std::size_t syncAll(Callback&& on_sync);

            /***
             * @brief poll available messages from `SubscriberLike` channels into internal rings
             * @tparam SubTs subscriber types matching `SubscriberLike<SubTs, MsgTs>`
             * @param subscribers one subscriber reference per channel
             * @return total number of newly accepted messages across all channels
             * @details drains up to `QueueCapacity` messages per channel per call; latest-wins
             *          subscribers deliver at most one newest sample per poll while FIFO
             *          subscribers drain queued samples up to `QueueCapacity`
             */
            template<typename... SubTs>
                requires(sizeof...(SubTs) == sizeof...(MsgTs)
                         && (SubscriberLike<SubTs, MsgTs> && ...)
                         && (HasTimestampTraits<MsgTs> && ...)
                         && (std::default_initializable<MsgTs> && ...))
            std::size_t poll(SubTs&... subscribers) noexcept(
                (std::is_nothrow_default_constructible_v<MsgTs> && ...)
                && (noexcept(std::declval<SubTs&>().subscribe(std::declval<MsgTs&>())) && ...)
            );

            /***
             * @brief poll all subscribers and dispatch all ready synchronized tuples to `on_sync`
             * @tparam Callback callable satisfying `SeamSyncCallback<Callback, MsgTs...>`
             * @tparam SubTs subscriber types matching `SubscriberLike<SubTs, MsgTs>`
             * @param on_sync callback invoked once per synchronized tuple
             * @param subscribers one subscriber reference per channel
             * @return number of synchronized tuples emitted
             */
            template<typename Callback, typename... SubTs>
                requires(SeamSyncCallback<Callback, MsgTs...>
                         && sizeof...(SubTs) == sizeof...(MsgTs)
                         && (SubscriberLike<SubTs, MsgTs> && ...)
                         && (HasTimestampTraits<MsgTs> && ...)
                         && (std::default_initializable<MsgTs> && ...))
            std::size_t pollAndSync(Callback&& on_sync, SubTs&... subscribers);

            /***
             * @brief clear all buffered messages and per-channel monotonicity state (keeps bound)
             */
            void reset() noexcept;

            /***
             * @brief get current buffered message count in channel `I`
             * @tparam I zero-based channel index
             * @return queued message count in `[0, QueueCapacity]`
             */
            template<std::size_t I>
            [[nodiscard]] std::size_t size() const noexcept;

            /***
             * @brief get overflow eviction count for channel `I`
             * @tparam I zero-based channel index
             * @return total oldest messages evicted when channel `I` reached `QueueCapacity`
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t droppedCount() const noexcept;

            /***
             * @brief get SEAM disparity-pruned message count for channel `I`
             * @tparam I zero-based channel index
             * @return total messages discarded because `t_max - t_front > bound()`
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t discardedCount() const noexcept;

            /***
             * @brief get out-of-order rejected message count for channel `I`
             * @tparam I zero-based channel index
             * @return total messages rejected for timestamp regression
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t outOfOrderCount() const noexcept;

            /***
             * @brief get total synchronized tuples emitted since construction or `reset()`
             * @return synchronized tuple count
             */
            [[nodiscard]] std::uint64_t syncedCount() const noexcept;

        private:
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

                [[nodiscard]] bool empty() const noexcept;
                [[nodiscard]] entry_t<MsgT>& front() noexcept;
                [[nodiscard]] const entry_t<MsgT>& front() const noexcept;

                template<typename U>
                void pushOverwriteOldest(U&& msg, std::int64_t ts_ns) noexcept(
                    std::is_nothrow_constructible_v<MsgT, U&&>
                );

                void popFront() noexcept;
                void clear() noexcept;
            };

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
             * @brief drain up to `QueueCapacity` available messages from subscriber `I`
             */
            template<std::size_t I, typename SubT>
            std::size_t pollChannel(SubT& sub) noexcept(
                std::is_nothrow_default_constructible_v<ChannelMsg<I>>
                && noexcept(std::declval<SubT&>().subscribe(std::declval<ChannelMsg<I>&>()))
            );

            /***
             * @brief compute exact unsigned nanosecond difference (`newer_ns >= older_ns`)
             */
            [[nodiscard]] static constexpr std::uint64_t
            nonNegativeDiffNs(std::int64_t newer_ns, std::int64_t older_ns) noexcept;

            /***
             * @brief maximum allowed inter-channel disparity
             */
            osal::Duration bound_ { osal::Duration::zero() };

            /***
             * @brief fixed-capacity inline ring queues for all `N` channels
             */
            std::tuple<channel_queue_t<MsgTs>...> queues_ {};

            /***
             * @brief total number of synchronized tuples emitted
             */
            std::uint64_t synced_count_ { 0 };
        };

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/ipc/seam_synchronizer_impl.hpp"

#endif //! COMM__IPC__SEAM_SYNCHRONIZER_HPP
