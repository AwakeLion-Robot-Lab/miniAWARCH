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

#ifndef COMM__IPC__LATEST_TIME_SYNCHRONIZER_HPP
#define COMM__IPC__LATEST_TIME_SYNCHRONIZER_HPP

// C++ standard library
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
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
         * @brief zero-allocation multi-channel rate-driven synchronizer with zero-order hold
         * @tparam MsgTs synchronized message types (`sizeof...(MsgTs) >= 2`)
         * @details implements the ROS 2 `message_filters::sync_policies::LatestTime` algorithm
         *          ([latest_time.hpp](https://github.com/ros2/message_filters/blob/rolling/include/message_filters/sync_policies/latest_time.hpp))
         *          on top of CRTP `BaseSynchronizer` using fixed inline storage, per-channel EMA
         *          arrival-rate and error estimators, automatic late-pivot failover, and
         *          zero-order hold upsampling of slower channels at the fastest active pivot rate.
         *          All channels pushed into one instance must share a consistent monotonic time
         *          base (explicit timestamps, `TimestampTraits`, or `MonotonicTimePoint::now()`
         *          for headerless messages). Copyable message packs support both `trySync()` and
         *          `syncAll()`; move-only handles are supported zero-copy via `syncAll()` with
         *          `(const MsgTs&...)` callbacks. Call `syncAll()` after each batch. Handles
         *          from two-slot pools are released at the end of the batch. Use at least four
         *          slots to retain a borrowed frame between batches.
         */
        template<typename... MsgTs>
        class LatestTimeSynchronizer final:
            public BaseSynchronizer<LatestTimeSynchronizer<MsgTs...>, MsgTs...> {
        public:
            /***
             * @brief CRTP base class alias
             */
            using Base = BaseSynchronizer<LatestTimeSynchronizer<MsgTs...>, MsgTs...>;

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
             * @brief maximum messages drained per channel in one `poll()` call
             */
            static constexpr std::size_t kMaxPollBatch = 1;

            /***
             * @brief default EMA smoothing weight for instantaneous arrival frequency
             */
            static constexpr double kDefaultRateEmaAlpha = 0.9;

            /***
             * @brief default EMA smoothing weight for arrival-rate absolute error
             */
            static constexpr double kDefaultErrorEmaAlpha = 0.3;

            /***
             * @brief default multiplier on smoothed error for step-change and late-pivot checks
             */
            static constexpr double kDefaultMarginFactor = 10.0;

            /***
             * @brief default minimum period multiple before an active pivot is declared late
             */
            static constexpr double kDefaultMinLatePeriodFactor = 2.0;

            /***
             * @brief default upper cap on period-domain late-pivot multiplier under high jitter
             */
            static constexpr double kDefaultMaxLatePeriodFactor = 4.0;

            /***
             * @brief default relative error floor preventing zero-error jitter step-change loops
             */
            static constexpr double kDefaultMinRateErrorRatio = 0.01;

            /***
             * @brief per-channel EMA filter, deterministic late-pivot timeout, and age options
             */
            struct RateOption {
                /***
                 * @brief EMA weight for arrival frequency in `(0.0, 1.0]`
                 */
                double rate_ema_alpha { kDefaultRateEmaAlpha };

                /***
                 * @brief EMA weight for mean absolute frequency error in `(0.0, 1.0]`
                 */
                double error_ema_alpha { kDefaultErrorEmaAlpha };

                /***
                 * @brief margin multiplier (`> 0.0`) detecting rate step changes and jitter spread
                 */
                double rate_step_change_margin_factor { kDefaultMarginFactor };

                /***
                 * @brief minimum expected-period multiple (`> 1.0`) for late-pivot failover
                 */
                double min_late_period_factor { kDefaultMinLatePeriodFactor };

                /***
                 * @brief maximum expected-period multiple (`>= min_late_period_factor`) bounding
                 *        late-pivot failover under high rate jitter
                 */
                double max_late_period_factor { kDefaultMaxLatePeriodFactor };

                /***
                 * @brief relative frequency error floor (`>= 0.0`) stabilizing zero-jitter streams
                 */
                double min_rate_error_ratio { kDefaultMinRateErrorRatio };

                /***
                 * @brief hard upper silence limit (`> 0`) before a pivot channel is declared late
                 *        (`Duration::max()` uses the bounded period-domain multiple only)
                 */
                osal::Duration pivot_timeout { osal::Duration::max() };

                /***
                 * @brief maximum permitted age (`>= 0`) for cached channel samples relative to the
                 *        synchronization frontier (`Duration::max()` disables age expiration)
                 */
                osal::Duration max_age { osal::Duration::max() };
            };

            /***
             * @brief construct a latest-time synchronizer with default EMA parameters
             */
            LatestTimeSynchronizer() noexcept = default;

            /***
             * @brief construct a latest-time synchronizer applying one `RateOption` to all channels
             * @param option validated rate estimation parameters
             * @throw std::invalid_argument when any parameter in `option` is non-finite or out of
             *                              range
             */
            explicit LatestTimeSynchronizer(const RateOption& option);

            /***
             * @brief construct a latest-time synchronizer with per-channel `RateOption` entries
             * @param options validated per-channel rate estimation parameters
             * @throw std::invalid_argument when any entry in `options` is non-finite or out of
             *                              range
             */
            explicit LatestTimeSynchronizer(
                const std::array<RateOption, sizeof...(MsgTs)>& options
            );

            /***
             * @brief destructor releasing any held zero-order-hold messages immediately
             */
            ~LatestTimeSynchronizer() = default;

            /***
             * @brief move constructor transferring cached messages and rate estimators
             */
            LatestTimeSynchronizer(LatestTimeSynchronizer&&) noexcept = default;

            /***
             * @brief move assignment transferring cached messages and rate estimators
             */
            LatestTimeSynchronizer& operator=(LatestTimeSynchronizer&&) noexcept = default;

            /***
             * @brief disable copying
             */
            LatestTimeSynchronizer(const LatestTimeSynchronizer&) = delete;
            LatestTimeSynchronizer& operator=(const LatestTimeSynchronizer&) = delete;

            /***
             * @brief apply one validated `RateOption` to every channel
             * @param option rate estimation parameters
             * @throw std::invalid_argument when `option` is invalid
             */
            void setRateOption(const RateOption& option);

            /***
             * @brief apply a validated `RateOption` to channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @param option rate estimation parameters for channel `I`
             * @throw std::invalid_argument when `option` is invalid
             */
            template<std::size_t I>
            void setRateOption(const RateOption& option)
                requires(I < sizeof...(MsgTs));

            /***
             * @brief apply validated per-channel `RateOption` entries atomically
             * @param options rate estimation parameters for all channels
             * @throw std::invalid_argument when any entry is invalid (leaves state unchanged)
             */
            void setRateOptions(const std::array<RateOption, sizeof...(MsgTs)>& options);

            /***
             * @brief get configured `RateOption` for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return reference to channel `I`'s rate options
             */
            template<std::size_t I>
            [[nodiscard]] const RateOption& getRateOption() const noexcept
                requires(I < sizeof...(MsgTs));

            /***
             * @brief set hard late-pivot timeout for every channel
             * @param timeout positive timeout (`Duration::max()` uses bounded period multiple only)
             * @throw std::invalid_argument when `timeout <= Duration::zero()`
             */
            void setPivotTimeout(osal::Duration timeout);

            /***
             * @brief set hard late-pivot timeout for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @param timeout positive timeout (`Duration::max()` uses bounded period multiple only)
             * @throw std::invalid_argument when `timeout <= Duration::zero()`
             */
            template<std::size_t I>
            void setPivotTimeout(osal::Duration timeout)
                requires(I < sizeof...(MsgTs));

            /***
             * @brief get configured hard late-pivot timeout for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return configured pivot timeout
             */
            template<std::size_t I>
            [[nodiscard]] osal::Duration getPivotTimeout() const noexcept
                requires(I < sizeof...(MsgTs));

            /***
             * @brief set maximum cached message age for every channel
             * @param max_age non-negative age limit (`Duration::max()` disables age expiration)
             * @throw std::invalid_argument when `max_age < Duration::zero()`
             */
            void setMaxAge(osal::Duration max_age);

            /***
             * @brief set maximum cached message age for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @param max_age non-negative age limit (`Duration::max()` disables age expiration)
             * @throw std::invalid_argument when `max_age < Duration::zero()`
             */
            template<std::size_t I>
            void setMaxAge(osal::Duration max_age)
                requires(I < sizeof...(MsgTs));

            /***
             * @brief get configured maximum cached message age for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return configured age limit
             */
            template<std::size_t I>
            [[nodiscard]] osal::Duration getMaxAge() const noexcept
                requires(I < sizeof...(MsgTs));

            /***
             * @brief get count of cached or arriving messages expired by `max_age` on channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return monotonic expired message count
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t getExpiredCount() const noexcept
                requires(I < sizeof...(MsgTs));

            /***
             * @brief advance the age reference and evict samples older than `getMaxAge<I>()`
             * @details Earlier timestamps cannot move this reference back. `reset()` clears it.
             * @param now_ns reference timestamp in signed nanoseconds
             * @return number of cached channel slots cleared
             */
            std::size_t pruneExpired(std::int64_t now_ns) noexcept;

            /***
             * @brief evict cached channel slots older than `now - getMaxAge<I>()`
             * @param now monotonic reference time point
             * @return number of cached channel slots cleared
             */
            std::size_t pruneExpired(osal::MonotonicTimePoint now) noexcept;

            /***
             * @brief evict cached channel slots older than `now - getMaxAge<I>()`
             * @param now realtime reference time point
             * @return number of cached channel slots cleared
             */
            std::size_t pruneExpired(osal::RealtimeTimePoint now) noexcept;

            /***
             * @brief get current smoothed arrival rate estimate in Hz for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return estimated rate in Hz, or `0.0` before channel `I`'s second arrival
             */
            template<std::size_t I>
            [[nodiscard]] double getEstimatedRateHz() const noexcept
                requires(I < sizeof...(MsgTs));

            /***
             * @brief get current smoothed rate error estimate in Hz for channel `I`
             * @tparam I zero-based channel index (`I < kChannelCount`)
             * @return estimated mean absolute rate error in Hz
             */
            template<std::size_t I>
            [[nodiscard]] double getRateErrorHz() const noexcept
                requires(I < sizeof...(MsgTs));

            /***
             * @brief get the most recently selected fastest active pivot channel index
             * @return zero-based pivot channel index, or `std::nullopt` before any pivot trigger
             */
            [[nodiscard]] std::optional<std::size_t> getPivotChannel() const noexcept;

            /***
             * @brief check whether a synchronized zero-order-hold snapshot is pending emission
             * @return `true` when `trySync()` or `syncAll()` will emit a synchronized snapshot
             */
            [[nodiscard]] bool hasPendingSync() const noexcept;

            /***
             * @brief check whether every channel currently holds at least one message
             * @return `true` when all `N` channels have received a message since `reset()`
             */
            [[nodiscard]] bool isAllReady() const noexcept;

        private:
            friend class BaseSynchronizer<LatestTimeSynchronizer<MsgTs...>, MsgTs...>;

            /***
             * @brief sentinel indicating no channel currently has a valid non-late rate
             */
            static constexpr std::size_t kNoPivot = sizeof...(MsgTs);

            /***
             * @brief per-channel latest message holder and telemetry
             */
            template<typename MsgT>
            struct channel_slot_t {
                std::optional<MsgT> msg {};
                std::int64_t timestamp_ns { 0 };
                bool consumed { false };
                std::uint64_t dropped { 0 };
                std::uint64_t out_of_order { 0 };
                std::uint64_t expired { 0 };

                /***
                 * @brief destroy cached message and reset slot telemetry
                 */
                void clear() noexcept;

                void finishBatch() noexcept;

                /***
                 * @brief evict cached message when its age at `now_ns` exceeds `max_age`
                 * @return `true` if a cached message was evicted
                 */
                bool pruneIfExpired(std::int64_t now_ns, osal::Duration max_age) noexcept;
            };

            /***
             * @brief per-channel online EMA arrival-rate and step-change estimator
             */
            struct rate_state_t {
                std::int64_t prev_ns { 0 };
                double hz { 0.0 };
                double error { 0.0 };
                bool initialized { false };
                bool has_error { false };

                /***
                 * @brief update smoothed frequency and error from a new monotonic arrival
                 */
                bool computeHz(std::int64_t now_ns, const RateOption& opt) noexcept;

                /***
                 * @brief check whether this channel has exceeded its expected arrival margin
                 */
                [[nodiscard]] bool
                isLate(std::int64_t now_ns, const RateOption& opt) const noexcept;
            };

            /***
             * @brief validate finite range constraints on one `RateOption`
             * @param option rate estimation parameters to validate
             * @throw std::invalid_argument on invalid coefficients
             */
            static void validateRateOption(const RateOption& option);

            /***
             * @brief CRTP explicit-timestamp push implementation
             */
            template<std::size_t I, typename U>
            bool pushImpl(U&& msg, std::int64_t timestamp_ns) noexcept(
                std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>
            );

            /***
             * @brief CRTP default-timestamp push for headerless messages using monotonic arrival
             */
            template<std::size_t I, typename U>
            bool pushDefaultImpl(
                U&& msg
            ) noexcept(std::is_nothrow_constructible_v<ChannelMsg<I>, U&&>);

            /***
             * @brief CRTP snapshot copy emission (enabled when all `MsgTs` are copy-constructible)
             */
            [[nodiscard]] std::optional<Tuple> trySyncImpl() noexcept(
                (std::is_nothrow_copy_constructible_v<MsgTs> && ...)
            )
                requires(std::copy_constructible<MsgTs> && ...);

            /***
             * @brief CRTP zero-copy callback dispatch for `BaseSynchronizer::syncAll()`
             */
            template<typename Callback>
            bool dispatchNextImpl(Callback& on_sync) noexcept(
                std::invocable<Callback&, const MsgTs&...>
                    ? std::is_nothrow_invocable_v<Callback&, const MsgTs&...>
                    : ((std::is_nothrow_copy_constructible_v<MsgTs> && ...)
                       && std::is_nothrow_invocable_v<Callback&, std::tuple<MsgTs...>&&>)
            )
                requires(
                    std::invocable<Callback&, const MsgTs&...>
                    || (std::invocable<Callback&, std::tuple<MsgTs...> &&>
                        && (std::copy_constructible<MsgTs> && ...))
                );

            /***
             * @brief CRTP state reset implementation (preserves `rate_options_`)
             */
            void resetImpl() noexcept;

            /***
             * @brief CRTP channel occupancy query (`0` or `1`)
             */
            template<std::size_t I>
            [[nodiscard]] std::size_t sizeImpl() const noexcept;

            /***
             * @brief CRTP channel dropped-before-consumption counter query
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t droppedCountImpl() const noexcept;

            /***
             * @brief CRTP channel out-of-order counter query
             */
            template<std::size_t I>
            [[nodiscard]] std::uint64_t outOfOrderCountImpl() const noexcept;

            /***
             * @brief select the fastest active non-late channel index at `now_ns`
             */
            [[nodiscard]] std::size_t findPivot(std::int64_t now_ns) const noexcept;

            /***
             * @brief check whether every channel slot holds a message
             */
            template<std::size_t... Is>
            [[nodiscard]] bool allPresent(std::index_sequence<Is...>) const noexcept;

            /***
             * @brief evict every cached slot whose age at `now_ns` exceeds its `max_age`
             */
            template<std::size_t... Is>
            std::size_t pruneExpiredSlots(std::int64_t now_ns, std::index_sequence<Is...>) noexcept;

            /***
             * @brief mark every channel slot as consumed in an emitted synchronized tuple
             */
            template<std::size_t... Is>
            void markAllConsumed(std::index_sequence<Is...>) noexcept;

            /***
             * @brief clear pending flag, mark slots consumed, and increment `synced_count_`
             */
            void consumePendingSync() noexcept;

            /***
             * @brief copy current zero-order-hold messages into a synchronized tuple
             */
            template<std::size_t... Is>
            [[nodiscard]] Tuple copySnapshot(std::index_sequence<Is...>) const noexcept(
                (std::is_nothrow_copy_constructible_v<MsgTs> && ...)
            )
                requires(std::copy_constructible<MsgTs> && ...);

            /***
             * @brief invoke `on_sync` with const references to all held channel messages
             */
            template<typename Callback, std::size_t... Is>
            void invokeConstRef(Callback& on_sync, std::index_sequence<Is...>) const noexcept(
                std::is_nothrow_invocable_v<Callback&, const MsgTs&...>
            );

            /***
             * @brief per-channel latest message storage
             */
            std::tuple<channel_slot_t<MsgTs>...> slots_ {};

            /***
             * @brief per-channel online arrival-rate estimators indexed directly by channel ID
             */
            std::array<rate_state_t, sizeof...(MsgTs)> rates_ {};

            /***
             * @brief per-channel EMA smoothing and margin options
             */
            std::array<RateOption, sizeof...(MsgTs)> rate_options_ {};

            /***
             * @brief whether a pivot trigger produced an unconsumed synchronized snapshot
             */
            bool pending_sync_ { false };

            /***
             * @brief most recently selected active pivot channel (`kNoPivot` if none)
             */
            std::size_t last_pivot_ { kNoPivot };

            /***
             * @brief latest time supplied by an input or an explicit expiry check
             */
            std::int64_t max_seen_ts_ns_ { std::numeric_limits<std::int64_t>::min() };
        };

    } // namespace ipc
} // namespace comm

using comm::ipc::LatestTimeSynchronizer;
} // namespace mar

#include "miniawarch/impl/comm/ipc/latest_time_synchronizer_impl.hpp"

#endif //! COMM__IPC__LATEST_TIME_SYNCHRONIZER_HPP
