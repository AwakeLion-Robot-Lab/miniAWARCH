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

#ifndef COMM__BASE_SYNCHRONIZER_HPP
#define COMM__BASE_SYNCHRONIZER_HPP

// C++ standard library
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <optional>
#include <tuple>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/base_subscriber.hpp"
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
     * @brief internal implementation details
     */
    namespace details {
        template<typename T>
        concept HasPoolSlotCountCpt = requires(const T& value) {
            { value.getPoolSlotCount() } noexcept -> std::convertible_to<std::size_t>;
        };

        /***
         * @brief numeric integer type excluding `bool` and character types
         * @tparam T candidate integer type
         */
        template<typename T>
        concept NumericTimestampIntCpt =
            std::is_integral_v<T> && !std::same_as<T, bool> && !std::same_as<T, char>
            && !std::same_as<T, signed char> && !std::same_as<T, unsigned char>
            && !std::same_as<T, wchar_t> && !std::same_as<T, char8_t> && !std::same_as<T, char16_t>
            && !std::same_as<T, char32_t>;

        /***
         * @brief saturate an integral timestamp into signed 64-bit bounds
         * @tparam IntT source integral type
         * @param value input timestamp value
         * @return clamped signed 64-bit integer
         */
        template<typename IntT>
        constexpr std::int64_t clampToInt64(IntT value) noexcept
        {
            constexpr std::int64_t kMaxI64 = std::numeric_limits<std::int64_t>::max();
            constexpr std::int64_t kMinI64 = std::numeric_limits<std::int64_t>::min();
            if (std::cmp_greater(value, kMaxI64))
            {
                return kMaxI64;
            }
            if (std::cmp_less(value, kMinI64)) // GCOVR_EXCL_BR_LINE
            {
                return kMinI64; // GCOVR_EXCL_LINE
            }
            return static_cast<std::int64_t>(value);
        }

        /***
         * @brief concept detecting numeric `timestamp_ns` field
         * @tparam T candidate message type
         */
        template<typename T>
        concept HasTimestampNsFieldCpt = requires(const T& m) {
            requires NumericTimestampIntCpt<std::remove_cvref_t<decltype(m.timestamp_ns)>>;
        };

        /***
         * @brief concept detecting numeric `timestamp_ns()` const accessor method
         * @tparam T candidate message type
         */
        template<typename T>
        concept HasTimestampNsMethodCpt = requires(const T& m) {
            requires NumericTimestampIntCpt<std::remove_cvref_t<decltype(m.timestamp_ns())>>;
        };

        /***
         * @brief concept detecting numeric `timestamp_us` field
         * @tparam T candidate message type
         */
        template<typename T>
        concept HasTimestampUsFieldCpt = requires(const T& m) {
            requires NumericTimestampIntCpt<std::remove_cvref_t<decltype(m.timestamp_us)>>;
        };

        /***
         * @brief concept detecting numeric `timestamp_us()` const accessor method
         * @tparam T candidate message type
         */
        template<typename T>
        concept HasTimestampUsMethodCpt = requires(const T& m) {
            requires NumericTimestampIntCpt<std::remove_cvref_t<decltype(m.timestamp_us())>>;
        };

        /***
         * @brief concept matching monotonic/realtime time points or integer nanosecond values
         * @tparam T candidate timestamp value type
         */
        template<typename T>
        concept TimestampValueCpt = std::same_as<T, osal::MonotonicTimePoint>
            || std::same_as<T, osal::RealtimeTimePoint> || NumericTimestampIntCpt<T>;

        /***
         * @brief convert a `TimestampValueCpt` to signed 64-bit nanoseconds
         * @tparam ValueT time point or integral nanosecond type
         * @param value source timestamp value
         * @return signed nanosecond timestamp
         */
        template<TimestampValueCpt ValueT>
        constexpr std::int64_t toTimestampNs(const ValueT& value) noexcept
        {
            if constexpr (std::same_as<ValueT, osal::MonotonicTimePoint>
                          || std::same_as<ValueT, osal::RealtimeTimePoint>)
            {
                return value.nanoseconds();
            }
            else
            {
                return clampToInt64(value);
            }
        }

        /***
         * @brief concept detecting `timestamp` field as time point or numeric nanoseconds
         * @tparam T candidate message type
         */
        template<typename T>
        concept HasTimestampFieldCpt = requires(const T& m) {
            requires TimestampValueCpt<std::remove_cvref_t<decltype(m.timestamp)>>;
        };

        /***
         * @brief concept detecting `timestamp()` const accessor returning time point or integer ns
         * @tparam T candidate message type
         */
        template<typename T>
        concept HasTimestampMethodCpt = requires(const T& m) {
            requires TimestampValueCpt<std::remove_cvref_t<decltype(m.timestamp())>>;
        };

        /***
         * @brief concept matching a synchronizer channel supporting 1-arg `push<I>(MsgT&&)`
         * @tparam SyncT synchronizer type
         * @tparam I zero-based channel index
         * @tparam MsgT channel message type
         */
        template<typename SyncT, std::size_t I, typename MsgT>
        concept CanPushDefaultChannelCpt = requires(SyncT& s, MsgT&& m) {
            { s.template push<I>(std::move(m)) } -> std::convertible_to<bool>;
        };

        /***
         * @brief check whether `SyncT` supports 1-arg `push<I>(MsgT&&)` across every channel
         * @tparam SyncT synchronizer type
         * @tparam IndexSeq channel index sequence
         * @tparam MsgTs synchronized channel message types
         */
        template<typename SyncT, typename IndexSeq, typename... MsgTs>
        struct CanPushDefaultAll: std::false_type {};

        /***
         * @brief index-sequence specialization expanding 1-arg `push<I>` checks over all channels
         * @tparam SyncT synchronizer type
         * @tparam Is zero-based channel indices
         * @tparam MsgTs synchronized channel message types
         */
        template<typename SyncT, std::size_t... Is, typename... MsgTs>
        struct CanPushDefaultAll<SyncT, std::index_sequence<Is...>, MsgTs...>:
            std::bool_constant<(CanPushDefaultChannelCpt<SyncT, Is, MsgTs> && ...)> {};

        /***
         * @brief concept matching one synchronizer channel's explicit push and telemetry queries
         * @tparam SyncT synchronizer type
         * @tparam I zero-based channel index
         * @tparam MsgT channel message type
         */
        template<typename SyncT, std::size_t I, typename MsgT>
        concept SatisfiesSyncChannelCpt = requires(SyncT& s, const SyncT& cs, MsgT&& m) {
            { s.template push<I>(std::move(m), std::int64_t {}) } -> std::convertible_to<bool>;
            { cs.template getSize<I>() } -> std::convertible_to<std::size_t>;
            { cs.template getDroppedCount<I>() } -> std::convertible_to<std::uint64_t>;
            { cs.template getOutOfOrderCount<I>() } -> std::convertible_to<std::uint64_t>;
        };

        /***
         * @brief check whether `SyncT` satisfies explicit-timestamp push and per-channel queries
         * @tparam SyncT synchronizer type
         * @tparam IndexSeq channel index sequence
         * @tparam MsgTs synchronized channel message types
         */
        template<typename SyncT, typename IndexSeq, typename... MsgTs>
        struct SatisfiesSyncChannels: std::false_type {};

        /***
         * @brief index-sequence specialization checking explicit push and telemetry queries
         * @tparam SyncT synchronizer type
         * @tparam Is zero-based channel indices
         * @tparam MsgTs synchronized channel message types
         */
        template<typename SyncT, std::size_t... Is, typename... MsgTs>
        struct SatisfiesSyncChannels<SyncT, std::index_sequence<Is...>, MsgTs...>:
            std::bool_constant<(SatisfiesSyncChannelCpt<SyncT, Is, MsgTs> && ...)> {};

        /***
         * @brief concept matching a derived synchronizer implementing `trySyncImpl()`
         * @tparam Self concrete derived synchronizer type
         * @tparam Tuple synchronized output tuple type
         */
        template<typename Self, typename Tuple>
        concept HasTrySyncCpt = requires(Self& s) {
            { s.trySyncImpl() } -> std::same_as<std::optional<Tuple>>;
        };

        /***
         * @brief concept matching a derived synchronizer implementing `dispatchNextImpl(cb)`
         * @tparam Self concrete derived synchronizer type
         * @tparam Callback synchronized callback type
         */
        template<typename Self, typename Callback>
        concept HasDispatchNextCpt = requires(Self& s, Callback& cb) {
            { s.dispatchNextImpl(cb) } -> std::same_as<bool>;
        };
    } // namespace details

    /***
     * @brief customization point extracting a signed nanosecond timestamp from `MsgT`
     * @tparam MsgT message type
     * @details auto-detects fields or const accessor methods in precedence order:
     *          `timestamp_ns`, `timestamp_us` (converted via saturating
     *          `Duration::fromMicroseconds`), then `timestamp` (`MonotonicTimePoint`,
     *          `RealtimeTimePoint`, or numeric integer nanoseconds). Specialize
     *          `TimestampTraits<MyMsg>` for custom message layouts.
     */
    template<typename MsgT>
    struct TimestampTraits {
        /***
         * @brief extract signed nanosecond timestamp from supported message fields or accessors
         * @param msg source message
         * @return signed nanosecond timestamp
         */
        static constexpr std::int64_t nanoseconds(const MsgT& msg) noexcept
            requires(
                details::HasTimestampNsFieldCpt<MsgT> || details::HasTimestampNsMethodCpt<MsgT>
                || details::HasTimestampUsFieldCpt<MsgT> || details::HasTimestampUsMethodCpt<MsgT>
                || details::HasTimestampFieldCpt<MsgT> || details::HasTimestampMethodCpt<MsgT>
            )
        {
            if constexpr (details::HasTimestampNsFieldCpt<MsgT>)
            {
                return details::clampToInt64(msg.timestamp_ns);
            }
            else if constexpr (details::HasTimestampNsMethodCpt<MsgT>)
            {
                return details::clampToInt64(msg.timestamp_ns());
            }
            else if constexpr (details::HasTimestampUsFieldCpt<MsgT>)
            {
                return osal::Duration::fromMicroseconds(details::clampToInt64(msg.timestamp_us))
                    .nanoseconds();
            }
            else if constexpr (details::HasTimestampUsMethodCpt<MsgT>)
            {
                return osal::Duration::fromMicroseconds(details::clampToInt64(msg.timestamp_us()))
                    .nanoseconds();
            }
            else if constexpr (details::HasTimestampFieldCpt<MsgT>)
            {
                return details::toTimestampNs(msg.timestamp);
            }
            else
            {
                return details::toTimestampNs(msg.timestamp());
            }
        }
    };

    /***
     * @brief concept satisfied when `TimestampTraits<MsgT>::nanoseconds(msg)` returns `int64_t`
     * @tparam MsgT candidate message type
     */
    template<typename MsgT>
    concept HasTimestampTraitsCpt = requires(const MsgT& msg) {
        { TimestampTraits<MsgT>::nanoseconds(msg) } noexcept -> std::same_as<std::int64_t>;
    };

    /***
     * @brief concept matching a callback invoked with `(const MsgTs&...)` or `(std::tuple&&)`
     * @tparam Callback candidate callback type
     * @tparam MsgTs synchronized channel message types
     */
    template<typename Callback, typename... MsgTs>
    concept SyncCallbackCpt = std::invocable<Callback&, const MsgTs&...>
        || std::invocable<Callback&, std::tuple<MsgTs...>&&>;

    /***
     * @brief CRTP base providing a unified static multi-channel synchronizer interface
     * @tparam Derived concrete synchronization policy implementation
     * @tparam MsgTs synchronized channel message types (`sizeof...(MsgTs) >= 2`)
     * @details compile-time static dispatch shared across bounded-disparity (`SEAMSynchronizer`)
     *          and rate-driven zero-order-hold (`LatestTimeSynchronizer`) policies; owns the
     *          common `synced_count_` telemetry counter, implements `push()` overloads,
     *          `syncAll()`, `poll()` (draining up to `Derived::kMaxPollBatch` per channel in
     *          ascending index order), `pollAndSync()`, and `reset()`, and conditionally exposes
     *          `trySync()` and default-timestamp `push()` according to derived capabilities
     */
    template<typename Derived, typename... MsgTs>
    class BaseSynchronizer {
    public:
        static_assert(
            sizeof...(MsgTs) >= 2,
            "BaseSynchronizer requires at least 2 message channels"
        );
        static_assert(
            (std::is_nothrow_move_constructible_v<MsgTs> && ...),
            "BaseSynchronizer requires nothrow move-constructible message types"
        );

        /***
         * @brief number of synchronized input channels
         */
        static constexpr std::size_t kChannelCount = sizeof...(MsgTs);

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
         * @brief push a message with an explicit nanosecond timestamp into channel `I`
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam U message type convertible to `ChannelMsg<I>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param msg message value to buffer (copied or moved)
         * @param timestamp_ns signed nanosecond timestamp
         * @return `true` if accepted; `false` if rejected for timestamp regression
         */
        template<std::size_t I, typename U = ChannelMsg<I>, typename Self = Derived>
            requires(I < kChannelCount && std::constructible_from<ChannelMsg<I>, U &&>)
        bool push(U&& msg, std::int64_t timestamp_ns) noexcept(
            noexcept(std::declval<Self&>().template pushImpl<I>(std::forward<U>(msg), timestamp_ns))
        )
        {
            return static_cast<Derived*>(this)->template pushImpl<I>(
                std::forward<U>(msg),
                timestamp_ns
            );
        }

        /***
         * @brief push a message with an explicit monotonic time point into channel `I`
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam U message type convertible to `ChannelMsg<I>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param msg message value to buffer
         * @param timestamp monotonic timestamp
         * @return `true` if accepted; `false` if rejected as out of order
         */
        template<std::size_t I, typename U = ChannelMsg<I>, typename Self = Derived>
            requires(I < kChannelCount && std::constructible_from<ChannelMsg<I>, U &&>)
        bool push(U&& msg, osal::MonotonicTimePoint timestamp) noexcept(
            noexcept(std::declval<Self&>()
                         .template pushImpl<I>(std::forward<U>(msg), timestamp.nanoseconds()))
        )
        {
            return static_cast<Derived*>(this)->template pushImpl<I>(
                std::forward<U>(msg),
                timestamp.nanoseconds()
            );
        }

        /***
         * @brief push a message with an explicit realtime time point into channel `I`
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam U message type convertible to `ChannelMsg<I>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param msg message value to buffer
         * @param timestamp wall-clock timestamp
         * @return `true` if accepted; `false` if rejected as out of order
         */
        template<std::size_t I, typename U = ChannelMsg<I>, typename Self = Derived>
            requires(I < kChannelCount && std::constructible_from<ChannelMsg<I>, U &&>)
        bool push(U&& msg, osal::RealtimeTimePoint timestamp) noexcept(
            noexcept(std::declval<Self&>()
                         .template pushImpl<I>(std::forward<U>(msg), timestamp.nanoseconds()))
        )
        {
            return static_cast<Derived*>(this)->template pushImpl<I>(
                std::forward<U>(msg),
                timestamp.nanoseconds()
            );
        }

        /***
         * @brief push a message into channel `I` using `TimestampTraits<ChannelMsg<I>>`
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam U message type matching `ChannelMsg<I>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param msg message carrying a timestamp supported by `TimestampTraits`
         * @return `true` if accepted; `false` if rejected as out of order
         */
        template<std::size_t I, typename U = ChannelMsg<I>, typename Self = Derived>
            requires(
                I < kChannelCount && HasTimestampTraitsCpt<ChannelMsg<I>>
                && std::same_as<std::remove_cvref_t<U>, ChannelMsg<I>>
                && std::constructible_from<ChannelMsg<I>, U &&>
            )
        bool push(U&& msg) noexcept(noexcept(
            std::declval<Self&>().template pushImpl<I>(std::forward<U>(msg), std::int64_t {})
        ))
        {
            const std::int64_t ts = TimestampTraits<ChannelMsg<I>>::nanoseconds(msg);
            return static_cast<Derived*>(this)->template pushImpl<I>(std::forward<U>(msg), ts);
        }

        /***
         * @brief push a headerless message into channel `I` when `Derived` supplies arrival timing
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam U message type matching `ChannelMsg<I>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param msg message without `TimestampTraits`
         * @return `true` if accepted; `false` if rejected
         */
        template<std::size_t I, typename U = ChannelMsg<I>, typename Self = Derived>
            requires(I < kChannelCount && !HasTimestampTraitsCpt<ChannelMsg<I>>
                     && std::same_as<std::remove_cvref_t<U>, ChannelMsg<I>>
                     && std::constructible_from<ChannelMsg<I>, U&&>
                     && requires(Self& s, U&& m) {
                            { s.template pushDefaultImpl<I>(std::forward<U>(m)) }
                                -> std::convertible_to<bool>;
                        })
        bool push(U&& msg) noexcept(
            noexcept(std::declval<Self&>().template pushDefaultImpl<I>(std::forward<U>(msg)))
        )
        {
            return static_cast<Derived*>(this)->template pushDefaultImpl<I>(std::forward<U>(msg));
        }

        /***
         * @brief produce one synchronized tuple if ready (available when supported by `Derived`)
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return synchronized tuple, or `std::nullopt` when no match is ready
         */
        template<typename Self = Derived>
            requires details::HasTrySyncCpt<Self, Tuple>
        [[nodiscard]] std::optional<Tuple> trySync() noexcept(
            noexcept(std::declval<Self&>().trySyncImpl())
        )
        {
            return static_cast<Derived*>(this)->trySyncImpl();
        }

        /***
         * @brief drain all currently ready synchronized tuples and invoke `on_sync`
         * @tparam Callback callable satisfying `SyncCallbackCpt<Callback, MsgTs...>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param on_sync callback invoked once per synchronized tuple
         * @return number of synchronized tuples emitted
         */
        template<typename Callback, typename Self = Derived>
            requires(
                SyncCallbackCpt<Callback, MsgTs...>
                && (details::HasDispatchNextCpt<Self, Callback> || details::HasTrySyncCpt<Self, Tuple>)
            )
        std::size_t syncAll(Callback&& on_sync) noexcept(
            BaseSynchronizer::template syncAllIsNoexcept<Self, Callback>()
        )
        {
            std::size_t emitted = 0;
            if constexpr (details::HasDispatchNextCpt<Self, Callback>)
            {
                while (static_cast<Derived*>(this)->dispatchNextImpl(on_sync))
                {
                    ++emitted;
                }
            }
            else
            {
                while (auto matched = static_cast<Derived*>(this)->trySyncImpl())
                {
                    if constexpr (std::invocable<Callback&, const MsgTs&...>)
                    {
                        std::apply(on_sync, std::as_const(*matched));
                    }
                    else
                    {
                        std::invoke(on_sync, std::move(*matched));
                    }
                    ++emitted;
                }
            }
            return emitted;
        }

        /***
         * @brief poll available messages from `SubscriberLikeCpt` channels into the synchronizer
         * @tparam SubTs subscriber types matching `SubscriberLikeCpt<SubTs, MsgTs>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param subscribers one subscriber reference per channel
         * @return total number of newly accepted messages across all channels
         */
        template<typename... SubTs, typename Self = Derived>
            requires(sizeof...(SubTs) == sizeof...(MsgTs)
                     && (SubscriberLikeCpt<SubTs, MsgTs> && ...)
                     && (std::default_initializable<MsgTs> && ...)
                     && requires {
                            { Self::kMaxPollBatch } -> std::convertible_to<std::size_t>;
                        }
                     && details::CanPushDefaultAll<
                         Self,
                         std::make_index_sequence<sizeof...(MsgTs)>,
                         MsgTs...>::value)
        std::size_t poll(SubTs&... subscribers) noexcept(
            BaseSynchronizer::template pollIsNoexcept<Self, SubTs...>()
        )
        {
            return this->template pollAllChannels<Self>(
                std::make_index_sequence<kChannelCount> {},
                subscribers...
            );
        }

        /***
         * @brief poll all subscribers and dispatch all ready synchronized tuples to `on_sync`
         * @tparam Callback callable satisfying `SyncCallbackCpt<Callback, MsgTs...>`
         * @tparam SubTs subscriber types matching `SubscriberLikeCpt<SubTs, MsgTs>`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param on_sync callback invoked once per synchronized tuple
         * @param subscribers one subscriber reference per channel
         * @return number of synchronized tuples emitted
         */
        template<typename Callback, typename... SubTs, typename Self = Derived>
            requires(SyncCallbackCpt<Callback, MsgTs...>
                     && requires(Self& s, Callback&& cb) {
                            s.poll(std::declval<SubTs&>()...);
                            s.syncAll(std::forward<Callback>(cb));
                        })
        std::size_t pollAndSync(Callback&& on_sync, SubTs&... subscribers) noexcept(
            noexcept(std::declval<Self&>().poll(subscribers...))
            && noexcept(std::declval<Self&>().syncAll(std::forward<Callback>(on_sync)))
        )
        {
            (void)poll(subscribers...);
            return syncAll(std::forward<Callback>(on_sync));
        }

        /***
         * @brief clear all buffered messages and synchronization state while preserving config
         * @tparam Self deduced concrete derived type for deferred instantiation
         */
        template<typename Self = Derived>
        void reset() noexcept(noexcept(std::declval<Self&>().resetImpl()))
        {
            static_cast<Derived*>(this)->resetImpl();
            this->synced_count_ = 0;
        }

        /***
         * @brief get current buffered message count in channel `I`
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return queued or cached message count in channel `I`
         */
        template<std::size_t I, typename Self = Derived>
            requires(I < kChannelCount)
        [[nodiscard]] std::size_t getSize() const noexcept(
            noexcept(std::declval<const Self&>().template sizeImpl<I>())
        )
        {
            return static_cast<const Derived*>(this)->template sizeImpl<I>();
        }

        /***
         * @brief get dropped or overwritten-before-consumption count for channel `I`
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return dropped message count in channel `I`
         */
        template<std::size_t I, typename Self = Derived>
            requires(I < kChannelCount)
        [[nodiscard]] std::uint64_t getDroppedCount() const noexcept(
            noexcept(std::declval<const Self&>().template droppedCountImpl<I>())
        )
        {
            return static_cast<const Derived*>(this)->template droppedCountImpl<I>();
        }

        /***
         * @brief get out-of-order rejected message count for channel `I`
         * @tparam I zero-based channel index (`I < kChannelCount`)
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return total messages rejected for timestamp regression in channel `I`
         */
        template<std::size_t I, typename Self = Derived>
            requires(I < kChannelCount)
        [[nodiscard]] std::uint64_t getOutOfOrderCount() const noexcept(
            noexcept(std::declval<const Self&>().template outOfOrderCountImpl<I>())
        )
        {
            return static_cast<const Derived*>(this)->template outOfOrderCountImpl<I>();
        }

        /***
         * @brief get total synchronized tuples emitted since construction or `reset()`
         * @return synchronized tuple count
         */
        [[nodiscard]] std::uint64_t getSyncedCount() const noexcept
        {
            return this->synced_count_;
        }

    protected:
        /***
         * @brief default constructor restricted to derived classes
         */
        constexpr BaseSynchronizer() noexcept = default;

        /***
         * @brief destructor restricted to derived classes
         */
        ~BaseSynchronizer() = default;

        /***
         * @brief move constructor restricted to derived classes
         */
        constexpr BaseSynchronizer(BaseSynchronizer&&) noexcept = default;

        /***
         * @brief move assignment restricted to derived classes
         */
        constexpr BaseSynchronizer& operator=(BaseSynchronizer&&) noexcept = default;

        /***
         * @brief disable copying
         */
        BaseSynchronizer(const BaseSynchronizer&) = delete;

        /***
         * @brief disable copy assignment
         */
        BaseSynchronizer& operator=(const BaseSynchronizer&) = delete;

        /***
         * @brief compute exact unsigned nanosecond difference (`newer_ns >= older_ns`)
         * @param newer_ns later signed nanosecond timestamp
         * @param older_ns earlier signed nanosecond timestamp
         * @return exact unsigned difference in nanoseconds, or `0` when `newer_ns <= older_ns`
         */
        [[nodiscard]] static constexpr std::uint64_t
        nonNegativeDiffNs(std::int64_t newer_ns, std::int64_t older_ns) noexcept
        {
            if (newer_ns <= older_ns)
            {
                return 0;
            }
            return static_cast<std::uint64_t>(newer_ns) - static_cast<std::uint64_t>(older_ns);
        }

        /***
         * @brief total number of synchronized tuples emitted
         */
        std::uint64_t synced_count_ { 0 };

    private:
        /***
         * @brief compute `noexcept` predicate for `syncAll()` with friend access to `Derived`
         */
        template<typename Self, typename Callback>
        static constexpr bool syncAllIsNoexcept() noexcept
        {
            if constexpr (details::HasDispatchNextCpt<Self, Callback>)
            {
                return noexcept(std::declval<Self&>().dispatchNextImpl(std::declval<Callback&>()));
            }
            else
            {
                constexpr bool kTryNoexcept = noexcept(std::declval<Self&>().trySyncImpl());
                if constexpr (std::invocable<Callback&, const MsgTs&...>)
                {
                    return kTryNoexcept && std::is_nothrow_invocable_v<Callback&, const MsgTs&...>;
                }
                else
                {
                    return kTryNoexcept && std::is_nothrow_invocable_v<Callback&, Tuple&&>;
                }
            }
        }

        /***
         * @brief compute `noexcept` predicate for one channel poll step
         */
        template<std::size_t I, typename Self, typename SubT>
        static constexpr bool pollChannelIsNoexcept() noexcept
        {
            return std::is_nothrow_default_constructible_v<ChannelMsg<I>>
                && noexcept(std::declval<SubT&>().subscribe(std::declval<ChannelMsg<I>&>()))
                && noexcept(
                       std::declval<Self&>().template push<I>(std::declval<ChannelMsg<I>&&>())
                );
        }

        /***
         * @brief compute `noexcept` predicate for `poll()` across all channels
         */
        template<typename Self, typename... SubTs, std::size_t... Is>
        static constexpr bool pollAllIsNoexcept(std::index_sequence<Is...>) noexcept
        {
            return (pollChannelIsNoexcept<Is, Self, SubTs>() && ...);
        }

        /***
         * @brief compute `noexcept` predicate for `poll()`
         */
        template<typename Self, typename... SubTs>
        static constexpr bool pollIsNoexcept() noexcept
        {
            return pollAllIsNoexcept<Self, SubTs...>(std::make_index_sequence<kChannelCount> {});
        }

        /***
         * @brief drain up to `Derived::kMaxPollBatch` available messages from subscriber `I`
         */
        template<std::size_t I, typename Self, typename SubT>
        std::size_t pollChannel(SubT& sub) noexcept(pollChannelIsNoexcept<I, Self, SubT>())
        {
            std::size_t pushed = 0;
            for (std::size_t n = 0; n < Self::kMaxPollBatch; ++n)
            {
                ChannelMsg<I> msg {};
                if (!sub.subscribe(msg))
                {
                    break;
                }
                if (static_cast<Derived*>(this)->template push<I>(std::move(msg)))
                {
                    ++pushed;
                }
            }
            return pushed;
        }

        /***
         * @brief poll all `N` channels in ascending index order and sum accepted messages
         */
        template<typename Self, std::size_t... Is, typename... SubTs>
        std::size_t pollAllChannels(std::index_sequence<Is...>, SubTs&... subscribers) noexcept(
            pollAllIsNoexcept<Self, SubTs...>(std::index_sequence<Is...> {})
        )
        {
            std::size_t total = 0;
            ((total += this->template pollChannel<Is, Self>(subscribers)), ...);
            return total;
        }
    };

    /***
     * @brief concept matching any multi-channel synchronizer over `MsgTs...`
     * @tparam T candidate synchronizer type
     * @tparam MsgTs synchronized channel message types (`sizeof...(MsgTs) >= 2`)
     */
    template<typename T, typename... MsgTs>
    concept SynchronizerLikeCpt =
        (sizeof...(MsgTs) >= 2) && requires(T& sync, const T& csync, void (*cb)(const MsgTs&...)) {
            { csync.getSyncedCount() } -> std::convertible_to<std::uint64_t>;
            { sync.reset() } noexcept;
            { sync.syncAll(cb) } -> std::convertible_to<std::size_t>;
        } && details::SatisfiesSyncChannels<T, std::make_index_sequence<sizeof...(MsgTs)>, MsgTs...>::value;

    /***
     * @brief concept matching a synchronizer with `trySync()` returning `std::optional<Tuple>`
     * @tparam T candidate synchronizer type
     * @tparam MsgTs synchronized channel message types (`sizeof...(MsgTs) >= 2`)
     */
    template<typename T, typename... MsgTs>
    concept TrySyncSynchronizerLikeCpt = SynchronizerLikeCpt<T, MsgTs...> && requires(T& sync) {
        { sync.trySync() } -> std::same_as<std::optional<std::tuple<MsgTs...>>>;
    };

} // namespace comm

using comm::BaseSynchronizer;
using comm::HasTimestampTraitsCpt;
using comm::SyncCallbackCpt;
using comm::SynchronizerLikeCpt;
using comm::TimestampTraits;
using comm::TrySyncSynchronizerLikeCpt;
} // namespace mar

#endif //! COMM__BASE_SYNCHRONIZER_HPP
