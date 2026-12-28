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

#ifndef COMM__BASE_SUBSCRIBER_HPP
#define COMM__BASE_SUBSCRIBER_HPP

// C++ standard library
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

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
        /***
         * @brief fallback message type extractor yielding `void` when `T::message_type` is absent
         * @tparam T candidate subscriber type
         */
        template<typename T>
        struct SubscriberMessageType {
            using type = void;
        };

        /***
         * @brief extract `T::message_type` from subscriber types declaring it
         * @tparam T candidate subscriber type
         */
        template<typename T>
            requires requires { typename std::remove_cvref_t<T>::message_type; }
        struct SubscriberMessageType<T> {
            using type = typename std::remove_cvref_t<T>::message_type;
        };
    } // namespace details

    /***
     * @brief both policies start with the newest frame available at initial attachment
     */
    enum class ReceivePolicy : std::uint8_t {
        /***
         * @brief read the newest frame on each call
         */
        Latest = 0,

        /***
         * @brief read retained frames in order, starting from sequence 0 after reconnection
         */
        Sequential = 1,
    };

    /***
     * @brief updated only on successful delivery
     */
    struct ReceiveInfo {
        /***
         * @brief zero-based sequence within the current publisher's lifetime
         */
        std::uint64_t sequence { 0 };

        /***
         * @brief exact count of unread frames skipped or overwritten before this frame
         */
        std::uint64_t missed { 0 };

        /***
         * @brief `true` on the first frame delivered after reconnection
         */
        bool reconnected { false };
    };

    /***
     * @brief result of `tryReconnect()`
     */
    enum class ReconnectStatus : std::uint8_t {
        /***
         * @brief the current publisher is still active
         */
        UpToDate = 0,

        /***
         * @brief attached to a replacement publisher and reset the read position
         */
        Reconnected = 1,

        /***
         * @brief no live replacement publisher is ready yet (or subscriber capacity is full)
         */
        Unavailable = 2,

        /***
         * @brief replacement topic exists but violates this subscriber's wire contract
         */
        ContractMismatch = 3,
    };

    /***
     * @brief CRTP base providing a unified static subscriber interface
     * @tparam Derived concrete subscriber transport implementation
     * @tparam MsgT subscribed message type
     * @details compile-time static dispatch shared across local IPC, real-time, and
     *          remote subscribers; owns the common logical topic string and exposes
     *          `tryBorrow()`, `ReceiveInfo` overloads, and policy/gap telemetry only when
     *          `Derived` provides the corresponding implementation methods
     */
    template<typename Derived, typename MsgT>
    class BaseSubscriber {
    public:
        /***
         * @brief subscribed message value type
         */
        using message_type = MsgT;

        /***
         * @brief receive the next available message into `out`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param out destination message object
         * @return `true` if a newer message was written to `out`; `false` otherwise
         */
        template<typename Self = Derived>
            requires requires(Self& s, MsgT& o) {
                { s.subscribeImpl(o) } -> std::convertible_to<bool>;
            }
        bool subscribe(MsgT& out) noexcept(noexcept(std::declval<Self&>().subscribeImpl(out)))
        {
            return static_cast<Derived*>(this)->subscribeImpl(out);
        }

        /***
         * @brief receive the next available message into `out` and report delivery sequence/gap
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param out destination message object
         * @param info output telemetry populated when a message is delivered
         * @return `true` if a newer message was written to `out`; `false` otherwise
         */
        template<typename Self = Derived>
            requires requires(Self& s, MsgT& o, ReceiveInfo* ri) {
                { s.subscribeImpl(o, ri) } -> std::convertible_to<bool>;
            }
        bool subscribe(MsgT& out, ReceiveInfo& info) noexcept(
            noexcept(std::declval<Self&>().subscribeImpl(out, &info))
        )
        {
            return static_cast<Derived*>(this)->subscribeImpl(out, &info);
        }

        /***
         * @brief receive the next available message by value
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return received message, or `std::nullopt` when no newer message is available
         */
        template<typename Self = Derived>
            requires(std::default_initializable<MsgT> && std::move_constructible<MsgT>
                     && requires(Self& s, MsgT& o) {
                            { s.subscribeImpl(o) } -> std::convertible_to<bool>;
                        })
        [[nodiscard]] std::optional<MsgT> subscribe() noexcept(
            std::is_nothrow_default_constructible_v<MsgT>
            && std::is_nothrow_move_constructible_v<MsgT>
            && noexcept(std::declval<Self&>().subscribeImpl(std::declval<MsgT&>()))
        )
        {
            std::optional<MsgT> out(std::in_place);
            if (!static_cast<Derived*>(this)->subscribeImpl(*out))
            {
                out.reset();
            }
            return out;
        }

        /***
         * @brief borrow a zero-copy read handle to the next available message when supported
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return transport-defined optional read-only handle
         */
        template<typename Self = Derived>
            requires requires(Self& s) { s.tryBorrowImpl(); }
        [[nodiscard]] decltype(auto) tryBorrow() noexcept(
            noexcept(std::declval<Self&>().tryBorrowImpl())
        )
        {
            return static_cast<Derived*>(this)->tryBorrowImpl();
        }

        /***
         * @brief borrow a zero-copy read handle and report delivery sequence/gap
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param info output telemetry populated when a handle is borrowed
         * @return transport-defined optional read-only handle
         */
        template<typename Self = Derived>
            requires requires(Self& s, ReceiveInfo* ri) { s.tryBorrowImpl(ri); }
        [[nodiscard]] decltype(auto) tryBorrow(ReceiveInfo& info) noexcept(
            noexcept(std::declval<Self&>().tryBorrowImpl(&info))
        )
        {
            return static_cast<Derived*>(this)->tryBorrowImpl(&info);
        }

        /***
         * @brief get logical topic name associated with this subscriber
         * @return topic name string view
         */
        [[nodiscard]] std::string_view getTopic() const noexcept
        {
            return this->topic_;
        }

        /***
         * @brief get configured delivery policy when supported by `Derived`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return `ReceivePolicy::Latest` or `ReceivePolicy::Sequential`
         */
        template<typename Self = Derived>
            requires requires(const Self& s) {
                { s.receivePolicyImpl() } -> std::same_as<ReceivePolicy>;
            }
        [[nodiscard]] ReceivePolicy getReceivePolicy() const noexcept(
            noexcept(std::declval<const Self&>().receivePolicyImpl())
        )
        {
            return static_cast<const Derived*>(this)->receivePolicyImpl();
        }

        /***
         * @brief count skipped or overwritten frames across all connections of this subscriber
         */
        template<typename Self = Derived>
            requires requires(const Self& s) {
                { s.missedCountImpl() } -> std::convertible_to<std::uint64_t>;
            }
        [[nodiscard]] std::uint64_t getMissedCount() const noexcept(
            noexcept(std::declval<const Self&>().missedCountImpl())
        )
        {
            return static_cast<const Derived*>(this)->missedCountImpl();
        }

        /***
         * @brief upper bound on buffered historical frames; borrowed slots can reduce available history
         */
        template<typename Self = Derived>
            requires requires(const Self& s) {
                { s.historyCapacityImpl() } -> std::convertible_to<std::size_t>;
            }
        [[nodiscard]] std::size_t getHistoryCapacity() const noexcept(
            noexcept(std::declval<const Self&>().historyCapacityImpl())
        )
        {
            return static_cast<const Derived*>(this)->historyCapacityImpl();
        }

        /***
         * @brief probe the publisher and backing object outside the periodic read loop
         * @return `true` when attached to a live, unreplaced publisher; `false` when detached or
         *         when the publisher exited or was replaced
         * @details cold-path kernel probe: for local shared-memory subscribers, this checks the
         *          publisher OFD byte lock (`fcntl(F_OFD_GETLK)`) and backing-object replacement
         *          (`SHM::isBackingReplaced()`: `fstat`, `shm_open`, `fstat`, `close` — 5 system
         *          calls total) so `SIGKILL`-terminated publishers are detected reliably; invoke
         *          on a low-frequency maintenance cadence outside real-time loops
         */
        template<typename Self = Derived>
            requires requires(const Self& s) {
                { s.isSessionOkImpl() } -> std::convertible_to<bool>;
            }
        [[nodiscard]] bool isSessionOk() const noexcept(
            noexcept(std::declval<const Self&>().isSessionOkImpl())
        )
        {
            return static_cast<const Derived*>(this)->isSessionOkImpl();
        }

        /***
         * @brief check for a replacement and attach to it; serialize this call with reads
         * @details opening and mapping a new session can allocate memory and issue system calls
         */
        template<typename Self = Derived>
            requires requires(Self& s) {
                { s.tryReconnectImpl() } -> std::same_as<ReconnectStatus>;
            }
        [[nodiscard]] ReconnectStatus tryReconnect() noexcept(
            noexcept(std::declval<Self&>().tryReconnectImpl())
        )
        {
            return static_cast<Derived*>(this)->tryReconnectImpl();
        }

        /***
         * @brief report whether a local session is attached; use `isSessionOk()` to
         *        check the publisher
         */
        template<typename Self = Derived>
            requires requires(const Self& s) {
                { s.isConnectedImpl() } -> std::convertible_to<bool>;
            }
        [[nodiscard]] bool isConnected() const noexcept(
            noexcept(std::declval<const Self&>().isConnectedImpl())
        )
        {
            return static_cast<const Derived*>(this)->isConnectedImpl();
        }

        /***
         * @brief count successful reconnections since initial attachment
         */
        template<typename Self = Derived>
            requires requires(const Self& s) {
                { s.reconnectCountImpl() } -> std::convertible_to<std::uint64_t>;
            }
        [[nodiscard]] std::uint64_t getReconnectCount() const noexcept(
            noexcept(std::declval<const Self&>().reconnectCountImpl())
        )
        {
            return static_cast<const Derived*>(this)->reconnectCountImpl();
        }

        /***
         * @brief count reconnect attempts that returned `ContractMismatch`
         */
        template<typename Self = Derived>
            requires requires(const Self& s) {
                { s.contractErrorCountImpl() } -> std::convertible_to<std::uint64_t>;
            }
        [[nodiscard]] std::uint64_t getContractErrorCount() const noexcept(
            noexcept(std::declval<const Self&>().contractErrorCountImpl())
        )
        {
            return static_cast<const Derived*>(this)->contractErrorCountImpl();
        }

    protected:
        /***
         * @brief construct base storing the logical topic name
         * @param topic hierarchical topic name
         */
        explicit BaseSubscriber(std::string_view topic): topic_(topic) {}

        /***
         * @brief destructor restricted to derived classes
         */
        ~BaseSubscriber() = default;

        /***
         * @brief move constructor restricted to derived classes
         */
        BaseSubscriber(BaseSubscriber&&) noexcept = default;

        /***
         * @brief move assignment restricted to derived classes
         */
        BaseSubscriber& operator=(BaseSubscriber&&) noexcept = default;

        /***
         * @brief disable copying
         */
        BaseSubscriber(const BaseSubscriber&) = delete;

        /***
         * @brief disable copy assignment
         */
        BaseSubscriber& operator=(const BaseSubscriber&) = delete;

        /***
         * @brief logical topic path shared by all subscriber transports
         */
        std::string topic_;
    };

    /***
     * @brief concept matching any subscriber supporting `subscribe(MsgT&)` and `getTopic()`
     * @tparam T candidate subscriber type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::SubscriberMessageType<T>::type>
    concept SubscriberLikeCpt = !std::is_void_v<MsgT> && requires(T& sub, const T& csub, MsgT& out) {
        { sub.subscribe(out) } -> std::convertible_to<bool>;
        { csub.getTopic() } -> std::convertible_to<std::string_view>;
    };

    /***
     * @brief concept matching a subscriber supporting zero-copy `tryBorrow()`
     * @tparam T candidate subscriber type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::SubscriberMessageType<T>::type>
    concept ZeroCopySubscriberLikeCpt = SubscriberLikeCpt<T, MsgT> && requires(T& sub) {
        { sub.tryBorrow() };
        requires requires(decltype(sub.tryBorrow()) opt) {
            { static_cast<bool>(opt) } -> std::same_as<bool>;
            *opt;
        };
    };

} // namespace comm

using comm::BaseSubscriber;
using comm::ReceiveInfo;
using comm::ReceivePolicy;
using comm::ReconnectStatus;
using comm::SubscriberLikeCpt;
using comm::ZeroCopySubscriberLikeCpt;
} // namespace mar

#endif //! COMM__BASE_SUBSCRIBER_HPP
