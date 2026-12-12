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
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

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
     * @brief CRTP base providing a unified static subscriber interface
     * @tparam Derived concrete subscriber transport implementation
     * @tparam MsgT subscribed message type
     * @details compile-time static dispatch shared across local IPC, real-time, and
     *          remote subscribers; owns the common logical topic string and exposes
     *          `tryBorrow()` only when `Derived` provides `tryBorrowImpl()`
     */
    template<typename Derived, typename MsgT>
    class BaseSubscriber {
    public:
        /***
         * @brief subscribed message value type
         */
        using message_type = MsgT;

        /***
         * @brief receive the latest available message into `out`
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param out destination message object
         * @return `true` if a newer message was written to `out`; `false` otherwise
         */
        template<typename Self = Derived>
            requires requires(Self& s, MsgT& o) {
                { s.subscribeImpl(o) } -> std::convertible_to<bool>;
            }
        bool subscribe(MsgT& out) noexcept(
            noexcept(std::declval<Self&>().subscribeImpl(out))
        )
        {
            return static_cast<Derived*>(this)->subscribeImpl(out);
        }

        /***
         * @brief receive the latest available message by value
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
         * @brief borrow a zero-copy read handle to the latest message when supported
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
         * @brief get logical topic name associated with this subscriber
         * @return topic name string view
         */
        [[nodiscard]] std::string_view topic() const noexcept
        {
            return this->topic_;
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
     * @brief concept matching any subscriber supporting `subscribe(MsgT&)` and `topic()`
     * @tparam T candidate subscriber type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::SubscriberMessageType<T>::type>
    concept SubscriberLike = !std::is_void_v<MsgT> && requires(T& sub, const T& csub, MsgT& out) {
        { sub.subscribe(out) } -> std::convertible_to<bool>;
        { csub.topic() } -> std::convertible_to<std::string_view>;
    };

    /***
     * @brief concept matching a subscriber supporting zero-copy `tryBorrow()`
     * @tparam T candidate subscriber type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::SubscriberMessageType<T>::type>
    concept ZeroCopySubscriberLike = SubscriberLike<T, MsgT> && requires(T& sub) {
        { sub.tryBorrow() };
        requires requires(decltype(sub.tryBorrow()) opt) {
            { static_cast<bool>(opt) } -> std::same_as<bool>;
            *opt;
        };
    };

} // namespace comm
} // namespace miniawarch

#endif //! COMM__BASE_SUBSCRIBER_HPP
