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

#ifndef COMM__PUBLISHER_BASE_HPP
#define COMM__PUBLISHER_BASE_HPP

// C++ standard library
#include <concepts>
#include <cstdint>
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
    namespace details {
        template<typename T>
        struct PublisherMessageType {
            using type = void;
        };

        template<typename T>
            requires requires { typename std::remove_cvref_t<T>::message_type; }
        struct PublisherMessageType<T> {
            using type = typename std::remove_cvref_t<T>::message_type;
        };
    } // namespace details

    /***
     * @brief CRTP base providing a unified static publisher interface
     * @tparam Derived concrete publisher transport implementation
     * @tparam MsgT published message type
     * @details compile-time static dispatch shared across local IPC, real-time, and
     *          remote publishers; exposes `tryLoan()` and handle-based `publish()` only
     *          when `Derived` provides `tryLoanImpl()` and `publishHandleImpl()`
     */
    template<typename Derived, typename MsgT>
    class PublisherBase {
    public:
        /***
         * @brief published message value type
         */
        using message_type = MsgT;

        /***
         * @brief publish a message value
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param msg message payload to publish
         * @return `true` when published; `false` when dropped due to backpressure or full pool
         */
        template<typename Self = Derived>
        bool publish(const MsgT& msg) noexcept(
            noexcept(std::declval<Self&>().publishImpl(msg))
        )
        {
            return derived().publishImpl(msg);
        }

        /***
         * @brief publish a previously loaned zero-copy handle
         * @tparam HandleT transport-specific writable handle type
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param handle rvalue writable handle obtained from `tryLoan()`
         * @return `true` when published; `false` on invalid handle or drop
         */
        template<typename HandleT, typename Self = Derived>
            requires(!std::same_as<std::remove_cvref_t<HandleT>, MsgT>
                     && requires(Self& s, HandleT&& h) {
                            { s.publishHandleImpl(std::forward<HandleT>(h)) }
                                -> std::convertible_to<bool>;
                        })
        bool publish(HandleT&& handle) noexcept(
            noexcept(std::declval<Self&>().publishHandleImpl(std::forward<HandleT>(handle)))
        )
        {
            return derived().publishHandleImpl(std::forward<HandleT>(handle));
        }

        /***
         * @brief reserve a writable zero-copy slot handle from the backing transport
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return transport-defined optional writable handle
         */
        template<typename Self = Derived>
            requires requires(Self& s) { s.tryLoanImpl(); }
        [[nodiscard]] decltype(auto) tryLoan() noexcept(
            noexcept(std::declval<Self&>().tryLoanImpl())
        )
        {
            return derived().tryLoanImpl();
        }

        /***
         * @brief get logical topic name associated with this publisher
         * @return topic name string view
         */
        [[nodiscard]] std::string_view topic() const noexcept
        {
            return derived().topicImpl();
        }

        /***
         * @brief get total number of dropped frames observed by this publisher
         * @return monotonic dropped-frame counter
         */
        [[nodiscard]] std::uint64_t droppedCount() const noexcept
        {
            return derived().droppedCountImpl();
        }

    protected:
        /***
         * @brief default constructor restricted to derived classes
         */
        constexpr PublisherBase() noexcept = default;

        /***
         * @brief destructor restricted to derived classes
         */
        ~PublisherBase() = default;

        /***
         * @brief move constructor restricted to derived classes
         */
        constexpr PublisherBase(PublisherBase&&) noexcept = default;

        /***
         * @brief move assignment restricted to derived classes
         */
        constexpr PublisherBase& operator=(PublisherBase&&) noexcept = default;

        /***
         * @brief disable copying
         */
        PublisherBase(const PublisherBase&) = delete;

        /***
         * @brief disable copy assignment
         */
        PublisherBase& operator=(const PublisherBase&) = delete;

    private:
        /***
         * @brief downcast `this` to mutable derived reference
         */
        constexpr Derived& derived() noexcept
        {
            return static_cast<Derived&>(*this);
        }

        /***
         * @brief downcast `this` to const derived reference
         */
        constexpr const Derived& derived() const noexcept
        {
            return static_cast<const Derived&>(*this);
        }
    };

    /***
     * @brief concept matching any publisher supporting value publish, topic query, and drop count
     * @tparam T candidate publisher type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::PublisherMessageType<T>::type>
    concept PublisherLike = !std::is_void_v<MsgT>
        && requires(T& pub, const T& cpub, const MsgT& msg) {
               { pub.publish(msg) } -> std::convertible_to<bool>;
               { cpub.topic() } -> std::convertible_to<std::string_view>;
               { cpub.droppedCount() } -> std::convertible_to<std::uint64_t>;
           };

    /***
     * @brief concept matching a publisher with zero-copy `tryLoan()` and handle-based `publish()`
     * @tparam T candidate publisher type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::PublisherMessageType<T>::type>
    concept ZeroCopyPublisherLike = PublisherLike<T, MsgT> && requires(T& pub) {
        { pub.tryLoan() };
        requires requires(decltype(pub.tryLoan()) opt) {
            { static_cast<bool>(opt) } -> std::same_as<bool>;
            { pub.publish(std::move(*opt)) } -> std::convertible_to<bool>;
        };
    };

} // namespace comm
} // namespace miniawarch

#endif //! COMM__PUBLISHER_BASE_HPP
