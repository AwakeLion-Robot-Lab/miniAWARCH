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

#ifndef COMM__BASE_PUBLISHER_HPP
#define COMM__BASE_PUBLISHER_HPP

// C++ standard library
#include <concepts>
#include <cstddef>
#include <cstdint>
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
         * @tparam T candidate publisher type
         */
        template<typename T>
        struct PublisherMessageType {
            using type = void;
        };

        /***
         * @brief extract `T::message_type` from publisher types declaring it
         * @tparam T candidate publisher type
         */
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
     *          remote publishers; owns the common logical topic string and exposes
     *          `tryLoan()` and handle-based `publish()` only when `Derived` provides
     *          `tryLoanImpl()` and `publishHandleImpl()`
     */
    template<typename Derived, typename MsgT>
    class BasePublisher {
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
            requires requires(Self& s, const MsgT& m) {
                { s.publishImpl(m) } -> std::convertible_to<bool>;
            }
        bool publish(const MsgT& msg) noexcept(
            noexcept(std::declval<Self&>().publishImpl(msg))
        )
        {
            return static_cast<Derived*>(this)->publishImpl(msg);
        }

        /***
         * @brief publish a previously loaned zero-copy handle with fixed payload size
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
            return static_cast<Derived*>(this)->publishHandleImpl(std::forward<HandleT>(handle));
        }

        /***
         * @brief publish a previously loaned zero-copy handle with explicit byte length `size`
         * @tparam HandleT transport-specific writable handle type
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @param handle rvalue writable handle obtained from `tryLoan()`
         * @param size valid payload length in bytes written into the slot
         * @return `true` when published; `false` on invalid handle, out-of-range size, or drop
         */
        template<typename HandleT, typename Self = Derived>
            requires(!std::same_as<std::remove_cvref_t<HandleT>, MsgT>
                     && requires(Self& s, HandleT&& h, std::size_t sz) {
                            { s.publishHandleImpl(std::forward<HandleT>(h), sz) }
                                -> std::convertible_to<bool>;
                        })
        bool publish(HandleT&& handle, std::size_t size) noexcept(
            noexcept(std::declval<Self&>().publishHandleImpl(std::forward<HandleT>(handle), size))
        )
        {
            return static_cast<Derived*>(this)->publishHandleImpl(
                std::forward<HandleT>(handle),
                size
            );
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
            return static_cast<Derived*>(this)->tryLoanImpl();
        }

        /***
         * @brief get logical topic name associated with this publisher
         * @return topic name string view
         */
        [[nodiscard]] std::string_view getTopic() const noexcept
        {
            return this->topic_;
        }

        /***
         * @brief get total number of dropped frames observed by this publisher
         * @tparam Self deduced concrete derived type for deferred instantiation
         * @return monotonic dropped-frame counter
         */
        template<typename Self = Derived>
        [[nodiscard]] std::uint64_t getDroppedCount() const noexcept(
            noexcept(std::declval<const Self&>().droppedCountImpl())
        )
        {
            return static_cast<const Derived*>(this)->droppedCountImpl();
        }

    protected:
        /***
         * @brief construct base storing the logical topic name
         * @param topic hierarchical topic name
         */
        explicit BasePublisher(std::string_view topic): topic_(topic) {}

        /***
         * @brief destructor restricted to derived classes
         */
        ~BasePublisher() = default;

        /***
         * @brief move constructor restricted to derived classes
         */
        BasePublisher(BasePublisher&&) noexcept = default;

        /***
         * @brief move assignment restricted to derived classes
         */
        BasePublisher& operator=(BasePublisher&&) noexcept = default;

        /***
         * @brief disable copying
         */
        BasePublisher(const BasePublisher&) = delete;

        /***
         * @brief disable copy assignment
         */
        BasePublisher& operator=(const BasePublisher&) = delete;

        /***
         * @brief logical topic path shared by all publisher transports
         */
        std::string topic_;
    };

    /***
     * @brief concept matching any publisher supporting value publish, topic query, and drop count
     * @tparam T candidate publisher type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::PublisherMessageType<T>::type>
    concept PublisherLikeCpt = !std::is_void_v<MsgT>
        && requires(T& pub, const T& cpub, const MsgT& msg) {
               { pub.publish(msg) } -> std::convertible_to<bool>;
               { cpub.getTopic() } -> std::convertible_to<std::string_view>;
               { cpub.getDroppedCount() } -> std::convertible_to<std::uint64_t>;
           };

    /***
     * @brief concept matching a publisher with zero-copy `tryLoan()` and handle-based `publish()`
     * @tparam T candidate publisher type
     * @tparam MsgT expected message type (defaults to `T::message_type`)
     */
    template<typename T, typename MsgT = typename details::PublisherMessageType<T>::type>
    concept ZeroCopyPublisherLikeCpt = PublisherLikeCpt<T, MsgT> && requires(T& pub) {
        { pub.tryLoan() };
        requires requires(decltype(pub.tryLoan()) opt) {
            { static_cast<bool>(opt) } -> std::same_as<bool>;
            { pub.publish(std::move(*opt)) } -> std::convertible_to<bool>;
        };
    };

} // namespace comm

using comm::BasePublisher;
using comm::PublisherLikeCpt;
using comm::ZeroCopyPublisherLikeCpt;
} // namespace mar

#endif //! COMM__BASE_PUBLISHER_HPP
