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

#ifndef COMM__WEB__ZENOH_PUBLISHER_HPP
#define COMM__WEB__ZENOH_PUBLISHER_HPP

// C++ standard library
#include <atomic>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>

// Zenoh-Pico library
#include <zenoh-pico.h>

// miniAWARCH library
#include "miniawarch/comm/base_publisher.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/comm/web/zenoh_session.hpp"
#include "miniawarch/utils/mempool.hpp"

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
     * @brief remote communication wrappers over `zenoh-pico`
     */
    namespace web {
        /***
         * @brief shallow typed `zenoh-pico` publisher inheriting `BasePublisher`
         * @tparam MsgT message type classified at compile time into `ZenohPayloadType`:
         *              FlatBuffers (`HasSerializerTraitsCpt<MsgT>`), fixed raw POD
         *              (`RawPODMessageCpt<MsgT>`), variable raw binary (`is_raw_variable_v<MsgT>`),
         *              raw bytes (`std::vector<std::byte>`), or UTF-8 text (`std::string`)
         * @details unifies value publishing, pre-encoded `utils::MemPool::ReadHandle` forwarding,
         *          exact `std::span<const std::byte>` forwarding, and optional per-publish
         *          attachments under `publish()`; FlatBuffers types pre-allocate one aligned
         *          serialization workspace during construction for zero-heap encoding
         */
        template<typename MsgT>
        class ZenohPublisher final: public BasePublisher<ZenohPublisher<MsgT>, MsgT> {
        public:
            /***
             * @brief CRTP base class alias
             */
            using Base = BasePublisher<ZenohPublisher<MsgT>, MsgT>;

            /***
             * @brief owning pointer alias
             */
            using Ptr = std::unique_ptr<ZenohPublisher<MsgT>>;

            /***
             * @brief borrowed shared-memory read handle alias for zero-deserialization forwarding
             */
            using ReadHandle = utils::MemPool::ReadHandle;

            /***
             * @brief fixed POD header type at offset 0 for raw fixed and variable channels
             */
            using RawHeader = layout::RawHeaderT<MsgT>;

            /***
             * @brief compile-time payload classification for `MsgT`
             */
            static constexpr ZenohPayloadType kPayloadType =
                details::deduceZenohPayloadType<MsgT>();

            /***
             * @brief compile-time flag indicating variable-length raw binary payload
             */
            static constexpr bool kRawVariable = (kPayloadType == ZenohPayloadType::RawVariable);

            /***
             * @brief compile-time flag indicating FlatBuffers serialization mode
             */
            static constexpr bool kSerializedMode = (kPayloadType == ZenohPayloadType::FlatBuffers);

            /***
             * @brief compile-time maximum wire payload size enforced by `zenoh-pico`
             *        (`Z_FRAG_MAX_SIZE`)
             */
            static constexpr std::size_t kMaxPayloadSize =
                static_cast<std::size_t>(Z_FRAG_MAX_SIZE);

            /***
             * @brief publisher capacity, encoding, and QoS declaration options
             */
            struct Option {
                /***
                 * @brief pre-allocated aligned workspace capacity in bytes (required `> 0` and
                 *        multiple of `Serializer<MsgT>::kSlotAlignment` for FlatBuffers)
                 */
                std::size_t capacity { 0U };

                /***
                 * @brief optional MIME-style encoding override (empty selects type-based default)
                 */
                std::string encoding {};

                /***
                 * @brief congestion control strategy (`Z_CONGESTION_CONTROL_DROP` by default)
                 */
                z_congestion_control_t congestion_control { Z_CONGESTION_CONTROL_DROP };

                /***
                 * @brief Zenoh traffic priority (`Z_PRIORITY_DATA` by default)
                 */
                z_priority_t priority { Z_PRIORITY_DATA };

                /***
                 * @brief `true` to transmit immediately without batching delay
                 */
                bool is_express { true };
            };

            using Base::publish;

            /***
             * @brief declare a publisher with default options (non-FlatBuffers payload types)
             * @param session open `ZenohSession`
             * @param topic canonical wildcard-free Zenoh key expression
             * @throw std::invalid_argument on closed session or invalid key expression
             * @throw std::runtime_error when `zenoh-pico` publisher declaration fails
             */
            ZenohPublisher(ZenohSession& session, std::string_view topic)
                requires(!kSerializedMode);

            /***
             * @brief declare a FlatBuffers publisher with explicit pre-allocated workspace capacity
             * @param session open `ZenohSession`
             * @param topic canonical wildcard-free Zenoh key expression
             * @param capacity aligned workspace byte capacity (`<= kMaxPayloadSize`)
             * @throw std::invalid_argument on closed session, invalid key expression, or invalid
             *        capacity
             * @throw std::runtime_error when `zenoh-pico` publisher declaration fails
             */
            ZenohPublisher(ZenohSession& session, std::string_view topic, std::size_t capacity)
                requires(kSerializedMode);

            /***
             * @brief declare a publisher with explicit capacity, encoding, and QoS options
             * @param session open `ZenohSession`
             * @param topic canonical wildcard-free Zenoh key expression
             * @param option publisher configuration
             * @throw std::invalid_argument on closed session, invalid key expression, or invalid
             *        capacity
             * @throw std::runtime_error when `zenoh-pico` publisher declaration fails
             */
            ZenohPublisher(ZenohSession& session, std::string_view topic, const Option& option);

            /***
             * @brief undeclare the `zenoh-pico` publisher before releasing shared session state
             */
            ~ZenohPublisher() noexcept;

            /***
             * @brief disable copying and moving
             */
            ZenohPublisher(const ZenohPublisher&) = delete;
            ZenohPublisher& operator=(const ZenohPublisher&) = delete;
            ZenohPublisher(ZenohPublisher&&) = delete;
            ZenohPublisher& operator=(ZenohPublisher&&) = delete;

            /***
             * @brief publish a typed message with an optional attachment payload
             * @param msg message payload to encode and transmit
             * @param attachment optional attachment bytes carried alongside the sample
             * @return `true` when transmitted; `false` on drop, overflow, or closed session
             */
            bool publish(const MsgT& msg, std::span<const std::byte> attachment) noexcept(
                !kSerializedMode
            )
                requires(!kRawVariable && kPayloadType != ZenohPayloadType::UTF8String);

            /***
             * @brief publish UTF-8 text (`std::string`, `std::string_view`, or literal) with an
             *        optional attachment payload
             * @param text UTF-8 text payload
             * @param attachment optional attachment bytes carried alongside the sample
             * @return `true` when transmitted; `false` on drop, overflow, or closed session
             */
            bool publish(std::string_view text, std::span<const std::byte> attachment) noexcept
                requires(kPayloadType == ZenohPayloadType::UTF8String);

            /***
             * @brief forward a pre-encoded shared-memory `ReadHandle` with an optional attachment
             * @param handle borrowed shared-memory read handle
             * @param attachment optional attachment bytes carried alongside the sample
             * @return `true` when transmitted; `false` on invalid handle, size mismatch, or drop
             */
            bool publish(const ReadHandle& handle, std::span<const std::byte> attachment) noexcept;

            /***
             * @brief forward an exact byte span with an optional attachment
             * @tparam SpanT exact `std::span<const std::byte>` or `std::span<std::byte>`
             * @param bytes pre-encoded payload byte span
             * @param attachment optional attachment bytes carried alongside the sample
             * @return `true` when transmitted; `false` on size mismatch, overflow, or drop
             */
            template<typename SpanT>
                requires(details::ByteSpanCpt<SpanT>)
            bool publish(SpanT bytes, std::span<const std::byte> attachment) noexcept;

            /***
             * @brief query whether any remote subscriber currently matches this publisher's keyexpr
             * @return `true` when at least one matching subscriber is known; `false` otherwise
             */
            [[nodiscard]] bool hasMatchingSubscribers() const noexcept;

            /***
             * @brief borrow const access to the underlying `z_loaned_publisher_t`
             * @return loaned publisher pointer, or `nullptr` if uninitialized
             */
            [[nodiscard]] const z_loaned_publisher_t* loan() const noexcept;

            /***
             * @brief get effective MIME-style encoding string declared on this publisher
             * @return encoding string view
             */
            [[nodiscard]] std::string_view getEncoding() const noexcept;

            /***
             * @brief get configured serialization workspace capacity (`sizeof(MsgT)` for `RawPOD`)
             * @return capacity in bytes (`0` for unbounded `RawVariable`/`ByteVector`/`UTF8String`)
             */
            [[nodiscard]] std::size_t getCapacity() const noexcept;

            /***
             * @brief get cumulative FlatBuffers serialization error count (`0` in non-FlatBuffers)
             * @return monotonic serialization error count
             */
            [[nodiscard]] std::uint64_t getSerializeErrorCount() const noexcept;

            /***
             * @brief get compile-time payload classification for this publisher
             * @return `ZenohPayloadType` enumerator
             */
            [[nodiscard]] static constexpr ZenohPayloadType getPayloadType() noexcept;

        private:
            friend class BasePublisher<ZenohPublisher<MsgT>, MsgT>;

            /***
             * @brief custom deleter releasing 64-byte-aligned serialization workspace storage
             */
            struct aligned_workspace_deleter_t {
                void operator()(std::byte* ptr) const noexcept;
            };

            /***
             * @brief CRTP value publish entry point
             */
            bool publishImpl(const MsgT& msg) noexcept(!kSerializedMode)
                requires(!kRawVariable);

            /***
             * @brief CRTP pre-encoded `ReadHandle` forwarding entry point
             */
            bool publishHandleImpl(const ReadHandle& handle) noexcept;

            /***
             * @brief CRTP exact byte-span forwarding entry point
             */
            template<typename SpanT>
                requires(details::ByteSpanCpt<SpanT>)
            bool publishHandleImpl(SpanT bytes) noexcept;

            /***
             * @brief CRTP zero-copy UTF-8 text forwarding entry point (`string_view` / literal)
             */
            template<typename TextT>
            bool publishHandleImpl(TextT&& text) noexcept
                requires(
                    kPayloadType == ZenohPayloadType::UTF8String
                    && !std::same_as<std::remove_cvref_t<TextT>, std::string>
                    && std::convertible_to<TextT, std::string_view>
                );

            /***
             * @brief CRTP dropped-frame counter accessor
             */
            [[nodiscard]] std::uint64_t droppedCountImpl() const noexcept;

            /***
             * @brief resolve default encoding string when `Option::encoding` is empty
             */
            [[nodiscard]] static std::string resolveEncoding(std::string_view custom_encoding);

            /***
             * @brief validate pre-encoded span against `kPayloadType` rules and transmit
             */
            bool publishPreEncodedSpan(
                std::span<const std::byte> bytes,
                std::span<const std::byte> attachment
            ) noexcept;

            /***
             * @brief increment dropped publication counter and return `false`
             */
            bool recordDrop() noexcept;

            /***
             * @brief transmit raw payload and optional attachment through `z_publisher_put()`
             */
            bool putRawBytes(
                std::span<const std::byte> bytes,
                std::span<const std::byte> attachment
            ) noexcept;

            /***
             * @brief shared reference keeping `z_owned_session_t` storage alive
             */
            std::shared_ptr<details::zenoh_session_state_t> session_state_;

            /***
             * @brief underlying `zenoh-pico` owned publisher handle
             */
            z_owned_publisher_t pub_ {};

            /***
             * @brief pre-allocated deferred teardown node for callback-thread destruction
             */
            std::unique_ptr<details::deferred_pub_node_t> deferred_node_ {};

            /***
             * @brief effective MIME-style encoding string declared with this publisher
             */
            std::string encoding_ {};

            /***
             * @brief pre-allocated 64-byte-aligned FlatBuffers workspace (`nullptr` otherwise)
             */
            std::unique_ptr<std::byte[], aligned_workspace_deleter_t> workspace_ {};

            /***
             * @brief mutex serializing FlatBuffers `workspace_` encoding across concurrent callers
             */
            mutable std::mutex workspace_mtx_ {};

            /***
             * @brief workspace byte capacity (`0` when unused)
             */
            std::size_t workspace_capacity_ { 0U };

            /***
             * @brief monotonic dropped publication counter
             */
            std::atomic<std::uint64_t> dropped_count_ { 0U };

            /***
             * @brief monotonic FlatBuffers serialization error counter
             */
            std::atomic<std::uint64_t> serialize_errors_ { 0U };
        };

    } // namespace web
} // namespace comm

using comm::web::ZenohPublisher;
} // namespace mar

#include "miniawarch/impl/comm/web/zenoh_publisher_impl.hpp"

#endif //! COMM__WEB__ZENOH_PUBLISHER_HPP
