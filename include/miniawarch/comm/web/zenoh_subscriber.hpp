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

#ifndef COMM__WEB__ZENOH_SUBSCRIBER_HPP
#define COMM__WEB__ZENOH_SUBSCRIBER_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <vector>

// Zenoh-Pico library
#include <zenoh-pico.h>

// miniAWARCH library
#include "miniawarch/comm/base_subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/comm/web/zenoh_session.hpp"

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
         * @brief shallow typed `zenoh-pico` subscriber inheriting `BaseSubscriber`
         * @tparam MsgT message type classified at compile time into `ZenohPayloadType`:
         *              FlatBuffers (`HasSerializerTraitsCpt<MsgT>`), fixed raw POD
         *              (`RawPODMessageCpt<MsgT>`), variable raw binary (`is_raw_variable_v<MsgT>`),
         *              raw bytes (`std::vector<std::byte>`), or UTF-8 text (`std::string`)
         * @details supports both pull mode (ring channel for `ReceivePolicy::Latest` and FIFO
         *          channel for `ReceivePolicy::Sequential`) and direct push callback mode;
         *          external destruction undeclares the subscriber and drains callbacks before
         *          releasing handler or session state, while destruction on a push-callback
         *          thread defers undeclare to non-callback teardown
         */
        template<typename MsgT>
        class ZenohSubscriber final: public BaseSubscriber<ZenohSubscriber<MsgT>, MsgT> {
        public:
            /***
             * @brief CRTP base class alias
             */
            using Base = BaseSubscriber<ZenohSubscriber<MsgT>, MsgT>;

            /***
             * @brief owning pointer alias
             */
            using Ptr = std::unique_ptr<ZenohSubscriber<MsgT>>;

            /***
             * @brief fixed POD header type at offset 0 for raw fixed and variable channels
             */
            using RawHeader = layout::RawHeaderT<MsgT>;

            /***
             * @brief callback signature invoked on Zenoh's executor thread in push callback mode
             */
            using RawCallback = std::function<void(
                std::string_view keyexpr,
                std::span<const std::byte> payload,
                std::string_view encoding
            )>;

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
             * @brief compile-time flag indicating FlatBuffers deserialization mode
             */
            static constexpr bool kSerializedMode = (kPayloadType == ZenohPayloadType::FlatBuffers);

            /***
             * @brief default pull-mode sample channel capacity
             */
            static constexpr std::size_t kDefaultQueueDepth = 16U;

            /***
             * @brief pull-mode delivery policy and channel depth options
             */
            struct Option {
                /***
                 * @brief delivery policy (`Latest` uses ring channel; `Sequential` uses FIFO)
                 */
                ReceivePolicy policy { ReceivePolicy::Latest };

                /***
                 * @brief sample channel capacity (`>= 1`)
                 */
                std::size_t queue_depth { kDefaultQueueDepth };
            };

            using Base::subscribe;

            /***
             * @brief declare a pull-mode subscriber with default options (`Latest`, depth 16)
             * @param session open `ZenohSession`
             * @param topic canonical Zenoh key expression (wildcards `*` and `**` allowed)
             * @throw std::invalid_argument on closed session or invalid key expression
             * @throw std::runtime_error when channel setup or subscriber declaration fails
             */
            ZenohSubscriber(ZenohSession& session, std::string_view topic);

            /***
             * @brief declare a pull-mode subscriber with explicit policy and channel depth
             * @param session open `ZenohSession`
             * @param topic canonical Zenoh key expression (wildcards `*` and `**` allowed)
             * @param option delivery policy and sample channel capacity
             * @throw std::invalid_argument on closed session, invalid key expression, invalid
             *        policy, or `queue_depth == 0`
             * @throw std::runtime_error when channel setup or subscriber declaration fails
             */
            ZenohSubscriber(ZenohSession& session, std::string_view topic, const Option& option);

            /***
             * @brief declare a push-callback subscriber dispatching raw samples directly
             * @param session open `ZenohSession`
             * @param topic canonical Zenoh key expression (wildcards `*` and `**` allowed)
             * @param callback non-empty callback invoked for each incoming sample
             * @throw std::invalid_argument on closed session, invalid key expression, or empty
             *        callback
             * @throw std::runtime_error when subscriber declaration fails
             */
            ZenohSubscriber(ZenohSession& session, std::string_view topic, RawCallback callback);

            /***
             * @brief undeclare the subscriber before dropping pull handler, callback, and session
             */
            ~ZenohSubscriber() noexcept;

            /***
             * @brief disable copying and moving
             */
            ZenohSubscriber(const ZenohSubscriber&) = delete;
            ZenohSubscriber& operator=(const ZenohSubscriber&) = delete;
            ZenohSubscriber(ZenohSubscriber&&) = delete;
            ZenohSubscriber& operator=(ZenohSubscriber&&) = delete;

            /***
             * @brief receive the next typed message together with sample keyexpr/encoding/attachment
             * @param out destination message object
             * @param meta output metadata populated on successful decode
             * @return `true` when a sample was received and decoded; `false` otherwise
             */
            bool subscribe(MsgT& out, ZenohSampleMeta& meta)
                requires(!kRawVariable);

            /***
             * @brief receive the next raw payload bytes in pull mode (supported for all `MsgT`)
             * @param out destination byte buffer resized to payload length on success
             * @param meta optional output metadata populated when non-null
             * @return `true` when a valid sample was received; `false` otherwise
             */
            bool subscribeBytes(std::vector<std::byte>& out, ZenohSampleMeta* meta = nullptr);

            /***
             * @brief borrow const access to the underlying `z_loaned_subscriber_t`
             * @return loaned subscriber pointer, or `nullptr` if uninitialized
             */
            [[nodiscard]] const z_loaned_subscriber_t* loan() const noexcept;

            /***
             * @brief get cumulative samples rejected due to size mismatch or deserialization error
             * @return monotonic deserialization error counter
             */
            [[nodiscard]] std::uint64_t getDeserializeErrorCount() const noexcept;

            /***
             * @brief query whether this subscriber was constructed in push-callback mode
             * @return `true` in callback mode; `false` in pull mode
             */
            [[nodiscard]] bool isCallbackMode() const noexcept;

            /***
             * @brief get compile-time payload classification for this subscriber
             * @return `ZenohPayloadType` enumerator
             */
            [[nodiscard]] static constexpr ZenohPayloadType getPayloadType() noexcept;

        private:
            friend class BaseSubscriber<ZenohSubscriber<MsgT>, MsgT>;

            /***
             * @brief reference-counted callback dispatch context kept alive across in-flight calls
             */
            struct callback_state_t {
                RawCallback callback {};
                const details::zenoh_session_state_t* session_state { nullptr };
                std::atomic<bool> active { true };
                std::mutex mtx;
                std::vector<std::byte> rx_buf {};
            };

            /***
             * @brief CRTP pull-mode typed receive implementation
             */
            bool subscribeImpl(MsgT& out)
                requires(!kRawVariable);

            /***
             * @brief shared pull-mode typed receive optionally populating `meta`
             */
            bool subscribeWithMeta(MsgT& out, ZenohSampleMeta* meta)
                requires(!kRawVariable);

            /***
             * @brief decode a loaned sample payload into `out` according to `kPayloadType`
             */
            [[nodiscard]] bool decodeSample(const z_loaned_sample_t* loaned, MsgT& out)
                requires(!kRawVariable);

            /***
             * @brief CRTP delivery policy accessor
             */
            [[nodiscard]] ReceivePolicy receivePolicyImpl() const noexcept;

            /***
             * @brief CRTP pull-channel capacity accessor (`0` in callback mode)
             */
            [[nodiscard]] std::size_t historyCapacityImpl() const noexcept;

            /***
             * @brief CRTP session liveness accessor
             */
            [[nodiscard]] bool isSessionOkImpl() const noexcept;

            /***
             * @brief null native handles, validate open session and keyexpr, and build view
             */
            [[nodiscard]] z_view_keyexpr_t initAndValidateEndpoint();

            /***
             * @brief drop any initialized pull-mode ring or FIFO sample handlers
             */
            void dropHandlers() noexcept;

            /***
             * @brief increment deserialization error counter and return `false`
             */
            bool recordDeserializeError() noexcept;

            /***
             * @brief try to pull one sample according to `policy_` (drains to latest for `Latest`)
             * @param out destination owned sample initialized on success
             * @return `true` if a sample was dequeued; `false` otherwise
             */
            [[nodiscard]] bool tryPopSample(z_owned_sample_t& out) noexcept;

            /***
             * @brief copy a `z_loaned_bytes_t` stream into a caller-provided destination pointer
             * @param bytes source Zenoh bytes container
             * @param dst destination buffer with at least `len` bytes
             * @param len expected byte length
             * @return `true` when all `len` bytes were read
             */
            [[nodiscard]] static bool readBytesInto(
                const z_loaned_bytes_t* bytes,
                std::uint8_t* dst,
                std::size_t len
            ) noexcept;

            /***
             * @brief resize `dst` to `z_bytes_len(bytes)` and copy all payload bytes
             * @param bytes source Zenoh bytes container
             * @param dst destination byte buffer
             * @return `true` when all bytes were copied
             */
            [[nodiscard]] static bool
            readIntoBuffer(const z_loaned_bytes_t* bytes, std::vector<std::byte>& dst);

            /***
             * @brief extract keyexpr, encoding, and attachment metadata from a loaned sample
             * @param sample source loaned sample
             * @param meta output metadata struct
             */
            static void extractSampleMeta(const z_loaned_sample_t* sample, ZenohSampleMeta& meta);

            /***
             * @brief C trampoline invoked by `zenoh-pico` for push-callback subscribers
             */
            static void callbackTrampoline(z_loaned_sample_t* sample, void* context) noexcept;

            /***
             * @brief C drop trampoline releasing the heap-allocated shared callback context handle
             */
            static void callbackDropTrampoline(void* context) noexcept;

            /***
             * @brief shared reference keeping `z_owned_session_t` storage alive
             */
            std::shared_ptr<details::zenoh_session_state_t> session_state_;

            /***
             * @brief underlying `zenoh-pico` owned subscriber handle
             */
            z_owned_subscriber_t sub_ {};

            /***
             * @brief pull-mode ring handler used when `policy_ == ReceivePolicy::Latest`
             */
            z_owned_ring_handler_sample_t ring_handler_ {};

            /***
             * @brief pull-mode FIFO handler used when `policy_ == ReceivePolicy::Sequential`
             */
            z_owned_fifo_handler_sample_t fifo_handler_ {};

            /***
             * @brief configured pull-mode delivery policy
             */
            ReceivePolicy policy_ { ReceivePolicy::Latest };

            /***
             * @brief configured pull-mode channel capacity (`0` in callback mode)
             */
            std::size_t queue_depth_ { 0U };

            /***
             * @brief `true` when constructed in push-callback mode
             */
            bool callback_mode_ { false };

            /***
             * @brief callback dispatch context (`nullptr` in pull mode)
             */
            std::shared_ptr<callback_state_t> callback_state_ {};

            /***
             * @brief pre-allocated deferred teardown node for callback-thread destruction
             */
            std::unique_ptr<details::deferred_sub_node_t> deferred_node_ {};

            /***
             * @brief reusable receive scratch buffer for pull-mode FlatBuffers decoding
             */
            std::vector<std::byte> rx_buf_ {};

            /***
             * @brief monotonic count of samples rejected for invalid size or deserialization error
             */
            std::atomic<std::uint64_t> deserialize_errors_ { 0U };
        };

    } // namespace web
} // namespace comm

using comm::web::ZenohSubscriber;
} // namespace mar

#include "miniawarch/impl/comm/web/zenoh_subscriber_impl.hpp"

#endif //! COMM__WEB__ZENOH_SUBSCRIBER_HPP
