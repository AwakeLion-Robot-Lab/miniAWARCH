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

#ifndef COMM__IPC__SUBSCRIBER_HPP
#define COMM__IPC__SUBSCRIBER_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/base_subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/utils/packet_buffer.hpp"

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
         * @brief shared-memory IPC subscriber with compile-time tri-channel dispatch
         * @tparam MsgT message type matching the publisher: fixed raw POD (`Inline` / `RawPool`),
         *              variable-length raw POD (`is_raw_variable_v<MsgT>` -> `RawPool`), or
         *              non-POD specializing `SerializerTraits<MsgT>` (`SerializedPool`)
         * @details attaches to an existing `Publisher<MsgT>` shared-memory topic, validates full
         *          `TopicHeader` metadata (including `channel_mode`, `serializer_id`, and
         *          `capacity`), positions its cursor in O(1) at the latest committed frame, and
         *          exposes `tryBorrow()` returning a zero-copy `ReadHandle` pointing to the exact
         *          valid payload slice in all pool modes. Backing mappings and local pool views are
         *          reference-counted so previously borrowed `ReadHandle` objects stay valid across
         *          explicit `tryReconnect()` calls and even after the `Subscriber` is destroyed.
         *          Each `Subscriber` instance is intended for single-thread subscriber use within
         *          the process that constructed it and must not be shared across `fork()` without
         *          `exec()` because inherited descriptors share the same Linux OFD lock.
         */
        template<typename MsgT>
        class Subscriber final: public BaseSubscriber<Subscriber<MsgT>, MsgT> {
        private:
            /***
             * @brief compile-time wire contract helper for `MsgT`
             */
            using Contract = comm::details::TopicContract<MsgT>;

            /***
             * @brief compute `noexcept` predicate for `subscribeImpl()`
             */
            static constexpr bool subscribeIsNoexcept() noexcept
            {
                if constexpr (Contract::kSerializedMode)
                {
                    return noexcept(Serializer<MsgT>::deserialize(
                        std::declval<std::span<const std::byte>>(),
                        std::declval<MsgT&>()
                    ));
                }
                else
                {
                    return true;
                }
            }

        public:
            /***
             * @brief CRTP base class alias
             */
            using Base = BaseSubscriber<Subscriber<MsgT>, MsgT>;

            /***
             * @brief subscriber pointer type
             */
            using Ptr = std::unique_ptr<Subscriber<MsgT>>;

            /***
             * @brief process-local read-only slot handle alias for pool-mode zero-copy reading
             */
            using ReadHandle = utils::MemPool::ReadHandle;

            /***
             * @brief fixed POD header type at offset 0 for raw fixed and variable channels
             */
            using RawHeader = typename Contract::RawHeader;

            /***
             * @brief compile-time flag indicating a variable-length `RawPool` message
             */
            static constexpr bool kRawVariable = Contract::kRawVariable;

            /***
             * @brief compile-time selected `ChannelMode` (`Inline`, `RawPool`, or `SerializedPool`)
             */
            static constexpr layout::ChannelMode kChannelMode = Contract::kChannelMode;

            /***
             * @brief compile-time flag indicating `PacketBuffer` + `MemPool` backing
             */
            static constexpr bool kPoolMode = Contract::kPoolMode;

            /***
             * @brief compile-time flag indicating FlatBuffers `SerializedPool` mode
             */
            static constexpr bool kSerializedMode = Contract::kSerializedMode;

            /***
             * @brief attach to an existing shared-memory topic and validate its wire contract
             * @param topic hierarchical topic name matching the publisher
             * @param policy delivery policy (`ReceivePolicy::Latest` by default;
             *               `ReceivePolicy::Sequential` for FIFO reading within finite retention)
             * @throw std::invalid_argument invalid topic name or invalid `policy`
             * @throw std::runtime_error uninitialized segment or `TopicHeader` contract mismatch
             * @throw std::system_error POSIX failure or missing topic segment
             */
            explicit Subscriber(
                std::string_view topic,
                ReceivePolicy policy = ReceivePolicy::Latest
            );

            /***
             * @brief release subscriber's session reference; surviving `ReadHandle`s keep old
             *        sessions mapped until the final handle drops
             */
            ~Subscriber();

            /***
             * @brief disable copying and moving
             */
            Subscriber(const Subscriber&) = delete;
            Subscriber& operator=(const Subscriber&) = delete;
            Subscriber(Subscriber&&) = delete;
            Subscriber& operator=(Subscriber&&) = delete;

            /***
             * @brief get topic ring or pool depth reported in `TopicHeader`
             * @return slot count
             */
            [[nodiscard]] std::size_t getDepth() const noexcept;

            /***
             * @brief get single-slot maximum payload capacity in bytes reported in `TopicHeader`
             * @return slot payload capacity in bytes
             */
            [[nodiscard]] std::size_t getCapacity() const noexcept;

            /***
             * @brief get compile-time channel mode for this subscriber
             * @return `ChannelMode::Inline`, `ChannelMode::RawPool`, or
             *         `ChannelMode::SerializedPool`
             */
            [[nodiscard]] static constexpr layout::ChannelMode getChannelMode() noexcept;

            /***
             * @brief query whether this topic uses `PacketBuffer` + `MemPool`
             * @return `true` in `RawPool` and `SerializedPool`
             */
            [[nodiscard]] static constexpr bool isPoolMode() noexcept;

            /***
             * @brief get total frames rejected due to deserialization or verification failure
             * @return monotonic deserialization error counter (`0` in raw modes)
             */
            [[nodiscard]] std::uint64_t getDeserializeErrorCount() const noexcept;

        private:
            friend class BaseSubscriber<Subscriber<MsgT>, MsgT>;

            /***
             * @brief CRTP value receive (`Inline`, fixed `RawPool`, and `SerializedPool`)
             */
            bool subscribeImpl(MsgT& out, ReceiveInfo* info = nullptr) noexcept(
                subscribeIsNoexcept()
            )
                requires(!kRawVariable);

            /***
             * @brief CRTP zero-copy slice borrow implementation (all pool modes)
             */
            [[nodiscard]] std::optional<ReadHandle> tryBorrowImpl(
                ReceiveInfo* info = nullptr
            ) noexcept
                requires(kPoolMode);

            [[nodiscard]] std::optional<ReadHandle> acquireFrame(std::uint64_t& missed) noexcept
                requires(kPoolMode);

            void recordDelivery(ReceiveInfo* info, std::uint64_t missed) noexcept;

            [[nodiscard]] ReceivePolicy receivePolicyImpl() const noexcept;
            [[nodiscard]] std::uint64_t missedCountImpl() const noexcept;
            [[nodiscard]] std::size_t historyCapacityImpl() const noexcept;

            [[nodiscard]] bool isSessionOkImpl() const noexcept;
            [[nodiscard]] ReconnectStatus tryReconnectImpl();
            [[nodiscard]] bool isConnectedImpl() const noexcept;
            [[nodiscard]] std::uint64_t reconnectCountImpl() const noexcept;
            [[nodiscard]] std::uint64_t contractErrorCountImpl() const noexcept;

            struct pool_view_t {
                std::optional<utils::PacketBuffer> pkt {};
                std::uint32_t subscriber_id { utils::MemPool::kInvalidOwnerID };
            };

            struct inline_view_t {
                std::atomic<std::uint64_t>* seq_array { nullptr };
                std::byte* data { nullptr };
                std::uint64_t mask { 0 };
                std::size_t stride { 0 };
            };

            // The subscriber and each borrowed frame hold one reference to the mapping.
            struct session_t: std::conditional_t<kPoolMode, pool_view_t, inline_view_t> {
                osal::SHM<osal::SHMType::Normal> region;
                layout::TopicHeader* header { nullptr };
                /***
                 * @brief reference count for `ReadHandle` objects
                 */
                std::atomic<std::uint64_t> refcount { 1 };

                explicit session_t(osal::SHM<osal::SHMType::Normal>&& shm) noexcept;
                ~session_t();

                session_t(const session_t&) = delete;
                session_t& operator=(const session_t&) = delete;

                static void addRef(void* raw) noexcept;
                static void releaseRef(void* raw) noexcept;
            };

            /***
             * @brief validate all immutable `TopicHeader` wire contract fields against `MsgT`
             */
            [[nodiscard]] static const char*
            headerError(const layout::TopicHeader* header, std::size_t mapped_size) noexcept;

            [[nodiscard]] bool attachSession(
                osal::SHM<osal::SHMType::Normal>&& region,
                layout::TopicHeader* header,
                bool replay
            );

            /***
             * @brief release subscriber's reference to `session_` without invalidating live handles
             */
            void detachSession() noexcept;

            /***
             * @brief configured delivery policy (`Latest` or `Sequential`)
             */
            ReceivePolicy policy_ { ReceivePolicy::Latest };

            /***
             * @brief deterministic encoded POSIX shared-memory name for this topic
             */
            std::string encoded_shm_name_ {};

            /***
             * @brief currently active reference-counted topic session (`nullptr` when detached)
             */
            session_t* session_ { nullptr };

            /***
             * @brief next publish sequence position to read in both inline and pool modes
             */
            std::uint64_t next_pos_ { 0 };

            /***
             * @brief monotonic deserialization error counter (`SerializedPool` mode)
             */
            std::uint64_t deserialize_errors_ { 0 };

            /***
             * @brief monotonic count of unread frames skipped or overwritten since attach
             */
            std::uint64_t missed_count_ { 0 };

            /***
             * @brief monotonic count of successful reconnects to replacement publisher epochs
             */
            std::uint64_t reconnect_count_ { 0 };

            /***
             * @brief monotonic count of contract mismatches rejected during `tryReconnect()`
             */
            std::uint64_t contract_errors_ { 0 };

            /***
             * @brief latch reporting `ReceiveInfo::reconnected = true` on next delivered frame
             */
            bool pending_reconnected_ { false };
        };

    } // namespace ipc
} // namespace comm

using comm::ipc::Subscriber;
} // namespace mar

#include "miniawarch/impl/comm/ipc/subscriber_impl.hpp"

#endif //! COMM__IPC__SUBSCRIBER_HPP
