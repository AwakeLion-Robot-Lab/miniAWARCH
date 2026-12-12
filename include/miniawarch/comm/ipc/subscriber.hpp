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
#include <optional>
#include <span>
#include <string_view>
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
         * @brief shared-memory IPC subscriber with compile-time tri-channel dispatch
         * @tparam MsgT message type matching the publisher: fixed raw POD (`Inline` / `RawPool`),
         *              variable-length raw POD (`is_raw_variable_v<MsgT>` -> `RawPool`), or
         *              non-POD specializing `SerializerTraits<MsgT>` (`SerializedPool`)
         * @details attaches to an existing `Publisher<MsgT>` shared-memory topic, validates full
         *          `TopicHeader` metadata (including `channel_mode`, `serializer_id`, and
         *          `capacity`), positions its cursor in O(1) at the latest committed frame, and
         *          exposes `tryBorrow()` returning a zero-copy `ReadHandle` pointing to the exact
         *          valid payload slice in all pool modes. Each `Subscriber` instance is intended
         *          for single-reader-thread use; all borrowed `ReadHandle` objects must be
         *          destroyed before the `Subscriber` is destroyed.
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
             * @throw std::invalid_argument invalid topic name
             * @throw std::runtime_error uninitialized segment or `TopicHeader` contract mismatch
             * @throw std::system_error POSIX failure or missing topic segment
             */
            explicit Subscriber(std::string_view topic);

            /***
             * @brief unmap the attached shared-memory segment
             */
            ~Subscriber() = default;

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
            [[nodiscard]] std::size_t depth() const noexcept;

            /***
             * @brief get single-slot maximum payload capacity in bytes reported in `TopicHeader`
             * @return slot payload capacity in bytes
             */
            [[nodiscard]] std::size_t capacity() const noexcept;

            /***
             * @brief get compile-time channel mode for this subscriber
             * @return `ChannelMode::Inline`, `ChannelMode::RawPool`, or
             *         `ChannelMode::SerializedPool`
             */
            [[nodiscard]] static constexpr layout::ChannelMode channelMode() noexcept;

            /***
             * @brief query whether this topic uses `PacketBuffer` + `MemPool`
             * @return `true` in `RawPool` and `SerializedPool`
             */
            [[nodiscard]] static constexpr bool isPoolMode() noexcept;

            /***
             * @brief get total frames rejected due to deserialization or verification failure
             * @return monotonic deserialization error counter (`0` in raw modes)
             */
            [[nodiscard]] std::uint64_t deserializeErrorCount() const noexcept;

        private:
            friend class BaseSubscriber<Subscriber<MsgT>, MsgT>;

            /***
             * @brief CRTP value receive (`Inline`, fixed `RawPool`, and `SerializedPool`)
             */
            bool subscribeImpl(MsgT& out) noexcept(subscribeIsNoexcept())
                requires(!kRawVariable);

            /***
             * @brief CRTP zero-copy slice borrow implementation (all pool modes)
             */
            [[nodiscard]] std::optional<ReadHandle> tryBorrowImpl() noexcept
                requires(kPoolMode);

            /***
             * @brief attached POSIX shared-memory segment
             */
            osal::SHM<osal::SHMType::Normal> region_;

            /***
             * @brief mapped pointer to `TopicHeader`
             */
            layout::TopicHeader* header_ { nullptr };

            /***
             * @brief attached packet buffer plane in pool modes
             */
            std::optional<utils::PacketBuffer> pkt_;

            /***
             * @brief local consumer sequence cursor for `Inline` mode
             */
            std::atomic<std::uint64_t> tail_ { 0 };

            /***
             * @brief last consumed `PacketBuffer` publish position in pool modes
             */
            std::uint64_t last_pos_ { 0 };

            /***
             * @brief inline per-slot seqlock sequence array
             */
            std::atomic<std::uint64_t>* seq_array_ { nullptr };

            /***
             * @brief inline aligned payload storage base
             */
            std::byte* data_ { nullptr };

            /***
             * @brief ring or pool slot count from `TopicHeader`
             */
            std::size_t depth_ { 0 };

            /***
             * @brief single-slot maximum payload byte capacity from `TopicHeader`
             */
            std::size_t capacity_ { 0 };

            /***
             * @brief inline ring index bitmask (`depth_ - 1`)
             */
            std::uint64_t mask_ { 0 };

            /***
             * @brief inline slot stride in bytes
             */
            std::size_t stride_ { 0 };

            /***
             * @brief monotonic deserialization error counter (`SerializedPool` mode)
             */
            std::uint64_t deserialize_errors_ { 0 };
        };

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/ipc/subscriber_impl.hpp"

#endif //! COMM__IPC__SUBSCRIBER_HPP
