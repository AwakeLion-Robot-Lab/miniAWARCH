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
#include <string>
#include <string_view>
#include <type_traits>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/subscriber_base.hpp"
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
         * @brief shared-memory IPC subscriber with compile-time dual-channel dispatch
         * @tparam MsgT trivially copyable message type (`alignof(MsgT) <= 64`)
         * @details attaches to an existing `Publisher<MsgT>` shared-memory topic, validates full
         *          `TopicHeader` metadata, positions its cursor in O(1) at the latest committed
         *          frame, and exposes zero-copy read-only `ReadHandle` views via `tryBorrow()`
         *          when `sizeof(MsgT) > 64`. Each `Subscriber` instance is intended for single-
         *          reader-thread use; all borrowed `ReadHandle` objects must be destroyed before
         *          the `Subscriber` is destroyed.
         */
        template<typename MsgT>
        class Subscriber: public SubscriberBase<Subscriber<MsgT>, MsgT> {
        public:
            static_assert(
                std::is_trivially_copyable_v<MsgT>,
                "comm::ipc::Subscriber<MsgT> requires a trivially copyable message type"
            );
            static_assert(
                alignof(MsgT) <= layout::kCacheLineSize,
                "comm::ipc::Subscriber<MsgT> requires alignof(MsgT) <= 64"
            );

            /***
             * @brief compile-time flag selecting zero-copy pool mode (`sizeof(MsgT) > 64`)
             */
            static constexpr bool kPoolMode = sizeof(MsgT) > layout::kInlineThreshold;

            /***
             * @brief process-local read-only slot handle alias for pool-mode zero-copy reading
             */
            using ReadHandle = utils::MemPool::ReadHandle;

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
             * @brief query whether this message type uses pool mode
             * @return `true` when `sizeof(MsgT) > 64`
             */
            [[nodiscard]] static constexpr bool isPoolMode() noexcept;

        private:
            friend class SubscriberBase<Subscriber<MsgT>, MsgT>;

            /***
             * @brief CRTP value receive implementation
             */
            bool subscribeImpl(MsgT& out) noexcept;

            /***
             * @brief CRTP zero-copy borrow implementation (enabled only in pool mode)
             */
            [[nodiscard]] std::optional<ReadHandle> tryBorrowImpl() noexcept
                requires(kPoolMode);

            /***
             * @brief CRTP topic name getter
             */
            [[nodiscard]] std::string_view topicImpl() const noexcept;

            /***
             * @brief original logical topic path
             */
            std::string topic_;

            /***
             * @brief attached POSIX shared-memory segment
             */
            osal::SHM<osal::SHMType::Normal> region_;

            /***
             * @brief mapped pointer to `TopicHeader`
             */
            layout::TopicHeader* header_ { nullptr };

            /***
             * @brief attached packet buffer plane in pool mode
             */
            std::optional<utils::PacketBuffer> pkt_;

            /***
             * @brief local consumer sequence cursor for inline mode
             */
            std::atomic<std::uint64_t> tail_ { 0 };

            /***
             * @brief last consumed `PacketBuffer` publish position in pool mode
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
             * @brief inline ring index bitmask (`depth_ - 1`)
             */
            std::uint64_t mask_ { 0 };

            /***
             * @brief inline slot stride in bytes
             */
            std::size_t stride_ { 0 };
        };

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/ipc/subscriber_impl.hpp"

#endif //! COMM__IPC__SUBSCRIBER_HPP
