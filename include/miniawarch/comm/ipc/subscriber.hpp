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
#include <string_view>

// miniAWARCH library
#include "miniawarch/comm/packet.hpp"
#include "miniawarch/osal/shm.hpp"

/***
 * @brief a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief for inter-process and web communication
 */
namespace comm {
    /***
     * @brief inter-process communication
     */
    namespace ipc {

        /***
         * @brief subscriber class
         * @tparam MsgT message type
         */
        template<typename MsgT>
        class Subscriber {
        public:
            /***
             * @brief constructor
             * @param topic topic name
             */
            explicit Subscriber(std::string_view topic);

            /***
             * @brief receive the newest message published since the last call
             * @param out output message
             * @return true if a message was received, false if none available
             * @note pool topics copy the latest packet out of the pool; use
             *       try_recv_frame for the zero-copy view
             */
            bool try_recv(MsgT& out) noexcept;

            /***
             * @brief acquire the latest pool packet without copying (zero-copy)
             * @return a Borrow pinning the latest payload, or nullopt when
             *         nothing is published yet or the topic is inline
             * @note inline topics have no pool — returns nullopt; use try_recv
             */
            std::optional<PacketBuffer::Borrow> try_recv_frame() noexcept;

        private:
            /***
             * @brief whether the topic is a pool topic (descriptor ring + pool)
             */
            bool pool_mode_ = false;

            /***
             * @brief shared memory region, joined (not owned) by the subscriber
             */
            osal::SHM<osal::SHMType::Normal> region_;

            /***
             * @brief pool plane (PacketBuffer: control + MemPool), attached
             *        when pool_mode_
             * @note attached with initialize == false — a subscriber must
             *       never write the pool area; a missing pool throws
             */
            std::optional<PacketBuffer> pkt_;

            /***
             * @brief producer head, line2 of the wire layout (seqlock wIdx)
             */
            std::atomic<std::uint64_t>* head_ = nullptr;

            /***
             * @brief local consumer position (next ring sequence to read)
             * @note deliberately NOT the shared tail of the wire layout — each
             *       subscriber instance tracks its own position so N readers
             *       can consume the same ring independently (the region tail
             *       stays pinned in the layout for ABI stability, unused)
             */
            std::atomic<std::uint64_t> tail_ { 0 };

            /***
             * @brief PacketBuffer position of the last packet returned by
             *        try_recv, so a pool topic answers "anything newer?" the
             *        same way the inline ring does
             */
            std::uint64_t last_pos_ = 0;

            /***
             * @brief per-slot sequence markers, SEQ_ARRAY of the wire layout
             */
            std::atomic<std::uint64_t>* seq_array_ = nullptr;

            /***
             * @brief data region of the wire layout
             */
            std::byte* data_ = nullptr;

            /***
             * @brief ring capacity, mask, slot stride in bytes
             */
            std::uint64_t capacity_ = 0, mask_ = 0, stride_ = 0;
        };

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/ipc/subscriber_impl.hpp"

#endif //! COMM__IPC__SUBSCRIBER_HPP
