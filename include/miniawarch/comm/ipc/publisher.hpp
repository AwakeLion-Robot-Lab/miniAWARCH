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

#ifndef COMM__IPC__PUBLISHER_HPP
#define COMM__IPC__PUBLISHER_HPP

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
         * @brief publisher class
         * @tparam MsgT message type
         */
        template<typename MsgT>
        class Publisher {
        public:
            /***
             * @brief constructor: create the topic region and initialize the wire layout
             * @param topic topic name
             * @param capacity ring capacity
             * @param pool_slots pool slot count, must be a power of 2 and >= 2
             * @note capacity must be pow of 2. The topic becomes a pool topic
             *       when sizeof(MsgT) exceeds the inline threshold and
             *       pool_slots >= 2 — the region then carries a PacketBuffer
             *       (control + MemPool) right after the header and messages
             *       are zero-copy. Otherwise it is a pure inline ring (one
             *       memcpy each way). Pass pool_slots = 0 to force an inline
             *       topic even for large messages.
             */
            explicit Publisher(
                std::string_view topic,
                std::size_t capacity = 64,
                std::uint32_t pool_slots = 8
            );

            /***
             * @brief publish a message (latest-wins broadcast)
             * @param msg message to publish
             * @return true if the message was published; false when the pool
             *         is full (every slot held by readers) and the frame was
             *         dropped — the dropped-frame counter is incremented so
             *         the drop is observable, not silent
             * @note inline topics always return true
             */
            bool publish(const MsgT& msg) noexcept;

            /***
             * @brief number of frames dropped because the pool was full
             * @return pool-full drop counter (pool topics); 0 for inline topics
             */
            std::uint64_t dropped() const noexcept;

        private:
            /***
             * @brief whether the topic becomes a pool topic: sizeof(MsgT)
             *        exceeds the inline threshold and a pool was configured
             * @param pool_slots pool slot count from the constructor
             * @return true if the region carries a PacketBuffer
             */
            static constexpr bool pool_mode_of(std::uint32_t pool_slots) noexcept;

            /***
             * @brief total region size (header + PacketBuffer when pool topic,
             *        header + inline ring otherwise)
             * @param capacity ring capacity
             * @param pool_slots pool slot count from the constructor
             * @return size in bytes
             */
            static constexpr std::size_t
            region_size_of(std::size_t capacity, std::uint32_t pool_slots) noexcept;

            /***
             * @brief whether the topic is a pool topic (descriptor ring + pool)
             */
            bool pool_mode_ = false;

            /***
             * @brief shared memory region, owned by the publisher
             */
            osal::SHM<osal::SHMType::Normal> region_;

            /***
             * @brief pool plane (PacketBuffer: control + MemPool), attached
             *        when pool_mode_
             */
            std::optional<PacketBuffer> pkt_;

            /***
             * @brief producer head, line2 of the wire layout (seqlock wIdx)
             */
            std::atomic<std::uint64_t>* head_ = nullptr;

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

            /***
             * @brief local monotonic position, next slot sequence to write
             */
            std::uint64_t pos_ = 0;
        };

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/ipc/publisher_impl.hpp"

#endif //! COMM__IPC__PUBLISHER_HPP
