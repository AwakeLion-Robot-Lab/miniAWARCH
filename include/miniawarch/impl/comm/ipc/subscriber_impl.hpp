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

#ifndef IMPL__COMM__IPC__SUBSCRIBER_IMPL_HPP
#define IMPL__COMM__IPC__SUBSCRIBER_IMPL_HPP

// C++ standard library
#include <cstring>
#include <stdexcept>
#include <type_traits>

// miniAWARCH library
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/impl/osal/shm_impl.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/utils/seqlock.hpp"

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
         * @brief constructor: join an existing topic region and validate the wire contract
         * @param topic topic name (no '/'), e.g. "imu"
         * @throw std::invalid_argument wire contract mismatch (magic/version/type)
         * @throw std::runtime_error pool topic with an uninitialized pool
         * @throw std::system_error POSIX failure or topic region missing
         *       (construct the Publisher first)
         */
        template<typename MsgT>
        Subscriber<MsgT>::Subscriber(std::string_view topic): region_(topic, 0)
        {
            static_assert(
                std::is_trivially_copyable_v<MsgT>,
                "Subscriber<MsgT> requires a trivially copyable MsgT (nanopb fixed-size POD)"
            );

            auto* base = region_.data();

            /* validate the wire contract — a mismatch means a different binary
             * published this topic; the magic acquire pairs with the owner's release */
            const std::uint64_t magic =
                reinterpret_cast<std::atomic<std::uint64_t>*>(base + layout::magic_off)
                    ->load(std::memory_order_acquire);
            if (magic != layout::magic)
                throw std::runtime_error("Subscriber: region is not an AWIPC topic");

            std::uint32_t version = 0;
            std::memcpy(&version, base + layout::version_off, sizeof(version));
            if (version != layout::version)
                throw std::runtime_error("Subscriber: wire layout version mismatch");

            std::uint8_t is_pod = 0;
            std::memcpy(&is_pod, base + layout::is_pod_off, sizeof(is_pod));
            if (!is_pod)
                throw std::runtime_error("Subscriber: topic is not POD");

            std::uint8_t pool_mode = 0;
            std::memcpy(&pool_mode, base + layout::pool_mode_off, sizeof(pool_mode));
            pool_mode_ = pool_mode != 0;

            std::uint32_t type_size = 0;
            std::memcpy(&type_size, base + layout::type_size_off, sizeof(type_size));
            if (type_size != sizeof(MsgT))
                throw std::runtime_error("Subscriber: message type size mismatch");

            std::uint32_t capacity = 0, cap_mask = 0, stride = 0;
            std::memcpy(&capacity, base + layout::capacity_off, sizeof(capacity));
            std::memcpy(&cap_mask, base + layout::mask_off, sizeof(cap_mask));
            std::memcpy(&stride, base + layout::stride_off, sizeof(stride));
            if (cap_mask != capacity - 1 || !layout::is_pow2(capacity))
                throw std::runtime_error("Subscriber: invalid ring capacity");

            capacity_ = capacity;
            mask_ = cap_mask;
            stride_ = stride;

            head_ = reinterpret_cast<std::atomic<std::uint64_t>*>(base + layout::head_off);
            /* tail stays local: N readers consume the ring independently,
             * the shared tail of the wire layout is unused (ABI-pinned) */
            seq_array_ = reinterpret_cast<std::atomic<std::uint64_t>*>(
                base + layout::seq_array_offset(capacity_)
            );
            data_ = base + layout::data_region_offset(capacity_);

            if (pool_mode_)
            {
                /* pool topic: the payload pool sits right after the header as
                 * a PacketBuffer (control + MemPool) */
                std::uint32_t slot_count = 0, slot_size = 0;
                std::memcpy(&slot_count, base + layout::pool_slot_count_off, sizeof(slot_count));
                std::memcpy(&slot_size, base + layout::pool_slot_size_off, sizeof(slot_size));
                if (slot_count < 2 || !layout::is_pow2(slot_count))
                    throw std::runtime_error("Subscriber: invalid pool slot count");
                if (slot_size == 0 || sizeof(MsgT) > slot_size)
                    throw std::runtime_error("Subscriber: message does not fit the pool slot");

                /* initialize == false: the owner initialized the pool area, so
                 * a mismatch here means a corrupt region — fail loudly */
                pkt_.emplace(
                    base + layout::pool_header_offset(),
                    slot_count,
                    slot_size,
                    false
                );
            }
            else if (stride != sizeof(MsgT))
            {
                throw std::runtime_error("Subscriber: slot stride mismatch");
            }
        }

        /***
         * @brief receive the newest message published since the last call
         * @param out output message
         * @return true if a message was received, false if none available
         * @note inline path: batch read drains everything published since the
         *       last call and returns the latest one; the local position
         *       advances once per call — each subscriber consumes the ring
         *       independently. Pool path: copy the latest packet out.
         */
        template<typename MsgT>
        bool Subscriber<MsgT>::try_recv(MsgT& out) noexcept
        {
            if (pool_mode_)
            {
                /* gate on the published position so a pool topic answers
                 * "anything newer?" like the inline ring does */
                const std::uint64_t pos = pkt_->position();
                if (pos == last_pos_)
                    return false;
                std::uint64_t consumed = 0;
                auto pkt = pkt_->acquire(&consumed);
                if (!pkt)
                    return false; /* position moved but the frame is gone; retry */
                /* advance on the position acquire() consumed (producer head at
                 * its read); re-reading and advancing on that skips mid-flight commits */
                last_pos_ = consumed;
                const std::size_t n = pkt->size() < sizeof(MsgT)
                    ? static_cast<std::size_t>(pkt->size())
                    : sizeof(MsgT);
                std::memcpy(&out, pkt->data(), n);
                return true;
            }

            auto msg = utils::seqlock_batch_read<MsgT>(
                seq_array_,
                mask_,
                head_,
                &tail_,
                /* payload load is intentionally racy-under-seqlock */
                [&](std::size_t idx) __attribute__((no_sanitize("thread"))) {
                    MsgT tmp;
                    std::memcpy(&tmp, data_ + idx * stride_, stride_);
                    return tmp;
                },
                [](MsgT&&) { /* POD has no destructor — a torn read is just dropped */ }
            );
            if (!msg)
                return false;
            out = *msg;
            return true;
        }

        /***
         * @brief acquire the latest pool packet without copying (zero-copy)
         * @return a Borrow pinning the latest payload, or nullopt when nothing
         *         is published yet or the topic is inline
         */
        template<typename MsgT>
        std::optional<PacketBuffer::Borrow> Subscriber<MsgT>::try_recv_frame() noexcept
        {
            if (!pool_mode_)
                return std::nullopt;
            return pkt_->acquire();
        }

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__SUBSCRIBER_IMPL_HPP
