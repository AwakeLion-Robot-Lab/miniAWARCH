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

#ifndef IMPL__COMM__IPC__PUBLISHER_IMPL_HPP
#define IMPL__COMM__IPC__PUBLISHER_IMPL_HPP

// C++ standard library
#include <cstring>
#include <stdexcept>
#include <type_traits>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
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
         * @brief whether the topic becomes a pool topic: sizeof(MsgT)
         *        exceeds the inline threshold and a pool was configured
         * @param pool_slots pool slot count from the constructor
         * @return true if the ring carries pool descriptors
         */
        template<typename MsgT>
        inline constexpr bool Publisher<MsgT>::pool_mode_of(std::uint32_t pool_slots) noexcept
        {
            return pool_slots >= 2 && sizeof(MsgT) > layout::pool_threshold_default;
        }

        /***
         * @brief total region size (header + PacketBuffer when pool topic,
         *        header + inline ring otherwise)
         * @param capacity ring capacity
         * @param pool_slots pool slot count from the constructor
         * @return size in bytes
         */
        template<typename MsgT>
        inline constexpr std::size_t
        Publisher<MsgT>::region_size_of(std::size_t capacity, std::uint32_t pool_slots) noexcept
        {
            if (pool_mode_of(pool_slots))
                return layout::header_size
                    + PacketBuffer::region_size(
                        pool_slots,
                        static_cast<std::uint32_t>(sizeof(MsgT))
                    );
            return layout::total_size(capacity, sizeof(MsgT));
        }

        /***
         * @brief constructor: create the topic region and initialize the wire layout
         * @param topic topic name (no '/'), e.g. "imu"
         * @param capacity ring capacity, must be a power of 2 and >= 2
         * @param pool_slots pool slot count (0 disables the pool)
         * @throw std::invalid_argument invalid capacity/pool_slots
         * @throw std::runtime_error topic already owned by another process
         * @throw std::system_error POSIX failure
         */
        template<typename MsgT>
        Publisher<MsgT>::Publisher(
            std::string_view topic,
            std::size_t capacity,
            std::uint32_t pool_slots
        ):
            pool_mode_(false),
            region_(topic, region_size_of(capacity, pool_slots))
        {
            static_assert(
                std::is_trivially_copyable_v<MsgT>,
                "Publisher<MsgT> requires a trivially copyable MsgT (nanopb fixed-size POD)"
            );

            if (capacity < 2 || !layout::is_pow2(capacity))
                throw std::invalid_argument("Publisher: capacity must be a power of 2 and >= 2");
            if (pool_slots != 0 && (pool_slots < 2 || !layout::is_pow2(pool_slots)))
                throw std::invalid_argument("Publisher: pool_slots must be a power of 2 and >= 2");
            if (!region_.is_owner())
                throw std::runtime_error("Publisher: topic already owned by another process");

            pool_mode_ = pool_mode_of(pool_slots);
            capacity_ = capacity;
            mask_ = capacity - 1;
            stride_ = sizeof(MsgT);

            auto* base = region_.data();
            head_ = reinterpret_cast<std::atomic<std::uint64_t>*>(base + layout::head_off);
            seq_array_ = reinterpret_cast<std::atomic<std::uint64_t>*>(
                base + layout::seq_array_offset(capacity_)
            );
            data_ = base + layout::data_region_offset(capacity_);

            /* init the wire layout: zero everything, write the metadata, store
             * magic LAST — a joiner that sees magic sees a fully initialized region */
            std::memset(base, 0, region_.size());

            const std::uint32_t version = layout::version;
            const std::uint32_t type_size = static_cast<std::uint32_t>(sizeof(MsgT));
            const std::uint8_t is_pod = 1;
            const std::uint8_t pool_mode = static_cast<std::uint8_t>(pool_mode_);
            const std::uint32_t capacity32 = static_cast<std::uint32_t>(capacity_);
            const std::uint32_t mask32 = static_cast<std::uint32_t>(mask_);
            const std::uint32_t stride32 = static_cast<std::uint32_t>(stride_);
            const std::uint32_t pool_threshold = layout::pool_threshold_default;
            const std::uint32_t pool_slot_count32 = pool_mode_ ? pool_slots : 0;
            const std::uint32_t pool_slot_size32 =
                pool_mode_ ? static_cast<std::uint32_t>(sizeof(MsgT)) : 0;
            const std::uint64_t magic = layout::magic;

            std::memcpy(base + layout::version_off, &version, sizeof(version));
            std::memcpy(base + layout::type_size_off, &type_size, sizeof(type_size));
            std::memcpy(base + layout::is_pod_off, &is_pod, sizeof(is_pod));
            std::memcpy(base + layout::pool_mode_off, &pool_mode, sizeof(pool_mode));
            std::memcpy(base + layout::capacity_off, &capacity32, sizeof(capacity32));
            std::memcpy(base + layout::mask_off, &mask32, sizeof(mask32));
            std::memcpy(base + layout::stride_off, &stride32, sizeof(stride32));
            std::memcpy(base + layout::pool_threshold_off, &pool_threshold, sizeof(pool_threshold));
            std::memcpy(
                base + layout::pool_slot_count_off,
                &pool_slot_count32,
                sizeof(pool_slot_count32)
            );
            std::memcpy(
                base + layout::pool_slot_size_off,
                &pool_slot_size32,
                sizeof(pool_slot_size32)
            );

            /* init the pool plane (owner path): zeroed by the memset above,
             * so the pool magic check finds an unset pool and stamps its own */
            if (pool_mode_)
            {
                pkt_.emplace(
                    base + layout::pool_header_offset(),
                    pool_slots,
                    static_cast<std::uint32_t>(sizeof(MsgT))
                );
            }

            /* magic last — the region-ready publish point: a joiner's acquire
             * load on it is ordered after every write above (header + pool) */
            reinterpret_cast<std::atomic<std::uint64_t>*>(base + layout::magic_off)
                ->store(magic, std::memory_order_release);
        }

        /***
         * @brief publish a message (latest-wins broadcast)
         * @param msg message to publish
         * @return true when published; false when the pool is full (every
         *         slot held by readers) — the dropped-frame counter is
         *         incremented so the drop is observable
         * @note inline topics always return true. Pool path: begin() allocs a
         *       pool slot (a full pool is counted as a drop and returns
         *       nullptr), the message is copied in place, then commit()
         *       publishes the descriptor — the copy lands before the release
         *       fence, so a reader that acquires the descriptor sees the
         *       complete slot data.
         */
        template<typename MsgT>
        bool Publisher<MsgT>::publish(const MsgT& msg) noexcept
        {
            if (!pool_mode_)
            {
                utils::seqlock_write(
                    seq_array_, pos_, mask_, head_,
                    /* payload store is intentionally racy-under-seqlock */
                    [&](std::size_t idx) __attribute__((no_sanitize("thread"))) {
                        std::memcpy(data_ + idx * stride_, &msg, sizeof(MsgT));
                    }
                );
                ++pos_;
                return true;
            }

            /* pool path: write in place, then publish the descriptor */
            std::byte* slot = pkt_->begin(sizeof(MsgT));
            if (slot == nullptr)
                return false; /* begin() counted the drop itself */
            std::memcpy(slot, &msg, sizeof(MsgT));
            pkt_->commit(sizeof(MsgT));
            return true;
        }

        /***
         * @brief number of frames dropped because the pool was full
         * @return dropped-frame counter of the region header
         */
        template<typename MsgT>
        std::uint64_t Publisher<MsgT>::dropped() const noexcept
        {
            return pool_mode_ ? pkt_->dropped() : 0;
        }

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__PUBLISHER_IMPL_HPP
