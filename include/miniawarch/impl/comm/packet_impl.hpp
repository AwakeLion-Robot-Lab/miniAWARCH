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

#ifndef IMPL__COMM__PACKET_IMPL_HPP
#define IMPL__COMM__PACKET_IMPL_HPP

// C++ standard library
#include <cstring>
#include <stdexcept>

// miniAWARCH library
#include "miniawarch/comm/packet.hpp"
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
     * @brief constructor: build a view onto a packet-buffer region
     * @param base pointer to a zero-initialized, 64-aligned region of at least
     *             region_size(slot_count, slot_size) bytes
     * @param slot_count pool slot count, must be a power of 2 and >= 2
     * @param slot_size fixed max payload size in bytes, must be > 0
     * @param initialize true = owner, false = joiner
     * @throw std::invalid_argument bad base/slot_count/slot_size
     * @throw std::runtime_error joiner attaches to an uninitialized or
     *        layout-mismatched region
     */
    inline PacketBuffer::PacketBuffer(
        void* base,
        std::uint32_t slot_count,
        std::uint32_t slot_size,
        bool initialize
    ):
        base_(static_cast<std::byte*>(base))
    {
        if (base_ == nullptr)
            throw std::invalid_argument("PacketBuffer: base must not be null");
        if (reinterpret_cast<std::uintptr_t>(base_) % 64 != 0)
            throw std::invalid_argument("PacketBuffer: base must be 64-aligned");
        if (slot_size == 0)
            throw std::invalid_argument("PacketBuffer: slot_size must be greater than 0");

        /* wire the control block through fixed offsets */
        auto* c_version = reinterpret_cast<std::uint32_t*>(base_ + version_offset);
        auto* c_slot_count = reinterpret_cast<std::uint32_t*>(base_ + slot_count_offset);
        auto* c_slot_size = reinterpret_cast<std::uint32_t*>(base_ + slot_size_offset);
        seq_ = reinterpret_cast<std::atomic<std::uint64_t>*>(base_ + seq_offset);
        head_ = reinterpret_cast<std::atomic<std::uint64_t>*>(base_ + head_offset);
        dropped_ = reinterpret_cast<std::atomic<std::uint64_t>*>(base_ + dropped_offset);
        desc_ = reinterpret_cast<Descriptor*>(base_ + desc_offset);
        slot_count_ = slot_count;
        slot_size_ = slot_size;

        if (initialize)
        {
            /* stamp the layout BEFORE the pool magic release store below, so
             * a joiner that acquires the pool magic also sees these fields */
            *c_version = version;
            *c_slot_count = slot_count;
            *c_slot_size = slot_size;
            pool_.emplace(base_ + pool_offset, slot_count, slot_size, true);
        }
        else
        {
            /* attach the pool first: its acquire-load of the magic orders
             * every owner write before it (control stamps included) */
            pool_.emplace(base_ + pool_offset, slot_count, slot_size, false);
            if (*c_version != version || *c_slot_count != slot_count || *c_slot_size != slot_size)
            {
                throw std::runtime_error("PacketBuffer: region layout mismatch");
            }
        }
    }

    /***
     * @brief begin building a packet: allocate a pool slot and return its
     *        writable payload (zero-copy write-in-place)
     * @param size payload size in bytes, must be in (0, slot_size]
     * @return pointer to at least `size` writable bytes, or nullptr when the
     *         pool is full or `size` is out of range (a counted drop)
     */
    inline std::byte* PacketBuffer::begin(std::size_t size) noexcept
    {
        if (size == 0 || size > slot_size_)
        {
            dropped_->fetch_add(1, std::memory_order_relaxed);
            return nullptr;
        }

        /* self-heal an abandoned begin: an uncommitted slot must not leak */
        if (pending_.slot != invalid_slot)
            pool_->release(pending_);

        pending_ = pool_->alloc();
        if (pending_.slot == invalid_slot)
        {
            dropped_->fetch_add(1, std::memory_order_relaxed);
            return nullptr;
        }
        return pool_->data(pending_);
    }

    /***
     * @brief publish the packet started by `begin`
     * @param size payload size actually committed, in bytes
     * @return true on success; false when there is no outstanding `begin` or
     *         `size` is out of range (the slot is released and counted)
     */
    inline bool PacketBuffer::commit(std::size_t size) noexcept
    {
        if (pending_.slot == invalid_slot)
            return false;
        if (size == 0 || size > slot_size_)
        {
            pool_->release(pending_);
            pending_ = Handle { invalid_slot, 0 };
            dropped_->fetch_add(1, std::memory_order_relaxed);
            return false;
        }

        /* publish the descriptor (single-slot seqlock, mask = 0); readers
         * that observe it are ordered to see the payload written after begin */
        utils::seqlock_write(
            seq_,
            pos_,
            /*mask=*/0,
            head_,
            /* payload store is intentionally racy-under-seqlock */
            [&](std::size_t) __attribute__((no_sanitize("thread"))) {
                desc_->slot = pending_.slot;
                desc_->generation = pending_.generation;
                desc_->size = size;
            }
        );
        ++pos_;

        /* the superseded packet pin gives way: readers still holding it keep
         * it alive through the refcount */
        pool_->release(prev_);
        prev_ = pending_;
        pending_ = Handle { invalid_slot, 0 };
        return true;
    }

    /***
     * @brief acquire the latest packet (zero-copy reader entry)
     * @param out_position [out] if non-null, set to the producer head at the
     *        moment the descriptor was read — the position actually consumed
     * @return a Borrow pinning the latest payload, or nullopt when nothing has
     *         been published yet or the descriptor is stale
     */
    inline std::optional<PacketBuffer::Borrow> PacketBuffer::acquire(std::uint64_t* out_position) noexcept
    {
        /* latest-wins: a fresh read position each call makes the batch read
         * skip straight to the newest published descriptor */
        std::atomic<std::uint64_t> local_rIdx { 0 };
        const auto desc = utils::seqlock_batch_read<Descriptor>(
            seq_,
            /*mask=*/0,
            head_,
            &local_rIdx,
            /* payload load is intentionally racy-under-seqlock */
            [&](std::size_t) __attribute__((no_sanitize("thread"))) {
                Descriptor d;
                std::memcpy(&d, desc_, sizeof(d));
                return d;
            },
            [](Descriptor&&) {}
        );
        if (!desc)
            return std::nullopt;

        /* local_rIdx ends at the head of the LAST descriptor read; callers
         * must advance on this, not on a head re-read, to not skip frames */
        if (out_position != nullptr)
            *out_position = local_rIdx.load(std::memory_order_relaxed);

        /* the generation check rejects a descriptor whose slot was recycled
         * since the packet was committed (latest-wins skip) */
        auto borrow = pool_->borrow(desc->slot, desc->generation, desc->size);
        if (!borrow)
            return std::nullopt;
        return borrow;
    }

    /***
     * @brief number of packets dropped because the pool was full
     * @return dropped-packet counter of the region control area
     */
    inline std::uint64_t PacketBuffer::dropped() const noexcept
    {
        return dropped_->load(std::memory_order_relaxed);
    }

    /***
     * @brief monotonic position of the last committed packet
     * @return the descriptor seqlock write index (0 = nothing published yet)
     */
    inline std::uint64_t PacketBuffer::position() const noexcept
    {
        return head_->load(std::memory_order_acquire);
    }

    /***
     * @brief max payload size of the region
     */
    inline std::uint32_t PacketBuffer::slot_size() const noexcept
    {
        return slot_size_;
    }

    /***
     * @brief pool slot count of the region
     */
    inline std::uint32_t PacketBuffer::slot_count() const noexcept
    {
        return slot_count_;
    }

    /***
     * @brief total bytes the region occupies
     * @param slot_count slot count (power of 2, >= 2)
     * @param slot_size fixed max payload size
     * @return region size for layout computations
     */
    inline constexpr std::size_t
    PacketBuffer::region_size(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        return control_size + utils::MemPool::total_size(slot_count, slot_size);
    }

    namespace layout {
        inline constexpr std::size_t
        seq_array_offset([[maybe_unused]] std::size_t capacity) noexcept
        {
            return header_size;
        }

        inline constexpr std::size_t data_region_offset(std::size_t capacity) noexcept
        {
            return header_size + capacity * 8;
        }

        inline constexpr std::size_t total_size(std::size_t capacity, std::size_t stride) noexcept
        {
            return data_region_offset(capacity) + capacity * stride;
        }

        inline constexpr std::size_t pool_header_offset() noexcept
        {
            return header_size;
        }

        inline constexpr bool is_pow2(std::size_t v) noexcept
        {
            return v >= 2 && (v & (v - 1)) == 0;
        }
    } // namespace layout

} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__PACKET_IMPL_HPP
