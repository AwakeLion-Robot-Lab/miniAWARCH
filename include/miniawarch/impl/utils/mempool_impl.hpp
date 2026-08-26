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

#ifndef IMPL__UTILS__MEMPOOL_IMPL_HPP
#define IMPL__UTILS__MEMPOOL_IMPL_HPP

// C++ standard library
#include <stdexcept>

// miniAWARCH library
#include "miniawarch/utils/mempool.hpp"

/***
 * @brief a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief miniawarch utilities
 */
namespace utils {
    /***
     * @brief validate inputs and return the FREE_RING state pointer
     * @param base pool base
     * @param slot_count slot count
     * @param initialize owner/joiner mode
     * @return base + pool_header_size
     * @throw std::invalid_argument bad base/slot_count
     * @throw std::runtime_error joiner attaches to an uninitialized or
     *        version-mismatched pool
     */
    inline std::byte* MemPool::ring_attach(void* base, std::uint32_t slot_count, bool initialize)
    {
        if (base == nullptr)
            throw std::invalid_argument("MemPool: base must not be null");
        if (!is_pow2(slot_count))
            throw std::invalid_argument("MemPool: slot_count must be a power of 2 and >= 2");

        auto* base_bytes = static_cast<std::byte*>(base);
        auto* header = reinterpret_cast<pool_header_t*>(base_bytes);

        if (!initialize)
        {
            /* a joiner must observe the owner's magic release store */
            if (header->magic.load(std::memory_order_acquire) != magic)
                throw std::runtime_error("MemPool: region not initialized by an owner");
            if (header->version != version)
                throw std::runtime_error("MemPool: region version mismatch");
        }

        return base_bytes + pool_header_size;
    }

    /***
     * @brief constructor: build a view onto a pool region
     * @param base pointer to a zero-initialized, 64-aligned region of at least
     *             total_size(slot_count, slot_size) bytes
     * @param slot_count slot count, must be a power of 2 and >= 2
     * @param slot_size fixed payload size in bytes, must be > 0
     * @param initialize true = owner, false = joiner
     * @throw std::invalid_argument bad base/slot_count/slot_size
     * @throw std::runtime_error joiner attaches to an uninitialized pool
     */
    inline MemPool::MemPool(
        void* base,
        std::uint32_t slot_count,
        std::uint32_t slot_size,
        bool initialize
    ):
        base_(static_cast<std::byte*>(base)),
        header_(reinterpret_cast<pool_header_t*>(base_)),
        ring_(ring_attach(base_, slot_count, initialize), slot_count, initialize),
        slot_count_(slot_count),
        slot_size_(slot_size)
    {
        /* the wire layout derives from sizeof(slot_t), so pin it down */
        static_assert(
            sizeof(slot_t) == 2 * sizeof(std::uint64_t),
            "MemPool: slot_t must stay two u64s on the wire"
        );

        if (slot_size == 0)
            throw std::invalid_argument("MemPool: slot_size must be greater than 0");

        slots_ = reinterpret_cast<slot_t*>(base_ + slots_offset(slot_count_));
        data_ = base_ + data_offset(slot_count_);

        if (initialize)
        {
            /* seed the FREE_RING with every slot index (capacity == slot_count) */
            for (std::uint32_t i = 0; i < slot_count_; ++i)
            {
                if (!ring_.push(static_cast<std::uint64_t>(i)))
                    throw std::runtime_error("MemPool: free ring too small for slot_count");
            }
            header_->version = version;
            /* publish the pool LAST: a joiner that observes the magic release
             * store sees a fully seeded free ring and a settled slot area */
            header_->magic.store(magic, std::memory_order_release);
        }
    }

    /***
     * @brief allocate a free slot (O(1), single consumer: the writer)
     * @return Handle with a fresh generation; slot == invalid_slot when the
     *         pool is full
     */
    inline MemPool::Handle MemPool::alloc() noexcept
    {
        std::uint64_t slot = 0;
        if (!ring_.pop(slot))
            return Handle { invalid_slot, 0 };

        slot_t& s = slots_[slot];
        /* generation guards ABA across re-allocations (starts at 1) */
        const std::uint64_t generation = s.generation.fetch_add(1, std::memory_order_relaxed) + 1;
        /* writer's own pin: release, so a borrower that sees it also sees
         * the generation bump and can reject a recycled payload */
        s.refcount.store(1, std::memory_order_release);
        return Handle { slot, generation };
    }

    /***
     * @brief release a handle (writer pin or reader borrow)
     * @param h handle to release
     */
    inline void MemPool::release(Handle h) noexcept
    {
        if (h.slot == invalid_slot)
            return;

        slot_t& s = slots_[h.slot];
        /* stale generation (slot re-alloc since the handle was taken): double-free
         * guard; a live pin keeps refcount >= 1, freezing the generation */
        if (s.generation.load(std::memory_order_acquire) != h.generation)
            return;

        /* the holder that drops the refcount to 0 returns the slot to the ring */
        if (s.refcount.fetch_sub(1, std::memory_order_acq_rel) == 1)
            ring_.push(h.slot);
    }

    /***
     * @brief payload pointer of a handle
     * @param h handle
     * @return pointer to the slot payload, or nullptr for an invalid handle
     */
    inline std::byte* MemPool::data(Handle h) noexcept
    {
        if (h.slot == invalid_slot)
            return nullptr;
        return data_ + static_cast<std::size_t>(h.slot) * slot_size_;
    }

    /***
     * @brief borrow a slot by its descriptor (zero-copy reader entry)
     * @param slot slot index from the descriptor
     * @param generation generation from the descriptor
     * @param size payload size from the descriptor
     * @return a valid Borrow pinning the slot, or an empty one when the
     *         descriptor is stale (slot reused, ABA) or already reclaimed
     */
    inline MemPool::Borrow
    MemPool::borrow(std::uint64_t slot, std::uint64_t generation, std::uint64_t size) noexcept
    {
        slot_t& s = slots_[slot];

        /* fast path: the generation has advanced since the descriptor was read */
        if (s.generation.load(std::memory_order_acquire) != generation)
            return Borrow {};

        /* pin: refcount++; free-ring slots (refcount 0) refuse the CAS so a
         * stale borrower's transient increment cannot ghost a slot */
        std::uint64_t expected = s.refcount.load(std::memory_order_relaxed);
        while (expected != 0
               && !s.refcount.compare_exchange_weak(
                   expected,
                   expected + 1,
                   std::memory_order_acquire,
                   std::memory_order_relaxed
               ))
            ;

        if (expected == 0)
            return Borrow {};

        /* refcount >= 1 blocks re-alloc, freezing the generation; the post-CAS
         * re-check only fires if the slot was recycled between the check and CAS */
        if (s.generation.load(std::memory_order_relaxed) != generation)
        {
            /* undo the pin; the two decrements sum to the two increments, so
             * whichever fetch_sub hits 0 returns the slot to the ring */
            if (s.refcount.fetch_sub(1, std::memory_order_acq_rel) == 1)
                ring_.push(slot);
            return Borrow {};
        }

        return Borrow { this, slot, generation, size };
    }

    /***
     * @brief total bytes the pool region occupies
     * @param slot_count slot count (power of 2, >= 2)
     * @param slot_size fixed payload size
     * @return region size for region layout computations
     */
    inline constexpr std::size_t
    MemPool::total_size(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        return data_offset(slot_count) + static_cast<std::size_t>(slot_count) * slot_size;
    }

    /***
     * @brief move assignment: transfers the pin, source becomes empty
     * @param other source borrow
     * @return reference to this
     */
    inline MemPool::Borrow& MemPool::Borrow::operator=(Borrow&& other) noexcept
    {
        if (this != &other)
        {
            release(); /* drop whatever this borrow currently pins */
            pool_ = other.pool_;
            slot_ = other.slot_;
            generation_ = other.generation_;
            size_ = other.size_;
            other.pool_ = nullptr;
            other.slot_ = invalid_slot;
            other.generation_ = 0;
            other.size_ = 0;
        }
        return *this;
    }

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__MEMPOOL_IMPL_HPP
