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
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>

// POSIX headers
#include <sched.h>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/mempool.hpp"

namespace miniawarch {
namespace utils {
    /***
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief architecture-specific pause hint for spin loops
         */
        inline void mempoolCpuPause() noexcept
        {
#if defined(__aarch64__) || defined(__arm__)
            __asm__ __volatile__("yield" ::: "memory");
#elif defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#endif
        }

        /***
         * @brief cast a raw slot byte slice to a typed pointer after checking bounds and alignment
         * @tparam T trivially copyable target type (`alignof(T) <= 64`)
         * @tparam BytePtr `std::byte*` or `const std::byte*`
         * @param ptr byte pointer to payload slice
         * @param avail_bytes valid byte count starting at `ptr`
         * @return laundered typed pointer, or `nullptr` on null, misalignment, or insufficient size
         */
        template<typename T, typename BytePtr>
        inline auto* castSlotPayload(BytePtr ptr, std::size_t avail_bytes) noexcept
        {
            static_assert(
                std::is_trivially_copyable_v<T>,
                "MemPool handle as<T>() requires a trivially copyable type"
            );
            static_assert(
                alignof(T) <= MemPool::kCacheLineSize,
                "MemPool handle as<T>() requires alignof(T) <= 64"
            );
            using TargetT = std::conditional_t<std::is_const_v<std::remove_pointer_t<BytePtr>>,
                                               const T,
                                               T>;
            if (ptr == nullptr || sizeof(T) > avail_bytes || !isAligned(ptr, alignof(T)))
            {
                return static_cast<TargetT*>(nullptr);
            }
            return std::launder(reinterpret_cast<TargetT*>(ptr));
        }
    } // namespace details

    inline MemPool::WriteHandle::WriteHandle(
        MemPool* pool,
        std::uint64_t slot,
        std::uint64_t generation
    ) noexcept:
        pool_(pool),
        slot_(slot),
        generation_(generation)
    {}

    inline MemPool::WriteHandle::~WriteHandle()
    {
        reset();
    }

    inline MemPool::WriteHandle::WriteHandle(WriteHandle&& other) noexcept:
        pool_(std::exchange(other.pool_, nullptr)),
        slot_(std::exchange(other.slot_, kInvalidSlot)),
        generation_(std::exchange(other.generation_, 0))
    {}

    inline MemPool::WriteHandle& MemPool::WriteHandle::operator=(WriteHandle&& other) noexcept
    {
        if (this != &other)
        {
            reset();
            pool_ = std::exchange(other.pool_, nullptr);
            slot_ = std::exchange(other.slot_, kInvalidSlot);
            generation_ = std::exchange(other.generation_, 0);
        }
        return *this;
    }

    inline MemPool::WriteHandle::operator bool() const noexcept
    {
        return pool_ != nullptr && slot_ != kInvalidSlot;
    }

    inline void MemPool::WriteHandle::reset() noexcept
    {
        if (pool_ != nullptr && slot_ != kInvalidSlot)
        {
            pool_->releaseSlot(slot_, generation_);
        }
        pool_ = nullptr;
        slot_ = kInvalidSlot;
        generation_ = 0;
    }

    inline std::byte* MemPool::WriteHandle::data() noexcept
    {
        return *this ? pool_->slotDataPtr(slot_) : nullptr;
    }

    inline const std::byte* MemPool::WriteHandle::data() const noexcept
    {
        return *this ? pool_->slotDataPtr(slot_) : nullptr;
    }

    template<typename T>
    inline T* MemPool::WriteHandle::as() noexcept
    {
        return details::castSlotPayload<T>(data(), capacity());
    }

    template<typename T>
    inline const T* MemPool::WriteHandle::as() const noexcept
    {
        return details::castSlotPayload<T>(data(), capacity());
    }

    inline std::size_t MemPool::WriteHandle::capacity() const noexcept
    {
        return *this ? static_cast<std::size_t>(pool_->slot_size_) : 0;
    }

    inline std::uint64_t MemPool::WriteHandle::slot() const noexcept
    {
        return slot_;
    }

    inline std::uint64_t MemPool::WriteHandle::generation() const noexcept
    {
        return generation_;
    }

    inline bool MemPool::WriteHandle::belongsTo(const MemPool* pool) const noexcept
    {
        return *this && pool_ == pool;
    }

    inline MemPool::ReadHandle::ReadHandle(
        MemPool* pool,
        std::uint64_t slot,
        std::uint64_t generation,
        std::uint32_t size,
        std::uint32_t offset
    ) noexcept:
        pool_(pool),
        slot_(slot),
        generation_(generation),
        offset_(offset),
        size_(size)
    {}

    inline MemPool::ReadHandle::~ReadHandle()
    {
        reset();
    }

    inline MemPool::ReadHandle::ReadHandle(ReadHandle&& other) noexcept:
        pool_(std::exchange(other.pool_, nullptr)),
        slot_(std::exchange(other.slot_, kInvalidSlot)),
        generation_(std::exchange(other.generation_, 0)),
        offset_(std::exchange(other.offset_, 0)),
        size_(std::exchange(other.size_, 0))
    {}

    inline MemPool::ReadHandle& MemPool::ReadHandle::operator=(ReadHandle&& other) noexcept
    {
        if (this != &other)
        {
            reset();
            pool_ = std::exchange(other.pool_, nullptr);
            slot_ = std::exchange(other.slot_, kInvalidSlot);
            generation_ = std::exchange(other.generation_, 0);
            offset_ = std::exchange(other.offset_, 0);
            size_ = std::exchange(other.size_, 0);
        }
        return *this;
    }

    inline MemPool::ReadHandle::operator bool() const noexcept
    {
        return pool_ != nullptr && slot_ != kInvalidSlot;
    }

    inline void MemPool::ReadHandle::reset() noexcept
    {
        if (pool_ != nullptr && slot_ != kInvalidSlot)
        {
            pool_->releaseSlot(slot_, generation_);
        }
        pool_ = nullptr;
        slot_ = kInvalidSlot;
        generation_ = 0;
        offset_ = 0;
        size_ = 0;
    }

    inline const std::byte* MemPool::ReadHandle::data() const noexcept
    {
        return *this ? (pool_->slotDataPtr(slot_) + offset_) : nullptr;
    }

    template<typename T>
    inline const T* MemPool::ReadHandle::as() const noexcept
    {
        return details::castSlotPayload<T>(data(), size());
    }

    inline std::size_t MemPool::ReadHandle::size() const noexcept
    {
        return static_cast<std::size_t>(size_);
    }

    inline std::size_t MemPool::ReadHandle::offset() const noexcept
    {
        return static_cast<std::size_t>(offset_);
    }

    inline std::uint64_t MemPool::ReadHandle::slot() const noexcept
    {
        return slot_;
    }

    inline std::uint64_t MemPool::ReadHandle::generation() const noexcept
    {
        return generation_;
    }

    inline MemPool::MemPool(
        void* base,
        std::size_t region_size,
        std::uint32_t slot_count,
        std::uint32_t slot_size,
        bool initialize
    )
    {
        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free,
            "MemPool requires lock-free std::atomic<std::uint64_t>"
        );
        static_assert(
            sizeof(pool_header_t) == kCacheLineSize && alignof(pool_header_t) == kCacheLineSize,
            "PoolHeader must occupy exactly one 64-byte cache line"
        );
        static_assert(
            sizeof(free_ring_header_t) == 2 * kCacheLineSize
                && alignof(free_ring_header_t) == kCacheLineSize,
            "FreeSlotRing cursors must occupy two 64-byte cache lines"
        );
        static_assert(
            sizeof(free_ring_cell_t) == 16 && alignof(free_ring_cell_t) == 8,
            "FreeSlotRing cell must stay 16 bytes"
        );
        static_assert(
            sizeof(slot_meta_t) == kCacheLineSize && alignof(slot_meta_t) == kCacheLineSize,
            "SlotMetaTable entry must occupy one 64-byte cache line"
        );
        static_assert(
            sizeof(ReadHandle) == 32,
            "MemPool::ReadHandle must stay 32 bytes"
        );

        if (base == nullptr)
        {
            throw std::invalid_argument("MemPool: base must not be null");
        }
        if (!isAligned(base, kCacheLineSize))
        {
            throw std::invalid_argument("MemPool: base must be 64-byte aligned");
        }
        if (!isPow2Capacity(slot_count))
        {
            throw std::invalid_argument("MemPool: slot_count must be a power of 2 and >= 2");
        }
        if (slot_size == 0)
        {
            throw std::invalid_argument("MemPool: slot_size must be greater than 0");
        }

        const std::uint32_t stride = alignedSlotStride(slot_size);
        const std::size_t required_bytes = totalSize(slot_count, slot_size);
        if (stride == 0 || required_bytes == 0)
        {
            throw std::invalid_argument("MemPool: region size calculation overflow");
        }
        if (region_size < required_bytes)
        {
            throw std::invalid_argument("MemPool: region_size smaller than required layout");
        }

        base_ = static_cast<std::byte*>(base);
        slot_count_ = slot_count;
        ring_mask_ = static_cast<std::uint64_t>(slot_count) - 1ULL;
        slot_size_ = slot_size;
        slot_stride_ = stride;

        const std::size_t meta_off = slotMetaOffset(slot_count);
        const std::size_t data_off = slotDataOffset(slot_count);
        slot_data_ = base_ + data_off;

        if (initialize)
        {
            std::memset(base_, 0, data_off);

            /* placement-new starts C++20 object lifetimes for all atomic control structs */
            header_ = ::new (base_) pool_header_t {};
            ring_header_ = ::new (base_ + kFreeRingHeaderOffset) free_ring_header_t {};
            ring_cells_ = reinterpret_cast<free_ring_cell_t*>(base_ + kFreeRingCellsOffset);
            slot_meta_ = reinterpret_cast<slot_meta_t*>(base_ + meta_off);

            ring_header_->enqueue_pos.store(0, std::memory_order_relaxed);
            ring_header_->dequeue_pos.store(0, std::memory_order_relaxed);
            for (std::uint32_t i = 0; i < slot_count_; ++i)
            {
                auto* cell = ::new (base_ + kFreeRingCellsOffset
                                    + static_cast<std::size_t>(i) * sizeof(free_ring_cell_t))
                    free_ring_cell_t {};
                cell->sequence.store(i, std::memory_order_relaxed);
                cell->slot = 0;

                auto* meta =
                    ::new (base_ + meta_off + static_cast<std::size_t>(i) * sizeof(slot_meta_t))
                        slot_meta_t {};
                meta->state.store(0, std::memory_order_relaxed);
            }

            for (std::uint32_t i = 0; i < slot_count_; ++i)
            {
                enqueueFreeSlot(static_cast<std::uint64_t>(i));
            }

            header_->version = kVersion;
            header_->slot_count = slot_count_;
            header_->slot_size = slot_size_;
            header_->slot_stride = slot_stride_;
            header_->total_bytes = static_cast<std::uint64_t>(required_bytes);
            /* release store on magic publishes all initialized header, ring, and table bytes */
            header_->magic.store(kMagic, std::memory_order_release);
        }
        else
        {
            header_ = std::launder(reinterpret_cast<pool_header_t*>(base_));
            ring_header_ =
                std::launder(reinterpret_cast<free_ring_header_t*>(base_ + kFreeRingHeaderOffset));
            ring_cells_ =
                std::launder(reinterpret_cast<free_ring_cell_t*>(base_ + kFreeRingCellsOffset));
            slot_meta_ = std::launder(reinterpret_cast<slot_meta_t*>(base_ + meta_off));

            /* acquire load on magic pairs with owner's release store */
            if (header_->magic.load(std::memory_order_acquire) != kMagic)
            {
                throw std::runtime_error("MemPool: region not initialized by an owner");
            }
            if (header_->version != kVersion || header_->slot_count != slot_count_
                || header_->slot_size != slot_size_ || header_->slot_stride != slot_stride_
                || header_->total_bytes != static_cast<std::uint64_t>(required_bytes))
            {
                throw std::runtime_error("MemPool: region layout metadata mismatch");
            }
        }
    }

    inline std::optional<MemPool::WriteHandle> MemPool::tryAlloc() noexcept
    {
        std::uint64_t slot = 0;
        if (!dequeueFreeSlot(slot))
        {
            return std::nullopt;
        }

        auto& state_atom = slot_meta_[slot].state;
        const std::uint64_t prev_state = state_atom.load(std::memory_order_relaxed);
        const std::uint64_t next_gen = nextGeneration(unpackGeneration(prev_state));
        /* release store exposes bumped generation and refcount=1 to subsequent reader acquires */
        state_atom.store(packState(next_gen, 1), std::memory_order_release);
        return WriteHandle(this, slot, next_gen);
    }

    inline std::optional<MemPool::ReadHandle> MemPool::tryAcquire(
        std::uint64_t slot,
        std::uint64_t generation,
        std::size_t size,
        std::size_t offset
    ) noexcept
    {
        const std::size_t slot_cap = static_cast<std::size_t>(slot_size_);
        if (slot >= slot_count_ || generation == 0 || generation > kGenerationMask || size == 0
            || offset > slot_cap || size > slot_cap - offset)
        {
            return std::nullopt;
        }

        auto& state_atom = slot_meta_[slot].state;
        std::uint64_t cur = state_atom.load(std::memory_order_acquire);
        for (;;)
        {
            if (unpackGeneration(cur) != generation)
            {
                return std::nullopt;
            }
            const std::uint32_t ref = unpackRefCount(cur);
            if (ref == 0 || ref >= kMaxRefCount)
            {
                return std::nullopt;
            }

            const std::uint64_t desired =
                packState(generation, static_cast<std::uint16_t>(ref + 1));
            /* single 64-bit acquire CAS verifies generation and pins refcount atomically */
            if (state_atom.compare_exchange_weak(
                    cur,
                    desired,
                    std::memory_order_acquire,
                    std::memory_order_relaxed
                ))
            {
                return ReadHandle(
                    this,
                    slot,
                    generation,
                    static_cast<std::uint32_t>(size),
                    static_cast<std::uint32_t>(offset)
                );
            }
        }
    }

    inline std::uint32_t MemPool::slotCount() const noexcept
    {
        return slot_count_;
    }

    inline std::uint32_t MemPool::slotSize() const noexcept
    {
        return slot_size_;
    }

    inline std::uint32_t MemPool::slotStride() const noexcept
    {
        return slot_stride_;
    }

    inline constexpr std::uint32_t MemPool::alignedSlotStride(std::uint32_t slot_size) noexcept
    {
        if (slot_size == 0)
        {
            return 0;
        }
        const std::size_t aligned = alignUp(static_cast<std::size_t>(slot_size), kCacheLineSize);
        if (aligned == 0 || aligned > std::numeric_limits<std::uint32_t>::max())
        {
            return 0;
        }
        return static_cast<std::uint32_t>(aligned);
    }

    inline constexpr std::size_t
    MemPool::totalSize(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        if (!isPow2Capacity(slot_count) || slot_size == 0)
        {
            return 0;
        }
        const std::uint32_t stride = alignedSlotStride(slot_size);
        const std::size_t data_off = slotDataOffset(slot_count);
        if (stride == 0 || data_off == 0)
        {
            return 0;
        }

        const std::size_t count = static_cast<std::size_t>(slot_count);
        const std::size_t stride_sz = static_cast<std::size_t>(stride);
        if (count > (std::numeric_limits<std::size_t>::max() - data_off) / stride_sz)
        {
            return 0;
        }
        return data_off + count * stride_sz;
    }

    inline constexpr std::uint64_t
    MemPool::packState(std::uint64_t generation, std::uint16_t refcount) noexcept
    {
        return ((generation & kGenerationMask) << kRefCountBits)
            | static_cast<std::uint64_t>(refcount);
    }

    inline constexpr std::uint64_t MemPool::unpackGeneration(std::uint64_t state) noexcept
    {
        return state >> kRefCountBits;
    }

    inline constexpr std::uint32_t MemPool::unpackRefCount(std::uint64_t state) noexcept
    {
        return static_cast<std::uint32_t>(state & kRefCountMask);
    }

    inline constexpr std::uint64_t MemPool::nextGeneration(std::uint64_t generation) noexcept
    {
        const std::uint64_t next = (generation + 1ULL) & kGenerationMask;
        return next == 0ULL ? 1ULL : next;
    }

    inline constexpr std::size_t MemPool::slotMetaOffset(std::uint32_t slot_count) noexcept
    {
        const std::size_t count = static_cast<std::size_t>(slot_count);
        if (count > (std::numeric_limits<std::size_t>::max() - kFreeRingCellsOffset)
                / sizeof(free_ring_cell_t))
        {
            return 0;
        }
        return alignUp(kFreeRingCellsOffset + count * sizeof(free_ring_cell_t), kCacheLineSize);
    }

    inline constexpr std::size_t MemPool::slotDataOffset(std::uint32_t slot_count) noexcept
    {
        const std::size_t meta_off = slotMetaOffset(slot_count);
        const std::size_t count = static_cast<std::size_t>(slot_count);
        if (meta_off == 0
            || count > (std::numeric_limits<std::size_t>::max() - meta_off) / sizeof(slot_meta_t))
        {
            return 0;
        }
        return meta_off + count * sizeof(slot_meta_t);
    }

    inline void MemPool::enqueueFreeSlot(std::uint64_t slot) noexcept
    {
        std::uint64_t pos = ring_header_->enqueue_pos.load(std::memory_order_relaxed);
        free_ring_cell_t* cell = nullptr;
        unsigned int spins = 0;
        for (;;)
        {
            cell = ring_cells_ + static_cast<std::size_t>(pos & ring_mask_);
            /* acquire pairs with the prior consumer's release store marking cell free */
            const std::uint64_t seq = cell->sequence.load(std::memory_order_acquire);
            const auto diff = static_cast<std::int64_t>(seq - pos);

            if (diff == 0)
            {
                if (ring_header_->enqueue_pos.compare_exchange_weak(
                        pos,
                        pos + 1ULL,
                        std::memory_order_relaxed,
                        std::memory_order_relaxed
                    ))
                {
                    break;
                }
            }
            else if (diff < 0)
            {
                /* total free slots never exceed capacity; yield for in-flight dequeue */
                if (++spins <= 64U)
                {
                    details::mempoolCpuPause();
                }
                else
                {
                    ::sched_yield();
                }
                pos = ring_header_->enqueue_pos.load(std::memory_order_relaxed);
            }
            else
            {
                pos = ring_header_->enqueue_pos.load(std::memory_order_relaxed);
            }
        }

        cell->slot = slot;
        /* release publishes slot index to the next consumer's acquire load */
        cell->sequence.store(pos + 1ULL, std::memory_order_release);
    }

    inline bool MemPool::dequeueFreeSlot(std::uint64_t& slot) noexcept
    {
        std::uint64_t pos = ring_header_->dequeue_pos.load(std::memory_order_relaxed);
        free_ring_cell_t* cell = nullptr;
        for (;;)
        {
            cell = ring_cells_ + static_cast<std::size_t>(pos & ring_mask_);
            /* acquire pairs with the releaser's release store publishing cell->slot */
            const std::uint64_t seq = cell->sequence.load(std::memory_order_acquire);
            const auto diff = static_cast<std::int64_t>(seq - (pos + 1ULL));

            if (diff == 0)
            {
                if (ring_header_->dequeue_pos.compare_exchange_weak(
                        pos,
                        pos + 1ULL,
                        std::memory_order_relaxed,
                        std::memory_order_relaxed
                    ))
                {
                    break;
                }
            }
            else if (diff < 0)
            {
                return false;
            }
            else
            {
                pos = ring_header_->dequeue_pos.load(std::memory_order_relaxed);
            }
        }

        slot = cell->slot;
        /* release marks cell reusable for the next ring lap */
        cell->sequence.store(pos + ring_mask_ + 1ULL, std::memory_order_release);
        return true;
    }

    inline void MemPool::releaseSlot(std::uint64_t slot, std::uint64_t generation) noexcept
    {
        if (slot >= slot_count_ || generation == 0)
        {
            return;
        }

        auto& state_atom = slot_meta_[slot].state;
        std::uint64_t cur = state_atom.load(std::memory_order_relaxed);
        for (;;)
        {
            if (unpackGeneration(cur) != generation)
            {
                return;
            }
            const std::uint32_t ref = unpackRefCount(cur);
            if (ref == 0)
            {
                return;
            }

            const std::uint64_t desired =
                packState(generation, static_cast<std::uint16_t>(ref - 1));
            /* acq_rel orders all payload reads before the slot returns to FreeSlotRing */
            if (state_atom.compare_exchange_weak(
                    cur,
                    desired,
                    std::memory_order_acq_rel,
                    std::memory_order_relaxed
                ))
            {
                if (ref == 1)
                {
                    enqueueFreeSlot(slot);
                }
                return;
            }
        }
    }

    inline std::byte* MemPool::slotDataPtr(std::uint64_t slot) noexcept
    {
        return slot_data_ + static_cast<std::size_t>(slot) * static_cast<std::size_t>(slot_stride_);
    }

    inline const std::byte* MemPool::slotDataPtr(std::uint64_t slot) const noexcept
    {
        return slot_data_ + static_cast<std::size_t>(slot) * static_cast<std::size_t>(slot_stride_);
    }

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__MEMPOOL_IMPL_HPP
