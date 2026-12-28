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
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <type_traits>
#include <utility>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/mempool.hpp"

namespace mar {
namespace utils {
    /***
     * @brief internal implementation details
     */
    namespace details {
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
            using TargetT =
                std::conditional_t<std::is_const_v<std::remove_pointer_t<BytePtr>>, const T, T>;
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
            pool_->releaseWriteSlot(slot_, generation_);
        }
        pool_ = nullptr;
        slot_ = kInvalidSlot;
        generation_ = 0;
    }

    inline std::byte* MemPool::WriteHandle::getData() noexcept
    {
        return *this ? pool_->slotDataPtr(slot_) : nullptr;
    }

    inline const std::byte* MemPool::WriteHandle::getData() const noexcept
    {
        return *this ? pool_->slotDataPtr(slot_) : nullptr;
    }

    template<typename T>
    inline T* MemPool::WriteHandle::as() noexcept
    {
        return details::castSlotPayload<T>(getData(), getCapacity());
    }

    template<typename T>
    inline const T* MemPool::WriteHandle::as() const noexcept
    {
        return details::castSlotPayload<T>(getData(), getCapacity());
    }

    inline std::size_t MemPool::WriteHandle::getCapacity() const noexcept
    {
        return *this ? static_cast<std::size_t>(pool_->slot_size_) : 0;
    }

    inline std::uint64_t MemPool::WriteHandle::getSlot() const noexcept
    {
        return slot_;
    }

    inline std::uint64_t MemPool::WriteHandle::getGeneration() const noexcept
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
        MemPool* pool = std::exchange(pool_, nullptr);
        const std::uint64_t slot = std::exchange(slot_, kInvalidSlot);
        const std::uint64_t generation = std::exchange(generation_, 0);
        offset_ = 0;
        size_ = 0;
        if (pool != nullptr && slot != kInvalidSlot)
        {
            pool->releaseReadSlot(slot, generation);
        }
    }

    inline const std::byte* MemPool::ReadHandle::getData() const noexcept
    {
        return *this ? (pool_->slotDataPtr(slot_) + offset_) : nullptr;
    }

    template<typename T>
    inline const T* MemPool::ReadHandle::as() const noexcept
    {
        return details::castSlotPayload<T>(getData(), getSize());
    }

    inline std::size_t MemPool::ReadHandle::getSize() const noexcept
    {
        return static_cast<std::size_t>(size_);
    }

    inline std::size_t MemPool::ReadHandle::getOffset() const noexcept
    {
        return static_cast<std::size_t>(offset_);
    }

    inline std::uint64_t MemPool::ReadHandle::getSlot() const noexcept
    {
        return slot_;
    }

    inline std::uint64_t MemPool::ReadHandle::getGeneration() const noexcept
    {
        return generation_;
    }

    inline std::uint32_t MemPool::ReadHandle::getPoolSlotCount() const noexcept
    {
        return *this ? pool_->slot_count_ : 0U;
    }

    inline MemPool::MemPool(
        void* base,
        std::size_t region_size,
        std::uint32_t slot_count,
        std::uint32_t slot_size,
        bool initialize,
        std::uint32_t sub_owner_id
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
            sizeof(free_alloc_ring_t) == kCacheLineSize
                && alignof(free_alloc_ring_t) == kCacheLineSize,
            "FreeAllocRing must occupy exactly one 64-byte cache line"
        );
        static_assert(
            sizeof(slot_meta_t) == kCacheLineSize && alignof(slot_meta_t) == kCacheLineSize,
            "SlotMetaTable entry must occupy one 64-byte cache line"
        );
        static_assert(sizeof(ReadHandle) == 32, "MemPool::ReadHandle must stay 32 bytes");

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
        if (sub_owner_id != kInvalidOwnerID && sub_owner_id >= kMaxReaderOwners)
        {
            throw std::invalid_argument("MemPool: sub_owner_id out of range");
        }

        const std::uint32_t stride = getAlignedSlotStride(slot_size);
        const std::size_t required_bytes = getTotalSize(slot_count, slot_size);
        if (stride == 0 || required_bytes == 0)
        {
            throw std::invalid_argument("MemPool: region size calculation overflow");
        }
        if (region_size < required_bytes)
        {
            throw std::invalid_argument("MemPool: region_size smaller than required layout");
        }

        auto* base_ = static_cast<std::byte*>(base);
        slot_count_ = slot_count;
        ring_mask_ = static_cast<std::uint64_t>(slot_count) - 1ULL;
        slot_size_ = slot_size;
        slot_stride_ = stride;

        const std::size_t data_off = slotDataOffset(slot_count);
        slot_data_ = base_ + data_off;
        local_handles_ = std::make_unique<std::atomic<std::uint64_t>[]>(slot_count_);

        if (initialize)
        {
            std::memset(base_, 0, data_off);

            header_ = ::new (base_) pool_header_t {};
            free_alloc_ring_ = ::new (base_ + kFreeAllocRingOffset) free_alloc_ring_t {};
            slot_meta_ = reinterpret_cast<slot_meta_t*>(base_ + kSlotMetaOffset);

            free_alloc_ring_->idx.store(0, std::memory_order_relaxed);
            for (std::uint32_t i = 0; i < slot_count_; ++i)
            {
                auto* meta = ::new (
                    base_ + kSlotMetaOffset + static_cast<std::size_t>(i) * sizeof(slot_meta_t)
                ) slot_meta_t {};
                meta->generation.store(0, std::memory_order_relaxed);
                meta->owners.store(0, std::memory_order_relaxed);
            }

            header_->total_bytes = static_cast<std::uint64_t>(required_bytes);
            header_->owner_mask.store(0, std::memory_order_relaxed);
            header_->slot_count = slot_count_;
            header_->slot_size = slot_size_;
            header_->slot_stride = slot_stride_;
            /* release store on magic publishes all initialized header and slot metadata bytes */
            header_->magic.store(kMagic, std::memory_order_release);
        }
        else
        {
            header_ = std::launder(reinterpret_cast<pool_header_t*>(base_));
            free_alloc_ring_ = std::launder(
                reinterpret_cast<free_alloc_ring_t*>(base_ + kFreeAllocRingOffset)
            );
            slot_meta_ = std::launder(reinterpret_cast<slot_meta_t*>(base_ + kSlotMetaOffset));

            if (header_->magic.load(std::memory_order_acquire) != kMagic)
            {
                throw std::runtime_error("MemPool: region not initialized by an owner");
            }
            if (header_->slot_count != slot_count_ || header_->slot_size != slot_size_
                || header_->slot_stride != slot_stride_
                || header_->total_bytes != static_cast<std::uint64_t>(required_bytes))
            {
                throw std::runtime_error("MemPool: region layout metadata mismatch");
            }
        }

        auto_allocated_sub_en_ = sub_owner_id == kInvalidOwnerID;
        if (auto_allocated_sub_en_ && !initialize)
        {
            sub_owner_id = autoAllocSubID();
            if (sub_owner_id == kInvalidOwnerID)
            {
                throw std::runtime_error("MemPool: reader owner capacity exhausted");
            }
        }
        sub_owner_id_.store(sub_owner_id, std::memory_order_relaxed);
    }

    inline MemPool::~MemPool()
    {
        if (auto_allocated_sub_en_)
        {
            const std::uint32_t id = sub_owner_id_.load(std::memory_order_relaxed);
            if (id < kMaxReaderOwners)
            {
                header_->owner_mask.fetch_and(~(1ULL << id), std::memory_order_release);
            }
        }
    }

    inline void MemPool::setLifetimeHooks(
        void* ctx,
        LifetimeHookFn acquire_fn,
        LifetimeHookFn release_fn
    ) noexcept
    {
        lifetime_ctx_ = ctx;
        acquire_hook_ = acquire_fn;
        release_hook_ = release_fn;
    }

    inline MemPool::ClearOwnerResult MemPool::clearOwner(std::uint32_t owner_id) noexcept
    {
        ClearOwnerResult result {};
        if (owner_id >= kMaxReaderOwners)
        {
            return result;
        }

        const std::uint64_t bit = ownerBit(owner_id);
        for (std::uint32_t s = 0; s < slot_count_; ++s)
        {
            auto& owners_atom = slot_meta_[s].owners;
            if ((owners_atom.load(std::memory_order_acquire) & bit) == 0ULL)
            {
                continue;
            }
            const std::uint64_t prev = owners_atom.fetch_and(~bit, std::memory_order_acq_rel);
            if ((prev & bit) != 0ULL)
            {
                ++result.cleared_pins;
                if ((prev & ~bit) == 0ULL)
                {
                    ++result.freed_slots;
                }
            }
        }
        return result;
    }

    inline std::optional<MemPool::WriteHandle> MemPool::tryAlloc() noexcept
    {
        const std::uint64_t start = free_alloc_ring_->idx.load(std::memory_order_relaxed);
        for (std::uint32_t step = 0; step < slot_count_; ++step)
        {
            if (auto handle = tryAllocSlot((start + step) & ring_mask_))
            {
                return handle;
            }
        }
        return std::nullopt;
    }

    inline std::optional<MemPool::WriteHandle> MemPool::tryAllocSlot(std::uint64_t slot) noexcept
    {
        if (slot >= slot_count_) // GCOVR_EXCL_BR_LINE
        {
            return std::nullopt; // GCOVR_EXCL_LINE
        }
        auto& meta = slot_meta_[slot];
        std::uint64_t expected = 0;
        if (meta.owners.load(std::memory_order_relaxed) != 0
            || !meta.owners
                    .compare_exchange_strong(expected, kAllocatingBit, std::memory_order_acquire))
        {
            return std::nullopt;
        }
        const auto generation = nextGeneration(meta.generation.load(std::memory_order_relaxed));
        meta.generation.store(generation, std::memory_order_relaxed);
        meta.owners.store(kWriterOwnerBit, std::memory_order_release);
        free_alloc_ring_->idx.store((slot + 1U) & ring_mask_, std::memory_order_relaxed);
        return WriteHandle(this, slot, generation);
    }

    inline bool MemPool::isSlotInUse(std::uint64_t slot, std::uint64_t generation) const noexcept
    {
        if (slot >= slot_count_) // GCOVR_EXCL_BR_LINE
        {
            return false; // GCOVR_EXCL_LINE
        }
        const auto& meta = slot_meta_[slot];
        const auto owners = meta.owners.load(std::memory_order_acquire);
        return owners != 0 && owners != kAllocatingBit
            && meta.generation.load(std::memory_order_acquire) == generation;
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

        const std::uint32_t owner_id = ensureSubOwnerID();
        if (owner_id >= kMaxReaderOwners)
        {
            return std::nullopt;
        }
        auto& pin = local_handles_[slot];
        const std::uint64_t tag = generation << kLocalCountBits;
        std::uint64_t state = pin.load(std::memory_order_acquire);
        if (state != 0)
        {
            const auto count = state & kMaxRefCount;
            if (count == 0 || count == kMaxRefCount || (state >> kLocalCountBits) != generation
                || !pin.compare_exchange_strong(state, state + 1, std::memory_order_acq_rel))
            {
                return std::nullopt;
            }
        }
        else
        {
            if (!pin.compare_exchange_strong(state, tag, std::memory_order_acq_rel))
            {
                return std::nullopt;
            }
            auto& meta = slot_meta_[slot];
            const auto bit = ownerBit(owner_id);
            std::uint64_t owners = meta.owners.load(std::memory_order_acquire);
            for (std::uint32_t attempt = 0;; ++attempt)
            {
                if (attempt == kMaxReaderOwners || owners == 0 || (owners & kAllocatingBit) != 0
                    || meta.generation.load(std::memory_order_acquire) != generation)
                {
                    pin.store(0, std::memory_order_release);
                    return std::nullopt;
                }
                if (meta.owners
                        .compare_exchange_strong(owners, owners | bit, std::memory_order_acq_rel))
                {
                    break;
                }
            }
            // A recycled slot can have the same owner mask as the preceding generation.
            if (meta.generation.load(std::memory_order_acquire) != generation)
            {
                meta.owners.fetch_and(~bit, std::memory_order_acq_rel);
                pin.store(0, std::memory_order_release);
                return std::nullopt;
            }
            pin.store(tag | 1U, std::memory_order_release);
        }
        if (acquire_hook_ != nullptr)
        {
            acquire_hook_(lifetime_ctx_);
        }
        return ReadHandle(
            this,
            slot,
            generation,
            static_cast<std::uint32_t>(size),
            static_cast<std::uint32_t>(offset)
        );
    }

    inline std::uint32_t MemPool::getSlotCount() const noexcept
    {
        return slot_count_;
    }

    inline std::uint32_t MemPool::getSlotSize() const noexcept
    {
        return slot_size_;
    }

    inline std::uint32_t MemPool::getSlotStride() const noexcept
    {
        return slot_stride_;
    }

    inline constexpr std::uint32_t MemPool::getAlignedSlotStride(std::uint32_t slot_size) noexcept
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
    MemPool::getTotalSize(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        if (!isPow2Capacity(slot_count) || slot_size == 0)
        {
            return 0;
        }
        const std::uint32_t stride = getAlignedSlotStride(slot_size);
        const std::size_t data_off = slotDataOffset(slot_count);
        if (stride == 0 || data_off == 0)
        {
            return 0;
        }

        const std::size_t count = static_cast<std::size_t>(slot_count);
        const std::size_t stride_sz = static_cast<std::size_t>(stride);
        if (count > (std::numeric_limits<std::size_t>::max() - data_off) / stride_sz) // GCOVR_EXCL_BR_LINE
        {
            return 0; // GCOVR_EXCL_LINE
        }
        return data_off + count * stride_sz;
    }

    inline constexpr std::uint64_t MemPool::ownerBit(std::uint32_t owner_id) noexcept
    {
        return 1ULL << (owner_id + 1U);
    }

    inline constexpr std::uint64_t MemPool::nextGeneration(std::uint64_t generation) noexcept
    {
        const std::uint64_t next = (generation + 1ULL) & kGenerationMask;
        return next == 0ULL ? 1ULL : next;
    }

    inline constexpr std::size_t MemPool::slotDataOffset(std::uint32_t slot_count) noexcept
    {
        const std::size_t count = static_cast<std::size_t>(slot_count);
        // GCOVR_EXCL_START
        if (count
            > (std::numeric_limits<std::size_t>::max() - kSlotMetaOffset) / sizeof(slot_meta_t))
        {
            return 0;
        }
        // GCOVR_EXCL_STOP
        return kSlotMetaOffset + count * sizeof(slot_meta_t);
    }

    inline std::uint32_t MemPool::autoAllocSubID() noexcept
    {
        std::uint64_t mask = header_->owner_mask.load(std::memory_order_acquire);
        for (std::uint32_t attempt = 0; attempt < kMaxReaderOwners; ++attempt)
        {
            const auto free_id = static_cast<std::uint32_t>(std::countr_one(mask));
            if (free_id >= kMaxReaderOwners)
            {
                return kInvalidOwnerID;
            }
            if (header_->owner_mask.compare_exchange_strong(
                    mask,
                    mask | (1ULL << free_id),
                    std::memory_order_acq_rel,
                    std::memory_order_acquire
                ))
            {
                return free_id;
            }
        }
        return kInvalidOwnerID;
    }

    inline std::uint32_t MemPool::ensureSubOwnerID() noexcept
    {
        std::uint32_t existing = sub_owner_id_.load(std::memory_order_acquire);
        if (existing < kMaxReaderOwners)
        {
            return existing;
        }
        const std::uint32_t allocated_id = autoAllocSubID();
        if (allocated_id == kInvalidOwnerID)
        {
            return sub_owner_id_.load(std::memory_order_acquire);
        }
        if (sub_owner_id_.compare_exchange_strong(
                existing,
                allocated_id,
                std::memory_order_acq_rel
            ))
        {
            return allocated_id;
        }
        header_->owner_mask.fetch_and(~(1ULL << allocated_id), std::memory_order_release);
        return existing;
    }

    inline void MemPool::releaseWriteSlot(std::uint64_t slot, std::uint64_t generation) noexcept
    {
        if (slot >= slot_count_ || generation == 0) // GCOVR_EXCL_BR_LINE
        {
            return; // GCOVR_EXCL_LINE
        }
        auto& meta = slot_meta_[slot];
        if (meta.generation.load(std::memory_order_acquire) != generation) // GCOVR_EXCL_BR_LINE
        {
            return; // GCOVR_EXCL_LINE
        }
        (void)meta.owners.fetch_and(~kWriterOwnerBit, std::memory_order_acq_rel);
    }

    inline void MemPool::releaseReadSlot(std::uint64_t slot, std::uint64_t generation) noexcept
    {
        auto& pin = local_handles_[slot];
        const auto previous = pin.fetch_sub(1, std::memory_order_acq_rel);
        if (previous == ((generation << kLocalCountBits) | 1U))
        {
            const auto id = sub_owner_id_.load(std::memory_order_relaxed);
            slot_meta_[slot].owners.fetch_and(~ownerBit(id), std::memory_order_acq_rel);
            pin.store(0, std::memory_order_release);
        }
        // The final callback can destroy this view and its mapping.
        if (release_hook_ != nullptr)
        {
            release_hook_(lifetime_ctx_);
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
} // namespace mar

#endif //! IMPL__UTILS__MEMPOOL_IMPL_HPP
