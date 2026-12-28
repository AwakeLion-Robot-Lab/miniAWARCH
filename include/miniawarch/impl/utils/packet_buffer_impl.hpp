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

#ifndef IMPL__UTILS__PACKET_BUFFER_IMPL_HPP
#define IMPL__UTILS__PACKET_BUFFER_IMPL_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <utility>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/packet_buffer.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace mar {
namespace utils {
    inline std::byte* PacketBuffer::prepareRegion(
        void* base,
        std::size_t region_bytes,
        std::uint32_t slot_count,
        std::uint32_t slot_size,
        bool initialize
    )
    {
        static_assert(
            sizeof(Descriptor) == 24,
            "PacketBuffer::Descriptor must stay 24 bytes on the wire"
        );
        static_assert(
            sizeof(atomic_descriptor_t) == 24 && alignof(atomic_descriptor_t) == 8,
            "PacketBuffer::atomic_descriptor_t must stay 24 bytes and 8-byte aligned"
        );
        static_assert(
            sizeof(control_block_t) == kControlSize && alignof(control_block_t) == kCacheLineSize,
            "PacketBuffer::control_block_t must occupy three 64-byte cache lines"
        );
        static_assert(
            offsetof(control_block_t, head) == kCacheLineSize,
            "PacketBuffer::head must reside on cache line 1"
        );
        static_assert(
            offsetof(control_block_t, dropped) == 2 * kCacheLineSize,
            "PacketBuffer::dropped must reside on cache line 2"
        );

        if (base == nullptr)
        {
            throw std::invalid_argument("PacketBuffer: base must not be null");
        }
        if (!isAligned(base, kCacheLineSize))
        {
            throw std::invalid_argument("PacketBuffer: base must be 64-byte aligned");
        }

        const std::size_t required = getRegionSize(slot_count, slot_size);
        if (required == 0)
        {
            throw std::invalid_argument("PacketBuffer: invalid slot_count or slot_size");
        }
        if (region_bytes < required)
        {
            throw std::invalid_argument("PacketBuffer: region_bytes smaller than required layout");
        }

        auto* base_bytes = static_cast<std::byte*>(base);
        const std::size_t seq_off = descSeqOffset(slot_count, slot_size);
        const std::size_t data_off = descDataOffset(slot_count, slot_size);
        if (initialize)
        {
            auto* ctrl = ::new (base_bytes) control_block_t {};
            ctrl->region_bytes = required;
            ctrl->slot_count = slot_count;
            ctrl->slot_size = slot_size;
            ctrl->slot_stride = MemPool::getAlignedSlotStride(slot_size);
            for (std::uint32_t i = 0; i < slot_count; ++i)
            {
                (void)::new (
                    base_bytes + seq_off
                    + static_cast<std::size_t>(i) * sizeof(std::atomic<std::uint64_t>)
                ) std::atomic<std::uint64_t> { 0 };
                (void)::new (
                    base_bytes + data_off
                    + static_cast<std::size_t>(i) * sizeof(atomic_descriptor_t)
                ) atomic_descriptor_t {};
            }
        }
        // MemPool publishes the initialized control block and ring with its ready marker.
        return base_bytes + kControlSize;
    }

    inline PacketBuffer::PacketBuffer(
        void* base,
        std::size_t region_bytes,
        std::uint32_t slot_count,
        std::uint32_t slot_size,
        bool initialize,
        std::uint32_t sub_owner_id
    ):
        mask_(slot_count - 1U),
        pool_(
            prepareRegion(base, region_bytes, slot_count, slot_size, initialize),
            MemPool::getTotalSize(slot_count, slot_size),
            slot_count,
            slot_size,
            initialize,
            sub_owner_id
        )
    {
        auto* bytes = static_cast<std::byte*>(base);
        ctrl_ = std::launder(reinterpret_cast<control_block_t*>(bytes));
        if (ctrl_->slot_count != slot_count || ctrl_->slot_size != slot_size
            || ctrl_->slot_stride != pool_.getSlotStride()
            || ctrl_->region_bytes != getRegionSize(slot_count, slot_size))
        {
            throw std::runtime_error("PacketBuffer: region control block mismatch");
        }
        ring_seq_ = std::launder(
            reinterpret_cast<std::atomic<std::uint64_t>*>(
                bytes + descSeqOffset(slot_count, slot_size)
            )
        );
        ring_desc_ = std::launder(
            reinterpret_cast<atomic_descriptor_t*>(bytes + descDataOffset(slot_count, slot_size))
        );
        if (initialize)
        {
            handles_.init(getHistoryCapacity());
        }
    }

    inline std::optional<PacketBuffer::WriteHandle> PacketBuffer::tryReserve() noexcept
    {
        auto handle = pool_.tryAlloc();
        // After a full scan, each history release can make just one more slot available.
        while (!handle && handles_.size() > 1U)
        {
            const auto slot = handles_.oldestSlot();
            handles_.popOldest();
            handle = pool_.tryAllocSlot(slot);
        }
        if (!handle)
        {
            ctrl_->dropped.fetch_add(1, std::memory_order_relaxed);
        }
        return handle;
    }

    inline void PacketBuffer::discard(WriteHandle&& handle) noexcept
    {
        handle.reset();
        ctrl_->dropped.fetch_add(1, std::memory_order_relaxed);
    }

    inline bool
    PacketBuffer::commit(WriteHandle&& handle, std::size_t size, std::size_t offset) noexcept
    {
        const std::size_t slot_cap = pool_.getSlotSize();
        if (!handle.belongsTo(&pool_) || size == 0 || offset > slot_cap || size > slot_cap - offset)
        {
            discard(std::move(handle));
            return false;
        }

        const std::uint64_t slot = handle.getSlot();
        const std::uint64_t generation = handle.getGeneration();
        const std::uint64_t packed_slice =
            packSlice(static_cast<std::uint32_t>(offset), static_cast<std::uint32_t>(size));

        seqlockWrite(
            ring_seq_,
            pos_,
            mask_,
            &ctrl_->head,
            [this, slot, generation, packed_slice](std::size_t slot_idx) noexcept {
                ring_desc_[slot_idx].slot.store(slot, std::memory_order_relaxed);
                ring_desc_[slot_idx].generation.store(generation, std::memory_order_relaxed);
                ring_desc_[slot_idx].slice.store(packed_slice, std::memory_order_relaxed);
            }
        );
        ++pos_;
        handles_.push(std::move(handle));
        return true;
    }

    inline std::optional<PacketBuffer::ReadHandle> PacketBuffer::tryAcquire(
        std::uint64_t* out_position
    ) noexcept
    {
        std::uint64_t idx = 0;
        auto handle = tryAcquireLatest(idx, nullptr);
        if (handle && out_position != nullptr)
        {
            *out_position = idx;
        }
        return handle;
    }

    inline std::optional<PacketBuffer::ReadHandle>
    PacketBuffer::tryAcquireLatest(std::uint64_t& idx, std::uint64_t* out_missed) noexcept
    {
        return acquireFrame(true, idx, out_missed);
    }

    inline std::optional<PacketBuffer::ReadHandle>
    PacketBuffer::tryAcquireSequential(std::uint64_t& idx, std::uint64_t* out_missed) noexcept
    {
        return acquireFrame(false, idx, out_missed);
    }

    inline std::optional<PacketBuffer::ReadHandle> PacketBuffer::acquireFrame(
        bool latest,
        std::uint64_t& idx,
        std::uint64_t* out_missed
    ) noexcept
    {
        std::uint64_t scan = idx;
        const auto max_steps = details::kSeqlockMaxAttempts + (latest ? 0U : pool_.getSlotCount());
        for (std::size_t step = 0; step < max_steps; ++step)
        {
            const auto desc = details::seqlockRead<Descriptor>(
                latest,
                ring_seq_,
                mask_,
                &ctrl_->head,
                scan,
                [this](std::size_t slot_idx) noexcept { return loadDescriptor(slot_idx); },
                [](Descriptor&&) noexcept {}
            );
            if (!desc)
            {
                return std::nullopt;
            }

            auto handle = pool_.tryAcquire(desc->slot, desc->generation, desc->size, desc->offset);
            if (handle)
            {
                if (out_missed != nullptr)
                {
                    *out_missed = scan - 1 - idx;
                }
                idx = scan;
                return handle;
            }
            // Retry the same commit on the next call if acquisition only failed temporarily.
            if (pool_.isSlotInUse(desc->slot, desc->generation))
            {
                return std::nullopt;
            }
        }
        return std::nullopt;
    }

    inline std::uint32_t PacketBuffer::getHistoryCapacity() const noexcept
    {
        return pool_.getSlotCount() - 1U;
    }

    inline void PacketBuffer::setLifetimeHooks(
        void* ctx,
        MemPool::LifetimeHookFn acquire_fn,
        MemPool::LifetimeHookFn release_fn
    ) noexcept
    {
        pool_.setLifetimeHooks(ctx, acquire_fn, release_fn);
    }

    inline MemPool::ClearOwnerResult PacketBuffer::clearOwner(std::uint32_t owner_id) noexcept
    {
        return pool_.clearOwner(owner_id);
    }

    inline std::uint64_t PacketBuffer::getDroppedCount() const noexcept
    {
        return ctrl_->dropped.load(std::memory_order_relaxed);
    }

    inline std::uint64_t PacketBuffer::getPosition() const noexcept
    {
        return ctrl_->head.load(std::memory_order_acquire);
    }

    inline std::uint32_t PacketBuffer::getSlotSize() const noexcept
    {
        return pool_.getSlotSize();
    }

    inline std::uint32_t PacketBuffer::getSlotCount() const noexcept
    {
        return pool_.getSlotCount();
    }

    inline std::uint32_t PacketBuffer::getSlotStride() const noexcept
    {
        return pool_.getSlotStride();
    }

    inline constexpr std::size_t
    PacketBuffer::descSeqOffset(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        const std::size_t pool_bytes = MemPool::getTotalSize(slot_count, slot_size);
        if (pool_bytes == 0
            || pool_bytes > std::numeric_limits<std::size_t>::max() - kControlSize) // GCOVR_EXCL_BR_LINE
        {
            return 0;
        }
        return alignUp(kControlSize + pool_bytes, kCacheLineSize);
    }

    inline constexpr std::size_t
    PacketBuffer::descDataOffset(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        const std::size_t seq_off = descSeqOffset(slot_count, slot_size);
        const std::size_t count = static_cast<std::size_t>(slot_count);
        if (seq_off == 0
            || count > (std::numeric_limits<std::size_t>::max() - seq_off)
                    / sizeof(std::atomic<std::uint64_t>)) // GCOVR_EXCL_BR_LINE
        {
            return 0;
        }
        return alignUp(seq_off + count * sizeof(std::atomic<std::uint64_t>), kCacheLineSize);
    }

    inline constexpr std::size_t
    PacketBuffer::getRegionSize(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        const std::size_t data_off = descDataOffset(slot_count, slot_size);
        const std::size_t count = static_cast<std::size_t>(slot_count);
        if (data_off == 0
            || count > (std::numeric_limits<std::size_t>::max() - data_off)
                    / sizeof(atomic_descriptor_t)) // GCOVR_EXCL_BR_LINE
        {
            return 0;
        }
        return data_off + count * sizeof(atomic_descriptor_t);
    }

    inline constexpr std::uint64_t
    PacketBuffer::packSlice(std::uint32_t offset, std::uint32_t size) noexcept
    {
        return (static_cast<std::uint64_t>(offset) << 32) | static_cast<std::uint64_t>(size);
    }

    inline constexpr std::uint32_t PacketBuffer::unpackOffset(std::uint64_t slice) noexcept
    {
        return static_cast<std::uint32_t>(slice >> 32);
    }

    inline constexpr std::uint32_t PacketBuffer::unpackSize(std::uint64_t slice) noexcept
    {
        return static_cast<std::uint32_t>(slice & 0xFFFFFFFFULL);
    }

    inline PacketBuffer::Descriptor
    PacketBuffer::loadDescriptor(std::size_t slot_idx) const noexcept
    {
        const std::uint64_t slice = ring_desc_[slot_idx].slice.load(std::memory_order_relaxed);
        return Descriptor {
            ring_desc_[slot_idx].slot.load(std::memory_order_relaxed),
            ring_desc_[slot_idx].generation.load(std::memory_order_relaxed),
            unpackSize(slice),
            unpackOffset(slice),
        };
    }

    inline void PacketBuffer::handle_ring_t::init(std::size_t capacity)
    {
        capacity_ = capacity;
        head_ = 0;
        count_ = 0;
        ring_ = capacity_ > 0 ? std::make_unique<WriteHandle[]>(capacity_) : nullptr; // GCOVR_EXCL_BR_LINE
    }

    inline void PacketBuffer::handle_ring_t::popOldest() noexcept
    {
        if (count_ == 0 || capacity_ == 0) // GCOVR_EXCL_BR_LINE
        {
            return; // GCOVR_EXCL_LINE
        }
        ring_[head_].reset();
        if (++head_ == capacity_)
        {
            head_ = 0;
        }
        --count_;
    }

    inline void PacketBuffer::handle_ring_t::push(WriteHandle&& handle) noexcept
    {
        if (capacity_ == 0) // GCOVR_EXCL_BR_LINE
        {
            // GCOVR_EXCL_START
            handle.reset();
            return;
            // GCOVR_EXCL_STOP
        }
        if (count_ == capacity_)
        {
            popOldest();
        }
        const std::size_t sum = head_ + count_;
        const std::size_t tail = sum >= capacity_ ? sum - capacity_ : sum;
        ring_[tail] = std::move(handle);
        ++count_;
    }

    inline std::uint64_t PacketBuffer::handle_ring_t::oldestSlot() const noexcept
    {
        return count_ > 0 ? ring_[head_].getSlot() : MemPool::kInvalidSlot;
    }

    inline std::size_t PacketBuffer::handle_ring_t::size() const noexcept
    {
        return count_;
    }

} // namespace utils
} // namespace mar

#endif //! IMPL__UTILS__PACKET_BUFFER_IMPL_HPP
