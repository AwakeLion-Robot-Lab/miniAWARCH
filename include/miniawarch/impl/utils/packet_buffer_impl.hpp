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
#include <new>
#include <optional>
#include <stdexcept>
#include <utility>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/packet_buffer.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace miniawarch {
namespace utils {
    inline PacketBuffer::PacketBuffer(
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
            sizeof(control_block_t) == kControlSize && alignof(control_block_t) == kCacheLineSize,
            "PacketBuffer::control_block_t must occupy three 64-byte cache lines"
        );
        static_assert(
            offsetof(control_block_t, seq) == kCacheLineSize,
            "PacketBuffer seqlock fields must start on cache line 1"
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

        const std::size_t required = regionSize(slot_count, slot_size);
        if (required == 0)
        {
            throw std::invalid_argument("PacketBuffer: invalid slot_count or slot_size");
        }
        if (region_bytes < required)
        {
            throw std::invalid_argument("PacketBuffer: region_bytes smaller than required layout");
        }

        auto* base_bytes = static_cast<std::byte*>(base);
        const std::size_t pool_bytes = region_bytes - kControlSize;

        if (initialize)
        {
            std::memset(base_bytes, 0, kControlSize);
            ctrl_ = ::new (base_bytes) control_block_t {};
            ctrl_->version = kVersion;
            ctrl_->slot_count = slot_count;
            ctrl_->slot_size = slot_size;
            ctrl_->slot_stride = MemPool::alignedSlotStride(slot_size);
            ctrl_->region_bytes = static_cast<std::uint64_t>(required);
            ctrl_->seq.store(0, std::memory_order_relaxed);
            ctrl_->head.store(0, std::memory_order_relaxed);
            ctrl_->desc_slot.store(0, std::memory_order_relaxed);
            ctrl_->desc_generation.store(0, std::memory_order_relaxed);
            ctrl_->desc_slice.store(0, std::memory_order_relaxed);
            ctrl_->dropped.store(0, std::memory_order_relaxed);

            /* MemPool::magic release store publishes ControlBlock fields written above */
            pool_.emplace(base_bytes + kControlSize, pool_bytes, slot_count, slot_size, true);
        }
        else
        {
            ctrl_ = std::launder(reinterpret_cast<control_block_t*>(base_bytes));
            /* MemPool::magic acquire load synchronizes with owner's ControlBlock writes */
            pool_.emplace(base_bytes + kControlSize, pool_bytes, slot_count, slot_size, false);
            if (ctrl_->version != kVersion || ctrl_->slot_count != slot_count
                || ctrl_->slot_size != slot_size || ctrl_->slot_stride != pool_->slotStride()
                || ctrl_->region_bytes != static_cast<std::uint64_t>(required))
            {
                throw std::runtime_error("PacketBuffer: region control block mismatch");
            }
        }
    }

    inline std::optional<PacketBuffer::WriteHandle> PacketBuffer::tryReserve() noexcept
    {
        auto handle = pool_->tryAlloc();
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
        const std::size_t slot_cap = static_cast<std::size_t>(pool_->slotSize());
        if (!handle.belongsTo(&(*pool_)) || size == 0 || offset > slot_cap
            || size > slot_cap - offset)
        {
            discard(std::move(handle));
            return false;
        }

        const std::uint64_t slot = handle.slot();
        const std::uint64_t generation = handle.generation();
        const std::uint64_t packed_slice =
            packSlice(static_cast<std::uint32_t>(offset), static_cast<std::uint32_t>(size));

        /* single-slot seqlock (mask = 0) publishes relaxed atomic descriptor words */
        seqlock_write(
            &ctrl_->seq,
            pos_,
            /*mask=*/0,
            &ctrl_->head,
            [this, slot, generation, packed_slice](std::size_t) noexcept {
                ctrl_->desc_slot.store(slot, std::memory_order_relaxed);
                ctrl_->desc_generation.store(generation, std::memory_order_relaxed);
                ctrl_->desc_slice.store(packed_slice, std::memory_order_relaxed);
            }
        );
        ++pos_;
        prev_ = std::move(handle);
        return true;
    }

    inline std::optional<PacketBuffer::ReadHandle>
    PacketBuffer::tryAcquire(std::uint64_t* out_position) noexcept
    {
        std::atomic<std::uint64_t> local_rIdx { 0 };
        const auto desc = seqlock_read<Descriptor>(
            &ctrl_->seq,
            /*mask=*/0,
            &ctrl_->head,
            &local_rIdx,
            [this](std::size_t) noexcept {
                const std::uint64_t slice = ctrl_->desc_slice.load(std::memory_order_relaxed);
                return Descriptor {
                    ctrl_->desc_slot.load(std::memory_order_relaxed),
                    ctrl_->desc_generation.load(std::memory_order_relaxed),
                    unpackSize(slice),
                    unpackOffset(slice),
                };
            },
            [](Descriptor&&) noexcept {}
        );
        if (!desc)
        {
            return std::nullopt;
        }

        auto handle = pool_->tryAcquire(
            desc->slot,
            desc->generation,
            static_cast<std::size_t>(desc->size),
            static_cast<std::size_t>(desc->offset)
        );
        if (handle && out_position != nullptr)
        {
            *out_position = local_rIdx.load(std::memory_order_relaxed);
        }
        return handle;
    }

    inline std::uint64_t PacketBuffer::droppedCount() const noexcept
    {
        return ctrl_->dropped.load(std::memory_order_relaxed);
    }

    inline std::uint64_t PacketBuffer::position() const noexcept
    {
        return ctrl_->head.load(std::memory_order_acquire);
    }

    inline std::uint32_t PacketBuffer::slotSize() const noexcept
    {
        return pool_->slotSize();
    }

    inline std::uint32_t PacketBuffer::slotCount() const noexcept
    {
        return pool_->slotCount();
    }

    inline std::uint32_t PacketBuffer::slotStride() const noexcept
    {
        return pool_->slotStride();
    }

    inline constexpr std::size_t
    PacketBuffer::regionSize(std::uint32_t slot_count, std::uint32_t slot_size) noexcept
    {
        const std::size_t pool_bytes = MemPool::totalSize(slot_count, slot_size);
        if (pool_bytes == 0 || pool_bytes > std::numeric_limits<std::size_t>::max() - kControlSize)
        {
            return 0;
        }
        return kControlSize + pool_bytes;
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

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__PACKET_BUFFER_IMPL_HPP
