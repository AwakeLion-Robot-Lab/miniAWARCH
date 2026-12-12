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

#ifndef UTILS__PACKET_BUFFER_HPP
#define UTILS__PACKET_BUFFER_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

// miniAWARCH library
#include "miniawarch/utils/mempool.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief lock-free primitives, shared-memory pools, logging, configuration, and math utilities
 */
namespace utils {
    /***
     * @brief single-writer multi-reader latest-wins shared-memory packet buffer view
     * @details pairs a 192-byte three-cache-line `ControlBlock` with an adjacent `MemPool`.
     *          Processes exchange a 24-byte integer `Descriptor` through a single-slot seqlock
     *          while constructing process-local `WriteHandle` and `ReadHandle` views mapped onto
     *          their own virtual base addresses. All handles must be destroyed before the
     *          `PacketBuffer` view and its backing mapping.
     */
    class PacketBuffer {
    public:
        /***
         * @brief 24-byte cross-process integer descriptor identifying the latest committed slice
         */
        struct Descriptor {
            std::uint64_t slot;
            std::uint64_t generation;
            std::uint32_t size;
            std::uint32_t offset;
        };

        /***
         * @brief process-local writable slot handle alias
         */
        using WriteHandle = MemPool::WriteHandle;

        /***
         * @brief process-local read-only slot handle alias
         */
        using ReadHandle = MemPool::ReadHandle;

        /***
         * @brief cache-line alignment unit in bytes
         */
        static constexpr std::size_t kCacheLineSize = MemPool::kCacheLineSize;

        /***
         * @brief size of the three-cache-line `ControlBlock` in bytes
         */
        static constexpr std::size_t kControlSize = 192;

        /***
         * @brief binary wire layout version for `PacketBuffer`
         */
        static constexpr std::uint32_t kVersion = 3;

        /***
         * @brief construct a local `PacketBuffer` view over caller-provided 64-byte-aligned memory
         * @param base pointer to a 64-byte-aligned memory region
         * @param region_bytes available byte length of the region
         * @param slot_count pool slot count (power of 2 and `>= 2`)
         * @param slot_size maximum payload bytes per slot (`> 0`)
         * @param initialize `true` initializes control metadata and backing `MemPool`;
         *                   `false` validates backing `MemPool` and control metadata
         * @throw std::invalid_argument null or misaligned base, invalid counts, or insufficient
         *                              region size
         * @throw std::runtime_error uninitialized or layout-mismatched region when attaching
         */
        PacketBuffer(
            void* base,
            std::size_t region_bytes,
            std::uint32_t slot_count,
            std::uint32_t slot_size,
            bool initialize = true
        );

        /***
         * @brief release the latest committed writer pin before destroying `pool_`
         */
        ~PacketBuffer() = default;

        /***
         * @brief disable copying and moving
         */
        PacketBuffer(const PacketBuffer&) = delete;
        PacketBuffer& operator=(const PacketBuffer&) = delete;
        PacketBuffer(PacketBuffer&&) = delete;
        PacketBuffer& operator=(PacketBuffer&&) = delete;

        /***
         * @brief reserve a writable pool slot for zero-copy in-place construction
         * @return `WriteHandle` on success, or `std::nullopt` on pool exhaustion (incrementing
         *         `droppedCount()`)
         */
        [[nodiscard]] std::optional<WriteHandle> tryReserve() noexcept;

        /***
         * @brief publish a filled `WriteHandle` slice as the latest frame and release prior pin
         * @param handle writable handle previously obtained from `tryReserve()` on this buffer
         * @param size valid payload length in bytes (`size > 0`)
         * @param offset byte offset from slot start (`offset + size <= slotSize()`)
         * @return `true` when published; `false` on invalid handle or out-of-range slice
         *         (incrementing `droppedCount()` and reclaiming a valid handle)
         */
        bool commit(WriteHandle&& handle, std::size_t size, std::size_t offset = 0) noexcept;

        /***
         * @brief discard a reserved `WriteHandle` and record one dropped frame in shared memory
         * @param handle writable handle to reclaim immediately
         */
        void discard(WriteHandle&& handle) noexcept;

        /***
         * @brief acquire a zero-copy read handle to the latest committed frame
         * @param out_position optional output receiving the monotonic publish position consumed
         * @return `ReadHandle` pinning the slot, or `std::nullopt` if nothing committed yet or
         *         if the slot was recycled concurrently
         */
        [[nodiscard]] std::optional<ReadHandle>
        tryAcquire(std::uint64_t* out_position = nullptr) noexcept;

        /***
         * @brief get total frames dropped due to pool saturation or invalid commits
         * @return monotonic dropped counter
         */
        [[nodiscard]] std::uint64_t droppedCount() const noexcept;

        /***
         * @brief get monotonic publish position of the latest committed frame
         * @return publish sequence count (`0` means no frame committed yet)
         */
        [[nodiscard]] std::uint64_t position() const noexcept;

        /***
         * @brief get configured maximum payload size per slot in bytes
         * @return payload size in bytes
         */
        [[nodiscard]] std::uint32_t slotSize() const noexcept;

        /***
         * @brief get configured pool slot count
         * @return slot count
         */
        [[nodiscard]] std::uint32_t slotCount() const noexcept;

        /***
         * @brief get 64-byte-aligned payload stride per slot in bytes
         * @return aligned stride in bytes
         */
        [[nodiscard]] std::uint32_t slotStride() const noexcept;

        /***
         * @brief compute total byte size required for `ControlBlock` plus backing `MemPool`
         * @param slot_count pool slot count (power of 2 and `>= 2`)
         * @param slot_size maximum payload bytes per slot (`> 0`)
         * @return total bytes required, or `0` on invalid input or overflow
         */
        [[nodiscard]] static constexpr std::size_t
        regionSize(std::uint32_t slot_count, std::uint32_t slot_size) noexcept;

    private:
        /***
         * @brief 192-byte three-cache-line control block located at region offset 0
         */
        struct alignas(kCacheLineSize) control_block_t {
            /***
             * @brief cache line 0: immutable configuration validated by joining readers
             */
            std::uint32_t version;
            std::uint32_t slot_count;
            std::uint32_t slot_size;
            std::uint32_t slot_stride;
            std::uint64_t region_bytes;
            std::uint8_t reserved0[40];

            /***
             * @brief cache line 1: single-slot seqlock state and 24-byte atomic latest descriptor
             */
            alignas(kCacheLineSize) std::atomic<std::uint64_t> seq;
            std::atomic<std::uint64_t> head;
            std::atomic<std::uint64_t> desc_slot;
            std::atomic<std::uint64_t> desc_generation;
            std::atomic<std::uint64_t> desc_slice;
            std::uint8_t reserved1[24];

            /***
             * @brief cache line 2: isolated drop counter
             */
            alignas(kCacheLineSize) std::atomic<std::uint64_t> dropped;
        };

        /***
         * @brief pack 32-bit slice offset and 32-bit valid byte size into one 64-bit word
         */
        static constexpr std::uint64_t
        packSlice(std::uint32_t offset, std::uint32_t size) noexcept;

        /***
         * @brief extract 32-bit slice offset from packed slice word
         */
        static constexpr std::uint32_t unpackOffset(std::uint64_t slice) noexcept;

        /***
         * @brief extract 32-bit valid payload size from packed slice word
         */
        static constexpr std::uint32_t unpackSize(std::uint64_t slice) noexcept;

        /***
         * @brief mapped pointer to `ControlBlock`
         */
        control_block_t* ctrl_ { nullptr };

        /***
         * @brief backing reference-counted memory pool (declared before `prev_` so `prev_`
         *        releases its slot while `pool_` is still alive)
         */
        std::optional<MemPool> pool_;

        /***
         * @brief writer pin on the latest committed frame; superseded on next `commit()`
         */
        WriteHandle prev_;

        /***
         * @brief local monotonic seqlock write sequence position
         */
        std::uint64_t pos_ { 0 };
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/packet_buffer_impl.hpp"

#endif //! UTILS__PACKET_BUFFER_HPP
