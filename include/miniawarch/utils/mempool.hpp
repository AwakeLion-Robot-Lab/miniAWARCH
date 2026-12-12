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

#ifndef UTILS__MEMPOOL_HPP
#define UTILS__MEMPOOL_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"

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
     * @brief fixed-layout cross-process reference-counted shared-memory pool view
     * @details lays out four contiguous 64-byte-aligned sections inside caller-provided
     *          memory: `PoolHeader`, embedded lock-free `FreeSlotRing`, cache-line-isolated
     *          `SlotMetaTable` (packing 48-bit generation and 16-bit refcount into one 64-bit
     *          atomic word), and 64-byte-strided `SlotData`. All `WriteHandle` and `ReadHandle`
     *          objects must be destroyed before the `MemPool` view and its backing mapping.
     */
    class MemPool {
    public:
        /***
         * @brief cache-line alignment unit in bytes
         */
        static constexpr std::size_t kCacheLineSize = utils::kCacheLineSize;

        /***
         * @brief sentinel for an unassigned slot index
         */
        static constexpr std::uint64_t kInvalidSlot = ~0ULL;

        /***
         * @brief pool ready magic `"POOL"`, stored last with release semantics by owner
         */
        static constexpr std::uint64_t kMagic = 0x504F4F4CULL;

        /***
         * @brief binary wire layout version for `MemPool`
         */
        static constexpr std::uint32_t kVersion = 2;

        /***
         * @brief maximum concurrent reference count representable per slot
         */
        static constexpr std::uint32_t kMaxRefCount = 0xFFFFU;

        /***
         * @brief process-local RAII writable view of an allocated pool slot
         * @details move-only handle; automatically returns an uncommitted slot on destruction.
         *          Must not outlive its originating `MemPool` view.
         */
        class WriteHandle {
        public:
            /***
             * @brief construct an empty handle
             */
            WriteHandle() noexcept = default;

            /***
             * @brief release the slot if still owned
             */
            ~WriteHandle();

            /***
             * @brief disable copying
             */
            WriteHandle(const WriteHandle&) = delete;

            /***
             * @brief disable copy assignment
             */
            WriteHandle& operator=(const WriteHandle&) = delete;

            /***
             * @brief move constructor transferring slot ownership
             * @param other source handle
             */
            WriteHandle(WriteHandle&& other) noexcept;

            /***
             * @brief move assignment releasing current slot before taking ownership
             * @param other source handle
             * @return reference to this
             */
            WriteHandle& operator=(WriteHandle&& other) noexcept;

            /***
             * @brief check whether this handle owns an allocated slot
             * @return `true` when valid
             */
            [[nodiscard]] explicit operator bool() const noexcept;

            /***
             * @brief release ownership early and return the slot if refcount reaches zero
             */
            void reset() noexcept;

            /***
             * @brief get mutable pointer to slot payload in the calling process address space
             * @return pointer to payload bytes, or `nullptr` if empty
             */
            [[nodiscard]] std::byte* data() noexcept;

            /***
             * @brief get read-only pointer to slot payload in the calling process address space
             * @return const pointer to payload bytes, or `nullptr` if empty
             */
            [[nodiscard]] const std::byte* data() const noexcept;

            /***
             * @brief reinterpret writable slot payload as an implicit-lifetime object
             * @tparam T trivially copyable type (`alignof(T) <= 64`)
             * @return typed pointer, or `nullptr` if empty, misaligned, or `sizeof(T) > capacity()`
             */
            template<typename T>
            [[nodiscard]] T* as() noexcept;

            /***
             * @brief reinterpret slot payload as a read-only implicit-lifetime object
             * @tparam T trivially copyable type (`alignof(T) <= 64`)
             * @return const pointer, or `nullptr` if empty, misaligned, or `sizeof(T) > capacity()`
             */
            template<typename T>
            [[nodiscard]] const T* as() const noexcept;

            /***
             * @brief get maximum writable payload capacity in bytes
             * @return slot payload size in bytes, or `0` if empty
             */
            [[nodiscard]] std::size_t capacity() const noexcept;

            /***
             * @brief get slot index within the pool
             * @return slot index, or `kInvalidSlot` if empty
             */
            [[nodiscard]] std::uint64_t slot() const noexcept;

            /***
             * @brief get slot generation captured at allocation
             * @return non-zero generation, or `0` if empty
             */
            [[nodiscard]] std::uint64_t generation() const noexcept;

            /***
             * @brief check whether this handle belongs to the given pool view
             * @param pool candidate `MemPool` pointer
             * @return `true` when non-empty and bound to `pool`
             */
            [[nodiscard]] bool belongsTo(const MemPool* pool) const noexcept;

        private:
            /***
             * @brief construct a live write handle (called by `MemPool::tryAlloc`)
             */
            WriteHandle(MemPool* pool, std::uint64_t slot, std::uint64_t generation) noexcept;

            /***
             * @brief local `MemPool` view in the calling process
             */
            MemPool* pool_ { nullptr };

            /***
             * @brief allocated slot index
             */
            std::uint64_t slot_ { kInvalidSlot };

            /***
             * @brief generation pinned by this handle
             */
            std::uint64_t generation_ { 0 };

            friend class MemPool;
        };

        /***
         * @brief process-local RAII read-only view of a pinned pool slot
         * @details move-only handle; decrements refcount on destruction and returns the slot
         *          to `FreeSlotRing` when transitioning from `1` to `0`. Must not outlive its
         *          originating `MemPool` view.
         */
        class ReadHandle {
        public:
            /***
             * @brief construct an empty handle
             */
            ReadHandle() noexcept = default;

            /***
             * @brief decrement slot refcount if valid
             */
            ~ReadHandle();

            /***
             * @brief disable copying
             */
            ReadHandle(const ReadHandle&) = delete;

            /***
             * @brief disable copy assignment
             */
            ReadHandle& operator=(const ReadHandle&) = delete;

            /***
             * @brief move constructor transferring read pin
             * @param other source handle
             */
            ReadHandle(ReadHandle&& other) noexcept;

            /***
             * @brief move assignment releasing current pin before taking ownership
             * @param other source handle
             * @return reference to this
             */
            ReadHandle& operator=(ReadHandle&& other) noexcept;

            /***
             * @brief check whether this handle pins a valid slot
             * @return `true` when valid
             */
            [[nodiscard]] explicit operator bool() const noexcept;

            /***
             * @brief release the read pin early
             */
            void reset() noexcept;

            /***
             * @brief get read-only pointer to committed payload slice in the calling process
             * @return const pointer to payload slice bytes (`slot_base + offset()`), or `nullptr`
             */
            [[nodiscard]] const std::byte* data() const noexcept;

            /***
             * @brief reinterpret pinned payload as a read-only implicit-lifetime object
             * @tparam T trivially copyable type (`alignof(T) <= 64`)
             * @return const pointer, or `nullptr` if empty, misaligned, or `sizeof(T) > size()`
             */
            template<typename T>
            [[nodiscard]] const T* as() const noexcept;

            /***
             * @brief get valid payload byte length carried by the descriptor
             * @return payload size in bytes, or `0` if empty
             */
            [[nodiscard]] std::size_t size() const noexcept;

            /***
             * @brief get byte offset from the start of the slot to the valid payload slice
             * @return byte offset (`0` for left-aligned raw slots), or `0` if empty
             */
            [[nodiscard]] std::size_t offset() const noexcept;

            /***
             * @brief get pinned slot index within the pool
             * @return slot index, or `kInvalidSlot` if empty
             */
            [[nodiscard]] std::uint64_t slot() const noexcept;

            /***
             * @brief get generation pinned by this handle
             * @return non-zero generation, or `0` if empty
             */
            [[nodiscard]] std::uint64_t generation() const noexcept;

        private:
            /***
             * @brief construct a live read handle (called by `MemPool::tryAcquire`)
             */
            ReadHandle(
                MemPool* pool,
                std::uint64_t slot,
                std::uint64_t generation,
                std::uint32_t size,
                std::uint32_t offset
            ) noexcept;

            /***
             * @brief local `MemPool` view in the calling process
             */
            MemPool* pool_ { nullptr };

            /***
             * @brief pinned slot index
             */
            std::uint64_t slot_ { kInvalidSlot };

            /***
             * @brief matched generation
             */
            std::uint64_t generation_ { 0 };

            /***
             * @brief byte offset from slot start to valid payload slice
             */
            std::uint32_t offset_ { 0 };

            /***
             * @brief valid payload byte count
             */
            std::uint32_t size_ { 0 };

            friend class MemPool;
        };

        /***
         * @brief construct a local `MemPool` view over caller-provided 64-byte-aligned memory
         * @param base pointer to a 64-byte-aligned memory region
         * @param region_size available byte length of the region
         * @param slot_count number of slots (power of 2 and `>= 2`)
         * @param slot_size maximum payload bytes per slot (`> 0`)
         * @param initialize `true` initializes header, free ring, and slot table and publishes
         *                   `kMagic`; `false` validates `kMagic` and layout fields
         * @throw std::invalid_argument null or misaligned base, invalid counts, or insufficient
         *                              region size
         * @throw std::runtime_error uninitialized or layout-mismatched region when attaching
         */
        MemPool(
            void* base,
            std::size_t region_size,
            std::uint32_t slot_count,
            std::uint32_t slot_size,
            bool initialize = true
        );

        /***
         * @brief destructor (backing memory lifecycle is managed by the caller)
         */
        ~MemPool() = default;

        /***
         * @brief disable copying
         */
        MemPool(const MemPool&) = delete;

        /***
         * @brief disable copy assignment
         */
        MemPool& operator=(const MemPool&) = delete;

        /***
         * @brief allocate one free slot and return its writable RAII handle
         * @return `WriteHandle` pinning the slot with refcount `1`, or `std::nullopt` when full
         */
        [[nodiscard]] std::optional<WriteHandle> tryAlloc() noexcept;

        /***
         * @brief pin an active slot slice by descriptor for zero-copy reading
         * @param slot slot index from descriptor
         * @param generation expected generation from descriptor
         * @param size valid payload byte length (`> 0`)
         * @param offset byte offset from slot start (`offset + size <= slotSize()`)
         * @return `ReadHandle` on generation match and active refcount, or `std::nullopt`
         */
        [[nodiscard]] std::optional<ReadHandle> tryAcquire(
            std::uint64_t slot,
            std::uint64_t generation,
            std::size_t size,
            std::size_t offset = 0
        ) noexcept;

        /***
         * @brief get configured slot count
         * @return slot count
         */
        [[nodiscard]] std::uint32_t slotCount() const noexcept;

        /***
         * @brief get configured maximum payload size per slot in bytes
         * @return payload size in bytes
         */
        [[nodiscard]] std::uint32_t slotSize() const noexcept;

        /***
         * @brief get 64-byte-aligned payload stride per slot in bytes
         * @return aligned stride in bytes
         */
        [[nodiscard]] std::uint32_t slotStride() const noexcept;

        /***
         * @brief compute total byte size required for a `MemPool` region
         * @param slot_count number of slots (power of 2 and `>= 2`)
         * @param slot_size maximum payload bytes per slot (`> 0`)
         * @return total bytes required, or `0` on invalid input or arithmetic overflow
         */
        [[nodiscard]] static constexpr std::size_t
        totalSize(std::uint32_t slot_count, std::uint32_t slot_size) noexcept;

        /***
         * @brief compute 64-byte-aligned stride for a slot payload size
         * @param slot_size payload size in bytes
         * @return aligned stride, or `0` on zero input or overflow
         */
        [[nodiscard]] static constexpr std::uint32_t
        alignedSlotStride(std::uint32_t slot_size) noexcept;

    private:
        /***
         * @brief bit width and masks for packed `[48-bit generation | 16-bit refcount]` state
         */
        static constexpr unsigned int kRefCountBits = 16;
        static constexpr std::uint64_t kRefCountMask = (1ULL << kRefCountBits) - 1ULL;
        static constexpr std::uint64_t kGenerationMask = (1ULL << 48) - 1ULL;

        /***
         * @brief 64-byte pool metadata header located at region offset 0
         */
        struct alignas(kCacheLineSize) pool_header_t {
            std::atomic<std::uint64_t> magic;
            std::uint32_t version;
            std::uint32_t slot_count;
            std::uint32_t slot_size;
            std::uint32_t slot_stride;
            std::uint64_t total_bytes;
            std::uint8_t reserved[32];
        };

        /***
         * @brief embedded lock-free `FreeSlotRing` cache-line-isolated cursors
         */
        struct alignas(kCacheLineSize) free_ring_header_t {
            alignas(kCacheLineSize) std::atomic<std::uint64_t> enqueue_pos;
            alignas(kCacheLineSize) std::atomic<std::uint64_t> dequeue_pos;
        };

        /***
         * @brief single Vyukov sequence-tagged cell inside `FreeSlotRing`
         */
        struct free_ring_cell_t {
            std::atomic<std::uint64_t> sequence;
            std::uint64_t slot;
        };

        /***
         * @brief cache-line-isolated per-slot metadata inside `SlotMetaTable`
         */
        struct alignas(kCacheLineSize) slot_meta_t {
            std::atomic<std::uint64_t> state;
        };

        /***
         * @brief pack 48-bit generation and 16-bit refcount into one 64-bit word
         */
        static constexpr std::uint64_t
        packState(std::uint64_t generation, std::uint16_t refcount) noexcept;

        /***
         * @brief extract 48-bit generation from packed slot state
         */
        static constexpr std::uint64_t unpackGeneration(std::uint64_t state) noexcept;

        /***
         * @brief extract 16-bit refcount from packed slot state
         */
        static constexpr std::uint32_t unpackRefCount(std::uint64_t state) noexcept;

        /***
         * @brief advance 48-bit generation while skipping sentinel value `0`
         */
        static constexpr std::uint64_t nextGeneration(std::uint64_t generation) noexcept;

        /***
         * @brief byte offset of `FreeSlotRing` header
         */
        static constexpr std::size_t kFreeRingHeaderOffset = sizeof(pool_header_t);

        /***
         * @brief byte offset of `FreeSlotRing` cells
         */
        static constexpr std::size_t kFreeRingCellsOffset =
            kFreeRingHeaderOffset + sizeof(free_ring_header_t);

        /***
         * @brief byte offset of 64-byte-aligned `SlotMetaTable`
         */
        static constexpr std::size_t slotMetaOffset(std::uint32_t slot_count) noexcept;

        /***
         * @brief byte offset of 64-byte-aligned `SlotData`
         */
        static constexpr std::size_t slotDataOffset(std::uint32_t slot_count) noexcept;

        /***
         * @brief push a reclaimed slot index back into `FreeSlotRing`
         */
        void enqueueFreeSlot(std::uint64_t slot) noexcept;

        /***
         * @brief pop a free slot index from `FreeSlotRing`
         */
        bool dequeueFreeSlot(std::uint64_t& slot) noexcept;

        /***
         * @brief decrement refcount for `(slot, generation)` and recycle on `1 -> 0`
         */
        void releaseSlot(std::uint64_t slot, std::uint64_t generation) noexcept;

        /***
         * @brief resolve local process virtual pointer for `slot` inside `SlotData`
         */
        std::byte* slotDataPtr(std::uint64_t slot) noexcept;

        /***
         * @brief resolve const local process virtual pointer for `slot` inside `SlotData`
         */
        const std::byte* slotDataPtr(std::uint64_t slot) const noexcept;

        /***
         * @brief mapped base byte pointer of this `MemPool` region
         */
        std::byte* base_ { nullptr };

        /***
         * @brief pointer to `PoolHeader`
         */
        pool_header_t* header_ { nullptr };

        /***
         * @brief pointer to `FreeSlotRing` producer/consumer cursors
         */
        free_ring_header_t* ring_header_ { nullptr };

        /***
         * @brief pointer to `FreeSlotRing` cell array
         */
        free_ring_cell_t* ring_cells_ { nullptr };

        /***
         * @brief pointer to `SlotMetaTable` array
         */
        slot_meta_t* slot_meta_ { nullptr };

        /***
         * @brief pointer to `SlotData` storage base
         */
        std::byte* slot_data_ { nullptr };

        /***
         * @brief power-of-2 slot count
         */
        std::uint32_t slot_count_ { 0 };

        /***
         * @brief power-of-2 index bitmask (`slot_count_ - 1`)
         */
        std::uint64_t ring_mask_ { 0 };

        /***
         * @brief configured maximum payload byte size per slot
         */
        std::uint32_t slot_size_ { 0 };

        /***
         * @brief 64-byte-aligned byte stride between adjacent `SlotData` entries
         */
        std::uint32_t slot_stride_ { 0 };
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/mempool_impl.hpp"

#endif //! UTILS__MEMPOOL_HPP
