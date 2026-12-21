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
#include <memory>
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
     * @brief fixed-layout cross-process owner-tracked shared-memory pool view
     * @details lays out four contiguous 64-byte-aligned sections inside caller-provided
     *          memory: `PoolHeader`, cache-line-isolated `FreeAllocRing`, cache-line-isolated
     *          `SlotMetaTable` (each storing a monotonic 48-bit `generation` and a single
     *          64-bit `owners` bitmask covering the writer plus up to 62 reader owners), and
     *          64-byte-strided `SlotData`. Reader release and dead-owner cleanup operate on
     *          one atomic ownership bitmask. Optional lifetime hooks allow callers (such as reconnecting
     *          subscribers) to keep backing mappings alive until the final `ReadHandle` drops.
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
        static constexpr std::uint32_t kVersion = 3;

        /***
         * @brief maximum concurrent registered reader owners tracked per pool (`0..61`)
         */
        static constexpr std::uint32_t kMaxReaderOwners = 62;

        /***
         * @brief sentinel indicating automatic or unassigned reader owner slot
         */
        static constexpr std::uint32_t kInvalidOwnerId = ~0U;

        /***
         * @brief maximum local in-process handles pinning the same slot simultaneously
         */
        static constexpr std::uint32_t kMaxRefCount = 0xFFFFU;

        /***
         * @brief callback type for optional external backing-lifetime tracking on `ReadHandle`
         */
        using LifetimeHookFn = void (*)(void*) noexcept;

        /***
         * @brief telemetry returned by idempotent `clearOwner()`
         */
        struct ClearOwnerResult {
            /***
             * @brief number of slots from which the target owner's pin bit was cleared
             */
            std::size_t cleared_pins { 0 };

            /***
             * @brief number of slots that transitioned to completely free (`owners == 0`)
             */
            std::size_t freed_slots { 0 };
        };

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
            [[nodiscard]] std::byte* getData() noexcept;

            /***
             * @brief get read-only pointer to slot payload in the calling process address space
             * @return const pointer to payload bytes, or `nullptr` if empty
             */
            [[nodiscard]] const std::byte* getData() const noexcept;

            /***
             * @brief reinterpret writable slot payload as an implicit-lifetime object
             * @tparam T trivially copyable type (`alignof(T) <= 64`)
             * @return typed pointer, or `nullptr` if empty, misaligned, or `sizeof(T) >
             *         getCapacity()`
             */
            template<typename T>
            [[nodiscard]] T* as() noexcept;

            /***
             * @brief reinterpret slot payload as a read-only implicit-lifetime object
             * @tparam T trivially copyable type (`alignof(T) <= 64`)
             * @return const pointer, or `nullptr` if empty, misaligned, or `sizeof(T) >
             *         getCapacity()`
             */
            template<typename T>
            [[nodiscard]] const T* as() const noexcept;

            /***
             * @brief get maximum writable payload capacity in bytes
             * @return slot payload size in bytes, or `0` if empty
             */
            [[nodiscard]] std::size_t getCapacity() const noexcept;

            /***
             * @brief get slot index within the pool
             * @return slot index, or `kInvalidSlot` if empty
             */
            [[nodiscard]] std::uint64_t getSlot() const noexcept;

            /***
             * @brief get slot generation captured at allocation
             * @return non-zero generation, or `0` if empty
             */
            [[nodiscard]] std::uint64_t getGeneration() const noexcept;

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
         * @details move-only handle; decrements local handle count on destruction and clears
         *          this subscriber's ownership bit in `slot_meta_t::owners` when transitioning
         *          from `1` to `0`. Must not outlive its originating `MemPool` view.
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
             * @return const pointer to payload slice bytes (`slot_base + getOffset()`), or
             *         `nullptr`
             */
            [[nodiscard]] const std::byte* getData() const noexcept;

            /***
             * @brief reinterpret pinned payload as a read-only implicit-lifetime object
             * @tparam T trivially copyable type (`alignof(T) <= 64`)
             * @return const pointer, or `nullptr` if empty, misaligned, or `sizeof(T) > getSize()`
             */
            template<typename T>
            [[nodiscard]] const T* as() const noexcept;

            /***
             * @brief get valid payload byte length carried by the descriptor
             * @return payload size in bytes, or `0` if empty
             */
            [[nodiscard]] std::size_t getSize() const noexcept;

            /***
             * @brief get byte offset from the start of the slot to the valid payload slice
             * @return byte offset (`0` for left-aligned raw slots), or `0` if empty
             */
            [[nodiscard]] std::size_t getOffset() const noexcept;

            /***
             * @brief get pinned slot index within the pool
             * @return slot index, or `kInvalidSlot` if empty
             */
            [[nodiscard]] std::uint64_t getSlot() const noexcept;

            /***
             * @brief get generation pinned by this handle
             * @return non-zero generation, or `0` if empty
             */
            [[nodiscard]] std::uint64_t getGeneration() const noexcept;

            /***
             * @brief get total slot count of the originating memory pool
             * @return pool slot count, or `0` if empty
             */
            [[nodiscard]] std::uint32_t getPoolSlotCount() const noexcept;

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
         * @param initialize `true` initializes header and slot table and publishes `kMagic`;
         *                   `false` validates `kMagic` and layout fields
         * @param sub_owner_id subscriber owner index in `[0, kMaxReaderOwners)` allocated from
         *                     `TopicHeader` (via `TopicHeader::active_sub` and OFD byte lock), or
         *                     `kInvalidOwnerId` to auto-allocate from `PoolHeader::owner_mask`
         *                     when `MemPool` is used standalone
         * @throw std::invalid_argument null or misaligned base, invalid counts, invalid owner id,
         *                              or insufficient region size
         * @throw std::runtime_error uninitialized/mismatched region or exhausted reader owner
         *                           slots when attaching
         */
        MemPool(
            void* base,
            std::size_t region_size,
            std::uint32_t slot_count,
            std::uint32_t slot_size,
            bool initialize = true,
            std::uint32_t sub_owner_id = kInvalidOwnerId
        );

        /***
         * @brief destructor releasing any auto-allocated subscriber owner bit
         */
        ~MemPool();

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
         * @return an exclusive writer handle, or `std::nullopt` when no slot is available
         */
        [[nodiscard]] std::optional<WriteHandle> tryAlloc() noexcept;

        /***
         * @brief pin an active slot slice by descriptor for zero-copy reading
         * @param slot slot index from descriptor
         * @param generation expected generation from descriptor
         * @param size valid payload byte length (`> 0`)
         * @param offset byte offset from slot start (`offset + size <= getSlotSize()`)
         * @return a pinned slice, or `std::nullopt` on a stale descriptor or contention
         */
        [[nodiscard]] std::optional<ReadHandle> tryAcquire(
            std::uint64_t slot,
            std::uint64_t generation,
            std::size_t size,
            std::size_t offset = 0
        ) noexcept;

        /***
         * @brief install optional process-local lifetime hooks invoked when `ReadHandle`s are
         *        created and destroyed (must be installed before issuing any `ReadHandle`)
         * @param ctx opaque caller context passed to `acquire_fn` and `release_fn`
         * @param acquire_fn callback invoked on successful `tryAcquire()`
         * @param release_fn callback invoked after `ReadHandle` finishes releasing its slot pin
         */
        void
        setLifetimeHooks(void* ctx, LifetimeHookFn acquire_fn, LifetimeHookFn release_fn) noexcept;

        /***
         * @brief idempotently clear all slot pins held by a terminated reader `owner_id`
         * @param owner_id reader owner index in `[0, kMaxReaderOwners)`
         * @return count of pin bits cleared and slots freed (`owners == 0`)
         */
        ClearOwnerResult clearOwner(std::uint32_t owner_id) noexcept;

        /***
         * @brief get configured slot count
         * @return slot count
         */
        [[nodiscard]] std::uint32_t getSlotCount() const noexcept;

        /***
         * @brief get configured maximum payload size per slot in bytes
         * @return payload size in bytes
         */
        [[nodiscard]] std::uint32_t getSlotSize() const noexcept;

        /***
         * @brief get 64-byte-aligned payload stride per slot in bytes
         * @return aligned stride in bytes
         */
        [[nodiscard]] std::uint32_t getSlotStride() const noexcept;

        /***
         * @brief compute total byte size required for a `MemPool` region
         * @param slot_count number of slots (power of 2 and `>= 2`)
         * @param slot_size maximum payload bytes per slot (`> 0`)
         * @return total bytes required, or `0` on invalid input or arithmetic overflow
         */
        [[nodiscard]] static constexpr std::size_t
        getTotalSize(std::uint32_t slot_count, std::uint32_t slot_size) noexcept;

        /***
         * @brief compute 64-byte-aligned stride for a slot payload size
         * @param slot_size payload size in bytes
         * @return aligned stride, or `0` on zero input or overflow
         */
        [[nodiscard]] static constexpr std::uint32_t getAlignedSlotStride(
            std::uint32_t slot_size
        ) noexcept;

    private:
        friend class PacketBuffer;

        [[nodiscard]] std::optional<WriteHandle> tryAllocSlot(std::uint64_t slot) noexcept;
        [[nodiscard]] bool isSlotInUse(std::uint64_t slot, std::uint64_t generation) const noexcept;

        /***
         * @brief ownership bit constants inside 64-bit `slot_meta_t::owners`
         */
        static constexpr std::uint64_t kWriterOwnerBit = 1ULL << 0;
        static constexpr std::uint64_t kAllocatingBit = 1ULL << 63;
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
            std::atomic<std::uint64_t> owner_mask;
            std::uint8_t reserved[24];
        };

        /***
         * @brief cache-line-isolated allocator scan start index
         */
        struct alignas(kCacheLineSize) free_alloc_ring_t {
            std::atomic<std::uint64_t> idx;
            std::uint8_t reserved[56];
        };

        /***
         * @brief cache-line-isolated per-slot generation and single-word atomic owner bitmask
         */
        struct alignas(kCacheLineSize) slot_meta_t {
            std::atomic<std::uint64_t> generation;
            std::atomic<std::uint64_t> owners;
            std::uint8_t reserved[48];
        };

        // A nonzero generation with count zero marks a first pin or last release in progress.
        static constexpr unsigned kLocalCountBits = 16;

        /***
         * @brief map reader owner index `owner_id` (`0..61`) to its unique bit in `owners`
         */
        static constexpr std::uint64_t ownerBit(std::uint32_t owner_id) noexcept;

        /***
         * @brief advance 48-bit generation while skipping sentinel value `0`
         */
        static constexpr std::uint64_t nextGeneration(std::uint64_t generation) noexcept;

        /***
         * @brief byte offset of `FreeAllocRing`
         */
        static constexpr std::size_t kFreeAllocRingOffset = sizeof(pool_header_t);

        /***
         * @brief byte offset of 64-byte-aligned `SlotMetaTable`
         */
        static constexpr std::size_t kSlotMetaOffset =
            kFreeAllocRingOffset + sizeof(free_alloc_ring_t);

        /***
         * @brief byte offset of 64-byte-aligned `SlotData`
         */
        static constexpr std::size_t slotDataOffset(std::uint32_t slot_count) noexcept;

        /***
         * @brief auto-allocate an unused standalone subscriber owner bit from `PoolHeader::owner_mask`
         */
        [[nodiscard]] std::uint32_t autoAllocSubId() noexcept;

        /***
         * @brief ensure this local view has an assigned subscriber owner bit before `tryAcquire()`
         */
        [[nodiscard]] std::uint32_t ensureSubOwnerId() noexcept;

        /***
         * @brief clear writer ownership bit on `(slot, generation)`
         */
        void releaseWriteSlot(std::uint64_t slot, std::uint64_t generation) noexcept;

        /***
         * @brief decrement local pin count, clear reader bit on `1 -> 0`, then invoke release hook
         */
        void releaseReadSlot(std::uint64_t slot, std::uint64_t generation) noexcept;

        /***
         * @brief resolve local process virtual pointer for `slot` inside `SlotData`
         */
        std::byte* slotDataPtr(std::uint64_t slot) noexcept;

        /***
         * @brief resolve const local process virtual pointer for `slot` inside `SlotData`
         */
        const std::byte* slotDataPtr(std::uint64_t slot) const noexcept;

        /***
         * @brief pointer to `PoolHeader`
         */
        pool_header_t* header_ { nullptr };

        /***
         * @brief pointer to `FreeAllocRing`
         */
        free_alloc_ring_t* free_alloc_ring_ { nullptr };

        /***
         * @brief pointer to `SlotMetaTable` array
         */
        slot_meta_t* slot_meta_ { nullptr };

        /***
         * @brief pointer to `SlotData` storage base
         */
        std::byte* slot_data_ { nullptr };

        /***
         * @brief per-view local handle tracking (`WriteHandle` and `ReadHandle`)
         * @details `MemPool` issues two local handle kinds: `WriteHandle` and `ReadHandle`.
         *          Each `WriteHandle` has exclusive writer ownership of a slot and toggles
         *          `kWriterOwnerBit` directly without touching this table. This array tracks
         *          local `ReadHandle` borrows per slot, packing a 48-bit generation in the upper
         *          bits and a 16-bit local `ReadHandle` count in the lower bits so `0 -> 1` sets
         *          and `1 -> 0` clears the shared subscriber ownership bit.
         */
        std::unique_ptr<std::atomic<std::uint64_t>[]> local_handles_ {};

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

        /***
         * @brief subscriber owner index in `[0, kMaxReaderOwners)` (allocated from `TopicHeader`
         *        or auto-allocated from `PoolHeader::owner_mask`), or `kInvalidOwnerId`
         */
        std::atomic<std::uint32_t> sub_owner_id_ { kInvalidOwnerId };

        /***
         * @brief whether destructor must release `sub_owner_id_` back to `PoolHeader::owner_mask`
         */
        bool auto_allocated_sub_en_ { false };

        /***
         * @brief opaque context for optional `ReadHandle` backing-lifetime callbacks
         */
        void* lifetime_ctx_ { nullptr };

        /***
         * @brief optional callback invoked when a `ReadHandle` is acquired
         */
        LifetimeHookFn acquire_hook_ { nullptr };

        /***
         * @brief optional callback invoked after a `ReadHandle` releases its slot pin
         */
        LifetimeHookFn release_hook_ { nullptr };
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/mempool_impl.hpp"

#endif //! UTILS__MEMPOOL_HPP
