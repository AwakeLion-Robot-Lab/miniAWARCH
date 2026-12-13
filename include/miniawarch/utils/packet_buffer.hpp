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
#include <memory>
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
     * @brief single-writer multi-reader shared-memory packet buffer view
     * @details pairs a 192-byte three-cache-line `ControlBlock`, an adjacent `MemPool`, and a
     *          trailing `slot_count`-slot seqlock descriptor ring. Writers retain an elastic FIFO
     *          history of up to `slot_count - 1` committed slots (shedding oldest unreferenced
     *          history down to the latest committed frame under pool pressure so publishing stays
     *          non-blocking), supporting both O(1) latest-frame and bounded sequential readers.
     *          All handles must be destroyed before the `PacketBuffer` view and its backing
     *          mapping.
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
        static constexpr std::uint32_t kVersion = 4;

        /***
         * @brief construct a local `PacketBuffer` view over caller-provided 64-byte-aligned memory
         * @param base pointer to a 64-byte-aligned memory region
         * @param region_bytes available byte length of the region
         * @param slot_count pool slot count (power of 2 and `>= 2`)
         * @param slot_size maximum payload bytes per slot (`> 0`)
         * @param initialize `true` initializes control metadata and backing `MemPool`;
         *                   `false` validates backing `MemPool` and control metadata
         * @param reader_owner_id optional explicit reader owner index in `[0, MemPool::kMaxReaderOwners)`
         * @throw std::invalid_argument null or misaligned base, invalid counts, or insufficient
         *                              region size
         * @throw std::runtime_error uninitialized or layout-mismatched region when attaching
         */
        PacketBuffer(
            void* base,
            std::size_t region_bytes,
            std::uint32_t slot_count,
            std::uint32_t slot_size,
            bool initialize = true,
            std::uint32_t reader_owner_id = MemPool::kInvalidOwnerId
        );

        /***
         * @brief release all retained writer pins before destroying `pool_`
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
         * @brief publish a filled `WriteHandle` slice and retain it in the history window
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
        [[nodiscard]] std::optional<ReadHandle> tryAcquire(
            std::uint64_t* out_position = nullptr
        ) noexcept;

        /***
         * @brief acquire the latest committed frame newer than `cursor` and advance `cursor`
         * @param cursor caller-maintained next expected 0-based commit sequence; updated on success
         * @param out_missed optional output receiving skipped commits between `cursor` and the
         *                   acquired frame
         * @return `ReadHandle` pinning the latest frame, or `std::nullopt` when caught up or
         *         concurrently recycled
         */
        [[nodiscard]] std::optional<ReadHandle>
        tryAcquireLatest(std::uint64_t& cursor, std::uint64_t* out_missed = nullptr) noexcept;

        /***
         * @brief acquire the oldest still-retained frame at or after `cursor` in FIFO order
         * @param cursor caller-maintained next expected 0-based commit sequence; updated on success
         * @param out_missed optional output receiving overwritten or evicted commits skipped
         * @return `ReadHandle` pinning the next available frame, or `std::nullopt` when caught up
         *         or no retained frame could be acquired
         */
        [[nodiscard]] std::optional<ReadHandle>
        tryAcquireSequential(std::uint64_t& cursor, std::uint64_t* out_missed = nullptr) noexcept;

        /***
         * @brief get maximum number of historical frames the writer can retain (`slotCount() - 1`)
         * @details concurrent zero-copy reader pins may cause the writer to shed oldest unpinned
         *          history down to `1` (the latest committed frame) so publishing remains
         *          non-blocking
         * @return upper bound on retained history frames
         */
        [[nodiscard]] std::uint32_t maxRetainedCount() const noexcept;

        /***
         * @brief install optional `ReadHandle` backing-lifetime callbacks on the underlying pool
         * @param ctx opaque caller context
         * @param retain_fn callback invoked on successful handle borrow
         * @param release_fn callback invoked after handle slot release completes
         */
        void setLifetimeHooks(
            void* ctx,
            MemPool::LifetimeHookFn retain_fn,
            MemPool::LifetimeHookFn release_fn
        ) noexcept;

        /***
         * @brief idempotently clear all pool slot pins held by a terminated reader `owner_id`
         * @param owner_id reader owner index in `[0, MemPool::kMaxReaderOwners)`
         * @return count of pin bits cleared and slots freed
         */
        MemPool::ReclaimOwnerResult reclaimOwner(std::uint32_t owner_id) noexcept;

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
         * @brief compute total byte size for the control block, pool, and descriptor ring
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
             * @brief cache line 1: monotonic descriptor ring publish cursor
             */
            alignas(kCacheLineSize) std::atomic<std::uint64_t> head;
            std::uint8_t reserved1[56];

            /***
             * @brief cache line 2: isolated drop counter
             */
            alignas(kCacheLineSize) std::atomic<std::uint64_t> dropped;
        };

        /***
         * @brief atomic wire descriptor cell inside the trailing descriptor ring
         */
        struct atomic_descriptor_t {
            std::atomic<std::uint64_t> slot;
            std::atomic<std::uint64_t> generation;
            std::atomic<std::uint64_t> slice;
        };

        /***
         * @brief compute 64-byte-aligned byte offset of the descriptor ring sequence array
         */
        static constexpr std::size_t
        descSeqOffset(std::uint32_t slot_count, std::uint32_t slot_size) noexcept;

        /***
         * @brief compute byte offset of the descriptor ring payload array
         */
        static constexpr std::size_t
        descDataOffset(std::uint32_t slot_count, std::uint32_t slot_size) noexcept;

        /***
         * @brief pack 32-bit slice offset and 32-bit valid byte size into one 64-bit word
         */
        static constexpr std::uint64_t packSlice(std::uint32_t offset, std::uint32_t size) noexcept;

        /***
         * @brief extract 32-bit slice offset from packed slice word
         */
        static constexpr std::uint32_t unpackOffset(std::uint64_t slice) noexcept;

        /***
         * @brief extract 32-bit valid payload size from packed slice word
         */
        static constexpr std::uint32_t unpackSize(std::uint64_t slice) noexcept;

        /***
         * @brief load a relaxed descriptor snapshot from descriptor ring slot `idx`
         */
        [[nodiscard]] Descriptor loadDescriptor(std::size_t idx) const noexcept;

        [[nodiscard]] std::optional<ReadHandle>
        acquireFrame(bool latest, std::uint64_t& cursor, std::uint64_t* out_missed) noexcept;

        /***
         * @brief release the oldest writer-retained history handle
         */
        void popOldestRetained() noexcept;

        /***
         * @brief append a newly committed handle to the writer's elastic history window
         */
        void pushRetained(WriteHandle&& handle) noexcept;

        /***
         * @brief mapped pointer to `ControlBlock`
         */
        control_block_t* ctrl_ { nullptr };

        /***
         * @brief mapped pointer to descriptor ring sequence array (`slot_count` entries)
         */
        std::atomic<std::uint64_t>* ring_seq_ { nullptr };

        /***
         * @brief mapped pointer to descriptor ring payload array (`slot_count` entries)
         */
        atomic_descriptor_t* ring_desc_ { nullptr };

        /***
         * @brief descriptor ring index bitmask (`slot_count - 1`)
         */
        std::uint64_t mask_ { 0 };

        static std::byte* prepareRegion(
            void* base,
            std::size_t bytes,
            std::uint32_t count,
            std::uint32_t size,
            bool initialize
        );

        // The retained handles must be destroyed before their backing pool.
        MemPool pool_;

        /***
         * @brief elastic FIFO ring of writer-pinned committed handles (up to `slot_count - 1`)
         */
        std::unique_ptr<WriteHandle[]> retained_ {};

        /***
         * @brief capacity of `retained_` (`slot_count - 1` for writer, `0` for reader)
         */
        std::size_t max_retained_ { 0 };

        /***
         * @brief index of oldest handle inside `retained_`
         */
        std::size_t retained_head_ { 0 };

        /***
         * @brief current number of writer-pinned handles in `retained_`
         */
        std::size_t retained_count_ { 0 };

        /***
         * @brief local monotonic seqlock write sequence position
         */
        std::uint64_t pos_ { 0 };
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/packet_buffer_impl.hpp"

#endif //! UTILS__PACKET_BUFFER_HPP
