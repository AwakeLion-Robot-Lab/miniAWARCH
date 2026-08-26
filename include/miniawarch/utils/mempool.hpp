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

// miniAWARCH library
#include "miniawarch/utils/mpmc_queue.hpp"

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
     * @brief fixed-size cross-process reference-counted memory pool
     * @details inspired by [Intel DPDK mempool](https://dpdk-docs.readthedocs.io/en/latest/prog_guide/mempool_lib.html#mempool-library)
     */
    class MemPool {
    public:
        /***
         * @brief sentinel for an invalid/empty slot handle
         */
        static constexpr std::uint64_t invalid_slot = ~0ULL;

        /***
         * @brief pool-area magic "POOL", published LAST by the owner with a
         *        release store; a joiner that observes it is guaranteed to see
         *        a fully initialized pool
         */
        static constexpr std::uint64_t magic = 0x504F4F4CULL;

        /***
         * @brief pool-area version
         */
        static constexpr std::uint32_t version = 1;

        /***
         * @brief writer-side pin handle: which slot, at which generation
         * @details the writer holds at most one Handle at a time (its pin on
         *          the latest frame); it releases the previous one when the
         *          next frame supersedes it
         */
        struct Handle {
            std::uint64_t slot;
            std::uint64_t generation;
        };

        /***
         * @brief reader-side RAII borrow token
         * @details obtained from `borrow()`; pins the slot via refcount so the
         *          payload can be read zero-copy while the token is alive, and
         *          releases the slot on destruction. NOT copyable (two copies
         *          would double-release), movable so it can be returned from
         *          functions (e.g. inside `std::optional`).
         */
        class Borrow {
        public:
            /***
             * @brief empty borrow (default-constructed or a failed take)
             */
            Borrow() noexcept = default;

            /***
             * @brief destructor: releases the borrowed slot (no-op if empty)
             */
            ~Borrow()
            {
                release();
            }

            /***
             * @brief move constructor: transfers the pin, source becomes empty
             * @param other source borrow
             */
            Borrow(Borrow&& other) noexcept:
                pool_(other.pool_),
                slot_(other.slot_),
                generation_(other.generation_),
                size_(other.size_)
            {
                other.pool_ = nullptr;
                other.slot_ = invalid_slot;
                other.generation_ = 0;
                other.size_ = 0;
            }

            /***
             * @brief move assignment
             * @param other source borrow
             * @return reference to this
             */
            Borrow& operator=(Borrow&& other) noexcept;

            Borrow(const Borrow&) = delete;
            Borrow& operator=(const Borrow&) = delete;

            /***
             * @brief whether this is a valid borrow
             */
            explicit operator bool() const noexcept
            {
                return slot_ != invalid_slot;
            }

            /***
             * @brief slot payload (valid while the borrow is alive, zero-copy)
             * @return pointer to the slot payload in SHM, or nullptr if empty
             */
            std::byte* data() noexcept
            {
                return *this ? pool_->data(Handle { slot_, generation_ }) : nullptr;
            }

            /***
             * @brief payload size carried by the descriptor
             * @return size in bytes
             */
            std::uint64_t size() const noexcept
            {
                return size_;
            }

        private:
            /***
             * @brief construct a borrow pinning a live slot (MemPool only)
             * @param pool the pool the slot belongs to
             * @param slot slot index
             * @param generation generation captured at borrow time
             * @param size payload size carried by the descriptor
             */
            Borrow(
                MemPool* pool,
                std::uint64_t slot,
                std::uint64_t generation,
                std::uint64_t size
            ) noexcept:
                pool_(pool),
                slot_(slot),
                generation_(generation),
                size_(size)
            {}

            /***
             * @brief release the slot if this borrow is valid
             */
            void release() noexcept
            {
                if (slot_ != invalid_slot)
                    pool_->release(Handle { slot_, generation_ });
            }

            MemPool* pool_ = nullptr;
            std::uint64_t slot_ = invalid_slot;
            std::uint64_t generation_ = 0;
            std::uint64_t size_ = 0;

            friend class MemPool;
        };

        /***
         * @brief constructor: build a view onto a pool region
         * @param base pointer to a zero-initialized, 64-aligned region of at
         *             least total_size(slot_count, slot_size) bytes
         * @param slot_count slot count, must be a power of 2 and >= 2
         * @param slot_size fixed payload size in bytes, must be > 0
         * @param initialize true = owner: seed the free ring, push every slot
         *                   index, write the header and publish the magic;
         *                   false = joiner: validate the magic and attach
         *                   read-only
         * @throw std::invalid_argument bad base/slot_count/slot_size
         * @throw std::runtime_error joiner attaches to an uninitialized pool
         */
        MemPool(
            void* base,
            std::uint32_t slot_count,
            std::uint32_t slot_size,
            bool initialize = true
        );

        /***
         * @brief destructor: does NOT free memory (the region is caller-owned)
         */
        ~MemPool() = default;

        MemPool(const MemPool&) = delete;
        MemPool& operator=(const MemPool&) = delete;

        /***
         * @brief allocate a free slot (O(1), single consumer: the writer)
         * @return Handle with a fresh generation; slot == invalid_slot when the
         *         pool is full (every slot held by readers) — the caller counts
         *         the drop, not silently
         */
        Handle alloc() noexcept;

        /***
         * @brief release a handle (writer pin or reader borrow)
         * @param h handle to release
         * @note idempotent no-op on `invalid_slot` or on a stale generation
         *       (slot reused since the handle was taken — double-free guard);
         *       the holder that drops the refcount to 0 returns the slot to
         *       the free ring
         */
        void release(Handle h) noexcept;

        /***
         * @brief payload pointer of a handle
         * @param h handle
         * @return pointer to the slot payload, or nullptr for an invalid handle
         */
        std::byte* data(Handle h) noexcept;

        /***
         * @brief borrow a slot by its descriptor (zero-copy reader entry)
         * @param slot slot index from the descriptor
         * @param generation generation from the descriptor
         * @param size payload size from the descriptor
         * @return a valid Borrow pinning the slot, or an empty one when the
         *         descriptor is stale (slot reused, ABA) or already reclaimed
         * @note the caller MUST NOT call this with a slot outside [0, slot_count)
         */
        Borrow borrow(std::uint64_t slot, std::uint64_t generation, std::uint64_t size) noexcept;

        /***
         * @brief total bytes the pool region occupies
         * @param slot_count slot count (power of 2, >= 2)
         * @param slot_size fixed payload size
         * @return region size for region layout computations
         */
        static constexpr std::size_t
        total_size(std::uint32_t slot_count, std::uint32_t slot_size) noexcept;

    private:
        /***
         * @brief per-slot reference count and generation (16 bytes, wire)
         */
        struct slot_t {
            std::atomic<std::uint64_t> refcount;
            std::atomic<std::uint64_t> generation;
        };

        /***
         * @brief pool-area header (16 bytes, padded to 64 by the state block)
         */
        struct pool_header_t {
            std::atomic<std::uint64_t> magic;
            std::uint32_t version;
            std::uint32_t pad;
        };

        /***
         * @brief whether n is a power of 2 and >= 2
         */
        static constexpr bool is_pow2(std::uint32_t n) noexcept
        {
            return n >= 2 && (n & (n - 1)) == 0;
        }

        /***
         * @brief pool-area layout (bytes, relative to the 64-aligned `base`):
         *        header@0, ring state@64 (wIdx@64 rIdx@128 mask@192 cells@208),
         *        slots@slots_offset, data@data_offset
         */
        static constexpr std::size_t pool_header_size = 64; // magic|ver|pad + pad to 64
        static constexpr std::size_t ring_state_size = 144; // MpmcQueue control block

        /***
         * @brief FREE_RING cells start here (== pool_header + ring state)
         */
        static constexpr std::size_t cells_offset() noexcept
        {
            return pool_header_size + ring_state_size;
        }

        /***
         * @brief slots array start; derived from MpmcQueue::state_size so the
         *        ring cell stride is never hardcoded in two places
         */
        static constexpr std::size_t slots_offset(std::uint32_t n) noexcept
        {
            return pool_header_size + MpmcQueue<std::uint64_t>::state_size(n);
        }

        /***
         * @brief payload area start
         */
        static constexpr std::size_t data_offset(std::uint32_t n) noexcept
        {
            return slots_offset(n) + static_cast<std::size_t>(n) * sizeof(slot_t);
        }

        /***
         * @brief validate inputs and return the FREE_RING state pointer
         * @param base pool base
         * @param slot_count slot count
         * @param initialize owner/joiner mode
         * @return base + pool_header_size
         * @throw std::invalid_argument bad base/slot_count
         * @throw std::runtime_error joiner attaches to an uninitialized pool
         */
        static std::byte* ring_attach(void* base, std::uint32_t slot_count, bool initialize);

        std::byte* base_ = nullptr;
        pool_header_t* header_ = nullptr;
        MpmcQueue<std::uint64_t> ring_; // FREE_RING view
        slot_t* slots_ = nullptr;
        std::byte* data_ = nullptr;
        std::uint32_t slot_count_ = 0;
        std::uint32_t slot_size_ = 0;
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/mempool_impl.hpp"

#endif //! UTILS__MEMPOOL_HPP
