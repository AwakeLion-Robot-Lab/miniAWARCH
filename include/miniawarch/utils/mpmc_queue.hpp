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

#ifndef UTILS__MPMC_QUEUE_HPP
#define UTILS__MPMC_QUEUE_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <memory>

/***
 * @brief miniAWARCH, a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief miniawarch utilities
 */
namespace utils {
    /***
     * @brief lock-free bounded MPMC ring buffer with customizable allocator
     * @tparam DataT data type
     * @tparam Allocator allocator type
     * @details inspired by [Vyukov's MPMCQueue](https://www.1024cores.net/home/lock-free-algorithms/queues/bounded-mpmc-queue)
     *          and Linux kfifo
     */
    template<typename DataT, typename Allocator = std::allocator<DataT>>
    class MpmcQueue {
    public:
        /***
         * @brief element value type
         */
        using value_t = DataT;

        /***
         * @brief constructor
         * @param capacity capacity of ring buffer, rounded up to power of 2 (must be >= 2)
         * @param alloc allocator instance rebound to internal cell storage
         * @throw std::invalid_argument capacity < 2 or rounded capacity overflows
         */
        explicit MpmcQueue(std::size_t capacity, const Allocator& alloc = Allocator());

        /***
         * @brief destructor
         */
        ~MpmcQueue();

        /***
         * @brief disable copying
         */
        MpmcQueue(const MpmcQueue&) = delete;

        /***
         * @brief disable copy assignment
         */
        MpmcQueue& operator=(const MpmcQueue&) = delete;

        /***
         * @brief push data into ring buffer without locking
         * @tparam U forwarding reference type assignable to value_t without throwing
         * @param data data to be pushed
         * @return true on success; false when the ring buffer is full
         */
        template<typename U = value_t>
        bool push(U&& data) noexcept;

        /***
         * @brief pop data from ring buffer in FIFO order without locking
         * @param data pop-out data
         * @return true on success; false when the ring buffer is empty or head cell is mid-write
         */
        bool pop(value_t& data) noexcept;

        /***
         * @brief get rounded power-of-2 capacity of ring buffer
         * @retval capacity of ring buffer
         */
        std::size_t getCapacity() const noexcept;

        /***
         * @brief get approximate number of used slots in ring buffer
         * @retval clamped used slot count in [0, getCapacity()]
         */
        std::size_t getSize() const noexcept;

        /***
         * @brief get approximate number of free slots in ring buffer
         * @retval clamped remaining slot count in [0, getCapacity()]
         */
        std::size_t getRestSize() const noexcept;

        /***
         * @brief get monotonic write position
         * @retval current write ticket index
         */
        std::size_t getWritePosition() const noexcept;

    private:
        /***
         * @brief per-slot sequence counter and payload
         * @details sequence_ encodes slot state relative to ticket index:
         *          (1) sequence_ == wIdx: slot ready for write
         *          (2) sequence_ == rIdx + 1: written, ready for read
         *          (3) sequence_ == rIdx + mask_ + 1: released for next lap
         */
        struct cell_t {
            std::atomic<std::size_t> sequence_;
            value_t data_;
        };

        /***
         * @brief rebound allocator and traits for internal cell storage
         */
        using allocator_type =
            typename std::allocator_traits<Allocator>::template rebind_alloc<cell_t>;
        using allocator_trait = std::allocator_traits<allocator_type>;

        /***
         * @brief capacity mask for power-of-2 modulo indexing (read-only after construction)
         */
        const std::size_t mask_;

        /***
         * @brief allocator managing cell storage
         */
        allocator_type alloc_;

        /***
         * @brief array of ring buffer cells
         */
        cell_t* buffer_;

        /***
         * @brief atomic monotonic write index
         * @details isolated onto its own 64-byte cache line to avoid false sharing
         */
        alignas(64) std::atomic<std::size_t> wIdx_;

        /***
         * @brief atomic monotonic read index
         * @details isolated onto its own 64-byte cache line to avoid false sharing
         */
        alignas(64) std::atomic<std::size_t> rIdx_;

        /***
         * @brief round up to power of 2
         * @param num input number
         * @return rounded power-of-2 value, or 0 on overflow / zero input
         */
        static constexpr std::size_t roundUpPow2(std::size_t num) noexcept;

        /***
         * @brief map monotonic ticket index to physical ring slot index
         * @param idx monotonic index
         * @return slot offset in [0, mask_]
         */
        std::size_t toPtr(std::size_t idx) const noexcept;
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/mpmc_queue_impl.hpp"

#endif //! UTILS__MPMC_QUEUE_HPP
