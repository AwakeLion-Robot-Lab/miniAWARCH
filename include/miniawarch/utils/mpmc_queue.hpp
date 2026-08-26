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
#include <cstdint>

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
     * @brief lock-free bounded MPMC queue living on caller-owned storage
     * @tparam DataT the type of the data
     * @details fundamental structure inspired by [Vyukov's MPMCQueue](https://www.1024cores.net/home/lock-free-algorithms/queues/bounded-mpmc-queue)
     */
    template<typename DataT>
    class MpmcQueue {
    public:
        /***
         * @brief the type of the data
         */
        using value_t = DataT;

        /***
         * @brief constructor: build a view onto external storage
         * @param state pointer to at least state_size(capacity) bytes of storage
         * @param capacity capacity, rounded up to a power of 2, must be >= 2
         * @param initialize true = owner: write the mask, zero the indexes and
         *                   seed every cell sequence; false = joiner: attach to
         *                   an already-initialized state, read the mask and
         *                   write nothing
         * @throw std::invalid_argument null state, capacity < 2, or capacity
         *        overflow
         * @note the owner's initialization is published through an outer barrier
         *       (the MemPool magic + release fence); a joiner must only attach
         *       after that barrier has been observed
         */
        MpmcQueue(void* state, std::size_t capacity, bool initialize);

        MpmcQueue(const MpmcQueue&) = delete;
        MpmcQueue& operator=(const MpmcQueue&) = delete;

        /***
         * @brief push data into the queue
         * @tparam U forwarding reference type of `DataT`
         * @param data data to be pushed
         * @return true on success; false when the queue is full (data dropped)
         * @note `DataT` must be noexcept-assignable: a throw between slot claim
         *       and sequence publish would deadlock the queue
         */
        template<typename U>
        bool push(U&& data) noexcept;

        /***
         * @brief pop data out of the queue, FIFO
         * @param data pop-out data
         * @return true on success; false only when the queue is truly empty.
         *         A head cell whose producer has claimed it but not yet
         *         published its sequence (mid-write) is retried rather than
         *         reported as empty.
         */
        bool pop(DataT& data) noexcept;

        /***
         * @brief get the used size of the queue
         * @retval number of pending elements
         */
        std::size_t size() const noexcept;

        /***
         * @brief external storage size required for a given capacity
         * @param capacity capacity
         * @return number of bytes `state` must provide
         */
        static constexpr std::size_t state_size(std::size_t capacity) noexcept;

    private:
        /***
         * @brief cell structure: per-cell state sequence + payload
         * @details sequence is a monotonic counter encoding the cell state:
         *          (1) == index: ready for write
         *          (2) == index + 1: written, ready for read
         *          (3) == index + mask + 1: released by a pop, ready for the
         *          next round
         */
        struct cell_t {
            std::atomic<std::uint64_t> sequence_;
            DataT data_;
        };

        /***
         * @brief ring cells (into `state` + control size)
         */
        cell_t* cells_ = nullptr;

        /***
         * @brief atomic write index (into `state`, first cache line)
         */
        std::atomic<std::uint64_t>* wIdx_ = nullptr;

        /***
         * @brief atomic read index (into `state`, a separate cache line)
         */
        std::atomic<std::uint64_t>* rIdx_ = nullptr;

        /***
         * @brief capacity mask for fast modulo operation
         */
        std::uint64_t mask_ = 0;

        /***
         * @brief round up to power of 2
         * @param num input number
         * @return rounded number; 0 when the rounding overflowed
         */
        static constexpr std::size_t round_up_pow2(std::size_t num) noexcept;
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/mpmc_queue_impl.hpp"

#endif //! UTILS__MPMC_QUEUE_HPP
