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

#ifndef IMPL__UTILS__MPMC_QUEUE_IMPL_HPP
#define IMPL__UTILS__MPMC_QUEUE_IMPL_HPP

// C++ standard library
#include <limits>
#include <new>
#include <stdexcept>
#include <type_traits>
#include <utility>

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
     * @brief constructor
     * @param capacity capacity of ring buffer, rounded up to power of 2 (must be >= 2)
     * @param alloc allocator instance rebound to internal cell storage
     * @throw std::invalid_argument capacity < 2 or rounded capacity overflows
     */
    template<typename DataT, typename Allocator>
    inline MpmcQueue<DataT, Allocator>::MpmcQueue(std::size_t capacity, const Allocator& alloc):
        mask_(roundUpPow2(capacity) - 1),
        alloc_(alloc),
        buffer_(nullptr),
        wIdx_(0),
        rIdx_(0)
    {
        static_assert(
            std::atomic<std::size_t>::is_always_lock_free,
            "MpmcQueue requires lock-free std::atomic<std::size_t>"
        );
        static_assert(
            std::is_default_constructible_v<value_t>,
            "MpmcQueue pre-constructs all ring cells at initialization"
        );

        if (capacity < 2 || mask_ == std::numeric_limits<std::size_t>::max())
            throw std::invalid_argument(
                "MpmcQueue capacity must be >= 2 and fit in a power-of-2 size_t"
            );

        const std::size_t r_capacity = mask_ + 1;
        if (r_capacity > allocator_trait::max_size(alloc_)
            || r_capacity > (std::numeric_limits<std::size_t>::max() / sizeof(cell_t)))
            throw std::invalid_argument("MpmcQueue: requested capacity too large");

        buffer_ = allocator_trait::allocate(alloc_, r_capacity);
        if (buffer_ == nullptr)
            throw std::bad_alloc();

        std::size_t constructed = 0;
        try
        {
            for (; constructed < r_capacity; ++constructed)
            {
                allocator_trait::construct(alloc_, buffer_ + constructed);
                buffer_[constructed].sequence_.store(constructed, std::memory_order_relaxed);
            }
        } catch (...)
        {
            for (std::size_t i = constructed; i > 0; --i)
                allocator_trait::destroy(alloc_, buffer_ + (i - 1));
            allocator_trait::deallocate(alloc_, buffer_, r_capacity);
            buffer_ = nullptr;
            throw;
        }
    }

    /***
     * @brief destructor
     */
    template<typename DataT, typename Allocator>
    inline MpmcQueue<DataT, Allocator>::~MpmcQueue()
    {
        if (buffer_ != nullptr)
        {
            const std::size_t capacity = mask_ + 1;
            for (std::size_t i = capacity; i > 0; --i)
                allocator_trait::destroy(alloc_, buffer_ + (i - 1));
            allocator_trait::deallocate(alloc_, buffer_, capacity);
            buffer_ = nullptr;
        }
    }

    /***
     * @brief push data into ring buffer without locking
     * @tparam U forwarding reference type assignable to value_t without throwing
     * @param data data to be pushed
     * @return true on success; false when the ring buffer is full
     */
    template<typename DataT, typename Allocator>
    template<typename U>
    inline bool MpmcQueue<DataT, Allocator>::push(U&& data) noexcept
    {
        static_assert(
            std::is_nothrow_assignable_v<value_t&, U>,
            "a throw between slot claim and sequence publish would deadlock consumers"
        );

        /* relaxed: wIdx_ is only a ticket counter; slot visibility goes through sequence_ */
        std::size_t curr_wIdx = wIdx_.load(std::memory_order_relaxed);
        cell_t* curr_cell = nullptr;

        while (true)
        {
            curr_cell = buffer_ + toPtr(curr_wIdx);

            /* acquire pairs with the previous consumer's release store on sequence_ */
            const std::size_t curr_seq = curr_cell->sequence_.load(std::memory_order_acquire);
            /* unsigned difference before signed cast avoids signed overflow across wraparound */
            const auto diff = static_cast<std::make_signed_t<std::size_t>>(curr_seq - curr_wIdx);

            if (diff == 0)
            {
                /* relaxed CAS: payload publication happens on the sequence_ release store below */
                if (wIdx_.compare_exchange_weak(
                        curr_wIdx,
                        curr_wIdx + 1,
                        std::memory_order_relaxed,
                        std::memory_order_relaxed
                    ))
                    break;
            }
            else if (diff < 0)
            {
                return false;
            }
            else
            {
                curr_wIdx = wIdx_.load(std::memory_order_relaxed);
            }
        }

        curr_cell->data_ = std::forward<U>(data);
        /* release pairs with the next consumer's acquire load on sequence_ */
        curr_cell->sequence_.store(curr_wIdx + 1, std::memory_order_release);
        return true;
    }

    /***
     * @brief pop data from ring buffer in FIFO order without locking
     * @param data pop-out data
     * @return true on success; false when the ring buffer is empty or head cell is mid-write
     */
    template<typename DataT, typename Allocator>
    inline bool MpmcQueue<DataT, Allocator>::pop(value_t& data) noexcept
    {
        static_assert(
            std::is_nothrow_move_assignable_v<value_t>,
            "a throw between slot claim and sequence publish would deadlock producers"
        );

        /* relaxed: rIdx_ is only a ticket counter; slot visibility goes through sequence_ */
        std::size_t curr_rIdx = rIdx_.load(std::memory_order_relaxed);
        cell_t* curr_cell = nullptr;

        while (true)
        {
            curr_cell = buffer_ + toPtr(curr_rIdx);

            /* acquire pairs with the producer's release store on sequence_ */
            const std::size_t curr_seq = curr_cell->sequence_.load(std::memory_order_acquire);
            /* unsigned difference before signed cast avoids signed overflow across wraparound */
            const auto diff =
                static_cast<std::make_signed_t<std::size_t>>(curr_seq - (curr_rIdx + 1));

            if (diff == 0)
            {
                /* relaxed CAS: slot reclamation happens on the sequence_ release store below */
                if (rIdx_.compare_exchange_weak(
                        curr_rIdx,
                        curr_rIdx + 1,
                        std::memory_order_relaxed,
                        std::memory_order_relaxed
                    ))
                    break;
            }
            else if (diff < 0)
            {
                return false;
            }
            else
            {
                curr_rIdx = rIdx_.load(std::memory_order_relaxed);
            }
        }

        data = std::move(curr_cell->data_);
        /* release pairs with the next-lap producer's acquire load on sequence_ */
        curr_cell->sequence_.store(curr_rIdx + mask_ + 1, std::memory_order_release);
        return true;
    }

    /***
     * @brief get rounded power-of-2 capacity of ring buffer
     * @retval capacity of ring buffer
     */
    template<typename DataT, typename Allocator>
    inline std::size_t MpmcQueue<DataT, Allocator>::getCapacity() const noexcept
    {
        return mask_ + 1;
    }

    /***
     * @brief get approximate number of used slots in ring buffer
     * @retval clamped used slot count in [0, getCapacity()]
     */
    template<typename DataT, typename Allocator>
    inline std::size_t MpmcQueue<DataT, Allocator>::getSize() const noexcept
    {
        /* relaxed loads may observe skewed indices; clamp signed diff to [0, capacity] */
        const std::size_t curr_rIdx = rIdx_.load(std::memory_order_relaxed);
        const std::size_t curr_wIdx = wIdx_.load(std::memory_order_relaxed);
        const auto diff = static_cast<std::make_signed_t<std::size_t>>(curr_wIdx - curr_rIdx);
        if (diff <= 0)
            return 0;

        const std::size_t used = static_cast<std::size_t>(diff);
        const std::size_t capacity = mask_ + 1;
        return used > capacity ? capacity : used;
    }

    /***
     * @brief get approximate number of free slots in ring buffer
     * @retval clamped remaining slot count in [0, getCapacity()]
     */
    template<typename DataT, typename Allocator>
    inline std::size_t MpmcQueue<DataT, Allocator>::getRestSize() const noexcept
    {
        return (mask_ + 1) - getSize();
    }

    /***
     * @brief get monotonic write position
     * @retval current write ticket index
     */
    template<typename DataT, typename Allocator>
    inline std::size_t MpmcQueue<DataT, Allocator>::getWritePosition() const noexcept
    {
        /* relaxed: exposes monotonic ticket counter without payload synchronization */
        return wIdx_.load(std::memory_order_relaxed);
    }

    /***
     * @brief round up to power of 2
     * @param num input number
     * @return rounded power-of-2 value, or 0 on overflow / zero input
     */
    template<typename DataT, typename Allocator>
    inline constexpr std::size_t MpmcQueue<DataT, Allocator>::roundUpPow2(std::size_t num) noexcept
    {
        static_assert(
            sizeof(std::size_t) == 4 || sizeof(std::size_t) == 8,
            "roundUpPow2 supports 32-bit and 64-bit std::size_t"
        );

        if (num == 0)
            return 0;

        --num;
        num |= num >> 1;
        num |= num >> 2;
        num |= num >> 4;
        num |= num >> 8;
        num |= num >> 16;
        if constexpr (sizeof(std::size_t) > 4)
            num |= num >> 32;
        return num + 1;
    }

    /***
     * @brief map monotonic ticket index to physical ring slot index
     * @param idx monotonic index
     * @return slot offset in [0, mask_]
     */
    template<typename DataT, typename Allocator>
    inline std::size_t MpmcQueue<DataT, Allocator>::toPtr(std::size_t idx) const noexcept
    {
        return idx & mask_;
    }

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__MPMC_QUEUE_IMPL_HPP
