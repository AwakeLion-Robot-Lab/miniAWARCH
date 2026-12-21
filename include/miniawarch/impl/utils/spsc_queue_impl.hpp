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

#ifndef IMPL__UTILS__SPSC_QUEUE_IMPL_HPP
#define IMPL__UTILS__SPSC_QUEUE_IMPL_HPP

// C++ standard library
#include <limits>
#include <new>
#include <stdexcept>
#include <utility>

// miniAWARCH library
#include "miniawarch/utils/spsc_queue.hpp"

namespace miniawarch {
namespace utils {
    /***
     * @brief constructor
     * @param capacity capacity of queue
     * @throw std::invalid_argument capacity < 2 or too large
     */
    template<typename DataT>
    inline SpscQueue<DataT>::SpscQueue(std::size_t capacity):
        buffer_(nullptr),
        wIdx_(0),
        rIdx_(0),
        mask_(roundUpPow2(capacity) - 1)
    {
        /* roundUpPow2() returns 0 on overflow, underflowing mask_ to SIZE_MAX */
        if (capacity < 2 || mask_ == std::numeric_limits<std::size_t>::max())
            throw std::invalid_argument(
                "SpscQueue capacity must be >= 2 and fit in a power-of-2 size_t"
            );

        const std::size_t r_capacity = mask_ + 1;
        const std::size_t e_size = sizeof(DataT);
        if (r_capacity > (std::numeric_limits<std::size_t>::max() / e_size))
            throw std::invalid_argument("requested capacity too large!");

        /* allocate buffer */
        buffer_ = new std::aligned_storage_t<sizeof(DataT), alignof(DataT)>[r_capacity];
    }

    /***
     * @brief destructor
     */
    template<typename DataT>
    inline SpscQueue<DataT>::~SpscQueue()
    {
        /* destroy all remaining data */
        const std::size_t curr_wIdx = wIdx_.load(std::memory_order_relaxed);
        const std::size_t curr_rIdx = rIdx_.load(std::memory_order_relaxed);
        if (curr_wIdx >= curr_rIdx)
        {
            for (std::size_t i = curr_rIdx; i < curr_wIdx; ++i)
                std::launder(reinterpret_cast<DataT*>(buffer_ + i))->~DataT();
        }
        else
        {
            for (std::size_t i = curr_rIdx; i <= mask_; ++i)
                std::launder(reinterpret_cast<DataT*>(buffer_ + i))->~DataT();
            for (std::size_t i = 0; i < curr_wIdx; ++i)
                std::launder(reinterpret_cast<DataT*>(buffer_ + i))->~DataT();
        }
        /* deallocate buffer */
        delete[] buffer_;
    }

    /***
     * @brief get the available size of the queue
     * @return the available size of the queue
     */
    template<typename DataT>
    inline std::size_t SpscQueue<DataT>::getSize() const noexcept
    {
        const std::size_t curr_wIdx = wIdx_.load(std::memory_order_acquire);
        const std::size_t curr_rIdx = rIdx_.load(std::memory_order_acquire);
        return (curr_wIdx >= curr_rIdx) ? (curr_wIdx - curr_rIdx)
                                        : (mask_ + 1 - (curr_rIdx - curr_wIdx));
    }

    /***
     * @brief push an element into the queue
     * @tparam Args universal reference types of `DataT`
     * @param args element which wait to push
     * @return true on success; false when the queue is full
     */
    template<typename DataT>
    template<typename... Args>
    inline bool SpscQueue<DataT>::push(Args&&... args)
    {
        const std::size_t curr_wIdx = wIdx_.load(std::memory_order_relaxed);
        const std::size_t next_wIdx = (curr_wIdx + 1) & mask_;
        /* check whether the queue is full */
        if (next_wIdx == rIdx_.load(std::memory_order_acquire))
            return false;

        /* write data within placement new operation */
        new (buffer_ + curr_wIdx) DataT(std::forward<Args>(args)...);
        /* update write index */
        wIdx_.store(next_wIdx, std::memory_order_release);
        return true;
    }

    /***
     * @brief pop an element from the queue
     * @param val value which wait to pop
     * @return true on success; false when the queue is empty
     */
    template<typename DataT>
    inline bool SpscQueue<DataT>::pop(DataT& val)
    {
        const std::size_t curr_rIdx = rIdx_.load(std::memory_order_relaxed);
        /* check whether the queue is empty */
        if (curr_rIdx == wIdx_.load(std::memory_order_acquire))
            return false;

        /* get read data and destroy it */
        auto* elem = std::launder(reinterpret_cast<DataT*>(buffer_ + curr_rIdx));
        val = *elem;
        elem->~DataT();
        /* update read index */
        rIdx_.store((curr_rIdx + 1) & mask_, std::memory_order_release);
        return true;
    }

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__SPSC_QUEUE_IMPL_HPP
