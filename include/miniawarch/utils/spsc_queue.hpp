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

#ifndef UTILS__SPSC_QUEUE_HPP
#define UTILS__SPSC_QUEUE_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <type_traits>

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
     * @brief lock-free SPSC queue in power of 2 capacity
     * @tparam DataT the type of the data
     */
    template<typename DataT>
    class SpscQueue {
    public:
        /***
         * @brief constructor
         * @param capacity capacity of queue
         */
        explicit SpscQueue(std::size_t capacity):
            buffer_(nullptr),
            wIdx_(0),
            rIdx_(0),
            mask_(round_up_pow2(capacity) - 1)
        {
            /* judge size */
            if (capacity < 2)
                throw std::invalid_argument("capacity must be greater than 1!");

            const size_t r_capacity = mask_ + 1;
            const size_t e_size = sizeof(DataT);
            if (r_capacity > (std::numeric_limits<size_t>::max() / e_size))
                throw std::invalid_argument("requested capacity too large!");

            /* allocate buffer */
            buffer_ = new std::aligned_storage_t<sizeof(DataT), alignof(DataT)>[r_capacity];
        }

        /***
         * @brief destructor
         */
        ~SpscQueue()
        {
            /* destroy all remaining data */
            const std::size_t curr_wIdx = wIdx_.load(std::memory_order_relaxed);
            const std::size_t curr_rIdx = rIdx_.load(std::memory_order_relaxed);
            if (curr_wIdx >= curr_rIdx)
            {
                for (std::size_t i = curr_rIdx; i < curr_wIdx; ++i)
                    reinterpret_cast<DataT*>(buffer_ + i)->~DataT();
            }
            else
            {
                for (std::size_t i = curr_rIdx; i <= mask_; ++i)
                    reinterpret_cast<DataT*>(buffer_ + i)->~DataT();
                for (std::size_t i = 0; i < curr_wIdx; ++i)
                    reinterpret_cast<DataT*>(buffer_ + i)->~DataT();
            }
            /* deallocate buffer */
            delete[] buffer_;
        }

        SpscQueue(const SpscQueue&) = delete;
        SpscQueue& operator=(const SpscQueue&) = delete;

        /***
         * @brief get the available size of the queue
         * @return the available size of the queue
         */
        std::size_t size() const noexcept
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
         */
        template<typename... Args>
        bool push(Args&&... args)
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
         */
        bool pop(DataT& val)
        {
            const std::size_t curr_rIdx = rIdx_.load(std::memory_order_relaxed);
            /* check whether the queue is empty */
            if (curr_rIdx == wIdx_.load(std::memory_order_acquire))
                return false;

            /* get read data and destroy it */
            val = *reinterpret_cast<DataT*>(buffer_ + curr_rIdx);
            reinterpret_cast<DataT*>(buffer_ + curr_rIdx)->~DataT();
            /* update read index */
            rIdx_.store((curr_rIdx + 1) & mask_, std::memory_order_release);
            return true;
        }

    private:
        /***
         * @brief buffer
         */
        std::aligned_storage_t<sizeof(DataT), alignof(DataT)>* buffer_;

        /***
         * @brief atomic write index
         * @details wIdx and rIdx in different cache line to avoid false sharing
         */
        alignas(64) std::atomic<std::size_t> wIdx_;

        /***
         * @brief atomic read index
         * @details wIdx and rIdx in different cache line to avoid false sharing
         */
        alignas(64) std::atomic<std::size_t> rIdx_;

        /***
         * @brief capacity mask for fast modulo operation
         */
        const std::size_t mask_;

        /***
         * @brief round up to power of 2
         * @param num input number
         * @return rounded number
         */
        inline std::size_t round_up_pow2(std::size_t num) const noexcept
        {
            num--;
            num |= num >> 1;
            num |= num >> 2;
            num |= num >> 4;
            num |= num >> 8;
            num |= num >> 16;
#if SIZE_MAX > UINT32_MAX
            num |= num >> 32;
#endif
            num++;
            return num;
        }
    };

} // namespace utils
} // namespace miniawarch

#endif //! UTILS__SPSC_QUEUE_HPP
