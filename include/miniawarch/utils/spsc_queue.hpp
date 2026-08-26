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
         * @throw std::invalid_argument capacity < 2 or too large
         */
        explicit SpscQueue(std::size_t capacity);

        /***
         * @brief destructor
         */
        ~SpscQueue();

        SpscQueue(const SpscQueue&) = delete;
        SpscQueue& operator=(const SpscQueue&) = delete;

        /***
         * @brief get the available size of the queue
         * @return the available size of the queue
         */
        std::size_t size() const noexcept;

        /***
         * @brief push an element into the queue
         * @tparam Args universal reference types of `DataT`
         * @param args element which wait to push
         * @return true on success; false when the queue is full
         */
        template<typename... Args>
        bool push(Args&&... args);

        /***
         * @brief pop an element from the queue
         * @param val value which wait to pop
         * @return true on success; false when the queue is empty
         */
        bool pop(DataT& val);

    private:
        /***
         * @brief buffer
         */
        std::aligned_storage_t<sizeof(DataT), alignof(DataT)>* buffer_ = nullptr;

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
        std::size_t round_up_pow2(std::size_t num) const noexcept;
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/spsc_queue_impl.hpp"

#endif //! UTILS__SPSC_QUEUE_HPP
