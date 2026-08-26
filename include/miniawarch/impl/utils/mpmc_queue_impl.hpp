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
#include <cstddef>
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
     * @brief implementation details
     */
    namespace details {
        /***
         * @brief MpmcQueue state block layout (bytes, relative to `state`):
         *        wIdx@0, rIdx@64, mask@128, cells@144
         * @details wIdx and rIdx sit 64 bytes apart so they land on different
         *          cache lines regardless of the state base alignment (no false
         *          sharing, mirroring the original `alignas(64)` counters).
         *          Cells start at 144, which is 16-aligned, so a 16-byte cell
         *          stays 16-aligned across the whole ring.
         */
        inline constexpr std::size_t mpmc_widx_offset = 0;
        inline constexpr std::size_t mpmc_ridx_offset = 64;
        inline constexpr std::size_t mpmc_mask_offset = 128;
        inline constexpr std::size_t mpmc_state_control_size = 144;
    } // namespace details

    /***
     * @brief constructor: build a view onto external storage
     * @param state pointer to at least state_size(capacity) bytes of storage
     * @param capacity capacity, rounded up to a power of 2, must be >= 2
     * @param initialize true = owner, false = joiner (see the header)
     */
    template<typename DataT>
    inline MpmcQueue<DataT>::MpmcQueue(void* state, std::size_t capacity, bool initialize)
    {
        if (state == nullptr)
            throw std::invalid_argument("MpmcQueue: state must not be null");
        if (capacity < 2)
            throw std::invalid_argument("MpmcQueue: capacity must be greater than 1");

        /* wire the pointers into the caller-owned state block */
        auto* control = static_cast<std::byte*>(state);
        wIdx_ = reinterpret_cast<std::atomic<std::uint64_t>*>(control + details::mpmc_widx_offset);
        rIdx_ = reinterpret_cast<std::atomic<std::uint64_t>*>(control + details::mpmc_ridx_offset);
        auto* mask =
            reinterpret_cast<std::atomic<std::uint64_t>*>(control + details::mpmc_mask_offset);
        cells_ = reinterpret_cast<cell_t*>(control + details::mpmc_state_control_size);

        /* a non-power-of-2 stride or a misaligned cell start would break the
         * index&mask addressing, so pin both down at compile time */
        static_assert(
            sizeof(cell_t) % alignof(cell_t) == 0,
            "MpmcQueue: cell stride must keep every cell aligned across the ring"
        );
        static_assert(
            details::mpmc_state_control_size % alignof(cell_t) == 0,
            "MpmcQueue: cells must start aligned"
        );

        if (initialize)
        {
            const std::size_t rounded = round_up_pow2(capacity);
            if (rounded == 0)
                throw std::invalid_argument("MpmcQueue: requested capacity too large");
            const std::uint64_t mask_value = static_cast<std::uint64_t>(rounded) - 1;

            mask->store(mask_value, std::memory_order_relaxed);
            mask_ = mask_value;
            wIdx_->store(0, std::memory_order_relaxed);
            rIdx_->store(0, std::memory_order_relaxed);
            for (std::size_t i = 0; i < rounded; ++i)
                cells_[i].sequence_.store(i, std::memory_order_relaxed);
        }
        else
        {
            mask_ = mask->load(std::memory_order_relaxed);
        }
    }

    /***
     * @brief push data into the queue
     * @tparam U forwarding reference type of `DataT`
     * @param data data to be pushed
     * @return true on success; false when the queue is full
     */
    template<typename DataT>
    template<typename U>
    inline bool MpmcQueue<DataT>::push(U&& data) noexcept
    {
        static_assert(
            std::is_nothrow_assignable_v<DataT&, U>,
            "MpmcQueue::push requires noexcept assignment of DataT: "
            "a throw between slot claim and sequence publish deadlocks the queue"
        );

        /* relaxed load: on retry a producer only re-reads its own write index */
        std::uint64_t curr_wIdx = wIdx_->load(std::memory_order_relaxed);
        cell_t* curr_cell;
        while (true)
        {
            curr_cell = cells_ + static_cast<std::size_t>(curr_wIdx & mask_);

            /* shared cell state, acquire pairs with the previous pop's release */
            const std::uint64_t curr_seq = curr_cell->sequence_.load(std::memory_order_acquire);
            /* signed difference detects the cell state phase */
            const std::int64_t used_size =
                static_cast<std::int64_t>(curr_seq) - static_cast<std::int64_t>(curr_wIdx);

            if (used_size == 0)
            {
                /* release so the claim is visible to other producers in arrival order */
                if (wIdx_->compare_exchange_weak(
                        curr_wIdx,
                        curr_wIdx + 1,
                        std::memory_order_release
                    ))
                    break;
            }
            else if (used_size < 0)
            {
                /* the slot still holds data from the previous round: full */
                return false;
            }
            else
            {
                /* another producer is writing this cell, reload and retry */
                curr_wIdx = wIdx_->load(std::memory_order_relaxed);
            }
        }

        /* write the payload then publish it */
        curr_cell->data_ = std::forward<U>(data);
        curr_cell->sequence_.store(curr_wIdx + 1, std::memory_order_release);
        return true;
    }

    /***
     * @brief pop data out of the queue, FIFO
     * @param data pop-out data
     * @return true on success; false when the queue is empty
     */
    template<typename DataT>
    inline bool MpmcQueue<DataT>::pop(DataT& data) noexcept
    {
        static_assert(
            std::is_nothrow_move_assignable_v<DataT>,
            "MpmcQueue::pop requires noexcept move-assignment of DataT: "
            "a throw between slot claim and sequence publish deadlocks the queue"
        );

        std::uint64_t curr_rIdx = rIdx_->load(std::memory_order_relaxed);
        cell_t* curr_cell;
        while (true)
        {
            curr_cell = cells_ + static_cast<std::size_t>(curr_rIdx & mask_);

            const std::uint64_t curr_seq = curr_cell->sequence_.load(std::memory_order_acquire);
            /* curr_rIdx + 1 is the expected sequence right after the write */
            const std::int64_t used_size =
                static_cast<std::int64_t>(curr_seq) - static_cast<std::int64_t>(curr_rIdx + 1);

            if (used_size == 0)
            {
                if (rIdx_->compare_exchange_weak(
                        curr_rIdx,
                        curr_rIdx + 1,
                        std::memory_order_release
                    ))
                    break;
            }
            else if (used_size < 0)
            {
                if (wIdx_->load(std::memory_order_acquire) != curr_rIdx)
                    continue;
                return false;
            }
            else
            {
                /* the producer is still writing this cell, reload and retry */
                curr_rIdx = rIdx_->load(std::memory_order_relaxed);
            }
        }

        data = std::move(curr_cell->data_);
        /* release the cell for the next round: index + mask + 1 */
        curr_cell->sequence_.store(curr_rIdx + mask_ + 1, std::memory_order_release);
        return true;
    }

    /***
     * @brief get the used size of the queue
     * @retval number of pending elements
     */
    template<typename DataT>
    inline std::size_t MpmcQueue<DataT>::size() const noexcept
    {
        const std::uint64_t curr_wIdx = wIdx_->load(std::memory_order_acquire);
        const std::uint64_t curr_rIdx = rIdx_->load(std::memory_order_acquire);
        return static_cast<std::size_t>(curr_wIdx - curr_rIdx);
    }

    /***
     * @brief external storage size required for a given capacity
     * @param capacity capacity
     * @return number of bytes `state` must provide
     */
    template<typename DataT>
    inline constexpr std::size_t MpmcQueue<DataT>::state_size(std::size_t capacity) noexcept
    {
        return details::mpmc_state_control_size + round_up_pow2(capacity) * sizeof(cell_t);
    }

    /***
     * @brief round up to power of 2
     * @param num input number
     * @return rounded number; 0 when the rounding overflowed (num was too big)
     */
    template<typename DataT>
    inline constexpr std::size_t MpmcQueue<DataT>::round_up_pow2(std::size_t num) noexcept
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

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__MPMC_QUEUE_IMPL_HPP
