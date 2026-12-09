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

#ifndef UTILS__SEQLOCK_HPP
#define UTILS__SEQLOCK_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <utility>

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
     * @brief utilities implementation details
     */
    namespace details {
        /***
         * @brief the maximum attempts to read from seqlock
         */
        inline constexpr std::size_t seqlock_max_attempts = 16;

        /***
         * @brief store trivially copyable payload bytes into shared seqlock slot using
         *        relaxed atomic operations for C++20 data-race freedom
         * @param dst shared-memory destination slot
         * @param src local source bytes
         * @param n byte count
         */
        inline void seqlockAtomicStoreBytes(void* dst, const void* src, std::size_t n) noexcept
        {
            auto* out = static_cast<unsigned char*>(dst);
            const auto* in = static_cast<const unsigned char*>(src);
            std::size_t offset = 0;

            if ((reinterpret_cast<std::uintptr_t>(out) % alignof(std::uint64_t)) == 0)
            {
                for (; offset + sizeof(std::uint64_t) <= n; offset += sizeof(std::uint64_t))
                {
                    std::uint64_t word = 0;
                    std::memcpy(&word, in + offset, sizeof(word));
                    auto* dst_word = reinterpret_cast<std::uint64_t*>(out + offset);
                    std::atomic_ref<std::uint64_t>(*dst_word).store(
                        word,
                        std::memory_order_relaxed
                    );
                }
            }

            for (; offset < n; ++offset)
            {
                std::atomic_ref<unsigned char>(out[offset]).store(
                    in[offset],
                    std::memory_order_relaxed
                );
            }
        }

        /***
         * @brief load trivially copyable payload bytes from shared seqlock slot using
         *        relaxed atomic operations for C++20 data-race freedom
         * @param dst local destination buffer
         * @param src shared-memory source slot
         * @param n byte count
         */
        inline void seqlockAtomicLoadBytes(void* dst, void* src, std::size_t n) noexcept
        {
            auto* out = static_cast<unsigned char*>(dst);
            auto* in = static_cast<unsigned char*>(src);
            std::size_t offset = 0;

            if ((reinterpret_cast<std::uintptr_t>(in) % alignof(std::uint64_t)) == 0)
            {
                for (; offset + sizeof(std::uint64_t) <= n; offset += sizeof(std::uint64_t))
                {
                    auto* src_word = reinterpret_cast<std::uint64_t*>(in + offset);
                    const std::uint64_t word =
                        std::atomic_ref<std::uint64_t>(*src_word).load(std::memory_order_relaxed);
                    std::memcpy(out + offset, &word, sizeof(word));
                }
            }

            for (; offset < n; ++offset)
            {
                out[offset] =
                    std::atomic_ref<unsigned char>(in[offset]).load(std::memory_order_relaxed);
            }
        }
    } // namespace details

    /***
     * @brief write into specific slot of seqlock
     * @tparam WriteFunc the type of the write slot function
     * @param seq pointer to the sequence number array (size = mask + 1)
     * @param curr_seq current slot sequence number
     * @param mask mask
     * @param wIdx write index pointer
     * @param write_slot write slot function
     * @note here write operation is non-blocking, and `mask` must be a power of 2 minus 1
     * @details inspired by [horus seqlock](https://github.com/softmata/horus/blob/main/horus_core/src/communication/topic/seqlock.rs)
     */
    template<typename WriteFunc>
    inline void seqlock_write(
        std::atomic<std::uint64_t>* seq,
        std::uint64_t curr_seq,
        std::uint64_t mask,
        std::atomic<std::uint64_t>* wIdx,
        WriteFunc&& write_slot
    )
    {
        /* get current slot index */
        const std::size_t idx = static_cast<std::size_t>(curr_seq & mask);

        /* get current slot pointer */
        auto* ptr = seq + idx;
        /* mark the slot as being written to (on-going operation, odd sequence number) */
        ptr->store((curr_seq << 1) | 1, std::memory_order_relaxed);
        /* set release fence to ensure the sequence about all written data before this one is fixed, so next read will see this marker */
        std::atomic_thread_fence(std::memory_order_release);
        write_slot(idx); /* payload is intentionally racy-under-seqlock */

        /* mark the slot as already written to (finished operation, even sequence number) */
        ptr->store(curr_seq << 1, std::memory_order_release);
        /* update wIdx pointer to next slot */
        wIdx->store(curr_seq + 1, std::memory_order_release);
    }

    /***
     * @brief read from specific slot of seqlock in parallel with write operation
     * @tparam DataT the type of the data to read
     * @tparam ReadFunc the type of the read slot function
     * @tparam DiscardFunc the type of the discard function
     * @param seq specific slot sequence number
     * @param mask mask
     * @param wIdx write index pointer
     * @param rIdx read index pointer
     * @param read_slot read slot function
     * @param discard discard function
     * @note `mask` must be a power of 2 minus 1
     * @details inspired by [horus seqlock](https://github.com/softmata/horus/blob/main/horus_core/src/communication/topic/seqlock.rs)
     */
    template<typename DataT, typename ReadFunc, typename DiscardFunc>
    std::optional<DataT> seqlock_read(
        std::atomic<std::uint64_t>* seq,
        std::uint64_t mask,
        std::atomic<std::uint64_t>* wIdx,
        std::atomic<std::uint64_t>* rIdx,
        ReadFunc&& read_slot,
        DiscardFunc&& discard
    )
    {
        /* get the target sequence (current read index) number to read */
        std::uint64_t target_seq = rIdx->load(std::memory_order_acquire);
        for (std::size_t attempt = 0; attempt < details::seqlock_max_attempts; ++attempt)
        {
            /* calculate available slots size */
            const std::uint64_t curr_wIdx = wIdx->load(std::memory_order_acquire);
            const std::uint64_t avail = curr_wIdx - target_seq;
            if (avail == 0)
                return std::nullopt;
            /* mask + 1 = capacity */
            const std::uint64_t capacity = mask + 1;
            /* if available slots exceed capacity, adjust target sequence to the latest written slot */
            if (avail > capacity)
                target_seq = curr_wIdx - 1;

            /* get current slot index */
            const std::size_t idx = static_cast<std::size_t>(target_seq & mask);
            const std::uint64_t expected = target_seq << 1;

            /* get current slot pointer */
            auto* ptr = seq + idx;
            /* first check whether the slot is on writting or written, if so, continue */
            if (ptr->load(std::memory_order_acquire) != expected)
                continue;

            /* the payload read is intentionally racy-under-seqlock; the second
             * marker check below catches a torn read and retries */
            DataT val = read_slot(idx);
            /* set acquire fence to ensure this read operation can synchronize with latest write operation within the marker */
            std::atomic_thread_fence(std::memory_order_acquire);
            /***
             * second check whether the slot has written during reading from the slot just now
             * if so, discard it to prevent mixed old-and-new data
             */
            const bool consistent = (ptr->load(std::memory_order_relaxed) == expected);
            if (!consistent)
            {
                discard(std::forward<DataT>(val));
                continue;
            }

            /* update rIdx pointer to next slot */
            rIdx->store(target_seq + 1, std::memory_order_release);
            return val;
        }
        return std::nullopt;
    }

    /***
     * @brief batch read from specific slot of seqlock in parallel with write operation
     * @tparam DataT the type of the data to read
     * @tparam ReadFunc the type of the read slot function
     * @tparam DiscardFunc the type of the discard function
     * @param seq specific slot sequence number
     * @param mask mask
     * @param wIdx write index pointer
     * @param rIdx read index pointer
     * @param read_slot read slot function
     * @param discard discard function
     * @details inspired by [horus seqlock](https://github.com/softmata/horus/blob/main/horus_core/src/communication/topic/seqlock.rs)
     */
    template<typename DataT, typename ReadFunc, typename DiscardFunc>
    std::optional<DataT> seqlock_batch_read(
        std::atomic<std::uint64_t>* seq,
        std::uint64_t mask,
        std::atomic<std::uint64_t>* wIdx,
        std::atomic<std::uint64_t>* rIdx,
        ReadFunc&& read_slot,
        DiscardFunc&& discard
    )
    {
        /* get the target sequence (current read index) number to read */
        const std::uint64_t initial_seq = rIdx->load(std::memory_order_acquire);
        for (std::size_t attempt = 0; attempt < details::seqlock_max_attempts; ++attempt)
        {
            /* jump directly to the newest published slot for O(1) bounded latest-wins progress */
            const std::uint64_t curr_wIdx = wIdx->load(std::memory_order_acquire);
            if (curr_wIdx == initial_seq)
                return std::nullopt;
            const std::uint64_t target_seq = curr_wIdx - 1;

            /* get current slot index */
            const std::size_t idx = static_cast<std::size_t>(target_seq & mask);
            const std::uint64_t expected = target_seq << 1;

            /* get current slot pointer */
            auto* ptr = seq + idx;
            /* first check whether the slot is being written or already overwritten */
            if (ptr->load(std::memory_order_acquire) != expected)
                continue;

            DataT val = read_slot(idx);
            /* acquire fence pairs with writer's release fence before verifying sequence match */
            std::atomic_thread_fence(std::memory_order_acquire);
            const bool consistent = (ptr->load(std::memory_order_relaxed) == expected);
            if (!consistent)
            {
                discard(std::forward<DataT>(val));
                continue;
            }

            rIdx->store(target_seq + 1, std::memory_order_release);
            return val;
        }
        return std::nullopt;
    }

} // namespace utils
} // namespace miniawarch

#endif //! UTILS__SEQLOCK_HPP
