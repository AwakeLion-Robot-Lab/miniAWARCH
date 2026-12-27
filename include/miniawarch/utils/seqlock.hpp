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

// miniAWARCH library
#include "miniawarch/utils/align.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief common utilities and building blocks
 */
namespace utils {
    /***
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief the maximum attempts to read from seqlock
         */
        inline constexpr std::size_t kSeqlockMaxAttempts = 16;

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

            if (isAligned(out, alignof(std::uint64_t)))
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
                std::atomic_ref<unsigned char>(out[offset])
                    .store(in[offset], std::memory_order_relaxed);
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

            if (isAligned(in, alignof(std::uint64_t)))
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
     * @param head write index pointer
     * @param write_slot write slot function
     * @note here write operation is non-blocking, and `mask` must be a power of 2 minus 1
     * @details inspired by [horus seqlock](https://github.com/softmata/horus/blob/main/horus_core/src/communication/topic/seqlock.rs)
     */
    template<typename WriteFunc>
    inline void seqlockWrite(
        std::atomic<std::uint64_t>* seq,
        std::uint64_t curr_seq,
        std::uint64_t mask,
        std::atomic<std::uint64_t>* head,
        WriteFunc&& write_slot
    )
    {
        const std::size_t slot_idx = static_cast<std::size_t>(curr_seq & mask);
        auto* ptr = seq + slot_idx;
        /* odd sequence marks slot in-progress; release fence orders it ahead of payload writes */
        ptr->store((curr_seq << 1) | 1, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        write_slot(slot_idx);

        /* even sequence publishes the finished slot before advancing head */
        ptr->store(curr_seq << 1, std::memory_order_release);
        head->store(curr_seq + 1, std::memory_order_release);
    }

    namespace details {
        template<typename DataT, typename ReadFunc, typename DiscardFunc>
        std::optional<DataT> seqlockRead(
            bool latest,
            std::atomic<std::uint64_t>* seq,
            std::uint64_t mask,
            std::atomic<std::uint64_t>* head,
            std::uint64_t& idx,
            ReadFunc&& read_slot,
            DiscardFunc&& discard,
            std::uint64_t* missed = nullptr
        )
        {
            const auto initial = idx;
            auto target = initial;
            auto window = mask + 1;
            std::size_t collisions = 0;
            for (std::size_t attempt = 0; attempt < kSeqlockMaxAttempts; ++attempt)
            {
                const auto end = head->load(std::memory_order_acquire);
                if (end <= target)
                {
                    return std::nullopt;
                }
                if (latest)
                {
                    target = end - 1;
                }
                else if (end - target > window)
                {
                    target = end - window;
                }

                const auto slot_idx = static_cast<std::size_t>(target & mask);
                const auto expected = target << 1;
                auto observed = seq[slot_idx].load(std::memory_order_acquire);
                if (observed == expected)
                {
                    DataT value = read_slot(slot_idx);
                    std::atomic_thread_fence(std::memory_order_acquire);
                    observed = seq[slot_idx].load(std::memory_order_relaxed);
                    if (observed == expected)
                    {
                        if (missed != nullptr)
                        {
                            *missed = target - initial;
                        }
                        idx = target + 1;
                        return value;
                    }
                    discard(std::move(value));
                }
                /* writer may overwrite this slot before advancing head; shrink lookback */
                if (!latest && (observed >> 1) > target)
                {
                    ++target;
                    if (++collisions >= 2 && window > 1)
                    {
                        window >>= 1;
                    }
                }
            }
            return std::nullopt;
        }

        template<typename DataT, typename ReadFunc, typename DiscardFunc>
        std::optional<DataT> seqlockReadAtomic(
            bool latest,
            std::atomic<std::uint64_t>* seq,
            std::uint64_t mask,
            std::atomic<std::uint64_t>* head,
            std::atomic<std::uint64_t>* idx,
            ReadFunc&& read_slot,
            DiscardFunc&& discard,
            std::uint64_t* out_missed
        )
        {
            auto local_idx = idx->load(std::memory_order_acquire);
            auto result = seqlockRead<DataT>(
                latest,
                seq,
                mask,
                head,
                local_idx,
                std::forward<ReadFunc>(read_slot),
                std::forward<DiscardFunc>(discard),
                out_missed
            );
            if (result)
            {
                idx->store(local_idx, std::memory_order_release);
            }
            return result;
        }
    } // namespace details

    /***
     * @brief read sequentially from the oldest unread slot of seqlock in parallel with writes
     * @tparam DataT the type of the data to read
     * @tparam ReadFunc the type of the read slot function
     * @tparam DiscardFunc the type of the discard function
     * @param seq slot sequence number array (size = mask + 1)
     * @param mask power-of-two capacity minus 1
     * @param head write index pointer
     * @param idx read index pointer
     * @param read_slot read slot function
     * @param discard discard function
     * @param out_missed optional output receiving the exact count of overwritten slots skipped
     * @note `mask` must be a power of 2 minus 1
     * @details inspired by [horus seqlock](https://github.com/softmata/horus/blob/main/horus_core/src/communication/topic/seqlock.rs)
     */
    template<typename DataT, typename ReadFunc, typename DiscardFunc>
    std::optional<DataT> seqlockReadSequential(
        std::atomic<std::uint64_t>* seq,
        std::uint64_t mask,
        std::atomic<std::uint64_t>* head,
        std::atomic<std::uint64_t>* idx,
        ReadFunc&& read_slot,
        DiscardFunc&& discard,
        std::uint64_t* out_missed = nullptr
    )
    {
        return details::seqlockReadAtomic<DataT>(
            false,
            seq,
            mask,
            head,
            idx,
            std::forward<ReadFunc>(read_slot),
            std::forward<DiscardFunc>(discard),
            out_missed
        );
    }

    /***
     * @brief read the latest published slot of seqlock in parallel with writes
     * @tparam DataT the type of the data to read
     * @tparam ReadFunc the type of the read slot function
     * @tparam DiscardFunc the type of the discard function
     * @param seq slot sequence number array (size = mask + 1)
     * @param mask power-of-two capacity minus 1
     * @param head write index pointer
     * @param idx read index pointer
     * @param read_slot read slot function
     * @param discard discard function
     * @param out_missed optional output receiving the exact count of intermediate slots skipped
     * @details inspired by [horus seqlock](https://github.com/softmata/horus/blob/main/horus_core/src/communication/topic/seqlock.rs)
     */
    template<typename DataT, typename ReadFunc, typename DiscardFunc>
    std::optional<DataT> seqlockReadLatest(
        std::atomic<std::uint64_t>* seq,
        std::uint64_t mask,
        std::atomic<std::uint64_t>* head,
        std::atomic<std::uint64_t>* idx,
        ReadFunc&& read_slot,
        DiscardFunc&& discard,
        std::uint64_t* out_missed = nullptr
    )
    {
        return details::seqlockReadAtomic<DataT>(
            true,
            seq,
            mask,
            head,
            idx,
            std::forward<ReadFunc>(read_slot),
            std::forward<DiscardFunc>(discard),
            out_missed
        );
    }

} // namespace utils

using utils::seqlockReadLatest;
using utils::seqlockReadSequential;
using utils::seqlockWrite;
} // namespace mar

#endif //! UTILS__SEQLOCK_HPP
