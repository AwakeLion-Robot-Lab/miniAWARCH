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

#ifndef UTILS__ALIGN_HPP
#define UTILS__ALIGN_HPP

// C++ standard library
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>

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
         * @brief standard unsigned integer types excluding `bool` and character types
         * @tparam T candidate integer type
         */
        template<typename T>
        concept UnsignedIntegerCpt = std::same_as<T, unsigned char>
            || std::same_as<T, unsigned short> || std::same_as<T, unsigned int>
            || std::same_as<T, unsigned long> || std::same_as<T, unsigned long long>;
    } // namespace details

    /***
     * @brief cache-line alignment unit in bytes
     */
    inline constexpr std::size_t kCacheLineSize = 64;

    /***
     * @brief check whether an unsigned integer `n` is a power of 2 (`n >= 1`)
     * @tparam T standard unsigned integer type
     * @param n candidate integer value
     * @return `true` when `n` is a power of 2
     */
    template<details::UnsignedIntegerCpt T>
    [[nodiscard]] constexpr bool isPow2(T n) noexcept
    {
        return n != T { 0 } && (n & static_cast<T>(n - T { 1 })) == T { 0 };
    }

    /***
     * @brief check whether an unsigned integer `n` is a power of 2 and at least 2
     * @tparam T standard unsigned integer type
     * @param n candidate ring or pool capacity
     * @return `true` when `n >= 2` and `n` is a power of 2
     */
    template<details::UnsignedIntegerCpt T>
    [[nodiscard]] constexpr bool isPow2Capacity(T n) noexcept
    {
        return n >= T { 2 } && isPow2(n);
    }

    /***
     * @brief round `value` up to a multiple of power-of-2 `align`
     * @param value input byte value
     * @param align alignment in bytes (must be a power of 2)
     * @return aligned byte value, or `0` on invalid alignment or overflow
     */
    [[nodiscard]] inline constexpr std::size_t
    alignUp(std::size_t value, std::size_t align) noexcept
    {
        if (!isPow2(align))
        {
            return 0;
        }
        const std::size_t mask = align - 1U;
        if (value > std::numeric_limits<std::size_t>::max() - mask)
        {
            return 0;
        }
        return (value + mask) & ~mask;
    }

    /***
     * @brief round `num` up to the smallest power of 2 greater than or equal to `num`
     * @param num input value
     * @return rounded power-of-2 value, or `0` on zero input or overflow
     */
    [[nodiscard]] inline constexpr std::size_t roundUpPow2(std::size_t num) noexcept
    {
        static_assert(
            sizeof(std::size_t) == 4 || sizeof(std::size_t) == 8,
            "roundUpPow2 supports 32-bit and 64-bit std::size_t"
        );

        if (num == 0)
        {
            return 0;
        }

        --num;
        num |= num >> 1;
        num |= num >> 2;
        num |= num >> 4;
        num |= num >> 8;
        num |= num >> 16;
        if constexpr (sizeof(std::size_t) > 4)
        {
            num |= num >> 32;
        }
        return num + 1U;
    }

    /***
     * @brief check whether `ptr` is non-null and aligned to power-of-2 `align`
     * @param ptr pointer to inspect
     * @param align alignment in bytes (must be a power of 2)
     * @return `true` when `ptr != nullptr`, `align` is a power of 2, and `ptr` is aligned
     */
    [[nodiscard]] inline bool isAligned(const void* ptr, std::size_t align) noexcept
    {
        return ptr != nullptr && isPow2(align)
            && (reinterpret_cast<std::uintptr_t>(ptr) & (align - 1U)) == 0U;
    }

} // namespace utils

using utils::alignUp;
using utils::isAligned;
using utils::isPow2;
using utils::isPow2Capacity;
using utils::kCacheLineSize;
using utils::roundUpPow2;
} // namespace mar

#endif //! UTILS__ALIGN_HPP
