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
//
// Third-party algorithm attributions:
// - Runtime-dispatched 3-way interleaved SSE4.2 / ARMv8 CRC32 lanes, compile-time
//   GF(2) shift arithmetic, Slicing-by-8 fallback, and constexpr combine adapted
//   from Kronuz/crc32c (MIT License):
//   https://github.com/Kronuz/crc32c
// - Compact 4-bit nibble GF(2) skip-table layout ([8][16]) adapted from
//   google/crc32c (BSD-3-Clause License):
//   https://github.com/google/crc32c
// - x86_64 AVX-512 + VPCLMULQDQ + SSE4.2 CRC-32C fusion kernel (v3s1_s3) adapted
//   from corsix/fast-crc32 (MIT / zlib License):
//   https://github.com/corsix/fast-crc32
// - x86_64 PCLMULQDQ / VPCLMULQDQ CRC-32 (IEEE 802.3) parallel folding and
//   two-stage Barrett reduction adapted from zlib-ng (zlib License):
//   https://github.com/zlib-ng/zlib-ng

#ifndef IMPL__UTILS__CRC_IMPL_HPP
#define IMPL__UTILS__CRC_IMPL_HPP

// C++ standard library
#include <array>
#include <atomic>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <span>
#include <type_traits>

// Architecture intrinsics (function-level target attributes avoid global ISA flags)
#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__GNUC__) || defined(__clang__))
#include <immintrin.h>
#define MINIAWARCH_CRC_X86_SIMD 1
#else
#define MINIAWARCH_CRC_X86_SIMD 0
#endif

#if defined(__aarch64__) && (defined(__GNUC__) || defined(__clang__))
#include <arm_acle.h>
#define MINIAWARCH_CRC_ARM64_HW 1
#if (defined(__linux__) || defined(__FreeBSD__)) && !defined(__ARM_FEATURE_CRC32)
#include <sys/auxv.h>
#if defined(__FreeBSD__)
#include <machine/elf.h>
#endif
#ifndef HWCAP_CRC32
#define HWCAP_CRC32 (1UL << 7U)
#endif
#endif
#else
#define MINIAWARCH_CRC_ARM64_HW 0
#endif

// miniAWARCH library
#include "miniawarch/utils/crc.hpp"

namespace mar {
namespace utils {
    namespace details {
        inline constexpr std::uint32_t kCRC32NormalPoly = 0x04C11DB7U;
        inline constexpr std::uint32_t kCRC32RefPoly = 0xEDB88320U;
        inline constexpr std::uint32_t kCRC32CNormalPoly = 0x1EDC6F41U;
        inline constexpr std::uint32_t kCRC32CRefPoly = 0x82F63B78U;

        template<CRCWidthCpt WidthT>
        [[nodiscard]] constexpr WidthT reflectBits(WidthT value) noexcept
        {
            constexpr std::size_t kBits = sizeof(WidthT) * 8U;
            WidthT reflected = 0U;
            for (std::size_t i = 0U; i < kBits; ++i)
            {
                reflected = static_cast<WidthT>((reflected << 1U) | (value & WidthT { 1U }));
                value = static_cast<WidthT>(value >> 1U);
            }
            return reflected;
        }

        [[nodiscard]] inline std::uint32_t loadU32LE(const std::uint8_t* ptr) noexcept
        {
            std::uint32_t value = 0U;
            std::memcpy(&value, ptr, sizeof(value));
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
            value = ((value & 0x000000FFU) << 24U) | ((value & 0x0000FF00U) << 8U)
                | ((value & 0x00FF0000U) >> 8U) | ((value & 0xFF000000U) >> 24U);
#endif
            return value;
        }

        [[nodiscard]] inline std::uint32_t loadU32BE(const std::uint8_t* ptr) noexcept
        {
            return (static_cast<std::uint32_t>(ptr[0U]) << 24U)
                | (static_cast<std::uint32_t>(ptr[1U]) << 16U)
                | (static_cast<std::uint32_t>(ptr[2U]) << 8U)
                | static_cast<std::uint32_t>(ptr[3U]);
        }

        [[nodiscard]] inline std::uint64_t loadU64LE(const std::uint8_t* ptr) noexcept
        {
            std::uint64_t value = 0U;
            std::memcpy(&value, ptr, sizeof(value));
#if defined(__BYTE_ORDER__) && (__BYTE_ORDER__ == __ORDER_BIG_ENDIAN__)
            value = ((value & 0x00000000000000FFULL) << 56U)
                | ((value & 0x000000000000FF00ULL) << 40U)
                | ((value & 0x0000000000FF0000ULL) << 24U)
                | ((value & 0x00000000FF000000ULL) << 8U)
                | ((value & 0x000000FF00000000ULL) >> 8U)
                | ((value & 0x0000FF0000000000ULL) >> 24U)
                | ((value & 0x00FF000000000000ULL) >> 40U)
                | ((value & 0xFF00000000000000ULL) >> 56U);
#endif
            return value;
        }

        /* Compile-time 8 x 256 Slicing-by-8 tables deduplicated by (WidthT, Poly, RefIn). */
        template<CRCWidthCpt WidthT, WidthT Poly, bool RefIn>
        [[nodiscard]] constexpr std::array<std::array<WidthT, 256U>, 8U>
        makeSliceTables() noexcept
        {
            constexpr std::size_t kBits = sizeof(WidthT) * 8U;
            std::array<std::array<WidthT, 256U>, 8U> tables {};
            if constexpr (RefIn)
            {
                const WidthT ref_poly = reflectBits(Poly);
                for (std::size_t i = 0U; i < 256U; ++i)
                {
                    auto val = static_cast<WidthT>(i);
                    for (std::size_t bit = 0U; bit < 8U; ++bit)
                    {
                        if ((val & WidthT { 1U }) != WidthT { 0U })
                        {
                            val = static_cast<WidthT>((val >> 1U) ^ ref_poly);
                        }
                        else
                        {
                            val = static_cast<WidthT>(val >> 1U);
                        }
                    }
                    tables[0U][i] = val;
                }
            }
            else
            {
                constexpr WidthT kTopBit = static_cast<WidthT>(WidthT { 1U } << (kBits - 1U));
                for (std::size_t i = 0U; i < 256U; ++i)
                {
                    auto val = static_cast<WidthT>(static_cast<WidthT>(i) << (kBits - 8U));
                    for (std::size_t bit = 0U; bit < 8U; ++bit)
                    {
                        if ((val & kTopBit) != WidthT { 0U })
                        {
                            val = static_cast<WidthT>((val << 1U) ^ Poly);
                        }
                        else
                        {
                            val = static_cast<WidthT>(val << 1U);
                        }
                    }
                    tables[0U][i] = val;
                }
            }

            for (std::size_t k = 1U; k < 8U; ++k)
            {
                for (std::size_t i = 0U; i < 256U; ++i)
                {
                    const WidthT prev = tables[k - 1U][i];
                    if constexpr (kBits == 8U)
                    {
                        tables[k][i] = tables[0U][prev];
                    }
                    else if constexpr (RefIn)
                    {
                        tables[k][i] =
                            static_cast<WidthT>((prev >> 8U) ^ tables[0U][prev & 0xFFU]);
                    }
                    else
                    {
                        tables[k][i] = static_cast<WidthT>(
                            (prev << 8U) ^ tables[0U][prev >> (kBits - 8U)]
                        );
                    }
                }
            }
            return tables;
        }

        template<CRCWidthCpt WidthT, WidthT Poly, bool RefIn>
        inline constexpr std::array<std::array<WidthT, 256U>, 8U> kSliceTables =
            makeSliceTables<WidthT, Poly, RefIn>();

        template<CRCWidthCpt WidthT, WidthT Poly, bool RefIn>
        [[nodiscard]] constexpr WidthT byteUpdate(WidthT state, std::uint8_t byte) noexcept
        {
            constexpr std::size_t kBits = sizeof(WidthT) * 8U;
            const auto& table0 = kSliceTables<WidthT, Poly, RefIn>[0U];
            if constexpr (kBits == 8U)
            {
                return table0[static_cast<std::uint8_t>(state ^ byte)];
            }
            else if constexpr (RefIn)
            {
                const auto idx = static_cast<std::uint8_t>((state & 0xFFU) ^ byte);
                return static_cast<WidthT>((state >> 8U) ^ table0[idx]);
            }
            else
            {
                const auto idx = static_cast<std::uint8_t>((state >> (kBits - 8U)) ^ byte);
                return static_cast<WidthT>((state << 8U) ^ table0[idx]);
            }
        }

        template<CRCWidthCpt WidthT, WidthT Poly, bool RefIn>
        [[nodiscard]] WidthT
        sliceUpdate(WidthT state, const std::uint8_t* ptr, std::size_t len) noexcept
        {
            constexpr std::size_t kBits = sizeof(WidthT) * 8U;
            const auto& t = kSliceTables<WidthT, Poly, RefIn>;
            for (; len >= 8U; ptr += 8U, len -= 8U)
            {
                if constexpr (kBits == 8U)
                {
                    state = static_cast<WidthT>(
                        t[7U][static_cast<std::uint8_t>(state ^ ptr[0U])] ^ t[6U][ptr[1U]]
                        ^ t[5U][ptr[2U]] ^ t[4U][ptr[3U]] ^ t[3U][ptr[4U]] ^ t[2U][ptr[5U]]
                        ^ t[1U][ptr[6U]] ^ t[0U][ptr[7U]]
                    );
                }
                else if constexpr (kBits == 16U && RefIn)
                {
                    const auto lo = static_cast<std::uint16_t>(
                        state
                        ^ (static_cast<std::uint16_t>(ptr[0U])
                           | static_cast<std::uint16_t>(static_cast<std::uint16_t>(ptr[1U]) << 8U))
                    );
                    state = static_cast<WidthT>(
                        t[7U][lo & 0xFFU] ^ t[6U][lo >> 8U] ^ t[5U][ptr[2U]] ^ t[4U][ptr[3U]]
                        ^ t[3U][ptr[4U]] ^ t[2U][ptr[5U]] ^ t[1U][ptr[6U]] ^ t[0U][ptr[7U]]
                    );
                }
                else if constexpr (kBits == 16U && !RefIn)
                {
                    state = static_cast<WidthT>(
                        t[7U][static_cast<std::uint8_t>((state >> 8U) ^ ptr[0U])]
                        ^ t[6U][static_cast<std::uint8_t>((state & 0xFFU) ^ ptr[1U])]
                        ^ t[5U][ptr[2U]] ^ t[4U][ptr[3U]] ^ t[3U][ptr[4U]] ^ t[2U][ptr[5U]]
                        ^ t[1U][ptr[6U]] ^ t[0U][ptr[7U]]
                    );
                }
                else if constexpr (kBits == 32U && RefIn)
                {
                    const std::uint32_t lo = state ^ loadU32LE(ptr);
                    state = t[7U][lo & 0xFFU] ^ t[6U][(lo >> 8U) & 0xFFU]
                        ^ t[5U][(lo >> 16U) & 0xFFU] ^ t[4U][(lo >> 24U) & 0xFFU]
                        ^ t[3U][ptr[4U]] ^ t[2U][ptr[5U]] ^ t[1U][ptr[6U]] ^ t[0U][ptr[7U]];
                }
                else
                {
                    const std::uint32_t hi = state ^ loadU32BE(ptr);
                    state = t[7U][(hi >> 24U) & 0xFFU] ^ t[6U][(hi >> 16U) & 0xFFU]
                        ^ t[5U][(hi >> 8U) & 0xFFU] ^ t[4U][hi & 0xFFU] ^ t[3U][ptr[4U]]
                        ^ t[2U][ptr[5U]] ^ t[1U][ptr[6U]] ^ t[0U][ptr[7U]];
                }
            }
            for (; len != 0U; ++ptr, --len)
            {
                state = byteUpdate<WidthT, Poly, RefIn>(state, *ptr);
            }
            return state;
        }

        template<CRCWidthCpt WidthT, WidthT Poly, bool RefIn>
#if defined(__GNUC__) || defined(__clang__)
        __attribute__((noinline))
#endif
        [[nodiscard]] inline WidthT
        sliceUpdateOutOfLine(WidthT state, const std::uint8_t* ptr, std::size_t len) noexcept
        {
            return sliceUpdate<WidthT, Poly, RefIn>(state, ptr, len);
        }

        /* GF(2) arithmetic for reflected 32-bit CRC polynomials (bit 31 represents x^0). */
        template<std::uint32_t RefPoly>
        [[nodiscard]] constexpr std::uint32_t
        gf2Multiply(std::uint32_t a, std::uint32_t b) noexcept
        {
            std::uint32_t product = 0U;
            for (std::uint32_t mask = 1U << 31U; mask != 0U; mask >>= 1U)
            {
                if ((a & mask) != 0U)
                {
                    product ^= b;
                }
                b = ((b & 1U) != 0U) ? ((b >> 1U) ^ RefPoly) : (b >> 1U);
            }
            return product;
        }

        template<std::uint32_t RefPoly>
        [[nodiscard]] constexpr std::uint32_t gf2ShiftFactor(std::uint64_t bytes) noexcept
        {
            std::uint32_t result = 1U << 31U; // x^0
            std::uint32_t square = 1U << 23U; // x^8
            for (; bytes != 0U; bytes >>= 1U)
            {
                if ((bytes & 1U) != 0U)
                {
                    result = gf2Multiply<RefPoly>(result, square);
                }
                square = gf2Multiply<RefPoly>(square, square);
            }
            return result;
        }

        /* Eight nibble tables (512 B) multiplying any 32-bit state by constant K in 8 loads. */
        template<std::uint32_t RefPoly, std::uint32_t K>
        struct gf2_shift_table_t {
            std::uint32_t table[8U][16U] {};

            constexpr gf2_shift_table_t() noexcept
            {
                for (std::size_t nibble_idx = 0U; nibble_idx < 8U; ++nibble_idx)
                {
                    std::uint32_t basis[4U] {};
                    for (std::size_t bit = 0U; bit < 4U; ++bit)
                    {
                        basis[bit] = gf2Multiply<RefPoly>(
                            static_cast<std::uint32_t>(1U) << (4U * nibble_idx + bit),
                            K
                        );
                    }
                    for (std::size_t b = 1U; b < 16U; ++b)
                    {
                        std::size_t low = 0U;
                        while (((b >> low) & 1U) == 0U)
                        {
                            ++low;
                        }
                        table[nibble_idx][b] = table[nibble_idx][b & (b - 1U)] ^ basis[low];
                    }
                }
            }

            [[nodiscard]] constexpr std::uint32_t operator()(std::uint32_t a) const noexcept
            {
                return table[0U][a & 0x0FU] ^ table[1U][(a >> 4U) & 0x0FU]
                    ^ table[2U][(a >> 8U) & 0x0FU] ^ table[3U][(a >> 12U) & 0x0FU]
                    ^ table[4U][(a >> 16U) & 0x0FU] ^ table[5U][(a >> 20U) & 0x0FU]
                    ^ table[6U][(a >> 24U) & 0x0FU] ^ table[7U][(a >> 28U) & 0x0FU];
            }
        };

        template<std::uint32_t RefPoly, std::uint32_t K>
        inline constexpr gf2_shift_table_t<RefPoly, K> kGf2ShiftBy {};

#if MINIAWARCH_CRC_X86_SIMD
        /* Lazy x86_64 feature cache (bit 0: initialized, bit 1: sse4.2, bit 2: sse4.1+pclmul,
           bit 3: avx512f+avx512vl+vpclmulqdq+sse4.2+pclmul). */
        inline constexpr std::uint8_t kX86FeatInit = 1U << 0U;
        inline constexpr std::uint8_t kX86FeatSse42 = 1U << 1U;
        inline constexpr std::uint8_t kX86FeatPclmul = 1U << 2U;
        inline constexpr std::uint8_t kX86FeatAvx512Vpclmul = 1U << 3U;

        inline std::atomic<std::uint8_t> g_x86_crc_features { 0U };

        __attribute__((noinline)) inline std::uint8_t detectX86CrcFeatures() noexcept
        {
            __builtin_cpu_init();
            std::uint8_t mask = kX86FeatInit;
            const bool has_sse41 = __builtin_cpu_supports("sse4.1") != 0;
            const bool has_sse42 = __builtin_cpu_supports("sse4.2") != 0;
            const bool has_pclmul = __builtin_cpu_supports("pclmul") != 0;
            const bool has_avx512f = __builtin_cpu_supports("avx512f") != 0;
            const bool has_avx512vl = __builtin_cpu_supports("avx512vl") != 0;
            const bool has_vpclmul = __builtin_cpu_supports("vpclmulqdq") != 0;
            if (has_sse42)
            {
                mask |= kX86FeatSse42;
            }
            if (has_sse41 && has_pclmul)
            {
                mask |= kX86FeatPclmul;
            }
            if (has_sse42 && has_pclmul && has_avx512f && has_avx512vl && has_vpclmul)
            {
                mask |= kX86FeatAvx512Vpclmul;
            }
            g_x86_crc_features.store(mask, std::memory_order_relaxed);
            return mask;
        }

        [[nodiscard]] inline std::uint8_t x86CrcFeatures() noexcept
        {
            const std::uint8_t cached = g_x86_crc_features.load(std::memory_order_relaxed);
            return (cached != 0U) ? cached : detectX86CrcFeatures();
        }

        /* CRC-32C (Castagnoli) x86_64 SSE4.2 3-way interleaved lanes (Kronuz/crc32c) */

        inline constexpr std::size_t kX86LaneLarge = 1024U;
        inline constexpr std::size_t kX86LaneMiddle = 256U;
        inline constexpr std::size_t kX86LaneSmall = 128U;
        inline constexpr std::size_t kX86SmallestStride = 3U * kX86LaneSmall;

        __attribute__((target("sse4.2"))) inline std::uint32_t
        crc32cSse42Plain(std::uint32_t state, const std::uint8_t* ptr, std::size_t len) noexcept
        {
            std::uint64_t v = state;
            for (; len >= 8U; ptr += 8U, len -= 8U)
            {
                v = _mm_crc32_u64(v, loadU64LE(ptr));
            }
            state = static_cast<std::uint32_t>(v);
            for (; len != 0U; ++ptr, --len)
            {
                state = _mm_crc32_u8(state, *ptr);
            }
            return state;
        }

        template<std::size_t Lane>
        __attribute__((target("sse4.2"), always_inline)) inline void crc32cSse42Strides(
            std::uint32_t& state,
            const std::uint8_t*& ptr,
            std::size_t& len
        ) noexcept
        {
            constexpr const auto& shift_one =
                kGf2ShiftBy<kCRC32CRefPoly, gf2ShiftFactor<kCRC32CRefPoly>(Lane)>;
            constexpr const auto& shift_two =
                kGf2ShiftBy<kCRC32CRefPoly, gf2ShiftFactor<kCRC32CRefPoly>(2U * Lane)>;

            for (; len >= 3U * Lane; ptr += 3U * Lane, len -= 3U * Lane)
            {
                std::uint64_t a = state;
                std::uint64_t b = 0U;
                std::uint64_t c = 0U;
                for (std::size_t i = 0U; i < Lane; i += 8U)
                {
                    a = _mm_crc32_u64(a, loadU64LE(ptr + i));
                    b = _mm_crc32_u64(b, loadU64LE(ptr + Lane + i));
                    c = _mm_crc32_u64(c, loadU64LE(ptr + 2U * Lane + i));
                }
                state = shift_two(static_cast<std::uint32_t>(a))
                    ^ shift_one(static_cast<std::uint32_t>(b)) ^ static_cast<std::uint32_t>(c);
            }
        }

        __attribute__((target("sse4.2"), noinline)) inline std::uint32_t
        crc32cSse42Update(std::uint32_t state, const std::uint8_t* ptr, std::size_t len) noexcept
        {
            crc32cSse42Strides<kX86LaneLarge>(state, ptr, len);
            crc32cSse42Strides<kX86LaneMiddle>(state, ptr, len);
            crc32cSse42Strides<kX86LaneSmall>(state, ptr, len);
            return crc32cSse42Plain(state, ptr, len);
        }

        /* CRC-32C (Castagnoli) x86_64 AVX-512 + VPCLMULQDQ fusion (corsix/fast-crc32) */

        __attribute__((target("sse4.2,pclmul"), always_inline)) inline __m128i
        crc32cClmulScalar(std::uint32_t a, std::uint32_t b) noexcept
        {
            return _mm_clmulepi64_si128(
                _mm_cvtsi32_si128(static_cast<int>(a)),
                _mm_cvtsi32_si128(static_cast<int>(b)),
                0
            );
        }

        __attribute__((target("sse4.2,pclmul"))) inline std::uint32_t
        crc32cXnModP(std::uint64_t n) noexcept
        {
            std::uint64_t bits = ~std::uint64_t { 1U };
            for (; n > 191U; n = (n >> 1U) - 16U)
            {
                bits = (bits << 1U) + (n & 1U);
            }
            bits = ~bits;
            std::uint32_t acc = static_cast<std::uint32_t>(0x80000000U) >> (n & 31U);
            for (n >>= 5U; n != 0U; --n)
            {
                acc = _mm_crc32_u32(acc, 0U);
            }
            std::uint32_t low = 0U;
            while ((low = static_cast<std::uint32_t>(bits & 1U)), (bits >>= 1U) != 0U)
            {
                const __m128i x = _mm_cvtsi32_si128(static_cast<int>(acc));
                const auto y = static_cast<std::uint64_t>(
                    _mm_cvtsi128_si64(_mm_clmulepi64_si128(x, x, 0))
                );
                acc = static_cast<std::uint32_t>(_mm_crc32_u64(0U, y << low));
            }
            return acc;
        }

        __attribute__((target("sse4.2,pclmul"), always_inline)) inline __m128i
        crc32cShift(std::uint32_t state, std::size_t nbytes) noexcept
        {
            return crc32cClmulScalar(
                state,
                crc32cXnModP(static_cast<std::uint64_t>(nbytes) * 8U - 33U)
            );
        }

        __attribute__((target("sse4.2,pclmul,avx512f,avx512vl,vpclmulqdq"), noinline))
        inline std::uint32_t crc32cAvx512VpclmulUpdate(
            std::uint32_t crc0,
            const std::uint8_t* buf,
            std::size_t len
        ) noexcept
        {
            for (; len != 0U && ((reinterpret_cast<std::uintptr_t>(buf) & 7U) != 0U); --len)
            {
                crc0 = _mm_crc32_u8(crc0, *buf++);
            }
            while (((reinterpret_cast<std::uintptr_t>(buf) & 56U) != 0U) && len >= 8U)
            {
                crc0 = static_cast<std::uint32_t>(_mm_crc32_u64(crc0, loadU64LE(buf)));
                buf += 8U;
                len -= 8U;
            }
            if (len >= 208U)
            {
                const std::size_t blk = (len - 8U) / 200U;
                const std::size_t klen = blk * 8U;
                const std::uint8_t* buf2 = buf;

                __m512i x0 = _mm512_loadu_si512(static_cast<const void*>(buf2));
                __m512i x1 = _mm512_loadu_si512(static_cast<const void*>(buf2 + 64U));
                __m512i x2 = _mm512_loadu_si512(static_cast<const void*>(buf2 + 128U));
                __m512i k = _mm512_broadcast_i32x4(_mm_setr_epi32(
                    static_cast<int>(0xA87AB8A8U),
                    0,
                    static_cast<int>(0xAB7AFF2AU),
                    0
                ));
                x0 = _mm512_xor_si512(
                    _mm512_castsi128_si512(_mm_cvtsi32_si128(static_cast<int>(crc0))),
                    x0
                );
                crc0 = 0U;
                buf2 += 192U;
                len -= 200U;
                buf += blk * 192U;

                while (len >= 208U)
                {
                    const __m512i y0 = _mm512_clmulepi64_epi128(x0, k, 0x00);
                    x0 = _mm512_clmulepi64_epi128(x0, k, 0x11);
                    const __m512i y1 = _mm512_clmulepi64_epi128(x1, k, 0x00);
                    x1 = _mm512_clmulepi64_epi128(x1, k, 0x11);
                    const __m512i y2 = _mm512_clmulepi64_epi128(x2, k, 0x00);
                    x2 = _mm512_clmulepi64_epi128(x2, k, 0x11);
                    x0 = _mm512_ternarylogic_epi64(
                        x0,
                        y0,
                        _mm512_loadu_si512(static_cast<const void*>(buf2)),
                        0x96
                    );
                    x1 = _mm512_ternarylogic_epi64(
                        x1,
                        y1,
                        _mm512_loadu_si512(static_cast<const void*>(buf2 + 64U)),
                        0x96
                    );
                    x2 = _mm512_ternarylogic_epi64(
                        x2,
                        y2,
                        _mm512_loadu_si512(static_cast<const void*>(buf2 + 128U)),
                        0x96
                    );
                    crc0 = static_cast<std::uint32_t>(_mm_crc32_u64(crc0, loadU64LE(buf)));
                    buf += 8U;
                    buf2 += 192U;
                    len -= 200U;
                }

                k = _mm512_broadcast_i32x4(_mm_setr_epi32(
                    static_cast<int>(0x740EEF02U),
                    0,
                    static_cast<int>(0x9E4ADDF8U),
                    0
                ));
                __m512i y0 = _mm512_clmulepi64_epi128(x0, k, 0x00);
                x0 = _mm512_clmulepi64_epi128(x0, k, 0x11);
                x0 = _mm512_ternarylogic_epi64(x0, y0, x1, 0x96);
                y0 = _mm512_clmulepi64_epi128(x0, k, 0x00);
                x0 = _mm512_clmulepi64_epi128(x0, k, 0x11);
                x0 = _mm512_ternarylogic_epi64(x0, y0, x2, 0x96);

                crc0 = static_cast<std::uint32_t>(_mm_crc32_u64(crc0, loadU64LE(buf)));
                buf += 8U;

                k = _mm512_setr_epi32(
                    static_cast<int>(0x1C291D04U),
                    0,
                    static_cast<int>(0xDDC0152BU),
                    0,
                    static_cast<int>(0x3DA6D0CBU),
                    0,
                    static_cast<int>(0xBA4FC28EU),
                    0,
                    static_cast<int>(0xF20C0DFEU),
                    0,
                    static_cast<int>(0x493C7D27U),
                    0,
                    0,
                    0,
                    0,
                    0
                );
                y0 = _mm512_clmulepi64_epi128(x0, k, 0x00);
                k = _mm512_clmulepi64_epi128(x0, k, 0x11);
                y0 = _mm512_xor_si512(y0, k);
                __m128i z0 = _mm_ternarylogic_epi64(
                    _mm512_castsi512_si128(y0),
                    _mm512_extracti32x4_epi32(y0, 1),
                    _mm512_extracti32x4_epi32(y0, 2),
                    0x96
                );
                z0 = _mm_xor_si128(z0, _mm512_extracti32x4_epi32(x0, 3));

                const auto z0_lo = static_cast<std::uint64_t>(_mm_extract_epi64(z0, 0));
                const auto z0_hi = static_cast<std::uint64_t>(_mm_extract_epi64(z0, 1));
                const auto vec_crc =
                    static_cast<std::uint32_t>(_mm_crc32_u64(_mm_crc32_u64(0U, z0_lo), z0_hi));
                const auto vc = static_cast<std::uint64_t>(
                    _mm_extract_epi64(crc32cShift(vec_crc, klen + 8U), 0)
                );
                crc0 = static_cast<std::uint32_t>(_mm_crc32_u64(crc0, loadU64LE(buf) ^ vc));
                buf += 8U;
                len -= 8U;
            }
            if (len >= 32U)
            {
                const std::size_t klen = ((len - 8U) / 24U) * 8U;
                std::uint32_t crc1 = 0U;
                std::uint32_t crc2 = 0U;
                do
                {
                    crc0 = static_cast<std::uint32_t>(_mm_crc32_u64(crc0, loadU64LE(buf)));
                    crc1 = static_cast<std::uint32_t>(_mm_crc32_u64(crc1, loadU64LE(buf + klen)));
                    crc2 = static_cast<std::uint32_t>(
                        _mm_crc32_u64(crc2, loadU64LE(buf + klen * 2U))
                    );
                    buf += 8U;
                    len -= 24U;
                } while (len >= 32U);
                const __m128i vc0 = crc32cShift(crc0, klen * 2U + 8U);
                const __m128i vc1 = crc32cShift(crc1, klen + 8U);
                const auto vc =
                    static_cast<std::uint64_t>(_mm_extract_epi64(_mm_xor_si128(vc0, vc1), 0));
                buf += klen * 2U;
                crc0 = static_cast<std::uint32_t>(_mm_crc32_u64(crc2, loadU64LE(buf) ^ vc));
                buf += 8U;
                len -= 8U;
            }
            for (; len >= 8U; buf += 8U, len -= 8U)
            {
                crc0 = static_cast<std::uint32_t>(_mm_crc32_u64(crc0, loadU64LE(buf)));
            }
            for (; len != 0U; --len)
            {
                crc0 = _mm_crc32_u8(crc0, *buf++);
            }
            return crc0;
        }

        /* CRC-32 (IEEE 802.3) x86_64 PCLMULQDQ / VPCLMULQDQ folding (zlib-ng) */

        __attribute__((target("sse4.1,pclmul"), always_inline)) inline __m128i
        crc32FoldOne128(__m128i v, __m128i coeff) noexcept
        {
            return _mm_xor_si128(
                _mm_clmulepi64_si128(v, coeff, 0x01),
                _mm_clmulepi64_si128(v, coeff, 0x10)
            );
        }

        __attribute__((target("sse4.1,pclmul"), always_inline)) inline std::uint32_t
        crc32BarrettReduce128(
            __m128i xmm_crc0,
            __m128i xmm_crc1,
            __m128i xmm_crc2,
            __m128i xmm_crc3
        ) noexcept
        {
            const __m128i k12 = _mm_set_epi32(
                0x00000001,
                static_cast<int>(0x751997D0U),
                0x00000000,
                static_cast<int>(0xCCAA009EU)
            );
            const __m128i barrett_k = _mm_set_epi32(
                0x00000001,
                static_cast<int>(0xDB710640U),
                static_cast<int>(0xB4E5B025U),
                static_cast<int>(0xF7011641U)
            );

            xmm_crc1 = _mm_xor_si128(xmm_crc1, crc32FoldOne128(xmm_crc0, k12));
            xmm_crc2 = _mm_xor_si128(xmm_crc2, crc32FoldOne128(xmm_crc1, k12));
            xmm_crc3 = _mm_xor_si128(xmm_crc3, crc32FoldOne128(xmm_crc2, k12));

            __m128i tmp0 = _mm_clmulepi64_si128(xmm_crc3, barrett_k, 0x00);
            __m128i tmp1 = _mm_clmulepi64_si128(tmp0, barrett_k, 0x10);
            tmp1 = _mm_blend_epi16(tmp1, _mm_setzero_si128(), 0xCF);
            tmp0 = _mm_xor_si128(tmp1, xmm_crc3);

            const __m128i res_a = _mm_clmulepi64_si128(tmp0, barrett_k, 0x01);
            const __m128i res_b = _mm_clmulepi64_si128(res_a, barrett_k, 0x10);
            return static_cast<std::uint32_t>(_mm_extract_epi32(res_b, 2));
        }

        __attribute__((target("sse4.1,pclmul"), always_inline)) inline std::uint32_t
        crc32PclmulFinish(
            __m128i xmm_crc0,
            __m128i xmm_crc1,
            __m128i xmm_crc2,
            __m128i xmm_crc3,
            const std::uint8_t*& src,
            std::size_t& len
        ) noexcept
        {
            const __m128i xmm_fold4 = _mm_set_epi32(
                0x00000001,
                static_cast<int>(0x54442BD4U),
                0x00000001,
                static_cast<int>(0xC6E41596U)
            );

            while (len >= 64U)
            {
                const __m128i t0 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src));
                const __m128i t1 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 16U));
                const __m128i t2 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 32U));
                const __m128i t3 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 48U));
                src += 64U;
                len -= 64U;

                xmm_crc0 = _mm_xor_si128(crc32FoldOne128(xmm_crc0, xmm_fold4), t0);
                xmm_crc1 = _mm_xor_si128(crc32FoldOne128(xmm_crc1, xmm_fold4), t1);
                xmm_crc2 = _mm_xor_si128(crc32FoldOne128(xmm_crc2, xmm_fold4), t2);
                xmm_crc3 = _mm_xor_si128(crc32FoldOne128(xmm_crc3, xmm_fold4), t3);
            }

            if (len >= 48U)
            {
                const __m128i t0 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src));
                const __m128i t1 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 16U));
                const __m128i t2 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 32U));
                src += 48U;
                len -= 48U;

                const __m128i f0 = crc32FoldOne128(xmm_crc0, xmm_fold4);
                const __m128i f1 = crc32FoldOne128(xmm_crc1, xmm_fold4);
                const __m128i f2 = crc32FoldOne128(xmm_crc2, xmm_fold4);
                xmm_crc0 = xmm_crc3;
                xmm_crc1 = _mm_xor_si128(f0, t0);
                xmm_crc2 = _mm_xor_si128(f1, t1);
                xmm_crc3 = _mm_xor_si128(f2, t2);
            }
            else if (len >= 32U)
            {
                const __m128i t0 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src));
                const __m128i t1 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 16U));
                src += 32U;
                len -= 32U;

                const __m128i f0 = crc32FoldOne128(xmm_crc0, xmm_fold4);
                const __m128i f1 = crc32FoldOne128(xmm_crc1, xmm_fold4);
                xmm_crc0 = xmm_crc2;
                xmm_crc1 = xmm_crc3;
                xmm_crc2 = _mm_xor_si128(f0, t0);
                xmm_crc3 = _mm_xor_si128(f1, t1);
            }
            else if (len >= 16U)
            {
                const __m128i t0 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src));
                src += 16U;
                len -= 16U;

                const __m128i f0 = crc32FoldOne128(xmm_crc0, xmm_fold4);
                xmm_crc0 = xmm_crc1;
                xmm_crc1 = xmm_crc2;
                xmm_crc2 = xmm_crc3;
                xmm_crc3 = _mm_xor_si128(f0, t0);
            }

            return crc32BarrettReduce128(xmm_crc0, xmm_crc1, xmm_crc2, xmm_crc3);
        }

        __attribute__((target("sse4.1,pclmul"), noinline)) inline std::uint32_t
        crc32PclmulUpdate(std::uint32_t state, const std::uint8_t* src, std::size_t len) noexcept
        {
            const __m128i xmm_crc0 = _mm_xor_si128(
                _mm_loadu_si128(reinterpret_cast<const __m128i*>(src)),
                _mm_cvtsi32_si128(static_cast<int>(state))
            );
            const __m128i xmm_crc1 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 16U));
            const __m128i xmm_crc2 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 32U));
            const __m128i xmm_crc3 = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 48U));
            src += 64U;
            len -= 64U;

            state = crc32PclmulFinish(xmm_crc0, xmm_crc1, xmm_crc2, xmm_crc3, src, len);
            return (len != 0U) ? sliceUpdate<std::uint32_t, kCRC32NormalPoly, true>(state, src, len)
                               : state;
        }

        __attribute__((target("sse4.1,pclmul,avx512f,avx512vl,vpclmulqdq"), noinline))
        inline std::uint32_t crc32Avx512VpclmulUpdate(
            std::uint32_t state,
            const std::uint8_t* src,
            std::size_t len
        ) noexcept
        {
            const __m512i zmm_fold4 = _mm512_set4_epi32(
                0x00000001,
                static_cast<int>(0x54442BD4U),
                0x00000001,
                static_cast<int>(0xC6E41596U)
            );
            const __m512i zmm_fold16 = _mm512_set4_epi32(
                0x00000001,
                static_cast<int>(0x1542778AU),
                0x00000001,
                static_cast<int>(0x322D1430U)
            );

            __m512i z0 = _mm512_xor_si512(
                _mm512_loadu_si512(static_cast<const void*>(src)),
                _mm512_castsi128_si512(_mm_cvtsi32_si128(static_cast<int>(state)))
            );
            __m512i z1 = _mm512_loadu_si512(static_cast<const void*>(src + 64U));
            __m512i z2 = _mm512_loadu_si512(static_cast<const void*>(src + 128U));
            __m512i z3 = _mm512_loadu_si512(static_cast<const void*>(src + 192U));
            src += 256U;
            len -= 256U;

            while (len >= 256U)
            {
                const __m512i t0 = _mm512_loadu_si512(static_cast<const void*>(src));
                const __m512i t1 = _mm512_loadu_si512(static_cast<const void*>(src + 64U));
                const __m512i t2 = _mm512_loadu_si512(static_cast<const void*>(src + 128U));
                const __m512i t3 = _mm512_loadu_si512(static_cast<const void*>(src + 192U));
                src += 256U;
                len -= 256U;

                const __m512i lo0 = _mm512_clmulepi64_epi128(z0, zmm_fold16, 0x01);
                const __m512i hi0 = _mm512_clmulepi64_epi128(z0, zmm_fold16, 0x10);
                const __m512i lo1 = _mm512_clmulepi64_epi128(z1, zmm_fold16, 0x01);
                const __m512i hi1 = _mm512_clmulepi64_epi128(z1, zmm_fold16, 0x10);
                const __m512i lo2 = _mm512_clmulepi64_epi128(z2, zmm_fold16, 0x01);
                const __m512i hi2 = _mm512_clmulepi64_epi128(z2, zmm_fold16, 0x10);
                const __m512i lo3 = _mm512_clmulepi64_epi128(z3, zmm_fold16, 0x01);
                const __m512i hi3 = _mm512_clmulepi64_epi128(z3, zmm_fold16, 0x10);

                z0 = _mm512_ternarylogic_epi64(lo0, hi0, t0, 0x96);
                z1 = _mm512_ternarylogic_epi64(lo1, hi1, t1, 0x96);
                z2 = _mm512_ternarylogic_epi64(lo2, hi2, t2, 0x96);
                z3 = _mm512_ternarylogic_epi64(lo3, hi3, t3, 0x96);
            }

            z0 = _mm512_ternarylogic_epi64(
                _mm512_clmulepi64_epi128(z0, zmm_fold4, 0x01),
                _mm512_clmulepi64_epi128(z0, zmm_fold4, 0x10),
                z1,
                0x96
            );
            z0 = _mm512_ternarylogic_epi64(
                _mm512_clmulepi64_epi128(z0, zmm_fold4, 0x01),
                _mm512_clmulepi64_epi128(z0, zmm_fold4, 0x10),
                z2,
                0x96
            );
            z0 = _mm512_ternarylogic_epi64(
                _mm512_clmulepi64_epi128(z0, zmm_fold4, 0x01),
                _mm512_clmulepi64_epi128(z0, zmm_fold4, 0x10),
                z3,
                0x96
            );

            const __m128i xmm_crc0 = _mm512_castsi512_si128(z0);
            const __m128i xmm_crc1 = _mm512_extracti32x4_epi32(z0, 1);
            const __m128i xmm_crc2 = _mm512_extracti32x4_epi32(z0, 2);
            const __m128i xmm_crc3 = _mm512_extracti32x4_epi32(z0, 3);

            state = crc32PclmulFinish(xmm_crc0, xmm_crc1, xmm_crc2, xmm_crc3, src, len);
            return (len != 0U) ? sliceUpdate<std::uint32_t, kCRC32NormalPoly, true>(state, src, len)
                               : state;
        }
#endif

#if MINIAWARCH_CRC_ARM64_HW
#if defined(__clang__)
#define MINIAWARCH_CRC_ARM64_TARGET "crc"
#else
#define MINIAWARCH_CRC_ARM64_TARGET "+crc"
#endif

        /* Runtime detection of ARMv8 +crc extension (zero global -march flags required). */
        inline std::atomic<std::uint8_t> g_arm64_crc_state { 0U };

        __attribute__((noinline)) inline bool detectArm64Crc() noexcept
        {
            bool supported = false;
#if defined(__linux__)
            supported = (getauxval(AT_HWCAP) & HWCAP_CRC32) != 0UL;
#elif defined(__FreeBSD__)
            unsigned long hwcap = 0UL;
            supported = (elf_aux_info(AT_HWCAP, &hwcap, sizeof(hwcap)) == 0)
                && ((hwcap & HWCAP_CRC32) != 0UL);
#endif
            g_arm64_crc_state.store(supported ? 2U : 1U, std::memory_order_relaxed);
            return supported;
        }

        [[nodiscard]] inline bool arm64CrcAvailable() noexcept
        {
#if defined(__ARM_FEATURE_CRC32) || defined(__APPLE__)
            return true;
#else
            const std::uint8_t state = g_arm64_crc_state.load(std::memory_order_relaxed);
            return (state != 0U) ? (state == 2U) : detectArm64Crc();
#endif
        }

        inline constexpr std::size_t kArmLaneLarge = 1024U;
        inline constexpr std::size_t kArmLaneMiddle = 256U;
        inline constexpr std::size_t kArmLaneSmall = 32U;
        inline constexpr std::size_t kArmSmallestStride = 3U * kArmLaneSmall;

        template<bool Castagnoli>
        __attribute__((target(MINIAWARCH_CRC_ARM64_TARGET), always_inline)) inline std::uint32_t
        arm64Step8(std::uint32_t state, std::uint64_t val) noexcept
        {
            if constexpr (Castagnoli)
            {
                return __crc32cd(state, val);
            }
            else
            {
                return __crc32d(state, val);
            }
        }

        template<bool Castagnoli>
        __attribute__((target(MINIAWARCH_CRC_ARM64_TARGET), always_inline)) inline std::uint32_t
        arm64Step4(std::uint32_t state, std::uint32_t val) noexcept
        {
            if constexpr (Castagnoli)
            {
                return __crc32cw(state, val);
            }
            else
            {
                return __crc32w(state, val);
            }
        }

        template<bool Castagnoli>
        __attribute__((target(MINIAWARCH_CRC_ARM64_TARGET), always_inline)) inline std::uint32_t
        arm64Step1(std::uint32_t state, std::uint8_t val) noexcept
        {
            if constexpr (Castagnoli)
            {
                return __crc32cb(state, val);
            }
            else
            {
                return __crc32b(state, val);
            }
        }

        template<bool Castagnoli>
        __attribute__((target(MINIAWARCH_CRC_ARM64_TARGET))) inline std::uint32_t
        arm64HardwarePlain(std::uint32_t state, const std::uint8_t* ptr, std::size_t len) noexcept
        {
            for (; len >= 8U; ptr += 8U, len -= 8U)
            {
                state = arm64Step8<Castagnoli>(state, loadU64LE(ptr));
            }
            if (len >= 4U)
            {
                state = arm64Step4<Castagnoli>(state, loadU32LE(ptr));
                ptr += 4U;
                len -= 4U;
            }
            for (; len != 0U; ++ptr, --len)
            {
                state = arm64Step1<Castagnoli>(state, *ptr);
            }
            return state;
        }

        template<bool Castagnoli, std::uint32_t RefPoly, std::size_t Lane>
        __attribute__((target(MINIAWARCH_CRC_ARM64_TARGET), always_inline)) inline void
        arm64HardwareStrides(
            std::uint32_t& state,
            const std::uint8_t*& ptr,
            std::size_t& len
        ) noexcept
        {
            constexpr const auto& shift_one =
                kGf2ShiftBy<RefPoly, gf2ShiftFactor<RefPoly>(Lane)>;
            constexpr const auto& shift_two =
                kGf2ShiftBy<RefPoly, gf2ShiftFactor<RefPoly>(2U * Lane)>;

            for (; len >= 3U * Lane; ptr += 3U * Lane, len -= 3U * Lane)
            {
                std::uint32_t a = state;
                std::uint32_t b = 0U;
                std::uint32_t c = 0U;
                for (std::size_t i = 0U; i < Lane; i += 8U)
                {
                    a = arm64Step8<Castagnoli>(a, loadU64LE(ptr + i));
                    b = arm64Step8<Castagnoli>(b, loadU64LE(ptr + Lane + i));
                    c = arm64Step8<Castagnoli>(c, loadU64LE(ptr + 2U * Lane + i));
                }
                state = shift_two(a) ^ shift_one(b) ^ c;
            }
        }

        template<bool Castagnoli, std::uint32_t RefPoly>
        __attribute__((target(MINIAWARCH_CRC_ARM64_TARGET), noinline)) inline std::uint32_t
        arm64HardwareUpdate(std::uint32_t state, const std::uint8_t* ptr, std::size_t len) noexcept
        {
            arm64HardwareStrides<Castagnoli, RefPoly, kArmLaneLarge>(state, ptr, len);
            arm64HardwareStrides<Castagnoli, RefPoly, kArmLaneMiddle>(state, ptr, len);
            arm64HardwareStrides<Castagnoli, RefPoly, kArmLaneSmall>(state, ptr, len);
            return arm64HardwarePlain<Castagnoli>(state, ptr, len);
        }

#undef MINIAWARCH_CRC_ARM64_TARGET
#endif

        [[nodiscard]] inline std::uint32_t crc32HardwareUpdate(
            std::uint32_t state,
            const std::uint8_t* data,
            std::size_t size
        ) noexcept
        {
#if MINIAWARCH_CRC_X86_SIMD
            if (size >= 64U)
            {
                const std::uint8_t feat = x86CrcFeatures();
                if (size >= 256U && ((feat & kX86FeatAvx512Vpclmul) != 0U)) [[likely]]
                {
                    return crc32Avx512VpclmulUpdate(state, data, size);
                }
                if ((feat & kX86FeatPclmul) != 0U) [[likely]]
                {
                    return crc32PclmulUpdate(state, data, size);
                }
            }
#elif MINIAWARCH_CRC_ARM64_HW
            if (arm64CrcAvailable()) [[likely]]
            {
                return (size < kArmSmallestStride)
                    ? arm64HardwarePlain<false>(state, data, size)
                    : arm64HardwareUpdate<false, kCRC32RefPoly>(state, data, size);
            }
#endif
            return sliceUpdateOutOfLine<std::uint32_t, kCRC32NormalPoly, true>(state, data, size);
        }

        [[nodiscard]] inline std::uint32_t crc32cHardwareUpdate(
            std::uint32_t state,
            const std::uint8_t* data,
            std::size_t size
        ) noexcept
        {
#if MINIAWARCH_CRC_X86_SIMD
            const std::uint8_t feat = x86CrcFeatures();
            if (size >= 208U && ((feat & kX86FeatAvx512Vpclmul) != 0U)) [[likely]]
            {
                return crc32cAvx512VpclmulUpdate(state, data, size);
            }
            if ((feat & kX86FeatSse42) != 0U) [[likely]] // GCOVR_EXCL_BR_LINE
            {
                return (size < kX86SmallestStride)
                    ? crc32cSse42Plain(state, data, size)
                    : crc32cSse42Update(state, data, size);
            }
#elif MINIAWARCH_CRC_ARM64_HW
            if (arm64CrcAvailable()) [[likely]] // GCOVR_EXCL_BR_LINE
            {
                return (size < kArmSmallestStride)
                    ? arm64HardwarePlain<true>(state, data, size)
                    : arm64HardwareUpdate<true, kCRC32CRefPoly>(state, data, size);
            }
#endif
            // GCOVR_EXCL_START
            return sliceUpdateOutOfLine<std::uint32_t, kCRC32CNormalPoly, true>(state, data, size);
            // GCOVR_EXCL_STOP
        }
    } // namespace details

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    constexpr WidthT CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::init() noexcept
    {
        if constexpr (RefIn)
        {
            return details::reflectBits(Init);
        }
        else
        {
            return Init;
        }
    }

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    constexpr WidthT
    CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::update(WidthT state, std::byte value) noexcept
    {
        return details::byteUpdate<WidthT, Poly, RefIn>(
            state,
            std::to_integer<std::uint8_t>(value)
        );
    }

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    constexpr WidthT CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::update(
        WidthT state,
        std::span<const std::byte> data
    ) noexcept
    {
        if (std::is_constant_evaluated()) // GCOVR_EXCL_BR_LINE
        {
            // GCOVR_EXCL_START
            for (const std::byte b: data)
            {
                state = update(state, b);
            }
            return state;
            // GCOVR_EXCL_STOP
        }
        return update(state, data.data(), data.size());
    }

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    WidthT CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::update(
        WidthT state,
        const void* data,
        std::size_t size
    ) noexcept
    {
        if (size == 0U)
        {
            return state;
        }
        assert(data != nullptr && "CRC::update requires non-null data when size > 0");
        const auto* bytes = static_cast<const std::uint8_t*>(data);

        if constexpr (std::same_as<WidthT, std::uint32_t> && RefIn
                      && Poly == details::kCRC32NormalPoly)
        {
            return details::crc32HardwareUpdate(state, bytes, size);
        }
        else if constexpr (std::same_as<WidthT, std::uint32_t> && RefIn
                           && Poly == details::kCRC32CNormalPoly)
        {
            return details::crc32cHardwareUpdate(state, bytes, size);
        }
        else
        {
            return details::sliceUpdate<WidthT, Poly, RefIn>(state, bytes, size);
        }
    }

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    constexpr WidthT CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::finalize(WidthT state) noexcept
    {
        if constexpr (RefIn != RefOut)
        {
            state = details::reflectBits(state);
        }
        return static_cast<WidthT>(state ^ XorOut);
    }

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    constexpr WidthT CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::compute(
        std::span<const std::byte> data
    ) noexcept
    {
        return finalize(update(init(), data));
    }

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    WidthT CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::compute(
        const void* data,
        std::size_t size
    ) noexcept
    {
        return finalize(update(init(), data, size));
    }

    template<
        details::CRCWidthCpt WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    constexpr std::uint32_t CRC<WidthT, Poly, Init, RefIn, RefOut, XorOut>::combine(
        std::uint32_t crc_a,
        std::uint32_t crc_b,
        std::uint64_t size_b
    ) noexcept
        requires(std::same_as<WidthT, std::uint32_t> && RefIn && RefOut)
    {
        constexpr std::uint32_t kRefPoly = details::reflectBits(Poly);
        constexpr std::uint32_t kInitState = init();
        const std::uint32_t shift = details::gf2ShiftFactor<kRefPoly>(size_b);
        const std::uint32_t raw_a = crc_a ^ XorOut;
        const std::uint32_t raw_b = crc_b ^ XorOut;
        const std::uint32_t combined = details::gf2Multiply<kRefPoly>(raw_a, shift) ^ raw_b
            ^ details::gf2Multiply<kRefPoly>(kInitState, shift);
        return combined ^ XorOut;
    }

    inline constexpr std::uint8_t crc8(std::span<const std::byte> data) noexcept
    {
        return CRC8::compute(data);
    }

    inline std::uint8_t crc8(const void* data, std::size_t size) noexcept
    {
        return CRC8::compute(data, size);
    }

    inline constexpr std::uint8_t crc8Maxim(std::span<const std::byte> data) noexcept
    {
        return CRC8Maxim::compute(data);
    }

    inline std::uint8_t crc8Maxim(const void* data, std::size_t size) noexcept
    {
        return CRC8Maxim::compute(data, size);
    }

    inline constexpr std::uint16_t crc16CCITT(std::span<const std::byte> data) noexcept
    {
        return CRC16CCITT::compute(data);
    }

    inline std::uint16_t crc16CCITT(const void* data, std::size_t size) noexcept
    {
        return CRC16CCITT::compute(data, size);
    }

    inline constexpr std::uint16_t crc16Modbus(std::span<const std::byte> data) noexcept
    {
        return CRC16Modbus::compute(data);
    }

    inline std::uint16_t crc16Modbus(const void* data, std::size_t size) noexcept
    {
        return CRC16Modbus::compute(data, size);
    }

    inline constexpr std::uint32_t crc32(std::span<const std::byte> data) noexcept
    {
        return CRC32::compute(data);
    }

    inline std::uint32_t crc32(const void* data, std::size_t size) noexcept
    {
        return CRC32::compute(data, size);
    }

    inline constexpr std::uint32_t
    crc32Combine(std::uint32_t crc_a, std::uint32_t crc_b, std::uint64_t size_b) noexcept
    {
        return CRC32::combine(crc_a, crc_b, size_b);
    }

    inline constexpr std::uint32_t crc32c(std::span<const std::byte> data) noexcept
    {
        return CRC32C::compute(data);
    }

    inline std::uint32_t crc32c(const void* data, std::size_t size) noexcept
    {
        return CRC32C::compute(data, size);
    }

    inline constexpr std::uint32_t
    crc32cCombine(std::uint32_t crc_a, std::uint32_t crc_b, std::uint64_t size_b) noexcept
    {
        return CRC32C::combine(crc_a, crc_b, size_b);
    }

} // namespace utils
} // namespace mar

#undef MINIAWARCH_CRC_X86_SIMD
#undef MINIAWARCH_CRC_ARM64_HW

#endif //! IMPL__UTILS__CRC_IMPL_HPP
