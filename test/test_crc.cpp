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

// C++ standard library
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/crc.hpp"

namespace {

using namespace miniawarch::utils;

constexpr std::array<std::byte, 9U> kCheckBytes = {
    std::byte { '1' }, std::byte { '2' }, std::byte { '3' },
    std::byte { '4' }, std::byte { '5' }, std::byte { '6' },
    std::byte { '7' }, std::byte { '8' }, std::byte { '9' },
};

/* compile-time verification against standard RevEng CRC catalogue check values ("123456789") */
static_assert(crc8(kCheckBytes) == 0xF4U);
static_assert(crc8Maxim(kCheckBytes) == 0xA1U);
static_assert(crc16Ccitt(kCheckBytes) == 0x29B1U);
static_assert(crc16Modbus(kCheckBytes) == 0x4B37U);
static_assert(crc32(kCheckBytes) == 0xCBF43926U);
static_assert(crc32c(kCheckBytes) == 0xE3069283U);

/* compile-time non-reflected 32-bit CRC-32/MPEG-2 check value */
using Crc32Mpeg2 = Crc<std::uint32_t, 0x04C11DB7U, 0xFFFFFFFFU, false, false, 0x00000000U>;
static_assert(Crc32Mpeg2::compute(kCheckBytes) == 0x0376E6E7U);

/* compile-time empty-input verification */
constexpr std::span<const std::byte> kEmptySpan {};
static_assert(crc8(kEmptySpan) == 0x00U);
static_assert(crc8Maxim(kEmptySpan) == 0x00U);
static_assert(crc16Ccitt(kEmptySpan) == 0xFFFFU);
static_assert(crc16Modbus(kEmptySpan) == 0xFFFFU);
static_assert(crc32(kEmptySpan) == 0x00000000U);
static_assert(crc32c(kEmptySpan) == 0x00000000U);

/* compile-time combine verification */
constexpr auto kPrefix4 = std::span<const std::byte>(kCheckBytes).subspan(0U, 4U);
constexpr auto kSuffix5 = std::span<const std::byte>(kCheckBytes).subspan(4U, 5U);
static_assert(crc32Combine(crc32(kPrefix4), crc32(kSuffix5), kSuffix5.size()) == 0xCBF43926U);
static_assert(crc32cCombine(crc32c(kPrefix4), crc32c(kSuffix5), kSuffix5.size()) == 0xE3069283U);
static_assert(crc32Combine(crc32(kCheckBytes), crc32(kEmptySpan), 0U) == 0xCBF43926U);
static_assert(
    crc32cCombine(crc32c(kEmptySpan), crc32c(kCheckBytes), kCheckBytes.size()) == 0xE3069283U
);

template<typename CrcT>
typename CrcT::value_type
byteReferenceUpdate(typename CrcT::value_type state, std::span<const std::byte> data) noexcept
{
    for (const std::byte b: data)
    {
        state = CrcT::update(state, b);
    }
    return state;
}

template<typename CrcT>
typename CrcT::value_type byteReferenceCompute(std::span<const std::byte> data) noexcept
{
    return CrcT::finalize(byteReferenceUpdate<CrcT>(CrcT::init(), data));
}

std::vector<std::byte> makeDeterministicPattern(std::size_t size)
{
    std::vector<std::byte> out(size);
    std::uint64_t rng = 0x9E3779B97F4A7C15ULL;
    for (std::size_t i = 0U; i < size; ++i)
    {
        rng ^= rng >> 12U;
        rng ^= rng << 25U;
        rng ^= rng >> 27U;
        out[i] = static_cast<std::byte>((rng * 0x2545F4914F6CDD1DULL) >> 56U);
    }
    return out;
}

TEST(CrcTest, StandardCatalogueVectorsAndRawOverloads)
{
    const char text[] = "123456789";
    EXPECT_EQ(crc8(text, 9U), 0xF4U);
    EXPECT_EQ(crc8Maxim(text, 9U), 0xA1U);
    EXPECT_EQ(crc16Ccitt(text, 9U), 0x29B1U);
    EXPECT_EQ(crc16Modbus(text, 9U), 0x4B37U);
    EXPECT_EQ(crc32(text, 9U), 0xCBF43926U);
    EXPECT_EQ(crc32c(text, 9U), 0xE3069283U);
    EXPECT_EQ(Crc32Mpeg2::compute(text, 9U), 0x0376E6E7U);

    EXPECT_EQ(crc8(nullptr, 0U), 0x00U);
    EXPECT_EQ(crc16Ccitt(nullptr, 0U), 0xFFFFU);
    EXPECT_EQ(crc32(nullptr, 0U), 0x00000000U);
    EXPECT_EQ(crc32c(nullptr, 0U), 0x00000000U);
}

TEST(CrcTest, AllPresetsMatchByteReferenceAcrossSizesAndAlignments)
{
    const auto buf = makeDeterministicPattern(16384U + 64U);

    std::vector<std::size_t> sizes;
    for (std::size_t sz = 0U; sz <= 420U; ++sz)
    {
        sizes.push_back(sz);
    }
    const std::array<std::size_t, 12U> large_sizes {
        511U, 512U, 513U, 768U, 1024U, 2047U, 2048U, 3071U, 3072U, 4096U, 8193U, 16384U
    };
    sizes.insert(sizes.end(), large_sizes.begin(), large_sizes.end());

    for (std::size_t idx = 0U; idx < sizes.size(); ++idx)
    {
        const std::size_t sz = sizes[idx];
        const std::size_t offset = idx % 17U;
        const std::span<const std::byte> slice(buf.data() + offset, sz);

        EXPECT_EQ(crc8(slice), byteReferenceCompute<Crc8>(slice)) << "sz=" << sz;
        EXPECT_EQ(crc8Maxim(slice), byteReferenceCompute<Crc8Maxim>(slice)) << "sz=" << sz;
        EXPECT_EQ(crc16Ccitt(slice), byteReferenceCompute<Crc16Ccitt>(slice)) << "sz=" << sz;
        EXPECT_EQ(crc16Modbus(slice), byteReferenceCompute<Crc16Modbus>(slice)) << "sz=" << sz;
        EXPECT_EQ(crc32(slice), byteReferenceCompute<Crc32>(slice)) << "sz=" << sz;
        EXPECT_EQ(crc32c(slice), byteReferenceCompute<Crc32c>(slice)) << "sz=" << sz;
        EXPECT_EQ(Crc32Mpeg2::compute(slice), byteReferenceCompute<Crc32Mpeg2>(slice))
            << "sz=" << sz;
    }
}

TEST(CrcTest, EveryBackendMatchesReferenceWithNonZeroInitialState)
{
    const auto buf = makeDeterministicPattern(9000U + 64U);
    const std::array<std::size_t, 18U> test_sizes {
        0U, 1U, 7U, 8U, 15U, 16U, 31U, 32U, 63U, 64U, 65U, 128U, 207U, 208U, 255U, 256U, 384U, 9000U
    };

    for (std::size_t offset = 0U; offset < 16U; ++offset)
    {
        for (const std::size_t sz: test_sizes)
        {
            const std::span<const std::byte> slice(buf.data() + offset, sz);
            const auto* raw = reinterpret_cast<const std::uint8_t*>(slice.data());
            const std::uint32_t seed32 =
                0x13579BDFU ^ static_cast<std::uint32_t>(sz * 17U + offset);

            const std::uint32_t ref_crc32 = byteReferenceUpdate<Crc32>(seed32, slice);
            const std::uint32_t ref_crc32c = byteReferenceUpdate<Crc32c>(seed32, slice);

            EXPECT_EQ(
                (details::sliceUpdate<std::uint32_t, details::kCrc32NormalPoly, true>(
                    seed32,
                    raw,
                    sz
                )),
                ref_crc32
            ) << "offset=" << offset << " sz=" << sz;
            EXPECT_EQ(
                (details::sliceUpdate<std::uint32_t, details::kCrc32cNormalPoly, true>(
                    seed32,
                    raw,
                    sz
                )),
                ref_crc32c
            ) << "offset=" << offset << " sz=" << sz;

            EXPECT_EQ(Crc32::update(seed32, slice), ref_crc32)
                << "offset=" << offset << " sz=" << sz;
            EXPECT_EQ(Crc32c::update(seed32, slice), ref_crc32c)
                << "offset=" << offset << " sz=" << sz;

#if (defined(__x86_64__) || defined(_M_X64)) && (defined(__GNUC__) || defined(__clang__))
            const std::uint8_t feat = details::x86CrcFeatures();
            if ((feat & details::kX86FeatPclmul) != 0U && sz >= 64U)
            {
                EXPECT_EQ(details::crc32PclmulUpdate(seed32, raw, sz), ref_crc32)
                    << "pclmul offset=" << offset << " sz=" << sz;
            }
            if ((feat & details::kX86FeatAvx512Vpclmul) != 0U && sz >= 256U)
            {
                EXPECT_EQ(details::crc32Avx512VpclmulUpdate(seed32, raw, sz), ref_crc32)
                    << "avx512 crc32 offset=" << offset << " sz=" << sz;
            }
            if ((feat & details::kX86FeatSse42) != 0U)
            {
                EXPECT_EQ(details::crc32cSse42Plain(seed32, raw, sz), ref_crc32c)
                    << "sse42 plain offset=" << offset << " sz=" << sz;
                EXPECT_EQ(details::crc32cSse42Update(seed32, raw, sz), ref_crc32c)
                    << "sse42 3-way offset=" << offset << " sz=" << sz;
            }
            if ((feat & details::kX86FeatAvx512Vpclmul) != 0U)
            {
                EXPECT_EQ(details::crc32cAvx512VpclmulUpdate(seed32, raw, sz), ref_crc32c)
                    << "avx512 crc32c offset=" << offset << " sz=" << sz;
            }
#endif
        }
    }
}

TEST(CrcTest, IncrementalStreamingMatchesOneShot)
{
    const auto buf = makeDeterministicPattern(8192U);
    const std::span<const std::byte> full(buf);
    const std::array<std::size_t, 7U> chunks { 1U, 7U, 63U, 208U, 256U, 384U, 1025U };

    for (const std::size_t chunk: chunks)
    {
        std::uint8_t s8 = Crc8::init();
        std::uint16_t s16 = Crc16Modbus::init();
        std::uint32_t s32 = Crc32::init();
        std::uint32_t s32c = Crc32c::init();

        for (std::size_t off = 0U; off < full.size(); off += chunk)
        {
            const auto part = full.subspan(off, std::min(chunk, full.size() - off));
            s8 = Crc8::update(s8, part);
            s16 = Crc16Modbus::update(s16, part.data(), part.size());
            s32 = Crc32::update(s32, part);
            s32c = Crc32c::update(s32c, part);
        }

        EXPECT_EQ(Crc8::finalize(s8), crc8(full)) << "chunk=" << chunk;
        EXPECT_EQ(Crc16Modbus::finalize(s16), crc16Modbus(full)) << "chunk=" << chunk;
        EXPECT_EQ(Crc32::finalize(s32), crc32(full)) << "chunk=" << chunk;
        EXPECT_EQ(Crc32c::finalize(s32c), crc32c(full)) << "chunk=" << chunk;
    }

    std::uint32_t single_byte_state = Crc32c::init();
    for (const std::byte b: kCheckBytes)
    {
        single_byte_state = Crc32c::update(single_byte_state, b);
    }
    EXPECT_EQ(Crc32c::finalize(single_byte_state), crc32c(kCheckBytes));
}

TEST(CrcTest, CombineMatchesConcatenatedBuffers)
{
    const auto buf = makeDeterministicPattern(8192U);
    const std::span<const std::byte> full(buf);
    const std::uint32_t full_crc32 = crc32(full);
    const std::uint32_t full_crc32c = crc32c(full);

    /* custom reflected 32-bit CRC with distinct Init and XorOut */
    using Crc32Jamcrc = Crc<std::uint32_t, 0x04C11DB7U, 0xFFFFFFFFU, true, true, 0x00000000U>;
    const std::uint32_t full_jam = Crc32Jamcrc::compute(full);

    const std::array<std::size_t, 8U> splits { 0U, 1U, 7U, 64U, 255U, 1024U, 4097U, 8192U };
    for (const std::size_t split: splits)
    {
        const auto a = full.subspan(0U, split);
        const auto b = full.subspan(split);

        EXPECT_EQ(crc32Combine(crc32(a), crc32(b), b.size()), full_crc32) << "split=" << split;
        EXPECT_EQ(crc32cCombine(crc32c(a), crc32c(b), b.size()), full_crc32c) << "split=" << split;
        EXPECT_EQ(
            Crc32Jamcrc::combine(Crc32Jamcrc::compute(a), Crc32Jamcrc::compute(b), b.size()),
            full_jam
        ) << "split=" << split;
    }
}

TEST(CrcTest, CustomReflectionNonPalindromicInitAndBitSensitivity)
{
    /* CRC-16/XMODEM: poly=0x1021, init=0x0000, non-reflected, check=0x31C3 */
    using Crc16Xmodem = Crc<std::uint16_t, 0x1021U, 0x0000U, false, false, 0x0000U>;
    static_assert(Crc16Xmodem::compute(kCheckBytes) == 0x31C3U);

    /* CRC-16/MCRF4XX: poly=0x1021, init=0xFFFF, reflected, check=0x6F91 */
    using Crc16Mcrf4xx = Crc<std::uint16_t, 0x1021U, 0xFFFFU, true, true, 0x0000U>;
    static_assert(Crc16Mcrf4xx::compute(kCheckBytes) == 0x6F91U);

    /* non-palindromic reflected seeds (RevEng CRC-16/TMS37157 and ISO-IEC-14443-3-A) */
    using Crc16Tms37157 = Crc<std::uint16_t, 0x1021U, 0x89ECU, true, true, 0x0000U>;
    static_assert(Crc16Tms37157::compute(kCheckBytes) == 0x26B1U);

    using Crc16Iso14443A = Crc<std::uint16_t, 0x1021U, 0xC6C6U, true, true, 0x0000U>;
    static_assert(Crc16Iso14443A::compute(kCheckBytes) == 0xBF05U);

    /* asymmetric reflection (RefIn != RefOut): final register reflects before XorOut */
    using Asym16NoInRefOut = Crc<std::uint16_t, 0x1021U, 0x0000U, false, true, 0x0000U>;
    static_assert(Asym16NoInRefOut::compute(kCheckBytes) == 0xC38CU);

    using Asym16SeedEmpty = Crc<std::uint16_t, 0x1021U, 0x1234U, false, true, 0x0000U>;
    static_assert(Asym16SeedEmpty::compute(kEmptySpan) == 0x2C48U);

    using Asym16RefInNoOut = Crc<std::uint16_t, 0x1021U, 0xFFFFU, true, false, 0x0000U>;
    static_assert(Asym16RefInNoOut::compute(kCheckBytes) == 0x89F6U);

    using Asym8RefInNoOut = Crc<std::uint8_t, 0x31U, 0x00U, true, false, 0x00U>;
    static_assert(Asym8RefInNoOut::compute(kCheckBytes) == 0x85U);

    /* flip every individual bit in both short and SIMD-sized payloads */
    const std::uint32_t baseline = crc32(kCheckBytes);
    for (std::size_t idx = 0U; idx < kCheckBytes.size(); ++idx)
    {
        for (std::uint8_t bit = 0U; bit < 8U; ++bit)
        {
            auto mutated = kCheckBytes;
            mutated[idx] ^= static_cast<std::byte>(1U << bit);
            EXPECT_NE(crc32(mutated), baseline);
        }
    }

    auto large = makeDeterministicPattern(512U);
    const std::uint32_t large_crc32 = crc32(large);
    const std::uint32_t large_crc32c = crc32c(large);
    for (std::size_t idx: { 0U, 15U, 64U, 207U, 256U, 511U })
    {
        large[idx] ^= std::byte { 0x01U };
        EXPECT_NE(crc32(large), large_crc32);
        EXPECT_NE(crc32c(large), large_crc32c);
        large[idx] ^= std::byte { 0x01U };
    }
}

} // namespace
