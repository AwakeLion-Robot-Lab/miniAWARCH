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
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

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

/* compile-time empty-input verification */
constexpr std::span<const std::byte> kEmptySpan {};
static_assert(crc8(kEmptySpan) == 0x00U);
static_assert(crc8Maxim(kEmptySpan) == 0x00U);
static_assert(crc16Ccitt(kEmptySpan) == 0xFFFFU);
static_assert(crc16Modbus(kEmptySpan) == 0xFFFFU);
static_assert(crc32(kEmptySpan) == 0x00000000U);
static_assert(crc32c(kEmptySpan) == 0x00000000U);

TEST(CrcTest, StandardCatalogueVectorsAndRawOverloads)
{
    const char text[] = "123456789";
    EXPECT_EQ(crc8(text, 9U), 0xF4U);
    EXPECT_EQ(crc8Maxim(text, 9U), 0xA1U);
    EXPECT_EQ(crc16Ccitt(text, 9U), 0x29B1U);
    EXPECT_EQ(crc16Modbus(text, 9U), 0x4B37U);
    EXPECT_EQ(crc32(text, 9U), 0xCBF43926U);
    EXPECT_EQ(crc32c(text, 9U), 0xE3069283U);

    EXPECT_EQ(crc8(nullptr, 0U), 0x00U);
    EXPECT_EQ(crc16Ccitt(nullptr, 0U), 0xFFFFU);
    EXPECT_EQ(crc32(nullptr, 0U), 0x00000000U);
}

TEST(CrcTest, IncrementalStreamingMatchesOneShot)
{
    const auto part1 = std::span<const std::byte>(kCheckBytes).subspan(0U, 4U);
    const auto part2 = std::span<const std::byte>(kCheckBytes).subspan(4U, 5U);

    std::uint8_t s8 = Crc8::init();
    s8 = Crc8::update(s8, part1);
    s8 = Crc8::update(s8, part2);
    EXPECT_EQ(Crc8::finalize(s8), crc8(kCheckBytes));

    std::uint16_t s16 = Crc16Modbus::init();
    s16 = Crc16Modbus::update(s16, part1.data(), part1.size());
    s16 = Crc16Modbus::update(s16, nullptr, 0U);
    s16 = Crc16Modbus::update(s16, part2.data(), part2.size());
    EXPECT_EQ(Crc16Modbus::finalize(s16), crc16Modbus(kCheckBytes));

    std::uint32_t s32 = Crc32c::init();
    for (const std::byte b: kCheckBytes)
    {
        s32 = Crc32c::update(s32, b);
    }
    EXPECT_EQ(Crc32c::finalize(s32), crc32c(kCheckBytes));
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

    /* flip every individual bit and ensure checksum always changes */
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
}

} // namespace
