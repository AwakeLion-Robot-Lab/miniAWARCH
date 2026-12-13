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

#ifndef UTILS__CRC_HPP
#define UTILS__CRC_HPP

// C++ standard library
#include <array>
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <span>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief lock-free primitives, shared-memory pools, logging, configuration, and math utilities
 */
namespace utils {
    /***
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief supported unsigned CRC register widths (8, 16, or 32 bits)
         * @tparam T candidate unsigned integer type
         */
        template<typename T>
        concept CrcWidth = std::same_as<T, std::uint8_t> || std::same_as<T, std::uint16_t>
            || std::same_as<T, std::uint32_t>;

        /***
         * @brief reverse the bit order of an unsigned 8-, 16-, or 32-bit value
         * @tparam WidthT unsigned CRC register type
         * @param value input bits
         * @return bit-reflected value
         */
        template<CrcWidth WidthT>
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
    } // namespace details

    /***
     * @brief compile-time table-driven cyclic redundancy check engine
     * @tparam WidthT unsigned register width (`uint8_t`, `uint16_t`, or `uint32_t`)
     * @tparam Poly normal (MSB-first) generator polynomial without the implicit top bit
     * @tparam Init initial CRC register value before reflection
     * @tparam RefIn true to process each input byte LSB-first
     * @tparam RefOut true to reflect the final register before `XorOut`
     * @tparam XorOut final XOR mask applied to the register
     * @details builds its 256-entry lookup table at compile time (`constexpr`), performs zero
     *          heap allocation, and supports both one-shot and incremental streaming updates
     */
    template<
        details::CrcWidth WidthT,
        WidthT Poly,
        WidthT Init,
        bool RefIn,
        bool RefOut,
        WidthT XorOut>
    class Crc {
    public:
        /***
         * @brief CRC output integer type
         */
        using value_type = WidthT;

        /***
         * @brief CRC bit width (8, 16, or 32)
         */
        static constexpr std::size_t kBitWidth = sizeof(WidthT) * 8U;

        /***
         * @brief normal generator polynomial
         */
        static constexpr WidthT kPoly = Poly;

        /***
         * @brief initial register seed
         */
        static constexpr WidthT kInit = Init;

        /***
         * @brief whether input bytes are reflected LSB-first
         */
        static constexpr bool kRefIn = RefIn;

        /***
         * @brief whether the final register is reflected before XOR
         */
        static constexpr bool kRefOut = RefOut;

        /***
         * @brief final output XOR mask
         */
        static constexpr WidthT kXorOut = XorOut;

        /***
         * @brief get initial streaming CRC state
         * @return initial state ready for `update()`
         */
        [[nodiscard]] static constexpr WidthT init() noexcept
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

        /***
         * @brief fold one byte into a running CRC state
         * @param state running state from `init()` or a prior `update()`
         * @param value next input byte
         * @return updated running state
         */
        [[nodiscard]] static constexpr WidthT update(WidthT state, std::byte value) noexcept
        {
            const std::uint8_t byte = std::to_integer<std::uint8_t>(value);
            if constexpr (kBitWidth == 8U)
            {
                return kTable[static_cast<std::uint8_t>(state ^ byte)];
            }
            else if constexpr (RefIn)
            {
                const std::uint8_t idx = static_cast<std::uint8_t>((state & 0xFFU) ^ byte);
                return static_cast<WidthT>((state >> 8U) ^ kTable[idx]);
            }
            else
            {
                const std::uint8_t idx =
                    static_cast<std::uint8_t>((state >> (kBitWidth - 8U)) ^ byte);
                return static_cast<WidthT>((state << 8U) ^ kTable[idx]);
            }
        }

        /***
         * @brief fold a contiguous byte span into a running CRC state
         * @param state running state from `init()` or a prior `update()`
         * @param data input byte span
         * @return updated running state
         */
        [[nodiscard]] static constexpr WidthT
        update(WidthT state, std::span<const std::byte> data) noexcept
        {
            for (const std::byte b: data)
            {
                state = update(state, b);
            }
            return state;
        }

        /***
         * @brief fold a raw buffer into a running CRC state
         * @param state running state from `init()` or a prior `update()`
         * @param data pointer to input bytes (must be non-null when `size > 0`)
         * @param size number of input bytes
         * @return updated running state
         */
        [[nodiscard]] static WidthT
        update(WidthT state, const void* data, std::size_t size) noexcept
        {
            if (size == 0U)
            {
                return state;
            }
            assert(data != nullptr && "Crc::update requires non-null data when size > 0");
            return update(
                state,
                std::span<const std::byte>(static_cast<const std::byte*>(data), size)
            );
        }

        /***
         * @brief finalize a running CRC state into the final checksum value
         * @param state running state from `init()` or `update()`
         * @return finalized CRC value
         */
        [[nodiscard]] static constexpr WidthT finalize(WidthT state) noexcept
        {
            if constexpr (RefIn != RefOut)
            {
                state = details::reflectBits(state);
            }
            return static_cast<WidthT>(state ^ XorOut);
        }

        /***
         * @brief compute the one-shot CRC over a byte span
         * @param data input byte span
         * @return finalized CRC value
         */
        [[nodiscard]] static constexpr WidthT compute(std::span<const std::byte> data) noexcept
        {
            return finalize(update(init(), data));
        }

        /***
         * @brief compute the one-shot CRC over a raw byte buffer
         * @param data pointer to input bytes (must be non-null when `size > 0`)
         * @param size number of input bytes
         * @return finalized CRC value
         */
        [[nodiscard]] static WidthT compute(const void* data, std::size_t size) noexcept
        {
            return finalize(update(init(), data, size));
        }

    private:
        /***
         * @brief generate the 256-entry lookup table at compile time
         */
        [[nodiscard]] static constexpr std::array<WidthT, 256U> makeTable() noexcept
        {
            std::array<WidthT, 256U> table {};
            if constexpr (RefIn)
            {
                const WidthT ref_poly = details::reflectBits(Poly);
                for (std::size_t i = 0U; i < 256U; ++i)
                {
                    WidthT val = static_cast<WidthT>(i);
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
                    table[i] = val;
                }
            }
            else
            {
                constexpr WidthT kTopBit = static_cast<WidthT>(WidthT { 1U } << (kBitWidth - 1U));
                for (std::size_t i = 0U; i < 256U; ++i)
                {
                    WidthT val = static_cast<WidthT>(static_cast<WidthT>(i) << (kBitWidth - 8U));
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
                    table[i] = val;
                }
            }
            return table;
        }

        /***
         * @brief compile-time 256-entry lookup table
         */
        static constexpr std::array<WidthT, 256U> kTable = makeTable();
    };

    /***
     * @brief standard CRC-8/SMBUS (`poly=0x07`, `init=0x00`, check `0xF4`)
     */
    using Crc8 = Crc<std::uint8_t, 0x07U, 0x00U, false, false, 0x00U>;

    /***
     * @brief CRC-8/MAXIM 1-Wire (`poly=0x31`, `init=0x00`, reflected, check `0xA1`)
     */
    using Crc8Maxim = Crc<std::uint8_t, 0x31U, 0x00U, true, true, 0x00U>;

    /***
     * @brief CRC-16/CCITT-FALSE (`poly=0x1021`, `init=0xFFFF`, check `0x29B1`)
     */
    using Crc16Ccitt = Crc<std::uint16_t, 0x1021U, 0xFFFFU, false, false, 0x0000U>;

    /***
     * @brief CRC-16/MODBUS (`poly=0x8005`, `init=0xFFFF`, reflected, check `0x4B37`)
     */
    using Crc16Modbus = Crc<std::uint16_t, 0x8005U, 0xFFFFU, true, true, 0x0000U>;

    /***
     * @brief CRC-32 IEEE 802.3 (`poly=0x04C11DB7`, `init=0xFFFFFFFF`, reflected,
     *        check `0xCBF43926`)
     */
    using Crc32 = Crc<std::uint32_t, 0x04C11DB7U, 0xFFFFFFFFU, true, true, 0xFFFFFFFFU>;

    /***
     * @brief CRC-32C Castagnoli (`poly=0x1EDC6F41`, `init=0xFFFFFFFF`, reflected,
     *        check `0xE3069283`)
     */
    using Crc32c = Crc<std::uint32_t, 0x1EDC6F41U, 0xFFFFFFFFU, true, true, 0xFFFFFFFFU>;

    /***
     * @brief compute one-shot CRC-8/SMBUS over a byte span
     * @param data input byte span
     * @return CRC-8/SMBUS checksum
     */
    [[nodiscard]] inline constexpr std::uint8_t crc8(std::span<const std::byte> data) noexcept
    {
        return Crc8::compute(data);
    }

    /***
     * @brief compute one-shot CRC-8/SMBUS over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-8/SMBUS checksum
     */
    [[nodiscard]] inline std::uint8_t crc8(const void* data, std::size_t size) noexcept
    {
        return Crc8::compute(data, size);
    }

    /***
     * @brief compute one-shot CRC-8/MAXIM over a byte span
     * @param data input byte span
     * @return CRC-8/MAXIM checksum
     */
    [[nodiscard]] inline constexpr std::uint8_t crc8Maxim(std::span<const std::byte> data) noexcept
    {
        return Crc8Maxim::compute(data);
    }

    /***
     * @brief compute one-shot CRC-8/MAXIM over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-8/MAXIM checksum
     */
    [[nodiscard]] inline std::uint8_t crc8Maxim(const void* data, std::size_t size) noexcept
    {
        return Crc8Maxim::compute(data, size);
    }

    /***
     * @brief compute one-shot CRC-16/CCITT-FALSE over a byte span
     * @param data input byte span
     * @return CRC-16/CCITT-FALSE checksum
     */
    [[nodiscard]] inline constexpr std::uint16_t
    crc16Ccitt(std::span<const std::byte> data) noexcept
    {
        return Crc16Ccitt::compute(data);
    }

    /***
     * @brief compute one-shot CRC-16/CCITT-FALSE over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-16/CCITT-FALSE checksum
     */
    [[nodiscard]] inline std::uint16_t crc16Ccitt(const void* data, std::size_t size) noexcept
    {
        return Crc16Ccitt::compute(data, size);
    }

    /***
     * @brief compute one-shot CRC-16/MODBUS over a byte span
     * @param data input byte span
     * @return CRC-16/MODBUS checksum
     */
    [[nodiscard]] inline constexpr std::uint16_t
    crc16Modbus(std::span<const std::byte> data) noexcept
    {
        return Crc16Modbus::compute(data);
    }

    /***
     * @brief compute one-shot CRC-16/MODBUS over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-16/MODBUS checksum
     */
    [[nodiscard]] inline std::uint16_t crc16Modbus(const void* data, std::size_t size) noexcept
    {
        return Crc16Modbus::compute(data, size);
    }

    /***
     * @brief compute one-shot CRC-32 (IEEE 802.3) over a byte span
     * @param data input byte span
     * @return CRC-32 checksum
     */
    [[nodiscard]] inline constexpr std::uint32_t crc32(std::span<const std::byte> data) noexcept
    {
        return Crc32::compute(data);
    }

    /***
     * @brief compute one-shot CRC-32 (IEEE 802.3) over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-32 checksum
     */
    [[nodiscard]] inline std::uint32_t crc32(const void* data, std::size_t size) noexcept
    {
        return Crc32::compute(data, size);
    }

    /***
     * @brief compute one-shot CRC-32C (Castagnoli) over a byte span
     * @param data input byte span
     * @return CRC-32C checksum
     */
    [[nodiscard]] inline constexpr std::uint32_t crc32c(std::span<const std::byte> data) noexcept
    {
        return Crc32c::compute(data);
    }

    /***
     * @brief compute one-shot CRC-32C (Castagnoli) over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-32C checksum
     */
    [[nodiscard]] inline std::uint32_t crc32c(const void* data, std::size_t size) noexcept
    {
        return Crc32c::compute(data, size);
    }

} // namespace utils
} // namespace miniawarch

#endif //! UTILS__CRC_HPP
