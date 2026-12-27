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
//   from Kronuz/crc32c (MIT License).
// - Compact 4-bit nibble GF(2) skip-table layout ([8][16]) adapted from
//   google/crc32c (BSD-3-Clause License).
// - x86_64 AVX-512 + VPCLMULQDQ + SSE4.2 CRC-32C fusion kernel (v3s1_s3) adapted
//   from corsix/fast-crc32 (MIT / zlib License).
// - x86_64 PCLMULQDQ / VPCLMULQDQ CRC-32 (IEEE 802.3) parallel folding and
//   two-stage Barrett reduction adapted from zlib-ng (zlib License).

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
         * @brief supported unsigned CRC register widths (8, 16, or 32 bits)
         * @tparam T candidate unsigned integer type
         */
        template<typename T>
        concept CrcWidthCpt = std::same_as<T, std::uint8_t> || std::same_as<T, std::uint16_t>
            || std::same_as<T, std::uint32_t>;

        /***
         * @brief reverse the bit order of an unsigned 8-, 16-, or 32-bit value
         * @tparam WidthT unsigned CRC register type
         * @param value input bits
         * @return bit-reflected value
         */
        template<CrcWidthCpt WidthT>
        [[nodiscard]] constexpr WidthT reflectBits(WidthT value) noexcept;

        /***
         * @brief compute a * b modulo a reflected 32-bit CRC polynomial in GF(2)
         * @tparam RefPoly bit-reflected 32-bit generator polynomial
         * @param a first operand
         * @param b second operand
         * @return product modulo `RefPoly`
         */
        template<std::uint32_t RefPoly>
        [[nodiscard]] constexpr std::uint32_t
        gf2Multiply(std::uint32_t a, std::uint32_t b) noexcept;

        /***
         * @brief compute x^(8 * bytes) modulo a reflected 32-bit CRC polynomial
         * @tparam RefPoly bit-reflected 32-bit generator polynomial
         * @param bytes number of zero bytes to advance
         * @return GF(2) shift factor
         */
        template<std::uint32_t RefPoly>
        [[nodiscard]] constexpr std::uint32_t gf2ShiftFactor(std::uint64_t bytes) noexcept;

        /***
         * @brief advance a raw running state via compile-time Slicing-by-8 tables
         * @tparam WidthT unsigned CRC register type
         * @tparam Poly normal (MSB-first) generator polynomial
         * @tparam RefIn true to process each input byte LSB-first
         * @param state running raw CRC state
         * @param data input byte pointer
         * @param size input byte count
         * @return updated raw CRC state
         */
        template<CrcWidthCpt WidthT, WidthT Poly, bool RefIn>
        [[nodiscard]] WidthT
        sliceUpdate(WidthT state, const std::uint8_t* data, std::size_t size) noexcept;

        /***
         * @brief update raw IEEE CRC-32 state using runtime-selected hardware or Slicing-by-8
         * @param state running raw CRC-32 state (pre-`XorOut`)
         * @param data input byte pointer
         * @param size input byte count
         * @return updated raw CRC-32 state
         */
        [[nodiscard]] inline std::uint32_t
        crc32HardwareUpdate(std::uint32_t state, const std::uint8_t* data, std::size_t size) noexcept;

        /***
         * @brief update raw Castagnoli CRC-32C state using runtime-selected hardware or Slicing-by-8
         * @param state running raw CRC-32C state (pre-`XorOut`)
         * @param data input byte pointer
         * @param size input byte count
         * @return updated raw CRC-32C state
         */
        [[nodiscard]] inline std::uint32_t
        crc32cHardwareUpdate(std::uint32_t state, const std::uint8_t* data, std::size_t size) noexcept;
    } // namespace details

    /***
     * @brief hardware-accelerated and compile-time table-driven cyclic redundancy check engine
     * @tparam WidthT unsigned register width (`uint8_t`, `uint16_t`, or `uint32_t`)
     * @tparam Poly normal (MSB-first) generator polynomial without the implicit top bit
     * @tparam Init initial CRC register value before reflection
     * @tparam RefIn true to process each input byte LSB-first
     * @tparam RefOut true to reflect the final register before `XorOut`
     * @tparam XorOut final XOR mask applied to the register
     * @details dispatches runtime CRC-32 (IEEE 802.3) and CRC-32C (Castagnoli) updates to
     *          CPU-detected hardware kernels (x86_64 AVX-512 VPCLMULQDQ / SSE4.2 / PCLMULQDQ and
     *          AArch64 ARMv8 CRC32 interleaved lanes) without global ISA flags, falls back to
     *          compile-time Slicing-by-8 tables for all widths and CPUs without hardware
     *          instructions, and evaluates cleanly in `constexpr` contexts with zero heap allocation
     */
    template<
        details::CrcWidthCpt WidthT,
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
        [[nodiscard]] static constexpr WidthT init() noexcept;

        /***
         * @brief fold one byte into a running CRC state
         * @param state running state from `init()` or a prior `update()`
         * @param value next input byte
         * @return updated running state
         */
        [[nodiscard]] static constexpr WidthT update(WidthT state, std::byte value) noexcept;

        /***
         * @brief fold a contiguous byte span into a running CRC state
         * @param state running state from `init()` or a prior `update()`
         * @param data input byte span
         * @return updated running state
         */
        [[nodiscard]] static constexpr WidthT
        update(WidthT state, std::span<const std::byte> data) noexcept;

        /***
         * @brief fold a raw buffer into a running CRC state
         * @param state running state from `init()` or a prior `update()`
         * @param data pointer to input bytes (must be non-null when `size > 0`)
         * @param size number of input bytes
         * @return updated running state
         */
        [[nodiscard]] static WidthT
        update(WidthT state, const void* data, std::size_t size) noexcept;

        /***
         * @brief finalize a running CRC state into the final checksum value
         * @param state running state from `init()` or `update()`
         * @return finalized CRC value
         */
        [[nodiscard]] static constexpr WidthT finalize(WidthT state) noexcept;

        /***
         * @brief compute the one-shot CRC over a byte span
         * @param data input byte span
         * @return finalized CRC value
         */
        [[nodiscard]] static constexpr WidthT compute(std::span<const std::byte> data) noexcept;

        /***
         * @brief compute the one-shot CRC over a raw byte buffer
         * @param data pointer to input bytes (must be non-null when `size > 0`)
         * @param size number of input bytes
         * @return finalized CRC value
         */
        [[nodiscard]] static WidthT compute(const void* data, std::size_t size) noexcept;

        /***
         * @brief combine two finalized reflected 32-bit CRCs for concatenated buffers `A || B`
         * @param crc_a finalized CRC of prefix buffer `A`
         * @param crc_b finalized CRC of suffix buffer `B`
         * @param size_b byte length of suffix buffer `B`
         * @return finalized CRC of `A || B` without rereading either buffer
         */
        [[nodiscard]] static constexpr std::uint32_t
        combine(std::uint32_t crc_a, std::uint32_t crc_b, std::uint64_t size_b) noexcept
            requires(std::same_as<WidthT, std::uint32_t> && RefIn && RefOut);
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
    [[nodiscard]] inline constexpr std::uint8_t crc8(std::span<const std::byte> data) noexcept;

    /***
     * @brief compute one-shot CRC-8/SMBUS over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-8/SMBUS checksum
     */
    [[nodiscard]] inline std::uint8_t crc8(const void* data, std::size_t size) noexcept;

    /***
     * @brief compute one-shot CRC-8/MAXIM over a byte span
     * @param data input byte span
     * @return CRC-8/MAXIM checksum
     */
    [[nodiscard]] inline constexpr std::uint8_t crc8Maxim(std::span<const std::byte> data) noexcept;

    /***
     * @brief compute one-shot CRC-8/MAXIM over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-8/MAXIM checksum
     */
    [[nodiscard]] inline std::uint8_t crc8Maxim(const void* data, std::size_t size) noexcept;

    /***
     * @brief compute one-shot CRC-16/CCITT-FALSE over a byte span
     * @param data input byte span
     * @return CRC-16/CCITT-FALSE checksum
     */
    [[nodiscard]] inline constexpr std::uint16_t
    crc16Ccitt(std::span<const std::byte> data) noexcept;

    /***
     * @brief compute one-shot CRC-16/CCITT-FALSE over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-16/CCITT-FALSE checksum
     */
    [[nodiscard]] inline std::uint16_t crc16Ccitt(const void* data, std::size_t size) noexcept;

    /***
     * @brief compute one-shot CRC-16/MODBUS over a byte span
     * @param data input byte span
     * @return CRC-16/MODBUS checksum
     */
    [[nodiscard]] inline constexpr std::uint16_t
    crc16Modbus(std::span<const std::byte> data) noexcept;

    /***
     * @brief compute one-shot CRC-16/MODBUS over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-16/MODBUS checksum
     */
    [[nodiscard]] inline std::uint16_t crc16Modbus(const void* data, std::size_t size) noexcept;

    /***
     * @brief compute one-shot CRC-32 (IEEE 802.3) over a byte span
     * @param data input byte span
     * @return CRC-32 checksum
     */
    [[nodiscard]] inline constexpr std::uint32_t crc32(std::span<const std::byte> data) noexcept;

    /***
     * @brief compute one-shot CRC-32 (IEEE 802.3) over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-32 checksum
     */
    [[nodiscard]] inline std::uint32_t crc32(const void* data, std::size_t size) noexcept;

    /***
     * @brief combine two finalized CRC-32 (IEEE 802.3) values for concatenated data `A || B`
     * @param crc_a finalized CRC-32 of `A`
     * @param crc_b finalized CRC-32 of `B`
     * @param size_b byte length of `B`
     * @return finalized CRC-32 of `A || B`
     */
    [[nodiscard]] inline constexpr std::uint32_t
    crc32Combine(std::uint32_t crc_a, std::uint32_t crc_b, std::uint64_t size_b) noexcept;

    /***
     * @brief compute one-shot CRC-32C (Castagnoli) over a byte span
     * @param data input byte span
     * @return CRC-32C checksum
     */
    [[nodiscard]] inline constexpr std::uint32_t crc32c(std::span<const std::byte> data) noexcept;

    /***
     * @brief compute one-shot CRC-32C (Castagnoli) over a raw buffer
     * @param data input buffer pointer
     * @param size input byte count
     * @return CRC-32C checksum
     */
    [[nodiscard]] inline std::uint32_t crc32c(const void* data, std::size_t size) noexcept;

    /***
     * @brief combine two finalized CRC-32C (Castagnoli) values for concatenated data `A || B`
     * @param crc_a finalized CRC-32C of `A`
     * @param crc_b finalized CRC-32C of `B`
     * @param size_b byte length of `B`
     * @return finalized CRC-32C of `A || B`
     */
    [[nodiscard]] inline constexpr std::uint32_t
    crc32cCombine(std::uint32_t crc_a, std::uint32_t crc_b, std::uint64_t size_b) noexcept;

} // namespace utils

using utils::Crc;
using utils::Crc16Ccitt;
using utils::Crc16Modbus;
using utils::Crc32;
using utils::Crc32c;
using utils::Crc8;
using utils::Crc8Maxim;
using utils::crc16Ccitt;
using utils::crc16Modbus;
using utils::crc32;
using utils::crc32c;
using utils::crc32cCombine;
using utils::crc32Combine;
using utils::crc8;
using utils::crc8Maxim;
} // namespace mar

#include "miniawarch/impl/utils/crc_impl.hpp"

#endif //! UTILS__CRC_HPP
