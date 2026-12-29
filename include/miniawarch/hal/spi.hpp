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

#ifndef HAL__SPI_HPP
#define HAL__SPI_HPP

// C++ standard library
#include <cstddef>
#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief Linux hardware abstraction layer for generic peripheral interfaces
 */
namespace hal {
    /***
     * @brief SPI clock polarity (CPOL) and clock phase (CPHA) mode
     */
    enum class SPIMode : std::uint8_t {
        /***
         * @brief CPOL = 0, CPHA = 0 (`SPI_MODE_0`)
         */
        Mode0 = 0U,

        /***
         * @brief CPOL = 0, CPHA = 1 (`SPI_MODE_1`)
         */
        Mode1 = 1U,

        /***
         * @brief CPOL = 1, CPHA = 0 (`SPI_MODE_2`)
         */
        Mode2 = 2U,

        /***
         * @brief CPOL = 1, CPHA = 1 (`SPI_MODE_3`)
         */
        Mode3 = 3U,
    };

    /***
     * @brief SPI serial bit transmission order
     */
    enum class SPIBitOrder : std::uint8_t {
        /***
         * @brief most significant bit transmitted first
         */
        MSBFirst = 0U,

        /***
         * @brief least significant bit transmitted first (`SPI_LSB_FIRST`)
         */
        LSBFirst = 1U,
    };

    /***
     * @brief format an `SPIMode` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(SPIMode mode) noexcept;

    /***
     * @brief format an `SPIBitOrder` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(SPIBitOrder order) noexcept;

    /***
     * @brief configuration options for a Linux `spidev` device
     */
    struct SPIOption {
        /***
         * @brief clock polarity and phase mode
         */
        SPIMode mode { SPIMode::Mode0 };

        /***
         * @brief default maximum serial clock frequency in Hz (`> 0`)
         */
        std::uint32_t max_speed_hz { 1'000'000U };

        /***
         * @brief bits per SPI transfer word (`1..32`, typically `8`)
         */
        std::uint8_t bits_per_word { 8U };

        /***
         * @brief bit shift order (`MSBFirst` or `LSBFirst`)
         */
        SPIBitOrder bit_order { SPIBitOrder::MSBFirst };

        /***
         * @brief chip-select active-high polarity (`SPI_CS_HIGH`)
         */
        bool cs_high { false };

        /***
         * @brief disable hardware chip-select assertion (`SPI_NO_CS`)
         */
        bool no_cs { false };

        /***
         * @brief bidirectional single-data-line 3-wire mode (`SPI_3WIRE`)
         */
        bool three_wire { false };

        /***
         * @brief internal controller loopback mode (`SPI_LOOP`)
         */
        bool loopback { false };

        /***
         * @brief validate all fields and cross-field constraints
         * @throw std::invalid_argument on invalid enum, zero speed, invalid word width, or
         *                              conflicting `cs_high && no_cs`
         */
        void validate() const;

        /***
         * @brief compare two SPI option sets for equality
         */
        [[nodiscard]] constexpr bool operator==(const SPIOption&) const noexcept = default;
    };

    /***
     * @brief single SPI transfer segment mapped directly onto `struct spi_ioc_transfer`
     * @details set both `tx` and `rx` (equal length) for full-duplex, only `tx` for write-only,
     *          or only `rx` for read-only. Zero `speed_hz` or `bits_per_word` inherits the
     *          device defaults configured via `SPIOption`.
     */
    struct SPITransfer {
        /***
         * @brief transmit bytes (`empty()` shifts out zeros during receive)
         */
        std::span<const std::byte> tx {};

        /***
         * @brief receive buffer (`empty()` discards incoming bytes)
         */
        std::span<std::byte> rx {};

        /***
         * @brief optional per-segment clock speed override in Hz (`0` uses device default)
         */
        std::uint32_t speed_hz { 0U };

        /***
         * @brief optional post-transfer delay in microseconds before chip-select update
         */
        std::uint16_t delay_us { 0U };

        /***
         * @brief optional per-segment word width override (`0` uses device default)
         */
        std::uint8_t bits_per_word { 0U };

        /***
         * @brief toggle chip-select before the next segment in a batch (`cs_change`)
         */
        bool cs_change { false };

        /***
         * @brief optional inter-word delay in microseconds (controller-dependent)
         */
        std::uint8_t word_delay_us { 0U };
    };

    /***
     * @brief move-only RAII Linux `spidev` bus device wrapper
     * @details wraps `/dev/spidevB.C` via `<linux/spi/spidev.h>` ioctls. Cold-path `open()`,
     *          `setOption()`, `getOption()`, and `setMaxSpeedHz()` validate parameters and fail
     *          fast with typed exceptions; hot-path `transfer()`, `transferBatch()`, `write()`,
     *          `read()`, and `writeThenRead()` execute `SPI_IOC_MESSAGE(N)` directly from inline
     *          storage with zero heap allocations.
     */
    class SPI {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<SPI>;

        /***
         * @brief maximum transfer segments executed atomically in one `transferBatch()` call
         */
        static constexpr std::size_t kMaxBatchTransfers = 16U;

        /***
         * @brief construct a closed `SPI` handle
         */
        SPI() noexcept = default;

        /***
         * @brief open and configure `device` (for example `"/dev/spidev0.0"`) with `opt`
         * @throw std::invalid_argument empty `device` or invalid `opt`
         * @throw std::system_error open or `spidev` ioctl failure
         */
        explicit SPI(std::string_view device, const SPIOption& opt = {});

        /***
         * @brief close the underlying `spidev` descriptor if open
         */
        ~SPI() noexcept;

        SPI(const SPI&) = delete;
        SPI& operator=(const SPI&) = delete;

        /***
         * @brief transfer descriptor ownership, leaving `other` closed
         */
        SPI(SPI&& other) noexcept;

        /***
         * @brief close any open descriptor and transfer ownership from `other`
         */
        SPI& operator=(SPI&& other) noexcept;

        /***
         * @brief close any previous device, then open and configure `device`
         * @throw std::invalid_argument empty `device` or invalid `opt`
         * @throw std::system_error open or `spidev` ioctl failure
         */
        void open(std::string_view device, const SPIOption& opt = {});

        /***
         * @brief non-throwing open for reconnect loops
         */
        [[nodiscard]] bool tryOpen(
            std::string_view device,
            const SPIOption& opt = {},
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief close the `spidev` descriptor if open (idempotent)
         */
        void close() noexcept;

        /***
         * @brief apply all SPI bus parameters to an open device
         * @throw std::logic_error device is not open
         * @throw std::invalid_argument invalid `opt`
         * @throw std::system_error `spidev` ioctl failure
         */
        void setOption(const SPIOption& opt);

        /***
         * @brief query live SPI mode, bit order, word width, and max speed from the kernel
         * @throw std::logic_error device is not open
         * @throw std::system_error `spidev` ioctl failure
         */
        [[nodiscard]] SPIOption getOption() const;

        /***
         * @brief update the default maximum SPI clock speed in Hz
         * @throw std::logic_error device is not open
         * @throw std::invalid_argument `speed_hz == 0`
         * @throw std::system_error `SPI_IOC_WR_MAX_SPEED_HZ` failure
         */
        void setMaxSpeedHz(std::uint32_t speed_hz);

        /***
         * @brief check whether the device holds a valid open descriptor
         */
        [[nodiscard]] bool isOpen() const noexcept;

        /***
         * @brief return the underlying Linux `spidev` file descriptor, or `-1` when closed
         */
        [[nodiscard]] int getFD() const noexcept;

        /***
         * @brief execute one full-duplex, write-only, or read-only SPI transfer (zero heap)
         */
        [[nodiscard]] bool transfer(
            std::span<const std::byte> tx,
            std::span<std::byte> rx,
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief execute one configured `SPITransfer` segment (zero heap)
         */
        [[nodiscard]] bool
        transfer(const SPITransfer& xfer, int* error_code = nullptr) noexcept;

        /***
         * @brief execute `1..kMaxBatchTransfers` segments atomically under one CS assertion
         */
        [[nodiscard]] bool transferBatch(
            std::span<const SPITransfer> transfers,
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief write `tx` bytes while discarding received data (zero heap)
         */
        [[nodiscard]] bool
        write(std::span<const std::byte> tx, int* error_code = nullptr) noexcept;

        /***
         * @brief read `rx` bytes while shifting out zeros (zero heap)
         */
        [[nodiscard]] bool read(std::span<std::byte> rx, int* error_code = nullptr) noexcept;

        /***
         * @brief atomically transmit `tx` followed by reading `rx` in one two-segment transaction
         */
        [[nodiscard]] bool writeThenRead(
            std::span<const std::byte> tx,
            std::span<std::byte> rx,
            int* error_code = nullptr
        ) noexcept;

    private:
        int fd_ { -1 };
    };

} // namespace hal

using hal::SPI;
using hal::SPIBitOrder;
using hal::SPIMode;
using hal::SPIOption;
using hal::SPITransfer;
using hal::toString;
} // namespace mar

#include "miniawarch/impl/hal/spi_impl.hpp"

#endif //! HAL__SPI_HPP
