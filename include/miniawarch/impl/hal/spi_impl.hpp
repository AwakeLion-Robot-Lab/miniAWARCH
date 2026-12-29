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

#ifndef IMPL__HAL__SPI_IMPL_HPP
#define IMPL__HAL__SPI_IMPL_HPP

// C++ standard library
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <linux/ioctl.h>
#include <linux/spi/spidev.h>
#include <sys/ioctl.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/hal/spi.hpp"

namespace mar {
namespace hal {
    namespace details {
        inline constexpr std::size_t kMaxSPIPathLen = 255U;

        inline void setSPIError(int* out, int err) noexcept
        {
            if (out != nullptr)
            {
                *out = err;
            }
        }

        [[nodiscard]] inline constexpr bool isValidSPIMode(SPIMode mode) noexcept
        {
            return mode == SPIMode::Mode0 || mode == SPIMode::Mode1 || mode == SPIMode::Mode2
                || mode == SPIMode::Mode3;
        }

        [[nodiscard]] inline constexpr bool isValidSPIBitOrder(SPIBitOrder order) noexcept
        {
            return order == SPIBitOrder::MSBFirst || order == SPIBitOrder::LSBFirst;
        }

        [[nodiscard]] inline constexpr const char*
        validateSPIOptionMessage(const SPIOption& opt) noexcept
        {
            if (!isValidSPIMode(opt.mode))
            {
                return "SPIOption: invalid SPIMode";
            }
            if (!isValidSPIBitOrder(opt.bit_order))
            {
                return "SPIOption: invalid SPIBitOrder";
            }
            if (opt.max_speed_hz == 0U)
            {
                return "SPIOption: max_speed_hz must be strictly positive";
            }
            if (opt.bits_per_word < 1U || opt.bits_per_word > 32U)
            {
                return "SPIOption: bits_per_word must be in [1, 32]";
            }
            if (opt.cs_high && opt.no_cs)
            {
                return "SPIOption: cs_high and no_cs cannot both be true";
            }
            return nullptr;
        }

        /* Compute SPI_IOC_MESSAGE(count) without C99 VLA `char[SPI_MSGSIZE(count)]`. */
        [[nodiscard]] inline constexpr unsigned long spiMessageIoctl(std::size_t count) noexcept
        {
            const std::size_t payload_bytes = count * sizeof(struct spi_ioc_transfer);
            return static_cast<unsigned long>(_IOC(_IOC_WRITE, SPI_IOC_MAGIC, 0U, payload_bytes));
        }

        static_assert(
            spiMessageIoctl(1U) == static_cast<unsigned long>(SPI_IOC_MESSAGE(1)),
            "spiMessageIoctl(1) must match kernel SPI_IOC_MESSAGE(1)"
        );
        static_assert(
            spiMessageIoctl(2U) == static_cast<unsigned long>(SPI_IOC_MESSAGE(2)),
            "spiMessageIoctl(2) must match kernel SPI_IOC_MESSAGE(2)"
        );

        [[nodiscard]] inline constexpr std::uint32_t encodeSPIMode32(const SPIOption& opt) noexcept
        {
            std::uint32_t flags = 0U;
            switch (opt.mode)
            {
                case SPIMode::Mode0:
                    flags = static_cast<std::uint32_t>(SPI_MODE_0);
                    break;
                case SPIMode::Mode1:
                    flags = static_cast<std::uint32_t>(SPI_MODE_1);
                    break;
                case SPIMode::Mode2:
                    flags = static_cast<std::uint32_t>(SPI_MODE_2);
                    break;
                case SPIMode::Mode3:
                    flags = static_cast<std::uint32_t>(SPI_MODE_3);
                    break;
            }
            if (opt.bit_order == SPIBitOrder::LSBFirst)
            {
                flags |= static_cast<std::uint32_t>(SPI_LSB_FIRST);
            }
            if (opt.cs_high)
            {
                flags |= static_cast<std::uint32_t>(SPI_CS_HIGH);
            }
            if (opt.no_cs)
            {
                flags |= static_cast<std::uint32_t>(SPI_NO_CS);
            }
            if (opt.three_wire)
            {
                flags |= static_cast<std::uint32_t>(SPI_3WIRE);
            }
            if (opt.loopback)
            {
                flags |= static_cast<std::uint32_t>(SPI_LOOP);
            }
            return flags;
        }

        [[nodiscard]] inline bool
        applySPIOption(int fd, const SPIOption& opt, int& out_errno) noexcept
        {
            std::uint32_t mode32 = encodeSPIMode32(opt);
            if (::ioctl(fd, SPI_IOC_WR_MODE32, &mode32) != 0)
            {
                const int err = errno;
                if ((err == ENOTTY || err == EINVAL) && (mode32 & ~0xFFU) == 0U)
                {
                    std::uint8_t mode8 = static_cast<std::uint8_t>(mode32);
                    if (::ioctl(fd, SPI_IOC_WR_MODE, &mode8) != 0)
                    {
                        out_errno = errno;
                        return false;
                    }
                }
                else
                {
                    out_errno = err;
                    return false;
                }
            }

            std::uint8_t lsb = opt.bit_order == SPIBitOrder::LSBFirst ? 1U : 0U;
            if (::ioctl(fd, SPI_IOC_WR_LSB_FIRST, &lsb) != 0)
            {
                const int err = errno;
                if (lsb != 0U || (err != EINVAL && err != ENOTTY && err != EOPNOTSUPP))
                {
                    out_errno = err;
                    return false;
                }
            }

            std::uint8_t bpw = opt.bits_per_word;
            if (::ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bpw) != 0)
            {
                out_errno = errno;
                return false;
            }

            std::uint32_t speed = opt.max_speed_hz;
            if (::ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &speed) != 0)
            {
                out_errno = errno;
                return false;
            }
            return true;
        }

        [[nodiscard]] inline bool
        encodeSPITransfer(const SPITransfer& src, struct spi_ioc_transfer& dst) noexcept
        {
            const std::size_t tx_len = src.tx.size();
            const std::size_t rx_len = src.rx.size();
            if (tx_len == 0U && rx_len == 0U)
            {
                return false;
            }
            if (tx_len != 0U && rx_len != 0U && tx_len != rx_len)
            {
                return false;
            }
            const std::size_t len = tx_len != 0U ? tx_len : rx_len;
            if (len > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
            {
                return false;
            }
            if (src.bits_per_word > 32U)
            {
                return false;
            }

            dst = {};
            dst.tx_buf = tx_len != 0U
                ? static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(src.tx.data()))
                : 0ULL;
            dst.rx_buf = rx_len != 0U
                ? static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(src.rx.data()))
                : 0ULL;
            dst.len = static_cast<std::uint32_t>(len);
            dst.speed_hz = src.speed_hz;
            dst.delay_usecs = src.delay_us;
            dst.bits_per_word = src.bits_per_word;
            dst.cs_change = src.cs_change ? 1U : 0U;
            dst.word_delay_usecs = src.word_delay_us;
            return true;
        }
    } // namespace details

    constexpr std::string_view toString(SPIMode mode) noexcept
    {
        switch (mode)
        {
            case SPIMode::Mode0:
                return "Mode0";
            case SPIMode::Mode1:
                return "Mode1";
            case SPIMode::Mode2:
                return "Mode2";
            case SPIMode::Mode3:
                return "Mode3";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(SPIBitOrder order) noexcept
    {
        switch (order)
        {
            case SPIBitOrder::MSBFirst:
                return "MSBFirst";
            case SPIBitOrder::LSBFirst:
                return "LSBFirst";
            default:
                return "Unknown";
        }
    }

    inline void SPIOption::validate() const
    {
        if (const char* msg = details::validateSPIOptionMessage(*this); msg != nullptr)
        {
            throw std::invalid_argument(msg);
        }
    }

    inline SPI::SPI(std::string_view device, const SPIOption& opt)
    {
        open(device, opt);
    }

    inline SPI::~SPI() noexcept
    {
        close();
    }

    inline SPI::SPI(SPI&& other) noexcept: fd_(std::exchange(other.fd_, -1)) {}

    inline SPI& SPI::operator=(SPI&& other) noexcept
    {
        if (this != &other)
        {
            close();
            fd_ = std::exchange(other.fd_, -1);
        }
        return *this;
    }

    inline bool
    SPI::tryOpen(std::string_view device, const SPIOption& opt, int* error_code) noexcept
    {
        close();

        if (device.empty() || details::validateSPIOptionMessage(opt) != nullptr)
        {
            details::setSPIError(error_code, EINVAL);
            return false;
        }
        if (device.size() > details::kMaxSPIPathLen)
        {
            details::setSPIError(error_code, ENAMETOOLONG);
            return false;
        }

        char path_buf[details::kMaxSPIPathLen + 1U];
        std::memcpy(path_buf, device.data(), device.size());
        path_buf[device.size()] = '\0';

        int fd = -1;
        do
        {
            fd = ::open(path_buf, O_RDWR | O_CLOEXEC);
        } while (fd < 0 && errno == EINTR);

        if (fd < 0)
        {
            details::setSPIError(error_code, errno);
            return false;
        }

        int ioctl_err = 0;
        if (!details::applySPIOption(fd, opt, ioctl_err))
        {
            (void)::close(fd);
            details::setSPIError(error_code, ioctl_err);
            return false;
        }

        fd_ = fd;
        details::setSPIError(error_code, 0);
        return true;
    }

    inline void SPI::open(std::string_view device, const SPIOption& opt)
    {
        if (device.empty())
        {
            throw std::invalid_argument("SPI::open: device path must not be empty");
        }
        opt.validate();

        int err = 0;
        if (!tryOpen(device, opt, &err))
        {
            throw std::system_error(
                err,
                std::generic_category(),
                "SPI::open failed for '" + std::string(device) + "'"
            );
        }
    }

    inline void SPI::close() noexcept
    {
        const int fd = std::exchange(fd_, -1);
        if (fd >= 0)
        {
            (void)::close(fd);
        }
    }

    inline void SPI::setOption(const SPIOption& opt)
    {
        if (fd_ < 0)
        {
            throw std::logic_error("SPI::setOption: device is not open");
        }
        opt.validate();
        int err = 0;
        if (!details::applySPIOption(fd_, opt, err))
        {
            throw std::system_error(err, std::generic_category(), "SPI::setOption failed");
        }
    }

    inline SPIOption SPI::getOption() const
    {
        if (fd_ < 0)
        {
            throw std::logic_error("SPI::getOption: device is not open");
        }

        std::uint32_t mode32 = 0U;
        if (::ioctl(fd_, SPI_IOC_RD_MODE32, &mode32) != 0)
        {
            std::uint8_t mode8 = 0U;
            if (::ioctl(fd_, SPI_IOC_RD_MODE, &mode8) != 0)
            {
                throw std::system_error(errno, std::generic_category(), "SPI::getOption: RD_MODE");
            }
            mode32 = mode8;
        }

        std::uint8_t bpw = 0U;
        if (::ioctl(fd_, SPI_IOC_RD_BITS_PER_WORD, &bpw) != 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "SPI::getOption: RD_BITS_PER_WORD"
            );
        }

        std::uint32_t speed = 0U;
        if (::ioctl(fd_, SPI_IOC_RD_MAX_SPEED_HZ, &speed) != 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "SPI::getOption: RD_MAX_SPEED_HZ"
            );
        }

        SPIOption opt {};
        switch (mode32 & static_cast<std::uint32_t>(SPI_MODE_3))
        {
            case SPI_MODE_0:
                opt.mode = SPIMode::Mode0;
                break;
            case SPI_MODE_1:
                opt.mode = SPIMode::Mode1;
                break;
            case SPI_MODE_2:
                opt.mode = SPIMode::Mode2;
                break;
            case SPI_MODE_3:
            default:
                opt.mode = SPIMode::Mode3;
                break;
        }
        opt.bit_order = (mode32 & static_cast<std::uint32_t>(SPI_LSB_FIRST)) != 0U
            ? SPIBitOrder::LSBFirst
            : SPIBitOrder::MSBFirst;
        opt.cs_high = (mode32 & static_cast<std::uint32_t>(SPI_CS_HIGH)) != 0U;
        opt.no_cs = (mode32 & static_cast<std::uint32_t>(SPI_NO_CS)) != 0U;
        opt.three_wire = (mode32 & static_cast<std::uint32_t>(SPI_3WIRE)) != 0U;
        opt.loopback = (mode32 & static_cast<std::uint32_t>(SPI_LOOP)) != 0U;
        opt.bits_per_word = bpw == 0U ? 8U : bpw;
        opt.max_speed_hz = speed;
        return opt;
    }

    inline void SPI::setMaxSpeedHz(std::uint32_t speed_hz)
    {
        if (fd_ < 0)
        {
            throw std::logic_error("SPI::setMaxSpeedHz: device is not open");
        }
        if (speed_hz == 0U)
        {
            throw std::invalid_argument("SPI::setMaxSpeedHz: speed_hz must be strictly positive");
        }
        if (::ioctl(fd_, SPI_IOC_WR_MAX_SPEED_HZ, &speed_hz) != 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "SPI::setMaxSpeedHz: WR_MAX_SPEED_HZ"
            );
        }
    }

    inline bool SPI::isOpen() const noexcept
    {
        return fd_ >= 0;
    }

    inline int SPI::getFD() const noexcept
    {
        return fd_;
    }

    inline bool SPI::transferBatch(
        std::span<const SPITransfer> transfers,
        int* error_code
    ) noexcept
    {
        if (fd_ < 0)
        {
            details::setSPIError(error_code, EBADF);
            return false;
        }
        if (transfers.empty() || transfers.size() > kMaxBatchTransfers)
        {
            details::setSPIError(error_code, EINVAL);
            return false;
        }

        std::array<struct spi_ioc_transfer, kMaxBatchTransfers> raw {};
        for (std::size_t i = 0U; i < transfers.size(); ++i)
        {
            if (!details::encodeSPITransfer(transfers[i], raw[i]))
            {
                details::setSPIError(error_code, EINVAL);
                return false;
            }
        }

        int rc = -1;
        do
        {
            rc = ::ioctl(fd_, details::spiMessageIoctl(transfers.size()), raw.data());
        } while (rc < 0 && errno == EINTR);

        if (rc < 0)
        {
            details::setSPIError(error_code, errno);
            return false;
        }
        details::setSPIError(error_code, 0);
        return true;
    }

    inline bool SPI::transfer(const SPITransfer& xfer, int* error_code) noexcept
    {
        return transferBatch(std::span<const SPITransfer>(&xfer, 1U), error_code);
    }

    inline bool SPI::transfer(
        std::span<const std::byte> tx,
        std::span<std::byte> rx,
        int* error_code
    ) noexcept
    {
        const SPITransfer xfer { tx, rx };
        return transfer(xfer, error_code);
    }

    inline bool SPI::write(std::span<const std::byte> tx, int* error_code) noexcept
    {
        return transfer(tx, {}, error_code);
    }

    inline bool SPI::read(std::span<std::byte> rx, int* error_code) noexcept
    {
        return transfer({}, rx, error_code);
    }

    inline bool SPI::writeThenRead(
        std::span<const std::byte> tx,
        std::span<std::byte> rx,
        int* error_code
    ) noexcept
    {
        const std::array<SPITransfer, 2U> batch {
            SPITransfer { tx, {} },
            SPITransfer { {}, rx },
        };
        return transferBatch(batch, error_code);
    }

} // namespace hal
} // namespace mar

#endif //! IMPL__HAL__SPI_IMPL_HPP
