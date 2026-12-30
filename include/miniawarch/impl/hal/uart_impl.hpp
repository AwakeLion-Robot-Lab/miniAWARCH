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

#ifndef IMPL__HAL__UART_IMPL_HPP
#define IMPL__HAL__UART_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <cctype>
#include <cerrno>
#include <charconv>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <linux/serial.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/hal/uart.hpp"

namespace mar {
namespace hal {
    namespace details {
        /* Binary-compatible mirror of Linux asm-generic `struct termios2` (44 B, NCCS == 19)
         * so header-only builds never clash with glibc `<termios.h>` (`NCCS == 32`). */
        struct kernel_termios2_t {
            std::uint32_t c_iflag { 0U };
            std::uint32_t c_oflag { 0U };
            std::uint32_t c_cflag { 0U };
            std::uint32_t c_lflag { 0U };
            std::uint8_t c_line { 0U };
            std::uint8_t c_cc[19] {};
            std::uint32_t c_ispeed { 0U };
            std::uint32_t c_ospeed { 0U };
        };

        static_assert(
            sizeof(kernel_termios2_t) == 44U,
            "Linux asm-generic termios2 ABI layout must occupy 44 bytes"
        );

        inline constexpr unsigned long kIoctlTCGETS2 = _IOR('T', 0x2AU, kernel_termios2_t);
        inline constexpr unsigned long kIoctlTCSETS2 = _IOW('T', 0x2BU, kernel_termios2_t);
        inline constexpr std::uint32_t kTermiosCBaudMask = 0x0000100FU;
        inline constexpr std::uint32_t kTermiosCIBaudMask = 0x100F0000U;
        inline constexpr std::uint32_t kTermiosBotherFlag = 0x00001000U;
        inline constexpr std::size_t kMaxDevicePathLen = 255U;

        inline void setUARTError(int* out, int err) noexcept
        {
            if (out != nullptr)
            {
                *out = err;
            }
        }

        [[nodiscard]] inline constexpr bool isValidUARTParity(UARTParity parity) noexcept
        {
            return parity == UARTParity::None || parity == UARTParity::Even
                || parity == UARTParity::Odd;
        }

        [[nodiscard]] inline constexpr const char*
        validateUARTOptionMessage(const UARTOption& opt) noexcept
        {
            if (opt.baud_rate == 0U)
            {
                return "UARTOption: baud_rate must be strictly positive";
            }
            if (opt.data_bits < 5U || opt.data_bits > 8U)
            {
                return "UARTOption: data_bits must be in [5, 8]";
            }
            if (opt.stop_bits != 1U && opt.stop_bits != 2U)
            {
                return "UARTOption: stop_bits must be 1 or 2";
            }
            if (!isValidUARTParity(opt.parity))
            {
                return "UARTOption: invalid UARTParity";
            }
            return nullptr;
        }

        [[nodiscard]] inline constexpr UARTIOResult classifyUARTErrno(int err) noexcept
        {
            if (err == EAGAIN || err == EWOULDBLOCK)
            {
                return UARTIOResult { 0U, UARTStatus::WouldBlock, err };
            }
            if (err == EIO || err == ENXIO || err == ENODEV || err == EPIPE || err == ECONNRESET
                || err == EBADF)
            {
                return UARTIOResult { 0U, UARTStatus::Disconnected, err };
            }
            return UARTIOResult { 0U, UARTStatus::Error, err };
        }

        inline void setTermios2Baud(kernel_termios2_t& tio, std::uint32_t baud_rate) noexcept
        {
            tio.c_cflag &= ~(kTermiosCBaudMask | kTermiosCIBaudMask);
            tio.c_cflag |= kTermiosBotherFlag;
            tio.c_ispeed = baud_rate;
            tio.c_ospeed = baud_rate;
        }

        [[nodiscard]] inline bool
        applyTermios2(int fd, const UARTOption& opt, int& out_errno) noexcept
        {
            kernel_termios2_t tio {};
            if (::ioctl(fd, kIoctlTCGETS2, &tio) != 0)
            {
                out_errno = errno;
                return false;
            }

            tio.c_iflag &= ~static_cast<std::uint32_t>(
                IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY
            );
            tio.c_oflag &= ~static_cast<std::uint32_t>(OPOST);
            tio.c_lflag &= ~static_cast<std::uint32_t>(ECHO | ECHONL | ICANON | ISIG | IEXTEN);

            tio.c_cflag &=
                ~static_cast<std::uint32_t>(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS);
            tio.c_cflag |= static_cast<std::uint32_t>(CREAD | CLOCAL);

            switch (opt.data_bits)
            {
                case 5U:
                    tio.c_cflag |= static_cast<std::uint32_t>(CS5);
                    break;
                case 6U:
                    tio.c_cflag |= static_cast<std::uint32_t>(CS6);
                    break;
                case 7U:
                    tio.c_cflag |= static_cast<std::uint32_t>(CS7);
                    break;
                case 8U:
                default:
                    tio.c_cflag |= static_cast<std::uint32_t>(CS8);
                    break;
            }

            if (opt.stop_bits == 2U)
            {
                tio.c_cflag |= static_cast<std::uint32_t>(CSTOPB);
            }
            if (opt.parity == UARTParity::Even)
            {
                tio.c_cflag |= static_cast<std::uint32_t>(PARENB);
            }
            else if (opt.parity == UARTParity::Odd)
            {
                tio.c_cflag |= static_cast<std::uint32_t>(PARENB | PARODD);
            }
            if (opt.hw_flow_control)
            {
                tio.c_cflag |= static_cast<std::uint32_t>(CRTSCTS);
            }

            setTermios2Baud(tio, opt.baud_rate);
            tio.c_cc[VMIN] = 1U;
            tio.c_cc[VTIME] = 0U;

            if (::ioctl(fd, kIoctlTCSETS2, &tio) != 0)
            {
                out_errno = errno;
                return false;
            }
            return true;
        }

        [[nodiscard]] inline std::string trimASCII(std::string value)
        {
            const auto not_space = [](unsigned char ch) { return std::isspace(ch) == 0; };
            value.erase(value.begin(), std::find_if(value.begin(), value.end(), not_space));
            value.erase(
                std::find_if(value.rbegin(), value.rend(), not_space).base(),
                value.end()
            );
            return value;
        }

        [[nodiscard]] inline std::optional<std::string>
        readSysfsLine(const std::filesystem::path& file_path)
        {
            std::ifstream input(file_path);
            if (!input.is_open())
            {
                return std::nullopt;
            }
            std::string line;
            if (!std::getline(input, line))
            {
                return std::nullopt;
            }
            return trimASCII(std::move(line));
        }

        [[nodiscard]] inline std::optional<std::uint16_t>
        parseHexU16(std::string_view text) noexcept
        {
            if (text.size() >= 2U && text[0] == '0' && (text[1] == 'x' || text[1] == 'X'))
            {
                text.remove_prefix(2U);
            }
            if (text.empty())
            {
                return std::nullopt;
            }
            std::uint16_t value = 0U;
            const char* begin = text.data();
            const char* end = text.data() + text.size();
            const auto [ptr, ec] = std::from_chars(begin, end, value, 16);
            if (ec == std::errc {} && ptr == end)
            {
                return value;
            }
            return std::nullopt;
        }
    } // namespace details

    constexpr std::string_view toString(UARTParity parity) noexcept
    {
        switch (parity)
        {
            case UARTParity::None:
                return "None";
            case UARTParity::Even:
                return "Even";
            case UARTParity::Odd:
                return "Odd";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(UARTFlushDirection dir) noexcept
    {
        switch (dir)
        {
            case UARTFlushDirection::Input:
                return "Input";
            case UARTFlushDirection::Output:
                return "Output";
            case UARTFlushDirection::Both:
                return "Both";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(UARTStatus status) noexcept
    {
        switch (status)
        {
            case UARTStatus::Ok:
                return "Ok";
            case UARTStatus::WouldBlock:
                return "WouldBlock";
            case UARTStatus::Disconnected:
                return "Disconnected";
            case UARTStatus::Error:
                return "Error";
            default:
                return "Unknown";
        }
    }

    inline void UARTOption::validate() const
    {
        if (const char* msg = details::validateUARTOptionMessage(*this); msg != nullptr)
        {
            throw std::invalid_argument(msg);
        }
    }

    inline std::optional<std::string> resolveUSBTTY(
        std::uint16_t vid,
        std::uint16_t pid,
        std::string_view usb_serial,
        std::string_view sysfs_tty_root
    )
    {
        namespace fs = std::filesystem;
        const fs::path sys_tty(sysfs_tty_root);
        std::error_code ec;
        if (!fs::exists(sys_tty, ec))
        {
            return std::nullopt;
        }

        std::vector<std::string> candidates;
        for (const auto& entry : fs::directory_iterator(sys_tty, ec))
        {
            if (ec)
            {
                break;
            }
            const std::string name = entry.path().filename().string();
            if (!name.starts_with("ttyACM") && !name.starts_with("ttyUSB"))
            {
                continue;
            }
            candidates.push_back(name);
        }
        std::sort(candidates.begin(), candidates.end());

        for (const std::string& name : candidates)
        {
            const fs::path device_link = sys_tty / name / "device";
            fs::path dir = fs::canonical(device_link, ec);
            if (ec)
            {
                ec.clear();
                continue;
            }

            for (int depth = 0; depth < 5 && !dir.empty(); ++depth)
            {
                const auto vid_text = details::readSysfsLine(dir / "idVendor");
                const auto pid_text = details::readSysfsLine(dir / "idProduct");
                if (vid_text.has_value() && pid_text.has_value())
                {
                    const auto parsed_vid = details::parseHexU16(*vid_text);
                    const auto parsed_pid = details::parseHexU16(*pid_text);
                    if (parsed_vid.has_value() && parsed_pid.has_value() && *parsed_vid == vid
                        && *parsed_pid == pid)
                    {
                        if (!usb_serial.empty())
                        {
                            const auto ser = details::readSysfsLine(dir / "serial");
                            if (!ser.has_value() || *ser != usb_serial)
                            {
                                break;
                            }
                        }
                        return "/dev/" + name;
                    }
                    break;
                }
                if (dir == dir.parent_path())
                {
                    break;
                }
                dir = dir.parent_path();
            }
        }
        return std::nullopt;
    }

    inline UART::UART(std::string_view device, const UARTOption& opt)
    {
        open(device, opt);
    }

    inline UART::~UART() noexcept
    {
        close();
    }

    inline UART::UART(UART&& other) noexcept: fd_(std::exchange(other.fd_, -1)) {}

    inline UART& UART::operator=(UART&& other) noexcept
    {
        if (this != &other)
        {
            close();
            fd_ = std::exchange(other.fd_, -1);
        }
        return *this;
    }

    inline bool
    UART::tryOpen(std::string_view device, const UARTOption& opt, int* error_code) noexcept
    {
        close();

        if (device.empty() || details::validateUARTOptionMessage(opt) != nullptr)
        {
            details::setUARTError(error_code, EINVAL);
            return false;
        }
        if (device.size() > details::kMaxDevicePathLen)
        {
            details::setUARTError(error_code, ENAMETOOLONG);
            return false;
        }

        char path_buf[details::kMaxDevicePathLen + 1U];
        std::memcpy(path_buf, device.data(), device.size());
        path_buf[device.size()] = '\0';

        int fd = -1;
        do
        {
            fd = ::open(path_buf, O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
        } while (fd < 0 && errno == EINTR);

        if (fd < 0)
        {
            details::setUARTError(error_code, errno);
            return false;
        }

        if (opt.exclusive && ::ioctl(fd, TIOCEXCL) != 0)
        {
            const int err = errno;
            if (err != ENOTTY && err != EINVAL && err != EOPNOTSUPP)
            {
                (void)::close(fd);
                details::setUARTError(error_code, err);
                return false;
            }
        }

        int termios_err = 0;
        if (!details::applyTermios2(fd, opt, termios_err))
        {
            (void)::close(fd);
            details::setUARTError(error_code, termios_err);
            return false;
        }

        if (opt.low_latency)
        {
            struct serial_struct ser {};
            if (::ioctl(fd, TIOCGSERIAL, &ser) == 0)
            {
                ser.flags |= ASYNC_LOW_LATENCY;
                (void)::ioctl(fd, TIOCSSERIAL, &ser);
            }
        }

        (void)::ioctl(fd, TCFLSH, TCIOFLUSH);

        fd_ = fd;
        details::setUARTError(error_code, 0);
        return true;
    }

    inline void UART::open(std::string_view device, const UARTOption& opt)
    {
        if (device.empty())
        {
            throw std::invalid_argument("UART::open: device path must not be empty");
        }
        opt.validate();

        int err = 0;
        if (!tryOpen(device, opt, &err))
        {
            throw std::system_error(
                err,
                std::generic_category(),
                "UART::open failed for '" + std::string(device) + "'"
            );
        }
    }

    inline void UART::close() noexcept
    {
        const int fd = std::exchange(fd_, -1);
        if (fd >= 0)
        {
            (void)::close(fd);
        }
    }

    inline void UART::setOption(const UARTOption& opt)
    {
        if (fd_ < 0)
        {
            throw std::logic_error("UART::setOption: port is not open");
        }
        opt.validate();

        int err = 0;
        if (!details::applyTermios2(fd_, opt, err))
        {
            throw std::system_error(err, std::generic_category(), "UART::setOption: TCSETS2");
        }
    }

    inline void UART::setBaudRate(std::uint32_t baud_rate)
    {
        if (fd_ < 0)
        {
            throw std::logic_error("UART::setBaudRate: port is not open");
        }
        if (baud_rate == 0U)
        {
            throw std::invalid_argument("UART::setBaudRate: baud_rate must be strictly positive");
        }

        details::kernel_termios2_t tio {};
        if (::ioctl(fd_, details::kIoctlTCGETS2, &tio) != 0)
        {
            throw std::system_error(errno, std::generic_category(), "UART::setBaudRate: TCGETS2");
        }
        details::setTermios2Baud(tio, baud_rate);
        if (::ioctl(fd_, details::kIoctlTCSETS2, &tio) != 0)
        {
            throw std::system_error(errno, std::generic_category(), "UART::setBaudRate: TCSETS2");
        }
    }

    inline std::uint32_t UART::getBaudRate() const
    {
        if (fd_ < 0)
        {
            throw std::logic_error("UART::getBaudRate: port is not open");
        }
        details::kernel_termios2_t tio {};
        if (::ioctl(fd_, details::kIoctlTCGETS2, &tio) != 0)
        {
            throw std::system_error(errno, std::generic_category(), "UART::getBaudRate: TCGETS2");
        }
        return tio.c_ospeed;
    }

    inline bool UART::isOpen() const noexcept
    {
        return fd_ >= 0;
    }

    inline int UART::getFD() const noexcept
    {
        return fd_;
    }

    inline UARTIOResult UART::readSome(std::span<std::byte> dst) noexcept
    {
        if (fd_ < 0)
        {
            return UARTIOResult { 0U, UARTStatus::Disconnected, EBADF };
        }
        if (dst.empty())
        {
            return UARTIOResult { 0U, UARTStatus::Ok, 0 };
        }

        ssize_t n = 0;
        do
        {
            n = ::read(fd_, dst.data(), dst.size());
        } while (n < 0 && errno == EINTR);

        if (n > 0)
        {
            return UARTIOResult { static_cast<std::size_t>(n), UARTStatus::Ok, 0 };
        }
        if (n == 0)
        {
            return UARTIOResult { 0U, UARTStatus::Disconnected, 0 };
        }

        return details::classifyUARTErrno(errno);
    }

    inline UARTIOResult UART::writeSome(std::span<const std::byte> src) noexcept
    {
        if (fd_ < 0)
        {
            return UARTIOResult { 0U, UARTStatus::Disconnected, EBADF };
        }
        if (src.empty())
        {
            return UARTIOResult { 0U, UARTStatus::Ok, 0 };
        }

        ssize_t n = 0;
        do
        {
            n = ::write(fd_, src.data(), src.size());
        } while (n < 0 && errno == EINTR);

        if (n >= 0)
        {
            return UARTIOResult { static_cast<std::size_t>(n), UARTStatus::Ok, 0 };
        }

        return details::classifyUARTErrno(errno);
    }

    inline bool UART::flush(UARTFlushDirection dir) noexcept
    {
        if (fd_ < 0)
        {
            return false;
        }
        int selector = TCIOFLUSH;
        switch (dir)
        {
            case UARTFlushDirection::Input:
                selector = TCIFLUSH;
                break;
            case UARTFlushDirection::Output:
                selector = TCOFLUSH;
                break;
            case UARTFlushDirection::Both:
                selector = TCIOFLUSH;
                break;
            default:
                return false;
        }
        return ::ioctl(fd_, TCFLSH, selector) == 0;
    }

    inline bool UART::drain() noexcept
    {
        if (fd_ < 0)
        {
            return false;
        }
        int rc = 0;
        do
        {
            rc = ::tcdrain(fd_);
        } while (rc != 0 && errno == EINTR);
        return rc == 0;
    }

    inline std::optional<std::size_t> UART::getReadableBytes() const noexcept
    {
        if (fd_ < 0)
        {
            return std::nullopt;
        }
        int avail = 0;
        if (::ioctl(fd_, FIONREAD, &avail) != 0 || avail < 0)
        {
            return std::nullopt;
        }
        return static_cast<std::size_t>(avail);
    }

} // namespace hal
} // namespace mar

#endif //! IMPL__HAL__UART_IMPL_HPP
