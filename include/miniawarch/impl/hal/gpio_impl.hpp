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

#ifndef IMPL__HAL__GPIO_IMPL_HPP
#define IMPL__HAL__GPIO_IMPL_HPP

// C++ standard library
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <linux/gpio.h>
#include <sys/ioctl.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/hal/gpio.hpp"

namespace mar {
namespace hal {
    namespace details {
        inline constexpr std::size_t kMaxGPIOPathLen = 255U;

        inline void setGPIOError(int* out, int err) noexcept
        {
            if (out != nullptr)
            {
                *out = err;
            }
        }

        struct ScopedGPIOChipFD {
            int fd { -1 };

            explicit ScopedGPIOChipFD(int raw_fd) noexcept: fd(raw_fd) {}

            ~ScopedGPIOChipFD() noexcept
            {
                if (fd >= 0)
                {
                    (void)::close(fd);
                }
            }

            ScopedGPIOChipFD(const ScopedGPIOChipFD&) = delete;
            ScopedGPIOChipFD& operator=(const ScopedGPIOChipFD&) = delete;
        };

        [[nodiscard]] inline constexpr bool isValidGPIODirection(GPIODirection dir) noexcept
        {
            return dir == GPIODirection::Input || dir == GPIODirection::Output;
        }

        [[nodiscard]] inline constexpr bool isValidGPIOEdge(GPIOEdge edge) noexcept
        {
            return edge == GPIOEdge::None || edge == GPIOEdge::Rising || edge == GPIOEdge::Falling
                || edge == GPIOEdge::Both;
        }

        [[nodiscard]] inline constexpr bool isValidGPIOBias(GPIOBias bias) noexcept
        {
            return bias == GPIOBias::AsIs || bias == GPIOBias::Disabled || bias == GPIOBias::PullUp
                || bias == GPIOBias::PullDown;
        }

        [[nodiscard]] inline constexpr bool isValidGPIODrive(GPIODrive drive) noexcept
        {
            return drive == GPIODrive::PushPull || drive == GPIODrive::OpenDrain
                || drive == GPIODrive::OpenSource;
        }

        [[nodiscard]] inline constexpr std::uint64_t lineBitMask(std::size_t count) noexcept
        {
            if (count == 0U)
            {
                return 0ULL;
            }
            if (count >= 64U)
            {
                return ~0ULL;
            }
            return (1ULL << count) - 1ULL;
        }

        [[nodiscard]] inline const char* validateGPIOOptionMessage(const GPIOOption& opt) noexcept
        {
            if (!isValidGPIODirection(opt.direction))
            {
                return "GPIOOption: invalid GPIODirection";
            }
            if (!isValidGPIOEdge(opt.edge))
            {
                return "GPIOOption: invalid GPIOEdge";
            }
            if (!isValidGPIOBias(opt.bias))
            {
                return "GPIOOption: invalid GPIOBias";
            }
            if (!isValidGPIODrive(opt.drive))
            {
                return "GPIOOption: invalid GPIODrive";
            }
            if (opt.consumer.empty() || opt.consumer.size() > GPIO::kMaxConsumerLength)
            {
                return "GPIOOption: consumer length must be in [1, 31]";
            }
            if (opt.debounce_period < osal::Duration::zero())
            {
                return "GPIOOption: debounce_period must be non-negative";
            }
            const std::int64_t debounce_us = opt.debounce_period.nanoseconds() / 1'000LL;
            if (debounce_us > static_cast<std::int64_t>(std::numeric_limits<std::uint32_t>::max()))
            {
                return "GPIOOption: debounce_period exceeds uint32_t us range";
            }
            if (opt.direction == GPIODirection::Output)
            {
                if (opt.edge != GPIOEdge::None)
                {
                    return "GPIOOption: edge detection requires GPIODirection::Input";
                }
                if (opt.debounce_period > osal::Duration::zero())
                {
                    return "GPIOOption: debounce requires GPIODirection::Input";
                }
            }
            else if (opt.drive != GPIODrive::PushPull)
            {
                return "GPIOOption: OpenDrain/OpenSource drive requires GPIODirection::Output";
            }
            return nullptr;
        }

        [[nodiscard]] inline bool validateLineMask(
            int fd,
            std::size_t line_count,
            std::uint64_t mask,
            int* error_code
        ) noexcept
        {
            if (fd < 0)
            {
                setGPIOError(error_code, EBADF);
                return false;
            }
            const std::uint64_t valid_mask = lineBitMask(line_count);
            if (mask == 0ULL || (mask & ~valid_mask) != 0ULL)
            {
                setGPIOError(error_code, EINVAL);
                return false;
            }
            return true;
        }

        [[nodiscard]] inline struct gpio_v2_line_config
        buildGPIOV2Config(const GPIOOption& opt, std::size_t num_lines) noexcept
        {
            struct gpio_v2_line_config cfg {};
            std::uint64_t flags = opt.direction == GPIODirection::Output
                ? static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_OUTPUT)
                : static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_INPUT);

            if (opt.active_low)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_ACTIVE_LOW);
            }
            if (opt.edge == GPIOEdge::Rising || opt.edge == GPIOEdge::Both)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_EDGE_RISING);
            }
            if (opt.edge == GPIOEdge::Falling || opt.edge == GPIOEdge::Both)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_EDGE_FALLING);
            }
            if (opt.bias == GPIOBias::Disabled)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_BIAS_DISABLED);
            }
            else if (opt.bias == GPIOBias::PullUp)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_BIAS_PULL_UP);
            }
            else if (opt.bias == GPIOBias::PullDown)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN);
            }
            if (opt.drive == GPIODrive::OpenDrain)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_OPEN_DRAIN);
            }
            else if (opt.drive == GPIODrive::OpenSource)
            {
                flags |= static_cast<std::uint64_t>(GPIO_V2_LINE_FLAG_OPEN_SOURCE);
            }

            cfg.flags = flags;
            const std::uint64_t all_mask = lineBitMask(num_lines);

            if (opt.direction == GPIODirection::Output)
            {
                cfg.attrs[cfg.num_attrs].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
                cfg.attrs[cfg.num_attrs].attr.values = opt.initial_values & all_mask;
                cfg.attrs[cfg.num_attrs].mask = all_mask;
                ++cfg.num_attrs;
            }
            else if (opt.debounce_period > osal::Duration::zero())
            {
                const std::int64_t us = opt.debounce_period.nanoseconds() / 1'000LL;
                cfg.attrs[cfg.num_attrs].attr.id = GPIO_V2_LINE_ATTR_ID_DEBOUNCE;
                cfg.attrs[cfg.num_attrs].attr.debounce_period_us =
                    static_cast<std::uint32_t>(us > 0LL ? us : 1LL);
                cfg.attrs[cfg.num_attrs].mask = all_mask;
                ++cfg.num_attrs;
            }

            return cfg;
        }

        [[nodiscard]] inline GPIOEvent
        decodeGPIOV2Event(const struct gpio_v2_line_event& raw) noexcept
        {
            return GPIOEvent {
                osal::MonotonicTimePoint::fromNanoseconds(
                    static_cast<std::int64_t>(raw.timestamp_ns)
                ),
                raw.id == GPIO_V2_LINE_EVENT_FALLING_EDGE ? GPIOEventType::FallingEdge
                                                          : GPIOEventType::RisingEdge,
                raw.offset,
                raw.seqno,
                raw.line_seqno,
            };
        }

        [[nodiscard]] inline int openGPIOChipFD(std::string_view chip_path, int& out_errno) noexcept
        {
            if (chip_path.empty())
            {
                out_errno = EINVAL;
                return -1;
            }
            if (chip_path.size() > kMaxGPIOPathLen)
            {
                out_errno = ENAMETOOLONG;
                return -1;
            }
            char path_buf[kMaxGPIOPathLen + 1U];
            std::memcpy(path_buf, chip_path.data(), chip_path.size());
            path_buf[chip_path.size()] = '\0';

            int fd = -1;
            do
            {
                fd = ::open(path_buf, O_RDWR | O_CLOEXEC);
            } while (fd < 0 && errno == EINTR);

            if (fd < 0)
            {
                out_errno = errno;
            }
            return fd;
        }

        [[nodiscard]] inline ScopedGPIOChipFD
        openGPIOChipOrThrow(std::string_view chip_path, const char* caller)
        {
            if (chip_path.empty())
            {
                throw std::invalid_argument(std::string(caller) + ": chip_path must not be empty");
            }
            int err = 0;
            const int chip_fd = openGPIOChipFD(chip_path, err);
            if (chip_fd < 0)
            {
                throw std::system_error(
                    err,
                    std::generic_category(),
                    std::string(caller) + ": open failed for '" + std::string(chip_path) + "'"
                );
            }
            return ScopedGPIOChipFD(chip_fd);
        }

        [[nodiscard]] inline std::string fixedCharArrayToString(
            const char* data,
            std::size_t capacity
        )
        {
            const std::size_t len = ::strnlen(data, capacity);
            return std::string(data, len);
        }
    } // namespace details

    constexpr std::string_view toString(GPIODirection dir) noexcept
    {
        switch (dir)
        {
            case GPIODirection::Input:
                return "Input";
            case GPIODirection::Output:
                return "Output";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(GPIOEdge edge) noexcept
    {
        switch (edge)
        {
            case GPIOEdge::None:
                return "None";
            case GPIOEdge::Rising:
                return "Rising";
            case GPIOEdge::Falling:
                return "Falling";
            case GPIOEdge::Both:
                return "Both";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(GPIOBias bias) noexcept
    {
        switch (bias)
        {
            case GPIOBias::AsIs:
                return "AsIs";
            case GPIOBias::Disabled:
                return "Disabled";
            case GPIOBias::PullUp:
                return "PullUp";
            case GPIOBias::PullDown:
                return "PullDown";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(GPIODrive drive) noexcept
    {
        switch (drive)
        {
            case GPIODrive::PushPull:
                return "PushPull";
            case GPIODrive::OpenDrain:
                return "OpenDrain";
            case GPIODrive::OpenSource:
                return "OpenSource";
            default:
                return "Unknown";
        }
    }

    constexpr std::string_view toString(GPIOEventType type) noexcept
    {
        switch (type)
        {
            case GPIOEventType::RisingEdge:
                return "RisingEdge";
            case GPIOEventType::FallingEdge:
                return "FallingEdge";
            default:
                return "Unknown";
        }
    }

    inline void GPIOOption::validate() const
    {
        if (const char* msg = details::validateGPIOOptionMessage(*this); msg != nullptr)
        {
            throw std::invalid_argument(msg);
        }
    }

    inline GPIOChipInfo queryGPIOChipInfo(std::string_view chip_path)
    {
        const details::ScopedGPIOChipFD chip =
            details::openGPIOChipOrThrow(chip_path, "queryGPIOChipInfo");
        struct gpiochip_info raw {};
        if (::ioctl(chip.fd, GPIO_GET_CHIPINFO_IOCTL, &raw) != 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "queryGPIOChipInfo: GPIO_GET_CHIPINFO_IOCTL failed"
            );
        }
        return GPIOChipInfo {
            details::fixedCharArrayToString(raw.name, sizeof(raw.name)),
            details::fixedCharArrayToString(raw.label, sizeof(raw.label)),
            raw.lines,
        };
    }

    inline GPIOLineInfo queryGPIOLineInfo(std::string_view chip_path, std::uint32_t offset)
    {
        const details::ScopedGPIOChipFD chip =
            details::openGPIOChipOrThrow(chip_path, "queryGPIOLineInfo");
        struct gpio_v2_line_info raw {};
        raw.offset = offset;
        if (::ioctl(chip.fd, GPIO_V2_GET_LINEINFO_IOCTL, &raw) != 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "queryGPIOLineInfo: GPIO_V2_GET_LINEINFO_IOCTL failed"
            );
        }
        return GPIOLineInfo {
            raw.offset,
            details::fixedCharArrayToString(raw.name, sizeof(raw.name)),
            details::fixedCharArrayToString(raw.consumer, sizeof(raw.consumer)),
            (raw.flags & GPIO_V2_LINE_FLAG_USED) != 0ULL,
            (raw.flags & GPIO_V2_LINE_FLAG_ACTIVE_LOW) != 0ULL,
            (raw.flags & GPIO_V2_LINE_FLAG_OUTPUT) != 0ULL ? GPIODirection::Output
                                                           : GPIODirection::Input,
        };
    }

    inline std::optional<std::uint32_t>
    findGPIOLineByName(std::string_view chip_path, std::string_view line_name)
    {
        if (line_name.empty())
        {
            if (chip_path.empty())
            {
                throw std::invalid_argument("findGPIOLineByName: chip_path must not be empty");
            }
            throw std::invalid_argument("findGPIOLineByName: line_name must not be empty");
        }
        const details::ScopedGPIOChipFD chip =
            details::openGPIOChipOrThrow(chip_path, "findGPIOLineByName");
        struct gpiochip_info chip_info {};
        if (::ioctl(chip.fd, GPIO_GET_CHIPINFO_IOCTL, &chip_info) != 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "findGPIOLineByName: GPIO_GET_CHIPINFO_IOCTL failed"
            );
        }

        for (std::uint32_t off = 0U; off < chip_info.lines; ++off)
        {
            struct gpio_v2_line_info info {};
            info.offset = off;
            if (::ioctl(chip.fd, GPIO_V2_GET_LINEINFO_IOCTL, &info) != 0)
            {
                throw std::system_error(
                    errno,
                    std::generic_category(),
                    "findGPIOLineByName: GPIO_V2_GET_LINEINFO_IOCTL failed"
                );
            }
            const std::size_t len = ::strnlen(info.name, sizeof(info.name));
            if (std::string_view(info.name, len) == line_name)
            {
                return off;
            }
        }
        return std::nullopt;
    }

    inline GPIO::GPIO(std::string_view chip_path, std::uint32_t offset, const GPIOOption& opt)
    {
        open(chip_path, offset, opt);
    }

    inline GPIO::GPIO(
        std::string_view chip_path,
        std::span<const std::uint32_t> offsets,
        const GPIOOption& opt
    )
    {
        open(chip_path, offsets, opt);
    }

    inline GPIO::~GPIO() noexcept
    {
        close();
    }

    inline GPIO::GPIO(GPIO&& other) noexcept:
        fd_(std::exchange(other.fd_, -1)),
        line_count_(std::exchange(other.line_count_, 0U))
    {}

    inline GPIO& GPIO::operator=(GPIO&& other) noexcept
    {
        if (this != &other)
        {
            close();
            fd_ = std::exchange(other.fd_, -1);
            line_count_ = std::exchange(other.line_count_, 0U);
        }
        return *this;
    }

    inline bool GPIO::tryOpen(
        std::string_view chip_path,
        std::span<const std::uint32_t> offsets,
        const GPIOOption& opt,
        int* error_code
    ) noexcept
    {
        close();

        if (chip_path.empty() || offsets.empty() || offsets.size() > kMaxLines
            || details::validateGPIOOptionMessage(opt) != nullptr)
        {
            details::setGPIOError(error_code, EINVAL);
            return false;
        }

        int open_err = 0;
        const details::ScopedGPIOChipFD chip(details::openGPIOChipFD(chip_path, open_err));
        if (chip.fd < 0)
        {
            details::setGPIOError(error_code, open_err);
            return false;
        }

        struct gpio_v2_line_request req {};
        req.num_lines = static_cast<std::uint32_t>(offsets.size());
        for (std::size_t i = 0U; i < offsets.size(); ++i)
        {
            req.offsets[i] = offsets[i];
        }
        std::memcpy(req.consumer, opt.consumer.data(), opt.consumer.size());
        req.consumer[opt.consumer.size()] = '\0';
        req.config = details::buildGPIOV2Config(opt, offsets.size());
        req.event_buffer_size = opt.event_buffer_size;

        const int rc = ::ioctl(chip.fd, GPIO_V2_GET_LINE_IOCTL, &req);
        if (rc != 0 || req.fd < 0)
        {
            details::setGPIOError(error_code, rc != 0 ? errno : EIO);
            return false;
        }

        const int fl = ::fcntl(req.fd, F_GETFL, 0);
        if (fl < 0 || ::fcntl(req.fd, F_SETFL, fl | O_NONBLOCK) != 0)
        {
            const int fl_err = errno;
            (void)::close(req.fd);
            details::setGPIOError(error_code, fl_err);
            return false;
        }

        const int fd_fl = ::fcntl(req.fd, F_GETFD, 0);
        if (fd_fl < 0 || ::fcntl(req.fd, F_SETFD, fd_fl | FD_CLOEXEC) != 0)
        {
            const int fd_err = errno;
            (void)::close(req.fd);
            details::setGPIOError(error_code, fd_err);
            return false;
        }

        fd_ = req.fd;
        line_count_ = offsets.size();
        details::setGPIOError(error_code, 0);
        return true;
    }

    inline bool GPIO::tryOpen(
        std::string_view chip_path,
        std::uint32_t offset,
        const GPIOOption& opt,
        int* error_code
    ) noexcept
    {
        const std::uint32_t single[1] { offset };
        return tryOpen(chip_path, std::span<const std::uint32_t>(single, 1U), opt, error_code);
    }

    inline void GPIO::open(
        std::string_view chip_path,
        std::span<const std::uint32_t> offsets,
        const GPIOOption& opt
    )
    {
        if (chip_path.empty())
        {
            throw std::invalid_argument("GPIO::open: chip_path must not be empty");
        }
        if (offsets.empty() || offsets.size() > kMaxLines)
        {
            throw std::invalid_argument("GPIO::open: offsets count must be in [1, 64]");
        }
        opt.validate();

        int err = 0;
        if (!tryOpen(chip_path, offsets, opt, &err))
        {
            throw std::system_error(
                err,
                std::generic_category(),
                "GPIO::open failed for '" + std::string(chip_path) + "'"
            );
        }
    }

    inline void GPIO::open(std::string_view chip_path, std::uint32_t offset, const GPIOOption& opt)
    {
        const std::uint32_t single[1] { offset };
        open(chip_path, std::span<const std::uint32_t>(single, 1U), opt);
    }

    inline void GPIO::close() noexcept
    {
        const int fd = std::exchange(fd_, -1);
        line_count_ = 0U;
        if (fd >= 0)
        {
            (void)::close(fd);
        }
    }

    inline void GPIO::setConfig(const GPIOOption& opt)
    {
        if (fd_ < 0)
        {
            throw std::logic_error("GPIO::setConfig: line request is not open");
        }
        opt.validate();
        struct gpio_v2_line_config cfg = details::buildGPIOV2Config(opt, line_count_);
        if (::ioctl(fd_, GPIO_V2_LINE_SET_CONFIG_IOCTL, &cfg) != 0)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                "GPIO::setConfig: GPIO_V2_LINE_SET_CONFIG_IOCTL failed"
            );
        }
    }

    inline bool GPIO::isOpen() const noexcept
    {
        return fd_ >= 0;
    }

    inline int GPIO::getFD() const noexcept
    {
        return fd_;
    }

    inline std::size_t GPIO::getLineCount() const noexcept
    {
        return line_count_;
    }

    inline bool
    GPIO::getValues(std::uint64_t& out_bits, std::uint64_t mask, int* error_code) const noexcept
    {
        if (!details::validateLineMask(fd_, line_count_, mask, error_code))
        {
            return false;
        }

        struct gpio_v2_line_values vals {};
        vals.mask = mask;
        if (::ioctl(fd_, GPIO_V2_LINE_GET_VALUES_IOCTL, &vals) != 0)
        {
            details::setGPIOError(error_code, errno);
            return false;
        }
        out_bits = vals.bits;
        details::setGPIOError(error_code, 0);
        return true;
    }

    inline bool
    GPIO::setValues(std::uint64_t bits, std::uint64_t mask, int* error_code) noexcept
    {
        if (!details::validateLineMask(fd_, line_count_, mask, error_code))
        {
            return false;
        }

        struct gpio_v2_line_values vals {};
        vals.bits = bits & mask;
        vals.mask = mask;
        if (::ioctl(fd_, GPIO_V2_LINE_SET_VALUES_IOCTL, &vals) != 0)
        {
            details::setGPIOError(error_code, errno);
            return false;
        }
        details::setGPIOError(error_code, 0);
        return true;
    }

    inline std::optional<bool> GPIO::getValue(std::size_t index, int* error_code) const noexcept
    {
        if (index >= line_count_)
        {
            details::setGPIOError(error_code, fd_ < 0 ? EBADF : EINVAL);
            return std::nullopt;
        }
        const std::uint64_t bit = 1ULL << index;
        std::uint64_t values = 0ULL;
        if (!getValues(values, bit, error_code))
        {
            return std::nullopt;
        }
        return (values & bit) != 0ULL;
    }

    inline bool GPIO::setValue(bool active, std::size_t index, int* error_code) noexcept
    {
        if (index >= line_count_)
        {
            details::setGPIOError(error_code, fd_ < 0 ? EBADF : EINVAL);
            return false;
        }
        const std::uint64_t bit = 1ULL << index;
        return setValues(active ? bit : 0ULL, bit, error_code);
    }

    inline std::optional<GPIOEvent> GPIO::readEvent(int* error_code) noexcept
    {
        if (fd_ < 0)
        {
            details::setGPIOError(error_code, EBADF);
            return std::nullopt;
        }

        struct gpio_v2_line_event raw {};
        ssize_t n = 0;
        do
        {
            n = ::read(fd_, &raw, sizeof(raw));
        } while (n < 0 && errno == EINTR);

        if (n < 0)
        {
            details::setGPIOError(error_code, errno);
            return std::nullopt;
        }
        if (static_cast<std::size_t>(n) < sizeof(raw))
        {
            details::setGPIOError(error_code, EIO);
            return std::nullopt;
        }
        details::setGPIOError(error_code, 0);
        return details::decodeGPIOV2Event(raw);
    }

    inline std::size_t GPIO::readEvents(std::span<GPIOEvent> dst, int* error_code) noexcept
    {
        if (fd_ < 0)
        {
            details::setGPIOError(error_code, EBADF);
            return 0U;
        }
        if (dst.empty())
        {
            details::setGPIOError(error_code, 0);
            return 0U;
        }

        constexpr std::size_t kChunk = 16U;
        std::array<struct gpio_v2_line_event, kChunk> raw {};
        std::size_t total = 0U;

        while (total < dst.size())
        {
            const std::size_t remaining = dst.size() - total;
            const std::size_t batch = remaining < kChunk ? remaining : kChunk;
            const std::size_t req_bytes = batch * sizeof(struct gpio_v2_line_event);

            ssize_t n = 0;
            do
            {
                n = ::read(fd_, raw.data(), req_bytes);
            } while (n < 0 && errno == EINTR);

            if (n < 0)
            {
                const int err = errno;
                if (total > 0U && (err == EAGAIN || err == EWOULDBLOCK))
                {
                    details::setGPIOError(error_code, 0);
                    return total;
                }
                details::setGPIOError(error_code, err);
                return total;
            }

            const std::size_t count =
                static_cast<std::size_t>(n) / sizeof(struct gpio_v2_line_event);
            for (std::size_t i = 0U; i < count; ++i)
            {
                dst[total + i] = details::decodeGPIOV2Event(raw[i]);
            }
            total += count;
            if (count < batch)
            {
                break;
            }
        }

        details::setGPIOError(error_code, 0);
        return total;
    }

} // namespace hal
} // namespace mar

#endif //! IMPL__HAL__GPIO_IMPL_HPP
