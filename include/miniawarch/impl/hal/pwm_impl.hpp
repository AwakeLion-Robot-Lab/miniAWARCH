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

#ifndef IMPL__HAL__PWM_IMPL_HPP
#define IMPL__HAL__PWM_IMPL_HPP

// C++ standard library
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/hal/pwm.hpp"

namespace mar {
namespace hal {
    namespace details {
        inline constexpr std::size_t kMaxPWMPathLen = 255U;
        inline constexpr std::size_t kMaxSysfsRootLen = 192U;

        inline void setPWMError(int* out, int err) noexcept
        {
            if (out != nullptr)
            {
                *out = err;
            }
        }

        [[nodiscard]] inline constexpr bool isValidPWMPolarity(PWMPolarity polarity) noexcept
        {
            return polarity == PWMPolarity::Normal || polarity == PWMPolarity::Inversed;
        }

        [[nodiscard]] inline constexpr std::string_view
        polaritySysfsText(PWMPolarity polarity) noexcept
        {
            return polarity == PWMPolarity::Inversed ? "inversed\n" : "normal\n";
        }

        [[nodiscard]] inline const char* validatePWMOptionMessage(const PWMOption& opt) noexcept
        {
            if (!isValidPWMPolarity(opt.polarity))
            {
                return "PWMOption: invalid PWMPolarity";
            }
            if (opt.period <= osal::Duration::zero())
            {
                return "PWMOption: period must be strictly positive";
            }
            if (opt.duty_cycle < osal::Duration::zero() || opt.duty_cycle > opt.period)
            {
                return "PWMOption: duty_cycle must be in [0, period]";
            }
            if (opt.sysfs_root.empty() || opt.sysfs_root.size() > kMaxSysfsRootLen)
            {
                return "PWMOption: sysfs_root length must be in [1, 192]";
            }
            return nullptr;
        }

        [[nodiscard]] inline bool
        pwriteAllZeroOffset(int fd, const char* data, std::size_t len, int& out_errno) noexcept
        {
            ssize_t n = 0;
            do
            {
                n = ::pwrite(fd, data, len, 0);
            } while (n < 0 && errno == EINTR);

            if (n < 0)
            {
                out_errno = errno;
                return false;
            }
            if (static_cast<std::size_t>(n) != len)
            {
                out_errno = EIO;
                return false;
            }
            return true;
        }

        [[nodiscard]] inline bool
        writeSysfsInt64(int fd, std::int64_t value, int& out_errno) noexcept
        {
            char buf[32];
            const auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf) - 1U, value);
            if (ec != std::errc {})
            {
                out_errno = EINVAL;
                return false;
            }
            *ptr = '\n';
            const std::size_t len = static_cast<std::size_t>((ptr - buf) + 1);
            return pwriteAllZeroOffset(fd, buf, len, out_errno);
        }

        [[nodiscard]] inline bool preadSysfsToken(
            int fd,
            char* buf,
            std::size_t capacity,
            std::size_t& out_len,
            int& out_errno
        ) noexcept
        {
            ssize_t n = 0;
            do
            {
                n = ::pread(fd, buf, capacity - 1U, 0);
            } while (n < 0 && errno == EINTR);

            if (n < 0)
            {
                out_errno = errno;
                return false;
            }
            std::size_t len = static_cast<std::size_t>(n);
            for (std::size_t i = 0U; i < len; ++i)
            {
                if (buf[i] == '\n' || buf[i] == '\r' || buf[i] == ' ' || buf[i] == '\t')
                {
                    len = i;
                    break;
                }
            }
            out_len = len;
            return true;
        }

        [[nodiscard]] inline std::optional<std::int64_t>
        readSysfsInt64(int fd, int& out_errno) noexcept
        {
            char buf[48];
            std::size_t len = 0U;
            if (!preadSysfsToken(fd, buf, sizeof(buf), len, out_errno))
            {
                return std::nullopt;
            }
            if (len == 0U)
            {
                out_errno = EIO;
                return std::nullopt;
            }
            std::int64_t value = 0LL;
            const auto [ptr, ec] = std::from_chars(buf, buf + len, value);
            if (ec != std::errc {} || ptr != buf + len)
            {
                out_errno = EIO;
                return std::nullopt;
            }
            return value;
        }

        [[nodiscard]] inline std::optional<std::int64_t>
        readOpenInt64Attr(bool open, int fd, int* error_code) noexcept
        {
            if (!open)
            {
                setPWMError(error_code, EBADF);
                return std::nullopt;
            }
            int err = 0;
            const auto val = readSysfsInt64(fd, err);
            if (!val.has_value())
            {
                setPWMError(error_code, err);
                return std::nullopt;
            }
            setPWMError(error_code, 0);
            return val;
        }

        [[nodiscard]] inline int openWithRetry(const char* path, int flags, int& out_errno) noexcept
        {
            int fd = -1;
            do
            {
                fd = ::open(path, flags);
            } while (fd < 0 && errno == EINTR);
            if (fd < 0)
            {
                out_errno = errno;
            }
            return fd;
        }

        inline void closeIfValid(int& fd) noexcept
        {
            const int target = std::exchange(fd, -1);
            if (target >= 0)
            {
                (void)::close(target);
            }
        }
    } // namespace details

    constexpr std::string_view toString(PWMPolarity polarity) noexcept
    {
        switch (polarity)
        {
            case PWMPolarity::Normal:
                return "normal";
            case PWMPolarity::Inversed:
                return "inversed";
            default:
                return "Unknown";
        }
    }

    inline void PWMOption::validate() const
    {
        if (const char* msg = details::validatePWMOptionMessage(*this); msg != nullptr)
        {
            throw std::invalid_argument(msg);
        }
    }

    inline PWM::PWM(std::uint32_t chip, std::uint32_t channel, const PWMOption& opt)
    {
        open(chip, channel, opt);
    }

    inline PWM::~PWM() noexcept
    {
        close();
    }

    inline PWM::PWM(PWM&& other) noexcept:
        period_fd_(std::exchange(other.period_fd_, -1)),
        duty_fd_(std::exchange(other.duty_fd_, -1)),
        enable_fd_(std::exchange(other.enable_fd_, -1)),
        polarity_fd_(std::exchange(other.polarity_fd_, -1)),
        unexport_fd_(std::exchange(other.unexport_fd_, -1)),
        chip_(std::exchange(other.chip_, 0U)),
        channel_(std::exchange(other.channel_, 0U)),
        cached_period_ns_(std::exchange(other.cached_period_ns_, 0LL)),
        cached_duty_ns_(std::exchange(other.cached_duty_ns_, 0LL)),
        disable_on_close_(other.disable_on_close_),
        unexport_on_close_(other.unexport_on_close_),
        exported_by_us_(std::exchange(other.exported_by_us_, false))
    {}

    inline PWM& PWM::operator=(PWM&& other) noexcept
    {
        if (this != &other)
        {
            close();
            period_fd_ = std::exchange(other.period_fd_, -1);
            duty_fd_ = std::exchange(other.duty_fd_, -1);
            enable_fd_ = std::exchange(other.enable_fd_, -1);
            polarity_fd_ = std::exchange(other.polarity_fd_, -1);
            unexport_fd_ = std::exchange(other.unexport_fd_, -1);
            chip_ = std::exchange(other.chip_, 0U);
            channel_ = std::exchange(other.channel_, 0U);
            cached_period_ns_ = std::exchange(other.cached_period_ns_, 0LL);
            cached_duty_ns_ = std::exchange(other.cached_duty_ns_, 0LL);
            disable_on_close_ = other.disable_on_close_;
            unexport_on_close_ = other.unexport_on_close_;
            exported_by_us_ = std::exchange(other.exported_by_us_, false);
        }
        return *this;
    }

    inline bool PWM::tryOpen(
        std::uint32_t chip,
        std::uint32_t channel,
        const PWMOption& opt,
        int* error_code
    ) noexcept
    {
        close();

        if (details::validatePWMOptionMessage(opt) != nullptr)
        {
            details::setPWMError(error_code, EINVAL);
            return false;
        }

        char chip_dir[224];
        char ch_dir[240];
        std::snprintf(chip_dir, sizeof(chip_dir), "%s/pwmchip%u", opt.sysfs_root.c_str(), chip);
        std::snprintf(
            ch_dir,
            sizeof(ch_dir),
            "%s/pwmchip%u/pwm%u",
            opt.sysfs_root.c_str(),
            chip,
            channel
        );

        char period_path[details::kMaxPWMPathLen + 1U];
        char duty_path[details::kMaxPWMPathLen + 1U];
        char enable_path[details::kMaxPWMPathLen + 1U];
        char polarity_path[details::kMaxPWMPathLen + 1U];
        char unexport_path[details::kMaxPWMPathLen + 1U];

        std::snprintf(period_path, sizeof(period_path), "%s/period", ch_dir);
        std::snprintf(duty_path, sizeof(duty_path), "%s/duty_cycle", ch_dir);
        std::snprintf(enable_path, sizeof(enable_path), "%s/enable", ch_dir);
        std::snprintf(polarity_path, sizeof(polarity_path), "%s/polarity", ch_dir);
        std::snprintf(unexport_path, sizeof(unexport_path), "%s/unexport", chip_dir);

        auto attrs_ready = [&]() noexcept {
            return ::access(period_path, R_OK | W_OK) == 0 && ::access(duty_path, R_OK | W_OK) == 0
                && ::access(enable_path, R_OK | W_OK) == 0;
        };

        bool exported_now = false;
        auto rollback_export = [&]() noexcept {
            if (!exported_now)
            {
                return;
            }
            int ignored_err = 0;
            const int rb_fd =
                details::openWithRetry(unexport_path, O_WRONLY | O_CLOEXEC, ignored_err);
            if (rb_fd >= 0)
            {
                (void)details::writeSysfsInt64(
                    rb_fd,
                    static_cast<std::int64_t>(channel),
                    ignored_err
                );
                (void)::close(rb_fd);
            }
        };

        if (::access(ch_dir, F_OK) != 0)
        {
            char export_path[details::kMaxPWMPathLen + 1U];
            std::snprintf(export_path, sizeof(export_path), "%s/export", chip_dir);
            int exp_err = 0;
            const int exp_fd =
                details::openWithRetry(export_path, O_WRONLY | O_CLOEXEC, exp_err);
            if (exp_fd < 0)
            {
                details::setPWMError(error_code, exp_err);
                return false;
            }
            int write_err = 0;
            const bool wrote =
                details::writeSysfsInt64(exp_fd, static_cast<std::int64_t>(channel), write_err);
            (void)::close(exp_fd);
            if (!wrote && write_err != EBUSY)
            {
                details::setPWMError(error_code, write_err);
                return false;
            }
            exported_now = wrote;

            for (int attempt = 0; attempt < 200 && !attrs_ready(); ++attempt)
            {
                osal::sleepFor(osal::Duration::fromMilliseconds(1));
            }
            if (!attrs_ready())
            {
                const int ready_err = ::access(ch_dir, F_OK) == 0 ? EACCES : ENOENT;
                rollback_export();
                details::setPWMError(error_code, ready_err);
                return false;
            }
        }

        int p_fd = -1;
        int d_fd = -1;
        int e_fd = -1;
        int pol_fd = -1;
        int unexp_fd = -1;

        auto fail_cleanup = [&](int fail_err) {
            details::closeIfValid(pol_fd);
            details::closeIfValid(e_fd);
            details::closeIfValid(d_fd);
            details::closeIfValid(p_fd);
            if (exported_now && unexp_fd >= 0)
            {
                int ignored_err = 0;
                (void)details::writeSysfsInt64(
                    unexp_fd,
                    static_cast<std::int64_t>(channel),
                    ignored_err
                );
            }
            else
            {
                rollback_export();
            }
            details::closeIfValid(unexp_fd);
            details::setPWMError(error_code, fail_err);
            return false;
        };

        int err = 0;
        p_fd = details::openWithRetry(period_path, O_RDWR | O_CLOEXEC, err);
        if (p_fd < 0)
        {
            return fail_cleanup(err);
        }
        d_fd = details::openWithRetry(duty_path, O_RDWR | O_CLOEXEC, err);
        if (d_fd < 0)
        {
            return fail_cleanup(err);
        }
        e_fd = details::openWithRetry(enable_path, O_RDWR | O_CLOEXEC, err);
        if (e_fd < 0)
        {
            return fail_cleanup(err);
        }

        int pol_err = 0;
        pol_fd = details::openWithRetry(polarity_path, O_RDWR | O_CLOEXEC, pol_err);

        if (opt.unexport_on_close && exported_now)
        {
            int unexp_err = 0;
            unexp_fd = details::openWithRetry(unexport_path, O_WRONLY | O_CLOEXEC, unexp_err);
        }

        /* Linux pwm_apply_state() rejects enable/duty writes while period == 0 (freshly exported),
         * and rejects polarity changes while enabled or shrinking period below active duty_cycle. */
        int read_err = 0;
        const std::int64_t cur_period_ns = details::readSysfsInt64(p_fd, read_err).value_or(0LL);
        const std::int64_t cur_duty_ns = details::readSysfsInt64(d_fd, read_err).value_or(0LL);
        const std::int64_t cur_enable = details::readSysfsInt64(e_fd, read_err).value_or(0LL);

        int write_err = 0;
        if (cur_period_ns > 0LL)
        {
            if (cur_enable != 0LL && !details::writeSysfsInt64(e_fd, 0LL, write_err))
            {
                return fail_cleanup(write_err);
            }
            if (cur_duty_ns > opt.period.nanoseconds()
                && !details::writeSysfsInt64(d_fd, 0LL, write_err))
            {
                return fail_cleanup(write_err);
            }
        }
        if (!details::writeSysfsInt64(p_fd, opt.period.nanoseconds(), write_err))
        {
            return fail_cleanup(write_err);
        }
        if (pol_fd >= 0)
        {
            const std::string_view pol_str = details::polaritySysfsText(opt.polarity);
            if (!details::pwriteAllZeroOffset(pol_fd, pol_str.data(), pol_str.size(), write_err)
                && opt.polarity != PWMPolarity::Normal)
            {
                return fail_cleanup(write_err);
            }
        }
        else if (opt.polarity != PWMPolarity::Normal)
        {
            return fail_cleanup(ENOTSUP);
        }
        if (!details::writeSysfsInt64(d_fd, opt.duty_cycle.nanoseconds(), write_err))
        {
            return fail_cleanup(write_err);
        }
        if (!details::writeSysfsInt64(e_fd, opt.enabled ? 1LL : 0LL, write_err))
        {
            return fail_cleanup(write_err);
        }

        period_fd_ = p_fd;
        duty_fd_ = d_fd;
        enable_fd_ = e_fd;
        polarity_fd_ = pol_fd;
        unexport_fd_ = unexp_fd;
        chip_ = chip;
        channel_ = channel;
        cached_period_ns_ = opt.period.nanoseconds();
        cached_duty_ns_ = opt.duty_cycle.nanoseconds();
        disable_on_close_ = opt.disable_on_close;
        unexport_on_close_ = opt.unexport_on_close;
        exported_by_us_ = exported_now;

        details::setPWMError(error_code, 0);
        return true;
    }

    inline void PWM::open(std::uint32_t chip, std::uint32_t channel, const PWMOption& opt)
    {
        opt.validate();
        int err = 0;
        if (!tryOpen(chip, channel, opt, &err))
        {
            throw std::system_error(
                err,
                std::generic_category(),
                "PWM::open failed for pwmchip" + std::to_string(chip) + "/pwm"
                    + std::to_string(channel)
            );
        }
    }

    inline void PWM::close() noexcept
    {
        if (disable_on_close_ && enable_fd_ >= 0 && duty_fd_ >= 0)
        {
            int ignored = 0;
            (void)details::writeSysfsInt64(duty_fd_, 0LL, ignored);
            (void)details::writeSysfsInt64(enable_fd_, 0LL, ignored);
        }

        details::closeIfValid(polarity_fd_);
        details::closeIfValid(enable_fd_);
        details::closeIfValid(duty_fd_);
        details::closeIfValid(period_fd_);

        if (unexport_on_close_ && exported_by_us_ && unexport_fd_ >= 0)
        {
            int ignored = 0;
            (void)details::writeSysfsInt64(
                unexport_fd_,
                static_cast<std::int64_t>(channel_),
                ignored
            );
        }
        details::closeIfValid(unexport_fd_);

        chip_ = 0U;
        channel_ = 0U;
        cached_period_ns_ = 0LL;
        cached_duty_ns_ = 0LL;
        exported_by_us_ = false;
    }

    inline bool PWM::isOpen() const noexcept
    {
        return period_fd_ >= 0 && duty_fd_ >= 0 && enable_fd_ >= 0;
    }

    inline std::uint32_t PWM::getChip() const noexcept
    {
        return chip_;
    }

    inline std::uint32_t PWM::getChannel() const noexcept
    {
        return channel_;
    }

    inline bool PWM::setPeriod(osal::Duration period, int* error_code) noexcept
    {
        if (!isOpen())
        {
            details::setPWMError(error_code, EBADF);
            return false;
        }
        const std::int64_t period_ns = period.nanoseconds();
        if (period_ns <= 0LL || period_ns < cached_duty_ns_)
        {
            details::setPWMError(error_code, EINVAL);
            return false;
        }
        int err = 0;
        if (!details::writeSysfsInt64(period_fd_, period_ns, err))
        {
            details::setPWMError(error_code, err);
            return false;
        }
        cached_period_ns_ = period_ns;
        details::setPWMError(error_code, 0);
        return true;
    }

    inline bool PWM::setDutyCycle(osal::Duration duty_cycle, int* error_code) noexcept
    {
        if (!isOpen())
        {
            details::setPWMError(error_code, EBADF);
            return false;
        }
        const std::int64_t duty_ns = duty_cycle.nanoseconds();
        if (duty_ns < 0LL || duty_ns > cached_period_ns_)
        {
            details::setPWMError(error_code, EINVAL);
            return false;
        }
        int err = 0;
        if (!details::writeSysfsInt64(duty_fd_, duty_ns, err))
        {
            details::setPWMError(error_code, err);
            return false;
        }
        cached_duty_ns_ = duty_ns;
        details::setPWMError(error_code, 0);
        return true;
    }

    inline bool PWM::setDutyRatio(double ratio, int* error_code) noexcept
    {
        if (!isOpen())
        {
            details::setPWMError(error_code, EBADF);
            return false;
        }
        if (!std::isfinite(ratio) || ratio < 0.0 || ratio > 1.0)
        {
            details::setPWMError(error_code, EINVAL);
            return false;
        }
        const std::int64_t computed =
            static_cast<std::int64_t>(std::llround(ratio * static_cast<double>(cached_period_ns_)));
        const std::int64_t clamped =
            computed < 0LL ? 0LL : (computed > cached_period_ns_ ? cached_period_ns_ : computed);
        return setDutyCycle(osal::Duration::fromNanoseconds(clamped), error_code);
    }

    inline bool PWM::setPeriodAndDuty(
        osal::Duration period,
        osal::Duration duty_cycle,
        int* error_code
    ) noexcept
    {
        if (!isOpen())
        {
            details::setPWMError(error_code, EBADF);
            return false;
        }
        const std::int64_t period_ns = period.nanoseconds();
        const std::int64_t duty_ns = duty_cycle.nanoseconds();
        if (period_ns <= 0LL || duty_ns < 0LL || duty_ns > period_ns)
        {
            details::setPWMError(error_code, EINVAL);
            return false;
        }

        auto write_step = [&](int fd, std::int64_t value, std::int64_t& cache) noexcept {
            int err = 0;
            if (!details::writeSysfsInt64(fd, value, err))
            {
                details::setPWMError(error_code, err);
                return false;
            }
            cache = value;
            return true;
        };

        const bool ok = period_ns < cached_period_ns_
            ? (write_step(duty_fd_, duty_ns, cached_duty_ns_)
               && write_step(period_fd_, period_ns, cached_period_ns_))
            : (write_step(period_fd_, period_ns, cached_period_ns_)
               && write_step(duty_fd_, duty_ns, cached_duty_ns_));
        if (!ok)
        {
            return false;
        }

        details::setPWMError(error_code, 0);
        return true;
    }

    inline bool PWM::setEnabled(bool enabled, int* error_code) noexcept
    {
        if (!isOpen())
        {
            details::setPWMError(error_code, EBADF);
            return false;
        }
        int err = 0;
        if (!details::writeSysfsInt64(enable_fd_, enabled ? 1LL : 0LL, err))
        {
            details::setPWMError(error_code, err);
            return false;
        }
        details::setPWMError(error_code, 0);
        return true;
    }

    inline bool PWM::setPolarity(PWMPolarity polarity, int* error_code) noexcept
    {
        if (!isOpen())
        {
            details::setPWMError(error_code, EBADF);
            return false;
        }
        if (!details::isValidPWMPolarity(polarity))
        {
            details::setPWMError(error_code, EINVAL);
            return false;
        }
        if (polarity_fd_ < 0)
        {
            details::setPWMError(error_code, ENOTSUP);
            return false;
        }
        const std::string_view pol_str = details::polaritySysfsText(polarity);
        int err = 0;
        if (!details::pwriteAllZeroOffset(polarity_fd_, pol_str.data(), pol_str.size(), err))
        {
            details::setPWMError(error_code, err);
            return false;
        }
        details::setPWMError(error_code, 0);
        return true;
    }

    inline std::optional<osal::Duration> PWM::getPeriod(int* error_code) const noexcept
    {
        const auto val = details::readOpenInt64Attr(isOpen(), period_fd_, error_code);
        if (!val.has_value())
        {
            return std::nullopt;
        }
        return osal::Duration::fromNanoseconds(*val);
    }

    inline std::optional<osal::Duration> PWM::getDutyCycle(int* error_code) const noexcept
    {
        const auto val = details::readOpenInt64Attr(isOpen(), duty_fd_, error_code);
        if (!val.has_value())
        {
            return std::nullopt;
        }
        return osal::Duration::fromNanoseconds(*val);
    }

    inline std::optional<bool> PWM::isEnabled(int* error_code) const noexcept
    {
        const auto val = details::readOpenInt64Attr(isOpen(), enable_fd_, error_code);
        return val.has_value() ? std::optional<bool>(*val != 0LL) : std::nullopt;
    }

    inline std::optional<PWMPolarity> PWM::getPolarity(int* error_code) const noexcept
    {
        if (!isOpen())
        {
            details::setPWMError(error_code, EBADF);
            return std::nullopt;
        }
        if (polarity_fd_ < 0)
        {
            details::setPWMError(error_code, ENOTSUP);
            return std::nullopt;
        }

        char buf[32];
        std::size_t len = 0U;
        int err = 0;
        if (!details::preadSysfsToken(polarity_fd_, buf, sizeof(buf), len, err))
        {
            details::setPWMError(error_code, err);
            return std::nullopt;
        }
        const std::string_view token(buf, len);
        if (token == "normal")
        {
            details::setPWMError(error_code, 0);
            return PWMPolarity::Normal;
        }
        if (token == "inversed")
        {
            details::setPWMError(error_code, 0);
            return PWMPolarity::Inversed;
        }
        details::setPWMError(error_code, EIO);
        return std::nullopt;
    }

} // namespace hal
} // namespace mar

#endif //! IMPL__HAL__PWM_IMPL_HPP
