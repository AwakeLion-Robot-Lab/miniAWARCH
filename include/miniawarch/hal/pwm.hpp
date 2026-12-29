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

#ifndef HAL__PWM_HPP
#define HAL__PWM_HPP

// C++ standard library
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

// miniAWARCH library
#include "miniawarch/osal/time.hpp"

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
     * @brief active-high or active-low PWM output polarity
     */
    enum class PWMPolarity : std::uint8_t {
        /***
         * @brief high signal during duty cycle (`"normal"`)
         */
        Normal = 0U,

        /***
         * @brief low signal during duty cycle (`"inversed"`)
         */
        Inversed = 1U,
    };

    /***
     * @brief format a `PWMPolarity` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(PWMPolarity polarity) noexcept;

    /***
     * @brief configuration options for opening a Linux sysfs PWM channel
     */
    struct PWMOption {
        /***
         * @brief initial PWM period (`> 0`, defaults to 20 ms / 50 Hz)
         */
        osal::Duration period { osal::Duration::fromMilliseconds(20) };

        /***
         * @brief initial PWM active duty duration (`0 <= duty_cycle <= period`)
         */
        osal::Duration duty_cycle { osal::Duration::zero() };

        /***
         * @brief signal polarity (applied when the driver exposes a `polarity` attribute)
         */
        PWMPolarity polarity { PWMPolarity::Normal };

        /***
         * @brief enable PWM output immediately after initialization (defaults to `false`)
         */
        bool enabled { false };

        /***
         * @brief write zero duty cycle and disable output before closing (defaults to `true`)
         */
        bool disable_on_close { true };

        /***
         * @brief unexport channel on close if exported by this instance (defaults to `false`)
         */
        bool unexport_on_close { false };

        /***
         * @brief Linux sysfs PWM class root directory (defaults to `"/sys/class/pwm"`)
         */
        std::string sysfs_root { "/sys/class/pwm" };

        /***
         * @brief validate all fields and cross-field constraints
         * @throw std::invalid_argument on invalid polarity, non-positive period, out-of-range
         *                              duty cycle, or empty or overlong `sysfs_root`
         */
        void validate() const;

        /***
         * @brief compare two PWM option sets for equality
         */
        [[nodiscard]] bool operator==(const PWMOption&) const noexcept = default;
    };

    /***
     * @brief move-only RAII Linux sysfs PWM channel with pre-opened zero-heap hot descriptors
     * @details exports `/sys/class/pwm/pwmchip<chip>/pwm<channel>` idempotently during cold
     *          `open()` and caches open descriptors for `period`, `duty_cycle`, `enable`, and
     *          optional `polarity`. Hot-path updates write formatted nanosecond values
     *          (`setDutyCycle()`, `setDutyRatio()`, `setPeriod()`, `setPeriodAndDuty()`) or
     *          state/polarity strings (`setEnabled()`, `setPolarity()`) via `pwrite(2)` at offset
     *          `0` from stack buffers with zero heap allocation.
     */
    class PWM {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<PWM>;

        /***
         * @brief construct a closed `PWM` handle
         */
        PWM() noexcept = default;

        /***
         * @brief open and configure `(chip, channel)` with `opt`
         * @throw std::invalid_argument invalid `opt`
         * @throw std::system_error sysfs export, open, or attribute write failure
         */
        PWM(std::uint32_t chip, std::uint32_t channel, const PWMOption& opt = {});

        /***
         * @brief optionally disable output and close all cached sysfs descriptors
         */
        ~PWM() noexcept;

        PWM(const PWM&) = delete;
        PWM& operator=(const PWM&) = delete;

        /***
         * @brief transfer PWM descriptor ownership, leaving `other` closed
         */
        PWM(PWM&& other) noexcept;

        /***
         * @brief close any held channel and transfer ownership from `other`
         */
        PWM& operator=(PWM&& other) noexcept;

        /***
         * @brief close any previous channel, then open and configure `(chip, channel)`
         * @throw std::invalid_argument invalid `opt`
         * @throw std::system_error sysfs export, open, or attribute write failure
         */
        void open(std::uint32_t chip, std::uint32_t channel, const PWMOption& opt = {});

        /***
         * @brief non-throwing open for retry loops
         */
        [[nodiscard]] bool tryOpen(
            std::uint32_t chip,
            std::uint32_t channel,
            const PWMOption& opt = {},
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief optionally disable/unexport and close all descriptors (idempotent)
         */
        void close() noexcept;

        /***
         * @brief check whether the PWM channel is open
         */
        [[nodiscard]] bool isOpen() const noexcept;

        /***
         * @brief return configured `pwmchip` index (`0` when closed)
         */
        [[nodiscard]] std::uint32_t getChip() const noexcept;

        /***
         * @brief return configured channel index (`0` when closed)
         */
        [[nodiscard]] std::uint32_t getChannel() const noexcept;

        /***
         * @brief update PWM period in nanoseconds (zero heap; fails `EINVAL` if `< duty_cycle`)
         */
        [[nodiscard]] bool setPeriod(osal::Duration period, int* error_code = nullptr) noexcept;

        /***
         * @brief update PWM active duty duration (zero heap; fails `EINVAL` if `> period`)
         */
        [[nodiscard]] bool
        setDutyCycle(osal::Duration duty_cycle, int* error_code = nullptr) noexcept;

        /***
         * @brief update duty cycle from normalized `ratio` in `[0.0, 1.0]` (zero heap)
         */
        [[nodiscard]] bool setDutyRatio(double ratio, int* error_code = nullptr) noexcept;

        /***
         * @brief update both `period` and `duty_cycle` in sysfs-safe order without intermediate
         *        `EINVAL` errors (zero heap)
         */
        [[nodiscard]] bool setPeriodAndDuty(
            osal::Duration period,
            osal::Duration duty_cycle,
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief enable or disable PWM signal output (zero heap)
         */
        [[nodiscard]] bool setEnabled(bool enabled, int* error_code = nullptr) noexcept;

        /***
         * @brief configure PWM polarity when supported by the kernel driver (zero heap)
         */
        [[nodiscard]] bool
        setPolarity(PWMPolarity polarity, int* error_code = nullptr) noexcept;

        /***
         * @brief read active PWM period from sysfs (zero heap)
         */
        [[nodiscard]] std::optional<osal::Duration>
        getPeriod(int* error_code = nullptr) const noexcept;

        /***
         * @brief read active PWM duty cycle from sysfs (zero heap)
         */
        [[nodiscard]] std::optional<osal::Duration>
        getDutyCycle(int* error_code = nullptr) const noexcept;

        /***
         * @brief read active PWM enable state from sysfs (zero heap)
         */
        [[nodiscard]] std::optional<bool> isEnabled(int* error_code = nullptr) const noexcept;

        /***
         * @brief read active PWM polarity from sysfs when supported (zero heap)
         */
        [[nodiscard]] std::optional<PWMPolarity>
        getPolarity(int* error_code = nullptr) const noexcept;

    private:
        int period_fd_ { -1 };
        int duty_fd_ { -1 };
        int enable_fd_ { -1 };
        int polarity_fd_ { -1 };
        int unexport_fd_ { -1 };
        std::uint32_t chip_ { 0U };
        std::uint32_t channel_ { 0U };
        std::int64_t cached_period_ns_ { 0LL };
        std::int64_t cached_duty_ns_ { 0LL };
        bool disable_on_close_ { true };
        bool unexport_on_close_ { false };
        bool exported_by_us_ { false };
    };

} // namespace hal

using hal::PWM;
using hal::PWMOption;
using hal::PWMPolarity;
using hal::toString;
} // namespace mar

#include "miniawarch/impl/hal/pwm_impl.hpp"

#endif //! HAL__PWM_HPP
