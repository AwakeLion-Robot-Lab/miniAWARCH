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

#ifndef HAL__GPIO_HPP
#define HAL__GPIO_HPP

// C++ standard library
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>

// POSIX headers
#include <linux/gpio.h>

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
     * @brief electrical direction of requested GPIO lines
     */
    enum class GPIODirection : std::uint8_t {
        /***
         * @brief digital input
         */
        Input = 0U,

        /***
         * @brief digital output
         */
        Output = 1U,
    };

    /***
     * @brief edge-detection interrupt mode for input GPIO lines
     */
    enum class GPIOEdge : std::uint8_t {
        /***
         * @brief no edge event generation
         */
        None = 0U,

        /***
         * @brief trigger on inactive-to-active transitions
         */
        Rising = 1U,

        /***
         * @brief trigger on active-to-inactive transitions
         */
        Falling = 2U,

        /***
         * @brief trigger on both transitions
         */
        Both = 3U,
    };

    /***
     * @brief internal resistor bias configuration for GPIO lines
     */
    enum class GPIOBias : std::uint8_t {
        /***
         * @brief keep hardware default bias state
         */
        AsIs = 0U,

        /***
         * @brief disable internal pull-up and pull-down resistors
         */
        Disabled = 1U,

        /***
         * @brief enable internal pull-up resistor
         */
        PullUp = 2U,

        /***
         * @brief enable internal pull-down resistor
         */
        PullDown = 3U,
    };

    /***
     * @brief output stage drive mode for output GPIO lines
     */
    enum class GPIODrive : std::uint8_t {
        /***
         * @brief standard push-pull output
         */
        PushPull = 0U,

        /***
         * @brief open-drain output (`GPIO_V2_LINE_FLAG_OPEN_DRAIN`)
         */
        OpenDrain = 1U,

        /***
         * @brief open-source output (`GPIO_V2_LINE_FLAG_OPEN_SOURCE`)
         */
        OpenSource = 2U,
    };

    /***
     * @brief edge event classification decoded from `struct gpio_v2_line_event`
     */
    enum class GPIOEventType : std::uint8_t {
        /***
         * @brief rising (inactive-to-active) edge transition
         */
        RisingEdge = 1U,

        /***
         * @brief falling (active-to-inactive) edge transition
         */
        FallingEdge = 2U,
    };

    /***
     * @brief format a `GPIODirection` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(GPIODirection dir) noexcept;

    /***
     * @brief format a `GPIOEdge` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(GPIOEdge edge) noexcept;

    /***
     * @brief format a `GPIOBias` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(GPIOBias bias) noexcept;

    /***
     * @brief format a `GPIODrive` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(GPIODrive drive) noexcept;

    /***
     * @brief format a `GPIOEventType` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(GPIOEventType type) noexcept;

    /***
     * @brief configuration options for requesting or reconfiguring Linux GPIO v2 lines
     */
    struct GPIOOption {
        /***
         * @brief line direction (`Input` or `Output`)
         */
        GPIODirection direction { GPIODirection::Input };

        /***
         * @brief edge event detection mode (valid only for `GPIODirection::Input`)
         */
        GPIOEdge edge { GPIOEdge::None };

        /***
         * @brief internal pull resistor bias
         */
        GPIOBias bias { GPIOBias::AsIs };

        /***
         * @brief output drive stage (non-`PushPull` valid only for `GPIODirection::Output`)
         */
        GPIODrive drive { GPIODrive::PushPull };

        /***
         * @brief treat physical low voltage as logical active (`true`)
         */
        bool active_low { false };

        /***
         * @brief initial logical output bitmask (bit `i` sets requested line `i`)
         */
        std::uint64_t initial_values { 0ULL };

        /***
         * @brief optional hardware/kernel debounce period (valid only for `GPIODirection::Input`)
         */
        osal::Duration debounce_period {};

        /***
         * @brief suggested kernel edge-event ring capacity (`0` selects kernel default)
         */
        std::uint32_t event_buffer_size { 0U };

        /***
         * @brief kernel consumer label (`1..31` bytes, visible in `gpioinfo`)
         */
        std::string consumer { "miniawarch" };

        /***
         * @brief validate all fields and cross-field constraints
         * @throw std::invalid_argument on invalid enum, conflicting input/output options, negative
         *                              or out-of-range debounce, or invalid consumer label
         */
        void validate() const;

        /***
         * @brief compare two GPIO option sets for equality
         */
        [[nodiscard]] bool operator==(const GPIOOption&) const noexcept = default;
    };

    /***
     * @brief single timestamped edge event delivered by the Linux GPIO v2 character device
     */
    struct GPIOEvent {
        /***
         * @brief monotonic kernel event timestamp (`CLOCK_MONOTONIC`)
         */
        osal::MonotonicTimePoint timestamp {};

        /***
         * @brief edge transition direction
         */
        GPIOEventType type { GPIOEventType::RisingEdge };

        /***
         * @brief chip-local GPIO line offset that generated this event
         */
        std::uint32_t offset { 0U };

        /***
         * @brief request-wide monotonic event sequence number
         */
        std::uint32_t seqno { 0U };

        /***
         * @brief per-line monotonic event sequence number
         */
        std::uint32_t line_seqno { 0U };

        /***
         * @brief compare two GPIO events for equality
         */
        [[nodiscard]] constexpr bool operator==(const GPIOEvent&) const noexcept = default;
    };

    /***
     * @brief metadata snapshot describing a `/dev/gpiochip*` device
     */
    struct GPIOChipInfo {
        /***
         * @brief kernel chip device name
         */
        std::string name {};

        /***
         * @brief driver-supplied chip label
         */
        std::string label {};

        /***
         * @brief total number of lines exposed by this chip
         */
        std::uint32_t num_lines { 0U };

        /***
         * @brief compare two chip metadata snapshots for equality
         */
        [[nodiscard]] bool operator==(const GPIOChipInfo&) const noexcept = default;
    };

    /***
     * @brief metadata snapshot describing one line on a `/dev/gpiochip*` device
     */
    struct GPIOLineInfo {
        /***
         * @brief chip-local line offset
         */
        std::uint32_t offset { 0U };

        /***
         * @brief board or device-tree line name (may be empty)
         */
        std::string name {};

        /***
         * @brief active consumer label when `used == true`
         */
        std::string consumer {};

        /***
         * @brief whether the line is currently requested by kernel or user space
         */
        bool used { false };

        /***
         * @brief whether the line is configured active-low
         */
        bool active_low { false };

        /***
         * @brief current line direction
         */
        GPIODirection direction { GPIODirection::Input };

        /***
         * @brief compare two line metadata snapshots for equality
         */
        [[nodiscard]] bool operator==(const GPIOLineInfo&) const noexcept = default;
    };

    /***
     * @brief query name, label, and line count of a Linux GPIO chip (`GPIO_GET_CHIPINFO_IOCTL`)
     * @throw std::invalid_argument empty `chip_path`
     * @throw std::system_error open or `ioctl` failure
     */
    [[nodiscard]] GPIOChipInfo queryGPIOChipInfo(std::string_view chip_path);

    /***
     * @brief query v2 metadata for line `offset` on `chip_path` (`GPIO_V2_GET_LINEINFO_IOCTL`)
     * @throw std::invalid_argument empty `chip_path`
     * @throw std::system_error open or `ioctl` failure
     */
    [[nodiscard]] GPIOLineInfo queryGPIOLineInfo(std::string_view chip_path, std::uint32_t offset);

    /***
     * @brief scan `chip_path` to locate the offset of a named GPIO line
     * @throw std::invalid_argument empty `chip_path` or `line_name`
     * @throw std::system_error open or `ioctl` failure
     */
    [[nodiscard]] std::optional<std::uint32_t>
    findGPIOLineByName(std::string_view chip_path, std::string_view line_name);

    /***
     * @brief move-only RAII Linux GPIO character device v2 line request handle
     * @details wraps `<linux/gpio.h>` v2 ioctls directly. Supports single-line and atomic
     *          up-to-64-line batch requests, dynamic runtime reconfiguration (`setConfig()`),
     *          zero-heap `getValues()`/`setValues()`, and non-blocking edge-event reads
     *          (`readEvent()`/`readEvents()`) whose `getFD()` descriptor integrates directly with
     *          `osal::WaitSet` and `core::Executor`.
     */
    class GPIO {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<GPIO>;

        /***
         * @brief maximum simultaneous lines supported by one Linux GPIO v2 request (64)
         */
        static constexpr std::size_t kMaxLines = static_cast<std::size_t>(GPIO_V2_LINES_MAX);

        /***
         * @brief maximum consumer label length in bytes excluding NUL terminator (31)
         */
        static constexpr std::size_t kMaxConsumerLength =
            static_cast<std::size_t>(GPIO_MAX_NAME_SIZE - 1U);

        /***
         * @brief construct a closed `GPIO` handle
         */
        GPIO() noexcept = default;

        /***
         * @brief open and request a single GPIO line at `offset` on `chip_path`
         * @throw std::invalid_argument empty `chip_path` or invalid `opt`
         * @throw std::system_error open, `GPIO_V2_GET_LINE_IOCTL`, or `fcntl` failure
         */
        GPIO(std::string_view chip_path, std::uint32_t offset, const GPIOOption& opt = {});

        /***
         * @brief open and atomically request `1..kMaxLines` lines on `chip_path`
         * @throw std::invalid_argument empty `chip_path`, invalid `offsets` count, or invalid `opt`
         * @throw std::system_error open, `GPIO_V2_GET_LINE_IOCTL`, or `fcntl` failure
         */
        GPIO(
            std::string_view chip_path,
            std::span<const std::uint32_t> offsets,
            const GPIOOption& opt = {}
        );

        /***
         * @brief close the line request descriptor and release all requested lines
         */
        ~GPIO() noexcept;

        GPIO(const GPIO&) = delete;
        GPIO& operator=(const GPIO&) = delete;

        /***
         * @brief transfer line request ownership, leaving `other` closed
         */
        GPIO(GPIO&& other) noexcept;

        /***
         * @brief close any held request and transfer ownership from `other`
         */
        GPIO& operator=(GPIO&& other) noexcept;

        /***
         * @brief request a single GPIO line at `offset` on `chip_path`
         * @throw std::invalid_argument empty `chip_path` or invalid `opt`
         * @throw std::system_error open, `GPIO_V2_GET_LINE_IOCTL`, or `fcntl` failure
         */
        void open(std::string_view chip_path, std::uint32_t offset, const GPIOOption& opt = {});

        /***
         * @brief atomically request `1..kMaxLines` GPIO lines on `chip_path`
         * @throw std::invalid_argument empty `chip_path`, invalid `offsets` count, or invalid `opt`
         * @throw std::system_error open, `GPIO_V2_GET_LINE_IOCTL`, or `fcntl` failure
         */
        void open(
            std::string_view chip_path,
            std::span<const std::uint32_t> offsets,
            const GPIOOption& opt = {}
        );

        /***
         * @brief non-throwing single-line open for retry loops
         */
        [[nodiscard]] bool tryOpen(
            std::string_view chip_path,
            std::uint32_t offset,
            const GPIOOption& opt = {},
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief non-throwing multi-line open for retry loops
         */
        [[nodiscard]] bool tryOpen(
            std::string_view chip_path,
            std::span<const std::uint32_t> offsets,
            const GPIOOption& opt = {},
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief release requested lines and close the kernel descriptor (idempotent)
         */
        void close() noexcept;

        /***
         * @brief dynamically reconfigure active lines without releasing ownership
         * @throw std::logic_error handle is not open
         * @throw std::invalid_argument invalid `opt`
         * @throw std::system_error `GPIO_V2_LINE_SET_CONFIG_IOCTL` failure
         */
        void setConfig(const GPIOOption& opt);

        /***
         * @brief check whether this handle owns an active line request
         */
        [[nodiscard]] bool isOpen() const noexcept;

        /***
         * @brief return the non-blocking line request descriptor for `WaitSet`, or `-1` if closed
         */
        [[nodiscard]] int getFD() const noexcept;

        /***
         * @brief return number of lines held by this request (`0` when closed)
         */
        [[nodiscard]] std::size_t getLineCount() const noexcept;

        /***
         * @brief atomically read logical line states selected by `mask` (zero heap)
         */
        [[nodiscard]] bool getValues(
            std::uint64_t& out_bits,
            std::uint64_t mask,
            int* error_code = nullptr
        ) const noexcept;

        /***
         * @brief atomically drive logical output states selected by `mask` (zero heap)
         */
        [[nodiscard]] bool
        setValues(std::uint64_t bits, std::uint64_t mask, int* error_code = nullptr) noexcept;

        /***
         * @brief read logical level of line at request slot `index` (zero heap)
         */
        [[nodiscard]] std::optional<bool>
        getValue(std::size_t index = 0U, int* error_code = nullptr) const noexcept;

        /***
         * @brief drive logical level of output line at request slot `index` (zero heap)
         */
        [[nodiscard]] bool
        setValue(bool active, std::size_t index = 0U, int* error_code = nullptr) noexcept;

        /***
         * @brief read one pending edge event without blocking (`std::nullopt` on `EAGAIN`)
         */
        [[nodiscard]] std::optional<GPIOEvent> readEvent(int* error_code = nullptr) noexcept;

        /***
         * @brief read up to `dst.size()` pending edge events without heap allocation
         */
        [[nodiscard]] std::size_t
        readEvents(std::span<GPIOEvent> dst, int* error_code = nullptr) noexcept;

    private:
        int fd_ { -1 };
        std::size_t line_count_ { 0U };
    };

} // namespace hal

using hal::findGPIOLineByName;
using hal::GPIO;
using hal::GPIOBias;
using hal::GPIOChipInfo;
using hal::GPIODirection;
using hal::GPIODrive;
using hal::GPIOEdge;
using hal::GPIOEvent;
using hal::GPIOEventType;
using hal::GPIOLineInfo;
using hal::GPIOOption;
using hal::queryGPIOChipInfo;
using hal::queryGPIOLineInfo;
using hal::toString;
} // namespace mar

#include "miniawarch/impl/hal/gpio_impl.hpp"

#endif //! HAL__GPIO_HPP
