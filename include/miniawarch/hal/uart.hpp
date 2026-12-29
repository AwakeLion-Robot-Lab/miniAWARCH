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

#ifndef HAL__UART_HPP
#define HAL__UART_HPP

// C++ standard library
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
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
     * @brief serial frame parity bit configuration
     */
    enum class UARTParity : std::uint8_t {
        /***
         * @brief no parity bit
         */
        None = 0U,

        /***
         * @brief even parity bit
         */
        Even = 1U,

        /***
         * @brief odd parity bit
         */
        Odd = 2U,
    };

    /***
     * @brief kernel UART queue selector for `UART::flush()`
     */
    enum class UARTFlushDirection : std::uint8_t {
        /***
         * @brief discard unread received bytes (`TCIFLUSH`)
         */
        Input = 0U,

        /***
         * @brief discard unsent transmitted bytes (`TCOFLUSH`)
         */
        Output = 1U,

        /***
         * @brief discard both input and output queues (`TCIOFLUSH`)
         */
        Both = 2U,
    };

    /***
     * @brief outcome category of a non-blocking `UART` I/O operation
     */
    enum class UARTStatus : std::uint8_t {
        /***
         * @brief operation transferred bytes or completed cleanly
         */
        Ok = 0U,

        /***
         * @brief non-blocking descriptor has no data ready or TX buffer full (`EAGAIN`)
         */
        WouldBlock = 1U,

        /***
         * @brief port is closed or peer/USB device disconnected
         */
        Disconnected = 2U,

        /***
         * @brief unexpected OS I/O error; inspect `UARTIOResult::error_code`
         */
        Error = 3U,
    };

    /***
     * @brief format a `UARTParity` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(UARTParity parity) noexcept;

    /***
     * @brief format a `UARTFlushDirection` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(UARTFlushDirection dir) noexcept;

    /***
     * @brief format a `UARTStatus` value as an ASCII name
     */
    [[nodiscard]] constexpr std::string_view toString(UARTStatus status) noexcept;

    /***
     * @brief zero-allocation outcome of `UART::readSome()` or `UART::writeSome()`
     */
    struct UARTIOResult {
        /***
         * @brief number of bytes transferred
         */
        std::size_t bytes { 0U };

        /***
         * @brief classified I/O outcome
         */
        UARTStatus status { UARTStatus::Ok };

        /***
         * @brief captured POSIX `errno`, or `0` on success
         */
        int error_code { 0 };

        /***
         * @brief check whether `status == UARTStatus::Ok`
         */
        [[nodiscard]] constexpr bool ok() const noexcept
        {
            return status == UARTStatus::Ok;
        }

        /***
         * @brief compare two I/O results for equality
         */
        [[nodiscard]] constexpr bool operator==(const UARTIOResult&) const noexcept = default;
    };

    /***
     * @brief configuration options for opening or reconfiguring a Linux `UART`
     */
    struct UARTOption {
        /***
         * @brief baud rate configured via Linux `termios2` (`BOTHER`, supports arbitrary rates)
         */
        std::uint32_t baud_rate { 1'000'000U };

        /***
         * @brief data bits per frame (`5`, `6`, `7`, or `8`)
         */
        std::uint8_t data_bits { 8U };

        /***
         * @brief stop bits per frame (`1` or `2`)
         */
        std::uint8_t stop_bits { 1U };

        /***
         * @brief frame parity mode
         */
        UARTParity parity { UARTParity::None };

        /***
         * @brief enable hardware RTS/CTS flow control (`CRTSCTS`, defaults to `false`)
         */
        bool hw_flow_control { false };

        /***
         * @brief acquire exclusive port lock via `TIOCEXCL` (defaults to `true`)
         */
        bool exclusive { true };

        /***
         * @brief best-effort `ASYNC_LOW_LATENCY` via `TIOCSSERIAL` (driver errors ignored)
         */
        bool low_latency { true };

        /***
         * @brief validate all option fields
         * @throw std::invalid_argument on zero baud rate, unsupported frame format, or invalid enum
         */
        void validate() const;

        /***
         * @brief compare two UART option sets for equality
         */
        [[nodiscard]] constexpr bool operator==(const UARTOption&) const noexcept = default;
    };

    /***
     * @brief locate a Linux `/dev/ttyACM*` or `/dev/ttyUSB*` node via sysfs matching USB VID/PID
     *        and an optional USB serial string
     * @param vid 16-bit USB vendor ID
     * @param pid 16-bit USB product ID
     * @param usb_serial optional exact USB serial string filter (empty matches any serial)
     * @param sysfs_tty_root sysfs TTY class root (defaults to `"/sys/class/tty"`)
     * @return resolved `"/dev/tty..."` path in deterministic lexical order, or `std::nullopt`
     */
    [[nodiscard]] std::optional<std::string> resolveUSBTTY(
        std::uint16_t vid,
        std::uint16_t pid,
        std::string_view usb_serial = {},
        std::string_view sysfs_tty_root = "/sys/class/tty"
    );

    /***
     * @brief move-only RAII non-blocking Linux UART port designed for `osal::WaitSet` and
     *        `core::Executor`
     * @details configures raw binary mode and arbitrary baud rates via Linux `termios2`
     *          (`TCGETS2`/`TCSETS2` with `BOTHER`). Cold-path `open()`, `setBaudRate()`, and
     *          `setOption()` validate parameters and throw typed exceptions; `tryOpen()` is
     *          non-throwing for reconnect loops; hot-path `readSome()`, `writeSome()`, `flush()`,
     *          `getReadableBytes()`, and `getFD()` allocate zero heap memory.
     */
    class UART {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<UART>;

        /***
         * @brief construct a closed `UART` handle
         */
        UART() noexcept = default;

        /***
         * @brief open and configure `device` with `opt`
         * @param device Linux TTY device path (for example `"/dev/ttyACM0"` or `"/dev/ttyS1"`)
         * @param opt serial line parameters
         * @throw std::invalid_argument empty device path or invalid `opt`
         * @throw std::system_error OS open or `ioctl` failure
         */
        explicit UART(std::string_view device, const UARTOption& opt = {});

        /***
         * @brief close the underlying descriptor if open
         */
        ~UART() noexcept;

        UART(const UART&) = delete;
        UART& operator=(const UART&) = delete;

        /***
         * @brief transfer descriptor ownership, leaving `other` closed
         */
        UART(UART&& other) noexcept;

        /***
         * @brief close any open descriptor and transfer ownership from `other`
         */
        UART& operator=(UART&& other) noexcept;

        /***
         * @brief close any previous port, then open and configure `device`
         * @throw std::invalid_argument empty device path or invalid `opt`
         * @throw std::system_error OS open or `ioctl` failure
         */
        void open(std::string_view device, const UARTOption& opt = {});

        /***
         * @brief non-throwing open for reconnect loops
         * @param device Linux TTY device path
         * @param opt serial line parameters
         * @param error_code optional output receiving POSIX `errno` (`0` on success)
         * @return `true` when opened and configured; `false` otherwise
         */
        [[nodiscard]] bool tryOpen(
            std::string_view device,
            const UARTOption& opt = {},
            int* error_code = nullptr
        ) noexcept;

        /***
         * @brief close the descriptor if open (idempotent)
         */
        void close() noexcept;

        /***
         * @brief reconfigure all line parameters on an open port
         * @throw std::logic_error port is not open
         * @throw std::invalid_argument invalid `opt`
         * @throw std::system_error `TCGETS2`/`TCSETS2` failure
         */
        void setOption(const UARTOption& opt);

        /***
         * @brief update the baud rate on an open port via `termios2`
         * @throw std::logic_error port is not open
         * @throw std::invalid_argument `baud_rate == 0`
         * @throw std::system_error `TCGETS2`/`TCSETS2` failure
         */
        void setBaudRate(std::uint32_t baud_rate);

        /***
         * @brief query the active kernel output baud rate via `TCGETS2`
         * @throw std::logic_error port is not open
         * @throw std::system_error `TCGETS2` failure
         */
        [[nodiscard]] std::uint32_t getBaudRate() const;

        /***
         * @brief check whether the port holds a valid open descriptor
         */
        [[nodiscard]] bool isOpen() const noexcept;

        /***
         * @brief return the non-blocking Linux file descriptor for `WaitSet`, or `-1` if closed
         */
        [[nodiscard]] int getFD() const noexcept;

        /***
         * @brief perform one non-blocking read retrying `EINTR` with zero heap allocation
         */
        [[nodiscard]] UARTIOResult readSome(std::span<std::byte> dst) noexcept;

        /***
         * @brief perform one non-blocking write retrying `EINTR` with zero heap allocation
         */
        [[nodiscard]] UARTIOResult writeSome(std::span<const std::byte> src) noexcept;

        /***
         * @brief discard queued kernel RX, TX, or both buffers (`TCFLSH`)
         */
        [[nodiscard]] bool flush(UARTFlushDirection dir = UARTFlushDirection::Both) noexcept;

        /***
         * @brief wait until all kernel-buffered output bytes have been transmitted (`tcdrain`)
         */
        [[nodiscard]] bool drain() noexcept;

        /***
         * @brief query unread byte count queued in the kernel RX buffer (`FIONREAD`)
         */
        [[nodiscard]] std::optional<std::size_t> getReadableBytes() const noexcept;

    private:
        int fd_ { -1 };
    };

} // namespace hal

using hal::resolveUSBTTY;
using hal::toString;
using hal::UART;
using hal::UARTFlushDirection;
using hal::UARTIOResult;
using hal::UARTOption;
using hal::UARTParity;
using hal::UARTStatus;
} // namespace mar

#include "miniawarch/impl/hal/uart_impl.hpp"

#endif //! HAL__UART_HPP
