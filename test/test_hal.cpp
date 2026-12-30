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

// C++ standard library
#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <linux/gpio.h>
#include <linux/spi/spidev.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/core/executor.hpp"
#include "miniawarch/core/node.hpp"
#include "miniawarch/hal/gpio.hpp"
#include "miniawarch/hal/pwm.hpp"
#include "miniawarch/hal/spi.hpp"
#include "miniawarch/hal/uart.hpp"
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/thread.hpp"
#include "miniawarch/osal/time.hpp"
#include "utils.hpp"

namespace {

using mar::core::ExecMode;
using mar::core::Executor;
using mar::core::Node;
using mar::core::NodeExecOption;
using mar::hal::findGPIOLineByName;
using mar::hal::GPIO;
using mar::hal::GPIOBias;
using mar::hal::GPIODirection;
using mar::hal::GPIODrive;
using mar::hal::GPIOEdge;
using mar::hal::GPIOEvent;
using mar::hal::GPIOEventType;
using mar::hal::GPIOOption;
using mar::hal::PWM;
using mar::hal::PWMOption;
using mar::hal::PWMPolarity;
using mar::hal::queryGPIOChipInfo;
using mar::hal::queryGPIOLineInfo;
using mar::hal::resolveUSBTTY;
using mar::hal::SPI;
using mar::hal::SPIBitOrder;
using mar::hal::SPIMode;
using mar::hal::SPIOption;
using mar::hal::SPITransfer;
using mar::hal::toString;
using mar::hal::UART;
using mar::hal::UARTFlushDirection;
using mar::hal::UARTIOResult;
using mar::hal::UARTOption;
using mar::hal::UARTParity;
using mar::hal::UARTStatus;
using mar::osal::Duration;
using mar::osal::EventMask;
using mar::osal::MonotonicTimePoint;
using mar::osal::Thread;
using mar::osal::TickInfo;
using mar::osal::WaitResult;
using mar::osal::WaitSet;
using mar::osal::WaitStatus;

static_assert(!std::is_copy_constructible_v<UART>);
static_assert(!std::is_copy_assignable_v<UART>);
static_assert(std::is_nothrow_move_constructible_v<UART>);
static_assert(std::is_nothrow_move_assignable_v<UART>);
static_assert(std::is_nothrow_destructible_v<UART>);
static_assert(std::is_same_v<UART::Ptr, std::unique_ptr<UART>>);

static_assert(!std::is_copy_constructible_v<GPIO>);
static_assert(!std::is_copy_assignable_v<GPIO>);
static_assert(std::is_nothrow_move_constructible_v<GPIO>);
static_assert(std::is_nothrow_move_assignable_v<GPIO>);
static_assert(std::is_nothrow_destructible_v<GPIO>);
static_assert(std::is_same_v<GPIO::Ptr, std::unique_ptr<GPIO>>);

static_assert(!std::is_copy_constructible_v<SPI>);
static_assert(!std::is_copy_assignable_v<SPI>);
static_assert(std::is_nothrow_move_constructible_v<SPI>);
static_assert(std::is_nothrow_move_assignable_v<SPI>);
static_assert(std::is_nothrow_destructible_v<SPI>);
static_assert(std::is_same_v<SPI::Ptr, std::unique_ptr<SPI>>);

static_assert(!std::is_copy_constructible_v<PWM>);
static_assert(!std::is_copy_assignable_v<PWM>);
static_assert(std::is_nothrow_move_constructible_v<PWM>);
static_assert(std::is_nothrow_move_assignable_v<PWM>);
static_assert(std::is_nothrow_destructible_v<PWM>);
static_assert(std::is_same_v<PWM::Ptr, std::unique_ptr<PWM>>);

static_assert(noexcept(std::declval<UART&>().readSome(std::span<std::byte> {})));
static_assert(noexcept(std::declval<UART&>().writeSome(std::span<const std::byte> {})));
static_assert(noexcept(std::declval<UART&>().flush(UARTFlushDirection::Both)));
static_assert(noexcept(std::declval<UART&>().drain()));
static_assert(noexcept(std::declval<const UART&>().getReadableBytes()));

static_assert(
    noexcept(std::declval<const GPIO&>().getValues(std::declval<std::uint64_t&>(), 1ULL, nullptr))
);
static_assert(noexcept(std::declval<GPIO&>().setValues(1ULL, 1ULL, nullptr)));
static_assert(noexcept(std::declval<const GPIO&>().getValue(0U, nullptr)));
static_assert(noexcept(std::declval<GPIO&>().setValue(true, 0U, nullptr)));
static_assert(noexcept(std::declval<GPIO&>().readEvent(nullptr)));
static_assert(noexcept(std::declval<GPIO&>().readEvents(std::span<GPIOEvent> {}, nullptr)));

static_assert(noexcept(std::declval<SPI&>().transfer(
    std::span<const std::byte> {},
    std::span<std::byte> {},
    nullptr
)));
static_assert(
    noexcept(std::declval<SPI&>().transferBatch(std::span<const SPITransfer> {}, nullptr))
);
static_assert(noexcept(std::declval<SPI&>().write(std::span<const std::byte> {}, nullptr)));
static_assert(noexcept(std::declval<SPI&>().read(std::span<std::byte> {}, nullptr)));
static_assert(noexcept(std::declval<SPI&>().writeThenRead(
    std::span<const std::byte> {},
    std::span<std::byte> {},
    nullptr
)));

static_assert(noexcept(std::declval<PWM&>().setPeriod(Duration::fromMilliseconds(1), nullptr)));
static_assert(noexcept(std::declval<PWM&>().setDutyCycle(Duration::zero(), nullptr)));
static_assert(noexcept(std::declval<PWM&>().setDutyRatio(0.5, nullptr)));
static_assert(noexcept(std::declval<PWM&>().setPeriodAndDuty(
    Duration::fromMilliseconds(1),
    Duration::zero(),
    nullptr
)));
static_assert(noexcept(std::declval<PWM&>().setEnabled(false, nullptr)));
static_assert(noexcept(std::declval<PWM&>().setPolarity(PWMPolarity::Normal, nullptr)));
static_assert(noexcept(std::declval<const PWM&>().getPeriod(nullptr)));
static_assert(noexcept(std::declval<const PWM&>().getDutyCycle(nullptr)));
static_assert(noexcept(std::declval<const PWM&>().isEnabled(nullptr)));
static_assert(noexcept(std::declval<const PWM&>().getPolarity(nullptr)));

struct ScopedPTY {
    int master_fd { -1 };
    std::string slave_path {};

    ScopedPTY()
    {
        int slave_fd = -1;
        char name_buf[256] {};
        if (::openpty(&master_fd, &slave_fd, name_buf, nullptr, nullptr) != 0)
        {
            throw std::system_error(errno, std::generic_category(), "openpty failed");
        }
        slave_path = name_buf;

        struct termios raw {};
        if (::tcgetattr(master_fd, &raw) == 0)
        {
            ::cfmakeraw(&raw);
            (void)::tcsetattr(master_fd, TCSANOW, &raw);
        }
        const int fl = ::fcntl(master_fd, F_GETFL, 0);
        if (fl >= 0)
        {
            (void)::fcntl(master_fd, F_SETFL, fl | O_NONBLOCK);
        }

        (void)::close(slave_fd);
    }

    ~ScopedPTY() noexcept
    {
        closeMaster();
    }

    ScopedPTY(const ScopedPTY&) = delete;
    ScopedPTY& operator=(const ScopedPTY&) = delete;

    void closeMaster() noexcept
    {
        if (master_fd >= 0)
        {
            (void)::close(master_fd);
            master_fd = -1;
        }
    }
};

void writeFileText(const std::filesystem::path& path, std::string_view text)
{
    std::filesystem::create_directories(path.parent_path());
    std::ofstream ofs(path, std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(ofs.is_open()) << "failed to create " << path;
    ofs.write(text.data(), static_cast<std::streamsize>(text.size()));
    ASSERT_TRUE(ofs.good());
}

void writeAllMaster(int fd, std::span<const std::byte> data)
{
    std::size_t sent = 0U;
    const MonotonicTimePoint deadline = MonotonicTimePoint::now() + Duration::fromMilliseconds(500);
    while (sent < data.size())
    {
        const ssize_t n = ::write(fd, data.data() + sent, data.size() - sent);
        if (n > 0)
        {
            sent += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
        {
            ASSERT_LT(MonotonicTimePoint::now(), deadline);
            mar::osal::sleepFor(Duration::fromMicroseconds(200));
            continue;
        }
        FAIL() << "master write failed with errno=" << errno;
    }
}

void readAllMaster(int fd, std::span<std::byte> dst)
{
    std::size_t got = 0U;
    const MonotonicTimePoint deadline = MonotonicTimePoint::now() + Duration::fromMilliseconds(500);
    while (got < dst.size())
    {
        const ssize_t n = ::read(fd, dst.data() + got, dst.size() - got);
        if (n > 0)
        {
            got += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK))
        {
            ASSERT_LT(MonotonicTimePoint::now(), deadline);
            mar::osal::sleepFor(Duration::fromMicroseconds(200));
            continue;
        }
        FAIL() << "master read failed with n=" << n << " errno=" << errno;
    }
}

void readAllUART(UART& uart, std::span<std::byte> dst)
{
    std::size_t got = 0U;
    const MonotonicTimePoint deadline = MonotonicTimePoint::now() + Duration::fromMilliseconds(500);
    while (got < dst.size())
    {
        const UARTIOResult res = uart.readSome(dst.subspan(got));
        if (res.status == UARTStatus::Ok)
        {
            got += res.bytes;
            continue;
        }
        if (res.status == UARTStatus::WouldBlock)
        {
            ASSERT_LT(MonotonicTimePoint::now(), deadline);
            mar::osal::sleepFor(Duration::fromMicroseconds(200));
            continue;
        }
        FAIL() << "UART::readSome returned " << toString(res.status)
               << " errno=" << res.error_code;
    }
}

void writeAllUART(UART& uart, std::span<const std::byte> src)
{
    std::size_t sent = 0U;
    const MonotonicTimePoint deadline = MonotonicTimePoint::now() + Duration::fromMilliseconds(500);
    while (sent < src.size())
    {
        const UARTIOResult res = uart.writeSome(src.subspan(sent));
        if (res.status == UARTStatus::Ok)
        {
            sent += res.bytes;
            continue;
        }
        if (res.status == UARTStatus::WouldBlock)
        {
            ASSERT_LT(MonotonicTimePoint::now(), deadline);
            mar::osal::sleepFor(Duration::fromMicroseconds(200));
            continue;
        }
        FAIL() << "UART::writeSome returned " << toString(res.status)
               << " errno=" << res.error_code;
    }
}

TEST(HALTest, EnumToStringCoversAllValidAndUnknownValues)
{
    EXPECT_EQ(toString(UARTParity::None), "None");
    EXPECT_EQ(toString(UARTParity::Even), "Even");
    EXPECT_EQ(toString(UARTParity::Odd), "Odd");
    EXPECT_EQ(toString(static_cast<UARTParity>(99U)), "Unknown");

    EXPECT_EQ(toString(UARTFlushDirection::Input), "Input");
    EXPECT_EQ(toString(UARTFlushDirection::Output), "Output");
    EXPECT_EQ(toString(UARTFlushDirection::Both), "Both");
    EXPECT_EQ(toString(static_cast<UARTFlushDirection>(99U)), "Unknown");

    EXPECT_EQ(toString(UARTStatus::Ok), "Ok");
    EXPECT_EQ(toString(UARTStatus::WouldBlock), "WouldBlock");
    EXPECT_EQ(toString(UARTStatus::Disconnected), "Disconnected");
    EXPECT_EQ(toString(UARTStatus::Error), "Error");
    EXPECT_EQ(toString(static_cast<UARTStatus>(99U)), "Unknown");

    EXPECT_EQ(toString(GPIODirection::Input), "Input");
    EXPECT_EQ(toString(GPIODirection::Output), "Output");
    EXPECT_EQ(toString(static_cast<GPIODirection>(99U)), "Unknown");

    EXPECT_EQ(toString(GPIOEdge::None), "None");
    EXPECT_EQ(toString(GPIOEdge::Rising), "Rising");
    EXPECT_EQ(toString(GPIOEdge::Falling), "Falling");
    EXPECT_EQ(toString(GPIOEdge::Both), "Both");
    EXPECT_EQ(toString(static_cast<GPIOEdge>(99U)), "Unknown");

    EXPECT_EQ(toString(GPIOBias::AsIs), "AsIs");
    EXPECT_EQ(toString(GPIOBias::Disabled), "Disabled");
    EXPECT_EQ(toString(GPIOBias::PullUp), "PullUp");
    EXPECT_EQ(toString(GPIOBias::PullDown), "PullDown");
    EXPECT_EQ(toString(static_cast<GPIOBias>(99U)), "Unknown");

    EXPECT_EQ(toString(GPIODrive::PushPull), "PushPull");
    EXPECT_EQ(toString(GPIODrive::OpenDrain), "OpenDrain");
    EXPECT_EQ(toString(GPIODrive::OpenSource), "OpenSource");
    EXPECT_EQ(toString(static_cast<GPIODrive>(99U)), "Unknown");

    EXPECT_EQ(toString(GPIOEventType::RisingEdge), "RisingEdge");
    EXPECT_EQ(toString(GPIOEventType::FallingEdge), "FallingEdge");
    EXPECT_EQ(toString(static_cast<GPIOEventType>(99U)), "Unknown");

    EXPECT_EQ(toString(SPIMode::Mode0), "Mode0");
    EXPECT_EQ(toString(SPIMode::Mode1), "Mode1");
    EXPECT_EQ(toString(SPIMode::Mode2), "Mode2");
    EXPECT_EQ(toString(SPIMode::Mode3), "Mode3");
    EXPECT_EQ(toString(static_cast<SPIMode>(99U)), "Unknown");

    EXPECT_EQ(toString(SPIBitOrder::MSBFirst), "MSBFirst");
    EXPECT_EQ(toString(SPIBitOrder::LSBFirst), "LSBFirst");
    EXPECT_EQ(toString(static_cast<SPIBitOrder>(99U)), "Unknown");

    EXPECT_EQ(toString(PWMPolarity::Normal), "normal");
    EXPECT_EQ(toString(PWMPolarity::Inversed), "inversed");
    EXPECT_EQ(toString(static_cast<PWMPolarity>(99U)), "Unknown");
}

TEST(UARTTest, OptionValidationRejectsInvalidParameters)
{
    UARTOption opt {};
    EXPECT_NO_THROW(opt.validate());

    opt.baud_rate = 0U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.baud_rate = 2'000'000U;

    opt.data_bits = 4U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.data_bits = 9U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.data_bits = 8U;

    opt.stop_bits = 0U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.stop_bits = 3U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.stop_bits = 2U;

    opt.parity = static_cast<UARTParity>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.parity = UARTParity::Odd;
    EXPECT_NO_THROW(opt.validate());
}

TEST(UARTTest, ClosedAndOpenFailurePaths)
{
    UART uart;
    EXPECT_FALSE(uart.isOpen());
    EXPECT_EQ(uart.getFD(), -1);
    EXPECT_FALSE(uart.flush(UARTFlushDirection::Both));
    EXPECT_FALSE(uart.drain());
    EXPECT_FALSE(uart.getReadableBytes().has_value());

    std::array<std::byte, 4U> buf {};
    const UARTIOResult r_closed = uart.readSome(buf);
    EXPECT_FALSE(r_closed.ok());
    EXPECT_EQ(r_closed.status, UARTStatus::Disconnected);
    EXPECT_EQ(r_closed.error_code, EBADF);

    const UARTIOResult w_closed = uart.writeSome(buf);
    EXPECT_FALSE(w_closed.ok());
    EXPECT_EQ(w_closed.status, UARTStatus::Disconnected);
    EXPECT_EQ(w_closed.error_code, EBADF);

    EXPECT_THROW(uart.setOption(UARTOption {}), std::logic_error);
    EXPECT_THROW(uart.setBaudRate(115'200U), std::logic_error);
    EXPECT_THROW((void)uart.getBaudRate(), std::logic_error);

    EXPECT_THROW(uart.open("", UARTOption {}), std::invalid_argument);
    EXPECT_THROW(uart.open("/dev/nonexistent_uart_mar_0", UARTOption {}), std::system_error);

    int err = 0;
    EXPECT_FALSE(uart.tryOpen("", UARTOption {}, &err));
    EXPECT_EQ(err, EINVAL);

    UARTOption bad_opt {};
    bad_opt.baud_rate = 0U;
    EXPECT_FALSE(uart.tryOpen("/dev/null", bad_opt, &err));
    EXPECT_EQ(err, EINVAL);

    const std::string overlong(300U, 'a');
    EXPECT_FALSE(uart.tryOpen(overlong, UARTOption {}, &err));
    EXPECT_EQ(err, ENAMETOOLONG);

    EXPECT_FALSE(uart.tryOpen("/dev/nonexistent_uart_mar_0", UARTOption {}, &err));
    EXPECT_EQ(err, ENOENT);

    EXPECT_FALSE(uart.tryOpen("/dev/null", UARTOption {}, &err));
    EXPECT_EQ(err, ENOTTY);
    EXPECT_FALSE(uart.isOpen());
}

TEST(UARTTest, PtyRawBinaryRoundTripArbitraryBaudAndOptions)
{
    ScopedPTY pty;

    UARTOption opt {};
    opt.baud_rate = 2'000'000U;
    opt.data_bits = 8U;
    opt.stop_bits = 1U;
    opt.parity = UARTParity::None;
    opt.hw_flow_control = false;
    opt.exclusive = true;
    opt.low_latency = true;

    UART uart(pty.slave_path, opt);
    ASSERT_TRUE(uart.isOpen());
    EXPECT_GE(uart.getFD(), 0);
    EXPECT_EQ(uart.getBaudRate(), 2'000'000U);

    std::array<std::byte, 16U> probe {};
    const UARTIOResult empty_read = uart.readSome(probe);
    EXPECT_EQ(empty_read.status, UARTStatus::WouldBlock);
    EXPECT_EQ(empty_read.bytes, 0U);
    EXPECT_TRUE(empty_read.error_code == EAGAIN || empty_read.error_code == EWOULDBLOCK);

    const UARTIOResult zero_r = uart.readSome({});
    EXPECT_TRUE(zero_r.ok());
    EXPECT_EQ(zero_r.bytes, 0U);
    const UARTIOResult zero_w = uart.writeSome({});
    EXPECT_TRUE(zero_w.ok());
    EXPECT_EQ(zero_w.bytes, 0U);

    uart.setBaudRate(3'000'000U);
    EXPECT_EQ(uart.getBaudRate(), 3'000'000U);
    EXPECT_THROW(uart.setBaudRate(0U), std::invalid_argument);

    for (const std::uint8_t bits : { std::uint8_t { 5U }, std::uint8_t { 6U }, std::uint8_t { 7U },
                                     std::uint8_t { 8U } })
    {
        UARTOption frame_opt {};
        frame_opt.baud_rate = 921'600U;
        frame_opt.data_bits = bits;
        frame_opt.stop_bits = bits == 8U ? 1U : 2U;
        frame_opt.parity = bits == 5U ? UARTParity::Even
            : (bits == 6U ? UARTParity::Odd : UARTParity::None);
        frame_opt.hw_flow_control = (bits == 7U);
        uart.setOption(frame_opt);
        EXPECT_EQ(uart.getBaudRate(), 921'600U);
    }

    opt.baud_rate = 2'000'000U;
    uart.setOption(opt);
    EXPECT_EQ(uart.getBaudRate(), 2'000'000U);

    std::array<std::byte, 256U> all_bytes {};
    for (std::size_t i = 0U; i < all_bytes.size(); ++i)
    {
        all_bytes[i] = static_cast<std::byte>(i);
    }

    writeAllMaster(pty.master_fd, all_bytes);

    const MonotonicTimePoint wait_deadline =
        MonotonicTimePoint::now() + Duration::fromMilliseconds(300);
    std::optional<std::size_t> readable;
    do
    {
        readable = uart.getReadableBytes();
        if (readable.has_value() && *readable >= all_bytes.size())
        {
            break;
        }
        mar::osal::sleepFor(Duration::fromMicroseconds(200));
    } while (MonotonicTimePoint::now() < wait_deadline);
    ASSERT_TRUE(readable.has_value());
    EXPECT_GE(*readable, all_bytes.size());

    std::array<std::byte, 256U> rx_from_master {};
    readAllUART(uart, rx_from_master);
    EXPECT_EQ(rx_from_master, all_bytes);

    writeAllUART(uart, all_bytes);
    EXPECT_TRUE(uart.drain());

    std::array<std::byte, 256U> rx_at_master {};
    readAllMaster(pty.master_fd, rx_at_master);
    EXPECT_EQ(rx_at_master, all_bytes);

    const std::array<std::byte, 4U> trash {
        std::byte { 0xAA }, std::byte { 0xBB }, std::byte { 0xCC }, std::byte { 0xDD }
    };
    writeAllMaster(pty.master_fd, trash);
    mar::osal::sleepFor(Duration::fromMilliseconds(5));
    EXPECT_TRUE(uart.flush(UARTFlushDirection::Input));
    EXPECT_TRUE(uart.flush(UARTFlushDirection::Output));
    EXPECT_TRUE(uart.flush(UARTFlushDirection::Both));
    EXPECT_FALSE(uart.flush(static_cast<UARTFlushDirection>(99U)));

    const int original_fd = uart.getFD();
    UART moved(std::move(uart));
    EXPECT_FALSE(uart.isOpen());
    EXPECT_EQ(uart.getFD(), -1);
    EXPECT_TRUE(moved.isOpen());
    EXPECT_EQ(moved.getFD(), original_fd);

    UART assigned;
    assigned = std::move(moved);
    EXPECT_FALSE(moved.isOpen());
    EXPECT_TRUE(assigned.isOpen());
    EXPECT_EQ(assigned.getFD(), original_fd);

    pty.closeMaster();
    const UARTIOResult after_hangup = assigned.readSome(probe);
    EXPECT_EQ(after_hangup.status, UARTStatus::Disconnected);

    assigned.close();
    EXPECT_FALSE(assigned.isOpen());
    assigned.close();
}

TEST(UARTTest, WaitSetAndExecutorFDTriggerIntegration)
{
    ScopedPTY pty;
    UARTOption opt {};
    opt.baud_rate = 1'000'000U;
    UART uart(pty.slave_path, opt);

    WaitSet<4> wait_set;
    ASSERT_TRUE(wait_set.addFD(uart.getFD(), EventMask::Readable, 42U));

    const std::array<std::byte, 4U> ping {
        std::byte { 0x5A }, std::byte { 0xA5 }, std::byte { 0x01 }, std::byte { 0x02 }
    };
    writeAllMaster(pty.master_fd, ping);

    const WaitResult wr = wait_set.waitFor(Duration::fromMilliseconds(200));
    EXPECT_EQ(wr.status, WaitStatus::Ready);
    ASSERT_EQ(wr.events.size(), 1U);
    EXPECT_EQ(wr.events[0].tag, 42U);

    std::array<std::byte, 4U> got {};
    readAllUART(uart, got);
    EXPECT_EQ(got, ping);
    EXPECT_TRUE(wait_set.removeFD(uart.getFD()));

    Executor exec;
    std::array<std::byte, 4U> exec_got {};
    std::size_t exec_bytes = 0U;
    std::atomic<bool> done { false };

    Node uart_node("hal_uart_rx", {}, [&](const TickInfo&) {
        const UARTIOResult res = uart.readSome(std::span<std::byte>(exec_got).subspan(exec_bytes));
        if (res.ok())
        {
            exec_bytes += res.bytes;
            if (exec_bytes == exec_got.size())
            {
                done.store(true, std::memory_order_release);
                exec.requestStop();
            }
        }
    });

    exec.addNode(uart_node, NodeExecOption { 0U, ExecMode::EventDriven, Duration::zero(), 0 });
    exec.addFDTrigger(0U, uart.getFD(), EventMask::Readable, uart_node);

    Thread writer([&]() {
        mar::osal::sleepFor(Duration::fromMilliseconds(15));
        writeAllMaster(pty.master_fd, ping);
    });

    exec.spin();
    writer.join();

    EXPECT_TRUE(done.load(std::memory_order_acquire));
    EXPECT_EQ(exec_got, ping);
}

TEST(UARTTest, ResolveUSBTTYMatchesVIDPIDAndOptionalSerial)
{
    mar::test::ScopedTempDir tmp(mar::test::uniqueTestName("hal_sysfs_tty"));
    const auto base = std::filesystem::absolute(tmp.path());
    const auto sys_tty = base / "class" / "tty";
    const auto usb_bus = base / "devices" / "usb1";

    const auto dev_acm1 = usb_bus / "1-1";
    const auto iface_acm1 = dev_acm1 / "1-1:1.0";
    writeFileText(dev_acm1 / "idVendor", "0483\n");
    writeFileText(dev_acm1 / "idProduct", "5740\n");
    writeFileText(dev_acm1 / "serial", "BOARD-B\n");
    std::filesystem::create_directories(iface_acm1);
    std::filesystem::create_directories(sys_tty / "ttyACM1");
    std::filesystem::create_symlink(iface_acm1, sys_tty / "ttyACM1" / "device");

    const auto dev_acm0 = usb_bus / "1-2";
    const auto iface_acm0 = dev_acm0 / "1-2:1.0";
    writeFileText(dev_acm0 / "idVendor", "0x0483\n");
    writeFileText(dev_acm0 / "idProduct", "0x5740\n");
    writeFileText(dev_acm0 / "serial", "BOARD-A\n");
    std::filesystem::create_directories(iface_acm0);
    std::filesystem::create_directories(sys_tty / "ttyACM0");
    std::filesystem::create_symlink(iface_acm0, sys_tty / "ttyACM0" / "device");

    const auto dev_usb0 = usb_bus / "1-3";
    const auto iface_usb0 = dev_usb0 / "1-3:1.0" / "ttyUSB0_iface";
    writeFileText(dev_usb0 / "idVendor", "1a86\n");
    writeFileText(dev_usb0 / "idProduct", "55d3\n");
    std::filesystem::create_directories(iface_usb0);
    std::filesystem::create_directories(sys_tty / "ttyUSB0");
    std::filesystem::create_symlink(iface_usb0, sys_tty / "ttyUSB0" / "device");

    std::filesystem::create_directories(sys_tty / "ttyS0");
    std::filesystem::create_directories(sys_tty / "ttyUSB9");
    std::filesystem::create_symlink(usb_bus / "missing_target", sys_tty / "ttyUSB9" / "device");

    const auto dev_bad = usb_bus / "1-4";
    writeFileText(dev_bad / "idVendor", "0x\n");
    writeFileText(dev_bad / "idProduct", "zzzz\n");
    std::filesystem::create_directories(sys_tty / "ttyUSB8");
    std::filesystem::create_symlink(dev_bad, sys_tty / "ttyUSB8" / "device");

    const std::string root = sys_tty.string();

    const auto first_acm = resolveUSBTTY(0x0483U, 0x5740U, {}, root);
    ASSERT_TRUE(first_acm.has_value());
    EXPECT_EQ(*first_acm, "/dev/ttyACM0");

    const auto second_acm = resolveUSBTTY(0x0483U, 0x5740U, "BOARD-B", root);
    ASSERT_TRUE(second_acm.has_value());
    EXPECT_EQ(*second_acm, "/dev/ttyACM1");

    EXPECT_FALSE(resolveUSBTTY(0x0483U, 0x5740U, "BOARD-UNKNOWN", root).has_value());

    const auto ch343 = resolveUSBTTY(0x1A86U, 0x55D3U, {}, root);
    ASSERT_TRUE(ch343.has_value());
    EXPECT_EQ(*ch343, "/dev/ttyUSB0");

    EXPECT_FALSE(resolveUSBTTY(0x1A86U, 0x55D3U, "NEED-SERIAL", root).has_value());
    EXPECT_FALSE(resolveUSBTTY(0xDEADU, 0xBEEFU, {}, root).has_value());
    EXPECT_FALSE(
        resolveUSBTTY(0x0483U, 0x5740U, {}, (tmp.path() / "missing").string()).has_value()
    );
}

TEST(PWMTest, OptionValidationAndClosedHandleErrors)
{
    PWMOption opt {};
    EXPECT_NO_THROW(opt.validate());

    opt.polarity = static_cast<PWMPolarity>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.polarity = PWMPolarity::Normal;

    opt.period = Duration::zero();
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.period = Duration::fromMilliseconds(-1);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.period = Duration::fromMilliseconds(20);

    opt.duty_cycle = Duration::fromNanoseconds(-1);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.duty_cycle = Duration::fromMilliseconds(21);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.duty_cycle = Duration::fromMilliseconds(5);

    opt.sysfs_root.clear();
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.sysfs_root = std::string(200U, 'x');
    EXPECT_THROW(opt.validate(), std::invalid_argument);

    PWM pwm;
    EXPECT_FALSE(pwm.isOpen());
    EXPECT_EQ(pwm.getChip(), 0U);
    EXPECT_EQ(pwm.getChannel(), 0U);

    int err = 0;
    EXPECT_FALSE(pwm.tryOpen(0U, 0U, opt, &err));
    EXPECT_EQ(err, EINVAL);

    EXPECT_FALSE(pwm.setPeriod(Duration::fromMilliseconds(10), &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.setDutyCycle(Duration::fromMilliseconds(1), &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.setDutyRatio(0.5, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.setPeriodAndDuty(
        Duration::fromMilliseconds(10),
        Duration::fromMilliseconds(2),
        &err
    ));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.setEnabled(true, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.setPolarity(PWMPolarity::Normal, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.getPeriod(&err).has_value());
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.getDutyCycle(&err).has_value());
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.isEnabled(&err).has_value());
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(pwm.getPolarity(&err).has_value());
    EXPECT_EQ(err, EBADF);
}

TEST(PWMTest, HotPathUpdatesSafeOrderingAndClosePolicies)
{
    mar::test::ScopedTempDir tmp(mar::test::uniqueTestName("hal_sysfs_pwm"));
    const auto pwm_dir = tmp.path() / "pwmchip0" / "pwm0";
    writeFileText(pwm_dir / "period", "0\n");
    writeFileText(pwm_dir / "duty_cycle", "0\n");
    writeFileText(pwm_dir / "enable", "0\n");
    writeFileText(pwm_dir / "polarity", "normal\n");

    PWMOption opt {};
    opt.period = Duration::fromMilliseconds(20);
    opt.duty_cycle = Duration::fromMicroseconds(1'500);
    opt.polarity = PWMPolarity::Inversed;
    opt.enabled = true;
    opt.disable_on_close = true;
    opt.sysfs_root = tmp.path().string();

    {
        PWM pwm(0U, 0U, opt);
        ASSERT_TRUE(pwm.isOpen());
        EXPECT_EQ(pwm.getChip(), 0U);
        EXPECT_EQ(pwm.getChannel(), 0U);

        int err = -1;
        EXPECT_EQ(pwm.getPeriod(&err), Duration::fromMilliseconds(20));
        EXPECT_EQ(err, 0);
        EXPECT_EQ(pwm.getDutyCycle(&err), Duration::fromMicroseconds(1'500));
        EXPECT_EQ(err, 0);
        EXPECT_EQ(pwm.isEnabled(&err), true);
        EXPECT_EQ(err, 0);
        EXPECT_EQ(pwm.getPolarity(&err), PWMPolarity::Inversed);
        EXPECT_EQ(err, 0);

        EXPECT_TRUE(pwm.setDutyRatio(0.25, &err));
        EXPECT_EQ(err, 0);
        EXPECT_EQ(pwm.getDutyCycle(), Duration::fromMilliseconds(5));

        EXPECT_TRUE(pwm.setDutyRatio(0.0));
        EXPECT_EQ(pwm.getDutyCycle(), Duration::zero());

        EXPECT_TRUE(pwm.setDutyRatio(1.0));
        EXPECT_EQ(pwm.getDutyCycle(), Duration::fromMilliseconds(20));

        EXPECT_FALSE(pwm.setDutyRatio(-0.01, &err));
        EXPECT_EQ(err, EINVAL);
        EXPECT_FALSE(pwm.setDutyRatio(1.01, &err));
        EXPECT_EQ(err, EINVAL);
        EXPECT_FALSE(pwm.setDutyRatio(std::numeric_limits<double>::quiet_NaN(), &err));
        EXPECT_EQ(err, EINVAL);

        EXPECT_FALSE(pwm.setPeriod(Duration::fromMilliseconds(10), &err));
        EXPECT_EQ(err, EINVAL);
        EXPECT_FALSE(pwm.setPeriod(Duration::zero(), &err));
        EXPECT_EQ(err, EINVAL);

        EXPECT_FALSE(pwm.setDutyCycle(Duration::fromMilliseconds(25), &err));
        EXPECT_EQ(err, EINVAL);
        EXPECT_FALSE(pwm.setDutyCycle(Duration::fromNanoseconds(-1), &err));
        EXPECT_EQ(err, EINVAL);

        EXPECT_TRUE(pwm.setPeriodAndDuty(
            Duration::fromMilliseconds(2),
            Duration::fromMilliseconds(1),
            &err
        ));
        EXPECT_EQ(err, 0);
        EXPECT_EQ(pwm.getPeriod(), Duration::fromMilliseconds(2));
        EXPECT_EQ(pwm.getDutyCycle(), Duration::fromMilliseconds(1));

        EXPECT_TRUE(pwm.setPeriodAndDuty(
            Duration::fromMilliseconds(10),
            Duration::fromMilliseconds(8),
            &err
        ));
        EXPECT_EQ(err, 0);
        EXPECT_EQ(pwm.getPeriod(), Duration::fromMilliseconds(10));
        EXPECT_EQ(pwm.getDutyCycle(), Duration::fromMilliseconds(8));

        EXPECT_FALSE(pwm.setPeriodAndDuty(
            Duration::fromMilliseconds(5),
            Duration::fromMilliseconds(6),
            &err
        ));
        EXPECT_EQ(err, EINVAL);

        EXPECT_TRUE(pwm.setDutyCycle(Duration::fromMilliseconds(2), &err));
        EXPECT_TRUE(pwm.setPeriod(Duration::fromMilliseconds(4), &err));
        EXPECT_EQ(pwm.getPeriod(), Duration::fromMilliseconds(4));

        EXPECT_TRUE(pwm.setPolarity(PWMPolarity::Normal, &err));
        EXPECT_EQ(pwm.getPolarity(), PWMPolarity::Normal);
        EXPECT_FALSE(pwm.setPolarity(static_cast<PWMPolarity>(99U), &err));
        EXPECT_EQ(err, EINVAL);

        EXPECT_TRUE(pwm.setEnabled(false, &err));
        EXPECT_EQ(pwm.isEnabled(), false);
        EXPECT_TRUE(pwm.setEnabled(true, &err));
        EXPECT_EQ(pwm.isEnabled(), true);

        PWM moved(std::move(pwm));
        EXPECT_FALSE(pwm.isOpen());
        EXPECT_TRUE(moved.isOpen());
        EXPECT_EQ(moved.isEnabled(), true);

        PWM assigned;
        assigned = std::move(moved);
        EXPECT_FALSE(moved.isOpen());
        EXPECT_TRUE(assigned.isOpen());
    }

    EXPECT_TRUE(mar::test::readFileText(pwm_dir / "duty_cycle").starts_with("0\n"));
    EXPECT_TRUE(mar::test::readFileText(pwm_dir / "enable").starts_with("0\n"));

    opt.disable_on_close = false;
    opt.polarity = PWMPolarity::Normal;
    opt.duty_cycle = Duration::fromMilliseconds(4);
    opt.enabled = true;
    {
        PWM keep_on(0U, 0U, opt);
        ASSERT_TRUE(keep_on.isOpen());
    }
    EXPECT_TRUE(mar::test::readFileText(pwm_dir / "duty_cycle").starts_with("4000000\n"));
    EXPECT_TRUE(mar::test::readFileText(pwm_dir / "enable").starts_with("1\n"));
}

TEST(PWMTest, MissingPolarityCorruptReadsAndExportUnexportFlow)
{
    mar::test::ScopedTempDir tmp(mar::test::uniqueTestName("hal_sysfs_pwm_edge"));

    const auto no_pol_dir = tmp.path() / "pwmchip0" / "pwm0";
    writeFileText(no_pol_dir / "period", "0\n");
    writeFileText(no_pol_dir / "duty_cycle", "0\n");
    writeFileText(no_pol_dir / "enable", "0\n");

    PWMOption opt {};
    opt.sysfs_root = tmp.path().string();
    opt.polarity = PWMPolarity::Inversed;
    int err = 0;
    PWM pwm;
    EXPECT_FALSE(pwm.tryOpen(0U, 0U, opt, &err));
    EXPECT_EQ(err, ENOTSUP);

    opt.polarity = PWMPolarity::Normal;
    ASSERT_TRUE(pwm.tryOpen(0U, 0U, opt, &err));
    EXPECT_EQ(err, 0);
    EXPECT_FALSE(pwm.getPolarity(&err).has_value());
    EXPECT_EQ(err, ENOTSUP);
    EXPECT_FALSE(pwm.setPolarity(PWMPolarity::Inversed, &err));
    EXPECT_EQ(err, ENOTSUP);
    pwm.close();

    writeFileText(no_pol_dir / "polarity", "normal\n");
    ASSERT_TRUE(pwm.tryOpen(0U, 0U, opt, &err));
    writeFileText(no_pol_dir / "period", "not_a_number\n");
    EXPECT_FALSE(pwm.getPeriod(&err).has_value());
    EXPECT_EQ(err, EIO);
    writeFileText(no_pol_dir / "polarity", "weird\n");
    EXPECT_FALSE(pwm.getPolarity(&err).has_value());
    EXPECT_EQ(err, EIO);
    writeFileText(no_pol_dir / "duty_cycle", "");
    EXPECT_FALSE(pwm.getDutyCycle(&err).has_value());
    EXPECT_EQ(err, EIO);
    pwm.close();

    const auto partial_dir = tmp.path() / "pwmchip0" / "pwm1";
    writeFileText(partial_dir / "period", "0\n");
    EXPECT_FALSE(pwm.tryOpen(0U, 1U, opt, &err));
    EXPECT_EQ(err, ENOENT);
    writeFileText(partial_dir / "duty_cycle", "0\n");
    EXPECT_FALSE(pwm.tryOpen(0U, 1U, opt, &err));
    EXPECT_EQ(err, ENOENT);

    EXPECT_THROW(pwm.open(9U, 0U, opt), std::system_error);

    const auto chip1 = tmp.path() / "pwmchip1";
    const auto exp_file = chip1 / "export";
    const auto unexp_file = chip1 / "unexport";
    writeFileText(exp_file, "");
    writeFileText(unexp_file, "");

    Thread udev_responder([&]() {
        const MonotonicTimePoint deadline =
            MonotonicTimePoint::now() + Duration::fromMilliseconds(300);
        while (MonotonicTimePoint::now() < deadline)
        {
            if (mar::test::readFileText(exp_file) == "2\n")
            {
                const auto ch2 = chip1 / "pwm2";
                writeFileText(ch2 / "period", "0\n");
                writeFileText(ch2 / "duty_cycle", "0\n");
                writeFileText(ch2 / "enable", "0\n");
                return;
            }
            mar::osal::sleepFor(Duration::fromMilliseconds(1));
        }
    });

    PWMOption exp_opt {};
    exp_opt.sysfs_root = tmp.path().string();
    exp_opt.unexport_on_close = true;
    exp_opt.disable_on_close = true;

    ASSERT_TRUE(pwm.tryOpen(1U, 2U, exp_opt, &err));
    udev_responder.join();
    EXPECT_EQ(err, 0);
    EXPECT_EQ(pwm.getChip(), 1U);
    EXPECT_EQ(pwm.getChannel(), 2U);

    pwm.close();
    EXPECT_EQ(mar::test::readFileText(unexp_file), "2\n");

    writeFileText(exp_file, "");
    writeFileText(unexp_file, "");
    EXPECT_FALSE(pwm.tryOpen(1U, 3U, exp_opt, &err));
    EXPECT_EQ(err, ENOENT);
    EXPECT_EQ(mar::test::readFileText(unexp_file), "3\n");

    const auto prev_active = tmp.path() / "pwmchip0" / "pwm4";
    writeFileText(prev_active / "period", "20000000\n");
    writeFileText(prev_active / "duty_cycle", "15000000\n");
    writeFileText(prev_active / "enable", "1\n");
    writeFileText(prev_active / "polarity", "normal\n");

    PWMOption shrink_opt {};
    shrink_opt.sysfs_root = tmp.path().string();
    shrink_opt.period = Duration::fromMilliseconds(2);
    shrink_opt.duty_cycle = Duration::fromMilliseconds(1);
    shrink_opt.polarity = PWMPolarity::Inversed;
    shrink_opt.enabled = false;
    shrink_opt.disable_on_close = false;
    ASSERT_TRUE(pwm.tryOpen(0U, 4U, shrink_opt, &err));
    EXPECT_EQ(err, 0);
    EXPECT_EQ(pwm.getPeriod(), Duration::fromMilliseconds(2));
    EXPECT_EQ(pwm.getDutyCycle(), Duration::fromMilliseconds(1));
    EXPECT_EQ(pwm.isEnabled(), false);
    EXPECT_EQ(pwm.getPolarity(), PWMPolarity::Inversed);
    pwm.close();
}

TEST(GPIOTest, OptionValidationRejectsInvalidAndConflictingCombinations)
{
    GPIOOption opt {};
    EXPECT_NO_THROW(opt.validate());

    opt.direction = static_cast<GPIODirection>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.direction = GPIODirection::Input;

    opt.edge = static_cast<GPIOEdge>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.edge = GPIOEdge::Rising;

    opt.bias = static_cast<GPIOBias>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.bias = GPIOBias::PullUp;

    opt.drive = static_cast<GPIODrive>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);

    opt.drive = GPIODrive::OpenDrain;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.drive = GPIODrive::OpenSource;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.drive = GPIODrive::PushPull;

    opt.consumer.clear();
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.consumer = std::string(GPIO::kMaxConsumerLength + 1U, 'c');
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.consumer = std::string(GPIO::kMaxConsumerLength, 'c');
    EXPECT_NO_THROW(opt.validate());

    opt.debounce_period = Duration::fromMicroseconds(-1);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.debounce_period = Duration::fromSeconds(5'000'000LL);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.debounce_period = Duration::fromMilliseconds(5);
    EXPECT_NO_THROW(opt.validate());

    opt.direction = GPIODirection::Output;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.edge = GPIOEdge::None;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.debounce_period = Duration::zero();
    opt.drive = GPIODrive::OpenDrain;
    EXPECT_NO_THROW(opt.validate());
}

TEST(GPIOTest, V2ConfigAndEventEncodingMatchesKernelABI)
{
    using namespace mar::hal::details;

    EXPECT_EQ(lineBitMask(0U), 0ULL);
    EXPECT_EQ(lineBitMask(1U), 1ULL);
    EXPECT_EQ(lineBitMask(4U), 0xFULL);
    EXPECT_EQ(lineBitMask(64U), ~0ULL);

    GPIOOption out_opt {};
    out_opt.direction = GPIODirection::Output;
    out_opt.active_low = true;
    out_opt.bias = GPIOBias::PullDown;
    out_opt.drive = GPIODrive::OpenSource;
    out_opt.initial_values = 0b11111ULL;

    const struct gpio_v2_line_config out_cfg = buildGPIOV2Config(out_opt, 3U);
    EXPECT_NE(out_cfg.flags & GPIO_V2_LINE_FLAG_OUTPUT, 0ULL);
    EXPECT_NE(out_cfg.flags & GPIO_V2_LINE_FLAG_ACTIVE_LOW, 0ULL);
    EXPECT_NE(out_cfg.flags & GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN, 0ULL);
    EXPECT_NE(out_cfg.flags & GPIO_V2_LINE_FLAG_OPEN_SOURCE, 0ULL);
    ASSERT_EQ(out_cfg.num_attrs, 1U);
    EXPECT_EQ(out_cfg.attrs[0].attr.id, GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES);
    EXPECT_EQ(out_cfg.attrs[0].mask, 0b111ULL);
    EXPECT_EQ(out_cfg.attrs[0].attr.values, 0b111ULL);

    GPIOOption in_opt {};
    in_opt.direction = GPIODirection::Input;
    in_opt.edge = GPIOEdge::Both;
    in_opt.bias = GPIOBias::PullUp;
    in_opt.debounce_period = Duration::fromMicroseconds(250);

    const struct gpio_v2_line_config in_cfg = buildGPIOV2Config(in_opt, 2U);
    EXPECT_NE(in_cfg.flags & GPIO_V2_LINE_FLAG_INPUT, 0ULL);
    EXPECT_NE(in_cfg.flags & GPIO_V2_LINE_FLAG_EDGE_RISING, 0ULL);
    EXPECT_NE(in_cfg.flags & GPIO_V2_LINE_FLAG_EDGE_FALLING, 0ULL);
    EXPECT_NE(in_cfg.flags & GPIO_V2_LINE_FLAG_BIAS_PULL_UP, 0ULL);
    ASSERT_EQ(in_cfg.num_attrs, 1U);
    EXPECT_EQ(in_cfg.attrs[0].attr.id, GPIO_V2_LINE_ATTR_ID_DEBOUNCE);
    EXPECT_EQ(in_cfg.attrs[0].attr.debounce_period_us, 250U);
    EXPECT_EQ(in_cfg.attrs[0].mask, 0b11ULL);

    GPIOOption sub_us_opt {};
    sub_us_opt.bias = GPIOBias::Disabled;
    sub_us_opt.debounce_period = Duration::fromNanoseconds(500);
    const struct gpio_v2_line_config sub_us_cfg = buildGPIOV2Config(sub_us_opt, 1U);
    EXPECT_NE(sub_us_cfg.flags & GPIO_V2_LINE_FLAG_BIAS_DISABLED, 0ULL);
    ASSERT_EQ(sub_us_cfg.num_attrs, 1U);
    EXPECT_EQ(sub_us_cfg.attrs[0].attr.debounce_period_us, 1U);

    GPIOOption od_opt {};
    od_opt.direction = GPIODirection::Output;
    od_opt.drive = GPIODrive::OpenDrain;
    const struct gpio_v2_line_config od_cfg = buildGPIOV2Config(od_opt, 1U);
    EXPECT_NE(od_cfg.flags & GPIO_V2_LINE_FLAG_OPEN_DRAIN, 0ULL);

    struct gpio_v2_line_event raw_rise {};
    raw_rise.timestamp_ns = 123'456'789ULL;
    raw_rise.id = GPIO_V2_LINE_EVENT_RISING_EDGE;
    raw_rise.offset = 17U;
    raw_rise.seqno = 5U;
    raw_rise.line_seqno = 2U;
    const GPIOEvent rise = decodeGPIOV2Event(raw_rise);
    EXPECT_EQ(rise.timestamp.nanoseconds(), 123'456'789LL);
    EXPECT_EQ(rise.type, GPIOEventType::RisingEdge);
    EXPECT_EQ(rise.offset, 17U);
    EXPECT_EQ(rise.seqno, 5U);
    EXPECT_EQ(rise.line_seqno, 2U);

    struct gpio_v2_line_event raw_fall = raw_rise;
    raw_fall.id = GPIO_V2_LINE_EVENT_FALLING_EDGE;
    const GPIOEvent fall = decodeGPIOV2Event(raw_fall);
    EXPECT_EQ(fall.type, GPIOEventType::FallingEdge);
}

TEST(GPIOTest, ClosedHandleOpenErrorsAndChipMetadataErrors)
{
    GPIO gpio;
    EXPECT_FALSE(gpio.isOpen());
    EXPECT_EQ(gpio.getFD(), -1);
    EXPECT_EQ(gpio.getLineCount(), 0U);

    int err = 0;
    std::uint64_t bits = 0ULL;
    EXPECT_FALSE(gpio.getValues(bits, 1ULL, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(gpio.setValues(1ULL, 1ULL, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(gpio.getValue(0U, &err).has_value());
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(gpio.setValue(true, 0U, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(gpio.readEvent(&err).has_value());
    EXPECT_EQ(err, EBADF);
    std::array<GPIOEvent, 4U> evts {};
    EXPECT_EQ(gpio.readEvents(evts, &err), 0U);
    EXPECT_EQ(err, EBADF);
    EXPECT_THROW(gpio.setConfig(GPIOOption {}), std::logic_error);

    GPIO moved(std::move(gpio));
    GPIO assigned;
    assigned = std::move(moved);
    EXPECT_FALSE(assigned.isOpen());

    EXPECT_THROW(gpio.open("", 0U), std::invalid_argument);
    const std::vector<std::uint32_t> empty_offsets {};
    EXPECT_THROW(gpio.open("/dev/gpiochip0", empty_offsets), std::invalid_argument);
    const std::vector<std::uint32_t> too_many(GPIO::kMaxLines + 1U, 0U);
    EXPECT_THROW(gpio.open("/dev/gpiochip0", too_many), std::invalid_argument);
    EXPECT_THROW(gpio.open("/dev/nonexistent_gpiochip_mar_0", 0U), std::system_error);

    EXPECT_FALSE(gpio.tryOpen("", 0U, GPIOOption {}, &err));
    EXPECT_EQ(err, EINVAL);
    const std::string overlong(300U, 'g');
    EXPECT_FALSE(gpio.tryOpen(overlong, 0U, GPIOOption {}, &err));
    EXPECT_EQ(err, ENAMETOOLONG);
    EXPECT_FALSE(gpio.tryOpen("/dev/nonexistent_gpiochip_mar_0", 0U, GPIOOption {}, &err));
    EXPECT_EQ(err, ENOENT);
    EXPECT_FALSE(gpio.tryOpen("/dev/null", 0U, GPIOOption {}, &err));
    EXPECT_NE(err, 0);

    EXPECT_THROW((void)queryGPIOChipInfo(""), std::invalid_argument);
    EXPECT_THROW((void)queryGPIOChipInfo("/dev/nonexistent_gpiochip_mar_0"), std::system_error);
    EXPECT_THROW((void)queryGPIOChipInfo("/dev/null"), std::system_error);

    EXPECT_THROW((void)queryGPIOLineInfo("", 0U), std::invalid_argument);
    EXPECT_THROW((void)queryGPIOLineInfo("/dev/nonexistent_gpiochip_mar_0", 0U), std::system_error);
    EXPECT_THROW((void)queryGPIOLineInfo("/dev/null", 0U), std::system_error);

    EXPECT_THROW((void)findGPIOLineByName("", "LED0"), std::invalid_argument);
    EXPECT_THROW((void)findGPIOLineByName("/dev/gpiochip0", ""), std::invalid_argument);
    EXPECT_THROW(
        (void)findGPIOLineByName("/dev/nonexistent_gpiochip_mar_0", "LED0"),
        std::system_error
    );
    EXPECT_THROW((void)findGPIOLineByName("/dev/null", "LED0"), std::system_error);
}

TEST(SPITest, OptionValidationAndIoctlEncoding)
{
    SPIOption opt {};
    EXPECT_NO_THROW(opt.validate());

    opt.mode = static_cast<SPIMode>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.mode = SPIMode::Mode3;

    opt.bit_order = static_cast<SPIBitOrder>(99U);
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.bit_order = SPIBitOrder::LSBFirst;

    opt.max_speed_hz = 0U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.max_speed_hz = 10'000'000U;

    opt.bits_per_word = 0U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.bits_per_word = 33U;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.bits_per_word = 16U;

    opt.cs_high = true;
    opt.no_cs = true;
    EXPECT_THROW(opt.validate(), std::invalid_argument);
    opt.no_cs = false;
    EXPECT_NO_THROW(opt.validate());

    using namespace mar::hal::details;
    EXPECT_EQ(spiMessageIoctl(1U), static_cast<unsigned long>(SPI_IOC_MESSAGE(1)));
    EXPECT_EQ(spiMessageIoctl(2U), static_cast<unsigned long>(SPI_IOC_MESSAGE(2)));
    EXPECT_EQ(spiMessageIoctl(4U), static_cast<unsigned long>(SPI_IOC_MESSAGE(4)));
    EXPECT_EQ(spiMessageIoctl(16U), static_cast<unsigned long>(SPI_IOC_MESSAGE(16)));

    opt.three_wire = true;
    opt.loopback = true;
    const std::uint32_t m3 = encodeSPIMode32(opt);
    EXPECT_EQ(m3 & SPI_MODE_3, static_cast<std::uint32_t>(SPI_MODE_3));
    EXPECT_NE(m3 & SPI_LSB_FIRST, 0U);
    EXPECT_NE(m3 & SPI_CS_HIGH, 0U);
    EXPECT_NE(m3 & SPI_3WIRE, 0U);
    EXPECT_NE(m3 & SPI_LOOP, 0U);

    SPIOption m1_opt {};
    m1_opt.mode = SPIMode::Mode1;
    m1_opt.no_cs = true;
    EXPECT_EQ(encodeSPIMode32(m1_opt) & SPI_MODE_3, static_cast<std::uint32_t>(SPI_MODE_1));
    EXPECT_NE(encodeSPIMode32(m1_opt) & SPI_NO_CS, 0U);

    SPIOption m2_opt {};
    m2_opt.mode = SPIMode::Mode2;
    EXPECT_EQ(encodeSPIMode32(m2_opt) & SPI_MODE_3, static_cast<std::uint32_t>(SPI_MODE_2));

    std::array<std::byte, 4U> tx {};
    std::array<std::byte, 4U> rx {};
    std::array<std::byte, 2U> short_rx {};
    struct spi_ioc_transfer raw {};

    EXPECT_FALSE(encodeSPITransfer(SPITransfer {}, raw));
    EXPECT_FALSE(encodeSPITransfer(SPITransfer { tx, short_rx }, raw));
    EXPECT_FALSE(encodeSPITransfer(SPITransfer { tx, rx, 0U, 0U, 33U }, raw));

    ASSERT_TRUE(encodeSPITransfer(
        SPITransfer { tx, rx, 8'000'000U, 15U, 8U, true, 2U },
        raw
    ));
    EXPECT_EQ(raw.tx_buf, static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(tx.data())));
    EXPECT_EQ(raw.rx_buf, static_cast<std::uint64_t>(reinterpret_cast<std::uintptr_t>(rx.data())));
    EXPECT_EQ(raw.len, 4U);
    EXPECT_EQ(raw.speed_hz, 8'000'000U);
    EXPECT_EQ(raw.delay_usecs, 15U);
    EXPECT_EQ(raw.bits_per_word, 8U);
    EXPECT_EQ(raw.cs_change, 1U);
    EXPECT_EQ(raw.word_delay_usecs, 2U);

    ASSERT_TRUE(encodeSPITransfer(SPITransfer { tx, {} }, raw));
    EXPECT_NE(raw.tx_buf, 0ULL);
    EXPECT_EQ(raw.rx_buf, 0ULL);
    EXPECT_EQ(raw.len, 4U);

    ASSERT_TRUE(encodeSPITransfer(SPITransfer { {}, rx }, raw));
    EXPECT_EQ(raw.tx_buf, 0ULL);
    EXPECT_NE(raw.rx_buf, 0ULL);
    EXPECT_EQ(raw.len, 4U);
}

TEST(SPITest, ClosedHandleAndOpenFailurePaths)
{
    SPI spi;
    EXPECT_FALSE(spi.isOpen());
    EXPECT_EQ(spi.getFD(), -1);

    EXPECT_THROW(spi.setOption(SPIOption {}), std::logic_error);
    EXPECT_THROW((void)spi.getOption(), std::logic_error);
    EXPECT_THROW(spi.setMaxSpeedHz(1'000'000U), std::logic_error);

    std::array<std::byte, 4U> tx {};
    std::array<std::byte, 4U> rx {};
    int err = 0;
    EXPECT_FALSE(spi.transfer(tx, rx, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(spi.write(tx, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(spi.read(rx, &err));
    EXPECT_EQ(err, EBADF);
    EXPECT_FALSE(spi.writeThenRead(tx, rx, &err));
    EXPECT_EQ(err, EBADF);
    const std::array<SPITransfer, 1U> batch { SPITransfer { tx, rx } };
    EXPECT_FALSE(spi.transferBatch(batch, &err));
    EXPECT_EQ(err, EBADF);

    SPI moved(std::move(spi));
    SPI assigned;
    assigned = std::move(moved);
    EXPECT_FALSE(assigned.isOpen());

    EXPECT_THROW(spi.open("", SPIOption {}), std::invalid_argument);
    EXPECT_THROW(spi.open("/dev/nonexistent_spidev_mar_0.0", SPIOption {}), std::system_error);

    EXPECT_FALSE(spi.tryOpen("", SPIOption {}, &err));
    EXPECT_EQ(err, EINVAL);

    SPIOption bad_opt {};
    bad_opt.max_speed_hz = 0U;
    EXPECT_FALSE(spi.tryOpen("/dev/null", bad_opt, &err));
    EXPECT_EQ(err, EINVAL);

    const std::string overlong(300U, 's');
    EXPECT_FALSE(spi.tryOpen(overlong, SPIOption {}, &err));
    EXPECT_EQ(err, ENAMETOOLONG);

    EXPECT_FALSE(spi.tryOpen("/dev/nonexistent_spidev_mar_0.0", SPIOption {}, &err));
    EXPECT_EQ(err, ENOENT);

    EXPECT_FALSE(spi.tryOpen("/dev/null", SPIOption {}, &err));
    EXPECT_NE(err, 0);
}

TEST(UARTTest, SetTermios2BaudClearsDirtyCIBaudBits)
{
    mar::hal::details::kernel_termios2_t tio {};
    tio.c_cflag = mar::hal::details::kTermiosCIBaudMask | 0x0000000DU;
    tio.c_ispeed = 9600U;
    tio.c_ospeed = 9600U;

    mar::hal::details::setTermios2Baud(tio, 921600U);
    EXPECT_EQ(tio.c_cflag & mar::hal::details::kTermiosCIBaudMask, 0U);
    EXPECT_EQ(
        tio.c_cflag & mar::hal::details::kTermiosCBaudMask,
        mar::hal::details::kTermiosBotherFlag
    );
    EXPECT_EQ(tio.c_ispeed, 921600U);
    EXPECT_EQ(tio.c_ospeed, 921600U);
}

} // namespace
