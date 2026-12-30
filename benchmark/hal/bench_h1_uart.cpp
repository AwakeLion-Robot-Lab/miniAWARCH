#include "hal_common.hpp"

#include "miniawarch/hal/uart.hpp"
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/time.hpp"

extern "C" {
#include "serial.h"
}

#define ASIO_STANDALONE 1
#include <asio.hpp>

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <iostream>
#include <poll.h>
#include <pty.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <time.h>
#include <unistd.h>
#include <vector>

HAL_BENCH_DEFINE_ALLOC_WRAPPERS()

namespace {

using bench::hal::AllocScope;
using bench::hal::AllocSnap;
using bench::hal::HalCsvRow;
using bench::hal::InterleavedAccum;
using bench::hal::accumulateTimedRound;
using bench::hal::countOpenFDs;
using bench::hal::doNotOptimize;
using bench::hal::printHalCsvRow;
using bench::hal::runAlternatingRounds;

constexpr std::uint32_t kCommonBaud = 115'200U;

struct PtyPair {
    int master_fd { -1 };
    std::string slave_path;

    PtyPair()
    {
        int slave_fd = -1;
        char name_buf[256] {};
        if (::openpty(&master_fd, &slave_fd, name_buf, nullptr, nullptr) != 0)
        {
            throw std::runtime_error(std::string("openpty failed: ") + std::strerror(errno));
        }
        slave_path = name_buf;

        struct termios tio {};
        if (::tcgetattr(master_fd, &tio) == 0)
        {
            ::cfmakeraw(&tio);
            (void)::tcsetattr(master_fd, TCSANOW, &tio);
        }
        const int fl = ::fcntl(master_fd, F_GETFL, 0);
        if (fl >= 0)
        {
            (void)::fcntl(master_fd, F_SETFL, fl | O_NONBLOCK | O_CLOEXEC);
        }
        (void)::close(slave_fd);
    }

    ~PtyPair() noexcept
    {
        if (master_fd >= 0)
        {
            (void)::close(master_fd);
        }
    }

    PtyPair(const PtyPair&) = delete;
    PtyPair& operator=(const PtyPair&) = delete;
};

void writeAllFd(int fd, const std::byte* data, std::size_t len)
{
    std::size_t sent = 0U;
    while (sent < len)
    {
        const ssize_t n = ::write(fd, data + sent, len - sent);
        if (n > 0)
        {
            sent += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR)
        {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            struct pollfd pfd { fd, POLLOUT, 0 };
            (void)::poll(&pfd, 1, 50);
            continue;
        }
        throw std::runtime_error(std::string("writeAllFd failed: ") + std::strerror(errno));
    }
}

void readAllFdPoll(int fd, std::byte* dst, std::size_t len)
{
    std::size_t got = 0U;
    while (got < len)
    {
        const ssize_t n = ::read(fd, dst + got, len - got);
        if (n > 0)
        {
            got += static_cast<std::size_t>(n);
            continue;
        }
        if (n < 0 && errno == EINTR)
        {
            continue;
        }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
        {
            struct pollfd pfd { fd, POLLIN, 0 };
            const int prc = ::ppoll(&pfd, 1, nullptr, nullptr);
            if (prc < 0 && errno != EINTR)
            {
                throw std::runtime_error(std::string("ppoll failed: ") + std::strerror(errno));
            }
            continue;
        }
        throw std::runtime_error(std::string("readAllFdPoll failed: ") + std::strerror(errno));
    }
}

int openRawTermios2(const std::string& path, std::uint32_t baud)
{
    const int fd = ::open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (fd < 0)
    {
        throw std::runtime_error("raw open(" + path + ") failed: " + std::strerror(errno));
    }
    mar::hal::details::kernel_termios2_t tio {};
    if (::ioctl(fd, mar::hal::details::kIoctlTCGETS2, &tio) != 0)
    {
        const int err = errno;
        ::close(fd);
        throw std::runtime_error("raw TCGETS2 failed: " + std::string(std::strerror(err)));
    }
    tio.c_iflag &= ~static_cast<std::uint32_t>(
        IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL | IXON | IXOFF | IXANY
    );
    tio.c_oflag &= ~static_cast<std::uint32_t>(OPOST);
    tio.c_lflag &= ~static_cast<std::uint32_t>(ECHO | ECHONL | ICANON | ISIG | IEXTEN);
    tio.c_cflag &= ~static_cast<std::uint32_t>(CSIZE | PARENB | PARODD | CSTOPB | CRTSCTS);
    tio.c_cflag |= static_cast<std::uint32_t>(CREAD | CLOCAL | CS8);
    mar::hal::details::setTermios2Baud(tio, baud);
    tio.c_cc[VMIN] = 1U;
    tio.c_cc[VTIME] = 0U;
    if (::ioctl(fd, mar::hal::details::kIoctlTCSETS2, &tio) != 0)
    {
        const int err = errno;
        ::close(fd);
        throw std::runtime_error("raw TCSETS2 failed: " + std::string(std::strerror(err)));
    }
    (void)::ioctl(fd, TCFLSH, TCIOFLUSH);
    return fd;
}

void setRawTermiosOnFd(int fd)
{
    struct termios tio {};
    if (::tcgetattr(fd, &tio) == 0)
    {
        ::cfmakeraw(&tio);
        tio.c_cflag |= (CREAD | CLOCAL);
        (void)::tcsetattr(fd, TCSANOW, &tio);
    }
}

void fillPattern(std::vector<std::byte>& buf, std::uint32_t seq) noexcept
{
    for (std::size_t i = 0U; i < buf.size(); ++i)
    {
        buf[i] = static_cast<std::byte>((seq + i) & 0xFFU);
    }
}

void runEchoLoop(int master_fd, std::atomic<bool>& stop, std::atomic<bool>& ready, int core)
{
    bench::pinToCore(core);
    std::array<std::byte, 4096U> buf {};
    ready.store(true, std::memory_order_release);

    while (!stop.load(std::memory_order_acquire))
    {
        struct pollfd pfd { master_fd, POLLIN, 0 };
        const int rc = ::poll(&pfd, 1, 2);
        if (rc <= 0)
        {
            continue;
        }
        if ((pfd.revents & POLLIN) != 0)
        {
            for (;;)
            {
                const ssize_t n = ::read(master_fd, buf.data(), buf.size());
                if (n > 0)
                {
                    writeAllFd(master_fd, buf.data(), static_cast<std::size_t>(n));
                    continue;
                }
                break;
            }
        }
    }
}

template<typename SendRecvFn>
HalCsvRow runRttSuite(
    const std::string& library,
    std::size_t payload_bytes,
    std::size_t warmup,
    std::size_t iters,
    int fd_delta,
    const std::string& note,
    SendRecvFn&& send_recv
)
{
    std::vector<std::byte> tx(payload_bytes);
    std::vector<std::byte> rx(payload_bytes);
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    for (std::size_t i = 0U; i < warmup; ++i)
    {
        fillPattern(tx, static_cast<std::uint32_t>(i));
        send_recv(tx, rx);
        if (std::memcmp(tx.data(), rx.data(), payload_bytes) != 0)
        {
            throw std::runtime_error(library + " warmup payload mismatch");
        }
    }

    std::uint64_t errors = 0U;
    const bench::RusageSnap ru_start = bench::readRusage();
    const std::uint64_t t_total_0 = bench::nowNs();
    AllocScope alloc_scope;
    for (std::size_t i = 0U; i < iters; ++i)
    {
        fillPattern(tx, static_cast<std::uint32_t>(i + warmup));
        const std::uint64_t t0 = bench::nowNs();
        send_recv(tx, rx);
        const std::uint64_t t1 = bench::nowNs();
        if (std::memcmp(tx.data(), rx.data(), payload_bytes) != 0)
        {
            ++errors;
        }
        samples.push_back(t1 - t0);
    }
    const AllocSnap alloc = alloc_scope.stop();
    const std::uint64_t t_total_1 = bench::nowNs();
    const bench::RusageSnap ru_end = bench::readRusage();

    HalCsvRow row {};
    row.scenario = "H1a_UART_RTT";
    row.peripheral = "UART";
    row.library = library;
    row.operation = "rtt_pty";
    row.param_size = payload_bytes;
    row.param_count = 1U;
    row.stats = bench::computeStats(samples, t_total_1 - t_total_0);
    row.alloc = alloc;
    row.fd_delta = fd_delta;
    row.ru = bench::diffRusage(ru_start, ru_end);
    row.errors = errors;
    row.note = note;
    return row;
}

void runH1aRtt(std::size_t warmup, std::size_t iters)
{
    const std::array<std::size_t, 4U> payloads { 16U, 64U, 256U, 1024U };

    // 1. raw_termios2
    {
        PtyPair pty;
        std::atomic<bool> stop { false };
        std::atomic<bool> ready { false };
        std::thread echo(runEchoLoop, pty.master_fd, std::ref(stop), std::ref(ready), 1);
        while (!ready.load(std::memory_order_acquire)) {}

        const int fd_before = countOpenFDs();
        const int fd = openRawTermios2(pty.slave_path, kCommonBaud);
        const int fd_delta = countOpenFDs() - fd_before;

        for (const std::size_t sz : payloads)
        {
            printHalCsvRow(runRttSuite(
                "raw_termios2",
                sz,
                warmup,
                iters,
                fd_delta,
                "pty_O_NONBLOCK_ppoll",
                [fd](const std::vector<std::byte>& tx, std::vector<std::byte>& rx) {
                    writeAllFd(fd, tx.data(), tx.size());
                    readAllFdPoll(fd, rx.data(), rx.size());
                }
            ));
        }
        ::close(fd);
        stop.store(true, std::memory_order_release);
        echo.join();
    }

    // 2. miniAWARCH_uart (mar::UART + mar::WaitSet)
    {
        PtyPair pty;
        std::atomic<bool> stop { false };
        std::atomic<bool> ready { false };
        std::thread echo(runEchoLoop, pty.master_fd, std::ref(stop), std::ref(ready), 1);
        while (!ready.load(std::memory_order_acquire)) {}

        const int fd_before = countOpenFDs();
        mar::UARTOption opt {};
        opt.baud_rate = kCommonBaud;
        mar::UART uart(pty.slave_path, opt);
        const int fd_delta = countOpenFDs() - fd_before;

        mar::WaitSet<4> wait_set;
        if (!wait_set.addFD(uart.getFD(), mar::EventMask::Readable, 1U))
        {
            throw std::runtime_error("WaitSet::addFD failed for UART");
        }

        for (const std::size_t sz : payloads)
        {
            printHalCsvRow(runRttSuite(
                "miniAWARCH_uart",
                sz,
                warmup,
                iters,
                fd_delta,
                "termios2_WaitSet_nonblock",
                [&uart, &wait_set](const std::vector<std::byte>& tx, std::vector<std::byte>& rx) {
                    std::size_t sent = 0U;
                    while (sent < tx.size())
                    {
                        const auto res = uart.writeSome(std::span<const std::byte>(tx).subspan(sent));
                        if (res.ok())
                        {
                            sent += res.bytes;
                        }
                        else if (res.status == mar::UARTStatus::WouldBlock)
                        {
                            struct pollfd pfd { uart.getFD(), POLLOUT, 0 };
                            (void)::poll(&pfd, 1, 50);
                        }
                        else
                        {
                            throw std::runtime_error("mar::UART writeSome failed");
                        }
                    }
                    std::size_t got = 0U;
                    while (got < rx.size())
                    {
                        const auto res = uart.readSome(std::span<std::byte>(rx).subspan(got));
                        if (res.ok())
                        {
                            got += res.bytes;
                        }
                        else if (res.status == mar::UARTStatus::WouldBlock)
                        {
                            const auto wr = wait_set.waitFor(mar::Duration::fromMilliseconds(500));
                            if (wr.status != mar::WaitStatus::Ready)
                            {
                                throw std::runtime_error("WaitSet waitFor timed out");
                            }
                        }
                        else
                        {
                            throw std::runtime_error("mar::UART readSome failed");
                        }
                    }
                }
            ));
        }
        stop.store(true, std::memory_order_release);
        echo.join();
    }

    // 3. c_periphery_serial (v2.5.2)
    {
        PtyPair pty;
        std::atomic<bool> stop { false };
        std::atomic<bool> ready { false };
        std::thread echo(runEchoLoop, pty.master_fd, std::ref(stop), std::ref(ready), 1);
        while (!ready.load(std::memory_order_acquire)) {}

        const int fd_before = countOpenFDs();
        serial_t* ser = serial_new();
        if (ser == nullptr || serial_open(ser, pty.slave_path.c_str(), kCommonBaud) < 0)
        {
            throw std::runtime_error("c-periphery serial_open failed");
        }
        const int fd_delta = countOpenFDs() - fd_before;

        for (const std::size_t sz : payloads)
        {
            printHalCsvRow(runRttSuite(
                "c_periphery_serial",
                sz,
                warmup,
                iters,
                fd_delta,
                "v2.5.2_select_per_read",
                [ser](const std::vector<std::byte>& tx, std::vector<std::byte>& rx) {
                    std::size_t sent = 0U;
                    while (sent < tx.size())
                    {
                        const int rc = serial_write(
                            ser,
                            reinterpret_cast<const std::uint8_t*>(tx.data() + sent),
                            tx.size() - sent
                        );
                        if (rc <= 0)
                        {
                            throw std::runtime_error("c-periphery serial_write failed");
                        }
                        sent += static_cast<std::size_t>(rc);
                    }
                    std::size_t got = 0U;
                    while (got < rx.size())
                    {
                        const int rc = serial_read(
                            ser,
                            reinterpret_cast<std::uint8_t*>(rx.data() + got),
                            rx.size() - got,
                            1000
                        );
                        if (rc <= 0)
                        {
                            throw std::runtime_error("c-periphery serial_read failed");
                        }
                        got += static_cast<std::size_t>(rc);
                    }
                }
            ));
        }
        serial_close(ser);
        serial_free(ser);
        stop.store(true, std::memory_order_release);
        echo.join();
    }

    // 4. asio_serial_sync (standalone Asio serial_port)
    {
        PtyPair pty;
        std::atomic<bool> stop { false };
        std::atomic<bool> ready { false };
        std::thread echo(runEchoLoop, pty.master_fd, std::ref(stop), std::ref(ready), 1);
        while (!ready.load(std::memory_order_acquire)) {}

        const int fd_before = countOpenFDs();
        asio::io_context ioc;
        asio::serial_port port(ioc, pty.slave_path);
        port.set_option(asio::serial_port_base::baud_rate(kCommonBaud));
        port.set_option(asio::serial_port_base::character_size(8));
        port.set_option(asio::serial_port_base::parity(asio::serial_port_base::parity::none));
        port.set_option(asio::serial_port_base::stop_bits(asio::serial_port_base::stop_bits::one));
        port.set_option(
            asio::serial_port_base::flow_control(asio::serial_port_base::flow_control::none)
        );
        setRawTermiosOnFd(port.native_handle());
        const int fd_delta = countOpenFDs() - fd_before;

        for (const std::size_t sz : payloads)
        {
            printHalCsvRow(runRttSuite(
                "asio_serial_sync",
                sz,
                warmup,
                iters,
                fd_delta,
                "asio_1.32_sync_read_write",
                [&port](const std::vector<std::byte>& tx, std::vector<std::byte>& rx) {
                    asio::error_code ec;
                    asio::write(port, asio::buffer(tx.data(), tx.size()), ec);
                    if (ec)
                    {
                        throw std::runtime_error("asio::write failed: " + ec.message());
                    }
                    asio::read(port, asio::buffer(rx.data(), rx.size()), ec);
                    if (ec)
                    {
                        throw std::runtime_error("asio::read failed: " + ec.message());
                    }
                }
            ));
        }
        port.close();
        stop.store(true, std::memory_order_release);
        echo.join();
    }
}

struct alignas(8) PacedFrame64 {
    std::uint64_t send_ns { 0U };
    std::uint64_t seq { 0U };
    std::uint8_t payload[48] {};
};
static_assert(sizeof(PacedFrame64) == 64U);

void runPacedProducer(
    int master_fd,
    std::size_t warmup,
    std::size_t count,
    std::atomic<bool>& receiver_ready,
    int core,
    bool use_fifo
)
{
    bench::pinToCore(core);
    if (use_fifo)
    {
        bench::hal::enableSchedFifoOrThrow(50);
    }
    while (!receiver_ready.load(std::memory_order_acquire))
    {
        bench::cpuPause();
    }

    constexpr std::uint64_t kPeriodNs = 1'000'000ULL; // 1 kHz
    struct timespec next {};
    ::clock_gettime(CLOCK_MONOTONIC, &next);

    auto advance = [&](std::uint64_t ns) {
        next.tv_nsec += static_cast<long>(ns);
        while (next.tv_nsec >= 1'000'000'000L)
        {
            next.tv_nsec -= 1'000'000'000L;
            ++next.tv_sec;
        }
    };

    const std::size_t total = warmup + count;
    for (std::size_t i = 0U; i < total; ++i)
    {
        advance(kPeriodNs);
        while (::clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, nullptr) == EINTR) {}
        PacedFrame64 frame {};
        frame.seq = i;
        frame.payload[0] = static_cast<std::uint8_t>(i & 0xFFU);
        frame.send_ns = bench::nowNs();
        writeAllFd(master_fd, reinterpret_cast<const std::byte*>(&frame), sizeof(frame));
    }
}

void runH1bPaced1kHz(std::size_t warmup, std::size_t count, bool use_fifo)
{
    const std::string sched_suffix = use_fifo ? "_fifo" : "";

    // 1. raw_termios2
    {
        PtyPair pty;
        const int fd_before = countOpenFDs();
        const int fd = openRawTermios2(pty.slave_path, kCommonBaud);
        const int fd_delta = countOpenFDs() - fd_before;

        std::atomic<bool> ready { false };
        std::thread prod(
            runPacedProducer,
            pty.master_fd,
            warmup,
            count,
            std::ref(ready),
            1,
            use_fifo
        );

        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, count);
        PacedFrame64 frame {};
        std::uint64_t errors = 0U;

        ready.store(true, std::memory_order_release);
        for (std::size_t i = 0U; i < warmup; ++i)
        {
            readAllFdPoll(fd, reinterpret_cast<std::byte*>(&frame), sizeof(frame));
        }

        const bench::RusageSnap ru_start = bench::readRusage();
        const std::uint64_t t0 = bench::nowNs();
        AllocScope alloc_scope;
        for (std::size_t i = 0U; i < count; ++i)
        {
            readAllFdPoll(fd, reinterpret_cast<std::byte*>(&frame), sizeof(frame));
            const std::uint64_t recv_ns = bench::nowNs();
            if (frame.seq != warmup + i)
            {
                ++errors;
            }
            samples.push_back(recv_ns >= frame.send_ns ? (recv_ns - frame.send_ns) : 0ULL);
        }
        const AllocSnap alloc = alloc_scope.stop();
        const std::uint64_t t1 = bench::nowNs();
        const bench::RusageSnap ru_end = bench::readRusage();

        prod.join();
        ::close(fd);

        HalCsvRow row {};
        row.scenario = "H1b_UART_Paced1kHz";
        row.peripheral = "UART";
        row.library = "raw_termios2";
        row.operation = "paced_1khz_64b";
        row.param_size = sizeof(PacedFrame64);
        row.param_count = 1U;
        row.stats = bench::computeStats(samples, t1 - t0);
        row.alloc = alloc;
        row.fd_delta = fd_delta;
        row.ru = bench::diffRusage(ru_start, ru_end);
        row.errors = errors;
        row.note = "ppoll_nonblock" + sched_suffix;
        printHalCsvRow(row);
    }

    // 2. miniAWARCH_uart_waitset
    {
        PtyPair pty;
        const int fd_before = countOpenFDs();
        mar::UARTOption opt {};
        opt.baud_rate = kCommonBaud;
        mar::UART uart(pty.slave_path, opt);
        const int fd_delta = countOpenFDs() - fd_before;

        mar::WaitSet<4> wait_set;
        if (!wait_set.addFD(uart.getFD(), mar::EventMask::Readable, 1U))
        {
            throw std::runtime_error("WaitSet::addFD failed");
        }

        std::atomic<bool> ready { false };
        std::thread prod(
            runPacedProducer,
            pty.master_fd,
            warmup,
            count,
            std::ref(ready),
            1,
            use_fifo
        );

        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, count);
        PacedFrame64 frame {};
        auto recv_frame = [&]() {
            std::size_t got = 0U;
            auto* dst = reinterpret_cast<std::byte*>(&frame);
            while (got < sizeof(frame))
            {
                const auto res = uart.readSome(std::span<std::byte>(dst + got, sizeof(frame) - got));
                if (res.ok())
                {
                    got += res.bytes;
                }
                else if (res.status == mar::UARTStatus::WouldBlock)
                {
                    const auto wr = wait_set.waitFor(mar::Duration::fromMilliseconds(500));
                    if (wr.status != mar::WaitStatus::Ready)
                    {
                        throw std::runtime_error("WaitSet waitFor timed out");
                    }
                }
                else
                {
                    throw std::runtime_error("UART readSome failed");
                }
            }
        };

        ready.store(true, std::memory_order_release);
        for (std::size_t i = 0U; i < warmup; ++i)
        {
            recv_frame();
        }

        std::uint64_t errors = 0U;
        const bench::RusageSnap ru_start = bench::readRusage();
        const std::uint64_t t0 = bench::nowNs();
        AllocScope alloc_scope;
        for (std::size_t i = 0U; i < count; ++i)
        {
            recv_frame();
            const std::uint64_t recv_ns = bench::nowNs();
            if (frame.seq != warmup + i)
            {
                ++errors;
            }
            samples.push_back(recv_ns >= frame.send_ns ? (recv_ns - frame.send_ns) : 0ULL);
        }
        const AllocSnap alloc = alloc_scope.stop();
        const std::uint64_t t1 = bench::nowNs();
        const bench::RusageSnap ru_end = bench::readRusage();

        prod.join();

        HalCsvRow row {};
        row.scenario = "H1b_UART_Paced1kHz";
        row.peripheral = "UART";
        row.library = "miniAWARCH_uart_waitset";
        row.operation = "paced_1khz_64b";
        row.param_size = sizeof(PacedFrame64);
        row.param_count = 1U;
        row.stats = bench::computeStats(samples, t1 - t0);
        row.alloc = alloc;
        row.fd_delta = fd_delta;
        row.ru = bench::diffRusage(ru_start, ru_end);
        row.errors = errors;
        row.note = "UART_WaitSet" + sched_suffix;
        printHalCsvRow(row);
    }

    // 3. miniAWARCH_uart_event_mux (mar::WaitSet<4> multiplexing mar::Event + mar::UART fd)
    {
        PtyPair pty;
        const int fd_before = countOpenFDs();
        mar::UARTOption opt {};
        opt.baud_rate = kCommonBaud;
        mar::UART uart(pty.slave_path, opt);
        mar::Event stop_evt(mar::EventMode::Nonblock);
        const int fd_delta = countOpenFDs() - fd_before;

        mar::WaitSet<4> wait_set;
        if (!wait_set.add(stop_evt, 1U)
            || !wait_set.addFD(uart.getFD(), mar::EventMask::Readable, 2U))
        {
            throw std::runtime_error("WaitSet::add/addFD failed");
        }

        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, count);
        PacedFrame64 frame {};
        std::size_t got = 0U;
        std::size_t seen = 0U;
        std::uint64_t errors = 0U;
        std::uint64_t t0 = 0ULL;
        std::uint64_t t1 = 0ULL;
        bench::RusageSnap ru_start {};
        bench::RusageSnap ru_end {};
        AllocSnap alloc {};

        std::atomic<bool> ready { false };
        std::thread prod(
            runPacedProducer,
            pty.master_fd,
            warmup,
            count,
            std::ref(ready),
            1,
            use_fifo
        );
        ready.store(true, std::memory_order_release);

        bool done = false;
        while (!done)
        {
            const auto wr = wait_set.waitFor(mar::Duration::fromMilliseconds(500));
            if (wr.status != mar::WaitStatus::Ready)
            {
                throw std::runtime_error("WaitSet mux timed out");
            }
            for (const auto& ev : wr.events)
            {
                if (ev.tag == 1U)
                {
                    done = true;
                    break;
                }
                if (ev.tag != 2U)
                {
                    continue;
                }
                auto* dst = reinterpret_cast<std::byte*>(&frame);
                for (;;)
                {
                    const auto res =
                        uart.readSome(std::span<std::byte>(dst + got, sizeof(frame) - got));
                    if (res.ok())
                    {
                        got += res.bytes;
                        if (got == sizeof(frame))
                        {
                            const std::uint64_t recv_ns = bench::nowNs();
                            got = 0U;
                            if (seen == warmup)
                            {
                                ru_start = bench::readRusage();
                                t0 = recv_ns;
#ifndef HAL_BENCH_NO_ALLOC_WRAP
                                bench::hal::g_alloc_calls = 0U;
                                bench::hal::g_alloc_bytes = 0U;
                                bench::hal::g_alloc_counting = true;
#endif
                            }
                            if (seen >= warmup)
                            {
                                if (frame.seq != seen)
                                {
                                    ++errors;
                                }
                                samples.push_back(
                                    recv_ns >= frame.send_ns ? (recv_ns - frame.send_ns) : 0ULL
                                );
                            }
                            ++seen;
                            if (seen == warmup + count)
                            {
#ifndef HAL_BENCH_NO_ALLOC_WRAP
                                bench::hal::g_alloc_counting = false;
                                alloc = AllocSnap {
                                    bench::hal::g_alloc_calls,
                                    bench::hal::g_alloc_bytes,
                                };
#endif
                                t1 = bench::nowNs();
                                ru_end = bench::readRusage();
                                done = true;
                                break;
                            }
                        }
                        continue;
                    }
                    if (res.status == mar::UARTStatus::WouldBlock)
                    {
                        break;
                    }
                    ++errors;
                    done = true;
                    break;
                }
            }
        }
        prod.join();

        HalCsvRow row {};
        row.scenario = "H1b_UART_Paced1kHz";
        row.peripheral = "UART";
        row.library = "miniAWARCH_uart_event_mux";
        row.operation = "paced_1khz_64b";
        row.param_size = sizeof(PacedFrame64);
        row.param_count = 1U;
        row.stats = bench::computeStats(samples, t1 > t0 ? (t1 - t0) : 1ULL);
        row.alloc = alloc;
        row.fd_delta = fd_delta;
        row.ru = bench::diffRusage(ru_start, ru_end);
        row.errors = errors;
        row.note = "WaitSet_Event_plus_UART_fd" + sched_suffix;
        printHalCsvRow(row);
    }

    // 4. c_periphery_serial
    {
        PtyPair pty;
        const int fd_before = countOpenFDs();
        serial_t* ser = serial_new();
        if (ser == nullptr || serial_open(ser, pty.slave_path.c_str(), kCommonBaud) < 0)
        {
            throw std::runtime_error("c-periphery serial_open failed");
        }
        const int fd_delta = countOpenFDs() - fd_before;

        std::atomic<bool> ready { false };
        std::thread prod(
            runPacedProducer,
            pty.master_fd,
            warmup,
            count,
            std::ref(ready),
            1,
            use_fifo
        );

        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, count);
        PacedFrame64 frame {};
        auto recv_frame = [&]() {
            std::size_t got = 0U;
            auto* dst = reinterpret_cast<std::uint8_t*>(&frame);
            while (got < sizeof(frame))
            {
                const int rc = serial_read(ser, dst + got, sizeof(frame) - got, 1000);
                if (rc <= 0)
                {
                    throw std::runtime_error("c-periphery serial_read failed");
                }
                got += static_cast<std::size_t>(rc);
            }
        };

        ready.store(true, std::memory_order_release);
        for (std::size_t i = 0U; i < warmup; ++i)
        {
            recv_frame();
        }

        std::uint64_t errors = 0U;
        const bench::RusageSnap ru_start = bench::readRusage();
        const std::uint64_t t0 = bench::nowNs();
        AllocScope alloc_scope;
        for (std::size_t i = 0U; i < count; ++i)
        {
            recv_frame();
            const std::uint64_t recv_ns = bench::nowNs();
            if (frame.seq != warmup + i)
            {
                ++errors;
            }
            samples.push_back(recv_ns >= frame.send_ns ? (recv_ns - frame.send_ns) : 0ULL);
        }
        const AllocSnap alloc = alloc_scope.stop();
        const std::uint64_t t1 = bench::nowNs();
        const bench::RusageSnap ru_end = bench::readRusage();

        prod.join();
        serial_close(ser);
        serial_free(ser);

        HalCsvRow row {};
        row.scenario = "H1b_UART_Paced1kHz";
        row.peripheral = "UART";
        row.library = "c_periphery_serial";
        row.operation = "paced_1khz_64b";
        row.param_size = sizeof(PacedFrame64);
        row.param_count = 1U;
        row.stats = bench::computeStats(samples, t1 - t0);
        row.alloc = alloc;
        row.fd_delta = fd_delta;
        row.ru = bench::diffRusage(ru_start, ru_end);
        row.errors = errors;
        row.note = "v2.5.2_select_loop" + sched_suffix;
        printHalCsvRow(row);
    }

    // 5. asio_serial_async (epoll reactor async_read)
    {
        PtyPair pty;
        const int fd_before = countOpenFDs();
        asio::io_context ioc;
        asio::serial_port port(ioc, pty.slave_path);
        port.set_option(asio::serial_port_base::baud_rate(kCommonBaud));
        port.set_option(asio::serial_port_base::character_size(8));
        port.set_option(asio::serial_port_base::parity(asio::serial_port_base::parity::none));
        port.set_option(asio::serial_port_base::stop_bits(asio::serial_port_base::stop_bits::one));
        port.set_option(
            asio::serial_port_base::flow_control(asio::serial_port_base::flow_control::none)
        );
        setRawTermiosOnFd(port.native_handle());
        const int fd_delta = countOpenFDs() - fd_before;

        std::vector<std::uint64_t> samples;
        bench::preTouchSamples(samples, count);
        PacedFrame64 frame {};
        std::size_t seen = 0U;
        std::uint64_t errors = 0U;
        std::uint64_t t0 = 0ULL;
        std::uint64_t t1 = 0ULL;
        bench::RusageSnap ru_start {};
        bench::RusageSnap ru_end {};
        AllocSnap alloc {};

        std::function<void()> start_read;
        start_read = [&]() {
            asio::async_read(
                port,
                asio::buffer(&frame, sizeof(frame)),
                [&](const asio::error_code& ec, std::size_t) {
                    if (ec)
                    {
                        ++errors;
                        ioc.stop();
                        return;
                    }
                    const std::uint64_t recv_ns = bench::nowNs();
                    if (seen == warmup)
                    {
                        ru_start = bench::readRusage();
                        t0 = recv_ns;
#ifndef HAL_BENCH_NO_ALLOC_WRAP
                        bench::hal::g_alloc_calls = 0U;
                        bench::hal::g_alloc_bytes = 0U;
                        bench::hal::g_alloc_counting = true;
#endif
                    }
                    if (seen >= warmup)
                    {
                        if (frame.seq != seen)
                        {
                            ++errors;
                        }
                        samples.push_back(
                            recv_ns >= frame.send_ns ? (recv_ns - frame.send_ns) : 0ULL
                        );
                    }
                    ++seen;
                    if (seen == warmup + count)
                    {
#ifndef HAL_BENCH_NO_ALLOC_WRAP
                        bench::hal::g_alloc_counting = false;
                        alloc = AllocSnap {
                            bench::hal::g_alloc_calls,
                            bench::hal::g_alloc_bytes,
                        };
#endif
                        t1 = bench::nowNs();
                        ru_end = bench::readRusage();
                        ioc.stop();
                        return;
                    }
                    start_read();
                }
            );
        };

        std::atomic<bool> ready { false };
        std::thread prod(
            runPacedProducer,
            pty.master_fd,
            warmup,
            count,
            std::ref(ready),
            1,
            use_fifo
        );
        start_read();
        ready.store(true, std::memory_order_release);
        ioc.run();
        prod.join();
        port.close();

        HalCsvRow row {};
        row.scenario = "H1b_UART_Paced1kHz";
        row.peripheral = "UART";
        row.library = "asio_serial_async";
        row.operation = "paced_1khz_64b";
        row.param_size = sizeof(PacedFrame64);
        row.param_count = 1U;
        row.stats = bench::computeStats(samples, t1 > t0 ? (t1 - t0) : 1ULL);
        row.alloc = alloc;
        row.fd_delta = fd_delta;
        row.ru = bench::diffRusage(ru_start, ru_end);
        row.errors = errors;
        row.note = "asio_1.32_epoll_async_read" + sched_suffix;
        printHalCsvRow(row);
    }
}

void runH1cNonblockPollAndBaud(std::size_t iters)
{
    constexpr std::uint32_t kArbitraryBaud = 420'000U;
    constexpr std::size_t kRounds = 4U;
    const std::size_t per_round = std::max<std::size_t>(iters / kRounds, 1U);
    const std::size_t total_iters = per_round * kRounds;

    PtyPair pty_mar;
    mar::UARTOption opt {};
    opt.baud_rate = kArbitraryBaud;
    mar::UART uart(pty_mar.slave_path, opt);
    const std::uint32_t readback_baud = uart.getBaudRate();

    PtyPair pty_raw;
    const int rfd = openRawTermios2(pty_raw.slave_path, kArbitraryBaud);

    PtyPair pty_cp;
    serial_t* ser = serial_new();
    const bool cp_open_ok = (serial_open(ser, pty_cp.slave_path.c_str(), kArbitraryBaud) == 0);
    std::uint32_t cp_readback_baud = 0U;
    if (cp_open_ok)
    {
        mar::hal::details::kernel_termios2_t cp_tio {};
        if (::ioctl(serial_fd(ser), mar::hal::details::kIoctlTCGETS2, &cp_tio) == 0)
        {
            cp_readback_baud = cp_tio.c_ospeed;
        }
    }
    else
    {
        if (serial_open(ser, pty_cp.slave_path.c_str(), kCommonBaud) < 0)
        {
            ::close(rfd);
            serial_free(ser);
            throw std::runtime_error("c-periphery serial_open fallback failed");
        }
    }

    std::array<std::byte, 64U> rx {};
    struct PollCase {
        std::string library;
        std::string operation;
        std::string note;
        InterleavedAccum acc {};
        std::function<void(std::size_t, std::size_t, InterleavedAccum&)> run_round;
    };

    auto noop_setup = [](std::size_t) {};
    auto expect_ok = [](bool ok) { return ok; };

    std::array<PollCase, 3U> cases { {
        PollCase {
            "raw_termios2",
            "read_eagain",
            "termios2_baud_420000",
            {},
            [&](std::size_t w, std::size_t cnt, InterleavedAccum& acc) {
                accumulateTimedRound(
                    acc,
                    w,
                    cnt,
                    noop_setup,
                    [rfd, &rx](std::size_t) {
                        const ssize_t n = ::read(rfd, rx.data(), rx.size());
                        return n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK);
                    },
                    expect_ok
                );
            },
        },
        PollCase {
            "miniAWARCH_uart",
            "readSome_wouldblock",
            "termios2_baud_" + std::to_string(readback_baud),
            {},
            [&](std::size_t w, std::size_t cnt, InterleavedAccum& acc) {
                accumulateTimedRound(
                    acc,
                    w,
                    cnt,
                    noop_setup,
                    [&uart, &rx](std::size_t) {
                        return uart.readSome(rx).status == mar::UARTStatus::WouldBlock;
                    },
                    expect_ok
                );
            },
        },
        PollCase {
            "c_periphery_serial",
            "serial_read_timeout0",
            cp_open_ok
                ? ("termios_baud_" + std::to_string(cp_readback_baud))
                : "420kbps_rejected_fallback_115200",
            {},
            [&](std::size_t w, std::size_t cnt, InterleavedAccum& acc) {
                accumulateTimedRound(
                    acc,
                    w,
                    cnt,
                    noop_setup,
                    [ser, &rx](std::size_t) {
                        return serial_read(
                                   ser,
                                   reinterpret_cast<std::uint8_t*>(rx.data()),
                                   rx.size(),
                                   0
                               )
                            == 0;
                    },
                    expect_ok
                );
            },
        },
    } };

    for (auto& c : cases)
    {
        bench::preTouchSamples(c.acc.samples, total_iters);
    }

    runAlternatingRounds(cases, kRounds, [per_round](std::size_t r, PollCase& c) {
        c.run_round(r == 0U ? 500U : 0U, per_round, c.acc);
    });

    ::close(rfd);
    serial_close(ser);
    serial_free(ser);

    for (auto& c : cases)
    {
        HalCsvRow row {};
        row.scenario = "H1c_UART_EmptyPoll";
        row.peripheral = "UART";
        row.library = c.library;
        row.operation = c.operation;
        row.param_size = rx.size();
        row.param_count = 1U;
        row.stats = bench::computeStats(c.acc.samples, c.acc.elapsed_ns);
        row.alloc = c.acc.alloc;
        row.fd_delta = 1;
        row.ru = c.acc.ru;
        row.errors = c.acc.errors;
        row.note = c.note;
        printHalCsvRow(row);
    }
}

void waitReadableBytes(int slave_fd, std::size_t expected)
{
    for (;;)
    {
        int avail = 0;
        if (::ioctl(slave_fd, FIONREAD, &avail) == 0
            && static_cast<std::size_t>(avail) >= expected)
        {
            return;
        }
        struct pollfd pfd { slave_fd, POLLIN, 0 };
        (void)::poll(&pfd, 1, 10);
    }
}

void runH1dBufferedDrain(std::size_t iters)
{
    constexpr std::size_t kRounds = 4U;
    const std::size_t per_round = std::max<std::size_t>(iters / kRounds, 1U);
    const std::size_t total_iters = per_round * kRounds;

    std::array<std::byte, 64U> tx {};
    std::array<std::byte, 64U> rx {};
    for (std::size_t i = 0U; i < tx.size(); ++i)
    {
        tx[i] = static_cast<std::byte>(i);
    }

    PtyPair pty_raw;
    const int raw_fd = openRawTermios2(pty_raw.slave_path, kCommonBaud);

    PtyPair pty_mar;
    mar::UARTOption opt {};
    opt.baud_rate = kCommonBaud;
    mar::UART uart(pty_mar.slave_path, opt);

    PtyPair pty_cp;
    serial_t* ser = serial_new();
    if (ser == nullptr || serial_open(ser, pty_cp.slave_path.c_str(), kCommonBaud) < 0)
    {
        ::close(raw_fd);
        serial_free(ser);
        throw std::runtime_error("H1d c-periphery open failed");
    }

    PtyPair pty_asio;
    asio::io_context ioc;
    asio::serial_port port(ioc, pty_asio.slave_path);
    port.set_option(asio::serial_port_base::baud_rate(kCommonBaud));
    setRawTermiosOnFd(port.native_handle());

    struct DrainCase {
        std::string library;
        std::string note;
        int fd_delta;
        InterleavedAccum acc {};
        std::function<void(std::size_t, std::size_t, InterleavedAccum&)> run_round;
    };

    auto verify_rx = [&tx, &rx](int) {
        return std::memcmp(tx.data(), rx.data(), tx.size()) == 0;
    };

    std::array<DrainCase, 4U> cases { {
        DrainCase {
            "raw_termios2",
            "1_syscall_read",
            1,
            {},
            [&](std::size_t w, std::size_t cnt, InterleavedAccum& acc) {
                accumulateTimedRound(
                    acc,
                    w,
                    cnt,
                    [&](std::size_t) {
                        writeAllFd(pty_raw.master_fd, tx.data(), tx.size());
                        waitReadableBytes(raw_fd, tx.size());
                    },
                    [raw_fd, &rx](std::size_t) {
                        readAllFdPoll(raw_fd, rx.data(), rx.size());
                        return 0;
                    },
                    verify_rx
                );
            },
        },
        DrainCase {
            "miniAWARCH_uart",
            "1_syscall_readSome",
            1,
            {},
            [&](std::size_t w, std::size_t cnt, InterleavedAccum& acc) {
                accumulateTimedRound(
                    acc,
                    w,
                    cnt,
                    [&](std::size_t) {
                        writeAllFd(pty_mar.master_fd, tx.data(), tx.size());
                        waitReadableBytes(uart.getFD(), tx.size());
                    },
                    [&uart, &rx](std::size_t) {
                        std::size_t got = 0U;
                        while (got < rx.size())
                        {
                            const auto r = uart.readSome(std::span<std::byte>(rx).subspan(got));
                            if (r.ok())
                            {
                                got += r.bytes;
                            }
                            else if (r.status != mar::UARTStatus::WouldBlock)
                            {
                                throw std::runtime_error("H1d miniAWARCH readSome failed");
                            }
                        }
                        return 0;
                    },
                    verify_rx
                );
            },
        },
        DrainCase {
            "c_periphery_serial",
            "2_syscalls_select_plus_read",
            1,
            {},
            [&](std::size_t w, std::size_t cnt, InterleavedAccum& acc) {
                accumulateTimedRound(
                    acc,
                    w,
                    cnt,
                    [&](std::size_t) {
                        writeAllFd(pty_cp.master_fd, tx.data(), tx.size());
                        waitReadableBytes(serial_fd(ser), tx.size());
                    },
                    [ser, &rx](std::size_t) {
                        const int n = serial_read(
                            ser,
                            reinterpret_cast<std::uint8_t*>(rx.data()),
                            rx.size(),
                            100
                        );
                        if (n != static_cast<int>(rx.size()))
                        {
                            throw std::runtime_error("H1d c-periphery short read");
                        }
                        return 0;
                    },
                    verify_rx
                );
            },
        },
        DrainCase {
            "asio_serial_sync",
            "asio_read_64b",
            4,
            {},
            [&](std::size_t w, std::size_t cnt, InterleavedAccum& acc) {
                accumulateTimedRound(
                    acc,
                    w,
                    cnt,
                    [&](std::size_t) {
                        writeAllFd(pty_asio.master_fd, tx.data(), tx.size());
                        waitReadableBytes(port.native_handle(), tx.size());
                    },
                    [&port, &rx](std::size_t) {
                        asio::error_code ec;
                        asio::read(port, asio::buffer(rx.data(), rx.size()), ec);
                        if (ec)
                        {
                            throw std::runtime_error("H1d asio::read failed");
                        }
                        return 0;
                    },
                    verify_rx
                );
            },
        },
    } };

    for (auto& c : cases)
    {
        bench::preTouchSamples(c.acc.samples, total_iters);
    }

    runAlternatingRounds(cases, kRounds, [per_round](std::size_t r, DrainCase& c) {
        c.run_round(r == 0U ? 200U : 0U, per_round, c.acc);
    });

    port.close();
    serial_close(ser);
    serial_free(ser);
    ::close(raw_fd);

    for (auto& c : cases)
    {
        HalCsvRow row {};
        row.scenario = "H1d_UART_BufferedRead";
        row.peripheral = "UART";
        row.library = c.library;
        row.operation = "drain_queued_64b";
        row.param_size = tx.size();
        row.param_count = 1U;
        row.stats = bench::computeStats(c.acc.samples, c.acc.elapsed_ns);
        row.alloc = c.acc.alloc;
        row.fd_delta = c.fd_delta;
        row.ru = c.acc.ru;
        row.errors = c.acc.errors;
        row.note = c.note;
        printHalCsvRow(row);
    }
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        bench::pinToCore(0);
        const bool use_fifo = bench::hal::hasArg(argc, argv, "--fifo");
        if (use_fifo)
        {
            bench::hal::enableSchedFifoOrThrow(50);
        }
        bench::hal::warmUpCpuFreq(250ULL);
        const std::size_t rtt_warmup =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--rtt-warmup", 200U));
        const std::size_t rtt_iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--rtt-iters", 2000U));
        const std::size_t paced_warmup =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--paced-warmup", 200U));
        const std::size_t paced_count =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--paced-count", 3000U));
        const std::size_t poll_iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--poll-iters", 20000U));

        runH1aRtt(rtt_warmup, rtt_iters);
        runH1bPaced1kHz(paced_warmup, paced_count, use_fifo);
        runH1cNonblockPollAndBaud(poll_iters);
        runH1dBufferedDrain(poll_iters / 2U);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "bench_h1_uart ERROR: " << e.what() << "\n";
        return 1;
    }
    catch (...)
    {
        std::cerr << "bench_h1_uart ERROR: unknown exception\n";
        return 1;
    }
}
