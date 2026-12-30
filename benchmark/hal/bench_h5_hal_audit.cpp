#include "hal_common.hpp"

#include "miniawarch/hal/gpio.hpp"
#include "miniawarch/hal/pwm.hpp"
#include "miniawarch/hal/spi.hpp"
#include "miniawarch/hal/uart.hpp"
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/time.hpp"

extern "C" {
#include "gpio.h"
#include "pwm.h"
#include "serial.h"
#include "spi.h"
#include <gpiod.h>
}
#include <gpiod.hpp>

#define ASIO_STANDALONE 1
#include <asio.hpp>

#include <array>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <linux/spi/spidev.h>
#include <poll.h>
#include <pty.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <termios.h>
#include <thread>
#include <unistd.h>
#include <vector>

HAL_BENCH_DEFINE_ALLOC_WRAPPERS()

namespace {

using bench::hal::AllocScope;
using bench::hal::AllocSnap;
using bench::hal::HalCsvRow;
using bench::hal::countOpenFDs;
using bench::hal::doNotOptimize;
using bench::hal::printAuditRow;
using bench::hal::printHalCsvRow;

struct PtyPair {
    int master_fd { -1 };
    std::string slave_path;

    PtyPair()
    {
        int slave_fd = -1;
        char name_buf[256] {};
        if (::openpty(&master_fd, &slave_fd, name_buf, nullptr, nullptr) != 0)
        {
            throw std::runtime_error("openpty failed");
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
};

void verifySafePwmChip(std::uint32_t chip)
{
    namespace fs = std::filesystem;
    const fs::path chip_dir = fs::path("/sys/class/pwm") / ("pwmchip" + std::to_string(chip));
    if (!fs::exists(chip_dir))
    {
        return;
    }
    std::error_code ec;
    const fs::path dev_real = fs::canonical(chip_dir / "device", ec);
    if (!ec)
    {
        const std::string dev_str = dev_real.string();
        if (dev_str.find("tach") != std::string::npos)
        {
            throw std::runtime_error("Refusing tachometer PWM chip: " + dev_str);
        }
        for (const auto& entry : fs::directory_iterator(dev_real, ec))
        {
            if (entry.path().filename().string().find("pwm-fan") != std::string::npos)
            {
                throw std::runtime_error("Refusing cooling-fan PWM chip: " + dev_str);
            }
        }
    }
}

void ensurePwmUnexported(std::uint32_t chip, std::uint32_t channel) noexcept
{
    const std::string ch_dir =
        "/sys/class/pwm/pwmchip" + std::to_string(chip) + "/pwm" + std::to_string(channel);
    if (::access(ch_dir.c_str(), F_OK) == 0)
    {
        const std::string unexp =
            "/sys/class/pwm/pwmchip" + std::to_string(chip) + "/unexport";
        const int fd = ::open(unexp.c_str(), O_WRONLY | O_CLOEXEC);
        if (fd >= 0)
        {
            const std::string s = std::to_string(channel) + "\n";
            (void)::write(fd, s.data(), s.size());
            (void)::close(fd);
        }
        mar::osal::sleepFor(mar::Duration::fromMilliseconds(20));
    }
}

void runH5aAudit(
    const std::string& gpio_chip,
    const std::vector<std::uint32_t>& gpio_lines,
    const std::string& spi_dev,
    std::uint32_t pwm_chip,
    std::uint32_t pwm_channel
)
{
    constexpr std::uint64_t kIters = 1000U;

    // --- UART audit ---
    {
        PtyPair pty;
        const int fd0 = countOpenFDs();
        mar::UARTOption opt {};
        opt.baud_rate = 2'000'000U;
        AllocScope ctor_scope;
        mar::UART uart(pty.slave_path, opt);
        const AllocSnap ctor_alloc = ctor_scope.stop();
        const int fds = countOpenFDs() - fd0;
        std::array<std::byte, 64U> buf {};
        AllocScope scope;
        for (std::uint64_t i = 0U; i < kIters; ++i)
        {
            const auto r = uart.readSome(buf);
            doNotOptimize(r);
        }
        printAuditRow("UART", "miniAWARCH_uart", sizeof(mar::UART), ctor_alloc, fds, kIters,
                      scope.stop(), "termios2_arbitrary_baud_O_NONBLOCK");
    }
    {
        PtyPair pty;
        const int fd0 = countOpenFDs();
        AllocScope ctor_scope;
        serial_t* ser = serial_new();
        if (ser == nullptr || serial_open(ser, pty.slave_path.c_str(), 115200U) < 0)
        {
            throw std::runtime_error("audit c-periphery serial_open failed");
        }
        const AllocSnap ctor_alloc = ctor_scope.stop();
        const int fds = countOpenFDs() - fd0;
        std::array<std::uint8_t, 64U> buf {};
        AllocScope scope;
        for (std::uint64_t i = 0U; i < kIters; ++i)
        {
            const int n = serial_read(ser, buf.data(), buf.size(), 0);
            doNotOptimize(n);
        }
        printAuditRow("UART", "c_periphery_serial", sizeof(void*), ctor_alloc, fds, kIters,
                      scope.stop(), "opaque_ptr_plus_ctor_heap_termios_std_baud_select");
        serial_close(ser);
        serial_free(ser);
    }
    {
        PtyPair pty;
        const int fd0 = countOpenFDs();
        AllocScope ctor_scope;
        asio::io_context ioc;
        asio::serial_port port(ioc, pty.slave_path);
        const AllocSnap ctor_alloc = ctor_scope.stop();
        const int fds = countOpenFDs() - fd0;
        std::array<std::byte, 16U> tx {};
        std::array<std::byte, 16U> rx {};
        AllocScope scope;
        for (std::uint64_t i = 0U; i < 200U; ++i)
        {
            (void)::write(pty.master_fd, tx.data(), tx.size());
            asio::error_code ec;
            asio::read(port, asio::buffer(rx.data(), rx.size()), ec);
        }
        printAuditRow("UART", "asio_serial_port", sizeof(asio::serial_port), ctor_alloc, fds, 200U,
                      scope.stop(), "io_context_epoll_fd_plus_port_fd");
        port.close();
    }

    // --- GPIO audit (4-line bulk) ---
    if (gpio_lines.size() >= 4U && ::access(gpio_chip.c_str(), R_OK | W_OK) == 0)
    {
        const std::span<const std::uint32_t> offs(gpio_lines.data(), 4U);
        {
            const int fd0 = countOpenFDs();
            mar::GPIOOption opt {};
            opt.direction = mar::GPIODirection::Input;
            AllocScope ctor_scope;
            mar::GPIO g(gpio_chip, offs, opt);
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            std::uint64_t bits = 0ULL;
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                (void)g.getValues(bits, 0xFULL);
                doNotOptimize(bits);
            }
            printAuditRow("GPIO_4L", "miniAWARCH_gpio", sizeof(mar::GPIO), ctor_alloc, fds, kIters,
                          scope.stop(), "1_fd_1_ioctl_bitmask");
        }
        {
            const int fd0 = countOpenFDs();
            std::array<unsigned int, 4U> uoffs { offs[0], offs[1], offs[2], offs[3] };
            AllocScope ctor_scope;
            struct gpiod_chip* chip = gpiod_chip_open(gpio_chip.c_str());
            struct gpiod_line_settings* st = gpiod_line_settings_new();
            struct gpiod_line_config* lc = gpiod_line_config_new();
            gpiod_line_settings_set_direction(st, GPIOD_LINE_DIRECTION_INPUT);
            gpiod_line_config_add_line_settings(lc, uoffs.data(), 4U, st);
            struct gpiod_line_request* req = gpiod_chip_request_lines(chip, nullptr, lc);
            gpiod_line_config_free(lc);
            gpiod_line_settings_free(st);
            gpiod_chip_close(chip);
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            std::array<enum gpiod_line_value, 4U> vals {};
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                (void)gpiod_line_request_get_values(req, vals.data());
                doNotOptimize(vals[0]);
            }
            printAuditRow("GPIO_4L", "libgpiod_c", sizeof(void*), ctor_alloc, fds, kIters,
                          scope.stop(), "v2.3.2_C_opaque_ptr_plus_ctor_heap_1_fd");
            gpiod_line_request_release(req);
        }
        {
            const int fd0 = countOpenFDs();
            const gpiod::line::offsets cxx_offs { offs[0], offs[1], offs[2], offs[3] };
            AllocScope ctor_scope;
            gpiod::chip chip(gpio_chip);
            gpiod::line_settings st;
            st.set_direction(gpiod::line::direction::INPUT);
            gpiod::line_config lc;
            lc.add_line_settings(cxx_offs, st);
            auto req = chip.prepare_request().set_line_config(lc).do_request();
            chip.close();
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            gpiod::line::values buf(4U);
            {
                AllocScope scope;
                for (std::uint64_t i = 0U; i < kIters; ++i)
                {
                    req.get_values(buf);
                    doNotOptimize(buf[0]);
                }
                printAuditRow("GPIO_4L", "libgpiod_cxx_prealloc", sizeof(gpiod::line_request),
                              ctor_alloc, fds, kIters, scope.stop(),
                              "v2.3.2_CXX_prealloc_vector_overload");
            }
            {
                AllocScope scope;
                for (std::uint64_t i = 0U; i < kIters; ++i)
                {
                    auto v = req.get_values();
                    doNotOptimize(v[0]);
                }
                printAuditRow("GPIO_4L", "libgpiod_cxx_vec", sizeof(gpiod::line_request),
                              ctor_alloc, fds, kIters, scope.stop(),
                              "v2.3.2_CXX_returns_new_vector_per_call");
            }
        }
        {
            const int fd0 = countOpenFDs();
            std::array<gpio_t*, 4U> hs {};
            AllocScope ctor_scope;
            for (std::size_t i = 0U; i < 4U; ++i)
            {
                hs[i] = gpio_new();
                if (gpio_open(hs[i], gpio_chip.c_str(), offs[i], GPIO_DIR_IN) < 0)
                {
                    throw std::runtime_error("audit c-periphery gpio_open failed");
                }
            }
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                for (auto* h : hs)
                {
                    bool v = false;
                    (void)gpio_read(h, &v);
                    doNotOptimize(v);
                }
            }
            printAuditRow("GPIO_4L", "c_periphery_gpio", sizeof(void*) * 4U, ctor_alloc, fds,
                          kIters, scope.stop(), "v2.5.2_holds_chip_plus_line_2N_fds_N_ioctls");
            for (auto* h : hs)
            {
                gpio_close(h);
                gpio_free(h);
            }
        }
    }

    // --- SPI audit (4-segment batch) ---
    if (::access(spi_dev.c_str(), R_OK | W_OK) == 0)
    {
        std::array<std::array<std::byte, 16U>, 4U> tx {};
        std::array<std::array<std::byte, 16U>, 4U> rx {};
        {
            const int fd0 = countOpenFDs();
            mar::SPIOption opt {};
            opt.max_speed_hz = 10'000'000U;
            AllocScope ctor_scope;
            mar::SPI spi(spi_dev, opt);
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            const std::array<mar::SPITransfer, 4U> batch {
                mar::SPITransfer { tx[0], rx[0] },
                mar::SPITransfer { tx[1], rx[1] },
                mar::SPITransfer { tx[2], rx[2] },
                mar::SPITransfer { tx[3], rx[3] },
            };
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                (void)spi.transferBatch(batch);
                doNotOptimize(rx[0][0]);
            }
            printAuditRow("SPI_4Seg", "miniAWARCH_spi", sizeof(mar::SPI), ctor_alloc, fds, kIters,
                          scope.stop(), "inline_stack_16seg_zero_heap");
        }
        {
            const int fd0 = countOpenFDs();
            AllocScope ctor_scope;
            spi_t* spi = spi_new();
            if (spi == nullptr || spi_open(spi, spi_dev.c_str(), 0U, 10'000'000U) < 0)
            {
                throw std::runtime_error("audit c-periphery spi_open failed");
            }
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            std::array<spi_msg_t, 4U> msgs {};
            for (std::size_t i = 0U; i < 4U; ++i)
            {
                msgs[i].txbuf = reinterpret_cast<const std::uint8_t*>(tx[i].data());
                msgs[i].rxbuf = reinterpret_cast<std::uint8_t*>(rx[i].data());
                msgs[i].len = 16U;
            }
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                (void)spi_transfer_advanced(spi, msgs.data(), 4U);
                doNotOptimize(rx[0][0]);
            }
            printAuditRow("SPI_4Seg", "c_periphery_spi", sizeof(void*), ctor_alloc, fds, kIters,
                          scope.stop(), "v2.5.2_opaque_ptr_plus_ctor_heap_C99_VLA_batch");
            spi_close(spi);
            spi_free(spi);
        }
        {
            const int fd0 = countOpenFDs();
            AllocScope ctor_scope;
            const int fd = ::open(spi_dev.c_str(), O_RDWR | O_CLOEXEC);
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            const unsigned long req = mar::hal::details::spiMessageIoctl(4U);
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                auto* tr = static_cast<struct spi_ioc_transfer*>(
                    std::calloc(4U, sizeof(struct spi_ioc_transfer))
                );
                for (std::size_t s = 0U; s < 4U; ++s)
                {
                    tr[s].tx_buf = reinterpret_cast<std::uintptr_t>(tx[s].data());
                    tr[s].rx_buf = reinterpret_cast<std::uintptr_t>(rx[s].data());
                    tr[s].len = 16U;
                }
                (void)::ioctl(fd, req, tr);
                std::free(tr);
            }
            printAuditRow("SPI_4Seg", "spidev_test_calloc", sizeof(int), ctor_alloc, fds, kIters,
                          scope.stop(), "calloc_per_batch_128B");
            ::close(fd);
        }
    }

    // --- PWM audit ---
    const std::string pwm_chip_dir = "/sys/class/pwm/pwmchip" + std::to_string(pwm_chip);
    if (::access(pwm_chip_dir.c_str(), F_OK) == 0)
    {
        ensurePwmUnexported(pwm_chip, pwm_channel);
        {
            const int fd0 = countOpenFDs();
            mar::PWMOption opt {};
            opt.period = mar::Duration::fromMilliseconds(20);
            opt.duty_cycle = mar::Duration::fromMicroseconds(1'500);
            opt.enabled = false;
            opt.disable_on_close = true;
            opt.unexport_on_close = true;
            AllocScope ctor_scope;
            mar::PWM pwm(pwm_chip, pwm_channel, opt);
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                (void)pwm.setDutyCycle(
                    mar::Duration::fromNanoseconds(1'000'000LL + static_cast<std::int64_t>(i * 1000U))
                );
            }
            printAuditRow("PWM", "miniAWARCH_pwm", sizeof(mar::PWM), ctor_alloc, fds, kIters,
                          scope.stop(), "preopened_fds_pwrite_zero_heap");
        }
        ensurePwmUnexported(pwm_chip, pwm_channel);
        {
            const int fd0 = countOpenFDs();
            AllocScope ctor_scope;
            pwm_t* p = pwm_new();
            if (p == nullptr || pwm_open(p, pwm_chip, pwm_channel) < 0
                || pwm_set_period_ns(p, 20'000'000ULL) < 0)
            {
                throw std::runtime_error("audit c-periphery pwm init failed");
            }
            const AllocSnap ctor_alloc = ctor_scope.stop();
            const int fds = countOpenFDs() - fd0;
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                (void)pwm_set_duty_cycle_ns(p, 1'000'000ULL + i * 1000ULL);
            }
            printAuditRow(
                "PWM",
                "c_periphery_pwm",
                sizeof(void*),
                ctor_alloc,
                fds,
                kIters,
                scope.stop(),
                "v2.5.2_opaque_ptr_plus_ctor_heap_open_write_close_every_tick"
            );
            pwm_close(p);
            pwm_free(p);
        }
        ensurePwmUnexported(pwm_chip, pwm_channel);
        {
            mar::PWMOption opt {};
            opt.period = mar::Duration::fromMilliseconds(20);
            opt.duty_cycle = mar::Duration::fromMicroseconds(1'500);
            opt.enabled = false;
            opt.unexport_on_close = true;
            mar::PWM keeper(pwm_chip, pwm_channel, opt);
            const std::string duty_path = pwm_chip_dir + "/pwm" + std::to_string(pwm_channel)
                + "/duty_cycle";
            AllocScope scope;
            for (std::uint64_t i = 0U; i < kIters; ++i)
            {
                std::ofstream ofs(duty_path);
                ofs << (1'000'000ULL + i * 1000ULL) << '\n';
            }
            printAuditRow("PWM", "naive_pwm_ofstream", sizeof(std::ofstream), AllocSnap {}, 0,
                          kIters, scope.stop(), "std_ofstream_open_write_close_per_tick");
        }
        ensurePwmUnexported(pwm_chip, pwm_channel);
    }
}

void runH5bCombined1kHzLoop(
    const std::string& gpio_chip,
    const std::vector<std::uint32_t>& gpio_lines,
    const std::string& spi_dev,
    std::uint32_t pwm_chip,
    std::uint32_t pwm_channel,
    std::size_t ticks,
    bool use_fifo
)
{
    PtyPair pty;
    std::atomic<bool> stop_peer { false };
    std::atomic<bool> peer_ready { false };
    std::thread echo([&]() {
        bench::pinToCore(1);
        std::array<std::byte, 256U> buf {};
        peer_ready.store(true, std::memory_order_release);
        while (!stop_peer.load(std::memory_order_acquire))
        {
            struct pollfd pfd { pty.master_fd, POLLIN, 0 };
            if (::poll(&pfd, 1, 2) > 0 && (pfd.revents & POLLIN) != 0)
            {
                const ssize_t n = ::read(pty.master_fd, buf.data(), buf.size());
                if (n > 0)
                {
                    std::size_t sent = 0U;
                    while (sent < static_cast<std::size_t>(n))
                    {
                        const ssize_t w = ::write(
                            pty.master_fd,
                            buf.data() + sent,
                            static_cast<std::size_t>(n) - sent
                        );
                        if (w > 0)
                        {
                            sent += static_cast<std::size_t>(w);
                        }
                    }
                }
            }
        }
    });
    while (!peer_ready.load(std::memory_order_acquire)) {}

    ensurePwmUnexported(pwm_chip, pwm_channel);
    const int fd_before = countOpenFDs();

    mar::UARTOption uopt {};
    uopt.baud_rate = 2'000'000U;
    mar::UART uart(pty.slave_path, uopt);
    mar::WaitSet<4> wait_set;
    if (!wait_set.addFD(uart.getFD(), mar::EventMask::Readable, 1U))
    {
        throw std::runtime_error("H5b WaitSet::addFD failed");
    }

    mar::GPIOOption gopt {};
    gopt.direction = mar::GPIODirection::Input;
    mar::GPIO gpio(gpio_chip, std::span<const std::uint32_t>(gpio_lines.data(), 4U), gopt);

    mar::SPIOption sopt {};
    sopt.max_speed_hz = 10'000'000U;
    mar::SPI spi(spi_dev, sopt);

    mar::PWMOption popt {};
    popt.period = mar::Duration::fromMilliseconds(20);
    popt.duty_cycle = mar::Duration::fromMicroseconds(1'500);
    popt.enabled = false;
    popt.disable_on_close = true;
    popt.unexport_on_close = true;
    mar::PWM pwm(pwm_chip, pwm_channel, popt);

    const int fd_delta = countOpenFDs() - fd_before;

    std::array<std::byte, 32U> uart_tx {};
    uart_tx.fill(std::byte { 0x5AU });
    std::array<std::byte, 32U> uart_rx {};
    const std::array<std::byte, 1U> spi_cmd { std::byte { 0x9FU } };
    std::array<std::byte, 14U> spi_rx {};

    auto run_tick = [&](std::size_t idx) {
        // 1. SPI 15B IMU burst (writeThenRead)
        if (!spi.writeThenRead(spi_cmd, spi_rx))
        {
            throw std::runtime_error("H5b spi.writeThenRead failed");
        }
        // 2. GPIO 4-line status snapshot
        std::uint64_t gbits = 0ULL;
        if (!gpio.getValues(gbits, 0xFULL))
        {
            throw std::runtime_error("H5b gpio.getValues failed");
        }
        // 3. UART 32B MCU telemetry round-trip via WaitSet
        std::size_t sent = 0U;
        while (sent < uart_tx.size())
        {
            const auto w = uart.writeSome(std::span<const std::byte>(uart_tx).subspan(sent));
            if (w.ok())
            {
                sent += w.bytes;
            }
            else if (w.status == mar::UARTStatus::WouldBlock)
            {
                struct pollfd pfd { uart.getFD(), POLLOUT, 0 };
                (void)::poll(&pfd, 1, 50);
            }
            else
            {
                throw std::runtime_error("H5b uart.writeSome failed");
            }
        }
        std::size_t got = 0U;
        while (got < uart_rx.size())
        {
            const auto r = uart.readSome(std::span<std::byte>(uart_rx).subspan(got));
            if (r.ok())
            {
                got += r.bytes;
            }
            else if (r.status == mar::UARTStatus::WouldBlock)
            {
                const auto wr = wait_set.waitFor(mar::Duration::fromMilliseconds(50));
                if (wr.status != mar::WaitStatus::Ready)
                {
                    throw std::runtime_error("H5b WaitSet timeout");
                }
            }
            else
            {
                throw std::runtime_error("H5b uart.readSome failed");
            }
        }
        // 4. PWM actuator duty update
        const double ratio = 0.05 + 0.05 * (static_cast<double>(idx % 1000U) / 1000.0);
        if (!pwm.setDutyRatio(ratio))
        {
            throw std::runtime_error("H5b pwm.setDutyRatio failed");
        }
        doNotOptimize(gbits);
        doNotOptimize(spi_rx[0]);
        doNotOptimize(uart_rx[0]);
    };

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, ticks);

    mar::PeriodicTimer timer(mar::Duration::fromMilliseconds(1));
    for (std::size_t i = 0U; i < 100U; ++i)
    {
        (void)timer.wait();
        run_tick(i);
    }

    const std::uint64_t missed_before = timer.missedTickCount();
    const bench::RusageSnap ru_start = bench::readRusage();
    const std::uint64_t t_total_0 = bench::nowNs();
    AllocScope alloc_scope;
    for (std::size_t i = 0U; i < ticks; ++i)
    {
        (void)timer.wait();
        const std::uint64_t s0 = bench::nowNs();
        run_tick(i);
        const std::uint64_t s1 = bench::nowNs();
        samples.push_back(s1 - s0);
    }
    const AllocSnap alloc = alloc_scope.stop();
    const std::uint64_t t_total_1 = bench::nowNs();
    const bench::RusageSnap ru_end = bench::readRusage();
    const std::uint64_t missed = timer.missedTickCount() - missed_before;

    stop_peer.store(true, std::memory_order_release);
    echo.join();

    HalCsvRow row {};
    row.scenario = "H5b_Combined_1kHz_Tick";
    row.peripheral = "ALL_HAL";
    row.library = "miniAWARCH_hal";
    row.operation = "spi15B_gpio4_uart32B_pwm";
    row.param_size = 47U;
    row.param_count = 4U;
    row.stats = bench::computeStats(samples, t_total_1 - t_total_0);
    row.alloc = alloc;
    row.fd_delta = fd_delta;
    row.ru = bench::diffRusage(ru_start, ru_end);
    row.errors = 0U;
    row.note = "missed_ticks=" + std::to_string(missed)
        + (use_fifo ? ";sched=fifo" : ";sched=other");
    printHalCsvRow(row);
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        bench::pinToCore(0);
        const bool sanitizer_mode = bench::hal::hasArg(argc, argv, "--sanitizer");
        const bool use_fifo = bench::hal::hasArg(argc, argv, "--fifo");
        if (use_fifo && !sanitizer_mode)
        {
            bench::hal::enableSchedFifoOrThrow(50);
        }
        if (!sanitizer_mode)
        {
            bench::hal::warmUpCpuFreq(250ULL);
        }
        const std::string gpio_chip =
            bench::hal::argString(argc, argv, "--gpio-chip", "/dev/gpiochip0");
        const std::string gpio_lines_csv =
            bench::hal::argString(argc, argv, "--gpio-lines", "144,105,106,85");
        const std::string spi_dev =
            bench::hal::argString(argc, argv, "--spi-device", "/dev/spidev0.0");
        const std::uint32_t pwm_chip =
            static_cast<std::uint32_t>(bench::hal::argU64(argc, argv, "--pwm-chip", 0U));
        const std::uint32_t pwm_channel =
            static_cast<std::uint32_t>(bench::hal::argU64(argc, argv, "--pwm-channel", 0U));
        const std::size_t ticks =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--ticks", 1000U));

        const std::vector<std::uint32_t> gpio_lines = bench::hal::parseU32List(gpio_lines_csv);
        verifySafePwmChip(pwm_chip);
        runH5aAudit(gpio_chip, gpio_lines, spi_dev, pwm_chip, pwm_channel);
        if (gpio_lines.size() >= 4U && ::access(gpio_chip.c_str(), R_OK | W_OK) == 0
            && ::access(spi_dev.c_str(), R_OK | W_OK) == 0
            && ::access(("/sys/class/pwm/pwmchip" + std::to_string(pwm_chip)).c_str(), F_OK) == 0)
        {
            runH5bCombined1kHzLoop(
                gpio_chip,
                gpio_lines,
                spi_dev,
                pwm_chip,
                pwm_channel,
                sanitizer_mode ? 200U : ticks,
                use_fifo && !sanitizer_mode
            );
        }
        if (sanitizer_mode)
        {
            std::cout << "SANITIZER,PASS\n" << std::flush;
        }
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "bench_h5_hal_audit ERROR: " << e.what() << "\n";
        return 1;
    }
    catch (...)
    {
        std::cerr << "bench_h5_hal_audit ERROR: unknown exception\n";
        return 1;
    }
}
