#include "hal_common.hpp"

#include "miniawarch/hal/spi.hpp"
#include "miniawarch/osal/time.hpp"

extern "C" {
#include "spi.h"
}

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <iostream>
#include <linux/spi/spidev.h>
#include <span>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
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

int openRawSpidev(const std::string& device, std::uint32_t speed_hz)
{
    const int fd = ::open(device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd < 0)
    {
        throw std::runtime_error("raw open(" + device + ") failed: " + std::strerror(errno));
    }
    std::uint8_t mode = SPI_MODE_0;
    std::uint8_t bpw = 8U;
    std::uint32_t spd = speed_hz;
    if (::ioctl(fd, SPI_IOC_WR_MODE, &mode) != 0
        || ::ioctl(fd, SPI_IOC_WR_BITS_PER_WORD, &bpw) != 0
        || ::ioctl(fd, SPI_IOC_WR_MAX_SPEED_HZ, &spd) != 0)
    {
        const int err = errno;
        ::close(fd);
        throw std::runtime_error("raw spidev setup failed: " + std::string(std::strerror(err)));
    }
    return fd;
}

template<typename Fn>
HalCsvRow measureSpiLoop(
    const std::string& scenario,
    const std::string& library,
    const std::string& operation,
    std::size_t payload_bytes,
    std::size_t segments,
    std::size_t warmup,
    std::size_t iters,
    int fd_delta,
    const std::string& note,
    Fn&& fn
)
{
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    for (std::size_t i = 0U; i < warmup; ++i)
    {
        fn(i);
    }

    const bench::RusageSnap ru_start = bench::readRusage();
    const std::uint64_t t_total_0 = bench::nowNs();
    AllocScope alloc_scope;
    for (std::size_t i = 0U; i < iters; ++i)
    {
        const std::uint64_t s0 = bench::nowNs();
        fn(i);
        const std::uint64_t s1 = bench::nowNs();
        samples.push_back(s1 - s0);
    }
    const AllocSnap alloc = alloc_scope.stop();
    const std::uint64_t t_total_1 = bench::nowNs();
    const bench::RusageSnap ru_end = bench::readRusage();

    HalCsvRow row {};
    row.scenario = scenario;
    row.peripheral = "SPI";
    row.library = library;
    row.operation = operation;
    row.param_size = payload_bytes;
    row.param_count = segments;
    row.stats = bench::computeStats(samples, t_total_1 - t_total_0);
    row.alloc = alloc;
    row.fd_delta = fd_delta;
    row.ru = bench::diffRusage(ru_start, ru_end);
    row.errors = 0U;
    row.note = note;
    return row;
}

void runH3aSingleTransfer(
    const std::string& device,
    std::uint32_t speed_hz,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::array<std::size_t, 6U> payloads { 4U, 16U, 64U, 256U, 1024U, 4096U };
    const std::string speed_tag = std::to_string(speed_hz / 1'000'000U) + "MHz";

    for (const std::size_t sz : payloads)
    {
        const std::size_t run_iters = (sz >= 1024U) ? std::max<std::size_t>(iters / 4U, 200U) : iters;
        const std::size_t run_warmup = std::min<std::size_t>(warmup, run_iters / 4U);
        std::vector<std::byte> tx(sz, std::byte { 0xA5 });
        std::vector<std::byte> rx(sz, std::byte { 0x00 });
        bench::preTouchBuffer(tx.data(), tx.size(), 0xA5U);
        bench::preTouchBuffer(rx.data(), rx.size(), 0x00U);

        // 1. raw_spidev
        {
            const int fd_before = countOpenFDs();
            const int fd = openRawSpidev(device, speed_hz);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureSpiLoop(
                "H3a_SPI_SingleTransfer",
                "raw_spidev",
                "transfer_" + speed_tag,
                sz,
                1U,
                run_warmup,
                run_iters,
                fd_delta,
                "SPI_IOC_MESSAGE_1",
                [fd, &tx, &rx, sz](std::size_t) {
                    struct spi_ioc_transfer xfer {};
                    xfer.tx_buf = reinterpret_cast<std::uintptr_t>(tx.data());
                    xfer.rx_buf = reinterpret_cast<std::uintptr_t>(rx.data());
                    xfer.len = static_cast<std::uint32_t>(sz);
                    if (::ioctl(fd, SPI_IOC_MESSAGE(1), &xfer) < 0)
                    {
                        throw std::runtime_error("raw SPI_IOC_MESSAGE(1) failed");
                    }
                    doNotOptimize(rx[0]);
                }
            ));
            ::close(fd);
        }

        // 2. miniAWARCH_spi
        {
            const int fd_before = countOpenFDs();
            mar::SPIOption opt {};
            opt.mode = mar::SPIMode::Mode0;
            opt.max_speed_hz = speed_hz;
            mar::SPI spi(device, opt);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureSpiLoop(
                "H3a_SPI_SingleTransfer",
                "miniAWARCH_spi",
                "transfer_" + speed_tag,
                sz,
                1U,
                run_warmup,
                run_iters,
                fd_delta,
                "zero_heap_inline_xfer",
                [&spi, &tx, &rx](std::size_t) {
                    if (!spi.transfer(tx, rx))
                    {
                        throw std::runtime_error("mar::SPI::transfer failed");
                    }
                    doNotOptimize(rx[0]);
                }
            ));
        }

        // 3. c_periphery_spi (v2.5.2)
        {
            const int fd_before = countOpenFDs();
            spi_t* spi = spi_new();
            if (spi == nullptr || spi_open(spi, device.c_str(), 0U, speed_hz) < 0)
            {
                throw std::runtime_error("c-periphery spi_open failed");
            }
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureSpiLoop(
                "H3a_SPI_SingleTransfer",
                "c_periphery_spi",
                "transfer_" + speed_tag,
                sz,
                1U,
                run_warmup,
                run_iters,
                fd_delta,
                "v2.5.2_spi_transfer",
                [spi, &tx, &rx, sz](std::size_t) {
                    if (spi_transfer(
                            spi,
                            reinterpret_cast<const std::uint8_t*>(tx.data()),
                            reinterpret_cast<std::uint8_t*>(rx.data()),
                            sz
                        ) < 0)
                    {
                        throw std::runtime_error("c-periphery spi_transfer failed");
                    }
                    doNotOptimize(rx[0]);
                }
            ));
            spi_close(spi);
            spi_free(spi);
        }

        // 4. spidev_test_calloc (canonical kernel tools/spi/spidev_test.c calloc-per-transfer pattern)
        {
            const int fd_before = countOpenFDs();
            const int fd = openRawSpidev(device, speed_hz);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureSpiLoop(
                "H3a_SPI_SingleTransfer",
                "spidev_test_calloc",
                "transfer_" + speed_tag,
                sz,
                1U,
                run_warmup,
                run_iters,
                fd_delta,
                "kernel_spidev_test_calloc",
                [fd, &tx, &rx, sz](std::size_t) {
                    auto* tr = static_cast<struct spi_ioc_transfer*>(
                        std::calloc(1U, sizeof(struct spi_ioc_transfer))
                    );
                    if (tr == nullptr)
                    {
                        throw std::bad_alloc();
                    }
                    tr->tx_buf = reinterpret_cast<std::uintptr_t>(tx.data());
                    tr->rx_buf = reinterpret_cast<std::uintptr_t>(rx.data());
                    tr->len = static_cast<std::uint32_t>(sz);
                    const int rc = ::ioctl(fd, SPI_IOC_MESSAGE(1), tr);
                    std::free(tr);
                    if (rc < 0)
                    {
                        throw std::runtime_error("spidev_test_calloc ioctl failed");
                    }
                    doNotOptimize(rx[0]);
                }
            ));
            ::close(fd);
        }
    }
}

void runH3bAtomicBatch(
    const std::string& device,
    std::uint32_t speed_hz,
    std::size_t warmup,
    std::size_t iters
)
{
    constexpr std::size_t kSegBytes = 16U;
    const std::array<std::size_t, 4U> seg_counts { 2U, 4U, 8U, 16U };
    std::array<std::array<std::byte, kSegBytes>, 16U> tx_segs {};
    std::array<std::array<std::byte, kSegBytes>, 16U> rx_segs {};
    for (std::size_t i = 0U; i < 16U; ++i)
    {
        tx_segs[i].fill(static_cast<std::byte>(0x50U + i));
    }

    constexpr std::size_t kRounds = 4U;
    for (const std::size_t n : seg_counts)
    {
        const std::size_t total_bytes = n * kSegBytes;
        const std::size_t run_iters = std::max<std::size_t>(iters / 2U, 500U);
        const std::size_t per_round = std::max<std::size_t>(run_iters / kRounds, 1U);
        const std::size_t total_iters = per_round * kRounds;
        const std::size_t run_warmup = std::min<std::size_t>(warmup, per_round);
        const std::string op = "batch_" + std::to_string(n) + "x16B";
        const unsigned long req = mar::hal::details::spiMessageIoctl(n);

        struct BatchCase {
            std::string library;
            std::string note;
            int fd_delta { 0 };
            InterleavedAccum acc {};
            std::function<void(std::size_t, std::size_t, BatchCase&)> run_round;
        };

        auto exec_round = [](BatchCase& c, std::size_t w, std::size_t cnt, auto&& fn) {
            accumulateTimedRound(
                c.acc,
                w,
                cnt,
                [](std::size_t) {},
                [&fn](std::size_t i) {
                    fn(i);
                    return 0;
                },
                [](int) { return true; }
            );
        };

        std::array<BatchCase, 5U> cases { {
            BatchCase {
                "raw_spidev_batch",
                "1_ioctl_SPI_IOC_MESSAGE_N",
                0,
                {},
                [&](std::size_t w, std::size_t cnt, BatchCase& c) {
                    const int fd_before = countOpenFDs();
                    const int fd = openRawSpidev(device, speed_hz);
                    c.fd_delta = countOpenFDs() - fd_before;
                    exec_round(c, w, cnt, [fd, req, n, &tx_segs, &rx_segs](std::size_t) {
                        std::array<struct spi_ioc_transfer, 16U> raw {};
                        for (std::size_t i = 0U; i < n; ++i)
                        {
                            raw[i].tx_buf = reinterpret_cast<std::uintptr_t>(tx_segs[i].data());
                            raw[i].rx_buf = reinterpret_cast<std::uintptr_t>(rx_segs[i].data());
                            raw[i].len = static_cast<std::uint32_t>(kSegBytes);
                        }
                        if (::ioctl(fd, req, raw.data()) < 0)
                        {
                            throw std::runtime_error("raw batch ioctl failed");
                        }
                        doNotOptimize(rx_segs[0][0]);
                    });
                    ::close(fd);
                },
            },
            BatchCase {
                "miniAWARCH_spi_batch",
                "1_ioctl_inline_zero_heap",
                0,
                {},
                [&](std::size_t w, std::size_t cnt, BatchCase& c) {
                    const int fd_before = countOpenFDs();
                    mar::SPIOption opt {};
                    opt.max_speed_hz = speed_hz;
                    mar::SPI spi(device, opt);
                    c.fd_delta = countOpenFDs() - fd_before;
                    std::array<mar::SPITransfer, 16U> batch {};
                    for (std::size_t i = 0U; i < n; ++i)
                    {
                        batch[i] = mar::SPITransfer { tx_segs[i], rx_segs[i] };
                    }
                    exec_round(c, w, cnt, [&spi, &batch, n, &rx_segs](std::size_t) {
                        if (!spi.transferBatch(std::span<const mar::SPITransfer>(batch.data(), n)))
                        {
                            throw std::runtime_error("mar::SPI::transferBatch failed");
                        }
                        doNotOptimize(rx_segs[0][0]);
                    });
                },
            },
            BatchCase {
                "c_periphery_spi_batch",
                "v2.5.2_spi_transfer_advanced",
                0,
                {},
                [&](std::size_t w, std::size_t cnt, BatchCase& c) {
                    const int fd_before = countOpenFDs();
                    spi_t* spi = spi_new();
                    if (spi == nullptr || spi_open(spi, device.c_str(), 0U, speed_hz) < 0)
                    {
                        spi_free(spi);
                        throw std::runtime_error("c-periphery spi_open failed");
                    }
                    c.fd_delta = countOpenFDs() - fd_before;
                    std::array<spi_msg_t, 16U> msgs {};
                    for (std::size_t i = 0U; i < n; ++i)
                    {
                        msgs[i].txbuf = reinterpret_cast<const std::uint8_t*>(tx_segs[i].data());
                        msgs[i].rxbuf = reinterpret_cast<std::uint8_t*>(rx_segs[i].data());
                        msgs[i].len = kSegBytes;
                        msgs[i].deselect = false;
                        msgs[i].deselect_delay_us = 0U;
                        msgs[i].word_delay_us = 0U;
                    }
                    exec_round(c, w, cnt, [spi, &msgs, n, &rx_segs](std::size_t) {
                        if (spi_transfer_advanced(spi, msgs.data(), n) < 0)
                        {
                            throw std::runtime_error("c-periphery spi_transfer_advanced failed");
                        }
                        doNotOptimize(rx_segs[0][0]);
                    });
                    spi_close(spi);
                    spi_free(spi);
                },
            },
            BatchCase {
                "spidev_test_calloc_batch",
                "kernel_spidev_test_calloc_N",
                0,
                {},
                [&](std::size_t w, std::size_t cnt, BatchCase& c) {
                    const int fd_before = countOpenFDs();
                    const int fd = openRawSpidev(device, speed_hz);
                    c.fd_delta = countOpenFDs() - fd_before;
                    exec_round(c, w, cnt, [fd, req, n, &tx_segs, &rx_segs](std::size_t) {
                        auto* tr = static_cast<struct spi_ioc_transfer*>(
                            std::calloc(n, sizeof(struct spi_ioc_transfer))
                        );
                        if (tr == nullptr)
                        {
                            throw std::bad_alloc();
                        }
                        for (std::size_t i = 0U; i < n; ++i)
                        {
                            tr[i].tx_buf = reinterpret_cast<std::uintptr_t>(tx_segs[i].data());
                            tr[i].rx_buf = reinterpret_cast<std::uintptr_t>(rx_segs[i].data());
                            tr[i].len = static_cast<std::uint32_t>(kSegBytes);
                        }
                        const int rc = ::ioctl(fd, req, tr);
                        std::free(tr);
                        if (rc < 0)
                        {
                            throw std::runtime_error("spidev_test_calloc_batch failed");
                        }
                        doNotOptimize(rx_segs[0][0]);
                    });
                    ::close(fd);
                },
            },
            BatchCase {
                "miniAWARCH_spi_unbatched",
                "N_separate_ioctls",
                0,
                {},
                [&](std::size_t w, std::size_t cnt, BatchCase& c) {
                    const int fd_before = countOpenFDs();
                    mar::SPIOption opt {};
                    opt.max_speed_hz = speed_hz;
                    mar::SPI spi(device, opt);
                    c.fd_delta = countOpenFDs() - fd_before;
                    exec_round(c, w, cnt, [&spi, n, &tx_segs, &rx_segs](std::size_t) {
                        for (std::size_t i = 0U; i < n; ++i)
                        {
                            if (!spi.transfer(tx_segs[i], rx_segs[i]))
                            {
                                throw std::runtime_error("unbatched transfer failed");
                            }
                        }
                        doNotOptimize(rx_segs[0][0]);
                    });
                },
            },
        } };

        for (auto& c : cases)
        {
            bench::preTouchSamples(c.acc.samples, total_iters);
        }

        runAlternatingRounds(cases, kRounds, [run_warmup, per_round](std::size_t r, BatchCase& c) {
            const std::size_t w = (r == 0U) ? run_warmup : std::min<std::size_t>(run_warmup, 32U);
            c.run_round(w, per_round, c);
        });

        for (auto& c : cases)
        {
            HalCsvRow row {};
            row.scenario = "H3b_SPI_Batch";
            row.peripheral = "SPI";
            row.library = c.library;
            row.operation = op;
            row.param_size = total_bytes;
            row.param_count = n;
            row.stats = bench::computeStats(c.acc.samples, c.acc.elapsed_ns);
            row.alloc = c.acc.alloc;
            row.fd_delta = c.fd_delta;
            row.ru = c.acc.ru;
            row.errors = c.acc.errors;
            row.note = c.note;
            printHalCsvRow(row);
        }
    }
}

void runH3cPaced1kHzImu(
    const std::string& device,
    std::uint32_t speed_hz,
    std::size_t count,
    bool use_fifo
)
{
    mar::SPIOption opt {};
    opt.max_speed_hz = speed_hz;
    const int fd_before = countOpenFDs();
    mar::SPI spi(device, opt);
    const int fd_delta = countOpenFDs() - fd_before;

    const std::array<std::byte, 1U> cmd { std::byte { 0x9FU } };
    std::array<std::byte, 14U> imu_rx {};
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, count);

    mar::PeriodicTimer timer(mar::Duration::fromMilliseconds(1));
    for (std::size_t i = 0U; i < 100U; ++i)
    {
        (void)timer.wait();
        if (!spi.writeThenRead(cmd, imu_rx))
        {
            throw std::runtime_error("warmup writeThenRead failed");
        }
    }

    const std::uint64_t missed_before = timer.missedTickCount();
    const bench::RusageSnap ru_start = bench::readRusage();
    const std::uint64_t t_total_0 = bench::nowNs();
    AllocScope alloc_scope;
    for (std::size_t i = 0U; i < count; ++i)
    {
        (void)timer.wait();
        const std::uint64_t s0 = bench::nowNs();
        if (!spi.writeThenRead(cmd, imu_rx))
        {
            throw std::runtime_error("writeThenRead failed");
        }
        const std::uint64_t s1 = bench::nowNs();
        doNotOptimize(imu_rx[0]);
        samples.push_back(s1 - s0);
    }
    const AllocSnap alloc = alloc_scope.stop();
    const std::uint64_t t_total_1 = bench::nowNs();
    const bench::RusageSnap ru_end = bench::readRusage();
    const std::uint64_t missed = timer.missedTickCount() - missed_before;

    HalCsvRow row {};
    row.scenario = "H3c_SPI_Paced1kHz_IMU";
    row.peripheral = "SPI";
    row.library = "miniAWARCH_spi";
    row.operation = "writeThenRead_1B_14B_1kHz";
    row.param_size = 15U;
    row.param_count = 2U;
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
        const bool use_fifo = bench::hal::hasArg(argc, argv, "--fifo");
        if (use_fifo)
        {
            bench::hal::enableSchedFifoOrThrow(50);
        }
        bench::hal::warmUpCpuFreq(250ULL);
        const std::string device =
            bench::hal::argString(argc, argv, "--device", "/dev/spidev0.0");
        const std::uint32_t speed_hz = static_cast<std::uint32_t>(
            bench::hal::argU64(argc, argv, "--speed-hz", 10'000'000U)
        );
        const std::size_t warmup =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--warmup", 200U));
        const std::size_t iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--iters", 2000U));
        const std::size_t paced_count =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--paced-count", 1000U));

        runH3aSingleTransfer(device, speed_hz, warmup, iters);
        runH3bAtomicBatch(device, speed_hz, warmup, iters);
        runH3cPaced1kHzImu(device, speed_hz, paced_count, use_fifo);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "bench_h3_spi ERROR: " << e.what() << "\n";
        return 1;
    }
    catch (...)
    {
        std::cerr << "bench_h3_spi ERROR: unknown exception\n";
        return 1;
    }
}
