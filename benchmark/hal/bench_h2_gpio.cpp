#include "hal_common.hpp"

#include "miniawarch/hal/gpio.hpp"

extern "C" {
#include "gpio.h"
#include <gpiod.h>
}
#include <gpiod.hpp>

#include <algorithm>
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <linux/gpio.h>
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
using bench::hal::countOpenFDs;
using bench::hal::doNotOptimize;
using bench::hal::printHalCsvRow;

int openRawGpioV2(
    const std::string& chip_path,
    std::span<const std::uint32_t> offsets,
    bool output,
    bool active_low = false
)
{
    const int chip_fd = ::open(chip_path.c_str(), O_RDWR | O_CLOEXEC);
    if (chip_fd < 0)
    {
        throw std::runtime_error("raw open(" + chip_path + ") failed: " + std::strerror(errno));
    }
    struct gpio_v2_line_request req {};
    req.num_lines = static_cast<std::uint32_t>(offsets.size());
    for (std::size_t i = 0U; i < offsets.size(); ++i)
    {
        req.offsets[i] = offsets[i];
    }
    std::strcpy(req.consumer, "bench_raw_v2");
    req.config.flags = output ? GPIO_V2_LINE_FLAG_OUTPUT : GPIO_V2_LINE_FLAG_INPUT;
    if (active_low)
    {
        req.config.flags |= GPIO_V2_LINE_FLAG_ACTIVE_LOW;
    }
    if (output)
    {
        const std::uint64_t mask = (offsets.size() >= 64U) ? ~0ULL : ((1ULL << offsets.size()) - 1ULL);
        req.config.num_attrs = 1U;
        req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
        req.config.attrs[0].attr.values = 0ULL;
        req.config.attrs[0].mask = mask;
    }
    const int rc = ::ioctl(chip_fd, GPIO_V2_GET_LINE_IOCTL, &req);
    const int err = errno;
    ::close(chip_fd);
    if (rc != 0 || req.fd < 0)
    {
        throw std::runtime_error(
            "raw GPIO_V2_GET_LINE_IOCTL failed: " + std::string(std::strerror(err))
        );
    }
    return req.fd;
}

struct gpiod_line_request* openLibgpiodC(
    const std::string& chip_path,
    std::span<const std::uint32_t> offsets,
    bool output
)
{
    struct gpiod_chip* chip = gpiod_chip_open(chip_path.c_str());
    if (chip == nullptr)
    {
        throw std::runtime_error("gpiod_chip_open failed");
    }
    struct gpiod_line_settings* settings = gpiod_line_settings_new();
    struct gpiod_line_config* line_cfg = gpiod_line_config_new();
    struct gpiod_request_config* req_cfg = gpiod_request_config_new();
    gpiod_line_settings_set_direction(
        settings,
        output ? GPIOD_LINE_DIRECTION_OUTPUT : GPIOD_LINE_DIRECTION_INPUT
    );
    if (output)
    {
        gpiod_line_settings_set_output_value(settings, GPIOD_LINE_VALUE_INACTIVE);
    }
    gpiod_request_config_set_consumer(req_cfg, "bench_gpiod_c");
    std::array<unsigned int, 64U> offs {};
    if (offsets.size() > offs.size())
    {
        gpiod_request_config_free(req_cfg);
        gpiod_line_config_free(line_cfg);
        gpiod_line_settings_free(settings);
        gpiod_chip_close(chip);
        throw std::runtime_error("openLibgpiodC: offsets exceed 64");
    }
    for (std::size_t i = 0U; i < offsets.size(); ++i)
    {
        offs[i] = static_cast<unsigned int>(offsets[i]);
    }
    if (gpiod_line_config_add_line_settings(line_cfg, offs.data(), offsets.size(), settings) != 0)
    {
        gpiod_request_config_free(req_cfg);
        gpiod_line_config_free(line_cfg);
        gpiod_line_settings_free(settings);
        gpiod_chip_close(chip);
        throw std::runtime_error("gpiod_line_config_add_line_settings failed");
    }
    struct gpiod_line_request* req = gpiod_chip_request_lines(chip, req_cfg, line_cfg);
    gpiod_request_config_free(req_cfg);
    gpiod_line_config_free(line_cfg);
    gpiod_line_settings_free(settings);
    gpiod_chip_close(chip);
    if (req == nullptr)
    {
        throw std::runtime_error("gpiod_chip_request_lines failed");
    }
    return req;
}

gpiod::line_request openLibgpiodCxx(
    const std::string& chip_path,
    std::span<const std::uint32_t> offsets,
    bool output
)
{
    gpiod::chip chip(chip_path);
    gpiod::line_settings settings;
    settings.set_direction(output ? gpiod::line::direction::OUTPUT : gpiod::line::direction::INPUT);
    if (output)
    {
        settings.set_output_value(gpiod::line::value::INACTIVE);
    }
    gpiod::line_config line_cfg;
    if (offsets.size() == 1U)
    {
        line_cfg.add_line_settings(gpiod::line::offset(offsets[0]), settings);
    }
    else
    {
        gpiod::line::offsets offs;
        offs.reserve(offsets.size());
        for (const std::uint32_t o : offsets)
        {
            offs.push_back(o);
        }
        line_cfg.add_line_settings(offs, settings);
    }
    return chip.prepare_request()
        .set_consumer("bench_gpiod_cxx")
        .set_line_config(line_cfg)
        .do_request();
}

void verifyLinesSafeUnused(
    const std::string& chip_path,
    std::span<const std::uint32_t> offsets,
    bool require_input_initial
)
{
    for (const std::uint32_t off : offsets)
    {
        const mar::GPIOLineInfo info = mar::queryGPIOLineInfo(chip_path, off);
        if (info.used)
        {
            throw std::runtime_error(
                "Refusing to touch in-use GPIO line " + std::to_string(off) + " (" + info.name
                + ", consumer=" + info.consumer + ")"
            );
        }
        if (require_input_initial && info.direction != mar::GPIODirection::Input)
        {
            throw std::runtime_error(
                "Refusing output test on line " + std::to_string(off) + " (" + info.name
                + ") which is not currently Input"
            );
        }
    }
}

template<typename Fn>
HalCsvRow measureLoop(
    const std::string& scenario,
    const std::string& library,
    const std::string& operation,
    std::size_t line_count,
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
    row.peripheral = "GPIO";
    row.library = library;
    row.operation = operation;
    row.param_size = 0U;
    row.param_count = line_count;
    row.stats = bench::computeStats(samples, t_total_1 - t_total_0);
    row.alloc = alloc;
    row.fd_delta = fd_delta;
    row.ru = bench::diffRusage(ru_start, ru_end);
    row.errors = 0U;
    row.note = note;
    return row;
}

void runH2aGetValues(
    const std::string& chip_path,
    const std::vector<std::uint32_t>& all_lines,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::array<std::size_t, 4U> widths { 1U, 4U, 8U, 16U };
    for (const std::size_t n : widths)
    {
        if (n > all_lines.size())
        {
            continue;
        }
        const std::span<const std::uint32_t> offs(all_lines.data(), n);
        const std::uint64_t mask = (n >= 64U) ? ~0ULL : ((1ULL << n) - 1ULL);
        const std::string op = (n == 1U) ? "get_value_1" : ("get_values_" + std::to_string(n));

        // 1. raw_gpio_v2
        {
            const int fd_before = countOpenFDs();
            const int fd = openRawGpioV2(chip_path, offs, false);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureLoop(
                "H2a_GPIO_GetValues",
                "raw_gpio_v2",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "1_ioctl_GET_VALUES",
                [fd, mask](std::size_t) {
                    struct gpio_v2_line_values vals {};
                    vals.mask = mask;
                    if (::ioctl(fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &vals) != 0)
                    {
                        throw std::runtime_error("raw GET_VALUES failed");
                    }
                    doNotOptimize(vals.bits);
                }
            ));
            ::close(fd);
        }

        // 2. miniAWARCH_gpio
        {
            const int fd_before = countOpenFDs();
            mar::GPIOOption opt {};
            opt.direction = mar::GPIODirection::Input;
            mar::GPIO gpio(chip_path, offs, opt);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureLoop(
                "H2a_GPIO_GetValues",
                "miniAWARCH_gpio",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "1_ioctl_zero_heap",
                [&gpio, mask, n](std::size_t) {
                    if (n == 1U)
                    {
                        const auto v = gpio.getValue(0U);
                        if (!v.has_value())
                        {
                            throw std::runtime_error("mar::GPIO::getValue failed");
                        }
                        doNotOptimize(*v);
                    }
                    else
                    {
                        std::uint64_t bits = 0ULL;
                        if (!gpio.getValues(bits, mask))
                        {
                            throw std::runtime_error("mar::GPIO::getValues failed");
                        }
                        doNotOptimize(bits);
                    }
                }
            ));
        }

        // 3. libgpiod_c (v2.3.2)
        {
            const int fd_before = countOpenFDs();
            struct gpiod_line_request* req = openLibgpiodC(chip_path, offs, false);
            const int fd_delta = countOpenFDs() - fd_before;
            std::vector<enum gpiod_line_value> vals(n, GPIOD_LINE_VALUE_INACTIVE);
            const unsigned int first_off = offs[0];
            printHalCsvRow(measureLoop(
                "H2a_GPIO_GetValues",
                "libgpiod_c",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "v2.3.2_C_1_ioctl",
                [req, &vals, n, first_off](std::size_t) {
                    if (n == 1U)
                    {
                        const auto v = gpiod_line_request_get_value(req, first_off);
                        if (v == GPIOD_LINE_VALUE_ERROR)
                        {
                            throw std::runtime_error("gpiod_line_request_get_value failed");
                        }
                        doNotOptimize(v);
                    }
                    else
                    {
                        if (gpiod_line_request_get_values(req, vals.data()) != 0)
                        {
                            throw std::runtime_error("gpiod_line_request_get_values failed");
                        }
                        doNotOptimize(vals[0]);
                    }
                }
            ));
            gpiod_line_request_release(req);
        }

        // 4. libgpiod_cxx (v2.3.2 pre-allocated buffer overload)
        {
            const int fd_before = countOpenFDs();
            gpiod::line_request req = openLibgpiodCxx(chip_path, offs, false);
            const int fd_delta = countOpenFDs() - fd_before;
            gpiod::line::values vals(n, gpiod::line::value::INACTIVE);
            const gpiod::line::offset first_off = offs[0];
            printHalCsvRow(measureLoop(
                "H2a_GPIO_GetValues",
                "libgpiod_cxx_prealloc",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "v2.3.2_CXX_buf_overload",
                [&req, &vals, n, first_off](std::size_t) {
                    if (n == 1U)
                    {
                        const auto v = req.get_value(first_off);
                        doNotOptimize(v);
                    }
                    else
                    {
                        req.get_values(vals);
                        doNotOptimize(vals[0]);
                    }
                }
            ));
        }

        // 5. libgpiod_cxx (v2.3.2 idiomatic returning vector, for N > 1)
        if (n > 1U)
        {
            const int fd_before = countOpenFDs();
            gpiod::line_request req = openLibgpiodCxx(chip_path, offs, false);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureLoop(
                "H2a_GPIO_GetValues",
                "libgpiod_cxx_vec",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "v2.3.2_CXX_return_vector",
                [&req](std::size_t) {
                    const auto v = req.get_values();
                    doNotOptimize(v[0]);
                }
            ));
        }

        // 6. c_periphery_gpio (v2.5.2, 1 line per handle => N ioctls, 2N FDs)
        {
            const int fd_before = countOpenFDs();
            std::vector<gpio_t*> handles;
            handles.reserve(n);
            for (const std::uint32_t off : offs)
            {
                gpio_t* g = gpio_new();
                if (g == nullptr || gpio_open(g, chip_path.c_str(), off, GPIO_DIR_IN) < 0)
                {
                    for (gpio_t* h : handles)
                    {
                        gpio_close(h);
                        gpio_free(h);
                    }
                    if (g != nullptr)
                    {
                        gpio_free(g);
                    }
                    throw std::runtime_error("c-periphery gpio_open failed");
                }
                handles.push_back(g);
            }
            const int fd_delta = countOpenFDs() - fd_before;

            printHalCsvRow(measureLoop(
                "H2a_GPIO_GetValues",
                "c_periphery_gpio",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "v2.5.2_single_line_N_ioctls",
                [&handles](std::size_t) {
                    std::uint64_t acc = 0ULL;
                    for (std::size_t i = 0U; i < handles.size(); ++i)
                    {
                        bool v = false;
                        if (gpio_read(handles[i], &v) < 0)
                        {
                            throw std::runtime_error("c-periphery gpio_read failed");
                        }
                        if (v)
                        {
                            acc |= (1ULL << i);
                        }
                    }
                    doNotOptimize(acc);
                }
            ));

            for (gpio_t* h : handles)
            {
                gpio_close(h);
                gpio_free(h);
            }
        }
    }
}

void restoreLinesToInput(const std::string& chip_path, std::span<const std::uint32_t> offs) noexcept
{
    try
    {
        mar::GPIOOption in_opt {};
        in_opt.direction = mar::GPIODirection::Input;
        mar::GPIO g(chip_path, offs, in_opt);
        g.close();
    }
    catch (const std::exception& e)
    {
        std::fprintf(
            stderr,
            "bench_h2_gpio WARNING: failed to restore GPIO lines on %s to input: %s\n",
            chip_path.c_str(),
            e.what()
        );
    }
    catch (...)
    {
        std::fprintf(
            stderr,
            "bench_h2_gpio WARNING: failed to restore GPIO lines on %s to input: unknown error\n",
            chip_path.c_str()
        );
    }
}

void runH2bSetValues(
    const std::string& chip_path,
    const std::vector<std::uint32_t>& out_lines,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::array<std::size_t, 3U> widths { 1U, 4U, 8U };
    for (const std::size_t n : widths)
    {
        if (n > out_lines.size())
        {
            continue;
        }
        const std::span<const std::uint32_t> offs(out_lines.data(), n);
        const std::uint64_t mask = (n >= 64U) ? ~0ULL : ((1ULL << n) - 1ULL);
        const std::string op = (n == 1U) ? "set_value_1" : ("set_values_" + std::to_string(n));

        // 1. raw_gpio_v2
        {
            const int fd_before = countOpenFDs();
            const int fd = openRawGpioV2(chip_path, offs, true);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureLoop(
                "H2b_GPIO_SetValues",
                "raw_gpio_v2",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "1_ioctl_SET_VALUES",
                [fd, mask](std::size_t i) {
                    struct gpio_v2_line_values vals {};
                    vals.mask = mask;
                    vals.bits = (i & 1U) ? mask : 0ULL;
                    if (::ioctl(fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &vals) != 0)
                    {
                        throw std::runtime_error("raw SET_VALUES failed");
                    }
                }
            ));
            ::close(fd);
            restoreLinesToInput(chip_path, offs);
        }

        // 2. miniAWARCH_gpio
        {
            const int fd_before = countOpenFDs();
            mar::GPIOOption opt {};
            opt.direction = mar::GPIODirection::Output;
            opt.initial_values = 0ULL;
            mar::GPIO gpio(chip_path, offs, opt);
            const int fd_delta = countOpenFDs() - fd_before;
            printHalCsvRow(measureLoop(
                "H2b_GPIO_SetValues",
                "miniAWARCH_gpio",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "1_ioctl_atomic_zero_heap",
                [&gpio, mask, n](std::size_t i) {
                    if (n == 1U)
                    {
                        if (!gpio.setValue((i & 1U) != 0U, 0U))
                        {
                            throw std::runtime_error("mar::GPIO::setValue failed");
                        }
                    }
                    else
                    {
                        if (!gpio.setValues((i & 1U) ? mask : 0ULL, mask))
                        {
                            throw std::runtime_error("mar::GPIO::setValues failed");
                        }
                    }
                }
            ));
            mar::GPIOOption in_opt {};
            in_opt.direction = mar::GPIODirection::Input;
            gpio.setConfig(in_opt);
        }

        // 3. libgpiod_c
        {
            const int fd_before = countOpenFDs();
            struct gpiod_line_request* req = openLibgpiodC(chip_path, offs, true);
            const int fd_delta = countOpenFDs() - fd_before;
            std::vector<enum gpiod_line_value> hi(n, GPIOD_LINE_VALUE_ACTIVE);
            std::vector<enum gpiod_line_value> lo(n, GPIOD_LINE_VALUE_INACTIVE);
            const unsigned int first_off = offs[0];
            printHalCsvRow(measureLoop(
                "H2b_GPIO_SetValues",
                "libgpiod_c",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "v2.3.2_C_1_ioctl_atomic",
                [req, &hi, &lo, n, first_off](std::size_t i) {
                    if (n == 1U)
                    {
                        if (gpiod_line_request_set_value(
                                req,
                                first_off,
                                (i & 1U) ? GPIOD_LINE_VALUE_ACTIVE : GPIOD_LINE_VALUE_INACTIVE
                            ) != 0)
                        {
                            throw std::runtime_error("gpiod_line_request_set_value failed");
                        }
                    }
                    else
                    {
                        if (gpiod_line_request_set_values(req, (i & 1U) ? hi.data() : lo.data()) != 0)
                        {
                            throw std::runtime_error("gpiod_line_request_set_values failed");
                        }
                    }
                }
            ));
            gpiod_line_request_release(req);
            restoreLinesToInput(chip_path, offs);
        }

        // 4. libgpiod_cxx
        {
            const int fd_before = countOpenFDs();
            gpiod::line_request req = openLibgpiodCxx(chip_path, offs, true);
            const int fd_delta = countOpenFDs() - fd_before;
            gpiod::line::values hi(n, gpiod::line::value::ACTIVE);
            gpiod::line::values lo(n, gpiod::line::value::INACTIVE);
            const gpiod::line::offset first_off = offs[0];
            printHalCsvRow(measureLoop(
                "H2b_GPIO_SetValues",
                "libgpiod_cxx",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "v2.3.2_CXX_1_ioctl_atomic",
                [&req, &hi, &lo, n, first_off](std::size_t i) {
                    if (n == 1U)
                    {
                        req.set_value(
                            first_off,
                            (i & 1U) ? gpiod::line::value::ACTIVE : gpiod::line::value::INACTIVE
                        );
                    }
                    else
                    {
                        req.set_values((i & 1U) ? hi : lo);
                    }
                }
            ));
            req.release();
            restoreLinesToInput(chip_path, offs);
        }

        // 5. c_periphery_gpio (N separate handles & ioctls, non-atomic)
        {
            const int fd_before = countOpenFDs();
            std::vector<gpio_t*> handles;
            handles.reserve(n);
            for (const std::uint32_t off : offs)
            {
                gpio_t* g = gpio_new();
                if (g == nullptr || gpio_open(g, chip_path.c_str(), off, GPIO_DIR_OUT_LOW) < 0)
                {
                    for (gpio_t* h : handles)
                    {
                        gpio_close(h);
                        gpio_free(h);
                    }
                    if (g != nullptr)
                    {
                        gpio_free(g);
                    }
                    throw std::runtime_error("c-periphery gpio_open(OUT_LOW) failed");
                }
                handles.push_back(g);
            }
            const int fd_delta = countOpenFDs() - fd_before;

            printHalCsvRow(measureLoop(
                "H2b_GPIO_SetValues",
                "c_periphery_gpio",
                op,
                n,
                warmup,
                iters,
                fd_delta,
                "v2.5.2_N_ioctls_non_atomic",
                [&handles](std::size_t i) {
                    const bool v = (i & 1U) != 0U;
                    for (gpio_t* h : handles)
                    {
                        if (gpio_write(h, v) < 0)
                        {
                            throw std::runtime_error("c-periphery gpio_write failed");
                        }
                    }
                }
            ));

            for (gpio_t* h : handles)
            {
                gpio_close(h);
                gpio_free(h);
            }
            restoreLinesToInput(chip_path, offs);
        }
    }
}

void runH2cReconfigure(
    const std::string& chip_path,
    std::uint32_t offset,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::array<std::uint32_t, 1U> offs { offset };

    // 1. raw_gpio_v2 (SET_CONFIG ioctl)
    {
        const int fd_before = countOpenFDs();
        const int fd = openRawGpioV2(chip_path, offs, false);
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measureLoop(
            "H2c_GPIO_Reconfigure",
            "raw_gpio_v2",
            "reconfigure_active_low",
            1U,
            warmup,
            iters,
            fd_delta,
            "in_place_SET_CONFIG_IOCTL",
            [fd](std::size_t i) {
                struct gpio_v2_line_config cfg {};
                cfg.flags = GPIO_V2_LINE_FLAG_INPUT
                    | ((i & 1U) ? GPIO_V2_LINE_FLAG_ACTIVE_LOW : 0ULL);
                if (::ioctl(fd, GPIO_V2_LINE_SET_CONFIG_IOCTL, &cfg) != 0)
                {
                    throw std::runtime_error("raw SET_CONFIG failed");
                }
            }
        ));
        ::close(fd);
    }

    // 2. miniAWARCH_gpio (setConfig in-place)
    {
        const int fd_before = countOpenFDs();
        mar::GPIOOption opt_norm {};
        opt_norm.direction = mar::GPIODirection::Input;
        opt_norm.active_low = false;
        mar::GPIOOption opt_inv = opt_norm;
        opt_inv.active_low = true;

        mar::GPIO gpio(chip_path, offset, opt_norm);
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measureLoop(
            "H2c_GPIO_Reconfigure",
            "miniAWARCH_gpio",
            "reconfigure_active_low",
            1U,
            warmup,
            iters,
            fd_delta,
            "in_place_setConfig_zero_heap",
            [&gpio, &opt_norm, &opt_inv](std::size_t i) {
                gpio.setConfig((i & 1U) ? opt_inv : opt_norm);
            }
        ));
    }

    // 3. libgpiod_c (gpiod_line_request_reconfigure_lines)
    {
        const int fd_before = countOpenFDs();
        struct gpiod_line_request* req = openLibgpiodC(chip_path, offs, false);
        const int fd_delta = countOpenFDs() - fd_before;

        struct gpiod_line_settings* s_norm = gpiod_line_settings_new();
        gpiod_line_settings_set_direction(s_norm, GPIOD_LINE_DIRECTION_INPUT);
        gpiod_line_settings_set_active_low(s_norm, false);
        struct gpiod_line_settings* s_inv = gpiod_line_settings_new();
        gpiod_line_settings_set_direction(s_inv, GPIOD_LINE_DIRECTION_INPUT);
        gpiod_line_settings_set_active_low(s_inv, true);

        const unsigned int off = offset;
        struct gpiod_line_config* cfg_norm = gpiod_line_config_new();
        gpiod_line_config_add_line_settings(cfg_norm, &off, 1U, s_norm);
        struct gpiod_line_config* cfg_inv = gpiod_line_config_new();
        gpiod_line_config_add_line_settings(cfg_inv, &off, 1U, s_inv);

        printHalCsvRow(measureLoop(
            "H2c_GPIO_Reconfigure",
            "libgpiod_c",
            "reconfigure_active_low",
            1U,
            warmup,
            iters,
            fd_delta,
            "v2.3.2_in_place_reconfigure",
            [req, cfg_norm, cfg_inv](std::size_t i) {
                if (gpiod_line_request_reconfigure_lines(req, (i & 1U) ? cfg_inv : cfg_norm) != 0)
                {
                    throw std::runtime_error("gpiod_line_request_reconfigure_lines failed");
                }
            }
        ));
        gpiod_line_config_free(cfg_inv);
        gpiod_line_config_free(cfg_norm);
        gpiod_line_settings_free(s_inv);
        gpiod_line_settings_free(s_norm);
        gpiod_line_request_release(req);
    }

    // 4. libgpiod_cxx (reconfigure_lines)
    {
        const int fd_before = countOpenFDs();
        gpiod::line_request req = openLibgpiodCxx(chip_path, offs, false);
        const int fd_delta = countOpenFDs() - fd_before;

        gpiod::line_settings s_norm;
        s_norm.set_direction(gpiod::line::direction::INPUT).set_active_low(false);
        gpiod::line_settings s_inv;
        s_inv.set_direction(gpiod::line::direction::INPUT).set_active_low(true);

        gpiod::line_config cfg_norm;
        cfg_norm.add_line_settings(offset, s_norm);
        gpiod::line_config cfg_inv;
        cfg_inv.add_line_settings(offset, s_inv);

        printHalCsvRow(measureLoop(
            "H2c_GPIO_Reconfigure",
            "libgpiod_cxx",
            "reconfigure_active_low",
            1U,
            warmup,
            iters,
            fd_delta,
            "v2.3.2_CXX_in_place_reconfigure",
            [&req, &cfg_norm, &cfg_inv](std::size_t i) {
                req.reconfigure_lines((i & 1U) ? cfg_inv : cfg_norm);
            }
        ));
    }

    // 5. c_periphery_gpio (closes & reopens line fd per gpio_set_inverted!)
    {
        const int fd_before = countOpenFDs();
        gpio_t* g = gpio_new();
        if (g == nullptr || gpio_open(g, chip_path.c_str(), offset, GPIO_DIR_IN) < 0)
        {
            throw std::runtime_error("c-periphery gpio_open failed");
        }
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measureLoop(
            "H2c_GPIO_Reconfigure",
            "c_periphery_gpio",
            "reconfigure_active_low",
            1U,
            warmup,
            iters,
            fd_delta,
            "v2.5.2_close_and_reopen_fd",
            [g](std::size_t i) {
                if (gpio_set_inverted(g, (i & 1U) != 0U) < 0)
                {
                    throw std::runtime_error("c-periphery gpio_set_inverted failed");
                }
            }
        ));
        gpio_close(g);
        gpio_free(g);
    }
}

void runH2dLineInfoAndLifecycle(
    const std::string& chip_path,
    std::uint32_t offset,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::array<std::uint32_t, 1U> offs { offset };

    // LineRequest open + close cycle (warthog618 BenchmarkLineRequest equivalent)
    printHalCsvRow(measureLoop(
        "H2d_GPIO_Lifecycle",
        "miniAWARCH_gpio",
        "request_open_close",
        1U,
        warmup / 5U,
        iters / 5U,
        1,
        "1_fd_closed_chip_immediately",
        [&chip_path, offset](std::size_t) {
            mar::GPIOOption opt {};
            opt.direction = mar::GPIODirection::Input;
            mar::GPIO g(chip_path, offset, opt);
            doNotOptimize(g.getFD());
        }
    ));

    printHalCsvRow(measureLoop(
        "H2d_GPIO_Lifecycle",
        "libgpiod_c",
        "request_open_close",
        1U,
        warmup / 5U,
        iters / 5U,
        1,
        "v2.3.2_C_request_release",
        [&chip_path, offs](std::size_t) {
            struct gpiod_line_request* req = openLibgpiodC(chip_path, offs, false);
            doNotOptimize(req);
            gpiod_line_request_release(req);
        }
    ));

    printHalCsvRow(measureLoop(
        "H2d_GPIO_Lifecycle",
        "libgpiod_cxx",
        "request_open_close",
        1U,
        warmup / 5U,
        iters / 5U,
        1,
        "v2.3.2_CXX_request_release",
        [&chip_path, offs](std::size_t) {
            gpiod::line_request req = openLibgpiodCxx(chip_path, offs, false);
            doNotOptimize(req.fd());
        }
    ));

    printHalCsvRow(measureLoop(
        "H2d_GPIO_Lifecycle",
        "c_periphery_gpio",
        "request_open_close",
        1U,
        warmup / 5U,
        iters / 5U,
        2,
        "v2.5.2_holds_chip_and_line_fd",
        [&chip_path, offset](std::size_t) {
            gpio_t* g = gpio_new();
            if (g == nullptr || gpio_open(g, chip_path.c_str(), offset, GPIO_DIR_IN) < 0)
            {
                throw std::runtime_error("c-periphery lifecycle gpio_open failed");
            }
            doNotOptimize(gpio_fd(g));
            gpio_close(g);
            gpio_free(g);
        }
    ));
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        bench::pinToCore(0);
        bench::hal::warmUpCpuFreq(250ULL);
        const std::string chip_path =
            bench::hal::argString(argc, argv, "--chip", "/dev/gpiochip0");
        const std::string lines_csv = bench::hal::argString(
            argc,
            argv,
            "--lines",
            "144,105,106,85,41,43,96,98,50,51,52,53,112,113,122,123"
        );
        const std::string out_lines_csv = bench::hal::argString(
            argc,
            argv,
            "--output-lines",
            "144,105,106,85,41,43,96,98"
        );
        const bool allow_output = bench::hal::hasArg(argc, argv, "--allow-output");
        const std::size_t warmup =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--warmup", 500U));
        const std::size_t iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--iters", 10000U));
        const std::size_t reconfig_iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--reconfig-iters", 2000U));

        const std::vector<std::uint32_t> lines = bench::hal::parseU32List(lines_csv);
        if (lines.empty())
        {
            throw std::runtime_error("No GPIO line offsets provided");
        }
        verifyLinesSafeUnused(chip_path, lines, false);

        runH2aGetValues(chip_path, lines, warmup, iters);
        if (allow_output)
        {
            const std::vector<std::uint32_t> out_lines = bench::hal::parseU32List(out_lines_csv);
            verifyLinesSafeUnused(chip_path, out_lines, true);
            runH2bSetValues(chip_path, out_lines, warmup, iters);
        }
        runH2cReconfigure(chip_path, lines[0], warmup / 2U, reconfig_iters);
        runH2dLineInfoAndLifecycle(chip_path, lines[0], warmup, reconfig_iters);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "bench_h2_gpio ERROR: " << e.what() << "\n";
        return 1;
    }
    catch (...)
    {
        std::cerr << "bench_h2_gpio ERROR: unknown exception\n";
        return 1;
    }
}
