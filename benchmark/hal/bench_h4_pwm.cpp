#include "hal_common.hpp"

#include "miniawarch/hal/pwm.hpp"
#include "miniawarch/osal/time.hpp"

extern "C" {
#include "pwm.h"
}

#include <charconv>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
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

void verifySafePwmChip(std::uint32_t chip)
{
    namespace fs = std::filesystem;
    const fs::path chip_dir = fs::path("/sys/class/pwm") / ("pwmchip" + std::to_string(chip));
    if (!fs::exists(chip_dir))
    {
        throw std::runtime_error("PWM chip does not exist: " + chip_dir.string());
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
            const std::string name = entry.path().filename().string();
            if (name.find("pwm-fan") != std::string::npos)
            {
                throw std::runtime_error("Refusing cooling-fan PWM chip: " + dev_str);
            }
        }
    }
}

void ensureUnexported(std::uint32_t chip, std::uint32_t channel) noexcept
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

struct RawSysfsPwm {
    std::uint32_t chip { 0U };
    std::uint32_t channel { 0U };
    int period_fd { -1 };
    int duty_fd { -1 };
    int enable_fd { -1 };
    bool exported { false };

    RawSysfsPwm(std::uint32_t c, std::uint32_t ch, std::int64_t period_ns, std::int64_t duty_ns)
        : chip(c), channel(ch)
    {
        const std::string chip_dir = "/sys/class/pwm/pwmchip" + std::to_string(c);
        const std::string ch_dir = chip_dir + "/pwm" + std::to_string(ch);
        if (::access(ch_dir.c_str(), F_OK) != 0)
        {
            const int exp_fd = ::open((chip_dir + "/export").c_str(), O_WRONLY | O_CLOEXEC);
            if (exp_fd < 0)
            {
                throw std::runtime_error("raw pwm export open failed");
            }
            const std::string s = std::to_string(ch) + "\n";
            if (::write(exp_fd, s.data(), s.size()) < 0 && errno != EBUSY)
            {
                ::close(exp_fd);
                throw std::runtime_error("raw pwm export write failed");
            }
            ::close(exp_fd);
            exported = true;
            for (int i = 0; i < 200; ++i)
            {
                if (::access((ch_dir + "/period").c_str(), R_OK | W_OK) == 0
                    && ::access((ch_dir + "/duty_cycle").c_str(), R_OK | W_OK) == 0
                    && ::access((ch_dir + "/enable").c_str(), R_OK | W_OK) == 0)
                {
                    break;
                }
                mar::osal::sleepFor(mar::Duration::fromMilliseconds(1));
            }
        }
        period_fd = ::open((ch_dir + "/period").c_str(), O_RDWR | O_CLOEXEC);
        duty_fd = ::open((ch_dir + "/duty_cycle").c_str(), O_RDWR | O_CLOEXEC);
        enable_fd = ::open((ch_dir + "/enable").c_str(), O_RDWR | O_CLOEXEC);
        if (period_fd < 0 || duty_fd < 0 || enable_fd < 0)
        {
            closeAll();
            throw std::runtime_error("raw pwm attribute open failed");
        }
        writeInt(period_fd, period_ns);
        writeInt(duty_fd, duty_ns);
        writeInt(enable_fd, 0LL);
    }

    ~RawSysfsPwm() noexcept
    {
        closeAll();
    }

    RawSysfsPwm(const RawSysfsPwm&) = delete;
    RawSysfsPwm& operator=(const RawSysfsPwm&) = delete;

    static void writeInt(int fd, std::int64_t val)
    {
        char buf[32];
        const auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf) - 1U, val);
        if (ec != std::errc {})
        {
            throw std::runtime_error("to_chars failed");
        }
        *ptr = '\n';
        const std::size_t len = static_cast<std::size_t>((ptr - buf) + 1);
        const ssize_t n = ::pwrite(fd, buf, len, 0);
        if (n != static_cast<ssize_t>(len))
        {
            throw std::runtime_error(
                std::string("raw pwm pwrite failed: ") + std::strerror(errno)
            );
        }
    }

    static std::int64_t readInt(int fd)
    {
        char buf[48];
        const ssize_t n = ::pread(fd, buf, sizeof(buf) - 1U, 0);
        if (n <= 0)
        {
            throw std::runtime_error("raw pwm pread failed");
        }
        std::size_t len = static_cast<std::size_t>(n);
        while (len > 0U && (buf[len - 1U] == '\n' || buf[len - 1U] == '\r'))
        {
            --len;
        }
        std::int64_t v = 0LL;
        const auto [ptr, ec] = std::from_chars(buf, buf + len, v);
        if (ec != std::errc {} || ptr != buf + len)
        {
            throw std::runtime_error("raw pwm from_chars failed");
        }
        return v;
    }

    void closeAll() noexcept
    {
        if (enable_fd >= 0)
        {
            (void)::close(enable_fd);
            enable_fd = -1;
        }
        if (duty_fd >= 0)
        {
            (void)::close(duty_fd);
            duty_fd = -1;
        }
        if (period_fd >= 0)
        {
            (void)::close(period_fd);
            period_fd = -1;
        }
        if (exported)
        {
            ensureUnexported(chip, channel);
            exported = false;
        }
    }
};

template<typename Fn>
HalCsvRow measurePwmLoop(
    const std::string& scenario,
    const std::string& library,
    const std::string& operation,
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
    row.peripheral = "PWM";
    row.library = library;
    row.operation = operation;
    row.param_size = 0U;
    row.param_count = 1U;
    row.stats = bench::computeStats(samples, t_total_1 - t_total_0);
    row.alloc = alloc;
    row.fd_delta = fd_delta;
    row.ru = bench::diffRusage(ru_start, ru_end);
    row.errors = 0U;
    row.note = note;
    return row;
}

void runH4aDutyUpdate(
    std::uint32_t chip,
    std::uint32_t channel,
    std::size_t warmup,
    std::size_t iters
)
{
    constexpr std::int64_t kPeriodNs = 20'000'000LL; // 50 Hz servo/ESC period
    auto duty_for_iter = [](std::size_t i) noexcept -> std::int64_t {
        return 1'000'000LL + static_cast<std::int64_t>((i % 1000U) * 1'000U);
    };

    // 1. raw_pwm_pwrite
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        RawSysfsPwm raw(chip, channel, kPeriodNs, 1'500'000LL);
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measurePwmLoop(
            "H4a_PWM_DutyUpdate",
            "raw_pwm_pwrite",
            "set_duty_ns",
            warmup,
            iters,
            fd_delta,
            "persistent_fd_pwrite_1_syscall",
            [&raw, &duty_for_iter](std::size_t i) {
                RawSysfsPwm::writeInt(raw.duty_fd, duty_for_iter(i));
            }
        ));
    }

    // 2. miniAWARCH_pwm (setDutyCycle & setDutyRatio)
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        mar::PWMOption opt {};
        opt.period = mar::Duration::fromNanoseconds(kPeriodNs);
        opt.duty_cycle = mar::Duration::fromMicroseconds(1'500);
        opt.enabled = false;
        opt.disable_on_close = true;
        opt.unexport_on_close = true;
        mar::PWM pwm(chip, channel, opt);
        const int fd_delta = countOpenFDs() - fd_before;

        printHalCsvRow(measurePwmLoop(
            "H4a_PWM_DutyUpdate",
            "miniAWARCH_pwm",
            "set_duty_ns",
            warmup,
            iters,
            fd_delta,
            "persistent_fd_to_chars_pwrite",
            [&pwm, &duty_for_iter](std::size_t i) {
                if (!pwm.setDutyCycle(mar::Duration::fromNanoseconds(duty_for_iter(i))))
                {
                    throw std::runtime_error("mar::PWM::setDutyCycle failed");
                }
            }
        ));

        printHalCsvRow(measurePwmLoop(
            "H4a_PWM_DutyUpdate",
            "miniAWARCH_pwm",
            "set_duty_ratio",
            warmup,
            iters,
            fd_delta,
            "persistent_fd_ratio_pwrite",
            [&pwm](std::size_t i) {
                const double r = 0.05 + 0.05 * (static_cast<double>(i % 1000U) / 1000.0);
                if (!pwm.setDutyRatio(r))
                {
                    throw std::runtime_error("mar::PWM::setDutyRatio failed");
                }
            }
        ));
    }

    // 3. c_periphery_pwm (v2.5.2 open+write+close per update!)
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        pwm_t* p = pwm_new();
        if (p == nullptr || pwm_open(p, chip, channel) < 0)
        {
            throw std::runtime_error("c-periphery pwm_open failed");
        }
        if (pwm_set_period_ns(p, static_cast<std::uint64_t>(kPeriodNs)) < 0
            || pwm_set_duty_cycle_ns(p, 1'500'000ULL) < 0)
        {
            pwm_close(p);
            pwm_free(p);
            throw std::runtime_error("c-periphery pwm init failed");
        }
        const int fd_delta = countOpenFDs() - fd_before;

        printHalCsvRow(measurePwmLoop(
            "H4a_PWM_DutyUpdate",
            "c_periphery_pwm",
            "set_duty_ns",
            warmup,
            iters,
            fd_delta,
            "v2.5.2_open_write_close_per_tick",
            [p, &duty_for_iter](std::size_t i) {
                if (pwm_set_duty_cycle_ns(p, static_cast<std::uint64_t>(duty_for_iter(i))) < 0)
                {
                    throw std::runtime_error("c-periphery pwm_set_duty_cycle_ns failed");
                }
            }
        ));

        printHalCsvRow(measurePwmLoop(
            "H4a_PWM_DutyUpdate",
            "c_periphery_pwm",
            "set_duty_ratio",
            warmup,
            iters,
            fd_delta,
            "v2.5.2_open_write_close_ratio",
            [p](std::size_t i) {
                const double r = 0.05 + 0.05 * (static_cast<double>(i % 1000U) / 1000.0);
                if (pwm_set_duty_cycle(p, r) < 0)
                {
                    throw std::runtime_error("c-periphery pwm_set_duty_cycle failed");
                }
            }
        ));

        pwm_close(p);
        pwm_free(p);
    }

    // 4. naive_pwm_ofstream (C++ std::ofstream open+write+close anti-pattern)
    ensureUnexported(chip, channel);
    {
        RawSysfsPwm keeper(chip, channel, kPeriodNs, 1'500'000LL);
        const std::string duty_path = "/sys/class/pwm/pwmchip" + std::to_string(chip) + "/pwm"
            + std::to_string(channel) + "/duty_cycle";
        printHalCsvRow(measurePwmLoop(
            "H4a_PWM_DutyUpdate",
            "naive_pwm_ofstream",
            "set_duty_ns",
            warmup,
            iters,
            0,
            "std_ofstream_open_write_close",
            [&duty_path, &duty_for_iter](std::size_t i) {
                std::ofstream ofs(duty_path);
                if (!ofs.is_open())
                {
                    throw std::runtime_error("ofstream open duty_cycle failed");
                }
                ofs << duty_for_iter(i) << '\n';
                ofs.close();
                if (!ofs)
                {
                    throw std::runtime_error("ofstream write duty_cycle failed");
                }
            }
        ));
    }
}

void runH4bPeriodAndDuty(
    std::uint32_t chip,
    std::uint32_t channel,
    std::size_t warmup,
    std::size_t iters
)
{
    constexpr std::int64_t kLongPeriod = 20'000'000LL;
    constexpr std::int64_t kLongDuty = 10'000'000LL;
    constexpr std::int64_t kShortPeriod = 2'000'000LL;
    constexpr std::int64_t kShortDuty = 1'000'000LL;

    // 1. raw_pwm_pwrite
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        RawSysfsPwm raw(chip, channel, kLongPeriod, kLongDuty);
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measurePwmLoop(
            "H4b_PWM_PeriodAndDuty",
            "raw_pwm_pwrite",
            "period_and_duty_ordered",
            warmup,
            iters,
            fd_delta,
            "2_pwrite_shrink_grow_safe",
            [&raw](std::size_t i) {
                if ((i & 1U) == 0U)
                {
                    RawSysfsPwm::writeInt(raw.duty_fd, kShortDuty);
                    RawSysfsPwm::writeInt(raw.period_fd, kShortPeriod);
                }
                else
                {
                    RawSysfsPwm::writeInt(raw.period_fd, kLongPeriod);
                    RawSysfsPwm::writeInt(raw.duty_fd, kLongDuty);
                }
            }
        ));
    }

    // 2. miniAWARCH_pwm
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        mar::PWMOption opt {};
        opt.period = mar::Duration::fromNanoseconds(kLongPeriod);
        opt.duty_cycle = mar::Duration::fromNanoseconds(kLongDuty);
        opt.enabled = false;
        opt.disable_on_close = true;
        opt.unexport_on_close = true;
        mar::PWM pwm(chip, channel, opt);
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measurePwmLoop(
            "H4b_PWM_PeriodAndDuty",
            "miniAWARCH_pwm",
            "period_and_duty_ordered",
            warmup,
            iters,
            fd_delta,
            "setPeriodAndDuty_auto_order",
            [&pwm](std::size_t i) {
                const bool shrink = (i & 1U) == 0U;
                if (!pwm.setPeriodAndDuty(
                        mar::Duration::fromNanoseconds(shrink ? kShortPeriod : kLongPeriod),
                        mar::Duration::fromNanoseconds(shrink ? kShortDuty : kLongDuty)
                    ))
                {
                    throw std::runtime_error("mar::PWM::setPeriodAndDuty failed");
                }
            }
        ));
    }

    // 3. c_periphery_pwm
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        pwm_t* p = pwm_new();
        if (p == nullptr || pwm_open(p, chip, channel) < 0
            || pwm_set_period_ns(p, kLongPeriod) < 0 || pwm_set_duty_cycle_ns(p, kLongDuty) < 0)
        {
            throw std::runtime_error("c-periphery pwm init failed");
        }
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measurePwmLoop(
            "H4b_PWM_PeriodAndDuty",
            "c_periphery_pwm",
            "period_and_duty_ordered",
            warmup,
            iters,
            fd_delta,
            "v2.5.2_6_syscalls_per_update",
            [p](std::size_t i) {
                if ((i & 1U) == 0U)
                {
                    if (pwm_set_duty_cycle_ns(p, kShortDuty) < 0
                        || pwm_set_period_ns(p, kShortPeriod) < 0)
                    {
                        throw std::runtime_error("c-periphery shrink failed");
                    }
                }
                else
                {
                    if (pwm_set_period_ns(p, kLongPeriod) < 0
                        || pwm_set_duty_cycle_ns(p, kLongDuty) < 0)
                    {
                        throw std::runtime_error("c-periphery grow failed");
                    }
                }
            }
        ));
        pwm_close(p);
        pwm_free(p);
    }
}

void runH4cReadback(
    std::uint32_t chip,
    std::uint32_t channel,
    std::size_t warmup,
    std::size_t iters
)
{
    constexpr std::int64_t kPeriodNs = 20'000'000LL;

    // 1. raw_pwm_pread
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        RawSysfsPwm raw(chip, channel, kPeriodNs, 1'500'000LL);
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measurePwmLoop(
            "H4c_PWM_Readback",
            "raw_pwm_pread",
            "get_duty_ns",
            warmup,
            iters,
            fd_delta,
            "persistent_fd_pread",
            [&raw](std::size_t) {
                const auto v = RawSysfsPwm::readInt(raw.duty_fd);
                doNotOptimize(v);
            }
        ));
    }

    // 2. miniAWARCH_pwm
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        mar::PWMOption opt {};
        opt.period = mar::Duration::fromNanoseconds(kPeriodNs);
        opt.duty_cycle = mar::Duration::fromMicroseconds(1'500);
        opt.enabled = false;
        opt.disable_on_close = true;
        opt.unexport_on_close = true;
        mar::PWM pwm(chip, channel, opt);
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measurePwmLoop(
            "H4c_PWM_Readback",
            "miniAWARCH_pwm",
            "get_duty_ns",
            warmup,
            iters,
            fd_delta,
            "persistent_fd_pread_from_chars",
            [&pwm](std::size_t) {
                const auto v = pwm.getDutyCycle();
                if (!v.has_value())
                {
                    throw std::runtime_error("mar::PWM::getDutyCycle failed");
                }
                doNotOptimize(*v);
            }
        ));
    }

    // 3. c_periphery_pwm
    ensureUnexported(chip, channel);
    {
        const int fd_before = countOpenFDs();
        pwm_t* p = pwm_new();
        if (p == nullptr || pwm_open(p, chip, channel) < 0
            || pwm_set_period_ns(p, kPeriodNs) < 0 || pwm_set_duty_cycle_ns(p, 1'500'000ULL) < 0)
        {
            throw std::runtime_error("c-periphery readback init failed");
        }
        const int fd_delta = countOpenFDs() - fd_before;
        printHalCsvRow(measurePwmLoop(
            "H4c_PWM_Readback",
            "c_periphery_pwm",
            "get_duty_ns",
            warmup,
            iters,
            fd_delta,
            "v2.5.2_open_read_close",
            [p](std::size_t) {
                std::uint64_t v = 0ULL;
                if (pwm_get_duty_cycle_ns(p, &v) < 0)
                {
                    throw std::runtime_error("c-periphery pwm_get_duty_cycle_ns failed");
                }
                doNotOptimize(v);
            }
        ));
        pwm_close(p);
        pwm_free(p);
    }
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        bench::pinToCore(0);
        bench::hal::warmUpCpuFreq(250ULL);
        const std::uint32_t chip =
            static_cast<std::uint32_t>(bench::hal::argU64(argc, argv, "--chip", 0U));
        const std::uint32_t channel =
            static_cast<std::uint32_t>(bench::hal::argU64(argc, argv, "--channel", 0U));
        const std::size_t warmup =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--warmup", 500U));
        const std::size_t iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--iters", 10000U));
        const std::size_t joint_iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--joint-iters", 2000U));
        const std::size_t read_iters =
            static_cast<std::size_t>(bench::hal::argU64(argc, argv, "--read-iters", 5000U));

        verifySafePwmChip(chip);
        runH4aDutyUpdate(chip, channel, warmup, iters);
        runH4bPeriodAndDuty(chip, channel, warmup / 2U, joint_iters);
        runH4cReadback(chip, channel, warmup / 2U, read_iters);
        ensureUnexported(chip, channel);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::cerr << "bench_h4_pwm ERROR: " << e.what() << "\n";
        return 1;
    }
    catch (...)
    {
        std::cerr << "bench_h4_pwm ERROR: unknown exception\n";
        return 1;
    }
}
