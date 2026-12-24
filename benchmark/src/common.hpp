#pragma once

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <sched.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/resource.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>
#include <vector>

namespace bench {

inline std::string scratchDir()
{
    if (const char* env = std::getenv("BENCH_SCRATCH_DIR"); env != nullptr && env[0] != '\0')
    {
        return std::string(env);
    }
    return "/work/.tmp/benchmark";
}

inline std::uint64_t nowNs() noexcept
{
    struct timespec ts {};
    ::clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL
        + static_cast<std::uint64_t>(ts.tv_nsec);
}

inline int numCpus() noexcept
{
    long n = ::sysconf(_SC_NPROCESSORS_ONLN);
    return (n > 0) ? static_cast<int>(n) : 1;
}

inline int pinToCore(int requested_core) noexcept
{
    const int n = numCpus();
    const int core = ((requested_core % n) + n) % n;
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(core, &set);
    if (::sched_setaffinity(0, sizeof(set), &set) != 0)
    {
        return -1;
    }
    return core;
}

inline std::vector<std::size_t> fanoutCountsForHost()
{
    const int ncpus = numCpus();
    const std::size_t max_subs = (ncpus > 1) ? static_cast<std::size_t>(ncpus - 1) : 1U;
    const std::vector<std::size_t> candidates { 1U, 2U, 4U, 5U, 8U };
    std::vector<std::size_t> out;
    for (std::size_t c: candidates)
    {
        if (c <= max_subs)
        {
            out.push_back(c);
        }
    }
    if (out.empty())
    {
        out.push_back(1U);
    }
    return out;
}

inline void cpuPause() noexcept
{
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    asm volatile("yield" ::: "memory");
#else
    std::atomic_signal_fence(std::memory_order_seq_cst);
#endif
}

struct alignas(64) PaddedAtomicU64 {
    std::atomic<std::uint64_t> value { 0 };
};

struct RusageSnap {
    long minflt { 0 };
    long majflt { 0 };
    long nvcsw { 0 };
    long nivcsw { 0 };
};

inline RusageSnap readRusage() noexcept
{
    struct rusage ru {};
    ::getrusage(RUSAGE_SELF, &ru);
    return { ru.ru_minflt, ru.ru_majflt, ru.ru_nvcsw, ru.ru_nivcsw };
}

inline RusageSnap diffRusage(RusageSnap start, RusageSnap end) noexcept
{
    return {
        end.minflt - start.minflt,
        end.majflt - start.majflt,
        end.nvcsw - start.nvcsw,
        end.nivcsw - start.nivcsw,
    };
}

inline void writeRusageFile(const std::string& path, RusageSnap snap)
{
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs.is_open())
    {
        throw std::runtime_error("Failed to open rusage metrics file: " + path);
    }
    ofs << snap.minflt << " " << snap.majflt << " " << snap.nvcsw << " " << snap.nivcsw << "\n";
}

inline RusageSnap readRusageFile(const std::string& path)
{
    RusageSnap snap {};
    std::ifstream ifs(path);
    if (ifs.is_open())
    {
        ifs >> snap.minflt >> snap.majflt >> snap.nvcsw >> snap.nivcsw;
    }
    ::unlink(path.c_str());
    return snap;
}

inline void preTouchSamples(std::vector<std::uint64_t>& vec, std::size_t count)
{
    vec.assign(count, 1ULL);
    if (!vec.empty())
    {
        auto* p = vec.data();
        for (std::size_t i = 0; i < count; i += 512U)
        {
            static_cast<volatile std::uint64_t&>(p[i]) = 1ULL;
        }
        static_cast<volatile std::uint64_t&>(p[count - 1U]) = 1ULL;
    }
    vec.clear();
}

struct MemFootprint {
    std::uint64_t pss_kb { 0 };
    std::uint64_t rss_kb { 0 };
};

inline MemFootprint readProcessMem(pid_t pid)
{
    MemFootprint mf {};
    const std::string path = "/proc/" + std::to_string(pid) + "/smaps_rollup";
    std::ifstream ifs(path);
    if (!ifs.is_open())
    {
        return mf;
    }
    std::string line;
    while (std::getline(ifs, line))
    {
        if (line.rfind("Pss:", 0) == 0)
        {
            std::istringstream iss(line.substr(4));
            iss >> mf.pss_kb;
        }
        else if (line.rfind("Rss:", 0) == 0)
        {
            std::istringstream iss(line.substr(4));
            iss >> mf.rss_kb;
        }
    }
    return mf;
}

struct Stats {
    std::size_t count { 0 };
    double min_ns { 0.0 };
    double p50_ns { 0.0 };
    double p95_ns { 0.0 };
    double p99_ns { 0.0 };
    double p999_ns { 0.0 };
    double max_ns { 0.0 };
    double mean_ns { 0.0 };
    double throughput_msg_s { 0.0 };
};

inline double percentile(const std::vector<std::uint64_t>& sorted, double p) noexcept
{
    if (sorted.empty())
    {
        return 0.0;
    }
    const double idx = p * static_cast<double>(sorted.size() - 1U);
    const std::size_t lo = static_cast<std::size_t>(idx);
    const std::size_t hi = std::min(lo + 1U, sorted.size() - 1U);
    const double frac = idx - static_cast<double>(lo);
    return static_cast<double>(sorted[lo]) * (1.0 - frac)
        + static_cast<double>(sorted[hi]) * frac;
}

// Compute exact unfiltered order statistics from the complete sample set
inline Stats computeStats(
    std::vector<std::uint64_t>& samples,
    std::uint64_t total_elapsed_ns,
    std::size_t throughput_count_override = 0U
)
{
    Stats s {};
    s.count = samples.size();
    if (samples.empty())
    {
        return s;
    }
    std::sort(samples.begin(), samples.end());
    s.min_ns = static_cast<double>(samples.front());
    s.p50_ns = percentile(samples, 0.50);
    s.p95_ns = percentile(samples, 0.95);
    s.p99_ns = percentile(samples, 0.99);
    s.p999_ns = percentile(samples, 0.999);
    s.max_ns = static_cast<double>(samples.back());
    double sum = 0.0;
    for (std::uint64_t v: samples)
    {
        sum += static_cast<double>(v);
    }
    s.mean_ns = sum / static_cast<double>(samples.size());
    if (total_elapsed_ns > 0ULL)
    {
        const double sec = static_cast<double>(total_elapsed_ns) / 1e9;
        const std::size_t tp_n = (throughput_count_override > 0U)
            ? throughput_count_override
            : samples.size();
        s.throughput_msg_s = static_cast<double>(tp_n) / sec;
    }
    return s;
}

struct CsvRow {
    std::string scenario;
    std::string transport;
    std::string mode;
    std::size_t payload_bytes { 0 };
    std::size_t subscribers { 1 };
    Stats stats {};
    std::uint64_t dropped { 0 };
    std::uint64_t missed { 0 };
    std::uint64_t missed_ticks { 0 };
    RusageSnap pub_ru {};
    RusageSnap sub_ru {};
    std::uint64_t agg_pss_kb { 0 };
    std::uint64_t agg_rss_kb { 0 };
    std::string backend_note;
};

inline void printCsvRow(const CsvRow& r)
{
    std::cout << "CSV,"
              << r.scenario << ","
              << r.transport << ","
              << r.mode << ","
              << r.payload_bytes << ","
              << r.subscribers << ","
              << r.stats.count << ","
              << std::fixed << std::setprecision(1)
              << r.stats.min_ns << ","
              << r.stats.p50_ns << ","
              << r.stats.p95_ns << ","
              << r.stats.p99_ns << ","
              << r.stats.p999_ns << ","
              << r.stats.max_ns << ","
              << r.stats.mean_ns << ","
              << std::setprecision(2)
              << r.stats.throughput_msg_s << ","
              << r.dropped << ","
              << r.missed << ","
              << r.missed_ticks << ","
              << r.pub_ru.minflt << ","
              << r.pub_ru.majflt << ","
              << r.sub_ru.minflt << ","
              << r.sub_ru.majflt << ","
              << r.pub_ru.nvcsw << ","
              << r.pub_ru.nivcsw << ","
              << r.sub_ru.nvcsw << ","
              << r.sub_ru.nivcsw << ","
              << r.agg_pss_kb << ","
              << r.agg_rss_kb << ","
              << r.backend_note << "\n"
              << std::flush;
}

inline pid_t spawnSelf(const std::string& exe_path, const std::vector<std::string>& args)
{
    std::vector<char*> argv;
    argv.reserve(args.size() + 2U);
    argv.push_back(const_cast<char*>(exe_path.c_str()));
    for (const auto& a: args)
    {
        argv.push_back(const_cast<char*>(a.c_str()));
    }
    argv.push_back(nullptr);

    pid_t pid = ::fork();
    if (pid < 0)
    {
        throw std::runtime_error(std::string("fork failed: ") + std::strerror(errno));
    }
    if (pid == 0)
    {
        ::execv(exe_path.c_str(), argv.data());
        std::fprintf(stderr, "execv(%s) failed: %s\n", exe_path.c_str(), std::strerror(errno));
        ::_exit(127);
    }
    return pid;
}

inline void checkChildAlive(pid_t pid, const char* label)
{
    int status = 0;
    const pid_t ret = ::waitpid(pid, &status, WNOHANG);
    if (ret < 0)
    {
        if (errno == EINTR)
        {
            return;
        }
        throw std::runtime_error(std::string(label) + ": waitpid(WNOHANG) failed");
    }
    if (ret == pid)
    {
        if (WIFEXITED(status))
        {
            throw std::runtime_error(
                std::string(label) + ": child exited unexpectedly with code "
                + std::to_string(WEXITSTATUS(status))
            );
        }
        if (WIFSIGNALED(status))
        {
            throw std::runtime_error(
                std::string(label) + ": child killed by signal "
                + std::to_string(WTERMSIG(status))
            );
        }
        throw std::runtime_error(std::string(label) + ": child terminated unexpectedly");
    }
}

inline void waitChildOrThrow(pid_t pid, const char* label)
{
    int status = 0;
    while (::waitpid(pid, &status, 0) < 0)
    {
        if (errno == EINTR)
        {
            continue;
        }
        throw std::runtime_error(std::string(label) + ": waitpid failed");
    }
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
    {
        throw std::runtime_error(
            std::string(label) + ": child exited abnormally (status=" + std::to_string(status)
            + ", exit=" + std::to_string(WIFEXITED(status) ? WEXITSTATUS(status) : -1) + ")"
        );
    }
}

template<std::size_t N>
struct alignas(8) PodPayload {
    static_assert(N >= 16U, "PodPayload requires at least 16 bytes");
    std::uint64_t seq { 0 };
    std::uint64_t send_ns { 0 };
    std::uint8_t data[N - 16U] {};
};

template<>
struct alignas(8) PodPayload<16U> {
    std::uint64_t seq { 0 };
    std::uint64_t send_ns { 0 };
};

} // namespace bench
