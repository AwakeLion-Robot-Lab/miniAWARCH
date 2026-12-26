#pragma once

#include "common.hpp"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <iostream>
#include <iterator>
#include <malloc.h>
#include <new>
#include <set>
#include <signal.h>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <type_traits>
#include <unistd.h>
#include <utility>
#include <vector>

namespace bench::mem {

using bench::ChildReaper;
using bench::ensureDirectories;
using bench::isChildAlive;
using bench::waitPidRetry;

inline constexpr std::size_t kSampleCapacity = 16384U;
inline constexpr std::size_t kDriftWindow = 3276U;

inline std::string argString(int argc, char** argv, std::string_view key, std::string fallback = {})
{
    for (int i = 1; i < argc; ++i)
    {
        if (std::string_view(argv[i]) == key)
        {
            if (i + 1 >= argc)
            {
                throw std::runtime_error("missing value for " + std::string(key));
            }
            return argv[i + 1];
        }
    }
    return fallback;
}

inline std::uint64_t argU64(int argc, char** argv, std::string_view key, std::uint64_t fallback)
{
    const std::string raw = argString(argc, argv, key);
    if (raw.empty())
    {
        return fallback;
    }
    if (!std::isdigit(static_cast<unsigned char>(raw[0])))
    {
        throw std::runtime_error("invalid unsigned integer for " + std::string(key) + ": " + raw);
    }
    std::size_t pos = 0U;
    const auto val = std::stoull(raw, &pos);
    if (pos != raw.size())
    {
        throw std::runtime_error("invalid unsigned integer for " + std::string(key) + ": " + raw);
    }
    return static_cast<std::uint64_t>(val);
}

inline double argDouble(int argc, char** argv, std::string_view key, double fallback)
{
    const std::string raw = argString(argc, argv, key);
    if (raw.empty())
    {
        return fallback;
    }
    std::size_t pos = 0U;
    const double val = std::stod(raw, &pos);
    if (pos != raw.size() || !std::isfinite(val))
    {
        throw std::runtime_error("invalid float for " + std::string(key) + ": " + raw);
    }
    return val;
}

inline bool hasArg(int argc, char** argv, std::string_view key) noexcept
{
    for (int i = 1; i < argc; ++i)
    {
        if (std::string_view(argv[i]) == key)
        {
            return true;
        }
    }
    return false;
}

inline std::string readHandshakeCommand()
{
    std::string line;
    if (!std::getline(std::cin, line))
    {
        throw std::runtime_error("handshake stdin closed unexpectedly");
    }
    if (!line.empty() && line.back() == '\r')
    {
        line.pop_back();
    }
    return line;
}

inline void expectHandshakeCommand(std::string_view expected)
{
    const std::string line = readHandshakeCommand();
    if (line != expected)
    {
        throw std::runtime_error("expected handshake " + std::string(expected) + ", got: " + line);
    }
}

inline bool awaitGoOrStop(bool handshake)
{
    if (!handshake)
    {
        return true;
    }
    const std::string cmd = readHandshakeCommand();
    if (cmd == "GO")
    {
        return true;
    }
    if (cmd == "STOP")
    {
        return false;
    }
    throw std::runtime_error("expected GO or STOP, got: " + cmd);
}

inline void waitForStart(
    const std::atomic<std::uint64_t>& start_flag,
    const std::atomic<std::uint64_t>& stop_flag,
    bool spin = true
) noexcept
{
    while (start_flag.load(std::memory_order_acquire) == 0U
           && stop_flag.load(std::memory_order_acquire) == 0U)
    {
        if (spin)
        {
            bench::cpuPause();
        }
        else
        {
            ::usleep(500);
        }
    }
}

inline void waitForStop(const std::atomic<std::uint64_t>& stop_flag) noexcept
{
    while (stop_flag.load(std::memory_order_acquire) == 0U)
    {
        ::usleep(1000);
    }
}

inline std::string formatPidList(const std::vector<pid_t>& pids)
{
    std::string out;
    for (std::size_t i = 0; i < pids.size(); ++i)
    {
        if (i != 0U)
        {
            out.push_back(',');
        }
        out += std::to_string(pids[i]);
    }
    return out;
}

template<typename T>
class CoordMapping {
    static_assert(
        std::is_trivially_destructible_v<T>,
        "CoordMapping requires trivially destructible T"
    );

public:
    CoordMapping() = default;
    CoordMapping(const CoordMapping&) = delete;
    CoordMapping& operator=(const CoordMapping&) = delete;

    CoordMapping(CoordMapping&& other) noexcept
        : ptr_(std::exchange(other.ptr_, nullptr)),
          path_(std::move(other.path_)),
          owner_(std::exchange(other.owner_, false))
    {
    }

    CoordMapping& operator=(CoordMapping&& other) noexcept
    {
        if (this != &other)
        {
            reset();
            ptr_ = std::exchange(other.ptr_, nullptr);
            path_ = std::move(other.path_);
            owner_ = std::exchange(other.owner_, false);
        }
        return *this;
    }

    ~CoordMapping()
    {
        reset();
    }

    static CoordMapping create(const std::string& path)
    {
        bench::ensureParentDirectory(path);
        ::unlink(path.c_str());
        const int fd = ::open(path.c_str(), O_CREAT | O_EXCL | O_RDWR | O_CLOEXEC, 0600);
        if (fd < 0)
        {
            throw std::runtime_error("coord open(" + path + ") failed: " + std::strerror(errno));
        }
        if (::ftruncate(fd, static_cast<off_t>(sizeof(T))) != 0)
        {
            const int err = errno;
            ::close(fd);
            ::unlink(path.c_str());
            throw std::runtime_error("coord ftruncate failed: " + std::string(std::strerror(err)));
        }
        void* addr = ::mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        const int mmap_err = errno;
        ::close(fd);
        if (addr == MAP_FAILED)
        {
            ::unlink(path.c_str());
            throw std::runtime_error("coord mmap failed: " + std::string(std::strerror(mmap_err)));
        }
        std::memset(addr, 0, sizeof(T));
        T* typed = new (addr) T();
        return CoordMapping(typed, path, true);
    }

    static CoordMapping open(const std::string& path)
    {
        const int fd = ::open(path.c_str(), O_RDWR | O_CLOEXEC, 0600);
        if (fd < 0)
        {
            throw std::runtime_error(
                "coord child open(" + path + ") failed: " + std::strerror(errno)
            );
        }
        struct stat st {};
        if (::fstat(fd, &st) != 0)
        {
            const int err = errno;
            ::close(fd);
            throw std::runtime_error(
                "coord child fstat(" + path + ") failed: " + std::strerror(err)
            );
        }
        if (st.st_size < static_cast<off_t>(sizeof(T)))
        {
            ::close(fd);
            throw std::runtime_error("coord mapping size too small: " + path);
        }
        void* addr = ::mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        const int mmap_err = errno;
        ::close(fd);
        if (addr == MAP_FAILED)
        {
            throw std::runtime_error(
                "coord child mmap failed: " + std::string(std::strerror(mmap_err))
            );
        }
        return CoordMapping(static_cast<T*>(addr), path, false);
    }

    T* get() const noexcept
    {
        return ptr_;
    }

    T* operator->() const noexcept
    {
        return ptr_;
    }

    T& operator*() const noexcept
    {
        return *ptr_;
    }

    void reset() noexcept
    {
        if (ptr_ != nullptr)
        {
            ::munmap(ptr_, sizeof(T));
            ptr_ = nullptr;
        }
        if (owner_ && !path_.empty())
        {
            ::unlink(path_.c_str());
            owner_ = false;
        }
    }

private:
    CoordMapping(T* ptr, std::string path, bool owner) noexcept
        : ptr_(ptr), path_(std::move(path)), owner_(owner)
    {
    }

    T* ptr_ { nullptr };
    std::string path_;
    bool owner_ { false };
};

struct ProcessMetrics {
    std::uint64_t minflt { 0 };
    std::uint64_t majflt { 0 };
    std::uint64_t uordblks_kb { 0 };
    std::uint64_t arena_kb { 0 };
};

inline ProcessMetrics captureProcessMetrics(const bench::RusageSnap& before) noexcept
{
    ProcessMetrics out {};
    const auto delta = bench::diffRusage(before, bench::readRusage());
    out.minflt = static_cast<std::uint64_t>(std::max<long>(0, delta.minflt));
    out.majflt = static_cast<std::uint64_t>(std::max<long>(0, delta.majflt));
    const auto mi = mallinfo2();
    out.uordblks_kb = mi.uordblks / 1024U;
    out.arena_kb = (mi.arena + mi.hblkhd) / 1024U;
    return out;
}

struct LatencySummary {
    std::uint64_t p50_ns { 0 };
    std::uint64_t p99_ns { 0 };
    std::uint64_t p999_ns { 0 };
    std::uint64_t max_ns { 0 };
    std::uint64_t p99_first_ns { 0 };
    std::uint64_t p99_last_ns { 0 };
};

class LatencyRecorder {
public:
    explicit LatencyRecorder(
        std::size_t capacity = kSampleCapacity,
        std::size_t drift_window = kDriftWindow
    )
        : capacity_(capacity), drift_window_(drift_window)
    {
        if (capacity_ == 0U || drift_window_ == 0U)
        {
            throw std::invalid_argument("LatencyRecorder capacity and drift_window must be > 0");
        }
        bench::preTouchSamples(all_, capacity_);
        bench::preTouchSamples(first_, drift_window_);
        bench::preTouchSamples(last_, drift_window_);
    }

    void record(std::uint64_t latency_ns) noexcept
    {
        if (latency_ns > max_ns_)
        {
            max_ns_ = latency_ns;
        }
        if (all_.size() < capacity_)
        {
            all_.push_back(latency_ns);
        }
        else
        {
            all_[total_ % capacity_] = latency_ns;
        }
        if (first_.size() < drift_window_)
        {
            first_.push_back(latency_ns);
        }
        if (last_.size() < drift_window_)
        {
            last_.push_back(latency_ns);
        }
        else
        {
            last_[total_ % drift_window_] = latency_ns;
        }
        ++total_;
    }

    std::uint64_t count() const noexcept
    {
        return total_;
    }

    LatencySummary summarize()
    {
        LatencySummary out {};
        if (all_.empty())
        {
            return out;
        }
        std::sort(all_.begin(), all_.end());
        out.p50_ns = static_cast<std::uint64_t>(std::llround(bench::percentile(all_, 0.50)));
        out.p99_ns = static_cast<std::uint64_t>(std::llround(bench::percentile(all_, 0.99)));
        out.p999_ns = static_cast<std::uint64_t>(std::llround(bench::percentile(all_, 0.999)));
        out.max_ns = max_ns_;
        if (!first_.empty())
        {
            std::sort(first_.begin(), first_.end());
            out.p99_first_ns = static_cast<std::uint64_t>(
                std::llround(bench::percentile(first_, 0.99))
            );
        }
        if (!last_.empty())
        {
            std::sort(last_.begin(), last_.end());
            out.p99_last_ns = static_cast<std::uint64_t>(
                std::llround(bench::percentile(last_, 0.99))
            );
        }
        return out;
    }

private:
    std::size_t capacity_;
    std::size_t drift_window_;
    std::uint64_t total_ { 0 };
    std::uint64_t max_ns_ { 0 };
    std::vector<std::uint64_t> all_;
    std::vector<std::uint64_t> first_;
    std::vector<std::uint64_t> last_;
};

inline void pauseUntil(
    std::uint64_t deadline,
    const std::atomic<std::uint64_t>* stop_flag = nullptr
) noexcept
{
    while (stop_flag == nullptr || stop_flag->load(std::memory_order_acquire) == 0U)
    {
        const std::uint64_t now = bench::nowNs();
        if (now >= deadline)
        {
            break;
        }
        const std::uint64_t left = deadline - now;
        if (left > 2'000'000ULL)
        {
            const std::uint64_t sleep_us = std::min<std::uint64_t>((left - 1'000'000ULL) / 1000ULL, 10'000ULL);
            ::usleep(static_cast<useconds_t>(std::max<std::uint64_t>(sleep_us, 500ULL)));
        }
        else
        {
            bench::cpuPause();
        }
    }
}

class PacedSchedule {
public:
    explicit PacedSchedule(double rate_hz)
    {
        if (!std::isfinite(rate_hz) || !(rate_hz > 0.0))
        {
            throw std::runtime_error("rate_hz must be finite and positive");
        }
        period_ns_ = std::max<std::uint64_t>(
            1ULL,
            static_cast<std::uint64_t>(std::llround(1e9 / rate_hz))
        );
        next_ns_ = bench::nowNs();
    }

    std::uint64_t nextDeadline() const noexcept
    {
        return next_ns_;
    }

    std::uint64_t advance(std::uint64_t now_ns) noexcept
    {
        next_ns_ += period_ns_;
        if (now_ns > next_ns_)
        {
            const std::uint64_t skipped = (now_ns - next_ns_) / period_ns_ + 1ULL;
            missed_ticks_ += skipped;
            next_ns_ += skipped * period_ns_;
            return skipped;
        }
        return 0ULL;
    }

    std::uint64_t waitNext(const std::atomic<std::uint64_t>* stop_flag = nullptr) noexcept
    {
        const std::uint64_t skipped = advance(bench::nowNs());
        pauseUntil(next_ns_, stop_flag);
        return skipped;
    }

    std::uint64_t missedTicks() const noexcept
    {
        return missed_ticks_;
    }

private:
    std::uint64_t period_ns_ { 0 };
    std::uint64_t next_ns_ { 0 };
    std::uint64_t missed_ticks_ { 0 };
};

inline bool waitAtomicGe(
    const std::atomic<std::uint64_t>& value,
    std::uint64_t target,
    std::uint64_t timeout_ns,
    const std::atomic<std::uint64_t>* stop_flag = nullptr,
    ChildReaper* reaper = nullptr,
    const char* reaper_label = nullptr
)
{
    const std::uint64_t deadline = bench::nowNs() + timeout_ns;
    while (value.load(std::memory_order_acquire) < target && bench::nowNs() < deadline
           && (stop_flag == nullptr || stop_flag->load(std::memory_order_acquire) == 0U))
    {
        if (reaper != nullptr)
        {
            reaper->checkAllAlive(reaper_label != nullptr ? reaper_label : "waitAtomicGe");
        }
        ::usleep(1000);
    }
    return value.load(std::memory_order_acquire) >= target;
}

inline std::set<std::string> listShmFiles(const std::vector<std::string_view>& prefixes)
{
    std::set<std::string> files;
    DIR* dir = ::opendir("/dev/shm");
    if (dir == nullptr)
    {
        return files;
    }
    while (dirent* entry = ::readdir(dir))
    {
        const std::string_view name(entry->d_name);
        for (const std::string_view prefix: prefixes)
        {
            if (name.rfind(prefix, 0) == 0)
            {
                files.emplace(name);
                break;
            }
        }
    }
    ::closedir(dir);
    return files;
}

inline std::set<std::string> diffShmFiles(
    const std::set<std::string>& before,
    const std::set<std::string>& after
)
{
    std::set<std::string> diff;
    std::set_difference(
        after.begin(),
        after.end(),
        before.begin(),
        before.end(),
        std::inserter(diff, diff.end())
    );
    return diff;
}

inline std::uint64_t sumShmBytes(const std::set<std::string>& files)
{
    std::uint64_t total = 0;
    for (const auto& name: files)
    {
        struct stat st {};
        if (::stat(("/dev/shm/" + name).c_str(), &st) == 0)
        {
            total += static_cast<std::uint64_t>(st.st_size);
        }
    }
    return total;
}

} // namespace bench::mem
