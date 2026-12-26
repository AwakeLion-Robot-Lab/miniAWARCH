#pragma once

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <new>
#include <numeric>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <time.h>
#include <type_traits>
#include <unistd.h>
#include <utility>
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

inline void ensureDirectories(const std::string& dir)
{
    std::string current;
    current.reserve(dir.size());
    for (std::size_t i = 0U; i < dir.size(); ++i)
    {
        current.push_back(dir[i]);
        if (dir[i] == '/' && current.size() > 1U)
        {
            if (::mkdir(current.c_str(), 0700) != 0 && errno != EEXIST)
            {
                throw std::runtime_error("mkdir(" + current + ") failed: " + std::strerror(errno));
            }
        }
    }
    if (!current.empty() && ::mkdir(current.c_str(), 0700) != 0 && errno != EEXIST)
    {
        throw std::runtime_error("mkdir(" + current + ") failed: " + std::strerror(errno));
    }
}

inline void ensureParentDirectory(const std::string& file_path)
{
    const auto slash = file_path.find_last_of('/');
    if (slash != std::string::npos && slash > 0U)
    {
        ensureDirectories(file_path.substr(0U, slash));
    }
}

inline void writeRusageFile(const std::string& path, RusageSnap snap)
{
    ensureParentDirectory(path);
    std::ofstream ofs(path, std::ios::trunc);
    if (!ofs.is_open())
    {
        throw std::runtime_error("Failed to open rusage metrics file: " + path);
    }
    ofs << snap.minflt << " " << snap.majflt << " " << snap.nvcsw << " " << snap.nivcsw << "\n";
    ofs.flush();
    if (!ofs)
    {
        throw std::runtime_error("Failed to write rusage metrics file: " + path);
    }
}

inline RusageSnap readRusageFile(const std::string& path)
{
    RusageSnap snap {};
    std::ifstream ifs(path);
    const bool opened = ifs.is_open();
    const bool parsed = opened && static_cast<bool>(ifs >> snap.minflt >> snap.majflt >> snap.nvcsw >> snap.nivcsw);
    ifs.close();
    ::unlink(path.c_str());
    if (!opened)
    {
        throw std::runtime_error("Failed to open rusage metrics file: " + path);
    }
    if (!parsed)
    {
        throw std::runtime_error("Failed to parse rusage metrics file: " + path);
    }
    return snap;
}

inline void preTouchBuffer(void* data, std::size_t bytes, std::uint8_t value = 0xA5U) noexcept
{
    if (data == nullptr || bytes == 0U)
    {
        return;
    }
    auto* p = static_cast<volatile std::uint8_t*>(data);
    for (std::size_t off = 0U; off < bytes; off += 4096U)
    {
        p[off] = value;
    }
    p[bytes - 1U] = value;
}

inline void preTouchSamples(std::vector<std::uint64_t>& vec, std::size_t count)
{
    vec.assign(count, 1ULL);
    if (!vec.empty())
    {
        auto* p = vec.data();
        for (std::size_t i = 0U; i < count; i += 512U)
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
        throw std::runtime_error("Failed to open " + path);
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
        constexpr char kErrMsg[] = "execv failed\n";
        const ssize_t ignored = ::write(STDERR_FILENO, kErrMsg, sizeof(kErrMsg) - 1U);
        (void)ignored;
        ::_exit(127);
    }
    return pid;
}

inline pid_t waitPidRetry(pid_t pid, int& status) noexcept
{
    pid_t rc = -1;
    do
    {
        rc = ::waitpid(pid, &status, 0);
    }
    while (rc < 0 && errno == EINTR);
    return rc;
}

inline bool isChildAlive(pid_t pid) noexcept
{
    if (pid <= 0)
    {
        return false;
    }
    siginfo_t info {};
    const int rc = ::waitid(P_PID, static_cast<id_t>(pid), &info, WEXITED | WNOHANG | WNOWAIT);
    return rc == 0 && info.si_pid == 0;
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
    if (waitPidRetry(pid, status) < 0)
    {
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

class ChildReaper {
public:
    explicit ChildReaper(std::atomic<std::uint64_t>* stop_flag = nullptr) noexcept
        : stop_flag_(stop_flag)
    {
    }

    ChildReaper(const ChildReaper&) = delete;
    ChildReaper& operator=(const ChildReaper&) = delete;

    ~ChildReaper()
    {
        killAndReapAll();
    }

    void add(pid_t pid)
    {
        pids_.push_back(pid);
    }

    void replace(pid_t old_pid, pid_t new_pid)
    {
        for (pid_t& entry: pids_)
        {
            if (entry == old_pid)
            {
                entry = new_pid;
                return;
            }
        }
        pids_.push_back(new_pid);
    }

    void remove(pid_t pid) noexcept
    {
        pids_.erase(std::remove(pids_.begin(), pids_.end(), pid), pids_.end());
    }

    const std::vector<pid_t>& pids() const noexcept
    {
        return pids_;
    }

    std::size_t countAlive() const noexcept
    {
        std::size_t live = 0U;
        for (const pid_t pid: pids_)
        {
            if (isChildAlive(pid))
            {
                ++live;
            }
        }
        return live;
    }

    void checkAllAlive(const char* label)
    {
        for (auto it = pids_.begin(); it != pids_.end(); ++it)
        {
            int status = 0;
            const pid_t ret = ::waitpid(*it, &status, WNOHANG);
            if (ret < 0)
            {
                if (errno == EINTR)
                {
                    continue;
                }
                throw std::runtime_error(std::string(label) + ": waitpid(WNOHANG) failed");
            }
            if (ret == *it)
            {
                pids_.erase(it);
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
    }

    void waitAllOrThrow(const char* label)
    {
        while (!pids_.empty())
        {
            const pid_t pid = pids_.front();
            pids_.erase(pids_.begin());
            waitChildOrThrow(pid, label);
        }
    }

    bool reapGraceful(std::uint64_t grace_ns = 1'000'000'000ULL) noexcept
    {
        if (stop_flag_ != nullptr)
        {
            stop_flag_->store(1U, std::memory_order_release);
        }
        bool all_ok = true;
        const std::uint64_t deadline = nowNs() + grace_ns;
        while (!pids_.empty() && nowNs() < deadline)
        {
            for (auto it = pids_.begin(); it != pids_.end();)
            {
                int status = 0;
                const pid_t rc = ::waitpid(*it, &status, WNOHANG);
                if (rc == *it)
                {
                    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0)
                    {
                        all_ok = false;
                    }
                    it = pids_.erase(it);
                }
                else if (rc < 0 && errno == ECHILD)
                {
                    all_ok = false;
                    it = pids_.erase(it);
                }
                else
                {
                    ++it;
                }
            }
            if (!pids_.empty())
            {
                ::usleep(5000);
            }
        }
        if (pids_.empty())
        {
            return all_ok;
        }
        killAndReapAll();
        return false;
    }

    void killAndReapAll() noexcept
    {
        if (stop_flag_ != nullptr)
        {
            stop_flag_->store(1U, std::memory_order_release);
        }
        for (const pid_t pid: pids_)
        {
            if (pid > 0)
            {
                (void)::kill(pid, SIGKILL);
            }
        }
        for (const pid_t pid: pids_)
        {
            if (pid > 0)
            {
                int status = 0;
                (void)waitPidRetry(pid, status);
            }
        }
        pids_.clear();
    }

private:
    std::atomic<std::uint64_t>* stop_flag_ { nullptr };
    std::vector<pid_t> pids_;
};

template<typename T>
class PosixShmMapping {
    static_assert(
        std::is_trivially_destructible_v<T>,
        "PosixShmMapping requires trivially destructible T"
    );

public:
    PosixShmMapping() = default;
    PosixShmMapping(const PosixShmMapping&) = delete;
    PosixShmMapping& operator=(const PosixShmMapping&) = delete;

    PosixShmMapping(PosixShmMapping&& other) noexcept
        : ptr_(std::exchange(other.ptr_, nullptr)),
          name_(std::move(other.name_)),
          owner_(std::exchange(other.owner_, false))
    {
    }

    PosixShmMapping& operator=(PosixShmMapping&& other) noexcept
    {
        if (this != &other)
        {
            reset();
            ptr_ = std::exchange(other.ptr_, nullptr);
            name_ = std::move(other.name_);
            owner_ = std::exchange(other.owner_, false);
        }
        return *this;
    }

    ~PosixShmMapping()
    {
        reset();
    }

    static PosixShmMapping create(const std::string& name)
    {
        ::shm_unlink(name.c_str());
        const int fd = ::shm_open(name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
        if (fd < 0)
        {
            throw std::runtime_error(
                "shm_open create(" + name + ") failed: " + std::strerror(errno)
            );
        }
        if (::ftruncate(fd, static_cast<off_t>(sizeof(T))) != 0)
        {
            const int err = errno;
            ::close(fd);
            ::shm_unlink(name.c_str());
            throw std::runtime_error("shm ftruncate(" + name + ") failed: " + std::strerror(err));
        }
        void* addr = ::mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        const int mmap_err = errno;
        ::close(fd);
        if (addr == MAP_FAILED)
        {
            ::shm_unlink(name.c_str());
            throw std::runtime_error("shm mmap(" + name + ") failed: " + std::strerror(mmap_err));
        }
        std::memset(addr, 0, sizeof(T));
        return PosixShmMapping(new (addr) T(), name, true);
    }

    static PosixShmMapping open(const std::string& name)
    {
        const int fd = ::shm_open(name.c_str(), O_RDWR, 0600);
        if (fd < 0)
        {
            throw std::runtime_error("shm_open open(" + name + ") failed: " + std::strerror(errno));
        }
        struct stat st {};
        if (::fstat(fd, &st) != 0)
        {
            const int err = errno;
            ::close(fd);
            throw std::runtime_error("shm fstat(" + name + ") failed: " + std::strerror(err));
        }
        if (st.st_size < static_cast<off_t>(sizeof(T)))
        {
            ::close(fd);
            throw std::runtime_error("shm size too small for " + name);
        }
        void* addr = ::mmap(nullptr, sizeof(T), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        const int mmap_err = errno;
        ::close(fd);
        if (addr == MAP_FAILED)
        {
            throw std::runtime_error(
                "shm attach mmap(" + name + ") failed: " + std::strerror(mmap_err)
            );
        }
        return PosixShmMapping(static_cast<T*>(addr), name, false);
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
        if (owner_ && !name_.empty())
        {
            ::shm_unlink(name_.c_str());
            owner_ = false;
        }
    }

private:
    PosixShmMapping(T* ptr, std::string name, bool owner) noexcept
        : ptr_(ptr), name_(std::move(name)), owner_(owner)
    {
    }

    T* ptr_ { nullptr };
    std::string name_;
    bool owner_ { false };
};

inline void initProcessSharedRwLock(pthread_rwlock_t& lock)
{
    pthread_rwlockattr_t attr {};
    if (::pthread_rwlockattr_init(&attr) != 0)
    {
        throw std::runtime_error("pthread_rwlockattr_init failed");
    }
    const int pshared_rc = ::pthread_rwlockattr_setpshared(&attr, PTHREAD_PROCESS_SHARED);
    const int init_rc = (pshared_rc == 0) ? ::pthread_rwlock_init(&lock, &attr) : pshared_rc;
    (void)::pthread_rwlockattr_destroy(&attr);
    if (pshared_rc != 0)
    {
        throw std::runtime_error("pthread_rwlockattr_setpshared failed");
    }
    if (init_rc != 0)
    {
        throw std::runtime_error("pthread_rwlock_init failed");
    }
}

inline void rwLockRead(pthread_rwlock_t& lock)
{
    if (::pthread_rwlock_rdlock(&lock) != 0)
    {
        throw std::runtime_error("pthread_rwlock_rdlock failed");
    }
}

inline void rwLockWrite(pthread_rwlock_t& lock)
{
    if (::pthread_rwlock_wrlock(&lock) != 0)
    {
        throw std::runtime_error("pthread_rwlock_wrlock failed");
    }
}

inline void rwUnlock(pthread_rwlock_t& lock)
{
    if (::pthread_rwlock_unlock(&lock) != 0)
    {
        throw std::runtime_error("pthread_rwlock_unlock failed");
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
