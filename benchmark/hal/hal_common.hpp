#pragma once

#include "../src/common.hpp"

#include <array>
#include <atomic>
#include <cctype>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <iomanip>
#include <iostream>
#include <new>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace bench::hal {

struct AllocSnap {
    std::uint64_t calls { 0U };
    std::uint64_t bytes { 0U };
};

#ifndef HAL_BENCH_NO_ALLOC_WRAP
inline thread_local bool g_alloc_counting = false;
inline thread_local bool g_in_alloc_hook = false;
inline thread_local std::uint64_t g_alloc_calls = 0U;
inline thread_local std::uint64_t g_alloc_bytes = 0U;

class AllocScope {
public:
    AllocScope() noexcept
    {
        g_alloc_calls = 0U;
        g_alloc_bytes = 0U;
        g_alloc_counting = true;
    }

    ~AllocScope() noexcept
    {
        g_alloc_counting = false;
    }

    AllocScope(const AllocScope&) = delete;
    AllocScope& operator=(const AllocScope&) = delete;

    [[nodiscard]] AllocSnap stop() noexcept
    {
        g_alloc_counting = false;
        return AllocSnap { g_alloc_calls, g_alloc_bytes };
    }
};

#define HAL_BENCH_DEFINE_ALLOC_WRAPPERS()                                             \
    extern "C" {                                                                      \
    void* __real_malloc(std::size_t size);                                            \
    void* __real_calloc(std::size_t nmemb, std::size_t size);                         \
    void* __real_realloc(void* ptr, std::size_t size);                                \
    void* __wrap_malloc(std::size_t size)                                             \
    {                                                                                 \
        if (bench::hal::g_alloc_counting && !bench::hal::g_in_alloc_hook)             \
        {                                                                             \
            bench::hal::g_in_alloc_hook = true;                                       \
            ++bench::hal::g_alloc_calls;                                              \
            bench::hal::g_alloc_bytes += size;                                        \
            void* p = __real_malloc(size);                                            \
            bench::hal::g_in_alloc_hook = false;                                      \
            return p;                                                                 \
        }                                                                             \
        return __real_malloc(size);                                                   \
    }                                                                                 \
    void* __wrap_calloc(std::size_t nmemb, std::size_t size)                          \
    {                                                                                 \
        if (bench::hal::g_alloc_counting && !bench::hal::g_in_alloc_hook)             \
        {                                                                             \
            bench::hal::g_in_alloc_hook = true;                                       \
            ++bench::hal::g_alloc_calls;                                              \
            bench::hal::g_alloc_bytes += nmemb * size;                                \
            void* p = __real_calloc(nmemb, size);                                     \
            bench::hal::g_in_alloc_hook = false;                                      \
            return p;                                                                 \
        }                                                                             \
        return __real_calloc(nmemb, size);                                            \
    }                                                                                 \
    void* __wrap_realloc(void* ptr, std::size_t size)                                 \
    {                                                                                 \
        if (bench::hal::g_alloc_counting && !bench::hal::g_in_alloc_hook)             \
        {                                                                             \
            bench::hal::g_in_alloc_hook = true;                                       \
            ++bench::hal::g_alloc_calls;                                              \
            bench::hal::g_alloc_bytes += size;                                        \
            void* p = __real_realloc(ptr, size);                                      \
            bench::hal::g_in_alloc_hook = false;                                      \
            return p;                                                                 \
        }                                                                             \
        return __real_realloc(ptr, size);                                             \
    }                                                                                 \
    }                                                                                 \
    __attribute__((noinline)) void* operator new(std::size_t size)                    \
    {                                                                                 \
        void* p = std::malloc(size == 0U ? 1U : size);                                \
        if (p == nullptr)                                                             \
        {                                                                             \
            throw std::bad_alloc();                                                   \
        }                                                                             \
        return p;                                                                     \
    }                                                                                 \
    __attribute__((noinline)) void* operator new[](std::size_t size)                  \
    {                                                                                 \
        return ::operator new(size);                                                  \
    }                                                                                 \
    __attribute__((noinline)) void*                                                   \
    operator new(std::size_t size, const std::nothrow_t&) noexcept                    \
    {                                                                                 \
        return std::malloc(size == 0U ? 1U : size);                                   \
    }                                                                                 \
    __attribute__((noinline)) void*                                                   \
    operator new[](std::size_t size, const std::nothrow_t&) noexcept                  \
    {                                                                                 \
        return std::malloc(size == 0U ? 1U : size);                                   \
    }                                                                                 \
    __attribute__((noinline)) void operator delete(void* ptr) noexcept                \
    {                                                                                 \
        std::free(ptr);                                                               \
    }                                                                                 \
    __attribute__((noinline)) void operator delete[](void* ptr) noexcept              \
    {                                                                                 \
        std::free(ptr);                                                               \
    }                                                                                 \
    __attribute__((noinline)) void operator delete(void* ptr, std::size_t) noexcept   \
    {                                                                                 \
        std::free(ptr);                                                               \
    }                                                                                 \
    __attribute__((noinline)) void operator delete[](void* ptr, std::size_t) noexcept \
    {                                                                                 \
        std::free(ptr);                                                               \
    }
#else
class AllocScope {
public:
    AllocScope() noexcept = default;
    [[nodiscard]] AllocSnap stop() noexcept
    {
        return AllocSnap {};
    }
};
#define HAL_BENCH_DEFINE_ALLOC_WRAPPERS()
#endif

template<typename T>
inline void doNotOptimize(const T& value) noexcept
{
    asm volatile("" : : "r,m"(value) : "memory");
}

inline int countOpenFDs()
{
    DIR* dir = ::opendir("/proc/self/fd");
    if (dir == nullptr)
    {
        throw std::runtime_error(std::string("opendir(/proc/self/fd) failed: ") + std::strerror(errno));
    }
    int count = 0;
    while (struct dirent* ent = ::readdir(dir))
    {
        if (ent->d_name[0] != '.')
        {
            ++count;
        }
    }
    ::closedir(dir);
    return count > 0 ? (count - 1) : 0;
}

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
    std::size_t pos = 0U;
    const auto val = std::stoull(raw, &pos);
    if (pos != raw.size())
    {
        throw std::runtime_error("invalid unsigned integer for " + std::string(key) + ": " + raw);
    }
    return static_cast<std::uint64_t>(val);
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

inline std::vector<std::uint32_t> parseU32List(const std::string& csv)
{
    std::vector<std::uint32_t> out;
    std::stringstream ss(csv);
    std::string tok;
    while (std::getline(ss, tok, ','))
    {
        if (tok.empty())
        {
            continue;
        }
        std::size_t pos = 0U;
        const unsigned long val = std::stoul(tok, &pos);
        if (pos != tok.size())
        {
            throw std::runtime_error("invalid uint32 token: " + tok);
        }
        out.push_back(static_cast<std::uint32_t>(val));
    }
    return out;
}

struct HalCsvRow {
    std::string scenario;
    std::string peripheral;
    std::string library;
    std::string operation;
    std::size_t param_size { 0U };
    std::size_t param_count { 1U };
    bench::Stats stats {};
    AllocSnap alloc {};
    int fd_delta { 0 };
    bench::RusageSnap ru {};
    std::uint64_t errors { 0U };
    std::string note;
};

inline void printHalCsvRow(const HalCsvRow& r)
{
    std::cout << "CSV,"
              << r.scenario << ","
              << r.peripheral << ","
              << r.library << ","
              << r.operation << ","
              << r.param_size << ","
              << r.param_count << ","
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
              << r.alloc.calls << ","
              << r.alloc.bytes << ","
              << r.fd_delta << ","
              << r.ru.minflt << ","
              << r.ru.majflt << ","
              << r.ru.nvcsw << ","
              << r.ru.nivcsw << ","
              << r.errors << ","
              << r.note << "\n"
              << std::flush;
}

inline void printAuditRow(
    std::string_view peripheral,
    std::string_view library,
    std::size_t object_bytes,
    int fd_delta,
    std::uint64_t hot_iters,
    AllocSnap hot_alloc,
    std::string_view feature_note
)
{
    std::cout << "AUDIT,"
              << peripheral << ","
              << library << ","
              << object_bytes << ","
              << fd_delta << ","
              << hot_iters << ","
              << hot_alloc.calls << ","
              << hot_alloc.bytes << ","
              << feature_note << "\n"
              << std::flush;
}

} // namespace bench::hal
