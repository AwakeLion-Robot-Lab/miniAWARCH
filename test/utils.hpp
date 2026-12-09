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

#ifndef TEST__UTILS_HPP
#define TEST__UTILS_HPP

// C++ standard library
#include <algorithm>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <new>
#include <numeric>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief shared GoogleTest timing, redirection, and filesystem helpers
 * @details timing and latency summary utilities follow
 *          [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger)
 */
namespace test {
    /***
     * @brief lightweight steady-clock elapsed timer for test benchmarks
     */
    class TicToc {
    public:
        /***
         * @brief record start timestamp
         */
        void tic() noexcept
        {
            start_ = std::chrono::steady_clock::now();
        }

        /***
         * @brief compute elapsed nanoseconds since the most recent `tic()`
         * @return elapsed duration in nanoseconds
         */
        std::int64_t toc() const noexcept
        {
            const auto end = std::chrono::steady_clock::now();
            return std::chrono::duration_cast<std::chrono::nanoseconds>(end - start_).count();
        }

    private:
        /***
         * @brief start steady-clock timestamp captured by `tic()`
         */
        std::chrono::steady_clock::time_point start_ {};
    };

    /***
     * @brief latency percentile and throughput summary helper (min/avg/p50/p95/p99/max)
     */
    class Latency {
    public:
        /***
         * @brief pre-allocate sample storage capacity
         * @param n expected number of latency samples
         */
        void reserve(std::size_t n)
        {
            latencies_.reserve(n);
        }

        /***
         * @brief record one latency measurement in nanoseconds
         * @param latency_ns sample duration in nanoseconds
         */
        void add(std::int64_t latency_ns)
        {
            latencies_.push_back(latency_ns);
        }

        /***
         * @brief sort recorded samples and print percentile and throughput summary
         * @param test_name heading printed above the summary block
         * @param os destination output stream
         */
        void print(std::string_view test_name, std::ostream& os = std::cout)
        {
            if (latencies_.empty())
                return;

            std::sort(latencies_.begin(), latencies_.end());

            const std::size_t n = latencies_.size();
            const double sum = std::accumulate(latencies_.begin(), latencies_.end(), 0.0);
            const double avg = sum / static_cast<double>(n);
            const std::int64_t min_ns = latencies_.front();
            const std::int64_t max_ns = latencies_.back();
            const std::int64_t p50_ns = latencies_[n / 2U];
            const std::int64_t p95_ns = latencies_[static_cast<std::size_t>(n * 0.95)];
            const std::int64_t p99_ns = latencies_[static_cast<std::size_t>(n * 0.99)];

            os << "\n========== " << test_name << " ==========\n";
            os << "Count:      " << n << " calls\n";
            os << std::fixed << std::setprecision(3);
            os << "Min:        " << min_ns << " ns\n";
            os << "Avg:        " << avg << " ns\n";
            os << "P50:        " << p50_ns << " ns\n";
            os << "P95:        " << p95_ns << " ns\n";
            os << "P99:        " << p99_ns << " ns\n";
            os << "Max:        " << max_ns << " ns\n";
            if (avg > 0.0)
            {
                const double throughput = 1e9 / avg;
                os << "Throughput: " << static_cast<std::int64_t>(throughput) << " calls/sec\n";
            }
            os << "=======================================\n";
        }

        /***
         * @brief remove all recorded latency samples
         */
        void clear() noexcept
        {
            latencies_.clear();
        }

        /***
         * @brief get number of recorded latency samples
         * @return sample count
         */
        std::size_t count() const noexcept
        {
            return latencies_.size();
        }

    private:
        /***
         * @brief collected latency samples in nanoseconds
         */
        std::vector<std::int64_t> latencies_;
    };

    /***
     * @brief RAII POSIX `STDOUT_FILENO` redirector for capture and benchmark runs
     */
    class StdoutRedirector final {
    public:
        /***
         * @brief redirect `STDOUT_FILENO` to `path` until destruction
         * @param path destination file path (created or truncated)
         * @throw std::system_error when `dup()`, `open()`, or `dup2()` fails
         */
        explicit StdoutRedirector(const char* path)
        {
            std::fflush(stdout);
            old_stdout_ = ::dup(STDOUT_FILENO);
            if (old_stdout_ < 0)
                throw std::system_error(errno, std::generic_category(), "dup(STDOUT_FILENO)");

            new_stdout_ = ::open(path, O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC, 0644);
            if (new_stdout_ < 0)
            {
                const int err = errno;
                (void)::close(old_stdout_);
                old_stdout_ = -1;
                throw std::system_error(err, std::generic_category(), "open(StdoutRedirector)");
            }

            if (::dup2(new_stdout_, STDOUT_FILENO) < 0)
            {
                const int err = errno;
                (void)::close(new_stdout_);
                (void)::close(old_stdout_);
                new_stdout_ = -1;
                old_stdout_ = -1;
                throw std::system_error(err, std::generic_category(), "dup2(STDOUT_FILENO)");
            }
        }

        /***
         * @brief restore original `STDOUT_FILENO` and close duplicated descriptors
         */
        ~StdoutRedirector()
        {
            std::fflush(stdout);
            if (old_stdout_ >= 0)
            {
                (void)::dup2(old_stdout_, STDOUT_FILENO);
                (void)::close(old_stdout_);
                old_stdout_ = -1;
            }
            if (new_stdout_ >= 0)
            {
                (void)::close(new_stdout_);
                new_stdout_ = -1;
            }
        }

        /***
         * @brief disable copying
         */
        StdoutRedirector(const StdoutRedirector&) = delete;
        StdoutRedirector& operator=(const StdoutRedirector&) = delete;

    private:
        /***
         * @brief saved duplicate of original `STDOUT_FILENO`
         */
        int old_stdout_ { -1 };

        /***
         * @brief file descriptor opened for redirected output
         */
        int new_stdout_ { -1 };
    };

    /***
     * @brief RAII scratch directory inside project-local `.tmp/`
     */
    class ScopedTempDir final {
    public:
        /***
         * @brief recreate a clean temporary directory under `.tmp/<name>`
         * @param name directory name under `.tmp/`
         */
        explicit ScopedTempDir(std::string_view name):
            path_(std::filesystem::path(".tmp") / std::string(name))
        {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
            std::filesystem::create_directories(path_);
        }

        /***
         * @brief remove the temporary directory and its contents
         */
        ~ScopedTempDir()
        {
            std::error_code ec;
            std::filesystem::remove_all(path_, ec);
        }

        /***
         * @brief disable copying
         */
        ScopedTempDir(const ScopedTempDir&) = delete;
        ScopedTempDir& operator=(const ScopedTempDir&) = delete;

        /***
         * @brief get filesystem path of the temporary directory
         * @return reference to directory path
         */
        const std::filesystem::path& path() const noexcept
        {
            return path_;
        }

    private:
        /***
         * @brief absolute or relative path to the managed scratch directory
         */
        std::filesystem::path path_;
    };

    /***
     * @brief read an entire file into a binary string
     * @param path file path to read
     * @return full file contents
     * @throw std::runtime_error when the file cannot be opened
     */
    inline std::string readFileText(const std::filesystem::path& path)
    {
        std::ifstream ifs(path, std::ios::binary);
        if (!ifs.is_open())
            throw std::runtime_error("failed to open file: " + path.string());
        return std::string(
            (std::istreambuf_iterator<char>(ifs)),
            std::istreambuf_iterator<char>()
        );
    }

    /***
     * @brief RAII 64-byte-aligned zero-initialized buffer for shared-memory layout tests
     */
    class AlignedBuffer final {
    public:
        /***
         * @brief allocate at least `bytes` rounded up to a 64-byte boundary and zero-fill
         * @param bytes minimum requested byte length
         * @throw std::bad_alloc when aligned allocation fails
         */
        explicit AlignedBuffer(std::size_t bytes)
        {
            const std::size_t rounded = bytes == 0
                ? utils::kCacheLineSize
                : utils::alignUp(bytes, utils::kCacheLineSize);
            if (rounded == 0)
            {
                throw std::bad_alloc();
            }
            ptr_ = static_cast<std::byte*>(std::aligned_alloc(utils::kCacheLineSize, rounded));
            if (ptr_ == nullptr)
            {
                throw std::bad_alloc();
            }
            std::memset(ptr_, 0, rounded);
            size_ = rounded;
        }

        /***
         * @brief free aligned memory block
         */
        ~AlignedBuffer()
        {
            std::free(ptr_);
        }

        /***
         * @brief disable copying
         */
        AlignedBuffer(const AlignedBuffer&) = delete;
        AlignedBuffer& operator=(const AlignedBuffer&) = delete;

        /***
         * @brief get base pointer to aligned storage
         * @return 64-byte-aligned pointer
         */
        [[nodiscard]] std::byte* data() noexcept
        {
            return ptr_;
        }

        /***
         * @brief get allocated byte length
         * @return rounded byte length
         */
        [[nodiscard]] std::size_t size() const noexcept
        {
            return size_;
        }

    private:
        /***
         * @brief aligned heap pointer
         */
        std::byte* ptr_ { nullptr };

        /***
         * @brief allocated size in bytes
         */
        std::size_t size_ { 0 };
    };

    /***
     * @brief generate a process-unique test identifier using PID and an atomic counter
     * @param prefix leading label
     * @return unique string identifier
     */
    inline std::string uniqueTestName(std::string_view prefix)
    {
        static std::atomic<std::uint64_t> counter { 0 };
        return std::string(prefix) + "_" + std::to_string(::getpid()) + "_"
            + std::to_string(counter.fetch_add(1, std::memory_order_relaxed));
    }

} // namespace test
} // namespace miniawarch

#endif //! TEST__UTILS_HPP
