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

#ifndef IMPL__UTILS__LOGGER_IMPL_HPP
#define IMPL__UTILS__LOGGER_IMPL_HPP

// POSIX library
#include <fcntl.h>
#include <pthread.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

// C++ standard library
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <stdexcept>
#include <system_error>
#include <utility>

// miniAWARCH library
#include "miniawarch/utils/logger.hpp"

/***
 * @brief miniAWARCH, a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief miniawarch utilities
 */
namespace utils {
    namespace details {
        template<std::size_t N>
        inline std::uint16_t copyBounded(
            std::array<char, N>& dst,
            std::string_view src,
            bool* truncated = nullptr
        ) noexcept
        {
            static_assert(N >= 1U, "destination buffer must fit at least NUL");
            constexpr std::size_t max_len = N - 1U;
            const bool clipped = src.size() > max_len;
            const std::size_t len = clipped ? max_len : src.size();
            if (len > 0U)
                std::memcpy(dst.data(), src.data(), len);
            dst[len] = '\0';
            if (truncated != nullptr)
                *truncated = clipped;
            return static_cast<std::uint16_t>(len);
        }

        inline std::string_view clipTag(std::string_view tag) noexcept
        {
            return tag.size() > LogEvent::kTagCapacity ? tag.substr(0U, LogEvent::kTagCapacity)
                                                       : tag;
        }

        inline std::int64_t clockUs(clockid_t clock_id) noexcept
        {
            struct timespec ts {};
            if (::clock_gettime(clock_id, &ts) != 0)
                return 0;
            return static_cast<std::int64_t>(ts.tv_sec) * 1000000LL
                + static_cast<std::int64_t>(ts.tv_nsec / 1000L);
        }

        inline std::uint32_t currentPid() noexcept
        {
            static const std::uint32_t cached_pid = static_cast<std::uint32_t>(::getpid());
            return cached_pid;
        }

        inline std::uint32_t currentTid() noexcept
        {
            thread_local const std::uint32_t cached_tid = []() noexcept -> std::uint32_t {
#if defined(SYS_gettid)
                return static_cast<std::uint32_t>(::syscall(SYS_gettid));
#else
                return static_cast<std::uint32_t>(
                    reinterpret_cast<std::uintptr_t>(::pthread_self())
                );
#endif
            }();
            return cached_tid;
        }

        struct line_builder_t {
            char* data { nullptr };
            std::size_t capacity { 0 };
            std::size_t size { 0 };

            void appendChar(char ch) noexcept
            {
                if (size < capacity)
                    data[size++] = ch;
            }

            void appendView(std::string_view view) noexcept
            {
                if (size >= capacity || view.empty())
                    return;
                const std::size_t avail = capacity - size;
                const std::size_t count = view.size() < avail ? view.size() : avail;
                std::memcpy(data + size, view.data(), count);
                size += count;
            }

            void appendUint(std::uint64_t value) noexcept
            {
                std::array<char, 24> digits {};
                std::size_t pos = digits.size();
                do
                {
                    digits[--pos] = static_cast<char>('0' + (value % 10U));
                    value /= 10U;
                } while (value != 0U);
                appendView(std::string_view(digits.data() + pos, digits.size() - pos));
            }
        };

        inline bool writeAllFd(int fd, const char* data, std::size_t len) noexcept
        {
            std::size_t written = 0U;
            while (written < len)
            {
                const ssize_t rc = ::write(fd, data + written, len - written);
                if (rc < 0)
                {
                    if (errno == EINTR)
                        continue;
                    return false;
                }
                if (rc == 0)
                    return false;
                written += static_cast<std::size_t>(rc);
            }
            return true;
        }

        [[noreturn]] inline void throwErrno(const char* what)
        {
            throw std::system_error(errno, std::generic_category(), what);
        }
    } // namespace details

    /* ============================== LogLevel ============================== */

    inline constexpr std::string_view LogLevel::toString(level lvl) noexcept
    {
        switch (lvl)
        {
            case level::VERBOSE:
                return "VERBOSE";
            case level::DEBUG:
                return "DEBUG";
            case level::INFO:
                return "INFO";
            case level::NOTICE:
                return "NOTICE";
            case level::WARN:
                return "WARN";
            case level::ERROR:
                return "ERROR";
            case level::FATAL:
                return "FATAL";
            case level::OFF:
                return "OFF";
            default:
                return "UNKNOWN";
        }
    }

    inline constexpr char LogLevel::toShortChar(level lvl) noexcept
    {
        switch (lvl)
        {
            case level::VERBOSE:
                return 'V';
            case level::DEBUG:
                return 'D';
            case level::INFO:
                return 'I';
            case level::NOTICE:
                return 'N';
            case level::WARN:
                return 'W';
            case level::ERROR:
                return 'E';
            case level::FATAL:
                return 'F';
            default:
                return '?';
        }
    }

    inline constexpr LogLevel::level LogLevel::fromString(std::string_view text) noexcept
    {
        if (text == "VERBOSE")
            return level::VERBOSE;
        if (text == "DEBUG")
            return level::DEBUG;
        if (text == "INFO")
            return level::INFO;
        if (text == "NOTICE")
            return level::NOTICE;
        if (text == "WARN")
            return level::WARN;
        if (text == "ERROR")
            return level::ERROR;
        if (text == "FATAL")
            return level::FATAL;
        if (text == "OFF")
            return level::OFF;
        return level::UNKNOWN;
    }

    inline constexpr std::string_view LogLevel::toAnsiColor(level lvl) noexcept
    {
        switch (lvl)
        {
            case level::VERBOSE:
                return "\033[34;22m";
            case level::DEBUG:
                return "\033[32;22m";
            case level::INFO:
                return "\033[36;22m";
            case level::NOTICE:
                return "\033[37;1m";
            case level::WARN:
                return "\033[33;22m";
            case level::ERROR:
                return "\033[31;22m";
            case level::FATAL:
                return "\033[35;1m";
            default:
                return "";
        }
    }

    /* ============================== LogEvent ============================== */

    inline void LogEvent::captureRuntimeContext() noexcept
    {
        monotonic_us_ = static_cast<std::uint64_t>(details::clockUs(CLOCK_MONOTONIC));
        realtime_us_ = details::clockUs(CLOCK_REALTIME);
        pid_ = details::currentPid();
        tid_ = details::currentTid();
    }

    inline void LogEvent::setLogLevel(LogLevel::level lvl) noexcept
    {
        level_ = lvl;
    }

    inline void LogEvent::setSeq(std::uint64_t seq) noexcept
    {
        seq_ = seq;
    }

    inline void LogEvent::setSourceLocation(const std::source_location& loc) noexcept
    {
        file_ = loc.file_name();
        func_ = loc.function_name();
        line_ = static_cast<std::uint32_t>(loc.line());
    }

    inline void LogEvent::setHostname(std::string_view hostname) noexcept
    {
        host_len_ = details::copyBounded(host_, hostname);
    }

    inline void LogEvent::setTag(std::string_view tag) noexcept
    {
        tag_len_ = details::copyBounded(tag_, tag);
    }

    inline void LogEvent::setMsg(std::string_view msg) noexcept
    {
        msg_len_ = details::copyBounded(msg_, msg, &truncated_);
    }

    inline void LogEvent::formatMsgV(const char* fmt, va_list args) noexcept
    {
        const int rc = fmt != nullptr ? std::vsnprintf(msg_.data(), msg_.size(), fmt, args) : -1;
        if (rc < 0)
        {
            msg_[0] = '\0';
            msg_len_ = 0U;
            truncated_ = false;
            return;
        }

        const auto needed = static_cast<std::size_t>(rc);
        if (needed > kMsgCapacity)
        {
            msg_len_ = static_cast<std::uint16_t>(kMsgCapacity);
            msg_[kMsgCapacity] = '\0';
            truncated_ = true;
        }
        else
        {
            msg_len_ = static_cast<std::uint16_t>(needed);
            truncated_ = false;
        }
    }

#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
    template<typename... Args>
    inline void LogEvent::formatMsg(std::format_string<Args...> fmt, Args&&... args)
    {
        const auto res = std::format_to_n(
            msg_.data(),
            static_cast<std::ptrdiff_t>(kMsgCapacity),
            fmt,
            std::forward<Args>(args)...
        );
        const auto written = static_cast<std::size_t>(res.out - msg_.data());
        msg_[written] = '\0';
        msg_len_ = static_cast<std::uint16_t>(written);
        truncated_ = static_cast<std::size_t>(res.size) > kMsgCapacity;
    }
#endif

    inline LogLevel::level LogEvent::getLogLevel() const noexcept
    {
        return level_;
    }

    inline std::string_view LogEvent::getLogLevelString() const noexcept
    {
        return LogLevel::toString(level_);
    }

    inline std::uint64_t LogEvent::getMonotonicUs() const noexcept
    {
        return monotonic_us_;
    }

    inline std::int64_t LogEvent::getRealtimeUs() const noexcept
    {
        return realtime_us_;
    }

    inline std::uint64_t LogEvent::getSeq() const noexcept
    {
        return seq_;
    }

    inline std::uint32_t LogEvent::getPid() const noexcept
    {
        return pid_;
    }

    inline std::uint32_t LogEvent::getTid() const noexcept
    {
        return tid_;
    }

    inline std::string_view LogEvent::getFile() const noexcept
    {
        return file_ != nullptr ? std::string_view(file_) : std::string_view {};
    }

    inline std::string_view LogEvent::getFunction() const noexcept
    {
        return func_ != nullptr ? std::string_view(func_) : std::string_view {};
    }

    inline std::uint32_t LogEvent::getLine() const noexcept
    {
        return line_;
    }

    inline std::string_view LogEvent::getHostname() const noexcept
    {
        return std::string_view(host_.data(), host_len_);
    }

    inline std::string_view LogEvent::getTag() const noexcept
    {
        return std::string_view(tag_.data(), tag_len_);
    }

    inline std::string_view LogEvent::getMsg() const noexcept
    {
        return std::string_view(msg_.data(), msg_len_);
    }

    inline bool LogEvent::isTruncated() const noexcept
    {
        return truncated_;
    }

    /* ============================ BaseAppender ============================ */

    inline BaseAppender::BaseAppender(
        LogLevel::level lvl,
        std::uint32_t format_mask,
        bool color_enabled
    ) noexcept:
        threshold_level_(lvl),
        format_mask_(format_mask),
        color_enabled_(color_enabled)
    {}

    inline void BaseAppender::setThresholdLevel(LogLevel::level lvl) noexcept
    {
        threshold_level_.store(lvl, std::memory_order_release);
    }

    inline LogLevel::level BaseAppender::getThresholdLevel() const noexcept
    {
        return threshold_level_.load(std::memory_order_acquire);
    }

    inline void BaseAppender::enableColor(bool enable) noexcept
    {
        color_enabled_.store(enable, std::memory_order_release);
    }

    inline bool BaseAppender::isColorEnabled() const noexcept
    {
        return color_enabled_.load(std::memory_order_acquire);
    }

    inline void BaseAppender::setFormatMask(std::uint32_t mask) noexcept
    {
        format_mask_.store(mask, std::memory_order_release);
    }

    inline std::uint32_t BaseAppender::getFormatMask() const noexcept
    {
        return format_mask_.load(std::memory_order_acquire);
    }

    inline std::size_t
    BaseAppender::formatEvent(char* out, std::size_t capacity, const LogEvent& event) const noexcept
    {
        if (out == nullptr || capacity < 2U)
            return 0U;

        const std::uint32_t mask = format_mask_.load(std::memory_order_acquire);
        const bool color = color_enabled_.load(std::memory_order_acquire);
        const std::string_view color_prefix =
            color ? LogLevel::toAnsiColor(event.getLogLevel()) : std::string_view {};
        const bool apply_color = !color_prefix.empty();

        /* reserve room for ANSI reset, newline, and trailing NUL */
        const std::size_t suffix_len = (apply_color ? LogLevel::kColorReset.size() : 0U) + 1U;
        if (capacity <= suffix_len + 1U)
            return 0U;

        details::line_builder_t builder { out, capacity - suffix_len - 1U, 0U };

        if (apply_color)
            builder.appendView(color_prefix);

        if ((mask & LOG_FMT_LVL) != 0U)
        {
            builder.appendChar(LogLevel::toShortChar(event.getLogLevel()));
            builder.appendChar('/');
        }

        if ((mask & LOG_FMT_TAG) != 0U)
        {
            const std::string_view tag = event.getTag();
            builder.appendView(tag);
            /* pad short tags to half capacity for columnar EasyLogger readability */
            constexpr std::size_t pad_width = LogEvent::kTagCapacity / 2U;
            if (tag.size() < pad_width)
            {
                for (std::size_t i = tag.size(); i < pad_width; ++i)
                    builder.appendChar(' ');
            }
            builder.appendChar(' ');
        }

        const bool has_bracket_meta =
            (mask & (LOG_FMT_TIME | LOG_FMT_HOST | LOG_FMT_P_INFO | LOG_FMT_T_INFO | LOG_FMT_SEQ))
            != 0U;
        if (has_bracket_meta)
        {
            builder.appendChar('[');
            bool need_space = false;

            if ((mask & LOG_FMT_TIME) != 0U)
            {
                const std::int64_t real_us = event.getRealtimeUs();
                const std::time_t secs = static_cast<std::time_t>(real_us / 1000000LL);
                const int millis = static_cast<int>((real_us % 1000000LL) / 1000LL);
                struct tm local_tm {};
                if (::localtime_r(&secs, &local_tm) != nullptr)
                {
                    std::array<char, 32> ts_buf {};
                    const int n = std::snprintf(
                        ts_buf.data(),
                        ts_buf.size(),
                        "%04d-%02d-%02d %02d:%02d:%02d.%03d",
                        local_tm.tm_year + 1900,
                        local_tm.tm_mon + 1,
                        local_tm.tm_mday,
                        local_tm.tm_hour,
                        local_tm.tm_min,
                        local_tm.tm_sec,
                        millis < 0 ? 0 : millis
                    );
                    if (n > 0)
                    {
                        builder.appendView(
                            std::string_view(ts_buf.data(), static_cast<std::size_t>(n))
                        );
                    }
                }
                need_space = true;
            }

            if ((mask & LOG_FMT_HOST) != 0U && !event.getHostname().empty())
            {
                if (need_space)
                    builder.appendChar(' ');
                builder.appendView(event.getHostname());
                need_space = true;
            }

            if ((mask & LOG_FMT_P_INFO) != 0U)
            {
                if (need_space)
                    builder.appendChar(' ');
                builder.appendChar('P');
                builder.appendUint(event.getPid());
                need_space = true;
            }

            if ((mask & LOG_FMT_T_INFO) != 0U)
            {
                if (need_space)
                    builder.appendChar(' ');
                builder.appendChar('T');
                builder.appendUint(event.getTid());
                need_space = true;
            }

            if ((mask & LOG_FMT_SEQ) != 0U)
            {
                if (need_space)
                    builder.appendChar(' ');
                builder.appendChar('#');
                builder.appendUint(event.getSeq());
            }

            builder.appendView("] ");
        }

        const bool has_file = (mask & LOG_FMT_DIR) != 0U && !event.getFile().empty();
        const bool has_line = (mask & LOG_FMT_LINE) != 0U && event.getLine() != 0U;
        const bool has_func = (mask & LOG_FMT_FUNC) != 0U && !event.getFunction().empty();
        if (has_file || has_line || has_func)
        {
            builder.appendChar('(');
            if (has_file)
            {
                builder.appendView(event.getFile());
                if (has_line)
                    builder.appendChar(':');
                else if (has_func)
                    builder.appendChar(' ');
            }
            if (has_line)
            {
                builder.appendUint(event.getLine());
                if (has_func)
                    builder.appendChar(' ');
            }
            if (has_func)
                builder.appendView(event.getFunction());
            builder.appendView(") ");
        }

        builder.appendView(event.getMsg());

        /* expand capacity back to include reserved suffix bytes */
        builder.capacity = capacity - 1U;
        if (apply_color)
            builder.appendView(LogLevel::kColorReset);
        builder.appendChar('\n');
        out[builder.size] = '\0';
        return builder.size;
    }

    /* =========================== ConsoleAppender ========================== */

    inline ConsoleAppender::ConsoleAppender(std::string_view stream_type):
        BaseAppender(LogLevel::level::VERBOSE, kLogFmtDefault, true),
        fd_(resolveStreamFd(stream_type)),
        close_on_destroy_(false)
    {}

    inline ConsoleAppender::ConsoleAppender(int fd, bool close_on_destroy):
        BaseAppender(LogLevel::level::VERBOSE, kLogFmtDefault, true),
        fd_(fd),
        close_on_destroy_(close_on_destroy)
    {
        if (fd < 0)
            throw std::invalid_argument("ConsoleAppender requires a non-negative file descriptor");
    }

    inline ConsoleAppender::~ConsoleAppender()
    {
        if (close_on_destroy_ && fd_ >= 0)
        {
            (void)::close(fd_);
            fd_ = -1;
        }
    }

    inline void ConsoleAppender::append(const LogEvent& event) noexcept
    {
        if (event.getLogLevel() < getThresholdLevel())
            return;

        std::array<char, kLineBufferCapacity> line {};
        const std::size_t len = formatEvent(line.data(), line.size(), event);
        if (len == 0U)
            return;

        if (!details::writeAllFd(fd_, line.data(), len))
            write_errors_.fetch_add(1, std::memory_order_relaxed);
    }

    inline void ConsoleAppender::flush() noexcept
    {}

    inline std::uint64_t ConsoleAppender::getWriteErrors() const noexcept
    {
        return write_errors_.load(std::memory_order_relaxed);
    }

    inline int ConsoleAppender::resolveStreamFd(std::string_view stream_type)
    {
        if (stream_type == "stdout")
            return STDOUT_FILENO;
        if (stream_type == "stderr")
            return STDERR_FILENO;
        throw std::invalid_argument("ConsoleAppender stream_type must be 'stdout' or 'stderr'");
    }

    /* ============================ FileAppender ============================ */

    inline FileAppender::FileAppender(
        std::string_view file_path,
        std::size_t max_file_size,
        std::size_t max_backup_num,
        bool is_trunc,
        LogLevel::level sync_level
    ):
        BaseAppender(LogLevel::level::VERBOSE, kLogFmtDefault, false),
        max_file_size_(max_file_size),
        max_backup_num_(max_backup_num),
        sync_level_(sync_level)
    {
        if (file_path.empty() || file_path.size() > kPathCapacity)
        {
            throw std::invalid_argument(
                "FileAppender file_path must be non-empty and <= kPathCapacity"
            );
        }

        std::memcpy(file_path_.data(), file_path.data(), file_path.size());
        file_path_[file_path.size()] = '\0';
        file_path_len_ = file_path.size();

        ensureParentDirectories();
        openFileLocked(is_trunc);
    }

    inline FileAppender::~FileAppender()
    {
        flush();
        std::lock_guard<std::mutex> lk(file_mtx_);
        if (fd_ >= 0)
        {
            (void)::close(fd_);
            fd_ = -1;
        }
    }

    inline void FileAppender::append(const LogEvent& event) noexcept
    {
        if (event.getLogLevel() < getThresholdLevel())
            return;

        std::array<char, kLineBufferCapacity> line {};
        const std::size_t len = formatEvent(line.data(), line.size(), event);
        if (len == 0U)
            return;

        std::lock_guard<std::mutex> lk(file_mtx_);
        if (fd_ < 0)
        {
            write_errors_.fetch_add(1, std::memory_order_relaxed);
            return;
        }

        const std::size_t limit = max_file_size_.load(std::memory_order_acquire);
        if (buffer_used_ + len > buffer_.size()
            || (limit > 0U && buffer_used_ > 0U
                && file_size_.load(std::memory_order_relaxed) + buffer_used_ + len > limit))
        {
            flushBufferLocked();
        }

        if (len > buffer_.size())
        {
            if (writeRawLocked(line.data(), len))
            {
                if (limit > 0U && file_size_.load(std::memory_order_relaxed) >= limit)
                    rotateFileLocked();
            }
        }
        else
        {
            std::memcpy(buffer_.data() + buffer_used_, line.data(), len);
            buffer_used_ += len;
            if (limit > 0U && file_size_.load(std::memory_order_relaxed) + buffer_used_ >= limit)
                flushBufferLocked();
        }

        if (event.getLogLevel() >= sync_level_.load(std::memory_order_acquire))
        {
            flushBufferLocked();
            fsyncIfEnabledLocked();
        }
    }

    inline void FileAppender::flush() noexcept
    {
        std::lock_guard<std::mutex> lk(file_mtx_);
        flushBufferLocked();
        fsyncIfEnabledLocked();
    }

    inline void FileAppender::setMaxFileSize(std::size_t max_size) noexcept
    {
        max_file_size_.store(max_size, std::memory_order_release);
    }

    inline void FileAppender::setMaxBackupNum(std::size_t max_num) noexcept
    {
        max_backup_num_.store(max_num, std::memory_order_release);
    }

    inline void FileAppender::setSyncLevel(LogLevel::level lvl) noexcept
    {
        sync_level_.store(lvl, std::memory_order_release);
    }

    inline void FileAppender::setFsyncEnabled(bool enabled) noexcept
    {
        fsync_enabled_.store(enabled, std::memory_order_release);
    }

    inline std::size_t FileAppender::getFileSize() const noexcept
    {
        return file_size_.load(std::memory_order_relaxed);
    }

    inline std::uint64_t FileAppender::getWriteErrors() const noexcept
    {
        return write_errors_.load(std::memory_order_relaxed);
    }

    inline void FileAppender::reopen(bool is_trunc)
    {
        std::lock_guard<std::mutex> lk(file_mtx_);
        flushBufferLocked();
        openFileLocked(is_trunc);
    }

    inline void FileAppender::ensureParentDirectories() const
    {
        std::array<char, kPathCapacity + 1> dir_buf {};
        std::memcpy(dir_buf.data(), file_path_.data(), file_path_len_ + 1U);

        /* walk intermediate '/' separators and create missing parent directories */
        for (std::size_t i = 1U; i < file_path_len_; ++i)
        {
            if (dir_buf[i] == '/')
            {
                dir_buf[i] = '\0';
                if (::mkdir(dir_buf.data(), 0755) != 0 && errno != EEXIST)
                    details::throwErrno("FileAppender failed to create parent directory");
                dir_buf[i] = '/';
            }
        }
    }

    inline void FileAppender::openFileLocked(bool is_trunc)
    {
        if (fd_ >= 0)
        {
            (void)::close(fd_);
            fd_ = -1;
        }

        const int flags = O_WRONLY | O_CREAT | O_CLOEXEC | (is_trunc ? O_TRUNC : O_APPEND);
        fd_ = ::open(file_path_.data(), flags, 0644);
        if (fd_ < 0)
            details::throwErrno("FileAppender failed to open log file");

        if (is_trunc)
        {
            file_size_.store(0U, std::memory_order_relaxed);
            return;
        }

        struct stat st {};
        if (::fstat(fd_, &st) != 0)
        {
            const int saved_errno = errno;
            (void)::close(fd_);
            fd_ = -1;
            errno = saved_errno;
            details::throwErrno("FileAppender failed to stat log file");
        }
        file_size_.store(
            st.st_size > 0 ? static_cast<std::size_t>(st.st_size) : 0U,
            std::memory_order_relaxed
        );
    }

    inline bool FileAppender::writeRawLocked(const char* data, std::size_t len) noexcept
    {
        if (fd_ < 0)
        {
            write_errors_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }

        if (!details::writeAllFd(fd_, data, len))
        {
            write_errors_.fetch_add(1, std::memory_order_relaxed);
            return false;
        }

        file_size_.fetch_add(len, std::memory_order_relaxed);
        return true;
    }

    inline void FileAppender::flushBufferLocked() noexcept
    {
        if (buffer_used_ == 0U)
            return;

        const bool ok = writeRawLocked(buffer_.data(), buffer_used_);
        buffer_used_ = 0U;
        if (!ok)
            return;

        const std::size_t limit = max_file_size_.load(std::memory_order_acquire);
        if (limit > 0U && file_size_.load(std::memory_order_relaxed) >= limit)
            rotateFileLocked();
    }

    inline void FileAppender::fsyncIfEnabledLocked() noexcept
    {
        if (fd_ >= 0 && fsync_enabled_.load(std::memory_order_acquire))
        {
            if (::fsync(fd_) != 0)
                write_errors_.fetch_add(1, std::memory_order_relaxed);
        }
    }

    inline void FileAppender::rotateFileLocked() noexcept
    {
        if (fd_ >= 0)
        {
            if (fsync_enabled_.load(std::memory_order_acquire))
                (void)::fsync(fd_);
            (void)::close(fd_);
            fd_ = -1;
        }

        const std::size_t backups = max_backup_num_.load(std::memory_order_acquire);
        if (backups > 0U)
        {
            std::array<char, kPathCapacity + 32U> old_path {};
            std::array<char, kPathCapacity + 32U> new_path {};

            /* EasyLogger rotation: <path>.(N-2) -> <path>.(N-1), ..., <path> -> <path>.0 */
            for (std::size_t idx = backups; idx > 0U; --idx)
            {
                const std::size_t dst_idx = idx - 1U;
                if (dst_idx == 0U)
                {
                    std::memcpy(old_path.data(), file_path_.data(), file_path_len_ + 1U);
                }
                else
                {
                    (void)std::snprintf(
                        old_path.data(),
                        old_path.size(),
                        "%s.%zu",
                        file_path_.data(),
                        dst_idx - 1U
                    );
                }
                (void)std::snprintf(
                    new_path.data(),
                    new_path.size(),
                    "%s.%zu",
                    file_path_.data(),
                    dst_idx
                );

                (void)::unlink(new_path.data());
                if (::rename(old_path.data(), new_path.data()) != 0 && errno != ENOENT)
                    write_errors_.fetch_add(1, std::memory_order_relaxed);
            }
        }

        const int flags = O_WRONLY | O_CREAT | O_CLOEXEC | O_TRUNC;
        fd_ = ::open(file_path_.data(), flags, 0644);
        if (fd_ < 0)
        {
            write_errors_.fetch_add(1, std::memory_order_relaxed);
            return;
        }
        file_size_.store(0U, std::memory_order_relaxed);
    }

    /* =============================== Logger =============================== */

    inline Logger::Logger(std::string_view name, LogLevel::level lvl):
        Logger(name, lvl, Options {})
    {}

    inline Logger::Logger(std::string_view name, LogLevel::level lvl, const Options& options):
        options_(options),
        normal_queue_(options.normal_capacity),
        critical_queue_(options.critical_capacity),
        threshold_level_(lvl)
    {
        static_assert(
            std::is_default_constructible_v<LogEvent>,
            "LogEvent must be default constructible for MpmcQueue storage"
        );
        static_assert(
            std::is_nothrow_move_assignable_v<LogEvent>
                && std::is_nothrow_copy_assignable_v<LogEvent>,
            "LogEvent must be nothrow assignable for lock-free MpmcQueue push/pop"
        );
        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free,
            "Logger requires lock-free std::atomic<std::uint64_t>"
        );

        name_len_ = details::copyBounded(name_, name.empty() ? std::string_view("root") : name);
        initHostname();
    }

    inline Logger::~Logger()
    {
        if (active_worker_logger_ == this)
            std::terminate();

        flush();
        stop();
    }

    inline void Logger::initHostname() noexcept
    {
        std::array<char, LogEvent::kHostCapacity + 1> buf {};
        std::string_view host = "unknown";
        if (::gethostname(buf.data(), LogEvent::kHostCapacity) == 0)
        {
            buf[LogEvent::kHostCapacity] = '\0';
            const std::size_t len = std::strlen(buf.data());
            if (len > 0U)
                host = std::string_view(buf.data(), len);
        }

        config_slots_[0].data.host_len = details::copyBounded(config_slots_[0].data.host, host);
        config_slots_[1].data = config_slots_[0].data;
    }

    inline std::uint32_t Logger::acquireConfigSlot() const noexcept
    {
        while (true)
        {
            const std::uint32_t idx = active_config_slot_.load(std::memory_order_seq_cst);
            /* seq_cst pairs with updateConfig store/load against ARM64 StoreLoad reordering */
            config_slots_[idx].readers.fetch_add(1U, std::memory_order_seq_cst);
            if (active_config_slot_.load(std::memory_order_seq_cst) == idx)
                return idx;
            config_slots_[idx].readers.fetch_sub(1U, std::memory_order_release);
        }
    }

    inline void Logger::releaseConfigSlot(std::uint32_t idx) const noexcept
    {
        config_slots_[idx].readers.fetch_sub(1U, std::memory_order_release);
    }

    template<typename Mutator>
    inline void Logger::updateConfig(Mutator&& mutator) noexcept
    {
        std::lock_guard<std::mutex> lk(config_mtx_);
        const std::uint32_t curr = active_config_slot_.load(std::memory_order_relaxed);
        const std::uint32_t next = curr ^ 1U;

        /* wait for any readers still referencing the inactive slot from an earlier flip */
        while (config_slots_[next].readers.load(std::memory_order_seq_cst) != 0U)
            std::this_thread::yield();

        config_slots_[next].data = config_slots_[curr].data;
        mutator(config_slots_[next].data);

        const bool any_filter = config_slots_[next].data.active_tag_lvl_count != 0U
            || config_slots_[next].data.filter_tag_len != 0U
            || config_slots_[next].data.filter_kw_len != 0U;

        /* publish updated slot before updating fast-path filter flag */
        active_config_slot_.store(next, std::memory_order_seq_cst);
        filters_active_.store(any_filter, std::memory_order_release);
    }

    inline void Logger::start()
    {
        if (!options_.async)
        {
            submission_state_.fetch_and(~kStoppedMask, std::memory_order_release);
            return;
        }

        std::lock_guard<std::mutex> lk(lifecycle_mtx_);
        if (running_.load(std::memory_order_acquire))
            return;

        if (worker_.joinable())
        {
            if (active_worker_logger_ == this)
            {
                throw std::invalid_argument(
                    "Logger::start cannot join worker from its own callback"
                );
            }
            worker_.join();
        }

        submission_state_.fetch_and(~kStoppedMask, std::memory_order_release);
        /* publish running state before launching background worker thread */
        running_.store(true, std::memory_order_release);
        try
        {
            worker_ = std::thread([this]() noexcept { workerLoop(); });
        } catch (...)
        {
            running_.store(false, std::memory_order_release);
            throw;
        }
    }

    inline void Logger::stop()
    {
        if (active_worker_logger_ == this)
            throw std::invalid_argument("Logger::stop cannot be called from an appender callback");

        /* close producer admission before draining in-flight submissions */
        submission_state_.fetch_or(kStoppedMask, std::memory_order_acq_rel);

        auto state = submission_state_.load(std::memory_order_acquire);
        while ((state & ~kStoppedMask) != 0U)
        {
            submission_state_.wait(state, std::memory_order_acquire);
            state = submission_state_.load(std::memory_order_acquire);
        }

        {
            std::lock_guard<std::mutex> lk(lifecycle_mtx_);
            running_.store(false, std::memory_order_release);
            /* wake worker so it drains remaining items and exits */
            work_seq_.fetch_add(1U, std::memory_order_seq_cst);
            work_seq_.notify_all();
            if (worker_.joinable())
                worker_.join();
        }

        /* drain any events queued when worker was never started */
        while (drainBatch() > 0U)
        {}

        flushAllAppenders();
    }

    inline void Logger::flush() noexcept
    {
        if (active_worker_logger_ == this)
            return;

        if (options_.async)
        {
            if (running_.load(std::memory_order_acquire))
            {
                /* capture exact MpmcQueue write watermarks at flush entry */
                const std::uint64_t normal_target = normal_queue_.getWritePosition();
                const std::uint64_t critical_target = critical_queue_.getWritePosition();

                while (running_.load(std::memory_order_acquire))
                {
                    const std::uint64_t fseq = flush_seq_.load(std::memory_order_seq_cst);
                    const bool normal_done =
                        normal_completed_.load(std::memory_order_acquire) >= normal_target;
                    const bool critical_done =
                        critical_completed_.load(std::memory_order_acquire) >= critical_target;
                    if (normal_done && critical_done)
                        break;

                    /* nudge worker in case a producer just finished publishing */
                    work_seq_.fetch_add(1U, std::memory_order_seq_cst);
                    work_seq_.notify_one();
                    flush_seq_.wait(fseq, std::memory_order_seq_cst);
                }
            }
            else
            {
                while (drainBatch() > 0U)
                {}
            }
        }

        flushAllAppenders();
    }

    inline void Logger::setOutputEnabled(bool enabled) noexcept
    {
        output_enabled_.store(enabled, std::memory_order_release);
    }

    inline bool Logger::isOutputEnabled() const noexcept
    {
        return output_enabled_.load(std::memory_order_acquire);
    }

    inline void Logger::setThresholdLevel(LogLevel::level lvl) noexcept
    {
        threshold_level_.store(lvl, std::memory_order_release);
    }

    inline LogLevel::level Logger::getThresholdLevel() const noexcept
    {
        return threshold_level_.load(std::memory_order_acquire);
    }

    inline const Logger::tag_level_entry_t*
    Logger::findTagLevelEntry(const filter_config_t& cfg, std::string_view clipped_tag) noexcept
    {
        if (cfg.active_tag_lvl_count == 0U || clipped_tag.empty())
            return nullptr;
        for (const auto& entry: cfg.tag_levels)
        {
            if (entry.used && std::string_view(entry.tag.data(), entry.tag_len) == clipped_tag)
                return &entry;
        }
        return nullptr;
    }

    inline LogEvent Logger::makeEvent(
        LogLevel::level lvl,
        std::string_view tag,
        const std::source_location& loc
    ) noexcept
    {
        LogEvent event;
        event.captureRuntimeContext();
        event.setLogLevel(lvl);
        event.setSourceLocation(loc);
        event.setTag(tag);
        return event;
    }

    inline bool Logger::setTagLevel(std::string_view tag, LogLevel::level lvl) noexcept
    {
        if (tag.empty())
            return false;

        const std::string_view clipped = details::clipTag(tag);
        bool ok = false;
        updateConfig([&](filter_config_t& cfg) noexcept {
            tag_level_entry_t* match = nullptr;
            tag_level_entry_t* free_slot = nullptr;
            for (auto& entry: cfg.tag_levels)
            {
                if (entry.used && std::string_view(entry.tag.data(), entry.tag_len) == clipped)
                {
                    match = &entry;
                    break;
                }
                if (!entry.used && free_slot == nullptr)
                    free_slot = &entry;
            }

            if (lvl == LogLevel::level::VERBOSE)
            {
                if (match != nullptr)
                {
                    *match = {};
                    --cfg.active_tag_lvl_count;
                }
                ok = true;
                return;
            }

            tag_level_entry_t* target = match != nullptr ? match : free_slot;
            if (target == nullptr)
            {
                ok = false;
                return;
            }
            if (!target->used)
                ++cfg.active_tag_lvl_count;
            target->used = true;
            target->level = lvl;
            target->tag_len = details::copyBounded(target->tag, clipped);
            ok = true;
        });
        return ok;
    }

    inline LogLevel::level Logger::getTagLevel(std::string_view tag) const noexcept
    {
        if (tag.empty())
            return LogLevel::level::VERBOSE;

        const std::uint32_t idx = acquireConfigSlot();
        const auto* entry = findTagLevelEntry(config_slots_[idx].data, details::clipTag(tag));
        const LogLevel::level result =
            entry != nullptr ? entry->level : LogLevel::level::VERBOSE;
        releaseConfigSlot(idx);
        return result;
    }

    inline void Logger::clearTagLevels() noexcept
    {
        updateConfig([](filter_config_t& cfg) noexcept {
            cfg.tag_levels = {};
            cfg.active_tag_lvl_count = 0U;
        });
    }

    inline void Logger::setFilterTag(std::string_view tag) noexcept
    {
        updateConfig([&](filter_config_t& cfg) noexcept {
            cfg.filter_tag_len = details::copyBounded(cfg.filter_tag, tag);
        });
    }

    inline void Logger::setFilterKeyword(std::string_view keyword) noexcept
    {
        updateConfig([&](filter_config_t& cfg) noexcept {
            cfg.filter_kw_len = details::copyBounded(cfg.filter_kw, keyword);
        });
    }

    inline void Logger::setHostname(std::string_view hostname) noexcept
    {
        updateConfig([&](filter_config_t& cfg) noexcept {
            cfg.host_len = details::copyBounded(cfg.host, hostname);
        });
    }

    inline std::size_t Logger::copyHostname(char* out, std::size_t capacity) const noexcept
    {
        if (out == nullptr || capacity == 0U)
            return 0U;

        const std::uint32_t idx = acquireConfigSlot();
        const auto& cfg = config_slots_[idx].data;
        const std::size_t max_copy = capacity - 1U;
        const std::size_t len = cfg.host_len < max_copy ? cfg.host_len : max_copy;
        if (len > 0U)
            std::memcpy(out, cfg.host.data(), len);
        out[len] = '\0';
        releaseConfigSlot(idx);
        return len;
    }

    inline std::string_view Logger::getName() const noexcept
    {
        return std::string_view(name_.data(), name_len_);
    }

    inline void Logger::setAppender(BaseAppender* appender)
    {
        if (appender == nullptr)
            throw std::invalid_argument("Logger::setAppender requires a non-null appender");

        std::lock_guard<std::mutex> lk(appender_list_mtx_);
        for (std::size_t i = 0U; i < appender_count_; ++i)
        {
            if (appenders_[i] == appender)
                throw std::invalid_argument("Logger::setAppender duplicate appender");
        }
        if (appender_count_ >= kMaxAppenders)
            throw std::invalid_argument("Logger::setAppender appender table is full");

        appenders_[appender_count_++] = appender;
    }

    inline void Logger::removeAppender(BaseAppender* appender)
    {
        std::lock_guard<std::mutex> lk(appender_list_mtx_);
        for (std::size_t i = 0U; i < appender_count_; ++i)
        {
            if (appenders_[i] == appender)
            {
                for (std::size_t j = i + 1U; j < appender_count_; ++j)
                    appenders_[j - 1U] = appenders_[j];
                appenders_[--appender_count_] = nullptr;
                return;
            }
        }
        throw std::invalid_argument("Logger::removeAppender appender not found");
    }

    inline void Logger::clearAppenders() noexcept
    {
        std::lock_guard<std::mutex> lk(appender_list_mtx_);
        appenders_.fill(nullptr);
        appender_count_ = 0U;
    }

    inline bool Logger::passesPreFilter(LogLevel::level lvl, std::string_view tag) const noexcept
    {
        if (!output_enabled_.load(std::memory_order_acquire))
            return false;
        if (lvl == LogLevel::level::UNKNOWN || lvl >= LogLevel::level::OFF)
            return false;
        if (lvl < threshold_level_.load(std::memory_order_acquire))
            return false;

        /* common fast path: no per-tag or substring filters configured */
        if (!filters_active_.load(std::memory_order_acquire))
            return true;

        const std::uint32_t idx = acquireConfigSlot();
        const auto& cfg = config_slots_[idx].data;
        bool pass = true;

        if (cfg.filter_tag_len != 0U)
        {
            const std::string_view req_tag(cfg.filter_tag.data(), cfg.filter_tag_len);
            if (tag.find(req_tag) == std::string_view::npos)
                pass = false;
        }

        if (pass)
        {
            const auto* entry = findTagLevelEntry(cfg, details::clipTag(tag));
            if (entry != nullptr && lvl < entry->level)
                pass = false;
        }

        releaseConfigSlot(idx);
        return pass;
    }

    inline bool Logger::passesKeywordFilter(std::string_view msg) const noexcept
    {
        if (!filters_active_.load(std::memory_order_acquire))
            return true;

        const std::uint32_t idx = acquireConfigSlot();
        const auto& cfg = config_slots_[idx].data;
        bool pass = true;
        if (cfg.filter_kw_len != 0U)
        {
            const std::string_view kw(cfg.filter_kw.data(), cfg.filter_kw_len);
            if (msg.find(kw) == std::string_view::npos)
                pass = false;
        }
        releaseConfigSlot(idx);
        return pass;
    }

    inline bool Logger::submitValidated(LogEvent& event) noexcept
    {
        /* relaxed: seq_ is a monotonic event identifier synchronized by the queue release store */
        event.setSeq(seq_counter_.fetch_add(1U, std::memory_order_relaxed) + 1U);

        if (!options_.async)
        {
            std::array<BaseAppender*, kMaxAppenders> snapshot {};
            const std::size_t count = snapshotAppenders(snapshot);
            std::lock_guard<std::mutex> call_lk(appender_call_mtx_);
            dispatchEvent(event, snapshot, count);
            return true;
        }

        if (!beginSubmission())
            return false;

        const bool critical = event.getLogLevel() >= LogLevel::level::ERROR;
        auto& queue = critical ? critical_queue_ : normal_queue_;
        if (!queue.push(event))
        {
            auto& dropped = critical ? critical_dropped_ : normal_dropped_;
            dropped.fetch_add(1U, std::memory_order_relaxed);
            finishSubmission();
            return false;
        }

        /* seq_cst pairs with workerLoop's work_seq_ load before wait() to prevent lost wakeups */
        work_seq_.fetch_add(1U, std::memory_order_seq_cst);
        work_seq_.notify_one();
        finishSubmission();
        return true;
    }

    inline bool Logger::submit(const LogEvent& event) noexcept
    {
        if (!passesPreFilter(event.getLogLevel(), event.getTag()))
            return false;
        if (!passesKeywordFilter(event.getMsg()))
            return false;

        LogEvent stamped = event;
        if (stamped.getMonotonicUs() == 0U && stamped.getRealtimeUs() == 0)
            stamped.captureRuntimeContext();
        return submitValidated(stamped);
    }

    inline bool Logger::log(
        LogLevel::level lvl,
        std::string_view tag,
        std::string_view msg,
        const std::source_location& loc
    ) noexcept
    {
        if (!passesPreFilter(lvl, tag) || !passesKeywordFilter(msg))
            return false;

        LogEvent event = makeEvent(lvl, tag, loc);
        event.setMsg(msg);
        return submitValidated(event);
    }

    inline bool Logger::logPrintf(
        LogLevel::level lvl,
        std::string_view tag,
        const std::source_location& loc,
        const char* fmt,
        ...
    ) noexcept
    {
        if (fmt == nullptr || !passesPreFilter(lvl, tag))
            return false;

        LogEvent event = makeEvent(lvl, tag, loc);
        va_list args;
        va_start(args, fmt);
        event.formatMsgV(fmt, args);
        va_end(args);

        if (!passesKeywordFilter(event.getMsg()))
            return false;
        return submitValidated(event);
    }

#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
    template<typename... Args>
    inline bool Logger::logFormat(
        LogLevel::level lvl,
        std::string_view tag,
        const std::source_location& loc,
        std::format_string<Args...> fmt,
        Args&&... args
    )
    {
        if (!passesPreFilter(lvl, tag))
            return false;

        LogEvent event = makeEvent(lvl, tag, loc);
        event.formatMsg(fmt, std::forward<Args>(args)...);

        if (!passesKeywordFilter(event.getMsg()))
            return false;
        return submitValidated(event);
    }
#endif

    inline void Logger::hexdump(
        std::string_view tag,
        std::string_view name,
        std::uint8_t width,
        const void* buf,
        std::size_t size,
        const std::source_location& loc
    ) noexcept
    {
        if (buf == nullptr || size == 0U || !passesPreFilter(LogLevel::level::DEBUG, tag))
            return;

        static constexpr char kHexDigits[] = "0123456789ABCDEF";
        const std::size_t cols = width == 0U ? 16U : (width > 32U ? 32U : width);
        const auto* bytes = static_cast<const std::uint8_t*>(buf);

        for (std::size_t offset = 0U; offset < size; offset += cols)
        {
            std::array<char, LogEvent::kMsgCapacity + 1U> line {};
            details::line_builder_t builder { line.data(), LogEvent::kMsgCapacity, 0U };

            std::array<char, 64> header {};
            const int hlen = std::snprintf(
                header.data(),
                header.size(),
                "HEX %.*s: %04zX-%04zX: ",
                static_cast<int>(name.size() < 24U ? name.size() : 24U),
                name.data(),
                offset,
                offset + cols - 1U
            );
            if (hlen > 0)
                builder.appendView(std::string_view(header.data(), static_cast<std::size_t>(hlen)));

            for (std::size_t j = 0U; j < cols; ++j)
            {
                if (offset + j < size)
                {
                    const std::uint8_t b = bytes[offset + j];
                    builder.appendChar(kHexDigits[b >> 4U]);
                    builder.appendChar(kHexDigits[b & 0x0FU]);
                    builder.appendChar(' ');
                }
                else
                {
                    builder.appendView("   ");
                }
                if ((j + 1U) % 8U == 0U)
                    builder.appendChar(' ');
            }

            builder.appendChar(' ');
            for (std::size_t j = 0U; j < cols && (offset + j) < size; ++j)
            {
                const std::uint8_t ch = bytes[offset + j];
                builder.appendChar((ch >= 0x20U && ch <= 0x7EU) ? static_cast<char>(ch) : '.');
            }

            line[builder.size] = '\0';
            (void)log(
                LogLevel::level::DEBUG,
                tag,
                std::string_view(line.data(), builder.size),
                loc
            );
        }
    }

    inline void Logger::setAssertHook(AssertHook hook) noexcept
    {
        assert_hook_.store(hook, std::memory_order_release);
    }

    inline void
    Logger::assertFailed(std::string_view expression, const std::source_location& loc) noexcept
    {
        const AssertHook hook = assert_hook_.load(std::memory_order_acquire);
        if (hook != nullptr)
        {
            hook(expression, loc);
            return;
        }

        std::array<char, LogEvent::kMsgCapacity + 1U> msg {};
        const int len = std::snprintf(
            msg.data(),
            msg.size(),
            "(%.*s) assertion failed",
            static_cast<int>(expression.size() < 192U ? expression.size() : 192U),
            expression.data()
        );
        if (len > 0)
        {
            (void)log(
                LogLevel::level::FATAL,
                "assert",
                std::string_view(msg.data(), static_cast<std::size_t>(len)),
                loc
            );
            flush();
        }
    }

    inline std::uint64_t Logger::getDroppedCount() const noexcept
    {
        return normal_dropped_.load(std::memory_order_relaxed)
            + critical_dropped_.load(std::memory_order_relaxed);
    }

    inline std::uint64_t Logger::getNormalDroppedCount() const noexcept
    {
        return normal_dropped_.load(std::memory_order_relaxed);
    }

    inline std::uint64_t Logger::getCriticalDroppedCount() const noexcept
    {
        return critical_dropped_.load(std::memory_order_relaxed);
    }

    inline bool Logger::beginSubmission() noexcept
    {
        auto state = submission_state_.load(std::memory_order_acquire);
        while ((state & kStoppedMask) == 0U)
        {
            if (submission_state_.compare_exchange_weak(
                    state,
                    state + 1U,
                    std::memory_order_acq_rel,
                    std::memory_order_acquire
                ))
            {
                return true;
            }
        }
        return false;
    }

    inline void Logger::finishSubmission() noexcept
    {
        const auto prev = submission_state_.fetch_sub(1U, std::memory_order_release);
        /* only wake stop() when admission is closed and this was the last active producer */
        if ((prev & kStoppedMask) != 0U && (prev & ~kStoppedMask) == 1U)
            submission_state_.notify_all();
    }

    inline std::size_t
    Logger::snapshotAppenders(std::array<BaseAppender*, kMaxAppenders>& out) const noexcept
    {
        std::lock_guard<std::mutex> lk(appender_list_mtx_);
        for (std::size_t i = 0U; i < appender_count_; ++i)
            out[i] = appenders_[i];
        return appender_count_;
    }

    inline void Logger::flushAllAppenders() noexcept
    {
        std::array<BaseAppender*, kMaxAppenders> snapshot {};
        const std::size_t count = snapshotAppenders(snapshot);
        std::lock_guard<std::mutex> call_lk(appender_call_mtx_);
        for (std::size_t i = 0U; i < count; ++i)
            snapshot[i]->flush();
    }

    inline void Logger::dispatchEvent(
        LogEvent& event,
        const std::array<BaseAppender*, kMaxAppenders>& snapshot,
        std::size_t count
    ) noexcept
    {
        if (event.getHostname().empty())
        {
            const std::uint32_t idx = acquireConfigSlot();
            const auto& cfg = config_slots_[idx].data;
            event.setHostname(std::string_view(cfg.host.data(), cfg.host_len));
            releaseConfigSlot(idx);
        }

        for (std::size_t i = 0U; i < count; ++i)
            snapshot[i]->append(event);
    }

    inline std::size_t Logger::drainBatch() noexcept
    {
        std::array<BaseAppender*, kMaxAppenders> snapshot {};
        const std::size_t app_count = snapshotAppenders(snapshot);

        std::lock_guard<std::mutex> call_lk(appender_call_mtx_);

        /* prioritize critical events (8:1) while preserving normal progress */
        std::size_t critical_budget = 8U;
        std::size_t normal_budget = 1U;
        std::size_t processed = 0U;
        LogEvent event;

        for (; processed < 64U; ++processed)
        {
            bool is_critical = false;
            if (critical_budget != 0U && critical_queue_.pop(event))
            {
                --critical_budget;
                is_critical = true;
            }
            else if (normal_budget != 0U && normal_queue_.pop(event))
            {
                critical_budget = 8U;
                normal_budget = 1U;
            }
            else if (critical_queue_.pop(event))
            {
                critical_budget = 7U;
                is_critical = true;
            }
            else if (normal_queue_.pop(event))
            {
                critical_budget = 8U;
                normal_budget = 0U;
            }
            else
            {
                break;
            }

            dispatchEvent(event, snapshot, app_count);

            auto& completed = is_critical ? critical_completed_ : normal_completed_;
            completed.fetch_add(1U, std::memory_order_release);
        }

        if (processed > 0U)
        {
            flush_seq_.fetch_add(1U, std::memory_order_seq_cst);
            flush_seq_.notify_all();
        }
        return processed;
    }

    inline void Logger::workerLoop() noexcept
    {
        active_worker_logger_ = this;

        while (true)
        {
            const std::uint64_t seq = work_seq_.load(std::memory_order_seq_cst);
            if (drainBatch() > 0U)
                continue;

            if (!running_.load(std::memory_order_acquire))
            {
                /* drain any remaining queued items after stop() waited for active submissions */
                while (drainBatch() > 0U)
                {}
                flush_seq_.fetch_add(1U, std::memory_order_seq_cst);
                flush_seq_.notify_all();
                active_worker_logger_ = nullptr;
                return;
            }

            work_seq_.wait(seq, std::memory_order_seq_cst);
        }
    }

    /* =========================== LoggerManager ============================ */

    inline LoggerManager& LoggerManager::getInstance()
    {
        static LoggerManager instance;
        return instance;
    }

    inline Logger& LoggerManager::getRootLogger() noexcept
    {
        return root_logger_;
    }

    inline LoggerManager::LoggerManager():
        default_console_("stdout"),
        root_logger_("root", LogLevel::level::VERBOSE)
    {
        root_logger_.setAppender(&default_console_);
        root_logger_.start();
    }

    inline LoggerManager::~LoggerManager()
    {
        root_logger_.flush();
        root_logger_.stop();
        root_logger_.clearAppenders();
    }

    inline Logger& getLogger()
    {
        return LoggerManager::getInstance().getRootLogger();
    }

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__LOGGER_IMPL_HPP
