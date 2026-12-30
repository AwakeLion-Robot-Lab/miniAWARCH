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

// C++ standard library
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <exception>
#include <limits>
#include <memory>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <limits.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/utils/logger.hpp"

namespace mar {
namespace utils {
    namespace details {
        namespace logger_detail {
        template<std::size_t N>
        inline std::uint16_t copyBounded(
            std::array<char, N>& dst,
            std::string_view src,
            bool* truncated = nullptr
        ) noexcept
        {
            static_assert(N >= 1U, "destination buffer must fit at least NUL");
            constexpr std::size_t kMaxLen = N - 1U;
            const bool clipped = src.size() > kMaxLen;
            const std::size_t len = clipped ? kMaxLen : src.size();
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
            if (::clock_gettime(clock_id, &ts) != 0) // GCOVR_EXCL_BR_LINE
                return 0; // GCOVR_EXCL_LINE
            return static_cast<std::int64_t>(ts.tv_sec) * 1000000LL
                + static_cast<std::int64_t>(ts.tv_nsec / 1000L);
        }

        inline std::uint64_t monotonicNs() noexcept
        {
            struct timespec ts {};
            if (::clock_gettime(CLOCK_MONOTONIC, &ts) != 0) // GCOVR_EXCL_BR_LINE
                return 0U; // GCOVR_EXCL_LINE
            return static_cast<std::uint64_t>(ts.tv_sec) * 1000000000ULL
                + static_cast<std::uint64_t>(ts.tv_nsec);
        }

        inline int remainingTimeoutMs(std::uint64_t deadline_ns) noexcept
        {
            const std::uint64_t now_ns = monotonicNs();
            if (now_ns >= deadline_ns)
                return 0;
            const std::uint64_t rem_ms = (deadline_ns - now_ns + 999999ULL) / 1000000ULL;
            constexpr auto kMaxInt = static_cast<std::uint64_t>(std::numeric_limits<int>::max());
            return rem_ms > kMaxInt ? std::numeric_limits<int>::max() : static_cast<int>(rem_ms);
        }

        inline int pollWritable(int fd, int timeout_ms, short& revents) noexcept
        {
            pollfd pfd {};
            pfd.fd = fd;
            pfd.events = POLLOUT;
            const int rc = ::poll(&pfd, 1U, timeout_ms);
            revents = pfd.revents;
            return rc;
        }

        inline std::atomic<std::uint64_t>& forkEpochStorage() noexcept
        {
            static std::atomic<std::uint64_t> epoch { 0ULL };
            return epoch;
        }

        inline void onForkChild() noexcept
        {
            forkEpochStorage().fetch_add(1ULL, std::memory_order_relaxed);
        }

        inline std::uint64_t currentForkEpoch() noexcept
        {
            static const int atfork_registered = ::pthread_atfork(nullptr, nullptr, &onForkChild);
            (void)atfork_registered;
            return forkEpochStorage().load(std::memory_order_relaxed);
        }

        inline std::uint32_t currentPid() noexcept
        {
            struct pid_cache_t {
                std::uint64_t epoch { std::numeric_limits<std::uint64_t>::max() };
                std::uint32_t pid { 0U };
            };
            thread_local pid_cache_t cache {};
            const std::uint64_t epoch = currentForkEpoch();
            if (cache.epoch != epoch)
            {
                cache.pid = static_cast<std::uint32_t>(::getpid());
                cache.epoch = epoch;
            }
            return cache.pid;
        }

        inline std::uint32_t currentTid() noexcept
        {
            struct tid_cache_t {
                std::uint64_t epoch { std::numeric_limits<std::uint64_t>::max() };
                std::uint32_t tid { 0U };
            };
            thread_local tid_cache_t cache {};
            const std::uint64_t epoch = currentForkEpoch();
            if (cache.epoch != epoch)
            {
#if defined(SYS_gettid)
                cache.tid = static_cast<std::uint32_t>(::syscall(SYS_gettid));
#else
                cache.tid = static_cast<std::uint32_t>(
                    reinterpret_cast<std::uintptr_t>(::pthread_self())
                );
#endif
                cache.epoch = epoch;
            }
            return cache.tid;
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

            void appendInt(std::int64_t value) noexcept
            {
                if (value < 0)
                {
                    appendChar('-');
                    /* negate via unsigned arithmetic to avoid INT64_MIN overflow */
                    appendUint(static_cast<std::uint64_t>(-(value + 1)) + 1ULL);
                    return;
                }
                appendUint(static_cast<std::uint64_t>(value));
            }

            void appendJSONString(
                std::string_view view,
                std::size_t max_escaped_bytes = std::numeric_limits<std::size_t>::max()
            ) noexcept
            {
                static constexpr char kHex[] = "0123456789abcdef";
                appendChar('"');
                std::size_t written = 0U;
                for (const char ch: view)
                {
                    const auto uch = static_cast<unsigned char>(ch);
                    char esc = '\0';
                    switch (uch)
                    {
                        case '"':
                            esc = '"';
                            break;
                        case '\\':
                            esc = '\\';
                            break;
                        case '\b':
                            esc = 'b';
                            break;
                        case '\f':
                            esc = 'f';
                            break;
                        case '\n':
                            esc = 'n';
                            break;
                        case '\r':
                            esc = 'r';
                            break;
                        case '\t':
                            esc = 't';
                            break;
                        default:
                            break;
                    }

                    const std::size_t need = esc != '\0' ? 2U : (uch < 0x20U ? 6U : 1U);
                    if (written + need > max_escaped_bytes || size + need + 1U > capacity)
                        break;

                    if (need == 1U)
                    {
                        data[size++] = ch;
                    }
                    else if (need == 2U)
                    {
                        data[size++] = '\\';
                        data[size++] = esc;
                    }
                    else
                    {
                        data[size++] = '\\';
                        data[size++] = 'u';
                        data[size++] = '0';
                        data[size++] = '0';
                        data[size++] = kHex[(uch >> 4U) & 0x0FU];
                        data[size++] = kHex[uch & 0x0FU];
                    }
                    written += need;
                }
                appendChar('"');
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
                    if (errno == EINTR) // GCOVR_EXCL_BR_LINE
                        continue; // GCOVR_EXCL_LINE
                    return false;
                }
                if (rc == 0) // GCOVR_EXCL_BR_LINE
                    return false; // GCOVR_EXCL_LINE
                written += static_cast<std::size_t>(rc);
            }
            return true;
        }

        [[noreturn]] inline void throwErrno(const char* what)
        {
            throw std::system_error(errno, std::generic_category(), what);
        }

        inline std::size_t pageSizeBytes() noexcept
        {
#if defined(_SC_PAGESIZE)
            const long ps = ::sysconf(_SC_PAGESIZE);
            if (ps > 0) // GCOVR_EXCL_BR_LINE
                return static_cast<std::size_t>(ps);
#endif
            return 4096U; // GCOVR_EXCL_LINE
        }

        inline std::size_t roundUpToMultiple(std::size_t value, std::size_t unit) noexcept
        {
            if (unit <= 1U)
                return value;
            if (isPow2(unit))
                return alignUp(value, unit);
            const std::size_t rem = value % unit;
            if (rem == 0U)
                return value;
            const std::size_t add = unit - rem;
            if (value > std::numeric_limits<std::size_t>::max() - add)
                return 0U;
            return value + add;
        }

        struct pthread_attr_guard_t {
            pthread_attr_t attr {};

            pthread_attr_guard_t()
            {
                const int rc = ::pthread_attr_init(&attr);
                if (rc != 0) // GCOVR_EXCL_BR_LINE
                { // GCOVR_EXCL_START
                    throw std::system_error(
                        rc,
                        std::generic_category(),
                        "Logger::start failed to initialize pthread_attr_t"
                    );
                } // GCOVR_EXCL_STOP
            }

            ~pthread_attr_guard_t()
            {
                (void)::pthread_attr_destroy(&attr);
            }

            pthread_attr_guard_t(const pthread_attr_guard_t&) = delete;
            pthread_attr_guard_t& operator=(const pthread_attr_guard_t&) = delete;
        };
        } // namespace logger_detail
    } // namespace details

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

    inline void LogEvent::captureRuntimeContext() noexcept
    {
        monotonic_us_ =
            static_cast<std::uint64_t>(details::logger_detail::clockUs(CLOCK_MONOTONIC));
        realtime_us_ = details::logger_detail::clockUs(CLOCK_REALTIME);
        pid_ = details::logger_detail::currentPid();
        tid_ = details::logger_detail::currentTid();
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
        host_len_ = details::logger_detail::copyBounded(host_, hostname);
    }

    inline void LogEvent::setTag(std::string_view tag) noexcept
    {
        tag_len_ = details::logger_detail::copyBounded(tag_, tag);
    }

    inline void LogEvent::setMsg(std::string_view msg) noexcept
    {
        msg_len_ = details::logger_detail::copyBounded(msg_, msg, &truncated_);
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

    inline std::uint32_t LogEvent::getPID() const noexcept
    {
        return pid_;
    }

    inline std::uint32_t LogEvent::getTID() const noexcept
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

    inline void BaseAppender::setColorEnabled(bool enable) noexcept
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

        details::logger_detail::line_builder_t builder { out, capacity - suffix_len - 1U, 0U };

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
            constexpr std::size_t kPadWidth = LogEvent::kTagCapacity / 2U;
            if (tag.size() < kPadWidth)
            {
                for (std::size_t i = tag.size(); i < kPadWidth; ++i)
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
                if (::localtime_r(&secs, &local_tm) != nullptr) // GCOVR_EXCL_BR_LINE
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
                        millis < 0 ? 0 : millis // GCOVR_EXCL_BR_LINE
                    );
                    if (n > 0) // GCOVR_EXCL_BR_LINE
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
                builder.appendUint(event.getPID());
                need_space = true;
            }

            if ((mask & LOG_FMT_T_INFO) != 0U)
            {
                if (need_space)
                    builder.appendChar(' ');
                builder.appendChar('T');
                builder.appendUint(event.getTID());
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

    inline ConsoleAppender::ConsoleAppender(std::string_view stream_type):
        BaseAppender(LogLevel::level::VERBOSE, kLogFmtDefault, true),
        fd_(resolveStreamFd(stream_type))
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
        if (len == 0U) // GCOVR_EXCL_BR_LINE
            return; // GCOVR_EXCL_LINE

        if (!details::logger_detail::writeAllFd(fd_, line.data(), len))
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
        if (len == 0U) // GCOVR_EXCL_BR_LINE
            return; // GCOVR_EXCL_LINE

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

        if (len > buffer_.size()) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            if (writeRawLocked(line.data(), len))
            {
                if (limit > 0U && file_size_.load(std::memory_order_relaxed) >= limit)
                    rotateFileLocked();
            }
        } // GCOVR_EXCL_STOP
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

        for (std::size_t i = 1U; i < file_path_len_; ++i)
        {
            if (dir_buf[i] == '/')
            {
                dir_buf[i] = '\0';
                if (::mkdir(dir_buf.data(), 0755) != 0 && errno != EEXIST)
                {
                    details::logger_detail::throwErrno(
                        "FileAppender failed to create parent directory"
                    );
                }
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
            details::logger_detail::throwErrno("FileAppender failed to open log file");

        if (is_trunc)
        {
            file_size_.store(0U, std::memory_order_relaxed);
            return;
        }

        struct stat st {};
        if (::fstat(fd_, &st) != 0) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            const int saved_errno = errno;
            (void)::close(fd_);
            fd_ = -1;
            errno = saved_errno;
            details::logger_detail::throwErrno("FileAppender failed to stat log file");
        } // GCOVR_EXCL_STOP
        file_size_.store(
            st.st_size > 0 ? static_cast<std::size_t>(st.st_size) : 0U,
            std::memory_order_relaxed
        );
    }

    inline bool FileAppender::writeRawLocked(const char* data, std::size_t len) noexcept
    {
        if (fd_ < 0) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            write_errors_.fetch_add(1, std::memory_order_relaxed);
            return false;
        } // GCOVR_EXCL_STOP

        if (!details::logger_detail::writeAllFd(fd_, data, len))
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
        if (fd_ >= 0) // GCOVR_EXCL_BR_LINE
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

    inline TCPAppender::TCPAppender(std::string_view host, std::uint16_t port):
        TCPAppender(host, port, Option {})
    {}

    inline TCPAppender::TCPAppender(
        std::string_view host,
        std::uint16_t port,
        const Option& option
    ):
        BaseAppender(LogLevel::level::VERBOSE, kLogFmtDefault, false),
        options_(option),
        port_(port)
    {
        if (host.empty() || host.size() > kHostCapacity)
        {
            throw std::invalid_argument("TCPAppender host must be non-empty and <= kHostCapacity");
        }
        if (port == 0U)
            throw std::invalid_argument("TCPAppender port must be non-zero");
        if (option.format != TCPLogFormat::JSONLine && option.format != TCPLogFormat::PlainText)
            throw std::invalid_argument("TCPAppender format must be JSONLine or PlainText");

        host_len_ = details::logger_detail::copyBounded(host_, host);

        resolveEndpoint();

        std::lock_guard<std::mutex> lk(tcp_mtx_);
        (void)connectLocked(false);
    }

    inline TCPAppender::~TCPAppender()
    {
        std::lock_guard<std::mutex> lk(tcp_mtx_);
        closeSocketLocked();
    }

    inline void TCPAppender::append(const LogEvent& event) noexcept
    {
        if (event.getLogLevel() < getThresholdLevel())
            return;

        constexpr std::size_t kBufSize =
            kJSONBufferCapacity > kLineBufferCapacity ? kJSONBufferCapacity : kLineBufferCapacity;
        std::array<char, kBufSize> buf {};
        const std::size_t len = options_.format == TCPLogFormat::JSONLine
            ? formatJSONLine(buf.data(), buf.size(), event)
            : formatEvent(buf.data(), buf.size(), event);
        if (len == 0U) // GCOVR_EXCL_BR_LINE
            return; // GCOVR_EXCL_LINE

        std::lock_guard<std::mutex> lk(tcp_mtx_);

        if (fd_ >= 0 && !checkSocketHealthLocked())
        {
            closeSocketLocked();
            write_errors_.fetch_add(1U, std::memory_order_relaxed);
        }

        if (fd_ < 0)
        {
            const std::uint64_t interval_ns =
                static_cast<std::uint64_t>(options_.reconnect_interval_ms) * 1000000ULL;
            const bool throttled = last_connect_attempt_ns_ != 0U && interval_ns > 0U
                && details::logger_detail::monotonicNs() - last_connect_attempt_ns_ < interval_ns;
            if (!options_.auto_reconnect || throttled || !connectLocked(true))
            {
                dropped_count_.fetch_add(1U, std::memory_order_relaxed);
                return;
            }
        }

        if (!sendAllLocked(buf.data(), len))
        {
            closeSocketLocked();
            last_connect_attempt_ns_ = details::logger_detail::monotonicNs();
            write_errors_.fetch_add(1U, std::memory_order_relaxed);
            dropped_count_.fetch_add(1U, std::memory_order_relaxed);
        }
    }

    inline void TCPAppender::flush() noexcept {}

    inline bool TCPAppender::isConnected() const noexcept
    {
        return connected_.load(std::memory_order_acquire);
    }

    inline std::uint64_t TCPAppender::getWriteErrors() const noexcept
    {
        return write_errors_.load(std::memory_order_relaxed);
    }

    inline std::uint64_t TCPAppender::getDroppedCount() const noexcept
    {
        return dropped_count_.load(std::memory_order_relaxed);
    }

    inline std::uint64_t TCPAppender::getReconnectCount() const noexcept
    {
        return reconnect_count_.load(std::memory_order_relaxed);
    }

    inline TCPLogFormat TCPAppender::getFormat() const noexcept
    {
        return options_.format;
    }

    inline std::string_view TCPAppender::getHost() const noexcept
    {
        return std::string_view(host_.data(), host_len_);
    }

    inline std::uint16_t TCPAppender::getPort() const noexcept
    {
        return port_;
    }

    inline void TCPAppender::resolveEndpoint()
    {
        addr_count_ = 0U;

        std::array<char, 8> port_str {};
        (void)std::snprintf(port_str.data(), port_str.size(), "%u", static_cast<unsigned>(port_));

        addrinfo hints {};
        hints.ai_family = AF_UNSPEC;
        hints.ai_socktype = SOCK_STREAM;
        hints.ai_protocol = IPPROTO_TCP;

        addrinfo* result = nullptr;
        const int gai_rc = ::getaddrinfo(host_.data(), port_str.data(), &hints, &result);
        if (gai_rc != 0 || result == nullptr)
            throw std::invalid_argument("TCPAppender failed to resolve target host");

        for (const addrinfo* cur = result; cur != nullptr && addr_count_ < kMaxResolvedAddrs;
             cur = cur->ai_next)
        {
            if ((cur->ai_family == AF_INET || cur->ai_family == AF_INET6) && cur->ai_addr != nullptr
                && cur->ai_addrlen <= sizeof(sockaddr_storage))
            {
                resolved_addr_t& dst = addrs_[addr_count_++];
                std::memcpy(&dst.storage, cur->ai_addr, cur->ai_addrlen);
                dst.len = static_cast<socklen_t>(cur->ai_addrlen);
                dst.family = cur->ai_family;
            }
        }
        ::freeaddrinfo(result);

        if (addr_count_ == 0U) // GCOVR_EXCL_BR_LINE
            throw std::invalid_argument(
                "TCPAppender resolved no usable IPv4/IPv6 address"
            ); // GCOVR_EXCL_LINE
    }

    inline void TCPAppender::closeSocketLocked() noexcept
    {
        if (fd_ >= 0)
        {
            (void)::close(fd_);
            fd_ = -1;
        }
        connected_.store(false, std::memory_order_release);
    }

    inline bool TCPAppender::checkSocketHealthLocked() noexcept
    {
        char peek = 0;
        const ssize_t rc = ::recv(fd_, &peek, 1U, MSG_PEEK | MSG_DONTWAIT);
        if (rc == 0)
            return false;
        if (rc < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
            return false;
        return true;
    }

    inline int TCPAppender::connectEndpoint(
        const resolved_addr_t& endpoint,
        std::uint64_t deadline_ns
    ) noexcept
    {
        const int sock =
            ::socket(endpoint.family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, IPPROTO_TCP);
        if (sock < 0) // GCOVR_EXCL_BR_LINE
            return -1; // GCOVR_EXCL_LINE

        const int one = 1;
        (void)::setsockopt(sock, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));

        const int rc =
            ::connect(sock, reinterpret_cast<const sockaddr*>(&endpoint.storage), endpoint.len);
        if (rc == 0)
            return sock;

        if (errno != EINPROGRESS)
        {
            (void)::close(sock);
            return -1;
        }

        bool ready = false;
        while (true)
        {
            short revents = 0;
            const int prc = details::logger_detail::pollWritable(
                sock,
                details::logger_detail::remainingTimeoutMs(deadline_ns),
                revents
            );
            if (prc < 0) // GCOVR_EXCL_BR_LINE
            { // GCOVR_EXCL_START
                if (errno == EINTR)
                    continue;
                break;
            } // GCOVR_EXCL_STOP
            if (prc == 0)
                break;

            int so_err = 0;
            socklen_t so_len = sizeof(so_err);
            if (::getsockopt(sock, SOL_SOCKET, SO_ERROR, &so_err, &so_len) == 0 && so_err == 0
                && (revents & (POLLERR | POLLHUP | POLLNVAL)) == 0)
            {
                ready = true;
            }
            break;
        }

        if (!ready)
        {
            (void)::close(sock);
            return -1;
        }
        return sock;
    }

    inline bool TCPAppender::connectLocked(bool count_as_reconnect) noexcept
    {
        const std::uint64_t deadline_ns = details::logger_detail::monotonicNs()
            + static_cast<std::uint64_t>(options_.connect_timeout_ms) * 1000000ULL;

        int sock = -1;
        for (std::size_t i = 0U; i < addr_count_; ++i)
        {
            sock = connectEndpoint(addrs_[i], deadline_ns);
            if (sock >= 0)
                break;
        }

        if (sock < 0)
        {
            last_connect_attempt_ns_ = details::logger_detail::monotonicNs();
            connected_.store(false, std::memory_order_release);
            return false;
        }

        fd_ = sock;
        last_connect_attempt_ns_ = 0U;
        connected_.store(true, std::memory_order_release);
        if (count_as_reconnect)
            reconnect_count_.fetch_add(1U, std::memory_order_relaxed);
        return true;
    }

    inline bool TCPAppender::sendAllLocked(const char* data, std::size_t len) noexcept
    {
        const std::uint64_t deadline_ns = details::logger_detail::monotonicNs()
            + static_cast<std::uint64_t>(options_.send_timeout_ms) * 1000000ULL;
        std::size_t sent = 0U;
        while (sent < len)
        {
            const ssize_t rc = ::send(fd_, data + sent, len - sent, MSG_NOSIGNAL | MSG_DONTWAIT);
            if (rc > 0)
            {
                sent += static_cast<std::size_t>(rc);
                continue;
            }
            if (rc < 0 && errno == EINTR) // GCOVR_EXCL_BR_LINE
                continue; // GCOVR_EXCL_LINE
            if (rc < 0 && (errno == EAGAIN || errno == EWOULDBLOCK))
            {
                const int timeout_ms = details::logger_detail::remainingTimeoutMs(deadline_ns);
                if (timeout_ms == 0)
                    return false;
                short revents = 0;
                const int prc = details::logger_detail::pollWritable(fd_, timeout_ms, revents);
                if (prc < 0 && errno == EINTR) // GCOVR_EXCL_BR_LINE
                    continue; // GCOVR_EXCL_LINE
                if (prc <= 0 || (revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
                    return false;
                continue;
            }
            return false;
        }
        return true;
    }

    inline std::size_t
    TCPAppender::formatJSONLine(char* out, std::size_t capacity, const LogEvent& event) noexcept
    {
        if (out == nullptr || capacity < 4U) // GCOVR_EXCL_BR_LINE
            return 0U; // GCOVR_EXCL_LINE

        /* reserve 3 bytes for closing "}\n" and trailing NUL */
        details::logger_detail::line_builder_t builder { out, capacity - 3U, 0U };
        builder.appendView("{\"kind\":\"log\",\"hostname\":");
        builder.appendJSONString(event.getHostname());
        builder.appendView(",\"timestamp\":");
        builder.appendInt(event.getRealtimeUs());
        builder.appendView(",\"level\":");
        builder.appendJSONString(event.getLogLevelString());
        builder.appendView(",\"tid\":");
        builder.appendUint(event.getTID());
        builder.appendView(",\"tag\":");
        builder.appendJSONString(event.getTag());
        builder.appendView(",\"file_name\":");
        builder.appendJSONString(event.getFile(), 512U);
        builder.appendView(",\"function_name\":");
        builder.appendJSONString(event.getFunction(), 512U);
        builder.appendView(",\"line\":");
        builder.appendUint(event.getLine());
        builder.appendView(",\"seq\":");
        builder.appendUint(event.getSeq());
        builder.appendView(",\"msg\":");
        builder.appendJSONString(event.getMsg());

        builder.capacity = capacity - 1U;
        builder.appendView("}\n");
        out[builder.size] = '\0';
        return builder.size;
    }

    inline std::size_t Logger::getMinWorkerStackSize() noexcept
    {
        const std::size_t page_size = details::logger_detail::pageSizeBytes();
        std::size_t min_size = page_size > 16384U ? page_size : 16384U; // GCOVR_EXCL_BR_LINE
#if defined(_SC_THREAD_STACK_MIN)
        const long sys_min = ::sysconf(_SC_THREAD_STACK_MIN);
        if (std::cmp_greater(sys_min, min_size)) // GCOVR_EXCL_BR_LINE
            min_size = static_cast<std::size_t>(sys_min); // GCOVR_EXCL_LINE
#elif defined(PTHREAD_STACK_MIN)
        const auto macro_min = PTHREAD_STACK_MIN;
        if (std::cmp_greater(macro_min, min_size)) // GCOVR_EXCL_BR_LINE
            min_size = static_cast<std::size_t>(macro_min); // GCOVR_EXCL_LINE
#endif
        const std::size_t aligned = details::logger_detail::roundUpToMultiple(min_size, page_size);
        return aligned != 0U ? aligned : min_size; // GCOVR_EXCL_BR_LINE
    }

    inline Logger::Logger(std::string_view name, LogLevel::level lvl): Logger(name, lvl, Option {})
    {}

    inline Logger::Logger(std::string_view name, LogLevel::level lvl, const Option& option):
        options_(option),
        threshold_level_(lvl),
        config_slots_(std::make_unique<std::array<config_slot_t, 2>>())
    {
        static_assert(
            std::is_default_constructible_v<LogEvent>,
            "LogEvent must be default constructible for MPMCQueue storage"
        );
        static_assert(
            std::is_nothrow_move_assignable_v<LogEvent>
                && std::is_nothrow_copy_assignable_v<LogEvent>,
            "LogEvent must be nothrow assignable for lock-free MPMCQueue push/pop"
        );
        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free,
            "Logger requires lock-free std::atomic<std::uint64_t>"
        );

        if (options_.async)
        {
            if (options_.worker_stack_size != 0U)
            {
                if (options_.worker_stack_size < getMinWorkerStackSize())
                {
                    throw std::invalid_argument(
                        "Logger worker_stack_size must be 0 or >= Logger::getMinWorkerStackSize()"
                    );
                }
                const std::size_t aligned_stack = details::logger_detail::roundUpToMultiple(
                    options_.worker_stack_size,
                    details::logger_detail::pageSizeBytes()
                );
                if (aligned_stack == 0U)
                {
                    throw std::invalid_argument("Logger worker_stack_size overflowed page align");
                }
                options_.worker_stack_size = aligned_stack;
            }
            async_state_ = std::make_unique<async_state_t>(
                options_.normal_capacity,
                options_.critical_capacity
            );
            async_state_->owner_fork_epoch.store(
                details::logger_detail::currentForkEpoch(),
                std::memory_order_release
            );
        }

        name_len_ = details::logger_detail::copyBounded(
            name_,
            name.empty() ? std::string_view("root") : name
        );
        initHostname();
    }

    inline Logger::~Logger()
    {
        if (active_worker_logger_ == this) // GCOVR_EXCL_BR_LINE
            std::terminate(); // GCOVR_EXCL_LINE

        flush();
        stop();
    }

    inline void* Logger::workerEntry(void* arg) noexcept
    {
        static_cast<Logger*>(arg)->workerLoop();
        return nullptr;
    }

    inline void Logger::initHostname() noexcept
    {
        std::array<char, LogEvent::kHostCapacity + 1> buf {};
        std::string_view host = "unknown";
        if (::gethostname(buf.data(), LogEvent::kHostCapacity) == 0) // GCOVR_EXCL_BR_LINE
        {
            buf[LogEvent::kHostCapacity] = '\0';
            const std::size_t len = std::strlen(buf.data());
            if (len > 0U) // GCOVR_EXCL_BR_LINE
                host = std::string_view(buf.data(), len);
        }

        auto& slots = *config_slots_;
        slots[0].data.host_len = details::logger_detail::copyBounded(slots[0].data.host, host);
        slots[1].data = slots[0].data;
    }

    inline std::uint32_t Logger::acquireConfigSlot() const noexcept
    {
        auto& slots = *config_slots_;
        while (true)
        {
            const std::uint32_t idx = active_config_slot_.load(std::memory_order_relaxed);
            /* seq_cst pairs with updateConfig store/load against ARM64 StoreLoad reordering */
            slots[idx].readers.fetch_add(1U, std::memory_order_seq_cst);
            if (active_config_slot_.load(std::memory_order_seq_cst) == idx)
                return idx;
            slots[idx].readers.fetch_sub(1U, std::memory_order_release);
        }
    }

    inline void Logger::releaseConfigSlot(std::uint32_t idx) const noexcept
    {
        (*config_slots_)[idx].readers.fetch_sub(1U, std::memory_order_release);
    }

    template<typename Mutator>
    inline void Logger::updateConfig(Mutator&& mutator) noexcept
    {
        std::lock_guard<std::mutex> lk(config_mtx_);
        auto& slots = *config_slots_;
        const std::uint32_t curr = active_config_slot_.load(std::memory_order_relaxed);
        const std::uint32_t next = curr ^ 1U;

        /* wait for any readers still referencing the inactive slot from an earlier flip */
        while (slots[next].readers.load(std::memory_order_seq_cst) != 0U)
            std::this_thread::yield();

        slots[next].data = slots[curr].data;
        mutator(slots[next].data);

        const bool any_filter = slots[next].data.active_tag_lvl_count != 0U
            || slots[next].data.filter_tag_len != 0U || slots[next].data.filter_kw_len != 0U;

        /* publish updated slot before updating fast-path filter flag */
        active_config_slot_.store(next, std::memory_order_seq_cst);
        filters_active_.store(any_filter, std::memory_order_release);
    }

    inline void Logger::start()
    {
        if (!async_state_)
            return;

        if (active_worker_logger_ == this)
        {
            throw std::invalid_argument(
                "Logger::start cannot be called from an appender callback"
            );
        }

        auto& st = *async_state_;
        std::lock_guard<std::mutex> lk(st.lifecycle_mtx);
        if (st.running.load(std::memory_order_acquire))
            return;

        if (st.worker_joinable.load(std::memory_order_acquire)) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            (void)::pthread_join(st.worker, nullptr);
            st.worker_joinable.store(false, std::memory_order_release);
        } // GCOVR_EXCL_STOP

        details::logger_detail::pthread_attr_guard_t attr_guard;
        if (options_.worker_stack_size != 0U)
        {
            const int rc = ::pthread_attr_setstacksize(
                &attr_guard.attr,
                options_.worker_stack_size
            );
            if (rc != 0) // GCOVR_EXCL_BR_LINE
            { // GCOVR_EXCL_START
                throw std::system_error(
                    rc,
                    std::generic_category(),
                    "Logger::start failed to configure worker stack size"
                );
            } // GCOVR_EXCL_STOP
        }

        const std::uint64_t prev_sub =
            st.submission_state.fetch_and(~kStoppedMask, std::memory_order_release);
        st.owner_fork_epoch.store(
            details::logger_detail::currentForkEpoch(),
            std::memory_order_release
        );
        st.worker_active.store(true, std::memory_order_release);
        st.running.store(true, std::memory_order_release);
        const int rc = ::pthread_create(&st.worker, &attr_guard.attr, &Logger::workerEntry, this);
        if (rc != 0) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            if ((prev_sub & kStoppedMask) != 0U)
                st.submission_state.fetch_or(kStoppedMask, std::memory_order_release);
            st.running.store(false, std::memory_order_release);
            st.worker_active.store(false, std::memory_order_release);
            st.flush_seq.fetch_add(1U, std::memory_order_release);
            st.flush_seq.notify_all();
            throw std::system_error(
                rc,
                std::generic_category(),
                "Logger::start failed to create worker thread"
            );
        } // GCOVR_EXCL_STOP
        st.worker_joinable.store(true, std::memory_order_release);
    }

    inline void Logger::stop()
    {
        if (active_worker_logger_ == this)
            throw std::invalid_argument("Logger::stop cannot be called from an appender callback");

        if (async_state_)
        {
            auto& st = *async_state_;
            if (st.owner_fork_epoch.load(std::memory_order_acquire)
                != details::logger_detail::currentForkEpoch())
            {
                st.submission_state.store(kStoppedMask, std::memory_order_release);
                st.running.store(false, std::memory_order_release);
                st.worker_active.store(false, std::memory_order_release);
                st.worker_joinable.store(false, std::memory_order_release);
                return;
            }
            std::lock_guard<std::mutex> lk(st.lifecycle_mtx);
            st.submission_state.fetch_or(kStoppedMask, std::memory_order_acq_rel);

            auto state = st.submission_state.load(std::memory_order_acquire);
            while ((state & ~kStoppedMask) != 0U)
            {
                st.submission_state.wait(state, std::memory_order_acquire);
                state = st.submission_state.load(std::memory_order_acquire);
            }

            st.running.store(false, std::memory_order_release);
            st.work_seq.fetch_add(1U, std::memory_order_release);
            st.work_seq.notify_all();
            if (st.worker_joinable.load(std::memory_order_acquire))
            {
                (void)::pthread_join(st.worker, nullptr);
                st.worker_joinable.store(false, std::memory_order_release);
            }

            while (drainBatch() > 0U)
            {}
        }

        flushAllAppenders();
    }

    inline void Logger::flush() noexcept
    {
        if (active_worker_logger_ == this)
            return;

        if (async_state_)
        {
            auto& st = *async_state_;
            if (st.owner_fork_epoch.load(std::memory_order_acquire)
                != details::logger_detail::currentForkEpoch())
            {
                st.running.store(false, std::memory_order_release);
                st.worker_active.store(false, std::memory_order_release);
                st.worker_joinable.store(false, std::memory_order_release);
                return;
            }
            if (st.worker_active.load(std::memory_order_acquire))
            {
                /* capture exact MPMCQueue write watermarks at flush entry */
                const std::uint64_t normal_target = st.normal_queue.getWritePosition();
                const std::uint64_t critical_target = st.critical_queue.getWritePosition();

                while (true)
                {
                    const std::uint64_t fseq = st.flush_seq.load(std::memory_order_acquire);
                    if (!st.worker_active.load(std::memory_order_acquire))
                        break;
                    const bool normal_done =
                        st.normal_completed.load(std::memory_order_acquire) >= normal_target;
                    const bool critical_done =
                        st.critical_completed.load(std::memory_order_acquire) >= critical_target;
                    if (normal_done && critical_done)
                        break;

                    /* nudge worker in case a producer just finished publishing */
                    st.work_seq.fetch_add(1U, std::memory_order_release);
                    st.work_seq.notify_one();
                    st.flush_seq.wait(fseq, std::memory_order_acquire);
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
            if (entry.tag_len != 0U
                && std::string_view(entry.tag.data(), entry.tag_len) == clipped_tag)
            {
                return &entry;
            }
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
        if (tag.empty() || lvl == LogLevel::level::UNKNOWN)
            return false;

        const std::string_view clipped = details::logger_detail::clipTag(tag);
        bool ok = false;
        updateConfig([&](filter_config_t& cfg) noexcept {
            tag_level_entry_t* match = nullptr;
            tag_level_entry_t* free_slot = nullptr;
            for (auto& entry: cfg.tag_levels)
            {
                if (entry.tag_len != 0U
                    && std::string_view(entry.tag.data(), entry.tag_len) == clipped)
                {
                    match = &entry;
                    break;
                }
                if (entry.tag_len == 0U && free_slot == nullptr)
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
            if (target->tag_len == 0U)
                ++cfg.active_tag_lvl_count;
            target->level = lvl;
            target->tag_len = details::logger_detail::copyBounded(target->tag, clipped);
            ok = true;
        });
        return ok;
    }

    inline LogLevel::level Logger::getTagLevel(std::string_view tag) const noexcept
    {
        if (tag.empty())
            return LogLevel::level::VERBOSE;

        const std::uint32_t idx = acquireConfigSlot();
        const auto* entry =
            findTagLevelEntry((*config_slots_)[idx].data, details::logger_detail::clipTag(tag));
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
            cfg.filter_tag_len = details::logger_detail::copyBounded(cfg.filter_tag, tag);
        });
    }

    inline void Logger::setFilterKeyword(std::string_view keyword) noexcept
    {
        updateConfig([&](filter_config_t& cfg) noexcept {
            cfg.filter_kw_len = details::logger_detail::copyBounded(cfg.filter_kw, keyword);
        });
    }

    inline void Logger::setHostname(std::string_view hostname) noexcept
    {
        updateConfig([&](filter_config_t& cfg) noexcept {
            cfg.host_len = details::logger_detail::copyBounded(cfg.host, hostname);
        });
    }

    inline std::size_t Logger::copyHostname(char* out, std::size_t capacity) const noexcept
    {
        if (out == nullptr || capacity == 0U)
            return 0U;

        const std::uint32_t idx = acquireConfigSlot();
        const auto& cfg = (*config_slots_)[idx].data;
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
        if (active_worker_logger_ == this)
        {
            throw std::invalid_argument(
                "Logger::removeAppender cannot be called from an appender callback"
            );
        }

        std::lock_guard<std::mutex> call_lk(appender_call_mtx_);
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
        if (active_worker_logger_ == this)
        {
            std::lock_guard<std::mutex> lk(appender_list_mtx_);
            appenders_.fill(nullptr);
            appender_count_ = 0U;
            return;
        }
        std::lock_guard<std::mutex> call_lk(appender_call_mtx_);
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
        const auto& cfg = (*config_slots_)[idx].data;
        bool pass = true;

        if (cfg.filter_tag_len != 0U)
        {
            const std::string_view req_tag(cfg.filter_tag.data(), cfg.filter_tag_len);
            if (tag.find(req_tag) == std::string_view::npos)
                pass = false;
        }

        if (pass)
        {
            const auto* entry = findTagLevelEntry(cfg, details::logger_detail::clipTag(tag));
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
        const auto& cfg = (*config_slots_)[idx].data;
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

        if (!async_state_)
        {
            std::lock_guard<std::mutex> call_lk(appender_call_mtx_);
            std::array<BaseAppender*, kMaxAppenders> snapshot {};
            const std::size_t count = snapshotAppenders(snapshot);
            dispatch_guard_t guard(this);
            dispatchEvent(event, snapshot, count);
            return true;
        }

        if (async_state_->owner_fork_epoch.load(std::memory_order_acquire)
            != details::logger_detail::currentForkEpoch())
        {
            return false;
        }

        if (!beginSubmission())
            return false;

        auto& st = *async_state_;
        const bool critical = event.getLogLevel() >= LogLevel::level::ERROR;
        auto& queue = critical ? st.critical_queue : st.normal_queue;
        if (!queue.push(event))
        {
            auto& dropped = critical ? st.critical_dropped : st.normal_dropped;
            dropped.fetch_add(1U, std::memory_order_relaxed);
            finishSubmission();
            return false;
        }

        /* release pairs with workerLoop's acquire load on work_seq before wait() */
        st.work_seq.fetch_add(1U, std::memory_order_release);
        st.work_seq.notify_one();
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
            details::logger_detail::line_builder_t builder {
                line.data(),
                LogEvent::kMsgCapacity,
                0U,
            };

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
            if (hlen > 0) // GCOVR_EXCL_BR_LINE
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
        if (len > 0) // GCOVR_EXCL_BR_LINE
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
        return getNormalDroppedCount() + getCriticalDroppedCount();
    }

    inline std::uint64_t Logger::getNormalDroppedCount() const noexcept
    {
        return async_state_ ? async_state_->normal_dropped.load(std::memory_order_relaxed) : 0U;
    }

    inline std::uint64_t Logger::getCriticalDroppedCount() const noexcept
    {
        return async_state_ ? async_state_->critical_dropped.load(std::memory_order_relaxed) : 0U;
    }

    inline Logger::Stats Logger::getStats() const noexcept
    {
        Stats stats {};
        if (!async_state_)
            return stats;
        stats.normal_dropped = async_state_->normal_dropped.load(std::memory_order_relaxed);
        stats.critical_dropped = async_state_->critical_dropped.load(std::memory_order_relaxed);
        stats.total_dropped = stats.normal_dropped + stats.critical_dropped;
        stats.normal_completed = async_state_->normal_completed.load(std::memory_order_relaxed);
        stats.critical_completed = async_state_->critical_completed.load(std::memory_order_relaxed);
        return stats;
    }

    inline bool Logger::isAsync() const noexcept
    {
        return options_.async;
    }

    inline std::size_t Logger::getWorkerStackSize() const noexcept
    {
        return options_.async ? options_.worker_stack_size : 0U;
    }

    inline bool Logger::beginSubmission() noexcept
    {
        auto& st = *async_state_;
        auto state = st.submission_state.load(std::memory_order_acquire);
        while ((state & kStoppedMask) == 0U)
        {
            if (st.submission_state.compare_exchange_weak(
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
        auto& st = *async_state_;
        const auto prev = st.submission_state.fetch_sub(1U, std::memory_order_release);
        /* only wake stop() when admission is closed and this was the last active producer */
        if ((prev & kStoppedMask) != 0U && (prev & ~kStoppedMask) == 1U)
            st.submission_state.notify_all();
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
        std::lock_guard<std::mutex> call_lk(appender_call_mtx_);
        std::array<BaseAppender*, kMaxAppenders> snapshot {};
        const std::size_t count = snapshotAppenders(snapshot);
        dispatch_guard_t guard(this);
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
            const auto& cfg = (*config_slots_)[idx].data;
            event.setHostname(std::string_view(cfg.host.data(), cfg.host_len));
            releaseConfigSlot(idx);
        }

        for (std::size_t i = 0U; i < count; ++i)
            snapshot[i]->append(event);
    }

    inline std::size_t Logger::drainBatch() noexcept
    {
        auto& st = *async_state_;
        std::lock_guard<std::mutex> call_lk(appender_call_mtx_);
        std::array<BaseAppender*, kMaxAppenders> snapshot {};
        const std::size_t app_count = snapshotAppenders(snapshot);
        dispatch_guard_t guard(this);

        /* prioritize critical events (8:1) while preserving normal progress */
        std::size_t critical_budget = 8U;
        std::size_t normal_budget = 1U;
        std::size_t processed = 0U;
        LogEvent event;

        for (; processed < 64U; ++processed)
        {
            bool is_critical = false;
            if (critical_budget != 0U && st.critical_queue.pop(event))
            {
                --critical_budget;
                is_critical = true;
            }
            else if (normal_budget != 0U && st.normal_queue.pop(event))
            {
                critical_budget = 8U;
                normal_budget = 1U;
            }
            else if (st.critical_queue.pop(event))
            {
                critical_budget = 7U;
                is_critical = true;
            }
            else if (st.normal_queue.pop(event))
            {
                critical_budget = 8U;
                normal_budget = 0U;
            }
            else
            {
                break;
            }

            dispatchEvent(event, snapshot, app_count);

            auto& completed = is_critical ? st.critical_completed : st.normal_completed;
            completed.fetch_add(1U, std::memory_order_release);
        }

        if (processed > 0U)
        {
            st.flush_seq.fetch_add(1U, std::memory_order_release);
            st.flush_seq.notify_all();
        }
        return processed;
    }

    inline void Logger::workerLoop() noexcept
    {
        auto& st = *async_state_;
        dispatch_guard_t guard(this);

        while (true)
        {
            const std::uint64_t seq = st.work_seq.load(std::memory_order_acquire);
            if (drainBatch() > 0U)
                continue;

            if (!st.running.load(std::memory_order_acquire))
            {
                /* drain any remaining queued items after stop() waited for active submissions */
                while (drainBatch() > 0U)
                {}
                st.worker_active.store(false, std::memory_order_release);
                st.flush_seq.fetch_add(1U, std::memory_order_release);
                st.flush_seq.notify_all();
                return;
            }

            st.work_seq.wait(seq, std::memory_order_acquire);
        }
    }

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
} // namespace mar

#endif //! IMPL__UTILS__LOGGER_IMPL_HPP
