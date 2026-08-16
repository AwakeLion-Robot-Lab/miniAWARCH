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
#include <pthread.h>
#include <unistd.h>

// C++ standard library
#include <array>
#include <atomic>
#include <cassert>
#include <cerrno>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <span>
#include <string_view>

// miniAWARCH library
#include "miniawarch/utils/logger.hpp"

/***
 * @brief a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief fast and lightweighted POSIX logger for constrained ARM linux boards,
 * @details inspired by [EasyLogger](https://github.com/armink/EasyLogger)
 */
namespace logger {
    /***
     * @brief logger implementation details
     */
    namespace details {

        using LogLevel = std::uint8_t;
        using LogFormatMask = std::size_t;

        inline constexpr LogLevel kAssertLevel = LOG_LVL_ASSERT;
        inline constexpr LogLevel kMaxLevel = LOG_LVL_VERBOSE;
        inline constexpr LogLevel kAllLevels = LOG_FILTER_LVL_ALL;
        inline constexpr LogLevel kDisabledLevel = kMaxLevel + 1U;
        inline constexpr std::size_t kLineBufferCapacity = LOG_LINE_BUF_SIZE;
        inline constexpr std::size_t kTagFilterCapacity = LOG_FILTER_TAG_MAX_LEN;
        inline constexpr std::size_t kKeywordFilterCapacity = LOG_FILTER_KW_MAX_LEN;
        inline constexpr std::size_t kTagLevelFilterCount = LOG_FILTER_TAG_LVL_MAX_NUM;
        inline constexpr bool kColorCompiledIn = LOG_COLOR_ENABLE != 0;

        class PthreadMutexGuard final {
        public:
            explicit PthreadMutexGuard(pthread_mutex_t& mutex, const bool acquire = true) noexcept:
                mutex_(mutex)
            {
                if (acquire)
                {
                    const int result = ::pthread_mutex_lock(&mutex_);
                    locked_ = result == 0;
                    assert(result == 0);
                }
            }

            PthreadMutexGuard(const PthreadMutexGuard&) = delete;
            PthreadMutexGuard& operator=(const PthreadMutexGuard&) = delete;

            ~PthreadMutexGuard()
            {
                unlock();
            }

            [[nodiscard]] pthread_mutex_t* native_handle() noexcept
            {
                return &mutex_;
            }

            [[nodiscard]] bool owns_lock() const noexcept
            {
                return locked_;
            }

            void lock() noexcept
            {
                if (!locked_)
                {
                    const int result = ::pthread_mutex_lock(&mutex_);
                    locked_ = result == 0;
                    assert(result == 0);
                }
            }

            void unlock() noexcept
            {
                if (locked_)
                {
                    (void)::pthread_mutex_unlock(&mutex_);
                    locked_ = false;
                }
            }

        private:
            pthread_mutex_t& mutex_;
            bool locked_ = false;
        };

        struct LogTagLevelFilter {
            LogLevel level = kAllLevels;
            std::array<char, kTagFilterCapacity + 1U> tag {};
            bool used = false;
        };

#if LOG_ASYNC_OUTPUT_ENABLE
        inline constexpr std::size_t kAsyncHeaderSize = sizeof(std::uint16_t);
#endif

        struct LogState {
            pthread_mutex_t mutex = PTHREAD_MUTEX_INITIALIZER;
            pthread_mutex_t output_mutex = PTHREAD_MUTEX_INITIALIZER;
            pthread_cond_t output_idle = PTHREAD_COND_INITIALIZER;
            bool initialized = false;
            bool output_enabled = false;
            std::atomic<LogLevel> fast_filter_level { kDisabledLevel };
            std::size_t in_flight_outputs = 0U;
            bool output_idle_waiter = false;
            bool text_color_enabled = kColorCompiledIn;
            bool output_lock_enabled = true;
            LogLevel filter_level = kAllLevels;
            std::array<char, kTagFilterCapacity + 1U> tag_filter {};
            std::array<char, kKeywordFilterCapacity + 1U> keyword_filter {};
            std::array<LogTagLevelFilter, kTagLevelFilterCount> tag_level_filters {};
            std::array<LogFormatMask, LOG_LVL_TOTAL_NUM> format_masks {};
            std::atomic<LogAssertHook> assert_hook { nullptr };
#if LOG_BUF_OUTPUT_ENABLE
            bool buffer_enabled = false;
            std::array<char, LOG_BUF_OUTPUT_BUF_SIZE> output_buffer {};
            std::size_t output_buffer_size = 0U;
#endif
#if LOG_ASYNC_OUTPUT_ENABLE
            pthread_cond_t async_work_available = PTHREAD_COND_INITIALIZER;
            pthread_cond_t async_drained = PTHREAD_COND_INITIALIZER;
            pthread_t async_thread {};
            bool async_thread_created = false;
            bool async_thread_running = false;
            bool async_enabled = false;
            bool async_worker_busy = false;
            std::array<std::uint8_t, LOG_ASYNC_OUTPUT_BUF_SIZE> async_buffer {};
            std::size_t async_read_offset = 0U;
            std::size_t async_write_offset = 0U;
            std::size_t async_used_bytes = 0U;
            std::size_t dropped_logs = 0U;
#endif
        };

        inline LogState log_state;
        inline thread_local bool log_manual_output_lock_held = false;

        inline constexpr std::array<char, LOG_LVL_TOTAL_NUM> log_level_labels = { 'A', 'E', 'W',
                                                                                  'I', 'D', 'V' };
        inline constexpr std::array<std::string_view, LOG_LVL_TOTAL_NUM> log_level_colors = {
            "\033[35m", "\033[31m", "\033[33m", "\033[32m", "\033[36m", "\033[37m"
        };
        inline constexpr std::string_view log_color_reset = "\033[0m";
        inline constexpr std::string_view log_newline = LOG_NEWLINE_SIGN;

        template<std::size_t Capacity>
        inline void
        log_copy_cstr(std::array<char, Capacity>& destination, const char* source) noexcept
        {
            destination.fill('\0');
            if (source == nullptr)
            {
                return;
            }
            const std::size_t length = ::strnlen(source, Capacity - 1U);
            std::memcpy(destination.data(), source, length);
        }

        template<std::size_t Capacity>
        [[nodiscard]] inline std::string_view log_as_view(
            const std::array<char, Capacity>& value
        ) noexcept
        {
            return std::string_view(value.data(), ::strnlen(value.data(), Capacity));
        }

        [[nodiscard]] inline bool
        log_passes_prefilters_locked(const LogLevel level, const std::string_view tag) noexcept
        {
            if (level > log_state.filter_level)
            {
                return false;
            }

            const std::size_t comparable_size =
                tag.size() < kTagFilterCapacity ? tag.size() : kTagFilterCapacity;
            const std::string_view comparable_tag = tag.substr(0U, comparable_size);
            for (const auto& entry: log_state.tag_level_filters)
            {
                if (entry.used && comparable_tag == log_as_view(entry.tag) && level > entry.level)
                {
                    return false;
                }
            }

            const std::string_view filter = log_as_view(log_state.tag_filter);
            return filter.empty() || tag.find(filter) != std::string_view::npos;
        }

        inline void log_publish_fast_filter_level() noexcept
        {
            const LogLevel level = log_state.initialized && log_state.output_enabled
                ? log_state.filter_level
                : kDisabledLevel;
            log_state.fast_filter_level.store(level, std::memory_order_release);
        }

        [[nodiscard]] inline bool log_begin_raw_output() noexcept
        {
            PthreadMutexGuard state_lock(log_state.mutex);
            const bool enabled = log_state.initialized && log_state.output_enabled;
            if (enabled)
            {
                ++log_state.in_flight_outputs;
            }
            return enabled;
        }

        inline void log_finish_output_locked() noexcept
        {
            if (log_state.in_flight_outputs > 0U)
            {
                --log_state.in_flight_outputs;
            }
            if (log_state.in_flight_outputs == 0U && log_state.output_idle_waiter)
            {
                pthread_cond_broadcast(&log_state.output_idle);
            }
        }

        inline void log_finish_output() noexcept
        {
            PthreadMutexGuard state_lock(log_state.mutex);
            log_finish_output_locked();
        }

        class LogOutputScope {
        public:
            explicit LogOutputScope(const bool state_lock_held = false) noexcept:
                state_lock_held_(state_lock_held)
            {}

            LogOutputScope(const LogOutputScope&) = delete;
            LogOutputScope& operator=(const LogOutputScope&) = delete;

            ~LogOutputScope()
            {
                if (state_lock_held_)
                {
                    log_finish_output_locked();
                }
                else
                {
                    log_finish_output();
                }
            }

        private:
            bool state_lock_held_ = false;
        };

        inline void log_write_all(const int fd, std::span<const char> data) noexcept
        {
            while (!data.empty())
            {
                const ssize_t written = ::write(fd, data.data(), data.size());
                if (written > 0)
                {
                    data = data.subspan(static_cast<std::size_t>(written));
                    continue;
                }
                if (written < 0 && errno == EINTR)
                {
                    continue;
                }
                break;
            }
        }

        inline void log_terminal_write(const std::span<const char> data) noexcept
        {
            bool lock_enabled = false;
            {
                PthreadMutexGuard state_lock(log_state.mutex);
                lock_enabled = log_state.output_lock_enabled;
            }

            if (lock_enabled && !log_manual_output_lock_held)
            {
                PthreadMutexGuard output_lock(log_state.output_mutex);
                log_write_all(STDOUT_FILENO, data);
                return;
            }
            log_write_all(STDOUT_FILENO, data);
        }

#if LOG_ASYNC_OUTPUT_ENABLE
        inline void log_async_push(const std::span<const char> payload) noexcept
        {
            const std::size_t capacity = log_state.async_buffer.size();
            log_state.async_buffer[log_state.async_write_offset] =
                static_cast<std::uint8_t>(payload.size() & 0xFFU);
            log_state.async_buffer[(log_state.async_write_offset + 1U) % capacity] =
                static_cast<std::uint8_t>((payload.size() >> 8U) & 0xFFU);
            const std::size_t payload_offset =
                (log_state.async_write_offset + kAsyncHeaderSize) % capacity;
            const std::size_t first_leg = capacity - payload_offset;
            const std::size_t first_size = payload.size() < first_leg ? payload.size() : first_leg;
            std::memcpy(log_state.async_buffer.data() + payload_offset, payload.data(), first_size);
            if (first_size < payload.size())
            {
                std::memcpy(
                    log_state.async_buffer.data(),
                    payload.data() + first_size,
                    payload.size() - first_size
                );
            }
            log_state.async_write_offset =
                (log_state.async_write_offset + kAsyncHeaderSize + payload.size()) % capacity;
            log_state.async_used_bytes += kAsyncHeaderSize + payload.size();
        }

        [[nodiscard]] inline std::size_t log_async_pop(const std::span<char> line) noexcept
        {
            const std::size_t capacity = log_state.async_buffer.size();
            const std::size_t header_offset = log_state.async_read_offset;
            const std::size_t payload_size =
                static_cast<std::size_t>(log_state.async_buffer[header_offset])
                | (static_cast<std::size_t>(log_state.async_buffer[(header_offset + 1U) % capacity])
                   << 8U);
            const std::size_t payload_offset =
                (log_state.async_read_offset + kAsyncHeaderSize) % capacity;
            const std::size_t first_leg = capacity - payload_offset;
            const std::size_t first_size = payload_size < first_leg ? payload_size : first_leg;
            std::memcpy(line.data(), log_state.async_buffer.data() + payload_offset, first_size);
            if (first_size < payload_size)
            {
                std::memcpy(
                    line.data() + first_size,
                    log_state.async_buffer.data(),
                    payload_size - first_size
                );
            }
            log_state.async_read_offset =
                (log_state.async_read_offset + kAsyncHeaderSize + payload_size) % capacity;
            log_state.async_used_bytes -= kAsyncHeaderSize + payload_size;
            return payload_size;
        }

        inline void* log_async_worker(void*) noexcept
        {
            std::array<char, LOG_ASYNC_OUTPUT_BUF_SIZE> batch {};
            for (;;)
            {
                std::size_t batch_size = 0U;
                {
                    PthreadMutexGuard state_lock(log_state.mutex);
                    while (log_state.async_used_bytes == 0U && log_state.async_thread_running)
                    {
                        (void)pthread_cond_wait(
                            &log_state.async_work_available,
                            state_lock.native_handle()
                        );
                    }
                    if (log_state.async_used_bytes == 0U && !log_state.async_thread_running)
                    {
                        log_state.async_worker_busy = false;
                        pthread_cond_broadcast(&log_state.async_drained);
                        return nullptr;
                    }

                    log_state.async_worker_busy = true;
                    while (log_state.async_used_bytes > 0U)
                    {
                        batch_size += log_async_pop(
                            std::span<char>(batch.data() + batch_size, batch.size() - batch_size)
                        );
                    }
                }

                log_terminal_write(std::span<const char>(batch.data(), batch_size));

                PthreadMutexGuard state_lock(log_state.mutex);
                log_state.async_worker_busy = false;
                if (log_state.async_used_bytes == 0U)
                {
                    pthread_cond_broadcast(&log_state.async_drained);
                }
            }
        }

        [[nodiscard]] inline bool
        log_async_output_locked(const LogLevel level, const std::span<const char> data) noexcept
        {
            (void)level;
    #if LOG_ASYNC_OUTPUT_LVL > LOG_LVL_ASSERT
            const bool level_uses_direct_output = level < LOG_ASYNC_OUTPUT_LVL;
    #else
            constexpr bool level_uses_direct_output = false;
    #endif
            const std::size_t record_size = kAsyncHeaderSize + data.size();
            if (!log_state.async_enabled || !log_state.async_thread_created
                || level_uses_direct_output || data.size() > kLineBufferCapacity
                || record_size > log_state.async_buffer.size())
            {
                return true;
            }
            if (log_state.async_used_bytes + record_size > log_state.async_buffer.size())
            {
                ++log_state.dropped_logs;
                return false;
            }
            const bool was_empty = log_state.async_used_bytes == 0U;
            log_async_push(data);
            if (was_empty)
            {
                pthread_cond_signal(&log_state.async_work_available);
            }
            return false;
        }

        inline void
        log_async_output(const LogLevel level, const std::span<const char> data) noexcept
        {
            bool write_directly = false;
            {
                PthreadMutexGuard state_lock(log_state.mutex);
                write_directly = log_async_output_locked(level, data);
            }
            if (write_directly)
            {
                log_terminal_write(data);
            }
        }
#endif

        inline void log_buffer_output(const std::span<const char> data) noexcept
        {
#if LOG_BUF_OUTPUT_ENABLE
            PthreadMutexGuard output_lock(log_state.output_mutex, !log_manual_output_lock_held);
            PthreadMutexGuard state_lock(log_state.mutex);
            if (!log_state.buffer_enabled)
            {
                state_lock.unlock();
                log_write_all(STDOUT_FILENO, data);
                return;
            }

            if (data.size() > log_state.output_buffer.size())
            {
                log_write_all(
                    STDOUT_FILENO,
                    std::span<const char>(
                        log_state.output_buffer.data(),
                        log_state.output_buffer_size
                    )
                );
                log_state.output_buffer_size = 0U;
                log_write_all(STDOUT_FILENO, data);
            }
            else
            {
                if (log_state.output_buffer_size + data.size() > log_state.output_buffer.size())
                {
                    log_write_all(
                        STDOUT_FILENO,
                        std::span<const char>(
                            log_state.output_buffer.data(),
                            log_state.output_buffer_size
                        )
                    );
                    log_state.output_buffer_size = 0U;
                }
                std::memcpy(
                    log_state.output_buffer.data() + log_state.output_buffer_size,
                    data.data(),
                    data.size()
                );
                log_state.output_buffer_size += data.size();
            }
#else
            log_terminal_write(data);
#endif
        }

        inline void
        log_deliver_record(const LogLevel level, const std::span<const char> data) noexcept
        {
            (void)level;
#if LOG_ASYNC_OUTPUT_ENABLE
            log_async_output(level, data);
#elif LOG_BUF_OUTPUT_ENABLE
            log_buffer_output(data);
#else
            log_terminal_write(data);
#endif
        }

        struct LogLineBuilder {
            char* data = nullptr;
            std::size_t capacity = 0U;
            std::size_t size = 0U;

            void append(const std::string_view text) noexcept
            {
                if (size >= capacity)
                {
                    return;
                }
                const std::size_t available = capacity - size;
                const std::size_t count = text.size() < available ? text.size() : available;
                std::memcpy(data + size, text.data(), count);
                size += count;
            }

            void append(const char character) noexcept
            {
                if (size < capacity)
                {
                    data[size++] = character;
                }
            }

            void append_vformat(const char* format, va_list arguments) noexcept
            {
                if (format == nullptr || size >= capacity)
                {
                    return;
                }

                const std::size_t available = capacity - size;
                const int result = std::vsnprintf(data + size, available + 1U, format, arguments);
                if (result <= 0)
                {
                    return;
                }
                const std::size_t requested = static_cast<std::size_t>(result);
                size += requested < available ? requested : available;
            }

            [[nodiscard]] std::span<const char> view() const noexcept
            {
                return { data, size };
            }

            template<typename... Args>
            void append_format(const char* format, Args... arguments) noexcept
            {
                std::array<char, 96U> formatted {};
                const int result =
                    std::snprintf(formatted.data(), formatted.size(), format, arguments...);
                if (result <= 0)
                {
                    return;
                }
                const std::size_t requested = static_cast<std::size_t>(result);
                const std::size_t count =
                    requested < formatted.size() - 1U ? requested : formatted.size() - 1U;
                append(std::string_view(formatted.data(), count));
            }
        };

        inline void
        log_append_runtime_metadata(LogLineBuilder& builder, const std::size_t mask) noexcept
        {
            const bool with_time = (mask & LOG_FMT_TIME) != 0U;
            const bool with_process = (mask & LOG_FMT_P_INFO) != 0U;
            const bool with_thread = (mask & LOG_FMT_T_INFO) != 0U;
            if (!with_time && !with_process && !with_thread)
            {
                return;
            }

            builder.append('[');
            bool needs_separator = false;
            if (with_time)
            {
                timespec timestamp {};
                tm local_time {};
                if (::clock_gettime(CLOCK_REALTIME, &timestamp) == 0
                    && ::localtime_r(&timestamp.tv_sec, &local_time) != nullptr)
                {
                    builder.append_format(
                        "%02d:%02d:%02d.%03ld",
                        local_time.tm_hour,
                        local_time.tm_min,
                        local_time.tm_sec,
                        timestamp.tv_nsec / 1'000'000L
                    );
                }
                needs_separator = true;
            }
            if (with_process)
            {
                if (needs_separator)
                {
                    builder.append(' ');
                }
                builder.append_format("%ld", static_cast<long>(::getpid()));
                needs_separator = true;
            }
            if (with_thread)
            {
                if (needs_separator)
                {
                    builder.append(' ');
                }
                const pthread_t self = ::pthread_self();
                const auto* bytes = reinterpret_cast<const unsigned char*>(&self);
                std::uint64_t thread_id = 1469598103934665603ULL;
                for (std::size_t index = 0U; index < sizeof(self); ++index)
                {
                    thread_id = (thread_id ^ bytes[index]) * 1099511628211ULL;
                }
                builder.append_format("%llx", static_cast<unsigned long long>(thread_id));
            }
            builder.append("] ");
        }

        inline void log_append_source_metadata(
            LogLineBuilder& builder,
            const std::size_t mask,
            const std::source_location& location
        ) noexcept
        {
            if ((mask & (LOG_FMT_DIR | LOG_FMT_FUNC | LOG_FMT_LINE)) == 0U)
            {
                return;
            }
            const char* file = location.file_name();
            const char* function = location.function_name();
            const long line = static_cast<long>(location.line());
            const bool with_file = (mask & LOG_FMT_DIR) != 0U && file != nullptr;
            const bool with_line = (mask & LOG_FMT_LINE) != 0U && line > 0;
            const bool with_function = (mask & LOG_FMT_FUNC) != 0U && function != nullptr;
            if (!with_file && !with_line && !with_function)
            {
                return;
            }

            builder.append('(');
            bool has_field = false;
            if (with_file)
            {
                builder.append(file);
                has_field = true;
            }
            if (with_line)
            {
                if (has_field)
                {
                    builder.append(':');
                }
                builder.append_format("%ld", line);
                has_field = true;
            }
            if (with_function)
            {
                if (has_field)
                {
                    builder.append(' ');
                }
                builder.append(function);
            }
            builder.append(')');
        }

        [[nodiscard]] inline std::string_view log_bounded_tag(const char* tag) noexcept
        {
            if (tag == nullptr)
            {
                return {};
            }
            return std::string_view(tag, ::strnlen(tag, kTagFilterCapacity));
        }

        [[nodiscard]] inline const char* log_skip_color_prefix(const char* cursor) noexcept
        {
            while (cursor[0] == '\033')
            {
                if (cursor[1] != '[')
                {
                    return nullptr;
                }
                const char* const color_end = std::strchr(cursor + 2, 'm');
                if (color_end == nullptr)
                {
                    return nullptr;
                }
                cursor = color_end + 1;
            }
            return cursor;
        }

    } // namespace details

    inline LogErrCode Logger::init() noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        if (details::log_state.initialized)
        {
            return LOG_NO_ERR;
        }

        details::log_state.output_enabled = false;
        details::log_state.in_flight_outputs = 0U;
        details::log_state.text_color_enabled = details::kColorCompiledIn;
        details::log_state.output_lock_enabled = true;
        details::log_state.filter_level = LOG_FILTER_LVL_ALL;
        details::log_state.tag_filter.fill('\0');
        details::log_state.keyword_filter.fill('\0');
        for (auto& entry: details::log_state.tag_level_filters)
        {
            entry = {};
        }
        details::log_state.format_masks.fill(0U);
#if LOG_BUF_OUTPUT_ENABLE
        details::log_state.buffer_enabled = false;
        details::log_state.output_buffer_size = 0U;
#endif
#if LOG_ASYNC_OUTPUT_ENABLE
        details::log_state.async_thread_created = false;
        details::log_state.async_thread_running = true;
        details::log_state.async_enabled = false;
        details::log_state.async_worker_busy = false;
        details::log_state.async_read_offset = 0U;
        details::log_state.async_write_offset = 0U;
        details::log_state.async_used_bytes = 0U;
        details::log_state.dropped_logs = 0U;
        const int create_result = pthread_create(
            &details::log_state.async_thread,
            nullptr,
            &details::log_async_worker,
            nullptr
        );
        if (create_result != 0)
        {
            details::log_state.async_thread_running = false;
            return LOG_ERR_PTHREAD;
        }
        details::log_state.async_thread_created = true;
#endif
        details::log_state.initialized = true;
        details::log_publish_fast_filter_level();
        return LOG_NO_ERR;
    }

    inline void Logger::start() noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        if (details::log_state.initialized)
        {
            details::log_state.output_enabled = true;
#if LOG_BUF_OUTPUT_ENABLE
            details::log_state.buffer_enabled = true;
#endif
#if LOG_ASYNC_OUTPUT_ENABLE
            details::log_state.async_enabled = details::log_state.async_thread_created;
#endif
            details::log_publish_fast_filter_level();
        }
    }

    inline void Logger::flush() noexcept
    {
#if LOG_ASYNC_OUTPUT_ENABLE
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        while (
            details::log_state.async_thread_created
            && (details::log_state.async_used_bytes > 0U || details::log_state.async_worker_busy))
        {
            (void)pthread_cond_wait(&details::log_state.async_drained, state_lock.native_handle());
        }
#elif LOG_BUF_OUTPUT_ENABLE
        details::PthreadMutexGuard output_lock(
            details::log_state.output_mutex,
            !details::log_manual_output_lock_held
        );
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        if (details::log_state.output_buffer_size > 0U)
        {
            details::log_write_all(
                STDOUT_FILENO,
                std::span<const char>(
                    details::log_state.output_buffer.data(),
                    details::log_state.output_buffer_size
                )
            );
            details::log_state.output_buffer_size = 0U;
        }
#endif
    }

    inline void Logger::set_async_enabled(const bool enabled) noexcept
    {
#if LOG_ASYNC_OUTPUT_ENABLE
        {
            details::PthreadMutexGuard state_lock(details::log_state.mutex);
            details::log_state.async_enabled = enabled && details::log_state.initialized
                && details::log_state.async_thread_created;
        }
        if (!enabled)
        {
            flush();
        }
#else
        (void)enabled;
#endif
    }

    [[nodiscard]] inline std::size_t Logger::dropped_logs() noexcept
    {
#if LOG_ASYNC_OUTPUT_ENABLE
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        const std::size_t dropped = details::log_state.dropped_logs;
        return dropped;
#else
        return 0U;
#endif
    }

    inline void Logger::set_buf_enabled(const bool enabled) noexcept
    {
#if LOG_BUF_OUTPUT_ENABLE
        if (!enabled)
        {
            flush();
        }
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.buffer_enabled = enabled;
#else
        (void)enabled;
#endif
    }

    inline void Logger::stop() noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.output_enabled = false;
        details::log_publish_fast_filter_level();
        details::log_state.output_idle_waiter = true;
        while (details::log_state.in_flight_outputs > 0U)
        {
            (void)pthread_cond_wait(&details::log_state.output_idle, state_lock.native_handle());
        }
        details::log_state.output_idle_waiter = false;
#if LOG_ASYNC_OUTPUT_ENABLE
        details::log_state.async_enabled = false;
#endif
        state_lock.unlock();
        flush();
#if LOG_BUF_OUTPUT_ENABLE
        state_lock.lock();
        details::log_state.buffer_enabled = false;
#endif
    }

    inline void Logger::deinit() noexcept
    {
        stop();

#if LOG_ASYNC_OUTPUT_ENABLE
        pthread_t thread {};
        bool join_thread = false;
        {
            details::PthreadMutexGuard state_lock(details::log_state.mutex);
            if (details::log_state.async_thread_created)
            {
                details::log_state.async_thread_created = false;
                details::log_state.async_thread_running = false;
                pthread_cond_signal(&details::log_state.async_work_available);
                thread = details::log_state.async_thread;
                join_thread = true;
            }
        }
        if (join_thread)
        {
            const int join_result = pthread_join(thread, nullptr);
            (void)join_result;
            assert(join_result == 0);
        }
#endif

        details::PthreadMutexGuard state_lock(details::log_state.mutex);
#if LOG_ASYNC_OUTPUT_ENABLE
        details::log_state.async_thread_created = false;
        details::log_state.async_thread_running = false;
        details::log_state.async_enabled = false;
#endif
        details::log_state.initialized = false;
        details::log_publish_fast_filter_level();
    }

    inline void Logger::set_output_enabled(const bool enabled) noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.output_enabled = details::log_state.initialized && enabled;
        details::log_publish_fast_filter_level();
    }

    [[nodiscard]] inline bool Logger::get_output_enabled() noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        const bool enabled = details::log_state.initialized && details::log_state.output_enabled;
        return enabled;
    }

    inline void Logger::set_color_enabled(const bool enabled) noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.text_color_enabled = details::kColorCompiledIn && enabled;
    }

    [[nodiscard]] inline bool Logger::get_color_enabled() noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        const bool enabled = details::log_state.text_color_enabled;
        return enabled;
    }

    inline void Logger::set_format(
        const details::LogLevel level,
        const details::LogFormatMask format_mask
    ) noexcept
    {
        if (level > details::kMaxLevel)
        {
            return;
        }
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.format_masks[level] = format_mask;
    }

    inline void Logger::set_level(const details::LogLevel level) noexcept
    {
        if (level > details::kMaxLevel)
        {
            return;
        }
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.filter_level = level;
        details::log_publish_fast_filter_level();
    }

    inline void Logger::set_filter_tag(const char* tag) noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_copy_cstr(details::log_state.tag_filter, tag);
    }

    inline void Logger::set_filter_keyword(const char* keyword) noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_copy_cstr(details::log_state.keyword_filter, keyword);
    }

    inline void
    Logger::set_filter(const details::LogLevel level, const char* tag, const char* keyword) noexcept
    {
        if (level > details::kMaxLevel)
        {
            return;
        }
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.filter_level = level;
        details::log_copy_cstr(details::log_state.tag_filter, tag);
        details::log_copy_cstr(details::log_state.keyword_filter, keyword);
        details::log_publish_fast_filter_level();
    }

    inline void
    Logger::set_filter_tag_level(const char* tag, const details::LogLevel level) noexcept
    {
        if (tag == nullptr || tag[0] == '\0' || level > details::kMaxLevel)
        {
            return;
        }

        const std::string_view requested_tag = details::log_bounded_tag(tag);
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::LogTagLevelFilter* unused_entry = nullptr;
        details::LogTagLevelFilter* matching_entry = nullptr;
        for (auto& entry: details::log_state.tag_level_filters)
        {
            if (entry.used && details::log_as_view(entry.tag) == requested_tag)
            {
                matching_entry = &entry;
                break;
            }
            if (!entry.used && unused_entry == nullptr)
            {
                unused_entry = &entry;
            }
        }

        if (level == details::kAllLevels)
        {
            if (matching_entry != nullptr)
            {
                *matching_entry = {};
            }
        }
        else
        {
            details::LogTagLevelFilter* entry =
                matching_entry != nullptr ? matching_entry : unused_entry;
            if (entry != nullptr)
            {
                details::log_copy_cstr(entry->tag, tag);
                entry->level = level;
                entry->used = true;
            }
        }
    }

    [[nodiscard]] inline details::LogLevel Logger::get_filter_tag_level(const char* tag) noexcept
    {
        if (tag == nullptr || tag[0] == '\0')
        {
            return details::kAllLevels;
        }

        const std::string_view requested_tag = details::log_bounded_tag(tag);
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::LogLevel level = details::kAllLevels;
        for (const auto& entry: details::log_state.tag_level_filters)
        {
            if (entry.used && details::log_as_view(entry.tag) == requested_tag)
            {
                level = entry.level;
                break;
            }
        }
        return level;
    }

    inline void Logger::set_output_lock_enabled(const bool enabled) noexcept
    {
        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        details::log_state.output_lock_enabled = enabled;
    }

    inline void Logger::lock_output() noexcept
    {
        if (details::log_manual_output_lock_held)
        {
            return;
        }
        bool enabled = false;
        {
            details::PthreadMutexGuard state_lock(details::log_state.mutex);
            enabled = details::log_state.output_lock_enabled;
        }
        if (enabled && ::pthread_mutex_lock(&details::log_state.output_mutex) == 0)
        {
            details::log_manual_output_lock_held = true;
        }
    }

    inline void Logger::unlock_output() noexcept
    {
        if (!details::log_manual_output_lock_held)
        {
            return;
        }
        details::log_manual_output_lock_held = false;
        (void)::pthread_mutex_unlock(&details::log_state.output_mutex);
    }

    inline void log_output_v(
        const details::LogLevel level,
        const char* tag,
        const std::source_location& location,
        const char* format,
        va_list arguments
    ) noexcept
    {
        if (level > details::kMaxLevel || format == nullptr)
        {
            return;
        }

        const details::LogLevel fast_filter_level =
            details::log_state.fast_filter_level.load(std::memory_order_acquire);
        if (fast_filter_level == details::kDisabledLevel || level > fast_filter_level)
        {
            return;
        }

        const std::string_view safe_tag = tag == nullptr ? std::string_view {} : tag;

        details::PthreadMutexGuard state_lock(details::log_state.mutex);
        if (!details::log_state.initialized || !details::log_state.output_enabled
            || !details::log_passes_prefilters_locked(level, safe_tag))
        {
            return;
        }
        ++details::log_state.in_flight_outputs;
        details::LogOutputScope output_scope(true);

        const bool text_color_enabled = details::log_state.text_color_enabled;
        const details::LogFormatMask format_mask = details::log_state.format_masks[level];
        const std::string_view keyword_filter =
            details::log_as_view(details::log_state.keyword_filter);

        const std::size_t reset_size = text_color_enabled ? details::log_color_reset.size() : 0U;
        const std::size_t suffix_size = reset_size + details::log_newline.size();
        if (suffix_size > details::kLineBufferCapacity)
        {
            return;
        }

        std::array<char, details::kLineBufferCapacity + 1U> output;
        details::LogLineBuilder builder { output.data(),
                                          details::kLineBufferCapacity - suffix_size,
                                          0U };
        if (text_color_enabled)
        {
            builder.append(details::log_level_colors[level]);
        }
        if ((format_mask & LOG_FMT_LVL) != 0U)
        {
            builder.append(details::log_level_labels[level]);
            builder.append('/');
        }
        if ((format_mask & LOG_FMT_TAG) != 0U)
        {
            builder.append(safe_tag);
            constexpr std::size_t padded_tag_width = details::kTagFilterCapacity / 2U;
            if (safe_tag.size() <= padded_tag_width)
            {
                for (std::size_t index = safe_tag.size(); index < padded_tag_width; ++index)
                {
                    builder.append(' ');
                }
            }
            builder.append(' ');
        }
        details::log_append_runtime_metadata(builder, format_mask);
        details::log_append_source_metadata(builder, format_mask, location);
        builder.append_vformat(format, arguments);

        const std::string_view completed_record(output.data(), builder.size);
        const std::string_view keyword = keyword_filter;
        if (!keyword.empty() && completed_record.find(keyword) == std::string_view::npos)
        {
            return;
        }

        builder.capacity = details::kLineBufferCapacity;
        if (text_color_enabled)
        {
            builder.append(details::log_color_reset);
        }
        builder.append(details::log_newline);

#if LOG_ASYNC_OUTPUT_ENABLE
        if (details::log_async_output_locked(level, builder.view()))
        {
            state_lock.unlock();
            details::log_terminal_write(builder.view());
            state_lock.lock();
        }
#elif LOG_BUF_OUTPUT_ENABLE
        state_lock.unlock();
        details::log_buffer_output(builder.view());
        state_lock.lock();
#else
        state_lock.unlock();
        details::log_terminal_write(builder.view());
        state_lock.lock();
#endif
    }

    inline void Logger::output(
        const std::uint8_t level,
        const char* tag,
        const std::source_location& location,
        const char* format,
        ...
    ) noexcept
    {
        va_list arguments;
        va_start(arguments, format);
        log_output_v(level, tag, location, format, arguments);
        va_end(arguments);
    }

    inline void Logger::raw_output(const char* format, ...) noexcept
    {
        if (format == nullptr || !details::log_begin_raw_output())
        {
            return;
        }
        const details::LogOutputScope output_scope;

        std::array<char, details::kLineBufferCapacity + 1U> output;
        va_list arguments;
        va_start(arguments, format);
        const int result = std::vsnprintf(output.data(), output.size(), format, arguments);
        va_end(arguments);
        if (result <= 0)
        {
            return;
        }

        const std::size_t requested = static_cast<std::size_t>(result);
        const std::size_t size =
            requested < details::kLineBufferCapacity ? requested : details::kLineBufferCapacity;
        details::log_deliver_record(
            details::kAssertLevel,
            std::span<const char>(output.data(), size)
        );
    }

    inline void Logger::set_assert_hook(const LogAssertHook hook) noexcept
    {
        details::log_state.assert_hook.store(hook, std::memory_order_release);
    }

    inline void Logger::assert_failed(
        const std::string_view expression,
        const std::source_location& location
    ) noexcept
    {
        const LogAssertHook hook = details::log_state.assert_hook.load(std::memory_order_acquire);
        if (hook != nullptr)
        {
            hook(expression, location);
            return;
        }
        std::array<char, details::kLineBufferCapacity + 1U> expression_buffer {};
        const std::size_t expression_size = expression.size() < details::kLineBufferCapacity
            ? expression.size()
            : details::kLineBufferCapacity;
        std::memcpy(expression_buffer.data(), expression.data(), expression_size);
        output(
            LOG_LVL_ASSERT,
            "logger",
            location,
            "(%s) has assert failed.",
            expression_buffer.data()
        );
    }

    [[nodiscard]] inline std::int8_t Logger::find_level(const char* log) noexcept
    {
        if (log == nullptr)
        {
            return -1;
        }

        const char* cursor = details::log_skip_color_prefix(log);
        if (cursor == nullptr || cursor[0] == '\0' || cursor[1] != '/')
        {
            return -1;
        }
        for (details::LogLevel level = details::kAssertLevel; level <= details::kMaxLevel; ++level)
        {
            if (cursor[0] == details::log_level_labels[level])
            {
                return static_cast<std::int8_t>(level);
            }
        }
        return -1;
    }

    [[nodiscard]] inline std::string_view
    Logger::find_tag(const char* log, const std::uint8_t level) noexcept
    {
        if (log == nullptr || level > details::kMaxLevel)
        {
            return {};
        }

        const char* cursor = details::log_skip_color_prefix(log);
        if (cursor == nullptr || cursor[0] != details::log_level_labels[level] || cursor[1] != '/')
        {
            return {};
        }

        const char* tag = cursor + 2;
        const char* end = std::strchr(tag, ' ');
        if (end == nullptr || static_cast<std::size_t>(end - tag) > details::kTagFilterCapacity)
        {
            return {};
        }
        return std::string_view(tag, static_cast<std::size_t>(end - tag));
    }

    [[nodiscard]] inline Logger& get_logger() noexcept
    {
        static Logger instance;
        return instance;
    }

} // namespace logger
} // namespace miniawarch

#endif //! IMPL__UTILS__LOGGER_IMPL_HPP
