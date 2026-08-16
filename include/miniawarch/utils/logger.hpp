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

#ifndef UTILS__LOGGER_HPP
#define UTILS__LOGGER_HPP

// C++ standard library
#include <cstddef>
#include <cstdint>
#include <source_location>
#include <string_view>

#define LOG_LVL_ASSERT 0
#define LOG_LVL_ERROR 1
#define LOG_LVL_WARN 2
#define LOG_LVL_INFO 3
#define LOG_LVL_DEBUG 4
#define LOG_LVL_VERBOSE 5
#define LOG_LVL_TOTAL_NUM 6

#define LOG_FILTER_LVL_SILENT LOG_LVL_ASSERT
#define LOG_FILTER_LVL_ALL LOG_LVL_VERBOSE
#define LOG_SW_VERSION "2.2.99-posix"

#ifndef LOG_OUTPUT_ENABLE
    #define LOG_OUTPUT_ENABLE 1
#endif

#ifndef LOG_OUTPUT_LVL
    #define LOG_OUTPUT_LVL LOG_LVL_VERBOSE
#endif

#ifndef LOG_LINE_BUF_SIZE
    #define LOG_LINE_BUF_SIZE 1024
#endif

#ifndef LOG_ASYNC_OUTPUT_ENABLE
    #define LOG_ASYNC_OUTPUT_ENABLE 1
#endif

#ifndef LOG_ASYNC_OUTPUT_BUF_SIZE
    #define LOG_ASYNC_OUTPUT_BUF_SIZE (LOG_LINE_BUF_SIZE * 10)
#endif

#ifndef LOG_ASYNC_OUTPUT_LVL
    #define LOG_ASYNC_OUTPUT_LVL LOG_LVL_ASSERT
#endif

#ifndef LOG_BUF_OUTPUT_ENABLE
    #define LOG_BUF_OUTPUT_ENABLE 0
#endif

#ifndef LOG_BUF_OUTPUT_BUF_SIZE
    #define LOG_BUF_OUTPUT_BUF_SIZE (LOG_LINE_BUF_SIZE * 4)
#endif

#ifndef LOG_COLOR_ENABLE
    #define LOG_COLOR_ENABLE 1
#endif

#ifndef LOG_FILTER_TAG_MAX_LEN
    #define LOG_FILTER_TAG_MAX_LEN 16
#endif

#ifndef LOG_FILTER_KW_MAX_LEN
    #define LOG_FILTER_KW_MAX_LEN 32
#endif

#ifndef LOG_FILTER_TAG_LVL_MAX_NUM
    #define LOG_FILTER_TAG_LVL_MAX_NUM 8
#endif

#ifndef LOG_NEWLINE_SIGN
    #define LOG_NEWLINE_SIGN "\n"
#endif

static_assert(LOG_LINE_BUF_SIZE >= 16, "LOG_LINE_BUF_SIZE must be at least 16 bytes");
static_assert(LOG_FILTER_TAG_MAX_LEN > 0, "LOG_FILTER_TAG_MAX_LEN must be positive");
static_assert(LOG_FILTER_KW_MAX_LEN > 0, "LOG_FILTER_KW_MAX_LEN must be positive");
static_assert(LOG_FILTER_TAG_LVL_MAX_NUM > 0, "LOG_FILTER_TAG_LVL_MAX_NUM must be positive");
#if LOG_BUF_OUTPUT_ENABLE
static_assert(LOG_BUF_OUTPUT_BUF_SIZE > 0, "LOG_BUF_OUTPUT_BUF_SIZE must be positive");
#endif
#if LOG_ASYNC_OUTPUT_ENABLE
static_assert(
    LOG_LINE_BUF_SIZE <= 65535,
    "LOG_LINE_BUF_SIZE must fit the async record header (uint16)"
);
static_assert(
    LOG_ASYNC_OUTPUT_BUF_SIZE >= LOG_LINE_BUF_SIZE + 2,
    "LOG_ASYNC_OUTPUT_BUF_SIZE must hold at least one record incl. its 2-byte header"
);
static_assert(
    LOG_ASYNC_OUTPUT_LVL <= LOG_LVL_VERBOSE,
    "LOG_ASYNC_OUTPUT_LVL must be a valid log level"
);
#endif

#if LOG_ASYNC_OUTPUT_ENABLE && LOG_BUF_OUTPUT_ENABLE
    #error "Buffered and asynchronous logger modes are mutually exclusive"
#endif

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

    enum LogErrCode : int {
        LOG_NO_ERR = 0,
        LOG_ERR_PTHREAD = 1,
        LOG_ERR_INVALID_ARGUMENT = 2,
    };

    enum LogFmtIndex : std::uint32_t {
        LOG_FMT_LVL = 1U << 0U,
        LOG_FMT_TAG = 1U << 1U,
        LOG_FMT_TIME = 1U << 2U,
        LOG_FMT_P_INFO = 1U << 3U,
        LOG_FMT_T_INFO = 1U << 4U,
        LOG_FMT_DIR = 1U << 5U,
        LOG_FMT_FUNC = 1U << 6U,
        LOG_FMT_LINE = 1U << 7U,
    };

    inline constexpr std::size_t log_fmt_all = LOG_FMT_LVL | LOG_FMT_TAG | LOG_FMT_TIME
        | LOG_FMT_P_INFO | LOG_FMT_T_INFO | LOG_FMT_DIR | LOG_FMT_FUNC | LOG_FMT_LINE;

    using LogAssertHook =
        void (*)(std::string_view expression, const std::source_location& location) noexcept;

    /***
     * @brief global logger singleton facade over the process-wide logger state
     */
    class Logger final {
    public:
        Logger(const Logger&) = delete;
        Logger& operator=(const Logger&) = delete;

        LogErrCode init() noexcept;
        void start() noexcept;
        void stop() noexcept;
        void flush() noexcept;
        void deinit() noexcept;

        void set_async_enabled(bool enabled) noexcept;
        [[nodiscard]] std::size_t dropped_logs() noexcept;
        void set_buf_enabled(bool enabled) noexcept;

        void set_output_enabled(bool enabled) noexcept;
        [[nodiscard]] bool get_output_enabled() noexcept;
        void set_color_enabled(bool enabled) noexcept;
        [[nodiscard]] bool get_color_enabled() noexcept;
        void set_format(std::uint8_t level, std::size_t format_mask) noexcept;
        void set_level(std::uint8_t level) noexcept;
        void set_filter_tag(const char* tag) noexcept;
        void set_filter_keyword(const char* keyword) noexcept;
        void set_filter(std::uint8_t level, const char* tag, const char* keyword) noexcept;
        void set_filter_tag_level(const char* tag, std::uint8_t level) noexcept;
        [[nodiscard]] std::uint8_t get_filter_tag_level(const char* tag) noexcept;
        void set_output_lock_enabled(bool enabled) noexcept;
        void lock_output() noexcept;
        void unlock_output() noexcept;

        void output(
            std::uint8_t level,
            const char* tag,
            const std::source_location& location,
            const char* format,
            ...
        ) noexcept;

        void raw_output(const char* format, ...) noexcept;

        void set_assert_hook(LogAssertHook hook) noexcept;
        void assert_failed(
            std::string_view expression,
            const std::source_location& location = std::source_location::current()
        ) noexcept;

        [[nodiscard]] std::int8_t find_level(const char* log) noexcept;
        [[nodiscard]] std::string_view find_tag(const char* log, std::uint8_t level) noexcept;

    private:
        Logger() noexcept = default;
        friend Logger& get_logger() noexcept;
    };

    /***
     * @brief the process-wide logger singleton
     */
    [[nodiscard]] Logger& get_logger() noexcept;

} // namespace logger
} // namespace miniawarch

#include "miniawarch/impl/utils/logger_impl.hpp"

#define LOG_FMT_ALL (::miniawarch::logger::log_fmt_all)

#define LOG_ASSERT(expression) \
    do \
    { \
        if (!(expression)) \
        { \
            ::miniawarch::logger::get_logger().assert_failed( \
                #expression, \
                std::source_location::current() \
            ); \
        } \
    } while (false)

#if LOG_OUTPUT_ENABLE

    #define log_raw(...) ::miniawarch::logger::get_logger().raw_output(__VA_ARGS__)

    #define LOG_CALL(level, tag, ...) \
        ::miniawarch::logger::get_logger() \
            .output((level), (tag), std::source_location::current(), __VA_ARGS__)

#else

    #define log_raw(...) ((void)0)
    #define LOG_CALL(level, tag, ...) ((void)0)

#endif

#if LOG_OUTPUT_LVL >= LOG_LVL_ASSERT
    #define log_assert_tag(tag, ...) LOG_CALL(LOG_LVL_ASSERT, tag, __VA_ARGS__)
#else
    #define log_assert_tag(tag, ...) ((void)0)
#endif

#if LOG_OUTPUT_LVL >= LOG_LVL_ERROR
    #define log_error_tag(tag, ...) LOG_CALL(LOG_LVL_ERROR, tag, __VA_ARGS__)
#else
    #define log_error_tag(tag, ...) ((void)0)
#endif

#if LOG_OUTPUT_LVL >= LOG_LVL_WARN
    #define log_warn_tag(tag, ...) LOG_CALL(LOG_LVL_WARN, tag, __VA_ARGS__)
#else
    #define log_warn_tag(tag, ...) ((void)0)
#endif

#if LOG_OUTPUT_LVL >= LOG_LVL_INFO
    #define log_info_tag(tag, ...) LOG_CALL(LOG_LVL_INFO, tag, __VA_ARGS__)
#else
    #define log_info_tag(tag, ...) ((void)0)
#endif

#if LOG_OUTPUT_LVL >= LOG_LVL_DEBUG
    #define log_debug_tag(tag, ...) LOG_CALL(LOG_LVL_DEBUG, tag, __VA_ARGS__)
#else
    #define log_debug_tag(tag, ...) ((void)0)
#endif

#if LOG_OUTPUT_LVL >= LOG_LVL_VERBOSE
    #define log_verbose_tag(tag, ...) LOG_CALL(LOG_LVL_VERBOSE, tag, __VA_ARGS__)
#else
    #define log_verbose_tag(tag, ...) ((void)0)
#endif

#ifndef LOG_TAG
    #define LOG_TAG "NO_TAG"
#endif

#ifndef LOG_LVL
    #define LOG_LVL LOG_LVL_VERBOSE
#endif

#if LOG_LVL >= LOG_LVL_ASSERT
    #define log_assert(...) LOG_CALL(LOG_LVL_ASSERT, LOG_TAG, __VA_ARGS__)
#else
    #define log_assert(...) ((void)0)
#endif

#if LOG_LVL >= LOG_LVL_ERROR
    #define log_error(...) LOG_CALL(LOG_LVL_ERROR, LOG_TAG, __VA_ARGS__)
#else
    #define log_error(...) ((void)0)
#endif

#if LOG_LVL >= LOG_LVL_WARN
    #define log_warn(...) LOG_CALL(LOG_LVL_WARN, LOG_TAG, __VA_ARGS__)
#else
    #define log_warn(...) ((void)0)
#endif

#if LOG_LVL >= LOG_LVL_INFO
    #define log_info(...) LOG_CALL(LOG_LVL_INFO, LOG_TAG, __VA_ARGS__)
#else
    #define log_info(...) ((void)0)
#endif

#if LOG_LVL >= LOG_LVL_DEBUG
    #define log_debug(...) LOG_CALL(LOG_LVL_DEBUG, LOG_TAG, __VA_ARGS__)
#else
    #define log_debug(...) ((void)0)
#endif

#if LOG_LVL >= LOG_LVL_VERBOSE
    #define log_verbose(...) LOG_CALL(LOG_LVL_VERBOSE, LOG_TAG, __VA_ARGS__)
#else
    #define log_verbose(...) ((void)0)
#endif

#endif //! UTILS__LOGGER_HPP
