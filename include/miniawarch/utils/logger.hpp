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
#include <array>
#include <atomic>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <source_location>
#include <string_view>
#include <type_traits>
#if __has_include(<format>)
    #include <format>
#endif

// POSIX headers
#include <pthread.h>
#include <sys/socket.h>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/mpmc_queue.hpp"

#define MINIAWARCH_LOG_LVL_VERBOSE 1
#define MINIAWARCH_LOG_LVL_DEBUG 2
#define MINIAWARCH_LOG_LVL_INFO 3
#define MINIAWARCH_LOG_LVL_NOTICE 4
#define MINIAWARCH_LOG_LVL_WARN 5
#define MINIAWARCH_LOG_LVL_ERROR 6
#define MINIAWARCH_LOG_LVL_FATAL 7
#define MINIAWARCH_LOG_LVL_OFF 8

#ifndef MINIAWARCH_LOG_OUTPUT_ENABLE
    #define MINIAWARCH_LOG_OUTPUT_ENABLE 1
#endif

#ifndef MINIAWARCH_LOG_COMPILE_LEVEL
    #define MINIAWARCH_LOG_COMPILE_LEVEL MINIAWARCH_LOG_LVL_VERBOSE
#endif

#ifndef MINIAWARCH_LOG_MSG_MAX_LEN
    #define MINIAWARCH_LOG_MSG_MAX_LEN 256
#endif

#ifndef MINIAWARCH_LOG_TAG_MAX_LEN
    #define MINIAWARCH_LOG_TAG_MAX_LEN 32
#endif

#ifndef MINIAWARCH_LOG_HOST_MAX_LEN
    #define MINIAWARCH_LOG_HOST_MAX_LEN 64
#endif

#ifndef MINIAWARCH_LOG_KEYWORD_MAX_LEN
    #define MINIAWARCH_LOG_KEYWORD_MAX_LEN 32
#endif

#ifndef MINIAWARCH_LOG_TAG_LVL_MAX_NUM
    #define MINIAWARCH_LOG_TAG_LVL_MAX_NUM 16
#endif

#ifndef MINIAWARCH_LOG_MAX_APPENDERS
    #define MINIAWARCH_LOG_MAX_APPENDERS 8
#endif

#ifndef MINIAWARCH_LOG_FILE_BUF_SIZE
    #define MINIAWARCH_LOG_FILE_BUF_SIZE 8192
#endif

#ifndef MINIAWARCH_LOG_PATH_MAX_LEN
    #define MINIAWARCH_LOG_PATH_MAX_LEN 256
#endif

static_assert(MINIAWARCH_LOG_MSG_MAX_LEN >= 32, "MINIAWARCH_LOG_MSG_MAX_LEN must be >= 32");
static_assert(MINIAWARCH_LOG_TAG_MAX_LEN >= 4, "MINIAWARCH_LOG_TAG_MAX_LEN must be >= 4");
static_assert(MINIAWARCH_LOG_HOST_MAX_LEN >= 8, "MINIAWARCH_LOG_HOST_MAX_LEN must be >= 8");
static_assert(MINIAWARCH_LOG_KEYWORD_MAX_LEN >= 4, "MINIAWARCH_LOG_KEYWORD_MAX_LEN must be >= 4");
static_assert(MINIAWARCH_LOG_TAG_LVL_MAX_NUM >= 1, "MINIAWARCH_LOG_TAG_LVL_MAX_NUM must be >= 1");
static_assert(MINIAWARCH_LOG_MAX_APPENDERS >= 1, "MINIAWARCH_LOG_MAX_APPENDERS must be >= 1");
static_assert(MINIAWARCH_LOG_FILE_BUF_SIZE >= 256, "MINIAWARCH_LOG_FILE_BUF_SIZE must be >= 256");
static_assert(MINIAWARCH_LOG_PATH_MAX_LEN >= 32, "MINIAWARCH_LOG_PATH_MAX_LEN must be >= 32");

#if defined(__GNUC__) || defined(__clang__)
    #define MINIAWARCH_LOG_PRINTF_ATTR(fmt_idx, arg_idx) \
        __attribute__((format(printf, fmt_idx, arg_idx)))
#else
    #define MINIAWARCH_LOG_PRINTF_ATTR(fmt_idx, arg_idx)
#endif

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief common utilities and building blocks
 */
namespace utils {
    /***
     * @brief log level definition class
     * @details level naming follows
     *          [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger)
     *          and severity/color conventions are adapted from
     *          [EasyLogger](https://github.com/armink/EasyLogger)
     */
    class LogLevel {
    public:
        /***
         * @brief log severity level in ascending order
         */
        enum class level : std::uint8_t {
            UNKNOWN = 0,
            VERBOSE = MINIAWARCH_LOG_LVL_VERBOSE,
            DEBUG = MINIAWARCH_LOG_LVL_DEBUG,
            INFO = MINIAWARCH_LOG_LVL_INFO,
            NOTICE = MINIAWARCH_LOG_LVL_NOTICE,
            WARN = MINIAWARCH_LOG_LVL_WARN,
            ERROR = MINIAWARCH_LOG_LVL_ERROR,
            FATAL = MINIAWARCH_LOG_LVL_FATAL,
            OFF = MINIAWARCH_LOG_LVL_OFF
        };

        /***
         * @brief ANSI escape sequence resetting terminal text styling
         */
        static constexpr std::string_view kColorReset = "\033[0m";

        /***
         * @brief convert severity level to uppercase name
         * @param lvl severity level
         * @return uppercase level name string view
         */
        static constexpr std::string_view toString(level lvl) noexcept;

        /***
         * @brief convert severity level to single-character EasyLogger tag
         * @param lvl severity level
         * @return uppercase level character (for example `'I'`, `'W'`, `'E'`)
         */
        static constexpr char toShortChar(level lvl) noexcept;

        /***
         * @brief parse severity level from exact uppercase full name
         * @param text uppercase level name (for example `"INFO"` or `"ERROR"`)
         * @return parsed severity level, or `level::UNKNOWN` if unrecognized
         */
        static constexpr level fromString(std::string_view text) noexcept;

        /***
         * @brief get ANSI color escape sequence for a severity level
         * @param lvl severity level
         * @return ANSI SGR prefix string view
         */
        static constexpr std::string_view toAnsiColor(level lvl) noexcept;
    };

    /***
     * @brief EasyLogger-style metadata format bitmask flags
     */
    enum LogFormat : std::uint32_t {
        LOG_FMT_NONE = 0U,
        LOG_FMT_LVL = 1U << 0U,
        LOG_FMT_TAG = 1U << 1U,
        LOG_FMT_TIME = 1U << 2U,
        LOG_FMT_HOST = 1U << 3U,
        LOG_FMT_P_INFO = 1U << 4U,
        LOG_FMT_T_INFO = 1U << 5U,
        LOG_FMT_DIR = 1U << 6U,
        LOG_FMT_FUNC = 1U << 7U,
        LOG_FMT_LINE = 1U << 8U,
        LOG_FMT_SEQ = 1U << 9U
    };

    /***
     * @brief default metadata format mask for appenders
     */
    inline constexpr std::uint32_t kLogFmtDefault =
        LOG_FMT_LVL | LOG_FMT_TAG | LOG_FMT_TIME | LOG_FMT_HOST | LOG_FMT_T_INFO;

    /***
     * @brief metadata format mask enabling every field
     */
    inline constexpr std::uint32_t kLogFmtAll = LOG_FMT_LVL | LOG_FMT_TAG | LOG_FMT_TIME
        | LOG_FMT_HOST | LOG_FMT_P_INFO | LOG_FMT_T_INFO | LOG_FMT_DIR | LOG_FMT_FUNC
        | LOG_FMT_LINE | LOG_FMT_SEQ;

    /***
     * @brief fixed-capacity structured log event passed through lock-free queues
     * @details zero-heap, default-constructible, and nothrow assignable so instances
     *          live directly inside `MPMCQueue<LogEvent>` without dynamic allocation
     */
    class LogEvent {
    public:
        /***
         * @brief maximum payload message bytes excluding NUL terminator
         */
        static constexpr std::size_t kMsgCapacity = MINIAWARCH_LOG_MSG_MAX_LEN;

        /***
         * @brief maximum tag bytes excluding NUL terminator
         */
        static constexpr std::size_t kTagCapacity = MINIAWARCH_LOG_TAG_MAX_LEN;

        /***
         * @brief maximum hostname bytes excluding NUL terminator
         */
        static constexpr std::size_t kHostCapacity = MINIAWARCH_LOG_HOST_MAX_LEN;

        /***
         * @brief default constructor initializing an empty event
         */
        LogEvent() noexcept = default;

        /***
         * @brief populate monotonic/realtime timestamps and cached process/thread identifiers
         */
        void captureRuntimeContext() noexcept;

        /***
         * @brief set event severity level
         * @param lvl severity level
         */
        void setLogLevel(LogLevel::level lvl) noexcept;

        /***
         * @brief set monotonic event sequence number
         * @param seq sequence identifier assigned by the logger
         */
        void setSeq(std::uint64_t seq) noexcept;

        /***
         * @brief set source file, function, and line metadata
         * @param loc caller source location
         */
        void setSourceLocation(const std::source_location& loc) noexcept;

        /***
         * @brief copy hostname into inline fixed buffer (clipped to `kHostCapacity`)
         * @param hostname host identifier string
         */
        void setHostname(std::string_view hostname) noexcept;

        /***
         * @brief copy module tag into inline fixed buffer (clipped to `kTagCapacity`)
         * @param tag module tag string
         */
        void setTag(std::string_view tag) noexcept;

        /***
         * @brief copy message text into inline fixed buffer (truncated at `kMsgCapacity`)
         * @param msg message text
         */
        void setMsg(std::string_view msg) noexcept;

        /***
         * @brief format message text with `vsnprintf` into inline fixed buffer
         * @param fmt printf-style format string
         * @param args variadic argument list
         */
        void formatMsgV(const char* fmt, va_list args) noexcept;

#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
        /***
         * @brief format message text with `std::format_to_n` into inline fixed buffer
         * @tparam Args format argument types
         * @param fmt C++20 format string
         * @param args format arguments
         */
        template<typename... Args>
        void formatMsg(std::format_string<Args...> fmt, Args&&... args);
#endif

        /***
         * @brief get event severity level
         * @return severity level
         */
        LogLevel::level getLogLevel() const noexcept;

        /***
         * @brief get uppercase string name of event severity level
         * @return severity name string view
         */
        std::string_view getLogLevelString() const noexcept;

        /***
         * @brief get `CLOCK_MONOTONIC` capture timestamp in microseconds
         * @return monotonic timestamp in microseconds
         */
        std::uint64_t getMonotonicUs() const noexcept;

        /***
         * @brief get `CLOCK_REALTIME` capture timestamp in microseconds
         * @return wall-clock timestamp in microseconds since Unix epoch
         */
        std::int64_t getRealtimeUs() const noexcept;

        /***
         * @brief get monotonic event sequence number
         * @return sequence number
         */
        std::uint64_t getSeq() const noexcept;

        /***
         * @brief get captured POSIX process identifier
         * @return process id
         */
        std::uint32_t getPID() const noexcept;

        /***
         * @brief get captured Linux thread identifier
         * @return thread id
         */
        std::uint32_t getTID() const noexcept;

        /***
         * @brief get captured source file path
         * @return source file name view, or empty view if unset
         */
        std::string_view getFile() const noexcept;

        /***
         * @brief get captured source function name
         * @return function name view, or empty view if unset
         */
        std::string_view getFunction() const noexcept;

        /***
         * @brief get captured source line number
         * @return 1-based line number, or 0 if unset
         */
        std::uint32_t getLine() const noexcept;

        /***
         * @brief get captured hostname
         * @return hostname string view
         */
        std::string_view getHostname() const noexcept;

        /***
         * @brief get captured module tag
         * @return tag string view
         */
        std::string_view getTag() const noexcept;

        /***
         * @brief get formatted message payload
         * @return message string view
         */
        std::string_view getMsg() const noexcept;

        /***
         * @brief check whether the formatted message was truncated at `kMsgCapacity`
         * @return true if message bytes exceeded `kMsgCapacity`
         */
        bool isTruncated() const noexcept;

    private:
        /***
         * @brief monotonic capture timestamp in microseconds
         */
        std::uint64_t monotonic_us_ { 0 };

        /***
         * @brief wall-clock capture timestamp in microseconds
         */
        std::int64_t realtime_us_ { 0 };

        /***
         * @brief logger-assigned monotonic sequence number
         */
        std::uint64_t seq_ { 0 };

        /***
         * @brief source file pointer from `std::source_location`
         */
        const char* file_ { nullptr };

        /***
         * @brief source function pointer from `std::source_location`
         */
        const char* func_ { nullptr };

        /***
         * @brief cached POSIX process identifier
         */
        std::uint32_t pid_ { 0 };

        /***
         * @brief cached Linux thread identifier
         */
        std::uint32_t tid_ { 0 };

        /***
         * @brief source line number
         */
        std::uint32_t line_ { 0 };

        /***
         * @brief active byte length stored in `host_`
         */
        std::uint16_t host_len_ { 0 };

        /***
         * @brief active byte length stored in `tag_`
         */
        std::uint16_t tag_len_ { 0 };

        /***
         * @brief active byte length stored in `msg_`
         */
        std::uint16_t msg_len_ { 0 };

        /***
         * @brief event severity level
         */
        LogLevel::level level_ { LogLevel::level::UNKNOWN };

        /***
         * @brief flag indicating message truncation at `kMsgCapacity`
         */
        bool truncated_ { false };

        /***
         * @brief NUL-terminated inline hostname buffer
         */
        std::array<char, kHostCapacity + 1> host_ {};

        /***
         * @brief NUL-terminated inline tag buffer
         */
        std::array<char, kTagCapacity + 1> tag_ {};

        /***
         * @brief NUL-terminated inline message buffer
         */
        std::array<char, kMsgCapacity + 1> msg_ {};
    };

    /***
     * @brief abstract output appender interface for structured log events
     * @details class naming follows
     *          [awakelion-logger](https://github.com/AwakeLion-Robot-Lab/awakelion-logger);
     *          built-in implementations include `ConsoleAppender`, `FileAppender`, and
     *          `TCPAppender`
     */
    class BaseAppender {
    public:
        /***
         * @brief construct appender with initial severity threshold, format mask, and color mode
         * @param lvl minimum severity accepted by this appender
         * @param format_mask bitmask of `LogFormat` metadata fields
         * @param color_enabled whether ANSI color sequences are emitted
         */
        explicit BaseAppender(
            LogLevel::level lvl = LogLevel::level::VERBOSE,
            std::uint32_t format_mask = kLogFmtDefault,
            bool color_enabled = false
        ) noexcept;

        /***
         * @brief virtual destructor
         */
        virtual ~BaseAppender() = default;

        /***
         * @brief disable copying and moving
         */
        BaseAppender(const BaseAppender&) = delete;
        BaseAppender(BaseAppender&&) = delete;
        BaseAppender& operator=(const BaseAppender&) = delete;
        BaseAppender& operator=(BaseAppender&&) = delete;

        /***
         * @brief write one structured log event to the underlying sink
         * @param event log event to emit
         */
        virtual void append(const LogEvent& event) noexcept = 0;

        /***
         * @brief flush buffered log output to the underlying sink
         */
        virtual void flush() noexcept = 0;

        /***
         * @brief set minimum severity threshold accepted by this appender
         * @param lvl minimum severity level
         */
        void setThresholdLevel(LogLevel::level lvl) noexcept;

        /***
         * @brief get minimum severity threshold accepted by this appender
         * @return current severity threshold
         */
        LogLevel::level getThresholdLevel() const noexcept;

        /***
         * @brief enable or disable ANSI severity coloring
         * @param enable true to emit ANSI color prefixes and resets
         */
        void setColorEnabled(bool enable = true) noexcept;

        /***
         * @brief check whether ANSI severity coloring is enabled
         * @return true when coloring is enabled
         */
        bool isColorEnabled() const noexcept;

        /***
         * @brief set `LogFormat` metadata field bitmask
         * @param mask bitmask of `LogFormat` flags
         */
        void setFormatMask(std::uint32_t mask) noexcept;

        /***
         * @brief get active `LogFormat` metadata field bitmask
         * @return current format bitmask
         */
        std::uint32_t getFormatMask() const noexcept;

    protected:
        /***
         * @brief fixed stack line buffer capacity for formatted log lines
         */
        static constexpr std::size_t kLineBufferCapacity =
            LogEvent::kMsgCapacity + LogEvent::kTagCapacity + LogEvent::kHostCapacity + 256U;

        /***
         * @brief format a structured `LogEvent` into a caller-provided buffer
         * @param out destination byte buffer
         * @param capacity byte capacity of `out`
         * @param event log event to format
         * @return number of bytes written (excluding trailing NUL)
         */
        std::size_t
        formatEvent(char* out, std::size_t capacity, const LogEvent& event) const noexcept;

    private:
        /***
         * @brief atomic per-appender severity threshold
         */
        std::atomic<LogLevel::level> threshold_level_;

        /***
         * @brief atomic per-appender `LogFormat` bitmask
         */
        std::atomic<std::uint32_t> format_mask_;

        /***
         * @brief atomic per-appender ANSI color toggle
         */
        std::atomic<bool> color_enabled_;
    };

    /***
     * @brief POSIX file-descriptor console appender (`stdout`, `stderr`, or serial tty fd)
     */
    class ConsoleAppender final: public BaseAppender {
    public:
        /***
         * @brief construct for `"stdout"` or `"stderr"`
         * @param stream_type target stream name (`"stdout"` or `"stderr"`)
         * @throw std::invalid_argument when `stream_type` is unrecognized
         */
        explicit ConsoleAppender(std::string_view stream_type = "stdout");

        /***
         * @brief construct for an open POSIX file descriptor (such as a serial port tty)
         * @param fd valid non-negative file descriptor
         * @param close_on_destroy true to close `fd` in the destructor
         * @throw std::invalid_argument when `fd < 0`
         */
        explicit ConsoleAppender(int fd, bool close_on_destroy = false);

        /***
         * @brief destructor closing owned file descriptors when configured
         */
        inline ~ConsoleAppender() override;

        /***
         * @brief format and write a log event directly to the file descriptor
         * @param event log event to write
         */
        inline void append(const LogEvent& event) noexcept override;

        /***
         * @brief no-op flush (`append()` writes directly to `fd_` without user-space buffering)
         */
        inline void flush() noexcept override;

        /***
         * @brief get cumulative failed `write()` count
         * @return total write error count
         */
        std::uint64_t getWriteErrors() const noexcept;

    private:
        /***
         * @brief target POSIX file descriptor
         */
        int fd_ { -1 };

        /***
         * @brief whether the destructor closes `fd_`
         */
        bool close_on_destroy_ { false };

        /***
         * @brief cumulative count of failed POSIX `write()` calls
         */
        std::atomic<std::uint64_t> write_errors_ { 0 };

        /***
         * @brief map `"stdout"` or `"stderr"` to its POSIX file descriptor
         * @param stream_type target stream name
         * @return `STDOUT_FILENO` or `STDERR_FILENO`
         * @throw std::invalid_argument when `stream_type` is unrecognized
         */
        static int resolveStreamFd(std::string_view stream_type);
    };

    /***
     * @brief buffered rotating file appender optimized for SD card / eMMC flash storage
     * @details combines EasyLogger size-based rotation (`<path>` -> `<path>.0` ... `<path>.N-1`)
     *          with fixed pre-allocated write buffering and severity-triggered `fsync()`
     */
    class FileAppender final: public BaseAppender {
    public:
        /***
         * @brief fixed internal write buffer capacity in bytes
         */
        static constexpr std::size_t kBufferCapacity = MINIAWARCH_LOG_FILE_BUF_SIZE;

        /***
         * @brief maximum log file path length excluding NUL terminator
         */
        static constexpr std::size_t kPathCapacity = MINIAWARCH_LOG_PATH_MAX_LEN;

        /***
         * @brief open or create a rotating log file
         * @param file_path destination file path
         * @param max_file_size rotation threshold in bytes (0 disables rotation)
         * @param max_backup_num number of rotated backup files retained (`.0` .. `.N-1`)
         * @param is_trunc true to truncate an existing file on open
         * @param sync_level severity threshold triggering immediate flush and `fsync()`
         * @throw std::invalid_argument when `file_path` is empty or exceeds `kPathCapacity`
         * @throw std::system_error when parent directory creation or file open fails
         */
        explicit FileAppender(
            std::string_view file_path,
            std::size_t max_file_size = 4U * 1024U * 1024U,
            std::size_t max_backup_num = 5U,
            bool is_trunc = false,
            LogLevel::level sync_level = LogLevel::level::ERROR
        );

        /***
         * @brief destructor flushing buffered bytes and closing the log file
         */
        inline ~FileAppender() override;

        /***
         * @brief buffer, rotate as needed, and write a formatted log event
         * @param event log event to persist
         */
        inline void append(const LogEvent& event) noexcept override;

        /***
         * @brief flush buffered bytes to the file descriptor and run `fsync()` if enabled
         */
        inline void flush() noexcept override;

        /***
         * @brief update size rotation threshold in bytes (0 disables rotation)
         * @param max_size new maximum active file size in bytes
         */
        void setMaxFileSize(std::size_t max_size) noexcept;

        /***
         * @brief update maximum rotated backup file count
         * @param max_num number of backup files retained
         */
        void setMaxBackupNum(std::size_t max_num) noexcept;

        /***
         * @brief update severity threshold triggering immediate flush and `fsync()`
         * @param lvl severity threshold
         */
        void setSyncLevel(LogLevel::level lvl) noexcept;

        /***
         * @brief enable or disable POSIX `fsync()` calls on flush and sync-level events
         * @param enabled true to call `fsync()`
         */
        void setFsyncEnabled(bool enabled) noexcept;

        /***
         * @brief get active log file byte size flushed to the file descriptor
         * @return flushed file size in bytes (excludes unflushed in-memory buffer bytes)
         */
        std::size_t getFileSize() const noexcept;

        /***
         * @brief get cumulative failed `write()` count
         * @return total write error count
         */
        std::uint64_t getWriteErrors() const noexcept;

        /***
         * @brief flush, close, and reopen the active log file
         * @param is_trunc true to truncate the reopened file
         * @throw std::system_error when reopen fails
         */
        void reopen(bool is_trunc = false);

    private:
        /***
         * @brief mutex serializing buffer, file descriptor, and rotation operations
         */
        mutable std::mutex file_mtx_;

        /***
         * @brief active POSIX file descriptor
         */
        int fd_ { -1 };

        /***
         * @brief NUL-terminated active log file path
         */
        std::array<char, kPathCapacity + 1> file_path_ {};

        /***
         * @brief active byte length stored in `file_path_`
         */
        std::size_t file_path_len_ { 0 };

        /***
         * @brief fixed-size write buffer reducing flash write amplification
         */
        std::array<char, kBufferCapacity> buffer_ {};

        /***
         * @brief number of pending bytes currently stored in `buffer_`
         */
        std::size_t buffer_used_ { 0 };

        /***
         * @brief tracked size in bytes of the active log file
         */
        std::atomic<std::size_t> file_size_ { 0 };

        /***
         * @brief rotation byte threshold (0 disables rotation)
         */
        std::atomic<std::size_t> max_file_size_ { 0 };

        /***
         * @brief maximum count of rotated backup files
         */
        std::atomic<std::size_t> max_backup_num_ { 0 };

        /***
         * @brief severity threshold triggering immediate flush and `fsync()`
         */
        std::atomic<LogLevel::level> sync_level_ { LogLevel::level::ERROR };

        /***
         * @brief flag controlling whether `fsync()` is invoked on flush/sync events
         */
        std::atomic<bool> fsync_enabled_ { true };

        /***
         * @brief cumulative count of failed POSIX `write()` calls
         */
        std::atomic<std::uint64_t> write_errors_ { 0 };

        /***
         * @brief recursively create parent directories of `file_path_` if missing
         * @throw std::system_error on directory creation failure
         */
        void ensureParentDirectories() const;

        /***
         * @brief open `file_path_` while holding `file_mtx_`
         * @param is_trunc true to truncate an existing file
         * @throw std::system_error when `open()` fails
         */
        void openFileLocked(bool is_trunc);

        /***
         * @brief write all bytes in `data` to `fd_` while holding `file_mtx_`
         * @param data byte buffer to write
         * @param len number of bytes to write
         * @return true if all bytes were written; false on write error
         */
        bool writeRawLocked(const char* data, std::size_t len) noexcept;

        /***
         * @brief flush `buffer_` to `fd_` while holding `file_mtx_`
         */
        void flushBufferLocked() noexcept;

        /***
         * @brief invoke `fsync(fd_)` when `fsync_enabled_` is true and `fd_ >= 0`
         */
        void fsyncIfEnabledLocked() noexcept;

        /***
         * @brief rotate active log file and backup suffixes while holding `file_mtx_`
         */
        void rotateFileLocked() noexcept;
    };

    /***
     * @brief wire encoding selected by `TCPAppender`
     */
    enum class TCPLogFormat : std::uint8_t {
        /***
         * @brief newline-delimited JSON carrying structured `LogEvent` fields
         */
        JSONLine = 0,

        /***
         * @brief formatted text line produced by `BaseAppender::formatEvent()`
         */
        PlainText = 1,
    };

    /***
     * @brief non-blocking POSIX TCP log appender with bounded timeouts and rate-limited reconnect
     * @details resolves the target endpoint once during construction and transmits formatted
     *          `LogEvent` lines over a non-blocking `TCP_NODELAY` socket with `MSG_NOSIGNAL`
     *          and zero heap allocation on the dispatch path
     */
    class TCPAppender final: public BaseAppender {
    public:
        /***
         * @brief maximum target host byte length excluding NUL terminator
         */
        static constexpr std::size_t kHostCapacity = 128U;

        /***
         * @brief maximum pre-resolved socket endpoints retained for hostname failover
         */
        static constexpr std::size_t kMaxResolvedAddrs = 4U;

        /***
         * @brief fixed stack buffer capacity for escaped NDJSON log lines
         */
        static constexpr std::size_t kJSONBufferCapacity =
            6U * (LogEvent::kMsgCapacity + LogEvent::kTagCapacity + LogEvent::kHostCapacity) + 1536U;

        /***
         * @brief format, timeout, and reconnection options for `TCPAppender`
         */
        struct Option {
            /***
             * @brief wire framing format (`JSONLine` or `PlainText`)
             */
            TCPLogFormat format { TCPLogFormat::JSONLine };

            /***
             * @brief non-blocking TCP connect timeout in milliseconds
             */
            std::uint32_t connect_timeout_ms { 50U };

            /***
             * @brief bounded per-event TCP send timeout in milliseconds
             */
            std::uint32_t send_timeout_ms { 20U };

            /***
             * @brief minimum interval in milliseconds between reconnect attempts while disconnected
             */
            std::uint32_t reconnect_interval_ms { 1000U };

            /***
             * @brief true to automatically attempt reconnection after disconnect or offline start
             */
            bool auto_reconnect { true };
        };

        /***
         * @brief construct with default options (`JSONLine`, bounded timeouts, auto-reconnect)
         * @param host target IPv4, IPv6, or hostname (non-empty and `<= kHostCapacity`)
         * @param port target TCP port (`!= 0`)
         * @throw std::invalid_argument when `host`, `port`, or address resolution fails
         */
        TCPAppender(std::string_view host, std::uint16_t port);

        /***
         * @brief construct with explicit framing, timeout, and reconnection options
         * @param host target IPv4, IPv6, or hostname (non-empty and `<= kHostCapacity`)
         * @param port target TCP port (`!= 0`)
         * @param option framing, timeout, and reconnection configuration
         * @throw std::invalid_argument when `host`, `port`, `option.format`, or resolution fails
         */
        TCPAppender(std::string_view host, std::uint16_t port, const Option& option);

        /***
         * @brief destructor closing the active TCP socket if open
         */
        inline ~TCPAppender() override;

        /***
         * @brief encode and transmit a structured log event over TCP without heap allocation
         * @param event log event to emit
         */
        inline void append(const LogEvent& event) noexcept override;

        /***
         * @brief no-op flush (`append()` transmits directly with `TCP_NODELAY`)
         */
        inline void flush() noexcept override;

        /***
         * @brief check whether the TCP socket is currently connected
         * @return true when a live socket descriptor is open
         */
        [[nodiscard]] bool isConnected() const noexcept;

        /***
         * @brief get cumulative failed socket send or broken-peer count
         * @return total write error count
         */
        [[nodiscard]] std::uint64_t getWriteErrors() const noexcept;

        /***
         * @brief get cumulative events dropped because the peer was unreachable or timed out
         * @return total dropped event count
         */
        [[nodiscard]] std::uint64_t getDroppedCount() const noexcept;

        /***
         * @brief get cumulative successful reconnect count after construction
         * @return total reconnect count
         */
        [[nodiscard]] std::uint64_t getReconnectCount() const noexcept;

        /***
         * @brief get configured wire framing format
         * @return `TCPLogFormat::JSONLine` or `TCPLogFormat::PlainText`
         */
        [[nodiscard]] TCPLogFormat getFormat() const noexcept;

        /***
         * @brief get configured target host string
         * @return target host string view
         */
        [[nodiscard]] std::string_view getHost() const noexcept;

        /***
         * @brief get configured target TCP port
         * @return target TCP port number
         */
        [[nodiscard]] std::uint16_t getPort() const noexcept;

    private:
        /***
         * @brief mutex serializing socket connection, send, and teardown operations
         */
        mutable std::mutex tcp_mtx_;

        /***
         * @brief configured framing, timeout, and reconnection options
         */
        Option options_ {};

        /***
         * @brief target TCP port number
         */
        std::uint16_t port_ { 0U };

        /***
         * @brief active byte length stored in `host_`
         */
        std::size_t host_len_ { 0U };

        /***
         * @brief NUL-terminated target host string
         */
        std::array<char, kHostCapacity + 1> host_ {};

        /***
         * @brief pre-resolved remote socket address entry
         */
        struct resolved_addr_t {
            sockaddr_storage storage {};
            socklen_t len { 0 };
            int family { AF_UNSPEC };
        };

        /***
         * @brief pre-resolved remote socket endpoints reused across reconnect attempts
         */
        std::array<resolved_addr_t, kMaxResolvedAddrs> addrs_ {};

        /***
         * @brief number of valid entries populated in `addrs_`
         */
        std::size_t addr_count_ { 0U };

        /***
         * @brief active POSIX TCP socket file descriptor (`-1` when disconnected)
         */
        int fd_ { -1 };

        /***
         * @brief monotonic timestamp in nanoseconds of the most recent failed connect or drop
         */
        std::uint64_t last_connect_attempt_ns_ { 0U };

        /***
         * @brief atomic connection state flag
         */
        std::atomic<bool> connected_ { false };

        /***
         * @brief cumulative failed write or peer-disconnect count
         */
        std::atomic<std::uint64_t> write_errors_ { 0U };

        /***
         * @brief cumulative dropped event count
         */
        std::atomic<std::uint64_t> dropped_count_ { 0U };

        /***
         * @brief cumulative successful reconnect count
         */
        std::atomic<std::uint64_t> reconnect_count_ { 0U };

        /***
         * @brief pre-resolve `host_` and `port_` into `addrs_` during construction
         * @throw std::invalid_argument when address resolution fails
         */
        void resolveEndpoint();

        /***
         * @brief close `fd_` and clear `connected_` while holding `tcp_mtx_`
         */
        void closeSocketLocked() noexcept;

        /***
         * @brief detect peer EOF or socket error on an open descriptor without blocking
         * @return true if the socket appears healthy; false if peer closed or errored
         */
        bool checkSocketHealthLocked() noexcept;

        /***
         * @brief attempt a non-blocking TCP connect to one pre-resolved endpoint within `deadline_ns`
         * @param endpoint pre-resolved socket address
         * @param deadline_ns monotonic deadline in nanoseconds
         * @return connected socket descriptor, or `-1` on failure or timeout
         */
        static int connectEndpoint(
            const resolved_addr_t& endpoint,
            std::uint64_t deadline_ns
        ) noexcept;

        /***
         * @brief attempt a non-blocking TCP connect bounded by `options_.connect_timeout_ms`
         * @param count_as_reconnect true to increment `reconnect_count_` on success
         * @return true when connected; false on failure or timeout
         */
        bool connectLocked(bool count_as_reconnect) noexcept;

        /***
         * @brief transmit all bytes over `fd_` within `options_.send_timeout_ms`
         * @param data source byte buffer
         * @param len number of bytes to transmit
         * @return true when all bytes were sent; false on socket error or timeout
         */
        bool sendAllLocked(const char* data, std::size_t len) noexcept;

        /***
         * @brief format a structured `LogEvent` as an escaped NDJSON line into `out`
         * @param out destination byte buffer
         * @param capacity byte capacity of `out`
         * @param event log event to serialize
         * @return number of bytes written (including trailing `'\n'`)
         */
        static std::size_t
        formatJSONLine(char* out, std::size_t capacity, const LogEvent& event) noexcept;
    };

    /***
     * @brief lock-free asynchronous logger with dual MPMC queues and EasyLogger filtering
     * @details producers enqueue fixed-size `LogEvent` instances into lock-free `MPMCQueue`
     *          rings without heap allocation or blocking; a background worker drains the
     *          critical (`ERROR`/`FATAL`) and normal rings to registered `BaseAppender`s
     */
    class Logger {
    public:
        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<Logger>;

        /***
         * @brief maximum keyword filter byte length excluding NUL terminator
         */
        static constexpr std::size_t kKeywordCapacity = MINIAWARCH_LOG_KEYWORD_MAX_LEN;

        /***
         * @brief maximum number of simultaneous per-tag severity overrides
         */
        static constexpr std::size_t kTagLvlMaxNum = MINIAWARCH_LOG_TAG_LVL_MAX_NUM;

        /***
         * @brief maximum number of registered appenders per logger
         */
        static constexpr std::size_t kMaxAppenders = MINIAWARCH_LOG_MAX_APPENDERS;

        /***
         * @brief default bounded POSIX worker thread stack size in bytes (256 KiB)
         */
        static constexpr std::size_t kDefaultWorkerStackSize = 256U * 1024U;

        /***
         * @brief callback invoked by `assertFailed()` in place of default `FATAL` logging
         */
        using AssertHook =
            void (*)(std::string_view expression, const std::source_location& location) noexcept;

        /***
         * @brief queue capacity (rounded up to power of 2, >= 2), stack bound, and mode options
         */
        struct Option {
            /***
             * @brief capacity of the normal-severity MPMC ring buffer (used when `async == true`)
             */
            std::size_t normal_capacity = 256;

            /***
             * @brief capacity of the critical (`ERROR`/`FATAL`) MPMC ring buffer (`async == true`)
             */
            std::size_t critical_capacity = 64;

            /***
             * @brief true for asynchronous background dispatch; false for synchronous dispatch
             */
            bool async = true;

            /***
             * @brief bounded POSIX worker stack size in bytes (rounded up to page size; `0` uses
             *        OS default)
             */
            std::size_t worker_stack_size = kDefaultWorkerStackSize;
        };

        /***
         * @brief relaxed diagnostic snapshot of async logger drop and completion counters
         */
        struct Stats {
            /***
             * @brief cumulative events dropped from the normal-severity ring
             */
            std::uint64_t normal_dropped { 0 };

            /***
             * @brief cumulative events dropped from the critical (`ERROR`/`FATAL`) ring
             */
            std::uint64_t critical_dropped { 0 };

            /***
             * @brief sum of `normal_dropped` and `critical_dropped`
             */
            std::uint64_t total_dropped { 0 };

            /***
             * @brief cumulative normal-severity events dispatched by the async worker
             */
            std::uint64_t normal_completed { 0 };

            /***
             * @brief cumulative critical-severity events dispatched by the async worker
             */
            std::uint64_t critical_completed { 0 };
        };

        /***
         * @brief minimum valid non-zero page-aligned POSIX worker stack size on this host
         * @return minimum stack size in bytes (`>= PTHREAD_STACK_MIN` and `>= page size`)
         */
        [[nodiscard]] static std::size_t getMinWorkerStackSize() noexcept;

        /***
         * @brief construct logger with default options (`normal=256`, `critical=64`, `async=true`)
         * @param name logger instance name
         * @param lvl initial global severity threshold
         */
        explicit Logger(
            std::string_view name = "root",
            LogLevel::level lvl = LogLevel::level::VERBOSE
        );

        /***
         * @brief construct with explicit queue capacities, worker stack bound, and execution mode
         * @param name logger instance name
         * @param lvl initial global severity threshold
         * @param option queue capacities, bounded worker stack size, and async execution setting
         * @throw std::invalid_argument when queue capacities are invalid (< 2 or overflow) or
         *        `worker_stack_size` is non-zero and below `getMinWorkerStackSize()` or overflows
         */
        explicit Logger(std::string_view name, LogLevel::level lvl, const Option& option);

        /***
         * @brief destructor stopping the background worker and flushing queued events
         */
        ~Logger();

        /***
         * @brief disable copying and moving
         */
        Logger(const Logger&) = delete;
        Logger(Logger&&) = delete;
        Logger& operator=(const Logger&) = delete;
        Logger& operator=(Logger&&) = delete;

        /***
         * @brief start background worker thread (idempotent; no-op in synchronous mode)
         * @throw std::invalid_argument if invoked from inside an appender callback
         * @throw std::runtime_error if invoked on an inherited async logger after `fork()`
         * @throw std::system_error when POSIX thread attribute setup or thread creation fails
         */
        void start();

        /***
         * @brief close admission, drain queued events, join worker, and flush appenders
         * @throw std::invalid_argument if invoked from inside an appender callback
         */
        void stop();

        /***
         * @brief wait for previously submitted events to complete and flush all appenders
         */
        void flush() noexcept;

        /***
         * @brief enable or disable global log emission for this logger
         * @param enabled true to accept log events
         */
        void setOutputEnabled(bool enabled) noexcept;

        /***
         * @brief check whether global log emission is enabled
         * @return true if output is enabled
         */
        bool isOutputEnabled() const noexcept;

        /***
         * @brief set global minimum severity threshold
         * @param lvl minimum accepted severity level
         */
        void setThresholdLevel(LogLevel::level lvl) noexcept;

        /***
         * @brief get global minimum severity threshold
         * @return current global severity threshold
         */
        LogLevel::level getThresholdLevel() const noexcept;

        /***
         * @brief set per-tag severity threshold (`VERBOSE` removes the tag override)
         * @param tag target module tag
         * @param lvl severity threshold for `tag`
         * @return true on success; false when `tag` is empty, `lvl` is `UNKNOWN`, or table is full
         */
        bool setTagLevel(std::string_view tag, LogLevel::level lvl) noexcept;

        /***
         * @brief query effective per-tag severity override
         * @param tag target module tag
         * @return configured tag threshold, or `LogLevel::level::VERBOSE` if unset
         */
        LogLevel::level getTagLevel(std::string_view tag) const noexcept;

        /***
         * @brief remove all per-tag severity overrides
         */
        void clearTagLevels() noexcept;

        /***
         * @brief restrict output to tags containing `tag` (empty string disables tag filter)
         * @param tag substring filter applied to event tags
         */
        void setFilterTag(std::string_view tag) noexcept;

        /***
         * @brief restrict output to messages containing `keyword` (empty string disables filter)
         * @param keyword substring filter applied to formatted messages
         */
        void setFilterKeyword(std::string_view keyword) noexcept;

        /***
         * @brief override hostname stamped onto generated log events
         * @param hostname hostname string (clipped to `LogEvent::kHostCapacity`)
         */
        void setHostname(std::string_view hostname) noexcept;

        /***
         * @brief copy current configured hostname into a caller-provided buffer
         * @param out destination byte buffer
         * @param capacity byte capacity of `out`
         * @return number of bytes written (excluding trailing NUL)
         */
        std::size_t copyHostname(char* out, std::size_t capacity) const noexcept;

        /***
         * @brief get logger instance name
         * @return logger name string view
         */
        std::string_view getName() const noexcept;

        /***
         * @brief register a non-owning appender (must outlive `Logger` or be removed first)
         * @param appender pointer to appender instance
         * @throw std::invalid_argument on null pointer, duplicate entry, or full table
         */
        void setAppender(BaseAppender* appender);

        /***
         * @brief remove a previously registered appender
         * @param appender pointer to previously registered appender
         * @throw std::invalid_argument when `appender` is not registered
         */
        void removeAppender(BaseAppender* appender);

        /***
         * @brief unregister all appenders from this logger
         */
        void clearAppenders() noexcept;

        /***
         * @brief submit a pre-populated `LogEvent` to the logger
         * @param event structured log event
         * @return true if accepted; false if filtered out, stopped, or queue full
         */
        bool submit(const LogEvent& event) noexcept;

        /***
         * @brief submit a plain string message at the specified severity level
         * @param lvl severity level
         * @param tag module tag
         * @param msg message text
         * @param loc caller source location
         * @return true if accepted; false if filtered out, stopped, or queue full
         */
        bool log(
            LogLevel::level lvl,
            std::string_view tag,
            std::string_view msg,
            const std::source_location& loc = std::source_location::current()
        ) noexcept;

        /***
         * @brief submit a printf-formatted message at the specified severity level
         * @param lvl severity level
         * @param tag module tag
         * @param loc caller source location
         * @param fmt printf-style format string
         * @return true if accepted; false if filtered out, stopped, or queue full
         */
        bool logPrintf(
            LogLevel::level lvl,
            std::string_view tag,
            const std::source_location& loc,
            const char* fmt,
            ...
        ) noexcept MINIAWARCH_LOG_PRINTF_ATTR(5, 6);

#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
        /***
         * @brief submit a C++20 `std::format`-formatted message at the specified severity level
         * @tparam Args format argument types
         * @param lvl severity level
         * @param tag module tag
         * @param loc caller source location
         * @param fmt C++20 format string
         * @param args format arguments
         * @return true if accepted; false if filtered out, stopped, or queue full
         */
        template<typename... Args>
        bool logFormat(
            LogLevel::level lvl,
            std::string_view tag,
            const std::source_location& loc,
            std::format_string<Args...> fmt,
            Args&&... args
        );
#endif

        /***
         * @brief emit EasyLogger-style hex dump lines at `DEBUG` level
         * @param tag module tag
         * @param name label printed in each dump header
         * @param width bytes per output row (`0` defaults to `16`, otherwise clamped to `[1, 32]`)
         * @param buf source memory buffer
         * @param size byte count to dump
         * @param loc caller source location
         */
        void hexdump(
            std::string_view tag,
            std::string_view name,
            std::uint8_t width,
            const void* buf,
            std::size_t size,
            const std::source_location& loc = std::source_location::current()
        ) noexcept;

        /***
         * @brief install or clear custom hook invoked by `assertFailed()`
         * @param hook callback function pointer, or `nullptr` to clear
         */
        void setAssertHook(AssertHook hook) noexcept;

        /***
         * @brief invoke `AssertHook` if installed; otherwise log `FATAL` assertion and flush
         * @param expression failed assertion expression string
         * @param loc caller source location
         */
        void assertFailed(
            std::string_view expression,
            const std::source_location& loc = std::source_location::current()
        ) noexcept;

        /***
         * @brief get total dropped events across normal and critical rings
         * @return cumulative dropped event count
         */
        [[nodiscard]] std::uint64_t getDroppedCount() const noexcept;

        /***
         * @brief get dropped event count for the normal-severity ring
         * @return cumulative normal dropped count
         */
        [[nodiscard]] std::uint64_t getNormalDroppedCount() const noexcept;

        /***
         * @brief get dropped event count for the critical (`ERROR`/`FATAL`) ring
         * @return cumulative critical dropped count
         */
        [[nodiscard]] std::uint64_t getCriticalDroppedCount() const noexcept;

        /***
         * @brief get diagnostic drop and completion counter snapshot
         * @return relaxed snapshot of drop and async dispatch counters (`0` in synchronous mode)
         */
        [[nodiscard]] Stats getStats() const noexcept;

        /***
         * @brief check whether this logger runs in asynchronous mode
         * @return true when configured with `Option::async == true`
         */
        [[nodiscard]] bool isAsync() const noexcept;

        /***
         * @brief get effective configured worker thread stack size in bytes
         * @return page-aligned stack size (`0` for OS default or synchronous mode)
         */
        [[nodiscard]] std::size_t getWorkerStackSize() const noexcept;

    private:
        /***
         * @brief per-tag severity threshold table entry (`tag_len == 0` marks an unused slot)
         */
        struct tag_level_entry_t {
            LogLevel::level level { LogLevel::level::VERBOSE };
            std::uint16_t tag_len { 0 };
            std::array<char, LogEvent::kTagCapacity + 1> tag {};
        };

        /***
         * @brief immutable-per-epoch snapshot of hostname and active runtime filters
         */
        struct filter_config_t {
            std::uint16_t host_len { 0 };
            std::array<char, LogEvent::kHostCapacity + 1> host {};
            std::uint16_t filter_tag_len { 0 };
            std::array<char, LogEvent::kTagCapacity + 1> filter_tag {};
            std::uint16_t filter_kw_len { 0 };
            std::array<char, kKeywordCapacity + 1> filter_kw {};
            std::uint32_t active_tag_lvl_count { 0 };
            std::array<tag_level_entry_t, kTagLvlMaxNum> tag_levels {};
        };

        /***
         * @brief double-buffered reader-counted slot for lock-free filter/hostname reads
         */
        struct config_slot_t {
            alignas(kCacheLineSize) std::atomic<std::uint32_t> readers { 0 };
            alignas(kCacheLineSize) filter_config_t data {};
        };

        /***
         * @brief heap-allocated asynchronous queues, counters, and worker lifecycle state
         * @details allocated only when `Option::async == true`, keeping synchronous loggers
         *          free of unused MPMC rings and reducing inline `sizeof(Logger)`
         */
        struct async_state_t {
            async_state_t(std::size_t normal_cap, std::size_t critical_cap):
                normal_queue(normal_cap),
                critical_queue(critical_cap)
            {}

            MPMCQueue<LogEvent> normal_queue;
            MPMCQueue<LogEvent> critical_queue;
            alignas(kCacheLineSize) std::atomic<std::uint64_t> normal_dropped { 0 };
            alignas(kCacheLineSize) std::atomic<std::uint64_t> critical_dropped { 0 };
            alignas(kCacheLineSize) std::atomic<std::uint64_t> work_seq { 0 };
            alignas(kCacheLineSize) std::atomic<std::uint64_t> normal_completed { 0 };
            alignas(kCacheLineSize) std::atomic<std::uint64_t> critical_completed { 0 };
            alignas(kCacheLineSize) std::atomic<std::uint64_t> flush_seq { 0 };
            alignas(kCacheLineSize) std::atomic<std::uint64_t> submission_state { 0 };
            alignas(kCacheLineSize) std::atomic<bool> running { false };
            std::atomic<bool> worker_active { false };
            std::mutex lifecycle_mtx;
            pthread_t worker {};
            std::atomic<bool> worker_joinable { false };
            std::atomic<std::uint64_t> owner_fork_epoch { 0ULL };
        };

        /***
         * @brief RAII guard marking the current thread as inside this logger's appender dispatch
         */
        struct dispatch_guard_t {
            const Logger* prev { nullptr };

            explicit dispatch_guard_t(const Logger* self) noexcept:
                prev(active_worker_logger_)
            {
                active_worker_logger_ = self;
            }

            ~dispatch_guard_t() noexcept
            {
                active_worker_logger_ = prev;
            }

            dispatch_guard_t(const dispatch_guard_t&) = delete;
            dispatch_guard_t& operator=(const dispatch_guard_t&) = delete;
        };

        /***
         * @brief thread-local pointer guarding re-entrant lifecycle/appender calls inside callbacks
         */
        inline static thread_local const Logger* active_worker_logger_ = nullptr;

        /***
         * @brief MSB in `submission_state` marking closed admission (low 63 bits count producers)
         */
        static constexpr std::uint64_t kStoppedMask = std::uint64_t { 1 } << 63U;

        /***
         * @brief immutable queue capacity, stack bound, and execution mode options
         */
        Option options_;

        /***
         * @brief active byte length stored in `name_`
         */
        std::uint16_t name_len_ { 0 };

        /***
         * @brief NUL-terminated logger instance name
         */
        std::array<char, LogEvent::kTagCapacity + 1> name_ {};

        /***
         * @brief global output enable flag
         */
        std::atomic<bool> output_enabled_ { true };

        /***
         * @brief global severity threshold
         */
        std::atomic<LogLevel::level> threshold_level_ { LogLevel::level::VERBOSE };

        /***
         * @brief fast-path flag indicating whether any runtime filter rule is active
         */
        std::atomic<bool> filters_active_ { false };

        /***
         * @brief mutex serializing writers updating `config_slots_`
         */
        mutable std::mutex config_mtx_;

        /***
         * @brief index (0 or 1) of the currently published `config_slots_` entry
         */
        std::atomic<std::uint32_t> active_config_slot_ { 0 };

        /***
         * @brief pre-allocated double-buffered filter and hostname snapshots
         */
        std::unique_ptr<std::array<config_slot_t, 2>> config_slots_;

        /***
         * @brief async-only queues, worker thread, and counters (`nullptr` in synchronous mode)
         */
        std::unique_ptr<async_state_t> async_state_;

        /***
         * @brief monotonic sequence generator stamped on accepted events
         */
        alignas(kCacheLineSize) std::atomic<std::uint64_t> seq_counter_ { 0 };

        /***
         * @brief mutex protecting registration edits to `appenders_`
         */
        alignas(kCacheLineSize) mutable std::mutex appender_list_mtx_;

        /***
         * @brief fixed-capacity table of non-owning appender pointers
         */
        std::array<BaseAppender*, kMaxAppenders> appenders_ {};

        /***
         * @brief number of active entries in `appenders_`
         */
        std::size_t appender_count_ { 0 };

        /***
         * @brief mutex serializing appender `append()`/`flush()` invocations
         */
        mutable std::mutex appender_call_mtx_;

        /***
         * @brief atomic assertion failure callback pointer
         */
        std::atomic<AssertHook> assert_hook_ { nullptr };

        /***
         * @brief POSIX `pthread_create` entry trampoline forwarding to `workerLoop()`
         */
        static void* workerEntry(void* arg) noexcept;

        /***
         * @brief invalidate inherited async worker state when called in a forked child
         * @return `true` if `st` belongs to a parent process epoch before `fork()`
         */
        [[nodiscard]] static bool
        invalidateIfForked(async_state_t& st, bool mark_stopped) noexcept;

        /***
         * @brief look up a clipped tag in a filter snapshot's per-tag threshold table
         * @param cfg filter configuration snapshot
         * @param clipped_tag tag clipped to `LogEvent::kTagCapacity`
         * @return matching entry pointer, or `nullptr` if not found
         */
        static const tag_level_entry_t*
        findTagLevelEntry(const filter_config_t& cfg, std::string_view clipped_tag) noexcept;

        /***
         * @brief build a `LogEvent` populated with runtime context, level, tag, and location
         * @param lvl severity level
         * @param tag module tag
         * @param loc caller source location
         * @return initialized `LogEvent`
         */
        static LogEvent makeEvent(
            LogLevel::level lvl,
            std::string_view tag,
            const std::source_location& loc
        ) noexcept;

        /***
         * @brief populate default hostname in both config slots from POSIX `gethostname()`
         */
        void initHostname() noexcept;

        /***
         * @brief pin and return the currently active double-buffered config slot index
         * @return acquired slot index (0 or 1)
         */
        std::uint32_t acquireConfigSlot() const noexcept;

        /***
         * @brief release a previously acquired config slot reader reference
         * @param idx slot index returned by `acquireConfigSlot()`
         */
        void releaseConfigSlot(std::uint32_t idx) const noexcept;

        /***
         * @brief apply a mutator to the inactive config slot and publish it atomically
         * @tparam Mutator callable accepting `filter_config_t&`
         * @param mutator configuration update function
         */
        template<typename Mutator>
        void updateConfig(Mutator&& mutator) noexcept;

        /***
         * @brief evaluate global output enable, severity threshold, tag override, and tag filter
         * @param lvl event severity level
         * @param tag event module tag
         * @return true if the event passes pre-formatting filters
         */
        bool passesPreFilter(LogLevel::level lvl, std::string_view tag) const noexcept;

        /***
         * @brief evaluate keyword substring filter against a formatted message
         * @param msg formatted message text
         * @return true if no keyword filter is set or `msg` contains the keyword
         */
        bool passesKeywordFilter(std::string_view msg) const noexcept;

        /***
         * @brief stamp monotonic sequence number and enqueue or dispatch a filtered event
         * @param event event passing pre-filter and keyword filter
         * @return true if accepted; false if stopped or queue full
         */
        bool submitValidated(LogEvent& event) noexcept;

        /***
         * @brief increment active producer count unless admission has been closed
         * @return true if admission is open; false if logger is stopping or stopped
         */
        bool beginSubmission() noexcept;

        /***
         * @brief decrement active producer count on submission exit
         */
        void finishSubmission() noexcept;

        /***
         * @brief copy active appender pointers into `out` under `appender_list_mtx_`
         * @param out destination pointer array
         * @return number of appenders copied
         */
        std::size_t
        snapshotAppenders(std::array<BaseAppender*, kMaxAppenders>& out) const noexcept;

        /***
         * @brief flush every registered appender under `appender_call_mtx_`
         */
        void flushAllAppenders() noexcept;

        /***
         * @brief deliver one event to all appenders in `snapshot` passing each threshold
         * @param event log event to dispatch
         * @param snapshot snapshotted appender pointers
         * @param count number of valid entries in `snapshot`
         */
        void dispatchEvent(
            LogEvent& event,
            const std::array<BaseAppender*, kMaxAppenders>& snapshot,
            std::size_t count
        ) noexcept;

        /***
         * @brief drain queued critical and normal events in one worker batch
         * @return total number of events dispatched
         */
        std::size_t drainBatch() noexcept;

        /***
         * @brief background worker thread loop draining queues until stopped
         */
        void workerLoop() noexcept;
    };

    /***
     * @brief process-wide singleton manager owning the default root logger and stdout appender
     */
    class LoggerManager {
    public:
        /***
         * @brief disable copying and moving
         */
        LoggerManager(const LoggerManager&) = delete;
        LoggerManager(LoggerManager&&) = delete;
        LoggerManager& operator=(const LoggerManager&) = delete;
        LoggerManager& operator=(LoggerManager&&) = delete;

        /***
         * @brief get process-wide singleton instance
         * @return reference to singleton `LoggerManager`
         */
        static LoggerManager& getInstance();

        /***
         * @brief get default root logger wired to `stdout`
         * @return reference to root `Logger`
         */
        Logger& getRootLogger() noexcept;

    private:
        /***
         * @brief private constructor creating default `stdout` appender and starting root logger
         */
        LoggerManager();

        /***
         * @brief private destructor stopping root logger before detaching default appender
         */
        ~LoggerManager();

        /***
         * @brief default `stdout` console appender
         */
        ConsoleAppender default_console_;

        /***
         * @brief default root logger instance
         */
        Logger root_logger_;
    };

    /***
     * @brief shorthand accessor returning the process-wide default root logger
     * @return reference to root `Logger`
     */
    Logger& getLogger();

    /***
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief normalize a `Logger` reference to pointer form for logging macros
         * @param logger target logger reference
         * @return pointer to `logger`
         */
        inline Logger* toLoggerPtr(Logger& logger) noexcept
        {
            return &logger;
        }

        /***
         * @brief pass through a `Logger` pointer for logging macros
         * @param logger target logger pointer
         * @return `logger`
         */
        inline Logger* toLoggerPtr(Logger* logger) noexcept
        {
            return logger;
        }
    } // namespace details

} // namespace utils

using utils::BaseAppender;
using utils::ConsoleAppender;
using utils::FileAppender;
using utils::getLogger;
using utils::kLogFmtAll;
using utils::kLogFmtDefault;
using utils::LOG_FMT_DIR;
using utils::LOG_FMT_FUNC;
using utils::LOG_FMT_HOST;
using utils::LOG_FMT_LINE;
using utils::LOG_FMT_LVL;
using utils::LOG_FMT_NONE;
using utils::LOG_FMT_P_INFO;
using utils::LOG_FMT_SEQ;
using utils::LOG_FMT_T_INFO;
using utils::LOG_FMT_TAG;
using utils::LOG_FMT_TIME;
using utils::LogEvent;
using utils::LogFormat;
using utils::Logger;
using utils::LoggerManager;
using utils::LogLevel;
using utils::TCPAppender;
using utils::TCPLogFormat;
} // namespace mar

#include "miniawarch/impl/utils/logger_impl.hpp"

#if MINIAWARCH_LOG_OUTPUT_ENABLE

    #define LOG_BASE(logger, lvl, tag, msg) \
        do \
        { \
            if (auto* miniawarch_log_ptr_ = ::mar::utils::details::toLoggerPtr(logger); \
                miniawarch_log_ptr_ != nullptr && miniawarch_log_ptr_->isOutputEnabled() \
                && (lvl) >= miniawarch_log_ptr_->getThresholdLevel()) \
            { \
                miniawarch_log_ptr_->log((lvl), (tag), (msg), std::source_location::current()); \
            } \
        } while (false)

    #define LOG_PRINTF_BASE(logger, lvl, tag, fmt, ...) \
        do \
        { \
            if (auto* miniawarch_log_ptr_ = ::mar::utils::details::toLoggerPtr(logger); \
                miniawarch_log_ptr_ != nullptr && miniawarch_log_ptr_->isOutputEnabled() \
                && (lvl) >= miniawarch_log_ptr_->getThresholdLevel()) \
            { \
                miniawarch_log_ptr_->logPrintf( \
                    (lvl), \
                    (tag), \
                    std::source_location::current(), \
                    (fmt) __VA_OPT__(,) __VA_ARGS__ \
                ); \
            } \
        } while (false)

    #if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
        #define LOG_FMT_BASE(logger, lvl, tag, fmt, ...) \
            do \
            { \
                if (auto* miniawarch_log_ptr_ = ::mar::utils::details::toLoggerPtr(logger); \
                    miniawarch_log_ptr_ != nullptr && miniawarch_log_ptr_->isOutputEnabled() \
                    && (lvl) >= miniawarch_log_ptr_->getThresholdLevel()) \
                { \
                    miniawarch_log_ptr_->logFormat( \
                        (lvl), \
                        (tag), \
                        std::source_location::current(), \
                        (fmt) __VA_OPT__(,) __VA_ARGS__ \
                    ); \
                } \
            } while (false)
    #else
        #define LOG_FMT_BASE(logger, lvl, tag, fmt, ...) \
            LOG_PRINTF_BASE(logger, lvl, tag, fmt __VA_OPT__(,) __VA_ARGS__)
    #endif

#else

    #define LOG_BASE(logger, lvl, tag, msg) ((void)0)
    #define LOG_PRINTF_BASE(logger, lvl, tag, fmt, ...) ((void)0)
    #define LOG_FMT_BASE(logger, lvl, tag, fmt, ...) ((void)0)

#endif

#if MINIAWARCH_LOG_COMPILE_LEVEL <= MINIAWARCH_LOG_LVL_VERBOSE
    #define LOG_VERBOSE(logger, tag, msg) \
        LOG_BASE(logger, ::mar::utils::LogLevel::level::VERBOSE, tag, msg)
    #define LOG_PRINTF_VERBOSE(logger, tag, fmt, ...) \
        LOG_PRINTF_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::VERBOSE, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
    #define LOG_FMT_VERBOSE(logger, tag, fmt, ...) \
        LOG_FMT_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::VERBOSE, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
#else
    #define LOG_VERBOSE(logger, tag, msg) ((void)0)
    #define LOG_PRINTF_VERBOSE(logger, tag, fmt, ...) ((void)0)
    #define LOG_FMT_VERBOSE(logger, tag, fmt, ...) ((void)0)
#endif

#if MINIAWARCH_LOG_COMPILE_LEVEL <= MINIAWARCH_LOG_LVL_DEBUG
    #define LOG_DEBUG(logger, tag, msg) \
        LOG_BASE(logger, ::mar::utils::LogLevel::level::DEBUG, tag, msg)
    #define LOG_PRINTF_DEBUG(logger, tag, fmt, ...) \
        LOG_PRINTF_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::DEBUG, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
    #define LOG_FMT_DEBUG(logger, tag, fmt, ...) \
        LOG_FMT_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::DEBUG, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
#else
    #define LOG_DEBUG(logger, tag, msg) ((void)0)
    #define LOG_PRINTF_DEBUG(logger, tag, fmt, ...) ((void)0)
    #define LOG_FMT_DEBUG(logger, tag, fmt, ...) ((void)0)
#endif

#if MINIAWARCH_LOG_COMPILE_LEVEL <= MINIAWARCH_LOG_LVL_INFO
    #define LOG_INFO(logger, tag, msg) \
        LOG_BASE(logger, ::mar::utils::LogLevel::level::INFO, tag, msg)
    #define LOG_PRINTF_INFO(logger, tag, fmt, ...) \
        LOG_PRINTF_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::INFO, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
    #define LOG_FMT_INFO(logger, tag, fmt, ...) \
        LOG_FMT_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::INFO, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
#else
    #define LOG_INFO(logger, tag, msg) ((void)0)
    #define LOG_PRINTF_INFO(logger, tag, fmt, ...) ((void)0)
    #define LOG_FMT_INFO(logger, tag, fmt, ...) ((void)0)
#endif

#if MINIAWARCH_LOG_COMPILE_LEVEL <= MINIAWARCH_LOG_LVL_NOTICE
    #define LOG_NOTICE(logger, tag, msg) \
        LOG_BASE(logger, ::mar::utils::LogLevel::level::NOTICE, tag, msg)
    #define LOG_PRINTF_NOTICE(logger, tag, fmt, ...) \
        LOG_PRINTF_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::NOTICE, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
    #define LOG_FMT_NOTICE(logger, tag, fmt, ...) \
        LOG_FMT_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::NOTICE, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
#else
    #define LOG_NOTICE(logger, tag, msg) ((void)0)
    #define LOG_PRINTF_NOTICE(logger, tag, fmt, ...) ((void)0)
    #define LOG_FMT_NOTICE(logger, tag, fmt, ...) ((void)0)
#endif

#if MINIAWARCH_LOG_COMPILE_LEVEL <= MINIAWARCH_LOG_LVL_WARN
    #define LOG_WARN(logger, tag, msg) \
        LOG_BASE(logger, ::mar::utils::LogLevel::level::WARN, tag, msg)
    #define LOG_PRINTF_WARN(logger, tag, fmt, ...) \
        LOG_PRINTF_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::WARN, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
    #define LOG_FMT_WARN(logger, tag, fmt, ...) \
        LOG_FMT_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::WARN, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
#else
    #define LOG_WARN(logger, tag, msg) ((void)0)
    #define LOG_PRINTF_WARN(logger, tag, fmt, ...) ((void)0)
    #define LOG_FMT_WARN(logger, tag, fmt, ...) ((void)0)
#endif

#if MINIAWARCH_LOG_COMPILE_LEVEL <= MINIAWARCH_LOG_LVL_ERROR
    #define LOG_ERROR(logger, tag, msg) \
        LOG_BASE(logger, ::mar::utils::LogLevel::level::ERROR, tag, msg)
    #define LOG_PRINTF_ERROR(logger, tag, fmt, ...) \
        LOG_PRINTF_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::ERROR, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
    #define LOG_FMT_ERROR(logger, tag, fmt, ...) \
        LOG_FMT_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::ERROR, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
#else
    #define LOG_ERROR(logger, tag, msg) ((void)0)
    #define LOG_PRINTF_ERROR(logger, tag, fmt, ...) ((void)0)
    #define LOG_FMT_ERROR(logger, tag, fmt, ...) ((void)0)
#endif

#if MINIAWARCH_LOG_COMPILE_LEVEL <= MINIAWARCH_LOG_LVL_FATAL
    #define LOG_FATAL(logger, tag, msg) \
        LOG_BASE(logger, ::mar::utils::LogLevel::level::FATAL, tag, msg)
    #define LOG_PRINTF_FATAL(logger, tag, fmt, ...) \
        LOG_PRINTF_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::FATAL, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
    #define LOG_FMT_FATAL(logger, tag, fmt, ...) \
        LOG_FMT_BASE( \
            logger, \
            ::mar::utils::LogLevel::level::FATAL, \
            tag, \
            fmt __VA_OPT__(,) __VA_ARGS__ \
        )
#else
    #define LOG_FATAL(logger, tag, msg) ((void)0)
    #define LOG_PRINTF_FATAL(logger, tag, fmt, ...) ((void)0)
    #define LOG_FMT_FATAL(logger, tag, fmt, ...) ((void)0)
#endif

#define LOG_ASSERT(logger, expr) \
    do \
    { \
        if (!(expr)) \
        { \
            if (auto* miniawarch_log_ptr_ = ::mar::utils::details::toLoggerPtr(logger); \
                miniawarch_log_ptr_ != nullptr) \
            { \
                miniawarch_log_ptr_->assertFailed(#expr, std::source_location::current()); \
            } \
        } \
    } while (false)

#endif //! UTILS__LOGGER_HPP
