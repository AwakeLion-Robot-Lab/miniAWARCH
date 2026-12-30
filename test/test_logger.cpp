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

// C++ standard library
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <vector>

// POSIX headers
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <pthread.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/logger.hpp"
#include "utils.hpp"

namespace {

using namespace mar::utils;
using mar::test::Latency;
using mar::test::readFileText;
using mar::test::ScopedTempDir;
using mar::test::StdoutRedirector;
using mar::test::TicToc;

/***
 * @brief in-memory appender collecting dispatched `LogEvent` records for assertions
 */
class CaptureAppender final: public BaseAppender {
public:
    void append(const LogEvent& event) noexcept override
    {
        if (event.getLogLevel() < getThresholdLevel())
            return;

        std::lock_guard<std::mutex> lk(mtx_);
        events_.push_back(event);
    }

    void flush() noexcept override
    {
        flush_count_.fetch_add(1U, std::memory_order_relaxed);
    }

    std::vector<LogEvent> snapshot() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return events_;
    }

    std::size_t count() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return events_.size();
    }

    std::uint64_t flushCount() const noexcept
    {
        return flush_count_.load(std::memory_order_relaxed);
    }

    void clear()
    {
        std::lock_guard<std::mutex> lk(mtx_);
        events_.clear();
    }

    std::size_t formatForTest(char* out, std::size_t capacity, const LogEvent& event) const noexcept
    {
        return formatEvent(out, capacity, event);
    }

private:
    mutable std::mutex mtx_;
    std::vector<LogEvent> events_;
    std::atomic<std::uint64_t> flush_count_ { 0 };
};

/***
 * @brief appender that pauses the first append to test queue overflow and callback guards
 * @details patterned after `BlockingAppender` in `awakelion-logger`
 */
class BlockingAppender final: public BaseAppender {
public:
    enum class CallbackAction { None, Flush, Stop, Start };

    explicit BlockingAppender(
        Logger* target_logger = nullptr,
        CallbackAction action = CallbackAction::None
    ) noexcept:
        target_logger_(target_logger),
        action_(action)
    {}

    void append(const LogEvent& event) noexcept override
    {
        std::unique_lock<std::mutex> lk(mtx_);
        messages_.emplace_back(event.getMsg());
        levels_.push_back(event.getLogLevel());

        if (target_logger_ != nullptr)
        {
            if (action_ == CallbackAction::Flush)
            {
                target_logger_->flush();
            }
            else if (action_ == CallbackAction::Stop)
            {
                try
                {
                    target_logger_->stop();
                } catch (const std::invalid_argument&)
                {
                    stop_threw_.store(true, std::memory_order_release);
                }
            }
            else if (action_ == CallbackAction::Start)
            {
                try
                {
                    target_logger_->start();
                } catch (const std::invalid_argument&)
                {
                    start_threw_.store(true, std::memory_order_release);
                }
            }
        }

        if (messages_.size() == 1U && !released_)
        {
            entered_ = true;
            entered_cv_.notify_all();
            release_cv_.wait(lk, [this] { return released_; });
        }
    }

    void setCallback(Logger* target_logger, CallbackAction action) noexcept
    {
        std::lock_guard<std::mutex> lk(mtx_);
        target_logger_ = target_logger;
        action_ = action;
    }

    void flush() noexcept override {}

    bool waitUntilEntered()
    {
        std::unique_lock<std::mutex> lk(mtx_);
        return entered_cv_.wait_for(lk, std::chrono::seconds(2), [this] { return entered_; });
    }

    void release()
    {
        std::lock_guard<std::mutex> lk(mtx_);
        released_ = true;
        release_cv_.notify_all();
    }

    std::vector<std::string> messages() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return messages_;
    }

    std::vector<LogLevel::level> levels() const
    {
        std::lock_guard<std::mutex> lk(mtx_);
        return levels_;
    }

    bool stopThrew() const noexcept
    {
        return stop_threw_.load(std::memory_order_acquire);
    }

    bool startThrew() const noexcept
    {
        return start_threw_.load(std::memory_order_acquire);
    }

private:
    Logger* target_logger_ { nullptr };
    CallbackAction action_ { CallbackAction::None };
    mutable std::mutex mtx_;
    std::condition_variable entered_cv_;
    std::condition_variable release_cv_;
    std::vector<std::string> messages_;
    std::vector<LogLevel::level> levels_;
    bool entered_ { false };
    bool released_ { false };
    std::atomic<bool> stop_threw_ { false };
    std::atomic<bool> start_threw_ { false };
};

void callFormatMsgV(LogEvent& ev, const char* fmt, ...) noexcept
{
    va_list args;
    va_start(args, fmt);
    ev.formatMsgV(fmt, args);
    va_end(args);
}

class StderrPipeRedirector final {
public:
    StderrPipeRedirector()
    {
        std::fflush(stderr);
        if (::pipe(pipe_fds_) != 0)
            throw std::system_error(errno, std::generic_category(), "pipe(stderr)");

        saved_stderr_ = ::dup(STDERR_FILENO);
        if (saved_stderr_ < 0)
        {
            const int err = errno;
            (void)::close(pipe_fds_[0]);
            (void)::close(pipe_fds_[1]);
            pipe_fds_[0] = -1;
            pipe_fds_[1] = -1;
            throw std::system_error(err, std::generic_category(), "dup(STDERR_FILENO)");
        }

        if (::dup2(pipe_fds_[1], STDERR_FILENO) < 0)
        {
            const int err = errno;
            (void)::close(saved_stderr_);
            (void)::close(pipe_fds_[0]);
            (void)::close(pipe_fds_[1]);
            saved_stderr_ = -1;
            pipe_fds_[0] = -1;
            pipe_fds_[1] = -1;
            throw std::system_error(err, std::generic_category(), "dup2(STDERR_FILENO)");
        }

        (void)::close(pipe_fds_[1]);
        pipe_fds_[1] = -1;
    }

    ~StderrPipeRedirector()
    {
        restore();
        if (pipe_fds_[0] >= 0)
            (void)::close(pipe_fds_[0]);
        if (pipe_fds_[1] >= 0)
            (void)::close(pipe_fds_[1]);
    }

    StderrPipeRedirector(const StderrPipeRedirector&) = delete;
    StderrPipeRedirector& operator=(const StderrPipeRedirector&) = delete;

    std::string finishAndRead()
    {
        restore();
        std::string out;
        char buf[512] {};
        for (;;)
        {
            const ssize_t n = ::read(pipe_fds_[0], buf, sizeof(buf));
            if (n <= 0)
                break;
            out.append(buf, static_cast<std::size_t>(n));
        }
        (void)::close(pipe_fds_[0]);
        pipe_fds_[0] = -1;
        return out;
    }

private:
    void restore() noexcept
    {
        std::fflush(stderr);
        if (saved_stderr_ >= 0)
        {
            (void)::dup2(saved_stderr_, STDERR_FILENO);
            (void)::close(saved_stderr_);
            saved_stderr_ = -1;
        }
    }

    int pipe_fds_[2] { -1, -1 };
    int saved_stderr_ { -1 };
};

/***
 * @brief appender recording the active POSIX worker stack size via `pthread_getattr_np`
 */
class StackProbeAppender final: public BaseAppender {
public:
    void append(const LogEvent&) noexcept override
    {
#if defined(__linux__)
        pthread_attr_t attr {};
        if (::pthread_getattr_np(::pthread_self(), &attr) == 0)
        {
            std::size_t stack_sz = 0U;
            if (::pthread_attr_getstacksize(&attr, &stack_sz) == 0)
                observed_stack_.store(stack_sz, std::memory_order_release);
            (void)::pthread_attr_destroy(&attr);
        }
#endif
    }

    void flush() noexcept override {}

    std::size_t observedStack() const noexcept
    {
        return observed_stack_.load(std::memory_order_acquire);
    }

private:
    std::atomic<std::size_t> observed_stack_ { 0 };
};

TEST(LoggerLevel, ConversionsAndColors)
{
    EXPECT_EQ(LogLevel::toString(LogLevel::level::VERBOSE), "VERBOSE");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::DEBUG), "DEBUG");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::INFO), "INFO");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::NOTICE), "NOTICE");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::WARN), "WARN");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::ERROR), "ERROR");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::FATAL), "FATAL");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::OFF), "OFF");
    EXPECT_EQ(LogLevel::toString(LogLevel::level::UNKNOWN), "UNKNOWN");

    EXPECT_EQ(LogLevel::fromString("VERBOSE"), LogLevel::level::VERBOSE);
    EXPECT_EQ(LogLevel::fromString("DEBUG"), LogLevel::level::DEBUG);
    EXPECT_EQ(LogLevel::fromString("INFO"), LogLevel::level::INFO);
    EXPECT_EQ(LogLevel::fromString("NOTICE"), LogLevel::level::NOTICE);
    EXPECT_EQ(LogLevel::fromString("WARN"), LogLevel::level::WARN);
    EXPECT_EQ(LogLevel::fromString("ERROR"), LogLevel::level::ERROR);
    EXPECT_EQ(LogLevel::fromString("FATAL"), LogLevel::level::FATAL);
    EXPECT_EQ(LogLevel::fromString("OFF"), LogLevel::level::OFF);
    EXPECT_EQ(LogLevel::fromString("BOGUS"), LogLevel::level::UNKNOWN);
    EXPECT_EQ(LogLevel::fromString(""), LogLevel::level::UNKNOWN);

    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::VERBOSE), 'V');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::DEBUG), 'D');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::INFO), 'I');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::NOTICE), 'N');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::WARN), 'W');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::ERROR), 'E');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::FATAL), 'F');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::OFF), '?');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::UNKNOWN), '?');

    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::VERBOSE).empty());
    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::DEBUG).empty());
    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::INFO).empty());
    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::NOTICE).empty());
    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::WARN).empty());
    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::ERROR).empty());
    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::FATAL).empty());
    EXPECT_TRUE(LogLevel::toAnsiColor(LogLevel::level::OFF).empty());
    EXPECT_TRUE(LogLevel::toAnsiColor(LogLevel::level::UNKNOWN).empty());
}

TEST(LoggerEvent, ZeroHeapMetadataAndFormatting)
{
    static_assert(std::is_default_constructible_v<LogEvent>);
    static_assert(std::is_nothrow_copy_assignable_v<LogEvent>);
    static_assert(std::is_nothrow_move_assignable_v<LogEvent>);

    LogEvent ev;
    EXPECT_EQ(ev.getLogLevelString(), "UNKNOWN");
    EXPECT_TRUE(ev.getFile().empty());
    EXPECT_TRUE(ev.getFunction().empty());
    EXPECT_EQ(ev.getLine(), 0U);

    ev.captureRuntimeContext();
    ev.setLogLevel(LogLevel::level::INFO);
    ev.setTag("imu");
    ev.setHostname("galaxy-pi-01");
    ev.setSourceLocation(std::source_location::current());

    EXPECT_EQ(ev.getLogLevelString(), "INFO");
    EXPECT_GT(ev.getMonotonicUs(), 0U);
    EXPECT_GT(ev.getRealtimeUs(), 0);
    EXPECT_GT(ev.getPID(), 0U);
    EXPECT_GT(ev.getTID(), 0U);
    EXPECT_EQ(ev.getTag(), "imu");
    EXPECT_EQ(ev.getHostname(), "galaxy-pi-01");
    EXPECT_FALSE(ev.getFile().empty());
    EXPECT_FALSE(ev.getFunction().empty());
    EXPECT_GT(ev.getLine(), 0U);

    /* empty and oversized inline fields */
    ev.setMsg("");
    EXPECT_FALSE(ev.isTruncated());
    EXPECT_TRUE(ev.getMsg().empty());

    const std::string long_msg(LogEvent::kMsgCapacity + 40U, 'A');
    ev.setMsg(long_msg);
    EXPECT_TRUE(ev.isTruncated());
    EXPECT_EQ(ev.getMsg().size(), LogEvent::kMsgCapacity);

    ev.setTag("");
    EXPECT_TRUE(ev.getTag().empty());
    ev.setTag(std::string(LogEvent::kTagCapacity + 12U, 'T'));
    EXPECT_EQ(ev.getTag().size(), LogEvent::kTagCapacity);

    ev.setHostname("");
    EXPECT_TRUE(ev.getHostname().empty());
    ev.setHostname(std::string(LogEvent::kHostCapacity + 12U, 'H'));
    EXPECT_EQ(ev.getHostname().size(), LogEvent::kHostCapacity);

    /* printf-style formatMsgV null format, normal, and oversized truncation */
    callFormatMsgV(ev, nullptr);
    EXPECT_TRUE(ev.getMsg().empty());
    EXPECT_FALSE(ev.isTruncated());

    callFormatMsgV(ev, "%s", long_msg.c_str());
    EXPECT_TRUE(ev.isTruncated());
    EXPECT_EQ(ev.getMsg().size(), LogEvent::kMsgCapacity);

    callFormatMsgV(ev, "ok=%d", 9);
    EXPECT_FALSE(ev.isTruncated());
    EXPECT_EQ(ev.getMsg(), "ok=9");

#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
    ev.formatMsg("gyro=({:.2f},{:.2f})", 1.25, -0.5);
    EXPECT_FALSE(ev.isTruncated());
    EXPECT_EQ(ev.getMsg(), "gyro=(1.25,-0.50)");

    ev.formatMsg("{}", long_msg);
    EXPECT_TRUE(ev.isTruncated());
    EXPECT_EQ(ev.getMsg().size(), LogEvent::kMsgCapacity);
#endif
}

TEST(BaseAppenderFormat, CapacitiesMasksAndSourceLocationCombinations)
{
    CaptureAppender app;
    app.setThresholdLevel(LogLevel::level::WARN);
    EXPECT_EQ(app.getThresholdLevel(), LogLevel::level::WARN);
    app.setFormatMask(LOG_FMT_NONE);
    EXPECT_EQ(app.getFormatMask(), static_cast<std::uint32_t>(LOG_FMT_NONE));

    LogEvent ev;
    ev.captureRuntimeContext();
    ev.setLogLevel(LogLevel::level::INFO);
    ev.setSeq(42U);
    ev.setTag("imu");
    ev.setHostname("robot-01");
    ev.setMsg("payload");

    /* zero / tiny / null capacities return 0 */
    char small[32] {};
    EXPECT_EQ(app.formatForTest(nullptr, sizeof(small), ev), 0U);
    EXPECT_EQ(app.formatForTest(small, 0U, ev), 0U);
    EXPECT_EQ(app.formatForTest(small, 1U, ev), 0U);
    app.setColorEnabled(false);
    EXPECT_EQ(app.formatForTest(small, 2U, ev), 0U);
    app.setColorEnabled(true);
    EXPECT_EQ(app.formatForTest(small, LogLevel::kColorReset.size() + 2U, ev), 0U);

    /* color enabled with UNKNOWN level skips ANSI escape sequences */
    LogEvent unknown_ev;
    unknown_ev.setLogLevel(LogLevel::level::UNKNOWN);
    unknown_ev.setMsg("");
    char line[512] {};
    app.setFormatMask(LOG_FMT_NONE);
    app.setColorEnabled(true);
    const std::size_t empty_len = app.formatForTest(line, sizeof(line), unknown_ev);
    EXPECT_EQ(std::string_view(line, empty_len), "\n");

    /* tight buffer truncates mid-view and saturates subsequent appends */
    app.setColorEnabled(false);
    app.setFormatMask(kLogFmtAll);
    ev.setSourceLocation(std::source_location::current());
    const std::size_t trunc_len = app.formatForTest(small, 12U, ev);
    ASSERT_GT(trunc_len, 0U);
    EXPECT_LT(trunc_len, 12U);
    EXPECT_EQ(small[trunc_len - 1U], '\n');

    /* long tag skips right padding */
    LogEvent long_tag_ev = ev;
    long_tag_ev.setTag("abcdefghijklmnopqrst");
    app.setFormatMask(LOG_FMT_TAG);
    const std::size_t tag_len = app.formatForTest(line, sizeof(line), long_tag_ev);
    EXPECT_EQ(std::string_view(line, tag_len), "abcdefghijklmnopqrst payload\n");

    /* single bracket fields exercise need_space == false for each field */
    app.setFormatMask(LOG_FMT_HOST);
    EXPECT_EQ(
        std::string_view(line, app.formatForTest(line, sizeof(line), ev)),
        "[robot-01] payload\n"
    );

    LogEvent no_host_ev = ev;
    no_host_ev.setHostname("");
    EXPECT_EQ(
        std::string_view(line, app.formatForTest(line, sizeof(line), no_host_ev)),
        "[] payload\n"
    );

    app.setFormatMask(LOG_FMT_P_INFO);
    EXPECT_NE(
        std::string_view(line, app.formatForTest(line, sizeof(line), ev)).find("[P"),
        std::string_view::npos
    );
    app.setFormatMask(LOG_FMT_T_INFO);
    EXPECT_NE(
        std::string_view(line, app.formatForTest(line, sizeof(line), ev)).find("[T"),
        std::string_view::npos
    );
    app.setFormatMask(LOG_FMT_SEQ);
    EXPECT_EQ(
        std::string_view(line, app.formatForTest(line, sizeof(line), ev)),
        "[#42] payload\n"
    );

    /* source location flag combinations */
    LogEvent no_loc_ev;
    no_loc_ev.setLogLevel(LogLevel::level::INFO);
    no_loc_ev.setMsg("plain");
    app.setFormatMask(LOG_FMT_DIR | LOG_FMT_LINE | LOG_FMT_FUNC);
    EXPECT_EQ(
        std::string_view(line, app.formatForTest(line, sizeof(line), no_loc_ev)),
        "plain\n"
    );

    app.setFormatMask(LOG_FMT_DIR);
    const std::string_view dir_only(line, app.formatForTest(line, sizeof(line), ev));
    EXPECT_NE(dir_only.find(ev.getFile()), std::string_view::npos);
    EXPECT_EQ(dir_only.find(ev.getFunction()), std::string_view::npos);

    app.setFormatMask(LOG_FMT_LINE);
    const std::string_view line_only(line, app.formatForTest(line, sizeof(line), ev));
    EXPECT_NE(line_only.find('('), std::string_view::npos);
    EXPECT_EQ(line_only.find(ev.getFile()), std::string_view::npos);

    app.setFormatMask(LOG_FMT_FUNC);
    const std::string_view func_only(line, app.formatForTest(line, sizeof(line), ev));
    EXPECT_NE(func_only.find(ev.getFunction()), std::string_view::npos);
    EXPECT_EQ(func_only.find(ev.getFile()), std::string_view::npos);

    app.setFormatMask(LOG_FMT_DIR | LOG_FMT_FUNC);
    const std::string_view dir_func(line, app.formatForTest(line, sizeof(line), ev));
    EXPECT_NE(dir_func.find(ev.getFile()), std::string_view::npos);
    EXPECT_NE(dir_func.find(ev.getFunction()), std::string_view::npos);

    app.setFormatMask(LOG_FMT_LINE | LOG_FMT_FUNC);
    const std::string_view line_func(line, app.formatForTest(line, sizeof(line), ev));
    EXPECT_NE(line_func.find(ev.getFunction()), std::string_view::npos);
    EXPECT_EQ(line_func.find(ev.getFile()), std::string_view::npos);
}

TEST(LoggerMacros, DispatchAcrossReferencePointerAndNull)
{
    CaptureAppender cap;
    Logger logger("macro-test", LogLevel::level::VERBOSE, Logger::Option { .async = false });
    logger.setAppender(&cap);

    LOG_VERBOSE(logger, "m", "v");
    LOG_DEBUG(logger, "m", "d");
    LOG_INFO(logger, "m", "i");
    LOG_NOTICE(logger, "m", "n");
    LOG_WARN(logger, "m", "w");
    LOG_ERROR(logger, "m", "e");
    LOG_FATAL(logger, "m", "f");

    Logger* logger_ptr = &logger;
    LOG_PRINTF_INFO(logger_ptr, "m", "pf=%d", 7);
#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
    LOG_FMT_NOTICE(logger_ptr, "m", "fmt={}+{}={}", 1, 2, 3);
#else
    LOG_PRINTF_NOTICE(logger_ptr, "m", "fmt=%d+%d=%d", 1, 2, 3);
#endif

    Logger* null_logger = nullptr;
    EXPECT_NO_THROW(LOG_INFO(null_logger, "m", "ignored"));
    EXPECT_NO_THROW(LOG_PRINTF_WARN(null_logger, "m", "ignored %d", 1));

    const auto events = cap.snapshot();
    ASSERT_EQ(events.size(), 9U);
    EXPECT_EQ(events[0].getLogLevel(), LogLevel::level::VERBOSE);
    EXPECT_EQ(events[6].getLogLevel(), LogLevel::level::FATAL);
    EXPECT_EQ(events[7].getMsg(), "pf=7");
    EXPECT_EQ(events[8].getMsg(), "fmt=1+2=3");
}

TEST(ConsoleAppender, PipeOutputColorAndErrorCounting)
{
    EXPECT_THROW((void)ConsoleAppender("invalid"), std::invalid_argument);
    EXPECT_THROW((void)ConsoleAppender(-1), std::invalid_argument);

    int fds[2] { -1, -1 };
    ASSERT_EQ(::pipe(fds), 0);

    {
        ConsoleAppender console(fds[1], true);
        console.setFormatMask(kLogFmtAll);
        console.setColorEnabled(true);

        Logger logger("console-test", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setHostname("node-alpha");
        logger.setAppender(&console);

        LOG_INFO(logger, "serial", "hello color");
        console.setColorEnabled(false);
        LOG_PRINTF_WARN(logger, "serial", "temp=%d", 68);
        EXPECT_EQ(console.getWriteErrors(), 0U);
    }

    char buf[2048] {};
    const ssize_t n = ::read(fds[0], buf, sizeof(buf) - 1U);
    (void)::close(fds[0]);
    ASSERT_GT(n, 0);

    const std::string output(buf, static_cast<std::size_t>(n));
    EXPECT_NE(output.find("\033[36;22m"), std::string::npos);
    EXPECT_NE(output.find("I/serial"), std::string::npos);
    EXPECT_NE(output.find("node-alpha"), std::string::npos);
    EXPECT_NE(output.find("hello color"), std::string::npos);
    EXPECT_NE(output.find("W/serial"), std::string::npos);
    EXPECT_NE(output.find("temp=68"), std::string::npos);

    /* writing to an already closed descriptor must fail cleanly and increment write_errors_ */
    const int closed_fd = ::open("/dev/null", O_WRONLY | O_CLOEXEC);
    ASSERT_GE(closed_fd, 0);
    ASSERT_EQ(::close(closed_fd), 0);

    ConsoleAppender broken_console(closed_fd, false);
    Logger err_logger("console-err", LogLevel::level::VERBOSE, Logger::Option { .async = false });
    err_logger.setAppender(&broken_console);
    LOG_ERROR(err_logger, "serial", "write failure expected");
    EXPECT_EQ(broken_console.getWriteErrors(), 1U);
}

TEST(ConsoleAppender, StderrRoutingThresholdAndEmptyEvent)
{
    StderrPipeRedirector redirect;
    ConsoleAppender err_console("stderr");
    err_console.setThresholdLevel(LogLevel::level::WARN);
    err_console.setColorEnabled(false);

    Logger logger("stderr-test", LogLevel::level::VERBOSE, Logger::Option { .async = false });
    logger.setAppender(&err_console);

    LOG_INFO(logger, "err", "filtered below appender threshold");
    LOG_WARN(logger, "err", "");
    LOG_ERROR(logger, "err", "stderr error line");
    LOG_FATAL(logger, "err", "stderr fatal line");
    logger.flush();
    EXPECT_EQ(err_console.getWriteErrors(), 0U);

    const std::string captured = redirect.finishAndRead();
    EXPECT_EQ(captured.find("filtered below appender threshold"), std::string::npos);
    EXPECT_NE(captured.find("W/err"), std::string::npos);
    EXPECT_NE(captured.find("stderr error line"), std::string::npos);
    EXPECT_NE(captured.find("stderr fatal line"), std::string::npos);
}

TEST(FileAppender, DirectoryCreationRotationAndReopen)
{
    EXPECT_THROW((void)FileAppender(""), std::invalid_argument);
    EXPECT_THROW(
        (void)FileAppender(std::string(FileAppender::kPathCapacity + 1U, 'x')),
        std::invalid_argument
    );

    ScopedTempDir tmp("test_logger_files");
    const std::filesystem::path log_path = tmp.path() / "nested" / "robot.log";

    {
        FileAppender file_app(log_path.string(), 256U, 3U, true, LogLevel::level::ERROR);
        EXPECT_FALSE(file_app.isColorEnabled());

        Logger logger("file-test", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setHostname("licheerv-01");
        logger.setAppender(&file_app);

        for (int i = 0; i < 30; ++i)
            LOG_PRINTF_INFO(logger, "rec", "frame=%04d payload=0123456789abcdef", i);

        /* ERROR triggers immediate buffer flush + fsync */
        LOG_ERROR(logger, "rec", "fault detected");
        logger.flush();
        EXPECT_EQ(file_app.getWriteErrors(), 0U);
    }

    EXPECT_TRUE(std::filesystem::exists(log_path));
    EXPECT_TRUE(std::filesystem::exists(log_path.string() + ".0"));
    EXPECT_TRUE(std::filesystem::exists(log_path.string() + ".1"));
    EXPECT_TRUE(std::filesystem::exists(log_path.string() + ".2"));
    EXPECT_FALSE(std::filesystem::exists(log_path.string() + ".3"));

    const std::string active_content = readFileText(log_path);
    const std::string backup0_content = readFileText(log_path.string() + ".0");
    EXPECT_EQ(active_content.find("\033["), std::string::npos);
    EXPECT_EQ(backup0_content.find("\033["), std::string::npos);
    EXPECT_TRUE(
        active_content.find("fault detected") != std::string::npos
        || backup0_content.find("fault detected") != std::string::npos
    );
    EXPECT_TRUE(
        active_content.find("licheerv-01") != std::string::npos
        || backup0_content.find("licheerv-01") != std::string::npos
    );

    /* reopen with truncation resets tracked file size */
    {
        FileAppender file_app(log_path.string(), 4096U, 2U, false);
        file_app.reopen(true);
        EXPECT_EQ(file_app.getFileSize(), 0U);
    }
}

TEST(FileAppender, ErrorsSettingsZeroRotationAndBrokenFd)
{
    ScopedTempDir tmp("test_logger_file_edge");

    /* regular file blocking parent directory creation triggers mkdir ENOTDIR */
    const std::filesystem::path blocker = tmp.path() / "blocker_file";
    {
        std::ofstream ofs(blocker, std::ios::binary);
        ofs << "x";
    }
    EXPECT_THROW(
        (void)FileAppender((blocker / "sub" / "app.log").string()),
        std::system_error
    );
    /* opening an existing directory as log file triggers open EISDIR */
    EXPECT_THROW((void)FileAppender(tmp.path().string()), std::system_error);

    /* opening an empty existing file with is_trunc=false reports size 0 */
    const std::filesystem::path empty_file = tmp.path() / "empty.log";
    {
        std::ofstream ofs(empty_file, std::ios::binary);
    }
    {
        FileAppender app(empty_file.string(), 0U, 0U, false, LogLevel::level::FATAL);
        EXPECT_EQ(app.getFileSize(), 0U);

        /* threshold filtering on FileAppender */
        app.setThresholdLevel(LogLevel::level::WARN);
        Logger logger("file-zero", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&app);
        LOG_INFO(logger, "f", "filtered by appender threshold");
        logger.flush();
        EXPECT_EQ(app.getFileSize(), 0U);

        /* max_file_size == 0 disables rotation even past kBufferCapacity */
        app.setThresholdLevel(LogLevel::level::VERBOSE);
        app.setFsyncEnabled(false);
        app.setSyncLevel(LogLevel::level::FATAL);
        const std::string chunk(96U, 'B');
        for (int i = 0; i < 120; ++i)
            LOG_INFO(logger, "bulk", chunk);
        logger.flush();
        EXPECT_GT(app.getFileSize(), FileAppender::kBufferCapacity);
        EXPECT_FALSE(std::filesystem::exists(empty_file.string() + ".0"));

        /* rotate with max_backup_num == 0 and fsync disabled */
        app.setMaxBackupNum(0U);
        app.setMaxFileSize(200U);
        app.setSyncLevel(LogLevel::level::WARN);
        LOG_WARN(logger, "rot", chunk);
        EXPECT_FALSE(std::filesystem::exists(empty_file.string() + ".0"));
        EXPECT_EQ(app.getWriteErrors(), 0U);
    }

    /* non-empty directory at <path>.0 triggers rename error during rotation */
    const std::filesystem::path rename_err_path = tmp.path() / "rename_err.log";
    const std::filesystem::path backup_dir = rename_err_path.string() + ".0";
    std::filesystem::create_directories(backup_dir);
    {
        std::ofstream ofs(backup_dir / "keep", std::ios::binary);
        ofs << "busy";
    }
    {
        FileAppender app(rename_err_path.string(), 120U, 1U, true, LogLevel::level::ERROR);
        Logger logger("rot-err", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&app);
        LOG_INFO(logger, "r", std::string(140U, 'R'));
        logger.flush();
        EXPECT_GE(app.getWriteErrors(), 1U);
    }

    /* removing parent directory before rotation leaves fd_ < 0 cleanly */
    const std::filesystem::path vanish_dir = tmp.path() / "vanish";
    const std::filesystem::path vanish_log = vanish_dir / "v.log";
    {
        FileAppender app(vanish_log.string(), 120U, 1U, true, LogLevel::level::ERROR);
        Logger logger("vanish", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&app);
        std::filesystem::remove_all(vanish_dir);
        LOG_INFO(logger, "v", std::string(140U, 'V'));
        logger.flush();
        const std::uint64_t errs_after_rot = app.getWriteErrors();
        EXPECT_GE(errs_after_rot, 1U);
        /* subsequent append sees fd_ < 0 and counts write error without crashing */
        LOG_ERROR(logger, "v", "after failed rotate");
        EXPECT_GT(app.getWriteErrors(), errs_after_rot);
    }

    /* /dev/full triggers write failure and fsync failure error accounting */
    if (::access("/dev/full", W_OK) == 0)
    {
        FileAppender full_app("/dev/full", 0U, 0U, false, LogLevel::level::ERROR);
        Logger logger("dev-full", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&full_app);
        LOG_ERROR(logger, "full", "enospc expected");
        EXPECT_GE(full_app.getWriteErrors(), 2U);
    }
}

TEST(LoggerAppenderManagement, RegistrationErrorsAndMiddleRemoval)
{
    std::array<CaptureAppender, Logger::kMaxAppenders> table;
    CaptureAppender extra;
    Logger logger("app-mgmt", LogLevel::level::VERBOSE, Logger::Option { .async = false });
    EXPECT_THROW(logger.setAppender(nullptr), std::invalid_argument);
    EXPECT_THROW(logger.removeAppender(&extra), std::invalid_argument);

    for (auto& app: table)
        logger.setAppender(&app);

    EXPECT_THROW(logger.setAppender(&table[0]), std::invalid_argument);
    EXPECT_THROW(logger.setAppender(&extra), std::invalid_argument);

    /* remove middle entry and verify remaining entries shift intact */
    logger.removeAppender(&table[1]);
    EXPECT_THROW(logger.removeAppender(&table[1]), std::invalid_argument);

    LOG_INFO(logger, "mgmt", "after-middle-remove");
    EXPECT_EQ(table[0].count(), 1U);
    EXPECT_EQ(table[1].count(), 0U);
    EXPECT_EQ(table[2].count(), 1U);
    EXPECT_EQ(table[Logger::kMaxAppenders - 1U].count(), 1U);
    logger.clearAppenders();
}

TEST(LoggerFilter, ThresholdsTagsKeywordsHexdumpAndAssert)
{
    CaptureAppender cap;
    Logger logger("filter-test", LogLevel::level::DEBUG, Logger::Option { .async = false });
    logger.setAppender(&cap);

    /* global threshold */
    LOG_VERBOSE(logger, "imu", "drop verbose");
    LOG_DEBUG(logger, "imu", "keep debug");
    EXPECT_EQ(cap.count(), 1U);

    /* per-tag level override */
    EXPECT_FALSE(logger.setTagLevel("imu", LogLevel::level::UNKNOWN));
    EXPECT_TRUE(logger.setTagLevel("imu", LogLevel::level::WARN));
    EXPECT_EQ(logger.getTagLevel("imu"), LogLevel::level::WARN);
    LOG_INFO(logger, "imu", "drop imu info");
    LOG_WARN(logger, "imu", "keep imu warn");
    LOG_INFO(logger, "motor", "keep motor info");
    EXPECT_EQ(cap.count(), 3U);

    /* remove tag override via VERBOSE */
    EXPECT_TRUE(logger.setTagLevel("imu", LogLevel::level::VERBOSE));
    EXPECT_EQ(logger.getTagLevel("imu"), LogLevel::level::VERBOSE);
    LOG_INFO(logger, "imu", "imu info restored");
    EXPECT_EQ(cap.count(), 4U);

    /* substring tag filter */
    logger.setFilterTag("mot");
    LOG_INFO(logger, "imu", "filtered out");
    LOG_INFO(logger, "motor_left", "matched tag");
    EXPECT_EQ(cap.count(), 5U);
    logger.setFilterTag("");

    /* substring keyword filter */
    logger.setFilterKeyword("ERR_CRC");
    LOG_ERROR(logger, "bus", "all good");
    LOG_ERROR(logger, "bus", "packet ERR_CRC on spi0");
    EXPECT_EQ(cap.count(), 6U);
    logger.setFilterKeyword("");

    /* master output toggle */
    logger.setOutputEnabled(false);
    LOG_FATAL(logger, "bus", "suppressed");
    EXPECT_EQ(cap.count(), 6U);
    logger.setOutputEnabled(true);

    /* hexdump */
    const std::uint8_t sample[20] = { 0x41, 0x42, 0x43, 0x00, 0x7F, 0x30, 0x31, 0x32, 0x33, 0x34,
                                      0x35, 0x36, 0x37, 0x38, 0x39, 0x44, 0x45, 0x46, 0x47, 0x48 };
    cap.clear();
    logger.hexdump("spi", "rx", 16U, sample, sizeof(sample));
    const auto hex_events = cap.snapshot();
    ASSERT_EQ(hex_events.size(), 2U);
    EXPECT_NE(hex_events[0].getMsg().find("HEX rx: 0000-000F:"), std::string::npos);
    EXPECT_NE(hex_events[0].getMsg().find("ABC..0123456789D"), std::string::npos);

    /* custom assert hook */
    static std::atomic<int> hook_hits { 0 };
    hook_hits.store(0, std::memory_order_relaxed);
    logger.setAssertHook([](std::string_view expr, const std::source_location& loc) noexcept {
        if (expr == "1 == 2" && loc.line() > 0U)
            hook_hits.fetch_add(1, std::memory_order_relaxed);
    });
    LOG_ASSERT(logger, 1 == 2);
    EXPECT_EQ(hook_hits.load(std::memory_order_relaxed), 1);

    /* default FATAL assert logging */
    logger.setAssertHook(nullptr);
    cap.clear();
    LOG_ASSERT(logger, 2 == 3);
    const auto assert_events = cap.snapshot();
    ASSERT_EQ(assert_events.size(), 1U);
    EXPECT_EQ(assert_events[0].getLogLevel(), LogLevel::level::FATAL);
    EXPECT_NE(assert_events[0].getMsg().find("2 == 3"), std::string::npos);
}

TEST(LoggerFilter, EdgeCasesDirectCallsTagOverflowAndHexdumpBounds)
{
    CaptureAppender cap;
    Logger logger("", LogLevel::level::INFO, Logger::Option { .async = false });
    EXPECT_EQ(logger.getName(), "root");
    EXPECT_EQ(logger.getDroppedCount(), 0U);
    EXPECT_EQ(logger.getNormalDroppedCount(), 0U);
    EXPECT_EQ(logger.getCriticalDroppedCount(), 0U);
    logger.setAppender(&cap);

    logger.setThresholdLevel(LogLevel::level::WARN);
    EXPECT_EQ(logger.getThresholdLevel(), LogLevel::level::WARN);

    /* direct calls exercise passesPreFilter guards bypassed by macros */
    EXPECT_FALSE(logger.log(LogLevel::level::UNKNOWN, "t", "unknown"));
    EXPECT_FALSE(logger.log(LogLevel::level::OFF, "t", "off"));
    EXPECT_FALSE(logger.log(LogLevel::level::INFO, "t", "below threshold"));
    logger.setOutputEnabled(false);
    EXPECT_FALSE(logger.log(LogLevel::level::ERROR, "t", "disabled"));
    logger.setOutputEnabled(true);

    logger.setThresholdLevel(LogLevel::level::VERBOSE);

    /* tag level lookup, updates, clipping, overflow, and clear */
    EXPECT_EQ(logger.getTagLevel(""), LogLevel::level::VERBOSE);
    EXPECT_EQ(logger.getTagLevel("missing"), LogLevel::level::VERBOSE);
    EXPECT_FALSE(logger.setTagLevel("", LogLevel::level::WARN));
    EXPECT_TRUE(logger.setTagLevel("never_set", LogLevel::level::VERBOSE));

    const std::string long_tag(LogEvent::kTagCapacity + 8U, 'x');
    EXPECT_TRUE(logger.setTagLevel(long_tag, LogLevel::level::WARN));
    EXPECT_EQ(logger.getTagLevel(long_tag), LogLevel::level::WARN);
    EXPECT_TRUE(logger.setTagLevel(long_tag, LogLevel::level::ERROR));
    EXPECT_EQ(logger.getTagLevel(long_tag), LogLevel::level::ERROR);
    EXPECT_EQ(logger.getTagLevel("unregistered"), LogLevel::level::VERBOSE);

    /* empty tag + empty message while tag overrides are active */
    EXPECT_TRUE(logger.log(LogLevel::level::INFO, "", ""));

    for (std::size_t i = 1U; i < Logger::kTagLvlMaxNum; ++i)
        EXPECT_TRUE(logger.setTagLevel("tag_" + std::to_string(i), LogLevel::level::WARN));
    EXPECT_FALSE(logger.setTagLevel("overflow_tag", LogLevel::level::WARN));

    logger.clearTagLevels();
    EXPECT_EQ(logger.getTagLevel(long_tag), LogLevel::level::VERBOSE);
    EXPECT_TRUE(logger.setTagLevel("after_clear", LogLevel::level::INFO));
    logger.clearTagLevels();

    /* hostname copy boundaries and empty hostname */
    char host_buf[16] {};
    EXPECT_EQ(logger.copyHostname(nullptr, sizeof(host_buf)), 0U);
    EXPECT_EQ(logger.copyHostname(host_buf, 0U), 0U);
    EXPECT_EQ(logger.copyHostname(host_buf, 1U), 0U);
    logger.setHostname("robot-long-name");
    EXPECT_EQ(logger.copyHostname(host_buf, 6U), 5U);
    EXPECT_EQ(std::string_view(host_buf), "robot");
    logger.setHostname("");
    EXPECT_EQ(logger.copyHostname(host_buf, sizeof(host_buf)), 0U);

    /* submit / logPrintf / logFormat pre-filter and keyword rejection paths */
    logger.setFilterKeyword("MATCH");
    LogEvent raw_ev;
    raw_ev.setLogLevel(LogLevel::level::INFO);
    raw_ev.setTag("sub");
    raw_ev.setMsg("no_kw");
    EXPECT_FALSE(logger.submit(raw_ev));

    raw_ev.setLogLevel(LogLevel::level::UNKNOWN);
    EXPECT_FALSE(logger.submit(raw_ev));

    raw_ev.setLogLevel(LogLevel::level::INFO);
    raw_ev.setMsg("has MATCH");
    EXPECT_TRUE(logger.submit(raw_ev));

    const char* volatile null_fmt = nullptr;
    EXPECT_FALSE(
        logger.logPrintf(LogLevel::level::INFO, "pf", std::source_location::current(), null_fmt, 0)
    );
    EXPECT_FALSE(
        logger.logPrintf(LogLevel::level::OFF, "pf", std::source_location::current(), "MATCH %d", 1)
    );
    EXPECT_FALSE(
        logger.logPrintf(LogLevel::level::INFO, "pf", std::source_location::current(), "drop %d", 1)
    );
    const std::string huge_msg = "MATCH_" + std::string(LogEvent::kMsgCapacity + 20U, 'M');
    EXPECT_TRUE(
        logger.logPrintf(
            LogLevel::level::INFO,
            "pf",
            std::source_location::current(),
            "%s",
            huge_msg.c_str()
        )
    );

#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
    EXPECT_FALSE(
        logger.logFormat(LogLevel::level::OFF, "fm", std::source_location::current(), "MATCH {}", 1)
    );
    EXPECT_FALSE(
        logger.logFormat(LogLevel::level::INFO, "fm", std::source_location::current(), "drop {}", 1)
    );
#endif
    logger.setFilterKeyword("");

    /* hexdump edge cases: null, zero size, filtered threshold, width 0 and > 32, long name */
    cap.clear();
    const std::uint8_t bytes[4] = { 0xDE, 0xAD, 0xBE, 0xEF };
    logger.hexdump("hex", "buf", 16U, nullptr, sizeof(bytes));
    logger.hexdump("hex", "buf", 16U, bytes, 0U);
    logger.setThresholdLevel(LogLevel::level::WARN);
    logger.hexdump("hex", "buf", 16U, bytes, sizeof(bytes));
    EXPECT_EQ(cap.count(), 0U);

    logger.setThresholdLevel(LogLevel::level::VERBOSE);
    logger.hexdump("hex", "very_long_hexdump_label_exceeding_24_bytes", 0U, bytes, sizeof(bytes));
    logger.hexdump("hex", "wide", 64U, bytes, sizeof(bytes));
    EXPECT_EQ(cap.count(), 2U);

    /* assertFailed clips long expressions */
    cap.clear();
    logger.assertFailed(std::string(220U, 'E'));
    ASSERT_EQ(cap.count(), 1U);
    EXPECT_EQ(cap.snapshot()[0].getLogLevel(), LogLevel::level::FATAL);
}

TEST(LoggerHostname, DefaultOverrideAndEventPreservation)
{
    CaptureAppender cap;
    Logger logger("host-test", LogLevel::level::INFO, Logger::Option { .async = false });
    logger.setAppender(&cap);

    char os_host[LogEvent::kHostCapacity + 1] {};
    ASSERT_EQ(::gethostname(os_host, LogEvent::kHostCapacity), 0);

    char cached_host[LogEvent::kHostCapacity + 1] {};
    const std::size_t len = logger.copyHostname(cached_host, sizeof(cached_host));
    EXPECT_GT(len, 0U);
    EXPECT_EQ(std::string_view(cached_host, len), std::string_view(os_host));

    LOG_INFO(logger, "sys", "default host");
    logger.setHostname("robot-unit-07");
    LOG_INFO(logger, "sys", "overridden host");

    LogEvent custom;
    custom.captureRuntimeContext();
    custom.setLogLevel(LogLevel::level::INFO);
    custom.setTag("sys");
    custom.setHostname("remote-peer-02");
    custom.setMsg("peer event");
    EXPECT_TRUE(logger.submit(custom));

    const auto events = cap.snapshot();
    ASSERT_EQ(events.size(), 3U);
    EXPECT_EQ(events[0].getHostname(), std::string_view(os_host));
    EXPECT_EQ(events[1].getHostname(), "robot-unit-07");
    EXPECT_EQ(events[2].getHostname(), "remote-peer-02");
}

TEST(LoggerAsync, DualQueueIsolationAndCriticalPriority)
{
    CaptureAppender cap;
    Logger::Option opts {};
    opts.normal_capacity = 4U;
    opts.critical_capacity = 4U;
    opts.async = true;

    Logger logger("drop-test", LogLevel::level::VERBOSE, opts);
    logger.setAppender(&cap);

    /* fill normal ring before starting worker: 4 accepted, 6 dropped */
    for (int i = 0; i < 10; ++i)
        LOG_PRINTF_INFO(logger, "norm", "n=%d", i);
    EXPECT_EQ(logger.getNormalDroppedCount(), 6U);
    EXPECT_EQ(logger.getCriticalDroppedCount(), 0U);

    /* critical ring remains available despite saturated normal ring */
    LOG_ERROR(logger, "crit", "c0");
    LOG_FATAL(logger, "crit", "c1");
    EXPECT_EQ(logger.getCriticalDroppedCount(), 0U);
    EXPECT_EQ(logger.getDroppedCount(), 6U);

    logger.start();
    logger.flush();
    logger.stop();

    const auto events = cap.snapshot();
    ASSERT_EQ(events.size(), 6U);
    EXPECT_EQ(events[0].getLogLevel(), LogLevel::level::ERROR);
    EXPECT_EQ(events[1].getLogLevel(), LogLevel::level::FATAL);
    EXPECT_GE(cap.flushCount(), 1U);
}

TEST(LoggerAsync, BlockingAppenderOverflowAndFlush)
{
    Logger::Option opts {};
    opts.normal_capacity = 2U;
    opts.critical_capacity = 2U;
    opts.async = true;

    BlockingAppender blocking;
    Logger logger("overflow-test", LogLevel::level::DEBUG, opts);
    logger.setAppender(&blocking);
    logger.start();

    LOG_INFO(logger, "ovf", "first");
    ASSERT_TRUE(blocking.waitUntilEntered());

    LOG_INFO(logger, "ovf", "second");
    LOG_INFO(logger, "ovf", "third");
    LOG_INFO(logger, "ovf", "fourth");
    EXPECT_EQ(logger.getNormalDroppedCount(), 1U);

    blocking.release();
    EXPECT_NO_THROW(logger.flush());
    EXPECT_NO_THROW(logger.stop());

    EXPECT_EQ(blocking.messages(), (std::vector<std::string> { "first", "second", "third" }));
}

TEST(LoggerAsync, FlushFromAppenderCallbackDoesNotDeadlock)
{
    BlockingAppender blocking;
    Logger::Option opts {};
    opts.async = true;
    Logger logger("flush-cb", LogLevel::level::DEBUG, opts);
    blocking.setCallback(&logger, BlockingAppender::CallbackAction::Flush);
    blocking.release();
    logger.setAppender(&blocking);
    logger.start();

    LOG_INFO(logger, "cb", "callback flush");
    EXPECT_NO_THROW(logger.flush());
    EXPECT_NO_THROW(logger.stop());
    EXPECT_EQ(blocking.messages(), (std::vector<std::string> { "callback flush" }));
}

TEST(LoggerAsync, StopFromAppenderCallbackThrows)
{
    BlockingAppender blocking;
    Logger::Option opts {};
    opts.async = true;
    Logger logger("stop-cb", LogLevel::level::DEBUG, opts);
    blocking.setCallback(&logger, BlockingAppender::CallbackAction::Stop);
    blocking.release();
    logger.setAppender(&blocking);
    logger.start();

    LOG_INFO(logger, "cb", "callback stop");
    logger.flush();
    logger.stop();
    EXPECT_TRUE(blocking.stopThrew());
}

TEST(LoggerAsync, LoggerWithoutAppender)
{
    Logger logger("no-appender");
    logger.start();
    EXPECT_NO_THROW(LOG_INFO(logger, "none", "discarded"));
    EXPECT_NO_THROW(logger.flush());
    EXPECT_NO_THROW(logger.stop());
}

TEST(LoggerAsync, MultiThreadedStressAndRestart)
{
    CaptureAppender cap;
    Logger::Option opts {};
    opts.normal_capacity = 512U;
    opts.critical_capacity = 128U;
    opts.async = true;

    Logger logger("mt-test", LogLevel::level::DEBUG, opts);
    logger.setAppender(&cap);
    logger.start();

    constexpr int kThreads = 8;
    constexpr int kPerThread = 1000;
    std::atomic<std::uint64_t> accepted { 0 };
    std::vector<std::thread> producers;
    producers.reserve(kThreads);

    for (int t = 0; t < kThreads; ++t)
    {
        producers.emplace_back([&, t]() {
            for (int i = 0; i < kPerThread; ++i)
            {
                const bool is_err = (i % 50 == 0);
                const bool ok = logger.logPrintf(
                    is_err ? LogLevel::level::ERROR : LogLevel::level::INFO,
                    is_err ? "fault" : "loop",
                    std::source_location::current(),
                    "tid=%d iter=%d",
                    t,
                    i
                );
                if (ok)
                    accepted.fetch_add(1U, std::memory_order_relaxed);

                /* interleave lock-free runtime hostname updates */
                if (t == 0 && (i % 200 == 0))
                    logger.setHostname((i % 400 == 0) ? "board-a" : "board-b");
            }
        });
    }

    for (auto& th: producers)
        th.join();

    logger.flush();
    logger.stop();

    const std::uint64_t total_attempts = static_cast<std::uint64_t>(kThreads) * kPerThread;
    const std::uint64_t dropped = logger.getDroppedCount();
    const auto events = cap.snapshot();
    EXPECT_EQ(accepted.load() + dropped, total_attempts);
    EXPECT_EQ(events.size(), accepted.load());

    std::set<std::uint64_t> seqs;
    for (const auto& ev: events)
    {
        EXPECT_GT(ev.getSeq(), 0U);
        EXPECT_FALSE(ev.getHostname().empty());
        EXPECT_TRUE(seqs.insert(ev.getSeq()).second);
    }

    /* verify restart after stop() */
    cap.clear();
    logger.start();
#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
    LOG_FMT_NOTICE(logger, "lifecycle", "restarted ok {}", 42);
#else
    LOG_NOTICE(logger, "lifecycle", "restarted ok 42");
#endif
    logger.flush();
    logger.stop();

    const auto restarted = cap.snapshot();
    ASSERT_EQ(restarted.size(), 1U);
    EXPECT_EQ(restarted[0].getMsg(), "restarted ok 42");
}

TEST(LoggerManager, SingletonAndProducerLatencySmoke)
{
    Logger& root = getLogger();
    Logger& root_again = getLogger();
    EXPECT_EQ(&root, &root_again);
    EXPECT_EQ(root.getName(), "root");

    CaptureAppender cap;
    root.setAppender(&cap);

    constexpr int kSamples = 128;
    Latency latency;
    latency.reserve(kSamples);

    {
        StdoutRedirector devnull("/dev/null");
        for (int i = 0; i < kSamples; ++i)
        {
            TicToc timer;
            timer.tic();
            LOG_PRINTF_INFO(root, "mgr", "sample=%d", i);
            latency.add(timer.toc());
        }
        root.flush();
    }

    root.removeAppender(&cap);
    EXPECT_EQ(latency.count(), static_cast<std::size_t>(kSamples));
    EXPECT_EQ(cap.count(), static_cast<std::size_t>(kSamples));
}

TEST(LoggerOption, SyncSkipsAsyncQueuesBoundedStackAndDiagnostics)
{
    /* compact inline object footprint suitable for bounded-stack threads and Node embedding */
    static_assert(sizeof(Logger) <= 512U);

    /* zero queue capacities succeed in sync mode because MPMCQueue rings are never allocated */
    CaptureAppender cap;
    Logger sync_logger(
        "sync-lean",
        LogLevel::level::INFO,
        Logger::Option { .normal_capacity = 0U, .critical_capacity = 0U, .async = false }
    );
    EXPECT_FALSE(sync_logger.isAsync());
    EXPECT_EQ(sync_logger.getWorkerStackSize(), 0U);
    const Logger::Stats sync_stats = sync_logger.getStats();
    EXPECT_EQ(sync_stats.total_dropped, 0U);
    EXPECT_EQ(sync_stats.normal_completed, 0U);
    EXPECT_EQ(sync_stats.critical_completed, 0U);

    sync_logger.setAppender(&cap);
    sync_logger.start();
    LOG_INFO(sync_logger, "sync", "zero-queue dispatch");
    sync_logger.flush();
    sync_logger.stop();
    EXPECT_EQ(cap.count(), 1U);

    /* re-entrant flush/stop inside sync-mode appender callback must not deadlock */
    BlockingAppender sync_reentrant(&sync_logger, BlockingAppender::CallbackAction::Flush);
    sync_reentrant.release();
    sync_logger.clearAppenders();
    sync_logger.setAppender(&sync_reentrant);
    LOG_INFO(sync_logger, "sync", "reentrant-flush");

    BlockingAppender sync_stop(&sync_logger, BlockingAppender::CallbackAction::Stop);
    sync_stop.release();
    sync_logger.clearAppenders();
    sync_logger.setAppender(&sync_stop);
    LOG_INFO(sync_logger, "sync", "reentrant-stop");
    EXPECT_TRUE(sync_stop.stopThrew());
    sync_logger.clearAppenders();

    /* worker stack size below host minimum or overflowing page alignment fails fast */
    EXPECT_THROW(
        (void)Logger(
            "bad-stack",
            LogLevel::level::INFO,
            Logger::Option {
                .async = true,
                .worker_stack_size = Logger::getMinWorkerStackSize() - 1U,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)Logger(
            "overflow-stack",
            LogLevel::level::INFO,
            Logger::Option {
                .async = true,
                .worker_stack_size = std::numeric_limits<std::size_t>::max(),
            }
        ),
        std::invalid_argument
    );

    /* non-page-aligned stack request rounds up to host page multiple */
    const std::size_t unaligned_req =
        std::max<std::size_t>(Logger::kDefaultWorkerStackSize, Logger::getMinWorkerStackSize())
        + 1U;
    StackProbeAppender probe;
    Logger async_logger(
        "bounded-worker",
        LogLevel::level::VERBOSE,
        Logger::Option {
            .normal_capacity = 4U,
            .critical_capacity = 4U,
            .async = true,
            .worker_stack_size = unaligned_req,
        }
    );
    EXPECT_TRUE(async_logger.isAsync());
    EXPECT_GE(async_logger.getWorkerStackSize(), unaligned_req);

    async_logger.setAppender(&probe);
    for (int i = 0; i < 6; ++i)
        LOG_PRINTF_INFO(async_logger, "drop", "i=%d", i);
    LOG_ERROR(async_logger, "crit", "fault");

    async_logger.start();
    async_logger.flush();
    async_logger.stop();

    const Logger::Stats stats = async_logger.getStats();
    EXPECT_EQ(stats.normal_dropped, 2U);
    EXPECT_EQ(stats.critical_dropped, 0U);
    EXPECT_EQ(stats.total_dropped, 2U);
    EXPECT_EQ(stats.normal_completed, 4U);
    EXPECT_EQ(stats.critical_completed, 1U);
#if defined(__linux__)
    EXPECT_GE(probe.observedStack(), async_logger.getWorkerStackSize());
    EXPECT_LT(probe.observedStack(), 2U * 1024U * 1024U);
#endif
}

TEST(LoggerAsync, ArbitrationStackDefaultsLifecycleAndCriticalOverflow)
{
    /* roundUpToMultiple unit <= 1, pow2, non-pow2, and overflow edges */
    EXPECT_EQ(details::logger_detail::roundUpToMultiple(100U, 0U), 100U);
    EXPECT_EQ(details::logger_detail::roundUpToMultiple(100U, 1U), 100U);
    EXPECT_EQ(details::logger_detail::roundUpToMultiple(4096U, 4096U), 4096U);
    EXPECT_EQ(details::logger_detail::roundUpToMultiple(4097U, 4096U), 8192U);
    EXPECT_EQ(details::logger_detail::roundUpToMultiple(30U, 10U), 30U);
    EXPECT_EQ(details::logger_detail::roundUpToMultiple(31U, 10U), 40U);
    EXPECT_EQ(
        details::logger_detail::roundUpToMultiple(std::numeric_limits<std::size_t>::max(), 10U),
        0U
    );

    /* async logger with OS-default stack (worker_stack_size == 0), idempotent start/stop, post-stop reject */
    {
        CaptureAppender cap;
        Logger logger(
            "os-stack",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 8U, .critical_capacity = 8U, .async = true, .worker_stack_size = 0U }
        );
        EXPECT_EQ(logger.getWorkerStackSize(), 0U);
        logger.setAppender(&cap);
        logger.start();
        logger.start();
        EXPECT_TRUE(logger.log(LogLevel::level::INFO, "life", "running"));
        logger.flush();
        logger.stop();
        logger.stop();
        EXPECT_FALSE(logger.log(LogLevel::level::INFO, "life", "after-stop"));
        EXPECT_EQ(cap.count(), 1U);
    }

    /* start() invoked inside appender callback must throw */
    {
        BlockingAppender cb_start;
        Logger logger("start-cb", LogLevel::level::DEBUG, Logger::Option { .async = true });
        cb_start.setCallback(&logger, BlockingAppender::CallbackAction::Start);
        cb_start.release();
        logger.setAppender(&cb_start);
        logger.start();
        LOG_INFO(logger, "cb", "callback start");
        logger.flush();
        logger.stop();
        EXPECT_TRUE(cb_start.startThrew());
    }

    /* unstarted async logger drains on flush() and stop(), plus critical ring overflow */
    {
        CaptureAppender cap;
        Logger logger(
            "unstarted",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 4U, .critical_capacity = 2U, .async = true }
        );
        logger.setAppender(&cap);
        LOG_INFO(logger, "u", "pre-flush");
        logger.flush();
        EXPECT_EQ(cap.count(), 1U);

        for (int i = 0; i < 5; ++i)
            LOG_PRINTF_ERROR(logger, "crit", "e=%d", i);
        EXPECT_EQ(logger.getCriticalDroppedCount(), 3U);
        EXPECT_EQ(logger.getDroppedCount(), 3U);
        logger.stop();
        EXPECT_EQ(cap.count(), 3U);
    }

    /* critical-only burst (> 8) exercises critical_budget replenishment fallback */
    {
        CaptureAppender cap;
        Logger logger(
            "crit-burst",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 16U, .critical_capacity = 32U, .async = true }
        );
        logger.setAppender(&cap);
        for (int i = 0; i < 12; ++i)
            LOG_PRINTF_ERROR(logger, "cb", "c=%d", i);
        logger.start();
        logger.flush();
        logger.stop();
        EXPECT_EQ(cap.count(), 12U);
    }

    /* simultaneous critical + normal burst while blocked exercises 8:1 arbitration */
    {
        BlockingAppender blocking;
        Logger logger(
            "arb",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 32U, .critical_capacity = 32U, .async = true }
        );
        logger.setAppender(&blocking);
        logger.start();

        LOG_INFO(logger, "arb", "gate");
        ASSERT_TRUE(blocking.waitUntilEntered());

        for (int i = 0; i < 10; ++i)
            LOG_PRINTF_ERROR(logger, "arb", "c%d", i);
        for (int i = 0; i < 4; ++i)
            LOG_PRINTF_INFO(logger, "arb", "n%d", i);

        blocking.release();
        logger.flush();
        logger.stop();

        const auto lvls = blocking.levels();
        ASSERT_EQ(lvls.size(), 15U);
        EXPECT_EQ(lvls[0], LogLevel::level::INFO);
        for (std::size_t i = 1U; i <= 8U; ++i)
            EXPECT_EQ(lvls[i], LogLevel::level::ERROR);
        EXPECT_EQ(lvls[9], LogLevel::level::INFO);
        EXPECT_EQ(lvls[10], LogLevel::level::ERROR);
        EXPECT_EQ(lvls[11], LogLevel::level::ERROR);
    }

    /* queued batch > 64 exercises multi-batch drainBatch loop exit */
    {
        CaptureAppender cap;
        Logger logger(
            "batch64",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 128U, .critical_capacity = 16U, .async = true }
        );
        logger.setAppender(&cap);
        for (int i = 0; i < 72; ++i)
            LOG_PRINTF_INFO(logger, "b", "m=%d", i);
        logger.start();
        logger.flush();
        logger.stop();
        EXPECT_EQ(cap.count(), 72U);
    }

    /* concurrent double-buffered config updates under active readers */
    {
        Logger logger("cfg-race", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        std::atomic<bool> done { false };
        std::vector<std::thread> readers;
        for (int r = 0; r < 2; ++r)
        {
            readers.emplace_back([&]() {
                char buf[32] {};
                while (!done.load(std::memory_order_acquire))
                {
                    (void)logger.copyHostname(buf, sizeof(buf));
                    (void)logger.getTagLevel("motor");
                }
            });
        }
        for (int i = 0; i < 1000; ++i)
        {
            logger.setHostname((i % 2 == 0) ? "node-a" : "node-b");
            logger.setTagLevel(
                "motor",
                (i % 2 == 0) ? LogLevel::level::WARN : LogLevel::level::INFO
            );
        }
        done.store(true, std::memory_order_release);
        for (auto& th: readers)
            th.join();
    }
}

class LoopbackTCPServer final {
public:
    explicit LoopbackTCPServer(std::uint16_t bind_port = 0U)
    {
        listen_fd_ = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, IPPROTO_TCP);
        if (listen_fd_ < 0)
            throw std::system_error(errno, std::generic_category(), "socket");

        const auto fail = [this](const char* what) {
            const int err = errno;
            closeAll();
            throw std::system_error(err, std::generic_category(), what);
        };

        const int one = 1;
        (void)::setsockopt(listen_fd_, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

        sockaddr_in addr {};
        addr.sin_family = AF_INET;
        addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
        addr.sin_port = htons(bind_port);

        if (::bind(listen_fd_, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0)
            fail("bind");
        if (::listen(listen_fd_, 8) != 0)
            fail("listen");

        sockaddr_in bound {};
        socklen_t len = sizeof(bound);
        if (::getsockname(listen_fd_, reinterpret_cast<sockaddr*>(&bound), &len) != 0)
            fail("getsockname");
        port_ = ntohs(bound.sin_port);
    }

    ~LoopbackTCPServer()
    {
        closeAll();
    }

    LoopbackTCPServer(const LoopbackTCPServer&) = delete;
    LoopbackTCPServer& operator=(const LoopbackTCPServer&) = delete;

    std::uint16_t port() const noexcept
    {
        return port_;
    }

    bool acceptClient(int timeout_ms = 2000) noexcept
    {
        if (listen_fd_ < 0)
            return false;
        pollfd pfd {};
        pfd.fd = listen_fd_;
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1U, timeout_ms);
        if (rc <= 0)
            return false;
        closeClient();
        client_fd_ = ::accept(listen_fd_, nullptr, nullptr);
        return client_fd_ >= 0;
    }

    std::vector<std::string> readLines(std::size_t expected, int timeout_ms = 2000)
    {
        std::vector<std::string> lines;
        const auto deadline =
            std::chrono::steady_clock::now() + std::chrono::milliseconds(timeout_ms);
        while (lines.size() < expected && client_fd_ >= 0)
        {
            const auto now = std::chrono::steady_clock::now();
            if (now >= deadline)
                break;
            const int rem_ms = static_cast<int>(
                std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count()
            );
            pollfd pfd {};
            pfd.fd = client_fd_;
            pfd.events = POLLIN;
            const int prc = ::poll(&pfd, 1U, rem_ms > 0 ? rem_ms : 1);
            if (prc <= 0)
                continue;
            char buf[4096] {};
            const ssize_t n = ::recv(client_fd_, buf, sizeof(buf), 0);
            if (n <= 0)
                break;
            pending_.append(buf, static_cast<std::size_t>(n));
            std::size_t pos = 0U;
            while ((pos = pending_.find('\n')) != std::string::npos)
            {
                lines.push_back(pending_.substr(0U, pos));
                pending_.erase(0U, pos + 1U);
            }
        }
        return lines;
    }

    void setSmallRecvBuffer(int bytes) noexcept
    {
        if (listen_fd_ >= 0)
            (void)::setsockopt(listen_fd_, SOL_SOCKET, SO_RCVBUF, &bytes, sizeof(bytes));
        if (client_fd_ >= 0)
            (void)::setsockopt(client_fd_, SOL_SOCKET, SO_RCVBUF, &bytes, sizeof(bytes));
    }

    void resetClient() noexcept
    {
        if (client_fd_ >= 0)
        {
            struct linger lg { 1, 0 };
            (void)::setsockopt(client_fd_, SOL_SOCKET, SO_LINGER, &lg, sizeof(lg));
            (void)::close(client_fd_);
            client_fd_ = -1;
        }
        pending_.clear();
    }

    void closeClient() noexcept
    {
        if (client_fd_ >= 0)
        {
            (void)::close(client_fd_);
            client_fd_ = -1;
        }
        pending_.clear();
    }

    void closeAll() noexcept
    {
        closeClient();
        if (listen_fd_ >= 0)
        {
            (void)::close(listen_fd_);
            listen_fd_ = -1;
        }
    }

private:
    int listen_fd_ { -1 };
    int client_fd_ { -1 };
    std::uint16_t port_ { 0U };
    std::string pending_;
};

TEST(TCPAppender, ValidationAndAccessors)
{
    EXPECT_THROW((void)TCPAppender("", 9000U), std::invalid_argument);
    EXPECT_THROW(
        (void)TCPAppender(std::string(TCPAppender::kHostCapacity + 1U, 'a'), 9000U),
        std::invalid_argument
    );
    EXPECT_THROW((void)TCPAppender("127.0.0.1", 0U), std::invalid_argument);
    EXPECT_THROW(
        (void)TCPAppender(
            "127.0.0.1",
            9000U,
            TCPAppender::Option { .format = static_cast<TCPLogFormat>(99U) }
        ),
        std::invalid_argument
    );
    EXPECT_THROW((void)TCPAppender("nonexistent.invalid.localdomain", 9000U), std::invalid_argument);

    LoopbackTCPServer server;
    TCPAppender app("localhost", server.port());
    EXPECT_EQ(app.getHost(), "localhost");
    EXPECT_EQ(app.getPort(), server.port());
    EXPECT_EQ(app.getFormat(), TCPLogFormat::JSONLine);
    EXPECT_TRUE(server.acceptClient());
    EXPECT_TRUE(app.isConnected());
    EXPECT_EQ(app.getReconnectCount(), 0U);
    EXPECT_EQ(app.getWriteErrors(), 0U);
    EXPECT_EQ(app.getDroppedCount(), 0U);
}

TEST(TCPAppender, JSONLineEscapingAndPlainTextOverLoopback)
{
    {
        LoopbackTCPServer server;
        TCPAppender app("127.0.0.1", server.port());
        ASSERT_TRUE(server.acceptClient());
        EXPECT_TRUE(app.isConnected());
        app.setThresholdLevel(LogLevel::level::INFO);

        Logger logger("tcp-json", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setHostname("robot-tcp");
        logger.setAppender(&app);

        LOG_DEBUG(logger, "net", "filtered by appender threshold");
        LOG_INFO(logger, "net", "quote=\" slash=\\ nl=\n cr=\r tab=\t ctrl=\x01\b\f utf8=机器人");
        logger.flush();

        const auto lines = server.readLines(1U);
        ASSERT_EQ(lines.size(), 1U);
        const std::string& json = lines[0];
        EXPECT_NE(json.find("\"kind\":\"log\""), std::string::npos);
        EXPECT_NE(json.find("\"hostname\":\"robot-tcp\""), std::string::npos);
        EXPECT_NE(json.find("\"timestamp\":"), std::string::npos);
        EXPECT_NE(json.find("\"level\":\"INFO\""), std::string::npos);
        EXPECT_NE(json.find("\"tid\":"), std::string::npos);
        EXPECT_NE(json.find("\"tag\":\"net\""), std::string::npos);
        EXPECT_NE(json.find("\"file_name\":\""), std::string::npos);
        EXPECT_NE(json.find("\"function_name\":\""), std::string::npos);
        EXPECT_NE(json.find("\"line\":"), std::string::npos);
        EXPECT_NE(json.find("\"seq\":"), std::string::npos);
        EXPECT_NE(
            json.find(
                "\"msg\":\"quote=\\\" slash=\\\\ nl=\\n cr=\\r tab=\\t ctrl=\\u0001\\b\\f "
                "utf8=机器人\""
            ),
            std::string::npos
        );
        EXPECT_EQ(json.front(), '{');
        EXPECT_EQ(json.back(), '}');
        EXPECT_EQ(app.getWriteErrors(), 0U);
        EXPECT_EQ(app.getDroppedCount(), 0U);
    }

    {
        LoopbackTCPServer server;
        TCPAppender app(
            "127.0.0.1",
            server.port(),
            TCPAppender::Option { .format = TCPLogFormat::PlainText }
        );
        ASSERT_TRUE(server.acceptClient());
        EXPECT_EQ(app.getFormat(), TCPLogFormat::PlainText);

        Logger logger("tcp-plain", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setHostname("node-plain");
        logger.setAppender(&app);

        LOG_WARN(logger, "bus", "plain line check");
        logger.flush();

        const auto lines = server.readLines(1U);
        ASSERT_EQ(lines.size(), 1U);
        EXPECT_NE(lines[0].find("W/bus"), std::string::npos);
        EXPECT_NE(lines[0].find("node-plain"), std::string::npos);
        EXPECT_NE(lines[0].find("plain line check"), std::string::npos);
        EXPECT_EQ(app.getWriteErrors(), 0U);
        EXPECT_EQ(app.getDroppedCount(), 0U);
    }
}

TEST(TCPAppender, OfflineDropDelayedStartAndAutoReconnect)
{
    std::uint16_t port = 0U;
    {
        LoopbackTCPServer probe;
        port = probe.port();
    }

    {
        TCPAppender app(
            "127.0.0.1",
            port,
            TCPAppender::Option {
                .connect_timeout_ms = 50U,
                .send_timeout_ms = 20U,
                .reconnect_interval_ms = 50U,
                .auto_reconnect = false,
            }
        );
        EXPECT_FALSE(app.isConnected());
        Logger logger("tcp-norec", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&app);
        LOG_INFO(logger, "net", "drop-1");
        LOG_INFO(logger, "net", "drop-2");
        EXPECT_EQ(app.getDroppedCount(), 2U);
        EXPECT_EQ(app.getReconnectCount(), 0U);
    }

    {
        TCPAppender app(
            "127.0.0.1",
            port,
            TCPAppender::Option {
                .connect_timeout_ms = 100U,
                .send_timeout_ms = 50U,
                .reconnect_interval_ms = 60U,
                .auto_reconnect = true,
            }
        );
        EXPECT_FALSE(app.isConnected());

        Logger logger("tcp-rec", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&app);

        LOG_INFO(logger, "net", "offline-drop");
        EXPECT_EQ(app.getDroppedCount(), 1U);
        EXPECT_FALSE(app.isConnected());

        {
            LoopbackTCPServer server1(port);
            std::this_thread::sleep_for(std::chrono::milliseconds(80));
            LOG_INFO(logger, "net", "first-live-msg");
            ASSERT_TRUE(server1.acceptClient());
            EXPECT_TRUE(app.isConnected());
            EXPECT_EQ(app.getReconnectCount(), 1U);

            const auto lines1 = server1.readLines(1U);
            ASSERT_EQ(lines1.size(), 1U);
            EXPECT_NE(lines1[0].find("first-live-msg"), std::string::npos);

            server1.closeAll();
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(30));
        LOG_INFO(logger, "net", "during-outage");
        EXPECT_FALSE(app.isConnected());
        EXPECT_GE(app.getWriteErrors(), 1U);
        EXPECT_GE(app.getDroppedCount(), 2U);

        LoopbackTCPServer server2(port);
        std::this_thread::sleep_for(std::chrono::milliseconds(80));
        LOG_INFO(logger, "net", "after-restart");
        ASSERT_TRUE(server2.acceptClient());
        EXPECT_TRUE(app.isConnected());
        EXPECT_EQ(app.getReconnectCount(), 2U);

        const auto lines2 = server2.readLines(1U);
        ASSERT_EQ(lines2.size(), 1U);
        EXPECT_NE(lines2[0].find("after-restart"), std::string::npos);
    }
}

TEST(TCPAppender, AsyncLoggerConcurrentStressOverLoopback)
{
    LoopbackTCPServer server;
    TCPAppender app("127.0.0.1", server.port());
    ASSERT_TRUE(server.acceptClient());
    EXPECT_TRUE(app.isConnected());

    constexpr std::size_t kThreads = 4U;
    constexpr std::size_t kPerThread = 100U;
    constexpr std::size_t kTotal = kThreads * kPerThread;

    std::vector<std::string> received;
    std::thread reader([&]() { received = server.readLines(kTotal, 5000); });

    Logger logger(
        "tcp-async",
        LogLevel::level::VERBOSE,
        Logger::Option { .normal_capacity = 512U, .critical_capacity = 64U, .async = true }
    );
    logger.setAppender(&app);
    logger.start();

    std::vector<std::thread> producers;
    for (std::size_t t = 0U; t < kThreads; ++t)
    {
        producers.emplace_back([&, t]() {
            for (std::size_t i = 0U; i < kPerThread; ++i)
            {
                while (!logger.logPrintf(
                    LogLevel::level::INFO,
                    "stress",
                    std::source_location::current(),
                    "t=%zu i=%zu",
                    t,
                    i
                ))
                {
                    std::this_thread::yield();
                }
            }
        });
    }
    for (auto& th: producers)
        th.join();

    logger.flush();
    logger.stop();
    reader.join();

    ASSERT_EQ(received.size(), kTotal);
    for (const auto& line: received)
    {
        EXPECT_EQ(line.front(), '{');
        EXPECT_EQ(line.back(), '}');
        EXPECT_NE(line.find("\"tag\":\"stress\""), std::string::npos);
    }
    EXPECT_EQ(app.getWriteErrors(), 0U);
    EXPECT_EQ(app.getDroppedCount(), 0U);
}

TEST(TCPAppender, NegativeTimestampPeerResetAndSendTimeoutDrop)
{
    {
        std::array<char, 64> buf {};
        mar::utils::details::logger_detail::line_builder_t b { buf.data(), buf.size(), 0U };
        b.appendInt(-12345LL);
        EXPECT_EQ(std::string_view(buf.data(), b.size), "-12345");

        b.size = 0U;
        b.appendInt(std::numeric_limits<std::int64_t>::min());
        EXPECT_EQ(std::string_view(buf.data(), b.size), "-9223372036854775808");

        EXPECT_EQ(mar::utils::details::logger_detail::remainingTimeoutMs(0ULL), 0);
    }

    {
        LoopbackTCPServer server;
        TCPAppender app(
            "127.0.0.1",
            server.port(),
            TCPAppender::Option {
                .connect_timeout_ms = 100U,
                .send_timeout_ms = 50U,
                .reconnect_interval_ms = 5000U,
                .auto_reconnect = false,
            }
        );
        ASSERT_TRUE(server.acceptClient());
        EXPECT_TRUE(app.isConnected());

        server.resetClient();
        std::this_thread::sleep_for(std::chrono::milliseconds(20));

        Logger logger("tcp-rst", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&app);
        LOG_INFO(logger, "net", "after-rst");
        EXPECT_FALSE(app.isConnected());
        EXPECT_GE(app.getWriteErrors(), 1U);
        EXPECT_GE(app.getDroppedCount(), 1U);
    }

    {
        LoopbackTCPServer server;
        server.setSmallRecvBuffer(4096);
        TCPAppender app(
            "127.0.0.1",
            server.port(),
            TCPAppender::Option {
                .connect_timeout_ms = 100U,
                .send_timeout_ms = 15U,
                .reconnect_interval_ms = 5000U,
                .auto_reconnect = false,
            }
        );
        ASSERT_TRUE(server.acceptClient());
        server.setSmallRecvBuffer(4096);
        EXPECT_TRUE(app.isConnected());

        Logger logger("tcp-stall", LogLevel::level::VERBOSE, Logger::Option { .async = false });
        logger.setAppender(&app);
        const std::string payload(220U, 'X');
        for (int i = 0; i < 40000 && app.isConnected(); ++i)
        {
            logger.log(LogLevel::level::INFO, "stall", payload);
        }
        EXPECT_FALSE(app.isConnected());
        EXPECT_GE(app.getWriteErrors(), 1U);
        EXPECT_GE(app.getDroppedCount(), 1U);
    }
}

TEST(LoggerAsync, ConcurrentSubmitRaceWithStopAndFlush)
{
    for (int round = 0; round < 6; ++round)
    {
        CaptureAppender cap;
        Logger logger(
            "race-stop",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 64U, .critical_capacity = 16U, .async = true }
        );
        logger.setAppender(&cap);
        logger.start();

        constexpr int kProducerCount = 4;
        std::atomic<int> ready { 0 };
        std::atomic<bool> go { false };
        std::atomic<bool> stop_producers { false };
        std::atomic<std::uint64_t> accepted { 0U };
        std::vector<std::thread> producers;
        for (int t = 0; t < kProducerCount; ++t)
        {
            producers.emplace_back([&]() {
                ready.fetch_add(1, std::memory_order_release);
                while (!go.load(std::memory_order_acquire))
                    std::this_thread::yield();
                while (!stop_producers.load(std::memory_order_relaxed))
                {
                    if (logger.log(LogLevel::level::INFO, "race", "concurrent submission"))
                        accepted.fetch_add(1U, std::memory_order_relaxed);
                }
            });
        }
        std::thread flusher([&]() {
            ready.fetch_add(1, std::memory_order_release);
            while (!go.load(std::memory_order_acquire))
                std::this_thread::yield();
            for (int i = 0; i < 20; ++i)
                logger.flush();
        });

        while (ready.load(std::memory_order_acquire) < kProducerCount + 1)
            std::this_thread::yield();
        go.store(true, std::memory_order_release);

        while (accepted.load(std::memory_order_relaxed) == 0U)
            std::this_thread::yield();
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        logger.stop();
        stop_producers.store(true, std::memory_order_release);

        flusher.join();
        for (auto& th: producers)
            th.join();
        const std::uint64_t total_accepted = accepted.load(std::memory_order_acquire);
        EXPECT_GT(total_accepted, 0U);
        EXPECT_EQ(cap.count(), total_accepted);
    }

    {
        Logger logger(
            "appender-remove-race",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 128U, .critical_capacity = 16U, .async = true }
        );
        logger.start();

        std::atomic<bool> stop_flag { false };
        std::thread producer([&]() {
            while (!stop_flag.load(std::memory_order_acquire))
            {
                (void)logger.log(LogLevel::level::INFO, "rem", "payload");
            }
        });

        for (int iter = 0; iter < 50; ++iter)
        {
            auto ephemeral = std::make_unique<CaptureAppender>();
            logger.setAppender(ephemeral.get());
            std::this_thread::sleep_for(std::chrono::microseconds(200));
            logger.removeAppender(ephemeral.get());
            ephemeral.reset();
        }

        stop_flag.store(true, std::memory_order_release);
        producer.join();
        logger.stop();
    }

    {
        CaptureAppender parent_cap;
        Logger forked_logger(
            "fork-safe",
            LogLevel::level::VERBOSE,
            Logger::Option { .normal_capacity = 32U, .critical_capacity = 8U, .async = true }
        );
        forked_logger.setAppender(&parent_cap);
        forked_logger.start();
        ASSERT_TRUE(forked_logger.log(LogLevel::level::INFO, "parent", "before fork"));
        forked_logger.flush();

        const pid_t parent_pid = ::getpid();
        const pid_t child = ::fork();
        ASSERT_GE(child, 0);
        if (child == 0)
        {
            bool start_rejected = false;
            try
            {
                forked_logger.start();
            } catch (const std::runtime_error&)
            {
                start_rejected = true;
            }
            forked_logger.flush();
            forked_logger.stop();
            LogEvent child_ev;
            child_ev.captureRuntimeContext();
            const bool pid_ok = start_rejected
                && child_ev.getPID() == static_cast<std::uint32_t>(::getpid())
                && child_ev.getPID() != static_cast<std::uint32_t>(parent_pid);
            ::_exit(pid_ok ? 0 : 1);
        }

        int status = 0;
        ASSERT_EQ(::waitpid(child, &status, 0), child);
        ASSERT_TRUE(WIFEXITED(status));
        EXPECT_EQ(WEXITSTATUS(status), 0);
        forked_logger.stop();
        forked_logger.removeAppender(&parent_cap);
    }
}

} // namespace
