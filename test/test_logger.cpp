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
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <filesystem>
#include <limits>
#include <mutex>
#include <set>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <pthread.h>
#include <unistd.h>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/logger.hpp"
#include "utils.hpp"

namespace {

using namespace miniawarch::utils;
using miniawarch::test::Latency;
using miniawarch::test::readFileText;
using miniawarch::test::ScopedTempDir;
using miniawarch::test::StdoutRedirector;
using miniawarch::test::TicToc;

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
    enum class CallbackAction { None, Flush, Stop };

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

    bool stopThrew() const noexcept
    {
        return stop_threw_.load(std::memory_order_acquire);
    }

private:
    Logger* target_logger_ { nullptr };
    CallbackAction action_ { CallbackAction::None };
    mutable std::mutex mtx_;
    std::condition_variable entered_cv_;
    std::condition_variable release_cv_;
    std::vector<std::string> messages_;
    bool entered_ { false };
    bool released_ { false };
    std::atomic<bool> stop_threw_ { false };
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
    EXPECT_EQ(LogLevel::fromString("NOTICE"), LogLevel::level::NOTICE);
    EXPECT_EQ(LogLevel::fromString("FATAL"), LogLevel::level::FATAL);
    EXPECT_EQ(LogLevel::fromString("OFF"), LogLevel::level::OFF);
    EXPECT_EQ(LogLevel::fromString("BOGUS"), LogLevel::level::UNKNOWN);

    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::VERBOSE), 'V');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::DEBUG), 'D');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::INFO), 'I');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::NOTICE), 'N');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::WARN), 'W');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::ERROR), 'E');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::FATAL), 'F');
    EXPECT_EQ(LogLevel::toShortChar(LogLevel::level::UNKNOWN), '?');

    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::INFO).empty());
    EXPECT_FALSE(LogLevel::toAnsiColor(LogLevel::level::ERROR).empty());
    EXPECT_TRUE(LogLevel::toAnsiColor(LogLevel::level::UNKNOWN).empty());
}

TEST(LoggerEvent, ZeroHeapMetadataAndFormatting)
{
    static_assert(std::is_default_constructible_v<LogEvent>);
    static_assert(std::is_nothrow_copy_assignable_v<LogEvent>);
    static_assert(std::is_nothrow_move_assignable_v<LogEvent>);

    LogEvent ev;
    ev.captureRuntimeContext();
    ev.setLogLevel(LogLevel::level::INFO);
    ev.setTag("imu");
    ev.setHostname("galaxy-pi-01");
    ev.setSourceLocation(std::source_location::current());

    EXPECT_GT(ev.getMonotonicUs(), 0U);
    EXPECT_GT(ev.getRealtimeUs(), 0);
    EXPECT_GT(ev.getPid(), 0U);
    EXPECT_GT(ev.getTid(), 0U);
    EXPECT_EQ(ev.getTag(), "imu");
    EXPECT_EQ(ev.getHostname(), "galaxy-pi-01");
    EXPECT_FALSE(ev.getFile().empty());
    EXPECT_GT(ev.getLine(), 0U);

    const std::string long_msg(LogEvent::kMsgCapacity + 40U, 'A');
    ev.setMsg(long_msg);
    EXPECT_TRUE(ev.isTruncated());
    EXPECT_EQ(ev.getMsg().size(), LogEvent::kMsgCapacity);

#if defined(__cpp_lib_format) && __cpp_lib_format >= 201907L
    ev.formatMsg("gyro=({:.2f},{:.2f})", 1.25, -0.5);
    EXPECT_FALSE(ev.isTruncated());
    EXPECT_EQ(ev.getMsg(), "gyro=(1.25,-0.50)");
#endif
}

TEST(LoggerMacros, DispatchAcrossReferencePointerAndNull)
{
    CaptureAppender cap;
    Logger logger("macro-test", LogLevel::level::VERBOSE, Logger::Options { .async = false });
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

        Logger logger(
            "console-test",
            LogLevel::level::VERBOSE,
            Logger::Options { .async = false }
        );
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
    Logger err_logger("console-err", LogLevel::level::VERBOSE, Logger::Options { .async = false });
    err_logger.setAppender(&broken_console);
    LOG_ERROR(err_logger, "serial", "write failure expected");
    EXPECT_EQ(broken_console.getWriteErrors(), 1U);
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

        Logger logger("file-test", LogLevel::level::VERBOSE, Logger::Options { .async = false });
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

TEST(LoggerFilter, ThresholdsTagsKeywordsHexdumpAndAssert)
{
    CaptureAppender cap;
    Logger logger("filter-test", LogLevel::level::DEBUG, Logger::Options { .async = false });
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

TEST(LoggerHostname, DefaultOverrideAndEventPreservation)
{
    CaptureAppender cap;
    Logger logger("host-test", LogLevel::level::INFO, Logger::Options { .async = false });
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
    Logger::Options opts {};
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
    Logger::Options opts {};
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
    Logger::Options opts {};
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
    Logger::Options opts {};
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
    Logger::Options opts {};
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

TEST(LoggerOptions, SyncSkipsAsyncQueuesBoundedStackAndDiagnostics)
{
    /* compact inline object footprint suitable for bounded-stack threads and Node embedding */
    static_assert(sizeof(Logger) <= 512U);

    /* zero queue capacities succeed in sync mode because MpmcQueue rings are never allocated */
    CaptureAppender cap;
    Logger sync_logger(
        "sync-lean",
        LogLevel::level::INFO,
        Logger::Options { .normal_capacity = 0U, .critical_capacity = 0U, .async = false }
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
            Logger::Options {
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
            Logger::Options {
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
        Logger::Options {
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

} // namespace
