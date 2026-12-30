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
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <pthread.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/time.hpp"

namespace {

using mar::osal::Duration;
using mar::osal::Event;
using mar::osal::EventMask;
using mar::osal::EventMode;
using mar::osal::EventTransferHeader;
using mar::osal::hasAny;
using mar::osal::MonotonicTimePoint;
using mar::osal::PeriodicTimer;
using mar::osal::sleepFor;
using mar::osal::WaitResult;
using mar::osal::WaitSet;
using mar::osal::WaitStatus;

template<typename T>
concept CanAdoptFdWithoutModeCpt = requires(T fd) { Event::adoptFD(fd); };

static_assert(!CanAdoptFdWithoutModeCpt<int>);
static_assert(!std::is_constructible_v<bool, const Event&>);
static_assert(sizeof(EventTransferHeader) == 8U);
static_assert(!std::is_copy_constructible_v<WaitSet<8>>);
static_assert(!std::is_copy_assignable_v<WaitSet<8>>);
static_assert(std::is_nothrow_move_constructible_v<WaitSet<8>>);
static_assert(std::is_nothrow_move_assignable_v<WaitSet<8>>);
static_assert(WaitSet<>::getCapacity() == 32U);
static_assert(hasAny(EventMask::Readable | EventMask::Priority, EventMask::Priority));
static_assert(!hasAny(EventMask::Readable, EventMask::Writable));
static_assert(std::atomic<Event*>::is_always_lock_free);

std::atomic<int> g_usr1_hits { 0 };
std::atomic<Event*> g_signal_notify_event { nullptr };

void usr1Handler(int) noexcept
{
    g_usr1_hits.fetch_add(1, std::memory_order_relaxed);
}

void usr2NotifyHandler(int) noexcept
{
    Event* ev = g_signal_notify_event.load(std::memory_order_relaxed);
    if (ev != nullptr)
    {
        (void)ev->notify();
    }
}

class ScopedSigAction {
public:
    ScopedSigAction(int signum, void (*handler)(int)) noexcept: signum_(signum)
    {
        struct sigaction sa {};
        sa.sa_handler = handler;
        sigemptyset(&sa.sa_mask);
        installed_ = ::sigaction(signum_, &sa, &prev_) == 0;
    }

    ~ScopedSigAction()
    {
        if (installed_)
        {
            (void)::sigaction(signum_, &prev_, nullptr);
        }
    }

    ScopedSigAction(const ScopedSigAction&) = delete;
    ScopedSigAction& operator=(const ScopedSigAction&) = delete;

    [[nodiscard]] bool installed() const noexcept
    {
        return installed_;
    }

private:
    int signum_ { 0 };
    struct sigaction prev_ {};
    bool installed_ { false };
};

class ScopedSignalStorm {
public:
    ScopedSignalStorm(pthread_t target, int signum, Duration interval):
        thread_([this, target, signum, interval]() {
            while (!stop_.load(std::memory_order_relaxed))
            {
                (void)::pthread_kill(target, signum);
                sleepFor(interval);
            }
        })
    {}

    ~ScopedSignalStorm()
    {
        stop();
    }

    void stop() noexcept
    {
        stop_.store(true, std::memory_order_relaxed);
        if (thread_.joinable())
        {
            thread_.join();
        }
    }

private:
    std::atomic<bool> stop_ { false };
    std::thread thread_;
};

bool sendRawTransferFrame(
    int sock_fd,
    const void* payload,
    std::size_t payload_len,
    const int* fds,
    std::size_t fd_count
) noexcept
{
    struct iovec iov { const_cast<void*>(payload), payload_len };
    alignas(struct cmsghdr) char control[CMSG_SPACE(sizeof(int) * 4U)] {};
    struct msghdr msg {};
    msg.msg_iov = &iov;
    msg.msg_iovlen = 1U;

    if (fd_count > 0U)
    {
        if (fd_count > 4U)
        {
            return false;
        }
        const std::size_t bytes = sizeof(int) * fd_count;
        msg.msg_control = control;
        msg.msg_controllen = CMSG_SPACE(bytes);
        struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(bytes);
        std::memcpy(CMSG_DATA(cmsg), fds, bytes);
    }

    return ::sendmsg(sock_fd, &msg, MSG_NOSIGNAL) == static_cast<ssize_t>(payload_len);
}

int probeLowestAvailableFd(int ref_fd) noexcept
{
    const int fd = ::fcntl(ref_fd, F_DUPFD_CLOEXEC, 0);
    if (fd >= 0)
    {
        (void)::close(fd);
    }
    return fd;
}

TEST(EventTest, ConstructionFlagsAdoptAndMoveSemantics)
{
    Event ev(EventMode::Nonblock, 3U);
    ASSERT_TRUE(ev.valid());
    EXPECT_EQ(ev.getMode(), EventMode::Nonblock);
    EXPECT_GE(ev.getFD(), 0);

    const int fl = ::fcntl(ev.getFD(), F_GETFL);
    const int fd_flags = ::fcntl(ev.getFD(), F_GETFD);
    ASSERT_NE(fl, -1);
    ASSERT_NE(fd_flags, -1);
    EXPECT_NE(fl & O_NONBLOCK, 0);
    EXPECT_NE(fd_flags & FD_CLOEXEC, 0);

    const auto invalid_mode = static_cast<EventMode>(99);
    EXPECT_THROW((void)Event(invalid_mode), std::invalid_argument);
    EXPECT_THROW((void)Event::adoptFD(-1, EventMode::Nonblock), std::invalid_argument);
    EXPECT_THROW((void)Event::adoptFD(ev.getFD(), invalid_mode), std::invalid_argument);

    const int raw_blocking_efd = ::eventfd(2U, 0);
    ASSERT_GE(raw_blocking_efd, 0);
    Event adopted = Event::adoptFD(raw_blocking_efd, EventMode::Nonblock);
    EXPECT_NE(::fcntl(adopted.getFD(), F_GETFL) & O_NONBLOCK, 0);
    EXPECT_NE(::fcntl(adopted.getFD(), F_GETFD) & FD_CLOEXEC, 0);
    EXPECT_EQ(adopted.tryWait(), std::optional<std::uint64_t>(2ULL));

    Event sem_src(EventMode::Semaphore, 3U);
    Event sem_dup = sem_src.duplicate();
    EXPECT_EQ(sem_dup.getMode(), EventMode::Semaphore);
    EXPECT_NE(sem_dup.getFD(), sem_src.getFD());
    EXPECT_NE(::fcntl(sem_dup.getFD(), F_GETFL) & O_NONBLOCK, 0);
    EXPECT_NE(::fcntl(sem_dup.getFD(), F_GETFD) & FD_CLOEXEC, 0);
    EXPECT_EQ(sem_dup.reset(), 3ULL);
    EXPECT_EQ(sem_src.reset(), 0ULL);

    Event nb_src(EventMode::Nonblock, 3U);
    Event nb_dup = nb_src.duplicate();
    EXPECT_EQ(nb_dup.getMode(), EventMode::Nonblock);
    EXPECT_EQ(nb_dup.wait(), 3ULL);
    EXPECT_EQ(nb_src.reset(), 0ULL);

    const int raw_fd = ev.getFD();
    Event moved_ctor(std::move(ev));
    EXPECT_FALSE(ev.valid());
    EXPECT_EQ(ev.getFD(), -1);
    EXPECT_FALSE(ev.notify());
    EXPECT_FALSE(ev.tryWait().has_value());
    EXPECT_EQ(ev.wait(), 0ULL);
    EXPECT_FALSE(ev.waitFor(Duration::fromMilliseconds(1)).has_value());
    EXPECT_FALSE(ev.waitUntil(MonotonicTimePoint::now()).has_value());
    EXPECT_EQ(ev.reset(), 0ULL);
    EXPECT_THROW((void)ev.duplicate(), std::invalid_argument);

    EXPECT_TRUE(moved_ctor.valid());
    EXPECT_EQ(moved_ctor.getFD(), raw_fd);

    Event moved_assign(EventMode::Semaphore);
    moved_assign = std::move(moved_ctor);
    EXPECT_FALSE(moved_ctor.valid());
    EXPECT_EQ(moved_assign.getFD(), raw_fd);
    EXPECT_EQ(moved_assign.getMode(), EventMode::Nonblock);
    EXPECT_EQ(moved_assign.tryWait(), std::optional<std::uint64_t>(3ULL));
    EXPECT_FALSE(moved_assign.tryWait().has_value());

    Event closed_source;
    const int closed_fd = closed_source.getFD();
    {
        Event sink(std::move(closed_source));
    }
    EXPECT_THROW((void)Event::adoptFD(closed_fd, EventMode::Nonblock), std::system_error);
}

TEST(EventTest, NonblockCoalescingSaturationErrnoPreservationAndReset)
{
    Event ev(EventMode::Nonblock);
    EXPECT_FALSE(ev.tryWait().has_value());
    EXPECT_FALSE(ev.notify(0ULL));
    EXPECT_FALSE(ev.notify(std::numeric_limits<std::uint64_t>::max()));

    errno = EXDEV;
    EXPECT_TRUE(ev.notify(2ULL));
    EXPECT_EQ(errno, EXDEV);
    EXPECT_TRUE(ev.notify(5ULL));
    EXPECT_EQ(ev.tryWait(), std::optional<std::uint64_t>(7ULL));
    EXPECT_FALSE(ev.tryWait().has_value());

    constexpr std::uint64_t kMaxCounter = std::numeric_limits<std::uint64_t>::max() - 1ULL;
    EXPECT_TRUE(ev.notify(kMaxCounter - 1ULL));
    EXPECT_TRUE(ev.notify(1ULL));
    errno = ENOENT;
    EXPECT_FALSE(ev.notify(1ULL));
    EXPECT_EQ(errno, ENOENT);

    EXPECT_EQ(ev.reset(), kMaxCounter);
    EXPECT_EQ(ev.reset(), 0ULL);
    EXPECT_TRUE(ev.notify(1ULL));
    EXPECT_EQ(ev.wait(), 1ULL);
}

TEST(EventTest, SemaphoreUnitConsumptionAndReset)
{
    Event ev(EventMode::Semaphore, 1U);
    EXPECT_EQ(ev.getMode(), EventMode::Semaphore);
    EXPECT_TRUE(ev.notify(2ULL));

    EXPECT_EQ(ev.tryWait(), std::optional<std::uint64_t>(1ULL));
    EXPECT_EQ(ev.tryWait(), std::optional<std::uint64_t>(1ULL));
    EXPECT_EQ(ev.tryWait(), std::optional<std::uint64_t>(1ULL));
    EXPECT_FALSE(ev.tryWait().has_value());

    EXPECT_TRUE(ev.notify(4ULL));
    EXPECT_EQ(ev.reset(), 4ULL);
    EXPECT_FALSE(ev.tryWait().has_value());
}

TEST(EventTest, BlockingAndTimedWaitsWithPermanentReadErrorExit)
{
    Event ev(EventMode::Nonblock);
    EXPECT_FALSE(ev.waitFor(Duration::zero()).has_value());
    EXPECT_FALSE(ev.waitFor(Duration::fromMilliseconds(-5)).has_value());
    const auto past = MonotonicTimePoint::now() - Duration::fromMilliseconds(1);
    EXPECT_FALSE(ev.waitUntil(past).has_value());

    EXPECT_TRUE(ev.notify(4ULL));
    EXPECT_EQ(ev.waitFor(Duration::zero()), std::optional<std::uint64_t>(4ULL));

    EXPECT_TRUE(ev.notify(9ULL));
    EXPECT_EQ(
        ev.waitUntil(MonotonicTimePoint::now() - Duration::fromMilliseconds(5)),
        std::optional<std::uint64_t>(9ULL)
    );

    const auto start = MonotonicTimePoint::now();
    EXPECT_FALSE(ev.waitFor(Duration::fromMilliseconds(15)).has_value());
    EXPECT_GE(MonotonicTimePoint::now() - start, Duration::fromMilliseconds(12));

    std::thread block_notifier([&ev]() {
        sleepFor(Duration::fromMilliseconds(10));
        EXPECT_TRUE(ev.notify(13ULL));
    });
    EXPECT_EQ(ev.wait(), 13ULL);
    block_notifier.join();

    std::thread timed_notifier([&ev]() {
        sleepFor(Duration::fromMilliseconds(10));
        EXPECT_TRUE(ev.notify(6ULL));
    });
    const auto wake_start = MonotonicTimePoint::now();
    const auto count = ev.waitUntil(wake_start + Duration::fromMilliseconds(500));
    timed_notifier.join();
    ASSERT_TRUE(count.has_value());
    EXPECT_EQ(*count, 6ULL);
    EXPECT_LT(MonotonicTimePoint::now() - wake_start, Duration::fromMilliseconds(300));

    int pipe_fds[2] { -1, -1 };
    ASSERT_EQ(::pipe2(pipe_fds, O_NONBLOCK | O_CLOEXEC), 0);
    (void)::close(pipe_fds[1]);
    Event eof_ev = Event::adoptFD(pipe_fds[0], EventMode::Nonblock);
    EXPECT_EQ(eof_ev.wait(), 0ULL);
}

TEST(EventTest, MultiThreadContentionForSemaphoreAndNonblock)
{
    constexpr int kWorkers = 4;
    constexpr std::uint64_t kTotalPermits = 200ULL;
    Event sem(EventMode::Semaphore);
    std::atomic<std::uint64_t> consumed { 0 };
    std::atomic<bool> stop { false };

    std::vector<std::thread> sem_workers;
    sem_workers.reserve(kWorkers);
    for (int i = 0; i < kWorkers; ++i)
    {
        sem_workers.emplace_back([&]() {
            while (!stop.load(std::memory_order_acquire)
                || consumed.load(std::memory_order_relaxed) < kTotalPermits)
            {
                if (const auto n = sem.waitFor(Duration::fromMilliseconds(5)))
                {
                    EXPECT_EQ(*n, 1ULL);
                    consumed.fetch_add(*n, std::memory_order_relaxed);
                }
            }
        });
    }

    for (std::uint64_t i = 0; i < kTotalPermits; ++i)
    {
        ASSERT_TRUE(sem.notify(1ULL));
    }
    stop.store(true, std::memory_order_release);
    for (auto& t: sem_workers)
    {
        t.join();
    }
    EXPECT_EQ(consumed.load(std::memory_order_relaxed), kTotalPermits);
    EXPECT_FALSE(sem.tryWait().has_value());

    Event nonblock(EventMode::Nonblock);
    std::atomic<std::uint64_t> nb_total { 0 };
    std::atomic<bool> nb_done { false };
    constexpr std::uint64_t kBursts = 150ULL;

    std::vector<std::thread> nb_workers;
    nb_workers.reserve(kWorkers);
    for (int i = 0; i < kWorkers; ++i)
    {
        nb_workers.emplace_back([&]() {
            for (;;)
            {
                const auto got = nonblock.waitFor(Duration::fromMilliseconds(5));
                if (got)
                {
                    nb_total.fetch_add(*got, std::memory_order_relaxed);
                }
                else if (nb_done.load(std::memory_order_acquire)
                    && nb_total.load(std::memory_order_relaxed) >= kBursts)
                {
                    break;
                }
            }
        });
    }

    for (std::uint64_t i = 0; i < kBursts; ++i)
    {
        ASSERT_TRUE(nonblock.notify(1ULL));
        if ((i % 15ULL) == 0ULL)
        {
            sleepFor(Duration::fromMicroseconds(200));
        }
    }
    nb_done.store(true, std::memory_order_release);
    for (auto& t: nb_workers)
    {
        t.join();
    }
    EXPECT_EQ(nb_total.load(std::memory_order_relaxed), kBursts);
    EXPECT_FALSE(nonblock.tryWait().has_value());
}

TEST(EventTest, SignalInterruptionAndAsyncSignalNotify)
{
    ScopedSigAction usr1_guard(SIGUSR1, &usr1Handler);
    ASSERT_TRUE(usr1_guard.installed());

    Event ev(EventMode::Nonblock);
    g_usr1_hits.store(0, std::memory_order_relaxed);

    const pthread_t main_tid = ::pthread_self();
    {
        ScopedSignalStorm storm(main_tid, SIGUSR1, Duration::fromMilliseconds(3));
        const auto start = MonotonicTimePoint::now();
        EXPECT_FALSE(ev.waitUntil(start + Duration::fromMilliseconds(40)).has_value());
        EXPECT_GE(MonotonicTimePoint::now() - start, Duration::fromMilliseconds(35));
    }
    EXPECT_GT(g_usr1_hits.load(std::memory_order_relaxed), 0);

    g_signal_notify_event.store(&ev, std::memory_order_release);
    ScopedSigAction usr2_guard(SIGUSR2, &usr2NotifyHandler);
    ASSERT_TRUE(usr2_guard.installed());

    std::thread wakeup_signaler([main_tid]() {
        sleepFor(Duration::fromMilliseconds(10));
        (void)::pthread_kill(main_tid, SIGUSR2);
    });
    const std::uint64_t woken = ev.wait();
    wakeup_signaler.join();
    g_signal_notify_event.store(nullptr, std::memory_order_release);

    EXPECT_EQ(woken, 1ULL);
}

TEST(EventTest, CrossProcessForkAndScmRightsAdoptFd)
{
    Event fork_ev(EventMode::Nonblock);
    const pid_t pid1 = ::fork();
    ASSERT_GE(pid1, 0);
    if (pid1 == 0)
    {
        _exit(fork_ev.notify(11ULL) ? 0 : 1);
    }
    const auto fork_count = fork_ev.waitFor(Duration::fromSeconds(2));
    int status1 = 0;
    ASSERT_EQ(::waitpid(pid1, &status1, 0), pid1);
    ASSERT_TRUE(WIFEXITED(status1));
    EXPECT_EQ(WEXITSTATUS(status1), 0);
    EXPECT_EQ(fork_count, std::optional<std::uint64_t>(11ULL));

    int socks[2] { -1, -1 };
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, socks), 0);
    Event scm_sem(EventMode::Semaphore, 3U);
    Event scm_nb(EventMode::Nonblock, 5U);
    const pid_t pid2 = ::fork();
    ASSERT_GE(pid2, 0);
    if (pid2 == 0)
    {
        (void)::close(socks[0]);
        int code = 0;
        try
        {
            Event adopted_sem = Event::receiveFrom(socks[1]);
            if (adopted_sem.getMode() != EventMode::Semaphore || adopted_sem.reset() != 3ULL
                || !adopted_sem.notify(2ULL))
            {
                code = 2;
            }
            if (code == 0)
            {
                Event adopted_nb = Event::receiveFrom(socks[1], EventMode::Nonblock);
                if (adopted_nb.getMode() != EventMode::Nonblock || adopted_nb.wait() != 5ULL
                    || !adopted_nb.notify(4ULL))
                {
                    code = 3;
                }
            }
        }
        catch (...)
        {
            code = 4;
        }
        (void)::close(socks[1]);
        _exit(code);
    }

    (void)::close(socks[1]);
    ASSERT_NO_THROW(scm_sem.sendTo(socks[0]));
    ASSERT_NO_THROW(scm_nb.sendTo(socks[0]));
    (void)::close(socks[0]);

    int status2 = 0;
    ASSERT_EQ(::waitpid(pid2, &status2, 0), pid2);
    ASSERT_TRUE(WIFEXITED(status2));
    EXPECT_EQ(WEXITSTATUS(status2), 0);

    EXPECT_EQ(scm_sem.waitFor(Duration::fromSeconds(2)), std::optional<std::uint64_t>(1ULL));
    EXPECT_EQ(scm_sem.waitFor(Duration::fromSeconds(2)), std::optional<std::uint64_t>(1ULL));
    EXPECT_FALSE(scm_sem.tryWait().has_value());
    EXPECT_EQ(scm_nb.waitFor(Duration::fromSeconds(2)), std::optional<std::uint64_t>(4ULL));
    EXPECT_FALSE(scm_nb.tryWait().has_value());
}

TEST(EventTest, ScmRightsProtocolValidationModeMismatchAndNoFdLeak)
{
    for (const int sock_type: { SOCK_DGRAM, SOCK_SEQPACKET, SOCK_STREAM })
    {
        int socks[2] { -1, -1 };
        ASSERT_EQ(::socketpair(AF_UNIX, sock_type | SOCK_CLOEXEC, 0, socks), 0);

        Event sem(EventMode::Semaphore, 3U);
        ASSERT_NO_THROW(sem.sendTo(socks[0]));
        Event recv_sem = Event::receiveFrom(socks[1]);
        EXPECT_EQ(recv_sem.getMode(), EventMode::Semaphore);
        EXPECT_NE(::fcntl(recv_sem.getFD(), F_GETFL) & O_NONBLOCK, 0);
        EXPECT_NE(::fcntl(recv_sem.getFD(), F_GETFD) & FD_CLOEXEC, 0);
        EXPECT_EQ(recv_sem.reset(), 3ULL);
        EXPECT_EQ(sem.reset(), 0ULL);

        Event nb(EventMode::Nonblock, 3U);
        ASSERT_NO_THROW(nb.sendTo(socks[0]));
        Event recv_nb = Event::receiveFrom(socks[1], EventMode::Nonblock);
        EXPECT_EQ(recv_nb.getMode(), EventMode::Nonblock);
        EXPECT_EQ(recv_nb.wait(), 3ULL);
        EXPECT_EQ(nb.reset(), 0ULL);

        (void)::close(socks[0]);
        (void)::close(socks[1]);
    }

    int socks[2] { -1, -1 };
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_DGRAM | SOCK_CLOEXEC, 0, socks), 0);

    Event sem(EventMode::Semaphore, 3U);
    Event nb(EventMode::Nonblock, 3U);
    Event moved_from(EventMode::Nonblock);
    Event moved_sink(std::move(moved_from));
    const auto invalid_mode = static_cast<EventMode>(99);

    EXPECT_THROW(moved_from.sendTo(socks[0]), std::invalid_argument);
    EXPECT_THROW(sem.sendTo(-1), std::invalid_argument);
    EXPECT_THROW((void)Event::receiveFrom(-1), std::invalid_argument);

    ASSERT_NO_THROW(sem.sendTo(socks[0]));
    EXPECT_THROW((void)Event::receiveFrom(socks[1], invalid_mode), std::invalid_argument);
    {
        Event still_queued = Event::receiveFrom(socks[1], EventMode::Semaphore);
        EXPECT_EQ(still_queued.getMode(), EventMode::Semaphore);
    }

    const int baseline_fd = probeLowestAvailableFd(socks[0]);
    ASSERT_GE(baseline_fd, 0);

    ASSERT_NO_THROW(sem.sendTo(socks[0]));
    EXPECT_THROW((void)Event::receiveFrom(socks[1], EventMode::Nonblock), std::runtime_error);
    EXPECT_EQ(sem.reset(), 3ULL);
    ASSERT_TRUE(sem.notify(3ULL));

    ASSERT_NO_THROW(nb.sendTo(socks[0]));
    EXPECT_THROW((void)Event::receiveFrom(socks[1], EventMode::Semaphore), std::runtime_error);
    EXPECT_EQ(nb.reset(), 3ULL);
    ASSERT_TRUE(nb.notify(3ULL));

    const int one_fd[1] { sem.getFD() };
    EventTransferHeader bad_magic {};
    bad_magic.magic = 0x12345678U;
    ASSERT_TRUE(sendRawTransferFrame(socks[0], &bad_magic, sizeof(bad_magic), one_fd, 1U));
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    EventTransferHeader bad_reserved {};
    bad_reserved.reserved[0] = 1U;
    ASSERT_TRUE(sendRawTransferFrame(socks[0], &bad_reserved, sizeof(bad_reserved), one_fd, 1U));
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    EventTransferHeader bad_reserved_tail {};
    bad_reserved_tail.reserved[2] = 1U;
    ASSERT_TRUE(
        sendRawTransferFrame(socks[0], &bad_reserved_tail, sizeof(bad_reserved_tail), one_fd, 1U)
    );
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    EventTransferHeader bad_mode {};
    bad_mode.mode = 99U;
    ASSERT_TRUE(sendRawTransferFrame(socks[0], &bad_mode, sizeof(bad_mode), one_fd, 1U));
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    EventTransferHeader good_header {};
    good_header.mode = static_cast<std::uint8_t>(EventMode::Semaphore);
    ASSERT_TRUE(sendRawTransferFrame(socks[0], &good_header, sizeof(good_header), nullptr, 0U));
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    const int two_fds[2] { sem.getFD(), nb.getFD() };
    ASSERT_TRUE(sendRawTransferFrame(socks[0], &good_header, sizeof(good_header), two_fds, 2U));
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    const int three_fds[3] { sem.getFD(), nb.getFD(), sem.getFD() };
    ASSERT_TRUE(sendRawTransferFrame(socks[0], &good_header, sizeof(good_header), three_fds, 3U));
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    const std::uint32_t short_payload = EventTransferHeader::kMagic;
    ASSERT_TRUE(sendRawTransferFrame(socks[0], &short_payload, sizeof(short_payload), one_fd, 1U));
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    std::uint8_t oversized_payload[16] {};
    std::memcpy(oversized_payload, &good_header, sizeof(good_header));
    ASSERT_TRUE(
        sendRawTransferFrame(socks[0], oversized_payload, sizeof(oversized_payload), one_fd, 1U)
    );
    EXPECT_THROW((void)Event::receiveFrom(socks[1]), std::runtime_error);

    EXPECT_EQ(probeLowestAvailableFd(socks[0]), baseline_fd);
    (void)::close(socks[0]);
    (void)::close(socks[1]);

    int seq_socks[2] { -1, -1 };
    ASSERT_EQ(::socketpair(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0, seq_socks), 0);
    (void)::close(seq_socks[0]);
    EXPECT_THROW((void)Event::receiveFrom(seq_socks[1]), std::runtime_error);
    (void)::close(seq_socks[1]);

    int pipe_fds[2] { -1, -1 };
    ASSERT_EQ(::pipe2(pipe_fds, O_NONBLOCK | O_CLOEXEC), 0);
    EXPECT_THROW(sem.sendTo(pipe_fds[1]), std::system_error);
    EXPECT_THROW((void)Event::receiveFrom(pipe_fds[0]), std::system_error);
    (void)::close(pipe_fds[0]);
    (void)::close(pipe_fds[1]);
}

TEST(WaitSetTest, RegistrationBoundsModifySwapRemovalAndMove)
{
    EventMask mask = EventMask::Readable;
    mask |= EventMask::Writable;
    EXPECT_TRUE(hasAny(mask, EventMask::Writable));
    mask &= EventMask::Readable;
    EXPECT_FALSE(hasAny(mask, EventMask::Writable));

    WaitSet<2> ws;
    EXPECT_TRUE(ws.empty());
    EXPECT_FALSE(ws.full());
    EXPECT_EQ(ws.getCapacity(), 2U);

    const WaitResult empty_res = ws.wait();
    EXPECT_EQ(empty_res.status, WaitStatus::Empty);
    EXPECT_TRUE(empty_res.events.empty());

    Event e1;
    Event e2;
    Event e3;
    Event moved_out;
    Event sink(std::move(moved_out));

    EXPECT_FALSE(ws.add(moved_out, 1U));
    EXPECT_FALSE(ws.addFD(-1, EventMask::Readable, 1U));
    EXPECT_TRUE(ws.add(e1, 10U));
    EXPECT_FALSE(ws.add(e1, 11U));
    EXPECT_TRUE(ws.add(e2, 20U));
    EXPECT_TRUE(ws.full());
    EXPECT_FALSE(ws.add(e3, 30U));

    EXPECT_TRUE(ws.modifyFD(e1.getFD(), EventMask::Readable, 100U));
    EXPECT_FALSE(ws.modifyFD(e3.getFD(), EventMask::Readable, 300U));
    ASSERT_TRUE(e1.notify());
    const WaitResult mod_res = ws.tryWait();
    ASSERT_EQ(mod_res.status, WaitStatus::Ready);
    ASSERT_EQ(mod_res.events.size(), 1U);
    EXPECT_EQ(mod_res.events[0].tag, 100U);
    EXPECT_EQ(e1.reset(), 1ULL);

    EXPECT_TRUE(ws.remove(e1));
    EXPECT_FALSE(ws.remove(e1));
    EXPECT_EQ(ws.getSize(), 1U);
    EXPECT_TRUE(ws.add(e3, 300U));

    WaitSet<2> moved_ws(std::move(ws));
    EXPECT_TRUE(ws.empty());
    EXPECT_EQ(moved_ws.getSize(), 2U);

    WaitSet<2> assigned_ws;
    assigned_ws = std::move(moved_ws);
    EXPECT_TRUE(moved_ws.empty());
    EXPECT_EQ(assigned_ws.getSize(), 2U);

    ASSERT_TRUE(e2.notify());
    ASSERT_TRUE(e3.notify());
    const WaitResult res = assigned_ws.waitUntil(
        MonotonicTimePoint::now() - Duration::fromMilliseconds(1)
    );
    ASSERT_EQ(res.status, WaitStatus::Ready);
    ASSERT_EQ(res.events.size(), 2U);
    EXPECT_EQ(res.events[0].tag, 20U);
    EXPECT_EQ(res.events[0].fd, e2.getFD());
    EXPECT_EQ(res.events[1].tag, 300U);
    EXPECT_EQ(res.events[1].fd, e3.getFD());

    assigned_ws.clear();
    EXPECT_TRUE(assigned_ws.empty());
}

TEST(WaitSetTest, MultiplexesEventsPipesWritableErrorHangupInvalidAndInLoopRemoval)
{
    int pipe_fds[2] { -1, -1 };
    ASSERT_EQ(::pipe2(pipe_fds, O_NONBLOCK | O_CLOEXEC), 0);

    Event ev1;
    Event ev2;
    WaitSet<> ws;
    ASSERT_TRUE(ws.add(ev1, 1U));
    ASSERT_TRUE(ws.add(ev2, 2U));
    ASSERT_TRUE(ws.addFD(pipe_fds[0], EventMask::Readable, 3U));

    EXPECT_EQ(ws.waitFor(Duration::zero()).status, WaitStatus::Timeout);
    EXPECT_EQ(ws.waitFor(Duration::fromMilliseconds(5)).status, WaitStatus::Timeout);

    ASSERT_TRUE(ev1.notify(2ULL));
    const char byte = 'x';
    ASSERT_EQ(::write(pipe_fds[1], &byte, 1U), 1);

    const WaitResult res = ws.waitFor(Duration::fromMilliseconds(50));
    ASSERT_EQ(res.status, WaitStatus::Ready);
    ASSERT_EQ(res.events.size(), 2U);

    bool saw_ev1 = false;
    bool saw_pipe = false;
    for (const auto& ready: res.events)
    {
        if (ready.tag == 1U)
        {
            saw_ev1 = true;
            EXPECT_EQ(ev1.tryWait(), std::optional<std::uint64_t>(2ULL));
            EXPECT_TRUE(ws.remove(ev1));
        }
        else if (ready.tag == 3U)
        {
            saw_pipe = true;
            char out = 0;
            EXPECT_EQ(::read(pipe_fds[0], &out, 1U), 1);
            EXPECT_EQ(out, 'x');
        }
    }
    EXPECT_TRUE(saw_ev1);
    EXPECT_TRUE(saw_pipe);
    EXPECT_EQ(ws.getSize(), 2U);

    ASSERT_TRUE(ws.addFD(pipe_fds[1], EventMask::Writable, 4U));
    const WaitResult wr_res = ws.tryWait();
    ASSERT_EQ(wr_res.status, WaitStatus::Ready);
    ASSERT_EQ(wr_res.events.size(), 1U);
    EXPECT_EQ(wr_res.events[0].tag, 4U);
    EXPECT_TRUE(hasAny(wr_res.events[0].events, EventMask::Writable));

    ASSERT_TRUE(ws.removeFD(pipe_fds[0]));
    (void)::close(pipe_fds[0]);
    ASSERT_TRUE(ws.modifyFD(pipe_fds[1], EventMask::None, 40U));
    const WaitResult err_res = ws.waitFor(Duration::fromMilliseconds(50));
    ASSERT_EQ(err_res.status, WaitStatus::Ready);
    ASSERT_EQ(err_res.events.size(), 1U);
    EXPECT_EQ(err_res.events[0].tag, 40U);
    EXPECT_TRUE(hasAny(err_res.events[0].events, EventMask::Error));
    ASSERT_TRUE(ws.removeFD(pipe_fds[1]));
    (void)::close(pipe_fds[1]);

    int hup_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe2(hup_pipe, O_NONBLOCK | O_CLOEXEC), 0);
    ASSERT_TRUE(ws.addFD(hup_pipe[0], EventMask::Readable, 5U));
    (void)::close(hup_pipe[1]);
    const WaitResult hup_res = ws.waitFor(Duration::fromMilliseconds(50));
    ASSERT_EQ(hup_res.status, WaitStatus::Ready);
    ASSERT_EQ(hup_res.events.size(), 1U);
    EXPECT_EQ(hup_res.events[0].tag, 5U);
    EXPECT_TRUE(hasAny(hup_res.events[0].events, EventMask::Hangup));

    const int closed_fd = hup_pipe[0];
    (void)::close(closed_fd);
    const WaitResult inval_res = ws.tryWait();
    ASSERT_EQ(inval_res.status, WaitStatus::Ready);
    ASSERT_EQ(inval_res.events.size(), 1U);
    EXPECT_EQ(inval_res.events[0].tag, 5U);
    EXPECT_TRUE(hasAny(inval_res.events[0].events, EventMask::Invalid));
    ASSERT_TRUE(ws.removeFD(closed_fd));
}

TEST(WaitSetTest, BlockingWakeupPeriodicTimerDeadlineAndSignalRetry)
{
    ScopedSigAction usr1_guard(SIGUSR1, &usr1Handler);
    ASSERT_TRUE(usr1_guard.installed());

    Event ev;
    WaitSet<4> ws;
    ASSERT_TRUE(ws.add(ev, 42U));

    std::thread waker([&ev]() {
        sleepFor(Duration::fromMilliseconds(10));
        EXPECT_TRUE(ev.notify(3ULL));
    });
    const WaitResult block_res = ws.wait();
    waker.join();
    ASSERT_EQ(block_res.status, WaitStatus::Ready);
    ASSERT_EQ(block_res.events.size(), 1U);
    EXPECT_EQ(block_res.events[0].tag, 42U);
    EXPECT_EQ(ev.tryWait(), std::optional<std::uint64_t>(3ULL));

    g_usr1_hits.store(0, std::memory_order_relaxed);
    const pthread_t main_tid = ::pthread_self();
    {
        ScopedSignalStorm storm(main_tid, SIGUSR1, Duration::fromMilliseconds(4));
        const auto start = MonotonicTimePoint::now();
        PeriodicTimer timer(Duration::fromMilliseconds(30));
        const auto deadline = timer.nextWakeup();
        const WaitResult res = ws.waitUntil(deadline);
        const auto done = MonotonicTimePoint::now();
        EXPECT_EQ(res.status, WaitStatus::Timeout);
        EXPECT_GE(done.nanoseconds(), deadline.nanoseconds());
        EXPECT_GE((done - start).nanoseconds(), Duration::fromMilliseconds(25).nanoseconds());
    }
    EXPECT_GT(g_usr1_hits.load(std::memory_order_relaxed), 0);
}

TEST(WaitSetTest, SetFDEnabledMutesAndReenablesInPlace)
{
    int pipe_fds[2] { -1, -1 };
    ASSERT_EQ(::pipe2(pipe_fds, O_NONBLOCK | O_CLOEXEC), 0);
    const char byte = 'M';
    ASSERT_EQ(::write(pipe_fds[1], &byte, 1U), 1);

    Event ev;
    WaitSet<4> ws;
    ASSERT_TRUE(ws.addFD(pipe_fds[0], EventMask::Readable, 10U));
    ASSERT_TRUE(ws.add(ev, 20U));
    EXPECT_TRUE(ws.isFDEnabled(pipe_fds[0]));
    EXPECT_FALSE(ws.isFDEnabled(-1));

    EXPECT_TRUE(ws.setFDEnabled(pipe_fds[0], false));
    EXPECT_FALSE(ws.isFDEnabled(pipe_fds[0]));
    EXPECT_FALSE(ws.addFD(pipe_fds[0], EventMask::Readable, 99U));
    EXPECT_EQ(ws.tryWait().status, WaitStatus::Timeout);

    ASSERT_TRUE(ev.notify());
    const WaitResult only_ev = ws.tryWait();
    ASSERT_EQ(only_ev.status, WaitStatus::Ready);
    ASSERT_EQ(only_ev.events.size(), 1U);
    EXPECT_EQ(only_ev.events[0].tag, 20U);
    (void)ev.tryWait();

    EXPECT_TRUE(ws.setEventEnabled(ev, false));
    EXPECT_FALSE(ws.isFDEnabled(ev.getFD()));
    ASSERT_TRUE(ev.notify());
    EXPECT_EQ(ws.tryWait().status, WaitStatus::Timeout);

    EXPECT_TRUE(ws.setFDEnabled(pipe_fds[0], true));
    EXPECT_TRUE(ws.isFDEnabled(pipe_fds[0]));
    const WaitResult pipe_ready = ws.tryWait();
    ASSERT_EQ(pipe_ready.status, WaitStatus::Ready);
    ASSERT_EQ(pipe_ready.events.size(), 1U);
    EXPECT_EQ(pipe_ready.events[0].tag, 10U);

    EXPECT_TRUE(ws.removeFD(pipe_fds[0]));
    EXPECT_TRUE(ws.remove(ev));
    (void)::close(pipe_fds[0]);
    (void)::close(pipe_fds[1]);
}

} // namespace
