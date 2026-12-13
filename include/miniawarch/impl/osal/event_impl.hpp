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

#ifndef IMPL__OSAL__EVENT_IMPL_HPP
#define IMPL__OSAL__EVENT_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <span>
#include <stdexcept>
#include <system_error>
#include <type_traits>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <time.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/time.hpp"

namespace miniawarch {
namespace osal {
    namespace details {
        inline constexpr bool isValidEventMode(EventMode mode) noexcept
        {
            return mode == EventMode::Nonblock || mode == EventMode::Semaphore;
        }

        inline void ensureFdFlag(int fd, int get_cmd, int set_cmd, int flag, const char* what)
        {
            const int current = ::fcntl(fd, get_cmd);
            if (current < 0)
            {
                throw std::system_error(errno, std::generic_category(), what);
            }
            if ((current & flag) == 0 && ::fcntl(fd, set_cmd, current | flag) < 0)
            {
                throw std::system_error(errno, std::generic_category(), what);
            }
        }

        inline bool eventFdIo(int fd, bool is_write, std::uint64_t& val, int& out_errno) noexcept
        {
            out_errno = 0;
            for (;;)
            {
                const ssize_t rc = is_write ? ::write(fd, &val, sizeof(val))
                                            : ::read(fd, &val, sizeof(val));
                if (rc == static_cast<ssize_t>(sizeof(val)))
                {
                    return true;
                }
                if (rc < 0 && errno == EINTR)
                {
                    continue;
                }
                out_errno = rc < 0 ? errno : EIO;
                return false;
            }
        }

        inline constexpr struct timespec durationToPollTimespec(Duration timeout) noexcept
        {
            if (timeout <= Duration::zero())
            {
                return timespec { 0, 0 };
            }
            if constexpr (sizeof(time_t) < sizeof(std::int64_t))
            {
                const Duration max_poll = Duration::fromSeconds(
                    static_cast<std::int64_t>(std::numeric_limits<time_t>::max())
                );
                if (timeout > max_poll)
                {
                    return max_poll.toTimespec();
                }
            }
            return timeout.toTimespec();
        }

        inline int ppollWait(
            struct pollfd* fds,
            nfds_t nfds,
            bool block,
            const MonotonicTimePoint* deadline,
            int& out_errno
        ) noexcept
        {
            out_errno = 0;
            bool probed_at_zero = false;
            for (;;)
            {
                struct timespec ts {};
                const struct timespec* ts_ptr = nullptr;
                if (!block)
                {
                    ts = timespec { 0, 0 };
                    ts_ptr = &ts;
                }
                else if (deadline != nullptr)
                {
                    const Duration remaining = *deadline - MonotonicTimePoint::now();
                    if (remaining <= Duration::zero())
                    {
                        /* Perform one final zero-timeout probe so readiness raised by a signal
                         * handler at deadline expiry is still observed, while staying bounded. */
                        if (probed_at_zero)
                        {
                            return 0;
                        }
                        ts = timespec { 0, 0 };
                        probed_at_zero = true;
                    }
                    else
                    {
                        ts = durationToPollTimespec(remaining);
                    }
                    ts_ptr = &ts;
                }

                const int rc = ::ppoll(fds, nfds, ts_ptr, nullptr);
                if (rc >= 0)
                {
                    return rc;
                }
                if (errno == EINTR)
                {
                    continue;
                }
                out_errno = errno;
                return -1;
            }
        }
    } // namespace details

    inline constexpr EventMask operator|(EventMask lhs, EventMask rhs) noexcept
    {
        return static_cast<EventMask>(
            static_cast<std::uint16_t>(lhs) | static_cast<std::uint16_t>(rhs)
        );
    }

    inline constexpr EventMask operator&(EventMask lhs, EventMask rhs) noexcept
    {
        return static_cast<EventMask>(
            static_cast<std::uint16_t>(lhs) & static_cast<std::uint16_t>(rhs)
        );
    }

    inline constexpr EventMask& operator|=(EventMask& lhs, EventMask rhs) noexcept
    {
        lhs = lhs | rhs;
        return lhs;
    }

    inline constexpr EventMask& operator&=(EventMask& lhs, EventMask rhs) noexcept
    {
        lhs = lhs & rhs;
        return lhs;
    }

    inline constexpr bool hasAny(EventMask value, EventMask mask) noexcept
    {
        return static_cast<std::uint16_t>(value & mask) != 0U;
    }

    inline constexpr bool WaitResult::ready() const noexcept
    {
        return status == WaitStatus::Ready;
    }

    inline constexpr bool WaitResult::timedOut() const noexcept
    {
        return status == WaitStatus::Timeout;
    }

    static_assert(sizeof(ReadyEvent) == 16, "ReadyEvent must stay 16 bytes");
    static_assert(
        std::is_trivially_copyable_v<ReadyEvent>,
        "ReadyEvent must be trivially copyable"
    );
    static_assert(!std::is_copy_constructible_v<Event>, "Event must be non-copyable");
    static_assert(!std::is_copy_assignable_v<Event>, "Event must be non-copy-assignable");
    static_assert(
        std::is_nothrow_move_constructible_v<Event> && std::is_nothrow_move_assignable_v<Event>,
        "Event must be nothrow movable"
    );

    inline Event::Event(EventMode mode, std::uint32_t initial_value): mode_(mode)
    {
        if (!details::isValidEventMode(mode))
        {
            throw std::invalid_argument("Event: invalid EventMode");
        }
        int flags = EFD_NONBLOCK | EFD_CLOEXEC;
        if (mode == EventMode::Semaphore)
        {
            flags |= EFD_SEMAPHORE;
        }
        fd_ = ::eventfd(initial_value, flags);
        if (fd_ < 0)
        {
            throw std::system_error(errno, std::generic_category(), "Event: eventfd failed");
        }
    }

    inline Event::Event(int fd, EventMode mode) noexcept: fd_(fd), mode_(mode) {}

    inline Event Event::adoptFd(int fd, EventMode mode)
    {
        if (!details::isValidEventMode(mode))
        {
            throw std::invalid_argument("Event::adoptFd: invalid EventMode");
        }
        if (fd < 0)
        {
            throw std::invalid_argument("Event::adoptFd: fd must be non-negative");
        }
        details::ensureFdFlag(fd, F_GETFL, F_SETFL, O_NONBLOCK, "Event::adoptFd: O_NONBLOCK");
        details::ensureFdFlag(fd, F_GETFD, F_SETFD, FD_CLOEXEC, "Event::adoptFd: FD_CLOEXEC");
        return Event(fd, mode);
    }

    inline Event::~Event()
    {
        closeFd();
    }

    inline Event::Event(Event&& other) noexcept:
        fd_(std::exchange(other.fd_, -1)),
        mode_(other.mode_)
    {}

    inline Event& Event::operator=(Event&& other) noexcept
    {
        if (this != &other)
        {
            closeFd();
            fd_ = std::exchange(other.fd_, -1);
            mode_ = other.mode_;
        }
        return *this;
    }

    inline bool Event::valid() const noexcept
    {
        return fd_ >= 0;
    }

    inline Event::operator bool() const noexcept
    {
        return valid();
    }

    inline int Event::fd() const noexcept
    {
        return fd_;
    }

    inline EventMode Event::mode() const noexcept
    {
        return mode_;
    }

    inline bool Event::notify(std::uint64_t count) noexcept
    {
        /* Linux eventfd rejects UINT64_MAX with EINVAL and zero is a no-op. */
        if (fd_ < 0 || count == 0ULL || count == std::numeric_limits<std::uint64_t>::max())
        {
            return false;
        }
        /* Preserve errno so signal handlers may invoke notify() safely. */
        const int saved_errno = errno;
        int err = 0;
        const bool ok = details::eventFdIo(fd_, true, count, err);
        errno = saved_errno;
        return ok;
    }

    inline std::optional<std::uint64_t> Event::tryWait() noexcept
    {
        if (fd_ < 0)
        {
            return std::nullopt;
        }
        std::uint64_t count = 0;
        int err = 0;
        return details::eventFdIo(fd_, false, count, err) ? std::optional<std::uint64_t>(count)
                                                          : std::nullopt;
    }

    inline std::uint64_t Event::wait() noexcept
    {
        return waitInternal(nullptr).value_or(0ULL);
    }

    inline std::optional<std::uint64_t> Event::waitFor(Duration timeout) noexcept
    {
        if (timeout <= Duration::zero())
        {
            return tryWait();
        }
        return waitUntil(MonotonicTimePoint::now() + timeout);
    }

    inline std::optional<std::uint64_t> Event::waitUntil(MonotonicTimePoint deadline) noexcept
    {
        return waitInternal(&deadline);
    }

    inline std::uint64_t Event::reset() noexcept
    {
        if (mode_ == EventMode::Nonblock)
        {
            return tryWait().value_or(0ULL);
        }
        std::uint64_t total = 0;
        while (const auto count = tryWait())
        {
            if (total > std::numeric_limits<std::uint64_t>::max() - *count)
            {
                total = std::numeric_limits<std::uint64_t>::max();
            }
            else
            {
                total += *count;
            }
        }
        return total;
    }

    inline std::optional<std::uint64_t> Event::waitInternal(
        const MonotonicTimePoint* deadline
    ) noexcept
    {
        if (fd_ < 0)
        {
            return std::nullopt;
        }
        std::uint64_t count = 0;
        int err = 0;
        if (details::eventFdIo(fd_, false, count, err))
        {
            return count;
        }
        if (err != EAGAIN)
        {
            return std::nullopt;
        }
        if (deadline != nullptr && *deadline <= MonotonicTimePoint::now())
        {
            return std::nullopt;
        }

        for (;;)
        {
            struct pollfd pfd { fd_, POLLIN, 0 };
            const int rc = details::ppollWait(&pfd, 1U, true, deadline, err);
            if (rc <= 0 || (pfd.revents & POLLIN) == 0)
            {
                return std::nullopt;
            }
            if (details::eventFdIo(fd_, false, count, err))
            {
                return count;
            }
            if (err != EAGAIN)
            {
                return std::nullopt;
            }
            /* Another waiter consumed the event between ppoll and read. */
            if (deadline != nullptr && *deadline <= MonotonicTimePoint::now())
            {
                return std::nullopt;
            }
        }
    }

    inline void Event::closeFd() noexcept
    {
        const int fd = std::exchange(fd_, -1);
        if (fd >= 0)
        {
            (void)::close(fd);
        }
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline WaitSet<MaxEntries>::WaitSet(WaitSet&& other) noexcept:
        size_(std::exchange(other.size_, 0U))
    {
        std::copy_n(other.pollfds_.begin(), size_, pollfds_.begin());
        std::copy_n(other.tags_.begin(), size_, tags_.begin());
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline WaitSet<MaxEntries>& WaitSet<MaxEntries>::operator=(WaitSet&& other) noexcept
    {
        if (this != &other)
        {
            size_ = std::exchange(other.size_, 0U);
            std::copy_n(other.pollfds_.begin(), size_, pollfds_.begin());
            std::copy_n(other.tags_.begin(), size_, tags_.begin());
        }
        return *this;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::add(const Event& event, std::uint64_t tag) noexcept
    {
        return event.valid() && addFd(event.fd(), EventMask::Readable, tag);
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::addFd(int fd, EventMask events, std::uint64_t tag) noexcept
    {
        if (fd < 0 || size_ >= MaxEntries || findIndex(fd) != size_)
        {
            return false;
        }
        pollfds_[size_] = pollfd { fd, static_cast<short>(events), 0 };
        tags_[size_] = tag;
        ++size_;
        return true;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::modifyFd(int fd, EventMask events, std::uint64_t tag) noexcept
    {
        const std::size_t idx = findIndex(fd);
        if (idx == size_)
        {
            return false;
        }
        pollfds_[idx].events = static_cast<short>(events);
        pollfds_[idx].revents = 0;
        tags_[idx] = tag;
        return true;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::remove(const Event& event) noexcept
    {
        return event.valid() && removeFd(event.fd());
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::removeFd(int fd) noexcept
    {
        const std::size_t idx = findIndex(fd);
        if (idx == size_)
        {
            return false;
        }
        const std::size_t last = size_ - 1U;
        if (idx != last)
        {
            pollfds_[idx] = pollfds_[last];
            tags_[idx] = tags_[last];
        }
        size_ = last;
        return true;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline void WaitSet<MaxEntries>::clear() noexcept
    {
        size_ = 0U;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline std::size_t WaitSet<MaxEntries>::size() const noexcept
    {
        return size_;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline constexpr std::size_t WaitSet<MaxEntries>::capacity() noexcept
    {
        return MaxEntries;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::empty() const noexcept
    {
        return size_ == 0U;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::full() const noexcept
    {
        return size_ == MaxEntries;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline WaitResult WaitSet<MaxEntries>::tryWait() noexcept
    {
        return waitInternal(false, nullptr);
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline WaitResult WaitSet<MaxEntries>::wait() noexcept
    {
        return waitInternal(true, nullptr);
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline WaitResult WaitSet<MaxEntries>::waitFor(Duration timeout) noexcept
    {
        if (timeout <= Duration::zero())
        {
            return tryWait();
        }
        return waitUntil(MonotonicTimePoint::now() + timeout);
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline WaitResult WaitSet<MaxEntries>::waitUntil(MonotonicTimePoint deadline) noexcept
    {
        return waitInternal(true, &deadline);
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline std::size_t WaitSet<MaxEntries>::findIndex(int fd) const noexcept
    {
        if (fd < 0)
        {
            return size_;
        }
        for (std::size_t i = 0; i < size_; ++i)
        {
            if (pollfds_[i].fd == fd)
            {
                return i;
            }
        }
        return size_;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline WaitResult
    WaitSet<MaxEntries>::waitInternal(bool block, const MonotonicTimePoint* deadline) noexcept
    {
        if (size_ == 0U)
        {
            return WaitResult { WaitStatus::Empty, {}, 0 };
        }
        for (std::size_t i = 0; i < size_; ++i)
        {
            pollfds_[i].revents = 0;
        }

        int err = 0;
        const int rc = details::ppollWait(
            pollfds_.data(),
            static_cast<nfds_t>(size_),
            block,
            deadline,
            err
        );
        if (rc < 0)
        {
            return WaitResult { WaitStatus::Error, {}, err };
        }
        if (rc == 0)
        {
            return WaitResult { WaitStatus::Timeout, {}, 0 };
        }

        const std::size_t expected = static_cast<std::size_t>(rc);
        std::size_t ready_count = 0U;
        for (std::size_t i = 0; i < size_ && ready_count < expected; ++i)
        {
            if (pollfds_[i].revents != 0)
            {
                ready_[ready_count++] = ReadyEvent {
                    tags_[i],
                    pollfds_[i].fd,
                    static_cast<EventMask>(pollfds_[i].revents),
                };
            }
        }
        return WaitResult {
            WaitStatus::Ready,
            std::span<const ReadyEvent>(ready_.data(), ready_count),
            0,
        };
    }

} // namespace osal
} // namespace miniawarch

#endif //! IMPL__OSAL__EVENT_IMPL_HPP
