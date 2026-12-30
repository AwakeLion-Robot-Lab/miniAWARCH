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
#include <array>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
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
#include <sys/socket.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/time.hpp"

namespace mar {
namespace osal {
    namespace details {
        inline constexpr bool isValidEventMode(EventMode mode) noexcept
        {
            return mode == EventMode::Nonblock || mode == EventMode::Semaphore;
        }

        inline constexpr int decodePollFD(int raw_fd) noexcept
        {
            return raw_fd >= 0 ? raw_fd : ~raw_fd;
        }

        class event_scoped_fd_t {
        public:
            explicit event_scoped_fd_t(int fd = -1) noexcept: fd_(fd) {}

            ~event_scoped_fd_t()
            {
                reset();
            }

            event_scoped_fd_t(const event_scoped_fd_t&) = delete;
            event_scoped_fd_t& operator=(const event_scoped_fd_t&) = delete;

            [[nodiscard]] int get() const noexcept
            {
                return fd_;
            }

            [[nodiscard]] int release() noexcept
            {
                return std::exchange(fd_, -1);
            }

            void reset(int next_fd = -1) noexcept
            {
                const int prev = std::exchange(fd_, next_fd);
                if (prev >= 0)
                {
                    (void)::close(prev);
                }
            }

        private:
            int fd_ { -1 };
        };

        inline void ensureFdFlag(int fd, int get_cmd, int set_cmd, int flag, const char* what)
        {
            const int current = ::fcntl(fd, get_cmd);
            if (current < 0)
            {
                throw std::system_error(errno, std::generic_category(), what);
            }
            if ((current & flag) == 0 && ::fcntl(fd, set_cmd, current | flag) < 0) // GCOVR_EXCL_BR_LINE
            {
                throw std::system_error(errno, std::generic_category(), what); // GCOVR_EXCL_LINE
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
                if (rc < 0 && errno == EINTR) // GCOVR_EXCL_BR_LINE
                {
                    continue; // GCOVR_EXCL_LINE
                }
                out_errno = rc < 0 ? errno : EIO; // GCOVR_EXCL_BR_LINE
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
                if (rc > 0)
                {
                    return rc;
                }
                if (rc == 0)
                {
                    /* Continue if a clamped timeout or kernel timer woke before deadline. */
                    if (block && deadline != nullptr && !probed_at_zero
                        && MonotonicTimePoint::now() < *deadline) // GCOVR_EXCL_BR_LINE
                    {
                        continue; // GCOVR_EXCL_LINE
                    }
                    return 0;
                }
                if (errno == EINTR) // GCOVR_EXCL_BR_LINE
                {
                    continue;
                }
                // GCOVR_EXCL_START
                out_errno = errno;
                return -1;
                // GCOVR_EXCL_STOP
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

    static_assert(sizeof(ReadyEvent) == 16, "ReadyEvent must stay 16 bytes");
    static_assert(
        std::is_trivially_copyable_v<ReadyEvent>,
        "ReadyEvent must be trivially copyable"
    );
    static_assert(
        sizeof(EventTransferHeader) == 8,
        "EventTransferHeader must stay 8 bytes"
    );
    static_assert(
        std::is_trivially_copyable_v<EventTransferHeader>
            && std::is_standard_layout_v<EventTransferHeader>,
        "EventTransferHeader must be trivially copyable standard-layout"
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
        if (fd_ < 0) // GCOVR_EXCL_BR_LINE
        {
            throw std::system_error(errno, std::generic_category(), "Event: eventfd failed"); // GCOVR_EXCL_LINE
        }
    }

    inline Event::Event(int fd, EventMode mode) noexcept: fd_(fd), mode_(mode) {}

    inline Event Event::adoptFD(int fd, EventMode mode)
    {
        if (!details::isValidEventMode(mode))
        {
            throw std::invalid_argument("Event::adoptFD: invalid EventMode");
        }
        if (fd < 0)
        {
            throw std::invalid_argument("Event::adoptFD: fd must be non-negative");
        }
        details::ensureFdFlag(fd, F_GETFL, F_SETFL, O_NONBLOCK, "Event::adoptFD: O_NONBLOCK");
        details::ensureFdFlag(fd, F_GETFD, F_SETFD, FD_CLOEXEC, "Event::adoptFD: FD_CLOEXEC");
        return Event(fd, mode);
    }

    inline Event Event::receiveFrom(int unix_socket_fd, std::optional<EventMode> expected_mode)
    {
        if (unix_socket_fd < 0)
        {
            throw std::invalid_argument("Event::receiveFrom: socket fd must be non-negative");
        }
        if (expected_mode.has_value() && !details::isValidEventMode(*expected_mode))
        {
            throw std::invalid_argument("Event::receiveFrom: invalid expected EventMode");
        }

        EventTransferHeader header {};
        struct iovec iov { &header, sizeof(header) };
        alignas(struct cmsghdr) std::array<std::byte, CMSG_SPACE(sizeof(int) * 2U)> control {};
        struct msghdr msg {};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1U;
        msg.msg_control = control.data();

        ssize_t rc = -1;
        for (;;)
        {
            msg.msg_controllen = control.size();
            msg.msg_flags = 0;
            rc = ::recvmsg(unix_socket_fd, &msg, MSG_CMSG_CLOEXEC);
            if (rc >= 0)
            {
                break;
            }
            if (errno == EINTR) // GCOVR_EXCL_BR_LINE
            {
                continue; // GCOVR_EXCL_LINE
            }
            throw std::system_error(
                errno,
                std::generic_category(),
                "Event::receiveFrom: recvmsg failed"
            );
        }

        details::event_scoped_fd_t received_fd;
        std::size_t fd_count = 0U;
        const std::size_t header_len = static_cast<std::size_t>(CMSG_LEN(0));
        for (struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg); cmsg != nullptr;
            cmsg = CMSG_NXTHDR(&msg, cmsg))
        {
            if (cmsg->cmsg_level != SOL_SOCKET || cmsg->cmsg_type != SCM_RIGHTS) // GCOVR_EXCL_BR_LINE
            {
                continue; // GCOVR_EXCL_LINE
            }
            const std::size_t cmsg_len = static_cast<std::size_t>(cmsg->cmsg_len);
            if (cmsg_len < header_len) // GCOVR_EXCL_BR_LINE
            {
                continue; // GCOVR_EXCL_LINE
            }
            const std::size_t count = (cmsg_len - header_len) / sizeof(int);
            const unsigned char* data = CMSG_DATA(cmsg);
            for (std::size_t i = 0U; i < count; ++i)
            {
                int fd = -1;
                std::memcpy(&fd, data + i * sizeof(int), sizeof(int));
                if (fd_count == 0U)
                {
                    received_fd.reset(fd);
                }
                else if (fd >= 0)
                {
                    (void)::close(fd);
                }
                ++fd_count;
            }
        }

        if ((msg.msg_flags & (MSG_TRUNC | MSG_CTRUNC)) != 0)
        {
            throw std::runtime_error("Event::receiveFrom: truncated message or control data");
        }
        if (rc == 0)
        {
            throw std::runtime_error("Event::receiveFrom: peer closed socket");
        }
        if (rc != static_cast<ssize_t>(sizeof(EventTransferHeader)))
        {
            throw std::runtime_error("Event::receiveFrom: invalid transfer payload size");
        }
        if (fd_count != 1U || received_fd.get() < 0)
        {
            throw std::runtime_error(
                "Event::receiveFrom: expected exactly one SCM_RIGHTS descriptor"
            );
        }
        if (header.magic != EventTransferHeader::kMagic)
        {
            throw std::runtime_error("Event::receiveFrom: invalid transfer header magic");
        }
        if (header.reserved[0] != 0U || header.reserved[1] != 0U || header.reserved[2] != 0U)
        {
            throw std::runtime_error("Event::receiveFrom: non-zero reserved transfer header field");
        }
        const auto wire_mode = static_cast<EventMode>(header.mode);
        if (!details::isValidEventMode(wire_mode))
        {
            throw std::runtime_error("Event::receiveFrom: invalid wire EventMode");
        }
        if (expected_mode.has_value() && wire_mode != *expected_mode)
        {
            throw std::runtime_error(
                "Event::receiveFrom: received EventMode does not match expected mode"
            );
        }

        Event adopted = adoptFD(received_fd.get(), wire_mode);
        (void)received_fd.release();
        return adopted;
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

    inline int Event::getFD() const noexcept
    {
        return fd_;
    }

    inline EventMode Event::getMode() const noexcept
    {
        return mode_;
    }

    inline Event Event::duplicate() const
    {
        if (fd_ < 0)
        {
            throw std::invalid_argument("Event::duplicate: event is invalid");
        }
        const int dup_fd = ::fcntl(fd_, F_DUPFD_CLOEXEC, 0);
        if (dup_fd < 0) // GCOVR_EXCL_BR_LINE
        {
            // GCOVR_EXCL_START
            throw std::system_error(
                errno,
                std::generic_category(),
                "Event::duplicate: F_DUPFD_CLOEXEC failed"
            );
            // GCOVR_EXCL_STOP
        }
        return Event(dup_fd, mode_);
    }

    inline void Event::sendTo(int unix_socket_fd) const
    {
        if (fd_ < 0)
        {
            throw std::invalid_argument("Event::sendTo: event is invalid");
        }
        if (unix_socket_fd < 0)
        {
            throw std::invalid_argument("Event::sendTo: socket fd must be non-negative");
        }

        EventTransferHeader header {};
        header.mode = static_cast<std::uint8_t>(mode_);
        struct iovec iov { &header, sizeof(header) };
        alignas(struct cmsghdr) std::array<std::byte, CMSG_SPACE(sizeof(int))> control {};
        struct msghdr msg {};
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1U;
        msg.msg_control = control.data();
        msg.msg_controllen = control.size();

        struct cmsghdr* cmsg = CMSG_FIRSTHDR(&msg);
        cmsg->cmsg_level = SOL_SOCKET;
        cmsg->cmsg_type = SCM_RIGHTS;
        cmsg->cmsg_len = CMSG_LEN(sizeof(int));
        std::memcpy(CMSG_DATA(cmsg), &fd_, sizeof(fd_));

        for (;;)
        {
            const ssize_t rc = ::sendmsg(unix_socket_fd, &msg, MSG_NOSIGNAL);
            if (rc == static_cast<ssize_t>(sizeof(header)))
            {
                return;
            }
            if (rc >= 0) // GCOVR_EXCL_BR_LINE
            {
                throw std::runtime_error("Event::sendTo: short sendmsg write"); // GCOVR_EXCL_LINE
            }
            if (errno == EINTR) // GCOVR_EXCL_BR_LINE
            {
                continue; // GCOVR_EXCL_LINE
            }
            throw std::system_error(
                errno,
                std::generic_category(),
                "Event::sendTo: sendmsg failed"
            );
        }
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
            if (total > std::numeric_limits<std::uint64_t>::max() - *count) // GCOVR_EXCL_BR_LINE
            {
                total = std::numeric_limits<std::uint64_t>::max(); // GCOVR_EXCL_LINE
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
        return event.valid() && addFD(event.getFD(), EventMask::Readable, tag);
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::addFD(int fd, EventMask events, std::uint64_t tag) noexcept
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
    inline bool WaitSet<MaxEntries>::modifyFD(int fd, EventMask events, std::uint64_t tag) noexcept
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
    inline bool WaitSet<MaxEntries>::setFDEnabled(int fd, bool enabled) noexcept
    {
        const std::size_t idx = findIndex(fd);
        if (idx == size_)
        {
            return false;
        }
        pollfds_[idx].fd = enabled ? fd : ~fd;
        pollfds_[idx].revents = 0;
        return true;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::setEventEnabled(const Event& event, bool enabled) noexcept
    {
        return event.valid() && setFDEnabled(event.getFD(), enabled);
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::isFDEnabled(int fd) const noexcept
    {
        const std::size_t idx = findIndex(fd);
        return idx != size_ && pollfds_[idx].fd >= 0;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::remove(const Event& event) noexcept
    {
        return event.valid() && removeFD(event.getFD());
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline bool WaitSet<MaxEntries>::removeFD(int fd) noexcept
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
    inline std::size_t WaitSet<MaxEntries>::getSize() const noexcept
    {
        return size_;
    }

    template<std::size_t MaxEntries>
        requires(MaxEntries >= 1U)
    inline constexpr std::size_t WaitSet<MaxEntries>::getCapacity() noexcept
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
            if (details::decodePollFD(pollfds_[i].fd) == fd)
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
} // namespace mar

#endif //! IMPL__OSAL__EVENT_IMPL_HPP
