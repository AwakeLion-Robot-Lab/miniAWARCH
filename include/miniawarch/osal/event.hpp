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

#ifndef OSAL__EVENT_HPP
#define OSAL__EVENT_HPP

// C++ standard library
#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>

// POSIX headers
#include <poll.h>

// miniAWARCH library
#include "miniawarch/osal/time.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief operating system abstraction layer for portable runtime primitives
 */
namespace osal {
    /***
     * @brief consumption semantics of a Linux `eventfd`-backed `Event`
     */
    enum class EventMode : std::uint8_t {
        /***
         * @brief non-blocking coalescing counter (`EFD_NONBLOCK | EFD_CLOEXEC`); each read resets
         *        the kernel counter to zero and returns the accumulated count
         */
        Nonblock = 0,

        /***
         * @brief non-blocking semaphore (`EFD_NONBLOCK | EFD_CLOEXEC | EFD_SEMAPHORE`); each read
         *        decrements the kernel counter by one and returns `1`
         */
        Semaphore = 1,
    };

    /***
     * @brief bitmask of descriptor readiness and error conditions monitored by `WaitSet`
     */
    enum class EventMask : std::uint16_t {
        /***
         * @brief empty mask
         */
        None = 0U,

        /***
         * @brief data or event notification available to read (`POLLIN`)
         */
        Readable = static_cast<std::uint16_t>(POLLIN),

        /***
         * @brief descriptor ready for non-blocking write (`POLLOUT`)
         */
        Writable = static_cast<std::uint16_t>(POLLOUT),

        /***
         * @brief urgent or out-of-band data available (`POLLPRI`)
         */
        Priority = static_cast<std::uint16_t>(POLLPRI),

        /***
         * @brief kernel-reported error condition (`POLLERR`, output-only)
         */
        Error = static_cast<std::uint16_t>(POLLERR),

        /***
         * @brief kernel-reported peer hangup (`POLLHUP`, output-only)
         */
        Hangup = static_cast<std::uint16_t>(POLLHUP),

        /***
         * @brief kernel-reported invalid descriptor (`POLLNVAL`, output-only)
         */
        Invalid = static_cast<std::uint16_t>(POLLNVAL),
    };

    /***
     * @brief combine two `EventMask` bitmasks with bitwise OR
     */
    [[nodiscard]] constexpr EventMask operator|(EventMask lhs, EventMask rhs) noexcept;

    /***
     * @brief intersect two `EventMask` bitmasks with bitwise AND
     */
    [[nodiscard]] constexpr EventMask operator&(EventMask lhs, EventMask rhs) noexcept;

    /***
     * @brief merge `rhs` into `lhs` in place
     */
    constexpr EventMask& operator|=(EventMask& lhs, EventMask rhs) noexcept;

    /***
     * @brief intersect `lhs` with `rhs` in place
     */
    constexpr EventMask& operator&=(EventMask& lhs, EventMask rhs) noexcept;

    /***
     * @brief test whether any bit in `mask` is set in `value`
     */
    [[nodiscard]] constexpr bool hasAny(EventMask value, EventMask mask) noexcept;

    /***
     * @brief single ready descriptor observation produced by `WaitSet`
     */
    struct ReadyEvent {
        /***
         * @brief caller-supplied opaque identifier associated with this descriptor
         */
        std::uint64_t tag { 0 };

        /***
         * @brief Linux file descriptor that became ready
         */
        int fd { -1 };

        /***
         * @brief kernel-reported readiness and error bitmask
         */
        EventMask events { EventMask::None };
    };

    /***
     * @brief outcome category of a `WaitSet` wait operation
     */
    enum class WaitStatus : std::uint8_t {
        /***
         * @brief one or more registered descriptors reported readiness or error flags
         */
        Ready = 0,

        /***
         * @brief timeout or monotonic deadline elapsed with no ready descriptor
         */
        Timeout = 1,

        /***
         * @brief wait set contained no registered descriptors
         */
        Empty = 2,

        /***
         * @brief underlying `ppoll` system call failed; inspect `WaitResult::error_code`
         */
        Error = 3,
    };

    /***
     * @brief zero-allocation view of `WaitSet` wait outcome and ready descriptors
     */
    struct WaitResult {
        /***
         * @brief overall wait outcome
         */
        WaitStatus status { WaitStatus::Empty };

        /***
         * @brief span into the `WaitSet` snapshot buffer; valid until the next wait call
         */
        std::span<const ReadyEvent> events {};

        /***
         * @brief captured `errno` when `status == WaitStatus::Error`, or `0` otherwise
         */
        int error_code { 0 };
    };

    /***
     * @brief fixed-size wire payload paired with `SCM_RIGHTS` for cross-process `Event` transfer
     */
    struct EventTransferHeader {
        /***
         * @brief protocol magic identifying a miniAWARCH `Event` transfer frame (`"MWEV"`)
         */
        static constexpr std::uint32_t kMagic = 0x5645574DU;

        /***
         * @brief protocol magic value (must equal `kMagic`)
         */
        std::uint32_t magic { kMagic };

        /***
         * @brief encoded `EventMode` of the accompanying `eventfd` descriptor
         */
        std::uint8_t mode { static_cast<std::uint8_t>(EventMode::Nonblock) };

        /***
         * @brief reserved bytes (must be zero)
         */
        std::uint8_t reserved[3] { 0U, 0U, 0U };
    };

    /***
     * @brief RAII Linux `eventfd` notification and timed-wait primitive
     * @details always opens the underlying descriptor with `EFD_NONBLOCK | EFD_CLOEXEC`.
     *          `notify()` retries `EINTR` on non-blocking `write()`, preserves `errno`, and is
     *          async-signal-safe when the object outlives the signal handler. Timed waits use
     *          `CLOCK_MONOTONIC` deadlines via `ppoll(2)` and recompute remaining time on `EINTR`
     *          or multi-waiter contention.
     */
    class Event {
    public:
        /***
         * @brief create a new `eventfd` with the requested mode and initial 32-bit counter value
         * @throw std::invalid_argument unrecognized `EventMode`
         * @throw std::system_error `eventfd(2)` failure
         */
        explicit Event(EventMode mode = EventMode::Nonblock, std::uint32_t initial_value = 0);

        /***
         * @brief adopt an existing open `eventfd` descriptor into RAII ownership with an explicit
         *        consumption mode
         * @details enforces `O_NONBLOCK` and `FD_CLOEXEC` on `fd`. Because Linux `eventfd`
         *          semaphore semantics (`EFD_SEMAPHORE`) are fixed at creation and not queryable
         *          through `fcntl(2)`, `mode` must match how `fd` was created; prefer `duplicate()`
         *          within a process and `sendTo()`/`receiveFrom()` across processes. Ownership
         *          transfers only on normal return; on exception `fd` is left unclosed.
         * @throw std::invalid_argument negative `fd` or unrecognized `mode`
         * @throw std::system_error `fcntl(2)` validation or flag update failure
         */
        [[nodiscard]] static Event adoptFD(int fd, EventMode mode);

        /***
         * @brief receive an `Event` over a Unix domain socket via `SCM_RIGHTS` and verify its mode
         * @details receives `EventTransferHeader` with `MSG_CMSG_CLOEXEC`, validates magic,
         *          reserved bytes, single descriptor count, and encoded `EventMode`, and verifies
         *          `expected_mode` when provided. Any received descriptors are closed on error.
         * @throw std::invalid_argument negative `unix_socket_fd` or unrecognized `expected_mode`
         * @throw std::runtime_error peer closure, truncated frame, invalid header, descriptor count
         *        mismatch, or `EventMode` mismatch
         * @throw std::system_error `recvmsg(2)` or `fcntl(2)` failure
         */
        [[nodiscard]] static Event receiveFrom(
            int unix_socket_fd,
            std::optional<EventMode> expected_mode = std::nullopt
        );

        /***
         * @brief close the underlying `eventfd` if owned
         */
        ~Event();

        /***
         * @brief disable copy construction and copy assignment
         */
        Event(const Event&) = delete;
        Event& operator=(const Event&) = delete;

        /***
         * @brief transfer descriptor ownership, leaving `other` invalid (`getFD() == -1`)
         */
        Event(Event&& other) noexcept;

        /***
         * @brief close current descriptor and transfer ownership, leaving `other` invalid
         */
        Event& operator=(Event&& other) noexcept;

        /***
         * @brief check whether this instance owns a valid descriptor (`getFD() >= 0`)
         */
        [[nodiscard]] bool valid() const noexcept;

        /***
         * @brief get the underlying Linux file descriptor, or `-1` if moved-from
         */
        [[nodiscard]] int getFD() const noexcept;

        /***
         * @brief get configured consumption mode
         */
        [[nodiscard]] EventMode getMode() const noexcept;

        /***
         * @brief duplicate this `Event` into a new RAII handle sharing the kernel `eventfd`
         * @details duplicates `getFD()` via `fcntl(F_DUPFD_CLOEXEC)` while preserving `getMode()`.
         * @throw std::invalid_argument moved-from invalid `Event`
         * @throw std::system_error `fcntl(2)` failure
         */
        [[nodiscard]] Event duplicate() const;

        /***
         * @brief send a reference to this `Event` over a Unix domain socket via `SCM_RIGHTS`
         * @details transmits `EventTransferHeader` carrying `getMode()` together with `getFD()`
         *          using `MSG_NOSIGNAL`, retrying on `EINTR`.
         * @throw std::invalid_argument invalid `Event` or negative `unix_socket_fd`
         * @throw std::runtime_error short `sendmsg(2)` write
         * @throw std::system_error `sendmsg(2)` failure
         */
        void sendTo(int unix_socket_fd) const;

        /***
         * @brief add `count` (`1 <= count < UINT64_MAX`) to the kernel counter without blocking
         * @return `true` on success; `false` if invalid, out-of-range, or saturated (`EAGAIN`)
         */
        bool notify(std::uint64_t count = 1) noexcept;

        /***
         * @brief attempt one non-blocking read of the event counter
         * @return consumed count (`>= 1`, always `1` in `Semaphore` mode), or `std::nullopt`
         */
        [[nodiscard]] std::optional<std::uint64_t> tryWait() noexcept;

        /***
         * @brief block until signaled, retrying across `EINTR` and multi-waiter contention
         * @return consumed count (`>= 1`), or `0` if invalid or unreadable
         */
        [[nodiscard]] std::uint64_t wait() noexcept;

        /***
         * @brief wait up to relative monotonic `timeout` (`<= 0` performs `tryWait()`)
         */
        [[nodiscard]] std::optional<std::uint64_t> waitFor(Duration timeout) noexcept;

        /***
         * @brief wait until absolute `CLOCK_MONOTONIC` `deadline` for a signal
         */
        [[nodiscard]] std::optional<std::uint64_t> waitUntil(MonotonicTimePoint deadline) noexcept;

        /***
         * @brief drain pending notifications without blocking and return total cleared count
         * @details `EventMode::Nonblock` clears the counter in one `read()`; `EventMode::Semaphore`
         *          loops one `read()` per pending unit until `EAGAIN` (unbounded under continuous
         *          concurrent `notify()`).
         */
        std::uint64_t reset() noexcept;

    private:
        /***
         * @brief construct an `Event` directly from a validated descriptor
         */
        Event(int fd, EventMode mode) noexcept;

        /***
         * @brief unified blocking and deadline-bounded wait path
         */
        [[nodiscard]] std::optional<std::uint64_t> waitInternal(
            const MonotonicTimePoint* deadline
        ) noexcept;

        /***
         * @brief close `fd_` if non-negative and reset it to `-1`
         */
        void closeFd() noexcept;

        /***
         * @brief owned Linux `eventfd` descriptor, or `-1` when moved-from
         */
        int fd_ { -1 };

        /***
         * @brief configured consumption mode
         */
        EventMode mode_ { EventMode::Nonblock };
    };

    /***
     * @brief fixed-capacity zero-allocation `ppoll(2)` multiplexer for `Event` and raw Linux fds
     * @tparam MaxEntries compile-time upper bound on simultaneously registered descriptors (`>= 1`)
     * @details single-thread-owned waiting primitive. Registered descriptors are borrowed, not
     *          owned; remove a descriptor before closing it. `WaitResult::events` points into an
     *          internal snapshot buffer so callers may safely add, modify, or remove registrations
     *          while iterating ready events.
     */
    template<std::size_t MaxEntries = 32>
        requires(MaxEntries >= 1U)
    class WaitSet {
    public:
        /***
         * @brief construct an empty wait set
         */
        WaitSet() noexcept = default;

        /***
         * @brief disable copy construction and copy assignment
         */
        WaitSet(const WaitSet&) = delete;
        WaitSet& operator=(const WaitSet&) = delete;

        /***
         * @brief transfer active registrations by move, leaving `other` empty
         */
        WaitSet(WaitSet&& other) noexcept;

        /***
         * @brief replace active registrations by move, leaving `other` empty
         */
        WaitSet& operator=(WaitSet&& other) noexcept;

        /***
         * @brief register a live `Event` for `EventMask::Readable` notifications with `tag`
         */
        bool add(const Event& event, std::uint64_t tag = 0) noexcept;

        /***
         * @brief register a non-negative Linux descriptor with `events` and `tag`
         * @return `false` if `fd < 0`, already registered, or full
         */
        bool addFD(int fd, EventMask events, std::uint64_t tag = 0) noexcept;

        /***
         * @brief replace the interest mask and `tag` of a registered descriptor
         */
        bool modifyFD(int fd, EventMask events, std::uint64_t tag) noexcept;

        /***
         * @brief enable or mute a registered descriptor in O(1) time without removing its slot
         * @details muted slots remain registered for duplicate checks and `modifyFD()`/`removeFD()`
         *          while being ignored by `ppoll(2)` via negative `pollfd.fd`
         */
        bool setFDEnabled(int fd, bool enabled) noexcept;

        /***
         * @brief enable or mute a registered `Event` in O(1) time without removing its slot
         */
        bool setEventEnabled(const Event& event, bool enabled) noexcept;

        /***
         * @brief check whether `fd` is registered and currently enabled for polling
         */
        [[nodiscard]] bool isFDEnabled(int fd) const noexcept;

        /***
         * @brief unregister an `Event`
         */
        bool remove(const Event& event) noexcept;

        /***
         * @brief unregister a descriptor in O(1) swap-removal time
         */
        bool removeFD(int fd) noexcept;

        /***
         * @brief remove all registrations
         */
        void clear() noexcept;

        /***
         * @brief get current number of registered descriptors
         */
        [[nodiscard]] std::size_t getSize() const noexcept;

        /***
         * @brief get compile-time maximum registration capacity
         */
        [[nodiscard]] static constexpr std::size_t getCapacity() noexcept;

        /***
         * @brief check whether no descriptors are registered
         */
        [[nodiscard]] bool empty() const noexcept;

        /***
         * @brief check whether registration count has reached `getCapacity()`
         */
        [[nodiscard]] bool full() const noexcept;

        /***
         * @brief perform one non-blocking readiness poll across registered descriptors
         */
        [[nodiscard]] WaitResult tryWait() noexcept;

        /***
         * @brief block until at least one registered descriptor is ready or an error occurs
         */
        [[nodiscard]] WaitResult wait() noexcept;

        /***
         * @brief wait up to relative monotonic `timeout` (`<= 0` performs `tryWait()`)
         */
        [[nodiscard]] WaitResult waitFor(Duration timeout) noexcept;

        /***
         * @brief wait until absolute `CLOCK_MONOTONIC` `deadline` for descriptor readiness
         */
        [[nodiscard]] WaitResult waitUntil(MonotonicTimePoint deadline) noexcept;

    private:
        /***
         * @brief locate registered index of `fd`, or return `size_` if absent
         */
        [[nodiscard]] std::size_t findIndex(int fd) const noexcept;

        /***
         * @brief unified non-blocking, infinite, and deadline-bounded `ppoll` wait path
         */
        [[nodiscard]] WaitResult waitInternal(
            bool block,
            const MonotonicTimePoint* deadline
        ) noexcept;

        /***
         * @brief active `pollfd` entries passed directly to `ppoll(2)`
         */
        std::array<struct pollfd, MaxEntries> pollfds_ {};

        /***
         * @brief caller tags aligned index-for-index with `pollfds_`
         */
        std::array<std::uint64_t, MaxEntries> tags_ {};

        /***
         * @brief decoupled snapshot buffer backing `WaitResult::events`
         */
        std::array<ReadyEvent, MaxEntries> ready_ {};

        /***
         * @brief number of active registrations in `[0, MaxEntries]`
         */
        std::size_t size_ { 0 };
    };

} // namespace osal

using osal::Event;
using osal::EventMask;
using osal::EventMode;
using osal::EventTransferHeader;
using osal::ReadyEvent;
using osal::WaitResult;
using osal::WaitSet;
using osal::WaitStatus;
} // namespace mar

#include "miniawarch/impl/osal/event_impl.hpp"

#endif //! OSAL__EVENT_HPP
