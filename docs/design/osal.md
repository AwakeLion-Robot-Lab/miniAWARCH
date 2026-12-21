# OSAL and HAL Layer Design (`miniawarch-al`)

[English](osal.md) | [简体中文](osal.zh_CN.md) | [Design Index](README.md)

## Terminology

- **OSAL**: Operating System Abstraction Layer wrapping Linux POSIX system calls behind type-safe, RAII C++20 interfaces.
- **OFD Lock**: Linux Open File Description byte-range lock (`F_OFD_SETLK`), owned by an individual open file description and released by the kernel on process termination.
- **Monotonic Clock**: `CLOCK_MONOTONIC`, a non-decreasing clock unaffected by NTP or manual wall-clock adjustments.
- **Startup Handshake**: Zero-heap synchronization inside `Thread` construction guaranteeing kernel `tid`, name, scheduling policy, CPU affinity, and stack prefaulting complete before the constructor returns.
- **WaitSet**: Fixed-capacity, zero-allocation `ppoll(2)` multiplexer watching both `Event` objects and raw Linux file descriptors.

## Overview

`miniawarch-al` sits at the bottom of `miniAWARCH` with zero dependencies on higher layers. It provides four implemented Linux OSAL modules — shared memory ([shm.hpp](../../include/miniawarch/osal/shm.hpp)), clocks and periodic waiting ([time.hpp](../../include/miniawarch/osal/time.hpp)), event notification and multiplexing ([event.hpp](../../include/miniawarch/osal/event.hpp)), and real-time threads ([thread.hpp](../../include/miniawarch/osal/thread.hpp)) — plus the planned Phase 3 generic Linux HAL (`gpio`, `pwm`, `spi`, `uart`).

## Design Thinking

### Shared memory (`osal/shm`): broker-free naming and crash recovery

Independent Linux processes need to map the same physical RAM pages directly in user space with no central broker daemon and clean recovery after a `SIGKILL`.

A first instinct is `memfd_create(2)`: the kernel frees memory automatically on exit and supports size sealing (`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`). Follow that choice one step further and a wall appears: `memfd_create` has no global kernel name table, so unrelated processes would need a broker daemon or dedicated `AF_UNIX` + `SCM_RIGHTS` listener threads just to discover each other.

`SHM<SHMType>` resolves both needs by matching each backing mode to its strength:

- `SHMType::Normal` uses POSIX `shm_open()` under `/dev/shm/aw_<name>` paired with `SHMOpenMode` (`CreateExclusive`, `CreateOrRecover`, `OpenExisting`) and an owner-only non-blocking `flock`. When a publisher crashes and restarts with `CreateOrRecover`, acquiring `flock` succeeds immediately, unlinking and recreating the named object while POSIX keeps existing subscriber mappings attached to the old pages safely. Subscribers open with `OpenExisting` and never hold `flock`, so live readers never block publisher recovery.
- `SHMType::Anonymous` uses size-sealed `memfd_create()` for parent-child `fork()` sharing.
- `SHMType::Persistent` maps regular disk files retained across reboots.
- `SharedObjectIdentity` (`getId()`, `probeId()`) exposes kernel `(st_dev, st_ino)` identity, while `tryLockRange()` / `unlockRange()` / `isRangeLocked()` expose Linux OFD byte locks so `comm/ipc` can detect replaced publishers and dead subscribers reliably.

### Clocks and periodic waiting (`osal/time`): isolated domains and O(1) phase grids

Real-time control loops hit three quiet bugs when using raw POSIX timers or mixed `std::chrono` calls: NTP adjustments jump `CLOCK_REALTIME` across control intervals, signed 64-bit nanosecond differences wrap on extreme values, and naive relative sleeps (`sleep_for`) accumulate drift while `EINTR` wakes them early.

`osal/time` prevents all three structurally:

- `TimePointBase<Derived>` splits `MonotonicTimePoint` (`CLOCK_MONOTONIC`) and `RealtimeTimePoint` (`CLOCK_REALTIME`) into separate 8-byte types so cross-domain subtraction or comparison fails at compile time.
- 8-byte `Duration` saturates at `int64_t` bounds on addition, subtraction, scaling, and negation; `nsToTimespec()` and `timespecToNs()` normalize negative timestamps to round-trip across 64-bit extremes without overflow.
- `sleepUntil()` uses `clock_nanosleep` with `TIMER_ABSTIME` and retries `EINTR`; `PeriodicTimer` locks wakeups to integer multiples of the period, advances past overruns in O(1), and reports expected time, actual time, jitter (`TickInfo::jitter()`), and `missed_ticks` so upper layers decide how to react. All time accessors preserve familiar `std::chrono`-style naming (`nanoseconds()`, `milliseconds()`, `elapsed()`).

### Events and multiplexing (`osal/event`): signal safety and explicit descriptor modes

A robotics executor needs to wake on both software signals (including POSIX signal handlers) and raw Linux file descriptors (CAN sockets, serial ports, `timerfd`) without allocating memory in the wait loop.

Linux `eventfd` fits the wakeup role cleanly because it is a lightweight 8-byte kernel counter compatible with `ppoll(2)`. One subtle kernel detail shaped the API: `EFD_SEMAPHORE` mode is fixed at `eventfd(2)` creation and cannot be queried afterward via `fcntl(2)`. Wrapping a raw descriptor blindly could misinterpret coalescing vs semaphore reads. Therefore `Event::adoptFd(fd, mode)` requires an explicit `EventMode` (enforcing `O_NONBLOCK` and `FD_CLOEXEC`), `duplicate()` preserves `getMode()` within a process (`F_DUPFD_CLOEXEC`), and `sendTo()` / `receiveFrom()` transfer an 8-byte validated `EventTransferHeader` (`"MWEV"`) alongside `SCM_RIGHTS` (`MSG_NOSIGNAL`, `MSG_CMSG_CLOEXEC`) so cross-process mode mismatches fail immediately.

To keep signal handlers safe, `Event::notify()` retries `EINTR` and saves and restores `errno` around `write(2)`. For multiplexing, `WaitSet<MaxEntries>` stores `pollfd` entries, caller tags, and a decoupled `ReadyEvent` snapshot buffer inline (`std::array`), allowing callbacks to add, modify, or remove descriptors safely while iterating `WaitResult::events`.

### Threads and real-time scheduling (`osal/thread`): zero-heap startup and `mlockall` bounds

Spawning a real-time thread with `std::thread` and configuring scheduling inside the thread body hits three immediate hazards on embedded Linux:

1. **8 MB default thread memory reservation**: glibc allocates an 8 MB thread stack by default. Calling `mlockall(MCL_CURRENT | MCL_FUTURE)` pins that full reservation per thread into scarce board RAM.
2. **Startup race and page faults**: returning from the constructor before the new thread sets its name, scheduling policy, CPU affinity, and stack pages lets callers inspect an unconfigured `tid` or enter a real-time loop before pages are faulted in.
3. **Priority leak across `fork()`**: a `SCHED_FIFO` or `SCHED_RR` thread calling `fork()` passes its real-time policy to child processes unless `SCHED_RESET_ON_FORK` is set.

`osal::Thread` addresses all three before the constructor returns: `ThreadConfig::validate()` checks every parameter upfront, `pthread_attr_setstacksize` bounds the thread memory reservation to page-aligned `stack_size` (default `512 KiB`, checked against `Thread::getMinStackSize()`), real-time policies (`SchedPolicy::Fifo`, `SchedPolicy::RR`) automatically add `SCHED_RESET_ON_FORK`, and a zero-heap startup handshake waits until kernel `tid` capture, `pthread_setname_np`, scheduling/nice setup, `CPUSet` affinity pinning, and optional `prefault_bytes` touch-in succeed (propagating any failure back to the constructor). Destroying a joinable `Thread` joins automatically (calling `std::terminate()` on self-destruction). `this_thread` helpers and `lockProcessMemory()`/`unlockProcessMemory()` provide the same deterministic setup and `getPageFaultsNum()` diagnostics to `main()` and external threads.

## Requirements and Real-Time Boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-RT-04`, `R-RT-07`, `R-OSAL-01` through `R-OSAL-05`.

- **Hot path (`noexcept`, lock-free, zero heap)**: `Duration` and time-point arithmetic, `sleepUntil()`, `sleepFor()`, `spinUntil()`, `PeriodicTimer::wait()`, `Stopwatch::elapsed()`/`lap()`, `Event::notify()`/`tryWait()`/`wait()`/`waitFor()`/`waitUntil()`/`reset()`, `WaitSet` registration and wait methods, `CPUSet` queries, `this_thread::getTid()`/`getCurrentCpu()`/`getPageFaultsNum()`/`yield()`, and `SHM` OFD range locks.
- **Cold path (fail-fast)**: `SHM` construction and `probeId()`/`tryOpenExisting()`, `Event` construction/`duplicate()`/`adoptFd()`/`sendTo()`/`receiveFrom()`, `Thread` construction/`join()`, `ThreadConfig::validate()`, `this_thread::setConfig()`/`getConfig()`, and `lockProcessMemory()`/`unlockProcessMemory()` validate arguments and throw typed `std::invalid_argument`, `std::out_of_range`, `std::logic_error`, `std::runtime_error`, or `std::system_error`.

## Use Cases

### Use Case 1: Hard real-time 1 kHz control thread with zero page faults

- **As a** robotics control engineer deploying on an ARM64 `PREEMPT_RT` board
- **I want** a dedicated `SCHED_FIFO` thread pinned to CPU 2 with a 512 KiB memory reservation, pre-touched pages, and a phase-locked 1 ms timer
- **So that** the control loop wakes predictably with zero page faults after initialization
- **Given** a process with `rtprio` and `memlock` permissions configured per [DEV_SETUP.md](../DEV_SETUP.md)
- **When** the app calls `lockProcessMemory()`, spawns `osal::Thread` with `ThreadConfig`, and loops on `PeriodicTimer::fromFrequency(1000.0)`
- **Then** the thread starts fully configured, `this_thread::getPageFaultsNum()` remains steady during control ticks, and `TickInfo::jitter()` exposes exact wakeup deviation

### Use Case 2: Single-thread multiplexer waking on software events and peripheral fds

- **As a** driver developer integrating a CAN socket with a shutdown signal
- **I want** one zero-allocation `WaitSet` waiting on both an `osal::Event` and the raw socket descriptor until a monotonic deadline
- **So that** one thread handles I/O readiness, timeouts, and async-signal wakeups cleanly
- **Given** a `WaitSet<8>` registering an `Event` and a non-blocking socket fd
- **When** a signal handler calls `event.notify()` or a CAN frame arrives before the deadline
- **Then** `waitUntil(deadline)` returns `WaitStatus::Ready` with a snapshot slice in `WaitResult::events`

## Usage and Public API

Headers:
- [shm.hpp](../../include/miniawarch/osal/shm.hpp) and [shm_impl.hpp](../../include/miniawarch/impl/osal/shm_impl.hpp)
- [time.hpp](../../include/miniawarch/osal/time.hpp) and [time_impl.hpp](../../include/miniawarch/impl/osal/time_impl.hpp)
- [event.hpp](../../include/miniawarch/osal/event.hpp) and [event_impl.hpp](../../include/miniawarch/impl/osal/event_impl.hpp)
- [thread.hpp](../../include/miniawarch/osal/thread.hpp) and [thread_impl.hpp](../../include/miniawarch/impl/osal/thread_impl.hpp)

```cpp
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/thread.hpp"
#include "miniawarch/osal/time.hpp"

using namespace miniawarch::osal;

Event stop_event(EventMode::Nonblock);
ThreadConfig cfg {};
cfg.name = "ctrl_loop";
cfg.policy = SchedPolicy::Other;
cfg.affinity = CPUSet::single(0);
cfg.prefault_bytes = 64U * 1024U;

Thread worker([&stop_event]() {
    PeriodicTimer timer(Duration::fromMilliseconds(1));
    while (!stop_event.tryWait().has_value())
    {
        const TickInfo tick = timer.wait();
        const auto faults = this_thread::getPageFaultsNum();
        (void)tick;
        (void)faults;
    }
}, cfg);

stop_event.notify();
worker.join();
```

## Implementation

### Shared memory (`osal/shm`)

- `SHM<SHMType>` supports `Normal`, `Persistent`, and `Anonymous` (`memfd_create` with `F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`).
- Accessors: `getData()`, `getSize()`, `getName()`, `getFd()`, `getId()`, `isOwner()`, `isCreated()`, `isBackingUnlinked()`, `isBackingReplaced()`.
- Static non-blocking helpers: `probeId(name)` and `tryOpenExisting(name, min_size)`.
- OFD byte locks: `tryLockRange(offset, length)`, `unlockRange(offset, length)`, `isRangeLocked(offset, length)`.

### Clocks and periodic waiting (`osal/time`)

![miniAWARCH real-time clocks and periodic timer pipeline](../assets/diagrams/osal-time-pipeline.svg)

- `Duration`: signed 64-bit saturating nanoseconds with `fromNanoseconds()` / `fromMicroseconds()` / `fromMilliseconds()` / `fromSeconds()` / `fromSecondsDouble()` / `fromFrequency()` / `fromTimespec()` and `nanoseconds()` / `microseconds()` / `milliseconds()` / `seconds()` / `toChrono()` / `toTimespec()`.
- `MonotonicTimePoint` and `RealtimeTimePoint`: 8-byte distinct domain types derived from `TimePointBase<Derived>`.
- Waiting and measurement: `sleepUntil()`, `sleepFor()`, `spinUntil()` (`yield` on ARM/AArch64, `__builtin_ia32_pause()` on x86/x86_64), `PeriodicTimer`, `TickInfo`, and `Stopwatch`.

### Event notification and wait set (`osal/event`)

- `Event`: `EventMode::Nonblock` (coalescing counter) and `EventMode::Semaphore` (`EFD_SEMAPHORE`), move-only RAII handle with `getFd()`, `getMode()`, `valid()`, `duplicate()`, `adoptFd(fd, mode)`, `sendTo()`/`receiveFrom()` (8-byte `EventTransferHeader`), `notify()`, `tryWait()`, `wait()`, `waitFor()`, `waitUntil()`, and `reset()`.
- `WaitSet<MaxEntries = 32>`: inline `pollfd`, `tags_`, and 16-byte `ReadyEvent` snapshot arrays with O(1) swap removal (`add()`, `addFd()`, `modifyFd()`, `remove()`, `removeFd()`, `clear()`, `getSize()`, `getCapacity()`), preserving kernel `POLLERR`, `POLLHUP`, and `POLLNVAL` flags verbatim.

### Threads and real-time scheduling (`osal/thread`)

- `CPUSet`: zero-heap `cpu_set_t` wrapper (`kMaxCpus`, `single()`, `add()`, `contains()`, `getCount()`, `empty()`, `getNativeHandle()`).
- `ThreadConfig`: `name` (`<= 15 B`), `policy` (`SchedPolicy::Other`, `Batch`, `Idle`, `Fifo`, `RR`), `priority`, `std::optional<int> nice`, `std::optional<CPUSet> affinity`, `stack_size` (default `512 KiB`), `prefault_bytes` (`kPrefaultGuardMargin = 64 KiB`), `getMinPriority()`, `getMaxPriority()`, and `validate()`.
- `Thread`: zero-heap startup handshake supporting `Thread(fn, config)` and variadic `Thread(fn, args..., [config])`, auto-joining `~Thread()`, `join()`, `swap()`, `joinable()`, `getTid()`, `getNativeHandle()`, `getMinStackSize()`, and `getHardwareConcurrency()`.
- `this_thread` and process memory locking: `setConfig()`, `getConfig()`, `getTid()`, `getCurrentCpu()` (`int`, `-1` on error), `getPageFaultsNum()` (`PageFaultStats`), `yield()`, `lockProcessMemory(flags)`, and `unlockProcessMemory()`.

### Planned Linux HAL modules (Phase 3)

Generic Linux peripheral abstractions under `include/miniawarch/hal/` (`gpio.hpp`, `pwm.hpp`, `spi.hpp`, `uart.hpp`) are scheduled for Phase 3 alongside ARM64 Cortex-A board validation.

## Verification

Covered by [test_shm.cpp](../../test/test_shm.cpp), [test_time.cpp](../../test/test_time.cpp), [test_event.cpp](../../test/test_event.cpp), and [test_thread.cpp](../../test/test_thread.cpp):

- `SHM`: all three backing modes, `SHMOpenMode`, active-owner `EWOULDBLOCK`, `fork()` sharing, OFD range locks, and `SIGKILL` recovery with old-mapping retention.
- `Time`: saturation, floating-point bounds, compile-time domain isolation, extreme `timespec` round-trips, `EINTR` retry, `PeriodicTimer` phase grid and overrun skip, and `Stopwatch`.
- `Event` & `WaitSet`: coalescing and semaphore modes, `duplicate()`, `adoptFd()`, cross-process `SCM_RIGHTS` with `EventTransferHeader` validation, signal-safe `notify()`, monotonic timed waits, and `WaitSet` mutation during iteration.
- `Thread`: `CPUSet`, `ThreadConfig` validation and kernel bounds, zero-heap handshake, move/swap and auto-join semantics, variadic forwarding with optional trailing `ThreadConfig`, scheduling policies with `SCHED_RESET_ON_FORK`, CPU affinity pinning, `this_thread` introspection and `PageFaultStats`, and `lockProcessMemory()`/`unlockProcessMemory()`.
