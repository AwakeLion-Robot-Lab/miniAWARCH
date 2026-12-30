# OSAL and HAL layer design (`miniawarch-al`)

English | [简体中文](osal.zh_CN.md) | [Design Index](README.md)

## Terminology

- **OSAL**: Operating System Abstraction Layer wrapping Linux POSIX system calls behind type-safe, RAII C++20 interfaces.
- **OFD Lock**: Linux Open File Description byte-range lock (`F_OFD_SETLK` / `F_OFD_SETLKW`), owned by an individual open file description and released by the kernel on process termination.
- **Monotonic Clock**: `CLOCK_MONOTONIC`, a non-decreasing clock unaffected by NTP or manual wall-clock adjustments.
- **Startup Handshake**: Zero-heap synchronization inside `Thread` construction guaranteeing kernel `tid`, name, scheduling policy, CPU affinity, and stack prefaulting complete before the constructor returns.
- **WaitSet**: Fixed-capacity, zero-allocation `ppoll(2)` multiplexer watching both `Event` objects and raw Linux file descriptors.
- **HAL**: Hardware Abstraction Layer wrapping standard Linux kernel peripheral uAPIs (`termios2`, GPIO character device v2, `spidev`, and PWM sysfs) behind move-only, zero-dependency RAII C++20 handles.

## Overview

`miniawarch-al` sits at the bottom of `miniAWARCH` with zero dependencies on higher layers. It provides four Linux OSAL modules under `mar::osal` (shared memory [shm.hpp](../../include/miniawarch/osal/shm.hpp), clocks and periodic waiting [time.hpp](../../include/miniawarch/osal/time.hpp), event notification and multiplexing [event.hpp](../../include/miniawarch/osal/event.hpp), and real-time threads [thread.hpp](../../include/miniawarch/osal/thread.hpp)) and four generic Linux HAL peripheral modules under `mar::hal` (serial ports [uart.hpp](../../include/miniawarch/hal/uart.hpp), character-device v2 GPIO [gpio.hpp](../../include/miniawarch/hal/gpio.hpp), `spidev` bus access [spi.hpp](../../include/miniawarch/hal/spi.hpp), and sysfs PWM [pwm.hpp](../../include/miniawarch/hal/pwm.hpp)), all re-exported one hop into `mar::` (`mar::this_thread` aliases `mar::osal::this_thread`) and aggregated by [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp). Phase 4 adds `osal/rpmsg` inter-processor endpoints.

## Design thinking

### Shared memory (`osal/shm`): broker-free naming and crash recovery

Independent Linux processes need to map the same physical RAM pages directly in user space with no central broker daemon and clean recovery after a `SIGKILL`.

A first instinct is `memfd_create(2)`: the kernel frees memory automatically on exit and supports size sealing (`F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`). Follow that choice one step further and a wall appears: `memfd_create` has no global kernel name table, so unrelated processes would need a broker daemon or dedicated `AF_UNIX` + `SCM_RIGHTS` listener threads just to discover each other.

`SHM<SHMType>` resolves both needs by matching each backing mode to its strength:

- `SHMType::Normal` uses POSIX `shm_open()` under `/dev/shm/aw_<name>` paired with `SHMOpenMode` (`CreateExclusive`, `CreateOrRecover`, `OpenExisting`) and an owner-only non-blocking `flock`. When a publisher crashes and restarts with `CreateOrRecover`, acquiring `flock` succeeds immediately, unlinking and recreating the named object while POSIX keeps existing subscriber mappings attached to the old pages safely. Subscribers open with `OpenExisting` and never hold `flock`, so live readers never block publisher recovery.
- `SHMType::Anonymous` uses size-sealed `memfd_create()` for parent-child `fork()` sharing.
- `SHMType::Persistent` maps regular disk files retained across reboots.
- `SharedObjectIdentity` (`getID()`) exposes kernel `(st_dev, st_ino)` identity, while `lockRange()` / `tryLockRange()` / `unlockRange()` / `isRangeLocked()` expose Linux OFD byte locks so `comm/ipc` and `comm/blackboard` can detect replaced owners, serialize writes, and reclaim dead subscribers reliably.

### Clocks and periodic waiting (`osal/time`): isolated domains and O(1) phase grids

Real-time control loops hit three quiet bugs when using raw POSIX timers or mixed `std::chrono` calls: NTP adjustments jump `CLOCK_REALTIME` across control intervals, signed 64-bit nanosecond differences wrap on extreme values, and naive relative sleeps (`sleep_for`) accumulate drift while `EINTR` wakes them early.

`osal/time` prevents all three structurally:

- `BaseTimePoint<Derived>` splits `MonotonicTimePoint` (`CLOCK_MONOTONIC`) and `RealtimeTimePoint` (`CLOCK_REALTIME`) into separate 8-byte types so cross-domain subtraction or comparison fails at compile time.
- 8-byte `Duration` saturates at `int64_t` bounds on addition, subtraction, scaling, and negation; `nsToTimespec()` and `timespecToNs()` normalize negative timestamps to round-trip across 64-bit extremes without overflow and clamp `tv_sec` safely on 32-bit `time_t` targets.
- `sleepUntil()` uses `clock_nanosleep` with `TIMER_ABSTIME` and retries `EINTR`; `PeriodicTimer` locks wakeups to integer multiples of the period, advances past overruns in O(1), and reports expected time, actual time, jitter (`TickInfo::jitter()`), and `missed_ticks` so upper layers decide how to react. All time accessors preserve familiar `std::chrono`-style naming (`nanoseconds()`, `milliseconds()`, `elapsed()`).

### Events and multiplexing (`osal/event`): signal safety and explicit descriptor modes

A robotics executor needs to wake on both software signals (including POSIX signal handlers) and raw Linux file descriptors (CAN sockets, serial ports, `timerfd`) without allocating memory in the wait loop.

Linux `eventfd` fits the wakeup role because it is a lightweight 8-byte kernel counter compatible with `ppoll(2)`. One kernel detail shapes the API: `EFD_SEMAPHORE` mode is fixed at `eventfd(2)` creation and cannot be queried afterward via `fcntl(2)`. Wrapping a raw descriptor blindly could mix coalescing and semaphore reads. `Event::adoptFD(fd, mode)` therefore requires an explicit `EventMode` and enforces `O_NONBLOCK` and `FD_CLOEXEC`. Within one process, `duplicate()` preserves `getMode()` via `F_DUPFD_CLOEXEC`. Across processes, `sendTo()` and `receiveFrom()` pass an 8-byte validated `EventTransferHeader` (`"MWEV"`) alongside `SCM_RIGHTS` (`MSG_NOSIGNAL`, `MSG_CMSG_CLOEXEC`) so mode mismatches fail immediately.

To keep signal handlers safe, `Event::notify()` retries `EINTR` and saves and restores `errno` around `write(2)`. For multiplexing, `WaitSet<MaxEntries>` stores `pollfd` entries, caller tags, and a decoupled `ReadyEvent` snapshot buffer inline (`std::array`), allowing callbacks to add, modify, or remove descriptors safely while iterating `WaitResult::events`.

### Threads and real-time scheduling (`osal/thread`): zero-heap startup and `mlockall` bounds

Spawning a real-time thread with `std::thread` and configuring scheduling inside the thread body hits three immediate hazards on embedded Linux:

1. **8 MB default thread memory reservation**: glibc allocates an 8 MB thread stack by default. Calling `mlockall(MCL_CURRENT | MCL_FUTURE)` pins that full reservation per thread into scarce board RAM.
2. **Startup race and page faults**: returning from the constructor before the new thread sets its name, scheduling policy, CPU affinity, and stack pages lets callers inspect an unconfigured `tid` or enter a real-time loop before pages are faulted in.
3. **Priority leak across `fork()`**: a `SCHED_FIFO` or `SCHED_RR` thread calling `fork()` passes its real-time policy to child processes unless `SCHED_RESET_ON_FORK` is set.

`osal::Thread` addresses all three before the constructor returns:

- `ThreadOption::validate()` checks every parameter upfront, and `pthread_attr_setstacksize` bounds the thread memory reservation to page-aligned `stack_size` (default `512 KiB`, checked against `Thread::getMinStackSize()`).
- Real-time policies (`SchedPolicy::FIFO`, `SchedPolicy::RR`) automatically add `SCHED_RESET_ON_FORK`.
- A zero-heap startup handshake waits until kernel `tid` capture, `pthread_setname_np`, scheduling and nice setup, `CPUSet` affinity pinning, and optional `prefault_bytes` touch-in succeed, propagating any failure back to the constructor.

Destroying a joinable `Thread` joins automatically and calls `std::terminate()` on self-destruction. `this_thread` helpers and `lockProcessMemory()`/`unlockProcessMemory()` provide the same deterministic setup and `getPageFaultsNum()` diagnostics to `main()` and external threads.

### Generic Linux peripherals (`hal/`): zero external dependencies and descriptor-first hot paths

Embedded Linux robotics code talks to four generic peripheral classes on almost every board: high-rate binary serial links (`UART`), digital lines and interrupts (`GPIO`), synchronous sensor/actuator buses (`SPI`), and timer channels (`PWM`). Keeping all four inside `miniawarch-al` with zero external library dependencies simplifies cross-compilation and exposes real Linux descriptors directly to `osal::WaitSet` and `core::Executor::addFDTrigger()`.

Four Linux kernel details shape the implementation of `hal/`:

1. **Arbitrary baud rates and glibc `<termios.h>` coexistence (`hal/uart`)**: High-speed MCU and IMU links commonly run at non-standard rates such as `1 Mbps`, `2 Mbps`, or `3 Mbps` that POSIX `cfsetispeed()` cannot express. Linux exposes arbitrary baud rates through `TCGETS2`/`TCSETS2` (`BOTHER`) in `<asm/termbits.h>`, whose `struct termios` (`NCCS == 19`) collides with glibc `<termios.h>` (`NCCS == 32`) inside header-only builds. `impl/hal/uart_impl.hpp` defines a `static_assert`-verified 44-byte `kernel_termios2_t` ABI mirror so callers can include `<termios.h>` or `<pty.h>` in any order. Line configuration sets raw binary mode, `VMIN = 1` / `VTIME = 0` so non-blocking `O_NONBLOCK` reads distinguish empty buffers (`EAGAIN` -> `UARTStatus::WouldBlock`) from peer/USB disconnects (`0` / `EIO` / `ENODEV` -> `UARTStatus::Disconnected`), defaults `hw_flow_control = false` for USB-UART bridges without RTS/CTS wiring, acquires `TIOCEXCL` by default, and resolves USB CDC/UART nodes by VID/PID and optional serial string directly from `/sys/class/tty`.
2. **Direct GPIO character device v2 uAPI (`hal/gpio`)**: Linux deprecated `/sys/class/gpio` in favor of `/dev/gpiochip*` character devices (`<linux/gpio.h>` v2). Calling `GPIO_V2_GET_LINE_IOCTL`, `GPIO_V2_LINE_GET_VALUES_IOCTL`, `GPIO_V2_LINE_SET_VALUES_IOCTL`, and `GPIO_V2_LINE_SET_CONFIG_IOCTL` directly handles atomic up-to-64-line bitmasks, hardware/kernel debounce, bias, drive, active-low flags, and `CLOCK_MONOTONIC` edge-event timestamps while releasing line ownership automatically in the kernel if the process terminates. Setting `O_NONBLOCK | FD_CLOEXEC` on `req.fd` lets `GPIO::getFD()` plug directly into `WaitSet` and `Executor::addFDTrigger()`.
3. **Standard-C++ `spidev` batching (`hal/spi`)**: Linux's `SPI_IOC_MESSAGE(N)` macro expands to `_IOW(..., char[SPI_MSGSIZE(N)])`, which becomes a non-standard VLA when `N` is a runtime batch count under `-pedantic-errors`. `impl/hal/spi_impl.hpp` computes the exact ioctl number via `_IOC(_IOC_WRITE, SPI_IOC_MAGIC, 0U, count * sizeof(struct spi_ioc_transfer))`, verifies it against `SPI_IOC_MESSAGE(1)` and `SPI_IOC_MESSAGE(2)` via `static_assert`, and stages up to `kMaxBatchTransfers = 16` segments in inline stack storage with zero heap allocations.
4. **Pre-opened sysfs descriptors and safe ordering (`hal/pwm`)**: Linux `pwm` still operates through `/sys/class/pwm/pwmchip<N>/pwm<M>`. Opening and closing sysfs files on every control tick adds avoidable syscall and path-lookup latency, and kernel `drivers/pwm/core.c` / `sysfs.c` rejects `enable` or `duty_cycle` writes while a freshly exported channel has `period == 0` (`EINVAL`), rejects polarity changes while enabled (`EBUSY`), rejects setting `period < active duty_cycle` (`EINVAL`), and creates attribute files asynchronously with `udev` permissions after `export`. `PWM::open()` exports idempotently, waits until `period`/`duty_cycle`/`enable` become readable and writable, inspects current state to disable or clear duty only when an active `period > 0` already exists, writes `period` -> `polarity` -> `duty_cycle` -> `enable` in kernel-safe order (rolling back newly exported channels if initialization fails), and caches persistent descriptors. Hot-path updates format integers with `std::to_chars()` into stack buffers and issue `pwrite(2)` at offset `0`; `setPeriodAndDuty()` writes `duty_cycle` first when shrinking period and `period` first when growing period; `disable_on_close = true` zeroes duty and disables output on teardown.

## Requirements and real-time boundaries

Linked to [PRD.md](../PRD.md): `R-RT-01`, `R-RT-04`, `R-RT-07`, `R-OSAL-01` through `R-OSAL-06`.

- **Hot path (`noexcept`, lock-free, zero heap)**: `Duration` and time-point arithmetic, `sleepUntil()`, `sleepFor()`, `spinUntil()`, `PeriodicTimer::wait()`, `Stopwatch::elapsed()`/`lap()`, `Event::notify()`/`tryWait()`/`wait()`/`waitFor()`/`waitUntil()`/`reset()`, `WaitSet` registration and wait methods, `CPUSet` queries, `this_thread::getTID()`/`getCurrentCPU()`/`getPageFaultsNum()`/`yield()`, non-blocking `SHM` OFD range locks (`tryLockRange()`, `unlockRange()`, `isRangeLocked()`), `UART::readSome()`/`writeSome()`/`flush()`/`getReadableBytes()`, `GPIO::getValues()`/`setValues()`/`getValue()`/`setValue()`/`readEvent()`/`readEvents()`, `SPI::transfer()`/`transferBatch()`/`write()`/`read()`/`writeThenRead()`, and `PWM::setPeriod()`/`setDutyCycle()`/`setDutyRatio()`/`setPeriodAndDuty()`/`setEnabled()`/`setPolarity()`/`getPeriod()`/`getDutyCycle()`/`isEnabled()`/`getPolarity()`.
- **Cold path (fail-fast)**: `SHM` construction, `lockRange()`, and `tryOpenExisting()`, `Event` construction/`duplicate()`/`adoptFD()`/`sendTo()`/`receiveFrom()`, `Thread` construction/`join()`, `ThreadOption::validate()`, `this_thread::setOption()`/`getOption()`, `lockProcessMemory()`/`unlockProcessMemory()`, `UART`/`GPIO`/`SPI`/`PWM` constructors, `open()`, option `validate()`, `UART::setOption()`/`setBaudRate()`/`getBaudRate()`, `resolveUSBTTY()`, `GPIO::setConfig()`, `queryGPIOChipInfo()`/`queryGPIOLineInfo()`/`findGPIOLineByName()`, and `SPI::setOption()`/`getOption()`/`setMaxSpeedHz()` validate arguments and throw typed `std::invalid_argument`, `std::out_of_range`, `std::logic_error`, `std::runtime_error`, or `std::system_error` (`tryOpen()` provides non-throwing retry variants returning POSIX `errno`).

## Use cases

| Scenario | Setup | Trigger | Expected behavior |
| --- | --- | --- | --- |
| Hard real-time 1 kHz control thread | Process configured with `rtprio` and `memlock` permissions per [DEV_SETUP.md](../DEV_SETUP.md); calls `lockProcessMemory()` and spawns a CPU-pinned `SCHED_FIFO` `osal::Thread` (`512 KiB` stack, prefaulted). | Thread loops on `PeriodicTimer::fromFrequency(1000.0)`. | Thread starts fully configured, `this_thread::getPageFaultsNum()` stays steady during control ticks, and `TickInfo::jitter()` exposes exact wakeup deviation. |
| Single-thread event and peripheral fd multiplexer | `WaitSet<8>` or `Executor::addFDTrigger()` registers an `osal::Event`, a `mar::UART` at `2 Mbps`, and an edge-triggered `mar::GPIO`. | A signal handler calls `event.notify()`, serial bytes arrive, or a hardware edge occurs before `deadline`. | `waitUntil(deadline)` returns `WaitStatus::Ready` and non-blocking `readSome()` / `readEvents()` drain data with zero heap allocations. |

## Usage and public API

Headers:
- [miniawarch.hpp](../../include/miniawarch/miniawarch.hpp) (unified umbrella facade)
- [shm.hpp](../../include/miniawarch/osal/shm.hpp) and [shm_impl.hpp](../../include/miniawarch/impl/osal/shm_impl.hpp)
- [time.hpp](../../include/miniawarch/osal/time.hpp) and [time_impl.hpp](../../include/miniawarch/impl/osal/time_impl.hpp)
- [event.hpp](../../include/miniawarch/osal/event.hpp) and [event_impl.hpp](../../include/miniawarch/impl/osal/event_impl.hpp)
- [thread.hpp](../../include/miniawarch/osal/thread.hpp) and [thread_impl.hpp](../../include/miniawarch/impl/osal/thread_impl.hpp)
- [uart.hpp](../../include/miniawarch/hal/uart.hpp) and [uart_impl.hpp](../../include/miniawarch/impl/hal/uart_impl.hpp)
- [gpio.hpp](../../include/miniawarch/hal/gpio.hpp) and [gpio_impl.hpp](../../include/miniawarch/impl/hal/gpio_impl.hpp)
- [spi.hpp](../../include/miniawarch/hal/spi.hpp) and [spi_impl.hpp](../../include/miniawarch/impl/hal/spi_impl.hpp)
- [pwm.hpp](../../include/miniawarch/hal/pwm.hpp) and [pwm_impl.hpp](../../include/miniawarch/impl/hal/pwm_impl.hpp)

```cpp
#include "miniawarch/miniawarch.hpp"

mar::Event stop_event(mar::EventMode::Nonblock);
mar::ThreadOption opt {};
opt.name = "ctrl_loop";
opt.policy = mar::SchedPolicy::Other;
opt.affinity = mar::CPUSet::single(0);
opt.prefault_bytes = 64U * 1024U;

mar::Thread worker([&stop_event]() {
    mar::PeriodicTimer timer(mar::Duration::fromMilliseconds(1));
    while (!stop_event.tryWait().has_value())
    {
        const mar::TickInfo tick = timer.wait();
        const auto faults = mar::this_thread::getPageFaultsNum();
        (void)tick;
        (void)faults;
    }
}, opt);

stop_event.notify();
worker.join();
```

## Implementation

### Shared memory (`osal/shm`)

- `SHM<SHMType>` supports `Normal`, `Persistent`, and `Anonymous` (`memfd_create` with `F_SEAL_SHRINK | F_SEAL_GROW | F_SEAL_SEAL`). Constructors validate `SHMOpenMode` with `std::invalid_argument`, retry `EINTR` on `shm_open()`, `open()`, and `ftruncate()`, and guard `off_t`/`std::size_t` conversions with `std::cmp_greater`.
- Accessors: `getData()`, `getSize()`, `getName()`, `getFD()`, `getID()`, `isOwner()`, `isCreated()`, `isBackingUnlinked()`, `isBackingReplaced()`.
- Static non-blocking helper: `tryOpenExisting(name, min_size)`.
- OFD byte locks: `lockRange(offset, length)` (`F_OFD_SETLKW`), `tryLockRange(offset, length)` (`F_OFD_SETLK`), `unlockRange(offset, length)`, `isRangeLocked(offset, length)`.

### Clocks and periodic waiting (`osal/time`)

![miniAWARCH real-time clocks and periodic timer pipeline](../assets/diagrams/osal-time-pipeline.svg)

- `Duration`: signed 64-bit saturating nanoseconds with `std::chrono::duration` conversion, `fromNanoseconds()` / `fromMicroseconds()` / `fromMilliseconds()` / `fromSeconds()` / `fromSecondsDouble()` / `fromFrequency()` / `fromTimespec()`, and `nanoseconds()` / `microseconds()` / `milliseconds()` / `seconds()` / `toChrono()` / `toTimespec()`.
- `MonotonicTimePoint` and `RealtimeTimePoint`: 8-byte distinct domain types derived from `BaseTimePoint<Derived>` (`epoch()`, `min()`, `max()`, `fromNanoseconds()`, `fromTimespec()`, `nanoseconds()`, `sinceEpoch()`, `toTimespec()`, `now()`).
- Waiting and measurement: `sleepUntil()`, `sleepFor()`, `spinUntil()` (`yield` on ARM/AArch64, `__builtin_ia32_pause()` on x86/x86_64), `PeriodicTimer` (catching up post-sleep preemption overruns), `TickInfo`, and `Stopwatch`.

### Event notification and wait set (`osal/event`)

- `Event`: `EventMode::Nonblock` (coalescing counter) and `EventMode::Semaphore` (`EFD_SEMAPHORE`), move-only RAII handle with `getFD()`, `getMode()`, `valid()`, `duplicate()`, `adoptFD(fd, mode)`, `sendTo()`/`receiveFrom()` (8-byte `EventTransferHeader`), `notify()`, `tryWait()`, `wait()`, `waitFor()`, `waitUntil()`, and `reset()`.
- `WaitSet<MaxEntries = 32>`: inline `pollfd`, `tags_`, and 16-byte `ReadyEvent` snapshot arrays with O(1) swap removal (`add()`, `addFD()`, `modifyFD()`, `remove()`, `removeFD()`, `clear()`, `getSize()`, `getCapacity()`) and O(1) slot muting (`setFDEnabled()`, `setEventEnabled()`, `isFDEnabled()`, encoding muted descriptors via POSIX `~fd` so `ppoll(2)` skips them without losing registration), returning `WaitResult { status, events, error_code }` while preserving kernel `POLLERR`, `POLLHUP`, and `POLLNVAL` flags verbatim.

### Threads and real-time scheduling (`osal/thread`)

- `CPUSet`: zero-heap `cpu_set_t` wrapper (`kMaxCPUs`, `single()`, `add()`, `contains()`, `getCount()`, `empty()`, `getNativeHandle()`).
- `ThreadOption`: `name` (`<= 15 B`), `policy` (`SchedPolicy::Other`, `Batch`, `Idle`, `FIFO`, `RR`), `priority`, `std::optional<int> nice`, `std::optional<CPUSet> affinity`, `stack_size` (default `512 KiB`), `prefault_bytes` (`kPrefaultGuardMargin = 64 KiB`, validated against remaining available thread memory in `this_thread::setOption()` via `pthread_attr_getstack()` and current frame address), `getMinPriority()`, `getMaxPriority()`, and `validate()`.
- `Thread`: zero-heap startup handshake via variadic `Thread(fn, args..., [option])`, auto-joining `~Thread()`, `join()`, `swap()`, `joinable()`, `getTID()`, `getNativeHandle()`, `getMinStackSize()`, and `getHardwareConcurrency()`.
- `this_thread` and process memory locking: `setOption()`, `getOption()`, `getTID()`, `getCurrentCPU()` (`int`, `-1` on error), `getPageFaultsNum()` (`PageFaultStats`), `yield()`, `lockProcessMemory(flags)`, and `unlockProcessMemory()`.

### Generic Linux HAL (`hal/uart`, `hal/gpio`, `hal/spi`, `hal/pwm`)

- **`UART` (`hal/uart`)**: Move-only RAII non-blocking TTY (`O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC`) with `UART::Ptr`, `UARTOption` (`baud_rate`, `data_bits` 5..8, `stop_bits` 1..2, `UARTParity`, `hw_flow_control = false`, `exclusive = true`, `low_latency = true`), `TCGETS2`/`TCSETS2` arbitrary baud configuration clearing both `CBAUD` and `CIBAUD` (`setOption()`, `setBaudRate()`, `getBaudRate()`), `tryOpen()`, `readSome()`/`writeSome()` returning `UARTIOResult { bytes, UARTStatus, error_code }`, `flush(UARTFlushDirection)`, `drain()`, `getReadableBytes()`, `getFD()`, and `resolveUSBTTY(vid, pid, usb_serial, sysfs_tty_root)`.
- **`GPIO` (`hal/gpio`)**: Move-only RAII Linux GPIO v2 line request (`kMaxLines = 64`, `kMaxConsumerLength = 31`, `GPIO::Ptr`) supporting single-line and atomic multi-line `open()`/`tryOpen()`, `GPIOOption` (`GPIODirection`, `GPIOEdge`, `GPIOBias`, `GPIODrive`, `active_low`, `initial_values`, `debounce_period`, `event_buffer_size`, `consumer`), runtime `setConfig()`, zero-heap bitmask `getValues()`/`setValues()` and indexed `getValue()`/`setValue()`, non-blocking `readEvent()` and chunk-looped `readEvents()` decoding `GPIOEvent` with `osal::MonotonicTimePoint`, `getFD()`, plus `queryGPIOChipInfo()`, `queryGPIOLineInfo()`, and `findGPIOLineByName()`.
- **`SPI` (`hal/spi`)**: Move-only RAII Linux `spidev` handle (`kMaxBatchTransfers = 16`, `SPI::Ptr`) with `SPIOption` (`SPIMode::Mode0..Mode3`, `max_speed_hz`, `bits_per_word` 1..32, `SPIBitOrder`, `cs_high`, `no_cs`, `three_wire`, `loopback`), `setOption()`/`getOption()`/`setMaxSpeedHz()`, `tryOpen()`, and zero-heap `SPITransfer` execution (`transfer()`, `transferBatch()`, `write()`, `read()`, `writeThenRead()`).
- **`PWM` (`hal/pwm`)**: Move-only RAII Linux sysfs PWM handle (`PWM::Ptr`) with `PWMOption` (`period`, `duty_cycle`, `PWMPolarity`, `enabled`, `disable_on_close = true`, `unexport_on_close = false`, `sysfs_root = "/sys/class/pwm"`), idempotent `export` with readiness polling and safe init order, and persistent pre-opened fds backing zero-heap `setPeriod()`, `setDutyCycle()`, `setDutyRatio()`, `setPeriodAndDuty()`, `setEnabled()`, `setPolarity()`, `getPeriod()`, `getDutyCycle()`, `isEnabled()`, and `getPolarity()`.

### Planned modules (Phase 4)

- **Phase 4 (`osal/rpmsg.hpp`)**: Standard Linux `<linux/rpmsg.h>` endpoint wrapper supporting non-blocking inter-processor messaging and direct `WaitSet` descriptor integration.

## Verification

Covered by [test_shm.cpp](../../test/test_shm.cpp), [test_time.cpp](../../test/test_time.cpp), [test_event.cpp](../../test/test_event.cpp), [test_thread.cpp](../../test/test_thread.cpp), [test_hal.cpp](../../test/test_hal.cpp), and [test_namespace_facade.cpp](../../test/test_namespace_facade.cpp):

- `SHM`: all three backing modes, `SHMOpenMode`, active-owner `EWOULDBLOCK`, `fork()` sharing, blocking and non-blocking OFD range locks, and `SIGKILL` recovery with old-mapping retention.
- `Time`: saturation, floating-point bounds, compile-time domain isolation, extreme `timespec` round-trips, `EINTR` retry, `PeriodicTimer` phase grid and overrun skip, and `Stopwatch`.
- `Event` & `WaitSet`: coalescing and semaphore modes, `duplicate()`, `adoptFD()`, cross-process `SCM_RIGHTS` with `EventTransferHeader` validation, signal-safe `notify()`, monotonic timed waits, and `WaitSet` mutation during iteration.
- `Thread`: `CPUSet`, `ThreadOption` validation and kernel bounds, zero-heap handshake, move/swap and auto-join semantics, variadic forwarding with optional trailing `ThreadOption`, scheduling policies with `SCHED_RESET_ON_FORK`, CPU affinity pinning, `this_thread` introspection and `PageFaultStats`, and `lockProcessMemory()`/`unlockProcessMemory()`.
- `HAL`: move-only/`noexcept`/`Ptr` traits and exhaustive `toString()`; real Linux PTY (`openpty()`) `UART` round-trips across all 256 binary byte values and arbitrary `termios2` baud rates (`921.6 kbps`, `2 Mbps`, `3 Mbps`), `WouldBlock` vs peer-hangup `Disconnected`, `WaitSet` and `Executor::addFDTrigger()` wakeups, `<termios.h>` coexistence in both include orders, and real sysfs-tree `resolveUSBTTY()`; real POSIX sysfs-file `PWM` safe-ordering updates (`setPeriodAndDuty()` shrink/grow, `setDutyRatio()`), zero-period export initialization and failure rollback, `disable_on_close` policies, missing-polarity `ENOTSUP`, and concurrent `export`/`unexport` lifecycle; `GPIO` v2 config/event ABI encoding and kernel metadata/handle error paths; `SPI` mode32/transfer/VLA-free `SPI_IOC_MESSAGE(N)` encoding and handle error paths.
- **Bare-metal ARM64 HAL benchmark (`H0`–`H5`)**: verified on NVIDIA Jetson Orin Nano Super (Linux `5.15.148-tegra`, `/dev/gpiochip0`, `/dev/spidev0.0` at `10 MHz`, `/sys/class/pwm/pwmchip0/pwm0`, and `openpty`/`termios2`), confirming `0 B` hot-path heap allocations across all four HAL drivers, `ASan + LSan + UBSan` clean pass (`bench_h5_sanitizer`), `13.2×` PWM sysfs readback speedup (`1.31 µs` vs `17.3 µs`), `6.81×` SPI `16×16 B` batch speedup (`1.08 ms` vs `7.36 ms`), and `3.64×` GPIO in-place reconfigure speedup (`4.80 µs` vs `17.5 µs`); see [benchmark/README.md](../../benchmark/README.md) for full tables and reproduction steps.

![Bare-Metal ARM64 Linux HAL Benchmark](../assets/diagrams/hal-benchmark.svg)
