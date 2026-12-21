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

#ifndef OSAL__THREAD_HPP
#define OSAL__THREAD_HPP

// C++ standard library
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <tuple>
#include <type_traits>
#include <utility>

// POSIX headers
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/types.h>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief operating system abstraction layer for portable runtime primitives
 */
namespace osal {
    /***
     * @brief Linux kernel thread scheduling policy
     */
    enum class SchedPolicy : std::uint8_t {
        /***
         * @brief standard time-sharing scheduler (`SCHED_OTHER`)
         */
        Other = 0,

        /***
         * @brief batch throughput-oriented time-sharing scheduler (`SCHED_BATCH`)
         */
        Batch = 1,

        /***
         * @brief lowest-priority background scheduler (`SCHED_IDLE`)
         */
        Idle = 2,

        /***
         * @brief preemptive real-time first-in-first-out scheduler (`SCHED_FIFO`)
         */
        Fifo = 3,

        /***
         * @brief preemptive real-time round-robin scheduler (`SCHED_RR`)
         */
        RR = 4,
    };

    /***
     * @brief fixed-capacity zero-heap wrapper around Linux `cpu_set_t` for CPU affinity masks
     */
    class CPUSet {
    public:
        /***
         * @brief maximum addressable logical CPU count supported by `cpu_set_t`
         */
        static constexpr std::size_t kMaxCpus = static_cast<std::size_t>(CPU_SETSIZE);

        /***
         * @brief construct an empty CPU affinity mask
         */
        CPUSet() noexcept;

        /***
         * @brief create a CPU affinity mask containing only logical core `cpu`
         * @param cpu zero-based logical CPU index (`< kMaxCpus`)
         * @return affinity mask with `cpu` enabled
         * @throw std::out_of_range when `cpu >= kMaxCpus`
         */
        [[nodiscard]] static CPUSet single(std::size_t cpu);

        /***
         * @brief add logical core `cpu` to this affinity mask
         * @param cpu zero-based logical CPU index (`< kMaxCpus`)
         * @return reference to `*this` for chaining
         * @throw std::out_of_range when `cpu >= kMaxCpus`
         */
        CPUSet& add(std::size_t cpu);

        /***
         * @brief test whether logical core `cpu` is present in this affinity mask
         * @param cpu zero-based logical CPU index
         * @return `true` when `cpu < kMaxCpus` and the core is selected; `false` otherwise
         */
        [[nodiscard]] bool contains(std::size_t cpu) const noexcept;

        /***
         * @brief get number of logical cores selected in this affinity mask
         * @return count of enabled CPU bits
         */
        [[nodiscard]] std::size_t getCount() const noexcept;

        /***
         * @brief check whether no logical cores are selected
         * @return `true` when `getCount() == 0`
         */
        [[nodiscard]] bool empty() const noexcept;

        /***
         * @brief get read-only reference to the underlying POSIX `cpu_set_t`
         * @return const reference to native `cpu_set_t`
         */
        [[nodiscard]] const cpu_set_t& getNativeHandle() const noexcept;

        /***
         * @brief compare two CPU affinity masks for bit-exact equality
         */
        [[nodiscard]] bool operator==(const CPUSet& other) const noexcept;

    private:
        /***
         * @brief native Linux CPU mask storage
         */
        cpu_set_t set_ {};
    };

    /***
     * @brief thread startup and runtime scheduling configuration
     * @details real-time policies (`SchedPolicy::Fifo` and `SchedPolicy::RR`) automatically apply
     *          `SCHED_RESET_ON_FORK` so forked child processes revert to `SCHED_OTHER`.
     */
    struct ThreadConfig {
        /***
         * @brief maximum Linux thread name length in bytes excluding NUL terminator (`TASK_COMM_LEN
         *        - 1`)
         */
        static constexpr std::size_t kMaxNameLength = 15U;

        /***
         * @brief default thread stack size in bytes (512 KiB)
         */
        static constexpr std::size_t kDefaultStackSize = 512U * 1024U;

        /***
         * @brief minimum stack headroom reserved above `prefault_bytes` in bytes (64 KiB)
         */
        static constexpr std::size_t kPrefaultGuardMargin = 64U * 1024U;

        /***
         * @brief optional thread name visible in `/proc/<pid>/task/<tid>/comm` (0..15 bytes)
         */
        std::string name {};

        /***
         * @brief Linux scheduling policy
         */
        SchedPolicy policy { SchedPolicy::Other };

        /***
         * @brief real-time static priority (`1..99` for `Fifo`/`RR`; must be `0` otherwise)
         */
        int priority { 0 };

        /***
         * @brief optional POSIX nice value (`-20..19`, valid only for `Other` and `Batch`)
         */
        std::optional<int> nice {};

        /***
         * @brief optional non-empty CPU core affinity mask
         */
        std::optional<CPUSet> affinity {};

        /***
         * @brief requested thread stack size in bytes (`0` selects OS default)
         */
        std::size_t stack_size { kDefaultStackSize };

        /***
         * @brief stack byte depth to pre-touch before entering the user callable (`0` disables)
         */
        std::size_t prefault_bytes { 0U };

        /***
         * @brief query kernel minimum static priority for `policy`
         * @param policy scheduling policy to query
         * @return minimum priority reported by `sched_get_priority_min(2)`
         * @throw std::invalid_argument unrecognized `SchedPolicy`
         * @throw std::system_error `sched_get_priority_min(2)` failure
         */
        [[nodiscard]] static int getMinPriority(SchedPolicy policy);

        /***
         * @brief query kernel maximum static priority for `policy`
         * @param policy scheduling policy to query
         * @return maximum priority reported by `sched_get_priority_max(2)`
         * @throw std::invalid_argument unrecognized `SchedPolicy`
         * @throw std::system_error `sched_get_priority_max(2)` failure
         */
        [[nodiscard]] static int getMaxPriority(SchedPolicy policy);

        /***
         * @brief validate all configuration fields and cross-field constraints
         * @throw std::invalid_argument on invalid name, policy, priority, nice, empty affinity,
         *                              undersized stack, or excessive `prefault_bytes`
         * @throw std::system_error if kernel priority bounds cannot be queried
         */
        void validate() const;

        /***
         * @brief compare two thread configurations for equality
         */
        [[nodiscard]] bool operator==(const ThreadConfig& other) const noexcept;
    };

    /***
     * @brief per-thread cumulative page-fault counters reported by `getrusage(RUSAGE_THREAD)`
     */
    struct PageFaultStats {
        /***
         * @brief soft page faults resolved without disk I/O (`ru_minflt`)
         */
        std::int64_t minor_faults { 0 };

        /***
         * @brief hard page faults requiring backing storage I/O (`ru_majflt`)
         */
        std::int64_t major_faults { 0 };

        /***
         * @brief compare two page-fault snapshots for equality
         */
        [[nodiscard]] constexpr bool operator==(const PageFaultStats&) const noexcept = default;
    };

    /***
     * @brief lock current and/or future process address-space pages in RAM via `mlockall(2)`
     * @param flags POSIX `MCL_*` bitmask (defaults to `MCL_CURRENT | MCL_FUTURE`)
     * @throw std::invalid_argument when `flags` is zero or contains unrecognized bits
     * @throw std::system_error `mlockall(2)` failure (e.g., `EPERM` or `ENOMEM`)
     */
    void lockProcessMemory(int flags = MCL_CURRENT | MCL_FUTURE);

    /***
     * @brief unlock all locked process address-space pages via `munlockall(2)`
     * @throw std::system_error `munlockall(2)` failure
     */
    void unlockProcessMemory();

    /***
     * @brief internal implementation details
     */
    namespace details {
        template<typename Fn, typename Tuple, typename IndexSeq>
        struct is_trailing_config_call_t: std::false_type {};

        template<typename Fn, typename Tuple, std::size_t... Is>
        struct is_trailing_config_call_t<Fn, Tuple, std::index_sequence<Is...>>:
            std::bool_constant<
                std::same_as<
                    std::remove_cvref_t<std::tuple_element_t<sizeof...(Is), Tuple>>,
                    ThreadConfig> && std::constructible_from<std::decay_t<Fn>, Fn&&>
                && (std::constructible_from<
                        std::decay_t<std::tuple_element_t<Is, Tuple>>,
                        std::tuple_element_t<Is, Tuple>>
                    && ...)
                && std::invocable<
                    std::decay_t<Fn>,
                    std::decay_t<std::tuple_element_t<Is, Tuple>>...>> {};

        template<typename Fn, typename... Args>
        inline constexpr bool kHasTrailingThreadConfig = []() constexpr {
            if constexpr (sizeof...(Args) == 0U)
            {
                return false;
            }
            else
            {
                return is_trailing_config_call_t<
                    Fn,
                    std::tuple<Args&&...>,
                    std::make_index_sequence<sizeof...(Args) - 1U>>::value;
            }
        }();

        template<typename Fn, typename... Args>
        inline constexpr bool kIsDirectThreadCall =
            std::constructible_from<std::decay_t<Fn>, Fn&&>
            && (std::constructible_from<std::decay_t<Args>, Args&&> && ...)
            && std::invocable<std::decay_t<Fn>, std::decay_t<Args>...>;

        template<typename Fn, typename... Args>
        inline constexpr bool kIsSingleConfigForZeroArg = []() constexpr {
            if constexpr (sizeof...(Args) == 1U)
            {
                using FirstArg = std::tuple_element_t<0U, std::tuple<Args...>>;
                return std::same_as<std::remove_cvref_t<FirstArg>, ThreadConfig>
                    && std::constructible_from<std::decay_t<Fn>, Fn&&>
                    && std::invocable<std::decay_t<Fn>>;
            }
            else
            {
                return false;
            }
        }();
    } // namespace details

    /***
     * @brief RAII auto-joining Linux POSIX thread with deterministic scheduling and affinity setup
     * @details launches threads with zero heap allocation on the startup handshake path. Thread
     *          naming, scheduling policy (`SCHED_OTHER`, `SCHED_BATCH`, `SCHED_IDLE`, `SCHED_FIFO`,
     *          `SCHED_RR` with `SCHED_RESET_ON_FORK`), CPU affinity, stack size, and optional stack
     *          prefaulting complete before the constructor returns. Destroying a joinable `Thread`
     *          joins automatically (calling `std::terminate()` if invoked from the thread itself).
     */
    class Thread {
    public:
        /***
         * @brief construct an empty non-joinable thread handle
         */
        Thread() noexcept = default;

        /***
         * @brief spawn a thread invoking a zero-argument callable with an explicit configuration
         * @tparam Fn invocable target type
         * @param fn callable moved or copied into the new thread
         * @param config thread scheduling, affinity, naming, and stack configuration
         * @throw std::invalid_argument invalid `config` or insufficient stack for `prefault_bytes`
         * @throw std::system_error pthread or kernel scheduling setup failure
         */
        template<typename Fn>
            requires(!std::same_as<std::remove_cvref_t<Fn>, Thread>
                     && std::constructible_from<std::decay_t<Fn>, Fn&&>
                     && std::invocable<std::decay_t<Fn>>)
        explicit Thread(Fn&& fn, const ThreadConfig& config);

        /***
         * @brief spawn a thread invoking `fn` with `args...` and an optional trailing
         *        `ThreadConfig`
         * @tparam Fn callable target type
         * @tparam Args argument types forwarded to `fn`, optionally followed by `ThreadConfig`
         * @param fn callable moved or copied into the new thread
         * @param args invocation arguments (with optional trailing `ThreadConfig`)
         * @throw std::invalid_argument invalid configuration or insufficient stack for prefaulting
         * @throw std::system_error pthread or kernel scheduling setup failure
         */
        template<typename Fn, typename... Args>
            requires(!std::same_as<std::remove_cvref_t<Fn>, Thread>
                     && !details::kIsSingleConfigForZeroArg<Fn, Args...>
                     && (details::kHasTrailingThreadConfig<Fn, Args...>
                         || details::kIsDirectThreadCall<Fn, Args...>))
        explicit Thread(Fn&& fn, Args&&... args);

        /***
         * @brief join the thread if still joinable (calls `std::terminate()` on self-destruction)
         */
        ~Thread() noexcept;

        /***
         * @brief disable copy construction and copy assignment
         */
        Thread(const Thread&) = delete;
        Thread& operator=(const Thread&) = delete;

        /***
         * @brief transfer thread ownership, leaving `other` non-joinable
         * @param other source thread handle
         */
        Thread(Thread&& other) noexcept;

        /***
         * @brief join any currently owned thread and transfer ownership from `other`
         * @param other source thread handle
         * @return reference to `*this`
         */
        Thread& operator=(Thread&& other) noexcept;

        /***
         * @brief block until the owned thread finishes execution
         * @throw std::logic_error when `joinable()` is `false`
         * @throw std::system_error on self-join (`EDEADLK`) or `pthread_join(3)` failure
         */
        void join();

        /***
         * @brief exchange thread ownership with `other`
         * @param other peer thread handle
         */
        void swap(Thread& other) noexcept;

        /***
         * @brief check whether this handle owns an active joinable thread
         * @return `true` when `join()` may be called
         */
        [[nodiscard]] bool joinable() const noexcept;

        /***
         * @brief get Linux kernel thread ID (`gettid`) of the owned thread
         * @return kernel TID when joinable, or `0` otherwise
         */
        [[nodiscard]] pid_t getTid() const noexcept;

        /***
         * @brief get native POSIX `pthread_t` handle
         * @return underlying `pthread_t` value
         */
        [[nodiscard]] pthread_t getNativeHandle() const noexcept;

        /***
         * @brief query runtime page-aligned minimum thread stack size (`_SC_THREAD_STACK_MIN`)
         * @return minimum valid page-aligned stack size in bytes
         */
        [[nodiscard]] static std::size_t getMinStackSize() noexcept;

        /***
         * @brief query number of concurrent hardware thread contexts supported by the host
         * @return hardware concurrency count reported by `std::thread::hardware_concurrency()`
         */
        [[nodiscard]] static unsigned int getHardwareConcurrency() noexcept;

    private:
        /***
         * @brief extract trailing `ThreadConfig` and forward preceding arguments to `start()`
         */
        template<typename Fn, typename Tuple, std::size_t... Is>
        void startWithTrailingConfig(Fn&& fn, Tuple&& arg_tuple, std::index_sequence<Is...>);

        /***
         * @brief validate configuration, spawn pthread, and complete zero-heap startup handshake
         */
        template<typename Fn, typename... CallArgs>
        void start(const ThreadConfig& config, Fn&& fn, CallArgs&&... args);

        /***
         * @brief join owned thread on destruction or move-overwrite (`std::terminate()` on error)
         */
        void joinForDestroy() noexcept;

        /***
         * @brief underlying POSIX thread identifier
         */
        pthread_t handle_ {};

        /***
         * @brief Linux kernel thread ID (`SYS_gettid`) captured during startup handshake
         */
        pid_t tid_ { 0 };

        /***
         * @brief whether `handle_` refers to an unjoined thread owned by this instance
         */
        bool joinable_ { false };
    };

    /***
     * @brief ADL swap overload for `Thread`
     */
    void swap(Thread& lhs, Thread& rhs) noexcept;

    /***
     * @brief operations inspecting or configuring the currently executing thread
     */
    namespace this_thread {
        /***
         * @brief apply scheduling policy, priority, nice, affinity, name, and stack prefaulting
         *        to the calling thread
         * @param config validated configuration (`stack_size` is validated only and does not
         *               resize the already-allocated thread stack)
         * @details snapshots prior affinity and scheduling attributes before mutation and restores
         *          them on system call failure for strong exception safety.
         * @throw std::invalid_argument invalid `config` or insufficient current stack for
         *                              `prefault_bytes`
         * @throw std::system_error kernel affinity, scheduling, nice, or naming syscall failure
         */
        void setConfig(const ThreadConfig& config);

        /***
         * @brief query live name, scheduling policy, priority, nice, affinity, and stack size of
         *        the calling thread
         * @return current thread configuration snapshot (`prefault_bytes` is `0`)
         * @throw std::runtime_error if the calling thread uses an unsupported kernel policy
         * @throw std::system_error if any kernel inspection call fails
         */
        [[nodiscard]] ThreadConfig getConfig();

        /***
         * @brief get Linux kernel thread ID (`SYS_gettid`) of the calling thread
         * @return kernel thread ID
         */
        [[nodiscard]] pid_t getTid() noexcept;

        /***
         * @brief get logical CPU core currently executing the calling thread (`sched_getcpu(3)`)
         * @return non-negative logical CPU index, or `-1` on failure
         */
        [[nodiscard]] int getCurrentCpu() noexcept;

        /***
         * @brief read cumulative per-thread minor and major page-fault counts
         * @return `PageFaultStats` snapshot from `getrusage(RUSAGE_THREAD)`
         */
        [[nodiscard]] PageFaultStats getPageFaultsNum() noexcept;

        /***
         * @brief voluntarily relinquish the processor to another runnable thread (`sched_yield(2)`)
         */
        void yield() noexcept;
    } // namespace this_thread

} // namespace osal
} // namespace miniawarch

#include "miniawarch/impl/osal/thread_impl.hpp"

#endif //! OSAL__THREAD_HPP
