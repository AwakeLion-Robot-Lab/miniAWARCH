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

#ifndef IMPL__OSAL__THREAD_IMPL_HPP
#define IMPL__OSAL__THREAD_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <cerrno>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <functional>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <tuple>
#include <type_traits>
#include <utility>

// POSIX headers
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/osal/thread.hpp"

namespace mar {
namespace osal {
    namespace details {
#ifdef SCHED_BATCH
        inline constexpr int kSchedBatch = SCHED_BATCH;
#else
        inline constexpr int kSchedBatch = 3;
#endif
#ifdef SCHED_IDLE
        inline constexpr int kSchedIdle = SCHED_IDLE;
#else
        inline constexpr int kSchedIdle = 5;
#endif
#ifdef SCHED_RESET_ON_FORK
        inline constexpr int kSchedResetOnFork = SCHED_RESET_ON_FORK;
#else
        inline constexpr int kSchedResetOnFork = 0x40000000;
#endif
#ifdef RUSAGE_THREAD
        inline constexpr int kRusageThread = RUSAGE_THREAD;
#else
        inline constexpr int kRusageThread = 1;
#endif

        inline constexpr int kMinNiceValue = -20;
        inline constexpr int kMaxNiceValue = 19;
        inline constexpr std::size_t kSmallPrefaultChunkBytes = 4096U;
        inline constexpr std::size_t kLargePrefaultChunkBytes = 16384U;

        inline constexpr bool isValidSchedPolicy(SchedPolicy policy) noexcept
        {
            return policy == SchedPolicy::Other || policy == SchedPolicy::Batch
                || policy == SchedPolicy::Idle || policy == SchedPolicy::FIFO
                || policy == SchedPolicy::RR;
        }

        inline constexpr bool isRealtimePolicy(SchedPolicy policy) noexcept
        {
            return policy == SchedPolicy::FIFO || policy == SchedPolicy::RR;
        }

        inline constexpr int toPosixSchedPolicy(SchedPolicy policy) noexcept
        {
            switch (policy) // GCOVR_EXCL_BR_LINE
            {
                case SchedPolicy::Other:
                    return SCHED_OTHER;
                case SchedPolicy::Batch:
                    return kSchedBatch;
                case SchedPolicy::Idle:
                    return kSchedIdle;
                case SchedPolicy::FIFO:
                    return SCHED_FIFO;
                case SchedPolicy::RR:
                    return SCHED_RR;
            }
            return SCHED_OTHER; // GCOVR_EXCL_LINE
        }

        inline std::optional<SchedPolicy> fromPosixSchedPolicy(int raw_policy) noexcept
        {
            const int masked = raw_policy & ~kSchedResetOnFork;
            if (masked == SCHED_OTHER)
            {
                return SchedPolicy::Other;
            }
            if (masked == kSchedBatch)
            {
                return SchedPolicy::Batch;
            }
            if (masked == kSchedIdle)
            {
                return SchedPolicy::Idle;
            }
            if (masked == SCHED_FIFO) // GCOVR_EXCL_BR_LINE
            {
                return SchedPolicy::FIFO; // GCOVR_EXCL_LINE
            }
            if (masked == SCHED_RR) // GCOVR_EXCL_BR_LINE
            {
                return SchedPolicy::RR; // GCOVR_EXCL_LINE
            }
            return std::nullopt; // GCOVR_EXCL_LINE
        }

        inline std::size_t pageSizeBytes() noexcept
        {
#if defined(_SC_PAGESIZE)
            const long ps = ::sysconf(_SC_PAGESIZE);
            if (ps > 0) // GCOVR_EXCL_BR_LINE
            {
                return static_cast<std::size_t>(ps);
            }
#endif
            return 4096U; // GCOVR_EXCL_LINE
        }

        inline std::size_t roundUpToPage(std::size_t value, std::size_t page_size) noexcept
        {
            if (page_size <= 1U) // GCOVR_EXCL_BR_LINE
            {
                return value; // GCOVR_EXCL_LINE
            }
            const std::size_t rem = value % page_size;
            if (rem == 0U)
            {
                return value;
            }
            const std::size_t add = page_size - rem;
            if (value > std::numeric_limits<std::size_t>::max() - add)
            {
                return 0U;
            }
            return value + add;
        }

        inline std::size_t getEffectivePrefaultGuard() noexcept
        {
            return std::max(ThreadOption::kPrefaultGuardMargin, Thread::getMinStackSize());
        }

        inline bool hasPrefaultHeadroom(
            std::size_t stack_size,
            std::size_t prefault_bytes
        ) noexcept
        {
            const std::size_t guard = getEffectivePrefaultGuard();
            return stack_size > guard && prefault_bytes <= stack_size - guard;
        }

        inline int querySchedPriorityBound(SchedPolicy policy, bool is_max)
        {
            if (!isValidSchedPolicy(policy))
            {
                throw std::invalid_argument(
                    is_max ? "osal::ThreadOption::getMaxPriority: invalid SchedPolicy"
                           : "osal::ThreadOption::getMinPriority: invalid SchedPolicy"
                );
            }
            const int posix_policy = toPosixSchedPolicy(policy);
            const int prio = is_max ? ::sched_get_priority_max(posix_policy)
                                    : ::sched_get_priority_min(posix_policy);
            if (prio < 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    errno,
                    std::generic_category(),
                    is_max ? "osal::ThreadOption::getMaxPriority: sched_get_priority_max failed"
                           : "osal::ThreadOption::getMinPriority: sched_get_priority_min failed"
                );
                // GCOVR_EXCL_STOP
            }
            return prio;
        }

        class pthread_attr_guard_t {
        public:
            pthread_attr_guard_t()
            {
                const int rc = ::pthread_attr_init(&attr_);
                if (rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::system_error(
                        rc,
                        std::generic_category(),
                        "osal::Thread: pthread_attr_init failed"
                    );
                    // GCOVR_EXCL_STOP
                }
            }

            ~pthread_attr_guard_t()
            {
                (void)::pthread_attr_destroy(&attr_);
            }

            pthread_attr_guard_t(const pthread_attr_guard_t&) = delete;
            pthread_attr_guard_t& operator=(const pthread_attr_guard_t&) = delete;

            [[nodiscard]] pthread_attr_t* get() noexcept
            {
                return &attr_;
            }

        private:
            pthread_attr_t attr_ {};
        };

        class handshake_sync_guard_t {
        public:
            handshake_sync_guard_t(pthread_mutex_t& mtx, pthread_cond_t& cv): mtx_(mtx), cv_(cv)
            {
                const int mtx_rc = ::pthread_mutex_init(&mtx_, nullptr);
                if (mtx_rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::system_error(
                        mtx_rc,
                        std::generic_category(),
                        "osal::Thread: pthread_mutex_init failed"
                    );
                    // GCOVR_EXCL_STOP
                }

                const int cv_rc = ::pthread_cond_init(&cv_, nullptr);
                if (cv_rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    (void)::pthread_mutex_destroy(&mtx_);
                    throw std::system_error(
                        cv_rc,
                        std::generic_category(),
                        "osal::Thread: pthread_cond_init failed"
                    );
                    // GCOVR_EXCL_STOP
                }
            }

            ~handshake_sync_guard_t()
            {
                (void)::pthread_cond_destroy(&cv_);
                (void)::pthread_mutex_destroy(&mtx_);
            }

            handshake_sync_guard_t(const handshake_sync_guard_t&) = delete;
            handshake_sync_guard_t& operator=(const handshake_sync_guard_t&) = delete;

        private:
            pthread_mutex_t& mtx_;
            pthread_cond_t& cv_;
        };

        inline int queryCurrentThreadStack(void*& out_addr, std::size_t& out_size) noexcept
        {
            pthread_attr_t attr {};
            const int attr_rc = ::pthread_getattr_np(::pthread_self(), &attr);
            if (attr_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                return attr_rc; // GCOVR_EXCL_LINE
            }
            void* stack_addr = nullptr;
            std::size_t stack_size = 0U;
            const int rc = ::pthread_attr_getstack(&attr, &stack_addr, &stack_size);
            (void)::pthread_attr_destroy(&attr);
            if (rc != 0) // GCOVR_EXCL_BR_LINE
            {
                return rc; // GCOVR_EXCL_LINE
            }
            out_addr = stack_addr;
            out_size = stack_size;
            return 0;
        }

        inline int queryCurrentThreadStackSize(std::size_t& out_size) noexcept
        {
            void* stack_addr = nullptr;
            return queryCurrentThreadStack(stack_addr, out_size);
        }

        [[gnu::noinline]] inline int queryCurrentThreadAvailableStack(
            std::size_t& out_available
        ) noexcept
        {
            void* stack_addr = nullptr;
            std::size_t stack_size = 0U;
            const int rc = queryCurrentThreadStack(stack_addr, stack_size);
            if (rc != 0) // GCOVR_EXCL_BR_LINE
            {
                return rc; // GCOVR_EXCL_LINE
            }
            const auto low = reinterpret_cast<std::uintptr_t>(stack_addr);
            const auto cur = reinterpret_cast<std::uintptr_t>(__builtin_frame_address(0));
            if (stack_addr != nullptr && stack_size > 0U && cur >= low
                && (cur - low) <= stack_size)
            {
                out_available = static_cast<std::size_t>(cur - low);
            }
            else
            {
                out_available = stack_size;
            }
            return 0;
        }

        [[gnu::noinline]] inline void prefaultStackSmall(std::size_t remaining) noexcept
        {
            if (remaining == 0U)
            {
                return;
            }
            volatile std::byte chunk[kSmallPrefaultChunkBytes];
            chunk[0] = std::byte { 0 };
            chunk[kSmallPrefaultChunkBytes - 1U] = std::byte { 0 };
            /* Escape chunk address so LLVM SROA cannot shrink the stack frame. */
            __asm__ __volatile__("" : : "r"(chunk) : "memory");
            if (remaining > kSmallPrefaultChunkBytes)
            {
                prefaultStackSmall(remaining - kSmallPrefaultChunkBytes);
            }
            /* Post-call write and barrier keep the frame live across recursion. */
            chunk[0] = std::byte { 1 };
            __asm__ __volatile__("" : : "r"(chunk) : "memory");
        }

        [[gnu::noinline]] inline void prefaultStackLarge(std::size_t remaining) noexcept
        {
            if (remaining < kLargePrefaultChunkBytes)
            {
                prefaultStackSmall(remaining);
                return;
            }
            volatile std::byte chunk[kLargePrefaultChunkBytes];
            for (std::size_t offset = 0U; offset < kLargePrefaultChunkBytes;
                 offset += kSmallPrefaultChunkBytes)
            {
                chunk[offset] = std::byte { 0 };
            }
            chunk[kLargePrefaultChunkBytes - 1U] = std::byte { 0 };
            __asm__ __volatile__("" : : "r"(chunk) : "memory");
            prefaultStackLarge(remaining - kLargePrefaultChunkBytes);
            chunk[0] = std::byte { 1 };
            __asm__ __volatile__("" : : "r"(chunk) : "memory");
        }

        inline int checkAndPrefaultCurrentThread(
            std::size_t prefault_bytes,
            bool& out_invalid_arg,
            const char*& out_stage
        ) noexcept
        {
            out_invalid_arg = false;
            if (prefault_bytes == 0U) // GCOVR_EXCL_BR_LINE
            {
                return 0; // GCOVR_EXCL_LINE
            }
            std::size_t available_stack = 0U;
            const int query_rc = queryCurrentThreadAvailableStack(available_stack);
            if (query_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                out_stage = "osal::Thread: pthread_getattr_np failed";
                return query_rc;
                // GCOVR_EXCL_STOP
            }
            if (!hasPrefaultHeadroom(available_stack, prefault_bytes))
            {
                out_invalid_arg = true;
                out_stage = "osal::Thread: prefault_bytes exceeds available stack headroom";
                return EINVAL;
            }
            prefaultStackLarge(prefault_bytes);
            return 0;
        }

        inline int applyCurrentThreadSchedule(
            const ThreadOption& option,
            bool force_other_syscall,
            const char*& out_stage
        ) noexcept
        {
            if (isRealtimePolicy(option.policy))
            {
                struct sched_param sp {};
                sp.sched_priority = option.priority;
                const int posix_policy = toPosixSchedPolicy(option.policy) | kSchedResetOnFork;
                if (::sched_setscheduler(0, posix_policy, &sp) != 0)
                {
                    out_stage = "osal::Thread: sched_setscheduler failed";
                    return errno;
                }
                return 0;
            }

            if (force_other_syscall || option.policy != SchedPolicy::Other)
            {
                struct sched_param sp {};
                sp.sched_priority = 0;
                if (::sched_setscheduler(0, toPosixSchedPolicy(option.policy), &sp) != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    out_stage = "osal::Thread: sched_setscheduler failed";
                    return errno;
                    // GCOVR_EXCL_STOP
                }
            }

            if (option.nice.has_value())
            {
                if (::setpriority(PRIO_PROCESS, 0, *option.nice) != 0)
                {
                    out_stage = "osal::Thread: setpriority failed";
                    return errno;
                }
            }
            return 0;
        }

        struct thread_launch_handshake_t {
            const ThreadOption* option { nullptr };
            pthread_mutex_t mtx {};
            pthread_cond_t cv {};
            pid_t tid { 0 };
            int sys_errno { 0 };
            bool invalid_arg { false };
            const char* error_stage { nullptr };
            std::exception_ptr copy_exception {};
            bool ready { false };
        };

        inline int prepareLaunchedThread(
            const ThreadOption& opt,
            pid_t& out_tid,
            bool& out_invalid_arg,
            const char*& out_stage
        ) noexcept
        {
            out_tid = static_cast<pid_t>(::syscall(SYS_gettid));
            int err = 0;

            if (!opt.name.empty())
            {
                const int name_rc = ::pthread_setname_np(::pthread_self(), opt.name.c_str());
                if (name_rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    err = name_rc;
                    out_stage = "osal::Thread: pthread_setname_np failed";
                    // GCOVR_EXCL_STOP
                }
            }

            if (err == 0)
            {
                err = applyCurrentThreadSchedule(opt, false, out_stage);
            }

            if (err == 0 && opt.prefault_bytes > 0U)
            {
                err = checkAndPrefaultCurrentThread(opt.prefault_bytes, out_invalid_arg, out_stage);
            }

            return err;
        }

        inline bool finishLaunchHandshake(
            thread_launch_handshake_t& hs,
            pid_t self_tid,
            int err,
            bool is_invalid_arg,
            const char* stage,
            std::exception_ptr copy_ex
        ) noexcept
        {
            const bool ok = (err == 0 && !copy_ex);
            /* signal under mtx so parent cannot destroy ctx before pthread_cond_signal returns */
            (void)::pthread_mutex_lock(&hs.mtx);
            hs.tid = self_tid;
            hs.sys_errno = err;
            hs.invalid_arg = is_invalid_arg;
            hs.error_stage = stage;
            hs.copy_exception = std::move(copy_ex);
            hs.ready = true;
            (void)::pthread_cond_signal(&hs.cv);
            (void)::pthread_mutex_unlock(&hs.mtx);
            return ok;
        }

        inline void spawnAndWaitPthread(
            const ThreadOption& option,
            void* (*entry)(void*),
            thread_launch_handshake_t& hs,
            void* raw_ctx,
            pthread_t& out_handle,
            pid_t& out_tid
        )
        {
            option.validate();

            pthread_attr_guard_t attr_guard;
            if (option.stack_size != 0U)
            {
                const std::size_t aligned_stack =
                    roundUpToPage(option.stack_size, pageSizeBytes());
                const int stack_rc = ::pthread_attr_setstacksize(attr_guard.get(), aligned_stack);
                if (stack_rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::system_error(
                        stack_rc,
                        std::generic_category(),
                        "osal::Thread: pthread_attr_setstacksize failed"
                    );
                    // GCOVR_EXCL_STOP
                }
            }

            if (option.affinity.has_value())
            {
                const int aff_rc = ::pthread_attr_setaffinity_np(
                    attr_guard.get(),
                    sizeof(cpu_set_t),
                    &option.affinity->getNativeHandle()
                );
                if (aff_rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::system_error(
                        aff_rc,
                        std::generic_category(),
                        "osal::Thread: pthread_attr_setaffinity_np failed"
                    );
                    // GCOVR_EXCL_STOP
                }
            }

            const int inherit_rc =
                ::pthread_attr_setinheritsched(attr_guard.get(), PTHREAD_EXPLICIT_SCHED);
            if (inherit_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    inherit_rc,
                    std::generic_category(),
                    "osal::Thread: pthread_attr_setinheritsched failed"
                );
                // GCOVR_EXCL_STOP
            }

            /* pthread_attr_setschedpolicy rejects SCHED_RESET_ON_FORK; trampoline adds it later */
            const int attr_policy =
                isRealtimePolicy(option.policy) ? toPosixSchedPolicy(option.policy) : SCHED_OTHER;
            const int policy_rc = ::pthread_attr_setschedpolicy(attr_guard.get(), attr_policy);
            if (policy_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    policy_rc,
                    std::generic_category(),
                    "osal::Thread: pthread_attr_setschedpolicy failed"
                );
                // GCOVR_EXCL_STOP
            }

            struct sched_param sp {};
            sp.sched_priority = isRealtimePolicy(option.policy) ? option.priority : 0;
            const int param_rc = ::pthread_attr_setschedparam(attr_guard.get(), &sp);
            if (param_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    param_rc,
                    std::generic_category(),
                    "osal::Thread: pthread_attr_setschedparam failed"
                );
                // GCOVR_EXCL_STOP
            }

            handshake_sync_guard_t sync_guard(hs.mtx, hs.cv);

            pthread_t created {};
            const int create_rc = ::pthread_create(&created, attr_guard.get(), entry, raw_ctx);
            if (create_rc != 0)
            {
                throw std::system_error(
                    create_rc,
                    std::generic_category(),
                    "osal::Thread: pthread_create failed"
                );
            }

            (void)::pthread_mutex_lock(&hs.mtx);
            while (!hs.ready)
            {
                (void)::pthread_cond_wait(&hs.cv, &hs.mtx);
            }
            const pid_t child_tid = hs.tid;
            const int child_errno = hs.sys_errno;
            const bool child_invalid_arg = hs.invalid_arg;
            const char* child_stage = hs.error_stage;
            std::exception_ptr child_copy_ex = std::move(hs.copy_exception);
            (void)::pthread_mutex_unlock(&hs.mtx);

            if (child_errno != 0 || child_copy_ex)
            {
                if (::pthread_join(created, nullptr) != 0) // GCOVR_EXCL_BR_LINE
                {
                    std::terminate(); // GCOVR_EXCL_LINE
                }
                if (child_copy_ex)
                {
                    std::rethrow_exception(child_copy_ex);
                }
                if (child_invalid_arg)
                {
                    throw std::invalid_argument(
                        child_stage != nullptr ? child_stage // GCOVR_EXCL_BR_LINE
                                               : "osal::Thread: invalid startup argument"
                    );
                }
                throw std::system_error(
                    child_errno,
                    std::generic_category(),
                    child_stage != nullptr ? child_stage // GCOVR_EXCL_BR_LINE
                                           : "osal::Thread: startup configuration failed"
                );
            }

            out_handle = created;
            out_tid = child_tid;
        }

        template<typename Fn, typename... CallArgs>
        struct thread_launch_context_t {
            using RawTuple = std::tuple<Fn&&, CallArgs&&...>;
            using TaskTuple = std::tuple<std::decay_t<Fn>, std::decay_t<CallArgs>...>;

            thread_launch_handshake_t hs {};
            RawTuple raw_args;

            template<std::size_t... Is>
            void emplaceTask(std::optional<TaskTuple>& dst, std::index_sequence<Is...>)
            {
                dst.emplace(
                    std::forward<std::tuple_element_t<Is, RawTuple>>(std::get<Is>(raw_args))...
                );
            }

            template<std::size_t... Is>
            static void invokeTask(TaskTuple&& task, std::index_sequence<Is...>)
            {
                (void)std::invoke(
                    std::move(std::get<0U>(task)),
                    std::move(std::get<Is + 1U>(task))...
                );
            }

            static void* trampoline(void* raw) noexcept
            {
                auto* ctx = static_cast<thread_launch_context_t*>(raw);
                pid_t self_tid = 0;
                bool is_invalid_arg = false;
                const char* stage = nullptr;
                const int err =
                    prepareLaunchedThread(*ctx->hs.option, self_tid, is_invalid_arg, stage);

                std::optional<TaskTuple> task;
                std::exception_ptr copy_ex;
                if (err == 0)
                {
                    try
                    {
                        ctx->emplaceTask(
                            task,
                            std::make_index_sequence<1U + sizeof...(CallArgs)> {}
                        );
                    } catch (...)
                    {
                        copy_ex = std::current_exception();
                    }
                }

                if (!finishLaunchHandshake(
                        ctx->hs,
                        self_tid,
                        err,
                        is_invalid_arg,
                        stage,
                        std::move(copy_ex)
                    ))
                {
                    return nullptr;
                }

                try
                {
                    invokeTask(std::move(*task), std::make_index_sequence<sizeof...(CallArgs)> {});
                } catch (...) // GCOVR_EXCL_START
                {
                    std::terminate();
                } // GCOVR_EXCL_STOP
                return nullptr;
            }
        };
    } // namespace details

    inline CPUSet::CPUSet() noexcept
    {
        CPU_ZERO(&set_);
    }

    inline CPUSet CPUSet::single(std::size_t cpu)
    {
        CPUSet result;
        result.add(cpu);
        return result;
    }

    inline CPUSet& CPUSet::add(std::size_t cpu)
    {
        if (cpu >= kMaxCPUs)
        {
            throw std::out_of_range("osal::CPUSet::add: cpu index out of range");
        }
        CPU_SET(static_cast<int>(cpu), &set_);
        return *this;
    }

    inline bool CPUSet::contains(std::size_t cpu) const noexcept
    {
        if (cpu >= kMaxCPUs)
        {
            return false;
        }
        return CPU_ISSET(static_cast<int>(cpu), &set_) != 0;
    }

    inline std::size_t CPUSet::getCount() const noexcept
    {
        return static_cast<std::size_t>(CPU_COUNT(&set_));
    }

    inline bool CPUSet::empty() const noexcept
    {
        return getCount() == 0U;
    }

    inline const cpu_set_t& CPUSet::getNativeHandle() const noexcept
    {
        return set_;
    }

    inline bool CPUSet::operator==(const CPUSet& other) const noexcept
    {
        return CPU_EQUAL(&set_, &other.set_) != 0;
    }

    inline int ThreadOption::getMinPriority(SchedPolicy policy)
    {
        return details::querySchedPriorityBound(policy, false);
    }

    inline int ThreadOption::getMaxPriority(SchedPolicy policy)
    {
        return details::querySchedPriorityBound(policy, true);
    }

    inline void ThreadOption::validate() const
    {
        if (name.size() > kMaxNameLength)
        {
            throw std::invalid_argument("osal::ThreadOption::validate: name exceeds 15 bytes");
        }
        if (name.find('\0') != std::string::npos)
        {
            throw std::invalid_argument(
                "osal::ThreadOption::validate: name contains embedded NUL byte"
            );
        }
        if (!details::isValidSchedPolicy(policy))
        {
            throw std::invalid_argument("osal::ThreadOption::validate: invalid SchedPolicy");
        }

        if (details::isRealtimePolicy(policy))
        {
            if (nice.has_value())
            {
                throw std::invalid_argument(
                    "osal::ThreadOption::validate: nice is invalid for real-time policies"
                );
            }
            const int min_prio = getMinPriority(policy);
            const int max_prio = getMaxPriority(policy);
            if (priority < min_prio || priority > max_prio)
            {
                throw std::invalid_argument(
                    "osal::ThreadOption::validate: real-time priority out of kernel range"
                );
            }
        }
        else
        {
            if (priority != 0)
            {
                throw std::invalid_argument(
                    "osal::ThreadOption::validate: priority must be 0 for non-real-time policies"
                );
            }
            if (nice.has_value())
            {
                if (policy == SchedPolicy::Idle)
                {
                    throw std::invalid_argument(
                        "osal::ThreadOption::validate: nice is not supported for SchedPolicy::Idle"
                    );
                }
                if (*nice < details::kMinNiceValue || *nice > details::kMaxNiceValue)
                {
                    throw std::invalid_argument(
                        "osal::ThreadOption::validate: nice must be within [-20, 19]"
                    );
                }
            }
        }

        if (affinity.has_value() && affinity->empty())
        {
            throw std::invalid_argument(
                "osal::ThreadOption::validate: affinity CPUSet must not be empty"
            );
        }

        const std::size_t min_stack = Thread::getMinStackSize();
        if (stack_size != 0U)
        {
            if (stack_size < min_stack)
            {
                throw std::invalid_argument(
                    "osal::ThreadOption::validate: stack_size is below minimum thread stack size"
                );
            }
            if (details::roundUpToPage(stack_size, details::pageSizeBytes()) == 0U)
            {
                throw std::invalid_argument(
                    "osal::ThreadOption::validate: stack_size overflowed page alignment"
                );
            }
        }

        if (prefault_bytes > 0U && stack_size != 0U
            && !details::hasPrefaultHeadroom(stack_size, prefault_bytes))
        {
            throw std::invalid_argument(
                "osal::ThreadOption::validate: prefault_bytes exceeds stack headroom"
            );
        }
    }

    inline bool ThreadOption::operator==(const ThreadOption& other) const noexcept
    {
        return name == other.name && policy == other.policy && priority == other.priority
            && nice.has_value() == other.nice.has_value()
            && (!nice.has_value() || *nice == *other.nice)
            && affinity.has_value() == other.affinity.has_value()
            && (!affinity.has_value() || *affinity == *other.affinity)
            && stack_size == other.stack_size && prefault_bytes == other.prefault_bytes;
    }

    inline void lockProcessMemory(int flags)
    {
        int allowed = MCL_CURRENT | MCL_FUTURE;
#ifdef MCL_ONFAULT
        allowed |= MCL_ONFAULT;
#endif
        if (flags == 0 || (flags & ~allowed) != 0)
        {
            throw std::invalid_argument("osal::lockProcessMemory: invalid mlockall flags");
        }
        if (::mlockall(flags) != 0) // GCOVR_EXCL_BR_LINE
        {
            // GCOVR_EXCL_START
            throw std::system_error(
                errno,
                std::generic_category(),
                "osal::lockProcessMemory: mlockall failed"
            );
            // GCOVR_EXCL_STOP
        }
    }

    inline void unlockProcessMemory()
    {
        if (::munlockall() != 0) // GCOVR_EXCL_BR_LINE
        {
            // GCOVR_EXCL_START
            throw std::system_error(
                errno,
                std::generic_category(),
                "osal::unlockProcessMemory: munlockall failed"
            );
            // GCOVR_EXCL_STOP
        }
    }

    template<typename Fn, typename... Args>
        requires(!std::same_as<std::remove_cvref_t<Fn>, Thread>
                 && (details::kHasTrailingThreadOption<Fn, Args...>
                     || details::kIsDirectThreadCall<Fn, Args...>))
    inline Thread::Thread(Fn&& fn, Args&&... args)
    {
        if constexpr (details::kHasTrailingThreadOption<Fn, Args...>)
        {
            startWithTrailingOption(
                std::forward<Fn>(fn),
                std::forward_as_tuple(std::forward<Args>(args)...),
                std::make_index_sequence<sizeof...(Args) - 1U> {}
            );
        }
        else
        {
            start(ThreadOption {}, std::forward<Fn>(fn), std::forward<Args>(args)...);
        }
    }

    inline Thread::~Thread() noexcept
    {
        joinForDestroy();
    }

    inline Thread::Thread(Thread&& other) noexcept:
        handle_(other.handle_),
        tid_(std::exchange(other.tid_, 0)),
        joinable_(std::exchange(other.joinable_, false))
    {
        other.handle_ = pthread_t {};
    }

    inline Thread& Thread::operator=(Thread&& other) noexcept
    {
        if (this == &other)
        {
            return *this;
        }
        joinForDestroy();
        handle_ = other.handle_;
        tid_ = std::exchange(other.tid_, 0);
        joinable_ = std::exchange(other.joinable_, false);
        other.handle_ = pthread_t {};
        return *this;
    }

    inline void Thread::joinForDestroy() noexcept
    {
        if (!joinable_)
        {
            return;
        }
        if (::pthread_equal(::pthread_self(), handle_) != 0
            || ::pthread_join(handle_, nullptr) != 0) // GCOVR_EXCL_BR_LINE
        {
            std::terminate(); // GCOVR_EXCL_LINE
        }
        joinable_ = false;
        tid_ = 0;
        handle_ = pthread_t {};
    }

    inline void Thread::join()
    {
        if (!joinable_)
        {
            throw std::logic_error("osal::Thread::join: thread is not joinable");
        }
        if (::pthread_equal(::pthread_self(), handle_) != 0)
        {
            throw std::system_error(
                EDEADLK,
                std::generic_category(),
                "osal::Thread::join: thread cannot join itself"
            );
        }
        const int rc = ::pthread_join(handle_, nullptr);
        if (rc != 0) // GCOVR_EXCL_BR_LINE
        {
            // GCOVR_EXCL_START
            throw std::system_error(
                rc,
                std::generic_category(),
                "osal::Thread::join: pthread_join failed"
            );
            // GCOVR_EXCL_STOP
        }
        joinable_ = false;
        tid_ = 0;
        handle_ = pthread_t {};
    }

    inline void Thread::swap(Thread& other) noexcept
    {
        std::swap(handle_, other.handle_);
        std::swap(tid_, other.tid_);
        std::swap(joinable_, other.joinable_);
    }

    inline bool Thread::joinable() const noexcept
    {
        return joinable_;
    }

    inline pid_t Thread::getTID() const noexcept
    {
        return joinable_ ? tid_ : 0;
    }

    inline pthread_t Thread::getNativeHandle() const noexcept
    {
        return handle_;
    }

    inline std::size_t Thread::getMinStackSize() noexcept
    {
        const std::size_t page_size = details::pageSizeBytes();
        std::size_t min_size = page_size > 16384U ? page_size : 16384U;
#if defined(_SC_THREAD_STACK_MIN)
        const long sc = ::sysconf(_SC_THREAD_STACK_MIN);
        if (std::cmp_greater(sc, min_size))
        {
            min_size = static_cast<std::size_t>(sc);
        }
#elif defined(PTHREAD_STACK_MIN)
        const auto macro_min = PTHREAD_STACK_MIN;
        if (std::cmp_greater(macro_min, min_size))
        {
            min_size = static_cast<std::size_t>(macro_min);
        }
#endif
        const std::size_t aligned = details::roundUpToPage(min_size, page_size);
        return aligned != 0U ? aligned : min_size;
    }

    inline unsigned int Thread::getHardwareConcurrency() noexcept
    {
        return std::thread::hardware_concurrency();
    }

    template<typename Fn, typename Tuple, std::size_t... Is>
    inline void
    Thread::startWithTrailingOption(Fn&& fn, Tuple&& arg_tuple, std::index_sequence<Is...>)
    {
        const ThreadOption& option = std::get<sizeof...(Is)>(arg_tuple);
        start(
            option,
            std::forward<Fn>(fn),
            std::forward<std::tuple_element_t<Is, std::remove_reference_t<Tuple>>>(
                std::get<Is>(arg_tuple)
            )...
        );
    }

    template<typename Fn, typename... CallArgs>
    inline void Thread::start(const ThreadOption& option, Fn&& fn, CallArgs&&... args)
    {
        using LaunchContext = details::thread_launch_context_t<Fn, CallArgs...>;
        LaunchContext ctx {
            details::thread_launch_handshake_t { &option },
            std::forward_as_tuple(std::forward<Fn>(fn), std::forward<CallArgs>(args)...),
        };
        details::spawnAndWaitPthread(
            option,
            &LaunchContext::trampoline,
            ctx.hs,
            &ctx,
            handle_,
            tid_
        );
        joinable_ = true;
    }

    inline void swap(Thread& lhs, Thread& rhs) noexcept
    {
        lhs.swap(rhs);
    }

    namespace this_thread {
        inline void setOption(const ThreadOption& option)
        {
            option.validate();

            if (option.prefault_bytes > 0U)
            {
                std::size_t available_stack = 0U;
                const int stack_rc = details::queryCurrentThreadAvailableStack(available_stack);
                if (stack_rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::system_error(
                        stack_rc,
                        std::generic_category(),
                        "osal::this_thread::setOption: pthread_getattr_np failed"
                    );
                    // GCOVR_EXCL_STOP
                }
                if (!details::hasPrefaultHeadroom(available_stack, option.prefault_bytes))
                {
                    throw std::invalid_argument(
                        "osal::this_thread::setOption: prefault_bytes exceeds available stack "
                        "headroom"
                    );
                }
            }

            cpu_set_t prev_affinity {};
            bool has_prev_affinity = false;
            if (option.affinity.has_value())
            {
                CPU_ZERO(&prev_affinity);
                has_prev_affinity = ::pthread_getaffinity_np(
                                        ::pthread_self(),
                                        sizeof(prev_affinity),
                                        &prev_affinity
                                    )
                    == 0;
            }

            const int prev_policy = ::sched_getscheduler(0);
            struct sched_param prev_param {};
            const bool has_prev_sched =
                (prev_policy >= 0) && (::sched_getparam(0, &prev_param) == 0);
            std::optional<int> prev_nice {};
            if (has_prev_sched)
            {
                const auto parsed_prev = details::fromPosixSchedPolicy(prev_policy);
                if (parsed_prev.has_value()
                    && (*parsed_prev == SchedPolicy::Other || *parsed_prev == SchedPolicy::Batch))
                {
                    errno = 0;
                    const int cur_nice = ::getpriority(PRIO_PROCESS, 0);
                    if (!(cur_nice == -1 && errno != 0))
                    {
                        prev_nice = cur_nice;
                    }
                }
            }

            bool affinity_changed = false;
            bool schedule_changed = false;
            auto rollback = [&]() noexcept {
                if (schedule_changed && has_prev_sched)
                {
                    (void)::sched_setscheduler(0, prev_policy, &prev_param);
                    if (prev_nice.has_value())
                    {
                        (void)::setpriority(PRIO_PROCESS, 0, *prev_nice);
                    }
                }
                if (affinity_changed && has_prev_affinity)
                {
                    (void)::pthread_setaffinity_np(
                        ::pthread_self(),
                        sizeof(prev_affinity),
                        &prev_affinity
                    );
                }
            };

            if (option.affinity.has_value())
            {
                const int aff_rc = ::pthread_setaffinity_np(
                    ::pthread_self(),
                    sizeof(cpu_set_t),
                    &option.affinity->getNativeHandle()
                );
                if (aff_rc != 0)
                {
                    throw std::system_error(
                        aff_rc,
                        std::generic_category(),
                        "osal::this_thread::setOption: pthread_setaffinity_np failed"
                    );
                }
                affinity_changed = true;
            }

            const char* sched_stage = nullptr;
            const int sched_rc = details::applyCurrentThreadSchedule(option, true, sched_stage);
            if (sched_rc != 0)
            {
                schedule_changed = true;
                rollback();
                throw std::system_error(
                    sched_rc,
                    std::generic_category(),
                    sched_stage != nullptr ? sched_stage
                                           : "osal::this_thread::setOption: schedule update failed"
                );
            }
            schedule_changed = true;

            if (!option.name.empty())
            {
                const int name_rc = ::pthread_setname_np(::pthread_self(), option.name.c_str());
                if (name_rc != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    rollback();
                    throw std::system_error(
                        name_rc,
                        std::generic_category(),
                        "osal::this_thread::setOption: pthread_setname_np failed"
                    );
                    // GCOVR_EXCL_STOP
                }
            }

            if (option.prefault_bytes > 0U)
            {
                details::prefaultStackLarge(option.prefault_bytes);
            }
        }

        inline ThreadOption getOption()
        {
            ThreadOption option {};

            char name_buf[ThreadOption::kMaxNameLength + 1U] {};
            const int name_rc = ::pthread_getname_np(::pthread_self(), name_buf, sizeof(name_buf));
            if (name_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    name_rc,
                    std::generic_category(),
                    "osal::this_thread::getOption: pthread_getname_np failed"
                );
                // GCOVR_EXCL_STOP
            }
            option.name.assign(name_buf);

            const int raw_policy = ::sched_getscheduler(0);
            if (raw_policy < 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    errno,
                    std::generic_category(),
                    "osal::this_thread::getOption: sched_getscheduler failed"
                );
                // GCOVR_EXCL_STOP
            }
            const auto parsed_policy = details::fromPosixSchedPolicy(raw_policy);
            if (!parsed_policy.has_value()) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::runtime_error(
                    "osal::this_thread::getOption: unsupported kernel scheduling policy"
                );
                // GCOVR_EXCL_STOP
            }
            option.policy = *parsed_policy;

            struct sched_param sp {};
            if (::sched_getparam(0, &sp) != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    errno,
                    std::generic_category(),
                    "osal::this_thread::getOption: sched_getparam failed"
                );
                // GCOVR_EXCL_STOP
            }
            option.priority = sp.sched_priority;

            if (option.policy == SchedPolicy::Other || option.policy == SchedPolicy::Batch)
            {
                errno = 0;
                const int nice_val = ::getpriority(PRIO_PROCESS, 0);
                if (nice_val == -1 && errno != 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::system_error(
                        errno,
                        std::generic_category(),
                        "osal::this_thread::getOption: getpriority failed"
                    );
                    // GCOVR_EXCL_STOP
                }
                option.nice = nice_val;
            }

            cpu_set_t raw_set {};
            CPU_ZERO(&raw_set);
            const int aff_rc =
                ::pthread_getaffinity_np(::pthread_self(), sizeof(raw_set), &raw_set);
            if (aff_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    aff_rc,
                    std::generic_category(),
                    "osal::this_thread::getOption: pthread_getaffinity_np failed"
                );
                // GCOVR_EXCL_STOP
            }
            CPUSet parsed_affinity;
            std::size_t remaining = static_cast<std::size_t>(CPU_COUNT(&raw_set));
            for (std::size_t cpu = 0U; cpu < CPUSet::kMaxCPUs && remaining > 0U; ++cpu)
            {
                if (CPU_ISSET(static_cast<int>(cpu), &raw_set) != 0)
                {
                    parsed_affinity.add(cpu);
                    --remaining;
                }
            }
            if (!parsed_affinity.empty()) // GCOVR_EXCL_BR_LINE
            {
                option.affinity = parsed_affinity;
            }

            std::size_t stack_size = 0U;
            const int stack_rc = details::queryCurrentThreadStackSize(stack_size);
            if (stack_rc != 0) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::system_error(
                    stack_rc,
                    std::generic_category(),
                    "osal::this_thread::getOption: failed to query current thread stack size"
                );
                // GCOVR_EXCL_STOP
            }
            option.stack_size = stack_size;

            return option;
        }

        inline pid_t getTID() noexcept
        {
            return static_cast<pid_t>(::syscall(SYS_gettid));
        }

        inline int getCurrentCPU() noexcept
        {
            return ::sched_getcpu();
        }

        inline PageFaultStats getPageFaultsNum() noexcept
        {
            struct rusage ru {};
            if (::getrusage(details::kRusageThread, &ru) != 0) // GCOVR_EXCL_BR_LINE
            {
                return PageFaultStats {}; // GCOVR_EXCL_LINE
            }
            return PageFaultStats {
                static_cast<std::int64_t>(ru.ru_minflt),
                static_cast<std::int64_t>(ru.ru_majflt),
            };
        }

        inline void yield() noexcept
        {
            (void)::sched_yield();
        }
    } // namespace this_thread

} // namespace osal
} // namespace mar

#endif //! IMPL__OSAL__THREAD_IMPL_HPP
