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
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <pthread.h>
#include <sched.h>
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/osal/thread.hpp"

namespace {

using mar::osal::CPUSet;
using mar::osal::lockProcessMemory;
using mar::osal::PageFaultStats;
using mar::osal::SchedPolicy;
using mar::osal::Thread;
using mar::osal::ThreadOption;
using mar::osal::unlockProcessMemory;
namespace osal_this_thread = mar::osal::this_thread;

static_assert(!std::is_copy_constructible_v<Thread>);
static_assert(!std::is_copy_assignable_v<Thread>);
static_assert(std::is_nothrow_move_constructible_v<Thread>);
static_assert(std::is_nothrow_move_assignable_v<Thread>);
static_assert(std::is_nothrow_swappable_v<Thread>);
static_assert(CPUSet::kMaxCPUs == static_cast<std::size_t>(CPU_SETSIZE));
static_assert(ThreadOption::kMaxNameLength == 15U);

struct MemberTarget {
    std::atomic<int> sum { 0 };

    void accumulate(int a, int b) noexcept
    {
        sum.fetch_add(a + b, std::memory_order_relaxed);
    }
};

struct ThrowingCopyArg {
    bool should_throw { false };

    explicit ThrowingCopyArg(bool flag = false) noexcept: should_throw(flag) {}

    ThrowingCopyArg(const ThrowingCopyArg& other): should_throw(other.should_throw)
    {
        if (should_throw)
        {
            throw std::runtime_error("intentional copy failure");
        }
    }

    ThrowingCopyArg(ThrowingCopyArg&&) noexcept = default;
    ThrowingCopyArg& operator=(const ThrowingCopyArg&) = default;
    ThrowingCopyArg& operator=(ThrowingCopyArg&&) noexcept = default;
};

[[gnu::noinline]] void touchStackWindow(std::size_t bytes) noexcept
{
    constexpr std::size_t kStep = 4096U;
    if (bytes == 0U)
    {
        return;
    }
    volatile std::byte buf[kStep];
    buf[0] = std::byte { 0x5A };
    buf[kStep - 1U] = std::byte { 0xA5 };
    if (bytes > kStep)
    {
        touchStackWindow(bytes - kStep);
    }
    buf[0] = std::byte { 0x33 };
    (void)buf[0];
}

std::vector<std::size_t> getAllowedOnlineCpus()
{
    std::vector<std::size_t> cpus;
    const ThreadOption current = osal_this_thread::getOption();
    if (current.affinity.has_value())
    {
        for (std::size_t cpu = 0U; cpu < CPUSet::kMaxCPUs; ++cpu)
        {
            if (current.affinity->contains(cpu))
            {
                cpus.push_back(cpu);
            }
        }
    }
    return cpus;
}

TEST(ThreadTest, CpuSetOperationsAndBounds)
{
    CPUSet empty_set;
    EXPECT_TRUE(empty_set.empty());
    EXPECT_EQ(empty_set.getCount(), 0U);
    EXPECT_FALSE(empty_set.contains(0U));
    EXPECT_FALSE(empty_set.contains(CPUSet::kMaxCPUs));
    EXPECT_FALSE(empty_set.contains(CPUSet::kMaxCPUs + 100U));

    CPUSet single_zero = CPUSet::single(0U);
    EXPECT_FALSE(single_zero.empty());
    EXPECT_EQ(single_zero.getCount(), 1U);
    EXPECT_TRUE(single_zero.contains(0U));
    EXPECT_FALSE(single_zero.contains(1U));

    CPUSet built;
    built.add(0U).add(2U).add(2U);
    EXPECT_EQ(built.getCount(), 2U);
    EXPECT_TRUE(built.contains(0U));
    EXPECT_TRUE(built.contains(2U));
    EXPECT_FALSE(built.contains(1U));

    CPUSet other;
    other.add(2U).add(0U);
    EXPECT_EQ(built, other);
    EXPECT_NE(built, single_zero);
    EXPECT_EQ(CPU_ISSET(0, &built.getNativeHandle()), 1);
    EXPECT_EQ(CPU_ISSET(2, &built.getNativeHandle()), 1);

    EXPECT_THROW((void)CPUSet::single(CPUSet::kMaxCPUs), std::out_of_range);
    EXPECT_THROW((void)built.add(CPUSet::kMaxCPUs), std::out_of_range);
}

TEST(ThreadTest, OptionValidationAndPriorityBounds)
{
    EXPECT_EQ(ThreadOption::getMinPriority(SchedPolicy::Other), 0);
    EXPECT_EQ(ThreadOption::getMaxPriority(SchedPolicy::Other), 0);
    EXPECT_EQ(ThreadOption::getMinPriority(SchedPolicy::Batch), 0);
    EXPECT_EQ(ThreadOption::getMaxPriority(SchedPolicy::Batch), 0);
    EXPECT_EQ(ThreadOption::getMinPriority(SchedPolicy::Idle), 0);
    EXPECT_EQ(ThreadOption::getMaxPriority(SchedPolicy::Idle), 0);

    const int fifo_min = ThreadOption::getMinPriority(SchedPolicy::FIFO);
    const int fifo_max = ThreadOption::getMaxPriority(SchedPolicy::FIFO);
    const int rr_min = ThreadOption::getMinPriority(SchedPolicy::RR);
    const int rr_max = ThreadOption::getMaxPriority(SchedPolicy::RR);
    EXPECT_GE(fifo_min, 1);
    EXPECT_GE(fifo_max, fifo_min);
    EXPECT_GE(rr_min, 1);
    EXPECT_GE(rr_max, rr_min);

    const auto bad_policy = static_cast<SchedPolicy>(99);
    EXPECT_THROW((void)ThreadOption::getMinPriority(bad_policy), std::invalid_argument);
    EXPECT_THROW((void)ThreadOption::getMaxPriority(bad_policy), std::invalid_argument);

    ThreadOption valid_default {};
    EXPECT_NO_THROW(valid_default.validate());

    ThreadOption too_long_name {};
    too_long_name.name = "0123456789abcdef";
    EXPECT_THROW(too_long_name.validate(), std::invalid_argument);

    ThreadOption embedded_nul {};
    embedded_nul.name = std::string("abc\0def", 7U);
    EXPECT_THROW(embedded_nul.validate(), std::invalid_argument);

    ThreadOption invalid_policy_opt {};
    invalid_policy_opt.policy = bad_policy;
    EXPECT_THROW(invalid_policy_opt.validate(), std::invalid_argument);

    ThreadOption non_rt_with_prio {};
    non_rt_with_prio.policy = SchedPolicy::Other;
    non_rt_with_prio.priority = 1;
    EXPECT_THROW(non_rt_with_prio.validate(), std::invalid_argument);

    ThreadOption rt_low_prio {};
    rt_low_prio.policy = SchedPolicy::FIFO;
    rt_low_prio.priority = fifo_min - 1;
    EXPECT_THROW(rt_low_prio.validate(), std::invalid_argument);

    ThreadOption rt_high_prio {};
    rt_high_prio.policy = SchedPolicy::RR;
    rt_high_prio.priority = rr_max + 1;
    EXPECT_THROW(rt_high_prio.validate(), std::invalid_argument);

    ThreadOption rt_with_nice {};
    rt_with_nice.policy = SchedPolicy::FIFO;
    rt_with_nice.priority = fifo_min;
    rt_with_nice.nice = 0;
    EXPECT_THROW(rt_with_nice.validate(), std::invalid_argument);

    ThreadOption idle_with_nice {};
    idle_with_nice.policy = SchedPolicy::Idle;
    idle_with_nice.nice = 5;
    EXPECT_THROW(idle_with_nice.validate(), std::invalid_argument);

    ThreadOption bad_nice_low {};
    bad_nice_low.nice = -21;
    EXPECT_THROW(bad_nice_low.validate(), std::invalid_argument);

    ThreadOption bad_nice_high {};
    bad_nice_high.nice = 20;
    EXPECT_THROW(bad_nice_high.validate(), std::invalid_argument);

    ThreadOption empty_aff {};
    empty_aff.affinity = CPUSet {};
    EXPECT_THROW(empty_aff.validate(), std::invalid_argument);

    const std::size_t min_stack = Thread::getMinStackSize();
    EXPECT_GT(min_stack, 0U);
    ThreadOption tiny_stack {};
    tiny_stack.stack_size = min_stack - 1U;
    EXPECT_THROW(tiny_stack.validate(), std::invalid_argument);

    ThreadOption overflow_stack {};
    overflow_stack.stack_size = std::numeric_limits<std::size_t>::max();
    EXPECT_THROW(overflow_stack.validate(), std::invalid_argument);

    ThreadOption unaligned_stack {};
    unaligned_stack.stack_size = min_stack + 123U;
    EXPECT_NO_THROW(unaligned_stack.validate());

    ThreadOption excessive_prefault {};
    excessive_prefault.stack_size = std::max(ThreadOption::kDefaultStackSize, min_stack * 2U);
    excessive_prefault.prefault_bytes = excessive_prefault.stack_size - 4096U;
    EXPECT_THROW(excessive_prefault.validate(), std::invalid_argument);

    ThreadOption zero_stack_with_prefault {};
    zero_stack_with_prefault.stack_size = 0U;
    zero_stack_with_prefault.prefault_bytes = 32U * 1024U;
    EXPECT_NO_THROW(zero_stack_with_prefault.validate());

    ThreadOption eq_a {};
    eq_a.name = "worker";
    eq_a.nice = 3;
    eq_a.affinity = CPUSet::single(0U);
    ThreadOption eq_b = eq_a;
    EXPECT_EQ(eq_a, eq_b);
    eq_b.name = "other";
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.policy = SchedPolicy::Batch;
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.priority = 1;
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.nice = std::nullopt;
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.nice = 4;
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.affinity = std::nullopt;
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.affinity = CPUSet::single(1U);
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.stack_size = 65536U;
    EXPECT_NE(eq_a, eq_b);
    eq_b = eq_a;
    eq_b.prefault_bytes = 8192U;
    EXPECT_NE(eq_a, eq_b);
    ThreadOption eq_empty_a {};
    ThreadOption eq_empty_b {};
    EXPECT_EQ(eq_empty_a, eq_empty_b);
}

TEST(ThreadTest, ConstructionOverloadsMoveOnlyArgsMemberFnRefAndOptionArg)
{
    EXPECT_GE(Thread::getHardwareConcurrency(), 1U);

    // 1. Zero-arg callable with default option
    std::atomic<int> flag { 0 };
    {
        Thread t([&flag]() { flag.store(1, std::memory_order_release); });
        EXPECT_TRUE(t.joinable());
        EXPECT_GT(t.getTID(), 0);
        EXPECT_NE(t.getTID(), osal_this_thread::getTID());
    }
    EXPECT_EQ(flag.load(std::memory_order_acquire), 1);

    // 2. Zero-arg callable with inline ThreadOption
    std::string observed_name;
    {
        Thread t(
            [&observed_name]() { observed_name = osal_this_thread::getOption().name; },
            ThreadOption { .name = "inline_opt" }
        );
        t.join();
        EXPECT_FALSE(t.joinable());
        EXPECT_EQ(t.getTID(), 0);
    }
    EXPECT_EQ(observed_name, "inline_opt");

    // 3. Variadic arguments + std::ref + move-only argument without trailing option
    int output = 0;
    auto unique_val = std::make_unique<int>(35);
    Thread t_args(
        [](std::unique_ptr<int> ptr, int addend, int& out) { out = *ptr + addend; },
        std::move(unique_val),
        7,
        std::ref(output)
    );
    t_args.join();
    EXPECT_EQ(output, 42);

    // 4. Variadic arguments with trailing ThreadOption
    int trail_result = 0;
    std::string trail_name;
    ThreadOption trail_opt {};
    trail_opt.name = "trail_opt";
    Thread t_trail(
        [&trail_name](int a, int b, int& out) {
            out = a * b;
            trail_name = osal_this_thread::getOption().name;
        },
        6,
        7,
        std::ref(trail_result),
        trail_opt
    );
    t_trail.join();
    EXPECT_EQ(trail_result, 42);
    EXPECT_EQ(trail_name, "trail_opt");

    // 5. Move-only callable
    auto cap = std::make_unique<int>(99);
    std::atomic<int> move_fn_out { 0 };
    Thread t_move_fn(
        [p = std::move(cap), &move_fn_out]() { move_fn_out.store(*p, std::memory_order_release); },
        ThreadOption { .name = "move_fn" }
    );
    t_move_fn.join();
    EXPECT_EQ(move_fn_out.load(std::memory_order_acquire), 99);

    // 6. Member function pointer + object pointer + trailing ThreadOption
    MemberTarget target;
    Thread t_member(&MemberTarget::accumulate, &target, 19, 23, ThreadOption { .name = "mem_fn" });
    t_member.join();
    EXPECT_EQ(target.sum.load(std::memory_order_relaxed), 42);

    // 7. Callable whose own argument is ThreadOption
    std::string passed_opt_name;
    ThreadOption payload_opt {};
    payload_opt.name = "payload_only";
    Thread t_opt_arg(
        [&passed_opt_name](const ThreadOption& o) { passed_opt_name = o.name; },
        payload_opt
    );
    t_opt_arg.join();
    EXPECT_EQ(passed_opt_name, "payload_only");

    // 8. Callable taking ThreadOption plus trailing ThreadOption for the thread itself
    std::string payload_name_2;
    std::string thread_name_2;
    ThreadOption runtime_opt {};
    runtime_opt.name = "runner_opt";
    Thread t_opt_both(
        [&payload_name_2, &thread_name_2](const ThreadOption& o) {
            payload_name_2 = o.name;
            thread_name_2 = osal_this_thread::getOption().name;
        },
        payload_opt,
        runtime_opt
    );
    t_opt_both.join();
    EXPECT_EQ(payload_name_2, "payload_only");
    EXPECT_EQ(thread_name_2, "runner_opt");
}

TEST(ThreadTest, LifecycleMoveSwapJoinErrorsAndSelfJoinDeadlock)
{
    Thread empty;
    EXPECT_FALSE(empty.joinable());
    EXPECT_EQ(empty.getTID(), 0);
    EXPECT_THROW(empty.join(), std::logic_error);

    std::atomic<bool> gate { false };
    Thread t1([&gate]() {
        while (!gate.load(std::memory_order_acquire))
        {
            osal_this_thread::yield();
        }
    });
    const pid_t tid1 = t1.getTID();
    const pthread_t native1 = t1.getNativeHandle();
    ASSERT_TRUE(t1.joinable());
    ASSERT_GT(tid1, 0);

    Thread t2(std::move(t1));
    EXPECT_FALSE(t1.joinable());
    EXPECT_EQ(t1.getTID(), 0);
    EXPECT_TRUE(t2.joinable());
    EXPECT_EQ(t2.getTID(), tid1);
    EXPECT_NE(::pthread_equal(t2.getNativeHandle(), native1), 0);

    Thread t3;
    swap(t2, t3);
    EXPECT_FALSE(t2.joinable());
    EXPECT_TRUE(t3.joinable());
    EXPECT_EQ(t3.getTID(), tid1);

    // Move assignment over an already joinable thread joins the previous thread automatically
    std::atomic<bool> finished_first { false };
    Thread receiver([&finished_first]() {
        osal_this_thread::yield();
        finished_first.store(true, std::memory_order_release);
    });
    gate.store(true, std::memory_order_release);
    receiver = std::move(t3);
    EXPECT_TRUE(finished_first.load(std::memory_order_acquire));
    EXPECT_FALSE(t3.joinable());
    ASSERT_TRUE(receiver.joinable());
    Thread& receiver_self = receiver;
    receiver = std::move(receiver_self);
    ASSERT_TRUE(receiver.joinable());
    receiver.join();
    EXPECT_FALSE(receiver.joinable());
    EXPECT_THROW(receiver.join(), std::logic_error);

    // Self-join must fail fast with EDEADLK
    std::atomic<int> self_join_err { 0 };
    std::atomic<bool> handle_published { false };
    Thread self_holder;
    self_holder = Thread([&self_holder, &handle_published, &self_join_err]() {
        while (!handle_published.load(std::memory_order_acquire))
        {
            osal_this_thread::yield();
        }
        try
        {
            self_holder.join();
        } catch (const std::system_error& ex)
        {
            self_join_err.store(ex.code().value(), std::memory_order_release);
        }
    });
    handle_published.store(true, std::memory_order_release);
    self_holder.join();
    EXPECT_EQ(self_join_err.load(std::memory_order_acquire), EDEADLK);
}

TEST(ThreadTest, StartupFailureReapsChildAndPreservesStrongExceptionSafety)
{
    // 1. Copy-construction exception while moving/copying args onto child frame
    ThrowingCopyArg bomb(true);
    std::atomic<bool> body_ran { false };
    EXPECT_THROW(
        (void)Thread([&body_ran](ThrowingCopyArg) { body_ran.store(true); }, bomb),
        std::runtime_error
    );
    EXPECT_FALSE(body_ran.load());

    // 2. Invalid stack prefault when stack_size == 0 (detected inside child trampoline)
    ThreadOption huge_prefault {};
    huge_prefault.stack_size = 0U;
    huge_prefault.prefault_bytes = std::numeric_limits<std::size_t>::max() / 2U;
    EXPECT_THROW((void)Thread([]() {}, huge_prefault), std::invalid_argument);

    // 3. Unprivileged negative nice fails in child trampoline and throws std::system_error
    //    (or succeeds when running with CAP_SYS_NICE)
    ThreadOption neg_nice {};
    neg_nice.name = "neg_nice";
    neg_nice.policy = SchedPolicy::Other;
    neg_nice.nice = -20;
    try
    {
        Thread t_nice([]() {}, neg_nice);
        t_nice.join();
    } catch (const std::system_error& ex)
    {
        EXPECT_TRUE(ex.code().value() == EACCES || ex.code().value() == EPERM);
    }
}

TEST(ThreadTest, SchedulingPoliciesNiceAffinityNamingAndThisThreadOption)
{
    const std::vector<std::size_t> allowed_cpus = getAllowedOnlineCpus();
    ASSERT_FALSE(allowed_cpus.empty());
    const std::size_t pinned_cpu = allowed_cpus.front();

    // Batch + positive nice (raising nice is always permitted without CAP_SYS_NICE)
    ThreadOption batch_opt {};
    batch_opt.name = "batch_worker";
    batch_opt.policy = SchedPolicy::Batch;
    batch_opt.nice = 5;
    batch_opt.affinity = CPUSet::single(pinned_cpu);
    batch_opt.stack_size =
        std::max(ThreadOption::kDefaultStackSize, Thread::getMinStackSize() * 2U) + 123U;

    ThreadOption observed_batch {};
    int observed_cpu = -1;
    pid_t observed_tid = 0;
    Thread batch_thread(
        [&observed_batch, &observed_cpu, &observed_tid]() {
            observed_batch = osal_this_thread::getOption();
            observed_cpu = osal_this_thread::getCurrentCPU();
            observed_tid = osal_this_thread::getTID();
        },
        batch_opt
    );
    const pid_t parent_seen_tid = batch_thread.getTID();
    batch_thread.join();

    EXPECT_EQ(parent_seen_tid, observed_tid);
    EXPECT_EQ(observed_batch.name, "batch_worker");
    EXPECT_EQ(observed_batch.policy, SchedPolicy::Batch);
    EXPECT_EQ(observed_batch.priority, 0);
    ASSERT_TRUE(observed_batch.nice.has_value());
    EXPECT_EQ(*observed_batch.nice, 5);
    ASSERT_TRUE(observed_batch.affinity.has_value());
    EXPECT_EQ(*observed_batch.affinity, CPUSet::single(pinned_cpu));
    EXPECT_EQ(observed_cpu, static_cast<int>(pinned_cpu));
    EXPECT_GE(observed_batch.stack_size, batch_opt.stack_size);
    const long page_size = ::sysconf(_SC_PAGESIZE);
    if (page_size > 0)
    {
        EXPECT_EQ(observed_batch.stack_size % static_cast<std::size_t>(page_size), 0U);
    }
    EXPECT_NO_THROW(observed_batch.validate());

    // Idle policy
    ThreadOption idle_opt {};
    idle_opt.name = "idle_worker";
    idle_opt.policy = SchedPolicy::Idle;
    ThreadOption observed_idle {};
    Thread idle_thread(
        [&observed_idle]() { observed_idle = osal_this_thread::getOption(); },
        idle_opt
    );
    idle_thread.join();
    EXPECT_EQ(observed_idle.name, "idle_worker");
    EXPECT_EQ(observed_idle.policy, SchedPolicy::Idle);
    EXPECT_EQ(observed_idle.priority, 0);
    EXPECT_FALSE(observed_idle.nice.has_value());

    // Runtime reconfiguration via this_thread::setOption()
    ThreadOption runtime_observed {};
    int runtime_cpu = -1;
    const std::size_t target_cpu = allowed_cpus.back();
    Thread reconfig_thread([&runtime_observed, &runtime_cpu, target_cpu]() {
        ThreadOption next {};
        next.name = "reconfig_rt";
        next.policy = SchedPolicy::Batch;
        next.nice = 3;
        next.affinity = CPUSet::single(target_cpu);
        next.prefault_bytes = 12U * 1024U;
        osal_this_thread::setOption(next);
        runtime_observed = osal_this_thread::getOption();
        runtime_cpu = osal_this_thread::getCurrentCPU();

        ThreadOption bad_prefault {};
        bad_prefault.prefault_bytes = std::numeric_limits<std::size_t>::max() / 2U;
        EXPECT_THROW(osal_this_thread::setOption(bad_prefault), std::invalid_argument);
    });
    reconfig_thread.join();

    EXPECT_EQ(runtime_observed.name, "reconfig_rt");
    EXPECT_EQ(runtime_observed.policy, SchedPolicy::Batch);
    ASSERT_TRUE(runtime_observed.nice.has_value());
    EXPECT_EQ(*runtime_observed.nice, 3);
    ASSERT_TRUE(runtime_observed.affinity.has_value());
    EXPECT_EQ(*runtime_observed.affinity, CPUSet::single(target_cpu));
    EXPECT_EQ(runtime_cpu, static_cast<int>(target_cpu));

    // Strong exception safety: failed setOption() rolls back affinity and scheduling state
    bool rollback_verified = false;
    Thread rollback_thread([&rollback_verified, pinned_cpu, target_cpu]() {
        ThreadOption baseline {};
        baseline.name = "keep_me";
        baseline.policy = SchedPolicy::Batch;
        baseline.nice = 4;
        baseline.affinity = CPUSet::single(pinned_cpu);
        osal_this_thread::setOption(baseline);
        const ThreadOption before = osal_this_thread::getOption();

        // Fail at affinity with an offline/disallowed CPU
        if (!before.affinity.has_value() || !before.affinity->contains(CPUSet::kMaxCPUs - 1U))
        {
            ThreadOption bad_aff = before;
            bad_aff.name = "never_applied";
            bad_aff.policy = SchedPolicy::Idle;
            bad_aff.nice = std::nullopt;
            bad_aff.affinity = CPUSet::single(CPUSet::kMaxCPUs - 1U);
            EXPECT_THROW(osal_this_thread::setOption(bad_aff), std::system_error);
            const ThreadOption after_aff = osal_this_thread::getOption();
            EXPECT_EQ(after_aff.name, before.name);
            EXPECT_EQ(after_aff.policy, before.policy);
            EXPECT_EQ(after_aff.nice, before.nice);
            EXPECT_EQ(after_aff.affinity, before.affinity);
        }

        // Fail at schedule/nice after affinity update when running without CAP_SYS_NICE
        ThreadOption bad_nice {};
        bad_nice.name = "never_applied";
        bad_nice.policy = SchedPolicy::Other;
        bad_nice.nice = -20;
        bad_nice.affinity = CPUSet::single(target_cpu);
        try
        {
            osal_this_thread::setOption(bad_nice);
            rollback_verified = true;
        } catch (const std::system_error&)
        {
            const ThreadOption after_nice = osal_this_thread::getOption();
            EXPECT_EQ(after_nice.name, before.name);
            EXPECT_EQ(after_nice.policy, before.policy);
            EXPECT_EQ(after_nice.nice, before.nice);
            EXPECT_EQ(after_nice.affinity, before.affinity);
            rollback_verified = true;
        }
    });
    rollback_thread.join();
    EXPECT_TRUE(rollback_verified);
}

TEST(ThreadTest, StackPrefaultPreventsMinorFaultsInsideCriticalWindow)
{
    constexpr std::size_t kPrefaultBytes = 128U * 1024U;
    constexpr std::size_t kTouchBytes = 64U * 1024U;

    // Warm code pages and PLT bindings before measuring per-thread faults in the critical window
    touchStackWindow(4096U);
    (void)osal_this_thread::getPageFaultsNum();

    ThreadOption opt {};
    opt.name = "prefault_test";
    opt.stack_size = std::max(ThreadOption::kDefaultStackSize, Thread::getMinStackSize() * 4U);
    opt.prefault_bytes = kPrefaultBytes;

    PageFaultStats before {};
    PageFaultStats after {};
    Thread t(
        [&before, &after]() {
            before = osal_this_thread::getPageFaultsNum();
            touchStackWindow(kTouchBytes);
            after = osal_this_thread::getPageFaultsNum();
        },
        opt
    );
    t.join();

    EXPECT_GE(before.minor_faults, 0);
    EXPECT_GE(before.major_faults, 0);
    EXPECT_EQ(after.major_faults, before.major_faults);
    // Without ASan instrumentation, touching within the prefaulted stack window produces 0 minor
    // faults. Under sanitizers, interceptor/shadow pages may fault independently.
#if defined(__has_feature)
#    define MINIAWARCH_TEST_ASAN_OR_TSAN \
        (__has_feature(address_sanitizer) || __has_feature(thread_sanitizer))
#elif defined(__SANITIZE_ADDRESS__) || defined(__SANITIZE_THREAD__)
#    define MINIAWARCH_TEST_ASAN_OR_TSAN 1
#else
#    define MINIAWARCH_TEST_ASAN_OR_TSAN 0
#endif
#if !MINIAWARCH_TEST_ASAN_OR_TSAN
    EXPECT_EQ(after.minor_faults, before.minor_faults);
#endif
#undef MINIAWARCH_TEST_ASAN_OR_TSAN
}

TEST(ThreadTest, RealtimePoliciesAndMemoryLockBehavior)
{
    EXPECT_THROW(lockProcessMemory(0), std::invalid_argument);
    EXPECT_THROW(lockProcessMemory(0x40000000), std::invalid_argument);

    // Probe real-time Fifo/RR scheduling (verifies either kernel activation or fail-fast EPERM)
    for (const SchedPolicy rt_policy: { SchedPolicy::FIFO, SchedPolicy::RR })
    {
        ThreadOption rt_opt {};
        rt_opt.name = (rt_policy == SchedPolicy::FIFO) ? "rt_fifo" : "rt_rr";
        rt_opt.policy = rt_policy;
        rt_opt.priority = ThreadOption::getMinPriority(rt_policy);

        try
        {
            ThreadOption observed {};
            int raw_policy_with_flags = -1;
            Thread rt_thread(
                [&observed, &raw_policy_with_flags]() {
                    observed = osal_this_thread::getOption();
                    raw_policy_with_flags = ::sched_getscheduler(0);
                },
                rt_opt
            );
            rt_thread.join();

            EXPECT_EQ(observed.policy, rt_policy);
            EXPECT_EQ(observed.priority, rt_opt.priority);
            EXPECT_FALSE(observed.nice.has_value());
            EXPECT_EQ(observed.name, rt_opt.name);
#ifdef SCHED_RESET_ON_FORK
            EXPECT_NE(raw_policy_with_flags & SCHED_RESET_ON_FORK, 0);
#endif
        } catch (const std::system_error& ex)
        {
            EXPECT_EQ(ex.code().value(), EPERM);
        }

        // Also exercise applyCurrentThreadSchedule RT path via this_thread::setOption()
        Thread rt_probe([&rt_opt, rt_policy]() {
            try
            {
                osal_this_thread::setOption(rt_opt);
                const ThreadOption obs = osal_this_thread::getOption();
                EXPECT_EQ(obs.policy, rt_policy);
                EXPECT_EQ(obs.priority, rt_opt.priority);
            } catch (const std::system_error& ex)
            {
                EXPECT_EQ(ex.code().value(), EPERM);
            }
        });
        rt_probe.join();
    }

    // Direct parent-process munlockall() is a safe no-op when no pages are locked
    EXPECT_NO_THROW(unlockProcessMemory());

    // Run mlockall/munlockall inside a forked child to avoid altering test process RLIMIT state
    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0)
    {
        int exit_code = 0;
        try
        {
            lockProcessMemory(MCL_CURRENT);
            unlockProcessMemory();
        } catch (const std::system_error& ex)
        {
            const int err = ex.code().value();
            if (err != EPERM && err != ENOMEM)
            {
                exit_code = 2;
            }
        } catch (...)
        {
            exit_code = 3;
        }
        ::_exit(exit_code);
    }

    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
}

[[gnu::noinline]] void consumeStackAndTryPrefault(
    std::size_t prefault_bytes,
    std::atomic<bool>& rejected
)
{
    volatile std::byte frame[96U * 1024U];
    for (std::size_t off = 0U; off < sizeof(frame); off += 4096U)
    {
        frame[off] = static_cast<std::byte>(off & 0xFFU);
    }
    frame[sizeof(frame) - 1U] = std::byte { 0x22 };
    __asm__ __volatile__("" : : "r"(frame) : "memory");

    ThreadOption req {};
    req.stack_size = 0U;
    req.prefault_bytes = prefault_bytes;
    try
    {
        osal_this_thread::setOption(req);
    } catch (const std::invalid_argument&)
    {
        rejected.store(true, std::memory_order_release);
    }
    frame[0] = std::byte { 0x33 };
    __asm__ __volatile__("" : : "r"(frame) : "memory");
}

TEST(ThreadTest, SetOptionPrefaultAccountsForConsumedStackDepth)
{
    constexpr std::size_t kStackSize = 256U * 1024U;

    std::atomic<bool> rejected { false };
    ThreadOption launch_opt {};
    launch_opt.stack_size = kStackSize;

    Thread worker(
        [&]() {
            const std::size_t actual_stack = osal_this_thread::getOption().stack_size;
            const std::size_t guard =
                std::max(ThreadOption::kPrefaultGuardMargin, Thread::getMinStackSize());
            ASSERT_GT(actual_stack, guard + 32U * 1024U);
            const std::size_t oversized_after_depth = actual_stack - guard - 16U * 1024U;

            consumeStackAndTryPrefault(oversized_after_depth, rejected);
        },
        launch_opt
    );
    worker.join();
    EXPECT_TRUE(rejected.load(std::memory_order_acquire));
}

} // namespace
