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
#include <memory>
#include <stdexcept>
#include <string>
#include <type_traits>

// POSIX headers
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/service.hpp"
#include "miniawarch/core/executor.hpp"
#include "miniawarch/core/rt_node.hpp"
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/time.hpp"

namespace {

using mar::comm::ipc::ServiceClient;
using mar::core::ExecGroupOption;
using mar::core::ExecMode;
using mar::core::Executor;
using mar::core::ExecutorOption;
using mar::core::FaultPolicy;
using mar::core::LifecycleCommand;
using mar::core::LifecycleService;
using mar::core::LifecycleServiceRequest;
using mar::core::LifecycleState;
using mar::core::LifecycleTransition;
using mar::core::NodeExecOption;
using mar::core::RTNode;
using mar::core::RTNodeOption;
using mar::core::RTNodeStats;
using mar::core::TransitionStatus;
using mar::osal::Duration;
using mar::osal::EventMask;
using mar::osal::MonotonicTimePoint;
using mar::osal::TickInfo;
using mar::osal::WaitSet;
using mar::osal::WaitStatus;

static_assert(!std::is_copy_constructible_v<RTNode>);
static_assert(!std::is_move_constructible_v<RTNode>);
static_assert(std::is_nothrow_destructible_v<RTNode>);
static_assert(std::is_same_v<RTNode::Ptr, std::unique_ptr<RTNode>>);

template<typename Predicate>
bool waitForPredicate(Predicate&& pred, Duration timeout)
{
    const MonotonicTimePoint deadline = MonotonicTimePoint::now() + timeout;
    while (MonotonicTimePoint::now() < deadline)
    {
        if (pred())
        {
            return true;
        }
        mar::osal::sleepFor(Duration::fromMilliseconds(2));
    }
    return pred();
}

class CountingRTNode final: public RTNode {
public:
    explicit CountingRTNode(std::string_view name, RTNodeOption opt = {}):
        RTNode(name, std::move(opt))
    {}

    std::atomic<int> ticks { 0 };
    std::atomic<int> safe_entries { 0 };
    std::atomic<int> error_entries { 0 };
    std::atomic<int> stop_entries { 0 };
    std::atomic<int> shutdown_entries { 0 };
    std::atomic<int> fail_on_tick { -1 };
    std::atomic<bool> allow_recover { true };
    std::atomic<pid_t> last_tick_tid { 0 };

protected:
    void tick(const TickInfo&) override
    {
        last_tick_tid.store(mar::osal::this_thread::getTID(), std::memory_order_relaxed);
        const int n = ticks.fetch_add(1, std::memory_order_acq_rel) + 1;
        if (fail_on_tick.load(std::memory_order_acquire) == n)
        {
            throw std::runtime_error("injected RTNode tick fault");
        }
    }

    void enterSafeState() override
    {
        safe_entries.fetch_add(1, std::memory_order_relaxed);
    }

    void onError(LifecycleState) override
    {
        error_entries.fetch_add(1, std::memory_order_relaxed);
    }

    void onStop() override
    {
        stop_entries.fetch_add(1, std::memory_order_relaxed);
    }

    void onShutdown() override
    {
        shutdown_entries.fetch_add(1, std::memory_order_relaxed);
    }

    bool onRecover() override
    {
        return allow_recover.load(std::memory_order_acquire);
    }
};

TEST(RTNodeTest, OptionValidation)
{
    {
        RTNodeOption bad {};
        bad.period = Duration::zero();
        EXPECT_THROW(RTNode("bad_period", bad), std::invalid_argument);
    }
    {
        RTNodeOption bad {};
        bad.period = Duration::fromMilliseconds(5);
        bad.spin_tail = Duration::fromNanoseconds(-1);
        EXPECT_THROW(RTNode("bad_spin_neg", bad), std::invalid_argument);
    }
    {
        RTNodeOption bad {};
        bad.period = Duration::fromMilliseconds(5);
        bad.spin_tail = Duration::fromMilliseconds(5);
        EXPECT_THROW(RTNode("bad_spin_eq", bad), std::invalid_argument);
    }
    {
        RTNodeOption bad {};
        bad.thread_option.name = "name_longer_than_15_bytes";
        EXPECT_THROW(RTNode("bad_tname", bad), std::invalid_argument);
    }
}

TEST(RTNodeTest, TwoPhaseStartStopRecoverAndShutdownLifecycle)
{
    RTNodeOption opt {};
    opt.period = Duration::fromMilliseconds(4);
    opt.spin_tail = Duration::fromMicroseconds(300);
    opt.thread_option.name = "rt_loop_test";
    opt.page_fault_sample_interval = 2ULL;

    CountingRTNode node("rt/controller", opt);
    EXPECT_TRUE(node.isSelfDriven());
    EXPECT_EQ(node.getPeriod(), Duration::fromMilliseconds(4));
    EXPECT_EQ(node.getSpinTail(), Duration::fromMicroseconds(300));
    EXPECT_EQ(node.getWorkerTID(), 0);

    ASSERT_TRUE(node.initialize().ok());
    const pid_t worker_tid = node.getWorkerTID();
    EXPECT_GT(worker_tid, 0);
    EXPECT_NE(worker_tid, mar::osal::this_thread::getTID());
    mar::osal::sleepFor(Duration::fromMilliseconds(15));
    EXPECT_EQ(node.ticks.load(), 0);

    ASSERT_TRUE(node.start().ok());
    ASSERT_TRUE(
        waitForPredicate([&]() { return node.ticks.load() >= 5; }, Duration::fromSeconds(2))
    );
    EXPECT_EQ(node.last_tick_tid.load(), worker_tid);

    const RTNodeStats stats = node.getRTStats();
    EXPECT_GE(stats.cycle_count, 4ULL);
    node.resetRTStats();
    EXPECT_EQ(node.getRTStats().cycle_count, 0ULL);

    ASSERT_TRUE(node.stop().ok());
    EXPECT_EQ(node.stop_entries.load(), 1);
    const int stopped_ticks = node.ticks.load();
    mar::osal::sleepFor(Duration::fromMilliseconds(20));
    EXPECT_EQ(node.ticks.load(), stopped_ticks);

    node.fail_on_tick.store(stopped_ticks + 2, std::memory_order_release);
    ASSERT_TRUE(node.start().ok());
    ASSERT_TRUE(waitForPredicate([&]() { return node.isFaulted(); }, Duration::fromSeconds(2)));
    EXPECT_EQ(node.safe_entries.load(), 1);
    EXPECT_EQ(node.error_entries.load(), 1);

    node.fail_on_tick.store(-1, std::memory_order_release);
    ASSERT_TRUE(node.recover().ok());
    ASSERT_TRUE(node.start().ok());
    const int post_recover_base = node.ticks.load();
    ASSERT_TRUE(
        waitForPredicate(
            [&]() { return node.ticks.load() >= post_recover_base + 3; },
            Duration::fromSeconds(2)
        )
    );

    ASSERT_TRUE(node.shutdown().ok());
    EXPECT_EQ(node.getWorkerTID(), 0);
    EXPECT_EQ(node.shutdown_entries.load(), 1);
}

TEST(RTNodeTest, LongPeriodWakesImmediatelyOnStopAndDestructionSkipsCallbacks)
{
    RTNodeOption opt {};
    opt.period = Duration::fromSeconds(10);

    {
        CountingRTNode node("rt/slow_wakeup", opt);
        ASSERT_TRUE(node.initialize().ok());
        ASSERT_TRUE(node.start().ok());
        mar::osal::sleepFor(Duration::fromMilliseconds(15));

        const MonotonicTimePoint t0 = MonotonicTimePoint::now();
        ASSERT_TRUE(node.stop().ok());
        const Duration stop_elapsed = MonotonicTimePoint::now() - t0;
        EXPECT_LT(stop_elapsed, Duration::fromMilliseconds(500));
        EXPECT_EQ(node.stop_entries.load(), 1);
        ASSERT_TRUE(node.shutdown().ok());
    }

    std::atomic<int> cb_ticks { 0 };
    std::atomic<int> cb_stop { 0 };
    std::atomic<int> cb_shutdown { 0 };
    {
        RTNodeOption dopt {};
        dopt.period = Duration::fromMilliseconds(2);
        mar::core::Lifecycle::Callbacks cbs {};
        cbs.on_stop = [&]() { cb_stop.fetch_add(1, std::memory_order_relaxed); };
        cbs.on_shutdown = [&]() { cb_shutdown.fetch_add(1, std::memory_order_relaxed); };
        RTNode node(
            "rt/dtor_no_cb",
            std::move(cbs),
            [&](const TickInfo&) { cb_ticks.fetch_add(1, std::memory_order_relaxed); },
            dopt
        );
        ASSERT_TRUE(node.initialize().ok());
        ASSERT_TRUE(node.start().ok());
        ASSERT_TRUE(
            waitForPredicate([&]() { return cb_ticks.load() >= 3; }, Duration::fromSeconds(2))
        );
    }
    EXPECT_EQ(cb_stop.load(), 0);
    EXPECT_EQ(cb_shutdown.load(), 0);
}

TEST(RTNodeTest, RapidStopStartCyclesNeverStallWorker)
{
    RTNodeOption opt {};
    opt.period = Duration::fromMilliseconds(1);
    std::atomic<int> ticks { 0 };
    RTNode node(
        "rt/rapid_stop_start",
        mar::core::Lifecycle::Callbacks {},
        [&](const TickInfo&) { ticks.fetch_add(1, std::memory_order_relaxed); },
        opt
    );
    ASSERT_TRUE(node.initialize().ok());
    for (int i = 0; i < 20; ++i)
    {
        ASSERT_TRUE(node.start().ok());
        const int target = ticks.load(std::memory_order_relaxed) + 1;
        ASSERT_TRUE(
            waitForPredicate(
                [&]() { return ticks.load(std::memory_order_relaxed) >= target; },
                Duration::fromSeconds(2)
            )
        );
        ASSERT_TRUE(node.stop().ok());
    }
    ASSERT_TRUE(node.shutdown().ok());
}

TEST(RTNodeTest, SupervisedExecutionWithExecutorFaultPolicy)
{
    ExecutorOption exec_opt {};
    exec_opt.default_group.fault_policy = FaultPolicy::ShutdownAll;
    exec_opt.maintenance_poll_period = Duration::fromMilliseconds(5);
    Executor exec(exec_opt);

    RTNodeOption rt_opt {};
    rt_opt.period = Duration::fromMilliseconds(4);
    auto rt_node = std::make_unique<CountingRTNode>("rt/supervised", rt_opt);
    CountingRTNode* raw = rt_node.get();
    raw->fail_on_tick.store(3, std::memory_order_release);

    const NodeExecOption invalid_periodic {
        0U,
        ExecMode::Periodic,
        Duration::fromMilliseconds(4),
        0,
    };
    EXPECT_THROW(exec.addNode(*raw, invalid_periodic), std::invalid_argument);
    exec.addNode(std::move(rt_node), NodeExecOption { 0U, ExecMode::Supervised, {}, 0 });

    const MonotonicTimePoint t0 = MonotonicTimePoint::now();
    exec.spin();
    const Duration elapsed = MonotonicTimePoint::now() - t0;

    EXPECT_LT(elapsed, Duration::fromSeconds(2));
    EXPECT_TRUE(raw->isFinished());
    EXPECT_GE(raw->ticks.load(), 3);
    EXPECT_EQ(raw->safe_entries.load(), 1);
    EXPECT_EQ(raw->shutdown_entries.load(), 1);
}

TEST(RTNodeTest, InitFailureRollsBackWorkerAndTickSelfShutdownExitsCleanly)
{
    {
        RTNodeOption opt {};
        opt.period = Duration::fromMilliseconds(4);
        std::atomic<int> init_calls { 0 };
        mar::core::Lifecycle::Callbacks cbs {};
        cbs.on_init = [&]() {
            init_calls.fetch_add(1, std::memory_order_relaxed);
            return false;
        };
        RTNode node("rt/init_fail_false", std::move(cbs), {}, opt);
        const auto res = node.initialize();
        EXPECT_EQ(res.status, mar::core::TransitionStatus::Faulted);
        EXPECT_FALSE(node.isInitialized());
        EXPECT_EQ(init_calls.load(), 1);
        EXPECT_EQ(node.getWorkerTID(), 0);
        ASSERT_TRUE(node.shutdown().ok());
    }

    {
        RTNodeOption opt {};
        opt.period = Duration::fromMilliseconds(4);
        mar::core::Lifecycle::Callbacks cbs {};
        cbs.on_init = []() -> bool { throw std::runtime_error("user init failed"); };
        RTNode node("rt/init_fail_throw", std::move(cbs), {}, opt);
        const auto res = node.initialize();
        EXPECT_EQ(res.status, mar::core::TransitionStatus::Faulted);
        EXPECT_FALSE(node.isInitialized());
        EXPECT_EQ(node.getWorkerTID(), 0);
        ASSERT_TRUE(node.shutdown().ok());
    }

    {
        class SelfShutdownRTNode final: public RTNode {
        public:
            explicit SelfShutdownRTNode(std::string_view name, RTNodeOption opt):
                RTNode(name, std::move(opt))
            {}

            std::atomic<int> ticks { 0 };
            std::atomic<int> shutdowns { 0 };

        protected:
            void tick(const TickInfo&) override
            {
                const int n = ticks.fetch_add(1, std::memory_order_acq_rel) + 1;
                if (n == 2)
                {
                    (void)shutdown();
                }
            }

            void onShutdown() override
            {
                shutdowns.fetch_add(1, std::memory_order_relaxed);
            }
        };

        auto run_self_shutdown = [](std::string_view name, auto&& join_fn) {
            RTNodeOption opt {};
            opt.period = Duration::fromMilliseconds(2);
            SelfShutdownRTNode node(name, opt);
            ASSERT_TRUE(node.initialize().ok());
            ASSERT_GT(node.getWorkerTID(), 0);
            ASSERT_TRUE(node.start().ok());
            ASSERT_TRUE(
                waitForPredicate([&]() { return node.isFinished(); }, Duration::fromSeconds(2))
            );
            join_fn(node);
            EXPECT_EQ(node.getWorkerTID(), 0);
            EXPECT_EQ(node.ticks.load(), 2);
            EXPECT_EQ(node.shutdowns.load(), 1);
        };

        run_self_shutdown("rt/self_shutdown", [](SelfShutdownRTNode& node) {
            (void)node.shutdown();
        });
        for (const LifecycleTransition final_trans :
             { LifecycleTransition::Shutdown, LifecycleTransition::Stop })
        {
            run_self_shutdown("rt/self_shutdown_trans", [&](SelfShutdownRTNode& node) {
                const auto res = node.transition(final_trans);
                EXPECT_EQ(res.status, TransitionStatus::InvalidTransition);
            });
        }

        RTNodeOption svc_opt {};
        svc_opt.period = Duration::fromMilliseconds(2);
        svc_opt.node_option.enable_lifecycle_service = true;
        const std::string node_name =
            "rt/self_shutdown_svc_" + std::to_string(static_cast<long>(::getpid()));
        SelfShutdownRTNode svc_node(node_name, std::move(svc_opt));
        ASSERT_TRUE(svc_node.hasLifecycleService());
        ASSERT_TRUE(svc_node.initialize().ok());
        ASSERT_GT(svc_node.getWorkerTID(), 0);
        ASSERT_TRUE(svc_node.start().ok());
        ASSERT_TRUE(
            waitForPredicate([&]() { return svc_node.isFinished(); }, Duration::fromSeconds(2))
        );

        WaitSet<2> wait_set;
        ASSERT_TRUE(
            wait_set.addFD(svc_node.getLifecycleServiceWaitFD(), EventMask::Readable, 1U)
        );
        ServiceClient<LifecycleService> client(svc_node.getLifecycleServiceName());
        auto pending = client.callAsync(
            LifecycleServiceRequest { LifecycleCommand::Shutdown, {} },
            Duration::fromMilliseconds(500)
        );
        ASSERT_TRUE(pending.ok());
        ASSERT_EQ(wait_set.waitFor(Duration::fromMilliseconds(500)).status, WaitStatus::Ready);
        ASSERT_GE(svc_node.processLifecycleService(), 1U);
        const auto resp = pending.value->wait();
        ASSERT_TRUE(resp.ok());
        EXPECT_EQ(resp.value->snapshot.state, LifecycleState::Finished);
        EXPECT_EQ(svc_node.getWorkerTID(), 0);
        EXPECT_EQ(svc_node.ticks.load(), 2);
        EXPECT_EQ(svc_node.shutdowns.load(), 1);
    }
}

} // namespace
