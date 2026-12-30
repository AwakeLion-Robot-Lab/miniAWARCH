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
#include <cstddef>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <pthread.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/service.hpp"
#include "miniawarch/core/executor.hpp"
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/thread.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/logger.hpp"
#include "utils.hpp"

namespace {

using mar::core::ExecGroupOption;
using mar::core::ExecMode;
using mar::core::Executor;
using mar::core::ExecutorGroupStats;
using mar::core::ExecutorOption;
using mar::core::FaultPolicy;
using mar::core::LifecycleCommand;
using mar::core::LifecycleService;
using mar::core::LifecycleServiceRequest;
using mar::core::LifecycleState;
using mar::core::Node;
using mar::core::NodeExecOption;
using mar::core::NodeOption;
using mar::core::toString;
using mar::core::TransitionStatus;
using mar::core::WaitStrategy;

static_assert(!std::is_copy_constructible_v<Executor>);
static_assert(!std::is_copy_assignable_v<Executor>);
static_assert(!std::is_move_constructible_v<Executor>);
static_assert(!std::is_move_assignable_v<Executor>);
static_assert(std::is_nothrow_destructible_v<Executor>);
static_assert(std::is_same_v<Executor::Ptr, std::unique_ptr<Executor>>);
static_assert(std::is_same_v<mar::utils::Logger::Ptr, std::unique_ptr<mar::utils::Logger>>);
static_assert(noexcept(std::declval<Executor&>().requestStop()));
static_assert(noexcept(std::declval<Executor&>().stop()));
static_assert(noexcept(std::declval<const Executor&>().isRunning()));
static_assert(noexcept(std::declval<const Executor&>().isStopRequested()));
static_assert(noexcept(std::declval<const Executor&>().getGroupCount()));
static_assert(noexcept(std::declval<const Executor&>().getNodeCount()));
static_assert(noexcept(std::declval<const Executor&>().getGroupStats(0U)));
static_assert(noexcept(std::declval<Executor&>().resetStats()));

static_assert(toString(ExecMode::Periodic) == "Periodic");
static_assert(toString(ExecMode::EventDriven) == "EventDriven");
static_assert(toString(ExecMode::Supervised) == "Supervised");
static_assert(toString(static_cast<ExecMode>(99U)) == "Unknown");
static_assert(toString(WaitStrategy::WaitSet) == "WaitSet");
static_assert(toString(WaitStrategy::PeriodicTimer) == "PeriodicTimer");
static_assert(toString(static_cast<WaitStrategy>(99U)) == "Unknown");
static_assert(toString(FaultPolicy::Isolate) == "Isolate");
static_assert(toString(FaultPolicy::StopGroup) == "StopGroup");
static_assert(toString(FaultPolicy::ShutdownAll) == "ShutdownAll");
static_assert(toString(static_cast<FaultPolicy>(99U)) == "Unknown");

template<typename Predicate>
bool waitUntilCondition(Predicate&& pred, mar::osal::Duration timeout)
{
    const mar::osal::MonotonicTimePoint deadline = mar::osal::MonotonicTimePoint::now() + timeout;
    while (mar::osal::MonotonicTimePoint::now() < deadline)
    {
        if (pred())
        {
            return true;
        }
        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(2));
    }
    return pred();
}

struct EventRecorder {
    std::mutex mtx {};
    std::vector<std::string> events {};

    void record(std::string entry)
    {
        std::lock_guard<std::mutex> lock(mtx);
        events.push_back(std::move(entry));
    }

    std::vector<std::string> snapshot()
    {
        std::lock_guard<std::mutex> lock(mtx);
        return events;
    }
};

class TraceNode final: public Node {
public:
    TraceNode(
        std::string_view name,
        EventRecorder& recorder,
        bool fail_init = false,
        bool fail_start = false
    ):
        Node(name),
        recorder_(recorder),
        fail_init_(fail_init),
        fail_start_(fail_start)
    {}

    ~TraceNode() noexcept override
    {
        recorder_.record("dtor:" + std::string(getName()));
    }

    std::atomic<int> tick_calls { 0 };

protected:
    bool onInit() override
    {
        recorder_.record("init:" + std::string(getName()));
        return !fail_init_;
    }

    bool onStart() override
    {
        recorder_.record("start:" + std::string(getName()));
        return !fail_start_;
    }

    void tick(const mar::osal::TickInfo&) override
    {
        tick_calls.fetch_add(1, std::memory_order_relaxed);
    }

    void onStop() override
    {
        recorder_.record("stop:" + std::string(getName()));
    }

    void onShutdown() override
    {
        recorder_.record("shutdown:" + std::string(getName()));
    }

private:
    EventRecorder& recorder_;
    bool fail_init_ { false };
    bool fail_start_ { false };
};

class SelfDrivenNode final: public Node {
public:
    explicit SelfDrivenNode(std::string_view name): Node(name) {}

    ~SelfDrivenNode() noexcept override
    {
        stopWorker();
    }

    [[nodiscard]] bool isSelfDriven() const noexcept override
    {
        return true;
    }

    std::atomic<int> step_calls { 0 };
    std::atomic<int> internal_cycles { 0 };
    std::atomic<pid_t> worker_tid { 0 };

protected:
    bool onStart() override
    {
        stop_flag_.store(false, std::memory_order_release);
        worker_ = mar::osal::Thread([this]() {
            worker_tid.store(mar::osal::this_thread::getTID(), std::memory_order_release);
            while (!stop_flag_.load(std::memory_order_acquire))
            {
                if (isRunning())
                {
                    internal_cycles.fetch_add(1, std::memory_order_relaxed);
                }
                mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(3));
            }
        });
        return true;
    }

    void tick(const mar::osal::TickInfo&) override
    {
        step_calls.fetch_add(1, std::memory_order_relaxed);
    }

    void onBeforeStop() override
    {
        stopWorker();
    }

    void onBeforeError(LifecycleState) override
    {
        stopWorker();
    }

    void onBeforeShutdown() override
    {
        stopWorker();
    }

private:
    void stopWorker() noexcept
    {
        stop_flag_.store(true, std::memory_order_release);
        if (worker_.joinable() && worker_.getTID() != mar::osal::this_thread::getTID())
        {
            worker_.join();
        }
    }

    std::atomic<bool> stop_flag_ { false };
    mar::osal::Thread worker_ {};
};

class PipeReaderNode final: public Node {
public:
    PipeReaderNode(std::string_view name, int read_fd): Node(name), read_fd_(read_fd) {}

    std::atomic<int> bytes_read { 0 };

protected:
    void tick(const mar::osal::TickInfo&) override
    {
        char buf[32] {};
        const ssize_t n = ::read(read_fd_, buf, sizeof(buf));
        if (n > 0)
        {
            bytes_read.fetch_add(static_cast<int>(n), std::memory_order_acq_rel);
        }
    }

private:
    int read_fd_ { -1 };
};

class ScopedPipe {
public:
    ScopedPipe()
    {
        if (::pipe2(fds_, O_NONBLOCK | O_CLOEXEC) != 0)
        {
            throw std::runtime_error("pipe2 failed");
        }
    }

    ~ScopedPipe() noexcept
    {
        if (fds_[0] >= 0)
        {
            (void)::close(fds_[0]);
        }
        if (fds_[1] >= 0)
        {
            (void)::close(fds_[1]);
        }
    }

    ScopedPipe(const ScopedPipe&) = delete;
    ScopedPipe& operator=(const ScopedPipe&) = delete;

    [[nodiscard]] int readFD() const noexcept
    {
        return fds_[0];
    }

    [[nodiscard]] int writeFD() const noexcept
    {
        return fds_[1];
    }

private:
    int fds_[2] { -1, -1 };
};

struct StopGuard {
    Executor& exec;

    ~StopGuard() noexcept
    {
        exec.requestStop();
    }
};

std::atomic<Executor*> g_signal_executor { nullptr };

void handleStopSignal(int)
{
    Executor* exec = g_signal_executor.load(std::memory_order_acquire);
    if (exec != nullptr)
    {
        exec->requestStop();
    }
}

TEST(ExecutorTest, CompileTimeTraitsAndFormatting)
{
    ExecutorGroupStats lhs {};
    ExecutorGroupStats rhs {};
    EXPECT_EQ(lhs, rhs);
    rhs.cycle_count = 1ULL;
    EXPECT_NE(lhs, rhs);

    EXPECT_EQ(toString(ExecMode::Periodic), "Periodic");
    EXPECT_EQ(toString(ExecMode::EventDriven), "EventDriven");
    EXPECT_EQ(toString(ExecMode::Supervised), "Supervised");
    EXPECT_EQ(toString(static_cast<ExecMode>(42U)), "Unknown");

    EXPECT_EQ(toString(WaitStrategy::WaitSet), "WaitSet");
    EXPECT_EQ(toString(WaitStrategy::PeriodicTimer), "PeriodicTimer");
    EXPECT_EQ(toString(static_cast<WaitStrategy>(42U)), "Unknown");

    EXPECT_EQ(toString(FaultPolicy::Isolate), "Isolate");
    EXPECT_EQ(toString(FaultPolicy::StopGroup), "StopGroup");
    EXPECT_EQ(toString(FaultPolicy::ShutdownAll), "ShutdownAll");
    EXPECT_EQ(toString(static_cast<FaultPolicy>(42U)), "Unknown");
}

TEST(ExecutorTest, OptionAndRegistrationValidation)
{
    {
        ExecutorOption bad {};
        bad.default_group.wait_strategy = static_cast<WaitStrategy>(77U);
        EXPECT_THROW(Executor { bad }, std::invalid_argument);
    }
    {
        ExecutorOption bad {};
        bad.default_group.fault_policy = static_cast<FaultPolicy>(77U);
        EXPECT_THROW(Executor { bad }, std::invalid_argument);
    }
    {
        ExecutorOption bad {};
        bad.default_group.spin_tail = mar::osal::Duration::fromNanoseconds(-1);
        EXPECT_THROW(Executor { bad }, std::invalid_argument);
    }
    {
        ExecutorOption bad {};
        bad.maintenance_poll_period = mar::osal::Duration::zero();
        EXPECT_THROW(Executor { bad }, std::invalid_argument);
    }
    {
        ExecutorOption bad {};
        bad.lifecycle_service_batch = 0U;
        EXPECT_THROW(Executor { bad }, std::invalid_argument);
    }
    {
        ExecutorOption bad {};
        bad.default_group.thread_option.name = "name_longer_than_15_bytes";
        EXPECT_THROW(Executor { bad }, std::invalid_argument);
    }
    {
        ExecutorOption bad {};
        bad.maintenance_thread_option.name = "name_longer_than_15_bytes";
        EXPECT_THROW(Executor { bad }, std::invalid_argument);
    }

    Executor exec;
    EXPECT_EQ(exec.getGroupCount(), 1U);
    EXPECT_EQ(exec.getNodeCount(), 0U);
    EXPECT_FALSE(exec.isRunning());
    EXPECT_FALSE(exec.isStopRequested());

    ExecGroupOption pt_opt {};
    pt_opt.name = "pt_group";
    pt_opt.wait_strategy = WaitStrategy::PeriodicTimer;
    pt_opt.spin_tail = mar::osal::Duration::fromMilliseconds(2);
    const std::size_t pt_gid = exec.addGroup(pt_opt);
    EXPECT_EQ(pt_gid, 1U);
    EXPECT_EQ(exec.getGroupCount(), 2U);

    EXPECT_THROW(exec.addNode(Node::Ptr {}), std::invalid_argument);

    Node n1("n1");
    Node n2("n2");
    Node n3("n3");
    SelfDrivenNode self_node("self_drv");

    EXPECT_THROW(
        exec.addNode(
            n1,
            NodeExecOption { 99U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(
            n1,
            NodeExecOption {
                0U,
                static_cast<ExecMode>(99U),
                mar::osal::Duration::fromMilliseconds(5),
                0,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(n1, NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::zero(), 0 }),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(
            n1,
            NodeExecOption {
                0U,
                ExecMode::EventDriven,
                mar::osal::Duration::fromMilliseconds(-1),
                0,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(
            n1,
            NodeExecOption {
                0U,
                ExecMode::Supervised,
                mar::osal::Duration::fromMilliseconds(-1),
                0,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(
            self_node,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(
            self_node,
            NodeExecOption { 0U, ExecMode::EventDriven, mar::osal::Duration::zero(), 0 }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(
            self_node,
            NodeExecOption {
                0U,
                ExecMode::Supervised,
                mar::osal::Duration::fromMilliseconds(-1),
                0,
            }
        ),
        std::invalid_argument
    );

    EXPECT_THROW(
        exec.addNode(
            n1,
            NodeExecOption {
                pt_gid,
                ExecMode::Periodic,
                mar::osal::Duration::fromMilliseconds(2),
                0,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(n1, NodeExecOption { pt_gid, ExecMode::EventDriven, {}, 0 }),
        std::invalid_argument
    );
    exec.addNode(
        n1,
        NodeExecOption { pt_gid, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(10), 0 }
    );
    EXPECT_THROW(
        exec.addNode(
            n1,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(10), 0 }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addNode(
            n2,
            NodeExecOption {
                pt_gid,
                ExecMode::Periodic,
                mar::osal::Duration::fromMilliseconds(20),
                0,
            }
        ),
        std::invalid_argument
    );

    exec.addNode(n2, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
    exec.addNode(self_node, NodeExecOption { 0U, ExecMode::Supervised, {}, 0 });
    EXPECT_EQ(exec.getNodeCount(), 3U);

    mar::osal::Event ev1;
    mar::osal::Event moved_ev = std::move(ev1);
    EXPECT_THROW(exec.addEventTrigger(0U, ev1, n2), std::invalid_argument);
    EXPECT_THROW(exec.addEventTrigger(99U, moved_ev, n2), std::invalid_argument);
    EXPECT_THROW(exec.addEventTrigger(pt_gid, moved_ev, n1), std::invalid_argument);
    EXPECT_THROW(exec.addEventTrigger(0U, moved_ev, n1), std::invalid_argument);
    EXPECT_THROW(exec.addEventTrigger(0U, moved_ev, n3), std::invalid_argument);
    EXPECT_THROW(exec.addEventTrigger(0U, moved_ev, self_node), std::invalid_argument);
    exec.addEventTrigger(0U, moved_ev, n2);
    EXPECT_THROW(exec.addEventTrigger(0U, moved_ev, n2), std::invalid_argument);

    ScopedPipe pipe;
    EXPECT_THROW(
        exec.addFDTrigger(0U, -1, mar::osal::EventMask::Readable, n2),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addFDTrigger(0U, pipe.readFD(), mar::osal::EventMask::None, n2),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addFDTrigger(0U, pipe.readFD(), mar::osal::EventMask::Error, n2),
        std::invalid_argument
    );
    exec.addFDTrigger(0U, pipe.readFD(), mar::osal::EventMask::Readable, n2);
    EXPECT_THROW(
        exec.addFDTrigger(0U, pipe.readFD(), mar::osal::EventMask::Readable, n2),
        std::invalid_argument
    );

    EXPECT_THROW(
        exec.addMaintenance(mar::osal::Duration::zero(), []() {}),
        std::invalid_argument
    );
    EXPECT_THROW(
        exec.addMaintenance(mar::osal::Duration::fromMilliseconds(5), {}),
        std::invalid_argument
    );

    Executor cap_exec;
    for (std::size_t i = 1U; i < Executor::kMaxGroups; ++i)
    {
        EXPECT_EQ(cap_exec.addGroup(ExecGroupOption {}), i);
    }
    EXPECT_THROW((void)cap_exec.addGroup(ExecGroupOption {}), std::length_error);

    Executor fd_cap_exec;
    Node fd_node("fd_cap");
    fd_cap_exec.addNode(fd_node, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
    std::vector<mar::osal::Event> events;
    events.reserve(Executor::kMaxWaitEntries);
    for (std::size_t i = 0U; i < Executor::kMaxWaitEntries - 1U; ++i)
    {
        events.emplace_back();
        fd_cap_exec.addEventTrigger(0U, events.back(), fd_node);
    }
    events.emplace_back();
    EXPECT_THROW(fd_cap_exec.addEventTrigger(0U, events.back(), fd_node), std::length_error);

    Executor run_exec;
    Node run_node("run_node");
    run_exec.addNode(
        run_node,
        NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
    );
    run_exec.start();
    ASSERT_TRUE(run_exec.isRunning());
    EXPECT_THROW((void)run_exec.addGroup(ExecGroupOption {}), std::logic_error);
    EXPECT_THROW(run_exec.addNode(n3), std::logic_error);
    EXPECT_THROW(run_exec.addEventTrigger(0U, moved_ev, run_node), std::logic_error);
    EXPECT_THROW(
        run_exec.addFDTrigger(0U, pipe.readFD(), mar::osal::EventMask::Readable, run_node),
        std::logic_error
    );
    EXPECT_THROW(
        run_exec.addMaintenance(mar::osal::Duration::fromMilliseconds(10), []() {}),
        std::logic_error
    );
    EXPECT_THROW(run_exec.start(), std::logic_error);
    EXPECT_THROW(run_exec.spin(), std::logic_error);
    run_exec.stop();
    EXPECT_FALSE(run_exec.isRunning());
}

TEST(ExecutorTest, TwoPhaseStartupAndRollback)
{
    {
        EventRecorder rec;
        Executor exec;
        TraceNode n0("n0", rec);
        TraceNode n1("n1", rec, true, false);
        TraceNode n2("n2", rec);
        exec.addNode(
            n0,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.addNode(
            n1,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.addNode(
            n2,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );

        EXPECT_THROW(exec.start(), std::runtime_error);
        EXPECT_FALSE(exec.isRunning());
        EXPECT_TRUE(n0.isFinished());
        EXPECT_TRUE(n1.isFaulted());
        EXPECT_EQ(n2.getState(), LifecycleState::Constructed);
        EXPECT_EQ(n0.tick_calls.load(), 0);
        EXPECT_EQ(n1.tick_calls.load(), 0);
        EXPECT_EQ(n2.tick_calls.load(), 0);

        const std::vector<std::string> expected = {
            "init:n0",
            "init:n1",
            "shutdown:n0",
        };
        EXPECT_EQ(rec.snapshot(), expected);
    }

    {
        EventRecorder rec;
        Executor exec;
        TraceNode n0("s0", rec);
        TraceNode n1("s1", rec, false, true);
        exec.addNode(
            n0,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.addNode(
            n1,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );

        EXPECT_THROW(exec.start(), std::runtime_error);
        EXPECT_FALSE(exec.isRunning());
        EXPECT_TRUE(n0.isFinished());
        EXPECT_TRUE(n1.isFinished());
        EXPECT_EQ(n0.tick_calls.load(), 0);

        const std::vector<std::string> expected = {
            "init:s0",
            "init:s1",
            "start:s0",
            "start:s1",
            "shutdown:s1",
            "stop:s0",
            "shutdown:s0",
        };
        EXPECT_EQ(rec.snapshot(), expected);
    }

    {
        EventRecorder rec;
        Executor exec;
        TraceNode n0("f0", rec);
        TraceNode n1("f1", rec);
        ASSERT_TRUE(n1.shutdown().ok());
        exec.addNode(
            n0,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.addNode(
            n1,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        EXPECT_THROW(exec.spin(), std::runtime_error);
        EXPECT_FALSE(exec.isRunning());
        EXPECT_TRUE(n0.isFinished());
        EXPECT_TRUE(n1.isFinished());
    }

    {
        EventRecorder rec;
        Executor exec;
        TraceNode n0("r0", rec);
        TraceNode n1("r1", rec);
        ASSERT_TRUE(n0.initialize().ok());
        exec.addNode(
            n0,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.addNode(
            n1,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.start();
        EXPECT_TRUE(n0.isRunning());
        EXPECT_TRUE(n1.isRunning());
        exec.stop();
        EXPECT_TRUE(n0.isFinished());
        EXPECT_TRUE(n1.isFinished());
    }
}

TEST(ExecutorTest, ReverseTeardownAndOwnedNodeDestruction)
{
    EventRecorder rec;
    TraceNode borrowed("borrowed_0", rec);
    {
        Executor exec;
        exec.addNode(
            borrowed,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
        );
        Node& owned1 = exec.addNode(
            std::make_unique<TraceNode>("owned_1", rec),
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
        );
        Node& owned2 = exec.addNode(
            std::make_unique<TraceNode>("owned_2", rec),
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
        );
        EXPECT_EQ(owned1.getName(), "owned_1");
        EXPECT_EQ(owned2.getName(), "owned_2");
        EXPECT_EQ(exec.getNodeCount(), 3U);

        exec.start();
        ASSERT_TRUE(waitUntilCondition(
            [&borrowed]() { return borrowed.tick_calls.load(std::memory_order_relaxed) >= 2; },
            mar::osal::Duration::fromSeconds(1)
        ));
    }

    const std::vector<std::string> expected = {
        "init:borrowed_0",
        "init:owned_1",
        "init:owned_2",
        "start:borrowed_0",
        "start:owned_1",
        "start:owned_2",
        "stop:owned_2",
        "shutdown:owned_2",
        "stop:owned_1",
        "shutdown:owned_1",
        "stop:borrowed_0",
        "shutdown:borrowed_0",
        "dtor:owned_2",
        "dtor:owned_1",
    };
    EXPECT_EQ(rec.snapshot(), expected);
}

TEST(ExecutorTest, InlineSpinMultiRatePriorityAndOverrun)
{
    const pid_t caller_tid = mar::osal::this_thread::getTID();
    std::atomic<pid_t> observed_tid { 0 };
    std::vector<int> first_cycle_order;
    std::atomic<int> fast_high_ticks { 0 };
    std::atomic<int> fast_low_ticks { 0 };
    std::atomic<int> slow_ticks { 0 };
    std::atomic<bool> saw_overrun { false };

    ExecutorOption opt {};
    opt.default_group.spin_tail = mar::osal::Duration::fromMicroseconds(200);
    Executor exec(opt);

    Node fast_low(
        "fast_low",
        {},
        [&](const mar::osal::TickInfo&) {
            const int n = fast_low_ticks.fetch_add(1, std::memory_order_relaxed) + 1;
            if (n == 1)
            {
                first_cycle_order.push_back(10);
            }
        }
    );
    Node fast_high(
        "fast_high",
        {},
        [&](const mar::osal::TickInfo& info) {
            observed_tid.store(mar::osal::this_thread::getTID(), std::memory_order_relaxed);
            const int n = fast_high_ticks.fetch_add(1, std::memory_order_relaxed) + 1;
            if (n == 1)
            {
                first_cycle_order.push_back(-5);
                mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(14));
            }
            if (info.overrun())
            {
                saw_overrun.store(true, std::memory_order_relaxed);
            }
        }
    );
    Node slow(
        "slow",
        {},
        [&](const mar::osal::TickInfo&) {
            const int n = slow_ticks.fetch_add(1, std::memory_order_relaxed) + 1;
            if (n >= 2)
            {
                exec.stop();
            }
        }
    );

    exec.addNode(
        fast_low,
        NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 10 }
    );
    exec.addNode(
        fast_high,
        NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), -5 }
    );
    exec.addNode(
        slow,
        NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(20), 0 }
    );

    exec.spin();

    EXPECT_EQ(observed_tid.load(), caller_tid);
    ASSERT_EQ(first_cycle_order.size(), 2U);
    EXPECT_EQ(first_cycle_order[0], -5);
    EXPECT_EQ(first_cycle_order[1], 10);
    EXPECT_GE(fast_high_ticks.load(), 4);
    EXPECT_GE(slow_ticks.load(), 2);
    EXPECT_TRUE(saw_overrun.load());

    const ExecutorGroupStats stats = exec.getGroupStats(0U);
    EXPECT_GE(stats.cycle_count, 4ULL);
    EXPECT_GE(stats.overrun_count, 1ULL);
    EXPECT_GT(stats.max_cycle_ns, 0LL);

    for (const mar::osal::Duration tail : {
             mar::osal::Duration::zero(),
             mar::osal::Duration::fromMicroseconds(300),
         })
    {
        ExecutorOption pt_exec_opt {};
        pt_exec_opt.default_group.wait_strategy = WaitStrategy::PeriodicTimer;
        pt_exec_opt.default_group.spin_tail = tail;
        Executor pt_exec(pt_exec_opt);
        std::atomic<pid_t> pt_tid { 0 };
        std::atomic<int> pt_ticks { 0 };
        Node pt_node(
            "pt_inline",
            {},
            [&](const mar::osal::TickInfo&) {
                pt_tid.store(mar::osal::this_thread::getTID(), std::memory_order_relaxed);
                const int n = pt_ticks.fetch_add(1, std::memory_order_relaxed) + 1;
                if (n == 1 && tail > mar::osal::Duration::zero())
                {
                    mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(8));
                }
                if (n >= 3)
                {
                    pt_exec.requestStop();
                }
            }
        );
        pt_exec.addNode(
            pt_node,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(3), 0 }
        );
        pt_exec.spin();
        EXPECT_EQ(pt_tid.load(), caller_tid);
        EXPECT_GE(pt_ticks.load(), 3);
        EXPECT_GE(pt_exec.getGroupStats(0U).cycle_count, 3ULL);
    }
}

TEST(ExecutorTest, EventAndRawFDTriggers)
{
    mar::osal::Event coalescing_ev(mar::osal::EventMode::Nonblock, 0U);
    mar::osal::Event sem_ev(mar::osal::EventMode::Semaphore, 0U);
    ScopedPipe pipe;

    std::atomic<int> coalescing_wakes { 0 };
    std::atomic<int> sem_wakes { 0 };
    std::atomic<int> hybrid_ticks { 0 };

    Executor exec;
    Node ev_node("ev_node", {}, [&](const mar::osal::TickInfo&) {
        coalescing_wakes.fetch_add(1, std::memory_order_acq_rel);
    });
    Node sem_node("sem_node", {}, [&](const mar::osal::TickInfo&) {
        sem_wakes.fetch_add(1, std::memory_order_acq_rel);
    });
    PipeReaderNode pipe_node("pipe_node", pipe.readFD());
    Node hybrid_node("hybrid_node", {}, [&](const mar::osal::TickInfo&) {
        hybrid_ticks.fetch_add(1, std::memory_order_acq_rel);
    });

    exec.addNode(ev_node, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
    exec.addNode(sem_node, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
    exec.addNode(pipe_node, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
    exec.addNode(
        hybrid_node,
        NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(15), 0 }
    );

    exec.addEventTrigger(0U, coalescing_ev, ev_node);
    exec.addEventTrigger(0U, sem_ev, sem_node);
    exec.addFDTrigger(0U, pipe.readFD(), mar::osal::EventMask::Readable, pipe_node);

    exec.start();

    ASSERT_TRUE(coalescing_ev.notify(5ULL));
    ASSERT_TRUE(sem_ev.notify(3ULL));
    const char payload[] = "hello";
    ASSERT_EQ(::write(pipe.writeFD(), payload, 5U), 5);

    ASSERT_TRUE(waitUntilCondition(
        [&]() {
            return coalescing_wakes.load(std::memory_order_acquire) >= 1
                && sem_wakes.load(std::memory_order_acquire) == 3
                && pipe_node.bytes_read.load(std::memory_order_acquire) == 5
                && hybrid_ticks.load(std::memory_order_acquire) >= 2;
        },
        mar::osal::Duration::fromSeconds(2)
    ));

    mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(20));
    EXPECT_EQ(coalescing_wakes.load(std::memory_order_acquire), 1);
    EXPECT_EQ(sem_wakes.load(std::memory_order_acquire), 3);
    EXPECT_EQ(pipe_node.bytes_read.load(std::memory_order_acquire), 5);

    exec.stop();
}

TEST(ExecutorTest, LifecycleServiceAndMaintenanceLane)
{
    {
        const pid_t caller_tid = mar::osal::this_thread::getTID();
        const std::string svc_name =
            "exec_inline_lc/" + mar::test::uniqueTestName("svc");
        NodeOption node_opt {};
        node_opt.enable_lifecycle_service = true;
        node_opt.lifecycle_service_name = svc_name;

        Executor exec;
        std::atomic<int> maint_calls { 0 };
        std::atomic<pid_t> maint_tid { 0 };
        Node lc_node("inline_lc", {}, [](const mar::osal::TickInfo&) {}, node_opt);
        exec.addNode(
            lc_node,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.addMaintenance(mar::osal::Duration::fromMilliseconds(10), [&]() {
            maint_tid.store(mar::osal::this_thread::getTID(), std::memory_order_relaxed);
            maint_calls.fetch_add(1, std::memory_order_acq_rel);
        });

        mar::osal::Thread client_thread([&]() {
            StopGuard guard { exec };
            ASSERT_TRUE(waitUntilCondition(
                [&exec]() { return exec.isRunning(); },
                mar::osal::Duration::fromSeconds(1)
            ));
            mar::comm::ipc::ServiceClient<LifecycleService> client(svc_name);
            const auto st = client.call(
                LifecycleServiceRequest { LifecycleCommand::GetState, {} },
                mar::osal::Duration::fromMilliseconds(500)
            );
            ASSERT_TRUE(st.ok());
            EXPECT_EQ(st.value->snapshot.state, LifecycleState::Running);

            const auto stop_res = client.call(
                LifecycleServiceRequest { LifecycleCommand::Stop, {} },
                mar::osal::Duration::fromMilliseconds(500)
            );
            ASSERT_TRUE(stop_res.ok());
            EXPECT_EQ(stop_res.value->status, TransitionStatus::Succeeded);
            EXPECT_EQ(stop_res.value->snapshot.state, LifecycleState::Ready);

            ASSERT_TRUE(waitUntilCondition(
                [&maint_calls]() { return maint_calls.load(std::memory_order_acquire) >= 2; },
                mar::osal::Duration::fromSeconds(1)
            ));
            exec.requestStop();
        });

        exec.spin();
        client_thread.join();
        EXPECT_EQ(maint_tid.load(), caller_tid);
        EXPECT_GE(maint_calls.load(), 2);
    }

    {
        const pid_t caller_tid = mar::osal::this_thread::getTID();
        const std::string svc_name =
            "exec_multi_lc/" + mar::test::uniqueTestName("fork_svc");

        /* Fork while single-threaded, then signal child once Executor is live */
        int sync_pipe[2] { -1, -1 };
        ASSERT_EQ(::pipe2(sync_pipe, O_CLOEXEC), 0);
        const pid_t child = ::fork();
        ASSERT_GE(child, 0);
        if (child == 0)
        {
            (void)::close(sync_pipe[1]);
            char go = 0;
            const ssize_t n = ::read(sync_pipe[0], &go, 1U);
            (void)::close(sync_pipe[0]);
            if (n != 1)
            {
                ::_exit(10);
            }
            mar::comm::ipc::ServiceClient<LifecycleService> client(svc_name);
            const auto st = client.call(
                LifecycleServiceRequest { LifecycleCommand::GetState, {} },
                mar::osal::Duration::fromMilliseconds(500)
            );
            if (!st.ok() || st.value->snapshot.state != LifecycleState::Running)
            {
                ::_exit(1);
            }
            const auto stop_r = client.call(
                LifecycleServiceRequest { LifecycleCommand::Stop, {} },
                mar::osal::Duration::fromMilliseconds(500)
            );
            if (!stop_r.ok() || stop_r.value->snapshot.state != LifecycleState::Ready)
            {
                ::_exit(2);
            }
            const auto start_r = client.call(
                LifecycleServiceRequest { LifecycleCommand::Start, {} },
                mar::osal::Duration::fromMilliseconds(500)
            );
            if (!start_r.ok() || start_r.value->snapshot.state != LifecycleState::Running)
            {
                ::_exit(3);
            }
            ::_exit(0);
        }
        (void)::close(sync_pipe[0]);

        NodeOption node_opt {};
        node_opt.enable_lifecycle_service = true;
        node_opt.lifecycle_service_name = svc_name;

        ExecutorOption exec_opt {};
        exec_opt.maintenance_thread_option.name = "exec_maint";
        Executor exec(exec_opt);

        std::atomic<pid_t> worker_tid { 0 };
        std::atomic<pid_t> maint_tid { 0 };
        std::atomic<int> maint_calls { 0 };

        Node worker_node(
            "multi_lc",
            {},
            [&worker_tid](const mar::osal::TickInfo&) {
                worker_tid.store(mar::osal::this_thread::getTID(), std::memory_order_relaxed);
            },
            node_opt
        );
        exec.addNode(
            worker_node,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );
        exec.addMaintenance(mar::osal::Duration::fromMilliseconds(10), [&]() {
            maint_tid.store(mar::osal::this_thread::getTID(), std::memory_order_relaxed);
            maint_calls.fetch_add(1, std::memory_order_acq_rel);
        });

        exec.start();
        ASSERT_TRUE(waitUntilCondition(
            [&]() {
                return worker_tid.load(std::memory_order_relaxed) > 0
                    && maint_calls.load(std::memory_order_acquire) >= 1;
            },
            mar::osal::Duration::fromSeconds(1)
        ));

        EXPECT_NE(worker_tid.load(), caller_tid);
        EXPECT_NE(maint_tid.load(), caller_tid);
        EXPECT_NE(maint_tid.load(), worker_tid.load());

        const char go = 'G';
        ASSERT_EQ(::write(sync_pipe[1], &go, 1U), 1);
        (void)::close(sync_pipe[1]);

        int child_status = 0;
        ASSERT_EQ(::waitpid(child, &child_status, 0), child);
        ASSERT_TRUE(WIFEXITED(child_status));
        EXPECT_EQ(WEXITSTATUS(child_status), 0);

        exec.stop();
    }

    {
        Executor exec;
        Node idle_node("maint_ex");
        exec.addNode(idle_node, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
        exec.addMaintenance(mar::osal::Duration::fromMilliseconds(5), []() {
            throw std::runtime_error("maintenance failure");
        });
        exec.spin();
        EXPECT_TRUE(exec.isStopRequested());
        EXPECT_TRUE(idle_node.isFinished());
    }
}

TEST(ExecutorTest, MultiGroupIsolationAndSupervisedNode)
{
    ExecutorOption opt {};
    opt.maintenance_poll_period = mar::osal::Duration::fromMilliseconds(10);
    opt.default_group.name = "g0_ws";
    Executor exec(opt);

    ExecGroupOption g1_opt {};
    g1_opt.name = "g1_pt";
    g1_opt.wait_strategy = WaitStrategy::PeriodicTimer;
    g1_opt.thread_option.name = "exec_rt_g1";
    g1_opt.thread_option.affinity = mar::osal::CPUSet::single(0U);
    g1_opt.thread_option.prefault_bytes = 32U * 1024U;
    const std::size_t g1_id = exec.addGroup(g1_opt);

    ExecGroupOption g2_opt {};
    g2_opt.name = "g2_pt_spin";
    g2_opt.wait_strategy = WaitStrategy::PeriodicTimer;
    g2_opt.spin_tail = mar::osal::Duration::fromMicroseconds(200);
    g2_opt.fault_policy = FaultPolicy::ShutdownAll;
    g2_opt.thread_option.name = "exec_rt_g2";
    const std::size_t g2_id = exec.addGroup(g2_opt);

    std::atomic<pid_t> g0_tid { 0 };
    std::atomic<pid_t> g1_tid { 0 };
    std::atomic<pid_t> g2_tid { 0 };
    std::atomic<int> g1_cpu { -1 };
    std::string g1_thread_name;
    std::mutex name_mtx;

    Node g0_node("g0_node", {}, [&](const mar::osal::TickInfo&) {
        g0_tid.store(mar::osal::this_thread::getTID(), std::memory_order_release);
    });
    Node g1_node("g1_node", {}, [&](const mar::osal::TickInfo&) {
        if (g1_tid.exchange(mar::osal::this_thread::getTID(), std::memory_order_acq_rel) == 0)
        {
            g1_cpu.store(mar::osal::this_thread::getCurrentCPU(), std::memory_order_release);
            const auto live = mar::osal::this_thread::getOption();
            std::lock_guard<std::mutex> lock(name_mtx);
            g1_thread_name = live.name;
        }
    });
    Node g2_node("g2_node", {}, [&](const mar::osal::TickInfo&) {
        g2_tid.store(mar::osal::this_thread::getTID(), std::memory_order_release);
    });
    SelfDrivenNode self_node("rt_supervised");

    exec.addNode(
        g0_node,
        NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
    );
    exec.addNode(
        g1_node,
        NodeExecOption { g1_id, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
    );
    exec.addNode(
        g2_node,
        NodeExecOption { g2_id, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
    );
    exec.addNode(self_node, NodeExecOption { g2_id, ExecMode::Supervised, {}, 0 });

    mar::osal::Thread fault_injector([&]() {
        const bool ready = waitUntilCondition(
            [&]() {
                return g0_tid.load(std::memory_order_acquire) > 0
                    && g1_tid.load(std::memory_order_acquire) > 0
                    && g2_tid.load(std::memory_order_acquire) > 0
                    && self_node.internal_cycles.load(std::memory_order_relaxed) >= 3;
            },
            mar::osal::Duration::fromSeconds(2)
        );
        EXPECT_TRUE(ready);
        if (!ready)
        {
            exec.requestStop();
            return;
        }
        (void)self_node.fault();
    });

    exec.spin();
    fault_injector.join();

    EXPECT_NE(g0_tid.load(), g1_tid.load());
    EXPECT_NE(g1_tid.load(), g2_tid.load());
    EXPECT_NE(g0_tid.load(), g2_tid.load());
    EXPECT_NE(self_node.worker_tid.load(), g2_tid.load());
    EXPECT_EQ(g1_cpu.load(), 0);
    EXPECT_EQ(g1_thread_name, "exec_rt_g1");
    EXPECT_EQ(self_node.step_calls.load(), 0);
    EXPECT_GE(self_node.internal_cycles.load(), 3);
    EXPECT_TRUE(self_node.isFinished());
    EXPECT_TRUE(g0_node.isFinished());
    EXPECT_TRUE(g1_node.isFinished());
    EXPECT_TRUE(g2_node.isFinished());
}

TEST(ExecutorTest, FaultPolicyIsolateStopGroupShutdownAll)
{
    {
        ExecutorOption opt {};
        opt.default_group.fault_policy = FaultPolicy::Isolate;
        Executor exec(opt);

        std::atomic<bool> should_throw { true };
        std::atomic<int> faulty_ticks { 0 };
        std::atomic<int> peer_ticks { 0 };

        mar::core::Lifecycle::Callbacks faulty_cbs {};
        faulty_cbs.on_recover = []() { return true; };

        Node faulty(
            "faulty_iso",
            faulty_cbs,
            [&](const mar::osal::TickInfo&) {
                if (should_throw.exchange(false, std::memory_order_acq_rel))
                {
                    throw std::runtime_error("transient fault");
                }
                faulty_ticks.fetch_add(1, std::memory_order_acq_rel);
            }
        );
        Node peer("peer_iso", {}, [&](const mar::osal::TickInfo&) {
            peer_ticks.fetch_add(1, std::memory_order_acq_rel);
        });

        exec.addNode(
            faulty,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
        );
        exec.addNode(
            peer,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 1 }
        );

        exec.start();
        ASSERT_TRUE(waitUntilCondition(
            [&]() {
                return faulty.isFaulted() && peer_ticks.load(std::memory_order_acquire) >= 4;
            },
            mar::osal::Duration::fromSeconds(1)
        ));
        EXPECT_EQ(faulty_ticks.load(std::memory_order_acquire), 0);

        ASSERT_TRUE(faulty.recover().ok());
        ASSERT_TRUE(faulty.start().ok());
        ASSERT_TRUE(waitUntilCondition(
            [&]() { return faulty_ticks.load(std::memory_order_acquire) >= 3; },
            mar::osal::Duration::fromSeconds(1)
        ));
        exec.stop();
    }

    {
        Executor exec;
        ExecGroupOption stop_group_opt {};
        stop_group_opt.fault_policy = FaultPolicy::StopGroup;
        const std::size_t stop_gid = exec.addGroup(stop_group_opt);

        std::atomic<int> g0_ticks { 0 };
        std::atomic<int> g1_peer_ticks { 0 };
        std::atomic<int> g1_fault_ticks { 0 };

        Node g0_peer("g0_peer", {}, [&](const mar::osal::TickInfo&) {
            g0_ticks.fetch_add(1, std::memory_order_acq_rel);
        });
        Node g1_faulty("g1_faulty", {}, [&](const mar::osal::TickInfo&) {
            if (g1_fault_ticks.fetch_add(1, std::memory_order_acq_rel) == 1)
            {
                throw std::runtime_error("stop my group");
            }
        });
        Node g1_sibling("g1_sibling", {}, [&](const mar::osal::TickInfo&) {
            g1_peer_ticks.fetch_add(1, std::memory_order_acq_rel);
        });

        exec.addNode(
            g0_peer,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
        );
        exec.addNode(
            g1_faulty,
            NodeExecOption {
                stop_gid,
                ExecMode::Periodic,
                mar::osal::Duration::fromMilliseconds(4),
                0,
            }
        );
        exec.addNode(
            g1_sibling,
            NodeExecOption {
                stop_gid,
                ExecMode::Periodic,
                mar::osal::Duration::fromMilliseconds(4),
                1,
            }
        );

        exec.start();
        ASSERT_TRUE(waitUntilCondition(
            [&]() { return g1_faulty.isFaulted(); },
            mar::osal::Duration::fromSeconds(1)
        ));
        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(25));
        const int g1_frozen = g1_peer_ticks.load(std::memory_order_acquire);
        const int g0_before = g0_ticks.load(std::memory_order_acquire);
        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(30));
        EXPECT_EQ(g1_peer_ticks.load(std::memory_order_acquire), g1_frozen);
        EXPECT_GT(g0_ticks.load(std::memory_order_acquire), g0_before);

        exec.stop();
    }

    {
        ExecutorOption opt {};
        opt.default_group.fault_policy = FaultPolicy::ShutdownAll;
        Executor exec(opt);

        std::atomic<int> ticks { 0 };
        Node boom("boom", {}, [&](const mar::osal::TickInfo&) {
            if (ticks.fetch_add(1, std::memory_order_relaxed) >= 1)
            {
                throw std::runtime_error("fatal fault");
            }
        });
        exec.addNode(
            boom,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(4), 0 }
        );
        exec.spin();
        EXPECT_TRUE(exec.isStopRequested());
        EXPECT_TRUE(boom.isFinished());
    }
}

TEST(ExecutorTest, SignalSafeWakeupStatsAndConcurrency)
{
    {
        Executor exec;
        Node long_node("long_wait");
        exec.addNode(
            long_node,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromSeconds(2), 0 }
        );

        mar::osal::MonotonicTimePoint stop_sent {};
        mar::osal::Thread stopper([&]() {
            StopGuard guard { exec };
            ASSERT_TRUE(waitUntilCondition(
                [&exec]() { return exec.isRunning(); },
                mar::osal::Duration::fromSeconds(1)
            ));
            mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(20));
            errno = EAGAIN;
            stop_sent = mar::osal::MonotonicTimePoint::now();
            exec.requestStop();
            EXPECT_EQ(errno, EAGAIN);
        });

        exec.spin();
        const mar::osal::Duration wakeup_latency = mar::osal::MonotonicTimePoint::now() - stop_sent;
        stopper.join();
        EXPECT_LT(wakeup_latency.milliseconds(), 200.0);
        EXPECT_TRUE(long_node.isFinished());
    }

    {
        Executor exec;
        Node sig_node("sig_wait");
        exec.addNode(
            sig_node,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromSeconds(2), 0 }
        );

        g_signal_executor.store(&exec, std::memory_order_release);
        struct sigaction new_sa {};
        struct sigaction old_sa {};
        new_sa.sa_handler = &handleStopSignal;
        sigemptyset(&new_sa.sa_mask);
        new_sa.sa_flags = 0;
        ASSERT_EQ(::sigaction(SIGUSR1, &new_sa, &old_sa), 0);

        const pthread_t target = ::pthread_self();
        mar::osal::Thread sender([&]() {
            const bool ready = waitUntilCondition(
                [&exec]() { return exec.isRunning(); },
                mar::osal::Duration::fromSeconds(1)
            );
            EXPECT_TRUE(ready);
            if (!ready)
            {
                exec.requestStop();
                return;
            }
            mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(15));
            const int kill_rc = ::pthread_kill(target, SIGUSR1);
            EXPECT_EQ(kill_rc, 0);
            if (kill_rc != 0)
            {
                exec.requestStop();
            }
        });

        exec.spin();
        sender.join();
        (void)::sigaction(SIGUSR1, &old_sa, nullptr);
        g_signal_executor.store(nullptr, std::memory_order_release);
        EXPECT_TRUE(exec.isStopRequested());
        EXPECT_TRUE(sig_node.isFinished());
    }

    {
        Executor exec;
        Node worker("stats_node");
        exec.addNode(
            worker,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(3), 0 }
        );

        EXPECT_EQ(exec.getGroupStats(999U), ExecutorGroupStats {});
        exec.start();

        std::atomic<bool> stop_readers { false };
        mar::osal::Thread reader([&]() {
            while (!stop_readers.load(std::memory_order_acquire))
            {
                const ExecutorGroupStats s = exec.getGroupStats(0U);
                EXPECT_GE(s.max_cycle_ns, 0LL);
                EXPECT_GE(s.max_jitter_ns, 0LL);
                EXPECT_GE(s.page_faults.minor_faults, 0LL);
                EXPECT_GE(s.page_faults.major_faults, 0LL);
                (void)exec.isRunning();
                (void)exec.isStopRequested();
                mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(1));
            }
        });

        ASSERT_TRUE(waitUntilCondition(
            [&]() { return exec.getGroupStats(0U).cycle_count >= 5ULL; },
            mar::osal::Duration::fromSeconds(1)
        ));

        exec.resetStats();
        ASSERT_TRUE(waitUntilCondition(
            [&]() { return exec.getGroupStats(0U).cycle_count >= 2ULL; },
            mar::osal::Duration::fromSeconds(1)
        ));

        stop_readers.store(true, std::memory_order_release);
        reader.join();

        mar::osal::Thread s1([&exec]() { exec.stop(); });
        mar::osal::Thread s2([&exec]() { exec.stop(); });
        s1.join();
        s2.join();
        exec.stop();
        EXPECT_FALSE(exec.isRunning());
    }

    {
        const auto saved_opt = mar::osal::this_thread::getOption();
        ExecutorOption opt {};
        opt.default_group.thread_option.name = "exec_inline_t";
        Executor exec(opt);
        Node n("inline_ext_stop");
        exec.addNode(
            n,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(5), 0 }
        );

        std::string observed_name;
        mar::osal::Thread stopper([&]() {
            StopGuard guard { exec };
            ASSERT_TRUE(waitUntilCondition(
                [&exec]() { return exec.isRunning(); },
                mar::osal::Duration::fromSeconds(1)
            ));
            mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(10));
            exec.stop();
            EXPECT_FALSE(exec.isRunning());
            EXPECT_TRUE(n.isFinished());
        });

        exec.spin();
        observed_name = mar::osal::this_thread::getOption().name;
        stopper.join();
        EXPECT_EQ(observed_name, "exec_inline_t");
        if (!saved_opt.name.empty())
        {
            mar::osal::ThreadOption restore {};
            restore.name = saved_opt.name;
            mar::osal::this_thread::setOption(restore);
        }
    }

    {
        Executor multi_self_stop;
        (void)multi_self_stop.addGroup(ExecGroupOption {});
        Node worker_stopper("worker_self_stop", {}, [&](const mar::osal::TickInfo&) {
            multi_self_stop.stop();
        });
        multi_self_stop.addNode(
            worker_stopper,
            NodeExecOption { 1U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(3), 0 }
        );
        multi_self_stop.spin();
        EXPECT_TRUE(multi_self_stop.isStopRequested());
        EXPECT_TRUE(worker_stopper.isFinished());
    }

    {
        Executor empty_ws;
        empty_ws.start();
        EXPECT_TRUE(empty_ws.isRunning());
        empty_ws.stop();
        EXPECT_FALSE(empty_ws.isRunning());

        ExecutorOption pt_opt {};
        pt_opt.default_group.wait_strategy = WaitStrategy::PeriodicTimer;
        Executor empty_pt(pt_opt);
        empty_pt.start();
        EXPECT_TRUE(empty_pt.isRunning());
        empty_pt.stop();
        EXPECT_FALSE(empty_pt.isRunning());
    }
}

TEST(ExecutorTest, QuiescentLifecycleBarrierImmediateTimerStopAndMutedRawFDTrigger)
{
    {
        std::atomic<bool> in_tick { false };
        std::atomic<bool> release_tick { false };
        std::atomic<bool> race_detected { false };
        std::atomic<bool> shutdown_ran { false };

        const std::string svc_name = "exec_quiesce/" + mar::test::uniqueTestName("lc");
        NodeOption nopt {};
        nopt.enable_lifecycle_service = true;
        nopt.lifecycle_service_name = svc_name;

        Node guarded(
            "quiesce_node",
            mar::core::Lifecycle::Callbacks {
                .on_shutdown =
                    [&]() {
                        if (in_tick.load(std::memory_order_acquire))
                        {
                            race_detected.store(true, std::memory_order_release);
                        }
                        shutdown_ran.store(true, std::memory_order_release);
                    },
            },
            [&](const mar::osal::TickInfo&) {
                in_tick.store(true, std::memory_order_release);
                while (!release_tick.load(std::memory_order_acquire))
                {
                    mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(1));
                }
                in_tick.store(false, std::memory_order_release);
            },
            std::move(nopt)
        );

        Executor exec;
        exec.addNode(
            guarded,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromMilliseconds(2), 0 }
        );
        exec.start();

        ASSERT_TRUE(waitUntilCondition(
            [&]() { return in_tick.load(std::memory_order_acquire); },
            mar::osal::Duration::fromSeconds(1)
        ));

        mar::comm::ipc::ServiceClient<LifecycleService> cli(svc_name);
        auto pending = cli.callAsync(
            LifecycleServiceRequest { LifecycleCommand::Shutdown, {} },
            mar::osal::Duration::fromSeconds(2)
        );
        ASSERT_TRUE(pending.ok());

        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(25));
        EXPECT_FALSE(shutdown_ran.load(std::memory_order_acquire));
        release_tick.store(true, std::memory_order_release);

        const auto reply = pending.value->wait();
        ASSERT_TRUE(reply.ok());
        EXPECT_EQ(reply.value->snapshot.state, LifecycleState::Finished);
        EXPECT_TRUE(shutdown_ran.load(std::memory_order_acquire));
        EXPECT_FALSE(race_detected.load(std::memory_order_acquire));
        exec.stop();
    }

    {
        ExecutorOption pt_opt {};
        pt_opt.default_group.wait_strategy = WaitStrategy::PeriodicTimer;
        pt_opt.default_group.page_fault_sample_interval = 0ULL;
        Executor exec(pt_opt);
        Node slow("slow_pt_node");
        exec.addNode(
            slow,
            NodeExecOption { 0U, ExecMode::Periodic, mar::osal::Duration::fromSeconds(10), 0 }
        );
        exec.start();
        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(15));

        const mar::osal::MonotonicTimePoint t0 = mar::osal::MonotonicTimePoint::now();
        exec.stop();
        const mar::osal::Duration elapsed = mar::osal::MonotonicTimePoint::now() - t0;
        EXPECT_LT(elapsed, mar::osal::Duration::fromMilliseconds(500));
    }

    {
        int pipe_fds[2] { -1, -1 };
        ASSERT_EQ(::pipe2(pipe_fds, O_NONBLOCK | O_CLOEXEC), 0);
        const char byte = 'X';
        ASSERT_EQ(::write(pipe_fds[1], &byte, 1U), 1);

        ExecutorOption opt {};
        opt.default_group.fault_policy = FaultPolicy::Isolate;
        Executor exec(opt);

        std::atomic<int> fault_ticks { 0 };
        Node fault_fd_node("fault_fd_node", {}, [&](const mar::osal::TickInfo&) {
            fault_ticks.fetch_add(1, std::memory_order_relaxed);
            throw std::runtime_error("leave pipe unread on fault");
        });
        exec.addNode(fault_fd_node, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
        exec.addFDTrigger(0U, pipe_fds[0], mar::osal::EventMask::Readable, fault_fd_node);

        exec.start();
        ASSERT_TRUE(waitUntilCondition(
            [&]() { return fault_fd_node.isFaulted(); },
            mar::osal::Duration::fromSeconds(1)
        ));
        const std::uint64_t cycles_after_fault = exec.getGroupStats(0U).cycle_count;
        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(40));
        const std::uint64_t cycles_later = exec.getGroupStats(0U).cycle_count;
        exec.stop();

        (void)::close(pipe_fds[0]);
        (void)::close(pipe_fds[1]);
        EXPECT_EQ(fault_ticks.load(), 1);
        EXPECT_LE(cycles_later - cycles_after_fault, 2ULL);
    }

    {
        int pipe_fds[2] { -1, -1 };
        ASSERT_EQ(::pipe2(pipe_fds, O_NONBLOCK | O_CLOEXEC), 0);
        const char byte = 'R';
        ASSERT_EQ(::write(pipe_fds[1], &byte, 1U), 1);

        ExecutorOption opt {};
        opt.default_group.fault_policy = FaultPolicy::Isolate;
        Executor exec(opt);

        std::atomic<bool> fail_once { true };
        std::atomic<int> drained_bytes { 0 };
        mar::core::Lifecycle::Callbacks cbs {};
        cbs.on_recover = []() { return true; };
        Node recover_fd_node(
            "recover_fd_node",
            std::move(cbs),
            [&](const mar::osal::TickInfo&) {
                if (fail_once.exchange(false, std::memory_order_acq_rel))
                {
                    throw std::runtime_error("fault leaving byte unread");
                }
                char ch = 0;
                if (::read(pipe_fds[0], &ch, 1U) == 1 && ch == 'R')
                {
                    drained_bytes.fetch_add(1, std::memory_order_acq_rel);
                }
            }
        );
        exec.addNode(recover_fd_node, NodeExecOption { 0U, ExecMode::EventDriven, {}, 0 });
        exec.addFDTrigger(0U, pipe_fds[0], mar::osal::EventMask::Readable, recover_fd_node);

        exec.start();
        ASSERT_TRUE(waitUntilCondition(
            [&]() { return recover_fd_node.isFaulted(); },
            mar::osal::Duration::fromSeconds(1)
        ));
        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(15));
        ASSERT_EQ(drained_bytes.load(std::memory_order_acquire), 0);

        ASSERT_TRUE(recover_fd_node.recover().ok());
        ASSERT_TRUE(recover_fd_node.start().ok());
        ASSERT_TRUE(waitUntilCondition(
            [&]() { return drained_bytes.load(std::memory_order_acquire) == 1; },
            mar::osal::Duration::fromSeconds(1)
        ));

        exec.stop();
        (void)::close(pipe_fds[0]);
        (void)::close(pipe_fds[1]);
    }
}

} // namespace
