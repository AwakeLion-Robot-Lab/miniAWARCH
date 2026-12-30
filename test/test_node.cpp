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
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/service.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/core/node.hpp"
#include "miniawarch/osal/event.hpp"
#include "utils.hpp"

namespace {

using mar::Duration;
using mar::EventMask;
using mar::Lifecycle;
using mar::LifecycleCommand;
using mar::LifecycleService;
using mar::LifecycleServiceRequest;
using mar::LifecycleServiceResponse;
using mar::LifecycleSnapshot;
using mar::LifecycleState;
using mar::LifecycleTransition;
using mar::Logger;
using mar::LogLevel;
using mar::MonotonicTimePoint;
using mar::Node;
using mar::NodeOption;
using mar::NodeStats;
using mar::Publisher;
using mar::ReceivePolicy;
using mar::ServiceClient;
using mar::ServiceError;
using mar::Subscriber;
using mar::TickInfo;
using mar::toString;
using mar::TransitionResult;
using mar::TransitionStatus;
using mar::WaitSet;
using mar::WaitStatus;
using mar::YAMLConfig;

static_assert(!std::is_copy_constructible_v<Node>);
static_assert(!std::is_copy_assignable_v<Node>);
static_assert(!std::is_move_constructible_v<Node>);
static_assert(!std::is_move_assignable_v<Node>);
static_assert(std::is_nothrow_destructible_v<Node>);

static_assert(sizeof(LifecycleServiceRequest) == 8U);
static_assert(sizeof(LifecycleServiceResponse) == 24U);
static_assert(mar::ServicePayloadCpt<LifecycleServiceRequest>);
static_assert(mar::ServicePayloadCpt<LifecycleServiceResponse>);
static_assert(mar::ServiceSpecCpt<LifecycleService>);

static_assert(toString(LifecycleCommand::GetState) == "GetState");
static_assert(toString(LifecycleCommand::Initialize) == "Initialize");
static_assert(toString(LifecycleCommand::Start) == "Start");
static_assert(toString(LifecycleCommand::Stop) == "Stop");
static_assert(toString(LifecycleCommand::Recover) == "Recover");
static_assert(toString(LifecycleCommand::Fault) == "Fault");
static_assert(toString(LifecycleCommand::Shutdown) == "Shutdown");
static_assert(toString(static_cast<LifecycleCommand>(99U)) == "Unknown");

static_assert(
    LifecycleServiceRequest { LifecycleCommand::Start, {} }
    == LifecycleServiceRequest { LifecycleCommand::Start, { 1U, 2U, 3U, 4U, 5U, 6U, 7U } }
);
static_assert(
    LifecycleServiceResponse { LifecycleSnapshot {}, TransitionStatus::Succeeded, true, {} }
    == LifecycleServiceResponse { LifecycleSnapshot {},
                                  TransitionStatus::Succeeded,
                                  true,
                                  { 1U, 2U, 3U, 4U, 5U, 6U } }
);
static_assert(NodeStats { 3ULL, 100LL, 200LL } == NodeStats { 3ULL, 100LL, 200LL });
static_assert(NodeStats { 3ULL, 100LL, 200LL } != NodeStats { 4ULL, 100LL, 200LL });
static_assert(NodeStats { 3ULL, 100LL, 200LL } != NodeStats { 3ULL, 101LL, 200LL });
static_assert(NodeStats { 3ULL, 100LL, 200LL } != NodeStats { 3ULL, 100LL, 201LL });

static_assert(noexcept(std::declval<const Node&>().getName()));
static_assert(noexcept(std::declval<const Node&>().getLifecycle()));
static_assert(noexcept(std::declval<const Node&>().getSnapshot()));
static_assert(noexcept(std::declval<const Node&>().getState()));
static_assert(noexcept(std::declval<const Node&>().getTransState()));
static_assert(noexcept(std::declval<const Node&>().isRunning()));
static_assert(noexcept(std::declval<const Node&>().isTransitioning()));
static_assert(noexcept(std::declval<const Node&>().isInitialized()));
static_assert(noexcept(std::declval<const Node&>().isFaulted()));
static_assert(noexcept(std::declval<const Node&>().isFinished()));
static_assert(noexcept(std::declval<const Node&>().getEpoch()));
static_assert(noexcept(std::declval<const Node&>().getTransitionCount()));
static_assert(noexcept(std::declval<const Node&>().getErrorCount()));
static_assert(noexcept(std::declval<const Node&>().isSafeState()));
static_assert(noexcept(std::declval<const Node&>().isSelfDriven()));
static_assert(noexcept(std::declval<Node&>().step(std::declval<const TickInfo&>())));
static_assert(noexcept(std::declval<const Node&>().getStats()));
static_assert(noexcept(std::declval<Node&>().resetStats()));
static_assert(noexcept(std::declval<const Node&>().hasConfig()));
static_assert(noexcept(std::declval<const Node&>().tryGetConfig()));
static_assert(noexcept(std::declval<const Node&>().getLogger()));
static_assert(noexcept(std::declval<Node&>().setLogger(nullptr)));
static_assert(noexcept(std::declval<const Node&>().hasLifecycleService()));
static_assert(noexcept(std::declval<const Node&>().getLifecycleServiceWaitFD()));
static_assert(noexcept(std::declval<const Node&>().getLifecycleServiceName()));
static_assert(noexcept(std::declval<Node&>().processLifecycleService()));

struct RecordedLogEntry {
    LogLevel::level level { LogLevel::level::UNKNOWN };
    std::string tag {};
    std::string msg {};
};

class RecordingAppender final: public mar::BaseAppender {
public:
    void append(const mar::LogEvent& event) noexcept override
    {
        std::lock_guard<std::mutex> lock(mtx_);
        entries_.push_back(
            RecordedLogEntry { event.getLogLevel(), std::string(event.getTag()),
                               std::string(event.getMsg()) }
        );
    }

    void flush() noexcept override {}

    std::vector<RecordedLogEntry> snapshot() const
    {
        std::lock_guard<std::mutex> lock(mtx_);
        return entries_;
    }

private:
    mutable std::mutex mtx_;
    std::vector<RecordedLogEntry> entries_;
};

class InstrumentedNode final: public Node {
public:
    explicit InstrumentedNode(std::string_view name, NodeOption opt = {}):
        Node(name, std::move(opt))
    {}

    bool init_ok { true };
    bool after_init_ok { true };
    bool throw_in_safe_state { false };
    bool throw_in_tick_std { false };
    bool throw_in_tick_non_std { false };
    bool stop_self_in_tick { false };
    std::atomic<bool> safe_state { true };
    std::vector<std::string> events {};
    TickInfo last_tick {};

    void emitLog(LogLevel::level lvl, std::string_view msg) const noexcept
    {
        log(lvl, msg);
    }

    bool isSafeState() const noexcept override
    {
        return safe_state.load(std::memory_order_acquire);
    }

protected:
    bool onInit() override
    {
        events.push_back("onInit");
        return init_ok;
    }

    bool onAfterInit() override
    {
        events.push_back("onAfterInit");
        return after_init_ok;
    }

    bool onStart() override
    {
        events.push_back("onStart");
        safe_state.store(false, std::memory_order_release);
        return true;
    }

    void tick(const TickInfo& info) override
    {
        last_tick = info;
        events.push_back("tick");
        if (throw_in_tick_std)
        {
            throw std::runtime_error("simulated tick fault");
        }
        if (throw_in_tick_non_std)
        {
            throw 42;
        }
        if (stop_self_in_tick)
        {
            (void)stop();
        }
    }

    void onBeforeStop() override
    {
        EXPECT_FALSE(isRunning());
        events.push_back("onBeforeStop");
    }

    void onStop() override
    {
        EXPECT_FALSE(isRunning());
        safe_state.store(true, std::memory_order_release);
        events.push_back("onStop");
    }

    void onBeforeError(LifecycleState prev_state) override
    {
        EXPECT_FALSE(isRunning());
        events.push_back(std::string("onBeforeError:") + std::string(toString(prev_state)));
    }

    void enterSafeState() override
    {
        EXPECT_FALSE(isRunning());
        safe_state.store(true, std::memory_order_release);
        events.push_back("enterSafeState");
        if (throw_in_safe_state)
        {
            throw std::runtime_error("safe state hook failure");
        }
    }

    void onError(LifecycleState prev_state) override
    {
        EXPECT_FALSE(isRunning());
        events.push_back(std::string("onError:") + std::string(toString(prev_state)));
    }

    bool onRecover() override
    {
        events.push_back("onRecover");
        return true;
    }

    void onBeforeShutdown() override
    {
        events.push_back("onBeforeShutdown");
    }

    void onShutdown() override
    {
        safe_state.store(true, std::memory_order_release);
        events.push_back("onShutdown");
    }

    void onAfterTransition(const TransitionResult& result) override
    {
        events.push_back(
            std::string("onAfterTransition:") + std::string(toString(result.transition))
        );
    }

    void onTransition(const TransitionResult& result) override
    {
        events.push_back(std::string("onTransition:") + std::string(toString(result.transition)));
    }
};

struct MotorCmd {
    std::uint32_t seq { 0U };
    float torque { 0.0F };
};

struct MotorState {
    std::uint32_t seq { 0U };
    float applied_torque { 0.0F };
    bool safe_stopped { false };
};

class DirectCommNode final: public Node {
public:
    explicit DirectCommNode(std::string_view name, std::string cmd_topic):
        Node(name),
        cmd_topic_(std::move(cmd_topic))
    {}

    bool isSafeState() const noexcept override
    {
        return safe_.load(std::memory_order_acquire);
    }

    std::string getStateTopic() const
    {
        return resolveName("state");
    }

protected:
    bool onInit() override
    {
        cmd_sub_.emplace(resolveName(cmd_topic_), ReceivePolicy::Sequential);
        state_pub_.emplace(resolveName("state"));
        return true;
    }

    bool onStart() override
    {
        safe_.store(false, std::memory_order_release);
        return true;
    }

    void tick(const TickInfo&) override
    {
        MotorCmd cmd {};
        if (cmd_sub_->subscribe(cmd))
        {
            last_seq_ = cmd.seq;
            (void)state_pub_->publish(MotorState { cmd.seq, cmd.torque, false });
        }
    }

    void enterSafeState() override
    {
        safe_.store(true, std::memory_order_release);
        if (state_pub_.has_value())
        {
            (void)state_pub_->publish(MotorState { last_seq_ + 1U, 0.0F, true });
        }
    }

    void onShutdown() override
    {
        state_pub_.reset();
        cmd_sub_.reset();
    }

private:
    std::string cmd_topic_ {};
    std::optional<Subscriber<MotorCmd>> cmd_sub_ {};
    std::optional<Publisher<MotorState>> state_pub_ {};
    std::uint32_t last_seq_ { 0U };
    std::atomic<bool> safe_ { true };
};

TEST(NodeTest, NameValidationAndResolveName)
{
    EXPECT_THROW((void)Node(""), std::invalid_argument);
    EXPECT_THROW((void)Node("/leading"), std::invalid_argument);
    EXPECT_THROW((void)Node("trailing/"), std::invalid_argument);
    EXPECT_THROW((void)Node("a//b"), std::invalid_argument);
    EXPECT_THROW((void)Node("."), std::invalid_argument);
    EXPECT_THROW((void)Node(".."), std::invalid_argument);
    EXPECT_THROW((void)Node("a/./b"), std::invalid_argument);
    EXPECT_THROW((void)Node("a/../b"), std::invalid_argument);
    EXPECT_THROW((void)Node("bad name"), std::invalid_argument);
    EXPECT_THROW((void)Node("bad$char"), std::invalid_argument);

    Node node("Robot1/Arm-0/Joint_1.Ctrl");
    EXPECT_EQ(node.getName(), "Robot1/Arm-0/Joint_1.Ctrl");
    EXPECT_EQ(node.resolveName("state"), "Robot1/Arm-0/Joint_1.Ctrl/state");
    EXPECT_EQ(node.resolveName("telemetry/raw"), "Robot1/Arm-0/Joint_1.Ctrl/telemetry/raw");
    EXPECT_EQ(node.resolveName("/sensors/imu"), "sensors/imu");
    EXPECT_EQ(node.resolveName("/cmd"), "cmd");

    EXPECT_THROW((void)node.resolveName(""), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName("/"), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName("//cmd"), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName("/bad/"), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName("bad/"), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName("a//b"), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName(".."), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName("/../escape"), std::invalid_argument);
    EXPECT_THROW((void)node.resolveName("bad name"), std::invalid_argument);
}

TEST(NodeTest, SubclassLifecycleAndSafeStateOrdering)
{
    InstrumentedNode node("arm/motor");
    EXPECT_EQ(node.getState(), LifecycleState::Constructed);
    EXPECT_EQ(node.getTransState(), LifecycleTransition::None);
    EXPECT_FALSE(node.isRunning());
    EXPECT_FALSE(node.isTransitioning());
    EXPECT_FALSE(node.isInitialized());
    EXPECT_FALSE(node.isFaulted());
    EXPECT_FALSE(node.isFinished());
    EXPECT_TRUE(node.isSafeState());
    EXPECT_FALSE(node.isSelfDriven());

    ASSERT_TRUE(node.initialize().ok());
    EXPECT_TRUE(node.isInitialized());
    EXPECT_EQ(node.getState(), LifecycleState::Ready);

    ASSERT_TRUE(node.start().ok());
    EXPECT_TRUE(node.isRunning());
    EXPECT_FALSE(node.isSafeState());

    ASSERT_TRUE(node.stop().ok());
    EXPECT_EQ(node.getState(), LifecycleState::Ready);
    EXPECT_TRUE(node.isSafeState());

    ASSERT_TRUE(node.start().ok());
    ASSERT_EQ(node.fault().status, TransitionStatus::Faulted);
    EXPECT_TRUE(node.isFaulted());
    EXPECT_TRUE(node.isSafeState());

    ASSERT_TRUE(node.recover().ok());
    EXPECT_EQ(node.getState(), LifecycleState::Ready);

    ASSERT_TRUE(node.shutdown().ok());
    EXPECT_TRUE(node.isFinished());
    EXPECT_FALSE(node.isInitialized());

    const std::vector<std::string> expected = {
        "onInit",
        "onAfterInit",
        "onAfterTransition:Initialize",
        "onTransition:Initialize",
        "onStart",
        "onAfterTransition:Start",
        "onTransition:Start",
        "onBeforeStop",
        "onStop",
        "onAfterTransition:Stop",
        "onTransition:Stop",
        "onStart",
        "onAfterTransition:Start",
        "onTransition:Start",
        "onBeforeError:Running",
        "enterSafeState",
        "onError:Running",
        "onAfterTransition:Fault",
        "onTransition:Fault",
        "onRecover",
        "onAfterTransition:Recover",
        "onTransition:Recover",
        "onBeforeShutdown",
        "onShutdown",
        "onAfterTransition:Shutdown",
        "onTransition:Shutdown",
    };
    EXPECT_EQ(node.events, expected);
}

TEST(NodeTest, AfterInitFailureSafeStateExceptionAndZeroCallbackDestroy)
{
    {
        InstrumentedNode node("fail_init");
        node.init_ok = false;
        const TransitionResult init_res = node.initialize();
        EXPECT_EQ(init_res.status, TransitionStatus::Faulted);
        EXPECT_TRUE(node.isFaulted());
        EXPECT_FALSE(node.isInitialized());

        const std::vector<std::string> expected = {
            "onInit",
            "onBeforeError:Constructed",
            "enterSafeState",
            "onError:Constructed",
            "onAfterTransition:Initialize",
            "onTransition:Initialize",
        };
        EXPECT_EQ(node.events, expected);
    }

    {
        InstrumentedNode node("fail_after_init");
        node.after_init_ok = false;
        const TransitionResult init_res = node.initialize();
        EXPECT_EQ(init_res.status, TransitionStatus::Faulted);
        EXPECT_TRUE(node.isFaulted());
        EXPECT_FALSE(node.isInitialized());

        const TransitionResult shut_res = node.shutdown();
        EXPECT_TRUE(shut_res.ok());
        EXPECT_TRUE(node.isFinished());

        const std::vector<std::string> expected = {
            "onInit",
            "onAfterInit",
            "onBeforeError:Constructed",
            "enterSafeState",
            "onError:Constructed",
            "onAfterTransition:Initialize",
            "onTransition:Initialize",
            "onAfterTransition:Shutdown",
            "onTransition:Shutdown",
        };
        EXPECT_EQ(node.events, expected);
    }

    {
        InstrumentedNode node("safe_state_throw");
        node.throw_in_safe_state = true;
        ASSERT_TRUE(node.initialize().ok());
        ASSERT_TRUE(node.start().ok());
        const TransitionResult fault_res = node.fault();
        EXPECT_EQ(fault_res.status, TransitionStatus::Faulted);
        EXPECT_TRUE(node.isFaulted());
        EXPECT_NE(fault_res.error_exception, nullptr);
        EXPECT_THROW(fault_res.rethrowIfException(), std::runtime_error);
        ASSERT_GE(node.events.size(), 4U);
        EXPECT_EQ(node.events[node.events.size() - 4U], "enterSafeState");
        EXPECT_EQ(node.events[node.events.size() - 3U], "onError:Running");
    }

    std::vector<std::string> observed;
    {
        Lifecycle::Callbacks cbs {};
        cbs.on_stop = [&]() { observed.push_back("on_stop"); };
        cbs.on_shutdown = [&]() { observed.push_back("on_shutdown"); };
        cbs.on_error = [&](LifecycleState) { observed.push_back("on_error"); };
        Node node("zero_dtor", std::move(cbs));
        ASSERT_TRUE(node.initialize().ok());
        ASSERT_TRUE(node.start().ok());
    }
    EXPECT_TRUE(observed.empty());
}

TEST(NodeTest, DefaultAndCallbackDrivenNode)
{
    {
        Node plain("plain_node");
        EXPECT_TRUE(plain.isSafeState());
        EXPECT_FALSE(plain.isSelfDriven());
        EXPECT_EQ(plain.getEpoch(), 0ULL);
        EXPECT_EQ(plain.getTransitionCount(), 0ULL);
        EXPECT_EQ(plain.getErrorCount(), 0ULL);
        EXPECT_EQ(plain.getLifecycle().getName(), "plain_node");

        ASSERT_TRUE(plain.initialize().ok());
        ASSERT_TRUE(plain.start().ok());
        EXPECT_TRUE(plain.step(TickInfo {}));
        EXPECT_EQ(plain.getStats().tick_count, 1ULL);
        ASSERT_TRUE(plain.stop().ok());
        ASSERT_EQ(plain.fault().status, TransitionStatus::Faulted);
        EXPECT_EQ(plain.recover().status, TransitionStatus::Rejected);
        ASSERT_TRUE(plain.shutdown().ok());
        EXPECT_GT(plain.getEpoch(), 0ULL);
        EXPECT_GT(plain.getTransitionCount(), 0ULL);
        EXPECT_EQ(plain.getErrorCount(), 1ULL);
    }

    std::vector<std::string> log_seq;
    Lifecycle::Callbacks cbs {};
    cbs.on_init = [&]() {
        log_seq.push_back("init");
        return true;
    };
    cbs.on_start = [&]() {
        log_seq.push_back("start");
        return true;
    };
    cbs.on_stop = [&]() { log_seq.push_back("stop"); };
    cbs.on_shutdown = [&]() { log_seq.push_back("shutdown"); };
    cbs.on_error = [&](LifecycleState prev) {
        log_seq.push_back(std::string("error:") + std::string(toString(prev)));
    };
    cbs.on_recover = [&]() {
        log_seq.push_back("recover");
        return true;
    };
    cbs.on_transition = [&](const TransitionResult& res) {
        log_seq.push_back(std::string("trans:") + std::string(toString(res.transition)));
    };

    std::uint64_t ticks = 0ULL;
    Node node(
        "cb_node",
        std::move(cbs),
        [&](const TickInfo& info) {
            ++ticks;
            EXPECT_EQ(info.missed_ticks, 2ULL);
        }
    );

    ASSERT_TRUE(node.tryTransition(LifecycleTransition::Initialize).ok());
    ASSERT_TRUE(node.transition(LifecycleTransition::Start).ok());
    TickInfo info {};
    info.missed_ticks = 2ULL;
    EXPECT_TRUE(node.step(info));
    EXPECT_EQ(ticks, 1ULL);
    ASSERT_TRUE(node.stop().ok());
    ASSERT_EQ(node.fault().status, TransitionStatus::Faulted);
    ASSERT_TRUE(node.recover().ok());
    ASSERT_TRUE(node.shutdown().ok());

    const std::vector<std::string> expected = {
        "init",          "trans:Initialize", "start",    "trans:Start",    "stop",
        "trans:Stop",    "error:Ready",      "trans:Fault", "recover",     "trans:Recover",
        "shutdown",      "trans:Shutdown",
    };
    EXPECT_EQ(log_seq, expected);
}

TEST(NodeTest, StepGatingStatsExceptionFaultingAndLogging)
{
    Logger::Option log_opt {};
    log_opt.async = false;
    Logger logger("node_test", LogLevel::level::VERBOSE, log_opt);
    RecordingAppender appender;
    logger.setAppender(&appender);

    NodeOption opt {};
    opt.logger = &logger;
    InstrumentedNode node("ctrl/loop", std::move(opt));

    TickInfo info {};
    info.dt = Duration::fromMilliseconds(2);
    info.missed_ticks = 0ULL;

    EXPECT_FALSE(node.step(info));
    ASSERT_TRUE(node.initialize().ok());
    EXPECT_FALSE(node.step(info));
    ASSERT_TRUE(node.start().ok());

    EXPECT_TRUE(node.step(info));
    EXPECT_TRUE(node.step(info));
    const NodeStats stats = node.getStats();
    EXPECT_EQ(stats.tick_count, 2ULL);
    EXPECT_GE(stats.last_tick_ns, 0LL);
    EXPECT_GE(stats.max_tick_ns, stats.last_tick_ns);
    EXPECT_EQ(node.last_tick.dt, info.dt);
    EXPECT_NE(stats, (NodeStats { 0ULL, stats.last_tick_ns, stats.max_tick_ns }));
    EXPECT_NE(stats, (NodeStats { stats.tick_count, stats.last_tick_ns + 1LL, stats.max_tick_ns }));
    EXPECT_NE(stats, (NodeStats { stats.tick_count, stats.last_tick_ns, stats.max_tick_ns + 1LL }));

    node.resetStats();
    EXPECT_EQ(node.getStats(), (NodeStats { 0ULL, 0LL, 0LL }));

    node.emitLog(LogLevel::level::INFO, "ready_msg");

    node.throw_in_tick_std = true;
    EXPECT_FALSE(node.step(info));
    EXPECT_TRUE(node.isFaulted());
    EXPECT_TRUE(node.isSafeState());
    EXPECT_FALSE(node.step(info));

    node.throw_in_tick_std = false;
    ASSERT_TRUE(node.recover().ok());
    ASSERT_TRUE(node.start().ok());
    node.throw_in_tick_non_std = true;
    EXPECT_FALSE(node.step(info));
    EXPECT_TRUE(node.isFaulted());
    EXPECT_TRUE(node.isSafeState());

    node.throw_in_tick_non_std = false;
    ASSERT_TRUE(node.recover().ok());
    ASSERT_TRUE(node.start().ok());
    node.stop_self_in_tick = true;
    EXPECT_TRUE(node.step(info));
    EXPECT_EQ(node.getState(), LifecycleState::Ready);
    EXPECT_FALSE(node.step(info));

    ASSERT_TRUE(node.shutdown().ok());
    EXPECT_FALSE(node.step(info));

    const auto entries = appender.snapshot();
    ASSERT_EQ(entries.size(), 3U);
    EXPECT_EQ(entries[0].level, LogLevel::level::INFO);
    EXPECT_EQ(entries[0].tag, "ctrl/loop");
    EXPECT_EQ(entries[0].msg, "ready_msg");
    EXPECT_EQ(entries[1].level, LogLevel::level::ERROR);
    EXPECT_EQ(entries[1].tag, "ctrl/loop");
    EXPECT_EQ(entries[1].msg, "simulated tick fault");
    EXPECT_EQ(entries[2].level, LogLevel::level::ERROR);
    EXPECT_EQ(entries[2].tag, "ctrl/loop");
    EXPECT_EQ(entries[2].msg, "uncaught non-standard exception in Node::tick");

    logger.removeAppender(&appender);
}

TEST(NodeTest, ConfigAndLoggerAttachment)
{
    Node bare("bare_node");
    EXPECT_FALSE(bare.hasConfig());
    EXPECT_EQ(bare.tryGetConfig(), nullptr);
    EXPECT_THROW((void)bare.getConfig(), std::logic_error);
    EXPECT_EQ(bare.getLogger(), nullptr);

    Logger::Option log_opt {};
    log_opt.async = false;
    Logger logger("cfg_test", LogLevel::level::WARN, log_opt);
    RecordingAppender appender;
    logger.setAppender(&appender);

    NodeOption opt {};
    opt.config = YAMLConfig::fromString("rate_hz: 500\nkp: 2.5\n");
    InstrumentedNode with_cfg("cfg_node", std::move(opt));
    EXPECT_TRUE(with_cfg.hasConfig());
    ASSERT_NE(with_cfg.tryGetConfig(), nullptr);
    EXPECT_EQ(with_cfg.getConfig().get<int>("rate_hz"), 500);
    EXPECT_DOUBLE_EQ(with_cfg.getConfig().get<double>("kp"), 2.5);

    with_cfg.emitLog(LogLevel::level::WARN, "ignored_without_logger");
    with_cfg.setLogger(&logger);
    EXPECT_EQ(with_cfg.getLogger(), &logger);
    with_cfg.emitLog(LogLevel::level::INFO, "filtered_below_threshold");
    with_cfg.emitLog(LogLevel::level::WARN, "delivered_warn");
    ASSERT_TRUE(logger.setTagLevel("cfg_node", LogLevel::level::ERROR));
    with_cfg.emitLog(LogLevel::level::WARN, "filtered_by_tag_override");
    with_cfg.emitLog(LogLevel::level::ERROR, "delivered_error");
    with_cfg.setLogger(nullptr);
    EXPECT_EQ(with_cfg.getLogger(), nullptr);

    const auto entries = appender.snapshot();
    ASSERT_EQ(entries.size(), 2U);
    EXPECT_EQ(entries[0].msg, "delivered_warn");
    EXPECT_EQ(entries[1].msg, "delivered_error");
    logger.removeAppender(&appender);
}

TEST(NodeTest, DirectCommMemberOwnershipIntegration)
{
    const std::string cmd_topic = "test_node_cmd/" + mar::test::uniqueTestName("cmd");
    Publisher<MotorCmd> cmd_pub(cmd_topic);

    const std::string node_name = "arm/" + mar::test::uniqueTestName("motor");
    DirectCommNode motor(node_name, "/" + cmd_topic);
    ASSERT_TRUE(motor.initialize().ok());

    Subscriber<MotorState> state_sub(motor.getStateTopic(), ReceivePolicy::Sequential);
    ASSERT_TRUE(motor.start().ok());
    EXPECT_FALSE(motor.isSafeState());

    ASSERT_TRUE(cmd_pub.publish(MotorCmd { 7U, 12.5F }));
    EXPECT_TRUE(motor.step(TickInfo {}));

    MotorState rx {};
    ASSERT_TRUE(state_sub.subscribe(rx));
    EXPECT_EQ(rx.seq, 7U);
    EXPECT_FLOAT_EQ(rx.applied_torque, 12.5F);
    EXPECT_FALSE(rx.safe_stopped);

    ASSERT_EQ(motor.fault().status, TransitionStatus::Faulted);
    EXPECT_TRUE(motor.isSafeState());
    ASSERT_TRUE(state_sub.subscribe(rx));
    EXPECT_EQ(rx.seq, 8U);
    EXPECT_FLOAT_EQ(rx.applied_torque, 0.0F);
    EXPECT_TRUE(rx.safe_stopped);

    ASSERT_TRUE(motor.shutdown().ok());
    EXPECT_TRUE(motor.isFinished());
}

TEST(NodeTest, LifecycleServiceIPCAndWaitSet)
{
    Node disabled("no_svc");
    EXPECT_FALSE(disabled.hasLifecycleService());
    EXPECT_EQ(disabled.getLifecycleServiceWaitFD(), -1);
    EXPECT_TRUE(disabled.getLifecycleServiceName().empty());
    EXPECT_EQ(disabled.processLifecycleService(), 0U);

    const std::string node_name = "svc_node/" + mar::test::uniqueTestName("default");
    NodeOption opt {};
    opt.enable_lifecycle_service = true;
    InstrumentedNode node(node_name, std::move(opt));

    ASSERT_TRUE(node.hasLifecycleService());
    ASSERT_GE(node.getLifecycleServiceWaitFD(), 0);
    EXPECT_EQ(node.getLifecycleServiceName(), node_name + "/lifecycle");

    {
        NodeOption dup_opt {};
        dup_opt.enable_lifecycle_service = true;
        dup_opt.lifecycle_service_name = std::string(node.getLifecycleServiceName());
        EXPECT_THROW((void)Node("dup_node", std::move(dup_opt)), std::system_error);
    }

    WaitSet<4> wait_set;
    ASSERT_TRUE(wait_set.addFD(node.getLifecycleServiceWaitFD(), EventMask::Readable, 42U));

    ServiceClient<LifecycleService> client(node.getLifecycleServiceName());
    auto send_cmd = [&](LifecycleCommand cmd) {
        auto pending = client.callAsync(
            LifecycleServiceRequest { cmd, {} },
            Duration::fromMilliseconds(500)
        );
        EXPECT_TRUE(pending.ok());
        const auto wait_res = wait_set.waitFor(Duration::fromMilliseconds(500));
        EXPECT_EQ(wait_res.status, WaitStatus::Ready);
        EXPECT_GE(node.processLifecycleService(), 1U);
        return pending.value->wait();
    };

    auto res = send_cmd(LifecycleCommand::GetState);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Constructed);
    EXPECT_EQ(res.value->status, TransitionStatus::Succeeded);
    EXPECT_TRUE(res.value->safe_state);

    res = send_cmd(LifecycleCommand::Start);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->status, TransitionStatus::InvalidTransition);
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Constructed);

    res = send_cmd(LifecycleCommand::Initialize);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->status, TransitionStatus::Succeeded);
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Ready);
    EXPECT_TRUE(res.value->snapshot.initialized);

    res = send_cmd(LifecycleCommand::Start);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->status, TransitionStatus::Succeeded);
    EXPECT_TRUE(res.value->snapshot.isRunning());
    EXPECT_FALSE(res.value->safe_state);

    res = send_cmd(LifecycleCommand::Stop);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->status, TransitionStatus::Succeeded);
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Ready);
    EXPECT_TRUE(res.value->safe_state);

    res = send_cmd(LifecycleCommand::Start);
    ASSERT_TRUE(res.ok());
    EXPECT_TRUE(res.value->snapshot.isRunning());

    res = send_cmd(LifecycleCommand::Fault);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->status, TransitionStatus::Faulted);
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Faulted);
    EXPECT_TRUE(res.value->safe_state);

    res = send_cmd(LifecycleCommand::Recover);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->status, TransitionStatus::Succeeded);
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Ready);

    res = send_cmd(LifecycleCommand::Shutdown);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->status, TransitionStatus::Succeeded);
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Finished);
    EXPECT_FALSE(res.value->snapshot.initialized);

    res = send_cmd(LifecycleCommand::GetState);
    ASSERT_TRUE(res.ok());
    EXPECT_EQ(res.value->snapshot.state, LifecycleState::Finished);

    res = send_cmd(static_cast<LifecycleCommand>(99U));
    EXPECT_FALSE(res.ok());
    EXPECT_EQ(res.error, ServiceError::ServiceFailed);
}

TEST(NodeTest, MultiProcessLifecycleServiceControl)
{
    const std::string svc_name = "mp_node_lc/" + mar::test::uniqueTestName("proc");

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);

    if (child == 0)
    {
        int code = 0;
        {
            NodeOption opt {};
            opt.enable_lifecycle_service = true;
            opt.lifecycle_service_name = svc_name;
            InstrumentedNode node("mp_worker", std::move(opt));

            WaitSet<2> ws;
            if (!ws.addFD(node.getLifecycleServiceWaitFD(), EventMask::Readable, 1U))
            {
                ::_exit(10);
            }

            const MonotonicTimePoint deadline =
                MonotonicTimePoint::now() + Duration::fromSeconds(5);
            while (!node.isFinished() && MonotonicTimePoint::now() < deadline)
            {
                const auto wait_res = ws.waitUntil(deadline);
                if (wait_res.status == WaitStatus::Ready)
                {
                    (void)node.processLifecycleService();
                }
            }
            if (!node.isFinished())
            {
                code = 11;
            }
        }
        ::_exit(code);
    }

    ServiceClient<LifecycleService> client(svc_name);
    ASSERT_TRUE(client.waitForService(Duration::fromSeconds(3)));

    const auto timeout = Duration::fromMilliseconds(500);
    auto r_init =
        client.call(LifecycleServiceRequest { LifecycleCommand::Initialize, {} }, timeout);
    ASSERT_TRUE(r_init.ok());
    EXPECT_EQ(r_init.value->snapshot.state, LifecycleState::Ready);

    auto r_start = client.call(LifecycleServiceRequest { LifecycleCommand::Start, {} }, timeout);
    ASSERT_TRUE(r_start.ok());
    EXPECT_TRUE(r_start.value->snapshot.isRunning());
    EXPECT_FALSE(r_start.value->safe_state);

    auto r_fault = client.call(LifecycleServiceRequest { LifecycleCommand::Fault, {} }, timeout);
    ASSERT_TRUE(r_fault.ok());
    EXPECT_EQ(r_fault.value->snapshot.state, LifecycleState::Faulted);
    EXPECT_TRUE(r_fault.value->safe_state);

    auto r_shut = client.call(LifecycleServiceRequest { LifecycleCommand::Shutdown, {} }, timeout);
    ASSERT_TRUE(r_shut.ok());
    EXPECT_EQ(r_shut.value->snapshot.state, LifecycleState::Finished);

    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
}

TEST(NodeTest, ConcurrentStepStatsAndSnapshotReaders)
{
    Node node("concurrent_node");
    ASSERT_TRUE(node.initialize().ok());
    ASSERT_TRUE(node.start().ok());

    std::atomic<bool> done { false };
    std::vector<std::thread> readers;
    for (int i = 0; i < 4; ++i)
    {
        readers.emplace_back([&]() {
            while (!done.load(std::memory_order_acquire))
            {
                const LifecycleSnapshot snap = node.getSnapshot();
                EXPECT_TRUE(
                    snap.state == LifecycleState::Ready || snap.state == LifecycleState::Running
                    || snap.state == LifecycleState::Finished
                );
                const NodeStats st = node.getStats();
                EXPECT_GE(st.max_tick_ns, 0LL);
                EXPECT_EQ(node.getLogger(), nullptr);
            }
        });
    }

    TickInfo info {};
    for (int round = 0; round < 50; ++round)
    {
        for (int t = 0; t < 20; ++t)
        {
            EXPECT_TRUE(node.step(info));
        }
        ASSERT_TRUE(node.stop().ok());
        ASSERT_TRUE(node.start().ok());
    }
    ASSERT_TRUE(node.shutdown().ok());
    done.store(true, std::memory_order_release);

    for (auto& reader: readers)
    {
        reader.join();
    }

    EXPECT_EQ(node.getStats().tick_count, 1000ULL);
    EXPECT_TRUE(node.isFinished());
}

TEST(NodeTest, ConcurrentExternalStopAndSelfFaultInTickDoesNotDeadlock)
{
    std::atomic<bool> in_tick { false };
    std::atomic<bool> release_tick { false };
    std::atomic<int> safe_entries { 0 };
    std::atomic<int> stop_entries { 0 };

    class RaceNode final: public Node {
    public:
        RaceNode(
            std::atomic<bool>& in_t,
            std::atomic<bool>& rel_t,
            std::atomic<int>& safe,
            std::atomic<int>& stops
        ):
            Node("node/stop_fault_race"),
            in_tick_(in_t),
            release_tick_(rel_t),
            safe_entries_(safe),
            stop_entries_(stops)
        {}

    protected:
        void tick(const TickInfo&) override
        {
            in_tick_.store(true, std::memory_order_release);
            while (!release_tick_.load(std::memory_order_acquire))
            {
                mar::osal::sleepFor(Duration::fromMicroseconds(200));
            }
            (void)fault();
        }

        void onStop() override
        {
            stop_entries_.fetch_add(1, std::memory_order_relaxed);
        }

        void enterSafeState() override
        {
            safe_entries_.fetch_add(1, std::memory_order_relaxed);
        }

    private:
        std::atomic<bool>& in_tick_;
        std::atomic<bool>& release_tick_;
        std::atomic<int>& safe_entries_;
        std::atomic<int>& stop_entries_;
    };

    RaceNode node(in_tick, release_tick, safe_entries, stop_entries);
    ASSERT_TRUE(node.initialize().ok());
    ASSERT_TRUE(node.start().ok());

    std::thread stepper([&]() {
        TickInfo info {};
        EXPECT_FALSE(node.step(info));
    });

    while (!in_tick.load(std::memory_order_acquire))
    {
        mar::osal::sleepFor(Duration::fromMicroseconds(200));
    }

    std::thread stopper([&]() {
        const auto res = node.stop();
        EXPECT_TRUE(res.ok());
    });

    mar::osal::sleepFor(Duration::fromMilliseconds(10));
    release_tick.store(true, std::memory_order_release);

    stepper.join();
    stopper.join();

    EXPECT_EQ(stop_entries.load(), 1);
    EXPECT_EQ(safe_entries.load(), 1);
    EXPECT_TRUE(node.isFaulted());
    ASSERT_TRUE(node.shutdown().ok());
}

TEST(NodeTest, DirectFaultInsideTickReturnsFalseWithoutIncrementingTickCount)
{
    std::atomic<int> safe_entries { 0 };
    std::atomic<int> error_entries { 0 };

    class DirectFaultNode final: public Node {
    public:
        DirectFaultNode(std::atomic<int>& safe, std::atomic<int>& err):
            Node("node/direct_fault_in_tick"),
            safe_entries_(safe),
            error_entries_(err)
        {}

        bool trigger_fault { false };

    protected:
        void tick(const TickInfo&) override
        {
            if (trigger_fault)
            {
                const auto res = fault();
                EXPECT_EQ(res.status, TransitionStatus::Faulted);
            }
        }

        void enterSafeState() override
        {
            safe_entries_.fetch_add(1, std::memory_order_relaxed);
        }

        void onError(LifecycleState) override
        {
            error_entries_.fetch_add(1, std::memory_order_relaxed);
        }

    private:
        std::atomic<int>& safe_entries_;
        std::atomic<int>& error_entries_;
    };

    DirectFaultNode node(safe_entries, error_entries);
    ASSERT_TRUE(node.initialize().ok());
    ASSERT_TRUE(node.start().ok());

    TickInfo info {};
    EXPECT_TRUE(node.step(info));
    EXPECT_EQ(node.getStats().tick_count, 1ULL);

    node.trigger_fault = true;
    EXPECT_FALSE(node.step(info));
    EXPECT_TRUE(node.isFaulted());
    EXPECT_EQ(node.getStats().tick_count, 1ULL);
    EXPECT_EQ(safe_entries.load(), 1);
    EXPECT_EQ(error_entries.load(), 1);
    ASSERT_TRUE(node.shutdown().ok());

    {
        std::atomic<int> try_safe { 0 };
        mar::core::Lifecycle::Callbacks cbs {};
        cbs.on_error = [&](LifecycleState) {
            try_safe.fetch_add(1, std::memory_order_relaxed);
        };
        Node* self = nullptr;
        Node try_fault_node(
            "node/try_fault_in_tick",
            std::move(cbs),
            [&](const TickInfo&) {
                const auto res = self->tryTransition(LifecycleTransition::Fault);
                EXPECT_EQ(res.status, TransitionStatus::Faulted);
            }
        );
        self = &try_fault_node;
        ASSERT_TRUE(try_fault_node.initialize().ok());
        ASSERT_TRUE(try_fault_node.start().ok());
        EXPECT_FALSE(try_fault_node.step(info));
        EXPECT_TRUE(try_fault_node.isFaulted());
        EXPECT_EQ(try_fault_node.getStats().tick_count, 0ULL);
        EXPECT_EQ(try_safe.load(), 1);
        ASSERT_TRUE(try_fault_node.shutdown().ok());
    }

    {
        mar::core::Lifecycle::Callbacks cbs {};
        cbs.on_stop = []() { throw std::runtime_error("stop hook fault"); };
        Node* self = nullptr;
        Node stop_throw_node(
            "node/stop_throw_in_tick",
            std::move(cbs),
            [&](const TickInfo&) {
                const auto res = self->stop();
                EXPECT_EQ(res.to, LifecycleState::Faulted);
            }
        );
        self = &stop_throw_node;
        ASSERT_TRUE(stop_throw_node.initialize().ok());
        ASSERT_TRUE(stop_throw_node.start().ok());
        EXPECT_FALSE(stop_throw_node.step(info));
        EXPECT_TRUE(stop_throw_node.isFaulted());
        EXPECT_EQ(stop_throw_node.getStats().tick_count, 0ULL);
        ASSERT_TRUE(stop_throw_node.shutdown().ok());
    }
}

} // namespace
