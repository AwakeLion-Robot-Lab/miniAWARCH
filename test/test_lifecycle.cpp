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
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/core/lifecycle.hpp"

namespace {

using mar::isValidTransition;
using mar::Lifecycle;
using mar::LifecycleSnapshot;
using mar::LifecycleState;
using mar::LifecycleTransition;
using mar::toString;
using mar::TransitionResult;
using mar::TransitionStatus;

/* Compile-time trait, wire-layout, and noexcept guarantees */
static_assert(std::atomic<std::uint64_t>::is_always_lock_free);
static_assert(mar::RawPODMessageCpt<LifecycleSnapshot>);
static_assert(sizeof(LifecycleSnapshot) == 16U);
static_assert(alignof(LifecycleSnapshot) == 8U);
static_assert(!std::is_copy_constructible_v<Lifecycle>);
static_assert(!std::is_copy_assignable_v<Lifecycle>);
static_assert(!std::is_move_constructible_v<Lifecycle>);
static_assert(!std::is_move_assignable_v<Lifecycle>);
static_assert(std::is_nothrow_destructible_v<Lifecycle>);

static_assert(noexcept(std::declval<const Lifecycle&>().getName()));
static_assert(noexcept(std::declval<const Lifecycle&>().getSnapshot()));
static_assert(noexcept(std::declval<const Lifecycle&>().getState()));
static_assert(noexcept(std::declval<const Lifecycle&>().getTransState()));
static_assert(noexcept(std::declval<const Lifecycle&>().isRunning()));
static_assert(noexcept(std::declval<const Lifecycle&>().isTransitioning()));
static_assert(noexcept(std::declval<const Lifecycle&>().isInitialized()));
static_assert(noexcept(std::declval<const Lifecycle&>().isFaulted()));
static_assert(noexcept(std::declval<const Lifecycle&>().isFinished()));
static_assert(noexcept(std::declval<const Lifecycle&>().getEpoch()));
static_assert(noexcept(std::declval<const Lifecycle&>().getTransitionCount()));
static_assert(noexcept(std::declval<const Lifecycle&>().getErrorCount()));
static_assert(noexcept(std::declval<const TransitionResult&>().ok()));

/* Constexpr snapshot predicate checks */
constexpr LifecycleSnapshot kSnapRunning {
    LifecycleState::Running, LifecycleTransition::None, true, {}, 4ULL,
};
constexpr LifecycleSnapshot kSnapStopping {
    LifecycleState::Running, LifecycleTransition::Stop, true, {}, 5ULL,
};
constexpr LifecycleSnapshot kSnapFaulted {
    LifecycleState::Faulted, LifecycleTransition::None, false, {}, 3ULL,
};
constexpr LifecycleSnapshot kSnapFinished {
    LifecycleState::Finished, LifecycleTransition::None, false, {}, 6ULL,
};
static_assert(kSnapRunning.isRunning());
static_assert(!kSnapRunning.isTransitioning());
static_assert(!kSnapRunning.isFaulted());
static_assert(!kSnapRunning.isFinished());
static_assert(!kSnapStopping.isRunning());
static_assert(kSnapStopping.isTransitioning());
static_assert(kSnapFaulted.isFaulted());
static_assert(kSnapFinished.isFinished());
static_assert(kSnapRunning == kSnapRunning);
static_assert(kSnapRunning != kSnapStopping);

/* Complete constexpr transition matrix */
static_assert(!isValidTransition(LifecycleState::Constructed, LifecycleTransition::None));
static_assert(isValidTransition(LifecycleState::Constructed, LifecycleTransition::Initialize));
static_assert(!isValidTransition(LifecycleState::Constructed, LifecycleTransition::Start));
static_assert(!isValidTransition(LifecycleState::Constructed, LifecycleTransition::Stop));
static_assert(!isValidTransition(LifecycleState::Constructed, LifecycleTransition::Recover));
static_assert(isValidTransition(LifecycleState::Constructed, LifecycleTransition::Fault));
static_assert(isValidTransition(LifecycleState::Constructed, LifecycleTransition::Shutdown));

static_assert(!isValidTransition(LifecycleState::Ready, LifecycleTransition::None));
static_assert(!isValidTransition(LifecycleState::Ready, LifecycleTransition::Initialize));
static_assert(isValidTransition(LifecycleState::Ready, LifecycleTransition::Start));
static_assert(!isValidTransition(LifecycleState::Ready, LifecycleTransition::Stop));
static_assert(!isValidTransition(LifecycleState::Ready, LifecycleTransition::Recover));
static_assert(isValidTransition(LifecycleState::Ready, LifecycleTransition::Fault));
static_assert(isValidTransition(LifecycleState::Ready, LifecycleTransition::Shutdown));

static_assert(!isValidTransition(LifecycleState::Running, LifecycleTransition::None));
static_assert(!isValidTransition(LifecycleState::Running, LifecycleTransition::Initialize));
static_assert(!isValidTransition(LifecycleState::Running, LifecycleTransition::Start));
static_assert(isValidTransition(LifecycleState::Running, LifecycleTransition::Stop));
static_assert(!isValidTransition(LifecycleState::Running, LifecycleTransition::Recover));
static_assert(isValidTransition(LifecycleState::Running, LifecycleTransition::Fault));
static_assert(isValidTransition(LifecycleState::Running, LifecycleTransition::Shutdown));

static_assert(!isValidTransition(LifecycleState::Faulted, LifecycleTransition::None));
static_assert(!isValidTransition(LifecycleState::Faulted, LifecycleTransition::Initialize));
static_assert(!isValidTransition(LifecycleState::Faulted, LifecycleTransition::Start));
static_assert(!isValidTransition(LifecycleState::Faulted, LifecycleTransition::Stop));
static_assert(isValidTransition(LifecycleState::Faulted, LifecycleTransition::Recover));
static_assert(!isValidTransition(LifecycleState::Faulted, LifecycleTransition::Fault));
static_assert(isValidTransition(LifecycleState::Faulted, LifecycleTransition::Shutdown));

static_assert(!isValidTransition(LifecycleState::Finished, LifecycleTransition::None));
static_assert(!isValidTransition(LifecycleState::Finished, LifecycleTransition::Initialize));
static_assert(!isValidTransition(LifecycleState::Finished, LifecycleTransition::Start));
static_assert(!isValidTransition(LifecycleState::Finished, LifecycleTransition::Stop));
static_assert(!isValidTransition(LifecycleState::Finished, LifecycleTransition::Recover));
static_assert(!isValidTransition(LifecycleState::Finished, LifecycleTransition::Fault));
static_assert(!isValidTransition(LifecycleState::Finished, LifecycleTransition::Shutdown));
static_assert(!isValidTransition(static_cast<LifecycleState>(99U), LifecycleTransition::Shutdown));
static_assert(
    !isValidTransition(LifecycleState::Constructed, static_cast<LifecycleTransition>(99U))
);

/* Constexpr string formatting */
static_assert(toString(LifecycleState::Constructed) == "Constructed");
static_assert(toString(LifecycleState::Ready) == "Ready");
static_assert(toString(LifecycleState::Running) == "Running");
static_assert(toString(LifecycleState::Faulted) == "Faulted");
static_assert(toString(LifecycleState::Finished) == "Finished");
static_assert(toString(static_cast<LifecycleState>(250U)) == "Unknown");

static_assert(toString(LifecycleTransition::None) == "None");
static_assert(toString(LifecycleTransition::Initialize) == "Initialize");
static_assert(toString(LifecycleTransition::Start) == "Start");
static_assert(toString(LifecycleTransition::Stop) == "Stop");
static_assert(toString(LifecycleTransition::Recover) == "Recover");
static_assert(toString(LifecycleTransition::Fault) == "Fault");
static_assert(toString(LifecycleTransition::Shutdown) == "Shutdown");
static_assert(toString(static_cast<LifecycleTransition>(250U)) == "Unknown");

static_assert(toString(TransitionStatus::Succeeded) == "Succeeded");
static_assert(toString(TransitionStatus::Rejected) == "Rejected");
static_assert(toString(TransitionStatus::Faulted) == "Faulted");
static_assert(toString(TransitionStatus::InvalidTransition) == "InvalidTransition");
static_assert(toString(TransitionStatus::Busy) == "Busy");
static_assert(toString(TransitionStatus::ReentrantCall) == "ReentrantCall");
static_assert(toString(static_cast<TransitionStatus>(250U)) == "Unknown");

TEST(LifecycleTest, DefaultCallbacksHappyPathAndSnapshots)
{
    Lifecycle lc("motor_controller");
    EXPECT_EQ(lc.getName(), "motor_controller");
    EXPECT_EQ(lc.getState(), LifecycleState::Constructed);
    EXPECT_EQ(lc.getTransState(), LifecycleTransition::None);
    EXPECT_FALSE(lc.isRunning());
    EXPECT_FALSE(lc.isTransitioning());
    EXPECT_FALSE(lc.isInitialized());
    EXPECT_FALSE(lc.isFaulted());
    EXPECT_FALSE(lc.isFinished());
    EXPECT_EQ(lc.getEpoch(), 0ULL);
    EXPECT_EQ(lc.getTransitionCount(), 0ULL);
    EXPECT_EQ(lc.getErrorCount(), 0ULL);
    EXPECT_EQ(
        lc.getSnapshot(),
        (LifecycleSnapshot {
            LifecycleState::Constructed,
            LifecycleTransition::None,
            false,
            {},
            0ULL,
        })
    );

    const TransitionResult r1 = lc.initialize();
    EXPECT_TRUE(r1.ok());
    EXPECT_EQ(r1.status, TransitionStatus::Succeeded);
    EXPECT_EQ(r1.from, LifecycleState::Constructed);
    EXPECT_EQ(r1.to, LifecycleState::Ready);
    EXPECT_EQ(r1.transition, LifecycleTransition::Initialize);
    EXPECT_TRUE(r1.initialized);
    EXPECT_EQ(r1.epoch, 2ULL);
    EXPECT_EQ(r1.exception, nullptr);
    EXPECT_EQ(r1.error_exception, nullptr);
    EXPECT_NO_THROW(r1.rethrowIfException());
    EXPECT_EQ(lc.getState(), LifecycleState::Ready);
    EXPECT_EQ(lc.getTransState(), LifecycleTransition::None);
    EXPECT_TRUE(lc.isInitialized());
    EXPECT_FALSE(lc.isRunning());
    EXPECT_EQ(lc.getTransitionCount(), 1ULL);

    const TransitionResult r2 = lc.start();
    EXPECT_TRUE(r2.ok());
    EXPECT_EQ(r2.from, LifecycleState::Ready);
    EXPECT_EQ(r2.to, LifecycleState::Running);
    EXPECT_TRUE(r2.initialized);
    EXPECT_EQ(r2.epoch, 4ULL);
    EXPECT_TRUE(lc.isRunning());
    EXPECT_EQ(lc.getTransitionCount(), 2ULL);

    const TransitionResult r3 = lc.stop();
    EXPECT_TRUE(r3.ok());
    EXPECT_EQ(r3.from, LifecycleState::Running);
    EXPECT_EQ(r3.to, LifecycleState::Ready);
    EXPECT_TRUE(r3.initialized);
    EXPECT_EQ(r3.epoch, 6ULL);
    EXPECT_FALSE(lc.isRunning());
    EXPECT_TRUE(lc.isInitialized());
    EXPECT_EQ(lc.getTransitionCount(), 3ULL);

    const TransitionResult r4 = lc.start();
    EXPECT_TRUE(r4.ok());
    EXPECT_TRUE(lc.isRunning());
    EXPECT_EQ(r4.epoch, 8ULL);

    const TransitionResult r5 = lc.shutdown();
    EXPECT_TRUE(r5.ok());
    EXPECT_EQ(r5.from, LifecycleState::Running);
    EXPECT_EQ(r5.to, LifecycleState::Finished);
    EXPECT_FALSE(r5.initialized);
    EXPECT_EQ(r5.epoch, 10ULL);
    EXPECT_TRUE(lc.isFinished());
    EXPECT_FALSE(lc.isRunning());
    EXPECT_FALSE(lc.isInitialized());
    EXPECT_EQ(lc.getTransitionCount(), 5ULL);
    EXPECT_EQ(lc.getErrorCount(), 0ULL);
}

TEST(LifecycleTest, TransStateAndRunningVisibilityInsideEveryCallback)
{
    struct TraceEntry {
        std::string hook;
        LifecycleSnapshot snap;
        bool is_running { false };
    };

    std::vector<TraceEntry> trace;
    Lifecycle* self = nullptr;

    Lifecycle lc(
        "imu_node",
        Lifecycle::Callbacks {
            .on_init =
                [&]() {
                    trace.push_back({ "init", self->getSnapshot(), self->isRunning() });
                    return true;
                },
            .on_start =
                [&]() {
                    trace.push_back({ "start", self->getSnapshot(), self->isRunning() });
                    return true;
                },
            .on_stop =
                [&]() { trace.push_back({ "stop", self->getSnapshot(), self->isRunning() }); },
            .on_shutdown =
                [&]() { trace.push_back({ "shutdown", self->getSnapshot(), self->isRunning() }); },
            .on_error = [&](
                            LifecycleState
                        ) { trace.push_back({ "error", self->getSnapshot(), self->isRunning() }); },
            .on_recover =
                [&]() {
                    trace.push_back({ "recover", self->getSnapshot(), self->isRunning() });
                    return true;
                },
        }
    );
    self = &lc;

    ASSERT_TRUE(lc.initialize().ok());
    ASSERT_TRUE(lc.start().ok());
    ASSERT_TRUE(lc.stop().ok());
    ASSERT_TRUE(lc.start().ok());
    EXPECT_EQ(lc.fault().status, TransitionStatus::Faulted);
    ASSERT_TRUE(lc.recover().ok());
    ASSERT_TRUE(lc.start().ok());
    ASSERT_TRUE(lc.shutdown().ok());

    ASSERT_EQ(trace.size(), 9U);

    EXPECT_EQ(trace[0].hook, "init");
    EXPECT_EQ(trace[0].snap.state, LifecycleState::Constructed);
    EXPECT_EQ(trace[0].snap.trans_state, LifecycleTransition::Initialize);
    EXPECT_FALSE(trace[0].snap.initialized);
    EXPECT_FALSE(trace[0].is_running);

    EXPECT_EQ(trace[1].hook, "start");
    EXPECT_EQ(trace[1].snap.state, LifecycleState::Ready);
    EXPECT_EQ(trace[1].snap.trans_state, LifecycleTransition::Start);
    EXPECT_TRUE(trace[1].snap.initialized);
    EXPECT_FALSE(trace[1].is_running);

    EXPECT_EQ(trace[2].hook, "stop");
    EXPECT_EQ(trace[2].snap.state, LifecycleState::Running);
    EXPECT_EQ(trace[2].snap.trans_state, LifecycleTransition::Stop);
    EXPECT_TRUE(trace[2].snap.initialized);
    EXPECT_FALSE(trace[2].is_running);

    EXPECT_EQ(trace[3].hook, "start");
    EXPECT_EQ(trace[3].snap.state, LifecycleState::Ready);
    EXPECT_EQ(trace[3].snap.trans_state, LifecycleTransition::Start);
    EXPECT_FALSE(trace[3].is_running);

    EXPECT_EQ(trace[4].hook, "error");
    EXPECT_EQ(trace[4].snap.state, LifecycleState::Faulted);
    EXPECT_EQ(trace[4].snap.trans_state, LifecycleTransition::Fault);
    EXPECT_TRUE(trace[4].snap.initialized);
    EXPECT_FALSE(trace[4].is_running);

    EXPECT_EQ(trace[5].hook, "recover");
    EXPECT_EQ(trace[5].snap.state, LifecycleState::Faulted);
    EXPECT_EQ(trace[5].snap.trans_state, LifecycleTransition::Recover);
    EXPECT_TRUE(trace[5].snap.initialized);
    EXPECT_FALSE(trace[5].is_running);

    EXPECT_EQ(trace[6].hook, "start");
    EXPECT_EQ(trace[6].snap.state, LifecycleState::Ready);
    EXPECT_EQ(trace[6].snap.trans_state, LifecycleTransition::Start);
    EXPECT_FALSE(trace[6].is_running);

    /* Running -> Shutdown executes on_stop first, then on_shutdown, both with isRunning() == false */
    EXPECT_EQ(trace[7].hook, "stop");
    EXPECT_EQ(trace[7].snap.state, LifecycleState::Running);
    EXPECT_EQ(trace[7].snap.trans_state, LifecycleTransition::Shutdown);
    EXPECT_TRUE(trace[7].snap.initialized);
    EXPECT_FALSE(trace[7].is_running);

    EXPECT_EQ(trace[8].hook, "shutdown");
    EXPECT_EQ(trace[8].snap.state, LifecycleState::Running);
    EXPECT_EQ(trace[8].snap.trans_state, LifecycleTransition::Shutdown);
    EXPECT_TRUE(trace[8].snap.initialized);
    EXPECT_FALSE(trace[8].is_running);
}

TEST(LifecycleTest, ShutdownOrderAndInitializedGateAcrossAllStates)
{
    /* 1. From Constructed (initialized == false): skips both on_stop and on_shutdown */
    {
        std::vector<std::string> calls;
        Lifecycle lc(
            "s_constructed",
            Lifecycle::Callbacks {
                .on_stop = [&]() { calls.push_back("stop"); },
                .on_shutdown = [&]() { calls.push_back("shutdown"); },
            }
        );
        const TransitionResult res = lc.shutdown();
        EXPECT_TRUE(res.ok());
        EXPECT_EQ(res.from, LifecycleState::Constructed);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_FALSE(res.initialized);
        EXPECT_TRUE(calls.empty());
        EXPECT_TRUE(lc.isFinished());
    }

    /* 2. From Faulted after init failure (initialized == false): skips on_shutdown */
    {
        std::vector<std::string> calls;
        Lifecycle lc(
            "s_faulted_uninit",
            Lifecycle::Callbacks {
                .on_init = []() { return false; },
                .on_stop = [&]() { calls.push_back("stop"); },
                .on_shutdown = [&]() { calls.push_back("shutdown"); },
            }
        );
        EXPECT_EQ(lc.initialize().status, TransitionStatus::Faulted);
        EXPECT_FALSE(lc.isInitialized());
        const TransitionResult res = lc.shutdown();
        EXPECT_TRUE(res.ok());
        EXPECT_EQ(res.from, LifecycleState::Faulted);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_TRUE(calls.empty());
        EXPECT_TRUE(lc.isFinished());
    }

    /* 3. From Faulted after post-init fault (initialized == true): runs on_shutdown only */
    {
        std::vector<std::string> calls;
        Lifecycle lc(
            "s_faulted_init",
            Lifecycle::Callbacks {
                .on_stop = [&]() { calls.push_back("stop"); },
                .on_shutdown = [&]() { calls.push_back("shutdown"); },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        EXPECT_EQ(lc.fault().status, TransitionStatus::Faulted);
        EXPECT_TRUE(lc.isInitialized());
        const TransitionResult res = lc.shutdown();
        EXPECT_TRUE(res.ok());
        EXPECT_EQ(res.from, LifecycleState::Faulted);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_FALSE(lc.isInitialized());
        EXPECT_EQ(calls, (std::vector<std::string> { "shutdown" }));
    }

    /* 4. From Ready (initialized == true): runs on_shutdown only */
    {
        std::vector<std::string> calls;
        Lifecycle lc(
            "s_ready",
            Lifecycle::Callbacks {
                .on_stop = [&]() { calls.push_back("stop"); },
                .on_shutdown = [&]() { calls.push_back("shutdown"); },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        const TransitionResult res = lc.shutdown();
        EXPECT_TRUE(res.ok());
        EXPECT_EQ(res.from, LifecycleState::Ready);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_EQ(calls, (std::vector<std::string> { "shutdown" }));
    }

    /* 5. From Running (initialized == true): clears isRunning(), runs on_stop then on_shutdown */
    {
        std::vector<std::string> calls;
        Lifecycle* self = nullptr;
        Lifecycle lc(
            "s_running",
            Lifecycle::Callbacks {
                .on_stop =
                    [&]() {
                        EXPECT_FALSE(self->isRunning());
                        EXPECT_EQ(self->getTransState(), LifecycleTransition::Shutdown);
                        calls.push_back("stop");
                    },
                .on_shutdown =
                    [&]() {
                        EXPECT_FALSE(self->isRunning());
                        EXPECT_EQ(self->getTransState(), LifecycleTransition::Shutdown);
                        calls.push_back("shutdown");
                    },
            }
        );
        self = &lc;
        ASSERT_TRUE(lc.initialize().ok());
        ASSERT_TRUE(lc.start().ok());
        const TransitionResult res = lc.shutdown();
        EXPECT_TRUE(res.ok());
        EXPECT_EQ(res.from, LifecycleState::Running);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_FALSE(lc.isInitialized());
        EXPECT_EQ(calls, (std::vector<std::string> { "stop", "shutdown" }));
    }
}

TEST(LifecycleTest, InvalidTransitionsPreserveStateEpochAndCounters)
{
    Lifecycle lc("guard");
    int observer_calls = 0;
    lc.setTransitionObserver([&](const TransitionResult&) { ++observer_calls; });

    /* Constructed */
    for (LifecycleTransition t: { LifecycleTransition::None,
                                  LifecycleTransition::Start,
                                  LifecycleTransition::Stop,
                                  LifecycleTransition::Recover })
    {
        const TransitionResult res = lc.transition(t);
        EXPECT_FALSE(res.ok());
        EXPECT_EQ(res.status, TransitionStatus::InvalidTransition);
        EXPECT_EQ(res.from, LifecycleState::Constructed);
        EXPECT_EQ(res.to, LifecycleState::Constructed);
        EXPECT_EQ(res.transition, t);
        EXPECT_FALSE(res.initialized);
        EXPECT_EQ(res.epoch, 0ULL);
    }
    EXPECT_EQ(lc.getEpoch(), 0ULL);
    EXPECT_EQ(lc.getTransitionCount(), 0ULL);
    EXPECT_EQ(observer_calls, 0);

    /* Ready */
    ASSERT_TRUE(lc.initialize().ok());
    const std::uint64_t ready_epoch = lc.getEpoch();
    for (LifecycleTransition t: { LifecycleTransition::None,
                                  LifecycleTransition::Initialize,
                                  LifecycleTransition::Stop,
                                  LifecycleTransition::Recover })
    {
        const TransitionResult res = lc.transition(t);
        EXPECT_EQ(res.status, TransitionStatus::InvalidTransition);
        EXPECT_EQ(res.from, LifecycleState::Ready);
        EXPECT_EQ(res.to, LifecycleState::Ready);
        EXPECT_TRUE(res.initialized);
        EXPECT_EQ(res.epoch, ready_epoch);
    }
    EXPECT_EQ(lc.getEpoch(), ready_epoch);
    EXPECT_EQ(lc.getTransitionCount(), 1ULL);
    EXPECT_EQ(observer_calls, 1);

    /* Running */
    ASSERT_TRUE(lc.start().ok());
    const std::uint64_t running_epoch = lc.getEpoch();
    for (LifecycleTransition t: { LifecycleTransition::None,
                                  LifecycleTransition::Initialize,
                                  LifecycleTransition::Start,
                                  LifecycleTransition::Recover })
    {
        const TransitionResult res = lc.transition(t);
        EXPECT_EQ(res.status, TransitionStatus::InvalidTransition);
        EXPECT_EQ(res.from, LifecycleState::Running);
        EXPECT_EQ(res.to, LifecycleState::Running);
        EXPECT_TRUE(res.initialized);
        EXPECT_EQ(res.epoch, running_epoch);
    }
    EXPECT_EQ(lc.getEpoch(), running_epoch);
    EXPECT_EQ(lc.getTransitionCount(), 2ULL);
    EXPECT_EQ(observer_calls, 2);

    /* Faulted */
    EXPECT_EQ(lc.fault().status, TransitionStatus::Faulted);
    const std::uint64_t faulted_epoch = lc.getEpoch();
    for (LifecycleTransition t: { LifecycleTransition::None,
                                  LifecycleTransition::Initialize,
                                  LifecycleTransition::Start,
                                  LifecycleTransition::Stop,
                                  LifecycleTransition::Fault })
    {
        const TransitionResult res = lc.transition(t);
        EXPECT_EQ(res.status, TransitionStatus::InvalidTransition);
        EXPECT_EQ(res.from, LifecycleState::Faulted);
        EXPECT_EQ(res.to, LifecycleState::Faulted);
        EXPECT_EQ(res.epoch, faulted_epoch);
    }
    EXPECT_EQ(lc.getEpoch(), faulted_epoch);
    EXPECT_EQ(lc.getTransitionCount(), 3ULL);
    EXPECT_EQ(observer_calls, 3);

    /* Finished rejects every transition including Fault and Shutdown */
    ASSERT_TRUE(lc.shutdown().ok());
    const std::uint64_t final_epoch = lc.getEpoch();
    for (LifecycleTransition t: { LifecycleTransition::None,
                                  LifecycleTransition::Initialize,
                                  LifecycleTransition::Start,
                                  LifecycleTransition::Stop,
                                  LifecycleTransition::Recover,
                                  LifecycleTransition::Fault,
                                  LifecycleTransition::Shutdown })
    {
        const TransitionResult res = lc.transition(t);
        EXPECT_EQ(res.status, TransitionStatus::InvalidTransition);
        EXPECT_EQ(res.from, LifecycleState::Finished);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_FALSE(res.initialized);
        EXPECT_EQ(res.epoch, final_epoch);
    }
    EXPECT_EQ(lc.getEpoch(), final_epoch);
    EXPECT_EQ(lc.getTransitionCount(), 4ULL);
    EXPECT_EQ(observer_calls, 4);
}

TEST(LifecycleTest, StartAndRecoverRejectionSemantics)
{
    bool allow_start = false;
    bool allow_recover = false;

    Lifecycle lc(
        "reject_node",
        Lifecycle::Callbacks {
            .on_start = [&]() { return allow_start; },
            .on_recover = [&]() { return allow_recover; },
        }
    );

    ASSERT_TRUE(lc.initialize().ok());

    /* on_start returning false cleanly stays Ready without incrementing error_count */
    const TransitionResult start_rej = lc.start();
    EXPECT_FALSE(start_rej.ok());
    EXPECT_EQ(start_rej.status, TransitionStatus::Rejected);
    EXPECT_EQ(start_rej.from, LifecycleState::Ready);
    EXPECT_EQ(start_rej.to, LifecycleState::Ready);
    EXPECT_TRUE(start_rej.initialized);
    EXPECT_EQ(lc.getState(), LifecycleState::Ready);
    EXPECT_EQ(lc.getErrorCount(), 0ULL);

    /* Retrying start succeeds once predicate permits */
    allow_start = true;
    ASSERT_TRUE(lc.start().ok());
    EXPECT_TRUE(lc.isRunning());

    /* Enter Faulted and reject recovery cleanly */
    EXPECT_EQ(lc.fault().status, TransitionStatus::Faulted);
    EXPECT_EQ(lc.getErrorCount(), 1ULL);

    const TransitionResult rec_rej = lc.recover();
    EXPECT_FALSE(rec_rej.ok());
    EXPECT_EQ(rec_rej.status, TransitionStatus::Rejected);
    EXPECT_EQ(rec_rej.from, LifecycleState::Faulted);
    EXPECT_EQ(rec_rej.to, LifecycleState::Faulted);
    EXPECT_TRUE(rec_rej.initialized);
    EXPECT_EQ(lc.getState(), LifecycleState::Faulted);
    EXPECT_EQ(lc.getErrorCount(), 1ULL);

    /* Unset on_recover also defaults to false (Rejected) */
    Lifecycle default_fault("default_recover");
    ASSERT_TRUE(default_fault.initialize().ok());
    EXPECT_EQ(default_fault.fault().status, TransitionStatus::Faulted);
    const TransitionResult default_rec = default_fault.recover();
    EXPECT_EQ(default_rec.status, TransitionStatus::Rejected);
    EXPECT_EQ(default_rec.to, LifecycleState::Faulted);
    EXPECT_EQ(default_fault.getErrorCount(), 1ULL);
}

TEST(LifecycleTest, InitFailureAndRecoveryDestinations)
{
    /* 1. Pre-init fault recovers back to Constructed so initialize() can be retried */
    {
        bool fail_init = true;
        LifecycleState observed_err_prev = LifecycleState::Finished;
        Lifecycle lc(
            "init_retry",
            Lifecycle::Callbacks {
                .on_init = [&]() { return !fail_init; },
                .on_error = [&](LifecycleState prev) { observed_err_prev = prev; },
                .on_recover = []() { return true; },
            }
        );

        const TransitionResult r_fail = lc.initialize();
        EXPECT_FALSE(r_fail.ok());
        EXPECT_EQ(r_fail.status, TransitionStatus::Faulted);
        EXPECT_EQ(r_fail.from, LifecycleState::Constructed);
        EXPECT_EQ(r_fail.to, LifecycleState::Faulted);
        EXPECT_FALSE(r_fail.initialized);
        EXPECT_EQ(r_fail.epoch, 3ULL);
        EXPECT_EQ(observed_err_prev, LifecycleState::Constructed);
        EXPECT_FALSE(lc.isInitialized());
        EXPECT_EQ(lc.getErrorCount(), 1ULL);

        const TransitionResult r_rec = lc.recover();
        EXPECT_TRUE(r_rec.ok());
        EXPECT_EQ(r_rec.from, LifecycleState::Faulted);
        EXPECT_EQ(r_rec.to, LifecycleState::Constructed);
        EXPECT_FALSE(r_rec.initialized);
        EXPECT_EQ(lc.getState(), LifecycleState::Constructed);
        EXPECT_FALSE(lc.isInitialized());

        fail_init = false;
        const TransitionResult r_ok = lc.initialize();
        EXPECT_TRUE(r_ok.ok());
        EXPECT_EQ(r_ok.to, LifecycleState::Ready);
        EXPECT_TRUE(lc.isInitialized());
    }

    /* 2. Post-init fault recovers directly to Ready without re-running on_init */
    {
        int init_calls = 0;
        Lifecycle lc(
            "post_init_recover",
            Lifecycle::Callbacks {
                .on_init =
                    [&]() {
                        ++init_calls;
                        return true;
                    },
                .on_recover = []() { return true; },
            }
        );

        ASSERT_TRUE(lc.initialize().ok());
        ASSERT_TRUE(lc.start().ok());
        EXPECT_EQ(lc.fault().status, TransitionStatus::Faulted);
        EXPECT_TRUE(lc.isInitialized());

        const TransitionResult r_rec = lc.recover();
        EXPECT_TRUE(r_rec.ok());
        EXPECT_EQ(r_rec.from, LifecycleState::Faulted);
        EXPECT_EQ(r_rec.to, LifecycleState::Ready);
        EXPECT_TRUE(r_rec.initialized);
        EXPECT_EQ(init_calls, 1);

        ASSERT_TRUE(lc.start().ok());
        EXPECT_TRUE(lc.isRunning());
    }
}

TEST(LifecycleTest, CallbackExceptionsAndTeardownExceptions)
{
    /* 1. on_init throws -> Faulted(initialized == false) and on_error(Constructed) runs */
    {
        LifecycleState err_prev = LifecycleState::Finished;
        Lifecycle lc(
            "init_throw",
            Lifecycle::Callbacks {
                .on_init = []() -> bool { throw std::runtime_error("sensor open failed"); },
                .on_error = [&](LifecycleState prev) { err_prev = prev; },
            }
        );

        const TransitionResult res = lc.initialize();
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.from, LifecycleState::Constructed);
        EXPECT_EQ(res.to, LifecycleState::Faulted);
        EXPECT_FALSE(res.initialized);
        EXPECT_EQ(err_prev, LifecycleState::Constructed);
        ASSERT_NE(res.exception, nullptr);
        EXPECT_EQ(res.error_exception, nullptr);
        EXPECT_THROW(res.rethrowIfException(), std::runtime_error);
        EXPECT_EQ(lc.getErrorCount(), 1ULL);
    }

    /* 2. on_start throws and on_error also throws -> both captured, rethrow prioritizes primary */
    {
        LifecycleState err_prev = LifecycleState::Finished;
        Lifecycle lc(
            "double_throw",
            Lifecycle::Callbacks {
                .on_start = []() -> bool { throw std::runtime_error("primary start fault"); },
                .on_error =
                    [&](LifecycleState prev) {
                        err_prev = prev;
                        throw std::logic_error("secondary error hook fault");
                    },
            }
        );

        ASSERT_TRUE(lc.initialize().ok());
        const TransitionResult res = lc.start();
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.from, LifecycleState::Ready);
        EXPECT_EQ(res.to, LifecycleState::Faulted);
        EXPECT_TRUE(res.initialized);
        EXPECT_EQ(err_prev, LifecycleState::Ready);
        ASSERT_NE(res.exception, nullptr);
        ASSERT_NE(res.error_exception, nullptr);
        EXPECT_THROW(res.rethrowIfException(), std::runtime_error);
        EXPECT_THROW(std::rethrow_exception(res.error_exception), std::logic_error);
        EXPECT_EQ(lc.getErrorCount(), 1ULL);
    }

    /* 3. on_stop throws -> Faulted(initialized == true) and on_error(Running) runs */
    {
        LifecycleState err_prev = LifecycleState::Finished;
        Lifecycle lc(
            "stop_throw",
            Lifecycle::Callbacks {
                .on_stop = []() { throw std::runtime_error("brake disable failed"); },
                .on_error = [&](LifecycleState prev) { err_prev = prev; },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        ASSERT_TRUE(lc.start().ok());
        const TransitionResult res = lc.stop();
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.from, LifecycleState::Running);
        EXPECT_EQ(res.to, LifecycleState::Faulted);
        EXPECT_TRUE(res.initialized);
        EXPECT_EQ(err_prev, LifecycleState::Running);
        EXPECT_THROW(res.rethrowIfException(), std::runtime_error);
    }

    /* 4. on_recover throws -> stays Faulted, increments error_count, does not re-enter on_error */
    {
        int error_calls = 0;
        Lifecycle lc(
            "recover_throw",
            Lifecycle::Callbacks {
                .on_error = [&](LifecycleState) { ++error_calls; },
                .on_recover = []() -> bool { throw std::domain_error("bus reset failed"); },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        EXPECT_EQ(lc.fault().status, TransitionStatus::Faulted);
        EXPECT_EQ(error_calls, 1);

        const TransitionResult res = lc.recover();
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.to, LifecycleState::Faulted);
        EXPECT_EQ(error_calls, 1);
        EXPECT_EQ(lc.getErrorCount(), 2ULL);
        EXPECT_THROW(res.rethrowIfException(), std::domain_error);
    }

    /* 5. fault() with throwing on_error rethrows error_exception */
    {
        Lifecycle lc(
            "fault_hook_throw",
            Lifecycle::Callbacks {
                .on_error = [](LifecycleState) { throw std::domain_error("safe state failed"); },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        const TransitionResult res = lc.fault();
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.to, LifecycleState::Faulted);
        EXPECT_EQ(res.exception, nullptr);
        ASSERT_NE(res.error_exception, nullptr);
        EXPECT_THROW(res.rethrowIfException(), std::domain_error);
    }

    /* 6. Running -> Shutdown where both on_stop and on_shutdown throw still runs both and reaches Finished */
    {
        bool shutdown_ran = false;
        Lifecycle lc(
            "shutdown_double_throw",
            Lifecycle::Callbacks {
                .on_stop = []() { throw std::runtime_error("stop failed during shutdown"); },
                .on_shutdown =
                    [&]() {
                        shutdown_ran = true;
                        throw std::logic_error("shutdown resource close failed");
                    },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        ASSERT_TRUE(lc.start().ok());
        const TransitionResult res = lc.shutdown();
        EXPECT_TRUE(shutdown_ran);
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.from, LifecycleState::Running);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_FALSE(res.initialized);
        EXPECT_TRUE(lc.isFinished());
        EXPECT_FALSE(lc.isInitialized());
        EXPECT_EQ(lc.getErrorCount(), 1ULL);
        ASSERT_NE(res.exception, nullptr);
        ASSERT_NE(res.error_exception, nullptr);
        EXPECT_THROW(res.rethrowIfException(), std::runtime_error);
        EXPECT_THROW(std::rethrow_exception(res.error_exception), std::logic_error);
    }

    /* 7. Ready -> Shutdown where on_shutdown throws still settles to Finished */
    {
        Lifecycle lc(
            "ready_shutdown_throw",
            Lifecycle::Callbacks {
                .on_shutdown = []() { throw std::runtime_error("cleanup failed"); },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        const TransitionResult res = lc.shutdown();
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.to, LifecycleState::Finished);
        EXPECT_TRUE(lc.isFinished());
        EXPECT_FALSE(lc.isInitialized());
        EXPECT_THROW(res.rethrowIfException(), std::runtime_error);
    }
}

TEST(LifecycleTest, FaultFromEachNonFaultedNonFinishedState)
{
    for (LifecycleState start:
         { LifecycleState::Constructed, LifecycleState::Ready, LifecycleState::Running })
    {
        LifecycleState observed_origin = LifecycleState::Finished;
        Lifecycle lc(
            "fault_node",
            Lifecycle::Callbacks {
                .on_error = [&](LifecycleState prev) { observed_origin = prev; },
            }
        );

        const bool expected_init = (start != LifecycleState::Constructed);
        if (start == LifecycleState::Ready || start == LifecycleState::Running)
        {
            ASSERT_TRUE(lc.initialize().ok());
        }
        if (start == LifecycleState::Running)
        {
            ASSERT_TRUE(lc.start().ok());
        }

        const std::uint64_t before_epoch = lc.getEpoch();
        const TransitionResult res = lc.fault();
        EXPECT_EQ(res.status, TransitionStatus::Faulted);
        EXPECT_EQ(res.from, start);
        EXPECT_EQ(res.to, LifecycleState::Faulted);
        EXPECT_EQ(res.transition, LifecycleTransition::Fault);
        EXPECT_EQ(res.initialized, expected_init);
        EXPECT_EQ(res.epoch, before_epoch + 2ULL);
        EXPECT_EQ(observed_origin, start);
        EXPECT_TRUE(lc.isFaulted());
        EXPECT_EQ(lc.isInitialized(), expected_init);
        EXPECT_EQ(lc.getErrorCount(), 1ULL);
    }
}

TEST(LifecycleTest, ObserverOrderingAndExceptionSafety)
{
    std::vector<TransitionResult> observed;
    Lifecycle* self = nullptr;

    Lifecycle lc("observed");
    self = &lc;
    lc.setTransitionObserver([&](const TransitionResult& res) {
        /* Observer runs after target state, trans_state == None, and epoch are settled */
        const LifecycleSnapshot snap = self->getSnapshot();
        EXPECT_EQ(snap.state, res.to);
        EXPECT_EQ(snap.trans_state, LifecycleTransition::None);
        EXPECT_EQ(snap.initialized, res.initialized);
        EXPECT_EQ(snap.epoch, res.epoch);
        observed.push_back(res);
    });

    ASSERT_TRUE(lc.initialize().ok());
    ASSERT_TRUE(lc.start().ok());
    ASSERT_EQ(observed.size(), 2U);
    EXPECT_EQ(observed[0].to, LifecycleState::Ready);
    EXPECT_EQ(observed[1].to, LifecycleState::Running);

    /* Observer throwing leaves state machine settled and unlocks mutex cleanly */
    lc.setTransitionObserver([](const TransitionResult&) {
        throw std::runtime_error("observer failure");
    });
    EXPECT_THROW((void)lc.stop(), std::runtime_error);
    EXPECT_EQ(lc.getState(), LifecycleState::Ready);
    EXPECT_EQ(lc.getTransState(), LifecycleTransition::None);
    EXPECT_EQ(lc.getTransitionCount(), 3ULL);

    /* Subsequent transition succeeds with cleared observer */
    lc.setTransitionObserver({});
    ASSERT_TRUE(lc.shutdown().ok());
    EXPECT_TRUE(lc.isFinished());
}

TEST(LifecycleTest, ReentrancyBlockedOnSelfAndAllowedAcrossDistinctInstances)
{
    Lifecycle peer("peer");
    Lifecycle primary("primary");

    TransitionStatus self_transition_status = TransitionStatus::Succeeded;
    TransitionStatus self_try_status = TransitionStatus::Succeeded;
    bool set_callbacks_threw = false;
    bool set_observer_threw = false;
    TransitionStatus peer_status = TransitionStatus::InvalidTransition;

    primary.setCallbacks(
        Lifecycle::Callbacks {
            .on_init =
                [&]() {
                    const TransitionResult r1 = primary.start();
                    self_transition_status = r1.status;
                    EXPECT_EQ(r1.from, LifecycleState::Constructed);
                    EXPECT_EQ(r1.to, LifecycleState::Constructed);
                    EXPECT_EQ(primary.getTransState(), LifecycleTransition::Initialize);

                    const TransitionResult r2 =
                        primary.tryTransition(LifecycleTransition::Shutdown);
                    self_try_status = r2.status;

                    try
                    {
                        primary.setCallbacks(Lifecycle::Callbacks {});
                    } catch (const std::logic_error&)
                    {
                        set_callbacks_threw = true;
                    }

                    try
                    {
                        primary.setTransitionObserver({});
                    } catch (const std::logic_error&)
                    {
                        set_observer_threw = true;
                    }

                    /* Transitioning a distinct Lifecycle instance is permitted */
                    const TransitionResult peer_res = peer.initialize();
                    peer_status = peer_res.status;
                    return true;
                },
            .on_transition =
                [&](const TransitionResult&) {
                    /* Re-entry from observer is also blocked without deadlock */
                    const TransitionResult obs_reentry = primary.start();
                    EXPECT_EQ(obs_reentry.status, TransitionStatus::ReentrantCall);
                    EXPECT_THROW(primary.setTransitionObserver({}), std::logic_error);
                },
        }
    );

    const TransitionResult res = primary.initialize();
    EXPECT_TRUE(res.ok());
    EXPECT_EQ(self_transition_status, TransitionStatus::ReentrantCall);
    EXPECT_EQ(self_try_status, TransitionStatus::ReentrantCall);
    EXPECT_TRUE(set_callbacks_threw);
    EXPECT_TRUE(set_observer_threw);
    EXPECT_EQ(peer_status, TransitionStatus::Succeeded);
    EXPECT_EQ(peer.getState(), LifecycleState::Ready);
    EXPECT_EQ(primary.getState(), LifecycleState::Ready);
}

TEST(LifecycleTest, TryTransitionReturnsBusyWhileAnotherThreadExecutesCallback)
{
    std::atomic<bool> in_callback { false };
    std::atomic<bool> release_callback { false };

    Lifecycle lc(
        "slow_node",
        Lifecycle::Callbacks {
            .on_init =
                [&]() {
                    in_callback.store(true, std::memory_order_release);
                    while (!release_callback.load(std::memory_order_acquire))
                    {
                        std::this_thread::yield();
                    }
                    return true;
                },
        }
    );

    TransitionResult worker_res {};
    std::thread worker([&]() { worker_res = lc.initialize(); });

    while (!in_callback.load(std::memory_order_acquire))
    {
        std::this_thread::yield();
    }

    const LifecycleSnapshot mid = lc.getSnapshot();
    EXPECT_EQ(mid.state, LifecycleState::Constructed);
    EXPECT_EQ(mid.trans_state, LifecycleTransition::Initialize);
    EXPECT_FALSE(mid.initialized);
    EXPECT_TRUE(lc.isTransitioning());
    EXPECT_FALSE(lc.isRunning());

    const TransitionResult busy_res = lc.tryTransition(LifecycleTransition::Shutdown);
    EXPECT_FALSE(busy_res.ok());
    EXPECT_EQ(busy_res.status, TransitionStatus::Busy);
    EXPECT_EQ(busy_res.from, LifecycleState::Constructed);
    EXPECT_EQ(busy_res.to, LifecycleState::Constructed);
    EXPECT_EQ(busy_res.transition, LifecycleTransition::Shutdown);
    EXPECT_FALSE(busy_res.initialized);
    EXPECT_EQ(busy_res.epoch, mid.epoch);

    release_callback.store(true, std::memory_order_release);
    worker.join();

    EXPECT_TRUE(worker_res.ok());
    EXPECT_EQ(lc.getState(), LifecycleState::Ready);
    EXPECT_EQ(lc.getTransState(), LifecycleTransition::None);

    /* tryTransition succeeds once the lock is free */
    const TransitionResult start_res = lc.tryTransition(LifecycleTransition::Start);
    EXPECT_TRUE(start_res.ok());
    EXPECT_TRUE(lc.isRunning());
}

TEST(LifecycleTest, ConcurrentTransitionsAndTearFreeAtomicSnapshots)
{
    constexpr std::uint64_t kCycles = 200ULL;
    std::atomic<std::uint64_t> published_payload { 0ULL };
    std::atomic<bool> stop_readers { false };
    std::atomic<bool> reader_violation { false };

    Lifecycle lc(
        "concurrent_node",
        Lifecycle::Callbacks {
            .on_start =
                [&]() {
                    published_payload.fetch_add(1ULL, std::memory_order_relaxed);
                    return true;
                },
            .on_recover = []() { return true; },
        }
    );
    ASSERT_TRUE(lc.initialize().ok());

    std::vector<std::thread> readers;
    readers.reserve(2U);
    for (int r = 0; r < 2; ++r)
    {
        readers.emplace_back([&]() {
            std::uint64_t last_epoch = 0ULL;
            std::uint64_t last_tcount = 0ULL;
            while (!stop_readers.load(std::memory_order_acquire))
            {
                const LifecycleSnapshot snap = lc.getSnapshot();
                const std::uint64_t tc = lc.getTransitionCount();

                if (snap.epoch < last_epoch || tc < last_tcount)
                {
                    reader_violation.store(true, std::memory_order_release);
                }
                if (!snap.initialized)
                {
                    reader_violation.store(true, std::memory_order_release);
                }
                if (snap.isRunning() && published_payload.load(std::memory_order_relaxed) == 0ULL)
                {
                    reader_violation.store(true, std::memory_order_release);
                }
                if (snap.trans_state != LifecycleTransition::None)
                {
                    const bool valid_trans = isValidTransition(snap.state, snap.trans_state)
                        || (snap.state == LifecycleState::Faulted
                            && snap.trans_state == LifecycleTransition::Fault);
                    if (!valid_trans)
                    {
                        reader_violation.store(true, std::memory_order_release);
                    }
                }
                last_epoch = snap.epoch;
                last_tcount = tc;
            }
        });
    }

    for (std::uint64_t i = 0ULL; i < kCycles; ++i)
    {
        ASSERT_TRUE(lc.start().ok());
        if ((i % 25ULL) == 0ULL)
        {
            EXPECT_EQ(lc.fault().status, TransitionStatus::Faulted);
            ASSERT_TRUE(lc.recover().ok());
        }
        else
        {
            ASSERT_TRUE(lc.stop().ok());
        }
    }

    stop_readers.store(true, std::memory_order_release);
    for (std::thread& t: readers)
    {
        t.join();
    }

    const std::uint64_t fault_cycles = (kCycles + 24ULL) / 25ULL;
    const std::uint64_t stop_cycles = kCycles - fault_cycles;
    EXPECT_FALSE(reader_violation.load(std::memory_order_acquire));
    EXPECT_EQ(lc.getState(), LifecycleState::Ready);
    EXPECT_EQ(lc.getTransState(), LifecycleTransition::None);
    EXPECT_EQ(lc.getTransitionCount(), 1ULL + kCycles + 2ULL * fault_cycles + stop_cycles);
    EXPECT_EQ(lc.getErrorCount(), fault_cycles);
    EXPECT_EQ(published_payload.load(std::memory_order_acquire), kCycles);
}

TEST(LifecycleTest, DestructorNeverInvokesCallbacks)
{
    int callback_invocations = 0;
    {
        Lifecycle lc(
            "silent_dtor",
            Lifecycle::Callbacks {
                .on_init =
                    [&]() {
                        ++callback_invocations;
                        return true;
                    },
                .on_start =
                    [&]() {
                        ++callback_invocations;
                        return true;
                    },
                .on_stop = [&]() { ++callback_invocations; },
                .on_shutdown = [&]() { ++callback_invocations; },
                .on_error = [&](LifecycleState) { ++callback_invocations; },
                .on_recover =
                    [&]() {
                        ++callback_invocations;
                        return true;
                    },
            }
        );
        ASSERT_TRUE(lc.initialize().ok());
        ASSERT_TRUE(lc.start().ok());
        EXPECT_EQ(callback_invocations, 2);
    }
    EXPECT_EQ(callback_invocations, 2);
}

} // namespace
