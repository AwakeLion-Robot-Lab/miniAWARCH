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
#include <cstdint>
#include <cstring>
#include <new>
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

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "utils.hpp"

namespace {

using miniawarch::comm::Blackboard;
using miniawarch::comm::BlackboardOption;
using miniawarch::osal::Duration;
using miniawarch::osal::MonotonicTimePoint;
using miniawarch::osal::SHM;
using miniawarch::osal::SHMOpenMode;
using miniawarch::osal::SHMType;
using miniawarch::test::uniqueTestName;

struct PidParams {
    double kp;
    double ki;
    double kd;
    std::uint32_t enabled;
    std::uint32_t pad;

    bool operator==(const PidParams&) const = default;
};

struct NoDefaultPod {
    std::int32_t id;
    float gain;

    NoDefaultPod() = delete;

    constexpr NoDefaultPod(std::int32_t in_id, float in_gain) noexcept: id(in_id), gain(in_gain) {}

    bool operator==(const NoDefaultPod&) const = default;
};

struct alignas(64) Aligned64Pod {
    std::uint64_t a;
    std::uint64_t b;
    std::uint64_t pad[6];

    bool operator==(const Aligned64Pod&) const = default;
};

struct alignas(128) OverAlignedPod {
    std::uint64_t v;
};

struct NonStandardBase {
    int a;
};

struct NonStandardLayoutPod: NonStandardBase {
    int b;
};

struct StampedPayload {
    std::uint64_t seq;
    std::uint64_t x;
    std::uint64_t y;
    std::uint64_t checksum;
};

template<typename T>
constexpr bool kCanSet = requires(Blackboard& bb, const T& val) { bb.set("k", val); };

template<typename T>
constexpr bool kCanSetAlias = requires(Blackboard& bb, const T& val) {
    bb.set("k", "lk", val);
    bb.set("k", "lk", val, Duration::max());
};

template<typename T>
constexpr bool kCanGet = requires(const Blackboard& bb) { bb.get<T>("k"); };

static_assert(!std::is_default_constructible_v<Blackboard>);
static_assert(std::is_nothrow_copy_constructible_v<Blackboard>);
static_assert(std::is_nothrow_copy_assignable_v<Blackboard>);
static_assert(std::is_nothrow_move_constructible_v<Blackboard>);
static_assert(std::is_nothrow_move_assignable_v<Blackboard>);

static_assert(kCanSet<int> && kCanSetAlias<int> && kCanGet<int>);
static_assert(kCanSet<Duration> && kCanSetAlias<Duration> && kCanGet<Duration>);
static_assert(kCanSet<PidParams> && kCanSetAlias<PidParams> && kCanGet<PidParams>);
static_assert(kCanSet<NoDefaultPod> && kCanSetAlias<NoDefaultPod> && kCanGet<NoDefaultPod>);
static_assert(kCanSet<Aligned64Pod> && kCanSetAlias<Aligned64Pod> && kCanGet<Aligned64Pod>);
static_assert(!kCanSet<std::string> && !kCanSetAlias<std::string> && !kCanGet<std::string>);
static_assert(!kCanSet<std::vector<int>> && !kCanGet<std::vector<int>>);
static_assert(!kCanSet<OverAlignedPod> && !kCanGet<OverAlignedPod>);
static_assert(!kCanSet<NonStandardLayoutPod> && !kCanGet<NonStandardLayoutPod>);

TEST(BlackboardTest, BasicSetGetOverwriteAndTypeSafety)
{
    const std::string name = "bb/" + uniqueTestName("basic");
    Blackboard bb = Blackboard::create(name);

    EXPECT_TRUE(bb.isOwner());
    EXPECT_FALSE(bb.hasParent());
    EXPECT_TRUE(bb.isSessionOk());
    EXPECT_EQ(bb.getName(), name);
    EXPECT_EQ(bb.getEntryCount(), 0U);
    EXPECT_EQ(bb.getMaxEntries(), 256U);

    EXPECT_FALSE(bb.has("missing"));
    EXPECT_FALSE(bb.has(""));
    EXPECT_EQ(bb.get<std::int32_t>("missing"), std::nullopt);
    EXPECT_EQ(bb.get<std::int32_t>(""), std::nullopt);

    bb.set("count", std::int32_t { 42 });
    EXPECT_TRUE(bb.has("count"));
    EXPECT_EQ(bb.getEntryCount(), 1U);
    ASSERT_EQ(bb.get<std::int32_t>("count"), 42);

    bb.set("count", std::int32_t { 99 });
    EXPECT_EQ(bb.getEntryCount(), 1U);
    ASSERT_EQ(bb.get<std::int32_t>("count"), 99);

    const PidParams pid { 1.5, 0.25, 0.05, 1U, 0U };
    bb.set("control/pid", pid);
    EXPECT_EQ(bb.getEntryCount(), 2U);
    ASSERT_EQ(bb.get<PidParams>("control/pid"), pid);

    const NoDefaultPod ndp(7, 3.5f);
    bb.set("no_default", ndp);
    ASSERT_EQ(bb.get<NoDefaultPod>("no_default"), ndp);

    const Aligned64Pod a64 { 11ULL, 22ULL, { 1ULL, 2ULL, 3ULL, 4ULL, 5ULL, 6ULL } };
    bb.set("aligned64", a64);
    ASSERT_EQ(bb.get<Aligned64Pod>("aligned64"), a64);

    EXPECT_THROW(bb.set("count", std::uint64_t { 123ULL }), std::runtime_error);
    EXPECT_EQ(bb.get<std::uint64_t>("count"), std::nullopt);
    ASSERT_EQ(bb.get<std::int32_t>("count"), 99);
}

TEST(BlackboardTest, CopyMoveAndMovedFromSafety)
{
    const std::string name = "bb/" + uniqueTestName("copy_move");
    auto holder = std::make_optional(Blackboard::create(name));
    holder->set("value", std::uint32_t { 1234U });

    Blackboard copy = *holder;
    EXPECT_TRUE(copy.isOwner());
    EXPECT_TRUE(copy.isSessionOk());

    holder.reset();
    EXPECT_TRUE(copy.isOwner());
    EXPECT_TRUE(copy.isSessionOk());
    ASSERT_EQ(copy.get<std::uint32_t>("value"), 1234U);

    Blackboard moved_to = std::move(copy);
    EXPECT_TRUE(moved_to.isOwner());
    EXPECT_TRUE(moved_to.isSessionOk());
    ASSERT_EQ(moved_to.get<std::uint32_t>("value"), 1234U);

    EXPECT_FALSE(copy.hasParent());
    EXPECT_FALSE(copy.isOwner());
    EXPECT_FALSE(copy.isSessionOk());
    EXPECT_TRUE(copy.getName().empty());
    EXPECT_EQ(copy.getEntryCount(), 0U);
    EXPECT_EQ(copy.getMaxEntries(), 0U);
    EXPECT_FALSE(copy.has("value"));
    EXPECT_TRUE(copy.isExpired("value"));
    EXPECT_EQ(copy.get<std::uint32_t>("value"), std::nullopt);
    EXPECT_THROW(copy.set("value", std::uint32_t { 5U }), std::logic_error);
    EXPECT_THROW(copy.set("value", "v", std::uint32_t { 5U }), std::logic_error);
}

TEST(BlackboardTest, ValidationOpenModesAndBudgetLimits)
{
    EXPECT_THROW((void)Blackboard::create(""), std::invalid_argument);
    EXPECT_THROW((void)Blackboard::create("/leading"), std::invalid_argument);
    EXPECT_THROW((void)Blackboard::create("trailing/"), std::invalid_argument);
    EXPECT_THROW((void)Blackboard::create("a/../b"), std::invalid_argument);

    const std::string bad_opt_name = "bb/" + uniqueTestName("bad_opt");
    EXPECT_THROW(
        (void)Blackboard::create(bad_opt_name, BlackboardOption { .max_entries = 1U }),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)Blackboard::create(bad_opt_name, BlackboardOption { .key_pool_bytes = 0U }),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)Blackboard::create(bad_opt_name, BlackboardOption { .data_pool_bytes = 0U }),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)Blackboard::create(
            bad_opt_name,
            BlackboardOption { .open_mode = static_cast<SHMOpenMode>(99) }
        ),
        std::invalid_argument
    );

    const std::string missing = "bb/" + uniqueTestName("missing");
    EXPECT_THROW(
        (void)Blackboard::create(
            missing,
            BlackboardOption { .open_mode = SHMOpenMode::OpenExisting }
        ),
        std::system_error
    );

    const std::string active = "bb/" + uniqueTestName("active");
    Blackboard owner = Blackboard::create(active);
    owner.set("k", std::int32_t { 7 });
    EXPECT_THROW(owner.set("", std::int32_t { 1 }), std::invalid_argument);

    try
    {
        (void)Blackboard::create(
            active,
            BlackboardOption { .open_mode = SHMOpenMode::CreateExclusive }
        );
        FAIL() << "expected EEXIST for CreateExclusive on active blackboard";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EEXIST);
    }

    Blackboard joiner = Blackboard::create(active);
    EXPECT_FALSE(joiner.isOwner());
    EXPECT_TRUE(joiner.isSessionOk());
    ASSERT_EQ(joiner.get<std::int32_t>("k"), 7);
    joiner.set("k", std::int32_t { 11 });
    ASSERT_EQ(owner.get<std::int32_t>("k"), 11);

    {
        Blackboard small = Blackboard::create(
            "bb/" + uniqueTestName("max_entries"),
            BlackboardOption { .max_entries = 2U }
        );
        small.set("k1", 1);
        small.set("k2", 2);
        EXPECT_EQ(small.getEntryCount(), 2U);
        EXPECT_THROW(small.set("k3", 3), std::length_error);
        EXPECT_EQ(small.getEntryCount(), 2U);
    }

    {
        Blackboard small_key = Blackboard::create(
            "bb/" + uniqueTestName("key_pool"),
            BlackboardOption { .max_entries = 8U, .key_pool_bytes = 64U }
        );
        small_key.set(std::string(40U, 'a'), 1);
        EXPECT_THROW(small_key.set(std::string(30U, 'b'), 2), std::length_error);
        EXPECT_EQ(small_key.getEntryCount(), 1U);
    }

    /* each value slot consumes alignUp(sizeof(T), 64), so 64 B holds exactly one value */
    {
        Blackboard small_data = Blackboard::create(
            "bb/" + uniqueTestName("data_pool"),
            BlackboardOption { .max_entries = 8U, .data_pool_bytes = 64U }
        );
        small_data.set("v1", 1);
        EXPECT_THROW(small_data.set("v2", 2), std::length_error);
        EXPECT_EQ(small_data.getEntryCount(), 1U);
    }
}

TEST(BlackboardTest, ExpirationAndMonotonicClock)
{
    const std::string name = "bb/" + uniqueTestName("ttl");
    Blackboard bb = Blackboard::create(name);

    EXPECT_TRUE(bb.isExpired("missing"));

    bb.set("forever", std::int32_t { 10 }, Duration::max());
    const MonotonicTimePoint far_future = MonotonicTimePoint::now() + Duration::fromSeconds(3600);
    EXPECT_FALSE(bb.isExpired("forever", far_future));
    ASSERT_EQ(bb.get<std::int32_t>("forever", far_future), 10);

    bb.set("zero_ttl", std::int32_t { 20 }, Duration::zero());
    EXPECT_TRUE(bb.has("zero_ttl"));
    EXPECT_TRUE(bb.isExpired("zero_ttl"));
    EXPECT_EQ(bb.get<std::int32_t>("zero_ttl"), std::nullopt);

    bb.set("neg_ttl", std::int32_t { 30 }, -Duration::fromMilliseconds(5));
    EXPECT_TRUE(bb.has("neg_ttl"));
    EXPECT_TRUE(bb.isExpired("neg_ttl"));
    EXPECT_EQ(bb.get<std::int32_t>("neg_ttl"), std::nullopt);

    const MonotonicTimePoint before_write = MonotonicTimePoint::now();
    bb.set("timed", std::int32_t { 55 }, Duration::fromMilliseconds(200));
    const MonotonicTimePoint after_write = MonotonicTimePoint::now();

    EXPECT_FALSE(bb.isExpired("timed", before_write));
    ASSERT_EQ(bb.get<std::int32_t>("timed", before_write), 55);

    const MonotonicTimePoint within_ttl = before_write + Duration::fromMilliseconds(50);
    EXPECT_FALSE(bb.isExpired("timed", within_ttl));
    ASSERT_EQ(bb.get<std::int32_t>("timed", within_ttl), 55);

    const MonotonicTimePoint past_ttl = after_write + Duration::fromMilliseconds(250);
    EXPECT_TRUE(bb.isExpired("timed", past_ttl));
    EXPECT_EQ(bb.get<std::int32_t>("timed", past_ttl), std::nullopt);

    bb.set("timed", std::int32_t { 88 }, Duration::max());
    EXPECT_FALSE(bb.isExpired("timed", past_ttl));
    ASSERT_EQ(bb.get<std::int32_t>("timed", past_ttl), 88);
}

TEST(BlackboardTest, HierarchyShadowingAndLocalKeyAliases)
{
    const std::string root_name = "bb/" + uniqueTestName("root");
    const std::string child_name = "bb/" + uniqueTestName("child");
    const std::string grandchild_name = "bb/" + uniqueTestName("grandchild");
    const std::string other_root_name = "bb/" + uniqueTestName("other_root");

    Blackboard root = Blackboard::create(root_name);
    Blackboard other_root = Blackboard::create(other_root_name);

    EXPECT_THROW((void)Blackboard::create(child_name, ""), std::invalid_argument);
    EXPECT_THROW((void)Blackboard::create(root_name, root_name), std::invalid_argument);
    EXPECT_THROW((void)Blackboard::create(child_name, "/invalid"), std::invalid_argument);
    EXPECT_THROW(
        (void)Blackboard::create(child_name, "bb/" + uniqueTestName("absent_parent")),
        std::system_error
    );
    {
        const std::string long_parent = "bb/" + std::string(64U, 'p') + "_" + uniqueTestName("lp");
        Blackboard lp = Blackboard::create(long_parent);
        const std::string tiny_child = "bb/" + uniqueTestName("tiny_child");
        EXPECT_THROW(
            (void)Blackboard::create(
                tiny_child,
                long_parent,
                BlackboardOption { .key_pool_bytes = 64U }
            ),
            std::length_error
        );
    }

    Blackboard child = Blackboard::create(child_name, root_name);
    Blackboard grandchild = Blackboard::create(grandchild_name, child_name);

    EXPECT_FALSE(root.hasParent());
    EXPECT_TRUE(child.hasParent());
    EXPECT_TRUE(grandchild.hasParent());
    EXPECT_TRUE(child.isSessionOk());
    EXPECT_TRUE(grandchild.isSessionOk());

    root.set("mode", std::uint8_t { 1U });
    EXPECT_TRUE(child.has("mode"));
    EXPECT_TRUE(grandchild.has("mode"));
    ASSERT_EQ(child.get<std::uint8_t>("mode"), 1U);
    ASSERT_EQ(grandchild.get<std::uint8_t>("mode"), 1U);

    child.set("mode", std::uint8_t { 2U });
    ASSERT_EQ(root.get<std::uint8_t>("mode"), 1U);
    ASSERT_EQ(child.get<std::uint8_t>("mode"), 2U);
    ASSERT_EQ(grandchild.get<std::uint8_t>("mode"), 2U);

    child.set("local_only", "", std::int32_t { 77 });
    EXPECT_FALSE(root.has("local_only"));
    ASSERT_EQ(child.get<std::int32_t>("local_only"), 77);

    EXPECT_THROW(root.set("k", "lk", std::int32_t { 1 }), std::invalid_argument);

    const PidParams p1 { 1.0, 0.1, 0.01, 1U, 0U };
    const PidParams p2 { 2.0, 0.2, 0.02, 1U, 0U };
    const PidParams p3 { 3.0, 0.3, 0.03, 0U, 0U };
    const PidParams p4 { 4.0, 0.4, 0.04, 1U, 0U };

    child.set("control/pid", "pid", p1);
    EXPECT_TRUE(root.has("control/pid"));
    EXPECT_TRUE(child.has("pid"));
    EXPECT_TRUE(grandchild.has("pid"));
    ASSERT_EQ(root.get<PidParams>("control/pid"), p1);
    ASSERT_EQ(child.get<PidParams>("pid"), p1);
    ASSERT_EQ(grandchild.get<PidParams>("pid"), p1);

    const std::size_t child_entries_after_alias = child.getEntryCount();
    child.set("pid", p2);
    EXPECT_EQ(child.getEntryCount(), child_entries_after_alias);
    ASSERT_EQ(root.get<PidParams>("control/pid"), p2);
    ASSERT_EQ(child.get<PidParams>("pid"), p2);

    child.set("control/pid", "pid", p3, Duration::max());
    EXPECT_EQ(child.getEntryCount(), child_entries_after_alias);
    ASSERT_EQ(root.get<PidParams>("control/pid"), p3);

    grandchild.set("pid", "g_pid", p4);
    ASSERT_EQ(root.get<PidParams>("control/pid"), p4);
    ASSERT_EQ(child.get<PidParams>("pid"), p4);
    ASSERT_EQ(grandchild.get<PidParams>("g_pid"), p4);

    /* storing a Duration via 3-arg alias resolves unambiguously to the alias overload */
    const Duration timeout_val = Duration::fromMilliseconds(50);
    child.set("control/timeout", "timeout", timeout_val);
    child.set("control/timeout_sv", std::string_view("timeout_sv"), timeout_val);
    ASSERT_EQ(root.get<Duration>("control/timeout"), timeout_val);
    ASSERT_EQ(child.get<Duration>("timeout"), timeout_val);
    ASSERT_EQ(child.get<Duration>("timeout_sv"), timeout_val);
    EXPECT_FALSE(child.isExpired("timeout", MonotonicTimePoint::now() + Duration::fromSeconds(60)));

    child.set(
        "control/timed_alias",
        "timed_alias",
        std::int32_t { 5 },
        Duration::fromMilliseconds(20)
    );
    const MonotonicTimePoint after_timed = MonotonicTimePoint::now();
    EXPECT_FALSE(child.isExpired("timed_alias", after_timed));
    EXPECT_TRUE(child.isExpired("timed_alias", after_timed + Duration::fromMilliseconds(200)));

    EXPECT_THROW(child.set("other/pid", "pid", p1), std::logic_error);
    EXPECT_THROW(child.set("root/key", "local_only", std::int32_t { 5 }), std::logic_error);

    /* parent type rejection must leave child entry table unmodified */
    root.set("typed_u64", std::uint64_t { 999ULL });
    const std::size_t before_bad = child.getEntryCount();
    EXPECT_THROW(child.set("typed_u64", "bad_alias", std::uint32_t { 1U }), std::runtime_error);
    EXPECT_EQ(child.getEntryCount(), before_bad);
    EXPECT_FALSE(child.has("bad_alias"));

    EXPECT_THROW((void)Blackboard::create(child_name, other_root_name), std::runtime_error);

    Blackboard child_join1 = Blackboard::create(child_name, root_name);
    EXPECT_FALSE(child_join1.isOwner());
    EXPECT_TRUE(child_join1.hasParent());
    ASSERT_EQ(child_join1.get<PidParams>("pid"), p4);

    Blackboard child_join2 = Blackboard::create(child_name);
    EXPECT_FALSE(child_join2.isOwner());
    EXPECT_TRUE(child_join2.hasParent());
    ASSERT_EQ(child_join2.get<PidParams>("pid"), p4);
}

TEST(BlackboardTest, HierarchyDepthBoundary)
{
    std::vector<Blackboard> chain;
    chain.reserve(Blackboard::kMaxHierarchyDepth + 1U);

    const std::string base = "bb/" + uniqueTestName("depth");
    chain.push_back(Blackboard::create(base + "_0"));
    chain.front().set("root_val", std::uint64_t { 0xCAFEBABEULL });

    for (std::size_t i = 1U; i <= Blackboard::kMaxHierarchyDepth; ++i)
    {
        const std::string cur = base + "_" + std::to_string(i);
        const std::string prev = base + "_" + std::to_string(i - 1U);
        chain.push_back(Blackboard::create(cur, prev));
    }

    ASSERT_EQ(chain.back().get<std::uint64_t>("root_val"), 0xCAFEBABEULL);

    const std::string too_deep = base + "_" + std::to_string(Blackboard::kMaxHierarchyDepth + 1U);
    const std::string deepest = base + "_" + std::to_string(Blackboard::kMaxHierarchyDepth);
    EXPECT_THROW((void)Blackboard::create(too_deep, deepest), std::runtime_error);
}

TEST(BlackboardTest, MultiThreadConcurrentReadWriteNoTearing)
{
    const std::string name = "bb/" + uniqueTestName("mt_stress");
    Blackboard bb = Blackboard::create(name);

    constexpr std::uint64_t kIterations = 20000ULL;
    constexpr std::size_t kReaders = 4U;

    const StampedPayload init { 0ULL, 0ULL, 0ULL, 0ULL };
    bb.set("hot_a", init);
    bb.set("hot_b", init);

    std::atomic<bool> stop { false };
    std::atomic<std::uint64_t> torn_reads { 0ULL };
    std::atomic<std::uint64_t> ok_reads { 0ULL };

    std::vector<std::thread> readers;
    readers.reserve(kReaders);
    for (std::size_t r = 0U; r < kReaders; ++r)
    {
        readers.emplace_back([&, r]() {
            const Blackboard local_handle = bb;
            const char* key = (r % 2U == 0U) ? "hot_a" : "hot_b";
            while (!stop.load(std::memory_order_acquire))
            {
                const auto val = local_handle.get<StampedPayload>(key);
                if (val.has_value())
                {
                    const std::uint64_t expected = val->seq ^ val->x ^ val->y;
                    if (val->checksum != expected)
                    {
                        torn_reads.fetch_add(1ULL, std::memory_order_relaxed);
                    }
                    else
                    {
                        ok_reads.fetch_add(1ULL, std::memory_order_relaxed);
                    }
                }
            }
        });
    }

    std::thread writer_a([&]() {
        Blackboard handle = bb;
        for (std::uint64_t i = 1ULL; i <= kIterations; ++i)
        {
            const std::uint64_t x = i * 3ULL + 7ULL;
            const std::uint64_t y = i * 11ULL + 13ULL;
            handle.set("hot_a", StampedPayload { i, x, y, i ^ x ^ y });
        }
    });

    std::thread writer_b([&]() {
        Blackboard handle = bb;
        for (std::uint64_t i = 1ULL; i <= kIterations; ++i)
        {
            const std::uint64_t x = i * 5ULL + 17ULL;
            const std::uint64_t y = i * 19ULL + 23ULL;
            handle.set("hot_b", StampedPayload { i, x, y, i ^ x ^ y });
            if ((i % 500ULL) == 0ULL)
            {
                handle.set("dyn_" + std::to_string(i / 500ULL), i);
            }
        }
    });

    writer_a.join();
    writer_b.join();
    stop.store(true, std::memory_order_release);
    for (auto& t: readers)
    {
        t.join();
    }

    EXPECT_EQ(torn_reads.load(), 0ULL);
    EXPECT_GT(ok_reads.load(), 0ULL);

    const auto final_a = bb.get<StampedPayload>("hot_a");
    ASSERT_TRUE(final_a.has_value());
    EXPECT_EQ(final_a->seq, kIterations);
    EXPECT_EQ(final_a->checksum, final_a->seq ^ final_a->x ^ final_a->y);
}

TEST(BlackboardTest, CrossProcessSharingAndNormalTeardown)
{
    const std::string root_name = "bb/" + uniqueTestName("ipc_root");
    const std::string child_name = "bb/" + uniqueTestName("ipc_child");

    int ready_pipe[2] { -1, -1 };
    int done_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);
    ASSERT_EQ(::pipe(done_pipe), 0);

    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0)
    {
        int exit_code = 0;
        try
        {
            (void)::close(ready_pipe[0]);
            (void)::close(done_pipe[1]);

            /* run destructors before _exit() so normal Closed teardown and unlink execute */
            {
                Blackboard root = Blackboard::create(root_name);
                Blackboard child = Blackboard::create(child_name, root_name);
                child.set("shared/counter", "counter", std::uint64_t { 100ULL });

                const char ready = 'R';
                if (::write(ready_pipe[1], &ready, 1) != 1)
                {
                    exit_code = 1;
                }
                (void)::close(ready_pipe[1]);

                if (exit_code == 0)
                {
                    char ack = 0;
                    if (::read(done_pipe[0], &ack, 1) != 1 || ack != 'D')
                    {
                        exit_code = 2;
                    }
                }
                (void)::close(done_pipe[0]);

                if (exit_code == 0)
                {
                    const auto updated = root.get<std::uint64_t>("shared/counter");
                    if (!updated.has_value() || *updated != 200ULL)
                    {
                        exit_code = 3;
                    }
                }
            }
        } catch (...)
        {
            exit_code = 4;
        }
        ::_exit(exit_code);
    }

    (void)::close(ready_pipe[1]);
    (void)::close(done_pipe[0]);

    char sig = 0;
    ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
    (void)::close(ready_pipe[0]);
    ASSERT_EQ(sig, 'R');

    Blackboard attached_child = Blackboard::create(child_name);
    EXPECT_FALSE(attached_child.isOwner());
    EXPECT_TRUE(attached_child.hasParent());
    EXPECT_TRUE(attached_child.isSessionOk());
    ASSERT_EQ(attached_child.get<std::uint64_t>("counter"), 100ULL);

    attached_child.set("counter", std::uint64_t { 200ULL });

    const char done = 'D';
    ASSERT_EQ(::write(done_pipe[1], &done, 1), 1);
    (void)::close(done_pipe[1]);

    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);

    EXPECT_FALSE(attached_child.isSessionOk());
}

TEST(BlackboardTest, CrossProcessSigkillDetectionAndRecovery)
{
    const std::string name = "bb/" + uniqueTestName("ipc_kill");

    int ready_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);

    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0)
    {
        try
        {
            (void)::close(ready_pipe[0]);
            Blackboard owner = Blackboard::create(name);
            owner.set("stamp", std::uint64_t { 0x1111222233334444ULL });
            const char ready = 'R';
            if (::write(ready_pipe[1], &ready, 1) != 1)
            {
                ::_exit(1);
            }
            (void)::close(ready_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        } catch (...)
        {
            ::_exit(1);
        }
    }

    (void)::close(ready_pipe[1]);
    char sig = 0;
    ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
    (void)::close(ready_pipe[0]);
    ASSERT_EQ(sig, 'R');

    Blackboard surviving = Blackboard::create(name);
    EXPECT_FALSE(surviving.isOwner());
    EXPECT_TRUE(surviving.isSessionOk());
    ASSERT_EQ(surviving.get<std::uint64_t>("stamp"), 0x1111222233334444ULL);

    /* SIGKILL drops the owner's OFD lock in the kernel while leaving the /dev/shm inode orphaned */
    ASSERT_EQ(::kill(pid, SIGKILL), 0);
    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFSIGNALED(status));

    EXPECT_FALSE(surviving.isSessionOk());
    EXPECT_THROW(
        (void)Blackboard::create(name, BlackboardOption { .open_mode = SHMOpenMode::OpenExisting }),
        std::runtime_error
    );

    Blackboard recovered = Blackboard::create(name);
    EXPECT_TRUE(recovered.isOwner());
    EXPECT_TRUE(recovered.isSessionOk());
    EXPECT_FALSE(recovered.has("stamp"));
    recovered.set("stamp", std::uint64_t { 0x5555666677778888ULL });
    ASSERT_EQ(recovered.get<std::uint64_t>("stamp"), 0x5555666677778888ULL);

    EXPECT_FALSE(surviving.isSessionOk());
    ASSERT_EQ(surviving.get<std::uint64_t>("stamp"), 0x1111222233334444ULL);
}

TEST(BlackboardTest, OddSeqMidWriteCrashSelfHealsOnNextWrite)
{
    const std::string name = "bb/" + uniqueTestName("odd_seq_heal");
    Blackboard bb = Blackboard::create(name);
    bb.set("heal", std::uint64_t { 12345ULL });
    ASSERT_EQ(bb.get<std::uint64_t>("heal"), 12345ULL);

    const std::string shm_name = "bb_" + miniawarch::comm::layout::encodeTopicShmName(name);
    SHM<SHMType::Normal> raw(shm_name, 0U, SHMOpenMode::OpenExisting);
    std::byte* base = raw.getData();
    ASSERT_NE(base, nullptr);

    std::uint64_t entries_offset = 0ULL;
    std::memcpy(&entries_offset, base + 40U, sizeof(entries_offset));
    ASSERT_GE(entries_offset, Blackboard::kHeaderSize);

    auto* seq_ptr = std::launder(
        reinterpret_cast<std::atomic<std::uint64_t>*>(
            base + static_cast<std::size_t>(entries_offset) + 40U
        )
    );
    const std::uint64_t committed_seq = seq_ptr->load(std::memory_order_acquire);
    ASSERT_EQ(committed_seq & 1ULL, 0ULL);

    /* leave entry seq odd to simulate SIGKILL mid-write after kernel releases the OFD lock */
    seq_ptr->store(committed_seq + 1ULL, std::memory_order_release);
    EXPECT_EQ(bb.get<std::uint64_t>("heal"), std::nullopt);
    EXPECT_TRUE(bb.isExpired("heal"));

    bb.set("heal", std::uint64_t { 67890ULL });
    const std::uint64_t healed_seq = seq_ptr->load(std::memory_order_acquire);
    EXPECT_EQ(healed_seq & 1ULL, 0ULL);
    EXPECT_GT(healed_seq, committed_seq + 1ULL);
    ASSERT_EQ(bb.get<std::uint64_t>("heal"), 67890ULL);
    EXPECT_FALSE(bb.isExpired("heal"));
}

} // namespace
