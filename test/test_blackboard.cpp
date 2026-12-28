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
#include <array>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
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

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"
#include "utils.hpp"

namespace {

using mar::comm::BBState;
using mar::comm::Blackboard;
using mar::osal::Duration;
using mar::osal::MonotonicTimePoint;
using mar::osal::SHM;
using mar::osal::SHMOpenMode;
using mar::osal::SHMType;
using mar::test::uniqueTestName;

struct alignas(Blackboard::kCacheLineSize) RawHeaderLayout {
    std::uint64_t magic;
    std::uint64_t total_bytes;
    std::uint32_t entry_count;
    std::uint32_t slot_count;
    std::uint32_t bucket_count;
    std::uint32_t key_pool_bytes;
    std::uint32_t data_pool_bytes;
    std::uint32_t parent_name_len;
    std::uint64_t buckets_offset;
    std::uint64_t entries_offset;
    std::uint64_t ctrl_slots_offset;

    alignas(Blackboard::kCacheLineSize) std::uint64_t key_pool_offset;
    std::uint64_t data_pool_offset;
    std::uint32_t parent_name_offset;
    std::uint32_t bb_state;
    std::uint8_t reserved1[40];
};

struct alignas(Blackboard::kCacheLineSize) RawEntryLayout {
    std::uint64_t key_hash;
    std::uint64_t type_id;
    std::uint32_t key_offset;
    std::uint32_t key_len;
    std::uint32_t value_offset;
    std::uint32_t value_size;
    std::uint32_t value_align;
    std::uint32_t slot_stride;
    std::uint32_t slot_index;
    std::uint32_t type;
    std::uint8_t reserved[16];
};

static_assert(sizeof(RawHeaderLayout) == Blackboard::kHeaderSize);
static_assert(offsetof(RawHeaderLayout, ctrl_slots_offset) == 56U);
static_assert(offsetof(RawHeaderLayout, key_pool_offset) == Blackboard::kCacheLineSize);
static_assert(offsetof(RawHeaderLayout, bb_state) == Blackboard::kCacheLineSize + 20U);
static_assert(sizeof(RawEntryLayout) == Blackboard::kCacheLineSize);
static_assert(offsetof(RawEntryLayout, slot_index) == 40U);

std::string encodeBbShmName(std::string_view logical_name)
{
    return "bb_" + mar::comm::layout::encodeTopicSHMName(logical_name);
}

RawHeaderLayout makeValidRawHeader(
    std::uint32_t entry_count = 1U,
    std::uint32_t slot_count = 1U,
    std::uint32_t bucket_count = 2U,
    std::uint32_t key_pool_bytes = 64U,
    std::uint32_t data_pool_bytes = 128U
) noexcept
{
    const std::uint64_t buckets_bytes = mar::utils::alignUp(
        static_cast<std::size_t>(bucket_count) * sizeof(std::uint32_t),
        Blackboard::kCacheLineSize
    );
    const std::uint64_t buckets_offset = Blackboard::kHeaderSize;
    const std::uint64_t entries_offset = buckets_offset + buckets_bytes;
    const std::uint64_t ctrl_slots_offset =
        entries_offset + static_cast<std::uint64_t>(entry_count) * Blackboard::kCacheLineSize;
    const std::uint64_t key_pool_offset =
        ctrl_slots_offset + static_cast<std::uint64_t>(slot_count) * Blackboard::kCacheLineSize;
    const std::uint64_t data_pool_offset = key_pool_offset + key_pool_bytes;
    const std::uint64_t total_bytes = data_pool_offset + data_pool_bytes;

    RawHeaderLayout hdr {};
    hdr.magic = Blackboard::kMagic;
    hdr.total_bytes = total_bytes;
    hdr.entry_count = entry_count;
    hdr.slot_count = slot_count;
    hdr.bucket_count = bucket_count;
    hdr.key_pool_bytes = key_pool_bytes;
    hdr.data_pool_bytes = data_pool_bytes;
    hdr.parent_name_len = 0U;
    hdr.buckets_offset = buckets_offset;
    hdr.entries_offset = entries_offset;
    hdr.ctrl_slots_offset = ctrl_slots_offset;
    hdr.key_pool_offset = key_pool_offset;
    hdr.data_pool_offset = data_pool_offset;
    hdr.parent_name_offset = 0U;
    hdr.bb_state = static_cast<std::uint32_t>(BBState::Active);
    return hdr;
}

void moveAssignBlackboard(Blackboard& dst, Blackboard& src) noexcept
{
    dst = std::move(src);
}

template<typename Fn>
void expectRuntimeErrorContains(Fn&& fn, std::string_view expected_substr)
{
    try
    {
        fn();
        FAIL() << "expected std::runtime_error containing: " << expected_substr;
    } catch (const std::runtime_error& ex)
    {
        EXPECT_NE(std::string_view(ex.what()).find(expected_substr), std::string_view::npos)
            << "actual exception: " << ex.what();
    }
}

template<typename MutateFn>
void expectCorruptedAttachError(
    const std::string& logical_name,
    std::size_t shm_size,
    bool lock_owner,
    std::string_view expected_substr,
    MutateFn&& mutate
)
{
    const std::string encoded = encodeBbShmName(logical_name);
    SHM<SHMType::Normal> raw(encoded, shm_size, SHMOpenMode::CreateExclusive);
    std::byte* base = raw.getData();
    ASSERT_NE(base, nullptr);
    std::memset(base, 0, shm_size);

    if (lock_owner && shm_size >= Blackboard::kHeaderSize)
    {
        ASSERT_TRUE(raw.tryLockRange(Blackboard::kHeaderSize - 1U, 1U));
    }

    mutate(base);
    expectRuntimeErrorContains(
        [&]() { (void)Blackboard(logical_name, SHMOpenMode::OpenExisting); },
        expected_substr
    );
}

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
constexpr bool kCanAdd = requires(Blackboard& bb, const T& val) {
    bb.add("k", val);
    bb.add("k", val, Duration::max());
};

template<typename T>
constexpr bool kCanSet = requires(Blackboard& bb, const T& val) { bb.set("k", val); };

template<typename T>
constexpr bool kCanGet = requires(const Blackboard& bb) { bb.get<T>("k"); };

constexpr bool kCanAddAlias = requires(Blackboard& bb, const std::string& parent_key) {
    bb.add("lk", "pk");
    bb.add("lk", std::string_view("pk"));
    bb.add("lk", parent_key);
};

static_assert(!std::is_default_constructible_v<Blackboard>);
static_assert(!std::is_copy_constructible_v<Blackboard>);
static_assert(!std::is_copy_assignable_v<Blackboard>);
static_assert(std::is_nothrow_move_constructible_v<Blackboard>);
static_assert(std::is_nothrow_move_assignable_v<Blackboard>);

static_assert(kCanAdd<int> && kCanSet<int> && kCanGet<int>);
static_assert(kCanAdd<char> && kCanSet<char> && kCanGet<char>);
static_assert(kCanAdd<Duration> && kCanSet<Duration> && kCanGet<Duration>);
static_assert(kCanAdd<PidParams> && kCanSet<PidParams> && kCanGet<PidParams>);
static_assert(kCanAdd<NoDefaultPod> && kCanSet<NoDefaultPod> && kCanGet<NoDefaultPod>);
static_assert(kCanAdd<Aligned64Pod> && kCanSet<Aligned64Pod> && kCanGet<Aligned64Pod>);
static_assert(kCanAdd<std::array<char, 8>> && kCanGet<std::array<char, 8>>);
static_assert(kCanAddAlias);
static_assert(!kCanSet<std::string> && !kCanGet<std::string>);
static_assert(!kCanAdd<std::vector<int>> && !kCanSet<std::vector<int>> && !kCanGet<std::vector<int>>);
static_assert(!kCanAdd<OverAlignedPod> && !kCanSet<OverAlignedPod> && !kCanGet<OverAlignedPod>);
static_assert(
    !kCanAdd<NonStandardLayoutPod> && !kCanSet<NonStandardLayoutPod>
    && !kCanGet<NonStandardLayoutPod>
);

TEST(BlackboardTest, BasicCreateAddSetGetCountAndTypeSafety)
{
    const std::string name = "bb/" + uniqueTestName("basic");
    Blackboard bb(name);

    EXPECT_FALSE(bb.isOwner());
    EXPECT_FALSE(bb.hasParent());
    EXPECT_FALSE(bb.isSessionOk());
    EXPECT_EQ(bb.getName(), name);
    EXPECT_EQ(bb.getEntryCount(), 0U);
    EXPECT_EQ(bb.getSlotCount(), 0U);
    EXPECT_FALSE(bb.has("count"));
    EXPECT_EQ(bb.getCount("count"), 0ULL);
    EXPECT_EQ(bb.get<std::int32_t>("count"), std::nullopt);
    EXPECT_THROW(bb.set("count", std::int32_t { 1 }), std::logic_error);
    EXPECT_THROW(bb.releaseWrite("count"), std::logic_error);

    const PidParams pid { 1.5, 0.25, 0.05, 1U, 0U };
    const NoDefaultPod ndp(7, 3.5f);
    const Aligned64Pod a64 { 11ULL, 22ULL, { 1ULL, 2ULL, 3ULL, 4ULL, 5ULL, 6ULL } };

    bb.add("count", std::int32_t { 42 })
        .add("control/pid", pid)
        .add("no_default", ndp)
        .add("aligned64", a64)
        .add("tag", 'A')
        .create();

    EXPECT_TRUE(bb.isOwner());
    EXPECT_FALSE(bb.hasParent());
    EXPECT_TRUE(bb.isSessionOk());
    EXPECT_EQ(bb.getName(), name);
    EXPECT_EQ(bb.getEntryCount(), 5U);
    EXPECT_EQ(bb.getSlotCount(), 5U);

    EXPECT_FALSE(bb.has("missing"));
    EXPECT_FALSE(bb.has(""));
    EXPECT_EQ(bb.getCount("missing"), 0ULL);
    EXPECT_EQ(bb.get<std::int32_t>("missing"), std::nullopt);
    EXPECT_EQ(bb.get<std::int32_t>(""), std::nullopt);

    EXPECT_TRUE(bb.has("count"));
    EXPECT_EQ(bb.getCount("count"), 1ULL);
    ASSERT_EQ(bb.get<std::int32_t>("count"), 42);
    ASSERT_EQ(bb.get<PidParams>("control/pid"), pid);
    ASSERT_EQ(bb.get<NoDefaultPod>("no_default"), ndp);
    ASSERT_EQ(bb.get<Aligned64Pod>("aligned64"), a64);
    ASSERT_EQ(bb.get<char>("tag"), 'A');

    bb.set("count", std::int32_t { 99 });
    EXPECT_EQ(bb.getCount("count"), 2ULL);
    ASSERT_EQ(bb.get<std::int32_t>("count"), 99);

    EXPECT_THROW(bb.set("missing", std::int32_t { 1 }), std::out_of_range);
    EXPECT_THROW(bb.releaseWrite("missing"), std::out_of_range);
    EXPECT_THROW(bb.set("", std::int32_t { 1 }), std::invalid_argument);
    EXPECT_THROW(bb.releaseWrite(""), std::invalid_argument);

    EXPECT_THROW(bb.set("count", std::uint64_t { 123ULL }), std::runtime_error);
    EXPECT_EQ(bb.getCount("count"), 2ULL);
    EXPECT_EQ(bb.get<std::uint64_t>("count"), std::nullopt);
    ASSERT_EQ(bb.get<std::int32_t>("count"), 99);

    EXPECT_THROW((void)bb.add("late", std::int32_t { 1 }), std::logic_error);
    EXPECT_THROW(bb.create(), std::logic_error);
}

TEST(BlackboardTest, MoveAndMovedFromSafety)
{
    const std::string name = "bb/" + uniqueTestName("move");
    Blackboard staged(name);
    staged.add("value", std::uint32_t { 1234U });

    Blackboard moved_staged = std::move(staged);
    EXPECT_TRUE(staged.getName().empty());
    EXPECT_THROW((void)staged.add("x", std::int32_t { 1 }), std::logic_error);
    EXPECT_THROW(staged.create(), std::logic_error);

    moved_staged.create();
    moved_staged.set("value", std::uint32_t { 2345U });
    EXPECT_TRUE(moved_staged.isOwner());
    EXPECT_TRUE(moved_staged.isSessionOk());
    ASSERT_EQ(moved_staged.get<std::uint32_t>("value"), 2345U);

    Blackboard moved_live = std::move(moved_staged);
    EXPECT_TRUE(moved_live.isOwner());
    EXPECT_TRUE(moved_live.isSessionOk());
    ASSERT_EQ(moved_live.get<std::uint32_t>("value"), 2345U);
    moved_live.set("value", std::uint32_t { 3456U });
    ASSERT_EQ(moved_live.get<std::uint32_t>("value"), 3456U);
    EXPECT_EQ(moved_live.getCount("value"), 3ULL);

    EXPECT_FALSE(moved_staged.hasParent());
    EXPECT_FALSE(moved_staged.isOwner());
    EXPECT_FALSE(moved_staged.isSessionOk());
    EXPECT_TRUE(moved_staged.getName().empty());
    EXPECT_EQ(moved_staged.getEntryCount(), 0U);
    EXPECT_EQ(moved_staged.getSlotCount(), 0U);
    EXPECT_EQ(moved_staged.getCount("value"), 0ULL);
    EXPECT_FALSE(moved_staged.has("value"));
    EXPECT_TRUE(moved_staged.isExpired("value"));
    EXPECT_EQ(moved_staged.get<std::uint32_t>("value"), std::nullopt);
    EXPECT_THROW(moved_staged.set("value", std::uint32_t { 5U }), std::logic_error);
    EXPECT_THROW(moved_staged.releaseWrite("value"), std::logic_error);
    EXPECT_THROW((void)moved_staged.add("k", std::int32_t { 1 }), std::logic_error);
    EXPECT_THROW(moved_staged.create(), std::logic_error);
}

TEST(BlackboardTest, ValidationOpenModesAndSchemaErrors)
{
    EXPECT_THROW((void)Blackboard(""), std::invalid_argument);
    EXPECT_THROW((void)Blackboard("/leading"), std::invalid_argument);
    EXPECT_THROW((void)Blackboard("trailing/"), std::invalid_argument);
    EXPECT_THROW((void)Blackboard("a/../b"), std::invalid_argument);

    const std::string bad_mode_name = "bb/" + uniqueTestName("bad_mode");
    EXPECT_THROW(
        (void)Blackboard(bad_mode_name, SHMOpenMode::CreateOrRecover),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)Blackboard(bad_mode_name, SHMOpenMode::CreateExclusive),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)Blackboard(bad_mode_name, static_cast<SHMOpenMode>(99)),
        std::invalid_argument
    );

    const std::string missing = "bb/" + uniqueTestName("missing");
    EXPECT_THROW((void)Blackboard(missing, SHMOpenMode::OpenExisting), std::system_error);

    {
        Blackboard empty_schema("bb/" + uniqueTestName("empty_schema"));
        EXPECT_THROW(empty_schema.create(), std::invalid_argument);
        EXPECT_THROW((void)empty_schema.add("", std::int32_t { 1 }), std::invalid_argument);
        EXPECT_THROW((void)empty_schema.add("alias", "target"), std::invalid_argument);

        empty_schema.add("dup", std::int32_t { 1 });
        EXPECT_THROW((void)empty_schema.add("dup", std::int32_t { 2 }), std::invalid_argument);
        EXPECT_THROW(empty_schema.create(SHMOpenMode::OpenExisting), std::invalid_argument);
        EXPECT_THROW(
            empty_schema.create(static_cast<SHMOpenMode>(99)),
            std::invalid_argument
        );
    }

    const std::string active = "bb/" + uniqueTestName("active");
    Blackboard owner(active);
    owner.add("k", std::int32_t { 7 }).create();

    try
    {
        Blackboard dup_excl(active);
        dup_excl.add("k", std::int32_t { 9 }).create(SHMOpenMode::CreateExclusive);
        FAIL() << "expected EEXIST for CreateExclusive on active blackboard";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EEXIST);
    }

    try
    {
        Blackboard dup_recover(active);
        dup_recover.add("k", std::int32_t { 9 }).create(SHMOpenMode::CreateOrRecover);
        FAIL() << "expected EWOULDBLOCK for CreateOrRecover on active blackboard";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EWOULDBLOCK);
    }

    Blackboard joiner(active, SHMOpenMode::OpenExisting);
    EXPECT_FALSE(joiner.isOwner());
    EXPECT_TRUE(joiner.isSessionOk());
    EXPECT_EQ(joiner.getEntryCount(), 1U);
    EXPECT_EQ(joiner.getSlotCount(), 1U);
    ASSERT_EQ(joiner.get<std::int32_t>("k"), 7);
    EXPECT_THROW((void)joiner.add("x", std::int32_t { 1 }), std::logic_error);
    EXPECT_THROW(joiner.create(), std::logic_error);

    joiner.set("k", std::int32_t { 11 });
    ASSERT_EQ(owner.get<std::int32_t>("k"), 11);
    EXPECT_EQ(owner.getCount("k"), 2ULL);
}

TEST(BlackboardTest, ExpirationAndMonotonicClock)
{
    const std::string name = "bb/" + uniqueTestName("ttl");
    Blackboard bb(name);
    bb.add("forever", std::int32_t { 10 }, Duration::max())
        .add("zero_ttl", std::int32_t { 20 }, Duration::zero())
        .add("neg_ttl", std::int32_t { 30 }, -Duration::fromMilliseconds(5))
        .add("timed", std::int32_t { 40 }, Duration::max())
        .create();

    EXPECT_TRUE(bb.isExpired("missing"));

    const MonotonicTimePoint far_future = MonotonicTimePoint::now() + Duration::fromSeconds(3600);
    EXPECT_FALSE(bb.isExpired("forever", far_future));
    ASSERT_EQ(bb.get<std::int32_t>("forever", far_future), 10);

    EXPECT_TRUE(bb.has("zero_ttl"));
    EXPECT_TRUE(bb.isExpired("zero_ttl"));
    EXPECT_EQ(bb.get<std::int32_t>("zero_ttl"), std::nullopt);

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

TEST(BlackboardTest, HierarchyPureAliasShadowingAndOverloadResolution)
{
    const std::string root_name = "bb/" + uniqueTestName("root");
    const std::string child_name = "bb/" + uniqueTestName("child");
    const std::string pure_alias_name = "bb/" + uniqueTestName("pure_alias");
    const std::string grandchild_name = "bb/" + uniqueTestName("grandchild");
    const std::string other_root_name = "bb/" + uniqueTestName("other_root");

    const PidParams p1 { 1.0, 0.1, 0.01, 1U, 0U };
    const PidParams p2 { 2.0, 0.2, 0.02, 1U, 0U };
    const PidParams p3 { 3.0, 0.3, 0.03, 0U, 0U };
    const Duration timeout_val = Duration::fromMilliseconds(50);

    Blackboard root(root_name);
    root.add("mode", std::uint8_t { 1U })
        .add("shadow", std::uint8_t { 10U })
        .add("control/pid", p1)
        .add("control/timeout", timeout_val)
        .create();

    Blackboard other_root(other_root_name);
    other_root.add("dummy", std::int32_t { 0 }).create();

    EXPECT_THROW((void)Blackboard(child_name, ""), std::invalid_argument);
    EXPECT_THROW((void)Blackboard(root_name, root_name), std::invalid_argument);
    EXPECT_THROW((void)Blackboard(child_name, "/invalid"), std::invalid_argument);
    EXPECT_THROW(
        (void)Blackboard(child_name, root_name, SHMOpenMode::CreateOrRecover),
        std::invalid_argument
    );

    {
        Blackboard missing_parent(child_name, "bb/" + uniqueTestName("absent_parent"));
        missing_parent.add("local", std::int32_t { 1 });
        EXPECT_THROW(missing_parent.create(), std::system_error);
    }

    {
        Blackboard bad_alias("bb/" + uniqueTestName("bad_alias"), root_name);
        EXPECT_THROW((void)bad_alias.add("", "control/pid"), std::invalid_argument);
        EXPECT_THROW((void)bad_alias.add("pid", ""), std::invalid_argument);
        bad_alias.add("pid", "nonexistent/parent/key");
        EXPECT_THROW(bad_alias.create(), std::out_of_range);
    }

    /* pure-alias child blackboard: zero LocalData slots and zero data_pool bytes */
    {
        Blackboard pure_alias(pure_alias_name, root_name);
        pure_alias.add("pid", "control/pid").create();
        EXPECT_TRUE(pure_alias.isOwner());
        EXPECT_TRUE(pure_alias.hasParent());
        EXPECT_EQ(pure_alias.getEntryCount(), 1U);
        EXPECT_EQ(pure_alias.getSlotCount(), 0U);
        ASSERT_EQ(pure_alias.get<PidParams>("pid"), p1);

        Blackboard pure_peer(pure_alias_name, SHMOpenMode::OpenExisting);
        EXPECT_EQ(pure_peer.getEntryCount(), 1U);
        EXPECT_EQ(pure_peer.getSlotCount(), 0U);
        ASSERT_EQ(pure_peer.get<PidParams>("pid"), p1);
    }

    Blackboard child(child_name, root_name);
    const std::string target_str = "control/timeout";
    child.add("shadow", std::uint8_t { 20U })
        .add("local_timeout", timeout_val)
        .add("pid", "control/pid")
        .add("timeout_alias", target_str)
        .create();

    Blackboard grandchild(grandchild_name, child_name);
    grandchild.add("g_pid", std::string_view("pid")).create();

    EXPECT_FALSE(root.hasParent());
    EXPECT_TRUE(child.hasParent());
    EXPECT_TRUE(grandchild.hasParent());
    EXPECT_TRUE(child.isSessionOk());
    EXPECT_TRUE(grandchild.isSessionOk());
    EXPECT_EQ(child.getEntryCount(), 4U);
    EXPECT_EQ(child.getSlotCount(), 2U);

    EXPECT_TRUE(child.has("mode"));
    EXPECT_TRUE(grandchild.has("mode"));
    ASSERT_EQ(child.get<std::uint8_t>("mode"), 1U);
    ASSERT_EQ(grandchild.get<std::uint8_t>("mode"), 1U);

    ASSERT_EQ(root.get<std::uint8_t>("shadow"), 10U);
    ASSERT_EQ(child.get<std::uint8_t>("shadow"), 20U);
    ASSERT_EQ(grandchild.get<std::uint8_t>("shadow"), 20U);

    child.set("shadow", std::uint8_t { 25U });
    ASSERT_EQ(root.get<std::uint8_t>("shadow"), 10U);
    ASSERT_EQ(child.get<std::uint8_t>("shadow"), 25U);
    ASSERT_EQ(grandchild.get<std::uint8_t>("shadow"), 25U);

    ASSERT_EQ(child.get<Duration>("local_timeout"), timeout_val);
    ASSERT_EQ(child.get<Duration>("timeout_alias"), timeout_val);

    child.set("pid", p2);
    ASSERT_EQ(root.get<PidParams>("control/pid"), p2);
    ASSERT_EQ(child.get<PidParams>("pid"), p2);
    ASSERT_EQ(grandchild.get<PidParams>("g_pid"), p2);
    EXPECT_EQ(grandchild.getCount("g_pid"), 2ULL);

    child.releaseWrite("pid");
    grandchild.set("g_pid", p3);
    ASSERT_EQ(root.get<PidParams>("control/pid"), p3);
    ASSERT_EQ(child.get<PidParams>("pid"), p3);
    ASSERT_EQ(grandchild.get<PidParams>("g_pid"), p3);
    EXPECT_EQ(root.getCount("control/pid"), 3ULL);

    EXPECT_THROW(
        (void)Blackboard(child_name, other_root_name, SHMOpenMode::OpenExisting),
        std::runtime_error
    );

    Blackboard child_join1(child_name, root_name, SHMOpenMode::OpenExisting);
    EXPECT_FALSE(child_join1.isOwner());
    EXPECT_TRUE(child_join1.hasParent());
    ASSERT_EQ(child_join1.get<PidParams>("pid"), p3);

    Blackboard child_join2(child_name, SHMOpenMode::OpenExisting);
    EXPECT_FALSE(child_join2.isOwner());
    EXPECT_TRUE(child_join2.hasParent());
    ASSERT_EQ(child_join2.get<PidParams>("pid"), p3);
}

TEST(BlackboardTest, HierarchyDepthBoundary)
{
    std::vector<Blackboard> chain;
    chain.reserve(Blackboard::kMaxHierarchyDepth + 1U);

    const std::string base = "bb/" + uniqueTestName("depth");
    {
        Blackboard root(base + "_0");
        root.add("root_val", std::uint64_t { 0xCAFEBABEULL }).create();
        chain.push_back(std::move(root));
    }

    for (std::size_t i = 1U; i <= Blackboard::kMaxHierarchyDepth; ++i)
    {
        const std::string cur = base + "_" + std::to_string(i);
        const std::string prev = base + "_" + std::to_string(i - 1U);
        Blackboard child(cur, prev);
        child.add("hop_val", "root_val").create();
        chain.push_back(std::move(child));
    }

    ASSERT_EQ(chain.back().get<std::uint64_t>("root_val"), 0xCAFEBABEULL);
    ASSERT_EQ(chain.back().get<std::uint64_t>("hop_val"), 0xCAFEBABEULL);

    const std::string too_deep = base + "_" + std::to_string(Blackboard::kMaxHierarchyDepth + 1U);
    const std::string deepest = base + "_" + std::to_string(Blackboard::kMaxHierarchyDepth);
    Blackboard overflow_child(too_deep, deepest);
    overflow_child.add("hop_val", "root_val");
    EXPECT_THROW(overflow_child.create(), std::runtime_error);
}

TEST(BlackboardTest, PerSlotExclusivityReleaseWriteAndMultiThreadStress)
{
    const std::string name = "bb/" + uniqueTestName("mt_stress");
    const StampedPayload init { 0ULL, 0ULL, 0ULL, 0ULL };

    Blackboard owner(name);
    owner.add("hot_a", init).add("hot_b", init).add("exclusive", std::int32_t { 1 }).create();

    Blackboard peer(name, SHMOpenMode::OpenExisting);

    /* type mismatch must fail before claiming the per-slot OFD lock */
    EXPECT_THROW(peer.set("exclusive", std::uint64_t { 99ULL }), std::runtime_error);
    owner.set("exclusive", std::int32_t { 10 });
    ASSERT_EQ(peer.get<std::int32_t>("exclusive"), 10);

    /* second Blackboard instance in same process gets EWOULDBLOCK on same key */
    try
    {
        peer.set("exclusive", std::int32_t { 20 });
        FAIL() << "expected EWOULDBLOCK when another instance holds the slot OFD lock";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EWOULDBLOCK);
    }

    /* releasing the slot write lock allows handoff; releaseWrite is idempotent */
    owner.releaseWrite("exclusive");
    owner.releaseWrite("exclusive");
    peer.set("exclusive", std::int32_t { 20 });
    ASSERT_EQ(owner.get<std::int32_t>("exclusive"), 20);

    try
    {
        owner.set("exclusive", std::int32_t { 30 });
        FAIL() << "expected EWOULDBLOCK after peer claimed the slot OFD lock";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EWOULDBLOCK);
    }
    peer.releaseWrite("exclusive");

    constexpr std::uint64_t kIterations = 50000ULL;
    constexpr std::size_t kReaders = 4U;

    std::atomic<bool> stop { false };
    std::atomic<std::uint64_t> torn_reads { 0ULL };
    std::atomic<std::uint64_t> ok_reads { 0ULL };
    std::atomic<std::uint64_t> non_monotonic_count { 0ULL };

    std::vector<std::thread> readers;
    readers.reserve(kReaders);
    for (std::size_t r = 0U; r < kReaders; ++r)
    {
        readers.emplace_back([&, r]() {
            const Blackboard& shared_reader = owner;
            const char* key = (r % 2U == 0U) ? "hot_a" : "hot_b";
            std::uint64_t last_count = 0ULL;
            while (!stop.load(std::memory_order_acquire))
            {
                const std::uint64_t cur_count = shared_reader.getCount(key);
                if (cur_count < last_count)
                {
                    non_monotonic_count.fetch_add(1ULL, std::memory_order_relaxed);
                }
                last_count = cur_count;

                const auto val = shared_reader.get<StampedPayload>(key);
                (void)shared_reader.isExpired(key);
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
        Blackboard tx_a(name, SHMOpenMode::OpenExisting);
        for (std::uint64_t i = 1ULL; i <= kIterations; ++i)
        {
            const std::uint64_t x = i * 3ULL + 7ULL;
            const std::uint64_t y = i * 11ULL + 13ULL;
            tx_a.set("hot_a", StampedPayload { i, x, y, i ^ x ^ y });
        }
    });

    std::thread writer_b([&]() {
        Blackboard tx_b(name, SHMOpenMode::OpenExisting);
        for (std::uint64_t i = 1ULL; i <= kIterations; ++i)
        {
            const std::uint64_t x = i * 5ULL + 17ULL;
            const std::uint64_t y = i * 19ULL + 23ULL;
            tx_b.set("hot_b", StampedPayload { i, x, y, i ^ x ^ y });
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
    EXPECT_EQ(non_monotonic_count.load(), 0ULL);
    EXPECT_GT(ok_reads.load(), 0ULL);

    const auto final_a = owner.get<StampedPayload>("hot_a");
    ASSERT_TRUE(final_a.has_value());
    EXPECT_EQ(final_a->seq, kIterations);
    EXPECT_EQ(final_a->checksum, final_a->seq ^ final_a->x ^ final_a->y);
    EXPECT_EQ(owner.getCount("hot_a"), kIterations + 1ULL);

    const auto final_b = owner.get<StampedPayload>("hot_b");
    ASSERT_TRUE(final_b.has_value());
    EXPECT_EQ(final_b->seq, kIterations);
    EXPECT_EQ(owner.getCount("hot_b"), kIterations + 1ULL);
}

TEST(BlackboardTest, CrossProcessSharingExclusivityAndNormalTeardown)
{
    const std::string root_name = "bb/" + uniqueTestName("ipc_root");
    const std::string child_name = "bb/" + uniqueTestName("ipc_child");

    int ready_pipe[2] { -1, -1 };
    int step_pipe[2] { -1, -1 };
    int release_pipe[2] { -1, -1 };
    int done_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);
    ASSERT_EQ(::pipe(step_pipe), 0);
    ASSERT_EQ(::pipe(release_pipe), 0);
    ASSERT_EQ(::pipe(done_pipe), 0);

    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0)
    {
        int exit_code = 0;
        try
        {
            (void)::close(ready_pipe[0]);
            (void)::close(step_pipe[1]);
            (void)::close(release_pipe[0]);
            (void)::close(done_pipe[1]);

            {
                Blackboard root(root_name);
                root.add("shared/counter", std::uint64_t { 100ULL })
                    .add("shared/owned_by_child", std::uint64_t { 1ULL })
                    .create();

                /* claim only shared/owned_by_child, leaving shared/counter free for parent */
                root.set("shared/owned_by_child", std::uint64_t { 2ULL });

                Blackboard child(child_name, root_name);
                child.add("counter", "shared/counter").create();

                const char ready = 'R';
                if (::write(ready_pipe[1], &ready, 1) != 1)
                {
                    exit_code = 1;
                }
                (void)::close(ready_pipe[1]);

                char sig = 0;
                if (exit_code == 0 && (::read(step_pipe[0], &sig, 1) != 1 || sig != 'S'))
                {
                    exit_code = 2;
                }
                (void)::close(step_pipe[0]);

                if (exit_code == 0)
                {
                    root.releaseWrite("shared/owned_by_child");
                    const char released = 'U';
                    if (::write(release_pipe[1], &released, 1) != 1)
                    {
                        exit_code = 3;
                    }
                }
                (void)::close(release_pipe[1]);

                if (exit_code == 0 && (::read(done_pipe[0], &sig, 1) != 1 || sig != 'D'))
                {
                    exit_code = 4;
                }
                (void)::close(done_pipe[0]);

                if (exit_code == 0)
                {
                    const auto c1 = root.get<std::uint64_t>("shared/counter");
                    const auto c2 = root.get<std::uint64_t>("shared/owned_by_child");
                    if (!c1.has_value() || *c1 != 200ULL || !c2.has_value() || *c2 != 300ULL)
                    {
                        exit_code = 5;
                    }
                }
            }
        } catch (...)
        {
            exit_code = 6;
        }
        ::_exit(exit_code);
    }

    (void)::close(ready_pipe[1]);
    (void)::close(step_pipe[0]);
    (void)::close(release_pipe[1]);
    (void)::close(done_pipe[0]);

    char sig = 0;
    ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
    (void)::close(ready_pipe[0]);
    ASSERT_EQ(sig, 'R');

    Blackboard attached_child(child_name, SHMOpenMode::OpenExisting);
    EXPECT_FALSE(attached_child.isOwner());
    EXPECT_TRUE(attached_child.hasParent());
    EXPECT_TRUE(attached_child.isSessionOk());
    ASSERT_EQ(attached_child.get<std::uint64_t>("counter"), 100ULL);
    ASSERT_EQ(attached_child.get<std::uint64_t>("shared/owned_by_child"), 2ULL);

    attached_child.set("counter", std::uint64_t { 200ULL });

    try
    {
        attached_child.set("shared/owned_by_child", std::uint64_t { 300ULL });
        FAIL() << "expected EWOULDBLOCK while child process holds slot OFD lock";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EWOULDBLOCK);
    }

    const char step = 'S';
    ASSERT_EQ(::write(step_pipe[1], &step, 1), 1);
    (void)::close(step_pipe[1]);

    ASSERT_EQ(::read(release_pipe[0], &sig, 1), 1);
    (void)::close(release_pipe[0]);
    ASSERT_EQ(sig, 'U');

    attached_child.set("shared/owned_by_child", std::uint64_t { 300ULL });

    const char done = 'D';
    ASSERT_EQ(::write(done_pipe[1], &done, 1), 1);
    (void)::close(done_pipe[1]);

    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);

    EXPECT_FALSE(attached_child.isSessionOk());
}

TEST(BlackboardTest, CrossProcessSigkillDetectionRecoveryAndWriterLockRelease)
{
    /* 1. Owner process SIGKILL: session detects loss and CreateOrRecover recovers cleanly */
    {
        const std::string name = "bb/" + uniqueTestName("ipc_kill_owner");

        int ready_pipe[2] { -1, -1 };
        ASSERT_EQ(::pipe(ready_pipe), 0);

        const pid_t pid = ::fork();
        ASSERT_GE(pid, 0);
        if (pid == 0)
        {
            try
            {
                (void)::close(ready_pipe[0]);
                Blackboard owner(name);
                owner.add("stamp", std::uint64_t { 0x1111222233334444ULL }).create();
                owner.set("stamp", std::uint64_t { 0x1111222233334445ULL });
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

        Blackboard surviving(name, SHMOpenMode::OpenExisting);
        EXPECT_FALSE(surviving.isOwner());
        EXPECT_TRUE(surviving.isSessionOk());
        ASSERT_EQ(surviving.get<std::uint64_t>("stamp"), 0x1111222233334445ULL);

        ASSERT_EQ(::kill(pid, SIGKILL), 0);
        int status = 0;
        ASSERT_EQ(::waitpid(pid, &status, 0), pid);
        ASSERT_TRUE(WIFSIGNALED(status));

        EXPECT_FALSE(surviving.isSessionOk());
        EXPECT_THROW((void)Blackboard(name, SHMOpenMode::OpenExisting), std::runtime_error);

        Blackboard recovered(name);
        recovered.add("stamp", std::uint64_t { 0x5555666677778888ULL }).create();
        EXPECT_TRUE(recovered.isOwner());
        EXPECT_TRUE(recovered.isSessionOk());
        ASSERT_EQ(recovered.get<std::uint64_t>("stamp"), 0x5555666677778888ULL);

        EXPECT_FALSE(surviving.isSessionOk());
        ASSERT_EQ(surviving.get<std::uint64_t>("stamp"), 0x1111222233334445ULL);
    }

    /* 2. Non-owner writer process SIGKILL: kernel releases slot OFD lock immediately */
    {
        const std::string name = "bb/" + uniqueTestName("ipc_kill_writer");
        Blackboard owner(name);
        owner.add("pose", std::uint64_t { 10ULL }).create();

        int ready_pipe[2] { -1, -1 };
        ASSERT_EQ(::pipe(ready_pipe), 0);

        const pid_t pid = ::fork();
        ASSERT_GE(pid, 0);
        if (pid == 0)
        {
            try
            {
                (void)::close(ready_pipe[0]);
                Blackboard writer(name, SHMOpenMode::OpenExisting);
                writer.set("pose", std::uint64_t { 20ULL });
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

        ASSERT_EQ(owner.get<std::uint64_t>("pose"), 20ULL);
        EXPECT_THROW(owner.set("pose", std::uint64_t { 30ULL }), std::system_error);

        ASSERT_EQ(::kill(pid, SIGKILL), 0);
        int status = 0;
        ASSERT_EQ(::waitpid(pid, &status, 0), pid);
        ASSERT_TRUE(WIFSIGNALED(status));

        EXPECT_TRUE(owner.isSessionOk());
        owner.set("pose", std::uint64_t { 30ULL });
        ASSERT_EQ(owner.get<std::uint64_t>("pose"), 30ULL);
        EXPECT_EQ(owner.getCount("pose"), 3ULL);
    }
}

TEST(BlackboardTest, DoubleBufferMidWriteSigkillPreservesOldSnapshotAndSelfHeals)
{
    const std::string name = "bb/" + uniqueTestName("double_buf_heal");
    Blackboard bb(name);
    bb.add("heal", std::uint64_t { 12345ULL }).create();
    ASSERT_EQ(bb.get<std::uint64_t>("heal"), 12345ULL);
    EXPECT_EQ(bb.getCount("heal"), 1ULL);

    const std::string shm_name = "bb_" + mar::comm::layout::encodeTopicSHMName(name);
    SHM<SHMType::Normal> raw(shm_name, 0U, SHMOpenMode::OpenExisting);
    std::byte* base = raw.getData();
    ASSERT_NE(base, nullptr);

    /* header_t::ctrl_slots_offset resides at byte 56; data_pool_offset resides at byte 72 */
    std::uint64_t ctrl_slots_offset = 0ULL;
    std::uint64_t data_pool_offset = 0ULL;
    std::memcpy(&ctrl_slots_offset, base + 56U, sizeof(ctrl_slots_offset));
    std::memcpy(&data_pool_offset, base + 72U, sizeof(data_pool_offset));
    ASSERT_GE(ctrl_slots_offset, Blackboard::kHeaderSize);

    auto* count_ptr = std::launder(
        reinterpret_cast<std::atomic<std::uint64_t>*>(
            base + static_cast<std::size_t>(ctrl_slots_offset) + 0U
        )
    );
    auto* slot_seq0_ptr = std::launder(
        reinterpret_cast<std::atomic<std::uint64_t>*>(
            base + static_cast<std::size_t>(ctrl_slots_offset) + 8U
        )
    );
    auto* slot_seq1_ptr = std::launder(
        reinterpret_cast<std::atomic<std::uint64_t>*>(
            base + static_cast<std::size_t>(ctrl_slots_offset) + 16U
        )
    );

    ASSERT_EQ(count_ptr->load(std::memory_order_acquire), 1ULL);
    ASSERT_EQ(slot_seq0_ptr->load(std::memory_order_acquire), 2ULL);
    ASSERT_EQ(slot_seq1_ptr->load(std::memory_order_acquire), 0ULL);

    /* simulate SIGKILL mid-write on inactive buf[1]: odd slot_seq[1] + partial payload bytes */
    slot_seq1_ptr->store(1ULL, std::memory_order_release);
    std::uint64_t garbage = 0xDEADBEEFCAFEBABEULL;
    std::memcpy(
        base + static_cast<std::size_t>(data_pool_offset) + Blackboard::kCacheLineSize,
        &garbage,
        sizeof(garbage)
    );

    /* count still points to intact buf[0], so readers continue seeing 12345 without interruption */
    ASSERT_EQ(bb.get<std::uint64_t>("heal"), 12345ULL);
    EXPECT_FALSE(bb.isExpired("heal"));

    /* next write heals odd slot_seq[1] (1 -> 3 -> 4) and advances count to 2 */
    bb.set("heal", std::uint64_t { 67890ULL });
    EXPECT_EQ(count_ptr->load(std::memory_order_acquire), 2ULL);
    EXPECT_EQ(slot_seq1_ptr->load(std::memory_order_acquire), 4ULL);
    ASSERT_EQ(bb.get<std::uint64_t>("heal"), 67890ULL);
    EXPECT_EQ(bb.getCount("heal"), 2ULL);
    EXPECT_FALSE(bb.isExpired("heal"));
}

template<typename HandleT, typename ValueT>
constexpr bool kCanHandleWrite =
    requires(HandleT& h, const ValueT& v) { h.write(v); };

template<typename HandleT>
constexpr bool kCanHandleRelease = requires(HandleT& h) { h.releaseWrite(); };

static_assert(kCanHandleWrite<Blackboard::SlotHandle<std::uint64_t>, std::uint64_t>);
static_assert(kCanHandleRelease<Blackboard::SlotHandle<std::uint64_t>>);
static_assert(!kCanHandleWrite<Blackboard::SlotHandle<const std::uint64_t>, std::uint64_t>);
static_assert(!kCanHandleRelease<Blackboard::SlotHandle<const std::uint64_t>>);

TEST(BlackboardTest, SlotHandleResolveReadWriteMetaMoveStabilityAndOfdLock)
{
    Blackboard::SlotHandle<std::uint64_t> empty_handle;
    EXPECT_FALSE(empty_handle.isValid());
    EXPECT_FALSE(static_cast<bool>(empty_handle));
    EXPECT_EQ(empty_handle.getCount(), 0ULL);
    EXPECT_EQ(empty_handle.read(), std::nullopt);
    EXPECT_EQ(empty_handle.readWithMeta(), std::nullopt);
    EXPECT_TRUE(empty_handle.isExpired());
    EXPECT_THROW((void)empty_handle.write(1ULL), std::logic_error);
    empty_handle.releaseWrite();

    const std::string parent_name = "bb/" + uniqueTestName("slot_parent");
    const std::string child_name = "bb/" + uniqueTestName("slot_child");

    Blackboard parent(parent_name);
    parent.add("seq", std::uint64_t { 10ULL }).add("nodef", NoDefaultPod(7, 2.5F));
    EXPECT_THROW((void)parent.resolve<std::uint64_t>("seq"), std::logic_error);
    parent.create();

    EXPECT_THROW((void)parent.resolve<std::uint64_t>(""), std::invalid_argument);
    EXPECT_THROW((void)parent.resolve<std::uint64_t>("missing"), std::out_of_range);
    EXPECT_THROW((void)parent.resolve<std::int32_t>("seq"), std::runtime_error);

    auto seq_handle = parent.resolve<std::uint64_t>("seq");
    auto nodef_handle = parent.resolve<NoDefaultPod>("nodef");
    ASSERT_TRUE(seq_handle.isValid());
    ASSERT_TRUE(nodef_handle.isValid());

    const Blackboard& const_parent = parent;
    Blackboard::SlotHandle<const std::uint64_t> const_from_mut = seq_handle;
    auto const_resolved = const_parent.resolve<std::uint64_t>("seq");
    ASSERT_TRUE(const_from_mut.isValid());
    ASSERT_TRUE(const_resolved.isValid());

    const auto init_snap = seq_handle.readWithMeta();
    ASSERT_TRUE(init_snap.has_value());
    EXPECT_EQ(init_snap->value, 10ULL);
    EXPECT_EQ(init_snap->count, 1ULL);
    EXPECT_EQ(init_snap->expiration_ns, Duration::max().nanoseconds());

    const auto nodef_snap = nodef_handle.readWithMeta();
    ASSERT_TRUE(nodef_snap.has_value());
    EXPECT_EQ(nodef_snap->value, NoDefaultPod(7, 2.5F));
    EXPECT_EQ(nodef_snap->count, 1ULL);

    Blackboard child(child_name, parent_name);
    child.add("seq_alias", "seq").create();
    auto alias_handle = child.resolve<std::uint64_t>("seq_alias");
    ASSERT_TRUE(alias_handle.isValid());

    const MonotonicTimePoint t0 = MonotonicTimePoint::now();
    const Duration ttl = Duration::fromMilliseconds(50);
    const std::uint64_t new_count = seq_handle.write(42ULL, ttl, t0);
    EXPECT_EQ(new_count, 2ULL);
    EXPECT_EQ(const_resolved.getCount(), 2ULL);

    const auto fresh_snap = alias_handle.readWithMeta(t0 + Duration::fromMilliseconds(10));
    ASSERT_TRUE(fresh_snap.has_value());
    EXPECT_EQ(fresh_snap->value, 42ULL);
    EXPECT_EQ(fresh_snap->count, 2ULL);
    EXPECT_EQ(fresh_snap->timestamp_ns, t0.nanoseconds());
    EXPECT_EQ(fresh_snap->expiration_ns, ttl.nanoseconds());
    EXPECT_FALSE(alias_handle.isExpired(t0 + Duration::fromMilliseconds(10)));

    EXPECT_EQ(alias_handle.read(t0 + Duration::fromMilliseconds(60)), std::nullopt);
    EXPECT_TRUE(alias_handle.isExpired(t0 + Duration::fromMilliseconds(60)));

    EXPECT_THROW((void)alias_handle.write(99ULL), std::system_error);
    seq_handle.releaseWrite();
    EXPECT_EQ(alias_handle.write(99ULL, Duration::max(), t0), 3ULL);
    EXPECT_EQ(const_from_mut.read(t0), 99ULL);
    alias_handle.releaseWrite();

    Blackboard moved_parent = std::move(parent);
    EXPECT_THROW((void)parent.resolve<std::uint64_t>("seq"), std::logic_error);
    EXPECT_EQ(seq_handle.write(123ULL, Duration::max(), t0), 4ULL);
    EXPECT_EQ(const_resolved.read(t0), 123ULL);
    EXPECT_EQ(moved_parent.get<std::uint64_t>("seq", t0), 123ULL);
}

TEST(BlackboardTest, MoveAssignmentAndSelfMoveSafety)
{
    /* 1. Move-assign staged schema onto another staged schema */
    {
        const std::string name_a = "bb/" + uniqueTestName("move_assign_stage_a");
        const std::string name_b = "bb/" + uniqueTestName("move_assign_stage_b");
        Blackboard dst(name_a);
        dst.add("a", std::int32_t { 1 });

        Blackboard src(name_b);
        src.add("b", std::int32_t { 2 });

        dst = std::move(src);
        EXPECT_EQ(dst.getName(), name_b);
        EXPECT_TRUE(src.getName().empty());
        EXPECT_THROW((void)src.add("c", std::int32_t { 3 }), std::logic_error);

        dst.create();
        EXPECT_TRUE(dst.isOwner());
        EXPECT_TRUE(dst.isSessionOk());
        EXPECT_FALSE(dst.has("a"));
        ASSERT_EQ(dst.get<std::int32_t>("b"), 2);
    }

    /* 2. Move-assign active owner onto active owner, then active reader onto active owner */
    {
        const std::string name1 = "bb/" + uniqueTestName("move_assign_owner1");
        const std::string name2 = "bb/" + uniqueTestName("move_assign_owner2");
        const std::string name3 = "bb/" + uniqueTestName("move_assign_owner3");

        Blackboard owner1(name1);
        owner1.add("v1", std::int32_t { 11 }).create();
        Blackboard observer1(name1, SHMOpenMode::OpenExisting);
        EXPECT_TRUE(observer1.isSessionOk());

        Blackboard owner2(name2);
        owner2.add("v2", std::int32_t { 22 }).create();

        owner1 = std::move(owner2);
        EXPECT_FALSE(observer1.isSessionOk());
        EXPECT_TRUE(owner1.isOwner());
        EXPECT_TRUE(owner1.isSessionOk());
        EXPECT_EQ(owner1.getName(), name2);
        ASSERT_EQ(owner1.get<std::int32_t>("v2"), 22);
        owner1.set("v2", std::int32_t { 33 });
        ASSERT_EQ(owner1.get<std::int32_t>("v2"), 33);

        EXPECT_FALSE(owner2.isOwner());
        EXPECT_FALSE(owner2.isSessionOk());
        EXPECT_TRUE(owner2.getName().empty());

        Blackboard reader2(name2, SHMOpenMode::OpenExisting);
        Blackboard owner3(name3);
        owner3.add("v3", std::int32_t { 44 }).create();

        owner3 = std::move(reader2);
        EXPECT_FALSE(owner3.isOwner());
        EXPECT_TRUE(owner3.isSessionOk());
        EXPECT_EQ(owner3.getName(), name2);
        ASSERT_EQ(owner3.get<std::int32_t>("v2"), 33);
        EXPECT_FALSE(reader2.isSessionOk());
        EXPECT_TRUE(reader2.getName().empty());

        /* self move-assignment on active owner and on staged schema */
        moveAssignBlackboard(owner1, owner1);
        EXPECT_TRUE(owner1.isOwner());
        EXPECT_TRUE(owner1.isSessionOk());
        ASSERT_EQ(owner1.get<std::int32_t>("v2"), 33);
        owner1.set("v2", std::int32_t { 55 });
        ASSERT_EQ(owner3.get<std::int32_t>("v2"), 55);

        const std::string self_stage_name = "bb/" + uniqueTestName("move_assign_self_stage");
        Blackboard self_staged(self_stage_name);
        self_staged.add("x", std::int32_t { 7 });
        moveAssignBlackboard(self_staged, self_staged);
        EXPECT_EQ(self_staged.getName(), self_stage_name);
        self_staged.add("y", std::int32_t { 8 }).create();
        ASSERT_EQ(self_staged.get<std::int32_t>("x"), 7);
        ASSERT_EQ(self_staged.get<std::int32_t>("y"), 8);
    }
}

TEST(BlackboardTest, SchemaAttachConstResolveAndExpirationEdgeCases)
{
    const std::string root_name = "bb/" + uniqueTestName("edge_root");
    const std::string child_name = "bb/" + uniqueTestName("edge_child");

    std::optional<Blackboard> root;
    root.emplace(root_name);
    const Blackboard& const_staged_root = *root;
    EXPECT_THROW((void)const_staged_root.resolve<std::uint64_t>("k1"), std::logic_error);

    root->add("k1", std::uint64_t { 10ULL }).add("k2", std::int32_t { 20 }).create();

    /* 3-arg attaching constructor validation and standalone-root parent mismatch */
    EXPECT_THROW((void)Blackboard(child_name, "", SHMOpenMode::OpenExisting), std::invalid_argument);
    EXPECT_THROW(
        (void)Blackboard(child_name, child_name, SHMOpenMode::OpenExisting),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)Blackboard(child_name, "/bad_parent", SHMOpenMode::OpenExisting),
        std::invalid_argument
    );
    expectRuntimeErrorContains(
        [&]() { (void)Blackboard(root_name, child_name, SHMOpenMode::OpenExisting); },
        "parent does not match"
    );

    /* alias add() duplicate key and post-create / joiner / moved-from logic_error */
    Blackboard child(child_name, root_name);
    child.add("local_k", std::int32_t { 1 });
    EXPECT_THROW((void)child.add("local_k", "k1"), std::invalid_argument);
    child.add("alias_k1", "k1");
    EXPECT_THROW((void)child.add("alias_k1", "k2"), std::invalid_argument);
    EXPECT_THROW((void)child.add("alias_k1", std::int32_t { 2 }), std::invalid_argument);
    child.create();

    EXPECT_THROW((void)child.add("late_alias", "k2"), std::logic_error);

    Blackboard joiner(child_name, SHMOpenMode::OpenExisting);
    EXPECT_THROW((void)joiner.add("late_alias", "k2"), std::logic_error);
    Blackboard moved_joiner = std::move(joiner);
    EXPECT_THROW((void)joiner.add("late_alias", "k2"), std::logic_error);
    EXPECT_TRUE(moved_joiner.isSessionOk());

    /* const Blackboard::resolve error paths and invalid/valid SlotHandle<const T> API */
    const Blackboard& const_root = *root;
    EXPECT_THROW((void)const_root.resolve<std::uint64_t>(""), std::invalid_argument);
    EXPECT_THROW((void)const_root.resolve<std::uint64_t>("missing"), std::out_of_range);
    EXPECT_THROW((void)const_root.resolve<std::int32_t>("k1"), std::runtime_error);

    Blackboard::SlotHandle<const std::uint64_t> empty_const_handle;
    EXPECT_FALSE(empty_const_handle.isValid());
    EXPECT_FALSE(static_cast<bool>(empty_const_handle));
    EXPECT_EQ(empty_const_handle.getCount(), 0ULL);
    EXPECT_EQ(empty_const_handle.read(), std::nullopt);
    EXPECT_EQ(empty_const_handle.readWithMeta(), std::nullopt);
    EXPECT_TRUE(empty_const_handle.isExpired());

    Blackboard::SlotHandle<NoDefaultPod> empty_nodef_handle;
    EXPECT_FALSE(empty_nodef_handle.isValid());
    EXPECT_EQ(empty_nodef_handle.readWithMeta(), std::nullopt);

    auto const_k1 = const_root.resolve<std::uint64_t>("k1");
    ASSERT_TRUE(const_k1.isValid());
    EXPECT_TRUE(static_cast<bool>(const_k1));
    EXPECT_EQ(const_k1.getCount(), 1ULL);
    EXPECT_EQ(const_k1.read(), 10ULL);
    const auto const_snap = const_k1.readWithMeta();
    ASSERT_TRUE(const_snap.has_value());
    EXPECT_EQ(const_snap->value, 10ULL);
    EXPECT_FALSE(const_k1.isExpired());

    /* exact TTL expiration boundary (elapsed == expiration_ns) across alias chain */
    auto mut_k1 = root->resolve<std::uint64_t>("k1");
    const MonotonicTimePoint t0 = MonotonicTimePoint::now();
    const Duration ttl = Duration::fromMilliseconds(100);
    EXPECT_EQ(mut_k1.write(42ULL, ttl, t0), 2ULL);

    EXPECT_FALSE(child.isExpired("alias_k1", t0 + Duration::fromMilliseconds(99)));
    EXPECT_EQ(child.get<std::uint64_t>("alias_k1", t0 + Duration::fromMilliseconds(99)), 42ULL);
    EXPECT_TRUE(child.isExpired("alias_k1", t0 + ttl));
    EXPECT_EQ(child.get<std::uint64_t>("alias_k1", t0 + ttl), std::nullopt);
    EXPECT_TRUE(const_k1.isExpired(t0 + ttl));
    EXPECT_EQ(const_k1.readWithMeta(t0 + ttl), std::nullopt);

    /* closing parent invalidates child.isSessionOk() even while child remains active owner */
    EXPECT_TRUE(child.isSessionOk());
    root.reset();
    EXPECT_TRUE(child.isOwner());
    EXPECT_FALSE(child.isSessionOk());
}

TEST(BlackboardTest, CorruptedHeaderValidationAndCyclicHierarchy)
{
    /* 1. Segment smaller than Blackboard::kHeaderSize */
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_tiny"),
        64U,
        false,
        "smaller than header",
        [](std::byte*) {}
    );

    /* 2. Uninitialized (zero) magic and wrong non-zero magic */
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_zero_magic"),
        512U,
        true,
        "header magic not initialized",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.magic = 0ULL;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_bad_magic"),
        512U,
        true,
        "header magic not initialized",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.magic = 0xDEADBEEF12345678ULL;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );

    /* 3. Closed bb_state (with owner lock held) and missing owner OFD lock */
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_closed_state"),
        512U,
        true,
        "inactive or closed",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.bb_state = static_cast<std::uint32_t>(BBState::Closed);
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_no_owner_lock"),
        512U,
        false,
        "inactive or closed",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );

    /* 4. Pool byte budget not 64-byte aligned */
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_unaligned_key_pool"),
        512U,
        true,
        "not 64-byte aligned",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.key_pool_bytes = 63U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_unaligned_data_pool"),
        512U,
        true,
        "not 64-byte aligned",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.data_pool_bytes = 65U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );

    /* 5. Invalid geometry recorded in header */
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_zero_entry"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.entry_count = 0U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_huge_entry"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.entry_count = 0x80000000U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_slot_gt_entry"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.entry_count = 1U;
            hdr.slot_count = 2U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_nonpow2_bucket"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.bucket_count = 3U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_bucket_one"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.bucket_count = 1U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_bucket_too_small"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.entry_count = 2U;
            hdr.slot_count = 1U;
            hdr.bucket_count = 2U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_zero_key_pool"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.key_pool_bytes = 0U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_zero_slot_nonzero_data"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.slot_count = 0U;
            hdr.data_pool_bytes = 128U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_geom_nonzero_slot_zero_data"),
        512U,
        true,
        "invalid geometry",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.slot_count = 1U;
            hdr.data_pool_bytes = 0U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );

    /* 6. Layout offset and total size mismatches (every checked header offset + short mapping) */
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_off_buckets"),
        512U,
        true,
        "layout offset or size mismatch",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.buckets_offset += 64U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_off_entries"),
        512U,
        true,
        "layout offset or size mismatch",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.entries_offset += 64U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_off_ctrl"),
        512U,
        true,
        "layout offset or size mismatch",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.ctrl_slots_offset += 64U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_off_key_pool"),
        512U,
        true,
        "layout offset or size mismatch",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.key_pool_offset += 64U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_off_data_pool"),
        512U,
        true,
        "layout offset or size mismatch",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.data_pool_offset += 64U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_off_total_bytes"),
        512U,
        true,
        "layout offset or size mismatch",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.total_bytes += 64U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_short_mapped_size"),
        448U,
        true,
        "layout offset or size mismatch",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );

    /* 7. Parent name range out of key_pool bounds */
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_parent_off_oob"),
        512U,
        true,
        "out of key_pool bounds",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.parent_name_offset = hdr.key_pool_bytes + 1U;
            hdr.parent_name_len = 0U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_parent_len_oob"),
        512U,
        true,
        "out of key_pool bounds",
        [](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            hdr.parent_name_offset = 32U;
            hdr.parent_name_len = 33U;
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );

    /* 8. Cyclic parent hierarchy: self-cycle A -> A and mutual cycle A -> B -> A */
    {
        const std::string self_name = "bb/" + uniqueTestName("cycle_self");
        const std::uint32_t kp_bytes = static_cast<std::uint32_t>(
            mar::utils::alignUp(self_name.size(), Blackboard::kCacheLineSize)
        );
        RawHeaderLayout hdr = makeValidRawHeader(1U, 1U, 2U, kp_bytes, 128U);
        hdr.parent_name_offset = 0U;
        hdr.parent_name_len = static_cast<std::uint32_t>(self_name.size());

        SHM<SHMType::Normal> raw(
            encodeBbShmName(self_name),
            static_cast<std::size_t>(hdr.total_bytes),
            SHMOpenMode::CreateExclusive
        );
        std::byte* base = raw.getData();
        ASSERT_NE(base, nullptr);
        std::memset(base, 0, static_cast<std::size_t>(hdr.total_bytes));
        ASSERT_TRUE(raw.tryLockRange(Blackboard::kHeaderSize - 1U, 1U));
        std::memcpy(base + static_cast<std::size_t>(hdr.key_pool_offset), self_name.data(), self_name.size());
        std::memcpy(base, &hdr, sizeof(hdr));

        expectRuntimeErrorContains(
            [&]() { (void)Blackboard(self_name, SHMOpenMode::OpenExisting); },
            "cyclic parent hierarchy"
        );
    }
    {
        const std::string name_a = "bb/" + uniqueTestName("cycle_a");
        const std::string name_b = "bb/" + uniqueTestName("cycle_b");
        const std::uint32_t kp_bytes = static_cast<std::uint32_t>(mar::utils::alignUp(
            std::max(name_a.size(), name_b.size()),
            Blackboard::kCacheLineSize
        ));

        RawHeaderLayout hdr_a = makeValidRawHeader(1U, 1U, 2U, kp_bytes, 128U);
        hdr_a.parent_name_offset = 0U;
        hdr_a.parent_name_len = static_cast<std::uint32_t>(name_b.size());

        RawHeaderLayout hdr_b = makeValidRawHeader(1U, 1U, 2U, kp_bytes, 128U);
        hdr_b.parent_name_offset = 0U;
        hdr_b.parent_name_len = static_cast<std::uint32_t>(name_a.size());

        SHM<SHMType::Normal> raw_a(
            encodeBbShmName(name_a),
            static_cast<std::size_t>(hdr_a.total_bytes),
            SHMOpenMode::CreateExclusive
        );
        SHM<SHMType::Normal> raw_b(
            encodeBbShmName(name_b),
            static_cast<std::size_t>(hdr_b.total_bytes),
            SHMOpenMode::CreateExclusive
        );
        std::memset(raw_a.getData(), 0, static_cast<std::size_t>(hdr_a.total_bytes));
        std::memset(raw_b.getData(), 0, static_cast<std::size_t>(hdr_b.total_bytes));
        ASSERT_TRUE(raw_a.tryLockRange(Blackboard::kHeaderSize - 1U, 1U));
        ASSERT_TRUE(raw_b.tryLockRange(Blackboard::kHeaderSize - 1U, 1U));

        std::memcpy(
            raw_a.getData() + static_cast<std::size_t>(hdr_a.key_pool_offset),
            name_b.data(),
            name_b.size()
        );
        std::memcpy(raw_a.getData(), &hdr_a, sizeof(hdr_a));

        std::memcpy(
            raw_b.getData() + static_cast<std::size_t>(hdr_b.key_pool_offset),
            name_a.data(),
            name_a.size()
        );
        std::memcpy(raw_b.getData(), &hdr_b, sizeof(hdr_b));

        expectRuntimeErrorContains(
            [&]() { (void)Blackboard(name_a, SHMOpenMode::OpenExisting); },
            "cyclic parent hierarchy"
        );

        Blackboard child_of_cycle("bb/" + uniqueTestName("cycle_child"), name_a);
        child_of_cycle.add("x", std::int32_t { 1 });
        expectRuntimeErrorContains([&]() { child_of_cycle.create(); }, "cyclic parent hierarchy");
    }
}

TEST(BlackboardTest, HashCollisionProbingAndCorruptedEntrySlotMetadata)
{
    /* 1. Deterministic hash-bucket collision exercising linear probing on create() and findEntry() */
    {
        std::array<std::vector<std::string>, 4U> by_bucket;
        for (std::size_t i = 0U; i < 64U; ++i)
        {
            std::string candidate = "probe_key_" + std::to_string(i);
            const std::size_t slot =
                static_cast<std::size_t>(mar::comm::layout::fnv1a64(candidate) & 3ULL);
            by_bucket[slot].push_back(std::move(candidate));
        }

        const std::vector<std::string>* colliding = nullptr;
        for (const auto& group: by_bucket)
        {
            if (group.size() >= 3U)
            {
                colliding = &group;
                break;
            }
        }
        ASSERT_NE(colliding, nullptr);

        const std::string& k_a = (*colliding)[0];
        const std::string& k_b = (*colliding)[1];
        const std::string& k_miss = (*colliding)[2];

        const std::string name = "bb/" + uniqueTestName("hash_probe");
        Blackboard bb(name);
        bb.add(k_a, std::int32_t { 101 }).add(k_b, std::int32_t { 202 }).create();

        ASSERT_EQ(bb.get<std::int32_t>(k_a), 101);
        ASSERT_EQ(bb.get<std::int32_t>(k_b), 202);
        EXPECT_FALSE(bb.has(k_miss));
        EXPECT_EQ(bb.get<std::int32_t>(k_miss), std::nullopt);
    }

    /* 2. Corrupted entry_t metadata, key_pool/bucket probing, alias target bounds, and ctrl_slot_t */
    const std::string name = "bb/" + uniqueTestName("corrupt_meta");
    Blackboard bb(name);
    bb.add("val", std::uint64_t { 777ULL }).create();
    auto pre_handle = bb.resolve<std::uint64_t>("val");
    ASSERT_TRUE(pre_handle.isValid());

    SHM<SHMType::Normal> raw(encodeBbShmName(name), 0U, SHMOpenMode::OpenExisting);
    std::byte* base = raw.getData();
    ASSERT_NE(base, nullptr);

    RawHeaderLayout hdr {};
    std::memcpy(&hdr, base, sizeof(hdr));
    ASSERT_EQ(hdr.entry_count, 1U);
    ASSERT_EQ(hdr.slot_count, 1U);

    RawEntryLayout orig_entry {};
    std::memcpy(&orig_entry, base + static_cast<std::size_t>(hdr.entries_offset), sizeof(orig_entry));

    auto write_entry = [&](const RawEntryLayout& e) {
        std::memcpy(base + static_cast<std::size_t>(hdr.entries_offset), &e, sizeof(e));
    };

    /* 2a. isSlotValid: invalid entry type (neither LocalData nor ParentLink) */
    {
        RawEntryLayout bad = orig_entry;
        bad.type = 99U;
        write_entry(bad);

        EXPECT_FALSE(bb.has("val"));
        EXPECT_EQ(bb.getCount("val"), 0ULL);
        EXPECT_EQ(bb.get<std::uint64_t>("val"), std::nullopt);
        EXPECT_TRUE(bb.isExpired("val"));
        /* Pre-resolved SlotHandle caches validated stride/index at resolve() time to bypass entry_ */
        EXPECT_EQ(pre_handle.read(), 777ULL);
        std::uint64_t cached_count = 0ULL;
        EXPECT_EQ(pre_handle.readIfChanged(cached_count), 777ULL);
        EXPECT_EQ(cached_count, 1ULL);
        EXPECT_EQ(pre_handle.readIfChanged(cached_count), std::nullopt);

        expectRuntimeErrorContains(
            [&]() { (void)bb.resolve<std::uint64_t>("val"); },
            "metadata out of bounds"
        );
        expectRuntimeErrorContains(
            [&]() { (void)std::as_const(bb).resolve<std::uint64_t>("val"); },
            "metadata out of bounds"
        );
        expectRuntimeErrorContains([&]() { bb.set("val", 1ULL); }, "metadata out of bounds");
        expectRuntimeErrorContains([&]() { bb.releaseWrite("val"); }, "metadata out of bounds");

        Blackboard bad_alias_child("bb/" + uniqueTestName("bad_parent_slot"), name);
        bad_alias_child.add("a", "val");
        EXPECT_THROW(bad_alias_child.create(), std::out_of_range);

        write_entry(orig_entry);
    }

    /* 2b. isSlotValid: slot_index, slot_stride, and data_pool bounds */
    {
        RawEntryLayout bad = orig_entry;
        bad.slot_index = hdr.slot_count;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        bad = orig_entry;
        bad.slot_stride = 0U;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        bad = orig_entry;
        bad.slot_stride = 32U;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        bad = orig_entry;
        bad.value_size = orig_entry.slot_stride + 64U;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        bad = orig_entry;
        bad.value_offset = hdr.data_pool_bytes + 64U;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        bad = orig_entry;
        bad.value_offset = hdr.data_pool_bytes - orig_entry.slot_stride;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        write_entry(orig_entry);
    }

    /* 2c. slot_view_t::check: value_size and value_align mismatch with matching type_id */
    {
        RawEntryLayout bad = orig_entry;
        bad.value_size = 4U;
        write_entry(bad);
        EXPECT_EQ(bb.get<std::uint64_t>("val"), std::nullopt);
        expectRuntimeErrorContains(
            [&]() { (void)bb.resolve<std::uint64_t>("val"); },
            "type mismatch"
        );
        expectRuntimeErrorContains(
            [&]() { (void)std::as_const(bb).resolve<std::uint64_t>("val"); },
            "type mismatch"
        );

        bad = orig_entry;
        bad.value_align = 4U;
        write_entry(bad);
        EXPECT_EQ(bb.get<std::uint64_t>("val"), std::nullopt);
        expectRuntimeErrorContains(
            [&]() { (void)bb.resolve<std::uint64_t>("val"); },
            "type mismatch"
        );

        write_entry(orig_entry);
    }

    /* 2d. findEntry: key_len mismatch, key_offset/key_len bounds, memcmp mismatch, full-table scan */
    {
        RawEntryLayout bad = orig_entry;
        bad.key_len = orig_entry.key_len - 1U;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        bad = orig_entry;
        bad.key_offset = hdr.key_pool_bytes + 1U;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        bad = orig_entry;
        bad.key_offset = hdr.key_pool_bytes - 1U;
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));

        write_entry(orig_entry);

        std::byte* key_byte =
            base + static_cast<std::size_t>(hdr.key_pool_offset) + orig_entry.key_offset;
        const std::byte saved_ch = *key_byte;
        *key_byte = static_cast<std::byte>('X');
        EXPECT_FALSE(bb.has("val"));
        *key_byte = saved_ch;

        std::vector<std::uint32_t> saved_buckets(hdr.bucket_count);
        std::memcpy(
            saved_buckets.data(),
            base + static_cast<std::size_t>(hdr.buckets_offset),
            saved_buckets.size() * sizeof(std::uint32_t)
        );
        std::vector<std::uint32_t> full_bad_buckets(hdr.bucket_count, hdr.entry_count);
        std::memcpy(
            base + static_cast<std::size_t>(hdr.buckets_offset),
            full_bad_buckets.data(),
            full_bad_buckets.size() * sizeof(std::uint32_t)
        );
        EXPECT_FALSE(bb.has("val"));
        std::memcpy(
            base + static_cast<std::size_t>(hdr.buckets_offset),
            saved_buckets.data(),
            saved_buckets.size() * sizeof(std::uint32_t)
        );
    }

    /* 2e. ParentLink aliasTargetView bounds and empty target */
    {
        const std::string child_name = "bb/" + uniqueTestName("corrupt_alias");
        Blackboard child(child_name, name);
        child.add("a", "val").create();

        SHM<SHMType::Normal> child_raw(encodeBbShmName(child_name), 0U, SHMOpenMode::OpenExisting);
        std::byte* child_base = child_raw.getData();
        ASSERT_NE(child_base, nullptr);

        RawHeaderLayout child_hdr {};
        std::memcpy(&child_hdr, child_base, sizeof(child_hdr));
        RawEntryLayout orig_alias {};
        std::memcpy(
            &orig_alias,
            child_base + static_cast<std::size_t>(child_hdr.entries_offset),
            sizeof(orig_alias)
        );

        auto write_alias = [&](const RawEntryLayout& e) {
            std::memcpy(
                child_base + static_cast<std::size_t>(child_hdr.entries_offset),
                &e,
                sizeof(e)
            );
        };

        RawEntryLayout bad = orig_alias;
        bad.value_offset = child_hdr.key_pool_bytes + 1U;
        write_alias(bad);
        EXPECT_FALSE(child.has("a"));

        bad = orig_alias;
        bad.value_offset = child_hdr.key_pool_bytes - 1U;
        bad.value_size = 4U;
        write_alias(bad);
        EXPECT_FALSE(child.has("a"));

        bad = orig_alias;
        bad.value_offset = 0U;
        bad.value_size = 0U;
        write_alias(bad);
        EXPECT_FALSE(child.has("a"));

        write_alias(orig_alias);
        ASSERT_EQ(child.get<std::uint64_t>("a"), 777ULL);
    }

    /* 2f. ctrl_slot_t seqlock edge states: count == 0, slot_seq == 0, and odd slot_seq */
    {
        auto* count_ptr = std::launder(
            reinterpret_cast<std::atomic<std::uint64_t>*>(
                base + static_cast<std::size_t>(hdr.ctrl_slots_offset) + 0U
            )
        );
        auto* seq0_ptr = std::launder(
            reinterpret_cast<std::atomic<std::uint64_t>*>(
                base + static_cast<std::size_t>(hdr.ctrl_slots_offset) + 8U
            )
        );

        count_ptr->store(0ULL, std::memory_order_release);
        EXPECT_TRUE(bb.isExpired("val"));
        EXPECT_EQ(bb.get<std::uint64_t>("val"), std::nullopt);
        EXPECT_TRUE(pre_handle.isExpired());
        EXPECT_EQ(pre_handle.read(), std::nullopt);
        std::uint64_t handle_count = 0ULL;
        EXPECT_EQ(pre_handle.readIfChanged(handle_count), std::nullopt);
        EXPECT_EQ(handle_count, 0ULL);

        count_ptr->store(1ULL, std::memory_order_release);
        seq0_ptr->store(0ULL, std::memory_order_release);
        EXPECT_TRUE(bb.isExpired("val"));
        EXPECT_EQ(bb.get<std::uint64_t>("val"), std::nullopt);
        EXPECT_TRUE(pre_handle.isExpired());
        EXPECT_EQ(pre_handle.read(), std::nullopt);
        EXPECT_EQ(pre_handle.readIfChanged(handle_count), std::nullopt);
        EXPECT_EQ(handle_count, 0ULL);

        seq0_ptr->store(3ULL, std::memory_order_release);
        EXPECT_TRUE(bb.isExpired("val"));
        EXPECT_EQ(bb.get<std::uint64_t>("val"), std::nullopt);
        EXPECT_TRUE(pre_handle.isExpired());
        EXPECT_EQ(pre_handle.read(), std::nullopt);
        EXPECT_EQ(pre_handle.readIfChanged(handle_count), std::nullopt);
        EXPECT_EQ(handle_count, 0ULL);

        seq0_ptr->store(2ULL, std::memory_order_release);
        EXPECT_FALSE(bb.isExpired("val"));
        ASSERT_EQ(bb.get<std::uint64_t>("val"), 777ULL);
        EXPECT_FALSE(pre_handle.isExpired());
        ASSERT_EQ(pre_handle.read(), 777ULL);
        ASSERT_EQ(pre_handle.readIfChanged(handle_count), 777ULL);
        EXPECT_EQ(handle_count, 1ULL);
    }
}

TEST(BlackboardTest, LazyClockOverloadsAndNonExpiringSlots)
{
    const std::string name = "bb/" + uniqueTestName("lazy_clock");
    Blackboard bb(name);
    bb.add("forever", std::uint64_t { 11ULL }, Duration::max())
        .add("zero_ttl", std::uint64_t { 22ULL }, Duration::zero())
        .add("finite", std::uint64_t { 33ULL }, Duration::fromSeconds(10))
        .create();

    auto h_forever = bb.resolve<std::uint64_t>("forever");
    auto h_zero = bb.resolve<std::uint64_t>("zero_ttl");
    auto h_finite = bb.resolve<std::uint64_t>("finite");

    const MonotonicTimePoint far_future = MonotonicTimePoint() + Duration::max();
    const MonotonicTimePoint epoch_zero {};

    /* Non-expiring Duration::max() slots succeed on both no-arg and extreme explicit timestamps */
    EXPECT_FALSE(bb.isExpired("forever"));
    EXPECT_FALSE(bb.isExpired("forever", far_future));
    EXPECT_FALSE(h_forever.isExpired());
    EXPECT_FALSE(h_forever.isExpired(far_future));
    EXPECT_EQ(bb.get<std::uint64_t>("forever"), 11ULL);
    EXPECT_EQ(bb.get<std::uint64_t>("forever", far_future), 11ULL);
    EXPECT_EQ(h_forever.read(), 11ULL);
    EXPECT_EQ(h_forever.read(far_future), 11ULL);

    const auto forever_meta = h_forever.readWithMeta();
    ASSERT_TRUE(forever_meta.has_value());
    EXPECT_EQ(forever_meta->value, 11ULL);
    EXPECT_EQ(forever_meta->count, 1ULL);
    EXPECT_EQ(forever_meta->expiration_ns, Duration::max().nanoseconds());

    const auto forever_meta_explicit = h_forever.readWithMeta(far_future);
    ASSERT_TRUE(forever_meta_explicit.has_value());
    EXPECT_EQ(forever_meta_explicit->value, 11ULL);

    /* Zero-TTL slots always report expired without consulting or trusting any clock reading */
    EXPECT_TRUE(bb.isExpired("zero_ttl"));
    EXPECT_TRUE(bb.isExpired("zero_ttl", epoch_zero));
    EXPECT_TRUE(h_zero.isExpired());
    EXPECT_TRUE(h_zero.isExpired(epoch_zero));
    EXPECT_EQ(bb.get<std::uint64_t>("zero_ttl"), std::nullopt);
    EXPECT_EQ(bb.get<std::uint64_t>("zero_ttl", epoch_zero), std::nullopt);
    EXPECT_EQ(h_zero.read(), std::nullopt);
    EXPECT_EQ(h_zero.read(epoch_zero), std::nullopt);
    EXPECT_EQ(h_zero.readWithMeta(), std::nullopt);
    EXPECT_EQ(h_zero.readWithMeta(epoch_zero), std::nullopt);

    /* Finite-TTL slots evaluate live clock on no-arg overloads and explicit timestamps accurately */
    EXPECT_FALSE(bb.isExpired("finite"));
    EXPECT_FALSE(h_finite.isExpired());
    EXPECT_EQ(bb.get<std::uint64_t>("finite"), 33ULL);
    EXPECT_EQ(h_finite.read(), 33ULL);

    const auto finite_meta = h_finite.readWithMeta();
    ASSERT_TRUE(finite_meta.has_value());
    EXPECT_EQ(finite_meta->value, 33ULL);
    const MonotonicTimePoint exact_deadline = MonotonicTimePoint()
        + Duration::fromNanoseconds(finite_meta->timestamp_ns + finite_meta->expiration_ns);
    const MonotonicTimePoint before_deadline = exact_deadline - Duration::fromNanoseconds(1LL);

    EXPECT_FALSE(bb.isExpired("finite", before_deadline));
    EXPECT_FALSE(h_finite.isExpired(before_deadline));
    EXPECT_EQ(bb.get<std::uint64_t>("finite", before_deadline), 33ULL);
    EXPECT_EQ(h_finite.read(before_deadline), 33ULL);

    EXPECT_TRUE(bb.isExpired("finite", exact_deadline));
    EXPECT_TRUE(h_finite.isExpired(exact_deadline));
    EXPECT_EQ(bb.get<std::uint64_t>("finite", exact_deadline), std::nullopt);
    EXPECT_EQ(h_finite.read(exact_deadline), std::nullopt);
    EXPECT_EQ(h_finite.readWithMeta(exact_deadline), std::nullopt);
}

TEST(BlackboardTest, SlotHandleReadIfChangedFastPathAndConcurrency)
{
    /* 1. Unbound default-constructed SlotHandle leaves last_count untouched */
    {
        Blackboard::SlotHandle<std::uint64_t> empty_handle;
        EXPECT_FALSE(empty_handle.isValid());
        std::uint64_t last_count = 42ULL;
        EXPECT_EQ(empty_handle.readIfChanged(last_count), std::nullopt);
        EXPECT_EQ(last_count, 42ULL);
        EXPECT_EQ(empty_handle.readIfChanged(last_count, MonotonicTimePoint::now()), std::nullopt);
        EXPECT_EQ(last_count, 42ULL);
    }

    /* 2. Initial read, unchanged short-circuit, sequential writes, const conversion, alias, NoDefaultPod */
    const std::string parent_name = "bb/" + uniqueTestName("ric_parent");
    const std::string child_name = "bb/" + uniqueTestName("ric_child");

    Blackboard parent(parent_name);
    parent.add("gain", std::uint64_t { 100ULL })
        .add("nodef", NoDefaultPod { 7, 1.5F })
        .add("ttl_val", std::uint64_t { 500ULL }, Duration::fromSeconds(5))
        .create();

    Blackboard child(child_name, parent_name);
    child.add("gain_alias", "gain").create();

    auto h_gain = parent.resolve<std::uint64_t>("gain");
    const Blackboard::SlotHandle<const std::uint64_t> h_gain_const = h_gain;
    const auto h_alias = std::as_const(child).resolve<std::uint64_t>("gain_alias");
    auto h_nodef = parent.resolve<NoDefaultPod>("nodef");
    auto h_ttl = parent.resolve<std::uint64_t>("ttl_val");

    std::uint64_t count_a = 0ULL;
    const auto v1 = h_gain_const.readIfChanged(count_a);
    ASSERT_TRUE(v1.has_value());
    EXPECT_EQ(*v1, 100ULL);
    EXPECT_EQ(count_a, 1ULL);

    /* Unchanged count short-circuits cleanly */
    EXPECT_EQ(h_gain_const.readIfChanged(count_a), std::nullopt);
    EXPECT_EQ(count_a, 1ULL);

    /* Alias handle tracks the exact same underlying slot count */
    std::uint64_t alias_count = 0ULL;
    ASSERT_EQ(h_alias.readIfChanged(alias_count), 100ULL);
    EXPECT_EQ(alias_count, 1ULL);
    EXPECT_EQ(h_alias.readIfChanged(alias_count), std::nullopt);

    h_gain.write(200ULL);
    ASSERT_EQ(h_gain_const.readIfChanged(count_a), 200ULL);
    EXPECT_EQ(count_a, 2ULL);
    ASSERT_EQ(h_alias.readIfChanged(alias_count), 200ULL);
    EXPECT_EQ(alias_count, 2ULL);

    /* Multiple writes advance last_count to the latest observed commit */
    h_gain.write(300ULL);
    h_gain.write(400ULL);
    ASSERT_EQ(h_gain_const.readIfChanged(count_a), 400ULL);
    EXPECT_EQ(count_a, 4ULL);
    EXPECT_EQ(h_gain_const.readIfChanged(count_a), std::nullopt);

    /* Non-default-constructible POD works with readIfChanged */
    std::uint64_t nodef_count = 0ULL;
    const auto nd1 = h_nodef.readIfChanged(nodef_count);
    ASSERT_TRUE(nd1.has_value());
    EXPECT_EQ(*nd1, (NoDefaultPod { 7, 1.5F }));
    EXPECT_EQ(nodef_count, 1ULL);
    EXPECT_EQ(h_nodef.readIfChanged(nodef_count), std::nullopt);

    h_nodef.write(NoDefaultPod { 9, 2.25F });
    const auto nd2 = h_nodef.readIfChanged(nodef_count);
    ASSERT_TRUE(nd2.has_value());
    EXPECT_EQ(*nd2, (NoDefaultPod { 9, 2.25F }));
    EXPECT_EQ(nodef_count, 2ULL);

    /* Finite-TTL expired read returns std::nullopt and does NOT advance last_count */
    const auto ttl_meta = h_ttl.readWithMeta();
    ASSERT_TRUE(ttl_meta.has_value());
    const MonotonicTimePoint expired_ts = MonotonicTimePoint()
        + Duration::fromNanoseconds(ttl_meta->timestamp_ns + ttl_meta->expiration_ns);
    const MonotonicTimePoint fresh_ts =
        MonotonicTimePoint() + Duration::fromNanoseconds(ttl_meta->timestamp_ns + 1LL);

    std::uint64_t ttl_count = 0ULL;
    EXPECT_EQ(h_ttl.readIfChanged(ttl_count, expired_ts), std::nullopt);
    EXPECT_EQ(ttl_count, 0ULL);

    ASSERT_EQ(h_ttl.readIfChanged(ttl_count, fresh_ts), 500ULL);
    EXPECT_EQ(ttl_count, 1ULL);
    EXPECT_EQ(h_ttl.readIfChanged(ttl_count, fresh_ts), std::nullopt);

    /* 3. Multi-threaded contention: readIfChanged stays tear-free with monotonic last_count */
    struct StressTriplet {
        std::uint64_t a;
        std::uint64_t b;
        std::uint64_t c;
        std::uint64_t d;
    };

    const std::string stress_name = "bb/" + uniqueTestName("ric_stress");
    Blackboard writer_bb(stress_name);
    writer_bb.add("state", StressTriplet { 1ULL, 1ULL, 1ULL, 1ULL }).create();
    Blackboard reader_bb(stress_name, SHMOpenMode::OpenExisting);

    auto w_handle = writer_bb.resolve<StressTriplet>("state");
    const auto r_handle = std::as_const(reader_bb).resolve<StressTriplet>("state");

    constexpr std::uint64_t kIterations = 4000ULL;
    std::atomic<bool> writer_done { false };
    std::atomic<bool> torn_or_non_monotonic { false };
    std::atomic<std::uint64_t> total_observed_changes { 0ULL };

    std::vector<std::thread> readers;
    readers.reserve(2U);
    for (int r = 0; r < 2; ++r)
    {
        readers.emplace_back([&]() {
            std::uint64_t last_count = 0ULL;
            std::uint64_t last_val = 0ULL;
            std::uint64_t changes = 0ULL;
            while (true)
            {
                const std::uint64_t prev_count = last_count;
                if (const auto snap = r_handle.readIfChanged(last_count))
                {
                    if (snap->a != snap->b || snap->b != snap->c || snap->c != snap->d
                        || last_count <= prev_count || snap->a < last_val)
                    {
                        torn_or_non_monotonic.store(true, std::memory_order_release);
                    }
                    last_val = snap->a;
                    ++changes;
                }
                else if (
                    writer_done.load(std::memory_order_acquire) && r_handle.getCount() == last_count
                )
                {
                    break;
                }
            }
            total_observed_changes.fetch_add(changes, std::memory_order_relaxed);
        });
    }

    for (std::uint64_t i = 2ULL; i <= kIterations + 1ULL; ++i)
    {
        w_handle.write(StressTriplet { i, i, i, i });
    }
    writer_done.store(true, std::memory_order_release);

    for (std::thread& t: readers)
    {
        t.join();
    }

    EXPECT_FALSE(torn_or_non_monotonic.load(std::memory_order_acquire));
    EXPECT_GT(total_observed_changes.load(std::memory_order_relaxed), 0ULL);
    EXPECT_EQ(r_handle.getCount(), kIterations + 1ULL);
    const auto final_snap = r_handle.read();
    ASSERT_TRUE(final_snap.has_value());
    EXPECT_EQ(final_snap->a, kIterations + 1ULL);
    EXPECT_EQ(final_snap->d, kIterations + 1ULL);
}

} // namespace
