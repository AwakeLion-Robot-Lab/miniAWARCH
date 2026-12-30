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

struct alignas(Blackboard::kCacheLineSize) RawCtrlSlotLayout {
    std::atomic<std::uint64_t> count;
    std::atomic<std::uint64_t> slot_seq[2];
    std::atomic<std::int64_t> timestamp_ns[2];
    std::atomic<std::int64_t> expiration_ns[2];
    std::uint8_t reserved[8];
};

static_assert(sizeof(RawHeaderLayout) == Blackboard::kHeaderSize);
static_assert(offsetof(RawHeaderLayout, ctrl_slots_offset) == 56U);
static_assert(offsetof(RawHeaderLayout, key_pool_offset) == Blackboard::kCacheLineSize);
static_assert(offsetof(RawHeaderLayout, bb_state) == Blackboard::kCacheLineSize + 20U);
static_assert(sizeof(RawEntryLayout) == Blackboard::kCacheLineSize);
static_assert(offsetof(RawEntryLayout, slot_index) == 40U);
static_assert(sizeof(RawCtrlSlotLayout) == Blackboard::kCacheLineSize);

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

template<typename Fn>
void expectSystemErrorCode(Fn&& fn, int expected_errno)
{
    try
    {
        fn();
        FAIL() << "expected std::system_error with errno: " << expected_errno;
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), expected_errno) << "actual exception: " << ex.what();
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

template<typename MutateHdrFn>
void expectMutatedHeaderError(
    const char* tag,
    std::string_view expected_substr,
    MutateHdrFn&& mutate_hdr,
    std::size_t shm_size = 512U,
    bool lock_owner = true
)
{
    expectCorruptedAttachError(
        "bb/" + uniqueTestName(tag),
        shm_size,
        lock_owner,
        expected_substr,
        [&](std::byte* base) {
            RawHeaderLayout hdr = makeValidRawHeader();
            mutate_hdr(hdr);
            std::memcpy(base, &hdr, sizeof(hdr));
        }
    );
}

SHM<SHMType::Normal> createRawSegmentWithParent(
    const std::string& name,
    const std::string& parent_name,
    std::uint32_t key_pool_bytes
)
{
    RawHeaderLayout hdr = makeValidRawHeader(1U, 1U, 2U, key_pool_bytes, 128U);
    hdr.parent_name_offset = 0U;
    hdr.parent_name_len = static_cast<std::uint32_t>(parent_name.size());

    SHM<SHMType::Normal> raw(
        encodeBbShmName(name),
        static_cast<std::size_t>(hdr.total_bytes),
        SHMOpenMode::CreateExclusive
    );
    std::byte* base = raw.getData();
    EXPECT_NE(base, nullptr);
    std::memset(base, 0, static_cast<std::size_t>(hdr.total_bytes));
    EXPECT_TRUE(raw.tryLockRange(Blackboard::kHeaderSize - 1U, 1U));
    std::memcpy(
        base + static_cast<std::size_t>(hdr.key_pool_offset),
        parent_name.data(),
        parent_name.size()
    );
    std::memcpy(base, &hdr, sizeof(hdr));
    return raw;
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

    expectSystemErrorCode(
        [&]() {
            Blackboard dup_excl(active);
            dup_excl.add("k", std::int32_t { 9 }).create(SHMOpenMode::CreateExclusive);
        },
        EEXIST
    );
    expectSystemErrorCode(
        [&]() {
            Blackboard dup_recover(active);
            dup_recover.add("k", std::int32_t { 9 }).create(SHMOpenMode::CreateOrRecover);
        },
        EWOULDBLOCK
    );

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

    expectSystemErrorCode([&]() { peer.set("exclusive", std::int32_t { 20 }); }, EWOULDBLOCK);

    owner.releaseWrite("exclusive");
    owner.releaseWrite("exclusive");
    peer.set("exclusive", std::int32_t { 20 });
    ASSERT_EQ(owner.get<std::int32_t>("exclusive"), 20);

    expectSystemErrorCode([&]() { owner.set("exclusive", std::int32_t { 30 }); }, EWOULDBLOCK);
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

    expectSystemErrorCode(
        [&]() { attached_child.set("shared/owned_by_child", std::uint64_t { 300ULL }); },
        EWOULDBLOCK
    );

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
    auto fork_and_wait_ready = [](auto&& child_setup) -> pid_t {
        int ready_pipe[2] { -1, -1 };
        EXPECT_EQ(::pipe(ready_pipe), 0);
        const pid_t pid = ::fork();
        EXPECT_GE(pid, 0);
        if (pid == 0)
        {
            try
            {
                (void)::close(ready_pipe[0]);
                auto guard = child_setup();
                (void)guard;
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
        EXPECT_EQ(::read(ready_pipe[0], &sig, 1), 1);
        (void)::close(ready_pipe[0]);
        EXPECT_EQ(sig, 'R');
        return pid;
    };

    {
        const std::string name = "bb/" + uniqueTestName("ipc_kill_owner");
        const pid_t pid = fork_and_wait_ready([&]() {
            Blackboard owner(name);
            owner.add("stamp", std::uint64_t { 0x1111222233334444ULL }).create();
            owner.set("stamp", std::uint64_t { 0x1111222233334445ULL });
            return owner;
        });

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

    {
        const std::string name = "bb/" + uniqueTestName("ipc_kill_writer");
        Blackboard owner(name);
        owner.add("pose", std::uint64_t { 10ULL }).create();

        const pid_t pid = fork_and_wait_ready([&]() {
            Blackboard writer(name, SHMOpenMode::OpenExisting);
            writer.set("pose", std::uint64_t { 20ULL });
            return writer;
        });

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

    SHM<SHMType::Normal> raw(encodeBbShmName(name), 0U, SHMOpenMode::OpenExisting);
    std::byte* base = raw.getData();
    ASSERT_NE(base, nullptr);

    RawHeaderLayout hdr {};
    std::memcpy(&hdr, base, sizeof(hdr));
    ASSERT_GE(hdr.ctrl_slots_offset, Blackboard::kHeaderSize);

    auto* ctrl = std::launder(
        reinterpret_cast<RawCtrlSlotLayout*>(base + static_cast<std::size_t>(hdr.ctrl_slots_offset))
    );
    ASSERT_EQ(ctrl->count.load(std::memory_order_acquire), 1ULL);
    ASSERT_EQ(ctrl->slot_seq[0].load(std::memory_order_acquire), 2ULL);
    ASSERT_EQ(ctrl->slot_seq[1].load(std::memory_order_acquire), 0ULL);

    /* simulate SIGKILL mid-write on inactive buf[1]: odd slot_seq[1] + partial payload bytes */
    ctrl->slot_seq[1].store(1ULL, std::memory_order_release);
    std::uint64_t garbage = 0xDEADBEEFCAFEBABEULL;
    std::memcpy(
        base + static_cast<std::size_t>(hdr.data_pool_offset) + Blackboard::kCacheLineSize,
        &garbage,
        sizeof(garbage)
    );

    ASSERT_EQ(bb.get<std::uint64_t>("heal"), 12345ULL);
    EXPECT_FALSE(bb.isExpired("heal"));

    bb.set("heal", std::uint64_t { 67890ULL });
    EXPECT_EQ(ctrl->count.load(std::memory_order_acquire), 2ULL);
    EXPECT_EQ(ctrl->slot_seq[1].load(std::memory_order_acquire), 4ULL);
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

    const Blackboard& const_root = *root;
    EXPECT_THROW((void)const_root.resolve<std::uint64_t>(""), std::invalid_argument);
    EXPECT_THROW((void)const_root.resolve<std::uint64_t>("missing"), std::out_of_range);
    EXPECT_THROW((void)const_root.resolve<std::int32_t>("k1"), std::runtime_error);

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

    EXPECT_TRUE(child.isSessionOk());
    root.reset();
    EXPECT_TRUE(child.isOwner());
    EXPECT_FALSE(child.isSessionOk());
}

TEST(BlackboardTest, CorruptedHeaderValidationAndCyclicHierarchy)
{
    expectCorruptedAttachError(
        "bb/" + uniqueTestName("hdr_tiny"),
        64U,
        false,
        "smaller than header",
        [](std::byte*) {}
    );

    expectMutatedHeaderError(
        "hdr_zero_magic",
        "header magic not initialized",
        [](RawHeaderLayout& h) { h.magic = 0ULL; }
    );
    expectMutatedHeaderError(
        "hdr_bad_magic",
        "header magic not initialized",
        [](RawHeaderLayout& h) { h.magic = 0xDEADBEEF12345678ULL; }
    );

    expectMutatedHeaderError("hdr_closed_state", "inactive or closed", [](RawHeaderLayout& h) {
        h.bb_state = static_cast<std::uint32_t>(BBState::Closed);
    });
    expectMutatedHeaderError(
        "hdr_no_owner_lock",
        "inactive or closed",
        [](RawHeaderLayout&) {},
        512U,
        false
    );

    expectMutatedHeaderError(
        "hdr_unaligned_key_pool",
        "not 64-byte aligned",
        [](RawHeaderLayout& h) { h.key_pool_bytes = 63U; }
    );
    expectMutatedHeaderError(
        "hdr_unaligned_data_pool",
        "not 64-byte aligned",
        [](RawHeaderLayout& h) { h.data_pool_bytes = 65U; }
    );

    expectMutatedHeaderError("hdr_geom_zero_entry", "invalid geometry", [](RawHeaderLayout& h) {
        h.entry_count = 0U;
    });
    expectMutatedHeaderError("hdr_geom_huge_entry", "invalid geometry", [](RawHeaderLayout& h) {
        h.entry_count = 0x80000000U;
    });
    expectMutatedHeaderError("hdr_geom_slot_gt_entry", "invalid geometry", [](RawHeaderLayout& h) {
        h.entry_count = 1U;
        h.slot_count = 2U;
    });
    expectMutatedHeaderError("hdr_geom_nonpow2_bucket", "invalid geometry", [](RawHeaderLayout& h) {
        h.bucket_count = 3U;
    });
    expectMutatedHeaderError("hdr_geom_bucket_one", "invalid geometry", [](RawHeaderLayout& h) {
        h.bucket_count = 1U;
    });
    expectMutatedHeaderError(
        "hdr_geom_bucket_too_small",
        "invalid geometry",
        [](RawHeaderLayout& h) {
            h.entry_count = 2U;
            h.slot_count = 1U;
            h.bucket_count = 2U;
        }
    );
    expectMutatedHeaderError("hdr_geom_zero_key_pool", "invalid geometry", [](RawHeaderLayout& h) {
        h.key_pool_bytes = 0U;
    });
    expectMutatedHeaderError(
        "hdr_geom_zero_slot_nonzero_data",
        "invalid geometry",
        [](RawHeaderLayout& h) {
            h.slot_count = 0U;
            h.data_pool_bytes = 128U;
        }
    );
    expectMutatedHeaderError(
        "hdr_geom_nonzero_slot_zero_data",
        "invalid geometry",
        [](RawHeaderLayout& h) {
            h.slot_count = 1U;
            h.data_pool_bytes = 0U;
        }
    );

    expectMutatedHeaderError(
        "hdr_off_buckets",
        "layout offset or size mismatch",
        [](RawHeaderLayout& h) { h.buckets_offset += 64U; }
    );
    expectMutatedHeaderError(
        "hdr_off_entries",
        "layout offset or size mismatch",
        [](RawHeaderLayout& h) { h.entries_offset += 64U; }
    );
    expectMutatedHeaderError(
        "hdr_off_ctrl",
        "layout offset or size mismatch",
        [](RawHeaderLayout& h) { h.ctrl_slots_offset += 64U; }
    );
    expectMutatedHeaderError(
        "hdr_off_key_pool",
        "layout offset or size mismatch",
        [](RawHeaderLayout& h) { h.key_pool_offset += 64U; }
    );
    expectMutatedHeaderError(
        "hdr_off_data_pool",
        "layout offset or size mismatch",
        [](RawHeaderLayout& h) { h.data_pool_offset += 64U; }
    );
    expectMutatedHeaderError(
        "hdr_off_total_bytes",
        "layout offset or size mismatch",
        [](RawHeaderLayout& h) { h.total_bytes += 64U; }
    );
    expectMutatedHeaderError(
        "hdr_short_mapped_size",
        "layout offset or size mismatch",
        [](RawHeaderLayout&) {},
        448U,
        true
    );

    expectMutatedHeaderError(
        "hdr_parent_off_oob",
        "out of key_pool bounds",
        [](RawHeaderLayout& h) {
            h.parent_name_offset = h.key_pool_bytes + 1U;
            h.parent_name_len = 0U;
        }
    );
    expectMutatedHeaderError(
        "hdr_parent_len_oob",
        "out of key_pool bounds",
        [](RawHeaderLayout& h) {
            h.parent_name_offset = 32U;
            h.parent_name_len = 33U;
        }
    );

    {
        const std::string self_name = "bb/" + uniqueTestName("cycle_self");
        const std::uint32_t kp_bytes = static_cast<std::uint32_t>(
            mar::utils::alignUp(self_name.size(), Blackboard::kCacheLineSize)
        );
        auto raw = createRawSegmentWithParent(self_name, self_name, kp_bytes);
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
        auto raw_a = createRawSegmentWithParent(name_a, name_b, kp_bytes);
        auto raw_b = createRawSegmentWithParent(name_b, name_a, kp_bytes);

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
    auto expect_missing_after_entry_mutation = [&](auto&& mutate_entry) {
        RawEntryLayout bad = orig_entry;
        mutate_entry(bad);
        write_entry(bad);
        EXPECT_FALSE(bb.has("val"));
        write_entry(orig_entry);
    };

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

    expect_missing_after_entry_mutation([&](RawEntryLayout& e) { e.slot_index = hdr.slot_count; });
    expect_missing_after_entry_mutation([](RawEntryLayout& e) { e.slot_stride = 0U; });
    expect_missing_after_entry_mutation([](RawEntryLayout& e) { e.slot_stride = 32U; });
    expect_missing_after_entry_mutation([&](RawEntryLayout& e) {
        e.value_size = orig_entry.slot_stride + 64U;
    });
    expect_missing_after_entry_mutation([&](RawEntryLayout& e) {
        e.value_offset = hdr.data_pool_bytes + 64U;
    });
    expect_missing_after_entry_mutation([&](RawEntryLayout& e) {
        e.value_offset = hdr.data_pool_bytes - orig_entry.slot_stride;
    });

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

    expect_missing_after_entry_mutation([&](RawEntryLayout& e) {
        e.key_len = orig_entry.key_len - 1U;
    });
    expect_missing_after_entry_mutation([&](RawEntryLayout& e) {
        e.key_offset = hdr.key_pool_bytes + 1U;
    });
    expect_missing_after_entry_mutation([&](RawEntryLayout& e) {
        e.key_offset = hdr.key_pool_bytes - 1U;
    });

    {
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
        auto expect_missing_alias = [&](auto&& mutate_alias) {
            RawEntryLayout bad = orig_alias;
            mutate_alias(bad);
            write_alias(bad);
            EXPECT_FALSE(child.has("a"));
            write_alias(orig_alias);
        };

        expect_missing_alias([&](RawEntryLayout& e) {
            e.value_offset = child_hdr.key_pool_bytes + 1U;
        });
        expect_missing_alias([&](RawEntryLayout& e) {
            e.value_offset = child_hdr.key_pool_bytes - 1U;
            e.value_size = 4U;
        });
        expect_missing_alias([](RawEntryLayout& e) {
            e.value_offset = 0U;
            e.value_size = 0U;
        });
        ASSERT_EQ(child.get<std::uint64_t>("a"), 777ULL);
    }

    {
        auto* ctrl = std::launder(
            reinterpret_cast<RawCtrlSlotLayout*>(
                base + static_cast<std::size_t>(hdr.ctrl_slots_offset)
            )
        );
        std::uint64_t handle_count = 0ULL;
        auto expect_unreadable = [&]() {
            EXPECT_TRUE(bb.isExpired("val"));
            EXPECT_EQ(bb.get<std::uint64_t>("val"), std::nullopt);
            EXPECT_TRUE(pre_handle.isExpired());
            EXPECT_EQ(pre_handle.read(), std::nullopt);
            EXPECT_EQ(pre_handle.readIfChanged(handle_count), std::nullopt);
            EXPECT_EQ(handle_count, 0ULL);
        };

        ctrl->count.store(0ULL, std::memory_order_release);
        expect_unreadable();

        ctrl->count.store(1ULL, std::memory_order_release);
        ctrl->slot_seq[0].store(0ULL, std::memory_order_release);
        expect_unreadable();

        ctrl->slot_seq[0].store(3ULL, std::memory_order_release);
        expect_unreadable();

        ctrl->slot_seq[0].store(2ULL, std::memory_order_release);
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

    const MonotonicTimePoint far_future = MonotonicTimePoint::max();
    const MonotonicTimePoint epoch_zero {};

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

    EXPECT_FALSE(bb.isExpired("finite"));
    EXPECT_FALSE(h_finite.isExpired());
    EXPECT_EQ(bb.get<std::uint64_t>("finite"), 33ULL);
    EXPECT_EQ(h_finite.read(), 33ULL);

    const auto finite_meta = h_finite.readWithMeta();
    ASSERT_TRUE(finite_meta.has_value());
    EXPECT_EQ(finite_meta->value, 33ULL);
    const MonotonicTimePoint exact_deadline =
        MonotonicTimePoint::fromNanoseconds(finite_meta->timestamp_ns + finite_meta->expiration_ns);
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
    {
        Blackboard::SlotHandle<std::uint64_t> empty_handle;
        std::uint64_t last_count = 42ULL;
        EXPECT_EQ(empty_handle.readIfChanged(last_count), std::nullopt);
        EXPECT_EQ(last_count, 42ULL);
        EXPECT_EQ(empty_handle.readIfChanged(last_count, MonotonicTimePoint::now()), std::nullopt);
        EXPECT_EQ(last_count, 42ULL);
    }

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

    EXPECT_EQ(h_gain_const.readIfChanged(count_a), std::nullopt);
    EXPECT_EQ(count_a, 1ULL);

    std::uint64_t alias_count = 0ULL;
    ASSERT_EQ(h_alias.readIfChanged(alias_count), 100ULL);
    EXPECT_EQ(alias_count, 1ULL);
    EXPECT_EQ(h_alias.readIfChanged(alias_count), std::nullopt);

    h_gain.write(200ULL);
    ASSERT_EQ(h_gain_const.readIfChanged(count_a), 200ULL);
    EXPECT_EQ(count_a, 2ULL);
    ASSERT_EQ(h_alias.readIfChanged(alias_count), 200ULL);
    EXPECT_EQ(alias_count, 2ULL);

    h_gain.write(300ULL);
    h_gain.write(400ULL);
    ASSERT_EQ(h_gain_const.readIfChanged(count_a), 400ULL);
    EXPECT_EQ(count_a, 4ULL);
    EXPECT_EQ(h_gain_const.readIfChanged(count_a), std::nullopt);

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

    const auto ttl_meta = h_ttl.readWithMeta();
    ASSERT_TRUE(ttl_meta.has_value());
    const MonotonicTimePoint expired_ts =
        MonotonicTimePoint::fromNanoseconds(ttl_meta->timestamp_ns + ttl_meta->expiration_ns);
    const MonotonicTimePoint fresh_ts =
        MonotonicTimePoint::fromNanoseconds(ttl_meta->timestamp_ns + 1LL);

    std::uint64_t ttl_count = 0ULL;
    EXPECT_EQ(h_ttl.readIfChanged(ttl_count, expired_ts), std::nullopt);
    EXPECT_EQ(ttl_count, 0ULL);

    ASSERT_EQ(h_ttl.readIfChanged(ttl_count, fresh_ts), 500ULL);
    EXPECT_EQ(ttl_count, 1ULL);
    EXPECT_EQ(h_ttl.readIfChanged(ttl_count, fresh_ts), std::nullopt);

    const std::string stress_name = "bb/" + uniqueTestName("ric_stress");
    Blackboard writer_bb(stress_name);
    writer_bb.add("state", StampedPayload { 1ULL, 3ULL, 5ULL, 1ULL ^ 3ULL ^ 5ULL }).create();
    Blackboard reader_bb(stress_name, SHMOpenMode::OpenExisting);

    auto w_handle = writer_bb.resolve<StampedPayload>("state");
    const auto r_handle = std::as_const(reader_bb).resolve<StampedPayload>("state");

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
            std::uint64_t last_seq = 0ULL;
            std::uint64_t changes = 0ULL;
            while (true)
            {
                const std::uint64_t prev_count = last_count;
                if (const auto snap = r_handle.readIfChanged(last_count))
                {
                    if (snap->checksum != (snap->seq ^ snap->x ^ snap->y)
                        || last_count <= prev_count || snap->seq < last_seq)
                    {
                        torn_or_non_monotonic.store(true, std::memory_order_release);
                    }
                    last_seq = snap->seq;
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
        const std::uint64_t x = i * 3ULL;
        const std::uint64_t y = i * 5ULL;
        w_handle.write(StampedPayload { i, x, y, i ^ x ^ y });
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
    EXPECT_EQ(final_snap->seq, kIterations + 1ULL);
    EXPECT_EQ(final_snap->checksum, final_snap->seq ^ final_snap->x ^ final_snap->y);

    static_assert(!std::is_copy_constructible_v<Blackboard::SlotHandle<std::uint64_t>>);
    static_assert(!std::is_copy_assignable_v<Blackboard::SlotHandle<std::uint64_t>>);
    static_assert(std::is_nothrow_move_constructible_v<Blackboard::SlotHandle<std::uint64_t>>);
    static_assert(std::is_copy_constructible_v<Blackboard::SlotHandle<const std::uint64_t>>);

    auto moved_w = std::move(w_handle);
    EXPECT_FALSE(w_handle.isValid());
    EXPECT_TRUE(moved_w.isValid());
}

} // namespace
