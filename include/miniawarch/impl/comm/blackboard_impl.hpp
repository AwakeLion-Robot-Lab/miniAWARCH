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

#ifndef IMPL__COMM__BLACKBOARD_IMPL_HPP
#define IMPL__COMM__BLACKBOARD_IMPL_HPP

// C++ standard library
#include <array>
#include <atomic>
#include <bit>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <sched.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace mar {
namespace comm {
    namespace details {
        inline constexpr std::uint32_t kBBEmptyBucket = std::numeric_limits<std::uint32_t>::max();
        inline constexpr std::uint32_t kBBInvalidSlotIndex =
            std::numeric_limits<std::uint32_t>::max();
        inline constexpr std::size_t kBBOwnerLockOffset = Blackboard::kHeaderSize - 1U;
        inline constexpr std::size_t kBBSlotLockByteOffset = Blackboard::kCacheLineSize - 1U;
        inline constexpr osal::Duration kBBMagicWaitDeadline = osal::Duration::fromMilliseconds(50);
        inline constexpr osal::Duration kBBMagicBackoffSleep = osal::Duration::fromMicroseconds(50);

        struct bb_layout_plan_t {
            std::uint32_t entry_count { 0U };
            std::uint32_t slot_count { 0U };
            std::uint32_t bucket_count { 0U };
            std::uint32_t key_pool_bytes { 0U };
            std::uint32_t data_pool_bytes { 0U };
            std::uint64_t buckets_offset { 0ULL };
            std::uint64_t entries_offset { 0ULL };
            std::uint64_t ctrl_slots_offset { 0ULL };
            std::uint64_t key_pool_offset { 0ULL };
            std::uint64_t data_pool_offset { 0ULL };
            std::uint64_t total_bytes { 0ULL };
        };

        inline constexpr std::size_t kBBMaxOffSize = std::cmp_greater(
                                                         std::numeric_limits<off_t>::max(),
                                                         std::numeric_limits<std::size_t>::max()
                                                     )
            ? std::numeric_limits<std::size_t>::max()
            : static_cast<std::size_t>(std::numeric_limits<off_t>::max());

        [[nodiscard]] inline std::string encodeBlackboardShmName(std::string_view name)
        {
            return "bb_" + layout::encodeTopicSHMName(name);
        }

        [[nodiscard]] inline bool isCreateMode(osal::SHMOpenMode mode) noexcept
        {
            return mode == osal::SHMOpenMode::CreateExclusive
                || mode == osal::SHMOpenMode::CreateOrRecover;
        }

        [[nodiscard]] inline bool computeBlackboardLayout(
            std::size_t entry_count,
            std::size_t slot_count,
            std::size_t bucket_count,
            std::size_t key_pool_bytes,
            std::size_t data_pool_bytes,
            bb_layout_plan_t& out
        ) noexcept
        {
            constexpr std::size_t kMaxU32 =
                static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());
            constexpr std::size_t kMaxOff = kBBMaxOffSize;

            if (entry_count == 0U || entry_count > kMaxU32 / 2U || slot_count > entry_count)
            {
                return false;
            }
            if (!utils::isPow2Capacity(bucket_count) || bucket_count < entry_count * 2U)
            {
                return false;
            }
            if (bucket_count > kMaxU32) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }
            if (key_pool_bytes == 0U || (slot_count == 0U) != (data_pool_bytes == 0U))
            {
                return false;
            }

            const std::size_t key_aligned =
                utils::alignUp(key_pool_bytes, Blackboard::kCacheLineSize);
            const std::size_t data_aligned = (data_pool_bytes == 0U)
                ? 0U
                : utils::alignUp(data_pool_bytes, Blackboard::kCacheLineSize);
            // GCOVR_EXCL_START
            if (key_aligned == 0U || key_aligned > kMaxU32
                || (data_pool_bytes > 0U && (data_aligned == 0U || data_aligned > kMaxU32)))
            {
                return false;
            }
            // GCOVR_EXCL_STOP

            if (bucket_count > kMaxOff / sizeof(std::uint32_t)) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }
            const std::size_t buckets_bytes =
                utils::alignUp(bucket_count * sizeof(std::uint32_t), Blackboard::kCacheLineSize);
            if (buckets_bytes == 0U || buckets_bytes > kMaxOff - Blackboard::kHeaderSize) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }
            const std::size_t entries_offset = Blackboard::kHeaderSize + buckets_bytes;

            if (entry_count > (kMaxOff - entries_offset) / Blackboard::kCacheLineSize) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }
            const std::size_t entries_bytes = entry_count * Blackboard::kCacheLineSize;
            const std::size_t ctrl_slots_offset = entries_offset + entries_bytes;

            if (slot_count > (kMaxOff - ctrl_slots_offset) / Blackboard::kCacheLineSize) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }
            const std::size_t ctrl_slots_bytes = slot_count * Blackboard::kCacheLineSize;
            const std::size_t key_pool_offset = ctrl_slots_offset + ctrl_slots_bytes;

            if (key_aligned > kMaxOff - key_pool_offset) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }
            const std::size_t data_pool_offset = key_pool_offset + key_aligned;

            if (data_aligned > kMaxOff - data_pool_offset) // GCOVR_EXCL_BR_LINE
            {
                return false; // GCOVR_EXCL_LINE
            }
            const std::size_t total_bytes = data_pool_offset + data_aligned;

            out.entry_count = static_cast<std::uint32_t>(entry_count);
            out.slot_count = static_cast<std::uint32_t>(slot_count);
            out.bucket_count = static_cast<std::uint32_t>(bucket_count);
            out.key_pool_bytes = static_cast<std::uint32_t>(key_aligned);
            out.data_pool_bytes = static_cast<std::uint32_t>(data_aligned);
            out.buckets_offset = static_cast<std::uint64_t>(Blackboard::kHeaderSize);
            out.entries_offset = static_cast<std::uint64_t>(entries_offset);
            out.ctrl_slots_offset = static_cast<std::uint64_t>(ctrl_slots_offset);
            out.key_pool_offset = static_cast<std::uint64_t>(key_pool_offset);
            out.data_pool_offset = static_cast<std::uint64_t>(data_pool_offset);
            out.total_bytes = static_cast<std::uint64_t>(total_bytes);
            return true;
        }

        [[nodiscard]] inline bool isExpiredTimestamp(
            std::int64_t timestamp_ns,
            std::int64_t expiration_ns,
            osal::MonotonicTimePoint now
        ) noexcept
        {
            if (expiration_ns <= 0)
            {
                return true;
            }
            if (expiration_ns == osal::Duration::max().nanoseconds())
            {
                return false;
            }
            const osal::Duration elapsed =
                now - osal::MonotonicTimePoint::fromNanoseconds(timestamp_ns);
            return elapsed.nanoseconds() >= expiration_ns;
        }

        [[nodiscard]] inline bool isExpiredTimestampLazy(
            std::int64_t timestamp_ns,
            std::int64_t expiration_ns,
            const osal::MonotonicTimePoint* explicit_now,
            std::optional<osal::MonotonicTimePoint>& cached_now
        ) noexcept
        {
            if (expiration_ns <= 0)
            {
                return true;
            }
            if (expiration_ns == osal::Duration::max().nanoseconds())
            {
                return false;
            }
            const osal::MonotonicTimePoint now = [&]() noexcept {
                if (explicit_now != nullptr)
                {
                    return *explicit_now;
                }
                if (!cached_now.has_value())
                {
                    cached_now = osal::MonotonicTimePoint::now();
                }
                return *cached_now;
            }();
            const osal::Duration elapsed =
                now - osal::MonotonicTimePoint::fromNanoseconds(timestamp_ns);
            return elapsed.nanoseconds() >= expiration_ns;
        }
    } // namespace details

    struct alignas(Blackboard::kCacheLineSize) Blackboard::header_t {
        std::atomic<std::uint64_t> magic;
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

        alignas(kCacheLineSize) std::uint64_t key_pool_offset;
        std::uint64_t data_pool_offset;
        std::uint32_t parent_name_offset;
        std::atomic<bb_state_t> bb_state;
        std::uint8_t reserved1[40];
    };

    struct alignas(Blackboard::kCacheLineSize) Blackboard::entry_t {
        std::uint64_t key_hash;
        std::uint64_t type_id;
        std::uint32_t key_offset;
        std::uint32_t key_len;
        std::uint32_t value_offset;
        std::uint32_t value_size;
        std::uint32_t value_align;
        std::uint32_t slot_stride;
        std::uint32_t slot_index;
        entry_type_t type;
        std::uint8_t reserved[16];
    };

    struct alignas(Blackboard::kCacheLineSize) Blackboard::ctrl_slot_t {
        std::atomic<std::uint64_t> count;
        std::atomic<std::uint64_t> slot_seq[2];
        std::atomic<std::int64_t> timestamp_ns[2];
        std::atomic<std::int64_t> expiration_ns[2];
        std::uint8_t reserved[8];
    };

    struct Blackboard::staging_t {
        struct staged_entry_t {
            entry_type_t type { entry_type_t::LocalData };
            std::string key;
            std::string parent_key;
            std::uint64_t type_id { 0ULL };
            std::uint32_t value_size { 0U };
            std::uint32_t value_align { 0U };
            std::int64_t expiration_ns { osal::Duration::max().nanoseconds() };
            std::vector<std::byte> initial_bytes;
        };

        std::string name;
        std::string parent_name;
        std::vector<staged_entry_t> entries;

        [[nodiscard]] bool hasKey(std::string_view key) const noexcept
        {
            for (const auto& item: entries)
            {
                if (item.key == key)
                {
                    return true;
                }
            }
            return false;
        }
    };

    struct Blackboard::storage_t {
        static_assert(
            sizeof(header_t) == kHeaderSize,
            "Blackboard::header_t must occupy exactly 128 bytes"
        );
        static_assert(
            alignof(header_t) == kCacheLineSize,
            "Blackboard::header_t must be 64-byte aligned"
        );
        static_assert(
            offsetof(header_t, ctrl_slots_offset) == 56U,
            "Blackboard::header_t::ctrl_slots_offset must reside at byte offset 56"
        );
        static_assert(
            offsetof(header_t, key_pool_offset) == kCacheLineSize,
            "Blackboard::header_t::key_pool_offset must begin on cache line 1"
        );
        static_assert(
            offsetof(header_t, bb_state) == kCacheLineSize + 20U,
            "Blackboard::header_t::bb_state must reside at byte offset 84"
        );
        static_assert(
            offsetof(header_t, reserved1) <= details::kBBOwnerLockOffset
                && details::kBBOwnerLockOffset < kHeaderSize,
            "Blackboard owner OFD lock byte must reside inside header_t::reserved1"
        );
        static_assert(
            sizeof(entry_t) == kCacheLineSize,
            "Blackboard::entry_t must occupy exactly 64 bytes"
        );
        static_assert(
            alignof(entry_t) == kCacheLineSize,
            "Blackboard::entry_t must be 64-byte aligned"
        );
        static_assert(
            offsetof(entry_t, slot_index) == 40U,
            "Blackboard::entry_t::slot_index must reside at byte offset 40"
        );
        static_assert(
            sizeof(ctrl_slot_t) == kCacheLineSize,
            "Blackboard::ctrl_slot_t must occupy exactly 64 bytes"
        );
        static_assert(
            alignof(ctrl_slot_t) == kCacheLineSize,
            "Blackboard::ctrl_slot_t must be 64-byte aligned"
        );
        static_assert(
            offsetof(ctrl_slot_t, count) == 0U && offsetof(ctrl_slot_t, slot_seq) == 8U
                && offsetof(ctrl_slot_t, timestamp_ns) == 24U
                && offsetof(ctrl_slot_t, expiration_ns) == 40U
                && offsetof(ctrl_slot_t, reserved) == 56U
                && offsetof(ctrl_slot_t, reserved) <= details::kBBSlotLockByteOffset
                && details::kBBSlotLockByteOffset < sizeof(ctrl_slot_t),
            "Blackboard::ctrl_slot_t field layout and OFD lock byte mismatch"
        );
        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free
                && std::atomic<std::int64_t>::is_always_lock_free
                && sizeof(std::atomic<bb_state_t>) == sizeof(std::uint32_t)
                && std::atomic<bb_state_t>::is_always_lock_free,
            "Blackboard shared-memory atomics must be lock-free"
        );

        osal::SHM<osal::SHMType::Normal> shm;
        header_t* header { nullptr };
        const std::uint32_t* buckets { nullptr };
        const entry_t* entries { nullptr };
        ctrl_slot_t* ctrl_slots { nullptr };
        const char* key_pool { nullptr };
        std::byte* data_pool { nullptr };
        std::uint32_t bucket_mask { 0U };
        std::unique_ptr<std::uint8_t[]> owned_slots;

        explicit storage_t(osal::SHM<osal::SHMType::Normal>&& region) noexcept:
            shm(std::move(region))
        {}

        ~storage_t()
        {
            if (header != nullptr && shm.isOwner())
            {
                header->bb_state.store(bb_state_t::Closed, std::memory_order_release);
                (void)shm.unlockRange(details::kBBOwnerLockOffset, 1U);
            }
        }

        storage_t(const storage_t&) = delete;
        storage_t& operator=(const storage_t&) = delete;

        [[nodiscard]] static const char*
        validateHeader(const header_t* hdr, std::size_t mapped_size, const std::byte* base) noexcept
        {
            if (hdr == nullptr || mapped_size < kHeaderSize) // GCOVR_EXCL_BR_LINE
            {
                return "Blackboard: shared-memory segment smaller than header"; // GCOVR_EXCL_LINE
            }
            if ((hdr->key_pool_bytes % kCacheLineSize) != 0U
                || (hdr->data_pool_bytes % kCacheLineSize) != 0U)
            {
                return "Blackboard: pool byte budget is not 64-byte aligned";
            }

            details::bb_layout_plan_t expected {};
            if (!details::computeBlackboardLayout(
                    hdr->entry_count,
                    hdr->slot_count,
                    hdr->bucket_count,
                    hdr->key_pool_bytes,
                    hdr->data_pool_bytes,
                    expected
                ))
            {
                return "Blackboard: invalid geometry recorded in header";
            }
            if (hdr->buckets_offset != expected.buckets_offset
                || hdr->entries_offset != expected.entries_offset
                || hdr->ctrl_slots_offset != expected.ctrl_slots_offset
                || hdr->key_pool_offset != expected.key_pool_offset
                || hdr->data_pool_offset != expected.data_pool_offset
                || hdr->total_bytes != expected.total_bytes
                || mapped_size < static_cast<std::size_t>(expected.total_bytes))
            {
                return "Blackboard: shared-memory layout offset or size mismatch";
            }
            if (hdr->parent_name_offset > hdr->key_pool_bytes
                || hdr->parent_name_len > hdr->key_pool_bytes - hdr->parent_name_offset)
            {
                return "Blackboard: parent name range out of key_pool bounds";
            }
            if (hdr->parent_name_len > 0U && base == nullptr) // GCOVR_EXCL_BR_LINE
            {
                return "Blackboard: invalid mapped base address"; // GCOVR_EXCL_LINE
            }
            return nullptr;
        }

        [[nodiscard]] static bool isSlotExpired(
            const ctrl_slot_t* ctrl,
            const osal::MonotonicTimePoint* explicit_now
        ) noexcept
        {
            if (ctrl == nullptr)
            {
                return true;
            }
            std::optional<osal::MonotonicTimePoint> cached_now {};
            for (std::size_t attempt = 0U; attempt < utils::details::kSeqlockMaxAttempts; ++attempt)
            {
                const std::uint64_t cur_count = ctrl->count.load(std::memory_order_acquire);
                if (cur_count == 0ULL)
                {
                    return true;
                }
                const std::size_t buf_idx = static_cast<std::size_t>((cur_count - 1ULL) & 1ULL);
                const std::uint64_t s1 = ctrl->slot_seq[buf_idx].load(std::memory_order_acquire);
                if (s1 == 0ULL || (s1 & 1ULL) != 0ULL)
                {
                    continue;
                }
                if (ctrl->count.load(std::memory_order_relaxed) != cur_count)
                {
                    continue;
                }
                const std::int64_t ts_ns =
                    ctrl->timestamp_ns[buf_idx].load(std::memory_order_relaxed);
                const std::int64_t exp_ns =
                    ctrl->expiration_ns[buf_idx].load(std::memory_order_relaxed);
                std::atomic_thread_fence(std::memory_order_acquire);
                const std::uint64_t s2 = ctrl->slot_seq[buf_idx].load(std::memory_order_relaxed);
                if (s1 == s2)
                {
                    return details::isExpiredTimestampLazy(ts_ns, exp_ns, explicit_now, cached_now);
                }
            }
            return true;
        }

        void bindPointers(header_t* hdr)
        {
            std::byte* base = shm.getData();
            header = std::launder(hdr);
            buckets = reinterpret_cast<const std::uint32_t*>(
                base + static_cast<std::size_t>(header->buckets_offset)
            );
            entries = std::launder(
                reinterpret_cast<const entry_t*>(
                    base + static_cast<std::size_t>(header->entries_offset)
                )
            );
            ctrl_slots = (header->slot_count > 0U)
                ? std::launder(
                      reinterpret_cast<ctrl_slot_t*>(
                          base + static_cast<std::size_t>(header->ctrl_slots_offset)
                      )
                  )
                : nullptr;
            key_pool = reinterpret_cast<const char*>(
                base + static_cast<std::size_t>(header->key_pool_offset)
            );
            data_pool = (header->data_pool_bytes > 0U)
                ? (base + static_cast<std::size_t>(header->data_pool_offset))
                : nullptr;
            bucket_mask = header->bucket_count - 1U;
            owned_slots = (header->slot_count > 0U)
                ? std::make_unique<std::uint8_t[]>(header->slot_count)
                : nullptr;
        }

        [[nodiscard]] std::size_t slotLockOffset(std::uint32_t slot_index) const noexcept
        {
            return static_cast<std::size_t>(header->ctrl_slots_offset)
                + static_cast<std::size_t>(slot_index) * sizeof(ctrl_slot_t)
                + details::kBBSlotLockByteOffset;
        }

        [[nodiscard]] std::string_view aliasTargetView(const entry_t* entry) const noexcept
        {
            if (entry == nullptr || header == nullptr
                || entry->value_offset > header->key_pool_bytes
                || entry->value_size > header->key_pool_bytes - entry->value_offset)
            {
                return {};
            }
            return std::string_view(key_pool + entry->value_offset, entry->value_size);
        }

        [[nodiscard]] bool isSlotValid(const entry_t* entry) const noexcept
        {
            if (entry == nullptr || header == nullptr || entry->type != entry_type_t::LocalData)
            {
                return false;
            }
            if (entry->slot_index >= header->slot_count || ctrl_slots == nullptr
                || data_pool == nullptr)
            {
                return false;
            }
            if (entry->slot_stride == 0U || (entry->slot_stride % kCacheLineSize) != 0U
                || entry->slot_stride < entry->value_size
                || entry->value_offset > header->data_pool_bytes)
            {
                return false;
            }
            const std::size_t avail =
                static_cast<std::size_t>(header->data_pool_bytes - entry->value_offset);
            return static_cast<std::size_t>(entry->slot_stride) <= avail / 2U;
        }

        [[nodiscard]] std::string_view recordedParentName() const noexcept
        {
            if (header == nullptr || header->parent_name_len == 0U
                || header->parent_name_offset > header->key_pool_bytes
                || header->parent_name_len > header->key_pool_bytes - header->parent_name_offset)
            {
                return {};
            }
            return std::string_view(key_pool + header->parent_name_offset, header->parent_name_len);
        }

        [[nodiscard]] bool isLocalSessionOk() const noexcept
        {
            if (header == nullptr)
            {
                return false;
            }
            if (header->bb_state.load(std::memory_order_acquire) != bb_state_t::Active)
            {
                return false;
            }
            if (!shm.isOwner() && !shm.isRangeLocked(details::kBBOwnerLockOffset, 1U))
            {
                return false;
            }
            return !shm.isBackingReplaced();
        }

        void ensureSlotWriteLock(std::uint32_t slot_index)
        {
            if (owned_slots[slot_index] != 0U)
            {
                return;
            }
            if (!shm.tryLockRange(slotLockOffset(slot_index), 1U))
            {
                throw std::system_error(
                    EWOULDBLOCK,
                    std::generic_category(),
                    "Blackboard: write lock for key is already held by another Blackboard instance"
                );
            }
            owned_slots[slot_index] = 1U;
        }

        void releaseSlotWriteLock(std::uint32_t slot_index) noexcept
        {
            if (owned_slots[slot_index] == 0U)
            {
                return;
            }
            (void)shm.unlockRange(slotLockOffset(slot_index), 1U);
            owned_slots[slot_index] = 0U;
        }

        [[nodiscard]] const entry_t*
        findEntry(std::string_view key, std::uint64_t key_hash) const noexcept
        {
            if (header == nullptr)
            {
                return nullptr;
            }
            std::size_t slot = static_cast<std::size_t>(key_hash & bucket_mask);
            const std::size_t count = static_cast<std::size_t>(header->bucket_count);
            for (std::size_t step = 0U; step < count; ++step)
            {
                const std::uint32_t idx = buckets[slot];
                if (idx == details::kBBEmptyBucket)
                {
                    return nullptr;
                }
                if (idx < header->entry_count)
                {
                    const entry_t* candidate = &entries[idx];
                    if (candidate->key_hash == key_hash && candidate->key_len == key.size()
                        && candidate->key_offset <= header->key_pool_bytes
                        && candidate->key_len <= header->key_pool_bytes - candidate->key_offset
                        && std::memcmp(key_pool + candidate->key_offset, key.data(), key.size())
                            == 0)
                    {
                        return candidate;
                    }
                }
                slot = (slot + 1U) & bucket_mask;
            }
            return nullptr;
        }
    };

    struct Blackboard::scope_t {
        using visited_chain_t = std::array<osal::SharedObjectIdentity, kMaxHierarchyDepth + 1U>;

        struct resolved_value_t {
            scope_t* scope { nullptr };
            const entry_t* entry { nullptr };
        };

        std::string name;
        std::unique_ptr<scope_t> parent;
        storage_t storage;

        scope_t(
            std::string bb_name,
            std::unique_ptr<scope_t> parent_scope,
            osal::SHM<osal::SHMType::Normal>&& region
        ) noexcept:
            name(std::move(bb_name)),
            parent(std::move(parent_scope)),
            storage(std::move(region))
        {}

        [[nodiscard]] resolved_value_t resolveValue(std::string_view key) const noexcept
        {
            if (key.empty())
            {
                return {};
            }
            auto* cur = const_cast<scope_t*>(this);
            std::string_view cur_key = key;
            for (std::size_t hop = 0U; cur != nullptr && hop <= kMaxHierarchyDepth; ++hop)
            {
                const entry_t* found = cur->storage.findEntry(cur_key, layout::fnv1a64(cur_key));
                if (found != nullptr)
                {
                    if (found->type == entry_type_t::ParentLink)
                    {
                        cur_key = cur->storage.aliasTargetView(found);
                        if (cur_key.empty())
                        {
                            return {};
                        }
                        cur = cur->parent.get();
                        continue;
                    }
                    return resolved_value_t { cur, found };
                }
                cur = cur->parent.get();
            }
            return {};
        }

        static void verifyExpectedParent(const scope_t& attached, std::string_view parent_name)
        {
            if (attached.storage.recordedParentName() != parent_name)
            {
                throw std::runtime_error(
                    "Blackboard: existing segment parent does not match parent_name"
                );
            }
        }

        [[nodiscard]] static std::unique_ptr<scope_t>
        attachImpl(std::string_view bb_name, std::size_t depth, visited_chain_t& visited)
        {
            if (depth > kMaxHierarchyDepth)
            {
                throw std::runtime_error(
                    "Blackboard: parent hierarchy depth exceeds kMaxHierarchyDepth"
                );
            }

            const std::string encoded = details::encodeBlackboardShmName(bb_name);
            osal::SHM<osal::SHMType::Normal> region(encoded, 0U, osal::SHMOpenMode::OpenExisting);
            if (region.getSize() < kHeaderSize)
            {
                throw std::runtime_error("Blackboard: shared-memory segment smaller than header");
            }

            const osal::SharedObjectIdentity id = region.getID();
            for (std::size_t i = 0U; i < depth; ++i)
            {
                if (visited[i].valid() && visited[i] == id)
                {
                    throw std::runtime_error("Blackboard: cyclic parent hierarchy detected");
                }
            }

            auto* hdr = std::launder(reinterpret_cast<header_t*>(region.getData()));

            bool ready = false;
            const osal::MonotonicTimePoint deadline =
                osal::MonotonicTimePoint::now() + details::kBBMagicWaitDeadline;
            int yields = 0;
            for (;;)
            {
                if (hdr->magic.load(std::memory_order_acquire) == kMagic)
                {
                    ready = true;
                    break;
                }
                if (osal::MonotonicTimePoint::now() >= deadline)
                {
                    break;
                }
                // GCOVR_EXCL_START
                if (++yields <= 64)
                {
                    ::sched_yield();
                }
                else
                {
                    osal::sleepFor(details::kBBMagicBackoffSleep);
                }
                // GCOVR_EXCL_STOP
            }

            if (!ready)
            {
                throw std::runtime_error("Blackboard: header magic not initialized");
            }

            if (hdr->bb_state.load(std::memory_order_acquire) != bb_state_t::Active
                || !region.isRangeLocked(details::kBBOwnerLockOffset, 1U)
                || region.isBackingUnlinked())
            {
                throw std::runtime_error("Blackboard: segment owner is inactive or closed");
            }

            if (const char* err =
                    storage_t::validateHeader(hdr, region.getSize(), region.getData()))
            {
                throw std::runtime_error(err);
            }

            std::unique_ptr<scope_t> parent_scope;
            if (hdr->parent_name_len > 0U)
            {
                const char* key_pool = reinterpret_cast<const char*>(
                    region.getData() + static_cast<std::size_t>(hdr->key_pool_offset)
                );
                const std::string recorded_parent(
                    key_pool + hdr->parent_name_offset,
                    hdr->parent_name_len
                );
                visited[depth] = id;
                parent_scope = attachImpl(recorded_parent, depth + 1U, visited);
                visited[depth] = osal::SharedObjectIdentity {};
            }

            auto scope = std::make_unique<scope_t>(
                std::string(bb_name),
                std::move(parent_scope),
                std::move(region)
            );
            scope->storage.bindPointers(hdr);
            return scope;
        }

        [[nodiscard]] static std::unique_ptr<scope_t>
        createFromStaging(const staging_t& staging, osal::SHMOpenMode open_mode)
        {
            if (!details::isCreateMode(open_mode))
            {
                throw std::invalid_argument(
                    "Blackboard: create() requires CreateOrRecover or CreateExclusive"
                );
            }
            if (staging.entries.empty())
            {
                throw std::invalid_argument(
                    "Blackboard: add() at least one key or alias before create()"
                );
            }

            constexpr std::size_t kMaxU32 =
                static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());

            std::size_t slot_count = 0U;
            std::size_t raw_key_bytes = staging.parent_name.size();
            std::size_t raw_data_bytes = 0U;

            for (const auto& item: staging.entries)
            {
                if (item.key.size() > kMaxU32 - raw_key_bytes) // GCOVR_EXCL_BR_LINE
                {
                    throw std::invalid_argument("Blackboard: key_pool byte size overflow"); // GCOVR_EXCL_LINE
                }
                raw_key_bytes += item.key.size();

                if (item.type == entry_type_t::ParentLink)
                {
                    if (item.parent_key.size() > kMaxU32 - raw_key_bytes) // GCOVR_EXCL_BR_LINE
                    {
                        throw std::invalid_argument("Blackboard: key_pool byte size overflow"); // GCOVR_EXCL_LINE
                    }
                    raw_key_bytes += item.parent_key.size();
                }
                else
                {
                    ++slot_count;
                    const std::size_t stride = utils::alignUp(item.value_size, kCacheLineSize);
                    if (stride == 0U || stride > (kMaxU32 - raw_data_bytes) / 2U) // GCOVR_EXCL_BR_LINE
                    {
                        throw std::invalid_argument("Blackboard: data_pool byte size overflow"); // GCOVR_EXCL_LINE
                    }
                    raw_data_bytes += stride * 2U;
                }
            }

            const std::size_t entry_count = staging.entries.size();
            if (entry_count > std::numeric_limits<std::size_t>::max() / 2U) // GCOVR_EXCL_BR_LINE
            {
                throw std::invalid_argument("Blackboard: entry_count overflow"); // GCOVR_EXCL_LINE
            }
            const std::size_t bucket_count = utils::roundUpPow2(entry_count * 2U);

            details::bb_layout_plan_t plan {};
            // GCOVR_EXCL_BR_START
            if (!details::computeBlackboardLayout(
                    entry_count,
                    slot_count,
                    bucket_count,
                    raw_key_bytes,
                    raw_data_bytes,
                    plan
                ))
            // GCOVR_EXCL_BR_STOP
            {
                throw std::invalid_argument("Blackboard: shared-memory layout size overflow"); // GCOVR_EXCL_LINE
            }

            std::unique_ptr<scope_t> parent_scope;
            if (!staging.parent_name.empty())
            {
                parent_scope = Blackboard::attach(staging.parent_name, 1U);
                for (const auto& item: staging.entries)
                {
                    if (item.type == entry_type_t::ParentLink)
                    {
                        const auto target = parent_scope->resolveValue(item.parent_key);
                        if (target.entry == nullptr
                            || !target.scope->storage.isSlotValid(target.entry))
                        {
                            throw std::out_of_range(
                                "Blackboard: alias target key does not exist in parent chain"
                            );
                        }
                    }
                }
            }

            const std::string encoded = details::encodeBlackboardShmName(staging.name);
            osal::SHM<osal::SHMType::Normal> region(
                encoded,
                static_cast<std::size_t>(plan.total_bytes),
                open_mode
            );
            if (!region.isOwner()) // GCOVR_EXCL_BR_LINE
            {
                throw std::runtime_error("Blackboard: failed to acquire exclusive ownership"); // GCOVR_EXCL_LINE
            }
            if (parent_scope != nullptr)
            {
                const osal::SharedObjectIdentity self_id = region.getID();
                for (const scope_t* cur = parent_scope.get(); cur != nullptr;
                     cur = cur->parent.get())
                {
                    if (cur->storage.shm.getID() == self_id)
                    {
                        throw std::runtime_error("Blackboard: cyclic parent hierarchy detected");
                    }
                }
            }
            if (!region.tryLockRange(details::kBBOwnerLockOffset, 1U)) // GCOVR_EXCL_BR_LINE
            {
                throw std::runtime_error("Blackboard: failed to acquire owner liveness OFD lock"); // GCOVR_EXCL_LINE
            }

            std::byte* base = region.getData();
            std::memset(base, 0, static_cast<std::size_t>(plan.total_bytes));

            auto* hdr = ::new (base) header_t {};
            hdr->total_bytes = plan.total_bytes;
            hdr->entry_count = plan.entry_count;
            hdr->slot_count = plan.slot_count;
            hdr->bucket_count = plan.bucket_count;
            hdr->key_pool_bytes = plan.key_pool_bytes;
            hdr->data_pool_bytes = plan.data_pool_bytes;
            hdr->parent_name_len = static_cast<std::uint32_t>(staging.parent_name.size());
            hdr->buckets_offset = plan.buckets_offset;
            hdr->entries_offset = plan.entries_offset;
            hdr->ctrl_slots_offset = plan.ctrl_slots_offset;
            hdr->key_pool_offset = plan.key_pool_offset;
            hdr->data_pool_offset = plan.data_pool_offset;
            hdr->parent_name_offset = 0U;
            hdr->bb_state.store(bb_state_t::Active, std::memory_order_relaxed);

            auto* buckets = reinterpret_cast<std::uint32_t*>(
                base + static_cast<std::size_t>(plan.buckets_offset)
            );
            for (std::uint32_t i = 0U; i < plan.bucket_count; ++i)
            {
                buckets[i] = details::kBBEmptyBucket;
            }

            std::byte* entries_base = base + static_cast<std::size_t>(plan.entries_offset);
            std::byte* ctrl_slots_base = base + static_cast<std::size_t>(plan.ctrl_slots_offset);
            char* key_pool =
                reinterpret_cast<char*>(base + static_cast<std::size_t>(plan.key_pool_offset));
            std::byte* data_pool = base + static_cast<std::size_t>(plan.data_pool_offset);

            std::uint32_t key_cursor = 0U;
            if (!staging.parent_name.empty())
            {
                std::memcpy(key_pool, staging.parent_name.data(), staging.parent_name.size());
                key_cursor = static_cast<std::uint32_t>(staging.parent_name.size());
            }

            std::uint32_t data_cursor = 0U;
            std::uint32_t next_slot_idx = 0U;
            const std::uint32_t bucket_mask = plan.bucket_count - 1U;
            const std::int64_t init_now_ns = osal::MonotonicTimePoint::now().nanoseconds();

            for (std::uint32_t idx = 0U; idx < plan.entry_count; ++idx)
            {
                const auto& item = staging.entries[idx];
                const std::uint64_t key_hash = layout::fnv1a64(item.key);

                auto* entry = ::new (entries_base + static_cast<std::size_t>(idx) * sizeof(entry_t))
                    entry_t {};
                entry->key_hash = key_hash;
                entry->key_offset = key_cursor;
                entry->key_len = static_cast<std::uint32_t>(item.key.size());
                std::memcpy(key_pool + key_cursor, item.key.data(), item.key.size());
                key_cursor += static_cast<std::uint32_t>(item.key.size());

                if (item.type == entry_type_t::ParentLink)
                {
                    entry->type_id = 0ULL;
                    entry->value_offset = key_cursor;
                    entry->value_size = static_cast<std::uint32_t>(item.parent_key.size());
                    entry->value_align = 0U;
                    entry->slot_stride = 0U;
                    entry->slot_index = details::kBBInvalidSlotIndex;
                    entry->type = entry_type_t::ParentLink;
                    std::memcpy(
                        key_pool + key_cursor,
                        item.parent_key.data(),
                        item.parent_key.size()
                    );
                    key_cursor += static_cast<std::uint32_t>(item.parent_key.size());
                }
                else
                {
                    const std::uint32_t slot_idx = next_slot_idx++;
                    const std::uint32_t stride =
                        static_cast<std::uint32_t>(utils::alignUp(item.value_size, kCacheLineSize));

                    entry->type_id = item.type_id;
                    entry->value_offset = data_cursor;
                    entry->value_size = item.value_size;
                    entry->value_align = item.value_align;
                    entry->slot_stride = stride;
                    entry->slot_index = slot_idx;
                    entry->type = entry_type_t::LocalData;

                    auto* ctrl = ::new (
                        ctrl_slots_base + static_cast<std::size_t>(slot_idx) * sizeof(ctrl_slot_t)
                    ) ctrl_slot_t {};

                    utils::details::seqlockAtomicStoreBytes(
                        data_pool + data_cursor,
                        item.initial_bytes.data(),
                        item.initial_bytes.size()
                    );
                    ctrl->timestamp_ns[0].store(init_now_ns, std::memory_order_relaxed);
                    ctrl->expiration_ns[0].store(item.expiration_ns, std::memory_order_relaxed);
                    ctrl->slot_seq[0].store(2ULL, std::memory_order_relaxed);
                    ctrl->timestamp_ns[1].store(0, std::memory_order_relaxed);
                    ctrl->expiration_ns[1].store(0, std::memory_order_relaxed);
                    ctrl->slot_seq[1].store(0ULL, std::memory_order_relaxed);
                    ctrl->count.store(1ULL, std::memory_order_relaxed);

                    data_cursor += stride * 2U;
                }

                std::size_t bslot = static_cast<std::size_t>(key_hash & bucket_mask);
                while (buckets[bslot] != details::kBBEmptyBucket)
                {
                    bslot = (bslot + 1U) & bucket_mask;
                }
                buckets[bslot] = idx;
            }

            /* publish magic last with release so attaching peers observe the complete schema */
            hdr->magic.store(kMagic, std::memory_order_release);

            auto scope = std::make_unique<scope_t>(
                staging.name,
                std::move(parent_scope),
                std::move(region)
            );
            scope->storage.bindPointers(hdr);
            return scope;
        }
    };

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline Blackboard::slot_view_t<T>::slot_view_t(
        const entry_t* entry,
        ctrl_slot_t* ctrl,
        std::byte* base_buf
    ) noexcept:
        entry_(entry),
        ctrl_(ctrl),
        base_buf_(base_buf)
    {}

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline bool Blackboard::slot_view_t<T>::check() const noexcept
    {
        return entry_ != nullptr && ctrl_ != nullptr && base_buf_ != nullptr
            && entry_->type == entry_type_t::LocalData
            && entry_->type_id == layout::getTypeID<T>() && entry_->value_size == sizeof(T)
            && entry_->value_align == alignof(T);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::uint64_t Blackboard::slot_view_t<T>::writeUnchecked(
        ctrl_slot_t* ctrl,
        std::byte* base_buf,
        std::uint32_t slot_stride,
        const T& value,
        osal::Duration expiration,
        osal::MonotonicTimePoint now
    ) noexcept
    {
        const std::uint64_t cur_count = ctrl->count.load(std::memory_order_relaxed);
        const std::size_t next_buf = static_cast<std::size_t>(cur_count & 1ULL);

        /* recover cleanly if a prior writer died mid-write on next_buf leaving an odd slot_seq */
        const std::uint64_t old_seq = ctrl->slot_seq[next_buf].load(std::memory_order_relaxed);
        const std::uint64_t start_seq =
            (old_seq & 1ULL) != 0ULL ? (old_seq + 2ULL) : (old_seq + 1ULL);

        ctrl->slot_seq[next_buf].store(start_seq, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);

        utils::details::seqlockAtomicStoreBytes(
            base_buf + next_buf * static_cast<std::size_t>(slot_stride),
            &value,
            sizeof(T)
        );
        ctrl->timestamp_ns[next_buf].store(now.nanoseconds(), std::memory_order_relaxed);
        ctrl->expiration_ns[next_buf].store(expiration.nanoseconds(), std::memory_order_relaxed);

        const std::uint64_t next_count = cur_count + 1ULL;
        ctrl->slot_seq[next_buf].store(start_seq + 1ULL, std::memory_order_release);
        ctrl->count.store(next_count, std::memory_order_release);
        return next_count;
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::uint64_t Blackboard::slot_view_t<T>::write(
        const T& value,
        osal::Duration expiration,
        osal::MonotonicTimePoint now
    ) noexcept
    {
        return writeUnchecked(ctrl_, base_buf_, entry_->slot_stride, value, expiration, now);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::optional<Blackboard::SlotSnapshot<T>>
    Blackboard::slot_view_t<T>::readWithMetaUnchecked(
        ctrl_slot_t* ctrl,
        std::byte* base_buf,
        std::uint32_t slot_stride,
        const osal::MonotonicTimePoint* explicit_now
    ) noexcept
    {
        std::optional<osal::MonotonicTimePoint> cached_now {};
        for (std::size_t attempt = 0U; attempt < utils::details::kSeqlockMaxAttempts; ++attempt)
        {
            const std::uint64_t cur_count = ctrl->count.load(std::memory_order_acquire);
            if (cur_count == 0ULL)
            {
                return std::nullopt;
            }
            const std::size_t buf_idx = static_cast<std::size_t>((cur_count - 1ULL) & 1ULL);
            const std::uint64_t s1 = ctrl->slot_seq[buf_idx].load(std::memory_order_acquire);
            if (s1 == 0ULL || (s1 & 1ULL) != 0ULL)
            {
                continue;
            }
            if (ctrl->count.load(std::memory_order_relaxed) != cur_count)
            {
                continue;
            }

            const std::int64_t ts_ns = ctrl->timestamp_ns[buf_idx].load(std::memory_order_relaxed);
            const std::int64_t exp_ns =
                ctrl->expiration_ns[buf_idx].load(std::memory_order_relaxed);
            if (details::isExpiredTimestampLazy(ts_ns, exp_ns, explicit_now, cached_now))
            {
                std::atomic_thread_fence(std::memory_order_acquire);
                if (ctrl->slot_seq[buf_idx].load(std::memory_order_relaxed) == s1)
                {
                    return std::nullopt;
                }
                continue;
            }

            alignas(T) std::array<std::byte, sizeof(T)> raw {};
            utils::details::seqlockAtomicLoadBytes(
                raw.data(),
                base_buf + buf_idx * static_cast<std::size_t>(slot_stride),
                sizeof(T)
            );
            std::atomic_thread_fence(std::memory_order_acquire);
            if (ctrl->slot_seq[buf_idx].load(std::memory_order_relaxed) == s1)
            {
                return SlotSnapshot<T> { std::bit_cast<T>(raw), cur_count, ts_ns, exp_ns };
            }
        }
        return std::nullopt;
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::optional<Blackboard::SlotSnapshot<T>> Blackboard::slot_view_t<T>::readWithMeta(
        const osal::MonotonicTimePoint* explicit_now
    ) const noexcept
    {
        if (!check())
        {
            return std::nullopt;
        }
        return readWithMetaUnchecked(ctrl_, base_buf_, entry_->slot_stride, explicit_now);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::optional<T> Blackboard::slot_view_t<T>::read(
        const osal::MonotonicTimePoint* explicit_now
    ) const noexcept
    {
        auto snapshot = readWithMeta(explicit_now);
        if (!snapshot.has_value())
        {
            return std::nullopt;
        }
        return snapshot->value;
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::uint64_t Blackboard::SlotHandle<T>::getCount() const noexcept
    {
        if (!isValid())
        {
            return 0ULL;
        }
        return ctrl_->count.load(std::memory_order_acquire);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::optional<std::remove_const_t<T>> Blackboard::SlotHandle<T>::read() const noexcept
    {
        auto snapshot = readWithMeta();
        if (!snapshot.has_value())
        {
            return std::nullopt;
        }
        return snapshot->value;
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::optional<std::remove_const_t<T>> Blackboard::SlotHandle<T>::read(
        osal::MonotonicTimePoint now
    ) const noexcept
    {
        auto snapshot = readWithMeta(now);
        if (!snapshot.has_value())
        {
            return std::nullopt;
        }
        return snapshot->value;
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::optional<Blackboard::SlotSnapshot<std::remove_const_t<T>>>
    Blackboard::SlotHandle<T>::readWithMeta() const noexcept
    {
        if (!isValid())
        {
            return std::nullopt;
        }
        return slot_view_t<ValueType>::readWithMetaUnchecked(
            ctrl_,
            base_buf_,
            slot_stride_,
            nullptr
        );
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::optional<Blackboard::SlotSnapshot<std::remove_const_t<T>>>
    Blackboard::SlotHandle<T>::readWithMeta(osal::MonotonicTimePoint now) const noexcept
    {
        if (!isValid())
        {
            return std::nullopt;
        }
        return slot_view_t<ValueType>::readWithMetaUnchecked(ctrl_, base_buf_, slot_stride_, &now);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::optional<std::remove_const_t<T>> Blackboard::SlotHandle<T>::readIfChangedImpl(
        std::uint64_t& last_count,
        const osal::MonotonicTimePoint* explicit_now
    ) const noexcept
    {
        if (!isValid())
        {
            return std::nullopt;
        }
        const std::uint64_t cur_count = ctrl_->count.load(std::memory_order_acquire);
        if (cur_count == 0ULL || cur_count == last_count)
        {
            return std::nullopt;
        }
        auto snapshot = slot_view_t<ValueType>::readWithMetaUnchecked(
            ctrl_,
            base_buf_,
            slot_stride_,
            explicit_now
        );
        if (!snapshot.has_value())
        {
            return std::nullopt;
        }
        last_count = snapshot->count;
        return snapshot->value;
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::optional<std::remove_const_t<T>> Blackboard::SlotHandle<T>::readIfChanged(
        std::uint64_t& last_count
    ) const noexcept
    {
        return readIfChangedImpl(last_count, nullptr);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::optional<std::remove_const_t<T>> Blackboard::SlotHandle<T>::readIfChanged(
        std::uint64_t& last_count,
        osal::MonotonicTimePoint now
    ) const noexcept
    {
        return readIfChangedImpl(last_count, &now);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline bool Blackboard::SlotHandle<T>::isExpired() const noexcept
    {
        if (!isValid())
        {
            return true;
        }
        return storage_t::isSlotExpired(ctrl_, nullptr);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline bool Blackboard::SlotHandle<T>::isExpired(osal::MonotonicTimePoint now) const noexcept
    {
        if (!isValid())
        {
            return true;
        }
        return storage_t::isSlotExpired(ctrl_, &now);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline std::uint64_t Blackboard::SlotHandle<T>::write(
        const ValueType& value,
        osal::Duration expiration,
        osal::MonotonicTimePoint now
    )
        requires(!kIsConst)
    {
        if (!isValid())
        {
            throw std::logic_error(
                "Blackboard::SlotHandle: cannot write through an invalid handle"
            );
        }
        storage_->ensureSlotWriteLock(slot_index_);
        return slot_view_t<ValueType>::writeUnchecked(
            ctrl_,
            base_buf_,
            slot_stride_,
            value,
            expiration,
            now
        );
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline void Blackboard::SlotHandle<T>::releaseWrite() noexcept
        requires(!kIsConst)
    {
        if (!isValid())
        {
            return;
        }
        storage_->releaseSlotWriteLock(slot_index_);
    }

    inline Blackboard::Blackboard(Blackboard&&) noexcept = default;

    inline Blackboard& Blackboard::operator=(Blackboard&&) noexcept = default;

    inline Blackboard::~Blackboard() = default;

    inline std::unique_ptr<Blackboard::scope_t>
    Blackboard::attach(std::string_view name, std::size_t depth)
    {
        scope_t::visited_chain_t visited {};
        return scope_t::attachImpl(name, depth, visited);
    }

    inline Blackboard::Blackboard(std::string_view name)
    {
        (void)details::encodeBlackboardShmName(name);
        staging_ = std::make_unique<staging_t>();
        staging_->name = std::string(name);
    }

    inline Blackboard::Blackboard(std::string_view name, std::string_view parent_name)
    {
        if (parent_name.empty())
        {
            throw std::invalid_argument("Blackboard: parent_name must not be empty");
        }
        if (name == parent_name)
        {
            throw std::invalid_argument("Blackboard: segment cannot be its own parent");
        }
        (void)details::encodeBlackboardShmName(name);
        (void)details::encodeBlackboardShmName(parent_name);

        staging_ = std::make_unique<staging_t>();
        staging_->name = std::string(name);
        staging_->parent_name = std::string(parent_name);
    }

    inline Blackboard::Blackboard(std::string_view name, osal::SHMOpenMode open_mode)
    {
        if (open_mode != osal::SHMOpenMode::OpenExisting)
        {
            throw std::invalid_argument(
                "Blackboard: attaching constructor requires SHMOpenMode::OpenExisting"
            );
        }
        scope_ = attach(name, 0U);
    }

    inline Blackboard::Blackboard(
        std::string_view name,
        std::string_view parent_name,
        osal::SHMOpenMode open_mode
    )
    {
        if (open_mode != osal::SHMOpenMode::OpenExisting)
        {
            throw std::invalid_argument(
                "Blackboard: attaching constructor requires SHMOpenMode::OpenExisting"
            );
        }
        if (parent_name.empty())
        {
            throw std::invalid_argument("Blackboard: parent_name must not be empty");
        }
        if (name == parent_name)
        {
            throw std::invalid_argument("Blackboard: segment cannot be its own parent");
        }
        (void)details::encodeBlackboardShmName(parent_name);

        auto attached = attach(name, 0U);
        scope_t::verifyExpectedParent(*attached, parent_name);
        scope_ = std::move(attached);
    }

    template<typename T>
        requires(layout::RawPODMessageCpt<T> && !std::is_convertible_v<const T&, std::string_view>)
    inline Blackboard&
    Blackboard::add(std::string_view key, const T& initial_value, osal::Duration expiration)
    {
        if (staging_ == nullptr || scope_ != nullptr)
        {
            throw std::logic_error("Blackboard: add() is only valid before create()");
        }
        if (key.empty())
        {
            throw std::invalid_argument("Blackboard: key must not be empty");
        }
        if (staging_->hasKey(key))
        {
            throw std::invalid_argument("Blackboard: duplicate key in schema");
        }

        staging_t::staged_entry_t item {};
        item.type = entry_type_t::LocalData;
        item.key = std::string(key);
        item.type_id = layout::getTypeID<T>();
        item.value_size = static_cast<std::uint32_t>(sizeof(T));
        item.value_align = static_cast<std::uint32_t>(alignof(T));
        item.expiration_ns = expiration.nanoseconds();
        item.initial_bytes.resize(sizeof(T));
        std::memcpy(item.initial_bytes.data(), &initial_value, sizeof(T));
        staging_->entries.push_back(std::move(item));
        return *this;
    }

    inline Blackboard& Blackboard::add(std::string_view local_key, std::string_view parent_key)
    {
        if (staging_ == nullptr || scope_ != nullptr)
        {
            throw std::logic_error("Blackboard: add() is only valid before create()");
        }
        if (staging_->parent_name.empty())
        {
            throw std::invalid_argument("Blackboard: alias entry requires a parent blackboard");
        }
        if (local_key.empty() || parent_key.empty())
        {
            throw std::invalid_argument("Blackboard: alias keys must not be empty");
        }
        if (staging_->hasKey(local_key))
        {
            throw std::invalid_argument("Blackboard: duplicate key in schema");
        }

        staging_t::staged_entry_t item {};
        item.type = entry_type_t::ParentLink;
        item.key = std::string(local_key);
        item.parent_key = std::string(parent_key);
        staging_->entries.push_back(std::move(item));
        return *this;
    }

    inline void Blackboard::create(osal::SHMOpenMode open_mode)
    {
        if (staging_ == nullptr || scope_ != nullptr)
        {
            throw std::logic_error("Blackboard: segment is already initialized or moved-from");
        }
        auto created = scope_t::createFromStaging(*staging_, open_mode);
        scope_ = std::move(created);
        staging_.reset();
    }

    template<typename SelfT>
    inline auto Blackboard::resolveValidatedEntry(SelfT& self, std::string_view key)
    {
        if (self.scope_ == nullptr)
        {
            throw std::logic_error("Blackboard: cannot access slot before create() or after move");
        }
        if (key.empty())
        {
            throw std::invalid_argument("Blackboard: key must not be empty");
        }

        const auto resolved = self.scope_->resolveValue(key);
        if (resolved.entry == nullptr)
        {
            throw std::out_of_range("Blackboard: key does not exist in frozen schema");
        }
        auto& target_storage = resolved.scope->storage;
        if (!target_storage.isSlotValid(resolved.entry))
        {
            throw std::runtime_error("Blackboard: entry slot metadata out of bounds");
        }
        return std::pair { &target_storage, resolved.entry };
    }

    template<typename T, typename SelfT>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline Blackboard::SlotHandle<T> Blackboard::resolveSlot(SelfT& self, std::string_view key)
    {
        const auto [target_storage, entry] = resolveValidatedEntry(self, key);

        using ValueType = std::remove_const_t<T>;
        ctrl_slot_t* ctrl = &target_storage->ctrl_slots[entry->slot_index];
        std::byte* base_buf = target_storage->data_pool + entry->value_offset;
        const slot_view_t<ValueType> view(entry, ctrl, base_buf);
        if (!view.check())
        {
            throw std::runtime_error("Blackboard: type mismatch for existing key");
        }

        return SlotHandle<T>(target_storage, ctrl, base_buf, entry->slot_stride, entry->slot_index);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline Blackboard::SlotHandle<T> Blackboard::resolve(std::string_view key)
    {
        return resolveSlot<T>(*this, key);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<std::remove_const_t<T>>
    inline Blackboard::SlotHandle<const std::remove_const_t<T>> Blackboard::resolve(
        std::string_view key
    ) const
    {
        return resolveSlot<const std::remove_const_t<T>>(*this, key);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline void Blackboard::set(std::string_view key, const T& value, osal::Duration expiration)
    {
        (void)resolveSlot<T>(*this, key).write(value, expiration);
    }

    inline void Blackboard::releaseWrite(std::string_view key)
    {
        const auto [target_storage, entry] = resolveValidatedEntry(*this, key);
        target_storage->releaseSlotWriteLock(entry->slot_index);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::optional<T> Blackboard::getImpl(
        std::string_view key,
        const osal::MonotonicTimePoint* explicit_now
    ) const noexcept
    {
        if (scope_ == nullptr)
        {
            return std::nullopt;
        }
        const auto resolved = scope_->resolveValue(key);
        if (resolved.entry == nullptr || !resolved.scope->storage.isSlotValid(resolved.entry))
        {
            return std::nullopt;
        }
        const auto& target_storage = resolved.scope->storage;
        const slot_view_t<T> view(
            resolved.entry,
            &target_storage.ctrl_slots[resolved.entry->slot_index],
            target_storage.data_pool + resolved.entry->value_offset
        );
        return view.read(explicit_now);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::optional<T> Blackboard::get(std::string_view key) const noexcept
    {
        return getImpl<T>(key, nullptr);
    }

    template<typename T>
        requires layout::RawPODMessageCpt<T>
    inline std::optional<T>
    Blackboard::get(std::string_view key, osal::MonotonicTimePoint now) const noexcept
    {
        return getImpl<T>(key, &now);
    }

    inline std::uint64_t Blackboard::getCount(std::string_view key) const noexcept
    {
        if (scope_ == nullptr)
        {
            return 0ULL;
        }
        const auto resolved = scope_->resolveValue(key);
        if (resolved.entry == nullptr || !resolved.scope->storage.isSlotValid(resolved.entry))
        {
            return 0ULL;
        }
        return resolved.scope->storage.ctrl_slots[resolved.entry->slot_index].count.load(
            std::memory_order_acquire
        );
    }

    inline bool Blackboard::has(std::string_view key) const noexcept
    {
        if (scope_ == nullptr)
        {
            return false;
        }
        const auto resolved = scope_->resolveValue(key);
        return resolved.entry != nullptr && resolved.scope->storage.isSlotValid(resolved.entry);
    }

    inline bool Blackboard::isExpiredImpl(
        std::string_view key,
        const osal::MonotonicTimePoint* explicit_now
    ) const noexcept
    {
        if (scope_ == nullptr)
        {
            return true;
        }
        const auto resolved = scope_->resolveValue(key);
        if (resolved.entry == nullptr || !resolved.scope->storage.isSlotValid(resolved.entry))
        {
            return true;
        }
        return storage_t::isSlotExpired(
            &resolved.scope->storage.ctrl_slots[resolved.entry->slot_index],
            explicit_now
        );
    }

    inline bool Blackboard::isExpired(std::string_view key) const noexcept
    {
        return isExpiredImpl(key, nullptr);
    }

    inline bool
    Blackboard::isExpired(std::string_view key, osal::MonotonicTimePoint now) const noexcept
    {
        return isExpiredImpl(key, &now);
    }

    inline bool Blackboard::hasParent() const noexcept
    {
        return scope_ != nullptr && scope_->parent != nullptr;
    }

    inline bool Blackboard::isOwner() const noexcept
    {
        return scope_ != nullptr && scope_->storage.shm.isOwner();
    }

    inline bool Blackboard::isSessionOk() const noexcept
    {
        if (scope_ == nullptr)
        {
            return false;
        }
        for (const scope_t* cur = scope_.get(); cur != nullptr; cur = cur->parent.get())
        {
            if (!cur->storage.isLocalSessionOk())
            {
                return false;
            }
        }
        return true;
    }

    inline std::string_view Blackboard::getName() const noexcept
    {
        if (scope_ != nullptr)
        {
            return std::string_view(scope_->name);
        }
        if (staging_ != nullptr)
        {
            return std::string_view(staging_->name);
        }
        return {};
    }

    inline std::size_t Blackboard::getEntryCount() const noexcept
    {
        if (scope_ == nullptr || scope_->storage.header == nullptr)
        {
            return 0U;
        }
        return static_cast<std::size_t>(scope_->storage.header->entry_count);
    }

    inline std::size_t Blackboard::getSlotCount() const noexcept
    {
        if (scope_ == nullptr || scope_->storage.header == nullptr)
        {
            return 0U;
        }
        return static_cast<std::size_t>(scope_->storage.header->slot_count);
    }

} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__BLACKBOARD_IMPL_HPP
