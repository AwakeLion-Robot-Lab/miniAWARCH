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
#include <mutex>
#include <new>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <sched.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace miniawarch {
namespace comm {
    namespace details {
#ifdef F_OFD_SETLK
        inline constexpr int kBbFOfdSetlk = F_OFD_SETLK;
#else
        inline constexpr int kBbFOfdSetlk = 37;
#endif
#ifdef F_OFD_SETLKW
        inline constexpr int kBbFOfdSetlkw = F_OFD_SETLKW;
#else
        inline constexpr int kBbFOfdSetlkw = 38;
#endif

        inline constexpr std::uint32_t kBbEmptyBucket = std::numeric_limits<std::uint32_t>::max();
        inline constexpr std::size_t kBbInvalidSlot = std::numeric_limits<std::size_t>::max();
        inline constexpr std::size_t kBbOwnerLockOffset = Blackboard::kHeaderSize - 2U;
        inline constexpr std::size_t kBbTableLockOffset = Blackboard::kHeaderSize - 1U;
        inline constexpr std::size_t kBbEntryLockShards = 16U;
        inline constexpr int kBbMaxCreateAttempts = 16;
        inline constexpr osal::Duration kBbMagicWaitDeadline =
            osal::Duration::fromMilliseconds(50);
        inline constexpr osal::Duration kBbMagicBackoffSleep =
            osal::Duration::fromMicroseconds(50);

        struct bb_layout_plan_t {
            std::uint32_t max_entries { 0U };
            std::uint32_t bucket_count { 0U };
            std::uint32_t key_pool_bytes { 0U };
            std::uint32_t data_pool_bytes { 0U };
            std::uint64_t buckets_offset { 0ULL };
            std::uint64_t entries_offset { 0ULL };
            std::uint64_t key_pool_offset { 0ULL };
            std::uint64_t data_pool_offset { 0ULL };
            std::uint64_t total_bytes { 0ULL };
        };

        inline constexpr std::size_t kBbMaxOffSize =
            std::cmp_greater(
                std::numeric_limits<off_t>::max(),
                std::numeric_limits<std::size_t>::max()
            )
            ? std::numeric_limits<std::size_t>::max()
            : static_cast<std::size_t>(std::numeric_limits<off_t>::max());

        class bb_ofd_lock_guard_t {
        public:
            bb_ofd_lock_guard_t(int fd, std::size_t offset, std::size_t length):
                fd_(fd),
                offset_(offset),
                length_(length)
            {
                if (fd_ < 0 || length_ == 0U || offset_ > kBbMaxOffSize
                    || length_ > kBbMaxOffSize - offset_)
                {
                    throw std::invalid_argument("Blackboard: invalid OFD lock range");
                }
                if (applyOfdLock(fd_, kBbFOfdSetlkw, F_WRLCK, offset_, length_) == -1)
                {
                    throw std::system_error(
                        errno,
                        std::generic_category(),
                        "Blackboard: fcntl(F_OFD_SETLKW) failed"
                    );
                }
            }

            ~bb_ofd_lock_guard_t()
            {
                (void)applyOfdLock(fd_, kBbFOfdSetlk, F_UNLCK, offset_, length_);
            }

            bb_ofd_lock_guard_t(const bb_ofd_lock_guard_t&) = delete;
            bb_ofd_lock_guard_t& operator=(const bb_ofd_lock_guard_t&) = delete;

        private:
            static int applyOfdLock(
                int fd,
                int cmd,
                short type,
                std::size_t offset,
                std::size_t length
            ) noexcept
            {
                struct ::flock fl {};
                fl.l_type = type;
                fl.l_whence = SEEK_SET;
                fl.l_start = static_cast<off_t>(offset);
                fl.l_len = static_cast<off_t>(length);
                fl.l_pid = 0;

                int rc = 0;
                do
                {
                    rc = ::fcntl(fd, cmd, &fl);
                } while (rc == -1 && errno == EINTR);
                return rc;
            }

            int fd_ { -1 };
            std::size_t offset_ { 0U };
            std::size_t length_ { 0U };
        };

        [[nodiscard]] inline std::string encodeBlackboardShmName(std::string_view name)
        {
            return "bb_" + layout::encodeTopicShmName(name);
        }

        [[nodiscard]] inline bool isValidBlackboardOptionMode(osal::SHMOpenMode mode) noexcept
        {
            return mode == osal::SHMOpenMode::CreateExclusive
                || mode == osal::SHMOpenMode::CreateOrRecover
                || mode == osal::SHMOpenMode::OpenExisting;
        }

        [[nodiscard]] inline bool computeBlackboardLayout(
            std::size_t max_entries,
            std::size_t bucket_count,
            std::size_t key_pool_bytes,
            std::size_t data_pool_bytes,
            bb_layout_plan_t& out
        ) noexcept
        {
            constexpr std::size_t kMaxU32 =
                static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());
            constexpr std::size_t kMaxOff = kBbMaxOffSize;

            if (max_entries < 2U || max_entries > kMaxU32 / 2U)
            {
                return false;
            }
            if (!utils::isPow2Capacity(bucket_count) || bucket_count > kMaxU32
                || bucket_count < max_entries * 2U)
            {
                return false;
            }
            if (key_pool_bytes == 0U || data_pool_bytes == 0U)
            {
                return false;
            }

            const std::size_t key_aligned =
                utils::alignUp(key_pool_bytes, Blackboard::kCacheLineSize);
            const std::size_t data_aligned =
                utils::alignUp(data_pool_bytes, Blackboard::kCacheLineSize);
            if (key_aligned == 0U || data_aligned == 0U || key_aligned > kMaxU32
                || data_aligned > kMaxU32)
            {
                return false;
            }

            if (bucket_count > kMaxOff / sizeof(std::atomic<std::uint32_t>))
            {
                return false;
            }
            const std::size_t buckets_bytes = utils::alignUp(
                bucket_count * sizeof(std::atomic<std::uint32_t>),
                Blackboard::kCacheLineSize
            );
            if (buckets_bytes == 0U || buckets_bytes > kMaxOff - Blackboard::kHeaderSize)
            {
                return false;
            }
            const std::size_t entries_offset = Blackboard::kHeaderSize + buckets_bytes;

            if (max_entries > (kMaxOff - entries_offset) / Blackboard::kCacheLineSize)
            {
                return false;
            }
            const std::size_t entries_bytes = max_entries * Blackboard::kCacheLineSize;
            const std::size_t key_pool_offset = entries_offset + entries_bytes;

            if (key_aligned > kMaxOff - key_pool_offset)
            {
                return false;
            }
            const std::size_t data_pool_offset = key_pool_offset + key_aligned;

            if (data_aligned > kMaxOff - data_pool_offset)
            {
                return false;
            }
            const std::size_t total_bytes = data_pool_offset + data_aligned;

            out.max_entries = static_cast<std::uint32_t>(max_entries);
            out.bucket_count = static_cast<std::uint32_t>(bucket_count);
            out.key_pool_bytes = static_cast<std::uint32_t>(key_aligned);
            out.data_pool_bytes = static_cast<std::uint32_t>(data_aligned);
            out.buckets_offset = static_cast<std::uint64_t>(Blackboard::kHeaderSize);
            out.entries_offset = static_cast<std::uint64_t>(entries_offset);
            out.key_pool_offset = static_cast<std::uint64_t>(key_pool_offset);
            out.data_pool_offset = static_cast<std::uint64_t>(data_pool_offset);
            out.total_bytes = static_cast<std::uint64_t>(total_bytes);
            return true;
        }

        [[nodiscard]] inline bb_layout_plan_t buildLayoutPlan(const BlackboardOption& option)
        {
            if (option.max_entries < 2U
                || option.max_entries > std::numeric_limits<std::size_t>::max() / 2U)
            {
                throw std::invalid_argument("Blackboard: max_entries must be >= 2");
            }
            const std::size_t bucket_count = utils::roundUpPow2(option.max_entries * 2U);
            bb_layout_plan_t plan {};
            if (!computeBlackboardLayout(
                    option.max_entries,
                    bucket_count,
                    option.key_pool_bytes,
                    option.data_pool_bytes,
                    plan
                ))
            {
                throw std::invalid_argument(
                    "Blackboard: invalid budget option or shared-memory size overflow"
                );
            }
            return plan;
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
    } // namespace details

    struct alignas(Blackboard::kCacheLineSize) Blackboard::header_t {
        std::atomic<std::uint64_t> magic;
        std::uint64_t total_bytes;
        std::uint32_t max_entries;
        std::uint32_t bucket_count;
        std::uint32_t key_pool_bytes;
        std::uint32_t data_pool_bytes;
        std::uint64_t buckets_offset;
        std::uint64_t entries_offset;
        std::uint64_t key_pool_offset;
        std::uint64_t data_pool_offset;

        alignas(kCacheLineSize) std::atomic<std::uint32_t> entry_count;
        std::atomic<std::uint32_t> key_bump;
        std::atomic<std::uint32_t> data_bump;
        std::atomic<bb_state_t> bb_state;
        std::uint32_t parent_name_offset;
        std::uint32_t parent_name_len;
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
        entry_kind_t kind;
        std::atomic<std::uint64_t> seq;
        std::atomic<std::int64_t> timestamp_ns;
        std::atomic<std::int64_t> expiration_ns;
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
            offsetof(header_t, entries_offset) == 40U,
            "Blackboard::header_t::entries_offset must reside at byte offset 40"
        );
        static_assert(
            offsetof(header_t, entry_count) == kCacheLineSize,
            "Blackboard::header_t::entry_count must begin on cache line 1"
        );
        static_assert(
            offsetof(header_t, bb_state) == kCacheLineSize + 12U,
            "Blackboard::header_t::bb_state must reside at byte offset 76"
        );
        static_assert(
            offsetof(header_t, reserved1) <= details::kBbOwnerLockOffset
                && details::kBbOwnerLockOffset < details::kBbTableLockOffset
                && details::kBbTableLockOffset < kHeaderSize,
            "Blackboard OFD lock bytes must fit disjointly inside header_t::reserved1"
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
            offsetof(entry_t, seq) == 40U,
            "Blackboard::entry_t::seq must reside at byte offset 40"
        );
        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free
                && std::atomic<std::int64_t>::is_always_lock_free
                && std::atomic<std::uint32_t>::is_always_lock_free
                && sizeof(std::atomic<bb_state_t>) == sizeof(std::uint32_t)
                && std::atomic<bb_state_t>::is_always_lock_free,
            "Blackboard shared-memory atomics must be lock-free"
        );

        osal::SHM<osal::SHMType::Normal> shm;
        header_t* header { nullptr };
        std::atomic<std::uint32_t>* buckets { nullptr };
        entry_t* entries { nullptr };
        char* key_pool { nullptr };
        std::byte* data_pool { nullptr };
        std::uint32_t bucket_mask { 0U };
        std::mutex local_table_mutex;
        std::array<std::mutex, details::kBbEntryLockShards> local_entry_mutexes;

        explicit storage_t(osal::SHM<osal::SHMType::Normal>&& region) noexcept:
            shm(std::move(region))
        {}

        ~storage_t()
        {
            if (header != nullptr && shm.isOwner())
            {
                header->bb_state.store(bb_state_t::Closed, std::memory_order_release);
                (void)shm.unlockRange(details::kBbOwnerLockOffset, 1U);
            }
        }

        storage_t(const storage_t&) = delete;
        storage_t& operator=(const storage_t&) = delete;

        [[nodiscard]] static const char*
        validateHeader(const header_t* hdr, std::size_t mapped_size, const std::byte* base) noexcept
        {
            if (hdr == nullptr || mapped_size < kHeaderSize)
            {
                return "Blackboard: shared-memory segment smaller than header";
            }
            if ((hdr->key_pool_bytes % kCacheLineSize) != 0U
                || (hdr->data_pool_bytes % kCacheLineSize) != 0U)
            {
                return "Blackboard: pool byte budget is not 64-byte aligned";
            }

            details::bb_layout_plan_t expected {};
            if (!details::computeBlackboardLayout(
                    hdr->max_entries,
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
            if (hdr->parent_name_len > 0U && base == nullptr)
            {
                return "Blackboard: invalid mapped base address";
            }
            return nullptr;
        }

        [[nodiscard]] static bool
        isEntryExpired(const entry_t* entry, osal::MonotonicTimePoint now) noexcept
        {
            if (entry == nullptr)
            {
                return true;
            }
            for (std::size_t attempt = 0U; attempt < utils::details::kSeqlockMaxAttempts; ++attempt)
            {
                const std::uint64_t s1 = entry->seq.load(std::memory_order_acquire);
                if (s1 == 0ULL || (s1 & 1ULL) != 0ULL)
                {
                    continue;
                }
                const std::int64_t ts_ns = entry->timestamp_ns.load(std::memory_order_relaxed);
                const std::int64_t exp_ns = entry->expiration_ns.load(std::memory_order_relaxed);
                std::atomic_thread_fence(std::memory_order_acquire);
                const std::uint64_t s2 = entry->seq.load(std::memory_order_relaxed);
                if (s1 == s2)
                {
                    return details::isExpiredTimestamp(ts_ns, exp_ns, now);
                }
            }
            return true;
        }

        void bindPointers(header_t* hdr) noexcept
        {
            std::byte* base = shm.getData();
            header = std::launder(hdr);
            buckets = std::launder(
                reinterpret_cast<std::atomic<std::uint32_t>*>(
                    base + static_cast<std::size_t>(header->buckets_offset)
                )
            );
            entries = std::launder(
                reinterpret_cast<entry_t*>(base + static_cast<std::size_t>(header->entries_offset))
            );
            key_pool =
                reinterpret_cast<char*>(base + static_cast<std::size_t>(header->key_pool_offset));
            data_pool = base + static_cast<std::size_t>(header->data_pool_offset);
            bucket_mask = header->bucket_count - 1U;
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

        [[nodiscard]] bool
        isMatchingAlias(const entry_t* entry, std::string_view target) const noexcept
        {
            return entry != nullptr && entry->kind == entry_kind_t::Alias
                && aliasTargetView(entry) == target;
        }

        [[nodiscard]] bool isValueRangeValid(const entry_t* entry) const noexcept
        {
            return entry != nullptr && header != nullptr
                && entry->value_offset <= header->data_pool_bytes
                && entry->value_size <= header->data_pool_bytes - entry->value_offset;
        }

        [[nodiscard]] std::string_view recordedParentName() const noexcept
        {
            if (header == nullptr || header->parent_name_len == 0U
                || header->parent_name_offset > header->key_pool_bytes
                || header->parent_name_len > header->key_pool_bytes - header->parent_name_offset)
            {
                return {};
            }
            return std::string_view(
                key_pool + header->parent_name_offset,
                header->parent_name_len
            );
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
            if (!shm.isOwner() && !shm.isRangeLocked(details::kBbOwnerLockOffset, 1U))
            {
                return false;
            }
            return !shm.isBackingReplaced();
        }

        void prepareSlotAllocation(
            std::size_t bucket_slot,
            std::size_t key_bytes,
            std::uint32_t& out_idx,
            std::uint32_t& out_key_off,
            std::size_t extra_key_bytes = 0U
        ) const
        {
            const std::uint32_t new_idx = header->entry_count.load(std::memory_order_relaxed);
            if (new_idx >= header->max_entries)
            {
                throw std::length_error("Blackboard: max_entries capacity exhausted");
            }
            if (bucket_slot >= header->bucket_count)
            {
                throw std::runtime_error("Blackboard: hash table has no available bucket");
            }

            const std::uint32_t key_off = header->key_bump.load(std::memory_order_relaxed);
            if (key_off > header->key_pool_bytes)
            {
                throw std::runtime_error("Blackboard: corrupted key_bump exceeds key_pool_bytes");
            }
            const std::size_t key_avail =
                static_cast<std::size_t>(header->key_pool_bytes - key_off);
            if (key_bytes > key_avail || extra_key_bytes > key_avail - key_bytes)
            {
                throw std::length_error("Blackboard: key_pool_bytes capacity exhausted");
            }

            out_idx = new_idx;
            out_key_off = key_off;
        }

        struct lookup_result_t {
            std::uint32_t entry_idx { details::kBbEmptyBucket };
            std::size_t bucket_slot { details::kBbInvalidSlot };
            entry_t* entry { nullptr };
        };

        [[nodiscard]] lookup_result_t
        findEntry(std::string_view key, std::uint64_t key_hash) const noexcept
        {
            lookup_result_t result {};
            if (header == nullptr)
            {
                return result;
            }
            std::size_t slot = static_cast<std::size_t>(key_hash & bucket_mask);
            const std::size_t count = static_cast<std::size_t>(header->bucket_count);
            for (std::size_t step = 0U; step < count; ++step)
            {
                const std::uint32_t idx = buckets[slot].load(std::memory_order_acquire);
                if (idx == details::kBbEmptyBucket)
                {
                    result.bucket_slot = slot;
                    return result;
                }
                if (idx < header->max_entries)
                {
                    entry_t* candidate = &entries[idx];
                    if (candidate->key_hash == key_hash && candidate->key_len == key.size()
                        && candidate->key_offset <= header->key_pool_bytes
                        && candidate->key_len <= header->key_pool_bytes - candidate->key_offset
                        && std::memcmp(key_pool + candidate->key_offset, key.data(), key.size())
                            == 0)
                    {
                        result.entry_idx = idx;
                        result.bucket_slot = slot;
                        result.entry = candidate;
                        return result;
                    }
                }
                slot = (slot + 1U) & bucket_mask;
            }
            return result;
        }
    };

    struct Blackboard::scope_t {
        using visited_chain_t = std::array<osal::SharedObjectIdentity, kMaxHierarchyDepth + 1U>;

        struct resolved_value_t {
            const scope_t* scope { nullptr };
            entry_t* entry { nullptr };
        };

        std::string name;
        std::shared_ptr<scope_t> parent;
        storage_t storage;

        scope_t(
            std::string bb_name,
            std::shared_ptr<scope_t> parent_scope,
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
            const scope_t* cur = this;
            std::string_view cur_key = key;
            for (std::size_t hop = 0U; cur != nullptr && hop <= kMaxHierarchyDepth; ++hop)
            {
                const auto found = cur->storage.findEntry(cur_key, layout::fnv1a64(cur_key));
                if (found.entry != nullptr)
                {
                    if (found.entry->kind == entry_kind_t::Alias)
                    {
                        cur_key = cur->storage.aliasTargetView(found.entry);
                        if (cur_key.empty())
                        {
                            return {};
                        }
                        cur = cur->parent.get();
                        continue;
                    }
                    return resolved_value_t { cur, found.entry };
                }
                cur = cur->parent.get();
            }
            return {};
        }

        static void verifyExpectedParent(const scope_t& attached, std::string_view parent_name)
        {
            if (!parent_name.empty() && attached.storage.recordedParentName() != parent_name)
            {
                throw std::runtime_error(
                    "Blackboard: existing segment parent does not match parent_name"
                );
            }
        }

        [[nodiscard]] static std::optional<std::shared_ptr<scope_t>> attachImpl(
            std::string_view bb_name,
            std::size_t depth,
            bool blocking_wait,
            visited_chain_t& visited
        )
        {
            if (depth > kMaxHierarchyDepth)
            {
                throw std::runtime_error(
                    "Blackboard: parent hierarchy depth exceeds kMaxHierarchyDepth"
                );
            }

            const std::string encoded = details::encodeBlackboardShmName(bb_name);
            std::optional<osal::SHM<osal::SHMType::Normal>> region;
            if (blocking_wait)
            {
                region.emplace(encoded, 0U, osal::SHMOpenMode::OpenExisting);
            }
            else
            {
                region =
                    osal::SHM<osal::SHMType::Normal>::tryOpenExisting(encoded, kHeaderSize);
                if (!region)
                {
                    return std::nullopt;
                }
            }

            if (region->getSize() < kHeaderSize)
            {
                if (!blocking_wait)
                {
                    return std::nullopt;
                }
                throw std::runtime_error("Blackboard: shared-memory segment smaller than header");
            }

            const osal::SharedObjectIdentity id = region->getID();
            for (std::size_t i = 0U; i < depth; ++i)
            {
                if (visited[i].valid() && visited[i] == id)
                {
                    throw std::runtime_error("Blackboard: cyclic parent hierarchy detected");
                }
            }

            auto* hdr = std::launder(reinterpret_cast<header_t*>(region->getData()));

            bool ready = false;
            if (blocking_wait)
            {
                const osal::MonotonicTimePoint deadline =
                    osal::MonotonicTimePoint::now() + details::kBbMagicWaitDeadline;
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
                    if (++yields <= 64)
                    {
                        ::sched_yield();
                    }
                    else
                    {
                        osal::sleepFor(details::kBbMagicBackoffSleep);
                    }
                }
            }
            else
            {
                ready = hdr->magic.load(std::memory_order_acquire) == kMagic;
            }

            if (!ready)
            {
                if (!blocking_wait)
                {
                    return std::nullopt;
                }
                throw std::runtime_error("Blackboard: header magic not initialized");
            }

            if (hdr->bb_state.load(std::memory_order_acquire) != bb_state_t::Active
                || !region->isRangeLocked(details::kBbOwnerLockOffset, 1U)
                || region->isBackingUnlinked())
            {
                if (depth > 0U && blocking_wait)
                {
                    throw std::runtime_error(
                        "Blackboard: parent segment owner is inactive or closed"
                    );
                }
                return std::nullopt;
            }

            if (const char* err =
                    storage_t::validateHeader(hdr, region->getSize(), region->getData()))
            {
                throw std::runtime_error(err);
            }

            std::shared_ptr<scope_t> parent_scope;
            if (hdr->parent_name_len > 0U)
            {
                const char* key_pool = reinterpret_cast<const char*>(
                    region->getData() + static_cast<std::size_t>(hdr->key_pool_offset)
                );
                const std::string recorded_parent(
                    key_pool + hdr->parent_name_offset,
                    hdr->parent_name_len
                );
                visited[depth] = id;
                auto attached_parent =
                    attachImpl(recorded_parent, depth + 1U, blocking_wait, visited);
                visited[depth] = osal::SharedObjectIdentity {};
                if (!attached_parent)
                {
                    return std::nullopt;
                }
                parent_scope = std::move(*attached_parent);
            }

            auto scope = std::make_shared<scope_t>(
                std::string(bb_name),
                std::move(parent_scope),
                std::move(*region)
            );
            scope->storage.bindPointers(hdr);
            return scope;
        }

        [[nodiscard]] static std::shared_ptr<scope_t> createOrAttach(
            std::string_view bb_name,
            std::string_view parent_name,
            const BlackboardOption& option
        )
        {
            if (!details::isValidBlackboardOptionMode(option.open_mode))
            {
                throw std::invalid_argument("Blackboard: invalid SHMOpenMode");
            }

            const bool has_explicit_parent = !parent_name.empty();
            if (has_explicit_parent)
            {
                if (bb_name == parent_name)
                {
                    throw std::invalid_argument("Blackboard: segment cannot be its own parent");
                }
                (void)details::encodeBlackboardShmName(parent_name);
            }

            const std::string encoded = details::encodeBlackboardShmName(bb_name);
            if (option.open_mode == osal::SHMOpenMode::OpenExisting)
            {
                auto attached = Blackboard::attach(bb_name, 0U);
                verifyExpectedParent(*attached, parent_name);
                return attached;
            }

            const details::bb_layout_plan_t plan = details::buildLayoutPlan(option);
            if (has_explicit_parent && parent_name.size() > plan.key_pool_bytes)
            {
                throw std::length_error("Blackboard: parent_name exceeds key_pool_bytes");
            }

            std::shared_ptr<scope_t> parent_scope;
            if (has_explicit_parent)
            {
                parent_scope = Blackboard::attach(parent_name, 1U);
            }

            for (int attempt = 0; attempt < details::kBbMaxCreateAttempts; ++attempt)
            {
                try
                {
                    osal::SHM<osal::SHMType::Normal> region(
                        encoded,
                        static_cast<std::size_t>(plan.total_bytes),
                        option.open_mode
                    );
                    if (!region.isOwner())
                    {
                        throw std::runtime_error(
                            "Blackboard: failed to acquire exclusive segment ownership"
                        );
                    }
                    if (parent_scope != nullptr)
                    {
                        const osal::SharedObjectIdentity self_id = region.getID();
                        for (const scope_t* cur = parent_scope.get(); cur != nullptr;
                             cur = cur->parent.get())
                        {
                            if (cur->storage.shm.getID() == self_id)
                            {
                                throw std::runtime_error(
                                    "Blackboard: cyclic parent hierarchy detected"
                                );
                            }
                        }
                    }
                    if (!region.tryLockRange(details::kBbOwnerLockOffset, 1U))
                    {
                        throw std::runtime_error(
                            "Blackboard: failed to acquire owner liveness OFD lock"
                        );
                    }

                    std::byte* base = region.getData();
                    std::memset(base, 0, kHeaderSize);

                    auto* hdr = ::new (base) header_t {};
                    hdr->total_bytes = plan.total_bytes;
                    hdr->max_entries = plan.max_entries;
                    hdr->bucket_count = plan.bucket_count;
                    hdr->key_pool_bytes = plan.key_pool_bytes;
                    hdr->data_pool_bytes = plan.data_pool_bytes;
                    hdr->buckets_offset = plan.buckets_offset;
                    hdr->entries_offset = plan.entries_offset;
                    hdr->key_pool_offset = plan.key_pool_offset;
                    hdr->data_pool_offset = plan.data_pool_offset;
                    hdr->bb_state.store(bb_state_t::Active, std::memory_order_relaxed);

                    std::byte* buckets_base =
                        base + static_cast<std::size_t>(plan.buckets_offset);
                    for (std::uint32_t i = 0U; i < plan.bucket_count; ++i)
                    {
                        (void)::new (
                            buckets_base
                            + static_cast<std::size_t>(i) * sizeof(std::atomic<std::uint32_t>)
                        ) std::atomic<std::uint32_t> { details::kBbEmptyBucket };
                    }

                    std::byte* entries_base =
                        base + static_cast<std::size_t>(plan.entries_offset);
                    for (std::uint32_t i = 0U; i < plan.max_entries; ++i)
                    {
                        (void)::new (
                            entries_base + static_cast<std::size_t>(i) * sizeof(entry_t)
                        ) entry_t {};
                    }

                    if (has_explicit_parent)
                    {
                        char* key_pool = reinterpret_cast<char*>(
                            base + static_cast<std::size_t>(plan.key_pool_offset)
                        );
                        std::memcpy(key_pool, parent_name.data(), parent_name.size());
                        hdr->parent_name_len = static_cast<std::uint32_t>(parent_name.size());
                        hdr->key_bump.store(
                            static_cast<std::uint32_t>(parent_name.size()),
                            std::memory_order_relaxed
                        );
                    }

                    /* publish magic last with release so joining processes see the full header */
                    hdr->magic.store(kMagic, std::memory_order_release);

                    auto scope = std::make_shared<scope_t>(
                        std::string(bb_name),
                        std::move(parent_scope),
                        std::move(region)
                    );
                    scope->storage.bindPointers(hdr);
                    return scope;
                } catch (const std::system_error& ex)
                {
                    const int err = ex.code().value();
                    const bool active_exists =
                        (err == EWOULDBLOCK || err == EAGAIN || err == EEXIST);
                    if (option.open_mode != osal::SHMOpenMode::CreateOrRecover || !active_exists)
                    {
                        throw;
                    }

                    if (auto fast_attached = Blackboard::tryAttach(bb_name, 0U))
                    {
                        verifyExpectedParent(**fast_attached, parent_name);
                        return std::move(*fast_attached);
                    }

                    try
                    {
                        visited_chain_t visited {};
                        if (auto attached = attachImpl(bb_name, 0U, true, visited))
                        {
                            verifyExpectedParent(**attached, parent_name);
                            return std::move(*attached);
                        }
                        /* owner is tearing down concurrently; yield before retrying create */
                        osal::sleepFor(details::kBbMagicBackoffSleep);
                    } catch (const std::system_error& attach_ex)
                    {
                        if (attach_ex.code().value() != ENOENT)
                        {
                            throw;
                        }
                    }
                }
            }

            throw std::system_error(
                EEXIST,
                std::generic_category(),
                "Blackboard: concurrent create/attach retry budget exhausted"
            );
        }

        template<typename T>
            requires layout::RawPodMessageCpt<T>
        static void setInScope(
            scope_t& start_scope,
            std::string_view key,
            const T& value,
            osal::Duration expiration
        )
        {
            if (key.empty())
            {
                throw std::invalid_argument("Blackboard: key must not be empty");
            }

            scope_t* scope = &start_scope;
            std::string_view cur_key = key;
            std::size_t hop = 0U;
            while (hop <= kMaxHierarchyDepth)
            {
                const std::uint64_t key_hash = layout::fnv1a64(cur_key);
                auto found = scope->storage.findEntry(cur_key, key_hash);
                if (found.entry != nullptr)
                {
                    if (found.entry->kind == entry_kind_t::Alias)
                    {
                        if (scope->parent == nullptr)
                        {
                            throw std::runtime_error("Blackboard: alias entry has no parent scope");
                        }
                        const std::string_view target =
                            scope->storage.aliasTargetView(found.entry);
                        if (target.empty())
                        {
                            throw std::runtime_error(
                                "Blackboard: alias target out of key_pool bounds"
                            );
                        }
                        cur_key = target;
                        scope = scope->parent.get();
                        ++hop;
                        continue;
                    }

                    if (!scope->storage.isValueRangeValid(found.entry))
                    {
                        throw std::runtime_error(
                            "Blackboard: entry value range out of data_pool bounds"
                        );
                    }
                    entry_view_t<T> view(
                        found.entry,
                        scope->storage.data_pool + found.entry->value_offset
                    );
                    if (!view.check())
                    {
                        throw std::runtime_error("Blackboard: type mismatch for existing key");
                    }

                    std::lock_guard<std::mutex> local_guard(
                        scope->storage.local_entry_mutexes
                            [found.entry_idx & (details::kBbEntryLockShards - 1U)]
                    );
                    details::bb_ofd_lock_guard_t ofd_guard(
                        scope->storage.shm.getFd(),
                        static_cast<std::size_t>(scope->storage.header->entries_offset)
                            + static_cast<std::size_t>(found.entry_idx) * sizeof(entry_t),
                        1U
                    );
                    view.write(value, expiration, osal::MonotonicTimePoint::now());
                    return;
                }

                bool retry_same_scope = false;
                {
                    std::lock_guard<std::mutex> table_local_guard(
                        scope->storage.local_table_mutex
                    );
                    details::bb_ofd_lock_guard_t table_ofd_guard(
                        scope->storage.shm.getFd(),
                        details::kBbTableLockOffset,
                        1U
                    );

                    found = scope->storage.findEntry(cur_key, key_hash);
                    if (found.entry != nullptr)
                    {
                        retry_same_scope = true;
                    }
                    else
                    {
                        auto* hdr = scope->storage.header;
                        std::uint32_t new_idx = 0U;
                        std::uint32_t key_off = 0U;
                        scope->storage.prepareSlotAllocation(
                            found.bucket_slot,
                            cur_key.size(),
                            new_idx,
                            key_off
                        );

                        const std::size_t val_stride =
                            utils::alignUp(sizeof(T), kCacheLineSize);
                        const std::uint32_t val_off =
                            hdr->data_bump.load(std::memory_order_relaxed);
                        if (val_off > hdr->data_pool_bytes)
                        {
                            throw std::runtime_error(
                                "Blackboard: corrupted data_bump exceeds data_pool_bytes"
                            );
                        }
                        if (val_stride == 0U
                            || val_stride
                                > static_cast<std::size_t>(hdr->data_pool_bytes - val_off))
                        {
                            throw std::length_error(
                                "Blackboard: data_pool_bytes capacity exhausted"
                            );
                        }

                        std::memcpy(
                            scope->storage.key_pool + key_off,
                            cur_key.data(),
                            cur_key.size()
                        );

                        entry_t* entry = &scope->storage.entries[new_idx];
                        entry->key_hash = key_hash;
                        entry->type_id = layout::getTypeID<T>();
                        entry->key_offset = key_off;
                        entry->key_len = static_cast<std::uint32_t>(cur_key.size());
                        entry->value_offset = val_off;
                        entry->value_size = static_cast<std::uint32_t>(sizeof(T));
                        entry->value_align = static_cast<std::uint32_t>(alignof(T));
                        entry->kind = entry_kind_t::Value;
                        entry->seq.store(0ULL, std::memory_order_relaxed);

                        entry_view_t<T> view(entry, scope->storage.data_pool + val_off);
                        view.write(value, expiration, osal::MonotonicTimePoint::now());

                        hdr->key_bump.store(
                            key_off + static_cast<std::uint32_t>(cur_key.size()),
                            std::memory_order_relaxed
                        );
                        hdr->data_bump.store(
                            val_off + static_cast<std::uint32_t>(val_stride),
                            std::memory_order_relaxed
                        );
                        hdr->entry_count.store(new_idx + 1U, std::memory_order_release);

                        /* publish bucket last with release so readers see complete metadata */
                        scope->storage.buckets[found.bucket_slot].store(
                            new_idx,
                            std::memory_order_release
                        );
                        return;
                    }
                }

                if (retry_same_scope)
                {
                    continue;
                }
            }

            throw std::runtime_error("Blackboard: alias resolution exceeded kMaxHierarchyDepth");
        }
    };

    template<typename T>
        requires layout::RawPodMessageCpt<T>
    inline Blackboard::entry_view_t<T>::entry_view_t(
        entry_t* entry,
        std::byte* value_data
    ) noexcept:
        entry_(entry),
        value_data_(value_data)
    {}

    template<typename T>
        requires layout::RawPodMessageCpt<T>
    inline bool Blackboard::entry_view_t<T>::check() const noexcept
    {
        return entry_ != nullptr && value_data_ != nullptr && entry_->kind == entry_kind_t::Value
            && entry_->type_id == layout::getTypeID<T>() && entry_->value_size == sizeof(T)
            && entry_->value_align == alignof(T);
    }

    template<typename T>
        requires layout::RawPodMessageCpt<T>
    inline void Blackboard::entry_view_t<T>::write(
        const T& value,
        osal::Duration expiration,
        osal::MonotonicTimePoint now
    ) noexcept
    {
        /* recover cleanly if a prior writer died mid-write leaving an odd seq */
        const std::uint64_t old_seq = entry_->seq.load(std::memory_order_relaxed);
        const std::uint64_t start_seq =
            (old_seq & 1ULL) != 0ULL ? (old_seq + 2ULL) : (old_seq + 1ULL);

        entry_->seq.store(start_seq, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);
        utils::details::seqlockAtomicStoreBytes(value_data_, &value, sizeof(T));
        entry_->timestamp_ns.store(now.nanoseconds(), std::memory_order_relaxed);
        entry_->expiration_ns.store(expiration.nanoseconds(), std::memory_order_relaxed);
        entry_->seq.store(start_seq + 1ULL, std::memory_order_release);
    }

    template<typename T>
        requires layout::RawPodMessageCpt<T>
    inline std::optional<T>
    Blackboard::entry_view_t<T>::read(osal::MonotonicTimePoint now) const noexcept
    {
        if (!check())
        {
            return std::nullopt;
        }

        for (std::size_t attempt = 0U; attempt < utils::details::kSeqlockMaxAttempts; ++attempt)
        {
            const std::uint64_t s1 = entry_->seq.load(std::memory_order_acquire);
            if (s1 == 0ULL || (s1 & 1ULL) != 0ULL)
            {
                continue;
            }

            const std::int64_t ts_ns = entry_->timestamp_ns.load(std::memory_order_relaxed);
            const std::int64_t exp_ns = entry_->expiration_ns.load(std::memory_order_relaxed);
            if (details::isExpiredTimestamp(ts_ns, exp_ns, now))
            {
                std::atomic_thread_fence(std::memory_order_acquire);
                if (entry_->seq.load(std::memory_order_relaxed) == s1)
                {
                    return std::nullopt;
                }
                continue;
            }

            alignas(T) std::array<std::byte, sizeof(T)> raw {};
            utils::details::seqlockAtomicLoadBytes(raw.data(), value_data_, sizeof(T));
            std::atomic_thread_fence(std::memory_order_acquire);
            if (entry_->seq.load(std::memory_order_relaxed) == s1)
            {
                return std::bit_cast<T>(raw);
            }
        }
        return std::nullopt;
    }

    inline Blackboard::Blackboard(std::shared_ptr<scope_t> scope) noexcept:
        scope_(std::move(scope))
    {}

    inline std::shared_ptr<Blackboard::scope_t>
    Blackboard::attach(std::string_view name, std::size_t depth)
    {
        scope_t::visited_chain_t visited {};
        auto attached = scope_t::attachImpl(name, depth, true, visited);
        if (!attached)
        {
            throw std::runtime_error("Blackboard: segment owner is inactive or closed");
        }
        return std::move(*attached);
    }

    inline std::optional<std::shared_ptr<Blackboard::scope_t>>
    Blackboard::tryAttach(std::string_view name, std::size_t depth)
    {
        scope_t::visited_chain_t visited {};
        return scope_t::attachImpl(name, depth, false, visited);
    }

    inline Blackboard Blackboard::create(std::string_view name, BlackboardOption option)
    {
        return Blackboard(scope_t::createOrAttach(name, {}, option));
    }

    inline Blackboard Blackboard::create(
        std::string_view name,
        std::string_view parent_name,
        BlackboardOption option
    )
    {
        if (parent_name.empty())
        {
            throw std::invalid_argument("Blackboard: parent_name must not be empty");
        }
        return Blackboard(scope_t::createOrAttach(name, parent_name, option));
    }

    template<typename T>
        requires layout::RawPodMessageCpt<T>
    inline void
    Blackboard::set(std::string_view key, const T& value, osal::Duration expiration)
    {
        if (scope_ == nullptr)
        {
            throw std::logic_error("Blackboard: cannot write to a moved-from Blackboard");
        }
        scope_t::setInScope(*scope_, key, value, expiration);
    }

    template<typename T>
        requires layout::RawPodMessageCpt<T>
    inline void Blackboard::set(
        std::string_view key,
        const T& value,
        osal::Duration expiration,
        std::string_view local_key
    )
    {
        if (scope_ == nullptr)
        {
            throw std::logic_error("Blackboard: cannot write to a moved-from Blackboard");
        }
        if (local_key.empty())
        {
            scope_t::setInScope(*scope_, key, value, expiration);
            return;
        }
        if (key.empty())
        {
            throw std::invalid_argument("Blackboard: key must not be empty");
        }
        if (scope_->parent == nullptr)
        {
            throw std::invalid_argument("Blackboard: local_key requires a parent blackboard");
        }

        const std::uint64_t local_hash = layout::fnv1a64(local_key);
        const auto fast_found = scope_->storage.findEntry(local_key, local_hash);
        if (fast_found.entry != nullptr)
        {
            if (!scope_->storage.isMatchingAlias(fast_found.entry, key))
            {
                throw std::logic_error(
                    "Blackboard: local_key conflicts with existing local entry or alias"
                );
            }
            scope_t::setInScope(*scope_->parent, key, value, expiration);
            return;
        }

        bool already_aliased = false;
        {
            std::lock_guard<std::mutex> table_local_guard(scope_->storage.local_table_mutex);
            details::bb_ofd_lock_guard_t table_ofd_guard(
                scope_->storage.shm.getFd(),
                details::kBbTableLockOffset,
                1U
            );

            const auto found = scope_->storage.findEntry(local_key, local_hash);
            if (found.entry != nullptr)
            {
                if (!scope_->storage.isMatchingAlias(found.entry, key))
                {
                    throw std::logic_error(
                        "Blackboard: local_key conflicts with existing local entry or alias"
                    );
                }
                already_aliased = true;
            }
            else
            {
                auto* hdr = scope_->storage.header;
                std::uint32_t new_idx = 0U;
                std::uint32_t key_off = 0U;
                scope_->storage.prepareSlotAllocation(
                    found.bucket_slot,
                    local_key.size(),
                    new_idx,
                    key_off,
                    key.size()
                );

                /* write parent before publishing local alias for strong exception safety */
                scope_t::setInScope(*scope_->parent, key, value, expiration);

                char* local_dst = scope_->storage.key_pool + key_off;
                std::memcpy(local_dst, local_key.data(), local_key.size());
                std::memcpy(local_dst + local_key.size(), key.data(), key.size());

                entry_t* entry = &scope_->storage.entries[new_idx];
                entry->key_hash = local_hash;
                entry->type_id = 0ULL;
                entry->key_offset = key_off;
                entry->key_len = static_cast<std::uint32_t>(local_key.size());
                entry->value_offset = key_off + static_cast<std::uint32_t>(local_key.size());
                entry->value_size = static_cast<std::uint32_t>(key.size());
                entry->value_align = 0U;
                entry->kind = entry_kind_t::Alias;
                entry->seq.store(0ULL, std::memory_order_relaxed);
                entry->timestamp_ns.store(0, std::memory_order_relaxed);
                entry->expiration_ns.store(0, std::memory_order_relaxed);

                hdr->key_bump.store(
                    key_off + static_cast<std::uint32_t>(local_key.size() + key.size()),
                    std::memory_order_relaxed
                );
                hdr->entry_count.store(new_idx + 1U, std::memory_order_release);
                scope_->storage.buckets[found.bucket_slot].store(
                    new_idx,
                    std::memory_order_release
                );
                return;
            }
        }

        if (already_aliased)
        {
            scope_t::setInScope(*scope_->parent, key, value, expiration);
        }
    }

    template<typename T>
        requires layout::RawPodMessageCpt<T>
    inline std::optional<T>
    Blackboard::get(std::string_view key, osal::MonotonicTimePoint now) const noexcept
    {
        if (scope_ == nullptr)
        {
            return std::nullopt;
        }
        const auto resolved = scope_->resolveValue(key);
        if (resolved.entry == nullptr
            || !resolved.scope->storage.isValueRangeValid(resolved.entry))
        {
            return std::nullopt;
        }
        const entry_view_t<T> view(
            resolved.entry,
            resolved.scope->storage.data_pool + resolved.entry->value_offset
        );
        return view.read(now);
    }

    inline bool Blackboard::has(std::string_view key) const noexcept
    {
        return scope_ != nullptr && scope_->resolveValue(key).entry != nullptr;
    }

    inline bool
    Blackboard::isExpired(std::string_view key, osal::MonotonicTimePoint now) const noexcept
    {
        if (scope_ == nullptr)
        {
            return true;
        }
        const auto resolved = scope_->resolveValue(key);
        return resolved.entry == nullptr || storage_t::isEntryExpired(resolved.entry, now);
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
        return scope_ != nullptr ? std::string_view(scope_->name) : std::string_view {};
    }

    inline std::size_t Blackboard::getEntryCount() const noexcept
    {
        if (scope_ == nullptr || scope_->storage.header == nullptr)
        {
            return 0U;
        }
        return static_cast<std::size_t>(
            scope_->storage.header->entry_count.load(std::memory_order_acquire)
        );
    }

    inline std::size_t Blackboard::getMaxEntries() const noexcept
    {
        if (scope_ == nullptr || scope_->storage.header == nullptr)
        {
            return 0U;
        }
        return static_cast<std::size_t>(scope_->storage.header->max_entries);
    }

} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__BLACKBOARD_IMPL_HPP
