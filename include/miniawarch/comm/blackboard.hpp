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

#ifndef COMM__BLACKBOARD_HPP
#define COMM__BLACKBOARD_HPP

// C++ standard library
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief inter-process and remote communication layer
 */
namespace comm {
    /***
     * @brief shared-memory blackboard lifecycle state stored in `header_t::bb_state`
     */
    enum class BBState : std::uint32_t {
        /***
         * @brief blackboard has an active owning creator
         */
        Active = 0U,

        /***
         * @brief owning creator has begun normal teardown
         */
        Closed = 1U,
    };

    /***
     * @brief fixed-budget allocation options for creating a `Blackboard`
     */
    struct BlackboardOption {
        /***
         * @brief maximum number of local entries (values and aliases combined, must be `>= 2`)
         */
        std::size_t max_entries { 256U };

        /***
         * @brief preallocated byte budget for key names and parent-name metadata
         */
        std::size_t key_pool_bytes { 16U * 1024U };

        /***
         * @brief preallocated byte budget for 64-byte-aligned value slots
         */
        std::size_t data_pool_bytes { 64U * 1024U };

        /***
         * @brief shared-memory creation or recovery mode
         */
        osal::SHMOpenMode open_mode { osal::SHMOpenMode::CreateOrRecover };
    };

    /***
     * @brief lock-free-read, hierarchical shared-memory key-value blackboard over `/dev/shm`
     * @details maps a 64-byte-aligned `/dev/shm/aw_bb_<encoded_name>` segment holding an
     *          append-only open-addressing hash index, per-entry `Seqlock` payloads, and
     *          immutable parent links and aliases. Real-time `get()`, `has()`, and `isExpired()`
     *          paths are lock-free, heap-free, and `noexcept`.
     */
    class Blackboard {
    public:
        /***
         * @brief cache-line alignment unit in bytes
         */
        static constexpr std::size_t kCacheLineSize = utils::kCacheLineSize;

        /***
         * @brief fixed size of `header_t` in bytes
         */
        static constexpr std::size_t kHeaderSize = 128U;

        /***
         * @brief blackboard ready magic `"AWBB"`, published last with release semantics
         */
        static constexpr std::uint64_t kMagic = 0x42425741ULL;

        /***
         * @brief maximum supported parent-child nesting depth
         */
        static constexpr std::size_t kMaxHierarchyDepth = 16U;

        /***
         * @brief disable default construction
         */
        Blackboard() = delete;

        /***
         * @brief copy constructor sharing the underlying scope handle
         */
        Blackboard(const Blackboard&) noexcept = default;

        /***
         * @brief copy assignment sharing the underlying scope handle
         */
        Blackboard& operator=(const Blackboard&) noexcept = default;

        /***
         * @brief move constructor transferring the underlying scope handle
         */
        Blackboard(Blackboard&&) noexcept = default;

        /***
         * @brief move assignment transferring the underlying scope handle
         */
        Blackboard& operator=(Blackboard&&) noexcept = default;

        /***
         * @brief destroy handle; owning segment closes when the last owner scope drops
         */
        ~Blackboard() = default;

        /***
         * @brief create or attach to a named shared-memory blackboard
         * @param name hierarchical blackboard name such as `"robot/state"`
         * @param option fixed allocation budgets and open mode
         * @return handle bound permanently to the created or attached segment
         * @throw std::invalid_argument invalid name, open mode, or option budget
         * @throw std::runtime_error layout mismatch or uninitialized header on attach
         * @throw std::system_error POSIX or Linux shared-memory system call failure
         */
        [[nodiscard]] static Blackboard
        create(std::string_view name, BlackboardOption option = {});

        /***
         * @brief create or attach to a child shared-memory blackboard linked to `parent_name`
         * @param name hierarchical child blackboard name
         * @param parent_name existing parent blackboard name attached internally by name
         * @param option fixed allocation budgets and open mode for the child segment
         * @return handle bound permanently to the child segment and parent chain
         * @throw std::invalid_argument invalid names, self-parenting, or invalid option budget
         * @throw std::length_error `parent_name` exceeds child `key_pool_bytes`
         * @throw std::runtime_error missing parent, parent mismatch, cyclic hierarchy, or
         *                           invalid shared-memory header
         * @throw std::system_error POSIX or Linux shared-memory system call failure
         */
        [[nodiscard]] static Blackboard create(
            std::string_view name,
            std::string_view parent_name,
            BlackboardOption option = {}
        );

        /***
         * @brief write a value into this blackboard (or forward through an existing parent alias)
         * @tparam T trivially copyable standard-layout payload type (`alignof(T) <= 64`)
         * @param key non-empty entry key
         * @param value payload value to store atomically
         * @param expiration time-to-live duration from write time (`Duration::max()` never expires)
         * @throw std::invalid_argument empty `key`
         * @throw std::logic_error write attempted on a moved-from `Blackboard`
         * @throw std::length_error `max_entries`, `key_pool_bytes`, or `data_pool_bytes` exhausted
         * @throw std::runtime_error `T` mismatches the type frozen when `key` was created
         * @throw std::system_error OFD byte-lock system call failure
         */
        template<typename T>
            requires layout::RawPodMessageCpt<T>
        void set(
            std::string_view key,
            const T& value,
            osal::Duration expiration = osal::Duration::max()
        );

        /***
         * @brief write `key` into the parent blackboard and freeze local alias `local_key -> key`
         * @tparam T trivially copyable standard-layout payload type (`alignof(T) <= 64`)
         * @param key non-empty parent key
         * @param value payload value to store atomically
         * @param expiration time-to-live duration from write time (`Duration::max()` never expires)
         * @param local_key alias name registered in this child blackboard (when empty, delegates
         *                  directly to `set(key, value, expiration)`)
         * @throw std::invalid_argument empty `key`, or non-empty `local_key` without a parent
         * @throw std::logic_error moved-from `Blackboard`, or `local_key` conflicts with an
         *                         existing local value or a different parent alias target
         * @throw std::length_error local or parent table/pool budget exhausted
         * @throw std::runtime_error `T` mismatches the existing parent entry type
         * @throw std::system_error OFD byte-lock system call failure
         */
        template<typename T>
            requires layout::RawPodMessageCpt<T>
        void set(
            std::string_view key,
            const T& value,
            osal::Duration expiration,
            std::string_view local_key
        );

        /***
         * @brief read a non-expired value without locks or heap allocation
         * @tparam T expected trivially copyable standard-layout payload type
         * @param key entry key or local alias
         * @param now monotonic timestamp used for expiration checks
         * @return copied value when present, type-matched, uncontended, and unexpired;
         *         `std::nullopt` otherwise
         */
        template<typename T>
            requires layout::RawPodMessageCpt<T>
        [[nodiscard]] std::optional<T> get(
            std::string_view key,
            osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now()
        ) const noexcept;

        /***
         * @brief check whether `key` exists in this blackboard or its ancestor chain
         * @param key entry key or local alias
         * @return `true` if a value entry is reachable; `false` otherwise
         */
        [[nodiscard]] bool has(std::string_view key) const noexcept;

        /***
         * @brief check whether `key` is missing or expired at monotonic time `now`
         * @param key entry key or local alias
         * @param now monotonic timestamp used for expiration checks
         * @return `true` when missing, expired, or unreadable under contention; `false` when fresh
         */
        [[nodiscard]] bool isExpired(
            std::string_view key,
            osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now()
        ) const noexcept;

        /***
         * @brief check whether this blackboard is linked to a parent blackboard
         * @return `true` when a parent scope is attached
         */
        [[nodiscard]] bool hasParent() const noexcept;

        /***
         * @brief check whether this handle owns the lifecycle of its shared-memory segment
         * @return `true` for the owning creator scope; `false` for attached joiners or moved-from
         */
        [[nodiscard]] bool isOwner() const noexcept;

        /***
         * @brief check whether this segment and all ancestor segments have live active owners
         * @return `true` when every segment in the chain is active, unreplaced, and owner-locked
         */
        [[nodiscard]] bool isSessionOk() const noexcept;

        /***
         * @brief get logical name of this blackboard
         * @return logical name view, or empty view if moved-from
         */
        [[nodiscard]] std::string_view getName() const noexcept;

        /***
         * @brief get current count of local entries (values and aliases) in this segment
         * @return committed local entry count, or `0` if moved-from
         */
        [[nodiscard]] std::size_t getEntryCount() const noexcept;

        /***
         * @brief get configured maximum local entry capacity of this segment
         * @return maximum entry count, or `0` if moved-from
         */
        [[nodiscard]] std::size_t getMaxEntries() const noexcept;

    private:
        /***
         * @brief internal alias for the shared-memory lifecycle state enum
         */
        using bb_state_t = BBState;

        /***
         * @brief discriminator stored in `entry_t::kind`
         */
        enum class entry_kind_t : std::uint32_t {
            /***
             * @brief local `Seqlock`-protected value entry in `data_pool`
             */
            Value = 0U,

            /***
             * @brief immutable alias redirecting a local key to a parent key
             */
            Alias = 1U,
        };

        struct alignas(kCacheLineSize) header_t;
        struct alignas(kCacheLineSize) entry_t;
        struct storage_t;
        struct scope_t;

        /***
         * @brief zero-allocation typed view binding an `entry_t` to its key and value bytes
         * @tparam T trivially copyable standard-layout payload type
         */
        template<typename T>
            requires layout::RawPodMessageCpt<T>
        class entry_view_t {
        public:
            /***
             * @brief construct view over an existing entry slot and its mapped byte buffers
             */
            entry_view_t(entry_t* entry, const char* key_data, std::byte* value_data) noexcept;

            /***
             * @brief get immutable key view from `key_pool`
             */
            [[nodiscard]] std::string_view getKey() const noexcept;

            /***
             * @brief verify that the entry is a `Value` matching `T`'s type ID, size, and alignment
             */
            [[nodiscard]] bool check() const noexcept;

            /***
             * @brief atomically store `value`, `now`, and `expiration` under the entry seqlock
             */
            void write(
                const T& value,
                osal::Duration expiration,
                osal::MonotonicTimePoint now
            ) noexcept;

            /***
             * @brief optimistically read a non-expired value snapshot via `Seqlock`
             */
            [[nodiscard]] std::optional<T> read(osal::MonotonicTimePoint now) const noexcept;

            /***
             * @brief check whether this entry is expired at monotonic time `now`
             */
            [[nodiscard]] bool isExpired(osal::MonotonicTimePoint now) const noexcept;

        private:
            /***
             * @brief pointer to the 64-byte-aligned metadata entry in shared memory
             */
            entry_t* entry_;

            /***
             * @brief pointer to immutable key bytes inside `key_pool`
             */
            const char* key_data_;

            /***
             * @brief pointer to 64-byte-aligned payload bytes inside `data_pool`
             */
            std::byte* value_data_;
        };

        /***
         * @brief construct handle wrapping an initialized scope
         */
        explicit Blackboard(std::shared_ptr<scope_t> scope) noexcept;

        /***
         * @brief attach to an existing named blackboard, waiting briefly for header magic
         */
        [[nodiscard]] static std::shared_ptr<scope_t>
        attach(std::string_view name, std::size_t depth = 0U);

        /***
         * @brief non-blocking attach probe to an existing named blackboard
         */
        [[nodiscard]] static std::optional<std::shared_ptr<scope_t>>
        tryAttach(std::string_view name, std::size_t depth = 0U);

        /***
         * @brief shared scope owning the mapped storage and parent chain reference
         */
        std::shared_ptr<scope_t> scope_;
    };

} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/blackboard_impl.hpp"

#endif //! COMM__BLACKBOARD_HPP
