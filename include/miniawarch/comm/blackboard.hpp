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
#include <type_traits>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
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
     * @brief lock-free-read, hierarchical shared-memory key-value blackboard over `/dev/shm`
     * @details maps a 64-byte-aligned `/dev/shm/aw_bb_<encoded_name>` segment holding a
     *          creation-time frozen open-addressing hash index, double-buffered `ctrl_slot_t`
     *          value slots, and immutable parent links. Each `Blackboard` instance is move-only
     *          and owns an independent shared-memory file descriptor per segment in its chain.
     *          The first `set()` for a given key lazily claims a non-blocking per-slot Linux OFD
     *          byte lock held until `releaseWrite()`, object destruction, or process termination;
     *          subsequent `set()` calls update the inactive buffer purely in user space with zero
     *          mutexes and zero system calls. Real-time `get()`, `getCount()`, `has()`, and
     *          `isExpired()` paths are lock-free, heap-free, `noexcept`, and safe to invoke
     *          concurrently on a shared `const Blackboard&`. Do not share active instances across
     *          `fork()` without `exec()` because inherited descriptors share OFD locks.
     */
    class Blackboard {
    private:
        /***
         * @brief internal alias for the shared-memory lifecycle state enum
         */
        using bb_state_t = BBState;

        /***
         * @brief discriminator stored in `entry_t::type`
         */
        enum class entry_type_t : std::uint32_t {
            /***
             * @brief local double-buffered data entry stored in `ctrl_slots[]` and `data_pool`
             */
            LocalData = 0U,

            /***
             * @brief immutable link redirecting a local key to a parent blackboard key
             */
            ParentLink = 1U,
        };

        struct alignas(utils::kCacheLineSize) header_t;
        struct alignas(utils::kCacheLineSize) entry_t;
        struct alignas(utils::kCacheLineSize) ctrl_slot_t;
        struct staging_t;
        struct storage_t;
        struct scope_t;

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
         * @brief consistent value snapshot together with slot commit counter and TTL metadata
         * @tparam T trivially copyable standard-layout payload type
         */
        template<typename T>
            requires layout::RawPODMessageCpt<T>
        struct SlotSnapshot {
            /***
             * @brief copied payload value
             */
            T value;

            /***
             * @brief monotonic slot commit counter observed during the read
             */
            std::uint64_t count { 0ULL };

            /***
             * @brief monotonic write timestamp of the observed buffer in nanoseconds
             */
            std::int64_t timestamp_ns { 0LL };

            /***
             * @brief expiration duration of the observed buffer in nanoseconds
             */
            std::int64_t expiration_ns { 0LL };
        };

        /***
         * @brief pre-resolved direct handle to a frozen `LocalData` slot for zero-hash hot paths
         * @tparam T trivially copyable standard-layout payload type (`const U` prunes writes)
         * @details bound once via `Blackboard::resolve<T>(key)` after schema validation. Remains
         *          valid across moves of the owning `Blackboard` (whose mapped `scope_t` resides
         *          on the heap) and must not outlive that `Blackboard` instance.
         */
        template<typename T>
            requires layout::RawPODMessageCpt<std::remove_const_t<T>>
        class SlotHandle {
        public:
            /***
             * @brief unqualified payload value type
             */
            using ValueType = std::remove_const_t<T>;

            /***
             * @brief `true` when this handle is read-only (`T` is `const`-qualified)
             */
            static constexpr bool kIsConst = std::is_const_v<T>;

            /***
             * @brief construct an unbound invalid handle
             */
            constexpr SlotHandle() noexcept = default;
            constexpr SlotHandle(const SlotHandle&) noexcept = default;
            constexpr SlotHandle(SlotHandle&&) noexcept = default;
            constexpr SlotHandle& operator=(const SlotHandle&) noexcept = default;
            constexpr SlotHandle& operator=(SlotHandle&&) noexcept = default;

            /***
             * @brief implicitly convert a writable handle into a read-only handle
             * @tparam U source non-const value type matching `ValueType`
             * @param other writable handle targeting the same slot
             */
            template<typename U>
                requires(kIsConst && std::same_as<U, ValueType>)
            constexpr SlotHandle(const SlotHandle<U>& other) noexcept:
                storage_(other.storage_),
                ctrl_(other.ctrl_),
                base_buf_(other.base_buf_),
                slot_stride_(other.slot_stride_),
                slot_index_(other.slot_index_)
            {}

            /***
             * @brief check whether this handle is bound to a valid slot
             * @return `true` when bound; `false` for default-constructed handles
             */
            [[nodiscard]] constexpr bool isValid() const noexcept
            {
                return storage_ != nullptr && ctrl_ != nullptr && base_buf_ != nullptr
                    && slot_stride_ != 0U;
            }

            /***
             * @brief boolean conversion delegating to `isValid()`
             */
            [[nodiscard]] constexpr explicit operator bool() const noexcept
            {
                return isValid();
            }

            /***
             * @brief read the monotonic commit count directly from `ctrl_slot_t`
             * @return monotonic commit count (`>= 1` for initialized slots), or `0` when invalid
             */
            [[nodiscard]] std::uint64_t getCount() const noexcept;

            /***
             * @brief lock-free, heap-free direct slot read of a non-expired value snapshot
             * @return copied value when valid, uncontended, and unexpired; `std::nullopt` otherwise
             * @details skips querying the monotonic clock when the slot uses `Duration::max()` or
             *          non-positive expiration, and caches a single clock read across seqlock
             *          retries for finite-TTL slots
             */
            [[nodiscard]] std::optional<ValueType> read() const noexcept;

            /***
             * @brief lock-free, heap-free direct slot read evaluated at explicit timestamp `now`
             * @param now monotonic timestamp used for expiration checks
             * @return copied value when valid, uncontended, and unexpired; `std::nullopt` otherwise
             */
            [[nodiscard]] std::optional<ValueType> read(
                osal::MonotonicTimePoint now
            ) const noexcept;

            /***
             * @brief read a non-expired value snapshot together with commit count and TTL metadata
             * @return snapshot with metadata when valid, uncontended, and unexpired;
             *         `std::nullopt` otherwise
             * @details skips querying the monotonic clock when the slot uses `Duration::max()` or
             *          non-positive expiration, and caches a single clock read across seqlock
             *          retries for finite-TTL slots
             */
            [[nodiscard]] std::optional<SlotSnapshot<ValueType>> readWithMeta() const noexcept;

            /***
             * @brief read a non-expired value snapshot and metadata evaluated at timestamp `now`
             * @param now monotonic timestamp used for expiration checks
             * @return snapshot with metadata when valid, uncontended, and unexpired;
             *         `std::nullopt` otherwise
             */
            [[nodiscard]] std::optional<SlotSnapshot<ValueType>> readWithMeta(
                osal::MonotonicTimePoint now
            ) const noexcept;

            /***
             * @brief read a non-expired value snapshot only when `ctrl_slot_t::count` differs from
             *        `last_count`
             * @param last_count caller-maintained commit count (initialize to `0`); updated to the
             *                   observed snapshot commit count only when a value is returned
             * @return copied value when valid, changed, uncontended, and unexpired; `std::nullopt`
             *         otherwise
             * @details performs a single acquire load on `ctrl_slot_t::count` on the unchanged
             *          fast path, skipping `slot_seq`, payload loads, and the seqlock acquire
             *          fence. Intended for parameter-change polling; finite-TTL expiration is not
             *          re-evaluated while `count` remains unchanged. Skips querying the monotonic
             *          clock when `expiration_ns` is `Duration::max()`.
             */
            [[nodiscard]] std::optional<ValueType> readIfChanged(
                std::uint64_t& last_count
            ) const noexcept;

            /***
             * @brief read a non-expired value snapshot only when `ctrl_slot_t::count` differs from
             *        `last_count`, evaluating finite TTL against explicit timestamp `now`
             * @param last_count caller-maintained commit count (initialize to `0`); updated to the
             *                   observed snapshot commit count only when a value is returned
             * @param now monotonic timestamp used for expiration checks when changed
             * @return copied value when valid, changed, uncontended, and unexpired; `std::nullopt`
             *         otherwise
             */
            [[nodiscard]] std::optional<ValueType>
            readIfChanged(std::uint64_t& last_count, osal::MonotonicTimePoint now) const noexcept;

            /***
             * @brief check whether this slot is invalid, unreadable, or expired
             * @return `true` when invalid, expired, or unreadable; `false` when fresh
             * @details skips querying the monotonic clock when the slot uses `Duration::max()` or
             *          non-positive expiration
             */
            [[nodiscard]] bool isExpired() const noexcept;

            /***
             * @brief check whether this slot is invalid, unreadable, or expired at `now`
             * @param now monotonic timestamp used for expiration checks
             * @return `true` when invalid, expired, or unreadable; `false` when fresh
             */
            [[nodiscard]] bool isExpired(osal::MonotonicTimePoint now) const noexcept;

            /***
             * @brief atomically store a new payload and TTL into the inactive double buffer
             * @param value payload value to publish
             * @param expiration time-to-live duration from `now` (`Duration::max()` never expires)
             * @param now monotonic write timestamp recorded alongside the payload
             * @return new monotonic commit count after publication
             * @throw std::logic_error called on an unbound handle
             * @throw std::system_error per-slot OFD lock is held by another `Blackboard` instance
             *                          (`EWOULDBLOCK`)
             */
            std::uint64_t write(
                const ValueType& value,
                osal::Duration expiration = osal::Duration::max(),
                osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now()
            )
                requires(!kIsConst);

            /***
             * @brief voluntarily release this instance's per-slot OFD write lock
             * @details no-op when unbound or when this instance does not hold the slot write lock
             */
            void releaseWrite() noexcept
                requires(!kIsConst);

        private:
            using storage_ptr_t = std::conditional_t<kIsConst, const storage_t*, storage_t*>;

            constexpr SlotHandle(
                storage_ptr_t storage,
                ctrl_slot_t* ctrl,
                std::byte* base_buf,
                std::uint32_t slot_stride,
                std::uint32_t slot_index
            ) noexcept:
                storage_(storage),
                ctrl_(ctrl),
                base_buf_(base_buf),
                slot_stride_(slot_stride),
                slot_index_(slot_index)
            {}

            [[nodiscard]] std::optional<ValueType> readIfChangedImpl(
                std::uint64_t& last_count,
                const osal::MonotonicTimePoint* explicit_now
            ) const noexcept;

            storage_ptr_t storage_ { nullptr };
            ctrl_slot_t* ctrl_ { nullptr };
            std::byte* base_buf_ { nullptr };
            std::uint32_t slot_stride_ { 0U };
            std::uint32_t slot_index_ { 0U };

            friend class Blackboard;
            template<typename U>
                requires layout::RawPODMessageCpt<std::remove_const_t<U>>
            friend class SlotHandle;
        };

        /***
         * @brief disable default construction
         */
        Blackboard() = delete;

        /***
         * @brief disable copying so each instance retains independent OFD lock ownership
         */
        Blackboard(const Blackboard&) = delete;

        /***
         * @brief disable copy assignment
         */
        Blackboard& operator=(const Blackboard&) = delete;

        /***
         * @brief move constructor transferring staging state or mapped scope ownership
         */
        Blackboard(Blackboard&&) noexcept;

        /***
         * @brief move assignment transferring staging state or mapped scope ownership
         */
        Blackboard& operator=(Blackboard&&) noexcept;

        /***
         * @brief destroy handle; owning segment transitions to `Closed` and unlinks on drop,
         *        and closing each descriptor releases all held per-slot OFD locks
         */
        ~Blackboard();

        /***
         * @brief prepare a standalone blackboard schema for creation via `add()` and `create()`
         * @param name hierarchical blackboard name such as `"robot/state"`
         * @throw std::invalid_argument invalid `name`
         */
        explicit Blackboard(std::string_view name);

        /***
         * @brief prepare a child blackboard schema linked to `parent_name` for creation via
         *        `add()` and `create()`
         * @param name hierarchical child blackboard name
         * @param parent_name existing parent blackboard name attached during `create()`
         * @throw std::invalid_argument invalid `name`, empty or invalid `parent_name`, or
         *                              self-parenting
         */
        Blackboard(std::string_view name, std::string_view parent_name);

        /***
         * @brief attach immediately to an existing named shared-memory blackboard
         * @param name hierarchical blackboard name
         * @param open_mode must be `osal::SHMOpenMode::OpenExisting`
         * @throw std::invalid_argument invalid `name` or `open_mode != OpenExisting`
         * @throw std::runtime_error inactive owner, uninitialized magic, cyclic chain, or layout
         *                           mismatch
         * @throw std::system_error POSIX or Linux shared-memory system call failure
         */
        Blackboard(std::string_view name, osal::SHMOpenMode open_mode);

        /***
         * @brief attach immediately to an existing child blackboard and verify its parent name
         * @param name hierarchical child blackboard name
         * @param parent_name expected parent blackboard name recorded in the child segment
         * @param open_mode must be `osal::SHMOpenMode::OpenExisting`
         * @throw std::invalid_argument invalid names, self-parenting, or
         *                              `open_mode != OpenExisting`
         * @throw std::runtime_error parent mismatch, inactive owner, uninitialized magic, cyclic
         *                           chain, or layout mismatch
         * @throw std::system_error POSIX or Linux shared-memory system call failure
         */
        Blackboard(
            std::string_view name,
            std::string_view parent_name,
            osal::SHMOpenMode open_mode
        );

        /***
         * @brief register a static `LocalData` key and its initial value before `create()`
         * @tparam T trivially copyable standard-layout payload type (`alignof(T) <= 64`)
         * @param key non-empty local entry key
         * @param initial_value initial payload written to buffer 0 before publication
         * @param expiration initial time-to-live from `create()` time (`Duration::max()` never
         *                   expires)
         * @return reference to this `Blackboard` for fluent chaining
         * @throw std::invalid_argument empty or duplicate `key`
         * @throw std::logic_error called after `create()`, on an attached handle, or on a
         *                         moved-from `Blackboard`
         */
        template<typename T>
            requires(
                layout::RawPODMessageCpt<T> && !std::is_convertible_v<const T&, std::string_view>
            )
        Blackboard& add(
            std::string_view key,
            const T& initial_value,
            osal::Duration expiration = osal::Duration::max()
        );

        /***
         * @brief register a static `ParentLink` alias redirecting `local_key` to `parent_key`
         *        before `create()`
         * @param local_key non-empty local alias name in this child blackboard
         * @param parent_key non-empty target key resolved in the parent chain during `create()`
         * @return reference to this `Blackboard` for fluent chaining
         * @throw std::invalid_argument empty key, duplicate `local_key`, or no parent configured
         * @throw std::logic_error called after `create()`, on an attached handle, or on a
         *                         moved-from `Blackboard`
         */
        Blackboard& add(std::string_view local_key, std::string_view parent_key);

        /***
         * @brief compute exact shared-memory layout from staged entries, initialize all regions,
         *        publish `"AWBB"` magic, and release staging memory
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         * @throw std::invalid_argument `open_mode` is not a creation mode, no entries were added,
         *                              or layout size overflows
         * @throw std::logic_error already created, attached, or moved-from
         * @throw std::out_of_range a staged `ParentLink` target key does not exist in the parent
         *                          chain
         * @throw std::runtime_error inactive parent, cyclic hierarchy, or depth exceeds
         *                           `kMaxHierarchyDepth`
         * @throw std::system_error POSIX or Linux shared-memory failure (including `EWOULDBLOCK`
         *                          or `EEXIST` when an active owner holds the segment)
         */
        void create(osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover);

        /***
         * @brief resolve and type-check `key` once, returning a direct slot handle for hot paths
         * @tparam T expected payload type (`const U` produces a read-only handle)
         * @param key entry key or local alias
         * @return bound `SlotHandle<T>` targeting the resolved `LocalData` slot
         * @throw std::invalid_argument empty `key`
         * @throw std::logic_error called before `create()` or on a moved-from `Blackboard`
         * @throw std::out_of_range `key` does not exist in this blackboard or its ancestor chain
         * @throw std::runtime_error slot metadata out of bounds or `T` mismatches frozen type
         */
        template<typename T>
            requires layout::RawPODMessageCpt<std::remove_const_t<T>>
        [[nodiscard]] SlotHandle<T> resolve(std::string_view key);

        /***
         * @brief resolve and type-check `key` once on a `const Blackboard`, returning a read-only
         *        direct slot handle
         * @tparam T expected payload type
         * @param key entry key or local alias
         * @return bound `SlotHandle<const std::remove_const_t<T>>` targeting the resolved slot
         * @throw std::invalid_argument empty `key`
         * @throw std::logic_error called before `create()` or on a moved-from `Blackboard`
         * @throw std::out_of_range `key` does not exist in this blackboard or its ancestor chain
         * @throw std::runtime_error slot metadata out of bounds or `T` mismatches frozen type
         */
        template<typename T>
            requires layout::RawPODMessageCpt<std::remove_const_t<T>>
        [[nodiscard]] SlotHandle<const std::remove_const_t<T>> resolve(std::string_view key) const;

        /***
         * @brief atomically update an existing value slot via double-buffered `ctrl_slot_t`
         * @tparam T trivially copyable standard-layout payload type matching the frozen schema
         * @param key entry key or local alias
         * @param value payload value to store into the inactive buffer and publish
         * @param expiration time-to-live duration from write time (`Duration::max()` never expires)
         * @details acquires a non-blocking per-slot Linux OFD byte lock on the first write to
         *          `key` by this instance; subsequent writes execute purely in user space
         * @throw std::invalid_argument empty `key`
         * @throw std::logic_error called before `create()` or on a moved-from `Blackboard`
         * @throw std::out_of_range `key` does not exist in this blackboard or its ancestor chain
         * @throw std::runtime_error `T` mismatches the type frozen at creation
         * @throw std::system_error per-slot OFD lock is already held by another `Blackboard`
         *                          instance (`EWOULDBLOCK`)
         */
        template<typename T>
            requires layout::RawPODMessageCpt<T>
        void set(
            std::string_view key,
            const T& value,
            osal::Duration expiration = osal::Duration::max()
        );

        /***
         * @brief voluntarily release this instance's per-slot OFD write lock for `key`
         * @param key entry key or local alias
         * @details no-op when this instance does not currently hold the write lock for `key`
         * @throw std::invalid_argument empty `key`
         * @throw std::logic_error called before `create()` or on a moved-from `Blackboard`
         * @throw std::out_of_range `key` does not exist in this blackboard or its ancestor chain
         */
        void releaseWrite(std::string_view key);

        /***
         * @brief read a non-expired value snapshot without locks or heap allocation
         * @tparam T expected trivially copyable standard-layout payload type
         * @param key entry key or local alias
         * @return copied value when present, type-matched, uncontended, and unexpired;
         *         `std::nullopt` otherwise
         * @details skips querying the monotonic clock when the slot uses `Duration::max()` or
         *          non-positive expiration
         */
        template<typename T>
            requires layout::RawPODMessageCpt<T>
        [[nodiscard]] std::optional<T> get(std::string_view key) const noexcept;

        /***
         * @brief read a non-expired value snapshot evaluated at explicit monotonic timestamp `now`
         * @tparam T expected trivially copyable standard-layout payload type
         * @param key entry key or local alias
         * @param now monotonic timestamp used for expiration checks
         * @return copied value when present, type-matched, uncontended, and unexpired;
         *         `std::nullopt` otherwise
         */
        template<typename T>
            requires layout::RawPODMessageCpt<T>
        [[nodiscard]] std::optional<T>
        get(std::string_view key, osal::MonotonicTimePoint now) const noexcept;

        /***
         * @brief read the monotonic write count of `key` without copying payload bytes
         * @param key entry key or local alias
         * @return monotonic commit count (`>= 1` for live keys), or `0` when missing or unready
         */
        [[nodiscard]] std::uint64_t getCount(std::string_view key) const noexcept;

        /***
         * @brief check whether `key` exists in this blackboard or its ancestor chain
         * @param key entry key or local alias
         * @return `true` if a `LocalData` entry is reachable; `false` otherwise
         */
        [[nodiscard]] bool has(std::string_view key) const noexcept;

        /***
         * @brief check whether `key` is missing or expired
         * @param key entry key or local alias
         * @return `true` when missing, expired, or unreadable under contention; `false` when fresh
         * @details skips querying the monotonic clock when the slot uses `Duration::max()` or
         *          non-positive expiration
         */
        [[nodiscard]] bool isExpired(std::string_view key) const noexcept;

        /***
         * @brief check whether `key` is missing or expired at monotonic time `now`
         * @param key entry key or local alias
         * @param now monotonic timestamp used for expiration checks
         * @return `true` when missing, expired, or unreadable under contention; `false` when fresh
         */
        [[nodiscard]] bool
        isExpired(std::string_view key, osal::MonotonicTimePoint now) const noexcept;

        /***
         * @brief check whether this blackboard is attached to a parent blackboard
         * @return `true` when an initialized parent scope is linked
         */
        [[nodiscard]] bool hasParent() const noexcept;

        /***
         * @brief check whether this handle owns the lifecycle of its shared-memory segment
         * @return `true` for the owning creator instance; `false` for attached joiners, staged,
         *         or moved-from instances
         */
        [[nodiscard]] bool isOwner() const noexcept;

        /***
         * @brief check whether this segment and all ancestor segments have live active owners
         * @return `true` when every segment in the chain is active, unreplaced, and owner-locked
         * @details cold-path kernel probe: each segment in the chain queries the owner OFD byte
         *          lock (`fcntl(F_OFD_GETLK)`) and backing-object replacement
         *          (`SHM::isBackingReplaced()`: `fstat`, `shm_open`, `fstat`, `close` — up to 5
         *          system calls per segment) so `SIGKILL`-terminated owners are detected reliably;
         *          invoke on a low-frequency maintenance cadence outside real-time loops
         */
        [[nodiscard]] bool isSessionOk() const noexcept;

        /***
         * @brief get logical name of this blackboard
         * @return logical name view, or empty view if moved-from
         */
        [[nodiscard]] std::string_view getName() const noexcept;

        /***
         * @brief get frozen count of local entries (`LocalData` and `ParentLink`) in this segment
         * @return local entry count, or `0` before `create()` or if moved-from
         */
        [[nodiscard]] std::size_t getEntryCount() const noexcept;

        /***
         * @brief get frozen count of `LocalData` value slots in this segment
         * @return local data slot count, or `0` for pure-alias, staged, or moved-from instances
         */
        [[nodiscard]] std::size_t getSlotCount() const noexcept;

    private:
        /***
         * @brief zero-allocation typed view binding an `entry_t`, `ctrl_slot_t`, and A/B buffers
         * @tparam T trivially copyable standard-layout payload type
         */
        template<typename T>
            requires layout::RawPODMessageCpt<T>
        class slot_view_t {
        public:
            /***
             * @brief construct view over an existing local entry, control block, and A/B data pair
             */
            slot_view_t(const entry_t* entry, ctrl_slot_t* ctrl, std::byte* base_buf) noexcept;

            /***
             * @brief verify that the entry is `LocalData` matching `T`'s type ID, size, and
             *        alignment
             */
            [[nodiscard]] bool check() const noexcept;

            /***
             * @brief atomically store `value`, `now`, and `expiration` into the inactive buffer
             *        and advance `count`
             * @return new monotonic commit count
             */
            std::uint64_t
            write(const T& value, osal::Duration expiration, osal::MonotonicTimePoint now) noexcept;

            /***
             * @brief store `value`, `now`, and `expiration` into a pre-validated slot without
             *        touching `entry_t`
             * @return new monotonic commit count
             */
            [[nodiscard]] static std::uint64_t writeUnchecked(
                ctrl_slot_t* ctrl,
                std::byte* base_buf,
                std::uint32_t slot_stride,
                const T& value,
                osal::Duration expiration,
                osal::MonotonicTimePoint now
            ) noexcept;

            /***
             * @brief optimistically read a non-expired value snapshot with metadata from a
             *        pre-validated slot without touching `entry_t`
             */
            [[nodiscard]] static std::optional<SlotSnapshot<T>> readWithMetaUnchecked(
                ctrl_slot_t* ctrl,
                std::byte* base_buf,
                std::uint32_t slot_stride,
                const osal::MonotonicTimePoint* explicit_now
            ) noexcept;

            /***
             * @brief optimistically read a non-expired value snapshot with metadata
             */
            [[nodiscard]] std::optional<SlotSnapshot<T>> readWithMeta(
                const osal::MonotonicTimePoint* explicit_now
            ) const noexcept;

            /***
             * @brief optimistically read a non-expired value snapshot from the active buffer
             */
            [[nodiscard]] std::optional<T> read(
                const osal::MonotonicTimePoint* explicit_now
            ) const noexcept;

        private:
            const entry_t* entry_;
            ctrl_slot_t* ctrl_;
            std::byte* base_buf_;
        };

        /***
         * @brief internal key-lookup read helper supporting lazy or explicit monotonic timestamps
         */
        template<typename T>
            requires layout::RawPODMessageCpt<T>
        [[nodiscard]] std::optional<T>
        getImpl(std::string_view key, const osal::MonotonicTimePoint* explicit_now) const noexcept;

        /***
         * @brief internal expiration-check helper supporting lazy or explicit monotonic timestamps
         */
        [[nodiscard]] bool isExpiredImpl(
            std::string_view key,
            const osal::MonotonicTimePoint* explicit_now
        ) const noexcept;

        /***
         * @brief validate and resolve `key` to its target `storage_t` and `entry_t`
         */
        template<typename SelfT>
        [[nodiscard]] static auto resolveValidatedEntry(SelfT& self, std::string_view key);

        /***
         * @brief resolve and type-check `key` on a mutable or const `Blackboard`
         */
        template<typename T, typename SelfT>
            requires layout::RawPODMessageCpt<std::remove_const_t<T>>
        [[nodiscard]] static SlotHandle<T> resolveSlot(SelfT& self, std::string_view key);

        /***
         * @brief attach to an existing named blackboard, waiting briefly for header magic
         */
        [[nodiscard]] static std::unique_ptr<scope_t>
        attach(std::string_view name, std::size_t depth = 0U);

        /***
         * @brief temporary creation-time schema staging buffer, released once `create()` succeeds
         */
        std::unique_ptr<staging_t> staging_;

        /***
         * @brief owned scope holding the mapped storage and parent chain
         */
        std::unique_ptr<scope_t> scope_;
    };

} // namespace comm

using comm::BBState;
using comm::Blackboard;
} // namespace mar

#include "miniawarch/impl/comm/blackboard_impl.hpp"

#endif //! COMM__BLACKBOARD_HPP
