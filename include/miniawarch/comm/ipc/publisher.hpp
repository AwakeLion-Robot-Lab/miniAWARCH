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

#ifndef COMM__IPC__PUBLISHER_HPP
#define COMM__IPC__PUBLISHER_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string_view>

// miniAWARCH library
#include "miniawarch/comm/base_publisher.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/packet_buffer.hpp"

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
     * @brief local POSIX shared-memory inter-process communication
     */
    namespace ipc {
        /***
         * @brief summary returned by `Publisher::cleanupDeadSubscribers()`
         */
        struct CleanupResult {
            /***
             * @brief number of terminated pool subscriber registrations cleaned up
             */
            std::size_t subscribers { 0 };

            /***
             * @brief total slot ownership pin bits cleared across cleaned subscribers
             */
            std::size_t cleared_pins { 0 };

            /***
             * @brief number of pool slots that transitioned to completely free (`owners == 0`)
             */
            std::size_t freed_slots { 0 };
        };

        /***
         * @brief single-writer shared-memory IPC publisher with compile-time tri-channel dispatch
         * @tparam MsgT message type: fixed raw POD (`Inline` for `<= 64 B`, `RawPool` for
         *              `> 64 B`), variable-length raw POD (`is_raw_variable_v<MsgT>` ->
         *              `RawPool`), or non-POD specializing `SerializerTraits<MsgT>`
         *              (`SerializedPool` using FlatBuffers wire format)
         * @details fixed channels accept `(topic, depth = kDefaultDepth)` with slot capacity equal
         *          to `sizeof(MsgT)`. Explicit-capacity channels (variable-length `RawPool` and
         *          `SerializedPool`) accept `(topic, capacity, depth = kDefaultDepth)`. Each
         *          `Publisher` instance is intended for single-writer use within the process that
         *          constructed it and must not be shared across `fork()` without `exec()` because
         *          inherited descriptors keep open file description locks alive; all loaned
         *          `WriteHandle` objects must be destroyed or published before the `Publisher` is
         *          destroyed.
         */
        template<typename MsgT>
        class Publisher final: public BasePublisher<Publisher<MsgT>, MsgT> {
        private:
            /***
             * @brief compile-time wire contract helper for `MsgT`
             */
            using Contract = comm::details::TopicContract<MsgT>;

        public:
            /***
             * @brief CRTP base class alias
             */
            using Base = BasePublisher<Publisher<MsgT>, MsgT>;

            /***
             * @brief publisher pointer type
             */
            using Ptr = std::unique_ptr<Publisher<MsgT>>;

            /***
             * @brief process-local writable slot handle alias for pool-mode publishing
             */
            using WriteHandle = utils::MemPool::WriteHandle;

            /***
             * @brief fixed POD header type at offset 0 for raw fixed and variable channels
             */
            using RawHeader = typename Contract::RawHeader;

            /***
             * @brief compile-time flag indicating a variable-length `RawPool` message
             */
            static constexpr bool kRawVariable = Contract::kRawVariable;

            /***
             * @brief compile-time selected `ChannelMode` (`Inline`, `RawPool`, or `SerializedPool`)
             */
            static constexpr layout::ChannelMode kChannelMode = Contract::kChannelMode;

            /***
             * @brief compile-time flag indicating `PacketBuffer` + `MemPool` backing
             */
            static constexpr bool kPoolMode = Contract::kPoolMode;

            /***
             * @brief compile-time flag indicating FlatBuffers `SerializedPool` mode
             */
            static constexpr bool kSerializedMode = Contract::kSerializedMode;

            /***
             * @brief compile-time flag indicating whether caller must supply slot `capacity`
             */
            static constexpr bool kNeedsExplicitCapacity = Contract::kNeedsExplicitCapacity;

            /***
             * @brief default ring depth (`64` for `Inline`, `8` for pool modes)
             */
            static constexpr std::size_t kDefaultDepth =
                kPoolMode ? layout::kDefaultPoolDepth : layout::kDefaultInlineDepth;

            /***
             * @brief create or recover a fixed-size shared-memory topic (`Inline` or fixed
             *        `RawPool`)
             * @param topic hierarchical topic name (for example `"imu"` or `"robot/sensors/imu"`)
             * @param depth ring or pool slot count (power of 2 and `>= 2`; defaults to
             *              `kDefaultDepth`)
             * @throw std::invalid_argument invalid topic name or invalid `depth`
             * @throw std::system_error POSIX failure or active owner holding the topic
             */
            explicit Publisher(std::string_view topic, std::size_t depth = kDefaultDepth)
                requires(!kNeedsExplicitCapacity);

            /***
             * @brief create or recover an explicit-capacity topic (variable `RawPool` or
             *        `SerializedPool`)
             * @param topic hierarchical topic name (for example `"lidar/cloud"` or `"plan/path"`)
             * @param capacity maximum payload byte capacity per slot (`>= sizeof(RawHeader)` for
             *                 variable `RawPool`; `>= 8` and multiple of 8 for `SerializedPool`)
             * @param depth pool slot count (power of 2 and `>= 2`; defaults to `kDefaultDepth`)
             * @throw std::invalid_argument invalid topic name, `capacity`, or `depth`
             * @throw std::system_error POSIX failure or active owner holding the topic
             */
            Publisher(
                std::string_view topic,
                std::size_t capacity,
                std::size_t depth = kDefaultDepth
            )
                requires(kNeedsExplicitCapacity);

            /***
             * @brief mark lifecycle closed, release publisher OFD lock, and unlink the owned segment
             */
            ~Publisher();

            /***
             * @brief disable copying and moving
             */
            Publisher(const Publisher&) = delete;
            Publisher& operator=(const Publisher&) = delete;
            Publisher(Publisher&&) = delete;
            Publisher& operator=(Publisher&&) = delete;

            /***
             * @brief get configured ring or pool slot count
             * @return slot count
             */
            [[nodiscard]] std::size_t getDepth() const noexcept;

            /***
             * @brief get upper bound on historical frames buffered by this topic's backing storage
             * @details returns `getDepth()` in `Inline` mode (`getDepth() - 1` under concurrent
             *          writing) and `getDepth() - 1` in pool modes (concurrent subscriber slot
             *          pinning may shed oldest history down to `1` so publishing remains
             *          non-blocking)
             * @return finite history upper bound in frames
             */
            [[nodiscard]] std::size_t getHistoryCapacity() const noexcept;

            /***
             * @brief get configured maximum payload byte capacity per slot
             * @return single-slot payload capacity in bytes
             */
            [[nodiscard]] std::size_t getCapacity() const noexcept;

            /***
             * @brief get compile-time channel mode for this publisher
             * @return `ChannelMode::Inline`, `ChannelMode::RawPool`, or
             *         `ChannelMode::SerializedPool`
             */
            [[nodiscard]] static constexpr layout::ChannelMode getChannelMode() noexcept;

            /***
             * @brief query whether this topic uses `PacketBuffer` + `MemPool`
             * @return `true` in `RawPool` and `SerializedPool`
             */
            [[nodiscard]] static constexpr bool isPoolMode() noexcept;

            /***
             * @brief get total frames dropped due to serialization overflow or invalid output
             * @return monotonic serialization error counter (`0` in raw modes)
             */
            [[nodiscard]] std::uint64_t getSerializeErrorCount() const noexcept;

            /***
             * @brief explicitly clear pool slots pinned by abnormally terminated subscribers
             * @details intended to be called on a caller-controlled maintenance cadence outside the
             *          `publish()` / `tryLoan()` hot path; probes each registered subscriber's
             *          Linux OFD byte lock and idempotently clears slot pins only after acquiring
             *          that lock exclusively. Live and stopped subscribers are never affected.
             *          Returns zeros in `Inline` mode.
             * @return counts of cleaned subscribers, cleared pin bits, and newly freed slots
             */
            [[nodiscard]] CleanupResult cleanupDeadSubscribers() noexcept;

            /***
             * @brief configure optional cooldown-throttled automatic dead-subscriber reclamation
             * @param cooldown minimum monotonic interval between automatic
             *                 `cleanupDeadSubscribers()` scans on pool exhaustion (`<= 0` disables)
             */
            void setAutoReclaimCooldown(osal::Duration cooldown) noexcept;

            /***
             * @brief get configured automatic dead-subscriber reclamation cooldown (`0` if off)
             */
            [[nodiscard]] osal::Duration getAutoReclaimCooldown() const noexcept;

        private:
            friend class BasePublisher<Publisher<MsgT>, MsgT>;

            /***
             * @brief internal tag selecting the shared delegating constructor
             */
            struct init_tag_t {};

            /***
             * @brief shared constructor initializing `TopicHeader` and channel storage
             */
            Publisher(init_tag_t, std::string_view topic, std::size_t capacity, std::size_t depth);

            /***
             * @brief CRTP value publish (`Inline`, fixed `RawPool`, and `SerializedPool`)
             */
            bool publishImpl(const MsgT& msg) noexcept(!kSerializedMode)
                requires(!kRawVariable);

            /***
             * @brief CRTP zero-copy slot loan implementation (enabled in `RawPool`)
             */
            [[nodiscard]] std::optional<WriteHandle> tryLoanImpl() noexcept
                requires(kChannelMode == layout::ChannelMode::RawPool);

            /***
             * @brief CRTP fixed-size zero-copy handle publish implementation (fixed `RawPool`)
             */
            bool publishHandleImpl(WriteHandle&& handle) noexcept
                requires(kChannelMode == layout::ChannelMode::RawPool && !kRawVariable);

            /***
             * @brief CRTP sized zero-copy handle publish implementation (variable `RawPool`)
             */
            bool publishHandleImpl(WriteHandle&& handle, std::size_t size) noexcept
                requires(kChannelMode == layout::ChannelMode::RawPool && kRawVariable);

            /***
             * @brief CRTP dropped-frame counter getter (pool drops plus serialization errors)
             */
            [[nodiscard]] std::uint64_t droppedCountImpl() const noexcept;

            /***
             * @brief reserve a pool slot, retrying once after throttled dead-subscriber reclamation
             */
            [[nodiscard]] std::optional<WriteHandle> tryReservePoolSlot() noexcept;

            /***
             * @brief validate `capacity` and `depth` and compute total shared-memory byte length
             */
            static std::size_t computeRegionSize(std::size_t capacity, std::size_t depth);

            /***
             * @brief configured maximum payload byte capacity per slot
             */
            std::size_t capacity_ { 0 };

            /***
             * @brief configured ring or pool slot count
             */
            std::size_t depth_ { 0 };

            /***
             * @brief owned POSIX shared-memory segment
             */
            osal::SHM<osal::SHMType::Normal> region_;

            /***
             * @brief mapped pointer to `TopicHeader`
             */
            layout::TopicHeader* header_ { nullptr };

            /***
             * @brief packet buffer plane emplaced in pool modes
             */
            std::optional<utils::PacketBuffer> pkt_;

            /***
             * @brief inline per-slot seqlock sequence array (`Inline` mode)
             */
            std::atomic<std::uint64_t>* seq_array_ { nullptr };

            /***
             * @brief inline aligned payload storage base (`Inline` mode)
             */
            std::byte* data_ { nullptr };

            /***
             * @brief inline ring index bitmask (`depth_ - 1`)
             */
            std::uint64_t mask_ { 0 };

            /***
             * @brief inline slot stride in bytes
             */
            std::size_t stride_ { 0 };

            /***
             * @brief local monotonic seqlock write position (`Inline` mode)
             */
            std::uint64_t pos_ { 0 };

            /***
             * @brief monotonic serialization error counter (`SerializedPool` mode)
             */
            std::uint64_t serialize_errors_ { 0 };

            /***
             * @brief optional automatic dead-subscriber reclamation cooldown (`0` = disabled)
             */
            osal::Duration auto_reclaim_cooldown_ { osal::Duration::zero() };

            /***
             * @brief monotonic timestamp of the last automatic reclamation scan
             */
            osal::MonotonicTimePoint last_reclaim_check_ { osal::MonotonicTimePoint::epoch() };
        };

    } // namespace ipc
} // namespace comm

using comm::ipc::CleanupResult;
using comm::ipc::Publisher;
} // namespace mar

#include "miniawarch/impl/comm/ipc/publisher_impl.hpp"

#endif //! COMM__IPC__PUBLISHER_HPP
