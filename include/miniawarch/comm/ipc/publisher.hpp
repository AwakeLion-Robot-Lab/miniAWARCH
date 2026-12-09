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
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/publisher_base.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/utils/packet_buffer.hpp"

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
     * @brief local POSIX shared-memory inter-process communication
     */
    namespace ipc {
        /***
         * @brief single-writer shared-memory IPC publisher with compile-time dual-channel dispatch
         * @tparam MsgT trivially copyable message type (`alignof(MsgT) <= 64`)
         * @details payloads with `sizeof(MsgT) <= 64` use an inline `/dev/shm` seqlock ring;
         *          payloads with `sizeof(MsgT) > 64` use `PacketBuffer` plus `MemPool` and enable
         *          zero-copy `tryLoan()` and handle-based `publish()`. Each `Publisher` instance
         *          is intended for single-writer use; all loaned `WriteHandle` objects must be
         *          destroyed or published before the `Publisher` is destroyed.
         */
        template<typename MsgT>
        class Publisher: public PublisherBase<Publisher<MsgT>, MsgT> {
        public:
            static_assert(
                std::is_trivially_copyable_v<MsgT>,
                "comm::ipc::Publisher<MsgT> requires a trivially copyable message type"
            );
            static_assert(
                alignof(MsgT) <= layout::kCacheLineSize,
                "comm::ipc::Publisher<MsgT> requires alignof(MsgT) <= 64"
            );

            /***
             * @brief compile-time flag selecting zero-copy pool mode (`sizeof(MsgT) > 64`)
             */
            static constexpr bool kPoolMode = sizeof(MsgT) > layout::kInlineThreshold;

            /***
             * @brief default ring depth (`64` for inline mode, `8` for pool mode)
             */
            static constexpr std::size_t kDefaultDepth =
                kPoolMode ? layout::kDefaultPoolDepth : layout::kDefaultInlineDepth;

            /***
             * @brief process-local writable slot handle alias for pool-mode zero-copy publishing
             */
            using WriteHandle = utils::MemPool::WriteHandle;

            /***
             * @brief create or recover the shared-memory topic segment and publish `TopicHeader`
             * @param topic hierarchical topic name (for example `"imu"` or `"robot/sensors/imu"`)
             * @param depth ring slot count (power of 2 and `>= 2`; defaults to `kDefaultDepth`)
             * @throw std::invalid_argument invalid topic name or invalid `depth`
             * @throw std::system_error POSIX failure or active owner holding the topic
             */
            explicit Publisher(std::string_view topic, std::size_t depth = kDefaultDepth);

            /***
             * @brief unmap and unlink the owned topic segment
             */
            ~Publisher() = default;

            /***
             * @brief disable copying and moving
             */
            Publisher(const Publisher&) = delete;
            Publisher& operator=(const Publisher&) = delete;
            Publisher(Publisher&&) = delete;
            Publisher& operator=(Publisher&&) = delete;

            /***
             * @brief get configured ring or pool depth
             * @return slot count
             */
            [[nodiscard]] std::size_t depth() const noexcept;

            /***
             * @brief query whether this message type uses pool mode
             * @return `true` when `sizeof(MsgT) > 64`
             */
            [[nodiscard]] static constexpr bool isPoolMode() noexcept;

        private:
            friend class PublisherBase<Publisher<MsgT>, MsgT>;

            /***
             * @brief CRTP value publish implementation
             */
            bool publishImpl(const MsgT& msg) noexcept;

            /***
             * @brief CRTP zero-copy slot loan implementation (enabled only in pool mode)
             */
            [[nodiscard]] std::optional<WriteHandle> tryLoanImpl() noexcept
                requires(kPoolMode);

            /***
             * @brief CRTP zero-copy handle publish implementation (enabled only in pool mode)
             */
            bool publishHandleImpl(WriteHandle&& handle) noexcept
                requires(kPoolMode);

            /***
             * @brief CRTP topic name getter
             */
            [[nodiscard]] std::string_view topicImpl() const noexcept;

            /***
             * @brief CRTP dropped-frame counter getter
             */
            [[nodiscard]] std::uint64_t droppedCountImpl() const noexcept;

            /***
             * @brief validate `depth` and compute total shared-memory segment size
             */
            static std::size_t computeRegionSize(std::size_t depth);

            /***
             * @brief original logical topic path
             */
            std::string topic_;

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
             * @brief packet buffer plane emplaced in pool mode
             */
            std::optional<utils::PacketBuffer> pkt_;

            /***
             * @brief inline per-slot seqlock sequence array (inline mode)
             */
            std::atomic<std::uint64_t>* seq_array_ { nullptr };

            /***
             * @brief inline aligned payload storage base (inline mode)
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
             * @brief local monotonic seqlock write position (inline mode)
             */
            std::uint64_t pos_ { 0 };
        };

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/ipc/publisher_impl.hpp"

#endif //! COMM__IPC__PUBLISHER_HPP
