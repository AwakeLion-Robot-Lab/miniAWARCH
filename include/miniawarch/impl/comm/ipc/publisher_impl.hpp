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

#ifndef IMPL__COMM__IPC__PUBLISHER_IMPL_HPP
#define IMPL__COMM__IPC__PUBLISHER_IMPL_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace miniawarch {
namespace comm {
    namespace ipc {
        template<typename MsgT>
        inline std::size_t Publisher<MsgT>::computeRegionSize(std::size_t depth)
        {
            if (!layout::isPow2(depth)
                || depth > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
            {
                throw std::invalid_argument(
                    "Publisher: depth must be a power of 2 in [2, UINT32_MAX]"
                );
            }

            if constexpr (kPoolMode)
            {
                if (sizeof(MsgT)
                    > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
                {
                    throw std::invalid_argument("Publisher: sizeof(MsgT) exceeds uint32_t");
                }
                const std::size_t bytes = layout::poolTopicRegionSize(
                    utils::PacketBuffer::regionSize(
                        static_cast<std::uint32_t>(depth),
                        static_cast<std::uint32_t>(sizeof(MsgT))
                    )
                );
                if (bytes == 0)
                {
                    throw std::invalid_argument("Publisher: pool region size overflow");
                }
                return bytes;
            }
            else
            {
                const std::size_t bytes =
                    layout::inlineRegionSize(depth, sizeof(MsgT), alignof(MsgT));
                if (bytes == 0)
                {
                    throw std::invalid_argument("Publisher: inline region size overflow");
                }
                return bytes;
            }
        }

        template<typename MsgT>
        inline Publisher<MsgT>::Publisher(std::string_view topic, std::size_t depth):
            topic_(topic),
            depth_(depth),
            region_(
                layout::encodeTopicShmName(topic),
                computeRegionSize(depth),
                osal::ShmOpenMode::CreateOrRecover
            )
        {
            if (!region_.isOwner())
            {
                throw std::runtime_error("Publisher: failed to acquire exclusive topic ownership");
            }

            std::byte* base = region_.data();
            const std::size_t total_bytes = region_.size();

            std::memset(base, 0, layout::kHeaderSize);
            header_ = ::new (base) layout::TopicHeader {};
            header_->version = layout::kVersion;
            header_->type_size = static_cast<std::uint32_t>(sizeof(MsgT));
            header_->type_align = static_cast<std::uint32_t>(alignof(MsgT));
            header_->depth = static_cast<std::uint32_t>(depth_);
            header_->type_id = layout::typeId<MsgT>();
            header_->total_bytes = static_cast<std::uint64_t>(total_bytes);
            header_->pool_mode = static_cast<std::uint8_t>(kPoolMode ? 1U : 0U);
            header_->head.store(0, std::memory_order_relaxed);

            if constexpr (kPoolMode)
            {
                header_->inline_stride = 0;
                pkt_.emplace(
                    base + layout::poolOffset(),
                    total_bytes - layout::poolOffset(),
                    static_cast<std::uint32_t>(depth_),
                    static_cast<std::uint32_t>(sizeof(MsgT)),
                    true
                );
            }
            else
            {
                stride_ = layout::inlineStride(sizeof(MsgT), alignof(MsgT));
                mask_ = static_cast<std::uint64_t>(depth_) - 1ULL;
                header_->inline_stride = static_cast<std::uint32_t>(stride_);

                std::byte* seq_base = base + layout::inlineSeqOffset();
                seq_array_ = reinterpret_cast<std::atomic<std::uint64_t>*>(seq_base);
                data_ = base + layout::inlineDataOffset(depth_, alignof(MsgT));

                for (std::size_t i = 0; i < depth_; ++i)
                {
                    auto* seq = ::new (seq_base + i * sizeof(std::atomic<std::uint64_t>))
                        std::atomic<std::uint64_t> { 0 };
                    seq->store(0, std::memory_order_relaxed);
                }
            }

            /* publish magic last with release so joining subscribers observe the full header */
            header_->magic.store(layout::kMagic, std::memory_order_release);
        }

        template<typename MsgT>
        inline std::size_t Publisher<MsgT>::depth() const noexcept
        {
            return depth_;
        }

        template<typename MsgT>
        inline constexpr bool Publisher<MsgT>::isPoolMode() noexcept
        {
            return kPoolMode;
        }

        template<typename MsgT>
        inline bool Publisher<MsgT>::publishImpl(const MsgT& msg) noexcept
        {
            if constexpr (!kPoolMode)
            {
                utils::seqlock_write(
                    seq_array_,
                    pos_,
                    mask_,
                    &header_->head,
                    [this, &msg](std::size_t idx) noexcept {
                        utils::details::seqlockAtomicStoreBytes(
                            data_ + idx * stride_,
                            &msg,
                            sizeof(MsgT)
                        );
                    }
                );
                ++pos_;
                return true;
            }
            else
            {
                auto handle = pkt_->tryReserve();
                if (!handle)
                {
                    return false;
                }
                std::memcpy(handle->data(), &msg, sizeof(MsgT));
                return pkt_->commit(std::move(*handle), sizeof(MsgT));
            }
        }

        template<typename MsgT>
        inline std::optional<typename Publisher<MsgT>::WriteHandle>
        Publisher<MsgT>::tryLoanImpl() noexcept
            requires(kPoolMode)
        {
            return pkt_->tryReserve();
        }

        template<typename MsgT>
        inline bool Publisher<MsgT>::publishHandleImpl(WriteHandle&& handle) noexcept
            requires(kPoolMode)
        {
            return pkt_->commit(std::move(handle), sizeof(MsgT));
        }

        template<typename MsgT>
        inline std::string_view Publisher<MsgT>::topicImpl() const noexcept
        {
            return topic_;
        }

        template<typename MsgT>
        inline std::uint64_t Publisher<MsgT>::droppedCountImpl() const noexcept
        {
            if constexpr (kPoolMode)
            {
                return pkt_->droppedCount();
            }
            return 0;
        }

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__PUBLISHER_IMPL_HPP
