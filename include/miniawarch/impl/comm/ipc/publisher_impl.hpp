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
#include <bit>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <new>
#include <optional>
#include <span>
#include <stdexcept>
#include <string_view>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/impl/comm/ipc/subscriber_registry_impl.hpp"
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace miniawarch {
namespace comm {
    namespace ipc {
        template<typename MsgT>
        inline std::size_t
        Publisher<MsgT>::computeRegionSize(std::size_t capacity, std::size_t depth)
        {
            if (!utils::isPow2Capacity(depth)
                || depth > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
            {
                throw std::invalid_argument(
                    "Publisher: depth must be a power of 2 in [2, UINT32_MAX]"
                );
            }
            if (!Contract::isValidCapacity(capacity))
            {
                throw std::invalid_argument("Publisher: invalid slot capacity for channel mode");
            }

            if constexpr (kPoolMode)
            {
                const std::size_t bytes = layout::getPoolTopicRegionSize(
                    utils::PacketBuffer::getRegionSize(
                        static_cast<std::uint32_t>(depth),
                        static_cast<std::uint32_t>(capacity)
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
                    layout::getInlineRegionSize(depth, sizeof(MsgT), alignof(MsgT));
                if (bytes == 0)
                {
                    throw std::invalid_argument("Publisher: inline region size overflow");
                }
                return bytes;
            }
        }

        template<typename MsgT>
        inline Publisher<MsgT>::Publisher(
            init_tag_t,
            std::string_view topic,
            std::size_t capacity,
            std::size_t depth
        ):
            Base(topic),
            capacity_(capacity),
            depth_(depth),
            region_(
                layout::encodeTopicShmName(topic),
                computeRegionSize(capacity, depth),
                osal::SHMOpenMode::CreateOrRecover
            )
        {
            if (!region_.isOwner())
            {
                throw std::runtime_error("Publisher: failed to acquire exclusive topic ownership");
            }
            if (!region_.tryLockRange(layout::kPublisherLockOffset, 1U))
            {
                throw std::runtime_error("Publisher: failed to acquire publisher liveness lock");
            }

            /* create the shared memory region */
            std::byte* base = region_.getData();
            const std::size_t total_bytes = region_.getSize();

            /* create the topic header and put it into the shared memory via placement new */
            std::memset(base, 0, layout::kHeaderSize);
            /* placement new */
            header_ = ::new (base) layout::TopicHeader {};
            /* initialize the topic header */
            header_->version = layout::kVersion;
            header_->type_size = Contract::typeSize();
            header_->type_align = Contract::typeAlign();
            header_->depth = static_cast<std::uint32_t>(depth_);
            header_->type_id = Contract::typeID();
            header_->total_bytes = static_cast<std::uint64_t>(total_bytes);
            header_->channel_mode = static_cast<std::uint8_t>(kChannelMode);
            header_->serializer_id = Contract::serializerID();
            header_->capacity = static_cast<std::uint32_t>(capacity_);
            header_->head.store(0, std::memory_order_relaxed);
            header_->topic_state.store(layout::TopicState::Active, std::memory_order_relaxed);
            header_->active_sub.store(0ULL, std::memory_order_relaxed);

            /* whether inline mode or pool mode */
            if constexpr (kPoolMode)
            {
                /* pool mode to create packetbuffer */
                header_->inline_stride = 0;
                pkt_.emplace(
                    base + layout::getPoolOffset(),
                    total_bytes - layout::getPoolOffset(),
                    static_cast<std::uint32_t>(depth_),
                    static_cast<std::uint32_t>(capacity_),
                    true
                );
            }
            else
            {
                /* while we do not need handle transitions in inline mode, just seqlock array and data array */
                stride_ = layout::getInlineStride(sizeof(MsgT), alignof(MsgT));
                mask_ = static_cast<std::uint64_t>(depth_) - 1ULL;
                header_->inline_stride = static_cast<std::uint32_t>(stride_);

                std::byte* seq_base = base + layout::getInlineSeqOffset();
                seq_array_ = reinterpret_cast<std::atomic<std::uint64_t>*>(seq_base);
                data_ = base + layout::getInlineDataOffset(depth_, alignof(MsgT));

                for (std::size_t i = 0; i < depth_; ++i)
                {
                    (void)::new (seq_base + i * sizeof(std::atomic<std::uint64_t>))
                        std::atomic<std::uint64_t> { 0 };
                }
            }

            /* publish magic last with release so joining subscribers observe the full header */
            header_->magic.store(layout::kMagic, std::memory_order_release);
        }

        template<typename MsgT>
        inline Publisher<MsgT>::Publisher(std::string_view topic, std::size_t depth)
            requires(!kNeedsExplicitCapacity)
            : Publisher(init_tag_t {}, topic, sizeof(MsgT), depth)
        {}

        template<typename MsgT>
        inline Publisher<MsgT>::Publisher(
            std::string_view topic,
            std::size_t capacity,
            std::size_t depth
        )
            requires(kNeedsExplicitCapacity)
            : Publisher(init_tag_t {}, topic, capacity, depth)
        {}

        template<typename MsgT>
        inline Publisher<MsgT>::~Publisher()
        {
            if (header_ != nullptr)
            {
                header_->topic_state.store(layout::TopicState::Closed, std::memory_order_release);
            }
            pkt_.reset();
            (void)region_.unlockRange(layout::kPublisherLockOffset, 1U);
        }

        template<typename MsgT>
        inline std::size_t Publisher<MsgT>::getDepth() const noexcept
        {
            return depth_;
        }

        template<typename MsgT>
        inline std::size_t Publisher<MsgT>::getHistoryCapacity() const noexcept
        {
            if constexpr (kPoolMode)
            {
                return static_cast<std::size_t>(pkt_->getHistoryCapacity());
            }
            return depth_;
        }

        template<typename MsgT>
        inline std::size_t Publisher<MsgT>::getCapacity() const noexcept
        {
            return capacity_;
        }

        template<typename MsgT>
        inline constexpr layout::ChannelMode Publisher<MsgT>::getChannelMode() noexcept
        {
            return kChannelMode;
        }

        template<typename MsgT>
        inline constexpr bool Publisher<MsgT>::isPoolMode() noexcept
        {
            return kPoolMode;
        }

        template<typename MsgT>
        inline std::uint64_t Publisher<MsgT>::getSerializeErrorCount() const noexcept
        {
            return serialize_errors_;
        }

        template<typename MsgT>
        inline CleanupResult Publisher<MsgT>::cleanupDeadSubscribers() noexcept
        {
            CleanupResult result;
            if constexpr (kPoolMode)
            {
                auto& subscribers = header_->active_sub;
                auto active = subscribers.load(std::memory_order_acquire);
                while (active != 0)
                {
                    const auto id = static_cast<std::uint32_t>(std::countr_zero(active));
                    active &= active - 1;
                    if (!region_.tryLockRange(layout::getSubscriberLockOffset(id), 1U))
                    {
                        continue;
                    }
                    // A clean detach can finish between the snapshot and lock acquisition.
                    if (subscribers.load(std::memory_order_acquire) & (1ULL << id))
                    {
                        const auto pins = pkt_->clearOwner(id);
                        ++result.subscribers;
                        result.cleared_pins += pins.cleared_pins;
                        result.freed_slots += pins.freed_slots;
                    }
                    details::releasePoolSubscriberSlot(region_, *header_, id);
                }
            }
            return result;
        }

        template<typename MsgT>
        inline bool Publisher<MsgT>::publishImpl(const MsgT& msg) noexcept(!kSerializedMode)
            requires(!kRawVariable)
        {
            if constexpr (!kPoolMode)
            {
                utils::seqlockWrite(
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
            else if constexpr (kSerializedMode)
            {
                auto handle = pkt_->tryReserve();
                if (!handle)
                {
                    return false;
                }
                const auto slice = Serializer<MsgT>::serialize(
                    msg,
                    std::span<std::byte>(handle->getData(), handle->getCapacity())
                );
                if (!slice)
                {
                    ++serialize_errors_;
                    return false;
                }
                return pkt_->commit(std::move(*handle), slice->serialized_size, slice->offset);
            }
            else
            {
                auto handle = pkt_->tryReserve();
                if (!handle)
                {
                    return false;
                }
                std::memcpy(handle->getData(), &msg, sizeof(MsgT));
                return pkt_->commit(std::move(*handle), sizeof(MsgT));
            }
        }

        template<typename MsgT>
        inline std::optional<typename Publisher<MsgT>::WriteHandle>
        Publisher<MsgT>::tryLoanImpl() noexcept
            requires(kChannelMode == layout::ChannelMode::RawPool)
        {
            return pkt_->tryReserve();
        }

        template<typename MsgT>
        inline bool Publisher<MsgT>::publishHandleImpl(WriteHandle&& handle) noexcept
            requires(kChannelMode == layout::ChannelMode::RawPool && !kRawVariable)
        {
            return pkt_->commit(std::move(handle), sizeof(MsgT));
        }

        template<typename MsgT>
        inline bool
        Publisher<MsgT>::publishHandleImpl(WriteHandle&& handle, std::size_t size) noexcept
            requires(kChannelMode == layout::ChannelMode::RawPool && kRawVariable)
        {
            if (size < sizeof(RawHeader))
            {
                pkt_->discard(std::move(handle));
                return false;
            }
            return pkt_->commit(std::move(handle), size, 0);
        }

        template<typename MsgT>
        inline std::uint64_t Publisher<MsgT>::droppedCountImpl() const noexcept
        {
            if constexpr (kSerializedMode)
            {
                return pkt_->getDroppedCount() + serialize_errors_;
            }
            else if constexpr (kPoolMode)
            {
                return pkt_->getDroppedCount();
            }
            return 0;
        }

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__PUBLISHER_IMPL_HPP
