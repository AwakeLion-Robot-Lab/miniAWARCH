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

#ifndef IMPL__COMM__IPC__SUBSCRIBER_IMPL_HPP
#define IMPL__COMM__IPC__SUBSCRIBER_IMPL_HPP

// C++ standard library
#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <new>
#include <stdexcept>
#include <string>
#include <string_view>

// POSIX headers
#include <sched.h>
#include <time.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace miniawarch {
namespace comm {
    namespace ipc {
        namespace details {
            inline constexpr std::int64_t kMagicWaitDeadlineNs = 50'000'000LL;

            inline std::int64_t subscriberNowNs() noexcept
            {
                struct timespec ts {};
                (void)::clock_gettime(CLOCK_MONOTONIC, &ts);
                return static_cast<std::int64_t>(ts.tv_sec) * 1'000'000'000LL
                    + static_cast<std::int64_t>(ts.tv_nsec);
            }
        } // namespace details

        template<typename MsgT>
        inline Subscriber<MsgT>::Subscriber(std::string_view topic):
            topic_(topic),
            region_(layout::encodeTopicShmName(topic), 0, osal::ShmOpenMode::OpenExisting)
        {
            if (region_.size() < layout::kHeaderSize)
            {
                throw std::runtime_error("Subscriber: shared-memory segment smaller than header");
            }

            std::byte* base = region_.data();
            header_ = std::launder(reinterpret_cast<layout::TopicHeader*>(base));

            /* wait up to 50 ms for publisher's release store on magic after ftruncate */
            bool ready = false;
            const std::int64_t deadline =
                details::subscriberNowNs() + details::kMagicWaitDeadlineNs;
            int yields = 0;
            for (;;)
            {
                if (header_->magic.load(std::memory_order_acquire) == layout::kMagic)
                {
                    ready = true;
                    break;
                }
                if (details::subscriberNowNs() >= deadline)
                {
                    break;
                }
                if (++yields <= 64)
                {
                    ::sched_yield();
                }
                else
                {
                    struct timespec req { 0, 50'000 };
                    (void)::nanosleep(&req, nullptr);
                }
            }
            if (!ready)
            {
                throw std::runtime_error("Subscriber: topic header magic not initialized");
            }

            if (header_->version != layout::kVersion)
            {
                throw std::runtime_error("Subscriber: wire layout version mismatch");
            }
            if (header_->type_size != sizeof(MsgT))
            {
                throw std::runtime_error("Subscriber: message size mismatch");
            }
            if (header_->type_align != alignof(MsgT))
            {
                throw std::runtime_error("Subscriber: message alignment mismatch");
            }
            if (header_->type_id != layout::typeId<MsgT>())
            {
                throw std::runtime_error("Subscriber: message type identity mismatch");
            }
            if (header_->pool_mode != static_cast<std::uint8_t>(kPoolMode ? 1U : 0U))
            {
                throw std::runtime_error("Subscriber: topic channel mode mismatch");
            }
            if (!layout::isPow2(header_->depth))
            {
                throw std::runtime_error("Subscriber: invalid topic depth in header");
            }

            depth_ = static_cast<std::size_t>(header_->depth);

            if constexpr (kPoolMode)
            {
                if (header_->inline_stride != 0)
                {
                    throw std::runtime_error("Subscriber: non-zero inline_stride in pool mode");
                }
                const std::size_t expected_total = layout::poolTopicRegionSize(
                    utils::PacketBuffer::regionSize(
                        header_->depth,
                        static_cast<std::uint32_t>(sizeof(MsgT))
                    )
                );
                if (expected_total == 0
                    || header_->total_bytes != static_cast<std::uint64_t>(expected_total)
                    || region_.size() < expected_total)
                {
                    throw std::runtime_error("Subscriber: pool region size mismatch");
                }

                pkt_.emplace(
                    base + layout::poolOffset(),
                    region_.size() - layout::poolOffset(),
                    header_->depth,
                    static_cast<std::uint32_t>(sizeof(MsgT)),
                    false
                );

                /* O(1) late-joining: position cursor one step behind latest committed frame */
                const std::uint64_t cur_pos = pkt_->position();
                last_pos_ = cur_pos > 0ULL ? (cur_pos - 1ULL) : 0ULL;
            }
            else
            {
                const std::size_t expected_stride =
                    layout::inlineStride(sizeof(MsgT), alignof(MsgT));
                const std::size_t expected_total =
                    layout::inlineRegionSize(depth_, sizeof(MsgT), alignof(MsgT));
                if (header_->inline_stride != expected_stride || expected_total == 0
                    || header_->total_bytes != static_cast<std::uint64_t>(expected_total)
                    || region_.size() < expected_total)
                {
                    throw std::runtime_error("Subscriber: inline layout metadata mismatch");
                }

                stride_ = expected_stride;
                mask_ = static_cast<std::uint64_t>(depth_) - 1ULL;
                seq_array_ = std::launder(
                    reinterpret_cast<std::atomic<std::uint64_t>*>(base + layout::inlineSeqOffset())
                );
                data_ = base + layout::inlineDataOffset(depth_, alignof(MsgT));

                /* O(1) late-joining: align cursor directly to the latest published slot */
                const std::uint64_t cur_head = header_->head.load(std::memory_order_acquire);
                tail_.store(cur_head > 0ULL ? (cur_head - 1ULL) : 0ULL, std::memory_order_relaxed);
            }
        }

        template<typename MsgT>
        inline std::size_t Subscriber<MsgT>::depth() const noexcept
        {
            return depth_;
        }

        template<typename MsgT>
        inline constexpr bool Subscriber<MsgT>::isPoolMode() noexcept
        {
            return kPoolMode;
        }

        template<typename MsgT>
        inline bool Subscriber<MsgT>::subscribeImpl(MsgT& out) noexcept
        {
            if constexpr (kPoolMode)
            {
                auto handle = tryBorrowImpl();
                if (!handle)
                {
                    return false;
                }
                std::memcpy(&out, handle->data(), sizeof(MsgT));
                return true;
            }
            else
            {
                using RawBuf = std::array<std::byte, sizeof(MsgT)>;
                auto raw = utils::seqlock_batch_read<RawBuf>(
                    seq_array_,
                    mask_,
                    &header_->head,
                    &tail_,
                    [this](std::size_t idx) noexcept {
                        RawBuf tmp;
                        utils::details::seqlockAtomicLoadBytes(
                            tmp.data(),
                            data_ + idx * stride_,
                            sizeof(MsgT)
                        );
                        return tmp;
                    },
                    [](RawBuf&&) noexcept {}
                );
                if (!raw)
                {
                    return false;
                }
                std::memcpy(&out, raw->data(), sizeof(MsgT));
                return true;
            }
        }

        template<typename MsgT>
        inline std::optional<typename Subscriber<MsgT>::ReadHandle>
        Subscriber<MsgT>::tryBorrowImpl() noexcept
            requires(kPoolMode)
        {
            if (pkt_->position() == last_pos_)
            {
                return std::nullopt;
            }
            std::uint64_t consumed = 0;
            auto handle = pkt_->tryAcquire(&consumed);
            if (!handle || handle->size() < sizeof(MsgT))
            {
                return std::nullopt;
            }
            last_pos_ = consumed;
            return handle;
        }

        template<typename MsgT>
        inline std::string_view Subscriber<MsgT>::topicImpl() const noexcept
        {
            return topic_;
        }

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__SUBSCRIBER_IMPL_HPP
