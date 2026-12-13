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
#include <memory>
#include <new>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

// POSIX headers
#include <sched.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/impl/comm/ipc/reader_registry_impl.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace miniawarch {
namespace comm {
    namespace ipc {
        /***
         * @brief internal implementation details
         */
        namespace details {
            /***
             * @brief maximum wait duration for publisher header magic publication
             */
            inline constexpr osal::Duration kMagicWaitDeadline =
                osal::Duration::fromMilliseconds(50);

            /***
             * @brief sleep interval after initial yield phase while awaiting magic
             */
            inline constexpr osal::Duration kMagicBackoffSleep =
                osal::Duration::fromMicroseconds(50);

            inline std::string
            validatePolicyAndEncodeTopic(std::string_view topic, ReceivePolicy policy)
            {
                if (policy != ReceivePolicy::Latest && policy != ReceivePolicy::Sequential)
                {
                    throw std::invalid_argument("Subscriber: invalid ReceivePolicy");
                }
                return layout::encodeTopicShmName(topic);
            }
        } // namespace details

        template<typename MsgT>
        inline Subscriber<MsgT>::Session::Session(osal::SHM<osal::SHMType::Normal>&& shm) noexcept:
            region(std::move(shm))
        {}

        template<typename MsgT>
        inline Subscriber<MsgT>::Session::~Session()
        {
            if constexpr (kPoolMode)
            {
                if (this->reader_id != utils::MemPool::kInvalidOwnerId)
                {
                    this->pkt.reset();
                    details::releasePoolReaderSlot(region, *header, this->reader_id);
                }
            }
        }

        template<typename MsgT>
        inline void Subscriber<MsgT>::Session::retain(void* raw) noexcept
        {
            auto* self = static_cast<Session*>(raw);
            self->refcount.fetch_add(1ULL, std::memory_order_relaxed);
        }

        template<typename MsgT>
        inline void Subscriber<MsgT>::Session::release(void* raw) noexcept
        {
            auto* self = static_cast<Session*>(raw);
            if (self->refcount.fetch_sub(1ULL, std::memory_order_acq_rel) == 1ULL)
            {
                delete self;
            }
        }

        template<typename MsgT>
        inline const char* Subscriber<MsgT>::headerError(
            const layout::TopicHeader* header,
            std::size_t mapped_size
        ) noexcept
        {
            if (header->version != layout::kVersion)
            {
                return "Subscriber: wire layout version mismatch";
            }
            if (header->channel_mode != static_cast<std::uint8_t>(kChannelMode))
            {
                return "Subscriber: topic channel mode mismatch";
            }
            if (header->serializer_id != Contract::serializerId())
            {
                return "Subscriber: topic serializer identity mismatch";
            }
            if (header->type_size != Contract::typeSize())
            {
                return "Subscriber: message size mismatch";
            }
            if (header->type_align != Contract::typeAlign())
            {
                return "Subscriber: message alignment mismatch";
            }
            if (header->type_id != Contract::typeId())
            {
                return "Subscriber: message type identity mismatch";
            }
            if (!utils::isPow2Capacity(header->depth))
            {
                return "Subscriber: invalid topic depth in header";
            }
            if (!Contract::isValidCapacity(header->capacity))
            {
                return "Subscriber: invalid slot capacity in header";
            }

            std::size_t expected_total;
            if constexpr (kPoolMode)
            {
                if (header->inline_stride != 0)
                {
                    return "Subscriber: non-zero inline_stride in pool mode";
                }
                expected_total = layout::poolTopicRegionSize(
                    utils::PacketBuffer::regionSize(header->depth, header->capacity)
                );
            }
            else
            {
                if (header->inline_stride != layout::inlineStride(sizeof(MsgT), alignof(MsgT)))
                {
                    return "Subscriber: inline stride mismatch";
                }
                expected_total =
                    layout::inlineRegionSize(header->depth, sizeof(MsgT), alignof(MsgT));
            }
            if (expected_total == 0 || header->total_bytes != expected_total
                || mapped_size < expected_total)
            {
                return "Subscriber: shared-memory region size mismatch";
            }
            return nullptr;
        }

        template<typename MsgT>
        inline bool Subscriber<MsgT>::attachSession(
            osal::SHM<osal::SHMType::Normal>&& region,
            layout::TopicHeader* header,
            bool replay
        )
        {
            auto session = std::make_unique<Session>(std::move(region));
            session->header = header;
            const auto start = [replay](std::uint64_t head) {
                return replay || head == 0 ? 0 : head - 1;
            };

            if constexpr (kPoolMode)
            {
                session->reader_id =
                    details::claimPoolReaderSlot(session->region, *header, session->pkt);
                if (session->reader_id == utils::MemPool::kInvalidOwnerId)
                {
                    return false;
                }

                session->pkt->setLifetimeHooks(session.get(), &Session::retain, &Session::release);
                last_pos_ = start(session->pkt->position());
            }
            else
            {
                auto* base = session->region.data();
                session->stride = header->inline_stride;
                session->mask = header->depth - 1U;
                session->seq_array = std::launder(
                    reinterpret_cast<std::atomic<std::uint64_t>*>(base + layout::inlineSeqOffset())
                );
                session->data = base + layout::inlineDataOffset(header->depth, alignof(MsgT));
                tail_.store(
                    start(header->head.load(std::memory_order_acquire)),
                    std::memory_order_relaxed
                );
            }
            session_ = session.release();
            return true;
        }

        template<typename MsgT>
        inline void Subscriber<MsgT>::detachSession() noexcept
        {
            Session* old = std::exchange(session_, nullptr);
            if (old != nullptr)
            {
                Session::release(old);
            }
        }

        template<typename MsgT>
        inline Subscriber<MsgT>::Subscriber(std::string_view topic, ReceivePolicy policy):
            Base(topic),
            policy_(policy),
            encoded_shm_name_(details::validatePolicyAndEncodeTopic(topic, policy))
        {
            osal::SHM<osal::SHMType::Normal> region(
                encoded_shm_name_,
                0,
                osal::SHMOpenMode::OpenExisting
            );
            if (region.size() < layout::kHeaderSize)
            {
                throw std::runtime_error("Subscriber: shared-memory segment smaller than header");
            }

            auto* header = std::launder(reinterpret_cast<layout::TopicHeader*>(region.data()));

            /* wait up to 50 ms for publisher's release store on magic after ftruncate */
            bool ready = false;
            const osal::MonotonicTimePoint deadline =
                osal::MonotonicTimePoint::now() + details::kMagicWaitDeadline;
            int yields = 0;
            for (;;)
            {
                if (header->magic.load(std::memory_order_acquire) == layout::kMagic)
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
                    osal::sleepFor(details::kMagicBackoffSleep);
                }
            }
            if (!ready)
            {
                throw std::runtime_error("Subscriber: topic header magic not initialized");
            }

            if (const auto* err_msg = headerError(header, region.size()))
            {
                throw std::runtime_error(err_msg);
            }

            if (!attachSession(std::move(region), header, false))
            {
                throw std::runtime_error("Subscriber: pool reader registry capacity exhausted");
            }
        }

        template<typename MsgT>
        inline Subscriber<MsgT>::~Subscriber()
        {
            detachSession();
        }

        template<typename MsgT>
        inline std::size_t Subscriber<MsgT>::depth() const noexcept
        {
            return session_ != nullptr ? session_->header->depth : 0U;
        }

        template<typename MsgT>
        inline std::size_t Subscriber<MsgT>::capacity() const noexcept
        {
            return session_ != nullptr ? session_->header->capacity : 0U;
        }

        template<typename MsgT>
        inline constexpr layout::ChannelMode Subscriber<MsgT>::channelMode() noexcept
        {
            return kChannelMode;
        }

        template<typename MsgT>
        inline constexpr bool Subscriber<MsgT>::isPoolMode() noexcept
        {
            return kPoolMode;
        }

        template<typename MsgT>
        inline std::uint64_t Subscriber<MsgT>::deserializeErrorCount() const noexcept
        {
            return deserialize_errors_;
        }

        template<typename MsgT>
        inline ReceivePolicy Subscriber<MsgT>::receivePolicyImpl() const noexcept
        {
            return policy_;
        }

        template<typename MsgT>
        inline std::uint64_t Subscriber<MsgT>::missedCountImpl() const noexcept
        {
            return missed_count_;
        }

        template<typename MsgT>
        inline std::size_t Subscriber<MsgT>::retentionCapacityImpl() const noexcept
        {
            if (session_ == nullptr)
            {
                return 0U;
            }
            if constexpr (kPoolMode)
            {
                return static_cast<std::size_t>(session_->pkt->maxRetainedCount());
            }
            return depth();
        }

        template<typename MsgT>
        inline bool Subscriber<MsgT>::isPublisherReplacedImpl() const noexcept
        {
            if (session_ == nullptr)
            {
                return true;
            }
            if (session_->header->lifecycle_state.load(std::memory_order_acquire)
                != layout::kLifecycleActive)
            {
                return true;
            }
            if (!session_->region.isRangeLocked(layout::kPublisherLockOffset, 1U))
            {
                return true;
            }
            return session_->region.isBackingReplaced();
        }

        template<typename MsgT>
        inline ReconnectStatus Subscriber<MsgT>::tryReconnectImpl()
        {
            if (session_ != nullptr && !isPublisherReplacedImpl())
            {
                return ReconnectStatus::UpToDate;
            }

            const osal::SharedObjectIdentity old_id =
                session_ != nullptr ? session_->region.identity() : osal::SharedObjectIdentity {};
            const bool old_unlinked =
                session_ == nullptr ? true : session_->region.isBackingUnlinked();
            detachSession();

            auto candidate = osal::SHM<osal::SHMType::Normal>::tryOpenExisting(
                encoded_shm_name_,
                layout::kHeaderSize
            );
            if (!candidate)
            {
                return ReconnectStatus::Unavailable;
            }
            if (!old_unlinked && old_id.valid() && candidate->identity() == old_id)
            {
                return ReconnectStatus::Unavailable;
            }

            auto* header = std::launder(reinterpret_cast<layout::TopicHeader*>(candidate->data()));
            if (header->magic.load(std::memory_order_acquire) != layout::kMagic
                || header->lifecycle_state.load(std::memory_order_acquire)
                    != layout::kLifecycleActive
                || !candidate->isRangeLocked(layout::kPublisherLockOffset, 1U))
            {
                return ReconnectStatus::Unavailable;
            }

            if (headerError(header, candidate->size()))
            {
                ++contract_errors_;
                return ReconnectStatus::ContractMismatch;
            }

            if (!attachSession(std::move(*candidate), header, policy_ == ReceivePolicy::Sequential))
            {
                return ReconnectStatus::Unavailable;
            }
            ++reconnect_count_;
            pending_reconnected_ = true;
            return ReconnectStatus::Reconnected;
        }

        template<typename MsgT>
        inline bool Subscriber<MsgT>::isConnectedImpl() const noexcept
        {
            return session_ != nullptr;
        }

        template<typename MsgT>
        inline std::uint64_t Subscriber<MsgT>::reconnectCountImpl() const noexcept
        {
            return reconnect_count_;
        }

        template<typename MsgT>
        inline std::uint64_t Subscriber<MsgT>::contractErrorCountImpl() const noexcept
        {
            return contract_errors_;
        }

        template<typename MsgT>
        inline bool Subscriber<MsgT>::subscribeImpl(MsgT& out, ReceiveInfo* info) noexcept(
            subscribeIsNoexcept()
        )
            requires(!kRawVariable)
        {
            if (session_ == nullptr)
            {
                return false;
            }
            std::uint64_t missed = 0;
            if constexpr (kPoolMode)
            {
                auto handle = acquireFrame(missed);
                if (!handle)
                {
                    return false;
                }
                if constexpr (kSerializedMode)
                {
                    if (!Serializer<MsgT>::deserialize({ handle->data(), handle->size() }, out))
                    {
                        ++deserialize_errors_;
                        return false;
                    }
                }
                else
                {
                    std::memcpy(&out, handle->data(), sizeof(MsgT));
                }
            }
            else
            {
                using RawBuf = std::array<std::byte, sizeof(MsgT)>;
                Session* const sess = session_;
                auto read_slot = [sess](std::size_t idx) noexcept {
                    RawBuf tmp;
                    utils::details::seqlockAtomicLoadBytes(
                        tmp.data(),
                        sess->data + idx * sess->stride,
                        sizeof(MsgT)
                    );
                    return tmp;
                };
                const auto raw = utils::details::seqlockRead<RawBuf>(
                    policy_ == ReceivePolicy::Latest,
                    sess->seq_array,
                    sess->mask,
                    &sess->header->head,
                    &tail_,
                    read_slot,
                    [](RawBuf&&) noexcept {},
                    &missed
                );
                if (!raw)
                {
                    return false;
                }
                missed_count_ += missed;
                std::memcpy(&out, raw->data(), sizeof(MsgT));
            }
            recordDelivery(info, missed);
            return true;
        }

        template<typename MsgT>
        inline std::optional<typename Subscriber<MsgT>::ReadHandle> Subscriber<MsgT>::tryBorrowImpl(
            ReceiveInfo* info
        ) noexcept
            requires(kPoolMode)
        {
            if (session_ == nullptr)
            {
                return std::nullopt;
            }
            std::uint64_t missed = 0;
            auto handle = acquireFrame(missed);
            if (handle)
            {
                recordDelivery(info, missed);
            }
            return handle;
        }

        template<typename MsgT>
        inline std::optional<typename Subscriber<MsgT>::ReadHandle> Subscriber<MsgT>::acquireFrame(
            std::uint64_t& missed
        ) noexcept
            requires(kPoolMode)
        {
            auto handle = policy_ == ReceivePolicy::Sequential
                ? session_->pkt->tryAcquireSequential(last_pos_, &missed)
                : session_->pkt->tryAcquireLatest(last_pos_, &missed);
            if (!handle)
            {
                return std::nullopt;
            }
            missed_count_ += missed;
            if constexpr (!kSerializedMode)
            {
                if (handle->size() < sizeof(RawHeader))
                {
                    return std::nullopt;
                }
            }
            return handle;
        }

        template<typename MsgT>
        inline void
        Subscriber<MsgT>::recordDelivery(ReceiveInfo* info, std::uint64_t missed) noexcept
        {
            if (info != nullptr)
            {
                const auto position = kPoolMode ? last_pos_ : tail_.load(std::memory_order_relaxed);
                *info = ReceiveInfo { position - 1U, missed, pending_reconnected_ };
            }
            pending_reconnected_ = false;
        }

    } // namespace ipc
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__IPC__SUBSCRIBER_IMPL_HPP
