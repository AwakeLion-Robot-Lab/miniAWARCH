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

#ifndef IMPL__COMM__WEB__ZENOH_PUBLISHER_IMPL_HPP
#define IMPL__COMM__WEB__ZENOH_PUBLISHER_IMPL_HPP

// C++ standard library
#include <new>
#include <stdexcept>
#include <string>

// miniAWARCH library
#include "miniawarch/comm/web/zenoh_publisher.hpp"

namespace mar {
namespace comm {
    namespace web {
        template<typename MsgT>
        inline void ZenohPublisher<MsgT>::aligned_workspace_deleter_t::operator()(
            std::byte* ptr
        ) const noexcept
        {
            if (ptr != nullptr)
                ::operator delete(ptr, std::align_val_t { layout::kCacheLineSize });
        }

        template<typename MsgT>
        inline ZenohPublisher<MsgT>::ZenohPublisher(ZenohSession& session, std::string_view topic)
            requires(!kSerializedMode)
            : ZenohPublisher(session, topic, Option {})
        {}

        template<typename MsgT>
        inline ZenohPublisher<MsgT>::ZenohPublisher(
            ZenohSession& session,
            std::string_view topic,
            std::size_t capacity
        )
            requires(kSerializedMode)
            : ZenohPublisher(session, topic, Option { .capacity = capacity })
        {}

        template<typename MsgT>
        inline ZenohPublisher<MsgT>::ZenohPublisher(
            ZenohSession& session,
            std::string_view topic,
            const Option& option
        ):
            Base(topic),
            session_state_(details::zenoh_session_access_t::getState(session)),
            deferred_node_(std::make_unique<details::deferred_pub_node_t>())
        {
            z_internal_publisher_null(&pub_);

            if (!session_state_ || !session_state_->isOpen())
                throw std::invalid_argument("ZenohPublisher requires an open ZenohSession");

            details::validateZenohKeyexpr(topic, false);

            if constexpr (kSerializedMode)
            {
                if (option.capacity < Serializer<MsgT>::kSlotAlignment
                    || option.capacity > kMaxPayloadSize
                    || option.capacity >= Serializer<MsgT>::kMaxBufferSize
                    || (option.capacity % Serializer<MsgT>::kSlotAlignment) != 0U)
                {
                    throw std::invalid_argument(
                        "ZenohPublisher FlatBuffers capacity must be in "
                        "[kSlotAlignment, Z_FRAG_MAX_SIZE] and aligned to kSlotAlignment"
                    );
                }
                workspace_.reset(
                    static_cast<std::byte*>(
                        ::operator new(option.capacity, std::align_val_t { layout::kCacheLineSize })
                    )
                );
                workspace_capacity_ = option.capacity;
            }
            else if (option.capacity > kMaxPayloadSize)
            {
                throw std::invalid_argument("ZenohPublisher capacity exceeds Z_FRAG_MAX_SIZE");
            }

            if constexpr (kPayloadType == ZenohPayloadType::RawPOD)
            {
                static_assert(
                    sizeof(MsgT) <= kMaxPayloadSize,
                    "ZenohPublisher RawPOD payload exceeds Z_FRAG_MAX_SIZE"
                );
            }

            encoding_ = resolveEncoding(option.encoding);

            const z_view_keyexpr_t ke = details::makeViewKeyexpr(this->topic_, "ZenohPublisher");

            struct encoding_guard_t {
                z_owned_encoding_t enc {};

                encoding_guard_t() noexcept
                {
                    z_internal_encoding_null(&enc);
                }

                ~encoding_guard_t() noexcept
                {
                    if (z_internal_encoding_check(&enc))
                        z_encoding_drop(z_encoding_move(&enc));
                }

                encoding_guard_t(const encoding_guard_t&) = delete;
                encoding_guard_t& operator=(const encoding_guard_t&) = delete;
            } enc_guard;

            if (z_encoding_from_substr(&enc_guard.enc, encoding_.data(), encoding_.size())
                != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::runtime_error("ZenohPublisher failed to construct z_owned_encoding_t");
                // GCOVR_EXCL_STOP
            }

            {
                details::zstring_guard_t canonical_guard;
                if (z_encoding_to_string(z_encoding_loan(&enc_guard.enc), &canonical_guard.str)
                    == _Z_RES_OK) // GCOVR_EXCL_BR_LINE
                {
                    encoding_.assign(canonical_guard.view());
                }
            }

            z_publisher_options_t pub_opts {};
            z_publisher_options_default(&pub_opts);
            pub_opts.congestion_control = option.congestion_control;
            pub_opts.priority = option.priority;
            pub_opts.is_express = option.is_express;

            details::zenoh_session_state_t::op_guard_t op(session_state_.get());
            if (!op.ok())
            {
                throw std::invalid_argument("ZenohPublisher requires an open ZenohSession");
            }
            /* z_declare_publisher() steals pub_opts.encoding ownership even on error */
            pub_opts.encoding = z_encoding_move(&enc_guard.enc);
            const z_result_t rc = z_declare_publisher(
                session_state_->loan(),
                &pub_,
                z_view_keyexpr_loan(&ke),
                &pub_opts
            );
            if (rc != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::runtime_error(
                    "ZenohPublisher failed to declare publisher (err="
                    + std::to_string(static_cast<int>(rc)) + ")"
                );
                // GCOVR_EXCL_STOP
            }
        }

        template<typename MsgT>
        inline ZenohPublisher<MsgT>::~ZenohPublisher() noexcept
        {
            if (z_internal_publisher_check(&pub_))
            {
                const bool on_cb = session_state_ && session_state_->isOnCallbackThread();
                if (on_cb)
                {
                    z_publisher_take(&deferred_node_->pub, z_publisher_move(&pub_));
                    session_state_->deferUndeclarePublisher(std::move(deferred_node_));
                }
                else
                {
                    details::zenoh_session_state_t::op_guard_t op(session_state_.get());
                    if (op.ok())
                    {
                        (void)z_undeclare_publisher(z_publisher_move(&pub_));
                        session_state_->drainDeferredOnOpenSession();
                    }
                    else
                    {
                        session_state_->close();
                        (void)z_undeclare_publisher(z_publisher_move(&pub_));
                    }
                }
            }
            session_state_.reset();
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::publish(
            const MsgT& msg,
            std::span<const std::byte> attachment
        ) noexcept(!kSerializedMode)
            requires(!kRawVariable && kPayloadType != ZenohPayloadType::UTF8String)
        {
            if constexpr (kSerializedMode)
            {
                std::lock_guard<std::mutex> ws_lk(workspace_mtx_);
                const auto serialized = Serializer<MsgT>::serialize(
                    msg,
                    std::span<std::byte>(workspace_.get(), workspace_capacity_)
                );
                if (!serialized.has_value())
                {
                    serialize_errors_.fetch_add(1U, std::memory_order_relaxed);
                    return recordDrop();
                }
                return putRawBytes(
                    std::span<const std::byte>(
                        workspace_.get() + serialized->offset,
                        serialized->serialized_size
                    ),
                    attachment
                );
            }
            else if constexpr (kPayloadType == ZenohPayloadType::RawPOD)
            {
                return putRawBytes(
                    std::span<const std::byte>(
                        reinterpret_cast<const std::byte*>(&msg),
                        sizeof(MsgT)
                    ),
                    attachment
                );
            }
            else
            {
                return putRawBytes(std::span<const std::byte>(msg.data(), msg.size()), attachment);
            }
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::publish(
            std::string_view text,
            std::span<const std::byte> attachment
        ) noexcept
            requires(kPayloadType == ZenohPayloadType::UTF8String)
        {
            return putRawBytes(
                std::span<const std::byte>(
                    reinterpret_cast<const std::byte*>(text.data()),
                    text.size()
                ),
                attachment
            );
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::publish(
            const ReadHandle& handle,
            std::span<const std::byte> attachment
        ) noexcept
        {
            if (!handle)
                return recordDrop();
            return publishPreEncodedSpan(
                std::span<const std::byte>(handle.getData(), handle.getSize()),
                attachment
            );
        }

        template<typename MsgT>
        template<typename SpanT>
            requires(details::ByteSpanCpt<SpanT>)
        inline bool
        ZenohPublisher<MsgT>::publish(SpanT bytes, std::span<const std::byte> attachment) noexcept
        {
            return publishPreEncodedSpan(
                std::span<const std::byte>(bytes.data(), bytes.size()),
                attachment
            );
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::hasMatchingSubscribers() const noexcept
        {
            details::zenoh_session_state_t::op_guard_t op(session_state_.get());
            if (!op.ok())
                return false;
#if Z_FEATURE_MATCHING == 1
            z_matching_status_t status {};
            // GCOVR_EXCL_START
            if (z_publisher_get_matching_status(z_publisher_loan(&pub_), &status) != _Z_RES_OK)
                return false;
            // GCOVR_EXCL_STOP
            return status.matching;
#else
            return false;
#endif
        }

        template<typename MsgT>
        inline const z_loaned_publisher_t* ZenohPublisher<MsgT>::loan() const noexcept
        {
            return z_publisher_loan(&pub_);
        }

        template<typename MsgT>
        inline std::string_view ZenohPublisher<MsgT>::getEncoding() const noexcept
        {
            return encoding_;
        }

        template<typename MsgT>
        inline std::size_t ZenohPublisher<MsgT>::getCapacity() const noexcept
        {
            if constexpr (kSerializedMode)
                return workspace_capacity_;
            else if constexpr (kPayloadType == ZenohPayloadType::RawPOD)
                return sizeof(MsgT);
            else
                return 0U;
        }

        template<typename MsgT>
        inline std::uint64_t ZenohPublisher<MsgT>::getSerializeErrorCount() const noexcept
        {
            return serialize_errors_.load(std::memory_order_relaxed);
        }

        template<typename MsgT>
        inline constexpr ZenohPayloadType ZenohPublisher<MsgT>::getPayloadType() noexcept
        {
            return kPayloadType;
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::publishImpl(const MsgT& msg) noexcept(!kSerializedMode)
            requires(!kRawVariable)
        {
            if constexpr (kPayloadType == ZenohPayloadType::UTF8String)
            {
                return publish(std::string_view(msg), std::span<const std::byte> {});
            }
            else
            {
                return publish(msg, std::span<const std::byte> {});
            }
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::publishHandleImpl(const ReadHandle& handle) noexcept
        {
            return publish(handle, std::span<const std::byte> {});
        }

        template<typename MsgT>
        template<typename SpanT>
            requires(details::ByteSpanCpt<SpanT>)
        inline bool ZenohPublisher<MsgT>::publishHandleImpl(SpanT bytes) noexcept
        {
            return publish(bytes, std::span<const std::byte> {});
        }

        template<typename MsgT>
        template<typename TextT>
        inline bool ZenohPublisher<MsgT>::publishHandleImpl(TextT&& text) noexcept
            requires(
                kPayloadType == ZenohPayloadType::UTF8String
                && !std::same_as<std::remove_cvref_t<TextT>, std::string>
                && std::convertible_to<TextT, std::string_view>
            )
        {
            return publish(std::string_view(text), std::span<const std::byte> {});
        }

        template<typename MsgT>
        inline std::uint64_t ZenohPublisher<MsgT>::droppedCountImpl() const noexcept
        {
            return dropped_count_.load(std::memory_order_relaxed);
        }

        template<typename MsgT>
        inline std::string ZenohPublisher<MsgT>::resolveEncoding(std::string_view custom_encoding)
        {
            if (!custom_encoding.empty())
                return std::string(custom_encoding);

            if constexpr (kSerializedMode)
            {
                std::string enc("application/octet-stream;flatbuffers;");
                enc.append(Serializer<MsgT>::getSchema());
                return enc;
            }
            else if constexpr (kPayloadType == ZenohPayloadType::UTF8String)
            {
                return "text/plain";
            }
            else
            {
                return "application/octet-stream";
            }
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::publishPreEncodedSpan(
            std::span<const std::byte> bytes,
            std::span<const std::byte> attachment
        ) noexcept
        {
            if constexpr (kPayloadType == ZenohPayloadType::RawPOD)
            {
                if (bytes.size() != sizeof(MsgT))
                    return recordDrop();
            }
            else if constexpr (kPayloadType == ZenohPayloadType::RawVariable)
            {
                if (bytes.size() < sizeof(RawHeader))
                    return recordDrop();
            }
            else if constexpr (kSerializedMode)
            {
                if (bytes.empty())
                    return recordDrop();
            }
            return putRawBytes(bytes, attachment);
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::recordDrop() noexcept
        {
            dropped_count_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }

        template<typename MsgT>
        inline bool ZenohPublisher<MsgT>::putRawBytes(
            std::span<const std::byte> bytes,
            std::span<const std::byte> attachment
        ) noexcept
        {
            if (bytes.size() > kMaxPayloadSize || attachment.size() > kMaxPayloadSize
                || (!bytes.empty() && bytes.data() == nullptr)
                || (!attachment.empty() && attachment.data() == nullptr))
            {
                return recordDrop();
            }

            details::zenoh_session_state_t::op_guard_t op(session_state_.get());
            if (!op.ok())
            {
                return recordDrop();
            }

            z_owned_bytes_t payload {};
            if (bytes.empty())
            {
                z_bytes_empty(&payload);
            }
            else if (
                z_bytes_from_static_buf(
                    &payload,
                    reinterpret_cast<const std::uint8_t*>(bytes.data()),
                    bytes.size()
                )
                != _Z_RES_OK
            ) // GCOVR_EXCL_BR_LINE
            {
                return recordDrop(); // GCOVR_EXCL_LINE
            }

            z_publisher_put_options_t put_opts {};
            z_publisher_put_options_default(&put_opts);

            z_owned_bytes_t att_bytes {};
            if (!attachment.empty())
            {
                if (z_bytes_from_static_buf(
                        &att_bytes,
                        reinterpret_cast<const std::uint8_t*>(attachment.data()),
                        attachment.size()
                    )
                    != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
                { // GCOVR_EXCL_START
                    z_bytes_drop(z_bytes_move(&payload));
                    return recordDrop();
                } // GCOVR_EXCL_STOP
                put_opts.attachment = z_bytes_move(&att_bytes);
            }

            /* z_publisher_put() serializes synchronously and drops payload and attachment */
            const z_result_t rc =
                z_publisher_put(z_publisher_loan(&pub_), z_bytes_move(&payload), &put_opts);
            return rc == _Z_RES_OK ? true : recordDrop();
        }

    } // namespace web
} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__WEB__ZENOH_PUBLISHER_IMPL_HPP
