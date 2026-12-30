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

#ifndef IMPL__COMM__WEB__ZENOH_SUBSCRIBER_IMPL_HPP
#define IMPL__COMM__WEB__ZENOH_SUBSCRIBER_IMPL_HPP

// C++ standard library
#include <cstring>
#include <stdexcept>
#include <string>
#include <utility>

// miniAWARCH library
#include "miniawarch/comm/web/zenoh_subscriber.hpp"

namespace mar {
namespace comm {
    namespace web {
        namespace details {
            namespace subscriber_detail {
                struct sample_guard_t {
                    z_owned_sample_t sample {};

                    sample_guard_t() noexcept
                    {
                        z_internal_sample_null(&sample);
                    }

                    ~sample_guard_t() noexcept
                    {
                        if (z_internal_sample_check(&sample))
                            z_sample_drop(z_sample_move(&sample));
                    }

                    sample_guard_t(const sample_guard_t&) = delete;
                    sample_guard_t& operator=(const sample_guard_t&) = delete;
                };

                inline std::string_view
                loanKeyexprView(const z_loaned_sample_t* sample, z_view_string_t& ke_view) noexcept
                {
                    // GCOVR_EXCL_START
                    if (z_keyexpr_as_view_string(z_sample_keyexpr(sample), &ke_view) != _Z_RES_OK)
                        return {};
                    // GCOVR_EXCL_STOP
                    const z_loaned_string_t* ks = z_view_string_loan(&ke_view);
                    return std::string_view(z_string_data(ks), z_string_len(ks));
                }

                inline std::string_view loanEncodingView(
                    const z_loaned_sample_t* sample,
                    zstring_guard_t& enc_guard
                ) noexcept
                {
                    // GCOVR_EXCL_START
                    if (z_encoding_to_string(z_sample_encoding(sample), &enc_guard.str)
                        != _Z_RES_OK)
                    {
                        return {};
                    }
                    // GCOVR_EXCL_STOP
                    return enc_guard.view();
                }
            } // namespace subscriber_detail
        } // namespace details

        template<typename MsgT>
        inline ZenohSubscriber<MsgT>::ZenohSubscriber(
            ZenohSession& session,
            std::string_view topic
        ):
            ZenohSubscriber(session, topic, Option {})
        {}

        template<typename MsgT>
        inline z_view_keyexpr_t ZenohSubscriber<MsgT>::initAndValidateEndpoint()
        {
            z_internal_subscriber_null(&sub_);
            z_internal_ring_handler_sample_null(&ring_handler_);
            z_internal_fifo_handler_sample_null(&fifo_handler_);

            if (!session_state_ || !session_state_->isOpen())
                throw std::invalid_argument("ZenohSubscriber requires an open ZenohSession");

            details::validateZenohKeyexpr(this->topic_, true);
            return details::makeViewKeyexpr(this->topic_, "ZenohSubscriber");
        }

        template<typename MsgT>
        inline void ZenohSubscriber<MsgT>::dropHandlers() noexcept
        {
            if (z_internal_ring_handler_sample_check(&ring_handler_))
                z_ring_handler_sample_drop(z_ring_handler_sample_move(&ring_handler_));
            if (z_internal_fifo_handler_sample_check(&fifo_handler_))
                z_fifo_handler_sample_drop(z_fifo_handler_sample_move(&fifo_handler_));
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::recordDeserializeError() noexcept
        {
            deserialize_errors_.fetch_add(1U, std::memory_order_relaxed);
            return false;
        }

        template<typename MsgT>
        inline ZenohSubscriber<MsgT>::ZenohSubscriber(
            ZenohSession& session,
            std::string_view topic,
            const Option& option
        ):
            Base(topic),
            session_state_(details::zenoh_session_access_t::getState(session)),
            policy_(option.policy),
            queue_depth_(option.queue_depth),
            deferred_node_(std::make_unique<details::deferred_sub_node_t>())
        {
            const z_view_keyexpr_t ke = initAndValidateEndpoint();

            if (option.policy != ReceivePolicy::Latest
                && option.policy != ReceivePolicy::Sequential)
                throw std::invalid_argument("ZenohSubscriber policy must be Latest or Sequential");

            if (option.queue_depth == 0U)
                throw std::invalid_argument("ZenohSubscriber queue_depth must be >= 1");

            z_owned_closure_sample_t closure {};
            z_internal_closure_sample_null(&closure);

            if (policy_ == ReceivePolicy::Latest)
            {
                if (z_ring_channel_sample_new(&closure, &ring_handler_, option.queue_depth)
                    != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::runtime_error(
                        "ZenohSubscriber failed to create ring sample channel"
                    );
                    // GCOVR_EXCL_STOP
                }
            }
            else
            {
                if (z_fifo_channel_sample_new(&closure, &fifo_handler_, option.queue_depth)
                    != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::runtime_error(
                        "ZenohSubscriber failed to create fifo sample channel"
                    );
                    // GCOVR_EXCL_STOP
                }
            }

            z_subscriber_options_t sub_opts {};
            z_subscriber_options_default(&sub_opts);

            z_result_t rc = _Z_ERR_GENERIC;
            {
                details::zenoh_session_state_t::op_guard_t op(session_state_.get());
                if (!op.ok())
                {
                    dropHandlers();
                    z_closure_sample_drop(z_closure_sample_move(&closure));
                    throw std::invalid_argument("ZenohSubscriber requires an open ZenohSession");
                }
                rc = z_declare_subscriber(
                    session_state_->loan(),
                    &sub_,
                    z_view_keyexpr_loan(&ke),
                    z_closure_sample_move(&closure),
                    &sub_opts
                );
            }
            if (rc != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                dropHandlers();
                throw std::runtime_error(
                    "ZenohSubscriber failed to declare pull subscriber (err="
                    + std::to_string(static_cast<int>(rc)) + ")"
                );
                // GCOVR_EXCL_STOP
            }
        }

        template<typename MsgT>
        inline ZenohSubscriber<MsgT>::ZenohSubscriber(
            ZenohSession& session,
            std::string_view topic,
            RawCallback callback
        ):
            Base(topic),
            session_state_(details::zenoh_session_access_t::getState(session)),
            policy_(ReceivePolicy::Sequential),
            callback_mode_(true),
            callback_state_(std::make_shared<callback_state_t>()),
            deferred_node_(std::make_unique<details::deferred_sub_node_t>())
        {
            const z_view_keyexpr_t ke = initAndValidateEndpoint();

            if (!callback)
                throw std::invalid_argument("ZenohSubscriber callback must not be empty");

            callback_state_->callback = std::move(callback);
            callback_state_->session_state = session_state_.get();

            auto* closure_ctx = new std::shared_ptr<callback_state_t>(callback_state_);
            z_owned_closure_sample_t closure {};
            z_internal_closure_sample_null(&closure);
            (void)z_closure_sample(
                &closure,
                &ZenohSubscriber<MsgT>::callbackTrampoline,
                &ZenohSubscriber<MsgT>::callbackDropTrampoline,
                closure_ctx
            );

            z_subscriber_options_t sub_opts {};
            z_subscriber_options_default(&sub_opts);

            z_result_t rc = _Z_ERR_GENERIC;
            {
                details::zenoh_session_state_t::op_guard_t op(session_state_.get());
                if (!op.ok())
                {
                    z_closure_sample_drop(z_closure_sample_move(&closure));
                    throw std::invalid_argument("ZenohSubscriber requires an open ZenohSession");
                }
                rc = z_declare_subscriber(
                    session_state_->loan(),
                    &sub_,
                    z_view_keyexpr_loan(&ke),
                    z_closure_sample_move(&closure),
                    &sub_opts
                );
            }
            if (rc != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                throw std::runtime_error(
                    "ZenohSubscriber failed to declare callback subscriber (err="
                    + std::to_string(static_cast<int>(rc)) + ")"
                );
                // GCOVR_EXCL_STOP
            }
        }

        template<typename MsgT>
        inline ZenohSubscriber<MsgT>::~ZenohSubscriber() noexcept
        {
            const bool on_cb = session_state_ && session_state_->isOnCallbackThread();
            if (callback_state_)
            {
                callback_state_->active.store(false, std::memory_order_release);
            }

            if (z_internal_subscriber_check(&sub_))
            {
                if (on_cb)
                {
                    z_subscriber_take(&deferred_node_->sub, z_subscriber_move(&sub_));
                    if (z_internal_ring_handler_sample_check(&ring_handler_))
                    {
                        z_ring_handler_sample_take(
                            &deferred_node_->ring_handler,
                            z_ring_handler_sample_move(&ring_handler_)
                        );
                    }
                    if (z_internal_fifo_handler_sample_check(&fifo_handler_))
                    {
                        z_fifo_handler_sample_take(
                            &deferred_node_->fifo_handler,
                            z_fifo_handler_sample_move(&fifo_handler_)
                        );
                    }
                    session_state_->deferUndeclareSubscriber(std::move(deferred_node_));
                }
                else
                {
                    details::zenoh_session_state_t::op_guard_t op(session_state_.get());
                    if (op.ok())
                    {
                        (void)z_undeclare_subscriber(z_subscriber_move(&sub_));
                        session_state_->drainDeferredOnOpenSession();
                    }
                    else
                    {
                        session_state_->close();
                        (void)z_undeclare_subscriber(z_subscriber_move(&sub_));
                    }
                }
            }
            dropHandlers();
            if (callback_state_ && !on_cb)
            {
                std::lock_guard<std::mutex> lk(callback_state_->mtx);
                callback_state_->callback = nullptr;
            }
            callback_state_.reset();
            session_state_.reset();
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::subscribe(MsgT& out, ZenohSampleMeta& meta)
            requires(!kRawVariable)
        {
            return subscribeWithMeta(out, &meta);
        }

        template<typename MsgT>
        inline bool
        ZenohSubscriber<MsgT>::subscribeBytes(std::vector<std::byte>& out, ZenohSampleMeta* meta)
        {
            details::subscriber_detail::sample_guard_t guard;
            if (!tryPopSample(guard.sample))
                return false;

            const z_loaned_sample_t* loaned = z_sample_loan(&guard.sample);
            const z_loaned_bytes_t* payload = z_sample_payload(loaned);
            const std::size_t len = z_bytes_len(payload);

            if constexpr (kPayloadType == ZenohPayloadType::RawPOD)
            {
                if (len != sizeof(MsgT))
                    return recordDeserializeError();
            }
            else if constexpr (kRawVariable)
            {
                if (len < sizeof(RawHeader))
                    return recordDeserializeError();
            }

            if (!readIntoBuffer(payload, out)) // GCOVR_EXCL_BR_LINE
                return recordDeserializeError(); // GCOVR_EXCL_LINE
            if (meta != nullptr)
                extractSampleMeta(loaned, *meta);
            return true;
        }

        template<typename MsgT>
        inline const z_loaned_subscriber_t* ZenohSubscriber<MsgT>::loan() const noexcept
        {
            return z_subscriber_loan(&sub_);
        }

        template<typename MsgT>
        inline std::uint64_t ZenohSubscriber<MsgT>::getDeserializeErrorCount() const noexcept
        {
            return deserialize_errors_.load(std::memory_order_relaxed);
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::isCallbackMode() const noexcept
        {
            return callback_mode_;
        }

        template<typename MsgT>
        inline constexpr ZenohPayloadType ZenohSubscriber<MsgT>::getPayloadType() noexcept
        {
            return kPayloadType;
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::subscribeImpl(MsgT& out)
            requires(!kRawVariable)
        {
            return subscribeWithMeta(out, nullptr);
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::subscribeWithMeta(MsgT& out, ZenohSampleMeta* meta)
            requires(!kRawVariable)
        {
            details::subscriber_detail::sample_guard_t guard;
            if (!tryPopSample(guard.sample))
                return false;

            const z_loaned_sample_t* loaned = z_sample_loan(&guard.sample);
            if (!decodeSample(loaned, out))
                return false;
            if (meta != nullptr)
                extractSampleMeta(loaned, *meta);
            return true;
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::decodeSample(const z_loaned_sample_t* loaned, MsgT& out)
            requires(!kRawVariable)
        {
            const z_loaned_bytes_t* payload = z_sample_payload(loaned);
            const std::size_t len = z_bytes_len(payload);

            if constexpr (kPayloadType == ZenohPayloadType::RawPOD)
            {
                if (len != sizeof(MsgT))
                    return recordDeserializeError();
                alignas(MsgT) std::byte raw[sizeof(MsgT)] {};
                // GCOVR_EXCL_START
                if (!readBytesInto(payload, reinterpret_cast<std::uint8_t*>(raw), sizeof(MsgT)))
                    return recordDeserializeError();
                // GCOVR_EXCL_STOP
                std::memcpy(&out, raw, sizeof(MsgT));
                return true;
            }
            else if constexpr (kSerializedMode)
            {
                if (!readIntoBuffer(payload, rx_buf_)) // GCOVR_EXCL_BR_LINE
                    return recordDeserializeError(); // GCOVR_EXCL_LINE
                if (!Serializer<MsgT>::deserialize(
                        std::span<const std::byte>(rx_buf_.data(), rx_buf_.size()),
                        out
                    ))
                {
                    return recordDeserializeError();
                }
                return true;
            }
            else
            {
                out.resize(len);
                // GCOVR_EXCL_START
                if (!readBytesInto(payload, reinterpret_cast<std::uint8_t*>(out.data()), len))
                    return recordDeserializeError();
                // GCOVR_EXCL_STOP
                return true;
            }
        }

        template<typename MsgT>
        inline ReceivePolicy ZenohSubscriber<MsgT>::receivePolicyImpl() const noexcept
        {
            return policy_;
        }

        template<typename MsgT>
        inline std::size_t ZenohSubscriber<MsgT>::historyCapacityImpl() const noexcept
        {
            return queue_depth_;
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::isSessionOkImpl() const noexcept
        {
            return session_state_->isOpen();
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::tryPopSample(z_owned_sample_t& out) noexcept
        {
            if (callback_mode_)
                return false;

            if (policy_ == ReceivePolicy::Latest)
            {
                const z_loaned_ring_handler_sample_t* handler =
                    z_ring_handler_sample_loan(&ring_handler_);
                z_owned_sample_t latest {};
                z_internal_sample_null(&latest);
                bool got_any = false;

                while (true)
                {
                    z_owned_sample_t next {};
                    z_internal_sample_null(&next);
                    if (z_ring_handler_sample_try_recv(handler, &next) != _Z_RES_OK)
                        break;
                    if (got_any)
                        z_sample_drop(z_sample_move(&latest));
                    latest = next;
                    got_any = true;
                }
                if (!got_any)
                    return false;
                out = latest;
                return true;
            }

            return z_fifo_handler_sample_try_recv(z_fifo_handler_sample_loan(&fifo_handler_), &out)
                == _Z_RES_OK;
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::readBytesInto(
            const z_loaned_bytes_t* bytes,
            std::uint8_t* dst,
            std::size_t len
        ) noexcept
        {
            if (len == 0U)
                return true;
            z_bytes_reader_t reader = z_bytes_get_reader(bytes);
            std::size_t total = 0U;
            while (total < len)
            {
                const std::size_t n = z_bytes_reader_read(&reader, dst + total, len - total);
                if (n == 0U) // GCOVR_EXCL_BR_LINE
                    return false; // GCOVR_EXCL_LINE
                total += n;
            }
            return true;
        }

        template<typename MsgT>
        inline bool ZenohSubscriber<MsgT>::readIntoBuffer(
            const z_loaned_bytes_t* bytes,
            std::vector<std::byte>& dst
        )
        {
            const std::size_t len = z_bytes_len(bytes);
            dst.resize(len);
            return readBytesInto(bytes, reinterpret_cast<std::uint8_t*>(dst.data()), len);
        }

        template<typename MsgT>
        inline void ZenohSubscriber<MsgT>::extractSampleMeta(
            const z_loaned_sample_t* sample,
            ZenohSampleMeta& meta
        )
        {
            meta.keyexpr.clear();
            meta.encoding.clear();
            meta.attachment.clear();

            z_view_string_t ke_view {};
            meta.keyexpr.assign(details::subscriber_detail::loanKeyexprView(sample, ke_view));

            details::zstring_guard_t enc_guard;
            meta.encoding.assign(details::subscriber_detail::loanEncodingView(sample, enc_guard));

            const z_loaned_bytes_t* att = z_sample_attachment(sample);
            if (att != nullptr && !readIntoBuffer(att, meta.attachment)) // GCOVR_EXCL_BR_LINE
                meta.attachment.clear(); // GCOVR_EXCL_LINE
        }

        template<typename MsgT>
        inline void
        ZenohSubscriber<MsgT>::callbackTrampoline(z_loaned_sample_t* sample, void* context) noexcept
        {
            if (sample == nullptr || context == nullptr) // GCOVR_EXCL_BR_LINE
                return; // GCOVR_EXCL_LINE

            std::shared_ptr<callback_state_t> state =
                *static_cast<std::shared_ptr<callback_state_t>*>(context);
            if (!state || !state->active.load(std::memory_order_acquire)) // GCOVR_EXCL_BR_LINE
                return; // GCOVR_EXCL_LINE

            details::zenoh_session_state_t::callback_scope_t cb_scope(state->session_state);
            try
            {
                std::lock_guard<std::mutex> lk(state->mtx);
                if (!state->active.load(std::memory_order_acquire) || !state->callback)
                    return;

                z_view_string_t ke_view {};
                const std::string_view keyexpr_sv =
                    details::subscriber_detail::loanKeyexprView(sample, ke_view);

                details::zstring_guard_t enc_guard;
                const std::string_view encoding_sv =
                    details::subscriber_detail::loanEncodingView(sample, enc_guard);

                if (!readIntoBuffer(z_sample_payload(sample), state->rx_buf)) // GCOVR_EXCL_BR_LINE
                    return; // GCOVR_EXCL_LINE

                state->callback(
                    keyexpr_sv,
                    std::span<const std::byte>(state->rx_buf.data(), state->rx_buf.size()),
                    encoding_sv
                );
            } catch (...) // GCOVR_EXCL_LINE
            { // GCOVR_EXCL_LINE
            } // GCOVR_EXCL_LINE
        }

        template<typename MsgT>
        inline void ZenohSubscriber<MsgT>::callbackDropTrampoline(void* context) noexcept
        {
            delete static_cast<std::shared_ptr<callback_state_t>*>(context);
        }

    } // namespace web
} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__WEB__ZENOH_SUBSCRIBER_IMPL_HPP
