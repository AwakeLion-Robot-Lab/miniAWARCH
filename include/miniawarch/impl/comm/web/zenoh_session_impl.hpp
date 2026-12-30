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

#ifndef IMPL__COMM__WEB__ZENOH_SESSION_IMPL_HPP
#define IMPL__COMM__WEB__ZENOH_SESSION_IMPL_HPP

// C++ standard library
#include <optional>
#include <stdexcept>
#include <string>
#include <system_error>
#include <thread>
#include <utility>

// POSIX headers
#include <pthread.h>

// miniAWARCH library
#include "miniawarch/comm/web/zenoh_session.hpp"
#include "miniawarch/osal/thread.hpp"

namespace mar {
namespace comm {
    namespace web {
        namespace details {
            namespace session_detail {
                struct config_guard_t {
                    z_owned_config_t config {};
                    bool active { false };

                    config_guard_t() noexcept
                    {
                        z_internal_config_null(&config);
                    }

                    ~config_guard_t() noexcept
                    {
                        if (active && z_internal_config_check(&config)) // GCOVR_EXCL_BR_LINE
                            z_config_drop(z_config_move(&config)); // GCOVR_EXCL_LINE
                    }

                    config_guard_t(const config_guard_t&) = delete;
                    config_guard_t& operator=(const config_guard_t&) = delete;
                };
            } // namespace session_detail

            inline void validateZenohKeyexpr(std::string_view topic, bool allow_wildcards)
            {
                if (topic.empty())
                    throw std::invalid_argument("comm::web: topic keyexpr must not be empty");
                if (z_keyexpr_is_canon(topic.data(), topic.size()) != Z_KEYEXPR_CANON_SUCCESS)
                {
                    throw std::invalid_argument(
                        "comm::web: topic must be a canonical Zenoh key expression"
                    );
                }
                if (!allow_wildcards && topic.find('*') != std::string_view::npos)
                {
                    throw std::invalid_argument(
                        "comm::web: publisher topic keyexpr must not contain wildcards"
                    );
                }
            }

            inline z_view_keyexpr_t makeViewKeyexpr(std::string_view topic, const char* owner)
            {
                z_view_keyexpr_t ke {};
                if (z_view_keyexpr_from_substr(&ke, topic.data(), topic.size())
                    != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::invalid_argument(
                        std::string(owner) + " failed to create z_view_keyexpr_t"
                    );
                    // GCOVR_EXCL_STOP
                }
                return ke;
            }

            inline zstring_guard_t::zstring_guard_t() noexcept
            {
                z_internal_string_null(&str);
            }

            inline zstring_guard_t::~zstring_guard_t() noexcept
            {
                if (z_internal_string_check(&str))
                    z_string_drop(z_string_move(&str));
            }

            inline std::string_view zstring_guard_t::view() const noexcept
            {
                if (!z_internal_string_check(&str)) // GCOVR_EXCL_BR_LINE
                    return {}; // GCOVR_EXCL_LINE
                const z_loaned_string_t* loaned = z_string_loan(&str);
                return std::string_view(z_string_data(loaned), z_string_len(loaned));
            }

            inline zenoh_session_state_t::zenoh_session_state_t() noexcept
            {
                z_internal_session_null(&session);
            }

            inline zenoh_session_state_t::~zenoh_session_state_t() noexcept
            {
                if (isOnCallbackThread())
                {
                    (void)op_gate.fetch_or(kCloseBit, std::memory_order_acq_rel);
                    deferred_pub_node_t* pubs = nullptr;
                    deferred_sub_node_t* subs = nullptr;
                    {
                        std::lock_guard<std::mutex> lk(deferred_mtx);
                        pubs = std::exchange(deferred_pub_head, nullptr);
                        subs = std::exchange(deferred_sub_head, nullptr);
                    }
                    z_owned_session_t raw_session {};
                    z_internal_session_null(&raw_session);
                    if (z_internal_session_check(&session))
                    {
                        z_session_take(&raw_session, z_session_move(&session));
                    }
                    if (z_internal_session_check(&raw_session) || pubs != nullptr
                        || subs != nullptr)
                    {
                        std::thread([raw_session, pubs, subs]() mutable noexcept {
                            if (z_internal_session_check(&raw_session))
                            {
                                (void)z_close(z_session_loan_mut(&raw_session), nullptr);
                            }
                            dropDeferredLists(pubs, subs);
                            if (z_internal_session_check(&raw_session))
                            {
                                z_session_drop(z_session_move(&raw_session));
                            }
                        }).detach();
                    }
                    return;
                }

                close();
                deferred_pub_node_t* pubs = nullptr;
                deferred_sub_node_t* subs = nullptr;
                {
                    std::lock_guard<std::mutex> lk(deferred_mtx);
                    pubs = std::exchange(deferred_pub_head, nullptr);
                    subs = std::exchange(deferred_sub_head, nullptr);
                }
                dropDeferredLists(pubs, subs);
                if (z_internal_session_check(&session))
                    z_session_drop(z_session_move(&session));
            }

            inline bool zenoh_session_state_t::isOnCallbackThread() const noexcept
            {
                for (const callback_frame_t* cur = tls_callback_head; cur != nullptr;
                     cur = cur->prev)
                {
                    if (cur->state == this)
                    {
                        return true;
                    }
                }
                return false;
            }

            inline bool zenoh_session_state_t::tryAcquireOp() const noexcept
            {
                std::uint64_t gate = op_gate.load(std::memory_order_acquire);
                for (;;)
                {
                    if ((gate & kCloseBit) != 0ULL)
                    {
                        return false;
                    }
                    if (op_gate.compare_exchange_weak(
                            gate,
                            gate + 1ULL,
                            std::memory_order_acq_rel,
                            std::memory_order_acquire
                        ))
                    {
                        if (!z_internal_session_check(&session)
                            || z_session_is_closed(z_session_loan(&session)))
                        {
                            releaseOp();
                            return false;
                        }
                        return true;
                    }
                }
            }

            inline void zenoh_session_state_t::releaseOp() const noexcept
            {
                const std::uint64_t prev = op_gate.fetch_sub(1ULL, std::memory_order_acq_rel);
                if ((prev & kCloseBit) != 0ULL && (prev & ~kCloseBit) == 1ULL)
                {
                    op_gate.notify_all();
                }
            }

            inline void zenoh_session_state_t::dropDeferredLists(
                deferred_pub_node_t* pubs,
                deferred_sub_node_t* subs
            ) noexcept
            {
                while (pubs != nullptr)
                {
                    deferred_pub_node_t* next = pubs->next;
                    if (z_internal_publisher_check(&pubs->pub))
                    {
                        (void)z_undeclare_publisher(z_publisher_move(&pubs->pub));
                    }
                    delete pubs;
                    pubs = next;
                }
                while (subs != nullptr)
                {
                    deferred_sub_node_t* next = subs->next;
                    if (z_internal_subscriber_check(&subs->sub))
                    {
                        (void)z_undeclare_subscriber(z_subscriber_move(&subs->sub));
                    }
                    if (z_internal_ring_handler_sample_check(&subs->ring_handler))
                    {
                        z_ring_handler_sample_drop(
                            z_ring_handler_sample_move(&subs->ring_handler)
                        );
                    }
                    if (z_internal_fifo_handler_sample_check(&subs->fifo_handler))
                    {
                        z_fifo_handler_sample_drop(
                            z_fifo_handler_sample_move(&subs->fifo_handler)
                        );
                    }
                    delete subs;
                    subs = next;
                }
            }

            template<typename NodeT>
            inline void zenoh_session_state_t::deferUndeclare(
                std::unique_ptr<NodeT> node,
                NodeT*& head
            ) noexcept
            {
                if (!node) // GCOVR_EXCL_BR_LINE
                    return; // GCOVR_EXCL_LINE
                {
                    std::lock_guard<std::mutex> lk(deferred_mtx);
                    if (close_phase.load(std::memory_order_acquire) != kPhaseClosed)
                    {
                        node->next = head;
                        head = node.release();
                        return;
                    }
                }
                if constexpr (std::is_same_v<NodeT, deferred_pub_node_t>)
                {
                    dropDeferredLists(node.release(), nullptr);
                }
                else
                {
                    dropDeferredLists(nullptr, node.release());
                }
            }

            inline void zenoh_session_state_t::deferUndeclarePublisher(
                std::unique_ptr<deferred_pub_node_t> node
            ) noexcept
            {
                deferUndeclare(std::move(node), deferred_pub_head);
            }

            inline void zenoh_session_state_t::deferUndeclareSubscriber(
                std::unique_ptr<deferred_sub_node_t> node
            ) noexcept
            {
                deferUndeclare(std::move(node), deferred_sub_head);
            }

            inline void zenoh_session_state_t::drainDeferredOnOpenSession() noexcept
            {
                deferred_pub_node_t* pubs = nullptr;
                deferred_sub_node_t* subs = nullptr;
                {
                    std::lock_guard<std::mutex> lk(deferred_mtx);
                    pubs = std::exchange(deferred_pub_head, nullptr);
                    subs = std::exchange(deferred_sub_head, nullptr);
                }
                if (pubs != nullptr || subs != nullptr)
                {
                    dropDeferredLists(pubs, subs);
                }
            }

            inline void zenoh_session_state_t::finalizeCloseAndDrainDeferred() noexcept
            {
                for (;;)
                {
                    deferred_pub_node_t* pubs = nullptr;
                    deferred_sub_node_t* subs = nullptr;
                    {
                        std::lock_guard<std::mutex> lk(deferred_mtx);
                        if (deferred_pub_head == nullptr && deferred_sub_head == nullptr)
                        {
                            close_phase.store(kPhaseClosed, std::memory_order_release);
                            break;
                        }
                        pubs = std::exchange(deferred_pub_head, nullptr);
                        subs = std::exchange(deferred_sub_head, nullptr);
                    }
                    dropDeferredLists(pubs, subs);
                }
                close_phase.notify_all();
            }

            inline void zenoh_session_state_t::close() noexcept
            {
                (void)op_gate.fetch_or(kCloseBit, std::memory_order_acq_rel);

                if (isOnCallbackThread())
                {
                    return;
                }

                std::uint8_t phase = close_phase.load(std::memory_order_acquire);
                for (;;)
                {
                    if (phase == kPhaseClosed)
                    {
                        return;
                    }
                    if (phase == kPhaseClosing)
                    {
                        close_phase.wait(kPhaseClosing, std::memory_order_acquire);
                        phase = close_phase.load(std::memory_order_acquire);
                        continue;
                    }
                    if (close_phase.compare_exchange_weak(
                            phase,
                            kPhaseClosing,
                            std::memory_order_acq_rel,
                            std::memory_order_acquire
                        ))
                    {
                        std::uint64_t gate = op_gate.load(std::memory_order_acquire);
                        while ((gate & ~kCloseBit) != 0ULL)
                        {
                            op_gate.wait(gate, std::memory_order_acquire);
                            gate = op_gate.load(std::memory_order_acquire);
                        }
                        if (z_internal_session_check(&session))
                        {
                            (void)z_close(z_session_loan_mut(&session), nullptr);
                        }
                        finalizeCloseAndDrainDeferred();
                        return;
                    }
                }
            }

            inline bool zenoh_session_state_t::isOpen() const noexcept
            {
                op_guard_t op(this);
                return op.ok();
            }

            inline const z_loaned_session_t* zenoh_session_state_t::loan() const noexcept
            {
                return z_internal_session_check(&session) ? z_session_loan(&session) : nullptr;
            }

            inline z_loaned_session_t* zenoh_session_state_t::loanMut() noexcept
            {
                return z_internal_session_check(&session) ? z_session_loan_mut(&session) : nullptr;
            }

            inline std::shared_ptr<zenoh_session_state_t> zenoh_session_access_t::getState(
                const ZenohSession& session
            ) noexcept
            {
                return session.state_;
            }
        } // namespace details

        inline std::size_t ZenohSession::getMinWorkerStackSize() noexcept
        {
            return osal::Thread::getMinStackSize();
        }

        inline ZenohSession::ZenohSession(): ZenohSession(Option {}) {}

        inline ZenohSession::ZenohSession(const Option& option):
            mode_(option.mode),
            worker_stack_size_(option.worker_stack_size),
            state_(std::make_shared<details::zenoh_session_state_t>())
        {
            if (option.mode != ZenohMode::Client && option.mode != ZenohMode::Peer)
                throw std::invalid_argument("ZenohSession mode must be Client or Peer");

            if (option.mode == ZenohMode::Client && !option.listen.empty())
                throw std::invalid_argument(
                    "ZenohSession listen locator is only valid in Peer mode"
                );

            for (const std::string& ep: option.connect)
            {
                if (ep.empty())
                    throw std::invalid_argument("ZenohSession connect locator must not be empty");
            }

            if (option.mode == ZenohMode::Client && option.connect.empty()
                && !option.multicast_scouting)
            {
                throw std::invalid_argument(
                    "ZenohSession Client mode requires a connect locator or multicast_scouting"
                );
            }

            if (worker_stack_size_ != 0U)
            {
                if (worker_stack_size_ < getMinWorkerStackSize())
                {
                    throw std::invalid_argument(
                        "ZenohSession worker_stack_size must be 0 or >= "
                        "ZenohSession::getMinWorkerStackSize()"
                    );
                }
                const std::size_t aligned_stack = osal::details::roundUpToPage(
                    worker_stack_size_,
                    osal::details::pageSizeBytes()
                );
                if (aligned_stack == 0U)
                {
                    throw std::invalid_argument(
                        "ZenohSession worker_stack_size overflowed page alignment"
                    );
                }
                worker_stack_size_ = aligned_stack;
            }

            details::session_detail::config_guard_t cfg_guard;
            if (z_config_default(&cfg_guard.config) != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
            { // GCOVR_EXCL_START
                throw std::runtime_error(
                    "ZenohSession failed to initialize default z_owned_config_t"
                );
            } // GCOVR_EXCL_STOP
            cfg_guard.active = true;

            z_loaned_config_t* cfg = z_config_loan_mut(&cfg_guard.config);
            const auto insertCfg = [&](std::uint8_t key, const char* value, const char* what) {
                if (zp_config_insert(cfg, key, value) != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
                    throw std::runtime_error(what); // GCOVR_EXCL_LINE
            };

            insertCfg(
                Z_CONFIG_MODE_KEY,
                option.mode == ZenohMode::Peer ? Z_CONFIG_MODE_PEER : Z_CONFIG_MODE_CLIENT,
                "ZenohSession failed to configure mode"
            );
            insertCfg(
                Z_CONFIG_MULTICAST_SCOUTING_KEY,
                option.multicast_scouting ? "true" : "false",
                "ZenohSession failed to configure multicast scouting"
            );
            const std::string timeout_str = std::to_string(option.scouting_timeout_ms);
            insertCfg(
                Z_CONFIG_SCOUTING_TIMEOUT_KEY,
                timeout_str.c_str(),
                "ZenohSession failed to configure scouting timeout"
            );
            insertCfg(
                Z_CONFIG_ADD_TIMESTAMP_KEY,
                option.add_timestamp ? "true" : "false",
                "ZenohSession failed to configure timestamp mode"
            );

            for (const std::string& ep: option.connect)
            {
                insertCfg(
                    Z_CONFIG_CONNECT_KEY,
                    ep.c_str(),
                    "ZenohSession failed to insert connect locator"
                );
            }
            if (!option.listen.empty())
            {
                insertCfg(
                    Z_CONFIG_LISTEN_KEY,
                    option.listen.c_str(),
                    "ZenohSession failed to insert listen locator"
                );
            }

            z_open_options_t open_opts {};
            z_open_options_default(&open_opts);

#if Z_FEATURE_MULTI_THREAD == 1
            std::optional<osal::details::pthread_attr_guard_t> attr_guard;
            if (worker_stack_size_ != 0U)
            {
                attr_guard.emplace();
                const int stack_rc =
                    ::pthread_attr_setstacksize(attr_guard->get(), worker_stack_size_);
                if (stack_rc != 0) // GCOVR_EXCL_BR_LINE
                { // GCOVR_EXCL_START
                    throw std::system_error(
                        stack_rc,
                        std::generic_category(),
                        "ZenohSession failed to configure executor stack size"
                    );
                } // GCOVR_EXCL_STOP
                open_opts.executor_task_attributes = attr_guard->get();
            }
#endif

            /* z_open() unconditionally consumes or drops cfg_guard.config */
            cfg_guard.active = false;
            const z_result_t rc =
                z_open(&state_->session, z_config_move(&cfg_guard.config), &open_opts);
            if (rc != _Z_RES_OK)
            {
                throw std::runtime_error(
                    "ZenohSession failed to open zenoh-pico session (err="
                    + std::to_string(static_cast<int>(rc)) + ")"
                );
            }
        }

        inline ZenohSession::~ZenohSession() noexcept
        {
            close();
        }

        inline void ZenohSession::close() noexcept
        {
            state_->close();
        }

        inline bool ZenohSession::isOpen() const noexcept
        {
            return state_->isOpen();
        }

        inline const z_loaned_session_t* ZenohSession::loan() const noexcept
        {
            return state_->loan();
        }

        inline z_loaned_session_t* ZenohSession::loanMut() noexcept
        {
            return state_->loanMut();
        }

        inline ZenohMode ZenohSession::getMode() const noexcept
        {
            return mode_;
        }

        inline std::string ZenohSession::getZID() const
        {
            details::zenoh_session_state_t::op_guard_t op(state_.get());
            if (!op.ok())
                return {};

            const z_id_t zid = z_info_zid(state_->loan());
            details::zstring_guard_t zstr;
            if (z_id_to_string(&zid, &zstr.str) != _Z_RES_OK) // GCOVR_EXCL_BR_LINE
                return {}; // GCOVR_EXCL_LINE

            return std::string(zstr.view());
        }

        inline std::size_t ZenohSession::getWorkerStackSize() const noexcept
        {
            return worker_stack_size_;
        }

    } // namespace web
} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__WEB__ZENOH_SESSION_IMPL_HPP
