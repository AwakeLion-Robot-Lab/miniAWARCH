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

#ifndef COMM__WEB__ZENOH_SESSION_HPP
#define COMM__WEB__ZENOH_SESSION_HPP

// C++ standard library
#include <atomic>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

// Zenoh-Pico library
#include <zenoh-pico.h>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"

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
     * @brief remote communication wrappers over `zenoh-pico`
     */
    namespace web {
        /***
         * @brief operating mode for a `ZenohSession`
         */
        enum class ZenohMode : std::uint8_t {
            /***
             * @brief connect to one or more Zenoh routers or peers as a client
             */
            Client = 0,

            /***
             * @brief operate as a peer capable of listening and connecting directly
             */
            Peer = 1,
        };

        /***
         * @brief compile-time payload classification selected for `ZenohPublisher` and
         *        `ZenohSubscriber`
         */
        enum class ZenohPayloadType : std::uint8_t {
            /***
             * @brief FlatBuffers `NativeTable` or custom type specializing `SerializerTraits<MsgT>`
             */
            FlatBuffers = 0,

            /***
             * @brief fixed-size raw POD message satisfying `RawPODMessageCpt<MsgT>`
             */
            RawPOD = 1,

            /***
             * @brief variable-length raw binary payload tagged with `is_raw_variable_v<MsgT>`
             */
            RawVariable = 2,

            /***
             * @brief raw byte buffer (`std::vector<std::byte>`)
             */
            ByteVector = 3,

            /***
             * @brief UTF-8 text payload (`std::string` / `std::string_view`)
             */
            UTF8String = 4,
        };

        /***
         * @brief optional wire metadata populated by pull-mode `ZenohSubscriber` receives
         */
        struct ZenohSampleMeta {
            /***
             * @brief key expression carried on the received sample
             */
            std::string keyexpr {};

            /***
             * @brief encoding string carried on the received sample
             */
            std::string encoding {};

            /***
             * @brief optional attachment bytes carried on the received sample
             */
            std::vector<std::byte> attachment {};
        };

        class ZenohSession;

        /***
         * @brief internal implementation details
         */
        namespace details {
            /***
             * @brief dependent false trait for compile-time diagnostics on unsupported `MsgT`
             */
            template<typename>
            inline constexpr bool unsupported_zenoh_msg_v = false;

            /***
             * @brief exact match for `std::span<const std::byte>` or `std::span<std::byte>`
             */
            template<typename T>
            concept ByteSpanCpt = std::same_as<std::remove_cvref_t<T>, std::span<const std::byte>>
                || std::same_as<std::remove_cvref_t<T>, std::span<std::byte>>;

            /***
             * @brief deduce compile-time `ZenohPayloadType` for `MsgT`
             * @tparam MsgT unqualified published or subscribed message type
             * @return matching `ZenohPayloadType` enumerator
             */
            template<typename MsgT>
            [[nodiscard]] consteval ZenohPayloadType deduceZenohPayloadType() noexcept
            {
                static_assert(
                    std::same_as<MsgT, std::remove_cvref_t<MsgT>> && !std::is_array_v<MsgT>,
                    "comm::web: MsgT must be an unqualified non-reference non-array type"
                );
                static_assert(
                    !comm::details::IsFlatBuffersTableViewCpt<MsgT>,
                    "comm::web: pass FlatBuffers NativeTableType (FooT) instead of wire table view "
                    "(Foo)"
                );

                if constexpr (HasSerializerTraitsCpt<MsgT>)
                {
                    return ZenohPayloadType::FlatBuffers;
                }
                else if constexpr (std::same_as<MsgT, std::vector<std::byte>>)
                {
                    return ZenohPayloadType::ByteVector;
                }
                else if constexpr (std::same_as<MsgT, std::string>)
                {
                    return ZenohPayloadType::UTF8String;
                }
                else if constexpr (layout::is_raw_variable_v<MsgT>)
                {
                    static_assert(
                        layout::RawPODMessageCpt<layout::RawHeaderT<MsgT>>,
                        "comm::web: variable-length raw message requires a RawPODMessageCpt header"
                    );
                    return ZenohPayloadType::RawVariable;
                }
                else if constexpr (layout::RawPODMessageCpt<MsgT>)
                {
                    return ZenohPayloadType::RawPOD;
                }
                else
                {
                    static_assert(
                        unsupported_zenoh_msg_v<MsgT>,
                        "comm::web: MsgT must satisfy HasSerializerTraitsCpt, RawPODMessageCpt, "
                        "is_raw_variable_v, std::vector<std::byte>, or std::string"
                    );
                    return ZenohPayloadType::ByteVector;
                }
            }

            /***
             * @brief validate canonical Zenoh key expression (`allow_wildcards` controls `'*'`)
             * @param topic candidate key expression
             * @param allow_wildcards true for subscribers; false for publishers
             * @throw std::invalid_argument on empty, non-canonical, or disallowed wildcard topic
             */
            void validateZenohKeyexpr(std::string_view topic, bool allow_wildcards);

            /***
             * @brief construct a `z_view_keyexpr_t` over an already-validated topic slice
             * @param topic canonical topic string view whose backing buffer outlives the view
             * @param owner owning class label for exception diagnostics
             * @return initialized Zenoh key expression view
             * @throw std::invalid_argument when `z_view_keyexpr_from_substr()` fails
             */
            [[nodiscard]] z_view_keyexpr_t
            makeViewKeyexpr(std::string_view topic, const char* owner);

            /***
             * @brief RAII owner for a `z_owned_string_t` allocated by `zenoh-pico`
             */
            struct zstring_guard_t {
                z_owned_string_t str {};

                zstring_guard_t() noexcept;
                ~zstring_guard_t() noexcept;

                zstring_guard_t(const zstring_guard_t&) = delete;
                zstring_guard_t& operator=(const zstring_guard_t&) = delete;

                [[nodiscard]] std::string_view view() const noexcept;
            };

            /***
             * @brief pre-allocated deferred teardown node for a `z_owned_publisher_t`
             */
            struct deferred_pub_node_t {
                z_owned_publisher_t pub {};
                deferred_pub_node_t* next { nullptr };

                deferred_pub_node_t() noexcept
                {
                    z_internal_publisher_null(&pub);
                }
            };

            /***
             * @brief pre-allocated deferred teardown node for a `z_owned_subscriber_t` and its
             *        optional pull-mode sample handlers
             */
            struct deferred_sub_node_t {
                z_owned_subscriber_t sub {};
                z_owned_ring_handler_sample_t ring_handler {};
                z_owned_fifo_handler_sample_t fifo_handler {};
                deferred_sub_node_t* next { nullptr };

                deferred_sub_node_t() noexcept
                {
                    z_internal_subscriber_null(&sub);
                    z_internal_ring_handler_sample_null(&ring_handler);
                    z_internal_fifo_handler_sample_null(&fifo_handler);
                }
            };

            /***
             * @brief shared reference-counted state holding the underlying `z_owned_session_t`
             * @details keeps C session storage alive while dependent publishers or subscribers
             *          remain constructed even if `ZenohSession` closes or destructs early
             */
            struct zenoh_session_state_t {
                static constexpr std::uint64_t kCloseBit = std::uint64_t { 1 } << 63U;
                static constexpr std::uint8_t kPhaseOpen = 0U;
                static constexpr std::uint8_t kPhaseClosing = 1U;
                static constexpr std::uint8_t kPhaseClosed = 2U;

                struct callback_frame_t {
                    const zenoh_session_state_t* state { nullptr };
                    callback_frame_t* prev { nullptr };
                };

                inline static thread_local callback_frame_t* tls_callback_head { nullptr };

                struct callback_scope_t {
                    callback_frame_t frame {};

                    explicit callback_scope_t(const zenoh_session_state_t* state) noexcept:
                        frame { state, tls_callback_head }
                    {
                        tls_callback_head = &frame;
                    }

                    ~callback_scope_t() noexcept
                    {
                        tls_callback_head = frame.prev;
                    }

                    callback_scope_t(const callback_scope_t&) = delete;
                    callback_scope_t& operator=(const callback_scope_t&) = delete;
                };

                struct op_guard_t {
                    const zenoh_session_state_t* state { nullptr };
                    bool acquired { false };

                    explicit op_guard_t(const zenoh_session_state_t* s) noexcept: state(s)
                    {
                        if (state != nullptr)
                        {
                            acquired = state->tryAcquireOp();
                        }
                    }

                    ~op_guard_t() noexcept
                    {
                        if (acquired)
                        {
                            state->releaseOp();
                        }
                    }

                    op_guard_t(const op_guard_t&) = delete;
                    op_guard_t& operator=(const op_guard_t&) = delete;

                    [[nodiscard]] bool ok() const noexcept
                    {
                        return acquired;
                    }
                };

                /***
                 * @brief underlying `zenoh-pico` owned session handle
                 */
                z_owned_session_t session {};

                /***
                 * @brief lock-free gate (MSB: close requested; low 63 bits: active session ops)
                 */
                mutable std::atomic<std::uint64_t> op_gate { 0ULL };

                /***
                 * @brief teardown phase synchronizing `z_close()` with post-close undeclares
                 */
                std::atomic<std::uint8_t> close_phase { kPhaseOpen };

                /***
                 * @brief mutex protecting deferred undeclare lists and `kPhaseClosed` publication
                 */
                std::mutex deferred_mtx {};

                /***
                 * @brief deferred publisher handles queued when destroyed on a callback thread
                 */
                deferred_pub_node_t* deferred_pub_head { nullptr };

                /***
                 * @brief deferred subscriber handles queued when destroyed on a callback thread
                 */
                deferred_sub_node_t* deferred_sub_head { nullptr };

                zenoh_session_state_t() noexcept;
                ~zenoh_session_state_t() noexcept;

                zenoh_session_state_t(const zenoh_session_state_t&) = delete;
                zenoh_session_state_t& operator=(const zenoh_session_state_t&) = delete;

                [[nodiscard]] bool isOnCallbackThread() const noexcept;
                [[nodiscard]] bool tryAcquireOp() const noexcept;
                void releaseOp() const noexcept;
                template<typename NodeT>
                void deferUndeclare(std::unique_ptr<NodeT> node, NodeT*& head) noexcept;
                void deferUndeclarePublisher(std::unique_ptr<deferred_pub_node_t> node) noexcept;
                void deferUndeclareSubscriber(std::unique_ptr<deferred_sub_node_t> node) noexcept;
                void drainDeferredOnOpenSession() noexcept;
                static void dropDeferredLists(
                    deferred_pub_node_t* pubs,
                    deferred_sub_node_t* subs
                ) noexcept;
                void finalizeCloseAndDrainDeferred() noexcept;
                void close() noexcept;
                [[nodiscard]] bool isOpen() const noexcept;
                [[nodiscard]] const z_loaned_session_t* loan() const noexcept;
                [[nodiscard]] z_loaned_session_t* loanMut() noexcept;
            };

            /***
             * @brief friend bridge granting publishers and subscribers access to shared state
             */
            struct zenoh_session_access_t {
                [[nodiscard]] static std::shared_ptr<zenoh_session_state_t> getState(
                    const ZenohSession& session
                ) noexcept;
            };
        } // namespace details

        /***
         * @brief shallow RAII wrapper over `zenoh-pico`'s `z_owned_session_t`
         * @details configures client or peer transport options, bounds the background executor
         *          thread stack size on Linux, closes the session deterministically on
         *          destruction, and exposes `loan()` for direct `zenoh-pico` interop
         */
        class ZenohSession final {
        public:
            /***
             * @brief owning pointer alias
             */
            using Ptr = std::unique_ptr<ZenohSession>;

            /***
             * @brief default bounded POSIX executor thread stack size in bytes (256 KiB)
             */
            static constexpr std::size_t kDefaultWorkerStackSize = 256U * 1024U;

            /***
             * @brief session mode, endpoint, scouting, timestamp, and worker stack configuration
             */
            struct Option {
                /***
                 * @brief Zenoh session operating mode (`Client` or `Peer`)
                 */
                ZenohMode mode { ZenohMode::Client };

                /***
                 * @brief remote locators to connect to (for example `"tcp/127.0.0.1:7447"`)
                 */
                std::vector<std::string> connect {};

                /***
                 * @brief optional local locator to listen on (valid only in `ZenohMode::Peer`)
                 */
                std::string listen {};

                /***
                 * @brief true to enable UDP multicast peer/router scouting
                 */
                bool multicast_scouting { true };

                /***
                 * @brief scouting discovery timeout in milliseconds
                 */
                std::uint32_t scouting_timeout_ms { 1000U };

                /***
                 * @brief true to attach HLC timestamps automatically to outgoing publications
                 */
                bool add_timestamp { false };

                /***
                 * @brief bounded POSIX executor stack size in bytes (`0` selects OS default)
                 */
                std::size_t worker_stack_size { kDefaultWorkerStackSize };
            };

            /***
             * @brief minimum valid non-zero page-aligned POSIX executor stack size on this host
             * @return minimum stack size in bytes (`>= PTHREAD_STACK_MIN` and `>= page size`)
             */
            [[nodiscard]] static std::size_t getMinWorkerStackSize() noexcept;

            /***
             * @brief open a session with default `Option` settings
             * @throw std::runtime_error when opening the `zenoh-pico` session fails
             */
            ZenohSession();

            /***
             * @brief open a session with explicit mode, endpoint, scouting, and stack options
             * @param option session configuration
             * @throw std::invalid_argument on invalid mode, empty locator, client listen locator,
             *        disabled discovery with no connect locator, or invalid `worker_stack_size`
             * @throw std::system_error when POSIX thread attribute setup fails
             * @throw std::runtime_error when `zenoh-pico` configuration or `z_open()` fails
             */
            explicit ZenohSession(const Option& option);

            /***
             * @brief close the session and release this handle's reference
             */
            ~ZenohSession() noexcept;

            /***
             * @brief disable copying and moving
             */
            ZenohSession(const ZenohSession&) = delete;
            ZenohSession& operator=(const ZenohSession&) = delete;
            ZenohSession(ZenohSession&&) = delete;
            ZenohSession& operator=(ZenohSession&&) = delete;

            /***
             * @brief idempotently close the underlying `zenoh-pico` session
             * @details invoking `close()` from inside a push callback marks the session closed
             *          immediately and defers native `z_close()` until a non-callback `close()`
             *          or session teardown completes
             */
            void close() noexcept;

            /***
             * @brief query whether the underlying `zenoh-pico` session is open
             * @return `true` when open; `false` after `close()` or transport closure
             */
            [[nodiscard]] bool isOpen() const noexcept;

            /***
             * @brief borrow const access to the underlying `z_loaned_session_t`
             * @return loaned session pointer, or `nullptr` if uninitialized
             */
            [[nodiscard]] const z_loaned_session_t* loan() const noexcept;

            /***
             * @brief borrow mutable access to the underlying `z_loaned_session_t`
             * @return mutable loaned session pointer, or `nullptr` if uninitialized
             */
            [[nodiscard]] z_loaned_session_t* loanMut() noexcept;

            /***
             * @brief get configured session operating mode
             * @return `ZenohMode::Client` or `ZenohMode::Peer`
             */
            [[nodiscard]] ZenohMode getMode() const noexcept;

            /***
             * @brief get local Zenoh identifier formatted as a hexadecimal string
             * @return local Zenoh ID string, or empty string when closed
             */
            [[nodiscard]] std::string getZID() const;

            /***
             * @brief get effective configured POSIX executor stack size in bytes
             * @return page-aligned stack size, or `0` for OS default
             */
            [[nodiscard]] std::size_t getWorkerStackSize() const noexcept;

        private:
            friend struct details::zenoh_session_access_t;

            /***
             * @brief configured operating mode
             */
            ZenohMode mode_ { ZenohMode::Client };

            /***
             * @brief effective page-aligned executor stack size (`0` for OS default)
             */
            std::size_t worker_stack_size_ { 0U };

            /***
             * @brief shared reference-counted session state
             */
            std::shared_ptr<details::zenoh_session_state_t> state_;
        };

    } // namespace web
} // namespace comm

using comm::web::ZenohMode;
using comm::web::ZenohPayloadType;
using comm::web::ZenohSampleMeta;
using comm::web::ZenohSession;
} // namespace mar

#include "miniawarch/impl/comm/web/zenoh_session_impl.hpp"

#endif //! COMM__WEB__ZENOH_SESSION_HPP
