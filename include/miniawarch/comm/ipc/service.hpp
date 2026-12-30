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

#ifndef COMM__IPC__SERVICE_HPP
#define COMM__IPC__SERVICE_HPP

// C++ standard library
#include <array>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>

// POSIX headers
#include <sys/socket.h>
#include <sys/types.h>
#include <sys/un.h>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/osal/time.hpp"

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
     * @brief local POSIX inter-process communication primitives
     */
    namespace ipc {
        /***
         * @brief concept satisfied by valid request or response service payload types
         * @tparam T candidate message type: fixed raw POD (`RawPODMessageCpt<T>`) or non-POD
         *           specializing `SerializerTraits<T>` (FlatBuffers `FooT`)
         */
        template<typename T>
        concept ServicePayloadCpt = std::same_as<T, std::remove_cvref_t<T>> && !std::is_array_v<T>
            && !layout::is_raw_variable_v<T> && !comm::details::IsFlatBuffersTableViewCpt<T>
            && (layout::RawPODMessageCpt<T> || HasSerializerTraitsCpt<T>);

        /***
         * @brief empty 1-byte POD payload for trigger or zero-argument service endpoints
         */
        struct ServiceEmpty {
            /***
             * @brief zero-initialized placeholder byte ensuring fixed 1-byte wire layout
             */
            std::uint8_t reserved { 0U };

            [[nodiscard]] constexpr bool operator==(const ServiceEmpty&) const noexcept = default;
        };

        static_assert(
            ServicePayloadCpt<ServiceEmpty> && sizeof(ServiceEmpty) == 1U,
            "ServiceEmpty must be a 1-byte ServicePayloadCpt type"
        );
    } // namespace ipc

    namespace layout {
        template<>
        struct TypeTag<ipc::ServiceEmpty> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.comm.ipc.ServiceEmpty";
            }
        };
    } // namespace layout

    namespace ipc {

        /***
         * @brief concept satisfied by service specification descriptors pairing request, response,
         *        and canonical service name
         * @tparam SvcT descriptor struct defining `Request`, `Response`, and `kName`
         */
        template<typename SvcT>
        concept ServiceSpecCpt = requires {
            typename SvcT::Request;
            typename SvcT::Response;
            requires ServicePayloadCpt<typename SvcT::Request>;
            requires ServicePayloadCpt<typename SvcT::Response>;
            { SvcT::kName } -> std::convertible_to<std::string_view>;
        };

        /***
         * @brief Linux kernel-authenticated peer credentials queried via `SO_PEERCRED`
         */
        struct ServicePeerInfo {
            /***
             * @brief peer process ID (`-1` if unavailable)
             */
            pid_t pid { -1 };

            /***
             * @brief peer effective user ID
             */
            uid_t uid { 0U };

            /***
             * @brief peer effective group ID
             */
            gid_t gid { 0U };

            [[nodiscard]] constexpr bool operator==(const ServicePeerInfo&) const noexcept =
                default;
        };

        /***
         * @brief structured error code for local IPC service calls and wire error responses
         */
        enum class ServiceError : std::uint8_t {
            /***
             * @brief operation succeeded
             */
            None = 0U,

            /***
             * @brief call deadline elapsed before a response arrived
             */
            Timeout = 1U,

            /***
             * @brief no listening server is bound to the service address
             */
            NoServer = 2U,

            /***
             * @brief server handler rejected the request, threw an exception, or was unset
             */
            ServiceFailed = 3U,

            /***
             * @brief client and server disagreed on request/response wire contract hash
             */
            ContractMismatch = 4U,

            /***
             * @brief serialized or raw payload exceeded configured frame or socket limits
             */
            PayloadTooLarge = 5U,

            /***
             * @brief FlatBuffers serialization failed
             */
            SerializeError = 6U,

            /***
             * @brief wire frame validation or payload deserialization failed
             */
            DeserializeError = 7U,

            /***
             * @brief socket transport error or peer disconnect during an active call
             */
            Transport = 8U,

            /***
             * @brief client in-flight table or non-blocking send queue reached capacity
             */
            QueueFull = 9U,

            /***
             * @brief invalid or moved-from handle state
             */
            InvalidState = 10U,
        };

        /***
         * @brief format a `ServiceError` value as a stable ASCII name
         * @param error service error enumerator
         * @return static string view naming `error`, or `"Unknown"`
         */
        [[nodiscard]] constexpr std::string_view toString(ServiceError error) noexcept;

        /***
         * @brief check whether `error` is a transient service failure class
         * @param error service error enumerator
         * @return `true` for `Timeout`, `NoServer`, and `Transport`; `false` otherwise
         * @details `callResilient()` retries `NoServer` and `Transport` automatically, and
         *          retries `Timeout` only when `RetryConfig::retry_on_timeout` is `true`.
         */
        [[nodiscard]] constexpr bool isTransientServiceError(ServiceError error) noexcept;

        /***
         * @brief zero-heap-allocation outcome returned by service handlers and client calls
         * @tparam T response payload or `PendingCall<RespT>` value type
         */
        template<typename T>
        struct ServiceResult {
            /***
             * @brief maximum diagnostic message length in bytes (excluding trailing NUL)
             */
            static constexpr std::size_t kMaxMessageLen = 127U;

            /***
             * @brief error status (`ServiceError::None` on success)
             */
            ServiceError error { ServiceError::None };

            /***
             * @brief response value populated when `ok()` is `true`
             */
            std::optional<T> value {};

            /***
             * @brief inline NUL-terminated UTF-8 diagnostic message buffer
             */
            std::array<char, kMaxMessageLen + 1U> message_buf {};

            /***
             * @brief active byte length in `message_buf` (`<= kMaxMessageLen`)
             */
            std::uint8_t message_len { 0U };

            /***
             * @brief check whether the result holds a value with `ServiceError::None`
             */
            [[nodiscard]] constexpr bool ok() const noexcept;

            /***
             * @brief contextual boolean conversion equivalent to `ok()`
             */
            [[nodiscard]] constexpr explicit operator bool() const noexcept;

            /***
             * @brief view the inline diagnostic message (empty on success or unspecified failure)
             */
            [[nodiscard]] std::string_view message() const noexcept;

            /***
             * @brief construct a successful `ServiceResult` holding `val`
             */
            [[nodiscard]] static ServiceResult ok(T val) noexcept(
                std::is_nothrow_move_constructible_v<T>
            );

            /***
             * @brief construct a failed `ServiceResult` with `err` and optional truncated `msg`
             * @details passing `ServiceError::None` is normalized to `ServiceError::ServiceFailed`
             */
            [[nodiscard]] static ServiceResult
            fail(ServiceError err, std::string_view msg = {}) noexcept;
        };

        /***
         * @brief exponential backoff configuration for `ServiceClient::callResilient()`
         */
        struct RetryConfig {
            /***
             * @brief maximum retry attempts after the initial call (`0` performs one attempt only)
             */
            std::uint32_t max_retries { 3U };

            /***
             * @brief initial backoff sleep before the first retry
             */
            osal::Duration initial_backoff { osal::Duration::fromMilliseconds(10) };

            /***
             * @brief upper bound on exponential backoff sleep between retries
             */
            osal::Duration max_backoff { osal::Duration::fromMilliseconds(500) };

            /***
             * @brief optional per-attempt timeout cap (`<= 0` uses the full remaining budget)
             */
            osal::Duration attempt_timeout { osal::Duration::zero() };

            /***
             * @brief whether `ServiceError::Timeout` is retried (`false` prevents duplicating
             *        non-idempotent requests already accepted by the server)
             */
            bool retry_on_timeout { false };
        };

        namespace details {
            inline constexpr std::size_t kDefaultServicePayloadBytes = 65536U;

            template<ServicePayloadCpt T>
            inline constexpr std::size_t kDefaultPayloadCapFor =
                (!comm::details::TopicContract<T>::kSerializedMode
                 && sizeof(T) > kDefaultServicePayloadBytes)
                ? sizeof(T)
                : kDefaultServicePayloadBytes;

            enum class server_read_outcome_t : std::uint8_t;

            class service_aligned_buffer_t {
            public:
                service_aligned_buffer_t() noexcept = default;
                explicit service_aligned_buffer_t(std::size_t size);
                ~service_aligned_buffer_t() noexcept;

                service_aligned_buffer_t(const service_aligned_buffer_t&) = delete;
                service_aligned_buffer_t& operator=(const service_aligned_buffer_t&) = delete;

                service_aligned_buffer_t(service_aligned_buffer_t&& other) noexcept;
                service_aligned_buffer_t& operator=(service_aligned_buffer_t&& other) noexcept;

                [[nodiscard]] std::byte* data() noexcept;
                [[nodiscard]] std::size_t size() const noexcept;
                [[nodiscard]] std::span<std::byte> span() noexcept;

            private:
                void reset() noexcept;

                std::byte* data_ { nullptr };
                std::size_t size_ { 0U };
            };

            template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
            [[nodiscard]] constexpr std::uint64_t computeServiceContractHash() noexcept;

            class service_server_transport_t;

            template<ServicePayloadCpt RespT>
            struct service_client_state_t;
        } // namespace details

        template<typename T, typename U = void>
        class ServiceClient;

        /***
         * @brief non-blocking handle representing an in-flight asynchronous IPC service call
         * @tparam RespT response payload type satisfying `ServicePayloadCpt`
         * @details move-only RAII handle holding shared ownership of the underlying receive state
         *          so destroying `ServiceClient` before `PendingCall` remains memory-safe.
         *          Destroying an unconsumed `PendingCall` immediately releases its in-flight slot.
         */
        template<ServicePayloadCpt RespT>
        class PendingCall {
        public:
            /***
             * @brief construct an empty invalid `PendingCall`
             */
            PendingCall() noexcept = default;

            /***
             * @brief release the reserved in-flight slot if still unconsumed
             */
            ~PendingCall() noexcept;

            PendingCall(const PendingCall&) = delete;
            PendingCall& operator=(const PendingCall&) = delete;

            /***
             * @brief transfer pending call ownership, leaving `other` invalid
             */
            PendingCall(PendingCall&& other) noexcept;

            /***
             * @brief release any active slot and transfer ownership from `other`
             */
            PendingCall& operator=(PendingCall&& other) noexcept;

            /***
             * @brief non-blocking poll for completion or deadline expiration
             * @return completed `ServiceResult<RespT>`, `Timeout` on expiry, or `std::nullopt`
             *         if still pending or invalid
             */
            [[nodiscard]] std::optional<ServiceResult<RespT>> check() noexcept;

            /***
             * @brief check whether the monotonic call deadline has elapsed
             */
            [[nodiscard]] bool isExpired() const noexcept;

            /***
             * @brief block until the response arrives, peer disconnects, or deadline expires
             * @return final `ServiceResult<RespT>` (`InvalidState` if empty or already consumed)
             */
            [[nodiscard]] ServiceResult<RespT> wait() noexcept;

            /***
             * @brief get wire request ID assigned to this call (`0` if invalid)
             */
            [[nodiscard]] std::uint64_t getRequestID() const noexcept;

            /***
             * @brief check whether this handle still owns an unconsumed in-flight call
             */
            [[nodiscard]] bool valid() const noexcept;

        private:
            template<typename, typename>
            friend class ServiceClient;

            PendingCall(
                std::shared_ptr<details::service_client_state_t<RespT>> state,
                std::size_t slot_index,
                std::uint64_t request_id,
                osal::MonotonicTimePoint deadline
            ) noexcept;

            void releaseSlot() noexcept;

            std::shared_ptr<details::service_client_state_t<RespT>> state_ {};
            std::size_t slot_index_ { 0U };
            std::uint64_t request_id_ { 0ULL };
            osal::MonotonicTimePoint deadline_ {};
            bool valid_ { false };
        };

        /***
         * @brief primary template declaration for local IPC service server
         * @tparam T request payload type (`ServiceServer<ReqT, RespT>`) or service descriptor
         *           (`ServiceServer<SvcT>`)
         * @tparam U response payload type, or `void` when using a `ServiceSpecCpt` descriptor
         */
        template<typename T, typename U = void>
        class ServiceServer;

        /***
         * @brief single-`epoll` local IPC request/response server over Linux abstract `AF_UNIX`
         *        `SOCK_SEQPACKET`
         * @tparam ReqT request payload type satisfying `ServicePayloadCpt`
         * @tparam RespT response payload type satisfying `ServicePayloadCpt`
         * @details spawns zero background threads; callers drive dispatch via `process()`,
         *          `processFor()`, or by registering `getWaitFD()` into `mar::WaitSet`. The
         *          internal `epoll` instance aggregates the listening socket and all accepted
         *          clients behind one constant descriptor. Intended for single-thread ownership.
         */
        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        class ServiceServer<ReqT, RespT> {
        public:
            /***
             * @brief request payload type alias
             */
            using Request = ReqT;

            /***
             * @brief response payload type alias
             */
            using Response = RespT;

            /***
             * @brief owning smart pointer alias
             */
            using Ptr = std::unique_ptr<ServiceServer<ReqT, RespT>>;

            /***
             * @brief basic request handler signature without peer credentials
             */
            using Handler = std::function<ServiceResult<RespT>(const ReqT&)>;

            /***
             * @brief request handler signature receiving kernel-verified `ServicePeerInfo`
             */
            using PeerHandler =
                std::function<ServiceResult<RespT>(const ReqT&, const ServicePeerInfo&)>;

            /***
             * @brief compile-time flag indicating FlatBuffers-serialized request wire format
             */
            static constexpr bool kSerializedRequest =
                comm::details::TopicContract<ReqT>::kSerializedMode;

            /***
             * @brief compile-time flag indicating FlatBuffers-serialized response wire format
             */
            static constexpr bool kSerializedResponse =
                comm::details::TopicContract<RespT>::kSerializedMode;

            /***
             * @brief compile-time 64-bit contract hash verified on every incoming request
             */
            static constexpr std::uint64_t kContractHash =
                details::computeServiceContractHash<ReqT, RespT>();

            /***
             * @brief server construction options
             */
            struct Option {
                /***
                 * @brief maximum simultaneously connected clients (`>= 1`)
                 */
                std::size_t max_clients { 16U };

                /***
                 * @brief `listen(2)` connection backlog (`>= 1`)
                 */
                std::size_t backlog { 16U };

                /***
                 * @brief maximum accepted request payload size in bytes
                 */
                std::size_t max_request_bytes { details::kDefaultPayloadCapFor<ReqT> };

                /***
                 * @brief maximum serialized/raw response payload size in bytes
                 */
                std::size_t max_response_bytes { details::kDefaultPayloadCapFor<RespT> };
            };

            /***
             * @brief bind and start listening on the abstract socket for `service_name` with
             *        default options
             * @param service_name hierarchical service path (for example `"robot/reset"`)
             * @throw std::invalid_argument invalid service name
             * @throw std::system_error socket/bind/listen/epoll failure (e.g., `EADDRINUSE`)
             */
            explicit ServiceServer(std::string_view service_name);

            /***
             * @brief bind and start listening on the abstract socket for `service_name`
             * @param service_name hierarchical service path
             * @param opt server capacity and payload limits
             * @throw std::invalid_argument invalid service name or options
             * @throw std::system_error socket/bind/listen/epoll failure (e.g., `EADDRINUSE`)
             */
            ServiceServer(std::string_view service_name, const Option& opt);

            /***
             * @brief stop the server and close all accepted client, listen, and epoll descriptors
             */
            ~ServiceServer() noexcept = default;

            ServiceServer(const ServiceServer&) = delete;
            ServiceServer& operator=(const ServiceServer&) = delete;

            /***
             * @brief transfer server ownership, leaving `other` stopped
             */
            ServiceServer(ServiceServer&& other) noexcept = default;

            /***
             * @brief stop current server and transfer ownership from `other`
             */
            ServiceServer& operator=(ServiceServer&& other) noexcept = default;

            /***
             * @brief register a request handler taking `(const ReqT&)`
             * @details passing an empty `Handler` clears the registered callback
             */
            void setHandler(Handler handler);

            /***
             * @brief register a request handler taking `(const ReqT&, const ServicePeerInfo&)`
             * @details passing an empty `PeerHandler` clears the registered callback
             */
            void setHandler(PeerHandler handler);

            /***
             * @brief clear any currently registered handler
             */
            void clearHandler() noexcept;

            /***
             * @brief get the single aggregated Linux `epoll` descriptor suitable for `mar::WaitSet`
             * @return non-negative fd while running, or `-1` when stopped or moved-from
             */
            [[nodiscard]] int getWaitFD() const noexcept;

            /***
             * @brief accept pending connections and dispatch up to `max_batch` ready requests
             *        without blocking
             * @param max_batch upper bound on requests handled in this call
             * @return number of requests processed
             */
            std::size_t process(std::size_t max_batch = 16U) noexcept;

            /***
             * @brief wait up to `timeout` for incoming connections/requests and dispatch up to
             *        `max_batch` requests
             * @param timeout relative monotonic wait duration (`<= 0` performs `process()`)
             * @param max_batch upper bound on requests handled in this call
             * @return number of requests processed
             */
            std::size_t processFor(osal::Duration timeout, std::size_t max_batch = 16U) noexcept;

            /***
             * @brief close the listening socket, all active client sockets, and the `epoll` fd
             * @details idempotent; removes the abstract address immediately upon closing
             */
            void stop() noexcept;

            /***
             * @brief check whether the server is actively bound and accepting requests
             */
            [[nodiscard]] bool isRunning() const noexcept;

            /***
             * @brief get the validated hierarchical service name
             */
            [[nodiscard]] std::string_view getServiceName() const noexcept;

            /***
             * @brief get the number of currently connected client sockets
             */
            [[nodiscard]] std::size_t getConnectedClientCount() const noexcept;

            /***
             * @brief get total incoming request frames received
             */
            [[nodiscard]] std::uint64_t getRequestCount() const noexcept;

            /***
             * @brief get total successful response frames transmitted
             */
            [[nodiscard]] std::uint64_t getResponseCount() const noexcept;

            /***
             * @brief get total error responses or failed frame dispatches
             */
            [[nodiscard]] std::uint64_t getErrorCount() const noexcept;

        private:
            static details::server_read_outcome_t
            dispatchClientThunk(void* ctx, int client_fd) noexcept;
            details::server_read_outcome_t handleClientReadable(int client_fd) noexcept;

            std::unique_ptr<details::service_server_transport_t> transport_ {};
            PeerHandler handler_ {};
            details::service_aligned_buffer_t req_buf_ {};
            details::service_aligned_buffer_t resp_buf_ {};
        };

        /***
         * @brief single-parameter `ServiceServer<SvcT>` specialization driven by `ServiceSpecCpt`
         * @tparam SvcT service specification defining `Request`, `Response`, and `kName`
         */
        template<ServiceSpecCpt SvcT>
        class ServiceServer<SvcT, void> final
            : public ServiceServer<typename SvcT::Request, typename SvcT::Response> {
        public:
            using Base = ServiceServer<typename SvcT::Request, typename SvcT::Response>;
            using Service = SvcT;
            using Request = typename SvcT::Request;
            using Response = typename SvcT::Response;
            using Option = typename Base::Option;
            using Ptr = std::unique_ptr<ServiceServer<SvcT>>;

            /***
             * @brief bind using `SvcT::kName` and default server options
             */
            ServiceServer();

            /***
             * @brief bind using `SvcT::kName` and custom server options
             */
            explicit ServiceServer(const Option& opt);

            /***
             * @brief bind using an explicit override `service_name` and default server options
             */
            explicit ServiceServer(std::string_view service_name);

            /***
             * @brief bind using an explicit override `service_name` and custom server options
             */
            ServiceServer(std::string_view service_name, const Option& opt);
        };

        /***
         * @brief local IPC service client over Linux abstract `AF_UNIX` `SOCK_SEQPACKET`
         * @tparam ReqT request payload type satisfying `ServicePayloadCpt`
         * @tparam RespT response payload type satisfying `ServicePayloadCpt`
         * @details supports blocking `call()`, optional `callOptional()`, exponential-backoff
         *          `callResilient()`, and non-blocking pipelined `callAsync()` returning
         *          `PendingCall<RespT>`. Construction succeeds even if no server is currently
         *          running. Intended for single-thread ownership.
         */
        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        class ServiceClient<ReqT, RespT> {
        public:
            /***
             * @brief request payload type alias
             */
            using Request = ReqT;

            /***
             * @brief response payload type alias
             */
            using Response = RespT;

            /***
             * @brief asynchronous call handle alias
             */
            using Pending = PendingCall<RespT>;

            /***
             * @brief owning smart pointer alias
             */
            using Ptr = std::unique_ptr<ServiceClient<ReqT, RespT>>;

            /***
             * @brief compile-time flag indicating FlatBuffers-serialized request wire format
             */
            static constexpr bool kSerializedRequest =
                comm::details::TopicContract<ReqT>::kSerializedMode;

            /***
             * @brief compile-time flag indicating FlatBuffers-serialized response wire format
             */
            static constexpr bool kSerializedResponse =
                comm::details::TopicContract<RespT>::kSerializedMode;

            /***
             * @brief compile-time 64-bit contract hash transmitted with every request
             */
            static constexpr std::uint64_t kContractHash =
                details::computeServiceContractHash<ReqT, RespT>();

            /***
             * @brief client construction options
             */
            struct Option {
                /***
                 * @brief maximum concurrent in-flight asynchronous calls (`>= 1`)
                 */
                std::size_t max_in_flight { 8U };

                /***
                 * @brief maximum serialized/raw request payload size in bytes
                 */
                std::size_t max_request_bytes { details::kDefaultPayloadCapFor<ReqT> };

                /***
                 * @brief maximum accepted response payload size in bytes
                 */
                std::size_t max_response_bytes { details::kDefaultPayloadCapFor<RespT> };

                /***
                 * @brief automatically attempt connection on construction and on disconnected calls
                 */
                bool auto_connect { true };
            };

            /***
             * @brief construct a client targeting `service_name` with default options
             * @param service_name hierarchical service path
             * @throw std::invalid_argument invalid service name
             */
            explicit ServiceClient(std::string_view service_name);

            /***
             * @brief construct a client targeting `service_name` with custom options
             * @param service_name hierarchical service path
             * @param opt client capacity, payload limits, and connection policy
             * @throw std::invalid_argument invalid service name or options
             */
            ServiceClient(std::string_view service_name, const Option& opt);

            /***
             * @brief release this client's reference to the shared connection state
             */
            ~ServiceClient() noexcept = default;

            ServiceClient(const ServiceClient&) = delete;
            ServiceClient& operator=(const ServiceClient&) = delete;

            /***
             * @brief transfer client ownership, leaving `other` disconnected/invalid
             */
            ServiceClient(ServiceClient&& other) noexcept = default;

            /***
             * @brief transfer client ownership by move assignment
             */
            ServiceClient& operator=(ServiceClient&& other) noexcept = default;

            /***
             * @brief synchronously invoke the service with a monotonic `timeout`
             * @param req request payload
             * @param timeout maximum wait duration
             * @return `ServiceResult<RespT>` containing response or structured error
             */
            [[nodiscard]] ServiceResult<RespT>
            call(const ReqT& req, osal::Duration timeout) noexcept;

            /***
             * @brief invoke an optional service, collapsing failures to `std::nullopt`
             * @param req request payload
             * @param timeout maximum wait duration
             * @return response value on success, or `std::nullopt` on any error
             */
            [[nodiscard]] std::optional<RespT>
            callOptional(const ReqT& req, osal::Duration timeout) noexcept;

            /***
             * @brief invoke the service with default `RetryConfig` exponential backoff within
             *        `total_timeout`
             */
            [[nodiscard]] ServiceResult<RespT>
            callResilient(const ReqT& req, osal::Duration total_timeout) noexcept;

            /***
             * @brief invoke the service with bounded exponential backoff retries on transient
             *        errors
             * @details retries `NoServer` and `Transport`, and retries `Timeout` only when
             *          `retry.retry_on_timeout` is `true` (default `false`); stops immediately on
             *          permanent errors (`ServiceFailed`, `ContractMismatch`, `PayloadTooLarge`,
             *          `SerializeError`, `DeserializeError`, `QueueFull`, `InvalidState`).
             * @param req request payload
             * @param total_timeout total monotonic wall-clock budget across all attempts and sleeps
             * @param retry retry count, per-attempt cap, timeout-retry flag, and backoff bounds
             * @return final `ServiceResult<RespT>`
             */
            [[nodiscard]] ServiceResult<RespT> callResilient(
                const ReqT& req,
                osal::Duration total_timeout,
                const RetryConfig& retry
            ) noexcept;

            /***
             * @brief submit a non-blocking asynchronous service request
             * @param req request payload
             * @param timeout monotonic deadline relative to submission time
             * @return `ServiceResult<PendingCall<RespT>>` owning the in-flight slot
             */
            [[nodiscard]] ServiceResult<PendingCall<RespT>>
            callAsync(const ReqT& req, osal::Duration timeout) noexcept;

            /***
             * @brief wait up to `timeout` until a server is reachable and connected
             * @return `true` when connected; `false` on timeout or invalid client
             */
            [[nodiscard]] bool waitForService(osal::Duration timeout) noexcept;

            /***
             * @brief zero-syscall check indicating whether a client socket is currently open
             */
            [[nodiscard]] bool isConnected() const noexcept;

            /***
             * @brief actively probe peer liveness with non-blocking `MSG_PEEK`, closing stale fds
             * @return `true` if connected and peer is still alive; `false` otherwise
             */
            [[nodiscard]] bool checkConnection() noexcept;

            /***
             * @brief attempt a non-blocking reconnect to the service's abstract socket
             * @return `true` on successful connection; `false` if server is unavailable or error
             */
            [[nodiscard]] bool tryReconnect() noexcept;

            /***
             * @brief get the underlying client socket descriptor for `mar::WaitSet` registration
             * @details returns `-1` when disconnected; unregister from `WaitSet` before calling
             *          `tryReconnect()` or destroying the client
             */
            [[nodiscard]] int getWaitFD() const noexcept;

            /***
             * @brief get the validated hierarchical service name
             */
            [[nodiscard]] std::string_view getServiceName() const noexcept;

            /***
             * @brief get the number of currently occupied in-flight asynchronous call slots
             */
            [[nodiscard]] std::size_t getInFlightCount() const noexcept;

        private:
            std::string service_name_ {};
            Option opt_ {};
            struct sockaddr_un addr_ {};
            socklen_t addr_len_ { 0 };
            std::shared_ptr<details::service_client_state_t<RespT>> state_ {};
            details::service_aligned_buffer_t req_buf_ {};
            std::uint64_t next_request_id_ { 1ULL };
        };

        /***
         * @brief single-parameter `ServiceClient<SvcT>` specialization driven by `ServiceSpecCpt`
         * @tparam SvcT service specification defining `Request`, `Response`, and `kName`
         */
        template<ServiceSpecCpt SvcT>
        class ServiceClient<SvcT, void> final
            : public ServiceClient<typename SvcT::Request, typename SvcT::Response> {
        public:
            using Base = ServiceClient<typename SvcT::Request, typename SvcT::Response>;
            using Service = SvcT;
            using Request = typename SvcT::Request;
            using Response = typename SvcT::Response;
            using Option = typename Base::Option;
            using Pending = typename Base::Pending;
            using Ptr = std::unique_ptr<ServiceClient<SvcT>>;

            /***
             * @brief construct client targeting `SvcT::kName` with default options
             */
            ServiceClient();

            /***
             * @brief construct client targeting `SvcT::kName` with custom options
             */
            explicit ServiceClient(const Option& opt);

            /***
             * @brief construct client targeting an explicit override `service_name`
             */
            explicit ServiceClient(std::string_view service_name);

            /***
             * @brief construct client targeting an explicit override `service_name` and options
             */
            ServiceClient(std::string_view service_name, const Option& opt);
        };

    } // namespace ipc
} // namespace comm

using comm::ipc::isTransientServiceError;
using comm::ipc::PendingCall;
using comm::ipc::RetryConfig;
using comm::ipc::ServiceClient;
using comm::ipc::ServiceEmpty;
using comm::ipc::ServiceError;
using comm::ipc::ServicePayloadCpt;
using comm::ipc::ServicePeerInfo;
using comm::ipc::ServiceResult;
using comm::ipc::ServiceServer;
using comm::ipc::ServiceSpecCpt;
using comm::ipc::toString;
} // namespace mar

#include "miniawarch/impl/comm/ipc/service_impl.hpp"

#endif //! COMM__IPC__SERVICE_HPP
