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

#ifndef IMPL__COMM__IPC__SERVICE_IMPL_HPP
#define IMPL__COMM__IPC__SERVICE_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <array>
#include <bit>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <exception>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <poll.h>
#include <sys/epoll.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <sys/un.h>
#include <time.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/service.hpp"

namespace mar {
namespace comm {
    namespace ipc {
        namespace details {
            inline constexpr std::uint32_t kServiceFrameMagic = 0x56535741U;
            inline constexpr std::uint16_t kServiceFrameVersion = 1U;
            inline constexpr std::size_t kServiceErrorPayloadCap =
                ServiceResult<ServiceEmpty>::kMaxMessageLen;
            inline constexpr std::size_t kMaxServiceFramePayload =
                static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()) - 32U;

            enum class service_frame_kind_t : std::uint8_t {
                Request = 1U,
                Response = 2U,
                ErrorResponse = 3U,
            };

            enum class server_read_outcome_t : std::uint8_t {
                Processed = 0U,
                WouldBlock = 1U,
                Disconnected = 2U,
                Ready = 3U,
                PeerEof = 4U,
            };

            struct alignas(8) service_frame_header_t {
                std::uint32_t magic { kServiceFrameMagic };
                std::uint16_t version { kServiceFrameVersion };
                std::uint8_t kind { 0U };
                std::uint8_t error { 0U };
                std::uint64_t request_id { 0ULL };
                std::uint64_t contract_hash { 0ULL };
                std::uint32_t payload_size { 0U };
                std::uint32_t flags { 0U };
            };

            static_assert(
                sizeof(service_frame_header_t) == 32U && alignof(service_frame_header_t) == 8U
                    && std::is_trivially_copyable_v<service_frame_header_t>
                    && std::is_standard_layout_v<service_frame_header_t>
                    && offsetof(service_frame_header_t, request_id) == 8U
                    && offsetof(service_frame_header_t, contract_hash) == 16U
                    && offsetof(service_frame_header_t, payload_size) == 24U
                    && offsetof(service_frame_header_t, flags) == 28U,
                "service_frame_header_t must be a 32-byte 8-byte-aligned standard-layout POD"
            );

            inline constexpr std::uint64_t
            mixServiceHashU64(std::uint64_t hash, std::uint64_t value) noexcept
            {
                for (int shift = 0; shift < 64; shift += 8)
                {
                    hash ^= (value >> shift) & 0xFFULL;
                    hash *= layout::details::kFnvPrime;
                }
                return hash;
            }

            template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
            constexpr std::uint64_t computeServiceContractHash() noexcept
            {
                using ReqContract = comm::details::TopicContract<ReqT>;
                using RespContract = comm::details::TopicContract<RespT>;

                std::uint64_t hash = layout::fnv1a64("aw_svc_v1:");
                hash = mixServiceHashU64(hash, ReqContract::typeID());
                hash = mixServiceHashU64(hash, static_cast<std::uint64_t>(ReqContract::typeSize()));
                hash =
                    mixServiceHashU64(hash, static_cast<std::uint64_t>(ReqContract::typeAlign()));
                hash = mixServiceHashU64(
                    hash,
                    static_cast<std::uint64_t>(ReqContract::serializerID())
                );
                hash = layout::fnv1a64("->", hash);
                hash = mixServiceHashU64(hash, RespContract::typeID());
                hash =
                    mixServiceHashU64(hash, static_cast<std::uint64_t>(RespContract::typeSize()));
                hash =
                    mixServiceHashU64(hash, static_cast<std::uint64_t>(RespContract::typeAlign()));
                hash = mixServiceHashU64(
                    hash,
                    static_cast<std::uint64_t>(RespContract::serializerID())
                );
                return hash == 0ULL ? 1ULL : hash;
            }

            inline service_aligned_buffer_t::service_aligned_buffer_t(std::size_t size): size_(size)
            {
                if (size_ > 0U)
                {
                    data_ = static_cast<std::byte*>(
                        ::operator new(size_, std::align_val_t { layout::kCacheLineSize })
                    );
                }
            }

            inline service_aligned_buffer_t::~service_aligned_buffer_t() noexcept
            {
                reset();
            }

            inline service_aligned_buffer_t::service_aligned_buffer_t(
                service_aligned_buffer_t&& other
            ) noexcept:
                data_(std::exchange(other.data_, nullptr)),
                size_(std::exchange(other.size_, 0U))
            {}

            inline service_aligned_buffer_t&
            service_aligned_buffer_t::operator=(service_aligned_buffer_t&& other) noexcept
            {
                if (this != &other)
                {
                    reset();
                    data_ = std::exchange(other.data_, nullptr);
                    size_ = std::exchange(other.size_, 0U);
                }
                return *this;
            }

            inline std::byte* service_aligned_buffer_t::data() noexcept
            {
                return data_;
            }

            inline std::size_t service_aligned_buffer_t::size() const noexcept
            {
                return size_;
            }

            inline std::span<std::byte> service_aligned_buffer_t::span() noexcept
            {
                return { data_, size_ };
            }

            inline void service_aligned_buffer_t::reset() noexcept
            {
                if (data_ != nullptr)
                {
                    ::operator delete(data_, std::align_val_t { layout::kCacheLineSize });
                    data_ = nullptr;
                    size_ = 0U;
                }
            }

            class service_scoped_fd_t {
            public:
                explicit service_scoped_fd_t(int fd = -1) noexcept: fd_(fd) {}

                ~service_scoped_fd_t() noexcept
                {
                    reset();
                }

                service_scoped_fd_t(const service_scoped_fd_t&) = delete;
                service_scoped_fd_t& operator=(const service_scoped_fd_t&) = delete;

                [[nodiscard]] int get() const noexcept
                {
                    return fd_;
                }

                [[nodiscard]] int release() noexcept
                {
                    return std::exchange(fd_, -1);
                }

                void reset(int next_fd = -1) noexcept
                {
                    const int prev = std::exchange(fd_, next_fd);
                    if (prev >= 0)
                    {
                        ::close(prev);
                    }
                }

            private:
                int fd_ { -1 };
            };

            inline void buildAbstractServiceAddress(
                std::string_view service_name,
                struct sockaddr_un& addr,
                socklen_t& addr_len
            )
            {
                const std::string encoded = layout::encodeTopicSHMName(service_name);

                std::memset(&addr, 0, sizeof(addr));
                addr.sun_family = AF_UNIX;
                addr.sun_path[0] = '\0';

                static constexpr std::string_view kPrefix = "aw_svc_";
                static constexpr std::size_t kMaxNamePrefixLen = 64U;
                static constexpr std::size_t kDigestSuffixLen = 17U;

                static_assert(
                    1U + kPrefix.size() + kMaxNamePrefixLen + kDigestSuffixLen
                        <= sizeof(addr.sun_path),
                    "Abstract service socket address must fit inside sockaddr_un::sun_path"
                );

                std::size_t pos = 1U;
                std::memcpy(addr.sun_path + pos, kPrefix.data(), kPrefix.size());
                pos += kPrefix.size();

                const std::size_t raw_prefix_len = encoded.size() - kDigestSuffixLen;
                const std::size_t copy_len = std::min(raw_prefix_len, kMaxNamePrefixLen);
                std::memcpy(addr.sun_path + pos, encoded.data(), copy_len);
                pos += copy_len;
                std::memcpy(
                    addr.sun_path + pos,
                    encoded.data() + raw_prefix_len,
                    kDigestSuffixLen
                );
                pos += kDigestSuffixLen;

                addr_len = static_cast<socklen_t>(offsetof(struct sockaddr_un, sun_path) + pos);
            }

            template<ServicePayloadCpt PayloadT>
            inline void validateServicePayloadLimit(std::size_t limit, const char* label)
            {
                if constexpr (comm::details::TopicContract<PayloadT>::kSerializedMode)
                {
                    if (limit > kMaxServiceFramePayload
                        || !comm::details::TopicContract<PayloadT>::isValidCapacity(limit))
                    {
                        throw std::invalid_argument(label);
                    }
                }
                else
                {
                    if (limit < sizeof(PayloadT) || limit > kMaxServiceFramePayload)
                    {
                        throw std::invalid_argument(label);
                    }
                }
            }

            inline void configureServiceSocketBuffers(
                int fd,
                std::size_t send_payload_cap,
                std::size_t recv_payload_cap
            ) noexcept
            {
                constexpr std::size_t kMinBuf = 131072U;
                constexpr std::size_t kMaxInt =
                    static_cast<std::size_t>(std::numeric_limits<int>::max() / 2);

                const std::size_t send_frame = send_payload_cap + sizeof(service_frame_header_t);
                const std::size_t recv_frame = recv_payload_cap + sizeof(service_frame_header_t);
                const std::size_t req_snd =
                    std::min(kMaxInt, std::max(kMinBuf, send_frame * 2U + 4096U));
                const std::size_t req_rcv =
                    std::min(kMaxInt, std::max(kMinBuf, recv_frame * 2U + 4096U));

                const int snd_int = static_cast<int>(req_snd);
                const int rcv_int = static_cast<int>(req_rcv);
                (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &snd_int, sizeof(snd_int));
                (void)::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &rcv_int, sizeof(rcv_int));
            }

            inline struct timespec durationToServicePollTimespec(osal::Duration duration) noexcept
            {
                constexpr std::int64_t kNsPerSec = 1'000'000'000LL;
                constexpr std::int64_t kMaxPollSec = 86'400LL;
                const std::int64_t ns = duration.nanoseconds();
                const std::int64_t sec = ns / kNsPerSec;
                if (sec >= kMaxPollSec) // GCOVR_EXCL_BR_LINE
                {
                    return timespec { static_cast<time_t>(kMaxPollSec), 0 }; // GCOVR_EXCL_LINE
                }
                return timespec { static_cast<time_t>(sec), static_cast<long>(ns % kNsPerSec) };
            }

            inline int
            pollServiceReadableUntil(int fd, osal::MonotonicTimePoint deadline) noexcept
            {
                struct pollfd pfd {};
                pfd.fd = fd;
                pfd.events = POLLIN;
                for (;;)
                {
                    const osal::Duration remaining = deadline - osal::MonotonicTimePoint::now();
                    if (remaining <= osal::Duration::zero())
                    {
                        return 0;
                    }
                    const struct timespec ts = durationToServicePollTimespec(remaining);
                    const int rc = ::ppoll(&pfd, 1U, &ts, nullptr);
                    if (rc > 0)
                    {
                        return rc;
                    }
                    if (rc == 0)
                    {
                        if (osal::MonotonicTimePoint::now() < deadline) // GCOVR_EXCL_BR_LINE
                        {
                            continue; // GCOVR_EXCL_LINE
                        }
                        return 0;
                    }
                    // GCOVR_EXCL_START
                    if (errno == EINTR)
                    {
                        continue;
                    }
                    return -1;
                    // GCOVR_EXCL_STOP
                }
            }

            inline ssize_t sendSeqpacketIov(
                int fd,
                struct iovec* iov,
                std::size_t iov_count,
                int& out_errno
            ) noexcept
            {
                struct msghdr msg {};
                msg.msg_iov = iov;
                msg.msg_iovlen = iov_count;
                ssize_t sent = -1;
                do
                {
                    sent = ::sendmsg(fd, &msg, MSG_NOSIGNAL | MSG_DONTWAIT);
                } while (sent < 0 && errno == EINTR); // GCOVR_EXCL_BR_LINE
                out_errno = (sent < 0) ? errno : 0;
                return sent;
            }

            inline ssize_t recvSeqpacketIov(
                int fd,
                struct iovec* iov,
                std::size_t iov_count,
                int& out_flags,
                int& out_errno
            ) noexcept
            {
                struct msghdr msg {};
                msg.msg_iov = iov;
                msg.msg_iovlen = iov_count;
                ssize_t recvd = -1;
                do
                {
                    msg.msg_flags = 0;
                    recvd = ::recvmsg(fd, &msg, MSG_DONTWAIT);
                } while (recvd < 0 && errno == EINTR); // GCOVR_EXCL_BR_LINE
                out_flags = (recvd >= 0) ? msg.msg_flags : 0;
                out_errno = (recvd < 0) ? errno : 0;
                return recvd;
            }

            inline ssize_t sendServiceFrame(
                int fd,
                service_frame_kind_t kind,
                ServiceError error,
                std::uint64_t request_id,
                std::uint64_t contract_hash,
                const void* payload_ptr,
                std::size_t payload_size,
                int& out_errno
            ) noexcept
            {
                service_frame_header_t hdr {};
                hdr.kind = static_cast<std::uint8_t>(kind);
                hdr.error = static_cast<std::uint8_t>(error);
                hdr.request_id = request_id;
                hdr.contract_hash = contract_hash;
                hdr.payload_size = static_cast<std::uint32_t>(payload_size);

                struct iovec iov[2];
                iov[0].iov_base = &hdr;
                iov[0].iov_len = sizeof(hdr);
                std::size_t iov_count = 1U;
                if (payload_size > 0U)
                {
                    iov[1].iov_base = const_cast<void*>(payload_ptr);
                    iov[1].iov_len = payload_size;
                    iov_count = 2U;
                }
                return sendSeqpacketIov(fd, iov, iov_count, out_errno);
            }

            template<ServicePayloadCpt PayloadT>
            [[nodiscard]] inline bool prepareServiceSendPayload(
                const PayloadT& value,
                service_aligned_buffer_t& workspace,
                const void*& out_ptr,
                std::size_t& out_size
            ) noexcept
            {
                if constexpr (comm::details::TopicContract<PayloadT>::kSerializedMode)
                {
                    const auto slice = Serializer<PayloadT>::serialize(value, workspace.span());
                    if (!slice.has_value())
                    {
                        return false;
                    }
                    out_ptr = workspace.data() + slice->offset;
                    out_size = slice->serialized_size;
                }
                else
                {
                    out_ptr = &value;
                    out_size = sizeof(PayloadT);
                }
                return true;
            }

            inline constexpr ServiceError validateRequestHeader(
                const service_frame_header_t& hdr,
                std::uint64_t expected_contract_hash
            ) noexcept
            {
                if (hdr.magic != kServiceFrameMagic || hdr.version != kServiceFrameVersion
                    || hdr.kind != static_cast<std::uint8_t>(service_frame_kind_t::Request)
                    || hdr.request_id == 0ULL)
                {
                    return ServiceError::DeserializeError;
                }
                if (hdr.contract_hash != expected_contract_hash)
                {
                    return ServiceError::ContractMismatch;
                }
                return ServiceError::None;
            }

            inline bool isPeerDisconnectErrno(int err) noexcept
            {
                return err == EPIPE || err == ECONNRESET || err == ENOTCONN || err == EBADF;
            }

            inline constexpr ServiceError normalizeWireServiceError(std::uint8_t raw) noexcept
            {
                switch (static_cast<ServiceError>(raw))
                {
                    case ServiceError::Timeout:
                    case ServiceError::NoServer:
                    case ServiceError::ServiceFailed:
                    case ServiceError::ContractMismatch:
                    case ServiceError::PayloadTooLarge:
                    case ServiceError::SerializeError:
                    case ServiceError::DeserializeError:
                    case ServiceError::Transport:
                    case ServiceError::QueueFull:
                    case ServiceError::InvalidState:
                        return static_cast<ServiceError>(raw);
                    case ServiceError::None:
                    default:
                        return ServiceError::ServiceFailed;
                }
            }

            class service_server_transport_t {
            public:
                static constexpr std::size_t kMaxPendingRepliesPerClient = 64U;

                struct pending_reply_t {
                    service_frame_kind_t kind { service_frame_kind_t::Response };
                    ServiceError error { ServiceError::None };
                    std::uint64_t request_id { 0ULL };
                    std::uint64_t contract_hash { 0ULL };
                    std::vector<std::byte> payload {};
                    bool is_success { false };
                };

                struct client_slot_t {
                    int fd { -1 };
                    ServicePeerInfo peer {};
                    std::deque<pending_reply_t> pending_replies {};
                    bool eof_reached { false };
                    std::uint32_t registered_events { EPOLLIN | EPOLLRDHUP };
                };

                struct received_request_t {
                    server_read_outcome_t outcome { server_read_outcome_t::WouldBlock };
                    service_frame_header_t hdr {};
                    std::size_t payload_bytes { 0U };
                };

                using client_dispatch_fn_t = server_read_outcome_t (*)(void*, int) noexcept;

                service_server_transport_t(
                    std::string_view service_name,
                    std::size_t max_clients,
                    std::size_t backlog,
                    std::size_t max_request_bytes,
                    std::size_t max_response_bytes
                ):
                    service_name_(service_name),
                    max_clients_(max_clients),
                    max_request_bytes_(max_request_bytes),
                    max_response_bytes_(max_response_bytes)
                {
                    if (max_clients_ == 0U)
                    {
                        throw std::invalid_argument(
                            "comm::ipc::ServiceServer: max_clients must be at least 1"
                        );
                    }
                    if (backlog == 0U)
                    {
                        throw std::invalid_argument(
                            "comm::ipc::ServiceServer: backlog must be at least 1"
                        );
                    }

                    struct sockaddr_un addr {};
                    socklen_t addr_len = 0;
                    buildAbstractServiceAddress(service_name, addr, addr_len);

                    service_scoped_fd_t listen_guard(
                        ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0)
                    );
                    if (listen_guard.get() < 0) // GCOVR_EXCL_BR_LINE
                    {
                        // GCOVR_EXCL_START
                        throw std::system_error(
                            errno,
                            std::generic_category(),
                            "comm::ipc::ServiceServer: socket() failed"
                        );
                        // GCOVR_EXCL_STOP
                    }

                    configureServiceSocketBuffers(
                        listen_guard.get(),
                        max_response_bytes_,
                        max_request_bytes_
                    );

                    if (::bind(
                            listen_guard.get(),
                            reinterpret_cast<const struct sockaddr*>(&addr),
                            addr_len
                        )
                        < 0)
                    {
                        throw std::system_error(
                            errno,
                            std::generic_category(),
                            "comm::ipc::ServiceServer: bind() failed"
                        );
                    }

                    const int listen_backlog = static_cast<int>(std::min<std::size_t>(
                        backlog,
                        static_cast<std::size_t>(std::numeric_limits<int>::max())
                    ));
                    if (::listen(listen_guard.get(), listen_backlog) < 0) // GCOVR_EXCL_BR_LINE
                    {
                        // GCOVR_EXCL_START
                        throw std::system_error(
                            errno,
                            std::generic_category(),
                            "comm::ipc::ServiceServer: listen() failed"
                        );
                        // GCOVR_EXCL_STOP
                    }

                    service_scoped_fd_t epoll_guard(::epoll_create1(EPOLL_CLOEXEC));
                    if (epoll_guard.get() < 0) // GCOVR_EXCL_BR_LINE
                    {
                        // GCOVR_EXCL_START
                        throw std::system_error(
                            errno,
                            std::generic_category(),
                            "comm::ipc::ServiceServer: epoll_create1() failed"
                        );
                        // GCOVR_EXCL_STOP
                    }

                    struct epoll_event ev {};
                    ev.events = EPOLLIN;
                    ev.data.fd = listen_guard.get();
                    if (::epoll_ctl(epoll_guard.get(), EPOLL_CTL_ADD, listen_guard.get(), &ev)
                        < 0) // GCOVR_EXCL_BR_LINE
                    {
                        // GCOVR_EXCL_START
                        throw std::system_error(
                            errno,
                            std::generic_category(),
                            "comm::ipc::ServiceServer: epoll_ctl(ADD listen_fd) failed"
                        );
                        // GCOVR_EXCL_STOP
                    }

                    clients_.reserve(max_clients_);
                    epoll_events_.resize(max_clients_ + 1U);
                    listen_fd_ = listen_guard.release();
                    epoll_fd_ = epoll_guard.release();
                    running_ = true;
                }

                ~service_server_transport_t() noexcept
                {
                    stop();
                }

                service_server_transport_t(const service_server_transport_t&) = delete;
                service_server_transport_t& operator=(const service_server_transport_t&) = delete;

                void stop() noexcept
                {
                    for (const client_slot_t& client: clients_)
                    {
                        if (client.fd >= 0) // GCOVR_EXCL_BR_LINE
                        {
                            ::close(client.fd);
                        }
                    }
                    clients_.clear();
                    if (listen_fd_ >= 0)
                    {
                        ::close(listen_fd_);
                        listen_fd_ = -1;
                    }
                    if (epoll_fd_ >= 0)
                    {
                        ::close(epoll_fd_);
                        epoll_fd_ = -1;
                    }
                    running_ = false;
                }

                [[nodiscard]] int getWaitFD() const noexcept
                {
                    return running_ ? epoll_fd_ : -1;
                }

                [[nodiscard]] bool isRunning() const noexcept
                {
                    return running_;
                }

                [[nodiscard]] std::string_view getServiceName() const noexcept
                {
                    return service_name_;
                }

                [[nodiscard]] std::size_t getConnectedClientCount() const noexcept
                {
                    return clients_.size();
                }

                [[nodiscard]] std::uint64_t getRequestCount() const noexcept
                {
                    return request_count_;
                }

                [[nodiscard]] std::uint64_t getResponseCount() const noexcept
                {
                    return response_count_;
                }

                [[nodiscard]] std::uint64_t getErrorCount() const noexcept
                {
                    return error_count_;
                }

                [[nodiscard]] ServicePeerInfo findClientPeer(int client_fd) const noexcept
                {
                    for (const client_slot_t& slot: clients_)
                    {
                        if (slot.fd == client_fd)
                        {
                            return slot.peer;
                        }
                    }
                    return ServicePeerInfo {}; // GCOVR_EXCL_LINE
                }

                [[nodiscard]] server_read_outcome_t sendOrQueueReply(
                    int client_fd,
                    service_frame_kind_t kind,
                    ServiceError error,
                    std::uint64_t request_id,
                    std::uint64_t contract_hash,
                    const void* payload_ptr,
                    std::size_t payload_size,
                    bool is_success
                ) noexcept
                {
                    client_slot_t* slot = findClientSlot(client_fd);
                    if (slot == nullptr)
                    {
                        return server_read_outcome_t::Disconnected;
                    }

                    if (slot->pending_replies.empty())
                    {
                        int send_err = 0;
                        const ssize_t sent = sendServiceFrame(
                            client_fd,
                            kind,
                            error,
                            request_id,
                            contract_hash,
                            payload_ptr,
                            payload_size,
                            send_err
                        );
                        if (sent >= 0)
                        {
                            if (is_success)
                            {
                                ++response_count_;
                            }
                            return server_read_outcome_t::Processed;
                        }
                        if (is_success && send_err == EMSGSIZE)
                        {
                            return failRequest(
                                client_fd,
                                request_id,
                                contract_hash,
                                ServiceError::PayloadTooLarge,
                                "response exceeds socket datagram limit"
                            );
                        }
                        if (send_err != EAGAIN && send_err != EWOULDBLOCK)
                        {
                            if (is_success)
                            {
                                ++error_count_;
                            }
                            return isPeerDisconnectErrno(send_err)
                                ? server_read_outcome_t::Disconnected
                                : server_read_outcome_t::Processed;
                        }
                    }

                    if (slot->pending_replies.size() >= kMaxPendingRepliesPerClient)
                    {
                        if (is_success)
                        {
                            ++error_count_;
                        }
                        return server_read_outcome_t::Processed;
                    }

                    try
                    {
                        pending_reply_t entry {};
                        entry.kind = kind;
                        entry.error = error;
                        entry.request_id = request_id;
                        entry.contract_hash = contract_hash;
                        entry.is_success = is_success;
                        if (payload_size > 0U && payload_ptr != nullptr)
                        {
                            const auto* src = static_cast<const std::byte*>(payload_ptr);
                            entry.payload.assign(src, src + payload_size);
                        }
                        slot->pending_replies.push_back(std::move(entry));
                    } catch (...)
                    {
                        if (is_success)
                        {
                            ++error_count_;
                        }
                        return server_read_outcome_t::Processed;
                    }

                    updateClientEpoll(*slot);
                    return server_read_outcome_t::Processed;
                }

                [[nodiscard]] bool sendErrorReply(
                    int client_fd,
                    std::uint64_t request_id,
                    std::uint64_t contract_hash,
                    ServiceError error,
                    std::string_view message
                ) noexcept
                {
                    const std::size_t msg_len = std::min(message.size(), kServiceErrorPayloadCap);
                    return sendOrQueueReply(
                               client_fd,
                               service_frame_kind_t::ErrorResponse,
                               error,
                               request_id,
                               contract_hash,
                               message.data(),
                               msg_len,
                               false
                           )
                        != server_read_outcome_t::Disconnected;
                }

                [[nodiscard]] server_read_outcome_t failRequest(
                    int client_fd,
                    std::uint64_t request_id,
                    std::uint64_t contract_hash,
                    ServiceError error,
                    std::string_view message
                ) noexcept
                {
                    ++error_count_;
                    return sendErrorReply(client_fd, request_id, contract_hash, error, message)
                        ? server_read_outcome_t::Processed
                        : server_read_outcome_t::Disconnected;
                }

                [[nodiscard]] server_read_outcome_t finishSuccessPayload(
                    int client_fd,
                    std::uint64_t request_id,
                    std::uint64_t contract_hash,
                    const void* payload_ptr,
                    std::size_t payload_size
                ) noexcept
                {
                    return sendOrQueueReply(
                        client_fd,
                        service_frame_kind_t::Response,
                        ServiceError::None,
                        request_id,
                        contract_hash,
                        payload_ptr,
                        payload_size,
                        true
                    );
                }

                [[nodiscard]] received_request_t receiveAndValidateRequest(
                    int client_fd,
                    void* payload_buf,
                    std::size_t payload_buf_len,
                    std::uint64_t expected_contract_hash,
                    std::size_t exact_pod_size
                ) noexcept
                {
                    received_request_t out {};
                    int msg_flags = 0;
                    int recv_err = 0;

                    struct iovec iov[2];
                    iov[0].iov_base = &out.hdr;
                    iov[0].iov_len = sizeof(out.hdr);
                    iov[1].iov_base = payload_buf;
                    iov[1].iov_len = payload_buf_len;

                    const ssize_t n = recvSeqpacketIov(client_fd, iov, 2U, msg_flags, recv_err);
                    if (n < 0)
                    {
                        out.outcome = (recv_err == EAGAIN || recv_err == EWOULDBLOCK)
                            ? server_read_outcome_t::WouldBlock
                            : server_read_outcome_t::Disconnected;
                        return out;
                    }
                    if (n == 0)
                    {
                        out.outcome = server_read_outcome_t::PeerEof;
                        return out;
                    }

                    ++request_count_;

                    if (static_cast<std::size_t>(n) < sizeof(out.hdr))
                    {
                        ++error_count_;
                        out.outcome = server_read_outcome_t::Disconnected;
                        return out;
                    }

                    const ServiceError hdr_err =
                        validateRequestHeader(out.hdr, expected_contract_hash);
                    if (hdr_err != ServiceError::None)
                    {
                        out.outcome = failRequest(
                            client_fd,
                            out.hdr.request_id,
                            expected_contract_hash,
                            hdr_err,
                            hdr_err == ServiceError::ContractMismatch
                                ? "service contract hash mismatch"
                                : "invalid service request header"
                        );
                        return out;
                    }

                    if ((msg_flags & MSG_TRUNC) != 0 || out.hdr.payload_size > max_request_bytes_)
                    {
                        out.outcome = failRequest(
                            client_fd,
                            out.hdr.request_id,
                            expected_contract_hash,
                            ServiceError::PayloadTooLarge,
                            "request payload exceeds server limit"
                        );
                        return out;
                    }

                    const std::size_t recvd_payload =
                        static_cast<std::size_t>(n) - sizeof(out.hdr);
                    if (recvd_payload != static_cast<std::size_t>(out.hdr.payload_size)
                        || (exact_pod_size > 0U && recvd_payload != exact_pod_size))
                    {
                        out.outcome = failRequest(
                            client_fd,
                            out.hdr.request_id,
                            expected_contract_hash,
                            ServiceError::DeserializeError,
                            "request payload size mismatch"
                        );
                        return out;
                    }

                    out.payload_bytes = recvd_payload;
                    out.outcome = server_read_outcome_t::Ready;
                    return out;
                }

                std::size_t processLoop(
                    std::size_t max_batch,
                    const osal::MonotonicTimePoint* deadline,
                    client_dispatch_fn_t dispatch_fn,
                    void* ctx
                ) noexcept
                {
                    std::size_t processed = 0U;
                    while (running_ && processed < max_batch)
                    {
                        const int nfds = ::epoll_wait(
                            epoll_fd_,
                            epoll_events_.data(),
                            static_cast<int>(epoll_events_.size()),
                            0
                        );
                        if (nfds < 0) // GCOVR_EXCL_BR_LINE
                        {
                            // GCOVR_EXCL_START
                            if (errno == EINTR)
                            {
                                continue;
                            }
                            break;
                            // GCOVR_EXCL_STOP
                        }

                        if (nfds == 0)
                        {
                            if (deadline == nullptr || processed > 0U)
                            {
                                break;
                            }
                            if (pollServiceReadableUntil(epoll_fd_, *deadline) <= 0)
                            {
                                break;
                            }
                            continue;
                        }

                        bool accepted_any = false;
                        bool progressed = false;
                        for (int i = 0; i < nfds && running_; ++i)
                        {
                            const int fd = epoll_events_[static_cast<std::size_t>(i)].data.fd;
                            const std::uint32_t ev_mask =
                                epoll_events_[static_cast<std::size_t>(i)].events;

                            if (fd == listen_fd_)
                            {
                                if (acceptPendingClients() > 0U)
                                {
                                    accepted_any = true;
                                }
                                continue;
                            }

                            if ((ev_mask & EPOLLERR) != 0U)
                            {
                                removeClient(fd);
                                continue;
                            }

                            client_slot_t* slot = findClientSlot(fd);
                            if (slot == nullptr)
                            {
                                continue;
                            }

                            if (!slot->pending_replies.empty())
                            {
                                bool flushed_any = false;
                                if (!flushPendingReplies(*slot, flushed_any))
                                {
                                    removeClient(fd);
                                    continue;
                                }
                                if (flushed_any)
                                {
                                    progressed = true;
                                }
                            }

                            bool disconnected = false;
                            while (running_ && processed < max_batch && !slot->eof_reached
                                   && slot->pending_replies.size() < kMaxPendingRepliesPerClient)
                            {
                                const server_read_outcome_t outcome = dispatch_fn(ctx, fd);
                                if (outcome == server_read_outcome_t::Processed)
                                {
                                    ++processed;
                                    progressed = true;
                                    slot = findClientSlot(fd);
                                    if (slot == nullptr)
                                    {
                                        disconnected = true;
                                        break;
                                    }
                                }
                                else if (outcome == server_read_outcome_t::PeerEof)
                                {
                                    slot->eof_reached = true;
                                    updateClientEpoll(*slot);
                                    break;
                                }
                                else if (outcome == server_read_outcome_t::Disconnected)
                                {
                                    removeClient(fd);
                                    disconnected = true;
                                    break;
                                }
                                else
                                {
                                    break;
                                }
                            }

                            if (running_ && !disconnected)
                            {
                                slot = findClientSlot(fd);
                                if (slot != nullptr)
                                {
                                    const bool peer_gone = (ev_mask & EPOLLHUP) != 0U;
                                    if ((slot->eof_reached && slot->pending_replies.empty())
                                        || (peer_gone && slot->eof_reached))
                                    {
                                        removeClient(fd);
                                    }
                                }
                            }
                        }

                        if (processed >= max_batch)
                        {
                            break;
                        }
                        if (accepted_any || progressed)
                        {
                            continue;
                        }
                        if (deadline == nullptr)
                        {
                            break;
                        }
                        const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
                        if (now >= *deadline) // GCOVR_EXCL_BR_LINE
                        {
                            break;
                        }
                        if (nfds > 0)
                        {
                            const osal::Duration remaining = *deadline - now;
                            osal::sleepFor(
                                std::min(osal::Duration::fromMilliseconds(1), remaining)
                            );
                        }
                    }
                    return processed;
                }

            private:
                std::size_t acceptPendingClients() noexcept
                {
                    std::size_t accepted = 0U;
                    for (;;)
                    {
                        const int client_fd =
                            ::accept4(listen_fd_, nullptr, nullptr, SOCK_NONBLOCK | SOCK_CLOEXEC);
                        if (client_fd < 0)
                        {
                            if (errno == EINTR) // GCOVR_EXCL_BR_LINE
                            {
                                continue; // GCOVR_EXCL_LINE
                            }
                            break;
                        }

                        if (clients_.size() >= max_clients_)
                        {
                            ::close(client_fd);
                            continue;
                        }

                        configureServiceSocketBuffers(
                            client_fd,
                            max_response_bytes_,
                            max_request_bytes_
                        );

                        ServicePeerInfo peer {};
#if defined(SO_PEERCRED)
                        struct ucred cred {};
                        socklen_t cred_len = sizeof(cred);
                        if (::getsockopt(client_fd, SOL_SOCKET, SO_PEERCRED, &cred, &cred_len) == 0
                            && cred_len == sizeof(cred)) // GCOVR_EXCL_BR_LINE
                        {
                            peer.pid = cred.pid;
                            peer.uid = cred.uid;
                            peer.gid = cred.gid;
                        }
#endif

                        struct epoll_event ev {};
                        ev.events = EPOLLIN | EPOLLRDHUP;
                        ev.data.fd = client_fd;
                        if (::epoll_ctl(epoll_fd_, EPOLL_CTL_ADD, client_fd, &ev)
                            < 0) // GCOVR_EXCL_BR_LINE
                        {
                            // GCOVR_EXCL_START
                            ::close(client_fd);
                            continue;
                            // GCOVR_EXCL_STOP
                        }

                        client_slot_t slot {};
                        slot.fd = client_fd;
                        slot.peer = peer;
                        clients_.push_back(std::move(slot));
                        ++accepted;
                    }
                    return accepted;
                }

                [[nodiscard]] client_slot_t* findClientSlot(int client_fd) noexcept
                {
                    for (client_slot_t& slot: clients_)
                    {
                        if (slot.fd == client_fd)
                        {
                            return &slot;
                        }
                    }
                    return nullptr;
                }

                void updateClientEpoll(client_slot_t& slot) noexcept
                {
                    if (epoll_fd_ < 0 || slot.fd < 0)
                    {
                        return;
                    }
                    std::uint32_t desired = 0U;
                    if (!slot.eof_reached
                        && slot.pending_replies.size() < kMaxPendingRepliesPerClient)
                    {
                        desired |= (EPOLLIN | EPOLLRDHUP);
                    }
                    if (!slot.pending_replies.empty())
                    {
                        desired |= EPOLLOUT;
                    }
                    if (desired == slot.registered_events)
                    {
                        return;
                    }
                    struct epoll_event ev {};
                    ev.events = desired;
                    ev.data.fd = slot.fd;
                    if (::epoll_ctl(epoll_fd_, EPOLL_CTL_MOD, slot.fd, &ev) == 0)
                    {
                        slot.registered_events = desired;
                    }
                }

                [[nodiscard]] bool
                flushPendingReplies(client_slot_t& slot, bool& out_flushed_any) noexcept
                {
                    out_flushed_any = false;
                    while (!slot.pending_replies.empty())
                    {
                        pending_reply_t& front = slot.pending_replies.front();
                        int send_err = 0;
                        const ssize_t sent = sendServiceFrame(
                            slot.fd,
                            front.kind,
                            front.error,
                            front.request_id,
                            front.contract_hash,
                            front.payload.empty() ? nullptr : front.payload.data(),
                            front.payload.size(),
                            send_err
                        );
                        if (sent >= 0)
                        {
                            if (front.is_success)
                            {
                                ++response_count_;
                            }
                            slot.pending_replies.pop_front();
                            out_flushed_any = true;
                            continue;
                        }
                        if (send_err == EAGAIN || send_err == EWOULDBLOCK)
                        {
                            break;
                        }
                        ++error_count_;
                        if (isPeerDisconnectErrno(send_err))
                        {
                            return false;
                        }
                        if (front.is_success && send_err == EMSGSIZE)
                        {
                            constexpr std::string_view kErrMsg =
                                "response payload exceeds socket limit";
                            front.kind = service_frame_kind_t::ErrorResponse;
                            front.error = ServiceError::PayloadTooLarge;
                            front.is_success = false;
                            front.payload.resize(kErrMsg.size());
                            std::memcpy(front.payload.data(), kErrMsg.data(), kErrMsg.size());
                            continue;
                        }
                        slot.pending_replies.pop_front();
                    }
                    updateClientEpoll(slot);
                    return true;
                }

                void removeClient(int client_fd) noexcept
                {
                    if (epoll_fd_ >= 0) // GCOVR_EXCL_BR_LINE
                    {
                        (void)::epoll_ctl(epoll_fd_, EPOLL_CTL_DEL, client_fd, nullptr);
                    }
                    for (std::size_t i = 0U; i < clients_.size(); ++i)
                    {
                        if (clients_[i].fd == client_fd)
                        {
                            ::close(clients_[i].fd);
                            if (i + 1U < clients_.size())
                            {
                                clients_[i] = std::move(clients_.back());
                            }
                            clients_.pop_back();
                            return;
                        }
                    }
                }

                std::string service_name_ {};
                std::size_t max_clients_ { 16U };
                std::size_t max_request_bytes_ { 0U };
                std::size_t max_response_bytes_ { 0U };
                int listen_fd_ { -1 };
                int epoll_fd_ { -1 };
                bool running_ { false };
                std::vector<client_slot_t> clients_ {};
                std::vector<struct epoll_event> epoll_events_ {};
                std::uint64_t request_count_ { 0ULL };
                std::uint64_t response_count_ { 0ULL };
                std::uint64_t error_count_ { 0ULL };
            };

            enum class client_frame_status_t : std::uint8_t {
                WouldBlock = 0U,
                Disconnected = 1U,
                Ignore = 2U,
                ReadyResponse = 3U,
                ErrorReply = 4U,
            };

            struct client_parsed_reply_t {
                client_frame_status_t status { client_frame_status_t::WouldBlock };
                std::uint64_t request_id { 0ULL };
                ServiceError error { ServiceError::None };
                std::size_t payload_bytes { 0U };
                std::array<char, kServiceErrorPayloadCap> err_buf {};
                std::size_t err_len { 0U };
            };

            class service_client_socket_t {
            public:
                service_client_socket_t(
                    std::size_t max_response_bytes,
                    std::uint64_t contract_hash
                ) noexcept:
                    max_response_bytes_(max_response_bytes),
                    contract_hash_(contract_hash)
                {}

                ~service_client_socket_t() noexcept
                {
                    closeSocketOnly();
                }

                service_client_socket_t(const service_client_socket_t&) = delete;
                service_client_socket_t& operator=(const service_client_socket_t&) = delete;

                void closeSocketOnly() noexcept
                {
                    if (sock_fd_ >= 0)
                    {
                        ::close(sock_fd_);
                        sock_fd_ = -1;
                    }
                }

                [[nodiscard]] bool probeSocketAlive() const noexcept
                {
                    char probe = '\0';
                    ssize_t n = -1;
                    do
                    {
                        n = ::recv(sock_fd_, &probe, 1U, MSG_PEEK | MSG_DONTWAIT);
                    } while (n < 0 && errno == EINTR); // GCOVR_EXCL_BR_LINE
                    if (n > 0)
                    {
                        return true;
                    }
                    return n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK);
                }

                [[nodiscard]] bool connectSocket(
                    const struct sockaddr_un& addr,
                    socklen_t addr_len,
                    std::size_t max_request_bytes
                ) noexcept
                {
                    closeSocketOnly();
                    service_scoped_fd_t fd_guard(
                        ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_NONBLOCK | SOCK_CLOEXEC, 0)
                    );
                    if (fd_guard.get() < 0) // GCOVR_EXCL_BR_LINE
                    {
                        return false; // GCOVR_EXCL_LINE
                    }
                    configureServiceSocketBuffers(
                        fd_guard.get(),
                        max_request_bytes,
                        max_response_bytes_
                    );
                    int rc = -1;
                    do
                    {
                        rc = ::connect(
                            fd_guard.get(),
                            reinterpret_cast<const struct sockaddr*>(&addr),
                            addr_len
                        );
                    } while (rc < 0 && errno == EINTR); // GCOVR_EXCL_BR_LINE
                    if (rc == 0)
                    {
                        sock_fd_ = fd_guard.release();
                        return true;
                    }
                    return false;
                }

                [[nodiscard]] ServiceError sendRequestPayload(
                    std::uint64_t request_id,
                    const void* payload_ptr,
                    std::size_t payload_size,
                    const struct sockaddr_un& addr,
                    socklen_t addr_len,
                    std::size_t max_request_bytes,
                    bool auto_connect,
                    bool& failed_connection
                ) noexcept
                {
                    failed_connection = false;
                    int send_err = 0;
                    ssize_t sent = sendServiceFrame(
                        sock_fd_,
                        service_frame_kind_t::Request,
                        ServiceError::None,
                        request_id,
                        contract_hash_,
                        payload_ptr,
                        payload_size,
                        send_err
                    );
                    if (sent < 0 && isPeerDisconnectErrno(send_err) && auto_connect
                        && in_flight_count_ == 0U)
                    {
                        if (!connectSocket(addr, addr_len, max_request_bytes))
                        {
                            failed_connection = true;
                            return ServiceError::NoServer;
                        }
                        sent = sendServiceFrame(
                            sock_fd_,
                            service_frame_kind_t::Request,
                            ServiceError::None,
                            request_id,
                            contract_hash_,
                            payload_ptr,
                            payload_size,
                            send_err
                        );
                    }

                    if (sent >= 0)
                    {
                        return ServiceError::None;
                    }
                    if (send_err == EMSGSIZE)
                    {
                        return ServiceError::PayloadTooLarge;
                    }
                    if (send_err == EAGAIN || send_err == EWOULDBLOCK)
                    {
                        return ServiceError::QueueFull;
                    }
                    failed_connection = true;
                    return ServiceError::Transport;
                }

                [[nodiscard]] client_parsed_reply_t receiveReplyFrame(
                    void* payload_buf,
                    std::size_t payload_buf_len,
                    std::size_t exact_pod_size
                ) noexcept
                {
                    client_parsed_reply_t out {};
                    service_frame_header_t hdr {};
                    std::array<char, kServiceErrorPayloadCap> err_tail {};
                    int msg_flags = 0;
                    int recv_err = 0;

                    struct iovec iov[3];
                    iov[0].iov_base = &hdr;
                    iov[0].iov_len = sizeof(hdr);
                    iov[1].iov_base = payload_buf;
                    iov[1].iov_len = payload_buf_len;
                    std::size_t iov_count = 2U;
                    if (payload_buf_len < kServiceErrorPayloadCap)
                    {
                        iov[2].iov_base = err_tail.data();
                        iov[2].iov_len = kServiceErrorPayloadCap - payload_buf_len;
                        iov_count = 3U;
                    }

                    const ssize_t n =
                        recvSeqpacketIov(sock_fd_, iov, iov_count, msg_flags, recv_err);
                    if (n < 0)
                    {
                        out.status = (recv_err == EAGAIN || recv_err == EWOULDBLOCK)
                            ? client_frame_status_t::WouldBlock
                            : client_frame_status_t::Disconnected;
                        return out;
                    }
                    if (n == 0)
                    {
                        out.status = client_frame_status_t::Disconnected;
                        return out;
                    }

                    if (static_cast<std::size_t>(n) < sizeof(hdr)
                        || hdr.magic != kServiceFrameMagic || hdr.version != kServiceFrameVersion)
                    {
                        out.status = client_frame_status_t::Ignore;
                        return out;
                    }

                    out.request_id = hdr.request_id;
                    const std::size_t recvd_payload = static_cast<std::size_t>(n) - sizeof(hdr);

                    if (hdr.kind == static_cast<std::uint8_t>(service_frame_kind_t::ErrorResponse))
                    {
                        const std::size_t msg_len = std::min(
                            { recvd_payload,
                              static_cast<std::size_t>(hdr.payload_size),
                              kServiceErrorPayloadCap }
                        );
                        const std::size_t first_part = std::min(msg_len, payload_buf_len);
                        if (first_part > 0U)
                        {
                            std::memcpy(out.err_buf.data(), payload_buf, first_part);
                        }
                        if (msg_len > first_part)
                        {
                            std::memcpy(
                                out.err_buf.data() + first_part,
                                err_tail.data(),
                                msg_len - first_part
                            );
                        }
                        out.err_len = msg_len;
                        out.error = normalizeWireServiceError(hdr.error);
                        out.status = client_frame_status_t::ErrorReply;
                        return out;
                    }

                    auto makeErr = [&](ServiceError err, std::string_view msg) {
                        out.error = err;
                        out.err_len = std::min(msg.size(), kServiceErrorPayloadCap);
                        std::memcpy(out.err_buf.data(), msg.data(), out.err_len);
                        out.status = client_frame_status_t::ErrorReply;
                        return out;
                    };

                    if (hdr.kind != static_cast<std::uint8_t>(service_frame_kind_t::Response))
                    {
                        return makeErr(
                            ServiceError::DeserializeError,
                            "unexpected service frame kind"
                        );
                    }
                    if (hdr.contract_hash != contract_hash_)
                    {
                        return makeErr(
                            ServiceError::ContractMismatch,
                            "response contract hash mismatch"
                        );
                    }
                    if ((msg_flags & MSG_TRUNC) != 0 || hdr.payload_size > max_response_bytes_)
                    {
                        return makeErr(
                            ServiceError::PayloadTooLarge,
                            "response payload exceeds client limit"
                        );
                    }
                    if (recvd_payload != static_cast<std::size_t>(hdr.payload_size)
                        || (exact_pod_size > 0U && recvd_payload != exact_pod_size))
                    {
                        return makeErr(
                            ServiceError::DeserializeError,
                            "response payload size mismatch"
                        );
                    }

                    out.payload_bytes = recvd_payload;
                    out.status = client_frame_status_t::ReadyResponse;
                    return out;
                }

                int sock_fd_ { -1 };
                std::size_t max_response_bytes_ { 0U };
                std::uint64_t contract_hash_ { 0ULL };
                std::size_t in_flight_count_ { 0U };
            };

            struct service_retry_schedule_t {
                osal::MonotonicTimePoint deadline {};
                osal::Duration backoff {};
                osal::Duration max_backoff {};
                osal::Duration attempt_timeout_cap {};
                std::uint64_t total_attempts { 1ULL };
                std::uint64_t attempt { 0ULL };

                service_retry_schedule_t(
                    osal::Duration total_timeout,
                    const RetryConfig& retry
                ) noexcept:
                    deadline(osal::MonotonicTimePoint::now() + total_timeout),
                    backoff(
                        retry.initial_backoff > osal::Duration::zero() ? retry.initial_backoff
                                                                       : osal::Duration::zero()
                    ),
                    max_backoff(retry.max_backoff >= backoff ? retry.max_backoff : backoff),
                    attempt_timeout_cap(
                        retry.attempt_timeout > osal::Duration::zero() ? retry.attempt_timeout
                                                                       : osal::Duration::zero()
                    ),
                    total_attempts(static_cast<std::uint64_t>(retry.max_retries) + 1ULL)
                {}

                [[nodiscard]] std::optional<osal::Duration> nextAttemptTimeout() noexcept
                {
                    if (attempt >= total_attempts)
                    {
                        return std::nullopt;
                    }
                    const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
                    if (now >= deadline)
                    {
                        return std::nullopt;
                    }
                    const osal::Duration remaining = deadline - now;
                    ++attempt;
                    if (attempt_timeout_cap > osal::Duration::zero()
                        && attempt_timeout_cap < remaining)
                    {
                        return attempt_timeout_cap;
                    }
                    return remaining;
                }

                bool sleepBeforeNextRetry() noexcept
                {
                    if (attempt >= total_attempts)
                    {
                        return false;
                    }
                    const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
                    if (now >= deadline)
                    {
                        return false;
                    }
                    const osal::Duration sleep_dur = std::min(backoff, deadline - now);
                    if (sleep_dur > osal::Duration::zero())
                    {
                        osal::sleepFor(sleep_dur);
                    }
                    if (backoff > osal::Duration::zero())
                    {
                        backoff = (max_backoff - backoff <= backoff) ? max_backoff
                                                                     : (backoff + backoff);
                    }
                    return true;
                }
            };

            template<typename PayloadT, bool Serialized>
            struct service_recv_buffer_t {
                alignas(PayloadT) std::array<std::byte, Serialized ? 1U : sizeof(PayloadT)>
                    raw_pod {};
                void* ptr { nullptr };
                std::size_t len { 0U };
                std::size_t exact_pod { 0U };

                explicit service_recv_buffer_t(service_aligned_buffer_t& aligned_buf) noexcept
                {
                    if constexpr (Serialized)
                    {
                        ptr = aligned_buf.data();
                        len = aligned_buf.size();
                    }
                    else
                    {
                        ptr = raw_pod.data();
                        len = raw_pod.size();
                        exact_pod = sizeof(PayloadT);
                    }
                }
            };

            template<ServicePayloadCpt RespT>
            struct service_client_state_t: service_client_socket_t {
                static constexpr bool kSerializedResponse =
                    comm::details::TopicContract<RespT>::kSerializedMode;

                struct pending_slot_t {
                    bool occupied { false };
                    bool completed { false };
                    std::uint64_t request_id { 0ULL };
                    std::optional<ServiceResult<RespT>> result {};
                };

                service_client_state_t(
                    std::size_t max_in_flight,
                    std::size_t max_response_bytes,
                    std::uint64_t contract_hash
                ):
                    service_client_socket_t(max_response_bytes, contract_hash),
                    in_flight_(max_in_flight)
                {
                    if constexpr (kSerializedResponse)
                    {
                        const std::size_t buf_size = std::max(
                            max_response_bytes_,
                            utils::alignUp(kServiceErrorPayloadCap, layout::kCacheLineSize)
                        );
                        resp_buf_ = service_aligned_buffer_t(buf_size);
                    }
                }

                void closeSocketAndFailInFlight(std::string_view reason) noexcept
                {
                    closeSocketOnly();
                    for (pending_slot_t& slot: in_flight_)
                    {
                        if (slot.occupied && !slot.completed)
                        {
                            slot.result.emplace(
                                ServiceResult<RespT>::fail(ServiceError::Transport, reason)
                            );
                            slot.completed = true;
                        }
                    }
                }

                [[nodiscard]] bool checkConnection() noexcept
                {
                    if (sock_fd_ < 0)
                    {
                        return false;
                    }
                    if (probeSocketAlive())
                    {
                        return true;
                    }
                    closeSocketAndFailInFlight("server disconnected");
                    return false;
                }

                [[nodiscard]] std::optional<std::size_t> findFreeSlot() const noexcept
                {
                    for (std::size_t i = 0U; i < in_flight_.size(); ++i)
                    {
                        if (!in_flight_[i].occupied)
                        {
                            return i;
                        }
                    }
                    return std::nullopt;
                }

                [[nodiscard]] pending_slot_t* findSlotByRequestID(std::uint64_t request_id) noexcept
                {
                    for (pending_slot_t& slot: in_flight_)
                    {
                        if (slot.occupied && slot.request_id == request_id)
                        {
                            return &slot;
                        }
                    }
                    return nullptr;
                }

                void occupySlot(std::size_t index, std::uint64_t request_id) noexcept
                {
                    pending_slot_t& slot = in_flight_[index];
                    slot.occupied = true;
                    slot.completed = false;
                    slot.request_id = request_id;
                    slot.result.reset();
                    ++in_flight_count_;
                }

                void releaseSlot(std::size_t index, std::uint64_t request_id) noexcept
                {
                    pending_slot_t& slot = in_flight_[index];
                    if (slot.occupied && slot.request_id == request_id) // GCOVR_EXCL_BR_LINE
                    {
                        slot.occupied = false;
                        slot.completed = false;
                        slot.request_id = 0ULL;
                        slot.result.reset();
                        --in_flight_count_;
                    }
                }

                void drainAvailable() noexcept
                {
                    while (sock_fd_ >= 0)
                    {
                        service_recv_buffer_t<RespT, kSerializedResponse> recv_buf(resp_buf_);
                        const client_parsed_reply_t reply =
                            receiveReplyFrame(recv_buf.ptr, recv_buf.len, recv_buf.exact_pod);
                        if (reply.status == client_frame_status_t::WouldBlock)
                        {
                            return;
                        }
                        if (reply.status == client_frame_status_t::Disconnected)
                        {
                            closeSocketAndFailInFlight("server disconnected");
                            return;
                        }
                        if (reply.status == client_frame_status_t::Ignore)
                        {
                            continue;
                        }

                        pending_slot_t* slot = findSlotByRequestID(reply.request_id);
                        if (slot == nullptr || slot->completed)
                        {
                            continue;
                        }

                        if (reply.status == client_frame_status_t::ErrorReply)
                        {
                            slot->result.emplace(ServiceResult<RespT>::fail(
                                reply.error,
                                std::string_view(reply.err_buf.data(), reply.err_len)
                            ));
                            slot->completed = true;
                            continue;
                        }

                        if constexpr (kSerializedResponse)
                        {
                            RespT resp_val {};
                            const bool decoded = Serializer<RespT>::deserialize(
                                std::span<const std::byte>(resp_buf_.data(), reply.payload_bytes),
                                resp_val
                            );
                            if (!decoded)
                            {
                                slot->result.emplace(ServiceResult<RespT>::fail(
                                    ServiceError::DeserializeError,
                                    "response deserialization failed"
                                ));
                                slot->completed = true;
                                continue;
                            }
                            slot->result.emplace(ServiceResult<RespT>::ok(std::move(resp_val)));
                        }
                        else
                        {
                            slot->result.emplace(
                                ServiceResult<RespT>::ok(std::bit_cast<RespT>(recv_buf.raw_pod))
                            );
                        }
                        slot->completed = true;
                    }
                }

                std::vector<pending_slot_t> in_flight_ {};
                service_aligned_buffer_t resp_buf_ {};
            };
        } // namespace details

        inline constexpr std::string_view toString(ServiceError error) noexcept
        {
            switch (error)
            {
                case ServiceError::None:
                    return "None";
                case ServiceError::Timeout:
                    return "Timeout";
                case ServiceError::NoServer:
                    return "NoServer";
                case ServiceError::ServiceFailed:
                    return "ServiceFailed";
                case ServiceError::ContractMismatch:
                    return "ContractMismatch";
                case ServiceError::PayloadTooLarge:
                    return "PayloadTooLarge";
                case ServiceError::SerializeError:
                    return "SerializeError";
                case ServiceError::DeserializeError:
                    return "DeserializeError";
                case ServiceError::Transport:
                    return "Transport";
                case ServiceError::QueueFull:
                    return "QueueFull";
                case ServiceError::InvalidState:
                    return "InvalidState";
            }
            return "Unknown";
        }

        inline constexpr bool isTransientServiceError(ServiceError error) noexcept
        {
            return error == ServiceError::Timeout || error == ServiceError::NoServer
                || error == ServiceError::Transport;
        }

        template<typename T>
        constexpr bool ServiceResult<T>::ok() const noexcept
        {
            return error == ServiceError::None && value.has_value();
        }

        template<typename T>
        constexpr ServiceResult<T>::operator bool() const noexcept
        {
            return ok();
        }

        template<typename T>
        std::string_view ServiceResult<T>::message() const noexcept
        {
            return std::string_view(message_buf.data(), message_len);
        }

        template<typename T>
        ServiceResult<T>
        ServiceResult<T>::ok(T val) noexcept(std::is_nothrow_move_constructible_v<T>)
        {
            ServiceResult<T> res {};
            res.error = ServiceError::None;
            res.value.emplace(std::move(val));
            return res;
        }

        template<typename T>
        ServiceResult<T> ServiceResult<T>::fail(ServiceError err, std::string_view msg) noexcept
        {
            ServiceResult<T> res {};
            res.error = (err == ServiceError::None) ? ServiceError::ServiceFailed : err;
            const std::size_t len = msg.size() < kMaxMessageLen ? msg.size() : kMaxMessageLen;
            if (len > 0U)
            {
                std::memcpy(res.message_buf.data(), msg.data(), len);
            }
            res.message_buf[len] = '\0';
            res.message_len = static_cast<std::uint8_t>(len);
            return res;
        }

        template<ServicePayloadCpt RespT>
        PendingCall<RespT>::PendingCall(
            std::shared_ptr<details::service_client_state_t<RespT>> state,
            std::size_t slot_index,
            std::uint64_t request_id,
            osal::MonotonicTimePoint deadline
        ) noexcept:
            state_(std::move(state)),
            slot_index_(slot_index),
            request_id_(request_id),
            deadline_(deadline),
            valid_(true)
        {}

        template<ServicePayloadCpt RespT>
        PendingCall<RespT>::~PendingCall() noexcept
        {
            releaseSlot();
        }

        template<ServicePayloadCpt RespT>
        PendingCall<RespT>::PendingCall(PendingCall&& other) noexcept:
            state_(std::move(other.state_)),
            slot_index_(std::exchange(other.slot_index_, 0U)),
            request_id_(std::exchange(other.request_id_, 0ULL)),
            deadline_(other.deadline_),
            valid_(std::exchange(other.valid_, false))
        {}

        template<ServicePayloadCpt RespT>
        PendingCall<RespT>& PendingCall<RespT>::operator=(PendingCall&& other) noexcept
        {
            if (this != &other)
            {
                releaseSlot();
                state_ = std::move(other.state_);
                slot_index_ = std::exchange(other.slot_index_, 0U);
                request_id_ = std::exchange(other.request_id_, 0ULL);
                deadline_ = other.deadline_;
                valid_ = std::exchange(other.valid_, false);
            }
            return *this;
        }

        template<ServicePayloadCpt RespT>
        void PendingCall<RespT>::releaseSlot() noexcept
        {
            if (valid_ && state_ != nullptr)
            {
                state_->releaseSlot(slot_index_, request_id_);
            }
            valid_ = false;
            request_id_ = 0ULL;
            slot_index_ = 0U;
            state_.reset();
        }

        template<ServicePayloadCpt RespT>
        std::optional<ServiceResult<RespT>> PendingCall<RespT>::check() noexcept
        {
            if (!valid_)
            {
                return std::nullopt;
            }
            state_->drainAvailable();
            auto& slot = state_->in_flight_[slot_index_];
            if (slot.completed && slot.result.has_value())
            {
                ServiceResult<RespT> out = std::move(*slot.result);
                releaseSlot();
                return out;
            }
            if (isExpired())
            {
                releaseSlot();
                return ServiceResult<RespT>::fail(ServiceError::Timeout, "service call timed out");
            }
            return std::nullopt;
        }

        template<ServicePayloadCpt RespT>
        bool PendingCall<RespT>::isExpired() const noexcept
        {
            return valid_ && osal::MonotonicTimePoint::now() >= deadline_;
        }

        template<ServicePayloadCpt RespT>
        ServiceResult<RespT> PendingCall<RespT>::wait() noexcept
        {
            if (!valid_)
            {
                return ServiceResult<RespT>::fail(
                    ServiceError::InvalidState,
                    "pending call is empty or already consumed"
                );
            }
            for (;;)
            {
                if (auto ready = check(); ready.has_value())
                {
                    return std::move(*ready);
                }
                if (details::pollServiceReadableUntil(state_->sock_fd_, deadline_)
                    < 0) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    releaseSlot();
                    return ServiceResult<RespT>::fail(
                        ServiceError::Transport,
                        "poll failed while waiting for service response"
                    );
                    // GCOVR_EXCL_STOP
                }
            }
        }

        template<ServicePayloadCpt RespT>
        std::uint64_t PendingCall<RespT>::getRequestID() const noexcept
        {
            return valid_ ? request_id_ : 0ULL;
        }

        template<ServicePayloadCpt RespT>
        bool PendingCall<RespT>::valid() const noexcept
        {
            return valid_;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceServer<ReqT, RespT>::ServiceServer(std::string_view service_name):
            ServiceServer(service_name, Option {})
        {}

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceServer<ReqT, RespT>::ServiceServer(std::string_view service_name, const Option& opt)
        {
            details::validateServicePayloadLimit<ReqT>(
                opt.max_request_bytes,
                "comm::ipc::ServiceServer: invalid max_request_bytes"
            );
            details::validateServicePayloadLimit<RespT>(
                opt.max_response_bytes,
                "comm::ipc::ServiceServer: invalid max_response_bytes"
            );

            transport_ = std::make_unique<details::service_server_transport_t>(
                service_name,
                opt.max_clients,
                opt.backlog,
                opt.max_request_bytes,
                opt.max_response_bytes
            );
            if constexpr (kSerializedRequest)
            {
                req_buf_ = details::service_aligned_buffer_t(opt.max_request_bytes);
            }
            if constexpr (kSerializedResponse)
            {
                resp_buf_ = details::service_aligned_buffer_t(opt.max_response_bytes);
            }
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        void ServiceServer<ReqT, RespT>::setHandler(Handler handler)
        {
            if (!handler)
            {
                handler_ = nullptr;
                return;
            }
            handler_ = [fn = std::move(handler)](
                           const ReqT& req,
                           const ServicePeerInfo&
                       ) -> ServiceResult<RespT> { return fn(req); };
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        void ServiceServer<ReqT, RespT>::setHandler(PeerHandler handler)
        {
            handler_ = std::move(handler);
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        void ServiceServer<ReqT, RespT>::clearHandler() noexcept
        {
            handler_ = nullptr;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        int ServiceServer<ReqT, RespT>::getWaitFD() const noexcept
        {
            return transport_ != nullptr ? transport_->getWaitFD() : -1;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::size_t ServiceServer<ReqT, RespT>::process(std::size_t max_batch) noexcept
        {
            if (transport_ == nullptr || !transport_->isRunning() || max_batch == 0U)
            {
                return 0U;
            }
            return transport_->processLoop(max_batch, nullptr, &dispatchClientThunk, this);
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::size_t ServiceServer<ReqT, RespT>::processFor(
            osal::Duration timeout,
            std::size_t max_batch
        ) noexcept
        {
            if (timeout <= osal::Duration::zero())
            {
                return process(max_batch);
            }
            if (transport_ == nullptr || !transport_->isRunning() || max_batch == 0U)
            {
                return 0U;
            }
            const osal::MonotonicTimePoint deadline = osal::MonotonicTimePoint::now() + timeout;
            return transport_->processLoop(max_batch, &deadline, &dispatchClientThunk, this);
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        void ServiceServer<ReqT, RespT>::stop() noexcept
        {
            if (transport_ != nullptr)
            {
                transport_->stop();
            }
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        bool ServiceServer<ReqT, RespT>::isRunning() const noexcept
        {
            return transport_ != nullptr && transport_->isRunning();
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::string_view ServiceServer<ReqT, RespT>::getServiceName() const noexcept
        {
            return transport_ != nullptr ? transport_->getServiceName() : std::string_view {};
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::size_t ServiceServer<ReqT, RespT>::getConnectedClientCount() const noexcept
        {
            return transport_ != nullptr ? transport_->getConnectedClientCount() : 0U;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::uint64_t ServiceServer<ReqT, RespT>::getRequestCount() const noexcept
        {
            return transport_ != nullptr ? transport_->getRequestCount() : 0ULL;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::uint64_t ServiceServer<ReqT, RespT>::getResponseCount() const noexcept
        {
            return transport_ != nullptr ? transport_->getResponseCount() : 0ULL;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::uint64_t ServiceServer<ReqT, RespT>::getErrorCount() const noexcept
        {
            return transport_ != nullptr ? transport_->getErrorCount() : 0ULL;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        details::server_read_outcome_t ServiceServer<ReqT, RespT>::dispatchClientThunk(
            void* ctx,
            int client_fd
        ) noexcept
        {
            return static_cast<ServiceServer<ReqT, RespT>*>(ctx)->handleClientReadable(client_fd);
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        details::server_read_outcome_t
        ServiceServer<ReqT, RespT>::handleClientReadable(int client_fd) noexcept
        {
            details::service_recv_buffer_t<ReqT, kSerializedRequest> recv_buf(req_buf_);

            const auto recvd = transport_->receiveAndValidateRequest(
                client_fd,
                recv_buf.ptr,
                recv_buf.len,
                kContractHash,
                recv_buf.exact_pod
            );
            if (recvd.outcome != details::server_read_outcome_t::Ready)
            {
                return recvd.outcome;
            }

            std::optional<ReqT> decoded_req {};
            if constexpr (kSerializedRequest)
            {
                decoded_req.emplace();
                if (!Serializer<ReqT>::deserialize(
                        std::span<const std::byte>(req_buf_.data(), recvd.payload_bytes),
                        *decoded_req
                    ))
                {
                    return transport_->failRequest(
                        client_fd,
                        recvd.hdr.request_id,
                        kContractHash,
                        ServiceError::DeserializeError,
                        "request deserialization failed"
                    );
                }
            }
            else
            {
                decoded_req.emplace(std::bit_cast<ReqT>(recv_buf.raw_pod));
            }

            if (!handler_)
            {
                return transport_->failRequest(
                    client_fd,
                    recvd.hdr.request_id,
                    kContractHash,
                    ServiceError::ServiceFailed,
                    "service handler not registered"
                );
            }

            const ServicePeerInfo peer = transport_->findClientPeer(client_fd);
            ServiceResult<RespT> result {};
            try
            {
                result = handler_(*decoded_req, peer);
            } catch (const std::exception& e)
            {
                result = ServiceResult<RespT>::fail(ServiceError::ServiceFailed, e.what());
            } catch (...)
            {
                result = ServiceResult<RespT>::fail(
                    ServiceError::ServiceFailed,
                    "unknown service handler exception"
                );
            }

            if (!transport_->isRunning())
            {
                return details::server_read_outcome_t::Processed;
            }

            if (!result.ok())
            {
                const ServiceError err = (result.error == ServiceError::None)
                    ? ServiceError::ServiceFailed
                    : result.error;
                return transport_->failRequest(
                    client_fd,
                    recvd.hdr.request_id,
                    kContractHash,
                    err,
                    result.message()
                );
            }

            const void* resp_ptr = nullptr;
            std::size_t resp_size = 0U;
            if (!details::prepareServiceSendPayload(
                    *result.value,
                    resp_buf_,
                    resp_ptr,
                    resp_size
                ))
            {
                return transport_->failRequest(
                    client_fd,
                    recvd.hdr.request_id,
                    kContractHash,
                    ServiceError::SerializeError,
                    "response serialization failed"
                );
            }

            return transport_->finishSuccessPayload(
                client_fd,
                recvd.hdr.request_id,
                kContractHash,
                resp_ptr,
                resp_size
            );
        }

        template<ServiceSpecCpt SvcT>
        ServiceServer<SvcT, void>::ServiceServer(): Base(SvcT::kName)
        {}

        template<ServiceSpecCpt SvcT>
        ServiceServer<SvcT, void>::ServiceServer(const Option& opt): Base(SvcT::kName, opt)
        {}

        template<ServiceSpecCpt SvcT>
        ServiceServer<SvcT, void>::ServiceServer(std::string_view service_name): Base(service_name)
        {}

        template<ServiceSpecCpt SvcT>
        ServiceServer<SvcT, void>::ServiceServer(std::string_view service_name, const Option& opt):
            Base(service_name, opt)
        {}

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceClient<ReqT, RespT>::ServiceClient(std::string_view service_name):
            ServiceClient(service_name, Option {})
        {}

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceClient<ReqT, RespT>::ServiceClient(std::string_view service_name, const Option& opt):
            service_name_(service_name),
            opt_(opt)
        {
            if (opt_.max_in_flight == 0U)
            {
                throw std::invalid_argument(
                    "comm::ipc::ServiceClient: max_in_flight must be at least 1"
                );
            }
            details::validateServicePayloadLimit<ReqT>(
                opt_.max_request_bytes,
                "comm::ipc::ServiceClient: invalid max_request_bytes"
            );
            details::validateServicePayloadLimit<RespT>(
                opt_.max_response_bytes,
                "comm::ipc::ServiceClient: invalid max_response_bytes"
            );

            details::buildAbstractServiceAddress(service_name, addr_, addr_len_);

            state_ = std::make_shared<details::service_client_state_t<RespT>>(
                opt_.max_in_flight,
                opt_.max_response_bytes,
                kContractHash
            );
            if constexpr (kSerializedRequest)
            {
                req_buf_ = details::service_aligned_buffer_t(opt_.max_request_bytes);
            }

            if (opt_.auto_connect)
            {
                (void)tryReconnect();
            }
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceResult<RespT>
        ServiceClient<ReqT, RespT>::call(const ReqT& req, osal::Duration timeout) noexcept
        {
            ServiceResult<PendingCall<RespT>> pending = callAsync(req, timeout);
            if (!pending.ok())
            {
                return ServiceResult<RespT>::fail(pending.error, pending.message());
            }
            return pending.value->wait();
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::optional<RespT>
        ServiceClient<ReqT, RespT>::callOptional(const ReqT& req, osal::Duration timeout) noexcept
        {
            ServiceResult<RespT> res = call(req, timeout);
            if (!res.ok())
            {
                return std::nullopt;
            }
            return std::move(res.value);
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceResult<RespT> ServiceClient<ReqT, RespT>::callResilient(
            const ReqT& req,
            osal::Duration total_timeout
        ) noexcept
        {
            return callResilient(req, total_timeout, RetryConfig {});
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceResult<RespT> ServiceClient<ReqT, RespT>::callResilient(
            const ReqT& req,
            osal::Duration total_timeout,
            const RetryConfig& retry
        ) noexcept
        {
            if (state_ == nullptr)
            {
                return ServiceResult<RespT>::fail(
                    ServiceError::InvalidState,
                    "client is moved-from"
                );
            }
            if (total_timeout <= osal::Duration::zero())
            {
                return call(req, osal::Duration::zero());
            }

            details::service_retry_schedule_t schedule(total_timeout, retry);
            ServiceResult<RespT> last_result =
                ServiceResult<RespT>::fail(ServiceError::Timeout, "service call timed out");

            while (const auto attempt_timeout = schedule.nextAttemptTimeout())
            {
                last_result = call(req, *attempt_timeout);
                const bool should_retry = (last_result.error == ServiceError::Timeout)
                    ? retry.retry_on_timeout
                    : isTransientServiceError(last_result.error);
                if (last_result.ok() || !should_retry)
                {
                    return last_result;
                }
                if (!schedule.sleepBeforeNextRetry())
                {
                    break;
                }
            }
            return last_result;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        ServiceResult<PendingCall<RespT>>
        ServiceClient<ReqT, RespT>::callAsync(const ReqT& req, osal::Duration timeout) noexcept
        {
            if (state_ == nullptr)
            {
                return ServiceResult<PendingCall<RespT>>::fail(
                    ServiceError::InvalidState,
                    "client is moved-from"
                );
            }

            if (state_->sock_fd_ < 0 && (!opt_.auto_connect || !tryReconnect()))
            {
                return ServiceResult<PendingCall<RespT>>::fail(
                    ServiceError::NoServer,
                    "service server is unavailable"
                );
            }

            const std::optional<std::size_t> slot_idx = state_->findFreeSlot();
            if (!slot_idx.has_value())
            {
                return ServiceResult<PendingCall<RespT>>::fail(
                    ServiceError::QueueFull,
                    "client max_in_flight limit reached"
                );
            }

            const void* payload_ptr = nullptr;
            std::size_t payload_size = 0U;
            if (!details::prepareServiceSendPayload(req, req_buf_, payload_ptr, payload_size))
            {
                return ServiceResult<PendingCall<RespT>>::fail(
                    ServiceError::SerializeError,
                    "request serialization failed"
                );
            }

            const std::uint64_t request_id = next_request_id_;
            next_request_id_ = (request_id == std::numeric_limits<std::uint64_t>::max())
                ? 1ULL
                : (request_id + 1ULL);

            bool failed_conn = false;
            const ServiceError send_err = state_->sendRequestPayload(
                request_id,
                payload_ptr,
                payload_size,
                addr_,
                addr_len_,
                opt_.max_request_bytes,
                opt_.auto_connect,
                failed_conn
            );
            if (send_err != ServiceError::None)
            {
                if (failed_conn)
                {
                    state_->closeSocketAndFailInFlight("server disconnected");
                }
                return ServiceResult<PendingCall<RespT>>::fail(send_err, toString(send_err));
            }

            state_->occupySlot(*slot_idx, request_id);
            const osal::Duration effective_timeout =
                timeout > osal::Duration::zero() ? timeout : osal::Duration::zero();
            const osal::MonotonicTimePoint deadline =
                osal::MonotonicTimePoint::now() + effective_timeout;

            return ServiceResult<PendingCall<RespT>>::ok(
                PendingCall<RespT>(state_, *slot_idx, request_id, deadline)
            );
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        bool ServiceClient<ReqT, RespT>::waitForService(osal::Duration timeout) noexcept
        {
            if (state_ == nullptr)
            {
                return false;
            }
            if (checkConnection())
            {
                return true;
            }
            const osal::MonotonicTimePoint deadline = osal::MonotonicTimePoint::now()
                + (timeout > osal::Duration::zero() ? timeout : osal::Duration::zero());
            for (;;)
            {
                if (tryReconnect())
                {
                    return true;
                }
                const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
                if (now >= deadline)
                {
                    return false;
                }
                const osal::Duration sleep_dur =
                    std::min(osal::Duration::fromMilliseconds(5), deadline - now);
                osal::sleepFor(sleep_dur);
            }
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        bool ServiceClient<ReqT, RespT>::isConnected() const noexcept
        {
            return state_ != nullptr && state_->sock_fd_ >= 0;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        bool ServiceClient<ReqT, RespT>::checkConnection() noexcept
        {
            return state_ != nullptr && state_->checkConnection();
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        bool ServiceClient<ReqT, RespT>::tryReconnect() noexcept
        {
            if (state_ == nullptr)
            {
                return false;
            }
            state_->closeSocketAndFailInFlight("client reconnecting");
            return state_->connectSocket(addr_, addr_len_, opt_.max_request_bytes);
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        int ServiceClient<ReqT, RespT>::getWaitFD() const noexcept
        {
            return state_ != nullptr ? state_->sock_fd_ : -1;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::string_view ServiceClient<ReqT, RespT>::getServiceName() const noexcept
        {
            return service_name_;
        }

        template<ServicePayloadCpt ReqT, ServicePayloadCpt RespT>
        std::size_t ServiceClient<ReqT, RespT>::getInFlightCount() const noexcept
        {
            return state_ != nullptr ? state_->in_flight_count_ : 0U;
        }

        template<ServiceSpecCpt SvcT>
        ServiceClient<SvcT, void>::ServiceClient(): Base(SvcT::kName)
        {}

        template<ServiceSpecCpt SvcT>
        ServiceClient<SvcT, void>::ServiceClient(const Option& opt): Base(SvcT::kName, opt)
        {}

        template<ServiceSpecCpt SvcT>
        ServiceClient<SvcT, void>::ServiceClient(std::string_view service_name): Base(service_name)
        {}

        template<ServiceSpecCpt SvcT>
        ServiceClient<SvcT, void>::ServiceClient(std::string_view service_name, const Option& opt):
            Base(service_name, opt)
        {}

    } // namespace ipc
} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__IPC__SERVICE_IMPL_HPP
