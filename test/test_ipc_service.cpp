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

// C++ standard library
#include <array>
#include <atomic>
#include <cerrno>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <sys/socket.h>
#include <sys/uio.h>
#include <sys/un.h>
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/service.hpp"
#include "miniawarch/comm/msg/log_traits.hpp"
#include "miniawarch/osal/event.hpp"
#include "miniawarch/osal/time.hpp"
#include "utils.hpp"

namespace {

using mar::comm::ipc::isTransientServiceError;
using mar::comm::ipc::PendingCall;
using mar::comm::ipc::RetryConfig;
using mar::comm::ipc::ServiceClient;
using mar::comm::ipc::ServiceEmpty;
using mar::comm::ipc::ServiceError;
using mar::comm::ipc::ServicePayloadCpt;
using mar::comm::ipc::ServicePeerInfo;
using mar::comm::ipc::ServiceResult;
using mar::comm::ipc::ServiceServer;
using mar::comm::ipc::ServiceSpecCpt;
using mar::comm::ipc::toString;
using mar::msg::Log;
using mar::msg::LogSeverity_Info;
using mar::msg::LogSeverity_Warn;
using mar::msg::LogT;
using mar::osal::Duration;
using mar::osal::Event;
using mar::osal::EventMask;
using mar::osal::MonotonicTimePoint;
using mar::osal::WaitSet;
using mar::osal::WaitStatus;
using mar::test::uniqueTestName;

struct AddRequest {
    std::int64_t a { 0 };
    std::int64_t b { 0 };
};

struct AddResponse {
    std::int64_t sum { 0 };
};

struct NoDefaultPod {
    std::int64_t value;

    NoDefaultPod() = delete;
    explicit constexpr NoDefaultPod(std::int64_t v) noexcept: value(v) {}
};

struct LargePodPayload {
    std::array<std::uint64_t, 32U> words {};
};

struct AltRequest {
    std::uint32_t code { 0U };
};

struct AddServiceSpec {
    using Request = AddRequest;
    using Response = AddResponse;
    static constexpr std::string_view kName = "math/add_two_ints";
};

struct TriggerServiceSpec {
    using Request = ServiceEmpty;
    using Response = AddResponse;
    static constexpr std::string_view kName = "robot/trigger";
};

struct InvalidSpecMissingName {
    using Request = AddRequest;
    using Response = AddResponse;
};

struct InvalidSpecBadPayload {
    using Request = std::string;
    using Response = AddResponse;
    [[maybe_unused]] static constexpr std::string_view kName = "bad/payload";
};

static_assert(ServicePayloadCpt<AddRequest>);
static_assert(ServicePayloadCpt<AddResponse>);
static_assert(ServicePayloadCpt<NoDefaultPod>);
static_assert(!std::is_default_constructible_v<NoDefaultPod>);
static_assert(ServicePayloadCpt<LargePodPayload>);
static_assert(ServicePayloadCpt<ServiceEmpty>);
static_assert(ServicePayloadCpt<LogT>);
static_assert(!ServicePayloadCpt<std::string>);
static_assert(!ServicePayloadCpt<AddRequest&>);
static_assert(!ServicePayloadCpt<const AddRequest>);
static_assert(!ServicePayloadCpt<int[4]>);
static_assert(!ServicePayloadCpt<mar::comm::layout::RawVariable<AddRequest>>);
static_assert(!ServicePayloadCpt<Log>);

static_assert(ServiceSpecCpt<AddServiceSpec>);
static_assert(ServiceSpecCpt<TriggerServiceSpec>);
static_assert(!ServiceSpecCpt<InvalidSpecMissingName>);
static_assert(!ServiceSpecCpt<InvalidSpecBadPayload>);

static_assert(!std::is_copy_constructible_v<ServiceServer<AddRequest, AddResponse>>);
static_assert(!std::is_copy_assignable_v<ServiceServer<AddRequest, AddResponse>>);
static_assert(std::is_move_constructible_v<ServiceServer<AddRequest, AddResponse>>);
static_assert(std::is_move_assignable_v<ServiceServer<AddRequest, AddResponse>>);

static_assert(!std::is_copy_constructible_v<ServiceServer<AddServiceSpec>>);
static_assert(std::is_move_constructible_v<ServiceServer<AddServiceSpec>>);
static_assert(std::is_move_assignable_v<ServiceServer<AddServiceSpec>>);

static_assert(!std::is_copy_constructible_v<ServiceClient<AddRequest, AddResponse>>);
static_assert(!std::is_copy_assignable_v<ServiceClient<AddRequest, AddResponse>>);
static_assert(std::is_move_constructible_v<ServiceClient<AddRequest, AddResponse>>);
static_assert(std::is_move_assignable_v<ServiceClient<AddRequest, AddResponse>>);

static_assert(!std::is_copy_constructible_v<ServiceClient<AddServiceSpec>>);
static_assert(std::is_move_constructible_v<ServiceClient<AddServiceSpec>>);
static_assert(std::is_move_assignable_v<ServiceClient<AddServiceSpec>>);

static_assert(!std::is_copy_constructible_v<PendingCall<AddResponse>>);
static_assert(!std::is_copy_assignable_v<PendingCall<AddResponse>>);
static_assert(std::is_move_constructible_v<PendingCall<AddResponse>>);
static_assert(std::is_move_assignable_v<PendingCall<AddResponse>>);

static_assert(
    ServiceServer<AddRequest, AddResponse>::kContractHash
    == ServiceClient<AddRequest, AddResponse>::kContractHash
);
static_assert(
    ServiceServer<AddRequest, AddResponse>::kContractHash
    != ServiceServer<AddResponse, AddRequest>::kContractHash
);
static_assert(
    ServiceServer<AddRequest, AddResponse>::kContractHash
    != ServiceServer<AltRequest, AddResponse>::kContractHash
);
static_assert(
    ServiceServer<LogT, LogT>::kContractHash != ServiceServer<AddRequest, AddResponse>::kContractHash
);
static_assert(!ServiceServer<AddRequest, AddResponse>::kSerializedRequest);
static_assert(!ServiceServer<AddRequest, AddResponse>::kSerializedResponse);
static_assert(ServiceServer<LogT, LogT>::kSerializedRequest);
static_assert(ServiceServer<LogT, LogT>::kSerializedResponse);

int connectRawServiceSocket(std::string_view service_name)
{
    struct sockaddr_un addr {};
    socklen_t addr_len = 0;
    mar::comm::ipc::details::buildAbstractServiceAddress(service_name, addr, addr_len);
    const int fd = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (fd < 0)
    {
        return -1;
    }
    if (::connect(fd, reinterpret_cast<const struct sockaddr*>(&addr), addr_len) < 0)
    {
        ::close(fd);
        return -1;
    }
    return fd;
}

int bindRawServiceServer(std::string_view service_name)
{
    struct sockaddr_un addr {};
    socklen_t addr_len = 0;
    mar::comm::ipc::details::buildAbstractServiceAddress(service_name, addr, addr_len);
    const int fd = ::socket(AF_UNIX, SOCK_SEQPACKET | SOCK_CLOEXEC, 0);
    if (fd < 0)
    {
        return -1;
    }
    if (::bind(fd, reinterpret_cast<const struct sockaddr*>(&addr), addr_len) < 0
        || ::listen(fd, 8) < 0)
    {
        ::close(fd);
        return -1;
    }
    return fd;
}

ssize_t sendRawIovFrame(
    int fd,
    const mar::comm::ipc::details::service_frame_header_t& hdr,
    const void* payload = nullptr,
    std::size_t payload_size = 0U
)
{
    struct iovec iov[2] = { { const_cast<mar::comm::ipc::details::service_frame_header_t*>(&hdr),
                              sizeof(hdr) },
                            { const_cast<void*>(payload), payload_size } };
    struct msghdr msg {};
    msg.msg_iov = iov;
    msg.msg_iovlen = (payload_size > 0U) ? 2U : 1U;
    return ::sendmsg(fd, &msg, MSG_NOSIGNAL);
}

std::string uniqueSvc(std::string_view prefix)
{
    return std::string("svc/") + uniqueTestName(prefix);
}

template<typename RespT>
void runClientWireFaultSuite(std::string_view prefix)
{
    using Header = mar::comm::ipc::details::service_frame_header_t;
    using Kind = mar::comm::ipc::details::service_frame_kind_t;
    constexpr bool kSerialized = ServiceClient<AddRequest, RespT>::kSerializedResponse;

    const std::string name = uniqueSvc(prefix);
    const int listen_fd = bindRawServiceServer(name);
    ASSERT_GE(listen_fd, 0);

    ServiceClient<AddRequest, RespT> cli(name);
    ASSERT_TRUE(cli.isConnected());
    const int peer = ::accept(listen_fd, nullptr, nullptr);
    ASSERT_GE(peer, 0);

    auto sendAndRecv = [&](auto&& send_reply) {
        auto p = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(300));
        EXPECT_TRUE(p.ok());
        Header req_hdr {};
        AddRequest req_body {};
        struct iovec iov[2] = { { &req_hdr, sizeof(req_hdr) }, { &req_body, sizeof(req_body) } };
        struct msghdr m {};
        m.msg_iov = iov;
        m.msg_iovlen = 2U;
        EXPECT_GT(::recvmsg(peer, &m, 0), 0);
        send_reply(req_hdr);
        return p.value->wait();
    };

    const auto r_kind = sendAndRecv([peer](const Header& rh) {
        char tiny[4] {};
        (void)::send(peer, tiny, sizeof(tiny), MSG_NOSIGNAL);

        Header bad_magic {};
        bad_magic.magic = 0U;
        bad_magic.request_id = rh.request_id;
        (void)sendRawIovFrame(peer, bad_magic);

        Header wrong_id {};
        wrong_id.kind = static_cast<std::uint8_t>(Kind::Response);
        wrong_id.request_id = rh.request_id + 100ULL;
        (void)sendRawIovFrame(peer, wrong_id);

        Header bad_kind {};
        bad_kind.kind = static_cast<std::uint8_t>(Kind::Request);
        bad_kind.request_id = rh.request_id;
        (void)sendRawIovFrame(peer, bad_kind);
    });
    EXPECT_EQ(r_kind.error, ServiceError::DeserializeError);

    const auto r_hash = sendAndRecv([peer](const Header& rh) {
        Header h {};
        h.kind = static_cast<std::uint8_t>(Kind::Response);
        h.request_id = rh.request_id;
        h.contract_hash = rh.contract_hash ^ 0xFFULL;
        if constexpr (!kSerialized)
        {
            h.payload_size = sizeof(RespT);
            RespT body {};
            (void)sendRawIovFrame(peer, h, &body, sizeof(body));
        }
        else
        {
            (void)sendRawIovFrame(peer, h);
        }
    });
    EXPECT_EQ(r_hash.error, ServiceError::ContractMismatch);

    const auto r_sz = sendAndRecv([peer](const Header& rh) {
        Header h {};
        h.kind = static_cast<std::uint8_t>(Kind::Response);
        h.request_id = rh.request_id;
        h.contract_hash = rh.contract_hash;
        if constexpr (!kSerialized)
        {
            h.payload_size = 2U;
            std::uint16_t tiny = 0U;
            (void)sendRawIovFrame(peer, h, &tiny, sizeof(tiny));
        }
        else
        {
            h.payload_size = 16U;
            std::uint32_t body = 0U;
            (void)sendRawIovFrame(peer, h, &body, sizeof(body));
        }
    });
    EXPECT_EQ(r_sz.error, ServiceError::DeserializeError);

    if constexpr (!kSerialized)
    {
        const auto r_trunc = sendAndRecv([peer](const Header& rh) {
            Header h {};
            h.kind = static_cast<std::uint8_t>(Kind::Response);
            h.request_id = rh.request_id;
            h.contract_hash = rh.contract_hash;
            h.payload_size = 512U;
            std::array<std::uint8_t, 512U> big {};
            (void)sendRawIovFrame(peer, h, big.data(), big.size());
        });
        EXPECT_EQ(r_trunc.error, ServiceError::PayloadTooLarge);

        const auto r_err_none = sendAndRecv([peer](const Header& rh) {
            Header h {};
            h.kind = static_cast<std::uint8_t>(Kind::ErrorResponse);
            h.error = static_cast<std::uint8_t>(ServiceError::None);
            h.request_id = rh.request_id;
            h.contract_hash = rh.contract_hash;
            const char* msg = "err_with_long_message_exceeding_8_bytes";
            h.payload_size = static_cast<std::uint32_t>(std::strlen(msg));
            (void)sendRawIovFrame(peer, h, msg, h.payload_size);
        });
        EXPECT_EQ(r_err_none.error, ServiceError::ServiceFailed);
        EXPECT_EQ(r_err_none.message(), "err_with_long_message_exceeding_8_bytes");
    }
    else
    {
        const auto r_corrupt = sendAndRecv([peer](const Header& rh) {
            Header h {};
            h.kind = static_cast<std::uint8_t>(Kind::Response);
            h.request_id = rh.request_id;
            h.contract_hash = rh.contract_hash;
            h.payload_size = 16U;
            std::array<std::uint8_t, 16U> garbage {};
            garbage.fill(0xAAU);
            (void)sendRawIovFrame(peer, h, garbage.data(), garbage.size());
        });
        EXPECT_EQ(r_corrupt.error, ServiceError::DeserializeError);
    }

    ::close(peer);
    ::close(listen_fd);
}

TEST(IpcServiceTest, ErrorStringsHelpersAndResultValueSemantics)
{
    EXPECT_EQ(toString(ServiceError::None), "None");
    EXPECT_EQ(toString(ServiceError::Timeout), "Timeout");
    EXPECT_EQ(toString(ServiceError::NoServer), "NoServer");
    EXPECT_EQ(toString(ServiceError::ServiceFailed), "ServiceFailed");
    EXPECT_EQ(toString(ServiceError::ContractMismatch), "ContractMismatch");
    EXPECT_EQ(toString(ServiceError::PayloadTooLarge), "PayloadTooLarge");
    EXPECT_EQ(toString(ServiceError::SerializeError), "SerializeError");
    EXPECT_EQ(toString(ServiceError::DeserializeError), "DeserializeError");
    EXPECT_EQ(toString(ServiceError::Transport), "Transport");
    EXPECT_EQ(toString(ServiceError::QueueFull), "QueueFull");
    EXPECT_EQ(toString(ServiceError::InvalidState), "InvalidState");
    EXPECT_EQ(toString(static_cast<ServiceError>(255U)), "Unknown");

    EXPECT_TRUE(isTransientServiceError(ServiceError::Timeout));
    EXPECT_TRUE(isTransientServiceError(ServiceError::NoServer));
    EXPECT_TRUE(isTransientServiceError(ServiceError::Transport));
    EXPECT_FALSE(isTransientServiceError(ServiceError::None));
    EXPECT_FALSE(isTransientServiceError(ServiceError::ServiceFailed));
    EXPECT_FALSE(isTransientServiceError(ServiceError::ContractMismatch));
    EXPECT_FALSE(isTransientServiceError(ServiceError::PayloadTooLarge));
    EXPECT_FALSE(isTransientServiceError(ServiceError::SerializeError));
    EXPECT_FALSE(isTransientServiceError(ServiceError::DeserializeError));
    EXPECT_FALSE(isTransientServiceError(ServiceError::QueueFull));
    EXPECT_FALSE(isTransientServiceError(ServiceError::InvalidState));

    const auto ok_res = ServiceResult<AddResponse>::ok(AddResponse { 42 });
    EXPECT_TRUE(ok_res.ok());
    EXPECT_TRUE(static_cast<bool>(ok_res));
    EXPECT_EQ(ok_res.error, ServiceError::None);
    ASSERT_TRUE(ok_res.value.has_value());
    EXPECT_EQ(ok_res.value->sum, 42);
    EXPECT_TRUE(ok_res.message().empty());

    const auto fail_none = ServiceResult<AddResponse>::fail(ServiceError::None, "normalized");
    EXPECT_FALSE(fail_none.ok());
    EXPECT_FALSE(static_cast<bool>(fail_none));
    EXPECT_EQ(fail_none.error, ServiceError::ServiceFailed);
    EXPECT_EQ(fail_none.message(), "normalized");

    const std::string long_msg(200U, 'x');
    const auto fail_trunc = ServiceResult<AddResponse>::fail(ServiceError::Transport, long_msg);
    EXPECT_EQ(fail_trunc.error, ServiceError::Transport);
    EXPECT_EQ(fail_trunc.message().size(), ServiceResult<AddResponse>::kMaxMessageLen);

    const auto fail_empty = ServiceResult<AddResponse>::fail(ServiceError::Timeout);
    EXPECT_EQ(fail_empty.error, ServiceError::Timeout);
    EXPECT_TRUE(fail_empty.message().empty());

    EXPECT_EQ(ServiceEmpty {}, ServiceEmpty {});
    const ServicePeerInfo p1 { 100, 1000U, 1000U };
    const ServicePeerInfo p2 { 100, 1000U, 1000U };
    const ServicePeerInfo p3 { 101, 1000U, 1000U };
    EXPECT_EQ(p1, p2);
    EXPECT_NE(p1, p3);
}

TEST(IpcServiceTest, InvalidNamesOptionsAndDuplicateBindThrow)
{
    const std::array<std::string_view, 9U> bad_names = {
        "", "/", "/leading", "trailing/", "a//b", ".", "..", "a/./b", "bad name"
    };
    for (const std::string_view bad: bad_names)
    {
        EXPECT_THROW((ServiceServer<AddRequest, AddResponse>(bad)), std::invalid_argument);
        EXPECT_THROW((ServiceClient<AddRequest, AddResponse>(bad)), std::invalid_argument);
    }

    const std::string valid_name = uniqueSvc("opts");
    {
        ServiceServer<AddRequest, AddResponse>::Option opt {};
        opt.max_clients = 0U;
        EXPECT_THROW(
            (ServiceServer<AddRequest, AddResponse>(valid_name, opt)),
            std::invalid_argument
        );
    }
    {
        ServiceServer<AddRequest, AddResponse>::Option opt {};
        opt.backlog = 0U;
        EXPECT_THROW(
            (ServiceServer<AddRequest, AddResponse>(valid_name, opt)),
            std::invalid_argument
        );
    }
    {
        ServiceServer<AddRequest, AddResponse>::Option opt {};
        opt.max_request_bytes = sizeof(AddRequest) - 1U;
        EXPECT_THROW(
            (ServiceServer<AddRequest, AddResponse>(valid_name, opt)),
            std::invalid_argument
        );
    }
    {
        ServiceServer<AddRequest, AddResponse>::Option opt {};
        opt.max_response_bytes = sizeof(AddResponse) - 1U;
        EXPECT_THROW(
            (ServiceServer<AddRequest, AddResponse>(valid_name, opt)),
            std::invalid_argument
        );
    }
    {
        ServiceServer<LogT, LogT>::Option opt {};
        opt.max_request_bytes = 12U;
        EXPECT_THROW((ServiceServer<LogT, LogT>(valid_name, opt)), std::invalid_argument);
    }
    {
        ServiceClient<AddRequest, AddResponse>::Option opt {};
        opt.max_in_flight = 0U;
        EXPECT_THROW(
            (ServiceClient<AddRequest, AddResponse>(valid_name, opt)),
            std::invalid_argument
        );
    }
    {
        ServiceClient<AddRequest, AddResponse>::Option opt {};
        opt.max_request_bytes = 1U;
        EXPECT_THROW(
            (ServiceClient<AddRequest, AddResponse>(valid_name, opt)),
            std::invalid_argument
        );
    }
    {
        ServiceClient<LogT, LogT>::Option opt {};
        opt.max_response_bytes = 0U;
        EXPECT_THROW((ServiceClient<LogT, LogT>(valid_name, opt)), std::invalid_argument);
    }

    ServiceServer<AddRequest, AddResponse> first(valid_name);
    EXPECT_TRUE(first.isRunning());
    try
    {
        ServiceServer<AddRequest, AddResponse> dup(valid_name);
        FAIL() << "Expected std::system_error on duplicate ServiceServer bind";
    } catch (const std::system_error& e)
    {
        EXPECT_EQ(e.code().value(), EADDRINUSE);
    }
}

TEST(IpcServiceTest, BasicPodSyncCallSpecOverloadsPeerCredAndLongNames)
{
    {
        ServiceServer<AddServiceSpec> spec_srv;
        EXPECT_EQ(spec_srv.getServiceName(), AddServiceSpec::kName);
        spec_srv.setHandler([](const AddRequest& req) {
            return ServiceResult<AddResponse>::ok(AddResponse { req.a + req.b });
        });

        ServiceClient<AddServiceSpec> spec_cli;
        EXPECT_EQ(spec_cli.getServiceName(), AddServiceSpec::kName);
        std::thread srv_thread([&spec_srv]() {
            EXPECT_EQ(spec_srv.processFor(Duration::fromMilliseconds(500)), 1U);
        });
        const auto res = spec_cli.call(AddRequest { 17, 25 }, Duration::fromMilliseconds(500));
        srv_thread.join();
        ASSERT_TRUE(res.ok());
        EXPECT_EQ(res.value->sum, 42);
    }

    {
        ServiceServer<AddServiceSpec>::Option srv_opt {};
        srv_opt.max_clients = 4U;
        ServiceServer<AddServiceSpec> spec_srv(srv_opt);
        ServiceClient<AddServiceSpec>::Option cli_opt {};
        cli_opt.max_in_flight = 4U;
        ServiceClient<AddServiceSpec> spec_cli(cli_opt);
        EXPECT_TRUE(spec_srv.isRunning());
        EXPECT_TRUE(spec_cli.isConnected());
    }

    {
        const std::string name = uniqueSvc("no_default_pod");
        ServiceServer<NoDefaultPod, NoDefaultPod> srv(name);
        srv.setHandler([](const NoDefaultPod& req) {
            return ServiceResult<NoDefaultPod>::ok(NoDefaultPod(req.value * 3));
        });
        ServiceClient<NoDefaultPod, NoDefaultPod> cli(name);
        auto p = cli.callAsync(NoDefaultPod(14), Duration::fromMilliseconds(500));
        ASSERT_TRUE(p.ok());
        EXPECT_EQ(srv.process(), 1U);
        const auto res = p.value->wait();
        ASSERT_TRUE(res.ok());
        EXPECT_EQ(res.value->value, 42);
    }

    {
        const std::string name = uniqueSvc("trigger");
        ServiceServer<TriggerServiceSpec> srv(name);
        ServicePeerInfo observed_peer {};
        std::int64_t counter = 0;
        srv.setHandler([&observed_peer, &counter](const ServiceEmpty&, const ServicePeerInfo& peer) {
            observed_peer = peer;
            return ServiceResult<AddResponse>::ok(AddResponse { ++counter });
        });

        ServiceClient<TriggerServiceSpec>::Option cli_opt {};
        cli_opt.max_in_flight = 2U;
        ServiceClient<TriggerServiceSpec> cli(name, cli_opt);
        auto p = cli.callAsync(ServiceEmpty {}, Duration::fromMilliseconds(500));
        ASSERT_TRUE(p.ok());
        EXPECT_EQ(srv.process(), 1U);
        const auto res = p.value->wait();
        ASSERT_TRUE(res.ok());
        EXPECT_EQ(res.value->sum, 1);
        EXPECT_EQ(observed_peer.pid, ::getpid());
        EXPECT_EQ(observed_peer.uid, ::geteuid());
        EXPECT_EQ(observed_peer.gid, ::getegid());
        EXPECT_EQ(srv.getRequestCount(), 1ULL);
        EXPECT_EQ(srv.getResponseCount(), 1ULL);
        EXPECT_EQ(srv.getErrorCount(), 0ULL);
        EXPECT_EQ(srv.getConnectedClientCount(), 1U);
    }

    {
        const std::string common_prefix =
            "robot/subsystem/very_long_namespace_prefix_exceeding_sixty_four_bytes/"
            + uniqueTestName("long");
        const std::string name_a = common_prefix + "_endpoint_alpha";
        const std::string name_b = common_prefix + "_endpoint_beta";
        ASSERT_GT(name_a.size(), 64U);

        ServiceServer<AddServiceSpec>::Option opt {};
        ServiceServer<AddServiceSpec> srv_a(name_a, opt);
        ServiceServer<AddServiceSpec> srv_b(name_b, opt);
        srv_a.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });
        srv_b.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a * r.b });
        });

        ServiceClient<AddServiceSpec> cli_a(name_a);
        ServiceClient<AddServiceSpec> cli_b(name_b);
        auto pa = cli_a.callAsync(AddRequest { 6, 7 }, Duration::fromMilliseconds(500));
        auto pb = cli_b.callAsync(AddRequest { 6, 7 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(pa.ok());
        ASSERT_TRUE(pb.ok());
        EXPECT_EQ(srv_a.process(), 1U);
        EXPECT_EQ(srv_b.process(), 1U);
        EXPECT_EQ(pa.value->wait().value->sum, 13);
        EXPECT_EQ(pb.value->wait().value->sum, 42);
    }

    {
        const std::string name = uniqueSvc("large_pod");
        ServiceServer<LargePodPayload, LargePodPayload> srv(name);
        srv.setHandler([](const LargePodPayload& req) {
            LargePodPayload resp = req;
            resp.words[0] += 100ULL;
            resp.words[31] += 200ULL;
            return ServiceResult<LargePodPayload>::ok(resp);
        });
        ServiceClient<LargePodPayload, LargePodPayload> cli(name);
        LargePodPayload req {};
        req.words[0] = 7ULL;
        req.words[31] = 9ULL;
        auto p = cli.callAsync(req, Duration::fromMilliseconds(500));
        ASSERT_TRUE(p.ok());
        EXPECT_EQ(srv.process(), 1U);
        const auto res = p.value->wait();
        ASSERT_TRUE(res.ok());
        EXPECT_EQ(res.value->words[0], 107ULL);
        EXPECT_EQ(res.value->words[31], 209ULL);

        srv.setHandler([](const LargePodPayload&) {
            return ServiceResult<LargePodPayload>::fail(
                ServiceError::ServiceFailed,
                "large_pod_error_text"
            );
        });
        auto pe = cli.callAsync(req, Duration::fromMilliseconds(500));
        ASSERT_TRUE(pe.ok());
        EXPECT_EQ(srv.process(), 1U);
        const auto err_res = pe.value->wait();
        EXPECT_FALSE(err_res.ok());
        EXPECT_EQ(err_res.error, ServiceError::ServiceFailed);
        EXPECT_EQ(err_res.message(), "large_pod_error_text");
    }
}

TEST(IpcServiceTest, FlatBuffersSerializedRoundTripAndLimits)
{
    const std::string name = uniqueSvc("fbs_log");
    ServiceServer<LogT, LogT>::Option srv_opt {};
    srv_opt.max_request_bytes = 2048U;
    srv_opt.max_response_bytes = 2048U;
    ServiceServer<LogT, LogT> srv(name, srv_opt);

    srv.setHandler([](const LogT& req) {
        LogT resp;
        resp.monotonic_us = req.monotonic_us + 1ULL;
        resp.level = LogSeverity_Info;
        resp.tag = "echo:" + req.tag;
        resp.message = "ack:" + req.message;
        return ServiceResult<LogT>::ok(std::move(resp));
    });

    ServiceClient<LogT, LogT>::Option cli_opt {};
    cli_opt.max_request_bytes = 4096U;
    cli_opt.max_response_bytes = 2048U;
    ServiceClient<LogT, LogT> cli(name, cli_opt);

    LogT req;
    req.monotonic_us = 999ULL;
    req.level = LogSeverity_Warn;
    req.tag = "planner";
    req.message = "replan requested with variable length text";

    auto p1 = cli.callAsync(req, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p1.ok());
    EXPECT_EQ(srv.process(), 1U);
    const auto r1 = p1.value->wait();
    ASSERT_TRUE(r1.ok());
    EXPECT_EQ(r1.value->monotonic_us, 1000ULL);
    EXPECT_EQ(r1.value->level, LogSeverity_Info);
    EXPECT_EQ(r1.value->tag, "echo:planner");
    EXPECT_EQ(r1.value->message, "ack:replan requested with variable length text");

    LogT huge_req;
    huge_req.tag = "oversized";
    huge_req.message = std::string(5000U, 'A');
    const auto r_ser = cli.call(huge_req, Duration::fromMilliseconds(200));
    EXPECT_FALSE(r_ser.ok());
    EXPECT_EQ(r_ser.error, ServiceError::SerializeError);

    LogT mid_req;
    mid_req.tag = "mid";
    mid_req.message = std::string(3000U, 'B');
    auto p_big_req = cli.callAsync(mid_req, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p_big_req.ok());
    EXPECT_EQ(srv.process(), 1U);
    const auto r_big_req = p_big_req.value->wait();
    EXPECT_FALSE(r_big_req.ok());
    EXPECT_EQ(r_big_req.error, ServiceError::PayloadTooLarge);

    srv.setHandler([](const LogT&) {
        LogT big;
        big.tag = "srv";
        big.message = std::string(3000U, 'C');
        return ServiceResult<LogT>::ok(std::move(big));
    });
    auto p_srv_ser = cli.callAsync(req, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p_srv_ser.ok());
    EXPECT_EQ(srv.process(), 1U);
    const auto r_srv_ser = p_srv_ser.value->wait();
    EXPECT_FALSE(r_srv_ser.ok());
    EXPECT_EQ(r_srv_ser.error, ServiceError::SerializeError);

    srv.setHandler([](const LogT&) {
        LogT med;
        med.tag = "srv";
        med.message = std::string(512U, 'D');
        return ServiceResult<LogT>::ok(std::move(med));
    });
    ServiceClient<LogT, LogT>::Option small_cli_opt {};
    small_cli_opt.max_request_bytes = 512U;
    small_cli_opt.max_response_bytes = 256U;
    ServiceClient<LogT, LogT> small_cli(name, small_cli_opt);
    auto p_small = small_cli.callAsync(req, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p_small.ok());
    EXPECT_EQ(srv.process(), 1U);
    const auto r_small = p_small.value->wait();
    EXPECT_FALSE(r_small.ok());
    EXPECT_EQ(r_small.error, ServiceError::PayloadTooLarge);
}

TEST(IpcServiceTest, HandlerErrorsExceptionsUnsetAndSelfStop)
{
    const std::string name = uniqueSvc("errors");
    ServiceServer<AddRequest, AddResponse> srv(name);
    ServiceClient<AddRequest, AddResponse> cli(name);

    auto p0 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p0.ok());
    EXPECT_EQ(srv.process(), 1U);
    auto r0 = p0.value->wait();
    EXPECT_FALSE(r0.ok());
    EXPECT_EQ(r0.error, ServiceError::ServiceFailed);
    EXPECT_FALSE(r0.message().empty());

    srv.setHandler(ServiceServer<AddRequest, AddResponse>::Handler {});
    srv.clearHandler();

    srv.setHandler([](const AddRequest& r) {
        if (r.a < 0)
        {
            return ServiceResult<AddResponse>::fail(ServiceError::ServiceFailed, "negative input");
        }
        return ServiceResult<AddResponse>::fail(ServiceError::ServiceFailed);
    });
    auto p1 = cli.callAsync(AddRequest { -1, 2 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p1.ok());
    EXPECT_EQ(srv.process(), 1U);
    auto r1 = p1.value->wait();
    EXPECT_EQ(r1.error, ServiceError::ServiceFailed);
    EXPECT_EQ(r1.message(), "negative input");

    auto p2 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p2.ok());
    EXPECT_EQ(srv.process(), 1U);
    auto r2 = p2.value->wait();
    EXPECT_EQ(r2.error, ServiceError::ServiceFailed);
    EXPECT_TRUE(r2.message().empty());

    srv.setHandler([](const AddRequest&) -> ServiceResult<AddResponse> {
        throw std::runtime_error("handler exploded");
    });
    auto p3 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p3.ok());
    EXPECT_EQ(srv.process(), 1U);
    auto r3 = p3.value->wait();
    EXPECT_EQ(r3.error, ServiceError::ServiceFailed);
    EXPECT_EQ(r3.message(), "handler exploded");

    srv.setHandler([](const AddRequest&) -> ServiceResult<AddResponse> { throw 12345; });
    auto p4 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p4.ok());
    EXPECT_EQ(srv.process(), 1U);
    auto r4 = p4.value->wait();
    EXPECT_EQ(r4.error, ServiceError::ServiceFailed);
    EXPECT_EQ(r4.message(), "unknown service handler exception");

    srv.setHandler([](const AddRequest&) -> ServiceResult<AddResponse> {
        return ServiceResult<AddResponse> {};
    });
    auto p5 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p5.ok());
    EXPECT_EQ(srv.process(), 1U);
    auto r5 = p5.value->wait();
    EXPECT_EQ(r5.error, ServiceError::ServiceFailed);
    EXPECT_EQ(srv.getErrorCount(), 6ULL);

    srv.setHandler([&srv](const AddRequest&) {
        srv.stop();
        return ServiceResult<AddResponse>::ok(AddResponse { 0 });
    });
    auto p6 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p6.ok());
    EXPECT_EQ(srv.process(), 1U);
    EXPECT_FALSE(srv.isRunning());
    auto r6 = p6.value->wait();
    EXPECT_EQ(r6.error, ServiceError::Transport);
}

TEST(IpcServiceTest, CallOptionalAndCallResilientRetryPolicies)
{
    const std::string name = uniqueSvc("resilient");
    ServiceClient<AddRequest, AddResponse> cli(name);

    EXPECT_FALSE(cli.callOptional(AddRequest { 1, 2 }, Duration::fromMilliseconds(30)).has_value());

    const auto r_zero = cli.callResilient(AddRequest { 1, 2 }, Duration::zero());
    EXPECT_EQ(r_zero.error, ServiceError::NoServer);

    std::atomic<bool> stop_srv { false };
    std::thread delayed_srv([&name, &stop_srv]() {
        mar::osal::sleepFor(Duration::fromMilliseconds(35));
        ServiceServer<AddRequest, AddResponse> srv(name);
        srv.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });
        while (!stop_srv.load(std::memory_order_acquire))
        {
            (void)srv.processFor(Duration::fromMilliseconds(20));
        }
    });

    RetryConfig retry {};
    retry.max_retries = 8U;
    retry.initial_backoff = Duration::fromMilliseconds(10);
    retry.max_backoff = Duration::fromMilliseconds(30);
    const auto r_ok =
        cli.callResilient(AddRequest { 10, 32 }, Duration::fromMilliseconds(600), retry);
    ASSERT_TRUE(r_ok.ok());
    EXPECT_EQ(r_ok.value->sum, 42);

    const auto opt_ok = cli.callOptional(AddRequest { 3, 4 }, Duration::fromMilliseconds(300));
    ASSERT_TRUE(opt_ok.has_value());
    EXPECT_EQ(opt_ok->sum, 7);

    stop_srv.store(true, std::memory_order_release);
    delayed_srv.join();

    {
        const std::string perm_name = uniqueSvc("perm_fail");
        ServiceServer<AddRequest, AddResponse> srv(perm_name);
        std::atomic<int> calls { 0 };
        srv.setHandler([&calls](const AddRequest&) {
            calls.fetch_add(1, std::memory_order_relaxed);
            return ServiceResult<AddResponse>::fail(ServiceError::ServiceFailed, "permanent");
        });
        std::thread srv_thread([&srv]() {
            (void)srv.processFor(Duration::fromMilliseconds(300));
        });

        ServiceClient<AddRequest, AddResponse> pcli(perm_name);
        const MonotonicTimePoint t0 = MonotonicTimePoint::now();
        const auto res = pcli.callResilient(AddRequest { 1, 1 }, Duration::fromMilliseconds(500));
        const Duration elapsed = MonotonicTimePoint::now() - t0;
        srv_thread.join();

        EXPECT_EQ(res.error, ServiceError::ServiceFailed);
        EXPECT_EQ(calls.load(), 1);
        EXPECT_LT(elapsed, Duration::fromMilliseconds(200));
    }

    {
        const std::string silent_name = uniqueSvc("silent");
        ServiceServer<AddRequest, AddResponse> silent_srv(silent_name);
        ServiceClient<AddRequest, AddResponse> scli(silent_name);

        EXPECT_FALSE(
            scli.callOptional(AddRequest { 1, 1 }, Duration::fromMilliseconds(20)).has_value()
        );

        RetryConfig fast_retry {};
        fast_retry.max_retries = 1U;
        fast_retry.initial_backoff = Duration::zero();
        fast_retry.max_backoff = Duration::zero();
        const auto r_to =
            scli.callResilient(AddRequest { 1, 1 }, Duration::fromMilliseconds(40), fast_retry);
        EXPECT_EQ(r_to.error, ServiceError::Timeout);

        ServiceClient<AddRequest, AddResponse> dead_cli(uniqueSvc("never_exists"));
        RetryConfig long_backoff {};
        long_backoff.max_retries = 5U;
        long_backoff.initial_backoff = Duration::fromMilliseconds(25);
        long_backoff.max_backoff = Duration::fromMilliseconds(20);
        const auto r_dead = dead_cli.callResilient(
            AddRequest { 1, 1 },
            Duration::fromMilliseconds(35),
            long_backoff
        );
        EXPECT_EQ(r_dead.error, ServiceError::NoServer);
    }
}

TEST(IpcServiceTest, CallAsyncPipeliningAbandonExpiryAndDetachedPendingCall)
{
    const std::string name = uniqueSvc("async");
    ServiceServer<AddRequest, AddResponse> srv(name);
    srv.setHandler([](const AddRequest& r) {
        return ServiceResult<AddResponse>::ok(AddResponse { r.a * 10 + r.b });
    });

    ServiceClient<AddRequest, AddResponse>::Option cli_opt {};
    cli_opt.max_in_flight = 3U;
    ServiceClient<AddRequest, AddResponse> cli(name, cli_opt);

    PendingCall<AddResponse> empty_pending;
    EXPECT_FALSE(empty_pending.valid());
    EXPECT_EQ(empty_pending.getRequestID(), 0ULL);
    EXPECT_FALSE(empty_pending.isExpired());
    EXPECT_FALSE(empty_pending.check().has_value());
    EXPECT_EQ(empty_pending.wait().error, ServiceError::InvalidState);

    auto p1 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
    auto p2 = cli.callAsync(AddRequest { 3, 4 }, Duration::fromMilliseconds(500));
    auto p3 = cli.callAsync(AddRequest { 5, 6 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p1.ok());
    ASSERT_TRUE(p2.ok());
    ASSERT_TRUE(p3.ok());
    EXPECT_EQ(cli.getInFlightCount(), 3U);
    EXPECT_GT(p1.value->getRequestID(), 0ULL);
    EXPECT_FALSE(p1.value->check().has_value());

    auto p4 = cli.callAsync(AddRequest { 7, 8 }, Duration::fromMilliseconds(500));
    EXPECT_FALSE(p4.ok());
    EXPECT_EQ(p4.error, ServiceError::QueueFull);

    p2.value.reset();
    EXPECT_EQ(cli.getInFlightCount(), 2U);

    auto p5 = cli.callAsync(AddRequest { 9, 1 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p5.ok());
    EXPECT_EQ(cli.getInFlightCount(), 3U);

    EXPECT_EQ(srv.process(1U), 1U);
    EXPECT_TRUE(cli.checkConnection());
    EXPECT_EQ(srv.process(16U), 3U);

    const auto r3 = p3.value->check();
    ASSERT_TRUE(r3.has_value());
    ASSERT_TRUE(r3->ok());
    EXPECT_EQ(r3->value->sum, 56);

    const auto r1 = p1.value->check();
    ASSERT_TRUE(r1.has_value());
    ASSERT_TRUE(r1->ok());
    EXPECT_EQ(r1->value->sum, 12);

    const auto r5 = p5.value->wait();
    ASSERT_TRUE(r5.ok());
    EXPECT_EQ(r5.value->sum, 91);
    EXPECT_EQ(cli.getInFlightCount(), 0U);
    EXPECT_FALSE(p5.value->valid());

    auto pm1 = cli.callAsync(AddRequest { 2, 3 }, Duration::fromMilliseconds(500));
    auto pm2 = cli.callAsync(AddRequest { 4, 5 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(pm1.ok());
    ASSERT_TRUE(pm2.ok());
    PendingCall<AddResponse> moved_call(std::move(*pm1.value));
    EXPECT_FALSE(pm1.value->valid());
    EXPECT_TRUE(moved_call.valid());
    moved_call = std::move(*pm2.value);
    EXPECT_EQ(cli.getInFlightCount(), 1U);
    EXPECT_EQ(srv.process(16U), 2U);
    const auto rm2 = moved_call.wait();
    ASSERT_TRUE(rm2.ok());
    EXPECT_EQ(rm2.value->sum, 45);
    EXPECT_EQ(cli.getInFlightCount(), 0U);

    auto p_exp = cli.callAsync(AddRequest { 1, 1 }, Duration::fromMilliseconds(15));
    ASSERT_TRUE(p_exp.ok());
    mar::osal::sleepFor(Duration::fromMilliseconds(25));
    EXPECT_TRUE(p_exp.value->isExpired());
    const auto r_exp = p_exp.value->check();
    ASSERT_TRUE(r_exp.has_value());
    EXPECT_EQ(r_exp->error, ServiceError::Timeout);
    EXPECT_EQ(cli.getInFlightCount(), 0U);
    EXPECT_EQ(srv.process(16U), 1U);

    PendingCall<AddResponse> detached;
    {
        ServiceClient<AddRequest, AddResponse> temp_cli(name);
        auto pd = temp_cli.callAsync(AddRequest { 8, 8 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(pd.ok());
        detached = std::move(*pd.value);
    }
    EXPECT_EQ(srv.process(16U), 1U);
    const auto rd = detached.wait();
    ASSERT_TRUE(rd.ok());
    EXPECT_EQ(rd.value->sum, 88);
}

TEST(IpcServiceTest, WaitSetSingleSlotIntegrationWithMultipleClients)
{
    const std::string name = uniqueSvc("waitset");
    ServiceServer<AddRequest, AddResponse> srv(name);
    srv.setHandler([](const AddRequest& r) {
        return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
    });

    Event wake_evt;
    WaitSet<4> ws;
    ASSERT_TRUE(ws.addFD(srv.getWaitFD(), EventMask::Readable, 100U));
    ASSERT_TRUE(ws.add(wake_evt, 200U));
    EXPECT_EQ(ws.getSize(), 2U);

    std::vector<ServiceClient<AddRequest, AddResponse>> clients;
    for (int i = 0; i < 4; ++i)
    {
        clients.emplace_back(name);
        ASSERT_TRUE(clients.back().isConnected());
    }
    EXPECT_EQ(ws.getSize(), 2U);

    std::vector<PendingCall<AddResponse>> pendings;
    for (int i = 0; i < 4; ++i)
    {
        auto p = clients[static_cast<std::size_t>(i)].callAsync(
            AddRequest { i, 10 },
            Duration::fromMilliseconds(500)
        );
        ASSERT_TRUE(p.ok());
        pendings.push_back(std::move(*p.value));
    }

    std::size_t total_handled = 0U;
    for (int iter = 0; iter < 10 && total_handled < 4U; ++iter)
    {
        const auto wres = ws.waitFor(Duration::fromMilliseconds(100));
        ASSERT_EQ(wres.status, WaitStatus::Ready);
        for (const auto& ev: wres.events)
        {
            if (ev.tag == 100U)
            {
                total_handled += srv.process();
            }
        }
    }
    EXPECT_EQ(total_handled, 4U);
    EXPECT_EQ(srv.getConnectedClientCount(), 4U);

    ASSERT_TRUE(ws.addFD(clients[0].getWaitFD(), EventMask::Readable, 300U));
    const auto cli_ready = ws.waitFor(Duration::fromMilliseconds(100));
    ASSERT_EQ(cli_ready.status, WaitStatus::Ready);
    bool saw_client = false;
    for (const auto& ev: cli_ready.events)
    {
        if (ev.tag == 300U)
        {
            saw_client = true;
        }
    }
    EXPECT_TRUE(saw_client);
    ASSERT_TRUE(ws.removeFD(clients[0].getWaitFD()));

    for (int i = 0; i < 4; ++i)
    {
        const auto r = pendings[static_cast<std::size_t>(i)].check();
        ASSERT_TRUE(r.has_value());
        ASSERT_TRUE(r->ok());
        EXPECT_EQ(r->value->sum, i + 10);
    }

    ASSERT_TRUE(ws.removeFD(srv.getWaitFD()));
}

TEST(IpcServiceTest, ConnectionLifecycleMaxClientsReconnectAndMoveSemantics)
{
    const std::string name = uniqueSvc("lifecycle");

    ServiceClient<AddRequest, AddResponse>::Option no_auto {};
    no_auto.auto_connect = false;
    ServiceClient<AddRequest, AddResponse> cli(name, no_auto);
    EXPECT_FALSE(cli.isConnected());
    EXPECT_FALSE(cli.checkConnection());
    EXPECT_EQ(cli.getWaitFD(), -1);
    EXPECT_EQ(
        cli.call(AddRequest { 1, 2 }, Duration::fromMilliseconds(50)).error,
        ServiceError::NoServer
    );
    EXPECT_FALSE(cli.waitForService(Duration::fromMilliseconds(20)));

    {
        ServiceServer<AddRequest, AddResponse>::Option srv_opt {};
        srv_opt.max_clients = 2U;
        ServiceServer<AddRequest, AddResponse> srv(name, srv_opt);
        srv.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });

        EXPECT_TRUE(cli.waitForService(Duration::fromMilliseconds(100)));
        EXPECT_TRUE(cli.waitForService(Duration::zero()));
        EXPECT_TRUE(cli.isConnected());
        EXPECT_TRUE(cli.checkConnection());
        EXPECT_GE(cli.getWaitFD(), 0);

        auto cli2 = std::make_unique<ServiceClient<AddRequest, AddResponse>>(name);
        ASSERT_TRUE(cli2->isConnected());

        EXPECT_EQ(srv.process(0U), 0U);
        EXPECT_EQ(srv.processFor(Duration::fromMilliseconds(10), 0U), 0U);
        EXPECT_EQ(srv.processFor(Duration::zero()), 0U);
        EXPECT_EQ(srv.getConnectedClientCount(), 2U);

        ServiceClient<AddRequest, AddResponse> cli3(name);
        EXPECT_EQ(srv.process(), 0U);
        EXPECT_EQ(srv.getConnectedClientCount(), 2U);
        EXPECT_FALSE(cli3.checkConnection());

        cli2.reset();
        EXPECT_EQ(srv.process(), 0U);
        EXPECT_EQ(srv.getConnectedClientCount(), 1U);

        ASSERT_TRUE(cli3.tryReconnect());
        auto p3 = cli3.callAsync(AddRequest { 5, 6 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(p3.ok());
        EXPECT_EQ(srv.process(), 1U);
        ASSERT_TRUE(p3.value->wait().ok());
        EXPECT_EQ(srv.getConnectedClientCount(), 2U);

        srv.stop();
        srv.stop();
        EXPECT_FALSE(srv.isRunning());
        EXPECT_EQ(srv.getWaitFD(), -1);
        EXPECT_EQ(srv.process(), 0U);
        EXPECT_EQ(srv.processFor(Duration::fromMilliseconds(10)), 0U);
        EXPECT_EQ(
            cli3.call(AddRequest { 1, 1 }, Duration::fromMilliseconds(50)).error,
            ServiceError::NoServer
        );

        ServiceServer<AddRequest, AddResponse> srv2(name);
        srv2.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b + 100 });
        });
        auto p_reconn = cli3.callAsync(AddRequest { 2, 3 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(p_reconn.ok());
        EXPECT_EQ(srv2.process(), 1U);
        const auto r_reconn = p_reconn.value->wait();
        ASSERT_TRUE(r_reconn.ok());
        EXPECT_EQ(r_reconn.value->sum, 105);

        srv2.stop();
        ServiceServer<AddRequest, AddResponse> srv3(name);
        srv3.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b + 200 });
        });
        auto p_reconn2 = cli3.callAsync(AddRequest { 2, 3 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(p_reconn2.ok());
        EXPECT_EQ(srv3.process(), 1U);
        const auto r_reconn2 = p_reconn2.value->wait();
        ASSERT_TRUE(r_reconn2.ok());
        EXPECT_EQ(r_reconn2.value->sum, 205);

        ServiceServer<AddRequest, AddResponse> moved_srv(std::move(srv3));
        EXPECT_FALSE(srv3.isRunning());
        EXPECT_TRUE(moved_srv.isRunning());

        ServiceServer<AddRequest, AddResponse> target_srv(uniqueSvc("move_target"));
        target_srv = std::move(moved_srv);
        EXPECT_FALSE(moved_srv.isRunning());
        EXPECT_TRUE(target_srv.isRunning());
        EXPECT_EQ(target_srv.getServiceName(), name);

        ServiceClient<AddRequest, AddResponse> moved_cli(std::move(cli3));
        EXPECT_FALSE(cli3.isConnected());
        EXPECT_FALSE(cli3.checkConnection());
        EXPECT_FALSE(cli3.tryReconnect());
        EXPECT_FALSE(cli3.waitForService(Duration::fromMilliseconds(10)));
        EXPECT_EQ(cli3.getWaitFD(), -1);
        EXPECT_EQ(cli3.getInFlightCount(), 0U);
        EXPECT_EQ(
            cli3.call(AddRequest { 1, 1 }, Duration::fromMilliseconds(50)).error,
            ServiceError::InvalidState
        );
        EXPECT_EQ(
            cli3.callResilient(AddRequest { 1, 1 }, Duration::fromMilliseconds(50)).error,
            ServiceError::InvalidState
        );

        auto pm = moved_cli.callAsync(AddRequest { 7, 8 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(pm.ok());
        EXPECT_EQ(target_srv.process(), 1U);
        const auto rm = pm.value->wait();
        ASSERT_TRUE(rm.ok());
        EXPECT_EQ(rm.value->sum, 215);
    }

    {
        const std::string drop_name = uniqueSvc("mid_drop");
        auto srv = std::make_unique<ServiceServer<AddRequest, AddResponse>>(drop_name);
        ServiceClient<AddRequest, AddResponse> drop_cli(drop_name);
        ASSERT_TRUE(drop_cli.isConnected());
        EXPECT_EQ(srv->process(), 0U);
        EXPECT_EQ(srv->getConnectedClientCount(), 1U);

        std::thread killer([&srv]() {
            mar::osal::sleepFor(Duration::fromMilliseconds(20));
            srv->stop();
        });
        const MonotonicTimePoint t0 = MonotonicTimePoint::now();
        const auto res = drop_cli.call(AddRequest { 1, 2 }, Duration::fromMilliseconds(1000));
        const Duration elapsed = MonotonicTimePoint::now() - t0;
        killer.join();

        EXPECT_EQ(res.error, ServiceError::Transport);
        EXPECT_LT(elapsed, Duration::fromMilliseconds(400));
    }
}

TEST(IpcServiceTest, ContractMismatchAndWireProtocolHardening)
{
    {
        const std::string name = uniqueSvc("mismatch");
        ServiceServer<AddRequest, AddResponse> srv(name);
        srv.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });

        ServiceClient<AltRequest, AddResponse> small_wrong(name);
        ServiceClient<LargePodPayload, AddResponse> large_wrong(name);

        auto ps = small_wrong.callAsync(AltRequest { 1U }, Duration::fromMilliseconds(500));
        auto pl = large_wrong.callAsync(LargePodPayload {}, Duration::fromMilliseconds(500));
        ASSERT_TRUE(ps.ok());
        ASSERT_TRUE(pl.ok());
        EXPECT_EQ(srv.process(), 2U);

        EXPECT_EQ(ps.value->wait().error, ServiceError::ContractMismatch);
        EXPECT_EQ(pl.value->wait().error, ServiceError::ContractMismatch);
        EXPECT_EQ(srv.getErrorCount(), 2ULL);
    }

    {
        const std::string pod_name = uniqueSvc("raw_pod_srv");
        ServiceServer<AddRequest, AddResponse> pod_srv(pod_name);
        pod_srv.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });

        const int raw = connectRawServiceSocket(pod_name);
        ASSERT_GE(raw, 0);

        using Header = mar::comm::ipc::details::service_frame_header_t;
        using Kind = mar::comm::ipc::details::service_frame_kind_t;

        auto recvErrFrame = [](int fd, Header& out_hdr) {
            char msg_buf[128] {};
            struct iovec iov[2] = { { &out_hdr, sizeof(out_hdr) }, { msg_buf, sizeof(msg_buf) } };
            struct msghdr m {};
            m.msg_iov = iov;
            m.msg_iovlen = 2U;
            return ::recvmsg(fd, &m, 0);
        };

        {
            Header bad {};
            bad.magic = 0xDEADBEEFU;
            bad.kind = static_cast<std::uint8_t>(Kind::Request);
            bad.request_id = 1ULL;
            ASSERT_EQ(sendRawIovFrame(raw, bad), static_cast<ssize_t>(sizeof(bad)));
            EXPECT_EQ(pod_srv.process(), 1U);
            Header rep {};
            ASSERT_GE(recvErrFrame(raw, rep), static_cast<ssize_t>(sizeof(rep)));
            EXPECT_EQ(rep.error, static_cast<std::uint8_t>(ServiceError::DeserializeError));
        }

        {
            Header bad_sz {};
            bad_sz.kind = static_cast<std::uint8_t>(Kind::Request);
            bad_sz.request_id = 2ULL;
            bad_sz.contract_hash = ServiceServer<AddRequest, AddResponse>::kContractHash;
            bad_sz.payload_size = 4U;
            std::uint32_t body = 99U;
            ASSERT_GT(sendRawIovFrame(raw, bad_sz, &body, sizeof(body)), 0);
            EXPECT_EQ(pod_srv.process(), 1U);
            Header rep {};
            ASSERT_GE(recvErrFrame(raw, rep), static_cast<ssize_t>(sizeof(rep)));
            EXPECT_EQ(rep.error, static_cast<std::uint8_t>(ServiceError::DeserializeError));
        }

        {
            char tiny[8] {};
            ASSERT_EQ(::send(raw, tiny, sizeof(tiny), MSG_NOSIGNAL), 8);
            EXPECT_EQ(pod_srv.process(), 0U);
            EXPECT_EQ(pod_srv.getConnectedClientCount(), 0U);
        }
        ::close(raw);

        const std::string fbs_name = uniqueSvc("raw_fbs_srv");
        ServiceServer<LogT, LogT> fbs_srv(fbs_name);
        fbs_srv.setHandler([](const LogT& r) { return ServiceResult<LogT>::ok(r); });
        const int raw_fbs = connectRawServiceSocket(fbs_name);
        ASSERT_GE(raw_fbs, 0);
        {
            Header corrupt {};
            corrupt.kind = static_cast<std::uint8_t>(Kind::Request);
            corrupt.request_id = 5ULL;
            corrupt.contract_hash = ServiceServer<LogT, LogT>::kContractHash;
            corrupt.payload_size = 16U;
            std::array<std::uint8_t, 16U> garbage {};
            garbage.fill(0xFFU);
            ASSERT_GT(sendRawIovFrame(raw_fbs, corrupt, garbage.data(), garbage.size()), 0);
            EXPECT_EQ(fbs_srv.process(), 1U);
            Header rep {};
            ASSERT_GE(recvErrFrame(raw_fbs, rep), static_cast<ssize_t>(sizeof(rep)));
            EXPECT_EQ(rep.error, static_cast<std::uint8_t>(ServiceError::DeserializeError));
        }
        ::close(raw_fbs);
    }

    runClientWireFaultSuite<AddResponse>("raw_cli_pod");
    runClientWireFaultSuite<LogT>("raw_cli_fbs");
}

TEST(IpcServiceTest, MultiProcessForkIpcAndSigkillCrashRecovery)
{
    const std::string name = uniqueSvc("multiprocess");
    const pid_t parent_pid = ::getpid();

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0)
    {
        ServiceServer<AddRequest, AddResponse> srv(name);
        srv.setHandler([parent_pid](const AddRequest& req, const ServicePeerInfo& peer) {
            if (peer.pid != parent_pid)
            {
                return ServiceResult<AddResponse>::fail(
                    ServiceError::ServiceFailed,
                    "unexpected peer pid"
                );
            }
            return ServiceResult<AddResponse>::ok(AddResponse { req.a * 100 + req.b });
        });
        for (;;)
        {
            (void)srv.processFor(Duration::fromMilliseconds(50));
        }
    }

    ServiceClient<AddRequest, AddResponse> cli(name);
    ASSERT_TRUE(cli.waitForService(Duration::fromMilliseconds(1000)));

    for (std::int64_t i = 1; i <= 5; ++i)
    {
        const auto res = cli.call(AddRequest { i, i + 1 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(res.ok()) << toString(res.error) << ": " << res.message();
        EXPECT_EQ(res.value->sum, i * 100 + (i + 1));
    }

    ASSERT_EQ(::kill(child, SIGKILL), 0);
    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFSIGNALED(status));
    EXPECT_EQ(WTERMSIG(status), SIGKILL);

    ServiceServer<AddRequest, AddResponse> recovered_srv(name);
    recovered_srv.setHandler([](const AddRequest& req) {
        return ServiceResult<AddResponse>::ok(AddResponse { req.a + req.b + 1000 });
    });

    auto p = cli.callAsync(AddRequest { 4, 5 }, Duration::fromMilliseconds(500));
    ASSERT_TRUE(p.ok());
    EXPECT_EQ(recovered_srv.process(), 1U);
    const auto r = p.value->wait();
    ASSERT_TRUE(r.ok());
    EXPECT_EQ(r.value->sum, 1009);
}

TEST(IpcServiceTest, TransportDisconnectBackpressureAndSocketLimitEdgeCases)
{
    {
        const std::string name = uniqueSvc("srv_epipe");
        ServiceServer<AddRequest, AddResponse> srv(name);
        srv.setHandler([](const AddRequest& r) {
            if (r.a < 0)
            {
                return ServiceResult<AddResponse>::fail(ServiceError::ServiceFailed, "err");
            }
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });

        {
            ServiceClient<AddRequest, AddResponse> cli_ok(name);
            auto p = cli_ok.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
            ASSERT_TRUE(p.ok());
        }
        EXPECT_EQ(srv.process(), 0U);
        EXPECT_EQ(srv.getConnectedClientCount(), 0U);
        EXPECT_EQ(srv.getErrorCount(), 1ULL);

        {
            ServiceClient<AddRequest, AddResponse> cli_err(name);
            auto p = cli_err.callAsync(AddRequest { -1, 2 }, Duration::fromMilliseconds(500));
            ASSERT_TRUE(p.ok());
        }
        EXPECT_EQ(srv.process(), 0U);
        EXPECT_EQ(srv.getConnectedClientCount(), 0U);
        EXPECT_EQ(srv.getErrorCount(), 2ULL);
    }

    {
        const std::string name = uniqueSvc("cli_epipe_inflight");
        ServiceServer<AddRequest, AddResponse> srv(name);
        ServiceClient<AddRequest, AddResponse> cli(name);
        ASSERT_TRUE(cli.isConnected());
        EXPECT_EQ(srv.process(), 0U);

        auto p1 = cli.callAsync(AddRequest { 1, 2 }, Duration::fromMilliseconds(500));
        ASSERT_TRUE(p1.ok());
        srv.stop();

        auto p2 = cli.callAsync(AddRequest { 3, 4 }, Duration::fromMilliseconds(500));
        EXPECT_FALSE(p2.ok());
        EXPECT_EQ(p2.error, ServiceError::Transport);
        EXPECT_EQ(p1.value->wait().error, ServiceError::Transport);
    }

    {
        const std::string name = uniqueSvc("emsgsize");
        ServiceServer<LogT, LogT> srv(name);
        ServiceClient<LogT, LogT> cli(name);
        ASSERT_TRUE(cli.isConnected());

        const int min_sndbuf = 2048;
        ASSERT_EQ(
            ::setsockopt(cli.getWaitFD(), SOL_SOCKET, SO_SNDBUF, &min_sndbuf, sizeof(min_sndbuf)),
            0
        );
        int actual_sndbuf = 0;
        socklen_t opt_len = sizeof(actual_sndbuf);
        ASSERT_EQ(::getsockopt(cli.getWaitFD(), SOL_SOCKET, SO_SNDBUF, &actual_sndbuf, &opt_len), 0);

        LogT over_sndbuf;
        over_sndbuf.tag = "huge";
        over_sndbuf.message = std::string(static_cast<std::size_t>(actual_sndbuf) + 1024U, 'X');
        const auto cli_res = cli.call(over_sndbuf, Duration::fromMilliseconds(200));
        EXPECT_EQ(cli_res.error, ServiceError::PayloadTooLarge);
    }

    {
        const std::string name = uniqueSvc("send_eagain");
        ServiceServer<LogT, LogT> srv(name);
        ServiceClient<LogT, LogT>::Option cli_opt {};
        cli_opt.max_in_flight = 256U;
        ServiceClient<LogT, LogT> cli(name, cli_opt);
        ASSERT_TRUE(cli.isConnected());

        LogT medium;
        medium.tag = "flood";
        medium.message = std::string(32'768U, 'Z');

        std::vector<PendingCall<LogT>> queued;
        bool saw_queue_full = false;
        for (std::size_t i = 0U; i < 200U; ++i)
        {
            auto p = cli.callAsync(medium, Duration::fromMilliseconds(200));
            if (!p.ok())
            {
                EXPECT_EQ(p.error, ServiceError::QueueFull);
                saw_queue_full = true;
                break;
            }
            queued.push_back(std::move(*p.value));
        }
        EXPECT_TRUE(saw_queue_full);
    }

    {
        ServiceServer<AddRequest, AddResponse> s1(uniqueSvc("moved_srv_getters"));
        ServiceServer<AddRequest, AddResponse> s2(std::move(s1));
        EXPECT_FALSE(s1.isRunning());
        EXPECT_EQ(s1.getWaitFD(), -1);
        EXPECT_TRUE(s1.getServiceName().empty());
        EXPECT_EQ(s1.getConnectedClientCount(), 0U);
        EXPECT_EQ(s1.getRequestCount(), 0ULL);
        EXPECT_EQ(s1.getResponseCount(), 0ULL);
        EXPECT_EQ(s1.getErrorCount(), 0ULL);
        EXPECT_EQ(s1.process(), 0U);
        EXPECT_EQ(s1.processFor(Duration::fromMilliseconds(5)), 0U);
        s1.stop();
        EXPECT_TRUE(s2.isRunning());
    }
}

TEST(IpcServiceTest, HalfClosePipelinedDrainAndCallResilientTimeoutSemantics)
{
    {
        const std::string name = uniqueSvc("half_close_pipe");
        ServiceServer<AddRequest, AddResponse> srv(name);
        srv.setHandler([](const AddRequest& r) {
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });

        const int raw = connectRawServiceSocket(name);
        ASSERT_GE(raw, 0);

        using Header = mar::comm::ipc::details::service_frame_header_t;
        using Kind = mar::comm::ipc::details::service_frame_kind_t;

        constexpr std::size_t kPipeline = 6U;
        for (std::size_t i = 1U; i <= kPipeline; ++i)
        {
            Header hdr {};
            hdr.kind = static_cast<std::uint8_t>(Kind::Request);
            hdr.request_id = i;
            hdr.contract_hash = ServiceServer<AddRequest, AddResponse>::kContractHash;
            hdr.payload_size = sizeof(AddRequest);
            AddRequest req { static_cast<std::int32_t>(i), 100 };
            ASSERT_GT(sendRawIovFrame(raw, hdr, &req, sizeof(req)), 0);
        }
        ASSERT_EQ(::shutdown(raw, SHUT_WR), 0);

        std::size_t total_served = 0U;
        for (int round = 0; round < 10 && total_served < kPipeline; ++round)
        {
            total_served += srv.process(2U);
        }
        EXPECT_EQ(total_served, kPipeline);
        EXPECT_EQ(srv.getResponseCount(), kPipeline);

        for (std::size_t i = 1U; i <= kPipeline; ++i)
        {
            Header rep_hdr {};
            AddResponse rep_body {};
            struct iovec iov[2] = {
                { &rep_hdr, sizeof(rep_hdr) },
                { &rep_body, sizeof(rep_body) },
            };
            struct msghdr m {};
            m.msg_iov = iov;
            m.msg_iovlen = 2U;
            ASSERT_EQ(
                ::recvmsg(raw, &m, 0),
                static_cast<ssize_t>(sizeof(rep_hdr) + sizeof(rep_body))
            );
            EXPECT_EQ(rep_hdr.request_id, i);
            EXPECT_EQ(rep_body.sum, static_cast<std::int32_t>(i) + 100);
        }
        (void)::close(raw);
    }

    {
        const std::string name = uniqueSvc("slow_non_idempotent");
        std::atomic<int> handler_calls { 0 };
        ServiceServer<AddRequest, AddResponse> srv(name);
        srv.setHandler([&](const AddRequest& r) {
            handler_calls.fetch_add(1, std::memory_order_relaxed);
            mar::osal::sleepFor(Duration::fromMilliseconds(45));
            return ServiceResult<AddResponse>::ok(AddResponse { r.a + r.b });
        });

        std::atomic<bool> stop_srv { false };
        std::thread srv_thread([&]() {
            while (!stop_srv.load(std::memory_order_acquire))
            {
                (void)srv.processFor(Duration::fromMilliseconds(10));
            }
        });

        ServiceClient<AddRequest, AddResponse> cli(name);
        const auto res = cli.callResilient(AddRequest { 20, 22 }, Duration::fromMilliseconds(120));
        ASSERT_TRUE(res.ok());
        EXPECT_EQ(res.value->sum, 42);
        EXPECT_EQ(handler_calls.load(), 1);

        stop_srv.store(true, std::memory_order_release);
        srv_thread.join();
    }
}

} // namespace
