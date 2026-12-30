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
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <vector>

// POSIX headers
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/msg/log_traits.hpp"
#include "miniawarch/miniawarch.hpp"
#include "utils.hpp"

namespace {

struct PODSample {
    std::uint64_t timestamp_ns { 0ULL };
    std::uint32_t seq { 0U };
    float values[3] { 0.0F, 0.0F, 0.0F };

    bool operator==(const PODSample&) const noexcept = default;
};

struct UnrelatedPOD {
    std::uint32_t id { 0U };
};

struct VarHeader {
    std::uint64_t timestamp_ns { 0ULL };
    std::uint32_t count { 0U };
    std::uint32_t flags { 0U };
};

struct TaggedVarHeader {
    static constexpr bool kRawVariable = true;
    std::uint64_t timestamp_ns { 0ULL };
    std::uint32_t byte_len { 0U };
};

template<typename PubT, typename ArgT>
concept CanPublishArgCpt = requires(PubT& pub, ArgT&& arg) {
    { pub.publish(std::forward<ArgT>(arg)) } -> std::convertible_to<bool>;
};

template<typename PubT, typename ArgT>
concept CanPublishWithAttachmentCpt =
    requires(PubT& pub, ArgT&& arg, std::span<const std::byte> att) {
        { pub.publish(std::forward<ArgT>(arg), att) } -> std::convertible_to<bool>;
    };

static_assert(std::is_same_v<mar::ZenohMode, mar::comm::web::ZenohMode>);
static_assert(std::is_same_v<mar::ZenohPayloadType, mar::comm::web::ZenohPayloadType>);
static_assert(std::is_same_v<mar::ZenohSampleMeta, mar::comm::web::ZenohSampleMeta>);
static_assert(std::is_same_v<mar::ZenohSession, mar::comm::web::ZenohSession>);
static_assert(
    std::is_same_v<mar::ZenohPublisher<PODSample>, mar::comm::web::ZenohPublisher<PODSample>>
);
static_assert(
    std::is_same_v<mar::ZenohSubscriber<PODSample>, mar::comm::web::ZenohSubscriber<PODSample>>
);

static_assert(
    mar::ZenohPublisher<mar::msg::LogT>::kPayloadType == mar::ZenohPayloadType::FlatBuffers
);
static_assert(mar::ZenohPublisher<PODSample>::kPayloadType == mar::ZenohPayloadType::RawPOD);
static_assert(
    mar::ZenohPublisher<mar::RawVariable<VarHeader>>::kPayloadType
    == mar::ZenohPayloadType::RawVariable
);
static_assert(
    mar::ZenohPublisher<TaggedVarHeader>::kPayloadType == mar::ZenohPayloadType::RawVariable
);
static_assert(
    mar::ZenohPublisher<std::vector<std::byte>>::kPayloadType == mar::ZenohPayloadType::ByteVector
);
static_assert(mar::ZenohPublisher<std::string>::kPayloadType == mar::ZenohPayloadType::UTF8String);
static_assert(
    mar::ZenohSubscriber<mar::msg::LogT>::getPayloadType() == mar::ZenohPayloadType::FlatBuffers
);
static_assert(mar::ZenohSubscriber<PODSample>::getPayloadType() == mar::ZenohPayloadType::RawPOD);

static_assert(mar::PublisherLikeCpt<mar::ZenohPublisher<PODSample>>);
static_assert(mar::PublisherLikeCpt<mar::ZenohPublisher<mar::msg::LogT>>);
static_assert(mar::PublisherLikeCpt<mar::ZenohPublisher<std::vector<std::byte>>>);
static_assert(mar::PublisherLikeCpt<mar::ZenohPublisher<std::string>>);
static_assert(!mar::PublisherLikeCpt<mar::ZenohPublisher<mar::RawVariable<VarHeader>>>);
static_assert(!mar::PublisherLikeCpt<mar::ZenohPublisher<TaggedVarHeader>>);

static_assert(mar::SubscriberLikeCpt<mar::ZenohSubscriber<PODSample>>);
static_assert(mar::SubscriberLikeCpt<mar::ZenohSubscriber<mar::msg::LogT>>);
static_assert(mar::SubscriberLikeCpt<mar::ZenohSubscriber<std::vector<std::byte>>>);
static_assert(mar::SubscriberLikeCpt<mar::ZenohSubscriber<std::string>>);
static_assert(!mar::SubscriberLikeCpt<mar::ZenohSubscriber<mar::RawVariable<VarHeader>>>);

static_assert(CanPublishArgCpt<mar::ZenohPublisher<PODSample>, const PODSample&>);
static_assert(CanPublishArgCpt<mar::ZenohPublisher<PODSample>, const mar::MemPool::ReadHandle&>);
static_assert(CanPublishArgCpt<mar::ZenohPublisher<PODSample>, std::span<const std::byte>>);
static_assert(CanPublishArgCpt<mar::ZenohPublisher<PODSample>, std::span<std::byte>>);
static_assert(!CanPublishArgCpt<mar::ZenohPublisher<PODSample>, const UnrelatedPOD&>);
static_assert(!CanPublishArgCpt<mar::ZenohPublisher<PODSample>, const std::vector<std::byte>&>);
static_assert(!CanPublishArgCpt<mar::ZenohPublisher<PODSample>, std::string_view>);

static_assert(CanPublishArgCpt<
              mar::ZenohPublisher<mar::RawVariable<VarHeader>>,
              const mar::MemPool::ReadHandle&>);
static_assert(
    CanPublishArgCpt<mar::ZenohPublisher<mar::RawVariable<VarHeader>>, std::span<const std::byte>>
);
static_assert(!CanPublishArgCpt<
              mar::ZenohPublisher<mar::RawVariable<VarHeader>>,
              const mar::RawVariable<VarHeader>&>);

static_assert(CanPublishArgCpt<mar::ZenohPublisher<std::string>, const std::string&>);
static_assert(CanPublishArgCpt<mar::ZenohPublisher<std::string>, std::string_view>);
static_assert(CanPublishArgCpt<mar::ZenohPublisher<std::string>, const char*>);
static_assert(CanPublishArgCpt<mar::ZenohPublisher<std::string>, const char (&)[6]>);
static_assert(CanPublishWithAttachmentCpt<mar::ZenohPublisher<std::string>, const std::string&>);
static_assert(CanPublishWithAttachmentCpt<mar::ZenohPublisher<std::string>, std::string_view>);
static_assert(CanPublishWithAttachmentCpt<mar::ZenohPublisher<std::string>, const char*>);
static_assert(CanPublishWithAttachmentCpt<mar::ZenohPublisher<std::string>, const char (&)[6]>);

std::uint16_t pickFreeTCPPort()
{
    const int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, IPPROTO_TCP);
    if (fd < 0)
        throw std::system_error(errno, std::generic_category(), "socket");

    const auto fail = [fd](const char* what) -> std::uint16_t {
        const int err = errno;
        (void)::close(fd);
        throw std::system_error(err, std::generic_category(), what);
    };

    const int one = 1;
    (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));

    sockaddr_in addr {};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = 0U;

    if (::bind(fd, reinterpret_cast<const sockaddr*>(&addr), sizeof(addr)) != 0)
        return fail("bind");

    sockaddr_in bound {};
    socklen_t len = sizeof(bound);
    if (::getsockname(fd, reinterpret_cast<sockaddr*>(&bound), &len) != 0)
        return fail("getsockname");

    (void)::close(fd);
    return ntohs(bound.sin_port);
}

mar::ZenohSession::Option makePeerListenerOption(std::uint16_t port)
{
    mar::ZenohSession::Option opt;
    opt.mode = mar::ZenohMode::Peer;
    opt.listen = "tcp/127.0.0.1:" + std::to_string(port);
    opt.multicast_scouting = false;
    return opt;
}

struct LoopbackSessionPair {
    std::string locator;
    std::unique_ptr<mar::ZenohSession> listener;
    std::unique_ptr<mar::ZenohSession> connector;

    LoopbackSessionPair()
    {
        const auto listen_opt = makePeerListenerOption(pickFreeTCPPort());
        locator = listen_opt.listen;
        listener = std::make_unique<mar::ZenohSession>(listen_opt);

        mar::ZenohSession::Option connect_opt;
        connect_opt.mode = mar::ZenohMode::Peer;
        connect_opt.connect = { locator };
        connect_opt.multicast_scouting = false;
        connector = std::make_unique<mar::ZenohSession>(connect_opt);
    }
};

template<typename Pred>
bool waitUntil(Pred&& pred, std::chrono::milliseconds timeout = std::chrono::milliseconds(3000))
{
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline)
    {
        if (pred())
            return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return pred();
}

TEST(ZenohSession, ValidationLifecycleLoanAndZID)
{
    EXPECT_THROW(
        (void)mar::ZenohSession(
            mar::ZenohSession::Option { .mode = static_cast<mar::ZenohMode>(99U) }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSession(
            mar::ZenohSession::Option {
                .mode = mar::ZenohMode::Client,
                .listen = "tcp/127.0.0.1:17447",
                .multicast_scouting = false,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSession(
            mar::ZenohSession::Option {
                .mode = mar::ZenohMode::Peer,
                .connect = { "" },
                .multicast_scouting = false,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSession(
            mar::ZenohSession::Option {
                .mode = mar::ZenohMode::Client,
                .connect = {},
                .multicast_scouting = false,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSession(
            mar::ZenohSession::Option {
                .mode = mar::ZenohMode::Peer,
                .multicast_scouting = false,
                .worker_stack_size = 1024U,
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSession(
            mar::ZenohSession::Option {
                .mode = mar::ZenohMode::Peer,
                .multicast_scouting = false,
                .worker_stack_size = std::numeric_limits<std::size_t>::max(),
            }
        ),
        std::invalid_argument
    );

    mar::ZenohSession::Option opt = makePeerListenerOption(pickFreeTCPPort());
    opt.worker_stack_size = 0U;

    mar::ZenohSession session(opt);
    EXPECT_TRUE(session.isOpen());
    EXPECT_EQ(session.getMode(), mar::ZenohMode::Peer);
    EXPECT_EQ(session.getWorkerStackSize(), 0U);
    EXPECT_NE(session.loan(), nullptr);
    EXPECT_NE(session.loanMut(), nullptr);
    EXPECT_FALSE(session.getZID().empty());

    session.close();
    session.close();
    EXPECT_FALSE(session.isOpen());
    EXPECT_TRUE(session.getZID().empty());
}

TEST(ZenohPubSub, ValidationAndRawPODRoundTrip)
{
    LoopbackSessionPair pair;
    const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("pod");

    EXPECT_THROW((void)mar::ZenohPublisher<PODSample>(*pair.listener, ""), std::invalid_argument);
    EXPECT_THROW(
        (void)mar::ZenohPublisher<PODSample>(*pair.listener, "/leading/slash"),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohPublisher<PODSample>(*pair.listener, "wild/*/pub"),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohPublisher<mar::msg::LogT>(*pair.listener, topic, 0U),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohPublisher<mar::msg::LogT>(*pair.listener, topic, 12U),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohPublisher<mar::msg::LogT>(
            *pair.listener,
            topic,
            mar::ZenohPublisher<mar::msg::LogT>::kMaxPayloadSize + 8U
        ),
        std::invalid_argument
    );
    EXPECT_THROW((void)mar::ZenohSubscriber<PODSample>(*pair.connector, ""), std::invalid_argument);
    EXPECT_THROW(
        (void)mar::ZenohSubscriber<PODSample>(
            *pair.connector,
            topic,
            mar::ZenohSubscriber<PODSample>::Option { .queue_depth = 0U }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSubscriber<PODSample>(
            *pair.connector,
            topic,
            mar::ZenohSubscriber<PODSample>::Option {
                .policy = static_cast<mar::ReceivePolicy>(99U),
            }
        ),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSubscriber<PODSample>(
            *pair.connector,
            topic,
            mar::ZenohSubscriber<PODSample>::RawCallback {}
        ),
        std::invalid_argument
    );

    mar::ZenohPublisher<PODSample> pub(*pair.listener, topic);
    mar::ZenohSubscriber<PODSample> sub(
        *pair.connector,
        topic,
        mar::ZenohSubscriber<PODSample>::Option {
            .policy = mar::ReceivePolicy::Sequential,
            .queue_depth = 8U,
        }
    );

    EXPECT_EQ(pub.getTopic(), topic);
    EXPECT_EQ(pub.getEncoding(), "application/octet-stream");
    EXPECT_EQ(pub.getCapacity(), sizeof(PODSample));
    EXPECT_NE(pub.loan(), nullptr);
    EXPECT_EQ(sub.getTopic(), topic);
    EXPECT_EQ(sub.getReceivePolicy(), mar::ReceivePolicy::Sequential);
    EXPECT_EQ(sub.getHistoryCapacity(), 8U);
    EXPECT_TRUE(sub.isSessionOk());
    EXPECT_FALSE(sub.isCallbackMode());
    EXPECT_NE(sub.loan(), nullptr);

    ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));

    std::array<std::byte, 4U> short_bytes {};
    EXPECT_FALSE(pub.publish(std::span<const std::byte>(short_bytes)));
    EXPECT_EQ(pub.getDroppedCount(), 1U);

    const PODSample tx1 { 1000ULL, 7U, { 1.5F, -2.25F, 3.75F } };
    ASSERT_TRUE(pub.publish(tx1));

    PODSample rx1 {};
    ASSERT_TRUE(waitUntil([&]() { return sub.subscribe(rx1); }));
    EXPECT_EQ(rx1, tx1);

    const PODSample tx2 { 2000ULL, 8U, { 4.0F, 5.0F, 6.0F } };
    constexpr std::string_view kAttText = "meta-v1";
    const std::span<const std::byte> att_span(
        reinterpret_cast<const std::byte*>(kAttText.data()),
        kAttText.size()
    );
    ASSERT_TRUE(pub.publish(tx2, att_span));

    PODSample rx2 {};
    mar::ZenohSampleMeta meta {};
    ASSERT_TRUE(waitUntil([&]() { return sub.subscribe(rx2, meta); }));
    EXPECT_EQ(rx2, tx2);
    EXPECT_EQ(meta.keyexpr, topic);
    EXPECT_EQ(meta.encoding, "application/octet-stream");
    ASSERT_EQ(meta.attachment.size(), kAttText.size());
    EXPECT_EQ(
        std::string_view(
            reinterpret_cast<const char*>(meta.attachment.data()),
            meta.attachment.size()
        ),
        kAttText
    );
}

TEST(ZenohPubSub, FlatBuffersLogRoundTripEncodingOverflowAndCorruption)
{
    LoopbackSessionPair pair;
    const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("log");

    mar::ZenohPublisher<mar::msg::LogT> pub(*pair.listener, topic, 4096U);
    mar::ZenohSubscriber<mar::msg::LogT> sub(
        *pair.connector,
        topic,
        mar::ZenohSubscriber<mar::msg::LogT>::Option {
            .policy = mar::ReceivePolicy::Sequential,
            .queue_depth = 8U,
        }
    );

    EXPECT_EQ(pub.getEncoding(), "application/octet-stream;flatbuffers;mar.msg.Log");
    EXPECT_EQ(pub.getCapacity(), 4096U);
    ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));

    mar::msg::LogT tx;
    tx.monotonic_us = 123456ULL;
    tx.realtime_us = 1700000000123456LL;
    tx.seq = 99ULL;
    tx.pid = 4321U;
    tx.tid = 4322U;
    tx.line = 77U;
    tx.level = mar::msg::LogSeverity_Warn;
    tx.truncated = false;
    tx.hostname = "board-01";
    tx.tag = "zenoh";
    tx.file = "test_zenoh.cpp";
    tx.function = "RoundTrip";
    tx.message = "structured flatbuffers log over zenoh";

    ASSERT_TRUE(pub.publish(tx));

    mar::msg::LogT rx;
    mar::ZenohSampleMeta meta;
    ASSERT_TRUE(waitUntil([&]() { return sub.subscribe(rx, meta); }));
    EXPECT_EQ(rx.monotonic_us, tx.monotonic_us);
    EXPECT_EQ(rx.realtime_us, tx.realtime_us);
    EXPECT_EQ(rx.seq, tx.seq);
    EXPECT_EQ(rx.level, mar::msg::LogSeverity_Warn);
    EXPECT_EQ(rx.hostname, tx.hostname);
    EXPECT_EQ(rx.tag, tx.tag);
    EXPECT_EQ(rx.message, tx.message);
    EXPECT_EQ(meta.keyexpr, topic);
    EXPECT_EQ(meta.encoding, "application/octet-stream;flatbuffers;mar.msg.Log");

    mar::ZenohPublisher<mar::msg::LogT> tiny_pub(*pair.listener, topic + "/tiny", 64U);
    mar::msg::LogT big_log;
    big_log.message = std::string(200U, 'Z');
    EXPECT_FALSE(tiny_pub.publish(big_log));
    EXPECT_EQ(tiny_pub.getSerializeErrorCount(), 1U);
    EXPECT_EQ(tiny_pub.getDroppedCount(), 1U);

    mar::ZenohPublisher<std::vector<std::byte>> corrupt_pub(*pair.listener, topic);
    ASSERT_TRUE(waitUntil([&]() { return corrupt_pub.hasMatchingSubscribers(); }));
    const std::vector<std::byte> garbage = {
        std::byte { 0xDE },
        std::byte { 0xAD },
        std::byte { 0xBE },
        std::byte { 0xEF },
    };
    ASSERT_TRUE(corrupt_pub.publish(garbage));

    ASSERT_TRUE(waitUntil([&]() {
        mar::msg::LogT bad;
        (void)sub.subscribe(bad);
        return sub.getDeserializeErrorCount() >= 1U;
    }));
}

TEST(ZenohPubSub, IPCReadHandleZeroDeserializationForwarding)
{
    LoopbackSessionPair pair;
    const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("bridge");

    mar::Publisher<mar::msg::LogT> ipc_pub(topic, 4096U, 4U);
    mar::Subscriber<mar::msg::LogT> ipc_sub(topic, mar::ReceivePolicy::Sequential);

    mar::ZenohPublisher<mar::msg::LogT> zpub(*pair.listener, topic, 4096U);
    mar::ZenohSubscriber<mar::msg::LogT> zsub(
        *pair.connector,
        topic,
        mar::ZenohSubscriber<mar::msg::LogT>::Option {
            .policy = mar::ReceivePolicy::Sequential,
            .queue_depth = 8U,
        }
    );
    ASSERT_TRUE(waitUntil([&]() { return zpub.hasMatchingSubscribers(); }));

    mar::MemPool::ReadHandle invalid_handle;
    EXPECT_FALSE(zpub.publish(invalid_handle));
    EXPECT_EQ(zpub.getDroppedCount(), 1U);

    mar::msg::LogT local_msg;
    local_msg.seq = 512ULL;
    local_msg.level = mar::msg::LogSeverity_Error;
    local_msg.hostname = "edge-arm64";
    local_msg.tag = "ipc-bridge";
    local_msg.message = "borrowed shm slice forwarded without deserialization";
    ASSERT_TRUE(ipc_pub.publish(local_msg));

    const auto borrowed = ipc_sub.tryBorrow();
    ASSERT_TRUE(borrowed.has_value());
    ASSERT_TRUE(zpub.publish(*borrowed));

    mar::msg::LogT remote_msg;
    mar::ZenohSampleMeta meta;
    ASSERT_TRUE(waitUntil([&]() { return zsub.subscribe(remote_msg, meta); }));
    EXPECT_EQ(remote_msg.seq, 512ULL);
    EXPECT_EQ(remote_msg.level, mar::msg::LogSeverity_Error);
    EXPECT_EQ(remote_msg.hostname, "edge-arm64");
    EXPECT_EQ(remote_msg.tag, "ipc-bridge");
    EXPECT_EQ(remote_msg.message, local_msg.message);
    EXPECT_EQ(meta.encoding, "application/octet-stream;flatbuffers;mar.msg.Log");

    {
        const std::string custom_topic = topic + "/custom_enc";
        mar::ZenohPublisher<std::string>::Option pub_opt;
        pub_opt.encoding = "application/json";
        mar::ZenohPublisher<std::string> json_pub(*pair.listener, custom_topic, pub_opt);
        mar::ZenohSubscriber<std::string> json_sub(
            *pair.connector,
            custom_topic,
            mar::ZenohSubscriber<std::string>::Option {
                .policy = mar::ReceivePolicy::Sequential,
                .queue_depth = 4U,
            }
        );
        EXPECT_EQ(json_pub.getEncoding(), "application/json");
        ASSERT_TRUE(waitUntil([&]() { return json_pub.hasMatchingSubscribers(); }));
        ASSERT_TRUE(json_pub.publish("{\"ok\":true}"));

        std::string rx_json;
        mar::ZenohSampleMeta json_meta;
        ASSERT_TRUE(waitUntil([&]() { return json_sub.subscribe(rx_json, json_meta); }));
        EXPECT_EQ(rx_json, "{\"ok\":true}");
        EXPECT_EQ(json_meta.encoding, json_pub.getEncoding());
    }
}

TEST(ZenohPubSub, RawVariableByteVectorFragmentedAndUTF8String)
{
    LoopbackSessionPair pair;

    {
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("rawvar");
        mar::ZenohPublisher<mar::RawVariable<VarHeader>> pub(*pair.listener, topic);
        mar::ZenohSubscriber<mar::RawVariable<VarHeader>> sub(
            *pair.connector,
            topic,
            mar::ZenohSubscriber<mar::RawVariable<VarHeader>>::Option {
                .policy = mar::ReceivePolicy::Sequential,
                .queue_depth = 4U,
            }
        );
        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));

        std::array<std::byte, sizeof(VarHeader) - 1U> too_short {};
        EXPECT_FALSE(pub.publish(std::span<const std::byte>(too_short)));
        EXPECT_EQ(pub.getDroppedCount(), 1U);

        std::vector<std::byte> frame(sizeof(VarHeader) + 32U, std::byte { 0x5A });
        const VarHeader hdr { 777ULL, 32U, 0xABU };
        std::memcpy(frame.data(), &hdr, sizeof(hdr));
        ASSERT_TRUE(pub.publish(std::span<const std::byte>(frame)));

        std::vector<std::byte> rx_bytes;
        mar::ZenohSampleMeta meta;
        ASSERT_TRUE(waitUntil([&]() { return sub.subscribeBytes(rx_bytes, &meta); }));
        ASSERT_EQ(rx_bytes.size(), frame.size());
        EXPECT_EQ(rx_bytes, frame);
        EXPECT_EQ(meta.encoding, "application/octet-stream");
    }

    {
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("bytes");
        mar::ZenohPublisher<std::vector<std::byte>> pub(*pair.listener, topic);
        mar::ZenohSubscriber<std::vector<std::byte>> sub(
            *pair.connector,
            topic,
            mar::ZenohSubscriber<std::vector<std::byte>>::Option {
                .policy = mar::ReceivePolicy::Sequential,
                .queue_depth = 4U,
            }
        );
        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));

        const std::vector<std::byte> empty_payload;
        ASSERT_TRUE(pub.publish(empty_payload));
        std::vector<std::byte> rx_empty(8U, std::byte { 0xFF });
        ASSERT_TRUE(waitUntil([&]() { return sub.subscribe(rx_empty); }));
        EXPECT_TRUE(rx_empty.empty());

        constexpr std::size_t kLargeSize = 128U * 1024U;
        std::vector<std::byte> large_payload(kLargeSize);
        for (std::size_t i = 0U; i < kLargeSize; ++i)
            large_payload[i] = static_cast<std::byte>((i * 31U + 7U) & 0xFFU);
        ASSERT_TRUE(pub.publish(large_payload));

        std::vector<std::byte> rx_large;
        ASSERT_TRUE(waitUntil([&]() { return sub.subscribe(rx_large); }));
        EXPECT_EQ(rx_large, large_payload);
    }

    {
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("text");
        mar::ZenohPublisher<std::string> pub(*pair.listener, topic);
        mar::ZenohSubscriber<std::string> sub(
            *pair.connector,
            topic,
            mar::ZenohSubscriber<std::string>::Option {
                .policy = mar::ReceivePolicy::Sequential,
                .queue_depth = 8U,
            }
        );
        EXPECT_EQ(pub.getEncoding(), "text/plain");
        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));

        ASSERT_TRUE(pub.publish("literal-msg"));
        ASSERT_TRUE(pub.publish(std::string_view("view-msg")));
        const std::string owned("owned-msg");
        ASSERT_TRUE(pub.publish(owned));
        constexpr std::string_view kAtt = "att";
        ASSERT_TRUE(pub.publish(
            "attached-msg",
            std::span<const std::byte>(reinterpret_cast<const std::byte*>(kAtt.data()), kAtt.size())
        ));

        std::vector<std::string> got;
        mar::ZenohSampleMeta last_meta;
        ASSERT_TRUE(waitUntil([&]() {
            std::string s;
            mar::ZenohSampleMeta m;
            while (sub.subscribe(s, m))
            {
                got.push_back(std::move(s));
                last_meta = std::move(m);
            }
            return got.size() >= 4U;
        }));
        ASSERT_EQ(got.size(), 4U);
        EXPECT_EQ(got[0], "literal-msg");
        EXPECT_EQ(got[1], "view-msg");
        EXPECT_EQ(got[2], "owned-msg");
        EXPECT_EQ(got[3], "attached-msg");
        EXPECT_EQ(last_meta.encoding, "text/plain");
        EXPECT_EQ(last_meta.attachment.size(), kAtt.size());
    }
}

TEST(ZenohPubSub, ReceivePoliciesAndWildcardCallbackMode)
{
    LoopbackSessionPair pair;

    {
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("latest");
        mar::ZenohPublisher<PODSample> pub(*pair.listener, topic);
        mar::ZenohSubscriber<PODSample> sub(
            *pair.connector,
            topic,
            mar::ZenohSubscriber<PODSample>::Option {
                .policy = mar::ReceivePolicy::Latest,
                .queue_depth = 4U,
            }
        );
        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));

        for (std::uint32_t i = 1U; i <= 12U; ++i)
            ASSERT_TRUE(
                pub.publish(PODSample { i * 10ULL, i, { static_cast<float>(i), 0.0F, 0.0F } })
            );

        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        const auto latest = sub.subscribe();
        ASSERT_TRUE(latest.has_value());
        EXPECT_EQ(latest->seq, 12U);
    }

    {
        const std::string prefix = "test/zenoh/" + mar::test::uniqueTestName("cb");
        std::mutex cb_mtx;
        std::condition_variable cb_cv;
        struct ReceivedRecord {
            std::string keyexpr;
            std::string payload;
            std::string encoding;
        };
        std::vector<ReceivedRecord> records;

        mar::ZenohSubscriber<std::string> sub(
            *pair.connector,
            prefix + "/**",
            [&](std::string_view keyexpr,
                std::span<const std::byte> payload,
                std::string_view encoding) {
                std::lock_guard<std::mutex> lk(cb_mtx);
                records.push_back(
                    ReceivedRecord {
                        std::string(keyexpr),
                        std::string(reinterpret_cast<const char*>(payload.data()), payload.size()),
                        std::string(encoding),
                    }
                );
                cb_cv.notify_all();
            }
        );
        EXPECT_TRUE(sub.isCallbackMode());
        EXPECT_EQ(sub.getHistoryCapacity(), 0U);
        std::string unused;
        EXPECT_FALSE(sub.subscribe(unused));

        mar::ZenohPublisher<std::string> pub_a(*pair.listener, prefix + "/alpha");
        mar::ZenohPublisher<std::string> pub_b(*pair.listener, prefix + "/beta/child");
        ASSERT_TRUE(waitUntil([&]() {
            return pub_a.hasMatchingSubscribers() && pub_b.hasMatchingSubscribers();
        }));

        ASSERT_TRUE(pub_a.publish("msg-alpha"));
        ASSERT_TRUE(pub_b.publish("msg-beta"));

        std::unique_lock<std::mutex> lk(cb_mtx);
        ASSERT_TRUE(cb_cv.wait_for(lk, std::chrono::seconds(3), [&]() {
            return records.size() >= 2U;
        }));
        EXPECT_EQ(records[0].encoding, "text/plain");
        EXPECT_EQ(records[1].encoding, "text/plain");
        const bool saw_alpha =
            (records[0].keyexpr == prefix + "/alpha" && records[0].payload == "msg-alpha")
            || (records[1].keyexpr == prefix + "/alpha" && records[1].payload == "msg-alpha");
        const bool saw_beta =
            (records[0].keyexpr == prefix + "/beta/child" && records[0].payload == "msg-beta")
            || (records[1].keyexpr == prefix + "/beta/child" && records[1].payload == "msg-beta");
        EXPECT_TRUE(saw_alpha);
        EXPECT_TRUE(saw_beta);
    }
}

TEST(ZenohLifecycle, EarlySessionCloseAndDestructionSafety)
{
    auto session = std::make_unique<mar::ZenohSession>(makePeerListenerOption(pickFreeTCPPort()));
    const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("life");

    mar::ZenohPublisher<PODSample> pub(*session, topic);
    mar::ZenohSubscriber<PODSample> pull_sub(*session, topic);
    mar::ZenohSubscriber<PODSample> cb_sub(
        *session,
        topic + "/cb",
        [](std::string_view, std::span<const std::byte>, std::string_view) {}
    );

    session->close();
    EXPECT_FALSE(session->isOpen());
    EXPECT_THROW(
        (void)mar::ZenohPublisher<PODSample>(*session, topic + "/closed"),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSubscriber<PODSample>(*session, topic + "/closed"),
        std::invalid_argument
    );
    EXPECT_THROW(
        (void)mar::ZenohSubscriber<PODSample>(
            *session,
            topic + "/closed_cb",
            [](std::string_view, std::span<const std::byte>, std::string_view) {}
        ),
        std::invalid_argument
    );

    session.reset();

    EXPECT_FALSE(pub.hasMatchingSubscribers());
    EXPECT_FALSE(pub.publish(PODSample { 1ULL, 1U, { 0.0F, 0.0F, 0.0F } }));
    EXPECT_EQ(pub.getDroppedCount(), 1U);
    EXPECT_FALSE(pull_sub.isSessionOk());
    EXPECT_FALSE(cb_sub.isSessionOk());
    PODSample out {};
    EXPECT_FALSE(pull_sub.subscribe(out));
}

TEST(ZenohValidation, ClientFailureOptionsWrongSizesAndShortRawVariable)
{
    {
        mar::ZenohSession::Option bad_client;
        bad_client.mode = mar::ZenohMode::Client;
        bad_client.multicast_scouting = false;
        EXPECT_THROW((void)mar::ZenohSession(bad_client), std::invalid_argument);
    }

    {
        mar::ZenohSession::Option refused_client;
        refused_client.mode = mar::ZenohMode::Client;
        refused_client.connect = { "tcp/127.0.0.1:" + std::to_string(pickFreeTCPPort()) };
        refused_client.multicast_scouting = false;
        EXPECT_THROW((void)mar::ZenohSession(refused_client), std::runtime_error);
    }

    {
        mar::ZenohSession::Option opt = makePeerListenerOption(pickFreeTCPPort());
        opt.add_timestamp = true;
        opt.multicast_scouting = true;
        opt.scouting_timeout_ms = 50U;
        mar::ZenohSession session(opt);
        EXPECT_TRUE(session.isOpen());
        EXPECT_NE(session.loan(), nullptr);
        EXPECT_NE(session.loanMut(), nullptr);
    }

    LoopbackSessionPair pair;

    {
        mar::ZenohPublisher<PODSample>::Option bad_opt;
        bad_opt.capacity = mar::ZenohPublisher<PODSample>::kMaxPayloadSize + 1U;
        EXPECT_THROW(
            (void)mar::ZenohPublisher<PODSample>(
                *pair.listener,
                "test/zenoh/" + mar::test::uniqueTestName("badcap"),
                bad_opt
            ),
            std::invalid_argument
        );
    }

    {
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("badspan");
        mar::ZenohPublisher<mar::msg::LogT> fb_pub(*pair.listener, topic + "/fb", 1024U);
        EXPECT_FALSE(fb_pub.publish(std::span<const std::byte> {}));
        EXPECT_EQ(fb_pub.getDroppedCount(), 1U);

        mar::ZenohPublisher<PODSample> pod_pub(*pair.listener, topic + "/pod");
        std::array<std::byte, 3U> short_bytes {};
        EXPECT_FALSE(pod_pub.publish(std::span<const std::byte>(short_bytes)));
        EXPECT_EQ(pod_pub.getDroppedCount(), 1U);
    }

    {
        const std::string pod_topic = "test/zenoh/" + mar::test::uniqueTestName("podlen");
        mar::ZenohPublisher<std::vector<std::byte>> raw_pub(*pair.listener, pod_topic);
        mar::ZenohSubscriber<PODSample> pod_sub(
            *pair.connector,
            pod_topic,
            mar::ZenohSubscriber<PODSample>::Option {
                .policy = mar::ReceivePolicy::Sequential,
                .queue_depth = 4U,
            }
        );
        ASSERT_TRUE(waitUntil([&]() { return raw_pub.hasMatchingSubscribers(); }));

        const std::vector<std::byte> bad_len(3U, std::byte { 0x42 });
        ASSERT_TRUE(raw_pub.publish(bad_len));
        ASSERT_TRUE(waitUntil([&]() {
            PODSample sample {};
            (void)pod_sub.subscribe(sample);
            return pod_sub.getDeserializeErrorCount() >= 1U;
        }));
    }

    {
        const std::string var_topic = "test/zenoh/" + mar::test::uniqueTestName("varlen");
        mar::ZenohPublisher<std::vector<std::byte>> raw_pub(*pair.listener, var_topic);
        mar::ZenohSubscriber<mar::RawVariable<VarHeader>> var_sub(
            *pair.connector,
            var_topic,
            mar::ZenohSubscriber<mar::RawVariable<VarHeader>>::Option {
                .policy = mar::ReceivePolicy::Sequential,
                .queue_depth = 4U,
            }
        );
        ASSERT_TRUE(waitUntil([&]() { return raw_pub.hasMatchingSubscribers(); }));

        const std::vector<std::byte> too_short(sizeof(VarHeader) - 1U, std::byte { 0x11 });
        ASSERT_TRUE(raw_pub.publish(too_short));
        ASSERT_TRUE(waitUntil([&]() {
            std::vector<std::byte> out;
            (void)var_sub.subscribeBytes(out);
            return var_sub.getDeserializeErrorCount() >= 1U;
        }));
    }

    {
        LoopbackSessionPair race_pair;
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("close_race");
        mar::ZenohPublisher<mar::msg::LogT> fb_pub(*race_pair.listener, topic, 2048U);

        std::atomic<bool> stop_pub { false };
        std::vector<std::thread> writers;
        for (int t = 0; t < 2; ++t)
        {
            writers.emplace_back([&, t]() {
                mar::msg::LogT msg;
                msg.tag = "close_race";
                msg.message = "concurrent publish during close";
                for (int i = 0; i < 64 && !stop_pub.load(std::memory_order_acquire); ++i)
                {
                    msg.seq = static_cast<std::uint64_t>(t * 1000 + i);
                    (void)fb_pub.publish(msg);
                }
            });
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
        race_pair.listener->close();
        stop_pub.store(true, std::memory_order_release);
        for (std::thread& w : writers)
        {
            w.join();
        }
        EXPECT_FALSE(race_pair.listener->isOpen());
    }

    {
        LoopbackSessionPair cb_pair;
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("cb_close_race");
        mar::ZenohPublisher<PODSample> pub(*cb_pair.listener, topic);
        mar::ZenohPublisher<PODSample> echo_pub(*cb_pair.connector, topic + "/echo");
        std::atomic<bool> in_callback { false };
        std::atomic<bool> allow_exit { false };

        mar::ZenohSubscriber<PODSample> sub(
            *cb_pair.connector,
            topic,
            [&](std::string_view, std::span<const std::byte>, std::string_view) {
                in_callback.store(true, std::memory_order_release);
                while (!allow_exit.load(std::memory_order_acquire))
                {
                    (void)cb_pair.connector->isOpen();
                    (void)cb_pair.connector->getZID();
                    (void)echo_pub.publish(PODSample { 1ULL, 1U, { 0.0F, 0.0F, 0.0F } });
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
        );

        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));
        ASSERT_TRUE(pub.publish(PODSample { 1ULL, 2U, { 1.0F, 2.0F, 3.0F } }));
        ASSERT_TRUE(waitUntil([&]() { return in_callback.load(std::memory_order_acquire); }));

        std::thread closer([&]() { cb_pair.connector->close(); });
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        allow_exit.store(true, std::memory_order_release);
        closer.join();
        EXPECT_FALSE(cb_pair.connector->isOpen());
    }

    {
        LoopbackSessionPair deferred_pair;
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("cb_deferred_close");
        mar::ZenohPublisher<PODSample> pub(*deferred_pair.listener, topic);
        auto aux_pub = std::make_unique<mar::ZenohPublisher<PODSample>>(
            *deferred_pair.connector,
            topic + "/aux"
        );
        std::atomic<bool> in_callback { false };
        std::atomic<bool> allow_exit { false };

        auto sub = std::make_unique<mar::ZenohSubscriber<PODSample>>(
            *deferred_pair.connector,
            topic,
            [&](std::string_view, std::span<const std::byte>, std::string_view) {
                deferred_pair.connector->close();
                in_callback.store(true, std::memory_order_release);
                while (!allow_exit.load(std::memory_order_acquire))
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
            }
        );

        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));
        ASSERT_TRUE(pub.publish(PODSample { 2ULL, 3U, { 1.0F, 2.0F, 3.0F } }));
        ASSERT_TRUE(waitUntil([&]() { return in_callback.load(std::memory_order_acquire); }));

        std::thread destroyer([&]() {
            aux_pub.reset();
            sub.reset();
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(15));
        allow_exit.store(true, std::memory_order_release);
        destroyer.join();
        deferred_pair.connector->close();
        EXPECT_FALSE(deferred_pair.connector->isOpen());
    }

    {
        LoopbackSessionPair self_dtor_pair;
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("cb_self_dtor");
        mar::ZenohPublisher<PODSample> pub(*self_dtor_pair.listener, topic);
        auto cb_pub = std::make_unique<mar::ZenohPublisher<PODSample>>(
            *self_dtor_pair.connector,
            topic + "/pub"
        );
        auto cb_pull_sub = std::make_unique<mar::ZenohSubscriber<PODSample>>(
            *self_dtor_pair.connector,
            topic + "/pull"
        );
        std::atomic<bool> in_callback { false };
        std::atomic<bool> destroy_now { false };
        std::unique_ptr<mar::ZenohSubscriber<PODSample>> cb_sub;

        cb_sub = std::make_unique<mar::ZenohSubscriber<PODSample>>(
            *self_dtor_pair.connector,
            topic,
            [&](std::string_view, std::span<const std::byte>, std::string_view) {
                in_callback.store(true, std::memory_order_release);
                while (!destroy_now.load(std::memory_order_acquire))
                {
                    std::this_thread::sleep_for(std::chrono::milliseconds(1));
                }
                cb_pub.reset();
                cb_pull_sub.reset();
                cb_sub.reset();
            }
        );

        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));
        ASSERT_TRUE(pub.publish(PODSample { 3ULL, 4U, { 4.0F, 5.0F, 6.0F } }));
        ASSERT_TRUE(waitUntil([&]() { return in_callback.load(std::memory_order_acquire); }));

        std::thread closer([&]() { self_dtor_pair.connector->close(); });
        ASSERT_TRUE(waitUntil([&]() { return !self_dtor_pair.connector->isOpen(); }));
        destroy_now.store(true, std::memory_order_release);
        closer.join();
        EXPECT_FALSE(self_dtor_pair.connector->isOpen());
        EXPECT_EQ(cb_sub, nullptr);
        EXPECT_EQ(cb_pub, nullptr);
        EXPECT_EQ(cb_pull_sub, nullptr);
    }

    {
        LoopbackSessionPair open_self_dtor_pair;
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("cb_open_self_dtor");
        mar::ZenohPublisher<PODSample> pub(*open_self_dtor_pair.listener, topic);
        std::atomic<bool> destroyed { false };
        std::unique_ptr<mar::ZenohSubscriber<PODSample>> cb_sub;

        cb_sub = std::make_unique<mar::ZenohSubscriber<PODSample>>(
            *open_self_dtor_pair.connector,
            topic,
            [&](std::string_view, std::span<const std::byte>, std::string_view) {
                cb_sub.reset();
                destroyed.store(true, std::memory_order_release);
            }
        );

        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));
        ASSERT_TRUE(pub.publish(PODSample { 4ULL, 5U, { 7.0F, 8.0F, 9.0F } }));
        ASSERT_TRUE(waitUntil([&]() { return destroyed.load(std::memory_order_acquire); }));
        EXPECT_TRUE(open_self_dtor_pair.connector->isOpen());
        EXPECT_EQ(cb_sub, nullptr);

        {
            mar::ZenohPublisher<PODSample> drain_pub(*open_self_dtor_pair.connector, topic + "/d");
        }
        ASSERT_TRUE(waitUntil([&]() { return !pub.hasMatchingSubscribers(); }));
    }

    {
        LoopbackSessionPair session_self_dtor_pair;
        const std::string topic = "test/zenoh/" + mar::test::uniqueTestName("cb_session_dtor");
        mar::ZenohPublisher<PODSample> pub(*session_self_dtor_pair.listener, topic);
        std::atomic<bool> dropped_all { false };
        std::unique_ptr<mar::ZenohSubscriber<PODSample>> cb_sub;

        cb_sub = std::make_unique<mar::ZenohSubscriber<PODSample>>(
            *session_self_dtor_pair.connector,
            topic,
            [&](std::string_view, std::span<const std::byte>, std::string_view) {
                cb_sub.reset();
                session_self_dtor_pair.connector.reset();
                dropped_all.store(true, std::memory_order_release);
            }
        );

        ASSERT_TRUE(waitUntil([&]() { return pub.hasMatchingSubscribers(); }));
        ASSERT_TRUE(pub.publish(PODSample { 5ULL, 6U, { 1.0F, 2.0F, 3.0F } }));
        ASSERT_TRUE(waitUntil([&]() { return dropped_all.load(std::memory_order_acquire); }));
        ASSERT_TRUE(waitUntil([&]() { return !pub.hasMatchingSubscribers(); }));
        EXPECT_EQ(cb_sub, nullptr);
        EXPECT_EQ(session_self_dtor_pair.connector, nullptr);
    }
}

} // namespace
