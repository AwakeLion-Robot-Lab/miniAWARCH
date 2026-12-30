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
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

// POSIX headers
#include <sys/wait.h>
#include <unistd.h>

// FlatBuffers library
#include <flatbuffers/flatbuffers.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "channel_messages_traits.hpp"
#include "cross_header_msg_traits.hpp"
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/msg/header_traits.hpp"
#include "miniawarch/comm/msg/imu_traits.hpp"
#include "miniawarch/comm/msg/log_traits.hpp"
#include "miniawarch/comm/msg/servo_traits.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/align.hpp"
#include "utils.hpp"

namespace {

using mar::comm::HasSerializerTraitsCpt;
using mar::comm::HasTimestampTraitsCpt;
using mar::comm::HasZeroCopyViewTraitsCpt;
using mar::comm::ReceiveInfo;
using mar::comm::ReceivePolicy;
using mar::comm::Serializer;
using mar::comm::TimestampTraits;
using mar::comm::details::IsFlatBuffersTableViewCpt;
using mar::comm::ipc::LatestTimeSynchronizer;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::SEAMSynchronizer;
using mar::comm::ipc::Subscriber;
using mar::comm::layout::ChannelMode;
using mar::comm::layout::getChannelMode;
using mar::comm::layout::is_raw_variable_v;
using mar::comm::layout::RawPODMessageCpt;
using mar::comm::layout::TypeTag;
using mar::msg::Header;
using mar::msg::Imu;
using mar::msg::Log;
using mar::msg::LogSeverity;
using mar::msg::LogT;
using mar::msg::Servo;
using mar::osal::Duration;
using mar::test::uniqueTestName;
using mar::test_fbs::AlignedBlock16;
using mar::test_fbs::DynamicEnvelope;
using mar::test_fbs::DynamicEnvelopeT;
using mar::test_fbs::LargeFixedFrame;
using mar::test_fbs::NestedAlignedPayload;
using mar::test_fbs::NestedAlignedPayloadT;
using mar::test_fbs::PlainRecord;
using mar::test_fbs::PlainRecordT;
using mar::test_fbs::SamplePoint;
using mar::test_fbs::SmallScalarFrame;
using mar::test_fbs::VariableHeader;

template<typename PubT, typename MsgT>
concept HasValuePublishCpt = requires(PubT& p, const MsgT& m) { p.publish(m); };

template<typename PubT>
concept HasFixedHandlePublishCpt =
    requires(PubT& p, typename PubT::WriteHandle&& h) { p.publish(std::move(h)); };

template<typename PubT>
concept HasSizedHandlePublishCpt =
    requires(PubT& p, typename PubT::WriteHandle&& h, std::size_t n) {
        p.publish(std::move(h), n);
    };

template<typename SubT, typename MsgT>
concept HasValueSubscribeCpt = requires(SubT& s, MsgT& out) { s.subscribe(out); };

/* compile-time verification of generated traits, channel modes, TypeTag, and API pruning */
static_assert(RawPODMessageCpt<Header>);
static_assert(sizeof(Header) == 16U);
static_assert(alignof(Header) == 8U);
static_assert(getChannelMode<Header>() == ChannelMode::Inline);
static_assert(TypeTag<Header>::getName() == "mar.msg.Header");
static_assert(HasTimestampTraitsCpt<Header>);

static_assert(RawPODMessageCpt<Imu>);
static_assert(sizeof(Imu) == 40U);
static_assert(alignof(Imu) == 8U);
static_assert(getChannelMode<Imu>() == ChannelMode::Inline);
static_assert(TypeTag<Imu>::getName() == "mar.msg.Imu");
static_assert(HasTimestampTraitsCpt<Imu>);

static_assert(RawPODMessageCpt<Servo>);
static_assert(sizeof(Servo) == 32U);
static_assert(alignof(Servo) == 8U);
static_assert(getChannelMode<Servo>() == ChannelMode::Inline);
static_assert(TypeTag<Servo>::getName() == "mar.msg.Servo");
static_assert(HasTimestampTraitsCpt<Servo>);

static_assert(getChannelMode<LogT>() == ChannelMode::SerializedPool);
static_assert(HasSerializerTraitsCpt<LogT>);
static_assert(HasZeroCopyViewTraitsCpt<LogT>);
static_assert(Serializer<LogT>::getSchema() == "mar.msg.Log");
static_assert(Serializer<LogT>::getFileID() == "MLOG");
static_assert(IsFlatBuffersTableViewCpt<Log>);

static_assert(RawPODMessageCpt<SamplePoint>);
static_assert(RawPODMessageCpt<AlignedBlock16>);
static_assert(RawPODMessageCpt<SmallScalarFrame>);
static_assert(RawPODMessageCpt<LargeFixedFrame>);
static_assert(RawPODMessageCpt<VariableHeader>);

static_assert(getChannelMode<SamplePoint>() == ChannelMode::Inline);
static_assert(getChannelMode<AlignedBlock16>() == ChannelMode::Inline);
static_assert(getChannelMode<SmallScalarFrame>() == ChannelMode::Inline);
static_assert(getChannelMode<LargeFixedFrame>() == ChannelMode::RawPool);
static_assert(!is_raw_variable_v<LargeFixedFrame>);
static_assert(getChannelMode<VariableHeader>() == ChannelMode::RawPool);
static_assert(is_raw_variable_v<VariableHeader>);
static_assert(getChannelMode<DynamicEnvelopeT>() == ChannelMode::SerializedPool);
static_assert(getChannelMode<NestedAlignedPayloadT>() == ChannelMode::SerializedPool);
static_assert(getChannelMode<PlainRecordT>() == ChannelMode::SerializedPool);

static_assert(TypeTag<SamplePoint>::getName() == "mar.test_fbs.SamplePoint");
static_assert(TypeTag<SmallScalarFrame>::getName() == "mar.test_fbs.SmallScalarFrame");
static_assert(TypeTag<VariableHeader>::getName() == "mar.test_fbs.VariableHeader");
static_assert(TypeTag<DynamicEnvelopeT>::getName() == "mar.test_fbs.DynamicEnvelopeT");

static_assert(HasSerializerTraitsCpt<DynamicEnvelopeT>);
static_assert(HasZeroCopyViewTraitsCpt<DynamicEnvelopeT>);
static_assert(Serializer<DynamicEnvelopeT>::getSchema() == "mar.test_fbs.DynamicEnvelope");
static_assert(Serializer<DynamicEnvelopeT>::getFileID() == "FENV");
static_assert(Serializer<DynamicEnvelopeT>::kSlotAlignment == 16U);

static_assert(HasSerializerTraitsCpt<NestedAlignedPayloadT>);
static_assert(Serializer<NestedAlignedPayloadT>::getFileID().empty());
static_assert(Serializer<NestedAlignedPayloadT>::kSlotAlignment == 16U);

static_assert(HasSerializerTraitsCpt<PlainRecordT>);
static_assert(Serializer<PlainRecordT>::getFileID().empty());
static_assert(Serializer<PlainRecordT>::kSlotAlignment == 8U);

static_assert(IsFlatBuffersTableViewCpt<DynamicEnvelope>);
static_assert(IsFlatBuffersTableViewCpt<NestedAlignedPayload>);
static_assert(IsFlatBuffersTableViewCpt<PlainRecord>);
static_assert(!IsFlatBuffersTableViewCpt<DynamicEnvelopeT>);
static_assert(!IsFlatBuffersTableViewCpt<SmallScalarFrame>);

static_assert(HasTimestampTraitsCpt<SmallScalarFrame>);
static_assert(HasTimestampTraitsCpt<LargeFixedFrame>);
static_assert(HasTimestampTraitsCpt<VariableHeader>);
static_assert(HasTimestampTraitsCpt<DynamicEnvelopeT>);
static_assert(HasTimestampTraitsCpt<PlainRecordT>);

static_assert(!HasValuePublishCpt<Publisher<VariableHeader>, VariableHeader>);
static_assert(!HasFixedHandlePublishCpt<Publisher<VariableHeader>>);
static_assert(HasSizedHandlePublishCpt<Publisher<VariableHeader>>);
static_assert(!HasValueSubscribeCpt<Subscriber<VariableHeader>, VariableHeader>);

struct MethodTimestampNsStub {
    std::uint64_t ts { 0 };

    std::uint64_t timestamp() const noexcept
    {
        return ts;
    }
};

struct MethodTimestampPointStub {
    mar::osal::MonotonicTimePoint tp {};

    mar::osal::MonotonicTimePoint timestamp() const noexcept
    {
        return tp;
    }
};

static_assert(HasTimestampTraitsCpt<MethodTimestampNsStub>);
static_assert(HasTimestampTraitsCpt<MethodTimestampPointStub>);

TEST(FbsPubSubTest, InlineStructRoundTrip)
{
    const std::string topic_scalar = "fbs/" + uniqueTestName("inline_scalar");
    Publisher<SmallScalarFrame> pub(topic_scalar);
    Subscriber<SmallScalarFrame> sub(topic_scalar);

    EXPECT_EQ(pub.getChannelMode(), ChannelMode::Inline);
    EXPECT_EQ(sub.getChannelMode(), ChannelMode::Inline);

    const std::array<float, 4> vals { 1.25F, -2.5F, 3.75F, 4.0F };
    const SmallScalarFrame sent(
        1000000ULL,
        42U,
        flatbuffers::span<const float, 4>(vals.data(), vals.size())
    );
    ASSERT_TRUE(pub.publish(sent));

    SmallScalarFrame recv;
    ASSERT_TRUE(sub.subscribe(recv));
    EXPECT_EQ(recv.timestamp_ns(), 1000000ULL);
    EXPECT_EQ(recv.seq(), 42U);
    EXPECT_FLOAT_EQ(recv.values()->Get(0), 1.25F);
    EXPECT_FLOAT_EQ(recv.values()->Get(3), 4.0F);
    EXPECT_FALSE(sub.subscribe(recv));

    /* verify included force_align: 16 inline struct works without duplicate traits */
    const std::string topic_align = "fbs/" + uniqueTestName("inline_align16");
    Publisher<AlignedBlock16> pub_align(topic_align);
    Subscriber<AlignedBlock16> sub_align(topic_align);
    const AlignedBlock16 blk(0x0123456789ABCDEFULL, 0xFEDCBA9876543210ULL);
    ASSERT_TRUE(pub_align.publish(blk));

    AlignedBlock16 blk_out;
    ASSERT_TRUE(sub_align.subscribe(blk_out));
    EXPECT_EQ(blk_out.lo(), blk.lo());
    EXPECT_EQ(blk_out.hi(), blk.hi());
}

TEST(FbsPubSubTest, FixedRawPoolStructRoundTrip)
{
    const std::string topic = "fbs/" + uniqueTestName("fixed_raw_pool");
    Publisher<LargeFixedFrame> pub(topic, 8);
    Subscriber<LargeFixedFrame> sub(topic);

    EXPECT_EQ(pub.getChannelMode(), ChannelMode::RawPool);
    EXPECT_EQ(pub.getCapacity(), sizeof(LargeFixedFrame));

    std::array<std::uint8_t, 128> bytes {};
    for (std::size_t i = 0; i < bytes.size(); ++i)
    {
        bytes[i] = static_cast<std::uint8_t>((i * 3U) & 0xFFU);
    }

    auto wh = pub.tryLoan();
    ASSERT_TRUE(wh.has_value());
    const LargeFixedFrame frame(
        2500ULL,
        7U,
        0U,
        flatbuffers::span<const std::uint8_t, 128>(bytes.data(), bytes.size())
    );
    std::memcpy(wh->getData(), &frame, sizeof(frame));
    ASSERT_TRUE(pub.publish(std::move(*wh)));

    auto rh = sub.tryBorrow();
    ASSERT_TRUE(rh.has_value());
    const auto* view = rh->as<LargeFixedFrame>();
    ASSERT_NE(view, nullptr);
    EXPECT_EQ(view->timestamp_us(), 2500ULL);
    EXPECT_EQ(view->seq(), 7U);
    EXPECT_EQ(view->payload()->Get(127), bytes[127]);
    EXPECT_EQ(TimestampTraits<LargeFixedFrame>::nanoseconds(*view), 2500000LL);
}

TEST(FbsPubSubTest, VariableRawPoolHeaderWithTrailingPoints)
{
    const std::string topic = "fbs/" + uniqueTestName("var_raw_pool");
    constexpr std::size_t kSlotCapacity = 4096;
    Publisher<VariableHeader> pub(topic, kSlotCapacity, 8);
    Subscriber<VariableHeader> sub(topic);

    EXPECT_EQ(pub.getChannelMode(), ChannelMode::RawPool);
    EXPECT_EQ(pub.getCapacity(), kSlotCapacity);

    /* reject commit smaller than VariableHeader */
    {
        auto wh_small = pub.tryLoan();
        ASSERT_TRUE(wh_small.has_value());
        EXPECT_FALSE(pub.publish(std::move(*wh_small), sizeof(VariableHeader) - 1U));
    }

    constexpr std::size_t kPointOffset =
        mar::utils::alignUp(sizeof(VariableHeader), alignof(SamplePoint));
    constexpr std::uint32_t kCount = 3U;
    const std::size_t total_size = kPointOffset + kCount * sizeof(SamplePoint);

    auto wh = pub.tryLoan();
    ASSERT_TRUE(wh.has_value());
    const VariableHeader hdr(9000ULL, kCount, 0x5AU);
    std::memcpy(wh->getData(), &hdr, sizeof(hdr));
    const std::array<SamplePoint, kCount> pts {
        SamplePoint(1.0F, 2.0F, 3.0F),
        SamplePoint(4.0F, 5.0F, 6.0F),
        SamplePoint(7.0F, 8.0F, 9.0F),
    };
    std::memcpy(wh->getData() + kPointOffset, pts.data(), sizeof(pts));
    ASSERT_TRUE(pub.publish(std::move(*wh), total_size));

    auto rh = sub.tryBorrow();
    ASSERT_TRUE(rh.has_value());
    EXPECT_EQ(rh->getSize(), total_size);
    const auto* rx_hdr = rh->as<VariableHeader>();
    ASSERT_NE(rx_hdr, nullptr);
    EXPECT_EQ(rx_hdr->timestamp_ns(), 9000ULL);
    EXPECT_EQ(rx_hdr->element_count(), kCount);
    EXPECT_EQ(rx_hdr->flags(), 0x5AU);

    SamplePoint rx_pt;
    std::memcpy(&rx_pt, rh->getData() + kPointOffset + 2U * sizeof(SamplePoint), sizeof(rx_pt));
    EXPECT_FLOAT_EQ(rx_pt.x(), 7.0F);
    EXPECT_FLOAT_EQ(rx_pt.y(), 8.0F);
    EXPECT_FLOAT_EQ(rx_pt.z(), 9.0F);
}

TEST(FbsPubSubTest, SerializedRootTableWithFileIDAndRecursiveAlign16)
{
    const std::string topic = "fbs/" + uniqueTestName("serialized_root");

    /* recursive force_align: 16 demands 16-byte multiple slot capacity */
    EXPECT_THROW((Publisher<DynamicEnvelopeT>(topic + "_bad", 24U, 4U)), std::invalid_argument);

    Publisher<DynamicEnvelopeT> pub(topic, 1024U, 8U);
    Subscriber<DynamicEnvelopeT> sub(topic);

    EXPECT_EQ(pub.getChannelMode(), ChannelMode::SerializedPool);
    EXPECT_EQ(pub.getCapacity(), 1024U);

    DynamicEnvelopeT msg;
    msg.timestamp_ns = 123456789LL;
    msg.label = "frame_alpha";
    msg.points.emplace_back(1.0F, 2.0F, 3.0F);
    msg.points.emplace_back(-4.0F, 5.5F, -6.25F);
    msg.nested = std::make_unique<NestedAlignedPayloadT>();
    msg.nested->block =
        std::make_unique<AlignedBlock16>(0x1122334455667788ULL, 0x99AABBCCDDEEFF00ULL);
    msg.nested->note = "aligned_leaf";

    ASSERT_TRUE(pub.publish(msg));

    /* verify zero-copy tryBorrow + Serializer::tryView with file identifier and 16B alignment */
    {
        auto rh = sub.tryBorrow();
        ASSERT_TRUE(rh.has_value());
        const std::byte* raw_ptr = rh->getData();
        ASSERT_NE(raw_ptr, nullptr);
        ASSERT_GE(
            rh->getSize(),
            sizeof(flatbuffers::uoffset_t) + flatbuffers::kFileIdentifierLength
        );
        EXPECT_TRUE(flatbuffers::BufferHasIdentifier(raw_ptr, "FENV"));
        const auto* view = Serializer<DynamicEnvelopeT>::tryView(*rh);
        ASSERT_NE(view, nullptr);
        EXPECT_EQ(view->timestamp_ns(), 123456789LL);
        ASSERT_NE(view->label(), nullptr);
        EXPECT_EQ(view->label()->str(), "frame_alpha");
        ASSERT_NE(view->points(), nullptr);
        ASSERT_EQ(view->points()->size(), 2U);
        EXPECT_FLOAT_EQ(view->points()->Get(1)->z(), -6.25F);
        ASSERT_NE(view->nested(), nullptr);
        ASSERT_NE(view->nested()->block(), nullptr);
        EXPECT_TRUE(mar::utils::isAligned(view->nested()->block(), 16U));
        EXPECT_EQ(view->nested()->block()->lo(), 0x1122334455667788ULL);
        EXPECT_EQ(view->nested()->block()->hi(), 0x99AABBCCDDEEFF00ULL);
        ASSERT_NE(view->nested()->note(), nullptr);
        EXPECT_EQ(view->nested()->note()->str(), "aligned_leaf");
    }

    /* subscribe into `out`, then verify reusing `out` clears absent optional fields */
    ASSERT_TRUE(pub.publish(msg));
    DynamicEnvelopeT out;
    ASSERT_TRUE(sub.subscribe(out));
    EXPECT_EQ(out.label, "frame_alpha");
    ASSERT_EQ(out.points.size(), 2U);
    ASSERT_NE(out.nested, nullptr);
    ASSERT_NE(out.nested->block, nullptr);
    EXPECT_EQ(out.nested->note, "aligned_leaf");

    DynamicEnvelopeT empty_msg;
    empty_msg.timestamp_ns = 223456789LL;
    ASSERT_TRUE(pub.publish(empty_msg));
    ASSERT_TRUE(sub.subscribe(out));
    EXPECT_EQ(out.timestamp_ns, 223456789LL);
    EXPECT_TRUE(out.label.empty());
    EXPECT_TRUE(out.points.empty());
    EXPECT_EQ(out.nested, nullptr);
}

TEST(FbsPubSubTest, SerializedNonRootPlainTableAndOverflowTracking)
{
    const std::string topic = "fbs/" + uniqueTestName("serialized_plain");
    Publisher<PlainRecordT> pub(topic, 128U, 4U);
    Subscriber<PlainRecordT> sub(topic);

    PlainRecordT ok;
    ok.timestamp_ns = 500LL;
    ok.tag = "ok";
    ok.values = { 1.0F, 2.0F };
    ASSERT_TRUE(pub.publish(ok));

    PlainRecordT out;
    ASSERT_TRUE(sub.subscribe(out));
    EXPECT_EQ(out.timestamp_ns, 500LL);
    EXPECT_EQ(out.tag, "ok");
    ASSERT_EQ(out.values.size(), 2U);
    EXPECT_FLOAT_EQ(out.values[1], 2.0F);

    PlainRecordT huge;
    huge.timestamp_ns = 600LL;
    huge.tag.assign(256U, 'x');
    EXPECT_FALSE(pub.publish(huge));
    EXPECT_EQ(pub.getSerializeErrorCount(), 1U);
    EXPECT_EQ(pub.getDroppedCount(), 1U);
}

TEST(FbsPubSubTest, SynchronizerAutoTimestampWithFbsStructAndTable)
{
    const std::string t_scalar = "fbs/" + uniqueTestName("sync_scalar");
    const std::string t_env = "fbs/" + uniqueTestName("sync_env");
    Publisher<SmallScalarFrame> pub_s(t_scalar);
    Publisher<DynamicEnvelopeT> pub_e(t_env, 512U, 8U);
    Subscriber<SmallScalarFrame> sub_s(t_scalar);
    Subscriber<DynamicEnvelopeT> sub_e(t_env);

    SEAMSynchronizer<8, SmallScalarFrame, DynamicEnvelopeT> seam(Duration::fromMilliseconds(5));
    const std::array<float, 4> vals { 0.5F, 1.5F, 2.5F, 3.5F };
    ASSERT_TRUE(pub_s.publish(SmallScalarFrame(
        10'000'000ULL,
        1U,
        flatbuffers::span<const float, 4>(vals.data(), vals.size())
    )));

    DynamicEnvelopeT env;
    env.timestamp_ns = 11'000'000LL;
    env.label = "synced";
    ASSERT_TRUE(pub_e.publish(env));

    int synced = 0;
    const std::size_t emitted = seam.pollAndSync(
        [&](const SmallScalarFrame& s, const DynamicEnvelopeT& e) {
            EXPECT_EQ(s.seq(), 1U);
            EXPECT_EQ(e.label, "synced");
            ++synced;
        },
        sub_s,
        sub_e
    );
    EXPECT_EQ(emitted, 1U);
    EXPECT_EQ(synced, 1);

    /* verify `timestamp_us()` accessor conversion and `timestamp()` const accessors */
    LatestTimeSynchronizer<SmallScalarFrame, LargeFixedFrame> latest;
    EXPECT_TRUE(latest.push<0>(SmallScalarFrame(5'000'000ULL, 2U)));
    EXPECT_TRUE(latest.push<1>(LargeFixedFrame(5000ULL, 9U, 0U)));
    EXPECT_FALSE(latest.trySync().has_value());
    EXPECT_TRUE(latest.push<1>(LargeFixedFrame(15000ULL, 10U, 0U)));
    EXPECT_TRUE(latest.push<0>(SmallScalarFrame(15'000'000ULL, 3U)));
    auto matched = latest.trySync();
    ASSERT_TRUE(matched.has_value());
    EXPECT_EQ(std::get<0>(*matched).seq(), 3U);
    EXPECT_EQ(std::get<1>(*matched).seq(), 10U);
    EXPECT_NEAR(latest.getEstimatedRateHz<1>(), 100.0, 1e-6);

    const MethodTimestampNsStub ts_ns_stub { 42'000ULL };
    const MethodTimestampPointStub ts_tp_stub {
        mar::osal::MonotonicTimePoint::fromNanoseconds(84'000LL)
    };
    EXPECT_EQ(TimestampTraits<MethodTimestampNsStub>::nanoseconds(ts_ns_stub), 42'000LL);
    EXPECT_EQ(TimestampTraits<MethodTimestampPointStub>::nanoseconds(ts_tp_stub), 84'000LL);
}

TEST(FbsPubSubTest, CrossProcessSerializedFbsRoundTrip)
{
    const std::string topic = "fbs/" + uniqueTestName("cross_proc_env");
    Publisher<DynamicEnvelopeT> pub(topic, 1024U, 8U);

    DynamicEnvelopeT sent;
    sent.timestamp_ns = 777'000LL;
    sent.label = "cross_proc";
    sent.points.emplace_back(9.0F, 8.0F, 7.0F);
    sent.nested = std::make_unique<NestedAlignedPayloadT>();
    sent.nested->block = std::make_unique<AlignedBlock16>(42ULL, 84ULL);
    sent.nested->note = "ok";
    ASSERT_TRUE(pub.publish(sent));

    const pid_t pid = ::fork();
    ASSERT_GE(pid, 0);
    if (pid == 0)
    {
        Subscriber<DynamicEnvelopeT> sub(topic);
        DynamicEnvelopeT rx;
        const bool ok = sub.subscribe(rx) && rx.timestamp_ns == 777'000LL
            && rx.label == "cross_proc" && rx.points.size() == 1U && rx.nested != nullptr
            && rx.nested->block != nullptr && rx.nested->block->lo() == 42ULL
            && rx.nested->block->hi() == 84ULL && rx.nested->note == "ok";
        ::_exit(ok ? 0 : 1);
    }

    int status = 0;
    ASSERT_EQ(::waitpid(pid, &status, 0), pid);
    ASSERT_TRUE(WIFEXITED(status));
    EXPECT_EQ(WEXITSTATUS(status), 0);
}

TEST(FbsPubSubTest, BuiltInImuAndServoInlineAndSync)
{
    const std::string imu_topic = "sensors/" + uniqueTestName("imu");
    const std::string servo_topic = "actuators/" + uniqueTestName("servo");
    Publisher<Imu> pub_imu(imu_topic);
    Subscriber<Imu> sub_imu(imu_topic);
    Publisher<Servo> pub_servo(servo_topic);
    Subscriber<Servo> sub_servo(servo_topic);

    const Imu tx_imu(12'000ULL, 11U, 0.1F, 0.2F, 0.3F, 0.0F, 0.0F, 9.81F);
    const Servo tx_servo(12'050ULL, 22U, 1.5F, -0.5F, 2.25F, true);
    ASSERT_TRUE(pub_imu.publish(tx_imu));
    ASSERT_TRUE(pub_servo.publish(tx_servo));

    SEAMSynchronizer<8, Imu, Servo> sync(Duration::fromMicroseconds(100));
    int synced = 0;
    const std::size_t emitted = sync.pollAndSync(
        [&](const Imu& rx_imu, const Servo& rx_servo) {
            EXPECT_EQ(rx_imu.timestamp_us(), 12'000ULL);
            EXPECT_EQ(rx_imu.seq(), 11U);
            EXPECT_FLOAT_EQ(rx_imu.gyro_x(), 0.1F);
            EXPECT_FLOAT_EQ(rx_imu.gyro_y(), 0.2F);
            EXPECT_FLOAT_EQ(rx_imu.gyro_z(), 0.3F);
            EXPECT_FLOAT_EQ(rx_imu.accel_z(), 9.81F);
            EXPECT_EQ(rx_servo.timestamp_us(), 12'050ULL);
            EXPECT_EQ(rx_servo.seq(), 22U);
            EXPECT_FLOAT_EQ(rx_servo.position(), 1.5F);
            EXPECT_FLOAT_EQ(rx_servo.velocity(), -0.5F);
            EXPECT_FLOAT_EQ(rx_servo.torque(), 2.25F);
            EXPECT_TRUE(rx_servo.enable());
            ++synced;
        },
        sub_imu,
        sub_servo
    );
    EXPECT_EQ(emitted, 1U);
    EXPECT_EQ(synced, 1);
}

TEST(FbsPubSubTest, BuiltInHeaderAndStructuredLogRoundTrip)
{
    const std::string hdr_topic = "meta/" + uniqueTestName("hdr");
    Publisher<Header> hdr_pub(hdr_topic);
    Subscriber<Header> hdr_sub(hdr_topic);

    const Header tx_hdr(987'654'321ULL, 42U, 7U);
    ASSERT_TRUE(hdr_pub.publish(tx_hdr));
    Header rx_hdr;
    ASSERT_TRUE(hdr_sub.subscribe(rx_hdr));
    EXPECT_EQ(rx_hdr.timestamp_ns(), 987'654'321ULL);
    EXPECT_EQ(rx_hdr.seq(), 42U);
    EXPECT_EQ(rx_hdr.frame_id(), 7U);
    EXPECT_EQ(TimestampTraits<Header>::nanoseconds(rx_hdr), 987'654'321LL);

    const std::string log_topic = "logs/" + uniqueTestName("board01");
    Publisher<LogT> log_pub(log_topic, 1024U, 4U);
    Subscriber<LogT> log_sub(log_topic);

    LogT tx_log;
    tx_log.monotonic_us = 123'456ULL;
    tx_log.realtime_us = 1'700'000'000'000'000LL;
    tx_log.seq = 9U;
    tx_log.pid = 1001U;
    tx_log.tid = 1002U;
    tx_log.line = 88U;
    tx_log.level = mar::msg::LogSeverity_Error;
    tx_log.truncated = false;
    tx_log.hostname = "galaxy-pi-01";
    tx_log.tag = "comm";
    tx_log.file = "publisher.hpp";
    tx_log.function = "publish";
    tx_log.message = "pool saturated";
    ASSERT_TRUE(log_pub.publish(tx_log));

    auto rh = log_sub.tryBorrow();
    ASSERT_TRUE(rh.has_value());
    const std::byte* raw_ptr = rh->getData();
    ASSERT_NE(raw_ptr, nullptr);
    EXPECT_TRUE(flatbuffers::BufferHasIdentifier(raw_ptr, "MLOG"));
    const Log* view = Serializer<LogT>::tryView(*rh);
    ASSERT_NE(view, nullptr);
    EXPECT_EQ(view->monotonic_us(), 123'456ULL);
    EXPECT_EQ(view->realtime_us(), 1'700'000'000'000'000LL);
    EXPECT_EQ(view->seq(), 9U);
    EXPECT_EQ(view->pid(), 1001U);
    EXPECT_EQ(view->tid(), 1002U);
    EXPECT_EQ(view->line(), 88U);
    EXPECT_EQ(view->level(), mar::msg::LogSeverity_Error);
    EXPECT_FALSE(view->truncated());
    ASSERT_NE(view->hostname(), nullptr);
    EXPECT_EQ(view->hostname()->string_view(), "galaxy-pi-01");
    ASSERT_NE(view->tag(), nullptr);
    EXPECT_EQ(view->tag()->string_view(), "comm");
    ASSERT_NE(view->file(), nullptr);
    EXPECT_EQ(view->file()->string_view(), "publisher.hpp");
    ASSERT_NE(view->function(), nullptr);
    EXPECT_EQ(view->function()->string_view(), "publish");
    ASSERT_NE(view->message(), nullptr);
    EXPECT_EQ(view->message()->string_view(), "pool saturated");

    /* publish a minimal second record and verify reused output object clears omitted strings */
    LogT tx_log2;
    tx_log2.seq = 10U;
    tx_log2.level = mar::msg::LogSeverity_Info;
    tx_log2.message = "recovered";
    ASSERT_TRUE(log_pub.publish(tx_log2));

    LogT rx_log = tx_log;
    ASSERT_TRUE(log_sub.subscribe(rx_log));
    EXPECT_EQ(rx_log.seq, 10U);
    EXPECT_EQ(rx_log.level, mar::msg::LogSeverity_Info);
    EXPECT_TRUE(rx_log.hostname.empty());
    EXPECT_TRUE(rx_log.tag.empty());
    EXPECT_EQ(rx_log.message, "recovered");
}

TEST(FbsPubSubTest, BuiltinImuAndLogSequentialRetentionAndMissedReporting)
{
    const std::string imu_topic = "fbs/" + uniqueTestName("seq_imu");
    Publisher<Imu> imu_pub(imu_topic);
    Subscriber<Imu> imu_latest(imu_topic);
    Subscriber<Imu> imu_seq(imu_topic, ReceivePolicy::Sequential);
    EXPECT_EQ(imu_seq.getHistoryCapacity(), imu_pub.getDepth());

    for (std::uint32_t i = 1; i <= 10U; ++i)
    {
        ASSERT_TRUE(imu_pub.publish(Imu(i * 1000ULL, i, 0, 0, 0, 0, 0, 9.81F)));
    }

    Imu rx_imu;
    ReceiveInfo info {};
    ASSERT_TRUE(imu_latest.subscribe(rx_imu, info));
    EXPECT_EQ(rx_imu.seq(), 10U);
    EXPECT_EQ(info.missed, 9U);
    EXPECT_FALSE(imu_latest.subscribe(rx_imu, info));

    for (std::uint32_t expected = 1; expected <= 10U; ++expected)
    {
        ASSERT_TRUE(imu_seq.subscribe(rx_imu, info));
        EXPECT_EQ(rx_imu.seq(), expected);
        EXPECT_EQ(info.missed, 0U);
    }
    EXPECT_EQ(imu_seq.getMissedCount(), 0U);
    EXPECT_FALSE(imu_seq.subscribe(rx_imu, info));

    const std::string log_topic = "fbs/" + uniqueTestName("seq_log");
    Publisher<LogT> log_pub(log_topic, 4096U, 8U);
    Subscriber<LogT> log_seq(log_topic, ReceivePolicy::Sequential);
    EXPECT_EQ(log_seq.getHistoryCapacity(), 7U);

    for (std::uint64_t i = 1; i <= 7U; ++i)
    {
        LogT rec;
        rec.seq = i;
        rec.level = mar::msg::LogSeverity_Info;
        rec.message = "entry_" + std::to_string(i);
        ASSERT_TRUE(log_pub.publish(rec));
    }

    LogT out_log;
    for (std::uint64_t expected = 1; expected <= 7U; ++expected)
    {
        ASSERT_TRUE(log_seq.subscribe(out_log, info));
        EXPECT_EQ(out_log.seq, expected);
        EXPECT_EQ(out_log.message, "entry_" + std::to_string(expected));
        EXPECT_EQ(info.missed, 0U);
    }
    EXPECT_EQ(log_seq.getMissedCount(), 0U);

    /* overflow past depth-1=7 retained records reports exact missed count */
    for (std::uint64_t i = 8; i <= 17U; ++i)
    {
        LogT rec;
        rec.seq = i;
        rec.level = mar::msg::LogSeverity_Warn;
        rec.message = "burst_" + std::to_string(i);
        ASSERT_TRUE(log_pub.publish(rec));
    }
    ASSERT_TRUE(log_seq.subscribe(out_log, info));
    EXPECT_EQ(out_log.seq, 11U);
    EXPECT_EQ(info.missed, 3U);
    EXPECT_EQ(log_seq.getMissedCount(), 3U);
}

TEST(FbsPubSubTest, CrossDirectoryHeaderIncludeAndCompilerIndependentTypeTag)
{
    static_assert(TypeTag<LogT>::getName() == "mar.msg.LogT");
    static_assert(TypeTag<mar::test_fbs::CrossHeaderSampleT>::getName()
                  == "mar.test_fbs.CrossHeaderSampleT");

    const std::string topic = "fbs/" + uniqueTestName("cross_hdr");
    Publisher<mar::test_fbs::CrossHeaderSampleT> pub(topic, 2048U, 4U);
    Subscriber<mar::test_fbs::CrossHeaderSampleT> sub(topic);

    mar::test_fbs::CrossHeaderSampleT tx {};
    tx.header = std::make_unique<Header>(555'000ULL, 7U, 3U);
    tx.label = "cross_dir_ok";
    ASSERT_TRUE(pub.publish(tx));

    mar::test_fbs::CrossHeaderSampleT rx {};
    ASSERT_TRUE(sub.subscribe(rx));
    ASSERT_NE(rx.header, nullptr);
    EXPECT_EQ(rx.header->timestamp_ns(), 555'000ULL);
    EXPECT_EQ(rx.header->seq(), 7U);
    EXPECT_EQ(rx.header->frame_id(), 3U);
    EXPECT_EQ(rx.label, "cross_dir_ok");
}

} // namespace
