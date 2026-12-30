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
#include <span>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

// FlatBuffers library
#include <flatbuffers/flatbuffers.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/base_publisher.hpp"
#include "miniawarch/comm/base_subscriber.hpp"
#include "miniawarch/comm/ipc/latest_time_synchronizer.hpp"
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/seam_synchronizer.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/osal/time.hpp"
#include "utils.hpp"

namespace {

using mar::comm::BasePublisher;
using mar::comm::BaseSubscriber;
using mar::comm::HasSerializerTraitsCpt;
using mar::comm::HasZeroCopyViewTraitsCpt;
using mar::comm::PublisherLikeCpt;
using mar::comm::ReceiveInfo;
using mar::comm::ReceivePolicy;
using mar::comm::ReconnectStatus;
using mar::comm::Serializer;
using mar::comm::SubscriberLikeCpt;
using mar::comm::verifyFlatBuffer;
using mar::comm::ZeroCopyPublisherLikeCpt;
using mar::comm::ZeroCopySubscriberLikeCpt;
using mar::comm::ipc::CleanupResult;
using mar::comm::ipc::LatestTimeSynchronizer;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::SEAMSynchronizer;
using mar::comm::ipc::Subscriber;
using mar::comm::layout::ChannelMode;
using mar::comm::layout::RawVariable;
using mar::osal::Duration;
using mar::test::uniqueTestName;

struct SmallImuMsg {
    std::uint64_t timestamp_ns;
    std::uint32_t seq;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accel_x;
    float accel_y;
    float accel_z;
};

struct SmallImuTwin {
    std::uint64_t timestamp_ns;
    std::uint32_t seq;
    float gyro_x;
    float gyro_y;
    float gyro_z;
    float accel_x;
    float accel_y;
    float accel_z;
};

struct Boundary64Msg {
    std::uint8_t data[64];
};

struct Boundary65Msg {
    std::uint8_t data[65];
};

struct LargeImageMsg {
    std::uint64_t timestamp_ns;
    std::uint64_t frame_id;
    std::uint8_t pixels[512];
};

struct PointXYZI {
    float x;
    float y;
    float z;
    float intensity;
};

struct CloudHeader {
    static constexpr bool kRawVariable = true;
    std::uint64_t timestamp_ns;
    std::uint32_t point_count;
    std::uint32_t flags;
};

struct ThirdPartyVarHeader {
    std::uint64_t seq;
    std::uint32_t byte_len;
    std::uint32_t reserved;
};

struct Waypoint {
    float x { 0.0F };
    float y { 0.0F };
    float z { 0.0F };
    float speed { 0.0F };
};

struct PathPlanMsg {
    std::int64_t timestamp_ns { 0 };
    std::string frame_id {};
    std::vector<Waypoint> waypoints {};
};

struct PathPlanAlt {
    std::int64_t timestamp_ns { 0 };
    std::string frame_id {};
    std::vector<Waypoint> waypoints {};
};

struct FailUnpackMsg {
    std::uint32_t seq { 0 };
    std::string label {};
};

struct Aligned16Msg {
    std::uint64_t lo { 0 };
    std::uint64_t hi { 0 };
    std::string tag {};
};

FLATBUFFERS_MANUALLY_ALIGNED_STRUCT(4) WaypointFbs final
{
private:
    float x_;
    float y_;
    float z_;
    float speed_;

public:
    WaypointFbs(float x, float y, float z, float speed) noexcept:
        x_(flatbuffers::EndianScalar(x)),
        y_(flatbuffers::EndianScalar(y)),
        z_(flatbuffers::EndianScalar(z)),
        speed_(flatbuffers::EndianScalar(speed))
    {}

    float x() const noexcept
    {
        return flatbuffers::EndianScalar(x_);
    }

    float y() const noexcept
    {
        return flatbuffers::EndianScalar(y_);
    }

    float z() const noexcept
    {
        return flatbuffers::EndianScalar(z_);
    }

    float speed() const noexcept
    {
        return flatbuffers::EndianScalar(speed_);
    }
};
FLATBUFFERS_STRUCT_END(WaypointFbs, 16);

FLATBUFFERS_MANUALLY_ALIGNED_STRUCT(16) Vec16Fbs final
{
private:
    std::uint64_t lo_;
    std::uint64_t hi_;

public:
    Vec16Fbs(std::uint64_t lo, std::uint64_t hi) noexcept:
        lo_(flatbuffers::EndianScalar(lo)),
        hi_(flatbuffers::EndianScalar(hi))
    {}

    std::uint64_t lo() const noexcept
    {
        return flatbuffers::EndianScalar(lo_);
    }

    std::uint64_t hi() const noexcept
    {
        return flatbuffers::EndianScalar(hi_);
    }
};
FLATBUFFERS_STRUCT_END(Vec16Fbs, 16);

struct Aligned16Table final: private flatbuffers::Table {
    enum FlatBuffersVTableOffset : flatbuffers::voffset_t {
        VT_VEC = 4,
        VT_TAG = 6,
    };

    const Vec16Fbs* vec() const noexcept
    {
        return GetStruct<const Vec16Fbs*>(VT_VEC);
    }

    const flatbuffers::String* tag() const noexcept
    {
        return GetPointer<const flatbuffers::String*>(VT_TAG);
    }

    bool Verify(flatbuffers::Verifier& verifier) const noexcept
    {
        return VerifyTableStart(verifier) && VerifyField<Vec16Fbs>(verifier, VT_VEC, 16)
            && VerifyOffset(verifier, VT_TAG) && verifier.VerifyString(tag())
            && verifier.EndTable();
    }
};

struct PathPlanTable final: private flatbuffers::Table {
    enum FlatBuffersVTableOffset : flatbuffers::voffset_t {
        VT_TIMESTAMP_NS = 4,
        VT_FRAME_ID = 6,
        VT_WAYPOINTS = 8,
    };

    std::int64_t timestamp_ns() const noexcept
    {
        return GetField<std::int64_t>(VT_TIMESTAMP_NS, 0);
    }

    const flatbuffers::String* frame_id() const noexcept
    {
        return GetPointer<const flatbuffers::String*>(VT_FRAME_ID);
    }

    const flatbuffers::Vector<const WaypointFbs*>* waypoints() const noexcept
    {
        return GetPointer<const flatbuffers::Vector<const WaypointFbs*>*>(VT_WAYPOINTS);
    }

    bool Verify(flatbuffers::Verifier& verifier) const noexcept
    {
        return VerifyTableStart(verifier) && VerifyField<std::int64_t>(verifier, VT_TIMESTAMP_NS, 8)
            && VerifyOffset(verifier, VT_FRAME_ID) && verifier.VerifyString(frame_id())
            && VerifyOffset(verifier, VT_WAYPOINTS) && verifier.VerifyVector(waypoints())
            && verifier.EndTable();
    }
};

flatbuffers::Offset<PathPlanTable>
buildPathPlanTable(flatbuffers::FlatBufferBuilder& builder, const PathPlanMsg& msg)
{
    const auto frame_off = builder.CreateString(msg.frame_id);
    WaypointFbs* wp_dst = nullptr;
    const auto wp_off = builder.CreateUninitializedVectorOfStructs(msg.waypoints.size(), &wp_dst);
    for (std::size_t i = 0; i < msg.waypoints.size(); ++i)
    {
        wp_dst[i] = WaypointFbs(
            msg.waypoints[i].x,
            msg.waypoints[i].y,
            msg.waypoints[i].z,
            msg.waypoints[i].speed
        );
    }
    const flatbuffers::uoffset_t start = builder.StartTable();
    builder.AddElement<std::int64_t>(PathPlanTable::VT_TIMESTAMP_NS, msg.timestamp_ns, 0);
    builder.AddOffset(PathPlanTable::VT_FRAME_ID, frame_off);
    builder.AddOffset(PathPlanTable::VT_WAYPOINTS, wp_off);
    return flatbuffers::Offset<PathPlanTable>(builder.EndTable(start));
}

} // namespace

namespace mar::comm::layout {
template<>
inline constexpr bool is_raw_variable_v<ThirdPartyVarHeader> = true;
} // namespace mar::comm::layout

namespace mar::comm {
template<>
struct SerializerTraits<PathPlanMsg> {
    using view_type = PathPlanTable;

    static constexpr std::string_view getSchema() noexcept
    {
        return "test.PathPlan";
    }

    static constexpr const char* getFileID() noexcept
    {
        return "AWPP";
    }

    static flatbuffers::Offset<PathPlanTable>
    pack(flatbuffers::FlatBufferBuilder& builder, const PathPlanMsg& msg)
    {
        return buildPathPlanTable(builder, msg);
    }

    static const PathPlanTable* tryView(std::span<const std::byte> bytes) noexcept
    {
        if (!verifyFlatBuffer<PathPlanTable>(bytes, getFileID()))
        {
            return nullptr;
        }
        return flatbuffers::GetRoot<PathPlanTable>(bytes.data());
    }

    static bool unpack(std::span<const std::byte> bytes, PathPlanMsg& out)
    {
        const PathPlanTable* tbl = tryView(bytes);
        if (tbl == nullptr)
        {
            return false;
        }
        out.timestamp_ns = tbl->timestamp_ns();
        out.frame_id = tbl->frame_id() != nullptr ? tbl->frame_id()->str() : std::string {};
        out.waypoints.clear();
        if (const auto* wps = tbl->waypoints(); wps != nullptr)
        {
            out.waypoints.reserve(wps->size());
            for (const WaypointFbs* wp: *wps)
            {
                out.waypoints.push_back(Waypoint { wp->x(), wp->y(), wp->z(), wp->speed() });
            }
        }
        return true;
    }
};

template<>
struct SerializerTraits<PathPlanAlt> {
    static constexpr std::string_view getSchema() noexcept
    {
        return "test.PathPlanAlt";
    }

    static flatbuffers::Offset<PathPlanTable>
    pack(flatbuffers::FlatBufferBuilder& builder, const PathPlanAlt& msg)
    {
        PathPlanMsg tmp { msg.timestamp_ns, msg.frame_id, msg.waypoints };
        return buildPathPlanTable(builder, tmp);
    }

    static bool unpack(std::span<const std::byte>, PathPlanAlt&)
    {
        return false;
    }
};

template<>
struct SerializerTraits<FailUnpackMsg> {
    static constexpr std::string_view getSchema() noexcept
    {
        return "test.FailUnpack";
    }

    static flatbuffers::Offset<PathPlanTable>
    pack(flatbuffers::FlatBufferBuilder& builder, const FailUnpackMsg& msg)
    {
        if (msg.seq == 999U)
        {
            return flatbuffers::Offset<PathPlanTable> {};
        }
        if (msg.seq == 888U)
        {
            throw std::runtime_error("pack user failure");
        }
        PathPlanMsg tmp { static_cast<std::int64_t>(msg.seq), msg.label, {} };
        return buildPathPlanTable(builder, tmp);
    }

    static bool unpack(std::span<const std::byte> bytes, FailUnpackMsg& out)
    {
        if (!verifyFlatBuffer<PathPlanTable>(bytes))
        {
            return false;
        }
        const auto* tbl = flatbuffers::GetRoot<PathPlanTable>(bytes.data());
        if (tbl->timestamp_ns() == 777)
        {
            return false;
        }
        out.seq = static_cast<std::uint32_t>(tbl->timestamp_ns());
        out.label = tbl->frame_id() != nullptr ? tbl->frame_id()->str() : std::string {};
        return true;
    }
};

template<>
struct SerializerTraits<Aligned16Msg> {
    using view_type = Aligned16Table;
    static constexpr std::size_t kMinAlignment = 16;

    static constexpr std::string_view getSchema() noexcept
    {
        return "test.Aligned16";
    }

    static flatbuffers::Offset<Aligned16Table>
    pack(flatbuffers::FlatBufferBuilder& builder, const Aligned16Msg& msg)
    {
        const auto tag_off = builder.CreateString(msg.tag);
        const Vec16Fbs v(msg.lo, msg.hi);
        const flatbuffers::uoffset_t start = builder.StartTable();
        builder.AddStruct(Aligned16Table::VT_VEC, &v);
        builder.AddOffset(Aligned16Table::VT_TAG, tag_off);
        return flatbuffers::Offset<Aligned16Table>(builder.EndTable(start));
    }

    static const Aligned16Table* tryView(std::span<const std::byte> bytes) noexcept
    {
        if (!verifyFlatBuffer<Aligned16Table>(bytes))
        {
            return nullptr;
        }
        return flatbuffers::GetRoot<Aligned16Table>(bytes.data());
    }

    static bool unpack(std::span<const std::byte> bytes, Aligned16Msg& out)
    {
        const auto* tbl = tryView(bytes);
        if (tbl == nullptr || tbl->vec() == nullptr)
        {
            return false;
        }
        out.lo = tbl->vec()->lo();
        out.hi = tbl->vec()->hi();
        out.tag = tbl->tag() != nullptr ? tbl->tag()->str() : std::string {};
        return true;
    }
};
} // namespace mar::comm

namespace {

template<typename PubT, typename ArgT>
concept CanValuePublishCpt = requires(PubT& p, const ArgT& v) { p.publish(v); };

template<typename PubT>
concept CanOneArgHandlePublishCpt =
    requires(PubT& p, typename PubT::WriteHandle&& h) { p.publish(std::move(h)); };

template<typename PubT>
concept CanSizedHandlePublishCpt =
    requires(PubT& p, typename PubT::WriteHandle&& h, std::size_t n) {
        p.publish(std::move(h), n);
    };

template<typename SubT, typename ArgT>
concept CanValueSubscribeCpt = requires(SubT& s, ArgT& out) { s.subscribe(out); };

static_assert(sizeof(SmallImuMsg) <= 64);
static_assert(sizeof(SmallImuMsg) == sizeof(SmallImuTwin));
static_assert(sizeof(Boundary64Msg) == 64);
static_assert(sizeof(Boundary65Msg) == 65);
static_assert(sizeof(LargeImageMsg) > 64);
static_assert(sizeof(CloudHeader) <= 64);

static_assert(Publisher<SmallImuMsg>::getChannelMode() == ChannelMode::Inline);
static_assert(Publisher<Boundary64Msg>::getChannelMode() == ChannelMode::Inline);
static_assert(Publisher<Boundary65Msg>::getChannelMode() == ChannelMode::RawPool);
static_assert(Publisher<LargeImageMsg>::getChannelMode() == ChannelMode::RawPool);
static_assert(Publisher<CloudHeader>::getChannelMode() == ChannelMode::RawPool);
static_assert(Publisher<CloudHeader>::kRawVariable);
static_assert(Publisher<ThirdPartyVarHeader>::getChannelMode() == ChannelMode::RawPool);
static_assert(Publisher<ThirdPartyVarHeader>::kRawVariable);
static_assert(Publisher<RawVariable<SmallImuMsg>>::getChannelMode() == ChannelMode::RawPool);
static_assert(Publisher<RawVariable<SmallImuMsg>>::kRawVariable);
static_assert(Publisher<PathPlanMsg>::getChannelMode() == ChannelMode::SerializedPool);
static_assert(HasSerializerTraitsCpt<PathPlanMsg>);
static_assert(HasZeroCopyViewTraitsCpt<PathPlanMsg>);

static_assert(!CanValuePublishCpt<Publisher<CloudHeader>, CloudHeader>);
static_assert(!CanOneArgHandlePublishCpt<Publisher<CloudHeader>>);
static_assert(CanSizedHandlePublishCpt<Publisher<CloudHeader>>);
static_assert(!CanValueSubscribeCpt<Subscriber<CloudHeader>, CloudHeader>);

static_assert(PublisherLikeCpt<Publisher<PathPlanMsg>>);
static_assert(!ZeroCopyPublisherLikeCpt<Publisher<PathPlanMsg>>);
static_assert(SubscriberLikeCpt<Subscriber<PathPlanMsg>>);
static_assert(ZeroCopySubscriberLikeCpt<Subscriber<PathPlanMsg>>);
static_assert(
    !noexcept(std::declval<Publisher<PathPlanMsg>&>().publish(std::declval<const PathPlanMsg&>()))
);
static_assert(noexcept(std::declval<Subscriber<PathPlanMsg>&>().tryBorrow()));
static_assert(
    !noexcept(std::declval<Subscriber<PathPlanMsg>&>().subscribe(std::declval<PathPlanMsg&>()))
);

static_assert(std::is_final_v<Publisher<SmallImuMsg>>);
static_assert(std::is_final_v<Subscriber<SmallImuMsg>>);
static_assert(std::is_final_v<Publisher<LargeImageMsg>>);
static_assert(std::is_final_v<Subscriber<LargeImageMsg>>);
static_assert(!std::is_polymorphic_v<Publisher<SmallImuMsg>>);
static_assert(!std::is_polymorphic_v<Subscriber<SmallImuMsg>>);
static_assert(!std::is_polymorphic_v<Publisher<LargeImageMsg>>);
static_assert(!std::is_polymorphic_v<Subscriber<LargeImageMsg>>);
static_assert(!Publisher<Boundary64Msg>::kPoolMode);
static_assert(Publisher<Boundary65Msg>::kPoolMode);

static_assert(PublisherLikeCpt<Publisher<SmallImuMsg>>);
static_assert(SubscriberLikeCpt<Subscriber<SmallImuMsg>>);
static_assert(!ZeroCopyPublisherLikeCpt<Publisher<SmallImuMsg>>);
static_assert(!ZeroCopySubscriberLikeCpt<Subscriber<SmallImuMsg>>);
static_assert(!PublisherLikeCpt<int>);
static_assert(!SubscriberLikeCpt<int>);
static_assert(!ZeroCopyPublisherLikeCpt<int>);
static_assert(!ZeroCopySubscriberLikeCpt<int>);

static_assert(PublisherLikeCpt<Publisher<LargeImageMsg>>);
static_assert(SubscriberLikeCpt<Subscriber<LargeImageMsg>>);
static_assert(ZeroCopyPublisherLikeCpt<Publisher<LargeImageMsg>>);
static_assert(ZeroCopySubscriberLikeCpt<Subscriber<LargeImageMsg>>);

class DummyNetPub final: public BasePublisher<DummyNetPub, SmallImuMsg> {
public:
    using Base = BasePublisher<DummyNetPub, SmallImuMsg>;

    explicit DummyNetPub(std::string_view topic): Base(topic) {}

private:
    friend class BasePublisher<DummyNetPub, SmallImuMsg>;

    bool publishImpl(const SmallImuMsg&) noexcept
    {
        ++published_;
        return true;
    }

    std::uint64_t droppedCountImpl() const noexcept
    {
        return 0;
    }

    std::uint64_t published_ { 0 };
};

class DummyNetSub final: public BaseSubscriber<DummyNetSub, SmallImuMsg> {
public:
    using Base = BaseSubscriber<DummyNetSub, SmallImuMsg>;

    explicit DummyNetSub(std::string_view topic): Base(topic) {}

private:
    friend class BaseSubscriber<DummyNetSub, SmallImuMsg>;

    bool subscribeImpl(SmallImuMsg& out) noexcept
    {
        if (delivered_)
        {
            return false;
        }
        out = SmallImuMsg { 1000ULL, 1U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F };
        delivered_ = true;
        return true;
    }

    bool delivered_ { false };
};

class ThrowingDummyPub final: public BasePublisher<ThrowingDummyPub, SmallImuMsg> {
public:
    using Base = BasePublisher<ThrowingDummyPub, SmallImuMsg>;

    explicit ThrowingDummyPub(std::string_view topic): Base(topic) {}

private:
    friend class BasePublisher<ThrowingDummyPub, SmallImuMsg>;

    bool publishImpl(const SmallImuMsg&)
    {
        return true;
    }

    std::uint64_t droppedCountImpl() const
    {
        return 0;
    }
};

static_assert(PublisherLikeCpt<DummyNetPub>);
static_assert(!ZeroCopyPublisherLikeCpt<DummyNetPub>);
static_assert(PublisherLikeCpt<ThrowingDummyPub>);
static_assert(SubscriberLikeCpt<DummyNetSub>);
static_assert(!ZeroCopySubscriberLikeCpt<DummyNetSub>);

static_assert(!std::is_constructible_v<BasePublisher<DummyNetPub, SmallImuMsg>, std::string_view>);
static_assert(!std::is_destructible_v<BasePublisher<DummyNetPub, SmallImuMsg>>);
static_assert(!std::is_copy_constructible_v<DummyNetPub>);
static_assert(!std::is_copy_assignable_v<DummyNetPub>);
static_assert(std::is_nothrow_move_constructible_v<DummyNetPub>);
static_assert(std::is_nothrow_move_assignable_v<DummyNetPub>);

static_assert(!std::is_constructible_v<BaseSubscriber<DummyNetSub, SmallImuMsg>, std::string_view>);
static_assert(!std::is_destructible_v<BaseSubscriber<DummyNetSub, SmallImuMsg>>);
static_assert(!std::is_copy_constructible_v<DummyNetSub>);
static_assert(!std::is_copy_assignable_v<DummyNetSub>);
static_assert(std::is_nothrow_move_constructible_v<DummyNetSub>);
static_assert(std::is_nothrow_move_assignable_v<DummyNetSub>);

static_assert(
    noexcept(std::declval<Publisher<SmallImuMsg>&>().publish(std::declval<const SmallImuMsg&>()))
);
static_assert(noexcept(std::declval<const Publisher<SmallImuMsg>&>().getDroppedCount()));
static_assert(noexcept(std::declval<Publisher<LargeImageMsg>&>().tryLoan()));
static_assert(
    noexcept(std::declval<Subscriber<SmallImuMsg>&>().subscribe(std::declval<SmallImuMsg&>()))
);
static_assert(noexcept(std::declval<Subscriber<SmallImuMsg>&>().subscribe()));
static_assert(noexcept(std::declval<Subscriber<LargeImageMsg>&>().tryBorrow()));
static_assert(
    !noexcept(std::declval<ThrowingDummyPub&>().publish(std::declval<const SmallImuMsg&>()))
);
static_assert(!noexcept(std::declval<const ThrowingDummyPub&>().getDroppedCount()));

std::string uniqueTopic(const char* suffix)
{
    return "test_ipc/" + uniqueTestName("p") + "/" + suffix;
}

TEST(IpcPubSubTest, InlineChannelBasicAndLateJoinO1)
{
    const std::string topic = uniqueTopic("imu");
    Publisher<SmallImuMsg> pub(topic);
    EXPECT_FALSE(Publisher<SmallImuMsg>::isPoolMode());
    EXPECT_EQ(pub.getTopic(), topic);
    EXPECT_EQ(pub.getDepth(), 64U);
    EXPECT_EQ(pub.getDroppedCount(), 0U);

    Subscriber<SmallImuMsg> early_sub(topic);
    EXPECT_EQ(early_sub.getTopic(), topic);
    EXPECT_EQ(early_sub.getDepth(), 64U);
    EXPECT_FALSE(early_sub.subscribe().has_value());

    for (std::uint32_t i = 1; i <= 200; ++i)
    {
        SmallImuMsg m {
            static_cast<std::uint64_t>(i) * 1000ULL, i, 1.0F, 2.0F, 3.0F, 0.0F, 0.0F, 9.81F,
        };
        EXPECT_TRUE(pub.publish(m));
    }

    auto early_msg = early_sub.subscribe();
    ASSERT_TRUE(early_msg.has_value());
    EXPECT_EQ(early_msg->seq, 200U);
    EXPECT_FALSE(early_sub.subscribe().has_value());

    Subscriber<SmallImuMsg> late_sub(topic);
    SmallImuMsg late_msg {};
    ASSERT_TRUE(late_sub.subscribe(late_msg));
    EXPECT_EQ(late_msg.seq, 200U);
    EXPECT_FALSE(late_sub.subscribe(late_msg));

    DummyNetPub net_pub("net/imu");
    EXPECT_EQ(net_pub.getTopic(), "net/imu");
    EXPECT_TRUE(net_pub.publish(late_msg));
    EXPECT_EQ(net_pub.getDroppedCount(), 0U);
    DummyNetPub moved_pub(std::move(net_pub));
    EXPECT_EQ(moved_pub.getTopic(), "net/imu");

    DummyNetSub net_sub("net/imu");
    EXPECT_EQ(net_sub.getTopic(), "net/imu");
    DummyNetSub moved_sub(std::move(net_sub));
    EXPECT_EQ(moved_sub.getTopic(), "net/imu");
    auto net_msg = moved_sub.subscribe();
    ASSERT_TRUE(net_msg.has_value());
    EXPECT_EQ(net_msg->seq, 1U);
    EXPECT_FALSE(moved_sub.subscribe().has_value());
}

TEST(IpcPubSubTest, PoolChannelZeroCopyLoanBorrowCopyAndDrops)
{
    const std::string topic = uniqueTopic("camera/rgb");
    Publisher<LargeImageMsg> pub(topic, 2);
    EXPECT_TRUE(Publisher<LargeImageMsg>::isPoolMode());
    EXPECT_EQ(pub.getDepth(), 2U);

    Subscriber<LargeImageMsg> sub1(topic);
    Subscriber<LargeImageMsg> sub2(topic);
    EXPECT_FALSE(sub1.tryBorrow().has_value());

    auto wh1 = pub.tryLoan();
    ASSERT_TRUE(wh1.has_value());
    auto* img1 = wh1->as<LargeImageMsg>();
    ASSERT_NE(img1, nullptr);
    img1->timestamp_ns = 10'000;
    img1->frame_id = 1;
    std::memset(img1->pixels, 0x3C, sizeof(img1->pixels));
    ASSERT_TRUE(pub.publish(std::move(*wh1)));

    auto rh1 = sub1.tryBorrow();
    auto rh2 = sub2.tryBorrow();
    ASSERT_TRUE(rh1.has_value());
    ASSERT_TRUE(rh2.has_value());
    EXPECT_EQ(rh1->as<LargeImageMsg>()->frame_id, 1U);
    EXPECT_EQ(rh2->as<LargeImageMsg>()->pixels[511], 0x3C);
    EXPECT_FALSE(sub1.tryBorrow().has_value());

    LargeImageMsg frame2 { 20'000, 2, {} };
    std::memset(frame2.pixels, 0x5A, sizeof(frame2.pixels));
    ASSERT_TRUE(pub.publish(frame2));

    EXPECT_FALSE(pub.tryLoan().has_value());
    EXPECT_FALSE(pub.publish(frame2));
    EXPECT_EQ(pub.getDroppedCount(), 2U);

    rh1->reset();
    rh2->reset();
    auto wh3 = pub.tryLoan();
    ASSERT_TRUE(wh3.has_value());
    wh3->as<LargeImageMsg>()->frame_id = 3;
    std::memset(wh3->as<LargeImageMsg>()->pixels, 0x77, sizeof(wh3->as<LargeImageMsg>()->pixels));
    ASSERT_TRUE(pub.publish(std::move(*wh3)));

    Subscriber<LargeImageMsg> late_sub(topic);
    auto late_copy = late_sub.subscribe();
    ASSERT_TRUE(late_copy.has_value());
    EXPECT_EQ(late_copy->frame_id, 3U);
    EXPECT_EQ(late_copy->pixels[0], 0x77);
    EXPECT_FALSE(late_sub.tryBorrow().has_value());
}

TEST(IpcPubSubTest, ProtocolMismatchAndInvalidConfigRejected)
{
    const std::string topic = uniqueTopic("contract");
    Publisher<SmallImuMsg> pub(topic);

    /* SmallImuTwin matches sizeof(SmallImuMsg) but carries a distinct compile-time TypeID */
    EXPECT_THROW((Subscriber<SmallImuTwin>(topic)), std::runtime_error);
    EXPECT_THROW((Subscriber<LargeImageMsg>(topic)), std::runtime_error);

    try
    {
        Publisher<SmallImuMsg> duplicate(topic);
        FAIL() << "expected EWOULDBLOCK on duplicate live publisher";
    } catch (const std::system_error& ex)
    {
        EXPECT_TRUE(ex.code().value() == EWOULDBLOCK || ex.code().value() == EAGAIN);
    }

    EXPECT_THROW((Publisher<SmallImuMsg>(uniqueTopic("bad_depth"), 3)), std::invalid_argument);
    EXPECT_THROW((Publisher<SmallImuMsg>("/leading/slash")), std::invalid_argument);
    EXPECT_THROW((Publisher<SmallImuMsg>("bad//double")), std::invalid_argument);
    EXPECT_THROW((Subscriber<SmallImuMsg>(uniqueTopic("nonexistent"))), std::system_error);
}

TEST(IpcPubSubTest, ForkMultiProcessZeroCopyAndPublisherRestartRecovery)
{
    const std::string topic = uniqueTopic("fork_img");

    int ready_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0)
    {
        try
        {
            (void)::close(ready_pipe[0]);
            Publisher<LargeImageMsg> pub(topic, 8);
            auto wh = pub.tryLoan();
            if (wh)
            {
                wh->as<LargeImageMsg>()->timestamp_ns = 999'000;
                wh->as<LargeImageMsg>()->frame_id = 42;
                std::memset(wh->as<LargeImageMsg>()->pixels, 0x7E, 512);
                (void)pub.publish(std::move(*wh));
            }
            const char ok = 'K';
            if (::write(ready_pipe[1], &ok, 1) != 1)
            {
                ::_exit(1);
            }
            (void)::close(ready_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        } catch (...)
        {
            ::_exit(1);
        }
    }

    (void)::close(ready_pipe[1]);
    char sig = 0;
    ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
    (void)::close(ready_pipe[0]);
    ASSERT_EQ(sig, 'K');

    Subscriber<LargeImageMsg> old_sub(topic);
    auto old_rh = old_sub.tryBorrow();
    ASSERT_TRUE(old_rh.has_value());
    EXPECT_EQ(old_rh->as<LargeImageMsg>()->frame_id, 42U);
    EXPECT_EQ(old_rh->as<LargeImageMsg>()->pixels[0], 0x7E);

    ASSERT_EQ(::kill(child, SIGKILL), 0);
    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFSIGNALED(status));

    Publisher<LargeImageMsg> recovered_pub(topic, 8);
    auto wh2 = recovered_pub.tryLoan();
    ASSERT_TRUE(wh2.has_value());
    wh2->as<LargeImageMsg>()->frame_id = 777;
    std::memset(wh2->as<LargeImageMsg>()->pixels, 0x11, 512);
    ASSERT_TRUE(recovered_pub.publish(std::move(*wh2)));

    EXPECT_EQ(old_rh->as<LargeImageMsg>()->frame_id, 42U);
    EXPECT_EQ(old_rh->as<LargeImageMsg>()->pixels[511], 0x7E);

    Subscriber<LargeImageMsg> new_sub(topic);
    auto new_rh = new_sub.tryBorrow();
    ASSERT_TRUE(new_rh.has_value());
    EXPECT_EQ(new_rh->as<LargeImageMsg>()->frame_id, 777U);
}

TEST(IpcPubSubTest, ConcurrentInlineMultiSubscriberStress)
{
    const std::string topic = uniqueTopic("inline_stress");
    Publisher<SmallImuMsg> pub(topic, 64);

    std::atomic<bool> done { false };
    std::atomic<int> ready_subscribers { 0 };
    std::atomic<std::uint64_t> reads { 0 };
    constexpr int kSubscribers = 3;
    std::vector<std::thread> subscribers;
    for (int r = 0; r < kSubscribers; ++r)
    {
        subscribers.emplace_back([&]() {
            Subscriber<SmallImuMsg> sub(topic);
            ready_subscribers.fetch_add(1, std::memory_order_release);
            std::uint32_t last_seq = 0;
            SmallImuMsg m {};
            auto consume_one = [&]() {
                if (sub.subscribe(m))
                {
                    EXPECT_EQ(m.timestamp_ns, static_cast<std::uint64_t>(m.seq) * 1250ULL);
                    EXPECT_GE(m.seq, last_seq);
                    last_seq = m.seq;
                    reads.fetch_add(1, std::memory_order_relaxed);
                }
            };
            while (!done.load(std::memory_order_acquire))
            {
                consume_one();
            }
            consume_one();
        });
    }

    while (ready_subscribers.load(std::memory_order_acquire) < kSubscribers)
    {
        std::this_thread::yield();
    }

    for (std::uint32_t seq = 1; seq <= 20000; ++seq)
    {
        SmallImuMsg m {
            static_cast<std::uint64_t>(seq) * 1250ULL, seq, 0.1F, 0.2F, 0.3F, 0.0F, 0.0F, 9.81F,
        };
        ASSERT_TRUE(pub.publish(m));
    }

    done.store(true, std::memory_order_release);
    for (auto& t: subscribers)
    {
        t.join();
    }
    EXPECT_GT(reads.load(std::memory_order_relaxed), 0U);
}

TEST(IpcPubSubTest, RawVariablePoolZeroCopyAndValidation)
{
    const std::string topic = uniqueTopic("lidar/cloud");
    EXPECT_THROW((Publisher<CloudHeader>(topic, sizeof(CloudHeader) - 1U)), std::invalid_argument);
    EXPECT_THROW((Publisher<CloudHeader>(topic, 1024U, 3U)), std::invalid_argument);

    constexpr std::size_t kSlotCapacity = 4096U;
    Publisher<CloudHeader> pub(topic, kSlotCapacity, 4U);
    EXPECT_EQ(pub.getChannelMode(), ChannelMode::RawPool);
    EXPECT_EQ(pub.getCapacity(), kSlotCapacity);
    EXPECT_EQ(pub.getDepth(), 4U);

    /* mismatched fixed SmallImuMsg subscriber is rejected on RawVariable topic */
    const std::string var_imu_topic = uniqueTopic("var_imu");
    Publisher<RawVariable<SmallImuMsg>> var_imu_pub(var_imu_topic, 512U, 4U);
    EXPECT_THROW((Subscriber<SmallImuMsg>(var_imu_topic)), std::runtime_error);
    Subscriber<RawVariable<SmallImuMsg>> var_imu_sub(var_imu_topic);
    EXPECT_EQ(var_imu_sub.getCapacity(), 512U);

    Subscriber<CloudHeader> sub(topic);
    EXPECT_EQ(sub.getChannelMode(), ChannelMode::RawPool);
    EXPECT_EQ(sub.getCapacity(), kSlotCapacity);
    EXPECT_EQ(sub.getDepth(), 4U);

    /* invalid commit sizes (< sizeof(CloudHeader) or > capacity) drop and reclaim slot */
    auto bad_small = pub.tryLoan();
    ASSERT_TRUE(bad_small.has_value());
    EXPECT_FALSE(pub.publish(std::move(*bad_small), sizeof(CloudHeader) - 1U));
    EXPECT_EQ(pub.getDroppedCount(), 1U);

    auto bad_large = pub.tryLoan();
    ASSERT_TRUE(bad_large.has_value());
    EXPECT_FALSE(pub.publish(std::move(*bad_large), kSlotCapacity + 1U));
    EXPECT_EQ(pub.getDroppedCount(), 2U);

    /* publish two variable-length point clouds with distinct point counts */
    for (std::uint32_t n: { 5U, 120U })
    {
        auto wh = pub.tryLoan();
        ASSERT_TRUE(wh.has_value());
        EXPECT_EQ(wh->getCapacity(), kSlotCapacity);
        auto* hdr = wh->as<CloudHeader>();
        ASSERT_NE(hdr, nullptr);
        hdr->timestamp_ns = static_cast<std::uint64_t>(n) * 1000ULL;
        hdr->point_count = n;
        hdr->flags = 0x5AU;

        std::vector<PointXYZI> pts(n);
        for (std::uint32_t i = 0; i < n; ++i)
        {
            pts[i] = PointXYZI {
                static_cast<float>(i),
                static_cast<float>(i) * 2.0F,
                -1.0F,
                0.5F,
            };
        }
        const std::size_t total_size = sizeof(CloudHeader) + pts.size() * sizeof(PointXYZI);
        std::memcpy(
            wh->getData() + sizeof(CloudHeader),
            pts.data(),
            pts.size() * sizeof(PointXYZI)
        );
        ASSERT_TRUE(pub.publish(std::move(*wh), total_size));

        auto rh = sub.tryBorrow();
        ASSERT_TRUE(rh.has_value());
        EXPECT_EQ(rh->getOffset(), 0U);
        EXPECT_EQ(rh->getSize(), total_size);
        const auto* rx_hdr = rh->as<CloudHeader>();
        ASSERT_NE(rx_hdr, nullptr);
        EXPECT_EQ(rx_hdr->point_count, n);
        EXPECT_EQ(rx_hdr->flags, 0x5AU);

        const auto* rx_pts =
            reinterpret_cast<const PointXYZI*>(rh->getData() + sizeof(CloudHeader));
        EXPECT_FLOAT_EQ(rx_pts[n - 1U].x, static_cast<float>(n - 1U));
        EXPECT_FLOAT_EQ(rx_pts[n - 1U].y, static_cast<float>(n - 1U) * 2.0F);
    }

    /* external is_raw_variable_v specialization also routes to variable RawPool */
    const std::string ext_topic = uniqueTopic("ext_var");
    Publisher<ThirdPartyVarHeader> ext_pub(ext_topic, 256U, 2U);
    Subscriber<ThirdPartyVarHeader> ext_sub(ext_topic);
    auto wh = ext_pub.tryLoan();
    ASSERT_TRUE(wh.has_value());
    wh->as<ThirdPartyVarHeader>()->seq = 42U;
    wh->as<ThirdPartyVarHeader>()->byte_len = 8U;
    ASSERT_TRUE(ext_pub.publish(std::move(*wh), sizeof(ThirdPartyVarHeader) + 8U));
    auto rh = ext_sub.tryBorrow();
    ASSERT_TRUE(rh.has_value());
    EXPECT_EQ(rh->as<ThirdPartyVarHeader>()->seq, 42U);
    EXPECT_EQ(rh->getSize(), sizeof(ThirdPartyVarHeader) + 8U);
}

TEST(IpcPubSubTest, SerializedPoolFlatBuffersRoundTripViewOverflowAndSync)
{
    const std::string topic = uniqueTopic("plan/path");

    /* FlatBuffers slot capacity must be >= 8 and a multiple of 8 */
    EXPECT_THROW((Publisher<PathPlanMsg>(topic, 0U)), std::invalid_argument);
    EXPECT_THROW((Publisher<PathPlanMsg>(topic, 4U)), std::invalid_argument);
    EXPECT_THROW((Publisher<PathPlanMsg>(topic, 100U)), std::invalid_argument);

    constexpr std::size_t kSlotCap = 1024U;
    Publisher<PathPlanMsg> pub(topic, kSlotCap, 4U);
    EXPECT_EQ(pub.getChannelMode(), ChannelMode::SerializedPool);
    EXPECT_TRUE(Publisher<PathPlanMsg>::isPoolMode());
    EXPECT_EQ(pub.getCapacity(), kSlotCap);
    EXPECT_EQ(pub.getDepth(), 4U);
    EXPECT_EQ(pub.getSerializeErrorCount(), 0U);

    /* mismatched schema or channel mode fails immediately on Subscriber attach */
    EXPECT_THROW((Subscriber<PathPlanAlt>(topic)), std::runtime_error);
    EXPECT_THROW((Subscriber<LargeImageMsg>(topic)), std::runtime_error);

    Subscriber<PathPlanMsg> sub_copy(topic);
    Subscriber<PathPlanMsg> sub_view(topic);
    EXPECT_EQ(sub_copy.getChannelMode(), ChannelMode::SerializedPool);
    EXPECT_EQ(sub_copy.getCapacity(), kSlotCap);
    EXPECT_EQ(sub_copy.getDeserializeErrorCount(), 0U);
    EXPECT_FALSE(sub_copy.subscribe().has_value());
    EXPECT_FALSE(sub_view.tryBorrow().has_value());

    PathPlanMsg tx1 {
        10'000'000LL,
        "map",
        {
            Waypoint { 1.0F, 2.0F, 0.5F, 3.0F },
            Waypoint { 4.0F, 5.0F, 1.0F, 2.5F },
            Waypoint { 7.5F, -2.0F, 0.0F, 1.0F },
        },
    };
    ASSERT_TRUE(pub.publish(tx1));

    /* 1. subscribe() reconstructs full C++ non-POD message */
    auto rx1 = sub_copy.subscribe();
    ASSERT_TRUE(rx1.has_value());
    EXPECT_EQ(rx1->timestamp_ns, 10'000'000LL);
    EXPECT_EQ(rx1->frame_id, "map");
    ASSERT_EQ(rx1->waypoints.size(), 3U);
    EXPECT_FLOAT_EQ(rx1->waypoints[2].x, 7.5F);
    EXPECT_FLOAT_EQ(rx1->waypoints[2].speed, 1.0F);
    EXPECT_FALSE(sub_copy.subscribe().has_value());

    /* 2. tryBorrow() exposes exact tail-aligned wire slice + zero-copy Serializer::tryView */
    auto rh1 = sub_view.tryBorrow();
    ASSERT_TRUE(rh1.has_value());
    EXPECT_GT(rh1->getSize(), 0U);
    EXPECT_EQ(rh1->getOffset(), kSlotCap - rh1->getSize());
    EXPECT_TRUE(
        verifyFlatBuffer<PathPlanTable>(
            std::span<const std::byte>(rh1->getData(), rh1->getSize()),
            "AWPP"
        )
    );
    const PathPlanTable* view1 = Serializer<PathPlanMsg>::tryView(*rh1);
    ASSERT_NE(view1, nullptr);
    EXPECT_EQ(view1->timestamp_ns(), 10'000'000LL);
    ASSERT_NE(view1->frame_id(), nullptr);
    EXPECT_EQ(view1->frame_id()->string_view(), "map");
    ASSERT_NE(view1->waypoints(), nullptr);
    ASSERT_EQ(view1->waypoints()->size(), 3U);
    EXPECT_FLOAT_EQ(view1->waypoints()->Get(1)->y(), 5.0F);
    rh1->reset();

    /* 3. oversized frame overflows FixedSlotAllocator cleanly without leaking slots */
    PathPlanMsg huge { 20'000'000LL, "odom", std::vector<Waypoint>(200U, Waypoint {}) };
    for (int i = 0; i < 16; ++i)
    {
        EXPECT_FALSE(pub.publish(huge));
    }
    EXPECT_EQ(pub.getSerializeErrorCount(), 16U);
    EXPECT_EQ(pub.getDroppedCount(), 16U);

    /* pool remains leak-free and publishes normally after repeated overflows */
    PathPlanMsg tx2 { 25'000'000LL, "odom", { Waypoint { 9.0F, 8.0F, 7.0F, 6.0F } } };
    ASSERT_TRUE(pub.publish(tx2));
    PathPlanMsg rx2 {};
    ASSERT_TRUE(sub_copy.subscribe(rx2));
    EXPECT_EQ(rx2.timestamp_ns, 25'000'000LL);
    EXPECT_EQ(rx2.frame_id, "odom");
    ASSERT_EQ(rx2.waypoints.size(), 1U);
    EXPECT_FLOAT_EQ(rx2.waypoints[0].z, 7.0F);

    /* 4. null-offset pack, throwing pack, pool exhaustion, and failing unpack */
    const std::string err_topic = uniqueTopic("plan/err");
    Publisher<FailUnpackMsg> err_pub(err_topic, 256U, 2U);
    Subscriber<FailUnpackMsg> err_sub(err_topic);
    EXPECT_FALSE(err_pub.publish(FailUnpackMsg { 999U, "null_root" }));
    EXPECT_EQ(err_pub.getSerializeErrorCount(), 1U);
    EXPECT_THROW((void)err_pub.publish(FailUnpackMsg { 888U, "throws" }), std::runtime_error);
    EXPECT_EQ(err_pub.getSerializeErrorCount(), 1U);

    /* pool exhaustion increments getDroppedCount() without inflating getSerializeErrorCount() */
    ASSERT_TRUE(err_pub.publish(FailUnpackMsg { 1U, "pin0" }));
    auto pinned0 = err_sub.tryBorrow();
    ASSERT_TRUE(pinned0.has_value());
    ASSERT_TRUE(err_pub.publish(FailUnpackMsg { 2U, "pin1" }));
    EXPECT_FALSE(err_pub.publish(FailUnpackMsg { 3U, "full" }));
    EXPECT_EQ(err_pub.getSerializeErrorCount(), 1U);
    EXPECT_EQ(err_pub.getDroppedCount(), 2U);
    pinned0->reset();

    ASSERT_TRUE(err_pub.publish(FailUnpackMsg { 777U, "bad_unpack" }));
    FailUnpackMsg out_err {};
    EXPECT_FALSE(err_sub.subscribe(out_err));
    EXPECT_EQ(err_sub.getDeserializeErrorCount(), 1U);

    ASSERT_TRUE(err_pub.publish(FailUnpackMsg { 5U, "ok" }));
    ASSERT_TRUE(err_sub.subscribe(out_err));
    EXPECT_EQ(out_err.seq, 5U);
    EXPECT_EQ(out_err.label, "ok");

    /* 5. force_align: 16 schema enforces 16-byte slot alignment at construction and view time */
    const std::string align_topic = uniqueTopic("plan/align16");
    EXPECT_THROW((Publisher<Aligned16Msg>(align_topic, 24U)), std::invalid_argument);
    Publisher<Aligned16Msg> align_pub(align_topic, 128U, 4U);
    Subscriber<Aligned16Msg> align_sub(align_topic);
    ASSERT_TRUE(align_pub.publish(Aligned16Msg { 0x1111ULL, 0x2222ULL, "aligned" }));
    auto align_rh = align_sub.tryBorrow();
    ASSERT_TRUE(align_rh.has_value());
    EXPECT_EQ(reinterpret_cast<std::uintptr_t>(align_rh->getData()) % 16U, 0U);
    const Aligned16Table* align_view = Serializer<Aligned16Msg>::tryView(*align_rh);
    ASSERT_NE(align_view, nullptr);
    ASSERT_NE(align_view->vec(), nullptr);
    EXPECT_EQ(align_view->vec()->lo(), 0x1111ULL);
    EXPECT_EQ(align_view->vec()->hi(), 0x2222ULL);

    /* 6. non-POD Subscriber integrates directly with SEAMSynchronizer and LatestTimeSynchronizer */
    const std::string imu_sync_topic = uniqueTopic("sync/imu");
    const std::string plan_sync_topic = uniqueTopic("sync/plan");
    Publisher<SmallImuMsg> imu_pub(imu_sync_topic);
    Publisher<PathPlanMsg> plan_pub(plan_sync_topic, 512U, 4U);
    Subscriber<SmallImuMsg> imu_sub(imu_sync_topic);
    Subscriber<PathPlanMsg> plan_sub(plan_sync_topic);

    SEAMSynchronizer<8, SmallImuMsg, PathPlanMsg> seam_sync(Duration::fromMilliseconds(5));
    ASSERT_TRUE(imu_pub.publish(SmallImuMsg { 50'000'000ULL, 11U, 0, 0, 0, 0, 0, 9.81F }));
    ASSERT_TRUE(
        plan_pub.publish(PathPlanMsg { 52'000'000LL, "base", { Waypoint { 2, 3, 4, 5 } } })
    );

    std::uint32_t synced_seq = 0U;
    std::string synced_frame;
    EXPECT_EQ(
        seam_sync.pollAndSync(
            [&](const SmallImuMsg& imu, const PathPlanMsg& plan) {
                synced_seq = imu.seq;
                synced_frame = plan.frame_id;
            },
            imu_sub,
            plan_sub
        ),
        1U
    );
    EXPECT_EQ(synced_seq, 11U);
    EXPECT_EQ(synced_frame, "base");

    LatestTimeSynchronizer<SmallImuMsg, PathPlanMsg> lt_sync;
    ASSERT_TRUE(imu_pub.publish(SmallImuMsg { 60'000'000ULL, 12U, 0, 0, 0, 0, 0, 9.81F }));
    ASSERT_TRUE(plan_pub.publish(PathPlanMsg { 60'000'000LL, "lt_a", {} }));
    const std::size_t lt_init =
        lt_sync.pollAndSync([](const SmallImuMsg&, const PathPlanMsg&) {}, imu_sub, plan_sub);
    EXPECT_EQ(lt_init, 0U);
    ASSERT_TRUE(imu_pub.publish(SmallImuMsg { 70'000'000ULL, 13U, 0, 0, 0, 0, 0, 9.81F }));
    std::string lt_frame;
    EXPECT_EQ(
        lt_sync.pollAndSync(
            [&](const SmallImuMsg& imu, const PathPlanMsg& plan) {
                synced_seq = imu.seq;
                lt_frame = plan.frame_id;
            },
            imu_sub,
            plan_sub
        ),
        1U
    );
    EXPECT_EQ(synced_seq, 13U);
    EXPECT_EQ(lt_frame, "lt_a");
}

TEST(IpcPubSubTest, ForkMultiProcessSerializedPoolAndRecovery)
{
    const std::string topic = uniqueTopic("fork_plan");
    constexpr std::size_t kSlotCap = 1024U;

    int ready_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0)
    {
        try
        {
            (void)::close(ready_pipe[0]);
            Publisher<PathPlanMsg> pub(topic, kSlotCap, 4U);
            PathPlanMsg msg {
                123'456'000LL,
                "child_frame",
                { Waypoint { 1.5F, 2.5F, 3.5F, 4.5F } },
            };
            (void)pub.publish(msg);
            const char ok = 'S';
            if (::write(ready_pipe[1], &ok, 1) != 1)
            {
                ::_exit(1);
            }
            (void)::close(ready_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        } catch (...)
        {
            ::_exit(1);
        }
    }

    (void)::close(ready_pipe[1]);
    char sig = 0;
    ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
    (void)::close(ready_pipe[0]);
    ASSERT_EQ(sig, 'S');

    Subscriber<PathPlanMsg> old_sub(topic);
    auto old_rh = old_sub.tryBorrow();
    ASSERT_TRUE(old_rh.has_value());
    const PathPlanTable* old_view = Serializer<PathPlanMsg>::tryView(*old_rh);
    ASSERT_NE(old_view, nullptr);
    ASSERT_NE(old_view->frame_id(), nullptr);
    EXPECT_EQ(old_view->frame_id()->string_view(), "child_frame");

    ASSERT_EQ(::kill(child, SIGKILL), 0);
    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFSIGNALED(status));

    Publisher<PathPlanMsg> recovered_pub(topic, kSlotCap, 4U);
    ASSERT_TRUE(recovered_pub.publish(PathPlanMsg { 999'000LL, "recovered", {} }));

    /* surviving ReadHandle mapped to previous backing segment remains valid */
    ASSERT_NE(old_view->frame_id(), nullptr);
    EXPECT_EQ(old_view->frame_id()->string_view(), "child_frame");

    Subscriber<PathPlanMsg> new_sub(topic);
    auto rx = new_sub.subscribe();
    ASSERT_TRUE(rx.has_value());
    EXPECT_EQ(rx->frame_id, "recovered");
}

TEST(IpcPubSubTest, ConcurrentSerializedPoolMultiSubscriberStress)
{
    const std::string topic = uniqueTopic("ser_stress");
    Publisher<PathPlanMsg> pub(topic, 1024U, 8U);

    std::atomic<bool> done { false };
    std::atomic<int> ready_subscribers { 0 };
    std::atomic<std::uint64_t> reads { 0 };
    constexpr int kSubscribers = 3;
    std::vector<std::thread> subscribers;
    for (int r = 0; r < kSubscribers; ++r)
    {
        subscribers.emplace_back([&]() {
            Subscriber<PathPlanMsg> sub(topic);
            ready_subscribers.fetch_add(1, std::memory_order_release);
            std::int64_t last_ts = 0;
            auto consume_one = [&]() {
                auto rh = sub.tryBorrow();
                if (!rh)
                {
                    return;
                }
                const PathPlanTable* view = Serializer<PathPlanMsg>::tryView(*rh);
                ASSERT_NE(view, nullptr);
                EXPECT_GE(view->timestamp_ns(), last_ts);
                last_ts = view->timestamp_ns();
                reads.fetch_add(1, std::memory_order_relaxed);
            };
            while (!done.load(std::memory_order_acquire))
            {
                consume_one();
            }
            consume_one();
        });
    }

    while (ready_subscribers.load(std::memory_order_acquire) < kSubscribers)
    {
        std::this_thread::yield();
    }

    for (std::int64_t seq = 1; seq <= 4000; ++seq)
    {
        PathPlanMsg msg {
            seq,
            "stress",
            { Waypoint { static_cast<float>(seq), 1.0F, 2.0F, 3.0F } },
        };
        (void)pub.publish(msg);
    }

    done.store(true, std::memory_order_release);
    for (auto& t: subscribers)
    {
        t.join();
    }
    EXPECT_GT(reads.load(std::memory_order_relaxed), 0U);
    EXPECT_EQ(pub.getSerializeErrorCount(), 0U);
}

TEST(IpcPubSubTest, ReceivePolicySequentialInlineOverrunAndMultiSubscriber)
{
    const std::string topic = uniqueTopic("seq_inline");
    Publisher<SmallImuMsg> pub(topic, 8U);
    EXPECT_EQ(pub.getHistoryCapacity(), 8U);

    EXPECT_THROW(
        (Subscriber<SmallImuMsg>(topic, static_cast<ReceivePolicy>(99))),
        std::invalid_argument
    );

    Subscriber<SmallImuMsg> sub_latest(topic);
    Subscriber<SmallImuMsg> sub_seq_fast(topic, ReceivePolicy::Sequential);
    Subscriber<SmallImuMsg> sub_seq_slow(topic, ReceivePolicy::Sequential);
    EXPECT_EQ(sub_latest.getReceivePolicy(), ReceivePolicy::Latest);
    EXPECT_EQ(sub_seq_fast.getReceivePolicy(), ReceivePolicy::Sequential);
    EXPECT_EQ(sub_seq_fast.getHistoryCapacity(), 8U);

    /* within ring capacity (6 <= 8): sequential gets every frame, latest jumps and counts skips */
    for (std::uint32_t i = 1; i <= 6U; ++i)
    {
        ASSERT_TRUE(pub.publish(SmallImuMsg { i * 1000ULL, i, 0, 0, 0, 0, 0, 9.81F }));
    }

    SmallImuMsg out {};
    ReceiveInfo info {};
    ASSERT_TRUE(sub_latest.subscribe(out, info));
    EXPECT_EQ(out.seq, 6U);
    EXPECT_EQ(info.sequence, 5U);
    EXPECT_EQ(info.missed, 5U);
    EXPECT_EQ(sub_latest.getMissedCount(), 5U);
    EXPECT_FALSE(sub_latest.subscribe(out, info));

    for (std::uint32_t expected = 1; expected <= 6U; ++expected)
    {
        ASSERT_TRUE(sub_seq_fast.subscribe(out, info));
        EXPECT_EQ(out.seq, expected);
        EXPECT_EQ(info.sequence, static_cast<std::uint64_t>(expected - 1U));
        EXPECT_EQ(info.missed, 0U);
    }
    EXPECT_EQ(sub_seq_fast.getMissedCount(), 0U);
    EXPECT_FALSE(sub_seq_fast.subscribe(out, info));

    /* overrun slow sequential subscriber (12 total published in depth=8 ring: 4 overwritten) */
    for (std::uint32_t i = 7; i <= 12U; ++i)
    {
        ASSERT_TRUE(pub.publish(SmallImuMsg { i * 1000ULL, i, 0, 0, 0, 0, 0, 9.81F }));
    }
    EXPECT_EQ(pub.getDroppedCount(), 0U);

    ASSERT_TRUE(sub_seq_slow.subscribe(out, info));
    EXPECT_EQ(out.seq, 5U);
    EXPECT_EQ(info.sequence, 4U);
    EXPECT_EQ(info.missed, 4U);
    EXPECT_EQ(sub_seq_slow.getMissedCount(), 4U);
    for (std::uint32_t expected = 6; expected <= 12U; ++expected)
    {
        ASSERT_TRUE(sub_seq_slow.subscribe(out, info));
        EXPECT_EQ(out.seq, expected);
        EXPECT_EQ(info.missed, 0U);
    }
    EXPECT_EQ(sub_seq_slow.getMissedCount(), 4U);
    EXPECT_FALSE(sub_seq_slow.subscribe(out, info));

    /* fast sequential subscriber stayed within depth=8 (6 new frames <= 8) with 0 misses */
    for (std::uint32_t expected = 7; expected <= 12U; ++expected)
    {
        ASSERT_TRUE(sub_seq_fast.subscribe(out, info));
        EXPECT_EQ(out.seq, expected);
        EXPECT_EQ(info.missed, 0U);
    }
    EXPECT_EQ(sub_seq_fast.getMissedCount(), 0U);

    /* late joiner aligns to latest published frame without counting pre-attach history as missed */
    Subscriber<SmallImuMsg> late_seq(topic, ReceivePolicy::Sequential);
    ASSERT_TRUE(late_seq.subscribe(out, info));
    EXPECT_EQ(out.seq, 12U);
    EXPECT_EQ(info.missed, 0U);
    EXPECT_EQ(late_seq.getMissedCount(), 0U);

    /* concurrent inline publisher + latest/sequential subscribers satisfy delivered+missed law */
    const std::string conc_topic = uniqueTopic("seq_inline_conc");
    Publisher<SmallImuMsg> conc_pub(conc_topic, 16U);
    std::atomic<bool> done { false };
    std::atomic<int> ready { 0 };
    std::atomic<std::uint64_t> seq_delivered { 0 };

    std::thread subscriber_thread([&]() {
        Subscriber<SmallImuMsg> sub(conc_topic, ReceivePolicy::Sequential);
        ready.fetch_add(1, std::memory_order_release);
        std::uint64_t count = 0;
        std::uint32_t last_id = 0;
        auto consume_one = [&]() -> bool {
            SmallImuMsg msg {};
            ReceiveInfo rx {};
            if (!sub.subscribe(msg, rx))
            {
                return false;
            }
            EXPECT_GT(msg.seq, last_id);
            EXPECT_EQ(msg.seq, static_cast<std::uint32_t>(rx.sequence + 1ULL));
            last_id = msg.seq;
            ++count;
            EXPECT_EQ(count + sub.getMissedCount(), rx.sequence + 1ULL);
            return true;
        };
        while (!done.load(std::memory_order_acquire))
        {
            (void)consume_one();
        }
        while (consume_one())
        {}
        EXPECT_EQ(last_id, 8000U);
        EXPECT_EQ(count + sub.getMissedCount(), 8000ULL);
        seq_delivered.store(count, std::memory_order_relaxed);
    });

    while (ready.load(std::memory_order_acquire) < 1)
    {
        std::this_thread::yield();
    }
    for (std::uint32_t i = 1; i <= 8000U; ++i)
    {
        ASSERT_TRUE(conc_pub.publish(SmallImuMsg { i * 1000ULL, i, 0, 0, 0, 0, 0, 9.81F }));
    }
    done.store(true, std::memory_order_release);
    subscriber_thread.join();
    EXPECT_GT(seq_delivered.load(std::memory_order_relaxed), 0U);
}

TEST(IpcPubSubTest, ReceivePolicySequentialPoolVariableAndSerializedRetention)
{
    /* 1. fixed RawPool (depth=8 -> getHistoryCapacity=7) with Latest + Sequential subscribers */
    const std::string raw_topic = uniqueTopic("seq_raw_pool");
    Publisher<LargeImageMsg> raw_pub(raw_topic, 8U);
    EXPECT_EQ(raw_pub.getHistoryCapacity(), 7U);

    Subscriber<LargeImageMsg> raw_latest(raw_topic);
    Subscriber<LargeImageMsg> raw_seq(raw_topic, ReceivePolicy::Sequential);
    EXPECT_EQ(raw_seq.getHistoryCapacity(), 7U);

    for (std::uint64_t i = 1; i <= 7U; ++i)
    {
        LargeImageMsg frame { i * 1000ULL, i, {} };
        frame.pixels[0] = static_cast<std::uint8_t>(i);
        ASSERT_TRUE(raw_pub.publish(frame));
    }

    ReceiveInfo info {};
    for (std::uint64_t expected = 1; expected <= 7U; ++expected)
    {
        auto rh = raw_seq.tryBorrow(info);
        ASSERT_TRUE(rh.has_value());
        EXPECT_EQ(rh->as<LargeImageMsg>()->frame_id, expected);
        EXPECT_EQ(rh->as<LargeImageMsg>()->pixels[0], static_cast<std::uint8_t>(expected));
        EXPECT_EQ(info.sequence, expected - 1U);
        EXPECT_EQ(info.missed, 0U);
    }
    EXPECT_EQ(raw_seq.getMissedCount(), 0U);

    auto latest_rh = raw_latest.tryBorrow(info);
    ASSERT_TRUE(latest_rh.has_value());
    EXPECT_EQ(latest_rh->as<LargeImageMsg>()->frame_id, 7U);
    EXPECT_EQ(info.missed, 6U);
    EXPECT_EQ(raw_latest.getMissedCount(), 6U);
    latest_rh->reset();

    /* 2. variable RawPool (depth=4 -> getHistoryCapacity=3) sequential borrow + overrun */
    const std::string var_topic = uniqueTopic("seq_var_pool");
    Publisher<CloudHeader> var_pub(var_topic, 512U, 4U);
    EXPECT_EQ(var_pub.getHistoryCapacity(), 3U);
    Subscriber<CloudHeader> var_seq(var_topic, ReceivePolicy::Sequential);
    EXPECT_EQ(var_seq.getHistoryCapacity(), 3U);

    for (std::uint32_t i = 1; i <= 5U; ++i)
    {
        auto wh = var_pub.tryLoan();
        ASSERT_TRUE(wh.has_value());
        wh->as<CloudHeader>()->timestamp_ns = i * 1000ULL;
        wh->as<CloudHeader>()->point_count = i;
        wh->as<CloudHeader>()->flags = 0xAAU;
        ASSERT_TRUE(var_pub.publish(std::move(*wh), sizeof(CloudHeader)));
    }
    auto var_rh = var_seq.tryBorrow(info);
    ASSERT_TRUE(var_rh.has_value());
    EXPECT_EQ(var_rh->as<CloudHeader>()->point_count, 3U);
    EXPECT_EQ(info.missed, 2U);
    EXPECT_EQ(var_seq.getMissedCount(), 2U);
    for (std::uint32_t expected = 4; expected <= 5U; ++expected)
    {
        var_rh = var_seq.tryBorrow(info);
        ASSERT_TRUE(var_rh.has_value());
        EXPECT_EQ(var_rh->as<CloudHeader>()->point_count, expected);
        EXPECT_EQ(info.missed, 0U);
    }

    /* 3. SerializedPool (depth=8 and depth=2) sequential subscribe + view + honest retention */
    const std::string ser_topic = uniqueTopic("seq_ser_pool");
    Publisher<PathPlanMsg> ser_pub(ser_topic, 512U, 8U);
    EXPECT_EQ(ser_pub.getHistoryCapacity(), 7U);
    Subscriber<PathPlanMsg> ser_seq(ser_topic, ReceivePolicy::Sequential);
    Subscriber<PathPlanMsg> ser_latest(ser_topic);

    for (std::int64_t i = 1; i <= 10; ++i)
    {
        ASSERT_TRUE(ser_pub.publish(PathPlanMsg { i * 1000LL, "f" + std::to_string(i), {} }));
    }

    PathPlanMsg decoded {};
    ASSERT_TRUE(ser_seq.subscribe(decoded, info));
    EXPECT_EQ(decoded.timestamp_ns, 4000LL);
    EXPECT_EQ(decoded.frame_id, "f4");
    EXPECT_EQ(info.missed, 3U);
    EXPECT_EQ(ser_seq.getMissedCount(), 3U);
    for (std::int64_t expected = 5; expected <= 10; ++expected)
    {
        ASSERT_TRUE(ser_seq.subscribe(decoded, info));
        EXPECT_EQ(decoded.timestamp_ns, expected * 1000LL);
        EXPECT_EQ(info.missed, 0U);
    }
    EXPECT_FALSE(ser_seq.subscribe(decoded, info));

    ASSERT_TRUE(ser_latest.subscribe(decoded, info));
    EXPECT_EQ(decoded.timestamp_ns, 10000LL);
    EXPECT_EQ(info.missed, 9U);

    /* minimum pool depth=2 honestly reports getHistoryCapacity=1 */
    const std::string min_topic = uniqueTopic("seq_min_pool");
    Publisher<PathPlanMsg> min_pub(min_topic, 512U, 2U);
    Subscriber<PathPlanMsg> min_seq(min_topic, ReceivePolicy::Sequential);
    EXPECT_EQ(min_pub.getHistoryCapacity(), 1U);
    EXPECT_EQ(min_seq.getHistoryCapacity(), 1U);
    ASSERT_TRUE(min_pub.publish(PathPlanMsg { 100LL, "m1", {} }));
    ASSERT_TRUE(min_pub.publish(PathPlanMsg { 200LL, "m2", {} }));
    ASSERT_TRUE(min_seq.subscribe(decoded, info));
    EXPECT_EQ(decoded.frame_id, "m2");
    EXPECT_EQ(info.missed, 1U);
    EXPECT_EQ(min_seq.getMissedCount(), 1U);
}

using ProcessID = pid_t;

class StoppedChild {
public:
    StoppedChild() = default;
    StoppedChild(const StoppedChild&) = delete;
    StoppedChild& operator=(const StoppedChild&) = delete;

    template<typename Fn>
    void start(Fn work)
    {
        pid_ = ::fork();
        ASSERT_GE(pid_, 0);
        if (pid_ == 0)
        {
            work();
            ::_exit(0);
        }
        int status = 0;
        ASSERT_EQ(::waitpid(pid_, &status, WUNTRACED), pid_);
        if (!WIFSTOPPED(status))
        {
            pid_ = -1;
            FAIL() << "Child exited before reaching SIGSTOP, status=" << status;
        }
        ASSERT_EQ(WSTOPSIG(status), SIGSTOP);
    }

    void borrow(const std::string& topic, std::uint64_t frame_id)
    {
        start([&] {
            Subscriber<LargeImageMsg> sub(topic);
            auto handle = sub.tryBorrow();
            if (!handle || handle->as<LargeImageMsg>()->frame_id != frame_id)
            {
                ::_exit(2);
            }
            const auto snapshot = *handle->as<LargeImageMsg>();
            ::raise(SIGSTOP);
            if (std::memcmp(&snapshot, handle->getData(), sizeof(snapshot)) != 0)
            {
                ::_exit(3);
            }
        });
    }

    void finish(bool clean = false, bool reap = true)
    {
        ASSERT_GT(pid_, 0);
        ASSERT_EQ(::kill(pid_, clean ? SIGCONT : SIGKILL), 0);
        siginfo_t info {};
        ASSERT_EQ(::waitid(P_PID, pid_, &info, WEXITED | (reap ? 0 : WNOWAIT)), 0);
        if (reap)
        {
            pid_ = -1;
        }
        EXPECT_EQ(info.si_code, clean ? CLD_EXITED : CLD_KILLED);
        EXPECT_EQ(info.si_status, clean ? 0 : SIGKILL);
    }

    ~StoppedChild()
    {
        if (pid_ > 0)
        {
            (void)::kill(pid_, SIGKILL);
            (void)::waitpid(pid_, nullptr, 0);
        }
    }

private:
    ProcessID pid_ { -1 };
};

TEST(IpcPubSubTest, MultiProcessPublisherRestartReconnectAndOldHandleSafety)
{
    const std::string topic = uniqueTopic("reconnect_pool");
    std::optional<Subscriber<LargeImageMsg>::ReadHandle> kept_epoch1_rh;
    std::optional<Subscriber<LargeImageMsg>::ReadHandle> kept_epoch2_rh;
    std::optional<Subscriber<LargeImageMsg>> sub_latest;
    std::optional<Subscriber<LargeImageMsg>> sub_seq;

    for (std::uint64_t epoch = 1; epoch <= 5U; ++epoch)
    {
        StoppedChild publisher;
        ASSERT_NO_FATAL_FAILURE(publisher.start([&] {
            Publisher<LargeImageMsg> pub(topic, 8U);
            for (std::uint64_t f = 1; f <= 3U; ++f)
            {
                auto wh = pub.tryLoan();
                if (!wh)
                {
                    ::_exit(2);
                }
                auto* img = wh->as<LargeImageMsg>();
                img->timestamp_ns = epoch * 1'000'000ULL + f;
                img->frame_id = epoch * 100ULL + f;
                std::memset(
                    img->pixels,
                    static_cast<int>((epoch * 17U + f) & 0xFFU),
                    sizeof(img->pixels)
                );
                if (!pub.publish(std::move(*wh)))
                {
                    ::_exit(3);
                }
            }
            ::raise(SIGSTOP);
        }));

        if (epoch == 1U)
        {
            sub_latest.emplace(topic, ReceivePolicy::Latest);
            sub_seq.emplace(topic, ReceivePolicy::Sequential);
            EXPECT_TRUE(sub_latest->isConnected());
            EXPECT_TRUE(sub_latest->isSessionOk());
            EXPECT_EQ(sub_latest->tryReconnect(), ReconnectStatus::UpToDate);

            ReceiveInfo info {};
            kept_epoch1_rh = sub_latest->tryBorrow(info);
            ASSERT_TRUE(kept_epoch1_rh.has_value());
            EXPECT_FALSE(info.reconnected);
            EXPECT_EQ(kept_epoch1_rh->as<LargeImageMsg>()->frame_id, 103U);
            EXPECT_EQ(kept_epoch1_rh->as<LargeImageMsg>()->pixels[0], 20U);

            auto seq_rh = sub_seq->tryBorrow(info);
            ASSERT_TRUE(seq_rh.has_value());
            EXPECT_EQ(seq_rh->as<LargeImageMsg>()->frame_id, 103U);
        }
        else
        {
            EXPECT_FALSE(sub_latest->isSessionOk());
            EXPECT_EQ(sub_latest->tryReconnect(), ReconnectStatus::Reconnected);
            EXPECT_TRUE(sub_latest->isConnected());
            EXPECT_EQ(sub_latest->getReconnectCount(), epoch - 1U);
            EXPECT_EQ(sub_latest->tryReconnect(), ReconnectStatus::UpToDate);

            EXPECT_FALSE(sub_seq->isSessionOk());
            EXPECT_EQ(sub_seq->tryReconnect(), ReconnectStatus::Reconnected);
            EXPECT_EQ(sub_seq->getReconnectCount(), epoch - 1U);

            ReceiveInfo latest_info {};
            auto latest_rh = sub_latest->tryBorrow(latest_info);
            ASSERT_TRUE(latest_rh.has_value());
            EXPECT_TRUE(latest_info.reconnected);
            EXPECT_EQ(latest_rh->as<LargeImageMsg>()->frame_id, epoch * 100ULL + 3U);
            if (epoch == 2U)
            {
                kept_epoch2_rh = std::move(latest_rh);
            }

            /* Sequential reset to 0 on reconnect delivers all 3 frames of the new epoch */
            for (std::uint64_t f = 1; f <= 3U; ++f)
            {
                ReceiveInfo seq_info {};
                auto seq_rh = sub_seq->tryBorrow(seq_info);
                ASSERT_TRUE(seq_rh.has_value());
                EXPECT_EQ(seq_info.reconnected, f == 1U);
                EXPECT_EQ(seq_info.sequence, f - 1U);
                EXPECT_EQ(seq_info.missed, 0U);
                EXPECT_EQ(seq_rh->as<LargeImageMsg>()->frame_id, epoch * 100ULL + f);
            }
        }

        ASSERT_NO_FATAL_FAILURE(publisher.finish(epoch % 2U == 0));

        EXPECT_FALSE(sub_latest->isSessionOk());
        if (epoch == 3U)
        {
            EXPECT_EQ(sub_latest->tryReconnect(), ReconnectStatus::Unavailable);
            EXPECT_FALSE(sub_latest->isConnected());
            EXPECT_FALSE(sub_latest->isSessionOk());
            EXPECT_FALSE(sub_latest->tryBorrow().has_value());
            EXPECT_EQ(sub_latest->getDepth(), 0U);
        }

        ASSERT_TRUE(kept_epoch1_rh.has_value());
        EXPECT_EQ(kept_epoch1_rh->as<LargeImageMsg>()->frame_id, 103U);
        EXPECT_EQ(kept_epoch1_rh->as<LargeImageMsg>()->pixels[511], 20U);
        if (kept_epoch2_rh.has_value())
        {
            EXPECT_EQ(kept_epoch2_rh->as<LargeImageMsg>()->frame_id, 203U);
            EXPECT_EQ(kept_epoch2_rh->as<LargeImageMsg>()->pixels[511], 37U);
        }
    }

    sub_latest.reset();
    sub_seq.reset();
    ASSERT_TRUE(kept_epoch1_rh.has_value());
    EXPECT_EQ(kept_epoch1_rh->as<LargeImageMsg>()->frame_id, 103U);
    EXPECT_EQ(kept_epoch1_rh->as<LargeImageMsg>()->pixels[0], 20U);
    EXPECT_EQ(kept_epoch1_rh->as<LargeImageMsg>()->pixels[511], 20U);
    ASSERT_TRUE(kept_epoch2_rh.has_value());
    EXPECT_EQ(kept_epoch2_rh->as<LargeImageMsg>()->frame_id, 203U);
    EXPECT_EQ(kept_epoch2_rh->as<LargeImageMsg>()->pixels[0], 37U);

    const std::string shm_name = "/aw_" + mar::comm::layout::encodeTopicSHMName(topic);
    (void)::shm_unlink(shm_name.c_str());
}

TEST(IpcPubSubTest, SequentialReconnectAfterIncompatiblePublisher)
{
    const std::string inline_topic = uniqueTopic("reconnect_inline");
    std::optional<Publisher<SmallImuMsg>> pub1;
    pub1.emplace(inline_topic, 16U);
    ASSERT_TRUE(pub1->publish(SmallImuMsg { 1000ULL, 1U, 0, 0, 0, 0, 0, 9.81F }));

    Subscriber<SmallImuMsg> sub(inline_topic, ReceivePolicy::Sequential);
    SmallImuMsg out {};
    ReceiveInfo info {};
    ASSERT_TRUE(sub.subscribe(out, info));
    EXPECT_EQ(out.seq, 1U);
    EXPECT_FALSE(info.reconnected);

    pub1.reset();
    EXPECT_FALSE(sub.isSessionOk());

    {
        Publisher<SmallImuTwin> wrong_pub(inline_topic, 16U);
        EXPECT_EQ(sub.tryReconnect(), ReconnectStatus::ContractMismatch);
        EXPECT_EQ(sub.getContractErrorCount(), 1U);
        EXPECT_FALSE(sub.isConnected());
        EXPECT_FALSE(sub.subscribe(out, info));
    }

    Publisher<SmallImuMsg> pub2(inline_topic, 32U);
    ASSERT_TRUE(pub2.publish(SmallImuMsg { 2000ULL, 10U, 0, 0, 0, 0, 0, 9.81F }));
    ASSERT_TRUE(pub2.publish(SmallImuMsg { 3000ULL, 11U, 0, 0, 0, 0, 0, 9.81F }));
    EXPECT_EQ(sub.tryReconnect(), ReconnectStatus::Reconnected);
    EXPECT_TRUE(sub.isConnected());
    EXPECT_EQ(sub.getDepth(), 32U);
    EXPECT_EQ(sub.getReconnectCount(), 1U);

    ASSERT_TRUE(sub.subscribe(out, info));
    EXPECT_EQ(out.seq, 10U);
    EXPECT_TRUE(info.reconnected);
    ASSERT_TRUE(sub.subscribe(out, info));
    EXPECT_EQ(out.seq, 11U);
    EXPECT_FALSE(info.reconnected);
}

TEST(IpcPubSubTest, SerializedViewSurvivesReconnect)
{
    const std::string ser_topic = uniqueTopic("reconnect_ser");
    std::optional<Publisher<PathPlanMsg>> spub1;
    spub1.emplace(ser_topic, 512U, 4U);
    ASSERT_TRUE(spub1->publish(PathPlanMsg { 111LL, "epoch_one", {} }));
    Subscriber<PathPlanMsg> ssub(ser_topic, ReceivePolicy::Sequential);
    auto old_ser_rh = ssub.tryBorrow();
    ASSERT_TRUE(old_ser_rh.has_value());

    spub1.reset();
    Publisher<PathPlanMsg> spub2(ser_topic, 512U, 4U);
    ASSERT_TRUE(spub2.publish(PathPlanMsg { 222LL, "epoch_two", {} }));
    EXPECT_EQ(ssub.tryReconnect(), ReconnectStatus::Reconnected);
    PathPlanMsg rx_plan {};
    ReceiveInfo sinfo {};
    ASSERT_TRUE(ssub.subscribe(rx_plan, sinfo));
    EXPECT_TRUE(sinfo.reconnected);
    EXPECT_EQ(rx_plan.frame_id, "epoch_two");

    const auto* old_view = Serializer<PathPlanMsg>::tryView(*old_ser_rh);
    ASSERT_NE(old_view, nullptr);
    ASSERT_NE(old_view->frame_id(), nullptr);
    EXPECT_EQ(old_view->frame_id()->string_view(), "epoch_one");
}

TEST(IpcPubSubTest, MultiProcessReclaimsAllSlotsBeforeReapingChildren)
{
    const std::string topic = uniqueTopic("reclaim_sat");
    Publisher<LargeImageMsg> pub(topic, 8U);

    std::array<StoppedChild, 7> subscribers;
    for (std::size_t i = 0; i < subscribers.size(); ++i)
    {
        ASSERT_TRUE(pub.publish(LargeImageMsg { 1000ULL * (i + 1), i + 1, {} }));
        ASSERT_NO_FATAL_FAILURE(subscribers[i].borrow(topic, i + 1));
    }

    ASSERT_TRUE(pub.publish(LargeImageMsg { 8000ULL, 8U, {} }));
    EXPECT_FALSE(pub.tryLoan().has_value());
    const std::uint64_t drops_before = pub.getDroppedCount();
    EXPECT_GE(drops_before, 1U);

    const CleanupResult live_scan = pub.cleanupDeadSubscribers();
    EXPECT_EQ(live_scan.subscribers, 0U);
    EXPECT_EQ(live_scan.cleared_pins, 0U);
    EXPECT_EQ(live_scan.freed_slots, 0U);

    for (auto& subscriber: subscribers)
    {
        ASSERT_NO_FATAL_FAILURE(subscriber.finish(false, false));
    }

    const auto total = pub.cleanupDeadSubscribers();
    EXPECT_EQ(total.subscribers, 7U);
    EXPECT_EQ(total.cleared_pins, 7U);
    EXPECT_EQ(total.freed_slots, 7U);

    const auto again = pub.cleanupDeadSubscribers();
    EXPECT_EQ(again.subscribers, 0U);
    EXPECT_EQ(again.cleared_pins, 0U);
    EXPECT_EQ(again.freed_slots, 0U);

    {
        std::array<Publisher<LargeImageMsg>::WriteHandle, 7> loans;
        for (auto& loan: loans)
        {
            auto next = pub.tryLoan();
            ASSERT_TRUE(next);
            loan = std::move(*next);
        }
    }
    for (std::uint64_t seq = 100; seq < 600; ++seq)
    {
        ASSERT_TRUE(pub.publish(LargeImageMsg { seq * 1000ULL, seq, {} }));
    }
    EXPECT_EQ(pub.getDroppedCount(), drops_before);
}

TEST(IpcPubSubTest, MultiProcessReclaimProtectsStoppedAndLocalSubscribersOfSameFrame)
{
    const std::string topic = uniqueTopic("reclaim_shared");
    Publisher<LargeImageMsg> pub(topic, 8U);

    LargeImageMsg shared_frame { 777'000ULL, 777U, {} };
    std::memset(shared_frame.pixels, 0xA5, sizeof(shared_frame.pixels));
    ASSERT_TRUE(pub.publish(shared_frame));

    StoppedChild live;
    ASSERT_NO_FATAL_FAILURE(live.borrow(topic, 777));
    std::array<StoppedChild, 3> doomed;
    for (auto& child: doomed)
    {
        ASSERT_NO_FATAL_FAILURE(child.borrow(topic, 777));
    }

    Subscriber<LargeImageMsg> local_sub(topic);
    auto local_rh = local_sub.tryBorrow();
    ASSERT_TRUE(local_rh.has_value());
    EXPECT_EQ(local_rh->as<LargeImageMsg>()->frame_id, 777U);

    /* advance publisher past shared_frame so only subscriber bits pin that slot */
    for (std::uint64_t f = 1; f <= 8U; ++f)
    {
        ASSERT_TRUE(pub.publish(LargeImageMsg { f * 1000ULL, f, {} }));
    }

    for (auto& child: doomed)
    {
        ASSERT_NO_FATAL_FAILURE(child.finish());
    }

    const CleanupResult res = pub.cleanupDeadSubscribers();
    EXPECT_EQ(res.subscribers, 3U);
    EXPECT_EQ(res.cleared_pins, 3U);
    EXPECT_EQ(res.freed_slots, 0U);

    for (std::uint64_t f = 10; f < 300U; ++f)
    {
        LargeImageMsg overwrite { f * 1000ULL, f, {} };
        std::memset(overwrite.pixels, static_cast<int>(f & 0xFFU), sizeof(overwrite.pixels));
        ASSERT_TRUE(pub.publish(overwrite));
    }
    EXPECT_EQ(pub.getDroppedCount(), 0U);

    EXPECT_EQ(local_rh->as<LargeImageMsg>()->frame_id, 777U);
    for (unsigned char b: local_rh->as<LargeImageMsg>()->pixels)
    {
        EXPECT_EQ(b, 0xA5U);
    }

    local_rh.reset();
    ASSERT_NO_FATAL_FAILURE(live.finish(true));

    const CleanupResult post = pub.cleanupDeadSubscribers();
    EXPECT_EQ(post.subscribers, 0U);
    EXPECT_EQ(post.cleared_pins, 0U);
}

TEST(IpcPubSubTest, MultiProcessSubscriberReuseClearsPreviousPins)
{
    const std::string topic = uniqueTopic("reclaim_reuse");
    Publisher<LargeImageMsg> pub(topic, 2U);
    ASSERT_TRUE(pub.publish(LargeImageMsg { 1000ULL, 1U, {} }));

    StoppedChild previous;
    ASSERT_NO_FATAL_FAILURE(previous.borrow(topic, 1));

    ASSERT_TRUE(pub.publish(LargeImageMsg { 2000ULL, 2U, {} }));
    EXPECT_FALSE(pub.tryLoan().has_value());

    ASSERT_NO_FATAL_FAILURE(previous.finish());
    Subscriber<LargeImageMsg> successor(topic);
    for (std::uint64_t seq = 3; seq <= 20U; ++seq)
    {
        ASSERT_TRUE(pub.publish(LargeImageMsg { seq * 1000ULL, seq, {} }));
    }
    auto rh = successor.tryBorrow();
    ASSERT_TRUE(rh.has_value());
    EXPECT_EQ(rh->as<LargeImageMsg>()->frame_id, 20U);
}

TEST(IpcPubSubTest, MultiProcessRepeatedSubscriberCrashesAllowRegistryReuse)
{
    const std::string churn_topic = uniqueTopic("reclaim_churn65");
    Publisher<LargeImageMsg> churn_pub(churn_topic, 4U);
    ASSERT_TRUE(churn_pub.publish(LargeImageMsg { 1000ULL, 1U, {} }));
    std::size_t total_reclaimed = 0;
    for (int round = 0; round < 65; ++round)
    {
        StoppedChild subscriber;
        ASSERT_NO_FATAL_FAILURE(subscriber.borrow(churn_topic, 1));
        ASSERT_NO_FATAL_FAILURE(subscriber.finish());
        total_reclaimed += churn_pub.cleanupDeadSubscribers().subscribers;
    }
    EXPECT_EQ(total_reclaimed, 65U);
    for (std::uint64_t seq = 2; seq <= 10U; ++seq)
    {
        ASSERT_TRUE(churn_pub.publish(LargeImageMsg { seq * 1000ULL, seq, {} }));
    }
    EXPECT_EQ(churn_pub.getDroppedCount(), 0U);
}

TEST(IpcPubSubTest, HeaderValidationCorruptTopicAndRegistryExhaustion)
{
    namespace layout = mar::comm::layout;
    using mar::osal::SHM;
    using mar::osal::SHMOpenMode;
    using mar::osal::SHMType;

    /* 1. Segment smaller than TopicHeader */
    {
        const std::string topic = uniqueTopic("corrupt/tiny");
        const std::string shm_name = layout::encodeTopicSHMName(topic);
        SHM<SHMType::Normal> tiny(shm_name, 64U, SHMOpenMode::CreateExclusive);
        EXPECT_THROW((Subscriber<SmallImuMsg>(topic)), std::runtime_error);
    }

    /* 2. Uninitialized header magic times out after 50 ms */
    {
        const std::string topic = uniqueTopic("corrupt/uninit");
        const std::string shm_name = layout::encodeTopicSHMName(topic);
        SHM<SHMType::Normal> uninit(shm_name, layout::kHeaderSize, SHMOpenMode::CreateExclusive);
        std::memset(uninit.getData(), 0, layout::kHeaderSize);
        EXPECT_THROW((Subscriber<SmallImuMsg>(topic)), std::runtime_error);
    }

    /* 3. Inline topic header field tamper checks */
    {
        const std::string topic = uniqueTopic("corrupt/inline");
        Publisher<SmallImuMsg> pub(topic, 4U);
        SHM<SHMType::Normal> raw(layout::encodeTopicSHMName(topic), 0, SHMOpenMode::OpenExisting);
        auto* hdr = reinterpret_cast<layout::TopicHeader*>(raw.getData());

        const auto check_tamper = [&](auto&& mutate) {
            const std::uint64_t saved_ser = hdr->serializer_id;
            const std::uint32_t saved_sz = hdr->type_size;
            const std::uint32_t saved_al = hdr->type_align;
            const std::uint32_t saved_depth = hdr->depth;
            const std::uint32_t saved_cap = hdr->capacity;
            const std::uint32_t saved_stride = hdr->inline_stride;
            const std::uint64_t saved_total = hdr->total_bytes;

            mutate(hdr);
            EXPECT_THROW((Subscriber<SmallImuMsg>(topic)), std::runtime_error);

            hdr->serializer_id = saved_ser;
            hdr->type_size = saved_sz;
            hdr->type_align = saved_al;
            hdr->depth = saved_depth;
            hdr->capacity = saved_cap;
            hdr->inline_stride = saved_stride;
            hdr->total_bytes = saved_total;
        };

        check_tamper([](layout::TopicHeader* h) { h->serializer_id ^= 1ULL; });
        check_tamper([](layout::TopicHeader* h) { h->type_size += 1U; });
        check_tamper([](layout::TopicHeader* h) { h->type_align *= 2U; });
        check_tamper([](layout::TopicHeader* h) { h->depth = 3U; });
        check_tamper([](layout::TopicHeader* h) { h->capacity = 0U; });
        check_tamper([](layout::TopicHeader* h) { h->inline_stride += 8U; });
        check_tamper([](layout::TopicHeader* h) { h->total_bytes += 64U; });
    }

    /* 4. Pool topic non-zero inline_stride check and 64-subscriber registry cap */
    {
        const std::string topic = uniqueTopic("corrupt/pool");
        Publisher<LargeImageMsg> pub(topic, 4U);
        SHM<SHMType::Normal> raw(layout::encodeTopicSHMName(topic), 0, SHMOpenMode::OpenExisting);
        auto* hdr = reinterpret_cast<layout::TopicHeader*>(raw.getData());

        hdr->inline_stride = 8U;
        EXPECT_THROW((Subscriber<LargeImageMsg>(topic)), std::runtime_error);
        hdr->inline_stride = 0U;

        std::vector<std::unique_ptr<Subscriber<LargeImageMsg>>> subs;
        subs.reserve(mar::utils::MemPool::kMaxReaderOwners);
        for (std::size_t i = 0; i < mar::utils::MemPool::kMaxReaderOwners; ++i)
        {
            subs.push_back(std::make_unique<Subscriber<LargeImageMsg>>(topic));
        }
        EXPECT_THROW((Subscriber<LargeImageMsg>(topic)), std::runtime_error);
    }

    /* 5. Layout arithmetic and Serializer boundary rejections */
    EXPECT_EQ(layout::getInlineStride(0U, 8U), 0U);
    EXPECT_EQ(layout::getInlineStride(8U, 3U), 0U);
    EXPECT_EQ(layout::getInlineDataOffset(3U, 8U), 0U);
    EXPECT_EQ(layout::getInlineDataOffset(4U, 3U), 0U);
    EXPECT_EQ(layout::getInlineDataOffset(std::numeric_limits<std::size_t>::max(), 8U), 0U);
    EXPECT_EQ(layout::getInlineDataOffset(std::size_t { 1U } << 61U, 8U), 0U);
    EXPECT_EQ(layout::getInlineRegionSize(3U, 8U, 8U), 0U);
    EXPECT_EQ(layout::getInlineRegionSize(4U, 0U, 8U), 0U);
    EXPECT_EQ(layout::getInlineRegionSize(std::size_t { 1U } << 60U, 1024U, 64U), 0U);
    EXPECT_EQ(layout::getPoolTopicRegionSize(0U), 0U);
    EXPECT_EQ(layout::getPoolTopicRegionSize(std::numeric_limits<std::size_t>::max()), 0U);
    EXPECT_THROW((void)layout::encodeTopicSHMName("a//b"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicSHMName("a/./b"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicSHMName("a/../b"), std::invalid_argument);
    const std::string long_topic = "ns/" + std::string(240U, 'x');
    EXPECT_GT(layout::encodeTopicSHMName(long_topic).size(), 200U);

    PathPlanMsg sample_plan { 1LL, "f", {} };
    EXPECT_FALSE(Serializer<PathPlanMsg>::serialize(sample_plan, {}).has_value());
    alignas(64) std::array<std::byte, 128U> scratch_slot {};
    EXPECT_FALSE(
        Serializer<PathPlanMsg>::serialize(sample_plan, std::span<std::byte>(scratch_slot.data() + 1U, 64U))
            .has_value()
    );
    EXPECT_FALSE(
        Serializer<PathPlanMsg>::serialize(sample_plan, std::span<std::byte>(scratch_slot.data(), 12U))
            .has_value()
    );
    EXPECT_FALSE(
        Serializer<PathPlanMsg>::serialize(sample_plan, std::span<std::byte>(scratch_slot.data(), 4U))
            .has_value()
    );
    PathPlanMsg decoded_plan {};
    EXPECT_FALSE(Serializer<PathPlanMsg>::deserialize({}, decoded_plan));
    EXPECT_EQ(Serializer<PathPlanMsg>::tryView(mar::utils::MemPool::ReadHandle {}), nullptr);
    EXPECT_FALSE(verifyFlatBuffer<Aligned16Table>({}));

    {
        static_assert(std::derived_from<mar::comm::details::slot_overflow_error_t, std::exception>);
        static_assert(
            std::is_nothrow_copy_constructible_v<mar::comm::details::slot_overflow_error_t>
        );
        mar::comm::FixedSlotAllocator alloc(scratch_slot.data(), 32U);
        EXPECT_THROW((void)alloc.allocate(64U), mar::comm::details::slot_overflow_error_t);
        EXPECT_NE(alloc.allocate(16U), nullptr);
        EXPECT_THROW((void)alloc.allocate(16U), std::exception);

        mar::comm::FixedSlotAllocator null_alloc(nullptr, 32U);
        EXPECT_THROW((void)null_alloc.allocate(8U), mar::comm::details::slot_overflow_error_t);
    }

    {
        const std::string topic = uniqueTopic("reconn/unavail");
        auto pub = std::make_unique<Publisher<SmallImuMsg>>(topic, 4U);
        Subscriber<SmallImuMsg> sub(topic, ReceivePolicy::Sequential);
        EXPECT_FALSE(sub.subscribe().has_value());

        ASSERT_TRUE(pub->publish(SmallImuMsg { 10ULL, 1U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F }));
        const auto got = sub.subscribe();
        ASSERT_TRUE(got.has_value());
        EXPECT_EQ(got->seq, 1U);

        pub.reset();
        EXPECT_EQ(sub.tryReconnect(), ReconnectStatus::Unavailable);
        EXPECT_FALSE(sub.isConnected());
        EXPECT_EQ(sub.getHistoryCapacity(), 0U);

        const std::string shm_name = layout::encodeTopicSHMName(topic);
        {
            const std::size_t bytes =
                layout::getInlineRegionSize(4U, sizeof(SmallImuMsg), alignof(SmallImuMsg));
            SHM<SHMType::Normal> closed_shm(shm_name, bytes, SHMOpenMode::CreateExclusive);
            std::memset(closed_shm.getData(), 0, layout::kHeaderSize);
            auto* hdr = ::new (closed_shm.getData()) layout::TopicHeader {};
            hdr->magic.store(layout::kMagic, std::memory_order_release);
            hdr->topic_state.store(layout::TopicState::Closed, std::memory_order_release);
            EXPECT_EQ(sub.tryReconnect(), ReconnectStatus::Unavailable);
        }

        const std::string pool_topic = uniqueTopic("reconn/pool_full");
        auto pool_pub = std::make_unique<Publisher<LargeImageMsg>>(pool_topic, 4U);
        Subscriber<LargeImageMsg> pool_sub(pool_topic, ReceivePolicy::Sequential);
        pool_pub.reset();
        EXPECT_EQ(pool_sub.tryReconnect(), ReconnectStatus::Unavailable);
        EXPECT_EQ(pool_sub.getHistoryCapacity(), 0U);

        Publisher<LargeImageMsg> pool_pub2(pool_topic, 4U);
        std::vector<std::unique_ptr<Subscriber<LargeImageMsg>>> fillers;
        fillers.reserve(mar::utils::MemPool::kMaxReaderOwners);
        for (std::size_t i = 0; i < mar::utils::MemPool::kMaxReaderOwners; ++i)
        {
            fillers.push_back(std::make_unique<Subscriber<LargeImageMsg>>(pool_topic));
        }
        EXPECT_EQ(pool_sub.tryReconnect(), ReconnectStatus::Unavailable);
    }

    {
        const std::string topic = uniqueTopic("rawvar/short_frame");
        const std::string shm_name = layout::encodeTopicSHMName(topic);
        constexpr std::uint32_t kDepth = 4U;
        constexpr std::uint32_t kCap = 256U;
        const std::size_t pool_bytes = mar::utils::PacketBuffer::getRegionSize(kDepth, kCap);
        const std::size_t total_bytes = layout::getPoolTopicRegionSize(pool_bytes);
        SHM<SHMType::Normal> raw(shm_name, total_bytes, SHMOpenMode::CreateExclusive);
        ASSERT_TRUE(raw.tryLockRange(layout::kPublisherLockOffset, 1U));

        std::byte* base = raw.getData();
        std::memset(base, 0, layout::kHeaderSize);
        auto* hdr = ::new (base) layout::TopicHeader {};
        using Contract = mar::comm::details::TopicContract<CloudHeader>;
        hdr->type_size = Contract::typeSize();
        hdr->type_align = Contract::typeAlign();
        hdr->depth = kDepth;
        hdr->type_id = Contract::typeID();
        hdr->total_bytes = static_cast<std::uint64_t>(total_bytes);
        hdr->channel_mode = static_cast<std::uint8_t>(ChannelMode::RawPool);
        hdr->serializer_id = Contract::serializerID();
        hdr->capacity = kCap;
        hdr->inline_stride = 0U;
        hdr->head.store(0ULL, std::memory_order_relaxed);
        hdr->topic_state.store(layout::TopicState::Active, std::memory_order_relaxed);
        hdr->active_sub.store(0ULL, std::memory_order_relaxed);

        mar::utils::PacketBuffer pkt(
            base + layout::getPoolOffset(),
            total_bytes - layout::getPoolOffset(),
            kDepth,
            kCap,
            true
        );
        hdr->magic.store(layout::kMagic, std::memory_order_release);

        Subscriber<CloudHeader> sub(topic, ReceivePolicy::Sequential);
        auto wh = pkt.tryReserve();
        ASSERT_TRUE(wh.has_value());
        ASSERT_TRUE(pkt.commit(std::move(*wh), 4U));
        EXPECT_FALSE(sub.tryBorrow().has_value());
    }
}

TEST(IpcPubSubTest, SubscriberRejectsZombieSegmentAndPublisherAutoReclaimsDeadSubscribers)
{
    {
        const std::string topic = uniqueTopic("zombie_ctor");
        int ready_pipe[2] { -1, -1 };
        ASSERT_EQ(::pipe(ready_pipe), 0);
        const pid_t child = ::fork();
        ASSERT_GE(child, 0);
        if (child == 0)
        {
            (void)::close(ready_pipe[0]);
            Publisher<SmallImuMsg> pub(topic, 8U);
            (void)pub.publish(SmallImuMsg { 11ULL, 1U, 0.0F, 0.0F, 0.0F, 0.0F, 0.0F, 9.81F });
            const char c = 'R';
            if (::write(ready_pipe[1], &c, 1) != 1)
            {
                ::_exit(2);
            }
            (void)::close(ready_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        }
        (void)::close(ready_pipe[1]);
        char sig = 0;
        ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
        (void)::close(ready_pipe[0]);
        ASSERT_EQ(::kill(child, SIGKILL), 0);
        int status = 0;
        ASSERT_EQ(::waitpid(child, &status, 0), child);

        EXPECT_THROW((Subscriber<SmallImuMsg>(topic)), std::runtime_error);
        const std::string shm_name = "/aw_" + mar::comm::layout::encodeTopicSHMName(topic);
        (void)::shm_unlink(shm_name.c_str());
    }

    {
        const std::string topic = uniqueTopic("auto_reclaim");
        int pub_created_pipe[2] { -1, -1 };
        int sub_ready_pipe[2] { -1, -1 };
        int pub_ready_pipe[2] { -1, -1 };
        int pinned_pipe[2] { -1, -1 };
        ASSERT_EQ(::pipe(pub_created_pipe), 0);
        ASSERT_EQ(::pipe(sub_ready_pipe), 0);
        ASSERT_EQ(::pipe(pub_ready_pipe), 0);
        ASSERT_EQ(::pipe(pinned_pipe), 0);

        const pid_t child = ::fork();
        ASSERT_GE(child, 0);
        if (child == 0)
        {
            (void)::close(pub_created_pipe[1]);
            (void)::close(sub_ready_pipe[0]);
            (void)::close(pub_ready_pipe[1]);
            (void)::close(pinned_pipe[0]);
            char created = 0;
            if (::read(pub_created_pipe[0], &created, 1) != 1)
            {
                ::_exit(2);
            }
            (void)::close(pub_created_pipe[0]);
            Subscriber<LargeImageMsg> sub(topic, ReceivePolicy::Sequential);
            const char s = 'S';
            if (::write(sub_ready_pipe[1], &s, 1) != 1)
            {
                ::_exit(3);
            }
            char go = 0;
            if (::read(pub_ready_pipe[0], &go, 1) != 1)
            {
                ::_exit(4);
            }
            auto rh1 = sub.tryBorrow();
            const char c1 = rh1.has_value() ? '1' : 'E';
            if (::write(pinned_pipe[1], &c1, 1) != 1)
            {
                ::_exit(5);
            }
            if (::read(pub_ready_pipe[0], &go, 1) != 1)
            {
                ::_exit(6);
            }
            auto rh2 = sub.tryBorrow();
            const char c2 = (rh1.has_value() && rh2.has_value()) ? 'P' : 'E';
            if (::write(pinned_pipe[1], &c2, 1) != 1)
            {
                ::_exit(7);
            }
            (void)::close(sub_ready_pipe[1]);
            (void)::close(pub_ready_pipe[0]);
            (void)::close(pinned_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        }

        struct ChildReaper {
            pid_t pid { -1 };

            void reapNow() noexcept
            {
                if (pid > 0)
                {
                    (void)::kill(pid, SIGKILL);
                    int st = 0;
                    (void)::waitpid(pid, &st, 0);
                    pid = -1;
                }
            }

            ~ChildReaper() noexcept
            {
                reapNow();
            }
        } reaper { child };

        (void)::close(pub_created_pipe[0]);
        (void)::close(sub_ready_pipe[1]);
        (void)::close(pub_ready_pipe[0]);
        (void)::close(pinned_pipe[1]);

        Publisher<LargeImageMsg> pub(topic, 2U);
        pub.setAutoReclaimCooldown(mar::osal::Duration::fromMilliseconds(5));
        EXPECT_EQ(pub.getAutoReclaimCooldown(), mar::osal::Duration::fromMilliseconds(5));

        const char created_sig = 'C';
        ASSERT_EQ(::write(pub_created_pipe[1], &created_sig, 1), 1);
        (void)::close(pub_created_pipe[1]);

        char s_sig = 0;
        ASSERT_EQ(::read(sub_ready_pipe[0], &s_sig, 1), 1);
        (void)::close(sub_ready_pipe[0]);
        ASSERT_EQ(s_sig, 'S');

        ASSERT_TRUE(pub.publish(LargeImageMsg {}));
        const char go1 = '1';
        ASSERT_EQ(::write(pub_ready_pipe[1], &go1, 1), 1);
        char sig1 = 0;
        ASSERT_EQ(::read(pinned_pipe[0], &sig1, 1), 1);
        ASSERT_EQ(sig1, '1');

        ASSERT_TRUE(pub.publish(LargeImageMsg {}));
        const char go2 = '2';
        ASSERT_EQ(::write(pub_ready_pipe[1], &go2, 1), 1);
        (void)::close(pub_ready_pipe[1]);

        char sig = 0;
        ASSERT_EQ(::read(pinned_pipe[0], &sig, 1), 1);
        (void)::close(pinned_pipe[0]);
        ASSERT_EQ(sig, 'P');

        EXPECT_FALSE(pub.publish(LargeImageMsg {}));

        reaper.reapNow();

        mar::osal::sleepFor(mar::osal::Duration::fromMilliseconds(10));
        EXPECT_TRUE(pub.publish(LargeImageMsg {}));
    }
}

} // namespace
