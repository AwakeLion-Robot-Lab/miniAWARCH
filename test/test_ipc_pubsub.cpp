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

// Third-party libraries
#include <flatbuffers/flatbuffers.h>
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

using miniawarch::comm::BasePublisher;
using miniawarch::comm::BaseSubscriber;
using miniawarch::comm::HasSerializerTraits;
using miniawarch::comm::HasZeroCopyViewTraits;
using miniawarch::comm::PublisherLike;
using miniawarch::comm::Serializer;
using miniawarch::comm::SubscriberLike;
using miniawarch::comm::ZeroCopyPublisherLike;
using miniawarch::comm::ZeroCopySubscriberLike;
using miniawarch::comm::ipc::LatestTimeSynchronizer;
using miniawarch::comm::ipc::Publisher;
using miniawarch::comm::ipc::SeamSynchronizer;
using miniawarch::comm::ipc::Subscriber;
using miniawarch::comm::layout::ChannelMode;
using miniawarch::comm::layout::RawVariable;
using miniawarch::comm::verifyFlatBuffer;
using miniawarch::osal::Duration;
using miniawarch::test::uniqueTestName;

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

FLATBUFFERS_MANUALLY_ALIGNED_STRUCT(4) WaypointFbs final {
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

FLATBUFFERS_MANUALLY_ALIGNED_STRUCT(16) Vec16Fbs final {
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

namespace miniawarch::comm::layout {
template<>
inline constexpr bool is_raw_variable_v<ThirdPartyVarHeader> = true;
} // namespace miniawarch::comm::layout

namespace miniawarch::comm {
template<>
struct SerializerTraits<PathPlanMsg> {
    using view_type = PathPlanTable;

    static constexpr std::string_view schema() noexcept
    {
        return "test.PathPlan";
    }

    static constexpr const char* fileIdentifier() noexcept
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
        if (!verifyFlatBuffer<PathPlanTable>(bytes, fileIdentifier()))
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
    static constexpr std::string_view schema() noexcept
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
    static constexpr std::string_view schema() noexcept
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

    static constexpr std::string_view schema() noexcept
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
} // namespace miniawarch::comm

namespace {

template<typename PubT, typename ArgT>
concept CanValuePublish = requires(PubT& p, const ArgT& v) { p.publish(v); };

template<typename PubT>
concept CanOneArgHandlePublish =
    requires(PubT& p, typename PubT::WriteHandle&& h) { p.publish(std::move(h)); };

template<typename PubT>
concept CanSizedHandlePublish = requires(PubT& p, typename PubT::WriteHandle&& h, std::size_t n) {
    p.publish(std::move(h), n);
};

template<typename SubT, typename ArgT>
concept CanValueSubscribe = requires(SubT& s, ArgT& out) { s.subscribe(out); };

static_assert(sizeof(SmallImuMsg) <= 64);
static_assert(sizeof(SmallImuMsg) == sizeof(SmallImuTwin));
static_assert(sizeof(Boundary64Msg) == 64);
static_assert(sizeof(Boundary65Msg) == 65);
static_assert(sizeof(LargeImageMsg) > 64);
static_assert(sizeof(CloudHeader) <= 64);

static_assert(Publisher<SmallImuMsg>::channelMode() == ChannelMode::Inline);
static_assert(Publisher<Boundary64Msg>::channelMode() == ChannelMode::Inline);
static_assert(Publisher<Boundary65Msg>::channelMode() == ChannelMode::RawPool);
static_assert(Publisher<LargeImageMsg>::channelMode() == ChannelMode::RawPool);
static_assert(Publisher<CloudHeader>::channelMode() == ChannelMode::RawPool);
static_assert(Publisher<CloudHeader>::kRawVariable);
static_assert(Publisher<ThirdPartyVarHeader>::channelMode() == ChannelMode::RawPool);
static_assert(Publisher<ThirdPartyVarHeader>::kRawVariable);
static_assert(Publisher<RawVariable<SmallImuMsg>>::channelMode() == ChannelMode::RawPool);
static_assert(Publisher<RawVariable<SmallImuMsg>>::kRawVariable);
static_assert(Publisher<PathPlanMsg>::channelMode() == ChannelMode::SerializedPool);
static_assert(HasSerializerTraits<PathPlanMsg>);
static_assert(HasZeroCopyViewTraits<PathPlanMsg>);

static_assert(!CanValuePublish<Publisher<CloudHeader>, CloudHeader>);
static_assert(!CanOneArgHandlePublish<Publisher<CloudHeader>>);
static_assert(CanSizedHandlePublish<Publisher<CloudHeader>>);
static_assert(!CanValueSubscribe<Subscriber<CloudHeader>, CloudHeader>);

static_assert(PublisherLike<Publisher<PathPlanMsg>>);
static_assert(!ZeroCopyPublisherLike<Publisher<PathPlanMsg>>);
static_assert(SubscriberLike<Subscriber<PathPlanMsg>>);
static_assert(ZeroCopySubscriberLike<Subscriber<PathPlanMsg>>);
static_assert(!noexcept(std::declval<Publisher<PathPlanMsg>&>().publish(
    std::declval<const PathPlanMsg&>()
)));
static_assert(noexcept(std::declval<Subscriber<PathPlanMsg>&>().tryBorrow()));
static_assert(!noexcept(std::declval<Subscriber<PathPlanMsg>&>().subscribe(
    std::declval<PathPlanMsg&>()
)));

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

static_assert(PublisherLike<Publisher<SmallImuMsg>>);
static_assert(SubscriberLike<Subscriber<SmallImuMsg>>);
static_assert(!ZeroCopyPublisherLike<Publisher<SmallImuMsg>>);
static_assert(!ZeroCopySubscriberLike<Subscriber<SmallImuMsg>>);
static_assert(!PublisherLike<int>);
static_assert(!SubscriberLike<int>);
static_assert(!ZeroCopyPublisherLike<int>);
static_assert(!ZeroCopySubscriberLike<int>);

static_assert(PublisherLike<Publisher<LargeImageMsg>>);
static_assert(SubscriberLike<Subscriber<LargeImageMsg>>);
static_assert(ZeroCopyPublisherLike<Publisher<LargeImageMsg>>);
static_assert(ZeroCopySubscriberLike<Subscriber<LargeImageMsg>>);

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

static_assert(PublisherLike<DummyNetPub>);
static_assert(!ZeroCopyPublisherLike<DummyNetPub>);
static_assert(PublisherLike<ThrowingDummyPub>);
static_assert(SubscriberLike<DummyNetSub>);
static_assert(!ZeroCopySubscriberLike<DummyNetSub>);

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

static_assert(noexcept(std::declval<Publisher<SmallImuMsg>&>().publish(
    std::declval<const SmallImuMsg&>()
)));
static_assert(noexcept(std::declval<const Publisher<SmallImuMsg>&>().droppedCount()));
static_assert(noexcept(std::declval<Publisher<LargeImageMsg>&>().tryLoan()));
static_assert(noexcept(std::declval<Subscriber<SmallImuMsg>&>().subscribe(
    std::declval<SmallImuMsg&>()
)));
static_assert(noexcept(std::declval<Subscriber<SmallImuMsg>&>().subscribe()));
static_assert(noexcept(std::declval<Subscriber<LargeImageMsg>&>().tryBorrow()));
static_assert(!noexcept(std::declval<ThrowingDummyPub&>().publish(
    std::declval<const SmallImuMsg&>()
)));
static_assert(!noexcept(std::declval<const ThrowingDummyPub&>().droppedCount()));

std::string uniqueTopic(const char* suffix)
{
    return "test_ipc/" + uniqueTestName("p") + "/" + suffix;
}

TEST(IpcPubSubTest, InlineChannelBasicAndLateJoinO1)
{
    const std::string topic = uniqueTopic("imu");
    Publisher<SmallImuMsg> pub(topic);
    EXPECT_FALSE(Publisher<SmallImuMsg>::isPoolMode());
    EXPECT_EQ(pub.topic(), topic);
    EXPECT_EQ(pub.depth(), 64U);
    EXPECT_EQ(pub.droppedCount(), 0U);

    Subscriber<SmallImuMsg> early_sub(topic);
    EXPECT_EQ(early_sub.topic(), topic);
    EXPECT_EQ(early_sub.depth(), 64U);
    EXPECT_FALSE(early_sub.subscribe().has_value());

    for (std::uint32_t i = 1; i <= 200; ++i)
    {
        SmallImuMsg m {
            static_cast<std::uint64_t>(i) * 1000ULL,
            i,
            1.0F,
            2.0F,
            3.0F,
            0.0F,
            0.0F,
            9.81F,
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
    EXPECT_EQ(net_pub.topic(), "net/imu");
    EXPECT_TRUE(net_pub.publish(late_msg));
    EXPECT_EQ(net_pub.droppedCount(), 0U);
    DummyNetPub moved_pub(std::move(net_pub));
    EXPECT_EQ(moved_pub.topic(), "net/imu");

    DummyNetSub net_sub("net/imu");
    EXPECT_EQ(net_sub.topic(), "net/imu");
    DummyNetSub moved_sub(std::move(net_sub));
    EXPECT_EQ(moved_sub.topic(), "net/imu");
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
    EXPECT_EQ(pub.depth(), 2U);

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
    EXPECT_EQ(pub.droppedCount(), 2U);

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

    /* SmallImuTwin matches sizeof(SmallImuMsg) but carries a distinct compile-time TypeId */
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
            (void)::write(ready_pipe[1], &ok, 1);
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

TEST(IpcPubSubTest, ConcurrentInlineMultiReaderStress)
{
    const std::string topic = uniqueTopic("inline_stress");
    Publisher<SmallImuMsg> pub(topic, 64);

    std::atomic<bool> done { false };
    std::atomic<int> ready_readers { 0 };
    std::atomic<std::uint64_t> reads { 0 };
    constexpr int kReaders = 3;
    std::vector<std::thread> readers;
    for (int r = 0; r < kReaders; ++r)
    {
        readers.emplace_back([&]() {
            Subscriber<SmallImuMsg> sub(topic);
            ready_readers.fetch_add(1, std::memory_order_release);
            std::uint32_t last_seq = 0;
            SmallImuMsg m {};
            while (!done.load(std::memory_order_acquire))
            {
                if (sub.subscribe(m))
                {
                    EXPECT_EQ(m.timestamp_ns, static_cast<std::uint64_t>(m.seq) * 1250ULL);
                    EXPECT_GE(m.seq, last_seq);
                    last_seq = m.seq;
                    reads.fetch_add(1, std::memory_order_relaxed);
                }
            }
        });
    }

    while (ready_readers.load(std::memory_order_acquire) < kReaders)
    {
        std::this_thread::yield();
    }

    for (std::uint32_t seq = 1; seq <= 20000; ++seq)
    {
        SmallImuMsg m {
            static_cast<std::uint64_t>(seq) * 1250ULL,
            seq,
            0.1F,
            0.2F,
            0.3F,
            0.0F,
            0.0F,
            9.81F,
        };
        ASSERT_TRUE(pub.publish(m));
    }

    done.store(true, std::memory_order_release);
    for (auto& t: readers)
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
    EXPECT_EQ(pub.channelMode(), ChannelMode::RawPool);
    EXPECT_EQ(pub.capacity(), kSlotCapacity);
    EXPECT_EQ(pub.depth(), 4U);

    /* mismatched fixed SmallImuMsg subscriber is rejected on RawVariable topic */
    const std::string var_imu_topic = uniqueTopic("var_imu");
    Publisher<RawVariable<SmallImuMsg>> var_imu_pub(var_imu_topic, 512U, 4U);
    EXPECT_THROW((Subscriber<SmallImuMsg>(var_imu_topic)), std::runtime_error);
    Subscriber<RawVariable<SmallImuMsg>> var_imu_sub(var_imu_topic);
    EXPECT_EQ(var_imu_sub.capacity(), 512U);

    Subscriber<CloudHeader> sub(topic);
    EXPECT_EQ(sub.channelMode(), ChannelMode::RawPool);
    EXPECT_EQ(sub.capacity(), kSlotCapacity);
    EXPECT_EQ(sub.depth(), 4U);

    /* invalid commit sizes (< sizeof(CloudHeader) or > capacity) drop and reclaim slot */
    auto bad_small = pub.tryLoan();
    ASSERT_TRUE(bad_small.has_value());
    EXPECT_FALSE(pub.publish(std::move(*bad_small), sizeof(CloudHeader) - 1U));
    EXPECT_EQ(pub.droppedCount(), 1U);

    auto bad_large = pub.tryLoan();
    ASSERT_TRUE(bad_large.has_value());
    EXPECT_FALSE(pub.publish(std::move(*bad_large), kSlotCapacity + 1U));
    EXPECT_EQ(pub.droppedCount(), 2U);

    /* publish two variable-length point clouds with distinct point counts */
    for (std::uint32_t n: { 5U, 120U })
    {
        auto wh = pub.tryLoan();
        ASSERT_TRUE(wh.has_value());
        EXPECT_EQ(wh->capacity(), kSlotCapacity);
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
        std::memcpy(wh->data() + sizeof(CloudHeader), pts.data(), pts.size() * sizeof(PointXYZI));
        ASSERT_TRUE(pub.publish(std::move(*wh), total_size));

        auto rh = sub.tryBorrow();
        ASSERT_TRUE(rh.has_value());
        EXPECT_EQ(rh->offset(), 0U);
        EXPECT_EQ(rh->size(), total_size);
        const auto* rx_hdr = rh->as<CloudHeader>();
        ASSERT_NE(rx_hdr, nullptr);
        EXPECT_EQ(rx_hdr->point_count, n);
        EXPECT_EQ(rx_hdr->flags, 0x5AU);

        const auto* rx_pts = reinterpret_cast<const PointXYZI*>(rh->data() + sizeof(CloudHeader));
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
    EXPECT_EQ(rh->size(), sizeof(ThirdPartyVarHeader) + 8U);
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
    EXPECT_EQ(pub.channelMode(), ChannelMode::SerializedPool);
    EXPECT_TRUE(Publisher<PathPlanMsg>::isPoolMode());
    EXPECT_EQ(pub.capacity(), kSlotCap);
    EXPECT_EQ(pub.depth(), 4U);
    EXPECT_EQ(pub.serializeErrorCount(), 0U);

    /* mismatched schema or channel mode fails immediately on Subscriber attach */
    EXPECT_THROW((Subscriber<PathPlanAlt>(topic)), std::runtime_error);
    EXPECT_THROW((Subscriber<LargeImageMsg>(topic)), std::runtime_error);

    Subscriber<PathPlanMsg> sub_copy(topic);
    Subscriber<PathPlanMsg> sub_view(topic);
    EXPECT_EQ(sub_copy.channelMode(), ChannelMode::SerializedPool);
    EXPECT_EQ(sub_copy.capacity(), kSlotCap);
    EXPECT_EQ(sub_copy.deserializeErrorCount(), 0U);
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
    EXPECT_GT(rh1->size(), 0U);
    EXPECT_EQ(rh1->offset(), kSlotCap - rh1->size());
    EXPECT_TRUE(
        verifyFlatBuffer<PathPlanTable>(
            std::span<const std::byte>(rh1->data(), rh1->size()),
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
    EXPECT_EQ(pub.serializeErrorCount(), 16U);
    EXPECT_EQ(pub.droppedCount(), 16U);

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
    EXPECT_EQ(err_pub.serializeErrorCount(), 1U);
    EXPECT_THROW((void)err_pub.publish(FailUnpackMsg { 888U, "throws" }), std::runtime_error);
    EXPECT_EQ(err_pub.serializeErrorCount(), 1U);

    /* pool exhaustion increments droppedCount() without inflating serializeErrorCount() */
    ASSERT_TRUE(err_pub.publish(FailUnpackMsg { 1U, "pin0" }));
    auto pinned0 = err_sub.tryBorrow();
    ASSERT_TRUE(pinned0.has_value());
    ASSERT_TRUE(err_pub.publish(FailUnpackMsg { 2U, "pin1" }));
    EXPECT_FALSE(err_pub.publish(FailUnpackMsg { 3U, "full" }));
    EXPECT_EQ(err_pub.serializeErrorCount(), 1U);
    EXPECT_EQ(err_pub.droppedCount(), 2U);
    pinned0->reset();

    ASSERT_TRUE(err_pub.publish(FailUnpackMsg { 777U, "bad_unpack" }));
    FailUnpackMsg out_err {};
    EXPECT_FALSE(err_sub.subscribe(out_err));
    EXPECT_EQ(err_sub.deserializeErrorCount(), 1U);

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
    EXPECT_EQ(reinterpret_cast<std::uintptr_t>(align_rh->data()) % 16U, 0U);
    const Aligned16Table* align_view = Serializer<Aligned16Msg>::tryView(*align_rh);
    ASSERT_NE(align_view, nullptr);
    ASSERT_NE(align_view->vec(), nullptr);
    EXPECT_EQ(align_view->vec()->lo(), 0x1111ULL);
    EXPECT_EQ(align_view->vec()->hi(), 0x2222ULL);

    /* 6. non-POD Subscriber integrates directly with SeamSynchronizer and LatestTimeSynchronizer */
    const std::string imu_sync_topic = uniqueTopic("sync/imu");
    const std::string plan_sync_topic = uniqueTopic("sync/plan");
    Publisher<SmallImuMsg> imu_pub(imu_sync_topic);
    Publisher<PathPlanMsg> plan_pub(plan_sync_topic, 512U, 4U);
    Subscriber<SmallImuMsg> imu_sub(imu_sync_topic);
    Subscriber<PathPlanMsg> plan_sub(plan_sync_topic);

    SeamSynchronizer<8, SmallImuMsg, PathPlanMsg> seam_sync(Duration::fromMilliseconds(5));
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
    const std::size_t lt_init = lt_sync.pollAndSync(
        [](const SmallImuMsg&, const PathPlanMsg&) {},
        imu_sub,
        plan_sub
    );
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
            (void)::write(ready_pipe[1], &ok, 1);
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

TEST(IpcPubSubTest, ConcurrentSerializedPoolMultiReaderStress)
{
    const std::string topic = uniqueTopic("ser_stress");
    Publisher<PathPlanMsg> pub(topic, 1024U, 8U);

    std::atomic<bool> done { false };
    std::atomic<int> ready_readers { 0 };
    std::atomic<std::uint64_t> reads { 0 };
    constexpr int kReaders = 3;
    std::vector<std::thread> readers;
    for (int r = 0; r < kReaders; ++r)
    {
        readers.emplace_back([&]() {
            Subscriber<PathPlanMsg> sub(topic);
            ready_readers.fetch_add(1, std::memory_order_release);
            std::int64_t last_ts = 0;
            while (!done.load(std::memory_order_acquire))
            {
                auto rh = sub.tryBorrow();
                if (!rh)
                {
                    continue;
                }
                const PathPlanTable* view = Serializer<PathPlanMsg>::tryView(*rh);
                ASSERT_NE(view, nullptr);
                EXPECT_GE(view->timestamp_ns(), last_ts);
                last_ts = view->timestamp_ns();
                reads.fetch_add(1, std::memory_order_relaxed);
            }
        });
    }

    while (ready_readers.load(std::memory_order_acquire) < kReaders)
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
    for (auto& t: readers)
    {
        t.join();
    }
    EXPECT_GT(reads.load(std::memory_order_relaxed), 0U);
    EXPECT_EQ(pub.serializeErrorCount(), 0U);
}

} // namespace
