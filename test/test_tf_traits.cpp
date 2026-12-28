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
#include <cassert>
#include <cmath>
#include <cstddef>
#include <limits>
#include <string>
#include <type_traits>
#include <vector>

// Eigen library
#include <Eigen/Geometry>

// manif library
#include <manif/SE3.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/utils/tf_traits.hpp"
#include "utils.hpp"

namespace tf_test_links {
namespace tf = mar::tf;

struct WorldLink: tf::Link<WorldLink, double> {};
struct BaseLink: tf::Link<BaseLink, double> {};
struct ImuLink: tf::Link<ImuLink, double> {};
struct CameraLink: tf::Link<CameraLink, double> {};
struct GimbalYawLink: tf::Link<GimbalYawLink, double> {};
struct GimbalPitchLink: tf::Link<GimbalPitchLink, float> {};
struct DisconnectedRootLink: tf::Link<DisconnectedRootLink, double> {};
struct RevoluteArmLink: tf::Link<RevoluteArmLink, double> {};

struct BadNotALink {};
struct BadWrongCrtp: tf::Link<WorldLink, double> {};
} // namespace tf_test_links

namespace mar {
namespace tf {
    template<>
    struct Joint<tf_test_links::BaseLink>:
        DynamicJoint<tf_test_links::WorldLink, tf_test_links::BaseLink> {
        using DynamicJoint::DynamicJoint;
    };

    template<>
    struct Joint<tf_test_links::ImuLink>:
        FixedJoint<tf_test_links::BaseLink, tf_test_links::ImuLink> {
        using FixedJoint::FixedJoint;
    };

    template<>
    struct Joint<tf_test_links::CameraLink>:
        FixedJoint<tf_test_links::BaseLink, tf_test_links::CameraLink> {
        using FixedJoint::FixedJoint;
    };

    template<>
    struct Joint<tf_test_links::GimbalYawLink>:
        DynamicJoint<tf_test_links::BaseLink, tf_test_links::GimbalYawLink> {
        using DynamicJoint::DynamicJoint;
    };

    template<>
    struct Joint<tf_test_links::GimbalPitchLink>:
        DynamicJoint<tf_test_links::GimbalYawLink, tf_test_links::GimbalPitchLink> {
        using DynamicJoint::DynamicJoint;
    };

    template<>
    struct Joint<tf_test_links::RevoluteArmLink> {
        using Parent = tf_test_links::BaseLink;
        using Child = tf_test_links::RevoluteArmLink;
        using Transform = tf::Transform<double>;
        using Translation = tf::Translation<double>;
        using Rotation = tf::Rotation<double>;

        static constexpr JointType kType = JointType::Dynamic;

        void setState(double yaw_rad) noexcept
        {
            const double half = yaw_rad * 0.5;
            rotation_ = Rotation { std::cos(half), 0.0, 0.0, std::sin(half) };
        }

        [[nodiscard]] Transform getTransform() const noexcept
        {
            return Transform { translation_, rotation_ };
        }

        [[nodiscard]] const Translation& getTranslation() const noexcept { return translation_; }
        [[nodiscard]] const Rotation& getRotation() const noexcept { return rotation_; }
        [[nodiscard]] bool isModified() const noexcept { return modified_; }
        void setModified(bool flag) noexcept { modified_ = flag; }

    private:
        Translation translation_ { 0.5, 0.0, 0.0 };
        Rotation rotation_ {};
        bool modified_ { false };
    };
} // namespace tf
} // namespace mar

namespace {

using namespace mar::tf;
using namespace tf_test_links;
using mar::comm::Blackboard;
using mar::comm::layout::RawPODMessageCpt;
using mar::test::uniqueTestName;

constexpr double kPi = 3.14159265358979323846;

struct NoEigenMallocGuard {
    NoEigenMallocGuard() noexcept
    {
#ifdef EIGEN_RUNTIME_NO_MALLOC
        Eigen::internal::set_is_malloc_allowed(false);
#endif
    }
    ~NoEigenMallocGuard() noexcept
    {
#ifdef EIGEN_RUNTIME_NO_MALLOC
        Eigen::internal::set_is_malloc_allowed(true);
#endif
    }
};

static_assert(RawPODMessageCpt<Translation<double>>);
static_assert(RawPODMessageCpt<Translation<float>>);
static_assert(RawPODMessageCpt<Rotation<double>>);
static_assert(RawPODMessageCpt<Rotation<float>>);
static_assert(RawPODMessageCpt<Transform<double>>);
static_assert(RawPODMessageCpt<Transform<float>>);
static_assert(RawPODMessageCpt<StampedTransform<double>>);
static_assert(RawPODMessageCpt<StampedTransform<float>>);
static_assert(RawPODMessageCpt<WorldLink::Pose>);
static_assert(PoseCpt<WorldLink::Pose>);
static_assert(!PoseCpt<Transform<double>>);

static_assert(RawPODMessageCpt<Joint<BaseLink>>);
static_assert(RawPODMessageCpt<Joint<ImuLink>>);
static_assert(RawPODMessageCpt<Joint<GimbalPitchLink>>);
static_assert(sizeof(Joint<BaseLink>) == 56U);
static_assert(sizeof(Joint<ImuLink>) == 56U);
static_assert(sizeof(Joint<GimbalPitchLink>) == 28U);

using DoubleTree = TransformTree<BaseLink, ImuLink, CameraLink>;
using StaticSubTree = TransformTree<ImuLink, CameraLink>;
using DynamicSubTree = TransformTree<BaseLink, GimbalYawLink, GimbalPitchLink>;

static_assert(DoubleTree::kIsContiguousPOD);
static_assert(std::is_trivially_copyable_v<DoubleTree>);
static_assert(std::is_standard_layout_v<DoubleTree>);
static_assert(RawPODMessageCpt<DoubleTree>);
static_assert(sizeof(DoubleTree) == 3U * 56U);
static_assert(DoubleTree::getRawByteSize() == 3U * 56U);

static_assert(DynamicSubTree::kIsContiguousPOD);
static_assert(std::is_trivially_copyable_v<DynamicSubTree>);
static_assert(std::is_standard_layout_v<DynamicSubTree>);
static_assert(RawPODMessageCpt<DynamicSubTree>);

static_assert(LinkCpt<WorldLink>);
static_assert(LinkCpt<GimbalPitchLink>);
static_assert(!LinkCpt<BadNotALink>);
static_assert(!LinkCpt<BadWrongCrtp>);
static_assert(!LinkCpt<NullLink>);

static_assert(RootLinkCpt<WorldLink>);
static_assert(RootLinkCpt<DisconnectedRootLink>);
static_assert(!RootLinkCpt<BaseLink>);
static_assert(ChildLinkCpt<BaseLink>);
static_assert(!ChildLinkCpt<WorldLink>);

static_assert(JointEdgeCpt<WorldLink, BaseLink>);
static_assert(!JointEdgeCpt<BaseLink, WorldLink>);
static_assert(FixedJointCpt<BaseLink, ImuLink>);
static_assert(!DynamicJointCpt<BaseLink, ImuLink>);
static_assert(DynamicJointCpt<WorldLink, BaseLink>);
static_assert(!FixedJointCpt<WorldLink, BaseLink>);

static_assert(WritableJointCpt<WorldLink, BaseLink, Transform<double>>);
static_assert(!WritableJointCpt<BaseLink, ImuLink, Transform<double>>);
static_assert(StatefulJointCpt<BaseLink, RevoluteArmLink, double>);
static_assert(TrackableJointCpt<RevoluteArmLink>);
static_assert(!TrackableJointCpt<BaseLink>);

static_assert(std::same_as<LCAT<WorldLink, WorldLink>, WorldLink>);
static_assert(std::same_as<LCAT<WorldLink, ImuLink>, WorldLink>);
static_assert(std::same_as<LCAT<ImuLink, CameraLink>, BaseLink>);
static_assert(std::same_as<LCAT<CameraLink, GimbalPitchLink>, BaseLink>);
static_assert(std::same_as<LCAT<ImuLink, DisconnectedRootLink>, NullLink>);
static_assert(ConnectedLinksCpt<CameraLink, GimbalPitchLink>);
static_assert(!ConnectedLinksCpt<CameraLink, DisconnectedRootLink>);

static_assert(TreeSubsetCpt<DoubleTree, TransformTree<ImuLink>>);
static_assert(!TreeSubsetCpt<TransformTree<ImuLink>, DoubleTree>);
static_assert(TreesContainUniqueEdgeCpt<BaseLink, ImuLink, StaticSubTree, DynamicSubTree>);
static_assert(!TreesContainUniqueEdgeCpt<BaseLink, ImuLink, StaticSubTree, DoubleTree>);
static_assert(!TreesContainUniqueEdgeCpt<BaseLink, ImuLink>);
static_assert(TreesContainPathCpt<CameraLink, GimbalPitchLink, StaticSubTree, DynamicSubTree>);
static_assert(!TreesContainPathCpt<CameraLink, DisconnectedRootLink, StaticSubTree, DynamicSubTree>);
static_assert(!TreesContainPathCpt<WorldLink, BaseLink>);
static_assert(noexcept(std::declval<DoubleTree&>().setTransform<WorldLink, BaseLink>(
    std::declval<const Transform<double>&>()
)));
static_assert(!ScalarCpt<long double>);

template<typename ViewT>
constexpr bool kCanViewWriteBase =
    requires(ViewT& v, const Transform<double>& tf) { v.template setTransform<WorldLink, BaseLink>(tf); };

template<typename TreeT, typename FromT, typename ToT>
constexpr bool kCanLookupSE3 = requires(const TreeT& t) { t.template lookupSE3<FromT, ToT>(); };

static_assert(kCanLookupSE3<DoubleTree, WorldLink, ImuLink>);
static_assert(!kCanLookupSE3<DoubleTree, ImuLink, DisconnectedRootLink>);

using MutableBaseView = TransformTreeView<DoubleTree, TransformTree<BaseLink>>;
using ConstBaseView = TransformTreeView<const DoubleTree, TransformTree<BaseLink>>;
static_assert(kCanViewWriteBase<MutableBaseView>);
static_assert(!kCanViewWriteBase<ConstBaseView>);
static_assert(!kCanLookupSE3<ConstBaseView, BaseLink, DisconnectedRootLink>);

Rotation<double> rotZ(double rad) noexcept
{
    return Rotation<double> { std::cos(rad * 0.5), 0.0, 0.0, std::sin(rad * 0.5) };
}

Rotation<float> rotXf(float rad) noexcept
{
    return Rotation<float> { std::cos(rad * 0.5F), std::sin(rad * 0.5F), 0.0F, 0.0F };
}

TEST(TfTraitsTest, ContiguousMemoryOffsetsAndDirectBlackboardPodCompatibility)
{
    const Transform<double> t_base { { 1.0, 2.0, 3.0 }, rotZ(kPi * 0.5) };
    const Transform<double> t_imu { { 0.1, 0.2, 0.3 }, Rotation<double>::identity() };
    const Transform<double> t_cam { { 0.4, -0.5, 0.6 }, rotZ(-kPi * 0.5) };

    DoubleTree tree { Joint<BaseLink>(t_base), Joint<ImuLink>(t_imu), Joint<CameraLink>(t_cam) };

    const auto* p0 = reinterpret_cast<const std::byte*>(&tree.getJoint<WorldLink, BaseLink>());
    const auto* p1 = reinterpret_cast<const std::byte*>(&tree.getJoint<BaseLink, ImuLink>());
    const auto* p2 = reinterpret_cast<const std::byte*>(&tree.getJoint<BaseLink, CameraLink>());
    EXPECT_EQ(p0, tree.getRawData());
    EXPECT_EQ(static_cast<std::size_t>(p1 - p0), sizeof(Joint<BaseLink>));
    EXPECT_EQ(static_cast<std::size_t>(p2 - p1), sizeof(Joint<ImuLink>));

    const std::string bb_name = "tf/" + uniqueTestName("pod_tree");
    Blackboard bb(bb_name);
    bb.add("whole_tree", tree).add("single_joint", tree.getJoint<WorldLink, BaseLink>()).create();

    const auto restored_tree = bb.get<DoubleTree>("whole_tree");
    ASSERT_TRUE(restored_tree.has_value());
    EXPECT_EQ((restored_tree->getTransform<WorldLink, BaseLink>()), t_base);
    EXPECT_EQ((restored_tree->getTransform<BaseLink, ImuLink>()), t_imu);
    EXPECT_EQ((restored_tree->getTransform<BaseLink, CameraLink>()), t_cam);

    const auto restored_joint = bb.get<Joint<BaseLink>>("single_joint");
    ASSERT_TRUE(restored_joint.has_value());
    EXPECT_EQ(restored_joint->getTransform(), t_base);
}

TEST(TfTraitsTest, HamiltonQuaternionRoundTripAndLookupCastGeometry)
{
    const Transform<double> t_world_base { { 10.0, 0.0, 0.0 }, rotZ(kPi * 0.5) };
    const Transform<double> t_base_imu { { 1.0, 0.0, 0.0 }, Rotation<double>::identity() };
    const Transform<double> t_base_cam { { 0.0, 2.0, 0.0 }, rotZ(-kPi * 0.5) };

    DoubleTree tree {
        Joint<BaseLink>(t_world_base),
        Joint<ImuLink>(t_base_imu),
        Joint<CameraLink>(t_base_cam)
    };

    {
        const NoEigenMallocGuard no_malloc {};

        const auto se3_wb = tree.getSE3<WorldLink, BaseLink>();
        const auto roundtrip = Transform<double>::fromSE3(se3_wb);
        EXPECT_NEAR(roundtrip.translation.x, 10.0, 1e-12);
        EXPECT_NEAR(roundtrip.rotation.w, std::cos(kPi * 0.25), 1e-12);
        EXPECT_NEAR(roundtrip.rotation.z, std::sin(kPi * 0.25), 1e-12);
        const auto iso_rt = Transform<double>::fromIsometry(t_world_base.toIsometry());
        EXPECT_NEAR(iso_rt.translation.x, 10.0, 1e-12);
        EXPECT_NEAR(std::abs(iso_rt.rotation.w), std::cos(kPi * 0.25), 1e-12);

        const Translation<double> rotated =
            rotZ(kPi * 0.5).rotate(Translation<double> { 1.0, 0.0, 0.0 });
        EXPECT_NEAR(rotated.x, 0.0, 1e-12);
        EXPECT_NEAR(rotated.y, 1.0, 1e-12);
        EXPECT_NEAR(rotated.z, 0.0, 1e-12);

        const Transform<double> pod_prod = t_world_base * t_base_imu;
        const Transform<double> pod_ident = pod_prod * pod_prod.inverse();
        EXPECT_NEAR(pod_prod.translation.x, 10.0, 1e-12);
        EXPECT_NEAR(pod_prod.translation.y, 1.0, 1e-12);
        EXPECT_NEAR(pod_ident.translation.x, 0.0, 1e-12);
        EXPECT_NEAR(pod_ident.translation.y, 0.0, 1e-12);
        EXPECT_NEAR(std::abs(pod_ident.rotation.w), 1.0, 1e-12);

        const auto t_same = tree.lookupSE3<ImuLink, ImuLink>();
        EXPECT_TRUE(t_same.coeffs().isApprox(manif::SE3d::Identity().coeffs(), 1e-12));

        const auto t_world_imu = tree.lookupSE3<WorldLink, ImuLink>();
        EXPECT_NEAR(t_world_imu.x(), 10.0, 1e-12);
        EXPECT_NEAR(t_world_imu.y(), 1.0, 1e-12);
        EXPECT_NEAR(t_world_imu.z(), 0.0, 1e-12);

        const auto t_imu_world = tree.lookupSE3<ImuLink, WorldLink>();
        EXPECT_TRUE(
            (t_world_imu * t_imu_world).coeffs().isApprox(manif::SE3d::Identity().coeffs(), 1e-12)
        );

        const auto t_imu_cam = tree.lookupTransform<ImuLink, CameraLink>();
        EXPECT_NEAR(t_imu_cam.translation.x, -1.0, 1e-12);
        EXPECT_NEAR(t_imu_cam.translation.y, 2.0, 1e-12);
        EXPECT_NEAR(t_imu_cam.translation.z, 0.0, 1e-12);
        EXPECT_NEAR(t_imu_cam.rotation.norm(), 1.0, 1e-14);

        const BaseLink::Pose pose_base(
            Translation<double> { 1.0, 0.0, 0.0 },
            Rotation<double>::identity()
        );
        const WorldLink::Pose pose_base_in_world = tree.cast<WorldLink>(pose_base);
        EXPECT_NEAR(pose_base_in_world.value.translation.x, 10.0, 1e-12);
        EXPECT_NEAR(pose_base_in_world.value.translation.y, 1.0, 1e-12);
        EXPECT_NEAR(pose_base_in_world.value.translation.z, 0.0, 1e-12);

        const CameraLink::Pose pose_cam(Transform<double>::identity());
        const WorldLink::Pose pose_world = tree.cast<WorldLink>(pose_cam);
        EXPECT_NEAR(pose_world.value.translation.x, 8.0, 1e-12);
        EXPECT_NEAR(pose_world.value.translation.y, 0.0, 1e-12);
        EXPECT_NEAR(pose_world.value.translation.z, 0.0, 1e-12);
        EXPECT_TRUE(pose_world.toSE3().rotation().isApprox(Eigen::Matrix3d::Identity(), 1e-12));

        EXPECT_EQ(tree.cast<BaseLink>(pose_base), pose_base);
    }
}

TEST(TfTraitsTest, MultiTreeMixedPrecisionAndSubsetView)
{
    StaticSubTree static_tree(
        Joint<ImuLink>(Transform<double> { { 0.2, 0.0, 0.1 }, Rotation<double>::identity() }),
        Joint<CameraLink>(Transform<double> { { 0.0, 0.3, 0.0 }, Rotation<double>::identity() })
    );

    DynamicSubTree dynamic_tree;
    dynamic_tree.setTransform<WorldLink, BaseLink>(
        Transform<double> { { 1.0, 2.0, 0.0 }, Rotation<double>::identity() }
    );
    dynamic_tree.setTransform<BaseLink, GimbalYawLink>(
        Transform<double> { { 0.0, 0.0, 0.5 }, rotZ(kPi * 0.5) }
    );
    dynamic_tree.setTransform<GimbalYawLink, GimbalPitchLink>(
        Transform<float> { { 0.0F, 0.0F, 0.25F }, rotXf(static_cast<float>(kPi * 0.5)) }
    );

    const auto se3_cam_pitch = lookupSE3<CameraLink, GimbalPitchLink>(static_tree, dynamic_tree);
    static_assert(std::same_as<decltype(se3_cam_pitch), const manif::SE3<double>>);
    EXPECT_NEAR(se3_cam_pitch.x(), 0.0, 1e-6);
    EXPECT_NEAR(se3_cam_pitch.y(), -0.3, 1e-6);
    EXPECT_NEAR(se3_cam_pitch.z(), 0.75, 1e-6);

    const GimbalPitchLink::Pose pose_pitch(
        Translation<float> { 0.0F, 1.0F, 0.0F },
        Rotation<float>::identity()
    );
    const WorldLink::Pose pose_world = cast<WorldLink>(pose_pitch, static_tree, dynamic_tree);
    EXPECT_NEAR(pose_world.value.translation.x, 1.0, 1e-5);
    EXPECT_NEAR(pose_world.value.translation.y, 2.0, 1e-5);
    EXPECT_NEAR(pose_world.value.translation.z, 1.75, 1e-5);

    auto yaw_view = dynamic_tree.asView<TransformTree<GimbalYawLink, GimbalPitchLink>>();
    yaw_view.setTransform<BaseLink, GimbalYawLink>(
        Transform<double> { { 0.0, 0.0, 1.0 }, Rotation<double>::identity() }
    );
    EXPECT_NEAR((dynamic_tree.getTranslation<BaseLink, GimbalYawLink>().z), 1.0, 1e-12);

    const auto const_static_view = static_tree.asView<TransformTree<CameraLink>>();
    {
        const NoEigenMallocGuard no_malloc {};
        const auto se3_via_views =
            lookupSE3<CameraLink, GimbalPitchLink>(const_static_view, yaw_view);
        EXPECT_NEAR(se3_via_views.z(), 1.25, 1e-6);
    }

    dynamic_tree.setTransform<GimbalYawLink, GimbalPitchLink>(Transform<float> {
        { 0.0F, 100.0F, 0.0F },
        Rotation<float> { 0.0F, 1.000004F, 0.0F, 0.0F }
    });
    const auto rev_pitch_yaw = dynamic_tree.lookupTransform<GimbalPitchLink, GimbalYawLink>();
    EXPECT_NEAR(rev_pitch_yaw.translation.y, 100.0, 1e-4);
    EXPECT_NEAR(rev_pitch_yaw.rotation.norm(), 1.0, 1e-14);
}

TEST(TfTraitsTest, StatefulTrackableJointForEachModifiedAndDebugUnitAssert)
{
    TransformTree<RevoluteArmLink, BaseLink> tree;
    std::vector<int> visited;
    tree.forEachModified([&visited]<typename, typename>() { visited.push_back(1); });
    EXPECT_TRUE(visited.empty());

    tree.setState<BaseLink, RevoluteArmLink>(kPi * 0.5);
    tree.forEachModified([&visited]<typename, typename>() { visited.push_back(1); });
    EXPECT_EQ(visited.size(), 1U);

    const auto tf_arm = tree.getTransform<BaseLink, RevoluteArmLink>();
    EXPECT_NEAR(tf_arm.translation.x, 0.5, 1e-12);
    EXPECT_NEAR(tf_arm.rotation.w, std::cos(kPi * 0.25), 1e-12);
    EXPECT_NEAR(tf_arm.rotation.z, std::sin(kPi * 0.25), 1e-12);

    tree.clearModified();
    visited.clear();
    tree.forEachModified([&visited]<typename, typename>() { visited.push_back(1); });
    EXPECT_TRUE(visited.empty());

    const Rotation<double> unnorm { 2.0, 0.0, 0.0, 0.0 };
    EXPECT_NEAR(unnorm.norm(), 2.0, 1e-12);
    EXPECT_EQ(unnorm.normalized(), Rotation<double>::identity());

    const Rotation<double> huge { 1e200, 0.0, 0.0, 0.0 };
    EXPECT_EQ(huge.normalized(), Rotation<double>::identity());
    const Rotation<float> huge_f { 0.0F, 1e20F, 0.0F, 0.0F };
    EXPECT_NEAR(huge_f.normalized().x, 1.0F, 1e-6F);

    const Rotation<double> zero_q { 0.0, 0.0, 0.0, 0.0 };
    EXPECT_EQ(zero_q.normalized(), Rotation<double>::identity());
    const Rotation<double> nan_q { std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0, 0.0 };
    EXPECT_EQ(nan_q.normalized(), Rotation<double>::identity());
    const Rotation<double> inf_q { std::numeric_limits<double>::infinity(), 0.0, 0.0, 0.0 };
    EXPECT_EQ(inf_q.normalized(), Rotation<double>::identity());

#if !defined(NDEBUG) && !defined(MANIF_NO_DEBUG)
    const Transform<double> invalid_tf { { 0.0, 0.0, 0.0 }, unnorm };
    EXPECT_THROW((void)invalid_tf.toSE3(), manif::invalid_argument);
    EXPECT_THROW((void)(tree.cast<BaseLink>(BaseLink::Pose(invalid_tf))), manif::invalid_argument);
    tree.setTransform<WorldLink, BaseLink>(invalid_tf);
    EXPECT_THROW((void)(tree.lookupTransform<WorldLink, BaseLink>()), manif::invalid_argument);
    EXPECT_THROW((void)(tree.lookupSE3<WorldLink, BaseLink>()), manif::invalid_argument);
    EXPECT_THROW((void)(tree.cast<WorldLink>(BaseLink::Pose {})), manif::invalid_argument);
#endif
}

} // namespace
