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
#include <cmath>
#include <csignal>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>

// POSIX headers
#include <sys/wait.h>
#include <unistd.h>

// Eigen library
#include <Eigen/Core>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/msg/tf_traits.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/comm/tf.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/tf_traits.hpp"
#include "utils.hpp"

namespace tf_bb_test_links {
namespace tf = mar::tf;

struct WorldLink: tf::Link<WorldLink, double> {
    static constexpr std::string_view kName = "world";
};

struct BaseLink: tf::Link<BaseLink, double> {
    static constexpr std::string_view kName = "base_link";
};

struct ImuLink: tf::Link<ImuLink, double> {
    static constexpr std::string_view kName = "imu_link";
};

struct CameraLink: tf::Link<CameraLink, double> {
    static constexpr std::string_view kName = "camera_link";
};

struct GimbalLink: tf::Link<GimbalLink, double> {
    static constexpr std::string_view kName = "gimbal_link";
};

struct OpticalLink: tf::Link<OpticalLink, float> {
    static constexpr std::string_view kName = "optical_link";
};

struct DetachedLink: tf::Link<DetachedLink, double> {
    static constexpr std::string_view kName = "detached_link";
};
} // namespace tf_bb_test_links

namespace mar {
namespace tf {
    template<>
    struct Joint<tf_bb_test_links::BaseLink>:
        DynamicJoint<tf_bb_test_links::WorldLink, tf_bb_test_links::BaseLink> {
        using DynamicJoint::DynamicJoint;
    };

    template<>
    struct Joint<tf_bb_test_links::GimbalLink>:
        DynamicJoint<tf_bb_test_links::BaseLink, tf_bb_test_links::GimbalLink> {
        using DynamicJoint::DynamicJoint;
    };

    template<>
    struct Joint<tf_bb_test_links::ImuLink>:
        FixedJoint<tf_bb_test_links::BaseLink, tf_bb_test_links::ImuLink> {
        using FixedJoint::FixedJoint;
    };

    template<>
    struct Joint<tf_bb_test_links::CameraLink>:
        FixedJoint<tf_bb_test_links::GimbalLink, tf_bb_test_links::CameraLink> {
        using FixedJoint::FixedJoint;
    };

    template<>
    struct Joint<tf_bb_test_links::OpticalLink>:
        FixedJoint<tf_bb_test_links::CameraLink, tf_bb_test_links::OpticalLink> {
        using FixedJoint::FixedJoint;
    };
} // namespace tf
} // namespace mar

namespace {

using namespace mar::comm;
using namespace mar::tf;
using namespace tf_bb_test_links;
using mar::osal::Duration;
using mar::osal::MonotonicTimePoint;
using mar::osal::SHMOpenMode;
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

using FullStaticTf = StaticTransform<ImuLink, CameraLink, OpticalLink>;
using SubStaticTf = StaticTransform<CameraLink, OpticalLink>;
using FullDynamicTf = DynamicTransform<BaseLink, GimbalLink>;
using SubDynamicTf = DynamicTransform<GimbalLink>;

static_assert(StaticTransformCpt<FullStaticTf>);
static_assert(DynamicTransformCpt<FullDynamicTf>);
static_assert(SharedTransformCpt<FullStaticTf>);
static_assert(SharedTransformCpt<FullDynamicTf>);
static_assert(!SharedTransformCpt<FullStaticTf::Tree>);
static_assert(!TransformSourcesContainPathCpt<WorldLink, BaseLink>);

static_assert(!std::is_default_constructible_v<FullStaticTf>);
static_assert(!std::is_copy_constructible_v<FullStaticTf>);
static_assert(!std::is_copy_assignable_v<FullStaticTf>);
static_assert(std::is_nothrow_move_constructible_v<FullStaticTf>);
static_assert(std::is_nothrow_move_assignable_v<FullStaticTf>);

static_assert(!std::is_default_constructible_v<FullDynamicTf>);
static_assert(!std::is_copy_constructible_v<FullDynamicTf>);
static_assert(!std::is_copy_assignable_v<FullDynamicTf>);
static_assert(std::is_nothrow_move_constructible_v<FullDynamicTf>);
static_assert(std::is_nothrow_move_assignable_v<FullDynamicTf>);

template<typename T>
constexpr bool kHasSetTransform = requires(T& tf, const Transform<double>& val) {
    tf.template setTransform<BaseLink, ImuLink>(val);
};

template<typename T>
constexpr bool kHasReleaseWrite =
    requires(T& tf) { tf.template releaseWrite<BaseLink, ImuLink>(); };

static_assert(!kHasSetTransform<FullStaticTf>);
static_assert(!kHasReleaseWrite<FullStaticTf>);

template<typename StaticT, typename DynT>
constexpr bool kCanTryLookupCross =
    requires(MonotonicTimePoint now, StaticT&& s, DynT&& d) {
        tryLookupSE3<WorldLink, OpticalLink>(now, std::forward<StaticT>(s), std::forward<DynT>(d));
    };

static_assert(kCanTryLookupCross<const FullStaticTf&, FullDynamicTf&>);
static_assert(!kCanTryLookupCross<const FullStaticTf&, const FullDynamicTf&>);

template<typename TfT, typename FromT, typename ToT>
constexpr bool kCanMemberLookup = requires(const TfT& t) { t.template lookupSE3<FromT, ToT>(); };

template<typename DynT, typename FromT, typename ToT>
constexpr bool kCanMemberTryLookup =
    requires(DynT& t, MonotonicTimePoint now) { t.template tryLookupSE3<FromT, ToT>(now); };

static_assert(kCanMemberLookup<FullStaticTf, GimbalLink, OpticalLink>);
static_assert(!kCanMemberLookup<FullStaticTf, GimbalLink, DetachedLink>);
static_assert(kCanMemberTryLookup<FullDynamicTf, WorldLink, GimbalLink>);
static_assert(!kCanMemberTryLookup<FullDynamicTf, WorldLink, DetachedLink>);
static_assert(noexcept(std::declval<FullDynamicTf&>().tryLookupSE3<WorldLink, GimbalLink>(
    std::declval<MonotonicTimePoint>()
)));
static_assert(noexcept(tryLookupSE3<WorldLink, OpticalLink>(
    std::declval<MonotonicTimePoint>(),
    std::declval<const FullStaticTf&>(),
    std::declval<FullDynamicTf&>()
)));
static_assert(noexcept(tryCast<WorldLink>(
    std::declval<const OpticalLink::Pose&>(),
    std::declval<MonotonicTimePoint>(),
    std::declval<const FullStaticTf&>(),
    std::declval<FullDynamicTf&>()
)));

Rotation<double> rotZ(double rad) noexcept
{
    return Rotation<double> { std::cos(rad * 0.5), 0.0, 0.0, std::sin(rad * 0.5) };
}

TEST(TfTest, StaticTransformCreateAttachSubsetAndMoveStability)
{
    const std::string name = "tf_static/" + uniqueTestName("basic");

    const Transform<double> t_imu { { 0.1, 0.2, 0.3 }, Rotation<double>::identity() };
    const Transform<double> t_cam { { 0.5, 0.0, 0.2 }, rotZ(kPi * 0.5) };
    const Transform<float> t_opt { { 0.0F, 0.0F, 0.05F }, Rotation<float>::identity() };

    FullStaticTf::Tree init_tree {
        Joint<ImuLink>(t_imu),
        Joint<CameraLink>(t_cam),
        Joint<OpticalLink>(t_opt)
    };

    FullStaticTf owner(name, init_tree);
    EXPECT_TRUE(owner.isOwner());
    EXPECT_TRUE(owner.isSessionOk());
    EXPECT_FALSE(owner.hasParent());
    EXPECT_EQ(owner.getName(), name);
    EXPECT_EQ((owner.getCount<BaseLink, ImuLink>()), 1ULL);
    EXPECT_EQ((owner.getTransform<BaseLink, ImuLink>()), t_imu);
    EXPECT_EQ((owner.getTransform<GimbalLink, CameraLink>()), t_cam);
    EXPECT_EQ((owner.getTransform<CameraLink, OpticalLink>()), t_opt);

    SubStaticTf joiner(name, SHMOpenMode::OpenExisting);
    EXPECT_FALSE(joiner.isOwner());
    EXPECT_TRUE(joiner.isSessionOk());
    EXPECT_EQ((joiner.getTransform<GimbalLink, CameraLink>()), t_cam);
    EXPECT_EQ((joiner.getTransform<CameraLink, OpticalLink>()), t_opt);

    const auto se3_gimbal_opt = joiner.lookupSE3<GimbalLink, OpticalLink>();
    EXPECT_NEAR(se3_gimbal_opt.x(), 0.5, 1e-6);
    EXPECT_NEAR(se3_gimbal_opt.y(), 0.0, 1e-6);
    EXPECT_NEAR(se3_gimbal_opt.z(), 0.25, 1e-6);

    FullStaticTf moved_owner = std::move(owner);
    EXPECT_FALSE(owner.isSessionOk());
    EXPECT_EQ((owner.getCount<BaseLink, ImuLink>()), 0ULL);
    EXPECT_TRUE(moved_owner.isOwner());
    EXPECT_TRUE(moved_owner.isSessionOk());
    EXPECT_EQ((moved_owner.getCount<BaseLink, ImuLink>()), 1ULL);
    EXPECT_EQ((moved_owner.getTransform<GimbalLink, CameraLink>()), t_cam);

    FullStaticTf& self_ref = moved_owner;
    moved_owner = std::move(self_ref);
    EXPECT_TRUE(moved_owner.isSessionOk());
    EXPECT_EQ((moved_owner.getTransform<GimbalLink, CameraLink>()), t_cam);

    const std::string child_name = "tf_static_child/" + uniqueTestName("hier");
    SubStaticTf::Tree sub_init { Joint<CameraLink>(t_cam), Joint<OpticalLink>(t_opt) };
    EXPECT_THROW((FullStaticTf(name, std::string_view {}, init_tree)), std::invalid_argument);
    EXPECT_THROW((FullStaticTf(name, std::string_view {}, SHMOpenMode::OpenExisting)), std::invalid_argument);

    SubStaticTf child_owner(child_name, name, sub_init);
    EXPECT_TRUE(child_owner.hasParent());
    SubStaticTf child_joiner(child_name, name, SHMOpenMode::OpenExisting);
    EXPECT_TRUE(child_joiner.hasParent());
    EXPECT_EQ((child_joiner.getTransform<CameraLink, OpticalLink>()), t_opt);
    EXPECT_THROW(
        (SubStaticTf(child_name, "wrong/parent", SHMOpenMode::OpenExisting)),
        std::runtime_error
    );
}

TEST(TfTest, DynamicTransformSyncExpirationShortCircuitAndPerEdgeOfdLocks)
{
    const std::string name = "tf_dyn/" + uniqueTestName("sync_ttl");
    const MonotonicTimePoint t0 = MonotonicTimePoint::now();

    FullDynamicTf owner(name);
    FullDynamicTf peer(name, SHMOpenMode::OpenExisting);
    SubDynamicTf gimbal_peer(name, SHMOpenMode::OpenExisting);

    const Transform<double> t_base { { 3.0, 4.0, 0.0 }, rotZ(kPi * 0.5) };
    const Transform<double> t_gimbal { { 0.0, 0.0, 1.0 }, Rotation<double>::identity() };

    owner.setTransform<WorldLink, BaseLink>(
        t_base,
        t0,
        Duration::fromMilliseconds(100),
        t0
    );
    peer.setTransform<BaseLink, GimbalLink>(
        t_gimbal,
        t0 + Duration::fromMilliseconds(5),
        Duration::fromMilliseconds(30),
        t0
    );

    EXPECT_THROW(
        (peer.setTransform<WorldLink, BaseLink>(t_base, t0, Duration::max(), t0)),
        std::system_error
    );
    owner.releaseWrite<WorldLink, BaseLink>();
    peer.setTransform<WorldLink, BaseLink>(
        t_base,
        t0 + Duration::fromMilliseconds(2),
        Duration::fromMilliseconds(100),
        t0
    );
    peer.releaseWrite<WorldLink, BaseLink>();

    const MonotonicTimePoint t_fresh = t0 + Duration::fromMilliseconds(10);
    EXPECT_TRUE((owner.syncEdge<WorldLink, BaseLink>(t_fresh)));
    EXPECT_TRUE((owner.syncEdge<BaseLink, GimbalLink>(t_fresh)));
    EXPECT_TRUE((owner.syncEdge<BaseLink, GimbalLink>(t_fresh)));
    EXPECT_EQ((owner.getStamp<BaseLink, GimbalLink>()), t0 + Duration::fromMilliseconds(5));

    const auto tf_wg_fresh = owner.tryLookupTransform<WorldLink, GimbalLink>(t_fresh);
    ASSERT_TRUE(tf_wg_fresh.has_value());
    EXPECT_NEAR(tf_wg_fresh->translation.x, 3.0, 1e-12);
    EXPECT_NEAR(tf_wg_fresh->translation.y, 4.0, 1e-12);
    EXPECT_NEAR(tf_wg_fresh->translation.z, 1.0, 1e-12);

    const MonotonicTimePoint t_partial = t0 + Duration::fromMilliseconds(50);
    EXPECT_FALSE((owner.isEdgeExpired<WorldLink, BaseLink>(t_partial)));
    EXPECT_TRUE((owner.isEdgeExpired<BaseLink, GimbalLink>(t_partial)));
    EXPECT_FALSE((owner.syncEdge<BaseLink, GimbalLink>(t_partial)));
    EXPECT_FALSE((owner.tryLookupSE3<WorldLink, GimbalLink>(t_partial).has_value()));
    EXPECT_TRUE((owner.tryLookupSE3<WorldLink, BaseLink>(t_partial).has_value()));

    peer.releaseWrite<BaseLink, GimbalLink>();
    gimbal_peer.setTransform<BaseLink, GimbalLink>(
        Transform<double> { { 0.0, 0.0, 2.5 }, Rotation<double>::identity() }.toSE3(),
        t_partial,
        Duration::fromMilliseconds(100),
        t_partial
    );

    const auto tf_wg_refreshed =
        owner.tryLookupTransform<WorldLink, GimbalLink>(t_partial + Duration::fromMilliseconds(5));
    ASSERT_TRUE(tf_wg_refreshed.has_value());
    EXPECT_NEAR(tf_wg_refreshed->translation.z, 2.5, 1e-12);
}

TEST(TfTest, CrossTreeStaticDynamicTryLookupAndTryCast)
{
    const std::string static_name = "tf_cross_s/" + uniqueTestName("mix");
    const std::string dyn_name = "tf_cross_d/" + uniqueTestName("mix");
    const MonotonicTimePoint t0 = MonotonicTimePoint::now();

    FullStaticTf::Tree s_init {
        Joint<ImuLink>(Transform<double> { { 0.0, 0.0, 0.1 }, Rotation<double>::identity() }),
        Joint<CameraLink>(Transform<double> { { 0.5, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<OpticalLink>(Transform<float> { { 0.0F, 0.0F, 0.25F }, Rotation<float>::identity() })
    };
    const FullStaticTf static_tf(static_name, s_init);
    FullDynamicTf dynamic_tf(dyn_name);

    dynamic_tf.setTransform<WorldLink, BaseLink>(
        Translation<double> { 2.0, 1.0, 0.0 },
        rotZ(kPi * 0.5),
        t0,
        Duration::fromMilliseconds(50),
        t0
    );
    dynamic_tf.setTransform<BaseLink, GimbalLink>(
        Translation<double> { 1.0, 0.0, 0.5 },
        Rotation<double>::identity(),
        t0,
        Duration::fromMilliseconds(50),
        t0
    );

    const MonotonicTimePoint t_ok = t0 + Duration::fromMilliseconds(10);
    const OpticalLink::Pose pose_opt(
        Translation<float> { 1.0F, 0.0F, 0.0F },
        Rotation<float>::identity()
    );
    {
        const NoEigenMallocGuard no_malloc {};

        const auto se3_world_opt = tryLookupSE3<WorldLink, OpticalLink>(t_ok, static_tf, dynamic_tf);
        ASSERT_TRUE(se3_world_opt.has_value());
        EXPECT_NEAR(se3_world_opt->x(), 2.0, 1e-6);
        EXPECT_NEAR(se3_world_opt->y(), 2.5, 1e-6);
        EXPECT_NEAR(se3_world_opt->z(), 0.75, 1e-6);

        const auto pose_world = tryCast<WorldLink>(pose_opt, t_ok, static_tf, dynamic_tf);
        ASSERT_TRUE(pose_world.has_value());
        EXPECT_NEAR(pose_world->value.translation.x, 2.0, 1e-5);
        EXPECT_NEAR(pose_world->value.translation.y, 3.5, 1e-5);
        EXPECT_NEAR(pose_world->value.translation.z, 0.75, 1e-5);
        EXPECT_NEAR(pose_world->value.rotation.w, std::cos(kPi * 0.25), 1e-5);
        EXPECT_NEAR(pose_world->value.rotation.z, std::sin(kPi * 0.25), 1e-5);

        const OpticalLink::Pose bad_pose(
            Translation<float> { 0.0F, 0.0F, 0.0F },
            Rotation<float> { 2.0F, 0.0F, 0.0F, 0.0F }
        );
        EXPECT_FALSE((tryCast<OpticalLink>(bad_pose, t_ok, static_tf, dynamic_tf).has_value()));
        EXPECT_FALSE((tryCast<WorldLink>(bad_pose, t_ok, static_tf, dynamic_tf).has_value()));
    }

    dynamic_tf.setTransform<BaseLink, GimbalLink>(
        Transform<double> { { 0.0, 0.0, 0.0 }, Rotation<double> { 2.0, 0.0, 0.0, 0.0 } },
        t0,
        Duration::fromMilliseconds(50),
        t0
    );
    EXPECT_FALSE((tryLookupTransform<WorldLink, OpticalLink>(t_ok, static_tf, dynamic_tf).has_value()));
    EXPECT_FALSE((tryLookupSE3<WorldLink, OpticalLink>(t_ok, static_tf, dynamic_tf).has_value()));

    const MonotonicTimePoint t_late = t0 + Duration::fromMilliseconds(80);
    EXPECT_FALSE((tryLookupSE3<WorldLink, OpticalLink>(t_late, static_tf, dynamic_tf).has_value()));
    EXPECT_FALSE((tryCast<WorldLink>(pose_opt, t_late, static_tf, dynamic_tf).has_value()));

    const auto se3_static_only =
        tryLookupSE3<CameraLink, OpticalLink>(t_late, static_tf, dynamic_tf);
    ASSERT_TRUE(se3_static_only.has_value());
    EXPECT_NEAR(se3_static_only->z(), 0.25, 1e-6);
}

TEST(TfTest, HoistedUnitRotationValidationAcrossDynamicStaticAndLocalSources)
{
    const std::string dyn_name = "tf_hoist_d/" + uniqueTestName("val");
    const std::string static_name = "tf_hoist_s/" + uniqueTestName("val");
    const MonotonicTimePoint t0 = MonotonicTimePoint::now();

    FullDynamicTf writer(dyn_name);
    FullDynamicTf reader(dyn_name, SHMOpenMode::OpenExisting);

    const Transform<double> good_base { { 1.0, 2.0, 0.0 }, Rotation<double>::identity() };
    const Transform<double> good_gimbal { { 0.0, 0.0, 0.5 }, rotZ(kPi * 0.5) };
    const Transform<double> bad_gimbal { { 9.0, 9.0, 9.0 },
                                         Rotation<double> { 2.0, 0.0, 0.0, 0.0 } };

    writer.setTransform<WorldLink, BaseLink>(good_base, t0, Duration::fromSeconds(10), t0);
    writer.setTransform<BaseLink, GimbalLink>(good_gimbal, t0, Duration::fromSeconds(10), t0);

    const MonotonicTimePoint t1 = t0 + Duration::fromMilliseconds(5);
    ASSERT_TRUE((reader.syncEdge<WorldLink, BaseLink>(t1)));
    ASSERT_TRUE((reader.syncEdge<BaseLink, GimbalLink>(t1)));
    EXPECT_EQ((reader.getTransform<BaseLink, GimbalLink>()), good_gimbal);

    writer.setTransform<BaseLink, GimbalLink>(bad_gimbal, t1, Duration::fromSeconds(10), t1);
    EXPECT_FALSE((reader.syncEdge<BaseLink, GimbalLink>(t1)));
    EXPECT_EQ((reader.getTransform<BaseLink, GimbalLink>()), good_gimbal);
    EXPECT_FALSE((reader.syncEdge<BaseLink, GimbalLink>(t1)));
    EXPECT_FALSE((reader.tryLookupTransform<WorldLink, GimbalLink>(t1).has_value()));
    EXPECT_FALSE((reader.tryLookupSE3<WorldLink, GimbalLink>(t1).has_value()));

    const Transform<double> recovered_gimbal { { 0.0, 0.0, 1.5 }, Rotation<double>::identity() };
    writer.setTransform<BaseLink, GimbalLink>(recovered_gimbal, t1, Duration::fromSeconds(10), t1);
    EXPECT_TRUE((reader.syncEdge<BaseLink, GimbalLink>(t1)));
    const auto recovered = reader.tryLookupTransform<WorldLink, GimbalLink>(t1);
    ASSERT_TRUE(recovered.has_value());
    EXPECT_NEAR(recovered->translation.z, 1.5, 1e-12);

    const FullStaticTf::Tree bad_static_init {
        Joint<ImuLink>(
            Transform<double> { { 0.1, 0.0, 0.0 }, Rotation<double> { 0.0, 0.0, 0.0, 0.0 } }
        ),
        Joint<CameraLink>(Transform<double> { { 0.4, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<OpticalLink>(Transform<float> { { 0.0F, 0.0F, 0.2F }, Rotation<float>::identity() })
    };
    FullStaticTf static_owner(static_name, bad_static_init);
    const FullStaticTf static_joiner(static_name, SHMOpenMode::OpenExisting);

    EXPECT_FALSE((tryLookupTransform<BaseLink, ImuLink>(t1, static_owner).has_value()));
    EXPECT_FALSE((tryLookupTransform<BaseLink, ImuLink>(t1, static_joiner).has_value()));
    const auto valid_static_path =
        tryLookupTransform<GimbalLink, OpticalLink>(t1, static_joiner);
    ASSERT_TRUE(valid_static_path.has_value());
    EXPECT_NEAR(valid_static_path->translation.x, 0.4, 1e-6);
    EXPECT_NEAR(valid_static_path->translation.z, 0.2, 1e-6);

    FullStaticTf moved_static = std::move(static_owner);
    EXPECT_FALSE((tryLookupTransform<GimbalLink, OpticalLink>(t1, static_owner).has_value()));
    EXPECT_TRUE((tryLookupTransform<GimbalLink, OpticalLink>(t1, moved_static).has_value()));

    TransformTree<BaseLink, GimbalLink> local_dyn {
        Joint<BaseLink>(good_base),
        Joint<GimbalLink>(good_gimbal)
    };
    EXPECT_TRUE(
        (tryLookupTransform<WorldLink, OpticalLink>(t1, static_joiner, local_dyn).has_value())
    );
    local_dyn.setTransform<BaseLink, GimbalLink>(bad_gimbal);
    EXPECT_FALSE(
        (tryLookupTransform<WorldLink, OpticalLink>(t1, static_joiner, local_dyn).has_value())
    );
}

TEST(TfTest, CrossProcessConcurrentMultiEdgeWritersAndSigkillRecovery)
{
    const std::string dyn_name = "tf_ipc/" + uniqueTestName("fork_multi");
    const std::string static_name = "tf_ipc_s/" + uniqueTestName("fork_static");

    constexpr int kIters = 50;
    int start_base[2] { -1, -1 };
    int start_gimbal[2] { -1, -1 };
    int start_crash[2] { -1, -1 };
    int ready_crash[2] { -1, -1 };
    ASSERT_EQ(::pipe(start_base), 0);
    ASSERT_EQ(::pipe(start_gimbal), 0);
    ASSERT_EQ(::pipe(start_crash), 0);
    ASSERT_EQ(::pipe(ready_crash), 0);

    const pid_t pid_base = ::fork();
    ASSERT_GE(pid_base, 0);
    if (pid_base == 0)
    {
        try
        {
            (void)::close(start_base[1]);
            (void)::close(start_gimbal[0]);
            (void)::close(start_gimbal[1]);
            (void)::close(start_crash[0]);
            (void)::close(start_crash[1]);
            (void)::close(ready_crash[0]);
            (void)::close(ready_crash[1]);
            char go = 0;
            if (::read(start_base[0], &go, 1) != 1)
            {
                ::_exit(2);
            }
            (void)::close(start_base[0]);
            {
                FullDynamicTf writer(dyn_name, SHMOpenMode::OpenExisting);
                for (int i = 1; i <= kIters; ++i)
                {
                    writer.setTransform<WorldLink, BaseLink>(
                        Transform<double> { { static_cast<double>(i), 0.0, 0.0 },
                                            Rotation<double>::identity() }
                    );
                }
            }
            ::_exit(0);
        } catch (...)
        {
            ::_exit(1);
        }
    }

    const pid_t pid_gimbal = ::fork();
    ASSERT_GE(pid_gimbal, 0);
    if (pid_gimbal == 0)
    {
        try
        {
            (void)::close(start_base[0]);
            (void)::close(start_base[1]);
            (void)::close(start_gimbal[1]);
            (void)::close(start_crash[0]);
            (void)::close(start_crash[1]);
            (void)::close(ready_crash[0]);
            (void)::close(ready_crash[1]);
            char go = 0;
            if (::read(start_gimbal[0], &go, 1) != 1)
            {
                ::_exit(2);
            }
            (void)::close(start_gimbal[0]);
            {
                SubStaticTf static_sub(static_name, SHMOpenMode::OpenExisting);
                SubDynamicTf writer(dyn_name, SHMOpenMode::OpenExisting);
                if (std::abs(static_sub.getTranslation<GimbalLink, CameraLink>().x - 0.2) > 1e-9)
                {
                    ::_exit(3);
                }
                for (int i = 1; i <= kIters; ++i)
                {
                    writer.setTransform<BaseLink, GimbalLink>(
                        Transform<double> { { 0.0, static_cast<double>(i), 0.0 },
                                            Rotation<double>::identity() }
                    );
                }
            }
            ::_exit(0);
        } catch (...)
        {
            ::_exit(1);
        }
    }

    const pid_t pid_crash = ::fork();
    ASSERT_GE(pid_crash, 0);
    if (pid_crash == 0)
    {
        try
        {
            (void)::close(start_base[0]);
            (void)::close(start_base[1]);
            (void)::close(start_gimbal[0]);
            (void)::close(start_gimbal[1]);
            (void)::close(start_crash[1]);
            (void)::close(ready_crash[0]);
            char go = 0;
            if (::read(start_crash[0], &go, 1) != 1)
            {
                ::_exit(2);
            }
            (void)::close(start_crash[0]);
            SubDynamicTf writer(dyn_name, SHMOpenMode::OpenExisting);
            writer.setTransform<BaseLink, GimbalLink>(
                Transform<double> { { 0.0, 77.0, 0.0 }, Rotation<double>::identity() }
            );
            const char ready = 'R';
            if (::write(ready_crash[1], &ready, 1) != 1)
            {
                ::_exit(3);
            }
            (void)::close(ready_crash[1]);
            for (;;)
            {
                ::pause();
            }
        } catch (...)
        {
            ::_exit(1);
        }
    }

    (void)::close(start_base[0]);
    (void)::close(start_gimbal[0]);
    (void)::close(start_crash[0]);
    (void)::close(ready_crash[1]);

    FullStaticTf::Tree s_init {
        Joint<ImuLink>(Transform<double> { { 0.1, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<CameraLink>(Transform<double> { { 0.2, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<OpticalLink>(Transform<float> { { 0.0F, 0.0F, 0.3F }, Rotation<float>::identity() })
    };
    FullStaticTf static_owner(static_name, s_init);
    FullDynamicTf dyn_owner(dyn_name);

    const char go = 'G';
    ASSERT_EQ(::write(start_base[1], &go, 1), 1);
    ASSERT_EQ(::write(start_gimbal[1], &go, 1), 1);
    (void)::close(start_base[1]);
    (void)::close(start_gimbal[1]);

    int status_base = 0;
    int status_gimbal = 0;
    ASSERT_EQ(::waitpid(pid_base, &status_base, 0), pid_base);
    ASSERT_EQ(::waitpid(pid_gimbal, &status_gimbal, 0), pid_gimbal);
    ASSERT_TRUE(WIFEXITED(status_base) && WEXITSTATUS(status_base) == 0);
    ASSERT_TRUE(WIFEXITED(status_gimbal) && WEXITSTATUS(status_gimbal) == 0);

    EXPECT_EQ((dyn_owner.getCount<WorldLink, BaseLink>()), static_cast<std::uint64_t>(kIters + 1));
    EXPECT_EQ((dyn_owner.getCount<BaseLink, GimbalLink>()), static_cast<std::uint64_t>(kIters + 1));

    const auto se3_all =
        tryLookupSE3<WorldLink, OpticalLink>(MonotonicTimePoint::now(), static_owner, dyn_owner);
    ASSERT_TRUE(se3_all.has_value());
    EXPECT_NEAR(se3_all->x(), 50.2, 1e-6);
    EXPECT_NEAR(se3_all->y(), 50.0, 1e-6);
    EXPECT_NEAR(se3_all->z(), 0.3, 1e-6);

    ASSERT_EQ(::write(start_crash[1], &go, 1), 1);
    (void)::close(start_crash[1]);
    char sig = 0;
    ASSERT_EQ(::read(ready_crash[0], &sig, 1), 1);
    (void)::close(ready_crash[0]);
    ASSERT_EQ(sig, 'R');

    ASSERT_TRUE((dyn_owner.syncEdge<BaseLink, GimbalLink>()));
    EXPECT_NEAR((dyn_owner.getTranslation<BaseLink, GimbalLink>().y), 77.0, 1e-12);
    EXPECT_THROW(
        (dyn_owner.setTransform<BaseLink, GimbalLink>(Transform<double>::identity())),
        std::system_error
    );

    ASSERT_EQ(::kill(pid_crash, SIGKILL), 0);
    int crash_status = 0;
    ASSERT_EQ(::waitpid(pid_crash, &crash_status, 0), pid_crash);
    ASSERT_TRUE(WIFSIGNALED(crash_status));

    EXPECT_TRUE(dyn_owner.isSessionOk());
    dyn_owner.setTransform<BaseLink, GimbalLink>(
        Transform<double> { { 0.0, 88.0, 0.0 }, Rotation<double>::identity() }
    );
    EXPECT_NEAR((dyn_owner.getTranslation<BaseLink, GimbalLink>().y), 88.0, 1e-12);
}

TEST(TfTest, CrossProcessOwnerSigkillRecovery)
{
    const std::string recover_name = "tf_ipc_rec/" + uniqueTestName("owner_kill");
    int owner_ready[2] { -1, -1 };
    ASSERT_EQ(::pipe(owner_ready), 0);
    const pid_t pid_owner = ::fork();
    ASSERT_GE(pid_owner, 0);
    if (pid_owner == 0)
    {
        try
        {
            (void)::close(owner_ready[0]);
            FullDynamicTf doomed_owner(recover_name);
            const char r = 'O';
            if (::write(owner_ready[1], &r, 1) != 1)
            {
                ::_exit(1);
            }
            (void)::close(owner_ready[1]);
            for (;;)
            {
                ::pause();
            }
        } catch (...)
        {
            ::_exit(1);
        }
    }
    (void)::close(owner_ready[1]);
    char osig = 0;
    ASSERT_EQ(::read(owner_ready[0], &osig, 1), 1);
    (void)::close(owner_ready[0]);
    ASSERT_EQ(osig, 'O');

    FullDynamicTf observer(recover_name, SHMOpenMode::OpenExisting);
    EXPECT_TRUE(observer.isSessionOk());
    ASSERT_EQ(::kill(pid_owner, SIGKILL), 0);
    int owner_status = 0;
    ASSERT_EQ(::waitpid(pid_owner, &owner_status, 0), pid_owner);
    ASSERT_TRUE(WIFSIGNALED(owner_status));
    EXPECT_FALSE(observer.isSessionOk());

    FullDynamicTf recovered(recover_name, Duration::max(), SHMOpenMode::CreateOrRecover);
    EXPECT_TRUE(recovered.isOwner());
    EXPECT_TRUE(recovered.isSessionOk());

    /* Exercise BaseTransform move assignment (non-self and self) */
    FullDynamicTf moved_target("tf_ipc_rec/" + uniqueTestName("move_target"));
    EXPECT_TRUE(moved_target.isSessionOk());
    moved_target = std::move(recovered);
    EXPECT_TRUE(moved_target.isOwner());
    EXPECT_TRUE(moved_target.isSessionOk());
    EXPECT_FALSE(recovered.isSessionOk());

    FullDynamicTf& self_ref = moved_target;
    moved_target = std::move(self_ref);
    EXPECT_TRUE(moved_target.isSessionOk());
}

TEST(TfTest, LazyClockOverloadsAndSingleClockDefaultPublish)
{
    const std::string dyn_name = "tf_lazy_d/" + uniqueTestName("clock");
    const std::string static_name = "tf_lazy_s/" + uniqueTestName("clock");

    const FullStaticTf::Tree static_init {
        Joint<ImuLink>(Transform<double> { { 0.1, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<CameraLink>(Transform<double> { { 0.2, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<OpticalLink>(Transform<float> { { 0.0F, 0.0F, 0.3F }, Rotation<float>::identity() })
    };
    const FullStaticTf static_tf(static_name, static_init);
    FullDynamicTf writer(dyn_name);
    FullDynamicTf reader(dyn_name, SHMOpenMode::OpenExisting);
    mar::Blackboard inspect(dyn_name, SHMOpenMode::OpenExisting);

    const Transform<double> t_base { { 1.5, -0.5, 0.0 }, Rotation<double>::identity() };
    writer.setTransform<WorldLink, BaseLink>(t_base);
    writer.setTransform<BaseLink, GimbalLink>(
        Translation<double> { 0.0, 0.0, 0.5 },
        Rotation<double>::identity(),
        Duration::fromSeconds(30)
    );

    const auto base_slot = inspect.resolve<StampedTransform<double>>("world->base_link");
    const auto base_snap = base_slot.readWithMeta();
    ASSERT_TRUE(base_snap.has_value());
    EXPECT_EQ(base_snap->value.stamp_ns, base_snap->timestamp_ns);
    EXPECT_EQ(base_snap->expiration_ns, Duration::max().nanoseconds());

    const auto gimbal_slot = inspect.resolve<StampedTransform<double>>("base_link->gimbal_link");
    const auto gimbal_snap = gimbal_slot.readWithMeta();
    ASSERT_TRUE(gimbal_snap.has_value());
    EXPECT_EQ(gimbal_snap->value.stamp_ns, gimbal_snap->timestamp_ns);
    EXPECT_EQ(gimbal_snap->expiration_ns, Duration::fromSeconds(30).nanoseconds());

    EXPECT_FALSE((reader.isEdgeExpired<WorldLink, BaseLink>()));
    EXPECT_FALSE((reader.isEdgeExpired<BaseLink, GimbalLink>()));
    EXPECT_TRUE((reader.syncEdge<WorldLink, BaseLink>()));
    EXPECT_TRUE(reader.syncAll());

    const auto local_tf = reader.tryLookupTransform<WorldLink, GimbalLink>();
    ASSERT_TRUE(local_tf.has_value());
    EXPECT_NEAR(local_tf->translation.x, 1.5, 1e-12);
    EXPECT_NEAR(local_tf->translation.z, 0.5, 1e-12);

    const auto local_se3 = reader.tryLookupSE3<WorldLink, GimbalLink>();
    ASSERT_TRUE(local_se3.has_value());
    EXPECT_NEAR(local_se3->x(), 1.5, 1e-12);

    const GimbalLink::Pose gimbal_pose(
        Translation<double> { 0.0, 1.0, 0.0 },
        Rotation<double>::identity()
    );
    const auto world_pose = reader.tryCast<WorldLink>(gimbal_pose);
    ASSERT_TRUE(world_pose.has_value());
    EXPECT_NEAR(world_pose->value.translation.y, 0.5, 1e-12);

    const auto cross_tf = tryLookupTransform<WorldLink, OpticalLink>(static_tf, reader);
    ASSERT_TRUE(cross_tf.has_value());
    EXPECT_NEAR(cross_tf->translation.x, 1.7, 1e-6);
    EXPECT_NEAR(cross_tf->translation.z, 0.8, 1e-6);

    const auto cross_se3 = tryLookupSE3<WorldLink, OpticalLink>(static_tf, reader);
    ASSERT_TRUE(cross_se3.has_value());
    EXPECT_NEAR(cross_se3->x(), 1.7, 1e-6);

    const OpticalLink::Pose opt_pose(
        Translation<float> { 0.0F, 0.0F, 0.2F },
        Rotation<float>::identity()
    );
    const auto cast_world = tryCast<WorldLink>(opt_pose, static_tf, reader);
    ASSERT_TRUE(cast_world.has_value());
    EXPECT_NEAR(cast_world->value.translation.z, 1.0, 1e-6);

    writer.setTransform<BaseLink, GimbalLink>(
        Transform<double>::identity().toSE3(),
        Duration::zero()
    );
    EXPECT_TRUE((reader.isEdgeExpired<BaseLink, GimbalLink>()));
    EXPECT_FALSE((reader.syncEdge<BaseLink, GimbalLink>()));
    EXPECT_FALSE(reader.syncAll());
    EXPECT_FALSE(reader.syncAll(MonotonicTimePoint::now()));
    EXPECT_FALSE((tryLookupTransform<WorldLink, OpticalLink>(static_tf, reader).has_value()));
    EXPECT_FALSE((tryLookupSE3<WorldLink, OpticalLink>(static_tf, reader).has_value()));
}

TEST(TfTest, SameFrameCastCachedClockReuseMovedSyncAndCorruptedStaticPull)
{
    const std::string dyn_name = "tf_edge_d/" + uniqueTestName("cov");
    const std::string static_name = "tf_edge_s/" + uniqueTestName("cov");

    const FullStaticTf::Tree static_init {
        Joint<ImuLink>(Transform<double>::identity()),
        Joint<CameraLink>(Transform<double>::identity()),
        Joint<OpticalLink>(Transform<float>::identity())
    };
    const FullStaticTf static_tf(static_name, static_init);

    FullDynamicTf writer(dyn_name);
    FullDynamicTf reader(dyn_name, SHMOpenMode::OpenExisting);

    writer.setTransform<WorldLink, BaseLink>(
        Transform<double> { { 1.0, 0.0, 0.0 }, Rotation<double>::identity() },
        Duration::fromSeconds(30)
    );
    writer.setTransform<BaseLink, GimbalLink>(
        Transform<double> { { 0.0, 2.0, 0.0 }, Rotation<double>::identity() },
        Duration::fromSeconds(30)
    );
    const auto both_tf = reader.tryLookupTransform<WorldLink, GimbalLink>();
    ASSERT_TRUE(both_tf.has_value());
    EXPECT_NEAR(both_tf->translation.x, 1.0, 1e-12);
    EXPECT_NEAR(both_tf->translation.y, 2.0, 1e-12);

    const WorldLink::Pose valid_pose(
        Translation<double> { 3.0, 4.0, 5.0 },
        Rotation<double>::identity()
    );
    const auto same_ok = tryCast<WorldLink>(valid_pose, static_tf, reader);
    ASSERT_TRUE(same_ok.has_value());
    EXPECT_NEAR(same_ok->value.translation.x, 3.0, 1e-12);

    const WorldLink::Pose bad_pose(
        Translation<double> { 3.0, 4.0, 5.0 },
        Rotation<double> { 2.0, 0.0, 0.0, 0.0 }
    );
    EXPECT_FALSE(tryCast<WorldLink>(bad_pose, static_tf, reader).has_value());

    FullDynamicTf moved(std::move(reader));
    EXPECT_TRUE(moved.isSessionOk());
    EXPECT_FALSE((reader.syncEdge<WorldLink, BaseLink>()));

    const std::string expired_static_name = "tf_exp_s/" + uniqueTestName("cov");
    mar::Blackboard bb(expired_static_name);
    bb.add(
        "base_link->imu_link",
        StampedTransform<double> { Transform<double>::identity(), 0 },
        Duration::zero()
    );
    bb.add(
        "gimbal_link->camera_link",
        StampedTransform<double> { Transform<double>::identity(), 0 },
        Duration::zero()
    );
    bb.add(
        "camera_link->optical_link",
        StampedTransform<float> { Transform<float>::identity(), 0 },
        Duration::zero()
    );
    bb.create(SHMOpenMode::CreateOrRecover);
    EXPECT_THROW((FullStaticTf(expired_static_name, SHMOpenMode::OpenExisting)), std::runtime_error);
}

TEST(SharedTransformTest, ForEachEdgeAndTransformBatchSerializationRoundTrip)
{
    const std::string static_name = "tf_s/" + uniqueTestName("fbs_batch");
    const std::string dyn_name = "tf_d/" + uniqueTestName("fbs_batch");

    FullStaticTf::Tree static_tree {
        Joint<ImuLink>(Transform<double> { { 0.1, 0.2, 0.3 }, Rotation<double>::identity() }),
        Joint<CameraLink>(Transform<double> { { 0.4, 0.5, 0.6 }, Rotation<double>::identity() }),
        Joint<OpticalLink>(Transform<float> { { 0.0F, 0.0F, 1.0F }, Rotation<float>::identity() }),
    };
    FullStaticTf static_tf(static_name, static_tree);

    FullDynamicTf dyn_tf(dyn_name);
    dyn_tf.setTransform<WorldLink, BaseLink>(
        Transform<double> { { 1.5, -2.5, 0.5 }, Rotation<double>::identity() },
        Duration::fromSeconds(30)
    );
    dyn_tf.setTransform<BaseLink, GimbalLink>(
        Transform<double> { { 0.0, 0.0, 0.75 }, Rotation<double>::identity() },
        Duration::fromSeconds(30)
    );

    std::size_t visited = 0U;
    static_tf.forEachEdge([&](const mar::tf::TransformEdgeSnapshot& snap) {
        EXPECT_TRUE(snap.is_static);
        EXPECT_TRUE(snap.valid);
        EXPECT_GT(snap.stamp_ns, 0LL);
        ++visited;
    });
    EXPECT_EQ(visited, 3U);

    const auto batch = mar::tf::packTransformBatch<mar::msg::TransformBatchT>(
        987'654'321ULL,
        42U,
        static_tf,
        dyn_tf
    );
    ASSERT_NE(batch.header, nullptr);
    EXPECT_EQ(batch.header->timestamp_ns(), 987'654'321ULL);
    EXPECT_EQ(batch.header->seq(), 42U);
    ASSERT_EQ(batch.edges.size(), 5U);
    EXPECT_EQ(batch.edges[0]->parent_frame, "base_link");
    EXPECT_EQ(batch.edges[0]->child_frame, "imu_link");
    EXPECT_TRUE(batch.edges[0]->is_static);
    EXPECT_EQ(batch.edges[3]->parent_frame, "world");
    EXPECT_EQ(batch.edges[3]->child_frame, "base_link");
    EXPECT_FALSE(batch.edges[3]->is_static);

    const std::string topic = "tf/" + uniqueTestName("batch_topic");
    mar::comm::ipc::Publisher<mar::msg::TransformBatchT> pub(topic, 4096U, 4U);
    mar::comm::ipc::Subscriber<mar::msg::TransformBatchT> sub(topic);
    ASSERT_TRUE(pub.publish(batch));

    auto rh = sub.tryBorrow();
    ASSERT_TRUE(rh.has_value());
    const std::byte* const payload = rh->getData();
    ASSERT_NE(payload, nullptr);
    ASSERT_GE(rh->getSize(), 8U);
    EXPECT_TRUE(flatbuffers::BufferHasIdentifier(payload, "MTFD"));
    const mar::msg::TransformBatch* view =
        mar::comm::Serializer<mar::msg::TransformBatchT>::tryView(*rh);
    ASSERT_NE(view, nullptr);
    ASSERT_NE(view->header(), nullptr);
    EXPECT_EQ(view->header()->seq(), 42U);
    ASSERT_NE(view->edges(), nullptr);
    ASSERT_EQ(view->edges()->size(), 5U);
    EXPECT_EQ(view->edges()->Get(3)->parent_frame()->string_view(), "world");
    EXPECT_DOUBLE_EQ(view->edges()->Get(3)->translation()->x(), 1.5);
    EXPECT_DOUBLE_EQ(view->edges()->Get(3)->rotation()->w(), 1.0);
}

} // namespace
