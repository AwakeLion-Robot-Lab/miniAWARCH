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
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>

// POSIX headers
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/tf.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/tf_traits.hpp"
#include "utils.hpp"

namespace tf_bb_test_links {
namespace utils = miniawarch::utils;

struct WorldLink: utils::Link<WorldLink, double> {
    static constexpr std::string_view kName = "world";
};

struct BaseLink: utils::Link<BaseLink, double> {
    static constexpr std::string_view kName = "base_link";
};

struct ImuLink: utils::Link<ImuLink, double> {
    static constexpr std::string_view kName = "imu_link";
};

struct CameraLink: utils::Link<CameraLink, double> {
    static constexpr std::string_view kName = "camera_link";
};

struct GimbalLink: utils::Link<GimbalLink, double> {
    static constexpr std::string_view kName = "gimbal_link";
};

struct OpticalLink: utils::Link<OpticalLink, float> {
    static constexpr std::string_view kName = "optical_link";
};

struct DetachedLink: utils::Link<DetachedLink, double> {
    static constexpr std::string_view kName = "detached_link";
};
} // namespace tf_bb_test_links

namespace miniawarch {
namespace utils {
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
} // namespace utils
} // namespace miniawarch

namespace {

using namespace miniawarch::comm;
using namespace miniawarch::utils;
using namespace tf_bb_test_links;
using miniawarch::osal::Duration;
using miniawarch::osal::MonotonicTimePoint;
using miniawarch::osal::SHMOpenMode;
using miniawarch::test::uniqueTestName;

constexpr double kPi = 3.14159265358979323846;

using FullStaticTf = StaticTransform<ImuLink, CameraLink, OpticalLink>;
using SubStaticTf = StaticTransform<CameraLink, OpticalLink>;
using FullDynamicTf = DynamicTransform<BaseLink, GimbalLink>;
using SubDynamicTf = DynamicTransform<GimbalLink>;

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
    const auto se3_world_opt = tryLookupSE3<WorldLink, OpticalLink>(t_ok, static_tf, dynamic_tf);
    ASSERT_TRUE(se3_world_opt.has_value());
    EXPECT_NEAR(se3_world_opt->x(), 2.0, 1e-6);
    EXPECT_NEAR(se3_world_opt->y(), 2.5, 1e-6);
    EXPECT_NEAR(se3_world_opt->z(), 0.75, 1e-6);

    const OpticalLink::Pose pose_opt(
        Translation<float> { 1.0F, 0.0F, 0.0F },
        Rotation<float>::identity()
    );
    const auto pose_world = tryCast<WorldLink>(pose_opt, t_ok, static_tf, dynamic_tf);
    ASSERT_TRUE(pose_world.has_value());
    EXPECT_NEAR(pose_world->value.translation.x, 2.0, 1e-5);
    EXPECT_NEAR(pose_world->value.translation.y, 3.5, 1e-5);
    EXPECT_NEAR(pose_world->value.translation.z, 0.75, 1e-5);
    EXPECT_NEAR(pose_world->value.rotation.w, std::cos(kPi * 0.25), 1e-5);
    EXPECT_NEAR(pose_world->value.rotation.z, std::sin(kPi * 0.25), 1e-5);

    const MonotonicTimePoint t_late = t0 + Duration::fromMilliseconds(80);
    EXPECT_FALSE((tryLookupSE3<WorldLink, OpticalLink>(t_late, static_tf, dynamic_tf).has_value()));
    EXPECT_FALSE((tryCast<WorldLink>(pose_opt, t_late, static_tf, dynamic_tf).has_value()));

    const auto se3_static_only =
        tryLookupSE3<CameraLink, OpticalLink>(t_late, static_tf, dynamic_tf);
    ASSERT_TRUE(se3_static_only.has_value());
    EXPECT_NEAR(se3_static_only->z(), 0.25, 1e-6);
}

TEST(TfTest, CrossProcessConcurrentMultiEdgeWritersAndSigkillRecovery)
{
    const std::string dyn_name = "tf_ipc/" + uniqueTestName("fork_multi");
    const std::string static_name = "tf_ipc_s/" + uniqueTestName("fork_static");

    FullStaticTf::Tree s_init {
        Joint<ImuLink>(Transform<double> { { 0.1, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<CameraLink>(Transform<double> { { 0.2, 0.0, 0.0 }, Rotation<double>::identity() }),
        Joint<OpticalLink>(Transform<float> { { 0.0F, 0.0F, 0.3F }, Rotation<float>::identity() })
    };
    FullStaticTf static_owner(static_name, s_init);
    FullDynamicTf dyn_owner(dyn_name);

    constexpr int kIters = 50;
    const pid_t pid_base = ::fork();
    ASSERT_GE(pid_base, 0);
    if (pid_base == 0)
    {
        try
        {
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
            {
                SubStaticTf static_sub(static_name, SHMOpenMode::OpenExisting);
                SubDynamicTf writer(dyn_name, SHMOpenMode::OpenExisting);
                if (std::abs(static_sub.getTranslation<GimbalLink, CameraLink>().x - 0.2) > 1e-9)
                {
                    ::_exit(2);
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

    int ready_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);
    const pid_t pid_crash = ::fork();
    ASSERT_GE(pid_crash, 0);
    if (pid_crash == 0)
    {
        try
        {
            (void)::close(ready_pipe[0]);
            SubDynamicTf writer(dyn_name, SHMOpenMode::OpenExisting);
            writer.setTransform<BaseLink, GimbalLink>(
                Transform<double> { { 0.0, 77.0, 0.0 }, Rotation<double>::identity() }
            );
            const char ready = 'R';
            if (::write(ready_pipe[1], &ready, 1) != 1)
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

} // namespace
