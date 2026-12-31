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
#include <filesystem>
#include <fstream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <sys/wait.h>
#include <unistd.h>

// Eigen library
#include <Eigen/Geometry>

// GoogleTest library
#include <gtest/gtest.h>

// Generated URDF TF header
#include "generic_kinematics_tf_generated.hpp"

// miniAWARCH library
#include "miniawarch/comm/msg/tf_traits.hpp"
#include "utils.hpp"

namespace {

constexpr std::string_view kFixturePath = "test/urdf/generic_kinematics.urdf";

Eigen::Isometry3d toEigenOrigin(const mar::urdf::Pose& pose)
{
    Eigen::Isometry3d iso = Eigen::Isometry3d::Identity();
    iso.translation() = Eigen::Vector3d(pose.position.x, pose.position.y, pose.position.z);
    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    pose.rotation.getQuaternion(qx, qy, qz, qw);
    iso.linear() = Eigen::Quaterniond(qw, qx, qy, qz).normalized().toRotationMatrix();
    return iso;
}

Eigen::Isometry3d toEigenTransform(const mar::tf::Transform<double>& tf_val)
{
    return tf_val.toIsometry();
}

void expectIsometryNear(
    const Eigen::Isometry3d& actual,
    const Eigen::Isometry3d& expected,
    double tol = 1e-12
)
{
    EXPECT_NEAR((actual.translation() - expected.translation()).norm(), 0.0, tol);
    EXPECT_NEAR((actual.linear() - expected.linear()).norm(), 0.0, tol);
}

struct ScopedNoEigenMalloc {
    ScopedNoEigenMalloc() noexcept
    {
#if defined(EIGEN_RUNTIME_NO_MALLOC)
        Eigen::internal::set_is_malloc_allowed(false);
#endif
    }

    ~ScopedNoEigenMalloc() noexcept
    {
#if defined(EIGEN_RUNTIME_NO_MALLOC)
        Eigen::internal::set_is_malloc_allowed(true);
#endif
    }
};

struct ScopedTempDir {
    std::filesystem::path path {};

    explicit ScopedTempDir(std::filesystem::path dir): path(std::move(dir))
    {
        std::filesystem::create_directories(path);
    }

    ~ScopedTempDir() noexcept
    {
        std::error_code ec;
        std::filesystem::remove_all(path, ec);
        if (path.has_parent_path())
        {
            std::filesystem::remove(path.parent_path(), ec);
        }
    }
};

struct ProcessResult {
    int exit_code { -1 };
    std::string stderr_text {};
};

ProcessResult runProcess(const std::string& bin, const std::vector<std::string>& args)
{
    int err_pipe[2] { -1, -1 };
    if (::pipe(err_pipe) != 0)
    {
        return {};
    }

    std::vector<char*> argv;
    argv.reserve(args.size() + 2U);
    argv.push_back(const_cast<char*>(bin.c_str()));
    for (const std::string& arg: args)
    {
        argv.push_back(const_cast<char*>(arg.c_str()));
    }
    argv.push_back(nullptr);

    const pid_t pid = ::fork();
    if (pid < 0)
    {
        ::close(err_pipe[0]);
        ::close(err_pipe[1]);
        return {};
    }
    if (pid == 0)
    {
        ::close(err_pipe[0]);
        const int devnull = ::open("/dev/null", O_WRONLY);
        if (devnull >= 0)
        {
            (void)::dup2(devnull, STDOUT_FILENO);
            ::close(devnull);
        }
        (void)::dup2(err_pipe[1], STDERR_FILENO);
        ::close(err_pipe[1]);
        ::execv(bin.c_str(), argv.data());
        ::_exit(127);
    }

    ::close(err_pipe[1]);
    ProcessResult result {};
    char buf[256];
    for (;;)
    {
        const ssize_t n = ::read(err_pipe[0], buf, sizeof(buf));
        if (n > 0)
        {
            result.stderr_text.append(buf, static_cast<std::size_t>(n));
        }
        else if (n < 0 && errno == EINTR)
        {
            continue;
        }
        else
        {
            break;
        }
    }
    ::close(err_pipe[0]);

    int status = 0;
    while (::waitpid(pid, &status, 0) < 0)
    {
        if (errno != EINTR)
        {
            return result;
        }
    }
    result.exit_code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
    return result;
}

int runProcessQuiet(const std::string& bin, const std::vector<std::string>& args)
{
    return runProcess(bin, args).exit_code;
}

TEST(UrdfTfTest, GeneratedTopologyAndSharedMemoryEndToEnd)
{
    using namespace generic_kinematics_tf;

    static_assert(std::is_same_v<RootLink, WorldFrame>);
    static_assert(mar::tf::FixedJointCpt<WorldFrame, ChassisFrame>);
    static_assert(mar::tf::DynamicJointCpt<ChassisFrame, TurretFrame>);
    static_assert(mar::tf::DynamicJointCpt<TurretFrame, ArmFrame>);
    static_assert(mar::tf::DynamicJointCpt<ArmFrame, SliderFrame>);
    static_assert(mar::tf::FixedJointCpt<SliderFrame, SensorFrame>);

    const mar::urdf::Model model = mar::urdf::Model::fromFile(kFixturePath);
    const StaticTree static_tree =
        mar::tf::makeStaticTreeFromURDF<ChassisFrame, SensorFrame>(model);
    const auto static_tf =
        StaticTf::fromURDF("urdf_tf_static/" + mar::test::uniqueTestName("s"), model);
    DynamicTf dynamic_tf("urdf_tf_dyn/" + mar::test::uniqueTestName("d"));

    const auto turret_kin = mar::urdf::extractJointKinematics<TurretFrame>(model);
    const auto arm_kin = mar::urdf::extractJointKinematics<ArmFrame>(model);
    const auto slider_kin = mar::urdf::extractJointKinematics<SliderFrame>(model);

    EXPECT_FALSE(turret_kin.has_limits);
    EXPECT_TRUE(turret_kin.isWithinLimits(100.0));
    EXPECT_FALSE(turret_kin.isWithinLimits(std::numeric_limits<double>::quiet_NaN()));

    EXPECT_TRUE(arm_kin.has_limits);
    EXPECT_TRUE(arm_kin.isWithinLimits(-1.2));
    EXPECT_TRUE(arm_kin.isWithinLimits(0.75));
    EXPECT_FALSE(arm_kin.isWithinLimits(1.25));

    EXPECT_TRUE(slider_kin.has_limits);
    EXPECT_TRUE(slider_kin.isWithinLimits(0.0));
    EXPECT_TRUE(slider_kin.isWithinLimits(0.35));
    EXPECT_FALSE(slider_kin.isWithinLimits(-0.01));
    EXPECT_FALSE(slider_kin.isWithinLimits(0.51));

    const double q_turret = 0.85;
    const double q_arm = -0.45;
    const double q_slider = 0.32;

    const auto t0 = mar::osal::MonotonicTimePoint::now();
    const auto ttl = mar::osal::Duration::fromSeconds(5);
    const auto query_time = t0 + mar::osal::Duration::fromMilliseconds(1);

    std::optional<mar::tf::Transform<double>> actual_tf;
    std::optional<manif::SE3<double>> actual_se3;
    {
        const ScopedNoEigenMalloc no_malloc;
        dynamic_tf
            .setTransform<ChassisFrame, TurretFrame>(turret_kin.evaluate(q_turret), t0, ttl, t0);
        dynamic_tf.setTransform<TurretFrame, ArmFrame>(arm_kin.evaluate(q_arm), t0, ttl, t0);
        dynamic_tf.setTransform<ArmFrame, SliderFrame>(slider_kin.evaluate(q_slider), t0, ttl, t0);
        actual_tf =
            mar::tf::tryLookupTransform<WorldFrame, SensorFrame>(query_time, static_tf, dynamic_tf);
        actual_se3 =
            mar::tf::tryLookupSE3<WorldFrame, SensorFrame>(query_time, static_tf, dynamic_tf);
    }
    ASSERT_TRUE(actual_tf.has_value());
    ASSERT_TRUE(actual_se3.has_value());

    const Eigen::Isometry3d expected_world_chassis =
        toEigenOrigin(model.getJoint("world_to_chassis")->parent_to_joint_origin_transform);
    const Eigen::Vector3d turret_axis = Eigen::Vector3d(0.0, 1.0, 2.0).normalized();
    const Eigen::Isometry3d expected_chassis_turret =
        toEigenOrigin(model.getJoint("chassis_to_turret")->parent_to_joint_origin_transform)
        * Eigen::AngleAxisd(q_turret, turret_axis);
    const Eigen::Isometry3d expected_turret_arm =
        toEigenOrigin(model.getJoint("turret_to_arm")->parent_to_joint_origin_transform)
        * Eigen::AngleAxisd(q_arm, Eigen::Vector3d::UnitY());
    const Eigen::Vector3d slider_axis = Eigen::Vector3d(1.0, 1.0, 0.0).normalized();
    const Eigen::Isometry3d expected_arm_slider =
        toEigenOrigin(model.getJoint("arm_to_slider")->parent_to_joint_origin_transform)
        * Eigen::Translation3d(slider_axis * q_slider);
    const Eigen::Isometry3d expected_slider_sensor =
        toEigenOrigin(model.getJoint("slider_to_sensor")->parent_to_joint_origin_transform);

    const Eigen::Isometry3d expected_chain = expected_world_chassis * expected_chassis_turret
        * expected_turret_arm * expected_arm_slider * expected_slider_sensor;

    expectIsometryNear(toEigenTransform(*actual_tf), expected_chain, 1e-11);
    expectIsometryNear(
        toEigenTransform(mar::tf::Transform<double>::fromSE3(*actual_se3)),
        expected_chain,
        1e-11
    );

    // Verify local static tree matches shared-memory static transform
    expectIsometryNear(
        toEigenTransform(static_tree.getTransform<WorldFrame, ChassisFrame>()),
        expected_world_chassis,
        1e-12
    );

    // Verify wire batch packing over generated StaticTf and DynamicTf
    const auto batch = mar::tf::packTransformBatch<mar::msg::TransformBatchT>(
        123456789ULL,
        7U,
        static_tf,
        dynamic_tf
    );
    EXPECT_EQ(batch.edges.size(), 5U);
}

TEST(UrdfTfTest, RuntimeExtrinsicUpdateWithoutRecompilingTopology)
{
    using namespace generic_kinematics_tf;

    constexpr std::string_view kRecalibratedXml = R"xml(
<robot name="generic_kinematics">
  <link name="world_frame"/>
  <link name="chassis_frame"/>
  <link name="turret_frame"/>
  <link name="arm_frame"/>
  <link name="slider_frame"/>
  <link name="sensor_frame"/>
  <joint name="world_to_chassis" type="fixed">
    <parent link="world_frame"/>
    <child link="chassis_frame"/>
    <origin xyz="1.25 0.50 0.75" rpy="0 0 0"/>
  </joint>
  <joint name="chassis_to_turret" type="continuous">
    <parent link="chassis_frame"/>
    <child link="turret_frame"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>
  <joint name="turret_to_arm" type="revolute">
    <parent link="turret_frame"/>
    <child link="arm_frame"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 1 0"/>
    <limit lower="-1.0" upper="1.0" effort="5" velocity="1"/>
  </joint>
  <joint name="arm_to_slider" type="prismatic">
    <parent link="arm_frame"/>
    <child link="slider_frame"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="1 0 0"/>
    <limit lower="0.0" upper="1.0" effort="5" velocity="1"/>
  </joint>
  <joint name="slider_to_sensor" type="fixed">
    <parent link="slider_frame"/>
    <child link="sensor_frame"/>
    <origin xyz="0.40 0.0 0.10" rpy="0 0 0"/>
  </joint>
</robot>
)xml";

    const mar::urdf::Model recalibrated = mar::urdf::Model::fromString(kRecalibratedXml);
    const auto static_tf =
        StaticTf::fromURDF("urdf_tf_recalib/" + mar::test::uniqueTestName("r"), recalibrated);
    const auto t_wc = static_tf.getTransform<WorldFrame, ChassisFrame>();
    const auto t_ss = static_tf.getTransform<SliderFrame, SensorFrame>();
    EXPECT_NEAR(t_wc.translation.x, 1.25, 1e-12);
    EXPECT_NEAR(t_wc.translation.y, 0.50, 1e-12);
    EXPECT_NEAR(t_wc.translation.z, 0.75, 1e-12);
    EXPECT_NEAR(t_ss.translation.x, 0.40, 1e-12);
    EXPECT_NEAR(t_ss.translation.z, 0.10, 1e-12);
}

TEST(UrdfTfTest, FloatKinematicsAndStringLookup)
{
    const mar::urdf::Model model = mar::urdf::Model::fromFile(kFixturePath);
    const auto kin_f =
        mar::urdf::extractJointKinematics<float>(model, "turret_frame", "chassis_frame");
    const auto tf_f = kin_f.evaluate(0.6F);
    const auto tf_d =
        mar::urdf::computeJointTransform<double>(*model.getJoint("chassis_to_turret"), 0.6);

    EXPECT_NEAR(static_cast<double>(tf_f.translation.x), tf_d.translation.x, 1e-6);
    EXPECT_NEAR(static_cast<double>(tf_f.translation.y), tf_d.translation.y, 1e-6);
    EXPECT_NEAR(static_cast<double>(tf_f.translation.z), tf_d.translation.z, 1e-6);
    EXPECT_NEAR(static_cast<double>(tf_f.rotation.w), tf_d.rotation.w, 1e-6);
    EXPECT_NEAR(static_cast<double>(tf_f.rotation.x), tf_d.rotation.x, 1e-6);
    EXPECT_NEAR(static_cast<double>(tf_f.rotation.y), tf_d.rotation.y, 1e-6);
    EXPECT_NEAR(static_cast<double>(tf_f.rotation.z), tf_d.rotation.z, 1e-6);
}

TEST(UrdfTfTest, RejectsInvalidTopologyAndJointDefinitions)
{
    using namespace generic_kinematics_tf;

    const mar::urdf::Model valid_model = mar::urdf::Model::fromFile(kFixturePath);

    // Missing link and mismatched parent
    EXPECT_THROW(
        (void)mar::urdf::extractJointKinematics<double>(valid_model, "nonexistent_link"),
        mar::urdf::ParseError
    );
    EXPECT_THROW(
        (void)mar::urdf::extractJointKinematics<double>(valid_model, "world_frame"),
        mar::urdf::ParseError
    );
    EXPECT_THROW(
        (void)mar::urdf::extractJointKinematics<double>(valid_model, "turret_frame", "world_frame"),
        mar::urdf::ParseError
    );

    // Non-finite joint position
    const auto turret_joint = valid_model.getJoint("chassis_to_turret");
    ASSERT_NE(turret_joint, nullptr);
    EXPECT_THROW(
        (void)mar::urdf::computeJointTransform<double>(
            *turret_joint,
            std::numeric_limits<double>::quiet_NaN()
        ),
        mar::urdf::ParseError
    );

    // Fixed edge declared as movable in runtime URDF
    constexpr std::string_view kMismatchedMutabilityXml = R"xml(
<robot name="mismatch">
  <link name="world_frame"/>
  <link name="chassis_frame"/>
  <link name="slider_frame"/>
  <link name="sensor_frame"/>
  <joint name="world_to_chassis" type="continuous">
    <parent link="world_frame"/>
    <child link="chassis_frame"/>
    <axis xyz="0 0 1"/>
  </joint>
  <joint name="chassis_to_slider" type="fixed">
    <parent link="chassis_frame"/>
    <child link="slider_frame"/>
  </joint>
  <joint name="slider_to_sensor" type="fixed">
    <parent link="slider_frame"/>
    <child link="sensor_frame"/>
  </joint>
</robot>
)xml";
    const mar::urdf::Model mismatched = mar::urdf::Model::fromString(kMismatchedMutabilityXml);
    const auto build_mismatched = [&]() {
        return mar::tf::makeStaticTreeFromURDF<ChassisFrame, SensorFrame>(mismatched);
    };
    EXPECT_THROW((void)build_mismatched(), mar::urdf::ParseError);

    // Zero axis on movable joint
    mar::urdf::Joint zero_axis {};
    zero_axis.name = "bad_axis";
    zero_axis.type = mar::urdf::Joint::Type::Continuous;
    zero_axis.axis = { 0.0, 0.0, 0.0 };
    EXPECT_THROW((void)mar::urdf::extractJointKinematics<double>(zero_axis), mar::urdf::ParseError);

    // Unsupported joint type (Floating / Planar)
    mar::urdf::Joint floating_joint {};
    floating_joint.name = "floating";
    floating_joint.type = mar::urdf::Joint::Type::Floating;
    EXPECT_THROW(
        (void)mar::urdf::extractJointKinematics<double>(floating_joint),
        mar::urdf::ParseError
    );

    // Inverted limits
    mar::urdf::Joint bad_limits {};
    bad_limits.name = "bad_limits";
    bad_limits.type = mar::urdf::Joint::Type::Revolute;
    bad_limits.axis = { 0.0, 0.0, 1.0 };
    bad_limits.limits = std::make_shared<mar::urdf::JointLimits>(mar::urdf::JointLimits {
        1.0,
        -1.0,
        5.0,
        1.0,
    });
    EXPECT_THROW(
        (void)mar::urdf::extractJointKinematics<double>(bad_limits),
        mar::urdf::ParseError
    );

    // Narrowing overflow when extracting float kinematics from finite double values
    mar::urdf::Joint huge_origin {};
    huge_origin.name = "huge_origin";
    huge_origin.type = mar::urdf::Joint::Type::Fixed;
    huge_origin.parent_to_joint_origin_transform.position = { 1e300, 0.0, 0.0 };
    EXPECT_THROW(
        (void)mar::urdf::extractJointKinematics<float>(huge_origin),
        mar::urdf::ParseError
    );

    mar::urdf::Joint huge_limits {};
    huge_limits.name = "huge_limits";
    huge_limits.type = mar::urdf::Joint::Type::Revolute;
    huge_limits.axis = { 0.0, 0.0, 1.0 };
    huge_limits.limits = std::make_shared<mar::urdf::JointLimits>(mar::urdf::JointLimits {
        -1e300,
        1e300,
        5.0,
        1.0,
    });
    EXPECT_THROW(
        (void)mar::urdf::extractJointKinematics<float>(huge_limits),
        mar::urdf::ParseError
    );
}

#if defined(MINIAWARCH_URDF_TF_GEN_BIN)
TEST(UrdfTfTest, CodeGeneratorCliValidationAndScalarOptions)
{
    const std::string tool_bin = MINIAWARCH_URDF_TF_GEN_BIN;
    ASSERT_TRUE(std::filesystem::is_regular_file(tool_bin));

    const ScopedTempDir scratch(
        std::filesystem::path("build") / "test_urdf_tf_cli" / mar::test::uniqueTestName("cli")
    );

    // 1. Custom nested namespace and float scalar generation
    const auto float_hdr = scratch.path / "custom_float_tf_generated.hpp";
    EXPECT_EQ(
        runProcessQuiet(
            tool_bin,
            {
                "--urdf",
                std::string(kFixturePath),
                "--output",
                float_hdr.string(),
                "--namespace",
                "custom::nested_tf",
                "--scalar",
                "float",
            }
        ),
        0
    );
    ASSERT_TRUE(std::filesystem::is_regular_file(float_hdr));
    std::ifstream in(float_hdr);
    std::ostringstream buf;
    buf << in.rdbuf();
    const std::string generated = buf.str();
    EXPECT_NE(generated.find("namespace custom::nested_tf {"), std::string::npos);
    EXPECT_NE(generated.find("mar::tf::Link<WorldFrame, float>"), std::string::npos);
    EXPECT_NE(generated.find("using StaticTf = mar::tf::StaticTransform<"), std::string::npos);
    EXPECT_NE(generated.find("using DynamicTf = mar::tf::DynamicTransform<"), std::string::npos);

    // 2. Reject reserved 'mar' / 'mar::*' namespaces and invalid scalar
    EXPECT_NE(
        runProcessQuiet(
            tool_bin,
            {
                "--urdf",
                std::string(kFixturePath),
                "--output",
                (scratch.path / "bad_ns.hpp").string(),
                "--namespace",
                "mar",
            }
        ),
        0
    );
    EXPECT_NE(
        runProcessQuiet(
            tool_bin,
            {
                "--urdf",
                std::string(kFixturePath),
                "--output",
                (scratch.path / "bad_sub_ns.hpp").string(),
                "--namespace",
                "mar::tf",
            }
        ),
        0
    );
    EXPECT_NE(
        runProcessQuiet(
            tool_bin,
            {
                "--urdf",
                std::string(kFixturePath),
                "--output",
                (scratch.path / "bad_scalar.hpp").string(),
                "--scalar",
                "int",
            }
        ),
        0
    );

    // 3. Reject unsupported floating joint at codegen time
    const auto floating_urdf = scratch.path / "floating.urdf";
    {
        std::ofstream out(floating_urdf);
        out << R"xml(<robot name="bad_float">
  <link name="root_link"/>
  <link name="free_link"/>
  <joint name="free_joint" type="floating">
    <parent link="root_link"/>
    <child link="free_link"/>
  </joint>
</robot>)xml";
    }
    const ProcessResult floating_res = runProcess(
        tool_bin,
        {
            "--urdf",
            floating_urdf.string(),
            "--output",
            (scratch.path / "floating.hpp").string(),
        }
    );
    EXPECT_NE(floating_res.exit_code, 0);
    EXPECT_NE(floating_res.stderr_text.find("Unsupported URDF joint type"), std::string::npos)
        << floating_res.stderr_text;
    EXPECT_NE(floating_res.stderr_text.find("free_joint"), std::string::npos)
        << floating_res.stderr_text;

    // 4. Reject PascalCase identifier collision across distinct link names
    const auto collide_urdf = scratch.path / "collide.urdf";
    {
        std::ofstream out(collide_urdf);
        out << R"xml(<robot name="collide">
  <link name="foo_bar"/>
  <link name="foo-bar"/>
  <joint name="j1" type="fixed">
    <parent link="foo_bar"/>
    <child link="foo-bar"/>
  </joint>
</robot>)xml";
    }
    EXPECT_NE(
        runProcessQuiet(
            tool_bin,
            {
                "--urdf",
                collide_urdf.string(),
                "--output",
                (scratch.path / "collide.hpp").string(),
            }
        ),
        0
    );

    // 5. Accept root link named 'root_link' without self-alias, while rejecting non-root 'root_link'
    const auto root_named_urdf = scratch.path / "root_named.urdf";
    {
        std::ofstream out(root_named_urdf);
        out << R"xml(<robot name="root_named">
  <link name="root_link"/>
  <link name="child_link"/>
  <joint name="j1" type="fixed">
    <parent link="root_link"/>
    <child link="child_link"/>
    <origin xyz="0.2 0 0" rpy="0 0 0"/>
  </joint>
</robot>)xml";
    }
    const auto root_named_hdr = scratch.path / "root_named_tf_generated.hpp";
    const ProcessResult root_named_res = runProcess(
        tool_bin,
        {
            "--urdf",
            root_named_urdf.string(),
            "--output",
            root_named_hdr.string(),
        }
    );
    EXPECT_EQ(root_named_res.exit_code, 0) << root_named_res.stderr_text;
    ASSERT_TRUE(std::filesystem::is_regular_file(root_named_hdr));
    {
        std::ifstream root_in(root_named_hdr);
        std::ostringstream root_buf;
        root_buf << root_in.rdbuf();
        const std::string root_gen = root_buf.str();
        EXPECT_NE(
            root_gen.find("struct RootLink: mar::tf::Link<RootLink, double>"),
            std::string::npos
        );
        EXPECT_EQ(root_gen.find("using RootLink ="), std::string::npos);
    }

    const auto child_root_urdf = scratch.path / "child_root.urdf";
    {
        std::ofstream out(child_root_urdf);
        out << R"xml(<robot name="child_root">
  <link name="base_link"/>
  <link name="root_link"/>
  <joint name="j1" type="fixed">
    <parent link="base_link"/>
    <child link="root_link"/>
  </joint>
</robot>)xml";
    }
    const ProcessResult child_root_res = runProcess(
        tool_bin,
        {
            "--urdf",
            child_root_urdf.string(),
            "--output",
            (scratch.path / "child_root.hpp").string(),
        }
    );
    EXPECT_NE(child_root_res.exit_code, 0);
    EXPECT_NE(child_root_res.stderr_text.find("RootLink"), std::string::npos);

    // 6. Reject out-of-range float origins at codegen time when --scalar float is requested
    const auto huge_origin_urdf = scratch.path / "huge_origin.urdf";
    {
        std::ofstream out(huge_origin_urdf);
        out << R"xml(<robot name="huge_origin">
  <link name="base_link"/>
  <link name="tip_link"/>
  <joint name="j1" type="fixed">
    <parent link="base_link"/>
    <child link="tip_link"/>
    <origin xyz="1e300 0 0" rpy="0 0 0"/>
  </joint>
</robot>)xml";
    }
    EXPECT_EQ(
        runProcessQuiet(
            tool_bin,
            {
                "--urdf",
                huge_origin_urdf.string(),
                "--output",
                (scratch.path / "huge_double.hpp").string(),
                "--scalar",
                "double",
            }
        ),
        0
    );
    const ProcessResult huge_float_res = runProcess(
        tool_bin,
        {
            "--urdf",
            huge_origin_urdf.string(),
            "--output",
            (scratch.path / "huge_float.hpp").string(),
            "--scalar",
            "float",
        }
    );
    EXPECT_NE(huge_float_res.exit_code, 0);
    EXPECT_NE(huge_float_res.stderr_text.find("overflow"), std::string::npos)
        << huge_float_res.stderr_text;
}
#endif

} // namespace
