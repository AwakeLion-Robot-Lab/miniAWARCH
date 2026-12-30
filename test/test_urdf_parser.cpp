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
#include <algorithm>
#include <array>
#include <atomic>
#include <barrier>
#include <cfenv>
#include <cmath>
#include <cstddef>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <span>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/urdf_parser.hpp"
#include "utils.hpp"

namespace {
using namespace mar::utils::urdf;
using mar::test::ScopedTempDir;
using mar::utils::BaseAppender;
using mar::utils::LogEvent;
using mar::utils::Logger;
using mar::utils::LogLevel;

static_assert(std::is_copy_constructible_v<Model>);
static_assert(std::is_copy_assignable_v<Model>);
static_assert(std::is_nothrow_move_constructible_v<Model>);
static_assert(std::is_nothrow_move_assignable_v<Model>);
static_assert(std::has_virtual_destructor_v<Geometry>);
static_assert(std::has_virtual_destructor_v<VisualSensor>);
static_assert(std::is_same_v<decltype(std::declval<Color&>().init("")), void>);
static_assert(
    std::is_same_v<decltype(std::declval<const Model&>().getMaterial("")), MaterialConstSharedPtr>
);
static_assert(noexcept(std::declval<const Model&>().getLink("")));
static_assert(noexcept(std::declval<const Model&>().getJoint("")));
static_assert(noexcept(std::declval<const Model&>().getMaterial("")));

constexpr std::string_view kRobot = R"(
<robot name="assembly" version="1.0">
  <material name="paint"><color rgba="0.25 0.5 0.75 1"/></material>
  <link name="base">
    <inertial>
      <origin xyz="0 1 2"/>
      <mass value="8"/>
      <inertia ixx="1" ixy="0.1" ixz="0.2" iyy="2" iyz="0.3" izz="3"/>
    </inertial>
    <visual name="shell">
      <origin xyz="1 2 3"/>
      <geometry><sphere radius="0.5"/></geometry>
      <material name="paint"/>
    </visual>
    <visual name="tread">
      <geometry><box size="1 2 3"/></geometry>
      <material name="rubber"/>
    </visual>
    <collision name="core"><geometry><cylinder radius="1" length="2"/></geometry></collision>
    <collision><geometry><mesh filename="package://shape.stl" scale="1 2 3"/></geometry></collision>
  </link>
  <link name="a">
    <visual>
      <geometry><mesh filename="link.obj"/></geometry>
      <material name="rubber"><texture filename="rubber.png"/></material>
    </visual>
  </link>
  <link name="b"/><link name="c"/><link name="d"/><link name="e"/><link name="f"/>
  <joint name="hinge" type="revolute">
    <parent link="base"/><child link="a"/>
    <origin xyz="0 0 1" rpy="0.1 0 0"/><axis xyz="0 0 1"/>
    <limit lower="-1" upper="2" effort="10" velocity="2"/>
    <dynamics damping="0.2" friction="0.3"/>
    <safety_controller soft_lower_limit="-0.5" soft_upper_limit="1.5" k_position="4" k_velocity="5"/>
    <calibration rising="0.4" falling="0.6"/>
    <mimic joint="wheel" multiplier="2" offset="0.2"/>
  </joint>
  <joint name="wheel" type="continuous"><parent link="a"/><child link="b"/></joint>
  <joint name="slide" type="prismatic">
    <parent link="b"/><child link="c"/><limit effort="12" velocity="2"/>
    <dynamics damping="0.5"/><mimic joint="wheel"/>
  </joint>
  <joint name="mount" type="fixed"><parent link="c"/><child link="d"/></joint>
  <joint name="free" type="floating"><parent link="d"/><child link="e"/></joint>
  <joint name="surface" type="planar"><parent link="base"/><child link="f"/></joint>
</robot>
)";

TEST(UrdfParser, VersionAndNumbers)
{
    EXPECT_TRUE(Version(nullptr).equal(1, 0));
    EXPECT_TRUE(Version("1.0").equal(1, 0));
    EXPECT_EQ(Version("4.23").getMajor(), 4U);
    EXPECT_EQ(Version("4.23").getMinor(), 23U);
    for (const char* value:
         { "", "-1.0", "1.-0", "1.0x", "1", ".0", "1.", "1.0.0", "4294967296.0" })
    {
        SCOPED_TRACE(value);
        EXPECT_THROW(Version { value }, ParseError);
    }
    EXPECT_DOUBLE_EQ(parseDouble(" +1.25e-2"), 0.0125);
    EXPECT_DOUBLE_EQ(parseDouble("1.0 "), 1.0);
    EXPECT_DOUBLE_EQ(parseDouble("\t +1.25e-2 \r\n"), 0.0125);
    for (const char* value:
         { "", " ", "2mm", "1 2", "\v1", "1\v", "\f1", "1\f", "1,25", "NaN", "inf", "1e310" })
    {
        SCOPED_TRACE(value);
        EXPECT_THROW(static_cast<void>(parseDouble(value)), ParseError);
    }
}

TEST(UrdfParser, VectorRotationAndColor)
{
    Vector3 vector;
    vector.init("1 \t2\n3 ");
    EXPECT_EQ(vector, (Vector3 { 1, 2, 3 }));
    EXPECT_EQ(vector + (Vector3 { 3, 2, 1 }), (Vector3 { 4, 4, 4 }));
    EXPECT_THROW(vector.init("1-2 3"), ParseError);
    EXPECT_THROW(vector.init("1 2 3 4"), ParseError);
    vector.clear();
    EXPECT_EQ(vector, Vector3 {});

    constexpr double half_pi = std::numbers::pi / 2;
    for (const double pitch: { 0.4, half_pi - 1e-6, half_pi, -half_pi })
    {
        Rotation rotation;
        rotation.setFromRPY(0.6, pitch, -0.7);
        double roll, extracted_pitch, yaw;
        rotation.getRPY(roll, extracted_pitch, yaw);
        EXPECT_NEAR(extracted_pitch, pitch, 1e-12);
        Rotation round_trip;
        round_trip.setFromRPY(roll, extracted_pitch, yaw);
        const auto relative = rotation.getInverse() * round_trip;
        EXPECT_NEAR(std::abs(relative.w), 1.0, 1e-12);
        EXPECT_NEAR(relative.x, 0.0, 1e-9);
        EXPECT_NEAR(relative.y, 0.0, 1e-9);
        EXPECT_NEAR(relative.z, 0.0, 1e-9);
    }
    Rotation yaw;
    yaw.setFromRPY(0, 0, half_pi);
    const auto rotated = yaw * Vector3 { 1, 0, 0 };
    EXPECT_NEAR(rotated.x, 0, 1e-12);
    EXPECT_NEAR(rotated.y, 1, 1e-12);
    EXPECT_NEAR(rotated.z, 0, 1e-12);
    EXPECT_NEAR((yaw * yaw.getInverse()).w, 1, 1e-12);
    double x, y, z, w;
    yaw.getQuaternion(x, y, z, w);
    yaw.setFromQuaternion(0, 0, 0, 0);
    EXPECT_DOUBLE_EQ(yaw.w, 1);
    yaw.setFromQuaternion(x * 1e300, y * 1e300, z * 1e300, w * 1e300);
    EXPECT_NEAR(yaw.z, z, 1e-12);

    const double qnan = std::numeric_limits<double>::quiet_NaN();
    const double pinf = std::numeric_limits<double>::infinity();
    const double subnormal = std::numeric_limits<double>::denorm_min();
    for (const Rotation bad: {
             Rotation { qnan, 0, 0, 1 },
             Rotation { 0, pinf, 0, 1 },
             Rotation { 0, 0, -pinf, 1 },
             Rotation { 0, 0, 0, qnan },
         })
    {
        Rotation copy = bad;
        copy.normalize();
        EXPECT_DOUBLE_EQ(copy.x, 0.0);
        EXPECT_DOUBLE_EQ(copy.y, 0.0);
        EXPECT_DOUBLE_EQ(copy.z, 0.0);
        EXPECT_DOUBLE_EQ(copy.w, 1.0);

        const Rotation inv = bad.getInverse();
        EXPECT_DOUBLE_EQ(inv.x, 0.0);
        EXPECT_DOUBLE_EQ(inv.y, 0.0);
        EXPECT_DOUBLE_EQ(inv.z, 0.0);
        EXPECT_DOUBLE_EQ(inv.w, 1.0);
    }
    const Rotation tiny { 0.0, 0.0, 0.0, subnormal };
    const Rotation overflow_subnormal { 0.0, 0.0, 0.0, 0x1p-1024 };
    const Rotation exact_subnormal { 0.0, 0.0, 0.0, 0x1p-1023 };
    const int saved_round = std::fegetround();
    for (const int mode: { FE_TONEAREST, FE_TOWARDZERO, FE_DOWNWARD })
    {
        if (std::fesetround(mode) == 0)
        {
            for (const Rotation non_invertible: { tiny, overflow_subnormal })
            {
                const Rotation inv = non_invertible.getInverse();
                EXPECT_DOUBLE_EQ(inv.x, 0.0);
                EXPECT_DOUBLE_EQ(inv.y, 0.0);
                EXPECT_DOUBLE_EQ(inv.z, 0.0);
                EXPECT_DOUBLE_EQ(inv.w, 1.0);
            }
            const Rotation exact_inv = exact_subnormal.getInverse();
            EXPECT_DOUBLE_EQ(exact_inv.x, 0.0);
            EXPECT_DOUBLE_EQ(exact_inv.y, 0.0);
            EXPECT_DOUBLE_EQ(exact_inv.z, 0.0);
            EXPECT_DOUBLE_EQ(exact_inv.w, 0x1p1023);
        }
    }
    std::fesetround(saved_round);

    Color color;
    color.init("0.25 0.5 0.75 1");
    EXPECT_FLOAT_EQ(color.r, 0.25F);
    EXPECT_FLOAT_EQ(color.g, 0.5F);
    EXPECT_FLOAT_EQ(color.b, 0.75F);
    EXPECT_FLOAT_EQ(color.a, 1.0F);
    for (const char* value: { "-0.01 0 0 1", "0 0 0 1.1", "0 0 0", "0 0 0 1 1", "nan 0 0 1" })
    {
        SCOPED_TRACE(value);
        EXPECT_THROW(color.init(value), ParseError);
    }
    color.clear();
    EXPECT_FLOAT_EQ(color.r, 0);
    EXPECT_FLOAT_EQ(color.a, 1);
}

TEST(UrdfParser, PoseAndTwistHelpers)
{
    tinyxml2::XMLDocument doc;
    ASSERT_EQ(doc.Parse(R"(<origin xyz="1 2 3" rpy="0 0 1"/>)"), tinyxml2::XML_SUCCESS);
    Pose pose;
    ASSERT_TRUE(parsePose(pose, doc.RootElement(), nullptr));
    EXPECT_EQ(pose.position, (Vector3 { 1, 2, 3 }));
    EXPECT_NEAR(pose.rotation.z, std::sin(0.5), 1e-12);
    ASSERT_EQ(doc.Parse(R"(<origin xyz="1 2"/>)"), tinyxml2::XML_SUCCESS);
    EXPECT_FALSE(parsePose(pose, doc.RootElement(), nullptr));
    EXPECT_EQ(pose.position, (Vector3 { 1, 2, 3 }));
    EXPECT_TRUE(parsePose(pose, nullptr, nullptr));
    EXPECT_EQ(pose.position, Vector3 {});
    EXPECT_DOUBLE_EQ(pose.rotation.w, 1);

    ASSERT_EQ(doc.Parse(R"(<twist linear="1 0 0" angular="0 -2 0"/>)"), tinyxml2::XML_SUCCESS);
    Twist twist;
    ASSERT_TRUE(parseTwist(twist, doc.RootElement(), nullptr));
    EXPECT_EQ(twist.linear, (Vector3 { 1, 0, 0 }));
    EXPECT_EQ(twist.angular, (Vector3 { 0, -2, 0 }));
    ASSERT_EQ(doc.Parse(R"(<twist angular="0 x 0"/>)"), tinyxml2::XML_SUCCESS);
    EXPECT_FALSE(parseTwist(twist, doc.RootElement(), nullptr));
    EXPECT_EQ(twist.angular, (Vector3 { 0, -2, 0 }));
    twist.clear();
    EXPECT_EQ(twist.angular, Vector3 {});
    EXPECT_EQ(twist.linear, Vector3 {});
}

TEST(UrdfParser, ParsesCompleteModelAndWiresWeakParentLinks)
{
    auto model = Model::fromString(kRobot, nullptr);
    EXPECT_EQ(model.getName(), "assembly");
    EXPECT_TRUE(model.getFilePath().empty());
    EXPECT_EQ(model.getLinks().size(), 7U);
    EXPECT_EQ(model.getJoints().size(), 6U);
    EXPECT_EQ(model.getMaterials().size(), 2U);
    std::vector<LinkSharedPtr> links { model.getLinks().at("base") };
    model.getLinks(links);
    EXPECT_EQ(links.size(), 8U);
    links.clear();
    EXPECT_EQ(model.getLink("missing"), nullptr);
    EXPECT_EQ(model.getJoint("missing"), nullptr);
    EXPECT_EQ(model.getMaterial("missing"), nullptr);

    const auto base = model.getRoot();
    ASSERT_EQ(base, model.getLink("base"));
    ASSERT_NE(base, nullptr);
    EXPECT_EQ(base->getParent(), nullptr);
    ASSERT_NE(base->inertial, nullptr);
    EXPECT_EQ(base->inertial->origin.position, (Vector3 { 0, 1, 2 }));
    EXPECT_DOUBLE_EQ(base->inertial->mass, 8);
    EXPECT_DOUBLE_EQ(base->inertial->iyz, 0.3);
    EXPECT_DOUBLE_EQ(base->inertial->izz, 3);
    ASSERT_EQ(base->visual_array.size(), 2U);
    ASSERT_EQ(base->collision_array.size(), 2U);
    EXPECT_EQ(base->visual, base->visual_array.front());
    EXPECT_EQ(base->collision, base->collision_array.front());
    EXPECT_EQ(base->visual->name, "shell");
    EXPECT_EQ(base->visual->origin.position, (Vector3 { 1, 2, 3 }));
    const auto sphere = std::dynamic_pointer_cast<Sphere>(base->visual->geometry);
    const auto box = std::dynamic_pointer_cast<Box>(base->visual_array[1]->geometry);
    const auto cylinder = std::dynamic_pointer_cast<Cylinder>(base->collision->geometry);
    const auto mesh = std::dynamic_pointer_cast<Mesh>(base->collision_array[1]->geometry);
    ASSERT_NE(sphere, nullptr);
    ASSERT_NE(box, nullptr);
    ASSERT_NE(cylinder, nullptr);
    ASSERT_NE(mesh, nullptr);
    EXPECT_EQ(sphere->type, Geometry::Type::Sphere);
    EXPECT_DOUBLE_EQ(sphere->radius, 0.5);
    EXPECT_EQ(box->dim, (Vector3 { 1, 2, 3 }));
    EXPECT_DOUBLE_EQ(cylinder->radius, 1);
    EXPECT_DOUBLE_EQ(cylinder->length, 2);
    EXPECT_EQ(mesh->filename, "package://shape.stl");
    EXPECT_EQ(mesh->scale, (Vector3 { 1, 2, 3 }));

    const auto paint = model.getMaterial("paint");
    const auto rubber = model.getMaterial("rubber");
    ASSERT_NE(paint, nullptr);
    ASSERT_NE(rubber, nullptr);
    EXPECT_EQ(base->visual->material, paint);
    EXPECT_FLOAT_EQ(paint->color.g, 0.5F);
    EXPECT_EQ(base->visual_array[1]->material, rubber);
    EXPECT_EQ(rubber->texture_filename, "rubber.png");
    const auto child = model.getLink("a");
    ASSERT_NE(child, nullptr);
    ASSERT_NE(child->visual, nullptr);
    EXPECT_EQ(child->visual->material, rubber);
    const auto unscaled_mesh = std::dynamic_pointer_cast<Mesh>(child->visual->geometry);
    ASSERT_NE(unscaled_mesh, nullptr);
    EXPECT_EQ(unscaled_mesh->scale, (Vector3 { 1, 1, 1 }));

    const auto hinge = model.getJoint("hinge");
    ASSERT_NE(hinge, nullptr);
    EXPECT_EQ(hinge->type, Joint::Type::Revolute);
    EXPECT_EQ(model.getJoint("wheel")->type, Joint::Type::Continuous);
    EXPECT_EQ(model.getJoint("slide")->type, Joint::Type::Prismatic);
    EXPECT_EQ(model.getJoint("mount")->type, Joint::Type::Fixed);
    EXPECT_EQ(model.getJoint("free")->type, Joint::Type::Floating);
    EXPECT_EQ(model.getJoint("surface")->type, Joint::Type::Planar);
    EXPECT_EQ(hinge->axis, (Vector3 { 0, 0, 1 }));
    EXPECT_EQ(model.getJoint("wheel")->axis, (Vector3 { 1, 0, 0 }));
    EXPECT_EQ(hinge->parent_to_joint_origin_transform.position, (Vector3 { 0, 0, 1 }));
    ASSERT_NE(hinge->limits, nullptr);
    ASSERT_NE(hinge->dynamics, nullptr);
    ASSERT_NE(hinge->safety, nullptr);
    ASSERT_NE(hinge->calibration, nullptr);
    ASSERT_NE(hinge->mimic, nullptr);
    EXPECT_DOUBLE_EQ(hinge->limits->lower, -1);
    EXPECT_DOUBLE_EQ(hinge->limits->upper, 2);
    EXPECT_DOUBLE_EQ(hinge->limits->effort, 10);
    EXPECT_DOUBLE_EQ(hinge->limits->velocity, 2);
    EXPECT_DOUBLE_EQ(hinge->dynamics->damping, 0.2);
    EXPECT_DOUBLE_EQ(hinge->dynamics->friction, 0.3);
    EXPECT_DOUBLE_EQ(hinge->safety->soft_lower_limit, -0.5);
    EXPECT_DOUBLE_EQ(hinge->safety->soft_upper_limit, 1.5);
    EXPECT_DOUBLE_EQ(hinge->safety->k_position, 4);
    EXPECT_DOUBLE_EQ(hinge->safety->k_velocity, 5);
    EXPECT_DOUBLE_EQ(*hinge->calibration->rising, 0.4);
    EXPECT_DOUBLE_EQ(*hinge->calibration->falling, 0.6);
    EXPECT_EQ(hinge->mimic->joint_name, "wheel");
    EXPECT_DOUBLE_EQ(hinge->mimic->multiplier, 2);
    EXPECT_DOUBLE_EQ(hinge->mimic->offset, 0.2);
    EXPECT_DOUBLE_EQ(model.getJoint("slide")->mimic->multiplier, 1);
    EXPECT_DOUBLE_EQ(model.getJoint("slide")->dynamics->friction, 0);
    EXPECT_EQ(child->getParent(), base);
    EXPECT_EQ(child->parent_joint, hinge);
    ASSERT_EQ(base->child_links.size(), 2U);
    EXPECT_EQ(base->child_links.front(), child);
    EXPECT_EQ(base->child_joints.front(), hinge);

    Model::ParentLinkTree parents;
    model.initTree(parents);
    model.initRoot(parents);
    EXPECT_EQ(parents.at("a"), "base");
    EXPECT_EQ(base->child_links.size(), 2U);
    const auto retained_child = [] {
        auto local = Model::fromString(kRobot, nullptr);
        auto copy = local;
        local.clear();
        auto moved = std::move(copy);
        EXPECT_EQ(moved.getRoot()->name, "base");
        return moved.getLink("a");
    }();
    EXPECT_EQ(retained_child->getParent(), nullptr);
}

TEST(UrdfParser, ReadsRegularFilesAndKeepsPath)
{
    const ScopedTempDir directory(mar::test::uniqueTestName("urdf_files"));
    const auto path = directory.path() / "assembly.urdf";
    {
        std::ofstream file(path, std::ios::binary);
        ASSERT_TRUE(file << kRobot);
    }
    auto model = Model::fromFile(path, nullptr);
    EXPECT_EQ(model.getFilePath(), path);
    EXPECT_EQ(model.getRoot()->name, "base");
    model.clear();
    EXPECT_TRUE(model.getFilePath().empty());
    EXPECT_EQ(model.getRoot(), nullptr);
    EXPECT_THROW(static_cast<void>(Model::fromFile(directory.path(), nullptr)), ParseError);
    EXPECT_THROW(
        static_cast<void>(Model::fromFile(directory.path() / "missing", nullptr)),
        ParseError
    );
}

TEST(UrdfParser, RejectsMalformedDocumentsAndRecords)
{
    constexpr std::string_view invalid[] {
        "",
        "<robot>",
        "<link name='root'/>",
        "<robot><link name='root'/></robot>",
        "<robot name=' '><link name='root'/></robot>",
        "<robot name='r' version='1.1'><link name='root'/></robot>",
        "<robot name='r' version='1.x'><link name='root'/></robot>",
        "<robot name='r'><link name='root'/></robot><extra/>",
        "<robot name='r'><link name='root'/></robot></extra>",
        "<robot name='r'><link name='root'/></robot><!--miniAWARCH URDF end--></extra>",
        "garbage<robot name='r'><link name='root'/></robot>",
        "<robot name='r'><link name='root'/></robot>garbage",
        "<robot name='r'/>",
        "<robot name='r'><link/></robot>",
        "<robot name='r'><link name='a'/><link name='a'/></robot>",
        "<robot name='r'><link name='a'/><material name='p'/></robot>",
        "<robot name='r'><link name='a'/><material name='p'><texture/></material></robot>",
        "<robot name='r'><link name='a'/><material name='p'><color rgba='0 0 0'/></material></robot>",
        "<robot name='r'><link name='a'/><material name='p'><color rgba='0 0 0 1'/></material>"
        "<material name='p'><texture filename='p'/></material></robot>",
        "<robot name='r'><link name='a'><visual/></link></robot>",
        "<robot name='r'><link name='a'><collision><geometry><sphere/></geometry></collision></link></robot>",
        "<robot name='r'><link name='a'><inertial><mass value='1'/></inertial></link></robot>",
        "<robot name='r'><link name='a'><visual><geometry><mesh filename='mesh' scale='a'/>"
        "</geometry></visual></link></robot>",
        "<robot name='r'><link name='a'><visual><geometry><sphere radius='1'/></geometry>"
        "<material name='p'><color/></material></visual></link></robot>",
        "<robot name='r'><link name='a'><visual><geometry><sphere radius='1'/></geometry>"
        "<material name='missing'/></visual></link></robot>",
    };
    for (const auto xml: invalid)
    {
        SCOPED_TRACE(xml);
        EXPECT_THROW(static_cast<void>(Model::fromString(xml, nullptr)), ParseError);
    }
    constexpr char embedded_nul[] = "<robot name='r'><link name='a'/></robot>\0<extra/>";
    EXPECT_THROW(
        static_cast<void>(Model::fromString({ embedded_nul, sizeof(embedded_nul) - 1 }, nullptr)),
        ParseError
    );
    EXPECT_EQ(
        Model::fromString(
            "<?xml version='1.0'?>\r\n<robot name='r'>\r\n<link name='a'/>\r\n</robot>\r\n"
            "<!-- footer -->\r\n",
            nullptr
        )
            .getName(),
        "r"
    );

    /* Symmetric leading/trailing whitespace on numeric XML attributes and repeated inline
     * materials across links (SolidWorks/xacro/Gazebo export pattern). */
    const auto repeated_inline = Model::fromString(
        R"(
        <robot name="multi_mat">
          <material name="global_grey"><color rgba="0.5 0.5 0.5 1"/></material>
          <link name="base">
            <inertial>
              <mass value=" 2.5 "/>
              <inertia ixx=" 1 " ixy="0" ixz="0" iyy=" 2 " iyz="0" izz=" 3 "/>
            </inertial>
            <visual>
              <geometry><sphere radius=" 0.25 "/></geometry>
              <material name="global_grey"><color rgba="0.5 0.5 0.5 1"/></material>
            </visual>
            <visual>
              <geometry><box size=" 1 2 3 "/></geometry>
              <material name="shared_blue"><color rgba="0 0 1 1"/></material>
            </visual>
          </link>
          <link name="arm">
            <visual>
              <geometry><cylinder radius=" 0.1 " length=" 0.4 "/></geometry>
              <material name="shared_blue"><color rgba="0 0 1 1"/></material>
            </visual>
          </link>
          <joint name="j" type="fixed"><parent link="base"/><child link="arm"/></joint>
        </robot>)",
        nullptr
    );
    EXPECT_DOUBLE_EQ(repeated_inline.getLink("base")->inertial->mass, 2.5);
    EXPECT_EQ(
        repeated_inline.getLink("base")->visual->material,
        repeated_inline.getMaterial("global_grey")
    );
    EXPECT_EQ(
        repeated_inline.getLink("base")->visual_array[1]->material,
        repeated_inline.getLink("arm")->visual->material
    );
    EXPECT_EQ(
        repeated_inline.getLink("arm")->visual->material,
        repeated_inline.getMaterial("shared_blue")
    );

    /* Conflicting inline material definitions under the same name must still fail fast. */
    EXPECT_THROW(
        static_cast<void>(Model::fromString(
            R"(
            <robot name="conflict_mat">
              <link name="a">
                <visual>
                  <geometry><sphere radius="1"/></geometry>
                  <material name="grey"><color rgba="0.5 0.5 0.5 1"/></material>
                </visual>
              </link>
              <link name="b">
                <visual>
                  <geometry><sphere radius="1"/></geometry>
                  <material name="grey"><color rgba="0.2 0.2 0.2 1"/></material>
                </visual>
              </link>
              <joint name="j" type="fixed"><parent link="a"/><child link="b"/></joint>
            </robot>)",
            nullptr
        )),
        ParseError
    );
}

TEST(UrdfParser, RejectsBrokenJointTopology)
{
    constexpr std::string_view invalid[] {
        "",
        "<joint name='j' type='fixed'><parent link='a'/></joint>",
        "<joint name='j' type='fixed'><child link='b'/></joint>",
        "<joint name='j' type='fixed'><parent link='x'/><child link='b'/></joint>",
        "<joint name='j' type='fixed'><parent link='a'/><child link='x'/></joint>",
        "<joint name='j' type='invalid'><parent link='a'/><child link='b'/></joint>",
        "<joint name='j' type='fixed'><parent link='a'/><child link='b'/><axis/></joint>",
        "<joint name='j' type='revolute'><parent link='a'/><child link='b'/></joint>",
        "<joint name='j' type='prismatic'><parent link='a'/><child link='b'/></joint>",
        "<joint name='j' type='prismatic'><parent link='a'/><child link='b'/><limit effort='1'/></joint>",
        "<joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint>"
        "<joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint>",
        "<joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint>"
        "<joint name='k' type='fixed'><parent link='a'/><child link='b'/></joint>",
        "<joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint>"
        "<joint name='k' type='fixed'><parent link='b'/><child link='a'/></joint>",
        "<link name='c'/>"
        "<joint name='j' type='fixed'><parent link='a'/><child link='b'/></joint>"
        "<joint name='k' type='fixed'><parent link='b'/><child link='a'/></joint>",
        /* Self-mimic */
        "<joint name='j' type='continuous'><parent link='a'/><child link='b'/>"
        "<mimic joint='j'/></joint>",
        /* Two-joint mimic cycle */
        "<link name='c'/>"
        "<joint name='j1' type='continuous'><parent link='a'/><child link='b'/>"
        "<mimic joint='j2'/></joint>"
        "<joint name='j2' type='continuous'><parent link='b'/><child link='c'/>"
        "<mimic joint='j1'/></joint>",
        /* Three-joint mimic cycle with an incoming chain */
        "<link name='c'/><link name='d'/><link name='e'/>"
        "<joint name='j0' type='continuous'><parent link='a'/><child link='b'/>"
        "<mimic joint='j1'/></joint>"
        "<joint name='j1' type='continuous'><parent link='b'/><child link='c'/>"
        "<mimic joint='j2'/></joint>"
        "<joint name='j2' type='continuous'><parent link='c'/><child link='d'/>"
        "<mimic joint='j3'/></joint>"
        "<joint name='j3' type='continuous'><parent link='d'/><child link='e'/>"
        "<mimic joint='j1'/></joint>",
    };
    for (const auto joints: invalid)
    {
        SCOPED_TRACE(joints);
        const std::string xml =
            "<robot name='r'><link name='a'/><link name='b'/>" + std::string(joints) + "</robot>";
        EXPECT_THROW(static_cast<void>(Model::fromString(xml, nullptr)), ParseError);
    }

    /* Acyclic multi-hop mimic chain (j2 -> j1 -> j0) is valid. */
    const auto mimic_chain = Model::fromString(
        R"(
        <robot name="mimic_chain">
          <link name="l0"/><link name="l1"/><link name="l2"/><link name="l3"/>
          <joint name="j0" type="continuous"><parent link="l0"/><child link="l1"/></joint>
          <joint name="j1" type="continuous"><parent link="l1"/><child link="l2"/>
            <mimic joint="j0"/></joint>
          <joint name="j2" type="continuous"><parent link="l2"/><child link="l3"/>
            <mimic joint="j1"/></joint>
        </robot>)",
        nullptr
    );
    EXPECT_EQ(mimic_chain.getJoint("j2")->mimic->joint_name, "j1");

    auto model = Model::fromString(kRobot, nullptr);
    EXPECT_THROW(model.initRoot({ { "base", "a" }, { "a", "base" } }), ParseError);
    EXPECT_EQ(model.getRoot()->name, "base");
}

TEST(UrdfParser, ParsesCameraAndRaySensors)
{
    tinyxml2::XMLDocument doc;
    ASSERT_EQ(
        doc.Parse(R"(
        <sensor name="cam" parent_link_name="base" update_rate="20">
          <origin xyz="0 1 0"/>
          <camera><image width=" 640 " height=" 480 " format="R8G8B8" hfov=" 1.5 " near=" .01 " far=" 50 "/></camera>
        </sensor>)"),
        tinyxml2::XML_SUCCESS
    );
    Sensor sensor;
    ASSERT_TRUE(parseSensor(sensor, doc.RootElement(), nullptr));
    EXPECT_EQ(sensor.parent_link_name, "base");
    EXPECT_EQ(sensor.origin.position, (Vector3 { 0, 1, 0 }));
    EXPECT_DOUBLE_EQ(sensor.update_rate, 20);
    const auto camera = std::dynamic_pointer_cast<Camera>(sensor.sensor);
    ASSERT_NE(camera, nullptr);
    EXPECT_EQ(camera->type, VisualSensor::Type::Camera);
    EXPECT_EQ(camera->width, 640U);
    EXPECT_EQ(camera->height, 480U);
    EXPECT_EQ(camera->format, "R8G8B8");
    EXPECT_DOUBLE_EQ(camera->hfov, 1.5);
    EXPECT_DOUBLE_EQ(camera->near, 0.01);
    EXPECT_DOUBLE_EQ(camera->far, 50);

    ASSERT_EQ(
        doc.Parse(R"(
        <sensor name="scan" parent_link_name="base">
          <ray><scan><horizontal samples=" 100 " resolution=" 2 " min_angle=" -1 " max_angle=" 1 "/></scan></ray>
        </sensor>)"),
        tinyxml2::XML_SUCCESS
    );
    ASSERT_TRUE(parseSensor(sensor, doc.RootElement(), nullptr));
    const auto ray = std::dynamic_pointer_cast<Ray>(sensor.sensor);
    ASSERT_NE(ray, nullptr);
    EXPECT_EQ(ray->type, VisualSensor::Type::Ray);
    EXPECT_EQ(ray->horizontal_samples, 100U);
    EXPECT_DOUBLE_EQ(ray->horizontal_resolution, 2);
    EXPECT_DOUBLE_EQ(ray->horizontal_min_angle, -1);
    EXPECT_DOUBLE_EQ(ray->horizontal_max_angle, 1);
    EXPECT_EQ(ray->vertical_samples, 1U);
    EXPECT_EQ(sensor.origin.position, Vector3 {});
    EXPECT_DOUBLE_EQ(sensor.update_rate, 0);

    ASSERT_EQ(
        doc.Parse(R"(
        <sensor name="direct" parent_link_name="base">
          <ray><vertical samples="5" resolution="3" min_angle="-0.5" max_angle="0.5"/></ray>
        </sensor>)"),
        tinyxml2::XML_SUCCESS
    );
    ASSERT_TRUE(parseSensor(sensor, doc.RootElement(), nullptr));
    const auto direct_ray = std::dynamic_pointer_cast<Ray>(sensor.sensor);
    ASSERT_NE(direct_ray, nullptr);
    EXPECT_EQ(direct_ray->vertical_samples, 5U);
    EXPECT_DOUBLE_EQ(direct_ray->vertical_resolution, 3);
    EXPECT_DOUBLE_EQ(direct_ray->vertical_min_angle, -0.5);
    EXPECT_DOUBLE_EQ(direct_ray->vertical_max_angle, 0.5);

    ASSERT_EQ(
        doc.Parse(R"(
        <sensor name="split_fov" parent_link_name="base">
          <camera>
            <horizontal_fov>1 <!--split-->2</horizontal_fov>
            <image width="640" height="480" format="R8G8B8"/>
            <clip near="0.01" far="50"/>
          </camera>
        </sensor>)"),
        tinyxml2::XML_SUCCESS
    );
    EXPECT_FALSE(parseSensor(sensor, doc.RootElement(), nullptr));
    EXPECT_EQ(sensor.name, "direct");

    ASSERT_EQ(
        doc.Parse(R"(
        <sensor name="invalid" parent_link_name="base"><ray><vertical samples="-1"/></ray></sensor>
    )"),
        tinyxml2::XML_SUCCESS
    );
    EXPECT_FALSE(parseSensor(sensor, doc.RootElement(), nullptr));
    EXPECT_EQ(sensor.name, "direct");
    EXPECT_FALSE(parseSensor(sensor, nullptr, nullptr));
}

TEST(UrdfParser, ParsesMultipleModelJointStates)
{
    tinyxml2::XMLDocument doc;
    ASSERT_EQ(
        doc.Parse(R"(
        <model_state name="state" time_stamp="-1.25">
          <joint_state joint="hinge" position="1 2" velocity="3 4" effort="5 6"/>
          <joint_state joint="slide" position="0"/>
        </model_state>)"),
        tinyxml2::XML_SUCCESS
    );
    ModelState state;
    ASSERT_TRUE(parseModelState(state, doc.RootElement(), nullptr));
    EXPECT_EQ(state.name, "state");
    EXPECT_EQ(state.time_stamp.sec, -2);
    EXPECT_EQ(state.time_stamp.nsec, 750000000);
    EXPECT_DOUBLE_EQ(static_cast<double>(state.time_stamp), -1.25);
    ASSERT_EQ(state.joint_states.size(), 2U);
    EXPECT_EQ(state.joint_states[0]->joint, "hinge");
    EXPECT_EQ(state.joint_states[0]->position, (std::vector<double> { 1, 2 }));
    EXPECT_EQ(state.joint_states[0]->velocity, (std::vector<double> { 3, 4 }));
    EXPECT_EQ(state.joint_states[0]->effort, (std::vector<double> { 5, 6 }));
    EXPECT_EQ(state.joint_states[1]->joint, "slide");
    EXPECT_TRUE(state.joint_states[1]->velocity.empty());

    for (const char* invalid: {
             R"(<model_state/>)",
             R"(<model_state name="state" time_stamp="2147483648"/>)",
             R"(<model_state name="state"><joint_state position="1"/></model_state>)",
             R"(<model_state name="state"><joint_state joint="j" effort="1 x"/></model_state>)",
         })
    {
        ASSERT_EQ(doc.Parse(invalid), tinyxml2::XML_SUCCESS);
        EXPECT_FALSE(parseModelState(state, doc.RootElement(), nullptr));
        EXPECT_EQ(state.joint_states.size(), 2U);
    }
    Time rounded;
    rounded.set(1.9999999996);
    EXPECT_EQ(rounded.sec, 2);
    EXPECT_EQ(rounded.nsec, 0);
}

/*** @brief Capture synchronous structured events with fixed-size storage. */
class LogCapture final: public BaseAppender {
public:
    void append(const LogEvent& event) noexcept override
    {
        if (count < events.size())
        {
            events[count++] = event;
        }
    }

    void flush() noexcept override {}

    std::array<LogEvent, 8> events;
    std::size_t count {};
};

TEST(UrdfParser, ReportsDiagnosticsThroughLoggerAndSilencesNullLogger)
{
    const ScopedTempDir directory(mar::test::uniqueTestName("urdf_output"));
    const auto stdout_path = directory.path() / "stdout";
    LogCapture capture;
    Logger logger("urdf-test", LogLevel::level::DEBUG, { .async = false });
    logger.setAppender(&capture);
    constexpr auto valid = "<robot name='r'><link name='a'/></robot>";
    EXPECT_EQ(Model::fromString(valid, &logger).getName(), "r");
    EXPECT_THROW(static_cast<void>(Model::fromString("<robot/>", &logger)), ParseError);
    ASSERT_GT(capture.count, 1U);
    const auto events = std::span(capture.events).first(capture.count);
    EXPECT_TRUE(std::ranges::all_of(events, [](const auto& event) {
        return event.getTag() == "urdf";
    }));
    EXPECT_TRUE(std::ranges::any_of(events, [](const auto& event) {
        return event.getLogLevel() == LogLevel::level::DEBUG;
    }));
    EXPECT_TRUE(std::ranges::any_of(events, [](const auto& event) {
        return event.getLogLevel() == LogLevel::level::ERROR;
    }));
    const auto recorded = capture.count;
    std::ostringstream stderr_capture;
    {
        const mar::test::StdoutRedirector stdout_capture(stdout_path.c_str());
        auto* stderr_buffer = std::cerr.rdbuf(stderr_capture.rdbuf());
        EXPECT_EQ(Model::fromString(valid, nullptr).getName(), "r");
        EXPECT_THROW(static_cast<void>(Model::fromString("<robot/>", nullptr)), ParseError);
        std::cerr.rdbuf(stderr_buffer);
    }
    EXPECT_EQ(capture.count, recorded);
    EXPECT_TRUE(mar::test::readFileText(stdout_path).empty());
    EXPECT_TRUE(stderr_capture.str().empty());
}

TEST(UrdfParser, SupportsConcurrentReadAndIndependentParsing)
{
    const Model shared = Model::fromString(kRobot, nullptr);
    constexpr std::size_t thread_count = 4;
    std::atomic<bool> valid { true };
    std::barrier start(static_cast<std::ptrdiff_t>(thread_count));
    std::array<std::jthread, thread_count> workers;
    for (auto& worker: workers)
    {
        worker = std::jthread([&] {
            start.arrive_and_wait();
            for (int i = 0; i < 64; ++i)
            {
                const auto independent = Model::fromString(kRobot, nullptr);
                if (shared.getLink("a")->getParent() != shared.getRoot()
                    || shared.getJoint("hinge")->child_link_name != "a"
                    || shared.getMaterial("rubber")->texture_filename != "rubber.png"
                    || independent.getLinks().size() != shared.getLinks().size()
                    || independent.getRoot() == shared.getRoot())
                {
                    valid.store(false, std::memory_order_relaxed);
                }
            }
        });
    }
    for (auto& worker: workers)
    {
        worker.join();
    }
    EXPECT_TRUE(valid.load());
}

TEST(UrdfParser, AdditionalValidationAndBoundaryPaths)
{
    /* Zero quaternion inverse returns identity */
    const Rotation zero_inv = Rotation { 0.0, 0.0, 0.0, 0.0 }.getInverse();
    EXPECT_DOUBLE_EQ(zero_inv.w, 1.0);
    EXPECT_DOUBLE_EQ(zero_inv.x, 0.0);

    /* Non-finite Time timestamp throws ParseError */
    Time ts;
    EXPECT_THROW(ts.set(std::numeric_limits<double>::infinity()), ParseError);
    EXPECT_THROW(ts.set(std::numeric_limits<double>::quiet_NaN()), ParseError);

    /* Duplicate child element, invalid geometry counts, unsupported geometry, empty dynamics */
    EXPECT_THROW(
        static_cast<void>(Model::fromString(
            R"(<robot name="dup"><link name="a"/><link name="b"/>
               <joint name="j" type="fixed"><parent link="a"/><child link="b"/>
                 <origin xyz="0 0 0"/><origin xyz="1 0 0"/>
               </joint></robot>)",
            nullptr
        )),
        ParseError
    );
    EXPECT_THROW(
        static_cast<void>(Model::fromString(
            R"(<robot name="g0"><link name="a"><visual><geometry/></visual></link></robot>)",
            nullptr
        )),
        ParseError
    );
    EXPECT_THROW(
        static_cast<void>(Model::fromString(
            R"(<robot name="g2"><link name="a"><visual><geometry>
                 <box size="1 1 1"/><sphere radius="1"/>
               </geometry></visual></link></robot>)",
            nullptr
        )),
        ParseError
    );
    EXPECT_THROW(
        static_cast<void>(Model::fromString(
            R"(<robot name="gbad"><link name="a"><visual><geometry>
                 <capsule radius="1" length="2"/>
               </geometry></visual></link></robot>)",
            nullptr
        )),
        ParseError
    );
    EXPECT_THROW(
        static_cast<void>(Model::fromString(
            R"(<robot name="dyn"><link name="a"/><link name="b"/>
               <joint name="j" type="revolute"><parent link="a"/><child link="b"/>
                 <limit lower="0" upper="1" effort="1" velocity="1"/><dynamics/>
               </joint></robot>)",
            nullptr
        )),
        ParseError
    );

    /* Camera default format, <horizontal_fov> text & unexpected child, Ray dual scan, empty sensor */
    tinyxml2::XMLDocument doc;
    Sensor sensor;
    ASSERT_EQ(
        doc.Parse(R"(<sensor name="cam_def" parent_link_name="base">
                       <camera><image width="320" height="240" near="0.1" far="10"/>
                         <horizontal_fov>1.25</horizontal_fov>
                       </camera>
                     </sensor>)"),
        tinyxml2::XML_SUCCESS
    );
    ASSERT_TRUE(parseSensor(sensor, doc.RootElement(), nullptr));
    const auto cam_def = std::dynamic_pointer_cast<Camera>(sensor.sensor);
    ASSERT_NE(cam_def, nullptr);
    EXPECT_EQ(cam_def->format, "R8G8B8");
    EXPECT_DOUBLE_EQ(cam_def->hfov, 1.25);

    ASSERT_EQ(
        doc.Parse(R"(<sensor name="cam_bad_fov" parent_link_name="base">
                       <camera><image width="320" height="240" near="0.1" far="10"/>
                         <horizontal_fov><bad/></horizontal_fov>
                       </camera>
                     </sensor>)"),
        tinyxml2::XML_SUCCESS
    );
    EXPECT_FALSE(parseSensor(sensor, doc.RootElement(), nullptr));

    ASSERT_EQ(
        doc.Parse(R"(<sensor name="ray_dup" parent_link_name="base">
                       <ray>
                         <horizontal samples="10" resolution="1" min_angle="-1" max_angle="1"/>
                         <scan><horizontal samples="10" resolution="1" min_angle="-1" max_angle="1"/></scan>
                       </ray>
                     </sensor>)"),
        tinyxml2::XML_SUCCESS
    );
    EXPECT_FALSE(parseSensor(sensor, doc.RootElement(), nullptr));

    ASSERT_EQ(
        doc.Parse(R"(<sensor name="empty_s" parent_link_name="base"/>)"),
        tinyxml2::XML_SUCCESS
    );
    EXPECT_FALSE(parseSensor(sensor, doc.RootElement(), nullptr));

    /* Missing <model_state> element */
    ModelState ms;
    EXPECT_FALSE(parseModelState(ms, nullptr, nullptr));

    /* Undefined mimic target joint */
    EXPECT_THROW(
        static_cast<void>(Model::fromString(
            R"(<robot name="bad_mimic"><link name="a"/><link name="b"/>
               <joint name="j1" type="continuous"><parent link="a"/><child link="b"/>
                 <mimic joint="does_not_exist"/>
               </joint></robot>)",
            nullptr
        )),
        ParseError
    );

    /* File I/O failures (missing file and directory path) */
    mar::test::ScopedTempDir tmp("test_urdf_io_err");
    EXPECT_THROW(static_cast<void>(Model::fromFile(tmp.path() / "missing.urdf", nullptr)), ParseError);
    EXPECT_THROW(static_cast<void>(Model::fromFile(tmp.path(), nullptr)), ParseError);

    /* Parent map referencing undefined link */
    auto model = Model::fromString(kRobot, nullptr);
    EXPECT_THROW(model.initRoot({ { "ghost", "base" } }), ParseError);

    /* Default logger parameter is silent nullptr and explicit quaternion/TF helpers round-trip */
    const auto silent_model = Model::fromString(R"(<robot name="silent"><link name="a"/></robot>)");
    EXPECT_EQ(silent_model.getName(), "silent");

    const Rotation from_xyzw = Rotation::fromXYZW(0.0, 0.0, std::sin(0.5), std::cos(0.5));
    const Rotation from_wxyz = Rotation::fromWXYZ(std::cos(0.5), 0.0, 0.0, std::sin(0.5));
    EXPECT_NEAR(from_xyzw.x, from_wxyz.x, 1e-12);
    EXPECT_NEAR(from_xyzw.y, from_wxyz.y, 1e-12);
    EXPECT_NEAR(from_xyzw.z, from_wxyz.z, 1e-12);
    EXPECT_NEAR(from_xyzw.w, from_wxyz.w, 1e-12);

    const Pose urdf_pose { Vector3 { 1.25, -2.5, 3.75 }, from_wxyz };
    const mar::tf::Transform<double> tf_val = toTFTransform<double>(urdf_pose);
    EXPECT_NEAR(tf_val.translation.x, 1.25, 1e-12);
    EXPECT_NEAR(tf_val.translation.y, -2.5, 1e-12);
    EXPECT_NEAR(tf_val.translation.z, 3.75, 1e-12);
    EXPECT_NEAR(tf_val.rotation.w, std::cos(0.5), 1e-12);
    EXPECT_NEAR(tf_val.rotation.z, std::sin(0.5), 1e-12);

    const Pose back = fromTFTransform(tf_val);
    EXPECT_NEAR(back.position.x, 1.25, 1e-12);
    EXPECT_NEAR(back.position.y, -2.5, 1e-12);
    EXPECT_NEAR(back.position.z, 3.75, 1e-12);
    EXPECT_NEAR(back.rotation.w, std::cos(0.5), 1e-12);
    EXPECT_NEAR(back.rotation.z, std::sin(0.5), 1e-12);
}
} // namespace
