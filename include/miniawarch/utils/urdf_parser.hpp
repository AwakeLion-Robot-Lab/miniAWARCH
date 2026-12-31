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
//
// The DOM and parser are adapted from ros/urdfdom and ros/urdfdom_headers
// (Copyright Willow Garage and Open Source Robotics Foundation), and
// BenjaminNavarro/urdfdomcpp (Copyright 2020 Benjamin Navarro), BSD-3-Clause.
// The third-party license terms follow before the implementation.

#ifndef UTILS__URDF_PARSER_HPP
#define UTILS__URDF_PARSER_HPP

// C++ standard library
#include <array>
#include <concepts>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

// TinyXML2 library
#include <tinyxml2.h>

// miniAWARCH library
#include "miniawarch/utils/logger.hpp"
#include "miniawarch/utils/tf_traits.hpp"

namespace mar {
namespace utils {
    /*** @brief URDF 1.0 model and XML parsing utilities. */
    namespace urdf {
        /*** @brief Invalid URDF input. */
        class ParseError: public std::runtime_error {
        public:
            using std::runtime_error::runtime_error;
        };

        /*** @brief Unsigned major and minor URDF version numbers. */
        class Version final {
        public:
            /***
             * @brief Parse major.minor, defaulting to 1.0 for a null attribute.
             * @throw ParseError if either component is missing or invalid.
             */
            explicit Version(const char* attr = nullptr);

            /*** @brief Return the major version. */
            [[nodiscard]] std::uint32_t getMajor() const noexcept;
            /*** @brief Return the minor version. */
            [[nodiscard]] std::uint32_t getMinor() const noexcept;
            /*** @brief Compare both version components. */
            [[nodiscard]] bool equal(std::uint32_t major, std::uint32_t minor) const noexcept;

        private:
            /*** @brief Major version, defaulting to 1. */
            std::uint32_t major_ { 1 };
            /*** @brief Minor version, defaulting to 0. */
            std::uint32_t minor_ {};
        };

        /*** @brief Cartesian vector with three double-precision components. */
        struct Vector3 {
            double x {};
            double y {};
            double z {};

            /*** @brief Reset the components to zero. */
            void clear() noexcept;
            /*** @brief Parse three whitespace-separated numbers. @throw ParseError on bad input. */
            void init(std::string_view str);
            /*** @brief Add the corresponding components. */
            [[nodiscard]] Vector3 operator+(const Vector3& other) const noexcept;
            /*** @brief Compare corresponding components exactly. */
            [[nodiscard]] bool operator==(const Vector3& other) const noexcept = default;
        };

        /*** @brief Quaternion in x, y, z, w order, initialized to the identity. */
        struct Rotation {
            double x {};
            double y {};
            double z {};
            double w { 1 };

            /***
             * @brief Construct and normalize a rotation from explicit `(x, y, z, w)` components.
             */
            [[nodiscard]] static Rotation
            fromXYZW(double qx, double qy, double qz, double qw) noexcept;
            /***
             * @brief Construct and normalize a rotation from Hamilton `(w, x, y, z)` components.
             */
            [[nodiscard]] static Rotation
            fromWXYZ(double qw, double qx, double qy, double qz) noexcept;
            /*** @brief Reset to the identity rotation. */
            void clear() noexcept;
            /*** @brief Parse roll, pitch and yaw in radians. @throw ParseError on bad input. */
            void init(std::string_view str);
            /*** @brief Normalize the quaternion, mapping zero or non-finite inputs to identity. */
            void normalize() noexcept;
            /*** @brief Copy the x, y, z and w quaternion components to the outputs. */
            void getQuaternion(double& qx, double& qy, double& qz, double& qw) const noexcept;
            /*** @brief Extract fixed-axis roll, pitch and yaw in radians. */
            void getRPY(double& roll, double& pitch, double& yaw) const noexcept;
            /*** @brief Set and normalize the supplied quaternion. */
            void setFromQuaternion(double qx, double qy, double qz, double qw) noexcept;
            /*** @brief Set the fixed-axis roll, pitch and yaw in radians. */
            void setFromRPY(double roll, double pitch, double yaw) noexcept;
            /***
             * @brief Return the quaternion inverse, mapping zero or non-finite inputs to identity.
             */
            [[nodiscard]] Rotation getInverse() const noexcept;
            /*** @brief Compose rotations using the Hamilton product. */
            [[nodiscard]] Rotation operator*(const Rotation& other) const noexcept;
            /*** @brief Apply this rotation to a vector. */
            [[nodiscard]] Vector3 operator*(const Vector3& vector) const noexcept;
        };

        /*** @brief Position and orientation of a frame. */
        struct Pose {
            Vector3 position;
            Rotation rotation;

            /*** @brief Reset to the identity pose. */
            void clear() noexcept;
        };

        /***
         * @brief Convert a URDF `(x, y, z, w)` rotation into a normalized `mar::tf::Rotation`
         *        `(w, x, y, z)`.
         */
        template<tf::ScalarCpt ScalarT = double>
        [[nodiscard]] tf::Rotation<ScalarT> toTFRotation(const Rotation& rot) noexcept;

        /***
         * @brief Convert a `mar::tf::Rotation` `(w, x, y, z)` into a normalized URDF
         *        `(x, y, z, w)` rotation.
         */
        template<tf::ScalarCpt ScalarT = double>
        [[nodiscard]] Rotation fromTFRotation(const tf::Rotation<ScalarT>& rot) noexcept;

        /***
         * @brief Convert a URDF `Pose` into a `mar::tf::Transform` (`(x,y,z,w)` -> `(w,x,y,z)`).
         */
        template<tf::ScalarCpt ScalarT = double>
        [[nodiscard]] tf::Transform<ScalarT> toTFTransform(const Pose& pose) noexcept;

        /***
         * @brief Convert a `mar::tf::Transform` into a URDF `Pose` (`(w,x,y,z)` -> `(x,y,z,w)`).
         */
        template<tf::ScalarCpt ScalarT = double>
        [[nodiscard]] Pose fromTFTransform(const tf::Transform<ScalarT>& tf_val) noexcept;

        /*** @brief Red, green, blue and alpha components in [0, 1]. */
        struct Color {
            float r {};
            float g {};
            float b {};
            float a { 1 };

            /*** @brief Reset to opaque black. */
            void clear() noexcept;
            /*** @brief Parse four RGBA components. @throw ParseError on invalid input. */
            void init(std::string_view str);
        };

        /*** @brief Linear and angular velocity vectors. */
        struct Twist {
            Vector3 linear;
            Vector3 angular;

            /*** @brief Reset both vectors to zero. */
            void clear() noexcept;
        };

        /*** @brief Polymorphic URDF 1.0 geometry. */
        struct Geometry {
            /*** @brief Supported geometry primitives and mesh. */
            enum class Type { Sphere, Box, Cylinder, Mesh };
            Type type;

            /*** @brief Destroy a geometry through its base pointer. */
            virtual ~Geometry() = default;

        protected:
            /*** @brief Initialize the geometry discriminator. */
            explicit Geometry(Type kind) noexcept: type(kind) {}
        };

        /*** @brief Sphere with a radius in meters. */
        struct Sphere: Geometry {
            /*** @brief Construct a sphere record. */
            Sphere() noexcept: Geometry(Type::Sphere) {}
            double radius {};
            /*** @brief Reset the radius to zero. */
            void clear() noexcept;
        };

        /*** @brief Box with dimensions along the three axes in meters. */
        struct Box: Geometry {
            /*** @brief Construct a box record. */
            Box() noexcept: Geometry(Type::Box) {}
            Vector3 dim;
            /*** @brief Reset the dimensions to zero. */
            void clear() noexcept;
        };

        /*** @brief Cylinder with length along its local z axis. */
        struct Cylinder: Geometry {
            /*** @brief Construct a cylinder record. */
            Cylinder() noexcept: Geometry(Type::Cylinder) {}
            double length {};
            double radius {};
            /*** @brief Reset the length and radius to zero. */
            void clear() noexcept;
        };

        /*** @brief Mesh resource and per-axis scale. */
        struct Mesh: Geometry {
            /*** @brief Construct a mesh record with unit scale. */
            Mesh(): Geometry(Type::Mesh) {}
            std::string filename;
            Vector3 scale { 1, 1, 1 };
            /*** @brief Remove the filename and restore unit scale. */
            void clear() noexcept;
        };

        /*** @brief Named appearance described by a color, a texture, or both. */
        struct Material {
            std::string name;
            std::string texture_filename;
            Color color;

            /*** @brief Reset the material record. */
            void clear() noexcept;
        };

        /*** @brief Center-of-mass frame, mass, and symmetric inertia tensor. */
        struct Inertial {
            Pose origin;
            double mass {};
            double ixx {};
            double ixy {};
            double ixz {};
            double iyy {};
            double iyz {};
            double izz {};

            /*** @brief Reset the inertial record. */
            void clear() noexcept;
        };

        /*** @brief Shared ownership of a geometry. */
        using GeometrySharedPtr = std::shared_ptr<Geometry>;
        using GeometryConstSharedPtr = std::shared_ptr<const Geometry>;
        using GeometryWeakPtr = std::weak_ptr<Geometry>;
        /*** @brief Ownership and observer types for concrete geometries. */
        using SphereSharedPtr = std::shared_ptr<Sphere>;
        using SphereConstSharedPtr = std::shared_ptr<const Sphere>;
        using SphereWeakPtr = std::weak_ptr<Sphere>;
        using BoxSharedPtr = std::shared_ptr<Box>;
        using BoxConstSharedPtr = std::shared_ptr<const Box>;
        using BoxWeakPtr = std::weak_ptr<Box>;
        using CylinderSharedPtr = std::shared_ptr<Cylinder>;
        using CylinderConstSharedPtr = std::shared_ptr<const Cylinder>;
        using CylinderWeakPtr = std::weak_ptr<Cylinder>;
        using MeshSharedPtr = std::shared_ptr<Mesh>;
        using MeshConstSharedPtr = std::shared_ptr<const Mesh>;
        using MeshWeakPtr = std::weak_ptr<Mesh>;
        /*** @brief Shared ownership of a named material. */
        using MaterialSharedPtr = std::shared_ptr<Material>;
        /*** @brief Shared read-only access to a named material. */
        using MaterialConstSharedPtr = std::shared_ptr<const Material>;
        using MaterialWeakPtr = std::weak_ptr<Material>;
        /*** @brief Shared ownership of link inertia. */
        using InertialSharedPtr = std::shared_ptr<Inertial>;
        using InertialConstSharedPtr = std::shared_ptr<const Inertial>;
        using InertialWeakPtr = std::weak_ptr<Inertial>;

        /*** @brief Render geometry, pose and resolved material for a link. */
        struct Visual {
            Pose origin;
            GeometrySharedPtr geometry;
            std::string material_name;
            MaterialSharedPtr material;
            std::string name;

            /*** @brief Reset the visual record. */
            void clear() noexcept;
        };

        /*** @brief Collision geometry and pose for a link. */
        struct Collision {
            Pose origin;
            GeometrySharedPtr geometry;
            std::string name;

            /*** @brief Reset the collision record. */
            void clear() noexcept;
        };

        /*** @brief Shared ownership of a visual element. */
        using VisualSharedPtr = std::shared_ptr<Visual>;
        using VisualConstSharedPtr = std::shared_ptr<const Visual>;
        using VisualWeakPtr = std::weak_ptr<Visual>;
        /*** @brief Shared ownership of a collision element. */
        using CollisionSharedPtr = std::shared_ptr<Collision>;
        using CollisionConstSharedPtr = std::shared_ptr<const Collision>;
        using CollisionWeakPtr = std::weak_ptr<Collision>;
        /*** @brief Shared optional scalar for calibration edges. */
        using DoubleSharedPtr = std::shared_ptr<double>;

        /*** @brief Joint damping and friction coefficients. */
        struct JointDynamics {
            double damping {};
            double friction {};
            /*** @brief Reset both coefficients to zero. */
            void clear() noexcept;
        };

        /*** @brief Joint position, effort and velocity limits. */
        struct JointLimits {
            double lower {};
            double upper {};
            double effort {};
            double velocity {};
            /*** @brief Reset all limits to zero. */
            void clear() noexcept;
        };

        /*** @brief Soft position limits and safety controller gains. */
        struct JointSafety {
            double soft_upper_limit {};
            double soft_lower_limit {};
            double k_position {};
            double k_velocity {};
            /*** @brief Reset the safety settings. */
            void clear() noexcept;
        };

        /*** @brief Calibration reference and optional trigger positions. */
        struct JointCalibration {
            double reference_position {};
            DoubleSharedPtr rising;
            DoubleSharedPtr falling;
            /*** @brief Reset the reference and release the trigger positions. */
            void clear() noexcept;
        };

        /*** @brief Affine relation to another joint's position. */
        struct JointMimic {
            double offset {};
            double multiplier { 1 };
            std::string joint_name;
            /*** @brief Reset the offset, multiplier, and joint reference. */
            void clear() noexcept;
        };

        /*** @brief Shared ownership of joint dynamics. */
        using JointDynamicsSharedPtr = std::shared_ptr<JointDynamics>;
        using JointDynamicsConstSharedPtr = std::shared_ptr<const JointDynamics>;
        using JointDynamicsWeakPtr = std::weak_ptr<JointDynamics>;
        /*** @brief Shared ownership of joint limits. */
        using JointLimitsSharedPtr = std::shared_ptr<JointLimits>;
        using JointLimitsConstSharedPtr = std::shared_ptr<const JointLimits>;
        using JointLimitsWeakPtr = std::weak_ptr<JointLimits>;
        /*** @brief Shared ownership of joint safety settings. */
        using JointSafetySharedPtr = std::shared_ptr<JointSafety>;
        using JointSafetyConstSharedPtr = std::shared_ptr<const JointSafety>;
        using JointSafetyWeakPtr = std::weak_ptr<JointSafety>;
        /*** @brief Shared ownership of joint calibration. */
        using JointCalibrationSharedPtr = std::shared_ptr<JointCalibration>;
        using JointCalibrationConstSharedPtr = std::shared_ptr<const JointCalibration>;
        using JointCalibrationWeakPtr = std::weak_ptr<JointCalibration>;
        /*** @brief Shared ownership of a joint mimic relation. */
        using JointMimicSharedPtr = std::shared_ptr<JointMimic>;
        using JointMimicConstSharedPtr = std::shared_ptr<const JointMimic>;
        using JointMimicWeakPtr = std::weak_ptr<JointMimic>;

        /*** @brief Joint connecting a parent link frame to a child link frame. */
        struct Joint {
            /*** @brief Supported joint motions and the uninitialized state. */
            enum class Type { Unknown, Revolute, Continuous, Prismatic, Floating, Planar, Fixed };

            std::string name;
            Type type { Type::Unknown };
            Vector3 axis;
            std::string child_link_name;
            std::string parent_link_name;
            Pose parent_to_joint_origin_transform;
            JointDynamicsSharedPtr dynamics;
            JointLimitsSharedPtr limits;
            JointSafetySharedPtr safety;
            JointCalibrationSharedPtr calibration;
            JointMimicSharedPtr mimic;

            /*** @brief Reset the joint record. */
            void clear() noexcept;
        };

        struct Link;
        /*** @brief Shared ownership of a link. */
        using LinkSharedPtr = std::shared_ptr<Link>;
        /*** @brief Shared read-only access to a link. */
        using LinkConstSharedPtr = std::shared_ptr<const Link>;
        /*** @brief Non-owning link reference. */
        using LinkWeakPtr = std::weak_ptr<Link>;
        /*** @brief Shared ownership of a joint. */
        using JointSharedPtr = std::shared_ptr<Joint>;
        /*** @brief Shared read-only access to a joint. */
        using JointConstSharedPtr = std::shared_ptr<const Joint>;
        /*** @brief Non-owning joint reference. */
        using JointWeakPtr = std::weak_ptr<Joint>;

        /*** @brief Rigid body with geometry, inertia, and kinematic tree connections. */
        struct Link {
            std::string name;
            InertialSharedPtr inertial;
            /*** @brief First visual, also stored in visual_array. */
            VisualSharedPtr visual;
            /*** @brief First collision, also stored in collision_array. */
            CollisionSharedPtr collision;
            std::vector<CollisionSharedPtr> collision_array;
            std::vector<VisualSharedPtr> visual_array;
            JointSharedPtr parent_joint;
            std::vector<JointSharedPtr> child_joints;
            std::vector<LinkSharedPtr> child_links;

            /*** @brief Return the parent if it is still alive. */
            [[nodiscard]] LinkSharedPtr getParent() const noexcept;
            /*** @brief Set a non-owning parent link. */
            void setParent(const LinkSharedPtr& parent) noexcept;
            /*** @brief Reset the link record and release its tree connections. */
            void clear() noexcept;

        private:
            /*** @brief Parent back-reference, weak to avoid cyclic ownership. */
            LinkWeakPtr parent_link_;
        };

        /***
         * @brief Shallow URDF model with shared ownership of DOM records.
         * @details Concurrent reads are supported while the model and shared records are unchanged.
         */
        class Model {
        public:
            /*** @brief Named links indexed by name. */
            using LinkMap = std::map<std::string, LinkSharedPtr, std::less<>>;
            /*** @brief Named joints indexed by name. */
            using JointMap = std::map<std::string, JointSharedPtr, std::less<>>;
            /*** @brief Named materials indexed by name. */
            using MaterialMap = std::map<std::string, MaterialSharedPtr, std::less<>>;
            /*** @brief Mapping from child link name to parent link name. */
            using ParentLinkTree = std::map<std::string, std::string>;

            /***
             * @brief Parse and validate a URDF 1.0 XML document.
             * @param xml_text Complete XML document.
             * @param logger Diagnostic destination, or null for silence.
             * @return Parsed model with its kinematic tree.
             * @throw ParseError if the document or tree is invalid.
             */
            [[nodiscard]] static Model
            fromString(std::string_view xml_text, Logger* logger = nullptr);
            /***
             * @brief Parse a URDF 1.0 model from a regular file and retain its path.
             * @param file_path Source file.
             * @param logger Diagnostic destination, or null for silence.
             * @return Parsed model with its kinematic tree.
             * @throw ParseError if reading or parsing the file fails.
             */
            [[nodiscard]] static Model
            fromFile(const std::filesystem::path& file_path, Logger* logger = nullptr);

            /*** @brief Return the robot name. */
            [[nodiscard]] const std::string& getName() const noexcept;
            /*** @brief Return the source path, empty for a model parsed from memory. */
            [[nodiscard]] const std::filesystem::path& getFilePath() const noexcept;
            /*** @brief Return the root link, or null for an empty model. */
            [[nodiscard]] LinkConstSharedPtr getRoot() const noexcept;
            /*** @brief Look up a link by name, returning null if absent. */
            [[nodiscard]] LinkConstSharedPtr getLink(std::string_view name) const noexcept;
            /*** @brief Append the model's links to the supplied vector. */
            void getLinks(std::vector<LinkSharedPtr>& links) const;
            /*** @brief Look up a joint by name, returning null if absent. */
            [[nodiscard]] JointConstSharedPtr getJoint(std::string_view name) const noexcept;
            /*** @brief Look up a material by name, returning null if absent. */
            [[nodiscard]] MaterialConstSharedPtr getMaterial(std::string_view name) const noexcept;
            /*** @brief Return the link index. */
            [[nodiscard]] const LinkMap& getLinks() const noexcept;
            /*** @brief Return the joint index. */
            [[nodiscard]] const JointMap& getJoints() const noexcept;
            /*** @brief Return the material index. */
            [[nodiscard]] const MaterialMap& getMaterials() const noexcept;
            /*** @brief Release the model's DOM and source path. */
            void clear() noexcept;
            /***
             * @brief Validate the joint topology, wire links, and replace the child-to-parent map.
             * @throw ParseError if joint endpoints do not form a single connected tree.
             */
            void initTree(ParentLinkTree& parent_link_tree);
            /***
             * @brief Validate the child-to-parent map and set the root link.
             * @throw ParseError if the map does not describe a single connected tree.
             */
            void initRoot(const ParentLinkTree& parent_link_tree);

        private:
            /*** @brief Find and validate the unique root without changing the DOM. */
            [[nodiscard]] LinkSharedPtr findRoot(const ParentLinkTree& parent_link_tree) const;
            /*** @brief Parsed XML robot name. */
            std::string name_;
            /*** @brief Original path supplied to fromFile. */
            std::filesystem::path file_path_;
            /*** @brief Owning index of parsed links. */
            LinkMap links_;
            /*** @brief Owning index of parsed joints. */
            JointMap joints_;
            /*** @brief Owning index of global and inline material definitions. */
            MaterialMap materials_;
            /*** @brief Root of the wired link tree. */
            LinkSharedPtr root_link_;
        };

        /*** @brief Polymorphic camera or ray sensor description. */
        struct VisualSensor {
            /*** @brief Supported sensor types. */
            enum class Type { Camera, Ray };
            Type type;
            /*** @brief Destroy a sensor through its base pointer. */
            virtual ~VisualSensor() = default;

        protected:
            /*** @brief Initialize the concrete sensor discriminator. */
            explicit VisualSensor(Type kind) noexcept: type(kind) {}
        };

        /*** @brief Camera image format, field of view, and clipping distances. */
        struct Camera: VisualSensor {
            /*** @brief Construct a camera record. */
            Camera(): VisualSensor(Type::Camera) {}
            unsigned int width {};
            unsigned int height {};
            std::string format;
            double hfov {};
            double near {};
            double far {};
            /*** @brief Reset the camera record. */
            void clear() noexcept;
        };

        /*** @brief Ray sensor scan parameters for the two scan axes. */
        struct Ray: VisualSensor {
            /*** @brief Construct a ray record with one sample per axis. */
            Ray() noexcept: VisualSensor(Type::Ray) {}
            unsigned int horizontal_samples { 1 };
            double horizontal_resolution { 1 };
            double horizontal_min_angle {};
            double horizontal_max_angle {};
            unsigned int vertical_samples { 1 };
            double vertical_resolution { 1 };
            double vertical_min_angle {};
            double vertical_max_angle {};
            /*** @brief Restore the default scan parameters. */
            void clear() noexcept;
        };

        /*** @brief Shared ownership of a camera or ray sensor description. */
        using VisualSensorSharedPtr = std::shared_ptr<VisualSensor>;
        using VisualSensorConstSharedPtr = std::shared_ptr<const VisualSensor>;
        using VisualSensorWeakPtr = std::weak_ptr<VisualSensor>;
        /*** @brief Ownership and observer types for concrete sensors. */
        using CameraSharedPtr = std::shared_ptr<Camera>;
        using CameraConstSharedPtr = std::shared_ptr<const Camera>;
        using CameraWeakPtr = std::weak_ptr<Camera>;
        using RaySharedPtr = std::shared_ptr<Ray>;
        using RayConstSharedPtr = std::shared_ptr<const Ray>;
        using RayWeakPtr = std::weak_ptr<Ray>;
        /*** @brief Sensor pose, update rate, and link association. */
        struct Sensor {
            std::string name;
            double update_rate {};
            Pose origin;
            VisualSensorSharedPtr sensor;
            std::string parent_link_name;

            /*** @brief Return the associated link if it is still alive. */
            [[nodiscard]] LinkSharedPtr getParent() const noexcept;
            /*** @brief Set a non-owning reference to the associated link. */
            void setParent(const LinkSharedPtr& parent) noexcept;
            /*** @brief Reset the sensor record and release its link reference. */
            void clear() noexcept;

        private:
            /*** @brief Optional non-owning parent link. */
            LinkWeakPtr parent_link_;
        };

        /*** @brief Ownership and observer types for a sensor record. */
        using SensorSharedPtr = std::shared_ptr<Sensor>;
        using SensorConstSharedPtr = std::shared_ptr<const Sensor>;
        using SensorWeakPtr = std::weak_ptr<Sensor>;

        /*** @brief Timestamp expressed as signed seconds and normalized nanoseconds. */
        struct Time {
            std::int32_t sec {};
            std::int32_t nsec {};
            /*** @brief Set time from seconds. @throw ParseError for out-of-range timestamps. */
            void set(double seconds);
            /*** @brief Convert the timestamp to seconds. */
            operator double() const noexcept;
            /*** @brief Reset the timestamp to zero. */
            void clear() noexcept;
        };

        /*** @brief Position, velocity and effort measurements for a named joint. */
        struct JointState {
            std::string joint;
            std::vector<double> position;
            std::vector<double> velocity;
            std::vector<double> effort;
            /*** @brief Reset the joint state. */
            void clear() noexcept;
        };

        /*** @brief Shared ownership of a joint state. */
        using JointStateSharedPtr = std::shared_ptr<JointState>;
        using JointStateConstSharedPtr = std::shared_ptr<const JointState>;
        using JointStateWeakPtr = std::weak_ptr<JointState>;
        /*** @brief Named, timestamped collection of joint states. */
        struct ModelState {
            std::string name;
            Time time_stamp;
            std::vector<JointStateSharedPtr> joint_states;
            /*** @brief Reset the model state. */
            void clear() noexcept;
        };

        /*** @brief Ownership and observer types for a model state. */
        using ModelStateSharedPtr = std::shared_ptr<ModelState>;
        using ModelStateConstSharedPtr = std::shared_ptr<const ModelState>;
        using ModelStateWeakPtr = std::weak_ptr<ModelState>;

        /***
         * @brief Parse xyz and rpy attributes, using the identity pose for a null element.
         * @return True on success. Invalid input is logged and leaves pose unchanged.
         */
        bool parsePose(Pose& pose, const tinyxml2::XMLElement* xml, Logger* logger = &getLogger());
        /***
         * @brief Parse linear and angular attributes, using zero vectors for a null element.
         * @return True on success. Invalid input is logged and leaves twist unchanged.
         */
        bool
        parseTwist(Twist& twist, const tinyxml2::XMLElement* xml, Logger* logger = &getLogger());
        /***
         * @brief Parse a camera or ray sensor.
         * @return True on success. Invalid input is logged and leaves sensor unchanged.
         */
        bool
        parseSensor(Sensor& sensor, const tinyxml2::XMLElement* xml, Logger* logger = &getLogger());
        /***
         * @brief Parse a timestamp and the joint states in XML order.
         * @return True on success. Invalid input is logged and leaves the state unchanged.
         */
        bool parseModelState(
            ModelState& ms,
            const tinyxml2::XMLElement* xml,
            Logger* logger = &getLogger()
        );
        /***
         * @brief Parse a finite double using the classic locale after trimming ASCII whitespace.
         * @throw ParseError if input is empty, out of range, or has trailing characters.
         */
        [[nodiscard]] double parseDouble(std::string_view str);

        /***
         * @brief constraint satisfied by `mar::tf::Link` tag types exposing a non-empty `kName`
         * @tparam LinkT candidate coordinate frame tag type
         */
        template<typename LinkT>
        concept NamedLinkCpt = tf::LinkCpt<LinkT> && requires {
            { LinkT::kName } -> std::convertible_to<std::string_view>;
            requires !std::string_view(LinkT::kName).empty();
        };

        /***
         * @brief trivially copyable kinematic descriptor extracted from a URDF joint for
         *        allocation-free runtime evaluation
         * @tparam ScalarT unqualified floating-point scalar type (`float` or `double`)
         * @details caches the validated `parent_to_joint_origin_transform`, unit-normalized joint
         *          axis in the joint frame, joint motion type, and optional position limits so
         *          real-time loops can evaluate `Parent -> Child` transforms without touching the
         *          URDF DOM.
         */
        template<tf::ScalarCpt ScalarT = double>
        struct JointKinematics {
            using Scalar = ScalarT;
            using Transform = tf::Transform<Scalar>;
            using Translation = tf::Translation<Scalar>;
            using Rotation = tf::Rotation<Scalar>;

            Joint::Type type { Joint::Type::Fixed };
            Transform origin {};
            std::array<Scalar, 3U> axis { Scalar(1), Scalar(0), Scalar(0) };
            bool has_limits { false };
            Scalar lower { Scalar(0) };
            Scalar upper { Scalar(0) };

            /***
             * @brief check whether `position` is finite and within `[lower, upper]` when limited
             * @param position joint coordinate (radians or meters)
             */
            [[nodiscard]] bool isWithinLimits(Scalar position) const noexcept;

            /***
             * @brief evaluate the canonical `Parent -> Child` transform at joint coordinate
             *        `position`
             * @param position joint angle in radians (`Continuous`/`Revolute`) or displacement in
             *        meters (`Prismatic`); ignored for `Fixed` joints
             * @return rigid-body `Parent -> Child` transform
             */
            [[nodiscard]] Transform evaluate(Scalar position = Scalar(0)) const noexcept;
        };

        static_assert(std::is_trivially_copyable_v<JointKinematics<double>>);
        static_assert(std::is_trivially_copyable_v<JointKinematics<float>>);

        /***
         * @brief extract validated kinematic parameters from a parsed URDF joint
         * @tparam ScalarT floating-point scalar type (`float` or `double`)
         * @param joint parsed URDF joint descriptor
         * @return validated `JointKinematics<ScalarT>` ready for zero-allocation evaluation
         * @throw ParseError if joint type is unsupported, origin/axis/limits are non-finite or
         *        overflow `ScalarT`, movable axis is zero-length, or limits are invalid
         */
        template<tf::ScalarCpt ScalarT = double>
        [[nodiscard]] JointKinematics<ScalarT> extractJointKinematics(const Joint& joint);

        /***
         * @brief look up a joint by its child link name in `model` and extract its kinematics
         * @tparam ScalarT floating-point scalar type (`float` or `double`)
         * @param model parsed URDF model
         * @param child_link_name child link name in `model`
         * @param expected_parent_name optional expected parent link name; verified when non-empty
         * @return validated `JointKinematics<ScalarT>`
         * @throw ParseError if link or parent joint is missing, parent mismatches, or joint
         *        parameters are invalid
         */
        template<tf::ScalarCpt ScalarT = double>
        [[nodiscard]] JointKinematics<ScalarT> extractJointKinematics(
            const Model& model,
            std::string_view child_link_name,
            std::string_view expected_parent_name = {}
        );

        /***
         * @brief extract and validate joint kinematics for a compile-time `mar::tf` child link
         * @tparam ChildT child coordinate frame tag satisfying `NamedLinkCpt` and
         *         `tf::ChildLinkCpt` with a named parent link
         * @param model parsed URDF model
         * @return validated `JointKinematics<typename ChildT::Scalar>`
         * @throw ParseError if the link edge is absent, parent mismatches, joint mutability
         *        contradicts `mar::tf::Joint<ChildT>`, or joint parameters are invalid
         */
        template<tf::ChildLinkCpt ChildT>
            requires NamedLinkCpt<ChildT> && NamedLinkCpt<typename tf::Joint<ChildT>::Parent>
        [[nodiscard]] JointKinematics<typename ChildT::Scalar> extractJointKinematics(
            const Model& model
        );

        /***
         * @brief validate and evaluate a single URDF joint transform at coordinate `position`
         * @tparam ScalarT floating-point scalar type (`float` or `double`)
         * @param joint parsed URDF joint descriptor
         * @param position joint coordinate (radians for rotational joints, meters for prismatic)
         * @return canonical `Parent -> Child` transform
         * @throw ParseError if `position` is non-finite or joint parameters are invalid
         */
        template<tf::ScalarCpt ScalarT = double>
        [[nodiscard]] tf::Transform<ScalarT>
        computeJointTransform(const Joint& joint, ScalarT position = ScalarT(0));

        /***
         * @brief populate a compile-time fixed `mar::tf::TransformTree<ChildTs...>` directly from
         *        a parsed URDF model
         * @tparam ChildTs distinct named child links whose `mar::tf::Joint<ChildT>` is fixed
         * @param model parsed URDF model providing fixed extrinsic origins
         * @return populated `mar::tf::TransformTree<ChildTs...>`
         * @throw ParseError if any edge is missing, has a mismatched parent, is not a `Fixed`
         *        joint, or has a non-finite or overflowing origin transform
         */
        template<tf::ChildLinkCpt... ChildTs>
            requires(
                sizeof...(ChildTs) > 0U
                && tf::details::kAreTypesUnique<ChildTs...> && (NamedLinkCpt<ChildTs> && ...)
                && (NamedLinkCpt<typename tf::Joint<ChildTs>::Parent> && ...)
                && (tf::FixedJointCpt<typename tf::Joint<ChildTs>::Parent, ChildTs> && ...)
                && (std::constructible_from<tf::Joint<ChildTs>, const typename ChildTs::Transform&>
                    && ...)
            )
        [[nodiscard]] tf::TransformTree<ChildTs...> makeStaticTreeFromURDF(const Model& model);
    } // namespace urdf
} // namespace utils

namespace urdf = utils::urdf;

namespace tf {
    using utils::urdf::computeJointTransform;
    using utils::urdf::extractJointKinematics;
    using utils::urdf::JointKinematics;
    using utils::urdf::makeStaticTreeFromURDF;
    using utils::urdf::NamedLinkCpt;
} // namespace tf
} // namespace mar

#include "miniawarch/impl/utils/urdf_parser_impl.hpp"

#endif //! UTILS__URDF_PARSER_HPP
