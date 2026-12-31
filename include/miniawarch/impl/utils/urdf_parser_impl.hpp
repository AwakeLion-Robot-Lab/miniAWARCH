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
// Third-party license for portions adapted from ros/urdfdom, ros/urdfdom_headers,
// and BenjaminNavarro/urdfdomcpp (BSD-3-Clause).
//
// Copyright (c) 2008, Willow Garage, Inc.
// Copyright (c) 2016, Open Source Robotics Foundation (OSRF)
// Copyright (c) 2020, Benjamin Navarro
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright notice,
//   this list of conditions and the following disclaimer in the documentation
//   and/or other materials provided with the distribution.
// * Neither the name of the copyright holder nor the names of its contributors
//   may be used to endorse or promote products derived from this software
//   without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef IMPL__UTILS__URDF_PARSER_IMPL_HPP
#define IMPL__UTILS__URDF_PARSER_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <fstream>
#include <limits>
#include <locale>
#include <sstream>
#include <system_error>
#include <utility>

// miniAWARCH library
#include "miniawarch/utils/urdf_parser.hpp"

namespace mar {
namespace utils {
    namespace urdf {
        /*** @brief Numeric, XML and DOM construction helpers. */
        namespace details {
            inline constexpr std::string_view kAsciiWhitespace = " \t\r\n";

            [[nodiscard]] inline std::string_view trimAsciiWhitespace(
                std::string_view text
            ) noexcept
            {
                const auto first = text.find_first_not_of(kAsciiWhitespace);
                if (first == std::string_view::npos)
                {
                    return {};
                }
                const auto last = text.find_last_not_of(kAsciiWhitespace);
                return text.substr(first, last - first + 1);
            }

            template<typename UInt>
            inline UInt parseUnsignedExact(std::string_view text)
            {
                if (text.empty())
                {
                    throw ParseError("Missing unsigned integer");
                }

                UInt value {};
                const char* end = text.data() + text.size();
                const auto result = std::from_chars(text.data(), end, value);
                if (result.ec != std::errc {} || result.ptr != end)
                {
                    throw ParseError("Invalid unsigned integer: " + std::string(text));
                }
                return value;
            }

            template<typename UInt>
            inline UInt parseUnsigned(std::string_view text)
            {
                return parseUnsignedExact<UInt>(trimAsciiWhitespace(text));
            }

            template<std::size_t Size>
            inline std::array<double, Size> parseComponents(std::string_view text)
            {
                std::istringstream input { std::string(text) };
                input.imbue(std::locale::classic());
                std::array<double, Size> values {};
                std::string component;
                for (auto& value: values)
                {
                    if (!(input >> component))
                    {
                        throw ParseError("Expected " + std::to_string(Size) + " components");
                    }
                    value = parseDouble(component);
                }
                if (input >> component)
                {
                    throw ParseError("Expected " + std::to_string(Size) + " components");
                }
                return values;
            }
        } // namespace details

        inline Version::Version(const char* attr)
        {
            if (attr == nullptr)
            {
                return;
            }
            const std::string_view value(attr);
            const auto dot = value.find('.');
            if (dot == std::string_view::npos)
            {
                throw ParseError("Expected URDF version in major.minor form");
            }
            major_ = details::parseUnsignedExact<std::uint32_t>(value.substr(0, dot));
            minor_ = details::parseUnsignedExact<std::uint32_t>(value.substr(dot + 1));
        }

        inline std::uint32_t Version::getMajor() const noexcept
        {
            return major_;
        }

        inline std::uint32_t Version::getMinor() const noexcept
        {
            return minor_;
        }

        inline bool Version::equal(std::uint32_t major, std::uint32_t minor) const noexcept
        {
            return major_ == major && minor_ == minor;
        }

        inline double parseDouble(std::string_view str)
        {
            const std::string_view trimmed = details::trimAsciiWhitespace(str);
            if (trimmed.empty())
            {
                throw ParseError("Invalid double: " + std::string(str));
            }
            std::istringstream input { std::string(trimmed) };
            input.imbue(std::locale::classic());
            double value {};
            if (!(input >> std::noskipws >> value) || !input.eof() || !std::isfinite(value))
            {
                throw ParseError("Invalid double: " + std::string(str));
            }
            return value;
        }

        inline void Vector3::clear() noexcept
        {
            *this = {};
        }

        inline void Vector3::init(std::string_view str)
        {
            const auto [vx, vy, vz] = details::parseComponents<3>(str);
            *this = { vx, vy, vz };
        }

        inline Vector3 Vector3::operator+(const Vector3& other) const noexcept
        {
            return { x + other.x, y + other.y, z + other.z };
        }

        inline Rotation
        Rotation::fromXYZW(double qx, double qy, double qz, double qw) noexcept
        {
            Rotation out {};
            out.setFromQuaternion(qx, qy, qz, qw);
            return out;
        }

        inline Rotation
        Rotation::fromWXYZ(double qw, double qx, double qy, double qz) noexcept
        {
            Rotation out {};
            out.setFromQuaternion(qx, qy, qz, qw);
            return out;
        }

        inline void Rotation::clear() noexcept
        {
            *this = {};
        }

        template<tf::ScalarCpt ScalarT>
        inline tf::Rotation<ScalarT> toTFRotation(const Rotation& rot) noexcept
        {
            Rotation norm = rot;
            norm.normalize();
            return tf::Rotation<ScalarT> {
                static_cast<ScalarT>(norm.w),
                static_cast<ScalarT>(norm.x),
                static_cast<ScalarT>(norm.y),
                static_cast<ScalarT>(norm.z),
            };
        }

        template<tf::ScalarCpt ScalarT>
        inline Rotation fromTFRotation(const tf::Rotation<ScalarT>& rot) noexcept
        {
            return Rotation::fromWXYZ(
                static_cast<double>(rot.w),
                static_cast<double>(rot.x),
                static_cast<double>(rot.y),
                static_cast<double>(rot.z)
            );
        }

        template<tf::ScalarCpt ScalarT>
        inline tf::Transform<ScalarT> toTFTransform(const Pose& pose) noexcept
        {
            return tf::Transform<ScalarT> {
                tf::Translation<ScalarT> {
                    static_cast<ScalarT>(pose.position.x),
                    static_cast<ScalarT>(pose.position.y),
                    static_cast<ScalarT>(pose.position.z),
                },
                toTFRotation<ScalarT>(pose.rotation),
            };
        }

        template<tf::ScalarCpt ScalarT>
        inline Pose fromTFTransform(const tf::Transform<ScalarT>& tf_val) noexcept
        {
            return Pose {
                Vector3 {
                    static_cast<double>(tf_val.translation.x),
                    static_cast<double>(tf_val.translation.y),
                    static_cast<double>(tf_val.translation.z),
                },
                fromTFRotation<ScalarT>(tf_val.rotation),
            };
        }

        inline void Rotation::init(std::string_view str)
        {
            const auto [roll, pitch, yaw] = details::parseComponents<3>(str);
            setFromRPY(roll, pitch, yaw);
        }

        inline void Rotation::normalize() noexcept
        {
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w))
            {
                clear();
                return;
            }
            const auto scale = std::max({ std::abs(x), std::abs(y), std::abs(z), std::abs(w) });
            if (scale == 0)
            {
                clear();
                return;
            }
            x /= scale;
            y /= scale;
            z /= scale;
            w /= scale;
            const auto norm = std::sqrt(x * x + y * y + z * z + w * w);
            if (!std::isfinite(norm) || norm == 0)
            {
                clear();
                return;
            }
            x /= norm;
            y /= norm;
            z /= norm;
            w /= norm;
        }

        inline void
        Rotation::getQuaternion(double& qx, double& qy, double& qz, double& qw) const noexcept
        {
            qx = x;
            qy = y;
            qz = z;
            qw = w;
        }

        inline void Rotation::getRPY(double& roll, double& pitch, double& yaw) const noexcept
        {
            auto q = *this;
            q.normalize();
            const auto sin_pitch = 2 * (q.w * q.y - q.x * q.z);
            const auto sin_roll = 2 * (q.w * q.x + q.y * q.z);
            const auto cos_roll = q.w * q.w - q.x * q.x - q.y * q.y + q.z * q.z;
            const auto cos_pitch = std::hypot(sin_roll, cos_roll);
            pitch = std::atan2(sin_pitch, cos_pitch);
            if (cos_pitch <= 4 * std::numeric_limits<double>::epsilon())
            {
                /* At the singularity, use zero roll and retain the coupled yaw. */
                roll = 0;
                yaw = std::atan2(
                    2 * (q.w * q.z - q.x * q.y),
                    q.w * q.w - q.x * q.x + q.y * q.y - q.z * q.z
                );
                return;
            }
            roll = std::atan2(sin_roll, cos_roll);
            yaw = std::atan2(
                2 * (q.w * q.z + q.x * q.y),
                q.w * q.w + q.x * q.x - q.y * q.y - q.z * q.z
            );
        }

        inline void Rotation::setFromQuaternion(double qx, double qy, double qz, double qw) noexcept
        {
            *this = { qx, qy, qz, qw };
            normalize();
        }

        inline void Rotation::setFromRPY(double roll, double pitch, double yaw) noexcept
        {
            const auto sr = std::sin(roll / 2);
            const auto cr = std::cos(roll / 2);
            const auto sp = std::sin(pitch / 2);
            const auto cp = std::cos(pitch / 2);
            const auto sy = std::sin(yaw / 2);
            const auto cy = std::cos(yaw / 2);
            setFromQuaternion(
                sr * cp * cy - cr * sp * sy,
                cr * sp * cy + sr * cp * sy,
                cr * cp * sy - sr * sp * cy,
                cr * cp * cy + sr * sp * sy
            );
        }

        inline Rotation Rotation::getInverse() const noexcept
        {
            if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z) || !std::isfinite(w))
            {
                return {};
            }
            const auto scale = std::max({ std::abs(x), std::abs(y), std::abs(z), std::abs(w) });
            if (scale == 0)
            {
                return {};
            }
            const Rotation scaled { x / scale, y / scale, z / scale, w / scale };
            const auto norm = scaled.x * scaled.x + scaled.y * scaled.y + scaled.z * scaled.z
                + scaled.w * scaled.w;
            if (!std::isfinite(norm) || norm == 0)
            {
                return {};
            }
            const double nx = -scaled.x / norm;
            const double ny = -scaled.y / norm;
            const double nz = -scaled.z / norm;
            const double nw = scaled.w / norm;
            /* Reject divisions that would overflow DBL_MAX (or saturate to DBL_MAX under directed
             * rounding) while preserving representable subnormal reciprocals such as 0x1p-1023. */
            if (scale < 1.0
                && std::max({ std::abs(nx), std::abs(ny), std::abs(nz), std::abs(nw) })
                    > std::numeric_limits<double>::max() * scale)
            {
                return {};
            }
            const Rotation inv { nx / scale, ny / scale, nz / scale, nw / scale };
            if (!std::isfinite(inv.x) || !std::isfinite(inv.y) || !std::isfinite(inv.z)
                || !std::isfinite(inv.w))
            {
                return {};
            }
            return inv;
        }

        inline Rotation Rotation::operator*(const Rotation& other) const noexcept
        {
            return {
                w * other.x + x * other.w + y * other.z - z * other.y,
                w * other.y - x * other.z + y * other.w + z * other.x,
                w * other.z + x * other.y - y * other.x + z * other.w,
                w * other.w - x * other.x - y * other.y - z * other.z,
            };
        }

        inline Vector3 Rotation::operator*(const Vector3& vector) const noexcept
        {
            auto unit = *this;
            unit.normalize();
            const Rotation result =
                unit * Rotation { vector.x, vector.y, vector.z, 0 } * unit.getInverse();
            return { result.x, result.y, result.z };
        }

        inline void Pose::clear() noexcept
        {
            *this = {};
        }

        inline void Color::clear() noexcept
        {
            *this = {};
        }

        inline void Color::init(std::string_view str)
        {
            const auto values = details::parseComponents<4>(str);
            if (std::ranges::any_of(values, [](double value) { return value < 0 || value > 1; }))
            {
                throw ParseError("RGBA components must be in [0, 1]");
            }
            *this = {
                static_cast<float>(values[0]),
                static_cast<float>(values[1]),
                static_cast<float>(values[2]),
                static_cast<float>(values[3]),
            };
        }

        inline void Twist::clear() noexcept
        {
            *this = {};
        }

        inline void Sphere::clear() noexcept
        {
            radius = 0;
        }

        inline void Box::clear() noexcept
        {
            dim.clear();
        }

        inline void Cylinder::clear() noexcept
        {
            length = 0;
            radius = 0;
        }

        inline void Mesh::clear() noexcept
        {
            filename.clear();
            scale = { 1, 1, 1 };
        }

        inline void Material::clear() noexcept
        {
            *this = {};
        }

        inline void Inertial::clear() noexcept
        {
            *this = {};
        }

        inline void Visual::clear() noexcept
        {
            *this = {};
        }

        inline void Collision::clear() noexcept
        {
            *this = {};
        }

        inline void JointDynamics::clear() noexcept
        {
            *this = {};
        }

        inline void JointLimits::clear() noexcept
        {
            *this = {};
        }

        inline void JointSafety::clear() noexcept
        {
            *this = {};
        }

        inline void JointCalibration::clear() noexcept
        {
            *this = {};
        }

        inline void JointMimic::clear() noexcept
        {
            *this = {};
        }

        inline void Joint::clear() noexcept
        {
            *this = {};
        }

        inline LinkSharedPtr Link::getParent() const noexcept
        {
            return parent_link_.lock();
        }

        inline void Link::setParent(const LinkSharedPtr& parent) noexcept
        {
            parent_link_ = parent;
        }

        inline void Link::clear() noexcept
        {
            *this = {};
        }

        inline void Camera::clear() noexcept
        {
            *this = {};
        }

        inline void Ray::clear() noexcept
        {
            *this = {};
        }

        inline LinkSharedPtr Sensor::getParent() const noexcept
        {
            return parent_link_.lock();
        }

        inline void Sensor::setParent(const LinkSharedPtr& parent) noexcept
        {
            parent_link_ = parent;
        }

        inline void Sensor::clear() noexcept
        {
            *this = {};
        }

        inline void Time::set(double seconds)
        {
            if (!std::isfinite(seconds))
            {
                throw ParseError("Timestamp must be finite");
            }
            auto whole_seconds = std::floor(seconds);
            auto nanoseconds = std::round((seconds - whole_seconds) * 1e9);
            if (nanoseconds >= 1e9)
            {
                ++whole_seconds;
                nanoseconds = 0;
            }
            if (whole_seconds < std::numeric_limits<std::int32_t>::min()
                || whole_seconds > std::numeric_limits<std::int32_t>::max())
            {
                throw ParseError("Timestamp is outside the supported seconds range");
            }
            sec = static_cast<std::int32_t>(whole_seconds);
            nsec = static_cast<std::int32_t>(nanoseconds);
        }

        inline Time::operator double() const noexcept
        {
            return static_cast<double>(sec) + static_cast<double>(nsec) * 1e-9;
        }

        inline void Time::clear() noexcept
        {
            *this = {};
        }

        inline void JointState::clear() noexcept
        {
            *this = {};
        }

        inline void ModelState::clear() noexcept
        {
            *this = {};
        }

        namespace details {
            using XMLElement = tinyxml2::XMLElement;

            inline const XMLElement* findChild(const XMLElement& node, const char* tag)
            {
                const auto* child = node.FirstChildElement(tag);
                if (child && child->NextSiblingElement(tag))
                {
                    throw ParseError(
                        "Duplicate <" + std::string(tag) + "> in <" + node.Name() + ">"
                    );
                }
                return child;
            }

            inline const XMLElement& requireChild(const XMLElement& node, const char* tag)
            {
                if (const auto* child = findChild(node, tag))
                {
                    return *child;
                }
                throw ParseError("Missing <" + std::string(tag) + "> in <" + node.Name() + ">");
            }

            inline const char* requireAttribute(const XMLElement& node, const char* name)
            {
                const char* value = node.Attribute(name);
                if (value
                    && std::string_view(value).find_first_not_of(" \t\r\n")
                        != std::string_view::npos)
                {
                    return value;
                }
                throw ParseError(
                    "Missing or empty '" + std::string(name) + "' on <" + node.Name() + ">"
                );
            }

            inline double doubleAttribute(const XMLElement& node, const char* name)
            {
                return parseDouble(requireAttribute(node, name));
            }

            inline double defaultedDouble(
                const XMLElement& node,
                const char* name,
                double default_value,
                [[maybe_unused]] Logger* logger
            )
            {
                if (const char* value = node.Attribute(name))
                {
                    return parseDouble(value);
                }
                LOG_DEBUG(
                    logger,
                    "urdf",
                    std::string(node.Name()) + "." + name + " defaults to "
                        + std::to_string(default_value)
                );
                return default_value;
            }

            inline Pose readPose(const XMLElement* node)
            {
                Pose pose;
                if (node)
                {
                    if (const char* xyz = node->Attribute("xyz"))
                    {
                        pose.position.init(xyz);
                    }
                    if (const char* rpy = node->Attribute("rpy"))
                    {
                        pose.rotation.init(rpy);
                    }
                }
                return pose;
            }

            inline Twist readTwist(const XMLElement* node)
            {
                Twist twist;
                if (node)
                {
                    if (const char* linear = node->Attribute("linear"))
                    {
                        twist.linear.init(linear);
                    }
                    if (const char* angular = node->Attribute("angular"))
                    {
                        twist.angular.init(angular);
                    }
                }
                return twist;
            }

            template<typename Record, typename Reader>
            inline bool parseRecord(Record& output, [[maybe_unused]] Logger* logger, Reader&& read)
            {
                try
                {
                    output = read();
                    return true;
                } catch (const ParseError& error)
                {
                    LOG_ERROR(logger, "urdf", error.what());
                    return false;
                }
            }

            /* A name-only visual material is resolved after all definitions have been read. */
            inline MaterialSharedPtr readMaterial(const XMLElement& node, bool allow_reference)
            {
                auto material = std::make_shared<Material>();
                material->name = requireAttribute(node, "name");
                const auto* texture = findChild(node, "texture");
                const auto* color = findChild(node, "color");
                if (!texture && !color)
                {
                    if (allow_reference && !node.FirstChildElement())
                    {
                        return nullptr;
                    }
                    throw ParseError("Material '" + material->name + "' needs a color or texture");
                }
                if (texture)
                {
                    material->texture_filename = requireAttribute(*texture, "filename");
                }
                if (color)
                {
                    material->color.init(requireAttribute(*color, "rgba"));
                }
                return material;
            }

            inline GeometrySharedPtr readGeometry(const XMLElement& node)
            {
                const auto* shape = node.FirstChildElement();
                if (!shape || shape->NextSiblingElement())
                {
                    throw ParseError("Geometry must contain exactly one shape");
                }
                const std::string_view type(shape->Name());
                if (type == "sphere")
                {
                    auto sphere = std::make_shared<Sphere>();
                    sphere->radius = doubleAttribute(*shape, "radius");
                    return sphere;
                }
                if (type == "box")
                {
                    auto box = std::make_shared<Box>();
                    box->dim.init(requireAttribute(*shape, "size"));
                    return box;
                }
                if (type == "cylinder")
                {
                    auto cylinder = std::make_shared<Cylinder>();
                    cylinder->length = doubleAttribute(*shape, "length");
                    cylinder->radius = doubleAttribute(*shape, "radius");
                    return cylinder;
                }
                if (type == "mesh")
                {
                    auto mesh = std::make_shared<Mesh>();
                    mesh->filename = requireAttribute(*shape, "filename");
                    if (const char* scale = shape->Attribute("scale"))
                    {
                        mesh->scale.init(scale);
                    }
                    return mesh;
                }
                throw ParseError("Unsupported URDF 1.0 geometry: " + std::string(type));
            }

            inline InertialSharedPtr readInertial(const XMLElement& node)
            {
                auto inertia = std::make_shared<Inertial>();
                inertia->origin = readPose(findChild(node, "origin"));
                inertia->mass = doubleAttribute(requireChild(node, "mass"), "value");
                const auto& tensor = requireChild(node, "inertia");
                inertia->ixx = doubleAttribute(tensor, "ixx");
                inertia->ixy = doubleAttribute(tensor, "ixy");
                inertia->ixz = doubleAttribute(tensor, "ixz");
                inertia->iyy = doubleAttribute(tensor, "iyy");
                inertia->iyz = doubleAttribute(tensor, "iyz");
                inertia->izz = doubleAttribute(tensor, "izz");
                return inertia;
            }

            template<typename Index, typename Record>
            inline void
            insertNamed(Index& index, const std::shared_ptr<Record>& record, const char* kind)
            {
                if (!index.emplace(record->name, record).second)
                {
                    throw ParseError("Duplicate " + std::string(kind) + ": " + record->name);
                }
            }

            template<typename ShapeRecord>
            inline void readShapeRecord(ShapeRecord& record, const XMLElement& node)
            {
                if (const char* name = node.Attribute("name"))
                {
                    record.name = name;
                }
                record.origin = readPose(findChild(node, "origin"));
                record.geometry = readGeometry(requireChild(node, "geometry"));
            }

            inline bool materialsMatch(const Material& lhs, const Material& rhs) noexcept
            {
                return lhs.texture_filename == rhs.texture_filename && lhs.color.r == rhs.color.r
                    && lhs.color.g == rhs.color.g && lhs.color.b == rhs.color.b
                    && lhs.color.a == rhs.color.a;
            }

            inline LinkSharedPtr readLink(const XMLElement& node, Model::MaterialMap& materials)
            {
                auto link = std::make_shared<Link>();
                link->name = requireAttribute(node, "name");
                if (const auto* inertial = findChild(node, "inertial"))
                {
                    link->inertial = readInertial(*inertial);
                }

                for (auto* xml = node.FirstChildElement("visual"); xml;
                     xml = xml->NextSiblingElement("visual"))
                {
                    auto visual = std::make_shared<Visual>();
                    readShapeRecord(*visual, *xml);
                    if (const auto* material = findChild(*xml, "material"))
                    {
                        visual->material_name = requireAttribute(*material, "name");
                        visual->material = readMaterial(*material, true);
                        if (visual->material)
                        {
                            const auto [it, inserted] =
                                materials.emplace(visual->material->name, visual->material);
                            if (!inserted)
                            {
                                if (!materialsMatch(*it->second, *visual->material))
                                {
                                    throw ParseError(
                                        "Conflicting inline material definition: "
                                        + visual->material->name
                                    );
                                }
                                visual->material = it->second;
                            }
                        }
                    }
                    link->visual_array.push_back(std::move(visual));
                }
                for (auto* xml = node.FirstChildElement("collision"); xml;
                     xml = xml->NextSiblingElement("collision"))
                {
                    auto collision = std::make_shared<Collision>();
                    readShapeRecord(*collision, *xml);
                    link->collision_array.push_back(std::move(collision));
                }
                if (!link->visual_array.empty())
                {
                    link->visual = link->visual_array.front();
                }
                if (!link->collision_array.empty())
                {
                    link->collision = link->collision_array.front();
                }
                return link;
            }

            inline Joint::Type readJointType(std::string_view type)
            {
                using Type = Joint::Type;
                constexpr std::pair<std::string_view, Type> types[] {
                    { "revolute", Type::Revolute },   { "continuous", Type::Continuous },
                    { "prismatic", Type::Prismatic }, { "floating", Type::Floating },
                    { "planar", Type::Planar },       { "fixed", Type::Fixed },
                };
                for (const auto& [name, value]: types)
                {
                    if (type == name)
                    {
                        return value;
                    }
                }
                throw ParseError("Unsupported joint type: " + std::string(type));
            }

            inline JointSharedPtr readJoint(const XMLElement& node, Logger* logger)
            {
                using Type = Joint::Type;
                auto joint = std::make_shared<Joint>();
                joint->name = requireAttribute(node, "name");
                joint->type = readJointType(requireAttribute(node, "type"));
                joint->parent_link_name = requireAttribute(requireChild(node, "parent"), "link");
                joint->child_link_name = requireAttribute(requireChild(node, "child"), "link");
                joint->parent_to_joint_origin_transform = readPose(findChild(node, "origin"));

                if (const auto* axis = findChild(node, "axis"))
                {
                    joint->axis.init(requireAttribute(*axis, "xyz"));
                }
                else if (joint->type != Type::Floating && joint->type != Type::Fixed)
                {
                    LOG_DEBUG(logger, "urdf", "Joint '" + joint->name + "' axis defaults to 1 0 0");
                    joint->axis = { 1, 0, 0 };
                }

                if (const auto* limit = findChild(node, "limit"))
                {
                    joint->limits = std::make_shared<JointLimits>(JointLimits {
                        defaultedDouble(*limit, "lower", 0, logger),
                        defaultedDouble(*limit, "upper", 0, logger),
                        doubleAttribute(*limit, "effort"),
                        doubleAttribute(*limit, "velocity"),
                    });
                }
                else if (joint->type == Type::Revolute || joint->type == Type::Prismatic)
                {
                    throw ParseError("Joint '" + joint->name + "' requires <limit>");
                }
                if (const auto* dynamics = findChild(node, "dynamics"))
                {
                    if (!dynamics->Attribute("damping") && !dynamics->Attribute("friction"))
                    {
                        throw ParseError("Joint dynamics requires damping or friction");
                    }
                    joint->dynamics = std::make_shared<JointDynamics>(JointDynamics {
                        defaultedDouble(*dynamics, "damping", 0, logger),
                        defaultedDouble(*dynamics, "friction", 0, logger),
                    });
                }
                if (const auto* safety = findChild(node, "safety_controller"))
                {
                    joint->safety = std::make_shared<JointSafety>();
                    joint->safety->soft_lower_limit =
                        defaultedDouble(*safety, "soft_lower_limit", 0, logger);
                    joint->safety->soft_upper_limit =
                        defaultedDouble(*safety, "soft_upper_limit", 0, logger);
                    joint->safety->k_position = defaultedDouble(*safety, "k_position", 0, logger);
                    joint->safety->k_velocity = doubleAttribute(*safety, "k_velocity");
                }
                if (const auto* calibration = findChild(node, "calibration"))
                {
                    joint->calibration = std::make_shared<JointCalibration>();
                    if (const char* rising = calibration->Attribute("rising"))
                    {
                        joint->calibration->rising = std::make_shared<double>(parseDouble(rising));
                    }
                    if (const char* falling = calibration->Attribute("falling"))
                    {
                        joint->calibration->falling =
                            std::make_shared<double>(parseDouble(falling));
                    }
                }
                if (const auto* mimic = findChild(node, "mimic"))
                {
                    joint->mimic = std::make_shared<JointMimic>();
                    joint->mimic->joint_name = requireAttribute(*mimic, "joint");
                    joint->mimic->offset = defaultedDouble(*mimic, "offset", 0, logger);
                    joint->mimic->multiplier = defaultedDouble(*mimic, "multiplier", 1, logger);
                }
                return joint;
            }
        } // namespace details

        inline bool parsePose(Pose& pose, const tinyxml2::XMLElement* xml, Logger* logger)
        {
            return details::parseRecord(pose, logger, [&] { return details::readPose(xml); });
        }

        inline bool parseTwist(Twist& twist, const tinyxml2::XMLElement* xml, Logger* logger)
        {
            return details::parseRecord(twist, logger, [&] { return details::readTwist(xml); });
        }

        namespace details {
            inline VisualSensorSharedPtr
            readCamera(const XMLElement& node, [[maybe_unused]] Logger* logger)
            {
                auto camera = std::make_shared<Camera>();
                const auto& image = requireChild(node, "image");
                camera->width = parseUnsigned<unsigned int>(requireAttribute(image, "width"));
                camera->height = parseUnsigned<unsigned int>(requireAttribute(image, "height"));
                if (image.Attribute("format"))
                {
                    camera->format = requireAttribute(image, "format");
                }
                else
                {
                    LOG_DEBUG(logger, "urdf", "Camera format defaults to R8G8B8");
                    camera->format = "R8G8B8";
                }

                if (const auto* fov = findChild(node, "horizontal_fov"))
                {
                    std::string_view fov_text;
                    for (const auto* child = fov->FirstChild(); child; child = child->NextSibling())
                    {
                        if (const auto* text = child->ToText())
                        {
                            const std::string_view part = trimAsciiWhitespace(text->Value());
                            if (!part.empty())
                            {
                                if (!fov_text.empty())
                                {
                                    throw ParseError("Malformed <horizontal_fov> element");
                                }
                                fov_text = part;
                            }
                        }
                        else if (!child->ToComment())
                        {
                            throw ParseError("Unexpected node in <horizontal_fov> element");
                        }
                    }
                    camera->hfov = parseDouble(fov_text);
                }
                else
                {
                    camera->hfov = doubleAttribute(image, "hfov");
                }
                const auto* clip = findChild(node, "clip");
                camera->near = doubleAttribute(clip ? *clip : image, "near");
                camera->far = doubleAttribute(clip ? *clip : image, "far");
                return camera;
            }

            inline void readScanAxis(
                const XMLElement* node,
                unsigned int& samples,
                double& resolution,
                double& min_angle,
                double& max_angle,
                Logger* logger
            )
            {
                if (!node)
                {
                    return;
                }
                if (const char* value = node->Attribute("samples"))
                {
                    samples = parseUnsigned<unsigned int>(value);
                }
                resolution = defaultedDouble(*node, "resolution", resolution, logger);
                min_angle = defaultedDouble(*node, "min_angle", min_angle, logger);
                max_angle = defaultedDouble(*node, "max_angle", max_angle, logger);
            }

            inline VisualSensorSharedPtr readRay(const XMLElement& node, Logger* logger)
            {
                auto ray = std::make_shared<Ray>();
                const auto* scan = findChild(node, "scan");
                const auto& axes = scan ? *scan : node;
                if (scan && (findChild(node, "horizontal") || findChild(node, "vertical")))
                {
                    throw ParseError("Ray scan axes are defined both inside and outside <scan>");
                }
                readScanAxis(
                    findChild(axes, "horizontal"),
                    ray->horizontal_samples,
                    ray->horizontal_resolution,
                    ray->horizontal_min_angle,
                    ray->horizontal_max_angle,
                    logger
                );
                readScanAxis(
                    findChild(axes, "vertical"),
                    ray->vertical_samples,
                    ray->vertical_resolution,
                    ray->vertical_min_angle,
                    ray->vertical_max_angle,
                    logger
                );
                return ray;
            }

            inline std::vector<double> readStateValues(const char* value)
            {
                std::vector<double> values;
                if (value)
                {
                    std::istringstream input { value };
                    input.imbue(std::locale::classic());
                    for (std::string component; input >> component;)
                    {
                        values.push_back(parseDouble(component));
                    }
                }
                return values;
            }
        } // namespace details

        inline bool parseSensor(Sensor& sensor, const tinyxml2::XMLElement* xml, Logger* logger)
        {
            return details::parseRecord(sensor, logger, [&] {
                if (!xml)
                {
                    throw ParseError("Missing <sensor>");
                }
                Sensor value;
                value.name = details::requireAttribute(*xml, "name");
                value.parent_link_name = details::requireAttribute(*xml, "parent_link_name");
                value.update_rate = details::defaultedDouble(*xml, "update_rate", 0, logger);
                value.origin = details::readPose(details::findChild(*xml, "origin"));
                const auto* camera = details::findChild(*xml, "camera");
                const auto* ray = details::findChild(*xml, "ray");
                if (static_cast<bool>(camera) == static_cast<bool>(ray))
                {
                    throw ParseError("Sensor '" + value.name + "' requires one camera or ray");
                }
                value.sensor =
                    camera ? details::readCamera(*camera, logger) : details::readRay(*ray, logger);
                return value;
            });
        }

        inline bool parseModelState(ModelState& ms, const tinyxml2::XMLElement* xml, Logger* logger)
        {
            return details::parseRecord(ms, logger, [&] {
                if (!xml)
                {
                    throw ParseError("Missing <model_state>");
                }
                ModelState value;
                value.name = details::requireAttribute(*xml, "name");
                value.time_stamp.set(details::defaultedDouble(*xml, "time_stamp", 0, logger));
                for (auto* state = xml->FirstChildElement("joint_state"); state;
                     state = state->NextSiblingElement("joint_state"))
                {
                    auto joint = std::make_shared<JointState>();
                    joint->joint = details::requireAttribute(*state, "joint");
                    joint->position = details::readStateValues(state->Attribute("position"));
                    joint->velocity = details::readStateValues(state->Attribute("velocity"));
                    joint->effort = details::readStateValues(state->Attribute("effort"));
                    value.joint_states.push_back(std::move(joint));
                }
                return value;
            });
        }

        inline Model Model::fromString(std::string_view xml_text, Logger* logger)
        {
            try
            {
                if (xml_text.empty() || xml_text.find('\0') != std::string_view::npos)
                {
                    throw ParseError("URDF XML is empty or contains a NUL byte");
                }

                /* TinyXML2 can stop at a stray top-level closing tag without setting an error.
                 * Verify that it reached a marker on the line appended after the original input. */
                constexpr std::string_view end_marker = "miniAWARCH URDF end";
                std::string input(xml_text);
                input.append("\n<!--").append(end_marker).append("-->");
                tinyxml2::XMLDocument document;
                if (document.Parse(input.data(), input.size()) != tinyxml2::XML_SUCCESS)
                {
                    throw ParseError(document.ErrorStr());
                }
                const auto* end =
                    document.LastChild() ? document.LastChild()->ToComment() : nullptr;
                if (!end || end->Value() != end_marker
                    || end->GetLineNum() != std::ranges::count(xml_text, '\n') + 2)
                {
                    throw ParseError("URDF XML ended before the complete document was parsed");
                }
                const auto* robot = document.RootElement();
                if (!robot || std::string_view(robot->Name()) != "robot")
                {
                    throw ParseError("Missing <robot> document root");
                }
                if (robot->NextSiblingElement())
                {
                    throw ParseError("URDF XML contains multiple document roots");
                }
                for (const auto* node = document.FirstChild(); node; node = node->NextSibling())
                {
                    if (node->ToText())
                    {
                        throw ParseError("URDF XML contains text outside the document root");
                    }
                }
                const char* version = robot->Attribute("version");
                if (!Version(version).equal(1, 0))
                {
                    throw ParseError("Unsupported URDF version: " + std::string(version));
                }
                if (!version)
                {
                    LOG_DEBUG(logger, "urdf", "URDF version defaults to 1.0");
                }

                Model model;
                model.name_ = details::requireAttribute(*robot, "name");
                for (auto* xml = robot->FirstChildElement("material"); xml;
                     xml = xml->NextSiblingElement("material"))
                {
                    const auto material = details::readMaterial(*xml, false);
                    details::insertNamed(model.materials_, material, "material");
                }
                for (auto* xml = robot->FirstChildElement("link"); xml;
                     xml = xml->NextSiblingElement("link"))
                {
                    const auto link = details::readLink(*xml, model.materials_);
                    details::insertNamed(model.links_, link, "link");
                }
                for (const auto& [name, link]: model.links_)
                {
                    for (const auto& visual: link->visual_array)
                    {
                        if (!visual->material_name.empty() && !visual->material)
                        {
                            const auto it = model.materials_.find(visual->material_name);
                            if (it == model.materials_.end())
                            {
                                throw ParseError(
                                    "Link '" + name + "' references undefined material '"
                                    + visual->material_name + "'"
                                );
                            }
                            visual->material = it->second;
                        }
                    }
                }
                for (auto* xml = robot->FirstChildElement("joint"); xml;
                     xml = xml->NextSiblingElement("joint"))
                {
                    details::insertNamed(model.joints_, details::readJoint(*xml, logger), "joint");
                }
                /* Validate mimic targets exist and form an acyclic graph. */
                std::map<std::string_view, std::uint8_t> mimic_state;
                for (const auto& [name, joint]: model.joints_)
                {
                    if (!joint->mimic)
                    {
                        continue;
                    }
                    if (joint->mimic->joint_name == name)
                    {
                        throw ParseError("Joint '" + name + "' cannot mimic itself");
                    }
                    std::string_view cursor = name;
                    std::vector<std::string_view> chain;
                    while (true)
                    {
                        const auto state_it = mimic_state.find(cursor);
                        if (state_it != mimic_state.end())
                        {
                            if (state_it->second == 1U)
                            {
                                throw ParseError(
                                    "Cyclic mimic reference involving joint '" + std::string(cursor)
                                    + "'"
                                );
                            }
                            break;
                        }
                        const auto joint_it = model.joints_.find(cursor);
                        if (joint_it == model.joints_.end())
                        {
                            throw ParseError(
                                "Joint '" + std::string(chain.back()) + "' mimics undefined joint '"
                                + std::string(cursor) + "'"
                            );
                        }
                        mimic_state.emplace(cursor, 1U);
                        chain.push_back(cursor);
                        if (!joint_it->second->mimic)
                        {
                            break;
                        }
                        cursor = joint_it->second->mimic->joint_name;
                    }
                    for (const auto visited: chain)
                    {
                        mimic_state[visited] = 2U;
                    }
                }
                ParentLinkTree parent_link_tree;
                model.initTree(parent_link_tree);
                LOG_DEBUG(logger, "urdf", "Parsed URDF model '" + model.name_ + "'");
                return model;
            } catch (const ParseError& error)
            {
                LOG_ERROR(logger, "urdf", error.what());
                throw;
            }
        }

        inline Model Model::fromFile(const std::filesystem::path& file_path, Logger* logger)
        {
            std::string xml;
            try
            {
                std::error_code error;
                if (!std::filesystem::is_regular_file(file_path, error))
                {
                    throw ParseError("URDF path is not a regular file: " + file_path.string());
                }
                std::ifstream input(file_path, std::ios::binary);
                if (!input)
                {
                    throw ParseError("Cannot open URDF file: " + file_path.string());
                }
                std::array<char, 8192> buffer;
                while (input.read(buffer.data(), static_cast<std::streamsize>(buffer.size()))
                       || input.gcount() != 0)
                {
                    xml.append(buffer.data(), static_cast<std::size_t>(input.gcount()));
                }
                if (input.bad() || !input.eof())
                {
                    throw ParseError("Cannot read URDF file: " + file_path.string());
                }
            } catch (const ParseError& error)
            {
                LOG_ERROR(logger, "urdf", error.what());
                throw;
            }
            auto model = fromString(xml, logger);
            model.file_path_ = file_path;
            return model;
        }

        inline const std::string& Model::getName() const noexcept
        {
            return name_;
        }

        inline const std::filesystem::path& Model::getFilePath() const noexcept
        {
            return file_path_;
        }

        inline LinkConstSharedPtr Model::getRoot() const noexcept
        {
            return root_link_;
        }

        inline LinkConstSharedPtr Model::getLink(std::string_view name) const noexcept
        {
            const auto it = links_.find(name);
            return it == links_.end() ? nullptr : it->second;
        }

        inline void Model::getLinks(std::vector<LinkSharedPtr>& links) const
        {
            for (const auto& entry: links_)
            {
                links.push_back(entry.second);
            }
        }

        inline JointConstSharedPtr Model::getJoint(std::string_view name) const noexcept
        {
            const auto it = joints_.find(name);
            return it == joints_.end() ? nullptr : it->second;
        }

        inline MaterialConstSharedPtr Model::getMaterial(std::string_view name) const noexcept
        {
            const auto it = materials_.find(name);
            return it == materials_.end() ? nullptr : it->second;
        }

        inline const Model::LinkMap& Model::getLinks() const noexcept
        {
            return links_;
        }

        inline const Model::JointMap& Model::getJoints() const noexcept
        {
            return joints_;
        }

        inline const Model::MaterialMap& Model::getMaterials() const noexcept
        {
            return materials_;
        }

        inline void Model::clear() noexcept
        {
            *this = {};
        }

        inline LinkSharedPtr Model::findRoot(const ParentLinkTree& parent_link_tree) const
        {
            for (const auto& [child, parent]: parent_link_tree)
            {
                if (!links_.contains(child) || !links_.contains(parent))
                {
                    throw ParseError(
                        "Parent map references an undefined link: " + child + " -> " + parent
                    );
                }
            }

            auto root = links_.end();
            for (auto it = links_.begin(); it != links_.end(); ++it)
            {
                if (!parent_link_tree.contains(it->first))
                {
                    if (root != links_.end())
                    {
                        throw ParseError("Multiple root links: " + root->first + ", " + it->first);
                    }
                    root = it;
                }
            }
            if (root == links_.end())
            {
                throw ParseError(
                    links_.empty() ? "URDF model has no links" : "URDF model has no root link"
                );
            }

            /* Revisiting a chain that has yet to reach the root identifies a cycle. */
            std::map<std::string_view, bool> reaches_root { { root->first, true } };
            std::vector<decltype(reaches_root)::iterator> path;
            for (const auto& [child, parent]: parent_link_tree)
            {
                const std::string* link = &child;
                while (true)
                {
                    auto [it, inserted] = reaches_root.emplace(*link, false);
                    if (!inserted)
                    {
                        if (!it->second)
                        {
                            throw ParseError("Cyclic link graph at link '" + *link + "'");
                        }
                        break;
                    }
                    path.push_back(it);
                    link = &parent_link_tree.at(*link);
                }
                for (const auto it: path)
                {
                    it->second = true;
                }
                path.clear();
            }
            return root->second;
        }

        inline void Model::initTree(ParentLinkTree& parent_link_tree)
        {
            ParentLinkTree parents;
            std::map<std::string_view, std::size_t> child_counts;
            for (const auto& [name, joint]: joints_)
            {
                const auto& child = joint->child_link_name;
                const auto& parent = joint->parent_link_name;
                if (!links_.contains(parent) || !links_.contains(child))
                {
                    throw ParseError(
                        "Joint '" + name + "' references an undefined parent or child link"
                    );
                }
                if (!parents.emplace(child, parent).second)
                {
                    throw ParseError("Link '" + child + "' has multiple parent joints");
                }
                ++child_counts[parent];
            }
            auto root = findRoot(parents);

            /* Reserve every child array before replacing the existing tree connections. */
            for (const auto& [name, count]: child_counts)
            {
                auto& link = *links_.find(name)->second;
                link.child_links.reserve(count);
                link.child_joints.reserve(count);
            }
            for (const auto& entry: links_)
            {
                auto& link = *entry.second;
                link.setParent(nullptr);
                link.parent_joint.reset();
                link.child_links.clear();
                link.child_joints.clear();
            }
            for (const auto& entry: joints_)
            {
                const auto& joint = entry.second;
                const auto& parent = links_.at(joint->parent_link_name);
                const auto& child = links_.at(joint->child_link_name);
                parent->child_links.push_back(child);
                parent->child_joints.push_back(joint);
                child->setParent(parent);
                child->parent_joint = joint;
            }
            root_link_ = std::move(root);
            parent_link_tree.swap(parents);
        }

        inline void Model::initRoot(const ParentLinkTree& parent_link_tree)
        {
            root_link_ = findRoot(parent_link_tree);
        }

        namespace details {
            inline bool isFinitePose(const Pose& pose) noexcept
            {
                const auto& p = pose.position;
                const auto& q = pose.rotation;
                if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)
                    || !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z)
                    || !std::isfinite(q.w))
                {
                    return false;
                }
                const double scale =
                    std::max({ std::abs(q.x), std::abs(q.y), std::abs(q.z), std::abs(q.w) });
                return scale > 0.0;
            }

            template<tf::ScalarCpt ScalarT>
            inline bool isFiniteTransform(const tf::Transform<ScalarT>& tf_val) noexcept
            {
                const auto& t = tf_val.translation;
                const auto& r = tf_val.rotation;
                if (!std::isfinite(t.x) || !std::isfinite(t.y) || !std::isfinite(t.z)
                    || !std::isfinite(r.w) || !std::isfinite(r.x) || !std::isfinite(r.y)
                    || !std::isfinite(r.z))
                {
                    return false;
                }
                const ScalarT norm = r.norm();
                return std::isfinite(norm) && norm > ScalarT(0);
            }

            inline const Joint& requireChildJoint(
                const Model& model,
                std::string_view child_link_name,
                std::string_view expected_parent_name
            )
            {
                const auto link = model.getLink(child_link_name);
                if (!link)
                {
                    throw ParseError(
                        "URDF model is missing link '" + std::string(child_link_name) + "'"
                    );
                }
                if (!link->parent_joint)
                {
                    throw ParseError(
                        "URDF link '" + std::string(child_link_name) + "' has no parent joint"
                    );
                }
                const Joint& joint = *link->parent_joint;
                if (!expected_parent_name.empty() && joint.parent_link_name != expected_parent_name)
                {
                    throw ParseError(
                        "URDF link '" + std::string(child_link_name) + "' expected parent '"
                        + std::string(expected_parent_name) + "', got '" + joint.parent_link_name
                        + "'"
                    );
                }
                return joint;
            }

            template<tf::ChildLinkCpt ChildT>
                requires NamedLinkCpt<ChildT> && NamedLinkCpt<typename tf::Joint<ChildT>::Parent>
            inline tf::Joint<ChildT> extractFixedEdge(const Model& model)
            {
                using ParentT = typename tf::Joint<ChildT>::Parent;
                const Joint& joint = requireChildJoint(
                    model,
                    std::string_view(ChildT::kName),
                    std::string_view(ParentT::kName)
                );
                if (joint.type != Joint::Type::Fixed)
                {
                    throw ParseError(
                        "URDF joint '" + joint.name + "' for fixed edge '"
                        + std::string(ParentT::kName) + "->" + std::string(ChildT::kName)
                        + "' is not fixed"
                    );
                }
                const auto kin = extractJointKinematics<typename ChildT::Scalar>(joint);
                return tf::Joint<ChildT>(kin.origin);
            }
        } // namespace details

        template<tf::ScalarCpt ScalarT>
        inline bool JointKinematics<ScalarT>::isWithinLimits(Scalar position) const noexcept
        {
            if (!std::isfinite(position))
            {
                return false;
            }
            if (!has_limits)
            {
                return true;
            }
            return position >= lower && position <= upper;
        }

        template<tf::ScalarCpt ScalarT>
        inline typename JointKinematics<ScalarT>::Transform JointKinematics<ScalarT>::evaluate(
            Scalar position
        ) const noexcept
        {
            switch (type)
            {
                case Joint::Type::Fixed:
                    return origin;

                case Joint::Type::Continuous:
                case Joint::Type::Revolute: {
                    const Scalar half = position * Scalar(0.5);
                    const Scalar s = std::sin(half);
                    const Scalar c = std::cos(half);
                    const Rotation q_joint { c, axis[0] * s, axis[1] * s, axis[2] * s };
                    return Transform { origin.translation,
                                       (origin.rotation * q_joint).normalized() };
                }

                case Joint::Type::Prismatic: {
                    const Translation local_offset { axis[0] * position,
                                                     axis[1] * position,
                                                     axis[2] * position };
                    const Translation delta = origin.rotation.rotate(local_offset);
                    return Transform {
                        Translation { origin.translation.x + delta.x,
                                      origin.translation.y + delta.y,
                                      origin.translation.z + delta.z },
                        origin.rotation,
                    };
                }

                case Joint::Type::Floating:
                case Joint::Type::Planar:
                case Joint::Type::Unknown:
                    return origin;
            }
            return origin;
        }

        template<tf::ScalarCpt ScalarT>
        inline JointKinematics<ScalarT> extractJointKinematics(const Joint& joint)
        {
            using Type = Joint::Type;
            if (joint.type != Type::Fixed && joint.type != Type::Continuous
                && joint.type != Type::Revolute && joint.type != Type::Prismatic)
            {
                throw ParseError(
                    "Unsupported URDF joint type for kinematic TF on joint '" + joint.name + "'"
                );
            }
            if (!details::isFinitePose(joint.parent_to_joint_origin_transform))
            {
                throw ParseError(
                    "URDF joint '" + joint.name + "' has non-finite or zero-norm origin pose"
                );
            }

            JointKinematics<ScalarT> out {};
            out.type = joint.type;
            out.origin = toTFTransform<ScalarT>(joint.parent_to_joint_origin_transform);
            if (!details::isFiniteTransform(out.origin))
            {
                throw ParseError(
                    "URDF joint '" + joint.name + "' origin overflows target scalar type"
                );
            }

            if (joint.type != Type::Fixed)
            {
                const double ax = joint.axis.x;
                const double ay = joint.axis.y;
                const double az = joint.axis.z;
                if (!std::isfinite(ax) || !std::isfinite(ay) || !std::isfinite(az))
                {
                    throw ParseError("URDF joint '" + joint.name + "' has non-finite axis");
                }
                const double scale = std::max({ std::abs(ax), std::abs(ay), std::abs(az) });
                if (scale <= 0.0)
                {
                    throw ParseError("URDF joint '" + joint.name + "' has zero-length axis");
                }
                const double sx = ax / scale;
                const double sy = ay / scale;
                const double sz = az / scale;
                const double norm = std::sqrt(sx * sx + sy * sy + sz * sz);
                if (!std::isfinite(norm) || norm <= 0.0)
                {
                    throw ParseError("URDF joint '" + joint.name + "' axis cannot be normalized");
                }
                out.axis = { static_cast<ScalarT>(sx / norm),
                             static_cast<ScalarT>(sy / norm),
                             static_cast<ScalarT>(sz / norm) };
                if (!std::isfinite(out.axis[0]) || !std::isfinite(out.axis[1])
                    || !std::isfinite(out.axis[2]))
                {
                    throw ParseError(
                        "URDF joint '" + joint.name + "' axis overflows target scalar type"
                    );
                }
            }

            if (joint.limits)
            {
                const double lo = joint.limits->lower;
                const double hi = joint.limits->upper;
                if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi)
                {
                    throw ParseError("URDF joint '" + joint.name + "' has invalid position limits");
                }
                const ScalarT narrowed_lo = static_cast<ScalarT>(lo);
                const ScalarT narrowed_hi = static_cast<ScalarT>(hi);
                if (!std::isfinite(narrowed_lo) || !std::isfinite(narrowed_hi)
                    || narrowed_lo > narrowed_hi)
                {
                    throw ParseError(
                        "URDF joint '" + joint.name + "' limits overflow target scalar type"
                    );
                }
                out.has_limits = true;
                out.lower = narrowed_lo;
                out.upper = narrowed_hi;
            }
            else if (joint.type == Type::Revolute || joint.type == Type::Prismatic)
            {
                throw ParseError("URDF joint '" + joint.name + "' requires position limits");
            }

            return out;
        }

        template<tf::ScalarCpt ScalarT>
        inline JointKinematics<ScalarT> extractJointKinematics(
            const Model& model,
            std::string_view child_link_name,
            std::string_view expected_parent_name
        )
        {
            const Joint& joint =
                details::requireChildJoint(model, child_link_name, expected_parent_name);
            return extractJointKinematics<ScalarT>(joint);
        }

        template<tf::ChildLinkCpt ChildT>
            requires NamedLinkCpt<ChildT> && NamedLinkCpt<typename tf::Joint<ChildT>::Parent>
        inline JointKinematics<typename ChildT::Scalar> extractJointKinematics(const Model& model)
        {
            using ParentT = typename tf::Joint<ChildT>::Parent;
            const Joint& joint = details::requireChildJoint(
                model,
                std::string_view(ChildT::kName),
                std::string_view(ParentT::kName)
            );
            if constexpr (tf::FixedJointCpt<ParentT, ChildT>)
            {
                if (joint.type != Joint::Type::Fixed)
                {
                    throw ParseError(
                        "URDF joint '" + joint.name + "' expected fixed type for edge '"
                        + std::string(ParentT::kName) + "->" + std::string(ChildT::kName) + "'"
                    );
                }
            }
            else if constexpr (tf::DynamicJointCpt<ParentT, ChildT>)
            {
                if (joint.type == Joint::Type::Fixed)
                {
                    throw ParseError(
                        "URDF joint '" + joint.name + "' expected movable type for dynamic edge '"
                        + std::string(ParentT::kName) + "->" + std::string(ChildT::kName) + "'"
                    );
                }
            }
            return extractJointKinematics<typename ChildT::Scalar>(joint);
        }

        template<tf::ScalarCpt ScalarT>
        inline tf::Transform<ScalarT> computeJointTransform(const Joint& joint, ScalarT position)
        {
            if (!std::isfinite(position))
            {
                throw ParseError("URDF joint '" + joint.name + "' position must be finite");
            }
            return extractJointKinematics<ScalarT>(joint).evaluate(position);
        }

        template<tf::ChildLinkCpt... ChildTs>
            requires(
                sizeof...(ChildTs) > 0U
                && tf::details::kAreTypesUnique<ChildTs...> && (NamedLinkCpt<ChildTs> && ...)
                && (NamedLinkCpt<typename tf::Joint<ChildTs>::Parent> && ...)
                && (tf::FixedJointCpt<typename tf::Joint<ChildTs>::Parent, ChildTs> && ...)
                && (std::constructible_from<tf::Joint<ChildTs>, const typename ChildTs::Transform&>
                    && ...)
            )
        inline tf::TransformTree<ChildTs...> makeStaticTreeFromURDF(const Model& model)
        {
            return tf::TransformTree<ChildTs...>(details::extractFixedEdge<ChildTs>(model)...);
        }
    } // namespace urdf
} // namespace utils
} // namespace mar

#endif //! IMPL__UTILS__URDF_PARSER_IMPL_HPP
