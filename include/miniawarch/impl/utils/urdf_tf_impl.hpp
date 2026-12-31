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

#ifndef IMPL__UTILS__URDF_TF_IMPL_HPP
#define IMPL__UTILS__URDF_TF_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <cmath>
#include <string>
#include <string_view>

// miniAWARCH library
#include "miniawarch/utils/urdf_tf.hpp"

namespace mar {
namespace utils {
    namespace urdf {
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
            }

            if (joint.limits)
            {
                const double lo = joint.limits->lower;
                const double hi = joint.limits->upper;
                if (!std::isfinite(lo) || !std::isfinite(hi) || lo > hi)
                {
                    throw ParseError("URDF joint '" + joint.name + "' has invalid position limits");
                }
                out.has_limits = true;
                out.lower = static_cast<ScalarT>(lo);
                out.upper = static_cast<ScalarT>(hi);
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

#endif //! IMPL__UTILS__URDF_TF_IMPL_HPP
