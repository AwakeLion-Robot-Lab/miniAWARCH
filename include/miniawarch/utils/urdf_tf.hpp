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

#ifndef UTILS__URDF_TF_HPP
#define UTILS__URDF_TF_HPP

// C++ standard library
#include <array>
#include <concepts>
#include <string_view>

// miniAWARCH library
#include "miniawarch/utils/tf_traits.hpp"
#include "miniawarch/utils/urdf_parser.hpp"

namespace mar {
namespace utils {
    namespace urdf {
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
            /***
             * @brief floating-point scalar type
             */
            using Scalar = ScalarT;

            /***
             * @brief rigid-body transform POD type
             */
            using Transform = tf::Transform<Scalar>;

            /***
             * @brief 3D translation vector POD type
             */
            using Translation = tf::Translation<Scalar>;

            /***
             * @brief Hamilton unit-quaternion rotation POD type
             */
            using Rotation = tf::Rotation<Scalar>;

            /***
             * @brief URDF joint motion type (`Fixed`, `Continuous`, `Revolute`, or `Prismatic`)
             */
            Joint::Type type { Joint::Type::Fixed };

            /***
             * @brief static `parent -> joint_origin` transform in canonical `mar::tf` convention
             */
            Transform origin {};

            /***
             * @brief unit-normalized motion axis expressed in the joint frame
             */
            std::array<Scalar, 3U> axis { Scalar(1), Scalar(0), Scalar(0) };

            /***
             * @brief `true` when position bounds `[lower, upper]` are defined for this joint
             */
            bool has_limits { false };

            /***
             * @brief lower joint position limit (radians for revolute, meters for prismatic)
             */
            Scalar lower { Scalar(0) };

            /***
             * @brief upper joint position limit (radians for revolute, meters for prismatic)
             */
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
         * @throw ParseError if joint type is unsupported, origin or axis is non-finite, movable
         *        axis is zero-length, or limits are invalid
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
         *        joint, or has a non-finite origin transform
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

namespace tf {
    using utils::urdf::computeJointTransform;
    using utils::urdf::extractJointKinematics;
    using utils::urdf::JointKinematics;
    using utils::urdf::makeStaticTreeFromURDF;
    using utils::urdf::NamedLinkCpt;
} // namespace tf
} // namespace mar

#include "miniawarch/impl/utils/urdf_tf_impl.hpp"

#endif //! UTILS__URDF_TF_HPP
