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

#ifndef IMPL__UTILS__TF_TRAITS_IMPL_HPP
#define IMPL__UTILS__TF_TRAITS_IMPL_HPP

// C++ standard library
#include <algorithm>
/* required before <manif/SE3.h> (manif 0.0.5 omits <cassert>) */
#include <cassert>
#include <cmath>
#include <concepts>
#include <utility>

// Eigen library
#include <Eigen/Geometry>

// manif library
#include <manif/SE3.h>

// miniAWARCH library
#include "miniawarch/utils/tf_traits.hpp"

namespace miniawarch {
namespace utils {
    /* ---------------------------------- Types: Primitives --------------------------------- */

    template<ScalarCpt ScalarT>
    inline Translation<ScalarT> Translation<ScalarT>::fromEigen(
        const Eigen::Matrix<Scalar, 3, 1>& vec
    ) noexcept
    {
        return Translation { vec.x(), vec.y(), vec.z() };
    }

    template<ScalarCpt ScalarT>
    inline Eigen::Matrix<ScalarT, 3, 1> Translation<ScalarT>::toEigen() const noexcept
    {
        return Eigen::Matrix<Scalar, 3, 1>(x, y, z);
    }

    template<ScalarCpt ScalarT>
    template<ScalarCpt TargetScalarT>
    constexpr Translation<TargetScalarT> Translation<ScalarT>::cast() const noexcept
    {
        return Translation<TargetScalarT> { static_cast<TargetScalarT>(x),
                                            static_cast<TargetScalarT>(y),
                                            static_cast<TargetScalarT>(z) };
    }

    template<ScalarCpt ScalarT>
    inline Rotation<ScalarT> Rotation<ScalarT>::fromEigen(
        const Eigen::Quaternion<Scalar>& q
    ) noexcept
    {
        return Rotation { q.w(), q.x(), q.y(), q.z() };
    }

    template<ScalarCpt ScalarT>
    inline Rotation<ScalarT> Rotation<ScalarT>::fromSO3(const manif::SO3<Scalar>& SO3) noexcept
    {
        return fromEigen(SO3.quat());
    }

    template<ScalarCpt ScalarT>
    inline ScalarT Rotation<ScalarT>::norm() const noexcept
    {
        return std::sqrt(w * w + x * x + y * y + z * z);
    }

    namespace details {
        template<ScalarCpt ScalarT>
        [[nodiscard]] inline bool isUnitRotation(const Rotation<ScalarT>& rot) noexcept
        {
            const ScalarT sq = rot.w * rot.w + rot.x * rot.x + rot.y * rot.y + rot.z * rot.z;
            return std::isfinite(sq)
                && std::abs(sq - ScalarT(1)) < (ScalarT(2) * manif::Constants<ScalarT>::eps);
        }

        template<ScalarCpt ScalarT>
        inline void debugAssertUnitRotation([[maybe_unused]] const Rotation<ScalarT>& rot)
            noexcept(kNoDebugUnitCheck)
        {
#if !defined(NDEBUG) && !defined(MANIF_NO_DEBUG)
            MANIF_ASSERT(
                isUnitRotation(rot),
                "The quaternion is not normalized !",
                manif::invalid_argument
            );
#endif
        }

        template<ScalarCpt ScalarT>
        [[nodiscard]] inline manif::SE3<ScalarT>
        toSE3Unchecked(const Transform<ScalarT>& tf) noexcept
        {
            manif::SE3<ScalarT> out;
            auto& c = out.coeffs();
            c[0] = tf.translation.x;
            c[1] = tf.translation.y;
            c[2] = tf.translation.z;
            c[3] = tf.rotation.x;
            c[4] = tf.rotation.y;
            c[5] = tf.rotation.z;
            c[6] = tf.rotation.w;
            return out;
        }
    } // namespace details

    template<ScalarCpt ScalarT>
    inline Rotation<ScalarT> Rotation<ScalarT>::normalized() const noexcept
    {
        const Scalar n = norm();
        if (n <= Scalar(0)) [[unlikely]]
        {
            return identity();
        }
        if (!std::isfinite(n)) [[unlikely]]
        {
            const Scalar max_c =
                std::max({ std::abs(w), std::abs(x), std::abs(y), std::abs(z) });
            if (max_c <= Scalar(0) || !std::isfinite(max_c))
            {
                return identity();
            }
            const Scalar inv_max = Scalar(1) / max_c;
            const Rotation scaled { w * inv_max, x * inv_max, y * inv_max, z * inv_max };
            const Scalar inv_sn = Scalar(1) / scaled.norm();
            return Rotation { scaled.w * inv_sn,
                              scaled.x * inv_sn,
                              scaled.y * inv_sn,
                              scaled.z * inv_sn };
        }
        const Scalar inv_n = Scalar(1) / n;
        return Rotation { w * inv_n, x * inv_n, y * inv_n, z * inv_n };
    }

    template<ScalarCpt ScalarT>
    constexpr Rotation<ScalarT> Rotation<ScalarT>::inverse() const noexcept
    {
        return Rotation { w, -x, -y, -z };
    }

    template<ScalarCpt ScalarT>
    constexpr Translation<ScalarT>
    Rotation<ScalarT>::rotate(const Translation<Scalar>& vec) const noexcept
    {
        const Scalar tx = Scalar(2) * (y * vec.z - z * vec.y);
        const Scalar ty = Scalar(2) * (z * vec.x - x * vec.z);
        const Scalar tz = Scalar(2) * (x * vec.y - y * vec.x);
        return Translation<Scalar> { vec.x + w * tx + (y * tz - z * ty),
                                     vec.y + w * ty + (z * tx - x * tz),
                                     vec.z + w * tz + (x * ty - y * tx) };
    }

    template<ScalarCpt ScalarT>
    constexpr Rotation<ScalarT> Rotation<ScalarT>::operator*(const Rotation& rhs) const noexcept
    {
        return Rotation { w * rhs.w - x * rhs.x - y * rhs.y - z * rhs.z,
                          w * rhs.x + x * rhs.w + y * rhs.z - z * rhs.y,
                          w * rhs.y - x * rhs.z + y * rhs.w + z * rhs.x,
                          w * rhs.z + x * rhs.y - y * rhs.x + z * rhs.w };
    }

    template<ScalarCpt ScalarT>
    inline Eigen::Quaternion<ScalarT> Rotation<ScalarT>::toEigen() const noexcept
    {
        return Eigen::Quaternion<Scalar>(w, x, y, z);
    }

    template<ScalarCpt ScalarT>
    inline manif::SO3<ScalarT> Rotation<ScalarT>::toSO3() const
    {
        return manif::SO3<Scalar>(toEigen());
    }

    template<ScalarCpt ScalarT>
    template<ScalarCpt TargetScalarT>
    constexpr Rotation<TargetScalarT> Rotation<ScalarT>::cast() const noexcept
    {
        return Rotation<TargetScalarT> { static_cast<TargetScalarT>(w),
                                         static_cast<TargetScalarT>(x),
                                         static_cast<TargetScalarT>(y),
                                         static_cast<TargetScalarT>(z) };
    }

    template<ScalarCpt ScalarT>
    inline Transform<ScalarT> Transform<ScalarT>::fromSE3(const SE3& SE3) noexcept
    {
        return Transform { Translation { SE3.x(), SE3.y(), SE3.z() },
                           Rotation::fromEigen(SE3.quat()) };
    }

    template<ScalarCpt ScalarT>
    inline Transform<ScalarT> Transform<ScalarT>::fromIsometry(
        const Eigen::Transform<Scalar, 3, Eigen::Isometry>& iso
    ) noexcept
    {
        return Transform { Translation::fromEigen(iso.translation()),
                           Rotation::fromEigen(Eigen::Quaternion<Scalar>(iso.rotation())) };
    }

    template<ScalarCpt ScalarT>
    inline manif::SE3<ScalarT> Transform<ScalarT>::toSE3() const
    {
        details::debugAssertUnitRotation(rotation);
        return details::toSE3Unchecked(*this);
    }

    template<ScalarCpt ScalarT>
    inline manif::SO3<ScalarT> Transform<ScalarT>::toSO3() const
    {
        return rotation.toSO3();
    }

    template<ScalarCpt ScalarT>
    inline Eigen::Transform<ScalarT, 3, Eigen::Isometry>
    Transform<ScalarT>::toIsometry() const noexcept
    {
        Eigen::Transform<Scalar, 3, Eigen::Isometry> iso =
            Eigen::Transform<Scalar, 3, Eigen::Isometry>::Identity();
        iso.linear() = rotation.toEigen().toRotationMatrix();
        iso.translation() = translation.toEigen();
        return iso;
    }

    template<ScalarCpt ScalarT>
    template<ScalarCpt TargetScalarT>
    constexpr Transform<TargetScalarT> Transform<ScalarT>::cast() const noexcept
    {
        return Transform<TargetScalarT> { translation.template cast<TargetScalarT>(),
                                          rotation.template cast<TargetScalarT>() };
    }

    template<ScalarCpt ScalarT>
    inline Transform<ScalarT> Transform<ScalarT>::normalized() const noexcept
    {
        return Transform { translation, rotation.normalized() };
    }

    template<ScalarCpt ScalarT>
    constexpr Transform<ScalarT> Transform<ScalarT>::inverse() const noexcept
    {
        const Rotation inv_rot = rotation.inverse();
        const Translation neg_t { -translation.x, -translation.y, -translation.z };
        return Transform { inv_rot.rotate(neg_t), inv_rot };
    }

    template<ScalarCpt ScalarT>
    constexpr Transform<ScalarT> Transform<ScalarT>::operator*(const Transform& rhs) const noexcept
    {
        const Translation rotated = rotation.rotate(rhs.translation);
        return Transform { Translation { translation.x + rotated.x,
                                         translation.y + rotated.y,
                                         translation.z + rotated.z },
                           rotation * rhs.rotation };
    }

    /* ------------------------------ Operations: TransformTree ----------------------------- */

    namespace details {
        template<
            LinkCpt ParentT,
            ChildLinkCpt ChildT,
            TransformTreeCpt HeadTreeT,
            TransformTreeCpt... TailTreeTs>
        [[nodiscard]] constexpr typename ChildT::Transform
        routeGetTransform(const HeadTreeT& head, const TailTreeTs&... tail) noexcept
        {
            if constexpr (TreeContainsJointCpt<HeadTreeT, ChildT>)
            {
                return head.template getTransform<ParentT, ChildT>();
            }
            else
            {
                return routeGetTransform<ParentT, ChildT>(tail...);
            }
        }

        template<ScalarCpt TargetScalarT, ScalarCpt SrcScalarT>
        [[nodiscard]] inline Transform<TargetScalarT>
        promoteTransform(const Transform<SrcScalarT>& tf) noexcept(kNoDebugUnitCheck)
        {
            debugAssertUnitRotation(tf.rotation);
            if constexpr (std::same_as<TargetScalarT, SrcScalarT>)
            {
                return tf;
            }
            else
            {
                return tf.template cast<TargetScalarT>().normalized();
            }
        }

        template<ScalarCpt TargetScalarT, ScalarCpt SrcScalarT>
        [[nodiscard]] inline bool tryPromoteTransform(
            const Transform<SrcScalarT>& tf,
            Transform<TargetScalarT>& out
        ) noexcept
        {
            if (!isUnitRotation(tf.rotation)) [[unlikely]]
            {
                return false;
            }
            if constexpr (std::same_as<TargetScalarT, SrcScalarT>)
            {
                out = tf;
            }
            else
            {
                out = tf.template cast<TargetScalarT>().normalized();
            }
            return true;
        }

        template<LinkCpt FromT, LinkCpt ToT>
        inline constexpr bool kPathNeedsNormalize =
            ((kLinkDepth<FromT> + kLinkDepth<ToT> - 2U * kLinkDepth<lca_t<FromT, ToT>>) > 1U)
            || !std::same_as<typename FromT::Scalar, typename ToT::Scalar>;

        template<
            ScalarCpt CommonScalarT,
            LinkCpt AncestorT,
            LinkCpt TargetT,
            TransformTreeCpt... TreeTs>
        [[nodiscard]] inline Transform<CommonScalarT>
        accumulateTransform(const TreeTs&... trees) noexcept(kNoDebugUnitCheck)
        {
            using ParentT = typename Joint<TargetT>::Parent;
            const Transform<CommonScalarT> edge =
                promoteTransform<CommonScalarT>(getTransform<ParentT, TargetT>(trees...));
            if constexpr (std::same_as<ParentT, AncestorT>)
            {
                return edge;
            }
            else
            {
                return accumulateTransform<CommonScalarT, AncestorT, ParentT>(trees...) * edge;
            }
        }

        template<LinkCpt ToT, PoseCpt PoseT, ScalarCpt CommonScalarT>
        [[nodiscard]] inline typename ToT::Pose applyPoseCast(
            const Transform<CommonScalarT>& t_to_from,
            const PoseT& pose
        ) noexcept(kNoDebugUnitCheck)
        {
            const Transform<CommonScalarT> pose_from = promoteTransform<CommonScalarT>(pose.value);
            const Transform<CommonScalarT> pose_to = (t_to_from * pose_from).normalized();
            if constexpr (std::same_as<CommonScalarT, typename ToT::Scalar>)
            {
                return typename ToT::Pose(pose_to);
            }
            else
            {
                return typename ToT::Pose(pose_to.template cast<typename ToT::Scalar>());
            }
        }
    } // namespace details

    template<LinkCpt ParentT, ChildLinkCpt ChildT, TransformTreeCpt... TreeTs>
        requires TreesContainUniqueEdgeCpt<ParentT, ChildT, TreeTs...>
    [[nodiscard]] constexpr typename ChildT::Transform getTransform(const TreeTs&... trees) noexcept
    {
        return details::routeGetTransform<ParentT, ChildT>(trees...);
    }

    template<LinkCpt ParentT, ChildLinkCpt ChildT, TransformTreeCpt... TreeTs>
        requires TreesContainUniqueEdgeCpt<ParentT, ChildT, TreeTs...>
    [[nodiscard]] inline typename ChildT::SE3 getSE3(const TreeTs&... trees)
    {
        return getTransform<ParentT, ChildT>(trees...).toSE3();
    }

    template<LinkCpt FromT, LinkCpt ToT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<FromT, ToT, TreeTs...>
    [[nodiscard]] inline Transform<details::lookup_scalar_t<FromT, ToT>> lookupTransform(
        const TreeTs&... trees
    ) noexcept(details::kNoDebugUnitCheck)
    {
        using CommonScalar = details::lookup_scalar_t<FromT, ToT>;
        if constexpr (std::same_as<FromT, ToT>)
        {
            return Transform<CommonScalar>::identity();
        }
        else
        {
            using Lca = LcaT<FromT, ToT>;
            Transform<CommonScalar> result {};
            if constexpr (std::same_as<Lca, FromT>)
            {
                result = details::accumulateTransform<CommonScalar, Lca, ToT>(trees...);
            }
            else if constexpr (std::same_as<Lca, ToT>)
            {
                result = details::accumulateTransform<CommonScalar, Lca, FromT>(trees...).inverse();
            }
            else
            {
                result = details::accumulateTransform<CommonScalar, Lca, FromT>(trees...).inverse()
                    * details::accumulateTransform<CommonScalar, Lca, ToT>(trees...);
            }

            if constexpr (details::kPathNeedsNormalize<FromT, ToT>)
            {
                return result.normalized();
            }
            else
            {
                return result;
            }
        }
    }

    template<LinkCpt FromT, LinkCpt ToT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<FromT, ToT, TreeTs...>
    [[nodiscard]] inline manif::SE3<details::lookup_scalar_t<FromT, ToT>> lookupSE3(
        const TreeTs&... trees
    ) noexcept(details::kNoDebugUnitCheck)
    {
        return details::toSE3Unchecked(lookupTransform<FromT, ToT>(trees...));
    }

    template<LinkCpt ToT, PoseCpt PoseT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TreeTs...>
    [[nodiscard]] inline typename ToT::Pose
    cast(const PoseT& pose, const TreeTs&... trees) noexcept(details::kNoDebugUnitCheck)
    {
        using FromT = typename PoseT::LinkType;
        if constexpr (std::same_as<FromT, ToT>)
        {
            details::debugAssertUnitRotation(pose.value.rotation);
            return pose;
        }
        else
        {
            return details::applyPoseCast<ToT>(lookupTransform<ToT, FromT>(trees...), pose);
        }
    }

    /* ---------------------------- Definitions: TransformTree ------------------------------ */

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr Joint<ChildT>& TransformTree<ChildTs...>::getJoint() noexcept
        requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>
    {
        return details::getPackElement<kJointIndex<ChildT>>(joints_);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr const Joint<ChildT>& TransformTree<ChildTs...>::getJoint() const noexcept
        requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>
    {
        return details::getPackElement<kJointIndex<ChildT>>(joints_);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr typename ChildT::Transform TransformTree<ChildTs...>::getTransform() const noexcept
        requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>
    {
        return getJoint<ParentT, ChildT>().getTransform();
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    inline typename ChildT::SE3 TransformTree<ChildTs...>::getSE3() const
        requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>
    {
        return getTransform<ParentT, ChildT>().toSE3();
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr const typename ChildT::Translation&
    TransformTree<ChildTs...>::getTranslation() const noexcept
        requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>
    {
        return getJoint<ParentT, ChildT>().getTranslation();
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr const typename ChildT::Rotation&
    TransformTree<ChildTs...>::getRotation() const noexcept
        requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>
    {
        return getJoint<ParentT, ChildT>().getRotation();
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
    constexpr void TransformTree<ChildTs...>::setTransform(ArgTs&&... args) noexcept(
        noexcept(std::declval<Joint<ChildT>&>().setTransform(std::declval<ArgTs>()...))
        && details::kNothrowSetModified<ChildT>
    )
        requires TreeWritableEdgeCpt<TransformTree, ParentT, ChildT, ArgTs...>
    {
        auto& joint = getJoint<ParentT, ChildT>();
        joint.setTransform(std::forward<ArgTs>(args)...);
        if constexpr (TrackableJointCpt<ChildT>)
        {
            joint.setModified(true);
        }
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
    constexpr void TransformTree<ChildTs...>::setState(ArgTs&&... args) noexcept(
        noexcept(std::declval<Joint<ChildT>&>().setState(std::declval<ArgTs>()...))
        && details::kNothrowSetModified<ChildT>
    )
        requires(
            TreeContainsJointCpt<TransformTree, ChildT>
            && StatefulJointCpt<ParentT, ChildT, ArgTs...>
        )
    {
        auto& joint = getJoint<ParentT, ChildT>();
        joint.setState(std::forward<ArgTs>(args)...);
        if constexpr (TrackableJointCpt<ChildT>)
        {
            joint.setModified(true);
        }
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<typename FuncT>
        requires requires(const FuncT& func) {
            (func.template operator()<typename Joint<ChildTs>::Parent, ChildTs>(), ...);
        }
    constexpr void TransformTree<ChildTs...>::forEach(const FuncT& func)
    {
        (func.template operator()<typename Joint<ChildTs>::Parent, ChildTs>(), ...);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<typename FuncT>
        requires requires(const FuncT& func) {
            (func.template operator()<typename Joint<ChildTs>::Parent, ChildTs>(), ...);
        }
    inline void TransformTree<ChildTs...>::forEachModified(const FuncT& func) const
    {
        forEach([this, &func]<typename ParentT, typename ChildT>() {
            if constexpr (TrackableJointCpt<ChildT>)
            {
                if (getJoint<ParentT, ChildT>().isModified())
                {
                    func.template operator()<ParentT, ChildT>();
                }
            }
        });
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    inline void TransformTree<ChildTs...>::clearModified() noexcept
    {
        forEach([this]<typename ParentT, typename ChildT>() {
            if constexpr (TrackableJointCpt<ChildT>)
            {
                getJoint<ParentT, ChildT>().setModified(false);
            }
        });
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt FromT, LinkCpt ToT>
        requires ConnectedLinksCpt<FromT, ToT>
    inline manif::SE3<details::lookup_scalar_t<FromT, ToT>>
    TransformTree<ChildTs...>::lookupSE3() const noexcept(details::kNoDebugUnitCheck)
        requires TreesContainPathCpt<FromT, ToT, TransformTree>
    {
        return utils::lookupSE3<FromT, ToT>(*this);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt FromT, LinkCpt ToT>
        requires ConnectedLinksCpt<FromT, ToT>
    inline Transform<details::lookup_scalar_t<FromT, ToT>>
    TransformTree<ChildTs...>::lookupTransform() const noexcept(details::kNoDebugUnitCheck)
        requires TreesContainPathCpt<FromT, ToT, TransformTree>
    {
        return utils::lookupTransform<FromT, ToT>(*this);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ToT, PoseCpt PoseT>
    inline typename ToT::Pose
    TransformTree<ChildTs...>::cast(const PoseT& pose) const noexcept(details::kNoDebugUnitCheck)
        requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TransformTree>
    {
        return utils::cast<ToT>(pose, *this);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<TransformTreeCpt SubTreeT>
    constexpr TransformTreeView<TransformTree<ChildTs...>, SubTreeT>
    TransformTree<ChildTs...>::asView() noexcept
        requires TreeSubsetCpt<TransformTree, SubTreeT>
    {
        return TransformTreeView<TransformTree, SubTreeT>(*this);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<TransformTreeCpt SubTreeT>
    constexpr TransformTreeView<const TransformTree<ChildTs...>, SubTreeT>
    TransformTree<ChildTs...>::asView() const noexcept
        requires TreeSubsetCpt<TransformTree, SubTreeT>
    {
        return TransformTreeView<const TransformTree, SubTreeT>(*this);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr Joint<ChildT>& TransformTreeView<SourceTreeT, SubTreeT>::getJoint() noexcept
        requires(!kIsConst && TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>)
    {
        return source_->template getJoint<ParentT, ChildT>();
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr const Joint<ChildT>&
    TransformTreeView<SourceTreeT, SubTreeT>::getJoint() const noexcept
        requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>
    {
        return source_->template getJoint<ParentT, ChildT>();
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr typename ChildT::Transform
    TransformTreeView<SourceTreeT, SubTreeT>::getTransform() const noexcept
        requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>
    {
        return source_->template getTransform<ParentT, ChildT>();
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    inline typename ChildT::SE3 TransformTreeView<SourceTreeT, SubTreeT>::getSE3() const
        requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>
    {
        return source_->template getSE3<ParentT, ChildT>();
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr const typename ChildT::Translation&
    TransformTreeView<SourceTreeT, SubTreeT>::getTranslation() const noexcept
        requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>
    {
        return source_->template getTranslation<ParentT, ChildT>();
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT>
    constexpr const typename ChildT::Rotation&
    TransformTreeView<SourceTreeT, SubTreeT>::getRotation() const noexcept
        requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>
    {
        return source_->template getRotation<ParentT, ChildT>();
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
    constexpr void TransformTreeView<SourceTreeT, SubTreeT>::setTransform(ArgTs&&... args) noexcept(
        noexcept(std::declval<Joint<ChildT>&>().setTransform(std::declval<ArgTs>()...))
        && details::kNothrowSetModified<ChildT>
    )
        requires(!kIsConst && TreeWritableEdgeCpt<TransformTreeView, ParentT, ChildT, ArgTs...>)
    {
        source_->template setTransform<ParentT, ChildT>(std::forward<ArgTs>(args)...);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
    constexpr void TransformTreeView<SourceTreeT, SubTreeT>::setState(ArgTs&&... args) noexcept(
        noexcept(std::declval<Joint<ChildT>&>().setState(std::declval<ArgTs>()...))
        && details::kNothrowSetModified<ChildT>
    )
        requires(
            !kIsConst && TreeContainsJointCpt<TransformTreeView, ChildT>
            && StatefulJointCpt<ParentT, ChildT, ArgTs...>
        )
    {
        source_->template setState<ParentT, ChildT>(std::forward<ArgTs>(args)...);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<typename FuncT>
    constexpr void TransformTreeView<SourceTreeT, SubTreeT>::forEach(const FuncT& func)
    {
        SubTreeT::forEach(func);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt FromT, LinkCpt ToT>
        requires ConnectedLinksCpt<FromT, ToT>
    inline manif::SE3<details::lookup_scalar_t<FromT, ToT>>
    TransformTreeView<SourceTreeT, SubTreeT>::lookupSE3() const noexcept(details::kNoDebugUnitCheck)
        requires TreesContainPathCpt<FromT, ToT, TransformTreeView>
    {
        return utils::lookupSE3<FromT, ToT>(*this);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt FromT, LinkCpt ToT>
        requires ConnectedLinksCpt<FromT, ToT>
    inline Transform<details::lookup_scalar_t<FromT, ToT>>
    TransformTreeView<SourceTreeT, SubTreeT>::lookupTransform() const
        noexcept(details::kNoDebugUnitCheck)
        requires TreesContainPathCpt<FromT, ToT, TransformTreeView>
    {
        return utils::lookupTransform<FromT, ToT>(*this);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ToT, PoseCpt PoseT>
    inline typename ToT::Pose TransformTreeView<SourceTreeT, SubTreeT>::cast(
        const PoseT& pose
    ) const noexcept(details::kNoDebugUnitCheck)
        requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TransformTreeView>
    {
        return utils::cast<ToT>(pose, *this);
    }
} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__TF_TRAITS_IMPL_HPP
