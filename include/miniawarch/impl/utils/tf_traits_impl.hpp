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

    template<ScalarCpt ScalarT>
    inline Rotation<ScalarT> Rotation<ScalarT>::normalized() const noexcept
    {
        const Scalar n = norm();
        if (n <= Scalar(0))
        {
            return identity();
        }
        const Scalar inv_n = Scalar(1) / n;
        return Rotation { w * inv_n, x * inv_n, y * inv_n, z * inv_n };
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
        return SE3(translation.toEigen(), rotation.toEigen());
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
        [[nodiscard]] inline manif::SO3<TargetScalarT>
        promoteToSO3(const Rotation<SrcScalarT>& rot)
        {
            if constexpr (std::same_as<TargetScalarT, SrcScalarT>)
            {
                return rot.toSO3();
            }
            else
            {
                /* manif debug builds check unit norm at TargetScalarT epsilon; validate at native
                 * source precision first, then renormalize after widening (e.g., float -> double) */
                (void)rot.toSO3();
                return rot.template cast<TargetScalarT>().normalized().toSO3();
            }
        }

        template<ScalarCpt TargetScalarT, ScalarCpt SrcScalarT>
        [[nodiscard]] inline manif::SE3<TargetScalarT>
        promoteToSE3(const Transform<SrcScalarT>& tf)
        {
            if constexpr (std::same_as<TargetScalarT, SrcScalarT>)
            {
                return tf.toSE3();
            }
            else
            {
                return manif::SE3<TargetScalarT>(
                    tf.translation.template cast<TargetScalarT>().toEigen(),
                    promoteToSO3<TargetScalarT>(tf.rotation).quat()
                );
            }
        }

        template<
            ScalarCpt CommonScalarT,
            LinkCpt AncestorT,
            LinkCpt TargetT,
            TransformTreeCpt... TreeTs>
        [[nodiscard]] inline manif::SE3<CommonScalarT> accumulateSE3(const TreeTs&... trees)
        {
            if constexpr (std::same_as<AncestorT, TargetT>)
            {
                return manif::SE3<CommonScalarT>::Identity();
            }
            else
            {
                using ParentT = typename Joint<TargetT>::Parent;
                const manif::SE3<CommonScalarT> edge =
                    promoteToSE3<CommonScalarT>(getTransform<ParentT, TargetT>(trees...));
                if constexpr (std::same_as<ParentT, AncestorT>)
                {
                    return edge;
                }
                else
                {
                    return accumulateSE3<CommonScalarT, AncestorT, ParentT>(trees...) * edge;
                }
            }
        }

        template<LinkCpt ToT, PoseCpt PoseT, ScalarCpt CommonScalarT>
        [[nodiscard]] inline typename ToT::Pose
        applyPoseCast(const manif::SE3<CommonScalarT>& t_to_from, const PoseT& pose)
        {
            const auto pose_from = promoteToSE3<CommonScalarT>(pose.value);
            const auto pose_to = t_to_from * pose_from;
            return typename ToT::Pose(
                Transform<CommonScalarT>::fromSE3(pose_to).template cast<typename ToT::Scalar>()
            );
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
    [[nodiscard]] inline manif::SE3<details::lookup_scalar_t<FromT, ToT>> lookupSE3(
        const TreeTs&... trees
    )
    {
        using CommonScalar = details::lookup_scalar_t<FromT, ToT>;
        if constexpr (std::same_as<FromT, ToT>)
        {
            return manif::SE3<CommonScalar>::Identity();
        }
        else
        {
            using Lca = LcaT<FromT, ToT>;
            if constexpr (std::same_as<Lca, FromT>)
            {
                return details::accumulateSE3<CommonScalar, Lca, ToT>(trees...);
            }
            else if constexpr (std::same_as<Lca, ToT>)
            {
                return details::accumulateSE3<CommonScalar, Lca, FromT>(trees...).inverse();
            }
            else
            {
                return details::accumulateSE3<CommonScalar, Lca, FromT>(trees...).inverse()
                    * details::accumulateSE3<CommonScalar, Lca, ToT>(trees...);
            }
        }
    }

    template<LinkCpt FromT, LinkCpt ToT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<FromT, ToT, TreeTs...>
    [[nodiscard]] inline Transform<details::lookup_scalar_t<FromT, ToT>> lookupTransform(
        const TreeTs&... trees
    )
    {
        return Transform<details::lookup_scalar_t<FromT, ToT>>::fromSE3(
            lookupSE3<FromT, ToT>(trees...)
        );
    }

    template<LinkCpt ToT, PoseCpt PoseT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TreeTs...>
    [[nodiscard]] inline typename ToT::Pose cast(const PoseT& pose, const TreeTs&... trees)
    {
        using FromT = typename PoseT::LinkType;
        if constexpr (std::same_as<FromT, ToT>)
        {
            return pose;
        }
        else
        {
            return details::applyPoseCast<ToT>(lookupSE3<ToT, FromT>(trees...), pose);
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
    constexpr void TransformTree<ChildTs...>::setTransform(ArgTs&&... args)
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
    constexpr void TransformTree<ChildTs...>::setState(ArgTs&&... args)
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
    TransformTree<ChildTs...>::lookupSE3() const
        requires TreesContainPathCpt<FromT, ToT, TransformTree>
    {
        return utils::lookupSE3<FromT, ToT>(*this);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt FromT, LinkCpt ToT>
        requires ConnectedLinksCpt<FromT, ToT>
    inline Transform<details::lookup_scalar_t<FromT, ToT>>
    TransformTree<ChildTs...>::lookupTransform() const
        requires TreesContainPathCpt<FromT, ToT, TransformTree>
    {
        return utils::lookupTransform<FromT, ToT>(*this);
    }

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    template<LinkCpt ToT, PoseCpt PoseT>
    inline typename ToT::Pose TransformTree<ChildTs...>::cast(const PoseT& pose) const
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
    constexpr void TransformTreeView<SourceTreeT, SubTreeT>::setTransform(ArgTs&&... args)
        requires(!kIsConst && TreeWritableEdgeCpt<TransformTreeView, ParentT, ChildT, ArgTs...>)
    {
        source_->template setTransform<ParentT, ChildT>(std::forward<ArgTs>(args)...);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
    constexpr void TransformTreeView<SourceTreeT, SubTreeT>::setState(ArgTs&&... args)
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
    TransformTreeView<SourceTreeT, SubTreeT>::lookupSE3() const
        requires TreesContainPathCpt<FromT, ToT, TransformTreeView>
    {
        return utils::lookupSE3<FromT, ToT>(*this);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt FromT, LinkCpt ToT>
        requires ConnectedLinksCpt<FromT, ToT>
    inline Transform<details::lookup_scalar_t<FromT, ToT>>
    TransformTreeView<SourceTreeT, SubTreeT>::lookupTransform() const
        requires TreesContainPathCpt<FromT, ToT, TransformTreeView>
    {
        return utils::lookupTransform<FromT, ToT>(*this);
    }

    template<typename SourceTreeT, typename SubTreeT>
    template<LinkCpt ToT, PoseCpt PoseT>
    inline typename ToT::Pose
    TransformTreeView<SourceTreeT, SubTreeT>::cast(const PoseT& pose) const
        requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TransformTreeView>
    {
        return utils::cast<ToT>(pose, *this);
    }
} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__TF_TRAITS_IMPL_HPP
