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

#ifndef IMPL__COMM__TF_IMPL_HPP
#define IMPL__COMM__TF_IMPL_HPP

// C++ standard library
/* required before <manif/SE3.h> (manif 0.0.5 omits <cassert>) */
#include <cassert>
#include <concepts>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>

// manif library
#include <manif/SE3.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/tf.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/tf_traits.hpp"

namespace mar {
namespace comm {
    /* ----------------------------------- BaseTransform ------------------------------------ */

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline BaseTransform<ChildTs...>::BaseTransform(Blackboard&& blackboard) noexcept:
        blackboard_(std::move(blackboard))
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline void BaseTransform<ChildTs...>::clearMovedFrom() noexcept
    {
        slots_ = SlotPack {};
        edge_meta_.fill(edge_meta_t {});
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline BaseTransform<ChildTs...>::BaseTransform(BaseTransform&& other) noexcept:
        blackboard_(std::move(other.blackboard_)),
        slots_(std::move(other.slots_)),
        tree_(std::move(other.tree_)),
        edge_meta_(other.edge_meta_)
    {
        other.clearMovedFrom();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline BaseTransform<ChildTs...>&
    BaseTransform<ChildTs...>::operator=(BaseTransform&& other) noexcept
    {
        if (this == &other)
        {
            return *this;
        }
        blackboard_ = std::move(other.blackboard_);
        slots_ = std::move(other.slots_);
        tree_ = std::move(other.tree_);
        edge_meta_ = other.edge_meta_;
        other.clearMovedFrom();
        return *this;
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::ChildLinkCpt ChildT>
    inline auto& BaseTransform<ChildTs...>::getSlot() noexcept
        requires kContainsJoint<ChildT>
    {
        return tf::details::getPackElement<kJointIndex<ChildT>>(slots_);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::ChildLinkCpt ChildT>
    inline const auto& BaseTransform<ChildTs...>::getSlot() const noexcept
        requires kContainsJoint<ChildT>
    {
        return tf::details::getPackElement<kJointIndex<ChildT>>(slots_);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::ChildLinkCpt ChildT>
    inline void BaseTransform<ChildTs...>::recordEdgeMeta(
        std::uint64_t count,
        std::int64_t timestamp_ns,
        std::int64_t expiration_ns,
        std::int64_t stamp_ns,
        bool valid
    ) noexcept
        requires kContainsJoint<ChildT>
    {
        edge_meta_[kJointIndex<ChildT>] =
            edge_meta_t { count, timestamp_ns, expiration_ns, stamp_ns, valid };
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline void BaseTransform<ChildTs...>::resolveAllSlots()
    {
        Tree::forEach([this]<typename ParentT, typename ChildT>() {
            using Record = tf::StampedTransform<typename ChildT::Scalar>;
            const std::string key = details::makeEdgeKey<ParentT, ChildT>();
            getSlot<ChildT>() = blackboard_.resolve<Record>(key);
        });
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline Blackboard BaseTransform<ChildTs...>::createBlackboard(
        std::string_view name,
        std::optional<std::string_view> parent_name,
        const Tree& initial_tree,
        osal::MonotonicTimePoint init_stamp,
        osal::Duration expiration,
        osal::SHMOpenMode open_mode
    )
    {
        Blackboard bb =
            parent_name.has_value() ? Blackboard(name, *parent_name) : Blackboard(name);
        Tree::forEach([&bb, &initial_tree, init_stamp, expiration]<
                          typename ParentT,
                          typename ChildT>() {
            using Record = tf::StampedTransform<typename ChildT::Scalar>;
            Record record {};
            record.transform = initial_tree.template getTransform<ParentT, ChildT>();
            record.stamp_ns = init_stamp.nanoseconds();
            bb.add(details::makeEdgeKey<ParentT, ChildT>(), record, expiration);
        });
        bb.create(open_mode);
        return bb;
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline Blackboard BaseTransform<ChildTs...>::attachBlackboard(
        std::string_view name,
        std::optional<std::string_view> parent_name,
        osal::SHMOpenMode open_mode
    )
    {
        return parent_name.has_value() ? Blackboard(name, *parent_name, open_mode)
                                       : Blackboard(name, open_mode);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline std::uint64_t BaseTransform<ChildTs...>::getCount() const noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return getSlot<ChildT>().getCount();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline osal::MonotonicTimePoint BaseTransform<ChildTs...>::getStamp() const noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return osal::MonotonicTimePoint::fromNanoseconds(edge_meta_[kJointIndex<ChildT>].stamp_ns);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline typename ChildT::Transform BaseTransform<ChildTs...>::getTransform() const noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getTransform<ParentT, ChildT>();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline typename ChildT::SE3 BaseTransform<ChildTs...>::getSE3() const
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getSE3<ParentT, ChildT>();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline const typename ChildT::Translation&
    BaseTransform<ChildTs...>::getTranslation() const noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getTranslation<ParentT, ChildT>();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline const typename ChildT::Rotation& BaseTransform<ChildTs...>::getRotation() const noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getRotation<ParentT, ChildT>();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt FromT, tf::LinkCpt ToT>
        requires tf::ConnectedLinksCpt<FromT, ToT>
    inline manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>
    BaseTransform<ChildTs...>::lookupSE3() const noexcept(tf::details::kNoDebugUnitCheck)
        requires tf::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return tree_.template lookupSE3<FromT, ToT>();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt FromT, tf::LinkCpt ToT>
        requires tf::ConnectedLinksCpt<FromT, ToT>
    inline tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>
    BaseTransform<ChildTs...>::lookupTransform() const noexcept(tf::details::kNoDebugUnitCheck)
        requires tf::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return tree_.template lookupTransform<FromT, ToT>();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ToT, tf::PoseCpt PoseT>
    inline typename ToT::Pose
    BaseTransform<ChildTs...>::cast(const PoseT& pose) const
        noexcept(tf::details::kNoDebugUnitCheck)
        requires tf::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>
    {
        return tree_.template cast<ToT>(pose);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<typename VisitorFn>
        requires std::invocable<VisitorFn&, const TransformEdgeSnapshot&>
    inline void BaseTransform<ChildTs...>::forEachEdge(VisitorFn&& visitor) const
    {
        auto visit_one = [&]<tf::ChildLinkCpt ChildT>() {
            using ParentT = typename tf::Joint<ChildT>::Parent;
            const std::size_t idx = kJointIndex<ChildT>;
            const edge_meta_t& meta = edge_meta_[idx];
            const TransformEdgeSnapshot snap {
                details::resolveLinkName<ParentT>(),
                details::resolveLinkName<ChildT>(),
                meta.stamp_ns,
                tree_.template getTranslation<ParentT, ChildT>().template cast<double>(),
                tree_.template getRotation<ParentT, ChildT>().template cast<double>(),
                tf::FixedJointCpt<ParentT, ChildT>,
                meta.valid,
            };
            visitor(snap);
        };
        (visit_one.template operator()<ChildTs>(), ...);
    }

    /* ---------------------------------- StaticTransform ----------------------------------- */

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline StaticTransform<ChildTs...>::StaticTransform(
        internal_tag_t,
        std::string_view name,
        std::optional<std::string_view> parent_name,
        const Tree& initial_tree,
        osal::MonotonicTimePoint init_stamp,
        osal::SHMOpenMode open_mode
    ):
        Base(Base::createBlackboard(
            name,
            parent_name,
            initial_tree,
            init_stamp,
            osal::Duration::max(),
            open_mode
        ))
    {
        this->resolveAllSlots();
        this->tree_ = initial_tree;
        const std::int64_t stamp_ns = init_stamp.nanoseconds();
        const std::int64_t exp_ns = osal::Duration::max().nanoseconds();
        Tree::forEach([this, stamp_ns, exp_ns]<typename ParentT, typename ChildT>() {
            const bool valid =
                tf::details::isUnitRotation(this->tree_.template getRotation<ParentT, ChildT>());
            this->template recordEdgeMeta<ChildT>(1ULL, stamp_ns, exp_ns, stamp_ns, valid);
        });
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline StaticTransform<ChildTs...>::StaticTransform(
        internal_tag_t,
        std::string_view name,
        std::optional<std::string_view> parent_name,
        osal::SHMOpenMode open_mode
    ):
        Base(Base::attachBlackboard(name, parent_name, open_mode))
    {
        this->resolveAllSlots();
        pullAllImmutableOnce();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline StaticTransform<ChildTs...>::StaticTransform(
        std::string_view name,
        const Tree& initial_tree,
        osal::SHMOpenMode open_mode
    ):
        StaticTransform(
            internal_tag_t {},
            name,
            std::optional<std::string_view> {},
            initial_tree,
            osal::MonotonicTimePoint::now(),
            open_mode
        )
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline StaticTransform<ChildTs...>::StaticTransform(
        std::string_view name,
        std::string_view parent_name,
        const Tree& initial_tree,
        osal::SHMOpenMode open_mode
    ):
        StaticTransform(
            internal_tag_t {},
            name,
            std::optional<std::string_view>(parent_name),
            initial_tree,
            osal::MonotonicTimePoint::now(),
            open_mode
        )
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline StaticTransform<ChildTs...>::StaticTransform(
        std::string_view name,
        osal::SHMOpenMode open_mode
    ):
        StaticTransform(internal_tag_t {}, name, std::optional<std::string_view> {}, open_mode)
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline StaticTransform<ChildTs...>::StaticTransform(
        std::string_view name,
        std::string_view parent_name,
        osal::SHMOpenMode open_mode
    ):
        StaticTransform(
            internal_tag_t {},
            name,
            std::optional<std::string_view>(parent_name),
            open_mode
        )
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    template<typename UrdfModelT>
    inline StaticTransform<ChildTs...> StaticTransform<ChildTs...>::fromURDF(
        std::string_view name,
        const UrdfModelT& model,
        osal::SHMOpenMode open_mode
    )
        requires details::URDFStaticModelForCpt<UrdfModelT, ChildTs...>
    {
        return StaticTransform(name, makeStaticTreeFromURDF<ChildTs...>(model), open_mode);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    template<typename UrdfModelT>
    inline StaticTransform<ChildTs...> StaticTransform<ChildTs...>::fromURDF(
        std::string_view name,
        std::string_view parent_name,
        const UrdfModelT& model,
        osal::SHMOpenMode open_mode
    )
        requires details::URDFStaticModelForCpt<UrdfModelT, ChildTs...>
    {
        return StaticTransform(
            name,
            parent_name,
            makeStaticTreeFromURDF<ChildTs...>(model),
            open_mode
        );
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline void StaticTransform<ChildTs...>::pullAllImmutableOnce()
    {
        const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
        auto pull_one = [this, now]<typename ChildT>() -> tf::Joint<ChildT> {
            const auto snap = this->template getSlot<ChildT>().readWithMeta(now);
            if (!snap.has_value())
            {
                throw std::runtime_error(
                    "StaticTransform: failed to read immutable edge from shared memory"
                );
            }
            const bool valid = tf::details::isUnitRotation(snap->value.transform.rotation);
            this->template recordEdgeMeta<ChildT>(
                snap->count,
                snap->timestamp_ns,
                snap->expiration_ns,
                snap->value.stamp_ns,
                valid
            );
            return tf::Joint<ChildT>(snap->value.transform);
        };
        this->tree_ = Tree(pull_one.template operator()<ChildTs>()...);
    }

    /* ---------------------------------- DynamicTransform ---------------------------------- */

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        internal_tag_t,
        std::string_view name,
        std::optional<std::string_view> parent_name,
        const Tree& initial_tree,
        osal::Duration default_expiration,
        osal::SHMOpenMode open_mode
    ):
        Base(Base::createBlackboard(
            name,
            parent_name,
            initial_tree,
            osal::MonotonicTimePoint::now(),
            default_expiration,
            open_mode
        ))
    {
        this->resolveAllSlots();
        (void)syncAll(osal::MonotonicTimePoint::now());
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        internal_tag_t,
        std::string_view name,
        std::optional<std::string_view> parent_name,
        osal::SHMOpenMode open_mode
    ):
        Base(Base::attachBlackboard(name, parent_name, open_mode))
    {
        this->resolveAllSlots();
        (void)syncAll(osal::MonotonicTimePoint::now());
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        std::string_view name,
        osal::Duration default_expiration,
        osal::SHMOpenMode open_mode
    ):
        DynamicTransform(
            internal_tag_t {},
            name,
            std::optional<std::string_view> {},
            Tree {},
            default_expiration,
            open_mode
        )
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        std::string_view name,
        const Tree& initial_tree,
        osal::Duration default_expiration,
        osal::SHMOpenMode open_mode
    ):
        DynamicTransform(
            internal_tag_t {},
            name,
            std::optional<std::string_view> {},
            initial_tree,
            default_expiration,
            open_mode
        )
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        std::string_view name,
        std::string_view parent_name,
        const Tree& initial_tree,
        osal::Duration default_expiration,
        osal::SHMOpenMode open_mode
    ):
        DynamicTransform(
            internal_tag_t {},
            name,
            std::optional<std::string_view>(parent_name),
            initial_tree,
            default_expiration,
            open_mode
        )
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        std::string_view name,
        osal::SHMOpenMode open_mode
    ):
        DynamicTransform(internal_tag_t {}, name, std::optional<std::string_view> {}, open_mode)
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        std::string_view name,
        std::string_view parent_name,
        osal::SHMOpenMode open_mode
    ):
        DynamicTransform(
            internal_tag_t {},
            name,
            std::optional<std::string_view>(parent_name),
            open_mode
        )
    {}

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::Transform& transform,
        osal::Duration expiration
    )
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
        setTransform<ParentT, ChildT>(transform, now, expiration, now);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::Transform& transform,
        osal::MonotonicTimePoint stamp,
        osal::Duration expiration,
        osal::MonotonicTimePoint write_now
    )
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        using Record = tf::StampedTransform<typename ChildT::Scalar>;
        Record record {};
        record.transform = transform;
        record.stamp_ns = stamp.nanoseconds();

        const std::uint64_t new_count =
            this->template getSlot<ChildT>().write(record, expiration, write_now);

        const bool valid = tf::details::isUnitRotation(transform.rotation);
        this->tree_.template setTransform<ParentT, ChildT>(transform);
        this->template recordEdgeMeta<ChildT>(
            new_count,
            write_now.nanoseconds(),
            expiration.nanoseconds(),
            record.stamp_ns,
            valid
        );
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::Translation& translation,
        const typename ChildT::Rotation& rotation,
        osal::Duration expiration
    )
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
        setTransform<ParentT, ChildT>(
            typename ChildT::Transform { translation, rotation },
            now,
            expiration,
            now
        );
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::Translation& translation,
        const typename ChildT::Rotation& rotation,
        osal::MonotonicTimePoint stamp,
        osal::Duration expiration,
        osal::MonotonicTimePoint write_now
    )
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        setTransform<ParentT, ChildT>(
            typename ChildT::Transform { translation, rotation },
            stamp,
            expiration,
            write_now
        );
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::SE3& SE3,
        osal::Duration expiration
    )
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
        setTransform<ParentT, ChildT>(ChildT::Transform::fromSE3(SE3), now, expiration, now);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::SE3& SE3,
        osal::MonotonicTimePoint stamp,
        osal::Duration expiration,
        osal::MonotonicTimePoint write_now
    )
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        setTransform<ParentT, ChildT>(
            ChildT::Transform::fromSE3(SE3),
            stamp,
            expiration,
            write_now
        );
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::releaseWrite() noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        this->template getSlot<ChildT>().releaseWrite();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline bool DynamicTransform<ChildTs...>::syncEdgeLazy(
        const osal::MonotonicTimePoint* explicit_now,
        std::optional<osal::MonotonicTimePoint>& cached_now
    ) noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        const auto& slot = this->template getSlot<ChildT>();
        const std::uint64_t cur_count = slot.getCount();
        if (cur_count == 0ULL) [[unlikely]]
        {
            return false;
        }

        const auto& meta = this->edge_meta_[Base::template kJointIndex<ChildT>];
        if (cur_count == meta.count) [[likely]]
        {
            return meta.valid
                && !details::isExpiredTimestampLazy(
                    meta.timestamp_ns,
                    meta.expiration_ns,
                    explicit_now,
                    cached_now
                );
        }

        const auto snap = (explicit_now != nullptr)
            ? slot.readWithMeta(*explicit_now)
            : (cached_now.has_value() ? slot.readWithMeta(*cached_now) : slot.readWithMeta());
        if (!snap.has_value())
        {
            return false;
        }
        const bool valid = tf::details::isUnitRotation(snap->value.transform.rotation);
        if (valid) [[likely]]
        {
            this->tree_.template setTransform<ParentT, ChildT>(snap->value.transform);
        }
        this->template recordEdgeMeta<ChildT>(
            snap->count,
            snap->timestamp_ns,
            snap->expiration_ns,
            snap->value.stamp_ns,
            valid
        );
        return valid;
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline bool DynamicTransform<ChildTs...>::syncEdge() noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        std::optional<osal::MonotonicTimePoint> cached_now {};
        return syncEdgeLazy<ParentT, ChildT>(nullptr, cached_now);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline bool DynamicTransform<ChildTs...>::syncEdge(osal::MonotonicTimePoint now) noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        std::optional<osal::MonotonicTimePoint> cached_now {};
        return syncEdgeLazy<ParentT, ChildT>(&now, cached_now);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline bool
    DynamicTransform<ChildTs...>::syncAllImpl(const osal::MonotonicTimePoint* explicit_now) noexcept
    {
        std::optional<osal::MonotonicTimePoint> cached_now {};
        bool all_ok = true;
        auto sync_one =
            [this, explicit_now, &cached_now, &all_ok]<typename ParentT, typename ChildT>() {
            if (!this->template syncEdgeLazy<ParentT, ChildT>(explicit_now, cached_now))
            {
                all_ok = false;
            }
        };
        Tree::forEach(sync_one);
        return all_ok;
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline bool DynamicTransform<ChildTs...>::syncAll() noexcept
    {
        return syncAllImpl(nullptr);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline bool DynamicTransform<ChildTs...>::syncAll(osal::MonotonicTimePoint now) noexcept
    {
        return syncAllImpl(&now);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline bool DynamicTransform<ChildTs...>::isEdgeExpired() const noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return this->template getSlot<ChildT>().isExpired();
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
    inline bool
    DynamicTransform<ChildTs...>::isEdgeExpired(osal::MonotonicTimePoint now) const noexcept
        requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return this->template getSlot<ChildT>().isExpired(now);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt FromT, tf::LinkCpt ToT>
        requires tf::ConnectedLinksCpt<FromT, ToT>
    inline std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
    DynamicTransform<ChildTs...>::tryLookupSE3() noexcept
        requires tf::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return comm::tryLookupSE3<FromT, ToT>(*this);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt FromT, tf::LinkCpt ToT>
        requires tf::ConnectedLinksCpt<FromT, ToT>
    inline std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
    DynamicTransform<ChildTs...>::tryLookupSE3(osal::MonotonicTimePoint now) noexcept
        requires tf::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return comm::tryLookupSE3<FromT, ToT>(now, *this);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt FromT, tf::LinkCpt ToT>
        requires tf::ConnectedLinksCpt<FromT, ToT>
    inline std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
    DynamicTransform<ChildTs...>::tryLookupTransform() noexcept
        requires tf::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return comm::tryLookupTransform<FromT, ToT>(*this);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt FromT, tf::LinkCpt ToT>
        requires tf::ConnectedLinksCpt<FromT, ToT>
    inline std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
    DynamicTransform<ChildTs...>::tryLookupTransform(osal::MonotonicTimePoint now) noexcept
        requires tf::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return comm::tryLookupTransform<FromT, ToT>(now, *this);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ToT, tf::PoseCpt PoseT>
    inline std::optional<typename ToT::Pose>
    DynamicTransform<ChildTs...>::tryCast(const PoseT& pose) noexcept
        requires tf::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>
    {
        return comm::tryCast<ToT>(pose, *this);
    }

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<tf::LinkCpt ToT, tf::PoseCpt PoseT>
    inline std::optional<typename ToT::Pose>
    DynamicTransform<ChildTs...>::tryCast(
        const PoseT& pose,
        osal::MonotonicTimePoint now
    ) noexcept
        requires tf::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>
    {
        return comm::tryCast<ToT>(pose, now, *this);
    }

    /* ---------------------------- Operations: Cross-Tree Query ---------------------------- */

    namespace details {
        struct transform_access_t {
            template<tf::ChildLinkCpt ChildT, tf::ChildLinkCpt... ChildTs>
            [[nodiscard]] static bool isEdgeValid(const BaseTransform<ChildTs...>& source) noexcept
            {
                return source.edge_meta_[BaseTransform<ChildTs...>::template kJointIndex<ChildT>]
                    .valid;
            }

            template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT, tf::ChildLinkCpt... ChildTs>
            [[nodiscard]] static bool syncEdgeLazy(
                DynamicTransform<ChildTs...>& source,
                const osal::MonotonicTimePoint* explicit_now,
                std::optional<osal::MonotonicTimePoint>& cached_now
            ) noexcept
            {
                return source.template syncEdgeLazy<ParentT, ChildT>(explicit_now, cached_now);
            }
        };

        template<
            tf::LinkCpt ParentT,
            tf::ChildLinkCpt ChildT,
            TransformSourceCpt HeadSourceT,
            TransformSourceCpt... TailSourceTs>
        [[nodiscard]] inline bool routeSyncValidateEdge(
            [[maybe_unused]] const osal::MonotonicTimePoint* explicit_now,
            [[maybe_unused]] std::optional<osal::MonotonicTimePoint>& cached_now,
            HeadSourceT& head,
            TailSourceTs&... tail
        ) noexcept
        {
            if constexpr (kSourceContainsJoint<HeadSourceT, ChildT>)
            {
                if constexpr (DynamicTransformCpt<HeadSourceT>)
                {
                    return transform_access_t::template syncEdgeLazy<ParentT, ChildT>(
                        head,
                        explicit_now,
                        cached_now
                    );
                }
                else if constexpr (StaticTransformCpt<HeadSourceT>)
                {
                    return transform_access_t::template isEdgeValid<ChildT>(head);
                }
                else
                {
                    return tf::details::isUnitRotation(
                        head.template getRotation<ParentT, ChildT>()
                    );
                }
            }
            else
            {
                return routeSyncValidateEdge<ParentT, ChildT>(explicit_now, cached_now, tail...);
            }
        }

        template<
            tf::LinkCpt AncestorT,
            tf::LinkCpt TargetT,
            TransformSourceCpt... SourceTs>
        [[nodiscard]] inline bool syncValidateChain(
            const osal::MonotonicTimePoint* explicit_now,
            std::optional<osal::MonotonicTimePoint>& cached_now,
            SourceTs&... sources
        ) noexcept
        {
            using ParentT = typename tf::Joint<TargetT>::Parent;
            if (!routeSyncValidateEdge<ParentT, TargetT>(explicit_now, cached_now, sources...))
                [[unlikely]]
            {
                return false;
            }
            if constexpr (std::same_as<ParentT, AncestorT>)
            {
                return true;
            }
            else
            {
                return syncValidateChain<AncestorT, ParentT>(explicit_now, cached_now, sources...);
            }
        }

        template<
            tf::LinkCpt ParentT,
            tf::ChildLinkCpt ChildT,
            TransformSourceCpt HeadSourceT,
            TransformSourceCpt... TailSourceTs>
        [[nodiscard]] constexpr typename ChildT::Transform
        routeGetLocalTransform(const HeadSourceT& head, const TailSourceTs&... tail) noexcept
        {
            if constexpr (kSourceContainsJoint<HeadSourceT, ChildT>)
            {
                return head.template getTransform<ParentT, ChildT>();
            }
            else
            {
                return routeGetLocalTransform<ParentT, ChildT>(tail...);
            }
        }

        template<tf::ScalarCpt TargetScalarT, tf::ScalarCpt SrcScalarT>
        [[nodiscard]] inline tf::Transform<TargetScalarT>
        promoteVerifiedTransform(const tf::Transform<SrcScalarT>& tf) noexcept
        {
            if constexpr (std::same_as<TargetScalarT, SrcScalarT>)
            {
                return tf;
            }
            else
            {
                return tf.template cast<TargetScalarT>().normalized();
            }
        }

        template<
            tf::ScalarCpt CommonScalarT,
            tf::LinkCpt AncestorT,
            tf::LinkCpt TargetT,
            TransformSourceCpt... SourceTs>
        [[nodiscard]] inline tf::Transform<CommonScalarT>
        accumulateVerifiedTransform(const SourceTs&... sources) noexcept
        {
            using ParentT = typename tf::Joint<TargetT>::Parent;
            const tf::Transform<CommonScalarT> edge = promoteVerifiedTransform<CommonScalarT>(
                routeGetLocalTransform<ParentT, TargetT>(sources...)
            );
            if constexpr (std::same_as<ParentT, AncestorT>)
            {
                return edge;
            }
            else
            {
                return accumulateVerifiedTransform<CommonScalarT, AncestorT, ParentT>(sources...)
                    * edge;
            }
        }

        template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        [[nodiscard]] inline std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
        tryLookupTransformImpl(
            const osal::MonotonicTimePoint* explicit_now,
            SourceTs&&... sources
        ) noexcept
        {
            using CommonScalar = tf::details::lookup_scalar_t<FromT, ToT>;
            if constexpr (std::same_as<FromT, ToT>)
            {
                return tf::Transform<CommonScalar>::identity();
            }
            else
            {
                std::optional<osal::MonotonicTimePoint> cached_now {};
                using LCA = tf::LCAT<FromT, ToT>;
                if constexpr (!std::same_as<LCA, FromT>)
                {
                    if (!syncValidateChain<LCA, FromT>(explicit_now, cached_now, sources...))
                        [[unlikely]]
                    {
                        return std::nullopt;
                    }
                }
                if constexpr (!std::same_as<LCA, ToT>)
                {
                    if (!syncValidateChain<LCA, ToT>(explicit_now, cached_now, sources...))
                        [[unlikely]]
                    {
                        return std::nullopt;
                    }
                }

                tf::Transform<CommonScalar> result {};
                if constexpr (std::same_as<LCA, FromT>)
                {
                    result = accumulateVerifiedTransform<CommonScalar, LCA, ToT>(sources...);
                }
                else if constexpr (std::same_as<LCA, ToT>)
                {
                    result =
                        accumulateVerifiedTransform<CommonScalar, LCA, FromT>(sources...).inverse();
                }
                else
                {
                    result =
                        accumulateVerifiedTransform<CommonScalar, LCA, FromT>(sources...).inverse()
                        * accumulateVerifiedTransform<CommonScalar, LCA, ToT>(sources...);
                }

                if constexpr (tf::details::kPathNeedsNormalize<FromT, ToT>)
                {
                    return result.normalized();
                }
                else
                {
                    return result;
                }
            }
        }

        template<tf::LinkCpt ToT, tf::PoseCpt PoseT, TransformSourceCpt... SourceTs>
        [[nodiscard]] inline std::optional<typename ToT::Pose> tryCastImpl(
            const PoseT& pose,
            const osal::MonotonicTimePoint* explicit_now,
            SourceTs&&... sources
        ) noexcept
        {
            using FromT = typename PoseT::LinkType;
            if constexpr (std::same_as<FromT, ToT>)
            {
                if (!tf::details::isUnitRotation(pose.value.rotation)) [[unlikely]]
                {
                    return std::nullopt;
                }
                return pose;
            }
            else
            {
                using CommonScalar = tf::details::lookup_scalar_t<ToT, FromT>;
                tf::Transform<CommonScalar> pose_from {};
                if (!tf::details::tryPromoteTransform<CommonScalar>(pose.value, pose_from))
                    [[unlikely]]
                {
                    return std::nullopt;
                }
                const auto t_opt =
                    tryLookupTransformImpl<ToT, FromT>(explicit_now, sources...);
                if (!t_opt.has_value()) [[unlikely]]
                {
                    return std::nullopt;
                }
                const tf::Transform<CommonScalar> pose_to = ((*t_opt) * pose_from).normalized();
                if constexpr (std::same_as<CommonScalar, typename ToT::Scalar>)
                {
                    return typename ToT::Pose(pose_to);
                }
                else
                {
                    return typename ToT::Pose(pose_to.template cast<typename ToT::Scalar>());
                }
            }
        }
        template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        [[nodiscard]] inline std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
        tryLookupSE3Impl(
            const osal::MonotonicTimePoint* explicit_now,
            SourceTs&&... sources
        ) noexcept
        {
            const auto tf_opt =
                tryLookupTransformImpl<FromT, ToT>(explicit_now, sources...);
            if (!tf_opt.has_value()) [[unlikely]]
            {
                return std::nullopt;
            }
            return tf::details::toSE3Unchecked(*tf_opt);
        }
    } // namespace details

    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] inline std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupTransform(SourceTs&&... sources) noexcept
    {
        return details::tryLookupTransformImpl<FromT, ToT>(nullptr, sources...);
    }

    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] inline std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupTransform(osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept
    {
        return details::tryLookupTransformImpl<FromT, ToT>(&now, sources...);
    }

    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] inline std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupSE3(SourceTs&&... sources) noexcept
    {
        return details::tryLookupSE3Impl<FromT, ToT>(nullptr, sources...);
    }

    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] inline std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupSE3(osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept
    {
        return details::tryLookupSE3Impl<FromT, ToT>(&now, sources...);
    }

    template<tf::LinkCpt ToT, tf::PoseCpt PoseT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<ToT, typename PoseT::LinkType, SourceTs...>
    [[nodiscard]] inline std::optional<typename ToT::Pose>
    tryCast(const PoseT& pose, SourceTs&&... sources) noexcept
    {
        return details::tryCastImpl<ToT>(pose, nullptr, sources...);
    }

    template<tf::LinkCpt ToT, tf::PoseCpt PoseT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<ToT, typename PoseT::LinkType, SourceTs...>
    [[nodiscard]] inline std::optional<typename ToT::Pose>
    tryCast(const PoseT& pose, osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept
    {
        return details::tryCastImpl<ToT>(pose, &now, sources...);
    }

    /* --------------------------- Operations: Wire Batch Packing --------------------------- */

    template<typename BatchT, SharedTransformCpt... SourceTs>
    inline void appendTransformEdges(BatchT& batch, const SourceTs&... sources)
    {
        using EdgePtrT = typename decltype(batch.edges)::value_type;
        using EdgeT = typename EdgePtrT::element_type;
        using Vec3T = typename decltype(std::declval<EdgeT&>().translation)::element_type;
        using QuatT = typename decltype(std::declval<EdgeT&>().rotation)::element_type;

        auto append_source = [&](const auto& src) {
            src.forEachEdge([&](const TransformEdgeSnapshot& snap) {
                if (!snap.valid)
                {
                    return;
                }
                auto edge = std::make_unique<EdgeT>();
                edge->parent_frame.assign(snap.parent_frame);
                edge->child_frame.assign(snap.child_frame);
                edge->stamp_ns = snap.stamp_ns;
                edge->translation = std::make_unique<Vec3T>(
                    snap.translation.x,
                    snap.translation.y,
                    snap.translation.z
                );
                edge->rotation = std::make_unique<QuatT>(
                    snap.rotation.w,
                    snap.rotation.x,
                    snap.rotation.y,
                    snap.rotation.z
                );
                edge->is_static = snap.is_static;
                batch.edges.push_back(std::move(edge));
            });
        };
        (append_source(sources), ...);
    }

    template<typename BatchT, SharedTransformCpt... SourceTs>
    [[nodiscard]] inline BatchT packTransformBatch(
        std::uint64_t timestamp_ns,
        std::uint32_t seq,
        const SourceTs&... sources
    )
    {
        using HeaderT = typename decltype(std::declval<BatchT&>().header)::element_type;
        BatchT batch {};
        batch.header = std::make_unique<HeaderT>(timestamp_ns, seq, 0U);
        appendTransformEdges(batch, sources...);
        return batch;
    }
} // namespace comm
} // namespace mar

#endif //! IMPL__COMM__TF_IMPL_HPP
