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

namespace miniawarch {
namespace comm {
    /* ----------------------------------- BaseTransform ------------------------------------ */

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline BaseTransform<ChildTs...>::BaseTransform(Blackboard&& blackboard) noexcept:
        blackboard_(std::move(blackboard))
    {}

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline void BaseTransform<ChildTs...>::clearMovedFrom() noexcept
    {
        slots_ = SlotPack {};
        edge_meta_.fill(edge_meta_t {});
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline BaseTransform<ChildTs...>::BaseTransform(BaseTransform&& other) noexcept:
        blackboard_(std::move(other.blackboard_)),
        slots_(other.slots_),
        tree_(std::move(other.tree_)),
        edge_meta_(other.edge_meta_)
    {
        other.clearMovedFrom();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline BaseTransform<ChildTs...>&
    BaseTransform<ChildTs...>::operator=(BaseTransform&& other) noexcept
    {
        if (this == &other)
        {
            return *this;
        }
        blackboard_ = std::move(other.blackboard_);
        slots_ = other.slots_;
        tree_ = std::move(other.tree_);
        edge_meta_ = other.edge_meta_;
        other.clearMovedFrom();
        return *this;
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::ChildLinkCpt ChildT>
    inline auto& BaseTransform<ChildTs...>::getSlot() noexcept
        requires kContainsJoint<ChildT>
    {
        return utils::details::getPackElement<kJointIndex<ChildT>>(slots_);
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::ChildLinkCpt ChildT>
    inline const auto& BaseTransform<ChildTs...>::getSlot() const noexcept
        requires kContainsJoint<ChildT>
    {
        return utils::details::getPackElement<kJointIndex<ChildT>>(slots_);
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::ChildLinkCpt ChildT>
    inline void BaseTransform<ChildTs...>::recordEdgeMeta(
        std::uint64_t count,
        std::int64_t timestamp_ns,
        std::int64_t expiration_ns,
        std::int64_t stamp_ns
    ) noexcept
        requires kContainsJoint<ChildT>
    {
        edge_meta_[kJointIndex<ChildT>] = edge_meta_t { count, timestamp_ns, expiration_ns, stamp_ns };
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    inline void BaseTransform<ChildTs...>::resolveAllSlots()
    {
        Tree::forEach([this]<typename ParentT, typename ChildT>() {
            using Record = utils::StampedTransform<typename ChildT::Scalar>;
            const std::string key = details::makeEdgeKey<ParentT, ChildT>();
            getSlot<ChildT>() = blackboard_.resolve<Record>(key);
        });
    }

    template<utils::ChildLinkCpt... ChildTs>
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
            using Record = utils::StampedTransform<typename ChildT::Scalar>;
            Record record {};
            record.transform = initial_tree.template getTransform<ParentT, ChildT>();
            record.stamp_ns = init_stamp.nanoseconds();
            bb.add(details::makeEdgeKey<ParentT, ChildT>(), record, expiration);
        });
        bb.create(open_mode);
        return bb;
    }

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline std::uint64_t BaseTransform<ChildTs...>::getCount() const noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return getSlot<ChildT>().getCount();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline osal::MonotonicTimePoint BaseTransform<ChildTs...>::getStamp() const noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return osal::MonotonicTimePoint::fromNanoseconds(edge_meta_[kJointIndex<ChildT>].stamp_ns);
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline typename ChildT::Transform BaseTransform<ChildTs...>::getTransform() const noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getTransform<ParentT, ChildT>();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline typename ChildT::SE3 BaseTransform<ChildTs...>::getSE3() const
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getSE3<ParentT, ChildT>();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline const typename ChildT::Translation&
    BaseTransform<ChildTs...>::getTranslation() const noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getTranslation<ParentT, ChildT>();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline const typename ChildT::Rotation& BaseTransform<ChildTs...>::getRotation() const noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return tree_.template getRotation<ParentT, ChildT>();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt FromT, utils::LinkCpt ToT>
        requires utils::ConnectedLinksCpt<FromT, ToT>
    inline manif::SE3<utils::details::lookup_scalar_t<FromT, ToT>>
    BaseTransform<ChildTs...>::lookupSE3() const noexcept(utils::details::kNoDebugUnitCheck)
        requires utils::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return tree_.template lookupSE3<FromT, ToT>();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt FromT, utils::LinkCpt ToT>
        requires utils::ConnectedLinksCpt<FromT, ToT>
    inline utils::Transform<utils::details::lookup_scalar_t<FromT, ToT>>
    BaseTransform<ChildTs...>::lookupTransform() const noexcept(utils::details::kNoDebugUnitCheck)
        requires utils::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return tree_.template lookupTransform<FromT, ToT>();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ToT, utils::PoseCpt PoseT>
    inline typename ToT::Pose
    BaseTransform<ChildTs...>::cast(const PoseT& pose) const
        noexcept(utils::details::kNoDebugUnitCheck)
        requires utils::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>
    {
        return tree_.template cast<ToT>(pose);
    }

    /* ---------------------------------- StaticTransform ----------------------------------- */

    template<utils::ChildLinkCpt... ChildTs>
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
        Tree::forEach([this, stamp_ns, exp_ns]<typename, typename ChildT>() {
            this->template recordEdgeMeta<ChildT>(1ULL, stamp_ns, exp_ns, stamp_ns);
        });
    }

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline StaticTransform<ChildTs...>::StaticTransform(
        std::string_view name,
        osal::SHMOpenMode open_mode
    ):
        StaticTransform(internal_tag_t {}, name, std::optional<std::string_view> {}, open_mode)
    {}

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    inline void StaticTransform<ChildTs...>::pullAllImmutableOnce()
    {
        const osal::MonotonicTimePoint now = osal::MonotonicTimePoint::now();
        auto pull_one = [this, now]<typename ChildT>() -> utils::Joint<ChildT> {
            const auto snap = this->template getSlot<ChildT>().readWithMeta(now);
            if (!snap.has_value())
            {
                throw std::runtime_error(
                    "StaticTransform: failed to read immutable edge from shared memory"
                );
            }
            this->template recordEdgeMeta<ChildT>(
                snap->count,
                snap->timestamp_ns,
                snap->expiration_ns,
                snap->value.stamp_ns
            );
            return utils::Joint<ChildT>(snap->value.transform);
        };
        this->tree_ = Tree(pull_one.template operator()<ChildTs>()...);
    }

    /* ---------------------------------- DynamicTransform ---------------------------------- */

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline DynamicTransform<ChildTs...>::DynamicTransform(
        std::string_view name,
        osal::SHMOpenMode open_mode
    ):
        DynamicTransform(internal_tag_t {}, name, std::optional<std::string_view> {}, open_mode)
    {}

    template<utils::ChildLinkCpt... ChildTs>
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

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::Transform& transform,
        osal::MonotonicTimePoint stamp,
        osal::Duration expiration,
        osal::MonotonicTimePoint write_now
    )
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        using Record = utils::StampedTransform<typename ChildT::Scalar>;
        Record record {};
        record.transform = transform;
        record.stamp_ns = stamp.nanoseconds();

        const std::uint64_t new_count =
            this->template getSlot<ChildT>().write(record, expiration, write_now);

        this->tree_.template setTransform<ParentT, ChildT>(transform);
        this->template recordEdgeMeta<ChildT>(
            new_count,
            write_now.nanoseconds(),
            expiration.nanoseconds(),
            record.stamp_ns
        );
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::Translation& translation,
        const typename ChildT::Rotation& rotation,
        osal::MonotonicTimePoint stamp,
        osal::Duration expiration,
        osal::MonotonicTimePoint write_now
    )
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        setTransform<ParentT, ChildT>(
            typename ChildT::Transform { translation, rotation },
            stamp,
            expiration,
            write_now
        );
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::setTransform(
        const typename ChildT::SE3& SE3,
        osal::MonotonicTimePoint stamp,
        osal::Duration expiration,
        osal::MonotonicTimePoint write_now
    )
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        setTransform<ParentT, ChildT>(
            ChildT::Transform::fromSE3(SE3),
            stamp,
            expiration,
            write_now
        );
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline void DynamicTransform<ChildTs...>::releaseWrite() noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        this->template getSlot<ChildT>().releaseWrite();
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline bool DynamicTransform<ChildTs...>::syncEdge(osal::MonotonicTimePoint now) noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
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
            return !details::isExpiredTimestamp(meta.timestamp_ns, meta.expiration_ns, now);
        }

        const auto snap = slot.readWithMeta(now);
        if (!snap.has_value())
        {
            return false;
        }
        this->tree_.template setTransform<ParentT, ChildT>(snap->value.transform);
        this->template recordEdgeMeta<ChildT>(
            snap->count,
            snap->timestamp_ns,
            snap->expiration_ns,
            snap->value.stamp_ns
        );
        return true;
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    inline bool DynamicTransform<ChildTs...>::syncAll(osal::MonotonicTimePoint now) noexcept
    {
        bool all_ok = true;
        Tree::forEach([this, now, &all_ok]<typename ParentT, typename ChildT>() {
            if (!syncEdge<ParentT, ChildT>(now))
            {
                all_ok = false;
            }
        });
        return all_ok;
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ParentT, utils::ChildLinkCpt ChildT>
    inline bool
    DynamicTransform<ChildTs...>::isEdgeExpired(osal::MonotonicTimePoint now) const noexcept
        requires utils::TreeHasEdgeCpt<Tree, ParentT, ChildT>
    {
        return this->template getSlot<ChildT>().isExpired(now);
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt FromT, utils::LinkCpt ToT>
        requires utils::ConnectedLinksCpt<FromT, ToT>
    inline std::optional<manif::SE3<utils::details::lookup_scalar_t<FromT, ToT>>>
    DynamicTransform<ChildTs...>::tryLookupSE3(osal::MonotonicTimePoint now) noexcept
        requires utils::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return comm::tryLookupSE3<FromT, ToT>(now, *this);
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt FromT, utils::LinkCpt ToT>
        requires utils::ConnectedLinksCpt<FromT, ToT>
    inline std::optional<utils::Transform<utils::details::lookup_scalar_t<FromT, ToT>>>
    DynamicTransform<ChildTs...>::tryLookupTransform(osal::MonotonicTimePoint now) noexcept
        requires utils::TreesContainPathCpt<FromT, ToT, Tree>
    {
        return comm::tryLookupTransform<FromT, ToT>(now, *this);
    }

    template<utils::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    template<utils::LinkCpt ToT, utils::PoseCpt PoseT>
    inline std::optional<typename ToT::Pose>
    DynamicTransform<ChildTs...>::tryCast(
        const PoseT& pose,
        osal::MonotonicTimePoint now
    ) noexcept
        requires utils::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>
    {
        return comm::tryCast<ToT>(pose, now, *this);
    }

    /* ---------------------------- Operations: Cross-Tree Query ---------------------------- */

    namespace details {
        template<
            utils::LinkCpt ParentT,
            utils::ChildLinkCpt ChildT,
            TransformSourceCpt HeadSourceT,
            TransformSourceCpt... TailSourceTs>
        [[nodiscard]] inline bool routeTryGetTransform(
            osal::MonotonicTimePoint now,
            typename ChildT::Transform& out,
            HeadSourceT& head,
            TailSourceTs&... tail
        ) noexcept
        {
            if constexpr (kSourceContainsJoint<HeadSourceT, ChildT>)
            {
                if constexpr (DynamicTransformCpt<HeadSourceT>)
                {
                    if (!head.template syncEdge<ParentT, ChildT>(now)) [[unlikely]]
                    {
                        return false;
                    }
                }
                out = head.template getTransform<ParentT, ChildT>();
                return true;
            }
            else
            {
                return routeTryGetTransform<ParentT, ChildT>(now, out, tail...);
            }
        }

        template<
            utils::ScalarCpt CommonScalarT,
            utils::LinkCpt AncestorT,
            utils::LinkCpt TargetT,
            TransformSourceCpt... SourceTs>
        [[nodiscard]] inline bool tryAccumulateTransform(
            osal::MonotonicTimePoint now,
            utils::Transform<CommonScalarT>& out,
            SourceTs&... sources
        ) noexcept
        {
            using ParentT = typename utils::Joint<TargetT>::Parent;
            typename TargetT::Transform raw_edge {};
            if (!routeTryGetTransform<ParentT, TargetT>(now, raw_edge, sources...)) [[unlikely]]
            {
                return false;
            }
            utils::Transform<CommonScalarT> edge {};
            if (!utils::details::tryPromoteTransform<CommonScalarT>(raw_edge, edge)) [[unlikely]]
            {
                return false;
            }
            if constexpr (std::same_as<ParentT, AncestorT>)
            {
                out = edge;
                return true;
            }
            else
            {
                utils::Transform<CommonScalarT> prefix {};
                if (!tryAccumulateTransform<CommonScalarT, AncestorT, ParentT>(
                        now,
                        prefix,
                        sources...
                    )) [[unlikely]]
                {
                    return false;
                }
                out = prefix * edge;
                return true;
            }
        }
    } // namespace details

    template<utils::LinkCpt FromT, utils::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] inline std::optional<utils::Transform<utils::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupTransform(osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept
    {
        using CommonScalar = utils::details::lookup_scalar_t<FromT, ToT>;
        if constexpr (std::same_as<FromT, ToT>)
        {
            return utils::Transform<CommonScalar>::identity();
        }
        else
        {
            using Lca = utils::LcaT<FromT, ToT>;
            utils::Transform<CommonScalar> from_tf {};
            utils::Transform<CommonScalar> to_tf {};
            if constexpr (!std::same_as<Lca, FromT>)
            {
                if (!details::tryAccumulateTransform<CommonScalar, Lca, FromT>(
                        now,
                        from_tf,
                        sources...
                    )) [[unlikely]]
                {
                    return std::nullopt;
                }
            }
            if constexpr (!std::same_as<Lca, ToT>)
            {
                if (!details::tryAccumulateTransform<CommonScalar, Lca, ToT>(
                        now,
                        to_tf,
                        sources...
                    )) [[unlikely]]
                {
                    return std::nullopt;
                }
            }

            utils::Transform<CommonScalar> result {};
            if constexpr (std::same_as<Lca, FromT>)
            {
                result = to_tf;
            }
            else if constexpr (std::same_as<Lca, ToT>)
            {
                result = from_tf.inverse();
            }
            else
            {
                result = from_tf.inverse() * to_tf;
            }

            if constexpr (utils::details::kPathNeedsNormalize<FromT, ToT>)
            {
                return result.normalized();
            }
            else
            {
                return result;
            }
        }
    }

    template<utils::LinkCpt FromT, utils::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] inline std::optional<manif::SE3<utils::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupSE3(osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept
    {
        const auto tf_opt = tryLookupTransform<FromT, ToT>(now, sources...);
        if (!tf_opt.has_value()) [[unlikely]]
        {
            return std::nullopt;
        }
        return utils::details::toSE3Unchecked(*tf_opt);
    }

    template<utils::LinkCpt ToT, utils::PoseCpt PoseT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<ToT, typename PoseT::LinkType, SourceTs...>
    [[nodiscard]] inline std::optional<typename ToT::Pose>
    tryCast(const PoseT& pose, osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept
    {
        using FromT = typename PoseT::LinkType;
        if constexpr (std::same_as<FromT, ToT>)
        {
            if (!utils::details::isUnitRotation(pose.value.rotation)) [[unlikely]]
            {
                return std::nullopt;
            }
            return pose;
        }
        else
        {
            using CommonScalar = utils::details::lookup_scalar_t<ToT, FromT>;
            utils::Transform<CommonScalar> pose_from {};
            if (!utils::details::tryPromoteTransform<CommonScalar>(pose.value, pose_from))
                [[unlikely]]
            {
                return std::nullopt;
            }
            const auto t_opt = tryLookupTransform<ToT, FromT>(now, sources...);
            if (!t_opt.has_value()) [[unlikely]]
            {
                return std::nullopt;
            }
            const utils::Transform<CommonScalar> pose_to = ((*t_opt) * pose_from).normalized();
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
} // namespace comm
} // namespace miniawarch

#endif //! IMPL__COMM__TF_IMPL_HPP
