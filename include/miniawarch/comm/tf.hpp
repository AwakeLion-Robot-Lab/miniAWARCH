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

#ifndef COMM__TF_HPP
#define COMM__TF_HPP

// C++ standard library
#include <array>
/* required before <manif/SE3.h> (manif 0.0.5 omits <cassert>) */
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <type_traits>

// manif library
#include <manif/SE3.h>

// miniAWARCH library
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"
#include "miniawarch/utils/tf_traits.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief inter-process and remote communication layer
 */
namespace comm {
    namespace layout {
        template<>
        struct TypeTag<tf::Transform<float>> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.tf.Transform<float>";
            }
        };

        template<>
        struct TypeTag<tf::Transform<double>> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.tf.Transform<double>";
            }
        };

        template<>
        struct TypeTag<tf::StampedTransform<float>> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.tf.StampedTransform<float>";
            }
        };

        template<>
        struct TypeTag<tf::StampedTransform<double>> {
            static constexpr std::string_view getName() noexcept
            {
                return "mar.tf.StampedTransform<double>";
            }
        };
    } // namespace layout

    /***
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief concept detecting coordinate frame tags declaring `static constexpr kName`
         * @tparam LinkT coordinate frame tag type
         */
        template<typename LinkT>
        concept HasLinkNameCpt = requires {
            { LinkT::kName } -> std::convertible_to<std::string_view>;
            requires !std::string_view(LinkT::kName).empty();
        };

        /***
         * @brief resolve the canonical frame name for `LinkT` (`LinkT::kName` or `TypeTag` name)
         * @tparam LinkT coordinate frame tag type
         */
        template<tf::LinkCpt LinkT>
        [[nodiscard]] constexpr std::string_view resolveLinkName() noexcept
        {
            if constexpr (HasLinkNameCpt<LinkT>)
            {
                return std::string_view(LinkT::kName);
            }
            else
            {
                return layout::TypeTag<LinkT>::getName();
            }
        }

        /***
         * @brief build deterministic per-edge blackboard key `"<ParentName>-><ChildName>"`
         * @tparam ParentT parent coordinate frame type
         * @tparam ChildT child coordinate frame type
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] inline std::string makeEdgeKey()
        {
            const std::string_view parent_name = resolveLinkName<ParentT>();
            const std::string_view child_name = resolveLinkName<ChildT>();
            std::string key;
            key.reserve(parent_name.size() + 2U + child_name.size());
            key.append(parent_name);
            key.append("->");
            key.append(child_name);
            return key;
        }

        /***
         * @brief constraint satisfied by non-empty unique default-initializable nothrow-movable
         *        child-link parameter packs
         */
        template<typename... ChildTs>
        concept UniqueChildLinksCpt = (sizeof...(ChildTs) > 0U)
            && (tf::ChildLinkCpt<ChildTs> && ...)
            && tf::details::kAreTypesUnique<ChildTs...>
            && (std::default_initializable<tf::Joint<ChildTs>> && ...)
            && ((std::is_nothrow_move_constructible_v<tf::Joint<ChildTs>>
                 && std::is_nothrow_move_assignable_v<tf::Joint<ChildTs>>)
                && ...);

        /***
         * @brief constraint satisfied when all edges in `ChildTs...` are fixed joints constructible
         *        from `Transform`
         */
        template<typename... ChildTs>
        concept FixedChildLinksCpt = UniqueChildLinksCpt<ChildTs...>
            && (tf::FixedJointCpt<typename tf::Joint<ChildTs>::Parent, ChildTs> && ...)
            && (std::constructible_from<tf::Joint<ChildTs>, const typename ChildTs::Transform&>
                && ...);

        /***
         * @brief constraint satisfied when all edges in `ChildTs...` are dynamic joints writable
         *        from `Transform`
         */
        template<typename... ChildTs>
        concept DynamicChildLinksCpt = UniqueChildLinksCpt<ChildTs...>
            && (tf::DynamicJointCpt<typename tf::Joint<ChildTs>::Parent, ChildTs> && ...)
            && (tf::WritableJointCpt<
                    typename tf::Joint<ChildTs>::Parent,
                    ChildTs,
                    const typename ChildTs::Transform&>
                && ...);

        /***
         * @brief constraint satisfied when `UrdfModelT` supports building a fixed
         *        `tf::TransformTree<ChildTs...>` via ADL-resolved
         *        `makeStaticTreeFromURDF<ChildTs...>(model)`
         */
        template<typename UrdfModelT, typename... ChildTs>
        concept URDFStaticModelForCpt = requires(const UrdfModelT& model) {
            {
                makeStaticTreeFromURDF<ChildTs...>(model)
            } -> std::same_as<tf::TransformTree<ChildTs...>>;
        };

        struct transform_access_t;
    } // namespace details

    /* ------------------------------- Types: SharedTransform ------------------------------- */

    /***
     * @brief runtime-named snapshot of one directed coordinate transform edge
     */
    struct TransformEdgeSnapshot {
        std::string_view parent_frame {};
        std::string_view child_frame {};
        std::int64_t stamp_ns { 0LL };
        tf::Translation<double> translation {};
        tf::Rotation<double> rotation {};
        bool is_static { false };
        bool valid { false };
    };

    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    class StaticTransform;

    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    class DynamicTransform;

    /***
     * @brief base class managing shared-memory blackboard transport, contiguous pre-resolved slot
     *        handles, and a local contiguous `tf::TransformTree` mirror
     * @tparam ChildTs distinct non-root child coordinate frame types managed by this instance
     * @details each directed edge `Parent -> Child` occupies its own `Blackboard` `LocalData` slot
     *          holding a padding-free `tf::StampedTransform<Scalar>`, isolating per-edge Linux
     *          OFD write locks and TTL policies while supporting subset attachment across
     *          processes. Pre-resolved `Blackboard::SlotHandle` instances live in a contiguous
     *          `tf::details::contiguous_pack_t` and remain valid across moves of this object.
     */
    template<tf::ChildLinkCpt... ChildTs>
        requires details::UniqueChildLinksCpt<ChildTs...>
    class BaseTransform {
    public:
        /***
         * @brief underlying contiguous local transform tree type
         */
        using Tree = tf::TransformTree<ChildTs...>;

        /***
         * @brief contiguous pack of pre-resolved per-edge `Blackboard::SlotHandle` instances
         */
        using SlotPack = tf::details::contiguous_pack_t<
            Blackboard::SlotHandle<tf::StampedTransform<typename ChildTs::Scalar>>...>;

        /***
         * @brief total number of directed edges managed by this instance
         */
        static constexpr std::size_t kJointCount = sizeof...(ChildTs);

        /***
         * @brief `true` when this transform manages `Joint<ChildT>`
         */
        template<tf::LinkCpt ChildT>
        static constexpr bool kContainsJoint = Tree::template kContainsJoint<ChildT>;

        /***
         * @brief zero-based contiguous edge index of `ChildT`
         */
        template<tf::LinkCpt ChildT>
            requires kContainsJoint<ChildT>
        static constexpr std::size_t kJointIndex = Tree::template kJointIndex<ChildT>;

        BaseTransform() = delete;
        BaseTransform(const BaseTransform&) = delete;
        BaseTransform& operator=(const BaseTransform&) = delete;

        /***
         * @brief check whether this instance owns the backing `Blackboard` segment
         */
        [[nodiscard]] bool isOwner() const noexcept
        {
            return blackboard_.isOwner();
        }

        /***
         * @brief check whether the backing `Blackboard` and ancestor chain have active live owners
         */
        [[nodiscard]] bool isSessionOk() const noexcept
        {
            return blackboard_.isSessionOk();
        }

        /***
         * @brief check whether the backing `Blackboard` is linked to a parent blackboard
         */
        [[nodiscard]] bool hasParent() const noexcept
        {
            return blackboard_.hasParent();
        }

        /***
         * @brief get logical `Blackboard` name
         */
        [[nodiscard]] std::string_view getName() const noexcept
        {
            return blackboard_.getName();
        }

        /***
         * @brief read-only view of the local contiguous `tf::TransformTree` mirror
         */
        [[nodiscard]] const Tree& getTree() const noexcept
        {
            return tree_;
        }

        /***
         * @brief read the live monotonic commit count for edge `ParentT -> ChildT` via its
         *        pre-resolved slot handle
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] std::uint64_t getCount() const noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief read the cached monotonic sample timestamp (ns) of edge `ParentT -> ChildT`
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] osal::MonotonicTimePoint getStamp() const noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief read the local mirrored POD `Transform` for edge `ParentT -> ChildT`
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] typename ChildT::Transform getTransform() const noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief materialize `manif::SE3` from the local mirror for edge `ParentT -> ChildT`
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] typename ChildT::SE3 getSE3() const
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief read the local mirrored 3D translation POD for edge `ParentT -> ChildT`
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] const typename ChildT::Translation& getTranslation() const noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief read the local mirrored Hamilton quaternion POD for edge `ParentT -> ChildT`
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] const typename ChildT::Rotation& getRotation() const noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief compose `T_{From -> To}` as `manif::SE3` from the local contiguous mirror
         */
        template<tf::LinkCpt FromT, tf::LinkCpt ToT>
            requires tf::ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>
        lookupSE3() const noexcept(tf::details::kNoDebugUnitCheck)
            requires tf::TreesContainPathCpt<FromT, ToT, Tree>;

        /***
         * @brief compose `T_{From -> To}` as POD `Transform` from the local contiguous mirror
         */
        template<tf::LinkCpt FromT, tf::LinkCpt ToT>
            requires tf::ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>
        lookupTransform() const noexcept(tf::details::kNoDebugUnitCheck)
            requires tf::TreesContainPathCpt<FromT, ToT, Tree>;

        /***
         * @brief transform a strongly-typed 6-DoF `Pose` into `ToT` using the local mirror
         */
        template<tf::LinkCpt ToT, tf::PoseCpt PoseT>
        [[nodiscard]] typename ToT::Pose
        cast(const PoseT& pose) const noexcept(tf::details::kNoDebugUnitCheck)
            requires tf::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>;

        /***
         * @brief iterate every managed directed edge in compile-time pack order from the local
         *        mirror with zero heap allocation, invoking `visitor(const TransformEdgeSnapshot&)`
         * @details reads the local mirror without performing shared-memory synchronization; call
         *          `DynamicTransform::syncAll()` beforehand when up-to-date dynamic edges are
         *          needed
         */
        template<typename VisitorFn>
            requires std::invocable<VisitorFn&, const TransformEdgeSnapshot&>
        void forEachEdge(VisitorFn&& visitor) const;

    protected:
        friend struct details::transform_access_t;

        /***
         * @brief cache-localized per-edge commit counter, TTL bounds, sample timestamp, and cached
         *        unit-rotation validity
         */
        struct edge_meta_t {
            std::uint64_t count { 0ULL };
            std::int64_t timestamp_ns { 0LL };
            std::int64_t expiration_ns { 0LL };
            std::int64_t stamp_ns { 0LL };
            bool valid { false };
        };

        explicit BaseTransform(Blackboard&& blackboard) noexcept;

        /***
         * @brief move constructor transferring blackboard ownership and pre-resolved slot handles
         */
        BaseTransform(BaseTransform&& other) noexcept;

        /***
         * @brief move assignment transferring blackboard ownership and pre-resolved slot handles
         */
        BaseTransform& operator=(BaseTransform&& other) noexcept;

        /***
         * @brief release the backing `Blackboard` mapping on destruction
         */
        ~BaseTransform() = default;

        template<tf::ChildLinkCpt ChildT>
        [[nodiscard]] auto& getSlot() noexcept
            requires kContainsJoint<ChildT>;

        template<tf::ChildLinkCpt ChildT>
        [[nodiscard]] const auto& getSlot() const noexcept
            requires kContainsJoint<ChildT>;

        template<tf::ChildLinkCpt ChildT>
        void recordEdgeMeta(
            std::uint64_t count,
            std::int64_t timestamp_ns,
            std::int64_t expiration_ns,
            std::int64_t stamp_ns,
            bool valid
        ) noexcept
            requires kContainsJoint<ChildT>;

        void clearMovedFrom() noexcept;
        void resolveAllSlots();

        static Blackboard createBlackboard(
            std::string_view name,
            std::optional<std::string_view> parent_name,
            const Tree& initial_tree,
            osal::MonotonicTimePoint init_stamp,
            osal::Duration expiration,
            osal::SHMOpenMode open_mode
        );

        static Blackboard attachBlackboard(
            std::string_view name,
            std::optional<std::string_view> parent_name,
            osal::SHMOpenMode open_mode
        );

        /***
         * @brief owning or attached shared-memory blackboard (constructed first, destroyed last)
         */
        Blackboard blackboard_;

        /***
         * @brief contiguous pack of pre-resolved per-edge slot handles
         */
        SlotPack slots_ {};

        /***
         * @brief local contiguous transform tree mirror
         */
        Tree tree_ {};

        /***
         * @brief per-edge cached commit counters, TTL bounds, monotonic sample timestamps, and
         *        unit-rotation validity flags
         */
        std::array<edge_meta_t, kJointCount> edge_meta_ {};
    };

    /***
     * @brief cross-process shared immutable transform tree holding only `FixedJoint` edges
     * @tparam ChildTs distinct non-root child links whose `Joint<ChildT>` satisfies `FixedJointCpt`
     * @details creator publishes all static extrinsics once with `Duration::max()` TTL; joiners
     *          pull all edges once during attachment into an immutable local contiguous
     *          `tf::TransformTree`. All runtime transform reads execute strictly on local
     *          contiguous memory with zero atomic loads and zero shared-memory copies (`getCount()`
     *          queries shared memory directly). Runtime mutators are pruned at compile time.
     */
    template<tf::ChildLinkCpt... ChildTs>
        requires details::FixedChildLinksCpt<ChildTs...>
    class StaticTransform final: public BaseTransform<ChildTs...> {
    public:
        /***
         * @brief base class alias
         */
        using Base = BaseTransform<ChildTs...>;

        /***
         * @brief underlying local contiguous transform tree type
         */
        using Tree = typename Base::Tree;

        StaticTransform() = delete;
        StaticTransform(const StaticTransform&) = delete;
        StaticTransform& operator=(const StaticTransform&) = delete;
        StaticTransform(StaticTransform&&) noexcept = default;
        StaticTransform& operator=(StaticTransform&&) noexcept = default;
        ~StaticTransform() = default;

        /***
         * @brief create a standalone static transform blackboard populated from `initial_tree`
         * @param name logical blackboard name
         * @param initial_tree fixed extrinsic transforms published with `Duration::max()` TTL
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         */
        StaticTransform(
            std::string_view name,
            const Tree& initial_tree,
            osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover
        );

        /***
         * @brief create a child static transform blackboard linked to `parent_name`
         * @param name logical child blackboard name
         * @param parent_name existing parent blackboard name
         * @param initial_tree fixed extrinsic transforms published with `Duration::max()` TTL
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         */
        StaticTransform(
            std::string_view name,
            std::string_view parent_name,
            const Tree& initial_tree,
            osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover
        );

        /***
         * @brief attach to an existing static transform blackboard and pull all edges once
         * @param name logical blackboard name
         * @param open_mode must be `osal::SHMOpenMode::OpenExisting`
         * @throw std::runtime_error any required static edge is missing, mismatched, or unreadable
         */
        StaticTransform(std::string_view name, osal::SHMOpenMode open_mode);

        /***
         * @brief attach to an existing child static transform blackboard and verify its parent
         * @param name logical child blackboard name
         * @param parent_name expected parent blackboard name
         * @param open_mode must be `osal::SHMOpenMode::OpenExisting`
         * @throw std::runtime_error parent mismatch or any required static edge is unreadable
         */
        StaticTransform(
            std::string_view name,
            std::string_view parent_name,
            osal::SHMOpenMode open_mode
        );

        /***
         * @brief create a standalone static transform blackboard populated from a parsed URDF
         *        model
         * @tparam UrdfModelT parsed URDF model type (such as `mar::urdf::Model`)
         * @param name logical blackboard name
         * @param model parsed URDF model supplying all managed fixed edges
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         * @note callers must include `miniawarch/utils/urdf_parser.hpp` (or
         *       `miniawarch/miniawarch.hpp`) so `makeStaticTreeFromURDF` is found via ADL
         */
        template<typename UrdfModelT>
        [[nodiscard]] static StaticTransform fromURDF(
            std::string_view name,
            const UrdfModelT& model,
            osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover
        )
            requires details::URDFStaticModelForCpt<UrdfModelT, ChildTs...>;

        /***
         * @brief create a child static transform blackboard populated from a parsed URDF model
         * @tparam UrdfModelT parsed URDF model type (such as `mar::urdf::Model`)
         * @param name logical child blackboard name
         * @param parent_name existing parent blackboard name
         * @param model parsed URDF model supplying all managed fixed edges
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         * @note callers must include `miniawarch/utils/urdf_parser.hpp` (or
         *       `miniawarch/miniawarch.hpp`) so `makeStaticTreeFromURDF` is found via ADL
         */
        template<typename UrdfModelT>
        [[nodiscard]] static StaticTransform fromURDF(
            std::string_view name,
            std::string_view parent_name,
            const UrdfModelT& model,
            osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover
        )
            requires details::URDFStaticModelForCpt<UrdfModelT, ChildTs...>;

    private:
        struct internal_tag_t {};

        StaticTransform(
            internal_tag_t,
            std::string_view name,
            std::optional<std::string_view> parent_name,
            const Tree& initial_tree,
            osal::MonotonicTimePoint init_stamp,
            osal::SHMOpenMode open_mode
        );

        StaticTransform(
            internal_tag_t,
            std::string_view name,
            std::optional<std::string_view> parent_name,
            osal::SHMOpenMode open_mode
        );

        void pullAllImmutableOnce();
    };

    /***
     * @brief cross-process shared mutable transform tree holding only `DynamicJoint` edges
     * @tparam ChildTs distinct non-root child links whose `Joint<ChildT>` satisfies
     *                 `DynamicJointCpt`
     * @details supports independent multi-process writers on distinct edges via per-slot Linux OFD
     *          locks, count-short-circuit incremental sync (`syncEdge` / `syncAll`), and
     *          TTL-checked queries (`tryLookupSE3`, `tryLookupTransform`, `tryCast`) that only
     *          synchronize dynamic edges actually traversed along `From -> LCA -> To`
     */
    template<tf::ChildLinkCpt... ChildTs>
        requires details::DynamicChildLinksCpt<ChildTs...>
    class DynamicTransform final: public BaseTransform<ChildTs...> {
    public:
        /***
         * @brief base class alias
         */
        using Base = BaseTransform<ChildTs...>;

        /***
         * @brief underlying local contiguous transform tree type
         */
        using Tree = typename Base::Tree;

        DynamicTransform() = delete;
        DynamicTransform(const DynamicTransform&) = delete;
        DynamicTransform& operator=(const DynamicTransform&) = delete;
        DynamicTransform(DynamicTransform&&) noexcept = default;
        DynamicTransform& operator=(DynamicTransform&&) noexcept = default;
        ~DynamicTransform() = default;

        /***
         * @brief create a standalone dynamic transform blackboard initialized to identity edges
         * @param name logical blackboard name
         * @param default_expiration initial TTL duration for all staged edges
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         */
        explicit DynamicTransform(
            std::string_view name,
            osal::Duration default_expiration = osal::Duration::max(),
            osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover
        );

        /***
         * @brief create a standalone dynamic transform blackboard from `initial_tree`
         * @param name logical blackboard name
         * @param initial_tree initial edge transforms
         * @param default_expiration initial TTL duration for all staged edges
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         */
        DynamicTransform(
            std::string_view name,
            const Tree& initial_tree,
            osal::Duration default_expiration = osal::Duration::max(),
            osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover
        );

        /***
         * @brief create a child dynamic transform blackboard linked to `parent_name`
         * @param name logical child blackboard name
         * @param parent_name existing parent blackboard name
         * @param initial_tree initial edge transforms
         * @param default_expiration initial TTL duration for all staged edges
         * @param open_mode creation policy (`CreateOrRecover` or `CreateExclusive`)
         */
        DynamicTransform(
            std::string_view name,
            std::string_view parent_name,
            const Tree& initial_tree,
            osal::Duration default_expiration = osal::Duration::max(),
            osal::SHMOpenMode open_mode = osal::SHMOpenMode::CreateOrRecover
        );

        /***
         * @brief attach to an existing dynamic transform blackboard (full tree or edge subset)
         * @param name logical blackboard name
         * @param open_mode must be `osal::SHMOpenMode::OpenExisting`
         */
        DynamicTransform(std::string_view name, osal::SHMOpenMode open_mode);

        /***
         * @brief attach to an existing child dynamic transform blackboard and verify its parent
         * @param name logical child blackboard name
         * @param parent_name expected parent blackboard name
         * @param open_mode must be `osal::SHMOpenMode::OpenExisting`
         */
        DynamicTransform(
            std::string_view name,
            std::string_view parent_name,
            osal::SHMOpenMode open_mode
        );

        /***
         * @brief publish a POD `Transform` update for edge `ParentT -> ChildT` using a single
         *        monotonic clock sample for both payload stamp and write time
         * @tparam ParentT expected parent coordinate frame type
         * @tparam ChildT managed child coordinate frame type
         * @param transform new `ParentT -> ChildT` POD transform
         * @param expiration TTL duration from write time (`Duration::max()` never expires)
         * @throw std::logic_error called on a moved-from instance
         * @throw std::system_error per-slot OFD lock held by another instance (`EWOULDBLOCK`)
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        void setTransform(
            const typename ChildT::Transform& transform,
            osal::Duration expiration = osal::Duration::max()
        )
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief publish a POD `Transform` update for edge `ParentT -> ChildT` with explicit
         *        timestamps
         * @tparam ParentT expected parent coordinate frame type
         * @tparam ChildT managed child coordinate frame type
         * @param transform new `ParentT -> ChildT` POD transform
         * @param stamp monotonic sample acquisition timestamp recorded in payload
         * @param expiration TTL duration from `write_now` (`Duration::max()` never expires)
         * @param write_now monotonic write time recorded in `Blackboard` control metadata
         * @throw std::logic_error called on a moved-from instance
         * @throw std::system_error per-slot OFD lock held by another instance (`EWOULDBLOCK`)
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        void setTransform(
            const typename ChildT::Transform& transform,
            osal::MonotonicTimePoint stamp,
            osal::Duration expiration = osal::Duration::max(),
            osal::MonotonicTimePoint write_now = osal::MonotonicTimePoint::now()
        )
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief publish a `(Translation, Rotation)` update for edge `ParentT -> ChildT` using a
         *        single monotonic clock sample
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        void setTransform(
            const typename ChildT::Translation& translation,
            const typename ChildT::Rotation& rotation,
            osal::Duration expiration = osal::Duration::max()
        )
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief publish a `(Translation, Rotation)` update for edge `ParentT -> ChildT` with
         *        explicit timestamps
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        void setTransform(
            const typename ChildT::Translation& translation,
            const typename ChildT::Rotation& rotation,
            osal::MonotonicTimePoint stamp,
            osal::Duration expiration = osal::Duration::max(),
            osal::MonotonicTimePoint write_now = osal::MonotonicTimePoint::now()
        )
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief publish a `manif::SE3` update for edge `ParentT -> ChildT` using a single
         *        monotonic clock sample
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        void setTransform(
            const typename ChildT::SE3& SE3,
            osal::Duration expiration = osal::Duration::max()
        )
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief publish a `manif::SE3` update for edge `ParentT -> ChildT` with explicit
         *        timestamps
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        void setTransform(
            const typename ChildT::SE3& SE3,
            osal::MonotonicTimePoint stamp,
            osal::Duration expiration = osal::Duration::max(),
            osal::MonotonicTimePoint write_now = osal::MonotonicTimePoint::now()
        )
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief voluntarily release the per-slot Linux OFD write lock for edge `ParentT -> ChildT`
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        void releaseWrite() noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief synchronize a single edge from shared memory using count-short-circuit caching,
         *        unit-rotation validation on update, and lazy monotonic clock evaluation
         * @return `true` when the local mirror holds a fresh, unit-normalized, unexpired edge;
         *         `false` when expired, non-unit, or unreadable under contention
         * @details skips querying `CLOCK_MONOTONIC` when the edge uses `Duration::max()` or
         *          non-positive expiration
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] bool syncEdge() noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief synchronize a single edge from shared memory evaluated at explicit timestamp `now`
         * @param now monotonic timestamp used for expiration checks
         * @return `true` when the local mirror holds a fresh, unit-normalized, unexpired edge;
         *         `false` when expired, non-unit, or unreadable under contention
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] bool syncEdge(osal::MonotonicTimePoint now) noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief synchronize every managed edge from shared memory with lazy clock evaluation
         * @return `true` when every edge is fresh and unexpired; `false` if any edge failed
         * @details skips querying `CLOCK_MONOTONIC` when all edges use `Duration::max()`, and
         *          caches at most one clock reading across finite-TTL edges
         */
        [[nodiscard]] bool syncAll() noexcept;

        /***
         * @brief synchronize every managed edge from shared memory evaluated at `now`
         * @param now monotonic timestamp used for expiration checks
         * @return `true` when every edge is fresh and unexpired; `false` if any edge failed
         */
        [[nodiscard]] bool syncAll(osal::MonotonicTimePoint now) noexcept;

        /***
         * @brief check whether edge `ParentT -> ChildT` is currently expired in shared memory
         * @details skips querying `CLOCK_MONOTONIC` when the edge uses `Duration::max()` or
         *          non-positive expiration
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] bool isEdgeExpired() const noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief check whether edge `ParentT -> ChildT` is expired in shared memory at `now`
         */
        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] bool isEdgeExpired(osal::MonotonicTimePoint now) const noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        /***
         * @brief lazily synchronize edges along `FromT -> LCA -> ToT` and compose `SE(3)`
         * @return composed `manif::SE3` when all path edges are fresh and valid; `std::nullopt`
         *         otherwise
         */
        template<tf::LinkCpt FromT, tf::LinkCpt ToT>
            requires tf::ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
        tryLookupSE3() noexcept
            requires tf::TreesContainPathCpt<FromT, ToT, Tree>;

        /***
         * @brief lazily synchronize edges along `FromT -> LCA -> ToT` at `now` and compose `SE(3)`
         * @return composed `manif::SE3` when all path edges are fresh and valid; `std::nullopt`
         *         otherwise
         */
        template<tf::LinkCpt FromT, tf::LinkCpt ToT>
            requires tf::ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
        tryLookupSE3(osal::MonotonicTimePoint now) noexcept
            requires tf::TreesContainPathCpt<FromT, ToT, Tree>;

        /***
         * @brief lazily synchronize edges along `FromT -> LCA -> ToT` and compose POD `Transform`
         * @return composed POD `Transform` when all path edges are fresh and valid; `std::nullopt`
         *         otherwise
         */
        template<tf::LinkCpt FromT, tf::LinkCpt ToT>
            requires tf::ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
        tryLookupTransform() noexcept
            requires tf::TreesContainPathCpt<FromT, ToT, Tree>;

        /***
         * @brief lazily synchronize edges along `FromT -> LCA -> ToT` at `now` and compose POD
         *        `Transform`
         * @return composed POD `Transform` when all path edges are fresh and valid; `std::nullopt`
         *         otherwise
         */
        template<tf::LinkCpt FromT, tf::LinkCpt ToT>
            requires tf::ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
        tryLookupTransform(osal::MonotonicTimePoint now) noexcept
            requires tf::TreesContainPathCpt<FromT, ToT, Tree>;

        /***
         * @brief lazily synchronize path edges and transform a strongly-typed 6-DoF `Pose`
         * @return transformed pose in `ToT` when all path edges and `pose` are fresh and valid;
         *         `std::nullopt` otherwise
         */
        template<tf::LinkCpt ToT, tf::PoseCpt PoseT>
        [[nodiscard]] std::optional<typename ToT::Pose> tryCast(const PoseT& pose) noexcept
            requires tf::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>;

        /***
         * @brief lazily synchronize path edges at `now` and transform a strongly-typed 6-DoF `Pose`
         * @return transformed pose in `ToT` when all path edges and `pose` are fresh and valid;
         *         `std::nullopt` otherwise
         */
        template<tf::LinkCpt ToT, tf::PoseCpt PoseT>
        [[nodiscard]] std::optional<typename ToT::Pose>
        tryCast(const PoseT& pose, osal::MonotonicTimePoint now) noexcept
            requires tf::TreesContainPathCpt<ToT, typename PoseT::LinkType, Tree>;

    private:
        friend struct details::transform_access_t;

        struct internal_tag_t {};

        template<tf::LinkCpt ParentT, tf::ChildLinkCpt ChildT>
        [[nodiscard]] bool syncEdgeLazy(
            const osal::MonotonicTimePoint* explicit_now,
            std::optional<osal::MonotonicTimePoint>& cached_now
        ) noexcept
            requires tf::TreeHasEdgeCpt<Tree, ParentT, ChildT>;

        [[nodiscard]] bool syncAllImpl(const osal::MonotonicTimePoint* explicit_now) noexcept;

        DynamicTransform(
            internal_tag_t,
            std::string_view name,
            std::optional<std::string_view> parent_name,
            const Tree& initial_tree,
            osal::Duration default_expiration,
            osal::SHMOpenMode open_mode
        );

        DynamicTransform(
            internal_tag_t,
            std::string_view name,
            std::optional<std::string_view> parent_name,
            osal::SHMOpenMode open_mode
        );
    };

    /* ----------------------------- Concepts: SharedTransform ------------------------------ */

    namespace details {
        template<typename T>
        inline constexpr bool kIsStaticTransform = false;

        template<tf::ChildLinkCpt... ChildTs>
        inline constexpr bool kIsStaticTransform<StaticTransform<ChildTs...>> = true;

        template<typename T>
        inline constexpr bool kIsDynamicTransform = false;

        template<tf::ChildLinkCpt... ChildTs>
        inline constexpr bool kIsDynamicTransform<DynamicTransform<ChildTs...>> = true;

        template<typename T>
        inline constexpr bool kIsAnyTransformSource =
            kIsStaticTransform<T> || kIsDynamicTransform<T> || tf::TransformTreeCpt<T>;

        template<typename SourceT, typename ChildT>
        inline constexpr bool kSourceContainsJoint = false;

        template<typename SourceT, tf::ChildLinkCpt ChildT>
            requires kIsAnyTransformSource<std::remove_cvref_t<SourceT>>
        inline constexpr bool kSourceContainsJoint<SourceT, ChildT> =
            std::remove_cvref_t<SourceT>::template kContainsJoint<ChildT>;

        template<typename ParentT, typename ChildT, typename... SourceTs>
        concept SourcesContainUniqueEdgeCpt = tf::JointEdgeCpt<ParentT, ChildT>
            && (kIsAnyTransformSource<std::remove_cvref_t<SourceTs>> && ...)
            && ((0U + ... + (kSourceContainsJoint<SourceTs, ChildT> ? 1U : 0U)) == 1U);

        template<typename AncestorT, typename TargetT, typename... SourceTs>
        struct sources_contain_chain_t {
            using parent_t = typename tf::Joint<TargetT>::Parent;
            static constexpr bool kValue =
                SourcesContainUniqueEdgeCpt<parent_t, TargetT, SourceTs...>
                && sources_contain_chain_t<AncestorT, parent_t, SourceTs...>::kValue;
        };

        template<typename AncestorT, typename... SourceTs>
        struct sources_contain_chain_t<AncestorT, AncestorT, SourceTs...> {
            static constexpr bool kValue = true;
        };
    } // namespace details

    /***
     * @brief constraint satisfied by `StaticTransform<ChildTs...>` (ignoring cvref)
     */
    template<typename T>
    concept StaticTransformCpt = details::kIsStaticTransform<std::remove_cvref_t<T>>;

    /***
     * @brief constraint satisfied by `DynamicTransform<ChildTs...>` (ignoring cvref)
     */
    template<typename T>
    concept DynamicTransformCpt = details::kIsDynamicTransform<std::remove_cvref_t<T>>;

    /***
     * @brief constraint satisfied by either `StaticTransform` or `DynamicTransform` (ignoring
     *        cvref)
     */
    template<typename T>
    concept SharedTransformCpt = StaticTransformCpt<T> || DynamicTransformCpt<T>;

    /***
     * @brief constraint satisfied by any static, dynamic, or pure local transform tree source
     */
    template<typename T>
    concept TransformSourceCpt = details::kIsAnyTransformSource<std::remove_cvref_t<T>>;

    /***
     * @brief constraint satisfied when `FromT` and `ToT` are connected and every edge along
     *        `FromT -> LCA -> ToT` is owned by exactly one source in `SourceTs...`
     */
    template<typename FromT, typename ToT, typename... SourceTs>
    concept TransformSourcesContainPathCpt =
        tf::ConnectedLinksCpt<FromT, ToT> && (TransformSourceCpt<SourceTs> && ...)
        && details::sources_contain_chain_t<tf::LCAT<FromT, ToT>, FromT, SourceTs...>::kValue
        && details::sources_contain_chain_t<tf::LCAT<FromT, ToT>, ToT, SourceTs...>::kValue;

    /***
     * @brief constraint satisfied when `TransformSourcesContainPathCpt` holds and every
     *        `DynamicTransform` argument is passed by non-const reference for lazy syncing
     */
    template<typename FromT, typename ToT, typename... SourceTs>
    concept SyncableTransformSourcesCpt =
        TransformSourcesContainPathCpt<FromT, ToT, SourceTs...>
        && ((!DynamicTransformCpt<SourceTs>
             || !std::is_const_v<std::remove_reference_t<SourceTs>>)
            && ...);

    /* ---------------------------- Operations: Cross-Tree Query ---------------------------- */

    /***
     * @brief compose `T_{From -> To}` as `manif::SE3` across mixed transform sources with lazy
     *        monotonic clock evaluation
     * @details skips querying `CLOCK_MONOTONIC` when traversed dynamic edges use `Duration::max()`,
     *          and caches at most one clock read across finite-TTL path edges
     */
    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupSE3(SourceTs&&... sources) noexcept;

    /***
     * @brief compose `T_{From -> To}` as `manif::SE3` across any mix of `StaticTransform`,
     *        `DynamicTransform`, and local `tf::TransformTree` sources at explicit timestamp `now`
     * @tparam FromT reference frame (`p_from = T_{from->to} * p_to`)
     * @tparam ToT target frame
     * @tparam SourceTs participating transform sources (`DynamicTransform` passed non-const so
     *                  path edges can sync lazily)
     * @param now monotonic timestamp used for expiration checks on dynamic edges
     * @param sources participating transform trees
     * @return composed `manif::SE3` when every traversed edge is fresh and unit-normalized;
     *         `std::nullopt` otherwise
     */
    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] std::optional<manif::SE3<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupSE3(osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept;

    /***
     * @brief compose `T_{From -> To}` as POD `tf::Transform` across mixed transform sources with
     *        lazy monotonic clock evaluation
     */
    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupTransform(SourceTs&&... sources) noexcept;

    /***
     * @brief compose `T_{From -> To}` as POD `tf::Transform` across mixed transform sources at
     *        explicit timestamp `now`
     */
    template<tf::LinkCpt FromT, tf::LinkCpt ToT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<FromT, ToT, SourceTs...>
    [[nodiscard]] std::optional<tf::Transform<tf::details::lookup_scalar_t<FromT, ToT>>>
    tryLookupTransform(osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept;

    /***
     * @brief transform a strongly-typed 6-DoF `Pose` across mixed transform sources with lazy
     *        monotonic clock evaluation
     * @return transformed pose in `ToT` when every traversed dynamic edge and `pose` are fresh and
     *         valid; `std::nullopt` otherwise
     */
    template<tf::LinkCpt ToT, tf::PoseCpt PoseT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<ToT, typename PoseT::LinkType, SourceTs...>
    [[nodiscard]] std::optional<typename ToT::Pose>
    tryCast(const PoseT& pose, SourceTs&&... sources) noexcept;

    /***
     * @brief transform a strongly-typed 6-DoF `Pose` across mixed transform sources at explicit
     *        timestamp `now`
     * @return transformed pose in `ToT` when every traversed dynamic edge and `pose` are fresh and
     *         valid; `std::nullopt` otherwise
     */
    template<tf::LinkCpt ToT, tf::PoseCpt PoseT, TransformSourceCpt... SourceTs>
        requires SyncableTransformSourcesCpt<ToT, typename PoseT::LinkType, SourceTs...>
    [[nodiscard]] std::optional<typename ToT::Pose>
    tryCast(const PoseT& pose, osal::MonotonicTimePoint now, SourceTs&&... sources) noexcept;

    /* --------------------------- Operations: Wire Batch Packing --------------------------- */

    /***
     * @brief append all valid edges from one or more shared transform trees' local mirrors into a
     *        FlatBuffers Object-API wire batch such as `mar::msg::TransformBatchT`
     * @details allocates `TransformEdgeT` nodes and frame strings on the heap; invoke outside hard
     *          real-time loops and call `DynamicTransform::syncAll()` beforehand to refresh dynamic
     *          mirrors from shared memory
     */
    template<typename BatchT, SharedTransformCpt... SourceTs>
    void appendTransformEdges(BatchT& batch, const SourceTs&... sources);

    /***
     * @brief construct and populate a FlatBuffers Object-API wire transform batch (such as
     *        `mar::msg::TransformBatchT`) from one or more shared transform trees' local mirrors
     * @details allocates header and edge objects on the heap; invoke outside hard real-time loops
     *          and call `DynamicTransform::syncAll()` beforehand to refresh dynamic mirrors from
     *          shared memory
     */
    template<typename BatchT, SharedTransformCpt... SourceTs>
    [[nodiscard]] BatchT packTransformBatch(
        std::uint64_t timestamp_ns,
        std::uint32_t seq,
        const SourceTs&... sources
    );
} // namespace comm

namespace tf {
    using comm::appendTransformEdges;
    using comm::BaseTransform;
    using comm::DynamicTransform;
    using comm::DynamicTransformCpt;
    using comm::packTransformBatch;
    using comm::SharedTransformCpt;
    using comm::StaticTransform;
    using comm::StaticTransformCpt;
    using comm::SyncableTransformSourcesCpt;
    using comm::TransformEdgeSnapshot;
    using comm::TransformSourceCpt;
    using comm::TransformSourcesContainPathCpt;
    using comm::tryCast;
    using comm::tryLookupSE3;
    using comm::tryLookupTransform;
} // namespace tf
} // namespace mar

#include "miniawarch/impl/comm/tf_impl.hpp"

#endif //! COMM__TF_HPP
