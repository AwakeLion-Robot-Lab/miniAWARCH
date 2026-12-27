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

#ifndef UTILS__TF_TRAITS_HPP
#define UTILS__TF_TRAITS_HPP

// C++ standard library
/* required before <manif/SE3.h> (manif 0.0.5 omits <cassert>) */
#include <cassert>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <utility>

// Eigen library
#include <Eigen/Geometry>

// manif library
#include <manif/SE3.h>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief common utilities and building blocks
 */
namespace utils {
    /* ---------------------------------- Types: Primitives --------------------------------- */

    /***
     * @brief constraint satisfied by unqualified IEEE-754 floating-point scalar types (`float` and `double`)
     * @tparam T candidate scalar type
     */
    template<typename T>
    concept ScalarCpt = std::same_as<T, float> || std::same_as<T, double>;

    /***
     * @brief 3D Cartesian translation vector in right-handed SI coordinates (meters)
     * @tparam ScalarT unqualified floating-point scalar type
     * @details compliant with ROS REP-0103; trivially copyable standard-layout POD suitable for
     *          contiguous shared-memory transfer
     */
    template<ScalarCpt ScalarT = double>
    struct Translation {
        /***
         * @brief floating-point scalar type
         */
        using Scalar = ScalarT;

        /***
         * @brief x-axis displacement in meters
         */
        Scalar x { Scalar(0) };

        /***
         * @brief y-axis displacement in meters
         */
        Scalar y { Scalar(0) };

        /***
         * @brief z-axis displacement in meters
         */
        Scalar z { Scalar(0) };

        /***
         * @brief construct the zero translation `(0, 0, 0)`
         */
        [[nodiscard]] static constexpr Translation zero() noexcept
        {
            return Translation {};
        }

        /***
         * @brief construct from an `Eigen::Matrix<Scalar, 3, 1>` vector
         * @param vec 3D Eigen column vector
         */
        [[nodiscard]] static Translation fromEigen(const Eigen::Matrix<Scalar, 3, 1>& vec) noexcept;

        /***
         * @brief convert to an `Eigen::Matrix<Scalar, 3, 1>` column vector
         */
        [[nodiscard]] Eigen::Matrix<Scalar, 3, 1> toEigen() const noexcept;

        /***
         * @brief cast components to another floating-point scalar type
         * @tparam TargetScalarT destination scalar type
         */
        template<ScalarCpt TargetScalarT>
        [[nodiscard]] constexpr Translation<TargetScalarT> cast() const noexcept;

        /***
         * @brief exact component-wise equality comparison
         */
        [[nodiscard]] constexpr bool operator==(const Translation&) const noexcept = default;
    };

    /***
     * @brief 3D unit-quaternion orientation following the Hamilton convention `(w, x, y, z)`
     * @tparam ScalarT unqualified floating-point scalar type
     * @details satisfies `i^2 = j^2 = k^2 = ijk = -1` and ROS REP-0103 right-handed rotation
     *          semantics; trivially copyable standard-layout POD suitable for shared-memory
     *          transfer
     */
    template<ScalarCpt ScalarT = double>
    struct Rotation {
        /***
         * @brief floating-point scalar type
         */
        using Scalar = ScalarT;

        /***
         * @brief scalar part `w` (identity is `1`)
         */
        Scalar w { Scalar(1) };

        /***
         * @brief vector `i` component `x`
         */
        Scalar x { Scalar(0) };

        /***
         * @brief vector `j` component `y`
         */
        Scalar y { Scalar(0) };

        /***
         * @brief vector `k` component `z`
         */
        Scalar z { Scalar(0) };

        /***
         * @brief construct the identity unit quaternion `(1, 0, 0, 0)`
         */
        [[nodiscard]] static constexpr Rotation identity() noexcept
        {
            return Rotation {};
        }

        /***
         * @brief construct from an `Eigen::Quaternion<Scalar>` (Hamilton convention)
         * @param q unit quaternion
         */
        [[nodiscard]] static Rotation fromEigen(const Eigen::Quaternion<Scalar>& q) noexcept;

        /***
         * @brief construct from a `manif::SO3<Scalar>` Lie-group rotation
         * @param SO3 `SO(3)` element
         */
        [[nodiscard]] static Rotation fromSO3(const manif::SO3<Scalar>& SO3) noexcept;

        /***
         * @brief compute Euclidean norm `sqrt(w^2 + x^2 + y^2 + z^2)`
         */
        [[nodiscard]] Scalar norm() const noexcept;

        /***
         * @brief return a unit-length copy of this quaternion
         */
        [[nodiscard]] Rotation normalized() const noexcept;

        /***
         * @brief return the unit-quaternion inverse (conjugate `(w, -x, -y, -z)`)
         */
        [[nodiscard]] constexpr Rotation inverse() const noexcept;

        /***
         * @brief rotate a 3D translation vector by this unit quaternion (`q * v * q^-1`)
         * @param vec 3D vector to rotate
         */
        [[nodiscard]] constexpr Translation<Scalar> rotate(
            const Translation<Scalar>& vec
        ) const noexcept;

        /***
         * @brief compose two Hamilton unit quaternions (`this * rhs`)
         * @param rhs right-hand quaternion operand
         */
        [[nodiscard]] constexpr Rotation operator*(const Rotation& rhs) const noexcept;

        /***
         * @brief convert to an `Eigen::Quaternion<Scalar>` (Hamilton convention)
         */
        [[nodiscard]] Eigen::Quaternion<Scalar> toEigen() const noexcept;

        /***
         * @brief convert to a `manif::SO3<Scalar>` Lie-group rotation
         * @details in debug builds (`!NDEBUG` and `!MANIF_NO_DEBUG`), `manif::SO3` asserts unit
         *          norm and throws `manif::invalid_argument` if not normalized
         */
        [[nodiscard]] manif::SO3<Scalar> toSO3() const;

        /***
         * @brief cast components to another floating-point scalar type
         * @tparam TargetScalarT destination scalar type
         */
        template<ScalarCpt TargetScalarT>
        [[nodiscard]] constexpr Rotation<TargetScalarT> cast() const noexcept;

        /***
         * @brief exact component-wise equality comparison
         */
        [[nodiscard]] constexpr bool operator==(const Rotation&) const noexcept = default;
    };

    /***
     * @brief trivially copyable 3D rigid-body transform (`Translation` + Hamilton `Rotation`)
     * @tparam ScalarT unqualified floating-point scalar type
     * @details compliant with ROS REP-0103 and ROS REP-0105 (canonical `Parent -> Child` transform
     *          mapping points as `p_parent = R * p_child + t`). Occupies `56 B` for `double` and
     *          `28 B` for `float` with zero internal padding; supports direct POD group
     *          composition and inversion (`operator*`, `inverse()`, `normalized()`) and converts
     *          to `manif::SE3<Scalar>` on demand when `toSE3()`, `getSE3()`, or `lookupSE3()` is
     *          requested.
     */
    template<ScalarCpt ScalarT = double>
    struct Transform {
        /***
         * @brief floating-point scalar type
         */
        using Scalar = ScalarT;

        /***
         * @brief 3D translation component type
         */
        using Translation = utils::Translation<Scalar>;

        /***
         * @brief Hamilton unit-quaternion rotation component type
         */
        using Rotation = utils::Rotation<Scalar>;

        /***
         * @brief paired `manif::SE3` Lie-group type
         */
        using SE3 = manif::SE3<Scalar>;

        /***
         * @brief paired `manif::SO3` Lie-group type
         */
        using SO3 = manif::SO3<Scalar>;

        /***
         * @brief translational displacement (`x, y, z`) in meters
         */
        Translation translation {};

        /***
         * @brief Hamilton unit quaternion (`w, x, y, z`)
         */
        Rotation rotation {};

        /***
         * @brief construct the identity rigid-body transform
         */
        [[nodiscard]] static constexpr Transform identity() noexcept
        {
            return Transform {};
        }

        /***
         * @brief construct from a `manif::SE3<Scalar>` Lie-group element
         * @param SE3 `SE(3)` transform
         */
        [[nodiscard]] static Transform fromSE3(const SE3& SE3) noexcept;

        /***
         * @brief construct from an `Eigen::Transform<Scalar, 3, Eigen::Isometry>`
         * @param iso 3D rigid isometry
         */
        [[nodiscard]] static Transform fromIsometry(
            const Eigen::Transform<Scalar, 3, Eigen::Isometry>& iso
        ) noexcept;

        /***
         * @brief convert to a `manif::SE3<Scalar>` Lie-group element
         * @details in debug builds (`!NDEBUG` and `!MANIF_NO_DEBUG`), `manif::SE3` asserts unit
         *          quaternion norm and throws `manif::invalid_argument` if not normalized
         */
        [[nodiscard]] SE3 toSE3() const;

        /***
         * @brief convert the rotational part to `manif::SO3<Scalar>`
         */
        [[nodiscard]] SO3 toSO3() const;

        /***
         * @brief convert to `Eigen::Transform<Scalar, 3, Eigen::Isometry>`
         */
        [[nodiscard]] Eigen::Transform<Scalar, 3, Eigen::Isometry> toIsometry() const noexcept;

        /***
         * @brief cast components to another floating-point scalar type
         * @tparam TargetScalarT destination scalar type
         */
        template<ScalarCpt TargetScalarT>
        [[nodiscard]] constexpr Transform<TargetScalarT> cast() const noexcept;

        /***
         * @brief return a copy whose rotational quaternion is unit-normalized
         */
        [[nodiscard]] Transform normalized() const noexcept;

        /***
         * @brief return the rigid-body inverse `(-R^-1 * t, R^-1)`
         */
        [[nodiscard]] constexpr Transform inverse() const noexcept;

        /***
         * @brief compose two rigid-body transforms (`this * rhs`) directly in POD arithmetic
         * @param rhs right-hand transform operand
         */
        [[nodiscard]] constexpr Transform operator*(const Transform& rhs) const noexcept;

        /***
         * @brief exact component-wise equality comparison
         */
        [[nodiscard]] constexpr bool operator==(const Transform&) const noexcept = default;
    };

    /***
     * @brief padding-free stamped rigid-body transform POD for lock-free IPC transport
     * @tparam ScalarT unqualified floating-point scalar type
     * @details `StampedTransform<double>` is exactly 64 bytes (one cache line);
     *          `StampedTransform<float>` explicitly initializes a 4-byte reserved field (`40 B`)
     *          so no indeterminate padding bytes enter shared-memory atomic byte copies
     */
    template<ScalarCpt ScalarT = double>
    struct StampedTransform {
        /***
         * @brief floating-point scalar type
         */
        using Scalar = ScalarT;

        /***
         * @brief rigid-body transform payload
         */
        Transform<Scalar> transform {};

        /***
         * @brief monotonic sample acquisition timestamp in nanoseconds
         */
        std::int64_t stamp_ns { 0LL };

        /***
         * @brief exact component-wise equality comparison
         */
        [[nodiscard]] constexpr bool operator==(const StampedTransform&) const noexcept = default;
    };

    /***
     * @brief `float` specialization with explicit 4-byte zero-initialized alignment padding
     */
    template<>
    struct StampedTransform<float> {
        /***
         * @brief floating-point scalar type
         */
        using Scalar = float;

        /***
         * @brief rigid-body transform payload (`28 B`)
         */
        Transform<float> transform {};

        /***
         * @brief zero-initialized 4-byte alignment field
         */
        std::uint32_t reserved { 0U };

        /***
         * @brief monotonic sample acquisition timestamp in nanoseconds (`8 B`)
         */
        std::int64_t stamp_ns { 0LL };

        /***
         * @brief exact component-wise equality comparison
         */
        [[nodiscard]] constexpr bool operator==(const StampedTransform&) const noexcept = default;
    };

    static_assert(std::is_trivially_copyable_v<Translation<double>>);
    static_assert(std::is_standard_layout_v<Translation<double>>);
    static_assert(sizeof(Translation<double>) == 24U && sizeof(Translation<float>) == 12U);
    static_assert(std::is_trivially_copyable_v<Rotation<double>>);
    static_assert(std::is_standard_layout_v<Rotation<double>>);
    static_assert(sizeof(Rotation<double>) == 32U && sizeof(Rotation<float>) == 16U);
    static_assert(std::is_trivially_copyable_v<Transform<double>>);
    static_assert(std::is_standard_layout_v<Transform<double>>);
    static_assert(sizeof(Transform<double>) == 56U && sizeof(Transform<float>) == 28U);
    static_assert(std::is_trivially_copyable_v<StampedTransform<double>>);
    static_assert(std::is_standard_layout_v<StampedTransform<double>>);
    static_assert(sizeof(StampedTransform<double>) == 64U);
    static_assert(std::is_trivially_copyable_v<StampedTransform<float>>);
    static_assert(std::is_standard_layout_v<StampedTransform<float>>);
    static_assert(sizeof(StampedTransform<float>) == 40U);

    /* ------------------------------------ Types: Link ------------------------------------- */

    /***
     * @brief sentinel parent tag identifying root coordinate frames (`Joint<Root>::Parent`)
     */
    struct NullLink {};

    /***
     * @brief CRTP base tag representing a stateless coordinate frame (link)
     * @tparam LinkT derived link tag type
     * @tparam ScalarT unqualified floating-point scalar type used by this link's geometry
     * @details compile-time frame-tag and typed geometry design inspired by
     *          [FastTF](https://github.com/qzhhhi/FastTF), backed by
     *          [manif](https://github.com/artivis/manif) and
     *          [Eigen](https://eigen.tuxfamily.org/).
     */
    template<typename LinkT, ScalarCpt ScalarT = double>
    struct Link {
        /***
         * @brief derived coordinate frame tag type
         */
        using LinkType = LinkT;

        /***
         * @brief floating-point scalar type for rigid-body transforms
         */
        using Scalar = ScalarT;

        /***
         * @brief 3D Cartesian translation vector POD (`x, y, z`)
         */
        using Translation = utils::Translation<Scalar>;

        /***
         * @brief Hamilton unit-quaternion orientation POD (`w, x, y, z`)
         */
        using Rotation = utils::Rotation<Scalar>;

        /***
         * @brief rigid-body transform POD (`Translation` + Hamilton `Rotation`)
         */
        using Transform = utils::Transform<Scalar>;

        /***
         * @brief `manif::SE3` Lie-group transform type
         */
        using SE3 = manif::SE3<Scalar>;

        /***
         * @brief `manif::SO3` Lie-group rotation type
         */
        using SO3 = manif::SO3<Scalar>;

        /***
         * @brief strongly-typed 6-DoF pose expressed in frame `LinkT` (left-multiplied by `SE(3)`
         *        in `cast`)
         */
        struct Pose {
            using LinkType = LinkT;
            using Scalar = ScalarT;

            Transform value {};

            constexpr Pose() noexcept = default;
            constexpr explicit Pose(const Transform& transform) noexcept: value(transform) {}
            constexpr Pose(const Translation& translation, const Rotation& rotation) noexcept:
                value { translation, rotation }
            {}
            explicit Pose(const SE3& SE3) noexcept: value(Transform::fromSE3(SE3)) {}

            [[nodiscard]] SE3 toSE3() const
            {
                return value.toSE3();
            }

            [[nodiscard]] constexpr bool operator==(const Pose&) const noexcept = default;
        };
    };

    /* ----------------------------------- Concepts: Link ----------------------------------- */

    /***
     * @brief constraint satisfied by valid CRTP coordinate frame tag types derived from `Link`
     * @tparam Derived candidate link type
     */
    template<typename Derived>
    concept LinkCpt =
        requires {
            typename Derived::LinkType;
            typename Derived::Scalar;
            typename Derived::Translation;
            typename Derived::Rotation;
            typename Derived::Transform;
        }
        && std::same_as<Derived, typename Derived::LinkType> && ScalarCpt<typename Derived::Scalar>
        && std::derived_from<Derived, Link<Derived, typename Derived::Scalar>>;

    /***
     * @brief constraint satisfied by strongly-typed `Link::Pose` values
     * @tparam T candidate pose type
     */
    template<typename T>
    concept PoseCpt = requires { typename std::remove_cvref_t<T>::LinkType; }
        && LinkCpt<typename std::remove_cvref_t<T>::LinkType>
        && std::same_as<std::remove_cvref_t<T>, typename std::remove_cvref_t<T>::LinkType::Pose>;

    /* ------------------------------------ Types: Joint ------------------------------------ */

    /***
     * @brief compile-time mutability classification of a directed joint edge
     */
    enum class JointType : std::uint8_t {
        /***
         * @brief fixed extrinsic transform initialized at construction and immutable at runtime
         */
        Fixed = 0,

        /***
         * @brief 6-DoF transform updated dynamically at runtime
         */
        Dynamic = 1
    };

    /***
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief maximum supported ancestor depth preventing accidental cyclic template recursion
         */
        inline constexpr std::size_t kMaxTreeDepth = 64U;

        /***
         * @brief compile-time uniqueness trait evaluating to `true` when all types are distinct
         * @tparam Ts candidate type pack
         */
        template<typename... Ts>
        inline constexpr bool kAreTypesUnique = true;

        template<typename HeadT, typename... TailTs>
        inline constexpr bool kAreTypesUnique<HeadT, TailTs...> =
            (!std::same_as<HeadT, TailTs> && ...) && kAreTypesUnique<TailTs...>;

        /***
         * @brief compile-time index lookup for `TargetT` within a unique pack `Ts...`
         * @tparam TargetT type to locate
         * @tparam Ts unique type pack containing `TargetT`
         */
        template<typename TargetT, typename... Ts>
        struct type_index_t;

        template<typename TargetT, typename... TailTs>
        struct type_index_t<TargetT, TargetT, TailTs...> {
            static constexpr std::size_t kValue = 0U;
        };

        template<typename TargetT, typename HeadT, typename... TailTs>
        struct type_index_t<TargetT, HeadT, TailTs...> {
            static constexpr std::size_t kValue = 1U + type_index_t<TargetT, TailTs...>::kValue;
        };

        template<typename TargetT, typename... Ts>
        inline constexpr std::size_t kTypeIndex = type_index_t<TargetT, Ts...>::kValue;

        /***
         * @brief composition-based contiguous pack preserving standard layout and trivial
         *        copyability
         * @tparam Ts element types stored in declaration order
         */
        template<typename... Ts>
        struct contiguous_pack_t {};

        template<typename HeadT>
        struct contiguous_pack_t<HeadT> {
            HeadT head {};

            constexpr contiguous_pack_t() noexcept(std::is_nothrow_default_constructible_v<HeadT>) =
                default;

            template<typename HeadArgT>
                requires(
                    !std::same_as<std::remove_cvref_t<HeadArgT>, contiguous_pack_t>
                    && std::constructible_from<HeadT, HeadArgT&&>
                )
            constexpr explicit contiguous_pack_t(
                HeadArgT&& head_arg
            ) noexcept(std::is_nothrow_constructible_v<HeadT, HeadArgT&&>):
                head(std::forward<HeadArgT>(head_arg))
            {}
        };

        template<typename HeadT, typename... TailTs>
        struct contiguous_pack_t<HeadT, TailTs...> {
            HeadT head {};
            contiguous_pack_t<TailTs...> tail {};

            constexpr contiguous_pack_t() noexcept(
                std::is_nothrow_default_constructible_v<HeadT>
                && std::is_nothrow_default_constructible_v<contiguous_pack_t<TailTs...>>
            ) = default;

            template<typename HeadArgT, typename... TailArgTs>
                requires(sizeof...(TailArgTs) == sizeof...(TailTs)
                         && std::constructible_from<HeadT, HeadArgT&&>
                         && std::constructible_from<contiguous_pack_t<TailTs...>, TailArgTs&&...>)
            constexpr explicit contiguous_pack_t(HeadArgT&& head_arg, TailArgTs&&... tail_args) noexcept(
                std::is_nothrow_constructible_v<HeadT, HeadArgT&&>
                && std::is_nothrow_constructible_v<contiguous_pack_t<TailTs...>, TailArgTs&&...>
            ):
                head(std::forward<HeadArgT>(head_arg)),
                tail(std::forward<TailArgTs>(tail_args)...)
            {}
        };

        /***
         * @brief compile-time indexed element access into `contiguous_pack_t`
         * @tparam Index zero-based element index
         * @tparam PackT `contiguous_pack_t` specialization (mutable or `const`)
         */
        template<std::size_t Index, typename PackT>
        [[nodiscard]] constexpr auto& getPackElement(PackT& pack) noexcept
        {
            if constexpr (Index == 0U)
            {
                return pack.head;
            }
            else
            {
                return getPackElement<Index - 1U>(pack.tail);
            }
        }
    } // namespace details

    /***
     * @brief reusable directed base joint storing canonical `Parent -> Child` POD `Translation`
     *        and Hamilton `Rotation`
     * @tparam ParentT parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     * @tparam Type compile-time joint mutability (`JointType::Fixed` prunes mutators)
     * @details trivially copyable and standard-layout (`56 B` for `double`, `28 B` for `float`);
     *          constructs `manif::SE3` on demand through `getSE3()` and `setTransform(const SE3&)`.
     * @note DO NOT use directly; specialize `Joint<ChildT>` to enforce REP-0105 single-parent
     *       topology
     */
    template<LinkCpt ParentT, LinkCpt ChildT, JointType Type = JointType::Dynamic>
    struct BaseJoint {
        /***
         * @brief parent coordinate frame type
         */
        using Parent = ParentT;

        /***
         * @brief child coordinate frame type
         */
        using Child = ChildT;

        /***
         * @brief floating-point scalar type
         */
        using Scalar = typename Child::Scalar;

        /***
         * @brief 3D translation vector POD type
         */
        using Translation = typename Child::Translation;

        /***
         * @brief Hamilton unit-quaternion rotation POD type
         */
        using Rotation = typename Child::Rotation;

        /***
         * @brief rigid-body transform POD type (`Parent -> Child`)
         */
        using Transform = typename Child::Transform;

        /***
         * @brief paired `manif::SE3` Lie-group type
         */
        using SE3 = typename Child::SE3;

        /***
         * @brief paired `manif::SO3` Lie-group type
         */
        using SO3 = typename Child::SO3;

        /***
         * @brief compile-time joint classification
         */
        static constexpr JointType kType = Type;

        /***
         * @brief `true` when the joint transform is fixed at runtime
         */
        static constexpr bool kIsFixed = (Type == JointType::Fixed);

        /***
         * @brief `true` when the joint transform can be updated at runtime
         */
        static constexpr bool kIsDynamic = (Type == JointType::Dynamic);

        /***
         * @brief construct an identity `Parent -> Child` transform
         */
        constexpr BaseJoint() noexcept = default;

        /***
         * @brief construct from a rigid-body POD `Transform`
         * @param transform initial `Parent -> Child` transform
         */
        constexpr explicit BaseJoint(const Transform& transform) noexcept:
            translation_(transform.translation),
            rotation_(transform.rotation)
        {}

        /***
         * @brief construct from separate translation and Hamilton rotation POD values
         * @param translation initial translation vector
         * @param rotation initial Hamilton unit quaternion
         */
        constexpr BaseJoint(const Translation& translation, const Rotation& rotation) noexcept:
            translation_(translation),
            rotation_(rotation)
        {}

        /***
         * @brief construct from a `manif::SE3` Lie-group transform
         * @param SE3 initial `Parent -> Child` `SE(3)` transform
         */
        explicit BaseJoint(const SE3& SE3) noexcept: BaseJoint(Transform::fromSE3(SE3)) {}

        /***
         * @brief update the `Parent -> Child` transform from a POD `Transform`
         * @param transform new `Parent -> Child` transform
         */
        constexpr void setTransform(const Transform& transform) noexcept
            requires(kIsDynamic)
        {
            translation_ = transform.translation;
            rotation_ = transform.rotation;
        }

        /***
         * @brief update the `Parent -> Child` transform from separate translation and rotation
         * @param translation new translation vector
         * @param rotation new Hamilton unit quaternion
         */
        constexpr void
        setTransform(const Translation& translation, const Rotation& rotation) noexcept
            requires(kIsDynamic)
        {
            translation_ = translation;
            rotation_ = rotation;
        }

        /***
         * @brief update the `Parent -> Child` transform from a `manif::SE3` transform
         * @param SE3 new `Parent -> Child` `SE(3)` transform
         */
        void setTransform(const SE3& SE3) noexcept
            requires(kIsDynamic)
        {
            setTransform(Transform::fromSE3(SE3));
        }

        /***
         * @brief update only the translational component
         * @param translation new 3D translation vector
         */
        constexpr void setTranslation(const Translation& translation) noexcept
            requires(kIsDynamic)
        {
            translation_ = translation;
        }

        /***
         * @brief update only the rotational component
         * @param rotation new Hamilton unit quaternion
         */
        constexpr void setRotation(const Rotation& rotation) noexcept
            requires(kIsDynamic)
        {
            rotation_ = rotation;
        }

        /***
         * @brief read the `Parent -> Child` rigid-body POD transform
         */
        [[nodiscard]] constexpr Transform getTransform() const noexcept
        {
            return Transform { translation_, rotation_ };
        }

        /***
         * @brief materialize a `manif::SE3` view of `Parent -> Child` on demand
         */
        [[nodiscard]] SE3 getSE3() const
        {
            return getTransform().toSE3();
        }

        /***
         * @brief materialize a `manif::SO3` view of the rotational component on demand
         */
        [[nodiscard]] SO3 getSO3() const
        {
            return rotation_.toSO3();
        }

        /***
         * @brief read a const reference to the stored 3D translation POD
         */
        [[nodiscard]] constexpr const Translation& getTranslation() const noexcept
        {
            return translation_;
        }

        /***
         * @brief read a const reference to the stored Hamilton quaternion POD
         */
        [[nodiscard]] constexpr const Rotation& getRotation() const noexcept
        {
            return rotation_;
        }

    private:
        /***
         * @brief stored canonical `Parent -> Child` translation (`x, y, z`)
         */
        Translation translation_ {};

        /***
         * @brief stored canonical `Parent -> Child` Hamilton unit quaternion (`w, x, y, z`)
         */
        Rotation rotation_ {};
    };

    /***
     * @brief fixed extrinsic base for `Joint<ChildT>` specializations
     * @tparam ParentT parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     */
    template<LinkCpt ParentT, LinkCpt ChildT>
    struct FixedJoint: BaseJoint<ParentT, ChildT, JointType::Fixed> {
        using BaseJoint<ParentT, ChildT, JointType::Fixed>::BaseJoint;
    };

    /***
     * @brief 6-DoF dynamic base for `Joint<ChildT>` specializations
     * @tparam ParentT parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     */
    template<LinkCpt ParentT, LinkCpt ChildT>
    struct DynamicJoint: BaseJoint<ParentT, ChildT, JointType::Dynamic> {
        using BaseJoint<ParentT, ChildT, JointType::Dynamic>::BaseJoint;
    };

    /***
     * @brief primary joint traits template binding each child link to at most one parent link
     * @tparam ChildT child coordinate frame type
     * @details unspecialized links default `Parent` to `NullLink` and act as tree roots;
     *          specialize `Joint<ChildT>` (for example by inheriting `FixedJoint<ParentT, ChildT>`
     *          or `DynamicJoint<ParentT, ChildT>`) to attach `ChildT` under a single parent per
     *          ROS REP-0105
     */
    template<LinkCpt ChildT>
    struct Joint {
        /***
         * @brief parent coordinate frame type (`NullLink` for root links)
         */
        using Parent = NullLink;

        /***
         * @brief child coordinate frame type
         */
        using Child = ChildT;
    };

    /* ---------------------------------- Concepts: Joint ----------------------------------- */

    /***
     * @brief constraint satisfied by root coordinate frame tags (`Joint<Derived>::Parent` is
     *        `NullLink`)
     * @tparam Derived candidate link type
     */
    template<typename Derived>
    concept RootLinkCpt =
        LinkCpt<Derived> && std::same_as<typename Joint<Derived>::Parent, NullLink>;

    /***
     * @brief constraint satisfied by non-root coordinate frame tags attached to a valid parent link
     * @tparam Derived candidate link type
     */
    template<typename Derived>
    concept ChildLinkCpt = LinkCpt<Derived> && LinkCpt<typename Joint<Derived>::Parent>;

    /***
     * @brief constraint satisfied when `Joint<ChildT>` connects `ParentT -> ChildT` and exposes
     *        a readable rigid-body `Transform`
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     */
    template<typename ParentT, typename ChildT>
    concept JointEdgeCpt = LinkCpt<ParentT> && ChildLinkCpt<ChildT>
        && std::same_as<ParentT, typename Joint<ChildT>::Parent>
        && requires(const Joint<ChildT>& joint) {
               { joint.getTransform() } -> std::convertible_to<typename ChildT::Transform>;
           };

    /***
     * @brief constraint satisfied by fixed extrinsic joint edges (`kType == JointType::Fixed`)
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     */
    template<typename ParentT, typename ChildT>
    concept FixedJointCpt = JointEdgeCpt<ParentT, ChildT> && requires {
        { Joint<ChildT>::kType } -> std::convertible_to<JointType>;
    } && (Joint<ChildT>::kType == JointType::Fixed);

    /***
     * @brief constraint satisfied by dynamic joint edges (`kType == JointType::Dynamic`)
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     */
    template<typename ParentT, typename ChildT>
    concept DynamicJointCpt = JointEdgeCpt<ParentT, ChildT> && requires {
        { Joint<ChildT>::kType } -> std::convertible_to<JointType>;
    } && (Joint<ChildT>::kType == JointType::Dynamic);

    /***
     * @brief constraint satisfied when `Joint<ChildT>` supports `setTransform(args...)`
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     * @tparam ArgTs argument types forwarded to `setTransform`
     */
    template<typename ParentT, typename ChildT, typename... ArgTs>
    concept WritableJointCpt =
        JointEdgeCpt<ParentT, ChildT> && requires(Joint<ChildT>& joint, ArgTs&&... args) {
            joint.setTransform(std::forward<ArgTs>(args)...);
        };

    /***
     * @brief constraint satisfied when `Joint<ChildT>` supports state updates via `setState(...)`
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     * @tparam ArgTs state argument types forwarded to `setState`
     */
    template<typename ParentT, typename ChildT, typename... ArgTs>
    concept StatefulJointCpt =
        JointEdgeCpt<ParentT, ChildT> && requires(Joint<ChildT>& joint, ArgTs&&... args) {
            joint.setState(std::forward<ArgTs>(args)...);
        };

    /***
     * @brief constraint satisfied when `Joint<ChildT>` exposes dirty-state tracking
     * @tparam ChildT child coordinate frame type
     */
    template<typename ChildT>
    concept TrackableJointCpt = ChildLinkCpt<ChildT>
        && requires(Joint<ChildT>& joint, const Joint<ChildT>& cjoint, bool flag) {
               { cjoint.isModified() } -> std::convertible_to<bool>;
               joint.setModified(flag);
           };

    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    class TransformTree;

    template<typename SourceTreeT, typename SubTreeT>
    class TransformTreeView;

    /* ------------------------------ Concepts: TransformTree ------------------------------- */

    namespace details {
        /***
         * @brief trait identifying `TransformTree<ChildTs...>` and `TransformTreeView<...>`
         * @tparam T decayed candidate type
         */
        template<typename T>
        inline constexpr bool kIsTransformTree = false;

        template<ChildLinkCpt... ChildTs>
        inline constexpr bool kIsTransformTree<TransformTree<ChildTs...>> = true;

        template<typename SourceTreeT, typename SubTreeT>
        inline constexpr bool kIsTransformTree<TransformTreeView<SourceTreeT, SubTreeT>> = true;

        /***
         * @brief trait checking whether every joint in `SubTreeT` is contained in `SourceTreeT`
         * @tparam SourceTreeT candidate superset tree type
         * @tparam SubTreeT candidate subset tree type
         */
        template<typename SourceTreeT, typename SubTreeT>
        inline constexpr bool kIsTreeSubset = false;

        template<typename SourceTreeT, ChildLinkCpt... SubChildTs>
            requires kIsTransformTree<SourceTreeT>
        inline constexpr bool kIsTreeSubset<SourceTreeT, TransformTree<SubChildTs...>> =
            (SourceTreeT::template kContainsJoint<SubChildTs> && ...);

        /***
         * @brief compile-time depth of `LinkT` relative to `NullLink` (`NullLink` has depth 0)
         */
        template<typename LinkT, std::size_t GuardDepth = 0U>
        struct link_depth_t {
            static_assert(
                GuardDepth < kMaxTreeDepth,
                "TransformTree: cyclic or overly deep coordinate frame chain"
            );
            static constexpr std::size_t kValue =
                link_depth_t<typename Joint<LinkT>::Parent, GuardDepth + 1U>::kValue + 1U;
        };

        template<std::size_t GuardDepth>
        struct link_depth_t<NullLink, GuardDepth> {
            static constexpr std::size_t kValue = 0U;
        };

        template<typename LinkT>
        inline constexpr std::size_t kLinkDepth = link_depth_t<LinkT>::kValue;

        /***
         * @brief compile-time lowest common ancestor (`NullLink` if disconnected)
         */
        template<std::size_t DepthA, std::size_t DepthB, typename LinkA, typename LinkB>
        struct lca_impl_t {
            using next_a_t =
                std::conditional_t<(DepthA >= DepthB), typename Joint<LinkA>::Parent, LinkA>;
            using next_b_t =
                std::conditional_t<(DepthB >= DepthA), typename Joint<LinkB>::Parent, LinkB>;
            static constexpr std::size_t kNextDepthA = (DepthA >= DepthB) ? (DepthA - 1U) : DepthA;
            static constexpr std::size_t kNextDepthB = (DepthB >= DepthA) ? (DepthB - 1U) : DepthB;
            using type = typename lca_impl_t<kNextDepthA, kNextDepthB, next_a_t, next_b_t>::type;
        };

        template<std::size_t DepthA, std::size_t DepthB, typename LinkA>
        struct lca_impl_t<DepthA, DepthB, LinkA, LinkA> {
            using type = LinkA;
        };

        template<LinkCpt FromT, LinkCpt ToT>
        using lca_t = typename lca_impl_t<kLinkDepth<FromT>, kLinkDepth<ToT>, FromT, ToT>::type;

#if defined(NDEBUG) || defined(MANIF_NO_DEBUG)
        inline constexpr bool kNoDebugUnitCheck = true;
#else
        inline constexpr bool kNoDebugUnitCheck = false;
#endif

        template<typename ChildT>
        inline constexpr bool kNothrowSetModified = []() {
            if constexpr (TrackableJointCpt<ChildT>)
            {
                return noexcept(std::declval<Joint<ChildT>&>().setModified(true));
            }
            else
            {
                return true;
            }
        }();

        /***
         * @brief common floating-point scalar type along ancestor chain `AncestorT -> TargetT`
         */
        template<typename AncestorT, typename TargetT>
        struct path_scalar_t {
            using type = std::common_type_t<
                typename TargetT::Scalar,
                typename path_scalar_t<AncestorT, typename Joint<TargetT>::Parent>::type>;
        };

        template<typename AncestorT>
        struct path_scalar_t<AncestorT, AncestorT> {
            using type = typename AncestorT::Scalar;
        };

        template<LinkCpt FromT, LinkCpt ToT, typename LcaType = lca_t<FromT, ToT>>
        struct lookup_scalar_impl_t {
            using type = std::common_type_t<
                typename path_scalar_t<LcaType, FromT>::type,
                typename path_scalar_t<LcaType, ToT>::type>;
        };

        template<LinkCpt FromT, LinkCpt ToT>
        struct lookup_scalar_impl_t<FromT, ToT, NullLink> {
            using type = std::common_type_t<typename FromT::Scalar, typename ToT::Scalar>;
        };

        template<LinkCpt FromT, LinkCpt ToT>
        using lookup_scalar_t = typename lookup_scalar_impl_t<FromT, ToT>::type;
    } // namespace details

    /***
     * @brief compile-time lowest common ancestor alias of `FromT` and `ToT` (`NullLink` when
     *        disconnected)
     * @tparam FromT first coordinate frame type
     * @tparam ToT second coordinate frame type
     */
    template<LinkCpt FromT, LinkCpt ToT>
    using LcaT = details::lca_t<FromT, ToT>;

    /***
     * @brief constraint satisfied when `FromT` and `ToT` share a valid ancestor in the link tree
     * @tparam FromT first coordinate frame type
     * @tparam ToT second coordinate frame type
     */
    template<typename FromT, typename ToT>
    concept ConnectedLinksCpt =
        LinkCpt<FromT> && LinkCpt<ToT> && !std::same_as<details::lca_t<FromT, ToT>, NullLink>;

    /***
     * @brief constraint satisfied by `TransformTree` or `TransformTreeView` instances (ignoring
     *        cvref)
     * @tparam TreeT candidate transform tree or view type
     */
    template<typename TreeT>
    concept TransformTreeCpt = details::kIsTransformTree<std::remove_cvref_t<TreeT>>;

    /***
     * @brief constraint satisfied when `TreeT` owns the edge for `ChildT`
     * @tparam TreeT transform tree or view type
     * @tparam ChildT child coordinate frame type
     */
    template<typename TreeT, typename ChildT>
    concept TreeContainsJointCpt = TransformTreeCpt<TreeT> && ChildLinkCpt<ChildT>
        && std::remove_cvref_t<TreeT>::template kContainsJoint<ChildT>;

    /***
     * @brief constraint satisfied when `TreeT` owns a readable `ParentT -> ChildT` edge
     * @tparam TreeT transform tree or view type
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     */
    template<typename TreeT, typename ParentT, typename ChildT>
    concept TreeHasEdgeCpt = TreeContainsJointCpt<TreeT, ChildT> && JointEdgeCpt<ParentT, ChildT>;

    /***
     * @brief constraint satisfied when `TreeT` owns a writable `ParentT -> ChildT` edge
     * @tparam TreeT transform tree or view type
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     * @tparam ArgTs argument types forwarded to `setTransform`
     */
    template<typename TreeT, typename ParentT, typename ChildT, typename... ArgTs>
    concept TreeWritableEdgeCpt =
        TreeContainsJointCpt<TreeT, ChildT> && WritableJointCpt<ParentT, ChildT, ArgTs...>;

    /***
     * @brief constraint satisfied when `SourceTreeT` contains every joint declared in `SubTreeT`
     * @tparam SourceTreeT superset transform tree type
     * @tparam SubTreeT subset transform tree type
     */
    template<typename SourceTreeT, typename SubTreeT>
    concept TreeSubsetCpt = TransformTreeCpt<SourceTreeT> && TransformTreeCpt<SubTreeT>
        && details::kIsTreeSubset<std::remove_cvref_t<SourceTreeT>, std::remove_cvref_t<SubTreeT>>;

    /***
     * @brief constraint satisfied when exactly one tree in `TreeTs...` owns `ParentT -> ChildT`
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     * @tparam TreeTs variadic pack of transform trees participating in a lookup
     */
    template<typename ParentT, typename ChildT, typename... TreeTs>
    concept TreesContainUniqueEdgeCpt =
        JointEdgeCpt<ParentT, ChildT> && (TransformTreeCpt<TreeTs> && ...)
        && ((0U + ... + (TreeContainsJointCpt<TreeTs, ChildT> ? 1U : 0U)) == 1U);

    namespace details {
        /***
         * @brief trait verifying every edge along `AncestorT -> TargetT` is uniquely owned across
         *        `TreeTs...`
         */
        template<typename AncestorT, typename TargetT, typename... TreeTs>
        struct trees_contain_chain_t {
            using parent_t = typename Joint<TargetT>::Parent;
            static constexpr bool kValue = TreesContainUniqueEdgeCpt<parent_t, TargetT, TreeTs...>
                && trees_contain_chain_t<AncestorT, parent_t, TreeTs...>::kValue;
        };

        template<typename AncestorT, typename... TreeTs>
        struct trees_contain_chain_t<AncestorT, AncestorT, TreeTs...> {
            static constexpr bool kValue = true;
        };

        template<typename FuncT, typename TreeT>
        inline constexpr bool kIsEdgeVisitor = false;

        template<typename FuncT, ChildLinkCpt... ChildTs>
        inline constexpr bool kIsEdgeVisitor<FuncT, TransformTree<ChildTs...>> =
            requires(const FuncT& func) {
                (func.template operator()<typename Joint<ChildTs>::Parent, ChildTs>(), ...);
            };

        template<typename FuncT, typename TreeT>
        concept EdgeVisitorCpt = kIsEdgeVisitor<FuncT, TreeT>;
    } // namespace details

    /***
     * @brief constraint satisfied when `FromT` and `ToT` are connected and every edge on the path
     *        `FromT -> LCA -> ToT` is owned by exactly one tree in `TreeTs...`
     * @tparam FromT reference frame type
     * @tparam ToT target frame type
     * @tparam TreeTs participating transform trees or views
     */
    template<typename FromT, typename ToT, typename... TreeTs>
    concept TreesContainPathCpt = ConnectedLinksCpt<FromT, ToT> && (TransformTreeCpt<TreeTs> && ...)
        && details::trees_contain_chain_t<details::lca_t<FromT, ToT>, FromT, TreeTs...>::kValue
        && details::trees_contain_chain_t<details::lca_t<FromT, ToT>, ToT, TreeTs...>::kValue;

    /* ------------------------------ Operations: TransformTree ----------------------------- */

    /***
     * @brief route a direct `ParentT -> ChildT` POD transform read across one or more trees
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     * @tparam TreeTs variadic pack of participating transform trees or views
     * @param trees transform trees searched at compile time
     */
    template<LinkCpt ParentT, ChildLinkCpt ChildT, TransformTreeCpt... TreeTs>
        requires TreesContainUniqueEdgeCpt<ParentT, ChildT, TreeTs...>
    [[nodiscard]] constexpr typename ChildT::Transform getTransform(
        const TreeTs&... trees
    ) noexcept;

    /***
     * @brief route a direct `ParentT -> ChildT` `manif::SE3` read across one or more trees
     * @tparam ParentT expected parent coordinate frame type
     * @tparam ChildT child coordinate frame type
     * @tparam TreeTs variadic pack of participating transform trees or views
     * @param trees transform trees searched at compile time
     */
    template<LinkCpt ParentT, ChildLinkCpt ChildT, TransformTreeCpt... TreeTs>
        requires TreesContainUniqueEdgeCpt<ParentT, ChildT, TreeTs...>
    [[nodiscard]] typename ChildT::SE3 getSE3(const TreeTs&... trees);

    /***
     * @brief compose the relative rigid-body `SE(3)` transform `T_{From -> To}` across one or more
     *        trees
     * @tparam FromT destination/reference coordinate frame (`p_from = T_{from->to} * p_to`)
     * @tparam ToT source/target coordinate frame
     * @tparam TreeTs participating transform trees or views
     * @param trees transform trees supplying the edges along `FromT -> LCA -> ToT`
     * @return `manif::SE3` mapping points expressed in `ToT` into `FromT` (equivalently, the pose
     *         of `ToT` expressed in `FromT`), promoted to the common floating-point scalar type
     */
    template<LinkCpt FromT, LinkCpt ToT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<FromT, ToT, TreeTs...>
    [[nodiscard]] manif::SE3<details::lookup_scalar_t<FromT, ToT>> lookupSE3(
        const TreeTs&... trees
    ) noexcept(details::kNoDebugUnitCheck);

    /***
     * @brief compose the relative rigid-body POD `Transform` `T_{From -> To}` across one or more
     *        trees
     * @tparam FromT destination/reference coordinate frame (`p_from = T_{from->to} * p_to`)
     * @tparam ToT source/target coordinate frame
     * @tparam TreeTs participating transform trees or views
     * @param trees transform trees supplying the edges along `FromT -> LCA -> ToT`
     */
    template<LinkCpt FromT, LinkCpt ToT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<FromT, ToT, TreeTs...>
    [[nodiscard]] Transform<details::lookup_scalar_t<FromT, ToT>> lookupTransform(
        const TreeTs&... trees
    ) noexcept(details::kNoDebugUnitCheck);

    /***
     * @brief transform a strongly-typed 6-DoF `Pose` from its embedded frame into `ToT`
     * @tparam ToT target coordinate frame type
     * @tparam PoseT strongly-typed `FromT::Pose` satisfying `PoseCpt`
     * @tparam TreeTs participating transform trees or views
     * @param pose 6-DoF pose expressed in `PoseT::LinkType`
     * @param trees transform trees supplying edges along `ToT -> LCA -> FromT`
     */
    template<LinkCpt ToT, PoseCpt PoseT, TransformTreeCpt... TreeTs>
        requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TreeTs...>
    [[nodiscard]] typename ToT::Pose cast(const PoseT& pose, const TreeTs&... trees) noexcept(
        details::kNoDebugUnitCheck
    );

    /* -------------------------------- Types: TransformTree -------------------------------- */

    /***
     * @brief compile-time fixed-topology transform tree storing unique joints in contiguous memory
     * @tparam ChildTs distinct non-root child coordinate frame types managed by this tree
     * @details stores `Joint<ChildTs>...` inside `details::contiguous_pack_t` in declaration
     *          order. When all managed joints are trivially copyable standard-layout PODs (such as
     *          `FixedJoint` and `DynamicJoint`), the entire `TransformTree` is trivially copyable
     *          and standard-layout with zero heap allocation.
     */
    template<ChildLinkCpt... ChildTs>
        requires details::kAreTypesUnique<ChildTs...>
    class TransformTree {
    public:
        /***
         * @brief contiguous composition storage type holding all managed `Joint<ChildTs>` values
         */
        using Storage = details::contiguous_pack_t<Joint<ChildTs>...>;

        /***
         * @brief total number of directed joint edges stored in this tree
         */
        static constexpr std::size_t kJointCount = sizeof...(ChildTs);

        /***
         * @brief `true` when the contiguous joint storage is trivially copyable and standard-layout
         */
        static constexpr bool kIsContiguousPod =
            std::is_trivially_copyable_v<Storage> && std::is_standard_layout_v<Storage>;

        /***
         * @brief `true` when this tree owns `Joint<ChildT>`
         * @tparam ChildT candidate link type
         */
        template<LinkCpt ChildT>
        static constexpr bool kContainsJoint = (std::same_as<ChildT, ChildTs> || ...);

        /***
         * @brief zero-based contiguous slot index of `ChildT` in declaration order
         * @tparam ChildT managed child link type
         */
        template<LinkCpt ChildT>
            requires kContainsJoint<ChildT>
        static constexpr std::size_t kJointIndex = details::kTypeIndex<ChildT, ChildTs...>;

        /***
         * @brief construct with default-initialized (identity) joints
         */
        constexpr TransformTree() noexcept(std::is_nothrow_default_constructible_v<Storage>) =
            default;

        /***
         * @brief construct directly from explicit `Joint<ChildTs>` values in declaration order
         * @param joints initial joint edges (supports initializing immutable `FixedJoint` trees)
         */
        constexpr explicit TransformTree(
            const Joint<ChildTs>&... joints
        ) noexcept(std::is_nothrow_constructible_v<Storage, const Joint<ChildTs>&...>)
            requires(sizeof...(ChildTs) > 0U)
            : joints_(joints...)
        {}

        /***
         * @brief obtain read-only byte pointer to the start of the contiguous joint storage
         */
        [[nodiscard]] const std::byte* getRawData() const noexcept
        {
            return reinterpret_cast<const std::byte*>(&joints_);
        }

        /***
         * @brief byte size of the contiguous joint storage
         */
        [[nodiscard]] static constexpr std::size_t getRawByteSize() noexcept
        {
            return sizeof(Storage);
        }

        /***
         * @brief access mutable `Joint<ChildT>` reference at compile-time offset
         * @tparam ParentT expected parent coordinate frame type
         * @tparam ChildT managed child coordinate frame type
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr Joint<ChildT>& getJoint() noexcept
            requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>;

        /***
         * @brief access const `Joint<ChildT>` reference at compile-time offset
         * @tparam ParentT expected parent coordinate frame type
         * @tparam ChildT managed child coordinate frame type
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr const Joint<ChildT>& getJoint() const noexcept
            requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>;

        /***
         * @brief read POD `Transform` for edge `ParentT -> ChildT`
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr typename ChildT::Transform getTransform() const noexcept
            requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>;

        /***
         * @brief materialize `manif::SE3` for edge `ParentT -> ChildT`
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] typename ChildT::SE3 getSE3() const
            requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>;

        /***
         * @brief read stored 3D translation POD for edge `ParentT -> ChildT`
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr const typename ChildT::Translation& getTranslation() const noexcept
            requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>;

        /***
         * @brief read stored Hamilton quaternion POD for edge `ParentT -> ChildT`
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr const typename ChildT::Rotation& getRotation() const noexcept
            requires TreeHasEdgeCpt<TransformTree, ParentT, ChildT>;

        /***
         * @brief update edge `ParentT -> ChildT` and mark dirty if trackable
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
        constexpr void setTransform(ArgTs&&... args) noexcept(
            noexcept(std::declval<Joint<ChildT>&>().setTransform(std::declval<ArgTs>()...))
            && details::kNothrowSetModified<ChildT>
        )
            requires TreeWritableEdgeCpt<TransformTree, ParentT, ChildT, ArgTs...>;

        /***
         * @brief update a stateful edge via `Joint<ChildT>::setState` and mark dirty if trackable
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
        constexpr void setState(ArgTs&&... args) noexcept(
            noexcept(std::declval<Joint<ChildT>&>().setState(std::declval<ArgTs>()...))
            && details::kNothrowSetModified<ChildT>
        )
            requires(
                TreeContainsJointCpt<TransformTree, ChildT>
                && StatefulJointCpt<ParentT, ChildT, ArgTs...>
            );

        /***
         * @brief invoke `func.template operator()<Parent, Child>()` for every managed edge in
         *        declaration order
         */
        template<typename FuncT>
        static constexpr void forEach(const FuncT& func)
            requires details::EdgeVisitorCpt<FuncT, TransformTree>;

        /***
         * @brief invoke `func.template operator()<Parent, Child>()` for every trackable edge whose
         *        dirty flag is currently set
         */
        template<typename FuncT>
        void forEachModified(const FuncT& func) const
            requires details::EdgeVisitorCpt<FuncT, TransformTree>;

        /***
         * @brief reset dirty flags on all trackable edges
         */
        void clearModified() noexcept;

        /***
         * @brief compose `T_{From -> To}` as `manif::SE3` within this tree
         */
        template<LinkCpt FromT, LinkCpt ToT>
            requires ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] manif::SE3<details::lookup_scalar_t<FromT, ToT>> lookupSE3() const noexcept(
            details::kNoDebugUnitCheck
        )
            requires TreesContainPathCpt<FromT, ToT, TransformTree>;

        /***
         * @brief compose `T_{From -> To}` as POD `Transform` within this tree
         */
        template<LinkCpt FromT, LinkCpt ToT>
            requires ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] Transform<details::lookup_scalar_t<FromT, ToT>>
        lookupTransform() const noexcept(details::kNoDebugUnitCheck)
            requires TreesContainPathCpt<FromT, ToT, TransformTree>;

        /***
         * @brief transform a strongly-typed 6-DoF `Pose` into `ToT` within this tree
         */
        template<LinkCpt ToT, PoseCpt PoseT>
        [[nodiscard]] typename ToT::Pose cast(const PoseT& pose) const noexcept(
            details::kNoDebugUnitCheck
        )
            requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TransformTree>;

        /***
         * @brief construct a mutable non-owning view narrowed to the edges of `SubTreeT`
         * @tparam SubTreeT target `TransformTree<SubChildTs...>` subset type
         */
        template<TransformTreeCpt SubTreeT>
        [[nodiscard]] constexpr TransformTreeView<TransformTree, SubTreeT> asView() noexcept
            requires TreeSubsetCpt<TransformTree, SubTreeT>;

        /***
         * @brief construct a read-only non-owning view narrowed to the edges of `SubTreeT`
         * @tparam SubTreeT target `TransformTree<SubChildTs...>` subset type
         */
        template<TransformTreeCpt SubTreeT>
        [[nodiscard]] constexpr TransformTreeView<const TransformTree, SubTreeT>
        asView() const noexcept
            requires TreeSubsetCpt<TransformTree, SubTreeT>;

    private:
        /***
         * @brief contiguous composition storage holding all `Joint<ChildTs>` instances
         */
        Storage joints_ {};
    };

    /***
     * @brief non-owning compile-time subset view restricting access to edges declared in `SubTreeT`
     * @tparam SourceTreeT underlying `TransformTree` type (may be `const`-qualified)
     * @tparam SubTreeT target `TransformTree<SubChildTs...>` declaring the exposed subset
     */
    template<typename SourceTreeT, typename SubTreeT>
    class TransformTreeView {
    public:
        static_assert(
            TreeSubsetCpt<SourceTreeT, SubTreeT>,
            "TransformTreeView: SubTreeT must be a compile-time subset of SourceTreeT"
        );

        /***
         * @brief `true` when the underlying tree reference is read-only
         */
        static constexpr bool kIsConst = std::is_const_v<SourceTreeT>;

        /***
         * @brief total number of directed joint edges exposed by this view
         */
        static constexpr std::size_t kJointCount = SubTreeT::kJointCount;

        /***
         * @brief `true` when this view exposes `Joint<ChildT>`
         */
        template<LinkCpt ChildT>
        static constexpr bool kContainsJoint = SubTreeT::template kContainsJoint<ChildT>;

        /***
         * @brief bind view to `source`
         * @param source owning transform tree (must outlive this view)
         */
        constexpr explicit TransformTreeView(SourceTreeT& source) noexcept: source_(&source) {}

        /***
         * @brief access mutable `Joint<ChildT>` reference within the permitted subset
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr Joint<ChildT>& getJoint() noexcept
            requires(!kIsConst && TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>);

        /***
         * @brief access const `Joint<ChildT>` reference within the permitted subset
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr const Joint<ChildT>& getJoint() const noexcept
            requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>;

        /***
         * @brief read POD `Transform` for an edge in this view
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr typename ChildT::Transform getTransform() const noexcept
            requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>;

        /***
         * @brief materialize `manif::SE3` for an edge in this view
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] typename ChildT::SE3 getSE3() const
            requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>;

        /***
         * @brief read stored 3D translation POD for an edge in this view
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr const typename ChildT::Translation& getTranslation() const noexcept
            requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>;

        /***
         * @brief read stored Hamilton quaternion POD for an edge in this view
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT>
        [[nodiscard]] constexpr const typename ChildT::Rotation& getRotation() const noexcept
            requires TreeHasEdgeCpt<TransformTreeView, ParentT, ChildT>;

        /***
         * @brief update an edge within a mutable view
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
        constexpr void setTransform(ArgTs&&... args) noexcept(
            noexcept(std::declval<Joint<ChildT>&>().setTransform(std::declval<ArgTs>()...))
            && details::kNothrowSetModified<ChildT>
        )
            requires(!kIsConst && TreeWritableEdgeCpt<TransformTreeView, ParentT, ChildT, ArgTs...>)
        ;

        /***
         * @brief update a stateful edge within a mutable view
         */
        template<LinkCpt ParentT, ChildLinkCpt ChildT, typename... ArgTs>
        constexpr void setState(ArgTs&&... args) noexcept(
            noexcept(std::declval<Joint<ChildT>&>().setState(std::declval<ArgTs>()...))
            && details::kNothrowSetModified<ChildT>
        )
            requires(
                !kIsConst && TreeContainsJointCpt<TransformTreeView, ChildT>
                && StatefulJointCpt<ParentT, ChildT, ArgTs...>
            );

        /***
         * @brief iterate over every edge exposed by this view
         */
        template<typename FuncT>
        static constexpr void forEach(const FuncT& func);

        /***
         * @brief compose `T_{From -> To}` as `manif::SE3` using only edges in this view
         */
        template<LinkCpt FromT, LinkCpt ToT>
            requires ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] manif::SE3<details::lookup_scalar_t<FromT, ToT>> lookupSE3() const noexcept(
            details::kNoDebugUnitCheck
        )
            requires TreesContainPathCpt<FromT, ToT, TransformTreeView>;

        /***
         * @brief compose `T_{From -> To}` as POD `Transform` using only edges in this view
         */
        template<LinkCpt FromT, LinkCpt ToT>
            requires ConnectedLinksCpt<FromT, ToT>
        [[nodiscard]] Transform<details::lookup_scalar_t<FromT, ToT>>
        lookupTransform() const noexcept(details::kNoDebugUnitCheck)
            requires TreesContainPathCpt<FromT, ToT, TransformTreeView>;

        /***
         * @brief transform a strongly-typed 6-DoF `Pose` into `ToT` using only edges in this view
         */
        template<LinkCpt ToT, PoseCpt PoseT>
        [[nodiscard]] typename ToT::Pose cast(const PoseT& pose) const noexcept(
            details::kNoDebugUnitCheck
        )
            requires TreesContainPathCpt<ToT, typename PoseT::LinkType, TransformTreeView>;

    private:
        /***
         * @brief non-owning pointer to the underlying transform tree
         */
        SourceTreeT* source_;
    };
} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/tf_traits_impl.hpp"

#endif //! UTILS__TF_TRAITS_HPP
