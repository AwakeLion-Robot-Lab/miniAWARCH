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

#ifndef UTILS__PARAM_HPP
#define UTILS__PARAM_HPP

// C++ standard library
#include <array>
#include <atomic>
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <type_traits>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief common utilities and building blocks
 */
namespace utils {
    /***
     * @brief concept satisfied by unqualified trivially copyable standard-layout parameter structs
     * @tparam T candidate parameter snapshot type
     */
    template<typename T>
    concept ParamValueCpt = std::same_as<T, std::remove_cvref_t<T>> && !std::is_array_v<T>
        && std::is_trivially_copyable_v<T> && std::is_standard_layout_v<T>;

    /***
     * @brief lock-free double-buffered validated parameter snapshot for multi-writer multi-reader
     *        loops
     * @tparam T parameter struct satisfying `ParamValueCpt<T>`
     * @details writers serialize under an internal cold-path mutex, validate candidate values
     *          before publishing, and write strictly into the inactive 64-byte-isolated slot
     *          before advancing `version_`. Real-time readers execute lock-free with zero heap
     *          allocation and zero system calls, and never block behind a preempted non-real-time
     *          writer.
     */
    template<ParamValueCpt T>
    class Param final {
    public:
        /***
         * @brief underlying trivially copyable standard-layout parameter value type
         */
        using ValueType = T;

        /***
         * @brief owning smart pointer alias
         */
        using Ptr = std::unique_ptr<Param<T>>;

        /***
         * @brief cold-path validation predicate returning `true` for accepted snapshots
         */
        using Validator = std::function<bool(const T&)>;

        /***
         * @brief construct with an initial snapshot and optional validator predicate
         * @param initial initial parameter value (published as version `1`)
         * @param validator optional predicate; when non-empty and `validator(initial)` returns
         *                  `false`, throws `std::invalid_argument`
         * @throw std::invalid_argument `validator` rejected `initial`
         */
        explicit Param(const T& initial, Validator validator = {});

        /***
         * @brief construct by parsing an initial snapshot from a `YAMLConfig` document
         * @tparam ParserFn callable taking `const YAMLConfig&` and returning `T`
         * @param config loaded YAML configuration source
         * @param parser user parser extracting `T` from `config`
         * @param validator optional validation predicate applied to the parsed value
         * @return initialized `Param<T>` holding version `1`
         * @throw std::invalid_argument `validator` rejected the parsed value
         */
        template<typename ParserFn>
            requires std::invocable<ParserFn&, const YAMLConfig&>
            && std::convertible_to<std::invoke_result_t<ParserFn&, const YAMLConfig&>, T>
        [[nodiscard]] static Param
        fromYAML(const YAMLConfig& config, ParserFn&& parser, Validator validator = {});

        ~Param() noexcept = default;

        Param(const Param&) = delete;
        Param& operator=(const Param&) = delete;
        Param(Param&&) = delete;
        Param& operator=(Param&&) = delete;

        /***
         * @brief read the current monotonic publication version (`>= 1`)
         */
        [[nodiscard]] std::uint64_t getVersion() const noexcept;

        /***
         * @brief read the cumulative count of rejected updates
         */
        [[nodiscard]] std::uint64_t getRejectedCount() const noexcept;

        /***
         * @brief read a tear-free copy of the latest published parameter snapshot
         */
        [[nodiscard]] T read() const noexcept;

        /***
         * @brief read a tear-free copy together with its exact publication version
         * @param out_version receives the monotonic version corresponding to the returned value
         */
        [[nodiscard]] T read(std::uint64_t& out_version) const noexcept;

        /***
         * @brief read into `out` only when `getVersion() != last_version`
         * @param last_version caller-tracked version (initialize to `0`); updated on read
         * @param out destination value assigned only when a newer version is observed
         * @return `true` when `out` and `last_version` were updated; `false` when unchanged
         */
        [[nodiscard]] bool readIfChanged(std::uint64_t& last_version, T& out) const noexcept
            requires std::is_copy_assignable_v<T>;

        /***
         * @brief return a newer snapshot only when `getVersion() != last_version`
         * @param last_version caller-tracked version (initialize to `0`); updated on read
         * @return copied value when changed; `std::nullopt` when unchanged
         */
        [[nodiscard]] std::optional<T> tryReadIfChanged(std::uint64_t& last_version) const noexcept;

        /***
         * @brief validate and atomically publish `candidate` into the inactive slot
         * @param candidate proposed next parameter snapshot
         * @return `true` when accepted and published; `false` when rejected by validator
         */
        [[nodiscard]] bool tryUpdate(const T& candidate);

        /***
         * @brief atomically read-modify-validate-publish under the writer lock
         * @tparam MutatorFn callable accepting `T&` to mutate a copy of the active snapshot
         * @param mutator function modifying the candidate copy in place
         * @return `true` when accepted and published; `false` when rejected by validator
         */
        template<typename MutatorFn>
            requires std::invocable<MutatorFn&, T&>
        [[nodiscard]] bool tryUpdate(MutatorFn&& mutator);

        /***
         * @brief parse a candidate snapshot from `config`, validate, and publish if valid
         * @tparam ParserFn callable taking `const YAMLConfig&` and returning `T`
         * @param config updated YAML configuration source
         * @param parser user parser extracting `T` from `config`
         * @return `true` when accepted and published; `false` when rejected by validator
         */
        template<typename ParserFn>
            requires std::invocable<ParserFn&, const YAMLConfig&>
            && std::convertible_to<std::invoke_result_t<ParserFn&, const YAMLConfig&>, T>
        [[nodiscard]] bool tryReloadFromYAML(const YAMLConfig& config, ParserFn&& parser);

    private:
        struct alignas(kCacheLineSize) slot_t {
            std::atomic<std::uint64_t> seq { 0ULL };
            std::atomic<std::uint64_t> version { 0ULL };
            alignas(kCacheLineSize) std::array<std::byte, sizeof(T)> bytes {};
        };

        static_assert(
            std::atomic<std::uint64_t>::is_always_lock_free,
            "Param requires lock-free std::atomic<std::uint64_t>"
        );

        [[nodiscard]] T readSlotBytesLocked(std::size_t idx) const noexcept;
        void writeSlotLocked(std::size_t idx, const T& value, std::uint64_t next_version) noexcept;
        [[nodiscard]] bool validateAndCommitLocked(const T& candidate);

        alignas(kCacheLineSize) std::atomic<std::uint64_t> version_ { 1ULL };
        alignas(kCacheLineSize) std::atomic<std::uint64_t> rejected_count_ { 0ULL };
        alignas(kCacheLineSize) mutable std::array<slot_t, 2U> slots_ {};
        mutable std::mutex write_mtx_ {};
        Validator validator_ {};
    };

} // namespace utils

using utils::Param;
using utils::ParamValueCpt;
} // namespace mar

#include "miniawarch/impl/utils/param_impl.hpp"

#endif //! UTILS__PARAM_HPP
