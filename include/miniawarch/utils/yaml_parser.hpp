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

#ifndef UTILS__YAML_PARSER_HPP
#define UTILS__YAML_PARSER_HPP

// C++ standard library
#include <filesystem>
#include <string>
#include <string_view>
#include <vector>

// Third-party libraries
#include <ryml.hpp>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief lock-free primitives, shared-memory pools, logging, configuration, and math utilities
 */
namespace utils {
    /***
     * @brief value-semantic YAML 1.2 configuration document backed by rapidyaml
     * @details supports startup loading, strict typed dot-path lookup and editing
     *          (for example `"control.pid.kp"` or `"sensors.0.rate_hz"`), direct read-only
     *          access to the underlying `ryml::ConstNodeRef` root, and power-loss-safe
     *          atomic file persistence. Concurrent reads on a `const YamlConfig` are
     *          lock-free and thread-safe; mutations require exclusive caller access.
     */
    class YamlConfig {
    public:
        /***
         * @brief construct an empty mapping configuration
         */
        YamlConfig();

        /***
         * @brief default destructor
         */
        ~YamlConfig() = default;

        /***
         * @brief deep-copy the backing YAML tree and bound file path
         */
        YamlConfig(const YamlConfig&) = default;
        YamlConfig& operator=(const YamlConfig&) = default;

        /***
         * @brief transfer tree and bound file path without throwing
         */
        YamlConfig(YamlConfig&&) noexcept = default;
        YamlConfig& operator=(YamlConfig&&) noexcept = default;

        /***
         * @brief load and parse a YAML file and bind its path for `save()`
         * @throw std::runtime_error if reading fails, YAML is malformed, or root is not a mapping
         */
        static YamlConfig fromFile(const std::filesystem::path& file_path);

        /***
         * @brief parse UTF-8 YAML text from memory
         * @throw std::runtime_error if YAML is malformed or root is not a mapping
         */
        static YamlConfig fromString(std::string_view yaml_text);

        /***
         * @brief return a native read-only rapidyaml reference to the root mapping node
         * @details returns an empty `ryml::ConstNodeRef` (`!readable()`) on a moved-from instance.
         *          Remains valid while the owning `YamlConfig` is neither mutated, moved-from,
         *          nor destroyed.
         */
        ryml::ConstNodeRef getRoot() const noexcept;

        /***
         * @brief check whether a node exists at the dot-separated path
         * @throw std::invalid_argument if `path` syntax is invalid
         */
        bool has(std::string_view path) const;

        /***
         * @brief check whether the node at `path` exists and holds an explicit YAML null scalar
         * @throw std::invalid_argument if `path` syntax is invalid
         */
        bool isNull(std::string_view path) const;

        /***
         * @brief check whether the root mapping has no entries
         */
        bool empty() const noexcept;

        /***
         * @brief return the bound filesystem path (empty when parsed from memory)
         */
        const std::filesystem::path& getFilePath() const noexcept;

        /***
         * @brief list immediate child keys of root (when `path` is empty) or a nested mapping
         * @throw std::invalid_argument if non-empty `path` syntax is invalid
         * @throw std::out_of_range if `path` does not exist
         * @throw std::runtime_error if the resolved node is not a mapping
         */
        std::vector<std::string> getKeys(std::string_view path = "") const;

        /***
         * @brief read and decode the value at `path` to type `T`
         * @tparam T `bool`, signed/unsigned integer, floating-point, `std::string`,
         *           `std::vector<ElemT>`, `std::array<ElemT, N>`, or `std::optional<InnerT>`
         * @throw std::invalid_argument if `path` syntax is invalid
         * @throw std::out_of_range if `path` does not exist
         * @throw std::runtime_error if the node representation is incompatible with `T`
         */
        template<typename T>
        T get(std::string_view path) const;

        /***
         * @brief read and decode the value at `path`, returning `default_val` when absent
         * @throw std::invalid_argument if `path` syntax is invalid
         * @throw std::runtime_error if `path` exists but cannot be converted to `T`
         */
        template<typename T>
        T get(std::string_view path, const T& default_val) const;

        /***
         * @brief set or overwrite the value at `path`, creating intermediate mappings if needed
         * @tparam T scalar, string (`std::string`, `std::string_view`, `const char*`),
         *           `std::vector`, `std::array`, `std::optional`, or `std::nullopt_t`
         * @throw std::invalid_argument if `path` syntax is invalid or a pointer value is null
         * @throw std::out_of_range if a sequence index along `path` is out of range
         * @throw std::runtime_error if an intermediate node is not a compatible container
         */
        template<typename T>
        void set(std::string_view path, const T& value);

        /***
         * @brief remove the node or subtree at `path`
         * @return `true` if a node was found and removed
         * @throw std::invalid_argument if `path` syntax is invalid
         */
        bool erase(std::string_view path);

        /***
         * @brief remove all root entries and reclaim backing arena memory
         */
        void clear();

        /***
         * @brief atomically persist the current YAML tree to the bound file path
         * @throw std::runtime_error if no file path is bound or writing/syncing/renaming fails
         */
        void save() const;

        /***
         * @brief atomically persist via same-directory temp file, `fsync()`, and POSIX `rename()`
         * @throw std::invalid_argument if `file_path` is empty or lacks a file name
         * @throw std::runtime_error if writing, syncing, or renaming fails
         */
        void save(const std::filesystem::path& file_path) const;

        /***
         * @brief serialize the current YAML tree to a UTF-8 string
         */
        std::string toString() const;

    private:
        /***
         * @brief private constructor taking ownership of a validated mapping tree and optional path
         */
        YamlConfig(ryml::Tree&& tree, std::filesystem::path file_path) noexcept;

        /***
         * @brief restore an empty root mapping when mutating a moved-from instance
         */
        void ensureRootMap();

        /***
         * @brief rebuild the backing tree into a tight arena containing only live strings
         */
        void compactTree();

        /***
         * @brief automatically compact the arena when dead bytes exceed growth thresholds
         */
        void maybeAutoCompact();

        /***
         * @brief build rapidyaml callback table that throws `std::runtime_error` on errors
         */
        static ryml::Callbacks makeCallbacks() noexcept;

        /***
         * @brief parse UTF-8 YAML text into a validated mapping-root tree with aliases resolved
         */
        static ryml::Tree parseTree(std::string_view yaml_text, std::string_view source_name);

        /***
         * @brief read a complete regular file into memory
         */
        static std::string readFileBytes(const std::filesystem::path& file_path);

        /***
         * @brief backing rapidyaml document tree (root is a mapping when non-empty)
         */
        ryml::Tree tree_;

        /***
         * @brief bound filesystem path for parameterless `save()`
         */
        std::filesystem::path file_path_ {};
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/yaml_parser_impl.hpp"

#endif //! UTILS__YAML_PARSER_HPP
