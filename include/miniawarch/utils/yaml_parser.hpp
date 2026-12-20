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
#include <cstdint>
#include <filesystem>
#include <functional>
#include <shared_mutex>
#include <string>
#include <string_view>
#include <utility>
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
     * @brief thread-safe YAML configuration container backed by rapidyaml
     * @details supports startup loading, typed lookup, runtime mutation, atomic persistence,
     *          hot reload, and change notifications over dot-separated paths
     *          (for example `"control.pid.kp"` or `"sensors.0.rate_hz"`).
     *          Real-time control loops consume strongly-typed snapshots updated from `onChange()`
     *          callbacks.
     */
    class YamlConfig {
    public:
        /***
         * @brief opaque listener handle returned by `onChange()` and passed to `offChange()`
         */
        using CallbackId = std::uint64_t;

        /***
         * @brief callback invoked after internal locks are released so reads never deadlock
         */
        using ChangeCallback = std::function<void(std::string_view key, const YamlConfig& config)>;

        /***
         * @brief construct an empty mapping configuration
         */
        YamlConfig();

        /***
         * @brief default destructor
         */
        ~YamlConfig() = default;

        /***
         * @brief disable copy construction and copy assignment
         */
        YamlConfig(const YamlConfig&) = delete;
        YamlConfig& operator=(const YamlConfig&) = delete;

        /***
         * @brief transfer tree, bound file path, and subscriptions under exclusive lock
         */
        YamlConfig(YamlConfig&& other);
        YamlConfig& operator=(YamlConfig&& other);

        /***
         * @brief load and parse a YAML file; binds path for subsequent `reload()` and `save()`
         * @throw std::runtime_error if reading fails, YAML is malformed, or root is not a mapping
         */
        static YamlConfig fromFile(const std::filesystem::path& file_path);

        /***
         * @brief parse UTF-8 YAML text from memory
         * @throw std::runtime_error if YAML is malformed or root is not a mapping
         */
        static YamlConfig fromString(std::string_view yaml_text);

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
        bool empty() const;

        /***
         * @brief return the file path bound to this configuration (empty when parsed from string)
         */
        std::filesystem::path filePath() const;

        /***
         * @brief list immediate child keys of root (when `path` is empty) or a nested mapping
         * @throw std::invalid_argument if non-empty `path` syntax is invalid
         * @throw std::out_of_range if `path` does not exist
         * @throw std::runtime_error if the resolved node is not a mapping
         */
        std::vector<std::string> keys(std::string_view path = "") const;

        /***
         * @brief read and convert the value at `path` to type `T`
         * @tparam T `bool`, integer, floating-point, `std::string`, `std::vector`, or `std::array`
         * @throw std::invalid_argument if `path` syntax is invalid
         * @throw std::out_of_range if `path` does not exist
         * @throw std::runtime_error if the node type or scalar representation is incompatible
         */
        template<typename T>
        T get(std::string_view path) const;

        /***
         * @brief read and convert the value at `path`, returning `default_val` when absent
         * @throw std::invalid_argument if `path` syntax is invalid
         * @throw std::runtime_error if `path` exists but cannot be converted to `T`
         */
        template<typename T>
        T get(std::string_view path, const T& default_val) const;

        /***
         * @brief set or overwrite the value at `path`, creating intermediate mappings if needed
         * @details fires matching `onChange` callbacks after releasing locks when the value changes
         * @throw std::invalid_argument if `path` syntax is invalid or pointer value is null
         * @throw std::runtime_error if an intermediate node is not a compatible container
         */
        template<typename T>
        void set(std::string_view path, const T& value);

        /***
         * @brief remove the node or subtree at `path`, notifying matching listeners when removed
         * @throw std::invalid_argument if `path` syntax is invalid
         */
        bool erase(std::string_view path);

        /***
         * @brief remove all root entries and notify matching listeners for removed paths
         */
        void clear();

        /***
         * @brief reload the bound YAML file with strong exception safety and notify diffs
         * @return `true` if any configuration value changed
         * @throw std::runtime_error if no file path is bound, reading fails, or YAML is invalid
         */
        bool reload();

        /***
         * @brief load `file_path`, update the bound path, and notify diffs
         * @return `true` if any configuration value changed
         * @throw std::runtime_error if reading fails, YAML is invalid, or root is not a mapping
         */
        bool reload(const std::filesystem::path& file_path);

        /***
         * @brief atomically persist the current YAML tree to the bound file path
         * @throw std::runtime_error if no file path is bound or writing/syncing/renaming fails
         */
        void save() const;

        /***
         * @brief atomically persist via same-directory temp file, `fsync()`, and POSIX `rename()`
         * @throw std::runtime_error if writing, syncing, or renaming fails
         */
        void save(const std::filesystem::path& file_path) const;

        /***
         * @brief serialize the current YAML tree to a UTF-8 string
         */
        std::string toString() const;

        /***
         * @brief register a callback for changes matching `key_prefix` (empty matches all keys)
         * @throw std::invalid_argument if `callback` is empty or non-empty `key_prefix` is invalid
         */
        CallbackId onChange(std::string_view key_prefix, ChangeCallback callback);

        /***
         * @brief unregister a previously registered change callback
         * @return `true` if `id` was found and removed
         */
        bool offChange(CallbackId id);

    private:
        /***
         * @brief registered prefix listener entry
         */
        struct subscription_t {
            /***
             * @brief unique callback identifier
             */
            CallbackId id;

            /***
             * @brief dot-separated subtree prefix (empty matches all keys)
             */
            std::string prefix;

            /***
             * @brief listener callable
             */
            ChangeCallback callback;
        };

        /***
         * @brief private constructor taking ownership of a validated mapping tree and optional path
         */
        YamlConfig(ryml::Tree&& tree, std::filesystem::path file_path);

        /***
         * @brief move internal state from `other` while caller holds required mutex locks
         */
        void moveStateFromLocked(YamlConfig&& other);

        /***
         * @brief snapshot bound file path or throw if none is bound
         */
        std::filesystem::path requireBoundPath(const char* action) const;

        /***
         * @brief build rapidyaml callback table that throws `std::runtime_error` on errors
         */
        static ryml::Callbacks makeCallbacks() noexcept;

        /***
         * @brief parse UTF-8 YAML text into a validated mapping-root tree with aliases resolved
         */
        static ryml::Tree parseTree(std::string_view yaml_text, std::string_view source_name);

        /***
         * @brief read a complete file into memory
         */
        static std::string readFileBytes(const std::filesystem::path& file_path);

        /***
         * @brief check whether `changed_key` matches subscription `prefix`
         */
        static bool matchesPrefix(std::string_view prefix, std::string_view changed_key) noexcept;

        /***
         * @brief append callbacks matching `changed_key` into `out` while caller holds `mutex_`
         */
        void appendNotificationsLocked(
            std::string_view changed_key,
            std::vector<std::pair<std::string_view, ChangeCallback>>& out
        ) const;

        /***
         * @brief snapshot matching callbacks for one key (caller keeps key alive past dispatch)
         */
        std::vector<std::pair<std::string_view, ChangeCallback>>
        collectNotificationsLocked(std::string_view changed_key) const;

        /***
         * @brief snapshot matching callbacks for multiple keys (caller keeps vector alive)
         */
        std::vector<std::pair<std::string_view, ChangeCallback>>
        collectNotificationsLocked(const std::vector<std::string>& changed_keys) const;

        /***
         * @brief forbid temporary key lists whose `std::string_view` slices would dangle
         */
        std::vector<std::pair<std::string_view, ChangeCallback>>
        collectNotificationsLocked(std::vector<std::string>&&) const = delete;

        /***
         * @brief invoke previously snapshotted callbacks without holding `mutex_`
         */
        void dispatchNotifications(
            const std::vector<std::pair<std::string_view, ChangeCallback>>& notifications
        ) const;

        /***
         * @brief reader-writer lock protecting `tree_`, `file_path_`, and `subscriptions_`
         */
        mutable std::shared_mutex mutex_ {};

        /***
         * @brief backing rapidyaml document tree (root is always a mapping)
         */
        ryml::Tree tree_;

        /***
         * @brief bound filesystem path for `reload()` and `save()`
         */
        std::filesystem::path file_path_ {};

        /***
         * @brief active change listener registrations
         */
        std::vector<subscription_t> subscriptions_ {};

        /***
         * @brief monotonic identifier generator for `onChange()` registrations
         */
        CallbackId next_callback_id_ { 1 };
    };

} // namespace utils
} // namespace miniawarch

#include "miniawarch/impl/utils/yaml_parser_impl.hpp"

#endif //! UTILS__YAML_PARSER_HPP
