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

#ifndef IMPL__UTILS__YAML_PARSER_IMPL_HPP
#define IMPL__UTILS__YAML_PARSER_IMPL_HPP

// C++ standard library
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <type_traits>
#include <utility>
#include <vector>

// POSIX headers
#include <fcntl.h>
#include <unistd.h>

// RapidYAML library
#include <c4/yml/std/string.hpp>

// miniAWARCH library
#include "miniawarch/utils/yaml_parser.hpp"

namespace mar {
namespace utils {
    namespace details {
        namespace yaml_parser {
        inline constexpr std::size_t kAutoCompactMinArenaBytes = 64U * 1024U;
        inline constexpr std::size_t kAutoCompactGrowthFactor = 4U;

        template<typename T>
        inline constexpr bool always_false_v = false;

        template<typename T>
        struct is_std_vector: std::false_type {};

        template<typename ElemT, typename Alloc>
        struct is_std_vector<std::vector<ElemT, Alloc>>: std::true_type {};

        template<typename T>
        inline constexpr bool is_std_vector_v = is_std_vector<T>::value;

        template<typename T>
        struct is_std_array: std::false_type {};

        template<typename ElemT, std::size_t N>
        struct is_std_array<std::array<ElemT, N>>: std::true_type {};

        template<typename T>
        inline constexpr bool is_std_array_v = is_std_array<T>::value;

        template<typename T>
        struct is_std_optional: std::false_type {};

        template<typename InnerT>
        struct is_std_optional<std::optional<InnerT>>: std::true_type {};

        template<typename T>
        inline constexpr bool is_std_optional_v = is_std_optional<T>::value;

        /* excludes bool and char types while retaining signed/unsigned char (int8_t/uint8_t) */
        template<typename T>
        inline constexpr bool is_yaml_int_v = std::is_same_v<T, std::remove_cv_t<T>>
            && std::is_integral_v<T> && !std::is_same_v<T, bool> && !std::is_same_v<T, char>
            && !std::is_same_v<T, wchar_t> && !std::is_same_v<T, char8_t>
            && !std::is_same_v<T, char16_t> && !std::is_same_v<T, char32_t>;

        template<typename T>
        inline constexpr bool is_yaml_float_v =
            std::is_same_v<T, std::remove_cv_t<T>> && std::is_floating_point_v<T>;

        template<typename T>
        inline constexpr bool is_yaml_string_write_v = std::is_same_v<std::decay_t<T>, std::string>
            || std::is_same_v<std::decay_t<T>, std::string_view>
            || std::is_same_v<std::decay_t<T>, const char*>
            || std::is_same_v<std::decay_t<T>, char*>;

        inline ryml::csubstr toCsubstr(std::string_view sv) noexcept
        {
            return ryml::csubstr(sv.data(), sv.size());
        }

        inline std::string_view toStringView(ryml::csubstr s) noexcept
        {
            return s.str != nullptr ? std::string_view(s.str, s.len) : std::string_view {};
        }

        inline ryml::csubstr copyToArena(ryml::Tree& tree, ryml::csubstr s)
        {
            return s.empty() ? ryml::csubstr("", std::size_t { 0 })
                             : ryml::csubstr(tree.copy_to_arena(s));
        }

        inline ryml::Tree makeEmptyMapTree(const ryml::Callbacks& cb)
        {
            ryml::Tree tree(cb);
            tree.rootref().set_map();
            return tree;
        }

        /* empty or comment-only YAML documents yield an untyped or unquoted empty scalar */
        inline bool isEmptyDocumentNode(const ryml::Tree& tree, ryml::id_type id) noexcept
        {
            return !tree.is_container(id)
                && (!tree.has_val(id) || (!tree.is_val_quoted(id) && tree.val(id).empty()));
        }

        inline bool isNullNode(const ryml::Tree& tree, ryml::id_type id) noexcept
        {
            return !tree.is_container(id) && (!tree.has_val(id) || tree.val_is_null(id));
        }

        inline bool isUnquotedScalar(const ryml::Tree& tree, ryml::id_type id) noexcept
        {
            return !tree.is_container(id) && tree.has_val(id) && !tree.is_val_quoted(id)
                && !tree.val_is_null(id);
        }

        template<typename T>
        inline std::string_view extractStringView(const T& value)
        {
            if constexpr (std::is_pointer_v<T>)
            {
                if (value == nullptr)
                {
                    throw std::invalid_argument("YAML string value must not be null pointer");
                }
            }
            return std::string_view(value);
        }

        template<typename T>
        inline void validateWritableValue(const T& value)
        {
            using DecayedT = std::decay_t<T>;
            if constexpr (is_yaml_string_write_v<T>)
            {
                (void)extractStringView(value);
            }
            else if constexpr (is_std_optional_v<DecayedT>)
            {
                if (value.has_value())
                {
                    validateWritableValue(*value);
                }
            }
            else if constexpr (is_std_vector_v<DecayedT> || is_std_array_v<DecayedT>)
            {
                for (const auto& elem: value)
                {
                    validateWritableValue(elem);
                }
            }
            else
            {
                (void)value;
            }
        }

        // GCOVR_EXCL_START
        [[noreturn]] inline void onRymlErrorBasic(
            ryml::csubstr msg,
            const ryml::ErrorDataBasic& errdata,
            void* /*user_data*/
        )
        {
            std::string text = "YAML error: ";
            text.append(toStringView(msg));
            if (errdata.location.line > 0)
            {
                text.append(" (line ");
                text.append(std::to_string(errdata.location.line));
                text.append(", col ");
                text.append(std::to_string(errdata.location.col));
                text.push_back(')');
            }
            throw std::runtime_error(text);
        }
        // GCOVR_EXCL_STOP

        [[noreturn]] inline void onRymlErrorParse(
            ryml::csubstr msg,
            const ryml::ErrorDataParse& errdata,
            void* /*user_data*/
        )
        {
            std::string text = "YAML parse error";
            const std::string_view name = toStringView(errdata.ymlloc.name);
            if (!name.empty()) // GCOVR_EXCL_BR_LINE
            {
                text.append(" in '");
                text.append(name);
                text.push_back('\'');
            }
            if (errdata.ymlloc.line > 0) // GCOVR_EXCL_BR_LINE
            {
                text.append(" at line ");
                text.append(std::to_string(errdata.ymlloc.line));
                text.append(", col ");
                text.append(std::to_string(errdata.ymlloc.col));
            }
            text.append(": ");
            text.append(toStringView(msg));
            throw std::runtime_error(text);
        }

        [[noreturn]] inline void onRymlErrorVisit(
            ryml::csubstr msg,
            const ryml::ErrorDataVisit& errdata,
            void* /*user_data*/
        )
        {
            std::string text = "YAML node error (node ";
            text.append(std::to_string(errdata.node));
            text.append("): ");
            text.append(toStringView(msg));
            throw std::runtime_error(text);
        }

        inline void validatePathSyntax(std::string_view path)
        {
            if (path.empty())
            {
                throw std::invalid_argument("YAML path must not be empty");
            }
            if (path.front() == '.' || path.back() == '.')
            {
                throw std::invalid_argument(
                    "YAML path must not start or end with '.': " + std::string(path)
                );
            }
            if (path.find("..") != std::string_view::npos)
            {
                throw std::invalid_argument(
                    "YAML path contains empty segment: " + std::string(path)
                );
            }
        }

        inline bool parseSeqIndex(std::string_view segment, ryml::id_type& out) noexcept
        {
            if (segment.empty())
            {
                return false;
            }
            for (const char ch: segment)
            {
                if (ch < '0' || ch > '9')
                {
                    return false;
                }
            }
            std::size_t value = 0;
            const auto [ptr, ec] =
                std::from_chars(segment.data(), segment.data() + segment.size(), value, 10);
            if (ec != std::errc {} || ptr != segment.data() + segment.size()) // GCOVR_EXCL_BR_LINE
            {
                return false;
            }
            if (value >= static_cast<std::size_t>(std::numeric_limits<ryml::id_type>::max()))
            {
                return false;
            }
            out = static_cast<ryml::id_type>(value);
            return true;
        }

        inline ryml::id_type resolveSeqChildOrThrow(
            const ryml::Tree& tree,
            ryml::id_type parent,
            std::string_view seg,
            std::string_view full_path
        )
        {
            ryml::id_type idx = 0;
            if (!parseSeqIndex(seg, idx))
            {
                throw std::runtime_error(
                    "YAML sequence requires integer index, got '" + std::string(seg) + "' along '"
                    + std::string(full_path) + "'"
                );
            }
            const ryml::id_type child = tree.child(parent, idx);
            if (child == ryml::NONE)
            {
                throw std::out_of_range(
                    "YAML sequence index out of range at '" + std::string(seg) + "' along '"
                    + std::string(full_path) + "'"
                );
            }
            return child;
        }

        inline ryml::id_type
        findNodeFrom(const ryml::Tree& tree, ryml::id_type start, std::string_view path) noexcept
        {
            if (tree.empty() || start == ryml::NONE) // GCOVR_EXCL_BR_LINE
            { // GCOVR_EXCL_START
                return ryml::NONE;
            } // GCOVR_EXCL_STOP
            ryml::id_type curr = start;
            std::size_t pos = 0;
            while (pos < path.size())
            {
                const std::size_t dot = path.find('.', pos);
                const std::size_t end = (dot == std::string_view::npos) ? path.size() : dot;
                const std::string_view seg = path.substr(pos, end - pos);
                if (tree.is_map(curr))
                {
                    curr = tree.find_child(curr, toCsubstr(seg));
                    if (curr == ryml::NONE)
                    {
                        return ryml::NONE;
                    }
                }
                else if (tree.is_seq(curr))
                {
                    ryml::id_type idx = 0;
                    if (!parseSeqIndex(seg, idx))
                    {
                        return ryml::NONE;
                    }
                    curr = tree.child(curr, idx);
                    if (curr == ryml::NONE)
                    {
                        return ryml::NONE;
                    }
                }
                else
                {
                    return ryml::NONE;
                }
                if (dot == std::string_view::npos)
                {
                    break;
                }
                pos = dot + 1;
            }
            return curr;
        }

        inline ryml::id_type findValidatedNode(const ryml::Tree& tree, std::string_view path)
        {
            validatePathSyntax(path);
            const ryml::id_type root_id = tree.root_id_maybe();
            return root_id != ryml::NONE ? findNodeFrom(tree, root_id, path) : ryml::NONE;
        }

        /* reconstruct dot-separated path lazily when formatting error messages */
        inline std::string formatNodePath(const ryml::Tree& tree, ryml::id_type id)
        {
            if (tree.empty() || id == ryml::NONE || tree.is_root(id))
            {
                return "<root>";
            }
            std::vector<std::string> parts;
            ryml::id_type curr = id;
            while (curr != ryml::NONE && !tree.is_root(curr)) // GCOVR_EXCL_BR_LINE
            {
                const ryml::id_type parent = tree.parent(curr);
                if (tree.has_key(curr))
                {
                    const std::string_view key = toStringView(tree.key(curr));
                    parts.emplace_back(key.data(), key.size());
                }
                else if (parent != ryml::NONE && tree.is_seq(parent)) // GCOVR_EXCL_BR_LINE
                {
                    parts.push_back(std::to_string(tree.child_pos(parent, curr)));
                }
                curr = parent;
            }
            if (parts.empty()) // GCOVR_EXCL_BR_LINE
            { // GCOVR_EXCL_START
                return "<root>";
            } // GCOVR_EXCL_STOP
            std::reverse(parts.begin(), parts.end());
            std::size_t total_len = parts.size() - 1U;
            for (const auto& part: parts)
            {
                total_len += part.size();
            }
            std::string path;
            path.reserve(total_len);
            for (std::size_t i = 0; i < parts.size(); ++i)
            {
                if (i > 0U)
                {
                    path.push_back('.');
                }
                path.append(parts[i]);
            }
            return path;
        }

        inline bool parseBoolScalar(std::string_view sv, bool& out) noexcept
        {
            if (sv == "true" || sv == "True" || sv == "TRUE")
            {
                out = true;
                return true;
            }
            if (sv == "false" || sv == "False" || sv == "FALSE")
            {
                out = false;
                return true;
            }
            return false;
        }

        template<typename IntT>
        inline bool parseIntScalar(std::string_view sv, IntT& out) noexcept
        {
            if (sv.empty())
            {
                return false;
            }

            /* handle optional leading '+' which YAML 1.2 allows and std::from_chars rejects */
            bool negative = false;
            std::size_t offset = 0;
            if (sv[0] == '+')
            {
                offset = 1;
            }
            else if (sv[0] == '-')
            {
                if constexpr (std::is_unsigned_v<IntT>)
                {
                    return false;
                }
                negative = true;
                offset = 1;
            }

            if (offset >= sv.size())
            {
                return false;
            }

            const std::string_view body = sv.substr(offset);
            int base = 10;
            std::size_t digits_offset = 0;
            if (body.size() > 2 && body[0] == '0' && (body[1] == 'x' || body[1] == 'X'))
            {
                base = 16;
                digits_offset = 2;
            }
            else if (body.size() > 2 && body[0] == '0' && (body[1] == 'o' || body[1] == 'O'))
            {
                base = 8;
                digits_offset = 2;
            }

            if (base == 10)
            {
                const std::string_view slice = negative ? sv : body;
                if (slice.empty() || (negative && slice.size() == 1)) // GCOVR_EXCL_BR_LINE
                { // GCOVR_EXCL_START
                    return false;
                } // GCOVR_EXCL_STOP
                const char first_digit = negative ? slice[1] : slice[0];
                if (first_digit < '0' || first_digit > '9')
                {
                    return false;
                }
                IntT parsed = 0;
                const auto [ptr, ec] =
                    std::from_chars(slice.data(), slice.data() + slice.size(), parsed, 10);
                if (ec != std::errc {} || ptr != slice.data() + slice.size())
                {
                    return false;
                }
                out = parsed;
                return true;
            }

            const std::string_view digits = body.substr(digits_offset);
            if (digits.empty()) // GCOVR_EXCL_BR_LINE
            { // GCOVR_EXCL_START
                return false;
            } // GCOVR_EXCL_STOP
            using UnsignedT = std::make_unsigned_t<IntT>;
            UnsignedT mag = 0;
            const auto [ptr, ec] =
                std::from_chars(digits.data(), digits.data() + digits.size(), mag, base);
            if (ec != std::errc {} || ptr != digits.data() + digits.size())
            {
                return false;
            }
            if constexpr (std::is_signed_v<IntT>)
            {
                const UnsignedT max_pos = static_cast<UnsignedT>(std::numeric_limits<IntT>::max());
                if (!negative)
                {
                    if (mag > max_pos)
                    {
                        return false;
                    }
                    out = static_cast<IntT>(mag);
                    return true;
                }
                const UnsignedT max_neg = max_pos + UnsignedT { 1 };
                if (mag > max_neg)
                {
                    return false;
                }
                if (mag == max_neg)
                {
                    out = std::numeric_limits<IntT>::min();
                    return true;
                }
                out = -static_cast<IntT>(mag);
                return true;
            }
            else
            {
                out = mag;
                return true;
            }
        }

        template<typename FloatT>
        inline bool parseFloatScalar(std::string_view sv, FloatT& out) noexcept
        {
            if (sv.empty())
            {
                return false;
            }
            if (sv == ".inf" || sv == ".Inf" || sv == ".INF" || sv == "+.inf" || sv == "+.Inf"
                || sv == "+.INF")
            {
                out = std::numeric_limits<FloatT>::infinity();
                return true;
            }
            if (sv == "-.inf" || sv == "-.Inf" || sv == "-.INF")
            {
                out = -std::numeric_limits<FloatT>::infinity();
                return true;
            }
            if (sv == ".nan" || sv == ".NaN" || sv == ".NAN")
            {
                out = std::numeric_limits<FloatT>::quiet_NaN();
                return true;
            }

            std::string_view slice = sv;
            if (slice[0] == '+')
            {
                slice.remove_prefix(1);
                if (slice.empty() || slice[0] == '+' || slice[0] == '-')
                {
                    return false;
                }
            }

            /* reject C++ hexfloat and bare inf/nan spellings outside YAML 1.2 */
            if (slice.size() >= 2 && slice[0] == '0' && (slice[1] == 'x' || slice[1] == 'X'))
            {
                return false;
            }
            if (slice.size() >= 3 && slice[0] == '-' && slice[1] == '0'
                && (slice[2] == 'x' || slice[2] == 'X'))
            {
                return false;
            }
            const char lead = (slice[0] == '-' && slice.size() > 1) ? slice[1] : slice[0];
            if ((lead < '0' || lead > '9') && lead != '.')
            {
                return false;
            }

            FloatT parsed = 0;
            const auto [ptr, ec] =
                std::from_chars(slice.data(), slice.data() + slice.size(), parsed);
            if (ec != std::errc {} || ptr != slice.data() + slice.size())
            {
                return false;
            }
            out = parsed;
            return true;
        }

        /* quote strings that YAML 1.2 would parse as null, bool, number, or block syntax */
        inline bool stringNeedsQuoting(std::string_view sv) noexcept
        {
            if (sv.empty())
            {
                return true;
            }
            if (sv.front() == ' ' || sv.back() == ' ' || sv.front() == '\t' || sv.back() == '\t'
                || sv.front() == '-' || sv.starts_with("..."))
            {
                return true;
            }
            if (sv == "~" || sv == "null" || sv == "Null" || sv == "NULL")
            {
                return true;
            }
            bool b = false;
            if (parseBoolScalar(sv, b))
            {
                return true;
            }
            std::int64_t i = 0;
            if (parseIntScalar(sv, i))
            {
                return true;
            }
            std::uint64_t u = 0;
            if (parseIntScalar(sv, u))
            {
                return true;
            }
            double d = 0.0;
            if (parseFloatScalar(sv, d))
            {
                return true;
            }
            for (const char ch: sv)
            {
                const auto uc = static_cast<unsigned char>(ch);
                if (uc < 0x20U || uc == 0x7FU || ch == ':' || ch == '#' || ch == '"' || ch == '\''
                    || ch == '[' || ch == ']' || ch == '{' || ch == '}' || ch == ',' || ch == '&'
                    || ch == '*' || ch == '!' || ch == '|' || ch == '>' || ch == '%' || ch == '@'
                    || ch == '`' || ch == '?' || ch == '\\')
                {
                    return true;
                }
            }
            return false;
        }

        inline void setMapKey(ryml::Tree& tree, ryml::id_type id, std::string_view key)
        {
            tree.set_key(id, copyToArena(tree, toCsubstr(key)));
            if (stringNeedsQuoting(key))
            {
                tree.set_key_style(id, ryml::KEY_DQUO);
            }
        }

        inline void resetNodeKind(
            ryml::Tree& tree,
            ryml::id_type id,
            ryml::type_bits clear_bits,
            ryml::type_bits add_kind,
            bool clear_val
        )
        {
            if (tree.is_container(id))
            {
                tree.remove_children(id);
            }
            if (ryml::NodeData* d = tree.get(id); d != nullptr) // GCOVR_EXCL_BR_LINE
            {
                d->m_type.rem(
                    static_cast<ryml::type_bits>(
                        clear_bits | ryml::VALNIL | ryml::CONTAINER_STYLE | ryml::VAL_STYLE
                    )
                );
                d->m_type.add(add_kind);
                if (clear_val)
                {
                    d->m_val.clear();
                }
            }
        }

        inline void prepareValNode(ryml::Tree& tree, ryml::id_type id)
        {
            resetNodeKind(
                tree,
                id,
                static_cast<ryml::type_bits>(ryml::MAP | ryml::SEQ),
                ryml::VAL,
                false
            );
        }

        inline void prepareMapNode(ryml::Tree& tree, ryml::id_type id)
        {
            resetNodeKind(
                tree,
                id,
                static_cast<ryml::type_bits>(ryml::SEQ | ryml::VAL),
                ryml::MAP,
                true
            );
        }

        inline void prepareSeqNode(ryml::Tree& tree, ryml::id_type id)
        {
            resetNodeKind(
                tree,
                id,
                static_cast<ryml::type_bits>(ryml::MAP | ryml::VAL),
                ryml::SEQ,
                true
            );
        }

        inline void setNullNode(ryml::Tree& tree, ryml::id_type id)
        {
            prepareValNode(tree, id);
            tree.set_val(id, copyToArena(tree, toCsubstr("~")));
            tree.set_val_style(id, ryml::VAL_PLAIN);
        }

        inline void
        probePathForWrite(const ryml::Tree& tree, ryml::id_type start, std::string_view path)
        {
            ryml::id_type probe = start;
            std::size_t pos = 0;
            while (pos < path.size()) // GCOVR_EXCL_BR_LINE
            {
                const std::size_t dot = path.find('.', pos);
                const bool is_last = (dot == std::string_view::npos);
                const std::size_t end = is_last ? path.size() : dot;
                const std::string_view seg = path.substr(pos, end - pos);

                if (!is_last)
                {
                    if (tree.is_map(probe))
                    {
                        const ryml::id_type next = tree.find_child(probe, toCsubstr(seg));
                        if (next == ryml::NONE)
                        {
                            return;
                        }
                        if (!tree.is_container(next))
                        {
                            throw std::runtime_error(
                                "YAML intermediate node '" + std::string(seg) + "' along '"
                                + std::string(path) + "' is not a container"
                            );
                        }
                        probe = next;
                    }
                    else if (tree.is_seq(probe)) // GCOVR_EXCL_BR_LINE
                    {
                        const ryml::id_type next = resolveSeqChildOrThrow(tree, probe, seg, path);
                        if (!tree.is_container(next))
                        {
                            throw std::runtime_error(
                                "YAML intermediate sequence element '" + std::string(seg)
                                + "' along '" + std::string(path) + "' is not a container"
                            );
                        }
                        probe = next;
                    }
                    else // GCOVR_EXCL_START
                    {
                        throw std::runtime_error(
                            "YAML intermediate node '" + std::string(seg) + "' along '"
                            + std::string(path) + "' is not a container"
                        );
                    } // GCOVR_EXCL_STOP
                    pos = dot + 1;
                }
                else
                {
                    if (tree.is_seq(probe))
                    {
                        (void)resolveSeqChildOrThrow(tree, probe, seg, path);
                    }
                    return;
                }
            }
        }

        inline ryml::id_type
        resolveOrCreateLeaf(ryml::Tree& tree, ryml::id_type start, std::string_view path)
        {
            ryml::id_type curr = start;
            std::size_t pos = 0;
            while (pos < path.size()) // GCOVR_EXCL_BR_LINE
            {
                const std::size_t dot = path.find('.', pos);
                const bool is_last = (dot == std::string_view::npos);
                const std::size_t end = is_last ? path.size() : dot;
                const std::string_view seg = path.substr(pos, end - pos);

                if (!is_last)
                {
                    if (tree.is_map(curr))
                    {
                        ryml::id_type next = tree.find_child(curr, toCsubstr(seg));
                        if (next == ryml::NONE)
                        {
                            next = tree.append_child(curr);
                            setMapKey(tree, next, seg);
                            tree.set_map(next);
                        }
                        curr = next;
                    }
                    else
                    {
                        ryml::id_type idx = 0;
                        (void)parseSeqIndex(seg, idx);
                        curr = tree.child(curr, idx);
                    }
                    pos = dot + 1;
                }
                else
                {
                    if (tree.is_map(curr))
                    {
                        ryml::id_type target = tree.find_child(curr, toCsubstr(seg));
                        if (target == ryml::NONE)
                        {
                            target = tree.append_child(curr);
                            setMapKey(tree, target, seg);
                        }
                        return target;
                    }
                    ryml::id_type idx = 0;
                    (void)parseSeqIndex(seg, idx);
                    return tree.child(curr, idx);
                }
            }
            return curr; // GCOVR_EXCL_LINE
        }

        template<typename T>
        inline T decodeNode(const ryml::Tree& tree, ryml::id_type id)
        {
            if constexpr (is_std_optional_v<T>)
            {
                using InnerT = typename T::value_type;
                if (isNullNode(tree, id))
                {
                    return std::nullopt;
                }
                return decodeNode<InnerT>(tree, id);
            }
            else if constexpr (std::is_same_v<T, bool>)
            {
                if (!isUnquotedScalar(tree, id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + formatNodePath(tree, id) + "': expected bool"
                    );
                }
                bool out = false;
                if (!parseBoolScalar(toStringView(tree.val(id)), out))
                {
                    throw std::runtime_error(
                        "YAML invalid bool value at '" + formatNodePath(tree, id) + "': '"
                        + std::string(toStringView(tree.val(id))) + "'"
                    );
                }
                return out;
            }
            else if constexpr (is_yaml_int_v<T>)
            {
                if (!isUnquotedScalar(tree, id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + formatNodePath(tree, id) + "': expected integer"
                    );
                }
                T out = 0;
                if (!parseIntScalar(toStringView(tree.val(id)), out))
                {
                    throw std::runtime_error(
                        "YAML invalid integer value at '" + formatNodePath(tree, id) + "': '"
                        + std::string(toStringView(tree.val(id))) + "'"
                    );
                }
                return out;
            }
            else if constexpr (is_yaml_float_v<T>)
            {
                if (!isUnquotedScalar(tree, id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + formatNodePath(tree, id)
                        + "': expected floating-point number"
                    );
                }
                T out = 0;
                if (!parseFloatScalar(toStringView(tree.val(id)), out))
                {
                    throw std::runtime_error(
                        "YAML invalid floating-point value at '" + formatNodePath(tree, id) + "': '"
                        + std::string(toStringView(tree.val(id))) + "'"
                    );
                }
                return out;
            }
            else if constexpr (std::is_same_v<T, std::string>)
            {
                if (tree.is_container(id) || !tree.has_val(id) || tree.val_is_null(id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + formatNodePath(tree, id) + "': expected string"
                    );
                }
                const std::string_view sv = toStringView(tree.val(id));
                return std::string(sv.data(), sv.size());
            }
            else if constexpr (is_std_vector_v<T>)
            {
                using ElemT = typename T::value_type;
                if (!tree.is_seq(id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + formatNodePath(tree, id)
                        + "': expected sequence"
                    );
                }
                T out;
                out.reserve(static_cast<std::size_t>(tree.num_children(id)));
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch))
                {
                    out.push_back(decodeNode<ElemT>(tree, ch));
                }
                return out;
            }
            else if constexpr (is_std_array_v<T>)
            {
                using ElemT = typename T::value_type;
                constexpr std::size_t kExpected = std::tuple_size_v<T>;
                if (!tree.is_seq(id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + formatNodePath(tree, id)
                        + "': expected sequence"
                    );
                }
                const std::size_t count = static_cast<std::size_t>(tree.num_children(id));
                if (count != kExpected)
                {
                    throw std::runtime_error(
                        "YAML sequence length mismatch at '" + formatNodePath(tree, id)
                        + "': expected " + std::to_string(kExpected) + ", got "
                        + std::to_string(count)
                    );
                }
                T out {};
                std::size_t idx = 0;
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch), ++idx)
                {
                    out[idx] = decodeNode<ElemT>(tree, ch);
                }
                return out;
            }
            else
            {
                static_assert(
                    always_false_v<T>,
                    "Unsupported YAML target type for YAMLConfig::get<T>"
                );
            }
        }

        template<typename T>
        inline void encodeNode(ryml::Tree& tree, ryml::id_type id, const T& value)
        {
            using DecayedT = std::decay_t<T>;

            if constexpr (std::is_same_v<DecayedT, std::nullopt_t>)
            {
                (void)value;
                setNullNode(tree, id);
            }
            else if constexpr (is_std_optional_v<DecayedT>)
            {
                if (!value.has_value())
                {
                    setNullNode(tree, id);
                }
                else
                {
                    encodeNode(tree, id, *value);
                }
            }
            else if constexpr (std::is_same_v<DecayedT, bool>)
            {
                prepareValNode(tree, id);
                tree.set_val(id, copyToArena(tree, toCsubstr(value ? "true" : "false")));
                tree.set_val_style(id, ryml::VAL_PLAIN);
            }
            else if constexpr (is_yaml_int_v<DecayedT>)
            {
                prepareValNode(tree, id);
                char buf[64];
                const auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf), value, 10);
                if (ec != std::errc {}) // GCOVR_EXCL_BR_LINE
                { // GCOVR_EXCL_START
                    throw std::runtime_error("failed to format integer scalar");
                } // GCOVR_EXCL_STOP
                tree.set_val(
                    id,
                    copyToArena(tree, ryml::csubstr(buf, static_cast<std::size_t>(ptr - buf)))
                );
                tree.set_val_style(id, ryml::VAL_PLAIN);
            }
            else if constexpr (is_yaml_float_v<DecayedT>)
            {
                prepareValNode(tree, id);
                if (std::isnan(value))
                {
                    tree.set_val(id, copyToArena(tree, toCsubstr(".nan")));
                }
                else if (std::isinf(value))
                {
                    const std::string_view text = (value < DecayedT { 0 }) ? "-.inf" : ".inf";
                    tree.set_val(id, copyToArena(tree, toCsubstr(text)));
                }
                else
                {
                    char buf[64];
                    const auto [ptr, ec] = std::to_chars(buf, buf + sizeof(buf), value);
                    if (ec != std::errc {}) // GCOVR_EXCL_BR_LINE
                    { // GCOVR_EXCL_START
                        throw std::runtime_error("failed to format floating-point scalar");
                    } // GCOVR_EXCL_STOP
                    tree.set_val(
                        id,
                        copyToArena(tree, ryml::csubstr(buf, static_cast<std::size_t>(ptr - buf)))
                    );
                }
                tree.set_val_style(id, ryml::VAL_PLAIN);
            }
            else if constexpr (is_yaml_string_write_v<T>)
            {
                const std::string_view sv = extractStringView(value);
                prepareValNode(tree, id);
                tree.set_val(id, copyToArena(tree, toCsubstr(sv)));
                tree.set_val_style(id, stringNeedsQuoting(sv) ? ryml::VAL_DQUO : ryml::VAL_PLAIN);
            }
            else if constexpr (is_std_vector_v<DecayedT> || is_std_array_v<DecayedT>)
            {
                prepareSeqNode(tree, id);
                for (const auto& elem: value)
                {
                    const ryml::id_type ch = tree.append_child(id);
                    encodeNode(tree, ch, elem);
                }
            }
            else
            {
                static_assert(
                    always_false_v<DecayedT>,
                    "Unsupported YAML value type for YAMLConfig::set<T>"
                );
            }
        }

        inline void cloneSubtree(
            const ryml::Tree& src,
            ryml::id_type src_id,
            ryml::Tree& dst,
            ryml::id_type dst_id
        )
        {
            if (src.is_map(src_id))
            {
                prepareMapNode(dst, dst_id);
                for (ryml::id_type ch = src.first_child(src_id); ch != ryml::NONE;
                     ch = src.next_sibling(ch))
                {
                    const ryml::id_type dst_ch = dst.append_child(dst_id);
                    dst.set_key(dst_ch, copyToArena(dst, src.key(ch)));
                    const ryml::NodeType key_style = src.type(ch) & ryml::KEY_STYLE;
                    if (key_style != ryml::NOTYPE)
                    {
                        dst.set_key_style(dst_ch, key_style);
                    }
                    cloneSubtree(src, ch, dst, dst_ch);
                }
                return;
            }
            if (src.is_seq(src_id))
            {
                prepareSeqNode(dst, dst_id);
                for (ryml::id_type ch = src.first_child(src_id); ch != ryml::NONE;
                     ch = src.next_sibling(ch))
                {
                    const ryml::id_type dst_ch = dst.append_child(dst_id);
                    cloneSubtree(src, ch, dst, dst_ch);
                }
                return;
            }
            if (src.has_val(src_id))
            {
                prepareValNode(dst, dst_id);
                if (src.val_is_null(src_id))
                {
                    if (src.val(src_id).empty())
                    {
                        dst.set_val(dst_id, ryml::csubstr {}, ryml::VALNIL);
                    }
                    else
                    {
                        dst.set_val(dst_id, copyToArena(dst, src.val(src_id)));
                    }
                    dst.set_val_style(dst_id, ryml::VAL_PLAIN);
                }
                else
                {
                    dst.set_val(dst_id, copyToArena(dst, src.val(src_id)));
                    const ryml::NodeType val_style = src.type(src_id) & ryml::VAL_STYLE;
                    dst.set_val_style(
                        dst_id,
                        val_style != ryml::NOTYPE ? val_style : ryml::VAL_PLAIN
                    );
                }
            }
        }

        inline std::size_t
        measureSubtreeLiveBytes(const ryml::Tree& tree, ryml::id_type id) noexcept
        {
            std::size_t total = 0;
            if (tree.has_key(id))
            {
                total += tree.key(id).len;
            }
            if (tree.is_container(id))
            {
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch))
                {
                    total += measureSubtreeLiveBytes(tree, ch);
                }
            }
            else if (tree.has_val(id))
            {
                total += tree.val(id).len;
            }
            return total;
        }

        inline bool writeAllFd(int fd, const char* data, std::size_t len) noexcept
        {
            std::size_t written = 0;
            while (written < len)
            {
                const ssize_t rc = ::write(fd, data + written, len - written);
                if (rc < 0) // GCOVR_EXCL_BR_LINE
                { // GCOVR_EXCL_START
                    if (errno == EINTR)
                    {
                        continue;
                    }
                    return false;
                } // GCOVR_EXCL_STOP
                if (rc == 0) // GCOVR_EXCL_BR_LINE
                { // GCOVR_EXCL_START
                    errno = EIO;
                    return false;
                } // GCOVR_EXCL_STOP
                written += static_cast<std::size_t>(rc);
            }
            return true;
        }

        inline bool fsyncFd(int fd) noexcept
        {
            while (::fsync(fd) != 0) // GCOVR_EXCL_BR_LINE
            { // GCOVR_EXCL_START
                if (errno == EINTR)
                {
                    continue;
                }
                return false;
            } // GCOVR_EXCL_STOP
            return true;
        }
        } // namespace yaml_parser
    } // namespace details

    inline ryml::Callbacks YAMLConfig::makeCallbacks() noexcept
    {
        ryml::Callbacks cb;
        cb.set_error_basic(&details::yaml_parser::onRymlErrorBasic);
        cb.set_error_parse(&details::yaml_parser::onRymlErrorParse);
        cb.set_error_visit(&details::yaml_parser::onRymlErrorVisit);
        return cb;
    }

    inline YAMLConfig::YAMLConfig(): tree_(details::yaml_parser::makeEmptyMapTree(makeCallbacks())) {}

    inline YAMLConfig::YAMLConfig(ryml::Tree&& tree, std::filesystem::path file_path) noexcept:
        tree_(std::move(tree)),
        file_path_(std::move(file_path))
    {}

    inline void YAMLConfig::ensureRootMap()
    {
        if (tree_.empty())
        {
            tree_ = details::yaml_parser::makeEmptyMapTree(makeCallbacks());
        }
    }

    inline void YAMLConfig::compactTree()
    {
        if (tree_.empty() || !tree_.has_children(tree_.root_id()))
        {
            tree_ = details::yaml_parser::makeEmptyMapTree(makeCallbacks());
            return;
        }
        const std::size_t live_bytes = details::yaml_parser::measureSubtreeLiveBytes(tree_, tree_.root_id());
        ryml::Tree compacted(makeCallbacks());
        compacted.reserve(tree_.size());
        if (live_bytes > 0U) // GCOVR_EXCL_BR_LINE
        {
            compacted.reserve_arena(live_bytes);
        }
        compacted.rootref().set_map();
        details::yaml_parser::cloneSubtree(tree_, tree_.root_id(), compacted, compacted.root_id());
        tree_ = std::move(compacted);
    }

    inline void YAMLConfig::maybeAutoCompact()
    {
        const std::size_t used = tree_.arena_size();
        if (used < details::yaml_parser::kAutoCompactMinArenaBytes || tree_.empty()) // GCOVR_EXCL_BR_LINE
        {
            return;
        }
        const std::size_t live = details::yaml_parser::measureSubtreeLiveBytes(tree_, tree_.root_id());
        if (live == 0U || (used / details::yaml_parser::kAutoCompactGrowthFactor) > live)
        {
            compactTree();
        }
    }

    inline std::string YAMLConfig::readFileBytes(const std::filesystem::path& file_path)
    {
        std::error_code ec;
        if (std::filesystem::is_directory(file_path, ec))
        {
            throw std::runtime_error(
                "YAML path is a directory, not a regular file: " + file_path.string()
            );
        }
        std::ifstream ifs(file_path, std::ios::in | std::ios::binary);
        if (!ifs.is_open())
        {
            throw std::runtime_error("failed to open YAML file: " + file_path.string());
        }
        std::string content(
            (std::istreambuf_iterator<char>(ifs)),
            std::istreambuf_iterator<char>()
        );
        if (ifs.bad()) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            throw std::runtime_error("failed to read YAML file: " + file_path.string());
        } // GCOVR_EXCL_STOP
        return content;
    }

    inline ryml::Tree
    YAMLConfig::parseTree(std::string_view yaml_text, std::string_view source_name)
    {
        const ryml::Callbacks cb = makeCallbacks();
        ryml::Tree tree(cb);
        ryml::EventHandlerTree evt_handler(cb);
        ryml::Parser parser(&evt_handler, ryml::ParserOptions().locations(true));
        ryml::parse_in_arena(
            &parser,
            details::yaml_parser::toCsubstr(source_name),
            details::yaml_parser::toCsubstr(yaml_text),
            &tree
        );

        if (tree.empty())
        {
            tree.rootref().set_map();
            return tree;
        }

        /* expand anchors and aliases before any lookup or emission */
        tree.resolve();

        const ryml::id_type root = tree.root_id();
        if (tree.is_stream(root))
        {
            const ryml::id_type num_docs = tree.num_children(root);
            if (num_docs == 0)
            {
                return details::yaml_parser::makeEmptyMapTree(cb);
            }
            if (num_docs > 1)
            {
                throw std::runtime_error(
                    "multi-document YAML streams are not supported: " + std::string(source_name)
                );
            }
            const ryml::id_type doc = tree.first_child(root);
            if (tree.is_map(doc))
            {
                ryml::Tree unwrapped = details::yaml_parser::makeEmptyMapTree(cb);
                details::yaml_parser::cloneSubtree(tree, doc, unwrapped, unwrapped.root_id());
                return unwrapped;
            }
            if (details::yaml_parser::isEmptyDocumentNode(tree, doc))
            {
                return details::yaml_parser::makeEmptyMapTree(cb);
            }
            throw std::runtime_error(
                "YAML root node must be a mapping: " + std::string(source_name)
            );
        }

        if (tree.is_map(root))
        {
            return tree;
        }
        if (details::yaml_parser::isEmptyDocumentNode(tree, root))
        {
            return details::yaml_parser::makeEmptyMapTree(cb);
        }

        throw std::runtime_error("YAML root node must be a mapping: " + std::string(source_name));
    }

    inline YAMLConfig YAMLConfig::fromFile(const std::filesystem::path& file_path)
    {
        const std::string bytes = readFileBytes(file_path);
        ryml::Tree tree = parseTree(bytes, file_path.string());
        return YAMLConfig(std::move(tree), file_path);
    }

    inline YAMLConfig YAMLConfig::fromString(std::string_view yaml_text)
    {
        ryml::Tree tree = parseTree(yaml_text, "<memory>");
        return YAMLConfig(std::move(tree), std::filesystem::path {});
    }

    inline ryml::ConstNodeRef YAMLConfig::getRoot() const noexcept
    {
        const ryml::id_type id = tree_.root_id_maybe();
        return id != ryml::NONE ? ryml::ConstNodeRef(&tree_, id) : ryml::ConstNodeRef {};
    }

    inline bool YAMLConfig::has(std::string_view path) const
    {
        return details::yaml_parser::findValidatedNode(tree_, path) != ryml::NONE;
    }

    inline bool YAMLConfig::isNull(std::string_view path) const
    {
        const ryml::id_type id = details::yaml_parser::findValidatedNode(tree_, path);
        return id != ryml::NONE && details::yaml_parser::isNullNode(tree_, id);
    }

    inline bool YAMLConfig::empty() const noexcept
    {
        return tree_.empty() || !tree_.has_children(tree_.root_id());
    }

    inline const std::filesystem::path& YAMLConfig::getFilePath() const noexcept
    {
        return file_path_;
    }

    inline std::vector<std::string> YAMLConfig::getKeys(std::string_view path) const
    {
        if (!path.empty())
        {
            details::yaml_parser::validatePathSyntax(path);
        }
        const ryml::id_type root_id = tree_.root_id_maybe();
        if (root_id == ryml::NONE)
        {
            if (path.empty())
            {
                return {};
            }
            throw std::out_of_range("YAML path not found: " + std::string(path));
        }

        const ryml::id_type target =
            path.empty() ? root_id : details::yaml_parser::findNodeFrom(tree_, root_id, path);
        if (target == ryml::NONE)
        {
            throw std::out_of_range("YAML path not found: " + std::string(path));
        }
        if (!tree_.is_map(target))
        {
            throw std::runtime_error(
                "YAML node at '" + details::yaml_parser::formatNodePath(tree_, target) + "' is not a mapping"
            );
        }

        std::vector<std::string> result;
        result.reserve(static_cast<std::size_t>(tree_.num_children(target)));
        for (ryml::id_type ch = tree_.first_child(target); ch != ryml::NONE;
             ch = tree_.next_sibling(ch))
        {
            const std::string_view key = details::yaml_parser::toStringView(tree_.key(ch));
            result.emplace_back(key.data(), key.size());
        }
        return result;
    }

    template<typename T>
    inline T YAMLConfig::get(std::string_view path) const
    {
        const ryml::id_type target = details::yaml_parser::findValidatedNode(tree_, path);
        if (target == ryml::NONE)
        {
            throw std::out_of_range("YAML key not found: " + std::string(path));
        }
        return details::yaml_parser::decodeNode<T>(tree_, target);
    }

    template<typename T>
    inline T YAMLConfig::get(std::string_view path, const T& default_val) const
    {
        const ryml::id_type target = details::yaml_parser::findValidatedNode(tree_, path);
        if (target == ryml::NONE)
        {
            return default_val;
        }
        return details::yaml_parser::decodeNode<T>(tree_, target);
    }

    template<typename T>
    inline void YAMLConfig::set(std::string_view path, const T& value)
    {
        details::yaml_parser::validatePathSyntax(path);
        details::yaml_parser::validateWritableValue(value);
        ensureRootMap();
        details::yaml_parser::probePathForWrite(tree_, tree_.root_id(), path);

        const ryml::id_type target = details::yaml_parser::resolveOrCreateLeaf(tree_, tree_.root_id(), path);
        details::yaml_parser::encodeNode(tree_, target, value);
        maybeAutoCompact();
    }

    inline bool YAMLConfig::erase(std::string_view path)
    {
        const ryml::id_type id = details::yaml_parser::findValidatedNode(tree_, path);
        if (id == ryml::NONE || tree_.is_root(id)) // GCOVR_EXCL_BR_LINE
        {
            return false;
        }
        tree_.remove(id);
        maybeAutoCompact();
        return true;
    }

    inline void YAMLConfig::clear()
    {
        tree_ = details::yaml_parser::makeEmptyMapTree(makeCallbacks());
    }

    inline void YAMLConfig::save() const
    {
        if (file_path_.empty())
        {
            throw std::runtime_error("cannot save YAMLConfig without a bound file path");
        }
        save(file_path_);
    }

    inline void YAMLConfig::save(const std::filesystem::path& file_path) const
    {
        if (file_path.empty())
        {
            throw std::invalid_argument("YAML save target path must not be empty");
        }
        const std::filesystem::path filename = file_path.filename();
        if (filename.empty() || filename == "." || filename == "..")
        {
            throw std::invalid_argument(
                "YAML save target path must include a file name: " + file_path.string()
            );
        }
        std::error_code ec;
        if (std::filesystem::is_directory(file_path, ec))
        {
            throw std::runtime_error("cannot save YAML to directory path: " + file_path.string());
        }

        const std::string payload = toString();

        const std::filesystem::path parent =
            file_path.has_parent_path() ? file_path.parent_path() : std::filesystem::path(".");
        static std::atomic<std::uint64_t> tmp_seq { 0 };
        const std::string tmp_name = "." + filename.string() + ".tmp."
            + std::to_string(static_cast<long>(::getpid())) + "."
            + std::to_string(tmp_seq.fetch_add(1, std::memory_order_relaxed));
        const std::filesystem::path tmp_path = parent / tmp_name;

        const int fd = ::open(tmp_path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
        if (fd < 0)
        {
            throw std::runtime_error(
                "failed to create temporary YAML file '" + tmp_path.string()
                + "': " + std::strerror(errno)
            );
        }

        // GCOVR_EXCL_START
        auto fail_temp = [&](const char* action, const std::filesystem::path& target, int open_fd) {
            const int err = errno;
            if (open_fd >= 0)
            {
                ::close(open_fd);
            }
            ::unlink(tmp_path.c_str());
            throw std::runtime_error(
                std::string("failed to ") + action + " '" + target.string()
                + "': " + std::strerror(err)
            );
        };
        // GCOVR_EXCL_STOP

        if (!details::yaml_parser::writeAllFd(fd, payload.data(), payload.size())) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            fail_temp("write temporary YAML file", tmp_path, fd);
        } // GCOVR_EXCL_STOP
        if (!details::yaml_parser::fsyncFd(fd)) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            fail_temp("fsync temporary YAML file", tmp_path, fd);
        } // GCOVR_EXCL_STOP
        if (::close(fd) != 0) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            fail_temp("close temporary YAML file", tmp_path, -1);
        } // GCOVR_EXCL_STOP
        if (::rename(tmp_path.c_str(), file_path.c_str()) != 0) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            fail_temp("atomically replace YAML file", file_path, -1);
        } // GCOVR_EXCL_STOP

        const int dir_fd = ::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (dir_fd < 0) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            throw std::runtime_error(
                "failed to open parent directory '" + parent.string()
                + "' for fsync: " + std::strerror(errno)
            );
        } // GCOVR_EXCL_STOP
        if (!details::yaml_parser::fsyncFd(dir_fd)) // GCOVR_EXCL_BR_LINE
        { // GCOVR_EXCL_START
            const int err = errno;
            ::close(dir_fd);
            if (err != EINVAL && err != EBADF && err != EROFS)
            {
                throw std::runtime_error(
                    "failed to fsync parent directory '" + parent.string()
                    + "': " + std::strerror(err)
                );
            }
        } // GCOVR_EXCL_STOP
        else
        {
            ::close(dir_fd);
        }
    }

    inline std::string YAMLConfig::toString() const
    {
        if (tree_.empty() || !tree_.has_children(tree_.root_id()))
        {
            return "{}\n";
        }
        return ryml::emitrs_yaml<std::string>(tree_);
    }

} // namespace utils
} // namespace mar

#endif //! IMPL__UTILS__YAML_PARSER_IMPL_HPP
