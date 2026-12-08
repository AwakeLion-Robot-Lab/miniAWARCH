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

// POSIX library
#include <fcntl.h>

// C++ standard library
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <mutex>
#include <stdexcept>
#include <type_traits>

// Third-party libraries
#include <c4/yml/std/string.hpp>

// miniAWARCH headers
#include "miniawarch/utils/yaml_parser.hpp"

/***
 * @brief miniAWARCH, a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief miniawarch utilities
 */
namespace utils {
    namespace details {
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

        /* excludes bool and char types while retaining signed/unsigned char (int8_t/uint8_t) */
        template<typename T>
        inline constexpr bool is_yaml_int_v =
            std::is_integral_v<T> && !std::is_same_v<T, bool> && !std::is_same_v<T, char>
            && !std::is_same_v<T, wchar_t> && !std::is_same_v<T, char8_t>
            && !std::is_same_v<T, char16_t> && !std::is_same_v<T, char32_t>;

        template<typename T>
        inline constexpr bool is_yaml_string_write_v = std::is_same_v<std::decay_t<T>, std::string>
            || std::is_same_v<std::decay_t<T>, std::string_view>
            || std::is_same_v<std::decay_t<T>, const char*>
            || std::is_same_v<std::decay_t<T>, char*>;

        template<typename T>
        inline constexpr bool is_yaml_readable_v = std::is_same_v<T, bool> || is_yaml_int_v<T>
            || std::is_floating_point_v<T> || std::is_same_v<T, std::string>
            || is_std_vector_v<T> || is_std_array_v<T>;

        template<typename T>
        inline constexpr bool is_yaml_writable_v = std::is_same_v<std::decay_t<T>, bool>
            || is_yaml_int_v<std::decay_t<T>> || std::is_floating_point_v<std::decay_t<T>>
            || is_yaml_string_write_v<T> || is_std_vector_v<std::decay_t<T>>
            || is_std_array_v<std::decay_t<T>>;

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

        [[noreturn]] inline void onRymlErrorParse(
            ryml::csubstr msg,
            const ryml::ErrorDataParse& errdata,
            void* /*user_data*/
        )
        {
            std::string text = "YAML parse error";
            const std::string_view name = toStringView(errdata.ymlloc.name);
            if (!name.empty())
            {
                text.append(" in '");
                text.append(name);
                text.push_back('\'');
            }
            if (errdata.ymlloc.line > 0)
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

        inline std::vector<std::string_view> splitPath(std::string_view path)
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

            std::vector<std::string_view> segments;
            std::size_t start = 0;
            while (start < path.size())
            {
                const std::size_t dot = path.find('.', start);
                const std::size_t end = (dot == std::string_view::npos) ? path.size() : dot;
                if (end == start)
                {
                    throw std::invalid_argument(
                        "YAML path contains empty segment: " + std::string(path)
                    );
                }
                segments.push_back(path.substr(start, end - start));
                if (dot == std::string_view::npos)
                {
                    break;
                }
                start = dot + 1;
            }
            return segments;
        }

        inline bool parseSeqIndex(std::string_view segment, std::size_t& out) noexcept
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
            if (ec != std::errc {} || ptr != segment.data() + segment.size())
            {
                return false;
            }
            out = value;
            return true;
        }

        inline ryml::id_type resolveSeqChildOrThrow(
            const ryml::Tree& tree,
            ryml::id_type parent,
            std::string_view seg,
            std::string_view full_path
        )
        {
            std::size_t idx = 0;
            if (!parseSeqIndex(seg, idx))
            {
                throw std::runtime_error(
                    "YAML sequence requires integer index, got '" + std::string(seg) + "' along '"
                    + std::string(full_path) + "'"
                );
            }
            const ryml::id_type child = tree.child(parent, static_cast<ryml::id_type>(idx));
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
        findNode(const ryml::Tree& tree, const std::vector<std::string_view>& segments) noexcept
        {
            if (tree.empty())
            {
                return ryml::NONE;
            }
            ryml::id_type curr = tree.root_id();
            for (const std::string_view seg: segments)
            {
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
                    std::size_t idx = 0;
                    if (!parseSeqIndex(seg, idx))
                    {
                        return ryml::NONE;
                    }
                    curr = tree.child(curr, static_cast<ryml::id_type>(idx));
                    if (curr == ryml::NONE)
                    {
                        return ryml::NONE;
                    }
                }
                else
                {
                    return ryml::NONE;
                }
            }
            return curr;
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

            /* handle optional leading '+' which YAML 1.2 allows but std::from_chars rejects */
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
                if (slice.empty() || (negative && slice.size() == 1))
                {
                    return false;
                }
                /* reject leading '+'/'-' followed by another sign */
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

            /* hex / octal parsing */
            const std::string_view digits = body.substr(digits_offset);
            if (digits.empty())
            {
                return false;
            }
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

            /* strip leading '+' which YAML 1.2 allows but std::from_chars rejects */
            std::string_view slice = sv;
            if (slice[0] == '+')
            {
                slice.remove_prefix(1);
                if (slice.empty() || slice[0] == '+' || slice[0] == '-')
                {
                    return false;
                }
            }

            /* reject non-YAML C++ hexfloat and bare inf/nan forms */
            if (slice.size() >= 2 && (slice[0] == '0' && (slice[1] == 'x' || slice[1] == 'X')))
            {
                return false;
            }
            if (slice.size() >= 3
                && (slice[0] == '-' && slice[1] == '0' && (slice[2] == 'x' || slice[2] == 'X')))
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

        /* quote strings that YAML 1.2 would otherwise parse as null, bool, number, or syntax */
        inline bool stringNeedsQuoting(std::string_view sv) noexcept
        {
            if (sv.empty())
            {
                return true;
            }
            if (sv.front() == ' ' || sv.back() == ' ' || sv.front() == '\t' || sv.back() == '\t')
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
            double d = 0.0;
            if (parseFloatScalar(sv, d))
            {
                return true;
            }
            for (const char ch: sv)
            {
                if (static_cast<unsigned char>(ch) < 0x20 || ch == ':' || ch == '#' || ch == '"'
                    || ch == '\'' || ch == '[' || ch == ']' || ch == '{' || ch == '}' || ch == ','
                    || ch == '&' || ch == '*' || ch == '!' || ch == '|' || ch == '>' || ch == '%'
                    || ch == '@' || ch == '`' || ch == '?' || ch == '\\')
                {
                    return true;
                }
            }
            return false;
        }

        template<typename T>
        inline T decodeNode(const ryml::Tree& tree, ryml::id_type id, std::string_view path)
        {
            static_assert(
                is_yaml_readable_v<T>,
                "Unsupported YAML target type for YamlConfig::get<T>"
            );

            if constexpr (std::is_same_v<T, bool>)
            {
                if (!isUnquotedScalar(tree, id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + std::string(path) + "': expected bool"
                    );
                }
                bool out = false;
                if (!parseBoolScalar(toStringView(tree.val(id)), out))
                {
                    throw std::runtime_error(
                        "YAML invalid bool value at '" + std::string(path) + "': '"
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
                        "YAML type mismatch at '" + std::string(path) + "': expected integer"
                    );
                }
                T out = 0;
                if (!parseIntScalar(toStringView(tree.val(id)), out))
                {
                    throw std::runtime_error(
                        "YAML invalid integer value at '" + std::string(path) + "': '"
                        + std::string(toStringView(tree.val(id))) + "'"
                    );
                }
                return out;
            }
            else if constexpr (std::is_floating_point_v<T>)
            {
                if (!isUnquotedScalar(tree, id))
                {
                    throw std::runtime_error(
                        "YAML type mismatch at '" + std::string(path)
                        + "': expected floating-point number"
                    );
                }
                T out = 0;
                if (!parseFloatScalar(toStringView(tree.val(id)), out))
                {
                    throw std::runtime_error(
                        "YAML invalid floating-point value at '" + std::string(path) + "': '"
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
                        "YAML type mismatch at '" + std::string(path) + "': expected string"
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
                        "YAML type mismatch at '" + std::string(path) + "': expected sequence"
                    );
                }
                T out;
                out.reserve(static_cast<std::size_t>(tree.num_children(id)));
                std::size_t idx = 0;
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch), ++idx)
                {
                    out.push_back(
                        decodeNode<ElemT>(tree, ch, std::string(path) + "." + std::to_string(idx))
                    );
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
                        "YAML type mismatch at '" + std::string(path) + "': expected sequence"
                    );
                }
                const std::size_t count = static_cast<std::size_t>(tree.num_children(id));
                if (count != kExpected)
                {
                    throw std::runtime_error(
                        "YAML sequence length mismatch at '" + std::string(path) + "': expected "
                        + std::to_string(kExpected) + ", got " + std::to_string(count)
                    );
                }
                T out {};
                std::size_t idx = 0;
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch), ++idx)
                {
                    out[idx] =
                        decodeNode<ElemT>(tree, ch, std::string(path) + "." + std::to_string(idx));
                }
                return out;
            }
        }

        inline void prepareValNode(ryml::Tree& tree, ryml::id_type id)
        {
            if (tree.is_container(id))
            {
                tree.change_type(id, ryml::VAL);
            }
            else if (!tree.has_val(id))
            {
                tree.set_val(id, ryml::csubstr {});
            }
        }

        inline void prepareSeqNode(ryml::Tree& tree, ryml::id_type id)
        {
            if (tree.is_seq(id))
            {
                tree.remove_children(id);
            }
            else if (tree.has_val(id) || tree.is_map(id))
            {
                tree.change_type(id, ryml::SEQ);
            }
            else
            {
                tree.set_seq(id);
            }
        }

        template<typename T>
        inline void encodeNode(ryml::Tree& tree, ryml::id_type id, const T& value)
        {
            using DecayedT = std::decay_t<T>;
            static_assert(
                is_yaml_writable_v<T>,
                "Unsupported YAML value type for YamlConfig::set<T>"
            );

            if constexpr (std::is_same_v<DecayedT, bool>)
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
                if (ec != std::errc {})
                {
                    throw std::runtime_error("failed to format integer scalar");
                }
                tree.set_val(
                    id,
                    copyToArena(tree, ryml::csubstr(buf, static_cast<std::size_t>(ptr - buf)))
                );
                tree.set_val_style(id, ryml::VAL_PLAIN);
            }
            else if constexpr (std::is_floating_point_v<DecayedT>)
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
                    if (ec != std::errc {})
                    {
                        throw std::runtime_error("failed to format floating-point scalar");
                    }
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
        }

        template<typename T>
        inline bool valuesEqual(const T& lhs, const T& rhs) noexcept
        {
            if constexpr (std::is_floating_point_v<T>)
            {
                if (std::isnan(lhs) && std::isnan(rhs))
                {
                    return true;
                }
                return lhs == rhs;
            }
            else if constexpr (is_std_vector_v<T> || is_std_array_v<T>)
            {
                if (lhs.size() != rhs.size())
                {
                    return false;
                }
                for (std::size_t i = 0; i < lhs.size(); ++i)
                {
                    if (!valuesEqual(lhs[i], rhs[i]))
                    {
                        return false;
                    }
                }
                return true;
            }
            else
            {
                return lhs == rhs;
            }
        }

        template<typename T>
        inline bool
        nodeAlreadyEquals(const ryml::Tree& tree, ryml::id_type id, const T& value) noexcept
        {
            using DecayedT = std::decay_t<T>;
            try
            {
                if constexpr (is_yaml_string_write_v<T>)
                {
                    const std::string_view expected = extractStringView(value);
                    const std::string existing = decodeNode<std::string>(tree, id, "");
                    if (stringNeedsQuoting(expected) && !tree.is_val_quoted(id))
                    {
                        return false;
                    }
                    return existing == expected;
                }
                else
                {
                    return valuesEqual(decodeNode<DecayedT>(tree, id, ""), value);
                }
            } catch (...)
            {
                return false;
            }
        }

        inline std::string emitNodeCanonical(const ryml::Tree& tree, ryml::id_type id)
        {
            if (tree.is_container(id))
            {
                return ryml::emitrs_yaml<std::string>(tree, id);
            }
            /* emit scalar value with quoting distinction so "1" and 1 compare distinct */
            std::string out;
            if (tree.has_val(id))
            {
                if (tree.val_is_null(id))
                {
                    return "~";
                }
                out.push_back(tree.is_val_quoted(id) ? 'Q' : 'P');
                out.push_back(':');
                out.append(toStringView(tree.val(id)));
            }
            return out;
        }

        inline void collectTreeLeaves(
            const ryml::Tree& tree,
            ryml::id_type id,
            const std::string& prefix,
            std::map<std::string, std::string>& out
        )
        {
            if (tree.is_map(id))
            {
                if (!tree.has_children(id))
                {
                    if (!prefix.empty())
                    {
                        out[prefix] = "{}";
                    }
                    return;
                }
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch))
                {
                    const std::string_view key = toStringView(tree.key(ch));
                    std::string child_path;
                    if (prefix.empty())
                    {
                        child_path.assign(key.data(), key.size());
                    }
                    else
                    {
                        child_path.reserve(prefix.size() + 1 + key.size());
                        child_path.append(prefix);
                        child_path.push_back('.');
                        child_path.append(key);
                    }
                    collectTreeLeaves(tree, ch, child_path, out);
                }
                return;
            }

            if (tree.is_seq(id))
            {
                bool has_nested_container = false;
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch))
                {
                    if (tree.is_container(ch))
                    {
                        has_nested_container = true;
                        break;
                    }
                }
                if (!has_nested_container)
                {
                    out[prefix] = emitNodeCanonical(tree, id);
                    return;
                }
                std::size_t idx = 0;
                for (ryml::id_type ch = tree.first_child(id); ch != ryml::NONE;
                     ch = tree.next_sibling(ch), ++idx)
                {
                    const std::string child_path = prefix + "." + std::to_string(idx);
                    collectTreeLeaves(tree, ch, child_path, out);
                }
                return;
            }

            if (!prefix.empty())
            {
                out[prefix] = emitNodeCanonical(tree, id);
            }
        }

        inline std::vector<std::string>
        diffTrees(const ryml::Tree& old_tree, const ryml::Tree& new_tree)
        {
            std::map<std::string, std::string> old_leaves;
            std::map<std::string, std::string> new_leaves;
            if (!old_tree.empty())
            {
                collectTreeLeaves(old_tree, old_tree.root_id(), "", old_leaves);
            }
            if (!new_tree.empty())
            {
                collectTreeLeaves(new_tree, new_tree.root_id(), "", new_leaves);
            }

            std::vector<std::string> changed;
            auto it_old = old_leaves.begin();
            auto it_new = new_leaves.begin();
            while (it_old != old_leaves.end() && it_new != new_leaves.end())
            {
                if (it_old->first < it_new->first)
                {
                    changed.push_back(it_old->first);
                    ++it_old;
                }
                else if (it_new->first < it_old->first)
                {
                    changed.push_back(it_new->first);
                    ++it_new;
                }
                else
                {
                    if (it_old->second != it_new->second)
                    {
                        changed.push_back(it_old->first);
                    }
                    ++it_old;
                    ++it_new;
                }
            }
            while (it_old != old_leaves.end())
            {
                changed.push_back(it_old->first);
                ++it_old;
            }
            while (it_new != new_leaves.end())
            {
                changed.push_back(it_new->first);
                ++it_new;
            }
            return changed;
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
                if (!dst.is_map(dst_id))
                {
                    dst.set_map(dst_id);
                }
                for (ryml::id_type ch = src.first_child(src_id); ch != ryml::NONE;
                     ch = src.next_sibling(ch))
                {
                    const ryml::id_type dst_ch = dst.append_child(dst_id);
                    dst.set_key(dst_ch, copyToArena(dst, src.key(ch)));
                    cloneSubtree(src, ch, dst, dst_ch);
                }
                return;
            }
            if (src.is_seq(src_id))
            {
                dst.set_seq(dst_id);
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
                dst.set_val(dst_id, copyToArena(dst, src.val(src_id)));
                if (src.is_val_quoted(src_id))
                {
                    dst.set_val_style(dst_id, ryml::VAL_DQUO);
                }
            }
        }

        inline bool writeAllFd(int fd, const char* data, std::size_t len) noexcept
        {
            std::size_t written = 0;
            while (written < len)
            {
                const ssize_t rc = ::write(fd, data + written, len - written);
                if (rc < 0)
                {
                    if (errno == EINTR)
                    {
                        continue;
                    }
                    return false;
                }
                written += static_cast<std::size_t>(rc);
            }
            return true;
        }
    } // namespace details

    inline ryml::Callbacks YamlConfig::makeCallbacks() noexcept
    {
        ryml::Callbacks cb;
        cb.set_error_basic(&details::onRymlErrorBasic);
        cb.set_error_parse(&details::onRymlErrorParse);
        cb.set_error_visit(&details::onRymlErrorVisit);
        return cb;
    }

    inline YamlConfig::YamlConfig(): tree_(details::makeEmptyMapTree(makeCallbacks())) {}

    inline YamlConfig::YamlConfig(ryml::Tree&& tree, std::filesystem::path file_path):
        tree_(std::move(tree)),
        file_path_(std::move(file_path))
    {}

    inline void YamlConfig::moveStateFromLocked(YamlConfig&& other)
    {
        tree_ = std::move(other.tree_);
        file_path_ = std::move(other.file_path_);
        subscriptions_ = std::move(other.subscriptions_);
        next_callback_id_ = other.next_callback_id_;
        other.tree_ = details::makeEmptyMapTree(makeCallbacks());
        other.next_callback_id_ = 1;
    }

    inline YamlConfig::YamlConfig(YamlConfig&& other): tree_(makeCallbacks())
    {
        std::unique_lock<std::shared_mutex> lock(other.mutex_);
        moveStateFromLocked(std::move(other));
    }

    inline YamlConfig& YamlConfig::operator=(YamlConfig&& other)
    {
        if (this == &other)
        {
            return *this;
        }
        std::scoped_lock lock(mutex_, other.mutex_);
        moveStateFromLocked(std::move(other));
        return *this;
    }

    inline std::filesystem::path YamlConfig::requireBoundPath(const char* action) const
    {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        if (file_path_.empty())
        {
            throw std::runtime_error(
                std::string("cannot ") + action + " YamlConfig without a bound file path"
            );
        }
        return file_path_;
    }

    inline std::string YamlConfig::readFileBytes(const std::filesystem::path& file_path)
    {
        std::ifstream ifs(file_path, std::ios::in | std::ios::binary);
        if (!ifs.is_open())
        {
            throw std::runtime_error("failed to open YAML file: " + file_path.string());
        }
        std::string content(
            (std::istreambuf_iterator<char>(ifs)),
            std::istreambuf_iterator<char>()
        );
        if (ifs.bad())
        {
            throw std::runtime_error("failed to read YAML file: " + file_path.string());
        }
        return content;
    }

    inline ryml::Tree
    YamlConfig::parseTree(std::string_view yaml_text, std::string_view source_name)
    {
        const ryml::Callbacks cb = makeCallbacks();
        ryml::Tree tree(cb);
        ryml::EventHandlerTree evt_handler(cb);
        ryml::Parser parser(&evt_handler, ryml::ParserOptions().locations(true));
        ryml::parse_in_arena(
            &parser,
            details::toCsubstr(source_name),
            details::toCsubstr(yaml_text),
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
                return details::makeEmptyMapTree(cb);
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
                ryml::Tree unwrapped = details::makeEmptyMapTree(cb);
                details::cloneSubtree(tree, doc, unwrapped, unwrapped.root_id());
                return unwrapped;
            }
            if (details::isEmptyDocumentNode(tree, doc))
            {
                return details::makeEmptyMapTree(cb);
            }
            throw std::runtime_error(
                "YAML root node must be a mapping: " + std::string(source_name)
            );
        }

        if (tree.is_map(root))
        {
            return tree;
        }
        if (details::isEmptyDocumentNode(tree, root))
        {
            return details::makeEmptyMapTree(cb);
        }

        throw std::runtime_error("YAML root node must be a mapping: " + std::string(source_name));
    }

    inline YamlConfig YamlConfig::fromFile(const std::filesystem::path& file_path)
    {
        const std::string bytes = readFileBytes(file_path);
        ryml::Tree tree = parseTree(bytes, file_path.string());
        return YamlConfig(std::move(tree), file_path);
    }

    inline YamlConfig YamlConfig::fromString(std::string_view yaml_text)
    {
        ryml::Tree tree = parseTree(yaml_text, "<memory>");
        return YamlConfig(std::move(tree), std::filesystem::path {});
    }

    inline bool YamlConfig::has(std::string_view path) const
    {
        const auto segments = details::splitPath(path);
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return details::findNode(tree_, segments) != ryml::NONE;
    }

    inline bool YamlConfig::isNull(std::string_view path) const
    {
        const auto segments = details::splitPath(path);
        std::shared_lock<std::shared_mutex> lock(mutex_);
        const ryml::id_type id = details::findNode(tree_, segments);
        if (id == ryml::NONE || tree_.is_container(id) || !tree_.has_val(id))
        {
            return false;
        }
        return tree_.val_is_null(id);
    }

    inline bool YamlConfig::empty() const
    {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return tree_.empty() || !tree_.has_children(tree_.root_id());
    }

    inline std::filesystem::path YamlConfig::filePath() const
    {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        return file_path_;
    }

    inline std::vector<std::string> YamlConfig::keys(std::string_view path) const
    {
        std::vector<std::string_view> segments;
        if (!path.empty())
        {
            segments = details::splitPath(path);
        }

        std::shared_lock<std::shared_mutex> lock(mutex_);
        const ryml::id_type target =
            segments.empty() ? tree_.root_id() : details::findNode(tree_, segments);
        if (target == ryml::NONE)
        {
            throw std::out_of_range("YAML path not found: " + std::string(path));
        }
        if (!tree_.is_map(target))
        {
            throw std::runtime_error("YAML node at '" + std::string(path) + "' is not a mapping");
        }

        std::vector<std::string> result;
        result.reserve(static_cast<std::size_t>(tree_.num_children(target)));
        for (ryml::id_type ch = tree_.first_child(target); ch != ryml::NONE;
             ch = tree_.next_sibling(ch))
        {
            const std::string_view key = details::toStringView(tree_.key(ch));
            result.emplace_back(key.data(), key.size());
        }
        return result;
    }

    template<typename T>
    inline T YamlConfig::get(std::string_view path) const
    {
        const auto segments = details::splitPath(path);
        std::shared_lock<std::shared_mutex> lock(mutex_);
        const ryml::id_type id = details::findNode(tree_, segments);
        if (id == ryml::NONE)
        {
            throw std::out_of_range("YAML key not found: " + std::string(path));
        }
        return details::decodeNode<T>(tree_, id, path);
    }

    template<typename T>
    inline T YamlConfig::get(std::string_view path, const T& default_val) const
    {
        const auto segments = details::splitPath(path);
        std::shared_lock<std::shared_mutex> lock(mutex_);
        const ryml::id_type id = details::findNode(tree_, segments);
        if (id == ryml::NONE)
        {
            return default_val;
        }
        return details::decodeNode<T>(tree_, id, path);
    }

    template<typename T>
    inline void YamlConfig::set(std::string_view path, const T& value)
    {
        static_assert(
            details::is_yaml_writable_v<T>,
            "Unsupported YAML value type for YamlConfig::set<T>"
        );

        const auto segments = details::splitPath(path);
        if constexpr (details::is_yaml_string_write_v<T>)
        {
            (void)details::extractStringView(value);
        }

        std::vector<std::pair<std::string_view, ChangeCallback>> notifications;
        {
            std::unique_lock<std::shared_mutex> lock(mutex_);

            /* validate traversal before mutating so intermediate type errors leave tree intact */
            ryml::id_type probe = tree_.root_id();
            for (std::size_t i = 0; i + 1 < segments.size(); ++i)
            {
                const std::string_view seg = segments[i];
                if (tree_.is_map(probe))
                {
                    const ryml::id_type next = tree_.find_child(probe, details::toCsubstr(seg));
                    if (next == ryml::NONE)
                    {
                        probe = ryml::NONE;
                        break;
                    }
                    if (!tree_.is_container(next))
                    {
                        throw std::runtime_error(
                            "YAML intermediate node '" + std::string(seg) + "' along '"
                            + std::string(path) + "' is not a container"
                        );
                    }
                    probe = next;
                }
                else if (tree_.is_seq(probe))
                {
                    const ryml::id_type next =
                        details::resolveSeqChildOrThrow(tree_, probe, seg, path);
                    if (!tree_.is_container(next))
                    {
                        throw std::runtime_error(
                            "YAML intermediate sequence element '" + std::string(seg) + "' along '"
                            + std::string(path) + "' is not a container"
                        );
                    }
                    probe = next;
                }
            }

            if (probe != ryml::NONE && tree_.is_seq(probe))
            {
                (void)details::resolveSeqChildOrThrow(tree_, probe, segments.back(), path);
            }

            ryml::id_type curr = tree_.root_id();
            for (std::size_t i = 0; i + 1 < segments.size(); ++i)
            {
                const std::string_view seg = segments[i];
                if (tree_.is_map(curr))
                {
                    ryml::id_type next = tree_.find_child(curr, details::toCsubstr(seg));
                    if (next == ryml::NONE)
                    {
                        next = tree_.append_child(curr);
                        tree_.set_key(next, details::copyToArena(tree_, details::toCsubstr(seg)));
                        tree_.set_map(next);
                    }
                    curr = next;
                }
                else
                {
                    std::size_t idx = 0;
                    details::parseSeqIndex(seg, idx);
                    curr = tree_.child(curr, static_cast<ryml::id_type>(idx));
                }
            }

            const std::string_view leaf_seg = segments.back();
            ryml::id_type target = ryml::NONE;
            if (tree_.is_map(curr))
            {
                target = tree_.find_child(curr, details::toCsubstr(leaf_seg));
                if (target != ryml::NONE)
                {
                    if (details::nodeAlreadyEquals(tree_, target, value))
                    {
                        return;
                    }
                }
                else
                {
                    target = tree_.append_child(curr);
                    tree_.set_key(
                        target,
                        details::copyToArena(tree_, details::toCsubstr(leaf_seg))
                    );
                }
            }
            else
            {
                std::size_t idx = 0;
                details::parseSeqIndex(leaf_seg, idx);
                target = tree_.child(curr, static_cast<ryml::id_type>(idx));
                if (details::nodeAlreadyEquals(tree_, target, value))
                {
                    return;
                }
            }

            details::encodeNode(tree_, target, value);
            notifications = collectNotificationsLocked(path);
        }

        dispatchNotifications(notifications);
    }

    inline bool YamlConfig::erase(std::string_view path)
    {
        const auto segments = details::splitPath(path);
        std::vector<std::pair<std::string_view, ChangeCallback>> notifications;
        {
            std::unique_lock<std::shared_mutex> lock(mutex_);
            const ryml::id_type id = details::findNode(tree_, segments);
            if (id == ryml::NONE || tree_.is_root(id))
            {
                return false;
            }
            tree_.remove(id);
            notifications = collectNotificationsLocked(path);
        }
        dispatchNotifications(notifications);
        return true;
    }

    inline void YamlConfig::clear()
    {
        /* keep removed keys alive past dispatchNotifications() so string_view entries stay valid */
        std::vector<std::string> removed;
        std::vector<std::pair<std::string_view, ChangeCallback>> notifications;
        {
            std::unique_lock<std::shared_mutex> lock(mutex_);
            ryml::Tree empty_tree = details::makeEmptyMapTree(makeCallbacks());
            if (!subscriptions_.empty())
            {
                removed = details::diffTrees(tree_, empty_tree);
                notifications = collectNotificationsLocked(removed);
            }
            tree_ = std::move(empty_tree);
        }
        dispatchNotifications(notifications);
    }

    inline bool YamlConfig::reload()
    {
        return reload(requireBoundPath("reload"));
    }

    inline bool YamlConfig::reload(const std::filesystem::path& file_path)
    {
        /* read and parse into a staging tree before taking the write lock */
        const std::string bytes = readFileBytes(file_path);
        ryml::Tree next_tree = parseTree(bytes, file_path.string());

        /* keep changed keys alive past dispatchNotifications() so string_view entries stay valid */
        std::vector<std::string> changed;
        std::vector<std::pair<std::string_view, ChangeCallback>> notifications;
        {
            std::unique_lock<std::shared_mutex> lock(mutex_);
            changed = details::diffTrees(tree_, next_tree);
            tree_ = std::move(next_tree);
            file_path_ = file_path;
            notifications = collectNotificationsLocked(changed);
        }

        dispatchNotifications(notifications);
        return !changed.empty();
    }

    inline void YamlConfig::save() const
    {
        save(requireBoundPath("save"));
    }

    inline void YamlConfig::save(const std::filesystem::path& file_path) const
    {
        if (file_path.empty())
        {
            throw std::invalid_argument("YAML save target path must not be empty");
        }

        const std::string payload = toString();

        const std::filesystem::path parent =
            file_path.has_parent_path() ? file_path.parent_path() : std::filesystem::path(".");
        static std::atomic<std::uint64_t> tmp_seq { 0 };
        const std::string tmp_name = "." + file_path.filename().string() + ".tmp."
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

        if (!details::writeAllFd(fd, payload.data(), payload.size()))
        {
            fail_temp("write temporary YAML file", tmp_path, fd);
        }
        if (::fsync(fd) != 0)
        {
            fail_temp("fsync temporary YAML file", tmp_path, fd);
        }
        if (::close(fd) != 0)
        {
            fail_temp("close temporary YAML file", tmp_path, -1);
        }
        if (::rename(tmp_path.c_str(), file_path.c_str()) != 0)
        {
            fail_temp("atomically replace YAML file", file_path, -1);
        }

        /* flush parent directory entry metadata when supported by the filesystem */
        const int dir_fd = ::open(parent.c_str(), O_RDONLY | O_DIRECTORY | O_CLOEXEC);
        if (dir_fd >= 0)
        {
            (void)::fsync(dir_fd);
            ::close(dir_fd);
        }
    }

    inline std::string YamlConfig::toString() const
    {
        std::shared_lock<std::shared_mutex> lock(mutex_);
        if (tree_.empty() || !tree_.has_children(tree_.root_id()))
        {
            return "{}\n";
        }
        return ryml::emitrs_yaml<std::string>(tree_);
    }

    inline bool
    YamlConfig::matchesPrefix(std::string_view prefix, std::string_view changed_key) noexcept
    {
        if (prefix.empty())
        {
            return true;
        }
        if (changed_key == prefix)
        {
            return true;
        }
        if (changed_key.size() > prefix.size() && changed_key.starts_with(prefix)
            && changed_key[prefix.size()] == '.')
        {
            return true;
        }
        if (prefix.size() > changed_key.size() && prefix.starts_with(changed_key)
            && prefix[changed_key.size()] == '.')
        {
            return true;
        }
        return false;
    }

    inline YamlConfig::CallbackId
    YamlConfig::onChange(std::string_view key_prefix, ChangeCallback callback)
    {
        if (!callback)
        {
            throw std::invalid_argument("YAML change callback must not be empty");
        }
        if (!key_prefix.empty())
        {
            (void)details::splitPath(key_prefix);
        }

        std::unique_lock<std::shared_mutex> lock(mutex_);
        const CallbackId id = next_callback_id_++;
        subscriptions_.push_back(
            Subscription {
                id,
                std::string(key_prefix.data(), key_prefix.size()),
                std::move(callback),
            }
        );
        return id;
    }

    inline bool YamlConfig::offChange(CallbackId id)
    {
        std::unique_lock<std::shared_mutex> lock(mutex_);
        const auto it = std::find_if(
            subscriptions_.begin(),
            subscriptions_.end(),
            [id](const Subscription& sub) { return sub.id == id; }
        );
        if (it == subscriptions_.end())
        {
            return false;
        }
        subscriptions_.erase(it);
        return true;
    }

    inline void YamlConfig::appendNotificationsLocked(
        std::string_view changed_key,
        std::vector<std::pair<std::string_view, ChangeCallback>>& out
    ) const
    {
        for (const Subscription& sub: subscriptions_)
        {
            if (matchesPrefix(sub.prefix, changed_key))
            {
                out.emplace_back(changed_key, sub.callback);
            }
        }
    }

    inline std::vector<std::pair<std::string_view, YamlConfig::ChangeCallback>>
    YamlConfig::collectNotificationsLocked(std::string_view changed_key) const
    {
        std::vector<std::pair<std::string_view, ChangeCallback>> notifications;
        if (!subscriptions_.empty() && !changed_key.empty())
        {
            appendNotificationsLocked(changed_key, notifications);
        }
        return notifications;
    }

    inline std::vector<std::pair<std::string_view, YamlConfig::ChangeCallback>>
    YamlConfig::collectNotificationsLocked(const std::vector<std::string>& changed_keys) const
    {
        std::vector<std::pair<std::string_view, ChangeCallback>> notifications;
        if (subscriptions_.empty() || changed_keys.empty())
        {
            return notifications;
        }
        for (const std::string& key: changed_keys)
        {
            appendNotificationsLocked(key, notifications);
        }
        return notifications;
    }

    inline void YamlConfig::dispatchNotifications(
        const std::vector<std::pair<std::string_view, ChangeCallback>>& notifications
    ) const
    {
        for (const auto& [key, cb]: notifications)
        {
            cb(key, *this);
        }
    }

} // namespace utils
} // namespace miniawarch

#endif //! IMPL__UTILS__YAML_PARSER_IMPL_HPP
