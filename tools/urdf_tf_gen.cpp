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

// C++ standard library
#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <set>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

// miniAWARCH library
#include "miniawarch/utils/urdf_parser.hpp"

namespace {

struct CliOptions {
    std::filesystem::path urdf_path {};
    std::filesystem::path output_path {};
    std::string cpp_namespace {};
    std::string scalar_type { "double" };
};

struct GeneratedLink {
    std::string raw_name {};
    std::string cpp_ident {};
    std::string parent_ident {};
    mar::urdf::Joint::Type joint_type { mar::urdf::Joint::Type::Unknown };
};

bool isCppKeyword(std::string_view ident) noexcept
{
    static const std::unordered_set<std::string_view> kKeywords {
        "alignas",       "alignof",     "and",
        "and_eq",        "asm",         "auto",
        "bitand",        "bitor",       "bool",
        "break",         "case",        "catch",
        "char",          "char8_t",     "char16_t",
        "char32_t",      "class",       "compl",
        "concept",       "const",       "consteval",
        "constexpr",     "constinit",   "const_cast",
        "continue",      "co_await",    "co_return",
        "co_yield",      "decltype",    "default",
        "delete",        "do",          "double",
        "dynamic_cast",  "else",        "enum",
        "explicit",      "export",      "extern",
        "false",         "float",       "for",
        "friend",        "goto",        "if",
        "inline",        "int",         "long",
        "mutable",       "namespace",   "new",
        "noexcept",      "not",         "not_eq",
        "nullptr",       "operator",    "or",
        "or_eq",         "private",     "protected",
        "public",        "register",    "reinterpret_cast",
        "requires",      "return",      "short",
        "signed",        "sizeof",      "static",
        "static_assert", "static_cast", "struct",
        "switch",        "template",    "this",
        "thread_local",  "throw",       "true",
        "try",           "typedef",     "typeid",
        "typename",      "union",       "unsigned",
        "using",         "virtual",     "void",
        "volatile",      "wchar_t",     "while",
        "xor",           "xor_eq",
    };
    return kKeywords.contains(ident);
}

bool isValidIdentifier(std::string_view ident) noexcept
{
    if (ident.empty() || isCppKeyword(ident))
    {
        return false;
    }
    const unsigned char first = static_cast<unsigned char>(ident.front());
    if (std::isalpha(first) == 0 && first != '_')
    {
        return false;
    }
    for (const unsigned char ch: ident)
    {
        if (std::isalnum(ch) == 0 && ch != '_')
        {
            return false;
        }
    }
    return true;
}

bool validateNamespace(std::string_view ns, std::string& error)
{
    if (ns.empty())
    {
        error = "namespace must not be empty";
        return false;
    }
    std::size_t start = 0U;
    while (start <= ns.size())
    {
        const std::size_t sep = ns.find("::", start);
        const std::string_view segment =
            (sep == std::string_view::npos) ? ns.substr(start) : ns.substr(start, sep - start);
        if (!isValidIdentifier(segment))
        {
            error = "invalid C++ namespace segment '" + std::string(segment) + "' in '"
                + std::string(ns) + "'";
            return false;
        }
        if (start == 0U && segment == "mar")
        {
            error = "namespace '" + std::string(ns) + "' uses reserved root namespace 'mar'";
            return false;
        }
        if (sep == std::string_view::npos)
        {
            break;
        }
        start = sep + 2U;
    }
    return true;
}

std::string deriveDefaultNamespace(std::string_view robot_name)
{
    std::string out;
    out.reserve(robot_name.size() + 4U);
    bool prev_underscore = false;
    for (const unsigned char ch: robot_name)
    {
        if (std::isalnum(ch) != 0)
        {
            out.push_back(static_cast<char>(std::tolower(ch)));
            prev_underscore = false;
        }
        else if (!out.empty() && !prev_underscore)
        {
            out.push_back('_');
            prev_underscore = true;
        }
    }
    while (!out.empty() && out.back() == '_')
    {
        out.pop_back();
    }
    if (out.empty())
    {
        return {};
    }
    if (std::isdigit(static_cast<unsigned char>(out.front())) != 0)
    {
        out.insert(0U, "robot_");
    }
    out += "_tf";
    return out;
}

std::string toPascalCaseIdentifier(std::string_view raw)
{
    std::string out;
    out.reserve(raw.size() + 4U);
    bool next_upper = true;
    for (const unsigned char ch: raw)
    {
        if (std::isalnum(ch) != 0)
        {
            if (next_upper)
            {
                out.push_back(static_cast<char>(std::toupper(ch)));
                next_upper = false;
            }
            else
            {
                out.push_back(static_cast<char>(ch));
            }
        }
        else
        {
            next_upper = true;
        }
    }
    if (out.empty())
    {
        return {};
    }
    if (std::isdigit(static_cast<unsigned char>(out.front())) != 0)
    {
        out.insert(0U, "Link");
    }
    return out;
}

std::string escapeCppString(std::string_view value)
{
    std::string out;
    out.reserve(value.size() + 4U);
    for (const unsigned char ch: value)
    {
        switch (ch)
        {
            case '\\':
                out += "\\\\";
                break;
            case '"':
                out += "\\\"";
                break;
            case '\n':
                out += "\\n";
                break;
            case '\r':
                out += "\\r";
                break;
            case '\t':
                out += "\\t";
                break;
            default:
                if (ch >= 0x20U && ch <= 0x7EU)
                {
                    out.push_back(static_cast<char>(ch));
                }
                else
                {
                    static constexpr char kHex[] = "0123456789ABCDEF";
                    out += "\\x";
                    out.push_back(kHex[(ch >> 4U) & 0x0FU]);
                    out.push_back(kHex[ch & 0x0FU]);
                }
                break;
        }
    }
    return out;
}

std::string makeIncludeGuard(const std::filesystem::path& output_path, std::string_view ns)
{
    std::string raw = std::string(ns) + "__" + output_path.filename().string();
    std::string guard = "MINIAWARCH_GENERATED__";
    guard.reserve(guard.size() + raw.size() + 4U);
    for (const unsigned char ch: raw)
    {
        if (std::isalnum(ch) != 0)
        {
            guard.push_back(static_cast<char>(std::toupper(ch)));
        }
        else
        {
            guard.push_back('_');
        }
    }
    return guard;
}

bool parseCli(int argc, char** argv, CliOptions& opts)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string_view arg = argv[i];
        auto requireValue = [&](std::string& dst) -> bool {
            if (i + 1 >= argc)
            {
                std::cerr << "urdf_tf_gen: missing value for " << arg << "\n";
                return false;
            }
            dst = argv[++i];
            return true;
        };

        std::string value;
        if (arg == "--urdf")
        {
            if (!requireValue(value))
            {
                return false;
            }
            opts.urdf_path = value;
        }
        else if (arg == "--output")
        {
            if (!requireValue(value))
            {
                return false;
            }
            opts.output_path = value;
        }
        else if (arg == "--namespace")
        {
            if (!requireValue(opts.cpp_namespace))
            {
                return false;
            }
        }
        else if (arg == "--scalar")
        {
            if (!requireValue(opts.scalar_type))
            {
                return false;
            }
        }
        else
        {
            std::cerr << "urdf_tf_gen: unknown option '" << arg << "'\n";
            return false;
        }
    }

    if (opts.urdf_path.empty() || opts.output_path.empty())
    {
        std::cerr << "usage: urdf_tf_gen --urdf <robot.urdf> --output <robot_tf_generated.hpp> "
                     "[--namespace <ns>] [--scalar <double|float>]\n";
        return false;
    }

    if (opts.scalar_type != "double" && opts.scalar_type != "float")
    {
        std::cerr << "urdf_tf_gen: --scalar must be 'double' or 'float', got '" << opts.scalar_type
                  << "'\n";
        return false;
    }
    return true;
}

bool collectTreeLinks(
    const mar::urdf::LinkConstSharedPtr& link,
    const std::string& parent_ident,
    const std::string& scalar_type,
    std::set<std::string>& used_idents,
    std::vector<GeneratedLink>& out_links,
    std::string& error
)
{
    const std::string cpp_ident = toPascalCaseIdentifier(link->name);
    if (!isValidIdentifier(cpp_ident))
    {
        error = "cannot derive valid C++ identifier from URDF link '" + link->name + "'";
        return false;
    }
    if (!used_idents.insert(cpp_ident).second)
    {
        error = "URDF link '" + link->name + "' collides with reserved or duplicate identifier '"
            + cpp_ident + "'";
        return false;
    }
    if (parent_ident.empty())
    {
        used_idents.insert("RootLink");
    }

    mar::urdf::Joint::Type joint_type = mar::urdf::Joint::Type::Unknown;
    if (link->parent_joint)
    {
        try
        {
            if (scalar_type == "float")
            {
                (void)mar::urdf::extractJointKinematics<float>(*link->parent_joint);
            }
            else
            {
                (void)mar::urdf::extractJointKinematics<double>(*link->parent_joint);
            }
        } catch (const std::exception& ex)
        {
            error = ex.what();
            return false;
        }
        joint_type = link->parent_joint->type;
    }

    out_links.push_back(GeneratedLink { link->name, cpp_ident, parent_ident, joint_type });

    std::vector<mar::urdf::LinkConstSharedPtr> sorted_children;
    sorted_children.reserve(link->child_links.size());
    for (const auto& child: link->child_links)
    {
        sorted_children.push_back(child);
    }
    std::sort(sorted_children.begin(), sorted_children.end(), [](const auto& lhs, const auto& rhs) {
        return lhs->name < rhs->name;
    });

    for (const auto& child: sorted_children)
    {
        if (!collectTreeLinks(child, cpp_ident, scalar_type, used_idents, out_links, error))
        {
            return false;
        }
    }
    return true;
}

std::string renderHeader(
    const CliOptions& opts,
    const std::vector<GeneratedLink>& links,
    const std::vector<std::string>& fixed_children,
    const std::vector<std::string>& dynamic_children
)
{
    const std::string guard = makeIncludeGuard(opts.output_path, opts.cpp_namespace);
    const std::string qual_ns = "::" + opts.cpp_namespace;

    std::ostringstream out;
    out << "// Generated by miniAWARCH urdf_tf_gen from " << opts.urdf_path.filename().string()
        << "\n";
    out << "// Do not edit directly.\n\n";
    out << "#ifndef " << guard << "\n";
    out << "#define " << guard << "\n\n";
    out << "// C++ standard library\n";
    out << "#include <string_view>\n\n";
    out << "// miniAWARCH library\n";
    out << "#include \"miniawarch/comm/tf.hpp\"\n";
    out << "#include \"miniawarch/utils/urdf_parser.hpp\"\n\n";
    out << "namespace " << opts.cpp_namespace << " {\n\n";

    for (const GeneratedLink& link: links)
    {
        out << "struct " << link.cpp_ident << ": mar::tf::Link<" << link.cpp_ident << ", "
            << opts.scalar_type << "> {\n";
        out << "    static constexpr std::string_view kName = \"" << escapeCppString(link.raw_name)
            << "\";\n";
        out << "};\n\n";
    }

    out << "} // namespace " << opts.cpp_namespace << "\n\n";
    out << "namespace mar {\n";
    out << "namespace tf {\n\n";

    for (const GeneratedLink& link: links)
    {
        if (link.parent_ident.empty())
        {
            continue;
        }
        const std::string_view base_joint =
            (link.joint_type == mar::urdf::Joint::Type::Fixed) ? "FixedJoint" : "DynamicJoint";
        out << "template<>\n";
        out << "struct Joint<" << qual_ns << "::" << link.cpp_ident << ">:\n";
        out << "    " << base_joint << "<" << qual_ns << "::" << link.parent_ident << ", "
            << qual_ns << "::" << link.cpp_ident << "> {\n";
        out << "    using " << base_joint << "::" << base_joint << ";\n";
        out << "};\n\n";
    }

    out << "} // namespace tf\n";
    out << "} // namespace mar\n\n";
    out << "namespace " << opts.cpp_namespace << " {\n";
    if (links.front().cpp_ident != "RootLink")
    {
        out << "\nusing RootLink = " << links.front().cpp_ident << ";\n";
    }

    auto emitAliasList = [&](std::string_view alias_name,
                             std::string_view template_name,
                             const std::vector<std::string>& children) {
        out << "\nusing " << alias_name << " = " << template_name << "<\n";
        for (std::size_t i = 0U; i < children.size(); ++i)
        {
            out << "    " << children[i];
            if (i + 1U < children.size())
            {
                out << ",";
            }
            out << "\n";
        }
        out << ">;\n";
    };

    if (!fixed_children.empty())
    {
        emitAliasList("StaticTree", "mar::tf::TransformTree", fixed_children);
        emitAliasList("StaticTf", "mar::tf::StaticTransform", fixed_children);
    }

    if (!dynamic_children.empty())
    {
        emitAliasList("DynamicTree", "mar::tf::TransformTree", dynamic_children);
        emitAliasList("DynamicTf", "mar::tf::DynamicTransform", dynamic_children);
    }

    out << "\n} // namespace " << opts.cpp_namespace << "\n\n";
    out << "#endif //! " << guard << "\n";
    return out.str();
}

} // namespace

int main(int argc, char** argv)
{
    CliOptions opts {};
    if (!parseCli(argc, argv, opts))
    {
        return 1;
    }

    mar::urdf::Model model;
    try
    {
        model = mar::urdf::Model::fromFile(opts.urdf_path, nullptr);
    } catch (const std::exception& ex)
    {
        std::cerr << "urdf_tf_gen: failed to parse URDF '" << opts.urdf_path.string()
                  << "': " << ex.what() << "\n";
        return 1;
    }

    const auto root = model.getRoot();
    if (!root)
    {
        std::cerr << "urdf_tf_gen: URDF model '" << opts.urdf_path.string()
                  << "' has no root link\n";
        return 1;
    }

    if (opts.cpp_namespace.empty())
    {
        opts.cpp_namespace = deriveDefaultNamespace(model.getName());
    }

    std::string error;
    if (!validateNamespace(opts.cpp_namespace, error))
    {
        std::cerr << "urdf_tf_gen: " << error << "\n";
        return 1;
    }

    std::set<std::string> used_idents {
        "StaticTree",
        "StaticTf",
        "DynamicTree",
        "DynamicTf",
    };
    std::vector<GeneratedLink> links;
    if (!collectTreeLinks(root, {}, opts.scalar_type, used_idents, links, error))
    {
        std::cerr << "urdf_tf_gen: " << error << "\n";
        return 1;
    }

    std::vector<std::string> fixed_children;
    std::vector<std::string> dynamic_children;
    for (const GeneratedLink& link: links)
    {
        if (link.parent_ident.empty())
        {
            continue;
        }
        if (link.joint_type == mar::urdf::Joint::Type::Fixed)
        {
            fixed_children.push_back(link.cpp_ident);
        }
        else
        {
            dynamic_children.push_back(link.cpp_ident);
        }
    }

    const std::string header = renderHeader(opts, links, fixed_children, dynamic_children);

    std::error_code ec;
    if (opts.output_path.has_parent_path())
    {
        std::filesystem::create_directories(opts.output_path.parent_path(), ec);
        if (ec)
        {
            std::cerr << "urdf_tf_gen: failed to create output directory '"
                      << opts.output_path.parent_path().string() << "': " << ec.message() << "\n";
            return 1;
        }
    }

    std::ofstream out_file(opts.output_path, std::ios::binary | std::ios::trunc);
    if (!out_file)
    {
        std::cerr << "urdf_tf_gen: failed to open output file '" << opts.output_path.string()
                  << "'\n";
        return 1;
    }
    out_file.write(header.data(), static_cast<std::streamsize>(header.size()));
    if (!out_file)
    {
        std::cerr << "urdf_tf_gen: failed to write output file '" << opts.output_path.string()
                  << "'\n";
        return 1;
    }
    return 0;
}
