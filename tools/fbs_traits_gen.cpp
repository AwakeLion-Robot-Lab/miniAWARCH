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
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <string_view>
#include <unordered_set>
#include <vector>

// FlatBuffers library
#include <flatbuffers/reflection_generated.h>

namespace {

constexpr std::size_t kInlineThreshold = 64;
constexpr std::size_t kMaxSupportedAlign = 64;
constexpr std::size_t kDefaultSerializedAlign = 8;

/***
 * @brief compile-time IPC channel classification emitted into `*_traits.hpp`
 */
enum class ChannelModeKind {
    Inline,
    RawPool,
    SerializedPool,
};

/***
 * @brief parsed command-line arguments for `fbs_traits_gen`
 */
struct CliOptions {
    /***
     * @brief input `.bfbs` binary reflection schema path
     */
    std::filesystem::path bfbs_path {};

    /***
     * @brief project-relative `.fbs` source path matching `declaration_file`
     */
    std::string source_path {};

    /***
     * @brief `#include` path for the paired `flatc`-generated C++ header
     */
    std::string generated_header {};

    /***
     * @brief destination path for the generated `*_traits.hpp` file
     */
    std::filesystem::path output_path {};

    /***
     * @brief normalized include root prefixes used to preserve cross-directory `#include` paths
     */
    std::vector<std::string> include_roots {};
};

/***
 * @brief extracted FlatBuffers `struct` descriptor for traits code generation
 */
struct StructEntry {
    /***
     * @brief fully-qualified C++ struct name prefixed with `::`
     */
    std::string cpp_type {};

    /***
     * @brief whether the schema declares `(raw_variable)` on this struct
     */
    bool raw_variable { false };

    /***
     * @brief resolved compile-time channel mode
     */
    ChannelModeKind mode { ChannelModeKind::Inline };
};

/***
 * @brief extracted FlatBuffers `table` descriptor for traits code generation
 */
struct TableEntry {
    /***
     * @brief fully-qualified C++ `NativeTable` name (`::...::FooT`)
     */
    std::string cpp_native_type {};

    /***
     * @brief optional 4-byte root-table file identifier (`""` when unused)
     */
    std::string file_ident {};

    /***
     * @brief recursive minimum slot alignment requirement (`>= 8` and `<= 64`)
     */
    std::size_t min_align { kDefaultSerializedAlign };
};

/***
 * @brief return the `ChannelMode` enumerator identifier string for `mode`
 * @param mode channel classification enumerator
 * @return unqualified `ChannelMode` enumerator name
 */
constexpr std::string_view channelModeName(ChannelModeKind mode) noexcept
{
    switch (mode)
    {
        case ChannelModeKind::Inline:
            return "Inline";
        case ChannelModeKind::RawPool:
            return "RawPool";
        case ChannelModeKind::SerializedPool:
            return "SerializedPool";
    }
    return "SerializedPool";
}

/***
 * @brief check whether `v` is a positive power of two
 * @param v candidate alignment value
 * @return `true` when `v` is a non-zero power of two
 */
bool isPow2(std::size_t v) noexcept
{
    return v != 0 && (v & (v - 1U)) == 0;
}

/***
 * @brief normalize a relative schema path to forward slashes without leading `/` or `./`
 * @param raw raw path string from CLI or `.bfbs`
 * @return normalized relative path string
 */
std::string normalizeSchemaPath(std::string_view raw)
{
    std::string out(raw);
    std::replace(out.begin(), out.end(), '\\', '/');
    while (out.size() >= 2 && out[0] == '.' && out[1] == '/')
    {
        out.erase(0, 2);
    }
    while (!out.empty() && out.front() == '/')
    {
        out.erase(0, 1);
    }
    return out;
}

/***
 * @brief check whether two normalized project-relative schema paths refer to the same file
 * @param decl_file declaration filename recorded in `.bfbs`
 * @param target_source project-relative `--source` path
 * @return `true` when both paths normalize identically
 */
bool matchesSchemaFile(std::string_view decl_file, std::string_view target_source)
{
    const std::string lhs = normalizeSchemaPath(decl_file);
    const std::string rhs = normalizeSchemaPath(target_source);
    return !lhs.empty() && lhs == rhs;
}

/***
 * @brief convert dot-separated FlatBuffers type name to fully-qualified C++ name
 * @param fbs_name dot-separated schema symbol name
 * @return C++ qualified identifier prefixed with `::`
 */
std::string toCppQualifiedName(std::string_view fbs_name)
{
    std::string out = "::";
    out.reserve(fbs_name.size() + 8U);
    for (const char ch: fbs_name)
    {
        if (ch == '.')
        {
            out += "::";
        }
        else
        {
            out.push_back(ch);
        }
    }
    return out;
}

/***
 * @brief build an uppercase C++ include guard from the include-root-relative schema path
 * @param opts CLI options carrying source path, output path, and include search roots
 * @return valid uppercase preprocessor guard macro name
 */
std::string makeIncludeGuard(const CliOptions& opts)
{
    std::string rel = normalizeSchemaPath(opts.source_path);
    for (const std::string& root: opts.include_roots)
    {
        if (rel.size() > root.size() && rel.compare(0U, root.size(), root) == 0
            && rel[root.size()] == '/')
        {
            rel.erase(0U, root.size() + 1U);
            break;
        }
    }
    const std::filesystem::path rel_path(rel);
    const std::string traits_rel = rel_path.has_parent_path()
        ? normalizeSchemaPath(
              (rel_path.parent_path() / opts.output_path.filename()).generic_string()
          )
        : opts.output_path.filename().string();

    std::string guard = "MINIAWARCH_GENERATED__";
    guard.reserve(guard.size() + traits_rel.size() + 4U);
    for (const unsigned char ch: traits_rel)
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

/***
 * @brief escape a byte string for emission as a C++ string literal
 * @param value raw character sequence
 * @return C++-escaped string content without enclosing quotes
 */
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

/***
 * @brief look up an attribute key in a FlatBuffers reflection `KeyValue` vector
 * @param attrs optional reflection attribute vector
 * @param key attribute name to search for
 * @return matching `KeyValue` pointer, or `nullptr` if absent
 */
const reflection::KeyValue* findAttribute(
    const flatbuffers::Vector<flatbuffers::Offset<reflection::KeyValue>>* attrs,
    std::string_view key
)
{
    if (attrs == nullptr)
    {
        return nullptr;
    }
    for (const reflection::KeyValue* kv: *attrs)
    {
        if (kv != nullptr && kv->key() != nullptr && kv->key()->string_view() == key)
        {
            return kv;
        }
    }
    return nullptr;
}

/***
 * @brief parse a positive decimal integer attribute value (such as `force_align`)
 * @param text numeric attribute string
 * @param out destination value updated on success
 * @return `true` when `text` parses to a positive `std::size_t`
 */
bool parsePositiveSize(std::string_view text, std::size_t& out)
{
    if (text.empty())
    {
        return false;
    }
    std::size_t value = 0;
    for (const char ch: text)
    {
        if (ch < '0' || ch > '9')
        {
            return false;
        }
        const std::size_t digit = static_cast<std::size_t>(ch - '0');
        if (value > (std::numeric_limits<std::size_t>::max() - digit) / 10U)
        {
            return false;
        }
        value = value * 10U + digit;
    }
    if (value == 0)
    {
        return false;
    }
    out = value;
    return true;
}

/***
 * @brief recursively compute maximum alignment required by `obj_idx` and its referenced types
 * @param schema verified FlatBuffers reflection schema
 * @param obj_idx index into `schema.objects()`
 * @param visited cycle-guard set of visited object indices
 * @param max_align running maximum alignment in bytes
 * @param error diagnostic message populated on failure
 * @return `true` on valid alignment graph; `false` on malformed or `> 64`-byte alignment
 */
bool computeEffectiveAlign(
    const reflection::Schema& schema,
    std::int32_t obj_idx,
    std::unordered_set<std::int32_t>& visited,
    std::size_t& max_align,
    std::string& error
)
{
    const auto* objects = schema.objects();
    if (objects == nullptr || obj_idx < 0
        || static_cast<std::size_t>(obj_idx) >= static_cast<std::size_t>(objects->size()))
    {
        error = "invalid object index in reflection schema";
        return false;
    }
    if (!visited.insert(obj_idx).second)
    {
        return true;
    }

    const reflection::Object* obj = objects->Get(static_cast<flatbuffers::uoffset_t>(obj_idx));
    if (obj == nullptr || obj->name() == nullptr)
    {
        error = "null object entry in reflection schema";
        return false;
    }

    if (obj->minalign() > 0)
    {
        const std::size_t obj_align = static_cast<std::size_t>(obj->minalign());
        if (!isPow2(obj_align) || obj_align > kMaxSupportedAlign)
        {
            error = "object '" + obj->name()->str() + "' alignment " + std::to_string(obj_align)
                + " exceeds 64-byte cache-line limit";
            return false;
        }
        max_align = std::max(max_align, obj_align);
    }

    const auto* fields = obj->fields();
    if (fields == nullptr)
    {
        return true;
    }

    const auto* enums = schema.enums();
    for (const reflection::Field* field: *fields)
    {
        if (field == nullptr || field->type() == nullptr)
        {
            continue;
        }
        if (const auto* align_attr = findAttribute(field->attributes(), "force_align");
            align_attr != nullptr && align_attr->value() != nullptr)
        {
            std::size_t field_align = 0;
            if (!parsePositiveSize(align_attr->value()->string_view(), field_align)
                || !isPow2(field_align) || field_align > kMaxSupportedAlign)
            {
                error = "field '" + obj->name()->str() + "."
                    + (field->name() != nullptr ? field->name()->str() : std::string("<unnamed>"))
                    + "' has unsupported force_align";
                return false;
            }
            max_align = std::max(max_align, field_align);
        }

        const reflection::Type* type = field->type();
        const reflection::BaseType base = type->base_type();
        const reflection::BaseType elem = type->element();
        if (base == reflection::Obj || elem == reflection::Obj)
        {
            if (!computeEffectiveAlign(schema, type->index(), visited, max_align, error))
            {
                return false;
            }
        }
        else if (
            (base == reflection::Union || elem == reflection::Union) && enums != nullptr
            && type->index() >= 0
            && static_cast<std::size_t>(type->index()) < static_cast<std::size_t>(enums->size())
        )
        {
            const reflection::Enum* union_enum =
                enums->Get(static_cast<flatbuffers::uoffset_t>(type->index()));
            if (union_enum == nullptr || union_enum->values() == nullptr)
            {
                continue;
            }
            for (const reflection::EnumVal* val: *union_enum->values())
            {
                if (val == nullptr || val->union_type() == nullptr)
                {
                    continue;
                }
                const reflection::Type* utype = val->union_type();
                if (utype->base_type() == reflection::Obj
                    && !computeEffectiveAlign(schema, utype->index(), visited, max_align, error))
                {
                    return false;
                }
            }
        }
    }
    return true;
}

/***
 * @brief parse CLI options and report usage errors
 * @param argc argument count
 * @param argv argument vector
 * @param opts destination options structure
 * @return `true` when all required flags are parsed cleanly
 */
bool parseCli(int argc, char** argv, CliOptions& opts)
{
    for (int i = 1; i < argc; ++i)
    {
        const std::string_view arg = argv[i];
        auto requireValue = [&](std::string& dst) -> bool {
            if (i + 1 >= argc)
            {
                std::cerr << "fbs_traits_gen: missing value for " << arg << "\n";
                return false;
            }
            dst = argv[++i];
            return true;
        };

        std::string value;
        if (arg == "--bfbs")
        {
            if (!requireValue(value))
            {
                return false;
            }
            opts.bfbs_path = value;
        }
        else if (arg == "--source")
        {
            if (!requireValue(opts.source_path))
            {
                return false;
            }
        }
        else if (arg == "--generated-header")
        {
            if (!requireValue(opts.generated_header))
            {
                return false;
            }
        }
        else if (arg == "--output")
        {
            if (!requireValue(value))
            {
                return false;
            }
            opts.output_path = value;
        }
        else if (arg == "--include-root")
        {
            if (!requireValue(value))
            {
                return false;
            }
            std::string root = normalizeSchemaPath(value);
            while (!root.empty() && root.back() == '/')
            {
                root.pop_back();
            }
            if (!root.empty() && root != ".")
            {
                opts.include_roots.push_back(std::move(root));
            }
        }
        else
        {
            std::cerr << "fbs_traits_gen: unknown option '" << arg << "'\n";
            return false;
        }
    }

    if (opts.bfbs_path.empty() || opts.source_path.empty() || opts.generated_header.empty()
        || opts.output_path.empty())
    {
        std::cerr << "usage: fbs_traits_gen --bfbs <file.bfbs> --source <file.fbs> "
                     "--generated-header <file_generated.h> --output <file_traits.hpp> "
                     "[--include-root <dir>]...\n";
        return false;
    }

    std::vector<std::string> dedup_roots;
    dedup_roots.reserve(opts.include_roots.size());
    for (const std::string& root: opts.include_roots)
    {
        if (std::find(dedup_roots.begin(), dedup_roots.end(), root) == dedup_roots.end())
        {
            dedup_roots.push_back(root);
        }
    }
    opts.include_roots = std::move(dedup_roots);
    return true;
}

/***
 * @brief load and verify a binary `.bfbs` reflection file
 * @param bfbs_path path to the binary schema file
 * @param bytes destination byte buffer keeping the verified schema alive
 * @return verified `reflection::Schema` pointer, or `nullptr` on I/O or verification failure
 */
const reflection::Schema*
readAndVerifySchema(const std::filesystem::path& bfbs_path, std::vector<std::uint8_t>& bytes)
{
    std::ifstream bfbs_file(bfbs_path, std::ios::binary | std::ios::ate);
    if (!bfbs_file)
    {
        std::cerr << "fbs_traits_gen: failed to open bfbs file '" << bfbs_path.string() << "'\n";
        return nullptr;
    }

    const std::streamsize raw_size = bfbs_file.tellg();
    if (raw_size <= 0
        || static_cast<std::size_t>(raw_size)
            >= static_cast<std::size_t>(FLATBUFFERS_MAX_BUFFER_SIZE))
    {
        std::cerr << "fbs_traits_gen: invalid bfbs size for '" << bfbs_path.string() << "'\n";
        return nullptr;
    }

    bytes.resize(static_cast<std::size_t>(raw_size));
    bfbs_file.seekg(0, std::ios::beg);
    if (!bfbs_file.read(reinterpret_cast<char*>(bytes.data()), raw_size))
    {
        std::cerr << "fbs_traits_gen: failed to read bfbs file '" << bfbs_path.string() << "'\n";
        return nullptr;
    }

    flatbuffers::Verifier verifier(bytes.data(), bytes.size());
    if (!reflection::VerifySchemaBuffer(verifier))
    {
        std::cerr << "fbs_traits_gen: bfbs verification failed for '" << bfbs_path.string()
                  << "'\n";
        return nullptr;
    }

    const reflection::Schema* schema = reflection::GetSchema(bytes.data());
    if (schema == nullptr)
    {
        std::cerr << "fbs_traits_gen: missing schema root in '" << bfbs_path.string() << "'\n";
        return nullptr;
    }
    return schema;
}

/***
 * @brief resolve an included `.fbs` path into its paired `*_traits.hpp` include path
 * @param raw_included included `.fbs` path recorded by `flatc` reflection
 * @param source_path project-relative `.fbs` source path
 * @param include_roots ordered include search roots matching `flatc -I`
 * @return same-directory or include-root-relative `*_traits.hpp` header path
 */
std::string resolveIncludedTraitsHeader(
    std::string_view raw_included,
    std::string_view source_path,
    const std::vector<std::string>& include_roots
)
{
    const std::string norm_inc = normalizeSchemaPath(raw_included);
    const std::string norm_src = normalizeSchemaPath(source_path);
    const std::filesystem::path inc_path(norm_inc);
    const std::filesystem::path src_dir = std::filesystem::path(norm_src).parent_path();

    if (inc_path.parent_path() == src_dir)
    {
        return inc_path.stem().string() + "_traits.hpp";
    }

    std::string rel = norm_inc;
    for (const std::string& root: include_roots)
    {
        if (rel.size() > root.size() && rel.compare(0U, root.size(), root) == 0
            && rel[root.size()] == '/')
        {
            rel.erase(0U, root.size() + 1U);
            break;
        }
    }

    const std::filesystem::path rel_path(rel);
    const std::string traits_name = rel_path.stem().string() + "_traits.hpp";
    if (!rel_path.has_parent_path())
    {
        return traits_name;
    }
    return normalizeSchemaPath((rel_path.parent_path() / traits_name).generic_string());
}

/***
 * @brief collect direct included `*_traits.hpp` headers and validate `--source` against `fbs_files`
 * @param schema verified reflection schema
 * @param source_path project-relative `.fbs` source path
 * @param include_roots ordered include search roots matching `flatc -I`
 * @param out_includes sorted unique list of included `*_traits.hpp` header paths
 * @param has_multi_files output flag set to `true` when the schema includes other `.fbs` files
 * @return `true` on success; `false` when `--source` does not match any `fbs_files` entry
 */
bool collectIncludedTraits(
    const reflection::Schema& schema,
    std::string_view source_path,
    const std::vector<std::string>& include_roots,
    std::vector<std::string>& out_includes,
    bool& has_multi_files
)
{
    has_multi_files = false;
    const auto* fbs_files = schema.fbs_files();
    if (fbs_files == nullptr || fbs_files->size() == 0)
    {
        return true;
    }

    has_multi_files = (fbs_files->size() > 1U);
    bool matched_source = false;
    for (const reflection::SchemaFile* file: *fbs_files)
    {
        if (file == nullptr || file->filename() == nullptr)
        {
            continue;
        }
        if (!matchesSchemaFile(file->filename()->string_view(), source_path))
        {
            continue;
        }
        matched_source = true;
        if (const auto* incs = file->included_filenames(); incs != nullptr)
        {
            for (const flatbuffers::String* inc: *incs)
            {
                if (inc == nullptr || inc->string_view().empty())
                {
                    continue;
                }
                out_includes.push_back(
                    resolveIncludedTraitsHeader(inc->string_view(), source_path, include_roots)
                );
            }
        }
        break;
    }

    if (!matched_source)
    {
        std::cerr << "fbs_traits_gen: source '" << source_path
                  << "' does not match any entry in schema fbs_files\n";
        return false;
    }

    std::sort(out_includes.begin(), out_includes.end());
    out_includes.erase(std::unique(out_includes.begin(), out_includes.end()), out_includes.end());
    return true;
}

/***
 * @brief extract structs and tables declared in `source_path` and validate all schema invariants
 * @param schema verified reflection schema
 * @param source_path project-relative `.fbs` source path
 * @param has_multi_files whether the schema contains included files requiring `declaration_file`
 * @param structs destination struct descriptors
 * @param tables destination table descriptors
 * @return `true` when all types satisfy miniAWARCH wire invariants; `false` on build-time error
 */
bool extractSchemaEntries(
    const reflection::Schema& schema,
    std::string_view source_path,
    bool has_multi_files,
    std::vector<StructEntry>& structs,
    std::vector<TableEntry>& tables
)
{
    const std::string root_table_name =
        (schema.root_table() != nullptr && schema.root_table()->name() != nullptr)
        ? schema.root_table()->name()->str()
        : std::string {};
    const std::string schema_file_ident =
        schema.file_ident() != nullptr ? schema.file_ident()->str() : std::string {};
    if (!schema_file_ident.empty()
        && schema_file_ident.size() != flatbuffers::kFileIdentifierLength)
    {
        std::cerr << "fbs_traits_gen: file_identifier must be exactly 4 bytes\n";
        return false;
    }

    bool root_file_ident_attached = schema_file_ident.empty();
    const auto* objects = schema.objects();
    if (objects == nullptr)
    {
        return true;
    }

    for (flatbuffers::uoffset_t i = 0; i < objects->size(); ++i)
    {
        const reflection::Object* obj = objects->Get(i);
        if (obj == nullptr || obj->name() == nullptr)
        {
            continue;
        }
        const bool has_decl_file =
            (obj->declaration_file() != nullptr && !obj->declaration_file()->string_view().empty());
        if (!has_decl_file && has_multi_files)
        {
            std::cerr << "fbs_traits_gen: object '" << obj->name()->str()
                      << "' lacks declaration_file metadata (pass --bfbs-filenames)\n";
            return false;
        }
        if (has_decl_file
            && !matchesSchemaFile(obj->declaration_file()->string_view(), source_path))
        {
            continue;
        }

        const std::string fbs_name = obj->name()->str();
        const bool has_raw_variable = (findAttribute(obj->attributes(), "raw_variable") != nullptr);

        if (obj->is_struct())
        {
            const std::size_t align =
                obj->minalign() > 0 ? static_cast<std::size_t>(obj->minalign()) : 0U;
            const std::size_t byte_size =
                obj->bytesize() > 0 ? static_cast<std::size_t>(obj->bytesize()) : 0U;
            if (!isPow2(align) || align > kMaxSupportedAlign)
            {
                std::cerr << "fbs_traits_gen: struct '" << fbs_name << "' alignment " << align
                          << " exceeds 64-byte RawPODMessageCpt limit\n";
                return false;
            }
            if (byte_size == 0)
            {
                std::cerr << "fbs_traits_gen: struct '" << fbs_name << "' has zero byte size\n";
                return false;
            }

            const ChannelModeKind mode = (has_raw_variable || byte_size > kInlineThreshold)
                ? ChannelModeKind::RawPool
                : ChannelModeKind::Inline;
            structs.push_back(StructEntry { toCppQualifiedName(fbs_name), has_raw_variable, mode });
        }
        else
        {
            if (has_raw_variable)
            {
                std::cerr << "fbs_traits_gen: attribute 'raw_variable' is only valid on "
                             "FlatBuffers struct, not table '"
                          << fbs_name << "'\n";
                return false;
            }

            std::unordered_set<std::int32_t> visited;
            std::size_t effective_align = kDefaultSerializedAlign;
            std::string align_error;
            if (!computeEffectiveAlign(
                    schema,
                    static_cast<std::int32_t>(i),
                    visited,
                    effective_align,
                    align_error
                ))
            {
                std::cerr << "fbs_traits_gen: " << align_error << "\n";
                return false;
            }

            std::string file_ident;
            if (!schema_file_ident.empty() && fbs_name == root_table_name)
            {
                file_ident = schema_file_ident;
                root_file_ident_attached = true;
            }

            tables.push_back(
                TableEntry { toCppQualifiedName(fbs_name) + "T", file_ident, effective_align }
            );
        }
    }

    if (!root_file_ident_attached)
    {
        std::cerr << "fbs_traits_gen: file_identifier '" << schema_file_ident
                  << "' targets root_type '" << root_table_name
                  << "' declared in an included schema; declare file_identifier in that schema\n";
        return false;
    }
    return true;
}

/***
 * @brief render the generated `*_traits.hpp` header text
 * @param opts CLI options carrying header and output filenames
 * @param included_traits_headers direct included `*_traits.hpp` filenames
 * @param structs extracted struct descriptors
 * @param tables extracted table descriptors
 * @return complete C++20 header source string
 */
std::string renderTraitsHeader(
    const CliOptions& opts,
    const std::vector<std::string>& included_traits_headers,
    const std::vector<StructEntry>& structs,
    const std::vector<TableEntry>& tables
)
{
    const bool has_tables = !tables.empty();
    const bool needs_cstddef = std::any_of(tables.begin(), tables.end(), [](const TableEntry& t) {
        return t.min_align > kDefaultSerializedAlign;
    });

    const std::string guard = makeIncludeGuard(opts);
    std::ostringstream out;
    out << "// automatically generated by fbs_traits_gen, do not modify\n\n";
    out << "#ifndef " << guard << "\n";
    out << "#define " << guard << "\n\n";

    if (needs_cstddef)
    {
        out << "#include <cstddef>\n\n";
    }

    out << "#include \"" << escapeCppString(opts.generated_header) << "\"\n";
    for (const std::string& inc_traits: included_traits_headers)
    {
        out << "#include \"" << escapeCppString(inc_traits) << "\"\n";
    }
    out << "\n";
    out << "#include \"miniawarch/comm/layout.hpp\"\n";
    if (has_tables)
    {
        out << "#include \"miniawarch/comm/serializer.hpp\"\n";
    }

    if (!structs.empty() || !tables.empty())
    {
        out << "\nnamespace mar::comm::layout {\n\n";
        for (const StructEntry& s: structs)
        {
            if (s.raw_variable)
            {
                out << "template<>\n";
                out << "inline constexpr bool is_raw_variable_v<" << s.cpp_type << "> = true;\n";
            }
            out << "template<>\n";
            out << "inline constexpr ChannelMode channel_mode_v<" << s.cpp_type
                << "> = ChannelMode::" << channelModeName(s.mode) << ";\n\n";
        }
        for (const TableEntry& t: tables)
        {
            out << "template<>\n";
            out << "inline constexpr ChannelMode channel_mode_v<" << t.cpp_native_type
                << "> = ChannelMode::SerializedPool;\n\n";
        }
        out << "} // namespace mar::comm::layout\n";
    }

    bool emitted_meta_ns = false;
    for (const TableEntry& t: tables)
    {
        if (t.file_ident.empty() && t.min_align <= kDefaultSerializedAlign)
        {
            continue;
        }
        if (!emitted_meta_ns)
        {
            out << "\nnamespace mar::comm {\n\n";
            emitted_meta_ns = true;
        }
        out << "template<>\n";
        out << "struct FlatBuffersTableMeta<" << t.cpp_native_type << "> {\n";
        if (!t.file_ident.empty())
        {
            out << "    static constexpr const char* getFileID() noexcept\n";
            out << "    {\n";
            out << "        return \"" << escapeCppString(t.file_ident) << "\";\n";
            out << "    }\n";
        }
        if (t.min_align > kDefaultSerializedAlign)
        {
            out << "    static constexpr std::size_t kMinAlignment = " << t.min_align << ";\n";
        }
        out << "};\n\n";
    }
    if (emitted_meta_ns)
    {
        out << "} // namespace mar::comm\n";
    }

    if (!structs.empty() || !tables.empty())
    {
        out << "\n";
        for (const StructEntry& s: structs)
        {
            out << "static_assert(\n";
            out << "    mar::comm::layout::RawPODMessageCpt<" << s.cpp_type << ">,\n";
            out << "    \"FlatBuffers struct must satisfy RawPODMessageCpt\"\n";
            out << ");\n";
            out << "static_assert(\n";
            out << "    mar::comm::layout::getChannelMode<" << s.cpp_type
                << ">() == mar::comm::layout::ChannelMode::" << channelModeName(s.mode)
                << ",\n";
            out << "    \"FlatBuffers struct channel mode mismatch\"\n";
            out << ");\n";
        }
        for (const TableEntry& t: tables)
        {
            out << "static_assert(\n";
            out << "    mar::comm::FlatBuffersNativeTableCpt<" << t.cpp_native_type
                << ">,\n";
            out << "    \"FlatBuffers native table must satisfy FlatBuffersNativeTableCpt\"\n";
            out << ");\n";
            out << "static_assert(\n";
            out << "    mar::comm::layout::getChannelMode<" << t.cpp_native_type
                << ">() == mar::comm::layout::ChannelMode::SerializedPool,\n";
            out << "    \"FlatBuffers table channel mode mismatch\"\n";
            out << ");\n";
        }
    }

    out << "\n#endif // " << guard << "\n";
    return out.str();
}

/***
 * @brief write `content` to `path` only when missing or different to keep rebuilds minimal
 * @param path destination output file path
 * @param content generated text payload
 * @return `true` when the destination file matches `content` on disk
 */
bool writeIfChanged(const std::filesystem::path& path, const std::string& content)
{
    if (std::filesystem::exists(path))
    {
        std::ifstream existing(path, std::ios::binary);
        if (existing)
        {
            std::ostringstream buffer;
            buffer << existing.rdbuf();
            if (buffer.str() == content)
            {
                return true;
            }
        }
    }

    if (path.has_parent_path())
    {
        std::error_code ec;
        std::filesystem::create_directories(path.parent_path(), ec);
        if (ec)
        {
            std::cerr << "fbs_traits_gen: failed to create output directory: " << ec.message()
                      << "\n";
            return false;
        }
    }

    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out)
    {
        std::cerr << "fbs_traits_gen: failed to open output file '" << path.string() << "'\n";
        return false;
    }
    out.write(content.data(), static_cast<std::streamsize>(content.size()));
    if (!out.good())
    {
        std::cerr << "fbs_traits_gen: failed to write output file '" << path.string() << "'\n";
        return false;
    }
    return true;
}

} // namespace

/***
 * @brief CLI entry point generating paired `*_traits.hpp` from a verified `.bfbs` schema
 * @param argc argument count
 * @param argv argument vector
 * @return `0` on success; `1` on invalid input, schema violation, or I/O error
 */
int main(int argc, char** argv)
{
    CliOptions opts;
    if (!parseCli(argc, argv, opts))
    {
        return 1;
    }

    std::vector<std::uint8_t> bytes;
    const reflection::Schema* schema = readAndVerifySchema(opts.bfbs_path, bytes);
    if (schema == nullptr)
    {
        return 1;
    }

    std::vector<std::string> included_traits_headers;
    bool has_multi_files = false;
    if (!collectIncludedTraits(
            *schema,
            opts.source_path,
            opts.include_roots,
            included_traits_headers,
            has_multi_files
        ))
    {
        return 1;
    }

    std::vector<StructEntry> structs;
    std::vector<TableEntry> tables;
    if (!extractSchemaEntries(*schema, opts.source_path, has_multi_files, structs, tables))
    {
        return 1;
    }

    const std::string header = renderTraitsHeader(opts, included_traits_headers, structs, tables);
    return writeIfChanged(opts.output_path, header) ? 0 : 1;
}
