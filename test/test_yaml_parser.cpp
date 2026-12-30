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
#include <array>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <utility>
#include <vector>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/yaml_parser.hpp"
#include "utils.hpp"

namespace {

using mar::test::readFileText;
using mar::test::ScopedTempDir;
using mar::utils::YAMLConfig;

static_assert(std::is_copy_constructible_v<YAMLConfig>);
static_assert(std::is_copy_assignable_v<YAMLConfig>);
static_assert(std::is_nothrow_move_constructible_v<YAMLConfig>);
static_assert(std::is_nothrow_move_assignable_v<YAMLConfig>);

TEST(YamlParserBasicTest, EmptyAndDocumentForms)
{
    YAMLConfig def;
    EXPECT_TRUE(def.empty());
    EXPECT_TRUE(def.getFilePath().empty());
    EXPECT_EQ(def.toString(), "{}\n");
    EXPECT_TRUE(def.getKeys().empty());
    ASSERT_TRUE(def.getRoot().readable());
    EXPECT_TRUE(def.getRoot().is_map());
    EXPECT_EQ(def.getRoot().num_children(), 0U);

    const YAMLConfig from_empty = YAMLConfig::fromString("");
    EXPECT_TRUE(from_empty.empty());

    const YAMLConfig from_comments = YAMLConfig::fromString("# header comment\n   \n# tail\n");
    EXPECT_TRUE(from_comments.empty());

    const YAMLConfig from_empty_doc = YAMLConfig::fromString("---\n");
    EXPECT_TRUE(from_empty_doc.empty());

    const YAMLConfig from_single_doc = YAMLConfig::fromString("---\ncontrol:\n  rate_hz: 500\n");
    EXPECT_FALSE(from_single_doc.empty());
    EXPECT_EQ(from_single_doc.get<int>("control.rate_hz"), 500);
}

TEST(YamlParserBasicTest, AnchorsAliasesAndRejections)
{
    const char* yaml = R"(
defaults: &def
  kp: 12.5
  ki: 0.25

joint0:
  <<: *def
  kd: 0.05

alias_ref: *def
)";
    const YAMLConfig cfg = YAMLConfig::fromString(yaml);
    EXPECT_DOUBLE_EQ(cfg.get<double>("joint0.kp"), 12.5);
    EXPECT_DOUBLE_EQ(cfg.get<double>("joint0.ki"), 0.25);
    EXPECT_DOUBLE_EQ(cfg.get<double>("joint0.kd"), 0.05);
    EXPECT_DOUBLE_EQ(cfg.get<double>("alias_ref.kp"), 12.5);

    /* malformed YAML must throw std::runtime_error */
    EXPECT_THROW((void)YAMLConfig::fromString("bad: [1, 2\n"), std::runtime_error);
    EXPECT_THROW((void)YAMLConfig::fromString("a: : :\n  - [unclosed"), std::runtime_error);

    /* non-mapping roots and multi-document streams must fail fast */
    EXPECT_THROW((void)YAMLConfig::fromString("- 1\n- 2\n- 3\n"), std::runtime_error);
    EXPECT_THROW((void)YAMLConfig::fromString("42\n"), std::runtime_error);
    EXPECT_THROW((void)YAMLConfig::fromString("---\na: 1\n---\nb: 2\n"), std::runtime_error);

    /* missing files and directory paths must fail fast */
    EXPECT_THROW(
        (void)YAMLConfig::fromFile("/nonexistent_miniawarch_dir/config.yaml"),
        std::runtime_error
    );
    ScopedTempDir dir("miniawarch_yaml_dir_reject");
    EXPECT_THROW((void)YAMLConfig::fromFile(dir.path()), std::runtime_error);
}

TEST(YamlParserTypedReadTest, ScalarsSequencesOptionalsAndDefaults)
{
    const char* yaml = R"(
flags:
  b1: true
  b2: True
  b3: TRUE
  b4: false
  b5: False
  b6: FALSE
  quoted_bool: "true"
  bad_bool: yes

nums:
  i8: -128
  u8: 255
  pos: +42
  hex: 0x141
  oct: 0o755
  neg_hex: -0x10
  u64: 18446744073709551615
  f32: 1.5
  f64: +3.141592653589793
  sci: -2.5e-4
  pinf: .inf
  ninf: -.inf
  nan_val: .nan
  quoted_int: "42"
  trailing: 123abc

strings:
  plain: /dev/ttyUSB0
  quoted: "hello: world # test"
  empty_str: ""
  null_tilde: ~
  null_word: null
  null_empty:

arrays:
  empty_vec: []
  ints: [1, 2, 3, 4]
  mat3: [500.0, 0.0, 320.0, 0.0, 500.0, 240.0, 0.0, 0.0, 1.0]
  nested:
    - [1.0, 2.0]
    - [3.0, 4.0, 5.0]
  opt_ints: [10, ~, 30]

sensors:
  - name: imu0
    rate_hz: 1000
  - name: cam0
    rate_hz: 60
)";
    const YAMLConfig cfg = YAMLConfig::fromString(yaml);

    /* bools */
    EXPECT_TRUE(cfg.get<bool>("flags.b1"));
    EXPECT_TRUE(cfg.get<bool>("flags.b2"));
    EXPECT_TRUE(cfg.get<bool>("flags.b3"));
    EXPECT_FALSE(cfg.get<bool>("flags.b4"));
    EXPECT_FALSE(cfg.get<bool>("flags.b5"));
    EXPECT_FALSE(cfg.get<bool>("flags.b6"));
    EXPECT_THROW((void)cfg.get<bool>("flags.quoted_bool"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<bool>("flags.bad_bool"), std::runtime_error);

    /* integers */
    EXPECT_EQ(cfg.get<std::int8_t>("nums.i8"), -128);
    EXPECT_EQ(cfg.get<std::uint8_t>("nums.u8"), 255U);
    EXPECT_EQ(cfg.get<int>("nums.pos"), 42);
    EXPECT_EQ(cfg.get<std::uint32_t>("nums.hex"), 0x141U);
    EXPECT_EQ(cfg.get<std::uint32_t>("nums.oct"), 0755U);
    EXPECT_EQ(cfg.get<int>("nums.neg_hex"), -16);
    EXPECT_EQ(cfg.get<std::uint64_t>("nums.u64"), std::numeric_limits<std::uint64_t>::max());
    EXPECT_THROW((void)cfg.get<std::uint8_t>("nums.i8"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::int8_t>("nums.u8"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("nums.f32"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("nums.quoted_int"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("nums.trailing"), std::runtime_error);

    /* floats */
    EXPECT_FLOAT_EQ(cfg.get<float>("nums.f32"), 1.5F);
    EXPECT_DOUBLE_EQ(cfg.get<double>("nums.f64"), 3.141592653589793);
    EXPECT_DOUBLE_EQ(cfg.get<double>("nums.sci"), -2.5e-4);
    EXPECT_TRUE(std::isinf(cfg.get<double>("nums.pinf")));
    EXPECT_GT(cfg.get<double>("nums.pinf"), 0.0);
    EXPECT_TRUE(std::isinf(cfg.get<double>("nums.ninf")));
    EXPECT_LT(cfg.get<double>("nums.ninf"), 0.0);
    EXPECT_TRUE(std::isnan(cfg.get<double>("nums.nan_val")));
    EXPECT_THROW((void)cfg.get<double>("nums.quoted_int"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("nums.hex"), std::runtime_error);

    /* strings, nulls, and std::optional */
    EXPECT_EQ(cfg.get<std::string>("strings.plain"), "/dev/ttyUSB0");
    EXPECT_EQ(cfg.get<std::string>("strings.quoted"), "hello: world # test");
    EXPECT_EQ(cfg.get<std::string>("strings.empty_str"), "");
    EXPECT_FALSE(cfg.isNull("strings.empty_str"));
    EXPECT_TRUE(cfg.has("strings.null_tilde"));
    EXPECT_TRUE(cfg.isNull("strings.null_tilde"));
    EXPECT_TRUE(cfg.isNull("strings.null_word"));
    EXPECT_TRUE(cfg.isNull("strings.null_empty"));
    EXPECT_THROW((void)cfg.get<std::string>("strings.null_tilde"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("strings.null_word"), std::runtime_error);

    EXPECT_EQ(cfg.get<std::optional<int>>("nums.pos"), std::optional<int>(42));
    EXPECT_EQ(cfg.get<std::optional<int>>("strings.null_tilde"), std::nullopt);
    EXPECT_EQ(cfg.get<std::optional<std::string>>("strings.null_empty"), std::nullopt);
    EXPECT_EQ(cfg.get<std::optional<int>>("missing.path", std::nullopt), std::nullopt);
    EXPECT_THROW((void)cfg.get<std::optional<int>>("missing.path"), std::out_of_range);
    EXPECT_THROW((void)cfg.get<std::optional<int>>("nums.trailing"), std::runtime_error);

    /* vectors and arrays */
    EXPECT_TRUE(cfg.get<std::vector<int>>("arrays.empty_vec").empty());
    EXPECT_EQ(cfg.get<std::vector<int>>("arrays.ints"), (std::vector<int> { 1, 2, 3, 4 }));

    const auto opt_vec = cfg.get<std::vector<std::optional<int>>>("arrays.opt_ints");
    ASSERT_EQ(opt_vec.size(), 3U);
    EXPECT_EQ(opt_vec[0], 10);
    EXPECT_EQ(opt_vec[1], std::nullopt);
    EXPECT_EQ(opt_vec[2], 30);

    const auto mat3 = cfg.get<std::array<double, 9>>("arrays.mat3");
    EXPECT_DOUBLE_EQ(mat3[0], 500.0);
    EXPECT_DOUBLE_EQ(mat3[2], 320.0);
    EXPECT_DOUBLE_EQ(mat3[8], 1.0);
    EXPECT_THROW((void)(cfg.get<std::array<double, 8>>("arrays.mat3")), std::runtime_error);
    EXPECT_THROW((void)(cfg.get<std::array<double, 10>>("arrays.mat3")), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::vector<int>>("nums.pos"), std::runtime_error);

    const auto nested = cfg.get<std::vector<std::vector<double>>>("arrays.nested");
    ASSERT_EQ(nested.size(), 2U);
    EXPECT_EQ(nested[0].size(), 2U);
    EXPECT_EQ(nested[1].size(), 3U);
    EXPECT_DOUBLE_EQ(nested[1][2], 5.0);

    /* sequence index path lookup, boundary guard, and getKeys() */
    EXPECT_EQ(cfg.get<std::string>("sensors.0.name"), "imu0");
    EXPECT_EQ(cfg.get<int>("sensors.1.rate_hz"), 60);
    EXPECT_FALSE(cfg.has("sensors.2.name"));
    EXPECT_FALSE(cfg.has("sensors.18446744073709551615.name"));
    EXPECT_EQ(
        cfg.getKeys(),
        (std::vector<std::string> { "flags", "nums", "strings", "arrays", "sensors" })
    );
    EXPECT_EQ(cfg.getKeys("sensors.0"), (std::vector<std::string> { "name", "rate_hz" }));
    EXPECT_THROW((void)cfg.getKeys("sensors"), std::runtime_error);
    EXPECT_THROW((void)cfg.getKeys("missing"), std::out_of_range);

    /* defaults: missing key returns default, existing invalid key still throws */
    EXPECT_EQ(cfg.get<int>("missing.path", 99), 99);
    EXPECT_EQ(cfg.get<std::string>("nums.pos.sub", "fallback"), "fallback");
    EXPECT_THROW((void)cfg.get<int>("missing.path"), std::out_of_range);
    EXPECT_THROW((void)cfg.get<int>("nums.trailing", 99), std::runtime_error);

    /* invalid path syntax */
    EXPECT_THROW((void)cfg.has(""), std::invalid_argument);
    EXPECT_THROW((void)cfg.has(".nums"), std::invalid_argument);
    EXPECT_THROW((void)cfg.has("nums."), std::invalid_argument);
    EXPECT_THROW((void)cfg.has("nums..pos"), std::invalid_argument);
}

TEST(YamlParserNativeRootTest, DirectRapidYamlConstNodeTraversal)
{
    const char* yaml = R"(
controller:
  primary:
    kp: 12.5
    ki: 0.25
  stages:
    - name: coarse
      gain: 1.0
    - name: fine
      gain: 2.5
  dotted:
    "a.b": "99"
)";
    const YAMLConfig cfg = YAMLConfig::fromString(yaml);

    const ryml::ConstNodeRef root = cfg.getRoot();
    ASSERT_TRUE(root.readable());
    ASSERT_TRUE(root.is_map());

    const ryml::ConstNodeRef ctrl = root.find_child("controller");
    ASSERT_TRUE(ctrl.readable());
    EXPECT_TRUE(ctrl.is_map());
    EXPECT_EQ(ctrl.num_children(), 3U);

    const ryml::ConstNodeRef stages = ctrl.find_child("stages");
    ASSERT_TRUE(stages.readable());
    EXPECT_TRUE(stages.is_seq());
    std::vector<std::string> stage_names;
    for (const ryml::ConstNodeRef item: stages.children())
    {
        const ryml::csubstr val = item["name"].val();
        stage_names.emplace_back(val.str, val.len);
    }
    EXPECT_EQ(stage_names, (std::vector<std::string> { "coarse", "fine" }));

    const ryml::ConstNodeRef dotted = ctrl["dotted"].find_child("a.b");
    ASSERT_TRUE(dotted.readable());
    EXPECT_TRUE(dotted.is_val_quoted());
    EXPECT_EQ(std::string_view(dotted.val().str, dotted.val().len), "99");

    EXPECT_FALSE(ctrl.find_child("absent").readable());
    EXPECT_THROW((void)ctrl.at("absent"), std::runtime_error);
}

TEST(YamlParserMutationTest, OverwriteNullFlagsEraseClearAndAutoCompaction)
{
    /* overwriting parsed empty null (VALNIL) must clear null status cleanly */
    YAMLConfig from_null = YAMLConfig::fromString("empty_null:\nexplicit_null: ~\n");
    EXPECT_TRUE(from_null.isNull("empty_null"));
    EXPECT_TRUE(from_null.isNull("explicit_null"));
    from_null.set("empty_null", 42);
    from_null.set("explicit_null", "active");
    EXPECT_FALSE(from_null.isNull("empty_null"));
    EXPECT_FALSE(from_null.isNull("explicit_null"));
    EXPECT_EQ(from_null.get<int>("empty_null"), 42);
    EXPECT_EQ(from_null.get<std::string>("explicit_null"), "active");

    /* writing null via std::nullopt and std::optional */
    from_null.set("empty_null", std::nullopt);
    EXPECT_TRUE(from_null.isNull("empty_null"));
    from_null.set("empty_null", std::optional<int>(77));
    EXPECT_FALSE(from_null.isNull("empty_null"));
    EXPECT_EQ(from_null.get<int>("empty_null"), 77);
    from_null.set("empty_null", std::optional<int> {});
    EXPECT_TRUE(from_null.isNull("empty_null"));

    YAMLConfig cfg;
    cfg.set("control.pid.kp", 1.25);
    cfg.set("control.pid.ki", 0.05);
    cfg.set("control.enabled", true);
    cfg.set("control.mode", "velocity");
    cfg.set("control.limits", std::array<double, 2> { -10.0, 10.0 });
    cfg.set("control.joints", std::vector<std::string> { "j0", "j1", "j2" });

    EXPECT_DOUBLE_EQ(cfg.get<double>("control.pid.kp"), 1.25);
    EXPECT_TRUE(cfg.get<bool>("control.enabled"));
    EXPECT_EQ(cfg.get<std::string>("control.mode"), "velocity");
    EXPECT_EQ(cfg.get<std::vector<std::string>>("control.joints").size(), 3U);

    /* overwrite type transitions: scalar -> vector -> scalar */
    cfg.set("control.mode", std::vector<int> { 10, 20 });
    EXPECT_EQ(cfg.get<std::vector<int>>("control.mode"), (std::vector<int> { 10, 20 }));
    cfg.set("control.mode", 7);
    EXPECT_EQ(cfg.get<int>("control.mode"), 7);

    /* intermediate scalar and null pointers inside containers fail with strong exception safety */
    EXPECT_THROW(cfg.set("control.mode.child", 1), std::runtime_error);
    EXPECT_EQ(cfg.get<int>("control.mode"), 7);
    const char* null_cstr = nullptr;
    EXPECT_THROW(cfg.set("control.mode", null_cstr), std::invalid_argument);
    EXPECT_THROW(
        cfg.set("control.joints", std::vector<const char*> { "ok", nullptr }),
        std::invalid_argument
    );
    EXPECT_EQ(cfg.get<std::vector<std::string>>("control.joints").size(), 3U);

    /* repeated overwrites trigger automatic internal arena compaction */
    const std::string payload(512U, 'x');
    for (int i = 0; i < 400; ++i)
    {
        cfg.set("churn.value", payload + std::to_string(i));
    }
    EXPECT_EQ(cfg.get<std::string>("churn.value"), payload + "399");
    ASSERT_TRUE(cfg.getRoot().readable());
    EXPECT_LT(cfg.getRoot().tree()->arena_size(), 128U * 1024U);

    /* erase removes only the targeted leaf or subtree */
    EXPECT_TRUE(cfg.erase("control.pid.ki"));
    EXPECT_FALSE(cfg.has("control.pid.ki"));
    EXPECT_TRUE(cfg.has("control.pid.kp"));
    EXPECT_FALSE(cfg.erase("control.pid.ki"));
    EXPECT_THROW((void)cfg.erase(""), std::invalid_argument);

    /* clear removes all root entries and resets arena */
    cfg.clear();
    EXPECT_TRUE(cfg.empty());
    EXPECT_EQ(cfg.getRoot().tree()->arena_size(), 0U);
    EXPECT_FALSE(cfg.has("control.pid.kp"));
}

TEST(YamlParserPersistenceTest, AtomicSaveAndQuotingRoundTrip)
{
    ScopedTempDir dir("miniawarch_yaml_save");
    const std::filesystem::path file = dir.path() / "robot.yaml";

    YAMLConfig cfg;
    cfg.set("bool_t", true);
    cfg.set("bool_f", false);
    cfg.set("int_v", std::int64_t { -9876543210LL });
    cfg.set("uint_v", std::uint64_t { 12345678901234ULL });
    cfg.set("dbl_v", 3.141592653589793);
    cfg.set("pinf", std::numeric_limits<double>::infinity());
    cfg.set("ninf", -std::numeric_limits<double>::infinity());
    cfg.set("nan_v", std::numeric_limits<double>::quiet_NaN());
    cfg.set("str_plain", "robot_alpha");
    cfg.set("str_empty", "");
    cfg.set("str_null", "null");
    cfg.set("str_tilde", "~");
    cfg.set("str_bool", "true");
    cfg.set("str_num", "123");
    cfg.set("str_u64_hex", "0xFFFFFFFFFFFFFFFF");
    cfg.set("str_dash", "-");
    cfg.set("str_dash_item", "- item");
    cfg.set("str_doc_start", "---");
    cfg.set("str_doc_end", "...");
    cfg.set("str_special", "a: b # c");
    cfg.set("null_val", std::nullopt);
    cfg.set("quoted_keys.true", 1);
    cfg.set("quoted_keys.123", 2);
    cfg.set("quoted_keys.a:b", 3);
    cfg.set("vec_v", std::vector<int> { 1, 2, 3 });
    cfg.set("arr_v", std::array<double, 3> { 0.1, 0.2, 0.3 });

    /* invalid save targets fail fast */
    EXPECT_THROW(cfg.save(), std::runtime_error);
    EXPECT_THROW(cfg.save(std::filesystem::path {}), std::invalid_argument);
    EXPECT_THROW(cfg.save(dir.path() / ""), std::invalid_argument);
    EXPECT_THROW(cfg.save(dir.path()), std::runtime_error);
    EXPECT_THROW(cfg.save(dir.path() / "no_such_subdir" / "x.yaml"), std::runtime_error);

    cfg.save(file);

    /* verify no stray temp files remain in target directory */
    int file_count = 0;
    for (const auto& entry: std::filesystem::directory_iterator(dir.path()))
    {
        EXPECT_EQ(entry.path().filename(), "robot.yaml");
        ++file_count;
    }
    EXPECT_EQ(file_count, 1);

    const YAMLConfig loaded = YAMLConfig::fromFile(file);
    EXPECT_EQ(loaded.getFilePath(), file);
    EXPECT_TRUE(loaded.get<bool>("bool_t"));
    EXPECT_FALSE(loaded.get<bool>("bool_f"));
    EXPECT_EQ(loaded.get<std::int64_t>("int_v"), -9876543210LL);
    EXPECT_EQ(loaded.get<std::uint64_t>("uint_v"), 12345678901234ULL);
    EXPECT_DOUBLE_EQ(loaded.get<double>("dbl_v"), 3.141592653589793);
    EXPECT_TRUE(std::isinf(loaded.get<double>("pinf")));
    EXPECT_GT(loaded.get<double>("pinf"), 0.0);
    EXPECT_TRUE(std::isinf(loaded.get<double>("ninf")));
    EXPECT_LT(loaded.get<double>("ninf"), 0.0);
    EXPECT_TRUE(std::isnan(loaded.get<double>("nan_v")));
    EXPECT_EQ(loaded.get<std::string>("str_plain"), "robot_alpha");
    EXPECT_EQ(loaded.get<std::string>("str_empty"), "");
    EXPECT_EQ(loaded.get<std::string>("str_null"), "null");
    EXPECT_EQ(loaded.get<std::string>("str_tilde"), "~");
    EXPECT_EQ(loaded.get<std::string>("str_bool"), "true");
    EXPECT_EQ(loaded.get<std::string>("str_num"), "123");
    EXPECT_EQ(loaded.get<std::string>("str_u64_hex"), "0xFFFFFFFFFFFFFFFF");
    EXPECT_EQ(loaded.get<std::string>("str_dash"), "-");
    EXPECT_EQ(loaded.get<std::string>("str_dash_item"), "- item");
    EXPECT_EQ(loaded.get<std::string>("str_doc_start"), "---");
    EXPECT_EQ(loaded.get<std::string>("str_doc_end"), "...");
    EXPECT_EQ(loaded.get<std::string>("str_special"), "a: b # c");
    EXPECT_TRUE(loaded.isNull("null_val"));
    EXPECT_EQ(loaded.get<int>("quoted_keys.true"), 1);
    EXPECT_EQ(loaded.get<int>("quoted_keys.123"), 2);
    EXPECT_EQ(loaded.get<int>("quoted_keys.a:b"), 3);
    EXPECT_EQ(loaded.get<std::vector<int>>("vec_v"), (std::vector<int> { 1, 2, 3 }));
    const auto arr = loaded.get<std::array<double, 3>>("arr_v");
    EXPECT_DOUBLE_EQ(arr[0], 0.1);
    EXPECT_DOUBLE_EQ(arr[1], 0.2);
    EXPECT_DOUBLE_EQ(arr[2], 0.3);

    /* verify bound save() overwrites existing file atomically */
    YAMLConfig bound = YAMLConfig::fromFile(file);
    bound.set("int_v", 777);
    bound.save();
    EXPECT_NE(readFileText(file).find("777"), std::string::npos);
    EXPECT_EQ(YAMLConfig::fromFile(file).get<int>("int_v"), 777);
}

TEST(YamlParserValueSemanticsTest, CopyMoveAndConcurrentConstReads)
{
    ScopedTempDir dir("miniawarch_yaml_val");
    const std::filesystem::path file = dir.path() / "val.yaml";

    YAMLConfig original = YAMLConfig::fromString(
        "counter: 42\ngains: [1.0, 2.0, 3.0]\npid:\n  kp: 5.0\n  ki: 0.2\n  kd: 0.01\n"
    );
    original.save(file);
    YAMLConfig loaded = YAMLConfig::fromFile(file);

    /* deep copy produces an independent tree */
    YAMLConfig copy = loaded;
    copy.set("counter", 100);
    EXPECT_EQ(loaded.get<int>("counter"), 42);
    EXPECT_EQ(copy.get<int>("counter"), 100);
    EXPECT_EQ(copy.getFilePath(), file);

    /* move transfers state and leaves moved-from instance safely reusable */
    YAMLConfig moved(std::move(loaded));
    EXPECT_EQ(moved.getFilePath(), file);
    EXPECT_EQ(moved.get<int>("counter"), 42);
    EXPECT_TRUE(loaded.empty());
    EXPECT_FALSE(loaded.getRoot().readable());
    EXPECT_FALSE(loaded.has("counter"));
    EXPECT_EQ(loaded.get<int>("counter", -1), -1);
    EXPECT_EQ(loaded.toString(), "{}\n");
    EXPECT_TRUE(loaded.getKeys().empty());
    loaded.set("reused", 9);
    EXPECT_TRUE(loaded.getRoot().readable());
    EXPECT_EQ(loaded.get<int>("reused"), 9);

    /* concurrent lock-free reads on const YAMLConfig */
    const YAMLConfig& shared_cfg = moved;
    std::vector<std::thread> readers;
    readers.reserve(4U);
    for (int t = 0; t < 4; ++t)
    {
        readers.emplace_back([&shared_cfg]() {
            for (int iter = 0; iter < 500; ++iter)
            {
                EXPECT_EQ(shared_cfg.get<int>("counter"), 42);
                const auto g = shared_cfg.get<std::array<double, 3>>("gains");
                EXPECT_DOUBLE_EQ(g[0], 1.0);
                EXPECT_DOUBLE_EQ(g[2], 3.0);
                EXPECT_DOUBLE_EQ(shared_cfg.get<double>("pid.kp"), 5.0);
                EXPECT_TRUE(shared_cfg.getRoot().readable());
                EXPECT_EQ(shared_cfg.get<int>("absent", -1), -1);
            }
        });
    }
    for (auto& th: readers)
    {
        th.join();
    }
}

TEST(YamlParserSequencePathTest, SequenceWriteReadErrorsAndNodePathFormatting)
{
    const char* yaml = R"(
sensors:
  - name: imu0
    rate_hz: 1000
  - name: cam0
    rate_hz: 60
nums: [10, 20, 30]
opt_nums: [10, ~, 30]
scalar: 7
)";
    YAMLConfig cfg = YAMLConfig::fromString(yaml);

    /* valid writes through sequence indices (nested map field, new map field, direct element) */
    cfg.set("sensors.0.name", "imu_updated");
    cfg.set("sensors.0.calibrated", true);
    cfg.set("nums.1", 99);
    cfg.set("nums.2", std::string_view("hello"));

    EXPECT_EQ(cfg.get<std::string>("sensors.0.name"), "imu_updated");
    EXPECT_TRUE(cfg.get<bool>("sensors.0.calibrated"));
    EXPECT_EQ(cfg.get<int>("nums.0"), 10);
    EXPECT_EQ(cfg.get<int>("nums.1"), 99);
    EXPECT_EQ(cfg.get<std::string>("nums.2"), "hello");

    /* non-integer, negative, and overflowing sequence indices fail cleanly on read and write */
    EXPECT_FALSE(cfg.has("sensors.abc.name"));
    EXPECT_FALSE(cfg.has("sensors.-1.name"));
    EXPECT_FALSE(cfg.has("nums.99999999999999999999999999999"));
    EXPECT_THROW(cfg.set("sensors.abc.name", "x"), std::runtime_error);
    EXPECT_THROW(cfg.set("sensors.-1.name", "x"), std::runtime_error);
    EXPECT_THROW(cfg.set("sensors.99999999999999999999999999999.name", "x"), std::runtime_error);
    EXPECT_THROW(cfg.set("nums.abc", 1), std::runtime_error);
    EXPECT_THROW(cfg.set("nums.-1", 1), std::runtime_error);
    EXPECT_THROW(cfg.set("nums.99999999999999999999999999999", 1), std::runtime_error);
    EXPECT_THROW(cfg.set("nums.18446744073709551615", 1), std::runtime_error);

    /* out-of-range sequence index throws std::out_of_range */
    EXPECT_THROW(cfg.set("sensors.99.name", "x"), std::out_of_range);
    EXPECT_THROW(cfg.set("nums.99", 1), std::out_of_range);

    /* traversing through a scalar sequence element or scalar mapping value fails fast */
    EXPECT_THROW(cfg.set("nums.0.sub", 1), std::runtime_error);
    EXPECT_THROW(cfg.set("scalar.sub", 1), std::runtime_error);
    EXPECT_EQ(cfg.get<int>("nums.0"), 10);
    EXPECT_EQ(cfg.get<int>("scalar"), 7);

    /* sequence element erase */
    EXPECT_TRUE(cfg.erase("nums.0"));
    EXPECT_EQ(cfg.get<int>("nums.0"), 99);

    /* formatNodePath formats sequence children in error messages and <root> on root/empty/NONE */
    try
    {
        (void)cfg.get<int>("opt_nums.1");
        FAIL() << "expected std::runtime_error";
    } catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string(e.what()).find("opt_nums.1"), std::string::npos);
    }

    try
    {
        (void)cfg.get<int>("sensors.0.name");
        FAIL() << "expected std::runtime_error";
    } catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string(e.what()).find("sensors.0.name"), std::string::npos);
    }

    namespace detail = mar::utils::details::yaml_parser;
    const ryml::ConstNodeRef root = cfg.getRoot();
    EXPECT_EQ(detail::formatNodePath(*root.tree(), root.id()), "<root>");
    EXPECT_EQ(detail::formatNodePath(*root.tree(), ryml::NONE), "<root>");
    ryml::Tree empty_tree;
    EXPECT_EQ(detail::formatNodePath(empty_tree, ryml::NONE), "<root>");

    ryml::id_type seq_idx = 0;
    EXPECT_FALSE(detail::parseSeqIndex("", seq_idx));
    int parsed_i = 0;
    EXPECT_FALSE(detail::parseIntScalar("", parsed_i));
    double parsed_d = 0.0;
    EXPECT_FALSE(detail::parseFloatScalar("", parsed_d));
    EXPECT_TRUE(detail::toStringView(ryml::csubstr {}).empty());
}

TEST(YamlParserNumericBoundaryTest, IntFloatBoolAndContainerMismatchBoundaries)
{
    const char* yaml = R"(
i64_min: -9223372036854775808
i64_max: 9223372036854775807
u64_max: 18446744073709551615
i64_over: 9223372036854775808
i64_under: -9223372036854775809
u64_over: 18446744073709551616
neg_one: -1
neg_hex_one: -0x1

i8_hex_max: 0x7F
i8_hex_over: 0x80
i8_hex_min: -0x80
i8_hex_under: -0x81
i64_hex_max: 0x7FFFFFFFFFFFFFFF
i64_hex_min: -0x8000000000000000
i64_hex_over: 0x8000000000000000
i64_hex_under: -0x8000000000000001
u64_hex_max: 0xFFFFFFFFFFFFFFFF
hex_huge: 0x10000000000000000
upper_hex: 0X1A
upper_oct: 0O77
bare_hex: 0x
bare_oct: 0o
bad_hex: 0x1G
bad_oct: 0o89
plus_only: +
plus_minus: +-5
neg_plus: -+5
double_plus: ++5
alpha: abc

f_inf1: .Inf
f_inf2: .INF
f_pinf1: +.inf
f_pinf2: +.Inf
f_pinf3: +.INF
f_ninf1: -.Inf
f_ninf2: -.INF
f_nan1: .NaN
f_nan2: .NAN
f_dot_pos: .5
f_dot_neg: -.5
f_plus_plus: ++1.0
f_plus_minus: +-1.0
f_neg_neg: --1.0
f_hex_upper: 0X1.0
f_neg_hex: -0x1.0
f_neg_hex_upper: -0X1.0
f_bare_inf: inf
f_bare_nan: nan
f_bad_trail: 1.5abc
f_overflow: 1e500

seq_val: [1, 2]
map_val:
  k: 1
null_val: ~
)";
    const YAMLConfig cfg = YAMLConfig::fromString(yaml);

    /* signed/unsigned 64-bit decimal boundaries */
    EXPECT_EQ(cfg.get<std::int64_t>("i64_min"), std::numeric_limits<std::int64_t>::min());
    EXPECT_EQ(cfg.get<std::int64_t>("i64_max"), std::numeric_limits<std::int64_t>::max());
    EXPECT_EQ(cfg.get<std::uint64_t>("u64_max"), std::numeric_limits<std::uint64_t>::max());
    EXPECT_THROW((void)cfg.get<std::int64_t>("i64_over"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::int64_t>("i64_under"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::uint64_t>("u64_over"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::uint64_t>("neg_one"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::uint8_t>("neg_hex_one"), std::runtime_error);

    /* hex/octal signed & unsigned boundaries and malformed forms */
    EXPECT_EQ(cfg.get<std::int8_t>("i8_hex_max"), 127);
    EXPECT_EQ(cfg.get<std::uint8_t>("i8_hex_over"), 128U);
    EXPECT_THROW((void)cfg.get<std::int8_t>("i8_hex_over"), std::runtime_error);
    EXPECT_EQ(cfg.get<std::int8_t>("i8_hex_min"), -128);
    EXPECT_THROW((void)cfg.get<std::int8_t>("i8_hex_under"), std::runtime_error);

    EXPECT_EQ(cfg.get<std::int64_t>("i64_hex_max"), std::numeric_limits<std::int64_t>::max());
    EXPECT_EQ(cfg.get<std::int64_t>("i64_hex_min"), std::numeric_limits<std::int64_t>::min());
    EXPECT_THROW((void)cfg.get<std::int64_t>("i64_hex_over"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::int64_t>("i64_hex_under"), std::runtime_error);
    EXPECT_EQ(cfg.get<std::uint64_t>("u64_hex_max"), std::numeric_limits<std::uint64_t>::max());
    EXPECT_THROW((void)cfg.get<std::uint64_t>("hex_huge"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::int64_t>("hex_huge"), std::runtime_error);

    EXPECT_EQ(cfg.get<int>("upper_hex"), 0x1A);
    EXPECT_EQ(cfg.get<int>("upper_oct"), 077);
    EXPECT_THROW((void)cfg.get<int>("bare_hex"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("bare_oct"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("bad_hex"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("bad_oct"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("plus_only"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("plus_minus"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("neg_plus"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("double_plus"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("alpha"), std::runtime_error);

    /* float spellings and malformed floats */
    EXPECT_TRUE(std::isinf(cfg.get<double>("f_inf1")) && cfg.get<double>("f_inf1") > 0.0);
    EXPECT_TRUE(std::isinf(cfg.get<double>("f_inf2")) && cfg.get<double>("f_inf2") > 0.0);
    EXPECT_TRUE(std::isinf(cfg.get<double>("f_pinf1")) && cfg.get<double>("f_pinf1") > 0.0);
    EXPECT_TRUE(std::isinf(cfg.get<double>("f_pinf2")) && cfg.get<double>("f_pinf2") > 0.0);
    EXPECT_TRUE(std::isinf(cfg.get<double>("f_pinf3")) && cfg.get<double>("f_pinf3") > 0.0);
    EXPECT_TRUE(std::isinf(cfg.get<double>("f_ninf1")) && cfg.get<double>("f_ninf1") < 0.0);
    EXPECT_TRUE(std::isinf(cfg.get<double>("f_ninf2")) && cfg.get<double>("f_ninf2") < 0.0);
    EXPECT_TRUE(std::isnan(cfg.get<double>("f_nan1")));
    EXPECT_TRUE(std::isnan(cfg.get<double>("f_nan2")));
    EXPECT_DOUBLE_EQ(cfg.get<double>("f_dot_pos"), 0.5);
    EXPECT_DOUBLE_EQ(cfg.get<double>("f_dot_neg"), -0.5);

    EXPECT_THROW((void)cfg.get<double>("plus_only"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_plus_plus"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_plus_minus"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_neg_neg"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_hex_upper"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_neg_hex"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_neg_hex_upper"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_bare_inf"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_bare_nan"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_bad_trail"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("f_overflow"), std::runtime_error);

    /* container and null type mismatches */
    EXPECT_FALSE(cfg.isNull("seq_val"));
    EXPECT_FALSE(cfg.isNull("map_val"));
    EXPECT_FALSE(cfg.isNull("nonexistent"));
    EXPECT_THROW((void)cfg.get<bool>("seq_val"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<bool>("null_val"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<int>("seq_val"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("seq_val"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<double>("null_val"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::string>("seq_val"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::string>("map_val"), std::runtime_error);
    EXPECT_THROW((void)cfg.get<std::vector<int>>("map_val"), std::runtime_error);
    EXPECT_THROW((void)(cfg.get<std::array<int, 2>>("neg_one")), std::runtime_error);
}

TEST(YamlParserStructuralEdgeTest, StreamsCompactionNilCloningQuotingAndSaveFailures)
{
    /* empty document markers and non-mapping root rejections in stream and plain forms */
    EXPECT_TRUE(YAMLConfig::fromString("---\n...\n").empty());
    EXPECT_THROW((void)YAMLConfig::fromString("\"\"\n"), std::runtime_error);
    EXPECT_THROW((void)YAMLConfig::fromString("---\n- 1\n- 2\n"), std::runtime_error);
    EXPECT_THROW((void)YAMLConfig::fromString("---\n42\n"), std::runtime_error);
    EXPECT_THROW((void)YAMLConfig::fromString("---\n\"\"\n"), std::runtime_error);

    /* stream unwrapping and auto-compaction preserve quoted keys, sequences, and nil/null nodes */
    const char* stream_yaml = R"(---
"quoted.key": "quoted val"
plain_key: 42
nil_empty:
nil_word: null
nil_tilde: ~
seq_items:
  - 1
  - ~
  - "item"
)";
    YAMLConfig stream_cfg = YAMLConfig::fromString(stream_yaml);
    EXPECT_EQ(stream_cfg.get<int>("plain_key"), 42);
    EXPECT_TRUE(stream_cfg.isNull("nil_empty"));
    EXPECT_TRUE(stream_cfg.isNull("nil_word"));
    EXPECT_TRUE(stream_cfg.isNull("nil_tilde"));
    EXPECT_EQ(stream_cfg.get<std::string>("seq_items.2"), "item");

    /* trigger auto-compaction on stream_cfg to exercise cloneSubtree on nil/quoted/seq nodes */
    const std::string churn_payload(512U, 'z');
    for (int i = 0; i < 300; ++i)
    {
        stream_cfg.set("churn", churn_payload + std::to_string(i));
    }
    EXPECT_TRUE(stream_cfg.isNull("nil_empty"));
    EXPECT_TRUE(stream_cfg.isNull("nil_word"));
    EXPECT_TRUE(stream_cfg.isNull("nil_tilde"));
    EXPECT_EQ(stream_cfg.get<int>("plain_key"), 42);
    EXPECT_EQ(stream_cfg.get<std::string>("seq_items.2"), "item");
    const ryml::ConstNodeRef quoted_node = stream_cfg.getRoot().find_child("quoted.key");
    ASSERT_TRUE(quoted_node.readable());
    EXPECT_TRUE(quoted_node.is_key_quoted());
    EXPECT_TRUE(quoted_node.is_val_quoted());
    EXPECT_EQ(std::string_view(quoted_node.val().str, quoted_node.val().len), "quoted val");

    /* auto-compaction when all keys have been erased hits live == 0 and empty compactTree */
    YAMLConfig empty_compact;
    empty_compact.set("big", std::string(70U * 1024U, 'a'));
    EXPECT_TRUE(empty_compact.erase("big"));
    EXPECT_TRUE(empty_compact.empty());
    EXPECT_EQ(empty_compact.getRoot().tree()->arena_size(), 0U);

    /* getKeys and erase on moved-from instance */
    YAMLConfig src = YAMLConfig::fromString("a: 1\n");
    YAMLConfig dst(std::move(src));
    EXPECT_THROW((void)src.getKeys("nonexistent"), std::out_of_range);
    EXPECT_THROW((void)dst.getKeys(".bad"), std::invalid_argument);
    EXPECT_FALSE(src.erase("a"));

    /* stringNeedsQuoting edge characters, float writes, and std::optional<const char*> */
    YAMLConfig qcfg;
    qcfg.set("s_lspace", " lead");
    qcfg.set("s_rspace", "trail ");
    qcfg.set("s_ltab", "\tlead");
    qcfg.set("s_rtab", "trail\t");
    qcfg.set("s_null_cap", "Null");
    qcfg.set("s_null_up", "NULL");
    qcfg.set("s_float", "3.14");
    qcfg.set("s_inf", ".inf");
    qcfg.set("s_newline", "line1\nline2");
    const std::vector<std::string> specials {
        "a#b", "a\"b", "a'b", "a[b", "a]b", "a{b", "a}b", "a,b", "a&b",
        "a*b", "a!b",  "a|b", "a>b", "a%b", "a@b", "a`b", "a?b", "a\\b",
    };
    qcfg.set("s_specials", specials);
    qcfg.set("f32_v", 2.25F);
    qcfg.set("opt_cstr_ok", std::optional<const char*> { "opt_val" });
    qcfg.set("opt_cstr_none", std::optional<const char*> { std::nullopt });
    EXPECT_THROW(
        qcfg.set("opt_cstr_null", std::optional<const char*> { nullptr }),
        std::invalid_argument
    );

    const YAMLConfig reparsed = YAMLConfig::fromString(qcfg.toString());
    EXPECT_EQ(reparsed.get<std::string>("s_lspace"), " lead");
    EXPECT_EQ(reparsed.get<std::string>("s_rspace"), "trail ");
    EXPECT_EQ(reparsed.get<std::string>("s_ltab"), "\tlead");
    EXPECT_EQ(reparsed.get<std::string>("s_rtab"), "trail\t");
    EXPECT_EQ(reparsed.get<std::string>("s_null_cap"), "Null");
    EXPECT_EQ(reparsed.get<std::string>("s_null_up"), "NULL");
    EXPECT_EQ(reparsed.get<std::string>("s_float"), "3.14");
    EXPECT_EQ(reparsed.get<std::string>("s_inf"), ".inf");
    EXPECT_EQ(reparsed.get<std::string>("s_newline"), "line1\nline2");
    EXPECT_EQ(reparsed.get<std::vector<std::string>>("s_specials"), specials);
    EXPECT_FLOAT_EQ(reparsed.get<float>("f32_v"), 2.25F);
    EXPECT_EQ(reparsed.get<std::string>("opt_cstr_ok"), "opt_val");
    EXPECT_TRUE(reparsed.isNull("opt_cstr_none"));

    /* DEL (0x7F) hits quoting guard cleanly in-memory */
    qcfg.set("s_del", std::string(1U, '\x7F'));
    EXPECT_EQ(qcfg.get<std::string>("s_del"), std::string(1U, '\x7F'));

    /* save() invalid filenames ('.', '..'), regular file as parent, and malformed file parse */
    ScopedTempDir dir("miniawarch_yaml_edge_save");
    EXPECT_THROW(qcfg.save(dir.path() / "."), std::invalid_argument);
    EXPECT_THROW(qcfg.save(dir.path() / ".."), std::invalid_argument);

    const std::filesystem::path blocker = dir.path() / "not_a_dir";
    {
        std::ofstream ofs(blocker, std::ios::binary);
        ofs << "bad: [1, 2\n";
    }
    EXPECT_THROW(qcfg.save(blocker / "out.yaml"), std::runtime_error);
    EXPECT_THROW((void)YAMLConfig::fromFile(blocker), std::runtime_error);

    /* Multiline literal and folded block scalars survive document unwrap and compaction */
    const std::string block_yaml =
        "---\n"
        "literal: |\n"
        "  line_one\n"
        "  line_two\n"
        "folded: >\n"
        "  part_a\n"
        "  part_b\n";
    YAMLConfig block_cfg = YAMLConfig::fromString(block_yaml);
    for (int i = 0; i < 64; ++i)
    {
        block_cfg.set("churn", std::string(64U, static_cast<char>('a' + (i % 26))));
    }
    const std::string dumped = block_cfg.toString();
    const YAMLConfig reloaded = YAMLConfig::fromString(dumped);
    EXPECT_EQ(reloaded.get<std::string>("literal"), "line_one\nline_two\n");
    EXPECT_EQ(reloaded.get<std::string>("folded"), "part_a part_b\n");
}

} // namespace
