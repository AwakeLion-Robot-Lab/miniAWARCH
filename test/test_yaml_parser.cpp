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
#include <atomic>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <limits>
#include <mutex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH headers
#include "miniawarch/utils/yaml_parser.hpp"
#include "utils.hpp"

namespace {

using miniawarch::test::ScopedTempDir;
using miniawarch::test::readFileText;
using miniawarch::utils::YamlConfig;

void writeFileText(const std::filesystem::path& path, std::string_view text)
{
    std::ofstream ofs(path, std::ios::out | std::ios::binary | std::ios::trunc);
    ASSERT_TRUE(ofs.is_open()) << "failed to open for write: " << path;
    ofs.write(text.data(), static_cast<std::streamsize>(text.size()));
    ASSERT_TRUE(ofs.good()) << "failed to write: " << path;
}

TEST(YamlParserBasicTest, EmptyAndDocumentForms)
{
    YamlConfig def;
    EXPECT_TRUE(def.empty());
    EXPECT_TRUE(def.filePath().empty());
    EXPECT_EQ(def.toString(), "{}\n");
    EXPECT_TRUE(def.keys().empty());

    const YamlConfig from_empty = YamlConfig::fromString("");
    EXPECT_TRUE(from_empty.empty());

    const YamlConfig from_comments = YamlConfig::fromString("# header comment\n   \n# tail\n");
    EXPECT_TRUE(from_comments.empty());

    const YamlConfig from_empty_doc = YamlConfig::fromString("---\n");
    EXPECT_TRUE(from_empty_doc.empty());

    const YamlConfig from_single_doc = YamlConfig::fromString("---\ncontrol:\n  rate_hz: 500\n");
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
    const YamlConfig cfg = YamlConfig::fromString(yaml);
    EXPECT_DOUBLE_EQ(cfg.get<double>("joint0.kp"), 12.5);
    EXPECT_DOUBLE_EQ(cfg.get<double>("joint0.ki"), 0.25);
    EXPECT_DOUBLE_EQ(cfg.get<double>("joint0.kd"), 0.05);
    EXPECT_DOUBLE_EQ(cfg.get<double>("alias_ref.kp"), 12.5);

    /* malformed YAML must throw std::runtime_error instead of aborting */
    EXPECT_THROW((void)YamlConfig::fromString("bad: [1, 2\n"), std::runtime_error);
    EXPECT_THROW((void)YamlConfig::fromString("a: : :\n  - [unclosed"), std::runtime_error);

    /* non-mapping roots and multi-document streams must fail fast */
    EXPECT_THROW((void)YamlConfig::fromString("- 1\n- 2\n- 3\n"), std::runtime_error);
    EXPECT_THROW((void)YamlConfig::fromString("42\n"), std::runtime_error);
    EXPECT_THROW((void)YamlConfig::fromString("---\na: 1\n---\nb: 2\n"), std::runtime_error);

    /* missing file must fail fast */
    EXPECT_THROW(
        (void)YamlConfig::fromFile("/nonexistent_miniawarch_dir/config.yaml"),
        std::runtime_error
    );
}

TEST(YamlParserTypedReadTest, ScalarsSequencesAndDefaults)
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

sensors:
  - name: imu0
    rate_hz: 1000
  - name: cam0
    rate_hz: 60
)";
    const YamlConfig cfg = YamlConfig::fromString(yaml);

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

    /* strings and nulls */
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

    /* vectors and arrays */
    EXPECT_TRUE(cfg.get<std::vector<int>>("arrays.empty_vec").empty());
    EXPECT_EQ(cfg.get<std::vector<int>>("arrays.ints"), (std::vector<int> { 1, 2, 3, 4 }));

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

    /* sequence index path lookup and keys() */
    EXPECT_EQ(cfg.get<std::string>("sensors.0.name"), "imu0");
    EXPECT_EQ(cfg.get<int>("sensors.1.rate_hz"), 60);
    EXPECT_FALSE(cfg.has("sensors.2.name"));
    EXPECT_EQ(
        cfg.keys(),
        (std::vector<std::string> { "flags", "nums", "strings", "arrays", "sensors" })
    );
    EXPECT_EQ(cfg.keys("sensors.0"), (std::vector<std::string> { "name", "rate_hz" }));
    EXPECT_THROW((void)cfg.keys("sensors"), std::runtime_error);
    EXPECT_THROW((void)cfg.keys("missing"), std::out_of_range);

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

TEST(YamlParserMutationTest, SetEraseClearAndArenaLifetime)
{
    YamlConfig cfg;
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

    /* overwrite type transitions: scalar -> vector -> scalar, map -> scalar */
    cfg.set("control.mode", std::vector<int> { 10, 20 });
    EXPECT_EQ(cfg.get<std::vector<int>>("control.mode"), (std::vector<int> { 10, 20 }));
    cfg.set("control.mode", 7);
    EXPECT_EQ(cfg.get<int>("control.mode"), 7);

    /* intermediate scalar cannot be traversed as mapping */
    EXPECT_THROW(cfg.set("control.mode.child", 1), std::runtime_error);
    EXPECT_EQ(cfg.get<int>("control.mode"), 7);

    /* stress arena growth/relocation with temporary strings */
    for (int i = 0; i < 400; ++i)
    {
        std::string key = "stress.k" + std::to_string(i);
        std::string val = "payload_value_" + std::to_string(i) + "_with_padding";
        cfg.set(key, val);
    }
    EXPECT_EQ(cfg.get<std::string>("stress.k0"), "payload_value_0_with_padding");
    EXPECT_EQ(cfg.get<std::string>("stress.k399"), "payload_value_399_with_padding");

    /* erase removes only the targeted leaf or subtree */
    EXPECT_TRUE(cfg.erase("control.pid.ki"));
    EXPECT_FALSE(cfg.has("control.pid.ki"));
    EXPECT_TRUE(cfg.has("control.pid.kp"));
    EXPECT_FALSE(cfg.erase("control.pid.ki"));

    EXPECT_TRUE(cfg.erase("stress"));
    EXPECT_FALSE(cfg.has("stress"));
    EXPECT_FALSE(cfg.has("stress.k0"));
    EXPECT_TRUE(cfg.has("control.pid.kp"));
    EXPECT_THROW((void)cfg.erase(""), std::invalid_argument);

    /* clear removes all root entries */
    cfg.clear();
    EXPECT_TRUE(cfg.empty());
    EXPECT_FALSE(cfg.has("control.pid.kp"));
}

TEST(YamlParserPersistenceTest, AtomicSaveAndRoundTrip)
{
    ScopedTempDir dir("miniawarch_yaml_save");
    const std::filesystem::path file = dir.path() / "robot.yaml";

    YamlConfig cfg;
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
    cfg.set("str_special", "a: b # c");
    cfg.set("vec_v", std::vector<int> { 1, 2, 3 });
    cfg.set("arr_v", std::array<double, 3> { 0.1, 0.2, 0.3 });

    /* saving without a bound path fails fast */
    EXPECT_THROW(cfg.save(), std::runtime_error);
    EXPECT_THROW(cfg.save(dir.path() / "no_such_subdir" / "x.yaml"), std::runtime_error);

    cfg.save(file);

    /* verify no stray temp files remain in target directory */
    int file_count = 0;
    for (const auto& entry : std::filesystem::directory_iterator(dir.path()))
    {
        EXPECT_EQ(entry.path().filename(), "robot.yaml");
        ++file_count;
    }
    EXPECT_EQ(file_count, 1);

    const YamlConfig loaded = YamlConfig::fromFile(file);
    EXPECT_EQ(loaded.filePath(), file);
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
    EXPECT_EQ(loaded.get<std::string>("str_special"), "a: b # c");
    EXPECT_EQ(loaded.get<std::vector<int>>("vec_v"), (std::vector<int> { 1, 2, 3 }));
    const auto arr = loaded.get<std::array<double, 3>>("arr_v");
    EXPECT_DOUBLE_EQ(arr[0], 0.1);
    EXPECT_DOUBLE_EQ(arr[1], 0.2);
    EXPECT_DOUBLE_EQ(arr[2], 0.3);

    /* verify bound save() overwrites existing file atomically */
    YamlConfig bound = YamlConfig::fromFile(file);
    bound.set("int_v", 777);
    bound.save();
    EXPECT_NE(readFileText(file).find("777"), std::string::npos);
    EXPECT_EQ(YamlConfig::fromFile(file).get<int>("int_v"), 777);
}

TEST(YamlParserReloadAndNotifyTest, OnChangePrefixReloadDiffAndRollback)
{
    ScopedTempDir dir("miniawarch_yaml_reload");
    const std::filesystem::path file = dir.path() / "ctrl.yaml";
    writeFileText(
        file,
        "control:\n"
        "  pid:\n"
        "    kp: 1.0\n"
        "    ki: 0.1\n"
        "  pid2:\n"
        "    kp: 9.0\n"
        "camera:\n"
        "  fps: 30\n"
    );

    YamlConfig cfg = YamlConfig::fromFile(file);

    std::vector<std::string> pid_events;
    std::vector<std::string> all_events;
    const auto pid_id = cfg.onChange(
        "control.pid",
        [&](std::string_view key, const YamlConfig& c) {
            pid_events.emplace_back(key);
            /* verify re-entrant read inside callback does not deadlock */
            EXPECT_TRUE(c.has("camera.fps"));
        }
    );
    const auto all_id = cfg.onChange(
        "",
        [&](std::string_view key, const YamlConfig&) { all_events.emplace_back(key); }
    );

    EXPECT_THROW((void)cfg.onChange("a", YamlConfig::ChangeCallback {}), std::invalid_argument);
    EXPECT_THROW(
        (void)cfg.onChange(".bad", [](std::string_view, const YamlConfig&) {}),
        std::invalid_argument
    );

    /* setting identical value must not fire callbacks */
    cfg.set("control.pid.kp", 1.0);
    EXPECT_TRUE(pid_events.empty());
    EXPECT_TRUE(all_events.empty());

    /* setting sibling prefix control.pid2 must NOT trigger control.pid listener */
    cfg.set("control.pid2.kp", 10.0);
    EXPECT_TRUE(pid_events.empty());
    ASSERT_EQ(all_events.size(), 1U);
    EXPECT_EQ(all_events[0], "control.pid2.kp");

    /* updating control.pid.kp triggers both listeners */
    cfg.set("control.pid.kp", 2.5);
    ASSERT_EQ(pid_events.size(), 1U);
    EXPECT_EQ(pid_events[0], "control.pid.kp");
    ASSERT_EQ(all_events.size(), 2U);

    /* reload with corrupted YAML must throw and keep old state untouched */
    pid_events.clear();
    all_events.clear();
    writeFileText(file, "control: [unterminated\n");
    EXPECT_THROW((void)cfg.reload(), std::runtime_error);
    EXPECT_DOUBLE_EQ(cfg.get<double>("control.pid.kp"), 2.5);
    EXPECT_TRUE(pid_events.empty());
    EXPECT_TRUE(all_events.empty());

    /* reload with modified kp, removed ki, added kd, unchanged camera.fps */
    writeFileText(
        file,
        "control:\n"
        "  pid:\n"
        "    kp: 3.5\n"
        "    kd: 0.02\n"
        "  pid2:\n"
        "    kp: 10.0\n"
        "camera:\n"
        "  fps: 30\n"
    );
    EXPECT_TRUE(cfg.reload());
    EXPECT_DOUBLE_EQ(cfg.get<double>("control.pid.kp"), 3.5);
    EXPECT_DOUBLE_EQ(cfg.get<double>("control.pid.kd"), 0.02);
    EXPECT_FALSE(cfg.has("control.pid.ki"));
    EXPECT_EQ(
        pid_events,
        (std::vector<std::string> { "control.pid.kd", "control.pid.ki", "control.pid.kp" })
    );

    /* reload again without file changes returns false and emits no callbacks */
    pid_events.clear();
    EXPECT_FALSE(cfg.reload());
    EXPECT_TRUE(pid_events.empty());

    /* unsubscribe inside callback must not deadlock */
    bool self_removed = false;
    YamlConfig::CallbackId self_id = 0;
    self_id = cfg.onChange("camera.fps", [&](std::string_view, const YamlConfig&) {
        self_removed = cfg.offChange(self_id);
    });
    cfg.set("camera.fps", 60);
    EXPECT_TRUE(self_removed);
    EXPECT_FALSE(cfg.offChange(self_id));

    EXPECT_TRUE(cfg.offChange(pid_id));
    EXPECT_TRUE(cfg.offChange(all_id));
    EXPECT_FALSE(cfg.offChange(999999U));
}

TEST(YamlParserReloadAndNotifyTest, LongKeyMultiSubscriberViewDispatch)
{
    ScopedTempDir dir("miniawarch_yaml_views");
    const std::filesystem::path file = dir.path() / "calib.yaml";
    const std::string long_key = "perception.stereo_camera.left.intrinsics_matrix";
    writeFileText(
        file,
        "perception:\n  stereo_camera:\n    left:\n      intrinsics_matrix: [1.0, 0.0]\n"
    );

    YamlConfig cfg = YamlConfig::fromFile(file);
    std::vector<std::string> sub1_keys;
    std::vector<std::string> sub2_keys;
    std::vector<std::string> sub3_keys;
    std::vector<const char*> sub_ptrs;

    (void)cfg.onChange("perception", [&](std::string_view key, const YamlConfig&) {
        sub1_keys.emplace_back(key);
        sub_ptrs.push_back(key.data());
    });
    (void)cfg.onChange("perception.stereo_camera", [&](std::string_view key, const YamlConfig&) {
        sub2_keys.emplace_back(key);
        sub_ptrs.push_back(key.data());
    });
    (void)cfg.onChange("", [&](std::string_view key, const YamlConfig&) {
        sub3_keys.emplace_back(key);
        sub_ptrs.push_back(key.data());
    });

    /* set(): all three subscribers receive views pointing directly at caller's key buffer */
    cfg.set(long_key, std::vector<double> { 2.0, 0.5 });
    ASSERT_EQ(sub_ptrs.size(), 3U);
    EXPECT_EQ(sub_ptrs[0], long_key.data());
    EXPECT_EQ(sub_ptrs[1], long_key.data());
    EXPECT_EQ(sub_ptrs[2], long_key.data());

    /* reload(): all three subscribers share one diffed key storage without per-subscriber copies */
    sub_ptrs.clear();
    writeFileText(
        file,
        "perception:\n  stereo_camera:\n    left:\n      intrinsics_matrix: [3.0, 1.5]\n"
    );
    EXPECT_TRUE(cfg.reload());
    ASSERT_EQ(sub_ptrs.size(), 3U);
    EXPECT_EQ(sub_ptrs[0], sub_ptrs[1]);
    EXPECT_EQ(sub_ptrs[1], sub_ptrs[2]);

    /* erase(): all three subscribers receive views pointing directly at caller's key buffer */
    sub_ptrs.clear();
    EXPECT_TRUE(cfg.erase(long_key));
    ASSERT_EQ(sub_ptrs.size(), 3U);
    EXPECT_EQ(sub_ptrs[0], long_key.data());
    EXPECT_EQ(sub_ptrs[1], long_key.data());
    EXPECT_EQ(sub_ptrs[2], long_key.data());

    /* clear(): removed keys remain valid across all subscriber callbacks */
    sub_ptrs.clear();
    cfg.set(long_key, std::vector<double> { 4.0, 2.5 });
    sub_ptrs.clear();
    cfg.clear();
    ASSERT_EQ(sub_ptrs.size(), 3U);
    EXPECT_EQ(sub_ptrs[0], sub_ptrs[1]);
    EXPECT_EQ(sub_ptrs[1], sub_ptrs[2]);
    EXPECT_EQ(sub1_keys.size(), 5U);
    EXPECT_EQ(sub2_keys.size(), 5U);
    EXPECT_EQ(sub3_keys.size(), 5U);
    for (const auto& k : sub1_keys)
    {
        EXPECT_EQ(k, long_key);
    }
}

TEST(YamlParserConcurrencyTest, MoveSemanticsAndMultiThreadStress)
{
    ScopedTempDir dir("miniawarch_yaml_mt");
    const std::filesystem::path file = dir.path() / "mt.yaml";
    writeFileText(file, "counter: 0\ngains: [1.0, 2.0, 3.0]\nname: init\n");

    YamlConfig original = YamlConfig::fromFile(file);
    std::atomic<int> cb_hits { 0 };
    (void)original.onChange("counter", [&](std::string_view, const YamlConfig&) {
        cb_hits.fetch_add(1, std::memory_order_relaxed);
    });

    YamlConfig cfg(std::move(original));
    EXPECT_EQ(cfg.filePath(), file);
    cfg.set("counter", 1);
    EXPECT_EQ(cb_hits.load(std::memory_order_relaxed), 1);

    std::atomic<bool> stop { false };
    std::vector<std::thread> readers;
    for (int t = 0; t < 4; ++t)
    {
        readers.emplace_back([&]() {
            while (!stop.load(std::memory_order_relaxed))
            {
                const int c = cfg.get<int>("counter", -1);
                EXPECT_GE(c, 0);
                const auto g = cfg.get<std::array<double, 3>>("gains");
                EXPECT_DOUBLE_EQ(g[0], 1.0);
                EXPECT_TRUE(cfg.has("name"));
            }
        });
    }

    std::thread writer([&]() {
        for (int i = 2; i <= 150; ++i)
        {
            cfg.set("counter", i);
            cfg.set("name", "iter_" + std::to_string(i));
            if (i % 30 == 0)
            {
                cfg.save();
                (void)cfg.reload();
            }
        }
        stop.store(true, std::memory_order_relaxed);
    });

    writer.join();
    for (auto& th : readers)
    {
        th.join();
    }

    EXPECT_EQ(cfg.get<int>("counter"), 150);
    EXPECT_GE(cb_hits.load(std::memory_order_relaxed), 150);
}

} // namespace
