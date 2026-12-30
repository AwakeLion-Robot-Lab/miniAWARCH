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
#include <atomic>
#include <cstdint>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/param.hpp"
#include "miniawarch/utils/yaml_parser.hpp"

namespace {

using mar::utils::Param;
using mar::utils::ParamValueCpt;
using mar::utils::YAMLConfig;

struct ControlGains {
    double kp { 0.0 };
    double ki { 0.0 };
    double kd { 0.0 };
    double limit { 0.0 };

    [[nodiscard]] constexpr bool operator==(const ControlGains&) const noexcept = default;
};

struct NoDefaultParam {
    std::uint64_t a;
    std::uint64_t b;
    std::uint64_t checksum;

    explicit constexpr NoDefaultParam(std::uint64_t x, std::uint64_t y) noexcept:
        a(x),
        b(y),
        checksum(x ^ (y * 0x9E3779B97F4A7C15ULL))
    {}
};

struct NonTrivialParam {
    std::string label;
};

static_assert(ParamValueCpt<ControlGains>);
static_assert(ParamValueCpt<NoDefaultParam>);
static_assert(!ParamValueCpt<NonTrivialParam>);
static_assert(!ParamValueCpt<const ControlGains>);
static_assert(!std::is_copy_constructible_v<Param<ControlGains>>);
static_assert(!std::is_move_constructible_v<Param<ControlGains>>);
static_assert(noexcept(std::declval<const Param<ControlGains>&>().read()));
static_assert(noexcept(std::declval<const Param<ControlGains>&>().getVersion()));
static_assert(
    noexcept(
        std::declval<const Param<ControlGains>&>().readIfChanged(
            std::declval<std::uint64_t&>(),
            std::declval<ControlGains&>()
        )
    )
);
static_assert(
    noexcept(
        std::declval<const Param<NoDefaultParam>&>().tryReadIfChanged(
            std::declval<std::uint64_t&>()
        )
    )
);

TEST(ParamTest, ConstructionValidationAndAtomicUpdates)
{
    auto valid_gains = [](const ControlGains& g) {
        return g.kp >= 0.0 && g.ki >= 0.0 && g.kd >= 0.0 && g.limit > 0.0;
    };

    EXPECT_THROW(
        (void)Param<ControlGains>(ControlGains { -1.0, 0.0, 0.0, 10.0 }, valid_gains),
        std::invalid_argument
    );

    Param<ControlGains> param(ControlGains { 1.5, 0.2, 0.05, 12.0 }, valid_gains);
    EXPECT_EQ(param.getVersion(), 1ULL);
    EXPECT_EQ(param.getRejectedCount(), 0ULL);

    std::uint64_t observed_ver = 0ULL;
    const ControlGains snap1 = param.read(observed_ver);
    EXPECT_EQ(observed_ver, 1ULL);
    EXPECT_EQ(snap1, (ControlGains { 1.5, 0.2, 0.05, 12.0 }));

    ControlGains out {};
    std::uint64_t cursor = 0ULL;
    EXPECT_TRUE(param.readIfChanged(cursor, out));
    EXPECT_EQ(cursor, 1ULL);
    EXPECT_EQ(out, snap1);
    EXPECT_FALSE(param.readIfChanged(cursor, out));

    EXPECT_FALSE(param.tryUpdate(ControlGains { 2.0, 0.1, 0.0, 0.0 }));
    EXPECT_EQ(param.getVersion(), 1ULL);
    EXPECT_EQ(param.getRejectedCount(), 1ULL);
    EXPECT_EQ(param.read(), snap1);

    EXPECT_TRUE(param.tryUpdate(ControlGains { 3.0, 0.4, 0.1, 20.0 }));
    EXPECT_EQ(param.getVersion(), 2ULL);
    EXPECT_TRUE(param.readIfChanged(cursor, out));
    EXPECT_EQ(cursor, 2ULL);
    EXPECT_EQ(out, (ControlGains { 3.0, 0.4, 0.1, 20.0 }));

    EXPECT_FALSE(param.tryUpdate([](ControlGains& g) { g.kp = -5.0; }));
    EXPECT_EQ(param.getVersion(), 2ULL);
    EXPECT_EQ(param.getRejectedCount(), 2ULL);

    EXPECT_TRUE(param.tryUpdate([](ControlGains& g) { g.kd = 0.25; }));
    EXPECT_EQ(param.getVersion(), 3ULL);
    EXPECT_EQ(param.read(), (ControlGains { 3.0, 0.4, 0.25, 20.0 }));
}

TEST(ParamTest, NonDefaultConstructibleAndYamlReload)
{
    Param<NoDefaultParam> nd(NoDefaultParam(7ULL, 11ULL));
    std::uint64_t ver = 0ULL;
    const auto first = nd.tryReadIfChanged(ver);
    ASSERT_TRUE(first.has_value());
    EXPECT_EQ(ver, 1ULL);
    EXPECT_EQ(first->a, 7ULL);
    EXPECT_EQ(first->b, 11ULL);
    EXPECT_FALSE(nd.tryReadIfChanged(ver).has_value());

    const YAMLConfig cfg_init = YAMLConfig::fromString("kp: 4.0\nki: 0.5\nkd: 0.1\nlimit: 15.0\n");
    auto parse_gains = [](const YAMLConfig& cfg) {
        return ControlGains {
            cfg.get<double>("kp"),
            cfg.get<double>("ki"),
            cfg.get<double>("kd"),
            cfg.get<double>("limit"),
        };
    };
    auto check_gains = [](const ControlGains& g) { return g.limit > 0.0 && g.kp <= 10.0; };

    auto gains = Param<ControlGains>::fromYAML(cfg_init, parse_gains, check_gains);
    EXPECT_EQ(gains.getVersion(), 1ULL);
    EXPECT_EQ(gains.read(), (ControlGains { 4.0, 0.5, 0.1, 15.0 }));

    const YAMLConfig cfg_bad = YAMLConfig::fromString("kp: 99.0\nki: 0.5\nkd: 0.1\nlimit: 15.0\n");
    EXPECT_FALSE(gains.tryReloadFromYAML(cfg_bad, parse_gains));
    EXPECT_EQ(gains.getVersion(), 1ULL);
    EXPECT_EQ(gains.getRejectedCount(), 1ULL);

    const YAMLConfig cfg_next = YAMLConfig::fromString("kp: 6.5\nki: 0.2\nkd: 0.0\nlimit: 25.0\n");
    EXPECT_TRUE(gains.tryReloadFromYAML(cfg_next, parse_gains));
    EXPECT_EQ(gains.getVersion(), 2ULL);
    EXPECT_EQ(gains.read(), (ControlGains { 6.5, 0.2, 0.0, 25.0 }));
}

TEST(ParamTest, ConcurrentMultiReaderAndMultiWriterTearFreeStress)
{
    constexpr int kReaderCount = 4;
    constexpr std::uint64_t kTotalUpdates = 20000ULL;
    Param<NoDefaultParam> param(NoDefaultParam(1ULL, 2ULL));
    std::atomic<int> ready_readers { 0 };
    std::atomic<bool> done { false };
    std::atomic<std::uint64_t> torn_reads { 0ULL };
    std::atomic<std::uint64_t> monotonic_errors { 0ULL };
    std::atomic<std::uint64_t> total_reads { 0ULL };

    std::vector<std::thread> readers;
    for (int r = 0; r < kReaderCount; ++r)
    {
        readers.emplace_back([&]() {
            std::uint64_t last_ver = 0ULL;
            ready_readers.fetch_add(1, std::memory_order_release);
            do
            {
                std::uint64_t ver = 0ULL;
                const NoDefaultParam snap = param.read(ver);
                const std::uint64_t expected = snap.a ^ (snap.b * 0x9E3779B97F4A7C15ULL);
                if (snap.checksum != expected
                    || (snap.b != snap.a * 3ULL + 1ULL && snap.a != 1ULL))
                {
                    if (!(snap.a == 1ULL && snap.b == 2ULL))
                    {
                        torn_reads.fetch_add(1ULL, std::memory_order_relaxed);
                    }
                }
                if (ver < last_ver)
                {
                    monotonic_errors.fetch_add(1ULL, std::memory_order_relaxed);
                }
                last_ver = ver;
                total_reads.fetch_add(1ULL, std::memory_order_relaxed);
            } while (!done.load(std::memory_order_acquire));
        });
    }

    while (ready_readers.load(std::memory_order_acquire) < kReaderCount)
    {
        std::this_thread::yield();
    }

    std::thread writer_a([&]() {
        for (std::uint64_t i = 2ULL; i <= kTotalUpdates; i += 2ULL)
        {
            ASSERT_TRUE(param.tryUpdate(NoDefaultParam(i, i * 3ULL + 1ULL)));
        }
    });
    std::thread writer_b([&]() {
        for (std::uint64_t i = 3ULL; i <= kTotalUpdates; i += 2ULL)
        {
            ASSERT_TRUE(param.tryUpdate(NoDefaultParam(i, i * 3ULL + 1ULL)));
        }
    });

    writer_a.join();
    writer_b.join();
    done.store(true, std::memory_order_release);
    for (std::thread& t : readers)
    {
        t.join();
    }

    EXPECT_EQ(param.getVersion(), kTotalUpdates);
    EXPECT_EQ(torn_reads.load(), 0ULL);
    EXPECT_EQ(monotonic_errors.load(), 0ULL);
    EXPECT_GT(total_reads.load(), 0ULL);
}

} // namespace
