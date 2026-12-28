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
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/mpmc_queue.hpp"
#include "miniawarch/utils/spsc_queue.hpp"

namespace {

using mar::utils::alignUp;
using mar::utils::isAligned;
using mar::utils::isPow2;
using mar::utils::isPow2Capacity;
using mar::utils::kCacheLineSize;
using mar::utils::MPMCQueue;
using mar::utils::roundUpPow2;
using mar::utils::SPSCQueue;

static_assert(kCacheLineSize == 64U);
static_assert(alignof(SPSCQueue<int>) == kCacheLineSize);
static_assert(sizeof(SPSCQueue<int>) == 3U * kCacheLineSize);
static_assert(!isPow2(0U));
static_assert(isPow2(1U));
static_assert(isPow2(2U));
static_assert(!isPow2(3U));
static_assert(isPow2(64ULL));
static_assert(isPow2(std::size_t { 1 } << (sizeof(std::size_t) * 8U - 1U)));

template<typename T>
concept AcceptsIsPow2Cpt = requires(T v) { isPow2(v); };

template<typename T>
concept AcceptsIsPow2CapacityCpt = requires(T v) { isPow2Capacity(v); };

static_assert(AcceptsIsPow2Cpt<unsigned char>);
static_assert(AcceptsIsPow2Cpt<unsigned short>);
static_assert(AcceptsIsPow2Cpt<unsigned int>);
static_assert(AcceptsIsPow2Cpt<unsigned long>);
static_assert(AcceptsIsPow2Cpt<unsigned long long>);
static_assert(!AcceptsIsPow2Cpt<bool>);
static_assert(!AcceptsIsPow2Cpt<int>);
static_assert(!AcceptsIsPow2Cpt<char>);
static_assert(!AcceptsIsPow2Cpt<char8_t>);
static_assert(!AcceptsIsPow2Cpt<char16_t>);
static_assert(!AcceptsIsPow2Cpt<char32_t>);
static_assert(!AcceptsIsPow2Cpt<wchar_t>);

static_assert(!AcceptsIsPow2CapacityCpt<bool>);
static_assert(!AcceptsIsPow2CapacityCpt<int>);
static_assert(!AcceptsIsPow2CapacityCpt<char>);
static_assert(!AcceptsIsPow2CapacityCpt<wchar_t>);

static_assert(!isPow2Capacity(0U));
static_assert(!isPow2Capacity(1U));
static_assert(isPow2Capacity(2U));
static_assert(!isPow2Capacity(3U));
static_assert(isPow2Capacity(1024U));

static_assert(alignUp(0, 64) == 0);
static_assert(alignUp(1, 1) == 1);
static_assert(alignUp(1, 64) == 64);
static_assert(alignUp(64, 64) == 64);
static_assert(alignUp(65, 64) == 128);
static_assert(alignUp(10, 0) == 0);
static_assert(alignUp(10, 3) == 0);
static_assert(alignUp(std::numeric_limits<std::size_t>::max(), 64) == 0);

static_assert(roundUpPow2(0) == 0);
static_assert(roundUpPow2(1) == 1);
static_assert(roundUpPow2(2) == 2);
static_assert(roundUpPow2(3) == 4);
static_assert(roundUpPow2(4) == 4);
static_assert(roundUpPow2(5) == 8);
static_assert(roundUpPow2(std::numeric_limits<std::size_t>::max()) == 0);

TEST(AlignUtilsTest, PowerOfTwoAndAlignmentBounds)
{
    constexpr std::size_t kMaxPow2 = std::size_t { 1 } << (sizeof(std::size_t) * 8U - 1U);

    EXPECT_TRUE(isPow2(kMaxPow2));
    EXPECT_TRUE(isPow2Capacity(kMaxPow2));
    EXPECT_EQ(roundUpPow2(kMaxPow2), kMaxPow2);
    EXPECT_EQ(roundUpPow2(kMaxPow2 + 1U), 0U);
    EXPECT_EQ(alignUp(kMaxPow2, kMaxPow2), kMaxPow2);
    EXPECT_EQ(alignUp(kMaxPow2 + 1U, kMaxPow2), 0U);
    volatile std::size_t rt_val = 16U;
    volatile std::size_t rt_zero = 0U;
    volatile std::size_t rt_three = 3U;
    EXPECT_EQ(alignUp(rt_val, rt_zero), 0U);
    EXPECT_EQ(alignUp(rt_val, rt_three), 0U);
}

TEST(AlignUtilsTest, PointerAlignmentCheck)
{
    alignas(kCacheLineSize) std::byte buf[kCacheLineSize * 2U] {};

    EXPECT_TRUE(isAligned(buf, 1));
    EXPECT_TRUE(isAligned(buf, 8));
    EXPECT_TRUE(isAligned(buf, kCacheLineSize));
    EXPECT_TRUE(isAligned(buf + kCacheLineSize, kCacheLineSize));
    EXPECT_FALSE(isAligned(buf + 1, 8));
    EXPECT_FALSE(isAligned(buf + 8, kCacheLineSize));
    EXPECT_FALSE(isAligned(nullptr, kCacheLineSize));
    EXPECT_FALSE(isAligned(buf, 0));
    EXPECT_FALSE(isAligned(buf, 3));
}

TEST(AlignUtilsTest, QueueCapacityRoundingAndValidation)
{
    MPMCQueue<int> mpmc(5);
    EXPECT_EQ(mpmc.getCapacity(), 8U);
    EXPECT_THROW((MPMCQueue<int>(0)), std::invalid_argument);
    EXPECT_THROW((MPMCQueue<int>(1)), std::invalid_argument);
    EXPECT_THROW(
        (MPMCQueue<int>(std::numeric_limits<std::size_t>::max())),
        std::invalid_argument
    );

    SPSCQueue<int> spsc(5);
    EXPECT_EQ(spsc.getSize(), 0U);
    for (int i = 0; i < 7; ++i)
    {
        EXPECT_TRUE(spsc.push(i));
    }
    EXPECT_FALSE(spsc.push(99));
    for (int i = 0; i < 7; ++i)
    {
        int out = -1;
        ASSERT_TRUE(spsc.pop(out));
        EXPECT_EQ(out, i);
    }
    EXPECT_THROW((SPSCQueue<int>(0)), std::invalid_argument);
    EXPECT_THROW((SPSCQueue<int>(1)), std::invalid_argument);
    EXPECT_THROW(
        (SPSCQueue<int>(std::numeric_limits<std::size_t>::max())),
        std::invalid_argument
    );

    constexpr std::size_t kMaxPow2 = std::size_t { 1 } << (sizeof(std::size_t) * 8U - 1U);
    EXPECT_THROW((SPSCQueue<std::uint64_t>(kMaxPow2)), std::invalid_argument);
    EXPECT_THROW((MPMCQueue<std::uint64_t>(kMaxPow2)), std::invalid_argument);
}

TEST(AlignUtilsTest, SPSCQueueEmptyPopWraparoundSizeAndNonEmptyDestructor)
{
    struct TrackedItem {
        int* dtor_count { nullptr };
        int value { 0 };

        TrackedItem() = default;
        TrackedItem(int* counter, int v) noexcept: dtor_count(counter), value(v) {}

        ~TrackedItem() noexcept
        {
            if (dtor_count != nullptr)
            {
                ++(*dtor_count);
            }
        }

        TrackedItem(const TrackedItem&) = default;
        TrackedItem& operator=(const TrackedItem&) = default;
    };

    SPSCQueue<int> q(4);
    int out = -1;
    EXPECT_FALSE(q.pop(out));

    ASSERT_TRUE(q.push(1));
    ASSERT_TRUE(q.push(2));
    ASSERT_TRUE(q.push(3));
    EXPECT_EQ(q.getSize(), 3U);
    ASSERT_TRUE(q.pop(out));
    ASSERT_TRUE(q.pop(out));
    ASSERT_TRUE(q.push(4));
    ASSERT_TRUE(q.push(5));
    EXPECT_EQ(q.getSize(), 3U);
    ASSERT_TRUE(q.pop(out));
    EXPECT_EQ(out, 3);
    ASSERT_TRUE(q.pop(out));
    EXPECT_EQ(out, 4);
    ASSERT_TRUE(q.pop(out));
    EXPECT_EQ(out, 5);
    EXPECT_FALSE(q.pop(out));

    int dtor_calls = 0;
    {
        SPSCQueue<TrackedItem> non_empty(4);
        ASSERT_TRUE(non_empty.push(&dtor_calls, 10));
        ASSERT_TRUE(non_empty.push(&dtor_calls, 20));
        EXPECT_EQ(dtor_calls, 0);
    }
    EXPECT_EQ(dtor_calls, 2);
}

TEST(AlignUtilsTest, MPMCQueueMultiProducerMultiConsumerContention)
{
    constexpr std::size_t kProducers = 2U;
    constexpr std::size_t kConsumers = 4U;
    constexpr std::uint64_t kPerProducer = 20000ULL;
    constexpr std::uint64_t kTotalItems = kProducers * kPerProducer;

    MPMCQueue<std::uint64_t> queue(8);
    std::uint64_t empty_val = 0ULL;
    EXPECT_FALSE(queue.pop(empty_val));

    std::atomic<std::uint64_t> consumed { 0ULL };
    std::atomic<std::uint64_t> checksum { 0ULL };

    std::vector<std::thread> consumers;
    consumers.reserve(kConsumers);
    for (std::size_t c = 0U; c < kConsumers; ++c)
    {
        consumers.emplace_back([&]() {
            std::uint64_t local_sum = 0ULL;
            while (consumed.load(std::memory_order_acquire) < kTotalItems)
            {
                std::uint64_t v = 0ULL;
                if (queue.pop(v))
                {
                    local_sum += v;
                    consumed.fetch_add(1ULL, std::memory_order_acq_rel);
                }
            }
            checksum.fetch_add(local_sum, std::memory_order_relaxed);
        });
    }

    std::vector<std::thread> producers;
    producers.reserve(kProducers);
    for (std::size_t p = 0U; p < kProducers; ++p)
    {
        producers.emplace_back([&, p]() {
            const std::uint64_t base = p * kPerProducer + 1ULL;
            for (std::uint64_t i = 0ULL; i < kPerProducer; ++i)
            {
                while (!queue.push(base + i))
                {
                    std::this_thread::yield();
                }
            }
        });
    }

    for (auto& t: producers)
    {
        t.join();
    }
    for (auto& t: consumers)
    {
        t.join();
    }

    EXPECT_EQ(consumed.load(std::memory_order_acquire), kTotalItems);
    EXPECT_EQ(checksum.load(std::memory_order_relaxed), kTotalItems * (kTotalItems + 1ULL) / 2ULL);
}

} // namespace
