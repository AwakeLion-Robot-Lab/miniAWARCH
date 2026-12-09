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
#include <utility>
#include <vector>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/mempool.hpp"
#include "utils.hpp"

namespace {

using miniawarch::test::AlignedBuffer;
using miniawarch::utils::MemPool;

struct FramePayload {
    std::uint64_t seq;
    std::uint64_t checksum;
    std::uint8_t bytes[112];
};

struct OversizedPayload {
    std::uint8_t bytes[256];
};

static_assert(sizeof(FramePayload) == 128);

TEST(MemPoolTest, LayoutAlignmentAndValidation)
{
    EXPECT_EQ(MemPool::alignedSlotStride(1), 64U);
    EXPECT_EQ(MemPool::alignedSlotStride(64), 64U);
    EXPECT_EQ(MemPool::alignedSlotStride(65), 128U);
    EXPECT_EQ(MemPool::alignedSlotStride(0), 0U);
    EXPECT_EQ(MemPool::alignedSlotStride(std::numeric_limits<std::uint32_t>::max()), 0U);
    EXPECT_EQ(MemPool::totalSize(1, 64), 0U);
    EXPECT_EQ(MemPool::totalSize(3, 64), 0U);
    EXPECT_EQ(MemPool::totalSize(4, 0), 0U);

    const std::size_t bytes = MemPool::totalSize(4, 80);
    ASSERT_GT(bytes, 0U);
    AlignedBuffer buf(bytes);

    EXPECT_THROW(MemPool(nullptr, bytes, 4, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data() + 8, bytes - 8, 4, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes, 3, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes, 4, 0, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes - 1, 4, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes, 4, 80, false), std::runtime_error);

    MemPool owner(buf.data(), bytes, 4, 80, true);
    EXPECT_EQ(owner.slotCount(), 4U);
    EXPECT_EQ(owner.slotSize(), 80U);
    EXPECT_EQ(owner.slotStride(), 128U);

    EXPECT_THROW(MemPool(buf.data(), bytes, 4, 64, false), std::runtime_error);
    EXPECT_THROW(MemPool(buf.data(), bytes, 2, 80, false), std::runtime_error);

    MemPool reader(buf.data(), bytes, 4, 80, false);
    EXPECT_EQ(reader.slotCount(), 4U);
    EXPECT_EQ(reader.slotStride(), 128U);
}

TEST(MemPoolTest, WriteHandleAndReadHandleLifecycleAndExhaustion)
{
    const std::size_t bytes = MemPool::totalSize(4, sizeof(FramePayload));
    AlignedBuffer buf(bytes);
    MemPool owner(buf.data(), bytes, 4, sizeof(FramePayload), true);
    MemPool reader(buf.data(), bytes, 4, sizeof(FramePayload), false);

    std::vector<MemPool::WriteHandle> held;
    for (int i = 0; i < 4; ++i)
    {
        auto h = owner.tryAlloc();
        ASSERT_TRUE(h.has_value());
        EXPECT_TRUE(static_cast<bool>(*h));
        EXPECT_TRUE(h->belongsTo(&owner));
        EXPECT_FALSE(h->belongsTo(&reader));
        EXPECT_EQ(h->capacity(), sizeof(FramePayload));
        EXPECT_EQ(reinterpret_cast<std::uintptr_t>(h->data()) % 64U, 0U);
        EXPECT_EQ(h->as<OversizedPayload>(), nullptr);
        auto* payload = h->as<FramePayload>();
        ASSERT_NE(payload, nullptr);
        payload->seq = static_cast<std::uint64_t>(i + 1);
        held.push_back(std::move(*h));
    }

    EXPECT_FALSE(owner.tryAlloc().has_value());

    MemPool::WriteHandle moved(std::move(held[0]));
    EXPECT_FALSE(static_cast<bool>(held[0]));
    EXPECT_EQ(held[0].data(), nullptr);
    EXPECT_EQ(held[0].as<FramePayload>(), nullptr);
    EXPECT_TRUE(static_cast<bool>(moved));

    const std::uint64_t slot = moved.slot();
    const std::uint64_t gen = moved.generation();
    auto r1 = reader.tryAcquire(slot, gen, sizeof(FramePayload));
    auto r2 = reader.tryAcquire(slot, gen, sizeof(FramePayload));
    ASSERT_TRUE(r1.has_value());
    ASSERT_TRUE(r2.has_value());
    EXPECT_EQ(r1->as<FramePayload>()->seq, 1U);
    EXPECT_EQ(r1->as<OversizedPayload>(), nullptr);
    EXPECT_EQ(r2->as<FramePayload>()->seq, 1U);

    moved.reset();
    EXPECT_FALSE(owner.tryAlloc().has_value());

    r1->reset();
    EXPECT_FALSE(owner.tryAlloc().has_value());

    r2->reset();
    auto recycled = owner.tryAlloc();
    ASSERT_TRUE(recycled.has_value());
    EXPECT_EQ(recycled->slot(), slot);
    EXPECT_EQ(recycled->generation(), gen + 1ULL);

    /* verify ABA generation rejection and out-of-range descriptor bounds */
    EXPECT_FALSE(reader.tryAcquire(slot, gen, sizeof(FramePayload)).has_value());
    EXPECT_FALSE(reader.tryAcquire(4, 1, sizeof(FramePayload)).has_value());
    EXPECT_FALSE(reader.tryAcquire(slot, recycled->generation(), 0).has_value());
    EXPECT_FALSE(
        reader.tryAcquire(slot, recycled->generation(), sizeof(FramePayload) + 1).has_value()
    );
}

TEST(MemPoolTest, UncommittedDropAutoReclaims)
{
    const std::size_t bytes = MemPool::totalSize(2, 64);
    AlignedBuffer buf(bytes);
    MemPool pool(buf.data(), bytes, 2, 64, true);

    for (int i = 0; i < 1000; ++i)
    {
        auto h = pool.tryAlloc();
        ASSERT_TRUE(h.has_value());
    }
}

TEST(MemPoolTest, MultiThreadedAcquireReleaseStress)
{
    constexpr std::uint32_t kSlots = 8;
    const std::size_t bytes = MemPool::totalSize(kSlots, sizeof(FramePayload));
    AlignedBuffer buf(bytes);
    MemPool writer_view(buf.data(), bytes, kSlots, sizeof(FramePayload), true);
    MemPool reader_view(buf.data(), bytes, kSlots, sizeof(FramePayload), false);

    std::atomic<std::uint64_t> published_packed { 0 };
    std::atomic<bool> done { false };
    std::atomic<int> ready_readers { 0 };
    std::atomic<std::uint64_t> verified_reads { 0 };

    constexpr int kReaderThreads = 4;
    std::vector<std::thread> readers;
    readers.reserve(kReaderThreads);
    for (int r = 0; r < kReaderThreads; ++r)
    {
        readers.emplace_back([&]() {
            ready_readers.fetch_add(1, std::memory_order_release);
            while (!done.load(std::memory_order_acquire))
            {
                const std::uint64_t packed = published_packed.load(std::memory_order_acquire);
                if (packed == 0)
                {
                    continue;
                }
                const std::uint64_t slot = packed & 0xFFFFULL;
                const std::uint64_t gen = packed >> 16;
                auto rh = reader_view.tryAcquire(slot, gen, sizeof(FramePayload));
                if (rh)
                {
                    const auto* p = rh->as<FramePayload>();
                    ASSERT_NE(p, nullptr);
                    EXPECT_EQ(p->checksum, p->seq ^ 0xA5A5A5A5A5A5A5A5ULL);
                    verified_reads.fetch_add(1, std::memory_order_relaxed);
                }
            }
        });
    }

    while (ready_readers.load(std::memory_order_acquire) < kReaderThreads)
    {
        std::this_thread::yield();
    }

    MemPool::WriteHandle latest;
    for (std::uint64_t seq = 1; seq <= 20000; ++seq)
    {
        std::optional<MemPool::WriteHandle> next;
        while (!(next = writer_view.tryAlloc()).has_value())
        {
            std::this_thread::yield();
        }
        auto* p = next->as<FramePayload>();
        p->seq = seq;
        p->checksum = seq ^ 0xA5A5A5A5A5A5A5A5ULL;

        const std::uint64_t packed = (next->generation() << 16) | next->slot();
        published_packed.store(packed, std::memory_order_release);
        latest = std::move(*next);
    }

    done.store(true, std::memory_order_release);
    for (auto& t: readers)
    {
        t.join();
    }
    latest.reset();

    EXPECT_GT(verified_reads.load(std::memory_order_relaxed), 0U);

    std::vector<MemPool::WriteHandle> drain;
    for (std::uint32_t i = 0; i < kSlots; ++i)
    {
        auto h = writer_view.tryAlloc();
        ASSERT_TRUE(h.has_value()) << "slot leak detected at index " << i;
        drain.push_back(std::move(*h));
    }
    EXPECT_FALSE(writer_view.tryAlloc().has_value());
}

} // namespace
