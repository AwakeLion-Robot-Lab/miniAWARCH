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
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <thread>
#include <utility>
#include <vector>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/utils/mempool.hpp"
#include "utils.hpp"

namespace {

using mar::test::AlignedBuffer;
using mar::utils::MemPool;

struct FramePayload {
    std::uint64_t seq;
    std::uint64_t checksum;
    std::uint8_t bytes[112];
};

struct OversizedPayload {
    std::uint8_t bytes[256];
};

struct DefaultInitPayload {
    std::uint64_t seq { 0 };
    std::uint32_t tag { 7 };
};

static_assert(sizeof(FramePayload) == 128);
static_assert(sizeof(MemPool::ReadHandle) == 32);

TEST(MemPoolTest, LayoutAlignmentAndValidation)
{
    EXPECT_EQ(MemPool::getAlignedSlotStride(1), 64U);
    EXPECT_EQ(MemPool::getAlignedSlotStride(64), 64U);
    EXPECT_EQ(MemPool::getAlignedSlotStride(65), 128U);
    EXPECT_EQ(MemPool::getAlignedSlotStride(0), 0U);
    EXPECT_EQ(MemPool::getAlignedSlotStride(std::numeric_limits<std::uint32_t>::max()), 0U);
    EXPECT_EQ(MemPool::getTotalSize(1, 64), 0U);
    EXPECT_EQ(MemPool::getTotalSize(3, 64), 0U);
    EXPECT_EQ(MemPool::getTotalSize(4, 0), 0U);

    const std::size_t bytes = MemPool::getTotalSize(4, 80);
    ASSERT_GT(bytes, 0U);
    AlignedBuffer buf(bytes);

    EXPECT_THROW(MemPool(nullptr, bytes, 4, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data() + 8, bytes - 8, 4, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes, 3, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes, 4, 0, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes - 1, 4, 80, true), std::invalid_argument);
    EXPECT_THROW(MemPool(buf.data(), bytes, 4, 80, false), std::runtime_error);

    MemPool owner(buf.data(), bytes, 4, 80, true);
    EXPECT_EQ(owner.getSlotCount(), 4U);
    EXPECT_EQ(owner.getSlotSize(), 80U);
    EXPECT_EQ(owner.getSlotStride(), 128U);

    EXPECT_THROW(MemPool(buf.data(), bytes, 4, 64, false), std::runtime_error);
    EXPECT_THROW(MemPool(buf.data(), bytes, 2, 80, false), std::runtime_error);

    MemPool reader(buf.data(), bytes, 4, 80, false);
    EXPECT_EQ(reader.getSlotCount(), 4U);
    EXPECT_EQ(reader.getSlotStride(), 128U);
}

TEST(MemPoolTest, WriteHandleAndReadHandleLifecycleAndExhaustion)
{
    const std::size_t bytes = MemPool::getTotalSize(4, sizeof(FramePayload));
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
        EXPECT_EQ(h->getCapacity(), sizeof(FramePayload));
        EXPECT_EQ(reinterpret_cast<std::uintptr_t>(h->getData()) % 64U, 0U);
        EXPECT_EQ(h->as<OversizedPayload>(), nullptr);
        auto* payload = h->as<FramePayload>();
        ASSERT_NE(payload, nullptr);
        payload->seq = static_cast<std::uint64_t>(i + 1);
        held.push_back(std::move(*h));
    }

    EXPECT_FALSE(owner.tryAlloc().has_value());

    MemPool::WriteHandle moved(std::move(held[0]));
    EXPECT_FALSE(static_cast<bool>(held[0]));
    EXPECT_EQ(held[0].getData(), nullptr);
    EXPECT_EQ(held[0].as<FramePayload>(), nullptr);
    EXPECT_TRUE(static_cast<bool>(moved));

    const std::uint64_t slot = moved.getSlot();
    const std::uint64_t gen = moved.getGeneration();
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
    EXPECT_EQ(recycled->getSlot(), slot);
    EXPECT_EQ(recycled->getGeneration(), gen + 1ULL);

    /* verify ABA generation rejection and out-of-range descriptor bounds */
    EXPECT_FALSE(reader.tryAcquire(slot, gen, sizeof(FramePayload)).has_value());
    EXPECT_FALSE(reader.tryAcquire(4, 1, sizeof(FramePayload)).has_value());
    EXPECT_FALSE(reader.tryAcquire(slot, recycled->getGeneration(), 0).has_value());
    EXPECT_FALSE(
        reader.tryAcquire(slot, recycled->getGeneration(), sizeof(FramePayload) + 1).has_value()
    );

    /* verify non-zero slice offset, alignment guard in as<T>(), and overflow-safe bounds */
    std::byte* raw = recycled->getData();
    const std::uint64_t marker = 0x1122334455667788ULL;
    std::memcpy(raw + 16, &marker, sizeof(marker));
    auto aligned_slice = reader.tryAcquire(recycled->getSlot(), recycled->getGeneration(), 8, 16);
    ASSERT_TRUE(aligned_slice.has_value());
    EXPECT_EQ(aligned_slice->getOffset(), 16U);
    EXPECT_EQ(aligned_slice->getSize(), 8U);
    EXPECT_EQ(aligned_slice->getData(), raw + 16);
    ASSERT_NE(aligned_slice->as<std::uint64_t>(), nullptr);
    EXPECT_EQ(*aligned_slice->as<std::uint64_t>(), marker);

    /* ReadHandle move and reset clear non-zero offset_ and size_ */
    MemPool::ReadHandle moved_slice(std::move(*aligned_slice));
    EXPECT_FALSE(static_cast<bool>(*aligned_slice));
    EXPECT_EQ(aligned_slice->getOffset(), 0U);
    EXPECT_EQ(aligned_slice->getSize(), 0U);
    EXPECT_EQ(moved_slice.getOffset(), 16U);
    moved_slice.reset();
    EXPECT_EQ(moved_slice.getOffset(), 0U);

    /* trivially copyable structs with default member initializers work with as<T>() */
    auto* def_ptr = recycled->as<DefaultInitPayload>();
    ASSERT_NE(def_ptr, nullptr);
    def_ptr->seq = 88U;
    def_ptr->tag = 9U;
    auto def_rd = reader.tryAcquire(
        recycled->getSlot(),
        recycled->getGeneration(),
        sizeof(DefaultInitPayload)
    );
    ASSERT_TRUE(def_rd.has_value());
    ASSERT_NE(def_rd->as<DefaultInitPayload>(), nullptr);
    EXPECT_EQ(def_rd->as<DefaultInitPayload>()->seq, 88U);
    EXPECT_EQ(def_rd->as<DefaultInitPayload>()->tag, 9U);

    auto misaligned_slice =
        reader.tryAcquire(recycled->getSlot(), recycled->getGeneration(), 8, 1);
    ASSERT_TRUE(misaligned_slice.has_value());
    EXPECT_EQ(misaligned_slice->getOffset(), 1U);
    EXPECT_EQ(misaligned_slice->as<std::uint64_t>(), nullptr);

    EXPECT_FALSE(
        reader.tryAcquire(recycled->getSlot(), recycled->getGeneration(), 1, sizeof(FramePayload))
            .has_value()
    );
    EXPECT_FALSE(
        reader
            .tryAcquire(
                recycled->getSlot(),
                recycled->getGeneration(),
                17,
                sizeof(FramePayload) - 16
            )
            .has_value()
    );
    EXPECT_FALSE(reader
                     .tryAcquire(
                         recycled->getSlot(),
                         recycled->getGeneration(),
                         1,
                         std::numeric_limits<std::size_t>::max()
                     )
                     .has_value());
}

TEST(MemPoolTest, LocalHandleLimitPreservesOtherReadersAndAllowsReuse)
{
    const auto bytes = MemPool::getTotalSize(2, sizeof(FramePayload));
    AlignedBuffer buf(bytes);
    MemPool owner(buf.data(), bytes, 2, sizeof(FramePayload));
    MemPool peer(buf.data(), bytes, 2, sizeof(FramePayload), false);
    auto frame = owner.tryAlloc();
    auto other = owner.tryAlloc();
    ASSERT_TRUE(frame && other);
    const auto slot = frame->getSlot();
    const auto generation = frame->getGeneration();
    auto peer_handle = peer.tryAcquire(slot, generation, sizeof(FramePayload));
    ASSERT_TRUE(peer_handle);

    std::vector<MemPool::ReadHandle> held;
    held.reserve(MemPool::kMaxRefCount);
    for (std::size_t i = 0; i < MemPool::kMaxRefCount; ++i)
    {
        auto handle = owner.tryAcquire(slot, generation, sizeof(FramePayload));
        ASSERT_TRUE(handle);
        held.push_back(std::move(*handle));
    }
    EXPECT_FALSE(owner.tryAcquire(slot, generation, sizeof(FramePayload)));
    frame.reset();
    held.clear();
    EXPECT_FALSE(owner.tryAlloc());
    peer_handle.reset();
    auto recycled = owner.tryAlloc();
    ASSERT_TRUE(recycled);
    EXPECT_EQ(recycled->getSlot(), slot);
    EXPECT_NE(recycled->getGeneration(), generation);
    EXPECT_FALSE(owner.tryAcquire(slot, generation, sizeof(FramePayload)));
}

TEST(MemPoolTest, UncommittedDropAutoReclaims)
{
    const std::size_t bytes = MemPool::getTotalSize(2, 64);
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
    const std::size_t bytes = MemPool::getTotalSize(kSlots, sizeof(FramePayload));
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
                    std::this_thread::yield();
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
                    verified_reads.fetch_add(1, std::memory_order_release);
                }
            }
        });
    }

    while (ready_readers.load(std::memory_order_acquire) < kReaderThreads)
    {
        std::this_thread::yield();
    }

    constexpr std::uint64_t kMinPublished = 20000;
    constexpr std::uint64_t kMinVerifiedReads = 64;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);

    MemPool::WriteHandle latest;
    for (std::uint64_t seq = 1;; ++seq)
    {
        const bool reads_reached =
            verified_reads.load(std::memory_order_acquire) >= kMinVerifiedReads;
        if (seq > kMinPublished && (reads_reached || std::chrono::steady_clock::now() >= deadline))
        {
            break;
        }
        std::optional<MemPool::WriteHandle> next;
        while (!(next = writer_view.tryAlloc()).has_value())
        {
            std::this_thread::yield();
        }
        auto* p = next->as<FramePayload>();
        p->seq = seq;
        p->checksum = seq ^ 0xA5A5A5A5A5A5A5A5ULL;

        const std::uint64_t packed = (next->getGeneration() << 16) | next->getSlot();
        published_packed.store(packed, std::memory_order_release);
        latest = std::move(*next);

        if ((seq & 0xFFULL) == 0ULL && !reads_reached)
        {
            std::this_thread::yield();
        }
    }

    done.store(true, std::memory_order_release);
    for (auto& t: readers)
    {
        t.join();
    }
    latest.reset();

    EXPECT_GE(verified_reads.load(std::memory_order_acquire), kMinVerifiedReads);

    std::vector<MemPool::WriteHandle> drain;
    for (std::uint32_t i = 0; i < kSlots; ++i)
    {
        auto h = writer_view.tryAlloc();
        ASSERT_TRUE(h.has_value()) << "slot leak detected at index " << i;
        drain.push_back(std::move(*h));
    }
    EXPECT_FALSE(writer_view.tryAlloc().has_value());
}

TEST(MemPoolTest, OwnerIdBoundsCapacityExhaustionAndLayoutOverflow)
{
    constexpr std::uint32_t kSlots = 4U;
    constexpr std::uint32_t kSlotSize = 64U;
    const std::size_t bytes = MemPool::getTotalSize(kSlots, kSlotSize);
    AlignedBuffer region(bytes);

    /* sub_owner_id out of range and stride/size overflow */
    EXPECT_EQ(MemPool::getTotalSize(kSlots, ~std::uint32_t { 0U }), 0U);
    EXPECT_THROW(
        MemPool(region.data(), bytes, kSlots, kSlotSize, true, MemPool::kMaxReaderOwners),
        std::invalid_argument
    );
    EXPECT_THROW(
        MemPool(region.data(), bytes, kSlots, ~std::uint32_t { 0U }, true),
        std::invalid_argument
    );

    MemPool owner(region.data(), bytes, kSlots, kSlotSize, true);
    const auto cleared_oob = owner.clearOwner(MemPool::kMaxReaderOwners);
    EXPECT_EQ(cleared_oob.cleared_pins, 0U);
    EXPECT_FALSE(owner.tryAcquire(kSlots, 1U, 16U).has_value());
    EXPECT_FALSE(owner.tryAcquire(0U, 1U, 0U).has_value());
    EXPECT_FALSE(owner.tryAcquire(0U, 1U, kSlotSize + 1U).has_value());

    /* Exhaust all 63 auto-allocated reader IDs */
    std::vector<std::unique_ptr<MemPool>> readers;
    readers.reserve(MemPool::kMaxReaderOwners);
    for (std::uint32_t i = 0; i < MemPool::kMaxReaderOwners; ++i)
    {
        readers.push_back(std::make_unique<MemPool>(region.data(), bytes, kSlots, kSlotSize, false));
    }
    EXPECT_THROW(
        MemPool(region.data(), bytes, kSlots, kSlotSize, false),
        std::runtime_error
    );

    /* Owner has no reader ID yet; tryAcquire fails cleanly when all 63 reader IDs are occupied */
    auto wh = owner.tryAlloc();
    ASSERT_TRUE(wh.has_value());
    const std::uint64_t slot = wh->getSlot();
    const std::uint64_t gen = wh->getGeneration();
    wh.reset();
    EXPECT_FALSE(owner.tryAcquire(slot, gen, 16U).has_value());
}

} // namespace
