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
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/utils/mempool.hpp"
#include "miniawarch/utils/packet_buffer.hpp"
#include "utils.hpp"

namespace {

using miniawarch::test::AlignedBuffer;
using miniawarch::utils::MemPool;
using miniawarch::utils::PacketBuffer;

struct LargePacket {
    std::uint64_t seq;
    std::uint64_t tag;
    std::uint8_t body[240];
};

static_assert(sizeof(LargePacket) == 256);
static_assert(sizeof(PacketBuffer::Descriptor) == 24);

TEST(PacketBufferTest, LayoutValidationAndTopicNameEncoding)
{
    const std::size_t bytes = PacketBuffer::regionSize(4, sizeof(LargePacket));
    ASSERT_GT(bytes, PacketBuffer::kControlSize);
    AlignedBuffer reg(bytes);

    EXPECT_THROW(PacketBuffer(nullptr, bytes, 4, sizeof(LargePacket), true), std::invalid_argument);
    EXPECT_THROW(
        PacketBuffer(reg.data() + 16, bytes - 16, 4, sizeof(LargePacket), true),
        std::invalid_argument
    );
    EXPECT_THROW(
        PacketBuffer(reg.data(), bytes - 1, 4, sizeof(LargePacket), true),
        std::invalid_argument
    );
    EXPECT_THROW(
        PacketBuffer(reg.data(), bytes, 4, sizeof(LargePacket), false),
        std::runtime_error
    );

    PacketBuffer writer(reg.data(), bytes, 4, sizeof(LargePacket), true);
    EXPECT_EQ(writer.slotCount(), 4U);
    EXPECT_EQ(writer.slotSize(), sizeof(LargePacket));
    EXPECT_EQ(writer.slotStride(), 256U);
    EXPECT_EQ(writer.position(), 0U);
    EXPECT_EQ(writer.droppedCount(), 0U);

    PacketBuffer reader(reg.data(), bytes, 4, sizeof(LargePacket), false);
    EXPECT_EQ(reader.slotCount(), 4U);
    EXPECT_FALSE(reader.tryAcquire().has_value());

    namespace layout = miniawarch::comm::layout;
    const std::string a = layout::encodeTopicShmName("robot/imu_raw");
    const std::string b = layout::encodeTopicShmName("robot_imu/raw");
    EXPECT_NE(a, b);
    EXPECT_EQ(a, layout::encodeTopicShmName("robot/imu_raw"));
    EXPECT_EQ(a.find('/'), std::string::npos);

    EXPECT_THROW((void)layout::encodeTopicShmName(""), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicShmName("/imu"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicShmName("imu/"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicShmName("a//b"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicShmName("a/../b"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicShmName("a/b*"), std::invalid_argument);
}

TEST(PacketBufferTest, ReserveCommitAcquireAndDropAccounting)
{
    const std::size_t bytes = PacketBuffer::regionSize(2, sizeof(LargePacket));
    AlignedBuffer reg(bytes);
    PacketBuffer writer(reg.data(), bytes, 2, sizeof(LargePacket), true);
    PacketBuffer reader(reg.data(), bytes, 2, sizeof(LargePacket), false);

    AlignedBuffer other_reg(bytes);
    PacketBuffer other(other_reg.data(), bytes, 2, sizeof(LargePacket), true);
    auto foreign = other.tryReserve();
    ASSERT_TRUE(foreign.has_value());
    EXPECT_FALSE(writer.commit(std::move(*foreign), sizeof(LargePacket)));
    EXPECT_EQ(writer.droppedCount(), 1U);

    auto bad_zero = writer.tryReserve();
    ASSERT_TRUE(bad_zero.has_value());
    EXPECT_FALSE(writer.commit(std::move(*bad_zero), 0));
    EXPECT_EQ(writer.droppedCount(), 2U);

    auto bad_over = writer.tryReserve();
    ASSERT_TRUE(bad_over.has_value());
    EXPECT_FALSE(writer.commit(std::move(*bad_over), sizeof(LargePacket) + 1));
    EXPECT_EQ(writer.droppedCount(), 3U);

    EXPECT_FALSE(writer.commit(PacketBuffer::WriteHandle {}, sizeof(LargePacket)));
    EXPECT_EQ(writer.droppedCount(), 4U);

    auto h1 = writer.tryReserve();
    ASSERT_TRUE(h1.has_value());
    h1->as<LargePacket>()->seq = 101;
    h1->as<LargePacket>()->tag = 0x1111ULL;
    ASSERT_TRUE(writer.commit(std::move(*h1), sizeof(LargePacket)));
    EXPECT_EQ(writer.position(), 1U);

    std::uint64_t pos = 0;
    auto r1 = reader.tryAcquire(&pos);
    ASSERT_TRUE(r1.has_value());
    EXPECT_EQ(pos, 1U);
    EXPECT_EQ(r1->size(), sizeof(LargePacket));
    EXPECT_EQ(r1->as<LargePacket>()->seq, 101U);

    auto h2 = writer.tryReserve();
    ASSERT_TRUE(h2.has_value());
    h2->as<LargePacket>()->seq = 202;
    ASSERT_TRUE(writer.commit(std::move(*h2), sizeof(LargePacket)));
    EXPECT_EQ(writer.position(), 2U);

    EXPECT_FALSE(writer.tryReserve().has_value());
    EXPECT_EQ(writer.droppedCount(), 5U);

    r1->reset();
    auto h3 = writer.tryReserve();
    ASSERT_TRUE(h3.has_value());
    h3->as<LargePacket>()->seq = 303;
    ASSERT_TRUE(writer.commit(std::move(*h3), sizeof(LargePacket)));

    auto r3 = reader.tryAcquire(&pos);
    ASSERT_TRUE(r3.has_value());
    EXPECT_EQ(pos, 3U);
    EXPECT_EQ(r3->offset(), 0U);
    EXPECT_EQ(r3->as<LargePacket>()->seq, 303U);
    r3->reset();

    /* tail-aligned slice commit/acquire, SIZE_MAX overflow guard, and out_position preservation */
    auto bad_slice = writer.tryReserve();
    ASSERT_TRUE(bad_slice.has_value());
    EXPECT_FALSE(writer.commit(std::move(*bad_slice), 16, sizeof(LargePacket) - 8));
    EXPECT_EQ(writer.droppedCount(), 6U);

    auto bad_max = writer.tryReserve();
    ASSERT_TRUE(bad_max.has_value());
    EXPECT_FALSE(
        writer.commit(std::move(*bad_max), 16, std::numeric_limits<std::size_t>::max())
    );
    EXPECT_EQ(writer.droppedCount(), 7U);

    auto h4 = writer.tryReserve();
    ASSERT_TRUE(h4.has_value());
    constexpr std::size_t kTailSize = 48;
    constexpr std::size_t kTailOffset = sizeof(LargePacket) - kTailSize;
    std::memset(h4->data() + kTailOffset, 0xAB, kTailSize);
    ASSERT_TRUE(writer.commit(std::move(*h4), kTailSize, kTailOffset));

    auto r4 = reader.tryAcquire(&pos);
    ASSERT_TRUE(r4.has_value());
    EXPECT_EQ(pos, 4U);
    EXPECT_EQ(r4->offset(), kTailOffset);
    EXPECT_EQ(r4->size(), kTailSize);
    EXPECT_EQ(static_cast<unsigned char>(r4->data()[0]), 0xABU);
    EXPECT_EQ(static_cast<unsigned char>(r4->data()[kTailSize - 1U]), 0xABU);
    r4->reset();

    /* version mismatch on control block rejects attach */
    std::uint32_t bad_ver = PacketBuffer::kVersion - 1U;
    std::memcpy(reg.data(), &bad_ver, sizeof(bad_ver));
    EXPECT_THROW(
        PacketBuffer(reg.data(), bytes, 2, sizeof(LargePacket), false),
        std::runtime_error
    );
}

TEST(PacketBufferTest, DestructorReleasesLatestPinnedSlot)
{
    const std::size_t bytes = PacketBuffer::regionSize(2, sizeof(LargePacket));
    AlignedBuffer reg(bytes);

    {
        PacketBuffer writer(reg.data(), bytes, 2, sizeof(LargePacket), true);
        auto h = writer.tryReserve();
        ASSERT_TRUE(h.has_value());
        ASSERT_TRUE(writer.commit(std::move(*h), sizeof(LargePacket)));
    }

    MemPool pool(
        reg.data() + PacketBuffer::kControlSize,
        bytes - PacketBuffer::kControlSize,
        2,
        sizeof(LargePacket),
        false
    );
    auto s0 = pool.tryAlloc();
    auto s1 = pool.tryAlloc();
    EXPECT_TRUE(s0.has_value());
    EXPECT_TRUE(s1.has_value());
    EXPECT_FALSE(pool.tryAlloc().has_value());
}

TEST(PacketBufferTest, SingleWriterMultiReaderConcurrentConsistency)
{
    constexpr std::uint32_t kSlots = 8;
    const std::size_t bytes = PacketBuffer::regionSize(kSlots, sizeof(LargePacket));
    AlignedBuffer reg(bytes);
    PacketBuffer writer(reg.data(), bytes, kSlots, sizeof(LargePacket), true);

    std::atomic<bool> done { false };
    std::atomic<int> ready_readers { 0 };
    std::atomic<std::uint64_t> reads { 0 };

    constexpr int kReaders = 4;
    std::vector<std::thread> threads;
    threads.reserve(kReaders);
    for (int i = 0; i < kReaders; ++i)
    {
        threads.emplace_back([&]() {
            PacketBuffer reader(reg.data(), bytes, kSlots, sizeof(LargePacket), false);
            ready_readers.fetch_add(1, std::memory_order_release);
            std::uint64_t last_seq = 0;
            while (!done.load(std::memory_order_acquire))
            {
                auto rh = reader.tryAcquire();
                if (!rh)
                {
                    continue;
                }
                const auto* pkt = rh->as<LargePacket>();
                ASSERT_NE(pkt, nullptr);
                EXPECT_EQ(pkt->tag, pkt->seq * 31ULL + 7ULL);
                EXPECT_GE(pkt->seq, last_seq);
                last_seq = pkt->seq;
                reads.fetch_add(1, std::memory_order_relaxed);
            }
        });
    }

    while (ready_readers.load(std::memory_order_acquire) < kReaders)
    {
        std::this_thread::yield();
    }

    for (std::uint64_t seq = 1; seq <= 15000; ++seq)
    {
        auto wh = writer.tryReserve();
        if (!wh)
        {
            std::this_thread::yield();
            continue;
        }
        auto* pkt = wh->as<LargePacket>();
        pkt->seq = seq;
        pkt->tag = seq * 31ULL + 7ULL;
        ASSERT_TRUE(writer.commit(std::move(*wh), sizeof(LargePacket)));
    }

    done.store(true, std::memory_order_release);
    for (auto& t: threads)
    {
        t.join();
    }

    EXPECT_GT(reads.load(std::memory_order_relaxed), 0U);
}

} // namespace
