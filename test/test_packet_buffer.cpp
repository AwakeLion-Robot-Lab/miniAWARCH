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
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/utils/mempool.hpp"
#include "miniawarch/utils/packet_buffer.hpp"
#include "miniawarch/utils/seqlock.hpp"
#include "utils.hpp"

namespace {

using mar::test::AlignedBuffer;
using mar::utils::MemPool;
using mar::utils::PacketBuffer;

struct LargePacket {
    std::uint64_t seq;
    std::uint64_t tag;
    std::uint8_t body[240];
};

static_assert(sizeof(LargePacket) == 256);
static_assert(sizeof(PacketBuffer::Descriptor) == 24);

TEST(PacketBufferTest, LayoutValidationAndTopicNameEncoding)
{
    const std::size_t bytes = PacketBuffer::getRegionSize(4, sizeof(LargePacket));
    ASSERT_GT(bytes, PacketBuffer::kControlSize);
    const std::size_t pool_end =
        PacketBuffer::kControlSize + MemPool::getTotalSize(4, sizeof(LargePacket));
    EXPECT_EQ(
        bytes,
        mar::utils::alignUp(pool_end, mar::kCacheLineSize) + mar::kCacheLineSize
            + 4U * sizeof(PacketBuffer::Descriptor)
    );
    const std::size_t bytes_two = PacketBuffer::getRegionSize(2, sizeof(LargePacket));
    const std::size_t pool_end_two =
        PacketBuffer::kControlSize + MemPool::getTotalSize(2, sizeof(LargePacket));
    EXPECT_EQ(
        bytes_two,
        mar::utils::alignUp(pool_end_two, mar::kCacheLineSize) + mar::kCacheLineSize
            + 2U * sizeof(PacketBuffer::Descriptor)
    );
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
    EXPECT_EQ(writer.getSlotCount(), 4U);
    EXPECT_EQ(writer.getSlotSize(), sizeof(LargePacket));
    EXPECT_EQ(writer.getSlotStride(), 256U);
    EXPECT_EQ(writer.getPosition(), 0U);
    EXPECT_EQ(writer.getDroppedCount(), 0U);

    PacketBuffer reader(reg.data(), bytes, 4, sizeof(LargePacket), false);
    EXPECT_EQ(reader.getSlotCount(), 4U);
    EXPECT_FALSE(reader.tryAcquire().has_value());

    namespace layout = mar::comm::layout;
    const std::string a = layout::encodeTopicSHMName("robot/imu_raw");
    const std::string b = layout::encodeTopicSHMName("robot_imu/raw");
    EXPECT_NE(a, b);
    EXPECT_EQ(a, layout::encodeTopicSHMName("robot/imu_raw"));
    EXPECT_EQ(a.find('/'), std::string::npos);

    EXPECT_THROW((void)layout::encodeTopicSHMName(""), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicSHMName("/imu"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicSHMName("imu/"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicSHMName("a//b"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicSHMName("a/../b"), std::invalid_argument);
    EXPECT_THROW((void)layout::encodeTopicSHMName("a/b*"), std::invalid_argument);
}

TEST(PacketBufferTest, ReserveCommitAcquireAndDropAccounting)
{
    const std::size_t bytes = PacketBuffer::getRegionSize(2, sizeof(LargePacket));
    AlignedBuffer reg(bytes);
    PacketBuffer writer(reg.data(), bytes, 2, sizeof(LargePacket), true);
    PacketBuffer reader(reg.data(), bytes, 2, sizeof(LargePacket), false);

    AlignedBuffer other_reg(bytes);
    PacketBuffer other(other_reg.data(), bytes, 2, sizeof(LargePacket), true);
    auto foreign = other.tryReserve();
    ASSERT_TRUE(foreign.has_value());
    EXPECT_FALSE(writer.commit(std::move(*foreign), sizeof(LargePacket)));
    EXPECT_EQ(writer.getDroppedCount(), 1U);

    auto bad_zero = writer.tryReserve();
    ASSERT_TRUE(bad_zero.has_value());
    EXPECT_FALSE(writer.commit(std::move(*bad_zero), 0));
    EXPECT_EQ(writer.getDroppedCount(), 2U);

    auto bad_over = writer.tryReserve();
    ASSERT_TRUE(bad_over.has_value());
    EXPECT_FALSE(writer.commit(std::move(*bad_over), sizeof(LargePacket) + 1));
    EXPECT_EQ(writer.getDroppedCount(), 3U);

    EXPECT_FALSE(writer.commit(PacketBuffer::WriteHandle {}, sizeof(LargePacket)));
    EXPECT_EQ(writer.getDroppedCount(), 4U);

    auto h1 = writer.tryReserve();
    ASSERT_TRUE(h1.has_value());
    h1->as<LargePacket>()->seq = 101;
    h1->as<LargePacket>()->tag = 0x1111ULL;
    ASSERT_TRUE(writer.commit(std::move(*h1), sizeof(LargePacket)));
    EXPECT_EQ(writer.getPosition(), 1U);

    std::uint64_t pos = 0;
    auto r1 = reader.tryAcquire(&pos);
    ASSERT_TRUE(r1.has_value());
    EXPECT_EQ(pos, 1U);
    EXPECT_EQ(r1->getSize(), sizeof(LargePacket));
    EXPECT_EQ(r1->as<LargePacket>()->seq, 101U);

    auto h2 = writer.tryReserve();
    ASSERT_TRUE(h2.has_value());
    h2->as<LargePacket>()->seq = 202;
    ASSERT_TRUE(writer.commit(std::move(*h2), sizeof(LargePacket)));
    EXPECT_EQ(writer.getPosition(), 2U);

    EXPECT_FALSE(writer.tryReserve().has_value());
    EXPECT_EQ(writer.getDroppedCount(), 5U);

    r1->reset();
    auto h3 = writer.tryReserve();
    ASSERT_TRUE(h3.has_value());
    h3->as<LargePacket>()->seq = 303;
    ASSERT_TRUE(writer.commit(std::move(*h3), sizeof(LargePacket)));

    auto r3 = reader.tryAcquire(&pos);
    ASSERT_TRUE(r3.has_value());
    EXPECT_EQ(pos, 3U);
    EXPECT_EQ(r3->getOffset(), 0U);
    EXPECT_EQ(r3->as<LargePacket>()->seq, 303U);
    r3->reset();

    /* tail-aligned slice commit/acquire, SIZE_MAX overflow guard, and out_position preservation */
    auto bad_slice = writer.tryReserve();
    ASSERT_TRUE(bad_slice.has_value());
    EXPECT_FALSE(writer.commit(std::move(*bad_slice), 16, sizeof(LargePacket) - 8));
    EXPECT_EQ(writer.getDroppedCount(), 6U);

    auto bad_max = writer.tryReserve();
    ASSERT_TRUE(bad_max.has_value());
    EXPECT_FALSE(writer.commit(std::move(*bad_max), 16, std::numeric_limits<std::size_t>::max()));
    EXPECT_EQ(writer.getDroppedCount(), 7U);

    auto h4 = writer.tryReserve();
    ASSERT_TRUE(h4.has_value());
    constexpr std::size_t kTailSize = 48;
    constexpr std::size_t kTailOffset = sizeof(LargePacket) - kTailSize;
    std::memset(h4->getData() + kTailOffset, 0xAB, kTailSize);
    ASSERT_TRUE(writer.commit(std::move(*h4), kTailSize, kTailOffset));

    auto r4 = reader.tryAcquire(&pos);
    ASSERT_TRUE(r4.has_value());
    EXPECT_EQ(pos, 4U);
    EXPECT_EQ(r4->getOffset(), kTailOffset);
    EXPECT_EQ(r4->getSize(), kTailSize);
    EXPECT_EQ(static_cast<unsigned char>(r4->getData()[0]), 0xABU);
    EXPECT_EQ(static_cast<unsigned char>(r4->getData()[kTailSize - 1U]), 0xABU);
    r4->reset();

    /* control block metadata mismatch rejects attach */
    std::uint64_t bad_region_bytes = 0;
    std::memcpy(reg.data(), &bad_region_bytes, sizeof(bad_region_bytes));
    EXPECT_THROW(
        PacketBuffer(reg.data(), bytes, 2, sizeof(LargePacket), false),
        std::runtime_error
    );
}

TEST(PacketBufferTest, DestructorReleasesLatestPinnedSlot)
{
    const std::size_t bytes = PacketBuffer::getRegionSize(2, sizeof(LargePacket));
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
    const std::size_t bytes = PacketBuffer::getRegionSize(kSlots, sizeof(LargePacket));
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
            auto consume_one = [&]() {
                auto rh = reader.tryAcquire();
                if (!rh)
                {
                    return;
                }
                const auto* pkt = rh->as<LargePacket>();
                ASSERT_NE(pkt, nullptr);
                EXPECT_EQ(pkt->tag, pkt->seq * 31ULL + 7ULL);
                EXPECT_GE(pkt->seq, last_seq);
                last_seq = pkt->seq;
                reads.fetch_add(1, std::memory_order_relaxed);
            };
            while (!done.load(std::memory_order_acquire))
            {
                consume_one();
            }
            consume_one();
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

TEST(PacketBufferTest, SequentialAcquireElasticHistoryOverrunAndShedding)
{
    constexpr std::uint32_t kSlots = 8;
    const std::size_t bytes = PacketBuffer::getRegionSize(kSlots, sizeof(LargePacket));
    AlignedBuffer reg(bytes);
    PacketBuffer writer(reg.data(), bytes, kSlots, sizeof(LargePacket), true);
    PacketBuffer reader_seq(reg.data(), bytes, kSlots, sizeof(LargePacket), false);
    PacketBuffer reader_latest(reg.data(), bytes, kSlots, sizeof(LargePacket), false);

    EXPECT_EQ(writer.getHistoryCapacity(), 7U);
    EXPECT_EQ(reader_seq.getHistoryCapacity(), 7U);

    /* burst getHistoryCapacity() = 7 frames: sequential reads all 7 with 0 misses */
    for (std::uint64_t seq = 1; seq <= 7; ++seq)
    {
        auto wh = writer.tryReserve();
        ASSERT_TRUE(wh.has_value());
        wh->as<LargePacket>()->seq = seq;
        wh->as<LargePacket>()->tag = seq * 13ULL;
        ASSERT_TRUE(writer.commit(std::move(*wh), sizeof(LargePacket)));
    }
    EXPECT_EQ(writer.getDroppedCount(), 0U);

    std::uint64_t seq_idx = 0;
    for (std::uint64_t expected = 1; expected <= 7; ++expected)
    {
        std::uint64_t missed = 99;
        auto rh = reader_seq.tryAcquireSequential(seq_idx, &missed);
        ASSERT_TRUE(rh.has_value());
        EXPECT_EQ(missed, 0U);
        EXPECT_EQ(rh->as<LargePacket>()->seq, expected);
        EXPECT_EQ(rh->as<LargePacket>()->tag, expected * 13ULL);
    }
    EXPECT_FALSE(reader_seq.tryAcquireSequential(seq_idx).has_value());

    /* latest reader on the same buffer jumps to frame 7 and reports 6 skipped */
    std::uint64_t latest_idx = 0;
    std::uint64_t latest_missed = 0;
    auto latest_rh = reader_latest.tryAcquireLatest(latest_idx, &latest_missed);
    ASSERT_TRUE(latest_rh.has_value());
    EXPECT_EQ(latest_rh->as<LargePacket>()->seq, 7U);
    EXPECT_EQ(latest_missed, 6U);
    EXPECT_EQ(latest_idx, 7U);
    latest_rh->reset();

    /* burst 12 frames past retention capacity: oldest 5 evicted, next 7 intact */
    for (std::uint64_t seq = 8; seq <= 19; ++seq)
    {
        auto wh = writer.tryReserve();
        ASSERT_TRUE(wh.has_value());
        wh->as<LargePacket>()->seq = seq;
        wh->as<LargePacket>()->tag = seq * 13ULL;
        ASSERT_TRUE(writer.commit(std::move(*wh), sizeof(LargePacket)));
    }
    EXPECT_EQ(writer.getDroppedCount(), 0U);

    std::uint64_t first_missed = 0;
    auto catchup = reader_seq.tryAcquireSequential(seq_idx, &first_missed);
    ASSERT_TRUE(catchup.has_value());
    EXPECT_EQ(first_missed, 5U);
    EXPECT_EQ(catchup->as<LargePacket>()->seq, 13U);
    for (std::uint64_t expected = 14; expected <= 19; ++expected)
    {
        std::uint64_t missed = 99;
        auto rh = reader_seq.tryAcquireSequential(seq_idx, &missed);
        ASSERT_TRUE(rh.has_value());
        EXPECT_EQ(missed, 0U);
        EXPECT_EQ(rh->as<LargePacket>()->seq, expected);
    }
    EXPECT_FALSE(reader_seq.tryAcquireSequential(seq_idx).has_value());

    /* elastic history shedding under live reader pins in a small depth=4 pool */
    const std::size_t small_bytes = PacketBuffer::getRegionSize(4, sizeof(LargePacket));
    AlignedBuffer small_reg(small_bytes);
    PacketBuffer small_writer(small_reg.data(), small_bytes, 4, sizeof(LargePacket), true);
    PacketBuffer small_reader(small_reg.data(), small_bytes, 4, sizeof(LargePacket), false);
    EXPECT_EQ(small_writer.getHistoryCapacity(), 3U);

    std::uint64_t small_idx = 0;
    std::vector<PacketBuffer::ReadHandle> pinned;
    for (std::uint64_t seq = 1; seq <= 2; ++seq)
    {
        auto wh = small_writer.tryReserve();
        ASSERT_TRUE(wh.has_value());
        wh->as<LargePacket>()->seq = seq;
        wh->as<LargePacket>()->tag = 0xAA00ULL + seq;
        ASSERT_TRUE(small_writer.commit(std::move(*wh), sizeof(LargePacket)));
        auto rh = small_reader.tryAcquireSequential(small_idx);
        ASSERT_TRUE(rh.has_value());
        pinned.push_back(std::move(*rh));
    }

    /* 2 slots pinned by live reader, 2 remaining slots allow continuous non-blocking publish */
    for (std::uint64_t seq = 3; seq <= 50; ++seq)
    {
        auto wh = small_writer.tryReserve();
        ASSERT_TRUE(wh.has_value());
        wh->as<LargePacket>()->seq = seq;
        wh->as<LargePacket>()->tag = 0xAA00ULL + seq;
        ASSERT_TRUE(small_writer.commit(std::move(*wh), sizeof(LargePacket)));
    }
    EXPECT_EQ(small_writer.getDroppedCount(), 0U);
    EXPECT_EQ(pinned[0].as<LargePacket>()->seq, 1U);
    EXPECT_EQ(pinned[0].as<LargePacket>()->tag, 0xAA01ULL);
    EXPECT_EQ(pinned[1].as<LargePacket>()->seq, 2U);
    EXPECT_EQ(pinned[1].as<LargePacket>()->tag, 0xAA02ULL);
}

TEST(PacketBufferTest, SequentialReadRetriesOldestRemainingSlotAfterConcurrentOverwrite)
{
    std::atomic<std::uint64_t> seq[4] {};
    std::atomic<std::uint64_t> head { 0 };
    std::atomic<std::uint64_t> idx { 0 };
    unsigned values[4] {};
    auto publish = [&](unsigned value) {
        mar::utils::seqlockWrite(seq, value, 3, &head, [&](std::size_t i) {
            values[i] = value;
        });
    };
    for (unsigned i = 0; i < 4; ++i)
    {
        publish(i);
    }
    std::uint64_t missed = 0;
    const auto value = mar::utils::seqlockReadSequential<unsigned>(
        seq,
        3,
        &head,
        &idx,
        [&](std::size_t i) {
            const auto snapshot = values[i];
            if (snapshot == 0)
            {
                publish(4);
            }
            return snapshot;
        },
        [](unsigned discarded) { EXPECT_EQ(discarded, 0U); },
        &missed
    );
    ASSERT_TRUE(value);
    EXPECT_EQ(*value, 1U);
    EXPECT_EQ(missed, 1U);
    EXPECT_EQ(idx.load(), 2U);
}

TEST(PacketBufferTest, SequentialReadEscapesContinuousOverrunDeterministically)
{
    auto verify_rate =
        [](unsigned writes_per_attempt, unsigned expected_value, std::size_t expected_discards) {
            std::atomic<std::uint64_t> seq[8] {};
            std::atomic<std::uint64_t> head { 0 };
            std::atomic<std::uint64_t> idx { 0 };
            unsigned values[8] {};
            auto publish = [&](unsigned value) {
                mar::utils::seqlockWrite(seq, value, 7, &head, [&](std::size_t i) {
                    values[i] = value;
                });
            };
            unsigned next_seq = 0;
            for (; next_seq < 16U; ++next_seq)
            {
                publish(next_seq);
            }

            std::uint64_t missed = 0;
            std::size_t discards = 0;
            const auto value = mar::utils::seqlockReadSequential<unsigned>(
                seq,
                7,
                &head,
                &idx,
                [&](std::size_t i) {
                    const auto snapshot = values[i];
                    for (unsigned w = 0; w < writes_per_attempt; ++w)
                    {
                        publish(next_seq++);
                    }
                    return snapshot;
                },
                [&](unsigned) { ++discards; },
                &missed
            );
            ASSERT_TRUE(value) << "writes_per_attempt=" << writes_per_attempt;
            EXPECT_EQ(*value, expected_value);
            EXPECT_EQ(missed, static_cast<std::uint64_t>(expected_value));
            EXPECT_EQ(idx.load(), static_cast<std::uint64_t>(expected_value + 1U));
            EXPECT_EQ(discards, expected_discards);
        };

    verify_rate(1U, 14U, 2U);
    verify_rate(2U, 16U, 2U);
    verify_rate(5U, 29U, 3U);
}

TEST(PacketBufferTest, SequentialReadMakesProgressUnderContinuousWriterOverrun)
{
    struct Frame {
        std::uint64_t seq;
        std::uint64_t tag;
    };

    constexpr std::size_t kDepth = 16;
    constexpr std::uint64_t kMask = kDepth - 1;
    std::atomic<std::uint64_t> seq[kDepth] {};
    std::atomic<std::uint64_t> head { 0 };
    std::atomic<std::uint64_t> idx { 0 };
    alignas(64) Frame slots[kDepth] {};

    std::atomic<bool> stop { false };
    std::atomic<bool> writer_ready { false };
    std::thread writer([&]() {
        std::uint64_t next_seq = 0;
        for (; next_seq < kDepth * 2; ++next_seq)
        {
            const Frame frame { next_seq + 1ULL, (next_seq + 1ULL) * 31ULL + 7ULL };
            mar::utils::seqlockWrite(seq, next_seq, kMask, &head, [&](std::size_t slot) {
                mar::utils::details::seqlockAtomicStoreBytes(
                    &slots[slot],
                    &frame,
                    sizeof(frame)
                );
            });
        }
        writer_ready.store(true, std::memory_order_release);
        while (!stop.load(std::memory_order_acquire))
        {
            const Frame frame { next_seq + 1ULL, (next_seq + 1ULL) * 31ULL + 7ULL };
            mar::utils::seqlockWrite(seq, next_seq, kMask, &head, [&](std::size_t slot) {
                mar::utils::details::seqlockAtomicStoreBytes(
                    &slots[slot],
                    &frame,
                    sizeof(frame)
                );
            });
            ++next_seq;
        }
    });

    while (!writer_ready.load(std::memory_order_acquire))
    {
        std::this_thread::yield();
    }

    constexpr std::uint64_t kTargetDelivered = 64;
    std::uint64_t delivered = 0;
    std::uint64_t total_missed = 0;
    std::uint64_t last_seq = 0;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (delivered < kTargetDelivered && std::chrono::steady_clock::now() < deadline)
    {
        std::uint64_t missed = 0;
        const auto frame = mar::utils::seqlockReadSequential<Frame>(
            seq,
            kMask,
            &head,
            &idx,
            [&](std::size_t slot) {
                Frame out {};
                mar::utils::details::seqlockAtomicLoadBytes(&out, &slots[slot], sizeof(out));
                return out;
            },
            [](Frame&&) {},
            &missed
        );
        if (!frame)
        {
            std::this_thread::yield();
            continue;
        }
        EXPECT_GT(frame->seq, last_seq);
        EXPECT_EQ(frame->tag, frame->seq * 31ULL + 7ULL);
        last_seq = frame->seq;
        ++delivered;
        total_missed += missed;
        EXPECT_EQ(delivered + total_missed, idx.load(std::memory_order_relaxed));
    }

    stop.store(true, std::memory_order_release);
    writer.join();

    EXPECT_GE(delivered, kTargetDelivered);
}

TEST(PacketBufferTest, SequentialReaderRetriesRetainedFrameAtLocalHandleLimit)
{
    const auto bytes = PacketBuffer::getRegionSize(4, sizeof(LargePacket));
    AlignedBuffer reg(bytes);
    PacketBuffer writer(reg.data(), bytes, 4, sizeof(LargePacket), true);
    PacketBuffer reader(reg.data(), bytes, 4, sizeof(LargePacket), false);
    auto frame = writer.tryReserve();
    ASSERT_TRUE(frame);
    frame->as<LargePacket>()->seq = 42;
    ASSERT_TRUE(writer.commit(std::move(*frame), sizeof(LargePacket)));
    std::vector<PacketBuffer::ReadHandle> held;
    for (std::size_t i = 0; i < MemPool::kMaxRefCount; ++i)
    {
        auto handle = reader.tryAcquire();
        ASSERT_TRUE(handle);
        held.push_back(std::move(*handle));
    }
    frame = writer.tryReserve();
    ASSERT_TRUE(frame);
    frame->as<LargePacket>()->seq = 43;
    ASSERT_TRUE(writer.commit(std::move(*frame), sizeof(LargePacket)));
    std::uint64_t idx = 0;
    EXPECT_FALSE(reader.tryAcquireSequential(idx));
    EXPECT_EQ(idx, 0U);
    held.pop_back();
    auto retry = reader.tryAcquireSequential(idx);
    ASSERT_TRUE(retry);
    EXPECT_EQ(retry->as<LargePacket>()->seq, 42U);
}

TEST(PacketBufferTest, ConcurrentLatestAndSequentialReadersStress)
{
    constexpr std::uint32_t kSlots = 8;
    const std::size_t bytes = PacketBuffer::getRegionSize(kSlots, sizeof(LargePacket));
    AlignedBuffer reg(bytes);
    PacketBuffer writer(reg.data(), bytes, kSlots, sizeof(LargePacket), true);

    std::atomic<bool> done { false };
    std::atomic<int> ready { 0 };
    std::atomic<std::uint64_t> seq_reads { 0 };
    std::atomic<std::uint64_t> latest_reads { 0 };

    std::thread seq_thread([&]() {
        PacketBuffer reader(reg.data(), bytes, kSlots, sizeof(LargePacket), false);
        ready.fetch_add(1, std::memory_order_release);
        std::uint64_t idx = 0;
        std::uint64_t delivered = 0;
        std::uint64_t total_missed = 0;
        std::uint64_t last_seq = 0;
        auto consume_one = [&]() -> bool {
            std::uint64_t missed = 0;
            auto rh = reader.tryAcquireSequential(idx, &missed);
            if (!rh)
            {
                return false;
            }
            const auto* pkt = rh->as<LargePacket>();
            EXPECT_NE(pkt, nullptr);
            if (pkt == nullptr)
            {
                return false;
            }
            EXPECT_EQ(pkt->tag, pkt->seq * 31ULL + 7ULL);
            EXPECT_GT(pkt->seq, last_seq);
            last_seq = pkt->seq;
            ++delivered;
            total_missed += missed;
            EXPECT_EQ(delivered + total_missed, idx);
            seq_reads.fetch_add(1, std::memory_order_relaxed);
            return true;
        };
        while (!done.load(std::memory_order_acquire))
        {
            (void)consume_one();
        }
        while (consume_one())
        {}
    });

    std::thread latest_thread([&]() {
        PacketBuffer reader(reg.data(), bytes, kSlots, sizeof(LargePacket), false);
        ready.fetch_add(1, std::memory_order_release);
        std::uint64_t idx = 0;
        std::uint64_t delivered = 0;
        std::uint64_t total_missed = 0;
        auto consume_one = [&]() {
            std::uint64_t missed = 0;
            auto rh = reader.tryAcquireLatest(idx, &missed);
            if (!rh)
            {
                return;
            }
            const auto* pkt = rh->as<LargePacket>();
            ASSERT_NE(pkt, nullptr);
            EXPECT_EQ(pkt->tag, pkt->seq * 31ULL + 7ULL);
            ++delivered;
            total_missed += missed;
            EXPECT_EQ(delivered + total_missed, idx);
            latest_reads.fetch_add(1, std::memory_order_relaxed);
        };
        while (!done.load(std::memory_order_acquire))
        {
            consume_one();
        }
        consume_one();
    });

    while (ready.load(std::memory_order_acquire) < 2)
    {
        std::this_thread::yield();
    }

    for (std::uint64_t seq = 1; seq <= 10000; ++seq)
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
    seq_thread.join();
    latest_thread.join();

    EXPECT_GT(seq_reads.load(std::memory_order_relaxed), 0U);
    EXPECT_GT(latest_reads.load(std::memory_order_relaxed), 0U);
}

TEST(PacketBufferTest, InvalidGeometryAndConstructorRejection)
{
    EXPECT_EQ(PacketBuffer::getRegionSize(0, 64), 0U);
    EXPECT_EQ(PacketBuffer::getRegionSize(1, 64), 0U);
    EXPECT_EQ(PacketBuffer::getRegionSize(3, 64), 0U);
    EXPECT_EQ(PacketBuffer::getRegionSize(2, 0), 0U);
    EXPECT_EQ(PacketBuffer::getRegionSize(2, ~std::uint32_t { 0U }), 0U);

    AlignedBuffer reg(4096U);
    EXPECT_THROW(PacketBuffer(reg.data(), 4096U, 0, 64, true), std::invalid_argument);
    EXPECT_THROW(PacketBuffer(reg.data(), 4096U, 3, 64, true), std::invalid_argument);
    EXPECT_THROW(PacketBuffer(reg.data(), 4096U, 2, 0, true), std::invalid_argument);
}

} // namespace
