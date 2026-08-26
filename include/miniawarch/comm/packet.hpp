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

#ifndef COMM__PACKET_HPP
#define COMM__PACKET_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <optional>

// miniAWARCH library
#include "miniawarch/utils/mempool.hpp"

/***
 * @brief a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief for inter-process and web communication
 */
namespace comm {
    /***
     * @brief single-writer multi-reader latest-wins packet buffer
     * @details inspired by [Intel DPDK mbuf](https://dpdk-docs.readthedocs.io/en/latest/prog_guide/mbuf_lib.html#mbuf-library)
     */
    class PacketBuffer {
    public:
        /***
         * @brief wire descriptor of the latest packet: which pool slot, at
         *        which generation, of what payload size
         * @details published through a single-slot seqlock; the payload
         *          itself lives in the slot (`Borrow::data()`)
         */
        struct Descriptor {
            std::uint64_t slot;
            std::uint64_t generation;
            std::uint64_t size;
        };

        /***
         * @brief writer-side pin handle (the writer's refcount on its own slot)
         */
        using Handle = utils::MemPool::Handle;

        /***
         * @brief reader-side zero-copy packet view (RAII, pins the slot)
         */
        using Borrow = utils::MemPool::Borrow;

        /***
         * @brief sentinel for an invalid/empty slot handle
         */
        static constexpr std::uint64_t invalid_slot = utils::MemPool::invalid_slot;

        /***
         * @brief control-area version
         */
        static constexpr std::uint32_t version = 1;

        /***
         * @brief constructor: build a view onto a packet-buffer region
         * @param base pointer to a zero-initialized, 64-aligned region of at
         *             least region_size(slot_count, slot_size) bytes
         * @param slot_count pool slot count, must be a power of 2 and >= 2
         * @param slot_size fixed max payload size in bytes, must be > 0
         * @param initialize true = owner: stamp the control area and seed the
         *                   pool; false = joiner: validate the region and
         *                   attach read-only
         */
        PacketBuffer(
            void* base,
            std::uint32_t slot_count,
            std::uint32_t slot_size,
            bool initialize = true
        );

        /***
         * @brief destructor: does NOT free memory (the region is caller-owned)
         */
        ~PacketBuffer() = default;

        PacketBuffer(const PacketBuffer&) = delete;
        PacketBuffer& operator=(const PacketBuffer&) = delete;

        /***
         * @brief begin building a packet: allocate a pool slot and return its
         *        writable payload (zero-copy write-in-place)
         * @param size payload size in bytes, must be in (0, slot_size]
         * @note pair with `commit`; a second `begin` before `commit` silently
         *       releases the abandoned slot
         */
        std::byte* begin(std::size_t size) noexcept;

        /***
         * @brief publish the packet started by `begin`
         * @param size payload size actually committed, in bytes
         */
        bool commit(std::size_t size) noexcept;

        /***
         * @brief acquire the latest packet
         * @param out_position [out] if non-null, set to the descriptor position
         *        actually consumed — the producer head at the moment the
         *        descriptor was read. A caller that tracks "anything newer?"
         *        should advance on THIS value, not on the head re-read after
         *        acquire returns, or a frame committed in between is skipped.
         */
        std::optional<Borrow> acquire(std::uint64_t* out_position = nullptr) noexcept;

        /***
         * @brief number of packets dropped because the pool was full
         * @return dropped-packet counter of the region control area
         */
        std::uint64_t dropped() const noexcept;

        /***
         * @brief monotonic position of the last committed packet
         * @return the descriptor seqlock write index (0 = nothing published yet)
         */
        std::uint64_t position() const noexcept;

        /***
         * @brief max payload size of the region
         */
        std::uint32_t slot_size() const noexcept;

        /***
         * @brief pool slot count of the region
         */
        std::uint32_t slot_count() const noexcept;

        /***
         * @brief total bytes the region occupies
         * @param slot_count slot count (power of 2, >= 2)
         * @param slot_size fixed max payload size
         * @return region size for layout computations
         */
        static constexpr std::size_t
        region_size(std::uint32_t slot_count, std::uint32_t slot_size) noexcept;

    private:
        /***
         * @brief control area layout (bytes, relative to the 64-aligned base):
         *        version@0 slot_count@4 slot_size@8 pad@12 seq@16 head@24
         *        dropped@32 desc@40, padded so the pool base stays 64-aligned
         */
        static constexpr std::size_t version_offset = 0;
        static constexpr std::size_t slot_count_offset = 4;
        static constexpr std::size_t slot_size_offset = 8;
        static constexpr std::size_t seq_offset = 16;
        static constexpr std::size_t head_offset = 24;
        static constexpr std::size_t dropped_offset = 32;
        static constexpr std::size_t desc_offset = 40;
        static constexpr std::size_t control_size = 128;

        /***
         * @brief MemPool base, right after the control area (64-aligned)
         */
        static constexpr std::size_t pool_offset = control_size;

        std::byte* base_ = nullptr;

        /***
         * @brief ref-counted slot pool; emplaced in the constructor so the
         *        owner can stamp the control area BEFORE the pool magic release
         *        store publishes the whole region
         */
        std::optional<utils::MemPool> pool_;

        /***
         * @brief seqlock sequence (single slot) for the descriptor
         */
        std::atomic<std::uint64_t>* seq_ = nullptr;

        /***
         * @brief seqlock write index of the descriptor slot
         */
        std::atomic<std::uint64_t>* head_ = nullptr;

        /***
         * @brief dropped-packet counter of the region control area
         */
        std::atomic<std::uint64_t>* dropped_ = nullptr;

        /***
         * @brief latest packet descriptor (the seqlock's data slot)
         */
        Descriptor* desc_ = nullptr;

        /***
         * @brief writer pin on the latest committed packet (released when the
         *        next packet supersedes it)
         */
        Handle prev_ { invalid_slot, 0 };

        /***
         * @brief writer pin on the packet being built (allocated by begin,
         *        published by commit)
         */
        Handle pending_ { invalid_slot, 0 };

        /***
         * @brief writer seqlock position (next descriptor sequence)
         */
        std::uint64_t pos_ = 0;

        /***
         * @brief pool slot count and max payload size
         */
        std::uint32_t slot_count_ = 0;
        std::uint32_t slot_size_ = 0;
    };

    /***
     * @brief wire layout of a shared topic region
     * @details a topic is either an inline ring (small messages: header +
     *          per-slot seqlock ring, one memcpy each way) or a pool topic
     *          (large messages: header + PacketBuffer, zero-copy borrows).
     *          pool_mode in the header tells a joiner which payload area to
     *          attach. Message bodies stay bare — like ROS2's optional
     *          Header, no transport-forced per-message header.
     */
    namespace layout {
        /***
         * @brief region magic "AWIPC", published LAST by the owner with a
         *        release store; a joiner's acquire load orders the whole region
         */
        constexpr std::uint64_t magic = 0x4350495741ULL;

        /***
         * @brief region header version
         */
        constexpr std::uint32_t version = 1;

        /***
         * @brief messages of sizeof > this become pool topics (when a pool was
         *        configured); small messages stay on the inline ring
         */
        constexpr std::uint32_t pool_threshold_default = 64;

        /***
         * @brief fixed region header size (bytes)
         */
        constexpr std::size_t header_size = 256;

        /* --- header field offsets (bytes, relative to the 64-aligned base) --- */
        constexpr std::size_t magic_off = 0;
        constexpr std::size_t version_off = 8;
        constexpr std::size_t type_size_off = 12;
        constexpr std::size_t is_pod_off = 16;
        constexpr std::size_t pool_mode_off = 17;
        constexpr std::size_t capacity_off = 24;
        constexpr std::size_t mask_off = 28;
        constexpr std::size_t stride_off = 32;
        constexpr std::size_t pool_threshold_off = 36;
        constexpr std::size_t pool_slot_count_off = 40;
        constexpr std::size_t pool_slot_size_off = 44;
        constexpr std::size_t head_off = 64;
        constexpr std::size_t tail_off = 72;

        /***
         * @brief inline ring: per-slot seqlock markers start right after the header
         * @param capacity ring capacity (power of 2, >= 2)
         * @return byte offset
         */
        constexpr std::size_t seq_array_offset(std::size_t capacity) noexcept;

        /***
         * @brief inline ring: message payload area (one MsgT slot per position)
         * @param capacity ring capacity (power of 2, >= 2)
         * @return byte offset
         */
        constexpr std::size_t data_region_offset(std::size_t capacity) noexcept;

        /***
         * @brief bytes an inline topic occupies (header + seq markers + data)
         * @param capacity ring capacity (power of 2, >= 2)
         * @param stride slot stride (== sizeof(MsgT))
         * @return region size in bytes
         */
        constexpr std::size_t total_size(std::size_t capacity, std::size_t stride) noexcept;

        /***
         * @brief byte offset of a pool topic's PacketBuffer, right after the header
         * @return header_size
         */
        constexpr std::size_t pool_header_offset() noexcept;

        /***
         * @brief whether v is a power of 2 and >= 2
         */
        constexpr bool is_pow2(std::size_t v) noexcept;
    } // namespace layout

} // namespace comm
} // namespace miniawarch

#include "miniawarch/impl/comm/packet_impl.hpp"

#endif //! COMM__PACKET_HPP
