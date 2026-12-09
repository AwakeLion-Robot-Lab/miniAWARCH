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

#ifndef COMM__LAYOUT_HPP
#define COMM__LAYOUT_HPP

// C++ standard library
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace miniawarch {
/***
 * @brief inter-process and remote communication layer
 */
namespace comm {
    /***
     * @brief binary shared-memory wire layout and topic naming protocol
     */
    namespace layout {
        /***
         * @brief cache-line alignment unit in bytes
         */
        inline constexpr std::size_t kCacheLineSize = 64;

        /***
         * @brief fixed size of `TopicHeader` in bytes
         */
        inline constexpr std::size_t kHeaderSize = 256;

        /***
         * @brief topic ready magic `"AWIPC"`, published last with release semantics
         */
        inline constexpr std::uint64_t kMagic = 0x4350495741ULL;

        /***
         * @brief binary wire layout version for shared-memory topics
         */
        inline constexpr std::uint32_t kVersion = 2;

        /***
         * @brief compile-time payload threshold separating inline ring and zero-copy pool
         */
        inline constexpr std::size_t kInlineThreshold = 64;

        /***
         * @brief default ring depth for inline topics (`sizeof(MsgT) <= kInlineThreshold`)
         */
        inline constexpr std::size_t kDefaultInlineDepth = 64;

        /***
         * @brief default slot depth for pool topics (`sizeof(MsgT) > kInlineThreshold`)
         */
        inline constexpr std::size_t kDefaultPoolDepth = 8;

        namespace details {
            inline constexpr std::uint64_t kFnvOffsetBasis = 14695981039346656037ULL;
            inline constexpr std::uint64_t kFnvPrime = 1099511628211ULL;

            template<typename MsgT>
            constexpr std::string_view rawTypeSignature() noexcept
            {
#if defined(__clang__) || defined(__GNUC__)
                return __PRETTY_FUNCTION__;
#elif defined(_MSC_VER)
                return __FUNCSIG__;
#else
                return "miniawarch::comm::unknown";
#endif
            }

            inline constexpr bool isValidTopicChar(char c) noexcept
            {
                return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
                    || (c >= '0' && c <= '9') || c == '_' || c == '-' || c == '.';
            }

            inline constexpr std::size_t effectiveAlign(std::size_t type_align) noexcept
            {
                if (type_align == 0 || (type_align & (type_align - 1U)) != 0U)
                {
                    return 0;
                }
                return type_align > kCacheLineSize ? type_align : kCacheLineSize;
            }
        } // namespace details

        /***
         * @brief customization point providing a stable explicit name for `MsgT`
         * @tparam MsgT message type
         * @details specialize `TypeTag<MyMsg>` with a static `constexpr std::string_view
         *          name() noexcept` function to pin cross-compiler type identity
         */
        template<typename MsgT>
        struct TypeTag {
            /***
             * @brief default compile-time type identifier derived from compiler signature
             * @return compile-time type signature view
             */
            static constexpr std::string_view name() noexcept
            {
                return details::rawTypeSignature<MsgT>();
            }
        };

        /***
         * @brief compute 64-bit FNV-1a digest over a byte view
         * @param data input string view
         * @param seed initial hash state (defaults to FNV-1a offset basis)
         * @return 64-bit FNV-1a digest
         */
        [[nodiscard]] inline constexpr std::uint64_t
        fnv1a64(std::string_view data, std::uint64_t seed = details::kFnvOffsetBasis) noexcept
        {
            std::uint64_t hash = seed;
            for (const char ch: data)
            {
                hash ^= static_cast<std::uint8_t>(ch);
                hash *= details::kFnvPrime;
            }
            return hash;
        }

        /***
         * @brief compute compile-time 64-bit type identity mixing name, size, and alignment
         * @tparam MsgT message type
         * @return non-zero 64-bit type hash
         */
        template<typename MsgT>
        [[nodiscard]] constexpr std::uint64_t typeId() noexcept
        {
            std::uint64_t hash = fnv1a64(TypeTag<MsgT>::name());
            const std::uint64_t sz = static_cast<std::uint64_t>(sizeof(MsgT));
            const std::uint64_t al = static_cast<std::uint64_t>(alignof(MsgT));
            for (int shift = 0; shift < 64; shift += 8)
            {
                hash ^= (sz >> shift) & 0xFFULL;
                hash *= details::kFnvPrime;
            }
            for (int shift = 0; shift < 64; shift += 8)
            {
                hash ^= (al >> shift) & 0xFFULL;
                hash *= details::kFnvPrime;
            }
            return hash == 0ULL ? 1ULL : hash;
        }

        /***
         * @brief check whether `n` is a power of 2 and at least 2
         * @param n candidate capacity or depth
         * @return `true` when `n >= 2` and power of 2
         */
        [[nodiscard]] inline constexpr bool isPow2(std::size_t n) noexcept
        {
            return n >= 2U && (n & (n - 1U)) == 0U;
        }

        /***
         * @brief round `value` up to a multiple of power-of-2 `align`
         * @param value input byte value
         * @param align alignment (must be a power of 2)
         * @return aligned byte value, or `0` on overflow
         */
        [[nodiscard]] inline constexpr std::size_t
        alignUp(std::size_t value, std::size_t align) noexcept
        {
            if (value > std::numeric_limits<std::size_t>::max() - (align - 1U))
            {
                return 0;
            }
            return (value + (align - 1U)) & ~(align - 1U);
        }

        /***
         * @brief 256-byte shared-memory topic header located at segment offset 0
         * @details cache line 0 holds immutable topic contract metadata with `magic` stored last
         *          using release semantics; cache line 1 isolates inline publish progress `head`;
         *          cache lines 2 and 3 remain zero-reserved for future wire extensions
         */
        struct alignas(kCacheLineSize) TopicHeader {
            /***
             * @brief topic ready magic (`kMagic`), published last with `memory_order_release`
             */
            std::atomic<std::uint64_t> magic;

            /***
             * @brief wire format version (`kVersion`)
             */
            std::uint32_t version;

            /***
             * @brief `sizeof(MsgT)` in bytes
             */
            std::uint32_t type_size;

            /***
             * @brief `alignof(MsgT)` in bytes
             */
            std::uint32_t type_align;

            /***
             * @brief configured inline ring depth or pool slot count
             */
            std::uint32_t depth;

            /***
             * @brief compile-time `typeId<MsgT>()` contract digest
             */
            std::uint64_t type_id;

            /***
             * @brief total shared-memory mapping length in bytes
             */
            std::uint64_t total_bytes;

            /***
             * @brief slot stride in bytes for inline mode (`0` in pool mode)
             */
            std::uint32_t inline_stride;

            /***
             * @brief channel mode flag (`0` = inline ring, `1` = `PacketBuffer` + `MemPool`)
             */
            std::uint8_t pool_mode;

            /***
             * @brief zero-initialized padding completing cache line 0
             */
            std::uint8_t reserved0[19];

            /***
             * @brief monotonic publish sequence counter for inline topics (cache line 1)
             */
            alignas(kCacheLineSize) std::atomic<std::uint64_t> head;

            /***
             * @brief zero-initialized extension space (cache lines 2 and 3)
             */
            alignas(kCacheLineSize) std::uint8_t reserved1[128];
        };

        static_assert(
            sizeof(TopicHeader) == kHeaderSize,
            "TopicHeader must occupy exactly 256 bytes"
        );
        static_assert(
            alignof(TopicHeader) == kCacheLineSize,
            "TopicHeader must be 64-byte aligned"
        );
        static_assert(
            offsetof(TopicHeader, head) == kCacheLineSize,
            "TopicHeader::head must reside on cache line 1"
        );
        static_assert(
            offsetof(TopicHeader, reserved1) == 2 * kCacheLineSize,
            "TopicHeader::reserved1 must begin on cache line 2"
        );

        /***
         * @brief compute inline slot stride aligned to `max(64, type_align)`
         * @param type_size message size in bytes
         * @param type_align message alignment in bytes (power of 2)
         * @return aligned slot stride, or `0` on invalid input or overflow
         */
        [[nodiscard]] inline constexpr std::size_t
        inlineStride(std::size_t type_size, std::size_t type_align) noexcept
        {
            const std::size_t align = details::effectiveAlign(type_align);
            if (type_size == 0 || align == 0)
            {
                return 0;
            }
            return alignUp(type_size, align);
        }

        /***
         * @brief byte offset of the inline seqlock sequence array right after `TopicHeader`
         * @return `kHeaderSize` (256 bytes)
         */
        [[nodiscard]] inline constexpr std::size_t inlineSeqOffset() noexcept
        {
            return kHeaderSize;
        }

        /***
         * @brief byte offset of the aligned inline message data array
         * @param depth inline ring slot count (power of 2 and `>= 2`)
         * @param type_align message alignment in bytes
         * @return byte offset, or `0` on invalid input or overflow
         */
        [[nodiscard]] inline constexpr std::size_t
        inlineDataOffset(std::size_t depth, std::size_t type_align) noexcept
        {
            const std::size_t align = details::effectiveAlign(type_align);
            if (!isPow2(depth) || align == 0)
            {
                return 0;
            }
            if (depth > (std::numeric_limits<std::size_t>::max() - kHeaderSize)
                    / sizeof(std::atomic<std::uint64_t>))
            {
                return 0;
            }
            return alignUp(kHeaderSize + depth * sizeof(std::atomic<std::uint64_t>), align);
        }

        /***
         * @brief total shared-memory byte length required for an inline topic
         * @param depth inline ring slot count (power of 2 and `>= 2`)
         * @param type_size message size in bytes
         * @param type_align message alignment in bytes
         * @return total byte length, or `0` on invalid input or overflow
         */
        [[nodiscard]] inline constexpr std::size_t inlineRegionSize(
            std::size_t depth,
            std::size_t type_size,
            std::size_t type_align
        ) noexcept
        {
            const std::size_t data_off = inlineDataOffset(depth, type_align);
            const std::size_t stride = inlineStride(type_size, type_align);
            if (data_off == 0 || stride == 0)
            {
                return 0;
            }
            if (depth > (std::numeric_limits<std::size_t>::max() - data_off) / stride)
            {
                return 0;
            }
            return data_off + depth * stride;
        }

        /***
         * @brief byte offset of `PacketBuffer` inside a pool topic segment
         * @return `kHeaderSize` (256 bytes)
         */
        [[nodiscard]] inline constexpr std::size_t poolOffset() noexcept
        {
            return kHeaderSize;
        }

        /***
         * @brief compute total segment byte length for a pool topic given `PacketBuffer` size
         * @param packet_buffer_bytes byte length returned by `PacketBuffer::regionSize()`
         * @return `poolOffset() + packet_buffer_bytes`, or `0` on invalid input or overflow
         */
        [[nodiscard]] inline constexpr std::size_t
        poolTopicRegionSize(std::size_t packet_buffer_bytes) noexcept
        {
            if (packet_buffer_bytes == 0
                || packet_buffer_bytes > std::numeric_limits<std::size_t>::max() - poolOffset())
            {
                return 0;
            }
            return poolOffset() + packet_buffer_bytes;
        }

        /***
         * @brief validate hierarchical `<namespace>/<topic>` and encode a deterministic SHM name
         * @param topic topic path such as `"imu"` or `"robot/sensors/imu"`
         * @return collision-resistant POSIX-safe name `<sanitized>_<16-hex-fnv1a64>` suitable
         *         for `osal::SHM<SHMType::Normal>` (which prepends `/aw_`)
         * @throw std::invalid_argument empty topic, leading/trailing slash, empty segment,
         *                              dot segment, or unsupported character
         */
        [[nodiscard]] inline std::string encodeTopicShmName(std::string_view topic)
        {
            if (topic.empty() || topic.front() == '/' || topic.back() == '/')
            {
                throw std::invalid_argument(
                    "comm::layout: topic must be non-empty without leading or trailing '/'"
                );
            }

            std::size_t seg_start = 0;
            for (std::size_t i = 0; i <= topic.size(); ++i)
            {
                if (i == topic.size() || topic[i] == '/')
                {
                    const std::string_view segment = topic.substr(seg_start, i - seg_start);
                    if (segment.empty() || segment == "." || segment == "..")
                    {
                        throw std::invalid_argument(
                            "comm::layout: topic contains empty or dot path segment"
                        );
                    }
                    for (const char ch: segment)
                    {
                        if (!details::isValidTopicChar(ch))
                        {
                            throw std::invalid_argument(
                                "comm::layout: topic contains unsupported character"
                            );
                        }
                    }
                    seg_start = i + 1U;
                }
            }

            constexpr std::size_t kMaxPrefixLen = 200;
            const std::size_t prefix_len =
                topic.size() < kMaxPrefixLen ? topic.size() : kMaxPrefixLen;
            std::string encoded;
            encoded.reserve(prefix_len + 1U + 16U);
            for (std::size_t i = 0; i < prefix_len; ++i)
            {
                encoded.push_back(topic[i] == '/' ? '_' : topic[i]);
            }
            encoded.push_back('_');

            static constexpr char kHexDigits[] = "0123456789abcdef";
            const std::uint64_t digest = fnv1a64(topic);
            for (int shift = 60; shift >= 0; shift -= 4)
            {
                encoded.push_back(kHexDigits[(digest >> shift) & 0x0FULL]);
            }
            return encoded;
        }

    } // namespace layout
} // namespace comm
} // namespace miniawarch

#endif //! COMM__LAYOUT_HPP
