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
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>
#include <string_view>
#include <type_traits>

// miniAWARCH library
#include "miniawarch/utils/align.hpp"

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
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
        inline constexpr std::size_t kCacheLineSize = utils::kCacheLineSize;

        /***
         * @brief fixed size of `TopicHeader` in bytes
         */
        inline constexpr std::size_t kHeaderSize = 256;

        /***
         * @brief topic ready magic `"AWIPC"`, published last with release semantics
         */
        inline constexpr std::uint64_t kMagic = 0x4350495741ULL;

        /***
         * @brief topic publication state stored in `TopicHeader::topic_state`
         */
        enum class TopicState : std::uint64_t {
            /***
             * @brief topic has an active owning publisher
             */
            Active = 0ULL,

            /***
             * @brief owning publisher has begun normal teardown
             */
            Closed = 1ULL,
        };

        /***
         * @brief maximum concurrent registered pool subscribers tracked per topic (`0..61`)
         */
        inline constexpr std::uint32_t kMaxPoolSubscribers = 62U;

        /***
         * @brief advisory OFD byte-lock coordinate held by the live owning publisher
         */
        inline constexpr std::size_t kPublisherLockOffset = 3U * kCacheLineSize - 1U;

        /***
         * @brief base advisory OFD byte-lock coordinate for registered pool subscribers (`0..61`)
         */
        inline constexpr std::size_t kSubscriberLockOffset = 3U * kCacheLineSize;

        static_assert(
            kPublisherLockOffset < kSubscriberLockOffset
                && kSubscriberLockOffset + kMaxPoolSubscribers <= kHeaderSize,
            "Publisher and subscriber OFD lock bytes must fit disjointly inside TopicHeader"
        );

        /***
         * @brief compute the advisory OFD byte-lock offset assigned to pool subscriber
         *        `subscriber_id`
         * @param subscriber_id zero-based pool subscriber index in `[0, kMaxPoolSubscribers)`
         * @return byte offset inside `TopicHeader`
         */
        [[nodiscard]] inline constexpr std::size_t getSubscriberLockOffset(
            std::uint32_t subscriber_id
        ) noexcept
        {
            return kSubscriberLockOffset + static_cast<std::size_t>(subscriber_id);
        }

        /***
         * @brief shared-memory data channel mode recorded in `TopicHeader::channel_mode`
         */
        enum class ChannelMode : std::uint8_t {
            /***
             * @brief inline seqlock ring inside `/dev/shm` for small fixed raw POD payloads
             */
            Inline = 0,

            /***
             * @brief zero-copy `PacketBuffer` + `MemPool` carrying raw fixed or variable POD bytes
             */
            RawPool = 1,

            /***
             * @brief `PacketBuffer` + `MemPool` carrying FlatBuffers-serialized non-POD payloads
             */
            SerializedPool = 2,
        };

        /***
         * @brief compile-time payload threshold separating inline ring and zero-copy pool
         */
        inline constexpr std::size_t kInlineThreshold = 64;

        /***
         * @brief default ring depth for inline topics (`sizeof(MsgT) <= kInlineThreshold`)
         */
        inline constexpr std::size_t kDefaultInlineDepth = 64;

        /***
         * @brief default slot depth for pool topics (`RawPool` and `SerializedPool`)
         */
        inline constexpr std::size_t kDefaultPoolDepth = 8;

        /***
         * @brief internal implementation details
         */
        namespace details {
            /***
             * @brief 64-bit FNV-1a offset basis
             */
            inline constexpr std::uint64_t kFnvOffsetBasis = 14695981039346656037ULL;

            /***
             * @brief 64-bit FNV-1a prime multiplier
             */
            inline constexpr std::uint64_t kFnvPrime = 1099591628211ULL;

            /***
             * @brief 32-bit FNV-1a offset basis
             */
            inline constexpr std::uint32_t kFnv32OffsetBasis = 2166136261U;

            /***
             * @brief 32-bit FNV-1a prime multiplier
             */
            inline constexpr std::uint32_t kFnv32Prime = 16777619U;

            /***
             * @brief concept satisfied by types opting into variable-length `RawPool` via
             *        `static constexpr bool kRawVariable = true`
             */
            template<typename T>
            concept HasRawVariableFlagCpt = requires {
                { T::kRawVariable } -> std::convertible_to<bool>;
                requires static_cast<bool>(T::kRawVariable);
            };

            /***
             * @brief concept satisfied by generated types exposing compile-time
             *        `GetFullyQualifiedName()` returning a non-empty string
             * @tparam T candidate message type
             */
            template<typename T>
            concept HasConstexprFullyQualifiedNameCpt = requires {
                { T::GetFullyQualifiedName() } -> std::convertible_to<const char*>;
                typename std::enable_if_t<
                    T::GetFullyQualifiedName() != nullptr
                    && !std::string_view(T::GetFullyQualifiedName()).empty()>;
            };

            /***
             * @brief concept satisfied by `flatc --gen-object-api --gen-name-strings` native tables
             *        whose paired `TableType` exposes `GetFullyQualifiedName()`
             */
            template<typename T>
            concept HasTableTypeFullyQualifiedNameCpt = requires {
                typename T::TableType;
                requires HasConstexprFullyQualifiedNameCpt<typename T::TableType>;
            };

            /***
             * @brief extract compiler-generated type signature string for `MsgT`
             */
            template<typename MsgT>
            constexpr std::string_view rawTypeSignature() noexcept
            {
#if defined(__clang__) || defined(__GNUC__)
                return __PRETTY_FUNCTION__;
#elif defined(_MSC_VER)
                return __FUNCSIG__;
#else
                return "mar::comm::unknown";
#endif
            }

            /***
             * @brief mix byte size and alignment into a 64-bit FNV-1a hash state
             * @param hash current 64-bit FNV-1a digest
             * @param size object size in bytes
             * @param align object alignment in bytes
             * @return non-zero updated 64-bit digest
             */
            inline constexpr std::uint64_t
            mixSizeAndAlign(std::uint64_t hash, std::size_t size, std::size_t align) noexcept
            {
                const std::uint64_t sz = static_cast<std::uint64_t>(size);
                const std::uint64_t al = static_cast<std::uint64_t>(align);
                for (int shift = 0; shift < 64; shift += 8)
                {
                    hash ^= (sz >> shift) & 0xFFULL;
                    hash *= kFnvPrime;
                }
                for (int shift = 0; shift < 64; shift += 8)
                {
                    hash ^= (al >> shift) & 0xFFULL;
                    hash *= kFnvPrime;
                }
                return hash == 0ULL ? 1ULL : hash;
            }

            /***
             * @brief check whether `c` is allowed in a POSIX topic path segment
             */
            inline constexpr bool isValidTopicChar(char c) noexcept
            {
                return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')
                    || c == '_' || c == '-' || c == '.';
            }

            /***
             * @brief clamp valid power-of-two `type_align` up to `kCacheLineSize`
             */
            inline constexpr std::size_t effectiveAlign(std::size_t type_align) noexcept
            {
                if (!utils::isPow2(type_align))
                {
                    return 0;
                }
                return type_align > kCacheLineSize ? type_align : kCacheLineSize;
            }
        } // namespace details

        /***
         * @brief concept satisfied by raw POD types transferred directly over shared memory
         * @tparam T candidate message or variable-payload header type
         */
        template<typename T>
        concept RawPODMessageCpt = std::is_trivially_copyable_v<T> && std::is_standard_layout_v<T>
            && (alignof(T) <= kCacheLineSize);

        /***
         * @brief compile-time tag marking a fixed POD header as a variable-length `RawPool` topic
         * @tparam HeaderT fixed POD header placed at offset 0 of each slot
         */
        template<typename HeaderT>
            requires RawPODMessageCpt<HeaderT>
        struct RawVariable {
            /***
             * @brief fixed POD header type stored at the beginning of every slot
             */
            using Header = HeaderT;
        };

        /***
         * @brief customization point marking `MsgT` as a variable-length `RawPool` message
         * @tparam MsgT candidate message or header type
         * @details evaluates to `true` for `RawVariable<HeaderT>` and for types declaring
         *          `static constexpr bool kRawVariable = true;`; may be explicitly specialized
         *          for third-party POD header structs
         */
        template<typename MsgT>
        inline constexpr bool is_raw_variable_v = details::HasRawVariableFlagCpt<MsgT>;

        /***
         * @brief specialization marking `RawVariable<HeaderT>` as a variable-length raw message
         * @tparam HeaderT fixed POD header type
         */
        template<typename HeaderT>
        inline constexpr bool is_raw_variable_v<RawVariable<HeaderT>> = true;

        /***
         * @brief resolve the fixed header type carried at offset 0 of a raw channel payload
         * @tparam MsgT message or `RawVariable<HeaderT>` tag type
         */
        template<typename MsgT>
        struct RawHeader {
            using type = MsgT;
        };

        /***
         * @brief specialization unwrapping `RawVariable<HeaderT>` to `HeaderT`
         * @tparam HeaderT fixed POD header type
         */
        template<typename HeaderT>
        struct RawHeader<RawVariable<HeaderT>> {
            using type = HeaderT;
        };

        /***
         * @brief convenience alias resolving the fixed POD header type of `MsgT`
         * @tparam MsgT message or `RawVariable<HeaderT>` tag type
         */
        template<typename MsgT>
        using RawHeaderT = typename RawHeader<MsgT>::type;

        /***
         * @brief internal channel-mode deduction helper
         */
        namespace details {
            /***
             * @brief deduce default compile-time `ChannelMode` from layout and raw-variable traits
             * @tparam MsgT published or subscribed message type
             * @return `Inline`, `RawPool`, or `SerializedPool`
             */
            template<typename MsgT>
            [[nodiscard]] consteval ChannelMode deduceChannelMode() noexcept
            {
                if constexpr (is_raw_variable_v<MsgT>)
                {
                    return ChannelMode::RawPool;
                }
                else if constexpr (RawPODMessageCpt<MsgT>)
                {
                    return sizeof(MsgT) > kInlineThreshold ? ChannelMode::RawPool
                                                           : ChannelMode::Inline;
                }
                else
                {
                    return ChannelMode::SerializedPool;
                }
            }
        } // namespace details

        /***
         * @brief customization point storing the compile-time `ChannelMode` for `MsgT`
         * @tparam MsgT published or subscribed message type
         * @details defaults to `details::deduceChannelMode<MsgT>()`; build-generated
         *          `*_traits.hpp` headers specialize this variable template from `.bfbs` metadata
         */
        template<typename MsgT>
        inline constexpr ChannelMode channel_mode_v = details::deduceChannelMode<MsgT>();

        /***
         * @brief read the compile-time `ChannelMode` selected for `MsgT`
         * @tparam MsgT published or subscribed message type
         * @return `Inline`, `RawPool`, or `SerializedPool`
         */
        template<typename MsgT>
        [[nodiscard]] consteval ChannelMode getChannelMode() noexcept
        {
            return channel_mode_v<MsgT>;
        }

        /***
         * @brief concept satisfied by zero-heap real-time payload types (`Inline` or `RawPool`)
         */
        template<typename T>
        concept RTPayloadCpt = RawPODMessageCpt<T>
            || (is_raw_variable_v<T> && RawPODMessageCpt<RawHeaderT<T>>);

        /***
         * @brief customization point providing a stable explicit name for `MsgT`
         * @tparam MsgT message type
         * @details uses `MsgT::GetFullyQualifiedName()` or
         *          `MsgT::TableType::GetFullyQualifiedName()` automatically when available
         *          (`flatc --gen-name-strings`), or falls back to compiler signature; specialize
         *          `TypeTag<MyMsg>` to pin custom C++ type identity
         */
        template<typename MsgT>
        struct TypeTag {
            /***
             * @brief default compile-time type identifier from schema name or compiler signature
             * @return compile-time type identifier view
             */
            static constexpr std::string_view getName() noexcept
            {
                if constexpr (details::HasConstexprFullyQualifiedNameCpt<MsgT>)
                {
                    return MsgT::GetFullyQualifiedName();
                }
                else if constexpr (details::HasTableTypeFullyQualifiedNameCpt<MsgT>)
                {
                    return MsgT::TableType::GetFullyQualifiedName();
                }
                else
                {
                    return details::rawTypeSignature<MsgT>();
                }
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
         * @brief compute non-zero 32-bit FNV-1a digest over a byte view
         * @param data input string view
         * @param seed initial hash state (defaults to FNV-1a 32-bit offset basis)
         * @return non-zero 32-bit FNV-1a digest
         */
        [[nodiscard]] inline constexpr std::uint32_t
        fnv1a32(std::string_view data, std::uint32_t seed = details::kFnv32OffsetBasis) noexcept
        {
            std::uint32_t hash = seed;
            for (const char ch: data)
            {
                hash ^= static_cast<std::uint8_t>(ch);
                hash *= details::kFnv32Prime;
            }
            return hash == 0U ? 1U : hash;
        }

        /***
         * @brief compute compile-time 64-bit type identity mixing name, size, and alignment
         * @tparam MsgT message type
         * @return non-zero 64-bit type hash
         */
        template<typename MsgT>
        [[nodiscard]] constexpr std::uint64_t getTypeID() noexcept
        {
            return details::mixSizeAndAlign(
                fnv1a64(TypeTag<MsgT>::getName()),
                sizeof(MsgT),
                alignof(MsgT)
            );
        }

        /***
         * @brief compute compile-time 64-bit identity for a variable-length `RawPool` header
         * @tparam HeaderT fixed POD header type at offset 0 of each slot
         * @return non-zero 64-bit type hash distinct from fixed `getTypeID<HeaderT>()`
         */
        template<typename HeaderT>
        [[nodiscard]] constexpr std::uint64_t getRawVariableTypeID() noexcept
        {
            std::uint64_t hash = fnv1a64("raw_var:");
            hash = fnv1a64(TypeTag<HeaderT>::getName(), hash);
            return details::mixSizeAndAlign(hash, sizeof(HeaderT), alignof(HeaderT));
        }

        /***
         * @brief compute compile-time 64-bit identity for a serialized non-POD message schema
         * @tparam MsgT non-POD C++ message type
         * @param schema wire schema name returned by `SerializerTraits<MsgT>::getSchema()`
         * @param file_id optional 4-byte FlatBuffers file identifier
         * @return non-zero 64-bit contract hash
         */
        template<typename MsgT>
        [[nodiscard]] constexpr std::uint64_t
        getSerializedTypeID(std::string_view schema, std::string_view file_id = {}) noexcept
        {
            std::uint64_t hash = fnv1a64("ser:");
            hash = fnv1a64(TypeTag<MsgT>::getName(), hash);
            hash = fnv1a64(":", hash);
            hash = fnv1a64(schema, hash);
            if (!file_id.empty())
            {
                hash = fnv1a64(":", hash);
                hash = fnv1a64(file_id, hash);
            }
            return hash == 0ULL ? 1ULL : hash;
        }

        /***
         * @brief 256-byte shared-memory topic header located at segment offset 0
         * @details cache line 0 holds immutable topic contract metadata with `magic` stored last
         *          using release semantics; cache line 1 isolates inline publish progress `head`;
         *          cache line 2 holds cold-path `topic_state` and `active_sub`;
         *          cache line 3 reserves advisory OFD lock byte coordinates (`191` for the live
         *          publisher and `192..253` for registered pool subscribers)
         */
        struct alignas(kCacheLineSize) TopicHeader {
            /***
             * @brief topic ready magic (`kMagic`), published last with `memory_order_release`
             */
            std::atomic<std::uint64_t> magic;

            /***
             * @brief `sizeof(MsgT)` for raw fixed/variable headers, or `0` in `SerializedPool`
             */
            std::uint32_t type_size;

            /***
             * @brief `alignof(MsgT)` for raw channels, or `Serializer::kSlotAlignment` in
             *        `SerializedPool`
             */
            std::uint32_t type_align;

            /***
             * @brief configured inline ring depth or pool slot count
             */
            std::uint32_t depth;

            /***
             * @brief slot stride in bytes for inline mode (`0` in pool modes)
             */
            std::uint32_t inline_stride;

            /***
             * @brief compile-time wire contract digest (`getTypeID`, `getRawVariableTypeID`, or
             *        `getSerializedTypeID`)
             */
            std::uint64_t type_id;

            /***
             * @brief total shared-memory mapping length in bytes
             */
            std::uint64_t total_bytes;

            /***
             * @brief channel mode encoded as `ChannelMode` (`0`=Inline, `1`=RawPool,
             *        `2`=SerializedPool)
             */
            std::uint8_t channel_mode;

            /***
             * @brief zero-initialized alignment padding before `serializer_id`
             */
            std::uint8_t pad0[3];

            /***
             * @brief wire serializer identifier (`0` in raw modes, `Serializer::kSerializerID` in
             *        `SerializedPool`)
             */
            std::uint32_t serializer_id;

            /***
             * @brief maximum payload byte capacity per slot
             */
            std::uint32_t capacity;

            /***
             * @brief zero-initialized reserved space completing cache line 0
             */
            std::uint8_t reserved0[12];

            /***
             * @brief monotonic publish sequence counter for inline topics (cache line 1)
             */
            alignas(kCacheLineSize) std::atomic<std::uint64_t> head;

            /***
             * @brief topic publication state (`TopicState::Active` or `TopicState::Closed`, cache
             *        line 2)
             */
            alignas(kCacheLineSize) std::atomic<TopicState> topic_state;

            /***
             * @brief bitmask of claimed pool subscriber slots (`0..61`, guarded per bit by OFD
             *        lock)
             */
            std::atomic<std::uint64_t> active_sub;

            /***
             * @brief zero-initialized reserved bytes covering advisory OFD lock coordinates
             */
            std::uint8_t reserved1[112];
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
            offsetof(TopicHeader, type_id) == 24,
            "TopicHeader::type_id must reside at byte offset 24"
        );
        static_assert(
            offsetof(TopicHeader, channel_mode) == 40,
            "TopicHeader::channel_mode must reside at byte offset 40"
        );
        static_assert(
            offsetof(TopicHeader, serializer_id) == 44,
            "TopicHeader::serializer_id must reside at byte offset 44"
        );
        static_assert(
            offsetof(TopicHeader, capacity) == 48,
            "TopicHeader::capacity must reside at byte offset 48"
        );
        static_assert(
            offsetof(TopicHeader, head) == kCacheLineSize,
            "TopicHeader::head must reside on cache line 1"
        );
        static_assert(
            sizeof(std::atomic<TopicState>) == sizeof(std::atomic<std::uint64_t>)
                && std::atomic<TopicState>::is_always_lock_free,
            "std::atomic<TopicState> must be a lock-free 8-byte word"
        );
        static_assert(
            offsetof(TopicHeader, topic_state) == 2 * kCacheLineSize,
            "TopicHeader::topic_state must begin on cache line 2"
        );
        static_assert(
            offsetof(TopicHeader, active_sub) == 2 * kCacheLineSize + 8,
            "TopicHeader::active_sub must follow topic_state on cache line 2"
        );

        /***
         * @brief compute inline slot stride aligned to `max(64, type_align)`
         * @param type_size message size in bytes
         * @param type_align message alignment in bytes (power of 2)
         * @return aligned slot stride, or `0` on invalid input or overflow
         */
        [[nodiscard]] inline constexpr std::size_t
        getInlineStride(std::size_t type_size, std::size_t type_align) noexcept
        {
            const std::size_t align = details::effectiveAlign(type_align);
            if (type_size == 0 || align == 0)
            {
                return 0;
            }
            return utils::alignUp(type_size, align);
        }

        /***
         * @brief byte offset of the inline seqlock sequence array right after `TopicHeader`
         * @return `kHeaderSize` (256 bytes)
         */
        [[nodiscard]] inline constexpr std::size_t getInlineSeqOffset() noexcept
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
        getInlineDataOffset(std::size_t depth, std::size_t type_align) noexcept
        {
            const std::size_t align = details::effectiveAlign(type_align);
            if (!utils::isPow2Capacity(depth) || align == 0)
            {
                return 0;
            }
            if (depth > (std::numeric_limits<std::size_t>::max() - kHeaderSize)
                    / sizeof(std::atomic<std::uint64_t>))
            {
                return 0;
            }
            return utils::alignUp(kHeaderSize + depth * sizeof(std::atomic<std::uint64_t>), align);
        }

        /***
         * @brief total shared-memory byte length required for an inline topic
         * @param depth inline ring slot count (power of 2 and `>= 2`)
         * @param type_size message size in bytes
         * @param type_align message alignment in bytes
         * @return total byte length, or `0` on invalid input or overflow
         */
        [[nodiscard]] inline constexpr std::size_t getInlineRegionSize(
            std::size_t depth,
            std::size_t type_size,
            std::size_t type_align
        ) noexcept
        {
            const std::size_t data_off = getInlineDataOffset(depth, type_align);
            const std::size_t stride = getInlineStride(type_size, type_align);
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
        [[nodiscard]] inline constexpr std::size_t getPoolOffset() noexcept
        {
            return kHeaderSize;
        }

        /***
         * @brief compute total segment byte length for a pool topic given `PacketBuffer` size
         * @param packet_buffer_bytes byte length returned by `PacketBuffer::getRegionSize()`
         * @return `getPoolOffset() + packet_buffer_bytes`, or `0` on invalid input or overflow
         */
        [[nodiscard]] inline constexpr std::size_t getPoolTopicRegionSize(
            std::size_t packet_buffer_bytes
        ) noexcept
        {
            if (packet_buffer_bytes == 0
                || packet_buffer_bytes
                    > std::numeric_limits<std::size_t>::max() - getPoolOffset())
            {
                return 0;
            }
            return getPoolOffset() + packet_buffer_bytes;
        }

        /***
         * @brief validate a hierarchical slash-separated path without leading or trailing slashes
         * @param path candidate path such as `"imu"` or `"robot/sensors/imu"`
         * @param error_prefix message prefix used when throwing `std::invalid_argument`
         * @return `path` unchanged when valid
         * @throw std::invalid_argument empty path, leading/trailing slash, empty segment,
         *                              dot segment, or unsupported character
         */
        [[nodiscard]] inline std::string_view validateTopicPath(
            std::string_view path,
            std::string_view error_prefix = "comm::layout: topic"
        )
        {
            if (path.empty() || path.front() == '/' || path.back() == '/')
            {
                throw std::invalid_argument(
                    std::string(error_prefix)
                    + " must be non-empty without leading or trailing '/'"
                );
            }

            std::size_t seg_start = 0U;
            for (std::size_t i = 0U; i <= path.size(); ++i)
            {
                if (i == path.size() || path[i] == '/')
                {
                    const std::string_view segment = path.substr(seg_start, i - seg_start);
                    if (segment.empty() || segment == "." || segment == "..")
                    {
                        throw std::invalid_argument(
                            std::string(error_prefix) + " contains empty or dot path segment"
                        );
                    }
                    for (const char ch: segment)
                    {
                        if (!details::isValidTopicChar(ch))
                        {
                            throw std::invalid_argument(
                                std::string(error_prefix) + " contains unsupported character"
                            );
                        }
                    }
                    seg_start = i + 1U;
                }
            }
            return path;
        }

        /***
         * @brief validate hierarchical `<namespace>/<topic>` and encode a deterministic SHM name
         * @param topic topic path such as `"imu"` or `"robot/sensors/imu"`
         * @return collision-resistant POSIX-safe name `<sanitized>_<16-hex-fnv1a64>` suitable
         *         for `osal::SHM<SHMType::Normal>` (which prepends `/aw_`)
         * @throw std::invalid_argument empty topic, leading/trailing slash, empty segment,
         *                              dot segment, or unsupported character
         */
        [[nodiscard]] inline std::string encodeTopicSHMName(std::string_view topic)
        {
            (void)validateTopicPath(topic);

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

using comm::layout::channel_mode_v;
using comm::layout::ChannelMode;
using comm::layout::getChannelMode;
using comm::layout::is_raw_variable_v;
using comm::layout::RawHeader;
using comm::layout::RawHeaderT;
using comm::layout::RawPODMessageCpt;
using comm::layout::RawVariable;
using comm::layout::TopicState;
using comm::layout::TypeTag;
} // namespace mar

#endif //! COMM__LAYOUT_HPP
