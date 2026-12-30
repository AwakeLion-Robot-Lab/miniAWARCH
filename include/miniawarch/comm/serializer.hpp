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

#ifndef COMM__SERIALIZER_HPP
#define COMM__SERIALIZER_HPP

// C++ standard library
#include <concepts>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <limits>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

// FlatBuffers library
#include <flatbuffers/flatbuffers.h>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/utils/align.hpp"
#include "miniawarch/utils/mempool.hpp"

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
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief internal exception thrown when a FlatBuffers frame exceeds fixed slot capacity
         */
        struct slot_overflow_error_t final: public std::exception {
            [[nodiscard]] const char* what() const noexcept override
            {
                return "FixedSlotAllocator: slot capacity exceeded";
            }
        };

        static_assert(
            std::is_nothrow_copy_constructible_v<slot_overflow_error_t>,
            "slot_overflow_error_t must be nothrow copy constructible"
        );

        /***
         * @brief trait detecting `flatbuffers::Offset<T>` return types from `pack()`
         * @tparam T candidate return type
         */
        template<typename T>
        struct IsFlatBuffersOffset: std::false_type {};

        /***
         * @brief specialization matching any `flatbuffers::Offset<TableT>`
         * @tparam TableT FlatBuffers root table type
         */
        template<typename TableT>
        struct IsFlatBuffersOffset<flatbuffers::Offset<TableT>>: std::true_type {};

        /***
         * @brief concept detecting optional `getFileID()` on `SerializerTraits`
         * @tparam TraitsT specialized `SerializerTraits<MsgT>` type
         */
        template<typename TraitsT>
        concept HasFileIdentifierCpt = requires {
            { TraitsT::getFileID() } noexcept -> std::convertible_to<const char*>;
        };

        /***
         * @brief concept detecting optional `kMinAlignment` override on `SerializerTraits`
         * @tparam TraitsT specialized `SerializerTraits<MsgT>` type
         */
        template<typename TraitsT>
        concept HasMinAlignmentCpt = requires {
            { TraitsT::kMinAlignment } -> std::convertible_to<std::size_t>;
        };

        /***
         * @brief concept detecting `flatc`-generated wire table view types (`Foo` paired with
         *        `FooT`) so `TopicContract` can guide callers to use `NativeTableType`
         * @tparam T candidate message type
         */
        template<typename T>
        concept IsFlatBuffersTableViewCpt = !std::derived_from<T, flatbuffers::NativeTable>
            && requires { typename T::NativeTableType; }
            && std::derived_from<typename T::NativeTableType, flatbuffers::NativeTable>;
    } // namespace details

    /***
     * @brief zero-heap FlatBuffers allocator writing directly into a caller-provided pool slot
     * @details binds `flatbuffers::FlatBufferBuilder` to `[slot, slot + capacity)` so payloads are
     *          constructed tail-aligned in place without heap allocation or post-build copies.
     *          Growth requests beyond `capacity` abort cleanly before writing out of bounds.
     */
    class FixedSlotAllocator final: public flatbuffers::Allocator {
    public:
        /***
         * @brief bind allocator to an aligned fixed slot buffer
         * @param slot writable slot base pointer
         * @param capacity maximum byte capacity of the slot
         */
        FixedSlotAllocator(std::byte* slot, std::size_t capacity) noexcept:
            ptr_(reinterpret_cast<std::uint8_t*>(slot)),
            capacity_(capacity)
        {}

        /***
         * @brief default destructor (slot memory ownership remains with `WriteHandle`)
         */
        ~FixedSlotAllocator() override = default;

        /***
         * @brief disable copying and moving
         */
        FixedSlotAllocator(const FixedSlotAllocator&) = delete;
        FixedSlotAllocator& operator=(const FixedSlotAllocator&) = delete;
        FixedSlotAllocator(FixedSlotAllocator&&) = delete;
        FixedSlotAllocator& operator=(FixedSlotAllocator&&) = delete;

        /***
         * @brief grant the fixed slot buffer once when `size <= capacity_`
         * @param size requested buffer size in bytes
         * @return pointer to the bound slot buffer
         * @throw details::slot_overflow_error_t when already allocated or `size > capacity_`
         */
        std::uint8_t* allocate(std::size_t size) override
        {
            if (allocated_ || ptr_ == nullptr || size > capacity_)
            {
                throw details::slot_overflow_error_t {};
            }
            allocated_ = true;
            return ptr_;
        }

        /***
         * @brief no-op deallocation (slot memory is reclaimed by `MemPool::WriteHandle`)
         */
        void deallocate(std::uint8_t*, std::size_t) override {}

        /***
         * @brief reject any growth beyond the fixed slot capacity before out-of-bounds writes
         * @throw details::slot_overflow_error_t always
         */
        std::uint8_t* reallocate_downward(
            std::uint8_t*,
            std::size_t,
            std::size_t,
            std::size_t,
            std::size_t
        ) override
        {
            throw details::slot_overflow_error_t {};
        }

    private:
        /***
         * @brief writable slot base pointer
         */
        std::uint8_t* ptr_ { nullptr };

        /***
         * @brief maximum slot capacity in bytes
         */
        std::size_t capacity_ { 0 };

        /***
         * @brief whether the single slot buffer has already been handed out
         */
        bool allocated_ { false };
    };

    /***
     * @brief verify a FlatBuffers wire slice against root table type `RootT`
     * @tparam RootT FlatBuffers root table type
     * @param bytes wire byte slice (`0 < bytes.size() < FLATBUFFERS_MAX_BUFFER_SIZE`)
     * @param file_id optional 4-byte FlatBuffers file identifier (`nullptr` if unused)
     * @return `true` when buffer structure and bounds pass `flatbuffers::Verifier`
     */
    template<typename RootT>
    [[nodiscard]] inline bool
    verifyFlatBuffer(std::span<const std::byte> bytes, const char* file_id = nullptr) noexcept
    {
        if (bytes.empty() || bytes.size() >= static_cast<std::size_t>(FLATBUFFERS_MAX_BUFFER_SIZE))
        {
            return false;
        }
        flatbuffers::Verifier verifier(
            reinterpret_cast<const std::uint8_t*>(bytes.data()),
            bytes.size()
        );
        return verifier.VerifyBuffer<RootT>(file_id);
    }

    /***
     * @brief optional compile-time schema metadata for `flatc`-generated `NativeTable` types
     * @tparam MsgT `flatbuffers::NativeTable` subclass generated with `--gen-object-api`
     * @details build-generated `*_traits.hpp` headers specialize this template when a `.fbs`
     *          root table defines `file_identifier` or requires `kMinAlignment > 8`
     */
    template<typename MsgT>
    struct FlatBuffersTableMeta {};

    /***
     * @brief concept satisfied by `flatc --cpp --gen-object-api --gen-name-strings` native tables
     * @tparam MsgT candidate `flatbuffers::NativeTable` subclass
     */
    template<typename MsgT>
    concept FlatBuffersNativeTableCpt = std::derived_from<MsgT, flatbuffers::NativeTable>
        && std::default_initializable<MsgT> && std::movable<MsgT>
        && requires(
            flatbuffers::FlatBufferBuilder& builder,
            const MsgT* src,
            MsgT* dst,
            flatbuffers::Verifier& verifier
        ) {
               typename MsgT::TableType;
               requires layout::details::HasConstexprFullyQualifiedNameCpt<typename MsgT::TableType>;
               { MsgT::TableType::Pack(builder, src) }
                   -> std::same_as<flatbuffers::Offset<typename MsgT::TableType>>;
               { std::declval<const typename MsgT::TableType&>().UnPackTo(dst) };
               { std::declval<const typename MsgT::TableType&>().Verify(verifier) }
                   -> std::convertible_to<bool>;
           };

    /***
     * @brief internal metadata forwarding helpers for `FlatBuffersNativeTableCpt` traits
     */
    namespace details {
        /***
         * @brief empty base when `FlatBuffersTableMeta<MsgT>` omits `getFileID()`
         * @tparam MsgT `FlatBuffersNativeTableCpt` message type
         */
        template<typename MsgT>
        struct fb_meta_file_id_base_t {};

        /***
         * @brief forwarding base exposing `getFileID()` from `FlatBuffersTableMeta<MsgT>`
         * @tparam MsgT `FlatBuffersNativeTableCpt` message type
         */
        template<typename MsgT>
            requires HasFileIdentifierCpt<FlatBuffersTableMeta<MsgT>>
        struct fb_meta_file_id_base_t<MsgT> {
            /***
             * @brief forward 4-character FlatBuffers file identifier from schema metadata
             * @return null-terminated 4-character file identifier literal
             */
            static constexpr const char* getFileID() noexcept
            {
                return FlatBuffersTableMeta<MsgT>::getFileID();
            }
        };

        /***
         * @brief empty base when `FlatBuffersTableMeta<MsgT>` omits `kMinAlignment`
         * @tparam MsgT `FlatBuffersNativeTableCpt` message type
         */
        template<typename MsgT>
        struct fb_meta_align_base_t {};

        /***
         * @brief forwarding base exposing `kMinAlignment` from `FlatBuffersTableMeta<MsgT>`
         * @tparam MsgT `FlatBuffersNativeTableCpt` message type
         */
        template<typename MsgT>
            requires HasMinAlignmentCpt<FlatBuffersTableMeta<MsgT>>
        struct fb_meta_align_base_t<MsgT> {
            /***
             * @brief minimum slot capacity alignment required by schema `force_align`
             */
            static constexpr std::size_t kMinAlignment =
                static_cast<std::size_t>(FlatBuffersTableMeta<MsgT>::kMinAlignment);
        };
    } // namespace details

    /***
     * @brief customization point defining FlatBuffers serialization for a non-POD `MsgT`
     * @tparam MsgT non-POD C++ message type
     * @details specialize `SerializerTraits<MyMsg>` with three required static members:
     *          - `static constexpr std::string_view getSchema() noexcept` (non-empty)
     *          - `static flatbuffers::Offset<RootT> pack(FlatBufferBuilder&, const MyMsg&)`
     *          - `static bool unpack(std::span<const std::byte>, MyMsg&)`
     *          Optional members:
     *          - `static constexpr const char* getFileID() noexcept` (exact 4-char string)
     *          - `static constexpr std::size_t kMinAlignment` (power of 2 in `[8, 64]`, for
     *            schemas using `force_align > 8`)
     *          - `using view_type = ...;` and
     *            `static const view_type* tryView(std::span<const std::byte>) noexcept`
     */
    template<typename MsgT>
    struct SerializerTraits {};

    /***
     * @brief automatic `SerializerTraits` specialization for `flatc`-generated `NativeTable` types
     * @tparam MsgT `FlatBuffersNativeTableCpt` type generated with `--gen-object-api` and
     *              `--gen-name-strings`
     */
    template<FlatBuffersNativeTableCpt MsgT>
    struct SerializerTraits<MsgT>:
        details::fb_meta_file_id_base_t<MsgT>,
        details::fb_meta_align_base_t<MsgT> {
        /***
         * @brief FlatBuffers root wire table view paired with `MsgT`
         */
        using view_type = typename MsgT::TableType;

        /***
         * @brief return fully qualified FlatBuffers table name generated by `flatc`
         * @return non-empty schema name string view
         */
        static constexpr std::string_view getSchema() noexcept
        {
            return view_type::GetFullyQualifiedName();
        }

        /***
         * @brief serialize `msg` into `builder` using generated `TableType::Pack()`
         * @param builder slot-backed `FlatBufferBuilder`
         * @param msg source `NativeTable` object
         * @return root table offset
         */
        static flatbuffers::Offset<view_type>
        pack(flatbuffers::FlatBufferBuilder& builder, const MsgT& msg)
        {
            return view_type::Pack(builder, &msg);
        }

        /***
         * @brief verify and unpack a FlatBuffers wire slice into `out` with strong exception safety
         * @param bytes exact wire byte slice
         * @param out destination `NativeTable` object
         * @return `true` when verification and unpacking succeed; `false` otherwise
         */
        static bool unpack(std::span<const std::byte> bytes, MsgT& out)
        {
            const view_type* root = tryView(bytes);
            if (root == nullptr)
            {
                return false;
            }
            /* unpack into a clean temporary to reset absent fields with strong exception safety */
            MsgT tmp {};
            root->UnPackTo(&tmp);
            out = std::move(tmp);
            return true;
        }

        /***
         * @brief verify and return a zero-copy FlatBuffers root view over `bytes`
         * @param bytes exact wire byte slice
         * @return verified const view pointer, or `nullptr` on verification failure
         */
        [[nodiscard]] static const view_type* tryView(std::span<const std::byte> bytes) noexcept
        {
            const char* file_id = nullptr;
            if constexpr (details::HasFileIdentifierCpt<FlatBuffersTableMeta<MsgT>>)
            {
                file_id = FlatBuffersTableMeta<MsgT>::getFileID();
            }
            if (!verifyFlatBuffer<view_type>(bytes, file_id))
            {
                return nullptr;
            }
            return flatbuffers::GetRoot<view_type>(bytes.data());
        }
    };

    /***
     * @brief concept satisfied when `SerializerTraits<MsgT>` provides valid pack/unpack traits
     * @tparam MsgT candidate non-POD message type
     */
    template<typename MsgT>
    concept HasSerializerTraitsCpt = requires(
        flatbuffers::FlatBufferBuilder& builder,
        const MsgT& msg,
        std::span<const std::byte> bytes,
        MsgT& out
    ) {
        { SerializerTraits<MsgT>::getSchema() } noexcept -> std::convertible_to<std::string_view>;
        { SerializerTraits<MsgT>::pack(builder, msg) };
        requires details::IsFlatBuffersOffset<
            std::remove_cvref_t<decltype(SerializerTraits<MsgT>::pack(builder, msg))>
        >::value;
        { SerializerTraits<MsgT>::unpack(bytes, out) } -> std::convertible_to<bool>;
    };

    /***
     * @brief concept satisfied when `SerializerTraits<MsgT>` also exposes verified zero-copy views
     * @tparam MsgT candidate non-POD message type
     */
    template<typename MsgT>
    concept HasZeroCopyViewTraitsCpt = HasSerializerTraitsCpt<MsgT>
        && requires(std::span<const std::byte> bytes) {
               typename SerializerTraits<MsgT>::view_type;
               { SerializerTraits<MsgT>::tryView(bytes) } noexcept
                   -> std::same_as<const typename SerializerTraits<MsgT>::view_type*>;
           };

    /***
     * @brief FlatBuffers-based wire serializer used by `ChannelMode::SerializedPool`
     * @tparam MsgT non-POD message type satisfying `HasSerializerTraitsCpt<MsgT>`
     */
    template<typename MsgT>
        requires HasSerializerTraitsCpt<MsgT>
    struct Serializer {
    private:
        /***
         * @brief resolve compile-time slot alignment requirement (`8`..`64`, power of 2)
         */
        static constexpr std::size_t resolveSlotAlignment() noexcept
        {
            if constexpr (details::HasMinAlignmentCpt<SerializerTraits<MsgT>>)
            {
                return static_cast<std::size_t>(SerializerTraits<MsgT>::kMinAlignment);
            }
            else
            {
                return 8U;
            }
        }

        /***
         * @brief resolve compile-time optional 4-character FlatBuffers file identifier
         */
        static constexpr std::string_view resolveFileID() noexcept
        {
            if constexpr (details::HasFileIdentifierCpt<SerializerTraits<MsgT>>)
            {
                const char* id = SerializerTraits<MsgT>::getFileID();
                return id != nullptr ? std::string_view(id) : std::string_view {};
            }
            else
            {
                return {};
            }
        }

    public:
        /***
         * @brief 32-bit FNV-1a wire identifier recorded in `TopicHeader::serializer_id`
         */
        static constexpr std::uint32_t kSerializerID = layout::fnv1a32("flatbuffers");

        /***
         * @brief required slot capacity alignment in bytes for tail-aligned FlatBuffers writes
         */
        static constexpr std::size_t kSlotAlignment = resolveSlotAlignment();

        /***
         * @brief strict upper bound on FlatBuffers buffer length (`< FLATBUFFERS_MAX_BUFFER_SIZE`)
         */
        static constexpr std::size_t kMaxBufferSize =
            static_cast<std::size_t>(FLATBUFFERS_MAX_BUFFER_SIZE);

        static_assert(
            !std::string_view(SerializerTraits<MsgT>::getSchema()).empty(),
            "SerializerTraits<MsgT>::getSchema() must be a non-empty compile-time string"
        );
        static_assert(
            utils::isPow2(kSlotAlignment) && kSlotAlignment >= 8U
                && kSlotAlignment <= layout::kCacheLineSize,
            "SerializerTraits<MsgT>::kMinAlignment must be a power of 2 in [8, 64]"
        );
        static_assert(
            !details::HasFileIdentifierCpt<SerializerTraits<MsgT>>
                || resolveFileID().size() == flatbuffers::kFileIdentifierLength,
            "SerializerTraits<MsgT>::getFileID() must be a compile-time 4-character string"
        );

        /***
         * @brief tail-aligned serialized payload span within a pool slot
         */
        struct SerializedSlice {
            /***
             * @brief valid serialized payload byte length passed as `size` to `PacketBuffer`
             */
            std::size_t serialized_size { 0 };

            /***
             * @brief byte offset from slot start to the serialized FlatBuffers payload
             */
            std::size_t offset { 0 };
        };

        /***
         * @brief wire schema identifier provided by `SerializerTraits<MsgT>`
         * @return non-empty schema name string view
         */
        [[nodiscard]] static constexpr std::string_view getSchema() noexcept
        {
            return SerializerTraits<MsgT>::getSchema();
        }

        /***
         * @brief optional 4-byte FlatBuffers file identifier (`""` when unspecified)
         * @return file identifier string view
         */
        [[nodiscard]] static constexpr std::string_view getFileID() noexcept
        {
            return resolveFileID();
        }

        /***
         * @brief serialize `msg` in place into `slot` using `FixedSlotAllocator`
         * @param msg source non-POD message object
         * @param slot writable pool slot span (`kSlotAlignment`-aligned and `< kMaxBufferSize`)
         * @return `SerializedSlice` containing `serialized_size` and `offset`, or `std::nullopt`
         *         on slot overflow, null root offset, or unsatisfied `force_align` alignment
         */
        [[nodiscard]] static std::optional<SerializedSlice>
        serialize(const MsgT& msg, std::span<std::byte> slot)
        {
            if (slot.data() == nullptr || slot.size() < kSlotAlignment
                || slot.size() >= kMaxBufferSize || (slot.size() % kSlotAlignment) != 0
                || !utils::isAligned(slot.data(), kSlotAlignment))
            {
                return std::nullopt;
            }

            FixedSlotAllocator allocator(slot.data(), slot.size());
            flatbuffers::FlatBufferBuilder builder(slot.size(), &allocator, false, kSlotAlignment);
            try
            {
                const auto root = SerializerTraits<MsgT>::pack(builder, msg);
                if (root.IsNull())
                {
                    return std::nullopt;
                }
                if constexpr (details::HasFileIdentifierCpt<SerializerTraits<MsgT>>)
                {
                    builder.Finish(root, SerializerTraits<MsgT>::getFileID());
                }
                else
                {
                    builder.Finish(root);
                }
            } catch (const details::slot_overflow_error_t&)
            {
                return std::nullopt;
            }

            const std::size_t serialized_size = static_cast<std::size_t>(builder.GetSize());
            if (serialized_size == 0) // GCOVR_EXCL_BR_LINE
            {
                return std::nullopt; // GCOVR_EXCL_LINE
            }
            const auto* slot_begin = reinterpret_cast<const std::uint8_t*>(slot.data());
            const std::uint8_t* buf_ptr = builder.GetBufferPointer();
            if (buf_ptr < slot_begin) // GCOVR_EXCL_BR_LINE
            {
                return std::nullopt; // GCOVR_EXCL_LINE
            }
            /* enforce schema minalign (including force_align > 8) on the tail-aligned buffer */
            const std::size_t min_align = builder.GetBufferMinAlignment();
            if (!utils::isPow2(min_align) || !utils::isAligned(buf_ptr, min_align)) // GCOVR_EXCL_BR_LINE
            {
                return std::nullopt; // GCOVR_EXCL_LINE
            }
            const std::size_t offset = static_cast<std::size_t>(buf_ptr - slot_begin);
            if (offset > slot.size() || serialized_size > slot.size() - offset) // GCOVR_EXCL_BR_LINE
            {
                return std::nullopt; // GCOVR_EXCL_LINE
            }
            return SerializedSlice { serialized_size, offset };
        }

        /***
         * @brief deserialize a FlatBuffers wire slice into `out`
         * @param bytes exact wire payload slice (`{ handle.getData(), handle.getSize() }`)
         * @param out destination C++ message object
         * @return `true` when verification and unpacking succeed; `false` otherwise
         */
        static bool deserialize(std::span<const std::byte> bytes, MsgT& out) noexcept(
            noexcept(SerializerTraits<MsgT>::unpack(bytes, out))
        )
        {
            if (bytes.empty() || bytes.size() >= kMaxBufferSize)
            {
                return false;
            }
            return static_cast<bool>(SerializerTraits<MsgT>::unpack(bytes, out));
        }

        /***
         * @brief obtain a verified zero-copy FlatBuffers root view directly over a `ReadHandle`
         * @tparam T message type defaulting to `MsgT` for deferred constraint checking
         * @param handle pinned shared-memory read handle obtained from `Subscriber::tryBorrow()`
         * @return verified const view pointer valid for the lifetime of `handle`, or `nullptr`
         */
        template<typename T = MsgT>
            requires HasZeroCopyViewTraitsCpt<T>
        [[nodiscard]] static const typename SerializerTraits<T>::view_type*
        tryView(const utils::MemPool::ReadHandle& handle) noexcept
        {
            if (!handle || handle.getData() == nullptr || handle.getSize() == 0)
            {
                return nullptr;
            }
            return SerializerTraits<T>::tryView(
                std::span<const std::byte>(handle.getData(), handle.getSize())
            );
        }
    };

    /***
     * @brief internal implementation details
     */
    namespace details {
        /***
         * @brief compile-time wire contract shared by topic publishers and subscribers
         * @tparam MsgT published or subscribed message type
         */
        template<typename MsgT>
        struct TopicContract {
            static_assert(
                std::same_as<MsgT, std::remove_cvref_t<MsgT>> && !std::is_array_v<MsgT>,
                "comm: MsgT must be an unqualified non-reference non-array type"
            );
            static_assert(
                !IsFlatBuffersTableViewCpt<MsgT>,
                "comm: pass FlatBuffers NativeTableType (FooT) instead of wire table view (Foo)"
            );

            /***
             * @brief fixed POD header type at offset 0 for raw channels
             */
            using RawHeader = layout::RawHeaderT<MsgT>;

            /***
             * @brief whether `MsgT` is marked as a variable-length `RawPool` message
             */
            static constexpr bool kRawVariable = layout::is_raw_variable_v<MsgT>;

            /***
             * @brief compile-time `ChannelMode` selected for `MsgT`
             */
            static constexpr layout::ChannelMode kChannelMode = layout::getChannelMode<MsgT>();

            /***
             * @brief whether the topic uses `PacketBuffer` + `MemPool`
             */
            static constexpr bool kPoolMode = (kChannelMode != layout::ChannelMode::Inline);

            /***
             * @brief whether the topic uses FlatBuffers `Serializer<MsgT>`
             */
            static constexpr bool kSerializedMode =
                (kChannelMode == layout::ChannelMode::SerializedPool);

            /***
             * @brief whether the publisher requires an explicit slot `capacity` argument
             */
            static constexpr bool kNeedsExplicitCapacity = (kRawVariable || kSerializedMode);

            static_assert(
                kChannelMode == layout::ChannelMode::Inline
                    || kChannelMode == layout::ChannelMode::RawPool
                    || kChannelMode == layout::ChannelMode::SerializedPool,
                "comm: channel_mode_v<MsgT> must be Inline, RawPool, or SerializedPool"
            );
            static_assert(
                !kRawVariable || (kChannelMode == layout::ChannelMode::RawPool),
                "comm: variable-length raw messages (is_raw_variable_v) must use "
                "ChannelMode::RawPool"
            );
            static_assert(
                (kChannelMode != layout::ChannelMode::Inline)
                    || (layout::RawPODMessageCpt<MsgT> && sizeof(MsgT) <= layout::kInlineThreshold),
                "comm: ChannelMode::Inline requires layout::RawPODMessageCpt<MsgT> with "
                "sizeof(MsgT) <= 64"
            );
            static_assert(
                (kChannelMode != layout::ChannelMode::RawPool) || layout::RawPODMessageCpt<RawHeader>,
                "comm: ChannelMode::RawPool requires layout::RawPODMessageCpt header or payload type"
            );
            static_assert(
                !kSerializedMode || HasSerializerTraitsCpt<MsgT>,
                "comm: non-POD MsgT must specialize mar::comm::SerializerTraits<MsgT>"
            );

            /***
             * @brief compute `TopicHeader::type_size` (`0` for `SerializedPool`)
             */
            static constexpr std::uint32_t typeSize() noexcept
            {
                if constexpr (kSerializedMode)
                {
                    return 0U;
                }
                else
                {
                    return static_cast<std::uint32_t>(sizeof(RawHeader));
                }
            }

            /***
             * @brief compute `TopicHeader::type_align` (`kSlotAlignment` for `SerializedPool`)
             */
            static constexpr std::uint32_t typeAlign() noexcept
            {
                if constexpr (kSerializedMode)
                {
                    return static_cast<std::uint32_t>(Serializer<MsgT>::kSlotAlignment);
                }
                else
                {
                    return static_cast<std::uint32_t>(alignof(RawHeader));
                }
            }

            /***
             * @brief compute `TopicHeader::type_id` matching the selected channel mode
             */
            static constexpr std::uint64_t typeID() noexcept
            {
                if constexpr (kSerializedMode)
                {
                    return layout::getSerializedTypeID<MsgT>(
                        Serializer<MsgT>::getSchema(),
                        Serializer<MsgT>::getFileID()
                    );
                }
                else if constexpr (kRawVariable)
                {
                    return layout::getRawVariableTypeID<RawHeader>();
                }
                else
                {
                    return layout::getTypeID<MsgT>();
                }
            }

            /***
             * @brief compute `TopicHeader::serializer_id` (`0` for raw channels)
             */
            static constexpr std::uint32_t serializerID() noexcept
            {
                if constexpr (kSerializedMode)
                {
                    return Serializer<MsgT>::kSerializerID;
                }
                else
                {
                    return 0U;
                }
            }

            /***
             * @brief validate single-slot byte `capacity` against the channel mode contract
             * @param capacity candidate slot capacity in bytes
             */
            static constexpr bool isValidCapacity(std::size_t capacity) noexcept
            {
                constexpr std::size_t kMaxU32 =
                    static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max());
                if (capacity == 0 || capacity > kMaxU32)
                {
                    return false;
                }
                if constexpr (kSerializedMode)
                {
                    return capacity >= Serializer<MsgT>::kSlotAlignment
                        && capacity < Serializer<MsgT>::kMaxBufferSize
                        && (capacity % Serializer<MsgT>::kSlotAlignment) == 0;
                }
                else if constexpr (kRawVariable)
                {
                    return capacity >= sizeof(RawHeader);
                }
                else
                {
                    return capacity == sizeof(MsgT);
                }
            }
        };
    } // namespace details

} // namespace comm

using comm::FixedSlotAllocator;
using comm::FlatBuffersNativeTableCpt;
using comm::FlatBuffersTableMeta;
using comm::HasSerializerTraitsCpt;
using comm::HasZeroCopyViewTraitsCpt;
using comm::Serializer;
using comm::SerializerTraits;
} // namespace mar

#endif //! COMM__SERIALIZER_HPP
