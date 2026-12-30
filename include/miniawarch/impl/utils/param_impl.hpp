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

#ifndef IMPL__UTILS__PARAM_IMPL_HPP
#define IMPL__UTILS__PARAM_IMPL_HPP

// C++ standard library
#include <array>
#include <atomic>
#include <bit>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

// miniAWARCH library
#include "miniawarch/utils/param.hpp"
#include "miniawarch/utils/seqlock.hpp"

namespace mar {
namespace utils {
    namespace details {
        inline void paramCpuRelax() noexcept
        {
#if defined(__x86_64__) || defined(__i386__)
            __builtin_ia32_pause();
#elif defined(__aarch64__) || defined(__arm__)
            asm volatile("yield" ::: "memory");
#endif
        }
    } // namespace details

    template<ParamValueCpt T>
    inline Param<T>::Param(const T& initial, Validator validator):
        validator_(std::move(validator))
    {
        if (validator_ && !validator_(initial))
        {
            throw std::invalid_argument("Param: initial snapshot rejected by validator");
        }
        writeSlotLocked(1U, initial, 1ULL);
    }

    template<ParamValueCpt T>
    template<typename ParserFn>
        requires std::invocable<ParserFn&, const YAMLConfig&>
        && std::convertible_to<std::invoke_result_t<ParserFn&, const YAMLConfig&>, T>
    inline Param<T>
    Param<T>::fromYAML(const YAMLConfig& config, ParserFn&& parser, Validator validator)
    {
        const T initial = static_cast<T>(std::invoke(std::forward<ParserFn>(parser), config));
        return Param<T>(initial, std::move(validator));
    }

    template<ParamValueCpt T>
    inline std::uint64_t Param<T>::getVersion() const noexcept
    {
        return version_.load(std::memory_order_acquire);
    }

    template<ParamValueCpt T>
    inline std::uint64_t Param<T>::getRejectedCount() const noexcept
    {
        return rejected_count_.load(std::memory_order_relaxed);
    }

    template<ParamValueCpt T>
    inline T Param<T>::read(std::uint64_t& out_version) const noexcept
    {
        std::array<std::byte, sizeof(T)> local {};
        for (;;)
        {
            const std::uint64_t ver_hint = version_.load(std::memory_order_acquire);
            const std::size_t idx = static_cast<std::size_t>(ver_hint & 1ULL);
            slot_t& slot = slots_[idx];

            const std::uint64_t seq0 = slot.seq.load(std::memory_order_acquire);
            if ((seq0 & 1ULL) != 0ULL)
            {
                details::paramCpuRelax();
                continue;
            }

            const std::uint64_t slot_ver = slot.version.load(std::memory_order_relaxed);
            details::seqlockAtomicLoadBytes(local.data(), slot.bytes.data(), sizeof(T));
            std::atomic_thread_fence(std::memory_order_acquire);

            const std::uint64_t seq1 = slot.seq.load(std::memory_order_relaxed);
            if (seq0 == seq1
                && (slot_ver == ver_hint || slot_ver <= version_.load(std::memory_order_acquire)))
            {
                out_version = slot_ver;
                return std::bit_cast<T>(local);
            }
            details::paramCpuRelax();
        }
    }

    template<ParamValueCpt T>
    inline T Param<T>::read() const noexcept
    {
        std::uint64_t ignored_version = 0ULL;
        return read(ignored_version);
    }

    template<ParamValueCpt T>
    inline bool Param<T>::readIfChanged(std::uint64_t& last_version, T& out) const noexcept
        requires std::is_copy_assignable_v<T>
    {
        if (std::optional<T> next = tryReadIfChanged(last_version); next.has_value())
        {
            out = *next;
            return true;
        }
        return false;
    }

    template<ParamValueCpt T>
    inline std::optional<T> Param<T>::tryReadIfChanged(std::uint64_t& last_version) const noexcept
    {
        if (version_.load(std::memory_order_acquire) == last_version)
        {
            return std::nullopt;
        }
        std::uint64_t observed = 0ULL;
        T value = read(observed);
        last_version = observed;
        return value;
    }

    template<ParamValueCpt T>
    inline T Param<T>::readSlotBytesLocked(std::size_t idx) const noexcept
    {
        std::array<std::byte, sizeof(T)> local {};
        details::seqlockAtomicLoadBytes(local.data(), slots_[idx].bytes.data(), sizeof(T));
        return std::bit_cast<T>(local);
    }

    template<ParamValueCpt T>
    inline void
    Param<T>::writeSlotLocked(std::size_t idx, const T& value, std::uint64_t next_version) noexcept
    {
        slot_t& slot = slots_[idx];
        const std::uint64_t odd_seq = slot.seq.load(std::memory_order_relaxed) + 1ULL;
        slot.seq.store(odd_seq, std::memory_order_relaxed);
        std::atomic_thread_fence(std::memory_order_release);

        slot.version.store(next_version, std::memory_order_relaxed);
        details::seqlockAtomicStoreBytes(slot.bytes.data(), &value, sizeof(T));

        slot.seq.store(odd_seq + 1ULL, std::memory_order_release);
    }

    template<ParamValueCpt T>
    inline bool Param<T>::validateAndCommitLocked(const T& candidate)
    {
        if (validator_ && !validator_(candidate))
        {
            rejected_count_.fetch_add(1ULL, std::memory_order_relaxed);
            return false;
        }
        const std::uint64_t next_ver = version_.load(std::memory_order_relaxed) + 1ULL;
        const std::size_t next_idx = static_cast<std::size_t>(next_ver & 1ULL);
        writeSlotLocked(next_idx, candidate, next_ver);
        version_.store(next_ver, std::memory_order_release);
        return true;
    }

    template<ParamValueCpt T>
    inline bool Param<T>::tryUpdate(const T& candidate)
    {
        std::lock_guard<std::mutex> lock(write_mtx_);
        return validateAndCommitLocked(candidate);
    }

    template<ParamValueCpt T>
    template<typename MutatorFn>
        requires std::invocable<MutatorFn&, T&>
    inline bool Param<T>::tryUpdate(MutatorFn&& mutator)
    {
        std::lock_guard<std::mutex> lock(write_mtx_);
        const std::size_t active_idx =
            static_cast<std::size_t>(version_.load(std::memory_order_relaxed) & 1ULL);
        T candidate = readSlotBytesLocked(active_idx);
        std::invoke(std::forward<MutatorFn>(mutator), candidate);
        return validateAndCommitLocked(candidate);
    }

    template<ParamValueCpt T>
    template<typename ParserFn>
        requires std::invocable<ParserFn&, const YAMLConfig&>
        && std::convertible_to<std::invoke_result_t<ParserFn&, const YAMLConfig&>, T>
    inline bool Param<T>::tryReloadFromYAML(const YAMLConfig& config, ParserFn&& parser)
    {
        const T candidate = static_cast<T>(std::invoke(std::forward<ParserFn>(parser), config));
        return tryUpdate(candidate);
    }

} // namespace utils
} // namespace mar

#endif //! IMPL__UTILS__PARAM_IMPL_HPP
