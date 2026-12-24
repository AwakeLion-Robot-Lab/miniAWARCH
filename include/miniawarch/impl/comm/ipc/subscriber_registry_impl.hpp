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

#ifndef IMPL__COMM__IPC__SUBSCRIBER_REGISTRY_IMPL_HPP
#define IMPL__COMM__IPC__SUBSCRIBER_REGISTRY_IMPL_HPP

// C++ standard library
#include <atomic>
#include <cstdint>
#include <optional>

// miniAWARCH library
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/utils/packet_buffer.hpp"

namespace miniawarch::comm::ipc::details {
static_assert(layout::kMaxPoolSubscribers <= utils::MemPool::kMaxReaderOwners);

[[nodiscard]] inline std::uint32_t acquirePoolSubscriberSlot(
    osal::SHM<osal::SHMType::Normal>& region,
    layout::TopicHeader& header,
    std::optional<utils::PacketBuffer>& buffer
)
{
    for (std::uint32_t id = 0; id < layout::kMaxPoolSubscribers; ++id)
    {
        if (!region.tryLockRange(layout::getSubscriberLockOffset(id), 1U))
        {
            continue;
        }
        buffer.emplace(
            region.getData() + layout::getPoolOffset(),
            region.getSize() - layout::getPoolOffset(),
            header.depth,
            header.capacity,
            false,
            id
        );
        /* a set bit under our exclusive lock belongs to a terminated subscriber */
        const auto bit = 1ULL << id;
        if (header.active_sub.fetch_or(bit, std::memory_order_acq_rel) & bit)
        {
            buffer->clearOwner(id);
        }
        return id;
    }
    return utils::MemPool::kInvalidOwnerID;
}

inline void releasePoolSubscriberSlot(
    osal::SHM<osal::SHMType::Normal>& region,
    layout::TopicHeader& header,
    std::uint32_t id
) noexcept
{
    header.active_sub.fetch_and(~(1ULL << id), std::memory_order_release);
    (void)region.unlockRange(layout::getSubscriberLockOffset(id), 1U);
}
} // namespace miniawarch::comm::ipc::details

#endif //! IMPL__COMM__IPC__SUBSCRIBER_REGISTRY_IMPL_HPP
