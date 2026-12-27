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

#ifndef OSAL__SHM_HPP
#define OSAL__SHM_HPP

// C++ standard library
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>

/***
 * @brief miniAWARCH, a lightweight framework for constrained ARM Linux boards
 * @author jinhua "siyiovo" deng
 */
namespace mar {
/***
 * @brief operating system abstraction layer for portable runtime primitives
 */
namespace osal {
    /***
     * @brief backing storage category for shared memory segments
     */
    enum class SHMType {
        /***
         * @brief POSIX shared memory mapped under `/dev/shm/aw_<name>`
         */
        Normal,

        /***
         * @brief regular file mapping retained across restarts
         */
        Persistent,

        /***
         * @brief size-sealed `memfd_create()` mapping shared between parent and child processes
         */
        Anonymous,
    };

    /***
     * @brief lifecycle policy for opening or creating a shared memory segment
     */
    enum class SHMOpenMode {
        /***
         * @brief fail with `EEXIST` if a segment with the same name already exists
         */
        CreateExclusive,

        /***
         * @brief create a new segment, or probe and recover a stale segment whose
         *        previous owner exited abnormally
         */
        CreateOrRecover,

        /***
         * @brief attach to an existing segment without creating or taking ownership
         */
        OpenExisting,
    };

    /***
     * @brief kernel-level identity `(st_dev, st_ino)` uniquely identifying a mapped shared object
     */
    struct SharedObjectIdentity {
        /***
         * @brief backing filesystem device identifier (`st_dev`)
         */
        std::uint64_t device { 0 };

        /***
         * @brief backing inode number (`st_ino`)
         */
        std::uint64_t inode { 0 };

        /***
         * @brief check whether this identity refers to a mapped backing object
         * @return `true` when `inode != 0`
         */
        [[nodiscard]] constexpr bool valid() const noexcept
        {
            return inode != 0ULL;
        }

        /***
         * @brief compare two shared object identities for equality
         */
        [[nodiscard]] constexpr bool operator==(const SharedObjectIdentity&) const noexcept =
            default;
    };

    /***
     * @brief RAII POSIX and Linux shared memory mapping wrapper
     * @tparam Type backing storage category
     */
    template<SHMType Type>
    class SHM {
    public:
        /***
         * @brief open or create a shared memory segment using default mode selection
         * @param name segment name (or absolute path for `SHMType::Persistent`)
         * @param size byte size (`> 0` selects `CreateOrRecover`; `0` selects `OpenExisting`)
         * @throw std::invalid_argument invalid name, zero size on creation, or size overflow
         * @throw std::runtime_error existing segment is smaller than requested
         * @throw std::system_error POSIX or Linux system call failure
         */
        explicit SHM(std::string_view name, std::size_t size);

        /***
         * @brief open or create a shared memory segment with an explicit open mode
         * @param name segment name (or absolute path for `SHMType::Persistent`)
         * @param size requested byte size (must be `> 0` for creation modes; minimum
         *             expected size when non-zero in `OpenExisting`)
         * @param mode explicit open or recovery policy
         * @throw std::invalid_argument invalid name, mode, or size
         * @throw std::runtime_error existing segment is smaller than requested
         * @throw std::system_error POSIX or Linux system call failure (including
         *                          `EWOULDBLOCK` when an active owner holds the segment)
         */
        explicit SHM(std::string_view name, std::size_t size, SHMOpenMode mode);

        /***
         * @brief unmap memory and close descriptor; unlinks owned `SHMType::Normal` segments
         */
        ~SHM();

        /***
         * @brief disable copying
         */
        SHM(const SHM&) = delete;

        /***
         * @brief disable copy assignment
         */
        SHM& operator=(const SHM&) = delete;

        /***
         * @brief move constructor transferring mapping and ownership
         * @param other source shared memory object
         */
        SHM(SHM&& other) noexcept;

        /***
         * @brief move assignment releasing current mapping before taking ownership
         * @param other source shared memory object
         * @return reference to this
         */
        SHM& operator=(SHM&& other) noexcept;

        /***
         * @brief get mutable pointer to the mapped memory region
         * @return pointer to mapped bytes, or `nullptr` if moved-from
         */
        [[nodiscard]] std::byte* getData() noexcept;

        /***
         * @brief get read-only pointer to the mapped memory region
         * @return const pointer to mapped bytes, or `nullptr` if moved-from
         */
        [[nodiscard]] const std::byte* getData() const noexcept;

        /***
         * @brief get mapped byte size of the shared memory region
         * @return mapped size in bytes
         */
        [[nodiscard]] std::size_t getSize() const noexcept;

        /***
         * @brief check whether this instance holds owner lifecycle rights
         * @return `true` for creator/owner instances, `false` for attached joiners
         */
        [[nodiscard]] bool isOwner() const noexcept;

        /***
         * @brief check whether this instance freshly initialized the backing segment
         * @return `true` when newly created (or truncated from zero bytes), `false` when
         *         attaching to or taking over pre-existing bytes
         */
        [[nodiscard]] bool isCreated() const noexcept;

        /***
         * @brief get resolved backing name or filesystem path of the segment
         * @return resolved segment name
         */
        [[nodiscard]] std::string_view getName() const noexcept;

        /***
         * @brief get underlying file descriptor for inspection or descriptor passing
         * @return native file descriptor, or `-1` if moved-from
         */
        [[nodiscard]] int getFD() const noexcept;

        /***
         * @brief get `(st_dev, st_ino)` kernel identity captured when this segment was mapped
         * @return shared object identity, or invalid identity if moved-from
         */
        [[nodiscard]] SharedObjectIdentity getID() const noexcept;

        /***
         * @brief check whether this named backing inode has been unlinked (`st_nlink == 0`)
         * @return `true` when named segment has zero directory links; `false` otherwise
         */
        [[nodiscard]] bool isBackingUnlinked() const noexcept;

        /***
         * @brief check whether the named backing path is missing, unlinked, or bound to a
         *        different inode than this mapping
         * @return `true` when backing object has been unlinked or replaced; `false` otherwise
         */
        [[nodiscard]] bool isBackingReplaced() const noexcept;

        /***
         * @brief acquire a blocking exclusive Open File Description byte-range lock
         *        (`F_OFD_SETLKW`, `F_WRLCK`) on `[offset, offset + length)`, retrying on `EINTR`
         * @param offset starting byte offset within the backing shared object
         * @param length non-zero byte range length
         * @throw std::invalid_argument moved-from segment, zero length, or range overflow
         * @throw std::system_error `fcntl(F_OFD_SETLKW)` system call failure
         */
        void lockRange(std::size_t offset, std::size_t length);

        /***
         * @brief acquire a non-blocking exclusive Open File Description byte-range lock
         *        (`F_OFD_SETLK`, `F_WRLCK`) on `[offset, offset + length)`
         * @param offset starting byte offset within the backing shared object
         * @param length non-zero byte range length
         * @return `true` if the lock was acquired; `false` if held by another open file
         *         description or on invalid arguments
         * @details lock ownership is bound to this mapping's open file description (`fd_`) and
         *          conflicts with every other independent `SHM` mapping in the same process or
         *          across processes and PID namespaces. The kernel automatically releases the lock
         *          when the last descriptor referring to this open file description closes on exit
         *          or termination. Do not share active mappings across `fork()` without `exec()`:
         *          a duplicated descriptor inherited by a child shares the same open file
         *          description and keeps the lock held until every sharing process exits or closes
         *          its copy.
         */
        [[nodiscard]] bool tryLockRange(std::size_t offset, std::size_t length) noexcept;

        /***
         * @brief release a previously acquired Open File Description byte-range lock
         *        (`F_OFD_SETLK`, `F_UNLCK`) on `[offset, offset + length)`
         * @param offset starting byte offset within the backing shared object
         * @param length non-zero byte range length
         * @return `true` on success; `false` on invalid descriptor or arguments
         */
        bool unlockRange(std::size_t offset, std::size_t length) noexcept;

        /***
         * @brief non-mutating probe (`F_OFD_GETLK`) testing whether another open file description
         *        holds a conflicting lock on `[offset, offset + length)`
         * @param offset starting byte offset within the backing shared object
         * @param length non-zero byte range length
         * @return `true` when another open file description currently locks any byte in the range;
         *         `false` otherwise
         */
        [[nodiscard]] bool isRangeLocked(std::size_t offset, std::size_t length) const noexcept;

        /***
         * @brief non-blocking attach to an existing named segment without sleeping
         * @param name segment name (or absolute path for `SHMType::Persistent`)
         * @param min_size minimum expected byte size (`0` accepts any non-empty segment)
         * @return mapped `SHM` instance on success, or `std::nullopt` when absent, unsized,
         *         unlinked, or smaller than `min_size`
         * @throw std::invalid_argument malformed segment name
         */
        [[nodiscard]] static std::optional<SHM<Type>>
        tryOpenExisting(std::string_view name, std::size_t min_size = 0);

    private:
        /***
         * @brief internal default constructor for non-blocking `tryOpenExisting()`
         */
        SHM() noexcept = default;

        /***
         * @brief resolved segment path or label
         */
        std::string name_;

        /***
         * @brief mapped byte size of the region
         */
        std::size_t size_ { 0 };

        /***
         * @brief underlying shared memory or memfd file descriptor
         */
        int fd_ { -1 };

        /***
         * @brief process-local virtual base address returned by `mmap()`
         */
        void* ptr_ { nullptr };

        /***
         * @brief kernel `(st_dev, st_ino)` identity of the mapped backing object
         */
        SharedObjectIdentity identity_ {};

        /***
         * @brief whether this instance holds exclusive owner lifecycle responsibility
         */
        bool owner_ { false };

        /***
         * @brief whether this instance freshly created the backing storage
         */
        bool created_ { false };

        /***
         * @brief initialize a size-sealed `memfd_create()` anonymous mapping
         */
        void initAnonymous(std::string_view name, std::size_t size, SHMOpenMode mode);

        /***
         * @brief attach to an existing named segment without taking ownership
         */
        void openExisting(std::string shm_path, std::size_t min_size);

        /***
         * @brief create or recover an owned named segment under exclusive file lock
         */
        void createOrRecover(std::string shm_path, std::size_t size, SHMOpenMode mode);

        /***
         * @brief map an already-sized file descriptor and commit member state
         */
        void mapAndCommit(
            std::string&& shm_path,
            int shm_fd,
            std::size_t mapped_size,
            bool owner,
            bool created
        );

        /***
         * @brief unmap virtual memory, unlink if owned `Normal`, and close descriptor
         */
        void release() noexcept;

        /***
         * @brief validate name and construct resolved backing path for named segments
         * @param name caller-supplied segment name or absolute path
         * @return resolved POSIX shm name or persistent file path
         * @throw std::invalid_argument malformed name or path traversal component
         */
        static std::string generateShmPath(std::string_view name);
    };

} // namespace osal

using osal::SharedObjectIdentity;
using osal::SHM;
using osal::SHMOpenMode;
using osal::SHMType;
} // namespace mar

#include "miniawarch/impl/osal/shm_impl.hpp"

#endif //! OSAL__SHM_HPP
