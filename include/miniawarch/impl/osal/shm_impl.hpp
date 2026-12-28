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

#ifndef IMPL__OSAL__SHM_IMPL_HPP
#define IMPL__OSAL__SHM_IMPL_HPP

// C++ standard library
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <linux/memfd.h>
#include <sched.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <unistd.h>

// miniAWARCH library
#include "miniawarch/osal/shm.hpp"
#include "miniawarch/osal/time.hpp"

namespace mar {
namespace osal {
    namespace details {
#ifdef F_ADD_SEALS
        inline constexpr int kFAddSeals = F_ADD_SEALS;
#else
        inline constexpr int kFAddSeals = 1033;
#endif
#ifdef F_SEAL_SEAL
        inline constexpr int kFSealSeal = F_SEAL_SEAL;
#else
        inline constexpr int kFSealSeal = 0x0001;
#endif
#ifdef F_SEAL_SHRINK
        inline constexpr int kFSealShrink = F_SEAL_SHRINK;
#else
        inline constexpr int kFSealShrink = 0x0002;
#endif
#ifdef F_SEAL_GROW
        inline constexpr int kFSealGrow = F_SEAL_GROW;
#else
        inline constexpr int kFSealGrow = 0x0004;
#endif
#ifdef F_OFD_GETLK
        inline constexpr int kFOfdGetlk = F_OFD_GETLK;
#else
        inline constexpr int kFOfdGetlk = 36;
#endif
#ifdef F_OFD_SETLK
        inline constexpr int kFOfdSetlk = F_OFD_SETLK;
#else
        inline constexpr int kFOfdSetlk = 37;
#endif
#ifdef F_OFD_SETLKW
        inline constexpr int kFOfdSetlkw = F_OFD_SETLKW;
#else
        inline constexpr int kFOfdSetlkw = 38;
#endif

        inline constexpr std::size_t kMaxOffSize =
            std::cmp_greater(
                std::numeric_limits<off_t>::max(),
                std::numeric_limits<std::size_t>::max()
            )
            ? std::numeric_limits<std::size_t>::max()
            : static_cast<std::size_t>(std::numeric_limits<off_t>::max());

        inline constexpr bool isValidOpenMode(SHMOpenMode mode) noexcept
        {
            return mode == SHMOpenMode::CreateExclusive || mode == SHMOpenMode::CreateOrRecover
                || mode == SHMOpenMode::OpenExisting;
        }

        inline SharedObjectIdentity identityFromStat(const struct stat& st) noexcept
        {
            return SharedObjectIdentity {
                static_cast<std::uint64_t>(st.st_dev),
                static_cast<std::uint64_t>(st.st_ino),
            };
        }

        inline bool buildOfdLock(
            std::size_t offset,
            std::size_t length,
            short type,
            struct ::flock& out
        ) noexcept
        {
            if (length == 0U || offset > kMaxOffSize || length > kMaxOffSize - offset)
            {
                return false;
            }
            out = {};
            out.l_type = type;
            out.l_whence = SEEK_SET;
            out.l_start = static_cast<off_t>(offset);
            out.l_len = static_cast<off_t>(length);
            out.l_pid = 0;
            return true;
        }

        inline int fcntlRetry(int fd, int cmd, struct ::flock& fl) noexcept
        {
            int rc = 0;
            do
            {
                rc = ::fcntl(fd, cmd, &fl);
            } while (rc == -1 && errno == EINTR);
            return rc;
        }

        inline bool setOfdLock(int fd, std::size_t offset, std::size_t length, short type) noexcept
        {
            if (fd == -1)
            {
                return false;
            }
            struct ::flock fl {};
            if (!buildOfdLock(offset, length, type, fl))
            {
                return false;
            }
            return fcntlRetry(fd, kFOfdSetlk, fl) == 0;
        }

        inline int ftruncateRetry(int fd, off_t size) noexcept
        {
            int rc = 0;
            do
            {
                rc = ::ftruncate(fd, size);
            } while (rc == -1 && errno == EINTR);
            return rc;
        }

        inline constexpr int kMaxRecoverAttempts = 16;
        inline constexpr std::size_t kMaxShmNameLength = 255;
        inline constexpr std::size_t kMaxMemfdNameLength = 249;
        inline constexpr Duration kStatWaitDeadline = Duration::fromMilliseconds(50);
        inline constexpr Duration kStatBackoffSleep = Duration::fromMicroseconds(50);

        struct shm_scoped_fd_t {
            int fd { -1 };

            explicit shm_scoped_fd_t(int f = -1) noexcept: fd(f) {}

            ~shm_scoped_fd_t()
            {
                if (fd != -1)
                {
                    (void)::close(fd);
                }
            }

            shm_scoped_fd_t(const shm_scoped_fd_t&) = delete;
            shm_scoped_fd_t& operator=(const shm_scoped_fd_t&) = delete;

            int release() noexcept
            {
                return std::exchange(fd, -1);
            }
        };

        [[noreturn]] inline void
        throwSysErrorCode(int err, const char* what, const std::string& path)
        {
            throw std::system_error(err, std::generic_category(), std::string(what) + ": " + path);
        }

        [[noreturn]] inline void throwSysError(const char* what, const std::string& path)
        {
            throwSysErrorCode(errno, what, path);
        }

        inline bool isValidBareName(std::string_view name) noexcept
        {
            return name.find('/') == std::string_view::npos && name != "." && name != "..";
        }

        template<SHMType Type>
        inline int openNamedShm(const std::string& path, int flags, mode_t perm) noexcept
        {
            int fd = -1;
            do
            {
                if constexpr (Type == SHMType::Normal)
                {
                    fd = ::shm_open(path.c_str(), flags, perm);
                }
                else
                {
                    fd = ::open(path.c_str(), flags | O_CLOEXEC, perm);
                }
            } while (fd == -1 && errno == EINTR);
            return fd;
        }

        template<SHMType Type>
        inline void unlinkNamedShm(const std::string& path) noexcept
        {
            if constexpr (Type == SHMType::Normal)
            {
                (void)::shm_unlink(path.c_str());
            }
            else
            {
                (void)::unlink(path.c_str()); // GCOVR_EXCL_LINE
            }
        }
    } // namespace details

    template<SHMType Type>
    inline SHM<Type>::SHM(std::string_view name, std::size_t size):
        SHM(name, size, size > 0 ? SHMOpenMode::CreateOrRecover : SHMOpenMode::OpenExisting)
    {}

    template<SHMType Type>
    inline SHM<Type>::SHM(std::string_view name, std::size_t size, SHMOpenMode mode)
    {
        if (!details::isValidOpenMode(mode))
        {
            throw std::invalid_argument("SHM: invalid SHMOpenMode");
        }
        if (std::cmp_greater(size, std::numeric_limits<off_t>::max()))
        {
            throw std::invalid_argument("SHM: requested size exceeds off_t range");
        }

        if constexpr (Type == SHMType::Anonymous)
        {
            initAnonymous(name, size, mode);
        }
        else
        {
            std::string shm_path = generateShmPath(name);
            if (mode == SHMOpenMode::OpenExisting)
            {
                openExisting(std::move(shm_path), size);
            }
            else
            {
                createOrRecover(std::move(shm_path), size, mode);
            }
        }
    }

    template<SHMType Type>
    inline void SHM<Type>::initAnonymous(std::string_view name, std::size_t size, SHMOpenMode mode)
    {
        if (mode == SHMOpenMode::OpenExisting)
        {
            throw std::invalid_argument(
                "SHM<Anonymous>: OpenExisting is unsupported for anonymous mappings"
            );
        }
        if (size == 0)
        {
            throw std::invalid_argument("SHM<Anonymous>: size must be greater than 0");
        }
        if (name.find('\0') != std::string_view::npos)
        {
            throw std::invalid_argument("SHM<Anonymous>: name must not contain NUL");
        }

        std::string label = name.empty() ? "aw_anon" : ("aw_" + std::string(name));
        if (label.size() > details::kMaxMemfdNameLength)
        {
            throw std::invalid_argument("SHM<Anonymous>: memfd name exceeds 249 bytes");
        }

        details::shm_scoped_fd_t guard(
            static_cast<int>(::syscall(
                SYS_memfd_create,
                label.c_str(),
                static_cast<unsigned int>(MFD_CLOEXEC | MFD_ALLOW_SEALING)
            ))
        );
        if (guard.fd == -1) // GCOVR_EXCL_BR_LINE
        {
            details::throwSysError("memfd_create", label); // GCOVR_EXCL_LINE
        }

        if (details::ftruncateRetry(guard.fd, static_cast<off_t>(size)) == -1) // GCOVR_EXCL_BR_LINE
        {
            details::throwSysError("ftruncate", label); // GCOVR_EXCL_LINE
        }

        /* seal size permanently so neither parent nor child can trigger SIGBUS via shrink */
        const int seals = details::kFSealShrink | details::kFSealGrow | details::kFSealSeal;
        if (::fcntl(guard.fd, details::kFAddSeals, seals) == -1) // GCOVR_EXCL_BR_LINE
        {
            details::throwSysError("fcntl(F_ADD_SEALS)", label); // GCOVR_EXCL_LINE
        }

        mapAndCommit(std::move(label), guard.release(), size, true, true);
    }

    template<SHMType Type>
    inline void SHM<Type>::openExisting(std::string shm_path, std::size_t min_size)
    {
        /* subscribers never hold flock so crashed-owner recovery succeeds immediately */
        details::shm_scoped_fd_t guard(details::openNamedShm<Type>(shm_path, O_RDWR, 0));
        if (guard.fd == -1)
        {
            details::throwSysError("open", shm_path);
        }

        /* wait up to 50 ms if owner created the inode and is finishing ftruncate */
        struct stat st {};
        const MonotonicTimePoint deadline = MonotonicTimePoint::now() + details::kStatWaitDeadline;
        int yields = 0;
        for (;;)
        {
            if (::fstat(guard.fd, &st) == -1) // GCOVR_EXCL_BR_LINE
            {
                details::throwSysError("fstat", shm_path); // GCOVR_EXCL_LINE
            }
            if (st.st_size > 0)
            {
                break;
            }
            if (st.st_nlink == 0) // GCOVR_EXCL_BR_LINE
            {
                details::throwSysErrorCode(ENOENT, "fstat(unlinked)", shm_path); // GCOVR_EXCL_LINE
            }
            if (MonotonicTimePoint::now() >= deadline)
            {
                details::throwSysErrorCode(EINVAL, "fstat(empty)", shm_path);
            }
            if (++yields <= 64)
            {
                ::sched_yield();
            }
            else
            {
                sleepFor(details::kStatBackoffSleep);
            }
        }

        if (std::cmp_greater(st.st_size, std::numeric_limits<std::size_t>::max())) // GCOVR_EXCL_BR_LINE
        {
            throw std::runtime_error( // GCOVR_EXCL_START
                "SHM: existing segment exceeds address space: " + shm_path
            ); // GCOVR_EXCL_STOP
        }
        const auto mapped_size = static_cast<std::size_t>(st.st_size);
        if (min_size > 0 && mapped_size < min_size)
        {
            throw std::runtime_error(
                "SHM: existing segment smaller than requested size: " + shm_path
            );
        }

        mapAndCommit(std::move(shm_path), guard.release(), mapped_size, false, false);
    }

    template<SHMType Type>
    inline void SHM<Type>::createOrRecover(std::string shm_path, std::size_t size, SHMOpenMode mode)
    {
        if (size == 0)
        {
            throw std::invalid_argument("SHM: creation size must be greater than 0");
        }

        details::shm_scoped_fd_t chosen;
        std::size_t mapped_size = 0;
        bool created = false;

        for (int attempt = 0; attempt < details::kMaxRecoverAttempts; ++attempt)
        {
            details::shm_scoped_fd_t fresh(
                details::openNamedShm<Type>(shm_path, O_CREAT | O_EXCL | O_RDWR, 0600)
            );
            if (fresh.fd != -1)
            {
                /* acquire exclusive lock before ftruncate; never unlink on flock failure */
                if (::flock(fresh.fd, LOCK_EX | LOCK_NB) == -1) // GCOVR_EXCL_BR_LINE
                {
                    details::throwSysError("flock(LOCK_EX)", shm_path); // GCOVR_EXCL_LINE
                }

                /* verify a racing recoverer did not unlink this inode before LOCK_EX landed */
                struct stat st {};
                if (::fstat(fresh.fd, &st) == -1) // GCOVR_EXCL_BR_LINE
                {
                    details::throwSysError("fstat(create)", shm_path); // GCOVR_EXCL_LINE
                }
                if (st.st_nlink == 0) // GCOVR_EXCL_BR_LINE
                {
                    continue; // GCOVR_EXCL_LINE
                }

                if (details::ftruncateRetry(fresh.fd, static_cast<off_t>(size)) == -1) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    const int err = errno;
                    details::unlinkNamedShm<Type>(shm_path);
                    details::throwSysErrorCode(err, "ftruncate", shm_path);
                    // GCOVR_EXCL_STOP
                }

                chosen.fd = fresh.release();
                created = true;
                mapped_size = size;
                break;
            }

            const int create_err = errno;
            if (create_err != EEXIST || mode == SHMOpenMode::CreateExclusive)
            {
                details::throwSysErrorCode(create_err, "open(O_CREAT|O_EXCL)", shm_path);
            }

            details::shm_scoped_fd_t probe(details::openNamedShm<Type>(shm_path, O_RDWR, 0));
            if (probe.fd == -1) // GCOVR_EXCL_BR_LINE
            {
                // GCOVR_EXCL_START
                if (errno == ENOENT)
                {
                    continue;
                }
                details::throwSysError("open(recover)", shm_path);
                // GCOVR_EXCL_STOP
            }

            /* EWOULDBLOCK indicates a live owner holds this segment */
            if (::flock(probe.fd, LOCK_EX | LOCK_NB) == -1)
            {
                details::throwSysError("flock(probe)", shm_path);
            }

            struct stat st {};
            if (::fstat(probe.fd, &st) == -1) // GCOVR_EXCL_BR_LINE
            {
                details::throwSysError("fstat(recover)", shm_path); // GCOVR_EXCL_LINE
            }
            if (st.st_nlink == 0) // GCOVR_EXCL_BR_LINE
            {
                continue; // GCOVR_EXCL_LINE
            }

            if constexpr (Type == SHMType::Normal)
            {
                /* unlink stale inode under LOCK_EX; existing subscriber mmaps stay valid */
                details::unlinkNamedShm<Type>(shm_path);
                continue;
            }
            else
            {
                if (st.st_size <= 0)
                {
                    if (details::ftruncateRetry(probe.fd, static_cast<off_t>(size)) == -1) // GCOVR_EXCL_BR_LINE
                    {
                        details::throwSysError("ftruncate(recover)", shm_path); // GCOVR_EXCL_LINE
                    }
                    created = true;
                    mapped_size = size;
                }
                else if (std::cmp_greater(st.st_size, std::numeric_limits<std::size_t>::max())) // GCOVR_EXCL_BR_LINE
                {
                    // GCOVR_EXCL_START
                    throw std::runtime_error(
                        "SHM: persistent segment exceeds address space: " + shm_path
                    );
                    // GCOVR_EXCL_STOP
                }
                else if (static_cast<std::size_t>(st.st_size) < size)
                {
                    throw std::runtime_error(
                        "SHM: persistent segment smaller than requested size: " + shm_path
                    );
                }
                else
                {
                    created = false;
                    mapped_size = static_cast<std::size_t>(st.st_size);
                }
                chosen.fd = probe.release();
                break;
            }
        }

        if (chosen.fd == -1) // GCOVR_EXCL_BR_LINE
        {
            details::throwSysErrorCode(EEXIST, "open(recover_exhausted)", shm_path); // GCOVR_EXCL_LINE
        }

        mapAndCommit(std::move(shm_path), chosen.release(), mapped_size, true, created);
    }

    template<SHMType Type>
    inline void SHM<Type>::mapAndCommit(
        std::string&& shm_path,
        int shm_fd,
        std::size_t mapped_size,
        bool owner,
        bool created
    )
    {
        details::shm_scoped_fd_t guard(shm_fd);
        // GCOVR_EXCL_START
        auto fail_map = [&](int err, const char* stage) {
            if constexpr (Type == SHMType::Normal)
            {
                if (created)
                {
                    details::unlinkNamedShm<Type>(shm_path);
                }
            }
            details::throwSysErrorCode(err, stage, shm_path);
        };
        // GCOVR_EXCL_STOP

        struct stat st {};
        if (::fstat(guard.fd, &st) == -1) // GCOVR_EXCL_BR_LINE
        {
            fail_map(errno, "fstat(map)"); // GCOVR_EXCL_LINE
        }

        void* shm_ptr =
            ::mmap(nullptr, mapped_size, PROT_READ | PROT_WRITE, MAP_SHARED, guard.fd, 0);
        if (shm_ptr == MAP_FAILED) // GCOVR_EXCL_BR_LINE
        {
            fail_map(errno, "mmap"); // GCOVR_EXCL_LINE
        }

        /* commit via noexcept move so no exception can leak shm_ptr or fd */
        name_ = std::move(shm_path);
        size_ = mapped_size;
        fd_ = guard.release();
        ptr_ = shm_ptr;
        identity_ = details::identityFromStat(st);
        owner_ = owner;
        created_ = created;
    }

    template<SHMType Type>
    inline SHM<Type>::~SHM()
    {
        release();
    }

    template<SHMType Type>
    inline SHM<Type>::SHM(SHM&& other) noexcept:
        name_(std::move(other.name_)),
        size_(std::exchange(other.size_, 0)),
        fd_(std::exchange(other.fd_, -1)),
        ptr_(std::exchange(other.ptr_, nullptr)),
        identity_(std::exchange(other.identity_, SharedObjectIdentity {})),
        owner_(std::exchange(other.owner_, false)),
        created_(std::exchange(other.created_, false))
    {
        other.name_.clear();
    }

    template<SHMType Type>
    inline SHM<Type>& SHM<Type>::operator=(SHM&& other) noexcept
    {
        if (this != &other)
        {
            release();
            name_ = std::move(other.name_);
            size_ = std::exchange(other.size_, 0);
            fd_ = std::exchange(other.fd_, -1);
            ptr_ = std::exchange(other.ptr_, nullptr);
            identity_ = std::exchange(other.identity_, SharedObjectIdentity {});
            owner_ = std::exchange(other.owner_, false);
            created_ = std::exchange(other.created_, false);
            other.name_.clear();
        }
        return *this;
    }

    template<SHMType Type>
    inline std::byte* SHM<Type>::getData() noexcept
    {
        return static_cast<std::byte*>(ptr_);
    }

    template<SHMType Type>
    inline const std::byte* SHM<Type>::getData() const noexcept
    {
        return static_cast<const std::byte*>(ptr_);
    }

    template<SHMType Type>
    inline std::size_t SHM<Type>::getSize() const noexcept
    {
        return size_;
    }

    template<SHMType Type>
    inline bool SHM<Type>::isOwner() const noexcept
    {
        return owner_;
    }

    template<SHMType Type>
    inline bool SHM<Type>::isCreated() const noexcept
    {
        return created_;
    }

    template<SHMType Type>
    inline std::string_view SHM<Type>::getName() const noexcept
    {
        return name_;
    }

    template<SHMType Type>
    inline int SHM<Type>::getFD() const noexcept
    {
        return fd_;
    }

    template<SHMType Type>
    inline SharedObjectIdentity SHM<Type>::getID() const noexcept
    {
        return identity_;
    }

    template<SHMType Type>
    inline bool SHM<Type>::isBackingUnlinked() const noexcept
    {
        if constexpr (Type == SHMType::Anonymous)
        {
            return false;
        }
        else
        {
            if (fd_ == -1)
            {
                return true;
            }
            struct stat st {};
            if (::fstat(fd_, &st) == -1) // GCOVR_EXCL_BR_LINE
            {
                return true; // GCOVR_EXCL_LINE
            }
            return st.st_nlink == 0;
        }
    }

    template<SHMType Type>
    inline bool SHM<Type>::isBackingReplaced() const noexcept
    {
        if constexpr (Type == SHMType::Anonymous)
        {
            return false;
        }
        else
        {
            if (fd_ == -1 || !identity_.valid() || name_.empty() || isBackingUnlinked())
            {
                return true;
            }
            const details::shm_scoped_fd_t probe(details::openNamedShm<Type>(name_, O_RDONLY, 0));
            if (probe.fd == -1)
            {
                return true;
            }
            struct stat st {};
            if (::fstat(probe.fd, &st) == -1 || st.st_nlink == 0) // GCOVR_EXCL_BR_LINE
            {
                return true; // GCOVR_EXCL_LINE
            }
            return details::identityFromStat(st) != identity_;
        }
    }

    template<SHMType Type>
    inline void SHM<Type>::lockRange(std::size_t offset, std::size_t length)
    {
        if (fd_ == -1)
        {
            throw std::invalid_argument("SHM::lockRange: shared memory segment is invalid");
        }
        struct ::flock fl {};
        if (!details::buildOfdLock(offset, length, F_WRLCK, fl))
        {
            throw std::invalid_argument("SHM::lockRange: invalid OFD lock range");
        }
        if (details::fcntlRetry(fd_, details::kFOfdSetlkw, fl) == -1) // GCOVR_EXCL_BR_LINE
        {
            details::throwSysError("fcntl(F_OFD_SETLKW)", name_); // GCOVR_EXCL_LINE
        }
    }

    template<SHMType Type>
    inline bool SHM<Type>::tryLockRange(std::size_t offset, std::size_t length) noexcept
    {
        return details::setOfdLock(fd_, offset, length, F_WRLCK);
    }

    template<SHMType Type>
    inline bool SHM<Type>::unlockRange(std::size_t offset, std::size_t length) noexcept
    {
        return details::setOfdLock(fd_, offset, length, F_UNLCK);
    }

    template<SHMType Type>
    inline bool SHM<Type>::isRangeLocked(std::size_t offset, std::size_t length) const noexcept
    {
        if (fd_ == -1)
        {
            return false;
        }
        struct ::flock fl {};
        if (!details::buildOfdLock(offset, length, F_WRLCK, fl))
        {
            return false;
        }
        if (details::fcntlRetry(fd_, details::kFOfdGetlk, fl) == -1) // GCOVR_EXCL_BR_LINE
        {
            return false; // GCOVR_EXCL_LINE
        }
        return fl.l_type != F_UNLCK;
    }

    template<SHMType Type>
    inline std::optional<SHM<Type>>
    SHM<Type>::tryOpenExisting(std::string_view name, std::size_t min_size)
    {
        if constexpr (Type == SHMType::Anonymous)
        {
            (void)name;
            (void)min_size;
            return std::nullopt;
        }
        else
        {
            std::string shm_path = generateShmPath(name);
            details::shm_scoped_fd_t guard(details::openNamedShm<Type>(shm_path, O_RDWR, 0));
            if (guard.fd == -1)
            {
                return std::nullopt;
            }
            struct stat st {};
            if (::fstat(guard.fd, &st) == -1 || st.st_size <= 0 || st.st_nlink == 0
                || std::cmp_greater(st.st_size, std::numeric_limits<std::size_t>::max()))
            {
                return std::nullopt;
            }
            const auto mapped_size = static_cast<std::size_t>(st.st_size);
            if (min_size > 0U && mapped_size < min_size)
            {
                return std::nullopt;
            }
            void* shm_ptr =
                ::mmap(nullptr, mapped_size, PROT_READ | PROT_WRITE, MAP_SHARED, guard.fd, 0);
            if (shm_ptr == MAP_FAILED) // GCOVR_EXCL_BR_LINE
            {
                return std::nullopt; // GCOVR_EXCL_LINE
            }

            SHM<Type> out;
            out.name_ = std::move(shm_path);
            out.size_ = mapped_size;
            out.fd_ = guard.release();
            out.ptr_ = shm_ptr;
            out.identity_ = details::identityFromStat(st);
            out.owner_ = false;
            out.created_ = false;
            return out;
        }
    }

    template<SHMType Type>
    inline void SHM<Type>::release() noexcept
    {
        if (ptr_ != nullptr)
        {
            (void)::munmap(ptr_, size_);
            ptr_ = nullptr;
        }

        if (fd_ != -1)
        {
            if constexpr (Type == SHMType::Normal)
            {
                /* unlink while LOCK_EX is held to avoid unlinking a successor's inode */
                if (owner_)
                {
                    struct stat st {};
                    if (::fstat(fd_, &st) == 0 && st.st_nlink > 0)
                    {
                        (void)::shm_unlink(name_.c_str());
                    }
                }
            }
            (void)::close(fd_);
            fd_ = -1;
        }

        size_ = 0;
        identity_ = SharedObjectIdentity {};
        owner_ = false;
        created_ = false;
        name_.clear();
    }

    template<SHMType Type>
    inline std::string SHM<Type>::generateShmPath(std::string_view name)
    {
        if (name.empty())
        {
            throw std::invalid_argument("SHM: name must not be empty");
        }
        if (name.find('\0') != std::string_view::npos)
        {
            throw std::invalid_argument("SHM: name must not contain NUL");
        }

        if constexpr (Type == SHMType::Normal)
        {
            if (!details::isValidBareName(name))
            {
                throw std::invalid_argument("SHM<Normal>: invalid segment name");
            }
            std::string path = "/aw_";
            path.append(name);
            if (path.size() > details::kMaxShmNameLength)
            {
                throw std::invalid_argument("SHM<Normal>: segment name exceeds 255 bytes");
            }
            return path;
        }
        else
        {
            if (name.front() == '/')
            {
                if (name.size() == 1 || name.back() == '/')
                {
                    throw std::invalid_argument("SHM<Persistent>: invalid absolute file path");
                }
                if (name.find("/../") != std::string_view::npos || name.ends_with("/.."))
                {
                    throw std::invalid_argument("SHM<Persistent>: path must not traverse '..'");
                }
                return std::string(name);
            }

            if (!details::isValidBareName(name))
            {
                throw std::invalid_argument("SHM<Persistent>: invalid bare segment name");
            }
            std::string path = "/var/tmp/aw_";
            path.append(name);
            return path;
        }
    }

} // namespace osal
} // namespace mar

#endif //! IMPL__OSAL__SHM_IMPL_HPP
