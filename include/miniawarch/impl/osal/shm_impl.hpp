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

// POSIX library
#include <fcntl.h>
#include <sched.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

// C++ standard library
#include <cerrno>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

// miniAWARCH library
#include "miniawarch/osal/shm.hpp"

/***
 * @brief miniAWARCH, a lightweighted framework for constrained ARM linux board
 * @author jinhua "siyiovo" deng
 */

namespace miniawarch {
/***
 * @brief operation system abstraction layer for portable interface
 */
namespace osal {
    /***
     * @brief osal implementation details
     */
    namespace details {
        /***
         * @brief throw system error with errno and path
         * @param what what operation failed
         * @param path path of shared memory
         */
        [[noreturn]] inline void throwSysError(const char* what, const std::string& path)
        {
            throw std::system_error(
                errno,
                std::generic_category(),
                std::string(what) + ": " + path
            );
        }
    } // namespace details

    template<SHMType Type>
    SHM<Type>::SHM(std::string_view name, std::size_t size): fd_(-1), ptr_(nullptr), owner_(false)
    {
        /* check SHM type */
        /* anonymous SHM has no name */
        if constexpr (Type == SHMType::Anonymous)
        {
            (void)name;
            ptr_ = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
            if (ptr_ == MAP_FAILED)
                details::throwSysError("mmap(MAP_ANONYMOUS)", "(anonymous)");
            size_ = size;
            owner_ = true;
        }
        else /* named SHM */
        {
            const std::string shm_path = generateSHMPath(name);
            /* open shared memory file: Normal uses shm_open(tmpfs), Persistent uses open(custom file) */
            const auto open_shm = [&shm_path](int flags, mode_t mode) -> int {
                if constexpr (Type == SHMType::Normal)
                    return shm_open(shm_path.c_str(), flags, mode);
                else /* Persistent */
                    return open(shm_path.c_str(), flags, mode);
            };

            int shm_fd;
            if (size > 0)
            {
                /* owner path: O_EXCL makes exactly one constructor win the
                 * create; a racing loser (a second owner) joins the region
                 * the winner just built */
                shm_fd = open_shm(O_CREAT | O_EXCL | O_RDWR, 0600);
                if (shm_fd == -1)
                {
                    /* SHM already exists */
                    if (errno != EEXIST)
                        details::throwSysError("open(O_CREAT|O_EXCL)", shm_path);
                    shm_fd = open_shm(O_RDWR, 0);
                    if (shm_fd == -1)
                        details::throwSysError("open", shm_path);
                }
                else /* create SHM */
                {
                    owner_ = true;
                    /* allocate shared memory size */
                    if (ftruncate(shm_fd, static_cast<off_t>(size)) == -1)
                    {
                        close(shm_fd);
                        details::throwSysError("ftruncate", shm_path);
                    }
                }
            }
            else
            {
                /* joiner path: never O_CREAT. A size-0 caller (a subscriber)
                 * must not race the owner for the create — if it won, the
                 * owner's EEXIST->open would fstat an empty file and mmap
                 * would fail EINVAL, breaking a perfectly valid construction.
                 * Open without O_CREAT: a missing region fails cleanly with
                 * ENOENT (construct the Publisher first). */
                shm_fd = open_shm(O_RDWR, 0);
                if (shm_fd == -1)
                    details::throwSysError("open", shm_path);
            }

            /* the owner creates the file and ftruncates it in two steps, so a
             * joiner opening in between may see a transient empty file; the
             * region stamp + magic release land within microseconds, so a
             * bounded wait suffices — a file that stays empty is a stale
             * leftover and mmap(NULL, 0, ...) would fail EINVAL, so fail
             * loudly instead */
            struct stat st;
            int attempts = 0;
            for (;;)
            {
                if (fstat(shm_fd, &st) == -1)
                {
                    close(shm_fd);
                    details::throwSysError("fstat", shm_path);
                }
                if (st.st_size != 0)
                    break;
                if (++attempts > 1000)
                {
                    close(shm_fd);
                    errno = EINVAL;
                    details::throwSysError("fstat", shm_path);
                }
                sched_yield();
            }
            size = static_cast<std::size_t>(st.st_size);

            if (flock(shm_fd, LOCK_SH) == -1)
            {
                close(shm_fd);
                details::throwSysError("flock", shm_path);
            }

            /* get virtual address mapping pointer to physics shared memory address */
            void* shm_ptr = mmap(nullptr, size, PROT_READ | PROT_WRITE, MAP_SHARED, shm_fd, 0);
            if (shm_ptr == MAP_FAILED)
            {
                close(shm_fd);
                details::throwSysError("mmap", shm_path);
            }

            fd_ = shm_fd;
            name_ = shm_path;
            size_ = size;
            ptr_ = shm_ptr;
        }
    }

    template<SHMType Type>
    SHM<Type>::~SHM()
    {
        release();
    }

    template<SHMType Type>
    SHM<Type>::SHM(SHM&& other) noexcept:
        fd_(std::exchange(other.fd_, -1)),
        name_(std::move(other.name_)),
        size_(other.size_),
        ptr_(std::exchange(other.ptr_, nullptr)),
        owner_(other.owner_)
    {}

    template<SHMType Type>
    SHM<Type>& SHM<Type>::operator=(SHM&& other) noexcept
    {
        if (this != &other)
        {
            release();
            fd_ = std::exchange(other.fd_, -1);
            name_ = std::move(other.name_);
            size_ = other.size_;
            ptr_ = std::exchange(other.ptr_, nullptr);
            owner_ = other.owner_;
        }
        return *this;
    }

    template<SHMType Type>
    inline std::byte* SHM<Type>::data() noexcept
    {
        return static_cast<std::byte*>(ptr_);
    }

    template<SHMType Type>
    inline const std::byte* SHM<Type>::data() const noexcept
    {
        return static_cast<std::byte*>(ptr_);
    }

    template<SHMType Type>
    inline std::size_t SHM<Type>::size() const noexcept
    {
        return size_;
    }

    template<SHMType Type>
    inline bool SHM<Type>::is_owner() const noexcept
    {
        return owner_;
    }

    template<SHMType Type>
    void SHM<Type>::release() noexcept
    {
        /* release mapping of current process */
        if (ptr_ != nullptr)
        {
            munmap(ptr_, size_);
            ptr_ = nullptr;
        }

        /* destroy shared memory segment */
        if (fd_ != -1)
        {
            /* unlink normal SHM */
            if (owner_ && Type == SHMType::Normal)
                shm_unlink(name_.c_str());
            /* persistent SHM never unlink, keep data for next process restart */
            close(fd_);
            fd_ = -1;
        }
        owner_ = false;
    }

    /***
     * @brief generate shared memory path via name
     * @param name name of shared memory
     * @return path of shared memory, e.g. `/dev/shm/aw_<name>`
     */
    template<SHMType Type>
    inline std::string SHM<Type>::generateSHMPath(std::string_view name)
    {
        if (name.empty())
            throw std::invalid_argument("SHM: name must not be empty");
        if (name.find('/') != std::string_view::npos)
            throw std::invalid_argument("SHM: name must not contain '/'");
        if constexpr (Type == SHMType::Normal)
            return "/aw_" + std::string(name);
        else /* Persistent */
            return "/dev/shm/aw_" + std::string(name);
    }

} // namespace osal
} // namespace miniawarch

#endif //! IMPL__OSAL__SHM_IMPL_HPP
