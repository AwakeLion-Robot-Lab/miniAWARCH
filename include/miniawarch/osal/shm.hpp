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
#include <string>
#include <string_view>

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
     * @brief shared memory type
     * @note `Normal`: normal shared memory
     *       `Persistent`: persistent shared memory which can be used after system restart
     *       `Anonymous`: anonymous shared memory ONLY between parent and child process
     */
    enum class SHMType { Normal, Persistent, Anonymous };

    /***
     * @brief shared memory class
     * @tparam Type shared memory type
     */
    template<SHMType Type>
    class SHM {
    public:
        /***
         * @brief constructor
         * @param name name of shared memory
         * @param size size in bytes of shared memory
         */
        explicit SHM(std::string_view name, std::size_t size);

        /***
         * @brief destructor
         */
        ~SHM();

        SHM(const SHM&) = delete;
        SHM& operator=(const SHM&) = delete;
        SHM(SHM&&) noexcept;
        SHM& operator=(SHM&&) noexcept;

        /***
         * @brief get data from shared memory
         * @return data from shared memory
         */
        inline std::byte* data() noexcept;

        /***
         * @brief get const data from shared memory
         * @return const data from shared memory
         */
        inline const std::byte* data() const noexcept;

        /***
         * @brief get size of shared memory
         * @return size in bytes of shared memory
         */
        inline std::size_t size() const noexcept;

        /***
         * @brief judge whether the current process is the owner of the shared memory
         * @note e.g. publisher/subscriber model: publisher is the owner, subscriber is not
         */
        inline bool is_owner() const noexcept;

    private:
        /***
         * @brief name of shared memory
         */
        std::string name_;

        /***
         * @brief size of shared memory in bytes
         */
        std::size_t size_;

        /***
         * @brief file descriptor of shared memory
         * @note normal: tmpfs, persistent: custom file, anonymous: -1
         */
        int fd_;

        /***
         * @brief pointer to the shared memory
         */
        void* ptr_;

        /***
         * @brief flag of whether the current process is the owner of the shared memory
         * @note joiner branch does not assign it, must default to false
         */
        bool owner_;

        /***
         * @brief release the shared memory
         */
        void release() noexcept;

        /***
         * @brief generate shared memory path via name
         * @param name name of shared memory
         * @return path of shared memory, e.g. `/dev/shm/aw_<name>`
         */
        inline std::string generateSHMPath(std::string_view name);
    };

} // namespace osal
} // namespace miniawarch

#endif //! OSAL__SHM_HPP
