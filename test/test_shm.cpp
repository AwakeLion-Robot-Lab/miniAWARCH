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

// C++ standard library
#include <cerrno>
#include <csignal>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <system_error>
#include <utility>

// POSIX headers
#include <sys/wait.h>
#include <unistd.h>

// Third-party libraries
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/osal/shm.hpp"
#include "utils.hpp"

namespace {

using miniawarch::osal::SHM;
using miniawarch::osal::ShmOpenMode;
using miniawarch::osal::SHMType;
using miniawarch::test::ScopedTempDir;
using miniawarch::test::uniqueTestName;

TEST(ShmNormalTest, CreateAttachAndReadWrite)
{
    const std::string seg = uniqueTestName("normal_rw");
    SHM<SHMType::Normal> owner(seg, 4096, ShmOpenMode::CreateExclusive);

    EXPECT_TRUE(owner.isOwner());
    EXPECT_TRUE(owner.isCreated());
    EXPECT_EQ(owner.size(), 4096U);
    EXPECT_EQ(owner.name(), "/aw_" + seg);
    ASSERT_NE(owner.data(), nullptr);
    EXPECT_GE(owner.fd(), 0);

    const std::uint64_t payload = 0x1122334455667788ULL;
    std::memcpy(owner.data(), &payload, sizeof(payload));

    SHM<SHMType::Normal> joiner(seg, 0);
    EXPECT_FALSE(joiner.isOwner());
    EXPECT_FALSE(joiner.isCreated());
    EXPECT_EQ(joiner.size(), 4096U);

    std::uint64_t observed = 0;
    std::memcpy(&observed, joiner.data(), sizeof(observed));
    EXPECT_EQ(observed, payload);

    EXPECT_THROW(
        (SHM<SHMType::Normal>(seg, 8192, ShmOpenMode::OpenExisting)),
        std::runtime_error
    );
}

TEST(ShmNormalTest, OpenMissingFailsAndActiveOwnerBlocksSecondOwner)
{
    const std::string missing = uniqueTestName("missing");
    EXPECT_THROW((SHM<SHMType::Normal>(missing, 0)), std::system_error);

    const std::string active = uniqueTestName("active");
    SHM<SHMType::Normal> owner(active, 4096);

    try
    {
        SHM<SHMType::Normal> dup_excl(active, 4096, ShmOpenMode::CreateExclusive);
        FAIL() << "expected EEXIST for CreateExclusive";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EEXIST);
    }

    try
    {
        SHM<SHMType::Normal> dup_recover(active, 4096, ShmOpenMode::CreateOrRecover);
        FAIL() << "expected EWOULDBLOCK when live owner holds LOCK_EX";
    } catch (const std::system_error& ex)
    {
        EXPECT_TRUE(ex.code().value() == EWOULDBLOCK || ex.code().value() == EAGAIN);
    }
}

TEST(ShmNormalTest, MoveSemanticsResetMovedFrom)
{
    const std::string seg = uniqueTestName("move_test");
    SHM<SHMType::Normal> a(seg, 2048);
    const std::byte* orig_ptr = a.data();

    SHM<SHMType::Normal> b(std::move(a));
    EXPECT_EQ(a.data(), nullptr);
    EXPECT_EQ(a.size(), 0U);
    EXPECT_FALSE(a.isOwner());
    EXPECT_FALSE(a.isCreated());
    EXPECT_EQ(a.fd(), -1);

    EXPECT_EQ(b.data(), orig_ptr);
    EXPECT_EQ(b.size(), 2048U);
    EXPECT_TRUE(b.isOwner());
    EXPECT_TRUE(b.isCreated());

    const std::string seg2 = uniqueTestName("move_assign");
    SHM<SHMType::Normal> c(seg2, 1024);
    c = std::move(b);
    EXPECT_EQ(b.data(), nullptr);
    EXPECT_EQ(b.size(), 0U);
    EXPECT_FALSE(b.isOwner());
    EXPECT_EQ(c.data(), orig_ptr);
    EXPECT_EQ(c.size(), 2048U);
    EXPECT_TRUE(c.isOwner());

    SHM<SHMType::Normal>& self_ref = c;
    c = std::move(self_ref);
    EXPECT_EQ(c.data(), orig_ptr);
    EXPECT_TRUE(c.isOwner());
}

TEST(ShmNormalTest, CrashRecoveryKeepsSurvivingSubscriberMappingValid)
{
    const std::string seg = uniqueTestName("crash_recover");
    constexpr std::uint64_t kOldStamp = 0xAAAABBBBCCCCDDDDULL;
    constexpr std::uint64_t kNewStamp = 0x123456789ABCDEF0ULL;

    int ready_pipe[2] { -1, -1 };
    ASSERT_EQ(::pipe(ready_pipe), 0);

    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0)
    {
        try
        {
            (void)::close(ready_pipe[0]);
            SHM<SHMType::Normal> owner(seg, 4096, ShmOpenMode::CreateExclusive);
            std::memcpy(owner.data(), &kOldStamp, sizeof(kOldStamp));
            const char ok = 'R';
            (void)::write(ready_pipe[1], &ok, 1);
            (void)::close(ready_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        } catch (...)
        {
            ::_exit(1);
        }
    }

    (void)::close(ready_pipe[1]);
    char sig = 0;
    ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
    (void)::close(ready_pipe[0]);
    ASSERT_EQ(sig, 'R');

    SHM<SHMType::Normal> surviving_sub(seg, 0, ShmOpenMode::OpenExisting);
    std::uint64_t sub_val = 0;
    std::memcpy(&sub_val, surviving_sub.data(), sizeof(sub_val));
    EXPECT_EQ(sub_val, kOldStamp);

    /* SIGKILL leaves the /dev/shm entry orphaned while kernel releases child's LOCK_EX */
    ASSERT_EQ(::kill(child, SIGKILL), 0);
    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFSIGNALED(status));

    SHM<SHMType::Normal> recovered(seg, 4096, ShmOpenMode::CreateOrRecover);
    EXPECT_TRUE(recovered.isOwner());
    EXPECT_TRUE(recovered.isCreated());
    std::memcpy(recovered.data(), &kNewStamp, sizeof(kNewStamp));

    std::memcpy(&sub_val, surviving_sub.data(), sizeof(sub_val));
    EXPECT_EQ(sub_val, kOldStamp);

    SHM<SHMType::Normal> fresh_sub(seg, 0, ShmOpenMode::OpenExisting);
    std::uint64_t fresh_val = 0;
    std::memcpy(&fresh_val, fresh_sub.data(), sizeof(fresh_val));
    EXPECT_EQ(fresh_val, kNewStamp);
}

TEST(ShmPersistentTest, SurvivesRestartAndTakeoverPreservesBytes)
{
    ScopedTempDir tmp("test_shm_persist");
    const std::string path = std::filesystem::absolute(tmp.path() / "state.shm").string();
    constexpr std::uint64_t kMagic = 0xCAFEBABE01234567ULL;

    {
        SHM<SHMType::Persistent> first(path, 4096, ShmOpenMode::CreateExclusive);
        EXPECT_TRUE(first.isOwner());
        EXPECT_TRUE(first.isCreated());
        std::memcpy(first.data(), &kMagic, sizeof(kMagic));
    }

    EXPECT_TRUE(std::filesystem::exists(path));
    EXPECT_THROW(
        (SHM<SHMType::Persistent>(path, 4096, ShmOpenMode::CreateExclusive)),
        std::system_error
    );
    EXPECT_THROW(
        (SHM<SHMType::Persistent>(path, 8192, ShmOpenMode::CreateOrRecover)),
        std::runtime_error
    );

    SHM<SHMType::Persistent> reopened(path, 4096, ShmOpenMode::CreateOrRecover);
    EXPECT_TRUE(reopened.isOwner());
    EXPECT_FALSE(reopened.isCreated());
    EXPECT_EQ(reopened.size(), 4096U);

    SHM<SHMType::Persistent> reader(path, 0, ShmOpenMode::OpenExisting);
    EXPECT_FALSE(reader.isOwner());
    EXPECT_FALSE(reader.isCreated());

    std::uint64_t observed = 0;
    std::memcpy(&observed, reader.data(), sizeof(observed));
    EXPECT_EQ(observed, kMagic);
}

TEST(ShmAnonymousTest, MemfdSizeSealingAndForkSharing)
{
    SHM<SHMType::Anonymous> anon("fork_ring", 4096);
    EXPECT_TRUE(anon.isOwner());
    EXPECT_TRUE(anon.isCreated());
    EXPECT_EQ(anon.size(), 4096U);
    ASSERT_GE(anon.fd(), 0);

    EXPECT_EQ(::ftruncate(anon.fd(), 128), -1);
    EXPECT_EQ(errno, EPERM);
    EXPECT_EQ(::ftruncate(anon.fd(), 8192), -1);
    EXPECT_EQ(errno, EPERM);

    constexpr std::uint64_t kChildWord = 0x55AA66BB77CC88DDULL;
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0)
    {
        std::memcpy(anon.data(), &kChildWord, sizeof(kChildWord));
        ::_exit(0);
    }

    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    ASSERT_EQ(WEXITSTATUS(status), 0);

    std::uint64_t observed = 0;
    std::memcpy(&observed, anon.data(), sizeof(observed));
    EXPECT_EQ(observed, kChildWord);

    SHM<SHMType::Anonymous> unnamed("", 1024);
    EXPECT_EQ(unnamed.name(), "aw_anon");
}

TEST(ShmValidationTest, InvalidArgumentsFailFast)
{
    EXPECT_THROW((SHM<SHMType::Normal>("", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>("a/b", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>(".", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>("..", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>(std::string(260, 'x'), 4096)), std::invalid_argument);
    EXPECT_THROW(
        (SHM<SHMType::Normal>("zero_create", 0, ShmOpenMode::CreateExclusive)),
        std::invalid_argument
    );
    EXPECT_THROW((SHM<SHMType::Persistent>("/var/../escape", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>("/", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Anonymous>("zero", 0)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Anonymous>(std::string(260, 'a'), 4096)), std::invalid_argument);
    EXPECT_THROW(
        (SHM<SHMType::Anonymous>("existing", 4096, ShmOpenMode::OpenExisting)),
        std::invalid_argument
    );
}

} // namespace
