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
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <system_error>
#include <utility>

// POSIX headers
#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/osal/shm.hpp"
#include "utils.hpp"

namespace {

using mar::osal::SharedObjectIdentity;
using mar::osal::SHM;
using mar::osal::SHMOpenMode;
using mar::osal::SHMType;
using mar::test::ScopedTempDir;
using mar::test::uniqueTestName;

std::optional<SharedObjectIdentity> probeNormalShmId(std::string_view name)
{
    const std::string path = "/aw_" + std::string(name);
    const int fd = ::shm_open(path.c_str(), O_RDONLY, 0);
    if (fd == -1)
    {
        return std::nullopt;
    }
    struct stat st {};
    const int rc = ::fstat(fd, &st);
    (void)::close(fd);
    if (rc == -1 || st.st_size <= 0 || st.st_nlink == 0)
    {
        return std::nullopt;
    }
    return SharedObjectIdentity {
        static_cast<std::uint64_t>(st.st_dev),
        static_cast<std::uint64_t>(st.st_ino),
    };
}

TEST(ShmNormalTest, CreateAttachAndReadWrite)
{
    const std::string seg = uniqueTestName("normal_rw");
    SHM<SHMType::Normal> owner(seg, 4096, SHMOpenMode::CreateExclusive);

    EXPECT_TRUE(owner.isOwner());
    EXPECT_TRUE(owner.isCreated());
    EXPECT_EQ(owner.getSize(), 4096U);
    EXPECT_EQ(owner.getName(), "/aw_" + seg);
    ASSERT_NE(owner.getData(), nullptr);
    EXPECT_GE(owner.getFD(), 0);

    const std::uint64_t payload = 0x1122334455667788ULL;
    std::memcpy(owner.getData(), &payload, sizeof(payload));

    SHM<SHMType::Normal> joiner(seg, 0);
    EXPECT_FALSE(joiner.isOwner());
    EXPECT_FALSE(joiner.isCreated());
    EXPECT_EQ(joiner.getSize(), 4096U);

    std::uint64_t observed = 0;
    std::memcpy(&observed, joiner.getData(), sizeof(observed));
    EXPECT_EQ(observed, payload);

    EXPECT_THROW((SHM<SHMType::Normal>(seg, 8192, SHMOpenMode::OpenExisting)), std::runtime_error);
}

TEST(ShmNormalTest, OpenMissingFailsAndActiveOwnerBlocksSecondOwner)
{
    const std::string missing = uniqueTestName("missing");
    EXPECT_THROW((SHM<SHMType::Normal>(missing, 0)), std::system_error);

    const std::string active = uniqueTestName("active");
    SHM<SHMType::Normal> owner(active, 4096);

    try
    {
        SHM<SHMType::Normal> dup_excl(active, 4096, SHMOpenMode::CreateExclusive);
        FAIL() << "expected EEXIST for CreateExclusive";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EEXIST);
    }

    try
    {
        SHM<SHMType::Normal> dup_recover(active, 4096, SHMOpenMode::CreateOrRecover);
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
    const std::byte* orig_ptr = a.getData();

    SHM<SHMType::Normal> b(std::move(a));
    EXPECT_EQ(a.getData(), nullptr);
    EXPECT_EQ(a.getSize(), 0U);
    EXPECT_FALSE(a.isOwner());
    EXPECT_FALSE(a.isCreated());
    EXPECT_EQ(a.getFD(), -1);

    EXPECT_EQ(b.getData(), orig_ptr);
    EXPECT_EQ(b.getSize(), 2048U);
    EXPECT_TRUE(b.isOwner());
    EXPECT_TRUE(b.isCreated());

    const std::string seg2 = uniqueTestName("move_assign");
    SHM<SHMType::Normal> c(seg2, 1024);
    c = std::move(b);
    EXPECT_EQ(b.getData(), nullptr);
    EXPECT_EQ(b.getSize(), 0U);
    EXPECT_FALSE(b.isOwner());
    EXPECT_EQ(c.getData(), orig_ptr);
    EXPECT_EQ(c.getSize(), 2048U);
    EXPECT_TRUE(c.isOwner());

    SHM<SHMType::Normal>& self_ref = c;
    c = std::move(self_ref);
    EXPECT_EQ(c.getData(), orig_ptr);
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
            SHM<SHMType::Normal> owner(seg, 4096, SHMOpenMode::CreateExclusive);
            std::memcpy(owner.getData(), &kOldStamp, sizeof(kOldStamp));
            const char ok = 'R';
            if (::write(ready_pipe[1], &ok, 1) != 1)
            {
                ::_exit(1);
            }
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

    SHM<SHMType::Normal> surviving_sub(seg, 0, SHMOpenMode::OpenExisting);
    std::uint64_t sub_val = 0;
    std::memcpy(&sub_val, surviving_sub.getData(), sizeof(sub_val));
    EXPECT_EQ(sub_val, kOldStamp);

    /* SIGKILL leaves the /dev/shm entry orphaned while kernel releases child's LOCK_EX */
    ASSERT_EQ(::kill(child, SIGKILL), 0);
    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFSIGNALED(status));

    SHM<SHMType::Normal> recovered(seg, 4096, SHMOpenMode::CreateOrRecover);
    EXPECT_TRUE(recovered.isOwner());
    EXPECT_TRUE(recovered.isCreated());
    std::memcpy(recovered.getData(), &kNewStamp, sizeof(kNewStamp));

    std::memcpy(&sub_val, surviving_sub.getData(), sizeof(sub_val));
    EXPECT_EQ(sub_val, kOldStamp);

    SHM<SHMType::Normal> fresh_sub(seg, 0, SHMOpenMode::OpenExisting);
    std::uint64_t fresh_val = 0;
    std::memcpy(&fresh_val, fresh_sub.getData(), sizeof(fresh_val));
    EXPECT_EQ(fresh_val, kNewStamp);
}

TEST(ShmPersistentTest, SurvivesRestartAndTakeoverPreservesBytes)
{
    ScopedTempDir tmp("test_shm_persist");
    const std::string path = std::filesystem::absolute(tmp.path() / "state.shm").string();
    constexpr std::uint64_t kMagic = 0xCAFEBABE01234567ULL;

    {
        SHM<SHMType::Persistent> first(path, 4096, SHMOpenMode::CreateExclusive);
        EXPECT_TRUE(first.isOwner());
        EXPECT_TRUE(first.isCreated());
        std::memcpy(first.getData(), &kMagic, sizeof(kMagic));
    }

    EXPECT_TRUE(std::filesystem::exists(path));
    EXPECT_THROW(
        (SHM<SHMType::Persistent>(path, 4096, SHMOpenMode::CreateExclusive)),
        std::system_error
    );
    EXPECT_THROW(
        (SHM<SHMType::Persistent>(path, 8192, SHMOpenMode::CreateOrRecover)),
        std::runtime_error
    );

    SHM<SHMType::Persistent> reopened(path, 4096, SHMOpenMode::CreateOrRecover);
    EXPECT_TRUE(reopened.isOwner());
    EXPECT_FALSE(reopened.isCreated());
    EXPECT_EQ(reopened.getSize(), 4096U);

    SHM<SHMType::Persistent> reader(path, 0, SHMOpenMode::OpenExisting);
    EXPECT_FALSE(reader.isOwner());
    EXPECT_FALSE(reader.isCreated());

    std::uint64_t observed = 0;
    std::memcpy(&observed, reader.getData(), sizeof(observed));
    EXPECT_EQ(observed, kMagic);
}

TEST(ShmAnonymousTest, MemfdSizeSealingAndForkSharing)
{
    SHM<SHMType::Anonymous> anon("fork_ring", 4096);
    EXPECT_TRUE(anon.isOwner());
    EXPECT_TRUE(anon.isCreated());
    EXPECT_EQ(anon.getSize(), 4096U);
    ASSERT_GE(anon.getFD(), 0);

    EXPECT_EQ(::ftruncate(anon.getFD(), 128), -1);
    EXPECT_EQ(errno, EPERM);
    EXPECT_EQ(::ftruncate(anon.getFD(), 8192), -1);
    EXPECT_EQ(errno, EPERM);

    constexpr std::uint64_t kChildWord = 0x55AA66BB77CC88DDULL;
    const pid_t child = ::fork();
    ASSERT_GE(child, 0);
    if (child == 0)
    {
        std::memcpy(anon.getData(), &kChildWord, sizeof(kChildWord));
        ::_exit(0);
    }

    int status = 0;
    ASSERT_EQ(::waitpid(child, &status, 0), child);
    ASSERT_TRUE(WIFEXITED(status));
    ASSERT_EQ(WEXITSTATUS(status), 0);

    std::uint64_t observed = 0;
    std::memcpy(&observed, anon.getData(), sizeof(observed));
    EXPECT_EQ(observed, kChildWord);

    SHM<SHMType::Anonymous> unnamed("", 1024);
    EXPECT_EQ(unnamed.getName(), "aw_anon");
}

TEST(ShmValidationTest, InvalidArgumentsFailFast)
{
    EXPECT_THROW((SHM<SHMType::Normal>("", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>(std::string("a\0b", 3U), 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>("a/b", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>(".", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>("..", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Normal>(std::string(260, 'x'), 4096)), std::invalid_argument);
    EXPECT_THROW(
        (SHM<SHMType::Normal>("too_big", std::numeric_limits<std::size_t>::max())),
        std::invalid_argument
    );
    EXPECT_THROW(
        (SHM<SHMType::Normal>("zero_create", 0, SHMOpenMode::CreateExclusive)),
        std::invalid_argument
    );
    EXPECT_THROW((SHM<SHMType::Persistent>("", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>(std::string("p\0q", 3U), 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>("/var/../escape", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>("/var/escape/..", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>("/dir/", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>("/", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>("bad/bare", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>(".", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Persistent>("..", 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Anonymous>("zero", 0)), std::invalid_argument);
    EXPECT_THROW(
        (SHM<SHMType::Anonymous>("zero_create", 0, SHMOpenMode::CreateExclusive)),
        std::invalid_argument
    );
    EXPECT_THROW((SHM<SHMType::Anonymous>(std::string("x\0y", 3U), 4096)), std::invalid_argument);
    EXPECT_THROW((SHM<SHMType::Anonymous>(std::string(260, 'a'), 4096)), std::invalid_argument);
    EXPECT_THROW(
        (SHM<SHMType::Anonymous>("existing", 4096, SHMOpenMode::OpenExisting)),
        std::invalid_argument
    );
    EXPECT_THROW(
        (SHM<SHMType::Normal>("bad_mode", 4096, static_cast<SHMOpenMode>(99))),
        std::invalid_argument
    );
}

TEST(ShmPersistentTest, BareNameEmptyFileRecoveryAndMovedStateChecks)
{
    /* Bare name maps under /var/tmp/aw_<name> */
    const std::string bare = uniqueTestName("persist_bare");
    const std::string expected_path = "/var/tmp/aw_" + bare;
    {
        SHM<SHMType::Persistent> bare_seg(bare, 4096, SHMOpenMode::CreateExclusive);
        EXPECT_EQ(bare_seg.getName(), expected_path);
        EXPECT_TRUE(bare_seg.isOwner());
        EXPECT_TRUE(bare_seg.isCreated());
        EXPECT_FALSE(bare_seg.isBackingUnlinked());
        EXPECT_FALSE(bare_seg.isBackingReplaced());
        const SHM<SHMType::Persistent>& const_ref = bare_seg;
        EXPECT_NE(const_ref.getData(), nullptr);
    }
    (void)::unlink(expected_path.c_str());

    /* Zero-byte persistent file: OpenExisting times out with EINVAL, tryOpenExisting returns
     * nullopt, and CreateOrRecover truncates and claims ownership */
    ScopedTempDir tmp("test_shm_empty_recover");
    const std::string empty_path = std::filesystem::absolute(tmp.path() / "empty.shm").string();
    const int fd = ::open(empty_path.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    ASSERT_GE(fd, 0);
    (void)::close(fd);

    EXPECT_FALSE(SHM<SHMType::Persistent>::tryOpenExisting(empty_path, 64U).has_value());
    try
    {
        SHM<SHMType::Persistent> open_empty(empty_path, 0, SHMOpenMode::OpenExisting);
        FAIL() << "expected EINVAL on empty persistent file";
    } catch (const std::system_error& ex)
    {
        EXPECT_EQ(ex.code().value(), EINVAL);
    }

    {
        SHM<SHMType::Persistent> recovered(empty_path, 4096, SHMOpenMode::CreateOrRecover);
        EXPECT_TRUE(recovered.isOwner());
        EXPECT_TRUE(recovered.isCreated());
        EXPECT_EQ(recovered.getSize(), 4096U);

        /* Unlinking while mapped triggers isBackingUnlinked() and isBackingReplaced() */
        ASSERT_EQ(::unlink(empty_path.c_str()), 0);
        EXPECT_TRUE(recovered.isBackingUnlinked());
        EXPECT_TRUE(recovered.isBackingReplaced());
    }

    /* Moved-from Normal handle and Anonymous handle queries */
    SHM<SHMType::Normal> moved_src(uniqueTestName("moved_checks"), 4096);
    SHM<SHMType::Normal> moved_dst(std::move(moved_src));
    EXPECT_TRUE(moved_src.isBackingUnlinked());
    EXPECT_TRUE(moved_src.isBackingReplaced());
    EXPECT_FALSE(moved_src.tryLockRange(0U, 1U));
    EXPECT_FALSE(moved_src.unlockRange(0U, 1U));
    EXPECT_FALSE(moved_src.isRangeLocked(0U, 1U));
    EXPECT_FALSE(moved_dst.isRangeLocked(0U, 0U));
    EXPECT_FALSE(moved_dst.isRangeLocked(std::numeric_limits<std::size_t>::max(), 1U));
    EXPECT_FALSE(moved_dst.tryLockRange(
        static_cast<std::size_t>(std::numeric_limits<off_t>::max()),
        2U
    ));

    SHM<SHMType::Anonymous> anon("anon_checks", 4096);
    EXPECT_FALSE(anon.isBackingUnlinked());
    EXPECT_FALSE(anon.isBackingReplaced());
    EXPECT_FALSE(SHM<SHMType::Anonymous>::tryOpenExisting("anon_checks", 64U).has_value());
}

TEST(ShmNormalTest, IdentityProbeNonBlockingAttachAndOfdRangeLocks)
{
    const std::string seg = uniqueTestName("identity_ofd");
    EXPECT_FALSE(probeNormalShmId(seg).has_value());
    EXPECT_FALSE(SHM<SHMType::Normal>::tryOpenExisting(seg, 64U).has_value());
    EXPECT_THROW((void)SHM<SHMType::Normal>::tryOpenExisting("bad/name"), std::invalid_argument);

    SharedObjectIdentity first_id {};
    {
        SHM<SHMType::Normal> owner(seg, 4096, SHMOpenMode::CreateExclusive);
        first_id = owner.getID();
        EXPECT_TRUE(first_id.valid());
        EXPECT_FALSE(owner.isBackingUnlinked());
        EXPECT_FALSE(owner.isBackingReplaced());

        const auto probed = probeNormalShmId(seg);
        ASSERT_TRUE(probed.has_value());
        EXPECT_EQ(*probed, first_id);

        EXPECT_FALSE(SHM<SHMType::Normal>::tryOpenExisting(seg, 8192U).has_value());
        auto attached = SHM<SHMType::Normal>::tryOpenExisting(seg, 4096U);
        ASSERT_TRUE(attached.has_value());
        EXPECT_EQ(attached->getID(), first_id);
        EXPECT_FALSE(attached->isOwner());

        /* independent mappings in the same process conflict on OFD byte locks */
        EXPECT_FALSE(attached->isRangeLocked(191U, 1U));
        EXPECT_TRUE(owner.tryLockRange(191U, 1U));
        EXPECT_TRUE(attached->isRangeLocked(191U, 1U));
        EXPECT_FALSE(attached->tryLockRange(191U, 1U));
        EXPECT_TRUE(attached->tryLockRange(192U, 1U));
        EXPECT_TRUE(owner.isRangeLocked(192U, 1U));
        EXPECT_FALSE(owner.tryLockRange(192U, 1U));
        EXPECT_FALSE(owner.tryLockRange(0U, 0U));
        EXPECT_THROW(owner.lockRange(0U, 0U), std::invalid_argument);
        EXPECT_TRUE(attached->unlockRange(192U, 1U));
        EXPECT_FALSE(owner.isRangeLocked(192U, 1U));
        EXPECT_TRUE(owner.tryLockRange(192U, 1U));
        EXPECT_TRUE(owner.unlockRange(192U, 1U));
        EXPECT_TRUE(owner.unlockRange(191U, 1U));

        /* blocking lockRange() validates moved-from handles and waits until peer unlocks */
        {
            SHM<SHMType::Normal> moved_src(uniqueTestName("lock_moved"), 4096);
            SHM<SHMType::Normal> moved_dst(std::move(moved_src));
            EXPECT_THROW(moved_src.lockRange(0U, 1U), std::invalid_argument);
        }
        ASSERT_NO_THROW(owner.lockRange(193U, 1U));
        EXPECT_TRUE(attached->isRangeLocked(193U, 1U));
        EXPECT_FALSE(attached->tryLockRange(193U, 1U));
        EXPECT_TRUE(owner.unlockRange(193U, 1U));

        int block_pipe[2] { -1, -1 };
        ASSERT_EQ(::pipe(block_pipe), 0);
        const pid_t holder = ::fork();
        ASSERT_GE(holder, 0);
        if (holder == 0)
        {
            (void)::close(block_pipe[0]);
            (void)::close(owner.getFD());
            (void)::close(attached->getFD());
            auto child_shm = SHM<SHMType::Normal>::tryOpenExisting(seg, 4096U);
            if (!child_shm)
            {
                ::_exit(2);
            }
            try
            {
                child_shm->lockRange(194U, 1U);
            } catch (...)
            {
                ::_exit(3);
            }
            const char ok = 'B';
            if (::write(block_pipe[1], &ok, 1) != 1)
            {
                ::_exit(4);
            }
            (void)::close(block_pipe[1]);
            ::usleep(15000);
            (void)child_shm->unlockRange(194U, 1U);
            ::_exit(0);
        }

        (void)::close(block_pipe[1]);
        char block_sig = 0;
        ASSERT_EQ(::read(block_pipe[0], &block_sig, 1), 1);
        (void)::close(block_pipe[0]);
        ASSERT_EQ(block_sig, 'B');
        EXPECT_FALSE(owner.tryLockRange(194U, 1U));
        ASSERT_NO_THROW(owner.lockRange(194U, 1U));
        EXPECT_TRUE(owner.unlockRange(194U, 1U));
        int holder_st = 0;
        ASSERT_EQ(::waitpid(holder, &holder_st, 0), holder);
        ASSERT_TRUE(WIFEXITED(holder_st));
        EXPECT_EQ(WEXITSTATUS(holder_st), 0);

        /* cross-process OFD lock survives SIGSTOP and releases immediately on SIGKILL */
        int ready_pipe[2] { -1, -1 };
        ASSERT_EQ(::pipe(ready_pipe), 0);
        const pid_t child = ::fork();
        ASSERT_GE(child, 0);
        if (child == 0)
        {
            (void)::close(ready_pipe[0]);
            (void)::close(owner.getFD());
            (void)::close(attached->getFD());
            auto child_shm = SHM<SHMType::Normal>::tryOpenExisting(seg, 4096U);
            if (!child_shm || !child_shm->tryLockRange(195U, 1U))
            {
                ::_exit(2);
            }
            const char ok = 'L';
            if (::write(ready_pipe[1], &ok, 1) != 1)
            {
                ::_exit(2);
            }
            (void)::close(ready_pipe[1]);
            for (;;)
            {
                ::pause();
            }
        }

        (void)::close(ready_pipe[1]);
        char sig = 0;
        ASSERT_EQ(::read(ready_pipe[0], &sig, 1), 1);
        (void)::close(ready_pipe[0]);
        ASSERT_EQ(sig, 'L');

        EXPECT_TRUE(owner.isRangeLocked(195U, 1U));
        EXPECT_FALSE(owner.tryLockRange(195U, 1U));

        ASSERT_EQ(::kill(child, SIGSTOP), 0);
        int st = 0;
        ASSERT_EQ(::waitpid(child, &st, WUNTRACED), child);
        ASSERT_TRUE(WIFSTOPPED(st));
        EXPECT_TRUE(owner.isRangeLocked(195U, 1U));
        EXPECT_FALSE(owner.tryLockRange(195U, 1U));

        ASSERT_EQ(::kill(child, SIGKILL), 0);
        bool unlocked_before_reap = false;
        for (int i = 0; i < 200; ++i)
        {
            if (owner.tryLockRange(195U, 1U))
            {
                unlocked_before_reap = true;
                EXPECT_TRUE(owner.unlockRange(195U, 1U));
                break;
            }
            ::usleep(1000);
        }
        EXPECT_TRUE(unlocked_before_reap);
        ASSERT_EQ(::waitpid(child, &st, 0), child);
        ASSERT_TRUE(WIFSIGNALED(st));
        EXPECT_EQ(WTERMSIG(st), SIGKILL);

        /* unlink + recreate yields distinct identity and marks old mapping replaced */
        SHM<SHMType::Normal> old_reader(seg, 0, SHMOpenMode::OpenExisting);
        owner = SHM<SHMType::Normal>(uniqueTestName("identity_dummy"), 4096);
        EXPECT_TRUE(old_reader.isBackingUnlinked());
        EXPECT_TRUE(old_reader.isBackingReplaced());

        SHM<SHMType::Normal> replacement(seg, 4096, SHMOpenMode::CreateExclusive);
        EXPECT_TRUE(replacement.getID().valid());
        EXPECT_NE(replacement.getID(), first_id);
        EXPECT_TRUE(old_reader.isBackingReplaced());
    }
}

} // namespace
