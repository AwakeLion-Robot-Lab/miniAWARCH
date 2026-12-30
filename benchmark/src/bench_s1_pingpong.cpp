#include "common.hpp"

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <memory>
#include <string>
#include <system_error>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>
#include <zmq.h>

#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"

using mar::comm::ReceivePolicy;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::Subscriber;

namespace {

std::string sockDir()
{
    return bench::scratchDir() + "/s";
}

std::string metricsPath(const std::string& tag)
{
    return bench::scratchDir() + "/s1_ru_" + tag + ".txt";
}

std::size_t warmupForSize(std::size_t sz, bool slow_transport) noexcept
{
    if (sz >= 1024U * 1024U)
    {
        return slow_transport ? 200U : 500U;
    }
    return 2000U;
}

std::size_t itersForSize(std::size_t sz, bool slow_transport) noexcept
{
    if (sz >= 1024U * 1024U)
    {
        return slow_transport ? 1000U : 5000U;
    }
    if (slow_transport)
    {
        return 20000U;
    }
    return 50000U;
}

// ============================================================================
// 1. miniAWARCH comm::ipc Ping-Pong Full RTT (Inline <= 64B, RawPool > 64B)
// ============================================================================
template<std::size_t N>
void runMiniAwarchInitiator(
    const std::string& exe_path,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool force_value_copy
)
{
    using Msg = bench::PodPayload<N>;
    const std::string topic_ab = "bench/s1_" + tag + "_ab";
    const std::string topic_ba = "bench/s1_" + tag + "_ba";
    const std::string mpath = metricsPath(tag);

    bench::pinToCore(0);
    Publisher<Msg> pub_ab(topic_ab);

    pid_t child = bench::spawnSelf(
        exe_path,
        {
            "--worker",
            force_value_copy ? "miniawarch_copy" : "miniawarch",
            std::to_string(N),
            tag,
            std::to_string(warmup),
            std::to_string(iters),
            mpath,
        }
    );

    std::unique_ptr<Subscriber<Msg>> sub_ba;
    for (int attempt = 0; attempt < 5000; ++attempt)
    {
        try
        {
            sub_ba = std::make_unique<Subscriber<Msg>>(topic_ba, ReceivePolicy::Sequential);
            break;
        }
        catch (const std::system_error& err)
        {
            if (err.code().value() != ENOENT)
            {
                throw;
            }
            ::usleep(1000);
        }
    }
    if (!sub_ba)
    {
        throw std::runtime_error("miniAWARCH S1: failed to attach to responder topic_ba");
    }

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};

    if (N <= 64U || force_value_copy)
    {
        auto tx = std::make_unique<Msg>();
        auto rx = std::make_unique<Msg>();
        std::memset(static_cast<void*>(tx.get()), 0xA5, sizeof(Msg));
        std::memset(static_cast<void*>(rx.get()), 0, sizeof(Msg));

        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
                t_start_all = bench::nowNs();
            }
            tx->seq = i;
            if constexpr (N > 16U)
            {
                tx->data[N - 17U] = static_cast<std::uint8_t>(i & 0xFFU);
            }
            const std::uint64_t t0 = bench::nowNs();
            tx->send_ns = t0;
            std::uint32_t spin = 0;
            while (!pub_ab.publish(*tx))
            {
                if ((++spin & 0xFFFFFU) == 0U)
                {
                    bench::checkChildAlive(child, "miniawarch_s1_pub");
                }
                bench::cpuPause();
            }
            spin = 0;
            while (!sub_ba->subscribe(*rx))
            {
                if ((++spin & 0xFFFFFU) == 0U)
                {
                    bench::checkChildAlive(child, "miniawarch_s1_sub");
                }
                bench::cpuPause();
            }
            const std::uint64_t t1 = bench::nowNs();
            if (rx->seq != i)
            {
                throw std::runtime_error("miniAWARCH S1 sequence mismatch");
            }
            if constexpr (N > 16U)
            {
                if (rx->data[N - 17U] != static_cast<std::uint8_t>(i & 0xFFU))
                {
                    throw std::runtime_error("miniAWARCH S1 tail mismatch");
                }
            }
            if (i > warmup)
            {
                samples.push_back(t1 - t0);
            }
        }
    }
    else
    {
        if constexpr (N > 64U)
        {
            for (std::size_t i = 1; i <= total; ++i)
            {
                if (i == warmup + 1U)
                {
                    ru_start = bench::readRusage();
                    t_start_all = bench::nowNs();
                }
                const std::uint64_t t0 = bench::nowNs();
                auto wh = pub_ab.tryLoan();
                std::uint32_t spin = 0;
                while (!wh.has_value())
                {
                    if ((++spin & 0xFFFFFU) == 0U)
                    {
                        bench::checkChildAlive(child, "miniawarch_s1_loan");
                    }
                    bench::cpuPause();
                    wh = pub_ab.tryLoan();
                }
                auto* p = wh->template as<Msg>();
                if (i <= warmup)
                {
                    for (std::size_t off = 0; off < N - 16U; off += 4096U)
                    {
                        p->data[off] = static_cast<std::uint8_t>(i & 0xFFU);
                    }
                }
                p->seq = i;
                p->send_ns = t0;
                p->data[N - 17U] = static_cast<std::uint8_t>(i & 0xFFU);
                if (!pub_ab.publish(std::move(*wh)))
                {
                    throw std::runtime_error("miniAWARCH RawPool S1 publish failed");
                }

                auto rh = sub_ba->tryBorrow();
                spin = 0;
                while (!rh.has_value())
                {
                    if ((++spin & 0xFFFFFU) == 0U)
                    {
                        bench::checkChildAlive(child, "miniawarch_s1_borrow");
                    }
                    bench::cpuPause();
                    rh = sub_ba->tryBorrow();
                }
                const auto* rp = rh->template as<Msg>();
                const std::uint64_t rx_seq = rp->seq;
                const std::uint8_t rx_tail = rp->data[N - 17U];
                rh.reset();
                const std::uint64_t t1 = bench::nowNs();
                if (rx_seq != i || rx_tail != static_cast<std::uint8_t>(i & 0xFFU))
                {
                    throw std::runtime_error("miniAWARCH RawPool S1 sequence mismatch");
                }
                if (i > warmup)
                {
                    samples.push_back(t1 - t0);
                }
            }
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    bench::waitChildOrThrow(child, "miniawarch_s1");
    const auto sub_ru = bench::readRusageFile(mpath);

    bench::CsvRow row {};
    row.scenario = "S1_PingPong_RTT";
    row.transport = (N > 64U && force_value_copy) ? "miniAWARCH_ipc_copy" : "miniAWARCH_ipc";
    row.mode = (N <= 64U) ? "Inline" : (force_value_copy ? "RawPool_ValueCopy" : "RawPool_ZeroCopy");
    row.payload_bytes = N;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, t_end_all - t_start_all);
    row.dropped = pub_ab.getDroppedCount();
    row.missed = sub_ba->getMissedCount();
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = (N <= 64U) ? "Inline_Ring" : "RawPool_SHM";
    bench::printCsvRow(row);
}

template<std::size_t N>
void runMiniAwarchWorker(
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool force_value_copy,
    const std::string& mpath
)
{
    using Msg = bench::PodPayload<N>;
    const std::string topic_ab = "bench/s1_" + tag + "_ab";
    const std::string topic_ba = "bench/s1_" + tag + "_ba";

    bench::pinToCore(1);
    Subscriber<Msg> sub_ab(topic_ab, ReceivePolicy::Sequential);
    Publisher<Msg> pub_ba(topic_ba);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};

    if (N <= 64U || force_value_copy)
    {
        auto rx = std::make_unique<Msg>();
        std::memset(static_cast<void*>(rx.get()), 0, sizeof(Msg));
        for (std::size_t i = 1; i <= total; ++i)
        {
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
            }
            while (!sub_ab.subscribe(*rx))
            {
                bench::cpuPause();
            }
            while (!pub_ba.publish(*rx))
            {
                bench::cpuPause();
            }
        }
    }
    else
    {
        if constexpr (N > 64U)
        {
            for (std::size_t i = 1; i <= total; ++i)
            {
                if (i == warmup + 1U)
                {
                    ru_start = bench::readRusage();
                }
                auto rh = sub_ab.tryBorrow();
                while (!rh.has_value())
                {
                    bench::cpuPause();
                    rh = sub_ab.tryBorrow();
                }
                const auto* rp = rh->template as<Msg>();
                const std::uint64_t seq = rp->seq;
                const std::uint64_t send_ns = rp->send_ns;
                const std::uint8_t tail = rp->data[N - 17U];
                rh.reset();

                auto wh = pub_ba.tryLoan();
                while (!wh.has_value())
                {
                    bench::cpuPause();
                    wh = pub_ba.tryLoan();
                }
                auto* wp = wh->template as<Msg>();
                if (i <= warmup)
                {
                    for (std::size_t off = 0; off < N - 16U; off += 4096U)
                    {
                        wp->data[off] = tail;
                    }
                }
                wp->seq = seq;
                wp->send_ns = send_ns;
                wp->data[N - 17U] = tail;
                if (!pub_ba.publish(std::move(*wh)))
                {
                    throw std::runtime_error("miniAWARCH worker publish failed");
                }
            }
        }
    }
    bench::writeRusageFile(mpath, bench::diffRusage(ru_start, bench::readRusage()));
}

// ============================================================================
// 2. Raw /dev/shm Atomic Seqlock Ping-Pong Full RTT (Hardware Lower Bound)
// ============================================================================
struct alignas(64) RawShmControl {
    alignas(64) std::atomic<std::uint64_t> seq_ab { 0 };
    alignas(64) std::atomic<std::uint64_t> seq_ba { 0 };
    alignas(64) std::atomic<std::uint64_t> ready { 0 };
};

void runRawShmInitiator(
    const std::string& exe_path,
    std::size_t payload_bytes,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    bench::pinToCore(0);
    const std::string shm_name = "/bench_raw_s1_" + tag;
    const std::string mpath = metricsPath("raw_" + tag);
    ::shm_unlink(shm_name.c_str());

    const std::size_t slot_stride = ((payload_bytes + 63U) / 64U) * 64U;
    const std::size_t total_bytes = sizeof(RawShmControl) + 2U * slot_stride;

    int fd = ::shm_open(shm_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error(std::string("shm_open failed: ") + std::strerror(errno));
    }
    if (::ftruncate(fd, static_cast<off_t>(total_bytes)) != 0)
    {
        ::close(fd);
        ::shm_unlink(shm_name.c_str());
        throw std::runtime_error("ftruncate failed");
    }
    void* mem = ::mmap(nullptr, total_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        ::shm_unlink(shm_name.c_str());
        throw std::runtime_error("mmap failed");
    }
    std::memset(mem, 0, total_bytes);
    auto* ctrl = new (mem) RawShmControl();
    auto* buf_ab = reinterpret_cast<std::uint8_t*>(mem) + sizeof(RawShmControl);
    auto* buf_ba = buf_ab + slot_stride;

    pid_t child = bench::spawnSelf(
        exe_path,
        {
            "--worker",
            "raw_shm",
            std::to_string(payload_bytes),
            tag,
            std::to_string(warmup),
            std::to_string(iters),
            mpath,
        }
    );

    while (ctrl->ready.load(std::memory_order_acquire) == 0ULL)
    {
        bench::cpuPause();
    }

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);
    std::vector<std::uint8_t> local_tx(payload_bytes, 0x5A);
    std::vector<std::uint8_t> local_rx(payload_bytes, 0);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};
    std::uint64_t expected_ba = 0;

    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start_all = bench::nowNs();
        }
        const std::uint64_t t0 = bench::nowNs();
        const std::uint64_t s = ctrl->seq_ab.load(std::memory_order_relaxed);
        ctrl->seq_ab.store(s + 1ULL, std::memory_order_release);
        if (payload_bytes <= 64U)
        {
            std::memcpy(local_tx.data(), &i, sizeof(i));
            std::memcpy(buf_ab, local_tx.data(), payload_bytes);
        }
        else
        {
            std::memcpy(buf_ab, &i, sizeof(i));
            buf_ab[payload_bytes - 1U] = static_cast<std::uint8_t>(i & 0xFFU);
        }
        ctrl->seq_ab.store(s + 2ULL, std::memory_order_release);

        expected_ba += 2ULL;
        std::uint64_t rx_seq = 0;
        std::uint8_t rx_tail = 0;
        for (;;)
        {
            const std::uint64_t s1 = ctrl->seq_ba.load(std::memory_order_acquire);
            if (s1 != expected_ba || (s1 & 1ULL) != 0ULL)
            {
                bench::cpuPause();
                continue;
            }
            if (payload_bytes <= 64U)
            {
                std::memcpy(local_rx.data(), buf_ba, payload_bytes);
                std::memcpy(&rx_seq, local_rx.data(), sizeof(rx_seq));
            }
            else
            {
                std::memcpy(&rx_seq, buf_ba, sizeof(rx_seq));
                rx_tail = buf_ba[payload_bytes - 1U];
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint64_t s2 = ctrl->seq_ba.load(std::memory_order_relaxed);
            if (s1 == s2)
            {
                break;
            }
        }
        const std::uint64_t t1 = bench::nowNs();
        if (rx_seq != i || (payload_bytes > 64U && rx_tail != static_cast<std::uint8_t>(i & 0xFFU)))
        {
            throw std::runtime_error("raw_shm S1 sequence mismatch");
        }
        if (i > warmup)
        {
            samples.push_back(t1 - t0);
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    bench::waitChildOrThrow(child, "raw_shm_s1");
    const auto sub_ru = bench::readRusageFile(mpath);
    ::munmap(mem, total_bytes);
    ::shm_unlink(shm_name.c_str());

    bench::CsvRow row {};
    row.scenario = "S1_PingPong_RTT";
    row.transport = "raw_shm_seqlock";
    row.mode = (payload_bytes <= 64U) ? "Seqlock_Copy" : "Seqlock_ZeroCopySlot";
    row.payload_bytes = payload_bytes;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, t_end_all - t_start_all);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = "hardware_shm_floor";
    bench::printCsvRow(row);
}

void runRawShmWorker(
    std::size_t payload_bytes,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    const std::string& mpath
)
{
    bench::pinToCore(1);
    const std::string shm_name = "/bench_raw_s1_" + tag;
    const std::size_t slot_stride = ((payload_bytes + 63U) / 64U) * 64U;
    const std::size_t total_bytes = sizeof(RawShmControl) + 2U * slot_stride;

    int fd = ::shm_open(shm_name.c_str(), O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("worker shm_open failed");
    }
    void* mem = ::mmap(nullptr, total_bytes, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        throw std::runtime_error("worker mmap failed");
    }
    auto* ctrl = reinterpret_cast<RawShmControl*>(mem);
    auto* buf_ab = reinterpret_cast<std::uint8_t*>(mem) + sizeof(RawShmControl);
    auto* buf_ba = buf_ab + slot_stride;

    std::vector<std::uint8_t> local(payload_bytes, 0);
    ctrl->ready.store(1ULL, std::memory_order_release);

    const std::size_t total = warmup + iters;
    std::uint64_t expected_ab = 0;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        expected_ab += 2ULL;
        std::uint64_t rx_seq = 0;
        std::uint8_t rx_tail = 0;
        for (;;)
        {
            const std::uint64_t s1 = ctrl->seq_ab.load(std::memory_order_acquire);
            if (s1 != expected_ab || (s1 & 1ULL) != 0ULL)
            {
                bench::cpuPause();
                continue;
            }
            if (payload_bytes <= 64U)
            {
                std::memcpy(local.data(), buf_ab, payload_bytes);
            }
            else
            {
                std::memcpy(&rx_seq, buf_ab, sizeof(rx_seq));
                rx_tail = buf_ab[payload_bytes - 1U];
            }
            std::atomic_thread_fence(std::memory_order_acquire);
            const std::uint64_t s2 = ctrl->seq_ab.load(std::memory_order_relaxed);
            if (s1 == s2)
            {
                break;
            }
        }

        const std::uint64_t s = ctrl->seq_ba.load(std::memory_order_relaxed);
        ctrl->seq_ba.store(s + 1ULL, std::memory_order_release);
        if (payload_bytes <= 64U)
        {
            std::memcpy(buf_ba, local.data(), payload_bytes);
        }
        else
        {
            std::memcpy(buf_ba, &rx_seq, sizeof(rx_seq));
            buf_ba[payload_bytes - 1U] = rx_tail;
        }
        ctrl->seq_ba.store(s + 2ULL, std::memory_order_release);
    }

    bench::writeRusageFile(mpath, bench::diffRusage(ru_start, bench::readRusage()));
    ::munmap(mem, total_bytes);
}

// ============================================================================
// 3. AF_UNIX (SOCK_SEQPACKET <= 64 KiB, SOCK_STREAM >= 1 MiB) Full RTT
// ============================================================================
void sendAll(int fd, const void* buf, std::size_t len, bool seqpacket)
{
    const auto* p = static_cast<const std::uint8_t*>(buf);
    if (seqpacket)
    {
        ssize_t n = ::send(fd, p, len, 0);
        if (n != static_cast<ssize_t>(len))
        {
            throw std::runtime_error(std::string("AF_UNIX seqpacket send failed: ") + std::strerror(errno));
        }
        return;
    }
    std::size_t sent = 0;
    while (sent < len)
    {
        ssize_t n = ::send(fd, p + sent, len - sent, 0);
        if (n < 0)
        {
            if (errno == EINTR) continue;
            throw std::runtime_error(std::string("AF_UNIX stream send failed: ") + std::strerror(errno));
        }
        sent += static_cast<std::size_t>(n);
    }
}

void recvAll(int fd, void* buf, std::size_t len, bool seqpacket)
{
    auto* p = static_cast<std::uint8_t*>(buf);
    if (seqpacket)
    {
        ssize_t n = ::recv(fd, p, len, 0);
        if (n != static_cast<ssize_t>(len))
        {
            throw std::runtime_error(std::string("AF_UNIX seqpacket recv failed: ") + std::strerror(errno));
        }
        return;
    }
    std::size_t recvd = 0;
    while (recvd < len)
    {
        ssize_t n = ::recv(fd, p + recvd, len - recvd, 0);
        if (n < 0)
        {
            if (errno == EINTR) continue;
            throw std::runtime_error(std::string("AF_UNIX stream recv failed: ") + std::strerror(errno));
        }
        if (n == 0)
        {
            throw std::runtime_error("AF_UNIX stream peer closed");
        }
        recvd += static_cast<std::size_t>(n);
    }
}

void runAfUnixInitiator(
    const std::string& exe_path,
    std::size_t payload_bytes,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    bench::pinToCore(0);
    const bool use_seqpacket = (payload_bytes <= 65536U);
    const int sock_type = use_seqpacket ? SOCK_SEQPACKET : SOCK_STREAM;
    const std::string sock_path = sockDir() + "/u_" + tag + ".sock";
    const std::string mpath = metricsPath("unix_" + tag);
    ::unlink(sock_path.c_str());

    int listen_fd = ::socket(AF_UNIX, sock_type, 0);
    if (listen_fd < 0)
    {
        throw std::runtime_error("AF_UNIX socket failed");
    }
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sock_path.c_str(), sizeof(addr.sun_path) - 1U);
    if (::bind(listen_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        ::close(listen_fd);
        throw std::runtime_error(std::string("AF_UNIX bind failed: ") + std::strerror(errno));
    }
    if (::listen(listen_fd, 1) != 0)
    {
        ::close(listen_fd);
        ::unlink(sock_path.c_str());
        throw std::runtime_error("AF_UNIX listen failed");
    }

    pid_t child = bench::spawnSelf(
        exe_path,
        {
            "--worker",
            "af_unix",
            std::to_string(payload_bytes),
            tag,
            std::to_string(warmup),
            std::to_string(iters),
            mpath,
        }
    );

    int conn_fd = ::accept(listen_fd, nullptr, nullptr);
    ::close(listen_fd);
    if (conn_fd < 0)
    {
        ::unlink(sock_path.c_str());
        throw std::runtime_error("AF_UNIX accept failed");
    }
    if (use_seqpacket)
    {
        const int buf_sz = 262144;
        (void)::setsockopt(conn_fd, SOL_SOCKET, SO_SNDBUF, &buf_sz, sizeof(buf_sz));
        (void)::setsockopt(conn_fd, SOL_SOCKET, SO_RCVBUF, &buf_sz, sizeof(buf_sz));
    }

    std::vector<std::uint8_t> tx(payload_bytes, 0xAB);
    std::vector<std::uint8_t> rx(payload_bytes, 0);
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start_all = bench::nowNs();
        }
        std::memcpy(tx.data(), &i, sizeof(i));
        const std::uint64_t t0 = bench::nowNs();
        sendAll(conn_fd, tx.data(), payload_bytes, use_seqpacket);
        recvAll(conn_fd, rx.data(), payload_bytes, use_seqpacket);
        const std::uint64_t t1 = bench::nowNs();
        std::uint64_t rx_seq = 0;
        std::memcpy(&rx_seq, rx.data(), sizeof(rx_seq));
        if (rx_seq != i)
        {
            throw std::runtime_error("AF_UNIX S1 sequence mismatch");
        }
        if (i > warmup)
        {
            samples.push_back(t1 - t0);
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    ::close(conn_fd);
    ::unlink(sock_path.c_str());
    bench::waitChildOrThrow(child, "af_unix_s1");
    const auto sub_ru = bench::readRusageFile(mpath);

    bench::CsvRow row {};
    row.scenario = "S1_PingPong_RTT";
    row.transport = "AF_UNIX";
    row.mode = use_seqpacket ? "SOCK_SEQPACKET" : "SOCK_STREAM";
    row.payload_bytes = payload_bytes;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, t_end_all - t_start_all);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = "kernel_unix_socket";
    bench::printCsvRow(row);
}

void runAfUnixWorker(
    std::size_t payload_bytes,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    const std::string& mpath
)
{
    bench::pinToCore(1);
    const bool use_seqpacket = (payload_bytes <= 65536U);
    const int sock_type = use_seqpacket ? SOCK_SEQPACKET : SOCK_STREAM;
    const std::string sock_path = sockDir() + "/u_" + tag + ".sock";

    int fd = ::socket(AF_UNIX, sock_type, 0);
    if (fd < 0)
    {
        throw std::runtime_error("AF_UNIX worker socket failed");
    }
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sock_path.c_str(), sizeof(addr.sun_path) - 1U);
    if (::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        ::close(fd);
        throw std::runtime_error("AF_UNIX worker connect failed");
    }
    if (use_seqpacket)
    {
        const int buf_sz = 262144;
        (void)::setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &buf_sz, sizeof(buf_sz));
        (void)::setsockopt(fd, SOL_SOCKET, SO_RCVBUF, &buf_sz, sizeof(buf_sz));
    }

    std::vector<std::uint8_t> buf(payload_bytes, 0);
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        recvAll(fd, buf.data(), payload_bytes, use_seqpacket);
        sendAll(fd, buf.data(), payload_bytes, use_seqpacket);
    }
    bench::writeRusageFile(mpath, bench::diffRusage(ru_start, bench::readRusage()));
    ::close(fd);
}

// ============================================================================
// 4. ZeroMQ ipc:// Ping-Pong Full RTT (ZMQ_PAIR)
// ============================================================================
void runZmqInitiator(
    const std::string& exe_path,
    std::size_t payload_bytes,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters
)
{
    bench::pinToCore(0);
    const std::string sock_path = sockDir() + "/z_" + tag + ".ipc";
    const std::string mpath = metricsPath("zmq_" + tag);
    ::unlink(sock_path.c_str());
    const std::string endpoint = "ipc://" + sock_path;

    void* ctx = ::zmq_ctx_new();
    void* sock = ::zmq_socket(ctx, ZMQ_PAIR);
    if (::zmq_bind(sock, endpoint.c_str()) != 0)
    {
        throw std::runtime_error(std::string("zmq_bind failed: ") + ::zmq_strerror(errno));
    }

    pid_t child = bench::spawnSelf(
        exe_path,
        {
            "--worker",
            "zeromq",
            std::to_string(payload_bytes),
            tag,
            std::to_string(warmup),
            std::to_string(iters),
            mpath,
        }
    );

    std::uint8_t hb = 0;
    if (::zmq_recv(sock, &hb, 1, 0) != 1 || ::zmq_send(sock, &hb, 1, 0) != 1)
    {
        throw std::runtime_error("zmq handshake failed");
    }

    std::vector<std::uint8_t> tx(payload_bytes, 0xCD);
    std::vector<std::uint8_t> rx(payload_bytes, 0);
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    const std::size_t total = warmup + iters;
    std::uint64_t t_start_all = 0;
    bench::RusageSnap ru_start {};

    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start_all = bench::nowNs();
        }
        std::memcpy(tx.data(), &i, sizeof(i));
        const std::uint64_t t0 = bench::nowNs();
        if (::zmq_send(sock, tx.data(), payload_bytes, 0) != static_cast<int>(payload_bytes))
        {
            throw std::runtime_error("zmq_send failed");
        }
        if (::zmq_recv(sock, rx.data(), payload_bytes, 0) != static_cast<int>(payload_bytes))
        {
            throw std::runtime_error("zmq_recv failed");
        }
        const std::uint64_t t1 = bench::nowNs();
        std::uint64_t rx_seq = 0;
        std::memcpy(&rx_seq, rx.data(), sizeof(rx_seq));
        if (rx_seq != i)
        {
            throw std::runtime_error("ZeroMQ S1 sequence mismatch");
        }
        if (i > warmup)
        {
            samples.push_back(t1 - t0);
        }
    }

    const std::uint64_t t_end_all = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    ::zmq_close(sock);
    ::zmq_ctx_term(ctx);
    ::unlink(sock_path.c_str());
    bench::waitChildOrThrow(child, "zeromq_s1");
    const auto sub_ru = bench::readRusageFile(mpath);

    bench::CsvRow row {};
    row.scenario = "S1_PingPong_RTT";
    row.transport = "ZeroMQ_ipc";
    row.mode = "PAIR_ipc";
    row.payload_bytes = payload_bytes;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, t_end_all - t_start_all);
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = "libzmq_ipc";
    bench::printCsvRow(row);
}

void runZmqWorker(
    std::size_t payload_bytes,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    const std::string& mpath
)
{
    bench::pinToCore(1);
    const std::string endpoint = "ipc://" + sockDir() + "/z_" + tag + ".ipc";

    void* ctx = ::zmq_ctx_new();
    void* sock = ::zmq_socket(ctx, ZMQ_PAIR);
    if (::zmq_connect(sock, endpoint.c_str()) != 0)
    {
        throw std::runtime_error("zmq worker PAIR connect failed");
    }
    std::uint8_t hb = 1;
    if (::zmq_send(sock, &hb, 1, 0) != 1 || ::zmq_recv(sock, &hb, 1, 0) != 1)
    {
        throw std::runtime_error("zmq worker handshake failed");
    }

    std::vector<std::uint8_t> buf(payload_bytes, 0);
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1; i <= total; ++i)
    {
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
        }
        if (::zmq_recv(sock, buf.data(), payload_bytes, 0) != static_cast<int>(payload_bytes))
        {
            throw std::runtime_error("zmq worker recv failed");
        }
        if (::zmq_send(sock, buf.data(), payload_bytes, 0) != static_cast<int>(payload_bytes))
        {
            throw std::runtime_error("zmq worker send failed");
        }
    }
    bench::writeRusageFile(mpath, bench::diffRusage(ru_start, bench::readRusage()));
    ::zmq_close(sock);
    ::zmq_ctx_term(ctx);
}

void dispatchMiniAwarchInitiator(
    const std::string& exe,
    std::size_t sz,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool force_value_copy
)
{
    switch (sz)
    {
        case 16U: runMiniAwarchInitiator<16U>(exe, tag, warmup, iters, force_value_copy); break;
        case 64U: runMiniAwarchInitiator<64U>(exe, tag, warmup, iters, force_value_copy); break;
        case 256U: runMiniAwarchInitiator<256U>(exe, tag, warmup, iters, force_value_copy); break;
        case 4096U: runMiniAwarchInitiator<4096U>(exe, tag, warmup, iters, force_value_copy); break;
        case 65536U: runMiniAwarchInitiator<65536U>(exe, tag, warmup, iters, force_value_copy); break;
        case 1048576U: runMiniAwarchInitiator<1048576U>(exe, tag, warmup, iters, force_value_copy); break;
        case 4194304U: runMiniAwarchInitiator<4194304U>(exe, tag, warmup, iters, force_value_copy); break;
        default: throw std::invalid_argument("Unsupported payload size");
    }
}

void dispatchMiniAwarchWorker(
    std::size_t sz,
    const std::string& tag,
    std::size_t warmup,
    std::size_t iters,
    bool force_value_copy,
    const std::string& mpath
)
{
    switch (sz)
    {
        case 16U: runMiniAwarchWorker<16U>(tag, warmup, iters, force_value_copy, mpath); break;
        case 64U: runMiniAwarchWorker<64U>(tag, warmup, iters, force_value_copy, mpath); break;
        case 256U: runMiniAwarchWorker<256U>(tag, warmup, iters, force_value_copy, mpath); break;
        case 4096U: runMiniAwarchWorker<4096U>(tag, warmup, iters, force_value_copy, mpath); break;
        case 65536U: runMiniAwarchWorker<65536U>(tag, warmup, iters, force_value_copy, mpath); break;
        case 1048576U: runMiniAwarchWorker<1048576U>(tag, warmup, iters, force_value_copy, mpath); break;
        case 4194304U: runMiniAwarchWorker<4194304U>(tag, warmup, iters, force_value_copy, mpath); break;
        default: throw std::invalid_argument("Unsupported payload size");
    }
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc >= 8 && std::string_view(argv[1]) == "--worker")
        {
            const std::string mode = argv[2];
            const std::size_t sz = std::stoull(argv[3]);
            const std::string tag = argv[4];
            const std::size_t warmup = std::stoull(argv[5]);
            const std::size_t iters = std::stoull(argv[6]);
            const std::string mpath = argv[7];

            if (mode == "miniawarch")
            {
                dispatchMiniAwarchWorker(sz, tag, warmup, iters, false, mpath);
            }
            else if (mode == "miniawarch_copy")
            {
                dispatchMiniAwarchWorker(sz, tag, warmup, iters, true, mpath);
            }
            else if (mode == "raw_shm")
            {
                runRawShmWorker(sz, tag, warmup, iters, mpath);
            }
            else if (mode == "af_unix")
            {
                runAfUnixWorker(sz, tag, warmup, iters, mpath);
            }
            else if (mode == "zeromq")
            {
                runZmqWorker(sz, tag, warmup, iters, mpath);
            }
            else
            {
                throw std::invalid_argument("Unknown worker mode: " + mode);
            }
            return 0;
        }

        const std::string exe_path = argv[0];
        const std::vector<std::size_t> sizes {
            16U, 64U, 256U, 4096U, 65536U, 1048576U, 4194304U
        };

        const std::string pid_str = std::to_string(::getpid());
        for (std::size_t sz: sizes)
        {
            const std::string tag = pid_str + "_" + std::to_string(sz);

            dispatchMiniAwarchInitiator(
                exe_path, sz, tag, warmupForSize(sz, false), itersForSize(sz, false), false
            );
            if (sz > 64U)
            {
                dispatchMiniAwarchInitiator(
                    exe_path, sz, tag + "_cp", warmupForSize(sz, true), itersForSize(sz, true), true
                );
            }
            runRawShmInitiator(exe_path, sz, tag, warmupForSize(sz, false), itersForSize(sz, false));
            runAfUnixInitiator(exe_path, sz, tag, warmupForSize(sz, true), itersForSize(sz, true));
            runZmqInitiator(exe_path, sz, tag, warmupForSize(sz, true), itersForSize(sz, true));
        }
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "S1 ERROR: %s\n", e.what());
        return 1;
    }
    catch (...)
    {
        std::fprintf(stderr, "S1 ERROR: unknown exception\n");
        return 1;
    }
}
