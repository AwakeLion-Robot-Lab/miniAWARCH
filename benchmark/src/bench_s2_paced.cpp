#include "common.hpp"

#include <atomic>
#include <cerrno>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <memory>
#include <string>
#include <system_error>
#include <sys/mman.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <vector>

#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/osal/time.hpp"

using mar::comm::ReceiveInfo;
using mar::comm::ReceivePolicy;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::Subscriber;
using mar::osal::PeriodicTimer;

namespace {

std::string sockDir()
{
    return bench::scratchDir() + "/s";
}

struct alignas(64) PacedCoord {
    alignas(64) std::atomic<std::uint64_t> sub_ready { 0 };
    alignas(64) std::atomic<std::uint64_t> pub_done { 0 };
    alignas(64) std::atomic<std::uint64_t> pub_dropped { 0 };
    alignas(64) std::atomic<std::uint64_t> pub_missed_ticks { 0 };
    alignas(64) std::atomic<long> pub_minflt { 0 };
    alignas(64) std::atomic<long> pub_majflt { 0 };
    alignas(64) std::atomic<long> pub_nvcsw { 0 };
    alignas(64) std::atomic<long> pub_nivcsw { 0 };
    alignas(64) std::atomic<std::uint64_t> pub_elapsed_ns { 0 };
};

std::string modeLabel(double freq_hz, std::size_t payload_bytes, const char* kind)
{
    if (freq_hz >= 999.0 && payload_bytes == 64U)
    {
        return std::string("1kHz_64B_") + kind;
    }
    if (freq_hz >= 99.0 && payload_bytes == 1048576U)
    {
        return std::string("100Hz_1MB_") + kind;
    }
    if (freq_hz >= 29.0 && payload_bytes == 4194304U)
    {
        return std::string("30Hz_4MB_") + kind;
    }
    return std::string(kind);
}

template<std::size_t N>
void runPacedSubscriber(
    const std::string& exe_path,
    const std::string& tag,
    double freq_hz,
    std::size_t warmup,
    std::size_t iters
)
{
    using Msg = bench::PodPayload<N>;
    const std::string topic = "bench/s2_" + tag;
    const std::string coord_name = "/bench_s2_coord_" + tag;
    ::shm_unlink(coord_name.c_str());

    int fd = ::shm_open(coord_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("S2 coord shm_open failed");
    }
    if (::ftruncate(fd, sizeof(PacedCoord)) != 0)
    {
        ::close(fd);
        ::shm_unlink(coord_name.c_str());
        throw std::runtime_error("S2 coord ftruncate failed");
    }
    void* mem = ::mmap(nullptr, sizeof(PacedCoord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        ::shm_unlink(coord_name.c_str());
        throw std::runtime_error("S2 coord mmap failed");
    }
    auto* coord = new (mem) PacedCoord();

    bench::pinToCore(1);

    pid_t pub_pid = bench::spawnSelf(
        exe_path,
        {
            "--pub",
            std::to_string(N),
            tag,
            std::to_string(freq_hz),
            std::to_string(warmup),
            std::to_string(iters),
        }
    );

    std::unique_ptr<Subscriber<Msg>> sub;
    for (int attempt = 0; attempt < 5000; ++attempt)
    {
        try
        {
            sub = std::make_unique<Subscriber<Msg>>(topic, ReceivePolicy::Sequential);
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
    if (!sub)
    {
        throw std::runtime_error("S2: subscriber failed to attach to topic");
    }

    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    coord->sub_ready.store(1ULL, std::memory_order_release);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    bool ru_started = false;
    std::uint64_t last_seq = 0;

    if constexpr (N <= 64U)
    {
        Msg rx {};
        ReceiveInfo info {};
        while (last_seq < total)
        {
            if (sub->subscribe(rx, info))
            {
                const std::uint64_t recv_ns = bench::nowNs();
                last_seq = rx.seq;
                if (rx.seq > warmup)
                {
                    if (!ru_started)
                    {
                        ru_start = bench::readRusage();
                        ru_started = true;
                    }
                    samples.push_back(recv_ns >= rx.send_ns ? (recv_ns - rx.send_ns) : 0ULL);
                }
            }
            else
            {
                if (coord->pub_done.load(std::memory_order_acquire) != 0ULL)
                {
                    if (sub->subscribe(rx, info))
                    {
                        const std::uint64_t recv_ns = bench::nowNs();
                        last_seq = rx.seq;
                        if (rx.seq > warmup)
                        {
                            if (!ru_started)
                            {
                                ru_start = bench::readRusage();
                                ru_started = true;
                            }
                            samples.push_back(recv_ns >= rx.send_ns ? (recv_ns - rx.send_ns) : 0ULL);
                        }
                        continue;
                    }
                    break;
                }
                bench::cpuPause();
            }
        }
    }
    else
    {
        ReceiveInfo info {};
        while (last_seq < total)
        {
            auto rh = sub->tryBorrow(info);
            if (rh.has_value())
            {
                const std::uint64_t recv_ns = bench::nowNs();
                const auto* rp = rh->template as<Msg>();
                const std::uint64_t seq = rp->seq;
                const std::uint64_t send_ns = rp->send_ns;
                volatile std::uint8_t tail = rp->data[N - 17U];
                if (seq <= warmup)
                {
                    for (std::size_t off = 0; off < N - 16U; off += 4096U)
                    {
                        tail = static_cast<std::uint8_t>(tail ^ rp->data[off]);
                    }
                }
                (void)tail;
                rh.reset();
                last_seq = seq;
                if (seq > warmup)
                {
                    if (!ru_started)
                    {
                        ru_start = bench::readRusage();
                        ru_started = true;
                    }
                    samples.push_back(recv_ns >= send_ns ? (recv_ns - send_ns) : 0ULL);
                }
            }
            else
            {
                if (coord->pub_done.load(std::memory_order_acquire) != 0ULL)
                {
                    auto final_rh = sub->tryBorrow(info);
                    if (final_rh.has_value())
                    {
                        const std::uint64_t recv_ns = bench::nowNs();
                        const auto* rp = final_rh->template as<Msg>();
                        const std::uint64_t seq = rp->seq;
                        const std::uint64_t send_ns = rp->send_ns;
                        final_rh.reset();
                        last_seq = seq;
                        if (seq > warmup)
                        {
                            if (!ru_started)
                            {
                                ru_start = bench::readRusage();
                                ru_started = true;
                            }
                            samples.push_back(recv_ns >= send_ns ? (recv_ns - send_ns) : 0ULL);
                        }
                        continue;
                    }
                    break;
                }
                bench::cpuPause();
            }
        }
    }

    const auto sub_ru = bench::diffRusage(ru_start, bench::readRusage());
    const std::uint64_t sub_missed = sub->getMissedCount();
    bench::waitChildOrThrow(pub_pid, "s2_pub");

    const std::uint64_t pub_dropped = coord->pub_dropped.load(std::memory_order_acquire);
    const std::uint64_t pub_missed_ticks = coord->pub_missed_ticks.load(std::memory_order_acquire);
    const bench::RusageSnap pub_ru {
        coord->pub_minflt.load(std::memory_order_acquire),
        coord->pub_majflt.load(std::memory_order_acquire),
        coord->pub_nvcsw.load(std::memory_order_acquire),
        coord->pub_nivcsw.load(std::memory_order_acquire),
    };
    const std::uint64_t elapsed_ns = coord->pub_elapsed_ns.load(std::memory_order_acquire);

    ::munmap(mem, sizeof(PacedCoord));
    ::shm_unlink(coord_name.c_str());

    bench::CsvRow row {};
    row.scenario = "S2_Paced_OneWay";
    row.transport = "miniAWARCH_ipc";
    row.mode = modeLabel(freq_hz, N, (N <= 64U) ? "Inline" : "RawPool_ZeroCopy");
    row.payload_bytes = N;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, elapsed_ns);
    row.dropped = pub_dropped;
    row.missed = sub_missed;
    row.missed_ticks = pub_missed_ticks;
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = (N <= 64U) ? "Inline_Ring" : "RawPool_SHM";
    bench::printCsvRow(row);
}

template<std::size_t N>
void runPacedPublisher(
    const std::string& tag,
    double freq_hz,
    std::size_t warmup,
    std::size_t iters
)
{
    using Msg = bench::PodPayload<N>;
    const std::string topic = "bench/s2_" + tag;
    const std::string coord_name = "/bench_s2_coord_" + tag;

    bench::pinToCore(0);
    Publisher<Msg> pub(topic);

    int fd = ::shm_open(coord_name.c_str(), O_RDWR, 0600);
    if (fd < 0)
    {
        throw std::runtime_error("S2 pub coord shm_open failed");
    }
    void* mem = ::mmap(nullptr, sizeof(PacedCoord), PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (mem == MAP_FAILED)
    {
        throw std::runtime_error("S2 pub coord mmap failed");
    }
    auto* coord = reinterpret_cast<PacedCoord*>(mem);

    while (coord->sub_ready.load(std::memory_order_acquire) == 0ULL)
    {
        ::usleep(500);
    }

    PeriodicTimer timer = PeriodicTimer::fromFrequency(freq_hz);
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    std::uint64_t t_start = 0;

    if constexpr (N <= 64U)
    {
        Msg msg {};
        for (std::size_t i = 1; i <= total; ++i)
        {
            (void)timer.wait();
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            msg.seq = i;
            msg.send_ns = bench::nowNs();
            (void)pub.publish(msg);
        }
    }
    else
    {
        for (std::size_t i = 1; i <= total; ++i)
        {
            (void)timer.wait();
            if (i == warmup + 1U)
            {
                ru_start = bench::readRusage();
                t_start = bench::nowNs();
            }
            auto wh = pub.tryLoan();
            if (wh.has_value())
            {
                auto* p = wh->template as<Msg>();
                p->seq = i;
                if (i <= warmup)
                {
                    for (std::size_t off = 0; off < N - 16U; off += 4096U)
                    {
                        p->data[off] = static_cast<std::uint8_t>(i & 0xFFU);
                    }
                }
                p->data[N - 17U] = static_cast<std::uint8_t>(i & 0xFFU);
                p->send_ns = bench::nowNs();
                (void)pub.publish(std::move(*wh));
            }
        }
    }

    const std::uint64_t t_end = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());

    coord->pub_dropped.store(pub.getDroppedCount(), std::memory_order_release);
    coord->pub_missed_ticks.store(timer.missedTickCount(), std::memory_order_release);
    coord->pub_minflt.store(pub_ru.minflt, std::memory_order_release);
    coord->pub_majflt.store(pub_ru.majflt, std::memory_order_release);
    coord->pub_nvcsw.store(pub_ru.nvcsw, std::memory_order_release);
    coord->pub_nivcsw.store(pub_ru.nivcsw, std::memory_order_release);
    coord->pub_elapsed_ns.store(t_end - t_start, std::memory_order_release);
    ::usleep(20000);
    coord->pub_done.store(1ULL, std::memory_order_release);
    ::munmap(mem, sizeof(PacedCoord));
}

void sendAllStream(int fd, const void* buf, std::size_t len)
{
    const auto* p = static_cast<const std::uint8_t*>(buf);
    std::size_t sent = 0;
    while (sent < len)
    {
        ssize_t n = ::send(fd, p + sent, len - sent, 0);
        if (n < 0)
        {
            if (errno == EINTR) continue;
            throw std::runtime_error(std::string("S2 AF_UNIX send failed: ") + std::strerror(errno));
        }
        sent += static_cast<std::size_t>(n);
    }
}

void recvAllStream(int fd, void* buf, std::size_t len)
{
    auto* p = static_cast<std::uint8_t*>(buf);
    std::size_t recvd = 0;
    while (recvd < len)
    {
        ssize_t n = ::recv(fd, p + recvd, len - recvd, 0);
        if (n < 0)
        {
            if (errno == EINTR) continue;
            throw std::runtime_error(std::string("S2 AF_UNIX recv failed: ") + std::strerror(errno));
        }
        if (n == 0)
        {
            throw std::runtime_error("S2 AF_UNIX peer closed early");
        }
        recvd += static_cast<std::size_t>(n);
    }
}

void runAfUnixPacedSubscriber(
    const std::string& exe_path,
    std::size_t payload_bytes,
    const std::string& tag,
    double freq_hz,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::string sock_path = sockDir() + "/s2_u_" + tag + ".sock";
    const std::string coord_name = "/bench_s2_ucoord_" + tag;
    ::unlink(sock_path.c_str());
    ::shm_unlink(coord_name.c_str());

    int cfd = ::shm_open(coord_name.c_str(), O_CREAT | O_EXCL | O_RDWR, 0600);
    if (cfd < 0 || ::ftruncate(cfd, sizeof(PacedCoord)) != 0)
    {
        throw std::runtime_error("S2 AF_UNIX coord setup failed");
    }
    void* cmem = ::mmap(nullptr, sizeof(PacedCoord), PROT_READ | PROT_WRITE, MAP_SHARED, cfd, 0);
    ::close(cfd);
    auto* coord = new (cmem) PacedCoord();

    bench::pinToCore(1);
    int listen_fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (listen_fd < 0)
    {
        throw std::runtime_error("S2 AF_UNIX socket failed");
    }
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sock_path.c_str(), sizeof(addr.sun_path) - 1U);
    if (::bind(listen_fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0
        || ::listen(listen_fd, 1) != 0)
    {
        ::close(listen_fd);
        ::unlink(sock_path.c_str());
        throw std::runtime_error("S2 AF_UNIX bind/listen failed");
    }

    pid_t pub_pid = bench::spawnSelf(
        exe_path,
        {
            "--afunix-pub",
            std::to_string(payload_bytes),
            tag,
            std::to_string(freq_hz),
            std::to_string(warmup),
            std::to_string(iters),
        }
    );

    int conn_fd = ::accept(listen_fd, nullptr, nullptr);
    ::close(listen_fd);
    if (conn_fd < 0)
    {
        ::unlink(sock_path.c_str());
        throw std::runtime_error("S2 AF_UNIX accept failed");
    }

    std::vector<std::uint8_t> buf(payload_bytes, 0);
    std::vector<std::uint64_t> samples;
    bench::preTouchSamples(samples, iters);

    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    for (std::size_t i = 1; i <= total; ++i)
    {
        recvAllStream(conn_fd, buf.data(), payload_bytes);
        const std::uint64_t recv_ns = bench::nowNs();
        std::uint64_t seq = 0;
        std::uint64_t send_ns = 0;
        std::memcpy(&seq, buf.data(), sizeof(seq));
        std::memcpy(&send_ns, buf.data() + sizeof(seq), sizeof(send_ns));
        if (seq > warmup)
        {
            if (samples.empty())
            {
                ru_start = bench::readRusage();
            }
            samples.push_back(recv_ns >= send_ns ? (recv_ns - send_ns) : 0ULL);
        }
    }

    const auto sub_ru = bench::diffRusage(ru_start, bench::readRusage());
    ::close(conn_fd);
    ::unlink(sock_path.c_str());
    bench::waitChildOrThrow(pub_pid, "s2_afunix_pub");

    const std::uint64_t pub_missed_ticks = coord->pub_missed_ticks.load(std::memory_order_acquire);
    const bench::RusageSnap pub_ru {
        coord->pub_minflt.load(std::memory_order_acquire),
        coord->pub_majflt.load(std::memory_order_acquire),
        coord->pub_nvcsw.load(std::memory_order_acquire),
        coord->pub_nivcsw.load(std::memory_order_acquire),
    };
    const std::uint64_t elapsed_ns = coord->pub_elapsed_ns.load(std::memory_order_acquire);

    ::munmap(cmem, sizeof(PacedCoord));
    ::shm_unlink(coord_name.c_str());

    bench::CsvRow row {};
    row.scenario = "S2_Paced_OneWay";
    row.transport = "AF_UNIX";
    row.mode = modeLabel(freq_hz, payload_bytes, "SOCK_STREAM");
    row.payload_bytes = payload_bytes;
    row.subscribers = 1U;
    row.stats = bench::computeStats(samples, elapsed_ns);
    row.missed_ticks = pub_missed_ticks;
    row.pub_ru = pub_ru;
    row.sub_ru = sub_ru;
    row.backend_note = "kernel_unix_socket";
    bench::printCsvRow(row);
}

void runAfUnixPacedPublisher(
    std::size_t payload_bytes,
    const std::string& tag,
    double freq_hz,
    std::size_t warmup,
    std::size_t iters
)
{
    const std::string sock_path = sockDir() + "/s2_u_" + tag + ".sock";
    const std::string coord_name = "/bench_s2_ucoord_" + tag;

    bench::pinToCore(0);
    int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    struct sockaddr_un addr {};
    addr.sun_family = AF_UNIX;
    std::strncpy(addr.sun_path, sock_path.c_str(), sizeof(addr.sun_path) - 1U);
    if (fd < 0 || ::connect(fd, reinterpret_cast<struct sockaddr*>(&addr), sizeof(addr)) != 0)
    {
        throw std::runtime_error("S2 AF_UNIX pub connect failed");
    }

    int cfd = ::shm_open(coord_name.c_str(), O_RDWR, 0600);
    void* cmem = ::mmap(nullptr, sizeof(PacedCoord), PROT_READ | PROT_WRITE, MAP_SHARED, cfd, 0);
    ::close(cfd);
    auto* coord = reinterpret_cast<PacedCoord*>(cmem);

    std::vector<std::uint8_t> buf(payload_bytes, 0x5A);
    PeriodicTimer timer = PeriodicTimer::fromFrequency(freq_hz);
    const std::size_t total = warmup + iters;
    bench::RusageSnap ru_start {};
    std::uint64_t t_start = 0;

    for (std::size_t i = 1; i <= total; ++i)
    {
        (void)timer.wait();
        if (i == warmup + 1U)
        {
            ru_start = bench::readRusage();
            t_start = bench::nowNs();
        }
        const std::uint64_t send_ns = bench::nowNs();
        std::memcpy(buf.data(), &i, sizeof(i));
        std::memcpy(buf.data() + sizeof(i), &send_ns, sizeof(send_ns));
        sendAllStream(fd, buf.data(), payload_bytes);
    }

    const std::uint64_t t_end = bench::nowNs();
    const auto pub_ru = bench::diffRusage(ru_start, bench::readRusage());
    coord->pub_missed_ticks.store(timer.missedTickCount(), std::memory_order_release);
    coord->pub_minflt.store(pub_ru.minflt, std::memory_order_release);
    coord->pub_majflt.store(pub_ru.majflt, std::memory_order_release);
    coord->pub_nvcsw.store(pub_ru.nvcsw, std::memory_order_release);
    coord->pub_nivcsw.store(pub_ru.nivcsw, std::memory_order_release);
    coord->pub_elapsed_ns.store(t_end - t_start, std::memory_order_release);

    ::close(fd);
    ::munmap(cmem, sizeof(PacedCoord));
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (argc >= 7 && std::string_view(argv[1]) == "--pub")
        {
            const std::size_t sz = std::stoull(argv[2]);
            const std::string tag = argv[3];
            const double freq = std::stod(argv[4]);
            const std::size_t warmup = std::stoull(argv[5]);
            const std::size_t iters = std::stoull(argv[6]);
            if (sz == 64U)
            {
                runPacedPublisher<64U>(tag, freq, warmup, iters);
            }
            else if (sz == 1048576U)
            {
                runPacedPublisher<1048576U>(tag, freq, warmup, iters);
            }
            else if (sz == 4194304U)
            {
                runPacedPublisher<4194304U>(tag, freq, warmup, iters);
            }
            else
            {
                throw std::invalid_argument("Unsupported S2 size");
            }
            return 0;
        }
        if (argc >= 7 && std::string_view(argv[1]) == "--afunix-pub")
        {
            const std::size_t sz = std::stoull(argv[2]);
            const std::string tag = argv[3];
            const double freq = std::stod(argv[4]);
            const std::size_t warmup = std::stoull(argv[5]);
            const std::size_t iters = std::stoull(argv[6]);
            runAfUnixPacedPublisher(sz, tag, freq, warmup, iters);
            return 0;
        }

        const std::string exe_path = argv[0];
        const std::string pid_str = std::to_string(::getpid());

        // 1 kHz, 64 B: 1,000 warmup (1 s), 10,000 measured (10 s)
        runPacedSubscriber<64U>(exe_path, pid_str + "_64", 1000.0, 1000U, 10000U);
        runAfUnixPacedSubscriber(exe_path, 64U, pid_str + "_u64", 1000.0, 1000U, 10000U);

        // 100 Hz, 1 MiB: 100 warmup (1 s), 1,000 measured (10 s)
        runPacedSubscriber<1048576U>(exe_path, pid_str + "_1m", 100.0, 100U, 1000U);
        runAfUnixPacedSubscriber(exe_path, 1048576U, pid_str + "_u1m", 100.0, 100U, 1000U);

        // 30 Hz, 4 MiB (4K frame): 30 warmup (1 s), 300 measured (10 s)
        runPacedSubscriber<4194304U>(exe_path, pid_str + "_4m", 30.0, 30U, 300U);
        runAfUnixPacedSubscriber(exe_path, 4194304U, pid_str + "_u4m", 30.0, 30U, 300U);
        return 0;
    }
    catch (const std::exception& e)
    {
        std::fprintf(stderr, "S2 ERROR: %s\n", e.what());
        return 1;
    }
    catch (...)
    {
        std::fprintf(stderr, "S2 ERROR: unknown exception\n");
        return 1;
    }
}
