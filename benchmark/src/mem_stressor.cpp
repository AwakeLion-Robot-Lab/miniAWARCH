#include "mem_common.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <thread>
#include <unistd.h>
#include <vector>

namespace {

constexpr std::uint64_t kFloorBytes = 1'800ULL * 1024ULL * 1024ULL;
constexpr std::uint64_t kMinChunk = 64ULL * 1024ULL * 1024ULL;
constexpr std::uint64_t kMaxFootprint = 3'500ULL * 1024ULL * 1024ULL;
constexpr std::size_t kPage = 4096U;
constexpr std::uint64_t kIoBytes = 256ULL * 1024ULL * 1024ULL;

std::atomic<bool> g_signal_stop { false };
static_assert(std::atomic<bool>::is_always_lock_free);

void handleStopSignal(int) noexcept
{
    g_signal_stop.store(true, std::memory_order_relaxed);
}

bool stopSignaled() noexcept
{
    return g_signal_stop.load(std::memory_order_relaxed);
}

struct Region {
    void* ptr { nullptr };
    std::size_t bytes { 0 };
};

std::uint64_t memValue(const char* key)
{
    std::ifstream input("/proc/meminfo");
    if (!input.is_open())
    {
        return 0U;
    }
    std::string line;
    const std::string target = std::string(key) + ":";
    while (std::getline(input, line))
    {
        std::istringstream iss(line);
        std::string name;
        std::uint64_t value = 0U;
        if ((iss >> name >> value) && name == target)
        {
            return value * 1024ULL;
        }
    }
    return 0U;
}

void installSignalHandlers()
{
    struct sigaction sa {};
    sa.sa_handler = handleStopSignal;
    sigemptyset(&sa.sa_mask);
    if (::sigaction(SIGTERM, &sa, nullptr) != 0 || ::sigaction(SIGINT, &sa, nullptr) != 0)
    {
        throw std::runtime_error("sigaction_install_failed");
    }
}

void writeOomScoreAdj()
{
    std::ofstream oom("/proc/self/oom_score_adj");
    if (!oom.is_open())
    {
        throw std::runtime_error("oom_score_adj_open_failed");
    }
    oom << "1000\n";
    oom.flush();
    if (!oom)
    {
        throw std::runtime_error("oom_score_adj_write_failed");
    }
}

class AnonMemoryStress {
public:
    explicit AnonMemoryStress(std::uint64_t target)
    {
        while (allocated_ < target && !stopSignaled())
        {
            const auto chunk = std::min<std::uint64_t>(kMinChunk, target - allocated_);
            if (memValue("MemAvailable") <= kFloorBytes + chunk)
            {
                break;
            }
            void* region = ::mmap(
                nullptr,
                static_cast<std::size_t>(chunk),
                PROT_READ | PROT_WRITE,
                MAP_PRIVATE | MAP_ANONYMOUS,
                -1,
                0
            );
            if (region == MAP_FAILED)
            {
                throw std::runtime_error(
                    "anonymous mmap failed: " + std::string(std::strerror(errno))
                );
            }
            auto* bytes = static_cast<std::uint8_t*>(region);
            for (std::uint64_t offset = 0U; offset < chunk; offset += kPage)
            {
                bytes[offset] = static_cast<std::uint8_t>(offset >> 12U);
            }
            regions_.push_back(Region { region, static_cast<std::size_t>(chunk) });
            allocated_ += chunk;
        }
    }

    AnonMemoryStress(const AnonMemoryStress&) = delete;
    AnonMemoryStress& operator=(const AnonMemoryStress&) = delete;

    ~AnonMemoryStress()
    {
        stop();
    }

    void startWorkers(int worker_count)
    {
        const auto stride = static_cast<std::size_t>(worker_count);
        for (int worker = 0; worker < worker_count; ++worker)
        {
            workers_.emplace_back([this, worker, stride] {
                (void)bench::pinToCore(4 + worker);
                const auto worker_idx = static_cast<std::size_t>(worker);
                std::size_t reclaim_cursor = worker_idx;
                std::uint64_t round = 0U;
                while (!stop_.load(std::memory_order_relaxed) && !stopSignaled())
                {
                    for (std::size_t idx = worker_idx;
                         idx < regions_.size() && !stop_.load(std::memory_order_relaxed)
                         && !stopSignaled();
                         idx += stride)
                    {
                        auto* bytes = static_cast<std::uint8_t*>(regions_[idx].ptr);
                        for (std::size_t offset = 0U; offset < regions_[idx].bytes; offset += kPage)
                        {
                            bytes[offset] = static_cast<std::uint8_t>(round + offset);
                        }
                    }
                    if (round > 0U && (round & 7U) == 0U && regions_.size() > stride)
                    {
                        const std::size_t victim = reclaim_cursor % regions_.size();
                        if (victim % stride == worker_idx)
                        {
                            (void)::madvise(
                                regions_[victim].ptr,
                                regions_[victim].bytes,
                                MADV_DONTNEED
                            );
                        }
                        reclaim_cursor += stride;
                    }
                    ++round;
                }
            });
        }
    }

    void stop() noexcept
    {
        stop_.store(true, std::memory_order_relaxed);
        for (auto& worker: workers_)
        {
            if (worker.joinable())
            {
                worker.join();
            }
        }
        workers_.clear();
        for (const Region& region: regions_)
        {
            ::munmap(region.ptr, region.bytes);
        }
        regions_.clear();
    }

    std::uint64_t allocatedBytes() const noexcept
    {
        return allocated_;
    }

private:
    std::vector<Region> regions_;
    std::uint64_t allocated_ { 0 };
    std::atomic<bool> stop_ { false };
    std::vector<std::thread> workers_;
};

class MappedIoFile {
public:
    MappedIoFile(std::string path, std::size_t bytes)
        : path_(std::move(path)), bytes_(bytes)
    {
        bench::ensureParentDirectory(path_);
        const int fd = ::open(path_.c_str(), O_CREAT | O_RDWR | O_TRUNC | O_CLOEXEC, 0600);
        if (fd < 0)
        {
            throw std::runtime_error("io file open failed: " + std::string(std::strerror(errno)));
        }
        if (::ftruncate(fd, static_cast<off_t>(bytes_)) != 0)
        {
            const int err = errno;
            ::close(fd);
            ::unlink(path_.c_str());
            throw std::runtime_error("io file ftruncate failed: " + std::string(std::strerror(err)));
        }
        void* addr = ::mmap(nullptr, bytes_, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        const int mmap_err = errno;
        ::close(fd);
        if (addr == MAP_FAILED)
        {
            ::unlink(path_.c_str());
            throw std::runtime_error(
                "io file mmap failed: " + std::string(std::strerror(mmap_err))
            );
        }
        ptr_ = addr;
    }

    MappedIoFile(const MappedIoFile&) = delete;
    MappedIoFile& operator=(const MappedIoFile&) = delete;

    ~MappedIoFile()
    {
        if (ptr_ != nullptr)
        {
            ::munmap(ptr_, bytes_);
            ptr_ = nullptr;
        }
        if (!path_.empty())
        {
            ::unlink(path_.c_str());
        }
    }

    void runPageChurn(std::uint64_t deadline) noexcept
    {
        auto* io_bytes = static_cast<std::uint8_t*>(ptr_);
        std::uint64_t io_round = 0U;
        while (bench::nowNs() < deadline && !stopSignaled())
        {
            if (memValue("MemAvailable") > kFloorBytes)
            {
                std::size_t page_idx = 0U;
                for (std::size_t offset = 0U; offset < bytes_; offset += kPage, ++page_idx)
                {
                    if ((page_idx & 63U) == 0U && stopSignaled())
                    {
                        break;
                    }
                    if ((page_idx & 255U) == 0U && bench::nowNs() >= deadline)
                    {
                        break;
                    }
                    io_bytes[offset] = static_cast<std::uint8_t>(io_round);
                }
                (void)::msync(ptr_, bytes_, MS_ASYNC);
                ++io_round;
            }
            else
            {
                ::usleep(50'000);
            }
        }
    }

private:
    std::string path_;
    std::size_t bytes_ { 0 };
    void* ptr_ { nullptr };
};

} // namespace

int main(int argc, char** argv)
{
    try
    {
        installSignalHandlers();
        const auto duration_s = bench::mem::argU64(argc, argv, "--duration-s", 45U);
        const auto requested = bench::mem::argU64(argc, argv, "--bytes", 0U);
        const auto path = bench::mem::argString(
            argc,
            argv,
            "--io",
            bench::scratchDir() + "/stress_io_" + std::to_string(::getpid()) + ".bin"
        );
        const auto mem_total = memValue("MemTotal");
        const auto available = memValue("MemAvailable");
        if (mem_total == 0U || available == 0U)
        {
            throw std::runtime_error("meminfo_unavailable");
        }

        const auto safe_limit = std::min<std::uint64_t>(
            kMaxFootprint,
            std::min<std::uint64_t>(
                static_cast<std::uint64_t>(static_cast<double>(available) * 0.60),
                mem_total > 2ULL * 1024ULL * 1024ULL * 1024ULL
                    ? mem_total - 2ULL * 1024ULL * 1024ULL * 1024ULL
                    : 0ULL
            )
        );
        const auto safe_target = safe_limit > 0U ? safe_limit - 1U : 0U;
        if (available <= kFloorBytes || safe_target < kMinChunk)
        {
            std::cout << "stressor_status=SKIPPED mem_available_bytes=" << available
                      << " target_bytes=0 reason=safety_floor\n";
            return 0;
        }
        const auto target = std::max<std::uint64_t>(
            kMinChunk,
            std::min<std::uint64_t>(requested == 0U ? safe_target : requested, safe_target)
        );

        writeOomScoreAdj();

        std::uint64_t allocated = 0U;
        {
            AnonMemoryStress stress(target);
            allocated = stress.allocatedBytes();
            stress.startWorkers(2);
            MappedIoFile io_file(path, static_cast<std::size_t>(kIoBytes));
            io_file.runPageChurn(bench::nowNs() + duration_s * 1'000'000'000ULL);
        }

        std::cout << "stressor_status=OK initial_available_bytes=" << available
                  << " target_bytes=" << target << " allocated_bytes=" << allocated
                  << " final_available_bytes=" << memValue("MemAvailable") << '\n';
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "stressor_error=" << error.what() << '\n';
        return 2;
    }
    catch (...)
    {
        std::cerr << "stressor_error=unknown exception\n";
        return 2;
    }
}
