#include "mem_common.hpp"

#include <array>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <iostream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <unistd.h>
#include <vector>

#include "bench_nested_traits.hpp"
#include "miniawarch/comm/blackboard.hpp"
#include "miniawarch/comm/ipc/publisher.hpp"
#include "miniawarch/comm/ipc/subscriber.hpp"
#include "miniawarch/comm/layout.hpp"
#include "miniawarch/comm/serializer.hpp"
#include "miniawarch/core/lifecycle.hpp"

using mar::bench::NestedFrameT;
using mar::comm::Blackboard;
using mar::comm::ReceivePolicy;
using mar::comm::ipc::Publisher;
using mar::comm::ipc::Subscriber;
using mar::comm::layout::RawVariable;
using mar::core::Lifecycle;
using mar::core::LifecycleState;
using mar::core::LifecycleTransition;
using mar::core::TransitionResult;
using mar::core::TransitionStatus;

namespace {

constexpr std::size_t kOneMiB = 1U << 20U;
constexpr std::uint64_t kChildTimeoutNs = 5'000'000'000ULL;
constexpr std::uint64_t kVerifyWaitNs = 2'000'000'000ULL;

struct alignas(8) Inline64 {
    std::uint64_t sequence { 0 };
    std::uint64_t send_ns { 0 };
    std::array<std::uint8_t, 48> payload {};
};

struct RawHeader {
    std::uint64_t sequence { 0 };
    std::uint64_t send_ns { 0 };
    std::uint32_t payload_bytes { 0 };
    std::uint32_t reserved { 0 };
};

struct alignas(64) SanitizerCoord {
    std::atomic<std::uint64_t> ready { 0 };
    std::atomic<std::uint64_t> stop { 0 };
    std::atomic<std::uint64_t> verified { 0 };
};

int runInlineChild(const std::string& name, SanitizerCoord* c)
{
    Subscriber<Inline64> sub(name, ReceivePolicy::Sequential);
    c->ready.store(1U, std::memory_order_release);
    const auto deadline = bench::nowNs() + kChildTimeoutNs;
    while (bench::nowNs() < deadline && c->verified.load(std::memory_order_relaxed) < 16U)
    {
        Inline64 value {};
        if (sub.subscribe(value) && value.sequence > 0U
            && value.payload[0] == static_cast<std::uint8_t>(value.sequence))
        {
            c->verified.fetch_add(1U, std::memory_order_release);
        }
        else if (c->stop.load(std::memory_order_acquire) != 0U)
        {
            break;
        }
        else
        {
            bench::cpuPause();
        }
    }
    return c->verified.load(std::memory_order_acquire) > 0U ? 0 : 2;
}

int runRawPoolChild(const std::string& name, SanitizerCoord* c)
{
    Subscriber<RawVariable<RawHeader>> sub(name, ReceivePolicy::Sequential);
    c->ready.store(1U, std::memory_order_release);
    const auto deadline = bench::nowNs() + kChildTimeoutNs;
    while (bench::nowNs() < deadline && c->verified.load(std::memory_order_relaxed) < 16U)
    {
        auto handle = sub.tryBorrow();
        if (handle)
        {
            const auto* header = handle->as<RawHeader>();
            if (header != nullptr && handle->getSize() >= sizeof(RawHeader) + kOneMiB
                && header->payload_bytes == kOneMiB)
            {
                const auto* payload =
                    reinterpret_cast<const std::uint8_t*>(handle->getData()) + sizeof(RawHeader);
                const auto tag = static_cast<std::uint8_t>(header->sequence);
                if (payload[0] == tag && payload[kOneMiB - 1U] == tag)
                {
                    c->verified.fetch_add(1U, std::memory_order_release);
                }
            }
        }
        else if (c->stop.load(std::memory_order_acquire) != 0U)
        {
            break;
        }
        else
        {
            bench::cpuPause();
        }
    }
    return c->verified.load(std::memory_order_acquire) > 0U ? 0 : 2;
}

int runNestedChild(const std::string& name, SanitizerCoord* c)
{
    Subscriber<NestedFrameT> sub_view(name, ReceivePolicy::Latest);
    Subscriber<NestedFrameT> sub_unpack(name, ReceivePolicy::Sequential);
    c->ready.store(1U, std::memory_order_release);
    bool saw_view = false;
    bool saw_unpack = false;
    const auto deadline = bench::nowNs() + kChildTimeoutNs;
    while (bench::nowNs() < deadline && (!saw_view || !saw_unpack))
    {
        if (auto rh = sub_view.tryBorrow(); rh.has_value())
        {
            const auto* view = mar::comm::Serializer<NestedFrameT>::tryView(*rh);
            if (view != nullptr && view->seq() > 0U)
            {
                saw_view = true;
            }
        }
        NestedFrameT unpacked;
        if (sub_unpack.subscribe(unpacked) && unpacked.seq > 0U
            && unpacked.frame_id == "sanitizer" && unpacked.blob.size() == 2048U)
        {
            saw_unpack = true;
        }
        if (!saw_view || !saw_unpack)
        {
            if (c->stop.load(std::memory_order_acquire) != 0U)
            {
                break;
            }
            bench::cpuPause();
        }
    }
    if (saw_view && saw_unpack)
    {
        c->verified.store(2U, std::memory_order_release);
        return 0;
    }
    return 2;
}

int runBlackboardChild(const std::string& name, SanitizerCoord* c)
{
    Blackboard reader(name, mar::osal::SHMOpenMode::OpenExisting);
    const auto slot = reader.resolve<const std::uint64_t>("value");
    std::uint64_t last_count = 0U;
    c->ready.store(1U, std::memory_order_release);
    const auto deadline = bench::nowNs() + kChildTimeoutNs;
    while (bench::nowNs() < deadline && c->stop.load(std::memory_order_acquire) == 0U)
    {
        const auto via_key = reader.get<std::uint64_t>("value");
        const auto via_slot = slot.read();
        const auto changed = slot.readIfChanged(last_count);
        if (via_key.has_value() && via_slot.has_value())
        {
            c->verified.fetch_add(1U, std::memory_order_release);
            if (*via_slot >= 999U || (changed.has_value() && *changed >= 999U))
            {
                break;
            }
        }
        bench::cpuPause();
    }
    return c->verified.load(std::memory_order_acquire) > 0U ? 0 : 2;
}

int runChild(int argc, char** argv)
{
    const std::string kind = bench::mem::argString(argc, argv, "--child");
    const std::string name = bench::mem::argString(argc, argv, "--name");
    const std::string coord_path = bench::mem::argString(argc, argv, "--coord");
    auto cm = bench::mem::CoordMapping<SanitizerCoord>::open(coord_path);
    auto* c = cm.get();

    if (kind == "inline")
    {
        return runInlineChild(name, c);
    }
    if (kind == "rawpool")
    {
        return runRawPoolChild(name, c);
    }
    if (kind == "nested")
    {
        return runNestedChild(name, c);
    }
    if (kind == "blackboard")
    {
        return runBlackboardChild(name, c);
    }
    throw std::runtime_error("unknown sanitizer child kind: " + kind);
}

void runCaseWithChild(
    const std::string& exe,
    const std::string& kind,
    const std::string& name,
    const std::function<void(SanitizerCoord*)>& publish_fn
)
{
    const std::string coord_path = bench::scratchDir() + "/coord/coord_m2b_" + kind + "_"
        + std::to_string(::getpid()) + ".bin";
    auto cm = bench::mem::CoordMapping<SanitizerCoord>::create(coord_path);
    auto* c = cm.get();
    bench::ChildReaper reaper(&c->stop);

    const pid_t child =
        bench::spawnSelf(exe, { "--child", kind, "--name", name, "--coord", coord_path });
    reaper.add(child);
    if (!bench::mem::waitAtomicGe(
            c->ready,
            1U,
            kChildTimeoutNs,
            nullptr,
            &reaper,
            kind.c_str()
        ))
    {
        throw std::runtime_error("sanitizer child ready timeout: " + kind);
    }
    publish_fn(c);
    if (!reaper.reapGraceful(kChildTimeoutNs))
    {
        throw std::runtime_error("sanitizer child failed or timed out: " + kind);
    }
    if (c->verified.load(std::memory_order_acquire) == 0U)
    {
        throw std::runtime_error("sanitizer child verified 0 samples: " + kind);
    }
}

void runInline(const std::string& exe, const std::string& topic)
{
    Publisher<Inline64> pub(topic, 8U);
    runCaseWithChild(exe, "inline", topic, [&](SanitizerCoord* c) {
        for (std::uint64_t seq = 1U; seq <= 32U; ++seq)
        {
            Inline64 value {};
            value.sequence = seq;
            value.payload[0] = static_cast<std::uint8_t>(seq);
            value.send_ns = bench::nowNs();
            if (!pub.publish(value))
            {
                throw std::runtime_error("inline publish failed");
            }
            ::usleep(1000);
        }
        (void)bench::mem::waitAtomicGe(c->verified, 16U, kVerifyWaitNs);
    });
}

void runRawPool(const std::string& exe, const std::string& topic)
{
    Publisher<RawVariable<RawHeader>> pub(topic, kOneMiB + sizeof(RawHeader), 8U);
    runCaseWithChild(exe, "rawpool", topic, [&](SanitizerCoord* c) {
        for (std::uint64_t seq = 1U; seq <= 32U; ++seq)
        {
            auto handle = pub.tryLoan();
            if (!handle.has_value())
            {
                throw std::runtime_error("rawpool loan failed");
            }
            auto* header = handle->as<RawHeader>();
            header->sequence = seq;
            header->payload_bytes = static_cast<std::uint32_t>(kOneMiB);
            auto* payload =
                reinterpret_cast<std::uint8_t*>(handle->getData()) + sizeof(RawHeader);
            payload[0] = static_cast<std::uint8_t>(seq);
            payload[kOneMiB - 1U] = static_cast<std::uint8_t>(seq);
            header->send_ns = bench::nowNs();
            if (!pub.publish(std::move(*handle), sizeof(RawHeader) + kOneMiB))
            {
                throw std::runtime_error("rawpool publish failed");
            }
            ::usleep(1000);
        }
        (void)bench::mem::waitAtomicGe(c->verified, 16U, kVerifyWaitNs);
    });
}

void runNested(const std::string& exe, const std::string& topic)
{
    Publisher<NestedFrameT> pub(topic, 8192U, 8U);
    runCaseWithChild(exe, "nested", topic, [&](SanitizerCoord* c) {
        NestedFrameT value;
        value.frame_id = "sanitizer";
        value.blob.assign(2048U, 0x5A);
        for (std::uint64_t seq = 1U; seq <= 8U; ++seq)
        {
            value.seq = seq;
            value.send_ns = bench::nowNs();
            if (!pub.publish(value))
            {
                throw std::runtime_error("serialized publish failed");
            }
            ::usleep(1000);
        }
        (void)bench::mem::waitAtomicGe(c->verified, 2U, kVerifyWaitNs);
    });
}

void runBlackboard(const std::string& exe, const std::string& name)
{
    Blackboard board(name);
    const std::uint64_t initial = 0U;
    board.add("value", initial).create();
    auto slot = board.resolve<std::uint64_t>("value");
    runCaseWithChild(exe, "blackboard", name, [&](SanitizerCoord* c) {
        for (std::uint64_t i = 0U; i < 1000U; ++i)
        {
            if (i < 500U)
            {
                board.set("value", i);
                if (!board.get<std::uint64_t>("value").has_value())
                {
                    throw std::runtime_error("blackboard get failed");
                }
            }
            else
            {
                (void)slot.write(i);
                if (!slot.read().has_value())
                {
                    throw std::runtime_error("blackboard slot read failed");
                }
            }
        }
        slot.releaseWrite();
        (void)bench::mem::waitAtomicGe(c->verified, 1U, kVerifyWaitNs);
    });
}

void runLifecycle()
{
    bool allow_init = false;
    bool allow_start = false;
    bool throw_on_stop = false;
    bool trigger_reentry = false;
    std::size_t observer_calls = 0U;
    std::size_t shutdown_calls = 0U;
    TransitionStatus reentry_status = TransitionStatus::Succeeded;

    Lifecycle lc("m2b_lifecycle");
    Lifecycle::Callbacks cbs {};
    cbs.on_init = [&]() { return allow_init; };
    cbs.on_start = [&]() { return allow_start; };
    cbs.on_stop = [&]() {
        if (trigger_reentry)
        {
            reentry_status = lc.stop().status;
        }
        if (throw_on_stop)
        {
            throw std::runtime_error("m2b stop fault");
        }
    };
    cbs.on_shutdown = [&]() { ++shutdown_calls; };
    cbs.on_recover = []() { return true; };
    lc.setCallbacks(std::move(cbs));
    lc.setTransitionObserver([&](const TransitionResult&) { ++observer_calls; });

    if (lc.initialize().status != TransitionStatus::Faulted || lc.isInitialized())
    {
        throw std::runtime_error("lifecycle init failure check failed");
    }
    if (!lc.recover().ok() || lc.getState() != LifecycleState::Constructed)
    {
        throw std::runtime_error("lifecycle recover to Constructed failed");
    }

    allow_init = true;
    if (!lc.initialize().ok() || !lc.isInitialized())
    {
        throw std::runtime_error("lifecycle initialize failed");
    }
    if (lc.start().status != TransitionStatus::Rejected || lc.getState() != LifecycleState::Ready)
    {
        throw std::runtime_error("lifecycle start refusal check failed");
    }

    allow_start = true;
    std::atomic<bool> stop_reader { false };
    std::atomic<bool> reader_bad { false };
    std::thread reader([&]() {
        while (!stop_reader.load(std::memory_order_acquire))
        {
            const auto snap = lc.getSnapshot();
            const bool expected_running = snap.state == LifecycleState::Running
                && snap.trans_state == LifecycleTransition::None;
            if (snap.isRunning() != expected_running)
            {
                reader_bad.store(true, std::memory_order_release);
                break;
            }
        }
    });

    if (!lc.start().ok() || !lc.isRunning())
    {
        stop_reader.store(true, std::memory_order_release);
        reader.join();
        throw std::runtime_error("lifecycle start failed");
    }

    throw_on_stop = true;
    trigger_reentry = true;
    const auto fault_res = lc.stop();
    if (fault_res.status != TransitionStatus::Faulted || !fault_res.exception
        || reentry_status != TransitionStatus::ReentrantCall)
    {
        stop_reader.store(true, std::memory_order_release);
        reader.join();
        throw std::runtime_error("lifecycle fault/reentry check failed");
    }
    bool caught = false;
    try
    {
        fault_res.rethrowIfException();
    }
    catch (const std::runtime_error&)
    {
        caught = true;
    }
    if (!caught)
    {
        stop_reader.store(true, std::memory_order_release);
        reader.join();
        throw std::runtime_error("lifecycle rethrowIfException failed");
    }

    throw_on_stop = false;
    trigger_reentry = false;
    if (!lc.recover().ok() || !lc.start().ok() || !lc.shutdown().ok())
    {
        stop_reader.store(true, std::memory_order_release);
        reader.join();
        throw std::runtime_error("lifecycle recover/shutdown sequence failed");
    }

    stop_reader.store(true, std::memory_order_release);
    reader.join();

    if (reader_bad.load(std::memory_order_acquire) || !lc.isFinished() || shutdown_calls != 1U
        || observer_calls == 0U || lc.start().status != TransitionStatus::InvalidTransition)
    {
        throw std::runtime_error("lifecycle post-shutdown invariant failed");
    }
}

} // namespace

int main(int argc, char** argv)
{
    try
    {
        if (bench::mem::hasArg(argc, argv, "--child"))
        {
            return runChild(argc, argv);
        }
        const std::vector<std::string_view> prefixes { "aw_" };
        const auto before = bench::mem::listShmFiles(prefixes);
        const std::string suffix = std::to_string(::getpid());
        runInline(argv[0], "bench/m2b_inline_" + suffix);
        runRawPool(argv[0], "bench/m2b_raw_" + suffix);
        runNested(argv[0], "bench/m2b_nested_" + suffix);
        runBlackboard(argv[0], "bench/m2b_bb_" + suffix);
        runLifecycle();
        const auto after = bench::mem::listShmFiles(prefixes);
        const auto residual = bench::mem::diffShmFiles(before, after);
        const auto residual_bytes = bench::mem::sumShmBytes(residual);
        std::cout << "M2b sanitizer verifier\n"
                  << "inline_64=PASS\nrawpool_1m=PASS\nserialized_nested4k=PASS\n"
                  << "blackboard=PASS\nlifecycle=PASS\n"
                  << "shm_residual_bytes=" << residual_bytes << '\n';
        if (!residual.empty())
        {
            throw std::runtime_error("sanitizer residual shared memory");
        }
        return 0;
    }
    catch (const std::exception& error)
    {
        std::cerr << "m2_sanitizer_error=" << error.what() << '\n';
        return 1;
    }
    catch (...)
    {
        std::cerr << "m2_sanitizer_error=unknown exception\n";
        return 1;
    }
}
