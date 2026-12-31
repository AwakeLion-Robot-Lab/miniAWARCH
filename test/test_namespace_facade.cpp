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
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>

// POSIX headers
#include <sys/types.h>

// GoogleTest library
#include <gtest/gtest.h>

// miniAWARCH library
#include "miniawarch/miniawarch.hpp"
#include "utils.hpp"

namespace facade_tf_links {

struct WorldLink: mar::tf::Link<WorldLink, double> {
    static constexpr std::string_view kName = "facade_world";
};

struct BaseLink: mar::tf::Link<BaseLink, double> {
    static constexpr std::string_view kName = "facade_base";
};

struct SensorLink: mar::tf::Link<SensorLink, double> {
    static constexpr std::string_view kName = "facade_sensor";
};

} // namespace facade_tf_links

namespace mar {
namespace tf {
    template<>
    struct Joint<facade_tf_links::BaseLink>:
        DynamicJoint<facade_tf_links::WorldLink, facade_tf_links::BaseLink> {
        using DynamicJoint::DynamicJoint;
    };

    template<>
    struct Joint<facade_tf_links::SensorLink>:
        FixedJoint<facade_tf_links::BaseLink, facade_tf_links::SensorLink> {
        using FixedJoint::FixedJoint;
    };
} // namespace tf
} // namespace mar

namespace {

struct FacadePodMsg {
    std::uint64_t timestamp_ns { 0ULL };
    std::uint32_t seq { 0U };
    float value { 0.0F };
};

constexpr std::array<std::byte, 9U> kCrcCheckBytes = {
    std::byte { '1' }, std::byte { '2' }, std::byte { '3' }, std::byte { '4' }, std::byte { '5' },
    std::byte { '6' }, std::byte { '7' }, std::byte { '8' }, std::byte { '9' },
};

static_assert(std::is_same_v<mar::Param<int>, mar::utils::Param<int>>);
static_assert(mar::ParamValueCpt<int>);
static_assert(std::is_same_v<mar::RTNode, mar::core::RTNode>);
static_assert(std::is_same_v<mar::RTNode::Ptr, std::unique_ptr<mar::core::RTNode>>);
static_assert(std::is_same_v<mar::RTNodeOption, mar::core::RTNodeOption>);
static_assert(std::is_same_v<mar::RTNodeStats, mar::core::RTNodeStats>);
static_assert(std::is_same_v<mar::tf::TransformEdgeSnapshot, mar::comm::TransformEdgeSnapshot>);
static_assert(mar::comm::layout::RTPayloadCpt<FacadePodMsg>);

static_assert(std::is_same_v<mar::Duration, mar::osal::Duration>);
static_assert(std::is_same_v<mar::MonotonicTimePoint, mar::osal::MonotonicTimePoint>);
static_assert(std::is_same_v<mar::PeriodicTimer, mar::osal::PeriodicTimer>);
static_assert(std::is_same_v<mar::Event, mar::osal::Event>);
static_assert(std::is_same_v<mar::WaitSet<>, mar::osal::WaitSet<>>);
static_assert(std::is_same_v<mar::WaitSet<8>, mar::osal::WaitSet<8>>);
static_assert(std::is_same_v<mar::Thread, mar::osal::Thread>);
static_assert(
    std::is_same_v<mar::SHM<mar::SHMType::Normal>, mar::osal::SHM<mar::osal::SHMType::Normal>>
);
static_assert(
    std::is_same_v<decltype(&mar::this_thread::getTID), decltype(&mar::osal::this_thread::getTID)>
);

static_assert(std::is_same_v<mar::UART, mar::hal::UART>);
static_assert(std::is_same_v<mar::UART::Ptr, std::unique_ptr<mar::hal::UART>>);
static_assert(std::is_same_v<mar::UARTOption, mar::hal::UARTOption>);
static_assert(std::is_same_v<mar::UARTParity, mar::hal::UARTParity>);
static_assert(std::is_same_v<mar::UARTFlushDirection, mar::hal::UARTFlushDirection>);
static_assert(std::is_same_v<mar::UARTStatus, mar::hal::UARTStatus>);
static_assert(std::is_same_v<mar::UARTIOResult, mar::hal::UARTIOResult>);
static_assert(
    std::is_same_v<decltype(&mar::resolveUSBTTY), decltype(&mar::hal::resolveUSBTTY)>
);
static_assert(mar::toString(mar::UARTParity::Even) == "Even");
static_assert(mar::toString(mar::UARTFlushDirection::Both) == "Both");
static_assert(mar::toString(mar::UARTStatus::WouldBlock) == "WouldBlock");
static_assert(std::is_same_v<mar::GPIO, mar::hal::GPIO>);
static_assert(std::is_same_v<mar::GPIO::Ptr, std::unique_ptr<mar::hal::GPIO>>);
static_assert(std::is_same_v<mar::GPIOOption, mar::hal::GPIOOption>);
static_assert(std::is_same_v<mar::GPIODirection, mar::hal::GPIODirection>);
static_assert(std::is_same_v<mar::GPIOEdge, mar::hal::GPIOEdge>);
static_assert(std::is_same_v<mar::GPIOBias, mar::hal::GPIOBias>);
static_assert(std::is_same_v<mar::GPIODrive, mar::hal::GPIODrive>);
static_assert(std::is_same_v<mar::GPIOEventType, mar::hal::GPIOEventType>);
static_assert(std::is_same_v<mar::GPIOEvent, mar::hal::GPIOEvent>);
static_assert(std::is_same_v<mar::GPIOChipInfo, mar::hal::GPIOChipInfo>);
static_assert(std::is_same_v<mar::GPIOLineInfo, mar::hal::GPIOLineInfo>);
static_assert(
    std::is_same_v<decltype(&mar::queryGPIOChipInfo), decltype(&mar::hal::queryGPIOChipInfo)>
);
static_assert(
    std::is_same_v<decltype(&mar::queryGPIOLineInfo), decltype(&mar::hal::queryGPIOLineInfo)>
);
static_assert(
    std::is_same_v<decltype(&mar::findGPIOLineByName), decltype(&mar::hal::findGPIOLineByName)>
);
static_assert(mar::toString(mar::GPIODirection::Output) == "Output");
static_assert(mar::toString(mar::GPIOEdge::Rising) == "Rising");
static_assert(mar::toString(mar::GPIOBias::PullUp) == "PullUp");
static_assert(mar::toString(mar::GPIODrive::OpenDrain) == "OpenDrain");
static_assert(mar::toString(mar::GPIOEventType::FallingEdge) == "FallingEdge");
static_assert(std::is_same_v<mar::SPI, mar::hal::SPI>);
static_assert(std::is_same_v<mar::SPI::Ptr, std::unique_ptr<mar::hal::SPI>>);
static_assert(std::is_same_v<mar::SPIOption, mar::hal::SPIOption>);
static_assert(std::is_same_v<mar::SPIMode, mar::hal::SPIMode>);
static_assert(std::is_same_v<mar::SPIBitOrder, mar::hal::SPIBitOrder>);
static_assert(std::is_same_v<mar::SPITransfer, mar::hal::SPITransfer>);
static_assert(mar::toString(mar::SPIMode::Mode3) == "Mode3");
static_assert(mar::toString(mar::SPIBitOrder::LSBFirst) == "LSBFirst");
static_assert(std::is_same_v<mar::PWM, mar::hal::PWM>);
static_assert(std::is_same_v<mar::PWM::Ptr, std::unique_ptr<mar::hal::PWM>>);
static_assert(std::is_same_v<mar::PWMOption, mar::hal::PWMOption>);
static_assert(std::is_same_v<mar::PWMPolarity, mar::hal::PWMPolarity>);
static_assert(mar::toString(mar::PWMPolarity::Normal) == "normal");

static_assert(mar::kCacheLineSize == mar::utils::kCacheLineSize);
static_assert(std::is_same_v<decltype(mar::kCacheLineSize), decltype(mar::utils::kCacheLineSize)>);
static_assert(std::is_same_v<mar::SPSCQueue<int>, mar::utils::SPSCQueue<int>>);
static_assert(std::is_same_v<mar::MPMCQueue<int>, mar::utils::MPMCQueue<int>>);
static_assert(std::is_same_v<mar::MemPool, mar::utils::MemPool>);
static_assert(std::is_same_v<mar::PacketBuffer, mar::utils::PacketBuffer>);
static_assert(std::is_same_v<mar::Logger, mar::utils::Logger>);
static_assert(std::is_same_v<mar::Logger::Ptr, std::unique_ptr<mar::utils::Logger>>);
static_assert(std::is_same_v<mar::TCPAppender, mar::utils::TCPAppender>);
static_assert(std::is_same_v<mar::TCPLogFormat, mar::utils::TCPLogFormat>);
static_assert(std::is_same_v<decltype(&mar::getLogger), decltype(&mar::utils::getLogger)>);
static_assert(std::is_same_v<mar::YAMLConfig, mar::utils::YAMLConfig>);
static_assert(std::is_same_v<mar::CRC32C, mar::utils::CRC32C>);
static_assert(mar::crc32c(kCrcCheckBytes) == mar::utils::crc32c(kCrcCheckBytes));
static_assert(mar::crc32c(kCrcCheckBytes) == 0xE3069283U);
static_assert(mar::CRC32C::compute(kCrcCheckBytes) == 0xE3069283U);

static_assert(std::is_same_v<mar::Blackboard, mar::comm::Blackboard>);
static_assert(
    std::is_same_v<mar::Publisher<FacadePodMsg>, mar::comm::ipc::Publisher<FacadePodMsg>>
);
static_assert(
    std::is_same_v<mar::Subscriber<FacadePodMsg>, mar::comm::ipc::Subscriber<FacadePodMsg>>
);
static_assert(std::is_same_v<
              mar::SEAMSynchronizer<4, FacadePodMsg, FacadePodMsg>,
              mar::comm::ipc::SEAMSynchronizer<4, FacadePodMsg, FacadePodMsg>>);
static_assert(std::is_same_v<
              mar::LatestTimeSynchronizer<FacadePodMsg, FacadePodMsg>,
              mar::comm::ipc::LatestTimeSynchronizer<FacadePodMsg, FacadePodMsg>>);
static_assert(std::is_same_v<mar::TICSync<>, mar::comm::TICSync<>>);
static_assert(std::is_same_v<mar::TICSync<32>, mar::comm::TICSync<32>>);
static_assert(std::is_same_v<mar::TICSyncMode, mar::comm::TICSyncMode>);
static_assert(std::is_same_v<mar::TICSyncState, mar::comm::TICSyncState>);
static_assert(std::is_same_v<mar::TICSyncUpdateStatus, mar::comm::TICSyncUpdateStatus>);
static_assert(std::is_same_v<mar::TICSyncOption, mar::comm::TICSyncOption>);
static_assert(std::is_same_v<mar::TICSyncStats, mar::comm::TICSyncStats>);
static_assert(std::is_same_v<mar::TICSyncSnapshot, mar::comm::TICSyncSnapshot>);
static_assert(
    std::is_same_v<mar::CounterUnwrapper<std::uint32_t>, mar::comm::CounterUnwrapper<std::uint32_t>>
);
static_assert(mar::RawPODMessageCpt<mar::TICSyncSnapshot>);
static_assert(mar::toString(mar::TICSyncMode::TwoWay) == "TwoWay");
static_assert(mar::toString(mar::TICSyncState::Synced) == "Synced");
static_assert(mar::toString(mar::TICSyncUpdateStatus::Accepted) == "Accepted");
static_assert(std::is_same_v<mar::ReceivePolicy, mar::comm::ReceivePolicy>);
static_assert(std::is_same_v<mar::ChannelMode, mar::comm::layout::ChannelMode>);
static_assert(std::is_same_v<mar::ServiceEmpty, mar::comm::ipc::ServiceEmpty>);
static_assert(std::is_same_v<mar::ServicePeerInfo, mar::comm::ipc::ServicePeerInfo>);
static_assert(std::is_same_v<mar::ServiceError, mar::comm::ipc::ServiceError>);
static_assert(std::is_same_v<mar::RetryConfig, mar::comm::ipc::RetryConfig>);
static_assert(
    std::is_same_v<mar::ServiceResult<FacadePodMsg>, mar::comm::ipc::ServiceResult<FacadePodMsg>>
);
static_assert(
    std::is_same_v<mar::PendingCall<FacadePodMsg>, mar::comm::ipc::PendingCall<FacadePodMsg>>
);
static_assert(std::is_same_v<
              mar::ServiceServer<FacadePodMsg, FacadePodMsg>,
              mar::comm::ipc::ServiceServer<FacadePodMsg, FacadePodMsg>>);
static_assert(std::is_same_v<
              mar::ServiceClient<FacadePodMsg, FacadePodMsg>,
              mar::comm::ipc::ServiceClient<FacadePodMsg, FacadePodMsg>>);
static_assert(mar::ServicePayloadCpt<FacadePodMsg>);
static_assert(!mar::ServicePayloadCpt<std::string>);
static_assert(mar::toString(mar::ServiceError::Timeout) == "Timeout");
static_assert(mar::isTransientServiceError(mar::ServiceError::NoServer));
static_assert(!mar::isTransientServiceError(mar::ServiceError::ContractMismatch));
static_assert(
    mar::RawPODMessageCpt<FacadePodMsg> == mar::comm::layout::RawPODMessageCpt<FacadePodMsg>
);
static_assert(mar::RawPODMessageCpt<FacadePodMsg>);
static_assert(!mar::RawPODMessageCpt<std::string>);

static_assert(std::is_same_v<
              mar::tf::StaticTransform<facade_tf_links::SensorLink>,
              mar::comm::StaticTransform<facade_tf_links::SensorLink>>);
static_assert(std::is_same_v<
              mar::tf::DynamicTransform<facade_tf_links::BaseLink>,
              mar::comm::DynamicTransform<facade_tf_links::BaseLink>>);

static_assert(std::is_same_v<mar::urdf::Model, mar::utils::urdf::Model>);
static_assert(std::is_same_v<mar::urdf::Link, mar::utils::urdf::Link>);
static_assert(std::is_same_v<mar::urdf::Joint, mar::utils::urdf::Joint>);
static_assert(std::is_same_v<mar::urdf::Rotation, mar::utils::urdf::Rotation>);
static_assert(std::is_same_v<mar::urdf::JointKinematics<double>, mar::tf::JointKinematics<double>>);
static_assert(!std::is_same_v<mar::urdf::Rotation, mar::tf::Rotation<double>>);
static_assert(!std::is_same_v<mar::urdf::Joint, mar::tf::Joint<facade_tf_links::SensorLink>>);

static_assert(std::is_same_v<mar::Lifecycle, mar::core::Lifecycle>);
static_assert(std::is_same_v<mar::LifecycleSnapshot, mar::core::LifecycleSnapshot>);
static_assert(std::is_same_v<mar::LifecycleState, mar::core::LifecycleState>);
static_assert(std::is_same_v<mar::LifecycleTransition, mar::core::LifecycleTransition>);
static_assert(std::is_same_v<mar::TransitionStatus, mar::core::TransitionStatus>);
static_assert(std::is_same_v<mar::TransitionResult, mar::core::TransitionResult>);
static_assert(mar::RawPODMessageCpt<mar::LifecycleSnapshot>);
static_assert(
    mar::isValidTransition(mar::LifecycleState::Constructed, mar::LifecycleTransition::Initialize)
);
static_assert(mar::toString(mar::LifecycleState::Running) == "Running");
static_assert(mar::toString(mar::LifecycleTransition::Start) == "Start");
static_assert(mar::toString(mar::TransitionStatus::Succeeded) == "Succeeded");
static_assert(std::is_same_v<mar::LifecycleCommand, mar::core::LifecycleCommand>);
static_assert(std::is_same_v<mar::LifecycleServiceRequest, mar::core::LifecycleServiceRequest>);
static_assert(std::is_same_v<mar::LifecycleServiceResponse, mar::core::LifecycleServiceResponse>);
static_assert(std::is_same_v<mar::LifecycleService, mar::core::LifecycleService>);
static_assert(std::is_same_v<mar::NodeStats, mar::core::NodeStats>);
static_assert(std::is_same_v<mar::NodeOption, mar::core::NodeOption>);
static_assert(std::is_same_v<mar::Node, mar::core::Node>);
static_assert(mar::toString(mar::LifecycleCommand::GetState) == "GetState");
static_assert(std::is_same_v<mar::ExecMode, mar::core::ExecMode>);
static_assert(std::is_same_v<mar::WaitStrategy, mar::core::WaitStrategy>);
static_assert(std::is_same_v<mar::FaultPolicy, mar::core::FaultPolicy>);
static_assert(std::is_same_v<mar::ExecGroupOption, mar::core::ExecGroupOption>);
static_assert(std::is_same_v<mar::NodeExecOption, mar::core::NodeExecOption>);
static_assert(std::is_same_v<mar::ExecutorOption, mar::core::ExecutorOption>);
static_assert(std::is_same_v<mar::ExecutorGroupStats, mar::core::ExecutorGroupStats>);
static_assert(std::is_same_v<mar::Executor, mar::core::Executor>);
static_assert(std::is_same_v<mar::Executor::Ptr, std::unique_ptr<mar::core::Executor>>);
static_assert(mar::toString(mar::ExecMode::Periodic) == "Periodic");
static_assert(mar::toString(mar::WaitStrategy::WaitSet) == "WaitSet");
static_assert(mar::toString(mar::FaultPolicy::ShutdownAll) == "ShutdownAll");

constexpr double kPi = 3.14159265358979323846;

mar::tf::Rotation<double> rotZ(double rad) noexcept
{
    return mar::tf::Rotation<double> { std::cos(rad * 0.5), 0.0, 0.0, std::sin(rad * 0.5) };
}

TEST(NamespaceFacadeTest, DirectOneHopOsalUtilsAndCommExports)
{
    EXPECT_EQ(&mar::this_thread::getTID, &mar::osal::this_thread::getTID);
    const pid_t main_tid = mar::this_thread::getTID();
    EXPECT_GT(main_tid, 0);

    std::atomic<pid_t> worker_tid { 0 };
    mar::Thread worker([&worker_tid]() {
        worker_tid.store(mar::this_thread::getTID(), std::memory_order_release);
    });
    worker.join();
    EXPECT_GT(worker_tid.load(std::memory_order_acquire), 0);

    const mar::Duration period = mar::Duration::fromMilliseconds(2);
    const mar::MonotonicTimePoint now = mar::MonotonicTimePoint::now();
    EXPECT_GT(now.nanoseconds(), 0LL);
    mar::PeriodicTimer timer(period);
    EXPECT_EQ(timer.period(), period);

    mar::Event evt;
    mar::WaitSet<4> wait_set;
    ASSERT_TRUE(wait_set.add(evt, 7U));
    ASSERT_TRUE(evt.notify());
    const mar::WaitResult wait_res = wait_set.tryWait();
    EXPECT_EQ(wait_res.status, mar::WaitStatus::Ready);
    ASSERT_EQ(wait_res.events.size(), 1U);
    EXPECT_EQ(wait_res.events[0].tag, 7U);
    const auto count = evt.tryWait();
    ASSERT_TRUE(count.has_value());
    EXPECT_EQ(*count, 1ULL);

    mar::SHM<mar::SHMType::Normal> shm(mar::test::uniqueTestName("facade_shm"), 4096U);
    EXPECT_NE(shm.getData(), nullptr);

    mar::UART facade_uart;
    EXPECT_FALSE(facade_uart.isOpen());
    EXPECT_EQ(facade_uart.getFD(), -1);
    mar::UARTOption uart_opt {};
    uart_opt.baud_rate = 2'000'000U;
    EXPECT_NO_THROW(uart_opt.validate());

    mar::GPIO facade_gpio;
    EXPECT_FALSE(facade_gpio.isOpen());
    EXPECT_EQ(facade_gpio.getLineCount(), 0U);
    mar::GPIOOption gpio_opt {};
    EXPECT_NO_THROW(gpio_opt.validate());

    mar::SPI facade_spi;
    EXPECT_FALSE(facade_spi.isOpen());
    mar::SPIOption spi_opt {};
    EXPECT_NO_THROW(spi_opt.validate());

    mar::PWM facade_pwm;
    EXPECT_FALSE(facade_pwm.isOpen());
    mar::PWMOption pwm_opt {};
    EXPECT_NO_THROW(pwm_opt.validate());

    mar::Logger& root_logger = mar::getLogger();
    EXPECT_EQ(&root_logger, &mar::utils::getLogger());

    mar::SPSCQueue<int> spsc(4U);
    ASSERT_TRUE(spsc.push(11));
    int popped_spsc = 0;
    ASSERT_TRUE(spsc.pop(popped_spsc));
    EXPECT_EQ(popped_spsc, 11);

    mar::MPMCQueue<int> mpmc(4U);
    ASSERT_TRUE(mpmc.push(22));
    int popped_mpmc = 0;
    ASSERT_TRUE(mpmc.pop(popped_mpmc));
    EXPECT_EQ(popped_mpmc, 22);

    const std::size_t pool_bytes = mar::MemPool::getTotalSize(4U, 64U);
    mar::test::AlignedBuffer pool_buf(pool_bytes);
    mar::MemPool pool(pool_buf.data(), pool_buf.size(), 4U, 64U, true);
    EXPECT_EQ(pool.getSlotCount(), 4U);

    const std::size_t pkt_bytes = mar::PacketBuffer::getRegionSize(4U, 64U);
    mar::test::AlignedBuffer pkt_buf(pkt_bytes);
    mar::PacketBuffer pkt(pkt_buf.data(), pkt_buf.size(), 4U, 64U, true);
    EXPECT_EQ(pkt.getSlotCount(), 4U);

    const mar::YAMLConfig cfg = mar::YAMLConfig::fromString("control:\n  rate_hz: 250\n");
    EXPECT_EQ(cfg.get<int>("control.rate_hz"), 250);

    const char* check_str = "123456789";
    EXPECT_EQ(mar::crc32c(check_str, 9U), 0xE3069283U);
    EXPECT_EQ(mar::CRC32C::compute(kCrcCheckBytes), 0xE3069283U);

    mar::Blackboard bb("facade_bb/" + mar::test::uniqueTestName("kv"));
    bb.add("gain", 3.5).create();
    const auto gain = bb.get<double>("gain");
    ASSERT_TRUE(gain.has_value());
    EXPECT_DOUBLE_EQ(*gain, 3.5);

    const std::string topic = "facade_ipc/" + mar::test::uniqueTestName("pod");
    mar::Publisher<FacadePodMsg> pub(topic);
    mar::Subscriber<FacadePodMsg> sub(topic, mar::ReceivePolicy::Sequential);
    EXPECT_EQ(pub.getChannelMode(), mar::ChannelMode::Inline);

    ASSERT_TRUE(pub.publish(FacadePodMsg { 10'000'000ULL, 1U, 4.25F }));
    FacadePodMsg rx {};
    ASSERT_TRUE(sub.subscribe(rx));
    EXPECT_EQ(rx.seq, 1U);
    EXPECT_FLOAT_EQ(rx.value, 4.25F);

    mar::SEAMSynchronizer<4, FacadePodMsg, FacadePodMsg> seam(mar::Duration::fromMilliseconds(5));
    ASSERT_TRUE(seam.push<0>(FacadePodMsg { 10'000'000ULL, 1U, 1.0F }));
    ASSERT_TRUE(seam.push<1>(FacadePodMsg { 10'500'000ULL, 2U, 2.0F }));
    const auto seam_pair = seam.trySync();
    ASSERT_TRUE(seam_pair.has_value());
    EXPECT_EQ(std::get<0>(*seam_pair).seq, 1U);
    EXPECT_EQ(std::get<1>(*seam_pair).seq, 2U);

    mar::LatestTimeSynchronizer<FacadePodMsg, FacadePodMsg> latest;
    ASSERT_TRUE(latest.push<0>(FacadePodMsg { 10'000'000ULL, 1U, 1.0F }));
    ASSERT_TRUE(latest.push<1>(FacadePodMsg { 10'000'000ULL, 2U, 2.0F }));
    ASSERT_TRUE(latest.push<1>(FacadePodMsg { 20'000'000ULL, 3U, 3.0F }));
    ASSERT_TRUE(latest.push<0>(FacadePodMsg { 20'000'000ULL, 4U, 4.0F }));
    const auto latest_pair = latest.trySync();
    ASSERT_TRUE(latest_pair.has_value());
    EXPECT_EQ(std::get<0>(*latest_pair).seq, 4U);
    EXPECT_EQ(std::get<1>(*latest_pair).seq, 3U);

    const std::string svc_name = "facade_svc/" + mar::test::uniqueTestName("echo");
    mar::ServiceServer<FacadePodMsg, FacadePodMsg> svc_server(svc_name);
    svc_server.setHandler([](const FacadePodMsg& req) {
        FacadePodMsg resp = req;
        resp.value *= 2.0F;
        return mar::ServiceResult<FacadePodMsg>::ok(resp);
    });
    mar::ServiceClient<FacadePodMsg, FacadePodMsg> svc_client(svc_name);
    auto pending = svc_client.callAsync(
        FacadePodMsg { 123ULL, 9U, 3.5F },
        mar::Duration::fromMilliseconds(500)
    );
    ASSERT_TRUE(pending.ok());
    EXPECT_EQ(svc_server.process(), 1U);
    const auto svc_res = pending.value->wait();
    ASSERT_TRUE(svc_res.ok());
    EXPECT_EQ(svc_res.value->seq, 9U);
    EXPECT_FLOAT_EQ(svc_res.value->value, 7.0F);

    mar::Lifecycle lc("facade_node");
    EXPECT_EQ(lc.getName(), "facade_node");
    EXPECT_EQ(lc.getState(), mar::LifecycleState::Constructed);
    EXPECT_EQ(lc.getTransState(), mar::LifecycleTransition::None);
    const mar::TransitionResult init_res = lc.initialize();
    EXPECT_TRUE(init_res.ok());
    EXPECT_EQ(init_res.to, mar::LifecycleState::Ready);
    const mar::TransitionResult start_res = lc.start();
    EXPECT_TRUE(start_res.ok());
    EXPECT_TRUE(lc.isRunning());
    const mar::LifecycleSnapshot snap = lc.getSnapshot();
    EXPECT_TRUE(snap.isRunning());
    EXPECT_TRUE(snap.initialized);
    const mar::TransitionResult shut_res = lc.shutdown();
    EXPECT_TRUE(shut_res.ok());
    EXPECT_TRUE(lc.isFinished());

    mar::Node facade_node("facade_node_unit");
    EXPECT_EQ(facade_node.resolveName("out"), "facade_node_unit/out");
    ASSERT_TRUE(facade_node.initialize().ok());
    ASSERT_TRUE(facade_node.start().ok());
    EXPECT_TRUE(facade_node.step(mar::TickInfo {}));
    EXPECT_EQ(facade_node.getStats().tick_count, 1ULL);
    ASSERT_TRUE(facade_node.shutdown().ok());
    EXPECT_TRUE(facade_node.isFinished());

    mar::Executor facade_exec;
    std::atomic<int> facade_ticks { 0 };
    mar::Node exec_node(
        "facade_exec_node",
        {},
        [&facade_ticks, &facade_exec](const mar::TickInfo&) {
            if (facade_ticks.fetch_add(1, std::memory_order_acq_rel) + 1 >= 2)
            {
                facade_exec.requestStop();
            }
        }
    );
    facade_exec.addNode(
        exec_node,
        mar::NodeExecOption { 0U, mar::ExecMode::Periodic, mar::Duration::fromMilliseconds(2), 0 }
    );
    facade_exec.spin();
    EXPECT_GE(facade_ticks.load(std::memory_order_acquire), 2);
    EXPECT_TRUE(exec_node.isFinished());
    EXPECT_GE(facade_exec.getGroupStats(0U).cycle_count, 2ULL);
}

TEST(NamespaceFacadeTest, UnifiedTfLocalAndSharedMemoryExports)
{
    using facade_tf_links::BaseLink;
    using facade_tf_links::SensorLink;
    using facade_tf_links::WorldLink;

    const mar::tf::Transform<double> t_world_base { { 2.0, 1.0, 0.0 }, rotZ(kPi * 0.5) };
    const mar::tf::Transform<double> t_base_sensor { { 1.0, 0.0, 0.5 },
                                                     mar::tf::Rotation<double>::identity() };

    const mar::tf::TransformTree<BaseLink, SensorLink> local_tree {
        mar::tf::Joint<BaseLink>(t_world_base),
        mar::tf::Joint<SensorLink>(t_base_sensor)
    };

    const auto local_tf = mar::tf::lookupTransform<WorldLink, SensorLink>(local_tree);
    EXPECT_NEAR(local_tf.translation.x, 2.0, 1e-12);
    EXPECT_NEAR(local_tf.translation.y, 2.0, 1e-12);
    EXPECT_NEAR(local_tf.translation.z, 0.5, 1e-12);

    const auto local_se3 = mar::tf::lookupSE3<WorldLink, SensorLink>(local_tree);
    EXPECT_NEAR(local_se3.x(), 2.0, 1e-12);
    EXPECT_NEAR(local_se3.y(), 2.0, 1e-12);
    EXPECT_NEAR(local_se3.z(), 0.5, 1e-12);

    const SensorLink::Pose sensor_pose(
        mar::tf::Translation<double> { 1.0, 0.0, 0.0 },
        mar::tf::Rotation<double>::identity()
    );
    const WorldLink::Pose cast_local = mar::tf::cast<WorldLink>(sensor_pose, local_tree);
    EXPECT_NEAR(cast_local.value.translation.x, 2.0, 1e-12);
    EXPECT_NEAR(cast_local.value.translation.y, 3.0, 1e-12);
    EXPECT_NEAR(cast_local.value.translation.z, 0.5, 1e-12);

    const mar::MonotonicTimePoint t0 = mar::MonotonicTimePoint::now();
    const mar::tf::StaticTransform<SensorLink>::Tree static_init {
        mar::tf::Joint<SensorLink>(t_base_sensor)
    };
    const mar::tf::StaticTransform<SensorLink> static_tf(
        "facade_tf_static/" + mar::test::uniqueTestName("s"),
        static_init
    );
    mar::tf::DynamicTransform<BaseLink> dynamic_tf(
        "facade_tf_dyn/" + mar::test::uniqueTestName("d")
    );
    dynamic_tf
        .setTransform<WorldLink, BaseLink>(t_world_base, t0, mar::Duration::fromSeconds(5), t0);

    const mar::MonotonicTimePoint t_query = t0 + mar::Duration::fromMilliseconds(1);
    const auto shm_tf =
        mar::tf::tryLookupTransform<WorldLink, SensorLink>(t_query, static_tf, dynamic_tf);
    ASSERT_TRUE(shm_tf.has_value());
    EXPECT_NEAR(shm_tf->translation.x, 2.0, 1e-12);
    EXPECT_NEAR(shm_tf->translation.y, 2.0, 1e-12);
    EXPECT_NEAR(shm_tf->translation.z, 0.5, 1e-12);

    const auto shm_se3 =
        mar::tf::tryLookupSE3<WorldLink, SensorLink>(t_query, static_tf, dynamic_tf);
    ASSERT_TRUE(shm_se3.has_value());
    EXPECT_NEAR(shm_se3->x(), 2.0, 1e-12);
    EXPECT_NEAR(shm_se3->y(), 2.0, 1e-12);
    EXPECT_NEAR(shm_se3->z(), 0.5, 1e-12);

    const auto shm_pose = mar::tf::tryCast<WorldLink>(sensor_pose, t_query, static_tf, dynamic_tf);
    ASSERT_TRUE(shm_pose.has_value());
    EXPECT_NEAR(shm_pose->value.translation.x, 2.0, 1e-12);
    EXPECT_NEAR(shm_pose->value.translation.y, 3.0, 1e-12);
    EXPECT_NEAR(shm_pose->value.translation.z, 0.5, 1e-12);
}

TEST(NamespaceFacadeTest, UrdfAndTfCoexistWithoutAmbiguity)
{
    constexpr std::string_view kUrdfXml = R"xml(
<robot name="facade_bot">
  <link name="base_link"/>
  <link name="sensor_link"/>
  <joint name="base_to_sensor" type="fixed">
    <parent link="base_link"/>
    <child link="sensor_link"/>
    <origin xyz="0.5 0.25 0.1" rpy="0 0 0"/>
  </joint>
</robot>
)xml";

    const mar::urdf::Model model = mar::urdf::Model::fromString(kUrdfXml, nullptr);
    EXPECT_EQ(model.getName(), "facade_bot");

    const auto root_ptr = model.getRoot();
    ASSERT_NE(root_ptr, nullptr);
    const mar::urdf::Link& urdf_root = *root_ptr;
    EXPECT_EQ(urdf_root.name, "base_link");

    const auto joint_ptr = model.getJoint("base_to_sensor");
    ASSERT_NE(joint_ptr, nullptr);
    const mar::urdf::Joint& urdf_joint = *joint_ptr;
    const mar::urdf::Rotation& urdf_rot = urdf_joint.parent_to_joint_origin_transform.rotation;
    const mar::urdf::Vector3& urdf_pos = urdf_joint.parent_to_joint_origin_transform.position;

    double qx = 0.0;
    double qy = 0.0;
    double qz = 0.0;
    double qw = 1.0;
    urdf_rot.getQuaternion(qx, qy, qz, qw);

    const mar::tf::Transform<double> tf_origin {
        mar::tf::Translation<double> { urdf_pos.x, urdf_pos.y, urdf_pos.z },
        mar::tf::Rotation<double> { qw, qx, qy, qz }
    };
    const mar::tf::TransformTree<facade_tf_links::SensorLink> tf_tree {
        mar::tf::Joint<facade_tf_links::SensorLink>(tf_origin)
    };
    const auto looked_up =
        mar::tf::lookupTransform<facade_tf_links::BaseLink, facade_tf_links::SensorLink>(tf_tree);
    EXPECT_NEAR(looked_up.translation.x, 0.5, 1e-12);
    EXPECT_NEAR(looked_up.translation.y, 0.25, 1e-12);
    EXPECT_NEAR(looked_up.translation.z, 0.1, 1e-12);
    EXPECT_NEAR(looked_up.rotation.w, 1.0, 1e-12);

    const mar::tf::Transform<double> direct_tf =
        mar::urdf::toTFTransform<double>(urdf_joint.parent_to_joint_origin_transform);
    EXPECT_NEAR(direct_tf.translation.x, 0.5, 1e-12);
    EXPECT_NEAR(direct_tf.rotation.w, 1.0, 1e-12);

    mar::SPSCQueue<std::unique_ptr<int>> move_only_q(4U);
    ASSERT_TRUE(move_only_q.push(std::make_unique<int>(77)));
    std::unique_ptr<int> popped;
    ASSERT_TRUE(move_only_q.pop(popped));
    ASSERT_NE(popped, nullptr);
    EXPECT_EQ(*popped, 77);
}

} // namespace
