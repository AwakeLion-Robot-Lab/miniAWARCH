#pragma once

#include <rclcpp/rclcpp.hpp>

namespace ros2_bench {

class ScopedRclcpp {
public:
    ScopedRclcpp(int argc, char** argv)
    {
        rclcpp::init(argc, argv);
    }

    ScopedRclcpp(const ScopedRclcpp&) = delete;
    ScopedRclcpp& operator=(const ScopedRclcpp&) = delete;

    ~ScopedRclcpp()
    {
        (void)rclcpp::shutdown();
    }
};

inline rclcpp::QoS benchQos()
{
    return rclcpp::QoS(rclcpp::KeepLast(16)).reliable().durability_volatile();
}

} // namespace ros2_bench

int runRos2MemBench(int argc, char** argv);
