#pragma once
#include <thread>
#include <chrono>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>

class RequestHandler : public rclcpp::Node
{
public:
    RequestHandler();
    ~RequestHandler();

private:
    std::thread worker_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher;
};