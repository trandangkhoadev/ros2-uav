#pragma once

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <thread>

class RequestHandler : public rclcpp::Node
{
public:
    RequestHandler();
    ~RequestHandler();

private:
    std::thread worker_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher;
};