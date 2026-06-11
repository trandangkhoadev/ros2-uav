#include "request_handler.hpp"
#include <chrono>

RequestHandler::RequestHandler() : Node("request_handler")
{
    worker_ = std::thread([this]()
                          {
            while(true)
            {
                RCLCPP_INFO(get_logger(), "RequestHandler is publish mission");
                std::this_thread::sleep_for(std::chrono::seconds(1));
                publisher = create_publisher<std_msgs::msg::String>("/request", 10);
                std_msgs::msg::String msg;
                msg.data = "start mission";
                publisher->publish(msg);
            } });
}

RequestHandler::~RequestHandler()
{
    if (worker_.joinable())
    {
        worker_.join();
    }
}
