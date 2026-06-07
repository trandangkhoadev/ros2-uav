#include <memory>
#include <chrono>
#include <thread>
#include <rclcpp/rclcpp.hpp>

class RequestHandler : public rclcpp::Node
{
public:
    RequestHandler() : Node("request_handler")
    {
        worker_ = std::thread([this]()
                              {
            while(true)
            {
                RCLCPP_INFO(get_logger(), "RequestHandler is running");
                std::this_thread::sleep_for(std::chrono::seconds(1));
            } });
    }

    ~RequestHandler()
    {
        if (worker_.joinable())
        {
            worker_.join();
        }
    }

private:
    std::thread worker_;
};

int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<RequestHandler>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
