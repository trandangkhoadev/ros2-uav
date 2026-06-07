#include <memory>
#include <chrono>
#include <thread>
#include <rclcpp/rclcpp.hpp>

class MissionManager : public rclcpp::Node
{
public:
    MissionManager() : Node("mission_manager")
    {
        worker_ = std::thread([this]()
                              {
            while(true)
            {
                RCLCPP_INFO(get_logger(), "MissionManager is running");
                std::this_thread::sleep_for(std::chrono::seconds(1));
            } });
    }

    ~MissionManager()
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
    auto node = std::make_shared<MissionManager>();
    rclcpp::executors::MultiThreadedExecutor executor;
    executor.add_node(node);
    executor.spin();

    rclcpp::shutdown();
    return 0;
}
