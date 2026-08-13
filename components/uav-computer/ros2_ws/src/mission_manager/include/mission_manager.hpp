#pragma once

#include <Eigen/Core>

#include <memory>
#include <mutex>
#include <optional>
#include <string>

#include <px4_ros2/components/mode.hpp>
#include <px4_ros2/components/mode_executor.hpp>
#include <px4_ros2/control/setpoint_types/multicopter/goto.hpp>
#include <px4_ros2/odometry/local_position.hpp>
#include <px4_ros2/utils/vehicle_command_sender.hpp>
#include <px4_ros2/vehicle_state/home_position.hpp>
#include <px4_ros2/utils/message_version.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <px4_msgs/msg/battery_status.hpp>
#include <px4_msgs/msg/vehicle_status.hpp>

class DroneControlMode : public px4_ros2::ModeBase
{
public:
  explicit DroneControlMode(rclcpp::Node & node);

  void onActivate() override;
  void onDeactivate() override;
  void updateSetpoint(float dt_s) override;

  void setTarget(
    const Eigen::Vector3f & position_ned_m,
    std::optional<float> heading_rad = std::nullopt,
    std::optional<float> max_horizontal_speed_m_s = std::nullopt,
    std::optional<float> max_vertical_speed_m_s = std::nullopt);
  bool currentPosition(Eigen::Vector3f & position_ned_m) const;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> localPosition() const { return local_position_; }

private:
  mutable std::mutex target_mutex_;
  std::shared_ptr<px4_ros2::MulticopterGotoSetpointType> goto_setpoint_;
  std::shared_ptr<px4_ros2::OdometryLocalPosition> local_position_;
  std::optional<Eigen::Vector3f> target_position_ned_m_;
  std::optional<float> target_heading_rad_;
  std::optional<float> max_horizontal_speed_m_s_;
  std::optional<float> max_vertical_speed_m_s_;
};

class DroneControlExecutor : public px4_ros2::ModeExecutorBase
{
public:
  explicit DroneControlExecutor(DroneControlMode & owned_mode);

  void onActivate() override;
  void onDeactivate(DeactivateReason reason) override;

  void armVehicle();
  void disarmVehicle();
  bool takeoffVehicle();
  void landVehicle();
  void returnToLaunch();
  void holdPosition();
  void flyToTarget();

private:
  void logResult(const std::string & operation, px4_ros2::Result result);

  rclcpp::Node & node_;
  std::shared_ptr<px4_ros2::VehicleCommandSender> general_command_sender_;
  std::shared_ptr<px4_ros2::HomePosition> home_position_;
};

class MissionManager : public rclcpp::Node
{
public:
  MissionManager();

private:
  void registerWithPx4();
  void handleRequest(const std_msgs::msg::String::SharedPtr msg);
  void publishStatus(const std::string & status);
  void printHelp() const;

  std::unique_ptr<DroneControlMode> control_mode_;
  std::unique_ptr<DroneControlExecutor> control_executor_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr request_subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr registration_timer_;
  bool registered_{false};

  // Telemetry subscriptions from PX4 via px4_msgs
  rclcpp::Subscription<px4_msgs::msg::BatteryStatus>::SharedPtr battery_status_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr vehicle_status_sub_;

  // Telemetry cache
  float battery_remaining_percent_{-1.0f};
  uint8_t arming_state_{0};
  uint8_t nav_state_{0};
};
