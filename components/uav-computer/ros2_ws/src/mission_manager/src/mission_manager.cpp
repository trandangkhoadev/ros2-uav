#include "mission_manager.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cctype>
#include <functional>
#include <sstream>
#include <utility>
#include <vector>
#include <fstream>

using namespace std::chrono_literals;

namespace
{
constexpr char kModeName[] = "ROS 2 Drone Control";

std::string lowercase(std::string value)
{
  std::transform(
    value.begin(), value.end(), value.begin(),
    [](unsigned char character) {return static_cast<char>(std::tolower(character));});
  return value;
}

float degreesToRadians(float degrees)
{
  return degrees * static_cast<float>(M_PI) / 180.0F;
}
}  // namespace

DroneControlMode::DroneControlMode(rclcpp::Node & node)
: ModeBase(node, Settings{kModeName}.userSelectable(false))
{
  goto_setpoint_ = std::make_shared<px4_ros2::MulticopterGotoSetpointType>(*this);
  local_position_ = std::make_shared<px4_ros2::OdometryLocalPosition>(*this);
}

void DroneControlMode::onActivate()
{
  std::lock_guard<std::mutex> lock(target_mutex_);
  bool xy_valid = local_position_->positionXYValid();
  bool z_valid = local_position_->positionZValid();
  RCLCPP_INFO(node().get_logger(), "onActivate: xy_valid=%d, z_valid=%d", xy_valid, z_valid);
  if (!target_position_ned_m_ && xy_valid && z_valid)
  {
    target_position_ned_m_ = local_position_->positionNed();
    RCLCPP_INFO(node().get_logger(), "onActivate: Set target_position_ned_m_ to (%.2f, %.2f, %.2f)",
                target_position_ned_m_->x(), target_position_ned_m_->y(), target_position_ned_m_->z());
  }
  {
    std::ofstream log_file("/debug_logs/uav.log", std::ios::app);
    if (log_file.is_open()) {
      log_file << "onActivate: xy_valid=" << xy_valid << ", z_valid=" << z_valid << "\n";
      if (target_position_ned_m_) {
        log_file << "onActivate: Set target_position_ned_m_ to (" 
                 << target_position_ned_m_->x() << ", " 
                 << target_position_ned_m_->y() << ", " 
                 << target_position_ned_m_->z() << ")\n";
      }
    }
  }
  RCLCPP_INFO(node().get_logger(), "ROS 2 position-control mode activated");
}

void DroneControlMode::onDeactivate()
{
  std::lock_guard<std::mutex> lock(target_mutex_);
  target_position_ned_m_ = std::nullopt;
  RCLCPP_INFO(node().get_logger(), "ROS 2 position-control mode deactivated");
}

void DroneControlMode::updateSetpoint(float)
{
  std::lock_guard<std::mutex> lock(target_mutex_);
  if (!target_position_ned_m_) {
    if (local_position_->positionXYValid() && local_position_->positionZValid()) {
      target_position_ned_m_ = local_position_->positionNed();
      RCLCPP_INFO(node().get_logger(), "DroneControlMode: Target position initialized to current position (%.2f, %.2f, %.2f)",
                  target_position_ned_m_->x(), target_position_ned_m_->y(), target_position_ned_m_->z());
    } else {
      RCLCPP_WARN_THROTTLE(
        node().get_logger(), *node().get_clock(), 2000,
        "No valid local-position target is available");
      return;
    }
  }

  Eigen::Vector3f current_pos{0.0f, 0.0f, 0.0f};
  if (local_position_->positionXYValid() && local_position_->positionZValid()) {
    current_pos = local_position_->positionNed();
  }
  RCLCPP_INFO_THROTTLE(node().get_logger(), *node().get_clock(), 1000,
                       "updateSetpoint: Current pos (%.2f, %.2f, %.2f) -> Target pos (%.2f, %.2f, %.2f)",
                       current_pos.x(), current_pos.y(), current_pos.z(),
                       target_position_ned_m_->x(), target_position_ned_m_->y(), target_position_ned_m_->z());

  {
    std::ofstream log_file("/debug_logs/uav.log", std::ios::app);
    if (log_file.is_open()) {
      log_file << "updateSetpoint: Current pos (" 
               << current_pos.x() << ", " << current_pos.y() << ", " << current_pos.z() 
               << ") -> Target pos (" 
               << target_position_ned_m_->x() << ", " << target_position_ned_m_->y() << ", " << target_position_ned_m_->z() 
               << ")\n";
    }
  }

  goto_setpoint_->update(
    *target_position_ned_m_, target_heading_rad_, max_horizontal_speed_m_s_,
    max_vertical_speed_m_s_);
}

void DroneControlMode::setTarget(
  const Eigen::Vector3f & position_ned_m,
  std::optional<float> heading_rad,
  std::optional<float> max_horizontal_speed_m_s,
  std::optional<float> max_vertical_speed_m_s)
{
  std::lock_guard<std::mutex> lock(target_mutex_);
  target_position_ned_m_ = position_ned_m;
  target_heading_rad_ = heading_rad;
  max_horizontal_speed_m_s_ = max_horizontal_speed_m_s;
  max_vertical_speed_m_s_ = max_vertical_speed_m_s;
}

bool DroneControlMode::currentPosition(Eigen::Vector3f & position_ned_m) const
{
  if (!local_position_->positionXYValid() || !local_position_->positionZValid()) {
    return false;
  }
  position_ned_m = local_position_->positionNed();
  return true;
}

DroneControlExecutor::DroneControlExecutor(DroneControlMode & owned_mode)
: ModeExecutorBase(
    Settings{}.activate(Settings::Activation::ActivateImmediately), owned_mode),
  node_(owned_mode.node())
{
}

void DroneControlExecutor::onActivate()
{
  RCLCPP_INFO(node_.get_logger(), "PX4 control executor is active and ready for commands");
  scheduleMode(
    px4_ros2::ModeBase::kModeIDLoiter,
    [this](px4_ros2::Result result) { logResult("initial_loiter", result); },
    true);
}

void DroneControlExecutor::onDeactivate(DeactivateReason reason)
{
  cancelTakeoffTransitionTimer();
  RCLCPP_WARN(
    node_.get_logger(), "PX4 control executor deactivated (reason=%d)",
    static_cast<int>(reason));
}

void DroneControlExecutor::armVehicle()
{
  cancelTakeoffTransitionTimer();
  arm([this](px4_ros2::Result result) {logResult("arm", result);});
}

void DroneControlExecutor::disarmVehicle()
{
  cancelTakeoffTransitionTimer();
  disarm([this](px4_ros2::Result result) {logResult("disarm", result);});
}

void DroneControlExecutor::takeoffVehicle()
{
  cancelTakeoffTransitionTimer();
  takeoff([this](px4_ros2::Result result) {
    logResult("takeoff", result);
    if (result == px4_ros2::Result::Success) {
      holdPosition();
    }
  });
}

void DroneControlExecutor::landVehicle()
{
  cancelTakeoffTransitionTimer();
  land([this](px4_ros2::Result result) {logResult("land", result);});
}

void DroneControlExecutor::returnToLaunch()
{
  cancelTakeoffTransitionTimer();
  rtl([this](px4_ros2::Result result) {logResult("rtl", result);});
}

void DroneControlExecutor::holdPosition()
{
  cancelTakeoffTransitionTimer();
  scheduleMode(
    px4_ros2::ModeBase::kModeIDLoiter,
    [this](px4_ros2::Result result) {logResult("hold", result);});
}

void DroneControlExecutor::flyToTarget()
{
  cancelTakeoffTransitionTimer();
  scheduleMode(
    ownedMode().id(),
    [this](px4_ros2::Result result) {logResult("goto", result);});
}

void DroneControlExecutor::logResult(
  const std::string & operation, px4_ros2::Result result)
{
  if (result == px4_ros2::Result::Success) {
    RCLCPP_INFO(node_.get_logger(), "%s completed: %s", operation.c_str(),
      px4_ros2::resultToString(result));
  } else {
    RCLCPP_ERROR(node_.get_logger(), "%s completed: %s", operation.c_str(),
      px4_ros2::resultToString(result));
  }
}

void DroneControlExecutor::cancelTakeoffTransitionTimer()
{
  if (takeoff_transition_timer_) {
    takeoff_transition_timer_->cancel();
    takeoff_transition_timer_.reset();
  }
}

MissionManager::MissionManager()
: Node("mission_manager")
{
  control_mode_ = std::make_unique<DroneControlMode>(*this);
  control_executor_ = std::make_unique<DroneControlExecutor>(*control_mode_);

  status_publisher_ = create_publisher<std_msgs::msg::String>("/drone/status", 10);
  request_subscription_ = create_subscription<std_msgs::msg::String>(
    "/request", 10, std::bind(&MissionManager::handleRequest, this, std::placeholders::_1));

  // Subscribe to BatteryStatus
  battery_status_sub_ = create_subscription<px4_msgs::msg::BatteryStatus>(
    "/fmu/out/battery_status", 10,
    [this](const px4_msgs::msg::BatteryStatus::SharedPtr msg) {
      float percent = msg->remaining * 100.0f;
      if (std::abs(battery_remaining_percent_ - percent) > 0.5f || battery_remaining_percent_ < 0.0f) {
        battery_remaining_percent_ = percent;
        RCLCPP_INFO(get_logger(), "Battery Telemetry: Voltage = %.2f V, Remaining = %.1f%%",
          msg->voltage_v, battery_remaining_percent_);
      }
    });

  // Subscribe to VehicleStatus
  vehicle_status_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
    "/fmu/out/vehicle_status", 10,
    [this](const px4_msgs::msg::VehicleStatus::SharedPtr msg) {
      if (arming_state_ != msg->arming_state || nav_state_ != msg->nav_state) {
        arming_state_ = msg->arming_state;
        nav_state_ = msg->nav_state;
        RCLCPP_INFO(get_logger(), "Vehicle State Update: Arming State = %u, Navigation State = %u",
          arming_state_, nav_state_);
      }
    });

  registration_timer_ = create_wall_timer(1s, std::bind(&MissionManager::registerWithPx4, this));
  RCLCPP_INFO(get_logger(), "Waiting for PX4 to register the ROS 2 control mode");
  printHelp();
}

void MissionManager::registerWithPx4()
{
  if (registered_) {
    return;
  }

  RCLCPP_INFO(get_logger(), "Registering control mode with PX4...");
  registered_ = control_executor_->doRegister();
  if (registered_) {
    registration_timer_->cancel();
    publishStatus("ready");
    RCLCPP_INFO(get_logger(), "PX4 control mode registered successfully");
  } else {
    publishStatus("registration_failed");
    RCLCPP_ERROR(
      get_logger(),
      "PX4 registration failed; check the XRCE-DDS link and message-version compatibility");
  }
}

void MissionManager::handleRequest(const std_msgs::msg::String::SharedPtr msg)
{
  std::istringstream stream(msg->data);
  std::string command;
  stream >> command;
  command = lowercase(command);

  if (command == "help") {
    printHelp();
    return;
  }

  if (command == "status") {
    std::string arm_str = (arming_state_ == 2) ? "ARMED" : "DISARMED";
    RCLCPP_INFO(get_logger(), "--- Current UAV Status ---");
    RCLCPP_INFO(get_logger(), "Arming State: %s (%u)", arm_str.c_str(), arming_state_);
    RCLCPP_INFO(get_logger(), "Nav State: %u", nav_state_);
    RCLCPP_INFO(get_logger(), "Battery: %.1f%%", battery_remaining_percent_);
    
    std::string status_json = "{\"arming_state\":\"" + arm_str + 
                              "\",\"nav_state\":" + std::to_string(nav_state_) + 
                              ",\"battery\":" + std::to_string(battery_remaining_percent_) + "}";
    publishStatus(status_json);
    return;
  }

  if (!registered_) {
    RCLCPP_WARN(get_logger(), "Ignoring '%s': PX4 is not registered yet", command.c_str());
    publishStatus("not_ready");
    return;
  }

  if (command == "arm") {
    control_executor_->armVehicle();
  } else if (command == "disarm") {
    control_executor_->disarmVehicle();
  } else if (command == "takeoff") {
    control_executor_->takeoffVehicle();
  } else if (command == "land") {
    control_executor_->landVehicle();
  } else if (command == "rtl") {
    control_executor_->returnToLaunch();
  } else if (command == "hold" || command == "stop") {
    control_executor_->holdPosition();
  } else if (command == "goto" || command == "move") {
    float x;
    float y;
    float z;
    if (!(stream >> x >> y >> z)) {
      RCLCPP_ERROR(
        get_logger(), "Usage: %s <north_m> <east_m> <down_m> [heading_deg] [xy_m_s] [z_m_s]",
        command.c_str());
      return;
    }

    Eigen::Vector3f target{x, y, z};
    if (command == "move") {
      Eigen::Vector3f current_position;
      if (!control_mode_->currentPosition(current_position)) {
        RCLCPP_ERROR(get_logger(), "Cannot move relatively: local position is not valid");
        return;
      }
      target += current_position;
    }

    std::vector<float> optional_values;
    float value;
    while (stream >> value) {
      optional_values.push_back(value);
    }
    if (optional_values.size() > 3) {
      RCLCPP_ERROR(get_logger(), "Too many arguments for '%s'", command.c_str());
      return;
    }

    const std::optional<float> heading =
      optional_values.empty() ? std::nullopt :
      std::optional<float>{degreesToRadians(optional_values[0])};
    const std::optional<float> horizontal_speed =
      optional_values.size() < 2 ? std::nullopt :
      std::optional<float>{optional_values[1]};
    const std::optional<float> vertical_speed =
      optional_values.size() < 3 ? std::nullopt :
      std::optional<float>{optional_values[2]};

    control_mode_->setTarget(target, heading, horizontal_speed, vertical_speed);
    control_executor_->flyToTarget();
    RCLCPP_INFO(
      get_logger(), "%s target: N=%.2f E=%.2f D=%.2f m", command.c_str(),
      target.x(), target.y(), target.z());
  } else {
    RCLCPP_WARN(get_logger(), "Unknown drone command: '%s'", msg->data.c_str());
    printHelp();
    return;
  }

  publishStatus("command_accepted:" + command);
}

void MissionManager::publishStatus(const std::string & status)
{
  std_msgs::msg::String message;
  message.data = status;
  status_publisher_->publish(message);
}

void MissionManager::printHelp() const
{
  RCLCPP_INFO(
    get_logger(),
    "Commands on /request: status | arm | disarm | takeoff | land | rtl | hold | "
    "goto N E D [heading_deg] [xy_m_s] [z_m_s] | "
    "move dN dE dD [heading_deg] [xy_m_s] [z_m_s]");
}
