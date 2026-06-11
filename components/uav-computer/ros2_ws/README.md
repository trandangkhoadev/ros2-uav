# UAV Computer ROS 2 Workspace

This workspace controls a PX4 multicopter through the
[PX4 ROS 2 Interface Library](https://docs.px4.io/main/en/ros2/px4_ros2_interface_lib).

## Dependencies

PX4 firmware, `px4_msgs`, and `px4_ros2_cpp` must use matching message
definitions. The pinned dependency revisions are in `px4_ros2.repos`.

```bash
cd ros2_ws
vcs import src < px4_ros2.repos
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --packages-up-to uav_bringup
source install/setup.bash
```

PX4 also needs a working XRCE-DDS client/agent connection. Verify that topics
such as `/fmu/out/vehicle_status` are visible before launching the controller.

## Run

```bash
ros2 launch uav_bringup uav.launch.py
```

The demo `request_handler` is disabled by default because it publishes
repeated requests. Enable it only for development:

```bash
ros2 launch uav_bringup uav.launch.py start_request_handler:=true
```

## Commands

Commands are published as strings on `/request`:

```bash
ros2 topic pub --once /request std_msgs/msg/String "{data: takeoff}"
ros2 topic pub --once /request std_msgs/msg/String "{data: 'move 5 0 0'}"
ros2 topic pub --once /request std_msgs/msg/String "{data: 'goto 10 5 -5 90 2 1'}"
ros2 topic pub --once /request std_msgs/msg/String "{data: hold}"
ros2 topic pub --once /request std_msgs/msg/String "{data: rtl}"
ros2 topic pub --once /request std_msgs/msg/String "{data: land}"
```

`goto` uses absolute local NED coordinates in metres. `move` uses relative NED
offsets. Therefore positive Z points down; an altitude 5 m above the local
origin is `D=-5`. Optional values are heading in degrees, maximum horizontal
speed, and maximum vertical speed.

The node publishes controller state on `/drone/status`. Always test in PX4
SITL before connecting motors or flying hardware.
