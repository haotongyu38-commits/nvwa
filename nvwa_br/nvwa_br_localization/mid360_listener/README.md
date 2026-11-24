# mid360_listener

ROS 2 Humble subscriber for a Livox MID-360 configured with `xfer_format: 1`.

## Build

Copy this package into `~/ros_ws/src`, then run:

```bash
cd ~/ros_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select mid360_listener
source install/setup.bash
```

## Run

Start the Livox driver first, then:

```bash
ros2 run mid360_listener mid360_listener_node
```

The node subscribes to `/livox/lidar` (`livox_ros_driver2/msg/CustomMsg`) and
`/livox/imu` (`sensor_msgs/msg/Imu`). It prints one status summary per second.
