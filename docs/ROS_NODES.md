# ROS 2 BR monitoring and deployment
On Ubuntu 22.04 + ROS 2 Humble:
```bash
source /opt/ros/humble/setup.bash
cd /data/workspace/nvwa
colcon list
colcon build --symlink-install --packages-up-to nvwa_br_monitor
source install/setup.bash
ros2 launch nvwa_br_monitor tower_monitor.launch.py
```
Inputs:
- /br/tower/finished_reference — nvwa_interfaces/TowerState from externally verified completed operation
- /br/tower/observed — nvwa_interfaces/TowerState from trusted RGB-D geometry perception.
Output:
- /br/tower/events — nvwa_interfaces/TowerEvent after repeated consistent observations
- /tf — tower_NN_observed, dynamic, never a changed static transform.
Reference frame tower_site_NN must come from official measured field geometry (not fake dimensions). The monitor neither drives wheels nor implements a Mission BT/Action canceler.
ROS package compilation remains unverified on the actual onboard PCs.
