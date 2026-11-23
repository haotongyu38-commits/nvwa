# NVWA — MEIC ROBOCON 双机器人系统
Unified ROS 2 Humble project for **TR (remote-controlled + optional vision assist)** and **BR (fully autonomous)**.

Both RGB-D cameras, Azure Kinect (primary) and RealSense D455 (secondary), are on BR; each robot has its own small computer. Livox MID360 drives BR odometry/terrain. The robots do not communicate during matches.

## Repository
- nvwa_common/ — testable geometry, semantic tower registry, safe interrupt reference
- nvwa_br/ — BR perception/navigation/mission integration plans
- nvwa_tr/ — light TR camera/MEIC LOGO assisted operation
- nvwa_interfaces/ — ROS 2 custom messages
- field/ — source-of-truth geometric field prior (no assumed coordinates)
- tests/ — synthetic unit tests
- docs/ — detailed architecture and honest status

Read [architecture](docs/ARCHITECTURE.md), [migration audit](docs/MIGRATION_AUDIT.md), [status](docs/STATUS.md).

## Quick check
```bash
python3 -m pip install numpy
python3 -m unittest discover -s tests -v
```

ROS interface build (on Ubuntu 22.04 with ROS2 Humble):
```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths nvwa_interfaces
```

Do NOT enable robot motor commands based on reference code. Hardware adapters and real-world acceptance remain pending.
