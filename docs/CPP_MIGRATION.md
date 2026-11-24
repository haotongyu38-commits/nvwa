# Production C++17 migration policy
All executable software is C++17 (ROS rclcpp, OpenCV, Eigen, PCL and TensorRT). All launch files are XML.
Old R8 Python files in research are non-runtime read-only historical material, not production scripts.
C++ common header modules: geometry.hpp, ball.hpp, placement.hpp, tower.hpp, interrupt.hpp, topology.hpp.
BR tower monitor and site TF now use rclcpp; TR logo PnP uses OpenCV SOLVEPNP_IPPE in C++.
CMake and colcon are the only production build mechanism. CTest is used for C++ unit tests.
Next: C++ RGB-D cuboid plane/line/corner robust optimization, C++ tracking adapter, LiDAR feature localizer, Nav2/BT action adapter, C++ official field map generator.
