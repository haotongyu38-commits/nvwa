cmake_minimum_required(VERSION 3.8)
project(nvwa_lidar_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# gen_robot_urdf.py 既作为可执行安装（命令行用），也随 share 一起安装（launch 里 import 用）。
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME})
install(FILES scripts/gen_robot_urdf.py DESTINATION share/${PROJECT_NAME}/launch)
# 雷达切换：profile 解析模块要能被 launch 直接 import（与 gen_robot_urdf.py 同法）；
# 两个脚本同时装成可执行，方便 `ros2 run nvwa_lidar_bringup lidar_netcheck`。
install(FILES scripts/lidar_profile.py DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS scripts/lidar_profile.py scripts/lidar_netcheck.py
        DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/gen_robot_urdf.py DESTINATION lib/${PROJECT_NAME})

ament_package()
