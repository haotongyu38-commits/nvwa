cmake_minimum_required(VERSION 3.8)
project(nvwa_lidar_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
# gen_robot_urdf.py 既作为可执行安装（命令行用），也随 share 一起安装（launch 里 import 用）。
install(DIRECTORY scripts DESTINATION share/${PROJECT_NAME})
install(FILES scripts/gen_robot_urdf.py DESTINATION share/${PROJECT_NAME}/launch)
install(PROGRAMS scripts/gen_robot_urdf.py DESTINATION lib/${PROJECT_NAME})

ament_package()
