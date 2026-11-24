cmake_minimum_required(VERSION 3.8)
project(nvwa_gicp_benchmark)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)

find_package(ament_cmake REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(small_gicp REQUIRED)
find_package(OpenMP REQUIRED)

add_executable(prior_alignment_bench src/prior_alignment_bench.cpp)
target_include_directories(prior_alignment_bench PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(prior_alignment_bench
  ${PCL_LIBRARIES} small_gicp OpenMP::OpenMP_CXX)

install(TARGETS prior_alignment_bench DESTINATION lib/${PROJECT_NAME})

ament_package()
