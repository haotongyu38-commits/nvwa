# 通用 CMake 辅助：所有 nvwa 包共用。
#
# 用 include(nvwa_helpers) 引入；调用方需先把本仓库的 cmake/ 目录加进 CMAKE_MODULE_PATH。
#
# 设计约束（见 AGENTS.md 第 2 节）：
#   * 纯算法库（nvwa_facts / nvwa_geometry / nvwa_tracking / nvwa_inference）
#     只用这个文件里的 nvwa_add_library + nvwa_add_gtest，**不引入任何 ROS 依赖**；
#   * 因此它们既能被 colcon 递归发现（package.xml 里 build_type=cmake），
#     也能在没有 ROS 的机器上用 `cmake -S <pkg> -B build && ctest` 独立构建。

include_guard(GLOBAL)

# 必须在**目录作用域**里启用测试：写在函数里只影响函数作用域，CTest 会一个测试都找不到。
# （踩过：函数内 enable_testing() -> 生成不出 CTestTestfile.cmake）
if(BUILD_TESTING)
  enable_testing()
endif()

option(NVWA_WARNINGS_AS_ERRORS "把 -Wall -Wextra 的告警当错误" OFF)

function(nvwa_common_settings target)
  target_compile_features(${target} PUBLIC cxx_std_17)
  if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(${target} PRIVATE -Wall -Wextra -Wpedantic -Wshadow)
    if(NVWA_WARNINGS_AS_ERRORS)
      target_compile_options(${target} PRIVATE -Werror)
    endif()
  endif()
endfunction()

# nvwa_add_library(<target> [PUBLIC_DEPS ...] [SOURCES ...])
# 统一：C++17、告警、安装到 include/ 与 lib/、导出 <target>Targets 与 <target>Config。
function(nvwa_add_library target)
  cmake_parse_arguments(ARG "" "" "SOURCES;PUBLIC_DEPS;PUBLIC_INCLUDES" ${ARGN})
  add_library(${target} ${ARG_SOURCES})
  nvwa_common_settings(${target})
  target_include_directories(${target} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
  foreach(dep IN LISTS ARG_PUBLIC_DEPS)
    target_link_libraries(${target} PUBLIC ${dep})
  endforeach()
  foreach(inc IN LISTS ARG_PUBLIC_INCLUDES)
    target_include_directories(${target} PUBLIC $<BUILD_INTERFACE:${inc}>)
  endforeach()

  install(TARGETS ${target} EXPORT ${target}Targets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
  install(DIRECTORY include/ DESTINATION include)

  include(CMakePackageConfigHelpers)
  set(_cfg_dir "share/${target}/cmake")
  install(EXPORT ${target}Targets FILE ${target}Targets.cmake NAMESPACE nvwa::
    DESTINATION ${_cfg_dir})
  file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/${target}Config.cmake.in"
    "@PACKAGE_INIT@\ninclude(\"\${CMAKE_CURRENT_LIST_DIR}/${target}Targets.cmake\")\n")
  configure_package_config_file(
    "${CMAKE_CURRENT_BINARY_DIR}/${target}Config.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/${target}Config.cmake"
    INSTALL_DESTINATION ${_cfg_dir})
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/${target}Config.cmake" DESTINATION ${_cfg_dir})
endfunction()

# nvwa_add_gtest(<target> SOURCES ... [DEPS ...] [TIMEOUT 60])
# 每个测试目标都注册进 CTest。不允许出现「空测试」——AGENTS.md 第 8 节。
function(nvwa_add_gtest target)
  cmake_parse_arguments(ARG "" "TIMEOUT" "SOURCES;DEPS" ${ARGN})
  if(NOT ARG_TIMEOUT)
    set(ARG_TIMEOUT 60)
  endif()
  find_package(GTest REQUIRED)
  add_executable(${target} ${ARG_SOURCES})
  nvwa_common_settings(${target})
  target_link_libraries(${target} PRIVATE GTest::gtest GTest::gtest_main ${ARG_DEPS})
  add_test(NAME ${target} COMMAND ${target})
  set_tests_properties(${target} PROPERTIES TIMEOUT ${ARG_TIMEOUT})
endfunction()
