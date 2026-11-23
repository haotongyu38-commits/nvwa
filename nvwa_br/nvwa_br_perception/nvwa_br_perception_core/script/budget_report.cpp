// 节拍账命令行入口：`ros2 run nvwa_br_perception_core meic_vision_budget [vision.yaml]`。
//
// 为什么要有这个可执行文件：节拍账是**唯一能证伪策略的量化工具**，它必须能在
// 不启 ROS、不接相机的机器上随时跑（赛前笔记本、赛后复盘）。参数全部来自
// vision.yaml 的 scheme.budget，出厂值是保守初值，必须真机实测替换。
//
// 错误处理：本包是纯计算库，可执行文件是唯一会被"人直接运行"的入口，
// 因此**必须自己兜住异常**。main 里让异常逃出去会直接 std::terminate，
// 现场表现为"工具一闪而过、什么报告都没有"，比打印一条明确错误危险得多。
#include <cstdlib>
#include <exception>
#include <iostream>
#include <optional>
#include <string>

#include "nvwa_facts/config.hpp"
#include "nvwa_br_perception_core/budget.hpp"

int main(int argc, char ** argv)
{
  std::optional<std::string> path;
  if (argc > 1) {
    path = std::string(argv[1]);
  }

  try {
    // 不传路径时走 nvwa::facts::config::resolve_config_path 的四级回退
    // （显式路径 -> MEIC_VISION_CONFIG -> ament share 目录 -> 源码树）。
    const nvwa::facts::config::VisionConfig config =
      nvwa::facts::config::VisionConfig::from_yaml(path);
    const nvwa::perception::BudgetPlanner planner(config.budget);
    std::cout << planner.report() << '\n';
    return EXIT_SUCCESS;
  } catch (const nvwa::facts::config::ConfigFileNotFound & error) {
    std::cerr << "找不到 vision.yaml：" << error.what() << '\n';
    std::cerr << "用法：meic_vision_budget [vision.yaml]\n";
    return EXIT_FAILURE;
  } catch (const nvwa::facts::config::ConfigError & error) {
    std::cerr << "配置非法：" << error.what() << '\n';
    return EXIT_FAILURE;
  } catch (const std::exception & error) {
    std::cerr << "节拍账中断：" << error.what() << '\n';
    return EXIT_FAILURE;
  }
}
