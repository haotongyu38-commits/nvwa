// meic_vision_replay 的启动骨架。
// 与 meic_vision_node/meic_vision_debug 共用同一个库（nvwa_br_detector），
// 但**不初始化 ROS**：离线候选回放是纯函数路径，不需要 rclcpp 上下文。
#include <cstdio>
#include <exception>

#include "nvwa_br_detector/replay.hpp"

int main(int argc, char ** argv)
{
  try {
    return nvwa::detector::run_replay(argc, argv);
  } catch (const std::exception & error) {
    std::fprintf(stderr, "致命错误：%s\n", error.what());
    return 1;
  } catch (...) {
    std::fprintf(stderr, "致命错误：未知异常\n");
    return 1;
  }
}
