// 任务层黑板节点入口。
//
// 单独一个可执行文件而不是塞进别的节点：任务层在 P7 之前不参与任何控制，
// "能单独起、能单独看"是它最重要的性质。
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "nvwa_br_mission_runner/node.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<nvwa::mission::MissionBlackboardNode>();

  // 单线程 executor 足够：本阶段只有三个订阅，回调里没有阻塞等待。
  // 用多线程反而会引入"两个回调同时改黑板"的问题，而黑板的访问没有加锁
  // （刻意的：加锁会掩盖"谁在读"的设计问题）。
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
