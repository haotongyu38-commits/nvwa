// 台架用的假里程计：没有底盘时，让 I1「观测即静止」能成立。
//
// 为什么必须要有它
// ----------------
// StationarityMonitor 从**里程计位姿**自己量"已静止多久"。没订阅到 odom 时它返回 0，
// 于是每一次观测都会被判成 NOT_STATIC，世界状态表里全是 UNKNOWN —— 表现为
// "相机接好了、节点也在跑，但一个事实都出不来"。台架上先跑这个假 odom 就能绕开。
//
// 两种模式
// --------
// * 默认**静止**：位置恒定 -> 300 ms 后 I1 自动满足，可以正常测件、调阈值；
// * `--drift`：缓慢正弦移动（振幅 0.1 m）-> 用来自测"I1 真的会拦住运动中的观测"
//   （此时观测应一直是 UNKNOWN）。这条自测很重要：如果 --drift 下世界状态仍然
//   有事实，说明静止判定根本没生效，比赛时对移动中的目标也会照判。
#pragma once

#include <string>

namespace nvwa::bringup
{
struct FakeOdomOptions {
  std::string topic = "/nuwa/br/odometry";
  std::string frame_id = "odom";
  std::string child_frame_id = "base_link";
  double rate = 20.0;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  bool drift = false;
};

struct OdomSample {
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
};

OdomSample fake_odom_sample(const FakeOdomOptions & options, double elapsed_s);

int run_fake_odom(const FakeOdomOptions & options);
}  // namespace nvwa::bringup
