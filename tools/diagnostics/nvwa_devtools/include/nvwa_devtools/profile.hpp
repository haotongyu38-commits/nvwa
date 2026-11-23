// 性能门禁：每帧各阶段耗时 + 是否满足 20 Hz 预算。
//
// 为什么要有这个模块
// ------------------
// 因为"看起来很快"和"实际很快"差得很远。同一个坑在本仓库出现过两次：
//
// * 2D 连通域写成逐像素 BFS -> **399 ms/帧**（cv2 版本 2.4 ms，差 170 倍）；
// * 把 PointCloud2 逐点读成 list[Vec3] -> **417 ms**（向量化版本 0.6 ms）。
//
// 两者都不是算法问题，而是"不小心写了逐元素代码"。所以把预算做成**可执行的门禁**：
// `meic_vision_profile` 退出码非 0 就说明退化了，CI/赛前都能挡住。
//
// 移植到 C++ 之后这条门禁依然有效，而且必须有效：逐元素写法在这里表现为
// "每点构造一次 Vec3 / 每像素调一次虚函数"，症状与 Python 完全一样（毫秒级 -> 百毫秒级）。
//
// 预算怎么定
// ----------
// 20 Hz = 50 ms/帧。但并非每帧都跑全部算子，所以分两档看：
//
// * **最坏路径**：一帧内全幅 2D 分割 + 一个件的 O_transfer + 快照序列化 -> 目标 <=50 ms；
// * **单算子**：ROI 级算法各自 <=15 ms（O_ball 的 RANSAC 最贵）。
//
// 目标平台是 x86-64 迷你主机（4–8 核），单核性能约为 Jetson Orin 的 2–3 倍。
#pragma once

#include <chrono>
#include <cstddef>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"

namespace nvwa::devtools
{
inline constexpr double DEFAULT_BUDGET_MS = 50.0;
inline constexpr double OPERATOR_BUDGET_MS = 15.0;

struct StageStats {
  std::string name;
  double median_ms = 0.0;
  double min_ms = 0.0;
  double p95_ms = 0.0;
  int n = 0;
};

class StageProfiler
{
public:
  class Scope
  {
  public:
    Scope(StageProfiler * owner, const std::string & name);
    ~Scope();
    Scope(const Scope &) = delete;
    Scope & operator=(const Scope &) = delete;
    Scope(Scope && other) noexcept;
    Scope & operator=(Scope &&) = delete;

  private:
    StageProfiler * owner_ = nullptr;
    std::string name_;
    std::chrono::steady_clock::time_point start_;
  };

  Scope measure(const std::string & name);

  void record(const std::string & name, double milliseconds);

  std::vector<StageStats> summary() const;

  std::size_t sample_count(const std::string & name) const;

private:
  std::vector<std::string> names_;
  std::map<std::string, std::vector<double>> samples_;
};

struct BudgetVerdict {
  std::vector<StageStats> stages;
  double worst_path_ms = 0.0;
  double budget_ms = DEFAULT_BUDGET_MS;
  std::string backend;

  bool ok() const;
  const StageStats * stage(const std::string & name) const;
  std::string report() const;
};

BudgetVerdict profile_pipeline(
  const std::optional<std::string> & config_path = std::nullopt, int frames = 20);

int profile_main(int argc, char ** argv);
}  // namespace nvwa::devtools
