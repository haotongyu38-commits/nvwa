// 塔变化检测：**三项分别判定**，任何"塔动了"的结论都必须说清是哪一项、凭什么。
//
// 为什么不能只给一个 bool
// ----------------------
// 现场三种"变化"完全不是一回事，处置方式也不同：
//   * 结构变了（层数/颜色顺序）：塔被碰倒、塔顶被换 → 要重排建塔计划；
//   * 位置变了（平移/偏航超阈值）：摆位被撞歪 → 可能需要补位，不需要重排；
//   * 塔顶朝向变了：塔顶被翻面 → 只影响计分与下一次翻面决策。
// 只输出 changed=true，行为树只能一律重来 —— 代价是半小时的无效动作。
//
// 三值语义（从 R7 继承，不许退化成 bool）
// --------------------------------------
//   UNCHANGED —— 有证据表明没变；
//   CHANGED   —— 有证据表明变了；
//   UNKNOWN   —— **没有证据**（观测无效、置信度不足、字段缺失）。
// UNKNOWN 绝不能被当成"没变"：那是把"没看见"包装成"安全"，本项目明确禁止。
#pragma once

#include <string>

#include "nvwa_tracking/tower_registry.hpp"

namespace nvwa::world
{
enum class Verdict
{
  kUnchanged = 0,
  kChanged = 1,
  kUnknown = 2,
};

const char * to_string(Verdict verdict);

/// 阈值：给的是"物理上算没动"的边界，不是随便挑的数字。
struct ChangeThresholds
{
  double position_m = 0.015;   // 1.5 cm：小于塔基边长 350 mm 的 5%，肉眼已难分辨
  double yaw_rad = 0.05;       // ≈2.9°：与 R7 的对位死区同量级
  double confidence_min = 0.5; // 低于此置信度的观测不参与判定（直接 UNKNOWN）
};

struct ChangeReport
{
  Verdict structure = Verdict::kUnknown;  // 层数 + 颜色顺序
  Verdict position = Verdict::kUnknown;   // 平移 + 偏航
  Verdict top_face = Verdict::kUnknown;   // 塔顶朝向
  bool any_changed = false;               // 任一项 CHANGED
  bool all_known = false;                 // 三项都不是 UNKNOWN
  std::string detail;                     // 人可读摘要（进事件 detail，便于复盘）
};

/// 对比"完成态参考"与"当前观测"。参考为空时返回全 UNKNOWN（不是 UNCHANGED）。
ChangeReport compare_towers(
  const nvwa::tracking::TowerObservation & reference,
  const nvwa::tracking::TowerObservation & observed,
  const ChangeThresholds & thresholds = ChangeThresholds{});
}  // namespace nvwa::world
