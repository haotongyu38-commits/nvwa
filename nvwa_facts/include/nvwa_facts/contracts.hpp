// 显式契约：三值真相 / 来源等级 / 视角门槛 / 残差置信度。
//
// 为什么要有这一层
// ----------------
// 视觉最大的风险不是"看不准"，而是**看不出准不准还说得很肯定**。这一层把"有多可信"
// 变成类型系统的一部分，让"猜"在代码层面写不出来：
//
// * TruthValue 三值：TRUE / FALSE / UNKNOWN。UNKNOWN 是**正常输出**，不是异常。
//   禁止把它当 FALSE（见 to_bool 的删除声明与下方注释）。
// * SourceLevel 四级：只有 L0 允许用于精放，L3 只能用来"走近看看"。
// * FitQuality：置信度由**残差**解析导出，而不是随手写常数。
//   conf = exp(-(r/r0)^2)：r=0 -> 1.0；r=r0 -> 0.368（刚够）；r=2r0 -> 0.018，
//   三段都有物理含义，任何"凭感觉给 0.8"的写法都会在残差超限时仍然报高置信。
//
// 本头文件不依赖除标准库以外的任何东西：它是被所有其它头文件引用的最底层。
#pragma once

#include <optional>
#include <string>

namespace nvwa::facts
{
enum class TruthValue {
  TRUE,
  FALSE,
  UNKNOWN,
};

bool to_bool(TruthValue) = delete;

std::string to_string(TruthValue value);

enum class SourceLevel : int {
  L0_ROI_3D = 0,
  L1_2D_DEPTH = 1,
  L2_SINGLE_3D = 2,
  L3_PRIOR = 3,
};

std::string to_string(SourceLevel level);

std::string label(SourceLevel level);

bool allows_precise_placement(SourceLevel level);

bool allows_grasp(SourceLevel level);

struct UnknownReason {
  std::string code;
  std::string detail;

  std::string to_string() const;
};

struct ViewRequirement {
  std::string name;
  double max_view_angle_deg = 0.0;
  int min_pixels = 0;
  int min_visible_features = 0;
  double min_view_angle_deg = 0.0;

  TruthValue observable(
    std::optional<double> view_angle_deg, int pixels = 0, int visible_features = 0) const;

  int min_pixels_at(double distance_m, double intrinsics_fx, double target_size_m) const;
};

struct FitQuality {
  double residual = 0.0;
  double residual_limit = 0.0;
  double confidence = 0.0;
  SourceLevel source_level = SourceLevel::L0_ROI_3D;

  static FitQuality from_residual(
    double residual, double residual_limit, SourceLevel level = SourceLevel::L0_ROI_3D);

  TruthValue accepted() const;

  FitQuality downgrade(SourceLevel level) const;
};
}  // namespace nvwa::facts
