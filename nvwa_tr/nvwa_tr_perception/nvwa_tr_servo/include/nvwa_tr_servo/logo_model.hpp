// Logo 几何模型：关键点编号 ↔ 米制坐标的**唯一**权威表。
//
// 为什么必须是配置而不是代码常量
// ------------------------------
// 关键点编号是"训练时 kpt_shape 的顺序"，它由标注决定、由模型继承。写死在代码里
// 的那一刻，改一次标注（比如把 8 点从"顺时针"改成"先上排后下排"）就会在**不报错**
// 的情况下让 PnP 拿到一套错配的 2D/3D 对应 —— 解出来的位姿稳定、可复现、完全错误。
// 所以：编号与坐标都从配置读，代码只负责校验"号是否连续、是否重复、是否退化"。
//
// 坐标系约定（**必须**与标注工具一致）
// ----------------------------------
//   * logo 局部系原点在图案的标定基准点，`x` 向右、`y` 向下、`z` 垂直图案表面；
//   * 单位米；
//   * 取 `y` 向下的理由：它与相机光学系（x 右 / y 下 / z 前）一致，正对相机时
//     旋转矩阵接近单位阵，"yaw 是绕相机前向轴的角度"这句话才成立。
//   * 关键点的米制坐标指**图案上可复现的几何位置**（角、交点、标记中心），
//     不是"bbox 四角"。
//
// 尺寸未知时不许测距
// ------------------
// `metric_ready=false` 时本模块**不给**任何米制量。距离闭环、联合完成判定都必须
// 先看这个标志。用"bbox 像素宽 × 某个假设宽度"去凑距离是另一个路径
// （`bearing_only_pose`），那条路径明确标注为降级、valid=false。
#pragma once

#include <array>
#include <limits>
#include <string>
#include <vector>

namespace nvwa::servo
{
struct LogoLandmark
{
  int id = -1;
  double x_m = 0.0;
  double y_m = 0.0;
};

struct LogoModel
{
  std::vector<LogoLandmark> landmarks;
  int reference_id = -1;
  double reference_x_m = std::numeric_limits<double>::quiet_NaN();
  double reference_y_m = std::numeric_limits<double>::quiet_NaN();
  double span_m = std::numeric_limits<double>::quiet_NaN();
  double hull_area_m2 = std::numeric_limits<double>::quiet_NaN();
  bool metric_ready = false;
  std::string reason;

  bool has_reference() const { return reference_id >= 0; }
};

struct LogoModelConfig
{
  int expected_keypoints = 8;
  double min_span_m = 0.02;
  double min_hull_area_m2 = 1e-4;
};

bool build_logo_model(
  const std::vector<LogoLandmark> & landmarks, int reference_id, const LogoModelConfig & config,
  LogoModel & out, std::string & error);
}  // namespace nvwa::servo
