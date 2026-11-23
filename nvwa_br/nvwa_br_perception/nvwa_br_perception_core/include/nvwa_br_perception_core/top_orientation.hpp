// 塔顶混色方向（M4）：从可见混色面的红蓝空间方向推断纯红/纯蓝面 3D 法向。
//
// 目标（术语 13 + 4.1.4 + 3.5.8）
// ------------------------------
// 塔顶 4 个侧面半红半蓝、2 个顶面一红一蓝（互为对面）。开赛时"某一侧面向上"，故朝上的
// 是 MIXED 侧面，两个纯色面是**竖直的**。要翻出纯色顶面必须绕水平轴转 90°。
//
// 方法论（重构清单 §3.2 G）
// ------------------------
// 1. 在可见混色面上提取红/蓝区域（各自的三维点，落在混色面平面上）；
// 2. 用红/蓝区域质心之差得到"红→蓝"的空间方向（投影到混色面平面、再投到水平面）；
// 3. 与**经实物校验**的六面颜色拓扑匹配，推断纯红/纯蓝面的水平法向；
// 4. 处理镜像 / 俯仰视角 / 180° 歧义：无法唯一确定时 orientation_valid=false，
//    **禁止据此翻转**。
//
// 为什么不能把"画面左边是红"直接当"机器人左边是红"
// -------------------------------------------------
// 相机内参、相机相对机器人的姿态（腕部随臂运动）、镜像反射都会翻转"左/右"。
// 只有把红蓝区域投影回 3D（用深度与面平面），才能得到与实物约定一致的纯色面方向。
// 本模块是纯函数，不含 ROS，可在无 ROS 环境单测。
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/config.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

std::optional<common::Vec3> estimate_red_blue_direction(
  const std::vector<common::Vec3> & red_points,
  const std::vector<common::Vec3> & blue_points,
  const common::config::TopOrientationConfig & config);

common::TopOrientation infer_top_orientation(
  const common::Vec3 & mixed_face_normal,
  const std::optional<common::Vec3> & red_blue_direction,
  const common::config::TopOrientationConfig & config,
  std::optional<common::TeamColor> target_color = std::nullopt);
}  // namespace nvwa::perception
