#pragma once

#include <string>

#include "nvwa_facts/tf.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::facts {

// ---------------------------------------------------------------------------
// 相机坐标系契约（R3.1）
//
// 仓库里有**两个本质不同的坐标系**，改造前它们被混用了：
//
//   camera_optical_frame（光轴系，OpenCV solvePnP 的原生输出）
//       x = 图像右   y = 图像下   z = 沿光轴向前
//   base_link（车体系）
//       x = 车前     y = 车左     z = 车上
//
// 完整刚体变换必须是
//       p_base = R(base<-camera) * p_camera + t(base<-camera)
//
// 第一轮只做了旋转（yaw/pitch），**没有平移**：相机光心若在 base 前方 10 cm，
// 即使 PnP 距离完全准确，发布的目标位置也带 10 cm 系统偏差。这不是精度问题，
// 是把坐标系原点搞错了。
//
// 三条硬约束：
//   1. 只有 `measured = true` 且六自由度齐全（平移 3 + 旋转 3）才算可用。
//      仅凭 yaw/pitch 不再能宣布"位姿已在 base_link"。
//   2. 外参必须可追溯（`origin` 写清 TF 目标帧或标定文件名），猜出来的数不进门。
//   3. 不可用时**返回全 NaN** 并给出原因，绝不退回"旋转一下就当车体系"。
// ---------------------------------------------------------------------------

inline constexpr const char * kCameraOpticalFrame = "camera_optical_frame";
inline constexpr const char * kRobotBaseFrame = "base_link";

// 外参从哪来。NONE = 没有可信来源（默认）。
enum class ExtrinsicSource {
  NONE = 0,
  TF_RUNTIME = 1,       // 运行时按采集时刻向 TF 查询
  MEASURED_STATIC = 2,  // 离线实测的静态外参（头部相机固定）
};

const char * to_string(ExtrinsicSource source);

// 光轴系相对"镜头正对车头"的零位旋转：
//   光轴 z(前) -> 车体 +x, 光轴 x(右) -> 车体 -y, 光轴 y(下) -> 车体 -z
Matrix3 nominal_optical_to_base_rotation();

// 相机外参：base_link <- camera_optical_frame。
// 旋转用"相对零位安装的偏差"表达（roll/pitch/yaw，ZYX），平移是光心在 base 下的位置。
struct CameraExtrinsic {
  bool measured = false;
  Vec3 base_from_camera_m{};              // 相机光心位置（base 系，米）
  double roll_rad = 0.0;                  // 绕车体 x（滚转）
  double pitch_rad = 0.0;                 // 绕车体 y（俯仰，正值=镜头向下）
  double yaw_rad = 0.0;                   // 绕车体 z（偏航，逆时针/向左为正）
  ExtrinsicSource source = ExtrinsicSource::NONE;
  std::string origin;                     // TF: "base_link<-camera_head_optical_frame" 或标定文件名
  std::string unusable_reason;            // 不可用的具体原因（结构上可读）

  bool usable() const;

  // 完整刚体变换。不可用时返回 identity —— **调用方必须先检查 usable()**，
  // 不要用返回值猜可用性（用 camera_point_to_base 更安全）。
  tf::Transform base_from_camera() const;
};

// 构造一个"零位安装、只有平移"的外参（仅用于测试与已标定场景）。
CameraExtrinsic make_static_extrinsic(const Vec3 & base_from_camera_m, double roll_rad,
                                      double pitch_rad, double yaw_rad,
                                      std::string origin);

// 光轴系点 -> 车体系点。外参不可用或输入非有限时返回全 NaN。
Vec3 camera_point_to_base(const Vec3 & point_camera, const CameraExtrinsic & extrinsic);

// 姿态同步变换：R(base<-logo) = R(base<-camera) * R(camera<-logo)。
// 位置与姿态必须用同一个外参；只转位置不转姿态会让两个字段处在不同坐标系。
// 返回 false 表示外参不可用/输入不可用（此时姿态必须当作未知）。
bool camera_rotation_to_base(const Matrix3 & rotation_camera_logo, const CameraExtrinsic & extrinsic,
                             Matrix3 & rotation_base_logo);

// 从旋转矩阵取"目标 x 轴在参考系 xy 平面上的朝向角"。
// ill_defined=true 表示目标 x 轴几乎平行于 z 轴，朝向角没有意义（返回 NaN）。
// 典型场景：正对镜头的平面 Logo 是"竖着的牌子"，它的面内朝向绕的是车体 x 轴，
// 用绕 z 的偏航表达会退化 —— 这时必须如实说"无定义"，而不是给个看似正常的数。
double heading_about_z(const Matrix3 & rotation, bool * ill_defined);

// 与数值配套的 frame_id：可用 -> base_link；不可用 -> camera_optical_frame。
std::string pose_frame_id(const CameraExtrinsic & extrinsic);

// ---- 配置解析：把 yaml 里的六自由度装配成外参 ----
struct CameraExtrinsicConfig {
  bool declared = false;
  std::string source{"static"};  // "static" | "tf"
  double x_m = 0.0;
  double y_m = 0.0;
  double z_m = 0.0;
  double roll_deg = 0.0;
  double pitch_deg = 0.0;
  double yaw_deg = 0.0;
  std::string origin;
};

// 从运行时 TF 的刚体变换构造外参（base_link <- camera_optical_frame）。
// 任何旋转都能写成 R_offset * R_nominal，所以这里把 R_offset 分解成 ZYX 欧拉角存储；
// 分解是**无损**的（测试里有往返验证），不是近似。
CameraExtrinsic make_extrinsic_from_transform(const tf::Transform & base_from_camera,
                                              std::string origin);

// declared=false 时返回不可用外参（source=NONE），不填任何猜测值。
// declared=true 但 origin 为空 -> 不可用（外参必须可追溯）。
CameraExtrinsic make_extrinsic(const CameraExtrinsicConfig & config);

}  // namespace nvwa::facts
