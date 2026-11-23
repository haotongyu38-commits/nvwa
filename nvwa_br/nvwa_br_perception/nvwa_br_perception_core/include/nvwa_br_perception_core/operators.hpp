// 六个已知模型配准算子：O_box / O_top / O_slot / O_hole / O_ball / O_tag。
//
// 方法论（不做"检测任意物体"，而是"把已知几何模板配准到观测上"）
// ----------------------------------------------------------------
//   T* = argmin_T  Σ ρ( ‖proj(T, model) − observation‖ )
//   conf = exp(−(r / r0)²)                      （见 contracts::FitQuality）
//
// 场地与道具几何全部已知（术语 11–20），所以整套任务只需要六个模型。每个算子都满足
// 三条共同约束：
//
// 1. 只消费**已由 2D 模板 / 格位 / 槽位限定的 ROI**，绝不在全场点云里"找物体"；
// 2. 返回三值真相 + 残差 + 置信度 + 来源等级，四件一起走（OperatorResult），永不拆开；
// 3. 看不清时的正确答案是 UNKNOWN 并带理由码，**不是**猜一个值。
//
// 六个算子一览（术语 11–20）
// -------------------------
//   O_box   350³ 立方顶面      350 件在哪、偏航多少、压着几层    术语 11/12
//   O_top   200³ 六面          塔顶当前哪个面朝上、翻哪侧得目标色  术语 13 / 4.1.4 / 3.5.8
//   O_slot  350/350/200 三层栈 这座塔搭到第几层、层序对不对、歪不歪 3.5.1 / 3.5.2 / 8.1.6b
//   O_hole  Ø180 圆环          中央基座座孔在哪                   术语 20
//   O_ball  R100 球            五色石球心在哪                     术语 14
//   O_logo  YOLO Logo          方位/测距粗定位（只给"走近"用）      L2 级，禁止精放
//
// 三条必须守住的量
// ----------------
// * 层间距真值取 rules::TOWER.center_spacings_m() = (0.350, **0.275**)，不写常数；
//   第二段写成 0.350 会让**每一座搭好的三层塔都被判失败**（残差 75 mm）。
// * O_slot 的 height_m 是**实测总高**，不是"Δz 之和"（后者会把 2 层塔报成 0.35 m）；
// * 垂直度必须参与判定；测不出时返回 verticality_valid=false，**不能报 0° 假装很直**。
#pragma once

#include <array>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "nvwa_facts/color.hpp"
#include "nvwa_facts/config.hpp"
#include "nvwa_facts/contracts.hpp"
#include "nvwa_facts/types.hpp"

namespace nvwa::perception
{
namespace common = nvwa::facts;

using ColorProbe = std::function<std::vector<common::color::Rgb>(
    const common::Vec3 & normal, const common::Vec3 & centroid)>;

// ---------------------------------------------------------------------------
// 统一返回结构
// ---------------------------------------------------------------------------
enum class ContainmentState {
  INSIDE,   // 已证明整个投影在界内（余量超过不确定度）
  OUTSIDE,  // 已证明越过边界
  UNKNOWN,  // 证据不足 / 不确定度跨过边界 —— 不许当 INSIDE 用
};

struct OperatorPayload {
  // --- 位置与几何 ---
  std::optional<common::Vec3> center;
  std::optional<common::Vec3> top_center;
  std::optional<common::Vec3> top_normal;
  std::optional<std::array<double, 2>> edge_m;
  std::optional<common::Dimensions> dimensions;
  std::optional<double> yaw_rad;
  std::optional<double> yaw_normalized_rad;
  std::optional<double> roll_rad;
  std::optional<double> pitch_rad;
  std::optional<common::TeamColor> color;
  std::optional<common::PieceKind> kind;
  int stack_index = 0;
  std::optional<double> plane_rms_m;
  int point_count = 0;

  // --- O_top：六面分类 ---
  std::optional<common::UpFace> up_face;
  std::vector<common::FaceObservation> faces;
  std::optional<common::FlipPlan> flip;
  std::optional<bool> matches_target;

  // --- O_slot：塔形态 ---
  std::optional<common::TowerState> state;
  std::string state_text;
  std::optional<double> height_m;
  std::optional<double> top_edge_m;
  std::optional<double> footprint_m;
  std::optional<double> verticality_deg;
  bool verticality_valid = false;
  std::vector<common::Vec3> layer_centers;
  std::vector<std::string> layers;
  std::vector<double> delta_z_m;
  std::vector<double> expected_delta_z_m;
  std::optional<common::UpFace> top_face;
  std::optional<double> tilt_residual_deg;
  std::optional<bool> structurally_complete;
  bool alignment_verified = false;
  std::string alignment_reason;
  std::optional<double> max_layer_offset_m;

  // --- 建塔处包含判定（3.5.1）---
  // footprint_m 只说"物体有多宽 / 偏离中心多远"，说不清"**整个投影**是否都在
  // 500×500 建塔处之内"：一个 350mm 方块整体偏移 200mm 时，包络 350mm 仍像正常，
  // 但它的角已经越过边界。这里给的是带不确定度的包含结论。
  ContainmentState containment = ContainmentState::UNKNOWN;
  // 整个投影到四条边界的**最小有符号间距**：>0 界内余量，<0 越界距离。
  std::optional<double> containment_clearance_m;
  double containment_uncertainty_m = 0.0;
  std::string containment_reason;

  // --- O_hole / O_ball ---
  std::optional<double> radius_m;
  std::optional<double> inlier_ratio;
  std::optional<double> circle_rms_m;
  std::optional<double> sphere_rms_m;
  std::optional<double> hole_offset_m;
  std::optional<bool> seated;
  // 五色石落座分级（V3 3.6.5/3.6.9）：BALL_SEEN（见球，无新鲜座孔参考）/
  // BALL_OVER_SOCKET（球+座孔，未落座）/ BALL_STABLE_SEATED（落座）。空 = 未见球。
  // SOCKET_LOCALIZED 由 O_hole 独立给出；RELEASE_CONFIRMED 视觉无法观测夹爪，
  // 恒为 UNKNOWN（不在此字段造假）。
  std::string stone_state;
  // 为什么没有给出某个结论（例如孔位事实过期 -> 不判 seated）。
  // 有效结果也可能带 note：它不是"失败原因"，而是"这一项没结论"的说明。
  std::string note;

  // --- O_logo ---
  std::string logo_name;
  std::optional<common::Pose3> pose;
  std::optional<double> logo_score;
  std::optional<double> observation_age_ms;

  std::string state_label() const;
};

struct OperatorResult {
  std::string operator_name;
  common::TruthValue truth = common::TruthValue::UNKNOWN;
  std::optional<common::FitQuality> quality;
  OperatorPayload payload;
  std::optional<common::UnknownReason> reason;

  double stamp_s = 0.0;

  double confidence() const;
  common::SourceLevel source_level() const;
  double residual() const;
  bool ok() const;
  std::string to_json() const;
};

OperatorResult make_unknown(
  const std::string & operator_name, const std::string & code, const std::string & detail);

OperatorResult make_failed(
  const std::string & operator_name, double residual, double limit, const OperatorPayload & payload,
  const std::string & code = "RESIDUAL_EXCEEDED");

OperatorResult make_accepted(
  const std::string & operator_name, double residual, double limit, const OperatorPayload & payload,
  common::SourceLevel level = common::SourceLevel::L0_ROI_3D);

// ===========================================================================
// O_box —— 350 mm 件（塔基/中段，术语 11/12）
// ===========================================================================
class BoxOperator
{
public:
  explicit BoxOperator(const common::config::BoxOperatorConfig & config);

  const common::config::BoxOperatorConfig & config() const;

  OperatorResult fit(
    const std::vector<common::Vec3> & roi_points, std::optional<double> view_angle_deg,
    int top_pixels, common::TeamColor color = common::TeamColor::UNKNOWN) const;

  double edge_m() const;

private:
  int stack_index_of(
    const std::vector<common::Vec3> & points, const common::Vec3 & top_center,
    const common::Vec3 & normal) const;

  common::config::BoxOperatorConfig config_;
};

// ===========================================================================
// O_top —— 200 mm 塔顶的六面分类 + 翻转方案（术语 13 / 4.1.4 / 3.5.8）
// ===========================================================================
class TopFaceOperator
{
public:
  TopFaceOperator(
    const common::config::TopOperatorConfig & config, const common::color::ChromaticityColorModel & color);

  const common::config::TopOperatorConfig & config() const;

  OperatorResult analyze(
    const std::vector<common::Vec3> & roi_points, std::optional<double> view_angle_deg,
    const ColorProbe & color_probe, std::optional<common::TeamColor> target_color) const;

  double edge_m() const;

private:
  std::optional<std::vector<common::FaceObservation>> segment_faces(
    const std::vector<common::Vec3> & data, const ColorProbe & color_probe) const;

  std::optional<common::FlipPlan> plan_flip(
    const common::FaceObservation & up, const std::vector<common::FaceObservation> & faces,
    std::optional<common::TeamColor> target_color) const;

  common::config::TopOperatorConfig config_;
  common::color::ChromaticityColorModel color_;
};

// ===========================================================================
// O_slot —— 三层塔的层数 / 层序 / 垂直度（3.5.1 / 3.5.2 / 8.1.6b）
// ===========================================================================
class SlotOperator
{
public:
  explicit SlotOperator(const common::config::SlotOperatorConfig & config);

  const common::config::SlotOperatorConfig & config() const;

  OperatorResult inspect_cloud(
    const std::vector<common::Vec3> & roi_points, double base_z_m,
    std::optional<double> view_angle_deg,
    common::UpFace top_face = common::UpFace::UNKNOWN,
    std::optional<common::Vec3> zone_center_xy = std::nullopt) const;

  OperatorResult inspect_layers(const std::vector<OperatorResult> & layers) const;

private:
  common::TowerState classify(double height_m, double top_edge_m, double footprint_m) const;

  std::vector<common::Vec3> layer_centers_of(
    const std::vector<common::Vec3> & data, double base_z_m, double height_m) const;

  std::pair<double, bool> verticality_of(const std::vector<common::Vec3> & centers) const;

  double residual_of(common::TowerState state, double height_m, double top_edge_m) const;

  common::config::SlotOperatorConfig config_;
};

// ===========================================================================
// O_hole —— 中央基座座孔（术语 20）
// ===========================================================================
class HoleOperator
{
public:
  explicit HoleOperator(const common::config::HoleOperatorConfig & config);

  const common::config::HoleOperatorConfig & config() const;

  OperatorResult fit(
    const std::vector<common::Vec3> & roi_points, std::optional<double> view_angle_deg) const;

  double radius_m() const;

private:
  common::config::HoleOperatorConfig config_;
};

// ===========================================================================
// O_ball —— 五色石（术语 14）
// ===========================================================================
class BallOperator
{
public:
  explicit BallOperator(const common::config::BallOperatorConfig & config);

  const common::config::BallOperatorConfig & config() const;

  OperatorResult fit(const std::vector<common::Vec3> & roi_points) const;

  double radius_m() const;

private:
  common::config::BallOperatorConfig config_;
};

// ===========================================================================
// O_logo —— Logo（只用于粗定位/走近）
// ===========================================================================
class LogoOperator
{
public:
  explicit LogoOperator(const common::config::LogoOperatorConfig & config);

  const common::config::LogoOperatorConfig & config() const;

  OperatorResult validate(
    const std::string & logo_name, const std::optional<common::Pose3> & pose,
    std::optional<double> score, std::optional<double> observation_age_ms) const;

private:
  common::config::LogoOperatorConfig config_;
};
}  // namespace nvwa::perception
