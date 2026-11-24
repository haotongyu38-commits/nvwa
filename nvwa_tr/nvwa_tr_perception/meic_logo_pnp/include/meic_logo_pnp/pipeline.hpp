#pragma once
#include <array>
#include <memory>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "nvwa_tr_servo/pose_decode.hpp"
#include "nvwa_tr_servo/pose_pnp.hpp"

namespace nvwa::logo {
namespace servo = nvwa::servo;
struct Camera {
  servo::Intrinsics intrinsics;
  cv::Mat distortion;
  std::string frame_id = "camera_optical_frame";
  void validate() const;
};
Camera load_camera(const std::string& path);
// 1-based human ids, exact order 1..9; cm -> m once, object Y is UP.
std::vector<cv::Point3f> measured_points_m();
struct Config {
  int input_size = 640;
  float detection_confidence = 0.25F;
  float keypoint_confidence = 0.5F;
  float nms_iou = 0.45F;
  // 重投影阈值：绝对像素和"占目标跨度的比例"两者取大。
  // 近距离目标撑满画面时，同样的相对误差对应更大的像素残差，
  // 只卡绝对像素会让近处一律被判 REPROJECTION_EXCEEDED。
  double max_rms_rel = .06;
  double roi_padding = 0.15;
  bool roi_refine = false;
  // 亚像素细化。**默认关闭**：实测（1.5 m 真实画面）开启后距离抖动 ±2 cm
  // 且频繁 REPROJECTION_EXCEEDED，关闭时稳定在 ±0.6 cm —— 印刷 logo 的关键点
  // 不是角点特征，cornerSubPix 会把点拖到旁边的梯度上。等有了角点型靶标再开。
  bool subpixel_refine = false;
  int subpixel_win = 5;                 // 邻域边长（奇数），越大越稳但越容易跨到别的角
  double subpixel_max_shift_px = 1.5;   // 细化位移上限，超过就保留原值
  servo::PosePnpConfig pnp = [] {
    servo::PosePnpConfig p;
    p.min_points = 6;
    p.min_inliers = 6;
    // No temporal prior: multiple logos must never borrow each other's pose.
    p.max_jump_m = 0;
    p.max_jump_deg = 0;
    // 远距离（4 m）两个平面解的参考距离差实测 13.9 mm，固定 1 cm 会把
    // "其实可用"的距离一起丢掉；近距离由绝对项主导，行为不变。
    p.ambiguity_range_relative = 0.005;
    return p;
  }();
};
struct Observation {
  servo::PoseDetection detection;
  cv::Rect roi;
  servo::PnpResult pose;
  std::string refinement;
  // 细化诊断：平均位移与"被拒绝"的点数（拒绝=滑过头，保留整像素更安全）
  double refine_mean_shift_px = 0.0;
  int refine_accepted = 0;
  // 通过置信度/图像边界/ROI 检查的关键点数：橙框时看这个就知道是"点不够"还是"解算不过"
  int usable_keypoints = 0;
  // 逐关键点重投影残差（px），按点 ID 索引；没参与解算的点留 NaN。
  // 拒绝时也能看，才能说出"是第 5 个点错了"而不是只知道"超阈值了"。
  std::array<double, 9> keypoint_residual_px{};
  int refine_rejected = 0;
};
cv::Rect bbox_roi(const servo::BBoxPx& box, cv::Size size, double padding);
// 亚像素细化：把关键点从整像素推到 0.1 px 级。
struct RefineStat
{
  int accepted = 0;
  int rejected = 0;
  double shift_sum = 0.0;   // 仅统计 accepted 的位移和
};
RefineStat refine_keypoints(const cv::Mat& gray, std::vector<servo::Point2>& points,
                            const Config& config);
servo::PoseDetection restore_roi_coordinates(servo::PoseDetection detection,
                                             const cv::Rect& roi);
Observation solve_detection(const servo::PoseDetection& detection,
                            cv::Size frame, const Camera& camera,
                            const Config& config, const cv::Mat& gray = {});
std::string observation_json(const Observation& observation);
std::string frame_json(const std::vector<Observation>& observations,
                       int frame_index, const Camera& camera);
cv::Mat annotate(const cv::Mat& frame,
                 const std::vector<Observation>& observations,
                 const Camera& camera, double kpt_conf = .5);
class Pipeline {
 public:
  Pipeline(const std::string& model, const std::string& backend,
           const Config& config);
  ~Pipeline();
  std::vector<Observation> process(const cv::Mat& bgr, const Camera& camera);

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
  Config config_;
};
}  // namespace nvwa::logo
