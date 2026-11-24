// 近距离 PnP 合成回归：只验证"几何链路在近距离是否成立"，
// 不涉及真实相机、真实打印件、真实 YOLO 输出 —— 那些属于硬件验收。
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>

#include "meic_logo_pnp/pipeline.hpp"

#define REQUIRE(c)                                                     \
  do {                                                                 \
    if (!(c))                                                          \
      throw std::runtime_error(std::string("failed line ") +           \
                               std::to_string(__LINE__) + ": " + #c);  \
  } while (false)

using namespace nvwa::logo;

namespace
{
const char* const kDistances[] = {"15", "20", "30", "40", "60", "100"};
const double kDistanceM[] = {0.15, 0.20, 0.30, 0.40, 0.60, 1.00};

Camera make_camera()
{
  // 与 config/camera_measured.yaml 同量级：1280x960，f≈690
  Camera c;
  c.intrinsics = {690.42, 690.60, 626.73, 508.63, 1280, 960};
  c.distortion = (cv::Mat_<double>(1, 5) << 0.02002, -0.04137, 0.000595, -0.000457, 0.0);
  return c;
}

Config make_config()
{
  Config config;
  config.keypoint_confidence = 0.65;
  config.pnp.max_rms_px = 3.0;
  config.max_rms_rel = 0.06;
  config.roi_padding = 0.15;
  return config;
}

servo::PoseDetection project(
  const Camera& camera, const cv::Vec3d& rvec, const cv::Vec3d& tvec, float score = 0.95F)
{
  const auto& k = camera.intrinsics;
  const cv::Mat K = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
  std::vector<cv::Point2f> image;
  cv::projectPoints(measured_points_m(), rvec, tvec, K, camera.distortion, image);
  servo::PoseDetection d;
  d.class_id = 0;
  d.score = 0.95F;
  float x1 = 1e9F, y1 = 1e9F, x2 = -1e9F, y2 = -1e9F;
  for (const auto& p : image) {
    d.keypoints.push_back({p.x, p.y, score});
    x1 = std::min(x1, p.x);
    y1 = std::min(y1, p.y);
    x2 = std::max(x2, p.x);
    y2 = std::max(y2, p.y);
  }
  d.box = {x1, y1, x2, y2};
  return d;
}

Observation solve(const servo::PoseDetection& d, const Camera& camera, const Config& config)
{
  return solve_detection(d, {camera.intrinsics.width, camera.intrinsics.height}, camera,
                         config, cv::Mat());
}

double range_error_m(const Observation& o, double truth_m)
{
  return std::fabs(o.pose.range_m - truth_m);
}
}  // namespace

int main()
{
  int failures = 0;
  auto check = [&failures](bool ok, const std::string& what) {
    if (!ok) {
      std::printf("FAIL %s\n", what.c_str());
      ++failures;
    }
  };
  const Camera camera = make_camera();
  const Config config = make_config();

  // 1. 正视：15~100 cm 全部应当解算成功，距离误差随距离线性放宽
  for (size_t i = 0; i < sizeof(kDistances) / sizeof(kDistances[0]); ++i) {
    const cv::Vec3d rvec{0.0, 0.0, 0.0};
    const cv::Vec3d tvec{0.0, 0.0, kDistanceM[i]};
    const Observation o = solve(project(camera, rvec, tvec), camera, config);
    check(o.pose.valid, std::string("正视 ") + kDistances[i] + "cm 应当有效: " + o.pose.reason);
    if (o.pose.valid) {
      // 合成数据下误差应该远小于 1%，这里留 2cm 余量只防数值意外
      check(range_error_m(o, kDistanceM[i]) < 0.02,
            std::string("正视 ") + kDistances[i] + "cm 距离误差过大");
    }
  }

  // 2. 倾斜 + 离轴：近距离也要能解
  for (double distance : {0.20, 0.30, 0.60}) {
    const cv::Vec3d rvec{0.10, 0.25, 0.05};
    const cv::Vec3d tvec{0.03, -0.02, distance};
    const Observation o = solve(project(camera, rvec, tvec), camera, config);
    check(o.pose.valid, "倾斜离轴应当有效: " + o.pose.reason);
  }

  // 3. 边缘裁切：近距离把 logo 顶到画面边上，出界的点被丢弃后仍应可解
  {
    const cv::Vec3d tvec{0.055, 0.045, 0.20};
    const Observation o = solve(project(camera, {0, 0, 0}, tvec), camera, config);
    check(o.pose.valid, "近距离偏到画面角上应当有效: " + o.pose.reason);
    check(o.usable_keypoints >= 6, "可用点数不足 6，说明边界过滤过严");
  }

  // 4. 单点关键点偏 20px：应靠外点剔除救回
  {
    servo::PoseDetection d = project(camera, {0, 0, 0}, {0, 0, 0.30});
    d.keypoints[4].u += 20.0;
    d.keypoints[4].v -= 12.0;
    const Observation o = solve(d, camera, config);
    check(o.pose.valid, "单点偏 20px 应当靠剔点救回: " + o.pose.reason);
    if (o.pose.valid) check(o.pose.used <= 8, "剔点后 used 应减少");
  }

  // 5. 三个点置信度不足：只剩 6 点，仍应可解
  {
    servo::PoseDetection d = project(camera, {0, 0, 0}, {0, 0, 0.25});
    for (int i : {0, 1, 2}) d.keypoints[i].score = 0.3F;
    const Observation o = solve(d, camera, config);
    check(o.usable_keypoints == 6, "应当恰好 6 点可用");
    check(o.pose.valid, "6 点应当仍可解: " + o.pose.reason);
  }

  // 6. 点表尺度与实物不一致（模型放大 15%）：不能被当成正常解
  {
    servo::PoseDetection d = project(camera, {0, 0, 0}, {0, 0, 0.30});
    const auto& k = camera.intrinsics;
    const cv::Mat K = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
    std::vector<cv::Point3f> bigger = measured_points_m();
    for (auto& p : bigger) {
      p.x *= 1.15F;
      p.y *= 1.15F;
    }
    // 用放大后的模型投出的点去解原模型：相当于点表写大了
    std::vector<cv::Point2f> image;
    cv::projectPoints(bigger, cv::Vec3d{0, 0, 0}, cv::Vec3d{0, 0, 0.30}, K, camera.distortion,
                      image);
    for (size_t i = 0; i < image.size() && i < d.keypoints.size(); ++i) {
      d.keypoints[i] = {image[i].x, image[i].y, 0.95F};
    }
    const Observation o = solve(d, camera, config);
    if (o.pose.valid) {
      // 尺度错 15% 时距离会被系统性放大，不能悄悄给出一个"看起来正常"的数
      const double error = range_error_m(o, 0.30);
      std::printf("  点表尺度差 15%% 时距离误差 %.3f m\n", error);
      check(error > 0.01, "点表尺度不一致必须体现为距离偏差，不能无感");
    }
  }

  // 7. 没有候选位姿时绝不能用默认 (0,0,0) 硬算残差
  //    回归：此时 rvec/tvec 都是有限值，旧代码会投出一堆看似真实的残差。
  {
    servo::PoseDetection d = project(camera, {0, 0, 0}, {0, 0, 0.40});
    for (int i = 3; i < 9; ++i) d.keypoints[i].score = 0.2F;
    const Observation o = solve(d, camera, config);
    check(!o.pose.valid, "只有 3 个可用点不该解出位姿");
    check(o.pose.reason.rfind("INSUFFICIENT_POINTS", 0) == 0,
          "原因应为 INSUFFICIENT_POINTS，实际: " + o.pose.reason);
    int finite = 0;
    for (int i = 0; i < 9; ++i) {
      if (std::isfinite(o.keypoint_residual_px[i])) ++finite;
    }
    check(finite == 0, "无候选位姿时必须全为 NaN，不能拿零位姿硬算残差");
  }

  if (failures == 0) {
    std::printf("近距离合成回归全部通过\n");
    return 0;
  }
  std::printf("失败 %d 项\n", failures);
  return 1;
}
