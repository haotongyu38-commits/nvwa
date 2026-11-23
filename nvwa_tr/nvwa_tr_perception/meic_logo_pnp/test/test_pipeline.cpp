#include <cmath>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <stdexcept>

#include "meic_logo_pnp/pipeline.hpp"
#define REQUIRE(c)                                                    \
  do {                                                                \
    if (!(c))                                                         \
      throw std::runtime_error(std::string("failed line ") +          \
                               std::to_string(__LINE__) + ": " + #c); \
  } while (false)
using namespace nvwa::logo;
Camera camera() {
  Camera c;
  c.intrinsics = {900, 910, 640, 360, 1280, 720};
  c.distortion = (cv::Mat_<double>(1, 5) << -.08, .03, .001, -.001, 0);
  return c;
}
servo::PoseDetection projected(const Camera& c, cv::Vec3d r, cv::Vec3d t) {
  auto k = c.intrinsics;
  cv::Mat K = (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
  std::vector<cv::Point2f> image;
  cv::projectPoints(measured_points_m(), r, t, K, c.distortion, image);
  servo::PoseDetection d;
  d.class_id = 0;
  d.score = .95;
  double x1 = 1e9, y1 = 1e9, x2 = -1e9, y2 = -1e9;
  for (auto p : image) {
    d.keypoints.push_back({p.x, p.y, .95F});
    x1 = std::min(x1, double(p.x));
    y1 = std::min(y1, double(p.y));
    x2 = std::max(x2, double(p.x));
    y2 = std::max(y2, double(p.y));
  }
  d.box = {x1 - 5, y1 - 5, x2 + 5, y2 + 5};
  return d;
}
int main(int argc, char** argv) {
  try {
    auto c = camera();
    Config config;
    // Independent truth in meters, noncentral origin: range must differ from
    // depth.
    cv::Vec3d r(2.9, .2, -.12), t(.35, -.10, 1.20);
    auto d = projected(c, r, t);
    auto result = solve_detection(d, {1280, 720}, c, config);
    REQUIRE(result.pose.valid);
    REQUIRE(std::abs(result.pose.range_m - cv::norm(t)) < .002);
    REQUIRE(std::abs(result.pose.t_z_m - t[2]) < .002);
    REQUIRE(result.pose.range_m > result.pose.t_z_m + .03);
    REQUIRE(std::abs(result.pose.tvec[0] - .35) < .002);
    for (auto front :
         {cv::Vec3d(0, 0, 0), cv::Vec3d(3.141592653589793, 0, 0)}) {
      auto target = projected(c, front, {.02, -.01, 1.5});
      auto frontal = solve_detection(target, {1280, 720}, c, config);
      REQUIRE(frontal.pose.valid);
      REQUIRE(std::abs(frontal.pose.range_m -
                       cv::norm(cv::Vec3d(.02, -.01, 1.5))) < .005);
    }
    auto pts = measured_points_m();
    REQUIRE(pts.size() == 9);
    REQUIRE(std::abs(pts[6].x + .0145) < 1e-6 &&
            std::abs(pts[6].y + .0370) < 1e-6);
    REQUIRE(std::abs(pts[7].x - .0161) < 1e-6 &&
            std::abs(pts[7].y + .0455) < 1e-6);
    REQUIRE(std::abs(pts[8].x - .0055) < 1e-6 &&
            std::abs(pts[8].y - .0045) < 1e-6);
    // A bad single-point prediction must be discarded; no pose prior across
    // objects.
    auto bad = d;
    bad.keypoints[3].u += 20;
    bad.keypoints[3].v -= 20;
    auto robust = solve_detection(bad, {1280, 720}, c, config);
    REQUIRE(robust.pose.valid);
    REQUIRE(robust.pose.inliers < 9);
    REQUIRE(std::abs(robust.pose.range_m - cv::norm(t)) < .005);
    // Quantization/noise and distant targets still produce finite,
    // unit-consistent output.
    for (auto depth : {.6, 2., 4.}) {
      auto sample = projected(c, r, {.05, -.02, depth});
      for (size_t i = 0; i < sample.keypoints.size(); ++i) {
        sample.keypoints[i].u += (i % 2 ? .05 : -.05);
        sample.keypoints[i].v += (i % 3 ? .03 : -.03);
      }
      auto o = solve_detection(sample, {1280, 720}, c, config);
      REQUIRE(o.pose.valid);
      REQUIRE(std::abs(o.pose.range_m - cv::norm(cv::Vec3d(.05, -.02, depth))) <
              .03);
    }
    auto low = d;
    for (int i = 0; i < 5; ++i) low.keypoints[i].score = .01;
    auto failed = solve_detection(low, {1280, 720}, c, config);
    REQUIRE(!failed.pose.valid);
    REQUIRE(observation_json(failed).find("\"distance_m\":null") !=
            std::string::npos);
    REQUIRE(observation_json(result).find("\"distance_cm\":") !=
            std::string::npos);
    REQUIRE(observation_json(failed).find("nan") == std::string::npos);
    auto mismatch = solve_detection(d, {640, 360}, c, config);
    REQUIRE(!mismatch.pose.valid);
    REQUIRE(mismatch.pose.reason == "CALIBRATION_SIZE_MISMATCH");
    auto short_d = d;
    short_d.keypoints.pop_back();
    REQUIRE(!solve_detection(short_d, {1280, 720}, c, config).pose.valid);
    REQUIRE(bbox_roi({-5, -10, 20, 30}, {1280, 720}, 0) ==
            cv::Rect(0, 0, 20, 30));
    REQUIRE(bbox_roi({-100, -100, -10, -10}, {1280, 720}, 0).empty());
    cv::Rect roi(100, 70, 300, 220);
    auto local = d;
    local.box.x1 -= roi.x;
    local.box.x2 -= roi.x;
    local.box.y1 -= roi.y;
    local.box.y2 -= roi.y;
    for (auto& p : local.keypoints) {
      p.u -= roi.x;
      p.v -= roi.y;
    }
    auto restored = restore_roi_coordinates(local, roi);
    for (int i = 0; i < 9; ++i)
      REQUIRE(std::abs(restored.keypoints[i].u - d.keypoints[i].u) < 1e-8);
    // Non-square 1280x720 -> 640 letterbox: test bbox and all nine points from
    // raw Pose tensor.
    auto letter = servo::make_letterbox(1280, 720, 640, 640);
    std::vector<float> raw(32);
    auto center = servo::letterbox(
        {(d.box.x1 + d.box.x2) / 2, (d.box.y1 + d.box.y2) / 2}, letter);
    raw[0] = center.x;
    raw[1] = center.y;
    raw[2] = d.box.width() * letter.scale_x;
    raw[3] = d.box.height() * letter.scale_y;
    raw[4] = .95;
    for (int i = 0; i < 9; ++i) {
      auto q = servo::letterbox({d.keypoints[i].u, d.keypoints[i].v}, letter);
      raw[5 + 3 * i] = q.x;
      raw[6 + 3 * i] = q.y;
      raw[7 + 3 * i] = .95;
    }
    servo::PoseDecodeConfig dc;
    dc.keypoint_count = 9;
    servo::PoseDecodeStats stats;
    auto decoded =
        servo::decode_yolo_pose(raw.data(), 32, 1, dc, letter, &stats);
    REQUIRE(decoded.size() == 1 && stats.attribute_mismatch == 0);
    for (int i = 0; i < 9; ++i)
      REQUIRE(std::hypot(decoded[0].keypoints[i].u - d.keypoints[i].u,
                         decoded[0].keypoints[i].v - d.keypoints[i].v) < 1e-3);
    REQUIRE(solve_detection(decoded[0], {1280, 720}, c, config).pose.valid);
    bool rejected = false;
    try {
      load_camera(std::string(PACKAGE_SOURCE_DIR) + "/config/camera.yaml");
    } catch (const std::exception&) {
      rejected = true;
    }
    REQUIRE(rejected);
    // Optional real cv::dnn ONNX smoke fixture (no learned model required).
    if (argc > 1) {
      Pipeline pipeline(argv[1], "opencv", config);
      cv::Mat frame(720, 1280, CV_8UC3, cv::Scalar(60, 90, 120));
      auto obs = pipeline.process(frame, c);
      REQUIRE(obs.size() == 1 && obs[0].pose.valid);
      REQUIRE(std::abs(obs[0].pose.range_m - cv::norm(t)) < .002);
      std::cout << frame_json(obs, 0, c) << '\n';
      config.roi_refine = true;
      Pipeline refine(argv[1], "opencv", config);
      auto refined = refine.process(frame, c);
      REQUIRE(refined.size() == 1);
    }
    std::cout << "PASS: 9 physical points, cm/m range/depth, distortion, "
                 "outlier, low-confidence rejection, ROI offsets, letterbox "
                 "decode, calibration guard\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
