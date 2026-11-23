#include "nvwa_facts/rules.hpp"
#include "nvwa_br_detector/node.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <opencv2/calib3d.hpp>

namespace nvwa::detector {
namespace {
using Observation = nvwa_interfaces::msg::StoneObservation;
using Detection = nvwa_interfaces::msg::StoneDetection;


// 深度连续性聚类：把椭圆框里的采样点按"近表面连成一片"分组，只留最有可能是
// 这个球的那一团。
//
// 为什么需要：比赛现场五色石会和桌面、箱体、相邻球挨在一起，椭圆框必然框进
// 背景点。全交给 O_ball 虽然会被 RANSAC 拒掉一部分，但背景占比一高，内点比例
// 就被稀释到判据之下，真球反而被判 SPHERE_NOT_FOUND。
//
// 注意方向：这里**减少的是错误输入**，不是降低判据——min_inlier_ratio、球半径
// 范围、球面残差、投影一致性全部保持原样。
std::vector<size_t> contiguous_surface(
    const std::vector<cv::Point2d> &pixels, const std::vector<double> &depths, double cx,
    double cy, double max_step_m = 0.035) {
  const size_t n = pixels.size();
  std::vector<size_t> all(n);
  for (size_t i = 0; i < n; ++i) all[i] = i;
  if (n < 8 || n > 4000) return all;  // 点太少没法聚、太多不值得 O(n^2)

  double spacing = 0.0;
  for (size_t i = 1; i < n && spacing == 0.0; ++i)
    if (pixels[i].x != pixels[0].x) spacing = std::abs(pixels[i].x - pixels[0].x);
  if (spacing <= 0.0) spacing = 4.0;
  const double neighbour = spacing * 1.6;

  std::vector<int> label(n, -1);
  int next_label = 0;
  std::vector<std::vector<size_t>> groups;
  for (size_t seed = 0; seed < n; ++seed) {
    if (label[seed] >= 0) continue;
    std::vector<size_t> stack{seed}, group;
    label[seed] = next_label;
    while (!stack.empty()) {
      const size_t i = stack.back();
      stack.pop_back();
      group.push_back(i);
      for (size_t j = 0; j < n; ++j) {
        if (label[j] >= 0) continue;
        if (cv::norm(pixels[i] - pixels[j]) > neighbour) continue;
        if (std::abs(depths[i] - depths[j]) > max_step_m) continue;
        label[j] = next_label;
        stack.push_back(j);
      }
    }
    groups.push_back(std::move(group));
    ++next_label;
  }
  if (groups.size() <= 1) return groups.empty() ? all : groups.front();

  // 选团规则：点数够多优先，其次"离检测框中心更近"（球在框中心，背景多在边缘）。
  size_t best = groups.size();
  double best_score = std::numeric_limits<double>::lowest();
  for (size_t g = 0; g < groups.size(); ++g) {
    if (groups[g].size() < 8) continue;
    double sx = 0.0, sy = 0.0;
    for (size_t i : groups[g]) { sx += pixels[i].x; sy += pixels[i].y; }
    const double d = std::hypot(sx / groups[g].size() - cx, sy / groups[g].size() - cy);
    const double score = static_cast<double>(groups[g].size()) / (1.0 + d);
    if (score > best_score) { best_score = score; best = g; }
  }
  if (best == groups.size()) return all;  // 都不够大：交给 O_ball 自己判，不替它决定
  return groups[best];
}

void fit_candidate(Observation &out, const Detection &candidate, const cv::Mat &depth,
                   const sensor_msgs::msg::CameraInfo &info, const core::BallOperator &ball) {
  const auto &b = candidate.bbox_xyxy;
  if (!std::all_of(b.begin(), b.end(), [](float x) { return std::isfinite(x); }) || b[0] < 0 ||
      b[1] < 0 || b[2] > depth.cols || b[3] > depth.rows || b[0] >= b[2] || b[1] >= b[3]) {
    out.reason = "INVALID_BOX";
    return;
  }
  const double cx = (b[0] + b[2]) / 2, cy = (b[1] + b[3]) / 2;
  const double rx = (b[2] - b[0]) / 2, ry = (b[3] - b[1]) / 2;
  const int stride = std::max(1, static_cast<int>(std::ceil(std::max(rx, ry) / 24)));
  std::vector<cv::Point2d> pixels, rays;
  std::vector<double> depths;
  for (int y = std::ceil(b[1]); y < b[3]; y += stride) {
    for (int x = std::ceil(b[0]); x < b[2]; x += stride) {
      const double u = (x - cx) / rx, v = (y - cy) / ry;
      const double z = depth.at<float>(y, x);
      if (u * u + v * v <= 1 && std::isfinite(z) && z > 0.05 && z <= 4.0) {
        pixels.emplace_back(x, y);
        depths.push_back(z);
      }
    }
  }
  if (pixels.size() < 4) {
    out.reason = "INSUFFICIENT_SURFACE";
    return;
  }
  // 只保留深度上连成一片的那一团，避免桌面/箱体/相邻球稀释内点比例。
  const std::vector<size_t> keep = contiguous_surface(pixels, depths, cx, cy);
  if (keep.size() < 4) {
    out.reason = "INSUFFICIENT_SURFACE";
    return;
  }
  {
    std::vector<cv::Point2d> kept_pixels;
    std::vector<double> kept_depths;
    kept_pixels.reserve(keep.size());
    kept_depths.reserve(keep.size());
    for (size_t i : keep) { kept_pixels.push_back(pixels[i]); kept_depths.push_back(depths[i]); }
    pixels.swap(kept_pixels);
    depths.swap(kept_depths);
  }
  cv::Mat k = cv::Mat(info.k).reshape(1, 3);
  cv::undistortPoints(pixels, rays, k, info.d);
  std::vector<common::Vec3> points;
  for (size_t i = 0; i < rays.size(); ++i) {
    points.emplace_back(rays[i].x * depths[i], rays[i].y * depths[i], depths[i]);
  }
  const auto result = ball.fit(points);
  if (!result.ok()) {
    out.reason = result.reason ? result.reason->code : "SPHERE_NOT_FOUND";
    return;
  }
  const auto &fit = result.payload;
  const auto c = fit.center.value();
  const double radius = fit.radius_m.value();
  const auto range = common::rules::STONE_DIAMETER_RANGE_M;
  out.measured_radius_m = radius;
  out.inlier_ratio = fit.inlier_ratio.value();
  out.sphere_rms_m = fit.sphere_rms_m.value();
  if (!(radius * 2 >= range[0] && radius * 2 <= range[1])) {
    out.reason = "RADIUS_OUT_OF_TOLERANCE";
    return;
  }
  if (!(c.z > radius && out.sphere_rms_m <= 0.004)) {
    out.reason = "SPHERE_QUALITY";
    return;
  }
  std::vector<cv::Point2d> image;
  cv::projectPoints(std::vector<cv::Point3d>{{c.x, c.y, c.z}, {c.x + radius, c.y, c.z}},
                    cv::Vec3d{}, cv::Vec3d{}, k, info.d, image);
  const auto uv = image.front();
  const double projected_radius = cv::norm(image.back() - uv);
  if (!(std::abs(cx - uv.x) <= rx * .5 && std::abs(cy - uv.y) <= ry * .5 &&
        projected_radius >= .6 * std::max(rx, ry) && projected_radius <= 1.5 * std::min(rx, ry))) {
    out.reason = "DETECTION_GEOMETRY_DISAGREE";
    return;
  }
  // Require visible inliers across the sphere, rather than a small reflective patch.
  unsigned int quadrants = 0;
  for (size_t i = 0; i < points.size(); ++i) {
    auto delta = pixels[i] - uv;
    if (std::abs((points[i] - c).norm() - radius) <= .008 &&
        cv::norm(delta) >= .45 * projected_radius && points[i].z < c.z) {
      quadrants |= 1U << ((delta.x > 0 ? 1 : 0) + (delta.y > 0 ? 2 : 0));
    }
  }
  if (quadrants != 15) {
    out.reason = "INSUFFICIENT_SURFACE";
    return;
  }
  out.camera_center.x = c.x;
  out.camera_center.y = c.y;
  out.camera_center.z = c.z;
  out.center = out.camera_center;
  out.center_uv = {static_cast<float>(uv.x), static_cast<float>(uv.y)};
  out.projected_radius_px = projected_radius;
  out.source_level = static_cast<uint8_t>(result.source_level());
  out.geometry_status = "SPHERE_VALID";
  out.geometry_valid = true;
}
} // namespace

void MeicVisionNode::observe_stone_transfer(const ScanRequest &request) {
  StoneObservations out;
  out.camera_id = "head";
  out.request_id = request.zone;
  auto reject = [&](const std::string &reason) {
    stone_tracks_.clear();
    out.reason = reason;
    stone_pub_->publish(out);
  };
  const auto msg = stone_proposal_;
  if (!msg) {
    reject("DETECTION_PENDING");
    return;
  }
  out.rgb_header = out.header = msg->header;
  const double rgb_s = stamp_of(msg->header);
  if (msg->reason != "OK") {
    reject(msg->reason);
    return;
  }
  if (msg->model_id != stone_model_sha_) {
    reject("MODEL_MISMATCH");
    return;
  }
  const auto rgb = std::find_if(stone_rgb_.begin(), stone_rgb_.end(), [&](const auto &frame) {
    return frame.header == msg->header && frame.width == msg->width && frame.height == msg->height;
  });
  if (rgb == stone_rgb_.end() || msg->header.frame_id != head_frame_ ||
      head_frame_ == base_frame_) {
    reject("RGB_FRAME_MISMATCH");
    return;
  }
  const auto info_it = std::find_if(stone_info_.begin(), stone_info_.end(), [&](const auto &ptr) {
    return ptr->header == rgb->header && ptr->width == rgb->width && ptr->height == rgb->height;
  });
  if (info_it == stone_info_.end()) {
    reject("CAMERA_INFO_UNSYNCED");
    return;
  }
  const auto &info = **info_it;
  if (!(info.k[0] > 0 && info.k[4] > 0) ||
      !std::all_of(info.k.begin(), info.k.end(), [](double x) { return std::isfinite(x); }) ||
      !std::all_of(info.d.begin(), info.d.end(), [](double x) { return std::isfinite(x); }) ||
      !(info.d.empty() || info.d.size() == 4 || info.d.size() == 5 || info.d.size() == 8) ||
      (!info.d.empty() && info.distortion_model != "rational_polynomial" &&
       info.distortion_model != "plumb_bob") ||
      info.binning_x > 1 || info.binning_y > 1 || info.roi.x_offset || info.roi.y_offset) {
    reject("INVALID_INTRINSICS");
    return;
  }
  if (head_depth_history_.empty()) {
    reject("DEPTH_MISSING");
    return;
  }
  const auto it = std::min_element(
      head_depth_history_.begin(), head_depth_history_.end(), [&](const auto &a, const auto &b) {
        return std::abs(a.stamp_s - rgb_s) < std::abs(b.stamp_s - rgb_s);
      });
  if (it->frame_id != head_frame_ || it->meters.cols != int(info.width) ||
      it->meters.rows != int(info.height) || std::abs(it->stamp_s - rgb_s) > SYNC_TOLERANCE_S) {
    reject("RGBD_UNSYNCED");
    return;
  }
  out.header.stamp = it->capture_stamp;
  const double ttl = std::min(.100, config_.pose_max_age_s);
  const double oldest = std::min(rgb_s, it->stamp_s);
  out.valid_until = rclcpp::Time(static_cast<int64_t>((oldest + ttl) * 1e9));
  const auto fresh = [&] {
    const double now = now_s();
    return oldest > 0 && now >= std::max(rgb_s, it->stamp_s) && now - oldest <= ttl;
  };
  if (!fresh()) {
    reject("FACT_STALE");
    return;
  }
  const auto tf = lookup(base_frame_, head_frame_, it->stamp_s, 0.0);
  if (stone_zone_ != request.zone)
    stone_tracks_.clear();
  stone_zone_ = request.zone;
  for (const auto &det : msg->items) {
    Observation obs;
    obs.header = out.header;
    obs.camera_id = out.camera_id;
    obs.request_id = request.zone;
    obs.detection_id = det.detection_id;
    obs.bbox_xyxy = det.bbox_xyxy;
    obs.confidence = det.confidence;
    obs.geometry_status = "STONE_2D_FOUND";
    if (det.class_id != 0 || det.model_id != msg->model_id || !std::isfinite(det.confidence) ||
        det.confidence <= 0 || det.confidence > 1)
      obs.reason = "INVALID_PROPOSAL";
    else
      fit_candidate(obs, det, it->meters, info, pipeline_->ball());
    if (obs.geometry_valid) {
      if (!tf)
        obs.reason = "NO_TF";
      else if (!stone_calibrated_)
        obs.reason = stone_calibration_reason_;
      else {
        const auto c = tf->apply({obs.center.x, obs.center.y, obs.center.z});
        obs.center.x = c.x;
        obs.center.y = c.y;
        obs.center.z = c.z;
        obs.header.frame_id = base_frame_;
        obs.pose_valid = true;
        obs.reason = "TRACK_PENDING";
      }
    }
    out.items.push_back(obs);
  }
  if (!fresh()) {
    out.items.clear();
    reject("FACT_STALE");
    return;
  }
  // A match must be unique in both directions. Ambiguity starts a new identity.
  std::vector<std::vector<size_t>> matches(out.items.size());
  std::vector<unsigned> claims(stone_tracks_.size(), 0);
  for (size_t i = 0; i < out.items.size(); ++i) {
    const auto &obs = out.items[i];
    if (!obs.pose_valid)
      continue;
    const common::Vec3 c{obs.center.x, obs.center.y, obs.center.z};
    for (size_t j = 0; j < stone_tracks_.size(); ++j) {
      const auto &t = stone_tracks_[j];
      if (it->stamp_s >= t.stamp && it->stamp_s - t.stamp <= .35 && (t.center - c).norm() <= .04) {
        matches[i].push_back(j);
        ++claims[j];
      }
    }
  }
  std::vector<StoneTrack> next;
  for (size_t i = 0; i < out.items.size(); ++i) {
    auto &obs = out.items[i];
    if (!obs.pose_valid)
      continue;
    const common::Vec3 c{obs.center.x, obs.center.y, obs.center.z};
    StoneTrack track{c, c, it->stamp_s, rgb_s, 1, 0};
    if (matches[i].size() == 1 && claims[matches[i][0]] == 1) {
      track = stone_tracks_[matches[i][0]];
      if ((c - track.origin).norm() > .012) {
        track.origin = c;
        track.hits = 1;
      } else if (it->stamp_s > track.stamp && rgb_s > track.rgb_stamp)
        ++track.hits;
      track.center = c;
      track.stamp = it->stamp_s;
      track.rgb_stamp = rgb_s;
    } else
      track.id = ++next_stone_id_;
    next.push_back(track);
    obs.instance_id = "stone_" + std::to_string(track.id);
    obs.track_stable = track.hits >= 3;
    const double odom_age = now_s() - stone_odom_s_;
    const bool stationary =
        odom_age >= 0 && odom_age <= ttl && pipeline_->stationarity().is_stationary(now_s());
    obs.grasp_ready = obs.track_stable && stone_domain_validated_ && stationary;
    if (obs.track_stable)
      obs.reason = obs.grasp_ready
                       ? "OK"
                       : (!stone_domain_validated_ ? stone_domain_reason_ : "BASE_NOT_STATIONARY");
  }
  stone_tracks_ = std::move(next);
  out.reason = out.items.empty() ? "NO_DETECTION" : "OBSERVED";
  stone_pub_->publish(out);
}
} // namespace nvwa::detector
