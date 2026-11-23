#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include "meic_logo_pnp/logo_model.hpp"
#include "meic_logo_pnp/pipeline.hpp"

namespace meic_logo_pnp
{
  namespace
  {
    void number(std::ostream &s, double value)
    {
      if (std::isfinite(value))
      {
        s << std::setprecision(10) << value;
      }
      else
      {
        s << "null";
      }
    }
    void vector3(std::ostream &s, const cv::Vec3d &v, double scale = 1)
    {
      s << '[';
      for (int i = 0; i < 3; ++i)
      {
        if (i)
          s << ',';
        number(s, v[i] * scale);
      }
      s << ']';
    }
    void quoted(std::ostream &s, const std::string &v)
    {
      s << '"';
      for (unsigned char c : v)
      {
        if (c == '"' || c == '\\')
          s << '\\' << c;
        else if (c < 32)
          s << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c)
            << std::dec;
        else
          s << c;
      }
      s << '"';
    }
  } // namespace
  void Camera::validate() const
  {
    const auto &k = intrinsics;
    if (!k.valid() || !std::isfinite(k.cx) || !std::isfinite(k.cy))
      throw std::invalid_argument(
          "Camera calibration required: finite fx,fy,cx,cy and calibrated image "
          "size");
    if (!distortion.empty())
    {
      const auto n = distortion.total();
      if (distortion.type() != CV_64F ||
          !(n == 4 || n == 5 || n == 8 || n == 12 || n == 14) ||
          !cv::checkRange(distortion))
        throw std::invalid_argument(
            "dist_coeffs must be finite pinhole coefficients (4/5/8/12/14)");
    }
    if (frame_id.empty())
      throw std::invalid_argument("camera frame_id must not be empty");
  }
  Camera load_camera(const std::string &path)
  {
    const auto root = YAML::LoadFile(path);
    Camera c;
    if (!root["calibrated"] || !root["calibrated"].as<bool>())
      throw std::invalid_argument(
          "Fill measured camera calibration and set calibrated: true first");
    if (root["distortion_model"].as<std::string>("plumb_bob") != "plumb_bob" &&
        root["distortion_model"].as<std::string>() != "rational_polynomial")
      throw std::invalid_argument(
          "Only pinhole plumb_bob/rational_polynomial supported; undistort "
          "fisheye first");
    const auto k = root["camera_matrix"];
    if (!k.IsSequence() || k.size() != 9)
      throw std::invalid_argument(
          "camera_matrix must contain 9 row-major numbers");
    std::array<double, 9> v{};
    for (int i = 0; i < 9; ++i)
      v[i] = k[i].as<double>();
    for (auto x : v)
      if (!std::isfinite(x))
        throw std::invalid_argument("Nonfinite K");
    if (std::abs(v[1]) + std::abs(v[3]) + std::abs(v[6]) + std::abs(v[7]) +
            std::abs(v[8] - 1) >
        1e-9)
      throw std::invalid_argument("K must have zero skew and last row [0,0,1]");
    c.intrinsics = {v[0],
                    v[4],
                    v[2],
                    v[5],
                    root["image_width"].as<int>(),
                    root["image_height"].as<int>()};
    const auto d = root["dist_coeffs"];
    if (!d.IsSequence() || d.size() == 0)
      throw std::invalid_argument(
          "dist_coeffs required; explicit zeros for rectified images");
    c.distortion = cv::Mat(1, static_cast<int>(d.size()), CV_64F);
    for (int i = 0; i < c.distortion.cols; ++i)
      c.distortion.at<double>(0, i) = d[i].as<double>();
    c.frame_id = root["frame_id"].as<std::string>("camera_optical_frame");
    c.validate();
    return c;
  }
  std::vector<cv::Point3f> measured_points_m()
  {
    // 点表来自 logo_model（内置或 yaml），不再写死在这里：
    // 大/小两种纸 logo 的跨度差 2.2 倍，写死就会在某一次换 logo 时静默错一倍。
    return active_logo_model().points_m;
  }

  cv::Rect bbox_roi(const servo::BBoxPx &b, cv::Size size, double padding)
  {
    if (size.width <= 0 || size.height <= 0 || !b.valid() ||
        !std::isfinite(b.x1) || !std::isfinite(b.x2) || !std::isfinite(b.y1) ||
        !std::isfinite(b.y2) || !std::isfinite(padding) || padding < 0 ||
        padding > 1)
      return {};
    const auto clip = [](double x, int limit)
    {
      return std::clamp(x, 0., double(limit));
    };
    int x1 = static_cast<int>(
        std::floor(clip(b.x1 - b.width() * padding, size.width)));
    int y1 = static_cast<int>(
        std::floor(clip(b.y1 - b.height() * padding, size.height)));
    int x2 =
        static_cast<int>(std::ceil(clip(b.x2 + b.width() * padding, size.width)));
    int y2 = static_cast<int>(
        std::ceil(clip(b.y2 + b.height() * padding, size.height)));
    return {x1, y1, std::max(0, x2 - x1), std::max(0, y2 - y1)};
  }
  servo::PoseDetection restore_roi_coordinates(servo::PoseDetection d,
                                               const cv::Rect &roi)
  {
    d.box.x1 += roi.x;
    d.box.x2 += roi.x;
    d.box.y1 += roi.y;
    d.box.y2 += roi.y;
    for (auto &p : d.keypoints)
      if (p.usable())
      {
        p.u += roi.x;
        p.v += roi.y;
      }
    return d;
  }
  
  // 亚像素细化。cornerSubPix 在关键点邻域里找灰度鞍点，把量化到整像素的位置推到 0.1 px 级。
  // 三条护栏缺一不可：
  //   1. 窗口必须整块落在图像内 —— cornerSubPix 不做边界检查，越界是未定义行为；
  //   2. 细化位移超过 max_shift 的点**保留整像素原值**：那说明它滑到了旁边的角上，
  //      "更精确但错点"比整像素还糟；
  //   3. 只接受 8UC1，其它类型直接跳过（不是转灰度，转了也不可信）。
  RefineStat refine_keypoints(
      const cv::Mat &gray, std::vector<servo::Point2> &pts, const Config &config)
  {
    RefineStat stat;
    if (gray.empty() || gray.type() != CV_8UC1)
    {
      return stat;
    }
    const int win = (config.subpixel_win % 2 == 1) ? config.subpixel_win : config.subpixel_win + 1;
    const int half = std::max(1, win / 2);
    const double max_shift =
        std::isfinite(config.subpixel_max_shift_px) && config.subpixel_max_shift_px > 0.0
            ? config.subpixel_max_shift_px
            : 0.0;
    const auto criteria = cv::TermCriteria(
        cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 20, 0.01);
    for (auto &p : pts)
    {
      if (!std::isfinite(p.x) || !std::isfinite(p.y))
      {
        continue;
      }
      const int cx = static_cast<int>(std::lround(p.x));
      const int cy = static_cast<int>(std::lround(p.y));
      if (cx - half < 0 || cy - half < 0 || cx + half >= gray.cols || cy + half >= gray.rows)
      {
        ++stat.rejected;
        continue;
      }
      std::vector<cv::Point2f> one{{static_cast<float>(p.x), static_cast<float>(p.y)}};
      try
      {
        cv::cornerSubPix(gray, one, {half, half}, {-1, -1}, criteria);
      }
      catch (const cv::Exception &)
      {
        ++stat.rejected;
        continue;
      }
      const double shift = std::hypot(one[0].x - p.x, one[0].y - p.y);
      if (!std::isfinite(shift) || shift > max_shift)
      {
        ++stat.rejected;
        continue;
      }
      p = servo::Point2{one[0].x, one[0].y};
      ++stat.accepted;
      stat.shift_sum += shift;
    }
    return stat;
  }
  Observation solve_detection(const servo::PoseDetection &d, cv::Size size,
                              const Camera &camera, const Config &config,
                              const cv::Mat &gray)
  {
    camera.validate();
    Observation o;
    o.detection = d;
    o.roi = bbox_roi(d.box, size, config.roi_padding);
    const auto &k = camera.intrinsics;
    if (k.width != size.width || k.height != size.height)
    {
      o.pose.reason = "CALIBRATION_SIZE_MISMATCH";
      return o;
    }
    if (o.roi.empty())
    {
      o.pose.reason = "INVALID_BBOX";
      return o;
    }
    if (d.keypoints.size() != 9)
    {
      o.pose.reason = "EXPECTED_9_KEYPOINTS";
      return o;
    }
    const double nan = std::numeric_limits<double>::quiet_NaN();
    std::vector<servo::Point2> image(9, {nan, nan});
    // ROI 只是"这个框附近"的启发式范围，不该当成硬性有效性条件：
    // 离得近时 logo 撑满画面，关键点会落到 ROI 外一点，按原逻辑就被丢掉，
    // 解算自然 INSUFFICIENT_POINTS。这里给 ROI 加一圈余量，图像边界仍然严格要求。
    const double margin_x = .25 * o.roi.width, margin_y = .25 * o.roi.height;
    for (int i = 0; i < 9; ++i)
    {
      const auto &p = d.keypoints[i];
      if (p.usable() && std::isfinite(p.score) &&
          p.score >= config.keypoint_confidence && p.score <= 1 && p.u >= 0 &&
          p.u < size.width && p.v >= 0 && p.v < size.height &&
          p.u >= o.roi.x - margin_x && p.u < o.roi.x + o.roi.width + margin_x &&
          p.v >= o.roi.y - margin_y && p.v < o.roi.y + o.roi.height + margin_y)
      {
        image[i] = {p.u, p.v};
        ++o.usable_keypoints;
      }
    }
    if (config.subpixel_refine)
    {
      const RefineStat stat = refine_keypoints(gray, image, config);
      o.refine_accepted = stat.accepted;
      o.refine_rejected = stat.rejected;
      o.refine_mean_shift_px = stat.accepted > 0 ? stat.shift_sum / stat.accepted : nan;
    }
    // 重投影阈值取"绝对像素"和"可用关键点跨度的一个比例"两者的大者：
    // 目标在画面里越大，同样的相对形状误差对应越大的像素残差，
    // 只按绝对像素卡会把近距离全部判成 REPROJECTION_EXCEEDED。
    double span_px = 0;
    for (int i = 0; i < 9; ++i)
    {
      for (int j = i + 1; j < 9; ++j)
      {
        if (!std::isfinite(image[i].x) || !std::isfinite(image[j].x))
          continue;
        span_px = std::max(span_px, std::hypot(image[i].x - image[j].x,
                                               image[i].y - image[j].y));
      }
    }
    auto pnp = config.pnp;
    pnp.max_rms_px = std::max(config.pnp.max_rms_px, config.max_rms_rel * span_px);
    try
    {
      o.pose = servo::solve_logo_pnp_planar(image, measured_points_m(), {0, 0, 0},
                                            k, camera.distortion, pnp);
    }
    catch (const cv::Exception &error)
    {
      // 异常内容必须留下来：只写 PNP_OPENCV_ERROR 等于把定位线索扔了。
      std::string detail = error.what();
      const auto cut = detail.find('\n');
      if (cut != std::string::npos)
        detail.resize(cut);
      if (detail.size() > 240)
        detail.resize(240); // 保留 "in function ..." 部分
      o.pose.reason = "PNP_OPENCV_ERROR: " + detail;
      std::fprintf(stderr, "[PnP OpenCV] %s\n", detail.c_str());
    }
    // 逐点残差：用解出来的位姿（拒绝时也有最优候选）反投 9 个模型点。
    o.keypoint_residual_px.fill(std::numeric_limits<double>::quiet_NaN());
    // 没有候选位姿时 rvec/tvec 还是 (0,0,0)，反投出来的残差是假的
    if (o.pose.has_candidate_pose && std::isfinite(o.pose.rvec[0]) &&
        std::isfinite(o.pose.tvec[2]) && o.pose.tvec[2] > 0.0)
    {
      const cv::Mat K =
          (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
      std::vector<cv::Point2f> projected;
      cv::projectPoints(measured_points_m(), o.pose.rvec, o.pose.tvec, K,
                        camera.distortion, projected);
      for (int i = 0; i < 9; ++i)
        if (std::isfinite(image[i].x))
          o.keypoint_residual_px[i] =
              cv::norm(projected[i] - cv::Point2f(image[i].x, image[i].y));
    }
    if (!o.pose.valid && o.pose.reason == "REPROJECTION_EXCEEDED" &&
        std::isfinite(o.pose.rms_px))
    {
      // 带上实测残差和实际阈值：否则分不清"差一点点"还是"错得离谱"。
      std::ostringstream msg;
      msg << "REPROJECTION_EXCEEDED rms=" << std::fixed << std::setprecision(2)
          << o.pose.rms_px << "/" << pnp.max_rms_px;
      o.pose.reason = msg.str();
    }
    return o;
  }
  std::string observation_json(const Observation &o)
  {
    std::ostringstream s;
    const auto &p = o.pose;
    const auto &b = o.detection.box;
    s << "{\"class_id\":" << o.detection.class_id << ",\"confidence\":";
    number(s, o.detection.score);
    s << ",\"bbox_xyxy_px\":[";
    number(s, b.x1);
    s << ',';
    number(s, b.y1);
    s << ',';
    number(s, b.x2);
    s << ',';
    number(s, b.y2);
    s << "],\"usable_keypoints\":" << o.usable_keypoints << ",\"used_keypoints\":"
      << o.pose.used << ",\"keypoint_residual_px\":[";
    for (int i = 0; i < 9; ++i)
    {
      if (i)
        s << ',';
      number(s, o.keypoint_residual_px[i]);
    }
    s << "],\"roi_xywh_px\":[" << o.roi.x << ',' << o.roi.y << ',' << o.roi.width
      << ',' << o.roi.height << "],\"keypoints\":[";
    for (size_t i = 0; i < o.detection.keypoints.size(); ++i)
    {
      if (i)
        s << ',';
      const auto &k = o.detection.keypoints[i];
      s << "{\"id\":" << i + 1 << ",\"u_px\":";
      number(s, k.u);
      s << ",\"v_px\":";
      number(s, k.v);
      s << ",\"roi_u_px\":";
      number(s, k.u - o.roi.x);
      s << ",\"roi_v_px\":";
      number(s, k.v - o.roi.y);
      s << ",\"confidence\":";
      number(s, k.score);
      s << '}';
    }
    s << "],\"valid\":" << (p.valid ? "true" : "false") << ",\"reason\":";
    quoted(s, p.reason);
    s << ",\"roi_refinement\":";
    quoted(s, o.refinement);
    s << ",\"distance_cm\":";
    number(s, p.valid ? p.range_m * 100 : NAN);
    s << ",\"distance_m\":";
    number(s, p.valid ? p.range_m : NAN);
    s << ",\"depth_cm\":";
    number(s, p.valid ? p.t_z_m * 100 : NAN);
    s << ",\"depth_m\":";
    number(s, p.valid ? p.t_z_m : NAN);
    s << ",\"translation_m\":";
    if (p.valid)
      vector3(s, p.tvec);
    else
      s << "null";
    s << ",\"translation_cm\":";
    if (p.valid)
      vector3(s, p.tvec, 100);
    else
      s << "null";
    s << ",\"rvec_rad\":";
    if (p.valid && !p.tilt_ambiguous)
      vector3(s, p.rvec);
    else
      s << "null";
    s << ",\"tilt_ambiguous\":" << (p.tilt_ambiguous ? "true" : "false")
      << ",\"range_spread_m\":";
    number(s, p.range_spread_m);
    s << ",\"reprojection_rms_px\":";
    number(s, p.rms_px);
    s << ",\"used_points\":" << p.used << ",\"inlier_count\":" << p.inliers
      << '}';
    return s.str();
  }
  std::string frame_json(const std::vector<Observation> &obs, int frame_index,
                         const Camera &camera)
  {
    std::ostringstream s;
    s << "{\"frame_index\":" << frame_index << ",\"frame_id\":";
    quoted(s, camera.frame_id);
    s << ",\"distance_reference\":\"logo_origin\",\"detections\":[";
    for (size_t i = 0; i < obs.size(); ++i)
    {
      if (i)
        s << ',';
      s << observation_json(obs[i]);
    }
    s << "]}";
    return s.str();
  }
  cv::Mat annotate(const cv::Mat &frame, const std::vector<Observation> &obs,
                   const Camera &camera, double kpt_conf)
  {
    cv::Mat out = frame.clone();
    for (const auto &o : obs)
    {
      const cv::Scalar color =
          o.pose.valid ? cv::Scalar(0, 220, 0) : cv::Scalar(0, 180, 255);
      if (o.roi.empty())
        continue;
      cv::rectangle(out, o.roi, color, 1);
      auto box = bbox_roi(o.detection.box, frame.size(), 0);
      if (!box.empty())
        cv::rectangle(out, box, color, 2);
      for (size_t i = 0; i < o.detection.keypoints.size(); ++i)
      {
        const auto &p = o.detection.keypoints[i];
        if (!p.usable() || p.u < 0 || p.u >= frame.cols || p.v < 0 ||
            p.v >= frame.rows)
          continue;
        cv::Point q(cvRound(p.u), cvRound(p.v));
        // 关键点用**青色**：它是网络输出的观测量。
        // 红色只留给"由这 9 个点 + 实测几何解算出来的 logo 原点"，
        // 两者同色时根本分不清"点错"还是"解算错"。
        // 青色实心 = 参与解算；红色空心 = 置信度不够或落在图像外，被丢弃。
        const bool accepted = p.score >= kpt_conf;
        if (accepted)
        {
          cv::circle(out, q, 4, {255, 220, 0}, -1);
          cv::circle(out, q, 4, {30, 30, 30}, 1);
        }
        else
        {
          cv::circle(out, q, 5, {0, 0, 255}, 2);
        }
        cv::putText(out, std::to_string(i + 1), q + cv::Point(6, -4), 0, .45,
                    {255, 255, 255}, 1);
      }
      std::ostringstream label;
      if (o.pose.valid)
        label << std::fixed << std::setprecision(1) << o.pose.range_m * 100
              << " cm / " << std::setprecision(3) << o.pose.range_m << " m";
      else
        label << o.pose.reason << "  kp=" << o.usable_keypoints << "/9";
      cv::putText(out, label.str(), {o.roi.x, std::max(18, o.roi.y - 8)}, 0, .55,
                  color, 2);
      if (o.pose.valid && !o.pose.tilt_ambiguous)
      {
        const auto &k = camera.intrinsics;
        cv::Mat K =
            (cv::Mat_<double>(3, 3) << k.fx, 0, k.cx, 0, k.fy, k.cy, 0, 0, 1);
        cv::drawFrameAxes(out, K, camera.distortion, o.pose.rvec, o.pose.tvec,
                          .03F, 2);
      }
    }
    return out;
  }
} // namespace meic_logo_pnp
