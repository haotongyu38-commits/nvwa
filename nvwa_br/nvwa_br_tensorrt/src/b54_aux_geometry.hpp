#pragma once
// Preview-only geometry. All measurements are in the source camera optical frame.
#include <nvwa_common/ball.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <array>
#include <limits>
#include <algorithm>
#include <vector>
#include <cmath>
#include <cstdint>
#include <string>
#include <cstring>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include "meic_vision_servo/pose_pnp.hpp"
namespace b54aux
{
   using Image = sensor_msgs::msg::Image;
   using Info = sensor_msgs::msg::CameraInfo;
   inline int64_t stamp(const std_msgs::msg::Header &h) { return int64_t(h.stamp.sec) * 1000000000LL + h.stamp.nanosec; }
   inline bool calibration(const Info &m, const Image &im)
   {
      return m.header.frame_id == im.header.frame_id && m.width == im.width && m.height == im.height &&
             m.binning_x <= 1 && m.binning_y <= 1 && !m.roi.x_offset && !m.roi.y_offset &&
             (!m.roi.width || m.roi.width == m.width) && (!m.roi.height || m.roi.height == m.height) &&
             (m.distortion_model == "plumb_bob" || m.distortion_model == "rational_polynomial") &&
             (m.d.empty() || m.d.size() == 4 || m.d.size() == 5 || m.d.size() == 8 || m.d.size() == 12 || m.d.size() == 14) &&
             std::all_of(m.k.begin(), m.k.end(), [](double x)
                         { return std::isfinite(x); }) &&
             std::all_of(m.d.begin(), m.d.end(), [](double x)
                         { return std::isfinite(x); }) &&
             m.k[0] > 1 && m.k[4] > 1 && m.k[1] == 0 && m.k[3] == 0 && m.k[6] == 0 && m.k[7] == 0 && m.k[8] == 1;
   }
   // Ignore acquisition timestamp: compare all calibration-defining fields.
   inline bool sameCalibration(const Info &a, const Info &b)
   {
      return a.header.frame_id == b.header.frame_id && a.width == b.width && a.height == b.height &&
             a.distortion_model == b.distortion_model && a.d == b.d && a.k == b.k && a.r == b.r && a.p == b.p &&
             a.binning_x == b.binning_x && a.binning_y == b.binning_y &&
             a.roi.x_offset == b.roi.x_offset && a.roi.y_offset == b.roi.y_offset &&
             a.roi.width == b.roi.width && a.roi.height == b.roi.height && a.roi.do_rectify == b.roi.do_rectify;
   }
   inline cv::Mat K(const Info &i) { return cv::Mat(3, 3, CV_64F, const_cast<double *>(i.k.data())).clone(); }
   inline cv::Mat D(const Info &i) { return i.d.empty() ? cv::Mat() : cv::Mat(i.d, true).reshape(1, 1); }
   struct Geometry
   {
      bool valid = false, ambiguous = false;
      cv::Vec3d xyz{};
      double rms = 0, coverage = 0;
      std::string reason = "无有效测量";
   };
   // Original MEIC paperlogo_small/big point tables, integration/w1 7b176a05.
   // Model coordinates are centimeters, converted once to meters. Origin is (0,0,0).
   inline std::vector<cv::Point3f> logoPoints(const std::string &size)
   {
      const std::array<cv::Point2d, 9> small{{{-2.3, 3.9}, {2.2, 3.8}, {-4., .6}, {4.2, .3}, {-3.4, -1.6}, {3.15, -1.55}, {-1.45, -3.7}, {1.61, -4.55}, {.55, .45}}};
      const std::array<cv::Point2d, 9> big{{{-5., 7.}, {4.8, 7.}, {-8.95, -1.5}, {9.3, -1.2}, {-7.4, -3.7}, {7., -3.6}, {-3.2, -8.3}, {3.5, -8.}, {1.2, .7}}};
      if (size != "small" && size != "big")
         throw std::invalid_argument("logo size must be small or big");
      std::vector<cv::Point3f> p;
      for (auto v : size == "small" ? small : big)
         p.emplace_back(v.x * .01, v.y * .01, 0);
      return p;
   }
   inline Geometry logoPnP(const std::vector<meic_vision_servo::Point2> &uv, const Info &info, const std::vector<cv::Point3f> &model)
   {
      Geometry out;
      meic_vision_servo::Intrinsics k{info.k[0], info.k[4], info.k[2], info.k[5], int(info.width), int(info.height)};
      meic_vision_servo::PosePnpConfig cfg;
      cfg.min_points = 6;
      cfg.min_inliers = 6;
      cfg.max_rms_px = 3.;
      cfg.ambiguity_range_tolerance_m = .01;
      auto r = meic_vision_servo::solve_logo_pnp_planar(uv, model, {0, 0, 0}, k, D(info), cfg);
      if (!r.valid)
      {
         out.reason = r.reason;
         return out;
      }
      out.valid = true;
      out.xyz = r.tvec;
      out.rms = r.rms_px;
      out.ambiguous = r.tilt_ambiguous;
      out.reason = "九点平面 PnP";
      return out;
   }
   // Project the actual metric logo origin through a robust planar homography.
   // This is pixel-only evidence, not a distance or pose. Undistort first, then
   // redistort the projected ray into the original RGB pixel coordinates.
   inline bool logoPixelCenter(const std::vector<meic_vision_servo::Point2> &uv, const Info &info,
                               const std::vector<cv::Point3f> &model, cv::Point2d &center)
   {
      if (uv.size() != model.size())
         return false;
      std::vector<cv::Point2f> obj, px, rays;
      for (size_t i = 0; i < uv.size(); ++i)
         if (std::isfinite(uv[i].x) && std::isfinite(uv[i].y))
         {
            obj.emplace_back(model[i].x, model[i].y);
            px.emplace_back(uv[i].x, uv[i].y);
         }
      if (obj.size() < 4)
         return false;
      cv::undistortPoints(px, rays, K(info), D(info));
      std::vector<cv::Point2f> hull;
      cv::convexHull(obj, hull);
      if (hull.size() < 3 || cv::contourArea(hull) < .0005)
         return false;
      cv::Mat mask;
      const auto H = cv::findHomography(obj, rays, cv::RANSAC, 2. / std::min(info.k[0], info.k[4]), mask, 64, .99);
      if (H.empty() || cv::countNonZero(mask) < 4 || cv::countNonZero(mask) < .75 * obj.size())
         return false;
      // Reject extrapolation from points concentrated on one side of the origin.
      std::vector<cv::Point2f> inliers;
      for (size_t i = 0; i < obj.size(); ++i)
         if (mask.at<uint8_t>(int(i)))
            inliers.push_back(obj[i]);
      cv::convexHull(inliers, hull);
      if (hull.size() < 3 || cv::pointPolygonTest(hull, {0, 0}, false) < 0)
         return false;
      std::vector<cv::Point2f> origin{{0, 0}}, projected;
      cv::perspectiveTransform(origin, projected, H);
      if (projected.empty() || !std::isfinite(projected[0].x) || !std::isfinite(projected[0].y))
         return false;
      std::vector<cv::Point3d> ray{{projected[0].x, projected[0].y, 1.}};
      std::vector<cv::Point2d> result;
      cv::projectPoints(ray, cv::Vec3d{}, cv::Vec3d{}, K(info), D(info), result);
      if (result.empty() || !std::isfinite(result[0].x) || !std::isfinite(result[0].y) ||
          result[0].x < 0 || result[0].x >= info.width || result[0].y < 0 || result[0].y >= info.height)
         return false;
      center = result[0];
      return true;
   }
   // Partial PnP is a separate preview estimate using actual indexed model points.
   // No bbox corners, no fabricated keypoints. Require tighter reprojection and
   // coverage thresholds; reject ambiguous planar orientation.
   inline Geometry logoPartialPnP(const std::vector<meic_vision_servo::Point2> &uv, const Info &info, const std::vector<cv::Point3f> &model)
   {
      Geometry out;
      out.reason = "少点 PnP 估距";
      const auto count = std::count_if(uv.begin(), uv.end(), [](const auto &p)
                                       { return std::isfinite(p.x) && std::isfinite(p.y); });
      if (count < 4 || count > 5)
         return out;
      meic_vision_servo::Intrinsics k{info.k[0], info.k[4], info.k[2], info.k[5], int(info.width), int(info.height)};
      meic_vision_servo::PosePnpConfig cfg;
      cfg.min_points = 4;
      cfg.min_inliers = 4;
      cfg.max_rms_px = 1.8;
      cfg.ransac_reprojection_px = 1.8;
      cfg.min_coverage = .25;
      cfg.ambiguity_margin_px = .5;
      auto p = meic_vision_servo::solve_logo_pnp_planar(uv, model, {0, 0, 0}, k, D(info), cfg);
      if (!p.valid || p.tilt_ambiguous || !std::isfinite(p.tvec[2]) || p.tvec[2] <= 0)
         return out;
      out.valid = true;
      out.xyz = p.tvec;
      out.rms = p.rms_px;
      return out;
   }
   // Known-radius sphere fit on aligned optical-Z, using distortion-corrected
   // rays rather than full-image rectification or a fictitious planar PnP.
   inline Geometry stoneFit(const Image &d, const Info &info, const cv::Rect2f &box, double radius)
   {
      Geometry out;
      out.reason = "深度球面证据不足";
      const int bytes = d.encoding == "16UC1" ? 2 : d.encoding == "32FC1" ? 4
                                                                          : 0;
      if (!bytes || d.is_bigendian || d.width != info.width || d.height != info.height || d.header.frame_id != info.header.frame_id ||
          d.step < size_t(d.width) * bytes || d.data.size() < size_t(d.step) * d.height || box.width < 16 || box.height < 16 ||
          box.x < 0 || box.y < 0 || box.x + box.width >= d.width || box.y + box.height >= d.height)
         return out;
      const double u = box.x + box.width / 2, v = box.y + box.height / 2, rx = box.width / 2, ry = box.height / 2;
      int step = std::max(1, int(std::ceil(std::sqrt(box.area() / 1500.))));
      std::vector<cv::Point2f> uv;
      std::vector<double> z, central;
      for (int y = int(std::ceil(box.y)); y <= int(std::floor(box.y + box.height)); y += step)
         for (int x = int(std::ceil(box.x)); x <= int(std::floor(box.x + box.width)); x += step)
         {
            double q = std::pow((x - u) / rx, 2) + std::pow((y - v) / ry, 2);
            if (q > .86 * .86)
               continue;
            const auto *p = d.data.data() + size_t(y) * d.step + size_t(x) * bytes;
            double m = 0;
            if (bytes == 2)
            {
               uint16_t a;
               std::memcpy(&a, p, 2);
               m = a * .001;
            }
            else
            {
               float a;
               std::memcpy(&a, p, 4);
               m = a;
            }
            if (!std::isfinite(m) || m < .15 || m > 8.)
               m = std::numeric_limits<double>::quiet_NaN();
            uv.emplace_back(x, y);
            z.push_back(m);
            if (q <= .12 && std::isfinite(m))
               central.push_back(m);
         }
      if (uv.size() < 80 || central.size() < 12)
         return out;
      auto mid = central.begin() + central.size() / 2;
      std::nth_element(central.begin(), mid, central.end());
      double front = *mid;
      uv.emplace_back(u, v);
      std::vector<cv::Point2f> rays;
      cv::undistortPoints(uv, rays, K(info), D(info));
      Eigen::Vector3d ray(rays.back().x, rays.back().y, 1), seed = ray * front + radius * ray.normalized();
      std::vector<Eigen::Vector3d> pts;
      std::vector<Eigen::Vector3d> support;
      std::vector<double> measured;
      for (size_t i = 0; i < z.size(); ++i)
      {
         Eigen::Vector3d a(rays[i].x, rays[i].y, 1), p = a * z[i];
         support.push_back(a);
         measured.push_back(z[i]);
         if (std::isfinite(z[i]) && std::abs(z[i] - front) <= 2 * radius && std::abs((p - seed).norm() - radius) <= radius * .45)
            pts.push_back(p);
      }
      if (pts.size() < 80)
         return out;
      auto fit = nvwa::fitSphere(pts, radius, seed, 15);
      if (!fit.valid || (fit.center - seed).norm() > radius * .6)
         return out;
      std::vector<Eigen::Vector3d> inliers;
      for (auto p : pts)
         if (std::abs((p - fit.center).norm() - radius) <= .012)
            inliers.push_back(p);
      if (inliers.size() < 80 || double(inliers.size()) / pts.size() < .75)
         return out;
      fit = nvwa::fitSphere(inliers, radius, fit.center, 15);
      if (!fit.valid || !fit.center.allFinite() || fit.center.z() <= radius + .05 || fit.condition > 20 || fit.residual_rmse > .012)
         return out;
      std::array<int, 4> expected{}, good{};
      int samples = 0, matched = 0, blocked = 0;
      double sq = 0;
      for (size_t i = 0; i < support.size(); ++i)
      {
         const auto &a = support[i];
         double aa = a.squaredNorm(), bb = a.dot(fit.center), cc = fit.center.squaredNorm() - radius * radius, disc = bb * bb - aa * cc;
         if (disc < aa * radius * radius * .12)
            continue;
         double pred = (bb - std::sqrt(disc)) / aa;
         if (pred <= .05)
            continue;
         int quadrant = (uv[i].x >= u ? 1 : 0) + (uv[i].y >= v ? 2 : 0);
         ++expected[quadrant];
         ++samples;
         if (!std::isfinite(measured[i]))
            continue; // Missing depth counts as unsupported, never as an inlier.
         double e = measured[i] - pred;
         if (e < -.012)
            ++blocked;
         if (std::abs(e) <= .012)
         {
            ++good[quadrant];
            ++matched;
            sq += e * e;
         }
      }
      if (samples < 80 || matched < 80 || double(matched) / samples < .8 || double(blocked) / samples > .05)
         return out;
      for (int i = 0; i < 4; ++i)
         if (expected[i] < 10 || double(good[i]) / expected[i] < .65)
            return out;
      // Verify projected center and extent against detector bbox using distorted
      // projections of tangent rays sampled around the fitted sphere.
      Eigen::Vector3d c = fit.center, n = c.normalized();
      if (c.norm() <= radius)
         return out;
      Eigen::Vector3d a = n.unitOrthogonal(), b = n.cross(a);
      double alpha = std::asin(radius / c.norm());
      std::vector<cv::Point3f> tangents;
      for (int i = 0; i < 48; ++i)
      {
         double t = 6.283185307179586 * i / 48;
         Eigen::Vector3d q = std::cos(alpha) * n + std::sin(alpha) * (std::cos(t) * a + std::sin(t) * b);
         tangents.emplace_back(q.x(), q.y(), q.z());
      }
      std::vector<cv::Point2f> silhouette;
      cv::projectPoints(tangents, cv::Vec3d{}, cv::Vec3d{}, K(info), D(info), silhouette);
      auto pred = cv::boundingRect(silhouette);
      double pu = pred.x + pred.width * .5, pv = pred.y + pred.height * .5;
      if (std::abs(pu - u) > rx * .25 || std::abs(pv - v) > ry * .25 || pred.width / box.width < .8 || pred.width / box.width > 1.4 || pred.height / box.height < .8 || pred.height / box.height > 1.4)
         return out;
      out.valid = true;
      out.xyz = {c.x(), c.y(), c.z()};
      out.rms = std::sqrt(sq / matched);
      out.coverage = double(matched) / samples;
      out.reason = "RGB-D 球心候选";
      return out;
   }
   // Independent monocular size estimate. A sphere has tangent rays, NOT four
   // planar correspondences. Distortion-corrected edge midpoints approximate its
   // angular extents; this diagnostic never sets verified RGB-D geometry valid.
   inline Geometry stoneAngularEstimate(const Info &info, const cv::Rect2f &box, double radius)
   {
      Geometry out;
      out.reason = "单目球径估算";
      if (box.width < 16 || box.height < 16 || box.x < 0 || box.y < 0 || box.x + box.width >= info.width || box.y + box.height >= info.height)
         return out;
      float u = box.x + box.width * .5f, v = box.y + box.height * .5f;
      std::vector<cv::Point2f> px{{box.x, v}, {box.x + box.width, v}, {u, box.y}, {u, box.y + box.height}}, r;
      cv::undistortPoints(px, r, K(info), D(info));
      if (r.size() != 4)
         return out;
      double x1 = std::atan(r[0].x), x2 = std::atan(r[1].x), y1 = std::atan(r[2].y), y2 = std::atan(r[3].y);
      double hx = (x2 - x1) * .5, hy = (y2 - y1) * .5, mx = (x1 + x2) * .5, my = (y1 + y2) * .5;
      if (hx < .001 || hy < .001 || hx > 1.2 || hy > 1.2)
         return out;
      double zx = radius * std::cos(mx) / std::sin(hx), zy = radius * std::cos(my) / std::sin(hy), z = (zx + zy) * .5;
      if (!std::isfinite(z) || z <= radius || std::abs(zx - zy) > .25 * z)
         return out;
      out.xyz = {z * std::tan(mx), z * std::tan(my), z};
      out.valid = std::isfinite(cv::norm(out.xyz));
      return out;
   }
   // Optional RGB-only silhouette refinement. A sphere's undistorted tangent rays
   // lie on a cone; on the unit sphere they lie on a small circle n·ray=cos(alpha).
   // The network box restricts edge search. Bad/partial contours fall back to the
   // independent angular bbox estimate, never to a purported measured RGB-D pose.
   inline Geometry stoneSilhouetteEstimate(const Image &im, const Info &info,
                                           const cv::Rect2f &box, double radius, const Geometry &bbox)
   {
      Geometry out;
      out.reason = "单目轮廓估距";
      if (!bbox.valid || box.width < 36 || box.height < 36 || im.step < size_t(im.width) * 3 ||
          im.data.size() < size_t(im.step) * im.height || (im.encoding != "bgr8" && im.encoding != "rgb8"))
         return out;
      int x0 = std::max(0, int(std::floor(box.x - box.width * .15))), y0 = std::max(0, int(std::floor(box.y - box.height * .15)));
      int x1 = std::min(int(im.width), int(std::ceil(box.x + box.width * 1.15))), y1 = std::min(int(im.height), int(std::ceil(box.y + box.height * 1.15)));
      if (x1 - x0 < 10 || y1 - y0 < 10)
         return out;
      cv::Mat src(im.height, im.width, CV_8UC3, const_cast<uint8_t *>(im.data.data()), im.step);
      cv::Mat gray, small, gx, gy;
      const cv::Rect roi(x0, y0, x1 - x0, y1 - y0);
      cv::cvtColor(src(roi), gray, im.encoding == "rgb8" ? cv::COLOR_RGB2GRAY : cv::COLOR_BGR2GRAY);
      double scale = std::min(1., 256. / std::max(gray.cols, gray.rows));
      cv::resize(gray, small, {}, scale, scale, cv::INTER_AREA);
      double sx = double(small.cols) / gray.cols, sy = double(small.rows) / gray.rows;
      cv::GaussianBlur(small, small, {3, 3}, .8);
      cv::Sobel(small, gx, CV_32F, 1, 0, 3);
      cv::Sobel(small, gy, CV_32F, 0, 1, 3);
      double u = (box.x + box.width * .5 - x0) * sx, v = (box.y + box.height * .5 - y0) * sy, rx = box.width * .5 * sx, ry = box.height * .5 * sy;
      std::vector<cv::Point2f> pixels;
      std::array<int, 4> sectors{};
      for (int i = 0; i < 48; ++i)
      {
         double t = 6.283185307179586 * i / 48., dx = std::cos(t), dy = std::sin(t);
         double nx = dx / rx, ny = dy / ry, n = std::hypot(nx, ny);
         nx /= n;
         ny /= n;
         double best = 0, bx = 0, by = 0;
         for (int j = 0; j <= 16; ++j)
         {
            double r = .82 + j * .0225;
            int x = cvRound(u + r * rx * dx), y = cvRound(v + r * ry * dy);
            if (x < 1 || y < 1 || x >= small.cols - 1 || y >= small.rows - 1)
               continue;
            double a = gx.at<float>(y, x), b = gy.at<float>(y, x);
            double strength = std::abs(a * nx + b * ny), mag = std::hypot(a, b);
            if (strength < 35 || strength < .65 * mag)
               continue;
            double score = strength * (1. - .7 * std::abs(r - 1.));
            if (score > best)
            {
               best = score;
               bx = x;
               by = y;
            }
         }
         if (best > 0)
         {
            pixels.emplace_back(float(x0 + bx / sx), float(y0 + by / sy));
            ++sectors[i / 12];
         }
      }
      if (pixels.size() < 32 || *std::min_element(sectors.begin(), sectors.end()) < 6)
         return out;
      std::vector<cv::Point2f> rays;
      cv::undistortPoints(pixels, rays, K(info), D(info));
      std::vector<Eigen::Vector3d> unit;
      for (auto p : rays)
      {
         if (!std::isfinite(p.x) || !std::isfinite(p.y))
            return out;
         unit.push_back(Eigen::Vector3d(p.x, p.y, 1).normalized());
      }
      auto fit = [&](const std::vector<Eigen::Vector3d> &a, Eigen::Vector3d &n, double &angle)
      {
         Eigen::Vector3d mean = Eigen::Vector3d::Zero();
         for (const auto &p : a)
            mean += p;
         mean /= a.size();
         Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
         for (const auto &p : a)
         {
            Eigen::Vector3d d = p - mean;
            cov += d * d.transpose();
         }
         Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov);
         if (eig.info() != Eigen::Success || eig.eigenvalues()[1] < 1e-9 || eig.eigenvalues()[1] < .2 * eig.eigenvalues()[2])
            return false;
         n = eig.eigenvectors().col(0);
         if (n.dot(mean) < 0)
            n = -n;
         if (n.z() <= 0)
            return false;
         double sum = 0;
         for (const auto &p : a)
            sum += std::acos(std::clamp(n.dot(p), -1., 1.));
         angle = sum / a.size();
         return std::isfinite(angle) && angle > .001 && angle < 1.2;
      };
      Eigen::Vector3d n;
      double alpha = 0;
      if (!fit(unit, n, alpha))
         return out;
      std::vector<Eigen::Vector3d> in;
      for (auto p : unit)
         if (std::abs(std::acos(std::clamp(n.dot(p), -1., 1.)) - alpha) <= .12 * alpha)
            in.push_back(p);
      if (in.size() < 28 || double(in.size()) / unit.size() < .8 || !fit(in, n, alpha))
         return out;
      double sq = 0;
      for (auto p : in)
      {
         double e = std::acos(std::clamp(n.dot(p), -1., 1.)) - alpha;
         sq += e * e;
      }
      double rms = std::sqrt(sq / in.size());
      if (rms > .065 * alpha)
         return out;
      Eigen::Vector3d c = n * (radius / std::sin(alpha));
      cv::Vec3d xyz(c.x(), c.y(), c.z());
      if (!c.allFinite() || c.z() <= radius || cv::norm(xyz - bbox.xyz) > .20 * cv::norm(bbox.xyz))
         return out;
      out.valid = true;
      out.xyz = xyz;
      out.rms = rms;
      out.coverage = double(in.size()) / 48.;
      return out;
   }
   // 3 independent constant-velocity Kalman axes. Reset on target loss,
   // acquisition discontinuity or a large jump; no predicted-only valid result.
   class Kalman3
   {
      struct Axis
      {
         double x = 0, v = 0, p = 1, q = 0, r = 1;
      };
      std::array<Axis, 3> a_{};
      int64_t last_ = 0;
      std::string frame_;

   public:
      void reset()
      {
         last_ = 0;
         frame_.clear();
      }
      cv::Vec3d update(const cv::Vec3d &z, int64_t ns, const std::string &frame, double sigma)
      {
         double dt = (ns - last_) * 1e-9;
         cv::Vec3d prediction{};
         for (int i = 0; i < 3; ++i)
            prediction[i] = a_[i].x + a_[i].v * dt;
         if (!last_ || frame != frame_ || dt <= 0 || dt > .7 || cv::norm(z - prediction) > .25)
         {
            for (int i = 0; i < 3; ++i)
               a_[i] = {z[i], 0., sigma * sigma, 0., .25};
         }
         else
            for (int i = 0; i < 3; ++i)
            {
               auto &a = a_[i];
               double s2 = .8 * .8, d2 = dt * dt;
               a.x += a.v * dt;
               double p = a.p + 2 * dt * a.q + d2 * a.r + s2 * d2 * d2 / 4;
               double q = a.q + dt * a.r + s2 * d2 * dt / 2, r = a.r + s2 * d2, den = p + sigma * sigma;
               double k = p / den, l = q / den, e = z[i] - a.x;
               a.x += k * e;
               a.v += l * e;
               a.p = (1 - k) * p;
               a.q = (1 - k) * q;
               a.r = std::max(1e-9, r - l * q);
            }
         last_ = ns;
         frame_ = frame;
         return {a_[0].x, a_[1].x, a_[2].x};
      }
   };
}
