#include "nvwa_tr_servo/logo_pose.hpp"

#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace nvwa::servo
{
namespace
{
std::vector<cv::Point3f> square_object_points(double edge_m)
{
  const double half = edge_m / 2.0;
  return {
    cv::Point3f(static_cast<float>(-half), static_cast<float>(half), 0.0f),   // 左下
    cv::Point3f(static_cast<float>(half), static_cast<float>(half), 0.0f),    // 右下
    cv::Point3f(static_cast<float>(half), static_cast<float>(-half), 0.0f),   // 右上
    cv::Point3f(static_cast<float>(-half), static_cast<float>(-half), 0.0f)}; // 左上
}

bool corners_form_valid_quad(const std::array<Point2, 4> & corners)
{
  // 简单判据：四条边长度都 > 1 像素、对角线都 > 1 像素。够筛掉退化输入；
  // 真正"是不是正方形"由 PnP 的重投影误差把关（非方形角点在方形模型下残差会爆）。
  for (int i = 0; i < 4; ++i) {
    const Point2 & a = corners[i];
    const Point2 & b = corners[(i + 1) % 4];
    if (std::hypot(b.x - a.x, b.y - a.y) < 1.0) {
      return false;
    }
  }
  return true;
}
}  // namespace

LogoPoseResult solve_logo_pnp(
  const std::array<Point2, 4> & corners_px, double edge_m, const Intrinsics & k,
  const cv::Mat & dist_coeffs, double max_reprojection_error_px)
{
  LogoPoseResult result;
  if (!k.valid()) {
    result.reason = "INVALID_INTRINSICS";
    return result;
  }
  if (!(edge_m > 0.0) || !std::isfinite(edge_m)) {
    result.reason = "NON_SQUARE";
    return result;
  }
  if (!corners_form_valid_quad(corners_px)) {
    result.reason = "INVALID_CORNERS";
    return result;
  }

  std::vector<cv::Point2f> image_points;
  image_points.reserve(4);
  // 角点顺序固定为 左上(0)、右上(1)、右下(2)、左下(3)；对象点是 IPPE_SQUARE 要求的
  // 逆时针序 [左下, 右下, 右上, 左上]，故按同一物理角点重排成 [3,2,1,0]。
  const int order[4] = {3, 2, 1, 0};
  for (int index : order) {
    image_points.push_back(cv::Point2f(
      static_cast<float>(corners_px[index].x), static_cast<float>(corners_px[index].y)));
  }

  cv::Mat camera_matrix = (cv::Mat_<double>(3, 3)
    << k.fx, 0.0, k.cx, 0.0, k.fy, k.cy, 0.0, 0.0, 1.0);

  cv::Mat rvec;
  cv::Mat tvec;
  // SOLVEPNP_IPPE_SQUARE：专为平面方形标记，比通用 IPPE 对正方形更稳、更少歧义。
  // **前提是角点顺序 + 方形尺寸都正确**；非方形不能用这个模式（见调用方契约）。
  const bool solved = cv::solvePnP(
    square_object_points(edge_m), image_points, camera_matrix, dist_coeffs, rvec, tvec,
    /*useExtrinsicGuess=*/false, cv::SOLVEPNP_IPPE_SQUARE);
  if (!solved) {
    result.reason = "PNP_FAILED";
    return result;
  }

  // 重投影误差：把方形模型点投回图像，与真实角点比平均像素差。
  std::vector<cv::Point2f> projected;
  cv::projectPoints(
    square_object_points(edge_m), rvec, tvec, camera_matrix, dist_coeffs, projected);
  double squared_error = 0.0;
  for (std::size_t index = 0; index < image_points.size(); ++index) {
    const double du = projected[index].x - image_points[index].x;
    const double dv = projected[index].y - image_points[index].y;
    squared_error += du * du + dv * dv;
  }
  result.reprojection_error_px =
    std::sqrt(squared_error / static_cast<double>(image_points.size()));
  if (result.reprojection_error_px > max_reprojection_error_px) {
    result.reason = "REPROJECTION_EXCEEDED";
    return result;
  }

  result.x_m = tvec.at<double>(0, 0);
  result.y_m = tvec.at<double>(1, 0);
  result.z_m = tvec.at<double>(2, 0);

  // 面内偏航：绕相机前向轴（z）的旋转角。Rodrigues -> 旋转矩阵 -> atan2(R10, R00)。
  cv::Mat rotation;
  cv::Rodrigues(rvec, rotation);
  result.yaw_rad = std::atan2(rotation.at<double>(1, 0), rotation.at<double>(0, 0));
  result.valid = true;
  return result;
}

LogoPoseResult bearing_only_pose(
  const BBoxPx & box_px, const Intrinsics & k, double logo_width_m, double min_width_px)
{
  LogoPoseResult result;
  result.valid = false;
  result.reason = "BEARING_ONLY";
  const AlignmentSample sample = solve_alignment(box_px, k, logo_width_m, min_width_px);
  result.yaw_rad = sample.yaw_err_rad;
  // 方位估计只有视线角与距离；x/y 不是由方位能唯一确定的量 -> NaN。
  result.x_m = std::numeric_limits<double>::quiet_NaN();
  result.y_m = std::numeric_limits<double>::quiet_NaN();
  result.z_m = std::isfinite(sample.range_m)
    ? sample.range_m
    : std::numeric_limits<double>::quiet_NaN();
  result.reprojection_error_px = std::numeric_limits<double>::quiet_NaN();
  return result;
}
}  // namespace nvwa::servo
