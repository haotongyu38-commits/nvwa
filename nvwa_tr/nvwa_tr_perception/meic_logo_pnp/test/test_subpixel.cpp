// 亚像素细化：精度要有提升，护栏要真的挡住。
#include <cmath>
#include <cstdio>
#include <opencv2/imgproc.hpp>
#include "meic_logo_pnp/pipeline.hpp"
namespace {
int failures = 0;
void expect(bool cond, const char* what)
{
  if (!cond) {std::fprintf(stderr, "FAIL: %s\n", what); ++failures;}
}
// 造一个"角"：白色方块，角点被 subpixel 平移 (dx,dy)，真值就是 (x+dx, y+dy)。
cv::Mat corner_image(double dx, double dy, int x = 100, int y = 100)
{
  cv::Mat img(200, 200, CV_8UC1, cv::Scalar(0));
  cv::rectangle(img, {x, y, 70, 70}, cv::Scalar(255), cv::FILLED);
  const cv::Mat warp = (cv::Mat_<double>(2, 3) << 1, 0, dx, 0, 1, dy);
  cv::Mat out;
  cv::warpAffine(img, out, warp, img.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
  return out;
}
}  // namespace
int main()
{
  nvwa::logo::Config config;
  config.subpixel_refine = true;
  config.subpixel_win = 5;
  config.subpixel_max_shift_px = 1.5;

  // 0. 窗口大小的敏感度：打印出来，免得以后随便调参数。
  for (int win : {5, 7, 9}) {
    double sum = 0.0;
    int n = 0;
    for (double dx : {0.2, 0.4, 0.7}) {
      for (double dy : {0.3, 0.6, 0.8}) {
        nvwa::logo::Config c = config;
        c.subpixel_win = win;
        auto g = corner_image(dx, dy);
        std::vector<nvwa::logo::servo::Point2> p{{100.0, 100.0}};
        nvwa::logo::refine_keypoints(g, p, c);
        sum += std::hypot(p[0].x - (100.0 + dx), p[0].y - (100.0 + dy));
        ++n;
      }
    }
    std::printf("win=%d 平均残差 %.3f px\n", win, sum / n);
  }
  // 1. 已知真值的角：细化后必须比整像素更接近真值。
  {
    const cv::Mat gray = corner_image(0.4, 0.7);
    std::vector<nvwa::logo::servo::Point2> pts{{100.0, 100.0}};
    const auto stat = nvwa::logo::refine_keypoints(gray, pts, config);
    const double before = std::hypot(100.0 - 100.4, 100.0 - 100.7);
    const double after = std::hypot(pts[0].x - 100.4, pts[0].y - 100.7);
    std::printf("refined -> (%.3f, %.3f)  真值 (100.4, 100.7)  err %.3f -> %.3f px\n",
                pts[0].x, pts[0].y, before, after);
    expect(stat.accepted == 1, "应接受 1 个点");
    expect(after < before, "细化后误差必须变小");
    expect(after < 0.6, "细化后误差应小于 0.6 px");
    expect(stat.shift_sum > 0.2 && stat.shift_sum < 1.2, "位移量级应在 0.2~1.2 px");
  }
  // 2. 边界点：窗口出界必须拒绝（cornerSubPix 在边界是未定义行为）。
  {
    const cv::Mat gray = corner_image(0.0, 0.0);
    std::vector<nvwa::logo::servo::Point2> pts{{1.0, 100.0}, {100.0, 100.0}};
    const auto stat = nvwa::logo::refine_keypoints(gray, pts, config);
    expect(stat.rejected == 1, "边界点应被拒绝");
    expect(pts[0].x == 1.0 && pts[0].y == 100.0, "被拒绝的点必须保持原值");
  }
  // 3. 位移上限：max_shift 收紧后一个都不许动（防"滑到旁边的角"）。
  {
    const cv::Mat gray = corner_image(0.4, 0.7);
    nvwa::logo::Config tight = config;
    tight.subpixel_max_shift_px = 0.01;
    std::vector<nvwa::logo::servo::Point2> pts{{100.0, 100.0}};
    const auto stat = nvwa::logo::refine_keypoints(gray, pts, config = tight);
    expect(stat.accepted == 0 && stat.rejected == 1, "位移超限应拒绝");
    expect(pts[0].x == 100.0 && pts[0].y == 100.0, "超限的点必须保持原值");
  }
  // 4. 空图 / 非 8U：直接返回，不碰任何点。
  {
    std::vector<nvwa::logo::servo::Point2> pts{{100.0, 100.0}};
    const auto stat = nvwa::logo::refine_keypoints(cv::Mat{}, pts, config);
    expect(stat.accepted == 0 && stat.rejected == 0, "空图应直接跳过");
    const cv::Mat color = corner_image(0.0, 0.0);
    cv::Mat bgr;
    cv::cvtColor(color, bgr, cv::COLOR_GRAY2BGR);
    std::vector<nvwa::logo::servo::Point2> pts2{{100.0, 100.0}};
    const auto stat2 = nvwa::logo::refine_keypoints(bgr, pts2, config);
    expect(stat2.accepted == 0 && pts2[0].x == 100.0, "非 8U 应跳过");
  }
  return failures == 0 ? 0 : 1;
}
