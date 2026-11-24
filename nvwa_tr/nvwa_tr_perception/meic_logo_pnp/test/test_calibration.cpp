#include <filesystem>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "meic_logo_pnp/pipeline.hpp"
int main(int argc, char** argv) {
  try {
    if (argc != 3)
      throw std::runtime_error("test_calibration generate|check directory");
    std::filesystem::path dir(argv[2]);
    if (std::string(argv[1]) == "check") {
      auto c = nvwa::logo::load_camera((dir / "camera.yaml").string());
      if (std::abs(c.intrinsics.fx - 900) > 27 ||
          std::abs(c.intrinsics.fy - 910) > 27 ||
          std::abs(c.intrinsics.cx - 640) > 15 ||
          std::abs(c.intrinsics.cy - 360) > 15)
        throw std::runtime_error(
            "Calibration failed to recover synthetic camera intrinsics");
      std::cout << "PASS calibration fx=" << c.intrinsics.fx
                << " fy=" << c.intrinsics.fy << '\n';
      return 0;
    }
    std::filesystem::create_directories(dir);
    // Remove only this test's previous output, not user calibration files.
    std::filesystem::remove(dir / "camera.yaml");
    cv::Mat board(280, 400, CV_8UC1, cv::Scalar(255));
    for (int y = 0; y < 7; ++y)
      for (int x = 0; x < 10; ++x)
        if ((x + y) % 2 == 0)
          cv::rectangle(board, {x * 40, y * 40, 40, 40}, cv::Scalar(0), -1);
    cv::Mat K = (cv::Mat_<double>(3, 3) << 900, 0, 640, 0, 910, 360, 0, 0, 1);
    std::vector<cv::Point3f> physical{
        {0, 0, 0}, {.25F, 0, 0}, {.25F, .175F, 0}, {0, .175F, 0}};
    std::vector<cv::Point2f> pixels{{0, 0}, {400, 0}, {400, 280}, {0, 280}};
    for (int i = 0; i < 20; ++i) {
      std::vector<cv::Point2f> projected;
      cv::projectPoints(physical,
                        cv::Vec3d(-.3 + .13 * (i % 5), -.25 + .18 * (i % 4),
                                  -.15 + .1 * (i % 3)),
                        cv::Vec3d(-.12 + .035 * (i % 3), -.09 + .025 * (i % 4),
                                  .52 + .06 * (i % 5)),
                        K, cv::Mat(), projected);
      auto H = cv::getPerspectiveTransform(pixels, projected);
      cv::Mat image;
      cv::warpPerspective(board, image, H, {1280, 720}, cv::INTER_LINEAR,
                          cv::BORDER_CONSTANT, cv::Scalar(180));
      cv::imwrite((dir / ("board_" + std::to_string(i) + ".png")).string(),
                  image);
    }
    return 0;
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
