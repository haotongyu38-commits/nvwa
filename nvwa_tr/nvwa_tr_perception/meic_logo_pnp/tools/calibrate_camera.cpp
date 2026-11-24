// Pinhole calibration from full-resolution checkerboard images. No made-up K.
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>
#include <vector>
#ifdef MEIC_LOGO_PNP_HIGHGUI
#include <opencv2/highgui.hpp>
#include <opencv2/videoio.hpp>
#endif
#include <yaml-cpp/yaml.h>
int main(int argc, char** argv) {
  try {
    std::string pattern, output = "camera.yaml", capture_dir;
    int cols = 9, rows = 6;
    [[maybe_unused]] int camera_id = 0, width = 1280, height = 720;
    double square_cm = 0;
    for (int i = 1; i < argc; ++i) {
      std::string a = argv[i];
      auto value = [&]() {
        if (++i >= argc) throw std::runtime_error("Missing option value");
        return std::string(argv[i]);
      };
      if (a == "--images")
        pattern = value();
      else if (a == "--output")
        output = value();
      else if (a == "--cols")
        cols = std::stoi(value());
      else if (a == "--rows")
        rows = std::stoi(value());
      else if (a == "--square-cm")
        square_cm = std::stod(value());
      else if (a == "--capture")
        capture_dir = value();
      else if (a == "--camera")
        camera_id = std::stoi(value());
      else if (a == "--width")
        width = std::stoi(value());
      else if (a == "--height")
        height = std::stoi(value());
      else if (a == "--help") {
        std::cout << "logo_calibrate --images 'calib/*.jpg' --cols 9 --rows 6 "
                     "--square-cm 2.5 --output camera.yaml\n"
                  << "logo_calibrate --capture calib --camera 0 --width 1280 "
                     "--height 720 (GUI build; SPACE captures, Q quits)\n";
        return 0;
      } else
        throw std::runtime_error("Unknown option: " + a);
    }
    if (!capture_dir.empty()) {
#ifdef MEIC_LOGO_PNP_HIGHGUI
      if (width <= 0 || height <= 0)
        throw std::runtime_error("Invalid capture resolution");
      std::filesystem::create_directories(capture_dir);
      cv::VideoCapture cap(camera_id);
      cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
      cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
      if (!cap.isOpened())
        throw std::runtime_error("Cannot open calibration camera");
      cv::Mat frame;
      int n = 0;
      while (cap.read(frame)) {
        auto view = frame.clone();
        std::vector<cv::Point2f> corners;
        bool found = cv::findChessboardCorners(frame, {cols, rows}, corners);
        cv::drawChessboardCorners(view, {cols, rows}, corners, found);
        cv::imshow("Calibration: SPACE save / Q quit", view);
        int key = cv::waitKey(1);
        if (key == 'q' || key == 27) break;
        if (key == ' ' && found) {
          auto filename = std::filesystem::path(capture_dir) /
                          ("calib_" + std::to_string(n++) + ".png");
          if (std::filesystem::exists(filename))
            throw std::runtime_error(
                "Capture filename exists; choose a new directory");
          if (!cv::imwrite(filename.string(), frame))
            throw std::runtime_error("Cannot save calibration image");
          std::cout << filename << " saved (" << frame.cols << "x" << frame.rows
                    << ")\n";
        }
      }
      return 0;
#else
      throw std::runtime_error(
          "Capture requires -DMEIC_LOGO_PNP_HIGHGUI=ON; otherwise supply "
          "--images");
#endif
    }
    if (pattern.empty() || cols < 3 || rows < 3 || !std::isfinite(square_cm) ||
        square_cm <= 0)
      throw std::runtime_error(
          "Require --images glob, --cols/--rows internal corners >=3 and "
          "actual --square-cm >0");
    std::vector<cv::String> files;
    cv::glob(pattern, files);
    std::vector<cv::Point3f> board;
    for (int y = 0; y < rows; ++y)
      for (int x = 0; x < cols; ++x)
        board.emplace_back(x * square_cm * .01, y * square_cm * .01, 0);
    std::vector<std::vector<cv::Point2f>> observations;
    std::vector<std::vector<cv::Point3f>> objects;
    cv::Size size;
    for (const auto& path : files) {
      auto image = cv::imread(path, cv::IMREAD_GRAYSCALE);
      if (image.empty()) continue;
      if (size.empty()) size = image.size();
      if (image.size() != size)
        throw std::runtime_error(
            "All calibration images must have identical resolution");
      std::vector<cv::Point2f> corners;
      if (!cv::findChessboardCorners(
              image, {cols, rows}, corners,
              cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE)) {
        std::cerr << "No complete checkerboard: " << path << '\n';
        continue;
      }
      cv::cornerSubPix(
          image, corners, {11, 11}, {-1, -1},
          {cv::TermCriteria::EPS | cv::TermCriteria::COUNT, 40, .001});
      observations.push_back(corners);
      objects.push_back(board);
    }
    if (observations.size() < 12)
      throw std::runtime_error(
          "Need >=12 valid diverse checkerboard views; aim for 20-30");
    cv::Mat K, D;
    std::vector<cv::Mat> rvecs, tvecs;
    double rms =
        cv::calibrateCamera(objects, observations, size, K, D, rvecs, tvecs);
    if (!std::isfinite(rms) || rms > 1.5 || !cv::checkRange(K) ||
        !cv::checkRange(D) || K.at<double>(0, 0) <= 1 ||
        K.at<double>(1, 1) <= 1)
      throw std::runtime_error(
          "Calibration rejected (RMS >1.5px or invalid intrinsics); improve "
          "board quality/view diversity");
    YAML::Emitter y;
    y.SetDoublePrecision(15);
    y << YAML::BeginMap << YAML::Key << "calibrated" << YAML::Value << true;
    y << YAML::Key << "image_width" << YAML::Value << size.width << YAML::Key
      << "image_height" << YAML::Value << size.height;
    y << YAML::Key << "camera_matrix" << YAML::Value << YAML::Flow
      << YAML::BeginSeq;
    for (int i = 0; i < 9; ++i) y << K.at<double>(i / 3, i % 3);
    y << YAML::EndSeq;
    y << YAML::Key << "distortion_model" << YAML::Value << "plumb_bob"
      << YAML::Key << "dist_coeffs" << YAML::Value << YAML::Flow
      << YAML::BeginSeq;
    for (int i = 0; i < int(D.total()); ++i) y << D.ptr<double>()[i];
    y << YAML::EndSeq;
    y << YAML::Key << "frame_id" << YAML::Value << "camera_optical_frame";
    y << YAML::Key << "calibration_rms_px" << YAML::Value << rms;
    y << YAML::Key << "calibration_views" << YAML::Value << observations.size()
      << YAML::EndMap;
    if (std::filesystem::exists(output))
      throw std::runtime_error(
          "Output already exists; choose a new --output file");
    std::ofstream f(output);
    if (!f) throw std::runtime_error("Cannot write calibration output");
    f << y.c_str() << '\n';
    f.close();
    std::cout << "Saved " << output << "; views=" << observations.size()
              << "; RMS=" << rms
              << "px. Check held-out views and a known physical distance.\n";
    return 0;
  } catch (const std::exception& e) {
    std::cerr << "logo_calibrate: " << e.what() << '\n';
    return 1;
  }
}
