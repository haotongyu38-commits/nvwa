// 推理后端基准/自检工具：同一个模型分别在 TensorRT-CUDA、OpenCV-CPU、ORT 上跑，
// 打印**每个后端是否真的生效**、每帧耗时、检测框。
//
// 为什么要这个工具：只跑一帧看图"有框"是没法判断"有没有用上 GPU"的 ——
// 静默回落成 CPU 时结果完全一样，只是慢 10 倍。这里对每个后端都打印实际 backend 名称，
// GPU 请求失败时直接报错退出（不伪装成功）。
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include "nvwa_tr_servo/logo_detector.hpp"

namespace
{
int run_backend(
  const std::string & model, const cv::Mat & image, const char * backend, const char * device,
  int iterations)
{
  nvwa::servo::LogoDetector::Config config;
  config.model_path = model;
  config.class_names = {"MEIC_logo"};
  config.backend = backend;
  config.device = device;

  nvwa::servo::LogoDetector detector;
  std::string error;
  if (!detector.load(config, error)) {
    std::printf("  %-22s 不可用：%s\n", (std::string(backend) + "/" + device).c_str(), error.c_str());
    return 1;
  }

  // 预热 3 帧：GPU 首次调用包含显存分配与 kernel 编译，不能计入平均
  double best = 1e9;
  double total = 0.0;
  std::vector<nvwa::servo::Detection> detections;
  for (int index = 0; index < iterations + 3; ++index) {
    detections = detector.detect(image);
    const double ms = detector.last_inference_ms();
    if (index >= 3) {
      total += ms;
      best = std::min(best, ms);
    }
  }
  const double average = total / static_cast<double>(iterations);
  std::printf(
    "  %-22s 生效后端=%-16s 平均 %6.2f ms/帧  最快 %6.2f ms  检出 %zu 个\n",
    (std::string(backend) + "/" + device).c_str(),
    nvwa::servo::to_string(detector.backend()).c_str(), average, best, detections.size());
  for (const auto & detection : detections) {
    std::printf(
      "      框: score=%.4f [%.1f, %.1f, %.1f, %.1f]\n", detection.score,
      detection.box.x1, detection.box.y1, detection.box.x2, detection.box.y2);
  }
  if (!detector.last_error().empty()) {
    std::printf("      last_error: %s\n", detector.last_error().c_str());
  }
  return 0;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string model;
  std::string image_path;
  int iterations = 20;
  for (int index = 1; index < argc; ++index) {
    if (std::strcmp(argv[index], "--model") == 0 && index + 1 < argc) {
      model = argv[++index];
    } else if (std::strcmp(argv[index], "--image") == 0 && index + 1 < argc) {
      image_path = argv[++index];
    } else if (std::strcmp(argv[index], "--iterations") == 0 && index + 1 < argc) {
      iterations = std::atoi(argv[++index]);
    } else {
      std::printf("用法：%s --model <onnx> [--image <jpg>] [--iterations N]\n", argv[0]);
      return 2;
    }
  }
  if (model.empty()) {
    std::printf("必须给 --model\n");
    return 2;
  }

  cv::Mat image;
  if (!image_path.empty()) {
    image = cv::imread(image_path);
    if (image.empty()) {
      std::printf("读不到图像：%s\n", image_path.c_str());
      return 2;
    }
  } else {
    // 没有真实图时用随机噪声：只测耗时，检测结果无意义
    cv::Mat noise(480, 640, CV_8UC3);
    cv::randu(noise, cv::Scalar::all(0), cv::Scalar::all(255));
    image = noise;
  }

  std::printf("OpenCV %s（CUDA dnn 后端：%s）\n", nvwa::servo::LogoDetector::opencv_version().c_str(),
              nvwa::servo::LogoDetector::opencv_has_cuda_dnn() ? "有" : "没有");
  std::printf("ONNX Runtime 后端已编入：%s\n\n",
              nvwa::servo::LogoDetector::ort_compiled_in() ? "是" : "否");
  std::printf("TensorRT CUDA 后端已编入：%s\n\n",
              nvwa::servo::LogoDetector::tensorrt_compiled_in() ? "是" : "否");

  int failures = 0;
  if (nvwa::servo::LogoDetector::tensorrt_compiled_in()) {
    failures += run_backend(model, image, "tensorrt", "gpu", iterations);
  } else {
    std::printf("  TensorRT CUDA 后端未编入：跳过 tensorrt/gpu\n");
  }
  failures += run_backend(model, image, "opencv", "cpu", iterations);
  // ORT 是可选的 GPU 加速层。默认 ROS 构建刻意不链接 conda，因而没编入 ORT 时
  // OpenCV 结果应是唯一的必跑项；把不存在的可选后端算成失败会让健康的系统误报红。
  if (nvwa::servo::LogoDetector::ort_compiled_in()) {
    failures += run_backend(model, image, "ort", "cpu", iterations);
    failures += run_backend(model, image, "ort", "gpu", iterations);
  } else {
    std::printf("  ORT 后端未编入：跳过 ort/cpu 与 ort/gpu（这是默认的 conda 隔离构建）\n");
  }
  return failures == 0 ? 0 : 1;
}
