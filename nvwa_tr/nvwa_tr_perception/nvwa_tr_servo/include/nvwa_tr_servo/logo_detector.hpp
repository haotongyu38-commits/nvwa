// 推理后端抽象：TensorRT（CUDA）、OpenCV DNN（CPU）与 ONNX Runtime（可选）。
//
// 为什么要两个后端
// ----------------
// 1. **OpenCV DNN** 是默认路径：只依赖系统 OpenCV，零额外依赖，CPU 4 线程约 42 ms/帧。
//    它的限制是**编译期**的：/usr/local 的 OpenCV 4.10 没有编 CUDA，dnn 只暴露
//    BACKEND_OPENCV，用不了 GPU（`opencv_has_cuda_dnn()` 会如实回答"否"）。
// 2. **TensorRT** 是部署时的默认 GPU 路径：只链接系统 CUDA/TensorRT，首次将 ONNX
//    编译为与 GPU 绑定的 FP16 引擎并缓存，之后每帧直接执行引擎。它不依赖 Conda，
//    因而不会把训练环境的 Python / cuDNN / ONNX Runtime 带入 ROS 进程。
// 3. **ONNX Runtime** 保留为可选兼容后端，但不再是推荐部署路径。
//
// 后端是**运行期**选择（`model.backend` + `model.device`），但 ONNX Runtime 路径要求
// 构建时能找到它的头文件与库（CMake 选项 `MEIC_SERVO_ORT=ON`），否则该选项不可用，
// 并在加载时报出确切原因（而不是悄悄退回 CPU）。
//
// 换后端不影响：图像尺寸/letterbox、像素差定义、PID、串口协议 —— 换的只是"谁在算"。
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "nvwa_tr_servo/geometry.hpp"
#include "nvwa_tr_servo/pose_decode.hpp"
#include "nvwa_tr_servo/yolo_postproc.hpp"

namespace nvwa::servo
{
enum class BackendKind
{
  kNone = 0,
  kOpenCvCpu = 1,
  kOrtCpu = 2,
  kOrtCuda = 3,
  kTensorRtCuda = 4,
};

std::string to_string(BackendKind kind);

class LogoDetector
{
public:
  struct Config
  {
    std::string model_path;
    int input_size = 640;
    PostprocConfig postproc;
    std::vector<std::string> class_names;
    int num_threads = 0;
    std::string backend{"auto"};
    std::string device{"gpu"};
    int cuda_device_id = 0;
    std::string engine_path;
    std::string engine_cache_dir;
  };

  LogoDetector();
  ~LogoDetector();
  LogoDetector(const LogoDetector &) = delete;
  LogoDetector & operator=(const LogoDetector &) = delete;

  bool load(const Config & config, std::string & error);

  bool ready() const;
  const Config & config() const { return config_; }
  std::string class_name(int class_id) const;

  std::vector<Detection> detect(const cv::Mat & bgr);

  std::vector<PoseDetection> detect_pose(const cv::Mat & bgr, const PoseDecodeConfig & config);
  const PoseDecodeStats & last_pose_stats() const { return last_pose_stats_; }

  const Letterbox & last_letterbox() const { return last_letterbox_; }
  double last_inference_ms() const { return last_inference_ms_; }
  const std::string & last_error() const { return last_error_; }
  const DecodeStats & last_stats() const { return last_stats_; }

  BackendKind backend() const;
  static bool ort_compiled_in();
  static bool tensorrt_compiled_in();
  static std::string opencv_version();
  static bool opencv_has_cuda_dnn();

private:
  bool load_tensorrt(const Config & config, std::string & error);

  struct RawOutput
  {
    const float * data = nullptr;
    int rows = 0;
    int cols = 0;
    bool valid() const { return data != nullptr && rows > 0 && cols > 0; }
  };
  bool forward_raw(const cv::Mat & bgr, RawOutput & raw, std::string & error);
  struct Impl;
  std::unique_ptr<Impl> impl_;
  Config config_;
  Letterbox last_letterbox_;
  double last_inference_ms_ = 0.0;
  std::string last_error_;
  DecodeStats last_stats_;
  PoseDecodeStats last_pose_stats_;
};
}  // namespace nvwa::servo
