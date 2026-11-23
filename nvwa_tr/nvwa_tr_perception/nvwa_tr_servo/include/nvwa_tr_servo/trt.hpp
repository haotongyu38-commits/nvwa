// TensorRT 推理封装（对齐你现有工程里的 TRT / TRTInstance 用法）。
//
// 设计要点（与"能跑就行"的写法相比，这里每一条都是踩过的坑）
// ------------------------------------------------------------
// 1. **引擎与推理分离**：`TRT::buildEngine()` 只在**离线**跑一次，把 ONNX 编译成
//    `.engine`；运行时 `TRT::init(engine_path)` 只做反序列化（毫秒级）。
//    理由：TensorRT 编译一个 YOLO11n 引擎要几十秒，而且引擎与 **GPU 架构 / 驱动 /
//    TRT 版本**绑定 —— 绝不能在 ROS 节点启动时现编。
// 2. **TRTInstance 独立 context/stream/显存**：`IExecutionContext` 不是线程安全的。
//    要给多个回调/线程用，就每个线程一个 instance，共享同一个 `ICudaEngine`
//    （engine 是只读的，可以共享）。
// 3. **I/O 用 FP32 契约**：我们的 ONNX 统一转成 FP32 I/O（`env/convert_onnx_fp32.py`），
//    引擎内部仍用 FP16 Tensor Core（builder 开 kFP16）。好处是 CUDA 侧只做纯 memcpy，
//    并且同一帧在 OpenCV/ORT/TRT 三个后端上给出**逐像素相同**的框（实测 score 与坐标
//    完全一致，见 docs/inference_gpu.md）。
// 4. **预处理必须向量化**：逐像素 `at<Vec3b>` 的三重循环在 640×640 上要 5–10 ms，
//    会把 GPU 省下来的 30 ms 又吃回去。这里用 split + convertTo 做平面拷贝。
// 5. **框保持浮点**：像素差要参与闭环，NMS 内部用整数 Rect，但**输出始终是浮点框**，
//    整数截断会系统性偏 0.5 px。
// 6. **所有 CUDA/TRT 调用检查返回值**并给可读错误（`cudaGetErrorString` / TRT logger），
//    不允许"静默产出空结果"。
#pragma once

#include <memory>
#include <string>
#include <vector>

#include <NvInfer.h>
#include <cuda_runtime.h>
#include <opencv2/core.hpp>

#include "nvwa_tr_servo/geometry.hpp"
#include "nvwa_tr_servo/yolo_postproc.hpp"

namespace nvwa::servo
{
struct TrtDetection
{
  double x1 = 0.0;
  double y1 = 0.0;
  double x2 = 0.0;
  double y2 = 0.0;
  float score = 0.0F;
  int class_id = 0;
};

class TrtLogger : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * message) noexcept override;

  const std::string & last_message() const { return last_message_; }
  void clear() { last_message_.clear(); }

private:
  std::string last_message_;
};

struct TrtBuildOptions
{
  bool enable_fp16 = true;
  std::size_t workspace_bytes = 1ULL << 30;
  int input_width = 640;
  int input_height = 640;
};

class TRT
{
public:
  TRT() = default;
  ~TRT();

  TRT(const TRT &) = delete;
  TRT & operator=(const TRT &) = delete;

  bool build_engine(
    const std::string & onnx_path, const std::string & engine_path,
    const TrtBuildOptions & options, std::string & error);

  bool init(const std::string & engine_path, std::string & error);

  bool ready() const { return engine_ != nullptr; }

  int input_width() const { return input_width_; }
  int input_height() const { return input_height_; }
  int num_anchors() const { return num_anchors_; }
  int num_attributes() const { return num_attributes_; }
  const std::string & input_name() const { return input_name_; }
  const std::string & output_name() const { return output_name_; }

  std::shared_ptr<class TRTInstance> create_instance(std::string & error);

  const nvinfer1::ICudaEngine * engine() const { return engine_.get(); }
  TrtLogger & logger() { return logger_; }

  static std::string engine_fingerprint();
  static std::string default_engine_path(const std::string & onnx_path, const std::string & fingerprint);

private:
  TrtLogger logger_;
  std::shared_ptr<nvinfer1::ICudaEngine> engine_;
  std::string input_name_;
  std::string output_name_;
  int input_width_ = 0;
  int input_height_ = 0;
  int num_anchors_ = 0;
  int num_attributes_ = 0;

  friend class TRTInstance;
};

class TRTInstance
{
public:
  ~TRTInstance();
  TRTInstance(const TRTInstance &) = delete;
  TRTInstance & operator=(const TRTInstance &) = delete;

  bool detect(
    const cv::Mat & bgr, const PostprocConfig & config, std::vector<TrtDetection> & out,
    std::string & error);

  bool forward_raw(
    const cv::Mat & bgr, cv::Mat & out, Letterbox & box, std::string & error);

  double last_inference_ms() const { return last_inference_ms_; }

private:
  TRTInstance() = default;
  bool init(const std::shared_ptr<nvinfer1::ICudaEngine> & engine, std::string & error);
  void release();

  std::shared_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  cudaStream_t stream_ = nullptr;
  void * device_input_ = nullptr;
  void * device_output_ = nullptr;
  std::vector<float> host_input_;
  std::vector<float> host_output_;
  std::size_t input_elements_ = 0;
  std::size_t output_elements_ = 0;
  int input_width_ = 0;
  int input_height_ = 0;
  int num_anchors_ = 0;
  int num_attributes_ = 0;
  std::string input_name_;
  std::string output_name_;
  double last_inference_ms_ = 0.0;

  friend class TRT;
};
}  // namespace nvwa::servo
