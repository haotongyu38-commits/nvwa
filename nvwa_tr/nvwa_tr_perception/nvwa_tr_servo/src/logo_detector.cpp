#include "nvwa_tr_servo/logo_detector.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cstring>
#include <fstream>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <utility>

#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#ifdef MEIC_SERVO_HAVE_ORT
// ONNX Runtime 的 C++ API。注意运行时版本可能与头文件版本不同（本机头 1.24 / 运行时 1.23），
// 因此这里**只用 1.x 一直稳定的那部分接口**：Env / SessionOptions / Session / Value / Run。
#include <onnxruntime_cxx_api.h>
#endif

#ifdef MEIC_SERVO_HAVE_TENSORRT
#include <NvInfer.h>
#include <NvOnnxParser.h>

#include "nvwa_tr_servo/trt.hpp"
#include <cuda_runtime_api.h>
#endif

namespace nvwa::servo
{
#ifdef MEIC_SERVO_HAVE_TENSORRT
namespace
{
class TensorRtLogger final : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * message) noexcept override
  {
    if (severity <= Severity::kWARNING && message != nullptr) {
      last_message_ = message;
    }
  }

  const std::string & last_message() const { return last_message_; }

private:
  std::string last_message_;
};

std::string cuda_error(cudaError_t status)
{
  const char * message = cudaGetErrorString(status);
  return message != nullptr ? std::string(message) : "未知 CUDA 错误";
}

size_t dimensions_volume(const nvinfer1::Dims & dims)
{
  size_t volume = 1;
  for (int index = 0; index < dims.nbDims; ++index) {
    if (dims.d[index] <= 0) {
      return 0;
    }
    volume *= static_cast<size_t>(dims.d[index]);
  }
  return volume;
}

std::string default_engine_cache_path(const LogoDetector::Config & config)
{
  namespace fs = std::filesystem;
  fs::path directory;
  if (!config.engine_cache_dir.empty()) {
    directory = config.engine_cache_dir;
  } else if (const char * xdg_cache = std::getenv("XDG_CACHE_HOME");
    xdg_cache != nullptr && xdg_cache[0] != '\0')
  {
    directory = fs::path(xdg_cache) / "nvwa_tr_servo";
  } else if (const char * home = std::getenv("HOME"); home != nullptr && home[0] != '\0') {
    directory = fs::path(home) / ".cache" / "nvwa_tr_servo";
  } else {
    // systemd 服务可能没有 HOME；此时仍不去写 ROS install/源码树。
    directory = fs::temp_directory_path() / "nvwa_tr_servo";
  }

  std::error_code filesystem_error;
  fs::create_directories(directory, filesystem_error);
  if (filesystem_error) {
    return std::string();
  }

  fs::path model(config.model_path);
  std::string fingerprint = model.filename().string();
  const uintmax_t size = fs::file_size(model, filesystem_error);
  if (!filesystem_error) {
    fingerprint += "_" + std::to_string(size);
  }
  filesystem_error.clear();
  const auto modified = fs::last_write_time(model, filesystem_error);
  if (!filesystem_error) {
    fingerprint += "_" + std::to_string(modified.time_since_epoch().count());
  }
  // 文件名来自本地配置；替换路径/时间中会出现的非安全字符，避免意外创建子目录。
  for (char & character : fingerprint) {
    if (!(std::isalnum(static_cast<unsigned char>(character)) || character == '-' || character == '_')) {
      character = '_';
    }
  }
  return (directory / (fingerprint + "_trt" + std::to_string(NV_TENSORRT_MAJOR) +
    "_gpu" + std::to_string(config.cuda_device_id) + ".engine")).string();
}
}  // namespace
#endif

std::string to_string(BackendKind kind)
{
  switch (kind) {
    case BackendKind::kOpenCvCpu: return "opencv-cpu";
    case BackendKind::kOrtCpu: return "onnxruntime-cpu";
    case BackendKind::kOrtCuda: return "onnxruntime-cuda";
    case BackendKind::kTensorRtCuda: return "tensorrt-cuda";
    case BackendKind::kNone: break;
  }
  return "none";
}

struct LogoDetector::Impl
{
  BackendKind backend = BackendKind::kNone;
  // ---- OpenCV DNN ----
  cv::dnn::Net net;
  std::vector<float> blob;
  // ---- 原始输出（Pose 解码需要自己解，不能只拿 decode 后的框）----
  // forward() 返回的 Mat 可能复用内部缓冲，所以留一个成员持有；ORT 的输出张量
  // 归 Ort::Value 所有，必须复制出来。
  cv::Mat raw_mat;
  std::vector<float> raw_flat;
  // ---- ONNX Runtime ----
#ifdef MEIC_SERVO_HAVE_ORT
  std::unique_ptr<Ort::Env> env;
  std::unique_ptr<Ort::Session> session;
  std::vector<std::string> input_names;
  std::vector<std::string> output_names;
  std::vector<const char *> input_name_ptrs;
  std::vector<const char *> output_name_ptrs;
  std::vector<int64_t> input_shape;
  std::vector<std::string> active_providers;
#endif
  // ---- TensorRT + CUDA ----
#ifdef MEIC_SERVO_HAVE_TENSORRT
  TensorRtLogger trt_logger;
  std::unique_ptr<nvinfer1::IRuntime> trt_runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> trt_engine;
  std::unique_ptr<nvinfer1::IExecutionContext> trt_context;
  // TensorRT：引擎持有者 + 每线程一个推理实例（见 trt.hpp 的设计说明）
  std::unique_ptr<TRT> trt;
  std::shared_ptr<TRTInstance> trt_instance;
  cudaStream_t trt_stream = nullptr;
  void * trt_input = nullptr;
  void * trt_output = nullptr;
  size_t trt_input_elements = 0;
  size_t trt_output_elements = 0;
  int trt_output_dim1 = 0;
  int trt_output_dim2 = 0;
  int trt_cuda_device_id = 0;
  std::string trt_input_name;
  std::string trt_output_name;
  std::vector<float> trt_output_host;

  ~Impl()
  {
    // cudaFree/cudaStreamDestroy 需要对应设备是当前设备；析构不得抛异常。
    (void)cudaSetDevice(trt_cuda_device_id);
    if (trt_input != nullptr) {
      (void)cudaFree(trt_input);
    }
    if (trt_output != nullptr) {
      (void)cudaFree(trt_output);
    }
    if (trt_stream != nullptr) {
      (void)cudaStreamDestroy(trt_stream);
    }
  }
#endif
};

LogoDetector::LogoDetector()
: impl_(std::make_unique<Impl>())
{
}

LogoDetector::~LogoDetector() = default;

std::string LogoDetector::opencv_version()
{
  return CV_VERSION;
}

bool LogoDetector::opencv_has_cuda_dnn()
{
  // OpenCV 4.10 起 getAvailableBackends() 会列出实际可用的 (backend, target) 组合。
  // 只有找到了 DNN_BACKEND_CUDA 才说明这份 OpenCV 编了 CUDA 版 dnn。
  for (const auto & entry : cv::dnn::getAvailableBackends()) {
    if (entry.first == cv::dnn::DNN_BACKEND_CUDA) {
      return true;
    }
  }
  return false;
}

bool LogoDetector::ort_compiled_in()
{
#ifdef MEIC_SERVO_HAVE_ORT
  return true;
#else
  return false;
#endif
}

bool LogoDetector::tensorrt_compiled_in()
{
#ifdef MEIC_SERVO_HAVE_TENSORRT
  return true;
#else
  return false;
#endif
}

bool LogoDetector::ready() const
{
  return impl_ != nullptr && impl_->backend != BackendKind::kNone;
}

BackendKind LogoDetector::backend() const
{
  return impl_ != nullptr ? impl_->backend : BackendKind::kNone;
}

std::string LogoDetector::class_name(int class_id) const
{
  if (class_id >= 0 && static_cast<size_t>(class_id) < config_.class_names.size()) {
    return config_.class_names[static_cast<size_t>(class_id)];
  }
  return "class_" + std::to_string(class_id);
}

namespace
{
void build_blob(
  const cv::Mat & bgr, const Letterbox & box, int side, std::vector<float> & blob)
{
  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(box.resized_w(), box.resized_h()), 0.0, 0.0, cv::INTER_LINEAR);
  // 补边用 114（Ultralytics 默认灰），与训练时一致；用 0 会让边缘附近的检测掉分
  cv::Mat canvas(side, side, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(canvas(cv::Rect(
    static_cast<int>(box.pad_x), static_cast<int>(box.pad_y), box.resized_w(), box.resized_h())));
  cv::Mat rgb;
  cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);

  const int plane = side * side;
  const float scale = 1.0F / 255.0F;
  blob.resize(static_cast<size_t>(3 * plane));
  for (int row = 0; row < side; ++row) {
    const uint8_t * line = rgb.ptr<uint8_t>(row);
    const int base = row * side;
    for (int col = 0; col < side; ++col) {
      const int index = base + col;
      blob[static_cast<size_t>(index)] = line[col * 3 + 0] * scale;
      blob[static_cast<size_t>(plane + index)] = line[col * 3 + 1] * scale;
      blob[static_cast<size_t>(2 * plane + index)] = line[col * 3 + 2] * scale;
    }
  }
}
}  // namespace

bool LogoDetector::load_tensorrt(const Config & config, std::string & error)
{
#ifndef MEIC_SERVO_HAVE_TENSORRT
  (void)config;
  error = "本构建没有系统 TensorRT CUDA 后端（CMake 未找到 TensorRT/CUDA）";
  return false;
#else
  if (config.device != "gpu") {
    error = "TensorRT 只支持 GPU；请设置 model.device=gpu";
    return false;
  }
  // 引擎 = 编译产物（与 GPU/驱动/TRT 版本绑定），启动时只做反序列化。
  // 没有缓存时用离线工具生成：
  //   ros2 run nvwa_tr_servo logo_build_engine --onnx models/logo_yolo_fp32.onnx
  const std::string engine_path = config.engine_path.empty() ?
    TRT::default_engine_path(config.model_path, TRT::engine_fingerprint()) : config.engine_path;
  if (!std::ifstream(engine_path).good()) {
    error = "找不到 TensorRT 引擎：" + engine_path +
      "。请先运行：ros2 run nvwa_tr_servo logo_build_engine --onnx " + config.model_path;
    return false;
  }
  impl_->trt = std::make_unique<TRT>();
  if (!impl_->trt->init(engine_path, error)) {
    impl_->trt.reset();
    return false;
  }
  impl_->trt_instance = impl_->trt->create_instance(error);
  if (impl_->trt_instance == nullptr) {
    impl_->trt.reset();
    return false;
  }
  config_.input_size = impl_->trt->input_width();
  impl_->backend = BackendKind::kTensorRtCuda;
  error.clear();
  return true;
#endif
}
bool LogoDetector::load(const Config & config, std::string & error)
{
  config_ = config;
  // 允许同一对象换模型/后端重载；先销毁旧 CUDA/ORT/OpenCV 状态，防止资源交叉使用。
  impl_ = std::make_unique<Impl>();
  impl_->backend = BackendKind::kNone;
  last_error_.clear();
  if (config.model_path.empty()) {
    error = "未配置 model_path（config/servo.yaml 的 model.path，或包内 models/logo_yolo.onnx）";
    return false;
  }

  const bool want_gpu = (config.device == "gpu");

  const bool want_tensorrt = (config.backend == "tensorrt") ||
    (config.backend == "auto" && want_gpu);
  if (want_tensorrt) {
    std::string tensorrt_error;
    if (load_tensorrt(config, tensorrt_error)) {
      error.clear();
      return true;
    }
    last_error_ = tensorrt_error;
    if (config.backend == "tensorrt") {
      error = last_error_;
      return false;
    }
  }

#ifdef MEIC_SERVO_HAVE_ORT
  const bool want_ort = (config.backend == "ort") ||
    (config.backend == "auto" && ort_compiled_in());
  if (want_ort) {
    try {
      Ort::SessionOptions options;
      options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_ALL);
      if (want_gpu) {
        // CUDA provider。用 C 接口的那个函数：它在 1.x 全系列都存在，
        // 而 C++ 的 AppendExecutionProvider_CUDA 在不同小版本里被改名/弃用过。
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wdeprecated-declarations"
        OrtSessionOptionsAppendExecutionProvider_CUDA(options, config.cuda_device_id);
#pragma GCC diagnostic pop
      }
      impl_->env = std::make_unique<Ort::Env>(ORT_LOGGING_LEVEL_WARNING, "nvwa_tr_servo");
      impl_->session = std::make_unique<Ort::Session>(
        *impl_->env, config.model_path.c_str(), options);

      Ort::AllocatorWithDefaultOptions allocator;
      const size_t input_count = impl_->session->GetInputCount();
      if (input_count != 1) {
        error = "模型输入数量不是 1（实际 " + std::to_string(input_count) + "）";
        impl_->session.reset();
        return false;
      }
      impl_->input_names.clear();
      impl_->output_names.clear();
      impl_->input_name_ptrs.clear();
      impl_->output_name_ptrs.clear();
      for (size_t index = 0; index < input_count; ++index) {
        auto name = impl_->session->GetInputNameAllocated(index, allocator);
        impl_->input_names.emplace_back(name.get());
      }
      for (size_t index = 0; index < impl_->session->GetOutputCount(); ++index) {
        auto name = impl_->session->GetOutputNameAllocated(index, allocator);
        impl_->output_names.emplace_back(name.get());
      }
      for (auto & name : impl_->input_names) {
        impl_->input_name_ptrs.push_back(name.c_str());
      }
      for (auto & name : impl_->output_names) {
        impl_->output_name_ptrs.push_back(name.c_str());
      }

      // 实际生效的 provider 检测。
      // C++ API 在 1.23 没有"查询 session 实际 provider 列表"的稳定接口，
      // 所以这里用一个**可证伪的探针**：先要 CUDA，再跑一次 1×3×8×8 的空推理。
      // 若 CUDA provider 实际没挂上（缺 cuDNN 等），这次探针会抛异常/失败，
      // 我们就如实降级为 kOrtCpu 并把原因写进 error —— 不允许"以为在用 GPU"。
      impl_->active_providers = want_gpu ? std::vector<std::string>{"CUDAExecutionProvider"}
                                         : std::vector<std::string>{"CPUExecutionProvider"};
      impl_->backend = want_gpu ? BackendKind::kOrtCuda : BackendKind::kOrtCpu;

      const std::vector<int64_t> shape =
        impl_->session->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
      const int side = (shape.size() == 4 && shape[2] > 0) ?
        static_cast<int>(shape[2]) : config.input_size;
      config_.input_size = side;
      impl_->input_shape = {1, (shape.size() == 4 && shape[1] > 0) ? shape[1] : 3, side, side};

      if (want_gpu) {
        // 探针：真跑一次。CUDA provider 缺运行库时会在 Run() 处失败，
        // 这时如实报错（而不是悄悄用 CPU 跑却对外声称在用 GPU）。
        std::vector<float> probe(static_cast<size_t>(3 * 8 * 8), 0.0F);
        std::vector<int64_t> probe_shape{1, 3, 8, 8};
        try {
          Ort::MemoryInfo memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
          Ort::Value input = Ort::Value::CreateTensor<float>(
            memory, probe.data(), probe.size(), probe_shape.data(), probe_shape.size());
          impl_->session->Run(
            Ort::RunOptions{nullptr}, impl_->input_name_ptrs.data(), &input, 1,
            impl_->output_name_ptrs.data(), impl_->output_name_ptrs.size());
        } catch (const std::exception & probe_error) {
          error = std::string("CUDAExecutionProvider 不可用（GPU 探针失败）：") + probe_error.what() +
            "。常见原因：cuDNN 9 / CUDA 12 运行库不在 LD_LIBRARY_PATH，见 docs/inference_gpu.md";
          last_error_ = error;
          impl_->session.reset();
          impl_->backend = BackendKind::kNone;
          return false;
        }
      }
      error.clear();
      return true;
    } catch (const std::exception & exception) {
      // 强制 ort 或 auto 下 ORT 失败：记录原因，auto 继续尝试 OpenCV
      last_error_ = std::string("ONNX Runtime 加载失败：") + exception.what();
      impl_->session.reset();
      impl_->backend = BackendKind::kNone;
      if (config.backend == "ort") {
        error = last_error_;
        return false;
      }
    }
  }
#else
  if (config.backend == "ort") {
    error =
      "本构建没有 ONNX Runtime 后端（CMake 未开 MEIC_SERVO_ORT）。"
      "用 env/build_with_gpu.sh 重新构建，见 docs/inference_gpu.md";
    return false;
  }
  if (want_gpu) {
    last_error_ =
      "请求了 GPU，但本构建只有 OpenCV DNN（CPU）。"
      "OpenCV 4.10 未编 CUDA，且 ONNX Runtime 后端未编入；见 docs/inference_gpu.md";
  }
#endif

  // ---- 回退：OpenCV DNN（CPU）----
  if (config.num_threads > 0) {
    cv::setNumThreads(config.num_threads);
  }
  try {
    impl_->net = cv::dnn::readNetFromONNX(config.model_path);
    impl_->net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
    impl_->net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
  } catch (const cv::Exception & exception) {
    error = std::string("加载 ONNX 失败（OpenCV ") + CV_VERSION + "）：" + exception.what();
    if (!last_error_.empty()) {
      error += "；" + last_error_;
    }
    return false;
  }
  impl_->backend = BackendKind::kOpenCvCpu;
  error.clear();
  return true;
}

bool LogoDetector::forward_raw(const cv::Mat & bgr, RawOutput & raw, std::string & error)
{
  raw = RawOutput{};
  error.clear();
  if (!ready() || bgr.empty() || bgr.channels() != 3) {
    error = "模型未就绪或图像通道数不是 3";
    return false;
  }
  const int side = config_.input_size;

  // TensorRT：委托给 TRTInstance::forward_raw —— 它按引擎自己的 I/O 完成
  // resize/补边/NCHW/前向/回搬，这里只把张量交出去。
  // 注意：不能走下面的 build_blob，否则同一帧会被预处理两次。
  if (impl_->backend == BackendKind::kTensorRtCuda) {
    if (!impl_->trt_instance) {
      error = "TensorRT 实例未创建";
      return false;
    }
    cv::Mat out;
    Letterbox box;
    if (!impl_->trt_instance->forward_raw(bgr, out, box, error)) {
      return false;
    }
    last_letterbox_ = box;
    impl_->raw_mat = out;                   // [1, rows, cols] CV_32F
    if (impl_->raw_mat.dims != 3 || impl_->raw_mat.type() != CV_32F) {
      error = "TensorRT 输出不是 3 维 CV_32F 张量";
      return false;
    }
    raw.data = impl_->raw_mat.ptr<float>(0);
    raw.rows = static_cast<int>(impl_->raw_mat.size[1]);
    raw.cols = static_cast<int>(impl_->raw_mat.size[2]);
    if (!raw.valid()) {
      error = "输出张量为空";
      return false;
    }
    return true;
  }

  last_letterbox_ = make_letterbox(bgr.cols, bgr.rows, side, side);
  build_blob(bgr, last_letterbox_, side, impl_->blob);

  if (impl_->backend == BackendKind::kOpenCvCpu) {
    int sizes[4] = {1, 3, side, side};
    cv::Mat input(4, sizes, CV_32F, impl_->blob.data());
    impl_->net.setInput(input);
    impl_->raw_mat = impl_->net.forward();
    if (impl_->raw_mat.dims != 3 || impl_->raw_mat.type() != CV_32F) {
      error = "OpenCV 输出不是 3 维 CV_32F 张量";
      return false;
    }
    raw.data = impl_->raw_mat.ptr<float>(0);
    raw.rows = static_cast<int>(impl_->raw_mat.size[1]);
    raw.cols = static_cast<int>(impl_->raw_mat.size[2]);
    if (!raw.valid()) {
      error = "输出张量为空";
      return false;
    }
    return true;
  }

#ifdef MEIC_SERVO_HAVE_ORT
  if (impl_->session != nullptr) {
    Ort::MemoryInfo memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    Ort::Value input = Ort::Value::CreateTensor<float>(
      memory, impl_->blob.data(), impl_->blob.size(),
      impl_->input_shape.data(), impl_->input_shape.size());
    auto outputs = impl_->session->Run(
      Ort::RunOptions{nullptr}, impl_->input_name_ptrs.data(), &input, 1,
      impl_->output_name_ptrs.data(), impl_->output_name_ptrs.size());
    if (outputs.empty() || !outputs[0].IsTensor()) {
      error = "ONNX Runtime 没有返回张量输出";
      return false;
    }
    const auto info = outputs[0].GetTensorTypeAndShapeInfo();
    const std::vector<int64_t> shape = info.GetShape();
    if (shape.size() != 3) {
      error = "ONNX 输出维度不是 3（实际 " + std::to_string(shape.size()) + "）";
      return false;
    }
    // FP16 模型：CUDA EP 下输出可能是 float16。统一转 float 再解码，避免
    // "同一个模型在 CPU/GPU 下解码结果不同"。同时输出张量随 outputs 析构，
    // 必须复制到成员里。
    size_t count = 1;
    for (const int64_t dim : shape) {
      count *= static_cast<size_t>(dim);
    }
    impl_->raw_flat.resize(count);
    if (info.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
      const float * source = outputs[0].GetTensorData<float>();
      std::copy(source, source + count, impl_->raw_flat.begin());
    } else if (info.GetElementType() == ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT16) {
      const Ort::Float16_t * half = outputs[0].GetTensorData<Ort::Float16_t>();
      for (size_t index = 0; index < count; ++index) {
        impl_->raw_flat[index] = static_cast<float>(half[index]);
      }
    } else {
      error = "ONNX 输出元素类型既不是 float32 也不是 float16";
      return false;
    }
    raw.data = impl_->raw_flat.data();
    raw.rows = static_cast<int>(shape[1]);
    raw.cols = static_cast<int>(shape[2]);
    if (!raw.valid()) {
      error = "输出张量为空";
      return false;
    }
    return true;
  }
#endif

  error = "当前后端不提供原始输出：pose 解码需要 opencv / ort / tensorrt 之一";
  return false;
}

std::vector<Detection> LogoDetector::detect(const cv::Mat & bgr)
{
  std::vector<Detection> detections;
  if (!ready() || bgr.empty() || bgr.channels() != 3) {
    return detections;
  }

  // 一帧失败不应永久污染后续健康帧；本帧若再出错会重新写入具体原因。
  last_error_.clear();

  const auto begin = std::chrono::steady_clock::now();
  const int side = config_.input_size;

  // 期望属性数 = 4(+1) + 类别数。数量对不上说明"部署的模型与配置不是一对"，
  // 这种错会安静地出结果（把别的类当 logo），必须在解码前挡住。
  const int expected_attributes =
    (config_.postproc.has_objectness ? 5 : 4) + static_cast<int>(config_.class_names.size());

  try {
#ifdef MEIC_SERVO_HAVE_TENSORRT
    if (impl_->backend == BackendKind::kTensorRtCuda && impl_->trt_instance != nullptr) {
      // 委托给 TRTInstance：它按引擎 I/O 自己完成 resize/补边/NCHW/前向/解码，
      // 返回**浮点**原图框（像素差要用浮点，不能截断成整数）。
      last_letterbox_ = make_letterbox(bgr.cols, bgr.rows, side, side);
      std::vector<TrtDetection> trt_detections;
      std::string trt_error;
      if (impl_->trt_instance->detect(bgr, config_.postproc, trt_detections, trt_error)) {
        detections.reserve(trt_detections.size());
        for (const TrtDetection & item : trt_detections) {
          Detection detection;
          detection.class_id = item.class_id;
          detection.score = item.score;
          detection.box.x1 = item.x1;
          detection.box.y1 = item.y1;
          detection.box.x2 = item.x2;
          detection.box.y2 = item.y2;
          detections.push_back(detection);
        }
        last_stats_.kept = static_cast<int>(detections.size());
      } else {
        last_error_ = trt_error;
      }
    } else
#endif
    {
      RawOutput raw;
      std::string raw_error;
      if (forward_raw(bgr, raw, raw_error)) {
        const int attributes = std::min(raw.rows, raw.cols);
        if (attributes == expected_attributes) {
          detections = decode_yolo(
            raw.data, raw.rows, raw.cols, config_.postproc, last_letterbox_, &last_stats_);
        } else {
          last_error_ = "ONNX 输出属性数 " + std::to_string(attributes) +
            " 与配置类别数不一致（期望 " + std::to_string(expected_attributes) + "）";
        }
      } else {
        last_error_ = raw_error;
      }
    }
  } catch (const std::exception & exception) {
    // 推理异常不能把主循环带崩：返回空 -> 上层按"丢目标"处理（停车）
    last_error_ = exception.what();
    detections.clear();
  }

  last_inference_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
  return detections;
}

std::vector<PoseDetection> LogoDetector::detect_pose(
  const cv::Mat & bgr, const PoseDecodeConfig & pose_config)
{
  std::vector<PoseDetection> detections;
  last_pose_stats_ = PoseDecodeStats{};
  if (!ready() || bgr.empty() || bgr.channels() != 3) {
    return detections;
  }
  last_error_.clear();
  const auto begin = std::chrono::steady_clock::now();

  try {
    RawOutput raw;
    std::string raw_error;
    if (forward_raw(bgr, raw, raw_error)) {
      // 属性数是否匹配由 decode_yolo_pose 自己判（记 attribute_mismatch），
      // 这里不重复一套判据 —— 两处判据早晚会不一致。
      detections = decode_yolo_pose(
        raw.data, raw.rows, raw.cols, pose_config, last_letterbox_, &last_pose_stats_);
    } else {
      last_error_ = raw_error;
    }
  } catch (const std::exception & exception) {
    last_error_ = exception.what();
    detections.clear();
  }

  last_inference_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
  return detections;
}
}  // namespace nvwa::servo
