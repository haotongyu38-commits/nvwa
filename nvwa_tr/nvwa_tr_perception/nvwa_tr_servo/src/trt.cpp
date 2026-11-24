#include "nvwa_tr_servo/trt.hpp"

#include <NvInferPlugin.h>
#include <NvOnnxParser.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <sstream>

#include <opencv2/imgproc.hpp>

namespace nvwa::servo
{
namespace
{
std::string cuda_error(cudaError_t status)
{
  std::ostringstream stream;
  stream << cudaGetErrorString(status) << " (" << static_cast<int>(status) << ")";
  return stream.str();
}

std::string sanitize(const std::string & text)
{
  std::string out;
  out.reserve(text.size());
  for (char character : text) {
    const bool ok = (character >= 'a' && character <= 'z') || (character >= 'A' && character <= 'Z') ||
      (character >= '0' && character <= '9') || character == '-' || character == '.';
    out.push_back(ok ? character : '_');
  }
  return out;
}
}  // namespace

void TrtLogger::log(Severity severity, const char * message) noexcept
{
  // 只保留 warning 及以上：TRT 的 info 级日志会把 ROS 终端刷满
  if (severity <= Severity::kWARNING && message != nullptr) {
    last_message_ = message;
  }
}

TRT::~TRT() = default;

std::string TRT::engine_fingerprint()
{
  cudaDeviceProp properties{};
  std::string gpu = "unknown-gpu";
  if (cudaGetDeviceProperties(&properties, 0) == cudaSuccess) {
    gpu = properties.name;
  }
  // 引擎与 TRT 版本绑定：反序列化别的版本的引擎会直接失败，因此指纹里必须带版本
  std::ostringstream stream;
  stream << sanitize(gpu) << "_trt" << NV_TENSORRT_MAJOR << "." << NV_TENSORRT_MINOR;
  return stream.str();
}

std::string TRT::default_engine_path(
  const std::string & onnx_path, const std::string & fingerprint)
{
  // 放到用户 cache：工作树只保存 ONNX（几十 MB 的引擎不进版本库）
  std::string stem = onnx_path;
  const std::size_t slash = stem.find_last_of('/');
  if (slash != std::string::npos) {
    stem = stem.substr(slash + 1);
  }
  const std::size_t dot = stem.find_last_of('.');
  if (dot != std::string::npos) {
    stem = stem.substr(0, dot);
  }
  const char * home = std::getenv("HOME");
  const std::string base = home != nullptr ? std::string(home) + "/.cache/nvwa_tr_servo/"
                                            : std::string("/tmp/nvwa_tr_servo/");
  return base + stem + "_" + fingerprint + ".engine";
}

bool TRT::build_engine(
  const std::string & onnx_path, const std::string & engine_path,
  const TrtBuildOptions & options, std::string & error)
{
  logger_.clear();
  // 插件初始化：YOLO11 标准导出用不到插件，但 TRT 解析器可能在遇到自定义层时需要它，
  // 提前初始化是幂等且零成本的（否则错误信息会变成"找不到插件"这种误导性提示）。
  initLibNvInferPlugins(&logger_, "");

  nvinfer1::IBuilder * builder = nvinfer1::createInferBuilder(logger_);
  if (builder == nullptr) {
    error = "创建 TensorRT builder 失败：" + logger_.last_message();
    return false;
  }
  const auto explicit_batch =
    1U << static_cast<std::uint32_t>(nvinfer1::NetworkDefinitionCreationFlag::kEXPLICIT_BATCH);
  nvinfer1::INetworkDefinition * network = builder->createNetworkV2(explicit_batch);
  nvonnxparser::IParser * parser = network != nullptr ? nvonnxparser::createParser(*network, logger_) : nullptr;
  if (network == nullptr || parser == nullptr) {
    error = "创建 TensorRT 网络/解析器失败：" + logger_.last_message();
    if (parser != nullptr) { delete parser; }
    if (network != nullptr) { delete network; }
    delete builder;
    return false;
  }

  const bool parsed = parser->parseFromFile(
    onnx_path.c_str(), static_cast<int>(nvinfer1::ILogger::Severity::kWARNING));
  if (!parsed || parser->getNbErrors() > 0) {
    std::ostringstream stream;
    stream << "解析 ONNX 失败：" << logger_.last_message();
    for (int32_t index = 0; index < parser->getNbErrors(); ++index) {
      stream << "; " << parser->getError(index)->desc();
    }
    error = stream.str();
    delete parser;
    delete network;
    delete builder;
    return false;
  }

  nvinfer1::IBuilderConfig * config = builder->createBuilderConfig();
  if (config == nullptr) {
    error = "创建 builder config 失败：" + logger_.last_message();
    delete parser;
    delete network;
    delete builder;
    return false;
  }
  // FP16：只影响**引擎内部 tactic**，I/O 保持 FP32（我们的模型是 FP32 I/O）。
  // 硬件不支持时明确告警而不是静默降级，避免"以为在用 FP16"。
  if (options.enable_fp16) {
    if (builder->platformHasFastFp16()) {
      config->setFlag(nvinfer1::BuilderFlag::kFP16);
    } else {
      error = "本 GPU 不支持快速 FP16（platformHasFastFp16=false），拒绝静默降级为 FP32";
      delete config;
      delete parser;
      delete network;
      delete builder;
      return false;
    }
  }
  // 固定形状：不做动态 profile。动态形状会让 setInputShape 之后的所有 buffer 尺寸都不确定，
  // 而我们的输入恒为 1×3×S×S。
  config->setMemoryPoolLimit(nvinfer1::MemoryPoolType::kWORKSPACE, options.workspace_bytes);

  nvinfer1::IHostMemory * serialized = builder->buildSerializedNetwork(*network, *config);
  bool ok = serialized != nullptr;
  if (!ok) {
    error = "构建 TensorRT 引擎失败：" + logger_.last_message();
  } else {
    std::ofstream file(engine_path, std::ios::binary);
    if (!file.is_open()) {
      error = "无法写入引擎文件：" + engine_path;
      ok = false;
    } else {
      file.write(reinterpret_cast<const char *>(serialized->data()), serialized->size());
      ok = file.good();
      if (!ok) {
        error = "写引擎文件时出错：" + engine_path;
      }
    }
  }
  if (serialized != nullptr) { delete serialized; }
  delete config;
  delete parser;
  delete network;
  delete builder;
  return ok;
}

bool TRT::init(const std::string & engine_path, std::string & error)
{
  logger_.clear();
  std::ifstream file(engine_path, std::ios::binary | std::ios::ate);
  if (!file.is_open()) {
    error = "引擎文件打不开：" + engine_path;
    return false;
  }
  const std::streamsize size = file.tellg();
  if (size <= 0) {
    error = "引擎文件为空：" + engine_path;
    return false;
  }
  std::vector<char> buffer(static_cast<std::size_t>(size));
  file.seekg(0, std::ios::beg);
  if (!file.read(buffer.data(), size)) {
    error = "读取引擎文件失败：" + engine_path;
    return false;
  }
  file.close();

  std::unique_ptr<nvinfer1::IRuntime> runtime(nvinfer1::createInferRuntime(logger_));
  if (runtime == nullptr) {
    error = "创建 TensorRT runtime 失败：" + logger_.last_message();
    return false;
  }
  // 引擎与 GPU/TRT 版本绑定：换机器或升级 TRT 后会反序列化失败，这是**预期**行为，
  // 调用方据此重新 build_engine()，而不是拿一个"看起来成功"的空引擎跑。
  std::shared_ptr<nvinfer1::ICudaEngine> engine(
    runtime->deserializeCudaEngine(buffer.data(), static_cast<std::size_t>(size)));
  if (engine == nullptr) {
    error = "反序列化引擎失败（引擎与当前 GPU/驱动/TensorRT 版本可能不匹配）：" +
      logger_.last_message();
    return false;
  }

  // I/O 识别：名字不写死，按引擎上报的形状判断谁是输入（4 维）谁是输出（3 维）
  input_name_.clear();
  output_name_.clear();
  const int32_t count = engine->getNbIOTensors();
  for (int32_t index = 0; index < count; ++index) {
    const char * name = engine->getIOTensorName(index);
    if (name == nullptr) {
      continue;
    }
    const nvinfer1::Dims dims = engine->getTensorShape(name);
    const bool is_input = engine->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT;
    if (is_input && dims.nbDims == 4) {
      input_name_ = name;
      input_width_ = static_cast<int>(dims.d[3]);
      input_height_ = static_cast<int>(dims.d[2]);
    } else if (!is_input && dims.nbDims == 3) {
      output_name_ = name;
      num_attributes_ = static_cast<int>(std::min(dims.d[1], dims.d[2]));
      num_anchors_ = static_cast<int>(std::max(dims.d[1], dims.d[2]));
    }
  }
  if (input_name_.empty() || output_name_.empty() || input_width_ <= 0 || input_height_ <= 0) {
    error = "引擎 I/O 不符合预期（需要 1 个 4 维输入、1 个 3 维输出）";
    return false;
  }
  // I/O 必须是 FP32：见 trt.hpp 的说明（I/O 契约统一，三后端结果逐像素一致）
  if (engine->getTensorDataType(input_name_.c_str()) != nvinfer1::DataType::kFLOAT ||
    engine->getTensorDataType(output_name_.c_str()) != nvinfer1::DataType::kFLOAT)
  {
    error = "引擎 I/O 不是 FP32。请用 fp32 模型的 ONNX 重新构建引擎："
            "env/yolo_run.sh python env/convert_onnx_fp32.py models/logo_yolo.onnx";
    return false;
  }
  engine_ = std::move(engine);
  return true;
}

std::shared_ptr<TRTInstance> TRT::create_instance(std::string & error)
{
  if (engine_ == nullptr) {
    error = "引擎未加载";
    return nullptr;
  }
  std::shared_ptr<TRTInstance> instance(new TRTInstance());
  if (!instance->init(engine_, error)) {
    return nullptr;
  }
  return instance;
}

TRTInstance::~TRTInstance()
{
  release();
}

void TRTInstance::release()
{
  if (stream_ != nullptr) {
    (void)cudaStreamDestroy(stream_);
    stream_ = nullptr;
  }
  if (device_input_ != nullptr) {
    (void)cudaFree(device_input_);
    device_input_ = nullptr;
  }
  if (device_output_ != nullptr) {
    (void)cudaFree(device_output_);
    device_output_ = nullptr;
  }
  context_.reset();
  engine_.reset();
}

bool TRTInstance::init(const std::shared_ptr<nvinfer1::ICudaEngine> & engine, std::string & error)
{
  engine_ = engine;
  context_.reset(engine_->createExecutionContext());
  if (!context_) {
    error = "创建 TensorRT execution context 失败";
    return false;
  }

  // 从引擎重新读一遍形状（instance 不依赖 TRT 对象的存活期）
  const int32_t count = engine_->getNbIOTensors();
  for (int32_t index = 0; index < count; ++index) {
    const char * name = engine_->getIOTensorName(index);
    if (name == nullptr) {
      continue;
    }
    const nvinfer1::Dims dims = engine_->getTensorShape(name);
    const bool is_input = engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT;
    if (is_input && dims.nbDims == 4) {
      input_name_ = name;
      input_width_ = static_cast<int>(dims.d[3]);
      input_height_ = static_cast<int>(dims.d[2]);
    } else if (!is_input && dims.nbDims == 3) {
      output_name_ = name;
      num_attributes_ = static_cast<int>(std::min(dims.d[1], dims.d[2]));
      num_anchors_ = static_cast<int>(std::max(dims.d[1], dims.d[2]));
    }
  }
  input_elements_ = static_cast<std::size_t>(3) * static_cast<std::size_t>(input_width_) *
    static_cast<std::size_t>(input_height_);
  output_elements_ = static_cast<std::size_t>(num_attributes_) * static_cast<std::size_t>(num_anchors_);
  host_input_.assign(input_elements_, 0.0F);
  host_output_.assign(output_elements_, 0.0F);

  cudaError_t status = cudaStreamCreate(&stream_);
  if (status != cudaSuccess) {
    error = "创建 CUDA stream 失败：" + cuda_error(status);
    return false;
  }
  status = cudaMalloc(&device_input_, input_elements_ * sizeof(float));
  if (status != cudaSuccess) {
    error = "分配输入显存失败：" + cuda_error(status);
    return false;
  }
  status = cudaMalloc(&device_output_, output_elements_ * sizeof(float));
  if (status != cudaSuccess) {
    error = "分配输出显存失败：" + cuda_error(status);
    return false;
  }
  return true;
}

bool TRTInstance::detect(
  const cv::Mat & bgr, const PostprocConfig & config, std::vector<TrtDetection> & out,
  std::string & error)
{
  out.clear();
  if (!context_ || bgr.empty() || bgr.channels() != 3) {
    error = "TRTInstance 未就绪或输入图像非法";
    return false;
  }
  const auto begin = std::chrono::steady_clock::now();
  const Letterbox box = make_letterbox(bgr.cols, bgr.rows, input_width_, input_height_);

  // ---- 预处理（向量化）：resize -> 114 补边 -> RGB -> /255 -> NCHW ----
  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(box.resized_w(), box.resized_h()), 0.0, 0.0, cv::INTER_LINEAR);
  cv::Mat canvas(input_height_, input_width_, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(canvas(cv::Rect(
    static_cast<int>(box.pad_x), static_cast<int>(box.pad_y), box.resized_w(), box.resized_h())));
  cv::Mat rgb;
  cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);
  // split + convertTo：三个平面各做一次连续内存写入，避免 1.2M 次 at<Vec3b>()
  cv::Mat planes[3];
  cv::split(rgb, planes);
  for (int channel = 0; channel < 3; ++channel) {
    cv::Mat target(
      input_height_, input_width_, CV_32F,
      host_input_.data() + static_cast<std::size_t>(channel) * input_width_ * input_height_);
    planes[channel].convertTo(target, CV_32F, 1.0 / 255.0);
  }

  cudaError_t status = cudaMemcpyAsync(
    device_input_, host_input_.data(), input_elements_ * sizeof(float),
    cudaMemcpyHostToDevice, stream_);
  if (status != cudaSuccess) {
    error = "H2D 拷贝失败：" + cuda_error(status);
    return false;
  }
  // TRT 10 用 setTensorAddress（setInputTensorAddress 已废弃）
  if (!context_->setTensorAddress(input_name_.c_str(), device_input_) ||
    !context_->setTensorAddress(output_name_.c_str(), device_output_))
  {
    error = "设置 tensor 地址失败（输入/输出名与引擎不符）";
    return false;
  }
  if (!context_->enqueueV3(stream_)) {
    error = "enqueueV3 执行失败";
    return false;
  }
  status = cudaMemcpyAsync(
    host_output_.data(), device_output_, output_elements_ * sizeof(float),
    cudaMemcpyDeviceToHost, stream_);
  if (status != cudaSuccess) {
    error = "D2H 拷贝失败：" + cuda_error(status);
    return false;
  }
  status = cudaStreamSynchronize(stream_);
  if (status != cudaSuccess) {
    error = "CUDA 同步失败：" + cuda_error(status);
    return false;
  }

  // 复用同一份解码器（与 OpenCV/ORT 后端逐像素一致）
  const std::vector<Detection> decoded = decode_yolo(
    host_output_.data(), num_attributes_, num_anchors_, config, box, nullptr);
  out.reserve(decoded.size());
  for (const Detection & item : decoded) {
    TrtDetection detection;
    detection.x1 = item.box.x1;
    detection.y1 = item.box.y1;
    detection.x2 = item.box.x2;
    detection.y2 = item.box.y2;
    detection.score = item.score;
    detection.class_id = item.class_id;
    out.push_back(detection);
  }
  last_inference_ms_ =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();
  error.clear();
  return true;
}

bool TRTInstance::forward_raw(
  const cv::Mat & bgr, cv::Mat & out, Letterbox & box, std::string & error)
{
  out.release();
  if (!context_ || bgr.empty() || bgr.channels() != 3) {
    error = "TRTInstance 未就绪或输入图像非法";
    return false;
  }
  box = make_letterbox(bgr.cols, bgr.rows, input_width_, input_height_);
  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(box.resized_w(), box.resized_h()), 0.0, 0.0, cv::INTER_LINEAR);
  cv::Mat canvas(input_height_, input_width_, CV_8UC3, cv::Scalar(114, 114, 114));
  resized.copyTo(canvas(cv::Rect(
    static_cast<int>(box.pad_x), static_cast<int>(box.pad_y), box.resized_w(), box.resized_h())));
  cv::Mat rgb;
  cv::cvtColor(canvas, rgb, cv::COLOR_BGR2RGB);
  cv::Mat planes[3];
  cv::split(rgb, planes);
  for (int channel = 0; channel < 3; ++channel) {
    cv::Mat target(
      input_height_, input_width_, CV_32F,
      host_input_.data() + static_cast<std::size_t>(channel) * input_width_ * input_height_);
    planes[channel].convertTo(target, CV_32F, 1.0 / 255.0);
  }
  cudaError_t status = cudaMemcpyAsync(
    device_input_, host_input_.data(), input_elements_ * sizeof(float),
    cudaMemcpyHostToDevice, stream_);
  if (status != cudaSuccess) {
    error = "H2D 拷贝失败：" + cuda_error(status);
    return false;
  }
  if (!context_->setTensorAddress(input_name_.c_str(), device_input_) ||
    !context_->setTensorAddress(output_name_.c_str(), device_output_))
  {
    error = "设置 tensor 地址失败（输入/输出名与引擎不符）";
    return false;
  }
  if (!context_->enqueueV3(stream_)) {
    error = "enqueueV3 执行失败";
    return false;
  }
  status = cudaMemcpyAsync(
    host_output_.data(), device_output_, output_elements_ * sizeof(float),
    cudaMemcpyDeviceToHost, stream_);
  if (status != cudaSuccess) {
    error = "D2H 拷贝失败：" + cuda_error(status);
    return false;
  }
  status = cudaStreamSynchronize(stream_);
  if (status != cudaSuccess) {
    error = "CUDA 同步失败：" + cuda_error(status);
    return false;
  }
  if (num_attributes_ <= 0 || num_anchors_ <= 0 ||
    static_cast<std::size_t>(num_attributes_) * static_cast<std::size_t>(num_anchors_) >
    output_elements_)
  {
    error = "输出张量形状与引擎不符";
    return false;
  }
  // 调用方（Pose 解码）按 dims==3 校验 [1,32,N]；这里恢复成三维，避免把
  // "形状对但维度数不对"当成模型问题。
  const int shape[3] = {1, num_attributes_, num_anchors_};
  out = cv::Mat(3, shape, CV_32F, host_output_.data()).clone();
  error.clear();
  return true;
}
}  // namespace nvwa::servo
