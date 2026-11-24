#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <nvwa_inference/yolo_pose_decode.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
  class Logger final : public nvinfer1::ILogger
  {
    void log(Severity s, const char *msg) noexcept override
    {
      if (s <= Severity::kWARNING)
        std::cerr << "[TensorRT] " << msg << "\n";
    }
  };
  void checkCuda(cudaError_t e, const char *label)
  {
    if (e != cudaSuccess)
      throw std::runtime_error(std::string(label) + ": " + cudaGetErrorString(e));
  }
  struct GpuBuffer
  {
    void *pointer = nullptr;
    size_t bytes = 0;
    explicit GpuBuffer(size_t size) : bytes(size) { checkCuda(cudaMalloc(&pointer, size), "cudaMalloc"); }
    ~GpuBuffer()
    {
      if (pointer)
        cudaFree(pointer);
    }
    GpuBuffer(const GpuBuffer &) = delete;
    GpuBuffer &operator=(const GpuBuffer &) = delete;
  };
  struct Engine
  {
    Logger logger;
    std::unique_ptr<nvinfer1::IRuntime> runtime;
    std::unique_ptr<nvinfer1::ICudaEngine> engine;
    std::unique_ptr<nvinfer1::IExecutionContext> context;
    std::unique_ptr<GpuBuffer> input, output;
    std::string input_name, output_name;
    int width = 0, height = 0;
    size_t anchors = 0;
    bool channels_first = false;
    cudaStream_t stream = nullptr;
    ~Engine()
    {
      if (stream)
        cudaStreamDestroy(stream);
    }
    explicit Engine(const std::string &path)
    {
      std::ifstream file(path, std::ios::binary | std::ios::ate);
      if (!file)
        throw std::runtime_error("Cannot open TensorRT engine: " + path);
      auto length = file.tellg();
      if (length <= 0)
        throw std::runtime_error("Empty engine");
      std::vector<char> serialized(static_cast<size_t>(length));
      file.seekg(0);
      file.read(serialized.data(), serialized.size());
      if (!file)
        throw std::runtime_error("Engine read error");
      runtime.reset(nvinfer1::createInferRuntime(logger));
      if (!runtime)
        throw std::runtime_error("createInferRuntime failed");
      engine.reset(runtime->deserializeCudaEngine(serialized.data(), serialized.size()));
      if (!engine)
        throw std::runtime_error("TensorRT deserialize failed (version/GPU mismatch?)");
      if (engine->getNbIOTensors() != 2)
        throw std::runtime_error("Expected exactly 1 input and 1 raw output tensor");
      for (int i = 0; i < engine->getNbIOTensors(); ++i)
      {
        const std::string name = engine->getIOTensorName(i);
        const auto mode = engine->getTensorIOMode(name.c_str());
        const auto dtype = engine->getTensorDataType(name.c_str());
        if (dtype != nvinfer1::DataType::kFLOAT)
          throw std::runtime_error("I/O must be float32 bindings; rebuild engine or add dtype adapter");
        if (mode == nvinfer1::TensorIOMode::kINPUT)
          input_name = name;
        else
          output_name = name;
      }
      if (input_name.empty() || output_name.empty())
        throw std::runtime_error("I/O tensor names missing");
      auto dims = engine->getTensorShape(input_name.c_str());
      if (dims.nbDims != 4 || dims.d[0] != 1 || dims.d[1] != 3 ||
          dims.d[2] <= 0 || dims.d[3] <= 0)
        throw std::runtime_error("Require static NCHW float32 [1,3,H,W] engine");
      height = int(dims.d[2]);
      width = int(dims.d[3]);
      context.reset(engine->createExecutionContext());
      if (!context)
        throw std::runtime_error("createExecutionContext failed");
      auto output_dims = context->getTensorShape(output_name.c_str());
      if (output_dims.nbDims != 3 || output_dims.d[0] != 1)
        throw std::runtime_error("Require raw output [1,31,N] or [1,N,31]");
      if (output_dims.d[1] == 31 && output_dims.d[2] > 0)
      {
        channels_first = true;
        anchors = size_t(output_dims.d[2]);
      }
      else if (output_dims.d[2] == 31 && output_dims.d[1] > 0)
      {
        channels_first = false;
        anchors = size_t(output_dims.d[1]);
      }
      else
        throw std::runtime_error("Output shape not raw YOLO11 Pose 31-channel layout");
      input = std::make_unique<GpuBuffer>(size_t(3) * height * width * sizeof(float));
      output = std::make_unique<GpuBuffer>(size_t(31) * anchors * sizeof(float));
      checkCuda(cudaStreamCreate(&stream), "cudaStreamCreate");
      if (!context->setTensorAddress(input_name.c_str(), input->pointer) ||
          !context->setTensorAddress(output_name.c_str(), output->pointer))
        throw std::runtime_error("setTensorAddress failed");
    }
    std::vector<float> infer(const std::vector<float> &chw)
    {
      if (chw.size() != size_t(3) * height * width)
        throw std::runtime_error("input size mismatch");
      std::vector<float> values(31 * anchors);
      checkCuda(cudaMemcpyAsync(input->pointer, chw.data(), input->bytes,
                                cudaMemcpyHostToDevice, stream),
                "copy H2D");
      if (!context->enqueueV3(stream))
        throw std::runtime_error("enqueueV3 failed");
      checkCuda(cudaMemcpyAsync(values.data(), output->pointer, output->bytes,
                                cudaMemcpyDeviceToHost, stream),
                "copy D2H");
      checkCuda(cudaStreamSynchronize(stream), "sync");
      return values;
    }
  };
  struct Letterboxed
  {
    std::vector<float> chw;
    nvwa::inference::LetterboxTransform info;
  };
  Letterboxed preprocess(const sensor_msgs::msg::Image &m, int netW, int netH)
  {
    if (m.is_bigendian || m.width == 0 || m.height == 0 ||
        (m.encoding != "bgr8" && m.encoding != "rgb8") ||
        m.step < m.width * 3u || m.data.size() < size_t(m.step) * m.height)
      throw std::runtime_error("Only valid RGB8/BGR8 images supported");
    cv::Mat raw(int(m.height), int(m.width), CV_8UC3,
                const_cast<uint8_t *>(m.data.data()), m.step);
    cv::Mat rgb;
    if (m.encoding == "bgr8")
      cv::cvtColor(raw, rgb, cv::COLOR_BGR2RGB);
    else
      rgb = raw;
    const float scale = std::min(float(netW) / m.width, float(netH) / m.height);
    const int resizedW = std::max(1, int(std::round(m.width * scale)));
    const int resizedH = std::max(1, int(std::round(m.height * scale)));
    const int left = (netW - resizedW) / 2, top = (netH - resizedH) / 2;
    cv::Mat resized, letterboxed(netH, netW, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::resize(rgb, resized, cv::Size(resizedW, resizedH), 0, 0, cv::INTER_LINEAR);
    resized.copyTo(letterboxed(cv::Rect(left, top, resizedW, resizedH)));
    Letterboxed out;
    out.info = {scale, float(left), float(top)};
    const int plane = netW * netH;
    out.chw.resize(3 * size_t(plane));
    for (int y = 0; y < netH; ++y)
      for (int x = 0; x < netW; ++x)
      {
        auto p = letterboxed.at<cv::Vec3b>(y, x);
        for (int c = 0; c < 3; ++c)
          out.chw[size_t(c) * plane + y * netW + x] = p[c] / 255.f;
      }
    return out;
  }
}
class TensorRTPoseNode final : public rclcpp::Node
{
public:
  TensorRTPoseNode() : Node("br_tensorrt_pose")
  {
    const auto path = declare_parameter<std::string>("engine_path", "");
    const auto topic = declare_parameter<std::string>("image_topic", "/br/camera/color/image_raw");
    threshold_ = declare_parameter<double>("confidence", .55);
    iou_ = declare_parameter<double>("nms_iou", .5);
    if (path.empty())
      throw std::runtime_error("engine_path must be an existing TensorRT 10 engine");
    engine_ = std::make_unique<Engine>(path);
    publisher_ = create_publisher<nvwa_interfaces::msg::CuboidKeypoints>(
        "/br/vision/cuboid_keypoints", 10);
    subscriber_ = create_subscription<sensor_msgs::msg::Image>(
        topic, rclcpp::SensorDataQoS(),
        [this](sensor_msgs::msg::Image::ConstSharedPtr image)
        {
          try
          {
            auto input = preprocess(*image, engine_->width, engine_->height);
            auto raw = engine_->infer(input.chw);
            const nvwa::inference::PoseTensorView view{raw.data(), engine_->anchors, 31, engine_->channels_first};
            auto boxes = nvwa::inference::decodeYolo11Pose(view, input.info,
                                                           float(threshold_), float(iou_), 100);
            uint32_t detection_index = 0;
            for (const auto &b : boxes)
            {
              nvwa_interfaces::msg::CuboidKeypoints out;
              out.header = image->header;
              out.class_id = static_cast<uint8_t>(b.class_id);
              out.detection_index = detection_index++;
              out.confidence = b.score;
              out.bbox.x_offset = uint32_t(std::max(0.f, b.x1));
              out.bbox.y_offset = uint32_t(std::max(0.f, b.y1));
              out.bbox.width = uint32_t(std::max(0.f, b.x2 - b.x1));
              out.bbox.height = uint32_t(std::max(0.f, b.y2 - b.y1));
              for (int k = 0; k < 8; ++k)
              {
                out.keypoints[k].x = b.keypoints[k].x;
                out.keypoints[k].y = b.keypoints[k].y;
                out.keypoint_confidence[k] = b.keypoints[k].confidence;
              }
              publisher_->publish(out);
            }
          }
          catch (const std::exception &e)
          {
            RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "Inference rejected: %s", e.what());
          }
        });
    RCLCPP_INFO(get_logger(), "TensorRT 10 Pose engine loaded, raw output = 31x%zu", engine_->anchors);
  }

private:
  double threshold_, iou_;
  std::unique_ptr<Engine> engine_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscriber_;
  rclcpp::Publisher<nvwa_interfaces::msg::CuboidKeypoints>::SharedPtr publisher_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<TensorRTPoseNode>());
  }
  catch (const std::exception &e)
  {
    std::cerr << e.what() << "\n";
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
