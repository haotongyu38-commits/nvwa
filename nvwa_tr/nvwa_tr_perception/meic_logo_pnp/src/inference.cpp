#include <algorithm>
#include <cctype>
#include <filesystem>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#include <stdexcept>

#include "meic_logo_pnp/pipeline.hpp"
#ifdef MEIC_LOGO_PNP_TENSORRT
#include "nvwa_tr_servo/trt.hpp"
#endif
namespace nvwa::logo
{
  struct Pipeline::Impl
  {
    cv::dnn::Net net;
    int side = 640;
    bool engine = false;
#ifdef MEIC_LOGO_PNP_TENSORRT
    servo::TRT trt;
    std::shared_ptr<servo::TRTInstance> instance;
#endif
    std::vector<servo::PoseDetection> infer(const cv::Mat &bgr,
                                            const Config &config)
    {
      servo::Letterbox box;
      cv::Mat raw;
      if (engine)
      {
#ifdef MEIC_LOGO_PNP_TENSORRT
        std::string error;
        if (!instance->forward_raw(bgr, raw, box, error))
          throw std::runtime_error(error);
#else
        throw std::runtime_error(
            "Build with MEIC_LOGO_PNP_TENSORRT=ON for .engine");
#endif
      }
      else
      {
        box = servo::make_letterbox(bgr.cols, bgr.rows, side, side);
        cv::Mat resized;
        cv::resize(bgr, resized, {box.resized_w(), box.resized_h()});
        cv::Mat canvas(side, side, CV_8UC3, cv::Scalar(114, 114, 114));
        resized.copyTo(canvas(cv::Rect(int(box.pad_x), int(box.pad_y),
                                       resized.cols, resized.rows)));
        net.setInput(cv::dnn::blobFromImage(canvas, 1. / 255, {side, side}, {},
                                            true, false, CV_32F));
        raw = net.forward();
      }
      if (raw.dims != 3 || raw.size[0] != 1 || raw.type() != CV_32F ||
          (raw.size[1] != 32 && raw.size[2] != 32))
        throw std::runtime_error(
            "Expected raw YOLO11 Pose [1,32,N] or [1,N,32]: 1 class, 9x3 "
            "keypoints, nms=False");
      if (!raw.isContinuous())
        raw = raw.clone();
      servo::PoseDecodeConfig decode;
      decode.keypoint_count = 9;
      decode.num_classes = 1;
      decode.conf_threshold = config.detection_confidence;
      decode.keypoint_conf_threshold = config.keypoint_confidence;
      decode.iou_threshold = config.nms_iou;
      decode.class_filter = 0;
      servo::PoseDecodeStats stats;
      auto out = servo::decode_yolo_pose(raw.ptr<float>(), raw.size[1],
                                         raw.size[2], decode, box, &stats);
      if (stats.attribute_mismatch)
        throw std::runtime_error("Pose output attribute mismatch");
      return out;
    }
  };
  Pipeline::Pipeline(const std::string &model, const std::string &backend,
                     const Config &config)
      : impl_(std::make_unique<Impl>()), config_(config)
  {
    if (config.input_size <= 0 || config.input_size % 32 ||
        config.roi_padding < 0 || config.roi_padding > 1 ||
        !std::isfinite(config.roi_padding) ||
        !(config.detection_confidence > 0 && config.detection_confidence <= 1) ||
        !(config.keypoint_confidence > 0 && config.keypoint_confidence <= 1) ||
        !(config.nms_iou > 0 && config.nms_iou < 1))
      throw std::invalid_argument("Invalid imgsz/confidence/ROI configuration");
    if (!std::filesystem::is_regular_file(model))
      throw std::runtime_error("Model file not found: " + model);
    std::string suffix = std::filesystem::path(model).extension();
    std::transform(suffix.begin(), suffix.end(), suffix.begin(),
                   [](unsigned char c)
                   { return std::tolower(c); });
    if (backend != "auto" && backend != "opencv" && backend != "tensorrt")
      throw std::invalid_argument("backend: auto/opencv/tensorrt");
    impl_->engine = suffix == ".engine" || suffix == ".plan";
    if (impl_->engine)
    {
      if (backend == "opencv")
        throw std::invalid_argument("OpenCV cannot load TensorRT engines");
#ifdef MEIC_LOGO_PNP_TENSORRT
      std::string error;
      if (!impl_->trt.init(model, error))
        throw std::runtime_error(error);
      if (impl_->trt.input_width() != config.input_size ||
          impl_->trt.input_height() != config.input_size)
        throw std::runtime_error(
            "Engine input dimensions differ from --imgsz; use matching static "
            "export");
      impl_->instance = impl_->trt.create_instance(error);
      if (!impl_->instance)
        throw std::runtime_error(error);
#else
      throw std::runtime_error(
          "TensorRT not compiled. Rebuild with -DMEIC_LOGO_PNP_TENSORRT=ON "
          "(system TensorRT 10/CUDA)");
#endif
    }
    else
    {
      if (suffix != ".onnx" || backend == "tensorrt")
        throw std::invalid_argument(
            "Use .onnx with opencv, or build an .engine for tensorrt");
      impl_->side = config.input_size;
      impl_->net = cv::dnn::readNetFromONNX(model);
      impl_->net.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      impl_->net.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    }
  }
  Pipeline::~Pipeline() = default;
  namespace
  {
    double iou(const servo::BBoxPx &a, const servo::BBoxPx &b)
    {
      double area = std::max(0., std::min(a.x2, b.x2) - std::max(a.x1, b.x1)) *
                    std::max(0., std::min(a.y2, b.y2) - std::max(a.y1, b.y1));
      return area / std::max(1e-9, a.area() + b.area() - area);
    }
  } // namespace
  std::vector<Observation> Pipeline::process(const cv::Mat &bgr,
                                             const Camera &camera)
  {
    camera.validate();
    if (bgr.empty() || bgr.type() != CV_8UC3)
      throw std::invalid_argument("Expected nonempty BGR8 frame");
    if (bgr.cols != camera.intrinsics.width ||
        bgr.rows != camera.intrinsics.height)
      throw std::invalid_argument(
          "Frame size != calibration size. Calibrate current mode; do not feed "
          "letterboxed/cropped K");
    std::vector<Observation> out;
    for (const auto &coarse : impl_->infer(bgr, config_))
    {
      // 灰度只算一次：细化与两处 PnP 共用同一帧，避免每处各转一遍。
      cv::Mat gray;
      if (config_.subpixel_refine && !bgr.empty())
      {
        cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
      }
      auto observation = solve_detection(coarse, bgr.size(), camera, config_, gray);
      if (config_.roi_refine && !observation.roi.empty())
      {
        const auto roi = observation.roi;
        double best = .2;
        servo::PoseDetection match;
        bool found = false;
        for (auto local : impl_->infer(bgr(roi), config_))
        {
          auto global = restore_roi_coordinates(std::move(local), roi);
          // BBoxPx 有隐式转换时 `iou(a, b)` 会二义；显式绑定到 const 引用消歧。
          const servo::BBoxPx &box_a = coarse.box;
          const servo::BBoxPx &box_b = global.box;
          double score = nvwa::logo::iou(box_a, box_b); // 显式走本地实现，避开 servo::iou 重载
          if (score > best)
          {
            best = score;
            match = std::move(global);
            found = true;
          }
        }
        if (found)
        {
          auto refined = solve_detection(match, bgr.size(), camera, config_, gray);
          if (refined.pose.valid)
          {
            observation = std::move(refined);
            observation.refinement = "accepted";
          }
          else
            observation.refinement = "rejected_pnp_using_full_frame";
        }
        else
          observation.refinement = "no_matching_roi_detection_using_full_frame";
      }
      out.push_back(std::move(observation));
    }
    return out;
  }
} // namespace nvwa::logo
