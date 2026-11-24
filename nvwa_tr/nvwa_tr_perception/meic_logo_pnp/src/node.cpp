#include <cstring>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

#include <unistd.h>

#include <fstream>

#include "meic_logo_pnp/logo_model.hpp"
#include "meic_logo_pnp/pipeline.hpp"

namespace nvwa::logo
{
  namespace
  {
    // 节点侧的配置来源：一个 config_file 参数喂全部路径与开关。
    // 这样 `ros2 run meic_logo_pnp logo_pnp_node` 零参数就能跑，不用在命令行堆一长串。
    struct NodeConfig
    {
      std::string model, camera, logo_model, backend{"auto"};
      std::string image_topic{"/nuwa/camera_head/rgb"};
      std::string camera_info_topic{"/nuwa/camera_head/camera_info"};
      int imgsz = 640;
      int subpixel_win = 5;
      double conf = .55, kpt_conf = .65, max_rms = 3., roi_padding = .15;
      double nms_iou = .4;
      bool roi_refine = false, subpixel = false;
    };

    // 相对路径沿配置文件所在目录逐级向上找：同一份 yaml 在仓库里和 install/share 里都能用。
    void resolve_path(std::string &path, const std::string &config_path)
    {
      if (path.empty() || path.front() == '/')
        return;
      if (std::ifstream(path).good())
        return;
      std::string dir = config_path.substr(0, config_path.find_last_of('/'));
      while (!dir.empty())
      {
        const std::string candidate = dir + "/" + path;
        if (std::ifstream(candidate).good())
        {
          path = candidate;
          return;
        }
        const auto slash = dir.find_last_of('/');
        dir = slash == std::string::npos ? std::string() : dir.substr(0, slash);
      }
    }

    NodeConfig load_node_config(const std::string &explicit_path)
    {
      NodeConfig out;
      std::string path = explicit_path;
      if (path.empty())
      {
        char buf[4096];
        const auto n = ::readlink("/proc/self/exe", buf, sizeof(buf) - 1);
        std::vector<std::string> candidates{"config/logo_pnp.yaml"};
        if (n > 0)
        {
          const std::string exe(buf, static_cast<std::size_t>(n));
          const std::string dir = exe.substr(0, exe.find_last_of('/'));
          candidates.insert(candidates.begin(),
                            dir + "/../../share/meic_logo_pnp/config/logo_pnp.yaml");
        }
        for (const auto &candidate : candidates)
          if (std::ifstream(candidate).good())
          {
            path = candidate;
            break;
          }
      }
      if (path.empty())
        return out;
      try
      {
        const auto node = YAML::LoadFile(path);
        const auto take = [&node](const char *key, std::string &dst)
        {
          if (node[key])
            dst = node[key].as<std::string>();
        };
        take("model", out.model);
        take("camera", out.camera);
        take("logo_model", out.logo_model);
        take("backend", out.backend);
        take("image_topic", out.image_topic);
        take("camera_info_topic", out.camera_info_topic);
        if (node["imgsz"])
          out.imgsz = node["imgsz"].as<int>();
        if (node["conf"])
          out.conf = node["conf"].as<double>();
        if (node["kpt_conf"])
          out.kpt_conf = node["kpt_conf"].as<double>();
        if (node["nms_iou"])
          out.nms_iou = node["nms_iou"].as<double>();
        if (node["max_rms"])
          out.max_rms = node["max_rms"].as<double>();
        if (node["roi_padding"])
          out.roi_padding = node["roi_padding"].as<double>();
        if (node["roi_refine"])
          out.roi_refine = node["roi_refine"].as<bool>();
        if (node["subpixel"])
          out.subpixel = node["subpixel"].as<bool>();
        if (node["subpixel_win"])
          out.subpixel_win = node["subpixel_win"].as<int>();
        resolve_path(out.model, path);
        resolve_path(out.camera, path);
        resolve_path(out.logo_model, path);
      }
      catch (const std::exception &)
      {
        // 配置坏了就退回默认值：启动参数仍可覆盖，不因为一个 yaml 打不开就起不来。
      }
      return out;
    }
  } // namespace

  class LogoPnpNode : public rclcpp::Node
  {
  public:
    LogoPnpNode() : Node("logo_pnp")
    {
      // 零参数即可运行：config_file 为空时自动找 install/share 或当前目录的 logo_pnp.yaml
      const auto node_cfg = load_node_config(declare_parameter("config_file", std::string()));
      config_.input_size = declare_parameter("imgsz", node_cfg.imgsz);
      config_.detection_confidence = declare_parameter("confidence", node_cfg.conf);
      config_.keypoint_confidence = declare_parameter("keypoint_confidence", node_cfg.kpt_conf);
      config_.nms_iou = declare_parameter("nms_iou", node_cfg.nms_iou);
      config_.roi_refine = declare_parameter("roi_refine", node_cfg.roi_refine);
      config_.roi_padding = declare_parameter("roi_padding", node_cfg.roi_padding);
      config_.pnp.max_rms_px = declare_parameter("max_reprojection_rms_px", node_cfg.max_rms);
      config_.subpixel_refine = declare_parameter("subpixel_refine", node_cfg.subpixel);
      config_.subpixel_win = declare_parameter("subpixel_win", node_cfg.subpixel_win);
      if (!std::isfinite(config_.pnp.max_rms_px) || config_.pnp.max_rms_px <= 0)
        throw std::invalid_argument("Invalid reprojection threshold");
      const auto path = declare_parameter("camera_file", node_cfg.camera);
      if (!path.empty())
        camera_ = load_camera(path);
      // 点表：paperlogo_big.yaml / paperlogo_small.yaml 二选一。
      // 不传就用内置小号；传了但读不了**必须拒启动**——拿默认点表跑小 logo 会让距离
      // 静默错 2.2 倍，比启动失败危险得多。
      const auto logo_model_path = declare_parameter("logo_model", node_cfg.logo_model);
      if (!logo_model_path.empty())
      {
        std::string error;
        const auto model = load_logo_model(logo_model_path, error);
        if (!error.empty())
          throw std::invalid_argument(error);
        set_active_logo_model(model);
        RCLCPP_INFO(get_logger(), "logo 模型 %s 跨度 %.2f cm", model.name.c_str(),
                    model.span_m * 100.0);
      }
      pipeline_ = std::make_unique<Pipeline>(
          declare_parameter("model_path", node_cfg.model),
          declare_parameter("backend", node_cfg.backend), config_);
      json_ = create_publisher<std_msgs::msg::String>("~/results", 10);
      // pose 默认发到系统约定的绝对话题：这样 `ros2 run meic_logo_pnp logo_pnp_node`
      // 不需要任何 remap 就能被下游（目标发布/任务树）直接消费。
      pose_ = create_publisher<geometry_msgs::msg::PoseStamped>(
          declare_parameter("pose_topic", std::string("/nuwa/logo/pose")), 10);
      roi_ = create_publisher<sensor_msgs::msg::Image>("~/roi",
                                                       rclcpp::SensorDataQoS());
      annotated_ = create_publisher<sensor_msgs::msg::Image>(
          "~/annotated", rclcpp::SensorDataQoS());
      info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
          declare_parameter("camera_info_topic", node_cfg.camera_info_topic),
          rclcpp::SensorDataQoS(),
          [this, path](sensor_msgs::msg::CameraInfo::ConstSharedPtr m)
          {
            if (!path.empty())
              return;
            try
            {
              camera_.reset(); // Never continue using stale calibration after an
                               // invalid mode update.
              if (m->distortion_model != "plumb_bob" &&
                  m->distortion_model != "rational_polynomial")
                throw std::runtime_error("Unsupported fisheye CameraInfo");
              if (m->binning_x > 1 || m->binning_y > 1 || m->roi.x_offset ||
                  m->roi.y_offset || (m->roi.width && m->roi.width != m->width) ||
                  (m->roi.height && m->roi.height != m->height))
                throw std::runtime_error(
                    "Use CameraInfo already expressed in current full-image "
                    "pixels; cropped/binned info not supported");
              const auto &k = m->k;
              if (std::abs(k[1]) + std::abs(k[3]) + std::abs(k[6]) +
                      std::abs(k[7]) + std::abs(k[8] - 1) >
                  1e-9)
                throw std::runtime_error("Invalid K/skew");
              Camera c;
              c.intrinsics = {k[0], k[4], k[2],
                              k[5], int(m->width), int(m->height)};
              c.distortion = cv::Mat(m->d).reshape(1, 1).clone();
              c.frame_id = m->header.frame_id;
              c.validate();
              camera_ = c;
            }
            catch (const std::exception &e)
            {
              RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
                                    "CameraInfo: %s", e.what());
            }
          });
      const auto image_topic = declare_parameter("image_topic", node_cfg.image_topic);
      image_sub_ = create_subscription<sensor_msgs::msg::Image>(
          image_topic, rclcpp::SensorDataQoS(),
          [this](sensor_msgs::msg::Image::ConstSharedPtr m)
          { image(m); });
      // 把实际订阅的话题打出来：话题对不上是"节点在跑但什么都不发"最常见的原因，
      // 没有这一行只能靠猜。
      RCLCPP_INFO(get_logger(), "订阅图像: %s", image_topic.c_str());
    }

  private:
    void image(const sensor_msgs::msg::Image::ConstSharedPtr &m)
    {
      RCLCPP_INFO_ONCE(get_logger(), "收到第一帧图像 %ux%u %s", m->width, m->height,
                       m->encoding.c_str());
      try
      {
        if (!camera_)
          throw std::runtime_error("WAITING_FOR_CAMERA_INFO");
        if (m->header.frame_id != camera_->frame_id)
          throw std::runtime_error("IMAGE_CAMERA_FRAME_MISMATCH");
        int channels = m->encoding == "mono8" ? 1 : 3;
        if (m->encoding != "bgr8" && m->encoding != "rgb8" &&
            m->encoding != "mono8")
          throw std::runtime_error("Expected bgr8/rgb8/mono8");
        if (!m->width || !m->height || m->step < m->width * channels ||
            m->data.size() < size_t(m->height) * m->step)
          throw std::runtime_error("Invalid image buffer/step");
        cv::Mat frame(m->height, m->width, channels == 3 ? CV_8UC3 : CV_8UC1,
                      const_cast<unsigned char *>(m->data.data()), m->step);
        if (channels == 1)
          cv::cvtColor(frame, frame, cv::COLOR_GRAY2BGR);
        else if (m->encoding == "rgb8")
          cv::cvtColor(frame, frame, cv::COLOR_RGB2BGR);
        auto observations = pipeline_->process(frame, *camera_);
        std_msgs::msg::String json;
        json.data =
            "{\"stamp_sec\":" + std::to_string(m->header.stamp.sec) +
            ",\"stamp_nanosec\":" + std::to_string(m->header.stamp.nanosec) +
            ",\"result\":" + frame_json(observations, index_++, *camera_) + "}";
        json_->publish(json);
        if (annotated_->get_subscription_count())
          publish_image(annotated_, annotate(frame, observations, *camera_),
                        m->header);
        if (observations.empty())
          return;
        // All detections in JSON; the highest-confidence detection supplies
        // ROI/Pose topics.
        const auto &best = observations.front();
        if (!best.roi.empty() && roi_->get_subscription_count())
          publish_image(roi_, frame(best.roi), m->header);
        if (!best.pose.valid || best.pose.tilt_ambiguous)
          return;
        geometry_msgs::msg::PoseStamped msg;
        msg.header = m->header;
        msg.pose.position.x = best.pose.tvec[0];
        msg.pose.position.y = best.pose.tvec[1];
        msg.pose.position.z = best.pose.tvec[2];
        // Rodrigues -> unit quaternion directly through the axis-angle
        // representation.
        const auto r = best.pose.rvec;
        double angle = cv::norm(r);
        double scale = angle > 1e-12 ? std::sin(angle / 2) / angle : .5;
        msg.pose.orientation.x = r[0] * scale;
        msg.pose.orientation.y = r[1] * scale;
        msg.pose.orientation.z = r[2] * scale;
        msg.pose.orientation.w = std::cos(angle / 2);
        pose_->publish(msg);
      }
      catch (const std::exception &e)
      {
        std_msgs::msg::String invalid;
        invalid.data =
            "{\"stamp_sec\":" + std::to_string(m->header.stamp.sec) +
            ",\"stamp_nanosec\":" + std::to_string(m->header.stamp.nanosec) +
            ",\"result\":{\"frame_index\":" + std::to_string(index_++) +
            ",\"valid\":false,\"reason\":\"FRAME_REJECTED_SEE_LOG\",\"distance_"
            "cm\":null,"
            "\"distance_m\":null,\"detections\":[]}}";
        json_->publish(invalid);
        RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000, "%s", e.what());
      }
    }
    static void publish_image(
        const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr &pub,
        const cv::Mat &image, const std_msgs::msg::Header &header)
    {
      sensor_msgs::msg::Image m;
      m.header = header;
      m.width = image.cols;
      m.height = image.rows;
      m.encoding = "bgr8";
      m.step = image.cols * 3;
      m.data.resize(size_t(m.step) * m.height);
      for (int y = 0; y < image.rows; ++y)
        std::memcpy(m.data.data() + size_t(y) * m.step, image.ptr(y), m.step);
      pub->publish(m);
    }
    Config config_;
    std::optional<Camera> camera_;
    std::unique_ptr<Pipeline> pipeline_;
    int index_ = 0;
    rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
    rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr json_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
    rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr roi_, annotated_;
  };
} // namespace nvwa::logo
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<nvwa::logo::LogoPnpNode>());
  }
  catch (const std::exception &e)
  {
    std::cerr << "logo_pnp_node: " << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
