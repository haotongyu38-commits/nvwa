#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/logo_target_binding.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_interfaces/msg/logo_detection.hpp>
#include <nvwa_interfaces/msg/material_stage_status.hpp>
#include <nvwa_interfaces/msg/material_target_region.hpp>
#include <nvwa_interfaces/msg/material_target_alignment.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <chrono>
#include <cstring>
#include <map>
#include <tuple>
#include <iterator>
#include <memory>
using Pose = nvwa_interfaces::msg::CuboidPose;
using Logo = nvwa_interfaces::msg::LogoDetection;
using Stage = nvwa_interfaces::msg::MaterialStageStatus;
using Region = nvwa_interfaces::msg::MaterialTargetRegion;
using Output = nvwa_interfaces::msg::MaterialTargetAlignment;
using Health = nvwa_interfaces::msg::LocalizationHealth;
using Image = sensor_msgs::msg::Image;
class TargetBinding final : public rclcpp::Node
{
  using Key = std::pair<std::string, int64_t>;
  struct Frame
  {
    uint32_t count = 0;
    bool bad = false;
    std::map<uint32_t, Pose> poses;
    Logo::ConstSharedPtr logo;
  };

public:
  TargetBinding() : Node("br_material_target_binding")
  {
    frame_ = declare_parameter<std::string>("camera_frame", "");
    scale_ = declare_parameter<double>("depth_scale_16uc1_m", .001);
    if (frame_.empty() || !std::isfinite(scale_) || scale_ <= 0)
      throw std::invalid_argument("Measured optical frame and depth scale required");
    buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    pub_ = create_publisher<Output>("/br/diagnostics/material_target_alignment", 1);
    health_ = create_subscription<Health>("/br/localization/health", 10, [this](Health::ConstSharedPtr m)
                                          { health_value_ = m; });
    stage_ = create_subscription<Stage>("/br/diagnostics/material_stage", 10, [this](Stage::ConstSharedPtr m)
                                        {
      if(m->header.frame_id!="map"||!fresh(m->header,.5)||!m->diagnostic_only||m->execution_authorized||
         ns(m->header)<=last_stage_)return;
      last_stage_=ns(m->header);invalidate("STAGE_CHANGED");groups_.clear();region_.reset();
      const bool same=stage_value_&&stage_value_->mission_sequence==m->mission_sequence&&
        stage_value_->operation_id==m->operation_id&&stage_value_->object_index==m->object_index&&
        stage_value_->source_item_id==m->source_item_id;
      if(!same||m->stage!="ALIGN")locked_.reset();
      stage_value_=m;stage_receipt_=std::chrono::steady_clock::now(); });
    regions_ = create_subscription<Region>("/br/diagnostics/material_target_region", 10, [this](Region::ConstSharedPtr m)
                                           {
      if(!active()||region_||!m->measured_region||m->header.frame_id!="map"||!fresh(m->header,.5)||
         ns(m->header)<last_stage_||m->mission_sequence!=stage_value_->mission_sequence||
         m->operation_id!=stage_value_->operation_id||m->stage_sequence!=stage_value_->stage_sequence||
         m->object!=stage_value_->object||m->source_item_id!=stage_value_->source_item_id||m->target_id!=stage_value_->target_id)return;
      Eigen::Vector3d c(m->center_map.x,m->center_map.y,m->center_map.z);
      if(!c.allFinite()||!std::isfinite(m->radius_m)||m->radius_m<=0||m->radius_m>.25)return;
      if(locked_&&(c-*locked_).norm()>m->radius_m)return;
      region_=m;groups_.clear(); });
    poses_ = create_subscription<Pose>("/br/vision/cuboid_poses", 50, [this](Pose::ConstSharedPtr m)
                                       {
      auto* f=get(m->header);if(!f||f->bad)return;
      if(!m->frame_detection_count||m->frame_detection_count>32||m->detection_index>=m->frame_detection_count||
         (f->count&&f->count!=m->frame_detection_count)||!f->poses.emplace(m->detection_index,*m).second){f->bad=true;return;}
      f->count=m->frame_detection_count; });
    logos_ = create_subscription<Logo>("/br/vision/meic_logo_detection", rclcpp::QoS(8).best_effort(), [this](Logo::ConstSharedPtr m)
                                       {
      auto* f=get(m->header);if(!f)return;
      if(f->logo){f->bad=true;return;}f->logo=m; });
    depths_ = create_subscription<Image>(declare_parameter<std::string>("aligned_depth_topic", "/br/camera/aligned_depth"), rclcpp::SensorDataQoS(), [this](Image::ConstSharedPtr m)
                                         {
      const auto t=ns(m->header);if(m->header.frame_id==frame_&&t>0&&fresh(m->header,.5))cache_.insert(frame_,t,m); });
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]
                               { tick(); });
  }

private:
  static int64_t ns(const std_msgs::msg::Header &h)
  {
    if (h.stamp.sec < 0 || h.stamp.nanosec >= 1000000000u)
      return -1;
    return int64_t(h.stamp.sec) * 1000000000LL + h.stamp.nanosec;
  }
  bool fresh(const std_msgs::msg::Header &h, double ttl)
  {
    const auto t = ns(h), age = now().nanoseconds() - t;
    return t > 0 && age >= 0 && age <= int64_t(ttl * 1e9);
  }
  bool healthy()
  {
    return health_value_ && health_value_->header.frame_id == "map" && fresh(health_value_->header, .25) &&
           health_value_->odom_valid && health_value_->global_pose_valid &&
           std::isfinite(health_value_->position_std_m) && health_value_->position_std_m >= 0 && health_value_->position_std_m <= .05 &&
           std::isfinite(health_value_->yaw_std_rad) && health_value_->yaw_std_rad >= 0 && health_value_->yaw_std_rad <= .0872664626;
  }
  bool active()
  {
    return stage_value_ && stage_value_->mission_sequence && !stage_value_->operation_id.empty() &&
           (stage_value_->stage == "ACQUIRE" || stage_value_->stage == "ALIGN") && healthy() &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - stage_receipt_).count() < 8.;
  }
  Frame *get(const std_msgs::msg::Header &h)
  {
    if (!active() || !region_ || h.frame_id != frame_ || !fresh(h, .35) ||
        ns(h) <= std::max({last_stage_, last_closed_, ns(region_->header)}))
      return nullptr;
    Key key{frame_, ns(h)};
    if (!groups_.count(key) && groups_.size() >= 8)
    {
      last_closed_ = groups_.begin()->first.second;
      groups_.erase(groups_.begin());
    }
    if (ns(h) <= last_closed_)
      return nullptr;
    return &groups_[key];
  }
  std::optional<nvwa::DepthFrame> decode(const Image &m)
  {
    const size_t bytes = m.encoding == "16UC1" ? 2 : m.encoding == "32FC1" ? 4
                                                                           : 0;
    if (!bytes || m.is_bigendian || !m.width || !m.height || m.width > 4096 || m.height > 4096 ||
        m.step < size_t(m.width) * bytes || m.data.size() < size_t(m.step) * m.height)
      return {};
    nvwa::DepthFrame d;
    d.width = m.width;
    d.height = m.height;
    d.meters.resize(d.width * d.height);
    for (size_t y = 0; y < d.height; ++y)
      for (size_t x = 0; x < d.width; ++x)
      {
        const auto *p = m.data.data() + y * m.step + x * bytes;
        if (bytes == 4)
          std::memcpy(&d.meters[y * d.width + x], p, 4);
        else
        {
          uint16_t z;
          std::memcpy(&z, p, 2);
          d.meters[y * d.width + x] = z * scale_;
        }
      }
    return d;
  }
  Output message(const std_msgs::msg::Header &h, const std::string &why)
  {
    Output m;
    m.header = h;
    m.reason = why;
    m.diagnostic_only = true;
    if (stage_value_)
    {
      m.mission_sequence = stage_value_->mission_sequence;
      m.operation_id = stage_value_->operation_id;
      m.stage_sequence = stage_value_->stage_sequence;
      m.target_id = stage_value_->target_id;
      m.object = stage_value_->object;
      m.source_item_id = stage_value_->source_item_id;
    }
    return m;
  }
  void invalidate(const std::string &why)
  {
    if (valid_)
    {
      pub_->publish(message(last_header_, why));
      valid_ = false;
    }
  }
  void tick()
  {
    if (!active() || !region_)
    {
      invalidate("TARGET_CONTEXT_LOST");
      groups_.clear();
      return;
    }
    if (valid_ && (!fresh(last_header_, .35) || std::chrono::duration<double>(std::chrono::steady_clock::now() - last_receipt_).count() > .35))
      invalidate("OBSERVATION_EXPIRED");
    for (auto it = groups_.begin(); it != groups_.end();)
    {
      const auto t = it->first.second;
      auto &f = it->second;
      const auto age = now().nanoseconds() - t;
      auto entry = cache_.nearest(frame_, t, 0);
      if (age < 0 || age > 350000000LL || f.bad)
      {
        invalidate("INCOMPLETE_OR_INVALID_ACQUISITION");
        last_closed_ = std::max(last_closed_, t);
        it = groups_.erase(it);
        continue;
      }
      if (!f.logo || !f.count || f.poses.size() != f.count || !entry)
      {
        ++it;
        continue;
      }
      evaluate(f, *entry->value);
      last_closed_ = std::max(last_closed_, t);
      groups_.erase(groups_.begin(), std::next(it));
      return;
    }
  }
  void evaluate(const Frame &f, const Image &image)
  {
    const auto &l = *f.logo;
    auto reject = [&](const std::string &why)
    {valid_=false;pub_->publish(message(l.header,why)); };
    if (!l.valid || !std::isfinite(l.confidence) || l.confidence < .8 || l.confidence > 1 ||
        image.width != l.image_width || image.height != l.image_height)
    {
      reject("INVALID_LOGO");
      return;
    }
    auto depth = decode(image);
    if (!depth)
    {
      reject("INVALID_DEPTH");
      return;
    }
    std::vector<nvwa::TargetCube> cubes;
    nvwa::CameraIntrinsics K;
    bool first = true;
    for (const auto &[id, m] : f.poses)
    {
      if (!m.pose_valid || !m.rectified_evidence)
      {
        reject("INCOMPLETE_RECTIFIED_POSES");
        return;
      }
      const auto &p = m.pose.pose.position;
      const auto &q = m.pose.pose.orientation;
      Eigen::Quaterniond r(q.w, q.x, q.y, q.z);
      Eigen::Vector3d xyz(p.x, p.y, p.z);
      if (!xyz.allFinite() || !r.coeffs().allFinite() || std::abs(r.norm() - 1) > .01)
      {
        reject("INVALID_POSE");
        return;
      }
      nvwa::CameraIntrinsics k{m.rectified_intrinsics[0], m.rectified_intrinsics[1], m.rectified_intrinsics[2], m.rectified_intrinsics[3]};
      if (first)
      {
        K = k;
        first = false;
      }
      else if (k.fx != K.fx || k.fy != K.fy || k.cx != K.cx || k.cy != K.cy)
      {
        reject("CALIBRATION_MISMATCH");
        return;
      }
      nvwa::TargetCube c;
      c.index = id;
      c.class_id = m.class_id;
      c.camera_object.linear() = r.normalized().toRotationMatrix();
      c.camera_object.translation() = xyz;
      c.geometry_verified = m.quality == "GEOMETRIC_FUSION" && m.measured_corner_mask && m.measured_3d_corner_count &&
                            m.depth_frame_matched && m.depth_surface_evaluated && m.depth_surface_supported &&
                            m.depth_acquisition_header.frame_id == frame_ && ns(m.depth_acquisition_header) == ns(l.header) &&
                            std::isfinite(m.detection_confidence) && m.detection_confidence >= .8 && m.detection_confidence <= 1 &&
                            std::isfinite(m.reprojection_rmse_px) && m.reprojection_rmse_px >= 0 && m.reprojection_rmse_px <= 3;
      for (int i = 0; i < 6; ++i)
        if ((m.depth_face_supported_mask & (1u << i)) && m.depth_face_expected_samples[i] >= 30 &&
            std::isfinite(m.depth_face_coverage[i]) && m.depth_face_coverage[i] >= .8 && m.depth_face_coverage[i] <= 1 &&
            std::isfinite(m.depth_face_occlusion_ratio[i]) && m.depth_face_occlusion_ratio[i] >= 0 && m.depth_face_occlusion_ratio[i] <= .05)
          c.supported_faces |= uint8_t(1u << i);
      cubes.push_back(c);
    }
    Eigen::Isometry3d map = Eigen::Isometry3d::Identity();
    try
    {
      auto tf = buffer_->lookupTransform("map", frame_, rclcpp::Time(l.header.stamp, get_clock()->get_clock_type()), rclcpp::Duration::from_seconds(.02));
      const auto &p = tf.transform.translation;
      const auto &q = tf.transform.rotation;
      Eigen::Quaterniond r(q.w, q.x, q.y, q.z);
      if (!r.coeffs().allFinite() || std::abs(r.norm() - 1) > .01)
      {
        reject("INVALID_TF");
        return;
      }
      map.linear() = r.normalized().toRotationMatrix();
      map.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    }
    catch (const tf2::TransformException &)
    {
      reject("TF_UNAVAILABLE");
      return;
    }
    const int cls = stage_value_->object == "block350_red" ? 0 : stage_value_->object == "block350_blue" ? 1
                                                             : stage_value_->object == "top200"          ? 2
                                                                                                         : -1;
    const auto &p = region_->center_map;
    const auto b = nvwa::bindLogoTarget(cubes, {l.x1, l.y1, l.x2, l.y2}, *depth, K, map, cls, Eigen::Vector3d(p.x, p.y, p.z), region_->radius_m, locked_);
    if (!b.index)
    {
      reject(b.reason);
      return;
    }
    if (!active() || !fresh(l.header, .35))
    {
      reject("EXPIRED_DURING_PROCESSING");
      return;
    }
    if (!locked_)
      locked_ = b.center_map;
    auto out = message(l.header, b.reason);
    out.valid = true;
    out.detection_index = *b.index;
    out.face_index = b.face;
    out.center_map.x = b.center_map.x();
    out.center_map.y = b.center_map.y();
    out.center_map.z = b.center_map.z();
    out.center_u_px = (l.x1 + l.x2) * .5f;
    out.center_v_px = (l.y1 + l.y2) * .5f;
    out.error_x_px = out.center_u_px - (l.image_width - 1) * .5f;
    out.error_y_px = out.center_v_px - (l.image_height - 1) * .5f;
    last_header_ = l.header;
    last_receipt_ = std::chrono::steady_clock::now();
    valid_ = true;
    pub_->publish(out);
  }
  std::string frame_;
  double scale_;
  int64_t last_stage_ = 0, last_closed_ = 0;
  bool valid_ = false;
  std_msgs::msg::Header last_header_;
  std::chrono::steady_clock::time_point stage_receipt_{}, last_receipt_{};
  std::optional<Eigen::Vector3d> locked_;
  Stage::ConstSharedPtr stage_value_;
  Region::ConstSharedPtr region_;
  Health::ConstSharedPtr health_value_;
  std::map<Key, Frame> groups_;
  nvwa::AcquisitionCache<Image::ConstSharedPtr> cache_{8};
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<Output>::SharedPtr pub_;
  rclcpp::Subscription<Health>::SharedPtr health_;
  rclcpp::Subscription<Stage>::SharedPtr stage_;
  rclcpp::Subscription<Region>::SharedPtr regions_;
  rclcpp::Subscription<Pose>::SharedPtr poses_;
  rclcpp::Subscription<Logo>::SharedPtr logos_;
  rclcpp::Subscription<Image>::SharedPtr depths_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<TargetBinding>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("br_material_target_binding"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
}
