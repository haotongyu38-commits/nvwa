#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_layer_evidence_array.hpp>
#include <nvwa_interfaces/msg/tower_clearance_evidence.hpp>
#include <nvwa_interfaces/msg/localization_health.hpp>
#include <chrono>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <nvwa_common/task_clearance.hpp>
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/placement_prefix.hpp>
#include <nvwa_interfaces/msg/material_stage_status.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <std_msgs/msg/string.hpp>
#include <nvwa_interfaces/msg/material_placement_evidence.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <yaml-cpp/yaml.h>
#include <cstring>
#include <map>
#include <memory>
using Input = nvwa_interfaces::msg::TowerLayerEvidenceArray;
using Report = nvwa_interfaces::msg::TowerClearanceEvidence;
using Image = sensor_msgs::msg::Image;
using Info = sensor_msgs::msg::CameraInfo;
using Stage = nvwa_interfaces::msg::MaterialStageStatus;
using Placement = nvwa_interfaces::msg::MaterialPlacementEvidence;
class ClearanceNode final : public rclcpp::Node
{
public:
  ClearanceNode() : Node("br_tower_clearance")
  {
    enable_certification_ = declare_parameter<bool>("enable_task_certification", false);
    enable_placement_ = declare_parameter<bool>("enable_placement_evidence", false);
    enable_recovery_ = declare_parameter<bool>("enable_recovery_prefix", false);
    const auto transfer_path = declare_parameter<std::string>("transfer_regions_yaml", "");
    if (!transfer_path.empty())
    {
      const auto root = YAML::LoadFile(transfer_path);
      if (!root["frame_id"] || root["frame_id"].as<std::string>() != "map" ||
          !root["measured_config"] || !root["measured_config"].as<bool>() ||
          !root["task_scope_reviewed"] || !root["task_scope_reviewed"].as<bool>())
        throw std::invalid_argument("Reviewed measured transfer regions required");
      const auto targets = root["targets"];
      if (!targets.IsSequence() || targets.size() == 0 || targets.size() > 64)
        throw std::invalid_argument("Invalid transfer target list");
      for (const auto &t : targets)
      {
        const int id = t["id"].as<int>();
        nvwa::ClearanceRegion region;
        region.min = xyz(t["min_xyz_m"]);
        region.max = xyz(t["max_xyz_m"]);
        const auto extent = region.max - region.min;
        if (id < 1 || transfer_regions_.count(id) || (extent.array() <= 0).any() ||
            (extent.array() > 1.5).any())
          throw std::invalid_argument("Invalid transfer region");
        transfer_regions_[id] = region;
      }
    }
    const auto path = declare_parameter<std::string>("regions_yaml", "");
    if (path.empty())
      throw std::invalid_argument("Measured task regions YAML required");
    auto root = YAML::LoadFile(path);
    if (root["frame_id"].as<std::string>() != "map" || !root["measured_config"].as<bool>())
      throw std::invalid_argument("Unmeasured task regions");
    if ((enable_certification_ || enable_placement_ || enable_recovery_) && (!root["task_scope_reviewed"] || !root["task_scope_reviewed"].as<bool>()))
      throw std::invalid_argument("Explicitly reviewed task scope required");
    const auto sites = root["sites"];
    if (!sites.IsSequence() || sites.size() != 8)
      throw std::invalid_argument("Eight measured regions required");
    for (const auto &s : sites)
    {
      const int id = s["id"].as<int>();
      nvwa::ClearanceRegion r;
      r.min = xyz(s["min_xyz_m"]);
      r.max = xyz(s["max_xyz_m"]);
      if (id < 1 || id > 8 || regions_.count(id) || (r.max.array() <= r.min.array()).any())
        throw std::invalid_argument("Invalid site region");
      regions_[id] = r;
      if (enable_certification_ || enable_placement_ || enable_recovery_)
      {
        Site site;
        site.origin = xyz(s["site_origin_xyz_m"]);
        site.radius = s["association_radius_m"].as<double>();
        if (!std::isfinite(site.radius) || site.radius <= 0 || site.radius > .65 ||
            (site.origin.array() < r.min.array()).any() || (site.origin.array() > r.max.array()).any())
          throw std::invalid_argument("Invalid reviewed site origin/radius");
        if (enable_placement_ || enable_recovery_)
        {
          site.placement_tol = s["placement_xy_tolerance_m"].as<double>();
          if (!std::isfinite(site.placement_tol) || site.placement_tol <= 0 || site.placement_tol > .05)
            throw std::invalid_argument("Measured placement tolerance required (0..0.05 m)");
        }
        sites_[id] = site;
      }
    }
    buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_shared<tf2_ros::TransformListener>(*buffer_);
    full_ = create_publisher<Input>("/br/vision/full_tower_layers", 10);
    health_sub_ = create_subscription<nvwa_interfaces::msg::LocalizationHealth>("/br/localization/health", 10,
                                                                                [this](nvwa_interfaces::msg::LocalizationHealth::ConstSharedPtr m)
                                                                                {
                                                                                  health_ = m;
                                                                                  health_receipt_ = std::chrono::steady_clock::now();
                                                                                  if (!healthy(now().nanoseconds()))
                                                                                  {
                                                                                    accumulators_.clear();
                                                                                    recovery_windows_.clear();
                                                                                    placement_window_.reset();
                                                                                  }
                                                                                });
    pub_ = create_publisher<Report>("/br/vision/tower_clearance_evidence", 10);
    info_ = create_subscription<sensor_msgs::msg::CameraInfo>(declare_parameter<std::string>("camera_info_topic", "/br/camera/color/camera_info"), rclcpp::SensorDataQoS(),
                                                              [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m)
                                                              {
                                                                if (m->header.frame_id.empty())
                                                                  return;
                                                                const auto it = cameras_.find(m->header.frame_id);
                                                                if (it == cameras_.end() && cameras_.size() >= 16)
                                                                  return;
                                                                if (it != cameras_.end())
                                                                {
                                                                  const auto &old = it->second;
                                                                  if (old->width != m->width || old->height != m->height || old->k != m->k || old->d != m->d ||
                                                                      old->distortion_model != m->distortion_model)
                                                                  {
                                                                    cache_.eraseFrame(m->header.frame_id);
                                                                    accumulators_.clear();
                                                                    recovery_windows_.clear();
                                                                    placement_window_.reset();
                                                                  }
                                                                }
                                                                // Different optical frames are independent calibrated streams.
                                                                cameras_[m->header.frame_id] = m;
                                                              });
    depth_ = create_subscription<Image>(declare_parameter<std::string>("aligned_depth_topic", "/br/camera/aligned_depth"), rclcpp::SensorDataQoS(),
                                        [this](Image::ConstSharedPtr m)
                                        {
                                          if (m->header.stamp.sec < 0 || m->header.stamp.nanosec >= 1000000000u)
                                            return;
                                          cache_.insert(m->header.frame_id, ns(m->header.stamp), m);
                                        });
    candidates_ = create_subscription<Input>("/br/vision/tower_layer_candidates", 10, [this](Input::ConstSharedPtr m)
                                             { check(*m); });
    if (enable_recovery_)
      recovery_pub_ = create_publisher<Input>("/br/diagnostics/recovery_prefix", 10);
    if (enable_placement_ || enable_recovery_)
      partial_ = create_subscription<Input>("/br/vision/partial_tower_candidates", 10, [this](Input::ConstSharedPtr m)
                                            { check(*m); });
    if (enable_placement_ || !transfer_regions_.empty())
    {
      placement_pub_ = create_publisher<Placement>("/br/diagnostics/material_placement_evidence", 10);
      stage_ = create_subscription<Stage>("/br/diagnostics/material_stage", 10, [this](Stage::ConstSharedPtr m)
                                          {
        const auto stamp=ns(m->header.stamp),age=now().nanoseconds()-stamp;
        if(m->header.frame_id!="map"||stamp<=last_stage_stamp_||stamp<=0||age<0||age>500000000LL||
           m->header.stamp.sec<0||m->header.stamp.nanosec>=1000000000u||!m->diagnostic_only||m->execution_authorized)return;
        last_stage_stamp_=stamp;active_stage_.reset();placement_window_.reset();last_placement_stamp_=0;
        if(m->stage!="VERIFY"||!m->mission_sequence||!m->stage_sequence||m->operation_id.empty())return;
        if(m->task=="TRANSFER"){
          if(!transfer_regions_.count(m->target_id)||m->source_item_id.empty()||m->object_index!=0||
             nvwa::taskLayerEdge(m->object)<=0)return;
          active_stage_=m;stage_receipt_=std::chrono::steady_clock::now();return;
        }
        if(!enable_placement_||m->task!="BUILD_TOWER"||
           !sites_.count(m->target_id)||m->expected_layers_bottom_to_top.empty()||
           m->expected_layers_bottom_to_top.size()!=size_t(m->object_index)+1||
           m->expected_layers_bottom_to_top.size()>3||m->expected_layers_bottom_to_top.back()!=m->object)return;
        active_stage_=m;stage_receipt_=std::chrono::steady_clock::now(); });
    }
    if (!transfer_regions_.empty())
    {
      transfer_sub_ = create_subscription<nvwa_interfaces::msg::CuboidPose>("/br/vision/cuboid_poses", 10,
                                                                            [this](nvwa_interfaces::msg::CuboidPose::ConstSharedPtr m)
                                                                            { transfer(*m); });
      transfer_fault_ = create_subscription<std_msgs::msg::String>("/br/mission/fault", 10,
                                                                   [this](std_msgs::msg::String::ConstSharedPtr)
                                                                   {transfer_faulted_=true;placement_window_.reset(); });
    }
    scale_ = declare_parameter<double>("depth_scale_16uc1_m", .001);
    if (!std::isfinite(scale_) || scale_ <= 0)
      throw std::invalid_argument("Invalid depth scale");
  }

private:
  struct Site
  {
    Eigen::Vector3d origin;
    double radius = 0, placement_tol = 0;
  };
  bool healthy(int64_t acquisition)
  {
    if (!health_ || !health_->odom_valid || !health_->global_pose_valid || health_->header.frame_id != "map" ||
        health_->header.stamp.sec < 0 || health_->header.stamp.nanosec >= 1000000000u ||
        !std::isfinite(health_->position_std_m) || health_->position_std_m < 0 || health_->position_std_m > .05 ||
        !std::isfinite(health_->yaw_std_rad) || health_->yaw_std_rad < 0 || health_->yaw_std_rad > .0872664626)
      return false;
    const auto stamp = ns(health_->header.stamp), n = now().nanoseconds();
    return stamp > 0 && stamp <= n && n - stamp <= 250000000 && std::abs(acquisition - stamp) <= 250000000 &&
           std::chrono::duration<double>(std::chrono::steady_clock::now() - health_receipt_).count() <= .25;
  }
  static int64_t ns(const builtin_interfaces::msg::Time &t) { return int64_t(t.sec) * 1000000000LL + t.nanosec; }
  static Eigen::Vector3d xyz(const YAML::Node &n)
  {
    if (!n.IsSequence() || n.size() != 3)
      throw std::invalid_argument("Invalid xyz");
    Eigen::Vector3d v(n[0].as<double>(), n[1].as<double>(), n[2].as<double>());
    if (!v.allFinite())
      throw std::invalid_argument("Nonfinite xyz");
    return v;
  }
  std::optional<nvwa::DepthFrame> decode(const Image &m)
  {
    const size_t bytes = m.encoding == "32FC1" ? 4 : m.encoding == "16UC1" ? 2
                                                                           : 0;
    if (!bytes || m.is_bigendian || !m.width || !m.height || m.width > 4096 || m.height > 4096 ||
        m.step < size_t(m.width) * bytes || m.data.size() < size_t(m.step) * m.height)
      return std::nullopt;
    nvwa::DepthFrame d;
    d.width = m.width;
    d.height = m.height;
    d.meters.resize(d.width * d.height);
    for (size_t y = 0; y < d.height; ++y)
      for (size_t x = 0; x < d.width; ++x)
      {
        const auto *p = m.data.data() + y * m.step + x * bytes;
        float z = 0;
        if (bytes == 4)
          std::memcpy(&z, p, 4);
        else
        {
          uint16_t u;
          std::memcpy(&u, p, 2);
          z = u * scale_;
        }
        d.meters[y * d.width + x] = z;
      }
    return d;
  }
  void placement(const Input &in, const std::vector<nvwa::TaskLayerEvidence> &layers, const nvwa::ClearanceWitness &w)
  {
    if (!enable_placement_ || !active_stage_ || active_stage_->task != "BUILD_TOWER")
      return;
    const auto &s = *active_stage_;
    const auto stamp = ns(in.header.stamp);
    if (in.site_id != s.target_id || stamp <= ns(s.header.stamp) || stamp <= last_placement_stamp_ ||
        std::chrono::duration<double>(std::chrono::steady_clock::now() - stage_receipt_).count() > 8.)
      return;
    last_placement_stamp_ = stamp;
    const auto &site = sites_.at(in.site_id);
    const auto &axis = in.red_axis_map;
    const auto &region = regions_.at(in.site_id);
    bool ok = healthy(stamp) && w.evaluated &&
              nvwa::checkPlacementPrefix(layers, s.expected_layers_bottom_to_top, site.origin, site.placement_tol,
                                         Eigen::Vector3d(axis.x, axis.y, axis.z), in.semantic_up_color, in.semantic_color_source, s.target_up_color);
    for (const auto &l : in.measured_layers_bottom_to_top)
    {
      if (!l.depth_surface_evaluated || !l.depth_surface_supported || l.depth_expected_samples < 30 ||
          !std::isfinite(l.depth_surface_coverage) || l.depth_surface_coverage < .8 || l.depth_surface_coverage > 1 ||
          !std::isfinite(l.depth_occlusion_ratio) || l.depth_occlusion_ratio < 0 || l.depth_occlusion_ratio > .05)
        ok = false;
    }
    for (const auto &l : layers)
      for (const auto &p : nvwa::cuboidCorners(nvwa::taskLayerEdge(l.type)))
      {
        const Eigen::Vector3d q = l.pose * p;
        if ((q.array() < region.min.array()).any() || (q.array() > region.max.array()).any() || q.z() + .04 > region.max.z())
          ok = false;
      }
    const Eigen::Vector3d red = layers.empty() || layers.back().type != "top200" ? Eigen::Vector3d(0, 0, 1) : Eigen::Vector3d(axis.x, axis.y, axis.z);
    nvwa::ClearanceWitness combined;
    if (ok)
      combined = placement_window_.add(w, layers, red, stamp * 1e-9);
    else
      placement_window_.reset();
    ok = ok && combined.all_samples_free;
    Placement out;
    out.header = in.header;
    out.first_evidence_header = in.header;
    if (ok)
      out.first_evidence_header.stamp = rclcpp::Time(
          int64_t(std::llround(placement_window_.firstStamp() * 1e9)), get_clock()->get_clock_type());
    out.mission_sequence = s.mission_sequence;
    out.operation_id = s.operation_id;
    out.stage_sequence = s.stage_sequence;
    out.target_id = s.target_id;
    out.object = s.object;
    out.source_item_id = s.source_item_id;
    out.independently_verified = ok;
    out.destination_verified = ok;
    placement_pub_->publish(out);
  }
  // Single unambiguous cuboid only, in a separately reviewed transfer region.
  // Source identity is the frozen allocation, not a visually identified object.
  void transfer(const nvwa_interfaces::msg::CuboidPose &m)
  {
    if (transfer_faulted_ || !active_stage_ || active_stage_->task != "TRANSFER")
      return;
    const auto &s = *active_stage_;
    const auto t = ns(m.header.stamp);
    const auto age = now().nanoseconds() - t;
    if (m.header.stamp.sec < 0 || m.header.stamp.nanosec >= 1000000000u || t <= ns(s.header.stamp) ||
        t <= last_placement_stamp_ || age < 0 || age > 500000000LL ||
        std::chrono::duration<double>(std::chrono::steady_clock::now() - stage_receipt_).count() > 8.)
      return;
    last_placement_stamp_ = t;
    Placement out;
    out.header = m.header;
    out.header.frame_id = "map";
    out.first_evidence_header = out.header;
    out.mission_sequence = s.mission_sequence;
    out.operation_id = s.operation_id;
    out.stage_sequence = s.stage_sequence;
    out.target_id = s.target_id;
    out.object = s.object;
    out.source_item_id = s.source_item_id;
    auto reject = [&]()
    {placement_window_.reset();placement_pub_->publish(out); };
    const std::string type = m.class_id == 0 ? "block350_red" : m.class_id == 1 ? "block350_blue"
                                                            : m.class_id == 2   ? "top200"
                                                                                : "";
    const double edge = nvwa::taskLayerEdge(type);
    const auto camera_it = cameras_.find(m.header.frame_id);
    const auto camera = camera_it == cameras_.end() ? Info::ConstSharedPtr{} : camera_it->second;
    if (type != s.object || edge <= 0 || !m.pose_valid || m.frame_detection_count != 1 ||
        !std::isfinite(m.detection_confidence) || m.detection_confidence < .8 || m.detection_confidence > 1 ||
        !std::isfinite(m.reprojection_rmse_px) || m.reprojection_rmse_px < 0 || m.reprojection_rmse_px > 3 ||
        !healthy(t) || !camera || camera->header.frame_id != m.header.frame_id ||
        std::any_of(camera->d.begin(), camera->d.end(), [](double d)
                    { return !std::isfinite(d) || std::abs(d) > 1e-9; }))
    {
      reject();
      return;
    }
    const auto entry = cache_.nearest(m.header.frame_id, t, 0);
    if (!entry || entry->value->width != camera->width || entry->value->height != camera->height)
    {
      reject();
      return;
    }
    const auto d = decode(*entry->value);
    if (!d)
    {
      reject();
      return;
    }
    Eigen::Isometry3d camera_map = Eigen::Isometry3d::Identity(), camera_object = Eigen::Isometry3d::Identity();
    try
    {
      const auto tf = buffer_->lookupTransform(m.header.frame_id, "map", rclcpp::Time(m.header.stamp, get_clock()->get_clock_type()),
                                               rclcpp::Duration::from_seconds(.02));
      const auto &q = tf.transform.rotation;
      const auto &p = tf.transform.translation;
      Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
      if (!rot.coeffs().allFinite() || std::abs(rot.norm() - 1.) > .01)
      {
        reject();
        return;
      }
      camera_map.linear() = rot.normalized().toRotationMatrix();
      camera_map.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    }
    catch (const tf2::TransformException &)
    {
      reject();
      return;
    }
    const auto &q = m.pose.pose.orientation;
    const auto &p = m.pose.pose.position;
    Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
    if (!rot.coeffs().allFinite() || std::abs(rot.norm() - 1.) > .01)
    {
      reject();
      return;
    }
    camera_object.linear() = rot.normalized().toRotationMatrix();
    camera_object.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    nvwa::TaskLayerEvidence layer;
    layer.type = type;
    layer.pose = camera_map.inverse() * camera_object;
    const auto g = nvwa::layerGeometry(layer.pose, edge);
    const auto &region = transfer_regions_.at(s.target_id);
    if (!g || g->tilt_rad > .0872664626 || std::abs(g->bottom.z() - region.min.z()) > .025)
    {
      reject();
      return;
    }
    for (const auto &corner : nvwa::cuboidCorners(edge))
    {
      const Eigen::Vector3d v = layer.pose * corner;
      if ((v.head<2>().array() - .02 < region.min.head<2>().array()).any() ||
          (v.head<2>().array() + .02 > region.max.head<2>().array()).any() ||
          v.z() < region.min.z() - .005 || v.z() + .04 > region.max.z())
      {
        reject();
        return;
      }
    }
    const nvwa::CameraIntrinsics K{camera->k[0], camera->k[4], camera->k[2], camera->k[5]};
    const auto surface = nvwa::checkDepthSurface(*d, K, camera_object, edge);
    if (!surface.supported)
    {
      reject();
      return;
    }
    for (int k = 0; k < 6; ++k)
      if (surface.faces[k].supported)
        layer.depth_faces |= uint8_t(1u << k);
    if (!(layer.depth_faces & 0x0f))
    {
      reject();
      return;
    }
    const std::vector<nvwa::TaskLayerEvidence> layers{layer};
    const auto w = nvwa::checkTaskClearance(region, layers, *d, K, camera_map);
    const auto combined = placement_window_.add(w, layers, Eigen::Vector3d::UnitZ(), t * 1e-9);
    out.independently_verified = out.destination_verified = combined.all_samples_free;
    if (out.independently_verified)
      out.first_evidence_header.stamp = rclcpp::Time(
          int64_t(std::llround(placement_window_.firstStamp() * 1e9)), get_clock()->get_clock_type());
    placement_pub_->publish(out);
  }
  struct RecoveryWindow
  {
    nvwa::ClearanceAccumulator clearance{.5};
    int64_t last = 0;
  };
  void recovery(const Input &in, const std::vector<nvwa::TaskLayerEvidence> &layers, const nvwa::ClearanceWitness &w)
  {
    if (!enable_recovery_ || !sites_.count(in.site_id) || in.header.frame_id != "map" ||
        in.header.stamp.sec < 0 || in.header.stamp.nanosec >= 1000000000u)
      return;
    const int64_t t = ns(in.header.stamp), age = now().nanoseconds() - t;
    if (t <= 0 || age < 0 || age > 500000000LL)
      return;
    auto &window = recovery_windows_[in.site_id];
    if (t <= window.last)
      return;
    const auto &site = sites_.at(in.site_id);
    const auto &region = regions_.at(in.site_id);
    std::vector<std::string> observed;
    for (const auto &l : layers)
      observed.push_back(l.type);
    const bool top = !observed.empty() && observed.back() == "top200";
    const auto &a = in.red_axis_map;
    const Eigen::Vector3d red(a.x, a.y, a.z);
    bool ok = healthy(t) && w.evaluated &&
              nvwa::checkPlacementPrefix(layers, observed, site.origin, site.placement_tol, red,
                                         in.semantic_up_color, in.semantic_color_source, top ? in.semantic_up_color : "");
    for (const auto &m : in.measured_layers_bottom_to_top)
      if (!m.depth_surface_evaluated || !m.depth_surface_supported || m.depth_expected_samples < 30 ||
          !std::isfinite(m.depth_surface_coverage) || m.depth_surface_coverage < .8 || m.depth_surface_coverage > 1 ||
          !std::isfinite(m.depth_occlusion_ratio) || m.depth_occlusion_ratio < 0 || m.depth_occlusion_ratio > .05)
        ok = false;
    for (const auto &l : layers)
      for (const auto &p : nvwa::cuboidCorners(nvwa::taskLayerEdge(l.type)))
      {
        const Eigen::Vector3d q = l.pose * p;
        if ((q.array() < region.min.array()).any() || (q.array() > region.max.array()).any() || q.z() + .04 > region.max.z())
          ok = false;
      }
    Input result = in;
    result.evidence_origin = "recovery_prefix_diagnostic";
    result.task_exterior_verified = false;
    result.task_clearance_verified = false;
    result.first_evidence_header = in.header;
    result.expected_layers_bottom_to_top.clear();
    window.last = t;
    if (!ok)
    {
      window.clearance.reset();
      recovery_pub_->publish(result);
      return;
    }
    const auto combined = window.clearance.add(w, layers, top ? red : Eigen::Vector3d(0, 0, 1), t * 1e-9);
    if (combined.all_samples_free)
    {
      result.first_evidence_header.stamp = rclcpp::Time(
          int64_t(std::llround(window.clearance.firstStamp() * 1e9)), get_clock()->get_clock_type());
      result.task_exterior_verified = result.task_clearance_verified = true;
      result.verified_site_origin_map.x = site.origin.x();
      result.verified_site_origin_map.y = site.origin.y();
      result.verified_site_origin_map.z = site.origin.z();
      result.verified_site_radius_m = site.radius;
      for (auto &l : result.measured_layers_bottom_to_top)
        l.task_exterior_observed = true;
    }
    recovery_pub_->publish(result);
  }
  void check(const Input &in)
  {
    Report out;
    out.header = in.header;
    out.site_id = in.site_id;
    out.source_camera_frame = in.source_camera_frame;
    auto reject = [&](const std::string &reason)
    {
      accumulators_.erase(in.site_id);
      out.reason = reason;
      pub_->publish(out);
      if (in.header.frame_id == "map" && in.header.stamp.sec >= 0 && in.header.stamp.nanosec < 1000000000u && ns(in.header.stamp) <= now().nanoseconds() && now().nanoseconds() - ns(in.header.stamp) <= 500000000LL)
      {
        placement(in, {}, {});
        recovery(in, {}, {});
      }
    };
    if (in.header.frame_id != "map" || in.site_id != in.tower_id || !regions_.count(in.site_id) ||
        (in.evidence_origin != "pose_assembly_candidate" && ((!enable_placement_ && !enable_recovery_) || in.evidence_origin != "partial_assembly_candidate")) || !in.known_site || !in.camera_to_map_tf_verified ||
        in.header.stamp.sec < 0 || in.header.stamp.nanosec >= 1000000000u)
    {
      reject("INVALID_CANDIDATE");
      return;
    }
    const auto age = (now().nanoseconds() - ns(in.header.stamp)) * 1e-9;
    if (age < 0 || age > .5)
    {
      reject("STALE_CANDIDATE");
      return;
    }
    const auto camera_it = cameras_.find(in.source_camera_frame);
    const auto camera = camera_it == cameras_.end() ? Info::ConstSharedPtr{} : camera_it->second;
    if (!camera || camera->header.frame_id != in.source_camera_frame ||
        std::any_of(camera->d.begin(), camera->d.end(), [](double d)
                    { return !std::isfinite(d) || std::abs(d) > 1e-9; }))
    {
      reject("RECTIFIED_CAMERA_REQUIRED");
      return;
    }
    // Exact acquisition only. A nearby moving-camera depth frame is not proof of free space.
    const auto entry = cache_.nearest(in.source_camera_frame, ns(in.header.stamp), 0);
    if (!entry || entry->value->width != camera->width || entry->value->height != camera->height)
    {
      reject("NO_EXACT_DEPTH");
      return;
    }
    auto d = decode(*entry->value);
    if (!d)
    {
      reject("INVALID_DEPTH");
      return;
    }
    Eigen::Isometry3d camera_map = Eigen::Isometry3d::Identity();
    try
    {
      const auto tf = buffer_->lookupTransform(in.source_camera_frame, "map",
                                               rclcpp::Time(in.header.stamp, get_clock()->get_clock_type()), rclcpp::Duration::from_seconds(.02));
      const auto &q = tf.transform.rotation;
      const auto &p = tf.transform.translation;
      Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
      if (!rot.coeffs().allFinite() || std::abs(rot.norm() - 1) > .05)
      {
        reject("INVALID_TF");
        return;
      }
      camera_map.linear() = rot.normalized().toRotationMatrix();
      camera_map.translation() = Eigen::Vector3d(p.x, p.y, p.z);
    }
    catch (const tf2::TransformException &)
    {
      reject("TF_UNAVAILABLE");
      return;
    }
    std::vector<nvwa::TaskLayerEvidence> layers;
    for (const auto &m : in.measured_layers_bottom_to_top)
    {
      nvwa::TaskLayerEvidence l;
      l.type = m.class_name;
      l.confidence = m.confidence;
      l.reprojection_px = m.reprojection_rmse_px;
      const auto &q = m.object_pose_map.orientation;
      const auto &p = m.object_pose_map.position;
      Eigen::Quaterniond rot(q.w, q.x, q.y, q.z);
      if (!rot.coeffs().allFinite() || std::abs(rot.norm() - 1) > .05)
      {
        reject("INVALID_LAYER_POSE");
        return;
      }
      l.pose.linear() = rot.normalized().toRotationMatrix();
      l.pose.translation() = Eigen::Vector3d(p.x, p.y, p.z);
      for (int k = 0; k < 6; ++k)
        if ((m.depth_face_supported_mask & (1u << k)) && m.depth_face_expected_samples[k] >= 30 &&
            std::isfinite(m.depth_face_coverage[k]) && m.depth_face_coverage[k] >= .8 && m.depth_face_coverage[k] <= 1 &&
            std::isfinite(m.depth_face_occlusion_ratio[k]) && m.depth_face_occlusion_ratio[k] >= 0 && m.depth_face_occlusion_ratio[k] <= .05)
          l.depth_faces |= uint8_t(1u << k);
      layers.push_back(l);
    }
    nvwa::CameraIntrinsics K{camera->k[0], camera->k[4], camera->k[2], camera->k[5]};
    // Independently recheck the actual aligned depth for every model surface.
    // Upstream masks alone cannot establish current visible geometry.
    for (auto &l : layers)
    {
      const auto surface = nvwa::checkDepthSurface(*d, K, camera_map * l.pose, nvwa::taskLayerEdge(l.type));
      uint8_t measured = 0;
      if (surface.supported)
        for (int k = 0; k < 6; ++k)
          if (surface.faces[k].supported)
            measured |= uint8_t(1u << k);
      l.depth_faces &= measured;
    }
    const auto w = nvwa::checkTaskClearance(regions_.at(in.site_id), layers, *d, K, camera_map);
    out.sampled = w.sampled;
    out.excluded_model = w.excluded_model;
    out.free_samples = w.free;
    out.unknown_samples = w.unknown;
    out.evaluated = w.evaluated;
    out.all_samples_free = w.all_samples_free;
    out.reason = w.all_samples_free ? "SAMPLED_CLEARANCE_ONLY" : "CLEARANCE_UNKNOWN";
    pub_->publish(out);
    placement(in, layers, w);
    recovery(in, layers, w);
    if (!enable_certification_ || in.evidence_origin != "pose_assembly_candidate")
      return;
    if (!healthy(ns(in.header.stamp)))
    {
      accumulators_.clear();
      return;
    }
    const auto &site = sites_.at(in.site_id);
    const auto &axis = in.red_axis_map;
    Eigen::Vector3d red(axis.x, axis.y, axis.z);
    const auto geometry = nvwa::checkTaskTower(layers, site.origin, site.radius, red, in.semantic_up_color, in.semantic_color_source);
    if (!geometry.valid || in.upward_top_color != in.semantic_up_color)
    {
      accumulators_.erase(in.site_id);
      return;
    }
    // The reviewed region must contain every observed block, with the upper
    // clearance margin remaining inside it. Do not certify arbitrary tiny ROIs.
    const auto &region = regions_.at(in.site_id);
    for (const auto &l : layers)
      for (const auto &p : nvwa::cuboidCorners(nvwa::taskLayerEdge(l.type)))
      {
        const Eigen::Vector3d q = l.pose * p;
        if ((q.array() < region.min.array()).any() || (q.array() > region.max.array()).any() ||
            q.z() + .04 > region.max.z())
        {
          accumulators_.erase(in.site_id);
          return;
        }
      }
    for (const auto &l : in.measured_layers_bottom_to_top)
      if (!l.depth_surface_supported || !l.depth_surface_evaluated)
      {
        accumulators_.erase(in.site_id);
        return;
      }
    const auto accumulated = accumulators_[in.site_id].add(w, layers, red, ns(in.header.stamp) * 1e-9);
    Report merged = out;
    merged.sampled = accumulated.sampled;
    merged.excluded_model = accumulated.excluded_model;
    merged.free_samples = accumulated.free;
    merged.unknown_samples = accumulated.unknown;
    merged.evaluated = accumulated.evaluated;
    merged.all_samples_free = accumulated.all_samples_free;
    merged.reason = merged.all_samples_free ? "BOUNDED_TASK_SAMPLES_FREE" : "MULTIVIEW_CLEARANCE_PENDING";
    pub_->publish(merged);
    if (!accumulated.all_samples_free)
      return;
    Input certified = in;
    certified.evidence_origin = "task_exterior_v2";
    certified.first_evidence_header.frame_id = "map";
    certified.first_evidence_header.stamp = rclcpp::Time(int64_t(std::llround(accumulators_.at(in.site_id).firstStamp() * 1e9)), get_clock()->get_clock_type());
    certified.task_exterior_verified = true;
    certified.task_clearance_verified = true;
    certified.verified_site_origin_map.x = site.origin.x();
    certified.verified_site_origin_map.y = site.origin.y();
    certified.verified_site_origin_map.z = site.origin.z();
    certified.verified_site_radius_m = site.radius;
    certified.expected_layers_bottom_to_top.clear();
    for (auto &l : certified.measured_layers_bottom_to_top)
    {
      l.task_exterior_observed = true;
      certified.expected_layers_bottom_to_top.push_back(l.class_name);
    }
    // Names are observed stack order, NOT the commanded build target.
    // Downstream verifier owns rule checks; reference builder owns goal matching.
    full_->publish(certified);
  }
  bool enable_certification_ = false, enable_placement_ = false, enable_recovery_ = false, transfer_faulted_ = false;
  std::map<int, nvwa::ClearanceRegion> transfer_regions_;
  rclcpp::Subscription<nvwa_interfaces::msg::CuboidPose>::SharedPtr transfer_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr transfer_fault_;
  std::map<int, RecoveryWindow> recovery_windows_;
  rclcpp::Publisher<Input>::SharedPtr recovery_pub_;
  Stage::ConstSharedPtr active_stage_;
  int64_t last_stage_stamp_ = 0, last_placement_stamp_ = 0;
  std::chrono::steady_clock::time_point stage_receipt_{};
  nvwa::ClearanceAccumulator placement_window_{.5};
  rclcpp::Publisher<Placement>::SharedPtr placement_pub_;
  rclcpp::Subscription<Stage>::SharedPtr stage_;
  rclcpp::Subscription<Input>::SharedPtr partial_;
  std::map<int, Site> sites_;
  std::map<int, nvwa::ClearanceAccumulator> accumulators_;
  nvwa_interfaces::msg::LocalizationHealth::ConstSharedPtr health_;
  std::chrono::steady_clock::time_point health_receipt_{};
  rclcpp::Subscription<nvwa_interfaces::msg::LocalizationHealth>::SharedPtr health_sub_;
  rclcpp::Publisher<Input>::SharedPtr full_;
  double scale_ = .001;
  std::map<int, nvwa::ClearanceRegion> regions_;
  nvwa::AcquisitionCache<Image::ConstSharedPtr> cache_{16};
  std::map<std::string, Info::ConstSharedPtr> cameras_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<Report>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_;
  rclcpp::Subscription<Image>::SharedPtr depth_;
  rclcpp::Subscription<Input>::SharedPtr candidates_;
};
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  try
  {
    rclcpp::spin(std::make_shared<ClearanceNode>());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(rclcpp::get_logger("br_tower_clearance"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
