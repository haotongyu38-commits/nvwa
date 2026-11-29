#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_interfaces/msg/top_face_observation.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <nvwa_common/tower_tracks.hpp>
#include <nvwa_common/top_consensus.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>
namespace {
std::vector<nvwa::TowerSite> readSites(const std::string& path) {
  if(path.empty()) throw std::invalid_argument("Provide measured official field_yaml");
  const auto root=YAML::LoadFile(path);
  const auto entries=root["tower_sites"];
  if(!entries || !entries.IsSequence() || entries.size()!=8)
    throw std::invalid_argument("Require exactly eight verified tower site locations");
  std::vector<nvwa::TowerSite> sites;
  for(const auto& s:entries) {
    const auto xyz=s["xyz_m"];
    if(!xyz || !xyz.IsSequence()||xyz.size()!=3)
      throw std::invalid_argument("Each tower requires xyz_m 3-vector");
    nvwa::TowerSite site;
    site.id=s["id"].as<int>();
    site.xyz=Eigen::Vector3d(xyz[0].as<double>(),xyz[1].as<double>(),xyz[2].as<double>());
    site.association_radius_m=s["association_radius_m"]?
      s["association_radius_m"].as<double>():0.65;
    sites.push_back(site);
  }
  return sites;
}
double stampSeconds(const builtin_interfaces::msg::Time& time) {
  return double(time.sec)+double(time.nanosec)*1e-9;
}
std::string blockName(int cls) {
  switch(cls) {
    case 0:return "block350_red";
    case 1:return "block350_blue";
    case 2:return "top200";
    default:return "UNKNOWN";
  }
}
}
class BRTowerWorld : public rclcpp::Node {
public:
  BRTowerWorld():Node("br_tower_world") {
    const auto field=declare_parameter<std::string>("field_yaml","");
    auto sites=readSites(field);
    const auto maxDist=declare_parameter<double>("max_block_distance_m",.18);
    const auto ttl=declare_parameter<double>("block_ttl_s",2.0);
    const auto hits=declare_parameter<int>("min_hits",3);
    top_consensus_=std::make_unique<nvwa::TopOrientationConsensus>(
      declare_parameter<int>("top_confirmation_frames",3),
      declare_parameter<double>("top_ttl_s",1.0),
      declare_parameter<double>("top_min_confidence",0.7));
    tracker_=std::make_unique<nvwa::SiteTowerTracker>(std::move(sites),maxDist,ttl,hits);
    buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_=std::make_shared<tf2_ros::TransformListener>(*buffer_);
    pub_=create_publisher<nvwa_interfaces::msg::TowerState>("/br/world/tower_candidates",10);
    sub_=create_subscription<nvwa_interfaces::msg::CuboidPose>(
      "/br/vision/cuboid_poses",10,
      [this](nvwa_interfaces::msg::CuboidPose::ConstSharedPtr m){onPose(*m);});
    top_sub_=create_subscription<nvwa_interfaces::msg::TopFaceObservation>(
      "/br/vision/top_face_observations",10,
      [this](nvwa_interfaces::msg::TopFaceObservation::ConstSharedPtr m){onTop(*m);});
  }
private:
  void onTop(const nvwa_interfaces::msg::TopFaceObservation& m) {
    if(!m.valid || m.class_id!=2 || m.header.frame_id.empty() ||
       m.orientation=="UNKNOWN")return;
    geometry_msgs::msg::PoseStamped origin;
    origin.header=m.header;
    origin.pose=m.camera_pose.pose;
    geometry_msgs::msg::PoseStamped mapped;
    try {mapped=buffer_->transform(origin,"map",tf2::durationFromSec(0.02));}
    catch(const tf2::TransformException&) {return;}
    const Eigen::Vector3d xyz(mapped.pose.position.x,
                               mapped.pose.position.y,mapped.pose.position.z);
    const auto site=tracker_->siteFor(xyz);
    if(!site)return;
    top_consensus_->observe(*site,m.orientation,
                            stampSeconds(m.header.stamp),m.confidence,m.header.frame_id);
  }
  void onPose(const nvwa_interfaces::msg::CuboidPose& m) {
    if(!m.pose_valid){
      if(m.class_id==255&&!m.header.frame_id.empty()){
        const auto removed=tracker_->invalidateCamera(m.header.frame_id);
        const auto top_removed=top_consensus_->invalidateCamera(m.header.frame_id);
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,
          "Invalidated camera %s tracks=%zu top_states=%zu",
          m.header.frame_id.c_str(),removed,top_removed);
      }
      return;
    }
    if(m.header.frame_id.empty() || m.reprojection_rmse_px>8 ||
       m.detection_confidence<0.5f)return;
    geometry_msgs::msg::PoseStamped input;
    input.header=m.header;
    input.pose=m.pose.pose;
    geometry_msgs::msg::PoseStamped transformed;
    try {
      transformed=buffer_->transform(input,"map",tf2::durationFromSec(0.02));
    }catch(const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,
        "Cannot associate cuboid to tower without map TF: %s",e.what());
      return;
    }
    const auto& p=transformed.pose.position;
    nvwa::BlockDetection detection;
    detection.map_xyz=Eigen::Vector3d(p.x,p.y,p.z);
    detection.class_id=int(m.class_id);
    detection.score=m.detection_confidence;
    detection.stamp_s=stampSeconds(m.header.stamp);
    detection.camera_frame=m.header.frame_id;
    auto item=tracker_->observe(detection);
    if(!item)return;
    const auto blocks=tracker_->confirmed(item->tower_id,detection.stamp_s);
    if(blocks.empty())return;
    nvwa_interfaces::msg::TowerState out;
    out.header=m.header;
    out.header.frame_id="map";
    out.tower_id=item->tower_id;
    out.site_id=item->tower_id;
    out.top_orientation="UNKNOWN";
    // This is a provisional top-local color orientation, not absolute global yaw.
    const auto top=top_consensus_->stable(item->tower_id,detection.stamp_s);
    if(top)out.top_orientation=top->orientation;
    out.verified=false;           // Partial structure is NOT a completed tower
    out.state_version=0;          // Version assigned only by verified world snapshot
    for(const auto& block:blocks)out.layers_bottom_to_top.push_back(blockName(block.class_id));
    // Publish a candidate location, not an authoritative tower pose.
    const auto& anchor=blocks.front().xyz;
    out.observed_pose.pose.position.x=anchor.x();
    out.observed_pose.pose.position.y=anchor.y();
    out.observed_pose.pose.position.z=anchor.z();
    out.observed_pose.pose.orientation.w=1.0;
    for(int i=0;i<6;++i)out.observed_pose.covariance[7*i]=1.0;
    pub_->publish(out);
  }
  std::unique_ptr<nvwa::SiteTowerTracker> tracker_;
  std::unique_ptr<nvwa::TopOrientationConsensus> top_consensus_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<nvwa_interfaces::msg::CuboidPose>::SharedPtr sub_;
  rclcpp::Subscription<nvwa_interfaces::msg::TopFaceObservation>::SharedPtr top_sub_;
  rclcpp::Publisher<nvwa_interfaces::msg::TowerState>::SharedPtr pub_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<BRTowerWorld>());}
  catch(const std::exception& e){std::cerr<<"Tower world refused startup: "<<e.what()<<"\n";
    rclcpp::shutdown();return 1;}
  rclcpp::shutdown();
}
