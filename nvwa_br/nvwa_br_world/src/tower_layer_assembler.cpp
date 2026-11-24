#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <nvwa_interfaces/msg/top_face_observation.hpp>
#include <nvwa_interfaces/msg/tower_layer_evidence_array.hpp>
#include <nvwa_common/tower_layer_assembler.hpp>
#include <nvwa_common/tower_view_coverage.hpp>
#include <nvwa_common/top_color_evidence.hpp>
#include <nvwa_interfaces/msg/tower_view_coverage.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <yaml-cpp/yaml.h>
#include <chrono>
#include <map>
#include <set>
#include <tuple>
#include <memory>
using Pose=nvwa_interfaces::msg::CuboidPose;
using Face=nvwa_interfaces::msg::TopFaceObservation;
using Output=nvwa_interfaces::msg::TowerLayerEvidenceArray;
class LayerAssembler final:public rclcpp::Node {
  using Key=std::tuple<std::string,int32_t,uint32_t>;
  struct Frame {
    std_msgs::msg::Header header;
    std::chrono::steady_clock::time_point arrival;
    std::map<int,std::vector<nvwa::FrameLayer>> sites;
    bool invalid=false;
    uint32_t expected_count=0;
    std::set<uint32_t> received;
    std::map<uint32_t,Face> faces;
    std::map<uint32_t,geometry_msgs::msg::Pose> camera_poses;
    std::set<uint32_t> ambiguous_faces;
  };
public:
  LayerAssembler():Node("br_tower_layer_assembler"){
    auto path=declare_parameter<std::string>("field_yaml","");
    auto root=YAML::LoadFile(path);
    auto rows=root["tower_sites"];
    if(!root["frame_id"]||root["frame_id"].as<std::string>()!="map"||
       !rows||!rows.IsSequence()||rows.size()!=8)
      throw std::runtime_error("Eight measured map-frame tower sites required");
    std::vector<nvwa::TowerSite> sites;
    for(const auto& row:rows){
      auto xyz=row["xyz_m"];
      if(!xyz||!xyz.IsSequence()||xyz.size()!=3)throw std::runtime_error("Invalid tower site");
      nvwa::TowerSite s;s.id=row["id"].as<int>();
      s.xyz=Eigen::Vector3d(xyz[0].as<double>(),xyz[1].as<double>(),xyz[2].as<double>());
      s.association_radius_m=row["association_radius_m"]?row["association_radius_m"].as<double>():.65;
      if(!std::isfinite(s.association_radius_m))throw std::runtime_error("Invalid radius");
      sites.push_back(s);
    }
    tracker_=std::make_unique<nvwa::SiteTowerTracker>(sites);
    buffer_=std::make_shared<tf2_ros::Buffer>(get_clock());
    listener_=std::make_shared<tf2_ros::TransformListener>(*buffer_);
    pub_=create_publisher<Output>("/br/vision/tower_layer_candidates",10);
    partial_pub_=create_publisher<Output>("/br/vision/partial_tower_candidates",10);
    coverage_pub_=create_publisher<nvwa_interfaces::msg::TowerViewCoverage>("/br/vision/tower_view_coverage",10);
    sub_=create_subscription<Pose>("/br/vision/cuboid_poses",50,
      [this](Pose::ConstSharedPtr m){receive(*m);});
    face_sub_=create_subscription<Face>("/br/vision/top_face_observations",50,
      [this](Face::ConstSharedPtr m){receiveFace(*m);});
    timer_=create_wall_timer(std::chrono::milliseconds(20),[this]{flush();});
  }
private:
  void receiveFace(const Face& m){
    if(m.class_id!=2||m.header.frame_id.empty()||
       m.header.stamp.sec<0||m.header.stamp.nanosec>=1000000000u||
       (m.header.stamp.sec==0&&m.header.stamp.nanosec==0)||m.detection_index>=100||
       m.red_face_hypotheses.size()!=1)return;
    const auto age=(now()-rclcpp::Time(m.header.stamp,get_clock()->get_clock_type())).seconds();
    if(age<-.05||age>.5)return;
    Key key{m.header.frame_id,m.header.stamp.sec,m.header.stamp.nanosec};
    if(closed_.count(key)||(!frames_.count(key)&&frames_.size()>=32))return;
    auto [it,inserted]=frames_.try_emplace(key);
    auto& f=it->second;
    if(inserted){f.header=m.header;f.arrival=std::chrono::steady_clock::now();}
    if(f.ambiguous_faces.count(m.detection_index))return;
    auto old=f.faces.find(m.detection_index);
    if(old!=f.faces.end()){
      f.faces.erase(old);f.ambiguous_faces.insert(m.detection_index);return;
    }
    f.faces.emplace(m.detection_index,m);
  }
  void receive(const Pose& m){
    if(m.header.frame_id.empty()||m.header.stamp.sec<0||
       (m.header.stamp.sec==0&&m.header.stamp.nanosec==0)||
       m.header.stamp.nanosec>=1000000000u)return;
    const auto age=(now()-rclcpp::Time(m.header.stamp,get_clock()->get_clock_type())).seconds();
    if(age<-.05||age>.5)return;
    Key key{m.header.frame_id,m.header.stamp.sec,m.header.stamp.nanosec};
    if(closed_.count(key))return;
    if(!frames_.count(key)&&frames_.size()>=32)return;
    auto [it,inserted]=frames_.try_emplace(key);
    auto& f=it->second;
    if(inserted){f.header=m.header;f.arrival=std::chrono::steady_clock::now();}
    if(f.invalid)return;
    if(m.frame_detection_count==0||m.frame_detection_count>100||
       m.detection_index>=m.frame_detection_count||
       (f.expected_count!=0&&f.expected_count!=m.frame_detection_count)||
       !f.received.insert(m.detection_index).second){f.invalid=true;return;}
    f.expected_count=m.frame_detection_count;
    geometry_msgs::msg::PoseStamped input;input.header=m.header;input.pose=m.pose.pose;
    geometry_msgs::msg::PoseStamped mapped;
    const auto& iq=input.pose.orientation;
    Eigen::Quaterniond original(iq.w,iq.x,iq.y,iq.z);
    if(!m.pose_valid||!original.coeffs().allFinite()||std::abs(original.norm()-1)>.05){
      f.invalid=true;return;
    }
    try{mapped=buffer_->transform(input,"map",tf2::durationFromSec(.02));}
    catch(const tf2::TransformException&){f.invalid=true;return;}
    const auto& p=mapped.pose.position;const auto& q=mapped.pose.orientation;
    Eigen::Vector3d xyz(p.x,p.y,p.z);
    Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
    if(!xyz.allFinite()||!rot.coeffs().allFinite()||std::abs(rot.norm()-1)>.05){
      f.invalid=true;return;
    }
    nvwa::FrameLayer layer;
    layer.detection_index=m.detection_index;layer.class_id=m.class_id;
    layer.map_object.translation()=xyz;layer.map_object.linear()=rot.normalized().toRotationMatrix();
    layer.confidence=m.detection_confidence;layer.reprojection_px=m.reprojection_rmse_px;
    layer.surface_evaluated=m.depth_surface_evaluated;
    layer.surface_samples=m.depth_expected_samples;
    layer.surface_coverage=m.depth_surface_coverage;
    layer.surface_occlusion=m.depth_occlusion_ratio;
    layer.surface_rmse_m=m.depth_surface_rmse_m;
    layer.depth_supported=m.depth_surface_evaluated&&m.depth_surface_supported&&
      m.depth_expected_samples>=30&&std::isfinite(layer.surface_coverage)&&
      layer.surface_coverage>=.8&&layer.surface_coverage<=1&&
      std::isfinite(layer.surface_occlusion)&&layer.surface_occlusion>=0&&
      layer.surface_occlusion<=.05&&std::isfinite(layer.surface_rmse_m)&&
      layer.surface_rmse_m>=0&&layer.surface_rmse_m<=.02;
    layer.face_samples=m.depth_face_expected_samples;
    layer.face_coverage=m.depth_face_coverage;layer.face_occlusion=m.depth_face_occlusion_ratio;
    for(int i=0;i<6;++i)if((m.depth_face_supported_mask&(1u<<i))&&
      layer.face_samples[i]>=30&&std::isfinite(layer.face_coverage[i])&&
      layer.face_coverage[i]>=.8&&layer.face_coverage[i]<=1&&
      std::isfinite(layer.face_occlusion[i])&&layer.face_occlusion[i]>=0&&layer.face_occlusion[i]<=.05)
      layer.face_supported_mask|=uint8_t(1u<<i);
    const auto upright=nvwa::uprightLayer(layer);
    if(!upright){f.invalid=true;return;}
    const auto site=tracker_->siteFor(upright->map_object.translation());
    if(!site){f.invalid=true;return;}
    auto& group=f.sites[*site];
    if(group.size()>=3){f.invalid=true;return;}
    group.push_back(layer);
    if(m.class_id==2)f.camera_poses.emplace(m.detection_index,m.pose.pose);
  }
  void flush(){
    auto t=std::chrono::steady_clock::now();
    for(auto it=closed_.begin();it!=closed_.end();){
      if(t-it->second>std::chrono::seconds(2))it=closed_.erase(it);else ++it;
    }
    for(auto it=frames_.begin();it!=frames_.end();){
      const auto& f=it->second;
      const bool complete=f.expected_count>0&&f.received.size()==f.expected_count;
      bool waiting_face=false;
      for(const auto& group:f.sites)for(const auto& layer:group.second)
        if(layer.class_id==2&&!f.faces.count(layer.detection_index))waiting_face=true;
      if(!f.invalid&&(!complete||waiting_face)&&t-f.arrival<std::chrono::milliseconds(350)){++it;continue;}
      const auto age=(now()-rclcpp::Time(f.header.stamp,get_clock()->get_clock_type())).seconds();
      if(!f.invalid&&complete&&age>=-.05&&age<=.5)for(const auto& site:tracker_->sites()){
        auto group=f.sites.find(site.id);if(group==f.sites.end())continue;
        auto result=nvwa::assembleTowerFrame(site,group->second,.045,.06,.0872664626,false);
        if(!result.geometry_consistent)continue;
        Output out;out.header=f.header;out.header.frame_id="map";
        out.source_camera_frame=f.header.frame_id;
        out.tower_id=site.id;out.site_id=site.id;out.known_site=true;
        out.camera_to_map_tf_verified=true;
        out.evidence_origin="pose_assembly_candidate";
        // All reported detections arrived, but detection completeness is not visibility proof.
        // Never publish these candidates on full_tower_layers.
        out.complete_visible_area=false;out.top_surface_horizontal_verified=false;
        out.upward_top_color_measured=false;out.upward_top_color="UNKNOWN";
        const auto& top=result.layers.back();
        auto face=f.faces.find(top.observation.detection_index);
        out.semantic_up_color="UNKNOWN";out.semantic_color_source="UNKNOWN";
        nvwa::TopColorEvidence semantic;
        auto original=f.camera_poses.find(top.observation.detection_index);
        const auto raw=std::find_if(group->second.begin(),group->second.end(),[&](const auto& l){return l.detection_index==top.observation.detection_index;});
        if(top.observation.class_id==2&&top.observation.depth_supported&&face!=f.faces.end()&&original!=f.camera_poses.end()&&raw!=group->second.end()){
          const auto& a=original->second;const auto& b=face->second.camera_pose.pose;
          const Eigen::Vector3d pa(a.position.x,a.position.y,a.position.z),pb(b.position.x,b.position.y,b.position.z);
          const Eigen::Quaterniond qa(a.orientation.w,a.orientation.x,a.orientation.y,a.orientation.z);
          const Eigen::Quaterniond qb(b.orientation.w,b.orientation.x,b.orientation.y,b.orientation.z);
          // Reject a same-ID message carrying a different camera pose.
          if(pa.allFinite()&&pb.allFinite()&&qa.coeffs().allFinite()&&qb.coeffs().allFinite()&&
             std::abs(qa.norm()-1)<.05&&std::abs(qb.norm()-1)<.05&&
             (pa-pb).norm()<.001&&std::abs(qa.normalized().dot(qb.normalized()))>.99999){
            // Color and mixed-face direction indices still refer to the raw detector pose.
            semantic=nvwa::inferTopColorEvidence(raw->map_object.linear(),
              raw->face_supported_mask,face->second.face_colors,face->second.face_confidences,
              face->second.mixed_red_direction_faces,face->second.red_face_hypotheses);
          }
        }
        if(semantic.valid){
          out.semantic_up_color=semantic.color;out.semantic_color_source=semantic.source;
          out.red_axis_map.x=semantic.red_axis_map.x();out.red_axis_map.y=semantic.red_axis_map.y();out.red_axis_map.z=semantic.red_axis_map.z();
          out.upward_top_color=semantic.color;
          out.top_surface_horizontal_verified=semantic.source=="DIRECT_TOP_FACE";
          out.upward_top_color_measured=out.top_surface_horizontal_verified&&semantic.color!="MIXED";
        }
        for(const auto& l:result.layers){
          nvwa_interfaces::msg::TowerLayerMeasurement m;
          m.class_name=l.observation.class_id==0?"block350_red":
            l.observation.class_id==1?"block350_blue":"top200";
          m.center_map_m.x=l.geometry.center.x();m.center_map_m.y=l.geometry.center.y();
          m.center_map_m.z=l.geometry.center.z();
          m.half_extent_m=l.geometry.edge_m/2;m.confidence=l.observation.confidence;
          m.reprojection_rmse_px=l.observation.reprojection_px;
          m.rgbd_depth_verified=false;m.all_faces_observed=false;
          m.depth_surface_evaluated=l.observation.surface_evaluated;
          m.depth_surface_supported=l.observation.depth_supported;
          m.depth_expected_samples=l.observation.surface_samples;
          m.depth_surface_coverage=l.observation.surface_coverage;
          m.depth_occlusion_ratio=l.observation.surface_occlusion;
          m.depth_surface_rmse_m=l.observation.surface_rmse_m;
          m.depth_face_supported_mask=l.observation.face_supported_mask;
          m.depth_face_expected_samples=l.observation.face_samples;
          m.depth_face_coverage=l.observation.face_coverage;
          m.depth_face_occlusion_ratio=l.observation.face_occlusion;
          const auto& pose=l.observation.map_object;
          const Eigen::Quaterniond rotation(pose.linear());
          m.object_pose_map.position.x=pose.translation().x();
          m.object_pose_map.position.y=pose.translation().y();
          m.object_pose_map.position.z=pose.translation().z();
          m.object_pose_map.orientation.x=rotation.x();
          m.object_pose_map.orientation.y=rotation.y();
          m.object_pose_map.orientation.z=rotation.z();
          m.object_pose_map.orientation.w=rotation.w();
          m.tilt_rad=l.geometry.tilt_rad;
          m.support_estimate_valid=l.support.has_value();
          if(l.support){
            m.offset_from_lower_m.x=l.support->offset_xy.x();
            m.offset_from_lower_m.y=l.support->offset_xy.y();
            m.vertical_gap_m=l.support->vertical_gap_m;
            m.offset_from_lower_m.z=l.support->vertical_gap_m;
            m.projected_overlap_m2=l.support->overlap_m2;
            m.projected_support_ratio=l.support->support_ratio;
          }
          out.measured_layers_bottom_to_top.push_back(m);
        }
        const auto& base=result.layers.front().observation.map_object;
        const Eigen::Quaterniond q(base.linear());
        auto& p=out.tower_pose_map.pose;
        p.position.x=base.translation().x();p.position.y=base.translation().y();p.position.z=base.translation().z();
        p.orientation.x=q.x();p.orientation.y=q.y();p.orientation.z=q.z();p.orientation.w=q.w();
        for(int i=0;i<6;++i)out.tower_pose_map.covariance[7*i]=1.;
        if(top.observation.class_id!=2){
          out.evidence_origin="partial_assembly_candidate";partial_pub_->publish(out);
          view_accumulators_[site.id].reset();view_anchors_.erase(site.id);continue;
        }
        pub_->publish(out);
        // Obtain the camera origin in map at this same acquisition, not latest TF.
        geometry_msgs::msg::PoseStamped camera, camera_map;
        camera.header=f.header;camera.pose.orientation.w=1.;
        try{camera_map=buffer_->transform(camera,"map",tf2::durationFromSec(.02));}
        catch(const tf2::TransformException&){view_accumulators_[site.id].reset();continue;}
        nvwa::TowerView view;
        view.stamp=rclcpp::Time(f.header.stamp,get_clock()->get_clock_type()).seconds();
        const auto& cp=camera_map.pose.position;view.camera=Eigen::Vector3d(cp.x,cp.y,cp.z);
        for(const auto& l:result.layers)view.layers.push_back({l.observation.class_id,l.geometry.center,
          l.observation.map_object.linear(),l.observation.face_supported_mask});
        if(out.upward_top_color_measured)view.directly_measured_up=out.upward_top_color;
        if(semantic.valid){view.semantic_up=semantic.color;view.semantic_source=semantic.source;view.red_axis_map=semantic.red_axis_map;}
        auto coverage=view_accumulators_[site.id].add(view);
        if(!coverage.valid)continue;
        if(coverage.frames==1){
          auto& anchors=view_anchors_[site.id];anchors.clear();
          for(const auto& l:out.measured_layers_bottom_to_top)anchors.push_back(l.object_pose_map);
        }
        nvwa_interfaces::msg::TowerViewCoverage report;
        report.header=out.header;report.site_id=site.id;
        report.first_observation_header.frame_id="map";
        report.first_observation_header.stamp=rclcpp::Time(static_cast<int64_t>(std::llround(coverage.first_stamp*1e9)),get_clock()->get_clock_type());
        report.frame_count=coverage.frames;report.distinct_view_count=coverage.views;
        report.accumulated_face_masks=coverage.masks;report.anchor_object_poses_map=view_anchors_[site.id];
        for(const auto& l:out.measured_layers_bottom_to_top)report.layer_classes.push_back(l.class_name);
        report.directly_measured_up_color=coverage.directly_measured_up;
        report.semantic_up_color=coverage.semantic_up;report.semantic_color_source=coverage.semantic_source;
        if(coverage.red_axis_map){report.red_axis_map.x=coverage.red_axis_map->x();report.red_axis_map.y=coverage.red_axis_map->y();report.red_axis_map.z=coverage.red_axis_map->z();}
        report.candidate_valid=true;report.reason=coverage.reason;coverage_pub_->publish(report);
      }
      closed_[it->first]=t;it=frames_.erase(it);
    }
  }
  std::map<int,nvwa::TowerViewAccumulator> view_accumulators_;
  std::map<int,std::vector<geometry_msgs::msg::Pose>> view_anchors_;
  rclcpp::Publisher<nvwa_interfaces::msg::TowerViewCoverage>::SharedPtr coverage_pub_;
  std::map<Key,Frame> frames_;
  std::map<Key,std::chrono::steady_clock::time_point> closed_;
  std::unique_ptr<nvwa::SiteTowerTracker> tracker_;
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::shared_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Publisher<Output>::SharedPtr pub_,partial_pub_;
  rclcpp::Subscription<Pose>::SharedPtr sub_;
  rclcpp::Subscription<Face>::SharedPtr face_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<LayerAssembler>());}
  catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("layer_assembler"),"%s",e.what());rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
