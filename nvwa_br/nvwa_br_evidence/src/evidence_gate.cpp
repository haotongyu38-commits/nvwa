#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/tower_evidence.hpp>
#include <nvwa_common/task_tower_evidence.hpp>
#include <nvwa_interfaces/msg/tower_layer_evidence_array.hpp>
#include <nvwa_interfaces/msg/tower_verification_evidence.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>
#include <vector>
using Input=nvwa_interfaces::msg::TowerLayerEvidenceArray;
using Output=nvwa_interfaces::msg::TowerVerificationEvidence;
class EvidenceGate final:public rclcpp::Node {
public:
  EvidenceGate():Node("br_evidence_gate"){
    out_=create_publisher<Output>("/br/world/tower_verification_evidence",10);
    sub_=create_subscription<Input>("/br/vision/full_tower_layers",10,
      [this](Input::ConstSharedPtr m){onEvidence(*m);});
  }
private:
  void onEvidence(const Input& in){
    if(in.header.frame_id!="map"||in.tower_id<1||in.tower_id>8||in.tower_id!=in.site_id||
       in.header.stamp.sec<0||in.header.stamp.nanosec>=1000000000u||
       !in.known_site||!in.camera_to_map_tf_verified||in.evidence_origin.empty())return;
    const double age=(now()-rclcpp::Time(in.header.stamp,get_clock()->get_clock_type())).seconds();
    if(age<-.05||age>.5)return;
    const auto& names=in.expected_layers_bottom_to_top;
    if(names.empty()||names.back()!="top200"||in.measured_layers_bottom_to_top.size()!=names.size())return;
    nvwa::TowerEvidenceCheck checked;
    if(in.evidence_origin=="task_exterior_v2"){
      if(!in.task_exterior_verified||!in.task_clearance_verified||in.first_evidence_header.frame_id!="map"||
         in.first_evidence_header.stamp.sec<0||in.first_evidence_header.stamp.nanosec>=1000000000u)return;
      const auto duration=(rclcpp::Time(in.header.stamp)-rclcpp::Time(in.first_evidence_header.stamp)).seconds();
      if(duration<0||duration>2.001)return;
      std::vector<nvwa::TaskLayerEvidence> layers;
      for(size_t i=0;i<names.size();++i){
        const auto& m=in.measured_layers_bottom_to_top[i];
        if(m.class_name!=names[i]||!m.task_exterior_observed||!m.depth_surface_supported||!m.depth_surface_evaluated)return;
        nvwa::TaskLayerEvidence l;l.type=m.class_name;l.confidence=m.confidence;l.reprojection_px=m.reprojection_rmse_px;
        const auto& p=m.object_pose_map.position;const auto& q=m.object_pose_map.orientation;
        Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
        if(!rot.coeffs().allFinite()||std::abs(rot.norm()-1)>.05)return;
        l.pose.linear()=rot.normalized().toRotationMatrix();l.pose.translation()=Eigen::Vector3d(p.x,p.y,p.z);
        for(int k=0;k<6;++k)if((m.depth_face_supported_mask&(1u<<k))&&m.depth_face_expected_samples[k]>=30&&
           std::isfinite(m.depth_face_coverage[k])&&m.depth_face_coverage[k]>=.8&&m.depth_face_coverage[k]<=1&&
           std::isfinite(m.depth_face_occlusion_ratio[k])&&m.depth_face_occlusion_ratio[k]>=0&&m.depth_face_occlusion_ratio[k]<=.05)
          l.depth_faces|=uint8_t(1u<<k);
        layers.push_back(l);
      }
      const auto& site=in.verified_site_origin_map;
      const auto& axis=in.red_axis_map;
      auto v=nvwa::checkTaskTower(layers,Eigen::Vector3d(site.x,site.y,site.z),in.verified_site_radius_m,
        Eigen::Vector3d(axis.x,axis.y,axis.z),in.semantic_up_color,in.semantic_color_source);
      if(!v.valid||in.upward_top_color!=in.semantic_up_color)return;
      checked.valid=true;checked.min_confidence=v.confidence;checked.max_reprojection_px=v.max_reprojection_px;
    }else{
      if(!in.complete_visible_area||!in.top_surface_horizontal_verified||!in.upward_top_color_measured||
         (in.upward_top_color!="RED_UP"&&in.upward_top_color!="BLUE_UP"))return;
      std::vector<nvwa::LayerEvidence> layers;
      for(const auto& m:in.measured_layers_bottom_to_top)
        layers.push_back({m.class_name,m.center_map_m.x,m.center_map_m.y,m.center_map_m.z,m.half_extent_m,
          m.confidence,m.reprojection_rmse_px,m.rgbd_depth_verified,m.all_faces_observed});
      checked=nvwa::checkTowerEvidence(layers,names);
      if(!checked.valid)return;
    }
    const auto& q=in.tower_pose_map.pose.orientation;
    const auto& p=in.tower_pose_map.pose.position;
    const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if(!std::isfinite(norm)||std::abs(norm-1.0)>0.1||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return;
    Output out;
    out.header=in.header;
    out.first_evidence_header=in.evidence_origin=="task_exterior_v2"?in.first_evidence_header:in.header;
    out.state.header=in.header;
    out.state.first_evidence_header=out.first_evidence_header;
    out.state.tower_id=in.tower_id;out.state.site_id=in.site_id;
    out.state.layers_bottom_to_top=names;
    out.state.top_orientation=in.upward_top_color;
    out.state.observed_pose=in.tower_pose_map;
    out.state.confidence=static_cast<float>(checked.min_confidence);
    out.state.state_version=0;out.state.verified=false;
    out.all_layers_visible=true;
    out.geometry_consistent=true;
    out.coordinate_frame_verified=true;
    out.top_semantics_verified=true;
    // For V2 this means the configured sampled task region, not continuous free space.
    out.occlusion_free=true;
    out.reprojection_rmse_px=static_cast<float>(checked.max_reprojection_px);
    out.evidence_source=in.evidence_origin;
    out_->publish(out);
  }
  rclcpp::Publisher<Output>::SharedPtr out_;
  rclcpp::Subscription<Input>::SharedPtr sub_;
};
int main(int argc,char**argv){
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<EvidenceGate>());
  rclcpp::shutdown();
}
