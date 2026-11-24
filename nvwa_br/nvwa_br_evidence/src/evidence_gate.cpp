#include <rclcpp/rclcpp.hpp>
#include <nvwa_common/tower_evidence.hpp>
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
    if(in.header.frame_id!="map"||in.tower_id<1||in.tower_id>8||
       in.tower_id!=in.site_id||in.header.stamp.sec<=0||
       !in.known_site||!in.camera_to_map_tf_verified||
       !in.complete_visible_area||!in.top_surface_horizontal_verified||
       !in.upward_top_color_measured ||
       (in.upward_top_color!="RED_UP"&&in.upward_top_color!="BLUE_UP")||
       in.evidence_origin.empty())return;
    const auto& names=in.expected_layers_bottom_to_top;
    if(names.empty()||names.back()!="top200"||
       in.measured_layers_bottom_to_top.size()!=names.size())return;
    std::vector<nvwa::LayerEvidence> layers;
    layers.reserve(names.size());
    for(const auto& m:in.measured_layers_bottom_to_top){
      layers.push_back({m.class_name,m.center_map_m.x,m.center_map_m.y,
        m.center_map_m.z,m.half_extent_m,m.confidence,
        m.reprojection_rmse_px,m.rgbd_depth_verified,m.all_faces_observed});
    }
    auto checked=nvwa::checkTowerEvidence(layers,names);
    if(!checked.valid)return;
    const auto& q=in.tower_pose_map.pose.orientation;
    const auto& p=in.tower_pose_map.pose.position;
    const double norm=q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w;
    if(!std::isfinite(norm)||std::abs(norm-1.0)>0.1||
       !std::isfinite(p.x)||!std::isfinite(p.y)||!std::isfinite(p.z))return;
    Output out;
    out.header=in.header;
    out.state.header=in.header;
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
