#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/tower_verification_evidence.hpp>
#include <nvwa_interfaces/msg/tower_state.hpp>
#include <nvwa_common/tower_rules.hpp>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <map>
#include <deque>
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using Evidence=nvwa_interfaces::msg::TowerVerificationEvidence;
using State=nvwa_interfaces::msg::TowerState;

static nvwa::TowerRulebook loadRules(const std::string& filename) {
  if(filename.empty())throw std::runtime_error("Verified rules_yaml required");
  YAML::Node root=YAML::LoadFile(filename);
  if(!root["approved"] || !root["approved"].as<bool>() ||
     !root["source_document"] || root["source_document"].as<std::string>().empty() ||
     !root["source_revision"] || root["source_revision"].as<std::string>().empty())
    throw std::runtime_error("Rulebook must be checked against an identified official revision");
  nvwa::TowerRulebook rulebook(true);
  auto table=root["rules"];
  if(!table || !table.IsSequence() || table.size()==0)
    throw std::runtime_error("No verified tower patterns");
  for(const auto& row:table) {
    nvwa::TowerRule rule;
    rule.id=row["id"].as<std::string>();
    for(const auto& layer:row["layers_bottom_to_top"])
      rule.layers.push_back(layer.as<std::string>());
    if(row["allowed_top_directions"])
      for(const auto& dir:row["allowed_top_directions"])
        rule.allowed_top_directions.insert(dir.as<std::string>());
    rulebook.add(std::move(rule));
  }
  return rulebook;
}
class TowerVerifier:public rclcpp::Node {
public:
  TowerVerifier():Node("br_tower_verifier"),
    rulebook_(loadRules(declare_parameter<std::string>("rules_yaml",""))) {
    min_confidence_=declare_parameter<double>("min_evidence_confidence",0.80);
    max_rmse_=declare_parameter<double>("max_reprojection_rmse_px",4.0);
    confirmations_=declare_parameter<int>("required_consistent_frames",3);
    max_age_=declare_parameter<double>("max_evidence_age_s",0.5);
    if(!std::isfinite(max_age_)||max_age_<=0||!std::isfinite(min_confidence_)||
       min_confidence_<0.8||min_confidence_>1||!std::isfinite(max_rmse_)||max_rmse_<=0)
      throw std::runtime_error("Invalid evidence thresholds");
    if(confirmations_<3)throw std::runtime_error("Require >=3 independent observations");
    publisher_=create_publisher<State>("/br/tower/observed",10);
    rejected_=create_publisher<State>("/br/tower/rejected_observation",10);
    reference_sub_=create_subscription<State>("/br/tower/finished_reference",10,
      [this](State::ConstSharedPtr msg){onReference(*msg);});
    subscription_=create_subscription<Evidence>("/br/world/tower_verification_evidence",10,
      [this](Evidence::ConstSharedPtr msg){handle(*msg);});
    RCLCPP_INFO(get_logger(),"Tower verifier enabled with %zu identified rule patterns",
                rulebook_.size());
  }
private:
  static double time(const builtin_interfaces::msg::Time& t) {
    return double(t.sec)+double(t.nanosec)*1e-9;
  }
  void onReference(const State& s) {
    if(!s.verified || s.header.frame_id!="map" ||
       s.tower_id<1 || s.tower_id>8 || s.site_id!=s.tower_id || s.state_version==0 ||
       s.top_orientation=="UNKNOWN" || s.layers_bottom_to_top.empty())return;
    nvwa::TowerEvidence evidence;
    evidence.tower_id=s.tower_id;
    evidence.layers=s.layers_bottom_to_top;
    evidence.top_direction=s.top_orientation;
    evidence.confidence=s.confidence;
    evidence.pose_valid=true;
    evidence.geometry_valid=true;
    evidence.top_direction_frame_verified=true;
    if(rulebook_.classify(evidence,min_confidence_).decision!=nvwa::RuleDecision::MATCHED)
      return;
    auto it=references_.find(s.tower_id);
    if(it!=references_.end() && s.state_version<=it->second.state_version)return;
    references_[s.tower_id]=s;
    history_.erase(s.tower_id);
  }
  void handle(const Evidence& e) {
    const State& s=e.state;
    const double age=now().seconds()-time(e.header.stamp);
    const double first=time(e.first_evidence_header.stamp),last_stamp=time(e.header.stamp);
    const bool trusted=e.first_evidence_header.frame_id=="map"&&first>0&&first<=last_stamp&&last_stamp-first<=2.5&&
      e.header.stamp.nanosec<1000000000u&&e.first_evidence_header.stamp.nanosec<1000000000u&&std::isfinite(age) && age>=-0.05 && age<=max_age_ &&e.header.frame_id=="map" && s.header.frame_id=="map" &&
      s.tower_id>=1 && s.tower_id<=8 && s.site_id==s.tower_id &&
      time(e.header.stamp)>0 &&
      std::abs(time(e.header.stamp)-time(s.header.stamp))<.08 &&
      e.all_layers_visible && e.geometry_consistent &&
      e.coordinate_frame_verified && e.top_semantics_verified &&
      e.occlusion_free && !s.layers_bottom_to_top.empty() &&
      (s.top_orientation=="RED_UP"||s.top_orientation=="BLUE_UP"||s.top_orientation=="MIXED") &&
      std::isfinite(s.confidence) && s.confidence>=min_confidence_ && s.confidence<=1.0 &&
      std::isfinite(e.reprojection_rmse_px) &&
      e.reprojection_rmse_px>=0 && e.reprojection_rmse_px<=max_rmse_;
    if(!trusted) {history_.erase(s.tower_id);State rejected=s;rejected.verified=false;rejected_->publish(rejected);return;}
    nvwa::TowerEvidence semantic;
    semantic.tower_id=s.tower_id;semantic.confidence=s.confidence;
    semantic.layers=s.layers_bottom_to_top;
    semantic.top_direction=s.top_orientation;
    semantic.pose_valid=true;
    semantic.geometry_valid=true;
    semantic.top_direction_frame_verified=true;
    const auto match=rulebook_.classify(semantic,min_confidence_);
    // Do NOT auto-certify an unknown sequence or a flipped/noncanonical state.
    // A separate trusted reference-based anomaly verifier is needed for that.
    // For opponent tampering a VERIFIED observation can differ from every legal
    // arrangement. Compare against an independently completed tower baseline.
    // Never infer a complete tower merely from the short-lived world candidates.
    const auto reference=references_.find(s.tower_id);
    const bool rule_valid=match.decision==nvwa::RuleDecision::MATCHED;
    const bool reference_aware_anomaly=
       reference!=references_.end() &&
       s.layers_bottom_to_top.size()==reference->second.layers_bottom_to_top.size() &&
       time(e.first_evidence_header.stamp)>time(reference->second.header.stamp) &&
       !s.layers_bottom_to_top.empty() &&
       s.top_orientation!="UNKNOWN" &&
       e.top_semantics_verified && e.coordinate_frame_verified &&
       e.all_layers_visible && e.geometry_consistent;
    if(!rule_valid && !reference_aware_anomaly) {
      history_.erase(s.tower_id);
      State rejected=s;rejected.verified=false;rejected_->publish(rejected);return;
    }
    auto& last=history_[s.tower_id];
    std::string signature=(rule_valid?match.rule_id:"ALTERED_FULL_TOWER");
    for(const auto& layer:s.layers_bottom_to_top)signature+=":"+layer;
    signature+=":"+s.top_orientation;
    double timestamp=time(e.header.stamp);
    if(timestamp<=last.timestamp)return;
    if(signature!=last.signature || timestamp-last.timestamp>0.5) {
      last.signature=signature;last.starts.clear();
    }
    last.starts.push_back(e.first_evidence_header);
    while(last.starts.size()>static_cast<size_t>(confirmations_))last.starts.pop_front();
    last.timestamp=timestamp;
    if(last.starts.size()<static_cast<size_t>(confirmations_))return;
    State out=s;
    out.first_evidence_header=*std::min_element(last.starts.begin(),last.starts.end(),[](const auto& a,const auto& b){return time(a.stamp)<time(b.stamp);});
    out.verified=true;
    out.state_version=0; // monitor owns official version numbers
    publisher_->publish(out);
  }
  struct Confirm {std::string signature;double timestamp=0;std::deque<std_msgs::msg::Header> starts;};
  nvwa::TowerRulebook rulebook_;
  double min_confidence_=0.8,max_rmse_=4,max_age_=0.5;
  int confirmations_=3;
  std::map<int,Confirm> history_;
  std::map<int,State> references_;
  rclcpp::Publisher<State>::SharedPtr publisher_,rejected_;
  rclcpp::Subscription<Evidence>::SharedPtr subscription_;
  rclcpp::Subscription<State>::SharedPtr reference_sub_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<TowerVerifier>());}
  catch(const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("br_tower_verifier"),"Verifier disabled: %s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
