#include <rclcpp/rclcpp.hpp>
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <nvwa_interfaces/msg/cuboid_pose.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <nvwa_common/vision_frame_tracker.hpp>
#include <chrono>
#include <set>
#include <optional>
#include <limits>
#include <cstdint>
#include <utility>
#include <nvwa_common/geometry.hpp>
#include <nvwa_common/rgbd.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <nvwa_common/frame_age_gate.hpp>
#include <nvwa_common/depth_surface.hpp>
#include <nvwa_common/face_corner_fit.hpp>
#include <nvwa_common/corner_matcher.hpp>
#include <nvwa_common/pose_fusion.hpp>
#include <nvwa_common/pose_hypothesis.hpp>
#include <map>
#include <opencv2/calib3d.hpp>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <memory>
#include <string>
#include <vector>
using Keypoints=nvwa_interfaces::msg::CuboidKeypoints;
using Image=sensor_msgs::msg::Image;
using CameraInfo=sensor_msgs::msg::CameraInfo;
class BRPoseFusion final : public rclcpp::Node {
 public:
  BRPoseFusion():Node("br_pose_fusion") {
    const std::string key_topic=declare_parameter<std::string>(
      "keypoints_topic","/br/vision/cuboid_keypoints");
    const std::string info_topic=declare_parameter<std::string>(
      "camera_info_topic","/br/camera/color/camera_info");
    const std::string depth_topic=declare_parameter<std::string>(
      "aligned_depth_topic","/br/camera/aligned_depth");
    max_age_=declare_parameter<double>("max_depth_age_s",0.020);
    depth_scale_=declare_parameter<double>("depth_scale_16uc1_m",0.001);
    max_reproj_=declare_parameter<double>("max_reprojection_rmse_px",3.0);
    if(!std::isfinite(max_reproj_)||max_reproj_<=0)throw std::invalid_argument("Invalid reprojection threshold");
    if(!std::isfinite(max_age_)||max_age_<0||max_age_>.1||!std::isfinite(depth_scale_)||depth_scale_<=0)throw std::invalid_argument("Invalid depth timing or scale");
    rich_pub_=create_publisher<nvwa_interfaces::msg::CuboidPose>(
      "/br/vision/cuboid_poses",10);
    pose_pub_=create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/br/vision/cuboid_pose",10);
    state_pub_=create_publisher<std_msgs::msg::String>(
      "/br/vision/cuboid_pose_quality",10);
    pose_frame_pub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/diagnostics/cuboid_pose_frame_status",10);
    camera_timeout_s_=declare_parameter<double>("camera_timeout_s",0.35);
    keypoint_frame_timeout_s_=declare_parameter<double>("keypoint_frame_timeout_s",0.15);
    if(!std::isfinite(camera_timeout_s_)||camera_timeout_s_<=0||camera_timeout_s_>2||
       !std::isfinite(keypoint_frame_timeout_s_)||keypoint_frame_timeout_s_<=0||keypoint_frame_timeout_s_>1)
      throw std::invalid_argument("Invalid visual invalidation timeout");
    diagnose_=declare_parameter<bool>("publish_hypothesis_diagnostics",true);
    if(diagnose_)hypothesis_pub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/br/diagnostics/pnp_hypotheses",10);
    info_sub_=create_subscription<CameraInfo>(info_topic,rclcpp::SensorDataQoS(),
      [this](CameraInfo::ConstSharedPtr m){onCameraInfo(*m);});
    depth_sub_=create_subscription<Image>(depth_topic,rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr m){onDepth(m);});
    key_sub_=create_subscription<Keypoints>(key_topic,10,
      [this](Keypoints::ConstSharedPtr m){onKeypoints(*m);});
    const auto frame_status_topic=declare_parameter<std::string>("frame_status_topic","/br/diagnostics/cuboid_frame_status");
    frame_status_sub_=create_subscription<diagnostic_msgs::msg::DiagnosticArray>(frame_status_topic,10,
      [this](diagnostic_msgs::msg::DiagnosticArray::ConstSharedPtr m){onFrameStatus(*m);});
    frame_timer_=create_wall_timer(std::chrono::milliseconds(50),[this]{watchdog();});
    pose_stats_pub_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/diagnostics/cuboid_pose_stats",10);
    pose_stats_timer_=create_wall_timer(std::chrono::seconds(1),[this]{publishPoseStats();});
    RCLCPP_INFO(get_logger(),"BR C++ RGB-D cuboid pose estimation ready (frame invalidation enabled)");
  }
 private:
  void status(const std::string& value) {
    std_msgs::msg::String s;s.data=value;state_pub_->publish(s);
  }
  using FrameKey=nvwa::VisionFrameKey;
  struct PendingFrame {std_msgs::msg::Header header;uint64_t sequence=0;int64_t deadline_steady_ns=0;};
  struct CameraWatch {
    std_msgs::msg::Header header;
    uint64_t sequence=0,valid_pose_frames_total=0,rate_window_valid=0;
    int64_t last_steady_ns=0,rate_window_start_steady_ns=0;
    double effective_observation_fps=0;
    bool invalidated=false;
  };
  static int64_t steadyNs(){
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static void updateEffectiveRate(CameraWatch& watch,int64_t steady){
    if(!watch.rate_window_start_steady_ns){watch.rate_window_start_steady_ns=steady;return;}
    const auto elapsed=steady-watch.rate_window_start_steady_ns;
    if(elapsed>=1000000000LL){
      watch.effective_observation_fps=double(watch.rate_window_valid)*1e9/double(elapsed);
      watch.rate_window_valid=0;watch.rate_window_start_steady_ns=steady;
    }
  }
  void publishPoseStats(){
    const auto steady=steadyNs();
    diagnostic_msgs::msg::DiagnosticArray out;out.header.stamp=now();
    for(auto& entry:camera_watch_){
      auto& watch=entry.second;updateEffectiveRate(watch,steady);
      diagnostic_msgs::msg::DiagnosticStatus s;s.name="br_pose_fusion/camera_stats";
      s.hardware_id=entry.first;s.level=watch.invalidated?s.WARN:s.OK;
      s.message=watch.invalidated?"INVALIDATED":"RUNNING";
      auto add=[&](const std::string& key,const std::string& value){
        diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=value;s.values.push_back(std::move(v));
      };
      add("valid_pose_frames_total",std::to_string(watch.valid_pose_frames_total));
      add("effective_observation_fps",std::to_string(watch.effective_observation_fps));
      add("last_acquisition_stamp_ns",std::to_string(stampNs(watch.header.stamp)));
      add("camera_age_ms",std::to_string(double(steady-watch.last_steady_ns)*1e-6));
      add("invalidated",watch.invalidated?"true":"false");
      out.status.push_back(std::move(s));
    }
    pose_stats_pub_->publish(out);
  }
  static std::string field(const diagnostic_msgs::msg::DiagnosticStatus& s,const std::string& key){
    for(const auto& v:s.values)if(v.key==key)return v.value;
    return {};
  }
  void publishFrameEvent(const std_msgs::msg::Header& h,const std::string& event,uint64_t sequence,
      uint32_t expected,uint32_t processed,uint32_t valid,uint32_t rejected){
    diagnostic_msgs::msg::DiagnosticArray out;out.header=h;
    diagnostic_msgs::msg::DiagnosticStatus s;s.name="br_pose_fusion/frame";s.hardware_id=h.frame_id;
    s.level=event=="POSE_FRAME_COMPLETE"?s.OK:s.WARN;
    s.message=event;
    auto add=[&](const std::string& key,const std::string& value){
      diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=value;s.values.push_back(std::move(v));
    };
    add("frame_sequence",std::to_string(sequence));
    add("expected_detection_count",std::to_string(expected));
    add("processed_detection_count",std::to_string(processed));
    add("valid_pose_count",std::to_string(valid));
    add("rejected_detection_count",std::to_string(rejected));
    add("event_time_ns",std::to_string(now().nanoseconds()));
    auto watch=camera_watch_.find(h.frame_id);
    if(watch!=camera_watch_.end()){
      add("valid_pose_frames_total",std::to_string(watch->second.valid_pose_frames_total));
      add("effective_observation_fps",std::to_string(watch->second.effective_observation_fps));
    }
    out.status.push_back(std::move(s));pose_frame_pub_->publish(out);
  }
  void publishInvalid(const Keypoints& m,const std::string& reason){
    nvwa_interfaces::msg::CuboidPose out;
    out.header=m.header;out.detection_index=m.detection_index;out.frame_detection_count=m.frame_detection_count;
    out.class_id=m.class_id;out.detection_confidence=m.confidence;out.bbox=m.bbox;
    out.pose_valid=false;out.quality=reason;
    out.reprojection_rmse_px=std::numeric_limits<float>::quiet_NaN();
    out.measured_corner_rmse_m=std::numeric_limits<float>::quiet_NaN();
    out.depth_time_offset_ms=std::numeric_limits<float>::quiet_NaN();
    rich_pub_->publish(out);status(reason);
  }
  void publishFrameInvalid(const std_msgs::msg::Header& h,const std::string& reason,uint64_t sequence=0,
      uint32_t expected=0,uint32_t processed=0,uint32_t valid=0,uint32_t rejected=0){
    auto watch=camera_watch_.find(h.frame_id);if(watch!=camera_watch_.end())watch->second.invalidated=true;
    nvwa_interfaces::msg::CuboidPose out;
    out.header=h;out.class_id=255;out.detection_index=0;out.frame_detection_count=0;
    out.pose_valid=false;out.quality=reason;
    out.detection_confidence=std::numeric_limits<float>::quiet_NaN();
    out.reprojection_rmse_px=std::numeric_limits<float>::quiet_NaN();
    out.measured_corner_rmse_m=std::numeric_limits<float>::quiet_NaN();
    out.depth_time_offset_ms=std::numeric_limits<float>::quiet_NaN();
    rich_pub_->publish(out);status(reason);
    publishFrameEvent(h,reason,sequence,expected,processed,valid,rejected);
  }
  void cancelPendingForCamera(const std::string& frame,int64_t cutoff_ns){
    for(auto it=pending_frames_.begin();it!=pending_frames_.end();){
      if(it->first.first==frame&&it->first.second<=cutoff_ns){
        finalized_frames_.insert(it->first);tracker_.erase(it->first);frame_headers_.erase(it->first);
        it=pending_frames_.erase(it);
      }else ++it;
    }
  }
  void onDepth(Image::ConstSharedPtr m){
    if(!m)return;
    const auto stamp=stampNs(m->header.stamp);
    if(!m->header.frame_id.empty()&&stamp>0&&m->header.stamp.sec>=0&&
       m->header.stamp.nanosec<1000000000u){
      const auto age_state=nvwa::classifyFrameAge(stamp,now().nanoseconds(),350000000LL);
      if(age_state==nvwa::FrameAgeState::Invalid){status("INVALID_DEPTH_TIMESTAMP");return;}
      if(age_state==nvwa::FrameAgeState::Stale){status("STALE_DEPTH_TIMESTAMP");return;}
      if(age_state==nvwa::FrameAgeState::Future){
        cancelPendingForCamera(m->header.frame_id,stamp);
        publishFrameInvalid(m->header,"FUTURE_DEPTH_TIMESTAMP");return;
      }
    }
    if(m->header.frame_id.empty()||stamp<=0||m->header.stamp.sec<0||m->header.stamp.nanosec>=1000000000u||
       m->width==0||m->height==0||m->width>4096||m->height>4096||m->is_bigendian||
       (m->encoding!="16UC1"&&m->encoding!="32FC1")){
      if(!m->header.frame_id.empty()){
        cancelPendingForCamera(m->header.frame_id,stamp);
        publishFrameInvalid(m->header,"INVALID_DEPTH_FRAME");
      }
      return;
    }
    const size_t bytes=m->encoding=="32FC1"?4u:2u;
    if(m->step<size_t(m->width)*bytes||m->data.size()<size_t(m->step)*m->height){
      cancelPendingForCamera(m->header.frame_id,stamp);
      publishFrameInvalid(m->header,"INVALID_DEPTH_FRAME");return;
    }
    if(!depth_cache_.insert(m->header.frame_id,stamp,CachedDepth{m,{},false}))status("DUPLICATE_DEPTH_FRAME");
  }
  void onFrameStatus(const diagnostic_msgs::msg::DiagnosticArray& m){
    const diagnostic_msgs::msg::DiagnosticStatus* source=nullptr;
    for(const auto& s:m.status)if(s.name=="br_tensorrt_pose/frame"){source=&s;break;}
    if(!source||m.header.frame_id.empty())return;
    const int64_t acquisition=stampNs(m.header.stamp);
    const auto count_text=field(*source,"detection_count");
    const auto seq_text=field(*source,"frame_sequence");
    const auto completed_text=field(*source,"inference_completed_ns");
    uint32_t count=0;uint64_t sequence=0;int64_t completed=0;
    try{
      if(count_text.empty()||seq_text.empty()||completed_text.empty())throw std::invalid_argument("missing frame status field");
      size_t cp=0,sp=0,tp=0;
      const auto c=std::stoul(count_text,&cp);
      const auto q=std::stoull(seq_text,&sp);
      const auto done=std::stoll(completed_text,&tp);
      const auto digits=[](const std::string& value){return !value.empty()&&std::all_of(value.begin(),value.end(),[](unsigned char ch){return ch>='0'&&ch<='9';});};
      if(cp!=count_text.size()||sp!=seq_text.size()||tp!=completed_text.size()||
         !digits(count_text)||!digits(seq_text)||c>256||q==0)
        throw std::invalid_argument("malformed frame status value");
      count=static_cast<uint32_t>(c);sequence=static_cast<uint64_t>(q);completed=done;
    }catch(const std::exception&){publishFrameInvalid(m.header,"MALFORMED_FRAME_STATUS");return;}
    const int64_t ros_now=now().nanoseconds();
    if(m.header.stamp.sec<0||m.header.stamp.nanosec>=1000000000u||acquisition<=0||
       completed<acquisition||completed>ros_now||ros_now-acquisition>350000000LL){
      publishFrameInvalid(m.header,"INVALID_FRAME_STATUS_TIME",sequence);return;
    }
    auto last=latest_frame_stamp_.find(m.header.frame_id);
    if(last!=latest_frame_stamp_.end()&&acquisition<=last->second){status("OUT_OF_ORDER_FRAME_STATUS");return;}
    auto seen=latest_acquisition_seen_.find(m.header.frame_id);
    if(seen!=latest_acquisition_seen_.end()&&acquisition<seen->second){status("STALE_FRAME_STATUS");return;}
    latest_acquisition_seen_[m.header.frame_id]=std::max(
      seen==latest_acquisition_seen_.end()?int64_t(0):seen->second,acquisition);
    touchCamera(m.header,sequence);
    latest_frame_stamp_[m.header.frame_id]=acquisition;
    auto& watch=camera_watch_[m.header.frame_id];
    const FrameKey key{m.header.frame_id,acquisition};
    frame_headers_[key]=m.header;
    if(source->message=="NO_DETECTIONS"&&count==0&&source->level==source->WARN){
      cancelPendingForCamera(m.header.frame_id,acquisition);
      tracker_.begin(key,0);pending_frames_.erase(key);finalized_frames_.insert(key);
      watch.invalidated=true;publishFrameInvalid(m.header,"NO_DETECTIONS",sequence,0,0,0,0);return;
    }
    if(source->message=="INFERENCE_ERROR"&&source->level==source->ERROR){
      cancelPendingForCamera(m.header.frame_id,acquisition);
      pending_frames_.erase(key);finalized_frames_.insert(key);watch.invalidated=true;
      publishFrameInvalid(m.header,"INFERENCE_ERROR",sequence,count,0,0,0);return;
    }
    if(source->message!="DETECTIONS_READY"||source->level!=source->OK||count==0){
      cancelPendingForCamera(m.header.frame_id,acquisition);
      pending_frames_.erase(key);finalized_frames_.insert(key);watch.invalidated=true;
      publishFrameInvalid(m.header,"INVALID_DETECTOR_FRAME_STATUS",sequence,count,0,0,0);return;
    }
    auto update=tracker_.begin(key,count);
    if(!update.accepted||update.mismatch||update.progress.overflow){
      cancelPendingForCamera(m.header.frame_id,acquisition);
      pending_frames_.erase(key);finalized_frames_.insert(key);watch.invalidated=true;
      publishFrameInvalid(m.header,"FRAME_DETECTION_COUNT_MISMATCH",sequence,count,
        update.progress.processed,update.progress.valid,update.progress.rejected);return;
    }
    if(finalized_frames_.count(key))return;
    pending_frames_[key]=PendingFrame{m.header,sequence,
      steadyNs()+int64_t(std::llround(keypoint_frame_timeout_s_*1e9))};
    if(update.progress.complete)completeFrame(key);
    pruneFrameState();
  }
  void onKeypoints(const Keypoints& m){
    const int64_t acquisition=stampNs(m.header.stamp);
    if(!m.header.frame_id.empty()&&acquisition>0){
      const FrameKey key{m.header.frame_id,acquisition};
      if(finalized_frames_.count(key))return;
      auto last=latest_acquisition_seen_.find(m.header.frame_id);
      if(last!=latest_acquisition_seen_.end()&&acquisition<last->second){
        publishInvalid(m,"OUT_OF_ORDER_KEYPOINTS");return;
      }
      latest_acquisition_seen_[m.header.frame_id]=std::max(
        last==latest_acquisition_seen_.end()?int64_t(0):last->second,acquisition);
      frame_headers_[key]=m.header;
      touchCamera(m.header,0);
      if(m.frame_detection_count>0){
        if(m.detection_index>=m.frame_detection_count){
          cancelPendingForCamera(m.header.frame_id,acquisition);
          publishInvalid(m,"DETECTION_INDEX_OUT_OF_RANGE");
          publishFrameInvalid(m.header,"DETECTION_INDEX_OUT_OF_RANGE",0,m.frame_detection_count);
          finalized_frames_.insert(key);return;
        }
        auto update=tracker_.begin(key,m.frame_detection_count);
        if(!update.accepted||update.mismatch||update.progress.overflow){
          cancelPendingForCamera(m.header.frame_id,acquisition);
          publishInvalid(m,"FRAME_DETECTION_COUNT_MISMATCH");
          publishFrameInvalid(m.header,"FRAME_DETECTION_COUNT_MISMATCH",0,
            m.frame_detection_count,update.progress.processed,update.progress.valid,update.progress.rejected);
          pending_frames_.erase(key);
          finalized_frames_.insert(key);return;
        }
        if(!pending_frames_.count(key))pending_frames_[key]=PendingFrame{m.header,0,
          steadyNs()+int64_t(std::llround(keypoint_frame_timeout_s_*1e9))};
      }
      const auto known=tracker_.get(key);
      if(known&&known->expected_known&&m.detection_index>=known->expected){
        cancelPendingForCamera(m.header.frame_id,acquisition);
        publishInvalid(m,"DETECTION_INDEX_OUT_OF_RANGE");
        publishFrameInvalid(m.header,"DETECTION_INDEX_OUT_OF_RANGE",0,known->expected,
          known->processed,known->valid,known->rejected);
        finalized_frames_.insert(key);return;
      }
      if(tracker_.contains(key,m.detection_index)){status("DUPLICATE_KEYPOINT_DETECTION");return;}
    }
    bool valid=false;
    try{valid=processKeypoints(m);}
    catch(const std::exception& e){
      publishInvalid(m,"POSE_PROCESSING_ERROR");
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"%s",e.what());
    }
    if(m.header.frame_id.empty()||acquisition<=0)return;
    const FrameKey key{m.header.frame_id,acquisition};
    auto update=tracker_.record(key,m.detection_index,valid);
    if(update.progress.overflow){
      pending_frames_.erase(key);
      publishFrameInvalid(m.header,"FRAME_DETECTION_COUNT_OVERFLOW",0,
        update.progress.expected,update.progress.processed,update.progress.valid,update.progress.rejected);
      finalized_frames_.insert(key);return;
    }
    if(update.progress.complete)completeFrame(key);
    pruneFrameState();
  }
  void touchCamera(const std_msgs::msg::Header& header,uint64_t sequence){
    if(header.frame_id.empty())return;
    // CameraHub interleaves sources on one topic. Keep independent liveness
    // per optical frame; observing another camera is NOT a camera failure.
    auto& watch=camera_watch_[header.frame_id];
    watch.header=header;if(sequence)watch.sequence=sequence;
    watch.last_steady_ns=steadyNs();watch.invalidated=false;
  }
  void completeFrame(const FrameKey& key){
    if(finalized_frames_.count(key))return;
    const auto progress=tracker_.get(key);
    if(!progress||!progress->complete)return;
    auto h=frame_headers_.find(key);
    std_msgs::msg::Header header;
    if(h!=frame_headers_.end())header=h->second;
    else{header.frame_id=key.first;header.stamp.sec=static_cast<int32_t>(key.second/1000000000LL);
      header.stamp.nanosec=static_cast<uint32_t>(key.second%1000000000LL);}
    uint64_t sequence=0;
    auto p=pending_frames_.find(key);if(p!=pending_frames_.end())sequence=p->second.sequence;
    finalized_frames_.insert(key);pending_frames_.erase(key);
    if(progress->valid==0){
      auto w=camera_watch_.find(key.first);if(w!=camera_watch_.end())w->second.invalidated=true;
      publishFrameInvalid(header,"ALL_DETECTIONS_REJECTED",sequence,progress->expected,
        progress->processed,progress->valid,progress->rejected);
    }else{
      auto watch=camera_watch_.find(key.first);
      if(watch!=camera_watch_.end()){
        ++watch->second.valid_pose_frames_total;
        ++watch->second.rate_window_valid;
        updateEffectiveRate(watch->second,steadyNs());
      }
      publishFrameEvent(header,progress->rejected?"POSE_FRAME_COMPLETE_WITH_REJECTIONS":"POSE_FRAME_COMPLETE",
        sequence,progress->expected,progress->processed,progress->valid,progress->rejected);
    }
  }
  void watchdog(){
    const auto steady=steadyNs();
    for(auto it=pending_frames_.begin();it!=pending_frames_.end();){
      if(steady<it->second.deadline_steady_ns){++it;continue;}
      const auto key=it->first;const auto p=tracker_.get(key);
      const auto progress=p.value_or(nvwa::VisionFrameProgress{});
      const auto h=it->second.header;const auto seq=it->second.sequence;
      it=pending_frames_.erase(it);finalized_frames_.insert(key);
      auto w=camera_watch_.find(key.first);if(w!=camera_watch_.end())w->second.invalidated=true;
      publishFrameInvalid(h,"KEYPOINT_FRAME_INCOMPLETE",seq,progress.expected,
        progress.processed,progress.valid,progress.rejected);
    }
    const auto timeout=int64_t(std::llround(camera_timeout_s_*1e9));
    for(auto& entry:camera_watch_){
      auto& watch=entry.second;
      updateEffectiveRate(watch,steady);
      if(!watch.invalidated&&steady-watch.last_steady_ns>timeout){
        cancelPendingForCamera(entry.first,std::numeric_limits<int64_t>::max());
        watch.invalidated=true;
        publishFrameInvalid(watch.header,"CAMERA_STREAM_TIMEOUT",watch.sequence);
      }
    }
    pruneFrameState();
  }
  void pruneFrameState(){
    while(frame_headers_.size()>64)frame_headers_.erase(frame_headers_.begin());
    while(pending_frames_.size()>64){
      auto it=pending_frames_.begin();auto key=it->first;auto h=it->second.header;auto seq=it->second.sequence;
      const auto p=tracker_.get(key).value_or(nvwa::VisionFrameProgress{});
      pending_frames_.erase(it);finalized_frames_.insert(key);
      publishFrameInvalid(h,"FRAME_TRACKER_CAPACITY_EXCEEDED",seq,p.expected,p.processed,p.valid,p.rejected);
    }
    while(finalized_frames_.size()>128)finalized_frames_.erase(finalized_frames_.begin());
    while(latest_frame_stamp_.size()>16)latest_frame_stamp_.erase(latest_frame_stamp_.begin());
    while(latest_acquisition_seen_.size()>16)latest_acquisition_seen_.erase(latest_acquisition_seen_.begin());
    while(camera_watch_.size()>16)camera_watch_.erase(camera_watch_.begin());
  }
  void reportHypotheses(const Keypoints& m,const std::vector<nvwa::PoseHypothesis>& candidates,
      double edge,const nvwa::PoseChoice& choice){
    if(!hypothesis_pub_)return;
    const auto d=nvwa::describePoseHypotheses(candidates,edge,max_reproj_);
    diagnostic_msgs::msg::DiagnosticArray out;out.header=m.header;
    diagnostic_msgs::msg::DiagnosticStatus s;s.name="br_pose_fusion/pnp_hypotheses";s.hardware_id=m.header.frame_id;
    s.level=!choice.index?s.ERROR:(d.symmetry_relabel_pairs||d.distinct_geometry_pairs?s.WARN:s.OK);
    s.message=choice.reason;
    auto add=[&](const std::string& key,const std::string& value){diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=value;s.values.push_back(std::move(v));};
    add("detection_index",std::to_string(m.detection_index));
    add("class_id",std::to_string(m.class_id));
    add("generated_candidates",std::to_string(candidates.size()));
    add("eligible_candidates",std::to_string(d.eligible));
    add("duplicate_label_pairs",std::to_string(d.duplicate_label_pairs));
    add("symmetry_relabel_pairs",std::to_string(d.symmetry_relabel_pairs));
    add("distinct_geometry_pairs",std::to_string(d.distinct_geometry_pairs));
    add("max_equivalent_rotation_deg",std::to_string(d.max_equivalent_rotation_deg));
    add("selected_index",choice.index?std::to_string(*choice.index):"NONE");
    add("semantic_orientation_verified","false");
    out.status.push_back(std::move(s));hypothesis_pub_->publish(out);
  }
  static int64_t stampNs(const builtin_interfaces::msg::Time& s){return int64_t(s.sec)*1000000000LL+s.nanosec;}
  struct CachedDepth {Image::ConstSharedPtr image;std::optional<nvwa::DepthFrame> decoded;bool attempted=false;};
  struct Calibration {
    nvwa::CameraIntrinsics K;
    uint32_t width=0,height=0;
    int64_t stamp=0;
    std::string model;
    std::vector<double> d;
    cv::Mat intrinsics,distortion;
  };
  void onCameraInfo(const CameraInfo& c) {
    if(c.header.frame_id.empty())return;
    if(c.header.stamp.sec<0||c.header.stamp.nanosec>=1000000000u||stampNs(c.header.stamp)<=0)return;
    auto old=calibrations_.find(c.header.frame_id);
    const auto stamp=stampNs(c.header.stamp);
    if(old!=calibrations_.end()&&stamp<old->second.stamp)return;
    auto invalid=[&]{calibrations_.erase(c.header.frame_id);depth_cache_.eraseFrame(c.header.frame_id);cancelPendingForCamera(c.header.frame_id,stamp);publishFrameInvalid(c.header,"INVALID_CAMERA_MODEL");auto w=camera_watch_.find(c.header.frame_id);if(w!=camera_watch_.end())w->second.invalidated=true;};
    if(stamp>now().nanoseconds()){invalid();status("FUTURE_CAMERA_INFO_TIMESTAMP");return;}
    const nvwa::CameraIntrinsics K{c.k[0],c.k[4],c.k[2],c.k[5]};
    if(!c.width||!c.height||c.width>4096||c.height>4096||!K.valid()||
       (c.distortion_model!="plumb_bob"&&c.distortion_model!="rational_polynomial")||
       (!c.d.empty()&&c.d.size()!=4&&c.d.size()!=5&&c.d.size()!=8&&c.d.size()!=12&&c.d.size()!=14)||
       !std::all_of(c.d.begin(),c.d.end(),[](double d){return std::isfinite(d);})) {invalid();return;}
    if(old==calibrations_.end()&&calibrations_.size()>=8)return;
    if(old!=calibrations_.end()){
      const auto& p=old->second;
      const bool changed=p.width!=c.width||p.height!=c.height||p.K.fx!=K.fx||p.K.fy!=K.fy||p.K.cx!=K.cx||p.K.cy!=K.cy||
         p.d!=c.d||p.model!=c.distortion_model;
      if(changed){
        depth_cache_.eraseFrame(c.header.frame_id);
        cancelPendingForCamera(c.header.frame_id,stamp);
        publishFrameInvalid(c.header,"CALIBRATION_CHANGED");
        auto w=camera_watch_.find(c.header.frame_id);if(w!=camera_watch_.end())w->second.invalidated=true;
      }
    }
    Calibration v;v.K=K;v.width=c.width;v.height=c.height;v.stamp=stamp;v.model=c.distortion_model;v.d=c.d;
    v.intrinsics=(cv::Mat_<double>(3,3)<<K.fx,0,K.cx,0,K.fy,K.cy,0,0,1);
    v.distortion=c.d.empty()?cv::Mat():cv::Mat(c.d).clone().reshape(1,1);
    calibrations_[c.header.frame_id]=std::move(v);
  }
  std::optional<nvwa::DepthFrame> decodeDepth(const Image& m) const {
    if(m.width==0 || m.height==0 ||m.width>4096||m.height>4096||m.is_bigendian)return std::nullopt;
    size_t bytes=0;
    if(m.encoding=="32FC1")bytes=4;
    else if(m.encoding=="16UC1")bytes=2;
    else return std::nullopt;
    if(m.step<size_t(m.width)*bytes || m.data.size()<size_t(m.step)*m.height)
      return std::nullopt;
    nvwa::DepthFrame result;
    result.width=m.width;result.height=m.height;
    result.meters.resize(size_t(m.width)*m.height);
    for(size_t y=0;y<result.height;++y)
      for(size_t x=0;x<result.width;++x) {
        const uint8_t* ptr=m.data.data()+y*m.step+x*bytes;
        float value=0;
        if(bytes==4){std::memcpy(&value,ptr,4);}
        else {uint16_t u=0;std::memcpy(&u,ptr,2);value=float(u)*depth_scale_;}
        result.meters[y*result.width+x]=value;
      }
    return result;
  }
  bool processKeypoints(const Keypoints& m) {
    auto reject=[&](const std::string& reason){publishInvalid(m,reason);return false;};
    if(m.header.stamp.sec<0||m.header.stamp.nanosec>=1000000000u)return reject("INVALID_KEYPOINT_TIMESTAMP");
    const auto acquisition=stampNs(m.header.stamp),age=now().nanoseconds()-acquisition;
    const auto calibration=calibrations_.find(m.header.frame_id);
    if(acquisition<=0||age<0||age>350000000LL||calibration==calibrations_.end()||m.class_id>2||
       !std::isfinite(m.confidence)||m.confidence<0.5f||m.confidence>1.f)return reject("INVALID_KEYPOINT_INPUT");
    const auto& cal=calibration->second;
    if(std::llabs(cal.stamp-acquisition)>500000000LL)return reject("STALE_CAMERA_INFO");
    const auto& K_=cal.K;const auto& intrinsics_cv_=cal.intrinsics;const auto& distortion_=cal.distortion;
    const auto& frame_=m.header.frame_id;const auto calibrated_width_=cal.width,calibrated_height_=cal.height;
    const double edge=m.class_id==2?0.20:0.35;
    const auto cad=nvwa::cuboidCorners(edge);
    const bool rectified=(distortion_.empty() || cv::norm(distortion_,cv::NORM_INF)<1e-9);
    std::vector<cv::Point3d> model;
    std::vector<cv::Point2d> pixels;
    std::array<Eigen::Vector2d,8> uv;
    std::array<double,8> conf;
    std::vector<nvwa::CornerMeasurement> evidence;
    for(size_t i=0;i<8;++i) {
      const auto& q=m.keypoints[i];
      uv[i]={q.x,q.y};conf[i]=m.keypoint_confidence[i];
      nvwa::CornerMeasurement e;e.point_object=cad[i];
      if(std::isfinite(conf[i])&&conf[i]>=0.3&&conf[i]<=1&&uv[i].allFinite()) {
        e.yolo_pixel=uv[i];e.weight_2d=conf[i];
        model.emplace_back(cad[i].x(),cad[i].y(),cad[i].z());
        pixels.emplace_back(q.x,q.y);
      }
      evidence.push_back(e);
    }
    if(model.size()<4)return reject("INSUFFICIENT_2D_KEYPOINTS");
    int accepted_depth_corners=0;
    nvwa::FaceCornerFit fitted;
    const nvwa::DepthFrame* depth=nullptr;
    double depth_offset_ms=0;
    std_msgs::msg::Header depth_header;
    if(rectified){
      auto entry=depth_cache_.nearest(frame_,acquisition,int64_t(std::llround(max_age_*1e9)));
      const auto ros_now=now().nanoseconds();
      if(entry&&entry->stamp_ns<=ros_now&&ros_now-entry->stamp_ns<=350000000LL&&
         entry->value.image->width==calibrated_width_&&entry->value.image->height==calibrated_height_){
        auto& cached=entry->value;
        if(!cached.attempted){cached.decoded=decodeDepth(*cached.image);cached.attempted=true;}
        if(cached.decoded){depth=&*cached.decoded;depth_offset_ms=(entry->stamp_ns-acquisition)*1e-6;depth_header=cached.image->header;}
      }
    }
    std::vector<cv::Mat> rotations,translations;
    cv::Mat rv,tv;
    if(cv::solvePnPRansac(model,pixels,intrinsics_cv_,distortion_,rv,tv,
                         false,100,6.0,0.995,cv::noArray(),cv::SOLVEPNP_EPNP)){
      rotations.push_back(rv);translations.push_back(tv);
    }
    // Enumerate SQPnP candidates in addition to the robust seed. A planar
    // visible subset may have a second physical pose with similar image error.
    std::vector<cv::Mat> alternative_r,alternative_t;
    cv::solvePnPGeneric(model,pixels,intrinsics_cv_,distortion_,alternative_r,alternative_t,false,cv::SOLVEPNP_SQPNP);
    rotations.insert(rotations.end(),alternative_r.begin(),alternative_r.end());
    translations.insert(translations.end(),alternative_t.begin(),alternative_t.end());
    std::vector<nvwa::PoseHypothesis> hypotheses;
    if(rotations.size()!=translations.size()||rotations.size()>16)return reject("PNP_HYPOTHESIS_LIMIT");
    for(size_t j=0;j<rotations.size();++j){
      cv::Mat r,t;
      rotations[j].convertTo(r,CV_64F);translations[j].convertTo(t,CV_64F);
      cv::solvePnPRefineLM(model,pixels,intrinsics_cv_,distortion_,r,t);
      cv::Mat R;cv::Rodrigues(r,R);
      nvwa::PoseHypothesis h;
      for(int i=0;i<3;++i){
        h.pose.translation()[i]=t.at<double>(i);
        for(int k=0;k<3;++k)h.pose.linear()(i,k)=R.at<double>(i,k);
      }
      std::vector<cv::Point2d> projected;
      cv::projectPoints(model,r,t,intrinsics_cv_,distortion_,projected);
      double sq=0;
      for(size_t i=0;i<pixels.size();++i){const auto e=projected[i]-pixels[i];sq+=e.dot(e);}
      h.reprojection_px=std::sqrt(sq/pixels.size());
      if(depth&&std::isfinite(h.reprojection_px)&&h.reprojection_px<=max_reproj_)
        h.surface=nvwa::checkDepthSurface(*depth,K_,h.pose,edge);
      hypotheses.push_back(std::move(h));
    }
    const auto choice=nvwa::choosePoseHypothesis(hypotheses,edge,max_reproj_);
    reportHypotheses(m,hypotheses,edge,choice);
    if(!choice.index)return reject(choice.reason);
    const auto initial=hypotheses[*choice.index].pose;
    if(depth){
      fitted=nvwa::fitVisibleCuboidCorners(*depth,K_,initial,edge);
      for(size_t i=0;i<8;++i)if(fitted.corners[i]&&std::isfinite(conf[i])&&conf[i]>=.3&&conf[i]<=1&&uv[i].allFinite()){
        const auto& p=*fitted.corners[i];
        const Eigen::Vector2d pixel(K_.fx*p.x()/p.z()+K_.cx,K_.fy*p.y()/p.z()+K_.cy);
        if((pixel-uv[i]).norm()>40)continue;
        evidence[i].depth_corner_camera=p;evidence[i].weight_3d=1e4;
        ++accepted_depth_corners;
      }
    }
    // The current analytic refinement uses a pinhole projection model.
    // With nonzero lens distortion do NOT feed raw keypoints to that solver.
    nvwa::PoseFusionResult refined;
    if(rectified) refined=nvwa::refinePose(evidence,K_,initial);
    bool fusion_ok=accepted_depth_corners>0&&refined.valid&&refined.used_3d==accepted_depth_corners&&refined.corner_rmse_m<=.015&&refined.reprojection_rmse_px<=max_reproj_;
    if(fusion_ok&&depth&&!nvwa::checkDepthSurface(*depth,K_,refined.camera_object,edge).supported)fusion_ok=false;
    const auto pose=fusion_ok?refined.camera_object:initial;
    for(const auto& p:cad)if(!(pose*p).allFinite()||(pose*p).z()<=.05)return reject("INVALID_POSE_CHEIRALITY");
    cv::Mat optimized_R(3,3,CV_64F);
    for(int i=0;i<3;++i)for(int j=0;j<3;++j)
      optimized_R.at<double>(i,j)=pose.linear()(i,j);
    cv::Mat optimized_rvec;
    cv::Rodrigues(optimized_R,optimized_rvec);
    cv::Mat optimized_tvec=(cv::Mat_<double>(3,1)<<
      pose.translation().x(),pose.translation().y(),pose.translation().z());
    std::vector<cv::Point2d> projected;
    cv::projectPoints(model,optimized_rvec,optimized_tvec,intrinsics_cv_,distortion_,projected);
    double sq=0;
    for(size_t i=0;i<pixels.size();++i){
      auto diff=projected[i]-pixels[i];
      sq+=diff.dot(diff);
    }
    double rmse=std::sqrt(sq/double(model.size()));
    if(!std::isfinite(rmse)||rmse>max_reproj_){
      return reject("HIGH_REPROJECTION_ERROR");
    }
    Eigen::Quaterniond q(pose.linear());q.normalize();
    geometry_msgs::msg::PoseWithCovarianceStamped out;
    out.header=m.header;
    out.pose.pose.position.x=pose.translation().x();
    out.pose.pose.position.y=pose.translation().y();
    out.pose.pose.position.z=pose.translation().z();
    out.pose.pose.orientation.x=q.x();
    out.pose.pose.orientation.y=q.y();
    out.pose.pose.orientation.z=q.z();
    out.pose.pose.orientation.w=q.w();
    // Conservative diagnostic covariance (NOT calibrated statistical precision).
    out.pose.covariance.fill(std::numeric_limits<double>::quiet_NaN());
    pose_pub_->publish(out); // old single-object compatibility topic
    nvwa_interfaces::msg::CuboidPose detail;
    detail.header=m.header;
    detail.detection_index=m.detection_index;
    detail.frame_detection_count=m.frame_detection_count;
    detail.class_id=m.class_id;
    detail.detection_confidence=m.confidence;
    detail.bbox=m.bbox;
    detail.pose=out.pose;
    detail.reprojection_rmse_px=static_cast<float>(rmse);
    detail.measured_3d_corner_count=static_cast<uint8_t>(fusion_ok?accepted_depth_corners:0);
    detail.quality=fusion_ok?"GEOMETRIC_FUSION":accepted_depth_corners>0?"PNP_ONLY_DEPTH_REJECTED":"PNP_ONLY";
    detail.measured_corner_rmse_m=fusion_ok?refined.corner_rmse_m:std::numeric_limits<float>::quiet_NaN();
    for(int i=0;i<6;++i)if(fitted.planes[i]){
      detail.fitted_plane_mask|=uint8_t(1u<<i);
      detail.fitted_plane_rmse_m[i]=fitted.planes[i]->rmse;
    }
    for(int i=0;i<8;++i)if(fusion_ok&&evidence[i].depth_corner_camera)detail.measured_corner_mask|=uint8_t(1u<<i);
    detail.rectified_evidence=rectified;
    if(rectified){
      detail.rectified_intrinsics={K_.fx,K_.fy,K_.cx,K_.cy};
      for(int i=0;i<8;++i)if(evidence[i].yolo_pixel){
        detail.evidence_keypoint_mask|=uint8_t(1u<<i);
        detail.evidence_pixels[i].x=uv[i].x();detail.evidence_pixels[i].y=uv[i].y();detail.evidence_confidence[i]=conf[i];
      }
    }
    if(depth)detail.depth_acquisition_header=depth_header;
    for(int i=0;i<8;++i)if(fusion_ok&&evidence[i].depth_corner_camera){
      const auto& p=*evidence[i].depth_corner_camera;
      detail.measured_corners_camera[i].x=p.x();detail.measured_corners_camera[i].y=p.y();detail.measured_corners_camera[i].z=p.z();
    }
    detail.pose_valid=true;
    detail.depth_frame_matched=depth!=nullptr;
    detail.depth_time_offset_ms=depth?depth_offset_ms:std::numeric_limits<float>::quiet_NaN();
    if(depth){
        const auto surface=nvwa::checkDepthSurface(*depth,K_,pose,edge);
        detail.depth_surface_evaluated=surface.evaluated;
        detail.depth_surface_supported=surface.supported;
        detail.depth_expected_samples=static_cast<uint32_t>(surface.expected);
        detail.depth_surface_coverage=surface.coverage;
        detail.depth_occlusion_ratio=surface.occlusion;
        detail.depth_surface_rmse_m=surface.rmse_m;
        for(int i=0;i<6;++i){
          const auto& face=surface.faces[i];
          if(face.supported)detail.depth_face_supported_mask|=uint8_t(1u<<i);
          detail.depth_face_expected_samples[i]=face.expected;
          detail.depth_face_coverage[i]=face.coverage;
          detail.depth_face_occlusion_ratio[i]=face.occlusion;
        }
    }
    rich_pub_->publish(detail);
    status(detail.quality);
    return true;
  }
  std::map<std::string,Calibration> calibrations_;
  double max_age_=0.020,depth_scale_=0.001,max_reproj_=3.0;
  nvwa::AcquisitionCache<CachedDepth> depth_cache_{16};
  nvwa::VisionFrameTracker tracker_{64};
  std::map<FrameKey,std_msgs::msg::Header> frame_headers_;
  std::map<FrameKey,PendingFrame> pending_frames_;
  std::set<FrameKey> finalized_frames_;
  std::map<std::string,int64_t> latest_frame_stamp_;
  std::map<std::string,int64_t> latest_acquisition_seen_;
  std::map<std::string,CameraWatch> camera_watch_;
  double camera_timeout_s_=.35,keypoint_frame_timeout_s_=.15;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<Keypoints>::SharedPtr key_sub_;
  rclcpp::Subscription<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr frame_status_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pose_frame_pub_;
  rclcpp::TimerBase::SharedPtr frame_timer_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pose_stats_pub_;
  rclcpp::TimerBase::SharedPtr pose_stats_timer_;
  rclcpp::Publisher<nvwa_interfaces::msg::CuboidPose>::SharedPtr rich_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  bool diagnose_=true;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr hypothesis_pub_;
};
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  rclcpp::spin(std::make_shared<BRPoseFusion>());
  rclcpp::shutdown();
}
