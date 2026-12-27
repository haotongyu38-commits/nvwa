#include "trt_runtime.hpp"
#include "trt_seg_runtime.hpp"
#include "trt_roi_pose_runtime.hpp"
#include <nvwa_common/zoom128_tiles.hpp>
#include <nvwa_common/b131_stability.hpp>
#include <nvwa_common/b131_face_preview.hpp>
#include <nvwa_common/b131_measured_stack.hpp>
#include <nvwa_common/b131_far_face.hpp>
#include <nvwa_common/b131_far_instance.hpp>
#include <nvwa_common/b131_pair_geometry.hpp>
#include <nvwa_common/b132_observed_preview.hpp>
#include <nvwa_common/b132_pair_depth.hpp>
#include <nvwa_common/b132_native_crop.hpp>
#include <nvwa_common/b132_occlusion_seam.hpp>
#include <nvwa_common/b132_slot_top.hpp>
#include <nvwa_common/b132_pose_partner.hpp>
#include <nvwa_common/b132_shared_crop.hpp>
#include <nvwa_common/b132_pair_material.hpp>
#include <nvwa_common/b132_top_roi.hpp>
#include <nvwa_common/b132_discovery.hpp>
#include <nvwa_common/b131_capture.hpp>
#include <nvwa_common/b128_metric_rect.hpp>
#include <nvwa_common/b129_surface_audit.hpp>
#include <nvwa_common/b129_roi_split.hpp>
#include <nvwa_common/b129_recovery_order.hpp>
#include <functional>
#include <Eigen/Geometry>
#include "preview_shm.hpp"
#include "b54_raw_preview_producer.hpp"
#include "b54_aux_worker.hpp"
#include "b54_tower_flow.hpp"
#include "b54_chinese_text.hpp"
#include "b54_hatch.hpp"
#include <nvwa_common/preview_tower_semantics.hpp>
#include <nvwa_common/b132_card_stability.hpp>
#include <nvwa_common/preview_tower_model.hpp>
#include <nvwa_common/b121_tower_tracker.hpp>
#include <nvwa_common/preview_occluded_base.hpp>
#include <nvwa_common/preview_imu_gravity.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <fstream>
#include <filesystem>
#include <iomanip>
#include <string_view>
#include <nvwa_common/preview_ordered_corners.hpp>
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/merged_top_filter.hpp>
#include <nvwa_common/preview_top_orientation.hpp>
#include <nvwa_common/local_top_flip.hpp>
#include <nvwa_common/flip_preview_target.hpp>
#include <nvwa_common/flip_color_display.hpp>
#include <nvwa_common/top_display_association.hpp>
#include <nvwa_common/preview_tower_pose.hpp>
#include <nvwa_common/tower_pose_display_filter.hpp>
#include <nvwa_common/preview_front_face.hpp>
#include <nvwa_common/span_lattice_cubes.hpp>
#include <nvwa_common/b130_stack_preview.hpp>
#include <nvwa_common/b130_pnp_preview.hpp>
#include <nvwa_common/b130_display_policy.hpp>
#include <nvwa_common/preview_dual_face.hpp>
#include <nvwa_common/preview_geometry_kalman.hpp>
#include <nvwa_common/preview_display_kalman.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <map>
#include <nvwa_common/preview_size_evidence.hpp>
#include <nvwa_common/preview_instance_quality.hpp>
#include <nvwa_common/preview_fusion.hpp>
#include <nvwa_common/weighted_preview_fusion.hpp>
#include <nvwa_common/preview_class_stability.hpp>
#include <nvwa_common/physical_preview.hpp>
#include <nvwa_common/edge_border_audit.hpp>
#include <nvwa_common/face_grid_audit.hpp>
#include <nvwa_common/b123_shadow_pnp.hpp>
#include <nvwa_common/tower_team_preview.hpp>
#include <nvwa_common/b123_mask_plane_span.hpp>
#include <nvwa_common/acquisition_cache.hpp>
#include <nvwa_common/geometry_fair_order.hpp>
#include <nvwa_common/track_reference.hpp>
#include <nvwa_common/track_motion_filter.hpp>
#include <nvwa_common/rgbd_recovery_regions.hpp>
#include <cstdlib>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/calib3d.hpp>
#include <deque>
#include <cstring>
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <nvwa_common/inference_latency.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <condition_variable>
#include <atomic>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include "nvwa_common/b129_tracker.hpp"
#include "nvwa_common/b129_imgfilter.hpp"
#include <rclcpp/executors/multi_threaded_executor.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

using Image=sensor_msgs::msg::Image;
using Keypoints=nvwa_interfaces::msg::CuboidKeypoints;
using Array=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
using nvwa_trt::Engine;
using nvwa_trt::Letterboxed;

// Text localization only. Each existing render worker owns its font cache.
// The native viewer reports a missing Chinese font explicitly; the producer
// keeps its original ASCII fallback so a missing font cannot stop perception.
static b54::ChineseText* overlayFont(){
  thread_local std::unique_ptr<b54::ChineseText> font=[](){
    try{return std::make_unique<b54::ChineseText>();}catch(...){return std::unique_ptr<b54::ChineseText>{};}
  }();
  return font.get();
}
static void overlayText(cv::Mat& img,const std::string& zh,const std::string& ascii,
    cv::Point at,double scale,cv::Scalar color,int thickness=1){
  if(auto* f=overlayFont())f->put(img,zh,at,12,color);
  else cv::putText(img,ascii,at,cv::FONT_HERSHEY_SIMPLEX,scale,color,thickness,cv::LINE_AA);
}
static cv::Size overlayExtent(const std::string& zh,const std::string& ascii,double scale,int* baseline=nullptr){
  if(auto* f=overlayFont()){if(baseline)*baseline=3;return f->extent(zh,12);}
  return cv::getTextSize(ascii,cv::FONT_HERSHEY_SIMPLEX,scale,1,baseline);
}
class BoxPipeline final:public rclcpp::Node {
  // Immutable shared pointers pin a same-acquisition match across cache eviction.
  struct RgbdMatch {
    Image::ConstSharedPtr depth;
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
    int64_t depth_delta=0,info_delta=0;
    bool cached_calibration=false;
    uint64_t calibration_epoch=0;
    std::string phase="NONE";
  };
  struct Job {
    uint64_t sequence=0;
    Image::ConstSharedPtr image;
    std::shared_ptr<Letterboxed> input;
    int64_t stamp_ns=0;
    RgbdMatch rgbd;
    std::vector<nvwa::PoseBox> pose_boxes;
    std::vector<nvwa::PoseBox> discovery_pose; // Seg-owned snapshot after completed Pose worker
    bool discovery_pose_ready=false;
    // Original raw mask -> detector association used for R9 ROI inference.
    // Shadow reads this acquisition-local map, never a later CAD association.
    std::vector<int> b123_roi_seg_to_pose;
    std::vector<std::string> b123_roi_stage;
    std::vector<nvwa_trt::R9Keypoints> b123_roi_audit;
    nvwa::SegFrame seg_frame;
    // Same acquisition, crop-only proposals. Never append these to raw Seg.
    std::vector<nvwa::SegInstance> far_proposals;
    std::string far_proposal_decode="DISABLED";
    bool far_low_conf=false;
    double far_proposal_decode_ms=0.;
    // B128: same acquisition, separate worker-owned results. The existing
    // pair mutex joins both workers before ROI observes these fields.
    nvwa::zoom128::Tile zoom_tile;
    int zoom_original_side=0;
    bool tight_native_crop=false,shared_pose_crop=false;
    int crop_depth_fallbacks=0;
    int crop_top_added=0;bool crop_top_search=false;
    int pose_top_attempted=0,pose_top_added=0,pose_top_replaced=0;
    int pose_top_duplicate_preserved=0;
    std::vector<std::string> pose_top_reasons;
    std::vector<nvwa::PoseBox> roi_top_candidates,pose_depth_top_boxes;
    std::shared_ptr<Letterboxed> zoom_input;
    int zoom_mode=0;
    bool crop_pass=false,debug_far=false;
    std::vector<nvwa::PreviewMatchAudit> raw_matches,crop_matches;
    std::string proposal_reason="NOT_RUN";
    nvwa::b131::Target far_target;
    std::vector<nvwa::b132::PairObservation> observed_pairs;
    std::vector<nvwa::b132::NativeToken> native_pair_tops;
    std::vector<nvwa::b132::ObservedLayer> observed_layers;
    nvwa::b132::ObservationAudit observed_audit;
    nvwa::b131::PairSearch pair_search,second_pair_search,third_pair_search;
    std::array<std::optional<nvwa::PoseBox>,2> second_pair_roi,third_pair_roi;
    std::optional<nvwa::b131::VerifiedPair> second_verified_pair,third_verified_pair;
    std::optional<nvwa::b131::VerifiedPair> verified_pair;
    std::array<int,2> pair_crop_masks{{-1,-1}};
    // A fitted tall silhouette is not evidence of a seam or a tower.
    std::vector<nvwa::b131::SingleHint> single_hints;
    std::vector<nvwa::PoseBox> partial_top_hints;
    int single_attempts=0;
    bool far_unsplit=false,far_band_step=false;
    nvwa::b131::Children far_children;
    std::shared_ptr<const std::array<nvwa::SegInstance,2>> local_layers;
    std::array<int,2> far_pose{{-1,-1}},far_corners{{0,0}};
    // Frame-local ROI output. Never append a synthetic detection to either wire.
    std::array<std::optional<nvwa::PoseBox>,2> seg_roi;
    std::array<const char*,2> local_roi_decode{{"NOT_RUN","NOT_RUN"}};
    std::array<const char*,2> local_roi_state{{"NOT_RUN","NOT_RUN"}};
    std::array<int,2> far_single{{-1,-1}};
    std::shared_ptr<const std::array<nvwa::SegInstance,2>> local_novel;
    bool hasPairMasks()const{
      return pair_search.valid()&&(local_layers||(zoom_mode==7&&
        size_t(std::max(pair_search.lower,pair_search.upper))<seg_frame.instances.size()));
    }
    const nvwa::SegInstance& pairMask(int layer)const{
      return local_layers?local_layers->at(layer):
        seg_frame.instances.at(layer?pair_search.upper:pair_search.lower);
    }
    bool targeted()const{return zoom_mode==6||zoom_mode==7;}
    std::vector<nvwa::PoseBox> zoom_pose;
    std::vector<nvwa::SegInstance> zoom_seg;
    std::string zoom_pose_reason="NOT_SCHEDULED",zoom_seg_reason="NOT_SCHEDULED";
    size_t zoom_pose_raw=0,zoom_seg_raw=0,zoom_added=0,zoom_global_pose=0;
    bool zoom_split_applied=false;
    size_t zoom_publish_pose_count=0;
    double zoom_pre_ms=0.,zoom_pose_ms=0.,zoom_seg_ms=0.;
    double zoom_pose_wait=0.,zoom_seg_wait=0.;
    bool pose_ok=false,seg_ok=false;
    int roi_matched=0,roi_processed=0,roi_valid=0,roi_batches=0;
    double roi_ms=0.,roi_infer_ms=0.,roi_wait_ms=0.;
    int64_t roi_begin_ns=0,roi_done_ns=0;
    std::string roi_reason="LEGACY";
    std::chrono::steady_clock::time_point dispatched;
    int64_t rx_steady_ns=0,rx_ros_ns=0,dispatch_begin_ns=0,preprocess_end_ns=0,pair_done_ns=0;
  };
public:
  explicit BoxPipeline(const rclcpp::NodeOptions& options=rclcpp::NodeOptions()):Node("br_tensorrt_box_pipeline",options) {
    const auto image_topic=declare_parameter<std::string>("image_topic","/br/wrist/color/image_raw");
    const auto debug_topic=declare_parameter<std::string>("debug_image_topic","/br/vision/debug/image");
    const auto pose_path=declare_parameter<std::string>("pose_engine_path","");
    const auto seg_path=declare_parameter<std::string>("seg_engine_path","");
    pose_conf_=declare_parameter<double>("pose_confidence",.5);
    seg_conf_=declare_parameter<double>("seg_confidence",.5);
    iou_=declare_parameter<double>("nms_iou",.5);
    const double max_age=declare_parameter<double>("max_frame_age_s",.25);
    if(image_topic.rfind("/br/",0)!=0||debug_topic.rfind("/br/vision/",0)!=0||
       pose_path.empty()||seg_path.empty()||!std::isfinite(pose_conf_)||
       pose_conf_<=0||pose_conf_>1||!std::isfinite(seg_conf_)||
       seg_conf_<=0||seg_conf_>1||!std::isfinite(iou_)||iou_<=0||iou_>=1||
       !std::isfinite(max_age)||max_age<.05||max_age>1.)
      throw std::invalid_argument("Invalid Box pipeline configuration");
    max_age_ns_=int64_t(max_age*1e9);
    const int pre_threads=declare_parameter<int>("preprocess_threads",4);
    if(pre_threads<1||pre_threads>16)throw std::invalid_argument("preprocess_threads must be 1..16");
    cv::setNumThreads(pre_threads);
    const bool publish_debug=declare_parameter<bool>("publish_debug_image",true);
    const bool render=declare_parameter<bool>("render_preview",false);
    const char* mode=std::getenv("B56_OBSERVATION_MODE");
    observation_mode_=mode&&*mode?mode:"legacy";
    if(observation_mode_!="legacy"&&observation_mode_!="r9_det_seg"&&observation_mode_!="r9_three_models")
      throw std::invalid_argument("Unknown B56 observation mode");
    if(observation_mode_=="r9_three_models"){
      const char* path=std::getenv("B56_ROI_ENGINE");
      if(!path||!*path)throw std::invalid_argument("B56_ROI_ENGINE required");
      const char* shadow=std::getenv("B123_SHADOW");
      roi_engine_=std::make_unique<nvwa_trt::R9RoiEngine>(path,shadow&&std::string(shadow)=="1");
    }
    pose_engine_=std::make_unique<Engine>(pose_path,31,false,observation_mode_=="legacy"?"pose":"r9_detect");
    seg_engine_=std::make_unique<nvwa_trt::SegEngine>(
      seg_path,"images","output0","output1",3,32);
    if(pose_engine_->width!=seg_engine_->width||pose_engine_->height!=seg_engine_->height)
      throw std::runtime_error("Pose and Seg engine input sizes must match for shared preprocessing");
    if(observation_mode_!="legacy"&&
       (pose_engine_->width!=640||pose_engine_->height!=640||pose_engine_->anchors!=8400||
        !pose_engine_->channels_first||!seg_engine_->isR9Layout()))
      throw std::runtime_error("B56 requires R9 640 Detect [1,31,8400] and Seg [1,39,8400]+[1,32,160,160]");

    pose_pub_=create_publisher<Keypoints>("/br/vision/cuboid_keypoints",10);
    pose_status_pub_=create_publisher<Array>("/br/diagnostics/cuboid_frame_status",10);
    seg_pub_=create_publisher<Array>("/br/diagnostics/seg_frame",1);
    stats_pub_=create_publisher<Array>("/br/diagnostics/box_pipeline_stats",1);
    if(publish_debug)debug_pub_=create_publisher<Image>(debug_topic,rclcpp::SensorDataQoS().keep_last(1));
    const auto preview_path=declare_parameter<std::string>("preview_shm_path","");
    const char* show_debug=std::getenv("B53_SHOW_DEBUG");
    preview_output_enabled_=!show_debug||std::string(show_debug)!="0";
    if(render&&preview_output_enabled_) {
      const char* native=std::getenv("B54_LIVE");
      if(!preview_path.empty())preview_shm_=std::make_unique<nvwa_trt::PreviewShm>(preview_path,native&&std::string(native)=="1");
      else preview_pub_=create_publisher<Image>("/br/vision/debug/rendered",rclcpp::SensorDataQoS().keep_last(1));
    }
    // Independent raw preview producer: no inference/render dependency.
    if(const char* p=std::getenv("B54_RAW_PREVIEW_SHM");p&&*p){
      optical_raw_shm_=std::make_unique<b54::RawPreviewProducer>(p);
      optical_raw_shm_->start();
    }
    render_enabled_=render&&preview_output_enabled_;
    image_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    rclcpp::SubscriptionOptions opts;opts.callback_group=image_group_;
    // Offline replay only: use reliable large-message delivery. Live
    // RealSense subscriptions keep their original SensorDataQoS.
    const bool replay_reliable=declare_parameter<bool>("replay_reliable_transport",false);
    const bool replay_fast_ack=declare_parameter<bool>("replay_fast_ack",false);
    if(replay_fast_ack){
      if(!replay_reliable||!get_parameter("use_sim_time").as_bool())
        throw std::runtime_error("Replay fast ACK requires reliable transport and simulated time");
      replay_ack_pub_=create_publisher<Array>("/br/diagnostics/b128_replay_ack",rclcpp::QoS(16).reliable());
      // Confirm the actual node clock, not merely receipt of a /clock DDS sample.
      // Publish only on tick changes, and never run this timer in live mode.
      replay_clock_timer_=create_wall_timer(std::chrono::milliseconds(2),[this]{
        const auto tick=now().nanoseconds();
        if(tick>0&&tick!=replay_last_clock_ack_ns_&&replay_ack_pub_->get_subscription_count()>0){
          publishReplayAck("clock",tick,"");
          replay_last_clock_ack_ns_=tick;
        }
      });
    }
    auto replay_qos=[&](size_t depth){
      auto q=rclcpp::SensorDataQoS().keep_last(depth);
      if(replay_reliable)q.reliable();
      return q;
    };
    image_sub_=create_subscription<Image>(image_topic,replay_qos(1),
      [this](Image::ConstSharedPtr msg,const rclcpp::MessageInfo& info){
        if(info.get_rmw_message_info().from_intra_process)++intra_received_;
        onImage(std::move(msg));
      },opts);
    depth_preview_=declare_parameter<bool>("depth_preview",false);
    if(declare_parameter<bool>("replay_geometry_video",false)){
      if(!replay_fast_ack||!depth_preview_||render_enabled_)
        throw std::runtime_error("Replay geometry video requires fast replay with depth and no async renderer");
      replay_geometry_pub_=create_publisher<Image>("/br/vision/debug/replay_geometry",rclcpp::QoS(1).reliable());
    }
    // Keep the diagnostic decode policy identical with or without a window.
    collect_geometry_inputs_=render||depth_preview_||observation_mode_!="legacy";
    const auto envFlag=[](const char* key){const char* v=std::getenv(key);return v&&std::string(v)=="1";};
    level_assumed_=declare_parameter<bool>("preview_assume_level",envFlag("B53_ASSUME_LEVEL"));
    split_assumed_=declare_parameter<bool>("preview_assume_split_model",envFlag("B53_ASSUME_SPLIT_MODEL"));
    const char* gravity_env=std::getenv("B56_GRAVITY_FRAME");
    gravity_frame_=declare_parameter<std::string>("preview_gravity_frame",gravity_env?gravity_env:"");
    use_imu_gravity_=declare_parameter<bool>("preview_use_imu_gravity",false);
    const auto imu_topic=declare_parameter<std::string>("preview_imu_topic","/br/wrist/imu");
    if(!level_assumed_||!split_assumed_)RCLCPP_WARN(get_logger(),"B54 local color direction assumptions disabled: level=%d split=%d. Use b54_all_vision.sh or explicit ROS parameters.",int(level_assumed_),int(split_assumed_));
    const char* track_env=std::getenv("B54_TRACK_USE_ODOM");
    track_use_odom_=declare_parameter<bool>("preview_track_use_odom",!track_env||std::string(track_env)!="0");
    const char* base_env=std::getenv("B54_FLIP_BASE_FRAME");
    flip_base_frame_=declare_parameter<std::string>("preview_flip_base_frame",base_env?base_env:"base_link");
    if(const char* preferred=std::getenv("B54_FLIP_PREFERRED_AXIS"))flip_preferred_y_=std::string(preferred)=="y";
    if(const char* target=std::getenv("B53_TARGET_UP"))flip_target_=target;
    declare_parameter<int64_t>("preview_flip_track_id",0);
    declare_parameter<int64_t>("preview_flip_rearm",0);
    // Tracking and gravity also need acquisition-time TF; do not couple the
    // listener lifetime to the optional depth-preview window.
    if(depth_preview_||track_use_odom_||use_imu_gravity_||!gravity_frame_.empty()){
      flip_tf_=std::make_shared<tf2_ros::Buffer>(get_clock());
      flip_listener_=std::make_shared<tf2_ros::TransformListener>(*flip_tf_);
    }
    if(use_imu_gravity_){
      const char* cal=std::getenv("B56_IMU_ACCEL_CALIBRATION");
      if(cal&&*cal){
        std::ifstream input(cal);nvwa::ImuAccelCalibration c;
        if(!nvwa::readImuAccelCalibration(input,c)||!imu_gravity_.setCalibration(c))
          throw std::invalid_argument("Invalid B56_IMU_ACCEL_CALIBRATION file; refusing unverified gravity");
        imu_accel_calibrated_=true;
        RCLCPP_INFO(get_logger(),"B56 IMU explicit accelerometer calibration loaded: %s (frame %s)",cal,c.frame.c_str());
      }
      imu_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions imu_opts;imu_opts.callback_group=imu_group_;
      imu_sub_=create_subscription<sensor_msgs::msg::Imu>(imu_topic,rclcpp::SensorDataQoS().keep_last(64),
        [this](sensor_msgs::msg::Imu::ConstSharedPtr m){
          const auto& a=m->linear_acceleration;const auto& w=m->angular_velocity;
          const int64_t ns=int64_t(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
          std::lock_guard<std::mutex> lock(imu_mutex_);
          imu_gravity_.update(ns,m->header.frame_id,{a.x,a.y,a.z},{w.x,w.y,w.z},
            m->linear_acceleration_covariance[0]!=-1.&&m->angular_velocity_covariance[0]!=-1.);
        },imu_opts);
      RCLCPP_INFO(get_logger(),"B56 gravity: IMU required on %s; no optical fallback",imu_topic.c_str());
    }
    task_pub_=create_publisher<Array>("/br/diagnostics/b53_task_preview",rclcpp::QoS(1).best_effort());
    rigid_depth_track_=declare_parameter<bool>("preview_rigid_depth_track",envFlag("B54_RIGID_DEPTH_TRACK"));
    b121_tracking_=declare_parameter<bool>("preview_b121_tracking",envFlag("B121_TRACKING"));
    b121_legacy_rigid_=declare_parameter<bool>("preview_b121_legacy_rigid",envFlag("B121_LEGACY_RIGID"));
    b121_disable_missing_projection_=declare_parameter<bool>("preview_b121_disable_missing_projection",envFlag("B121_DISABLE_MISSING_PROJECTION"));
    b121_full_box_debug_=declare_parameter<bool>("preview_b121_full_box_debug",envFlag("B121_FULL_BOX_DEBUG"));
    RCLCPP_INFO(get_logger(),"B121 model tracking: %s",b121_tracking_?"ON (display only)":"OFF");
    joint_top_enabled_=declare_parameter<bool>("preview_experimental_joint_top",envFlag("B54_EXPERIMENTAL_JOINT_TOP"));
    display_kalman_enabled_=declare_parameter<bool>("preview_display_kalman",displayKalmanDefault());
    jitter_audit_enabled_=declare_parameter<bool>("preview_jitter_audit",envFlag("B54_JITTER_AUDIT"));
    RCLCPP_INFO(get_logger(),"B54 preview: target=%s KF=%d rigid_depth=%d joint_top=%d jitter_audit=%d",
      flip_target_.c_str(),int(display_kalman_enabled_),int(rigid_depth_track_),int(joint_top_enabled_),int(jitter_audit_enabled_));
    auto trace_qos=rclcpp::QoS(20).best_effort();
    if(replay_reliable)trace_qos.reliable();
    if(jitter_audit_enabled_){
      jitter_pub_=create_publisher<Array>("/br/diagnostics/b54_jitter",rclcpp::QoS(20).best_effort());
      trace_pub_=create_publisher<Array>("/br/diagnostics/b54_trace",trace_qos);
    }
    b123_shadow_=envFlag("B123_SHADOW");
    b123_edge_shadow_=b123_shadow_&&envFlag("B123_EDGE_SHADOW");
    if(b123_shadow_){
      if(!trace_pub_)trace_pub_=create_publisher<Array>("/br/diagnostics/b54_trace",trace_qos);
      const char* order=std::getenv("B123_KPT_ORDER");
      const char* expected=std::getenv("B123_EXPECTED_ROI_SHA256");
      b123_expected_sha_=expected?expected:"";
      b123_loaded_sha_=roi_engine_?roi_engine_->loaded_sha256:"";
      b123_order_defined_=observation_mode_=="r9_three_models"&&order&&
        nvwa::b123::verifiedOrderDigest(b123_loaded_sha_,b123_expected_sha_,order);
      RCLCPP_INFO(get_logger(),"B123 ROI SHA256 loaded=%s expected=%s",
        b123_loaded_sha_.empty()?"UNAVAILABLE":b123_loaded_sha_.c_str(),
        b123_expected_sha_.empty()?"UNDECLARED":b123_expected_sha_.c_str());
      RCLCPP_INFO(get_logger(),"B123 SHADOW ONLY: order_defined=%d mapping=%s",
        int(b123_order_defined_),b123_order_defined_?nvwa::b123::order_mapping:"UNDEFINED");
    }
    const double sync_ms=declare_parameter<double>("rgbd_sync_tolerance_ms",12.);
    if(!std::isfinite(sync_ms)||sync_ms<0.||sync_ms>16.)
      throw std::invalid_argument("rgbd_sync_tolerance_ms must be 0..16 (30 FPS)");
    rgbd_sync_ns_=int64_t(sync_ms*1000000.);
    if(depth_preview_) {
      depth_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      rclcpp::SubscriptionOptions dopt;dopt.callback_group=depth_group_;
      auto depth_topic=declare_parameter<std::string>("aligned_depth_topic","/br/wrist/aligned_depth_to_color/image_raw");
      auto info_topic=declare_parameter<std::string>("color_info_topic","/br/wrist/color/camera_info");
      depth_sub_=create_subscription<Image>(depth_topic,replay_qos(4),
        [this](Image::ConstSharedPtr m){
          std::lock_guard<std::mutex> l(depth_mutex_);
          const auto frame=m->header.frame_id;const auto stamp=stampNs(*m);
          if(stamp<calibration_since_ns_)return;
          if(depths_.insert(frame,stamp,std::move(m))&&replay_ack_pub_)
            publishReplayAck("depth",stamp,frame);
        },dopt);
      info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>(info_topic,replay_qos(4),
        [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr m){
          std::lock_guard<std::mutex> l(depth_mutex_);
          const auto frame=m->header.frame_id;
          const auto stamp=int64_t(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
          if(frame.empty()||stamp<=0||m->header.stamp.nanosec>=1000000000u)return;
          if(stamp<=latest_info_stamp_){
            // A backward ROS clock jump may put the previous acquisition in
            // the future. Accept a fresh new epoch only in that case, not
            // an ordinary late/out-of-order CameraInfo.
            if(stamp<latest_info_stamp_&&latest_info_stamp_>now().nanoseconds()&&fresh(stamp)){
              infos_.clear();depths_.clear();latest_calibration_.reset();
              calibration_since_ns_=stamp;latest_info_stamp_=0;
            }else return;
          }
          if(!latest_calibration_||!b54aux::sameCalibration(*latest_calibration_,*m)){
            // Initial calibration does not discard a preceding depth callback.
            if(latest_calibration_){depths_.clear();infos_.clear();calibration_since_ns_=stamp;}
            latest_calibration_=m;calibration_epoch_->fetch_add(1);
          }
          latest_info_stamp_=stamp;
          if(infos_.insert(frame,stamp,std::move(m))&&replay_ack_pub_)
            publishReplayAck("info",stamp,frame);
        },dopt);
    }
    const auto aux_config=b54aux::Config::env();
    if(!aux_config.stone_engine.empty()||!aux_config.logo_engine.empty()){
      if(!depth_preview_)throw std::runtime_error("B54 auxiliary vision requires existing RGB-D caches in dual/compare mode");
      auto pub=create_publisher<Array>("/br/diagnostics/b54_aux_preview",rclcpp::SensorDataQoS().keep_last(2));
      aux_=std::make_unique<b54aux::Worker>(aux_config,pub,[this](Image::ConstSharedPtr rgb){
        b54aux::AuxInput out;out.rgb=rgb;
        const auto m=captureRgbd(*rgb,stampNs(*rgb),"AUX");
        out.info=m.info;out.calibration_epoch=m.calibration_epoch;out.epoch_source=calibration_epoch_;
        if(coherent(m))out.depth=m.depth;
        return out;
      },[this]{return now().nanoseconds();});
      aux_->start();
      RCLCPP_INFO(get_logger(),"Auxiliary Stone/Logo worker shares BoxPipeline input; no additional RGB DDS subscription");
    }
    stats_timer_=create_wall_timer(std::chrono::seconds(1),[this]{publishStats();});

    dispatcher_=std::thread([this]{dispatchLoop();});
    pose_worker_=std::thread([this]{poseLoop();});
    seg_worker_=std::thread([this]{segLoop();});
    if(observation_mode_!="legacy")roi_worker_=std::thread([this]{roiLoop();});
    if(b123_shadow_)b123_worker_=std::thread([this]{b123ShadowLoop();});
    if(depth_preview_)geometry_worker_=std::thread([this]{geometryLoop();});
    if(render_enabled_)render_worker_=std::thread([this]{renderLoop();});
    RCLCPP_INFO(get_logger(),
      "Box pipeline ready: one image subscription, shared preprocessing, paired Pose+Seg workers, separate TensorRT contexts/streams");
  }

  ~BoxPipeline() override {
    if(aux_)aux_->shutdown();
    if(optical_raw_shm_)optical_raw_shm_->shutdown();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopping_=true;
    }
    dispatch_cv_.notify_all();
    pose_cv_.notify_all();
    seg_cv_.notify_all();
    roi_cv_.notify_all();
    render_cv_.notify_all();
    {
      std::lock_guard<std::mutex> lock(geometry_mutex_);
      geometry_stop_=true;
      geometry_pending_.reset();
    }
    geometry_cv_.notify_all();
    if(dispatcher_.joinable())dispatcher_.join();
    if(pose_worker_.joinable())pose_worker_.join();
    if(seg_worker_.joinable())seg_worker_.join();
    if(roi_worker_.joinable())roi_worker_.join();
    if(render_worker_.joinable())render_worker_.join();
    if(geometry_worker_.joinable())geometry_worker_.join();
    {std::lock_guard<std::mutex> lock(b123_mutex_);b123_stop_=true;}
    b123_cv_.notify_all();
    if(b123_worker_.joinable())b123_worker_.join();
  }

private:
  static int64_t steadyNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  int64_t stampNs(const Image& image) const {
    return int64_t(image.header.stamp.sec)*1000000000LL+image.header.stamp.nanosec;
  }
  bool fresh(int64_t stamp) const {
    const auto current=now().nanoseconds();
    return stamp>0&&current>=stamp&&current-stamp<max_age_ns_;
  }
  static void add(Status& status,const std::string& key,const std::string& value) {
    diagnostic_msgs::msg::KeyValue item;
    item.key=key;item.value=value;
    status.values.push_back(std::move(item));
  }
  void publishReplayAck(const char* stage,int64_t stamp,const std::string& frame){
    Array ack;ack.header.stamp=rclcpp::Time(stamp,RCL_ROS_TIME);ack.header.frame_id=frame;
    Status status;status.name=std::string("b128/replay/")+stage;status.level=Status::OK;
    ack.status.push_back(std::move(status));
    replay_ack_pub_->publish(ack);
  }
  void publishPoseStatus(const Image& image,uint8_t level,const std::string& reason,
                         uint32_t count,uint64_t sequence) {
    Array out;out.header=image.header;
    Status s;s.name="br_tensorrt_pose/frame";s.hardware_id=image.header.frame_id;
    s.level=level;s.message=reason;
    add(s,"frame_sequence",std::to_string(sequence));
    add(s,"detection_count",std::to_string(count));
    add(s,"image_width",std::to_string(image.width));
    add(s,"image_height",std::to_string(image.height));
    add(s,"inference_completed_ns",std::to_string(now().nanoseconds()));
    out.status.push_back(std::move(s));
    pose_status_pub_->publish(out);
  }
  static std::string encodeMask(const std::vector<uint8_t>& mask) {
    std::string out;
    for(size_t i=0;i<mask.size();) {
      if(!mask[i]){++i;continue;}
      const size_t begin=i;
      while(i<mask.size()&&mask[i])++i;
      if(!out.empty())out+=',';
      out+=std::to_string(begin)+":"+std::to_string(i-begin);
      if(out.size()>262144)throw std::runtime_error("Mask serialization budget exceeded");
    }
    return out;
  }
  void publishSeg(const Job& job,const nvwa::SegFrame& result) {
    const auto& image=*job.image;
    Array out;out.header=image.header;
    Status summary;summary.name="seg/frame";summary.hardware_id=image.header.frame_id;
    summary.level=result.instances.empty()?Status::WARN:Status::OK;
    summary.message=result.reason;
    add(summary,"diagnostic_only","true");
    add(summary,"pixel_grid","raw_color");
    add(summary,"width",std::to_string(image.width));
    add(summary,"height",std::to_string(image.height));
    add(summary,"count",std::to_string(result.instances.size()));
    out.status.push_back(std::move(summary));
    size_t serialized_bytes=0;
    for(size_t i=0;i<result.instances.size();++i) {
      const auto& instance=result.instances[i];
      const auto& b=instance.box;
      Status s;s.name="seg/instance/"+std::to_string(i);
      s.hardware_id=image.header.frame_id;s.level=Status::OK;s.message="MASK_CANDIDATE";
      add(s,"class_id",std::to_string(b.class_id));
      static const char* names[]={"block350_red","block350_blue","top200"};
      add(s,"class_name",b.class_id>=0&&b.class_id<3?names[b.class_id]:"unknown");
      add(s,"confidence",std::to_string(b.score));
      add(s,"x1",std::to_string(b.x1));add(s,"y1",std::to_string(b.y1));
      add(s,"x2",std::to_string(b.x2));add(s,"y2",std::to_string(b.y2));
      const auto runs=encodeMask(instance.mask);
      serialized_bytes+=runs.size();
      if(serialized_bytes>1048576)throw std::runtime_error("Frame mask serialization budget exceeded");
      add(s,"mask_runs",runs);
      out.status.push_back(std::move(s));
    }
    seg_pub_->publish(out);
  }

  void onImage(Image::ConstSharedPtr image) {
    if(!image)return;
    ++received_;
    const auto stamp=stampNs(*image);
    if(image->header.frame_id.empty()||image->header.stamp.nanosec>=1000000000u||
       !fresh(stamp)) {
      ++invalid_frames_;
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(pending_)++overwritten_;
      pending_=image;
      pending_rx_steady_ns_=steadyNs();pending_rx_ros_ns_=now().nanoseconds();
    }
    dispatch_cv_.notify_one();
    if(optical_raw_shm_)optical_raw_shm_->submit(image);
    if(aux_)aux_->submit(std::move(image));
  }

  RgbdMatch captureRgbd(const Image& image,int64_t stamp,const char* phase){
    RgbdMatch out;out.phase=phase;
    std::lock_guard<std::mutex> l(depth_mutex_);
    out.calibration_epoch=calibration_epoch_->load();
    if(stamp<calibration_since_ns_)return out;
    const auto pair=nvwa::matchAcquisition(depths_,infos_,image.header.frame_id,stamp,rgbd_sync_ns_);
    const auto* d=pair.depth;
    const auto* k=pair.info;
    if(d){out.depth=d->value;out.depth_delta=d->stamp_ns-stamp;}
    if(k){out.info=k->value;out.info_delta=k->stamp_ns-stamp;}
    // CameraInfo is calibration, not another exposure. In a fixed epoch
    // use the already validated same-camera calibration when the per-frame
    // metadata callback is missing. RGB/depth exposure gate is unchanged.
    if(!out.info&&out.depth&&latest_calibration_&&
       latest_calibration_->header.frame_id==image.header.frame_id&&
       latest_calibration_->width==image.width&&latest_calibration_->height==image.height&&
       (int64_t(latest_calibration_->header.stamp.sec)*1000000000LL+latest_calibration_->header.stamp.nanosec)<=stamp&&stamp>=calibration_since_ns_){
      out.info=latest_calibration_;out.info_delta=0;out.cached_calibration=true;
    }
    return out;
  }
  bool coherent(const RgbdMatch& m) const {
    return m.depth&&m.info&&std::abs(m.depth_delta-m.info_delta)<=rgbd_sync_ns_;
  }
  void improveRgbd(RgbdMatch& current,RgbdMatch candidate) const {
    // Prefer a complete coherent acquisition, then number of available inputs.
    // Never combine independent snapshots across the three-way timing gate.
    if(current.calibration_epoch!=candidate.calibration_epoch){
      current=std::move(candidate);return;
    }
    const bool a=coherent(current),b=coherent(candidate);
    const int ac=int(bool(current.depth))+int(bool(current.info));
    const int bc=int(bool(candidate.depth))+int(bool(candidate.info));
    const auto distance=[](const RgbdMatch& m){return std::abs(m.depth_delta)+std::abs(m.info_delta);};
    if((b&&!a)||(b==a&&(bc>ac||(bc==ac&&distance(candidate)<distance(current)))))
      current=std::move(candidate);
  }
  void dispatchLoop() {
    for(;;) {
      Image::ConstSharedPtr image;
      uint64_t sequence=0;int64_t rx_steady=0,rx_ros=0;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        dispatch_cv_.wait(lock,[this]{
          return stopping_||(pending_&&!pose_busy_&&!seg_busy_);
        });
        if(stopping_)return;
        image=std::move(pending_);
        rx_steady=pending_rx_steady_ns_;rx_ros=pending_rx_ros_ns_;
        pending_.reset();
        pose_busy_=true;seg_busy_=true;
        sequence=++sequence_;
      }
      const auto begin=std::chrono::steady_clock::now();
      const auto begin_ns=steadyNs();
      try {
        RgbdMatch early;
        if(depth_preview_)early=captureRgbd(*image,stampNs(*image),"DISPATCH");
        auto input=std::make_shared<Letterboxed>(
          nvwa_trt::preprocess(*image,pose_engine_->width,pose_engine_->height));
        const auto end_ns=steadyNs();
        {
          std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
          preprocess_latency_.record(begin_ns,end_ns);
        }
        preprocess_ms_=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-begin).count();
        const auto stamp=stampNs(*image);
        if(!fresh(stamp)) {
          ++expired_before_dispatch_;
          publishPoseStatus(*image,Status::WARN,"EXPIRED_AFTER_PREPROCESS",0,sequence);
          publishSegInvalid(*image,"EXPIRED_AFTER_PREPROCESS");
          markWorkersIdle();
          continue;
        }
        auto job=std::make_shared<Job>();
        job->sequence=sequence;job->image=std::move(image);
        job->input=std::move(input);job->stamp_ns=stamp;job->rgbd=std::move(early);
        job->dispatched=std::chrono::steady_clock::now();
        job->rx_steady_ns=rx_steady;job->rx_ros_ns=rx_ros;
        job->dispatch_begin_ns=begin_ns;job->preprocess_end_ns=end_ns;
        prepareZoom(*job);
        // The viewer receives only frames admitted to the paired Pose+Seg pipeline.
        if(debug_pub_)debug_pub_->publish(*job->image);
        {
          std::lock_guard<std::mutex> lock(mutex_);
          pose_job_=job;seg_job_=job;
        }
        ++paired_frames_;
        pose_cv_.notify_one();seg_cv_.notify_one();
      } catch(const std::exception& e) {
        ++preprocess_errors_;
        RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,
          "Shared preprocessing failed: %s",e.what());
        if(image) {
          publishPoseStatus(*image,Status::ERROR,"PREPROCESS_ERROR",0,sequence);
          publishSegInvalid(*image,"PREPROCESS_ERROR");
        }
        markWorkersIdle();
      }
    }
  }
  void markWorkersIdle() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pose_busy_=false;seg_busy_=false;
    }
    dispatch_cv_.notify_one();
  }
  void poseLoop() {
    for(;;) {
      std::shared_ptr<Job> job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        pose_cv_.wait(lock,[this]{return stopping_||bool(pose_job_);});
        if(stopping_)return;
        job=std::move(pose_job_);
      }
      const auto worker_start=steadyNs();
      if(!job->crop_pass)runPose(*job);
      if(!job->targeted()||job->crop_pass)runZoomPose(*job);
      {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        pose_wall_latency_.record(worker_start,steadyNs());
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        pose_busy_=false;
        if(!seg_busy_)finishPair(job);
      }
      dispatch_cv_.notify_one();
    }
  }
  void segLoop() {
    for(;;) {
      std::shared_ptr<Job> job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        seg_cv_.wait(lock,[this]{return stopping_||bool(seg_job_);});
        if(stopping_)return;
        job=std::move(seg_job_);
      }
      const auto worker_start=steadyNs();
      if(!job->crop_pass)runSeg(*job);
      if(!job->targeted()||job->crop_pass)runZoomSeg(*job);
      else {
        // Pose writes are published by mutex_. Never read its vector while
        // that worker is still decoding. Blind discovery remains available.
        {
          std::lock_guard<std::mutex> lock(mutex_);
          if(!pose_busy_&&job->pose_ok){
            job->discovery_pose=job->pose_boxes;job->discovery_pose_ready=true;
          }
        }
        prepareZoom(*job,true);
      }
      {
        std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
        seg_wall_latency_.record(worker_start,steadyNs());
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        seg_busy_=false;
        if(!pose_busy_)finishPair(job);
      }
      dispatch_cv_.notify_one();
    }
  }
  // Called under mutex_ only when both inference workers finished this job.
  void finishPair(const std::shared_ptr<Job>& job) {
    // The two global workers have joined. Hand at most one crop back to
    // the same engine owners without releasing the dispatch slot. Neither
    // worker waits on the other while holding a GPU admission guard.
    if(!stopping_&&job->targeted()&&!job->crop_pass&&job->zoom_input&&
       job->seg_ok&&job->pose_ok&&fresh(job->stamp_ns)){
      job->crop_pass=true;
      pose_busy_=seg_busy_=true;
      pose_job_=seg_job_=job;
      pose_cv_.notify_one();seg_cv_.notify_one();
      return;
    }
    job->pair_done_ns=steadyNs();
    if(observation_mode_!="legacy"){
      if(!stopping_){
        if(roi_pending_)++roi_dropped_;
        roi_pending_=job;roi_cv_.notify_one();
      }
      return;
    }
    finishReady(job);
  }
  // Both legacy and R9 use the same geometry/render mailbox. Caller holds
  // mutex_; ROI crop/inference/publication run outside this lock.
  void finishReady(const std::shared_ptr<Job>& job) {
    pipeline_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-job->dispatched).count();
    if(depth_preview_&&!stopping_) {
      // Only pointer transfer under the inference mutex. The geometry worker
      // independently prepares the same masks and RGB diagnostic canvas.
      // Gate on acquisition cadence, not variable GPU completion cadence.
      // A 30Hz camera must not lose a frame just because this pair finished
      // a few milliseconds sooner than the previous pair.
      const auto tick=job->stamp_ns;
      if(last_geometry_stamp_ns_>tick&&last_geometry_stamp_ns_-tick>1000000000LL)
        last_geometry_stamp_ns_=0; // ROS clock reset
      const bool rate_ok=!last_geometry_stamp_ns_||
        (tick>last_geometry_stamp_ns_&&tick-last_geometry_stamp_ns_>=30000000LL);
      const bool current=fresh(tick);
      if(rate_ok&&current){
        // Give delayed aligned depth a second nonblocking chance before pinning
        // the job; never wait for it or block the RGB inference workers on DDS.
        if(!coherent(job->rgbd)||job->rgbd.depth_delta||job->rgbd.info_delta)
          improveRgbd(job->rgbd,captureRgbd(*job->image,job->stamp_ns,"PAIR_COMPLETE"));
        bool queued=false;
        {std::lock_guard<std::mutex> lock(geometry_mutex_);
          if(!geometry_stop_){if(geometry_pending_)++geometry_skipped_;geometry_pending_=job;queued=true;}}
        if(queued){last_geometry_stamp_ns_=tick;++geometry_enqueued_;geometry_cv_.notify_one();}
      }else{
        ++geometry_gate_skipped_;
        if(!current)++geometry_stale_gate_skipped_;else ++geometry_rate_gate_skipped_;
      }
    }
    if(render_enabled_&&!stopping_) {
      if(render_pending_)++render_dropped_;
      render_pending_=job;
      render_cv_.notify_one();
    }
  }
  void roiLoop(){
    for(;;){
      std::shared_ptr<Job> job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        roi_cv_.wait(lock,[this]{return stopping_||roi_pending_;});
        if(stopping_)return;
        job=std::move(roi_pending_);
      }
      if(!fresh(job->stamp_ns)){++roi_expired_;continue;}
      const auto begin=steadyNs();job->roi_begin_ns=begin;
      try{
        finishZoom(*job);
        job->roi_reason=roi_engine_?"NO_MATCH":"DETECT_SEG_ONLY";
        if(roi_engine_&&job->pose_ok&&job->seg_ok){
          std::vector<bool> merged_seg,merged_pose;
          mergeFlags(*job,merged_seg,merged_pose);
          const auto& im=*job->image;
          auto assoc=nvwa::fusePreviewInstances(job->pose_boxes,job->seg_frame.instances,
            merged_pose,merged_seg,int(im.width),int(im.height),job->debug_far?&job->raw_matches:nullptr);
          if(b123_shadow_){
            job->b123_roi_seg_to_pose=assoc.seg_to_pose;
            job->b123_roi_stage.assign(job->pose_boxes.size(),"UNMATCHED");
            job->b123_roi_audit.resize(job->pose_boxes.size());
            for(size_t i=0;i<assoc.pose_to_seg.size();++i)
              if(assoc.pose_to_seg[i]>=0)job->b123_roi_stage[i]="MATCHED_NOT_BATCHED";
          }
          cv::Mat raw(int(im.height),int(im.width),CV_8UC3,const_cast<uint8_t*>(im.data.data()),im.step),rgb;
          if(im.encoding=="bgr8")cv::cvtColor(raw,rgb,cv::COLOR_BGR2RGB);else rgb=raw;
          std::vector<size_t> matched;
          for(size_t i=0;i<assoc.pose_to_seg.size();++i)if(assoc.pose_to_seg[i]>=0)matched.push_back(i);
          // Higher-confidence associated observations first when the frame budget
          // is tight; keep every accepted detector/segmentation regardless.
          std::stable_sort(matched.begin(),matched.end(),[&](size_t a,size_t b){
            const auto score=[&](size_t i){
              const auto& p=job->pose_boxes[i];const auto& s=job->seg_frame.instances[size_t(assoc.pose_to_seg[i])].box;
              return std::min(p.score,s.score);
            };return score(a)>score(b);
          });
          // Reuse only a completed prediction on the exact global mask in this job.
          std::vector<std::optional<nvwa_trt::R9Keypoints>> raw_roi(job->seg_frame.instances.size());
          job->roi_matched=int(matched.size());
          // A bounded current-frame worker; no waiting for previous jobs.
          // If an overloaded frame runs out of budget, keep its real detections
          // and masks; missing keypoints remain explicitly zero confidence.
          const auto budget=[&]{return fresh(job->stamp_ns)&&steadyNs()-begin<20000000LL;};
          for(size_t offset=0;offset<matched.size()&&budget();){
            std::array<nvwa_trt::R9Roi,nvwa_trt::r9_max_batch> transforms;
            std::array<size_t,nvwa_trt::r9_max_batch> indices{};
            int n=0;
            while(offset<matched.size()&&n<nvwa_trt::r9_max_batch&&budget()){
              const size_t i=matched[offset++];
              const auto roi=nvwa_trt::prepareR9Roi(rgb,job->seg_frame.instances[size_t(assoc.pose_to_seg[i])],roi_engine_->input(n));
              if(!roi){if(b123_shadow_)job->b123_roi_stage[i]="CROP_REJECTED";continue;}
              if(b123_shadow_)job->b123_roi_stage[i]="PREPARED_NOT_INFERRED";
              transforms[n]=*roi;indices[n++]=i;
            }
            if(!n||!budget())break;
            const auto remain=std::min<int64_t>(max_age_ns_-(now().nanoseconds()-job->stamp_ns),20000000LL-(steadyNs()-begin));
            if(remain<=0)break;
            if(b123_shadow_)for(int j=0;j<n;++j)job->b123_roi_stage[indices[j]]="INFERENCE_STARTED";
            const float* output=roi_engine_->infer(n,std::max<int64_t>(1,std::min<int64_t>(8,remain/1000000LL)));
            if(b123_shadow_)for(int j=0;j<n;++j)job->b123_roi_stage[indices[j]]="INFERRED_NOT_DECODED";
            ++job->roi_batches;job->roi_infer_ms+=roi_engine_->wall_ms;job->roi_wait_ms+=roi_engine_->wait_ms;
            for(int j=0;j<n;++j){
              const auto k=nvwa_trt::decodeR9Roi(output+size_t(j)*nvwa_trt::r9_output_elements,
                transforms[j],int(im.width),int(im.height));
              raw_roi.at(assoc.pose_to_seg.at(indices[j]))=k;
              job->pose_boxes[indices[j]].keypoints=k.points;
              if(b123_shadow_){job->b123_roi_stage[indices[j]]="DECODE_COMPLETE";job->b123_roi_audit[indices[j]]=k;}
              ++job->roi_processed;if(k.count>=4)++job->roi_valid;
            }
          }
          const bool pair_shadow=job->hasPairMasks();
          if(job->targeted()&&(pair_shadow||job->far_children.valid()||job->far_single[0]>=0)){
            const char* flag=std::getenv("B131_SEG_ROI");
            const char* pnp=std::getenv("B130_PNP_V6");
            const bool seg_roi=b123_order_defined_&&(!flag||std::string(flag)!="0")&&
              (!pnp||std::string(pnp)!="0");
            try{
              static_assert(nvwa_trt::r9_max_batch>=6,"Three independent towers require six ROI batch slots");
              std::array<nvwa_trt::R9Roi,6> transforms;
              int count=0;std::array<int,6> layers{};
              // Use one bounded local batch and keep the original mask identity.
              // Each disjoint tower uses its own current global Seg masks.
              const bool upper_first=job->far_pose[0]<0&&job->far_pose[1]>=0;
              for(int slot=0;slot<2;++slot){
                const int k=upper_first?1-slot:slot;
                const int pi=job->far_pose[k];
                const int index=job->far_children.valid()?(k?job->far_children.upper:job->far_children.lower):job->far_single[k];
                if(!pair_shadow&&index<0)continue;
                auto& state=job->local_roi_state[k];
                if(!pair_shadow&&pi<0&&!nvwa::b131::allowSegRoi(seg_roi,job->far_children,job->zoom_seg,k,pi)){
                  state="NO_MATCH";continue;
                }
                state="BUDGET";
                if(pair_shadow&&job->pair_crop_masks[k]<0){
                  const int source=k?job->pair_search.upper:job->pair_search.lower;
                  if(source>=0&&size_t(source)<raw_roi.size()&&raw_roi[source]&&
                     (!job->local_layers||job->pairMask(k).mask==job->seg_frame.instances[source].mask)){
                    const auto& measured=*raw_roi[source];
                    auto& observation=job->seg_roi[k].emplace(job->pairMask(k).box);
                    observation.keypoints=measured.points;
                    job->far_corners[k]=measured.count;
                    job->local_roi_decode[k]=measured.audit_reason;
                    state="PAIR_GLOBAL_MASK_KPT8";
                    continue;
                  }
                }
                if(!budget())continue;
                const auto& mask=pair_shadow?job->pairMask(k):job->zoom_seg.at(index);
                const auto roi=nvwa_trt::prepareR9Roi(rgb,mask,roi_engine_->input(count));
                if(!roi){state="CROP_REJECTED";continue;}
                transforms[count]=*roi;layers[count++]=k;
              }
              for(int position=0;position<2&&pair_shadow;++position){
                const int extra=job->third_pair_search.valid()?((position+int(job->sequence%2))%2):position;
                const auto& search=extra?job->third_pair_search:job->second_pair_search;
                auto& observations=extra?job->third_pair_roi:job->second_pair_roi;
                if(!search.valid())continue;
                for(int k=0;k<2;++k){
                  const int index=k?search.upper:search.lower;
                  if(const auto& measured=raw_roi.at(index)){
                    if(measured->count>=nvwa::b131::minimumPairCorners(k,job->zoom_mode==7)){
                      auto& observation=observations[k].emplace(job->seg_frame.instances.at(index).box);
                      observation.keypoints=measured->points;
                    }
                    continue;
                  }
                  if(!budget())continue;
                  const auto& mask=job->seg_frame.instances.at(index);
                  const auto roi=nvwa_trt::prepareR9Roi(rgb,mask,roi_engine_->input(count));
                  if(!roi)continue;
                  transforms[count]=*roi;layers[count++]=2+extra*2+k;
                }
              }
              if(count&&budget()){
                const auto remain=std::min<int64_t>(max_age_ns_-(now().nanoseconds()-job->stamp_ns),
                  20000000LL-(steadyNs()-begin));
                const int wait_ms=int(std::max<int64_t>(1,std::min<int64_t>(8,remain/1000000LL)));
                const float* output=roi_engine_->infer(count,wait_ms);
                ++job->roi_batches;job->roi_infer_ms+=roi_engine_->wall_ms;job->roi_wait_ms+=roi_engine_->wait_ms;
                // Admission is bounded above. Decode both layers of an admitted
                // batch even when inference consumed the remaining ROI budget.
                for(int j=0;j<count;++j){
                  const auto local=nvwa_trt::decodeR9Roi(output+size_t(j)*nvwa_trt::r9_output_elements,
                    transforms[j],int(im.width),int(im.height));
                  const int k=layers[j];
                  if(k>=2){
                    if(local.count>=nvwa::b131::minimumPairCorners(k%2,job->zoom_mode==7)){
                      const bool third=k>=4;
                      const auto& search=third?job->third_pair_search:job->second_pair_search;
                      auto& observations=third?job->third_pair_roi:job->second_pair_roi;
                      const int layer=k%2;
                      const int index=layer?search.upper:search.lower;
                      auto& observation=observations[layer].emplace(job->seg_frame.instances.at(index).box);
                      observation.keypoints=local.points;
                    }
                    continue;
                  }
                  const int pi=job->far_pose[k];
                  job->far_corners[k]=local.count;
                  job->local_roi_decode[k]=local.audit_reason;
                  if(pair_shadow){
                    auto& observation=job->seg_roi[k].emplace(job->pairMask(k).box);
                    observation.keypoints=local.points;
                    job->local_roi_state[k]="PAIR_SEG_KPT8";
                  }else if(pi>=0){
                    job->zoom_pose.at(size_t(pi)).keypoints=local.points;
                    job->local_roi_state[k]="DET_SEG";
                  }else{
                    const int index=k?job->far_children.upper:job->far_children.lower;
                    auto& observation=job->seg_roi[k].emplace(job->zoom_seg.at(index).box);
                    observation.keypoints=local.points;
                    job->local_roi_state[k]="SEG_ONLY";
                  }
                }
              }
              // Reinspect just the incomplete layer of a current pair. Scale
              // around the observed mask; the other layer keeps its own result.
              if(pair_shadow&&budget()){
                const int k=job->far_corners[0]<4?0:1;
                const bool partial=job->seg_roi[k]&&job->far_corners[k]>=2&&
                  job->far_corners[k]<4&&job->far_corners[1-k]>=4;
                if(partial){
                  const auto crop=nvwa_trt::prepareR9Roi(rgb,job->pairMask(k),roi_engine_->input(0),1.12);
                  if(crop&&budget()){
                    job->local_roi_state[k]="PAIR_SCALE_RETRY";
                    const auto* raw_output=roi_engine_->infer(1,1);
                    ++job->roi_batches;
                    job->roi_infer_ms+=roi_engine_->wall_ms;
                    job->roi_wait_ms+=roi_engine_->wait_ms;
                    const auto retry=nvwa_trt::decodeR9Roi(raw_output,*crop,int(im.width),int(im.height));
                    if(nvwa_trt::agreesWithPartial(*job->seg_roi[k],retry)){
                      job->seg_roi[k]->keypoints=retry.points;
                      job->far_corners[k]=retry.count;
                      job->local_roi_decode[k]=retry.audit_reason;
                      job->local_roi_state[k]="PAIR_SCALE_RECOVERED";
                    }
                  }
                }
              }
            }catch(const std::exception&){
              for(int k=0;k<2;++k)if(!job->seg_roi[k]){
                job->local_roi_state[k]="ERROR";
                job->far_corners[k]=-1;
              }
            }
          }
          job->roi_reason=job->roi_matched==0?"NO_MATCH":
            job->roi_processed<job->roi_matched?"PARTIAL_BUDGET_OR_CROP":
            job->roi_valid?"ROI_READY":"NO_VALID_CORNERS";
        }else if(roi_engine_)job->roi_reason="MISSING_DETECT_OR_SEG";
      }catch(const nvwa::GpuAdmissionTimeout&){
        job->roi_reason="ROI_GPU_ADMISSION_TIMEOUT";++roi_admission_timeout_;
      }catch(const std::exception& e){
        ++roi_errors_;job->roi_reason="ROI_INFERENCE_OR_DECODE_ERROR";
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"R9 ROI: %s",e.what());
      }
      job->roi_done_ns=steadyNs();job->roi_ms=double(job->roi_done_ns-begin)*1e-6;
      roi_ms_=job->roi_ms;roi_infer_ms_=job->roi_infer_ms;roi_wait_ms_=job->roi_wait_ms;
      roi_matched_+=job->roi_matched;roi_processed_+=job->roi_processed;roi_valid_+=job->roi_valid;roi_batches_+=job->roi_batches;
      if(!fresh(job->stamp_ns)){++roi_expired_;continue;}
      if(job->targeted()){
        if(job->far_children.valid()&&!job->pair_search.valid()){
          auto masks=std::make_shared<std::array<nvwa::SegInstance,2>>();
          for(int i=0;i<2;++i){
            auto& child=job->zoom_seg[i?job->far_children.upper:job->far_children.lower];
            (*masks)[i].box=child.box;(*masks)[i].mask.swap(child.mask);
          }
          job->local_layers=std::move(masks);
        }else if(job->far_single[0]>=0){
          auto masks=std::make_shared<std::array<nvwa::SegInstance,2>>();
          for(int i=0;i<2;++i)if(job->far_single[i]>=0){
            auto& child=job->zoom_seg.at(size_t(job->far_single[i]));
            (*masks)[i].box=child.box;(*masks)[i].mask.swap(child.mask);
          }
          job->local_novel=std::move(masks);
        }
        job->zoom_input.reset();
        if(job->zoom_mode!=7)for(auto& s:job->zoom_seg)std::vector<uint8_t>().swap(s.mask);
      }
      // Keep wire format and acquisition header. Don't publish detector-only
      // boxes as keypoint observations. Sparse points remain confidence zero.
      std::vector<const nvwa::PoseBox*> valid;
      // Active additions are preview-only observations, not extra raw
      // keypoint wire messages (raw Seg was published by the Seg worker).
      const size_t publish_count=job->zoom_split_applied?job->zoom_publish_pose_count:
        job->zoom_added?job->zoom_global_pose:job->pose_boxes.size();
      for(size_t i=0;i<publish_count;++i)if(nvwa_trt::r9ValidCorners(job->pose_boxes[i])>=4)
        valid.push_back(&job->pose_boxes[i]);
      uint32_t index=0;
      for(const auto* b:valid){
        Keypoints out;out.header=job->image->header;
        out.class_id=static_cast<uint8_t>(b->class_id);out.detection_index=index++;
        out.frame_detection_count=static_cast<uint32_t>(valid.size());out.confidence=b->score;
        out.bbox.x_offset=uint32_t(std::max(0.f,b->x1));out.bbox.y_offset=uint32_t(std::max(0.f,b->y1));
        out.bbox.width=uint32_t(std::max(0.f,b->x2-b->x1));out.bbox.height=uint32_t(std::max(0.f,b->y2-b->y1));
        for(int k=0;k<8;++k){
          out.keypoints[k].x=b->keypoints[k].x;out.keypoints[k].y=b->keypoints[k].y;
          out.keypoint_confidence[k]=b->keypoints[k].confidence;
        }
        pose_pub_->publish(out);
      }
      publishPoseStatus(*job->image,valid.empty()?Status::WARN:Status::OK,
        valid.empty()?job->roi_reason:"DETECTIONS_READY",static_cast<uint32_t>(valid.size()),job->sequence);
      ++roi_completed_;
      if(trace_pub_){
        Array trace;trace.header=job->image->header;Status row;row.name="b56/trace/roi";
        add(row,"sequence",std::to_string(job->sequence));add(row,"mode",observation_mode_);
        add(row,"reason",job->roi_reason);add(row,"matched",std::to_string(job->roi_matched));
        add(row,"processed",std::to_string(job->roi_processed));add(row,"valid",std::to_string(job->roi_valid));
        add(row,"batches",std::to_string(job->roi_batches));add(row,"wall_ms",std::to_string(job->roi_ms));
        add(row,"infer_wall_ms",std::to_string(job->roi_infer_ms));add(row,"gpu_wait_ms",std::to_string(job->roi_wait_ms));
        add(row,"queue_ms",std::to_string(double(begin-job->pair_done_ns)*1e-6));
        add(row,"acquisition_to_ready_ms",std::to_string(double(now().nanoseconds()-job->stamp_ns)*1e-6));
        trace.status.push_back(std::move(row));trace_pub_->publish(trace);
      }
      {std::lock_guard<std::mutex> lock(mutex_);if(!stopping_)finishReady(job);}
    }
  }
  // Debug-only, same-acquisition aligned depth. Never reuse a previous
  // acquisition's fitted points or publish this as motion/pose authority.
  static bool displayKalmanDefault(){
    const char* p=std::getenv("B54_DISPLAY_KALMAN");return !p||std::string(p)!="0";
  }
  static nvwa::DisplayBoxSample displaySample(const nvwa::PoseBox& b,int w,int h,bool valid=true){
    nvwa::DisplayBoxSample s;s.box={b.x1,b.y1,b.x2,b.y2};s.cls=b.class_id;s.score=b.score;s.valid=valid;
    for(size_t i=0;i<b.keypoints.size();++i){
      const auto& p=b.keypoints[i];
      s.points[i]={p.x,p.y,p.confidence,std::isfinite(p.x)&&std::isfinite(p.y)&&
        std::isfinite(p.confidence)&&p.x>=0&&p.y>=0&&p.x<w&&p.y<h};
    }
    return s;
  }
  static std::vector<nvwa::DisplayBoxResult> displayPose(nvwa::PreviewDisplayKalman& filter,
      const Job& job,const std::vector<bool>& merged,bool enabled){
    std::vector<nvwa::DisplayBoxSample> input;
    for(size_t i=0;i<job.pose_boxes.size();++i)
      input.push_back(displaySample(job.pose_boxes[i],int(job.image->width),int(job.image->height),
        job.pose_ok&&(i>=merged.size()||!merged[i])));
    if(enabled)return filter.update(input,job.stamp_ns,false); // geometry identity is not the transient YOLO class
    filter.reset();std::vector<nvwa::DisplayBoxResult> out(input.size());
    for(size_t i=0;i<input.size();++i)out[i].sample=input[i];return out;
  }
  struct WeightedRow {
    size_t row=0;
    nvwa::FusionObservation observation;
    int direction=-1;
    double red_angle=-1.;
    std::optional<nvwa::LocalCube> cube;
    bool inferred=false;
    size_t seg_index=0;
    Eigen::Vector3d red_axis=Eigen::Vector3d::Zero();
    int pose_index=-1;
    size_t plane_count=0;
    std::array<double,4> display_box{};
    int pure_front_color=-1;
    std::array<double,4> cad_display_box{};
    bool cad_display_valid=false;
    bool metric_top=false;
    std::optional<nvwa::LocalCube> shown_cube;
    uint64_t rigid_display_id=0;
    bool rigid_display_rejected=false;
    double span_quality=0.;
    bool current_raw_mask=false;
    std::vector<Eigen::Vector3d> b121_cloud;
    std::vector<Eigen::Vector3d> completion_cloud;
    nvwa::MeasuredCuboid completion_planes;
    int b130_layer=-1;
    bool b130_coasted=false;
    bool b131_lattice=false,b131_far_face=false;
    int b131_child_parent=-1;
    bool b130_layer_partial=false;
    bool b130_pnp_preview=false,b130_pnp_partial=false,b130_pnp_volume=false,b130_pnp_face_supported=false;
  };
  struct B123LegacyEvidence {
    std::optional<cv::Vec3d> plane,center_mm,depth_seed_mm,pre_ordered_mm;
    size_t plane_inliers=0;
    nvwa::b123::MetricFace span_face;
    std::string source="NONE",pre_ordered_source="NONE",dependency="NO_LEGACY",seed_source="NONE";
    bool used_pose_front=false,used_ordered=false;
    int seed_points=0,legacy_pose_index=-1;
    double seed_edge_mm=0.,legacy_edge_mm=0.;
  };
  struct B123SamplingEvidence {
    nvwa::PhysicalSamplingAudit sampling;
    std::string source="RAW_MASK",stage="NOT_REACHED",reason="NOT_REACHED";
    int fit_input=-1;
    // T1: final decision for each geometry Seg index, independent of shadow.
    bool attempted=false,plane_measured=false,cad_available=false;
    size_t plane_max_hits=0,plane_total_hits=0;
    std::string geom_fail_reason="NOT_REACHED",far_reason="NOT_REACHED";
    size_t far_mask_points=0,far_plane_hits=0;
    bool far_plane_hits_available=false;
    // B129 temporal stabiliser (T4). Identity is per physical object and must
    // survive a frame that loses geometry; coasted cubes stay inferred.
    int track_id=0,track_hits=0,track_misses=0,track_class=-2;
    std::string track_state="OFF";
    bool coast_applied=false;
  };
  static void addGeometryAuditFields(Status& row,const B123SamplingEvidence& a){
    add(row,"b129_track_id",std::to_string(a.track_id));
    add(row,"b129_track_state",a.track_state);
    add(row,"coast_applied",a.coast_applied?"true":"false");
    add(row,"b129_track_hits",std::to_string(a.track_hits));
    add(row,"b129_track_misses",std::to_string(a.track_misses));
    add(row,"b129_track_class",a.track_class>=0?std::to_string(a.track_class):"--");
    add(row,"geom_fail_reason",a.geom_fail_reason);
    add(row,"geom_attempted",a.attempted?"true":"false");
    add(row,"geom_plane_measured",a.plane_measured?"true":"false");
    add(row,"geom_cad_available",a.cad_available?"true":"false");
    add(row,"geom_stage",a.stage);add(row,"geom_mask_source",a.source);
    const auto count=[&](int n){return a.sampling.available?std::to_string(n):std::string("--");};
    add(row,"geom_sample_probes",count(a.sampling.probes));
    add(row,"geom_mask_probes",count(a.sampling.mask));
    add(row,"geom_mask_raw_valid",count(a.sampling.raw_valid));
    add(row,"geom_mask_eroded_valid",count(a.sampling.eroded_valid));
    add(row,"geom_mask_sampled",count(a.sampling.actual));
    add(row,"geom_fit_input",a.fit_input>=0?std::to_string(a.fit_input):"--");
    add(row,"geom_plane_max_hits",a.plane_measured?std::to_string(a.plane_max_hits):"--");
    add(row,"geom_plane_total_hits",a.plane_measured?std::to_string(a.plane_total_hits):"--");
    add(row,"geom_plane_max_fraction",a.plane_measured&&a.fit_input>0?
      cv::format("%.6f",double(a.plane_max_hits)/a.fit_input):"--");
    add(row,"geom_far_reason",a.far_reason);
    add(row,"geom_far_n_mask",a.far_mask_points?std::to_string(a.far_mask_points):"--");
    add(row,"geom_far_n_plane",a.far_plane_hits_available?std::to_string(a.far_plane_hits):"--");
    add(row,"geom_far_fraction",a.far_plane_hits_available&&a.far_mask_points?
      cv::format("%.6f",double(a.far_plane_hits)/a.far_mask_points):"--");
  }
  struct B123ShadowJob {
    std::shared_ptr<const Job> job;
    std::vector<B123LegacyEvidence> legacy;
    std::vector<B123SamplingEvidence> sampling;
    int64_t queued_ns=0;
  };
  // One independent bounded CPU mailbox; never delay production decisions
  // waiting for PnP. Publish an explicit failed acquisition on overload.
  void publishB123Shadow(const B123ShadowJob& item,const char* skipped=nullptr){
    const auto& job=*item.job;const auto& im=*job.image;
    Array audit;audit.header=im.header;
    Status meta;meta.name="b123/shadow/frame";
    add(meta,"sequence",std::to_string(job.sequence));
    add(meta,"stamp_ns",std::to_string(job.stamp_ns));
    add(meta,"raw_seg_count",std::to_string(item.legacy.size()));
    add(meta,"shadow_only","true");
    add(meta,"queue_status",skipped?skipped:"PROCESSED");
    add(meta,"b123_roi_sha256",b123_loaded_sha_.empty()?"--":b123_loaded_sha_);
    add(meta,"b123_expected_roi_sha256",b123_expected_sha_.empty()?"--":b123_expected_sha_);
    add(meta,"b123_order_manifest",b123_order_defined_?nvwa::b123::order_name:"UNVERIFIED");
    const double queue_wait=skipped?-1.:double(steadyNs()-item.queued_ns)*1e-6;
    audit.status.push_back(std::move(meta));
    cv::Mat K,D;
    const auto& info=job.rgbd.info;
    if(info&&info->width==im.width&&info->height==im.height&&
       info->header.frame_id==im.header.frame_id&&
       info->binning_x<=1&&info->binning_y<=1&&!info->roi.x_offset&&!info->roi.y_offset&&
       (!info->roi.width||info->roi.width==info->width)&&(!info->roi.height||info->roi.height==info->height)&&
       (info->distortion_model=="plumb_bob"||info->distortion_model=="rational_polynomial")&&
       (info->d.empty()||info->d.size()==(info->distortion_model=="plumb_bob"?5u:8u))){
      K=cv::Mat(3,3,CV_64F,const_cast<double*>(info->k.data())).clone();
      if(!info->d.empty())D=cv::Mat(info->d,true);
    }
    const auto str=[](double x){return std::isfinite(x)&&x>=0.?cv::format("%.6f",x):std::string("--");};
    const auto vec=[](const cv::Vec3d& p){return cv::format("%.6f,%.6f,%.6f",p[0],p[1],p[2]);};
    for(size_t si=0;si<std::max<size_t>(1,item.legacy.size());++si){
      const auto eval_start=steadyNs();
      const bool has_seg=si<item.legacy.size()&&si<job.seg_frame.instances.size();
      const auto* seg=has_seg?&job.seg_frame.instances[si]:nullptr;
      const int pi=has_seg&&si<job.b123_roi_seg_to_pose.size()?job.b123_roi_seg_to_pose[si]:-1;
      const auto* pose=pi>=0&&size_t(pi)<job.pose_boxes.size()?&job.pose_boxes[size_t(pi)]:nullptr;
      const auto* legacy=has_seg?&item.legacy[si]:nullptr;
      const int sc=seg?seg->box.class_id:-1,pc=pose?pose->class_id:-1;
      const auto nominal=[](int cls){return cls==0||cls==1?350.:cls==2?200.:0.;};
      const double edge=nominal(sc)==nominal(pc)?nominal(sc):0.;
      cv::Mat mask;
      if(seg&&seg->mask.size()==size_t(im.width)*im.height)
        mask=cv::Mat(int(im.height),int(im.width),CV_8UC1,const_cast<uint8_t*>(seg->mask.data()));
      const bool roi_index=pi>=0&&size_t(pi)<job.b123_roi_stage.size();
      const std::string roi_stage=roi_index?job.b123_roi_stage[size_t(pi)]:
        !job.pose_ok||job.pose_boxes.empty()?"NO_DETECTION":!pose?"NO_ASSOCIATION":"NOT_DECODED";
      const auto* roi=roi_index&&size_t(pi)<job.b123_roi_audit.size()?&job.b123_roi_audit[size_t(pi)]:nullptr;
      const int eligible=pose?nvwa_trt::r9ValidCorners(*pose):0;
      const std::string zero_reason=eligible?"NONE":
        !job.pose_ok||job.pose_boxes.empty()?"NO_DETECTION":
        !pose?"ROI_MISS":
        roi_stage=="DECODE_COMPLETE"&&roi&&roi->raw_count==8&&roi->after_conf==0?"LOW_CONF":
        roi_stage=="DECODE_COMPLETE"&&roi&&roi->raw_count==0?"ROI_MISS":
        roi_stage=="INFERRED_NOT_DECODED"||
        (roi_stage=="DECODE_COMPLETE"&&roi&&roi->after_conf>0)?"KPT_NOT_DECODED":"ROI_MISS";
      nvwa::b123::Result result;result.order_defined=b123_order_defined_;
      if(skipped)result.reason=skipped;
      else if(!has_seg)result.reason="NO_SEG_INSTANCE";
      else {
        const std::array<nvwa::PoseKeypoint2D,8> empty{};
        result=nvwa::b123::solve(pose?pose->keypoints:empty,edge,K,D,int(im.width),int(im.height),
          b123_order_defined_,mask,legacy&&legacy->plane?&*legacy->plane:nullptr);
      }
      Status row;row.name=has_seg?"b123/shadow/instance/"+std::to_string(si):"b123/shadow/no_instance";
      row.level=Status::OK;row.message="SHADOW_ONLY";
      add(row,"sequence",std::to_string(job.sequence));
      add(row,"seg_class",std::to_string(sc));add(row,"pose_class",std::to_string(pc));
      add(row,"pose_index",std::to_string(pi));add(row,"b123_nominal_mm",edge?str(edge):"--");
      add(row,"b123_pnp_valid",result.valid?"true":"false");
      add(row,"b123_pnp_reject_reason",result.reason);
      add(row,"b123_pnp_points_used",std::to_string(result.points_used));
      add(row,"b123_pnp_reproj_median_px",str(result.median));
      add(row,"b123_pnp_reproj_max_px",str(result.maximum));
      add(row,"b123_pnp_mask_iou",str(result.mask_iou));
      add(row,"b123_pnp_vs_plane_angle_deg",str(result.plane_angle));
      add(row,"b123_pnp_center_mm",result.valid?vec(result.center):"--");
      add(row,"b123_legacy_center_mm",legacy&&legacy->center_mm?vec(*legacy->center_mm):"--");
      add(row,"b123_center_delta_mm",result.valid&&legacy&&legacy->center_mm?
        str(cv::norm(result.center-*legacy->center_mm)):"--");
      add(row,"b123_pnp_solve_ms",str(result.solve_ms));
      add(row,"b123_pnp_entered_solve",result.entered_solve?"true":"false");
      add(row,"b123_pnp_entered_opencv",result.entered_opencv?"true":"false");
      add(row,"b123_pnp_opencv_ms",str(result.opencv_ms));
      add(row,"b123_queue_wait_ms",str(queue_wait));
      add(row,"b123_roi_stage",roi_stage);
      add(row,"b123_roi_sha256",b123_loaded_sha_.empty()?"--":b123_loaded_sha_);
      add(row,"b123_expected_roi_sha256",b123_expected_sha_.empty()?"--":b123_expected_sha_);
      add(row,"b123_roi_frame_reason",job.roi_reason);
      add(row,"b123_roi_decode_reason",roi?roi->audit_reason:"UNAVAILABLE");
      add(row,"b123_roi_matched",pose?"true":"false");
      add(row,"b123_roi_in_batch",roi_index&&(roi_stage=="PREPARED_NOT_INFERRED"||roi_stage=="INFERENCE_STARTED"||roi_stage=="INFERRED_NOT_DECODED"||roi_stage=="DECODE_COMPLETE")?"true":"false");
      add(row,"b123_roi_inference_completed",roi_stage=="INFERRED_NOT_DECODED"||roi_stage=="DECODE_COMPLETE"?"true":"false");
      add(row,"b123_kpt_tensor_slots_per_anchor","8");
      add(row,"b123_kpt_tensor_anchors","3024");
      add(row,"b123_kpt_raw_count",roi?std::to_string(roi->raw_count):"0");
      add(row,"b123_kpt_after_conf_count",roi?std::to_string(roi->after_conf):"0");
      add(row,"b123_kpt_final_count",std::to_string(eligible));
      add(row,"b123_kpt_zero_reason",zero_reason);
      add(row,"b123_pnp_worst_point_index",result.worst_index>=0?std::to_string(result.worst_index):"--");
      add(row,"b123_pnp_worst_point_px",str(result.maximum));
      add(row,"b123_pnp_worst_point_conf",str(result.worst_conf));
      add(row,"b123_pnp_inlier_count",std::to_string(result.ransac_inliers));
      add(row,"b123_pnp_reproj_inlier_count",std::to_string(result.inliers));
      add(row,"b123_pnp_yaw_gap_pct",str(result.yaw_gap_pct));
      add(row,"b123_pnp_yaw_selection","MIN_ALL_POINT_RMS_EQUIVALENT_FRAME");
      add(row,"b123_depth_seed_center_mm",legacy&&legacy->depth_seed_mm?vec(*legacy->depth_seed_mm):"--");
      add(row,"b123_depth_seed_independent",legacy&&legacy->depth_seed_mm?"true":"false");
      add(row,"b123_depth_seed_source",legacy?legacy->seed_source:"NONE");
      add(row,"b123_depth_seed_points",legacy?std::to_string(legacy->seed_points):"0");
      add(row,"b123_depth_seed_edge_mm",legacy&&legacy->depth_seed_mm?str(legacy->seed_edge_mm):"--");
      add(row,"b123_depth_seed_delta_mm",result.valid&&legacy&&legacy->depth_seed_mm&&edge==legacy->seed_edge_mm?
        str(cv::norm(result.center-*legacy->depth_seed_mm)):"--");
      add(row,"b123_pre_ordered_center_mm",legacy&&legacy->pre_ordered_mm?vec(*legacy->pre_ordered_mm):"--");
      add(row,"b123_legacy_source",legacy?legacy->source:"NONE");
      add(row,"b123_pre_ordered_source",legacy?legacy->pre_ordered_source:"NONE");
      add(row,"b123_legacy_used_pose_front",legacy&&legacy->used_pose_front?"true":"false");
      add(row,"b123_legacy_used_ordered",legacy&&legacy->used_ordered?"true":"false");
      add(row,"b123_legacy_kpt_dependency",legacy?legacy->dependency:"NO_LEGACY");
      add(row,"b123_legacy_pose_index",legacy?std::to_string(legacy->legacy_pose_index):"-1");
      add(row,"b123_legacy_edge_mm",legacy&&legacy->center_mm?str(legacy->legacy_edge_mm):"--");
      add(row,"b123_pnp_ambiguous",result.ambiguous?"true":"false");
      add(row,"b123_kpt_order_defined",result.order_defined?"true":"false");
      add(row,"b123_kpt_order",result.order_defined?nvwa::b123::order_name:"UNDEFINED");
      add(row,"b123_kpt_to_model_vertex",result.order_defined?nvwa::b123::order_mapping:"--");
      add(row,"b123_pnp_rvec_rad",result.valid?vec(result.rvec):"--");
      add(row,"b123_pnp_inliers",std::to_string(result.inliers));
      add(row,"b123_pnp_yaw_index",std::to_string(result.yaw_index));
      add(row,"b123_pnp_yaw_candidates",std::to_string(result.candidates));
      std::string errors;for(double e:result.yaw_rms){if(!errors.empty())errors+=",";errors+=str(e);}
      add(row,"b123_pnp_yaw_rms_px",errors);
      add(row,"b123_depth_plane_inliers",std::to_string(legacy?legacy->plane_inliers:0));
      if(b123_edge_shadow_){
        const auto started=steadyNs();
        nvwa::b123::MaskSpan span;
        if(skipped)span.reason=skipped;
        else if(!legacy||!has_seg)span.reason="NO_SEG_INSTANCE";
        else if(!nvwa::b123::calibrationValid(K,D))span.reason="INVALID_CALIB";
        else span=nvwa::b123::measureMaskSpan(legacy->span_face,mask,K,D);
        add(row,"b123_span_valid",span.valid?"true":"false");
        add(row,"b123_span_reason",span.reason);
        add(row,"b123_span_seg_nominal_mm",nominal(sc)?str(nominal(sc)):"--");
        add(row,"b123_span_facing",str(span.facing));
        add(row,"b123_span_plane_fraction",legacy&&legacy->span_face.available?str(legacy->span_face.fraction):"--");
        for(int axis=0;axis<2;++axis){
          const std::string k=axis?"_v":"_u";
          add(row,"b123_span_depth_mm"+k,str(1000.*span.depth[axis]));
          add(row,"b123_span_rgb_mm"+k,str(1000.*span.rgb[axis]));
          add(row,"b123_span_mad_mm"+k,str(1000.*span.mad[axis]));
          add(row,"b123_span_sections"+k,std::to_string(span.scans[axis]));
        }
        std::string extensions;
        if(span.rgb[0]>=0.&&span.rgb[1]>=0.)for(double x:span.extension){
          if(!extensions.empty())extensions+=",";
          extensions+=cv::format("%.3f",x*1000.);
        }
        add(row,"b123_span_side_extension_mm",extensions.empty()?"--":extensions);
        add(row,"b123_span_ms",skipped?"--":str(double(steadyNs()-started)*1e-6));
      }
      add(row,"b123_instance_eval_ms",skipped?"--":str(double(steadyNs()-eval_start)*1e-6));
      audit.status.push_back(std::move(row));
    }
    for(size_t si=0;si<item.sampling.size();++si){
      const auto& row=item.sampling[si];const auto& a=row.sampling;
      Status s;s.name="b123/shadow/sampling/"+std::to_string(si);s.message="SAMPLING_AUDIT";
      add(s,"sequence",std::to_string(job.sequence));
      add(s,"raw_seg_index",si<item.legacy.size()?std::to_string(si):"-1");
      add(s,"geometry_seg_index",std::to_string(si));
      add(s,"seg_class",si<job.seg_frame.instances.size()?std::to_string(job.seg_frame.instances[si].box.class_id):"-1");
      add(s,"derived_mask_id",si<item.legacy.size()?"--":std::to_string(si));
      add(s,"mask_source",row.source);add(s,"stage",row.stage);add(s,"reject_reason",row.reason);
      add(s,"sampling_available",a.available?"true":"false");
      const auto count=[&](int v){return a.available?std::to_string(v):std::string("--");};
      add(s,"depth_sampling_stride",count(a.stride));
      add(s,"depth_sampling_probes",count(a.probes));
      add(s,"depth_sampling_mask",count(a.mask));
      add(s,"depth_sampling_raw_valid",count(a.raw_valid));
      add(s,"depth_sampling_eroded_valid",count(a.eroded_valid));
      add(s,"depth_sampling_used",count(a.used));
      add(s,"depth_sampling_actual",count(a.actual));
      add(s,"depth_sampling_fit_input",row.fit_input>=0?std::to_string(row.fit_input):"--");
      add(s,"depth_sampling_coverage_cells_16",count(int(a.coverage16)));
      audit.status.push_back(std::move(s));
    }
    if(trace_pub_)trace_pub_->publish(audit);
  }
  void enqueueB123Shadow(std::shared_ptr<const Job> job,std::vector<B123LegacyEvidence> legacy,
      std::vector<B123SamplingEvidence> sampling){
    B123ShadowJob item{std::move(job),std::move(legacy),std::move(sampling),steadyNs()};
    bool queued=false;
    {
      std::lock_guard<std::mutex> lock(b123_mutex_);
      if(!b123_stop_&&b123_pending_.size()<2){
        b123_pending_.push_back(std::move(item));queued=true;
      }
    }
    if(queued)b123_cv_.notify_one();
    else publishB123Shadow(item,"SHADOW_QUEUE_FULL");
  }
  void b123ShadowLoop(){
    for(;;){
      B123ShadowJob item;
      {
        std::unique_lock<std::mutex> lock(b123_mutex_);
        b123_cv_.wait(lock,[this]{return b123_stop_||!b123_pending_.empty();});
        if(b123_stop_&&b123_pending_.empty())return;
        item=std::move(b123_pending_.front());b123_pending_.pop_front();
      }
      try{publishB123Shadow(item);}
      catch(const std::exception& e){
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"B123 shadow: %s",e.what());
        try{publishB123Shadow(item,"SHADOW_EXCEPTION");}catch(const std::exception&){}
      }
    }
  }
  struct BorderAuditRequest {
    size_t row,seg,face;
    std::array<Eigen::Vector3d,4> raw;
    Eigen::Vector3d normal;
    double offset;
    bool legacy_full;
    // Snapshot exact inlier coordinates; no additional plane fitting.
    std::vector<Eigen::Vector3d> inliers;
  };
  // Separate budget from the image border audit: shape remains available for
  // clipped, incomplete and border-unresolved faces. Never changes geometry.
  void auditFaceGrids(Array& task,const std::vector<BorderAuditRequest>& requests,size_t sequence){
    if(requests.empty())return;
    const auto start=steadyNs();
    size_t done=0,skipped=0;
    for(size_t i=0;i<requests.size();++i){
      const auto& q=requests[(i+sequence%requests.size())%requests.size()];
      if(q.row>=task.status.size())continue;
      auto& row=task.status[q.row];
      const auto suffix=std::to_string(q.face);
      if(done>=8||steadyNs()-start>=1500000LL){
        ++skipped;add(row,"face_occupancy_status_"+suffix,"BUDGET_SKIPPED");continue;
      }
      const Eigen::Vector3d ex=q.raw[1]-q.raw[0],ey=q.raw[3]-q.raw[0];
      const double w=ex.norm(),h=ey.norm();
      nvwa::FaceGridAudit a{w,h};
      if(!a.valid()||q.inliers.empty()){
        add(row,"face_occupancy_status_"+suffix,"INVALID");continue;
      }
      const Eigen::Vector3d u=ex/w,v=ey/h;
      for(const auto& p:q.inliers){
        const Eigen::Vector3d delta=p-q.raw[0];
        a.add(delta.dot(u),delta.dot(v),q.normal.dot(p)+q.offset);
      }
      ++done;
      std::string grid,residual;grid.reserve(1024);residual.reserve(2048);
      for(size_t k=0;k<a.cells.size();++k){
        if(k){grid+=',';residual+=',';}
        grid+=std::to_string(a.cells[k]);
        residual+=a.cells[k]?cv::format("%.2f",1000.*std::sqrt(a.residual_sq[k]/a.cells[k])):std::string("-");
      }
      add(row,"face_occupancy_status_"+suffix,"MEASURED_INLIERS");
      add(row,"face_occupancy_grid_"+suffix,grid);
      add(row,"face_residual_grid_mm_"+suffix,residual);
      add(row,"face_occupancy_meta_"+suffix,cv::format(
        "grid=16x16 order=row_major_yx width_mm=%.3f height_mm=%.3f inliers=%zu counted=%u outside=%u invalid=%u edge_band_mm=6",
        1000.*w,1000.*h,q.inliers.size(),a.accepted,a.outside,a.invalid));
      std::string lengths,ratios,runs,counts;
      for(size_t k=0;k<4;++k){
        if(k){lengths+=',';ratios+=',';runs+=',';counts+=',';}
        const auto& e=a.edges[k];const double span=e.observedSpan();
        lengths+=span>=0.?cv::format("%.3f",1000.*span):std::string("--");
        ratios+=cv::format("%.3f",e.coverage());runs+=cv::format("%.3f",e.longestRun());
        counts+=std::to_string(e.count);
      }
      // Independent projected sample spans, not fitted rectangle lengths.
      // Disjoint endpoints may span a gap: inspect coverage and longest run.
      add(row,"face_edge_len_mm_"+suffix,lengths);
      add(row,"face_edge_inlier_support_ratio_"+suffix,ratios);
      add(row,"face_edge_inlier_longest_run_ratio_"+suffix,runs);
      add(row,"face_edge_inlier_count_"+suffix,counts);
    }
    add(task.status[0],"face_grid_audit_ms",cv::format("%.3f",(steadyNs()-start)*1e-6));
    add(task.status[0],"face_grid_audit_done",std::to_string(done));
    add(task.status[0],"face_grid_audit_budget_skipped",std::to_string(skipped));
  }
  // Run after the rendering snapshot and all production decisions. Bounded
  // diagnostic only; never write measured geometry, tracker or metric_full.
  void auditSizeBorders(const Job& job,Array& task,const std::vector<BorderAuditRequest>& requests){
    if(requests.empty()||!job.rgbd.depth||!job.rgbd.info)return;
    const auto start=steadyNs();
    const auto& d=*job.rgbd.depth;const auto& info=*job.rgbd.info;
    const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
    if(!bytes)return; // grid already validated by drawDepthGeometry
    const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
    const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
    constexpr int B=nvwa::edge_audit_band_px,N=nvwa::edge_audit_stations,S=nvwa::edge_audit_samples;
    size_t done=0,skipped=0;
    auto fmt=[](double v){return v>=0.&&std::isfinite(v)?cv::format("%.3f",v):std::string("--");};
    auto list=[&](const std::array<double,4>& a){return fmt(a[0])+","+fmt(a[1])+","+fmt(a[2])+","+fmt(a[3]);};
    // Rotate sampling order across acquisitions so late faces are not
    // systematically omitted when the diagnostic budget is exhausted.
    for(size_t j=0;j<requests.size();++j){
      const auto& q=requests[(j+job.sequence%requests.size())%requests.size()];
      if(q.row>=task.status.size()||q.seg>=job.seg_frame.instances.size())continue;
      auto& row=task.status[q.row];
      const std::string key="size_audit_border_"+std::to_string(q.face);
      if(done>=6||steadyNs()-start>=2000000LL){
        ++skipped;add(row,key,"status=BUDGET_SKIPPED");continue;
      }
      ++done;
      const auto& mask=job.seg_frame.instances[q.seg].mask;
      if(mask.size()!=size_t(d.width)*d.height){
        add(row,key,"status=MASK_INVALID");continue;
      }
      try{
        std::vector<cv::Point3d> xyz;xyz.reserve(4);
        for(const auto& p:q.raw)if(p.allFinite()&&p.z()>.1)xyz.emplace_back(p.x(),p.y(),p.z());
        if(xyz.size()!=4){add(row,key,"status=RAW_PROJECTION_INVALID");continue;}
        std::vector<cv::Point2d> uv;
        cv::projectPoints(xyz,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),K,D,uv);
        if(uv.size()!=4||!std::all_of(uv.begin(),uv.end(),[&](const auto& p){
          return std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=B&&p.y>=B&&
            p.x<double(d.width)-B&&p.y<double(d.height)-B;
        })){add(row,key,"status=RAW_BORDER_CLIPPED face_full_visible=0");continue;}
        const cv::Point2d center=(uv[0]+uv[1]+uv[2]+uv[3])*.25;
        std::vector<cv::Point2d> pixels;pixels.reserve(4*N*S);
        bool geometry_ok=true;
        for(int side=0;side<4;++side){
          const auto a=uv[side],b=uv[(side+1)%4],delta=b-a;
          const double length=cv::norm(delta);
          if(length<2*B+2){geometry_ok=false;break;}
          cv::Point2d outward(-delta.y/length,delta.x/length);
          if(outward.dot(center-(a+b)*.5)>0.)outward=-outward;
          for(int station=0;station<N;++station){
            const auto mid=a+delta*(.1+.8*(station+.5)/N);
            for(int k=-B;k<=B;++k){
              const auto p=mid+outward*double(k);
              pixels.emplace_back(std::lround(p.x),std::lround(p.y));
            }
          }
        }
        if(!geometry_ok){add(row,key,"status=FACE_TOO_SMALL");continue;}
        std::vector<cv::Point2d> rays;cv::undistortPoints(pixels,rays,K,D);
        if(rays.size()!=pixels.size()){add(row,key,"status=RAY_INVALID");continue;}
        std::array<double,4> support{},inset{},hole{},inset_mm{},hole_mm{},valid_side{};
        std::array<int,4> resolved{},censored{},inset_n{},hole_n{},support_gap{};
        bool full=q.legacy_full;
        int border_valid=0,border_count=0;
        std::vector<double> all_inset;
        for(int side=0;side<4;++side){
          std::vector<double> ip,hp,im,hm;int supported=0,run=0,bv=0,bc=0;
          for(int station=0;station<N;++station){
            std::array<nvwa::EdgeAuditPixel,S> profile{};
            std::array<Eigen::Vector3d,S> intersections;
            for(int k=0;k<S;++k){
              const size_t i=(side*N+station)*S+k;
              const int x=int(pixels[i].x),y=int(pixels[i].y);
              auto& p=profile[k];
              intersections[k].setConstant(std::numeric_limits<double>::quiet_NaN());
              if(x<0||y<0||x>=int(d.width)||y>=int(d.height))continue;
              p.in_image=true;p.in_mask=mask[size_t(y)*d.width+x]!=0;
              const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
              double z=0.;
              if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);z=.001*double(v);}
              else {float v;std::memcpy(&v,ptr,4);z=double(v);}
              p.valid=std::isfinite(z)&&z>=.15&&z<=4.;
              const Eigen::Vector3d ray(rays[i].x,rays[i].y,1.);
              const double den=q.normal.dot(ray);
              if(ray.allFinite()&&std::abs(den)>1e-8){
                const double zplane=-q.offset/den;
                if(zplane>=.15&&zplane<=4.)intersections[k]=ray*zplane;
                p.on_plane=p.valid&&std::abs(q.normal.dot(ray*z)+q.offset)<=.006;
              }
            }
            const auto a=nvwa::auditEdgeProfile(profile);
            resolved[side]+=a.resolved;censored[side]+=a.censored;
            bv+=a.border_valid;bc+=a.border_count;
            if(a.supported){++supported;run=0;}else support_gap[side]=std::max(support_gap[side],++run);
            if(a.mask_extension>=0){
              const auto mm=1000.*(intersections[a.mask_end+a.mask_extension]-intersections[a.mask_end]).norm();
              if(std::isfinite(mm)){ip.push_back(a.mask_extension);im.push_back(mm);all_inset.push_back(a.mask_extension);}
            }
            if(a.hole_run>=0){
              const auto mm=1000.*(intersections[a.mask_end]-intersections[a.mask_end-a.hole_run]).norm();
              if(std::isfinite(mm)){hp.push_back(a.hole_run);hm.push_back(mm);}
            }
          }
          border_valid+=bv;border_count+=bc;
          support[side]=double(supported)/N;valid_side[side]=bc?double(bv)/bc:-1.;
          inset_n[side]=int(ip.size());hole_n[side]=int(hp.size());
          // Require >= half the stations for a side-level estimate.
          inset[side]=ip.size()>=N/2?nvwa::edgeAuditMedian(ip):-1.;
          hole[side]=hp.size()>=N/2?nvwa::edgeAuditMedian(hp):-1.;
          inset_mm[side]=im.size()>=N/2?nvwa::edgeAuditMedian(im):-1.;
          hole_mm[side]=hm.size()>=N/2?nvwa::edgeAuditMedian(hm):-1.;
          full=full&&supported>=11&&support_gap[side]<=1&&resolved[side]>=11&&
            inset_n[side]>=10&&hole_n[side]>=10&&censored[side]<=1&&
            inset[side]>=0.&&inset[side]<=1.&&hole[side]>=0.&&hole[side]<=1.;
        }
        auto pair=[&](const std::array<double,4>& a){
          // Edges 1/3 bound width, edges 0/2 bound height.
          const double w=a[1]>=0.&&a[3]>=0.?a[1]+a[3]:-1.;
          const double h=a[0]>=0.&&a[2]>=0.?a[0]+a[2]:-1.;
          return fmt(w)+","+fmt(h);
        };
        auto counts=[](const std::array<int,4>& a){return cv::format("%d,%d,%d,%d",a[0],a[1],a[2],a[3]);};
        add(row,key,"status=MEASURED_PROXY face_full_visible="+std::to_string(int(full))+
          " face_edge_support_ratio="+list(support)+
          " edge_loss_from_mask_inset_mm="+pair(inset_mm)+
          " edge_loss_from_depth_hole_mm="+pair(hole_mm)+
          " mask_inset_pixels_p50="+fmt(all_inset.size()>=2*N?nvwa::edgeAuditMedian(all_inset):-1.)+
          " valid_depth_ratio_at_border="+fmt(border_count?double(border_valid)/border_count:-1.)+
          " border_band_width_px="+std::to_string(B)+
          " mask_inset_pixels_by_side="+list(inset)+" depth_hole_pixels_by_side="+list(hole)+
          " mask_inset_mm_by_side="+list(inset_mm)+" depth_hole_mm_by_side="+list(hole_mm)+
          " valid_depth_ratio_by_side="+list(valid_side)+" resolved_stations="+counts(resolved)+
          " censored_stations="+counts(censored)+" inset_observed_stations="+counts(inset_n)+
          " hole_observed_stations="+counts(hole_n)+" stations_per_side="+std::to_string(N));
      }catch(const cv::Exception&){add(row,key,"status=CV_EXCEPTION");}
    }
    add(task.status[0],"size_border_audit_attempted",std::to_string(done));
    add(task.status[0],"size_border_audit_budget_skipped",std::to_string(skipped));
    add(task.status[0],"size_border_audit_ms",cv::format("%.3f",(steadyNs()-start)*1e-6));
  }
  std::string drawDepthGeometry(Job& job,cv::Mat& display,double sx,double sy,
      std::vector<bool>& merged_seg,const std::vector<bool>& merged_pose,Array& task,
      std::vector<int>& association,std::vector<bool>& rejected,std::vector<bool>& measured_ok,
      std::vector<WeightedRow>& weighted,const nvwa::TrackReferencePose& track_pose,bool world,
      bool reference_motion_valid,const nvwa::DisplayCameraMotion& camera_motion,
      bool gravity_valid,const Eigen::Vector3d& gravity_up,bool gravity_assumed,
      std::vector<BorderAuditRequest>& border_requests,
      std::vector<B123LegacyEvidence>& b123_legacy,std::vector<B123SamplingEvidence>& b123_sampling) {
    const auto& im=*job.image;
    // Consume the pinned job acquisition; only incomplete jobs receive a
    // final bounded lookup at geometry start. All existing validation remains.
    if(!coherent(job.rgbd))
      improveRgbd(job.rgbd,captureRgbd(im,job.stamp_ns,"GEOMETRY_FALLBACK"));
    const auto& depth=job.rgbd.depth;
    const auto& info=job.rgbd.info;
    const auto depth_delta=job.rgbd.depth_delta,info_delta=job.rgbd.info_delta;
    auto& summary=task.status[0];
    add(summary,"rgbd_bind_phase",job.rgbd.phase);
    add(summary,"calibration_epoch",std::to_string(job.rgbd.calibration_epoch));
    if(job.rgbd.calibration_epoch!=calibration_epoch_->load()){
      add(summary,"rgbd_sync","CALIBRATION_CHANGED");return "D CALIB_INVALID";
    }
    add(summary,"rgbd_sync_limit_ms",cv::format("%.1f",rgbd_sync_ns_*1e-6));
    add(summary,"rgbd_depth_delta_ms",depth?cv::format("%.2f",depth_delta*1e-6):"--");
    add(summary,"rgbd_info_delta_ms",info?cv::format("%.2f",info_delta*1e-6):"--");
    add(summary,"rgbd_calibration_source",job.rgbd.cached_calibration?"SAME_EPOCH_CACHE":"ACQUISITION");
    if(!depth){add(summary,"rgbd_sync","NO_DEPTH");return "D NO_SYNC";}
    if(!info){add(summary,"rgbd_sync","NO_INFO");return "D NO_INFO_SYNC";}
    // All three timestamps must belong to one bounded acquisition window.
    if(std::abs(depth_delta-info_delta)>rgbd_sync_ns_){
      add(summary,"rgbd_sync","PAIR_SKEW");return "D PAIR_SKEW";
    }
    const auto& d=*depth;const auto& k=info->k;
    const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
    if(!bytes||d.is_bigendian||d.width!=im.width||d.height!=im.height||
       d.step<size_t(d.width)*bytes||d.data.size()<size_t(d.step)*d.height||
       info->width!=im.width||info->height!=im.height||
       !std::all_of(k.begin(),k.end(),[](double x){return std::isfinite(x);})||
       k[0]<=0||k[4]<=0||k[1]!=0||k[3]!=0||k[6]!=0||k[7]!=0||k[8]!=1||
       info->binning_x>1||info->binning_y>1||info->roi.x_offset||info->roi.y_offset||
       (info->roi.width&&info->roi.width!=info->width)||
       (info->roi.height&&info->roi.height!=info->height))
      {add(summary,"rgbd_sync","GRID_INVALID");return "D GRID_INVALID";}
    if((info->distortion_model!="plumb_bob"&&info->distortion_model!="rational_polynomial")||
       !std::all_of(info->d.begin(),info->d.end(),[](double x){return std::isfinite(x);})||
       (!info->d.empty()&&info->d.size()!=(info->distortion_model=="plumb_bob"?5u:8u)))
      {add(summary,"rgbd_sync","CALIB_INVALID");return "D CALIB_INVALID";}
    add(summary,"rgbd_sync",depth_delta==0&&info_delta==0&&!job.rgbd.cached_calibration?"EXACT":"APPROX");
    // A delayed aligned depth may have missed Seg but arrived by geometry.
    // Retry the same acquisition once, without invoking TRT from this thread.
    if(job.targeted()&&!job.crop_pass&&job.proposal_reason=="NO_SYNC_OR_EPOCH"){
      job.far_target=currentFarTarget(job);
      if(job.far_target.parent>=0)job.proposal_reason="LATE_DEPTH_GEOMETRY_ONLY";
    }
    add(summary,"size_audit_intrinsics",cv::format("fx=%.6f fy=%.6f cx=%.6f cy=%.6f",k[0],k[4],k[2],k[5]));
    add(summary,"size_audit_grid",cv::format("rgb=%ux%u depth=%ux%u info=%ux%u",im.width,im.height,d.width,d.height,info->width,info->height));
    add(summary,"size_audit_depth_encoding",d.encoding);
    add(summary,"size_audit_depth_unit_m",bytes==2?"0.001":"1.0");
    add(summary,"size_audit_rgb_frame",im.header.frame_id);
    add(summary,"size_audit_depth_frame",d.header.frame_id);
    add(summary,"size_audit_info_frame",info->header.frame_id);
    add(summary,"size_audit_distortion_model",info->distortion_model);
    std::string size_audit_distortion;for(double v:info->d){if(!size_audit_distortion.empty())size_audit_distortion+=",";size_audit_distortion+=cv::format("%.9g",v);}
    add(summary,"size_audit_distortion",size_audit_distortion);
    cv::Mat K(3,3,CV_64F,const_cast<double*>(k.data()));
    cv::Mat D=info->d.empty()?cv::Mat():cv::Mat(info->d,true);
    if(!job.seg_ok){job.seg_frame.instances.clear();merged_seg.clear();}

    // Detection grouping consumes only this acquisition's YOLO instances and
    // aligned native depth. Its outputs are unmeasured candidates, never CAD.
    const char* observed_env=std::getenv("B132_OBSERVED_TOWERS");
    if(job.zoom_mode==7&&observed_env&&std::string(observed_env)!="0"&&job.seg_ok&&fresh(job.stamp_ns)){
      const char* recovery_env=std::getenv("B132_WEAK_DEPTH_RECOVERY");
      const bool allow_recovery=recovery_env&&std::string(recovery_env)!="0";
      add(summary,"b132_observed_recovery_enabled",allow_recovery?"true":"false");
      std::vector<nvwa::b132::ObservedLayer> observations;
      const auto z_at=[&](int x,int y)->double{
        const auto* p=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
        if(bytes==2){uint16_t z;std::memcpy(&z,p,2);return .001*z;}
        float z;std::memcpy(&z,p,4);return z;
      };
      const auto collect=[&](const auto& masks,int source){
        for(size_t i=0;i<masks.size()&&observations.size()<64;++i)
          if(auto layer=nvwa::b132::observeLayer(masks[i],int(i),source,im.width,im.height,k[4],z_at,job.observed_audit,allow_recovery))
            observations.push_back(*layer);
      };
      collect(job.seg_frame.instances,0);
      for(size_t i=0;i<job.zoom_seg.size()&&observations.size()<64;++i){
        const nvwa::SegInstance* mask=&job.zoom_seg[i];
        // The ROI worker transfers selected masks into the local geometry slots.
        if(mask->mask.empty()){
          for(int j=0;j<2;++j){
            if(job.local_layers&&!job.pair_search.valid()&&job.far_children.valid()&&
               int(i)==(j?job.far_children.upper:job.far_children.lower))mask=&job.local_layers->at(j);
            else if(job.local_novel&&int(i)==job.far_single[j])mask=&job.local_novel->at(j);
          }
        }
        if(auto layer=nvwa::b132::observeLayer(*mask,int(i),2,im.width,im.height,k[4],z_at,job.observed_audit,allow_recovery))
          observations.push_back(std::move(*layer));
      }
      add(summary,"b132_crop_depth_layers",std::to_string(std::count_if(observations.begin(),observations.end(),
        [](const auto& layer){return layer.source==2;})));
      collect(job.far_proposals,1);
      job.observed_layers=std::move(observations);
      job.observed_pairs=nvwa::b132::associateLayers(job.observed_layers,k[4],job.observed_audit);
      int foreground_seams=0;
      nvwa::b132::PosePartnerAudit partners;
      const bool exact_pixels=depth_delta==0&&(im.encoding=="rgb8"||im.encoding=="bgr8")&&
        im.step>=size_t(im.width)*3&&im.data.size()>=size_t(im.step)*im.height;
      const auto rgb_at=[&](int x,int y){
        const auto* c=im.data.data()+size_t(y)*im.step+size_t(x)*3;
        const bool rgb=im.encoding=="rgb8";
        return std::array<int,3>{c[rgb?0:2],c[1],c[rgb?2:0]};
      };
      if(!job.rgbd.cached_calibration&&info_delta==0&&exact_pixels){
        for(auto& pair:job.observed_pairs){
          if(!nvwa::b132::occludedSeam(pair,job.seg_frame.instances,int(im.width),int(im.height),
                                       k[4],z_at,rgb_at))continue;
          pair.foreground_seam=true;
          ++foreground_seams;
          // A short visible lower fragment can pass detection grouping
          // only with direct seam and foreground support. No CAD promotion.
          if(pair.layer[0].score<.50&&pair.layer[1].score>=.80){
            pair.layer[0].score=job.seg_frame.instances[pair.layer[0].index].box.score;
            pair.score=std::min(pair.layer[0].score,pair.layer[1].score);
          }
        }
        const char* recover_pose=std::getenv("B132_POSE_PARTNER");
        if(job.pose_ok&&recover_pose&&std::string_view(recover_pose)!="0"&&fresh(job.stamp_ns)){
          const size_t global_count=job.zoom_added?job.zoom_global_pose:job.pose_boxes.size();
          nvwa::b132::appendPosePartners(job.observed_pairs,job.observed_layers,job.seg_frame.instances,
            job.pose_boxes,global_count,int(im.width),int(im.height),k[4],z_at,rgb_at,partners);
        }
      }
      if(!job.rgbd.cached_calibration&&depth_delta==0&&info_delta==0)
        job.native_pair_tops=nvwa::b132::nativeTokens(job.seg_frame.instances,job.observed_pairs,
          int(im.width),int(im.height),k[4],z_at);
      // This check only reads co-registered pixels from the same acquisition.
      // Keep all CAD, pose partner and native top gates above unchanged.
      int material_changes=0;
      const char* material=std::getenv("B132_PAIR_RGB_CONSENSUS");
      if(exact_pixels&&material&&std::string_view(material)!="0"){
        for(size_t i=0;i<job.observed_pairs.size();++i){
          auto& pair=job.observed_pairs[i];
          const auto original=pair.code;
          if(nvwa::b132::checkPairMaterial(pair,job.seg_frame.instances,int(im.width),int(im.height),
                                           k[4],z_at,rgb_at)){
            ++material_changes;
            add(summary,"b132_pair_material_"+std::to_string(i),original+"->"+pair.code);
          }
        }
      }
      add(summary,"b132_pair_material_changes",std::to_string(material_changes));
      add(summary,"b132_early_native_tops",std::to_string(job.native_pair_tops.size()));
      add(summary,"b132_pose_partner_candidates",std::to_string(partners.candidates));
      add(summary,"b132_pose_partner_conflicts",std::to_string(partners.conflicts));
      add(summary,"b132_pose_partner_surface_rejected",std::to_string(partners.surface_rejects));
      add(summary,"b132_pose_partner_seam_rejected",std::to_string(partners.seam_rejects));
      add(summary,"b132_pose_partner_corroborated",std::to_string(partners.corroborated));
      add(summary,"b132_pose_partner_accepted",std::to_string(partners.accepted));
      add(summary,"b132_foreground_seams",std::to_string(foreground_seams));
      add(summary,"b132_observed_pair_count",std::to_string(job.observed_pairs.size()));
      add(summary,"b132_observed_recovery_layers",std::to_string(job.observed_audit.recovery_layers));
      add(summary,"b132_observed_depth_rejected",std::to_string(job.observed_audit.depth_rejected));
      add(summary,"b132_observed_size_rejected",std::to_string(job.observed_audit.size_rejected));
      add(summary,"b132_observed_ambiguous",std::to_string(job.observed_audit.ambiguous));
      add(summary,"b132_observed_duplicates",std::to_string(job.observed_audit.duplicates));
      add(summary,"b132_observed_edges",std::to_string(job.observed_audit.edges));
      add(summary,"b132_observed_native_contacts",std::to_string(job.observed_audit.native_contacts));
      for(size_t i=0;i<job.observed_pairs.size();++i){
        const auto& p=job.observed_pairs[i];
        if(p.contact_supported)add(summary,"b132_contact_vote_"+std::to_string(i),"1");
        add(summary,"b132_layer_depths_"+std::to_string(i),cv::format("%.6f,%.6f",p.layer[0].depth,p.layer[1].depth));
        add(summary,"b132_observed_pair_"+std::to_string(i),cv::format("lo=%d:%d hi=%d:%d code=%s score=%.3f depth=%.3f",
          p.layer[0].source,p.layer[0].index,p.layer[1].source,p.layer[1].index,p.code.c_str(),p.score,p.depth));
      }
    }

    if(job.zoom_mode==7)for(auto& seg:job.zoom_seg)std::vector<uint8_t>().swap(seg.mask);

    const cv::Scalar white(255,255,255),black(15,15,15);
    cv::Mat color_raw(int(im.height),int(im.width),CV_8UC3,
      const_cast<uint8_t*>(im.data.data()),im.step),color_clean;
    cv::resize(color_raw,color_clean,display.size(),0,0,cv::INTER_AREA);
    if(im.encoding=="rgb8")cv::cvtColor(color_clean,color_clean,cv::COLOR_RGB2BGR);
    cv::Mat hsv;cv::cvtColor(color_clean,hsv,cv::COLOR_BGR2HSV);
    cv::Mat original_bgr; // lazily materialized only for rectified color evidence
    size_t processed=0,edges=0,corners=0,top_conflicts=0,outline_edges=0,outline_corners=0;
    size_t budget_skipped=0,expired_skipped=0,invalid_candidate=0,depth_insufficient=0,no_plane=0,merged_skipped=0;
    size_t edge_corners=0,triples=0,background=0,front_attempts=0,front_recovered=0,front_mask_attempts=0,front_mask_recovered=0,front_rgb_attempts=0,front_rgb_recovered=0;
    size_t far_mask_attempts=0,far_mask_recovered=0;
    size_t metric_rect_attempts=0,metric_rect_supported=0,metric_rect_drawn=0;
    size_t recovery_near_attempts=0,recovery_mid_attempts=0,recovery_far_attempts=0;
    size_t recovery_count_rejected=0,recovery_time_rejected=0,recovery_candidates=0;
    size_t recovery_candidates_attempted=0,recovery_candidates_unattempted=0;
    int recovery_reserved_index=-1;
    bool recovery_reserved_attempted=false;
    std::string recovery_order_z_m,recovery_order_indices,recovery_order_paths;
    const char* metric_rect_env=std::getenv("B128_METRIC_RECT");
    const std::string metric_rect_mode=metric_rect_env?metric_rect_env:"off";
    const bool metric_rect_enabled=observation_mode_=="r9_three_models"&&
      (metric_rect_mode=="shadow"||metric_rect_mode=="preview");
    // Preserve the existing non-experimental path when metric recovery is off.
    const bool recovery_queue_enabled=metric_rect_enabled;
    // W0 is an opt-in diagnostic; keep performance runs and live operation
    // free of per-instance surface ledger construction by default.
    const char* surface_audit_env=std::getenv("B129_SURFACE_AUDIT");
    const bool surface_audit_enabled=jitter_audit_enabled_&&metric_rect_enabled&&
      surface_audit_env&&std::string(surface_audit_env)=="1";
    int64_t surface_audit_emit_ns=0;
    size_t surface_audit_rows=0;
    const char* far_mask_env=std::getenv("B123_FAR_MASK");
    const bool far_mask_enabled=!far_mask_env||std::string(far_mask_env)!="0";
    size_t dual_attempts=0,dual_recovered=0,material_mask_attempts=0;
    size_t plane_consensus_attempts=0,plane_consensus_recovered=0;
    const char* dual_scale_env=std::getenv("B129_DUAL_SCALE");
    const bool dual_scale_enabled=metric_rect_enabled&&dual_scale_env&&std::string(dual_scale_env)=="1";
    const char* dual_joint_env=std::getenv("B129_DUAL_JOINT");
    const bool dual_joint_enabled=dual_scale_enabled&&dual_joint_env&&std::string(dual_joint_env)=="1";
    const char* roi_split_env=std::getenv("B129_ROI_SPLIT");
    const bool roi_split_enabled=metric_rect_enabled&&metric_rect_mode=="preview"&&roi_split_env&&std::string(roi_split_env)=="1";
    const char* track_env=std::getenv("B129_TRACK");
    b129_track_on_=!track_env||std::string(track_env)!="0";
    // Coasting is opt-in. Identity alone is measured safe; holding a cube is
    // a display claim and stays off until it is verified on real footage.
    // Bounded hold against single-frame geometry dropouts (the visible
    // blink). Coasting is capped at `hold` consecutive frames per track and
    // cannot sustain itself, so a removed block cannot leave a stale outline
    // behind. B129_COAST=0 disables it.
    const char* coast_env=std::getenv("B129_COAST");
    const bool coast_enabled=!coast_env||std::string(coast_env)!="0";
    const char* assoc_v3_env=std::getenv("B130_ASSOC_V3");
    const bool assoc_v3=observation_mode_=="r9_three_models"&&(!assoc_v3_env||std::string(assoc_v3_env)!="0");
    add(summary,"b130_assoc_v3",assoc_v3?"true":"false");
    const char* oracle_env=std::getenv("B129_ORACLE_EXPORT");
    const bool oracle_export=roi_split_enabled&&oracle_env&&std::string(oracle_env)=="1";
    size_t roi_split_attempts=0,roi_split_drawn=0,roi_split_eligible=0;
    const char* stack_env=std::getenv("B130_STACK");
    const bool stack_enabled=observation_mode_=="r9_three_models"&&gravity_valid&&(!stack_env||std::string(stack_env)!="0");
    const char* material_stack_env=std::getenv("B130_MATERIAL");
    const bool material_stack_enabled=stack_enabled&&(!material_stack_env||std::string(material_stack_env)!="0");
    size_t material_stack_regions=0,material_stack_attempts=0,material_stack_pairs=0;
    const bool capture_detail=std::getenv("B130_CAPTURE_DIR")!=nullptr;
    const char* material_v2_env=std::getenv("B130_MATERIAL_V2");
    const bool material_v2=material_stack_enabled&&(!material_v2_env||std::string(material_v2_env)!="0");
    const char* evidence_v5_env=std::getenv("B130_EVIDENCE_V5");
    const bool evidence_v5=material_stack_enabled&&(!evidence_v5_env||std::string(evidence_v5_env)!="0");
    const char* pnp_env=std::getenv("B130_PNP_V6");
    const bool v6=observation_mode_=="r9_three_models"&&(!pnp_env||std::string(pnp_env)!="0");
    const bool pnp_enabled=v6&&b123_order_defined_;
    size_t pnp_attempts=0,pnp_queued=0,pnp_budget_skips=0;
    int64_t pnp_elapsed_ns=0;
    size_t seam_attempts=0,seam_supported_layers=0,seam_budget_skips=0;
    int64_t seam_elapsed_ns=0;
    cv::Mat stack_top_exclusion;
    size_t stack_top_excluded=0;
    size_t stack_attempts=0,stack_queued=0,stack_budget_skips=0;
    int64_t stack_elapsed_ns=0;
    std::vector<std::function<void()>> stack_work;
    size_t dual_scale_supported=0,dual_scale_drawn=0;
    size_t near_top_attempts=0,near_top_refined=0,joint_top_attempts=0,joint_top_refined=0,ordered_attempts=0,ordered_refined=0;
    size_t ordered_top_attempts=0,ordered_top_extra_attempts=0,ordered_top_refined=0;
    const bool joint_enabled=joint_top_enabled_;
    add(summary,"joint_top_enabled",joint_enabled?"true":"false");
    const auto work_start=steadyNs();
    auto far_cloud_pose=track_pose;
    far_cloud_pose.valid=world&&reference_motion_valid&&depth_delta==0&&info_delta==0&&
      !job.rgbd.cached_calibration&&track_pose.valid;
    std::optional<nvwa::b132::PairDepthProjection> depth_projection;
    if(job.zoom_mode==7&&nvwa::b123::calibrationValid(K,D)&&(D.empty()||D.isContinuous())){
      depth_projection=nvwa::b132::PairDepthProjection{K.at<double>(0,0),K.at<double>(1,1),
        K.at<double>(0,2),K.at<double>(1,2),{}};
      if(!D.empty())std::copy_n(D.ptr<double>(),D.total(),depth_projection->d.begin());
    }
    double max_length=0.;
    auto projectFull=[&](const Eigen::Vector3d& p,bool inside=true)->std::optional<cv::Point2d>{
      if(!p.allFinite()||p.z()<=.1)return std::nullopt;
      std::vector<cv::Point3d> xyz{{p.x(),p.y(),p.z()}};
      std::vector<cv::Point2d> uv;
      cv::projectPoints(xyz,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),K,D,uv);
      if(uv.empty()||!std::isfinite(uv[0].x)||!std::isfinite(uv[0].y)||
         std::abs(uv[0].x)>4.*im.width||std::abs(uv[0].y)>4.*im.height||
         (inside&&(uv[0].x<0||uv[0].x>=im.width||uv[0].y<0||uv[0].y>=im.height)))return std::nullopt;
      return uv[0];
    };
    auto project=[&](const Eigen::Vector3d& p,bool inside=true)->std::optional<cv::Point>{
      const auto uv=projectFull(p,inside);if(!uv)return std::nullopt;
      return cv::Point(int(std::lround(uv->x*sx)),int(std::lround(uv->y*sy)));
    };
    size_t dense_small_roi_samples=0,adaptive_depth_retries=0;
    const auto sample=[&](const nvwa::SegInstance& inst,int requested,nvwa::PhysicalSamplingAudit* out=nullptr,
        const cv::Mat* exclude=nullptr,bool fixed_grid=false){
      std::vector<nvwa::PhysicalSample> result;
      const auto& b=inst.box;
      const int x0=std::max(1,int(std::ceil(b.x1))),y0=std::max(1,int(std::ceil(b.y1)));
      const int x1=std::min(int(im.width)-1,int(std::ceil(b.x2)));
      const int y1=std::min(int(im.height)-1,int(std::ceil(b.y2)));
      const double area=double(std::max(0,x1-x0))*std::max(0,y1-y0);
      // The native aligned depth grid may already be sparse at distance.
      // Densify only small ROIs (<=1600 examined pixels), not full frames.
      // Keep existing mask erosion and explicit sampling modes unchanged.
      // TOP masks often cover only a few depth samples across a face.
      // Increase spatial sampling modestly under the existing time budget;
      // class selects sampling density only, never the measured dimensions.
      const double grid_target=b.class_id==2&&steadyNs()-work_start<18000000LL?1500.:1000.;
      const int stride=requested?requested:area<=1600.?1:std::max(2,int(std::ceil(std::sqrt(area/grid_target))));
      if(!requested&&stride==1)++dense_small_roi_samples;
      std::vector<cv::Point2d> uv,norm;std::vector<double> z;
      nvwa::PhysicalSamplingAudit audit;
      auto collect=[&](int step){
        uv.clear();z.clear();audit={};audit.stride=step;audit.available=true;
        const int offset=exclude?step/2:0;
        // Keep the pair's sampling phase fixed in the image. A one-pixel
        // shift of the Seg bbox should only add/drop points at its border.
        const int gx=fixed_grid?step*((x0+step-1)/step):x0+offset;
        const int gy=fixed_grid?step*((y0+step-1)/step):y0+offset;
        for(int y=gy;y<y1;y+=step)for(int x=gx;x<x1;x+=step){
          if(exclude&&exclude->at<uint8_t>(y-y0,x-x0))continue;
          ++audit.probes;
          const size_t q=size_t(y)*im.width+x;
          if(!inst.mask[q])continue;
          ++audit.mask;
          const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
          float v=0.;if(bytes==2){uint16_t raw;std::memcpy(&raw,ptr,2);v=float(raw)*.001f;}
          else std::memcpy(&v,ptr,4);
          if(!std::isfinite(v)||v<.15f||v>4.f)continue;
          ++audit.raw_valid;
          const bool interior=inst.mask[q-1]&&inst.mask[q+1]&&inst.mask[q-im.width]&&inst.mask[q+im.width];
          if(interior)++audit.eroded_valid;
          if(!requested&&!interior)continue;
          uv.emplace_back(x,y);z.push_back(v);
        }
      };
      collect(stride);
      // Retry only sparse ROIs, up to approximately 24000 grid probes.
      // Keep the existing 1600-point cap and mask erosion.
      if(!requested&&stride>1&&uv.size()<450&&fresh(job.stamp_ns)&&
         steadyNs()-work_start<18000000LL){
        const int floor_stride=std::max(1,int(std::ceil(std::sqrt(area/24000.))));
        const int next=std::max(floor_stride,std::min(stride-1,int(std::floor(stride*std::sqrt(std::max(1.,double(uv.size()))/650.)))));
        if(next<stride){collect(next);++adaptive_depth_retries;}
      }
      if(!requested&&uv.size()>1600){
        std::vector<cv::Point2d> sub;std::vector<double> zz;
        sub.reserve(1600);zz.reserve(1600);
        for(size_t i=0;i<1600;++i){const size_t j=i*uv.size()/1600;sub.push_back(uv[j]);zz.push_back(z[j]);}
        uv.swap(sub);z.swap(zz);
      }
      audit.used=int(uv.size());
      if(uv.empty()){if(out)*out=audit;return result;}
      cv::undistortPoints(uv,norm,K,D);result.reserve(uv.size());
      unsigned occupied=0;
      for(size_t i=0;i<uv.size();++i)if(std::isfinite(norm[i].x)&&std::isfinite(norm[i].y)){
        result.push_back({cv::Point(int(uv[i].x),int(uv[i].y)),Eigen::Vector3d(norm[i].x*z[i],norm[i].y*z[i],z[i])});
        if(b123_shadow_&&out){
          const int cx=std::clamp(4*(int(uv[i].x)-x0)/std::max(1,x1-x0),0,3);
          const int cy=std::clamp(4*(int(uv[i].y)-y0)/std::max(1,y1-y0),0,3);
          occupied|=1u<<(cy*4+cx);
        }
      }
      audit.actual=int(result.size());
      for(;occupied;occupied&=occupied-1)++audit.coverage16;
      if(out)*out=audit;
      return result;
    };
    std::vector<nvwa::PhysicalHint> hints;
    const auto budget=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<18000000LL;};
    // Capture the raw TOP masks before rebuildPhysicalMasks can merge/replace
    // them. Exclude only their actual pixels from B130 proposal generation.
    if(material_v2&&fresh(job.stamp_ns)){
      try{
        const int sw=std::min(640,int(im.width));
        const int sh=std::max(1,int(std::lround(double(sw)*im.height/im.width)));
        const auto top_depth=[&](int x,int y)->double{
          const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
          if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);return .001*v;}
          float v;std::memcpy(&v,ptr,4);return double(v);
        };
        size_t tried=0;
        for(const auto& inst:job.seg_frame.instances){
          if(inst.box.class_id!=2||inst.box.score<.5||inst.mask.size()!=size_t(im.width)*im.height)continue;
          if(tried++>=3||steadyNs()-work_start>=18000000LL)break;
          if(stack_top_exclusion.empty())stack_top_exclusion=cv::Mat::zeros(sh,sw,CV_8UC1);
          const cv::Mat native_mask(int(im.height),int(im.width),CV_8UC1,const_cast<uint8_t*>(inst.mask.data()));
          if(nvwa::b130AddTopExclusion(native_mask,stack_top_exclusion,k[0],k[4],top_depth))++stack_top_excluded;
        }
      }catch(const cv::Exception&){stack_top_exclusion.release();stack_top_excluded=0;}
    }
    nvwa::rebuildPhysicalMasks(job.seg_frame.instances,merged_seg,hints,int(im.width),int(im.height),
      color_clean,hsv,gravity_valid,split_assumed_,sample,project,budget,gravity_up);
    auto& segs=job.seg_frame.instances;
    for(size_t i=0;i<segs.size()&&i<hints.size();++i)if(segs[i].box.class_id==2)
      for(const auto& box:job.pose_depth_top_boxes)
        if(nvwa::bboxIoU(segs[i].box,box)>.60)hints[i].source="POSE_TOP_RGBD_RECOVERY";
    const auto single_pixel=[&](int x,int y){
      const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
      double z;
      if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);z=.001*n;}
      else{float n;std::memcpy(&n,ptr,4);z=n;}
      const auto v=hsv.at<cv::Vec3b>(int(double(y)*hsv.rows/im.height),int(double(x)*hsv.cols/im.width));
      int c=-1;
      if(v[1]>=85&&v[2]>=45){
        if(v[0]<=18||v[0]>=165)c=0;
        else if(v[0]>=95&&v[0]<=140)c=1;
      }
      return nvwa::b131::PixelEvidence{z,c,v[2],v[1]};
    };
    const auto* split_flag=std::getenv("B131_PAIR");
    if(job.zoom_mode==7&&job.pose_ok&&job.seg_ok&&(!split_flag||std::string(split_flag)!="0")&&
       segs.size()<=14&&merged_seg.size()==segs.size()&&hints.size()==segs.size()){
      size_t added=0;
      for(size_t i=0;i<segs.size()&&budget();++i){
        if(merged_seg[i]||hints[i].source!="RAW_MASK")continue;
        auto pair=nvwa::b131::separatePair(segs[i],job.pose_boxes,im.width,im.height,k[0],k[4],single_pixel);
        if(pair.empty()||!budget())continue;
        bool exists[2]={},conflict=false;
        for(size_t j=0;j<segs.size();++j)if(i!=j&&!merged_seg[j]){
          for(int m=0;m<2;++m){
            const auto overlap=nvwa::bboxIoU(pair[m].box,segs[j].box);
            if(overlap<.30f)continue;
            if(overlap>.60f&&pair[m].box.class_id==segs[j].box.class_id)exists[m]=true;
            else conflict=true;
          }
        }
        if(conflict)continue;
        merged_seg[i]=true;
        for(int m=0;m<2;++m)if(!exists[m]){
          segs.push_back(std::move(pair[m]));merged_seg.push_back(false);
          hints.emplace_back();hints.back().source="POSE_RGBD_RECOVERY";++added;
        }
        add(task.status[0],"b131_pair_parent",std::to_string(i));
        break;
      }
      add(task.status[0],"b131_pair_masks",std::to_string(added));
    }
    const size_t primary_count=segs.size();
    const bool display_kf=display_kalman_enabled_;
    std::vector<nvwa::DisplayBoxSample> display_samples;
    for(size_t i=0;i<primary_count;++i){
      auto v=displaySample(segs[i].box,int(im.width),int(im.height),
        i<merged_seg.size()&&!merged_seg[i]&&hints[i].source=="RAW_MASK"&&!hints[i].inferred);
      v.points={};display_samples.push_back(v);
    }
    std::vector<nvwa::DisplayBoxResult> display_tracks;
    if(display_kf)display_tracks=geometry_box_kalman_.update(display_samples,job.stamp_ns,false,camera_motion);
    else geometry_box_kalman_.reset();
    const auto* wire_flag=std::getenv("B131_WIRE_FILTER");
    const bool stable_wire=job.zoom_mode==7&&(!wire_flag||std::string(wire_flag)!="0");
    face_preview_.begin(job.stamp_ns);
    size_t filtered_wires=0,overlap_retries=0,overlap_recovered=0;
    size_t display_filtered_cubes=0,rigid_depth_tracks=0,rigid_pose_rejected=0;
    rejected.resize(primary_count,false);measured_ok.resize(primary_count,false);
    const auto initial=nvwa::fusePreviewInstances(job.pose_boxes,segs,merged_pose,merged_seg,int(im.width),int(im.height));
    auto fused=initial;
    association=fused.pose_to_seg;
    // Primary reconstruction/geometry is processed before optional recovery.
    add(task.status[0],"physical_merged",std::to_string(std::count_if(hints.begin(),hints.end(),[](const auto& h){return h.source=="MERGED_COLOR_HALVES";})));
    add(task.status[0],"physical_split",std::to_string(std::count_if(hints.begin(),hints.end(),[](const auto& h){return h.inferred;})));
    std::map<size_t,nvwa::LocalCube> pose_recovered_cad;
    const auto* singles=std::getenv("B131_SINGLE");
    const bool singles_enabled=job.zoom_mode==7&&(!singles||std::string(singles)!="0");
    const auto* scan_flag=std::getenv("B131_SCAN");
    const bool scan_enabled=singles_enabled&&(!scan_flag||std::string(scan_flag)!="0");
    std::vector<nvwa::b131::SingleHint> components;
    auto recover=[&](){
    size_t recovery_count=0,pose_guided=0,local_scans=0;
    bool scanned=false;
    size_t top_attempted=0,top_rejected_size=0,top_rejected_fit=0,top_rejected_samples=0;
    size_t top_rejected_budget=0,top_mask_attempted=0,top_mask_recovered=0,top_mask_veto=0;
    const auto tick=steadyNs();
    const auto recovery_start=tick;
    // Primary geometry has already completed. Supplement only in the
    // remaining frame budget. The individual fit is not preemptible.
    const auto recoveryBudget=[&](){return fresh(job.stamp_ns)&&
      steadyNs()-work_start<24000000LL&&steadyNs()-recovery_start<7000000LL;};
    if(scan_enabled&&recoveryBudget()){
      const auto* layer_flag=std::getenv("B131_SAME_COLOR");
      const bool layers=!layer_flag||std::string(layer_flag)!="0";
      auto found=nvwa::b131::scanSingles(im.width,im.height,k[0],k[4],single_pixel,layers);
      if(recoveryBudget())components=std::move(found);
      add(task.status[0],"b131_scan_ms",cv::format("%.3f",(steadyNs()-tick)*1e-6));
      add(task.status[0],"b131_scan_count",std::to_string(components.size()));
    }
    // Prioritize a visible TOP pose with missing/fragmented Seg geometry.
    // Use RGB-D pixels inside its current box, never the rectangle itself
    // as geometry. Require a metric full 200mm fit and reject 350mm support.
    if(job.pose_ok&&segs.size()<16)for(size_t i=0;i<job.pose_boxes.size();++i){
      if(!recoveryBudget()||recovery_count>=1)break;
      const auto& p=job.pose_boxes[i];
      if(merged_pose[i]||p.class_id!=2||p.score<pose_conf_||!nvwa::validMergeBox(p))continue;
      const auto report=[&](const std::string& stage,const std::string& value){add(task.status[0],"pose_top_"+std::to_string(i)+"_"+stage,value);};
      if(std::any_of(weighted.begin(),weighted.end(),[&](const auto& w){
        if(!w.cube)return false;
        nvwa::PoseBox b;b.x1=w.observation.box[0];b.y1=w.observation.box[1];b.x2=w.observation.box[2];b.y2=w.observation.box[3];
        return nvwa::bboxIoU(p,b)>.40;
      }))continue;
      const int x0=std::clamp(int(std::ceil(p.x1)),1,int(im.width)-1),x1=std::clamp(int(std::floor(p.x2)),1,int(im.width)-1);
      const int y0=std::clamp(int(std::ceil(p.y1)),1,int(im.height)-1),y1=std::clamp(int(std::floor(p.y2)),1,int(im.height)-1);
      if(x1-x0<20||y1-y0<20||int64_t(x1-x0)*(y1-y0)>int64_t(im.width)*im.height/5)continue;
      ++top_attempted;
      auto zAt=[&](int x,int y){
        const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
        if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);return .001*double(n);}
        float n;std::memcpy(&n,ptr,4);return double(n);
      };
      auto coloredAt=[&](int x,int y){
        const auto v=hsv.at<cv::Vec3b>(std::min(hsv.rows-1,int(y*sy)),std::min(hsv.cols-1,int(x*sx)));
        return v[1]>=55&&v[2]>=45&&(v[0]<=18||v[0]>=165||(v[0]>=90&&v[0]<=140));
      };
      std::vector<double> seed;
      for(int y=y0+(y1-y0)/4;y<y1-(y1-y0)/4;y+=4)
        for(int x=x0+(x1-x0)/4;x<x1-(x1-x0)/4;x+=4){
          const double z=zAt(x,y);if(coloredAt(x,y)&&std::isfinite(z)&&z>.15&&z<4.)seed.push_back(z);
        }
      if(seed.size()<12){report("result","SEED_LOW:"+std::to_string(seed.size()));++top_rejected_samples;continue;}
      std::nth_element(seed.begin(),seed.begin()+seed.size()/2,seed.end());const double center_z=seed[seed.size()/2];
      nvwa::SegInstance candidate;candidate.box=p;candidate.box.class_id=-1;candidate.box.score=0.;
      candidate.box.x1=x0;candidate.box.y1=y0;candidate.box.x2=x1;candidate.box.y2=y1;
      candidate.mask.assign(size_t(im.width)*im.height,0);
      for(int y=y0;y<y1;++y)for(int x=x0;x<x1;++x){
        const double z=zAt(x,y);
        if(std::isfinite(z)&&std::abs(z-center_z)<.22&&coloredAt(x,y))
          candidate.mask[size_t(y)*im.width+x]=1;
      }
      nvwa::PhysicalSamplingAudit recovery_sample;
      auto samples=sample(candidate,0,&recovery_sample);
      report("points",std::to_string(samples.size()));
      if(samples.size()<80||samples.size()>1600){report("result",samples.size()<80?"POINTS_LOW":"POINTS_HIGH");++top_rejected_samples;continue;}
      if(!recoveryBudget()){report("result","TIME_BUDGET");++top_rejected_budget;continue;}
      const auto cloud=nvwa::physicalCloud(samples);
      auto measured=nvwa::measureVisibleEdges(cloud);
      auto size=nvwa::previewSizeEvidence(measured);
      const auto& up=gravity_up;
      report("outline_mm",cv::format("%.3f",1000.*size.outline_m));
      report("supported_span_mm",cv::format("%.3f",1000.*size.supported_span_m));
      if(size.rejects_top||size.outline_m>.26||size.supported_span_m>.26||
         nvwa::fitLocalCube(measured,cloud,.35,false,up)){
        report("size_veto_reason",size.rejects_top?size.reason:size.outline_m>.26?"OUTLINE_GT_260MM":size.supported_span_m>.26?"SUPPORTED_SPAN_GT_260MM":"BASE_350_FIT");
        report("result","SIZE_VETO");++top_rejected_size;continue;}
      auto fit=nvwa::fitLocalCube(measured,cloud,.20,false,up);
      // A Pose ROI that spans several visible faces of one block never reaches
      // the 88 % single-plane dominance required for `single_face`, which
      // silently disabled both verifiers below. Offer the best measured plane
      // instead: the verifiers still enforce face support, the 200/350 size
      // conflict veto and the competing-350 rule, so nothing is certified that
      // the near path would not also accept.
      std::optional<nvwa::MeasuredCuboid> posed_face;
      if(!measured.single_face&&!measured.planes.empty()){
        posed_face=measured;posed_face->single_face=measured.planes.front();
      }
      const auto& face_cuboid=posed_face?*posed_face:measured;
      if(!fit&&measured.plane_count>=2&&recoveryBudget()){
        // Current RGB material silhouette inside Pose ROI; not the holey
        // depth-generated mask and not a rectangle filled by the detector.
        cv::Mat material_mask=cv::Mat::zeros(color_clean.size(),CV_8UC1);
        const int ax=std::max(0,int(std::floor(x0*sx))),ay=std::max(0,int(std::floor(y0*sy)));
        const int bx=std::min(material_mask.cols,int(std::ceil(x1*sx))),by=std::min(material_mask.rows,int(std::ceil(y1*sy)));
        for(int y=ay;y<by;++y)for(int x=ax;x<bx;++x){
          const auto v=hsv.at<cv::Vec3b>(y,x);
          if(v[1]>=55&&v[2]>=45&&(v[0]<=18||v[0]>=165||(v[0]>=90&&v[0]<=140)))
            material_mask.at<uint8_t>(y,x)=255;
        }
        try{
          std::string rt,rb;
          auto t=nvwa::previewDualFaceCube(measured,cloud,.20,material_mask,sx,sy,K,D,&rt);
          auto b=nvwa::previewDualFaceCube(measured,cloud,.35,material_mask,sx,sy,K,D,&rb);
          report("dual_200",rt);report("dual_350",rb);
          if(t&&!b)fit=t;
        }catch(const cv::Exception&){report("dual_200","CV_EXCEPTION");}
      }
      // Same metric face validator used by the normal Seg path, but use
      // current ordered Pose points when Seg is absent. Never trust the
      // network class alone; competing 350mm fits veto the candidate.
      if(!fit&&face_cuboid.single_face&&p.keypoints.size()==8&&recoveryBudget()){
        std::array<nvwa::TowerPoseKeypoint,8> kp{};
        for(size_t k=0;k<8;++k)kp[k]={p.keypoints[k].x,p.keypoints[k].y,p.keypoints[k].confidence};
        try{
          std::string rt,rb;
          auto t=nvwa::previewFrontFaceCube(face_cuboid,cloud,.20,kp,K,D,int(im.width),int(im.height),&rt);
          auto b=nvwa::previewFrontFaceCube(face_cuboid,cloud,.35,kp,K,D,int(im.width),int(im.height),&rb);
          report("face_200",rt);report("face_350",rb);
          if(t&&!b)fit=t;
        }catch(const cv::Exception&){}
      }
      // Most front-view TOP poses do not expose all four indexed points of
      // one face. Reuse the strict mask/plane verifier on current RGB-D
      // pixels, never a synthetic fourth keypoint or the detector rectangle.
      // Pad the search ROI only; the verifier rejects silhouettes touching
      // that ROI and competing 350 mm evidence still vetoes a recovery.
      if(!fit&&face_cuboid.single_face&&recoveryBudget()){
        ++top_mask_attempted;
        const int pad=std::clamp(int(std::ceil(.08*std::max(x1-x0,y1-y0))),6,16);
        const int px0=std::max(1,x0-pad),py0=std::max(1,y0-pad);
        const int px1=std::min(int(im.width)-1,x1+pad),py1=std::min(int(im.height)-1,y1+pad);
        cv::Mat roi_mask=cv::Mat::zeros(py1-py0,px1-px0,CV_8UC1);
        for(int y=py0;y<py1;++y)for(int x=px0;x<px1;++x){
          const double z=zAt(x,y);
          if(std::isfinite(z)&&std::abs(z-center_z)<.22&&coloredAt(x,y))
            roi_mask.at<uint8_t>(y-py0,x-px0)=1;
        }
        std::string qr;
        auto quad=nvwa::previewFrontMaskQuad(roi_mask,1.,1.,&qr);
        report("mask_quad",qr);
        if(quad.size()==4&&recoveryBudget()){
          for(auto& v:quad){v.x+=px0;v.y+=py0;}
          nvwa::SegInstance expanded;expanded.box=candidate.box;
          expanded.box.x1=px0;expanded.box.y1=py0;
          expanded.box.x2=px1;expanded.box.y2=py1;
          expanded.mask.assign(size_t(im.width)*im.height,0);
          for(int y=py0;y<py1;++y)
            std::memcpy(expanded.mask.data()+size_t(y)*im.width+px0,
                        roi_mask.ptr<uint8_t>(y-py0),size_t(px1-px0));
          nvwa::PhysicalSamplingAudit expanded_sample;
          auto ex_samples=sample(expanded,0,&expanded_sample);
          report("mask_points",std::to_string(ex_samples.size()));
          if(ex_samples.size()>=80&&ex_samples.size()<=1600&&recoveryBudget()){
            const auto ex_cloud=nvwa::physicalCloud(ex_samples);
            auto ex_measured=nvwa::measureVisibleEdges(ex_cloud);
            const auto ex_size=nvwa::previewSizeEvidence(ex_measured);
            if(ex_size.rejects_top||ex_size.outline_m>.26||ex_size.supported_span_m>.26||
               nvwa::fitLocalCube(ex_measured,ex_cloud,.35,false,up)){
              ++top_mask_veto;
            }else if(recoveryBudget()){
              // Same relaxation on the refined mask cloud: one plane is enough
              // to carry the square, the support and size gates still decide.
              std::optional<nvwa::MeasuredCuboid> ex_posed;
              if(!ex_measured.single_face&&!ex_measured.planes.empty()){
                ex_posed=ex_measured;ex_posed->single_face=ex_measured.planes.front();
              }
              const auto& ex_face=ex_posed?*ex_posed:ex_measured;
              try{
                std::string rt,rb;
                auto t=nvwa::previewFrontQuadCube(ex_face,ex_cloud,.20,quad,K,D,true,&rt);
                auto b=nvwa::previewFrontQuadCube(ex_face,ex_cloud,.35,quad,K,D,true,&rb);
                report("mask_200",rt);report("mask_350",rb);
                if(b)++top_mask_veto;
                if(t&&!b&&recoveryBudget()){
                  fit=std::move(t);candidate=std::move(expanded);
                  samples=std::move(ex_samples);measured=std::move(ex_measured);recovery_sample=expanded_sample;
                  ++top_mask_recovered;
                }
              }catch(const cv::Exception&){}
            }
          }
        }
      }
      // Keep the original admission rule for a successful fit; the 7 ms
      // sub-budget only gates optional extra work, not a completed fit.
      if(!fresh(job.stamp_ns)||steadyNs()-work_start>=24000000LL){
        ++top_rejected_budget;continue;
      }
      if(!fit){
        if(!recoveryBudget()){report("result","TIME_BUDGET");++top_rejected_budget;}else {report("result",measured.single_face?"SINGLE_FACE_SIZE_UNKNOWN":"NO_SIZE_FIT");++top_rejected_fit;}
        continue;
      }
      report("result","RECOVERED");
      pose_recovered_cad.emplace(segs.size(),*fit);
      segs.push_back(std::move(candidate));merged_seg.push_back(false);
      hints.push_back({"POSE_TOP_RGBD_RECOVERY",false,std::move(samples),std::move(measured),recovery_sample});
      ++recovery_count;++pose_guided;
    }
    add(task.status[0],"pose_top_recovery_attempted",std::to_string(top_attempted));
    add(task.status[0],"pose_top_recovery_size_reject",std::to_string(top_rejected_size));
    add(task.status[0],"pose_top_recovery_fit_reject",std::to_string(top_rejected_fit));
    add(task.status[0],"pose_top_recovery_sample_reject",std::to_string(top_rejected_samples));
    add(task.status[0],"pose_top_recovery_budget_reject",std::to_string(top_rejected_budget));
    add(task.status[0],"pose_top_recovery_mask_attempted",std::to_string(top_mask_attempted));
    add(task.status[0],"pose_top_recovery_mask_recovered",std::to_string(top_mask_recovered));
    add(task.status[0],"pose_top_recovery_mask_size_veto",std::to_string(top_mask_veto));
    // Keep both seam hints for display. Only an independent segmented
    // sibling can seed a missing mask for the normal phase-two geometry.
    size_t seam_pairs=0,seam_masks=0;
    for(size_t i=0;i+1<components.size();++i){
      if(!components[i].seam)continue;
      const auto* pair=&components[i++];
      ++seam_pairs;
      if(!recoveryBudget()||recovery_count||segs.size()>=16||!job.seg_ok)continue;
      auto mask=nvwa::b131::missingLayer(pair,segs,merged_seg,im.width,im.height,single_pixel);
      if(!mask||!recoveryBudget())continue;
      segs.push_back(std::move(*mask));merged_seg.push_back(false);
      hints.emplace_back();hints.back().source="RGBD_RECOVERY";
      ++recovery_count;++seam_masks;
    }
    add(task.status[0],"b131_seam_pairs",std::to_string(seam_pairs));
    const auto red_layers=std::count_if(components.begin(),components.end(),
      [](const auto& q){return q.seam&&q.color==0;});
    add(task.status[0],"b131_red_pairs",std::to_string(red_layers/2));
    add(task.status[0],"b131_blue_pairs",std::to_string(seam_pairs-red_layers/2));
    add(task.status[0],"b131_seam_masks",std::to_string(seam_masks));
    size_t component_masks=0;
    const auto* component_flag=std::getenv("B131_COMPONENT_PAIR");
    if(!recovery_count&&job.seg_ok&&components.size()>=2&&segs.size()<=14&&
       (!component_flag||std::string(component_flag)!="0")&&recoveryBudget()){
      std::vector<bool> failed(segs.size(),false);
      for(size_t i=0;i<segs.size()&&i<b123_sampling.size();++i){
        const auto& a=b123_sampling[i];
        failed[i]=hints[i].source=="RAW_MASK"&&a.attempted&&!a.cad_available&&!a.coast_applied&&
          a.geom_fail_reason!="BUDGET"&&std::none_of(weighted.begin(),weighted.end(),
            [&](const auto& row){return row.seg_index==i&&row.cube.has_value();});
      }
      auto extra=nvwa::b131::recoverComponents(components,segs,merged_seg,failed,im.width,im.height,single_pixel);
      if(recoveryBudget()&&processed+extra.size()<=8)for(auto& mask:extra){
        segs.push_back(std::move(mask));merged_seg.push_back(false);
        hints.emplace_back();hints.back().source="RGBD_RECOVERY";
        ++component_masks;++recovery_count;
      }
    }
    add(task.status[0],"b131_component_masks",std::to_string(component_masks));
    std::vector<cv::Rect> rois;
    // A TOP veto alone does not invalidate a good 350. Retry only failed
    // primary masks backed by an independent same-frame RGB-D component.
    const auto* retry_flag=std::getenv("B131_RETRY");
    const auto retryable=[&](size_t j,const nvwa::PoseBox& window){
      if(!scan_enabled||(retry_flag&&std::string(retry_flag)=="0")||
         j>=primary_count||j>=b123_sampling.size()||hints[j].source!="RAW_MASK")return false;
      const auto& audit=b123_sampling[j];
      if(!audit.attempted||audit.cad_available||audit.coast_applied||audit.geom_fail_reason=="BUDGET")return false;
      if(std::any_of(weighted.begin(),weighted.end(),[&](const auto& row){
        return row.seg_index==j&&row.cube.has_value();
      }))return false;
      return std::any_of(components.begin(),components.end(),[&](const auto& region){
        return nvwa::bboxIoU(window,region.box)>.55f&&nvwa::bboxIoU(segs[j].box,region.box)>.32f;
      });
    };
    auto offer=[&](const std::array<double,4>& b){
      if(!std::all_of(b.begin(),b.end(),[](double x){return std::isfinite(x);})||
         b[2]<=b[0]||b[3]<=b[1])return;
      nvwa::PoseBox q;q.x1=float(b[0]);q.y1=float(b[1]);q.x2=float(b[2]);q.y2=float(b[3]);
      if(!nvwa::validMergeBox(q))return;
      // Protect accepted and ambiguous observations from duplicate recovery.
      for(size_t j=0;j<segs.size();++j)
        if(!merged_seg[j]&&nvwa::bboxIoU(q,segs[j].box)>=.40&&!retryable(j,q))return;
      const double px=std::max(16.,.16*(b[2]-b[0])),py=std::max(16.,.16*(b[3]-b[1]));
      const int x0=int(std::clamp(std::floor(b[0]-px),0.,double(im.width)));
      const int y0=int(std::clamp(std::floor(b[1]-py),0.,double(im.height)));
      const int x1=int(std::clamp(std::ceil(b[2]+px),0.,double(im.width)));
      const int y1=int(std::clamp(std::ceil(b[3]+py),0.,double(im.height)));
      cv::Rect roi(x0,y0,x1-x0,y1-y0);
      if(roi.width<20||roi.height<20||roi.area()>int(im.width*im.height*.5))return;
      for(const auto& p:rois){const double a=(p&roi).area();
        if(a>.65*std::min(p.area(),roi.area()))return;}
      if(rois.size()<12)rois.push_back(roi);
    };
    if(job.pose_ok)for(size_t i=0;i<job.pose_boxes.size();++i){
      if(merged_pose[i]||initial.pose_to_seg[i]>=0)continue;
      const auto& b=job.pose_boxes[i];offer({b.x1,b.y1,b.x2,b.y2});
    }
    // Seed only a search window. Native depth, overlap checks, measured
    // outlines and the competing 200/350 mm fits remain mandatory.
    const auto before_scan=rois.size();
    for(const auto& hint:components){
      if(hint.seam)continue; // never use a half as a generic recovery ROI
      const auto& b=hint.box;
      offer({b.x1,b.y1,b.x2,b.y2});
    }
    if(scan_enabled)add(task.status[0],"b131_scan_rois",std::to_string(rois.size()-before_scan));
    size_t projected_hints=0;
    if(world){
      for(const auto& corners:weighted_tracker_.recoveryWorldVertices(job.stamp_ns)){
        if(!recoveryBudget())break;
        std::vector<cv::Point3d> xyz;xyz.reserve(8);
        for(const auto& v:corners){
          const auto p=track_pose.inverse(v);
          if(!std::all_of(p.begin(),p.end(),[](double x){return std::isfinite(x);})||p[2]<=.15||p[2]>4.)break;
          xyz.emplace_back(p[0],p[1],p[2]);
        }
        if(xyz.size()!=8)continue;
        std::vector<cv::Point2d> uv;
        cv::projectPoints(xyz,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),K,D,uv);
        if(uv.size()!=8)continue;
        std::array<double,4> b{double(im.width),double(im.height),0.,0.};
        bool valid=true;
        for(const auto& p:uv){
          if(!std::isfinite(p.x)||!std::isfinite(p.y)||std::abs(p.x)>4.*im.width||std::abs(p.y)>4.*im.height){valid=false;break;}
          b[0]=std::min(b[0],p.x);b[1]=std::min(b[1],p.y);
          b[2]=std::max(b[2],p.x);b[3]=std::max(b[3],p.y);
        }
        if(!valid||b[2]<=0||b[3]<=0||b[0]>=im.width||b[1]>=im.height)continue;
        b[0]=std::clamp(b[0],0.,double(im.width));b[1]=std::clamp(b[1],0.,double(im.height));
        b[2]=std::clamp(b[2],0.,double(im.width));b[3]=std::clamp(b[3],0.,double(im.height));
        const auto before=rois.size();offer(b);projected_hints+=rois.size()>before;
      }
    }else for(const auto& b:weighted_tracker_.recoveryBoxes(job.stamp_ns))offer(b);
    add(task.status[0],"track_projected_roi_hints",std::to_string(projected_hints));
    // Round robin across local hints so a failing first ROI cannot own
    // every frame. Global search has its own 5 Hz deadline, independent
    // of unmatched Pose detections.
    if(!rois.empty()){
      const size_t offset=recovery_roi_cursor_++%rois.size();
      std::rotate(rois.begin(),rois.begin()+offset,rois.end());
      if(rois.size()>2)rois.resize(2);
    }
    const bool global_due=tick>=next_recovery_ns_;
    const cv::Rect full(0,0,int(im.width),int(im.height));
    // Global scan gets a turn when due, rather than being permanently
    // starved by repeatedly failing local hints.
    if(global_due)rois.insert(rois.begin(),full);
    if(segs.size()<16)for(const auto& roi:rois){
      if(recovery_count>=1||!recoveryBudget())break;
      const bool global=roi==full;
      if(global){scanned=true;next_recovery_ns_=steadyNs()+200000000LL;}
      else ++local_scans;
      const int step=global?8:std::max(4,(std::max(roi.width,roi.height)+255)/256);
      const int gw=(roi.width+step-1)/step,gh=(roi.height+step-1)/step;
      if(gw<=256&&gh<=256){
        std::vector<nvwa::RecoveryCell> grid(size_t(gw)*gh);
        auto colorAt=[&](int x,int y){
          const int u=std::min(hsv.cols-1,x*hsv.cols/int(im.width));
          const int v=std::min(hsv.rows-1,y*hsv.rows/int(im.height));
          const auto q=hsv.at<cv::Vec3b>(v,u);
          return q[1]>=65&&q[2]>=50&&(q[0]<=18||q[0]>=165||(q[0]>=90&&q[0]<=140));
        };
        auto depthAt=[&](int x,int y){
          const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
          float value=0.;if(bytes==2){uint16_t raw;std::memcpy(&raw,ptr,2);value=raw*.001f;}
          else std::memcpy(&value,ptr,4);
          return value;
        };
        for(int y=0;y<gh;++y)for(int x=0;x<gw;++x){
          const int u=std::min(roi.x+roi.width-1,roi.x+x*step+step/2);
          const int v=std::min(roi.y+roi.height-1,roi.y+y*step+step/2);
          grid[size_t(y)*gw+x]={depthAt(u,v),colorAt(u,v)};
        }
        auto regions=nvwa::rgbdRecoveryRegions(grid,gw,gh);
        auto boxOf=[&](const nvwa::RecoveryRegion& region){
          nvwa::PoseBox b;b.class_id=-1;b.score=0.f;
          b.x1=float(roi.x+region.x0*step);b.y1=float(roi.y+region.y0*step);
          b.x2=float(std::min(roi.x+roi.width,roi.x+(region.x1+1)*step));
          b.y2=float(std::min(roi.y+roi.height,roi.y+(region.y1+1)*step));return b;
        };
        auto poseSupport=[&](const nvwa::RecoveryRegion& region){
          if(!job.pose_ok)return false;
          const auto b=boxOf(region);
          for(size_t i=0;i<job.pose_boxes.size();++i)
            if(!merged_pose[i]&&initial.pose_to_seg[i]<0&&
               nvwa::bboxIoU(b,job.pose_boxes[i])>=.40f)return true;
          return false;
        };
        std::stable_sort(regions.begin(),regions.end(),[&](const auto& a,const auto& b){
          return poseSupport(a)>poseSupport(b);
        });
        for(const auto& region:regions){
          if(recovery_count>=1||!recoveryBudget())break;
          // A local crop boundary is not a measured material boundary.
          if(!global&&(region.x0==0||region.y0==0||region.x1==gw-1||region.y1==gh-1))continue;
          const auto b=boxOf(region);
          bool overlap=false;
          // Keep the whole component for refitting, never subtract a mask.
          bool retry_overlap=false;
          for(size_t i=0;i<segs.size();++i){
            if(merged_seg[i]||segs[i].mask.size()!=size_t(im.width)*im.height)continue;
            if(nvwa::mergeIntersection(b,segs[i].box)<=0.)continue;
            size_t covered=0;
            for(int cell:region.cells){
              const int x=std::min(roi.x+roi.width-1,roi.x+(cell%gw)*step+step/2);
              const int y=std::min(roi.y+roi.height-1,roi.y+(cell/gw)*step+step/2);
              covered+=segs[i].mask[size_t(y)*im.width+x]!=0;
            }
            if(double(covered)>=.15*region.cells.size()){
              if(retryable(i,b)){retry_overlap=true;continue;}
              overlap=true;break;
            }
          }
          if(overlap)continue;
          if(retry_overlap)++overlap_retries;
          nvwa::SegInstance candidate;candidate.box=b;
          candidate.mask.assign(size_t(im.width)*im.height,0);
          int bx0=int(im.width),by0=int(im.height),bx1=0,by1=0;
          // Refine within cells on the native depth grid. The coarse
          // cell only proposes an ROI, not a measured filled rectangle.
          for(int cell:region.cells){
            const int x0=roi.x+(cell%gw)*step,y0=roi.y+(cell/gw)*step;
            for(int y=y0;y<std::min(roi.y+roi.height,y0+step);++y)
              for(int x=x0;x<std::min(roi.x+roi.width,x0+step);++x){
                const float z=depthAt(x,y);
                if(std::isfinite(z)&&z>=.15f&&z<=4.f&&std::abs(z-grid[cell].depth)<=.035f&&colorAt(x,y)){
                  candidate.mask[size_t(y)*im.width+x]=1;
                  bx0=std::min(bx0,x);by0=std::min(by0,y);bx1=std::max(bx1,x+1);by1=std::max(by1,y+1);
                }
              }
          }
          candidate.box.x1=float(bx0);candidate.box.y1=float(by0);
          candidate.box.x2=float(bx1);candidate.box.y2=float(by1);
          if(!nvwa::validMergeBox(candidate.box)||!recoveryBudget())continue;
          nvwa::PhysicalSamplingAudit recovery_sample;
          auto samples=sample(candidate,0,&recovery_sample);
          if(samples.size()<80||samples.size()>1600||!recoveryBudget())continue;
          const auto cloud=nvwa::physicalCloud(samples);
          auto measured=nvwa::measureVisibleEdges(cloud);
          const auto& up=gravity_up;
          // Recovery is deliberately stricter than ordinary partial
          // proposals: require a full supported square, no cropped fit.
          const auto base=nvwa::fitLocalCube(measured,cloud,nvwa::v3_material::base_edge,false,up);
          const auto top=nvwa::fitLocalCube(measured,cloud,nvwa::v3_material::top_edge,false,up);
          // Retry cannot turn a rejected TOP into a smaller cube.
          if(retry_overlap&&(!base||base->inferred||top))continue;
          if(bool(base)==bool(top)||!fresh(job.stamp_ns)||steadyNs()-work_start>=24000000LL)continue;
          // Do not certify a 200 mm colored patch on a larger plane.
          // Require all four measured face sides plus color structure or
          // later orientation evidence; nominal CAD remains a proposal.
          bool full_face=false;
          const double edge=base?base->edge:top->edge;
          for(const auto& f:measured.outlines){
            if(!std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool v){return v;}))continue;
            if(nvwa::nearSize((f.corners[1]-f.corners[0]).norm(),edge)&&
               nvwa::nearSize((f.corners[3]-f.corners[0]).norm(),edge))full_face=true;
          }
          if(!full_face)continue;
          // A 200 mm patch on a 350 mm surface is not sufficient.
          // For the new recovery path require a genuine split-color face
          // before accepting a TOP proposal, independently of Pose.
          if(top){
            const auto mask=nvwa::smallPhysicalMask(candidate,int(im.width),int(im.height),color_clean.size());
            bool mixed=false;
            for(const auto& f:measured.outlines){
              if(!nvwa::supportedFace(f)||!nvwa::nearSize((f.corners[1]-f.corners[0]).norm(),edge)||
                 !nvwa::nearSize((f.corners[3]-f.corners[0]).norm(),edge))continue;
              std::array<cv::Point2f,4> uv;bool ok=true;
              for(size_t k=0;k<4;++k){
                auto q=project(f.corners[k]);if(!q){ok=false;break;}
                uv[k]=cv::Point2f(float(q->x),float(q->y));
              }
              if(ok&&nvwa::previewMixedFace(color_clean,mask,uv).valid){mixed=true;break;}
            }
            if(!mixed)continue;
          }
          if(!fresh(job.stamp_ns)||steadyNs()-work_start>=24000000LL)break;
          const bool guided=poseSupport(region);
          segs.push_back(std::move(candidate));merged_seg.push_back(false);
          hints.push_back({guided?"POSE_RGBD_RECOVERY":"RGBD_RECOVERY",false,std::move(samples),std::move(measured),recovery_sample});
          if(retry_overlap)++overlap_recovered;
          ++recovery_count;pose_guided+=guided;
        }
      }
    }
    add(task.status[0],"rgbd_recovery_local_scans",std::to_string(local_scans));
    add(task.status[0],"rgbd_recovery_scan",scanned?"true":"false");
    add(task.status[0],"rgbd_recovery_ms",cv::format("%.1f",(steadyNs()-recovery_start)*1e-6));
    add(task.status[0],"rgbd_recovery_count",std::to_string(recovery_count));
    add(task.status[0],"rgbd_pose_guided",std::to_string(pose_guided));
    add(task.status[0],"rgbd_independent",std::to_string(recovery_count-pose_guided));

    };
    // PnP candidates retain their frame-local inputs across both geometry phases.
    struct RecoveryWork {
      size_t si=0,plane_hits=0;
      int class_id=-1;
      double z=0.;
      nvwa::PreviewSizeEvidence size;
      std::vector<nvwa::PhysicalSample> samples;
      std::vector<Eigen::Vector3d> points;
      std::vector<double> zs;
      nvwa::MeasuredCuboid measured;
      cv::Mat full_mask,small_mask;
      cv::Rect roi;
      std::optional<nvwa::LocalCube> base_cube,top_cube;
      nvwa::FarMaskCubeResult far_mask;
      nvwa::B128MetricRect metric_rect;
      bool far_mask_recovery=false,metric_rect_preview=false;
      bool far_pending=false,metric_pending=false,reserved=false,reserved_attempted=false;
      std::string far_budget="NOT_CHECKED",metric_rect_budget="NOT_CHECKED",attempt_order;
    };
    struct PnpWork {std::shared_ptr<RecoveryWork> w;size_t row;int pi,cls;};
    std::vector<PnpWork> pnp_work;
    std::shared_ptr<RecoveryWork> far_work;
    if(job.targeted()){
      add(task.status[0],"b131_mode",job.zoom_mode==7?"preview":"shadow");
      add(task.status[0],"b131_parent",std::to_string(job.far_target.parent));
      add(task.status[0],"b131_parent_z_m",std::to_string(job.far_target.depth));
      add(task.status[0],"b131_parent_h_m",std::to_string(job.far_target.height));
      add(task.status[0],"b131_crop_pass",job.crop_pass?"true":"false");
      add(task.status[0],"b131_proposal",job.proposal_reason);
      add(task.status[0],"b131_low_conf_crop",job.far_low_conf?"true":"false");
      add(task.status[0],"b131_proposal_decode",job.far_proposal_decode);
      add(task.status[0],"b131_proposal_count",std::to_string(job.far_proposals.size()));
      add(task.status[0],"b131_proposal_decode_ms",cv::format("%.3f",job.far_proposal_decode_ms));
      add(task.status[0],"b131_crop_detect",job.zoom_pose_reason);
      add(task.status[0],"b131_crop_seg",job.zoom_seg_reason);
      if(job.zoom_mode==7){
        const auto tile=job.zoom_tile;
        add(task.status[0],"b132_native_crop",cv::format("%d,%d,%d,%d",tile.x,tile.y,tile.w,tile.h));
        add(task.status[0],"b132_native_crop_original_side",std::to_string(job.zoom_original_side));
        add(task.status[0],"b132_native_crop_tight",job.tight_native_crop?"true":"false");
        add(task.status[0],"b132_shared_pose_crop",job.shared_pose_crop?"true":"false");
        add(task.status[0],"b132_native_crop_depth_fallbacks",std::to_string(job.crop_depth_fallbacks));
        add(task.status[0],"b132_native_crop_seg_lifted",std::to_string(job.zoom_seg.size()));
      }
      add(task.status[0],"b131_children",job.far_children.reason);
      add(task.status[0],"b131_coverage",std::to_string(job.far_children.evidence.parent_coverage));
      add(task.status[0],"b131_child_pose",cv::format("%d,%d",job.far_pose[0],job.far_pose[1]));
      add(task.status[0],"b131_kpts",cv::format("%d,%d",job.far_corners[0],job.far_corners[1]));
    }
    for(int phase=0;phase<2;++phase){
    if(phase==1){
      add(task.status[0],"primary_geometry_ms",cv::format("%.1f",(steadyNs()-work_start)*1e-6));
      add(task.status[0],"primary_processed",std::to_string(processed));
      if(processed>=8||!fresh(job.stamp_ns)||steadyNs()-work_start>=24000000LL){
        add(task.status[0],"rgbd_recovery_skipped","PRIMARY_BUDGET");break;
      }
      recover();
      if(segs.size()==primary_count)break;
      rejected.resize(segs.size(),false);measured_ok.resize(segs.size(),false);
      // Never change an association that has already contributed primary
      // geometry. Only previously unmatched Pose boxes may attach to recovery.
      auto skip_pose=merged_pose;auto skip_seg=merged_seg;
      for(size_t i=0;i<initial.pose_to_seg.size();++i)if(initial.pose_to_seg[i]>=0)skip_pose[i]=true;
      for(size_t i=0;i<primary_count;++i)skip_seg[i]=true;
      const auto extra=nvwa::fusePreviewInstances(job.pose_boxes,segs,skip_pose,skip_seg,int(im.width),int(im.height));
      fused.seg_to_pose.resize(segs.size(),-1);
      for(size_t i=0;i<extra.pose_to_seg.size();++i)if(extra.pose_to_seg[i]>=int(primary_count)){
        fused.pose_to_seg[i]=extra.pose_to_seg[i];fused.seg_to_pose[size_t(extra.pose_to_seg[i])]=int(i);
      }
      association=fused.pose_to_seg;
    }
    std::vector<size_t> order,original_order;
    std::vector<bool> deferred(primary_count,false);
    if(phase==0){
      for(size_t i=0;i<primary_count;++i)if(hints[i].source!="RAW_MASK")order.push_back(i);
      for(size_t i=0;i<primary_count;++i)if(hints[i].source=="RAW_MASK")order.push_back(i);
      original_order=order;
      std::vector<nvwa::GeometryFairOrder::Box> boxes;
      for(auto i:original_order){const auto& b=segs[i].box;boxes.push_back({b.x1,b.y1,b.x2,b.y2});}
      const auto ranked=geometry_fair_.order(boxes,job.stamp_ns,im.header.frame_id);
      for(size_t i=0;i<ranked.size();++i)order[i]=original_order[ranked[i]];
      add(task.status[0],"geometry_fair_max_debt",std::to_string(geometry_fair_.maxDebt()));
    }else for(size_t i=primary_count;i<segs.size();++i)order.push_back(i);
    {
      // Always record T1 decisions, even when experimental shadow is off.
      b123_sampling.resize(segs.size());
      for(size_t i:order){
        auto& a=b123_sampling[i];a.source=hints[i].source;
        a.sampling=hints[i].sampling;
        a.stage=hints[i].measured?"PREPASS":"NOT_SAMPLED";
      }
    }
    // P2 separates legacy measurement/fit from shared recovery and final
    // evidence construction. All retained input belongs to this acquisition;
    // there is no refit, historical cloud or change to instance association.
    std::vector<std::shared_ptr<RecoveryWork>> recovery_work;
    // Option 2 reference: the verified 0.35 base cubes of this acquisition. A
    // 0.20 layer whose own face fit failed only because the rays graze it is
    // derived from one of these instead, and never from an unverified cube.
    // Copies, not pointers: a work item does not outlive its own iteration.
    std::vector<nvwa::LocalCube> verified_bases;
    const auto remember_base=[&](const std::optional<nvwa::LocalCube>& base){
      if(!base||base->inferred||std::abs(base->edge-.35)>.001)return;
      if(!base->center.allFinite()||!base->axes.allFinite()||!(base->coverage>=.78))return;
      if(verified_bases.size()>=8)return;
      verified_bases.push_back(*base);
    };
    // The token rests on that plane inside one block height above it. This only
    // proposes a base; previewFarMaskCube's own CAD gates decide.
    const auto verified_base_for=[&](const RecoveryWork& w)->const nvwa::LocalCube*{
      const nvwa::LocalCube* best=nullptr;double best_gap=1e9;
      if(w.points.empty())return nullptr;
      for(const auto& base:verified_bases){
        // Which face of the base cube is its TOP face is chosen by gravity
        // alignment (baseTopPlane). Assuming axes.col(2) is up was only ever
        // right for the near producer: the far-mask base cube's col(2) is the
        // measured FRONT-face normal (the depth axis), which put this "top
        // plane" on the block's BACK face and its window at -0.33..-0.39 m from
        // every far 0.20 layer. A base that is not upright, or whose columns
        // are ambiguous against gravity, is skipped rather than resolved.
        const auto top_plane=nvwa::baseTopPlane(base);
        if(!top_plane.ok)continue;
        const Eigen::Vector3d up=top_plane.up;
        const Eigen::Vector3d plane=top_plane.point;
        std::vector<double> heights;heights.reserve(w.points.size());
        for(const auto& p:w.points)if(p.allFinite())heights.push_back(up.dot(p-plane));
        if(heights.size()<80)continue;
        std::nth_element(heights.begin(),heights.begin()+heights.size()/2,heights.end());
        const double gap=heights[heights.size()/2];
        if(gap<-.06||gap>.40)continue;
        if(std::abs(gap)<best_gap){best_gap=std::abs(gap);best=&base;}
      }
      return best;
    };
    std::vector<std::function<void()>> finalize_work;
    std::vector<nvwa::B129RecoveryRank> recovery_ranks;
    const auto recovery_budget=[&](const RecoveryWork& w,bool metric)->std::string{
      if(!recovery_queue_enabled){
        if(!fresh(job.stamp_ns)||steadyNs()-work_start>=21000000LL)return "TIME";
        return far_mask_attempts>=6?"FAR_COUNT":"OK";
      }
      const std::string budget=nvwa::b128RecoveryBudget(true,metric,far_mask_attempts,
        metric_rect_attempts,fresh(job.stamp_ns),steadyNs()-work_start);
      if(budget!="OK")return budget;
      return nvwa::b129NearQuota(w.z,recovery_near_attempts);
    };
    const auto record_attempt=[&](RecoveryWork& w,const char* path){
      if(w.z<1.5)++recovery_near_attempts;
      else if(w.z<2.)++recovery_mid_attempts;
      else ++recovery_far_attempts;
      if(w.reserved){w.reserved_attempted=true;recovery_reserved_attempted=true;}
      const auto ordinal=std::to_string(far_mask_attempts+metric_rect_attempts);
      if(!w.attempt_order.empty())w.attempt_order+=",";
      w.attempt_order+=ordinal+":"+path;
      if(!recovery_order_z_m.empty()){recovery_order_z_m+=",";recovery_order_indices+=",";recovery_order_paths+=",";}
      recovery_order_z_m+=cv::format("%.6f",w.z);
      recovery_order_indices+=std::to_string(w.si);
      recovery_order_paths+=path;
    };
    const auto record_denial=[&](const std::string& why){
      if(why=="TIME")++recovery_time_rejected;else ++recovery_count_rejected;
    };
    const auto run_far=[&](RecoveryWork& w)->bool{
      if(!w.far_pending)return false;
      w.far_pending=false;
      w.far_budget=recovery_budget(w,false);
      if(w.far_budget!="OK"){
        w.far_mask.reason="BUDGET";record_denial(w.far_budget);return false;
      }
      ++far_mask_attempts;record_attempt(w,"FAR_MASK");
      try{
        // Multi-frame cloud support. Only when the frames really are the same
        // detection of the same object does far_cloud_fusion return a cloud;
        // the verifier below then runs its unchanged gates on it. B132_FAR_MULTIFRAME=0
        // disables the evidence and restores the single-frame behaviour.
        nvwa::FarCloudFusion fusion;
        const char* multiframe_raw=std::getenv("B132_FAR_MULTIFRAME");
        if(!(multiframe_raw&&std::string(multiframe_raw)=="0")&&!w.samples.empty()&&w.z>=1.5){
          try{
            fusion=nvwa::farCloudFusion(w.samples,w.roi,int(im.width),int(im.height),K,D,
              far_cloud_history_,w.class_id,int(job.sequence),job.stamp_ns,
              std::clamp(.0032*w.z*w.z,.010,.024),1600,
              job.zoom_mode==7?&far_cloud_pose:nullptr,depth_projection?&*depth_projection:nullptr);
          }catch(const cv::Exception&){fusion={};fusion.reason="CV_EXCEPTION";}
        }
        w.far_mask=nvwa::previewFarMaskCube(w.points,w.full_mask,K,D,w.roi,w.size.rejects_top,
          verified_base_for(w),&fusion);
        if(w.far_mask.cube&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
          if(w.far_mask.cube->edge<.25)w.top_cube=w.far_mask.cube;else w.base_cube=w.far_mask.cube;
          remember_base(w.base_cube);
          w.far_mask_recovery=true;++far_mask_recovered;
          if(w.metric_pending){
            w.metric_pending=false;w.metric_rect.reason="SKIP_HAS_CUBE";
          }
        }else if(w.far_mask.cube)w.far_mask.reason="RESULT_EXPIRED";
      }catch(const cv::Exception&){w.far_mask.reason="CV_EXCEPTION";}
      return true;
    };
    const auto run_metric=[&](RecoveryWork& w)->bool{
      if(!w.metric_pending)return false;
      w.metric_pending=false;
      if(w.base_cube||w.top_cube){w.metric_rect.reason="SKIP_HAS_CUBE";return false;}
      w.metric_rect_budget=recovery_budget(w,true);
      if(w.metric_rect_budget!="OK"){
        w.metric_rect.reason="BUDGET";record_denial(w.metric_rect_budget);return false;
      }
      ++metric_rect_attempts;record_attempt(w,"METRIC_RECT");
      try{
        w.metric_rect=nvwa::b128MetricRect(w.measured,w.points,w.full_mask,K,D,w.size.rejects_top,surface_audit_enabled);
        if(w.metric_rect.cube&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
          ++metric_rect_supported;
          if(metric_rect_mode=="preview"){
            if(w.metric_rect.cube->edge<.25)w.top_cube=w.metric_rect.cube;
            else w.base_cube=w.metric_rect.cube;
            w.metric_rect_preview=true;++metric_rect_drawn;
          }
        }else if(w.metric_rect.cube)w.metric_rect.reason="RESULT_EXPIRED";
      }catch(const cv::Exception&){w.metric_rect.reason="CV_EXCEPTION";}
      return true;
    };
    // Limit the debug work per frame. No depth processing in GPU workers.
    for(size_t si:order){
      const auto& inst=job.seg_frame.instances[si];
      auto note=[&](const char* stage,const char* reason){
        if(si<b123_sampling.size()){
          auto& a=b123_sampling[si];a.stage=stage;a.reason=reason;
          a.geom_fail_reason=std::string(reason)=="TIME_BUDGET"?"BUDGET":reason;
        }
      };
      if(si<merged_seg.size()&&merged_seg[si]){note("SKIPPED","MERGED_OR_DUPLICATE");++merged_skipped;continue;}
      // Prefer all visible instances in ordinary scenes; bound worst-case
      // CPU work and expose the number actually processed.
      if(!fresh(job.stamp_ns)){note("SKIPPED","EXPIRED");++expired_skipped;continue;}
      if(inst.mask.size()!=size_t(im.width)*im.height){note("SKIPPED","INVALID_MASK");++invalid_candidate;continue;}
      const auto& b=inst.box;
      if(!std::isfinite(b.x1)||!std::isfinite(b.y1)||!std::isfinite(b.x2)||!std::isfinite(b.y2)||
         b.x1<0||b.y1<0||b.x2>im.width||b.y2>im.height||b.x2<=b.x1||b.y2<=b.y1){note("SKIPPED","INVALID_BOX");++invalid_candidate;continue;}
      const int x0=std::max(1,int(std::ceil(b.x1))),y0=std::max(1,int(std::ceil(b.y1)));
      const int x1=std::min(int(im.width)-1,int(std::ceil(b.x2)));
      const int y1=std::min(int(im.height)-1,int(std::ceil(b.y2)));
      if(x1<=x0||y1<=y0){note("SKIPPED","EMPTY_ROI");++invalid_candidate;continue;}
      if(processed>=8||(processed>0&&steadyNs()-work_start>24000000LL)){note("SKIPPED","TIME_BUDGET");++budget_skipped;if(phase==0)deferred[si]=true;continue;}
      ++processed;
      b123_sampling[si].attempted=true;
      cv::Mat full_mask(int(im.height),int(im.width),CV_8UC1,
        const_cast<uint8_t*>(inst.mask.data())),small_mask;
      cv::resize(full_mask,small_mask,color_clean.size(),0,0,cv::INTER_NEAREST);
      if(nvwa::previewBackgroundMask(hsv,small_mask)){note("SKIPPED","BACKGROUND");++background;continue;}
      // Same sampling/erosion for prepass and normal fit. Reuse the
      // measured geometry, rather than running RANSAC twice per mask.
      const auto& hint=hints[si];
      auto sampling=hint.sampling;
      auto samples=hint.measured?hint.samples:sample(inst,0,&sampling);
      if(si<b123_sampling.size()){
        b123_sampling[si].sampling=sampling;b123_sampling[si].fit_input=int(samples.size());
      }
      if(samples.size()<80||samples.size()>1600){note("SAMPLED",samples.size()<80?"POINTS_LOW":"POINTS_HIGH");
        b123_sampling[si].geom_fail_reason=samples.empty()?"SAMPLE_EMPTY":
          std::string(samples.size()<80?"POINTS_LOW:":"POINTS_HIGH:")+std::to_string(samples.size());add(task.status[0],"geometry_seg_reject_"+std::to_string(si),std::string(samples.size()<80?"POINTS_LOW":"POINTS_HIGH")+":"+std::to_string(samples.size()));++depth_insufficient;continue;}
      if(si<b123_sampling.size())b123_sampling[si].fit_input=int(samples.size());
      auto points=nvwa::physicalCloud(samples);
      std::vector<double> zs;zs.reserve(samples.size());
      for(const auto& q:samples)zs.push_back(q.point.z());
      auto measured=hint.measured?*hint.measured:nvwa::measureVisibleEdges(points);
      if(!measured.plane_count){note("FITTED","NO_PLANE");add(task.status[0],"geometry_seg_reject_"+std::to_string(si),"NO_PLANE");++no_plane;continue;}
      note("FITTED","PLANE_AVAILABLE");
      b123_sampling[si].plane_measured=true;
      for(const auto& p:measured.planes){
        b123_sampling[si].plane_max_hits=std::max(b123_sampling[si].plane_max_hits,p.inliers.size());
        b123_sampling[si].plane_total_hits+=p.inliers.size();
      }
      // Copy only the original dominant plane and its raw observed outline.
      // No size, class, PnP or refined CAD prior enters the experimental span.
      if(b123_edge_shadow_&&si<b123_legacy.size()&&hint.source=="RAW_MASK"&&!hint.inferred&&
         measured.single_face&&!measured.planes.empty()){
        const auto& plane=measured.planes.front();
        for(const auto& face:measured.outlines)if(face.plane_index==0){
          auto& f=b123_legacy[si].span_face;
          f.normal={plane.normal.x(),plane.normal.y(),plane.normal.z()};
          f.offset=plane.offset;f.rms=plane.rmse;f.inliers=plane.inliers.size();
          f.fraction=double(f.inliers)/points.size();
          for(size_t i=0;i<4;++i){const auto& q=face.raw_extent_corners[i];f.raw[i]={q.x(),q.y(),q.z()};}
          f.available=true;break;
        }
      }
      measured_ok[si]=true;
      triples+=measured.orthogonal_triples;
      auto size=nvwa::previewSizeEvidence(measured);
      const int pi=fused.seg_to_pose[si];
      const int pose_class=pi>=0&&job.pose_ok?job.pose_boxes[size_t(pi)].class_id:-1;
      const bool recovery=hints[si].source=="POSE_RGBD_RECOVERY"||hints[si].source=="RGBD_RECOVERY"||hints[si].source=="POSE_TOP_RGBD_RECOVERY";
      const int original_material=nvwa::materialColor(hsv,small_mask);
      int material=original_material;
      const auto& up=gravity_up;
      const bool partial=gravity_valid&&b.y2>=im.height-10&&b.y1>5;
      auto base_cube=nvwa::fitLocalCube(measured,points,nvwa::v3_material::base_edge,partial,up);
      auto top_cube=nvwa::fitLocalCube(measured,points,nvwa::v3_material::top_edge,false,up);
      // Retry only a failed raw Seg depth fit. RANSAC's inliers must agree
      // with the refined plane, otherwise a real face is split into fragments.
      // Original successful CADs and every size/coverage gate retain precedence.
      bool plane_consensus_recovery=false;
      if(job.zoom_mode==7&&!base_cube&&!top_cube&&hint.source=="RAW_MASK"&&!hint.inferred&&
         b.class_id>=0&&b.class_id<=1&&b.x1>=5&&b.y1>=5&&b.x2<=im.width-5&&b.y2<=im.height-5&&
         plane_consensus_attempts<3&&budget()){
        ++plane_consensus_attempts;
        auto refined=nvwa::recoverRawBaseConsensus(points,up);
        if(refined&&budget()){
          base_cube=std::move(refined->cube);measured=std::move(refined->measured);
          size=nvwa::previewSizeEvidence(measured);plane_consensus_recovery=true;
          ++plane_consensus_recovered;
          auto& audit=b123_sampling[si];audit.plane_max_hits=0;audit.plane_total_hits=0;
          for(const auto& plane:measured.planes){
            audit.plane_max_hits=std::max(audit.plane_max_hits,plane.inliers.size());
            audit.plane_total_hits+=plane.inliers.size();
          }
        }
      }
      // Current raw-mask depth seed before keypoint refinement; the source
      // distinguishes an independent plane-consensus retry.
      if(si<b123_legacy.size()&&hint.source=="RAW_MASK"&&!hint.inferred&&bool(base_cube)!=bool(top_cube)){
        const auto& seed=base_cube?*base_cube:*top_cube;
        if(!seed.inferred&&seed.center.allFinite()){
          auto& a=b123_legacy[si];
          a.depth_seed_mm=cv::Vec3d(seed.center.x()*1000.,seed.center.y()*1000.,seed.center.z()*1000.);
          a.seed_edge_mm=seed.edge<.25?200.:350.;a.seed_points=int(points.size());
          a.seed_source=plane_consensus_recovery?"RAW_MASK_DEPTH_CONSENSUS":"RAW_MASK_DEPTH_FIT";
        }
      }
      const auto recovered_cad=pose_recovered_cad.find(si);
      if(!base_cube&&!top_cube&&!size.rejects_top&&recovered_cad!=pose_recovered_cad.end())top_cube=recovered_cad->second;
      bool front_recovery=false,front_mask_recovery=false,front_rgb_recovery=false,dual_recovery=false;
      std::string dual350="NOT_ATTEMPTED",dual200="NOT_ATTEMPTED";
      std::string dual_admission="CAD_AVAILABLE";
      nvwa::DualFaceScaleAudit dual_audit350{},dual_audit200{};
      std::optional<nvwa::LocalCube> dual_scale_candidate;
      if(!base_cube&&!top_cube){
        if(measured.plane_count<2)dual_admission="NO_TWO_PLANES";
        else if(hint.source!="RAW_MASK"||(dual_scale_enabled&&hint.inferred))dual_admission="NOT_RAW_MASK";
        else if(size.outline_m>.78||size.supported_span_m>.78)dual_admission="SPAN_GT_780";
        else if(dual_attempts>=(dual_scale_enabled?4u:2u))dual_admission="ATTEMPT_LIMIT";
        else if(!fresh(job.stamp_ns)||steadyNs()-work_start>=21000000LL)dual_admission="TIME";
        else dual_admission="ELIGIBLE";
      }
      if(dual_admission=="ELIGIBLE"){
        // First two instances retain the original measured path. Extra
        // slots and newly relaxed hypotheses are inferred only.
        const bool allow_legacy=dual_attempts<2;
        ++dual_attempts;
        try{
          auto a=nvwa::previewDualFaceCube(measured,points,.35,small_mask,sx,sy,K,D,&dual350,
            dual_scale_enabled,allow_legacy,dual_scale_enabled?&dual_audit350:nullptr,dual_joint_enabled);
          auto t=size.rejects_top?std::optional<nvwa::LocalCube>{}:
            nvwa::previewDualFaceCube(measured,points,.20,small_mask,sx,sy,K,D,&dual200,
              dual_scale_enabled,allow_legacy,dual_scale_enabled?&dual_audit200:nullptr,dual_joint_enabled);
          if(size.rejects_top)dual200="SIZE_VETO";
          const bool a_legacy=a&&!a->inferred,t_legacy=t&&!t->inferred;
          if(fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
            if(a_legacy!=t_legacy){
              if(a_legacy)base_cube=a;else top_cube=t;
              dual_recovery=true;++dual_recovered;
            }else if(!a_legacy&&!t_legacy&&bool(a)!=bool(t)&&
                     dual350!="AMBIGUOUS_PAIR"&&dual200!="AMBIGUOUS_PAIR"){
              dual_scale_candidate=a?a:t;++dual_scale_supported;
            }
          }
          if(a&&t&&!a_legacy&&!t_legacy)dual_admission="AMBIGUOUS_SIZE";
          else if(!fresh(job.stamp_ns)||steadyNs()-work_start>=24000000LL)dual_admission="RESULT_EXPIRED";
          else dual_admission="ATTEMPTED";
        }catch(const cv::Exception&){dual350="CV_EXCEPTION";dual_admission="CV_EXCEPTION";}
      }
      std::string face350="NOT_ATTEMPTED",face200="NOT_ATTEMPTED",mask_quad="NOT_ATTEMPTED";
      std::string mask350="NOT_ATTEMPTED",mask200="NOT_ATTEMPTED",rgb350="NOT_ATTEMPTED",rgb200="NOT_ATTEMPTED",rgb_quad="NOT_ATTEMPTED";
      const auto gate=[&](bool mask)->std::string{
        if(base_cube||top_cube)return "CAD_AVAILABLE";
        if(!measured.single_face)return "NO_FACE";
        if(size.outline_m>.40||size.supported_span_m>.40)return "SPAN_GT_400";
        if(mask&&hints[si].source!="RAW_MASK")return "NOT_RAW_MASK";
        if(!mask&&(pi<0||!job.pose_ok))return "NO_MATCHED_POSE";
        if(!mask&&(pose_class<0||pose_class>2))return "POSE_CLASS";
        if(!mask&&size_t(pi)<merged_pose.size()&&merged_pose[size_t(pi)])return "MERGED_POSE";
        if(!mask&&job.pose_boxes[size_t(pi)].keypoints.size()!=8)return "KEYPOINT_COUNT";
        if((mask?front_mask_attempts:front_attempts)>=2)return "ATTEMPT_LIMIT";
        if(steadyNs()-work_start>=21000000LL)return "TIME_BUDGET";
        return "ELIGIBLE";
      };
      const std::string face_gate=gate(false);
      if(!base_cube&&!top_cube&&measured.single_face&&pi>=0&&job.pose_ok&&
         pose_class>=0&&pose_class<=2&&size.outline_m<=.40&&size.supported_span_m<=.40&&
         front_attempts<2&&steadyNs()-work_start<21000000LL&&
         (size_t(pi)>=merged_pose.size()||!merged_pose[size_t(pi)])&&
         job.pose_boxes[size_t(pi)].keypoints.size()==8){
        ++front_attempts;
        std::array<nvwa::TowerPoseKeypoint,8> kp{};
        const auto& points2d=job.pose_boxes[size_t(pi)].keypoints;
        for(size_t j=0;j<8;++j)kp[j]={points2d[j].x,points2d[j].y,points2d[j].confidence};
        // Network label is not a metric size measurement.
        try{
          auto a=nvwa::previewFrontFaceCube(measured,points,.35,kp,K,D,int(im.width),int(im.height),&face350);
          if(size.rejects_top)face200="SIZE_VETO";
          auto t=size.rejects_top?std::optional<nvwa::LocalCube>{}:
            nvwa::previewFrontFaceCube(measured,points,.20,kp,K,D,int(im.width),int(im.height),&face200);
          if(bool(a)!=bool(t)){
            base_cube=a;top_cube=t;front_recovery=true;++front_recovered;
          }
        }catch(const cv::Exception&){if(face350=="NOT_ATTEMPTED")face350="CV_EXCEPTION";else face200="CV_EXCEPTION";}
      }
      // A frontal mask can be a much better boundary than an unstable
      // indexed Pose prediction. Do not use synthetic/recovered masks
      // as independent evidence or touch an already valid CAD fit.
      const std::string mask_gate=gate(true);
      if(!base_cube&&!top_cube&&measured.single_face&&hints[si].source=="RAW_MASK"&&
         // .78 rather than .40: a merged row of three or four blocks measures
         // 640-800 mm and used to be excluded from the very path that exists to
         // split it. The far path's own gates still decide.
         size.outline_m<=.78&&size.supported_span_m<=.78&&
         front_mask_attempts<2&&steadyNs()-work_start<21000000LL){
        ++front_mask_attempts;
        try{
          auto quad=nvwa::previewFrontMaskQuad(small_mask,sx,sy,&mask_quad);
          if(quad.empty()&&mask_quad!="MASK_CLIPPED"&&steadyNs()-work_start<20000000LL){
            quad=nvwa::previewRectifiedMaskQuad(measured,small_mask,sx,sy,K,D);
            if(!quad.empty())mask_quad="RECTIFIED_OK";
            else if(material_mask_attempts<2&&steadyNs()-work_start<20000000LL){
              ++material_mask_attempts;
              const auto material_mask=nvwa::previewMaterialSilhouette(small_mask,hsv);
              if(!material_mask.empty()){
                quad=nvwa::previewRectifiedMaskQuad(measured,material_mask,sx,sy,K,D);
                if(!quad.empty())mask_quad="MATERIAL_RECTIFIED_OK";
              }
            }
          }
          if(!quad.empty()){
            auto a=nvwa::previewFrontQuadCube(measured,points,.35,quad,K,D,true,&mask350);
            if(size.rejects_top)mask200="SIZE_VETO";
            auto t=size.rejects_top?std::optional<nvwa::LocalCube>{}:
              nvwa::previewFrontQuadCube(measured,points,.20,quad,K,D,true,&mask200);
            // Refine only the raw frontal silhouette in the original RGB grid.
             // Keep the original certified result if refinement fails.
             if(!a&&!t&&front_rgb_attempts<2&&steadyNs()-work_start<20000000LL){
               ++front_rgb_attempts;
               try{
                 const auto refined=nvwa::previewRefineFrontRgbQuad(color_raw,quad);
                 rgb_quad=refined.empty()?"RGB_REFINE_FAILED":"OK";
                 if(!refined.empty()){
                   auto ra=nvwa::previewFrontQuadCube(measured,points,.35,refined,K,D,true,&rgb350);
                   if(size.rejects_top)rgb200="SIZE_VETO";
                   auto rt=size.rejects_top?std::optional<nvwa::LocalCube>{}:
                     nvwa::previewFrontQuadCube(measured,points,.20,refined,K,D,true,&rgb200);
                   if(bool(ra)!=bool(rt)&&!(a&&t)){
                     const auto& proposed=ra?*ra:*rt;
                     const bool raw_valid=bool(a)!=bool(t);
                     const auto& old=a?a:t;
                     if(!raw_valid||(bool(a)==bool(ra)&&
                         (proposed.center-old->center).norm()<=.015&&
                         proposed.coverage+.02>=old->coverage)){
                       a=ra;t=rt;front_rgb_recovery=true;++front_rgb_recovered;
                     }
                   }
                 }
               }catch(const cv::Exception&){rgb_quad="CV_EXCEPTION";}
             }
             if(bool(a)!=bool(t)){
              base_cube=a;top_cube=t;front_mask_recovery=true;
              ++front_mask_recovered;
            }
          }
        }catch(const cv::Exception&){mask_quad="CV_EXCEPTION";}
      }
      auto w=std::make_shared<RecoveryWork>();
      w->si=si;w->size=size;w->plane_hits=b123_sampling[si].plane_max_hits;
      w->class_id=int(b.class_id);
      std::nth_element(zs.begin(),zs.begin()+zs.size()/2,zs.end());
      w->z=zs[zs.size()/2];
      w->samples=std::move(samples);w->points=std::move(points);
      w->measured=std::move(measured);w->zs=std::move(zs);
      w->full_mask=full_mask;w->small_mask=small_mask;
      w->base_cube=std::move(base_cube);w->top_cube=std::move(top_cube);
      remember_base(w->base_cube);
      const int lx=std::max(0,x0-4),ly=std::max(0,y0-4);
      const int rx=std::min(int(im.width),x1+4),ry=std::min(int(im.height),y1+4);
      w->roi=cv::Rect(lx,ly,rx-lx,ry-ly);
      const bool border_ok=b.x1>=5&&b.y1>=5&&b.x2<=im.width-5&&b.y2<=im.height-5;
      if(!w->base_cube&&!w->top_cube&&far_mask_enabled&&
         (hint.source=="RAW_MASK"||hint.source=="SEG+DEPTH")&&!hint.inferred&&
         size.outline_m<=.78&&size.supported_span_m<=.78&&border_ok){
        w->far_mask.distance_m=w->z;
        if(w->z<1.5)w->far_mask.reason="NEAR_LEGACY";
        else{
          w->far_pending=true;w->far_mask.reason="ELIGIBLE";
          // Keep this mask's own depth samples for the next frames of the
          // session. Stale records are dropped before they could be fused.
          far_cloud_history_.erase(std::remove_if(far_cloud_history_.begin(),
            far_cloud_history_.end(),[&](const nvwa::FarCloudHistoryFrame& h){
              return job.stamp_ns<h.stamp_ns||job.stamp_ns-h.stamp_ns>nvwa::farCloudMaxAgeNs;
            }),far_cloud_history_.end());
          if(job.stamp_ns>0&&far_cloud_history_.size()<256&&(job.zoom_mode!=7||far_cloud_pose.valid)){
            auto history=nvwa::farCloudHistoryFrame(
              w->full_mask,w->roi,int(b.class_id),int(job.sequence),job.stamp_ns,
              [&](int x,int y)->float{
                const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
                if(bytes==2){uint16_t raw;std::memcpy(&raw,ptr,2);return float(raw)*.001f;}
                float v=0.f;std::memcpy(&v,ptr,4);return v;
              });
            history.reference_pose=far_cloud_pose;
            far_cloud_history_.push_back(std::move(history));
          }
        }
      }else w->far_mask.reason=!far_mask_enabled?"DISABLED":
        w->base_cube||w->top_cube?"LEGACY_CAD_AVAILABLE":"NOT_ELIGIBLE";
      if(w->base_cube&&w->top_cube){w->base_cube.reset();w->top_cube.reset();}
      w->metric_rect.z=metric_rect_enabled?w->z:0.;
      w->metric_rect.reason=nvwa::b128MetricSkip(metric_rect_enabled,bool(w->base_cube)||bool(w->top_cube),
        hint.source=="RAW_MASK"&&!hint.inferred,size.outline_m,size.supported_span_m,border_ok,w->metric_rect.z);
      w->metric_pending=w->metric_rect.reason=="ELIGIBLE";
      // Capture per-instance state by value; the shared work object owns
      // the cloud and results until this phase is finalized in original order.
      auto finalize=[&,w,si,sampling,pi,pose_class,recovery,original_material,
          front_recovery,front_mask_recovery,front_rgb_recovery,dual_recovery,
          dual350,dual200,dual_admission,dual_audit350,dual_audit200,dual_scale_candidate,plane_consensus_recovery,
          face350,face200,mask_quad,mask350,mask200,rgb350,rgb200,rgb_quad,
          face_gate,mask_gate](){
      const auto& inst=job.seg_frame.instances[si];
      const auto& b=inst.box;const auto& hint=hints[si];
      const auto& samples=w->samples;const auto& points=w->points;
      const auto& measured=w->measured;auto& zs=w->zs;
      const auto& size=w->size;const auto& full_mask=w->full_mask;
      const auto& small_mask=w->small_mask;
      auto& base_cube=w->base_cube;auto& top_cube=w->top_cube;
      const auto& far_mask=w->far_mask;const auto& metric_rect=w->metric_rect;
      const bool far_mask_recovery=w->far_mask_recovery,metric_rect_preview=w->metric_rect_preview;
      const auto& metric_rect_budget=w->metric_rect_budget;
      int material=original_material;
      auto note=[&](const char* stage,const char* reason){
        auto& a=b123_sampling[si];a.stage=stage;a.reason=reason;a.geom_fail_reason=reason;
      };
      std::optional<nvwa::NearTopRefinement> near_top;
      // Tight local correction, not a recovery or classification path.
      // Existing BASE and invalid / far TOP hypotheses are untouched.
      if(top_cube&&!base_cube&&!size.rejects_top&&!hints[si].inferred&&
         !top_cube->inferred&&top_cube->center.z()>=.25&&top_cube->center.z()<=1.15&&
         size.outline_m<=.26&&size.supported_span_m<=.26&&near_top_attempts<2&&
         fresh(job.stamp_ns)&&steadyNs()-work_start<20000000LL){
        ++near_top_attempts;
        near_top=nvwa::refineNearTopCube(*top_cube,points);
        if(near_top){top_cube=near_top->cube;++near_top_refined;}
      }
      std::optional<nvwa::PreviewJointTop> joint_top;
      if(joint_enabled&&top_cube&&!base_cube&&!size.rejects_top&&
         hints[si].source=="RAW_MASK"&&!hints[si].inferred&&!top_cube->inferred&&
         size.outline_m<=.26&&size.supported_span_m<=.26&&joint_top_attempts<1&&
         fresh(job.stamp_ns)&&steadyNs()-work_start<18000000LL){
        ++joint_top_attempts;
        auto depth_at=[&](int x,int y)->double{
          if(x<0||y<0||x>=int(d.width)||y>=int(d.height))return 0.;
          const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
          if(bytes==2){uint16_t raw;std::memcpy(&raw,ptr,2);return double(raw)*.001;}
          float value;std::memcpy(&value,ptr,4);return double(value);
        };
        try{
          joint_top=nvwa::previewJointTopTranslation(*top_cube,points,color_raw,full_mask,K,D,depth_at);
          if(joint_top&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
            top_cube=joint_top->cube;++joint_top_refined;
          }else joint_top.reset();
        }catch(const cv::Exception&){joint_top.reset();}
      }
      if(si<b123_legacy.size()&&hint.source=="RAW_MASK"&&!hint.inferred&&(base_cube||top_cube)){
        const auto& q=base_cube?*base_cube:*top_cube;
        auto& a=b123_legacy[si];
        if(!q.inferred&&q.center.allFinite()){
          a.pre_ordered_mm=cv::Vec3d(q.center.x()*1000.,q.center.y()*1000.,q.center.z()*1000.);
          a.pre_ordered_source=joint_top?"JOINT_TOP":near_top?"NEAR_TOP":front_recovery?"POSE_FRONT":
            front_rgb_recovery?"RGB_FRONT":far_mask_recovery?"FAR_MASK_DEPTH":front_mask_recovery?"MASK_FRONT":dual_recovery?"DUAL_FACE":"DEPTH_FIT";
        }
      }
      std::optional<nvwa::OrderedCadRefinement> ordered_fit;
      nvwa::OrderedCadAudit ordered_audit;
      std::string ordered_gate="NO_CURRENT_CAD";
      // Preserve the first two existing slots. A three-model frame with
      // a measured TOP otherwise starved by the two base candidates may
      // use one additional ordered refinement before the SAME deadlines.
      // The existing independent RGB-D acceptance rules are unchanged.
      const bool ordered_top=bool(top_cube)&&!base_cube;
      const bool ordered_extra=observation_mode_=="r9_three_models"&&ordered_top&&
        ordered_top_attempts==0&&ordered_attempts==2;
      if(base_cube||top_cube){
        const auto& seed=base_cube?*base_cube:*top_cube;
        if(metric_rect_preview)ordered_gate="NON_INDEPENDENT_MASK";
        else if(pi<0||!job.pose_ok||size_t(pi)>=job.pose_boxes.size())ordered_gate="NO_ASSOCIATED_POSE";
        else if(hints[si].inferred||hints[si].source!="RAW_MASK")ordered_gate="NON_INDEPENDENT_MASK";
        else if((seed.edge<.25)!=(pose_class==2))ordered_gate="CLASS_MISMATCH";
        else if(ordered_attempts>=2&&!ordered_extra)ordered_gate="ATTEMPT_BUDGET";
        else if(!fresh(job.stamp_ns)||steadyNs()-work_start>=18000000LL)ordered_gate="TIME_BUDGET";
        else {
          ++ordered_attempts;
          if(ordered_top)++ordered_top_attempts;
          if(ordered_extra)++ordered_top_extra_attempts;
          ordered_gate="REJECTED";
          try{
            ordered_fit=nvwa::refineOrderedCad(seed,job.pose_boxes[size_t(pi)],points,K,D,int(im.width),int(im.height),&ordered_audit);
            if(ordered_fit&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
              if(base_cube)base_cube=ordered_fit->cube;else top_cube=ordered_fit->cube;
              ++ordered_refined;if(ordered_top)++ordered_top_refined;
              ordered_gate="ACCEPTED";
            }else{
              if(ordered_fit)ordered_gate="RESULT_EXPIRED";
              ordered_fit.reset();
            }
          }catch(const cv::Exception&){ordered_fit.reset();ordered_gate="CV_EXCEPTION";}
        }
      }
      // Let the original measurement/recovery/refinement paths finish
      // first. A new R1 hypothesis cannot displace a measured cube or
      // enter ordered PnP/refinement. Use only as the last display fallback.
      bool far_face=false;
      if(job.zoom_mode==7&&!base_cube&&!top_cube&&hint.source=="RAW_MASK"&&!hint.inferred&&
         size.rejects_top&&size.outline_m<=.40&&size.supported_span_m<=.40&&
         (original_material==0||original_material==1)&&w->z>=2.&&w->z<=3.5&&
         b.x1>=5&&b.y1>=5&&b.x2<=im.width-5&&b.y2<=im.height-5&&
         steadyNs()-work_start<21000000LL&&fresh(job.stamp_ns)){
        auto fit=nvwa::b131::farFace(measured,points,gravity_up);
        if(fit&&steadyNs()-work_start<24000000LL&&fresh(job.stamp_ns)){
          base_cube=fit;far_face=true;
        }
      }
      bool dual_scale_preview=false;
      if(dual_scale_candidate&&!base_cube&&!top_cube&&
         fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
        if(dual_scale_candidate->edge<.25)top_cube=dual_scale_candidate;
        else base_cube=dual_scale_candidate;
        dual_scale_preview=true;++dual_scale_drawn;
      }
      auto cube=base_cube?base_cube:top_cube;
      // B129 temporal stabiliser. Identity is decided before the display
      // decision. A frame without geometry coasts on the object's own last
      // accepted cube instead of dropping the block and renaming it next
      // frame. A coasted cube is always inferred and never measured.
      nvwa::TrackState track_state;
      bool track_valid=false;
      if(b129_track_on_){
        nvwa::TrackObservation obs;
        obs.class_id=b.class_id;
        obs.score=b.score;
        obs.x1=b.x1;obs.y1=b.y1;obs.x2=b.x2;obs.y2=b.y2;
        if(cube){obs.has_cube=true;obs.cube=*cube;obs.center=cube->center;obs.edge=cube->edge;}
        if(cube){
          track_state=b129_tracker_.observe(job.stamp_ns,obs);
          track_valid=true;
          if(track_state.is_new)++b129_track_new_;
        }else if(coast_enabled&&b129_tracker_.coast(job.stamp_ns,obs,track_state,assoc_v3)){
          auto held=track_state.cube;
          held.inferred=true;
          held.size_status=nvwa::CadSizeStatus::NOT_MEASURED;
          if(held.edge<.25)top_cube=held;else base_cube=held;
          cube=held;
          track_valid=true;++b129_track_coasted_;
          if(si<b123_sampling.size()){b123_sampling[si].coast_applied=true;++b129_coast_marked_;}
          else ++b129_coast_outrange_;
        }
        if(track_valid){
          if(track_state.confirmed)++b129_track_confirmed_;
          auto& tr=b123_sampling[si];
          tr.track_id=track_state.id;
          tr.track_hits=track_state.hits;
          tr.track_misses=track_state.misses;
          tr.track_class=track_state.class_id;
          tr.track_state=track_state.coasted?"COAST":track_state.is_new?"NEW":"ACTIVE";
        }
      }
      if(track_valid&&!cube)++b129_coast_lost_;
      note("CAD",cube?"CAD_AVAILABLE":"NO_CAD");
      {
        auto& a=b123_sampling[si];a.cad_available=bool(cube);
        a.far_reason=far_mask.reason;a.far_mask_points=far_mask.mask_cloud_points;
        a.far_plane_hits=far_mask.plane_hits;a.far_plane_hits_available=far_mask.plane_hits_available;
        if(cube)a.geom_fail_reason="OK";
        else if(far_mask.reason=="NOT_DOMINANT")a.geom_fail_reason="NOT_DOMINANT";
        else if(far_mask.reason=="PLANE_RMS")a.geom_fail_reason="PLANE_RMS";
        else if(far_mask.reason=="BUDGET"||far_mask.reason=="RESULT_EXPIRED")a.geom_fail_reason="BUDGET";
        else if(far_mask.reason=="AMBIGUOUS_SIZE")a.geom_fail_reason="AMBIGUOUS_SIZE";
        else if(far_mask.reason=="MASK_CLIPPED")a.geom_fail_reason="CLIPPED";
        else if(far_mask.reason=="MASK_QUAD_FAIL"||far_mask.reason=="MASK_AREA"||
                far_mask.reason=="MASK_IOU"||far_mask.reason=="MASK_CONCAVITY"||
                far_mask.reason=="MASK_EMPTY")a.geom_fail_reason="NO_QUAD";
        // NO_CAD is honest for the legacy paths with no unique terminal
        // predicate; detailed per-path rejection fields are retained below.
        else if(size.outline_m>.40||size.supported_span_m>.40)a.geom_fail_reason="SIZE_VETO";
        else if(far_mask.reason=="NOT_ELIGIBLE"&&
                (b.x1<5||b.y1<5||b.x2>im.width-5||b.y2>im.height-5))a.geom_fail_reason="CLIPPED";
        // A unique geometric predicate is more useful than NO_CAD. These are the
        // shared support and size gates that also decide near-range acceptance.
        else if(far_mask.reason=="PLANE_SUPPORT_LOW"||far_mask.reason=="MASK_DOMINANCE"||
                far_mask.reason=="CLOUD_COVERAGE"||far_mask.reason=="SIDE_SUPPORT"||
                far_mask.reason=="INTERIOR_SUPPORT"||far_mask.reason=="CORNER_SUPPORT"||
                far_mask.reason=="EDGE_LENGTH"||far_mask.reason=="ORTHO"||
                far_mask.reason=="RAY_GRAZING"||far_mask.reason=="NO_VERIFIED_SQUARE"||
                far_mask.reason=="NO_PLANE")a.geom_fail_reason=far_mask.reason;
      }
      // Snapshot the current original raw-mask evidence only, with no
      // changes to the legacy estimate or any subsequent decision.
      if(si<b123_legacy.size()&&hint.source=="RAW_MASK"&&!hint.inferred){
        auto& audit=b123_legacy[si];
        for(const auto& p:measured.planes)if(p.normal.allFinite()&&p.inliers.size()>audit.plane_inliers){
          audit.plane=cv::Vec3d(p.normal.x(),p.normal.y(),p.normal.z());
          audit.plane_inliers=p.inliers.size();
        }
        if(cube&&!cube->inferred&&cube->center.allFinite()){
          audit.center_mm=cv::Vec3d(cube->center.x()*1000.,cube->center.y()*1000.,cube->center.z()*1000.);
          audit.legacy_edge_mm=cube->edge<.25?200.:350.;
          audit.legacy_pose_index=pi;
          audit.source=ordered_fit?"ORDERED_KEYPOINT_REFINED":joint_top?"JOINT_TOP":
            near_top?"NEAR_TOP":front_recovery?"POSE_FRONT":front_rgb_recovery?"RGB_FRONT":
            far_mask_recovery?"FAR_MASK_DEPTH":front_mask_recovery?"MASK_FRONT":dual_recovery?"DUAL_FACE":"DEPTH_FIT";
          // Conservative even if a different association supplied the points.
          audit.used_pose_front=front_recovery;audit.used_ordered=bool(ordered_fit);
          audit.dependency=ordered_fit||front_recovery?"SHARED_OR_POSSIBLY_SHARED":
            "NO_KEYPOINT_REFINEMENT";
        }
      }
      const bool inferred=hints[si].inferred||(cube&&cube->inferred);
      std::optional<nvwa::DisplayCubeEstimate> display_cube;
      if(display_kf&&reference_motion_valid&&cube&&!inferred&&!track_state.coasted){
        Eigen::Matrix3d reference_rotation=Eigen::Matrix3d::Identity();
        Eigen::Vector3d reference_translation=Eigen::Vector3d::Zero();
        if(world){
          for(int i=0;i<3;++i)for(int j=0;j<3;++j)
            reference_rotation(i,j)=track_pose.rotation[size_t(3*i+j)];
          reference_translation=Eigen::Vector3d(track_pose.translation[0],
            track_pose.translation[1],track_pose.translation[2]);
        }
        const auto to_reference=[&](const Eigen::Vector3d& point){
          return world?reference_rotation*point+reference_translation:point;
        };
        const auto from_reference=[&](const Eigen::Vector3d& point){
          return world?reference_rotation.transpose()*(point-reference_translation):point;
        };
        auto filter_cube=*cube;
        if(world){
          filter_cube.center=to_reference(filter_cube.center);
          filter_cube.axes=reference_rotation*filter_cube.axes;
        }
        std::vector<nvwa::DisplayObservedCorner> observed;
        for(const auto& point:measured.corners)observed.push_back({to_reference(point),3});
        for(const auto& point:measured.edge_corners)observed.push_back({to_reference(point),2});
        for(const auto& face:measured.outlines)for(size_t k=0;k<4;++k)
          if(face.corner_supported[k])observed.push_back({to_reference(face.corners[k]),1});
        const uint64_t display_id=si<display_tracks.size()?display_tracks[si].id:0;
        const bool track_budget=rigid_depth_track_&&steadyNs()-work_start<22000000LL;
        nvwa::DisplayCubeEstimate estimate;
        if(track_budget){
          std::vector<Eigen::Vector3d> reference_points;reference_points.reserve(points.size());
          for(const auto& point:points)reference_points.push_back(to_reference(point));
          estimate=geometry_display_kalman_.update(display_id,filter_cube,observed,reference_points);
        }else estimate=geometry_display_kalman_.update(display_id,filter_cube,observed);
        // Filter stationary geometry in odom, then express the result back in
        // the current optical frame before projection. Raw evidence is untouched.
        if(world){
          estimate.raw.center=from_reference(estimate.raw.center);
          estimate.raw.axes=reference_rotation.transpose()*estimate.raw.axes;
          estimate.shown.center=from_reference(estimate.shown.center);
          estimate.shown.axes=reference_rotation.transpose()*estimate.shown.axes;
          for(size_t i=0;i<8;++i)if(estimate.supported[i]){
            estimate.anchors[i]=from_reference(estimate.anchors[i]);
            estimate.corrections[i]=reference_rotation.transpose()*estimate.corrections[i];
          }
        }
        display_cube=std::move(estimate);
        if(display_cube->depth_tracked)++rigid_depth_tracks;
        if(display_cube->pose_rejected)++rigid_pose_rejected;
        if(display_cube->filtered)++display_filtered_cubes;
      }
      // Only the render projection is transformed; project() remains the
      // current raw measurement for every PnP / color / size test.
      // A historical pose hold is not a rejection of the current measured
      // CAD. On hold draw current raw geometry, keeping the action veto.
      const bool use_display_pose=display_cube&&!display_cube->pose_rejected;
      const auto drawProject=[&](const Eigen::Vector3d& pt,bool inside=true){
        return project(use_display_pose?display_cube->map(pt):pt,inside);
      };
      const auto drawMeasuredProject=[&](const Eigen::Vector3d& pt){
        return project(use_display_pose?display_cube->mapMeasured(pt):pt);
      };
      const auto display_box=si<display_tracks.size()&&display_tracks[si].id?
        display_tracks[si].sample.box:std::array<double,4>{{b.x1,b.y1,b.x2,b.y2}};
      // A coast cube is in the OLD optical frame, not the current camera
      // frame. Without an odometry transform it cannot follow camera motion.
      // Keep existing association/hold bookkeeping, but never draw that stale
      // 3-D wire. Draw only the current independently observed mask outline.
      const char* fresh_wire_env=std::getenv("B130_FRESH_WIRE");
      const bool fresh_wire=!fresh_wire_env||std::string(fresh_wire_env)!="0";
      const bool suppress_coast_wire=(job.zoom_mode==7||fresh_wire)&&track_state.coasted;
      const bool filtered_wire=stable_wire&&use_display_pose&&display_cube->filtered&&!suppress_coast_wire;
      const bool raw_wire=fresh_wire&&!filtered_wire;
      if(filtered_wire)++filtered_wires;
      if(suppress_coast_wire&&hint.source=="RAW_MASK"&&!hint.inferred&&!small_mask.empty()){
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(small_mask.clone(),contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
        const cv::Scalar col=b.class_id==0?cv::Scalar(65,65,255):
          b.class_id==1?cv::Scalar(255,255,0):cv::Scalar(180,180,180);
        for(const auto& contour:contours){
          if(cv::contourArea(contour)<20.)continue;
          for(size_t i=0;i<contour.size();++i){
            const auto a=contour[i],b=contour[(i+1)%contour.size()];
            const double len=cv::norm(b-a);if(len<1.)continue;
            for(double u=0;u<len;u+=9.)cv::line(display,a+(b-a)*(u/len),a+(b-a)*(std::min(u+4.,len)/len),col,1,cv::LINE_AA);
          }
        }
      }
      // Draw CAD-model edges only on camera-facing faces. Dotted = nominal
      // hypothesis, never an observed edge; clip segments at the image border.
      if(cube&&!suppress_coast_wire){
        const auto vs=cube->vertices();
        const int faces[6][4]={{0,1,2,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
        const cv::Scalar cad(110,215,255);
        for(const auto& f:faces){
          const Eigen::Vector3d fc=(vs[f[0]]+vs[f[1]]+vs[f[2]]+vs[f[3]])*.25;
          if((fc-cube->center).dot(fc)>=0.)continue;
          for(int k=0;k<4;++k){
            auto a=raw_wire?project(vs[f[k]],false):drawProject(vs[f[k]],false);
            auto b=raw_wire?project(vs[f[(k+1)%4]],false):drawProject(vs[f[(k+1)%4]],false);
            if(!a||!b||!cv::clipLine(display.size(),*a,*b))continue;
            const double len=cv::norm(*b-*a);
            if(len<1.)continue;
            for(double u=0;u<len;u+=9.)
              cv::line(display,*a+(*b-*a)*(u/len),*a+(*b-*a)*(std::min(u+4.,len)/len),cad,1,cv::LINE_AA);
          }
        }
      }
      const auto physicalCorner=[&](const Eigen::Vector3d& pt){
        if(!cube)return false;
        for(const auto& v:cube->vertices())if((pt-v).norm()<=.025)return true;
        return false;
      };
      std::vector<cv::Point2d> geom_pixels;
      std::vector<double> geom_quality;
      std::vector<Eigen::Vector3d> geom_points;
      auto collect=[&](const Eigen::Vector3d& pt,double quality){
        if(!physicalCorner(pt)||inferred)return;
        auto q=project(pt);
        if(!q||q->x<3||q->y<3||q->x>=display.cols-3||q->y>=display.rows-3)return;
        const cv::Point2d v(q->x/sx,q->y/sy);
        // Prefer true intersections (added first); collapse nearby boundary
        // estimates to prevent duplicate correspondences at shared corners.
        if(std::none_of(geom_pixels.begin(),geom_pixels.end(),
          [&](const auto& old){return cv::norm(old-v)<8.;})){
          geom_pixels.push_back(v);geom_quality.push_back(quality);geom_points.push_back(pt);
        }
      };
      for(const auto& pt:measured.corners)collect(pt,1.);
      for(const auto& pt:measured.edge_corners)collect(pt,.8);
      for(const auto& face:measured.outlines)for(size_t i=0;i<4;++i)
        if(face.corner_supported[i])collect(face.corners[i],.55);
      rejected[si]=size.rejects_top;
      const cv::Scalar outline_color(255,80,255);
      // Draw supported plane-boundary estimates separately from actual
      // two-/three-plane intersections. Suppress image-border corner claims.
      // These are diagnostic: a plane boundary estimate is not a measured
      // edge and does not require the instance to produce a CAD at all, so
      // they were drawn over irregular surfaces that were never accepted as
      // blocks. Off by default; B54_SHOW_PLANE_OUTLINES=1 restores them.
      static const bool show_plane_outlines=[]{const char* e=std::getenv("B54_SHOW_PLANE_OUTLINES");
        return !e||std::string(e)!="0";}();
      // Overlay corners are smoothed in image space only. Geometry is never
      // filtered, and a large step is followed immediately so the overlay
      // still tracks a moving camera.
      static const bool stabilise_outlines=[]{const char* e=std::getenv("B129_OUTLINE_STABLE");
        return !e||std::string(e)!="0";}();
      const char* raw_outline_env=std::getenv("B130_RAW_PLANE_OUTLINES");
      const bool raw_outline=raw_outline_env&&std::string(raw_outline_env)=="1";
      const bool current_plane_outline=job.zoom_mode!=7||raw_outline||(cube&&!inferred);
      if(show_plane_outlines&&current_plane_outline)for(const auto& face:measured.outlines){
        // Never filter multiple faces through shared (seg, endpoint) slots.
        // A merged 700mm plane is not a single-block boundary; retain it
        // only in explicit raw-plane debug mode. Actual white measured
        // intersection edges and current CAD wires are unaffected.
        if(v6&&!raw_outline){
          double longest=0.;
          for(size_t i=0;i<4;++i)longest=std::max(longest,(face.corners[i]-face.corners[(i+1)%4]).norm());
          if(longest>.40)continue;
        }
        std::array<std::optional<cv::Point>,4> raw_uv;
        if(v6&&stable_wire&&stabilise_outlines&&!raw_outline){
          auto corners3d=face.corners;
          // A single rigid transform for the whole face. Never apply
          // independent Kalman corrections to its four vertices.
          if(filtered_wire)for(auto& pt:corners3d)pt=display_cube->map(pt);
          const uint64_t id=si<display_tracks.size()?display_tracks[si].id:0;
          const auto shown=face_preview_.update(b.class_id,id,corners3d);
          for(size_t i=0;i<4;++i)raw_uv[i]=project(shown[i]);
        }else if(v6)for(size_t i=0;i<4;++i)raw_uv[i]=filtered_wire&&!raw_outline?
          drawMeasuredProject(face.corners[i]):project(face.corners[i]);
        for(size_t i=0;i<4;++i){
          if(v6){
            if(!raw_uv[i]||!raw_uv[(i+1)%4]||!face.side_supported[i])continue;
            cv::line(display,*raw_uv[i],*raw_uv[(i+1)%4],outline_color,1,cv::LINE_AA);
            ++outline_edges;continue;
          }
          const auto edge=use_display_pose?display_cube->mapEdge(face.corners[i],face.corners[(i+1)%4]):std::make_pair(face.corners[i],face.corners[(i+1)%4]);
          auto a=project(edge.first),z=project(edge.second);
          if(!a||!z||!face.side_supported[i])continue;
          if(stabilise_outlines){
            *a=b129_outline_filter_.filter(si,int(i),*a);
            *z=b129_outline_filter_.filter(si,int(i)+4,*z);
          }
          cv::line(display,*a,*z,outline_color,1,cv::LINE_AA);
          ++outline_edges;
        }
        for(size_t i=0;i<4;++i)if(face.corner_supported[i]&&physicalCorner(face.corners[i])&&!inferred){
          auto q=v6?raw_uv[i]:drawMeasuredProject(face.corners[i]);
          if(!q||q->x<3||q->y<3||q->x>=display.cols-3||q->y>=display.rows-3)continue;
          // Restore prominent corner markers without thickening any text.
          cv::drawMarker(display,*q,black,cv::MARKER_CROSS,12,4,cv::LINE_AA);
          cv::drawMarker(display,*q,outline_color,cv::MARKER_CROSS,10,2,cv::LINE_AA);
          ++outline_corners;
        }
      }
      max_length=std::max(max_length,measured.longest_m);
      bool top=b.class_id==2;
      if(job.pose_ok)for(size_t pi=0;pi<job.pose_boxes.size();++pi){
        const auto& p=job.pose_boxes[pi];
        if(pi<merged_pose.size()&&merged_pose[pi])continue;
        if(p.class_id==2&&association[pi]==int(si))top=true;
      }
      // Positive top-size evidence requires two supported opposite edges
      // in each dimension; a short occluded seam alone cannot prove 200 mm.
      double top_quality=0.;
      for(const auto& f:measured.outlines){
        if(!std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool v){return v;}))continue;
        bool near=true;for(size_t k=0;k<4;++k){
          const double len=(f.corners[(k+1)%4]-f.corners[k]).norm();
          near=near&&std::isfinite(len)&&len>=.165&&len<=.235;
        }
        if(near)top_quality=std::max(top_quality,
          std::all_of(f.corner_supported.begin(),f.corner_supported.end(),[](bool v){return v;})?1.:.80);
      }
      const bool oversized=size.supported_span_m>.40||size.outline_m>.40;
      const bool veto_top=size.rejects_top||oversized||base_cube.has_value();
      if(top_cube&&!veto_top)top_quality=std::max(top_quality,top_cube->coverage);
      if(veto_top){top_quality=0.;rejected[si]=true;}
      // Current depth-supported samples only; erode the downscaled instance
      // rim to avoid borrowing color from adjacent red/blue blocks.
      nvwa::PreviewColorCount local_color;
      std::vector<nvwa::ColoredDepthPoint> colored;colored.reserve(samples.size());
      for(const auto& q:samples){
        const int x=int(std::lround(q.pixel.x*sx)),y=int(std::lround(q.pixel.y*sy));
        if(x<=0||y<=0||x>=hsv.cols-1||y>=hsv.rows-1||
           !small_mask.at<uint8_t>(y,x)||!small_mask.at<uint8_t>(y,x-1)||
           !small_mask.at<uint8_t>(y,x+1)||!small_mask.at<uint8_t>(y-1,x)||
           !small_mask.at<uint8_t>(y+1,x))continue;
        const auto h=hsv.at<cv::Vec3b>(y,x),v=color_clean.at<cv::Vec3b>(y,x);
        const int color=nvwa::previewPhysicalColor(h[0],h[1],h[2],v[0],v[1],v[2],true);
        local_color.add(color);colored.push_back({q.point,color});
      }
      const int pure_front_color=gravity_valid&&split_assumed_&&top_cube&&!veto_top&&!inferred&&top_quality>=.78&&
        (hints[si].source=="RAW_MASK"||hints[si].source=="POSE_TOP_RGBD_RECOVERY")?nvwa::previewPureFrontColor(*top_cube,colored,gravity_up):-1;
      const bool metric_top=top_cube&&!veto_top&&!inferred&&top_quality>=.78&&
        (hints[si].source=="RAW_MASK"||hints[si].source=="MERGED_COLOR_HALVES"||recovery||front_recovery||front_mask_recovery);
      const int local_pure=local_color.pure();
      // Dark pure color can resolve an already physically supported BASE;
      // it can never prove a TOP or promote a network-only detection.
      if(material<0&&local_pure>=0&&!oversized&&
         (base_cube||nvwa::baseSpanQuality(size.supported_span_m,size.outline_m,
           measured.plane_count,size.rejects_top,local_pure)>0.))material=local_pure;
      // Glare/shadow pixels remain UNKNOWN rather than votes against blue/red.
      // Require matching network evidence plus independent BASE dimensions.
      bool chromatic_base=false;
      const int chromatic=nvwa::previewChromaticBase(local_color);
      if(material<0&&chromatic>=0&&!oversized&&!inferred&&hints[si].source=="RAW_MASK"&&
         pose_class==chromatic&&b.class_id==chromatic&&
         (base_cube||nvwa::baseSpanQuality(size.supported_span_m,size.outline_m,
           measured.plane_count,size.rejects_top,chromatic)>0.)){
        material=chromatic;chromatic_base=true;
      }
      Status evidence;evidence.name="b53/instance/"+std::to_string(si);
      evidence.hardware_id=im.header.frame_id;evidence.level=Status::OK;
      evidence.message="GEOMETRY_CANDIDATE";
      addGeometryAuditFields(evidence,b123_sampling[si]);
      add(evidence,"b130_coast_wire_suppressed",suppress_coast_wire?"true":"false");
      add(evidence,"seg_class",std::to_string(b.class_id));
      add(evidence,"pose_class",std::to_string(pose_class));
      add(evidence,"source",recovery?(pi>=0?"POSE+RGBD":"RGBD_ONLY"):(pi>=0?"POSE+SEG+DEPTH":"SEG+DEPTH"));
      add(evidence,"bbox",cv::format("%.0f,%.0f,%.0f,%.0f",b.x1,b.y1,b.x2,b.y2));
      add(evidence,"longest_mm",cv::format("%.0f",measured.longest_m*1000.));
      add(evidence,"planes",std::to_string(measured.plane_count));
      const size_t supported_faces=!measured.corners.empty()&&measured.edges.size()>=2?3:
        !measured.edges.empty()?2:(cube||measured.single_face||!measured.outlines.empty()?1:0);
      add(evidence,"supported_faces",std::to_string(supported_faces));
      add(evidence,"outline_mm",cv::format("%.0f",size.outline_m*1000.));
      add(evidence,"supported_span_mm",cv::format("%.0f",size.supported_span_m*1000.));
      add(evidence,"size_reject_reason",oversized?"OVERSIZE_REGION":size.reason);
      add(evidence,"size_audit_base_fit",base_cube?(base_cube->inferred?"INFERRED":"MEASURED"):"NONE");
      add(evidence,"size_audit_top_fit",top_cube?(top_cube->inferred?"INFERRED":"MEASURED"):"NONE");
      add(evidence,"size_audit_top_veto",veto_top?"true":"false");
      add(evidence,"size_audit_top_requested",top?"true":"false");
      // A partial fit is diagnostic only. Never use it as a cube, pose or
      // orientation source. A supported oversize span remains a hard veto.
      if(job.zoom_mode==7&&top){
        const char* state=veto_top?"SIZE_CONFLICT":top_cube&&!inferred&&!track_state.coasted?"FULL_FIT":"INSUFFICIENT";
        if(!veto_top&&!cube&&!top_cube&&gravity_valid&&hint.source=="RAW_MASK"&&
           !hint.inferred&&b.class_id==2&&b.y1>=5&&size.outline_m<=.26&&
           size.supported_span_m<=.26&&job.partial_top_hints.size()<2&&
           fresh(job.stamp_ns)&&steadyNs()-work_start<21000000LL){
          const auto part=nvwa::fitLocalCube(measured,points,nvwa::v3_material::top_edge,true,gravity_up);
          if(part&&part->inferred&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
            job.partial_top_hints.push_back(b);
            state="PARTIAL_ONLY";
          }
        }
        add(evidence,"b131_top_state",state);
      }
      add(evidence,"size_audit_clipped",b.x1<5||b.y1<5||b.x2>im.width-5||b.y2>im.height-5?"true":"false");
      add(evidence,"size_audit_mask_source",hint.source);
      add(evidence,"size_audit_span_rejects_top",size.rejects_top?"true":"false");
      // Count sampled depth pixels, not estimated full visible face area.
      // Plane inliers index the very same samples used to construct points.
      for(size_t j=0;j<measured.planes.size();++j){
        const auto& plane=measured.planes[j];
        int minx=int(im.width),miny=int(im.height),maxx=-1,maxy=-1;
        size_t count=0;
        for(size_t k:plane.inliers)if(k<samples.size()){
          const auto& px=samples[k].pixel;
          minx=std::min(minx,px.x);miny=std::min(miny,px.y);
          maxx=std::max(maxx,px.x);maxy=std::max(maxy,px.y);++count;
        }
        const bool border=count&&(minx<5||miny<5||maxx>=int(im.width)-5||maxy>=int(im.height)-5);
        add(evidence,"size_audit_plane_"+std::to_string(j),cv::format(
          "sampled_pixels=%zu sample_bbox=%d,%d,%d,%d near_image_border=%d rmse_mm=%.3f abs_normal_z=%.4f",
          count,minx,miny,maxx,maxy,int(border),1000.*plane.rmse,std::abs(plane.normal.z())));
      }
      // Observed geometric extents are distinct from the nominal CAD edge.
      // All candidates (including rejected ones) retain actual support masks.
      for(size_t j=0;j<measured.outlines.size();++j){
        const auto& face=measured.outlines[j];
        std::string sides,corners;
        std::array<double,4> lengths{};
        for(size_t a=0;a<4;++a){
          sides+=face.side_supported[a]?'1':'0';corners+=face.corner_supported[a]?'1':'0';
          lengths[a]=1000.*(face.corners[(a+1)%4]-face.corners[a]).norm();
        }
        std::string tails,projected;
        for(size_t a=0;a<4;++a){
          tails+=face.recovered_tail[a]?'1':'0';
          const auto uv=projectFull(face.corners[a],false);
          projected+=!uv?'?':(uv->x>=0&&uv->x<im.width&&uv->y>=0&&uv->y<im.height?'1':'0');
        }
        add(evidence,"size_audit_face_"+std::to_string(j),cv::format(
          "plane=%zu edges_mm=%.3f,%.3f,%.3f,%.3f untrimmed_mm=%.3f,%.3f sides=%s corners=%s quantile_mm=%.3f,%.3f recovered_tails=%s projected_inside=%s",
          face.plane_index,lengths[0],lengths[1],lengths[2],lengths[3],
          1000.*face.untrimmed_width_m,1000.*face.untrimmed_height_m,sides.c_str(),corners.c_str(),
          1000.*face.quantile_width_m,1000.*face.quantile_height_m,tails.c_str(),projected.c_str()));
        // Nominal is a network-class grouping label, NOT measured truth.
        const std::string nominal=b.class_id==2?"200":(b.class_id==0||b.class_id==1)?"350":"unknown";
        const auto suffix=nominal+"_"+std::to_string(j);
        add(evidence,"size_audit_face_untrimmed_mm_nominal"+suffix,cv::format("%.3f,%.3f",
          1000.*face.untrimmed_width_m,1000.*face.untrimmed_height_m));
        add(evidence,"size_audit_face_trimmed_mm_nominal"+suffix,cv::format("%.3f,%.3f",lengths[0],lengths[1]));
        if(jitter_audit_enabled_&&hint.source=="RAW_MASK"&&!inferred&&face.plane_index<measured.planes.size()){
          const auto& plane=measured.planes[face.plane_index];
          const bool unclipped=b.x1>=5&&b.y1>=5&&b.x2<=im.width-5&&b.y2<=im.height-5;
          border_requests.push_back({task.status.size(),si,j,face.raw_extent_corners,plane.normal,plane.offset,
            unclipped&&sides=="1111"&&corners=="1111"&&projected=="1111",{}});
          auto& request=border_requests.back();request.inliers.reserve(plane.inliers.size());
          for(size_t k:plane.inliers)if(k<points.size())request.inliers.push_back(points[k]);
        }
      }
      for(size_t j=0;j<measured.edges.size();++j){
        add(evidence,"size_audit_seam_mm_"+std::to_string(j),cv::format("%.3f",1000.*measured.edges[j].length()));
        if(stable_wire)if(auto length=nvwa::b131::boundaryLength(measured,measured.edges[j]))
          add(evidence,"b131_boundary_estimate_mm_"+std::to_string(j),cv::format("%.3f",1000.*(*length)));
      }
      add(evidence,"b132_plane_consensus_recovered",plane_consensus_recovery?"true":"false");
      add(evidence,"physical_source",plane_consensus_recovery?"RAW_MASK_DEPTH_CONSENSUS":far_face?"B131_FAR_FACE":dual_scale_preview?"B129_DUAL_SCALE_PREVIEW":metric_rect_preview?"B128_METRIC_RECT_PREVIEW":far_mask_recovery?"FAR_MASK_DEPTH":dual_recovery?"DUAL_FACE_DEPTH":front_mask_recovery?"FRONT_MASK_DEPTH":front_recovery?"FRONT_RGBD_FACE":hints[si].source);
      add(evidence,"far_mask_recovery",far_mask_recovery?"true":"false");
      add(evidence,"b128_metric_rect_mode",metric_rect_mode);
      add(evidence,"b128_metric_rect_reason",metric_rect.reason);
      add(evidence,"b128_metric_rect_preview",metric_rect_preview?"true":"false");
      add(evidence,"b128_metric_rect_z",std::to_string(metric_rect.z));
      add(evidence,"b128_metric_rect_wh_mm",cv::format("%.1f,%.1f",metric_rect.width*1000.,metric_rect.height*1000.));
      add(evidence,"b128_metric_rect_support",cv::format("%d,%d,%d,%d,%d",
        metric_rect.sides,metric_rect.corners,metric_rect.interior,
        metric_rect.ground_side,metric_rect.side_mask));
      add(evidence,"b128_metric_rect_plane_fraction",std::to_string(metric_rect.plane_fraction));
      add(evidence,"b128_metric_rect_selected_plane_fraction",std::to_string(metric_rect.selected_plane_fraction));
      add(evidence,"b128_metric_rect_selected_plane",std::to_string(metric_rect.selected_plane));
      add(evidence,"b128_metric_rect_plane_rms_m",std::to_string(metric_rect.plane_rms));
      add(evidence,"b128_metric_rect_plane_tests",std::to_string(metric_rect.plane_tests));
      add(evidence,"b128_metric_rect_budget",metric_rect_budget);
      add(evidence,"recovery_candidate_index",std::to_string(si));
      add(evidence,"recovery_quota_band",nvwa::b129RecoveryBand(w->z));
      add(evidence,"recovery_reserved",w->reserved?"true":"false");
      add(evidence,"recovery_reserved_attempted",w->reserved_attempted?"true":"false");
      add(evidence,"recovery_attempt_order",w->attempt_order);
      add(evidence,"recovery_candidate_attempted",w->attempt_order.empty()?"false":"true");
      add(evidence,"recovery_far_budget",w->far_budget);
      add(evidence,"b128_metric_rect_cloud_coverage",std::to_string(metric_rect.cloud_coverage));
      add(evidence,"b128_metric_rect_plane_cover",std::to_string(metric_rect.plane_cover));
      add(evidence,"b128_metric_rect_foreign",std::to_string(metric_rect.foreign_fraction));
      add(evidence,"b128_metric_rect_surface_coverage",std::to_string(metric_rect.surface_coverage));
      add(evidence,"b128_metric_rect_top_veto_input",size.rejects_top?"true":"false");
      add(evidence,"b128_metric_rect_mask_iou",std::to_string(metric_rect.mask_iou));
      add(evidence,"b128_metric_rect_mask_coverage",std::to_string(metric_rect.mask_coverage));
      if(surface_audit_enabled){
        const auto audit_start=steadyNs();
        const auto audit=nvwa::b129SurfaceAudit(measured,points,metric_rect);
        auto scalar=[](double v){return std::isfinite(v)?cv::format("%.6f",v):std::string("--");};
        auto list=[&](const auto& values,size_t count){
          std::string result;
          for(size_t k=0;k<count;++k){if(k)result+=",";result+=scalar(values[k]);}
          return result;
        };
        const auto ratio=[](size_t a,size_t b){
          return b?double(a)/b:std::numeric_limits<double>::quiet_NaN();
        };
        std::array<double,3> shares{},foreign_ratios{};
        for(size_t k=0;k<3;++k){
          shares[k]=k<audit.n?ratio(audit.counts[k],audit.total):std::numeric_limits<double>::quiet_NaN();
          foreign_ratios[k]=audit.volume_available&&k<audit.n?ratio(audit.foreign[k],audit.counts[k]):
            std::numeric_limits<double>::quiet_NaN();
          add(evidence,"surface_share_"+std::to_string(k),scalar(shares[k]));
        }
        add(evidence,"surface_n",std::to_string(audit.n));
        add(evidence,"surface_shares",list(shares,3));
        add(evidence,"surface_counts",list(audit.counts,4));
        add(evidence,"surface_unassigned_share",scalar(ratio(audit.counts[3],audit.total)));
        add(evidence,"surface_ownership_valid",audit.ownership_valid?"true":"false");
        add(evidence,"surface_volume_available",audit.volume_available?"true":"false");
        add(evidence,"foreign_by_surface",list(foreign_ratios,3));
        add(evidence,"foreign_by_surface_counts",audit.volume_available?list(audit.foreign,4):"--");
        add(evidence,"foreign_unassigned",audit.volume_available?scalar(ratio(audit.foreign[3],audit.counts[3])):"--");
        add(evidence,"foreign_roi_recomputed",scalar(audit.foreign_total));
        add(evidence,"foreign_roi_delta",audit.volume_available?scalar(audit.foreign_total-metric_rect.foreign_fraction):"--");
        add(evidence,"foreign_candidate_edge_mm",audit.volume_available?scalar(metric_rect.audit_volume->edge*1000.):"--");
        add(evidence,"foreign_selected_surface",audit.volume_available?std::to_string(metric_rect.selected_plane):"--");
        add(evidence,"foreign_nearest_face_counts",audit.volume_available?list(audit.foreign_face,6):"--");
        add(evidence,"foreign_front_back_counts",audit.volume_available?list(audit.foreign_front_back,2):"--");
        add(evidence,"plane_angle_deg",list(audit.angles,3));
        add(evidence,"edge_len_mm",list(audit.edge_mm,3));
        add(evidence,"mask_erode_removed",sampling.available&&sampling.raw_valid>0&&sampling.raw_valid>=sampling.eroded_valid?
          scalar(double(sampling.raw_valid-sampling.eroded_valid)/sampling.raw_valid):"--");
        surface_audit_emit_ns+=steadyNs()-audit_start;
        ++surface_audit_rows;
      }
      add(evidence,"far_mask_reason",far_mask.reason);
      add(evidence,"far_mask_350",far_mask.base_reason);add(evidence,"far_mask_200",far_mask.top_reason);
      add(evidence,"far_mask_quad",far_mask.quad_reason);
      // Option 2 keeps far_mask_200 (the independent failure) and records the
      // derived candidate separately, with the numbers a human needs to audit
      // it. TOP_FROM_BASE_PLANE is a derived observation, never a verified cube.
      add(evidence,"far_mask_top_from_base",far_mask.top_from_base_reason);
      add(evidence,"far_mask_top_from_base_metrics",far_mask.top_from_base_reason=="NOT_ATTEMPTED"?"--":
        cv::format("height_m=%.3f,edge_m=%.3f,ratio=%.4f,tol_m=%.3f,grazing=%.3f,"
          "coverage=%.3f,slab_support=%.3f,points=%zu,in_slab=%zu,derived=%s,candidate=%s",
          far_mask.top_from_base_height_m,far_mask.top_from_base_edge_m,
          far_mask.top_from_base_ratio,far_mask.top_from_base_tolerance_m,
          far_mask.top_from_base_grazing,far_mask.top_from_base_coverage,
          far_mask.top_from_base_support,far_mask.top_from_base_points,
          far_mask.top_from_base_in_slab,
          far_mask.top_from_base_reason=="TOP_FROM_BASE_PLANE"?"true":"false",
          far_mask.top_from_base?"true":"false"));
      // Which independent failure made the 0.20 layer eligible, and the
      // projected-silhouette forward model that decides the foreshortened
      // (EDGE_LENGTH) trigger. Evidence only: the derived cube stays inferred.
      add(evidence,"far_mask_top_from_base_trigger",far_mask.top_from_base_trigger);
      // Which face of the verified 0.35 base cube was called its TOP face, and
      // how strongly gravity chose it (baseTopPlane). The far base cube is a
      // FRONT-face fit, so its col(2) is the depth axis and the vertical axis
      // is one of the two in-face tangents; the axis is recorded, never
      // assumed. up_axis=-1 means no base reached the derivation.
      add(evidence,"far_mask_top_from_base_axis",far_mask.top_from_base_up_axis<0?"--":
        cv::format("up_axis=%d,up=(%.3f,%.3f,%.3f),alignment=%.4f,runner_up=%.4f,"
          "rule=GRAVITY_COLUMN,depth_axis_col2=true",
          far_mask.top_from_base_up_axis,far_mask.top_from_base_up.x(),
          far_mask.top_from_base_up.y(),far_mask.top_from_base_up.z(),
          far_mask.top_from_base_up_alignment,far_mask.top_from_base_up_runner_up));
      add(evidence,"far_mask_top_from_base_silhouette",far_mask.top_from_base_trigger=="--"?"--":
        cv::format("residual_px=%.2f,tolerance_px=%.2f,hypothesis=%s",
          far_mask.top_from_base_silhouette_px,far_mask.top_from_base_tolerance_px,
          far_mask.top_from_base_hypothesis.c_str()));
      // Visibility-aware second look at the same 0.20 layer (see
      // docs/b132_far_token_visibility.md). The in-plane derivation above
      // compares the layer with the shell of a WHOLE 0.20 cube; the recorded
      // far class-2 masks are 0.21-0.25 m across but only 0.096-0.154 m of the
      // token's 0.20 m height, so they are refused there (coverage 0.000). This
      // key carries the comparison against the part of the token the camera can
      // actually see: which hypothesis was tried, how much of the expected
      // visible shell the mask covers, how much of the cloud lies on it, the
      // outline residual against the tolerance, the occlusion shadow the base
      // casts, and the per-candidate verdict trail. Still inferred, still
      // size_status=NOT_MEASURED, still never a verified cube.
      add(evidence,"far_mask_top_from_base_visible",
        far_mask.top_from_base_visible_reason=="NOT_ATTEMPTED"?"--":
        cv::format("reason=%s,derived=%s,hypothesis=%s,centre_m=(%.3f,%.3f),"
          "visible_fraction=%.3f,covered=%.3f,coverage=%.3f,on_shell=%zu/%zu,"
          "iou=%.3f,residual_px=%.2f,tolerance_px=%.2f,expected_px=%.0f,observed_px=%.0f,"
          "occlusion_m=%.3f,strip_m=(%.3f,%.3f),width_m=%.3f,depth_m=%.3f,"
          "mask_on_base=%.3f,trace=%s",
          far_mask.top_from_base_visible_reason.c_str(),
          far_mask.top_from_base?"true":"false",
          far_mask.top_from_base_visible_hypothesis.c_str(),
          far_mask.top_from_base_visible_a_m,far_mask.top_from_base_visible_b_m,
          far_mask.top_from_base_visible_fraction,far_mask.top_from_base_visible_covered,
          far_mask.top_from_base_visible_coverage,far_mask.top_from_base_visible_on_shell,
          far_mask.top_from_base_visible_points,far_mask.top_from_base_visible_iou,
          far_mask.top_from_base_visible_residual_px,
          far_mask.top_from_base_visible_tolerance_px,
          far_mask.top_from_base_visible_expected_px,far_mask.top_from_base_visible_observed_px,
          far_mask.top_from_base_visible_occlusion_m,
          far_mask.top_from_base_visible_strip_bottom_m,
          far_mask.top_from_base_visible_strip_top_m,
          far_mask.top_from_base_visible_width_m,far_mask.top_from_base_visible_depth_m,
          far_mask.top_from_base_visible_mask_on_base,
          far_mask.top_from_base_visible_trace.c_str()));
      // Multi-frame cloud evidence: which cloud the 0.35 verdict came from, the
      // single-frame verdict it superseded, and the track numbers that decided
      // the frames could be fused at all.
      add(evidence,"far_mask_cloud_evidence",far_mask.cloud_evidence);
      add(evidence,"far_mask_single_350",far_mask.single_base_reason);
      add(evidence,"far_mask_fusion",far_mask.fusion_reason);
      add(evidence,"far_mask_fused",far_mask.fusion_reason=="OK_MULTI_FRAME"?
        cv::format("frames=%d,points=%zu,span_ms=%.1f,offset_mm=%.2f,agreement=%.3f,fused_350=%s,fused_coverage=%.3f,sequences=%s",
          far_mask.fused_frames,far_mask.fused_points,far_mask.fused_span_ms,
          1000.*far_mask.fused_offset_m,far_mask.fused_agreement,far_mask.fused_base_reason.c_str(),
          far_mask.fused_coverage,far_mask.fused_sequences.c_str()):"--");
      add(evidence,"far_mask_quad_iou",cv::format("%.4f",far_mask.quad_iou));
      add(evidence,"far_mask_rectified_iou",cv::format("%.4f",far_mask.rectified_iou));
      add(evidence,"far_mask_distance_m",cv::format("%.3f",far_mask.distance_m));
      add(evidence,"far_mask_band_mm",cv::format("%.2f",1000.*far_mask.band_m));
      add(evidence,"far_mask_rms_mm",cv::format("%.2f",1000.*far_mask.rms_m));
      add(evidence,"far_mask_inlier_fraction",cv::format("%.4f",far_mask.inlier_fraction));
      add(evidence,"dual_face_recovery",dual_recovery||dual_scale_preview?"true":"false");
      add(evidence,"dual_face_350",dual350);add(evidence,"dual_face_200",dual200);
      if(dual_scale_enabled){
        add(evidence,"dual_face_admission",dual_admission);
        add(evidence,"dual_face_scale_supported",dual_scale_candidate?"true":"false");
        add(evidence,"dual_face_scale_preview",dual_scale_preview?"true":"false");
        const auto emit_dual=[&](const char* size_key,const nvwa::DualFaceScaleAudit& a){
          const std::string prefix=std::string("dual_face_scale_")+size_key+"_";
          add(evidence,prefix+"seams",std::to_string(a.seams));
          add(evidence,prefix+"rms_rejected",std::to_string(a.rms_rejected));
          add(evidence,prefix+"angle_rejected",std::to_string(a.angle_rejected));
          add(evidence,prefix+"support_rejected",std::to_string(a.support_rejected));
          add(evidence,prefix+"pair_pass",std::to_string(a.pair_pass));
          add(evidence,prefix+"coverage_evaluated",std::to_string(a.coverage_evaluated));
          add(evidence,prefix+"projection_evaluated",std::to_string(a.projection_evaluated));
          // T1: copied inferred_display rows are excluded by offline accounting.
          const auto count=[&](const char* key,size_t value){add(evidence,prefix+key,std::to_string(value));};
          count("producer_pairs",a.producer_pairs);
          count("producer_delegated",a.producer_delegated);
          count("producer_quality_rejected",a.producer_quality_rejected);
          count("producer_angle_rejected",a.producer_angle_rejected);
          count("producer_intersection_rejected",a.producer_intersection_rejected);
          count("producer_strip_rejected",a.producer_strip_rejected);
          count("producer_interval_rejected",a.producer_interval_rejected);
          count("producer_bins_rejected",a.producer_bins_rejected);
          count("producer_added",a.producer_added);
          count("producer_measured_seams",a.producer_measured_seams);
          count("available_seams",a.available_seams);
          count("index_rejected",a.index_rejected);
          count("anchor_rejected",a.anchor_rejected);
          count("seam_length_rejected",a.seam_length_rejected);
          count("grazing_rejected",a.grazing_rejected);
          count("axes_rejected",a.axes_rejected);
          count("transverse_rejected",a.transverse_rejected);
          count("unexplained_rejected",a.unexplained_rejected);
          count("foreign_rejected",a.foreign_rejected);
          count("coverage_rejected",a.coverage_rejected);
          count("vertices_rejected",a.vertices_rejected);
          count("projected_clipped_rejected",a.projected_clipped_rejected);
          count("silhouette_rejected",a.silhouette_rejected);
          count("accepted_seams",a.accepted_seams);
          count("ambiguity_events",a.ambiguity_events);
          count("rejected_seams",a.rejectedSeams());
          count("producer_outcomes",a.producerOutcomes());
          count("joint_size_pass",a.joint_size_pass);
          count("joint_center_attempts",a.joint_center_attempts);
          count("joint_center_candidates",a.joint_center_candidates);
          count("joint_center_infeasible",a.joint_center_infeasible);
          count("joint_face_rejected",a.joint_face_rejected);
          count("joint_accepted",a.joint_accepted);
          add(evidence,prefix+"joint_shift_mm",std::to_string(a.joint_shift_mm));
          add(evidence,prefix+"joint_interval_mm",std::to_string(a.joint_interval_mm));
          add(evidence,prefix+"joint_owned_share",std::to_string(a.joint_owned_share));
          add(evidence,prefix+"joint_face_support",std::to_string(a.joint_face_support));
          add(evidence,prefix+"joint_before_assigned",std::to_string(a.joint_before_assigned));
          add(evidence,prefix+"joint_after_assigned",std::to_string(a.joint_after_assigned));
          add(evidence,prefix+"consumer_complete",a.consumer_complete?"true":"false");
          add(evidence,prefix+"band_mm",a.pair_pass?std::to_string(a.band*1000.):"--");
          add(evidence,prefix+"assigned",a.coverage_evaluated?std::to_string(a.assigned):"--");
          add(evidence,prefix+"coverage",a.coverage_evaluated?std::to_string(a.surface):"--");
          add(evidence,prefix+"foreign",a.coverage_evaluated?std::to_string(a.foreign):"--");
          add(evidence,prefix+"legacy_coverage",a.coverage_evaluated?std::to_string(a.legacy_coverage):"--");
        };
        emit_dual("350",dual_audit350);emit_dual("200",dual_audit200);
      }
      add(evidence,"front_face_recovery",front_recovery||front_mask_recovery?"true":"false");
      add(evidence,"front_mask_recovery",front_mask_recovery?"true":"false");
      add(evidence,"front_face_gate",face_gate);add(evidence,"front_mask_gate",mask_gate);
      add(evidence,"front_face_350",face350);add(evidence,"front_face_200",face200);
      add(evidence,"front_mask_quad",mask_quad);add(evidence,"front_mask_350",mask350);add(evidence,"front_mask_200",mask200);
      add(evidence,"front_rgb_quad",rgb_quad);add(evidence,"front_rgb_350",rgb350);add(evidence,"front_rgb_200",rgb200);
      add(evidence,"front_cloud_points",std::to_string(points.size()));
      add(evidence,"front_plane_rmse_mm",measured.single_face?cv::format("%.2f",1000.*measured.single_face->rmse):"--");
      add(evidence,"front_plane_abs_normal_z",measured.single_face?cv::format("%.4f",std::abs(measured.single_face->normal.z())):"--");
      add(evidence,"front_size_state",cube?"CAD_AVAILABLE":size.rejects_top?"SIZE_VETO":"SIZE_UNKNOWN");
      if(sampling.available){
        const auto& a=sampling;
        add(evidence,"depth_sampling_stride",std::to_string(a.stride));
        add(evidence,"depth_sampling_mask",std::to_string(a.mask));
        add(evidence,"depth_sampling_raw_valid",std::to_string(a.raw_valid));
        add(evidence,"depth_sampling_eroded_valid",std::to_string(a.eroded_valid));
        add(evidence,"depth_sampling_used",std::to_string(a.used));
      }
       add(evidence,"front_rgb_recovery",front_rgb_recovery?"true":"false");
      add(evidence,"inferred",inferred?"true":"false");
      add(evidence,"cad_edge_mm",cube?cv::format("%.0f",cube->edge*1000.):"--");
      add(evidence,"cad_coverage",cube?cv::format("%.2f",cube->coverage):"--");
      if(jitter_audit_enabled_){
        add(evidence,"rigid_filter_reason",display_cube?display_cube->trace_reason:"NO_CURRENT_FILTER_INPUT");
        add(evidence,"rigid_filter_matches",std::to_string(display_cube?display_cube->trace_matches:0));
        add(evidence,"rigid_filter_continued",display_cube&&display_cube->filtered?"true":"false");
        add(evidence,"rigid_filter_depth_tracked",display_cube&&display_cube->depth_tracked?"true":"false");
        add(evidence,"depth_sample_count",std::to_string(points.size()));
        if(cube)add(evidence,"cad_orthogonality_error",std::to_string((cube->axes.transpose()*cube->axes-Eigen::Matrix3d::Identity()).norm()));
      }
      add(evidence,"ordered_pnp_refined",ordered_fit?"true":"false");
      add(evidence,"ordered_pnp_gate",ordered_gate);
      if(capture_detail&&std::string(ordered_audit.reason)!="NOT_RUN"){
        add(evidence,"ordered_pnp_detail",ordered_audit.reason);
        add(evidence,"ordered_pnp_eligible",std::to_string(ordered_audit.eligible));
        add(evidence,"ordered_pnp_used",std::to_string(ordered_audit.used));
        add(evidence,"ordered_pnp_align_rms",cv::format("%.3f",ordered_audit.alignment_rms));
        add(evidence,"ordered_pnp_align_margin",cv::format("%.3f",ordered_audit.alignment_margin));
        add(evidence,"ordered_pnp_trial_before",cv::format("%.3f",ordered_audit.before));
        add(evidence,"ordered_pnp_trial_after",cv::format("%.3f",ordered_audit.after));
        add(evidence,"ordered_pnp_trial_shift_m",cv::format("%.5f",ordered_audit.shift_m));
        add(evidence,"ordered_pnp_trial_angle_rad",cv::format("%.5f",ordered_audit.angle_rad));
        add(evidence,"ordered_pnp_trial_depth_m",cv::format("%.6f,%.6f",ordered_audit.depth_before,ordered_audit.depth_after));
        add(evidence,"ordered_pnp_trial_coverage",cv::format("%.4f",ordered_audit.coverage));
      }
      if(ordered_fit){
        add(evidence,"ordered_pnp_before_px",cv::format("%.3f",ordered_fit->before_px));
        add(evidence,"ordered_pnp_after_px",cv::format("%.3f",ordered_fit->after_px));
        add(evidence,"ordered_pnp_depth_before_mm",cv::format("%.3f",ordered_fit->depth_before_mm));
        add(evidence,"ordered_pnp_depth_after_mm",cv::format("%.3f",ordered_fit->depth_after_mm));
      }
      add(evidence,"joint_top_refined",joint_top?"true":"false");
      if(joint_top){
        add(evidence,"joint_top_rgb_before_px",cv::format("%.3f",joint_top->rgb_before_px));
        add(evidence,"joint_top_rgb_after_px",cv::format("%.3f",joint_top->rgb_after_px));
        add(evidence,"joint_top_depth_before_mm",cv::format("%.3f",joint_top->depth_before_mm));
        add(evidence,"joint_top_depth_after_mm",cv::format("%.3f",joint_top->depth_after_mm));
        add(evidence,"joint_top_edges",std::to_string(joint_top->edges));
        add(evidence,"joint_top_hits",std::to_string(joint_top->hits));
      }
      add(evidence,"near_top_refined",near_top?"true":"false");
      if(near_top){
        add(evidence,"near_top_rms_before_mm",cv::format("%.3f",near_top->before_mm));
        add(evidence,"near_top_rms_after_mm",cv::format("%.3f",near_top->after_mm));
        add(evidence,"near_top_shift_mm",cv::format("%.3f",near_top->shift_mm));
        add(evidence,"near_top_angle_deg",cv::format("%.3f",near_top->angle_deg));
        add(evidence,"near_top_faces",std::to_string(near_top->faces));
        add(evidence,"near_top_samples",std::to_string(near_top->samples));
      }
      add(evidence,"top_rejected",top&&veto_top?"true":"false");
      add(evidence,"up","UNKNOWN");
      add(evidence,"pure_red_front",pure_front_color==0?"true":"false");
      add(evidence,"pure_blue_front",pure_front_color==1?"true":"false");
      add(evidence,"metric_front_top",pure_front_color>=0?"true":"false");
      add(evidence,"pure_front_gate",!gravity_valid?"NO_GRAVITY":!split_assumed_?"NO_SPLIT_ASSUMPTION":
        !top_cube?"NO_TOP_CAD":veto_top?"TOP_VETO":inferred?"INFERRED":top_quality<.78?"LOW_QUALITY":
        (hints[si].source!="RAW_MASK"&&hints[si].source!="POSE_TOP_RGBD_RECOVERY")?"MASK_SOURCE":
        pure_front_color<0?"NO_PURE_DISTRIBUTED_FACE":"ACCEPTED");
      add(evidence,"metric_top_preview",metric_top?"true":"false");
      add(evidence,"color_original",std::to_string(original_material));
      add(evidence,"color_depth_pure",std::to_string(local_pure));
      add(evidence,"color_depth_samples",std::to_string(local_color.total));
      add(evidence,"color_depth_red_fraction",local_color.total?cv::format("%.3f",double(local_color.red)/local_color.total):"--");
      add(evidence,"color_depth_blue_fraction",local_color.total?cv::format("%.3f",double(local_color.blue)/local_color.total):"--");
      add(evidence,"color_source",material<0?"UNKNOWN":original_material>=0?"MASK_HSV":chromatic_base?"DEPTH_CHROMATIC_BASE":"DEPTH_INTERIOR");
      bool oriented_top=false,mixed_material=false;
      int direction=-1;double red_angle=-1.;Eigen::Vector3d red_axis=Eigen::Vector3d::Zero();
      if((top||top_quality>0.)&&!veto_top){
        if(original_bgr.empty()){
          if(im.encoding=="rgb8")cv::cvtColor(color_raw,original_bgr,cv::COLOR_RGB2BGR);else original_bgr=color_raw;
        }
        auto state=nvwa::previewTopOrientation(measured,original_bgr,projectFull,gravity_valid,split_assumed_,full_mask,gravity_up);
        const auto rectified=state;
        // A fragmented/eroded outline can miss the split although the same
        // current depth samples already support a valid top CAD. Recover
        // color from the actual sampled pixels, not an extrapolated rectangle.
        if(top_cube&&!state.mixed_material&&
           (state.reason=="MIXED_FACE_REQUIRED"||state.reason=="NO_SUPPORTED_COLOR_FACE"||
            state.reason=="NO_COMPLETE_COLOR_FACE")){
          const auto fallback=nvwa::previewCadSplitOrientation(*top_cube,colored,gravity_valid,split_assumed_,
            !inferred&&hints[si].source=="RAW_MASK",gravity_up);
          if(fallback.mixed_material)state=fallback;
          if(!state.mixed_material&&!inferred&&hints[si].source=="RAW_MASK"&&
             steadyNs()-work_start<22000000LL){
            const auto rgb_split=nvwa::previewSupportedCadRgbSplit(*top_cube,colored,color_clean,
              small_mask,project,gravity_valid,split_assumed_,gravity_up);
            if(rgb_split.mixed_material)state=rgb_split;
          }
        }
        add(evidence,"rectified_split_score",cv::format("%.3f",rectified.split_score));
        add(evidence,"rectified_split_margin",cv::format("%.3f",rectified.split_margin));
        add(evidence,"rectified_pending_faces",std::to_string(rectified.soft_pending_faces));
        add(evidence,"grazing_faces",std::to_string(rectified.grazing_faces));
        add(evidence,"rectified_candidates",rectified.split_candidates);
        add(evidence,"rectified_face_diagnostics",rectified.face_diagnostics);
        add(evidence,"rectified_axis_margin",cv::format("%.3f",rectified.axis_vote_margin));
        add(evidence,"orientation_state",state.up!="UNKNOWN"?"CURRENT":
          rectified.soft_pending_faces||rectified.mixed_material||pure_front_color>=0?"PENDING":"UNKNOWN");
        for(auto& v:evidence.values)if(v.key=="up"){v.value=state.up;break;}
        add(evidence,"orientation_reason",state.reason);
        add(evidence,"red_angle_deg",cv::format("%.1f",state.red_angle));
        add(evidence,"blue_angle_deg",cv::format("%.1f",state.blue_angle));
        add(evidence,"color_faces",std::to_string(state.color_faces));
        add(evidence,"tested_faces",std::to_string(state.tested_faces));
        add(evidence,"red_fraction",cv::format("%.2f",state.red_fraction));
        add(evidence,"blue_fraction",cv::format("%.2f",state.blue_fraction));
        add(evidence,"local_horizontal_candidate",state.local_horizontal_candidate?"true":"false");
        add(evidence,"local_direct_color",state.local_direct_color);
        mixed_material=state.mixed_material;
        // Classification may have valid color/size evidence even when
        // gravity or the direction angle is not observable.
        // Mixed color proves identity, not physical size; keep measured quality.
        if(state.up!="UNKNOWN"){
          oriented_top=true;
          direction=state.up=="RED_UP"?0:state.up=="BLUE_UP"?2:state.up=="MIXED"?1:-1;
          red_angle=state.red_angle;red_axis=state.red_axis_optical;
          const cv::Point at(int(b.x1*sx),std::clamp(int(b.y1*sy)+18,12,display.rows-8));
          overlayText(display,(state.up=="RED_UP"?"红上?":state.up=="BLUE_UP"?"蓝上?":"双色上?"),state.up+"?",at,.42,white);
        }
      }
      // Positive base evidence is independent of a top-size veto.
      const double span_quality=oversized?0.:nvwa::baseSpanQuality(size.supported_span_m,size.outline_m,
        measured.plane_count,size.rejects_top,material);
      const double base_quality=std::max(base_cube?base_cube->coverage:0.,span_quality);
      // Classification from a supported span does not manufacture CAD corners,
      // a 3D center or a grasp pose. Those remain conditional on a real fit.
      add(evidence,"base_evidence",base_cube?"CAD":span_quality>0.?"SIZE_COLOR_SPAN":"NONE");
      add(evidence,"base_quality",cv::format("%.3f",base_quality));
      add(evidence,"top_quality",cv::format("%.3f",top_quality));
      const bool reconstructed_top=hints[si].source=="MERGED_COLOR_HALVES"||recovery;
      const auto cls=nvwa::weightedMaterial(pose_class,pi>=0&&job.pose_ok?job.pose_boxes[size_t(pi)].score:0.,
        reconstructed_top?-1:b.class_id,reconstructed_top?0.:b.score,base_quality,top_quality,material,mixed_material,veto_top);
      add(evidence,"class_id",std::to_string(cls.id));
      add(evidence,"mixed_material",mixed_material?"true":"false");
      add(evidence,"raw_fused_class",std::to_string(cls.id));
      add(evidence,"fusion_reason",cls.id<0?"WEIGHT_UNCERTAIN":(!base_cube&&span_quality>0.&&cls.id<2)?"SIZE_COLOR_RECLASSIFIED":"WEIGHTED");
      add(evidence,"fusion_scores",cv::format("%.2f/%.2f/%.2f",cls.scores[0],cls.scores[1],cls.scores[2]));
      add(evidence,"top_candidate",!veto_top&&(top||top_quality>=.78||cls.id==2||mixed_material||oriented_top)?"true":"false");
      // Expose the missing evidence rather than silently losing a 200 mm
      // candidate when the network's class or visible color is uncertain.
      add(evidence,"top_missing_evidence",veto_top?"SIZE_VETO":
        top_quality<.78?"SIZE_SUPPORT":!mixed_material?(pure_front_color>=0?"PURE_FRONT_LOCAL":"COLOR_SPLIT"):
        cls.id!=2?"CLASS_CONFLICT":"NONE");
      add(evidence,"physical_top",cls.id==2&&mixed_material&&!veto_top?"true":"false");
      std::nth_element(zs.begin(),zs.begin()+zs.size()/2,zs.end());
      add(evidence,"size_audit_median_z_m",cv::format("%.6f",zs[zs.size()/2]));
      nvwa::FusionObservation observation{{b.x1,b.y1,b.x2,b.y2},zs[zs.size()/2],cls,veto_top};
      observation.observed_color=material;observation.mixed=mixed_material;
      if(cube){observation.center={cube->center.x(),cube->center.y(),cube->center.z()};observation.has_center=true;observation.edge=cube->edge;}
      // Project rigid CAD vertices on the native RGB grid; do not use mask extents.
      std::array<double,4> cad_box{{double(im.width),double(im.height),0.,0.}};
      bool cad_box_valid=bool(cube)&&!inferred;
      if(cad_box_valid){
        const auto& shown=use_display_pose?display_cube->shown:*cube;
        for(const auto& v:shown.vertices()){
          const auto uv=projectFull(v,false);
          if(!uv||!std::isfinite(uv->x)||!std::isfinite(uv->y)){cad_box_valid=false;break;}
          cad_box[0]=std::min(cad_box[0],std::clamp(uv->x,0.,double(im.width)));
          cad_box[1]=std::min(cad_box[1],std::clamp(uv->y,0.,double(im.height)));
          cad_box[2]=std::max(cad_box[2],std::clamp(uv->x,0.,double(im.width)));
          cad_box[3]=std::max(cad_box[3],std::clamp(uv->y,0.,double(im.height)));
        }
        cad_box_valid=cad_box_valid&&cad_box[2]>cad_box[0]&&cad_box[3]>cad_box[1];
      }
      // A measured face longer than one CAD block cannot be one block: where the
      // extents are a unique two-cell lattice of 200 mm or 350 mm the merged
      // masks recorded at 1.5-3.2 m resolve into two blocks with one seam and no
      // depth step to split them. The cells are INFERRED, never verified, and
      // only fill the slot the ladder left empty.
      std::vector<nvwa::LocalCube> span_cells;
      if(!cube&&!inferred)span_cells=nvwa::spanLatticeCubes(measured,points);
      // Never emit a second inferred lattice from a recovered single cube.
      if((!recovery_queue_enabled||!cube)&&span_cells.empty()&&!far_mask.cells.empty())span_cells=far_mask.cells;
      // B0 runs only after all original recovery paths, at most once per
      // frame. No new ordinary CAD, no refinement, no task authorization.
      bool roi_split_output=false;
      if(roi_split_enabled&&!cube&&!inferred&&span_cells.empty()&&
         hint.source=="RAW_MASK"&&!hint.inferred&&zs[zs.size()/2]>=1.5){
        ++roi_split_eligible;
        if(roi_split_attempts<1&&fresh(job.stamp_ns)&&steadyNs()-work_start<21000000LL){
          ++roi_split_attempts;
          try{
            const auto split=nvwa::b129SplitRoi(samples,points,measured,sampling.stride,
              small_mask,sx,sy,K,D,hsv,gravity_up,!size.rejects_top,
              [&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<21000000LL;},oracle_export);
            add(evidence,"b129_roi_components",std::to_string(split.components));
            add(evidence,"b129_roi_large_components",std::to_string(split.large_components));
            add(evidence,"b129_roi_plane_patches",std::to_string(split.plane_patches));
            add(evidence,"b129_roi_largest_share",std::to_string(split.largest_share));
            add(evidence,"b129_roi_best_plane_share",std::to_string(split.best_plane_share));
            add(evidence,"b129_roi_best_component_plane_share",std::to_string(split.best_component_plane_share));
            add(evidence,"b129_roi_local_fits",std::to_string(split.local_fits));
            add(evidence,"b129_roi_proposed",std::to_string(split.proposed));
            add(evidence,"b129_roi_conflict_rejected",std::to_string(split.conflict_rejected));
            add(evidence,"b129_roi_projection_rejected",std::to_string(split.projection_rejected));
            add(evidence,"b129_roi_overlap_rejected",std::to_string(split.overlap_rejected));
            add(evidence,"b129_roi_budget_stopped",std::to_string(split.budget_stopped));
            if(!split.cells.empty()&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
              span_cells=split.cells;roi_split_output=true;roi_split_drawn+=span_cells.size();
            }
            add(evidence,"b129_roi_cells",std::to_string(roi_split_output?span_cells.size():0));
            // Offline only. Emit the actual consumed samples, not synthetic
            // points or reprojected approximations. No geometry decision uses
            // these fields; export runs are not latency benchmarks.
            if(oracle_export){
              std::string xyz,ids,calib,dist,mask_runs,material_runs;
              xyz.reserve(samples.size()*56);
              for(const auto& p:samples)
                xyz+=cv::format("%d,%d,%.8f,%.8f,%.8f;",p.pixel.x,p.pixel.y,p.point.x(),p.point.y(),p.point.z());
              for(size_t j=0;j<split.oracle_sets.size();++j){
                ids+=split.oracle_kinds[j]+":";
                for(size_t k:split.oracle_sets[j])ids+=std::to_string(k)+",";
                ids+=";";
              }
              for(int y=0;y<3;++y)for(int x=0;x<3;++x)calib+=cv::format("%.12g,",K.at<double>(y,x));
              for(double x:info->d)dist+=cv::format("%.12g,",x);
              const auto box=cv::boundingRect(small_mask);
              if(box.area()>0){
                cv::Mat r1,r2,blue,mat;
                cv::inRange(hsv(box),cv::Scalar(0,55,45),cv::Scalar(18,255,255),r1);
                cv::inRange(hsv(box),cv::Scalar(165,55,45),cv::Scalar(179,255,255),r2);
                cv::inRange(hsv(box),cv::Scalar(90,55,45),cv::Scalar(140,255,255),blue);
                cv::bitwise_or(r1,r2,mat);cv::bitwise_or(mat,blue,mat);
                auto runs=[&](const cv::Mat& image,std::string& dst){
                  for(int y=0;y<image.rows;++y){
                    const auto* row=image.ptr<uint8_t>(y);
                    for(int x=0;x<image.cols;){
                      if(!row[x]){++x;continue;}
                      const int start=x;while(x<image.cols&&row[x])++x;
                      dst+=cv::format("%d,%d,%d;",box.y+y,box.x+start,box.x+x);
                    }
                  }
                };
                runs(small_mask(box),mask_runs);runs(mat,material_runs);
              }
              add(evidence,"b129_oracle_samples",xyz);
              add(evidence,"b129_oracle_sets",ids);
              add(evidence,"b129_oracle_K",calib);add(evidence,"b129_oracle_D",dist);
              add(evidence,"b129_oracle_image",cv::format("%d,%d,%.12g,%.12g",small_mask.cols,small_mask.rows,sx,sy));
              add(evidence,"b129_oracle_up",cv::format("%.12g,%.12g,%.12g",gravity_up.x(),gravity_up.y(),gravity_up.z()));
              add(evidence,"b129_oracle_mask",mask_runs);add(evidence,"b129_oracle_material",material_runs);
              add(evidence,"b129_oracle_allow_top",size.rejects_top?"false":"true");
            }
          }catch(const cv::Exception&){add(evidence,"b129_roi_error","CV_EXCEPTION");}
        }else add(evidence,"b129_roi_skip","BUDGET");
      }
      // B54_GEOMETRY_CLOUD_AUDIT=1 makes one frame replayable offline: the exact
      // sampled cloud the ladder judged, the face it measured, the planes it fit
      // and what it finally produced. Without the cloud a capture can only be
      // counted, never re-run, and every gate has to be guessed at.
      {
        const char* geom_audit=std::getenv("B54_GEOMETRY_CLOUD_AUDIT");
        if(geom_audit&&std::string(geom_audit)=="1"){
          std::string xyz;xyz.reserve(points.size()*36);
          for(const auto& q:points)xyz+=cv::format("%.6f,%.6f,%.6f;",q.x(),q.y(),q.z());
          add(evidence,"geom_cloud_xyz_m",xyz);
          add(evidence,"geom_cloud_n",std::to_string(points.size()));
          add(evidence,"geom_bbox",cv::format("%.3f,%.3f,%.3f,%.3f",b.x1,b.y1,b.x2,b.y2));
          add(evidence,"geom_source",hint.source);
          add(evidence,"geom_cube",cube?cv::format("%.4f,%.4f,%.4f,%.4f",cube->center.x(),cube->center.y(),cube->center.z(),cube->edge):"NONE");
          for(size_t k=0;k<measured.planes.size();++k){
            const auto& pl=measured.planes[k];
            add(evidence,"geom_plane_"+std::to_string(k),cv::format("%.5f,%.5f,%.5f,%.5f,%.4f,%zu",
              pl.normal.x(),pl.normal.y(),pl.normal.z(),pl.offset,pl.rmse,pl.inliers.size()));
          }
          for(size_t k=0;k<measured.outlines.size();++k){
            const auto& fa=measured.outlines[k];std::string c;
            for(size_t j=0;j<4;++j)
              c+=cv::format("%.5f,%.5f,%.5f,%d,%d;",fa.corners[j].x(),fa.corners[j].y(),fa.corners[j].z(),
                int(fa.side_supported[j]),int(fa.corner_supported[j]));
            add(evidence,"geom_outline_"+std::to_string(k),std::to_string(fa.plane_index)+":"+c);
          }
        }
      }
      if(!span_cells.empty())add(evidence,"span_lattice_cells",std::to_string(span_cells.size()));
      weighted.push_back({task.status.size(),observation,direction,red_angle,cube,inferred,si,red_axis,pi,supported_faces,display_box,pure_front_color,cad_box,cad_box_valid,metric_top,use_display_pose?std::optional<nvwa::LocalCube>(display_cube->shown):cube,display_cube?display_cube->track_id:0,display_cube&&display_cube->pose_rejected});
      weighted.back().b131_far_face=far_face;
      weighted.back().span_quality=span_quality;
      weighted.back().b130_coasted=track_state.coasted;
      weighted.back().current_raw_mask=hint.source=="RAW_MASK";
      if(b121_tracking_&&cube&&!inferred&&hint.source=="RAW_MASK")weighted.back().b121_cloud=points;
      add(evidence,"observed_color",std::to_string(observation.observed_color));
      add(evidence,"cad_display_valid",cad_box_valid?"true":"false");
      add(evidence,"base_span_quality",cv::format("%.3f",span_quality));
      // Only a current, pure, independently size-supported raw mask may
      // supply evidence to the separate completion preview. Preserve the
      // actual cloud/plane indices, not nominal CAD vertices.
      if(observation_mode_=="r9_three_models"&&!cube&&!inferred&&
         nvwa::upperPartialEvidence(observation,false,false,span_quality,hint.source=="RAW_MASK")==2){
        auto& row=weighted.back();
        row.completion_cloud=points;row.completion_planes=measured;
        add(evidence,"completion_input_points",std::to_string(points.size()));
        const char* audit_env=std::getenv("B56_COMPLETION_CLOUD_AUDIT");
        const bool cloud_audit=audit_env&&std::string(audit_env)=="1";
        for(size_t k=0;k<measured.planes.size();++k){
          const auto& p=measured.planes[k];
          add(evidence,"completion_plane_"+std::to_string(k),cv::format("n=%.8f,%.8f,%.8f d=%.8f rms_mm=%.3f inliers=%zu",p.normal.x(),p.normal.y(),p.normal.z(),p.offset,1000.*p.rmse,p.inliers.size()));
          if(cloud_audit){
            std::string ids;
            for(size_t i:p.inliers){if(!ids.empty())ids+=",";ids+=std::to_string(i);}
            add(evidence,"completion_plane_indices_"+std::to_string(k),ids);
          }
        }
        for(size_t k=0;k<measured.outlines.size();++k){
          const auto& face=measured.outlines[k];std::string corners;
          for(size_t j=0;j<4;++j){
            const auto& p=face.corners[j];
            corners+=cv::format("%.6f,%.6f,%.6f,%d,%d;",p.x(),p.y(),p.z(),int(face.side_supported[j]),int(face.corner_supported[j]));
          }
          add(evidence,"completion_outline_"+std::to_string(k),std::to_string(face.plane_index)+":"+corners);
        }
        if(cloud_audit){
          std::string xyz;xyz.reserve(points.size()*32);
          for(const auto& p:points)xyz+=cv::format("%.6f,%.6f,%.6f;",p.x(),p.y(),p.z());
          add(evidence,"completion_cloud_xyz_m",xyz);
        }
      }
      std::vector<cv::Point2d> pose_pixels;
      std::vector<double> pose_quality;
      if(pi>=0&&!(pose_class==2&&veto_top)){
        for(const auto& k:job.pose_boxes[size_t(pi)].keypoints)
          if(k.confidence>=.5f&&std::isfinite(k.x)&&std::isfinite(k.y)&&
             k.x>=0&&k.y>=0&&k.x<im.width&&k.y<im.height){
            pose_pixels.emplace_back(k.x,k.y);
            pose_quality.push_back(nvwa::evidenceQuality(k.confidence)*(cls.id>=0&&cls.id!=pose_class?.5:1.));
          }
      }
      // Ordered CAD correspondence, using the original Pose index. For a
      // symmetric cube choose one proper rotation for all eight points.
      // Never promote hidden nominal vertices to measured corners.
      const double corner_gate=std::clamp(.08*std::min(double(b.x2-b.x1),double(b.y2-b.y1)),6.,24.);
      std::vector<nvwa::PreviewCornerPair> pairs;
      std::optional<nvwa::OrderedCornerAlignment> ordered;
      if(cube&&!inferred&&pi>=0&&job.pose_ok&&!(pose_class==2&&veto_top)){
        std::array<cv::Point2d,8> projected{};bool ok=true;
        const auto vs=cube->vertices();
        for(int j=0;j<8;++j){
          const auto q=projectFull(vs[j],false);
          if(!q){ok=false;break;}projected[j]=*q;
        }
        if(ok)ordered=nvwa::alignOrderedCorners(projected,job.pose_boxes[size_t(pi)],corner_gate);
        if(ordered){
          std::vector<int> original;
          const auto& raw=job.pose_boxes[size_t(pi)].keypoints;
          for(int k=0;k<8;++k)if(raw[k].confidence>=.5f&&std::isfinite(raw[k].x)&&std::isfinite(raw[k].y)&&
             raw[k].x>=0&&raw[k].y>=0&&raw[k].x<im.width&&raw[k].y<im.height)original.push_back(k);
          std::vector<bool> used_geo(geom_pixels.size(),false);
          for(size_t p=0;p<original.size()&&p<pose_pixels.size();++p){
            const auto target=projected[ordered->index[original[p]]];
            size_t jbest=geom_pixels.size();double best=corner_gate*.65,second=best;
            for(size_t j=0;j<geom_pixels.size();++j){
              const double e=cv::norm(target-geom_pixels[j]);
              if(e<best){second=best;best=e;jbest=j;}else second=std::min(second,e);
            }
            if(jbest==geom_pixels.size()||used_geo[jbest]||second-best<2.)continue;
            const double e=cv::norm(pose_pixels[p]-geom_pixels[jbest]);
            if(e>corner_gate)continue;
            used_geo[jbest]=true;pairs.push_back({p,jbest,pose_pixels[p]*.25+geom_pixels[jbest]*.75,e});
          }
        }
      }
      // Ambiguous indexed assignments are intentionally not fused by
      // independent nearest-neighbor swaps on a fitted cube.
      if(!cube) pairs=nvwa::fusePreviewCorners(pose_pixels,geom_pixels,corner_gate);
      add(evidence,"ordered_pose_alignment",ordered?"true":"false");
      if(ordered){
        add(evidence,"ordered_pose_rms_px",cv::format("%.2f",ordered->rms));
        add(evidence,"ordered_pose_margin_px",cv::format("%.2f",ordered->margin));
        std::string mapping;
        for(int k:ordered->index){if(!mapping.empty())mapping+=",";mapping+=std::to_string(k);}
        add(evidence,"ordered_pose_to_cad",mapping);
      }
      double error=0.,pose_weight_sum=0.;size_t supported_pairs=0;
      std::string fused_pixels;
      for(const auto& pair:pairs){
        // Reject fused pixels unsupported by the same Seg mask. Allow a
        // small neighborhood for quantization at the silhouette.
        const double wp=.35*pose_quality[pair.pose],wg=.65*geom_quality[pair.geometry];
        const double alpha=wp/(wp+wg);
        const auto pixel=pose_pixels[pair.pose]*alpha+geom_pixels[pair.geometry]*(1.-alpha);
        const int x=int(std::lround(pixel.x)),y=int(std::lround(pixel.y));
        bool inside=false;
        for(int yy=std::max(0,y-4);yy<=std::min(int(im.height)-1,y+4);++yy)
          for(int xx=std::max(0,x-4);xx<=std::min(int(im.width)-1,x+4);++xx)
            if(inst.mask[size_t(yy)*im.width+xx])inside=true;
        if(!inside)continue;
        error+=pair.error;pose_weight_sum+=alpha;++supported_pairs;
        if(!fused_pixels.empty())fused_pixels+=";";
        fused_pixels+=cv::format("%.1f,%.1f",pixel.x,pixel.y);
        cv::Point at(int(std::lround(pixel.x*sx)),int(std::lround(pixel.y*sy)));
        // Use the same filtered current measured corner as the other
        // geometry markers; do not add an independently jittering 2D blend.
        // Raw fused pixels above remain available for diagnostics.
        if(display_cube&&pair.geometry<geom_points.size()){
          if(const auto p=drawMeasuredProject(geom_points[pair.geometry]))at=*p;
        }
        // Fused candidate pixel is an overlay, not a canonical 3D keypoint.
        cv::circle(display,at,5,black,2,cv::LINE_AA);
        cv::circle(display,at,4,cv::Scalar(80,255,100),1,cv::LINE_AA);
      }
      add(evidence,"corner_pairs",std::to_string(supported_pairs));
      add(evidence,"corner_error_px",supported_pairs?cv::format("%.1f",error/supported_pairs):"--");
      add(evidence,"fused_candidate_uv",fused_pixels);
      add(evidence,"corner_pose_weight",supported_pairs?cv::format("%.2f",pose_weight_sum/supported_pairs):"--");
      // Exactly one class label per measured instance, drawn after temporal consensus.
      const size_t primary_row=task.status.size();
      if(capture_detail&&pi>=0&&size_t(pi)<job.pose_boxes.size()){
        std::string kp;
        for(const auto& p:job.pose_boxes[size_t(pi)].keypoints)kp+=cv::format("%.3f,%.3f,%.5f;",p.x,p.y,p.confidence);
        add(evidence,"b130_pnp_raw_keypoints",kp);
        add(evidence,"b130_pnp_pose_index",std::to_string(pi));
      }
      task.status.push_back(std::move(evidence));
      // Independent recovery is scheduled after the established paths.
      // An inferred historical CAD is NOT a current measurement.
      if(pnp_enabled&&(!cube||inferred)&&hint.source=="RAW_MASK"&&!hint.inferred&&
          w->z>=1.5&&w->z<=4.&&points.size()>=80&&pi>=0&&size_t(pi)<job.pose_boxes.size()&&
          pose_class>=0&&pose_class<=2&&pose_class==b.class_id&&
          ((pose_class<2&&material==pose_class)||(pose_class==2&&!size.rejects_top&&!veto_top))){
        pnp_work.push_back({w,primary_row,pi,pose_class});
        add(task.status[primary_row],"b130_pnp_state","QUEUED");
      }
      // Defer B130 until both legacy phases have finished. Preserve all original
      // measured CAD, scheduling, association and task authorization.
      const double stack_height=(b.y2-b.y1)*w->z/k[4];
      // A lattice or a coast is a hypothesis. Neither is a current CAD.
      if(job.targeted()&&stack_enabled&&int(si)==job.far_target.parent&&
         hint.source=="RAW_MASK"&&!hint.inferred&&(!cube||inferred)&&
         nvwa::b131::tall(b,w->z,k[4],int(im.width),int(im.height))){
        far_work=w;
        add(task.status[primary_row],"b131_parent_candidate","true");
      }
      if(stack_enabled&&!material_stack_enabled&&(job.zoom_mode!=7||far_work!=w)&&!cube&&!inferred&&span_cells.empty()&&hint.source=="RAW_MASK"&&!hint.inferred&&
          b.class_id>=0&&b.class_id<=1&&samples.size()>=150&&w->z>=.9&&w->z<=4.&&
          stack_height>=.48&&stack_height<=.95){
        const int stack_color=int(b.class_id);
        stack_work.emplace_back([&,w,si,primary_row,stack_color](){
          const int64_t started=steadyNs();
          const auto within=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL&&
            stack_elapsed_ns+steadyNs()-started<3500000LL;};
          if(stack_attempts>=2||!within()){
            ++stack_budget_skips;add(task.status[primary_row],"b130_stack_reason","BUDGET");return;
          }
          ++stack_attempts;
          const auto depth_at=[&](int x,int y)->double{
            if(x<0||y<0||x>=int(d.width)||y>=int(d.height))return 0.;
            const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
            if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);return .001*v;}
            float v;std::memcpy(&v,ptr,4);return double(v);
          };
          try{
            const auto fit=nvwa::b130StackPreview(w->samples,w->measured,gravity_up,w->full_mask,hsv,sx,sy,K,D,w->roi,stack_color,depth_at,within);
            add(task.status[primary_row],"b130_stack_reason",fit.reason);
            add(task.status[primary_row],"b130_stack_trials",std::to_string(fit.trials));
            add(task.status[primary_row],"b130_stack_iou",cv::format("%.4f",fit.evidence.iou));
            add(task.status[primary_row],"b130_stack_support",cv::format("%.4f",fit.evidence.support));
            add(task.status[primary_row],"b130_stack_free",cv::format("%.4f",fit.evidence.free));
            if(fit.cells.size()==2&&within()){
              for(int j=0;j<2;++j){
                const auto& c=fit.cells[j];
                Status row;row.name="b54/inferred_display/"+std::to_string(si);
                row.level=Status::OK;row.hardware_id=im.header.frame_id;row.message="B130_CURRENT_STACK_DISPLAY_ONLY";
                add(row,"b130_stack_layer",std::to_string(j+1));add(row,"b130_stack_source","B130_STACK");
                add(row,"top_candidate","false");add(row,"physical_top","false");add(row,"up","UNKNOWN");
                add(row,"size_status","NOT_MEASURED");add(row,"inferred","true");
                add(row,"b130_stack_center_m",cv::format("%.5f,%.5f,%.5f",c.center.x(),c.center.y(),c.center.z()));
                WeightedRow cell;cell.row=task.status.size();cell.seg_index=si;
                cell.cube=c;cell.shown_cube=c;cell.inferred=true;cell.current_raw_mask=true;cell.b130_layer=j;
                auto& o=cell.observation;o.box=fit.boxes[j];o.depth=c.center.z();o.cls.id=stack_color;
                o.center={c.center.x(),c.center.y(),c.center.z()};o.has_center=true;o.edge=.35;
                o.observed_color=stack_color;o.veto_top=true;o.mixed=false;
                weighted.push_back(std::move(cell));task.status.push_back(std::move(row));++stack_queued;
              }
            }
          }catch(const cv::Exception&){add(task.status[primary_row],"b130_stack_exception","CV_EXCEPTION");}
          stack_elapsed_ns+=steadyNs()-started;
        });
      }
      for(size_t k=0;k<span_cells.size();++k){
        auto row=task.status[primary_row];
        add(row,"span_lattice","INFERRED");
        if(roi_split_output)add(row,"b129_roi_display_source","B129_ROI_SPLIT");
        add(row,"span_lattice_cell",std::to_string(k)+"/"+std::to_string(span_cells.size()));
        auto cell_observation=observation;
        cell_observation.center={span_cells[k].center.x(),span_cells[k].center.y(),span_cells[k].center.z()};
        cell_observation.has_center=true;cell_observation.edge=span_cells[k].edge;
        weighted.push_back({task.status.size(),cell_observation,direction,red_angle,
          std::optional<nvwa::LocalCube>(span_cells[k]),true,si,red_axis,pi,supported_faces,
          display_box,pure_front_color,std::array<double,4>{{0.,0.,0.,0.}},false,false,
          std::optional<nvwa::LocalCube>(span_cells[k]),0,false});
        weighted.back().b131_lattice=true;
        weighted.back().span_quality=0.;
        weighted.back().current_raw_mask=false;
        task.status.push_back(std::move(row));
      }
      const bool conflict=top&&veto_top;
      if(conflict)++top_conflicts;
      for(const auto& e:measured.edges){
        const auto segment=use_display_pose?display_cube->mapEdge(e.a,e.b):std::make_pair(Eigen::Vector3d(e.a),Eigen::Vector3d(e.b));
        auto a=project(segment.first),z=project(segment.second);if(!a||!z)continue;
        cv::line(display,*a,*z,black,3);cv::line(display,*a,*z,white,1,cv::LINE_AA);
        const auto at=(*a+*z)*.5;
        const auto estimate=stable_wire?nvwa::b131::boundaryLength(measured,e):std::optional<double>{};
        const auto label=estimate?cv::format("E %.0fmm",*estimate*1000.):cv::format("D %.0fmm",e.length()*1000.);
        const auto label_size=cv::getTextSize(label,cv::FONT_HERSHEY_SIMPLEX,.4,1,nullptr);
        cv::rectangle(display,at+cv::Point(0,-label_size.height-1),at+cv::Point(label_size.width+1,2),black,-1);
        cv::putText(display,label,at,cv::FONT_HERSHEY_SIMPLEX,.4,white,1,cv::LINE_AA);
        ++edges;
      }
      for(const auto& p:measured.edge_corners)if(physicalCorner(p)&&!inferred)if(auto q=drawMeasuredProject(p)){
        cv::drawMarker(display,*q,black,cv::MARKER_SQUARE,12,4,cv::LINE_AA);
        cv::drawMarker(display,*q,white,cv::MARKER_SQUARE,10,2,cv::LINE_AA);++edge_corners;
      }
      for(const auto& p:measured.corners)if(physicalCorner(p)&&!inferred)if(auto q=drawMeasuredProject(p)){
        cv::drawMarker(display,*q,black,cv::MARKER_DIAMOND,12,4);
        cv::drawMarker(display,*q,white,cv::MARKER_DIAMOND,10,2);++corners;
      }
      if(conflict){
        const cv::Point at(int(b.x1*sx),std::min(display.rows-24,int(b.y2*sy)));
        overlayText(display,"尺寸否决塔顶","TOP REJECTED: SIZE",at,.4,white);
      }
      }; // finalize: original evidence/render path
      if(!recovery_queue_enabled){
        run_far(*w);run_metric(*w);finalize();
      }else{
        if(w->far_pending||w->metric_pending){
          recovery_ranks.push_back({recovery_work.size(),w->z,w->plane_hits});
          ++recovery_candidates;
        }
        recovery_work.push_back(std::move(w));
        finalize_work.emplace_back(std::move(finalize));
      }
    }
      if(recovery_queue_enabled){
        const auto ranked=nvwa::b129RecoveryOrder(recovery_ranks,false);
        // A reserved slot is an actual first opportunity, not a larger budget.
        // The original deadline can still deny it; report that honestly.
        if(recovery_reserved_index<0&&!ranked.empty()&&ranked.front().z>=2.){
          auto& w=*recovery_work[ranked.front().index];
          w.reserved=true;recovery_reserved_index=int(w.si);
        }
        // First round: one actual attempt per candidate, farthest first.
        // If FAR_COUNT denies one path, an eligible metric path may still run.
        for(const auto& rank:ranked){
          auto& w=*recovery_work[rank.index];
          if(!run_far(w))run_metric(w);
        }
        // Second round: remaining paths ordered by measured support.
        // No new attempts after the original count/time gates close.
        for(const auto& rank:nvwa::b129RecoveryOrder(recovery_ranks,true)){
          auto& w=*recovery_work[rank.index];
          run_metric(w);
        }
        for(const auto& rank:ranked){
          if(recovery_work[rank.index]->attempt_order.empty())++recovery_candidates_unattempted;
          else ++recovery_candidates_attempted;
        }
        for(auto& finish:finalize_work)finish();
      }
      if(phase==0){std::vector<bool> debt;for(auto i:original_order)debt.push_back(deferred[i]);geometry_fair_.finish(debt);}
    } // primary and optional recovery phases
    // No references to phase-local data escape finalize(). The parent
    // stays intact through the ordinary CAD, tracking and association paths.
    int64_t far_elapsed_ns=0;
    bool far_stack_supported=false;
    // Reuse only this acquisition's exact child sample and its plane indices.
    // The parent holdout still excludes the sampled pixels independently.
    struct ChildGeometry {
      std::vector<Eigen::Vector3d> cloud;
      std::optional<nvwa::MeasuredCuboid> measured;
      bool competing_top=false;
    };
    std::array<ChildGeometry,2> child_geometry;
    const auto remeasure=[&](){
      if(!far_work){
        add(task.status[0],"b131_result",job.far_low_conf?"LOW_CONF_LOCAL_ONLY":job.far_target.parent<0?"NO_PARENT":
          !stack_enabled?"STACK_OR_GRAVITY_DISABLED":"PARENT_NOT_ELIGIBLE");
        return;
      }
      const auto& w=*far_work;
      const auto& parent=job.seg_frame.instances.at(w.si);
      const int color=parent.box.class_id;
      const int64_t start=steadyNs();
      const auto within=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL&&
        steadyNs()-start<4500000LL;};
      const auto depth_at=[&](int x,int y)->double{
        if(x<0||y<0||x>=int(d.width)||y>=int(d.height))return 0.;
        const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
        if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);return .001*v;}
        float v;std::memcpy(&v,ptr,4);return v;
      };
      const auto evaluate=[&]()->const char*{
        if(!within()||start-work_start>=21000000LL)return "BUDGET";
        // Fit both child masks on their own native depth, including a
        // competing TOP200 fit. Never split the parent at a synthetic seam.
        const int x0=std::max(1,int(std::ceil(parent.box.x1))),y0=std::max(1,int(std::ceil(parent.box.y1)));
        const cv::Rect bounds(x0,y0,int(std::ceil(parent.box.x2))-x0,int(std::ceil(parent.box.y2))-y0);
        cv::Mat used=cv::Mat::zeros(bounds.size(),CV_8UC1);
        const auto exclude=[&](const auto& points){
          for(const auto& s:points)if(bounds.contains(s.pixel))used.at<uint8_t>(s.pixel.y-y0,s.pixel.x-x0)=1;
        };
        exclude(w.samples);
        std::array<std::optional<nvwa::LocalCube>,2> children;
        if(job.local_layers){
          for(int j=0;j<2;++j){
            if(!within())return "BUDGET";
            const auto& layer=job.local_layers->at(j);
            if(layer.mask.size()!=size_t(im.width)*im.height)return "MASK_SIZE";
            const auto points=sample(layer,0);
            exclude(points);
            auto& saved=child_geometry[j];
            saved.cloud=nvwa::physicalCloud(points);
            const auto& cloud=saved.cloud;
            add(task.status[0],j?"b131_upper_points":"b131_lower_points",std::to_string(cloud.size()));
            if(cloud.size()<80||cloud.size()>1600)continue;
            const auto& planes=saved.measured.emplace(nvwa::measureVisibleEdges(cloud));
            if(!within())return "BUDGET";
            saved.competing_top=bool(nvwa::fitLocalCube(planes,cloud,.20,false,gravity_up));
            if(saved.competing_top)return "COMPETING_TOP";
            children[j]=nvwa::fitLocalCube(planes,cloud,.35,false,gravity_up);
          }
        }
        const bool contact=children[0]&&children[1]&&
          nvwa::physicalLayerContact(*children[0],*children[1],gravity_up);
        add(task.status[0],"b131_child_cad",cv::format("%d,%d",int(bool(children[0])),int(bool(children[1]))));
        add(task.status[0],"b131_child_contact",contact?"true":"false");
        if(children[0]&&children[1]&&!contact)return "CHILD_CONTACT";
        if(!within())return "BUDGET";
        auto fit=nvwa::b130StackPreview(w.samples,w.measured,gravity_up,w.full_mask,hsv,
          sx,sy,K,D,w.roi,color,depth_at,within);
        add(task.status[0],"b131_volume",fit.reason);
        add(task.status[0],"b131_iou",std::to_string(fit.evidence.iou));
        if(!within())return "BUDGET";
        if(fit.cells.size()!=2)return fit.reason;
        const bool local=nvwa::b131::agrees(job.far_children,job.zoom_seg,fit.boxes);
        for(int j=0;j<2;++j)if(children[j]&&
            (children[j]->center-fit.cells[j].center).norm()>.085)return "CHILD_CENTER";
        if(job.far_children.valid()&&!local)return "CHILD_PROJECTION";
        fit.evidence_mask=w.full_mask;
        // Check span on a shifted native grid, excluding all cloud-fit pixels.
        fit.evidence_samples=sample(parent,0,nullptr,&used);
        add(task.status[0],"b131_holdout_points",std::to_string(fit.evidence_samples.size()));
        const auto ev=nvwa::b130MeasureLayerEvidence(fit,color_raw,hsv,im.encoding=="rgb8",
          color,K,D,depth_at,within,job.far_band_step);
        if(!within())return "BUDGET";
        const bool seam=ev[0].extent.valid&&ev[1].extent.valid&&
          ev[0].face_axis==ev[1].face_axis&&ev[0].face_sign==ev[1].face_sign;
        double lateral=0.;
        if(contact){
          const Eigen::Vector3d delta=children[1]->center-children[0]->center;
          lateral=(delta-gravity_up*delta.dot(gravity_up)).norm();
        }
        add(task.status[0],"b131_offset_m",std::to_string(lateral));
        add(task.status[0],"b131_seam_both",seam?"true":"false");
        add(task.status[0],"b131_band_step",ev[0].seam.band_step||ev[1].seam.band_step?"true":"false");
        add(task.status[0],"b131_seam_hits",cv::format("%d,%d",ev[0].seam.hits,ev[1].seam.hits));
        add(task.status[0],"b131_extent_m",cv::format("%.4f,%.4f,%.4f,%.4f",
          ev[0].extent.width,ev[0].extent.height,ev[1].extent.width,ev[1].extent.height));
        // A uniform long panel can explain two nominal cubes perfectly.
        // Without a seam require measurable lateral displacement as well.
        if(!nvwa::b131::supportsLayers(seam,local,contact,lateral)){
          job.far_unsplit=job.zoom_mode==7;
          return "NO_LAYER_EVIDENCE";
        }
        if(job.zoom_mode!=7)return "SHADOW_SUPPORTED";
        for(int j=0;j<2;++j){
          const auto& c=fit.cells[j];
          Status row;row.name="b54/inferred_display/"+std::to_string(w.si);
          row.hardware_id=im.header.frame_id;row.message="B131_CURRENT_STACK_DISPLAY_ONLY";
          add(row,"b130_stack_layer",std::to_string(j+1));add(row,"b130_stack_source","B131_RAW_PARENT");
          add(row,"b131_parent",std::to_string(w.si));
          add(row,"b131_evidence",seam?"SEAM_AND_SPANS":"LOCAL_PAIR_AND_CONTACT");
          add(row,"top_candidate","false");add(row,"physical_top","false");add(row,"up","UNKNOWN");
          add(row,"size_status","NOT_MEASURED");add(row,"inferred","true");
          WeightedRow cell;cell.row=task.status.size();cell.seg_index=w.si;
          cell.cube=c;cell.shown_cube=c;cell.inferred=true;cell.b130_layer=j;
          cell.b130_layer_partial=seam;
          auto& o=cell.observation;o.box=fit.boxes[j];o.depth=c.center.z();o.cls.id=color;
          o.center={c.center.x(),c.center.y(),c.center.z()};o.has_center=true;o.edge=.35;
          o.observed_color=color;o.veto_top=true;o.mixed=false;
          weighted.push_back(std::move(cell));task.status.push_back(std::move(row));
        }
        return "PREVIEW_QUEUED";
      };
      const char* reason="EXCEPTION";
      try{reason=evaluate();}catch(const cv::Exception&){reason="CV_EXCEPTION";}
      far_elapsed_ns=steadyNs()-start;
      far_stack_supported=std::string(reason)=="PREVIEW_QUEUED"||std::string(reason)=="SHADOW_SUPPORTED";
      add(task.status[0],"b131_result",reason);
      add(task.status[0],"b131_ms",std::to_string(far_elapsed_ns*1e-6));
    };
    // Verify up to three disjoint pairs within the shared geometry deadline.
    // Pair results reach the current tower preview without modifying the raw detections.
    if(job.targeted()&&job.pair_search.valid()){
      const auto started=steadyNs();
      // Share the remaining frame deadline with the measured pair. An
      // independent per-pair cutoff can discard a valid fit while the
      // acquisition still has geometry time available.
      const auto within=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL;};
      const auto pair_depth=[&](int x,int y)->double{
        if(x<0||y<0||x>=int(d.width)||y>=int(d.height))return 0.;
        const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
        if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);return .001*v;}
        float v;std::memcpy(&v,ptr,4);return v;
      };
      std::function<double(const nvwa::PhysicalSample&,int)> temporal_depth,moving_depth;
      std::string pair_depth_state="DISABLED";
      const char* static_depth_mode=std::getenv("B132_STATIC_PAIR_DEPTH");
      const char* moving_depth_mode=std::getenv("B132_MOVING_PAIR_DEPTH");
      const bool static_enabled=static_depth_mode&&std::string_view(static_depth_mode)=="1";
      const bool moving_enabled=moving_depth_mode&&std::string_view(moving_depth_mode)=="1";
      if(job.zoom_mode==7&&(static_enabled||moving_enabled)){
        if(!job.local_layers)pair_depth_state="NO_PAIR";
        else if(depth_delta!=0||info_delta!=0||job.rgbd.cached_calibration)pair_depth_state="RGBD_NOT_CURRENT";
        else if(!within())pair_depth_state="TIME_BUDGET";
        else{
          const auto recent=pair_depth_history_[0];
          const auto older=pair_depth_history_[1];
          pair_depth_history_={PairDepthFrame{job.sequence,job.rgbd.calibration_epoch,job.stamp_ns,depth,
              job.local_layers,track_pose,world&&reference_motion_valid},recent};
          const auto compatible=[&](const PairDepthFrame& h){
            return h.depth&&h.layers&&h.epoch==job.rgbd.calibration_epoch&&
              h.depth->width==d.width&&h.depth->height==d.height&&h.depth->encoding==d.encoding&&
              h.depth->header.frame_id==d.header.frame_id&&!h.depth->is_bigendian&&
              h.depth->step>=size_t(d.width)*bytes&&h.depth->data.size()>=size_t(h.depth->step)*d.height;
          };
          const auto read_depth=[bytes](const Image& source,int x,int y){
            const auto* ptr=source.data.data()+size_t(y)*source.step+size_t(x)*bytes;
            if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);return .001*v;}
            float v;std::memcpy(&v,ptr,4);return double(v);
          };
          if(!compatible(recent)||!compatible(older))pair_depth_state="HISTORY_INCOMPLETE";
          else if(!world||!reference_motion_valid||!recent.motion_valid||!older.motion_valid)
            pair_depth_state="MOTION_UNKNOWN";
          else if(!nvwa::b132::pairDepthSequenceGapsAllowed(job.sequence,recent.sequence,older.sequence))
            pair_depth_state="SEQUENCE_GAP";
          else if(!nvwa::b132::consecutivePairDepthFrames(job.stamp_ns,recent.stamp,older.stamp))
            pair_depth_state="TIME_GAP";
          else if(!nvwa::b132::pairDepthCameraStationary(track_pose,recent.reference_pose)||
                  !nvwa::b132::pairDepthCameraStationary(track_pose,older.reference_pose)){
            pair_depth_state="CAMERA_MOVING";
            if(moving_enabled&&nvwa::b132::pairDepthMotionBounded(track_pose,recent.reference_pose)&&
               nvwa::b132::pairDepthMotionBounded(track_pose,older.reference_pose)&&
               nvwa::b132::compatiblePairDepthLayers(*job.local_layers,*recent.layers,int(d.width),int(d.height))&&
               nvwa::b132::compatiblePairDepthLayers(*job.local_layers,*older.layers,int(d.width),int(d.height))&&
               depth_projection){
              const int width=int(d.width),height=int(d.height);
              moving_depth=[recent,older,camera=*depth_projection,track_pose,width,height,read_depth](
                  const nvwa::PhysicalSample& sample,int layer){
                const auto& p=sample.point;
                const auto previous_depth=[&](const PairDepthFrame& frame){
                  return nvwa::b132::reprojectPairDepth({p.x(),p.y(),p.z()},sample.pixel.x,sample.pixel.y,layer,
                    *frame.layers,width,height,camera,track_pose,frame.reference_pose,
                    [&](int x,int y){return read_depth(*frame.depth,x,y);});
                };
                return nvwa::b132::staticPairDepthMedian(p.z(),previous_depth(recent),previous_depth(older));
              };
              pair_depth_state="MOTION_ALIGNED_READY";
            }
          }else if(!static_enabled)pair_depth_state="STATIONARY";
          else if(!nvwa::b132::sameStaticPairMasks(*job.local_layers,*recent.layers,int(d.width),int(d.height))||
                  !nvwa::b132::sameStaticPairMasks(*job.local_layers,*older.layers,int(d.width),int(d.height)))
            pair_depth_state="MASK_MISMATCH";
          else if(!within())pair_depth_state="TIME_BUDGET";
          else{
            bool same_surface=true;
            for(size_t k=0;k<2;++k){
              int eligible=0,consistent=0;
              const auto& b=job.local_layers->at(k).box;
              for(double dy:{.20,.35,.50,.65,.80})for(double dx:{.20,.35,.50,.65,.80}){
                const int x=int(b.x1+dx*(b.x2-b.x1)),y=int(b.y1+dy*(b.y2-b.y1));
                if(x<0||y<0||x>=int(d.width)||y>=int(d.height))continue;
                const size_t i=size_t(y)*d.width+x;
                if(!job.local_layers->at(k).mask[i]||!recent.layers->at(k).mask[i]||
                   !older.layers->at(k).mask[i]||job.local_layers->at(1-k).mask[i]||
                   recent.layers->at(1-k).mask[i]||older.layers->at(1-k).mask[i])continue;
                ++eligible;
                const double z=pair_depth(x,y),z1=read_depth(*recent.depth,x,y),z2=read_depth(*older.depth,x,y);
                if(z>=1.5&&z<=4.&&z1>=1.5&&z1<=4.&&z2>=1.5&&z2<=4.&&
                   std::abs(z-z1)<=.090&&std::abs(z-z2)<=.090)++consistent;
              }
              if(eligible<6||consistent*4<eligible*3)same_surface=false;
            }
            if(!same_surface)pair_depth_state="DEPTH_SURFACE_MISMATCH";
            else{
              temporal_depth=[&,recent,older,read_depth](const nvwa::PhysicalSample& sample,int k){
                const int x=sample.pixel.x,y=sample.pixel.y;
                const double current=sample.point.z();
                const size_t i=size_t(y)*d.width+x;
                if(!job.local_layers->at(k).mask[i]||job.local_layers->at(1-k).mask[i]||
                   !recent.layers->at(k).mask[i]||!older.layers->at(k).mask[i]||
                   recent.layers->at(1-k).mask[i]||older.layers->at(1-k).mask[i])return current;
                return nvwa::b132::staticPairDepthMedian(current,read_depth(*recent.depth,x,y),
                  read_depth(*older.depth,x,y));
              };
              pair_depth_state="ACTIVE";
            }
          }
        }
      }
      // Preserve ROI keypoints. Select the mask scale once, before any
      // fitting/holdout decisions, and use it for every retry.
      const auto& raw_masks=job.seg_frame.instances;
      const int lo=job.pair_search.lower,hi=job.pair_search.upper;
      const bool native_pair=job.zoom_mode==7&&job.local_layers&&lo>=0&&hi>=0&&
        size_t(std::max(lo,hi))<raw_masks.size()&&depth_delta==0&&info_delta==0&&
        !job.rgbd.cached_calibration&&within()&&
        (job.pair_crop_masks[0]>=0||job.pair_crop_masks[1]>=0)&&
        nvwa::b132::preferNativePair(raw_masks[lo],raw_masks[hi],job.pairMask(0),job.pairMask(1),
          int(d.width),int(d.height),K.at<double>(1,1),pair_depth);
      add(task.status[0],"b132_pair_native_consensus",native_pair?"true":"false");
      nvwa::b131::PairAudit audit;
      const auto evaluate_pair=[&](nvwa::b131::PairAudit& report,bool fixed_grid,bool motion_retry=false)->const char*{
        if(job.zoom_mode!=7&&!job.crop_pass)return "PAIR_NO_CROP";
        if(!job.hasPairMasks())return "PAIR_NO_INPUT";
        if(!stack_enabled)return "PAIR_STACK_DISABLED";
        if(!within())return "PAIR_BUDGET";
        std::array<nvwa::PoseBox,2> det;
        for(int k=0;k<2;++k){
          if((job.zoom_mode!=7||k==1)&&(!job.seg_roi[k]||job.far_corners[k]<4))
            return "PAIR_KPT_MISSING";
          det[k]=job.seg_roi[k].value_or(job.pairMask(k).box);
        }
        const auto pair_sample=[&](const nvwa::SegInstance& mask,int stride){
          return sample(mask,stride,nullptr,nullptr,fixed_grid);
        };
        const bool training_depth_only=motion_retry||(job.zoom_mode==7&&
          nvwa::b131::pairCornerCount(det[0])<nvwa::b131::minimumPairCorners(0,true));
        return nvwa::b131::checkPair(native_pair?raw_masks[lo]:job.pairMask(0),
          native_pair?raw_masks[hi]:job.pairMask(1),det,color_raw,hsv,im.encoding=="rgb8",
          K,D,gravity_up,pair_sample,pair_depth,within,job.far_band_step,report,&job.verified_pair,
          job.zoom_mode==7&&gravity_assumed,job.zoom_mode==7,
          !fixed_grid&&job.zoom_mode==7&&std::getenv("B132_LAYER_YAW")&&std::string_view(std::getenv("B132_LAYER_YAW"))=="1",
          motion_retry?moving_depth:temporal_depth,training_depth_only);
      };
      const char* verdict="PAIR_ERROR";
      const char* grid_retry="NOT_RUN";
      const char* motion_retry="NOT_RUN";
      try{verdict=evaluate_pair(audit,false);}catch(const std::exception&){verdict="PAIR_ERROR";}
      // A retry may use the spare single-pair budget. Other towers keep
      // their primary measurement opportunity.
      if(job.zoom_mode==7&&!job.verified_pair&&!job.second_pair_search.valid()&&!job.third_pair_search.valid()&&
         (nvwa::b131::retryPairWithFixedGrid(verdict)||nvwa::b132::retryNativeStructure(native_pair,verdict))){
        const auto retry=[&](bool motion)->const char*{
          if(!within()||steadyNs()-work_start>=19000000LL)return "PAIR_BUDGET";
          nvwa::b131::PairAudit retry_audit;
          try{
            const char* result=evaluate_pair(retry_audit,!motion,motion);
            if(motion){
              pair_depth_state="MOTION_ALIGNED_RETRY";
              add(task.status[0],"b132_pair_motion_depth_samples",
                cv::format("%d,%d",retry_audit.temporal_samples[0],retry_audit.temporal_samples[1]));
            }
            if(job.verified_pair){verdict=result;audit=retry_audit;}
            return result;
          }catch(const std::exception&){return "PAIR_ERROR";}
        };
        if(moving_depth&&nvwa::b131::retryPairWithFixedGrid(verdict))motion_retry=retry(true);
        if(!job.verified_pair)grid_retry=retry(false);
      }
      auto& row=task.status[0];
      add(row,"b132_pair_static_depth_state",pair_depth_state);
      add(row,"b132_pair_fixed_grid_retry",grid_retry);
      add(row,"b132_pair_motion_depth_retry",motion_retry);
      add(row,"b131_pair_indices",cv::format("%d,%d",job.pair_search.lower,job.pair_search.upper));
      const auto mask_source=[&](int k){
        if(native_pair)return "RAW_SEG";
        if(job.pair_crop_masks[k]>=0)return "CROP_SEG";
        const int index=k?job.pair_search.upper:job.pair_search.lower;
        return size_t(index)<job.seg_frame.instances.size()?"RAW_SEG":"WEAK_SEG";
      };
      add(row,"b131_pair_masks_source",cv::format("%s,%s",mask_source(0),mask_source(1)));
      add(row,"b131_pair_roi",cv::format("%s,%s",job.local_roi_state[0],job.local_roi_state[1]));
      if(std::string_view(verdict)=="PAIR_REFIT_HOLDOUT_OR_KPT"){
        add(row,"b132_last_failed_layer",audit.rejected_layer==0?"LOWER":"UPPER");
        add(row,"b132_last_failed_check",audit.rejected_support<.78?
          (audit.rejected_corners<4?"DEPTH_AND_KPT":"DEPTH"):"KPT");
      }
      add(row,"b132_pair_static_depth_samples",cv::format("%d,%d",audit.temporal_samples[0],audit.temporal_samples[1]));
      add(row,"b132_pair_current_depth_support",cv::format("%.4f,%.4f",audit.raw_support[0],audit.raw_support[1]));
      add(row,"b131_pair_train",cv::format("%d,%d",audit.train[0],audit.train[1]));
      add(row,"b131_pair_held",cv::format("%d,%d",audit.held[0],audit.held[1]));
      add(row,"b131_pair_corners",cv::format("%d,%d",audit.corners[0],audit.corners[1]));
      add(row,"b131_pair_support",cv::format("%.4f,%.4f",audit.support[0],audit.support[1]));
      add(row,"b131_pair_single",std::to_string(audit.single));
      add(row,"b131_pair_top",std::to_string(audit.top));
      add(row,"b131_pair_volume_trials",std::to_string(audit.volume_trials));
      add(row,"b132_pair_pose_hypotheses",std::to_string(audit.pose_hypotheses));
      add(row,"b132_pair_local_contact_axis",audit.local_contact_axis?"true":"false");
      add(row,"b132_pair_candidate_count",std::to_string(1+int(job.second_pair_search.valid())+int(job.third_pair_search.valid())));
      add(row,"b131_pair_volume_reason",audit.volume_reason);
      add(row,"b132_pair_lower_confirmation",!job.verified_pair?"NONE":
        audit.lower_measured_without_corners?"MEASURED_FACE_AND_SEAM":
        audit.lower_seam_confirmed?"RGBD_SEAM":"KEYPOINTS");
      add(row,"b131_child_contact",audit.contact?"true":"false");
      add(row,"b131_seam_both",audit.seam?"true":"false");
      add(row,"b131_pair_contact_refit",audit.contact_refit?"true":"false");
      add(row,"b131_pair_independent_fit_missing",audit.independent_fit_missing?"true":"false");
      add(row,"b131_result",job.zoom_mode==7&&job.verified_pair?"CURRENT_RGBD_PAIR":verdict);
      add(row,"b131_ms",std::to_string((steadyNs()-started)*1e-6));
      for(int position=0;position<2;++position){
        const int extra=job.third_pair_search.valid()?((position+int(job.sequence%2))%2):position;
        const auto& secondary=extra?job.third_pair_search:job.second_pair_search;
        const auto& observations=extra?job.third_pair_roi:job.second_pair_roi;
        auto& verified=extra?job.third_verified_pair:job.second_verified_pair;
        const std::string prefix=extra?"b131_third_pair_":"b131_second_pair_";
        if(!secondary.valid())continue;
        const auto& lower=job.seg_frame.instances.at(secondary.lower);
        const auto& upper=job.seg_frame.instances.at(secondary.upper);
        const char* result="PAIR_KPT_MISSING";
        if(stack_enabled&&(observations[0]||job.zoom_mode==7)&&observations[1]){
          const auto second_started=steadyNs();
          const auto second_budget=within;
          nvwa::b131::PairAudit second_audit;
          try{
            result=nvwa::b131::checkPair(lower,upper,{{observations[0].value_or(lower.box),*observations[1]}},
              color_raw,hsv,im.encoding=="rgb8",K,D,gravity_up,sample,pair_depth,second_budget,
              job.far_band_step,second_audit,&verified,
              job.zoom_mode==7&&gravity_assumed,job.zoom_mode==7);
          }catch(const std::exception&){result="PAIR_ERROR";}
          add(row,prefix+"volume_trials",std::to_string(second_audit.volume_trials));
          add(row,prefix+"pose_hypotheses",std::to_string(second_audit.pose_hypotheses));
          add(row,prefix+"local_contact_axis",second_audit.local_contact_axis?"true":"false");
          add(row,prefix+"volume_reason",second_audit.volume_reason);
          add(row,prefix+"support",cv::format("%.4f,%.4f",second_audit.support[0],second_audit.support[1]));
          add(row,prefix+"corners",cv::format("%d,%d",second_audit.corners[0],second_audit.corners[1]));
          add(row,prefix+"ms",std::to_string((steadyNs()-second_started)*1e-6));
        }
        add(row,prefix+"indices",cv::format("%d,%d",secondary.lower,secondary.upper));
        add(row,prefix+"result",result);
      }
    }
    if(job.zoom_mode==7&&!job.pair_search.valid())remeasure();
    // A truncated parent must not veto a separately observed child. Test
    // local masks against native RGB-D, not against a nominal 700 mm extent.
    // Results use the established inferred-only dedup/display channel.
    const auto remeasureLocal=[&](){
      const auto* layers=job.local_layers?job.local_layers.get():job.local_novel.get();
      if(!layers||far_stack_supported)return;
      const int64_t started=steadyNs();
      const auto within=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL&&
        far_elapsed_ns+steadyNs()-started<4500000LL;};
      int attempted=0,queued=0;
      // A new Seg-only fallback cannot consume the matched child's time first.
      const bool upper_first=job.seg_roi[0]&&job.far_pose[1]>=0;
      for(int slot=0;slot<2;++slot){
        const int j=upper_first?1-slot:slot;
        const auto& layer=layers->at(j);
        if(layer.mask.size()!=size_t(im.width)*im.height)continue;
        const int cls=layer.box.class_id;
        if(cls<0||cls>2)continue;
        Status audit;audit.name="b54/b131_local/"+std::to_string(j);
        audit.hardware_id=im.header.frame_id;audit.level=Status::OK;
        add(audit,"b131_local_source",job.local_layers?"CHILD_MASK":"NOVEL_MASK");
        add(audit,"b131_local_class",std::to_string(cls));
        add(audit,"b131_local_roi",job.local_roi_state[j]);
        add(audit,"b131_local_decode",job.local_roi_decode[j]);
        add(audit,"b131_local_kpts",std::to_string(job.far_corners[j]));
        const auto& box=layer.box;
        add(audit,"b131_local_box",cv::format("%.2f,%.2f,%.2f,%.2f",box.x1,box.y1,box.x2,box.y2));
        std::optional<nvwa::LocalCube> accepted;
        bool partial=false,volume=false;
        std::string source="NONE",reason="BUDGET";
        try{
          if(within()&&steadyNs()-work_start<21000000LL){
            ++attempted;
            auto& saved=child_geometry[j];
            add(audit,"b131_local_reused",saved.measured?"true":"false");
            if(!saved.measured)saved.cloud=nvwa::physicalCloud(sample(layer,0));
            const auto& cloud=saved.cloud;
            add(audit,"b131_local_points",std::to_string(cloud.size()));
            reason="POINT_COUNT";
            if(cloud.size()>=80&&cloud.size()<=1600&&within()){
              std::vector<double> depths;depths.reserve(cloud.size());
              for(const auto& v:cloud)depths.push_back(v.z());
              auto middle=depths.begin()+depths.size()/2;std::nth_element(depths.begin(),middle,depths.end());
              const double z=*middle;
              add(audit,"b131_local_z_m",std::to_string(z));
              reason="RANGE";
              if(z>=1.5&&z<=4.&&within()){
                cv::Mat native(int(im.height),int(im.width),CV_8UC1,const_cast<uint8_t*>(layer.mask.data()));
                const cv::Rect roi=(cv::boundingRect(native)+cv::Size(12,12)-cv::Point(6,6))&
                  cv::Rect(0,0,int(im.width),int(im.height));
                // Independent native-mask geometry evaluates both physical
                // sizes. No assumed nominal layer split or parent height.
                const bool material=cls<2&&roi.area()>0&&zoomMaterial(im,layer);
                bool competing=saved.competing_top;
                reason=material?"NO_MASK_FIT":"MATERIAL";
                if(material&&within()){
                  const auto fit=nvwa::previewFarMaskCube(cloud,native,K,D,roi,false);
                  reason=fit.reason;
                  add(audit,"b131_local_mask_fit",fit.reason);
                  add(audit,"b131_local_quad_iou",std::to_string(fit.quad_iou));
                  add(audit,"b131_local_350",fit.base_reason);
                  add(audit,"b131_local_200",fit.top_reason);
                  competing=competing||fit.reason=="AMBIGUOUS_SIZE"||
                    (fit.cube&&std::abs(fit.cube->edge-.20)<.01);
                  if(fit.cube&&std::abs(fit.cube->edge-.35)<.01&&within()){
                    nvwa::b130_pnp::Solid solid;solid.center=fit.cube->center;
                    solid.axes=fit.cube->axes;solid.edge=fit.cube->edge;
                    const auto ev=nvwa::b130_pnp::evaluate(solid,cloud);
                    add(audit,"b131_local_support",std::to_string(ev.support));
                    add(audit,"b131_local_foreign",std::to_string(ev.foreign));
                    add(audit,"b131_local_free",std::to_string(ev.free));
                    if(ev.valid||ev.partial){accepted=fit.cube;partial=ev.span;volume=ev.valid;source="LOCAL_NATIVE_MASK";}
                    else reason="DEPTH_CONFLICT";
                  }
                }
                const int pi=job.far_pose[j];
                const auto* pose=pi>=0&&size_t(pi)<job.zoom_pose.size()?&job.zoom_pose[size_t(pi)]:
                  job.seg_roi[j]?&*job.seg_roi[j]:nullptr;
                if(job.seg_roi[j]&&(!material||competing)){
                  accepted.reset();reason=competing?"COMPETING_TOP":"MATERIAL";
                }else if(!accepted&&job.seg_roi[j]&&job.far_corners[j]<3){
                  reason="TOO_FEW_POINTS";
                }else if(!accepted&&pnp_enabled&&pose&&within()){
                  if(!saved.measured)saved.measured=nvwa::measureVisibleEdges(cloud);
                  const auto& measured=*saved.measured;
                  if(within()){
                    cv::Mat small;cv::resize(native,small,hsv.size(),0,0,cv::INTER_NEAREST);
                    const auto fit=nvwa::b130_pnp::recover(*pose,cls,cloud,measured,
                      small,hsv,K,D,int(im.width),int(im.height),sx,sy,within);
                    reason=fit.reason;add(audit,"b131_local_pnp",fit.reason);
                    add(audit,"b131_local_best_support",std::to_string(fit.best_support));
                    add(audit,"b131_local_depth_pass",std::to_string(fit.depth_pass));
                    add(audit,"b131_local_mask_pass",std::to_string(fit.mask_pass));
                    if(fit.cube){accepted=fit.cube;partial=fit.partial;volume=fit.volume;
                      source=job.seg_roi[j]?"LOCAL_SEG_ROI_RGBD":"LOCAL_PNP_RGBD";}
                  }
                }
              }
            }
          }
        }catch(const cv::Exception&){reason="CV_EXCEPTION";accepted.reset();}
        if(!within()){accepted.reset();reason="BUDGET";}
        if(accepted){
          reason=job.zoom_mode==7?"PREVIEW_QUEUED":"SHADOW_SUPPORTED";
          if(job.zoom_mode==7){
            auto c=*accepted;c.inferred=true;c.size_status=nvwa::CadSizeStatus::NOT_MEASURED;
            const size_t si=job.seg_frame.instances.size()+64+size_t(j);
            Status row;row.name="b54/inferred_display/"+std::to_string(si);
            row.hardware_id=im.header.frame_id;row.level=Status::OK;row.message="B131_LOCAL_RGBD_DISPLAY_ONLY";
            add(row,"b131_local_index",std::to_string(j));
            add(row,"b131_local_roi",job.local_roi_state[j]);
            add(row,"b131_local_source",source);add(row,"b131_local_result",reason);
            add(row,"top_candidate","false");add(row,"physical_top","false");add(row,"up","UNKNOWN");
            add(row,"size_status","NOT_MEASURED");add(row,"inferred","true");
            WeightedRow cell;cell.row=task.status.size();cell.seg_index=si;
            cell.cube=c;cell.shown_cube=c;cell.inferred=true;cell.current_raw_mask=false;
            if(job.local_layers)cell.b131_child_parent=job.far_target.parent;
            cell.b130_pnp_preview=true;cell.b130_pnp_partial=partial;cell.b130_pnp_volume=volume;
            auto& o=cell.observation;o.box=std::array<double,4>{box.x1,box.y1,box.x2,box.y2};
            o.depth=c.center.z();o.cls.id=cls;o.center=std::array<double,3>{c.center.x(),c.center.y(),c.center.z()};
            o.has_center=true;o.edge=c.edge;o.observed_color=cls<2?cls:-1;o.veto_top=cls<2;o.mixed=false;
            weighted.push_back(std::move(cell));task.status.push_back(std::move(row));++queued;
          }
        }
        add(audit,"b131_local_result",reason);task.status.push_back(std::move(audit));
      }
      far_elapsed_ns+=steadyNs()-started;
      add(task.status[0],"b131_local_attempts",std::to_string(attempted));
      add(task.status[0],"b131_local_queued",std::to_string(queued));
      add(task.status[0],"b131_local_total_ms",std::to_string(far_elapsed_ns*1e-6));
    };
    if(job.zoom_mode==7&&!job.pair_search.valid())remeasureLocal();
    // Independent current-frame material proposals. This is the same input
    // route as the offline colour experiment, not a retry of failed YOLO CAD.
    // Keep detector instances, their associations, and ordinary CAD untouched.
    if(material_stack_enabled&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL){
      const auto started=steadyNs();
      const auto within=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL&&far_elapsed_ns+steadyNs()-started<6500000LL;};
      const auto depth_at=[&](int x,int y)->double{
        if(x<0||y<0||x>=int(d.width)||y>=int(d.height))return 0.;
        const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
        if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);return .001*v;}
        float v;std::memcpy(&v,ptr,4);return double(v);
      };
      try{
        cv::Mat small_rgb,small_hsv;
        const int sw=std::min(640,int(im.width));
        const int sh=std::max(1,int(std::lround(double(sw)*im.height/im.width)));
        cv::resize(color_raw,small_rgb,cv::Size(sw,sh),0.,0.,cv::INTER_AREA);
        cv::cvtColor(small_rgb,small_hsv,im.encoding=="rgb8"?cv::COLOR_RGB2HSV:cv::COLOR_BGR2HSV);
        std::array<std::vector<nvwa::B130MaterialRegion>,2> regions;
        struct PendingSeamEvidence {
          int color;
          size_t first_row;
          nvwa::B130StackPreview fit;
        };
        std::vector<PendingSeamEvidence> pending_seams;
        for(int color=0;color<2;++color){
          const bool scan=within();
          const auto t=steadyNs();
          if(scan){
            regions[color]=nvwa::b130MaterialRegions(small_hsv,color,stack_top_exclusion,material_v2&&color==1);
            if(material_v2&&color==1&&regions[color].empty()&&within())
              regions[color]=nvwa::b130MaterialRegions(small_hsv,color,stack_top_exclusion,false);
          }
          if(capture_detail){
            Status scan_row;scan_row.name="b54/b130_scan/"+std::to_string(color);
            scan_row.message=scan?"SCANNED":"BUDGET_BEFORE_SCAN";
            add(scan_row,"color",std::to_string(color));
            add(scan_row,"regions",std::to_string(regions[color].size()));
            add(scan_row,"ms",cv::format("%.4f",(steadyNs()-t)*1e-6));
            task.status.push_back(std::move(scan_row));
          }
        }
        material_stack_regions=regions[0].size()+regions[1].size();
        // Round-robin colours, largest region first within each colour.
        // At most four attempts; no historical pose is used as a measurement.
        const int first_color=int(job.sequence&1u);
        for(size_t rank=0;rank<3;++rank)for(int offset=0;offset<2;++offset){
          const int color=(first_color+offset)%2;
          if(rank>=regions[color].size())continue;
          if(!within()||material_stack_attempts>=4){
            ++stack_budget_skips;
            if(capture_detail){
              const auto& reg=regions[color][rank];
              Status skip;skip.name="b54/b130_material_skip/"+std::to_string(color)+"/"+std::to_string(rank);
              skip.message=material_stack_attempts>=4?"COUNT":"BUDGET";
              add(skip,"color",std::to_string(color));add(skip,"rank",std::to_string(rank));
              add(skip,"bbox_small",cv::format("%d,%d,%d,%d",reg.box.x,reg.box.y,reg.box.width,reg.box.height));
              add(skip,"area_small_px",std::to_string(reg.area));task.status.push_back(std::move(skip));
            }
            continue;
          }
          const size_t si=job.seg_frame.instances.size()+material_stack_attempts;
          ++material_stack_attempts;++stack_attempts;
          const auto& region=regions[color][rank];
          const auto region_start=steadyNs();
          auto fit=nvwa::b130MaterialStackPreview(region,small_hsv,int(im.width),int(im.height),K,D,gravity_up,depth_at,within,evidence_v5);
          Status audit;audit.name="b54/b130_material/"+std::to_string(si);
          audit.hardware_id=im.header.frame_id;audit.level=Status::OK;
          audit.message=fit.reason;
          add(audit,"color",std::to_string(color));
          add(audit,"area_small_px",std::to_string(region.area));
          if(capture_detail){
            add(audit,"rank",std::to_string(rank));
            add(audit,"bbox_small",cv::format("%d,%d,%d,%d",region.box.x,region.box.y,region.box.width,region.box.height));
            add(audit,"sampled",std::to_string(fit.sampled));add(audit,"valid",std::to_string(fit.valid));
            add(audit,"planes",std::to_string(fit.planes));add(audit,"rays",std::to_string(fit.rays));
            add(audit,"median_z_m",cv::format("%.6f",fit.median_z));
            add(audit,"height_m",cv::format("%.6f",fit.height));
            add(audit,"attempt_ms",cv::format("%.4f",(steadyNs()-region_start)*1e-6));
          }
          add(audit,"b130_stack_trials",std::to_string(fit.trials));
          add(audit,"b130_stack_iou",cv::format("%.4f",fit.evidence.iou));
          add(audit,"b130_stack_support",cv::format("%.4f",fit.evidence.support));
          add(audit,"b130_stack_free",cv::format("%.4f",fit.evidence.free));
          const bool accepted=fit.cells.size()==2&&within();
          add(audit,"accepted",accepted?"true":"false");
          task.status.push_back(std::move(audit));
          if(!accepted)continue;
          ++material_stack_pairs;
          const size_t first_row=weighted.size();
          for(int j=0;j<2;++j){
            const auto& c=fit.cells[j];
            Status row;row.name="b54/inferred_display/"+std::to_string(si);
            row.level=Status::OK;row.hardware_id=im.header.frame_id;row.message="B130_MATERIAL_STACK_DISPLAY_ONLY";
            add(row,"b130_stack_layer",std::to_string(j+1));add(row,"b130_stack_source","OPENCV_MATERIAL_COMPONENT");
            add(row,"top_candidate","false");add(row,"physical_top","false");add(row,"up","UNKNOWN");
            add(row,"size_status","NOT_MEASURED");add(row,"inferred","true");
            add(row,"b130_stack_center_m",cv::format("%.5f,%.5f,%.5f",c.center.x(),c.center.y(),c.center.z()));
            WeightedRow cell;cell.row=task.status.size();cell.seg_index=si;
            cell.cube=c;cell.shown_cube=c;cell.inferred=true;cell.current_raw_mask=false;cell.b130_layer=j;
            auto& o=cell.observation;o.box=fit.boxes[j];o.depth=c.center.z();o.cls.id=color;
            o.center={c.center.x(),c.center.y(),c.center.z()};o.has_center=true;o.edge=.35;
            o.observed_color=color;o.veto_top=true;o.mixed=false;
            weighted.push_back(std::move(cell));task.status.push_back(std::move(row));++stack_queued;
          }
          if(evidence_v5)pending_seams.push_back({color,first_row,std::move(fit)});
        }
        // First let both colours compete for the unchanged stack-solver budget.
        // Extra independent measurements cannot starve the second colour.
        const auto seam_start=steadyNs();
        const auto seam_budget=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL&&
          steadyNs()-seam_start<1800000LL;};
        for(auto& pending:pending_seams){
          if(!seam_budget()||seam_attempts>=2){
            ++seam_budget_skips;
            for(size_t j=0;j<2;++j)add(task.status[weighted[pending.first_row+j].row],"b130_seam_result","BUDGET");
            continue;
          }
          ++seam_attempts;
          try{
            const auto independent=nvwa::b130MeasureLayerEvidence(pending.fit,color_raw,small_hsv,im.encoding=="rgb8",
              pending.color,K,D,depth_at,seam_budget,job.zoom_mode==7&&job.far_band_step);
            for(size_t j=0;j<2;++j){
              auto& w=weighted[pending.first_row+j];auto& row=task.status[w.row];
              const auto& e=independent[j];
              w.b130_layer_partial=e.extent.valid;
              if(e.seam.band_step)add(row,"b131_band_step","true");
              if(w.b130_layer_partial)++seam_supported_layers;
              add(row,"b130_seam_result",e.extent.valid?"CURRENT_PARTIAL":e.seam.valid?"SIZE_OR_POINTS":"NO_SUPPORTED_SEAM");
              if(capture_detail){
                add(row,"b130_seam_hits",std::to_string(e.seam.hits));
                add(row,"b130_seam_offset_px",std::to_string(e.seam.offset));
                add(row,"b130_seam_strength",cv::format("%.3f",e.seam.strength));
                add(row,"b130_seam_control",cv::format("%.3f",e.seam.control));
                add(row,"b130_seam_face",cv::format("%d,%d",e.face_axis,e.face_sign));
                add(row,"b130_seam_points",std::to_string(e.extent.points));
                add(row,"b130_seam_width_m",cv::format("%.5f",e.extent.width));
                add(row,"b130_seam_height_m",cv::format("%.5f",e.extent.height));
              }
            }
          }catch(const cv::Exception&){
            for(size_t j=0;j<2;++j)add(task.status[weighted[pending.first_row+j].row],"b130_seam_result","CV_EXCEPTION");
          }
        }
        if(!pending_seams.empty())seam_elapsed_ns=steadyNs()-seam_start;
      }catch(const cv::Exception&){add(task.status[0],"b130_material_exception","CV_EXCEPTION");}
      stack_elapsed_ns+=steadyNs()-started;
    }else if(material_stack_enabled){
      ++stack_budget_skips;
      if(capture_detail)add(task.status[0],"b130_material_skip_reason","FRAME_BUDGET_OR_EXPIRED");
    }
    for(auto& solve:stack_work)solve();
    // At most two extra candidates, after all legacy and material work.
    // The 24ms frame deadline is unchanged; the 3.2ms allowance is cooperative.
    if(!pnp_work.empty()){
      const auto started=steadyNs();
      const auto within=[&](){return fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL&&steadyNs()-started<3200000LL;};
      std::stable_sort(pnp_work.begin(),pnp_work.end(),[](const auto& a,const auto& b){return a.w->z>b.w->z;});
      // One far candidate first, then a different class when available.
      if(pnp_work.size()>2)for(size_t i=1;i<pnp_work.size();++i)
        if(pnp_work[i].cls!=pnp_work[0].cls){std::swap(pnp_work[1],pnp_work[i]);break;}
      for(const auto& p:pnp_work){
        if(pnp_attempts>=2||!within()){
          ++pnp_budget_skips;add(task.status[p.row],"b130_pnp_result","BUDGET");continue;
        }
        ++pnp_attempts;
        try{
          const auto& w=*p.w;
          const auto fit=nvwa::b130_pnp::recover(job.pose_boxes[size_t(p.pi)],p.cls,w.points,w.measured,
             w.small_mask,hsv,K,D,int(im.width),int(im.height),sx,sy,within);
          auto& audit=task.status[p.row];
          add(audit,"b130_pnp_result",fit.reason);add(audit,"b130_pnp_points",std::to_string(fit.used));
          add(audit,"b130_pnp_roots",std::to_string(fit.roots));add(audit,"b130_pnp_trials",std::to_string(fit.trials));
          add(audit,"b130_pnp_depth_pass",std::to_string(fit.depth_pass));add(audit,"b130_pnp_mask_pass",std::to_string(fit.mask_pass));
          add(audit,"b130_pnp_best_support",cv::format("%.4f",fit.best_support));
          if(!fit.cube||!within())continue;
          const auto box=cv::boundingRect(w.small_mask);
          if(box.area()<=0)continue;
          const auto& c=*fit.cube;
          Status row;row.name="b54/inferred_display/"+std::to_string(w.si);
          row.level=Status::OK;row.hardware_id=im.header.frame_id;row.message="B130_PNP_RGBD_DISPLAY_ONLY";
          add(row,"b130_pnp_source",fit.source);add(row,"b130_pnp_result",fit.reason);
          add(row,"b130_pnp_parent_row",std::to_string(p.row));
          add(row,"b130_pnp_support",cv::format("%.4f",fit.depth.support));
          add(row,"b130_pnp_foreign",cv::format("%.4f",fit.depth.foreign));
          add(row,"b130_pnp_free",cv::format("%.4f",fit.depth.free));
          add(row,"b130_pnp_iou",cv::format("%.4f",fit.iou));
          add(row,"b130_pnp_rms_px",cv::format("%.3f",fit.rms));
          add(row,"b130_pnp_max_px",cv::format("%.3f",fit.max_error));
          add(row,"b130_pnp_shift_m",cv::format("%.5f",fit.shift));
          add(row,"b130_pnp_span_m",cv::format("%.5f,%.5f",fit.depth.width,fit.depth.height));
          add(row,"b130_pnp_volume",fit.volume?"true":"false");
          add(row,"b130_pnp_partial",fit.partial?"true":"false");
          add(row,"top_candidate","false");add(row,"physical_top","false");add(row,"up","UNKNOWN");
          add(row,"size_status","NOT_MEASURED");add(row,"inferred","true");
          WeightedRow cell;cell.row=task.status.size();cell.seg_index=w.si;
          cell.cube=c;cell.shown_cube=c;cell.inferred=true;cell.current_raw_mask=true;
          cell.b130_pnp_preview=true;cell.b130_pnp_partial=fit.partial;cell.b130_pnp_volume=fit.volume;
          cell.pose_index=p.pi;
          auto& o=cell.observation;
          o.box=std::array<double,4>{box.x/sx,box.y/sy,(box.x+box.width)/sx,(box.y+box.height)/sy};
          o.depth=w.z;o.cls.id=p.cls;o.center=std::array<double,3>{c.center.x(),c.center.y(),c.center.z()};o.has_center=true;
          o.edge=c.edge;o.observed_color=p.cls<2?p.cls:-1;o.veto_top=p.cls<2;o.mixed=false;
          weighted.push_back(std::move(cell));task.status.push_back(std::move(row));++pnp_queued;
        }catch(const cv::Exception&){add(task.status[p.row],"b130_pnp_exception","CV_EXCEPTION");}
      }
      pnp_elapsed_ns=steadyNs()-started;
    }
    if(job.zoom_mode==6&&!job.pair_search.valid()){remeasure();remeasureLocal();}
    // Missing Seg on a current detection. Keep this outside weighted/task geometry.
    if(singles_enabled){
      std::string checks;
      for(size_t i=0;job.pose_ok&&job.seg_ok&&i<job.pose_boxes.size()&&job.single_attempts<6&&job.single_hints.size()<3;++i){
        if(!fresh(job.stamp_ns)||steadyNs()-work_start>=24000000LL)break;
        const auto& b=job.pose_boxes[i];
        if(b.score<.70f||i>=merged_pose.size()||merged_pose[i])continue;
        bool covered=false;
        for(size_t j=0;j<std::min(primary_count,segs.size());++j)
          if(j<merged_seg.size()&&!merged_seg[j]&&nvwa::bboxIoU(b,segs[j].box)>=.35f&&
             !(b.class_id!=2&&
               segs[j].box.y2-segs[j].box.y1>1.5f*(b.y2-b.y1))){covered=true;break;}
        for(const auto& old:job.single_hints)if(nvwa::bboxIoU(b,old.box)>=.35f)covered=true;
        if(covered)continue;
        ++job.single_attempts;
        const auto hint=nvwa::b131::checkSingle(b,im.width,im.height,k[0],k[4],single_pixel);
        checks+=std::to_string(i)+":"+hint.reason+":"+std::to_string(hint.z)+" ";
        if(hint.color>=0&&fresh(job.stamp_ns)&&steadyNs()-work_start<24000000LL)
          job.single_hints.push_back(hint);
      }
      // Defer suppression against Seg until draw time: a Seg box can
      // survive decode but fail all display gates. Never reuse past frames.
      const auto prior=job.single_hints.size();
      for(const auto& hint:components){
        if(!fresh(job.stamp_ns)||steadyNs()-work_start>=24000000LL)break;
        if(std::any_of(job.single_hints.begin(),job.single_hints.end(),[&](const auto& old){
          return nvwa::bboxIoU(old.box,hint.box)>=.35f;
        }))continue;
        job.single_hints.push_back(hint);
      }
      add(task.status[0],"b131_scan_added",std::to_string(job.single_hints.size()-prior));
      add(task.status[0],"b131_single_checks",checks);
      add(task.status[0],"b131_single_attempts",std::to_string(job.single_attempts));
      add(task.status[0],"b131_single_ready",std::to_string(prior));
    }
    add(task.status[0],"b130_pnp_enabled",pnp_enabled?"true":"false");
    add(task.status[0],"b130_pnp_eligible",std::to_string(pnp_work.size()));
    add(task.status[0],"b130_pnp_attempts",std::to_string(pnp_attempts));
    add(task.status[0],"b130_pnp_queued",std::to_string(pnp_queued));
    add(task.status[0],"b130_pnp_budget_skips",std::to_string(pnp_budget_skips));
    add(task.status[0],"b130_pnp_ms",cv::format("%.4f",pnp_elapsed_ns*1e-6));
    add(task.status[0],"b130_material_v2",material_v2?"true":"false");
    add(task.status[0],"b130_evidence_v5",evidence_v5?"true":"false");
    add(task.status[0],"b130_seam_attempts",std::to_string(seam_attempts));
    add(task.status[0],"b130_seam_layers",std::to_string(seam_supported_layers));
    add(task.status[0],"b130_seam_budget_skips",std::to_string(seam_budget_skips));
    add(task.status[0],"b130_seam_ms",cv::format("%.4f",seam_elapsed_ns*1e-6));
    add(task.status[0],"b130_top_excluded",std::to_string(stack_top_excluded));
    add(task.status[0],"b130_material_enabled",material_stack_enabled?"true":"false");
    add(task.status[0],"b130_material_regions",std::to_string(material_stack_regions));
    add(task.status[0],"b130_material_attempts",std::to_string(material_stack_attempts));
    add(task.status[0],"b130_material_pairs",std::to_string(material_stack_pairs));
    add(task.status[0],"b130_stack_enabled",stack_enabled?"true":"false");
    add(task.status[0],"b130_stack_eligible",std::to_string(stack_work.size()+material_stack_regions));
    add(task.status[0],"b130_stack_attempts",std::to_string(stack_attempts));
    add(task.status[0],"b130_stack_queued",std::to_string(stack_queued));
    add(task.status[0],"b130_stack_budget_skips",std::to_string(stack_budget_skips));
    add(task.status[0],"b130_stack_ms",cv::format("%.4f",stack_elapsed_ns*1e-6));
    add(task.status[0],"b131_filtered_wires",std::to_string(filtered_wires));
    add(task.status[0],"b131_overlap_retries",std::to_string(overlap_retries));
    add(task.status[0],"b131_overlap_recovered",std::to_string(overlap_recovered));
    add(task.status[0],"display_kalman_cubes",std::to_string(display_filtered_cubes));
    add(task.status[0],"rigid_depth_tracks",std::to_string(rigid_depth_tracks));
    add(task.status[0],"rigid_pose_rejected",std::to_string(rigid_pose_rejected));
    add(task.status[0],"dense_small_roi_samples",std::to_string(dense_small_roi_samples));
    add(task.status[0],"geometry_candidates",std::to_string(job.seg_frame.instances.size()));
    add(task.status[0],"geometry_attempted",std::to_string(processed));
    add(task.status[0],"geometry_measured",std::to_string(std::count(measured_ok.begin(),measured_ok.end(),true)));
    add(task.status[0],"geometry_budget_skipped",std::to_string(budget_skipped));
    add(task.status[0],"geometry_expired_skipped",std::to_string(expired_skipped));
    add(task.status[0],"geometry_invalid_candidate",std::to_string(invalid_candidate));
    add(task.status[0],"b132_plane_consensus_attempts",std::to_string(plane_consensus_attempts));
    add(task.status[0],"b132_plane_consensus_recovered",std::to_string(plane_consensus_recovered));
    add(task.status[0],"geometry_depth_insufficient",std::to_string(depth_insufficient));
    add(task.status[0],"geometry_no_plane",std::to_string(no_plane));
    add(task.status[0],"geometry_merged_skipped",std::to_string(merged_skipped));
    add(task.status[0],"background_skipped",std::to_string(background));
    add(task.status[0],"front_face_attempts",std::to_string(front_attempts));
    add(task.status[0],"front_face_recovered",std::to_string(front_recovered));
    add(task.status[0],"front_mask_attempts",std::to_string(front_mask_attempts));
    add(task.status[0],"front_mask_recovered",std::to_string(front_mask_recovered));
    add(task.status[0],"far_mask_attempts",std::to_string(far_mask_attempts));
    add(task.status[0],"far_mask_recovered",std::to_string(far_mask_recovered));
    add(task.status[0],"b128_metric_rect_attempts",std::to_string(metric_rect_attempts));
    add(task.status[0],"b128_recovery_attempts_total",std::to_string(far_mask_attempts+metric_rect_attempts));
    add(task.status[0],"recovery_queue_enabled",recovery_queue_enabled?"true":"false");
    add(task.status[0],"recovery_candidate_count",std::to_string(recovery_candidates));
    add(task.status[0],"recovery_candidates_attempted",std::to_string(recovery_candidates_attempted));
    add(task.status[0],"recovery_candidates_unattempted",std::to_string(recovery_candidates_unattempted));
    add(task.status[0],"recovery_order_z_m",recovery_order_z_m);
    add(task.status[0],"recovery_order_indices",recovery_order_indices);
    add(task.status[0],"recovery_order_paths",recovery_order_paths);
    add(task.status[0],"recovery_reserved",recovery_reserved_index>=0?"true":"false");
    add(task.status[0],"recovery_reserved_index",std::to_string(recovery_reserved_index));
    add(task.status[0],"recovery_reserved_attempted",recovery_reserved_attempted?"true":"false");
    add(task.status[0],"recovery_quota_band",std::to_string(recovery_near_attempts)+","+
      std::to_string(recovery_mid_attempts)+","+std::to_string(recovery_far_attempts));
    add(task.status[0],"recovery_budget_count_rejected",std::to_string(recovery_count_rejected));
    add(task.status[0],"recovery_budget_time_rejected",std::to_string(recovery_time_rejected));
    add(task.status[0],"b129_surface_audit_enabled",surface_audit_enabled?"true":"false");
    add(task.status[0],"b129_surface_audit_rows",std::to_string(surface_audit_rows));
    add(task.status[0],"b129_surface_audit_emit_ms",std::to_string(double(surface_audit_emit_ns)*1e-6));
    add(task.status[0],"b128_metric_rect_supported",std::to_string(metric_rect_supported));
    add(task.status[0],"b128_metric_rect_drawn",std::to_string(metric_rect_drawn));
    add(task.status[0],"adaptive_depth_retries",std::to_string(adaptive_depth_retries));
    add(task.status[0],"dual_face_attempts",std::to_string(dual_attempts));
    add(task.status[0],"dual_face_recovered",std::to_string(dual_recovered));
    add(task.status[0],"b129_dual_scale_enabled",dual_scale_enabled?"true":"false");
    add(task.status[0],"b129_dual_joint_enabled",dual_joint_enabled?"true":"false");
    add(task.status[0],"b129_roi_split_enabled",roi_split_enabled?"true":"false");
    add(task.status[0],"b129_oracle_export",oracle_export?"true":"false");
    add(task.status[0],"b129_roi_eligible",std::to_string(roi_split_eligible));
    add(task.status[0],"b129_roi_attempts",std::to_string(roi_split_attempts));
    add(task.status[0],"b129_roi_queued",std::to_string(roi_split_drawn));
    add(task.status[0],"dual_face_scale_supported",std::to_string(dual_scale_supported));
    add(task.status[0],"dual_face_scale_drawn",std::to_string(dual_scale_drawn));
    add(task.status[0],"material_mask_attempts",std::to_string(material_mask_attempts));
     add(task.status[0],"front_rgb_attempts",std::to_string(front_rgb_attempts));
     add(task.status[0],"front_rgb_recovered",std::to_string(front_rgb_recovered));
      add(task.status[0],"near_top_attempts",std::to_string(near_top_attempts));
      add(task.status[0],"near_top_refined",std::to_string(near_top_refined));
      add(task.status[0],"joint_top_attempts",std::to_string(joint_top_attempts));
      add(task.status[0],"joint_top_refined",std::to_string(joint_top_refined));
      add(task.status[0],"ordered_pnp_attempts",std::to_string(ordered_attempts));
      add(task.status[0],"ordered_pnp_refined",std::to_string(ordered_refined));
      add(task.status[0],"ordered_top_attempts",std::to_string(ordered_top_attempts));
      add(task.status[0],"ordered_top_extra_attempts",std::to_string(ordered_top_extra_attempts));
      add(task.status[0],"ordered_top_refined",std::to_string(ordered_top_refined));
    add(task.status[0],"orthogonal_triples",std::to_string(triples));
    add(task.status[0],"edge_corners",std::to_string(edge_corners));
    return "D "+std::to_string(processed)+"/"+std::to_string(job.seg_frame.instances.size())+
      " E"+std::to_string(edges)+" C"+std::to_string(corners)+"/"+std::to_string(triples)+
      " Q"+std::to_string(edge_corners)+
      " F"+std::to_string(outline_edges)+"/"+std::to_string(outline_corners)+
      " L"+std::to_string(int(std::lround(max_length*1000.)))+"mm X"+std::to_string(top_conflicts);
  }
  static void mergeFlags(const Job& job,std::vector<bool>& merged_seg,std::vector<bool>& merged_pose){
    const auto& im=*job.image;const auto& instances=job.seg_frame.instances;
    merged_seg.assign(instances.size(),false);merged_pose.assign(job.pose_boxes.size(),false);
    if(job.seg_ok){
      for(size_t i=0;i<instances.size();++i)
        merged_seg[i]=nvwa::mergedTopCandidate(instances[i].box,instances,int(im.width),int(im.height));
      for(size_t i=0;i<job.pose_boxes.size();++i)
        merged_pose[i]=nvwa::mergedTopCandidate(job.pose_boxes[i],instances,int(im.width),int(im.height));
    }
  }
  struct GeometryRequest {
    std::shared_ptr<Job> job;
    cv::Mat base;
    double sx=1.,sy=1.;
    std::vector<bool> merged_seg,merged_pose;
  };
  struct GeometrySnapshot {
    cv::Mat image;
    int64_t stamp=0;
    uint64_t sequence=0,calibration_epoch=0;
    std::shared_ptr<const std::vector<uint8_t>> task_bytes;
    cv::Mat verified_upper; // same acquisition as image, never overlaid on later RGB
  };
  bool verifiedUpperPreview() const {
    const char* raw=std::getenv("B56_RAW_CANDIDATES");
    return observation_mode_!="legacy"&&depth_preview_&&!(raw&&std::string(raw)=="1");
  }
  // Render same-frame measurements and explicitly labeled preview candidates.
  // This is a display gate, NOT a change to the detector or task observations.
  nvwa::b131::FacePreview face_preview_;
  nvwa::b131::OverlayFilter upper_filter_;
  // Recent far-range mask observations of this process, one record per mask:
  // the denoised cloud of far_cloud_fusion.hpp only ever fuses the same pixel
  // across frames that observed the same detection, so nothing is inferred
  // from a different object, a stale frame or a moved tower.
  std::vector<nvwa::FarCloudHistoryFrame> far_cloud_history_;
  struct PairDepthFrame {
    uint64_t sequence=0,epoch=0;
    int64_t stamp=0;
    Image::ConstSharedPtr depth;
    std::shared_ptr<const std::array<nvwa::SegInstance,2>> layers;
    nvwa::TrackReferencePose reference_pose;
    bool motion_valid=false;
  };
  std::array<PairDepthFrame,2> pair_depth_history_{};

  size_t drawVerifiedUpper(const GeometryRequest& r,const std::vector<WeightedRow>& weighted,
      const std::vector<WeightedRow>& inferred_only,Array& task,cv::Mat& img,
      size_t& pose_supported,size_t& partial_count,size_t& inferred_count){
    if(img.empty())return 0;
    const auto& im=*r.job->image;
    std::vector<bool> supported(r.job->pose_boxes.size(),false);
    size_t count=0;
    auto px=[&](double x){return int(std::lround(std::clamp(x*r.sx,0.,double(img.cols-1))));};
    auto py=[&](double y){return int(std::lround(std::clamp(y*r.sy,0.,double(img.rows-1))));};
    const auto dashed=[&](cv::Point a,cv::Point b,const cv::Scalar& color){
      for(int x=a.x;x<b.x;x+=12){cv::line(img,{x,a.y},{std::min(x+6,b.x),a.y},color,2,cv::LINE_AA);cv::line(img,{x,b.y},{std::min(x+6,b.x),b.y},color,2,cv::LINE_AA);}
      for(int y=a.y;y<b.y;y+=12){cv::line(img,{a.x,y},{a.x,std::min(y+6,b.y)},color,2,cv::LINE_AA);cv::line(img,{b.x,y},{b.x,std::min(y+6,b.y)},color,2,cv::LINE_AA);}
    };
    const char* v6_env=std::getenv("B130_PNP_V6");
    const bool v6_draw=observation_mode_=="r9_three_models"&&(!v6_env||std::string(v6_env)!="0");
    const char* stable_flag=std::getenv("B131_STABLE");
    const bool stable_view=r.job->zoom_mode==7&&(!stable_flag||std::string(stable_flag)!="0");
    upper_filter_.begin(r.job->stamp_ns,im.width,im.height);
    std::string filtered;
    const auto stabilize=[&](int color,cv::Point& lo,cv::Point& hi){
      if(!stable_view||color<0||color>2)return;
      const auto b=upper_filter_.update({float(lo.x/r.sx),float(lo.y/r.sy),float(hi.x/r.sx),float(hi.y/r.sy),0,color},r.job->pose_boxes);
      lo={px(b.x1),py(b.y1)};hi={px(b.x2),py(b.y2)};
      filtered+=cv::format("%d,%d,%d,%d,%d ",color,lo.x,lo.y,hi.x,hi.y);
    };
    // A thin continuous guide keeps the silhouette visible when evidence
    // changes. Wide dashes and the candidate label distinguish it from L3.
    const auto candidateOutline=[&](cv::Point lo,cv::Point hi,const cv::Scalar& col){
      if(stable_view)cv::rectangle(img,lo,hi,col,1,cv::LINE_AA);
      dashed(lo,hi,col);
    };
    struct UpperPlan {
      const WeightedRow* w;int tier,cls;cv::Scalar col;std::string zh,en;cv::Point a,z;
    };
    std::vector<UpperPlan> plans;
    const auto plan_one=[&](const WeightedRow& w,bool inference_only){
      const auto& o=w.observation;
      const bool inferred=w.inferred||(w.cube&&w.cube->inferred);
      const bool full=w.cube&&!inferred&&w.cad_display_valid&&!inference_only;
      const auto edge=w.cube?w.cube->edge:0.;
      int tier=0;
      const auto audit=[&](const char* level,const char* reason){add(task.status[w.row],"upper_evidence_level",level);add(task.status[w.row],"upper_evidence_reason",reason);};
      int cls=-1;
      std::string zh,en;
      cv::Scalar col(180,180,180);
      if(v6_draw&&inference_only&&inferred&&w.b130_pnp_preview&&w.cube){
        tier=w.b130_pnp_partial?2:1;
        col=tier==2?cv::Scalar(0,170,255):cv::Scalar(180,180,180);
        if(edge<.25){zh=tier==2?"局部200 · 方向未定":"塔顶200 · 推断";en=tier==2?"PARTIAL TOP / UNKNOWN":"TOP DISPLAY ONLY";}
        else{zh=tier==2?"局部350 · 未测全":"局部350 · 推断";en=tier==2?"PARTIAL 350 / NOT FULL":"BASE DISPLAY ONLY";}
      }else if(inference_only&&inferred&&w.b130_layer>=0&&w.cube&&edge>=.30&&edge<=.40&&
         (o.observed_color==0||o.observed_color==1)&&o.cls.id==o.observed_color){
        if(w.b130_layer_partial||w.b130_pnp_face_supported){
          // A real same-frame seam and independently observed metric span
          // qualify for the existing partial tier, NOT for full measured CAD.
          tier=2;col={0,170,255};zh="局部350 · 未测全";en="PARTIAL 350 / NOT FULL";
        }else{
          tier=1;
          col={180,180,180};
          en=std::string(o.observed_color==0?"R":"B")+std::to_string(w.b130_layer+1)+" / DISPLAY ONLY";
          zh=std::string(o.observed_color==0?"红350-":"蓝350-")+std::to_string(w.b130_layer+1)+" · 推断";
        }
      }else if(full&&edge>=.30&&edge<=.40&&!o.mixed&&(o.observed_color==0||o.observed_color==1)&&
         o.cls.id==o.observed_color){
        tier=3;
        cls=o.cls.id;col=cls==0?cv::Scalar(65,65,255):cv::Scalar(255,255,0);
        zh=cls==0?"红350":"蓝350";en=cls==0?"RED350":"BLUE350";
      }else if(full&&edge>=.175&&edge<=.225&&w.metric_top&&!o.veto_top&&
               (o.mixed||w.pure_front_color>=0||o.observed_color>=0)){
        tier=3;
        if(o.cls.id==2&&o.mixed){cls=2;col={0,240,255};zh="塔顶200";en="TOP200";}
        else {zh="200尺寸支持·方向未定";en="200 SIZE SUPPORT";}
      }else{
        tier=nvwa::upperPartialEvidence(o,bool(w.cube),inferred,w.span_quality,w.current_raw_mask);
        if(tier==1&&!inference_only)tier=0;
        if(tier==2&&inference_only)tier=0;
        if(tier==2){col={0,170,255};zh="局部350 · 未测全";en="PARTIAL 350 / NOT FULL";}
        else if(tier==1){col={180,180,180};zh="局部推断 · 仅显示";en="INFERRED / DISPLAY ONLY";}
        else {audit("L0",inferred?"INFERENCE_NOT_SUPPORTED":!w.cube?"NO_SUPPORTED_SPAN":!w.cad_display_valid?"INVALID_CAD_PROJECTION":"MATERIAL_OR_SIZE_GATE");return;}
      }
      const auto& b=o.box;
      if(!std::all_of(b.begin(),b.end(),[](double x){return std::isfinite(x);})||
         b[2]<=b[0]||b[3]<=b[1]){audit("L0","INVALID_OBSERVED_BOX");return;}
      const cv::Point a(px(b[0]),py(b[1])),z(px(b[2]),py(b[3]));
      if(z.x<=a.x||z.y<=a.y){audit("L0","CLIPPED_OBSERVED_BOX");return;}
      plans.push_back({&w,tier,cls,col,std::move(zh),std::move(en),a,z});
    };
    for(const auto& w:weighted)plan_one(w,false);
    for(const auto& w:inferred_only)plan_one(w,true);
    if(v6_draw)std::stable_sort(plans.begin(),plans.end(),[](const auto& a,const auto& b){
      if(a.tier!=b.tier)return a.tier>b.tier;
      // Current independent partial evidence before old inferred hypotheses.
      return (a.w->b130_pnp_preview||a.w->b130_layer_partial||a.w->b130_pnp_face_supported)>(b.w->b130_pnp_preview||b.w->b130_layer_partial||b.w->b130_pnp_face_supported);
    });
    const auto group=[](const WeightedRow& w){
      if(w.cube&&w.cube->edge<.25)return 2;
      if(w.observation.cls.id==2)return 2;
      return w.observation.observed_color;
    };
    const auto surface_z=[](const WeightedRow& w){
      if(!w.cube||w.b130_layer<0)return w.observation.depth;
      const auto& c=*w.cube;
      if(c.center.z()<=.15)return 0.;
      const Eigen::Vector3d o=-c.axes.transpose()*c.center,r=c.axes.transpose()*(c.center/c.center.z());
      double z;int axis,sign;
      return nvwa::b130_pnp::entry(o,r,c.edge*.5,z,axis,sign)?z:0.;
    };
    std::vector<const UpperPlan*> kept;
    size_t upper_duplicates=0;
    for(auto& p:plans){
      const auto& w=*p.w;
      const auto& o=w.observation;
      const int tier=p.tier;
      const int cls=p.cls;
      auto col=p.col;auto& zh=p.zh;auto& en=p.en;auto a=p.a,z=p.z;
      const auto audit=[&](const char* level,const char* reason){add(task.status[w.row],"upper_evidence_level",level);add(task.status[w.row],"upper_evidence_reason",reason);};
      const UpperPlan* duplicate=nullptr;
      if(v6_draw&&tier<3&&group(w)>=0)for(const auto* old:kept){
        const auto& q=*old->w;
        if(group(w)!=group(q))continue;
        // Both centers known: compare center depth and 3D distance.
        // A no-CAD partial instead compares observed surface depth.
        double za=surface_z(w),zb=surface_z(q);
        if(w.cube&&q.cube&&!w.b130_coasted&&!q.b130_coasted){
          if(std::abs(w.cube->edge-q.cube->edge)>.015||(w.cube->center-q.cube->center).norm()>.12)continue;
          za=w.cube->center.z();zb=q.cube->center.z();
        }
        if(nvwa::b130_pnp::sameDraw(o.box,q.observation.box,za,zb)){duplicate=old;break;}
      }
      if(duplicate){
        ++upper_duplicates;audit("L0","UPPER_DUPLICATE");
        add(task.status[w.row],"b130_upper_duplicate_of_row",std::to_string(duplicate->w->row));
        continue;
      }
      if(tier==1&&w.cube&&w.cube->edge>=.30&&std::any_of(r.job->single_hints.begin(),r.job->single_hints.end(),
          [&](const auto& h){
            return h.seam&&h.color==o.observed_color&&nvwa::bboxIoU(h.box,
              nvwa::PoseBox{float(o.box[0]),float(o.box[1]),float(o.box[2]),float(o.box[3]),0,h.color})>.55f;
          })){
        audit("L0","REPLACED_BY_CURRENT_SEAM_HINT");continue;
      }
      kept.push_back(&p);
      if(tier==3&&cls>=0)stabilize(cls,a,z);
      // Only current partial evidence may share the measured track.
      // Keep inferred outlines and TOP200 out of the 350 association.
      const int color=group(w);
      if(stable_view&&tier==2&&(color==0||color==1)){
        stabilize(color,a,z);
        col=color?cv::Scalar(255,255,0):cv::Scalar(65,65,255);
        zh=color?"蓝 · 候选":"红 · 候选";
        en=color?"BLUE CANDIDATE":"RED CANDIDATE";
      }
      if(std::getenv("B130_CAPTURE_DIR")){
        add(task.status[w.row],"b130_upper_drawn","true");
        add(task.status[w.row],"b130_upper_box_px",cv::format("%d,%d,%d,%d",a.x,a.y,z.x,z.y));
        add(task.status[w.row],"b130_upper_style",tier==3?"B129_SOLID_HATCH":tier==2?"B129_PARTIAL_DASH":"B129_INFERRED_DASH");
      }
      if(tier!=3){
        // The outline is based on the observed box, never a full CAD envelope.
        if(tier==2&&(color==0||color==1))candidateOutline(a,z,col);
        else dashed(a,z,col);
        overlayText(img,zh,en,{a.x,std::max(32,a.y-4)},.40,col);
        if(tier==2){++partial_count;audit("L2",(w.b130_pnp_preview||w.b130_pnp_face_supported)?"CURRENT_PNP_RGBD_FACE_SPAN":w.b130_layer_partial?"CURRENT_RGB_SEAM_DEPTH_SPAN":"CURRENT_SIZE_COLOR_SPAN");}
        else {++inferred_count;audit("L1",w.b130_pnp_preview?"CURRENT_PNP_RGBD_VOLUME_DISPLAY_ONLY":"CURRENT_INFERRED_MASK_DISPLAY_ONLY");}
        continue;
      }
      audit("L3","CURRENT_METRIC_MATERIAL");
      if(!stable_view||cls<0||cls>1)b54::hatchBox(img,a,z,col,6);
      cv::rectangle(img,a,z,col,2,cv::LINE_AA);
      const int pi=w.pose_index;
      if(pi>=0&&size_t(pi)<r.job->pose_boxes.size()&&
         (size_t(pi)>=r.merged_pose.size()||!r.merged_pose[size_t(pi)])){
        supported[size_t(pi)]=true;
        const auto& points=r.job->pose_boxes[size_t(pi)].keypoints;
        if(!stable_view||cls<0||cls>1)for(size_t k=0;k<points.size();++k){
          const auto& v=points[k];
          if(!std::isfinite(v.x)||!std::isfinite(v.y)||!std::isfinite(v.confidence)||
             v.confidence<.5f||v.x<0||v.y<0||v.x>=im.width||v.y>=im.height)continue;
          const cv::Point q(px(v.x),py(v.y));
          cv::circle(img,q,4,{15,15,15},-1,cv::LINE_AA);
          cv::circle(img,q,3,col,-1,cv::LINE_AA);
          cv::putText(img,std::to_string(k),q+cv::Point(3,-3),cv::FONT_HERSHEY_SIMPLEX,.32,col,1,cv::LINE_AA);
        }
        zh+=" · ROI";en+=" ROI";
      }else {zh+=" · 分割";en+=" SEG";}
      if(stable_view&&(cls==0||cls==1)){zh=cls?"蓝 · 实测":"红 · 实测";en=cls?"BLUE MEASURED":"RED MEASURED";}
      overlayText(img,zh,en,{a.x,std::max(32,a.y-4)},.40,col);
      ++count;
    }
    std::vector<cv::Rect> partial_tops;
    if(r.job->zoom_mode==7){
      for(const auto& b:r.job->partial_top_hints){
        const cv::Point lo(px(b.x1),py(b.y1)),hi(px(b.x2),py(b.y2));
        const cv::Rect box(lo,hi);
        const auto overlaps=[&](const cv::Rect& q){
          return (q&box).area()>.4*std::min(q.area(),box.area());
        };
        if(box.empty()||std::any_of(kept.begin(),kept.end(),[&](const auto* other){
             return overlaps(cv::Rect(other->a,other->z));
           })||std::any_of(partial_tops.begin(),partial_tops.end(),overlaps)||
           std::any_of(r.job->single_hints.begin(),r.job->single_hints.end(),[&](const auto& hint){
             const auto& q=hint.box;
             return overlaps(cv::Rect(cv::Point(px(q.x1),py(q.y1)),cv::Point(px(q.x2),py(q.y2))));
           }))continue;
        partial_tops.push_back(box);
        dashed(lo,hi,{0,185,255});
        overlayText(img,"顶块局部 · 未确认","PARTIAL TOP / UNVERIFIED",
                    {lo.x,std::max(32,lo.y-4)},.40,{0,185,255});
        ++partial_count;
      }
      add(task.status[0],"b131_partial_top_drawn",std::to_string(partial_tops.size()));
    }
    // Debug-only visibility for current network candidates that fail to
    // produce a measured/partial CAD plan. These boxes are explicitly
    // unverified and never enter geometry, tracking, ROS outputs or task gates.
    const char* unverified_env=std::getenv("B131_SHOW_UNVERIFIED");
    const bool show_raw=unverified_env&&std::string(unverified_env)=="1";
    if(r.job->zoom_mode==7&&!show_raw)add(task.status[0],"b131_unverified_display","OFF");
    if(r.job->zoom_mode==7&&show_raw){
      std::vector<nvwa::DisplayBoxSample> pose_samples,seg_samples;
      std::vector<size_t> pose_indices,seg_indices;
      if(r.job->pose_ok)for(size_t i=0;i<r.job->pose_boxes.size();++i){
        const auto& b=r.job->pose_boxes[i];
        if(b.class_id<0||b.class_id>2||!std::isfinite(b.score)||b.score<pose_conf_||
           !nvwa::validMergeBox(b))continue;
        auto sample=displaySample(b,int(im.width),int(im.height),true);
        if(!sample.valid)continue;
        pose_samples.push_back(sample);pose_indices.push_back(i);
      }
      if(r.job->seg_ok)for(size_t i=0;i<r.job->seg_frame.instances.size();++i){
        const auto& b=r.job->seg_frame.instances[i].box;
        if(b.class_id<0||b.class_id>2||!std::isfinite(b.score)||b.score<seg_conf_||
           !nvwa::validMergeBox(b))continue;
        auto sample=displaySample(b,int(im.width),int(im.height),true);
        if(!sample.valid)continue;
        seg_samples.push_back(sample);seg_indices.push_back(i);
      }
      const auto displayCandidates=[&](nvwa::PreviewDisplayKalman& filter,
          const std::vector<nvwa::DisplayBoxSample>& samples){
        if(display_kalman_enabled_&&!stable_view)return filter.update(samples,r.job->stamp_ns,true);
        filter.reset();
        std::vector<nvwa::DisplayBoxResult> out(samples.size());
        for(size_t i=0;i<samples.size();++i)out[i].sample=samples[i];
        return out;
      };
      const auto pose_display=displayCandidates(b131_unverified_pose_kalman_,pose_samples);
      const auto seg_display=displayCandidates(b131_unverified_seg_kalman_,seg_samples);
      std::vector<cv::Rect> candidate_boxes;
      const auto represented=[&](const cv::Rect& box){
        if(box.empty())return true;
        for(const auto* old:kept){
          const cv::Rect other(old->a,old->z);
          if(other.area()>0&&(box&other).area()>.45*std::min(box.area(),other.area()))return true;
        }
        for(const auto& hint:r.job->single_hints){
          const cv::Rect other(cv::Point(px(hint.box.x1),py(hint.box.y1)),
                               cv::Point(px(hint.box.x2),py(hint.box.y2)));
          if(other.area()>0&&(box&other).area()>.45*std::min(box.area(),other.area()))return true;
        }
        for(const auto& old:partial_tops)
          if((box&old).area()>.45*std::min(box.area(),old.area()))return true;
        for(const auto& old:candidate_boxes)
          if(old.area()>0&&(box&old).area()>.45*std::min(box.area(),old.area()))return true;
        return false;
      };
      const auto draw_candidate=[&](const std::array<double,4>& b,int cls,bool merged,
          bool paired,const char* source){
        cv::Point a(px(b[0]),py(b[1])),z(px(b[2]),py(b[3]));
        const cv::Rect box(a,z);
        if(represented(box)||candidate_boxes.size()>=16)return false;
        if(!merged)stabilize(cls,a,z);
        const cv::Scalar col=merged?cv::Scalar(165,165,165):
          cls==0?cv::Scalar(65,65,255):cls==1?cv::Scalar(255,255,0):cv::Scalar(0,205,255);
        dashed(a,z,col);
        const std::string cls_zh=cls==0?"红350":cls==1?"蓝350":"TOP类别";
        const std::string cls_en=cls==0?"RED350":cls==1?"BLUE350":"TOP CLASS";
        const std::string why=merged?"合并过滤":paired?"双模型重叠":"单模型候选";
        const std::string en_why=merged?"MERGED FILTER":paired?"POSE+SEG OVERLAP":"SINGLE MODEL";
        const int tx=std::clamp(a.x,0,std::max(0,img.cols-190));
        overlayText(img,cls_zh+"候选 · "+why+"（未验证）",
          cls_en+" / "+en_why+" / NOT CAD",{tx,std::max(32,a.y-4)},.40,col);
        candidate_boxes.push_back(box);
        (void)source;
        return true;
      };
      size_t pose_drawn=0,seg_drawn=0,pose_merged=0,seg_merged=0;
      // Prefer individual materials over a containing TOP, even if its
      // network confidence was higher. Preserve incomplete edge boxes.
      for(int pass=0;pass<2;++pass){
        for(size_t k=0;k<pose_display.size();++k){
          const size_t i=pose_indices[k];
          const auto& raw=r.job->pose_boxes[i];
          if((raw.class_id==2)!=(pass==1))continue;
          const bool merged=i<r.merged_pose.size()&&r.merged_pose[i];
          pose_merged+=merged;
          const bool paired=std::any_of(r.job->seg_frame.instances.begin(),
            r.job->seg_frame.instances.end(),[&](const auto& s){
              return s.box.class_id==raw.class_id&&nvwa::bboxIoU(raw,s.box)>=.35f;
            });
          if(draw_candidate(pose_display[k].sample.box,raw.class_id,merged,paired,"POSE"))++pose_drawn;
        }
        for(size_t k=0;k<seg_display.size();++k){
          const size_t i=seg_indices[k];
          const auto& raw=r.job->seg_frame.instances[i].box;
          if((raw.class_id==2)!=(pass==1))continue;
          const bool merged=i<r.merged_seg.size()&&r.merged_seg[i];
          seg_merged+=merged;
          const bool paired=std::any_of(r.job->pose_boxes.begin(),
            r.job->pose_boxes.end(),[&](const auto& p){
              return p.class_id==raw.class_id&&nvwa::bboxIoU(p,raw)>=.35f;
            });
          if(draw_candidate(seg_display[k].sample.box,raw.class_id,merged,paired,"SEG"))++seg_drawn;
        }
      }
      add(task.status[0],"b131_unverified_display","ON");
      add(task.status[0],"b131_unverified_pose_count",std::to_string(pose_samples.size()));
      add(task.status[0],"b131_unverified_pose_drawn",std::to_string(pose_drawn));
      add(task.status[0],"b131_unverified_pose_merged",std::to_string(pose_merged));
      add(task.status[0],"b131_unverified_seg_count",std::to_string(seg_samples.size()));
      add(task.status[0],"b131_unverified_seg_drawn",std::to_string(seg_drawn));
      add(task.status[0],"b131_unverified_seg_merged",std::to_string(seg_merged));
    }
    if(r.job->zoom_mode==7){
      size_t single_drawn=0,scan_drawn=0;
      std::vector<cv::Rect> visible_hint_boxes;
      std::string observed;
      size_t isolated=0;
      for(const auto& hint:r.job->single_hints){
        const auto& b=hint.box;
        // A narrow or distant isolated color patch is a weak cue. Keep it
        // in the geometry search and trace, but require model corroboration
        // for the overlay unless two independently sampled spans agree.
        if(!show_raw&&!hint.seam&&b.score==0.f&&
           (hint.z>3.0||b.x2-b.x1<.85f*(b.y2-b.y1))){
          const auto backs=[&](const auto& q){
            return q.class_id==hint.color&&q.score>=.55f&&nvwa::bboxIoU(b,q)>.45f;
          };
          const auto& raw=r.job->seg_frame.instances;
          if(!std::any_of(r.job->pose_boxes.begin(),r.job->pose_boxes.end(),backs)&&
             !std::any_of(raw.begin(),raw.end(),[&](const auto& s){return backs(s.box);})){
            ++isolated;continue;
          }
        }
        cv::Point a(px(b.x1),py(b.y1)),z(px(b.x2),py(b.y2));
        const cv::Rect box(a,z);
        if(box.empty()||std::any_of(kept.begin(),kept.end(),[&](const auto* old){
          const cv::Rect other(old->a,old->z);
          return (box&other).area()>.45*std::min(box.area(),other.area());
        }))continue;
        visible_hint_boxes.push_back(box);
        stabilize(hint.color,a,z);
        const cv::Scalar col=stable_view?(hint.color?cv::Scalar(255,255,0):cv::Scalar(65,65,255)):cv::Scalar(0,205,255);
        candidateOutline(a,z,col);
        overlayText(img,stable_view?(hint.color?"蓝 · 候选":"红 · 候选"):hint.seam?(hint.color?"蓝 · 层缝候选":"红 · 层缝候选"):
          (hint.color?"蓝 · RGB-D 候选":"红 · RGB-D 候选"),
          hint.color?"BLUE RGB-D CANDIDATE":"RED RGB-D CANDIDATE",{a.x,std::max(32,a.y-4)},.40,col);
        ++partial_count;
        if(b.score==0.f)++scan_drawn;else ++single_drawn;
        observed+=cv::format("%d,%.0f,%.0f,%.0f,%.0f,%.3f ",hint.color,b.x1,b.y1,b.x2,b.y2,hint.z);
      }
      add(task.status[0],"b131_scan_drawn",std::to_string(scan_drawn));
      add(task.status[0],"b131_isolated_hidden",std::to_string(isolated));
      add(task.status[0],"b131_visible_hints",observed);
      add(task.status[0],"b131_filtered_px",filtered);
      add(task.status[0],"b131_single_drawn",std::to_string(single_drawn));
      // Pair only the two retained rows of one draw-only solver result.
      // Never feed a display hypothesis back into the measured tower list.
      const WeightedRow* pair=nullptr;
      bool partial_pair=false;
      for(const auto& low:inferred_only){
        if(low.b130_layer!=0||!low.cube||low.b130_coasted||low.cube->center.z()<1.5)continue;
        for(const auto& high:inferred_only){
          if(high.b130_layer!=1||!high.cube||high.b130_coasted||low.row+1!=high.row||
             low.seg_index!=high.seg_index||low.observation.observed_color!=high.observation.observed_color)continue;
          if(!pair||low.cube->center.z()>pair->cube->center.z()){
            pair=&low;partial_pair=low.b130_layer_partial&&high.b130_layer_partial;
          }
        }
      }
      if(pair){
        add(task.status[0],"b131_view",partial_pair?"PAIR_SPANS":"PAIR_INFERRED");
        add(task.status[0],"b131_view_color",std::to_string(pair->observation.observed_color));
        add(task.status[0],"b131_view_z",cv::format("%.2f",pair->cube->center.z()));
      }else if(r.job->far_unsplit&&r.job->far_target.parent>=0&&
               size_t(r.job->far_target.parent)<r.job->seg_frame.instances.size()){
        const auto& target=r.job->far_target;
        const auto& b=r.job->seg_frame.instances[size_t(target.parent)].box;
        const cv::Point a(px(b.x1),py(b.y1)),z(px(b.x2),py(b.y2));
        const cv::Rect box(a,z);
        const bool covered=std::any_of(kept.begin(),kept.end(),[&](const UpperPlan* plan){
          const cv::Rect other(plan->a,plan->z);
          return (box&other).area()>.35*std::min(box.area(),other.area());
        })||std::any_of(visible_hint_boxes.begin(),visible_hint_boxes.end(),[&](const cv::Rect& other){
          return (box&other).area()>.60*other.area();
        });
        if(!covered&&box.area()>0){
          const cv::Scalar col(170,190,205);
          dashed(a,z,col);
          overlayText(img,b.class_id==1?"蓝色 · 层数待核":"红色 · 层数待核",
            "HEIGHT ONLY / UNSPLIT",{a.x,std::max(32,a.y-4)},.40,col);
          add(task.status[0],"b131_view","UNSPLIT");
          add(task.status[0],"b131_view_color",std::to_string(b.class_id));
          add(task.status[0],"b131_view_z",cv::format("%.2f",target.depth));
        }
      }
    }
    add(task.status[0],"b130_upper_duplicates",std::to_string(upper_duplicates));
    pose_supported=std::count(supported.begin(),supported.end(),true);
    const std::string label="实测 "+std::to_string(count)+" 局部 "+std::to_string(partial_count)+" 推断 "+std::to_string(inferred_count)+" · 同帧";
    overlayText(img,label,"METRIC / PARTIAL / INFERRED "+std::to_string(count)+"/"+std::to_string(partial_count)+"/"+std::to_string(inferred_count),{5,std::max(12,img.rows-7)},.38,{255,255,255});
    return count;
  }
  // Geometry gets a bounded, rate-limited slot. It never waits on or blocks
  // inference or the live renderer. Snapshot retains its own matching RGB.
  void geometryLoop(){
    uint64_t geometry_epoch=0;
    const char* capture_env=std::getenv("B130_CAPTURE_DIR");
    const std::string capture_dir=capture_env?capture_env:"";
    int64_t capture_next_ns=0;
    size_t capture_count=0;
    const char* event_env=std::getenv("B131_CAPTURE");
    const bool events=!capture_dir.empty()&&event_env&&std::string(event_env)=="events";
    nvwa::b131::Capture recorder(events);
    const auto trigger_file=std::filesystem::path(capture_dir)/"TRIGGER";
    nvwa::TrackReference track_reference;
    uint32_t previous_grid_width=0,previous_grid_height=0;
    nvwa::TrackMotionFilter motion_filter;
    cv::Mat previous_track_gray;
    int64_t previous_track_stamp=0;
    std::string previous_track_frame;
    cv::Mat previous_vo_gray,previous_vo_depth;
    int64_t previous_vo_stamp=0;
    std::string previous_vo_frame;
    Eigen::Isometry3d visual_world_from_optical=Eigen::Isometry3d::Identity();
    bool visual_world_initialized=false;
    nvwa::FlipPreviewTarget flip_preview_target;
    nvwa::UniqueTopColorPreview unique_top_color;
    nvwa::FlipColorDisplayFilter flip_color_display;
    nvwa::TopDisplayAssociation top_display_association;
    nvwa::TowerPoseDisplayFilter tower_pose_display;
    nvwa::PreviewFaceModeFilter tower_face_mode;
    nvwa::TowerSemanticDisplay tower_semantic;
    nvwa::b132::ObservationTracker observed_tower_tracker;
    // Display-state hysteresis for the published tower cards. It never adds
    // evidence; it only decides whether a card with no current observation is
    // still on screen, and for how long (see b132_card_stability.hpp).
    nvwa::b132::CardDisplayStability card_stability;
    int64_t display_rearm=0;uint64_t display_reset_count=0,cert_reset_count=0;
    size_t multi_tower_rotation=0;
    // The cropped-base probe votes on a 45-point RGB-D grid under the current
    // middle CAD. With few samples it flips on single-frame depth noise, and
    // its verdict drives partial_full, which changes both the tower type and
    // the displayed box extent. Hold a confirmed verdict across short probe
    // dropouts with a hard expiry. This is a bounded structural verdict, not
    // box history: the box still comes from the current frame.
    struct CroppedBaseVerdict{int64_t track=0;int color=-1;int pending=-1;int pending_count=0;int64_t seen=0,last_ok=0;};
    std::array<CroppedBaseVerdict,4> cropped_base_verdict{};
    const auto reset_consensus=[&](bool reset_display=true,int64_t reanchor_stamp=0,bool continuous_image=false){
      ++cert_reset_count;
      pair_depth_history_={};
      multi_tower_rotation=0;b121_tracker_.reset();
      if(reset_display){face_preview_={};upper_filter_={};++display_reset_count;geometry_box_kalman_.reset();geometry_display_kalman_.reset();lower_pose_kalman_.reset();b131_unverified_pose_kalman_.reset();b131_unverified_seg_kalman_.reset();tower_semantic.reset();
        if(continuous_image)observed_tower_tracker.clearGeometryIds();
        else{
          if(reanchor_stamp>0)observed_tower_tracker.resetReference(reanchor_stamp);
          else observed_tower_tracker.reset();
        }
        if(continuous_image)card_stability.clearGeometry();
        else card_stability.reset();
        cropped_base_verdict={};weighted_tracker_.reset();
        far_cloud_history_.clear();
      }
      // Expired RGB-D work is not evidence that an object disappeared. Keep material
      // track IDs across reset_consensus(false); clear them only on a full reset.
      tower_pose_display.reset();tower_face_mode.reset();top_display_association.reset();flip_color_display.reset();unique_top_color.reset();flip_preview_target.invalidate();motion_filter.reset();geometry_fair_.reset();flip_stabilizer_.reset();local_flip_stabilizer_.reset();flip_axes_.clear();
    };
    for(;;){
      std::shared_ptr<Job> request;
      {
        std::unique_lock<std::mutex> lock(geometry_mutex_);
        geometry_cv_.wait(lock,[this]{return geometry_stop_||geometry_pending_;});
        if(geometry_stop_)return;
        request=std::move(geometry_pending_);geometry_pending_.reset();
      }
      try {
        if(!fresh(request->stamp_ns)){reset_consensus(false);++geometry_expired_;continue;}
        const auto begin=steadyNs();
        const auto& input_image=*request->image;
        if(!input_image.width||!input_image.height||input_image.width>4096||input_image.height>4096||
           input_image.step<size_t(input_image.width)*3||input_image.data.size()<size_t(input_image.step)*input_image.height||
           (input_image.encoding!="rgb8"&&input_image.encoding!="bgr8")){
          reset_consensus();++geometry_errors_;continue;
        }
        GeometryRequest r;
        // Preserve the original geometry working resolution and algorithm inputs.
        const double scale=std::min(640.0/input_image.width,360.0/input_image.height);
        const int w=std::max(1,int(std::lround(input_image.width*scale)));
        const int h=std::max(1,int(std::lround(input_image.height*scale)));
        r.base.create(h,w,CV_8UC3);r.sx=double(w)/input_image.width;r.sy=double(h)/input_image.height;
        r.job=std::make_shared<Job>(*request);
        mergeFlags(*r.job,r.merged_seg,r.merged_pose);
        const auto active_epoch=calibration_epoch_->load();
        if(geometry_epoch!=active_epoch){
          reset_consensus();track_reference.reset();
          previous_track_gray.release();previous_track_stamp=0;previous_track_frame.clear();
          previous_vo_gray.release();previous_vo_depth.release();previous_vo_stamp=0;previous_vo_frame.clear();
          visual_world_from_optical.setIdentity();visual_world_initialized=false;
          geometry_epoch=active_epoch;
        }
        if(r.job->rgbd.calibration_epoch!=active_epoch)
          r.job->rgbd=captureRgbd(*r.job->image,r.job->stamp_ns,"EPOCH_RECHECK");
        if(!coherent(r.job->rgbd))
          improveRgbd(r.job->rgbd,captureRgbd(*r.job->image,r.job->stamp_ns,"VISUAL_ODOM"));
        const auto& im=*r.job->image;
        cv::Mat raw(int(im.height),int(im.width),CV_8UC3,const_cast<uint8_t*>(im.data.data()),im.step);
        cv::resize(raw,r.base,r.base.size(),0,0,cv::INTER_AREA);
        if(im.encoding=="rgb8")cv::cvtColor(r.base,r.base,cv::COLOR_RGB2BGR);
        cv::Mat current_track_gray,current_vo_gray;
        cv::cvtColor(r.base,current_track_gray,cv::COLOR_BGR2GRAY);
        cv::cvtColor(raw,current_vo_gray,im.encoding=="rgb8"?cv::COLOR_RGB2GRAY:cv::COLOR_BGR2GRAY);
        auto optical_hints=weighted_tracker_.associationHints(r.job->stamp_ns);
        std::vector<cv::Rect2d> excluded_work,excluded_full;
        for(const auto& hint:optical_hints){
          const cv::Rect2d full(hint.box[0],hint.box[1],hint.box[2]-hint.box[0],hint.box[3]-hint.box[1]);
          excluded_full.push_back(full);excluded_work.emplace_back(full.x*r.sx,full.y*r.sy,full.width*r.sx,full.height*r.sy);
        }
        bool flow_pair_valid=!previous_track_gray.empty()&&previous_track_stamp>0&&
          r.job->stamp_ns>previous_track_stamp&&r.job->stamp_ns-previous_track_stamp<=120000000LL&&
          previous_track_frame==im.header.frame_id&&previous_track_gray.size()==current_track_gray.size();
        std::optional<b54::TowerCameraMotionResult> camera_motion_2d;
        if(flow_pair_valid)camera_motion_2d=b54::estimateTowerCameraMotion(previous_track_gray,current_track_gray,excluded_work);
        // Keep the measured image warp separate from the odometry frame:
        // losing VO may clear 3D history after flow was already computed.
        nvwa::b132::PairMotion pair_motion;
        if(r.job->zoom_mode==7&&camera_motion_2d&&camera_motion_2d->inliers>=50&&
           camera_motion_2d->inlier_ratio>=.30&&camera_motion_2d->rms<=1.8){
          const auto& A=camera_motion_2d->affine;
          pair_motion.from=previous_track_stamp;pair_motion.to=r.job->stamp_ns;
          const char* face_match=std::getenv("B132_VISIBLE_FACE_MATCH");
          pair_motion.allow_face_match=face_match&&std::string_view(face_match)!="0";
          pair_motion.affine={{A(0,0),A(0,1)*r.sy/r.sx,A(0,2)/r.sx,
            A(1,0)*r.sx/r.sy,A(1,1),A(1,2)/r.sy}};
        }
        // Query once at the original acquisition timestamp, with zero wait.
        // Do not transform CAD/flip/display data: only association gets odom centers.
        nvwa::TrackReferencePose track_pose;
        if(track_use_odom_&&flip_tf_&&r.job->image->header.frame_id!="odom"){
          try{
            const auto tf=flip_tf_->lookupTransform("odom",r.job->image->header.frame_id,
              rclcpp::Time(r.job->image->header.stamp,get_clock()->get_clock_type()),rclcpp::Duration::from_seconds(0.));
            const auto& q=tf.transform.rotation;Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
            const auto& t=tf.transform.translation;
            if(rot.coeffs().allFinite()&&std::abs(rot.norm()-1.)<.01&&
               std::isfinite(t.x)&&std::isfinite(t.y)&&std::isfinite(t.z)){
              const Eigen::Matrix3d R=rot.normalized().toRotationMatrix();
              for(int i=0;i<3;++i)for(int j=0;j<3;++j)track_pose.rotation[3*i+j]=R(i,j);
              track_pose.translation={t.x,t.y,t.z};track_pose.valid=true;
            }
          }catch(const tf2::TransformException&){}
        }
        const bool odom_tf_valid=track_pose.valid;
        bool visual_odom_fresh=false,visual_odom_held=false,visual_odom_init=false,visual_odom_reanchored=false;
        std::optional<b54::TowerRgbdMotionResult> visual_motion;
        cv::Mat current_vo_depth;
        const auto& depth_msg=r.job->rgbd.depth;const auto& info_msg=r.job->rgbd.info;
        if(!odom_tf_valid&&coherent(r.job->rgbd)&&!r.job->rgbd.cached_calibration&&
           r.job->rgbd.calibration_epoch==active_epoch&&
           depth_msg&&info_msg&&depth_msg->width==im.width&&depth_msg->height==im.height&&
           !depth_msg->is_bigendian&&depth_msg->data.size()>=size_t(depth_msg->step)*depth_msg->height){
          if(depth_msg->encoding=="16UC1"&&depth_msg->step>=depth_msg->width*2u)
            current_vo_depth=cv::Mat(int(depth_msg->height),int(depth_msg->width),CV_16UC1,const_cast<uint8_t*>(depth_msg->data.data()),depth_msg->step);
          else if(depth_msg->encoding=="32FC1"&&depth_msg->step>=depth_msg->width*4u)
            current_vo_depth=cv::Mat(int(depth_msg->height),int(depth_msg->width),CV_32FC1,const_cast<uint8_t*>(depth_msg->data.data()),depth_msg->step);
          if(depth_msg->header.frame_id!=im.header.frame_id)current_vo_depth.release();
        }
        cv::Mat camera_K,camera_D;
        if(info_msg){
          camera_K=cv::Mat(3,3,CV_64F);
          const double kx=info_msg->width?double(im.width)/info_msg->width:1.;
          const double ky=info_msg->height?double(im.height)/info_msg->height:1.;
          camera_K.at<double>(0,0)=info_msg->k[0]*kx;camera_K.at<double>(0,1)=info_msg->k[1]*kx;camera_K.at<double>(0,2)=info_msg->k[2]*kx;
          camera_K.at<double>(1,0)=info_msg->k[3]*ky;camera_K.at<double>(1,1)=info_msg->k[4]*ky;camera_K.at<double>(1,2)=info_msg->k[5]*ky;
          camera_K.at<double>(2,0)=info_msg->k[6];camera_K.at<double>(2,1)=info_msg->k[7];camera_K.at<double>(2,2)=info_msg->k[8];
          if(!info_msg->d.empty())camera_D=cv::Mat(1,int(info_msg->d.size()),CV_64F,const_cast<double*>(info_msg->d.data())).clone();
        }
        if(odom_tf_valid){
          visual_world_initialized=false;visual_world_from_optical.setIdentity();
          previous_vo_gray.release();previous_vo_depth.release();previous_vo_stamp=0;previous_vo_frame.clear();
        }else if(!current_vo_depth.empty()&&!camera_K.empty()){
          const bool vo_pair=visual_world_initialized&&!previous_vo_gray.empty()&&!previous_vo_depth.empty()&&
            previous_vo_stamp>0&&r.job->stamp_ns>previous_vo_stamp&&r.job->stamp_ns-previous_vo_stamp<=120000000LL&&
            previous_vo_frame==im.header.frame_id&&previous_vo_gray.size()==current_vo_gray.size()&&previous_vo_depth.size()==current_vo_depth.size();
          if(vo_pair)visual_motion=b54::estimateTowerRgbdMotion(previous_vo_gray,current_vo_gray,previous_vo_depth,current_vo_depth,camera_K,camera_D,excluded_full);
          if(visual_motion){
            Eigen::Isometry3d current_from_previous=Eigen::Isometry3d::Identity();
            for(int i=0;i<3;++i)for(int j=0;j<3;++j)current_from_previous.linear()(i,j)=visual_motion->rotation(i,j);
            for(int i=0;i<3;++i)current_from_previous.translation()(i)=visual_motion->translation[i];
            visual_world_from_optical=visual_world_from_optical*current_from_previous.inverse();
            visual_odom_fresh=true;previous_vo_gray=current_vo_gray.clone();previous_vo_depth=current_vo_depth.clone();
            previous_vo_stamp=r.job->stamp_ns;previous_vo_frame=im.header.frame_id;
          }else if(vo_pair&&r.job->stamp_ns-previous_vo_stamp<=120000000LL){
            visual_odom_held=true;
          }else{
            if(visual_world_initialized&&previous_vo_stamp>0)visual_odom_reanchored=true;
            visual_world_from_optical.setIdentity();visual_world_initialized=true;visual_odom_init=true;
            previous_vo_gray=current_vo_gray.clone();previous_vo_depth=current_vo_depth.clone();previous_vo_stamp=r.job->stamp_ns;previous_vo_frame=im.header.frame_id;
          }
        }else if(!odom_tf_valid&&visual_world_initialized&&previous_vo_stamp>0&&
                 r.job->stamp_ns>previous_vo_stamp&&r.job->stamp_ns-previous_vo_stamp<=120000000LL){
          visual_odom_held=true;
        }else if(!odom_tf_valid&&visual_world_initialized){
          visual_world_initialized=false;visual_odom_reanchored=true;
        }
        if(!odom_tf_valid&&visual_world_initialized&&(visual_odom_fresh||visual_odom_held||visual_odom_init)){
          track_pose.valid=true;
          for(int i=0;i<3;++i)for(int j=0;j<3;++j)track_pose.rotation[size_t(3*i+j)]=visual_world_from_optical.linear()(i,j);
          track_pose.translation={visual_world_from_optical.translation().x(),visual_world_from_optical.translation().y(),visual_world_from_optical.translation().z()};
        }
        auto reference=track_reference.update(r.job->stamp_ns,im.header.frame_id,odom_tf_valid?"odom":"visual_odom",track_pose);
        const std::string transition_reason=reference.reason;
        if(reference.world&&!odom_tf_valid)reference.reason=visual_odom_fresh?"RGBD_VISUAL_ODOM":visual_odom_held?"RGBD_VISUAL_ODOM_HELD":"RGBD_VISUAL_ODOM_INIT";
        Eigen::Matrix3d odom_from_optical=Eigen::Matrix3d::Identity();
        if(reference.world)for(int i=0;i<3;++i)for(int j=0;j<3;++j)odom_from_optical(i,j)=track_pose.rotation[size_t(3*i+j)];
        // VO can establish a new local origin even without a TF transition.
        // Never project earlier clouds into that origin.
        const bool local_restart=r.job->zoom_mode==7&&!odom_tf_valid&&visual_odom_reanchored;
        const bool grid_changed=r.job->zoom_mode==7&&
          (previous_grid_width!=im.width||previous_grid_height!=im.height);
        previous_grid_width=im.width;previous_grid_height=im.height;
        int reference_event=0; // replay: normal, local re-match, hard reset, continuous image
        if(reference.changed||local_restart||grid_changed){
          const bool reference_discontinuity=visual_odom_reanchored||grid_changed||
            transition_reason=="NON_MONOTONIC_STAMP"||transition_reason=="START"||transition_reason=="FRAME_CHANGED"||
            transition_reason=="TF_RECOVERED"||transition_reason=="TF_LOST"||transition_reason=="TF_JUMP";
          const bool continuous_image=local_restart&&!reference.changed&&!grid_changed&&!im.header.frame_id.empty();
          const bool reanchor=r.job->zoom_mode==7&&!odom_tf_valid&&!grid_changed&&!im.header.frame_id.empty()&&
            (transition_reason=="TF_LOST"||transition_reason=="TF_RECOVERED"||
             (local_restart&&transition_reason=="TF_JUMP"));
          reference_event=continuous_image?3:reanchor?1:reference_discontinuity?2:0;
          if(r.job->zoom_mode==7&&!reference_discontinuity)far_cloud_history_.clear();
          reset_consensus(reference_discontinuity,reanchor?r.job->stamp_ns:0,continuous_image);
          previous_track_gray.release();previous_track_stamp=0;previous_track_frame.clear();
          optical_hints.clear();flow_pair_valid=false;camera_motion_2d.reset();
        }
        const bool reference_motion_valid=odom_tf_valid||visual_odom_fresh||visual_odom_init;
        const std::string reference_source=odom_tf_valid?"ODOM":visual_odom_fresh?"RGBD_VISUAL_ODOM":
          visual_odom_held?"RGBD_VISUAL_ODOM_HELD":visual_odom_init?"RGBD_VISUAL_ODOM_INIT":"OPTICAL_LOCAL";
        // Explicitly configured frame must be gravity aligned (+Z up).
        // Missing acquisition-time TF is UNKNOWN, never an optical fallback.
        Eigen::Vector3d gravity_up(0,-1,0);
        bool gravity_valid=!use_imu_gravity_&&gravity_frame_.empty()&&level_assumed_;
        std::string gravity_source=gravity_valid?"OPTICAL_LEVEL_ASSUMPTION":"NONE";
        nvwa::ImuGravitySample imu_sample;
        int64_t gravity_age=-1,imu_age=-1;
        if(use_imu_gravity_){
          {std::lock_guard<std::mutex> lock(imu_mutex_);imu_sample=imu_gravity_.at(r.job->stamp_ns);}
          gravity_source=imu_sample.source;
          if(imu_sample.stamp>0)imu_age=r.job->stamp_ns-imu_sample.stamp;
          if(imu_sample.anchor_stamp>0)gravity_age=r.job->stamp_ns-imu_sample.anchor_stamp;
          if(imu_sample.valid&&flip_tf_){
            gravity_source="IMU_TF_UNAVAILABLE";
            try{
              Eigen::Vector3d u(imu_sample.up[0],imu_sample.up[1],imu_sample.up[2]);
              if(imu_sample.frame!=r.job->image->header.frame_id){
                // Rotate a free vector, never apply the TF translation.
                const auto tf=flip_tf_->lookupTransform(r.job->image->header.frame_id,imu_sample.frame,
                  rclcpp::Time(imu_sample.stamp,get_clock()->get_clock_type()),rclcpp::Duration::from_seconds(0.));
                const auto& q=tf.transform.rotation;Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
                if(rot.coeffs().allFinite()&&std::abs(rot.norm()-1.)<.01)u=rot.normalized()*u;
                else u.setZero();
              }
              if(u.allFinite()&&std::abs(u.norm()-1.)<1e-6){
                gravity_up=u;gravity_valid=true;gravity_source=imu_sample.source;
              }
            }catch(const tf2::TransformException&){}
          }
        }else if(!gravity_frame_.empty()){
          gravity_source="TF_UNAVAILABLE";
          if(flip_tf_&&gravity_frame_!=r.job->image->header.frame_id&&r.job->stamp_ns>0){
            try{
              const auto tf=flip_tf_->lookupTransform(gravity_frame_,r.job->image->header.frame_id,
                rclcpp::Time(r.job->image->header.stamp,get_clock()->get_clock_type()),rclcpp::Duration::from_seconds(0.));
              const auto& q=tf.transform.rotation;Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
              if(rot.coeffs().allFinite()&&std::abs(rot.norm()-1.)<.01){
                gravity_up=rot.normalized().inverse()*Eigen::Vector3d::UnitZ();
                gravity_valid=gravity_up.allFinite()&&std::abs(gravity_up.norm()-1.)<1e-6;
                if(gravity_valid)gravity_source="CONFIGURED_GRAVITY_TF";
                else gravity_up=Eigen::Vector3d(0,-1,0);
              }
            }catch(const tf2::TransformException&){}
          }
        }
        if(!use_imu_gravity_&&gravity_frame_.empty()&&odom_tf_valid&&level_assumed_){
          // REP-103 odom is Z-up. Rotate gravity into the current optical frame
          // so camera roll/pitch is not mistaken for tower tilt.
          const Eigen::Vector3d up=odom_from_optical.transpose()*Eigen::Vector3d::UnitZ();
          if(up.allFinite()&&std::abs(up.norm()-1.)<1e-6){
            gravity_up=up;gravity_valid=true;gravity_source="ODOM_Z_UP";
          }
        }
        if(!use_imu_gravity_&&gravity_frame_.empty()&&!odom_tf_valid&&level_assumed_&&
           visual_world_initialized&&(reference_motion_valid||visual_odom_held)){
          // The visual reference starts in the initial optical frame.
          // Preserve that initial level assumption through measured rotation.
          gravity_up=visual_world_from_optical.linear().transpose()*Eigen::Vector3d(0,-1,0);
          gravity_valid=gravity_up.allFinite()&&std::abs(gravity_up.norm()-1.)<1e-6;
          gravity_source=gravity_valid?
            (visual_odom_held?"VISUAL_ODOM_INITIAL_LEVEL_HELD":"VISUAL_ODOM_INITIAL_LEVEL"):"NONE";
        }
        if(use_imu_gravity_&&!gravity_valid){
          // Do not reset material IDs or display tracking on an IMU dropout.
          // Revoke only the gravity-dependent physical evidence.
          tower_semantic.invalidateGravityEvidence();cropped_base_verdict={};
          local_flip_stabilizer_.reset();flip_stabilizer_.reset();flip_axes_.clear();
          unique_top_color.reset();flip_color_display.reset();top_display_association.reset();
          flip_preview_target.invalidate();tower_pose_display.reset();
        }
        const Eigen::Matrix3d level_from_optical=nvwa::opticalGravityLevelRotation(gravity_up);
        const Eigen::Matrix3d optical_from_level=level_from_optical.transpose();
        Array task;task.header=r.job->image->header;
        Status summary;summary.name="b53/frame";summary.hardware_id=task.header.frame_id;
        summary.level=Status::OK;summary.message="DIAGNOSTIC_ONLY";
        add(summary,"execution_authorized","false");
        add(summary,"display_reset_count",std::to_string(display_reset_count));
        add(summary,"cert_reset_count",std::to_string(cert_reset_count));
        add(summary,"sequence",std::to_string(r.job->sequence));
        // Separate ROS acquisition timestamp from monotonic software stages.
        // The first duration includes upstream driver/transport and clock error.
        const auto stage=[&](const char* key,int64_t a,int64_t b){
          add(summary,key,a>0&&b>=a?cv::format("%.3f",(b-a)*1e-6):"--");
        };
        stage("stamp_to_rgb_rx_ms",r.job->stamp_ns,r.job->rx_ros_ns);
        stage("rgb_rx_to_dispatch_ms",r.job->rx_steady_ns,r.job->dispatch_begin_ns);
        stage("dispatch_preprocess_ms",r.job->dispatch_begin_ns,r.job->preprocess_end_ns);
        stage("preprocess_to_pair_done_ms",r.job->preprocess_end_ns,r.job->pair_done_ns);
        stage("pair_done_to_geometry_ms",r.job->pair_done_ns,begin);
        stage("pair_done_to_roi_ms",r.job->pair_done_ns,r.job->roi_begin_ns);
        stage("roi_stage_ms",r.job->roi_begin_ns,r.job->roi_done_ns);
        stage("roi_done_to_geometry_ms",r.job->roi_done_ns,begin);
        add(summary,"track_reference",reference_source);
        add(summary,"track_reference_epoch",std::to_string(reference.epoch));
        add(summary,"track_reference_reason",reference.reason);
        if(r.job->zoom_mode==7){
          add(summary,"b132_reference_event",std::to_string(reference_event));
          if(pair_motion.usable(pair_motion.from,r.job->stamp_ns)){
            const auto& a=pair_motion.affine;
            add(summary,"b132_pair_affine",std::to_string(pair_motion.from)+","+
              cv::format("%.9f,%.9f,%.6f,%.9f,%.9f,%.6f",a[0],a[1],a[2],a[3],a[4],a[5]));
          }
        }
        add(summary,"track_odom_tf_valid",odom_tf_valid?"true":"false");
        add(summary,"track_odom_enabled",track_use_odom_?"true":"false");
        add(summary,"track_visual_odom_valid",visual_world_initialized?"true":"false");
        add(summary,"track_visual_odom_fresh",visual_odom_fresh?"true":"false");
        add(summary,"track_visual_odom_held",visual_odom_held?"true":"false");
        add(summary,"track_visual_odom_reanchored",visual_odom_reanchored?"true":"false");
        add(summary,"track_visual_odom_features",visual_motion?std::to_string(visual_motion->features):"0");
        add(summary,"track_visual_odom_tracked",visual_motion?std::to_string(visual_motion->tracked):"0");
        add(summary,"track_visual_odom_depth_valid",visual_motion?std::to_string(visual_motion->depth_valid):"0");
        add(summary,"track_visual_odom_inliers",visual_motion?std::to_string(visual_motion->inliers):"0");
        add(summary,"track_visual_odom_ratio",visual_motion?cv::format("%.3f",visual_motion->inlier_ratio):"--");
        add(summary,"track_visual_odom_rms_m",visual_motion?cv::format("%.4f",visual_motion->rms):"--");
        add(summary,"track_visual_odom_translation_m",visual_motion?cv::format("%.4f",visual_motion->translation_m):"--");
        add(summary,"track_visual_odom_rotation_deg",visual_motion?cv::format("%.2f",visual_motion->rotation_deg):"--");
        add(summary,"track_camera_flow_features",camera_motion_2d?std::to_string(camera_motion_2d->features):"0");
        add(summary,"track_camera_flow_inliers",camera_motion_2d?std::to_string(camera_motion_2d->inliers):"0");
        add(summary,"track_camera_flow_ratio",camera_motion_2d?cv::format("%.3f",camera_motion_2d->inlier_ratio):"--");
        add(summary,"track_camera_flow_rms",camera_motion_2d?cv::format("%.3f",camera_motion_2d->rms):"--");
        add(summary,"track_camera_flow_dx_px",camera_motion_2d?cv::format("%.1f",camera_motion_2d->dx):"--");
        add(summary,"track_camera_flow_dy_px",camera_motion_2d?cv::format("%.1f",camera_motion_2d->dy):"--");
        add(summary,"track_camera_flow_angle_deg",camera_motion_2d?cv::format("%.2f",camera_motion_2d->angle*180./CV_PI):"--");
        add(summary,"track_camera_flow_scale",camera_motion_2d?cv::format("%.4f",camera_motion_2d->scale):"--");
        add(summary,"merged_pose",std::to_string(std::count(r.merged_pose.begin(),r.merged_pose.end(),true)));
        add(summary,"merged_seg",std::to_string(std::count(r.merged_seg.begin(),r.merged_seg.end(),true)));
        add(summary,"seg_total",std::to_string(r.job->seg_frame.instances.size()));
        add(summary,"level_assumed",level_assumed_?"true":"false");
        add(summary,"tower_gravity_valid",gravity_valid?"true":"false");
        add(summary,"imu_gravity_enabled",use_imu_gravity_?"true":"false");
        add(summary,"tower_gravity_frame",use_imu_gravity_?imu_sample.frame:gravity_frame_);
        add(summary,"tower_gravity_age_ns",std::to_string(gravity_age));
        add(summary,"imu_sample_age_ns",std::to_string(imu_age));
        add(summary,"imu_static_ok",imu_sample.static_ok?"true":"false");
        add(summary,"imu_static_count",std::to_string(imu_sample.quiet_count));
        add(summary,"imu_accel_norm",cv::format("%.4f",imu_sample.accel_norm));
        add(summary,"imu_raw_accel_norm",cv::format("%.4f",imu_sample.raw_accel_norm));
        add(summary,"imu_accel_calibration",imu_accel_calibrated_?"USER_DIAGONAL":"DRIVER_ONLY");
        add(summary,"imu_static_reason",imu_sample.static_reason);
        add(summary,"imu_gyro_norm",cv::format("%.4f",imu_sample.gyro_norm));
        add(summary,"tower_gravity_tilt_deg",gravity_valid?cv::format("%.3f",57.295779513*std::acos(std::clamp(-gravity_up.y(),-1.,1.))):std::string("--"));
        add(summary,"tower_gravity_up_optical",gravity_valid?cv::format("%.6f,%.6f,%.6f",gravity_up.x(),gravity_up.y(),gravity_up.z()):std::string("UNKNOWN"));
        add(summary,"split_assumed",split_assumed_?"true":"false");
        task.status.push_back(std::move(summary));
        // Start the lower panel from clean RGB. Raw top boxes and masks are
        // intentionally confined to LIVE RGB until same-frame geometry agrees.
        cv::Mat verified_upper;
        if(render_enabled_&&verifiedUpperPreview())verified_upper=r.base.clone();
        const auto duplicates=nvwa::duplicatePreviewMasks(r.job->seg_frame.instances,r.merged_seg,
          int(im.width),int(im.height));
        add(task.status[0],"duplicate_seg",std::to_string(std::count(duplicates.begin(),duplicates.end(),true)));
        // Geometry/association only. Keep raw upper panel and raw ROS output.
        for(size_t i=0;i<duplicates.size();++i)if(duplicates[i])r.merged_seg[i]=true;
        std::vector<int> association(r.job->pose_boxes.size(),-1);
        std::vector<bool> rejected(r.job->seg_frame.instances.size(),false),measured_ok(rejected.size(),false);
        std::vector<WeightedRow> weighted;
        std::vector<BorderAuditRequest> border_requests;
        // Capture the original Seg count before the existing recovery path
        // appends synthetic masks. Only those original masks enter shadow.
        std::vector<B123LegacyEvidence> b123_legacy(b123_shadow_?r.job->seg_frame.instances.size():0);
        std::vector<B123SamplingEvidence> b123_sampling(r.job->seg_frame.instances.size());
        const bool display_kf=display_kalman_enabled_;
        add(task.status[0],"display_kalman_enabled",display_kf?"true":"false");
        geometry_display_kalman_.begin(r.job->stamp_ns);
        const bool capture_frame=!events&&!capture_dir.empty()&&capture_count<48&&steadyNs()>=capture_next_ns&&
          r.job->rgbd.depth&&r.job->rgbd.info;
        if(capture_frame)capture_next_ns=steadyNs()+1500000000LL;
        if(events){
          add(task.status[0],"b131_capture_enqueued",std::to_string(recorder.count()));
          add(task.status[0],"b131_capture_dropped",std::to_string(recorder.dropped()));
        }
        nvwa::DisplayCameraMotion display_motion;
        if(camera_motion_2d){display_motion.valid=true;const auto& A=camera_motion_2d->affine;
          display_motion.affine={{A(0,0),A(0,1),A(0,2),A(1,0),A(1,1),A(1,2)}};}
        const auto detail=drawDepthGeometry(*r.job,r.base,r.sx,r.sy,r.merged_seg,r.merged_pose,task,
          association,rejected,measured_ok,weighted,track_pose,reference.world,reference_motion_valid,
          display_motion,gravity_valid,gravity_up,nvwa::b131::assumedStackGravity(gravity_source),
          border_requests,b123_legacy,b123_sampling);
        // The pair verifier can measure both bases even when the single-mask
        // path missed a valid square. Reuse those same-acquisition CADs on
        // unique raw rows so ordinary tracking and tower contact can see them.
        size_t measured_pair_layers_reused=0;
        if(r.job->zoom_mode==7){
          const auto reuse=[&](const std::optional<nvwa::b131::VerifiedPair>& pair){
            if(!pair||!pair->measured_bases)return;
            std::array<WeightedRow*,2> rows{};
            for(int k=0;k<2;++k){
              const auto& b=pair->boxes[k];
              for(auto& w:weighted){
                const auto& o=w.observation;
                if(!w.current_raw_mask||w.inferred||w.b130_coasted||w.metric_top||
                   o.mixed||o.observed_color!=b.class_id||(o.cls.id>=0&&o.cls.id!=b.class_id))continue;
                const nvwa::PoseBox mask_box{float(o.box[0]),float(o.box[1]),float(o.box[2]),float(o.box[3]),1.f,b.class_id};
                if(nvwa::bboxIoU(mask_box,b)<.65f)continue;
                if(rows[k])return;
                rows[k]=&w;
              }
              if(!rows[k])return;
              const auto& c=pair->measured_bases->at(k);
              if(rows[k]->cube&&(rows[k]->cube->inferred||std::abs(rows[k]->cube->edge-.35)>.001||
                 (rows[k]->cube->center-c.center).norm()>.06))return;
            }
            if(rows[0]==rows[1])return;
            for(int k=0;k<2;++k){
              auto& w=*rows[k];if(w.cube)continue;
              const auto& c=pair->measured_bases->at(k);
              w.cube=w.shown_cube=c;
              w.observation.center={c.center.x(),c.center.y(),c.center.z()};
              w.observation.edge=c.edge;w.observation.depth=c.center.z();w.observation.has_center=true;
              w.observation.veto_top=true;
              add(task.status[w.row],"b132_measured_base_source","CURRENT_PAIR_INDEPENDENT_CAD");
              ++measured_pair_layers_reused;
            }
          };
          reuse(r.job->verified_pair);
          reuse(r.job->second_verified_pair);
          reuse(r.job->third_verified_pair);
        }
        add(task.status[0],"b132_measured_pair_layers_reused",std::to_string(measured_pair_layers_reused));
        b123_sampling.resize(r.job->seg_frame.instances.size());
        for(auto& a:b123_sampling)if(a.reason=="NOT_REACHED"){
          a.reason=detail;
          a.geom_fail_reason=detail.rfind("D ",0)==0?"FRAME_"+detail.substr(2):"FRAME_NOT_REACHED";
          a.stage="FRAME_SKIPPED";
        }
        // Three non-overlapping denominators: candidate admission, plane
        // measurement, and CAD. Legacy geometry_measured means plane, NOT CAD.
        size_t audit_attempted=0,audit_measured=0,audit_cad=0,audit_preplane=0,audit_skipped=0,audit_no_cad=0;
        std::map<std::string,size_t> before_plane,after_plane,not_attempted;
        for(const auto& a:b123_sampling){
          if(!a.attempted){++audit_skipped;++not_attempted[a.geom_fail_reason];continue;}
          ++audit_attempted;
          if(!a.plane_measured){++audit_preplane;++before_plane[a.geom_fail_reason];continue;}
          ++audit_measured;
          if(a.cad_available)++audit_cad;
          else {++audit_no_cad;++after_plane[a.geom_fail_reason];}
        }
        auto& geometry_summary=task.status[0];
        add(geometry_summary,"geom_audit_schema","T1_V1");
        add(geometry_summary,"geom_audit_candidates",std::to_string(b123_sampling.size()));
        add(geometry_summary,"geom_audit_attempted",std::to_string(audit_attempted));
        add(geometry_summary,"geom_audit_plane_measured",std::to_string(audit_measured));
        add(geometry_summary,"geom_audit_cad_available",std::to_string(audit_cad));
        add(geometry_summary,"geom_audit_preplane_failed",std::to_string(audit_preplane));
        add(geometry_summary,"geom_audit_postplane_failed",std::to_string(audit_no_cad));
        add(geometry_summary,"geom_audit_skipped",std::to_string(audit_skipped));
        add(geometry_summary,"track_enabled",b129_track_on_?"true":"false");
        add(geometry_summary,"track_new",std::to_string(b129_track_new_));
        add(geometry_summary,"track_confirmed",std::to_string(b129_track_confirmed_));
        add(geometry_summary,"track_coasted",std::to_string(b129_track_coasted_));
        add(geometry_summary,"track_live",std::to_string(b129_tracker_.live()));
        add(geometry_summary,"zoom_prepared",std::to_string(zoom_prepared_.load()));
        add(geometry_summary,"coast_marked",std::to_string(b129_coast_marked_));
        add(geometry_summary,"coast_outrange",std::to_string(b129_coast_outrange_));
        add(geometry_summary,"coast_lost",std::to_string(b129_coast_lost_));
        {
          const auto& cs=b129_tracker_.coast_stats();
          add(geometry_summary,"coast_calls",std::to_string(cs.calls));
          add(geometry_summary,"coast_no_start",std::to_string(cs.no_start));
          add(geometry_summary,"coast_no_track",std::to_string(cs.no_track));
          add(geometry_summary,"coast_no_track_empty",std::to_string(cs.no_track_empty));
          add(geometry_summary,"coast_no_track_busy",std::to_string(cs.no_track_busy));
          add(geometry_summary,"coast_unconfirmed",std::to_string(cs.unconfirmed));
          add(geometry_summary,"coast_no_cube",std::to_string(cs.no_cube));
          add(geometry_summary,"coast_degenerate",std::to_string(cs.degenerate));
          add(geometry_summary,"coast_expired",std::to_string(cs.expired));
          add(geometry_summary,"coast_capped",std::to_string(cs.capped));
          add(geometry_summary,"coast_ok",std::to_string(cs.ok));
        }
        for(const auto& x:before_plane)add(geometry_summary,"geom_preplane_fail_"+x.first,std::to_string(x.second));
        for(const auto& x:after_plane)add(geometry_summary,"geom_postplane_fail_"+x.first,std::to_string(x.second));
        for(const auto& x:not_attempted)add(geometry_summary,"geom_skipped_"+x.first,std::to_string(x.second));
        const auto audit_field=[&](const char* key)->std::string{
          for(const auto& v:geometry_summary.values)if(v.key==key)return v.value;
          return {};
        };
        const auto legacy_attempted=audit_field("geometry_attempted");
        const auto legacy_measured=audit_field("geometry_measured");
        const bool closed=audit_attempted==audit_measured+audit_preplane&&
          audit_measured==audit_cad+audit_no_cad&&b123_sampling.size()==audit_attempted+audit_skipped&&
          (legacy_attempted.empty()||legacy_attempted=="--"||legacy_attempted==std::to_string(audit_attempted))&&
          (legacy_measured.empty()||legacy_measured=="--"||legacy_measured==std::to_string(audit_measured));
        add(geometry_summary,"geom_audit_closed",closed?"true":"false");
        geometry_display_kalman_.finish();
        add(task.status[0],"geometry",detail);
        // Same-acquisition TOP duplicates must not create two physical
        // tracks, two independent direction votes or two tower candidates.
        // Preserve the rejected raw instance row for diagnosis.
        size_t duplicate_cad_top=0;
        if(observation_mode_=="r9_three_models"){
          std::vector<bool> duplicate(weighted.size(),false);
          const auto eligible=[](const WeightedRow& w){
            return w.cube&&!w.inferred&&!w.cube->inferred&&w.metric_top;
          };
          const auto score=[](const WeightedRow& w){
            return (w.pose_index>=0?4:0)+(w.direction>=0?2:0)+(w.current_raw_mask?1:0);
          };
          const auto set_value=[&](Status& row,const std::string& key,const std::string& value){
            for(auto& kv:row.values)if(kv.key==key){kv.value=value;return;}
            add(row,key,value);
          };
          for(size_t i=0;i<weighted.size();++i){
            if(duplicate[i]||!eligible(weighted[i]))continue;
            for(size_t j=i+1;j<weighted.size();++j){
              if(duplicate[j]||!eligible(weighted[j])||
                 !nvwa::duplicateMeasuredTop(weighted[i].observation,weighted[j].observation))continue;
              const size_t keep=score(weighted[j])>score(weighted[i])?j:i;
              const size_t drop=keep==i?j:i;
              auto& a=weighted[keep];const auto& b=weighted[drop];
              auto& row=task.status[b.row];
              add(row,"duplicate_cad_top_of_seg",std::to_string(a.seg_index));
              add(row,"duplicate_raw_top_candidate","true");
              row.name="b54/duplicate_top/"+std::to_string(b.seg_index);
              set_value(row,"top_candidate","false");set_value(row,"physical_top","false");
              if(a.direction>=0&&b.direction>=0&&a.direction!=b.direction){
                a.direction=-1;a.red_angle=-1.;a.red_axis.setZero();a.pure_front_color=-1;
                set_value(task.status[a.row],"up","UNKNOWN");
                set_value(task.status[a.row],"orientation_reason","DUPLICATE_DIRECTION_CONFLICT");
              }
              duplicate[drop]=true;++duplicate_cad_top;
              if(drop==i)break;
            }
          }
          size_t index=0;
          weighted.erase(std::remove_if(weighted.begin(),weighted.end(),[&](const auto&){return duplicate[index++];}),weighted.end());
        }
        add(task.status[0],"duplicate_cad_top",std::to_string(duplicate_cad_top));
        // Measured CAD always wins. A validated current stack may replace
        // a geometrically compatible older inferred display, never measured
        // evidence. Otherwise the coast can suppress the very recovery we need.
        size_t roi_retained=0,roi_duplicate=0,stack_retained=0,stack_duplicate=0,stack_superseded=0,stack_top_contacts=0,stack_stale_replaced=0,stack_base_contacts=0,stack_stale_cross_size=0,stack_lattice200_replaced=0;
        const char* assoc_env=std::getenv("B130_ASSOC_V3");
        const bool stack_assoc_v3=!assoc_env||std::string(assoc_env)!="0";
        const char* contact_env=std::getenv("B130_CONTACT_V4");
        const bool contact_v4=stack_assoc_v3&&(!contact_env||std::string(contact_env)!="0");
        const char* evidence_env=std::getenv("B130_EVIDENCE_V5");
        const bool competition_v5=contact_v4&&(!evidence_env||std::string(evidence_env)!="0");
        const auto unsupported_lattice_top=[&](const WeightedRow& w){
          if(!w.cube||!w.inferred||!w.cube->inferred||w.metric_top||
             w.cube->edge<.165||w.cube->edge>.235||w.observation.cls.id==2)return false;
          for(const auto& v:task.status[w.row].values)
            if(v.key=="span_lattice"&&v.value=="INFERRED")return true;
          return false;
        };
        std::vector<nvwa::TowerImageLayer> image_layers;
        // Current raw Seg boxes are used only to follow a previously measured
        // partial tower's image outline through CAD/PnP dropouts. Class 2 is a
        // presence-only reclassification cue; none of these boxes enters CAD,
        // tower assembly, task evidence, pose, or action authorization.
        if(r.job->zoom_mode==7&&r.job->seg_ok){
          const auto& raw_masks=r.job->seg_frame.instances;
          for(size_t i=0;i<raw_masks.size()&&image_layers.size()<32;++i){
            if(i<r.merged_seg.size()&&r.merged_seg[i])continue;
            const auto& b=raw_masks[i].box;
            if(b.class_id<0||b.class_id>2||!std::isfinite(b.score)||b.score<seg_conf_||
               !nvwa::validMergeBox(b))continue;
            image_layers.push_back({b.class_id,{{double(b.x1),double(b.y1),double(b.x2),double(b.y2)}}});
          }
        }
        const bool detail_v4=std::getenv("B130_CAPTURE_DIR")!=nullptr;
        add(task.status[0],"b130_contact_v4",contact_v4?"true":"false");
        if(detail_v4){
          // Stable row identity within this frame: seg_index is NOT unique
          // after recovery, splitting, and lattice expansion.
          for(const auto& w:weighted){
            auto& a=task.status[w.row];const auto& o=w.observation;
            add(a,"b130_audit_row",std::to_string(w.row));
            add(a,"b130_audit_seg",std::to_string(w.seg_index));
            add(a,"b130_audit_class",std::to_string(o.cls.id));
            add(a,"b130_audit_color",std::to_string(o.observed_color));
            add(a,"b130_audit_coasted",w.b130_coasted?"true":"false");
            add(a,"b130_audit_metric_top",w.metric_top?"true":"false");
            add(a,"b130_audit_raw_mask",w.current_raw_mask?"true":"false");
            add(a,"b130_audit_bbox",cv::format("%.2f,%.2f,%.2f,%.2f",o.box[0],o.box[1],o.box[2],o.box[3]));
            if(w.cube){
              const auto& c=*w.cube;
              add(a,"b130_audit_inferred",(w.inferred||c.inferred)?"true":"false");
              add(a,"b130_audit_edge_m",cv::format("%.6f",c.edge));
              add(a,"b130_audit_center_m",cv::format("%.6f,%.6f,%.6f",c.center.x(),c.center.y(),c.center.z()));
              add(a,"b130_audit_axes",cv::format("%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f",
                c.axes(0,0),c.axes(1,0),c.axes(2,0),c.axes(0,1),c.axes(1,1),c.axes(2,1),c.axes(0,2),c.axes(1,2),c.axes(2,2)));
            }
          }
        }
        if(observation_mode_=="r9_three_models"){
          const auto is_stack=[](const WeightedRow& w){return w.b130_layer>=0;};
          const auto is_b0=[&](const WeightedRow& w){
            for(const auto& v:task.status[w.row].values)
              if(v.key=="b129_roi_display_source"&&v.value=="B129_ROI_SPLIT")return true;
            return false;
          };
          std::vector<bool> drop(weighted.size(),false);
          for(size_t i=0;i<weighted.size();++i){
            const auto& cur=weighted[i];if(!is_stack(cur)||!cur.cube)continue;
            std::vector<size_t> supersede;bool conflict=false;
            for(size_t j=0;j<weighted.size();++j){
              const auto& old=weighted[j];
              if(i==j||drop[j]||!old.cube||old.b130_pnp_preview||(is_stack(old)&&j>i))continue;
              if(!nvwa::b129CubeOverlap(*cur.cube,*old.cube))continue;
              // A distinct measured TOP must not erase the upper inferred BASE
              // solely because two independently fitted nominal faces touch.
              if(stack_assoc_v3&&cur.b130_layer==1&&old.metric_top&&!old.inferred&&!old.cube->inferred&&
                  old.cube->edge>=.165&&old.cube->edge<=.235){
                const Eigen::Vector3d delta=old.cube->center-cur.cube->center;
                const Eigen::Vector3d up=cur.cube->axes.col(2);
                const double radius=old.cube->edge*.5*(old.cube->axes.transpose()*up).cwiseAbs().sum();
                if(nvwa::b130_display::topContact(delta.dot(up),delta.dot(cur.cube->axes.col(0)),
                    delta.dot(cur.cube->axes.col(1)),radius)){
                  ++stack_top_contacts;
                  add(task.status[cur.row],"b130_contact_top","DISTINCT_MEASURED_TOP");
                  continue;
                }
              }
              const int color=old.observation.observed_color;
              // The original SAT remains the collision detector. Separate
              // true duplicates from independent layers with a near contact.
              // Only a new inferred candidate is allowed this exception.
              if(contact_v4&&!is_stack(old)&&color==cur.observation.observed_color&&
                  old.cube->edge>=.30&&old.cube->edge<=.40){
                const Eigen::Vector3d delta=old.cube->center-cur.cube->center;
                const Eigen::Vector3d up=cur.cube->axes.col(2);
                const double radius=old.cube->edge*.5*(old.cube->axes.transpose()*up).cwiseAbs().sum();
                if(nvwa::b130_display::baseContact(delta.dot(up),delta.dot(cur.cube->axes.col(0)),
                    delta.dot(cur.cube->axes.col(1)),radius)){
                  ++stack_base_contacts;
                  if(detail_v4)add(task.status[cur.row],"b130_contact_base_row",std::to_string(old.row));
                  continue;
                }
              }
              // A stale optical-frame pose cannot veto a current independently
              // validated volume. It can be removed from DISPLAY_ONLY even if
              // it is a different size. Never remove a current measurement.
              const bool stale_conflict=contact_v4&&!is_stack(old)&&old.b130_coasted&&old.inferred&&old.cube->inferred;
              // The rejected 200mm lattice cells are a nominal decomposition
              // of a BASE/unknown observation, not independent TOP evidence.
              // They cannot veto a current material/ray-validated 350mm layer.
              const bool wrong_lattice=competition_v5&&!is_stack(old)&&unsupported_lattice_top(old);
              if(stale_conflict||wrong_lattice){supersede.push_back(j);continue;}
              const bool stale_same=stack_assoc_v3&&old.b130_coasted&&old.inferred&&
                old.cube->inferred&&color==cur.observation.observed_color&&
                std::abs(old.cube->edge-cur.cube->edge)<.015;
              const bool same=(color<0||color==cur.observation.observed_color)&&
                std::abs(old.cube->edge-cur.cube->edge)<.015&&
                ((old.cube->center-cur.cube->center).norm()<.15||stale_same);
              if(!is_stack(old)&&(old.inferred||old.cube->inferred)&&same)supersede.push_back(j);
              else {
                conflict=true;
                add(task.status[cur.row],"b130_conflict_edge_mm",cv::format("%.0f",old.cube->edge*1000.));
                add(task.status[cur.row],"b130_conflict_inferred",(old.inferred||old.cube->inferred)?"true":"false");
                add(task.status[cur.row],"b130_conflict_center",cv::format("%.5f,%.5f,%.5f",old.cube->center.x(),old.cube->center.y(),old.cube->center.z()));
                add(task.status[cur.row],"b130_conflict_seg",std::to_string(old.seg_index));
                if(detail_v4){
                  const Eigen::Vector3d delta=old.cube->center-cur.cube->center;
                  const Eigen::Vector3d local=cur.cube->axes.transpose()*delta;
                  add(task.status[cur.row],"b130_conflict_row",std::to_string(old.row));
                  add(task.status[cur.row],"b130_conflict_local_m",cv::format("%.6f,%.6f,%.6f",local.x(),local.y(),local.z()));
                  add(task.status[cur.row],"b130_conflict_coasted",old.b130_coasted?"true":"false");
                  add(task.status[cur.row],"b130_conflict_color",std::to_string(color));
                  add(task.status[cur.row],"b130_conflict_up_radius_m",cv::format("%.6f",old.cube->edge*.5*(old.cube->axes.transpose()*cur.cube->axes.col(2)).cwiseAbs().sum()));
                }
                break;
              }
            }
            if(conflict)drop[i]=true;
            else for(size_t j:supersede){
              drop[j]=true;++stack_superseded;
              if(competition_v5&&unsupported_lattice_top(weighted[j]))++stack_lattice200_replaced;
              if(weighted[j].b130_coasted){
                ++stack_stale_replaced;
                if(std::abs(weighted[j].cube->edge-cur.cube->edge)>.015)++stack_stale_cross_size;
              }
              if(detail_v4)add(task.status[weighted[j].row],"b130_superseded_by_row",std::to_string(cur.row));
            }
          }
          for(size_t i=0;i<weighted.size();++i){
            if(drop[i]||!is_b0(weighted[i])||!weighted[i].cube)continue;
            for(size_t j=0;j<weighted.size();++j){
              if(i==j||drop[j]||!weighted[j].cube||weighted[j].b130_pnp_preview||(is_b0(weighted[j])&&j>i))continue;
              if(!nvwa::b129CubeOverlap(*weighted[i].cube,*weighted[j].cube))continue;
              drop[i]=true;break;
            }
          }
          // PnP candidates are last. They may replace only a same-instance
          // coast; existing measured or current stack volumes keep priority.
          size_t pnp_retained=0,pnp_duplicate=0,pnp_face_updates=0;
          for(size_t i=0;i<weighted.size();++i){
            const auto& cur=weighted[i];if(!cur.b130_pnp_preview||!cur.cube||drop[i])continue;
            std::vector<size_t> stale;
            size_t face_update=weighted.size();
            bool conflict=false;
            for(size_t j=0;j<weighted.size();++j){
              const auto& old=weighted[j];if(i==j||drop[j]||!old.cube||(old.b130_pnp_preview&&j>i))continue;
              if(old.b130_coasted&&old.inferred&&old.cube->inferred&&old.seg_index==cur.seg_index&&
                 std::abs(old.cube->edge-cur.cube->edge)<.015){stale.push_back(j);continue;}
              if(!nvwa::b129CubeOverlap(*cur.cube,*old.cube))continue;
              // Preserve distinct adjacent touching layers. Reject actual
              // duplicate or grossly overlapping volumes, not contact.
              const Eigen::Vector3d delta=old.cube->center-cur.cube->center;
              const bool same_size=std::abs(cur.cube->edge-old.cube->edge)<.015;
              const double penetration_limit=.04;
              bool substantial=true;
              for(int k=0;k<3;++k){
                const Eigen::Vector3d axis=cur.cube->axes.col(k);
                const double extent=cur.cube->edge*.5+old.cube->edge*.5*(old.cube->axes.transpose()*axis).cwiseAbs().sum();
                if(extent-std::abs(delta.dot(axis))<=penetration_limit)substantial=false;
              }
              if(!substantial&&!(same_size&&delta.norm()<.12))continue;
              // Tentative until all remaining overlaps have been checked.
              // A 350 mm lattice cell inherits its whole parent's 2D box.
              // Compare the actual 3D cell, never IoU with that parent box.
              if((cur.b130_pnp_partial||cur.b130_pnp_volume)&&!is_stack(old)&&!old.b130_pnp_preview&&
                 nvwa::b131::replacesPlaceholder(cur.b131_child_parent,old.seg_index,
                   old.b131_lattice||old.b130_coasted,
                   !old.inferred||!old.cube->inferred||old.metric_top||old.observation.cls.id==2,
                   cur.observation.observed_color,old.observation.observed_color,
                   cur.cube->edge,old.cube->edge,delta.norm(),delta.z())){
                stale.push_back(j);continue;
              }
              // A currently validated face can add PARTIAL evidence to the
              // same independently ray-validated stack cell. Keep its original
              // nominal volume and identity if the new volume itself is partial.
              const bool same_cell=is_stack(old)&&old.inferred&&old.cube->inferred&&
                same_size&&cur.observation.observed_color==old.observation.observed_color&&delta.norm()<.12&&
                nvwa::b130_pnp::sameDraw(cur.observation.box,old.observation.box,cur.cube->center.z(),old.cube->center.z());
              if(same_cell&&cur.b130_pnp_partial&&!old.b130_layer_partial&&!old.b130_pnp_face_supported&&face_update==weighted.size()){
                face_update=j;continue;
              }
              conflict=true;add(task.status[cur.row],"b130_pnp_conflict_row",std::to_string(old.row));break;
            }
            if(!conflict&&cur.b131_child_parent>=0&&!stale.empty())
              add(task.status[cur.row],"b131_replaced_placeholders",std::to_string(stale.size()));
            if(conflict){drop[i]=true;++pnp_duplicate;}
            else if(face_update<weighted.size()){
              auto& old=weighted[face_update];
              old.b130_pnp_face_supported=true;
              add(task.status[old.row],"b130_pnp_face_evidence_row",std::to_string(cur.row));
              add(task.status[cur.row],"b130_pnp_face_evidence_for",std::to_string(old.row));
              drop[i]=true;++pnp_duplicate;++pnp_face_updates;
              for(auto j:stale){drop[j]=true;add(task.status[weighted[j].row],"b130_pnp_superseded_by",std::to_string(old.row));}
            }else{++pnp_retained;for(auto j:stale){drop[j]=true;add(task.status[weighted[j].row],"b130_pnp_superseded_by",std::to_string(cur.row));}}
          }
          add(task.status[0],"b130_pnp_face_updates",std::to_string(pnp_face_updates));
          add(task.status[0],"b130_pnp_retained",std::to_string(pnp_retained));
          add(task.status[0],"b130_pnp_duplicate",std::to_string(pnp_duplicate));
          for(size_t i=0;i<weighted.size();++i){
            if(is_stack(weighted[i])){if(drop[i])++stack_duplicate;else ++stack_retained;}
            else if(is_b0(weighted[i])){if(drop[i])++roi_duplicate;else ++roi_retained;}
            if(!drop[i])continue;
            auto& row=task.status[weighted[i].row];
            row.name="b54/roi_duplicate/"+std::to_string(weighted[i].seg_index);
            for(auto& kv:row.values)if(kv.key=="top_candidate"||kv.key=="physical_top")kv.value="false";
            add(row,"geometry_use","REJECTED_DISPLAY_ONLY");
          }
          size_t index=0;
          weighted.erase(std::remove_if(weighted.begin(),weighted.end(),[&](const auto&){return drop[index++];}),weighted.end());
        }
        add(task.status[0],"b129_roi_retained",std::to_string(roi_retained));
        add(task.status[0],"b129_roi_duplicate",std::to_string(roi_duplicate));
        add(task.status[0],"b130_stack_retained",std::to_string(stack_retained));
        add(task.status[0],"b130_stack_duplicate",std::to_string(stack_duplicate));
        add(task.status[0],"b130_stack_top_contacts",std::to_string(stack_top_contacts));
        add(task.status[0],"b130_stack_base_contacts",std::to_string(stack_base_contacts));
        add(task.status[0],"b130_stack_stale_cross_size",std::to_string(stack_stale_cross_size));
        add(task.status[0],"b130_stack_lattice200_replaced",std::to_string(stack_lattice200_replaced));
        add(task.status[0],"b130_stack_stale_replaced",std::to_string(stack_stale_replaced));
        add(task.status[0],"b130_stack_superseded_old_inferred",std::to_string(stack_superseded));
        // R9 inferred CADs are physically separated before material tracking,
        // contact assembly and flip votes. The renderer consumes them only.
        std::vector<WeightedRow> inferred_only;
        if(observation_mode_=="r9_three_models"){
          std::vector<WeightedRow> measured_rows;measured_rows.reserve(weighted.size());
          for(auto& w:weighted){
            if(w.inferred||(w.cube&&w.cube->inferred)){
              auto& row=task.status[w.row];
              row.name="b54/inferred_display/"+std::to_string(w.seg_index);
              for(auto& kv:row.values)if(kv.key=="top_candidate"||kv.key=="physical_top")kv.value="false";
              add(row,"geometry_use","DISPLAY_ONLY");
              inferred_only.push_back(std::move(w));
            }else measured_rows.push_back(std::move(w));
          }
          weighted.swap(measured_rows);
        }
        add(task.status[0],"tower_inferred_draw_only",std::to_string(inferred_only.size()));
        // Render retained B130 candidates in the original lower debug panel.
        // The existing upper display path uses their observed support boxes.
        const bool pnp_wire=std::any_of(inferred_only.begin(),inferred_only.end(),[](const auto& w){return w.b130_pnp_preview&&w.b130_pnp_volume;});
        if((stack_retained||pnp_wire)&&r.job->rgbd.info&&r.job->rgbd.depth&&!r.base.empty()){
          const auto& ci=*r.job->rgbd.info;const auto& dd=*r.job->rgbd.depth;
          const size_t nb=dd.encoding=="16UC1"?2:dd.encoding=="32FC1"?4:0;
          if(nb&&!dd.is_bigendian&&dd.step>=size_t(dd.width)*nb&&dd.data.size()>=size_t(dd.step)*dd.height){
            const cv::Mat sk(3,3,CV_64F,const_cast<double*>(ci.k.data()));
            const cv::Mat sd=ci.d.empty()?cv::Mat():cv::Mat(ci.d,true);
            const auto read=[&](int x,int y)->double{
              if(x<0||y<0||x>=int(dd.width)||y>=int(dd.height))return 0.;
              const auto* ptr=dd.data.data()+size_t(y)*dd.step+size_t(x)*nb;
              if(nb==2){uint16_t v;std::memcpy(&v,ptr,2);return .001*v;}
              float v;std::memcpy(&v,ptr,4);return double(v);
            };
            for(const auto& w:inferred_only)if((w.b130_layer>=0||(w.b130_pnp_preview&&w.b130_pnp_volume))&&w.cube)try{
              const auto strokes=nvwa::b130DrawStackWire(*w.cube,r.base,sk,sd,r.sx,r.sy,read);
              if(detail_v4){
                add(task.status[w.row],"b130_stack_render",strokes?"WIRE_DRAWN":"WIRE_EMPTY_OR_OCCLUDED");
                add(task.status[w.row],"b130_stack_wire_segments",std::to_string(strokes));
              }
            }catch(const cv::Exception&){add(task.status[w.row],"b130_stack_render","CV_EXCEPTION");}
          }
        }
        // Never select one oriented candidate while other surviving top
        // candidates lack geometry. Count unaccounted Pose/Seg tops.
        size_t unresolved=0;
        const auto accounted=[&](size_t i){return i<measured_ok.size()&&measured_ok[i];};
        const auto oriented=[&](size_t i){
          const std::string name="b53/instance/"+std::to_string(i);
          for(auto it=task.status.begin()+1;it!=task.status.end();++it)if(it->name==name)
            for(const auto& v:it->values)if(v.key=="up"&&v.value!="UNKNOWN")return true;
          return false;
        };
        const auto& segs=r.job->seg_frame.instances;
        for(size_t i=0;i<segs.size();++i)
          if(segs[i].box.class_id==2&&!r.merged_seg[i]&&!accounted(i))++unresolved;
        std::vector<size_t> positive_bases,positive_tops;
        for(const auto& w:weighted){
          const auto& o=w.observation;
          if(o.cls.id>=0&&o.cls.id<2&&o.veto_top&&o.observed_color==o.cls.id&&!o.mixed)
            positive_bases.push_back(w.seg_index);
          if(o.cls.id==2&&o.mixed&&!o.veto_top)positive_tops.push_back(w.seg_index);
        }
        std::vector<bool> explained_pose(r.job->pose_boxes.size(),false);
        for(size_t i=0;i<explained_pose.size();++i)
          if(!r.merged_pose[i]&&association[i]<0)
            explained_pose[i]=nvwa::topExplainedByBaseMasks(r.job->pose_boxes[i],segs,positive_bases,positive_tops,int(im.width),int(im.height));
        add(task.status[0],"pose_top_explained_by_base",std::to_string(std::count(explained_pose.begin(),explained_pose.end(),true)));
        const auto lower_pose=displayPose(lower_pose_kalman_,*r.job,r.merged_pose,display_kf);
        size_t size_rejected_pose=0,top_pose_explained_count=0,top_pose_associated_veto_count=0;
        for(size_t i=0;i<r.job->pose_boxes.size();++i){
          const auto& p=r.job->pose_boxes[i];
          if(r.merged_pose[i])continue;
          if(explained_pose[i]){++size_rejected_pose;++top_pose_explained_count;continue;}
          const int match=association[i];
          const bool has=match>=0&&accounted(size_t(match));
          if(p.class_id==2){
            if(!has){++unresolved;continue;}
            if(rejected[size_t(match)]){++size_rejected_pose;++top_pose_associated_veto_count;continue;}
          }
          // Show associated, non-size-rejected top points even when direction
          // is unknown; hollow markers indicate unconfirmed top direction.
          // This is display only: all task gates and unresolved counts stay.
          const bool uncertain_top=p.class_id==2&&!oriented(size_t(match));
          // No raw box outlines in the lower, geometry-only panel.
          const cv::Scalar col=p.class_id==0?cv::Scalar(65,65,255):
            p.class_id==1?cv::Scalar(255,255,0):cv::Scalar(0,240,255);
          for(size_t ki=0;ki<p.keypoints.size();++ki){
            const auto& k=p.keypoints[ki];
            if(!std::isfinite(k.x)||!std::isfinite(k.y)||!std::isfinite(k.confidence)||
               k.x<0||k.y<0||k.x>=im.width||k.y>=im.height)continue;
            const auto& kp=lower_pose[i].sample.points[ki];
            const cv::Point at(int(std::lround(kp.x*r.sx)),int(std::lround(kp.y*r.sy)));
            const bool solid=k.confidence>=.5f&&has&&!uncertain_top;
            cv::circle(r.base,at,4,cv::Scalar(15,15,15),solid?-1:3,cv::LINE_AA);
            cv::circle(r.base,at,3,col,solid?-1:1,cv::LINE_AA);
          }
        }
        // Preserve all surviving single-model candidates even when depth,
        // association or fitting failed. They are not task-ready.
        size_t paired=0,seg_only=0,pose_only=0,recovered_processed=0;
        for(size_t j=0;j<segs.size();++j){
          if(r.merged_seg[j])continue;
          int pi=-1;for(size_t i=0;i<association.size();++i)if(association[i]==int(j))pi=int(i);
          const bool recovered=segs[j].box.class_id<0;
          if(recovered){if(accounted(j))++recovered_processed;}
          else if(pi>=0)++paired;else ++seg_only;
          if(accounted(j))continue;
          Status e;e.name="b53/instance/"+std::to_string(j);e.hardware_id=im.header.frame_id;
          e.level=Status::WARN;e.message="NO_GEOMETRY";
          const int pc=pi>=0?r.job->pose_boxes[size_t(pi)].class_id:-1;
          const int sc=segs[j].box.class_id;
          const auto cls=nvwa::previewFusedClass(pc,sc,false,-1,false);
          add(e,"class_id","-1");add(e,"raw_fused_class",std::to_string(cls.id));add(e,"pose_class",std::to_string(pc));
          add(e,"seg_class",std::to_string(sc));add(e,"source",recovered?(pi>=0?"POSE+RGBD":"RGBD_ONLY"):(pi>=0?"POSE+SEG":"SEG_ONLY"));
          add(e,"fusion_reason","NO_GEOMETRY");add(e,"up","UNKNOWN");
          add(e,"top_candidate",pc==2||sc==2?"true":"false");
          add(e,"orientation_reason","NO_GEOMETRY");
          addGeometryAuditFields(e,b123_sampling[j]);
          task.status.push_back(std::move(e));
        }
        for(size_t i=0;i<r.job->pose_boxes.size();++i){
          if(r.merged_pose[i]||association[i]>=0||explained_pose[i])continue;
          ++pose_only;const auto& b=r.job->pose_boxes[i];
          Status e;e.name="b53/pose/"+std::to_string(i);e.hardware_id=im.header.frame_id;
          e.level=Status::WARN;e.message="NO_SEG";
          add(e,"class_id","-1");add(e,"raw_fused_class",std::to_string(b.class_id));add(e,"pose_class",std::to_string(b.class_id));
          add(e,"seg_class","-1");add(e,"source","POSE_ONLY");add(e,"fusion_reason","NO_SEG");
          add(e,"top_candidate",b.class_id==2?"true":"false");add(e,"up","UNKNOWN");
          add(e,"orientation_reason","NO_SEG");task.status.push_back(std::move(e));
        }
        // Update on each geometry acquisition, not each GUI refresh or
        // diagnostic publication. Missing instances emit no current evidence;
        // a bounded dormant identity may supply a future ROI hint only.
        if(!fresh(r.job->stamp_ns)){reset_consensus(false);++geometry_expired_;continue;}
        std::vector<nvwa::FusionObservation> observations;
        for(const auto& w:weighted){
          auto o=w.observation;
          if(reference.world&&o.has_center){
            o.center=track_pose.apply(o.center);
            o.has_center=std::all_of(o.center.begin(),o.center.end(),[](double v){return std::isfinite(v);});
            if(o.has_center&&w.cube&&!w.inferred&&!w.cube->inferred&&o.cls.id>=0){
              const auto vs=w.cube->vertices();
              for(size_t j=0;j<8;++j)o.recovery_vertices[j]=track_pose.apply({vs[j].x(),vs[j].y(),vs[j].z()});
              o.recovery_vertices_valid=true;
            }
          }
          observations.push_back(std::move(o));
        }
        if(r.job->rgbd.calibration_epoch!=calibration_epoch_->load()){reset_consensus();++geometry_calibration_changed_;continue;}
        std::vector<nvwa::TrackBoxPrediction> flow_predictions;
        size_t flow_hints=optical_hints.size(),flow_attempted=0,flow_inliers_sum=0;
        size_t local_predictions=0,global_predictions=0;double flow_rms_sum=0.,flow_max_shift_px=0.;
        const bool use_image_flow=!odom_tf_valid&&(!visual_odom_fresh||visual_odom_held);
        if(flow_pair_valid&&use_image_flow)for(const auto& hint:optical_hints){
          const cv::Rect2d roi(hint.box[0]*r.sx,hint.box[1]*r.sy,(hint.box[2]-hint.box[0])*r.sx,(hint.box[3]-hint.box[1])*r.sy);
          ++flow_attempted;auto tracked=b54::followTowerBox(previous_track_gray,current_track_gray,roi);int source=1;
          if(!tracked&&camera_motion_2d){tracked=b54::transformTowerBox(*camera_motion_2d,roi,current_track_gray.size());source=2;}
          if(!tracked)continue;
          nvwa::TrackBoxPrediction prediction;prediction.track=hint.track;
          prediction.box={tracked->box.x/r.sx,tracked->box.y/r.sy,(tracked->box.x+tracked->box.width)/r.sx,(tracked->box.y+tracked->box.height)/r.sy};
          prediction.inliers=tracked->inliers;prediction.rms=tracked->rms;prediction.source=visual_odom_held&&source==1?3:source;
          prediction.quality=source==1?std::clamp(.85+.15*std::min(1.,(tracked->inliers-8)/24.)-.08*tracked->rms,.65,1.):
            std::clamp(.70+.25*std::min(1.,double(camera_motion_2d->inliers)/120.)-.06*camera_motion_2d->rms,.65,.95);
          const double dx=(tracked->box.x+tracked->box.width*.5)-(roi.x+roi.width*.5),dy=(tracked->box.y+tracked->box.height*.5)-(roi.y+roi.height*.5);
          flow_max_shift_px=std::max(flow_max_shift_px,std::hypot(dx/r.sx,dy/r.sy));flow_inliers_sum+=size_t(tracked->inliers);flow_rms_sum+=tracked->rms;
          if(source==1)++local_predictions;else ++global_predictions;flow_predictions.push_back(prediction);
        }
        // Advance only with the real current image. A failed estimate never
        // propagates a predicted box into the next acquisition.
        previous_track_gray=current_track_gray.clone();
        previous_track_stamp=r.job->stamp_ns;
        previous_track_frame=im.header.frame_id;
        const auto stable=weighted_tracker_.update(observations,r.job->stamp_ns,reference.world,flow_predictions);
        const auto flow_used=std::count_if(stable.begin(),stable.end(),[](const auto& track){return track.motion_compensated;});
        const std::string motion_source=odom_tf_valid?"ODOM_3D":visual_odom_fresh?"RGBD_VISUAL_ODOM":
          visual_odom_held?"RGBD_VISUAL_ODOM_HELD":global_predictions?"GLOBAL_CAMERA_FLOW":local_predictions?"LK_BOX_FLOW":"OPTICAL_LOCAL_NO_FLOW";
        add(task.status[0],"track_motion_compensation",motion_source);
        add(task.status[0],"track_flow_hints",std::to_string(flow_hints));
        add(task.status[0],"track_flow_attempted",std::to_string(flow_attempted));
        add(task.status[0],"track_flow_local_predictions",std::to_string(local_predictions));
        add(task.status[0],"track_flow_global_predictions",std::to_string(global_predictions));
        add(task.status[0],"track_flow_predictions",std::to_string(flow_predictions.size()));
        add(task.status[0],"track_flow_used",std::to_string(flow_used));
        add(task.status[0],"track_flow_mean_inliers",flow_predictions.empty()?"0":cv::format("%.2f",double(flow_inliers_sum)/flow_predictions.size()));
        add(task.status[0],"track_flow_mean_rms",flow_predictions.empty()?"--":cv::format("%.3f",flow_rms_sum/flow_predictions.size()));
        add(task.status[0],"track_flow_max_shift_px",cv::format("%.1f",flow_max_shift_px));
        std::vector<nvwa::TrackMotionSample> motion_samples;
        motion_samples.reserve(weighted.size());
        for(size_t i=0;i<weighted.size();++i){
          const auto& w=weighted[i];const auto& o=observations[i];
          const bool valid=reference.world&&o.has_center&&w.cube&&!w.inferred&&!w.cube->inferred&&
            o.cls.id>=0&&!(o.cls.id==2&&o.veto_top);
          motion_samples.push_back({stable[i].track,valid,o.center,w.cube?w.cube->coverage:0.});
        }
        // Estimates are diagnostics only, never feed classification, CAD,
        // association, tower evidence or flip planning.
        const auto motion_start=steadyNs();
        const auto motion=motion_filter.update(motion_samples,r.job->stamp_ns);
        add(task.status[0],"track_motion_diagnostic_ms",cv::format("%.4f",(steadyNs()-motion_start)*1e-6));
        add(task.status[0],"track_filtered_count",std::to_string(std::count_if(motion.begin(),motion.end(),
          [](const auto& v){return v.valid;})));
        auto get=[](const Status& s,const std::string& key){
          for(const auto& v:s.values)if(v.key==key)return v.value;return std::string{};
        };
        auto set=[&](Status& s,const std::string& key,const std::string& val){
          for(auto& v:s.values)if(v.key==key){v.value=val;return;}
          add(s,key,val);
        };
        size_t verified=0,top_count=0,stable_tops=0,top_row=0;int top_direction=-1;
        uint64_t top_track=0;double top_angle=-1.;
        for(size_t i=0;i<weighted.size();++i){
          const auto& w=weighted[i];auto& row=task.status[w.row];
          const auto& st=stable[i];
          set(row,"class_id",std::to_string(st.id));
          add(row,"display_class_id",std::to_string(w.metric_top?2:st.id>=0?st.id:st.display_id));
          add(row,"track_id",std::to_string(st.track));
          add(row,"track_reference",reference_source);
          add(row,"track_association_source",st.motion_source==2?"GLOBAL_CAMERA_FLOW":
            st.motion_source==3?"LK_BOX_FLOW_HELD":st.motion_source==1?"LK_BOX_FLOW":reference_source);
          add(row,"track_reference_epoch",std::to_string(reference.epoch));
          add(row,"track_measurement_valid",observations[i].has_center?"true":"false");
          if(observations[i].has_center){const auto& p=observations[i].center;
            add(row,"track_measured_center_m",cv::format("%.4f,%.4f,%.4f",p[0],p[1],p[2]));}
          add(row,"track_measurement_state",!observations[i].has_center?"NO_3D":
            (w.inferred||(w.cube&&w.cube->inferred))?"INFERRED_CAD":"OBSERVED");
          const auto& m=motion[i];
          add(row,"track_filtered_valid",m.valid?"true":"false");
          if(m.valid){
            auto fmt=[](const std::array<double,3>& p){return cv::format("%.6f,%.6f,%.6f",p[0],p[1],p[2]);};
            add(row,"track_filtered_center_m",fmt(m.center));
            add(row,"track_velocity_mps",fmt(m.velocity));
            add(row,"track_position_variance_m2",fmt(m.position_variance));
            add(row,"track_measurement_sigma_m",cv::format("%.4f",m.measurement_sigma));
            add(row,"track_filter_reinitialized",m.initialized?"true":"false");
          }
          add(row,"class_frames",std::to_string(st.count));
          add(row,"raw_up",get(row,"up"));
          set(row,"up","UNKNOWN");
          {
            if(st.id>=0)++verified;
            if(st.id==2)++stable_tops;
          }
          // Normal lower-pane boxes require current CAD plus material
          // evidence, not a network label or an arbitrary plane alone.
          if(w.cube&&(w.observation.observed_color>=0||w.observation.mixed||w.pure_front_color>=0)){
            const int shown=w.metric_top?2:st.id>=0?st.id:st.display_id>=0?st.display_id:w.observation.cls.id;
            const char* name=shown==0?"RED350":shown==1?"BLUE350":shown==2?"TOP200":"UNKNOWN";
            const auto& b=w.cad_display_valid?w.cad_display_box:w.display_box;
            const cv::Point at(std::clamp(int(b[0]*r.sx),0,std::max(0,r.base.cols-110)),
              std::clamp(int(b[1]*r.sy)+13,47,r.base.rows-8));
            const std::string label=std::string(w.inferred?"I ":st.id>=0?"F ":st.display_id>=0?"H ":"? ")+name;
            const std::string zh=w.pure_front_color>=0?(w.pure_front_color==0?"200塔顶 红面朝前":"200塔顶 蓝面朝前"):w.metric_top?"塔顶200 尺寸支持":std::string(w.inferred?"推断 ":st.id>=0?"融合 ":st.display_id>=0?"保持 ":"待定 ")+(shown==0?"红350":shown==1?"蓝350":shown==2?"塔顶200":"未知");
            const cv::Scalar hatch=shown==0?cv::Scalar(65,65,255):shown==1?cv::Scalar(255,255,0):shown==2||w.pure_front_color>=0?cv::Scalar(0,240,255):cv::Scalar(150,150,150);
            if(r.job->zoom_mode!=7||w.metric_top)b54::hatchBox(r.base,{int(b[0]*r.sx),int(b[1]*r.sy)},{int(b[2]*r.sx),int(b[3]*r.sy)},hatch,6);
            const auto ts=overlayExtent(zh,label,.36);
            cv::rectangle(r.base,at+cv::Point(0,-ts.height-1),at+cv::Point(ts.width+2,2),cv::Scalar(15,15,15),-1);
            overlayText(r.base,zh,label,at,.36,hatch);
          }
          if(st.id==2&&w.direction>=0&&get(row,"top_candidate")=="true"){
            top_track=st.track;top_direction=w.direction;top_angle=w.red_angle;top_row=w.row;
          }
        }
        // Local tower candidates from nominal CAD centers and observed
        // support. No map/site binding or unseen-bottom certification.
        std::vector<size_t> candidates;
        std::vector<nvwa::LocalLayerMetric> layers;
        size_t no_cad=0,no_class=0,not_upright=0,provisional_layers=0;
        size_t no_gravity_reference=0,axis_outside_level_gate=0,top_gravity_contact_only_candidates=0;
        // Only the uncalibrated B131 preview may recover a tilted pair.
        // Keep the reference local to that exact pair. Never extend it to TOP.
        const size_t unmatched_layer=weighted.size();
        std::vector<size_t> mate(unmatched_layer,unmatched_layer);
        std::vector<Eigen::Vector3d> pair_up(unmatched_layer,gravity_up);
        if(r.job->zoom_mode==7&&gravity_valid&&nvwa::b131::assumedStackGravity(gravity_source)){
          std::vector<const nvwa::LocalCube*> measured(unmatched_layer,nullptr);
          for(size_t i=0;i<unmatched_layer;++i){
            const auto& w=weighted[i];const auto& o=w.observation;
            if(w.cube&&!w.metric_top&&!w.inferred&&!w.b130_coasted&&!w.cube->inferred&&
               w.cad_display_valid&&!o.mixed&&o.observed_color>=0&&o.observed_color<=1&&
               std::abs(w.cube->edge-.35)<.001&&w.cube->coverage>=.78)
              measured[i]=&*w.cube;
          }
          nvwa::b131::matchTiltedStacks(measured,mate,pair_up,gravity_up);
        }
        for(size_t i=0;i<weighted.size();++i){
          const auto& w=weighted[i];const auto& st=stable[i];
          int layer_class=nvwa::towerPreviewClass(w.observation,st);
          // Pure frontal red plus complete metric TOP is a separate local
          // structure hint. It is never promoted into stable material/flip.
          if(w.metric_top&&w.cube&&!w.observation.veto_top)layer_class=2;
          if(!w.cube){++no_cad;continue;}
          if(layer_class<0&&w.cube&&(!w.inferred||(w.cube->inferred&&w.observation.box[3]>=im.height-10))&&w.cube->edge>.30&&w.cube->coverage>=.78&&
             w.observation.observed_color>=0&&w.observation.observed_color<=1&&!w.observation.mixed)
            layer_class=w.observation.observed_color;
          if(layer_class<0){++no_class;continue;}
          const auto& q=*w.cube;
          if((layer_class==2)!=(q.edge<.25))continue;
          // Reject non-upright CAD hypotheses for stacked tower contact.
          const double vertical=nvwa::b131::stackVerticalAlignment(q,gravity_up);
          add(task.status[w.row],"tower_vertical_alignment",cv::format("%.6f",vertical));
          const bool top_gravity_contact_only=nvwa::previewTopGravityContactOnly(
            q,w.metric_top,w.inferred,w.b130_coasted,w.cad_display_valid,vertical);
          if(!gravity_valid||(vertical<.9659&&mate[i]==unmatched_layer&&!top_gravity_contact_only)){
            ++not_upright;
            if(!gravity_valid)++no_gravity_reference;else ++axis_outside_level_gate;
            add(task.status[w.row],"tower_layer_gate",!gravity_valid?"NO_GRAVITY_REFERENCE":"AXIS_OUTSIDE_LEVEL_GATE");
            add(task.status[w.row],"not_upright_reason",!gravity_valid?gravity_source:cv::format("AXIS_TILT_DEG=%.3f",57.295779513*std::acos(std::clamp(vertical,0.,1.))));
            continue;
          }
          if(top_gravity_contact_only){
            ++top_gravity_contact_only_candidates;
            add(task.status[w.row],"tower_layer_gate","TOP_GRAVITY_CONTACT_ONLY");
          }else add(task.status[w.row],"tower_layer_gate",vertical<.9659?"LOCAL_STACK_AXIS":"UPRIGHT_OK");
          if(st.id<0)++provisional_layers;
          candidates.push_back(i);
          const Eigen::Vector3d c=level_from_optical*q.center;
          layers.push_back({c.x(),c.z(),-c.y()-q.edge*.5,
            -c.y()+q.edge*.5,q.edge,layer_class,w.inferred||q.inferred||(!w.metric_top&&st.id<0)});
        }
        std::vector<bool> used(layers.size(),false);
        std::vector<uint64_t> layer_owner(layers.size(),0);
        size_t towers=0,best_layers=0;bool best_inferred=false;
        std::string best_sequence;
        nvwa::TowerPosePreview best_pose,best_visible_anchor;
        uint64_t best_visible_anchor_track=0;
        size_t best_pose_number=0,best_pose_planes=0,pose_attempts=0;
        size_t pose_valid_count=0,pose_fused_count=0,pose_budget_skips=0;
        int64_t pnp_elapsed_ns=0;
        std::string best_pose_gate="NO_STRICT_TOWER";
        uint64_t best_pose_track=0,best_pose_source_id=0;
        const auto tower_pose_start=steadyNs();
        // Cache each ordered candidate pair once. The legacy optical-XY
        // screen is diagnostic only: pitch/roll must not veto local contact.
        std::vector<std::vector<bool>> contact_ok(layers.size(),std::vector<bool>(layers.size(),false));
        size_t contact_pairs=0,nominal_contact_pairs=0,contact_local_recovered=0,contact_tested=0;
        size_t contact_logged=0,top_gravity_contact_strict_skips=0;
        for(size_t i=0;i<layers.size();++i)for(size_t j=0;j<layers.size();++j){
          if(i==j||layers[i].cls<0||layers[i].cls>=2||layers[j].cls<0||layers[j].cls>2)continue;
          const bool nominal=nvwa::localLayerContact(layers[i],layers[j]);
          if(nominal)++nominal_contact_pairs;
          const auto& lo=*weighted[candidates[i]].cube;
          const auto& up=*weighted[candidates[j]].cube;
          // Conservative, rotation-invariant distance bound. Includes the
          // face-center offsets plus both allowed gap components.
          if((up.center-lo.center).norm()>(lo.edge+up.edge)*.5+.100)continue;
          const auto li=candidates[i],ui_index=candidates[j];
          const auto& upper_weighted=weighted[ui_index];
          const double upper_vertical=nvwa::b131::stackVerticalAlignment(up,gravity_up);
          if(layers[j].cls==2&&nvwa::previewTopGravityContactOnly(
              up,upper_weighted.metric_top,upper_weighted.inferred,upper_weighted.b130_coasted,
              upper_weighted.cad_display_valid,upper_vertical)){
            ++top_gravity_contact_strict_skips;
            continue;
          }
          const bool local=mate[li]==ui_index;
          if(!local&&((mate[li]!=unmatched_layer&&nvwa::b131::stackVerticalAlignment(lo,gravity_up)<.9659)||
                      (mate[ui_index]!=unmatched_layer&&upper_vertical<.9659)))continue;
          if(weighted[li].b131_far_face&&layers[j].cls==2)continue;
          ++contact_tested;
          const auto m=nvwa::measurePreviewLayerContact(lo,up,local?pair_up[li]:gravity_up);
          contact_ok[i][j]=m.within_limits;
          if(m.within_limits){++contact_pairs;if(!nominal)++contact_local_recovered;}
          if(contact_logged<32){
            // Compact per-pair telemetry on the acquisition's frame row.
            const auto key="layer_contact_pair_"+std::to_string(contact_logged++);
            add(task.status[0],key,cv::format("lo=%zu up=%zu old=%d reason=%s gap_mm=%.2f tangent_mm=%.2f corner_mm=%.2f support=%.4f rel_deg=%.2f lower_deg=%.2f",
              candidates[i],candidates[j],int(nominal),m.reason,1000.*m.normal_gap_m,1000.*m.tangential_m,
              1000.*m.worst_gap_m,m.support_ratio,57.295779513*m.relative_tilt_rad,57.295779513*m.lower_tilt_rad));
          }
        }
        const auto supports=[&](size_t lower,size_t upper){return contact_ok[lower][upper];};
        add(task.status[0],"layer_contact_tested",std::to_string(contact_tested));
        add(task.status[0],"layer_contact_local_recovered",std::to_string(contact_local_recovered));
        add(task.status[0],"tower_top_gravity_contact_only_candidates",std::to_string(top_gravity_contact_only_candidates));
        add(task.status[0],"tower_top_gravity_contact_strict_skips",std::to_string(top_gravity_contact_strict_skips));
        add(task.status[0],"layer_contact_pairs_unlogged",std::to_string(contact_tested-contact_logged));
        // Prefer top-anchored chains. A two-base tower without an observed
        // top is also a useful incomplete candidate (never a full tower).
        std::vector<size_t> starts;
        for(size_t i=0;i<layers.size();++i)if(layers[i].cls==2)starts.push_back(i);
        for(size_t i=0;i<layers.size();++i)if(layers[i].cls<2)starts.push_back(i);
        // Rotate independent root candidates, not raw detections. All roots
        // are still assembled and displayed; only the bounded optimizer
        // admission order changes. Single tower preserves its old ordering.
        std::vector<size_t> active_roots,other_starts;
        for(size_t a:starts){
          bool lower=false,upper=false;
          for(size_t j=0;j<layers.size();++j){
            lower=lower||supports(j,a);upper=upper||supports(a,j);
          }
          if(lower&&(layers[a].cls==2||!upper))active_roots.push_back(a);
          else other_starts.push_back(a);
        }
        if(active_roots.size()>1){
          std::stable_sort(active_roots.begin(),active_roots.end(),[&](size_t a,size_t b){
            return stable[candidates[a]].track<stable[candidates[b]].track;
          });
          const size_t first=multi_tower_rotation++%active_roots.size();
          std::rotate(active_roots.begin(),active_roots.begin()+first,active_roots.end());
          starts=active_roots;starts.insert(starts.end(),other_starts.begin(),other_starts.end());
        }
        const size_t b121_attempt_limit=std::clamp<size_t>(active_roots.size(),1,3);
        add(task.status[0],"tower_active_roots",std::to_string(active_roots.size()));
        add(task.status[0],"b121_multi_attempt_limit",std::to_string(b121_attempt_limit));
        size_t assembly_attempts=0,assembly_ambiguous=0,assembly_short=0;
        std::vector<nvwa::TowerDisplaySample> tower_display_input;
        std::vector<nvwa::b132::TopSlotProbe> top_slot_probes;
        struct B121Extent{
          std::array<double,4> box{};nvwa::B121Slots slots{};
          nvwa::PreviewTowerModel model;
          int missing_slot=-1;std::array<double,4> missing_box{};
          bool missing_valid=false;std::string missing_reason="NOT_EVALUATED";
        };
        size_t b121_missing_drawn=0,b121_any_drawn=0,b121_missing_checked=0,b121_missing_accepted=0,b121_full_snapshots_saved=0;
        std::string b121_missing_skip_reason;
        std::map<uint64_t,B121Extent> b121_extents;
        size_t b121_attempts=0,b121_accepted=0,b121_drawn=0,b121_budget_skips=0;
        int64_t b121_elapsed_ns=0;
        std::string b121_accept_reason="NO_ATTEMPT",b121_accept_stage="NOT_RUN";
        size_t b121_optimizer_accepted=0;
        int64_t b121_solver_ns=0;
        struct CompletedPreview {
          uint64_t tower_id=0;size_t instance=0;std::array<double,4> box{};
          std::string action="UNKNOWN";double rms=-1.,interval=-1.;
        };
        std::vector<CompletedPreview> completed_previews;
        size_t completion_attempts=0,completion_budget_skips=0,completion_ambiguous=0,display_only_holds=0;
        size_t completion_partial_inputs=0,completion_eligible_chains=0,completion_no_local=0;
        for(const auto& w:weighted)if(!w.completion_cloud.empty())++completion_partial_inputs;
        for(size_t a:starts){
          if(used[a])continue;
          if(layers[a].cls<2){
            bool has_upper=false;
            for(size_t j=0;j<layers.size();++j)if(supports(a,j)){has_upper=true;break;}
            if(has_upper)continue;
          }
          ++assembly_attempts;
          std::vector<size_t> chain{a};bool ambiguous=false;
          for(int step=0;step<(layers[a].cls==2?2:1);++step){
            int match=-1;
            for(size_t j=0;j<layers.size();++j)
              if(std::find(chain.begin(),chain.end(),j)==chain.end()&&supports(j,chain.back())){
                // Test ALL contacts, including a previously claimed layer.
                // Greedy iteration must not turn an ambiguous graph into a
                // seemingly unique second tower.
                if(used[j]||match>=0){ambiguous=true;break;}match=int(j);
              }
            if(ambiguous||match<0)break;
            // A shared lower-layer hypothesis cannot be assigned greedily.
            for(size_t j=0;j<layers.size();++j)
              if(j!=chain.back()&&supports(size_t(match),j)){ambiguous=true;break;}
            if(ambiguous)break;
            chain.push_back(size_t(match));
          }
          if(ambiguous){++assembly_ambiguous;continue;}
          if(chain.size()<2){++assembly_short;continue;}
          if(chain.size()>2&&std::any_of(chain.begin(),chain.end(),[&](size_t j){
            const auto i=candidates[j];
            return weighted[i].b131_far_face||(mate[i]!=unmatched_layer&&
              nvwa::b131::stackVerticalAlignment(*weighted[i].cube,gravity_up)<.9659);
          }))continue;
          ++towers;bool inferred=false;double x0=im.width,y0=im.height,x1=0,y1=0;
          for(auto j:chain){
            used[j]=true;inferred=inferred||layers[j].inferred;
            const auto& w=weighted[candidates[j]];
            const auto& b=w.cad_display_valid?w.cad_display_box:w.display_box;
            x0=std::min(x0,b[0]);y0=std::min(y0,b[1]);x1=std::max(x1,b[2]);y1=std::max(y1,b[3]);
          }
          std::string sequence;
          for(auto it=chain.rbegin();it!=chain.rend();++it){
            if(!sequence.empty())sequence+="-";
            sequence+=layers[*it].cls==0?"R":layers[*it].cls==1?"B":"T";
          }
          std::string compact;for(char c:sequence)if(c!='-')compact+=c;
          const auto top_i=candidates[chain.front()];
          const bool full=chain.size()==3&&layers[chain.front()].cls==2;
          const bool two_with_top=chain.size()==2&&layers[chain.front()].cls==2;
          const auto& anchor=weighted[top_i];
          // A visible one-base/top pair is not enough to prove a missing
          // bottom. Project the hypothetical lower volume and require real
          // depth BEHIND its far side at distributed points.
          bool missing_bottom=false;
          std::string missing_bottom_source="NOT_OBSERVED";
          if(two_with_top&&!weighted[candidates[chain.back()]].inferred&&r.job->rgbd.info&&r.job->rgbd.depth){
            const auto& q=*weighted[candidates[chain.back()]].cube;
            const auto& d=*r.job->rgbd.depth;const auto& info=*r.job->rgbd.info;
            const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
            if(bytes&&!d.is_bigendian&&d.width==im.width&&d.height==im.height&&
              d.step>=size_t(d.width)*bytes&&d.data.size()>=size_t(d.step)*d.height){
              const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
              const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
              std::vector<cv::Point3d> points;
              for(int u:{-1,0,1})for(int v:{-1,0,1}){
                const Eigen::Vector3d p=q.center+optical_from_level*Eigen::Vector3d(.10*u,.35+.10*v,0.);
                points.emplace_back(p.x(),p.y(),p.z());
              }
              std::vector<cv::Point2d> uv;
              try{cv::projectPoints(points,cv::Vec3d(),cv::Vec3d(),K,D,uv);}catch(const cv::Exception&){uv.clear();}
              int free=0,inside=0;
              for(size_t k=0;k<uv.size();++k){
                const auto& p=uv[k];
                if(!std::isfinite(p.x)||!std::isfinite(p.y)||points[k].z<=.20||p.x<2||p.y<2||p.x>=d.width-2||p.y>=d.height-2)continue;
                ++inside;const auto* ptr=d.data.data()+size_t(cvRound(p.y))*d.step+size_t(cvRound(p.x))*bytes;
                double z=0.;if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);z=.001*n;}else{float n;std::memcpy(&n,ptr,4);z=n;}
                if(std::isfinite(z)&&z>points[k].z+.27)++free;
              }
              missing_bottom=inside==9&&free>=8;
              if(missing_bottom)missing_bottom_source="FREE_SPACE";
              // A one-base tower resting on a table has no visible rays
              // behind the hypothetical lower cube. Verify the support
              // surface at the current base bottom, OUTSIDE its footprint.
              // Require broad current depth support on both sides, not a
              // missing depth pixel or the top of another cube.
              if(!missing_bottom){
                std::vector<cv::Point3d> floor;
                std::vector<int> floor_sides,floor_rows;
                for(double dx:{-.36,-.29,.29,.36})for(double dz:{-.28,-.36,-.44}){
                  const Eigen::Vector3d p=q.center+optical_from_level*Eigen::Vector3d(dx,.175,dz);
                  if(p.z()>.20){floor.emplace_back(p.x(),p.y(),p.z());floor_sides.push_back(dx<0?-1:1);floor_rows.push_back(std::clamp(int(std::lround((-dz-.28)/.08)),0,2));}
                }
                std::vector<cv::Point2d> fuv;
                try{cv::projectPoints(floor,cv::Vec3d(),cv::Vec3d(),K,D,fuv);}catch(const cv::Exception&){fuv.clear();}
                int left=0,right=0,visible=0;unsigned rows=0;
                for(size_t k=0;k<fuv.size();++k){
                  const auto& p=fuv[k];
                  if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<2||p.y<2||p.x>=d.width-2||p.y>=d.height-2)continue;
                  ++visible;const auto* ptr=d.data.data()+size_t(cvRound(p.y))*d.step+size_t(cvRound(p.x))*bytes;
                  double z=0.;if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);z=.001*n;}else{float n;std::memcpy(&n,ptr,4);z=n;}
                  if(!std::isfinite(z)||z<.20||std::abs(z-floor[k].z)>.025)continue;
                  if(floor_sides[k]<0)++left;else ++right;
                  rows|=1u<<floor_rows[k];
                }
                missing_bottom=visible>=8&&left>=3&&right>=3&&left+right>=8&&(rows&(rows-1u));
                if(missing_bottom)missing_bottom_source="SUPPORT_SURFACE";
              }
            }
          }
          // A bottom clipped by the image boundary is not an absent base.
          // Test the nominal continuation of the CURRENT middle CAD against
          // actual native RGB-D samples below the contact seam. Only visible
          // support may establish its color; no missing pixel votes.
          int cropped_base_color=-1;
          std::array<double,4> cropped_box{{double(im.width),double(im.height),0.,0.}};
          if(two_with_top&&!missing_bottom&&anchor.metric_top&&gravity_valid&&
             r.job->rgbd.depth&&r.job->rgbd.info&&
             (get(task.status[0],"rgbd_sync")=="EXACT"||get(task.status[0],"rgbd_sync")=="APPROX")){
            const auto& mid=weighted[candidates[chain.back()]];
            if(mid.cube&&!mid.inferred&&!mid.cube->inferred&&mid.cube->edge>.30){
              const auto& q=*mid.cube;const auto& d=*r.job->rgbd.depth;const auto& info=*r.job->rgbd.info;
              const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
              if(bytes&&!d.is_bigendian&&d.width==im.width&&d.height==im.height&&
                 d.step>=size_t(d.width)*bytes&&d.data.size()>=size_t(d.step)*d.height){
                const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
                const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
                int vertical=0;for(int k=1;k<3;++k)if(std::abs(q.axes.col(k).dot(gravity_up))>std::abs(q.axes.col(vertical).dot(gravity_up)))vertical=k;
                Eigen::Vector3d down=q.axes.col(vertical);if(down.dot(gravity_up)>0.)down=-down;
                nvwa::LocalCube lower=q;lower.center+=down*.35;lower.inferred=true;
                std::vector<cv::Point3d> corners;
                for(const auto& v:lower.vertices())corners.emplace_back(v.x(),v.y(),v.z());
                std::vector<cv::Point2d> uv;
                try{cv::projectPoints(corners,cv::Vec3d(),cv::Vec3d(),K,D,uv);}catch(const cv::Exception&){uv.clear();}
                bool clipped=false,above=false,valid=uv.size()==8;
                for(size_t k=0;k<uv.size();++k){
                  const auto& p=uv[k];
                  if(corners[k].z<.15||!std::isfinite(p.x)||!std::isfinite(p.y)){valid=false;break;}
                  clipped|=p.y>=double(im.height)-2.;above|=p.y<double(im.height)-4.;
                  cropped_box[0]=std::min(cropped_box[0],std::clamp(p.x,0.,double(im.width)));
                  cropped_box[1]=std::min(cropped_box[1],std::clamp(p.y,0.,double(im.height)));
                  cropped_box[2]=std::max(cropped_box[2],std::clamp(p.x,0.,double(im.width)));
                  cropped_box[3]=std::max(cropped_box[3],std::clamp(p.y,0.,double(im.height)));
                }
                if(valid&&clipped&&above&&cropped_box[2]>cropped_box[0]&&cropped_box[3]>cropped_box[1]){
                  int best=-1;bool conflict=false;
                  for(int k=0;k<3;++k)if(k!=vertical)for(int sign:{-1,1}){
                    const Eigen::Vector3d n=sign*q.axes.col(k),face=lower.center+.175*n;
                    if(face.norm()<.15||n.dot(face.normalized())>-.35)continue;
                    const Eigen::Vector3d across=q.axes.col(3-k-vertical);
                    std::vector<cv::Point3d> probes;
                    for(int row=0;row<9;++row)for(int col=0;col<5;++col){
                      const Eigen::Vector3d pt=face-down*(.175-.012-.015*row)+across*((col-2)*.052);
                      probes.emplace_back(pt.x(),pt.y(),pt.z());
                    }
                    std::vector<cv::Point2d> pixels;
                    try{cv::projectPoints(probes,cv::Vec3d(),cv::Vec3d(),K,D,pixels);}catch(const cv::Exception&){continue;}
                    int votes[2]{};unsigned rows[2]{},cols[2]{};int free=0,visible=0;
                    for(size_t j=0;j<pixels.size();++j){
                      const auto& p=pixels[j];
                      if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<2||p.y<2||p.x>=im.width-2||p.y>=im.height-2)continue;
                      ++visible;const int x=cvRound(p.x),y=cvRound(p.y);
                      const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
                      double z=0.;if(bytes==2){uint16_t v;std::memcpy(&v,ptr,2);z=.001*v;}else{float v;std::memcpy(&v,ptr,4);z=v;}
                      if(!std::isfinite(z)||z<.15)continue;
                      if(z>probes[j].z+.09)++free;
                      if(std::abs(z-probes[j].z)>.028)continue;
                      const auto rgb=raw.at<cv::Vec3b>(y,x);
                      const int red=im.encoding=="rgb8"?rgb[0]:rgb[2],blue=im.encoding=="rgb8"?rgb[2]:rgb[0],green=rgb[1];
                      const int c=red>65&&red>1.25*blue&&red>1.25*green?0:
                        blue>55&&blue>1.20*red&&blue>1.12*green?1:-1;
                      if(c>=0){++votes[c];rows[c]|=1u<<(j/5);cols[c]|=1u<<(j%5);}
                    }
                    auto bits=[](unsigned v){int n=0;while(v){n+=v&1u;v>>=1;}return n;};
                    for(int c=0;c<2;++c)if(votes[c]>=6&&bits(rows[c])>=2&&bits(cols[c])>=3&&
                       votes[1-c]<=1&&votes[c]>=.55*visible&&free<=1){
                      if(best>=0&&best!=c)conflict=true;best=c;
                    }
                  }
                  const int measured=conflict?-1:best;
                  // Two agreeing probes open a verdict, three retire or flip
                  // it, and an unconfirmed verdict expires after 300ms. The
                  // raw vote is not used directly: while the camera moves it
                  // alternates every 1-2 frames, which toggles the tower
                  // between STANDARD and PARTIAL and resizes the drawn box.
                  const int64_t key=stable[candidates[chain.back()]].track;
                  const int64_t now_ns=r.job->stamp_ns;
                  size_t slot=0;int64_t oldest=cropped_base_verdict[0].seen;
                  for(size_t k=0;k<cropped_base_verdict.size();++k){
                    const auto& c=cropped_base_verdict[k];
                    if(c.seen>0&&c.track==key){slot=k;break;}
                    if(c.seen<oldest){oldest=c.seen;slot=k;}
                  }
                  auto& v=cropped_base_verdict[slot];
                  if(v.track!=key||(v.seen>0&&now_ns-v.seen>300000000LL))v=CroppedBaseVerdict{};
                  v.track=key;v.seen=now_ns;
                  if(measured>=0&&measured==v.color){
                    v.last_ok=now_ns;v.pending=-1;v.pending_count=0;
                  }else if(measured<0&&v.color<0){
                    v.pending=-1;v.pending_count=0;
                  }else{
                    if(v.pending==measured)++v.pending_count;
                    else{v.pending=measured;v.pending_count=1;}
                    if(v.pending_count>=(v.color<0?2:3)){
                      v.color=measured;v.pending=-1;v.pending_count=0;
                      if(measured>=0)v.last_ok=now_ns;
                    }
                  }
                  if(v.color>=0&&now_ns-v.last_ok>300000000LL){
                    v.color=-1;v.pending=-1;v.pending_count=0;
                  }
                  if(v.color>=0)cropped_base_color=v.color;
                }
              }
            }
          }
          const bool partial_full=cropped_base_color>=0||(full&&anchor.metric_top&&
            weighted[candidates[chain.back()]].cube&&weighted[candidates[chain.back()]].cube->inferred&&
            weighted[candidates[chain.back()]].observation.box[3]>=im.height-10&&
            !weighted[candidates[chain[1]]].inferred);
          if(cropped_base_color>=0){
            compact=(cropped_base_color==0?"R":"B")+compact;
            x0=std::min(x0,cropped_box[0]);y0=std::min(y0,cropped_box[1]);
            x1=std::max(x1,cropped_box[2]);y1=std::max(y1,cropped_box[3]);
          }
          const bool metric_full=full&&std::all_of(chain.begin(),chain.end(),[&](size_t j){
            const auto& w=weighted[candidates[j]];return w.cube&&!w.inferred&&!w.cube->inferred;
          });
          std::string tower_type=partial_full?"STANDARD "+compact:full?(metric_full?"STANDARD "+compact:"PENDING "+compact):
            two_with_top?(missing_bottom?compact+" WRONG":compact+" PARTIAL"):compact+" PARTIAL";
          // A pure front red TOP can advise a quarter turn even if strict
          // mixed material identity is still pending. Bases need current
          // confirmed colors; no incomplete tower receives an action.
          const bool bases_confirmed=full&&std::all_of(chain.begin()+1,chain.end(),[&](size_t j){
            const auto& w=weighted[candidates[j]];
            return w.cube&&!w.inferred&&(stable[candidates[j]].id==layers[j].cls||
              w.observation.cls.id==layers[j].cls||w.observation.observed_color==layers[j].cls);
          });
          const bool action_full=metric_full&&bases_confirmed&&(stable[top_i].id==2||anchor.pure_front_color>=0||(anchor.metric_top&&anchor.direction>=0));
          if(action_full)tower_type="STANDARD "+compact;
          const bool preview_full=action_full;
          const std::string advisory=(full||partial_full)&&!preview_full?"UNKNOWN":(flip_target_=="RED_UP"||flip_target_=="BLUE_UP")?nvwa::towerDisplayActionFromFront(preview_full,anchor.direction,anchor.pure_front_color,flip_target_=="RED_UP"):"UNKNOWN";
          // The upper 350mm base survives RRT <-> RR when TOP Seg drops.
          // Keep the same anchor instead of changing the tower identity.
          const size_t identity_i=candidates[chain[layers[chain.front()].cls==2?1:0]];
          const auto& identity=weighted[identity_i];
          const uint64_t tower_id=stable[identity_i].track; // upstream hint, single namespace
          for(auto j:chain)layer_owner[j]=tower_id;
          nvwa::TowerDisplaySample ui{tower_id,{x0,y0,x1,y1},tower_type,advisory,true};
          const auto raw_veto=[&](bool active,const char* reason){
            if(active){if(!ui.raw_veto_sources.empty())ui.raw_veto_sources+=",";ui.raw_veto_sources+=reason;}
          };
          raw_veto(!full,"CHAIN_NOT_FULL");
          raw_veto(!metric_full,"CHAIN_NOT_FULL_METRIC");
          raw_veto(!bases_confirmed,"BASE_COLORS_UNCONFIRMED");
          raw_veto(!(stable[top_i].id==2||anchor.pure_front_color>=0||(anchor.metric_top&&anchor.direction>=0)),"TOP_EVIDENCE_MISSING");
          raw_veto(flip_target_!="RED_UP"&&flip_target_!="BLUE_UP","TARGET_INVALID");
          // Independent current top color evidence may revoke historical
          // advice even when strict full assembly or display pose is rejected.
          if(layers[chain.front()].cls==2&&anchor.metric_top&&anchor.cube&&!anchor.inferred&&!anchor.cube->inferred&&
             !anchor.observation.veto_top&&anchor.observation.mixed&&anchor.direction>=0&&
             (flip_target_=="RED_UP"||flip_target_=="BLUE_UP"))
            ui.measured_top_action=nvwa::towerDisplayActionFromFront(true,anchor.direction,anchor.pure_front_color,flip_target_=="RED_UP");
          if(identity.cube&&!identity.inferred&&!identity.cube->inferred){
            const auto& p=identity.cube->center;ui.anchor={p.x(),p.y(),p.z()};ui.anchor_valid=p.allFinite();
          }
          ui.rigid_box=partial_full||std::all_of(chain.begin(),chain.end(),[&](size_t j){return weighted[candidates[j]].cad_display_valid;});
          ui.partial_supported=partial_full;
          ui.metric_full_observed=metric_full;
          for(size_t j:chain){
            const auto i=candidates[j];const auto& w=weighted[i];
            const int slot=layers[j].cls==2?2:i==identity_i?1:0;
            if(w.cube&&!w.inferred&&!w.cube->inferred)ui.observed_slot_tracks[slot]=stable[i].track;
          }
          if(metric_full){
            ui.measured_slot_tracks={stable[candidates[chain[2]]].track,
              stable[candidates[chain[1]]].track,stable[candidates[chain[0]]].track};
          }
          // Build one current three-slot model for full and partial chains.
          // Keep the independently measured chain untouched for task logic.
          std::optional<nvwa::PreviewTowerModel> common;
          std::string common_reject_reason;
          if((full||chain.size()==2)&&!partial_full&&!missing_bottom&&ui.anchor_valid&&
             r.job->rgbd.info){
            std::array<const nvwa::LocalCube*,3> observed{};
            for(size_t k=0;k<chain.size();++k){
              const auto& w=weighted[candidates[chain[k]]];
              const int slot_index=layers[chain[k]].cls==2?2:
                candidates[chain[k]]==identity_i?1:0;
              if(w.cube&&!w.inferred&&!w.cube->inferred)observed[slot_index]=&*w.cube;
            }
            const auto lower=candidates[chain.back()];
            const bool local=chain.size()==2&&mate[lower]==candidates[chain.front()];
            common=nvwa::fitPreviewTowerModel(observed,local?pair_up[lower]:gravity_up,&common_reject_reason);
            if(b121_tracking_&&common&&r.job->rgbd.depth&&tower_id){
              const auto start=steadyNs();
              if(b121_attempts>=b121_attempt_limit||start-begin>=22000000LL||!fresh(r.job->stamp_ns)){
                ++b121_budget_skips;
                add(task.status[0],"b121_admission_"+std::to_string(tower_id),"TIME_OR_ATTEMPT_BUDGET");
              }else{
                add(task.status[0],"b121_admission_"+std::to_string(tower_id),"ATTEMPTED");
                ++b121_attempts;
                std::array<const std::vector<Eigen::Vector3d>*,3> clouds{};
                for(size_t j:chain){
                  const auto i=candidates[j];const int k=layers[j].cls==2?2:i==identity_i?1:0;
                  if(!weighted[i].b121_cloud.empty())clouds[k]=&weighted[i].b121_cloud;
                }
                const bool articulated=common->observed[0]&&common->observed[1]&&common->observed[2]&&!b121_legacy_rigid_;
                const auto tracking_model=articulated?nvwa::b121ArticulatedModel(*common,observed):*common;
                const auto result=b121_tracker_.update(tower_id,r.job->stamp_ns,ui.observed_slot_tracks,tracking_model,clouds);
                add(task.status[0],"b121_model_mode_"+std::to_string(tower_id),
                  articulated?"INDEPENDENT_YAW_TRANSVERSE":common->observed[0]&&common->observed[2]?"LEGACY_RIGID_FULL":"LEGACY_TWO_SLOT");
                b121_solver_ns+=steadyNs()-start;
                b121_optimizer_accepted+=result.accepted;
                std::string reason=result.reason;
                const auto attempt_suffix=std::to_string(tower_id);
                int probe_total=0,probe_outside=0,probe_duplicate=0,probe_invalid=0,probe_borderline=0,probe_valid=0;
                bool probe_evaluated=false;
                std::array<int,3> probe_valid_slots{};
                add(task.status[0],"b121_optimizer_reason_"+attempt_suffix,result.reason);
                add(task.status[0],"b121_attempt_type_"+attempt_suffix,ui.type);
                add(task.status[0],"b121_attempt_metric_full_"+attempt_suffix,ui.metric_full_observed?"true":"false");
                add(task.status[0],"b121_attempt_observed_slots_"+attempt_suffix,
                  std::to_string(ui.observed_slot_tracks[0])+","+std::to_string(ui.observed_slot_tracks[1])+","+std::to_string(ui.observed_slot_tracks[2]));
                add(task.status[0],"b121_attempt_cloud_sizes_"+attempt_suffix,
                  std::to_string(clouds[0]?clouds[0]->size():0)+","+std::to_string(clouds[1]?clouds[1]->size():0)+","+std::to_string(clouds[2]?clouds[2]->size():0));
                if(result.reason=="CURRENT_CAD_DISAGREEMENT"){
                  add(task.status[0],"b121_cad_disagreement_"+attempt_suffix,
                    std::string(result.shift_mm>12.?"SHIFT_GT_12MM":"SHIFT_OK")+"|"+
                    (result.angle_deg>3.?"ANGLE_GT_3DEG":"ANGLE_OK"));
                }
                if(result.accepted){
                  const auto& info=*r.job->rgbd.info;const auto& d=*r.job->rgbd.depth;
                  const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
                  bool ok=bytes&&!d.is_bigendian&&d.width==im.width&&d.height==im.height&&
                    d.step>=size_t(d.width)*bytes&&d.data.size()>=size_t(d.step)*d.height;
                  const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
                  const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
                  std::vector<cv::Point3d> xyz,probes;std::vector<int> probe_slots;
                  for(int k=0;k<3;++k)if(result.model.observed[k]){
                    const auto& q=result.model.slots[k];
                    for(const auto& v:q.vertices()){
                      if(!v.allFinite()||v.z()<=.15){ok=false;break;}
                      xyz.emplace_back(v.x(),v.y(),v.z());
                    }
                    for(int a=0;a<3;++a)for(int sign:{-1,1}){
                      const Eigen::Vector3d n=sign*q.axes.col(a),face=q.center+n*q.edge*.5;
                      if(face.norm()<.15||n.dot(face.normalized())>-.25)continue;
                      for(int u:{-1,0,1})for(int v:{-1,0,1}){
                        const Eigen::Vector3d p=face+.26*q.edge*(u*q.axes.col((a+1)%3)+v*q.axes.col((a+2)%3));
                        probes.emplace_back(p.x(),p.y(),p.z());probe_slots.push_back(k);
                      }
                    }
                  }
                  std::vector<cv::Point2d> uv,pixels;
                  if(ok&&!xyz.empty()&&!probes.empty())try{
                    cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
                    cv::projectPoints(probes,cv::Vec3d(),cv::Vec3d(),K,D,pixels);
                  }catch(const cv::Exception&){ok=false;}
                  std::array<int,3> supported{};int free=0,occluded=0;
                  probe_total=int(probes.size());
                  probe_evaluated=ok&&!pixels.empty()&&pixels.size()==probes.size();
                  std::vector<cv::Point> sampled;
                  for(size_t j=0;ok&&j<pixels.size();++j){
                    const auto& p=pixels[j];
                    if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<2||p.y<2||p.x>=d.width-2||p.y>=d.height-2){++probe_outside;continue;}
                    const cv::Point pix(cvRound(p.x),cvRound(p.y));
                    if(std::find(sampled.begin(),sampled.end(),pix)!=sampled.end()){++probe_duplicate;continue;}
                    sampled.push_back(pix);
                    const auto* ptr=d.data.data()+size_t(pix.y)*d.step+size_t(pix.x)*bytes;
                    double z=0.;if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);z=.001*n;}else{float n;std::memcpy(&n,ptr,4);z=n;}
                    if(!std::isfinite(z)||z<.15||z>4.){++probe_invalid;continue;}
                    ++probe_valid;++probe_valid_slots[probe_slots[j]];
                    const double err=z-probes[j].z;
                    if(err>.05)++free;else if(err<-.05)++occluded;
                    else if(std::abs(err)<=.025)++supported[probe_slots[j]];
                    else ++probe_borderline;
                  }
                  add(task.status[0],"b121_depth_probe_"+std::to_string(tower_id),cv::format("support=%d/%d/%d occluded=%d free=%d",supported[0],supported[1],supported[2],occluded,free));
                  std::array<double,4> box{{double(im.width),double(im.height),0.,0.}};
                  ok=ok&&uv.size()==xyz.size()&&!uv.empty();
                  for(const auto& p:uv){
                    if(!std::isfinite(p.x)||!std::isfinite(p.y)){ok=false;break;}
                    box[0]=std::min(box[0],std::clamp(p.x,0.,double(im.width)));
                    box[1]=std::min(box[1],std::clamp(p.y,0.,double(im.height)));
                    box[2]=std::max(box[2],std::clamp(p.x,0.,double(im.width)));
                    box[3]=std::max(box[3],std::clamp(p.y,0.,double(im.height)));
                  }
                  bool support_ok=true;for(int k=0;k<3;++k)if(result.model.observed[k]&&supported[k]<3)support_ok=false;
                  if(free)reason="FREE_SPACE_CONTRADICTION";
                  else if(!ok||box[2]<=box[0]||box[3]<=box[1])reason="PROJECTION_INVALID";
                  else if(!support_ok)reason="INSUFFICIENT_VISIBLE_DEPTH";
                  else if(steadyNs()-start>5000000LL||steadyNs()-begin>=28000000LL||!fresh(r.job->stamp_ns))reason="TIME_BUDGET";
                  else {
                    auto& ex=b121_extents[tower_id];ex.box=box;ex.slots=ui.observed_slot_tracks;ex.model=result.model;++b121_accepted;
                    const bool snapshot_ok=metric_full&&action_full&&result.model.observed[0]&&result.model.observed[1]&&result.model.observed[2]&&ui.observed_slot_tracks[0]&&ui.observed_slot_tracks[1]==tower_id&&ui.observed_slot_tracks[2];
                    if(snapshot_ok){b121_tracker_.confirmFull(tower_id,r.job->stamp_ns,ui.observed_slot_tracks,result.model);++b121_full_snapshots_saved;}
                    add(task.status[0],"b121_snapshot_gate_"+attempt_suffix,snapshot_ok?"SAVED":!metric_full?"NOT_METRIC_FULL":!action_full?"NOT_ACTION_FULL":"INCOMPLETE_MODEL_OR_IDS");
                  }
                  // A fresh seed is stored by the tracker itself (remember()).
                  // Erasing it here discarded exactly the state that makes the
                  // next frame compatible, so every frame re-seeded and the
                  // result could never converge to CURRENT_DEPTH_TRACKED.
                  if(reason!="CURRENT_DEPTH_TRACKED"&&reason!="INITIALIZED_CURRENT_CAD"&&
                     reason!="RELOCALIZED_CURRENT_CAD")b121_tracker_.erase(tower_id);
                }
                // Observed-layer validation and missing-layer projection remain independent.
                const auto vec3=[](const Eigen::Vector3d& v){
                  return cv::format("%.6f,%.6f,%.6f",v.x(),v.y(),v.z());
                };
                add(task.status[0],"b121_candidate_pose_valid_"+attempt_suffix,result.candidate_pose_valid?"true":"false");
                add(task.status[0],"b121_common_center_m_"+attempt_suffix,vec3(common->middle.center));
                if(result.candidate_pose_valid){
                  add(task.status[0],"b121_shift_optical_mm_"+attempt_suffix,vec3(result.shift_optical_mm));
                  add(task.status[0],"b121_rotation_optical_deg_"+attempt_suffix,vec3(result.rotation_optical_deg));
                }
                for(int k=0;k<3;++k)if(observed[k]){
                  const auto suffix=attempt_suffix+"_"+std::to_string(k);
                  add(task.status[0],"b121_independent_center_m_"+suffix,vec3(observed[k]->center));
                  const Eigen::Vector3d common_shift=1000.*(common->slots[k].center-observed[k]->center);
                  add(task.status[0],"b121_common_minus_independent_mm_"+suffix,vec3(common_shift));
                  add(task.status[0],"b121_seed_minus_independent_mm_"+suffix,vec3(1000.*(tracking_model.slots[k].center-observed[k]->center)));
                  if(result.candidate_pose_valid){
                    add(task.status[0],"b121_slot_shift_optical_mm_"+suffix,vec3(result.slot_shift_mm[k]));
                    add(task.status[0],"b121_candidate_minus_independent_mm_"+suffix,
                      vec3(1000.*(tracking_model.slots[k].center-observed[k]->center)+result.slot_shift_mm[k]));
                  }
                  add(task.status[0],"b121_slot_residual_"+suffix,cv::format(
                    "n=%d raw_rms_mm=%.4f candidate_rms_mm=%.4f raw_signed_mm=%.4f candidate_signed_mm=%.4f",
                    result.reference_counts[k],result.raw_slot_rms_mm[k],result.candidate_slot_rms_mm[k],
                    result.raw_slot_signed_mm[k],result.candidate_slot_signed_mm[k]));
                }
                if(result.rank>0){
                  std::string eig;
                  for(double value:result.eigenvalues){if(!eig.empty())eig+=",";eig+=cv::format("%.9g",value);}
                  add(task.status[0],"b121_information_eigenvalues_"+attempt_suffix,eig);
                }
                if(result.accepted){
                  add(task.status[0],"b121_probe_audit_"+attempt_suffix,cv::format(
                    "evaluated=%d planned=%d valid=%d outside=%d duplicate=%d invalid=%d borderline=%d valid_slots=%d/%d/%d observed=%d/%d/%d",
                    int(probe_evaluated),probe_total,probe_valid,probe_outside,probe_duplicate,probe_invalid,probe_borderline,
                    probe_valid_slots[0],probe_valid_slots[1],probe_valid_slots[2],
                    int(result.model.observed[0]),int(result.model.observed[1]),int(result.model.observed[2])));
                }
                b121_accept_reason=reason;
                b121_accept_stage=result.accepted?
                  (reason=="CURRENT_DEPTH_TRACKED"?"ACCEPTED":reason=="TIME_BUDGET"?"POST_SOLVE_BUDGET":"DEPTH_PROJECTION"):
                  (reason=="INITIALIZED_CURRENT_CAD"||reason=="RELOCALIZED_CURRENT_CAD"?"SEED_ONLY":"OPTIMIZER");
                add(task.status[0],"b121_track_"+std::to_string(tower_id),reason);
                add(task.status[0],"b121_fit_"+std::to_string(tower_id),cv::format("prior=%d rank=%d iterations=%d support=%zu raw_rms_mm=%.3f rms_mm=%.3f shift_mm=%.3f angle_deg=%.3f",int(result.prior_used),result.rank,result.iterations,result.support,result.raw_rms_mm,result.rms_mm,result.shift_mm,result.angle_deg));
                b121_elapsed_ns+=steadyNs()-start;
              }
            }
            if(common){
              const auto& info=*r.job->rgbd.info;
              const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
              const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
              std::vector<cv::Point3d> xyz;bool valid=true;
              for(int k=0;k<3;++k)if(common->observed[k])for(const auto& v:common->slots[k].vertices()){
                if(!v.allFinite()||v.z()<=.15){valid=false;break;}
                xyz.emplace_back(v.x(),v.y(),v.z());
              }
              std::vector<cv::Point2d> uv;
              if(valid)try{cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);}catch(const cv::Exception&){uv.clear();}
              std::array<double,4> box{{double(im.width),double(im.height),0.,0.}};
              valid=valid&&!xyz.empty()&&uv.size()==xyz.size();
              for(const auto& p:uv){
                if(!std::isfinite(p.x)||!std::isfinite(p.y)){valid=false;break;}
                box[0]=std::min(box[0],std::clamp(p.x,0.,double(im.width)));
                box[1]=std::min(box[1],std::clamp(p.y,0.,double(im.height)));
                box[2]=std::max(box[2],std::clamp(p.x,0.,double(im.width)));
                box[3]=std::max(box[3],std::clamp(p.y,0.,double(im.height)));
              }
              if(valid&&box[2]>box[0]&&box[3]>box[1]){
                ui.box=box;ui.rigid_box=true;ui.common_model=true;
              }else common.reset();
            }
            add(task.status[0],"tower_common_model_"+std::to_string(tower_id),common?
              cv::format("OK residual_mm=%.2f axis_deg=%.2f",1000.*common->max_center_residual,57.295779513*common->max_axis_error):
              common_reject_reason.empty()?"REJECTED":std::string("REJECTED ")+common_reject_reason);
          }
          const auto& lowest=weighted[candidates[chain.back()]];
          ui.bottom_out_of_frame=two_with_top&&!missing_bottom&&!partial_full&&anchor.metric_top&&
            lowest.cube&&!lowest.inferred&&!lowest.cube->inferred&&
            (lowest.observation.box[3]>=double(im.height)-6.||
             (cropped_box[2]>cropped_box[0]&&cropped_box[3]>=double(im.height)-2.));
          // Reproject from independently measured CURRENT geometry, not a
          // held display-filter pose. The semantic tracker still requires
          // compatible identity/history; this is not measured slot evidence.
          if(ui.bottom_out_of_frame&&lowest.cube&&!lowest.inferred&&!lowest.cube->inferred&&
             r.job->rgbd.info&&r.job->rgbd.depth&&
             (get(task.status[0],"rgbd_sync")=="EXACT"||get(task.status[0],"rgbd_sync")=="APPROX")){
            auto lower=common?common->slots[0]:*lowest.cube;
            if(!common){
              int vertical=0;for(int k=1;k<3;++k)if(std::abs(lower.axes.col(k).dot(gravity_up))>std::abs(lower.axes.col(vertical).dot(gravity_up)))vertical=k;
              Eigen::Vector3d down=lower.axes.col(vertical);if(down.dot(gravity_up)>0.)down=-down;
              lower.center+=down*.35;
            }
            const auto& info=*r.job->rgbd.info;
            const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
            const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
            std::vector<cv::Point3d> xyz;bool valid=true;
            for(const auto& p:lower.vertices()){
              if(!p.allFinite()||p.z()<=.15){valid=false;break;}
              xyz.emplace_back(p.x(),p.y(),p.z());
            }
            std::vector<cv::Point2d> uv;
            if(valid)try{cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);}catch(const cv::Exception&){uv.clear();}
            auto extent=ui.box;valid=uv.size()==8;
            for(const auto& p:uv){
              if(!std::isfinite(p.x)||!std::isfinite(p.y)){valid=false;break;}
              extent[0]=std::min(extent[0],std::clamp(p.x,0.,double(im.width)));
              extent[1]=std::min(extent[1],std::clamp(p.y,0.,double(im.height)));
              extent[2]=std::max(extent[2],std::clamp(p.x,0.,double(im.width)));
              extent[3]=std::max(extent[3],std::clamp(p.y,0.,double(im.height)));
            }
            ui.cropped_extent_valid=valid;ui.cropped_extent=extent;
          }
          // Project a nominal missing slot from the CURRENT measured middle CAD.
          // The semantic tracker may use it only with a compatible full history.
          if(chain.size()==2&&!partial_full&&!missing_bottom&&identity.cube&&
             !identity.inferred&&!identity.cube->inferred&&
             ui.anchor_valid&&r.job->rgbd.info&&r.job->rgbd.depth&&
             (get(task.status[0],"rgbd_sync")=="EXACT"||get(task.status[0],"rgbd_sync")=="APPROX")){
            ui.missing_slot=two_with_top?0:2;ui.missing_slot_state="SIZE_UNKNOWN";
            const auto& mid=*identity.cube;auto slot=mid;
            int vertical=0;for(int k=1;k<3;++k)
              if(std::abs(mid.axes.col(k).dot(gravity_up))>std::abs(mid.axes.col(vertical).dot(gravity_up)))vertical=k;
            Eigen::Vector3d down=mid.axes.col(vertical);if(down.dot(gravity_up)>0.)down=-down;
            slot.edge=two_with_top?.35:.20;
            slot.center=mid.center+(two_with_top?1.:-1.)*down*((mid.edge+slot.edge)*.5);
            if(common)slot=common->slots[ui.missing_slot];
            const auto& info=*r.job->rgbd.info;const auto& d=*r.job->rgbd.depth;
            const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
            const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
            std::vector<cv::Point3d> xyz;double far_z=0.,near_z=1e9;bool valid=true;
            for(const auto& p:slot.vertices()){
              if(!p.allFinite()||p.z()<=.15){valid=false;break;}
              far_z=std::max(far_z,p.z());near_z=std::min(near_z,p.z());
              xyz.emplace_back(p.x(),p.y(),p.z());
            }
            std::vector<cv::Point2d> uv;
            if(valid)try{cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);}catch(const cv::Exception&){uv.clear();}
            auto extent=ui.box;valid=uv.size()==8;
            double lx=1e9,ly=1e9,hx=-1e9,hy=-1e9;
            for(const auto& p:uv){
              if(!std::isfinite(p.x)||!std::isfinite(p.y)){valid=false;break;}
              lx=std::min(lx,p.x);ly=std::min(ly,p.y);hx=std::max(hx,p.x);hy=std::max(hy,p.y);
              extent[0]=std::min(extent[0],std::clamp(p.x,0.,double(im.width)));
              extent[1]=std::min(extent[1],std::clamp(p.y,0.,double(im.height)));
              extent[2]=std::max(extent[2],std::clamp(p.x,0.,double(im.width)));
              extent[3]=std::max(extent[3],std::clamp(p.y,0.,double(im.height)));
            }
            if(valid){
              const bool outside=hx<0||hy<0||lx>=im.width||ly>=im.height;
              const bool clipped=lx<2||ly<2||hx>=im.width-2||hy>=im.height-2;
              ui.missing_extent=outside?ui.box:extent;ui.missing_extent_valid=true;
              if(outside)ui.missing_slot_state="OUT_OF_FRAME";
              else if(clipped)ui.missing_slot_state="CLIPPED";
              const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
              if(!outside&&bytes&&!d.is_bigendian&&d.width==im.width&&d.height==im.height&&
                 d.step>=size_t(d.width)*bytes&&d.data.size()>=size_t(d.step)*d.height){
                // Distributed current depth probes, not nominal measured points.
                int facing=0;const Eigen::Vector3d view=slot.center.normalized();
                for(int k=1;k<3;++k)if(std::abs(slot.axes.col(k).dot(view))>
                  std::abs(slot.axes.col(facing).dot(view)))facing=k;
                const double sign=slot.axes.col(facing).dot(view)>0.?-1.:1.;
                std::vector<cv::Point3d> probes;
                for(int a:{-1,0,1})for(int b:{-1,0,1}){
                  const Eigen::Vector3d p=slot.center+sign*slot.edge*.5*slot.axes.col(facing)+
                    .28*slot.edge*a*slot.axes.col((facing+1)%3)+.28*slot.edge*b*slot.axes.col((facing+2)%3);
                  probes.emplace_back(p.x(),p.y(),p.z());
                }
                std::vector<cv::Point2d> pixels;
                try{cv::projectPoints(probes,cv::Vec3d(),cv::Vec3d(),K,D,pixels);}catch(const cv::Exception&){pixels.clear();}
                int seen=0,free=0,near=0,material=0;std::vector<cv::Point> sampled;
                for(size_t k=0;k<pixels.size();++k){
                  const auto& p=pixels[k];
                  if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<2||p.y<2||p.x>=d.width-2||p.y>=d.height-2)continue;
                  const cv::Point pixel(cvRound(p.x),cvRound(p.y));
                  if(std::find(sampled.begin(),sampled.end(),pixel)!=sampled.end())continue;
                  sampled.push_back(pixel);++seen;
                  const auto* ptr=d.data.data()+size_t(pixel.y)*d.step+size_t(pixel.x)*bytes;
                  double z=0.;if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);z=.001*n;}else{float n;std::memcpy(&n,ptr,4);z=n;}
                  if(!std::isfinite(z)||z<.15||z>4.)continue;
                  if(z>far_z+.05)++free;
                  else if(z<near_z-.05)++near;
                  else if(std::abs(z-probes[k].z)<=.035){
                    const auto rgb=raw.at<cv::Vec3b>(pixel.y,pixel.x);
                    const int red=im.encoding=="rgb8"?rgb[0]:rgb[2],blue=im.encoding=="rgb8"?rgb[2]:rgb[0],green=rgb[1];
                    if((red>65&&red>1.25*blue&&red>1.25*green)||
                       (blue>55&&blue>1.20*red&&blue>1.12*green))++material;
                  }
                }
                ui.missing_depth_support=material>=5;
                if(r.job->zoom_mode==7&&ui.missing_slot==2&&!clipped&&gravity_valid&&
                   !r.job->native_pair_tops.empty())
                  top_slot_probes.push_back({tower_id,{lx,ly,hx,hy},seen,free,near,material});
                if(!clipped&&seen==9&&free>=8&&material==0&&near==0){
                  ui.missing_slot_state="EMPTY_CANDIDATE";
                  // The display tracker requires consecutive current
                  // evidence before promotion. One nominal probe cannot
                  // certify that the real physical slot is empty.
                  ui.action="NO_ACT";
                }else if(!clipped&&seen>=6&&near>=6)ui.missing_slot_state="OCCLUDED";
                add(task.status[0],"tower_slot_probe_"+std::to_string(tower_id),
                  cv::format("slot=%d seen=%d free=%d nearer=%d material=%d",ui.missing_slot,seen,free,near,material));
              }
            }
          }
          // Separate display-only historical slot; never changes the raw
          // measured chain, nominal semantic probe or action authorization.
          auto b121_it=b121_extents.find(tower_id);
          std::string missing_skip=!b121_tracking_?"DISABLED":b121_disable_missing_projection_?"ABLATION_DISABLED":chain.size()!=2?"NOT_TWO_SLOT_CHAIN":b121_it==b121_extents.end()?"NO_ACCEPTED_CURRENT_TRACK":"NOT_EVALUATED";
          if(ui.missing_slot_state=="EMPTY_CANDIDATE"||ui.missing_slot_state=="CONFIRMED_EMPTY"||missing_bottom)
            b121_tracker_.revokeFull(tower_id);
          if(b121_it!=b121_extents.end()&&chain.size()==2&&!b121_disable_missing_projection_){
            auto& ex=b121_it->second;const int missing=two_with_top?0:2;ex.missing_slot=missing;
            const auto check=[&]()->std::string{
              if(missing_bottom)return "MISSING_BOTTOM_CONTRADICTION";
              if(partial_full)return "PARTIAL_FULL_PATH";
              if(ui.missing_slot_state=="EMPTY_CANDIDATE"||ui.missing_slot_state=="CONFIRMED_EMPTY")return "CURRENT_EMPTY_SLOT";
              if(!ui.missing_extent_valid)return "NO_NOMINAL_MISSING_EXTENT";
              if(ui.missing_slot!=missing)return "MISSING_SLOT_MISMATCH";
              if(steadyNs()-begin>=28000000LL||!fresh(r.job->stamp_ns))return "TIME_BUDGET";
              std::string snapshot_reason;
              const auto candidate=b121_tracker_.missingFromFull(tower_id,r.job->stamp_ns,ex.slots,ex.model,missing,&snapshot_reason);
              if(!candidate)return snapshot_reason;
              const auto& slot=*candidate;
              const auto& info=*r.job->rgbd.info;const auto& d=*r.job->rgbd.depth;
              const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
              if(!bytes||d.is_bigendian||d.width!=im.width||d.height!=im.height||
                 d.step<size_t(d.width)*bytes||d.data.size()<size_t(d.step)*d.height)return "INVALID_DEPTH";
              const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
              const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
              std::vector<cv::Point3d> xyz,probes;
              for(const auto& p:slot.vertices()){
                if(!p.allFinite()||p.z()<=.15)return "INVALID_PROJECTION";
                xyz.emplace_back(p.x(),p.y(),p.z());
              }
              for(int a=0;a<3;++a)for(int sign:{-1,1}){
                const Eigen::Vector3d n=sign*slot.axes.col(a),face=slot.center+n*slot.edge*.5;
                if(face.norm()<.15||n.dot(face.normalized())>-.25)continue;
                for(int u:{-1,0,1})for(int v:{-1,0,1}){
                  const Eigen::Vector3d p=face+.26*slot.edge*(u*slot.axes.col((a+1)%3)+v*slot.axes.col((a+2)%3));
                  probes.emplace_back(p.x(),p.y(),p.z());
                }
              }
              std::vector<cv::Point2d> uv,pixels;
              try{cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
                  cv::projectPoints(probes,cv::Vec3d(),cv::Vec3d(),K,D,pixels);}
              catch(const cv::Exception&){return "INVALID_PROJECTION";}
              if(uv.size()!=8||pixels.size()!=probes.size())return "INVALID_PROJECTION";
              std::array<double,4> box{{double(im.width),double(im.height),0.,0.}};
              for(const auto& p:uv){
                if(!std::isfinite(p.x)||!std::isfinite(p.y))return "INVALID_PROJECTION";
                box[0]=std::min(box[0],std::clamp(p.x,0.,double(im.width)));
                box[1]=std::min(box[1],std::clamp(p.y,0.,double(im.height)));
                box[2]=std::max(box[2],std::clamp(p.x,0.,double(im.width)));
                box[3]=std::max(box[3],std::clamp(p.y,0.,double(im.height)));
              }
              ++b121_missing_checked;
              int outside=0,invalid=0,duplicate=0,support=0,occluded=0,free=0,borderline=0;
              std::vector<cv::Point> sampled;
              for(size_t j=0;j<pixels.size();++j){
                const auto& p=pixels[j];
                if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<2||p.y<2||p.x>=d.width-2||p.y>=d.height-2){++outside;continue;}
                const cv::Point pix(cvRound(p.x),cvRound(p.y));
                if(std::find(sampled.begin(),sampled.end(),pix)!=sampled.end()){++duplicate;continue;}
                sampled.push_back(pix);
                const auto* ptr=d.data.data()+size_t(pix.y)*d.step+size_t(pix.x)*bytes;
                double z=0.;if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);z=.001*n;}else{float n;std::memcpy(&n,ptr,4);z=n;}
                if(!std::isfinite(z)||z<.15||z>4.){++invalid;continue;}
                const double err=z-probes[j].z;
                if(err>.05)++free;else if(err<-.05)++occluded;else if(std::abs(err)<=.025)++support;else ++borderline;
              }
              add(task.status[0],"b121_missing_probe_"+std::to_string(tower_id),cv::format(
                "slot=%d planned=%zu support=%d occluded=%d free=%d outside=%d invalid=%d duplicate=%d borderline=%d",
                missing,probes.size(),support,occluded,free,outside,invalid,duplicate,borderline));
              if(free)return "FREE_SPACE_CONTRADICTION";
              if(box[2]<=box[0]||box[3]<=box[1])return "OUT_OF_FRAME";
              if(support+occluded<3)return "INSUFFICIENT_VALID_DEPTH";
              if(steadyNs()-begin>=28000000LL||!fresh(r.job->stamp_ns))return "TIME_BUDGET";
              ex.missing_box=box;ex.missing_valid=true;++b121_missing_accepted;
              return "TRACKED_FROM_HISTORY";
            };
            ex.missing_reason=check();missing_skip=ex.missing_reason;
            add(task.status[0],"b121_missing_reason_"+std::to_string(tower_id),ex.missing_reason);
            if(ex.missing_reason=="FREE_SPACE_CONTRADICTION")b121_tracker_.revokeFull(tower_id);
          }
          add(task.status[0],"b121_missing_skip_reason_"+std::to_string(tower_id),missing_skip);
          if(chain.size()==2){
            if(!b121_missing_skip_reason.empty())b121_missing_skip_reason+="|";
            b121_missing_skip_reason+=std::to_string(tower_id)+":"+missing_skip;
          }
          const bool rejected_display=std::any_of(chain.begin(),chain.end(),[&](size_t j){return weighted[candidates[j]].rigid_display_rejected;});
          // POSE_OUTLIER_HELD is a temporal DISPLAY innovation gate, not
          // a rejection of the independent current CAD. Strict current
          // physical/contact/color evidence remains mandatory. Preserve
          // the old conservative behavior for incomplete chains.
          if(rejected_display&&!(metric_full&&action_full))ui.action=full?"UNKNOWN":"NO_ACT";
          if(rejected_display&&metric_full&&action_full)++display_only_holds;
          raw_veto(rejected_display&&!(metric_full&&action_full),"RIGID_DISPLAY_REJECTED");
          add(task.status[0],"tower_display_hold_"+std::to_string(tower_id),
            rejected_display?(metric_full&&action_full?"DISPLAY_ONLY_CURRENT_METRIC":"INCOMPLETE_VETO"):"NONE");
          // Experimental completion is never appended to weighted, layers,
          // measured_slot_tracks, metric_full or tower_display_input. It
          // is an acquisition-local, separately labelled visual hypothesis.
          const std::string completion_chain_gate=observation_mode_!="r9_three_models"?"MODE":
            full?"ALREADY_FULL":!two_with_top?"NO_TOP_MIDDLE_CHAIN":
            partial_full?"CROPPED_PARTIAL_PATH":missing_bottom?"MISSING_BOTTOM_CONTRADICTION":
            !gravity_valid?"NO_GRAVITY":
            identity.inferred||!identity.cube||identity.cube->inferred?"MIDDLE_NOT_METRIC":
            !anchor.metric_top||!anchor.cube||anchor.inferred||anchor.cube->inferred?"TOP_NOT_METRIC":
            ui.missing_slot_state=="EMPTY_CANDIDATE"?"EMPTY_SLOT":
            ui.missing_slot_state=="OUT_OF_FRAME"?"OUT_OF_FRAME":
            !r.job->rgbd.info||!r.job->rgbd.depth?"NO_RGBD":
            get(task.status[0],"rgbd_sync")!="EXACT"&&get(task.status[0],"rgbd_sync")!="APPROX"?"RGBD_UNSYNCED":
            "CHECK_LOCAL_CANDIDATE";
          add(task.status[0],"tower_completion_chain_gate_"+std::to_string(tower_id),completion_chain_gate);
          if(completion_chain_gate=="CHECK_LOCAL_CANDIDATE"){
            ++completion_eligible_chains;
            const auto& mid=*identity.cube;const auto& info=*r.job->rgbd.info;const auto& d=*r.job->rgbd.depth;
            const size_t bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
            const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
            const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
            std::vector<size_t> local;
            for(size_t i=0;i<weighted.size();++i){
              const auto& w=weighted[i];if(w.completion_cloud.empty())continue;
              const auto& b=w.observation.box;const auto& m=identity.observation.box;
              const double overlap=std::min(b[2],m[2])-std::max(b[0],m[0]);
              if(overlap<=0.||b[3]<=m[3]||std::abs(w.observation.depth-mid.center.z())>.45)continue;
              local.push_back(i);
            }
            if(local.empty())++completion_no_local;
            if(local.size()>1)++completion_ambiguous;
            if(local.size()==1){
              auto& row=task.status[weighted[local.front()].row];const auto& w=weighted[local.front()];
              if(completion_attempts>=1||steadyNs()-begin>=24000000LL||!fresh(r.job->stamp_ns)){
                ++completion_budget_skips;add(row,"completion_gate","BUDGET");
              }else{
                ++completion_attempts;
                const auto result=nvwa::previewOccludedBase(mid,w.completion_cloud,w.completion_planes,gravity_up);
                add(row,"completion_plane_count",std::to_string(result.planes));
                add(row,"completion_plane_rms_mm",cv::format("%.3f",result.plane_rms_mm));
                add(row,"completion_surface_rms_mm",cv::format("%.3f",result.rms_mm));
                add(row,"completion_coverage",cv::format("%.4f",result.coverage));
                add(row,"completion_center_interval_mm",cv::format("%.3f",result.center_interval_mm));
                std::string gate=result.reason;
                if(result.candidate&&bytes&&!d.is_bigendian&&d.width==im.width&&d.height==im.height&&
                   d.step>=size_t(d.width)*bytes&&d.data.size()>=size_t(d.step)*d.height){
                  const auto& q=*result.candidate;
                  std::vector<cv::Point3d> probes,vertices;
                  for(int k=0;k<3;++k)for(int sign:{-1,1}){
                    const Eigen::Vector3d n=sign*q.axes.col(k);
                    const Eigen::Vector3d face=q.center+n*q.edge*.5;
                    if(n.dot(face)>=0.)continue;
                    for(int a:{-1,0,1})for(int b:{-1,0,1}){
                      const Eigen::Vector3d p=face+.28*q.edge*a*q.axes.col((k+1)%3)+.28*q.edge*b*q.axes.col((k+2)%3);
                      probes.emplace_back(p.x(),p.y(),p.z());
                    }
                  }
                  bool valid=true;
                  for(const auto& p:q.vertices()){if(!p.allFinite()||p.z()<=.15){valid=false;break;}vertices.emplace_back(p.x(),p.y(),p.z());}
                  std::vector<cv::Point2d> uv,pixels;
                  if(valid&&!probes.empty())try{
                    cv::projectPoints(probes,cv::Vec3d(),cv::Vec3d(),K,D,pixels);
                    cv::projectPoints(vertices,cv::Vec3d(),cv::Vec3d(),K,D,uv);
                  }catch(const cv::Exception&){valid=false;}
                  int material=0,near=0,free=0;std::vector<cv::Point> sampled;
                  for(size_t k=0;k<pixels.size();++k){
                    const auto& p=pixels[k];if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<2||p.y<2||p.x>=d.width-2||p.y>=d.height-2)continue;
                    const cv::Point pixel(cvRound(p.x),cvRound(p.y));
                    if(std::find(sampled.begin(),sampled.end(),pixel)!=sampled.end())continue;
                    sampled.push_back(pixel);
                    const auto* ptr=d.data.data()+size_t(pixel.y)*d.step+size_t(pixel.x)*bytes;
                    double z=0.;if(bytes==2){uint16_t n;std::memcpy(&n,ptr,2);z=.001*n;}else{float n;std::memcpy(&n,ptr,4);z=n;}
                    if(!std::isfinite(z)||z<.15||z>4.)continue;
                    if(z<probes[k].z-.05)++near;
                    else if(z>probes[k].z+.05)++free;
                    else if(std::abs(z-probes[k].z)<=.035){
                      const auto rgb=raw.at<cv::Vec3b>(pixel.y,pixel.x);
                      const int red=im.encoding=="rgb8"?rgb[0]:rgb[2],blue=im.encoding=="rgb8"?rgb[2]:rgb[0],green=rgb[1];
                      if(w.observation.observed_color==0?(red>65&&red>1.25*blue&&red>1.25*green):
                         (blue>55&&blue>1.20*red&&blue>1.12*green))++material;
                    }
                  }
                  add(row,"completion_depth_probes",cv::format("material=%d nearer=%d free=%d",material,near,free));
                  std::array<double,4> box{{double(im.width),double(im.height),0.,0.}};
                  valid=valid&&uv.size()==8;
                  for(const auto& p:uv){
                    if(!std::isfinite(p.x)||!std::isfinite(p.y)){valid=false;break;}
                    box[0]=std::min(box[0],std::clamp(p.x,0.,double(im.width)));
                    box[1]=std::min(box[1],std::clamp(p.y,0.,double(im.height)));
                    box[2]=std::max(box[2],std::clamp(p.x,0.,double(im.width)));
                    box[3]=std::max(box[3],std::clamp(p.y,0.,double(im.height)));
                  }
                  if(free)gate="FREE_SPACE_CONTRADICTION";
                  else if(near<2||material<3)gate="INSUFFICIENT_OCCLUSION_OR_MATERIAL";
                  else if(!valid||box[2]<=box[0]||box[3]<=box[1])gate="PROJECTION_INVALID";
                  else if(steadyNs()-begin>=30000000LL||!fresh(r.job->stamp_ns))gate="RESULT_EXPIRED";
                  else {
                    gate="CONDITIONAL_DEPTH_SUPPORTED";
                    completed_previews.push_back({tower_id,local.front(),box,ui.measured_top_action,result.rms_mm,result.center_interval_mm});
                    add(row,"completion_center_xyz_mm",cv::format("%.2f,%.2f,%.2f",1000.*q.center.x(),1000.*q.center.y(),1000.*q.center.z()));
                  }
                }else if(result.candidate)gate="DEPTH_UNAVAILABLE";
                add(row,"completion_gate",gate);
              }
            }
          }
          raw_veto(ui.missing_slot_state=="EMPTY_CANDIDATE","EMPTY_SLOT_PROBE");
          tower_display_input.push_back(std::move(ui));
          // Pose origin is the bottom of the lowest visible base, not a
          // fabricated ground contact for an incomplete tower.
          nvwa::TowerPosePreview pose;
          std::string pnp_gate="NO_MEASURED_BOTTOM";
          int pnp_input_points=0;
          int64_t pose_pnp_ns=0;
          const auto& bottom=weighted[candidates[chain.back()]];
          if(layers[chain.back()].cls<2&&bottom.cube&&!bottom.inferred&&!bottom.cube->inferred){
            const auto& q=*bottom.cube;
            std::array<nvwa::TowerPoseKeypoint,8> kp{};
            bool pnp=false;
            const int pi=bottom.pose_index;
            // The original timer started before O(N^2) contact tests,
            // chain construction and slot probes. Those are not PnP work.
            // Bound actual solver work and attempts separately; do not
            // spend either budget on missing/invalid correspondences.
            if(!r.job->rgbd.info)pnp_gate="NO_CALIBRATION";
            else if(!r.job->pose_ok)pnp_gate="POSE_INPUT_INVALID";
            else if(pi<0||size_t(pi)>=r.job->pose_boxes.size())pnp_gate="NO_ASSOCIATED_POSE";
            else if(size_t(pi)<r.merged_pose.size()&&r.merged_pose[size_t(pi)])pnp_gate="MERGED_POSE";
            else if(r.job->pose_boxes[size_t(pi)].class_id!=layers[chain.back()].cls)pnp_gate="CLASS_MISMATCH";
            else if(r.job->pose_boxes[size_t(pi)].keypoints.size()!=8)pnp_gate="KEYPOINT_LAYOUT";
            else {
              const auto& points=r.job->pose_boxes[size_t(pi)].keypoints;
              for(size_t j=0;j<8;++j){
                kp[j]={points[j].x,points[j].y,points[j].confidence};
                const auto& v=kp[j];
                if(std::isfinite(v.x)&&std::isfinite(v.y)&&std::isfinite(v.confidence)&&
                   v.confidence>=.5&&v.x>=0&&v.y>=0&&v.x<im.width&&v.y<im.height)++pnp_input_points;
              }
              if(pnp_input_points<4)pnp_gate="INSUFFICIENT_POINTS";
              else if(!fresh(r.job->stamp_ns))pnp_gate="STALE_FRAME";
              else if(pose_attempts>=4||pnp_elapsed_ns>=3000000LL){
                pnp_gate="SOLVER_BUDGET";++pose_budget_skips;
              }else{
                pnp=true;++pose_attempts;pnp_gate="RUN";
              }
            }
            if(r.job->rgbd.info){
              const auto& info=*r.job->rgbd.info;
              const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
              const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
              const bool shared=get(task.status[bottom.row],"front_face_recovery")=="true";
              const auto pose_begin=steadyNs();
              pose=nvwa::previewTowerPose(q.center,q.axes,q.edge,kp,K,D,int(im.width),int(im.height),
                pnp,q.coverage,bottom.plane_count,shared,gravity_up);
              if(pnp){pose_pnp_ns=steadyNs()-pose_begin;pnp_elapsed_ns+=pose_pnp_ns;}
              if(!pose.valid&&pnp_gate=="RUN")pnp_gate="DEPTH_POSE_REJECTED";
              // The upper base may be offset or independently rotated.
              // Only close, currently measured and aligned bases corroborate
              // orientation; the lowest base position remains unchanged.
              if(pose.valid&&chain.size()>=2){
                const auto j=chain[chain.size()-2];
                const auto& upper=weighted[candidates[j]];
                if(layers[j].cls<2&&stable[candidates[j]].id>=0&&upper.cube&&
                   !upper.inferred&&!upper.cube->inferred)
                  nvwa::refineTowerBaseOrientation(pose,upper.cube->center,upper.cube->axes,
                    upper.cube->coverage,q.edge+upper.cube->edge*.5);
              }
            }
          }
          // If the bottom is inferred, report a separately named observed
          // layer anchor, NOT the full tower's bottom or an execution pose.
          nvwa::TowerPosePreview visible_anchor;uint64_t visible_anchor_track=0;
          if(!pose.valid&&r.job->rgbd.info){
            const auto& info=*r.job->rgbd.info;
            const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
            const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
            const std::array<nvwa::TowerPoseKeypoint,8> no_kp{};
            for(auto it=chain.rbegin();it!=chain.rend();++it){
              const auto j=*it;const auto i=candidates[j];const auto& w=weighted[i];
              if(layers[j].cls>=2||stable[i].id<0||!w.cube||w.inferred||w.cube->inferred)continue;
              const auto& q=*w.cube;
              visible_anchor=nvwa::previewTowerPose(q.center,q.axes,q.edge,no_kp,K,D,
                int(im.width),int(im.height),false,q.coverage,w.plane_count,false,gravity_up);
              if(visible_anchor.valid){visible_anchor_track=stable[i].track;break;}
            }
          }
          if(pose.valid)++pose_valid_count;
          if(pose.valid&&pose.source=="DEPTH_PNP")++pose_fused_count;
          Status pose_row;pose_row.name="b54/tower_pose/"+std::to_string(towers);
          pose_row.level=pose.valid?Status::OK:Status::WARN;
          pose_row.message=pose.source;
          add(pose_row,"frame_id",im.header.frame_id);
          add(pose_row,"origin","LOWEST_VISIBLE_BASE_BOTTOM");
          add(pose_row,"layers",std::to_string(chain.size()));
          add(pose_row,"tower_display_type",tower_type);
          add(pose_row,"tower_display_preview_only","true");
          add(pose_row,"tower_display_action",advisory);
          add(pose_row,"tower_display_track",std::to_string(tower_id));
          add(pose_row,"missing_bottom_depth_clear",missing_bottom?"true":"false");
          add(pose_row,"partial_bottom_supported",partial_full?"true":"false");
          add(pose_row,"missing_bottom_source",missing_bottom_source);
          add(pose_row,"structure_inferred",inferred?"true":"false");
          add(pose_row,"valid",pose.valid?"true":"false");
          add(pose_row,"source",pose.source);
          add(pose_row,"pnp_reason",pose.pnp_reason);
          add(pose_row,"pnp_gate",pnp_gate);
          add(pose_row,"pnp_input_points",std::to_string(pnp_input_points));
          add(pose_row,"pnp_solver_ms",cv::format("%.3f",pose_pnp_ns*1e-6));
          add(pose_row,"pnp_method",pose.pnp_method);
          add(pose_row,"depth_planes",std::to_string(bottom.plane_count));
          add(pose_row,"pnp_points",std::to_string(pose.points));
          add(pose_row,"pnp_weight",cv::format("%.3f",pose.pnp_weight));
          add(pose_row,"aligned_base_layers",std::to_string(pose.valid?pose.aligned_base_layers:0));
          add(pose_row,"bottom_track_id",std::to_string(stable[candidates[chain.back()]].track));
          if(jitter_pub_&&!inferred){
            Eigen::Vector3d lo=Eigen::Vector3d::Constant(std::numeric_limits<double>::infinity());
            Eigen::Vector3d hi=-lo;
            for(auto j:chain)for(const auto& v:weighted[candidates[j]].cube->vertices()){
              lo=lo.cwiseMin(v);hi=hi.cwiseMax(v);
            }
            const Eigen::Vector3d center=(lo+hi)*.5;
            if(center.allFinite())add(pose_row,"audit_tower_center_m",cv::format("%.6f,%.6f,%.6f",center.x(),center.y(),center.z()));
          }
          add(pose_row,"pnp_rms_px",cv::format("%.2f",pose.pnp_rms));
          add(pose_row,"depth_pnp_delta_m",cv::format("%.4f",pose.center_delta));
          add(pose_row,"depth_pnp_axis_delta_deg",cv::format("%.2f",pose.axis_delta));
          if(pose.valid){
            const Eigen::Quaterniond quat(pose.rotation);
            add(pose_row,"xyz_m",cv::format("%.4f,%.4f,%.4f",pose.bottom.x(),pose.bottom.y(),pose.bottom.z()));
            add(pose_row,"quaternion_xyzw",cv::format("%.6f,%.6f,%.6f,%.6f",quat.x(),quat.y(),quat.z(),quat.w()));
            add(pose_row,"rpy_assumed_level_deg",cv::format("%.1f,%.1f,%.1f",pose.roll,pose.pitch,pose.yaw));
            add(pose_row,"yaw_symmetry_deg","90");
          }
          add(pose_row,"visible_anchor_valid",visible_anchor.valid?"true":"false");
          add(pose_row,"visible_anchor_role","FALLBACK_ONLY_WHEN_BOTTOM_POSE_INVALID");
          if(visible_anchor.valid){
            add(pose_row,"visible_anchor_origin","OBSERVED_BASE_LAYER_BOTTOM");
            add(pose_row,"visible_anchor_track_id",std::to_string(visible_anchor_track));
            add(pose_row,"visible_anchor_xyz_m",cv::format("%.4f,%.4f,%.4f",visible_anchor.bottom.x(),visible_anchor.bottom.y(),visible_anchor.bottom.z()));
            add(pose_row,"visible_anchor_rpy_deg",cv::format("%.1f,%.1f,%.1f",visible_anchor.roll,visible_anchor.pitch,visible_anchor.yaw));
          }
          add(pose_row,"execution_authorized","false");
          task.status.push_back(std::move(pose_row));
          // Root scheduling is no longer detection order. Keep the legacy
          // best-pose tie deterministic for equally supported towers.
          if(chain.size()>best_layers||(chain.size()==best_layers&&
             ((pose.valid&&!best_pose.valid)||(active_roots.size()>1&&pose.valid==best_pose.valid&&
               tower_id&&(!best_pose_source_id||tower_id<best_pose_source_id))))){
            best_pose_source_id=tower_id;
            best_layers=chain.size();best_inferred=inferred;best_sequence=sequence;
            best_pose=pose;best_pose_number=towers;best_pose_planes=bottom.plane_count;
            best_pose_gate=pnp_gate;
            best_pose_track=stable[candidates[chain.back()]].track;
            best_visible_anchor=visible_anchor;best_visible_anchor_track=visible_anchor_track;
          }
        }
        // Display-only recovery near the strict contact boundary. All
        // three CADs must be current, distinct and mutually unique. Never
        // feed this softer chain to tower pose or action certification.
        size_t soft_full_towers=0;
        std::vector<std::array<size_t,3>> soft_chains;
        const auto nearContact=[&](size_t lower,size_t upper){
          for(const auto k:{candidates[lower],candidates[upper]})
            if(weighted[k].b131_far_face||mate[k]!=unmatched_layer)return false;
          if(lower==upper||layers[lower].cls>=2)return false;
          const auto& a=weighted[candidates[lower]];const auto& b=weighted[candidates[upper]];
          if(!a.cube||!b.cube||a.inferred||b.inferred||a.cube->inferred||b.cube->inferred)return false;
          const auto& x=*a.cube;const auto& y=*b.cube;
          const Eigen::Vector3d delta=level_from_optical*(x.center-y.center);
          const double gap=delta.y()-(x.edge+y.edge)*.5;
          return std::abs(gap)<=.060&&std::hypot(delta.x(),delta.z())<=.085;
        };
        if(gravity_valid)for(size_t top=0;top<layers.size();++top)if(layers[top].cls==2){
          std::vector<size_t> middle;
          for(size_t m=0;m<layers.size();++m)if(nearContact(m,top))middle.push_back(m);
          if(middle.size()!=1)continue;
          std::vector<size_t> bottom;
          for(size_t b=0;b<layers.size();++b)if(nearContact(b,middle[0]))bottom.push_back(b);
          if(bottom.size()==1)soft_chains.push_back({top,middle[0],bottom[0]});
        }
        // In a multi-tower scene a display-only soft contact must not
        // replace an already assembled strict partial tower. Keep its current
        // identity/observed layers; shadow candidates may only add an unclaimed stack.
        const bool multi_strict_scene=active_roots.size()>1||tower_display_input.size()>1;
        size_t soft_strict_preserved=0;
        for(const auto& c:soft_chains){
          if(std::count_if(soft_chains.begin(),soft_chains.end(),[&](const auto& other){
            for(auto a:c)for(auto b:other)if(a==b)return true;return false;
          })!=1)continue;
          const size_t ti=candidates[c[0]];
          const auto& top=weighted[ti];const size_t mi=candidates[c[1]];const auto& mid=weighted[mi];
          const auto id=stable[mi].track;
          if(!id||!top.metric_top)continue;
          if(std::any_of(c.begin(),c.end(),[&](size_t j){return used[j]&&layer_owner[j]!=id;}))continue;
          auto old=std::find_if(tower_display_input.begin(),tower_display_input.end(),[&](const auto& x){return x.id==id;});
          if(old!=tower_display_input.end()&&old->type.rfind("STANDARD ",0)==0)continue;
          // A confirmed missing base cannot be silently overridden.
          if(old!=tower_display_input.end()&&old->type.find(" WRONG")!=std::string::npos)continue;
          if(multi_strict_scene&&old!=tower_display_input.end()){++soft_strict_preserved;continue;}
          std::array<double,4> box{{double(im.width),double(im.height),0.,0.}};
          bool ok=true;for(auto j:c){
            const auto& w=weighted[candidates[j]];
            if(!w.cad_display_valid){ok=false;break;}
            const auto& b=w.cad_display_box;
            box[0]=std::min(box[0],b[0]);box[1]=std::min(box[1],b[1]);
            box[2]=std::max(box[2],b[2]);box[3]=std::max(box[3],b[3]);
          }
          if(!ok)continue;
          std::string type="STANDARD ";for(int k=2;k>=0;--k)type+=layers[c[k]].cls==0?"R":layers[c[k]].cls==1?"B":"T";
          const auto& p=mid.cube->center;
          nvwa::TowerDisplaySample sample{id,box,type,"UNKNOWN",true,{p.x(),p.y(),p.z()},p.allFinite(),true};
          // Soft contact is never a strict full measurement. The actual
          // measured CAD slot IDs may only corroborate bounded history.
          for(size_t k=0;k<3;++k)sample.observed_slot_tracks[2-k]=stable[candidates[c[k]]].track;
          sample.raw_veto_sources="SOFT_CONTACT_ONLY";
          if(!top.observation.veto_top&&top.observation.mixed&&top.direction>=0&&
             (flip_target_=="RED_UP"||flip_target_=="BLUE_UP"))
            sample.measured_top_action=nvwa::towerDisplayActionFromFront(true,top.direction,top.pure_front_color,flip_target_=="RED_UP");
          if(old==tower_display_input.end())tower_display_input.push_back(std::move(sample));else *old=std::move(sample);
          ++soft_full_towers;
        }
        add(task.status[0],"tower_display_soft_contact",std::to_string(soft_full_towers));
        add(task.status[0],"tower_display_soft_strict_preserved",std::to_string(soft_strict_preserved));
        // A single reliable base can anchor a short current-frame
        // projection. No assembly, class, or task evidence is manufactured.
        std::vector<nvwa::TowerSingleSlotCandidate> single_slots;
        if(tower_display_input.empty()&&assembly_ambiguous==0&&layers.size()==1&&
           r.job->rgbd.info&&layers[0].cls<2&&gravity_valid&&
           (get(task.status[0],"rgbd_sync")=="EXACT"||get(task.status[0],"rgbd_sync")=="APPROX")){
          const auto idx=candidates[0];const auto& w=weighted[idx];
          if(w.cube&&!w.inferred&&!w.cube->inferred&&w.cube->coverage>=.78&&
             stable[idx].track&&w.observation.observed_color==layers[0].cls&&!w.observation.mixed){
            const auto& q=*w.cube;
            const auto& info=*r.job->rgbd.info;
            const cv::Mat K(3,3,CV_64F,const_cast<double*>(info.k.data()));
            const cv::Mat D=info.d.empty()?cv::Mat():cv::Mat(info.d,true);
            int vertical=0;for(int k=1;k<3;++k)if(std::abs(q.axes.col(k).dot(gravity_up))>std::abs(q.axes.col(vertical).dot(gravity_up)))vertical=k;
            Eigen::Vector3d down=q.axes.col(vertical);if(down.dot(gravity_up)>0.)down=-down;
            for(int slot:{0,1}){
              const Eigen::Vector3d mid=q.center-(slot==0?.35:0.)*down;
              std::vector<cv::Point3d> xyz;bool valid=true;
              for(int k=0;k<3;++k){
                auto layer=q;layer.edge=k==2?.20:.35;
                layer.center=mid+(k==0?.35:k==2?-.275:0.)*down;
                for(const auto& pt:layer.vertices()){
                  if(!pt.allFinite()||pt.z()<=.15){valid=false;break;}
                  xyz.emplace_back(pt.x(),pt.y(),pt.z());
                }
              }
              if(!valid||xyz.size()!=24)continue;
              std::vector<cv::Point2d> uv;
              try{cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);}catch(const cv::Exception&){continue;}
              std::array<double,4> b{{double(im.width),double(im.height),0.,0.}};
              valid=uv.size()==xyz.size();
              for(const auto& pt:uv){
                if(!std::isfinite(pt.x)||!std::isfinite(pt.y)){valid=false;break;}
                b[0]=std::min(b[0],std::clamp(pt.x,0.,double(im.width)));
                b[1]=std::min(b[1],std::clamp(pt.y,0.,double(im.height)));
                b[2]=std::max(b[2],std::clamp(pt.x,0.,double(im.width)));
                b[3]=std::max(b[3],std::clamp(pt.y,0.,double(im.height)));
              }
              if(valid&&b[2]>b[0]&&b[3]>b[1])single_slots.push_back({
                stable[idx].track,slot,layers[0].cls==0?'R':'B',b,{mid.x(),mid.y(),mid.z()}});
            }
          }
        }
        using nvwa::b132::PairTopEvidence;
        const std::array<const std::optional<nvwa::b131::VerifiedPair>*,3> verified_pairs{{
          &r.job->verified_pair,&r.job->second_verified_pair,&r.job->third_verified_pair}};
        std::vector<std::pair<uint64_t,PairTopEvidence>> pair_top_previews;
        size_t pair_top_contact_pass=0,pair_top_candidate_pass=0,pair_top_attempts=0;
        const auto base_box=[](const nvwa::PoseBox& b){
          return std::array<double,4>{b.x1,b.y1,b.x2,b.y2};
        };
        const int grid_width=int(im.width),grid_height=int(im.height);
        std::function<double(int,int)> current_depth;
        const auto& acquisition=r.job->rgbd;
        if(r.job->zoom_mode==7&&coherent(acquisition)&&acquisition.depth_delta==0&&
           acquisition.calibration_epoch==active_epoch&&!acquisition.depth->is_bigendian&&
           acquisition.depth->width==im.width&&acquisition.depth->height==im.height){
          const auto& image=*acquisition.depth;
          const size_t bytes=image.encoding=="16UC1"?2:image.encoding=="32FC1"?4:0;
          if(bytes&&image.step>=im.width*bytes&&image.data.size()>=size_t(image.step)*im.height){
            current_depth=[d=acquisition.depth,bytes](int x,int y)->double{
              if(x<0||y<0||x>=int(d->width)||y>=int(d->height))return 0.;
              const auto* p=d->data.data()+size_t(y)*d->step+size_t(x)*bytes;
              if(bytes==2){uint16_t z;std::memcpy(&z,p,2);return .001*z;}
              float z;std::memcpy(&z,p,4);return z;
            };
          }
        }
        auto current_top_proposals=r.job->roi_top_candidates;
        for(const auto& pose:r.job->zoom_pose)if(pose.class_id==2&&pose.score>=.90)
          current_top_proposals.push_back(pose);
        // A real native token mask can survive a missing ROI pose. Require
        // same-frame support on the token and upper base, never infer a cap.
        const bool exact_top_depth=current_depth&&r.job->seg_ok&&!acquisition.cached_calibration&&
          acquisition.info_delta==0&&fresh(r.job->stamp_ns);
        size_t native_tokens=0;
        if(exact_top_depth)for(const auto& token:r.job->native_pair_tops){
          current_top_proposals.push_back(token.box);++native_tokens;
        }
        // Only verified pairs without an early observation need a second lookup.
        if(exact_top_depth&&std::any_of(verified_pairs.begin(),verified_pairs.end(),
           [](const auto* p){return p->has_value();})){
          for(const auto& mask:r.job->seg_frame.instances){
            if(!fresh(r.job->stamp_ns)||steadyNs()-begin>=28000000LL||native_tokens>=8)break;
            if(mask.box.class_id!=2||mask.box.score<.90)continue;
            const auto supports=[&](const nvwa::PoseBox& upper){
              return nvwa::b132::topAboveBase(mask.box,base_box(upper))&&
                nvwa::b132::currentRoiTop(mask,upper,grid_width,grid_height,acquisition.info->k[4],current_depth);
            };
            bool supported=false;
            for(const auto* pair:verified_pairs)if(*pair&&supports(pair->value().boxes[1])){supported=true;break;}
            if(supported&&std::none_of(r.job->native_pair_tops.begin(),r.job->native_pair_tops.end(),
                [&](const auto& token){return nvwa::bboxIoU(token.box,mask.box)>.99f;})){
              current_top_proposals.push_back(mask.box);++native_tokens;
            }
          }
        }
        add(task.status[0],"b132_depth_supported_top_masks",std::to_string(native_tokens));
        const auto unique_top=[&](const nvwa::PoseBox& top,const nvwa::b131::VerifiedPair& pair,uint64_t owner_id){
          if(!nvwa::b132::topAboveBase(top,base_box(pair.boxes[1])))return false;
          for(const auto* other:verified_pairs){
            if(!other->has_value()||&other->value()==&pair)continue;
            if(nvwa::b132::topAboveBase(top,base_box(other->value().boxes[1])))return false;
          }
          for(const auto& other:r.job->observed_pairs){
            const auto& upper=other.layer[1].box;
            if(nvwa::b132::iou(upper,base_box(pair.boxes[1]))<.50&&
               nvwa::b132::topAboveBase(top,upper))return false;
          }
          const auto box=base_box(top);
          for(const auto& tower:tower_display_input){
            if(tower.id==owner_id)continue;
            if(nvwa::b132::intersection(tower.box,box)>.50*nvwa::b132::area(box))return false;
          }
          return true;
        };
        size_t pair_samples_added=0,pair_samples_merged=0,pair_samples_rejected=0;
        std::vector<uint64_t> pair_source_ids;
        const auto append_pair=[&](const std::optional<nvwa::b131::VerifiedPair>& verified){
          if(r.job->zoom_mode!=7||!verified)return false;
          const auto& pair=*verified;
          const auto& lower=pair.boxes[0];const auto& upper=pair.boxes[1];
          const auto& center=pair.upper_cube.center;
          uint64_t pair_source_id=0;
          const auto append_result=nvwa::appendOrMergeCurrentRgbdPair(tower_display_input,
            {{base_box(lower),base_box(upper)}},{{lower.class_id,upper.class_id}},
            {{center.x(),center.y(),center.z()}},&pair_source_id);
          if(append_result==nvwa::CurrentRgbdPairAppendResult::Rejected){
            ++pair_samples_rejected;return false;
          }
          if(std::find(pair_source_ids.begin(),pair_source_ids.end(),pair_source_id)!=pair_source_ids.end()){
            ++pair_samples_rejected;return false;
          }
          pair_source_ids.push_back(pair_source_id);
          if(append_result==nvwa::CurrentRgbdPairAppendResult::Added)++pair_samples_added;
          else ++pair_samples_merged;
          auto evidence=PairTopEvidence::None;
          size_t contacts=0;
          std::optional<nvwa::PreviewLayerContact> contact_audit;
          if(gravity_valid&&fresh(r.job->stamp_ns)&&steadyNs()-begin<28000000LL){
            for(const auto& w:weighted){
              if(!fresh(r.job->stamp_ns)||steadyNs()-begin>=28000000LL)break;
              if(!w.metric_top||!w.cube||w.inferred||w.cube->inferred||
                 w.b130_coasted||w.observation.veto_top||!w.cad_display_valid||
                 std::abs(w.cube->edge-.20)>.001)continue;
              const auto& b=w.observation.box;
              const nvwa::PoseBox top{float(b[0]),float(b[1]),float(b[2]),float(b[3]),1.f,2};
              if(!unique_top(top,pair,pair_source_id))continue;
              const auto contact=nvwa::measurePreviewLayerContact(pair.upper_cube,*w.cube,gravity_up);
              if(!contact_audit||contact.within_limits)contact_audit=contact;
              contacts+=contact.within_limits;
            }
          }
          if(contact_audit){
            const auto& contact=*contact_audit;
            add(task.status[0],"b132_rgbd_top_contact_"+std::to_string(pair_top_attempts++),
              cv::format("%s gap_mm=%.2f corner_mm=%.2f support=%.3f",
                contacts>1?"AMBIGUOUS":contact.reason,
                contact.normal_gap_m*1000.,contact.worst_gap_m*1000.,contact.support_ratio));
          }
          if(contacts==1)evidence=PairTopEvidence::MeasuredContact;
          else if(contacts==0){
            std::vector<nvwa::PoseBox> strong_tops;
            for(const auto& top:current_top_proposals)if(top.score>=.90)strong_tops.push_back(top);
            if(nvwa::b132::uniqueTopProposal(strong_tops,base_box(upper),grid_width,grid_height,current_depth,
               [&](const auto& top){return unique_top(top,pair,pair_source_id);} ))
              evidence=PairTopEvidence::ModelProposal;
          }
          if(evidence!=PairTopEvidence::None)
            pair_top_previews.emplace_back(pair_source_id,evidence);
          return true;
        };
        const bool pair_added=append_pair(r.job->verified_pair);
        const bool second_pair_added=append_pair(r.job->second_verified_pair);
        const bool third_pair_added=append_pair(r.job->third_verified_pair);
        add(task.status[0],"b131_pair_admitted",pair_added?"true":"false");
        add(task.status[0],"b131_second_pair_admitted",second_pair_added?"true":"false");
        add(task.status[0],"b131_third_pair_admitted",third_pair_added?"true":"false");
        add(task.status[0],"b132_pair_sample_added",std::to_string(pair_samples_added));
        add(task.status[0],"b132_pair_sample_merged",std::to_string(pair_samples_merged));
        add(task.status[0],"b132_pair_sample_rejected",std::to_string(pair_samples_rejected));
        add(task.status[0],"tower_current_chain_count",std::to_string(tower_display_input.size()));
        add(task.status[0],"b132_metric_chains_before_display",std::to_string(std::count_if(
          tower_display_input.begin(),tower_display_input.end(),
          [](const auto& tower){return tower.current&&tower.metric_full_observed;})));
        const bool current_structure_contradiction=std::any_of(tower_display_input.begin(),tower_display_input.end(),[](const auto& s){
          return s.type.find(" WRONG")!=std::string::npos||s.missing_slot_state=="EMPTY_CANDIDATE"||
            s.missing_slot_state=="CONFIRMED_EMPTY";
        });
        add(task.status[0],"tower_current_structure_contradiction",current_structure_contradiction?"true":"false");
        auto shown_towers=tower_semantic.update(tower_display_input,r.job->stamp_ns,single_slots,
          r.job->zoom_mode==7?&image_layers:nullptr,r.job->zoom_mode!=7,r.job->zoom_mode==7);
        const auto geometric_card_count=shown_towers.size();
        const char* observed_mode=std::getenv("B132_OBSERVED_TOWERS");
        if(r.job->zoom_mode==7&&observed_mode&&std::string(observed_mode)!="0"){
          const char* recovery=std::getenv("B132_OCCLUDED_TOWER_RECOVERY");
          auto occlusion_depth=current_depth;
          if(!recovery||std::string_view(recovery)=="0")occlusion_depth={};
          std::vector<nvwa::PoseBox> current_pixel_layers;
          for(const auto& mask:r.job->seg_frame.instances)current_pixel_layers.push_back(mask.box);
          for(const auto& mask:r.job->zoom_seg)current_pixel_layers.push_back(mask.box);
          shown_towers=nvwa::b132::observedTowerPreview(shown_towers,tower_display_input,
            r.job->observed_pairs,observed_tower_tracker,r.job->stamp_ns,
            r.job->observed_layers,grid_width,grid_height,occlusion_depth,current_top_proposals,current_pixel_layers,pair_motion);
        }
        size_t projected_top_matches=0;
        for(auto& shown:shown_towers){
          if(shown.held||!shown.value.current)continue;
          const auto evidence=std::find_if(pair_top_previews.begin(),pair_top_previews.end(),
            [&](const auto& e){return e.first==shown.current_source_id;});
          const bool projected=evidence==pair_top_previews.end();
          if(projected&&(!exact_top_depth||top_slot_probes.empty()||!fresh(r.job->stamp_ns)))continue;
          auto raw_sample=std::find_if(tower_display_input.begin(),tower_display_input.end(),
            [&](const auto& v){return v.id==shown.current_source_id;});
          if(raw_sample==tower_display_input.end())continue;
          if(projected){
            if(shown.value.type!=raw_sample->type||shown.value.remembered_full||
               shown.value.projected_history||shown.value.projected_unconfirmed||
               shown.value.missing_slot_state!="SIZE_UNKNOWN"||
               !nvwa::b132::bindNativeSlotTop(*raw_sample,tower_display_input,top_slot_probes,
                 r.job->observed_pairs,r.job->native_pair_tops,current_top_proposals,
                 grid_width,grid_height,current_depth))continue;
            ++projected_top_matches;
          }else if(!nvwa::b132::showCurrentPairTop(*raw_sample,evidence->second))continue;
          // Keep the filtered base box and persistent display ID.
          shown.value.type=raw_sample->type;
          shown.value.action=raw_sample->action;
          shown.value.missing_slot=raw_sample->missing_slot;
          shown.value.missing_slot_state=raw_sample->missing_slot_state;
          shown.value.raw_veto_sources=raw_sample->raw_veto_sources;
          shown.value.current_rgbd_pair=raw_sample->current_rgbd_pair;
          shown.value.metric_full_observed=false;
          shown.visual_category="THREE_LAYER";
          shown.current_veto=true;
          shown.confirming=true;
          shown.action_held=false;
          shown.top_action_current=false;
          shown.top_action_visual="UNKNOWN";
          shown.veto_sources=raw_sample->raw_veto_sources;
          shown.semantic_action="UNKNOWN";
          shown.semantic_state="UNKNOWN";
          if(!projected){
            pair_top_contact_pass+=evidence->second==PairTopEvidence::MeasuredContact;
            pair_top_candidate_pass+=evidence->second==PairTopEvidence::ModelProposal;
          }
        }
        add(task.status[0],"b132_projected_top_matches",std::to_string(projected_top_matches));
        add(task.status[0],"b132_rgbd_pair_top_contact",std::to_string(pair_top_contact_pass));
        add(task.status[0],"b132_rgbd_pair_top_proposal",std::to_string(pair_top_candidate_pass));
        add(task.status[0],"b132_bottom_occluded_cards",std::to_string(std::count_if(
          shown_towers.begin(),shown_towers.end(),[](const auto& t){
            return t.value.observed_pair_only&&t.value.missing_slot==0&&t.value.missing_slot_state=="OCCLUDED";
          })));
        add(task.status[0],"b132_top_candidate_cards",std::to_string(std::count_if(shown_towers.begin(),shown_towers.end(),
          [](const auto& t){return t.value.current&&!t.held&&t.value.raw_veto_sources.find("CURRENT_TOP_MODEL_PROPOSAL")!=std::string::npos;})));
        add(task.status[0],"b132_pixel_pair_cards",std::to_string(std::count_if(shown_towers.begin(),shown_towers.end(),
          [](const auto& t){return t.value.observed_pair_only&&t.value.missing_slot_state=="DEPTH_UNAVAILABLE";})));
        add(task.status[0],"b132_geometric_card_count",std::to_string(geometric_card_count));
        const auto raw_card_count=shown_towers.size();
        add(task.status[0],"b132_id_camera_motion",std::to_string(std::count_if(shown_towers.begin(),shown_towers.end(),
          [](const auto& t){return !t.held&&t.value.current&&t.identity_recovery&&std::string_view(t.identity_recovery)=="CURRENT_MOTION_PAIR";})));
        add(task.status[0],"b132_consecutive_contacts",std::to_string(std::count_if(shown_towers.begin(),shown_towers.end(),
          [](const auto& t){return !t.held&&t.value.current&&t.identity_recovery&&std::string_view(t.identity_recovery)=="CURRENT_CONSECUTIVE_CONTACT";})));
        add(task.status[0],"b132_id_reacquired",std::to_string(std::count_if(shown_towers.begin(),shown_towers.end(),
          [](const auto& t){return !t.held&&t.value.current&&t.identity_recovery&&std::string_view(t.identity_recovery)=="CURRENT_REACQUIRED_PAIR";})));
        add(task.status[0],"b132_observed_only_count",std::to_string(std::count_if(shown_towers.begin(),shown_towers.end(),
          [](const auto& t){return t.value.observed_pair_only;})));
        // Preview cards are a per-frame mirror of the acquisition: one frame
        // without a mask, without a passing depth/size audit, or without a CAD
        // fit used to remove the card for exactly that frame (170 on/off
        // transitions, 86 off-runs, 38 of them one frame long). Decide the
        // display state from consecutive frames instead: a bounded, labelled
        // hold for short gaps, an appear vote for pairing-only cards, and an
        // immediate cancel on fresh contradictory evidence. Nothing here is a
        // measurement, a promotion, or a "verified" verdict.
        if(r.job->zoom_mode==7){
          // Diagnostic only, and the one piece of evidence the displayed list
          // cannot carry: the card list BEFORE the display rule saw it. A card
          // the appear vote withheld or a pairing card deferred behind a held
          // outline never reaches the displayed rows, so without this row an
          // offline replay of a recorded session re-feeds the rule its own
          // output (measured on 2026-12-22: the replayed card count went UP
          // instead of down). `id:observed_only:layercode:x1,y1,x2,y2` joined
          // by `|`, in the order the rule received them; empty when the frame
          // had no card. Recorded only, never read back by any decision.
          std::string raw_card_rows;
          for(const auto& t:shown_towers){
            if(t.value.id==0)continue;
            if(!raw_card_rows.empty())raw_card_rows+="|";
            raw_card_rows+=std::to_string(t.value.id)+":"+
              (t.value.observed_pair_only?"true":"false")+":"+
              nvwa::b132::CardDisplayStability::layerCode(t.value.type)+":"+
              cv::format("%.3f,%.3f,%.3f,%.3f",t.value.box[0],t.value.box[1],
                t.value.box[2],t.value.box[3]);
          }
          add(task.status[0],"b132_card_raw_cards",raw_card_rows);
          shown_towers=card_stability.update(shown_towers,r.job->stamp_ns);
          add(task.status[0],"b132_card_display_hysteresis","B132_CARD_STABILITY_V1");
          add(task.status[0],"b132_card_raw_count",std::to_string(raw_card_count));
          add(task.status[0],"b132_card_rule",
            cv::format("%d/%d/%.0f/%.0f",card_stability.rule().appear_frames,
              card_stability.rule().disappear_frames,
              card_stability.rule().max_hold_ns*1e-6,card_stability.rule().stale_gap_ns*1e-6));
        }
        // Pose smoothing follows the persistent semantic tower identity.
        // The bottom CAD track may be recreated as layers enter/leave the view.
        uint64_t best_pose_display_id=0;
        for(const auto& shown:shown_towers)if(shown.current_source_id==best_pose_source_id){
          best_pose_display_id=shown.value.id;break;
        }
        if(!best_pose_display_id)best_pose_display_id=best_pose_source_id;
        // The raw middle material track and the semantic display ID are
        // different namespaces. Match through this frame's explicit source.
        const bool completed=completed_previews.size()==1&&tower_display_input.size()==1&&
          shown_towers.size()==1&&!shown_towers.front().held&&
          shown_towers.front().current_source_id==completed_previews.front().tower_id&&
          completion_ambiguous==0&&!current_structure_contradiction&&gravity_valid;
        add(task.status[0],"tower_completion_partial_inputs",std::to_string(completion_partial_inputs));
        add(task.status[0],"tower_completion_eligible_chains",std::to_string(completion_eligible_chains));
        add(task.status[0],"tower_completion_no_local",std::to_string(completion_no_local));
        add(task.status[0],"tower_completion_frame_gate",completed?"ACCEPTED":!gravity_valid?"NO_GRAVITY":completion_partial_inputs==0?"NO_PARTIAL_INPUT":completion_eligible_chains==0?"NO_ELIGIBLE_CHAIN":completion_no_local?"NO_MATCHING_LOCAL":completion_ambiguous?"AMBIGUOUS_LOCAL":completion_budget_skips?"BUDGET":completed_previews.empty()?"GEOMETRY_REJECTED":"DISPLAY_ASSOCIATION_OR_CONTRADICTION");
        add(task.status[0],"tower_metric_completed",completed?"true":"false");
        add(task.status[0],"tower_completion_attempts",std::to_string(completion_attempts));
        add(task.status[0],"tower_completion_budget_skips",std::to_string(completion_budget_skips));
        add(task.status[0],"tower_completion_ambiguous",std::to_string(completion_ambiguous));
        add(task.status[0],"tower_display_only_holds",std::to_string(display_only_holds));
        add(task.status[0],"tower_completion_action",completed?completed_previews.front().action:"UNKNOWN");
        if(completed){
          const auto& p=completed_previews.front();const auto& box=p.box;
          add(task.status[0],"tower_completion_source_id",std::to_string(p.tower_id));
          add(task.status[0],"tower_completion_id",std::to_string(shown_towers.front().value.id));
          add(task.status[0],"tower_completion_rms_mm",cv::format("%.3f",p.rms));
          add(task.status[0],"tower_completion_interval_mm",cv::format("%.3f",p.interval));
          const cv::Scalar orange(0,170,255);
          const cv::Point a(std::clamp(int(box[0]*r.sx),0,r.base.cols-1),std::clamp(int(box[1]*r.sy),36,r.base.rows-1));
          const cv::Point b(std::clamp(int(box[2]*r.sx),0,r.base.cols-1),std::clamp(int(box[3]*r.sy),36,r.base.rows-1));
          b54::dashedTowerBox(r.base,a,b,orange);
          overlayText(r.base,"底层补全参考 · 非完整实测","CONDITIONAL BASE / NOT MEASURED",a+cv::Point(0,14),.38,orange);
        }
        add(task.status[0],"tower_single_slot_hypotheses",std::to_string(single_slots.size()));
        // Diagnostic only. Record the fate of every accepted candidate,
        // including candidates with no current semantic display association.
        std::map<uint64_t,std::string> b121_draw_outcomes;
        const auto b121_slot_string=[](const nvwa::B121Slots& slots){
          return std::to_string(slots[0])+","+std::to_string(slots[1])+","+std::to_string(slots[2]);
        };
        const auto b121_append_reason=[](std::string& dst,const std::string& reason){
          if(!dst.empty())dst+="|";dst+=reason;
        };
        size_t held_towers=0,complete_towers=0,three_layer_towers=0,wrong_towers=0,short_top_holds=0,image_supported_holds=0;
        size_t current_full_three_layer=0;
        size_t card_held_cards=0;long long card_held_max_age_ms=0;
        add(task.status[0],"tower_debug_team",flip_target_=="RED_UP"?"RED":flip_target_=="BLUE_UP"?"BLUE":"UNKNOWN");
        std::string debug_tower_codes;
        [[gnu::used]] static constexpr char card_schema[]="B123_TOWER_CARDS_V4";
        add(task.status[0],"tower_card_schema",card_schema);
        size_t debug_tower_row=0;
        for(const auto& t:shown_towers){
          const auto& v=t.value;held_towers+=t.held;
          const bool short_top_hold=t.held&&v.missing_slot_state=="SHORT_DISPLAY_HOLD";
          short_top_holds+=short_top_hold;
          image_supported_holds+=short_top_hold&&t.image_supported;
          const auto category=t.visual_category.empty()?nvwa::towerDisplayCategory(v.type,v.action,t.held,t.confirming):t.visual_category;
          const auto col=b54::towerCategoryColor(category);
          complete_towers+=category=="COMPLETE";three_layer_towers+=category=="THREE_LAYER";wrong_towers+=category=="WRONG";
          const bool history_structure=nvwa::towerStructureHistory(t);
          auto draw_box=v.box;
          const auto tracked=b121_extents.find(t.current_source_id);
          const bool b121_use_tracked=tracked!=b121_extents.end()&&!t.held&&!history_structure&&!v.projected_unconfirmed&&
             !v.partial_supported&&!v.remembered_full&&!v.projected_history&&
             tracked->second.slots==v.observed_slot_tracks;
          // Diagnostic only; use exactly the single-tower metric_full_current
          // denominator reported below. Also cover an empty extent map.
          if(shown_towers.size()==1&&v.metric_full_observed){
            const char* first_fail=tracked==b121_extents.end()?"NO_TRACKED_EXTENT":
              t.held?"HELD":history_structure?"HISTORY_STRUCTURE":
              v.projected_unconfirmed?"PROJECTED_UNCONFIRMED":
              v.partial_supported?"PARTIAL_SUPPORTED":v.remembered_full?"REMEMBERED_FULL":
              v.projected_history?"PROJECTED_HISTORY":
              tracked->second.slots!=v.observed_slot_tracks?"SLOT_ID_MISMATCH":"PASS";
            add(task.status[0],"b121_strict_gate_first_fail",first_fail);
            // This is the per-acquisition accepted extent table, not
            // the persistent tracker state. Keys use current source IDs.
            add(task.status[0],"b121_track_table_size",std::to_string(b121_extents.size()));
            add(task.status[0],"b121_track_query_key",std::to_string(t.current_source_id));
            std::string table_keys;
            size_t key_count=0;
            for(const auto& entry:b121_extents){
              if(key_count++>=4)break;
              if(!table_keys.empty())table_keys+=",";
              table_keys+=std::to_string(entry.first);
            }
            add(task.status[0],"b121_track_table_keys",table_keys.empty()?"EMPTY":table_keys);
          }
          if(b121_use_tracked){
            draw_box=b121_full_box_debug_?tracked->second.box:nvwa::b121HorizontalPreviewBox(v.box,tracked->second.box);
            ++b121_drawn;++b121_any_drawn;
          }
          // Co-located comparison for every displayed tower, regardless of
          // tracker acceptance. Coordinates are original image pixels.
          const auto box_text=[](const std::array<double,4>& q){return cv::format("%.3f,%.3f,%.3f,%.3f",q[0],q[1],q[2],q[3]);};
          const auto render_id=std::to_string(v.id);
          add(task.status[0],"b121_baseline_box_"+render_id,box_text(v.box));
          add(task.status[0],"b121_render_mode_"+render_id,b121_use_tracked?(b121_full_box_debug_?"FULL_TRACKED_BOX":"HORIZONTAL_ONLY"):"BASELINE");
          add(task.status[0],"b121_render_source_"+render_id,std::to_string(t.current_source_id));
          if(tracked!=b121_extents.end())add(task.status[0],"b121_candidate_box_"+render_id,box_text(tracked->second.box));
          if(!b121_extents.empty()){
            const bool matched=tracked!=b121_extents.end();
            const bool slots_match=matched&&tracked->second.slots==v.observed_slot_tracks;
            std::string reasons;
            if(!matched)b121_append_reason(reasons,"NO_MATCHING_SOURCE");
            if(t.held)b121_append_reason(reasons,"HELD");
            if(history_structure)b121_append_reason(reasons,"HISTORY_STRUCTURE");
            if(v.projected_unconfirmed)b121_append_reason(reasons,"PROJECTED_UNCONFIRMED");
            if(v.partial_supported)b121_append_reason(reasons,"PARTIAL_SUPPORTED");
            if(v.remembered_full)b121_append_reason(reasons,"REMEMBERED_FULL");
            if(v.projected_history)b121_append_reason(reasons,"PROJECTED_HISTORY");
            if(matched&&!slots_match)b121_append_reason(reasons,"SLOT_ID_MISMATCH");
            const auto suffix=std::to_string(v.id);
            add(task.status[0],"b121_draw_gate_"+suffix,
              "source_id="+std::to_string(t.current_source_id)+
              " source_match="+std::to_string(int(matched))+
              " held="+std::to_string(int(t.held))+
              " history_structure="+std::to_string(int(history_structure))+
              " projected_unconfirmed="+std::to_string(int(v.projected_unconfirmed))+
              " partial_supported="+std::to_string(int(v.partial_supported))+
              " remembered_full="+std::to_string(int(v.remembered_full))+
              " projected_history="+std::to_string(int(v.projected_history))+
              " slots_match="+(matched?std::to_string(int(slots_match)):std::string("NA"))+
              " metric_full="+std::to_string(int(v.metric_full_observed))+
              " shown_slots="+b121_slot_string(v.observed_slot_tracks)+
              " accepted_slots="+(matched?b121_slot_string(tracked->second.slots):std::string("NA")));
            add(task.status[0],"b121_draw_display_reason_"+suffix,b121_use_tracked?"DRAWN":reasons);
            if(matched){
              auto& outcome=b121_draw_outcomes[tracked->first];
              if(b121_use_tracked)outcome="DRAWN";
              else if(outcome!="DRAWN")b121_append_reason(outcome,reasons.empty()?"UNEXPLAINED":reasons);
            }
          }
          const cv::Point a(std::clamp(int(draw_box[0]*r.sx)-5,0,r.base.cols-1),std::clamp(int(draw_box[1]*r.sy)-5,36,r.base.rows-1));
          const cv::Point b(std::clamp(int(draw_box[2]*r.sx)+5,0,r.base.cols-1),std::clamp(int(draw_box[3]*r.sy)+5,36,r.base.rows-1));
          add(task.status[0],"b121_rendered_box_"+std::to_string(v.id),cv::format("%.3f,%.3f,%.3f,%.3f",draw_box[0],draw_box[1],draw_box[2],draw_box[3]));
          // Keep the legacy history envelope. Only the missing slot gets a
          // distinct verified hypothesis overlay; no new green certainty.
          if(tracked!=b121_extents.end()&&!t.held&&v.projected_history&&!v.projected_unconfirmed&&
             tracked->second.slots==v.observed_slot_tracks&&tracked->second.missing_valid&&
             tracked->second.missing_slot==v.missing_slot&&!current_structure_contradiction){
            const auto& mb=tracked->second.missing_box;
            const cv::Point ma(std::clamp(int(mb[0]*r.sx),0,r.base.cols-1),std::clamp(int(mb[1]*r.sy),36,r.base.rows-1));
            const cv::Point mz(std::clamp(int(mb[2]*r.sx),0,r.base.cols-1),std::clamp(int(mb[3]*r.sy),36,r.base.rows-1));
            if(mz.x>ma.x&&mz.y>ma.y){
              b54::dashedTowerBox(r.base,ma,mz,cv::Scalar(160,160,160));
              overlayText(r.base,"缺测层跟踪 · 历史","TRACKED_FROM_HISTORY",ma+cv::Point(0,14),.36,{160,160,160});
              ++b121_missing_drawn;if(!b121_use_tracked)++b121_any_drawn;
              b121_draw_outcomes[tracked->first]="DRAWN_HISTORY_SLOT";
              add(task.status[0],"b121_missing_draw_box_"+std::to_string(v.id),cv::format("%.3f,%.3f,%.3f,%.3f",mb[0],mb[1],mb[2],mb[3]));
            }
          }
          if(history_structure||v.projected_unconfirmed||t.held)b54::dashedTowerBox(r.base,a,b,col);
          else if(r.job->zoom_mode==7)cv::rectangle(r.base,a,b,col,1,cv::LINE_AA);
          else b54::hatchBox(r.base,a,b,col,8);
          const auto current_action=nvwa::towerCurrentAdvisory(t);
          // Ownership is independent of base colors. Require current full
          // geometry and a unique matching raw current observation/action.
          const auto raw_matches=std::count_if(tower_display_input.begin(),tower_display_input.end(),
            [&](const auto& s){return s.id==t.current_source_id;});
          const auto raw=std::find_if(tower_display_input.begin(),tower_display_input.end(),
            [&](const auto& s){return s.id==t.current_source_id;});
          const bool team_full=raw_matches==1&&raw!=tower_display_input.end()&&raw->current&&
            raw->metric_full_observed&&v.metric_full_observed&&raw->type==v.type&&
            raw->action==current_action&&raw->observed_slot_tracks==v.observed_slot_tracks&&
            v.type.rfind("STANDARD ",0)==0&&!history_structure&&!t.held&&
            v.missing_slot_state!="EMPTY_CANDIDATE"&&v.missing_slot_state!="CONFIRMED_EMPTY";
          const auto team_view=nvwa::towerTeamPreview(flip_target_,team_full,current_action);
          const auto debug_state=nvwa::towerDebugState(v.type,
            raw_matches==1&&raw!=tower_display_input.end()&&raw->current&&!t.held?raw->type:"",
            v.metric_full_observed,history_structure||t.held||v.remembered_full||v.projected_history||v.single_slot_history,
            v.projected_unconfirmed,v.partial_supported);
          current_full_three_layer+=debug_state.structure=="FULL";
          if(shown_towers.size()<=3||std::count(debug_tower_codes.begin(),debug_tower_codes.end(),',')<2){
            if(!debug_tower_codes.empty())debug_tower_codes+=", ";
            debug_tower_codes+="ID"+std::to_string(v.id)+":"+debug_state.code;
          }
          if(shown_towers.size()==1){
            add(task.status[0],"tower_debug_code",debug_state.code);
            add(task.status[0],"tower_debug_reference",debug_state.reference);
            add(task.status[0],"tower_debug_structure",debug_state.structure);
            add(task.status[0],"tower_debug_source",debug_state.source);
          }
          const auto team_id=std::to_string(v.id);
          const bool card_hold=t.card_hysteresis=="HELD";
          card_held_cards+=card_hold;
          card_held_max_age_ms=std::max(card_held_max_age_ms,(long long)t.card_hold_age_ms);
          add(task.status[0],"card_hysteresis_"+team_id,
            t.card_hysteresis.empty()?"NOT_AUDITED":t.card_hysteresis);
          add(task.status[0],"card_hold_age_ms_"+team_id,std::to_string(t.card_hold_age_ms));
          add(task.status[0],"card_votes_"+team_id,
            std::to_string(t.card_votes_fresh)+"/"+std::to_string(t.card_votes_missing));
          add(task.status[0],"tower_debug_code_"+team_id,debug_state.code);
          add(task.status[0],"tower_debug_structure_"+team_id,debug_state.structure);
          add(task.status[0],"tower_debug_source_"+team_id,debug_state.source);
          add(task.status[0],"tower_debug_slots_"+team_id,b121_slot_string(v.observed_slot_tracks));
          const std::string row_prefix="ID"+team_id+" "+debug_state.code+" ";
          const bool reference_only=debug_state.source=="HISTORY"||debug_state.source=="CURRENT_WITH_HISTORY";
          const auto row_suffix=card_hold?("缺帧显示保持 "+std::to_string(t.card_hold_age_ms)+"ms"):v.observed_pair_only?(v.missing_slot==0?"塔体续接·底层遮挡":v.missing_slot_state=="DEPTH_UNAVAILABLE"?"两层检出·深度缺测":v.missing_slot_state=="TOP_DETECTED_UNVERIFIED"?"塔顶候选·几何待查":"检测两层·几何待量测"):team_view.relation!="UNKNOWN"?nvwa::towerTeamLabel(team_view,true):
            short_top_hold?"两层·顶层待查·显示保持":
            nvwa::towerDebugStructure(debug_state.structure,true)+(reference_only?"·历史参考":
              debug_state.structure=="FULL"?"·方向待查":"");
          const auto row_suffix_en=card_hold?("DISPLAY HOLD / NO CURRENT EVIDENCE / "+std::to_string(t.card_hold_age_ms)+"ms"):v.observed_pair_only?(v.missing_slot==0?"CURRENT UPPER / BOTTOM OCCLUDED":v.missing_slot_state=="DEPTH_UNAVAILABLE"?"CURRENT PIXEL PAIR / DEPTH UNAVAILABLE":v.missing_slot_state=="TOP_DETECTED_UNVERIFIED"?"TOP DETECTED / GEOMETRY UNVERIFIED":"DETECTED PAIR / GEOMETRY UNVERIFIED"):team_view.relation!="UNKNOWN"?nvwa::towerTeamLabel(team_view,false):
            short_top_hold?"2 LAYERS / TOP UNVERIFIED / DISPLAY HOLD":
            nvwa::towerDebugStructure(debug_state.structure,false)+(reference_only?" / HISTORY":
              debug_state.structure=="FULL"?" / DIR UNKNOWN":"");
          add(task.status[0],"tower_debug_row_"+std::to_string(debug_tower_row),row_prefix+row_suffix);
          add(task.status[0],"tower_debug_row_en_"+std::to_string(debug_tower_row),row_prefix+row_suffix_en);
          // Structured, acquisition-local rows for the graphical sidebar.
          // Never parse the human-readable row or borrow the scene's best pose.
          const bool card_current=raw_matches==1&&raw!=tower_display_input.end()&&raw->current&&!t.held;
          const auto card_key=std::to_string(debug_tower_row);
          add(task.status[0],"tower_card_id_"+card_key,team_id);
          add(task.status[0],"tower_card_current_"+team_id,card_current?"true":"false");
          add(task.status[0],"tower_card_observed_only_"+team_id,v.observed_pair_only?"true":"false");
          add(task.status[0],"tower_card_depth_missing_"+team_id,
            v.observed_pair_only&&v.missing_slot_state=="DEPTH_UNAVAILABLE"?"true":"false");
          add(task.status[0],"tower_card_rgbd_pair_"+team_id,
            card_current&&raw->current_rgbd_pair?"true":"false");
          add(task.status[0],"tower_card_top_contact_"+team_id,
            card_current&&raw->missing_slot_state=="TOP_CONTACT_SUPPORTED"?"true":"false");
          add(task.status[0],"tower_card_top_candidate_"+team_id,
            card_current&&raw->raw_veto_sources.find("CURRENT_TOP_MODEL_PROPOSAL")!=std::string::npos?"true":"false");
          add(task.status[0],"tower_card_bottom_occluded_"+team_id,
            card_current&&v.observed_pair_only&&(v.missing_slot==0||
              raw->raw_veto_sources.find("FOREGROUND_BELOW_LOWER")!=std::string::npos)?"true":"false");
          add(task.status[0],"tower_card_measured_"+team_id,
            b121_slot_string(card_current?raw->observed_slot_tracks:v.observed_slot_tracks));
          add(task.status[0],"tower_card_reference_"+team_id,debug_state.reference);
          const auto visual_top=nvwa::towerTeamPreview(flip_target_,true,t.top_action_visual);
          add(task.status[0],"tower_card_top_visual_"+team_id,visual_top.up);
          add(task.status[0],"tower_card_top_current_"+team_id,t.top_action_current?"true":"false");
          add(task.status[0],"tower_top_action_raw_"+team_id,t.top_action_raw);
          add(task.status[0],"tower_top_action_stable_"+team_id,t.top_action_visual);
          add(task.status[0],"tower_top_action_pending_"+team_id,t.top_action_pending);
          add(task.status[0],"tower_top_action_streak_"+team_id,std::to_string(t.top_action_streak));
          add(task.status[0],"tower_base_identity_reused_"+team_id,t.base_identity_reused?"true":"false");
          ++debug_tower_row;
          add(task.status[0],"tower_team_owner_"+team_id,team_view.owner);
          add(task.status[0],"tower_team_top_up_"+team_id,team_view.up);
          add(task.status[0],"tower_team_relation_"+team_id,team_view.relation);
          add(task.status[0],"tower_team_flip_"+team_id,team_view.action);
          if(shown_towers.size()==1){
            add(task.status[0],"tower_team_self",team_view.team);
            add(task.status[0],"tower_team_owner",team_view.owner);
            add(task.status[0],"tower_team_top_up",team_view.up);
            add(task.status[0],"tower_team_relation",team_view.relation);
            add(task.status[0],"tower_team_flip",team_view.action);
            add(task.status[0],"tower_team_score_verified","false");
          }
          // Text only: distinguish the unobserved layer from a proven empty
          // slot. Never derive a current layer from a historical rectangle.
          const auto& slots=v.observed_slot_tracks;
          const bool pending_layer=short_top_hold||(!t.held&&v.current&&!v.metric_full_observed&&!v.single_slot_history&&
            v.missing_slot_state!="EMPTY_CANDIDATE"&&v.missing_slot_state!="CONFIRMED_EMPTY"&&
            v.type.find(" WRONG")==std::string::npos);
          const int unknown_layer=short_top_hold?2:!pending_layer?-1:
            slots[0]&&slots[1]&&!slots[2]?2:
            !slots[0]&&slots[1]&&slots[2]?0:
            slots[0]&&!slots[1]&&slots[2]?1:-1;
          const std::string pending_zh=short_top_hold?"顶层待查·显示保持":
            unknown_layer==2?"顶层待查":
            unknown_layer==0?"底层待查":unknown_layer==1?"中层待查":"";
          const std::string pending_en=short_top_hold?"TOP UNVERIFIED / DISPLAY HOLD":
            unknown_layer==2?"TOP UNVERIFIED":
            unknown_layer==0?"BASE UNVERIFIED":unknown_layer==1?"MIDDLE UNVERIFIED":"";
          const std::string action=v.observed_pair_only?(v.missing_slot==0?"塔体续接·底层遮挡":v.missing_slot_state=="DEPTH_UNAVAILABLE"?"两层检出·深度缺测":v.missing_slot_state=="TOP_DETECTED_UNVERIFIED"?"塔顶候选·几何待查":"检测两层·几何待量测"):!pending_zh.empty()?pending_zh:
            v.projected_unconfirmed?"缺槽外形假设·未确认":v.single_slot_history?"单层锚定·待复核":t.held?"历史复核":v.projected_history?"缺测槽位·待复核":v.remembered_full?"底层出画·待复核":
            v.partial_supported?"底层局部·待复核":current_action=="NO_ACT"?"暂无翻转建议":
            current_action=="QUARTER_TURN"?"翻转90°":current_action=="HALF_TURN"?"翻转180°":
            current_action=="KEEP"?"无需翻转":"证据不足·待复核";
          const bool team_known=team_view.relation!="UNKNOWN";
          const std::string prefix="ID"+std::to_string(v.id)+" "+debug_state.code+" ";
          const std::string historical=!short_top_hold&&(debug_state.source=="HISTORY"||debug_state.source=="CURRENT_WITH_HISTORY")?"历史参考·":"";
          const std::string top_up=team_view.up=="RED_UP"?"红上":team_view.up=="BLUE_UP"?"蓝上":"双色上";
          const std::string label=prefix+(team_known?
            (team_view.relation=="UNCLAIMED"?nvwa::towerTeamLabel(team_view,true):
              top_up+"·"+nvwa::towerTeamLabel(team_view,true)):
            historical+(pending_zh.empty()?nvwa::towerDebugStructure(debug_state.structure,true)+"·"+action:pending_zh));
          const auto ts=overlayExtent(label,label,.40);
          const cv::Point pos(std::clamp(a.x,0,std::max(0,r.base.cols-ts.width-2)),std::clamp(a.y-4,48,r.base.rows-8));
          cv::rectangle(r.base,pos+cv::Point(0,-ts.height-2),pos+cv::Point(ts.width+2,2),cv::Scalar(15,15,15),-1);
          overlayText(r.base,label,prefix+(team_known?
            nvwa::towerTeamLabel(team_view,false):nvwa::towerDebugStructure(debug_state.structure,false)+" "+(pending_en.empty()?current_action:pending_en)),pos,.40,col);
        }
        // Per-cube XYZ/axis inset removed from the debug canvas only.
        // The pose calculation, publications and diagnostics remain unchanged.
        add(task.status[0],"tower_debug_codes",debug_tower_codes);
        add(task.status[0],"b121_tracking_enabled",b121_tracking_?"true":"false");
        add(task.status[0],"b121_legacy_rigid_enabled",b121_legacy_rigid_?"true":"false");
        add(task.status[0],"b121_missing_projection_enabled",b121_tracking_&&!b121_disable_missing_projection_?"true":"false");
        add(task.status[0],"b121_attempts",std::to_string(b121_attempts));
        add(task.status[0],"b121_accepted",std::to_string(b121_accepted));
        add(task.status[0],"b121_optimizer_accepted",std::to_string(b121_optimizer_accepted));
        if(!b121_tracking_){b121_accept_reason="DISABLED";b121_accept_stage="NOT_RUN";}
        else if(!b121_attempts&&b121_budget_skips){b121_accept_reason="ADMISSION_SKIPPED";b121_accept_stage="NOT_RUN";}
        add(task.status[0],"b121_accept_reject_reason",b121_accept_reason);
        add(task.status[0],"b121_accept_stage",b121_accept_stage);
        add(task.status[0],"b121_solver_ms",cv::format("%.3f",b121_solver_ns*1e-6));
        add(task.status[0],"b121_drawn",std::to_string(b121_drawn));
        add(task.status[0],"b121_missing_drawn",std::to_string(b121_missing_drawn));
        add(task.status[0],"b121_any_drawn",std::to_string(b121_any_drawn));
        add(task.status[0],"b121_missing_checked",std::to_string(b121_missing_checked));
        add(task.status[0],"b121_missing_accepted",std::to_string(b121_missing_accepted));
        add(task.status[0],"b121_full_snapshots_saved",std::to_string(b121_full_snapshots_saved));
        add(task.status[0],"b121_full_box_debug",b121_full_box_debug_?"true":"false");
        add(task.status[0],"b121_missing_skip_reason",!b121_tracking_?"DISABLED":b121_disable_missing_projection_?"ABLATION_DISABLED":b121_missing_skip_reason.empty()?"NO_TWO_SLOT_CHAIN":b121_missing_skip_reason);
        std::string b121_frame_reason;
        size_t b121_accepted_sources_drawn=0,b121_accepted_sources_rejected=0;
        for(const auto& entry:b121_extents){
          const auto id=entry.first;const auto outcome=b121_draw_outcomes.find(id);
          const auto reason=outcome!=b121_draw_outcomes.end()?outcome->second:
            shown_towers.empty()?"NO_SHOWN_TOWER":"NO_MATCHING_SOURCE";
          if(reason=="DRAWN"||reason=="DRAWN_HISTORY_SLOT")++b121_accepted_sources_drawn;
          else ++b121_accepted_sources_rejected;
          add(task.status[0],"b121_accepted_slots_"+std::to_string(id),b121_slot_string(entry.second.slots));
          add(task.status[0],"b121_draw_source_reason_"+std::to_string(id),reason);
          b121_append_reason(b121_frame_reason,reason);
        }
        if(b121_frame_reason.empty())b121_frame_reason=!b121_tracking_?"DISABLED":b121_accepted?"UNEXPLAINED_ACCEPTED_WITHOUT_EXTENT":"NO_ACCEPTED_CANDIDATE";
        add(task.status[0],"b121_draw_reject_reason",b121_frame_reason);
        add(task.status[0],"b121_accepted_sources_drawn",std::to_string(b121_accepted_sources_drawn));
        add(task.status[0],"b121_accepted_sources_rejected",std::to_string(b121_accepted_sources_rejected));
        add(task.status[0],"b121_budget_skips",std::to_string(b121_budget_skips));
        add(task.status[0],"b121_track_ms",cv::format("%.3f",b121_elapsed_ns*1e-6));
        add(task.status[0],"tower_display_count",std::to_string(shown_towers.size()));
        add(task.status[0],"tower_display_held",std::to_string(held_towers));
        add(task.status[0],"card_held_cards",std::to_string(card_held_cards));
        add(task.status[0],"card_held_max_age_ms",std::to_string(card_held_max_age_ms));
        add(task.status[0],"tower_display_short_top_holds",std::to_string(short_top_holds));
        add(task.status[0],"tower_display_image_supported_holds",std::to_string(image_supported_holds));
        add(task.status[0],"tower_current_full_three_layer",std::to_string(current_full_three_layer));
        add(task.status[0],"tower_display_complete",std::to_string(complete_towers));
        add(task.status[0],"tower_display_three_layer",std::to_string(three_layer_towers));
        add(task.status[0],"tower_display_wrong",std::to_string(wrong_towers));
        if(shown_towers.size()==1){
          const auto& t=shown_towers.front();
          add(task.status[0],"tower_display_type",t.value.type);
          add(task.status[0],"tower_display_single_slot_history",t.value.single_slot_history?"true":"false");
          add(task.status[0],"tower_display_id",std::to_string(t.value.id));
          add(task.status[0],"tower_display_box_native",cv::format("%.3f,%.3f,%.3f,%.3f",t.value.box[0],t.value.box[1],t.value.box[2],t.value.box[3]));
          add(task.status[0],"tower_display_common_model",t.value.common_model?"true":"false");
          add(task.status[0],"tower_display_projection_reason",t.value.projection_reason);
          add(task.status[0],"tower_display_category",t.visual_category.empty()?nvwa::towerDisplayCategory(t.value.type,t.value.action,t.held,t.confirming):t.visual_category);
          add(task.status[0],"tower_display_action",t.value.action); // legacy/history diagnostic
          add(task.status[0],"tower_display_action_current",nvwa::towerCurrentAdvisory(t));
          add(task.status[0],"tower_display_current_veto",t.current_veto?"true":"false");
          add(task.status[0],"tower_display_veto_sources",t.veto_sources);
          add(task.status[0],"tower_semantic_action",t.semantic_action);
          add(task.status[0],"tower_semantic_state",t.semantic_state);
          add(task.status[0],"tower_semantic_age_ns",std::to_string(t.semantic_age_ns));
          add(task.status[0],"tower_display_rigid_box",t.value.rigid_box?"true":"false");
          add(task.status[0],"tower_display_partial_bottom",t.value.partial_supported?"true":"false");
          add(task.status[0],"tower_display_remembered_full",t.value.remembered_full?"true":"false");
          add(task.status[0],"tower_display_structure_history",nvwa::towerStructureHistory(t)?"true":"false");
          add(task.status[0],"tower_display_metric_full_current",t.value.metric_full_observed?"true":"false");
          add(task.status[0],"tower_display_projected_history",t.value.projected_history?"true":"false");
          add(task.status[0],"tower_display_projected_unconfirmed",t.value.projected_unconfirmed?"true":"false");
          add(task.status[0],"tower_display_missing_slot",std::to_string(t.value.missing_slot));
          add(task.status[0],"tower_display_missing_slot_state",t.value.missing_slot_state);
          add(task.status[0],"tower_structure_p",cv::format("%.4f,%.4f",t.structure_p[0],t.structure_p[1]));
          add(task.status[0],"tower_direction_p",cv::format("%.4f,%.4f,%.4f",t.direction_p[0],t.direction_p[1],t.direction_p[2]));
          const bool short_top_hold=t.held&&t.value.missing_slot_state=="SHORT_DISPLAY_HOLD";
          add(task.status[0],"tower_display_state",short_top_hold?"SHORT_DISPLAY_HOLD":t.held?"HISTORY":t.action_held?"ACTION_HISTORY":t.confirming?"CONFIRMING":"CURRENT");
        }
        add(task.status[0],"tower_no_cad",std::to_string(no_cad));
        add(task.status[0],"tower_no_class",std::to_string(no_class));
        add(task.status[0],"tower_not_upright",std::to_string(not_upright));
        add(task.status[0],"tower_no_gravity_reference",std::to_string(no_gravity_reference));
        add(task.status[0],"tower_axis_outside_level_gate",std::to_string(axis_outside_level_gate));
        add(task.status[0],"tower_gravity_source",gravity_source);
        add(task.status[0],"tower_provisional_layers",std::to_string(provisional_layers));
        add(task.status[0],"tower_nominal_contact_pairs",std::to_string(nominal_contact_pairs));
        add(task.status[0],"tower_contact_pairs",std::to_string(contact_pairs));
        add(task.status[0],"tower_candidates",std::to_string(towers));
        add(task.status[0],"assembly_attempts",std::to_string(assembly_attempts));
        add(task.status[0],"assembly_ambiguous",std::to_string(assembly_ambiguous));
        add(task.status[0],"assembly_short",std::to_string(assembly_short));
        add(task.status[0],"tower_layers",std::to_string(best_layers));
        add(task.status[0],"tower_inferred",best_inferred?"true":"false");
        add(task.status[0],"tower_sequence",best_sequence);
        add(task.status[0],"tower_pose_valid",best_pose.valid?"true":"false");
        add(task.status[0],"tower_pose_number",std::to_string(best_pose_number));
        add(task.status[0],"tower_pose_source_id",std::to_string(best_pose_source_id));
        add(task.status[0],"tower_pose_source",best_pose.source);
        add(task.status[0],"tower_pose_pnp_reason",best_pose.pnp_reason);
        add(task.status[0],"tower_pose_pnp_gate",best_pose_gate);
        // Counts are per geometry acquisition, not cumulative task messages.
        add(task.status[0],"tower_pose_attempts",std::to_string(pose_attempts));
        add(task.status[0],"tower_pose_valid_count",std::to_string(pose_valid_count));
        add(task.status[0],"tower_pose_fused_count",std::to_string(pose_fused_count));
        add(task.status[0],"tower_pose_budget_skips",std::to_string(pose_budget_skips));
        add(task.status[0],"tower_pose_solver_ms",cv::format("%.3f",pnp_elapsed_ns*1e-6));
        add(task.status[0],"tower_pose_pnp_method",best_pose.pnp_method);
        add(task.status[0],"tower_pose_depth_planes_raw",std::to_string(best_pose_planes));
        const auto shown_faces=tower_face_mode.update(best_pose.valid?best_pose_display_id:0,best_pose_planes,r.job->stamp_ns);
        add(task.status[0],"tower_pose_depth_planes",std::to_string(shown_faces));
        const auto displayed_pose=tower_pose_display.update(best_pose,best_pose_display_id,best_layers,r.job->stamp_ns);
        add(task.status[0],"tower_pose_bottom_track_id",std::to_string(best_pose_track));
        add(task.status[0],"tower_pose_source_identity_id",std::to_string(best_pose_source_id));
        add(task.status[0],"tower_pose_display_identity_id",std::to_string(best_pose_display_id));
        add(task.status[0],"tower_pose_pnp_weight",cv::format("%.3f",best_pose.pnp_weight));
        add(task.status[0],"tower_pose_aligned_bases",std::to_string(best_pose.valid?best_pose.aligned_base_layers:0));
        if(best_pose.valid){
          add(task.status[0],"tower_pose_display_xyz_mm",cv::format("%.0f,%.0f,%.0f",displayed_pose.bottom.x()*1000.,displayed_pose.bottom.y()*1000.,displayed_pose.bottom.z()*1000.));
          add(task.status[0],"tower_pose_display_rpy_deg",cv::format("%.1f,%.1f,%.1f",displayed_pose.roll,displayed_pose.pitch,displayed_pose.yaw));
          add(task.status[0],"tower_pose_xyz_mm",cv::format("%.0f,%.0f,%.0f",best_pose.bottom.x()*1000.,best_pose.bottom.y()*1000.,best_pose.bottom.z()*1000.));
          add(task.status[0],"tower_pose_rpy_deg",cv::format("%.1f,%.1f,%.1f",best_pose.roll,best_pose.pitch,best_pose.yaw));
          add(task.status[0],"tower_pose_pnp_rms_px",cv::format("%.1f",best_pose.pnp_rms));
        }
        add(task.status[0],"tower_visible_anchor_valid",best_visible_anchor.valid?"true":"false");
        add(task.status[0],"tower_visible_anchor_role","FALLBACK_ONLY_WHEN_BOTTOM_POSE_INVALID");
        if(best_visible_anchor.valid){
          add(task.status[0],"tower_visible_anchor_track_id",std::to_string(best_visible_anchor_track));
          add(task.status[0],"tower_visible_anchor_xyz_mm",cv::format("%.0f,%.0f,%.0f",best_visible_anchor.bottom.x()*1000.,best_visible_anchor.bottom.y()*1000.,best_visible_anchor.bottom.z()*1000.));
          add(task.status[0],"tower_visible_anchor_rpy_deg",cv::format("%.1f,%.1f,%.1f",best_visible_anchor.roll,best_visible_anchor.pitch,best_visible_anchor.yaw));
        }
        add(task.status[0],"tower_pose_ms",cv::format("%.3f",(steadyNs()-tower_pose_start)*1e-6));
        for(size_t i=1;i<task.status.size();++i)
          if(get(task.status[i],"top_candidate")=="true")++top_count;
        const auto now=r.job->stamp_ns;
        // Accumulate every independently observed top's local direction.
        // Do not let an unrelated top reset this track. Keep the original
        // global flip gate and summary semantics unchanged.
        std::vector<nvwa::FlipObservation> flip_observations(weighted.size());
        for(size_t i=0;i<weighted.size();++i){
          const auto& w=weighted[i];const auto& st=stable[i];
          if(gravity_valid&&w.observation.cls.id==2&&w.observation.mixed&&!w.observation.veto_top&&
             w.direction>=0&&get(task.status[w.row],"top_candidate")=="true")
            flip_observations[i]={st.track,w.direction,w.red_angle};
        }
        const auto local_states=local_flip_stabilizer_.update(flip_observations,now);
        // Resolve acquisition-time TF once per geometry frame, without waiting.
        Eigen::Matrix3d basis=Eigen::Matrix3d::Identity();bool base_valid=false;
        const Eigen::Vector3d optical_up=gravity_up;
        if(flip_tf_&&!flip_base_frame_.empty()&&std::any_of(flip_observations.begin(),flip_observations.end(),[](const auto& x){return x.track!=0;})){
          try{const auto tf=flip_tf_->lookupTransform(flip_base_frame_,r.job->image->header.frame_id,
             rclcpp::Time(r.job->image->header.stamp,get_clock()->get_clock_type()),rclcpp::Duration::from_seconds(0.));
            const auto& q=tf.transform.rotation;Eigen::Quaterniond rot(q.w,q.x,q.y,q.z);
            if(rot.coeffs().allFinite()&&std::abs(rot.norm()-1.)<.01){
              const Eigen::Matrix3d R=rot.normalized().toRotationMatrix();
              if((R*optical_up).dot(Eigen::Vector3d::UnitZ())>=std::cos(5.*3.141592653589793/180.)){basis=R;base_valid=true;}
            }
          }catch(const tf2::TransformException&){}
        }
        const Eigen::Vector3d plan_up=base_valid?Eigen::Vector3d(0,0,1):optical_up;
        const std::string plan_frame=base_valid?flip_base_frame_:r.job->image->header.frame_id;
        std::map<uint64_t,FlipAxisHistory> next_axes;
        std::string flip_plan_key;
        nvwa::StableFlip local;
        size_t local_ready_count=0;int local_max_frames=0;
        for(size_t i=0;i<weighted.size();++i){
          auto& row=task.status[weighted[i].row];const auto& state=local_states[i];
          add(row,"local_flip_frames",std::to_string(state.count));
          local_max_frames=std::max(local_max_frames,state.count);
          // Current positive physical identity plus direction is a local
          // observation even before the global/temporal task gate is ready.
          if(flip_observations[i].track){
            const int dir=weighted[i].direction;
            add(row,"current_local_up",dir==0?"RED_UP":dir==2?"BLUE_UP":"MIXED");
          }
          const auto& w=weighted[i];
          const uint64_t track=flip_observations[i].track;
          if(track&&w.red_axis.allFinite()&&w.red_axis.norm()>.9){
            const Eigen::Vector3d axis=basis*w.red_axis.normalized();
            FlipAxisHistory h{axis,plan_frame,1,now};
            auto it=flip_axes_.find(track);
            if(it!=flip_axes_.end()&&it->second.frame==plan_frame&&now>it->second.stamp&&now-it->second.stamp<=250000000LL&&
               axis.dot(it->second.axis)>=std::cos(10.*3.141592653589793/180.))h.hits=std::min(5,it->second.hits+1);
            next_axes.emplace(track,h);
            add(row,"flip_axis_frames",std::to_string(h.hits));
            add(row,"flip_plan_frame",plan_frame);add(row,"flip_base_valid",base_valid?"true":"false");
            add(row,"flip_red_axis",cv::format("%.3f,%.3f,%.3f",axis.x(),axis.y(),axis.z()));
            if(state.ready&&stable[i].id==2&&h.hits>=3&&(flip_target_=="RED_UP"||flip_target_=="BLUE_UP")){
              Eigen::Matrix3d axes;const Eigen::Matrix3d* axes_ptr=nullptr;
              if(w.cube&&!w.inferred&&!w.cube->inferred&&w.cube->edge<.24){axes=basis*w.cube->axes;axes_ptr=&axes;}
              const Eigen::Vector3d preferred=base_valid?(flip_preferred_y_?Eigen::Vector3d(0,1,0):Eigen::Vector3d(1,0,0)):Eigen::Vector3d(0,0,0);
              auto plan=nvwa::localTopFlip(axis,plan_up,flip_target_=="RED_UP",w.direction,axes_ptr,preferred);
              // Near a tie, retain the previous *signed* half-turn axis if
              // it remains a current valid candidate. Never reuse old geometry.
              if(plan.action=="HALF_TURN"&&!plan.options.empty()&&h.hits>1&&it!=flip_axes_.end()&&it->second.selected.norm()>.9){
                auto best=plan.options.end();
                for(auto j=plan.options.begin();j!=plan.options.end();++j)
                  if(j->alignment>=plan.options.front().alignment-.05&&
                     j->axis.dot(it->second.selected)>=std::cos(10.*3.141592653589793/180.)&&
                     (best==plan.options.end()||j->axis.dot(it->second.selected)>best->axis.dot(it->second.selected)))best=j;
                if(best!=plan.options.end()&&best!=plan.options.begin())std::rotate(plan.options.begin(),best,best+1);
              }
              if(plan.action=="HALF_TURN"&&!plan.options.empty())next_axes.at(track).selected=plan.options.front().axis;
              flip_plan_key+=std::to_string(track)+":"+plan_frame+":"+plan.action+";";
              add(row,"flip_execution_authorized","false");add(row,"flip_up_axis",cv::format("%.3f,%.3f,%.3f",plan_up.x(),plan_up.y(),plan_up.z()));
              add(row,"flip_action",plan.action);add(row,"flip_plan_reason",plan.reason);add(row,"flip_target_color",flip_target_);
              add(row,"flip_option_count",std::to_string(plan.options.size()));
              for(size_t j=0;j<plan.options.size();++j){const auto& a=plan.options[j];const auto prefix="flip_option_"+std::to_string(j)+"_";
                add(row,prefix+"axis",cv::format("%.3f,%.3f,%.3f",a.axis.x(),a.axis.y(),a.axis.z()));
                add(row,prefix+"deg",cv::format("%.1f",a.degrees));add(row,prefix+"residual_deg",cv::format("%.1f",a.residual_deg));
                if(base_valid)add(row,prefix+"upper_motion",nvwa::flipHorizontalDirection(a.upper_motion));
                add(row,prefix+"alignment",cv::format("%.3f",a.alignment));}
              if(!plan.options.empty()){
                const auto& a=plan.options.front();add(row,"flip_angle_deg",cv::format("%.1f",a.degrees));
                add(row,"flip_residual_deg",cv::format("%.2f",a.residual_deg));
                add(row,"flip_rank_basis",plan.action=="HALF_TURN"?"PREFERRED_AXIS_GEOMETRY_ONLY":"MINIMUM_COLOR_ROTATION");
                if(base_valid){
                  add(row,"flip_upper_motion",nvwa::flipHorizontalDirection(a.upper_motion));
                  add(row,"flip_axis_direction",nvwa::flipHorizontalDirection(a.axis));
                  const Eigen::Vector3d n=(flip_target_=="RED_UP"?1.:-1.)*axis;
                  add(row,"flip_target_face_direction",plan.action=="KEEP"?"UP":plan.action=="HALF_TURN"?"DOWN":nvwa::flipHorizontalDirection(n));
                  flip_plan_key+=nvwa::flipHorizontalDirection(a.upper_motion)+";";
                }
                add(row,"flip_axis",cv::format("%.2f,%.2f,%.2f",a.axis.x(),a.axis.y(),a.axis.z()));
                if(plan.action=="QUARTER_TURN"){
                  const Eigen::Vector3d n=(flip_target_=="RED_UP"?1.:-1.)*axis;
                  const double forward=base_valid?n.x():n.z(),left=base_valid?n.y():-n.x();
                  std::string side;
                  if(std::abs(forward)>=.35)side+=base_valid?(forward>0?"前":"后"):(forward>0?"远":"近");
                  if(std::abs(left)>=.35)side+=left>0?"左":"右";
                  add(row,"flip_target_side",side);
                }
              }
            }
          }
          if(!state.ready||stable[i].id!=2)continue;
          ++local_ready_count;
          const int dir=weighted[i].direction;
          add(row,"local_up",dir==0?"RED_UP":dir==2?"BLUE_UP":"MIXED");
          add(row,"local_red_angle_deg",cv::format("%.1f",state.red));
          add(row,"local_blue_angle_deg",cv::format("%.1f",state.blue));
          if(stable_tops==1&&stable[i].track==top_track)local=state;
        }
        flip_axes_.swap(next_axes);
        // A local sticky target is independent of global single-top readiness.
        // Select only a unique physical candidate with a fully valid plan,
        // or an explicitly requested track. Raw network direction is never
        // promoted to a task verdict. Keep the original global gate intact.
        std::vector<nvwa::FlipPreviewCandidate> flip_candidates;
        std::vector<nvwa::UniqueTopColorSample> unique_color_samples;
        std::vector<nvwa::TopDisplayObservation> top_display_observations;
        for(size_t i=0;i<weighted.size();++i){
          auto& row=task.status[weighted[i].row];
          if(get(row,"physical_top")!="true")continue;
          const auto action=get(row,"flip_action");
          const bool valid=stable[i].id==2&&local_states[i].ready&&nvwa::FlipPreviewTarget::valid(action);
          flip_candidates.push_back({stable[i].track,valid?action:"UNKNOWN",get(row,"flip_plan_frame")});
          const auto& w=weighted[i];
          unique_color_samples.push_back({stable[i].track,gravity_valid?w.direction:-1,w.observation.box});
          top_display_observations.push_back({unique_color_samples.back(),w.observation.depth,w.observation.edge});
          add(row,"flip_preview_action",valid?action:"UNKNOWN");
        }
        const auto requested=get_parameter("preview_flip_track_id").as_int();
        const auto rearm=get_parameter("preview_flip_rearm").as_int();
        const auto selected=flip_preview_target.update(flip_candidates,now,requested,rearm);
        // Color-only local advisory for the unique currently visible top.
        // Track ID churn must not permanently hide the observed direction.
        // Not a physical identity or a motion plan; explicit selections
        // and multiple candidates retain the stricter selected-track path.
        if(requested!=0)unique_color_samples.clear();
        if(requested!=0||display_rearm!=rearm){
          top_display_association.reset();flip_color_display.reset();display_rearm=rearm;
        }
        if(requested!=0)top_display_observations.clear();
        const auto match=top_display_association.update(top_display_observations,now,flip_color_display.hasConfirmed(now));
        if(match.reset)flip_color_display.reset();
        const auto display_color=flip_color_display.update(match.samples,now);
        add(task.status[0],"flip_display_association",match.reason);
        add(task.status[0],"flip_display_auto",requested==0?"true":"false");
        add(task.status[0],"flip_display_candidate_count",std::to_string(top_display_observations.size()));
        const std::string display_up=display_color.direction==0?"RED_UP":display_color.direction==1?"MIXED":display_color.direction==2?"BLUE_UP":"UNKNOWN";
        const std::string display_action=display_color.direction<0||(flip_target_!="RED_UP"&&flip_target_!="BLUE_UP")?"UNKNOWN":
          display_up==flip_target_?"KEEP":display_color.direction==1?"QUARTER_TURN":"HALF_TURN";
        add(task.status[0],"flip_display_state",display_color.state);
        add(task.status[0],"flip_display_action",display_action);
        add(task.status[0],"flip_display_up",display_up);
        add(task.status[0],"flip_display_target_color",flip_target_);
        add(task.status[0],"flip_display_track_id",std::to_string(display_color.track));
        add(task.status[0],"flip_display_age_ns",std::to_string(display_color.age_ns));
        add(task.status[0],"flip_display_votes",std::to_string(display_color.count));
        flip_plan_key+="DISPLAY:"+display_color.state+":"+display_action+":"+match.reason+";";
        const auto color=unique_top_color.update(unique_color_samples,now);
        const auto color_up=color.direction==0?"RED_UP":color.direction==1?"MIXED":color.direction==2?"BLUE_UP":"UNKNOWN";
        const std::string color_action=!color.ready||(flip_target_!="RED_UP"&&flip_target_!="BLUE_UP")?"UNKNOWN":
          color_up==flip_target_?"KEEP":color.direction==1?"QUARTER_TURN":"HALF_TURN";
        add(task.status[0],"flip_visible_track_id",std::to_string(color.track));
        add(task.status[0],"flip_visible_up",color_up);
        add(task.status[0],"flip_visible_frames",std::to_string(color.count));
        add(task.status[0],"flip_visible_action",color_action);
        add(task.status[0],"flip_visible_target_color",flip_target_);
        flip_plan_key+="VISIBLE:"+std::to_string(color.track)+":"+color_up+":"+color_action+";";
        add(task.status[0],"flip_preview_track_id",std::to_string(selected.track));
        add(task.status[0],"flip_preview_state",selected.state);
        add(task.status[0],"flip_preview_action",selected.action);
        add(task.status[0],"flip_preview_frames",std::to_string(selected.count));
        add(task.status[0],"flip_preview_physical_count",std::to_string(flip_candidates.size()));
        flip_plan_key+="SELECT:"+std::to_string(selected.track)+":"+selected.state+":"+selected.action+";";
        for(size_t i=0;i<weighted.size();++i){
          auto& row=task.status[weighted[i].row];
          if(selected.track&&stable[i].track==selected.track&&get(row,"physical_top")=="true")
            add(row,"flip_preview_selected","true");
        }
        add(task.status[0],"local_flip_ready_count",std::to_string(local_ready_count));
        add(task.status[0],"local_flip_max_frames",std::to_string(local_max_frames));
        add(task.status[0],"physical_top_count",std::to_string(std::count_if(weighted.begin(),weighted.end(),
          [](const auto& w){return w.observation.cls.id==2&&w.observation.mixed&&!w.observation.veto_top;})));
        const auto flip=flip_stabilizer_.update(top_count==1&&unresolved==0&&stable_tops==1?top_track:0,
          top_direction,top_angle,now);
        if(flip.ready&&top_row>0){
          auto& row=task.status[top_row];
          set(row,"up",top_direction==0?"RED_UP":top_direction==2?"BLUE_UP":"MIXED");
          set(row,"red_angle_deg",cv::format("%.1f",flip.red));
          set(row,"blue_angle_deg",cv::format("%.1f",flip.blue));
          set(row,"orientation_reason","LOCAL_WEIGHTED_STABLE");
        }
        add(task.status[0],"weighted_stable",std::to_string(verified));
        add(task.status[0],"flip_ready",flip.ready?"true":"false");
        add(task.status[0],"flip_frames",std::to_string(flip.count));
        add(task.status[0],"local_flip_ready",local.ready?"true":"false");
        const int flip_state=flip.ready?top_direction:-1;
        const int local_flip_state=local.ready?top_direction:-1;
        add(task.status[0],"rgbd_recovered_processed",std::to_string(recovered_processed));
        add(task.status[0],"paired_instances",std::to_string(paired));
        add(task.status[0],"seg_only",std::to_string(seg_only));
        add(task.status[0],"pose_only",std::to_string(pose_only));
        add(task.status[0],"unresolved_top",std::to_string(unresolved));
        // Legacy counters describe TOP hypotheses excluded, NOT failed BASE CADs.
        add(task.status[0],"size_rejected_pose",std::to_string(size_rejected_pose));
        add(task.status[0],"size_audit_pose_explained_by_base",std::to_string(top_pose_explained_count));
        add(task.status[0],"size_audit_pose_associated_top_veto",std::to_string(top_pose_associated_veto_count));
        add(task.status[0],"size_rejected_seg",std::to_string(std::count_if(
          task.status.begin()+1,task.status.end(),[](const Status& s){
            return std::any_of(s.values.begin(),s.values.end(),[](const auto& v){
              return v.key=="top_rejected"&&v.value=="true";
            });
          })));
        cv::rectangle(r.base,cv::Point(0,0),cv::Point(r.base.cols-1,18),cv::Scalar(15,15,15),-1);
        overlayText(r.base,"深度几何 | 塔顶否决 "+std::to_string(size_rejected_pose)+" | 未决 "+std::to_string(unresolved),
          "GEOMETRY | top reject "+std::to_string(size_rejected_pose)+" | unresolved "+std::to_string(unresolved),{5,13},.36,{255,255,255});
        if(!verified_upper.empty()){
          size_t supported=0,partial_count=0,inferred_count=0;
          const auto drawn=drawVerifiedUpper(r,weighted,inferred_only,task,verified_upper,supported,partial_count,inferred_count);
          add(task.status[0],"b56_upper_partial_count",std::to_string(partial_count));
          add(task.status[0],"b56_upper_inferred_count",std::to_string(inferred_count));
          add(task.status[0],"b56_upper_verified_count",std::to_string(drawn));
          add(task.status[0],"b56_upper_verified_pose_count",std::to_string(supported));
          add(task.status[0],"b56_upper_unverified_pose_count",std::to_string(r.job->pose_boxes.size()-supported));
        }
        const double ms=double(steadyNs()-begin)*1e-6;
        depth_preview_ms_=ms;
        if(r.job->rgbd.calibration_epoch!=calibration_epoch_->load()){reset_consensus();++geometry_calibration_changed_;continue;}
        if(!fresh(r.job->stamp_ns)){reset_consensus(false);++geometry_expired_;continue;}
        cv::rectangle(r.base,cv::Point(0,19),cv::Point(r.base.cols-1,35),cv::Scalar(15,15,15),-1);
        std::string zh_detail=detail;
        if(detail=="D NO_SYNC")zh_detail="缺同步深度";else if(detail=="D NO_INFO_SYNC")zh_detail="缺同步标定";
        else if(detail=="D PAIR_SKEW")zh_detail="时间冲突";else if(detail=="D GRID_INVALID")zh_detail="深度网格异常";
        else if(detail=="D CALIB_INVALID")zh_detail="相机标定异常";
        overlayText(r.base,zh_detail+cv::format(" %.1fms",ms),detail+cv::format(" %.1fms",ms),{5,31},.36,{255,255,255});
        std::shared_ptr<const std::vector<uint8_t>> task_bytes;
        if(render_enabled_&&preview_shm_){
          try{
            rclcpp::Serialization<Array> serializer;
            rclcpp::SerializedMessage msg;serializer.serialize_message(&task,&msg);
            const auto& data=msg.get_rcl_serialized_message();
            if(data.buffer_length<=nvwa_trt::PreviewShm::task_capacity)
              task_bytes=std::make_shared<const std::vector<uint8_t>>(data.buffer,data.buffer+data.buffer_length);
          }catch(const std::exception& e){
            RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"B54 preview task serialization: %s",e.what());
          }
        }
        {
          std::lock_guard<std::mutex> lock(geometry_mutex_);
          if(geometry_stop_)return;
          if(render_enabled_)geometry_snapshot_=GeometrySnapshot{std::move(r.base),r.job->stamp_ns,r.job->sequence,r.job->rgbd.calibration_epoch,std::move(task_bytes),std::move(verified_upper)};
        }
        ++geometry_completed_;
        // Wake the single mailbox writer after releasing geometry_mutex_.
        if(render_enabled_&&preview_shm_){
          {std::lock_guard<std::mutex> lock(mutex_);if(!stopping_)geometry_refresh_pending_=true;}
          render_cv_.notify_one();
        }
        // Opt-in bounded raw evidence capture, AFTER the published snapshot.
        // Store exact native message bytes + strides + calibration and raw masks.
        // No image codec, new ROS subscription or perception runtime.
        std::error_code trigger_error;
        const bool manual=events&&r.job->rgbd.depth&&r.job->rgbd.info&&recorder.count()<48&&std::filesystem::is_regular_file(trigger_file,trigger_error)&&
          std::filesystem::remove(trigger_file,trigger_error);
        const int64_t capture_now=steadyNs();
        if((capture_frame||recorder.wants())&&r.job->rgbd.depth&&r.job->rgbd.info){
          // request owns pre-recovery masks. r.job is the mutable geometry copy.
          // Pin the acquisition actually used by geometry, not dispatch depth.
          const int target_index=r.job->far_target.parent;
          auto save=[this,request,rgbd=r.job->rgbd,gravity_valid,gravity_up,ms,capture_dir,target_index,manual,
                     rows=task.status](){
            try{
              const auto& capture_masks=request->seg_frame.instances;
              const size_t saved_count=std::min<size_t>(capture_masks.size(),
                std::max({12,target_index+1,request->pair_search.lower+1,request->pair_search.upper+1,
                  request->second_pair_search.lower+1,request->second_pair_search.upper+1,
                  request->third_pair_search.lower+1,request->third_pair_search.upper+1}));
              const auto path=std::filesystem::path(capture_dir)/("frame_"+std::to_string(request->sequence));
              std::filesystem::create_directories(path);
              const auto bytes_out=[&](const std::string& name,const auto& bytes){
                std::ofstream f(path/name,std::ios::binary|std::ios::trunc);
                f.exceptions(std::ios::badbit|std::ios::failbit);
                if(!bytes.empty())f.write(reinterpret_cast<const char*>(bytes.data()),std::streamsize(bytes.size()));
              };
              const auto& d=*rgbd.depth;const auto& ci=*rgbd.info;
              const auto& im=*request->image;
              bytes_out("rgb.bin",im.data);bytes_out("depth.bin",d.data);
              std::ofstream meta(path/"meta.txt");
              meta.exceptions(std::ios::badbit|std::ios::failbit);
              meta<<std::setprecision(17);
              meta<<"sequence "<<request->sequence<<"\nstamp_ns "<<request->stamp_ns<<"\n";
              const auto image_meta=[&](const char* name,const auto& msg){
                meta<<name<<" "<<msg.width<<" "<<msg.height<<" "<<msg.step<<" "<<std::quoted(msg.encoding)<<" "
                  <<int(msg.is_bigendian)<<" "<<msg.header.stamp.sec<<" "<<msg.header.stamp.nanosec<<" "<<std::quoted(msg.header.frame_id)<<"\n";
              };
              image_meta("rgb",im);image_meta("depth",d);
              meta<<"calibration "<<ci.width<<" "<<ci.height<<" "<<ci.header.stamp.sec<<" "<<ci.header.stamp.nanosec<<" "<<std::quoted(ci.header.frame_id)<<" "<<std::quoted(ci.distortion_model)<<"\n";
              meta<<"K";for(double x:ci.k)meta<<" "<<x;meta<<"\nD";for(double x:ci.d)meta<<" "<<x;meta<<"\n";
              meta<<"R";for(double x:ci.r)meta<<" "<<x;meta<<"\nP";for(double x:ci.p)meta<<" "<<x;meta<<"\n";
              meta<<"gravity "<<gravity_valid<<" "<<gravity_up.x()<<" "<<gravity_up.y()<<" "<<gravity_up.z()<<"\n";
              meta<<"geometry_ms "<<ms<<"\nraw_seg_count "<<capture_masks.size()<<"\nsaved_seg_count "<<saved_count<<"\n";
              for(size_t i=0;i<saved_count;++i){
                const auto& inst=capture_masks[i];const auto& b=inst.box;
                meta<<"mask "<<i<<" "<<b.class_id<<" "<<b.score<<" "<<b.x1<<" "<<b.y1<<" "<<b.x2<<" "<<b.y2<<" "<<inst.mask.size()<<"\n";
                bytes_out("mask_"+std::to_string(i)+".bin",inst.mask);
              }
              if(request->targeted()){
                meta<<"b131_parent "<<target_index<<"\nb131_manual "<<manual<<"\n";
                if(request->local_layers)for(int k=0;k<2;++k){
                  const auto& local=request->local_layers->at(k);
                  bytes_out("child_"+std::to_string(k)+".bin",local.mask);
                  meta<<"child "<<k<<" "<<local.box.class_id<<" "<<local.box.score<<" "
                      <<local.box.x1<<" "<<local.box.y1<<" "<<local.box.x2<<" "<<local.box.y2<<"\n";
                }
                if(request->local_novel)for(int k=0;k<2;++k){
                  const auto& local=request->local_novel->at(k);
                  if(local.mask.empty())continue;
                  bytes_out("novel_"+std::to_string(k)+".bin",local.mask);
                  meta<<"novel "<<k<<" "<<local.box.class_id<<" "<<local.box.score<<" "
                      <<local.box.x1<<" "<<local.box.y1<<" "<<local.box.x2<<" "<<local.box.y2<<"\n";
                }
                std::ofstream poses(path/"poses.txt");
                poses.exceptions(std::ios::badbit|std::ios::failbit);
                const auto dump=[&](const char* source,const auto& boxes){
                  for(const auto& b:boxes){
                    poses<<source<<" "<<b.class_id<<" "<<b.score<<" "<<b.x1<<" "<<b.y1<<" "<<b.x2<<" "<<b.y2;
                    for(const auto& p:b.keypoints)poses<<" "<<p.x<<" "<<p.y<<" "<<p.confidence;
                    poses<<"\n";
                  }
                };
                dump("global",request->pose_boxes);dump("crop",request->zoom_pose);
                for(int k=0;k<2;++k)if(request->seg_roi[k])
                  dump(k?"seg_roi_upper":"seg_roi_lower",std::array<nvwa::PoseBox,1>{{*request->seg_roi[k]}});
                for(int k=0;k<2;++k)if(request->second_pair_roi[k])
                  dump(k?"seg_roi_second_upper":"seg_roi_second_lower",
                    std::array<nvwa::PoseBox,1>{{*request->second_pair_roi[k]}});
                for(int k=0;k<2;++k)if(request->third_pair_roi[k])
                  dump(k?"seg_roi_third_upper":"seg_roi_third_lower",
                    std::array<nvwa::PoseBox,1>{{*request->third_pair_roi[k]}});
                poses.close();
              }
              std::ofstream decisions(path/"decisions.txt");
              decisions.exceptions(std::ios::badbit|std::ios::failbit);
              for(const auto& row:rows){
                decisions<<"ROW "<<std::quoted(row.name)<<" "<<std::quoted(row.message)<<"\n";
                for(const auto& v:row.values)decisions<<std::quoted(v.key)<<" "<<std::quoted(v.value)<<"\n";
              }
              meta.close();decisions.close();
              std::ofstream done(path/"COMPLETE");done.exceptions(std::ios::badbit|std::ios::failbit);done<<"1\n";done.close();
            }catch(const std::exception& ex){
              RCLCPP_WARN(get_logger(),"RGB-D evidence capture failed: %s",ex.what());
            }
          };
          if(events)recorder.offer(capture_now,target_index>=0||request->pair_search.valid()||r.job->single_attempts>0||std::any_of(
            task.status[0].values.begin(),task.status[0].values.end(),[](const auto& v){return v.key=="b131_scan_drawn"&&v.value!="0";}),manual,std::move(save),
            bool(request->local_layers));
          else{++capture_count;save();}
        }
        // Border sampling is after the published snapshot and all task decisions.
        if(jitter_audit_enabled_){
          auditSizeBorders(*r.job,task,border_requests);
          auditFaceGrids(task,border_requests,r.job->sequence);
        }
        // Opt-in per-completed-acquisition audit, separate from the ordinary
        // throttled task topic. Nothing here changes certification.
        if(jitter_pub_){
          Array audit;audit.header=task.header;
          Status frame;frame.name="b54/jitter/frame";
          add(frame,"sequence",std::to_string(r.job->sequence));
          add(frame,"epoch",std::to_string(r.job->rgbd.calibration_epoch));
          add(frame,"reference_epoch",std::to_string(reference.epoch));
          add(frame,"assembly_attempts",std::to_string(assembly_attempts));
          add(frame,"assembly_ambiguous",std::to_string(assembly_ambiguous));
          add(frame,"assembly_short",std::to_string(assembly_short));
          add(frame,"towers",std::to_string(towers));
          add(frame,"display_kalman_enabled",display_kf?"true":"false");
          add(frame,"tower_display_held",std::to_string(held_towers));
          add(frame,"tower_display_count",std::to_string(shown_towers.size()));
          add(frame,"pose_ok",r.job->pose_ok?"true":"false");
          add(frame,"seg_ok",r.job->seg_ok?"true":"false");
          add(frame,"seg_count_after_recovery",std::to_string(r.job->seg_frame.instances.size()));
          add(frame,"geometry_ms",std::to_string(ms));
          add(frame,"display_resets",std::to_string(display_reset_count));
          add(frame,"cert_resets",std::to_string(cert_reset_count));
          audit.status.push_back(std::move(frame));
          // Full per-acquisition decisions, including rejected candidates,
          // not just the successful pose/color subset below.
          for(const auto& row:task.status) audit.status.push_back(row);
          for(size_t i=0;i<r.job->pose_boxes.size();++i){
            const auto& p=r.job->pose_boxes[i];Status row;row.name="b54/debug/raw_pose";
            add(row,"index",std::to_string(i));add(row,"class",std::to_string(p.class_id));
            add(row,"score",std::to_string(p.score));
            add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",p.x1,p.y1,p.x2,p.y2));
            audit.status.push_back(std::move(row));
          }
          for(const auto& t:shown_towers){
            Status row;row.name="b54/debug/rendered_tower";const auto& v=t.value;
            add(row,"id",std::to_string(v.id));add(row,"type",v.type);add(row,"action",v.action);
            add(row,"category",t.visual_category);add(row,"current_veto",t.current_veto?"true":"false");
            add(row,"remembered_full",v.remembered_full?"true":"false");
            add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",v.box[0],v.box[1],v.box[2],v.box[3]));
            audit.status.push_back(std::move(row));
          }
          for(size_t i=0;i<weighted.size();++i){
            const auto& w=weighted[i];
            if(!stable[i].track||w.pose_index<0||size_t(w.pose_index)>=r.job->pose_boxes.size()||
               !r.job->pose_ok)continue;
            const auto pi=size_t(w.pose_index);
            Status row;row.name="b54/jitter/pose";
            add(row,"track",std::to_string(stable[i].track));
            add(row,"class",std::to_string(r.job->pose_boxes[pi].class_id));
            for(size_t j=0;j<8;++j){
              const auto& p=r.job->pose_boxes[pi].keypoints[j];
              const auto& f=lower_pose[pi].sample.points[j];
              if(!f.valid||p.confidence<.5f)continue;
              add(row,"raw_"+std::to_string(j),cv::format("%.3f,%.3f",p.x,p.y));
              add(row,"filtered_"+std::to_string(j),cv::format("%.3f,%.3f",f.x,f.y));
            }
            audit.status.push_back(std::move(row));
          }
          for(const auto& w:weighted){
            const auto& source=task.status[w.row];
            if(get(source,"top_candidate")!="true"&&get(source,"metric_front_top")!="true")continue;
            Status color;color.name="b54/jitter/color";
            for(const char* key:{"track_id","orientation_state","orientation_reason","rectified_face_diagnostics",
                "rectified_candidates","rectified_axis_margin","rectified_split_score","rectified_split_margin",
                "grazing_faces","top_missing_evidence","pure_red_front","pure_blue_front","metric_front_top","ordered_pose_alignment",
                "ordered_pose_rms_px","ordered_pose_to_cad","ordered_pnp_refined"}){
              const auto v=get(source,key);if(!v.empty())add(color,key,v);
            }
            audit.status.push_back(std::move(color));
          }
          for(const auto& row:task.status)if(row.name.rfind("b54/tower_pose/",0)==0){
            Status tower;tower.name="b54/jitter/tower";
            for(const char* key:{"bottom_track_id","layers","audit_tower_center_m","structure_inferred","valid","xyz_m","tower_display_type","tower_display_action","tower_display_track","missing_bottom_depth_clear"}){
              const auto v=get(row,key);if(!v.empty())add(tower,key,v);
            }
            audit.status.push_back(std::move(tower));
          }
          jitter_pub_->publish(audit);
          // Trace all current candidates, including failures and items with
          // no confirmed track. Keep the legacy compact jitter topic intact.
          if(trace_pub_){
            Array trace=task;
            if(request->debug_far){
              const auto matches=[&](const char* source,const auto& logs,const auto& masks){
                for(size_t i=0;i<logs.size()&&i<masks.size();++i){
                  const auto& a=logs[i];const auto& b=masks[i].box;
                  Status m;m.name="b131/association";m.message=a.reason;
                  add(m,"source",source);add(m,"index",std::to_string(i));
                  add(m,"class",std::to_string(b.class_id));add(m,"score",std::to_string(b.score));
                  add(m,"box",cv::format("%.2f,%.2f,%.2f,%.2f",b.x1,b.y1,b.x2,b.y2));
                  add(m,"pose",std::to_string(a.pose));add(m,"matched",std::to_string(a.matched));
                  add(m,"iou",std::to_string(a.iou));add(m,"coverage",std::to_string(a.coverage));
                  add(m,"match_score",std::to_string(a.score));
                  add(m,"seg_gap",std::to_string(a.seg_gap));add(m,"pose_gap",std::to_string(a.pose_gap));
                  trace.status.push_back(std::move(m));
                }
              };
              matches("raw",request->raw_matches,request->seg_frame.instances);
              matches("crop",request->crop_matches,request->zoom_seg);
            }
            Status meta;meta.name="b54/trace/geometry";
            add(meta,"sequence",std::to_string(r.job->sequence));
            add(meta,"monotonic_ns",std::to_string(steadyNs()));
            add(meta,"geometry_ms",cv::format("%.3f",ms));
            add(meta,"detail",detail);
            if(request->debug_far){
              add(meta,"geometry_age_ms",std::to_string((this->now().nanoseconds()-request->stamp_ns)*1e-6));
              add(meta,"depth_delta_ns",std::to_string(r.job->rgbd.depth_delta));
              add(meta,"info_delta_ns",std::to_string(r.job->rgbd.info_delta));
              add(meta,"geometry_skipped",std::to_string(geometry_skipped_.load()));
              add(meta,"geometry_expired",std::to_string(geometry_expired_.load()));
              add(meta,"geometry_errors",std::to_string(geometry_errors_.load()));
            }
            add(meta,"pose_ok",r.job->pose_ok?"true":"false");
            add(meta,"seg_ok",r.job->seg_ok?"true":"false");
            add(meta,"pose_count",std::to_string(r.job->pose_boxes.size()));
            add(meta,"seg_count",std::to_string(r.job->seg_frame.instances.size()));
            add(meta,"width",std::to_string(im.width));add(meta,"height",std::to_string(im.height));
            trace.status.push_back(std::move(meta));
            // Authoritative per-index ledger, including merged/duplicate
            // rows not represented by b53/instance. No shadow dependency.
            for(size_t i=0;i<b123_sampling.size();++i){
              Status row;row.name="b54/trace/geometry_audit";
              add(row,"sequence",std::to_string(r.job->sequence));
              add(row,"index",std::to_string(i));
              add(row,"seg_class",std::to_string(r.job->seg_frame.instances[i].box.class_id));
              addGeometryAuditFields(row,b123_sampling[i]);
              trace.status.push_back(std::move(row));
            }
            for(size_t i=0;i<r.job->pose_boxes.size();++i){
              const auto& p=r.job->pose_boxes[i];Status row;row.name="b54/trace/geometry_pose_input";
              add(row,"index",std::to_string(i));add(row,"class",std::to_string(p.class_id));add(row,"score",std::to_string(p.score));
              add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",p.x1,p.y1,p.x2,p.y2));
              add(row,"merged",i<r.merged_pose.size()&&r.merged_pose[i]?"true":"false");
              for(size_t k=0;k<p.keypoints.size();++k){const auto& q=p.keypoints[k];
                add(row,"kp"+std::to_string(k),cv::format("%.2f,%.2f,%.3f",q.x,q.y,q.confidence));}
              trace.status.push_back(std::move(row));
            }
            for(size_t i=0;i<r.job->seg_frame.instances.size();++i){
              const auto& p=r.job->seg_frame.instances[i].box;Status row;row.name="b54/trace/geometry_seg_input";
              add(row,"index",std::to_string(i));add(row,"class",std::to_string(p.class_id));add(row,"score",std::to_string(p.score));
              add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",p.x1,p.y1,p.x2,p.y2));
              add(row,"merged",i<r.merged_seg.size()&&r.merged_seg[i]?"true":"false");
              trace.status.push_back(std::move(row));
            }
            for(size_t i=0;i<weighted.size();++i){
              const auto& w=weighted[i];Status row;row.name="b54/trace/material";
              add(row,"index",std::to_string(i));add(row,"evidence_row",std::to_string(w.row));
              add(row,"track",std::to_string(stable[i].track));
              add(row,"stable_class",std::to_string(stable[i].id));
              add(row,"rigid_id",std::to_string(w.rigid_display_id));
              add(row,"pose_rejected",w.rigid_display_rejected?"true":"false");
              add(row,"pose_index",std::to_string(w.pose_index));add(row,"seg_index",std::to_string(w.seg_index));
              add(row,"metric_top",w.metric_top?"true":"false");
              add(row,"direction",std::to_string(w.direction));
              add(row,"inferred",w.inferred?"true":"false");
              const auto cubeRow=[&](const char* prefix,const auto& cube){
                if(!cube)return;
                const std::string k(prefix);
                add(row,k+"_center",cv::format("%.6f,%.6f,%.6f",cube->center.x(),cube->center.y(),cube->center.z()));
                std::string axes;for(int a=0;a<3;++a)for(int b=0;b<3;++b){
                  if(!axes.empty())axes+=",";axes+=cv::format("%.6f",cube->axes(a,b));
                }
                add(row,k+"_axes",axes);add(row,k+"_edge",std::to_string(cube->edge));
                add(row,k+"_coverage",std::to_string(cube->coverage));
              };
              cubeRow("raw",w.cube);cubeRow("shown",w.shown_cube);
              add(row,"cad_box",cv::format("%.2f,%.2f,%.2f,%.2f",w.cad_display_box[0],w.cad_display_box[1],w.cad_display_box[2],w.cad_display_box[3]));
              trace.status.push_back(std::move(row));
            }
            for(const auto& s:tower_display_input){
              Status row;row.name="b54/trace/tower_input";
              add(row,"id",std::to_string(s.id));add(row,"type",s.type);add(row,"action",s.action);
              add(row,"metric_full",s.metric_full_observed?"true":"false");
               add(row,"missing_slot",std::to_string(s.missing_slot));
               add(row,"missing_slot_state",s.missing_slot_state);
               add(row,"missing_extent_valid",s.missing_extent_valid?"true":"false");
               add(row,"common_model",s.common_model?"true":"false");
               add(row,"missing_depth_support",s.missing_depth_support?"true":"false");
              add(row,"anchor_valid",s.anchor_valid?"true":"false");
              add(row,"observed_slot_tracks",std::to_string(s.observed_slot_tracks[0])+","+std::to_string(s.observed_slot_tracks[1])+","+std::to_string(s.observed_slot_tracks[2]));
              add(row,"raw_veto_sources",s.raw_veto_sources);
              add(row,"measured_top_action",s.measured_top_action);
              add(row,"anchor",cv::format("%.6f,%.6f,%.6f",s.anchor[0],s.anchor[1],s.anchor[2]));
              add(row,"partial_supported",s.partial_supported?"true":"false");
              add(row,"bottom_out_of_frame",s.bottom_out_of_frame?"true":"false");
              add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",s.box[0],s.box[1],s.box[2],s.box[3]));
              trace.status.push_back(std::move(row));
            }
            for(const auto& t:shown_towers){
              const auto& s=t.value;Status row;row.name="b54/trace/tower_drawn";
              add(row,"id",std::to_string(s.id));add(row,"type",s.type);add(row,"action",s.action);
              add(row,"category",t.visual_category);add(row,"veto",t.current_veto?"true":"false");
               add(row,"current_source_id",std::to_string(t.current_source_id));
              add(row,"identity_recovery",t.identity_recovery);
               add(row,"observed_slot_tracks",b121_slot_string(s.observed_slot_tracks));
               add(row,"held",t.held?"true":"false");
              add(row,"veto_sources",t.veto_sources);add(row,"semantic_action",t.semantic_action);
              add(row,"semantic_state",t.semantic_state);add(row,"semantic_age_ns",std::to_string(t.semantic_age_ns));
              add(row,"remembered",s.remembered_full?"true":"false");
              add(row,"structure_history",nvwa::towerStructureHistory(t)?"true":"false");
               add(row,"projected_history",s.projected_history?"true":"false");
              add(row,"projected_unconfirmed",s.projected_unconfirmed?"true":"false");
               add(row,"single_slot_history",s.single_slot_history?"true":"false");
               add(row,"common_model",s.common_model?"true":"false");
               // Display-state hysteresis evidence: a HELD row carries no
               // current measurement and must never be read as one.
               add(row,"card_hysteresis",t.card_hysteresis.empty()?"NOT_AUDITED":t.card_hysteresis);
               add(row,"card_hold_age_ms",std::to_string(t.card_hold_age_ms));
               add(row,"card_votes",std::to_string(t.card_votes_fresh)+"/"+std::to_string(t.card_votes_missing));
               add(row,"projection_reason",s.projection_reason);
               add(row,"missing_slot",std::to_string(s.missing_slot));
               add(row,"missing_slot_state",s.missing_slot_state);
              add(row,"metric_full_current",s.metric_full_observed?"true":"false");
              add(row,"observed_pair_only",s.observed_pair_only?"true":"false");
              add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",s.box[0],s.box[1],s.box[2],s.box[3]));
              add(row,"structure_p",cv::format("%.6f,%.6f",t.structure_p[0],t.structure_p[1]));
              add(row,"direction_p",cv::format("%.6f,%.6f,%.6f",t.direction_p[0],t.direction_p[1],t.direction_p[2]));
              trace.status.push_back(std::move(row));
            }
            trace_pub_->publish(trace);
          }
        }
        if((reference.changed||steadyNs()>=next_task_ns_||flip_state!=last_published_flip_||
            local_flip_state!=last_published_local_flip_||flip_plan_key!=last_flip_plan_key_)&&fresh(r.job->stamp_ns)&&
            r.job->rgbd.calibration_epoch==calibration_epoch_->load()){
          next_task_ns_=steadyNs()+100000000LL;
          last_published_flip_=flip_state;
          last_published_local_flip_=local_flip_state;
          last_flip_plan_key_=std::move(flip_plan_key);
          task_pub_->publish(task);
        }
        // Production task, render snapshot and existing logs are complete.
        // No PnP result can reach any production object or filter.
        if(b123_shadow_)try{enqueueB123Shadow(r.job,std::move(b123_legacy),std::move(b123_sampling));}
        catch(const std::exception& e){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"B123 enqueue: %s",e.what());}
        // Export the EXACT completed geometry panel after task/trace decisions.
        // No async render snapshot, no re-drawing, no live-mode traffic.
        if(replay_geometry_pub_){
          try{
            if(r.base.empty()||r.base.type()!=CV_8UC3)throw std::runtime_error("Missing replay geometry panel");
            auto image=std::make_unique<Image>();
            image->header=im.header;image->width=r.base.cols;image->height=r.base.rows;
            image->encoding="bgr8";image->is_bigendian=false;image->step=image->width*3;
            image->data.resize(size_t(image->step)*image->height);
            for(int y=0;y<r.base.rows;++y)
              std::memcpy(image->data.data()+size_t(y)*image->step,r.base.ptr(y),image->step);
            replay_geometry_pub_->publish(std::move(image));
          }catch(const std::exception& e){
            // Controller will fail its exact image ACK rather than fabricate a frame.
            RCLCPP_ERROR(get_logger(),"Replay geometry image: %s",e.what());
          }
        }
      }catch(const std::exception& e){
        reset_consensus();++geometry_errors_;
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Depth preview: %s",e.what());
      }
    }
  }
  void renderLoop() {
    // Existing lower-pane footer: stage throughput is a one-second measured rate,
    // not 1000 / last processing time. No additional worker or image copy.
    const auto drawRates=[this](cv::Mat& panel){
      const auto rates=cv::format("RGB %.1f | PAIR %.1f | RENDER %.1f FPS | GEO %.1fms",
        camera_fps_.load(),paired_fps_.load(),render_fps_.load(),depth_preview_ms_.load());
      overlayText(panel,rates,rates,{5,std::max(12,panel.rows-7)},.38,{255,255,255});
    };
    cv::Mat cached_upper;
    const bool verified_upper=verifiedUpperPreview();
    Image::ConstSharedPtr cached_image;
    uint64_t cached_sequence=0,cached_epoch=0,last_lower_sequence=0;
    int64_t cached_stamp=0;
    std::string display_frame;uint64_t display_epoch=0;uint32_t display_width=0,display_height=0;
    for(;;) {
      std::shared_ptr<Job> job;
      {
        std::unique_lock<std::mutex> lock(mutex_);
        render_cv_.wait(lock,[this]{return stopping_||render_pending_||geometry_refresh_pending_;});
        if(stopping_)return;
        job=std::move(render_pending_);
        geometry_refresh_pending_=false;
      }
      try {
        if(!job){
          // Geometry completion alone can refresh the lower pane. Keep one
          // SHM writer; do not rerun inference or the upper display filter.
          if(!preview_shm_||cached_upper.empty()||!cached_image||
             cached_epoch!=calibration_epoch_->load()||!fresh(cached_stamp))continue;
          GeometrySnapshot snap;
          {std::lock_guard<std::mutex> lock(geometry_mutex_);if(geometry_snapshot_)snap=*geometry_snapshot_;}
          if(snap.sequence<=last_lower_sequence||snap.calibration_epoch!=cached_epoch||
             !snap.stamp||!fresh(snap.stamp)||snap.image.empty()||snap.image.size()!=cached_upper.size())continue;
          const auto age_ns=now().nanoseconds()-snap.stamp;
          cv::Mat panel=snap.image.clone();
          const int w=panel.cols,h=panel.rows;
          cv::rectangle(panel,cv::Point(0,std::max(0,h-40)),cv::Point(w-1,h-1),cv::Scalar(15,15,15),-1);
          const auto banner=cv::format("DEPTH %.1f FPS seq=%llu age=%.0fms",geometry_fps_.load(),
            static_cast<unsigned long long>(snap.sequence),double(age_ns)*1e-6);
          const auto zh=cv::format("深度 %.1f FPS 序号=%llu 帧龄=%.0fms",geometry_fps_.load(),
            static_cast<unsigned long long>(snap.sequence),double(age_ns)*1e-6);
          overlayText(panel,zh,banner,{5,std::max(12,h-27)},.38,{255,255,255});
          drawRates(panel);
          if(verified_upper&&(snap.verified_upper.empty()||snap.verified_upper.size()!=panel.size()))continue;
          cv::Mat combined;cv::vconcat(verified_upper?snap.verified_upper:cached_upper,panel,combined);
          if(!combined.isContinuous())combined=combined.clone();
          if(!fresh(snap.stamp)||snap.calibration_epoch!=calibration_epoch_->load())continue;
          if(!preview_shm_->write(combined.data,combined.cols,combined.rows,combined.cols*3,snap.stamp,
             snap.task_bytes?snap.task_bytes->data():nullptr,snap.task_bytes?snap.task_bytes->size():0)){
            ++preview_busy_;continue;
          }
          last_lower_sequence=snap.sequence;++geometry_refresh_published_;
          if(trace_pub_){
            Array trace;trace.header=cached_image->header;Status meta;meta.name="b54/trace/render_refresh";
            add(meta,"sequence",std::to_string(cached_sequence));
            add(meta,"upper_view",verified_upper?"METRIC_VERIFIED":"RAW_NETWORK");
            add(meta,"upper_sequence",std::to_string(verified_upper?snap.sequence:cached_sequence));
            add(meta,"lower_sequence",std::to_string(snap.sequence));
            add(meta,"lower_stamp_ns",std::to_string(snap.stamp));
            add(meta,"lower_usable","true");
            add(meta,"shm_ns",std::to_string(preview_shm_->lastPublishedNs()));
            add(meta,"monotonic_ns",std::to_string(steadyNs()));
            trace.status.push_back(std::move(meta));trace_pub_->publish(trace);
          }
          continue;
        }
        if(!fresh(job->stamp_ns)) {++render_dropped_;continue;}
        const auto& im=*job->image;
        if(!im.width||!im.height||im.width>4096||im.height>4096||
           im.step<size_t(im.width)*3||im.data.size()<size_t(im.step)*im.height||
           (im.encoding!="rgb8"&&im.encoding!="bgr8"))continue;
        // SHM capacity is 640x720. In depth mode two independent panels
        // each fit 640x360, including the exact-frame geometry snapshot.
        const double scale=std::min(640.0/im.width,(depth_preview_?360.0:720.0)/im.height);
        const int w=std::max(1,int(std::lround(im.width*scale)));
        const int h=std::max(1,int(std::lround(im.height*scale)));
        const double sx=double(w)/im.width,sy=double(h)/im.height;
        cv::Mat raw(int(im.height),int(im.width),CV_8UC3,
          const_cast<uint8_t*>(im.data.data()),im.step);
        cv::Mat display;
        cv::resize(raw,display,cv::Size(w,h),0,0,cv::INTER_AREA);
        if(im.encoding=="rgb8")cv::cvtColor(display,display,cv::COLOR_RGB2BGR);
        const cv::Mat clean=depth_preview_?display.clone():cv::Mat();
        const bool valid=fresh(job->stamp_ns);
        // Debug visualization only: never change class IDs, scores, or ROS outputs.
        const auto classColor=[](int id)->cv::Scalar {
          switch(id) {
            case 0:return {65,65,255};   // red base: bright coral
            case 1:return {255,255,0};  // blue base: cyan, visible on blue material
            case 2:return {0,240,255};  // tower top: yellow
            default:return {220,220,220};
          }
        };
        const cv::Scalar ink(15,15,15);
        const auto& instances=job->seg_frame.instances;
        std::vector<bool> merged_seg(instances.size(),false),merged_pose(job->pose_boxes.size(),false);
        if(valid)mergeFlags(*job,merged_seg,merged_pose);
        const auto epoch=calibration_epoch_->load();
        if(!valid||display_frame!=im.header.frame_id||display_epoch!=epoch||
           display_width!=im.width||display_height!=im.height){
          upper_pose_kalman_.reset();display_frame=im.header.frame_id;display_epoch=epoch;
          display_width=im.width;display_height=im.height;
        }
        const bool display_kf=display_kalman_enabled_;
        // R9 network audit uses exact current coordinates. Old independent
        // per-axis KF can freeze a moving bbox hundreds of pixels behind RGB.
        // Keep legacy behavior and lower CAD filtering unchanged.
        const bool upper_kf=display_kf&&observation_mode_=="legacy";
        const auto upper_pose=displayPose(upper_pose_kalman_,*job,merged_pose,valid&&upper_kf);
        cv::Mat preview_hsv;
        if(valid&&job->pose_ok)cv::cvtColor(display,preview_hsv,cv::COLOR_BGR2HSV);
        nvwa::PreviewFusion preview_fusion;
        std::vector<int> stable_classes(job->pose_boxes.size(),-1);
        if(valid&&job->pose_ok&&job->seg_ok){
          preview_fusion=nvwa::fusePreviewInstances(job->pose_boxes,instances,
            merged_pose,merged_seg,int(im.width),int(im.height));
          std::vector<int> paired_classes(job->pose_boxes.size(),-1);
          for(size_t i=0;i<paired_classes.size();++i){
            const int si=preview_fusion.pose_to_seg[i];
            if(si>=0&&size_t(si)<instances.size()&&
               job->pose_boxes[i].class_id==instances[size_t(si)].box.class_id)
              paired_classes[i]=job->pose_boxes[i].class_id;
          }
          stable_classes=preview_class_stabilizer_.update(job->pose_boxes,paired_classes,steadyNs());
        }else preview_class_stabilizer_.reset();
        if(!verified_upper&&valid&&job->seg_ok&&!job->seg_frame.instances.empty()) {
          // Decode returns score-ordered masks. Paint low scores first so
          // the highest score owns overlapping preview pixels. Blend once.
          cv::Mat tint=display.clone(),mask;
          for(auto it=job->seg_frame.instances.rbegin();it!=job->seg_frame.instances.rend();++it) {
            const size_t si=size_t(std::distance(it,job->seg_frame.instances.rend())-1);
            if(merged_seg[si])continue;
            if(it->mask.size()!=size_t(im.width)*im.height)continue;
            int display_class=it->box.class_id;
            const int pi=si<preview_fusion.seg_to_pose.size()?preview_fusion.seg_to_pose[si]:-1;
            if(display_class==2||pi>=0){
              const int stable=(pi>=0&&size_t(pi)<stable_classes.size())?stable_classes[size_t(pi)]:-1;
              display_class=stable>=0?stable:-1; // unconfirmed pairs stay neutral, not flashing yellow
            }
            cv::Mat full(int(im.height),int(im.width),CV_8UC1,
              const_cast<uint8_t*>(it->mask.data()));
            cv::resize(full,mask,display.size(),0,0,cv::INTER_NEAREST);
            tint.setTo(classColor(display_class),mask);
          }
          cv::addWeighted(display,.76,tint,.24,0.,display);
        }
        size_t conflict_pairs=0,edge_boxes=0;
        if(!verified_upper&&valid&&job->pose_ok) {
          static const char* names[]={"RED350","BLUE350","TOP200"};
          const bool verbose_kp=std::getenv("B53_KEYPOINT_SCORES")&&
            std::string(std::getenv("B53_KEYPOINT_SCORES"))=="1";
          auto px=[&](float x){return int(std::lround(std::clamp(double(x)*sx,0.,double(w-1))));};
          auto py=[&](float y){return int(std::lround(std::clamp(double(y)*sy,0.,double(h-1))));};
          const auto& boxes=job->pose_boxes;
          std::vector<bool> conflict(boxes.size(),false);
          std::vector<unsigned> label_row(boxes.size(),0);
          const auto boxValid=[](const nvwa::PoseBox& b) {
            return std::isfinite(b.x1)&&std::isfinite(b.x2)&&std::isfinite(b.y1)&&
              std::isfinite(b.y2)&&b.x2>b.x1&&b.y2>b.y1;
          };
          for(size_t i=0;i<boxes.size();++i) {
            if(merged_pose[i]||!boxValid(boxes[i]))continue;
            for(size_t j=0;j<i;++j) {
              if(merged_pose[j]||!boxValid(boxes[j])||boxes[i].class_id==boxes[j].class_id)continue;
              if(nvwa::bboxIoU(boxes[i],boxes[j])>=.5f) {
                conflict[i]=conflict[j]=true;
                label_row[i]=std::max(label_row[i],label_row[j]+1);
                ++conflict_pairs;
              }
            }
          }
          for(size_t bi=0;bi<boxes.size();++bi) {
            const auto& box=boxes[bi];
            if(!boxValid(box)||box.x2<=0||box.y2<=0||box.x1>=im.width||box.y1>=im.height)continue;
            const bool edge=box.x1<0||box.y1<0||box.x2>im.width||box.y2>im.height;
            if(edge)++edge_boxes;
            const int paired_seg=bi<preview_fusion.pose_to_seg.size()?preview_fusion.pose_to_seg[bi]:-1;
            const int stable_class=bi<stable_classes.size()?stable_classes[bi]:-1;
            const auto* support_mask=paired_seg>=0&&size_t(paired_seg)<instances.size()?&instances[size_t(paired_seg)].mask:nullptr;
            const int rgb_hint=nvwa::previewRegionColor(preview_hsv,box,int(im.width),int(im.height),support_mask);
            const int display_class=stable_class>=0?stable_class:box.class_id;
            const bool pending_class=(paired_seg>=0&&stable_class<0)||
              (box.class_id==2&&paired_seg<0)||
              (display_class==2&&(rgb_hint==0||rgb_hint==1))||
              (display_class>=0&&display_class<2&&rgb_hint>=0&&rgb_hint!=display_class);
            // Color hints are provisional; never advertise a pure visible
            // face as a confirmed BASE or an unpaired TOP as a real top.
            const cv::Scalar color=pending_class?(rgb_hint==0||rgb_hint==1?classColor(rgb_hint):
              cv::Scalar(175,175,175)):classColor(display_class);
            const auto& shown_box=upper_pose[bi].sample.box;
            const cv::Point a(px(shown_box[0]),py(shown_box[1])),b(px(shown_box[2]),py(shown_box[3]));
            if(merged_pose[bi]){
              const cv::Scalar gray(170,170,170);
              auto dashed=[&](cv::Point u,cv::Point v){
                const double len=cv::norm(v-u);if(len<1)return;
                for(double t=0;t<len;t+=12){
                  const auto p=u+(v-u)*(t/len),q=u+(v-u)*(std::min(t+6.,len)/len);
                  cv::line(display,p,q,gray,1);
                }
              };
              b54::hatchBox(display,a,b,gray,8);
              dashed(a,{b.x,a.y});dashed({b.x,a.y},b);dashed(b,{a.x,b.y});dashed({a.x,b.y},a);
              overlayText(display,"合并塔顶","MERGED TOP",{a.x,std::max(32,a.y-3)},.42,gray);
              continue;
            }
            b54::hatchBox(display,a,b,color,6);
            std::string name=display_class>=0&&display_class<3?names[display_class]:"unknown";
            if(pending_class)name=rgb_hint==0?"RED REGION?":rgb_hint==1?"BLUE REGION?":rgb_hint==2?"TWO COLOR?":"MODEL CANDIDATE?";
            const bool seg_support=paired_seg>=0&&size_t(paired_seg)<instances.size()&&
              instances[size_t(paired_seg)].box.class_id==box.class_id;
            const std::string fusion_tag=paired_seg<0?"":
              (stable_class<0?" F?":(stable_class==box.class_id?" F+":" F~"));
            const std::string tag=name+cv::format(" %.2f",box.score)+
              (conflict[bi]?" !X":"")+(edge?" EDGE":"")+
              (seg_support?(job->seg_frame.strict_rejection.empty()?" S+":" Sp+"):" S-")+fusion_tag;
            int baseline=0;
            const std::string zh_name=pending_class?(rgb_hint==0?"红色候选":rgb_hint==1?"蓝色候选":rgb_hint==2?"双色候选":"网络候选"):
              (display_class==0?"红块":display_class==1?"蓝块":display_class==2?"塔顶":"未知");
            const std::string zh_tag=zh_name+cv::format(" %.2f",box.score)+(conflict[bi]?" !X":"")+(edge?" 出画":"")+(seg_support?" S+":" S-")+fusion_tag;
            const auto text_size=overlayExtent(zh_tag,tag,.4,&baseline);
            const cv::Point label_pos(std::clamp(a.x,0,std::max(0,w-text_size.width-2)),
              std::clamp(std::max(32,a.y-4)+int(label_row[bi])*14,0,std::max(0,h-5)));
            const cv::Point tl(label_pos.x,std::max(0,label_pos.y-text_size.height-2));
            const cv::Point br(std::min(w-1,label_pos.x+text_size.width+2),
              std::min(h-1,label_pos.y+baseline+1));
            cv::rectangle(display,tl,br,ink,-1);
            overlayText(display,zh_tag,tag,label_pos,.4,color);
            for(size_t i=0;i<box.keypoints.size();++i) {
              const auto& k=box.keypoints[i];
              if(!std::isfinite(k.x)||!std::isfinite(k.y)||!std::isfinite(k.confidence)||
                 k.x<0||k.y<0||k.x>=im.width||k.y>=im.height||
                 (observation_mode_!="legacy"&&k.confidence<=0.f))continue;
              // Keep confidence visible: solid = high, hollow = low.
              const bool high=k.confidence>=.5f;
              const auto& shown_kp=upper_pose[bi].sample.points[i];
              const cv::Point p(px(shown_kp.x),py(shown_kp.y));
              cv::circle(display,p,4,ink,high?-1:3,cv::LINE_AA);
              cv::circle(display,p,3,color,high?-1:1,cv::LINE_AA);
              if(high||verbose_kp){
                const auto kp=std::to_string(i)+(verbose_kp?cv::format(":%.2f",k.confidence):"");
                cv::putText(display,kp,p+cv::Point(3,-3),cv::FONT_HERSHEY_SIMPLEX,.32,color,1,cv::LINE_AA);
              }
            }
          }
        }
        cv::rectangle(display,cv::Point(0,0),cv::Point(w-1,18),ink,-1);
        const std::string label=valid?
          "Pose "+(job->pose_ok?std::to_string(job->pose_boxes.size()):"INVALID")+
          " | Seg "+(job->seg_ok?std::to_string(job->seg_frame.instances.size())+" "+job->seg_frame.reason:"INVALID")+
          " | X "+std::to_string(conflict_pairs)+" M "+
          std::to_string(std::count(merged_pose.begin(),merged_pose.end(),true))+" E "+std::to_string(edge_boxes):
          "STALE FRAME";
        cv::putText(display,label,cv::Point(5,13),cv::FONT_HERSHEY_SIMPLEX,.36,cv::Scalar(255,255,255),1);
        int64_t lower_stamp=0;uint64_t lower_sequence=0;bool lower_usable=false;
        std::shared_ptr<const std::vector<uint8_t>> lower_task;
        if(depth_preview_) {
          GeometrySnapshot snap;
          {
            std::lock_guard<std::mutex> lock(geometry_mutex_);
            if(geometry_snapshot_)snap=*geometry_snapshot_;
          }
          // Never overlay older geometry onto a newer RGB acquisition.
          // Explicitly label the independent snapshot with acquisition age.
          const int64_t age_ns=now().nanoseconds()-snap.stamp;
          const bool usable=snap.calibration_epoch==calibration_epoch_->load()&&snap.stamp>0&&age_ns>=0&&age_ns<=max_age_ns_&&
            !snap.image.empty()&&snap.image.size()==display.size();
          lower_stamp=snap.stamp;lower_sequence=snap.sequence;lower_usable=usable;
          if(usable)lower_task=snap.task_bytes;
          // On missing/expired geometry show CURRENT clean RGB, never a stale
          // rectangle on a new frame and never a flashing empty black panel.
          cv::Mat panel=usable?snap.image.clone():clean.clone();
          cv::rectangle(panel,cv::Point(0,std::max(0,h-40)),cv::Point(w-1,h-1),ink,-1);
          const auto banner=usable?cv::format("DEPTH %.1f FPS seq=%llu age=%.0fms",
            geometry_fps_.load(),static_cast<unsigned long long>(snap.sequence),double(age_ns)*1e-6):
            std::string("DEPTH SNAPSHOT WAITING / EXPIRED");
          const auto zh_banner=usable?cv::format("深度 %.1f FPS 序号=%llu 帧龄=%.0fms",geometry_fps_.load(),static_cast<unsigned long long>(snap.sequence),double(age_ns)*1e-6):std::string("等待深度结果 / 已过期");
          overlayText(panel,zh_banner,banner,{5,std::max(12,h-27)},.38,{255,255,255});
          drawRates(panel);
          if(verified_upper){
            if(usable&&!snap.verified_upper.empty()&&snap.verified_upper.size()==display.size())
              display=snap.verified_upper.clone();
            else{
              display=clean.clone();
              overlayText(display,"等待同帧物理校验","WAIT METRIC VERIFICATION",{5,std::max(12,h-7)},.38,{255,255,255});
            }
          }else overlayText(display,upper_kf?"实时 RGB · KF":"实时 RGB",upper_kf?"LIVE RGB / KF":"LIVE RGB",{5,std::max(12,h-7)},.38,{255,255,255});
          if(preview_shm_){
            cached_upper=display.clone();cached_image=job->image;cached_sequence=job->sequence;
            cached_stamp=job->stamp_ns;cached_epoch=epoch;
          }
          cv::Mat combined;cv::vconcat(display,panel,combined);display=std::move(combined);
        }
        if(!fresh(job->stamp_ns)){++render_dropped_;continue;}
        if(!preview_output_enabled_){++render_completed_;continue;}
        if(preview_shm_) {
          if(!display.isContinuous())display=display.clone();
          if(!preview_shm_->write(display.data,display.cols,display.rows,display.cols*3,
              lower_usable?lower_stamp:0,lower_task?lower_task->data():nullptr,lower_task?lower_task->size():0)) {
            ++preview_busy_;continue;
          }
          if(lower_usable)last_lower_sequence=std::max(last_lower_sequence,lower_sequence);
        } else {
          auto out=std::make_unique<Image>();
          out->header=im.header;out->height=display.rows;out->width=display.cols;
          out->encoding="bgr8";out->is_bigendian=false;out->step=display.cols*3;
          out->data.assign(display.datastart,display.dataend);
          preview_pub_->publish(std::move(out));
        }
        ++render_completed_;
        if(trace_pub_){
          Array trace;trace.header=im.header;Status meta;meta.name="b54/trace/render";
          add(meta,"sequence",std::to_string(job->sequence));
          add(meta,"upper_view",verified_upper?"METRIC_VERIFIED":"RAW_NETWORK");
          add(meta,"upper_sequence",std::to_string(verified_upper&&lower_usable?lower_sequence:job->sequence));
          add(meta,"lower_sequence",std::to_string(lower_sequence));
          add(meta,"lower_stamp_ns",std::to_string(lower_stamp));
          add(meta,"lower_usable",lower_usable?"true":"false");
          add(meta,"shm_ns",std::to_string(preview_shm_?preview_shm_->lastPublishedNs():0));
          add(meta,"monotonic_ns",std::to_string(steadyNs()));
          trace.status.push_back(std::move(meta));
          for(size_t i=0;i<job->pose_boxes.size();++i){
            const auto& p=job->pose_boxes[i];Status row;row.name="b54/trace/pose_raw";
            add(row,"index",std::to_string(i));add(row,"class",std::to_string(p.class_id));add(row,"score",std::to_string(p.score));
            add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",p.x1,p.y1,p.x2,p.y2));
            add(row,"merged",merged_pose[i]?"true":"false");
            add(row,"stable_class",std::to_string(stable_classes[i]));
            if(i<upper_pose.size()){
              const auto& f=upper_pose[i];add(row,"display_id",std::to_string(f.id));
              add(row,"display_box",cv::format("%.2f,%.2f,%.2f,%.2f",f.sample.box[0],f.sample.box[1],f.sample.box[2],f.sample.box[3]));
            }
            for(size_t k=0;k<p.keypoints.size();++k){const auto& q=p.keypoints[k];
              add(row,"kp"+std::to_string(k),cv::format("%.2f,%.2f,%.3f",q.x,q.y,q.confidence));
              if(i<upper_pose.size()){const auto& f=upper_pose[i].sample.points[k];if(f.valid)
                add(row,"shown_kp"+std::to_string(k),cv::format("%.2f,%.2f",f.x,f.y));}
            }
            trace.status.push_back(std::move(row));
          }
          for(size_t i=0;i<instances.size();++i){
            const auto& p=instances[i].box;Status row;row.name="b54/trace/seg_raw";
            add(row,"index",std::to_string(i));add(row,"class",std::to_string(p.class_id));add(row,"score",std::to_string(p.score));
            add(row,"box",cv::format("%.2f,%.2f,%.2f,%.2f",p.x1,p.y1,p.x2,p.y2));
            trace.status.push_back(std::move(row));
          }
          trace_pub_->publish(trace);
        }
      }catch(const std::exception& e){
        ++render_errors_;
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Preview: %s",e.what());
      }
    }
  }
  // B128_ZOOM=shadow/active, default off. No new GPU contexts, no
  // changes to weights or confidence; keep global workers as owners.
  // B130 guided slicing: use only current RGB-D material to choose a crop.
  // It is a proposal, not a measured object or a synthetic segmentation.
  nvwa::zoom128::Tile guidedZoomTile(const Job& job){
    const auto& im=*job.image;
    if(!coherent(job.rgbd)||!job.rgbd.depth||!job.rgbd.info)return {};
    const auto& d=*job.rgbd.depth;
    const int w=int(im.width),h=int(im.height);
    if(w<480||h<480||d.width!=im.width||d.height!=im.height||
       d.encoding!="16UC1"||d.is_bigendian||im.step<size_t(w)*3||
       d.step<size_t(w)*2||im.data.size()<size_t(im.step)*h||
       d.data.size()<size_t(d.step)*h||
       (im.encoding!="rgb8"&&im.encoding!="bgr8"))return {};
    const double fy=job.rgbd.info->k[4],fx=job.rgbd.info->k[0];
    if(!(fx>0&&fy>0))return {};
    const int sw=w/4,sh=h/4;
    cv::Mat rgb(h,w,CV_8UC3,const_cast<uint8_t*>(im.data.data()),im.step),small,hsv;
    cv::resize(rgb,small,{sw,sh},0.,0.,cv::INTER_AREA);
    cv::cvtColor(small,hsv,im.encoding=="rgb8"?cv::COLOR_RGB2HSV:cv::COLOR_BGR2HSV);
    cv::Mat masks[2]={cv::Mat::zeros(sh,sw,CV_8UC1),cv::Mat::zeros(sh,sw,CV_8UC1)};
    cv::Mat depth(sh,sw,CV_16UC1,cv::Scalar(0));
    for(int y=0;y<sh;++y)for(int x=0;x<sw;++x){
      uint16_t z=0;std::memcpy(&z,d.data.data()+size_t(y*4+2)*d.step+size_t(x*4+2)*2,2);
      const auto v=hsv.at<cv::Vec3b>(y,x);
      if(z<1500||z>4000||v[1]<85||v[2]<45)continue;
      const int c=(v[0]<=18||v[0]>=165)?0:(v[0]>=90&&v[0]<=140)?1:-1;
      if(c>=0){masks[c].at<uint8_t>(y,x)=255;depth.at<uint16_t>(y,x)=z;}
    }
    struct Proposal {cv::Rect box;double score;int color;};
    std::vector<Proposal> proposals;
    for(int c=0;c<2;++c){
      cv::Mat labels,stats,centers;
      const int n=cv::connectedComponentsWithStats(masks[c],labels,stats,centers,8,CV_32S);
      for(int i=1;i<n;++i){
        const int a=stats.at<int>(i,cv::CC_STAT_AREA);
        const cv::Rect box(stats.at<int>(i,cv::CC_STAT_LEFT),stats.at<int>(i,cv::CC_STAT_TOP),
          stats.at<int>(i,cv::CC_STAT_WIDTH),stats.at<int>(i,cv::CC_STAT_HEIGHT));
        if(a<35||box.width<5||box.height<6||a<.30*box.area()||box.width>145||box.height>145)continue;
        std::vector<uint16_t> zs;
        for(int y=box.y;y<box.y+box.height;y+=2)for(int x=box.x;x<box.x+box.width;x+=2)
          if(labels.at<int>(y,x)==i)zs.push_back(depth.at<uint16_t>(y,x));
        if(zs.size()<8)continue;
        auto mid=zs.begin()+zs.size()/2;std::nth_element(zs.begin(),mid,zs.end());
        const double z=*mid*.001, mw=4.*box.width*z/fx,mh=4.*box.height*z/fy;
        // Broad proposal scale only; original measured CAD gates are unchanged.
        if(mw<.10||mw>.85||mh<.12||mh>1.05)continue;
        const size_t consistent=std::count_if(zs.begin(),zs.end(),[&](uint16_t v){return std::abs(v*.001-z)<.25;});
        if(consistent<.65*zs.size())continue;
        proposals.push_back({box,double(a)*(mh>.48?1.5:1.),c});
      }
    }
    if(proposals.empty())return {};
    std::stable_sort(proposals.begin(),proposals.end(),[](const auto& a,const auto& b){return a.score>b.score;});
    // Alternate colours where possible, and rotate the best two of that colour.
    const unsigned turn=unsigned((job.sequence-1)/2);
    std::vector<size_t> choices;
    for(size_t i=0;i<proposals.size()&&choices.size()<2;++i)if(proposals[i].color==int(turn%2))choices.push_back(i);
    if(choices.empty())for(size_t i=0;i<proposals.size()&&i<2;++i)choices.push_back(i);
    const auto box=proposals[choices[(turn/2)%choices.size()]].box;
    // Include context above the base for the 200 mm top. No optical zoom;
    // native pixels and the original camera calibration are retained.
    const int side=std::min(std::min(w,h),std::clamp(4*std::max(box.width,box.height)+96,384,640));
    const int cx=4*box.x+2*box.width,cy=4*box.y+2*box.height-32;
    return {std::clamp(cx-side/2,0,w-side),std::clamp(cy-side/2,0,h-side),side,side};
  }
  nvwa::b131::Target currentFarTarget(Job& job){
    job.proposal_reason="NO_SYNC_OR_EPOCH";
    auto match=job.rgbd;
    if(!coherent(match))improveRgbd(match,captureRgbd(*job.image,job.stamp_ns,"B131_CROP"));
    if(!coherent(match)||match.calibration_epoch!=calibration_epoch_->load())return {};
    job.proposal_reason="INVALID_RGBD_GRID";
    const auto& d=*match.depth;const auto& im=*job.image;
    const int bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
    if(!bytes||d.is_bigendian||d.width!=im.width||d.height!=im.height||
       match.info->width!=im.width||match.info->height!=im.height||
       d.step<size_t(d.width)*bytes||d.data.size()<size_t(d.step)*d.height)return {};
    // B132 can acquire depth after the full-frame models started. Reuse this
    // coherent snapshot for the crop's TOP check, ROI and geometry.
    if(job.zoom_mode==7)improveRgbd(job.rgbd,match);
    job.proposal_reason=job.seg_frame.instances.empty()?"NO_SEG":"NO_ELIGIBLE_TALL_MASK";
    job.far_low_conf=false;
    const auto depth_at=[&](int x,int y)->double{
      const auto* p=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
      if(bytes==2){uint16_t v;std::memcpy(&v,p,2);return .001*v;}
      float v;std::memcpy(&v,p,4);return v;
    };
    auto target=nvwa::b131::select(job.seg_frame.instances,int(im.width),int(im.height),match.info->k[4],depth_at);
    if(job.targeted()){
      job.pair_search=nvwa::b131::selectPair(job.seg_frame.instances,int(im.width),int(im.height),
        match.info->k[4],depth_at,nullptr,true,job.zoom_mode==7?&job.second_pair_search:nullptr,
        job.zoom_mode==7?&job.third_pair_search:nullptr,job.zoom_mode==7);
      const char* observed_zoom=std::getenv("B132_OBSERVED_TOWERS");
      if(job.zoom_mode==7&&observed_zoom&&std::string(observed_zoom)!="0"&&
         nvwa::b132::allowUnpairedCrop(job.pair_search.valid(),job.sequence)){
        std::vector<int> paired;
        for(const auto& pair:{job.pair_search,job.second_pair_search,job.third_pair_search})
          if(pair.valid()){paired.push_back(pair.lower);paired.push_back(pair.upper);}
        if(auto roi=nvwa::b132::unpairedRoi(job.seg_frame.instances,paired,im.width,im.height,
            match.info->k[4],depth_at)){
          job.proposal_reason="UNPAIRED_SEG_ROI";
          return {roi->parent,roi->depth,roi->height,{roi->x,roi->y,roi->side,roi->side}};
        }
      }
      if(job.pair_search.valid()){
        job.proposal_reason="RAW_SEG_PAIR";
        return job.pair_search.target;
      }
      if(!job.far_proposals.empty()){
        job.pair_search=nvwa::b131::selectPair(job.seg_frame.instances,int(im.width),int(im.height),
          match.info->k[4],depth_at,&job.far_proposals,true,nullptr,nullptr,job.zoom_mode==7);
        if(job.pair_search.valid()){
          job.proposal_reason="RAW_WEAK_SEG_PAIR";
          return job.pair_search.target;
        }
      }
    }
    if(target.parent>=0)return target;
    if(!job.far_proposals.empty()){
      auto local=nvwa::b131::select(job.far_proposals,int(im.width),int(im.height),match.info->k[4],depth_at);
      if(local.parent>=0){
        job.far_low_conf=true;
        job.proposal_reason="LOW_CONF_CROP_ONLY";
        local.parent=-1; // No global Seg index: independent local recovery.
        return local;
      }
    }
    return target;
  }
  void tightenNativeZoom(Job& job){
    const auto& image=*job.image;
    const int parent=job.far_target.parent;
    const auto& raw=job.seg_frame.instances;
    const auto box_at=[&](int index)->const nvwa::PoseBox&{
      return size_t(index)<raw.size()?raw.at(index).box:
        job.far_proposals.at(size_t(index)-raw.size()).box;
    };
    std::optional<nvwa::zoom128::Tile> tile;
    const char* top_mode=std::getenv("B132_TOP_ROI");
    if(top_mode&&std::string_view(top_mode)=="1"&&job.pair_search.valid()&&
       job.proposal_reason!="UNPAIRED_SEG_ROI"){
      const char* top_roi=std::getenv("B132_TOP_ROI");
      if(top_roi&&std::string(top_roi)!="0"){
        tile=nvwa::b132::topAwareNativeCrop(box_at(job.pair_search.lower),
          box_at(job.pair_search.upper),image.width,image.height);
        job.crop_top_search=bool(tile);
        const char* discover=std::getenv("B132_DISCOVERY");
        const char* share=std::getenv("B132_SHARED_POSE_CROP");
        const auto& match=job.rgbd;
        if(tile&&job.zoom_mode==7&&nvwa::b132::sharedCropSlot(job.sequence)&&
           discover&&std::string_view(discover)=="1"&&(!share||std::string_view(share)!="0")&&
           job.discovery_pose_ready&&!job.discovery_pose.empty()&&
           size_t(std::max(job.pair_search.lower,job.pair_search.upper))<raw.size()&&
           coherent(match)&&!match.cached_calibration&&!match.depth_delta&&!match.info_delta&&
           match.calibration_epoch==calibration_epoch_->load()&&fresh(job.stamp_ns)){
          // prepareZoom and currentFarTarget validated these exact image
          // buffers. Read only the Pose snapshot published under mutex_.
          const auto& d=*match.depth;
          const int bytes=d.encoding=="16UC1"?2:4;
          const auto depth=[&](int x,int y)->double{
            const auto* p=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
            if(bytes==2){uint16_t z;std::memcpy(&z,p,2);return .001*z;}
            float z;std::memcpy(&z,p,4);return z;
          };
          const auto color=[&](int x,int y){
            const auto* c=image.data.data()+size_t(y)*image.step+size_t(x)*3;
            const bool rgb=image.encoding=="rgb8";
            return std::array<int,3>{c[rgb?0:2],c[1],c[rgb?2:0]};
          };
          if(auto joint=nvwa::b132::sharedPoseCrop(*tile,box_at(job.pair_search.lower),
              box_at(job.pair_search.upper),raw,job.discovery_pose,image.width,image.height,
              match.info->k[4],depth,color)){
            tile=*joint;
            job.shared_pose_crop=true;
          }
        }
      }
      if(!tile)tile=nvwa::b132::tightNativeCrop(box_at(job.pair_search.lower),
        &box_at(job.pair_search.upper),0.,image.width,image.height,job.zoom_tile);
    }else if(parent>=0&&size_t(parent)<raw.size()){
      const auto& box=raw[parent].box;
      const double partner=job.proposal_reason=="UNPAIRED_SEG_ROI"&&job.far_target.height<.48
        ? (box.y2-box.y1)*.40/job.far_target.height : 0.;
      tile=nvwa::b132::tightNativeCrop(box,nullptr,partner,image.width,image.height,job.zoom_tile);
    }else if(job.pair_search.valid()){
      tile=nvwa::b132::tightNativeCrop(box_at(job.pair_search.lower),
        &box_at(job.pair_search.upper),0.,image.width,image.height,job.zoom_tile);
    }
    if(tile){
      job.zoom_tile=*tile;
      job.tight_native_crop=true;
    }
  }
  void prepareZoom(Job& job,bool after_seg=false){
    if(!after_seg){
      const char* env=std::getenv("B128_ZOOM");
      const std::string mode=env?env:"off";
      job.zoom_mode=mode=="guided"?5:mode=="active"?2:mode=="shadow"?1:mode=="split"?3:mode=="split-shadow"?4:0;
      if(observation_mode_=="r9_three_models"&&collect_geometry_inputs_){
        const char* far=std::getenv("B131_MODE");
        if(far&&std::string(far)=="shadow")job.zoom_mode=6;
        if(far&&std::string(far)=="preview")job.zoom_mode=7;
      }
      job.debug_far=job.targeted()&&std::getenv("B130_CAPTURE_DIR");
      const auto* band_flag=std::getenv("B131_BAND_STEP");
      job.far_band_step=job.targeted()&&(!band_flag||std::string(band_flag)!="0");
      if(job.targeted())return; // material colours alone may miss the whole stack
    }
    if(!job.zoom_mode||observation_mode_!="r9_three_models"||!collect_geometry_inputs_)return;
    if(!job.targeted()&&(job.sequence-1)%2)return;
    const auto& image=*job.image;
    const auto start=steadyNs();
    try{
      if(job.targeted()){
        if(!job.seg_ok||!fresh(job.stamp_ns)||image.step<size_t(image.width)*3||
           image.data.size()<size_t(image.step)*image.height||
           (image.encoding!="rgb8"&&image.encoding!="bgr8"))return;
        job.far_target=currentFarTarget(job);
        job.zoom_tile=job.far_target.tile;
        const char* tight_mode=std::getenv("B132_TIGHT_NATIVE_ROI");
        const bool adaptive_roi=job.zoom_mode==7&&tight_mode&&std::string_view(tight_mode)=="1";
        if(job.far_target.parent>=0&&(job.proposal_reason!="UNPAIRED_SEG_ROI"||adaptive_roi)){
          if(job.proposal_reason!="UNPAIRED_SEG_ROI")job.proposal_reason="RAW_TALL";
        }else if(!job.pair_search.valid()&&!job.far_low_conf){
          const char* b132_discovery=std::getenv("B132_DISCOVERY");
          if(job.zoom_mode==7&&b132_discovery&&std::string_view(b132_discovery)=="1"){
            // Acquisition-time Pose can find a crop even if Seg/depth has no
            // parent. Keep blind slots so one false proposal cannot monopolize it.
            const auto pose_crop=nvwa::b132::poseDiscoveryCrop(job.discovery_pose,
              image.width,image.height,job.sequence);
            if(pose_crop&&!nvwa::b132::blindDiscoverySlot(job.sequence)){
              job.zoom_tile=*pose_crop;job.proposal_reason="CURRENT_POSE_DISCOVERY";
            }else{
              job.zoom_tile=pose_crop
                ?nvwa::zoom128::tileFor(image.width,image.height,unsigned((job.sequence/8)%6))
                :nvwa::b132::discoverySweep(image.width,image.height,job.sequence);
              if(job.zoom_tile.w)job.proposal_reason="TILE_EXPLORATION";
              else job.proposal_reason="DISCOVERY_INTERVAL";
            }
          }else{
            job.zoom_tile=guidedZoomTile(job);
            if(job.zoom_tile.w)job.proposal_reason="MATERIAL_EXPLORATION";
            else if(job.sequence%8==0){
              job.zoom_tile=nvwa::zoom128::tileFor(image.width,image.height,unsigned((job.sequence/8)%6));
              if(job.zoom_tile.w)job.proposal_reason="TILE_EXPLORATION";
            }
          }
        }
        job.zoom_original_side=job.zoom_tile.w;
        if(adaptive_roi)tightenNativeZoom(job);
      }else job.zoom_tile=job.zoom_mode==5?guidedZoomTile(job):nvwa::zoom128::tileFor(int(image.width),int(image.height),unsigned(((job.sequence-1)/2)%6));
      const auto t=job.zoom_tile;
      if(!t.w||!fresh(job.stamp_ns)){
        if(job.zoom_mode>=5)job.zoom_pose_reason=job.zoom_seg_reason="NO_CURRENT_FAR_PROPOSAL";
        job.zoom_pre_ms=(steadyNs()-start)*1e-6;return;
      }
      Image crop;crop.header=image.header;crop.encoding=image.encoding;
      crop.is_bigendian=image.is_bigendian;crop.width=t.w;crop.height=t.h;crop.step=3*t.w;
      crop.data.resize(size_t(crop.step)*t.h);
      for(int y=0;y<t.h;++y)std::memcpy(crop.data.data()+size_t(y)*crop.step,
        image.data.data()+size_t(y+t.y)*image.step+3*t.x,crop.step);
      job.zoom_input=std::make_shared<Letterboxed>(nvwa_trt::preprocess(crop,640,640));
      job.zoom_pose_reason=job.zoom_seg_reason="PREPARED";
    }catch(const std::exception&){job.zoom_pose_reason=job.zoom_seg_reason="PREPROCESS_ERROR";}
    job.zoom_pre_ms=(steadyNs()-start)*1e-6;
    if(job.zoom_input)++zoom_prepared_;
  }
  void runZoomPose(Job& job){
    if(!job.zoom_input)return;
    const auto start=steadyNs();
    try{
      const auto left=max_age_ns_-(now().nanoseconds()-job.stamp_ns);
      if(!job.pose_ok||left<12000000LL)job.zoom_pose_reason="GLOBAL_OR_AGE_GATE";
      else{
        const auto raw=pose_engine_->infer(job.zoom_input->chw,std::max<int64_t>(1,std::min<int64_t>(6,left/1000000LL)),
          "/tmp/nvwa_gpu0.pose.inference.lock");
        job.zoom_pose_wait=pose_engine_->last_gpu_wait_ms.load();
        const nvwa::PoseTensorView view{raw.data(),pose_engine_->anchors,31,pose_engine_->channels_first};
        auto boxes=nvwa::decodeYolo11Pose(view,job.zoom_input->info,float(pose_conf_),float(iou_),32,false);
        job.zoom_pose_raw=boxes.size();
        if(!fresh(job.stamp_ns))job.zoom_pose_reason="EXPIRED";
        else{
          for(auto b:boxes)if(nvwa::zoom128::interiorBox(b,job.zoom_tile))
            job.zoom_pose.push_back(nvwa::zoom128::nativeBox(b,job.zoom_tile));
          job.zoom_pose_reason=job.zoom_pose.empty()?"NO_INTERIOR_BOX":"OK";
        }
      }
    }catch(const nvwa::GpuAdmissionTimeout&){job.zoom_pose_reason="GPU_ADMISSION_TIMEOUT";}
     catch(const std::exception&){job.zoom_pose_reason="INFERENCE_ERROR";}
    job.zoom_pose_ms=(steadyNs()-start)*1e-6;
  }
  void runZoomSeg(Job& job){
    if(!job.zoom_input)return;
    const auto start=steadyNs();
    try{
      const auto left=max_age_ns_-(now().nanoseconds()-job.stamp_ns);
      if(!job.seg_ok||left<12000000LL)job.zoom_seg_reason="GLOBAL_OR_AGE_GATE";
      else{
        const auto raw=seg_engine_->infer(job.zoom_input->chw,std::max<int64_t>(1,std::min<int64_t>(6,left/1000000LL)),
          "/tmp/nvwa_gpu0.seg.inference.lock");
        job.zoom_seg_wait=seg_engine_->lastGpuWaitMs();
        const auto t=job.zoom_tile;
        auto result=seg_engine_->decode(raw,job.zoom_input->info,t.w,t.h,float(seg_conf_),float(iou_),nvwa::SegDecodePolicy::Preview);
        job.zoom_seg_raw=result.instances.size();
        if(!fresh(job.stamp_ns))job.zoom_seg_reason="EXPIRED";
        else{
          for(auto& inst:result.instances){
            if(job.zoom_seg.size()>=8)break;
            if(nvwa::zoom128::liftMask(inst,t,int(job.image->width),int(job.image->height)))
              job.zoom_seg.push_back(std::move(inst));
          }
          job.zoom_seg_reason=job.zoom_seg.empty()?result.reason:"OK";
        }
      }
    }catch(const nvwa::GpuAdmissionTimeout&){job.zoom_seg_reason="GPU_ADMISSION_TIMEOUT";}
     catch(const std::exception&){job.zoom_seg_reason="INFERENCE_ERROR";}
    job.zoom_seg_ms=(steadyNs()-start)*1e-6;
  }
  // Independent material prefilter for new pairs only; not certification.
  static bool zoomMaterial(const Image& im,const nvwa::SegInstance& inst){
    const int w=int(im.width),h=int(im.height);
    const auto& b=inst.box;
    const int x=std::max(0,int(std::floor(b.x1))),y=std::max(0,int(std::floor(b.y1)));
    const cv::Rect roi(x,y,std::min(w,int(std::ceil(b.x2)))-x,std::min(h,int(std::ceil(b.y2)))-y);
    if(roi.width<=0||roi.height<=0)return false;
    cv::Mat rgb(h,w,CV_8UC3,const_cast<uint8_t*>(im.data.data()),im.step),hsv;
    cv::cvtColor(rgb(roi),hsv,im.encoding=="rgb8"?cv::COLOR_RGB2HSV:cv::COLOR_BGR2HSV);
    size_t n=0,r=0,blue=0;
    for(int j=0;j<roi.height;j+=2)for(int i=0;i<roi.width;i+=2){
      if(!inst.mask[size_t(j+y)*w+i+x])continue;
      ++n;const auto v=hsv.at<cv::Vec3b>(j,i);
      if(v[1]<55||v[2]<45)continue;
      if(v[0]<=18||v[0]>=165)++r;
      else if(v[0]>=90&&v[0]<=140)++blue;
    }
    if(n<12)return false;
    return double(b.class_id==0?r:b.class_id==1?blue:r+blue)/n>=.40;
  }
  struct ZoomSplitAudit {
    std::string reason="NOT_REQUESTED";
    size_t box_pairs=0,mask_tests=0,eligible=0;
    int parent=-1,child_a=-1,child_b=-1,out_a=-1,out_b=-1;
    nvwa::zoom128::SplitEvidence evidence;
  };
  // Separate experiment from the V1 append-only path. In split-shadow no
  // observations change. In split, replace one well-supported BASE parent
  // with two same-frame native masks; the raw Seg wire remains untouched.
  void splitZoom(Job& job,const nvwa::PreviewFusion& assoc,
      std::vector<std::string>& decisions,ZoomSplitAudit& audit,int64_t start){
    using namespace nvwa::zoom128;
    audit.reason="NO_SPLIT_PAIR";
    const int w=int(job.image->width),h=int(job.image->height);
    auto& global=job.seg_frame.instances;
    struct Choice {size_t p,a,b,pa,pb;SplitEvidence e;};
    std::optional<Choice> best;
    bool budget=false;
    for(size_t p=0;p<global.size()&&!budget;++p){
      std::optional<Choice> unique;
      bool ambiguous=false;
      for(size_t a=0;a<job.zoom_seg.size()&&!budget;++a)for(size_t b=a+1;b<job.zoom_seg.size();++b){
        if(!fresh(job.stamp_ns)||steadyNs()-start>=4000000LL||audit.mask_tests>=12){budget=true;break;}
        if(assoc.seg_to_pose[a]<0||assoc.seg_to_pose[b]<0)continue;
        const size_t pa=size_t(assoc.seg_to_pose[a]),pb=size_t(assoc.seg_to_pose[b]);
        const auto& aa=job.zoom_seg[a];const auto& bb=job.zoom_seg[b];
        if(pa==pb||job.zoom_pose[pa].class_id!=aa.box.class_id||
           job.zoom_pose[pb].class_id!=bb.box.class_id||
           !splitBoxes(global[p].box,aa.box,bb.box))continue;
        ++audit.box_pairs;
        // A second existing Seg may already describe either child. Never
        // remove or duplicate that independent observation.
        bool conflict=false;
        for(size_t k=0;k<global.size();++k)if(k!=p&&
            (conflicts(global[k].box,aa.box)||conflicts(global[k].box,bb.box)))conflict=true;
        if(conflict)continue;
        ++audit.mask_tests;
        const auto e=splitMaskEvidence(global[p],aa,bb,w,h);
        if(!e.valid||!zoomMaterial(*job.image,aa)||!zoomMaterial(*job.image,bb))continue;
        ++audit.eligible;
        if(unique){ambiguous=true;continue;}
        unique=Choice{p,a,b,pa,pb,e};
      }
      if(unique&&!ambiguous&&(!best||unique->e.parent_coverage>best->e.parent_coverage))
        best=unique;
    }
    // Fail closed on incomplete search; no partially considered ambiguity.
    if(budget){audit.reason="SPLIT_SEARCH_BUDGET";return;}
    if(!best){if(audit.box_pairs)audit.reason="MASK_OR_AMBIGUITY_REJECTED";return;}
    const auto c=*best;
    audit.parent=int(c.p);audit.child_a=int(c.a);audit.child_b=int(c.b);audit.evidence=c.e;
    decisions[c.a]=decisions[c.b]="SPLIT_ELIGIBLE";
    audit.reason="SHADOW_ELIGIBLE";
    if(job.zoom_mode!=3&&job.zoom_mode!=5)return;
    if(global.size()>=32||job.pose_boxes.size()>98||
       !fresh(job.stamp_ns)||steadyNs()-start>=4000000LL){audit.reason="SPLIT_COMMIT_BUDGET";return;}
    // Drop only detector boxes conflicting with the two replacement children.
    // If one such box also matches another independent Seg, abort rather
    // than disturb that observation. Keep untouched global boxes first so
    // only those can be published on the old raw keypoint wire.
    std::vector<nvwa::PoseBox> poses;
    poses.reserve(job.pose_boxes.size()+2);
    const auto& a=job.zoom_seg[c.a].box;const auto& b=job.zoom_seg[c.b].box;
    for(const auto& old:job.pose_boxes){
      if(!conflicts(old,a)&&!conflicts(old,b)){poses.push_back(old);continue;}
      for(size_t k=0;k<global.size();++k)if(k!=c.p&&conflicts(old,global[k].box)){
        audit.reason="SHARED_GLOBAL_POSE";return;
      }
    }
    const size_t publish_count=poses.size();
    poses.push_back(job.zoom_pose[c.pa]);poses.push_back(job.zoom_pose[c.pb]);
    std::vector<nvwa::SegInstance> segs;
    segs.reserve(global.size()+1);
    if(!fresh(job.stamp_ns)||steadyNs()-start>=4000000LL){audit.reason="SPLIT_COMMIT_BUDGET";return;}
    // All allocations above; only allocation-free moves after this point.
    for(size_t k=0;k<global.size();++k)if(k!=c.p)segs.push_back(std::move(global[k]));
    audit.out_a=int(segs.size());segs.push_back(std::move(job.zoom_seg[c.a]));
    audit.out_b=int(segs.size());segs.push_back(std::move(job.zoom_seg[c.b]));
    job.pose_boxes.swap(poses);global.swap(segs);
    job.zoom_publish_pose_count=publish_count;job.zoom_split_applied=true;
    audit.reason="SPLIT_APPLIED";decisions[c.a]=decisions[c.b]="SPLIT_APPLIED";
  }
  // SAHI-style second inference on a native crop can supply both masks
  // when the full-frame network missed or merged them. Use this acquisition's
  // aligned depth for pairing and the existing full RGB-D checks for admission.
  nvwa::b131::PairSearch selectZoomPair(const Job& job,bool mixed=false){
    if(job.zoom_seg.size()<(mixed?1u:2u)||!coherent(job.rgbd)||
       job.rgbd.calibration_epoch!=calibration_epoch_->load())return {};
    const auto& d=*job.rgbd.depth;
    const auto& im=*job.image;
    const int bytes=d.encoding=="16UC1"?2:d.encoding=="32FC1"?4:0;
    if(!bytes||d.is_bigendian||d.width!=im.width||d.height!=im.height||
       job.rgbd.info->width!=im.width||job.rgbd.info->height!=im.height||
       d.step<size_t(d.width)*bytes||d.data.size()<size_t(d.step)*d.height)return {};
    const auto read=[&](int x,int y)->double{
      const auto* ptr=d.data.data()+size_t(y)*d.step+size_t(x)*bytes;
      if(bytes==2){uint16_t z;std::memcpy(&z,ptr,2);return .001*z;}
      float z;std::memcpy(&z,ptr,4);return z;
    };
    if(mixed)return nvwa::b131::selectPair(job.seg_frame.instances,int(im.width),int(im.height),
      job.rgbd.info->k[4],read,&job.zoom_seg,true);
    return nvwa::b131::selectPair(job.zoom_seg,int(im.width),int(im.height),
      job.rgbd.info->k[4],read,nullptr,true);
  }
  bool tightCropDepthAgrees(const Job& job,const nvwa::SegInstance& raw,const nvwa::SegInstance& crop){
    if(!coherent(job.rgbd)||job.rgbd.calibration_epoch!=calibration_epoch_->load())return false;
    const auto& depth=*job.rgbd.depth;
    const auto& info=*job.rgbd.info;
    const auto& image=*job.image;
    const int bytes=depth.encoding=="16UC1"?2:depth.encoding=="32FC1"?4:0;
    if(!bytes||depth.is_bigendian||depth.width!=image.width||depth.height!=image.height||
       info.width!=image.width||info.height!=image.height||
       depth.step<size_t(depth.width)*bytes||depth.data.size()<size_t(depth.step)*depth.height)
      return false;
    const auto sample=[&](int x,int y)->double{
      const auto* ptr=depth.data.data()+size_t(y)*depth.step+size_t(x)*bytes;
      if(bytes==2){uint16_t z;std::memcpy(&z,ptr,2);return .001*z;}
      float z;std::memcpy(&z,ptr,4);return z;
    };
    return nvwa::b132::cropDepthAgrees(raw,crop,image.width,image.height,info.k[4],sample);
  }
  void finishZoom(Job& job){
    if(!job.zoom_mode)return;
    const auto start=steadyNs();
    job.zoom_global_pose=job.pose_boxes.size();
    const size_t global_seg=job.seg_frame.instances.size();
    std::vector<std::string> decisions(job.zoom_seg.size(),"NO_UNIQUE_PAIR");
    std::vector<size_t> add_p,add_s;
    std::string merge_reason="NOT_SCHEDULED";
    ZoomSplitAudit split;
    if(job.zoom_mode>=3)split.reason="NOT_SCHEDULED";
    try{
      if(job.zoom_input&&job.pose_ok&&job.seg_ok&&fresh(job.stamp_ns)){
        merge_reason="OK";
        const auto assoc=nvwa::fusePreviewInstances(job.zoom_pose,job.zoom_seg,{}, {},
          int(job.image->width),int(job.image->height),job.debug_far?&job.crop_matches:nullptr);
        const auto crop_pair=job.targeted()&&!job.pair_search.valid()&&fresh(job.stamp_ns)?
          selectZoomPair(job):nvwa::b131::PairSearch{};
        if(crop_pair.valid()){
          auto masks=std::make_shared<std::array<nvwa::SegInstance,2>>();
          const int indices[]={crop_pair.lower,crop_pair.upper};
          for(int k=0;k<2;++k){
            (*masks)[k]=job.zoom_seg.at(indices[k]);
            decisions[indices[k]]="CROP_PAIR_SEG";
          }
          job.pair_search=crop_pair;
          job.pair_crop_masks={{indices[0],indices[1]}};
          job.local_layers=std::move(masks);
          job.proposal_reason="CROP_SEG_PAIR";
          split.reason="CROP_SEG_PAIR";
        }else if(job.targeted()&&!job.pair_search.valid()&&job.far_target.parent<0&&
                 !job.zoom_seg.empty()&&fresh(job.stamp_ns)&&
                 (job.pair_search=selectZoomPair(job,true)).valid()){
          // Join one current full-frame Seg with one independent crop Seg.
          // Keep the original detections intact and pass both real masks to
          // the same per-layer ROI and RGB-D validation as a normal pair.
          auto masks=std::make_shared<std::array<nvwa::SegInstance,2>>();
          const int indices[]={job.pair_search.lower,job.pair_search.upper};
          for(int k=0;k<2;++k){
            const auto index=size_t(indices[k]);
            if(index<global_seg){
              (*masks)[k]=job.seg_frame.instances.at(index);
            }else{
              const auto local=index-global_seg;
              (*masks)[k]=job.zoom_seg.at(local);
              job.pair_crop_masks[k]=int(local);
              decisions[local]="GLOBAL_CROP_PAIR_SEG";
            }
          }
          job.local_layers=std::move(masks);
          job.proposal_reason="GLOBAL_CROP_SEG_PAIR";
          split.reason="GLOBAL_CROP_SEG_PAIR";
        }else if(job.targeted()&&job.far_target.parent>=0&&size_t(job.far_target.parent)<global_seg){
          // Local detections are diagnostic. A unique mask pair can still
          // propose layers when the one-to-one detector association failed.
          split.parent=job.far_target.parent;
          job.far_children=nvwa::b131::children(job.seg_frame.instances[split.parent],
            job.zoom_seg,int(job.image->width),int(job.image->height),
            [&](){return fresh(job.stamp_ns)&&steadyNs()-start<4000000LL;});
          const auto& pair=job.far_children;
          split.reason=pair.reason;
          if(pair.valid()){
            split.child_a=pair.lower;split.child_b=pair.upper;split.evidence=pair.evidence;
            split.eligible=1;
            for(int k=0;k<2;++k){
              const int j=k?pair.upper:pair.lower;
              const int i=assoc.seg_to_pose.at(j);
              if(i>=0&&job.zoom_pose.at(i).class_id==job.zoom_seg[j].box.class_id)
                job.far_pose[k]=i;
              decisions[j]=job.far_pose[k]>=0?"LOCAL_MATCH":"LOCAL_SEG_ONLY";
            }
          }
        }else if(job.targeted()&&job.pair_search.valid()){
          job.far_children=nvwa::b131::associatePair(job.pair_search,job.seg_frame.instances,
            job.zoom_seg,job.zoom_pose,assoc.seg_to_pose,int(job.image->width),int(job.image->height));
          split.reason=job.far_children.reason;
          job.pair_crop_masks=nvwa::b131::pairCropMasks(job.pair_search,job.seg_frame.instances,
            job.zoom_seg,int(job.image->width),int(job.image->height),&job.far_proposals);
          auto masks=std::make_shared<std::array<nvwa::SegInstance,2>>();
          for(int k=0;k<2;++k){
            int& crop_index=job.pair_crop_masks[k];
            const int raw_index=k?job.pair_search.upper:job.pair_search.lower;
            const auto& raw=size_t(raw_index)<global_seg?job.seg_frame.instances.at(raw_index):
              job.far_proposals.at(size_t(raw_index)-global_seg);
            if(crop_index>=0&&job.tight_native_crop&&
               !tightCropDepthAgrees(job,raw,job.zoom_seg.at(crop_index))){
              decisions[crop_index]="PAIR_CROP_DEPTH_FALLBACK";
              crop_index=-1;
              ++job.crop_depth_fallbacks;
            }
            if(crop_index>=0){
              (*masks)[k]=job.zoom_seg.at(crop_index);
              decisions[crop_index]="PAIR_CROP_SEG";
            }else (*masks)[k]=raw;
          }
          job.local_layers=std::move(masks);
        }else if(job.targeted()&&job.far_target.parent<0){
          // Material-guided exploration used to end at diagnostics. Preserve up
          // to two unique local Det+Seg matches for independent geometry only.
          // An existing raw Pose without a Seg does not veto a new local mask.
          size_t count=0;
          for(size_t j=0;j<job.zoom_seg.size()&&count<2;++j){
            if(!fresh(job.stamp_ns)||steadyNs()-start>=4000000LL)break;
            const int i=assoc.seg_to_pose.at(j);
            if(i<0||job.zoom_pose.at(size_t(i)).class_id!=job.zoom_seg[j].box.class_id)continue;
            const auto& candidate=job.zoom_seg[j];
            bool conflict=false;
            for(const auto& old:job.seg_frame.instances)
              if(nvwa::zoom128::conflicts(candidate.box,old.box))conflict=true;
            for(size_t k=0;k<count;++k)
              if(nvwa::zoom128::conflicts(candidate.box,job.zoom_seg.at(size_t(job.far_single[k])).box))conflict=true;
            if(conflict){decisions[j]="OVERLAP_GLOBAL_OR_LOCAL";continue;}
            if(!zoomMaterial(*job.image,candidate)){decisions[j]="MATERIAL_GATE";continue;}
            job.far_single[count]=int(j);job.far_pose[count]=i;++count;
            decisions[j]="INDEPENDENT_LOCAL_MASK";
          }
          split.reason=count?"INDEPENDENT_LOCAL_MASK":"NO_INDEPENDENT_LOCAL_MASK";
        }else if(!job.targeted()&&job.zoom_mode>=3){
          splitZoom(job,assoc,decisions,split,start);
        }
        // Keep current model top proposals even when Seg missed the token.
        // Depth surfaces remain provisional inputs to the existing CAD checks.
        if(job.zoom_mode==7&&job.crop_top_search&&job.pair_search.valid()&&
           job.rgbd.depth&&job.rgbd.info&&coherent(job.rgbd)&&fresh(job.stamp_ns)){
          const int upper_index=job.pair_search.upper;
          const auto& masks=job.seg_frame.instances;
          const auto* upper=job.local_layers?&job.local_layers->at(1).box:
            upper_index>=0&&size_t(upper_index)<global_seg?&masks[size_t(upper_index)].box:nullptr;
          const auto& depth=*job.rgbd.depth;
          const int bytes=depth.encoding=="16UC1"?2:depth.encoding=="32FC1"?4:0;
          job.pose_top_reasons.assign(job.zoom_pose.size(),"OBSERVED");
          if(upper&&bytes&&!depth.is_bigendian&&depth.width==job.image->width&&depth.height==job.image->height){
            // Copy the box because appending to the global Seg vector may reallocate it.
            const auto upper_box=*upper;
            const auto sample=[&](int x,int y)->double{
              const size_t offset=size_t(y)*depth.step+size_t(x)*bytes;
              if(offset+bytes>depth.data.size())return 0.;
              if(bytes==2){uint16_t z;std::memcpy(&z,depth.data.data()+offset,2);return .001*z;}
              float z;std::memcpy(&z,depth.data.data()+offset,4);return z;
            };
            const auto accept=[&](const nvwa::SegInstance& candidate,const nvwa::PoseBox& pose,bool pose_depth){
              job.roi_top_candidates.push_back(candidate.box);
              int duplicate=-1;
              for(size_t i=0;i<job.seg_frame.instances.size();++i){
                const auto& old=job.seg_frame.instances[i];
                if(old.box.class_id!=2||nvwa::bboxIoU(candidate.box,old.box)<=.50)continue;
                if(duplicate>=0){
                  if(pose_depth){++job.pose_top_duplicate_preserved;}
                  return false;
                }
                duplicate=int(i);
              }
              if(duplicate>=0){
                const auto& old=job.seg_frame.instances[size_t(duplicate)];
                if(!pose_depth||!nvwa::b132::preferPoseDepthTopReplacement(
                     candidate,old,job.image->width,job.image->height)){
                  if(pose_depth){++job.pose_top_duplicate_preserved;}
                  return false;
                }
                int pose_duplicate=-1;
                for(size_t i=0;i<job.pose_boxes.size();++i){
                  const auto& old_pose=job.pose_boxes[i];
                  if(old_pose.class_id!=2||nvwa::bboxIoU(candidate.box,old_pose)<=.50)continue;
                  if(pose_duplicate>=0){++job.pose_top_duplicate_preserved;return false;}
                  pose_duplicate=int(i);
                }
                if(pose_duplicate<0&&job.pose_boxes.size()>=100){
                  ++job.pose_top_duplicate_preserved;
                  return false;
                }
                auto kept=candidate;
                job.pose_depth_top_boxes.reserve(job.pose_depth_top_boxes.size()+1);
                if(pose_duplicate<0){job.pose_boxes.reserve(job.pose_boxes.size()+1);}
                job.seg_frame.instances[size_t(duplicate)]=std::move(kept);
                if(pose_duplicate<0){
                  job.pose_boxes.push_back(pose);
                }else{
                  auto& old_pose=job.pose_boxes[size_t(pose_duplicate)];
                  const auto keypoints=[](const nvwa::PoseBox& box){
                    return std::count_if(box.keypoints.begin(),box.keypoints.end(),[](const auto& kp){
                      return std::isfinite(kp.x)&&std::isfinite(kp.y)&&
                        std::isfinite(kp.confidence)&&kp.confidence>=.50f&&kp.confidence<=1.f;
                    });
                  };
                  const auto new_keypoints=keypoints(pose);
                  const auto old_keypoints=keypoints(old_pose);
                  if(new_keypoints>old_keypoints||
                     (new_keypoints==old_keypoints&&pose.score>=old_pose.score))
                    old_pose=pose;
                }
                job.pose_depth_top_boxes.push_back(candidate.box);
                ++job.pose_top_replaced;
                ++job.crop_top_added;++job.zoom_added;
                return true;
              }
              if(job.seg_frame.instances.size()>=32||job.pose_boxes.size()>=100)return false;
              job.pose_boxes.reserve(job.pose_boxes.size()+1);
              job.seg_frame.instances.reserve(job.seg_frame.instances.size()+1);
              auto kept=candidate;
              job.pose_boxes.push_back(pose);
              job.seg_frame.instances.push_back(std::move(kept));
              if(pose_depth){job.pose_depth_top_boxes.push_back(candidate.box);}
              ++job.crop_top_added;++job.zoom_added;
              return true;
            };
            for(size_t j=0;j<job.zoom_seg.size()&&job.crop_top_added==0;++j){
              if(!fresh(job.stamp_ns)||steadyNs()-start>=4000000LL)break;
              const int pi=assoc.seg_to_pose.at(j);
              const auto& candidate=job.zoom_seg[j];
              if(pi<0||job.zoom_pose[size_t(pi)].class_id!=2||job.zoom_pose[size_t(pi)].score<.50||
                 !nvwa::b132::currentRoiTop(candidate,upper_box,job.image->width,job.image->height,
                   job.rgbd.info->k[4],sample))continue;
              if(accept(candidate,job.zoom_pose[size_t(pi)],false))decisions[j]="CURRENT_ROI_TOP_TO_GEOMETRY";
            }
            for(size_t i=0;i<job.zoom_pose.size()&&job.crop_top_added==0;++i){
              if(!fresh(job.stamp_ns)||steadyNs()-start>=4000000LL)break;
              const auto& pose=job.zoom_pose[i];
              if(pose.class_id!=2||pose.score<.85)continue;
              ++job.pose_top_attempted;
              if(nvwa::b132::currentTopPose(pose,upper_box,job.image->width,job.image->height))
                job.roi_top_candidates.push_back(pose);
              const char* reason="NOT_RUN";
              const auto candidate=nvwa::b132::poseDepthTop(pose,upper_box,
                job.image->width,job.image->height,job.rgbd.info->k[4],sample,&reason);
              job.pose_top_reasons[i]=reason;
              if(candidate){
                const int replaced_before=job.pose_top_replaced;
                const int preserved_before=job.pose_top_duplicate_preserved;
                if(accept(*candidate,pose,true)){
                  ++job.pose_top_added;
                  if(job.pose_top_replaced>replaced_before)
                    job.pose_top_reasons[i]="POSE_DEPTH_TOP_REPLACED";
                }else if(job.pose_top_duplicate_preserved>preserved_before){
                  job.pose_top_reasons[i]="POSE_DEPTH_TOP_DUPLICATE_KEPT_RAW";
                }
              }
            }
          }
        }
        if(job.zoom_mode<3||(job.zoom_mode==5&&!job.zoom_split_applied)){
        for(size_t j=0;j<job.zoom_seg.size();++j){
          if(assoc.seg_to_pose[j]<0)continue;
          const size_t i=size_t(assoc.seg_to_pose[j]);
          const auto& inst=job.zoom_seg[j];const auto& pb=job.zoom_pose[i];
          if(pb.class_id!=inst.box.class_id){decisions[j]="CLASS_CONFLICT";continue;}
          const auto test=[&](const nvwa::PoseBox& old){
            return nvwa::zoom128::conflicts(pb,old)||nvwa::zoom128::conflicts(inst.box,old);
          };
          bool conflict=false;
          for(const auto& old:job.pose_boxes)if(test(old))conflict=true;
          for(const auto& old:job.seg_frame.instances)if(test(old.box))conflict=true;
          for(size_t k:add_s)if(test(job.zoom_seg[k].box))conflict=true;
          if(conflict){decisions[j]="OVERLAP_GLOBAL_OR_ZOOM";continue;}
          if(add_s.size()>=2||job.pose_boxes.size()+add_p.size()>=100||
             global_seg+add_s.size()>=32||!fresh(job.stamp_ns)||steadyNs()-start>=4000000LL){
            decisions[j]="MERGE_BUDGET";continue;
          }
          if(!zoomMaterial(*job.image,inst)){decisions[j]="MATERIAL_GATE";continue;}
          add_p.push_back(i);add_s.push_back(j);decisions[j]="SHADOW_NOVEL";
        }
        if((job.zoom_mode==2||job.zoom_mode==5)&&!add_s.empty()&&fresh(job.stamp_ns)&&steadyNs()-start<4000000LL){
          // Reserve both vectors first. If allocation fails, no semantic
          // change. Moves of vector-backed masks are allocation-free.
          job.pose_boxes.reserve(job.pose_boxes.size()+add_p.size());
          job.seg_frame.instances.reserve(global_seg+add_s.size());
          for(size_t k=0;k<add_s.size();++k){
            job.pose_boxes.push_back(job.zoom_pose[add_p[k]]);
            job.seg_frame.instances.push_back(std::move(job.zoom_seg[add_s[k]]));
            decisions[add_s[k]]="ADDED_PREVIEW";++job.zoom_added;
          }
        }
        }
      }
    }catch(const std::exception&){merge_reason="MERGE_ERROR";}
    if(!trace_pub_)return;
    Array trace;trace.header=job.image->header;
    Status meta;meta.name="b128/zoom/frame";
    add(meta,"schema","B128_ZOOM_V2");add(meta,"sequence",std::to_string(job.sequence));
    add(meta,"mode",job.zoom_mode==7?"b131-preview":job.zoom_mode==6?"b131-shadow":job.zoom_mode==5?"guided":job.zoom_mode==3?"split":job.zoom_mode==4?"split-shadow":job.zoom_mode==2?"active":"shadow");
    add(meta,"split_reason",split.reason);
    add(meta,"split_applied",job.zoom_split_applied?"true":"false");
    add(meta,"split_box_pairs",std::to_string(split.box_pairs));add(meta,"split_mask_tests",std::to_string(split.mask_tests));
    add(meta,"split_eligible",std::to_string(split.eligible));
    add(meta,"split_parent",std::to_string(split.parent));
    add(meta,"split_children",cv::format("%d,%d",split.child_a,split.child_b));
    add(meta,"split_geometry_inputs",cv::format("%d,%d",split.out_a,split.out_b));
    add(meta,"split_parent_coverage",std::to_string(split.evidence.parent_coverage));
    add(meta,"split_a_inside",std::to_string(split.evidence.a_inside));
    add(meta,"split_b_inside",std::to_string(split.evidence.b_inside));
    add(meta,"split_sibling_overlap",std::to_string(split.evidence.sibling_overlap));
    const auto t=job.zoom_tile;add(meta,"tile",cv::format("%d,%d,%d,%d",t.x,t.y,t.w,t.h));
    if(job.zoom_input){
      add(meta,"scale",std::to_string(job.zoom_input->info.scale));
      add(meta,"padding",cv::format("%.2f,%.2f",job.zoom_input->info.pad_x,job.zoom_input->info.pad_y));
    }
    add(meta,"b132_discovery_pose_ready",job.discovery_pose_ready?"true":"false");
    add(meta,"b132_discovery_pose_count",std::to_string(job.discovery_pose.size()));
    add(meta,"b132_discovery_proposal",job.proposal_reason);
    add(meta,"global_pose",std::to_string(job.zoom_global_pose));add(meta,"global_seg",std::to_string(global_seg));
    add(meta,"pose_raw",std::to_string(job.zoom_pose_raw));add(meta,"seg_raw",std::to_string(job.zoom_seg_raw));
    add(meta,"pose_kept",std::to_string(job.zoom_pose.size()));add(meta,"seg_kept",std::to_string(job.zoom_seg.size()));
    add(meta,"pose_reason",job.zoom_pose_reason);add(meta,"seg_reason",job.zoom_seg_reason);add(meta,"merge_reason",merge_reason);
    add(meta,"b132_pose_top_attempted",std::to_string(job.pose_top_attempted));
    add(meta,"b132_pose_top_added",std::to_string(job.pose_top_added));
    add(meta,"b132_pose_top_replaced",std::to_string(job.pose_top_replaced));
    add(meta,"b132_pose_top_duplicate_preserved",std::to_string(job.pose_top_duplicate_preserved));
    add(meta,"b132_top_candidate_count",std::to_string(job.roi_top_candidates.size()));
    add(meta,"b132_crop_top_added",std::to_string(job.crop_top_added));
    add(meta,"b132_top_search",job.crop_top_search?"true":"false");
    add(meta,"novel_pairs",std::to_string(add_s.size()));add(meta,"added",std::to_string(job.zoom_added));
    add(meta,"preprocess_ms",std::to_string(job.zoom_pre_ms));add(meta,"detect_ms",std::to_string(job.zoom_pose_ms));
    add(meta,"seg_ms",std::to_string(job.zoom_seg_ms));add(meta,"merge_ms",std::to_string((steadyNs()-start)*1e-6));
    add(meta,"pose_gpu_wait_ms",std::to_string(job.zoom_pose_wait));add(meta,"seg_gpu_wait_ms",std::to_string(job.zoom_seg_wait));
    add(meta,"age_ms",std::to_string((now().nanoseconds()-job.stamp_ns)*1e-6));
    trace.status.push_back(std::move(meta));
    const auto row=[&](const char* name,size_t i,const nvwa::PoseBox& b,const std::string& decision){
      Status r;r.name=name;
      add(r,"sequence",std::to_string(job.sequence));add(r,"index",std::to_string(i));
      add(r,"class",std::to_string(b.class_id));add(r,"score",std::to_string(b.score));
      add(r,"box",cv::format("%.2f,%.2f,%.2f,%.2f",b.x1,b.y1,b.x2,b.y2));add(r,"decision",decision);
      trace.status.push_back(std::move(r));
    };
    for(size_t i=0;i<job.zoom_pose.size();++i)row("b128/zoom/pose",i,job.zoom_pose[i],i<job.pose_top_reasons.size()?job.pose_top_reasons[i]:"OBSERVED");
    for(size_t i=0;i<job.zoom_seg.size();++i)row("b128/zoom/seg",i,job.zoom_seg[i].box,decisions[i]);
    trace_pub_->publish(trace);
  }
  void runPose(Job& job) {
    const auto& image=*job.image;
    const auto begin=std::chrono::steady_clock::now();
    try {
      const auto remaining=max_age_ns_-(now().nanoseconds()-job.stamp_ns);
      if(remaining<=0) {
        ++pose_expired_;
        publishPoseStatus(image,Status::WARN,"EXPIRED_BEFORE_GPU_ADMISSION",0,job.sequence);
        return;
      }
      const auto raw=pose_engine_->infer(job.input->chw,std::max<int64_t>(1,remaining/1000000LL),
        "/tmp/nvwa_gpu0.pose.inference.lock");
      pose_gpu_ms_=pose_engine_->last_gpu_stream_ms.load();pose_wait_ms_=pose_engine_->last_gpu_wait_ms.load();
      const auto decode_begin=std::chrono::steady_clock::now();
      const nvwa::PoseTensorView view{raw.data(),pose_engine_->anchors,31,pose_engine_->channels_first};
      auto boxes=nvwa::decodeYolo11Pose(view,job.input->info,
        float(pose_conf_),float(iou_),100,observation_mode_=="legacy");
      pose_decode_ms_=std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-decode_begin).count();
      if(!fresh(job.stamp_ns)) {
        ++pose_expired_;
        publishPoseStatus(image,Status::WARN,"RESULT_EXPIRED",0,job.sequence);
        return;
      }
      if(observation_mode_!="legacy"){
        // Old pose-head keypoints are NOT R9 observations. Clear them before
        // association, rendering, or publication; never fall back silently.
        for(auto& b:boxes)b.keypoints={};
        job.pose_boxes=std::move(boxes);job.pose_ok=true;++pose_completed_;
        pose_wall_ms_=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
        return;
      }
      uint32_t index=0;
      for(const auto& b:boxes) {
        Keypoints out;out.header=image.header;
        out.class_id=static_cast<uint8_t>(b.class_id);
        out.detection_index=index++;
        out.frame_detection_count=static_cast<uint32_t>(boxes.size());
        out.confidence=b.score;
        out.bbox.x_offset=uint32_t(std::max(0.f,b.x1));
        out.bbox.y_offset=uint32_t(std::max(0.f,b.y1));
        out.bbox.width=uint32_t(std::max(0.f,b.x2-b.x1));
        out.bbox.height=uint32_t(std::max(0.f,b.y2-b.y1));
        for(int k=0;k<8;++k) {
          out.keypoints[k].x=b.keypoints[k].x;
          out.keypoints[k].y=b.keypoints[k].y;
          out.keypoint_confidence[k]=b.keypoints[k].confidence;
        }
        pose_pub_->publish(out);
      }
      ++pose_completed_;
      publishPoseStatus(image,boxes.empty()?Status::WARN:Status::OK,
        boxes.empty()?"NO_DETECTIONS":"DETECTIONS_READY",
        static_cast<uint32_t>(boxes.size()),job.sequence);
      if(collect_geometry_inputs_){job.pose_boxes=std::move(boxes);job.pose_ok=true;}
    } catch(const nvwa::GpuAdmissionTimeout&) {
      ++pose_errors_;
      publishPoseStatus(image,Status::WARN,"GPU_ADMISSION_TIMEOUT",0,job.sequence);
    } catch(const std::exception& e) {
      ++pose_errors_;
      publishPoseStatus(image,Status::ERROR,"POSE_INFERENCE_OR_DECODE_ERROR",0,job.sequence);
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Pose worker: %s",e.what());
    }
    pose_wall_ms_=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-begin).count();
  }
  void runSeg(Job& job) {
    const auto& image=*job.image;
    const auto begin=std::chrono::steady_clock::now();
    try {
      const auto remaining=max_age_ns_-(now().nanoseconds()-job.stamp_ns);
      if(remaining<=0) {
        ++seg_expired_;
        publishSegInvalid(image,"EXPIRED_BEFORE_GPU_ADMISSION");
        return;
      }
      const auto raw=seg_engine_->infer(job.input->chw,std::max<int64_t>(1,remaining/1000000LL),
        "/tmp/nvwa_gpu0.seg.inference.lock");
      seg_gpu_ms_=seg_engine_->lastGpuStreamMs();seg_wait_ms_=seg_engine_->lastGpuWaitMs();
      const auto decode_begin=std::chrono::steady_clock::now();
      auto result=seg_engine_->decode(raw,job.input->info,
        int(image.width),int(image.height),float(seg_conf_),float(iou_),
        collect_geometry_inputs_?nvwa::SegDecodePolicy::Preview:nvwa::SegDecodePolicy::Strict);
      seg_decode_ms_=std::chrono::duration<double,std::milli>(
        std::chrono::steady_clock::now()-decode_begin).count();
      // Keep low-confidence hypotheses separate from published Seg.
      const char* proposal_flag=std::getenv("B131_LOW_CONF_PROPOSALS");
      if(job.targeted()&&proposal_flag&&std::string(proposal_flag)=="1"&&
         seg_conf_>.30&&fresh(job.stamp_ns)){
        const auto begin_proposal=std::chrono::steady_clock::now();
        try{
          auto p=seg_engine_->decode(raw,job.input->info,int(image.width),int(image.height),
            .30f,float(iou_),nvwa::SegDecodePolicy::Preview,float(seg_conf_));
          job.far_proposal_decode=p.reason;
          job.far_proposals=std::move(p.instances);
        }catch(const std::exception&){
          job.far_proposal_decode="ERROR";
        }
        job.far_proposal_decode_ms=std::chrono::duration<double,std::milli>(
          std::chrono::steady_clock::now()-begin_proposal).count();
      }
      if(!fresh(job.stamp_ns)) {
        ++seg_expired_;
        publishSegInvalid(image,"RESULT_EXPIRED");
        return;
      }
      // The native preview consumes the decoded masks directly. Avoid scanning
      // and serializing full-resolution RLE masks when nobody subscribes.
      // Keep the existing wire contract for both DDS and intra-process users.
      if(seg_pub_->get_subscription_count()!=0 ||
         seg_pub_->get_intra_process_subscription_count()!=0) {
        // Preview-only masks cannot reach existing geometry consumers.
        if(!result.strict_rejection.empty())publishSegInvalid(image,result.strict_rejection);
        else publishSeg(job,result);
      } else {
        ++seg_no_subscriber_total_;
      }
      if(collect_geometry_inputs_){job.seg_frame=std::move(result);job.seg_ok=true;}
      ++seg_completed_;
    } catch(const nvwa::GpuAdmissionTimeout&) {
      ++seg_errors_;
      publishSegInvalid(image,"GPU_ADMISSION_TIMEOUT");
    } catch(const std::exception& e) {
      ++seg_errors_;
      publishSegInvalid(image,"SEG_INFERENCE_OR_DECODE_ERROR");
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Seg worker: %s",e.what());
    }
    seg_wall_ms_=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-begin).count();
  }
  void publishSegInvalid(const Image& image,const std::string& reason) {
    Array out;out.header=image.header;
    Status s;s.name="seg/frame";s.hardware_id=image.header.frame_id;
    s.level=Status::WARN;s.message=reason;
    add(s,"diagnostic_only","true");add(s,"pixel_grid","raw_color");
    add(s,"width",std::to_string(image.width));add(s,"height",std::to_string(image.height));
    add(s,"count","0");out.status.push_back(std::move(s));
    seg_pub_->publish(out);
  }
  void publishStats() {
    const auto now_steady=steadyNs();
    const auto received=received_.load();
    const auto intra=intra_received_.load();
    const auto elapsed=last_stats_ns_?double(now_steady-last_stats_ns_)*1e-9:0.;
    const auto input_rate=elapsed>0?double(received-last_received_)/elapsed:0.;
    const auto intra_rate=elapsed>0?double(intra-last_intra_)/elapsed:0.;
    last_intra_=intra;
    const auto paired=paired_frames_.load();
    const auto pose_done=pose_completed_.load();
    const auto seg_done=seg_completed_.load();
    const auto paired_rate=elapsed>0?double(paired-last_paired_)/elapsed:0.;
    const auto pose_rate=elapsed>0?double(pose_done-last_pose_completed_)/elapsed:0.;
    const auto seg_rate=elapsed>0?double(seg_done-last_seg_completed_)/elapsed:0.;
    const auto ready=roi_completed_.load();
    const auto ready_rate=elapsed>0?double(ready-last_roi_completed_)/elapsed:0.;
    if(aux_&&elapsed>0)aux_->boxRate(observation_mode_=="legacy"?
      std::min({input_rate,pose_rate,seg_rate}):std::min({input_rate,pose_rate,seg_rate,ready_rate}));
    last_stats_ns_=now_steady;last_received_=received;last_paired_=paired;
    last_pose_completed_=pose_done;last_seg_completed_=seg_done;
    Array out;out.header.stamp=now();
    Status s;s.name="br_tensorrt_box_pipeline";s.hardware_id="wrist_color_optical_frame";
    s.level=Status::OK;s.message="PAIRED_POSE_SEG_PIPELINE";
    auto put=[&](const std::string& k,const auto& v){add(s,k,std::to_string(v));};
    camera_fps_.store(input_rate);paired_fps_.store(paired_rate);
    put("camera_input_fps",input_rate);put("paired_dispatch_fps",paired_rate);
    put("intra_process_fps",intra_rate);put("intra_process_frames_total",intra);
    put("pose_completed_fps",pose_rate);put("seg_completed_fps",seg_rate);
    add(s,"observation_mode",observation_mode_);
    const auto roi_done=roi_completed_.load();
    put("r9_ready_fps",elapsed>0?double(roi_done-last_roi_completed_)/elapsed:0.);
    last_roi_completed_=roi_done;
    put("r9_ready_total",roi_done);put("r9_dropped_total",roi_dropped_.load());
    put("r9_expired_total",roi_expired_.load());put("r9_errors_total",roi_errors_.load());
    put("r9_admission_timeout_total",roi_admission_timeout_.load());
    put("r9_matched_total",roi_matched_.load());put("r9_processed_total",roi_processed_.load());
    put("r9_valid_total",roi_valid_.load());put("r9_batches_total",roi_batches_.load());
    put("r9_wall_ms",roi_ms_.load());put("r9_infer_wall_ms",roi_infer_ms_.load());put("r9_gpu_wait_ms",roi_wait_ms_.load());
    const auto rendered=render_completed_.load();
    render_fps_.store(elapsed>0?double(rendered-last_rendered_)/elapsed:0.);
    put("render_fps",render_fps_.load());
    last_rendered_=rendered;
    put("render_dropped_total",render_dropped_.load());put("render_errors_total",render_errors_.load());
    put("preview_busy_total",preview_busy_.load());
     put("geometry_refresh_published_total",geometry_refresh_published_.load());
    if(optical_raw_shm_){put("raw_preview_written",optical_raw_shm_->written());put("raw_preview_dropped",optical_raw_shm_->dropped());put("raw_preview_errors",optical_raw_shm_->errors());}
    put("depth_preview_ms",depth_preview_ms_.load());
    const auto geo_done=geometry_completed_.load();
    geometry_fps_=elapsed>0?double(geo_done-last_geometry_completed_)/elapsed:0.;
    last_geometry_completed_=geo_done;
    put("geometry_fps",geometry_fps_.load());
    put("geometry_completed_total",geo_done);
    put("geometry_enabled",depth_preview_?1:0);put("render_enabled",render_enabled_?1:0);
    put("geometry_enqueued_total",geometry_enqueued_.load());put("geometry_gate_skipped_total",geometry_gate_skipped_.load());
    put("geometry_rate_gate_skipped_total",geometry_rate_gate_skipped_.load());
    put("geometry_stale_gate_skipped_total",geometry_stale_gate_skipped_.load());
    put("geometry_skipped_total",geometry_skipped_.load());
    put("geometry_expired_total",geometry_expired_.load());
    put("geometry_errors_total",geometry_errors_.load());
    put("calibration_epoch",calibration_epoch_->load());put("geometry_calibration_changed_total",geometry_calibration_changed_.load());
    put("seg_no_subscriber_total",seg_no_subscriber_total_.load());
    put("input_frames_total",received);put("paired_frames_total",paired);
    put("overwritten_pending_frames_total",overwritten_.load());
    put("invalid_frames_total",invalid_frames_.load());
    put("expired_before_dispatch_total",expired_before_dispatch_.load());
    put("preprocess_errors_total",preprocess_errors_.load());
    put("pose_completed_total",pose_completed_.load());put("seg_completed_total",seg_completed_.load());
    put("pose_expired_total",pose_expired_.load());put("seg_expired_total",seg_expired_.load());
    put("pose_errors_total",pose_errors_.load());put("seg_errors_total",seg_errors_.load());
    put("preprocess_ms",preprocess_ms_.load());put("pose_gpu_ms",pose_gpu_ms_.load());
    put("pose_decode_ms",pose_decode_ms_.load());put("pose_wall_ms",pose_wall_ms_.load());
    put("seg_gpu_ms",seg_gpu_ms_.load());put("pose_gpu_wait_ms",pose_wait_ms_.load());put("seg_gpu_wait_ms",seg_wait_ms_.load());put("seg_decode_ms",seg_decode_ms_.load());
    put("seg_wall_ms",seg_wall_ms_.load());put("paired_wall_ms",pipeline_ms_.load());
    std::optional<nvwa::LatencySummary> pre_summary,pose_summary,seg_summary;
    {
      std::lock_guard<std::mutex> metrics_lock(metrics_mutex_);
      pre_summary=preprocess_latency_.summary();
      pose_summary=pose_wall_latency_.summary();
      seg_summary=seg_wall_latency_.summary();
    }
    auto addSummary=[&](const std::string& prefix,
                        const std::optional<nvwa::LatencySummary>& value){
      if(!value)return;
      add(s,prefix+"_samples",std::to_string(value->samples));
      add(s,prefix+"_p50_ms",std::to_string(value->p50_ms));
      add(s,prefix+"_p95_ms",std::to_string(value->p95_ms));
      add(s,prefix+"_p99_ms",std::to_string(value->p99_ms));
      add(s,prefix+"_max_ms",std::to_string(value->max_ms));
    };
    addSummary("preprocess",pre_summary);
    addSummary("pose_wall",pose_summary);
    addSummary("seg_wall",seg_summary);
    out.status.push_back(std::move(s));stats_pub_->publish(out);
  }

  nvwa::PreviewClassStabilizer preview_class_stabilizer_;
  // Each filter has exactly one worker owner; never share mutable state.
  nvwa::PreviewDisplayKalman upper_pose_kalman_,lower_pose_kalman_,geometry_box_kalman_;
  nvwa::PreviewDisplayKalman b131_unverified_pose_kalman_,b131_unverified_seg_kalman_;
  nvwa::PreviewGeometryKalman geometry_display_kalman_;
  nvwa::B121TowerTracker b121_tracker_;
  bool b121_tracking_=false,b121_legacy_rigid_=false,b121_disable_missing_projection_=false,b121_full_box_debug_=false;
  nvwa::WeightedMaterialTracker weighted_tracker_;
  nvwa::GeometryFairOrder geometry_fair_;
  nvwa::FlipStabilizer flip_stabilizer_;
  nvwa::TrackFlipConsensus local_flip_stabilizer_;
  int last_published_flip_=-1,last_published_local_flip_=-1;
  std::unique_ptr<Engine> pose_engine_;
  std::unique_ptr<nvwa_trt::R9RoiEngine> roi_engine_;
  std::string observation_mode_="legacy";
  std::condition_variable roi_cv_;
  std::shared_ptr<Job> roi_pending_; // latest-only; protected by mutex_
  std::thread roi_worker_;
  std::atomic<uint64_t> roi_completed_{0},roi_dropped_{0},roi_expired_{0},roi_errors_{0},
    roi_matched_{0},roi_processed_{0},roi_valid_{0},roi_batches_{0},roi_admission_timeout_{0};
  std::atomic<double> roi_ms_{0},roi_infer_ms_{0},roi_wait_ms_{0};
  uint64_t last_roi_completed_=0;
  std::unique_ptr<nvwa_trt::SegEngine> seg_engine_;
  double pose_conf_=.5,seg_conf_=.5,iou_=.5;
  int64_t max_age_ns_=250000000;
  std::mutex mutex_;
  std::mutex metrics_mutex_;
  nvwa::InferenceLatency preprocess_latency_,pose_wall_latency_,seg_wall_latency_;
  std::condition_variable dispatch_cv_,pose_cv_,seg_cv_,render_cv_;
  bool stopping_=false,pose_busy_=false,seg_busy_=false;
  Image::ConstSharedPtr pending_;
  int64_t pending_rx_steady_ns_=0,pending_rx_ros_ns_=0; // under mutex_
  std::shared_ptr<Job> pose_job_,seg_job_,render_pending_;
   bool geometry_refresh_pending_=false; // under mutex_
   std::atomic<uint64_t> geometry_refresh_published_{0};
  uint64_t sequence_=0;
  std::thread dispatcher_,pose_worker_,seg_worker_,render_worker_;
  std::atomic<uint64_t> render_completed_{0},render_dropped_{0},render_errors_{0};
  uint64_t last_rendered_=0;
  std::atomic<uint64_t> received_{0},overwritten_{0},invalid_frames_{0},intra_received_{0};
  std::atomic<uint64_t> expired_before_dispatch_{0},preprocess_errors_{0};
  std::atomic<uint64_t> paired_frames_{0},pose_completed_{0},seg_completed_{0};
  std::atomic<uint64_t> pose_expired_{0},seg_expired_{0},pose_errors_{0},seg_errors_{0};
  std::atomic<double> preprocess_ms_{0},pose_gpu_ms_{0},pose_decode_ms_{0},pose_wall_ms_{0};
  std::atomic<double> pose_wait_ms_{0},seg_wait_ms_{0};
  std::atomic<double> seg_gpu_ms_{0},seg_decode_ms_{0},seg_wall_ms_{0},pipeline_ms_{0};
  int64_t last_stats_ns_=0;
  uint64_t last_received_=0,last_paired_=0,last_pose_completed_=0,last_seg_completed_=0,last_intra_=0;
  rclcpp::CallbackGroup::SharedPtr image_group_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
  // B129 temporal stabiliser state; per object, across frames.
  nvwa::TowerTracker b129_tracker_;
  nvwa::ImageStabilizer b129_outline_filter_;
  bool b129_track_on_=true;
  size_t b129_track_new_=0,b129_track_confirmed_=0,b129_track_coasted_=0;
  size_t b129_coast_marked_=0,b129_coast_outrange_=0,b129_coast_lost_=0;
  std::atomic<size_t> zoom_prepared_{0};
  rclcpp::Publisher<Keypoints>::SharedPtr pose_pub_;
  rclcpp::Publisher<Array>::SharedPtr pose_status_pub_,seg_pub_,stats_pub_;
  rclcpp::Publisher<Image>::SharedPtr debug_pub_,preview_pub_,replay_geometry_pub_;
  bool render_enabled_=false,depth_preview_=false,level_assumed_=false,split_assumed_=false;
  bool rigid_depth_track_=false,joint_top_enabled_=false,display_kalman_enabled_=true,jitter_audit_enabled_=false;
  bool preview_output_enabled_=true,collect_geometry_inputs_=false;
  struct FlipAxisHistory {Eigen::Vector3d axis;std::string frame;int hits;int64_t stamp;Eigen::Vector3d selected=Eigen::Vector3d::Zero();};
  std::string last_flip_plan_key_;
  std::map<uint64_t,FlipAxisHistory> flip_axes_;
  std::string gravity_frame_,flip_base_frame_,flip_target_="RED_UP";bool flip_preferred_y_=false,track_use_odom_=true;
  bool use_imu_gravity_=false,imu_accel_calibrated_=false;
  std::mutex imu_mutex_;
  nvwa::PreviewImuGravity imu_gravity_;
  rclcpp::CallbackGroup::SharedPtr imu_group_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  std::shared_ptr<tf2_ros::Buffer> flip_tf_;
  std::shared_ptr<tf2_ros::TransformListener> flip_listener_;
  rclcpp::Publisher<Array>::SharedPtr task_pub_,jitter_pub_,trace_pub_;
  int64_t next_task_ns_=0;
  std::mutex depth_mutex_;
  std::shared_ptr<std::atomic<uint64_t>> calibration_epoch_=std::make_shared<std::atomic<uint64_t>>(0);
  sensor_msgs::msg::CameraInfo::ConstSharedPtr latest_calibration_;
  int64_t latest_info_stamp_=0,calibration_since_ns_=0;
  std::atomic<uint64_t> geometry_calibration_changed_{0};
  nvwa::AcquisitionCache<Image::ConstSharedPtr> depths_{8};
  nvwa::AcquisitionCache<sensor_msgs::msg::CameraInfo::ConstSharedPtr> infos_{8};
  int64_t rgbd_sync_ns_=12000000LL;
  int64_t next_recovery_ns_=0;
  size_t recovery_roi_cursor_=0;
  rclcpp::CallbackGroup::SharedPtr depth_group_;
  rclcpp::Subscription<Image>::SharedPtr depth_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  std::atomic<double> depth_preview_ms_{0};
  std::mutex geometry_mutex_;
  std::condition_variable geometry_cv_;
  bool geometry_stop_=false;
  std::shared_ptr<Job> geometry_pending_;
  std::optional<GeometrySnapshot> geometry_snapshot_;
  std::thread geometry_worker_;
  bool b123_shadow_=false,b123_order_defined_=false,b123_stop_=false,b123_edge_shadow_=false;
  std::string b123_loaded_sha_,b123_expected_sha_;
  std::mutex b123_mutex_;
  std::condition_variable b123_cv_;
  std::deque<B123ShadowJob> b123_pending_;
  std::thread b123_worker_;
  int64_t last_geometry_stamp_ns_=0; // acquisition cadence, under mutex_
  uint64_t last_geometry_completed_=0;
  std::atomic<double> geometry_fps_{0},camera_fps_{0},paired_fps_{0},render_fps_{0};
  std::atomic<uint64_t> geometry_enqueued_{0},geometry_gate_skipped_{0};
  std::atomic<uint64_t> geometry_rate_gate_skipped_{0},geometry_stale_gate_skipped_{0};
  std::atomic<uint64_t> geometry_completed_{0},geometry_skipped_{0},geometry_expired_{0},geometry_errors_{0};
  std::unique_ptr<nvwa_trt::PreviewShm> preview_shm_;
  std::unique_ptr<b54::RawPreviewProducer> optical_raw_shm_;
  std::unique_ptr<b54aux::Worker> aux_;
  std::atomic<uint64_t> preview_busy_{0},seg_no_subscriber_total_{0};
  rclcpp::TimerBase::SharedPtr stats_timer_;
  rclcpp::Publisher<Array>::SharedPtr replay_ack_pub_;
  rclcpp::TimerBase::SharedPtr replay_clock_timer_;
  // Accessed only by the timer in the default mutually exclusive group.
  int64_t replay_last_clock_ack_ns_=0;
};

#ifdef B53_COMPONENT_BUILD
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(BoxPipeline)
#else
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  try {
    auto node=std::make_shared<BoxPipeline>();
    rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(),2);
    executor.add_node(node);
    executor.spin();
  } catch(const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("br_tensorrt_box_pipeline"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
#endif

