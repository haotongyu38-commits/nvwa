#include "trt_runtime.hpp"
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <nvwa_common/latest_camera_frame_queue.hpp>
#include <nvwa_common/frame_age_gate.hpp>
#include <nvwa_common/inference_latency.hpp>
#include <set>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

using Image=sensor_msgs::msg::Image;
using Keypoints=nvwa_interfaces::msg::CuboidKeypoints;
using nvwa_trt::Engine;
using nvwa_trt::preprocess;

class TensorRTPoseNode final : public rclcpp::Node {
public:
  TensorRTPoseNode():Node("br_tensorrt_pose") {
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto topic=declare_parameter<std::string>("image_topic","/br/camera/color/image_raw");
    const auto topics=declare_parameter<std::vector<std::string>>("image_topics",std::vector<std::string>{});
    const auto frames=declare_parameter<std::vector<std::string>>("optical_frames",std::vector<std::string>{});
    if(topics.size()!=frames.size()||topics.size()>16||
       std::set<std::string>(topics.begin(),topics.end()).size()!=topics.size()||
       std::set<std::string>(frames.begin(),frames.end()).size()!=frames.size())
      throw std::invalid_argument("Explicit one-to-one camera topic/frame list required");
    for(size_t i=0;i<topics.size();++i)
      if(topics[i].rfind("/br/",0)!=0||frames[i].empty())
        throw std::invalid_argument("Only local BR camera topics and explicit optical frames");
    threshold_=declare_parameter<double>("confidence",.55);
    iou_=declare_parameter<double>("nms_iou",.5);
    max_inference_age_s_=declare_parameter<double>("max_inference_age_s",.15);
    if(!std::isfinite(threshold_)||threshold_<=0||threshold_>1||!std::isfinite(iou_)||iou_<=0||iou_>=1||
       !std::isfinite(max_inference_age_s_)||max_inference_age_s_<=0||max_inference_age_s_>1.)
      throw std::invalid_argument("Invalid pose thresholds or inference age");
    if(path.empty())throw std::runtime_error("engine_path must be an existing TensorRT 10 engine");
    engine_=std::make_unique<Engine>(path,31,false,"pose");
    check_only_=declare_parameter<bool>("check_model_only",false);
    if(check_only_){nvwa_trt::selfCheck(*engine_,declare_parameter<int>("model_check_runs",20));return;}
    publisher_=create_publisher<Keypoints>("/br/vision/cuboid_keypoints",10);
    frame_status_publisher_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/diagnostics/cuboid_frame_status",10);
    stats_publisher_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/diagnostics/cuboid_inference_stats",10);
    if(topics.empty()){
      // Compatibility path for the existing multiplexed camera topic.
      subscribers_.push_back(create_subscription<Image>(topic,rclcpp::SensorDataQoS().keep_last(1),
        [this](Image::ConstSharedPtr image){enqueue(std::move(image));}));
    }else for(size_t i=0;i<topics.size();++i){
      subscribers_.push_back(create_subscription<Image>(topics[i],rclcpp::SensorDataQoS().keep_last(1),
        [this,frame=frames[i]](Image::ConstSharedPtr image){
          if(image&&image->header.frame_id==frame)enqueue(std::move(image));
          else RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Camera topic/frame mismatch");
        }));
    }
    stats_timer_=create_wall_timer(std::chrono::seconds(1),[this]{publishStats();});
    worker_=std::thread([this]{workerLoop();});
    RCLCPP_INFO(get_logger(),"TensorRT 10 Pose engine loaded, raw output = 31x%zu; per-camera latest-only worker ready",
      engine_->anchors);
  }

  ~TensorRTPoseNode() override {
    stop_worker_.store(true);
    queue_cv_.notify_all();
    if(worker_.joinable())worker_.join();
  }
  bool checkOnly()const{return check_only_;}

private:
  struct RateBaseline {
    uint64_t received=0,selected=0;
    int64_t sample_steady_ns=0;
    double input_fps=0,inference_fps=0;
  };
  static int64_t steadyNs(){
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  int64_t ageLimitNs()const{return int64_t(std::llround(max_inference_age_s_*1e9));}
  void enqueue(Image::ConstSharedPtr image){
    if(!image)return;
    const auto camera_id=image->header.frame_id;
    const auto stamp_ns=int64_t(image->header.stamp.sec)*1000000000LL+image->header.stamp.nanosec;
    // Do not let future acquisitions poison the latest-frame replay watermark.
    const auto age=nvwa::classifyFrameAge(stamp_ns,now().nanoseconds(),ageLimitNs());
    if(camera_id.empty()||image->header.stamp.nanosec>=1000000000u||age!=nvwa::FrameAgeState::Fresh){
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,"Rejected invalid or aged input before queue");
      return;
    }
    bool accepted=false;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      accepted=frame_queue_.push(camera_id,stamp_ns,std::move(image));
    }
    if(accepted)queue_cv_.notify_one();
    else RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),3000,
      "Rejected empty, stale or over-capacity camera frame");
  }
  void workerLoop(){
    while(!stop_worker_.load()){
      std::optional<nvwa::LatestCameraFrameQueue<Image::ConstSharedPtr>::Selection> selected;
      {
        std::unique_lock<std::mutex> lock(queue_mutex_);
        queue_cv_.wait(lock,[this]{return stop_worker_.load()||!frame_queue_.empty();});
        if(stop_worker_.load())break;
        selected=frame_queue_.take();
      }
      if(selected)processImage(selected->payload);
    }
  }
  void processImage(const Image::ConstSharedPtr& image){
    if(!image)return;
    const auto sequence=++frame_sequences_[image->header.frame_id];
    auto publishFrameStatus=[&](uint8_t level,const std::string& message,uint32_t count){
      diagnostic_msgs::msg::DiagnosticArray out;out.header=image->header;
      diagnostic_msgs::msg::DiagnosticStatus s;
      s.name="br_tensorrt_pose/frame";s.hardware_id=image->header.frame_id;
      s.level=level;s.message=message;
      auto add=[&](const std::string& key,const std::string& value){
        diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=value;s.values.push_back(std::move(v));
      };
      add("frame_sequence",std::to_string(sequence));
      add("detection_count",std::to_string(count));
      add("inference_completed_ns",std::to_string(now().nanoseconds()));
      add("image_width",std::to_string(image->width));
      add("image_height",std::to_string(image->height));
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        const auto it=frame_queue_.stats().find(image->header.frame_id);
        if(it!=frame_queue_.stats().end()){
          add("input_frames_total",std::to_string(it->second.received));
          add("superseded_frames_total",std::to_string(it->second.superseded));
          add("worker_selected_frames_total",std::to_string(it->second.selected));
        }
        const auto completed=inference_completed_total_.find(image->header.frame_id);
        if(completed!=inference_completed_total_.end())
          add("inference_frames_total",std::to_string(completed->second));
      }
      out.status.push_back(std::move(s));frame_status_publisher_->publish(out);
    };
    const auto age_state=nvwa::classifyFrameAge(
      int64_t(image->header.stamp.sec)*1000000000LL+image->header.stamp.nanosec,
      now().nanoseconds(),int64_t(std::llround(max_inference_age_s_*1e9)));
    if(age_state!=nvwa::FrameAgeState::Fresh){
      const auto camera=image->header.frame_id;
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if(age_state==nvwa::FrameAgeState::Stale)++stale_age_drops_total_[camera];
        else if(age_state==nvwa::FrameAgeState::Future)++future_timestamp_drops_total_[camera];
      }
      if(age_state==nvwa::FrameAgeState::Stale)
        publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::WARN,"STALE_FRAME_REJECTED",0);
      else if(age_state==nvwa::FrameAgeState::Future)
        publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::ERROR,"FUTURE_FRAME_REJECTED",0);
      else
        publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::ERROR,"INVALID_FRAME_TIMESTAMP",0);
      return;
    }
    const auto inference_start=steadyNs();
    try{
      auto input=preprocess(*image,engine_->width,engine_->height);
      const auto stamp_ns=int64_t(image->header.stamp.sec)*1000000000LL+image->header.stamp.nanosec;
      const auto remaining_ns=ageLimitNs()-(now().nanoseconds()-stamp_ns);
      if(remaining_ns<=0){publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::WARN,"EXPIRED_BEFORE_GPU_ADMISSION",0);return;}
      auto raw=engine_->infer(input.chw,remaining_ns/1000000LL);
      const nvwa::PoseTensorView view{raw.data(),engine_->anchors,31,engine_->channels_first};
      auto boxes=nvwa::decodeYolo11Pose(view,input.info,float(threshold_),float(iou_),100);
      const auto after=nvwa::classifyFrameAge(
        int64_t(image->header.stamp.sec)*1000000000LL+image->header.stamp.nanosec,
        now().nanoseconds(),ageLimitNs());
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        latency_[image->header.frame_id].record(inference_start,steadyNs());
        if(after!=nvwa::FrameAgeState::Fresh)++expired_results_total_[image->header.frame_id];
      }
      if(after!=nvwa::FrameAgeState::Fresh){
        publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::WARN,"RESULT_EXPIRED",0);
        return;
      }
      uint32_t detection_index=0;
      for(const auto& b:boxes){
        Keypoints out;out.header=image->header;
        out.class_id=static_cast<uint8_t>(b.class_id);
        out.detection_index=detection_index++;
        out.frame_detection_count=static_cast<uint32_t>(boxes.size());
        out.confidence=b.score;
        out.bbox.x_offset=uint32_t(std::max(0.f,b.x1));
        out.bbox.y_offset=uint32_t(std::max(0.f,b.y1));
        out.bbox.width=uint32_t(std::max(0.f,b.x2-b.x1));
        out.bbox.height=uint32_t(std::max(0.f,b.y2-b.y1));
        for(int k=0;k<8;++k){
          out.keypoints[k].x=b.keypoints[k].x;
          out.keypoints[k].y=b.keypoints[k].y;
          out.keypoint_confidence[k]=b.keypoints[k].confidence;
        }
        publisher_->publish(out);
      }
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        detection_count_total_[image->header.frame_id]+=boxes.size();
        ++inference_completed_total_[image->header.frame_id];
        // Host publication call completion, not DDS arrival or downstream fusion.
        capture_to_publish_[image->header.frame_id].record(
          int64_t(image->header.stamp.sec)*1000000000LL+image->header.stamp.nanosec,now().nanoseconds());
      }
      publishFrameStatus(boxes.empty()?diagnostic_msgs::msg::DiagnosticStatus::WARN:
        diagnostic_msgs::msg::DiagnosticStatus::OK,
        boxes.empty()?"NO_DETECTIONS":"DETECTIONS_READY",static_cast<uint32_t>(boxes.size()));
    }catch(const nvwa::GpuAdmissionTimeout& e){
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        ++inference_completed_total_[image->header.frame_id];
      }
      publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::WARN,"GPU_ADMISSION_TIMEOUT",0);
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"GPU admission deadline: %s",e.what());
    }catch(const std::exception& e){
      {
        std::lock_guard<std::mutex> lock(queue_mutex_);
        ++inference_completed_total_[image->header.frame_id];
      }
      publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::ERROR,"INFERENCE_ERROR",0);
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Inference rejected: %s",e.what());
    }
  }
  void publishStats(){
    std::map<std::string,nvwa::LatestCameraFrameQueue<Image::ConstSharedPtr>::Stats> snapshot;
    std::map<std::string,uint64_t> detections,completed,stale_drops,future_drops,expired_results;
    std::map<std::string,nvwa::InferenceLatency> latency,capture;
    {
      std::lock_guard<std::mutex> lock(queue_mutex_);
      snapshot=frame_queue_.stats();
      detections=detection_count_total_;
      completed=inference_completed_total_;
      stale_drops=stale_age_drops_total_;
      future_drops=future_timestamp_drops_total_;
      expired_results=expired_results_total_;latency=latency_;capture=capture_to_publish_;
    }
    const auto steady=steadyNs();
    diagnostic_msgs::msg::DiagnosticArray out;out.header.stamp=now();
    for(const auto& item:snapshot){
      auto& rate=rate_baselines_[item.first];
      if(!rate.sample_steady_ns){
        rate.sample_steady_ns=steady;rate.received=item.second.received;rate.selected=completed[item.first];
      }else if(steady-rate.sample_steady_ns>=1000000000LL){
        const double elapsed=double(steady-rate.sample_steady_ns)*1e-9;
        rate.input_fps=double(item.second.received-rate.received)/elapsed;
        rate.inference_fps=double(completed[item.first]-rate.selected)/elapsed;
        rate.sample_steady_ns=steady;rate.received=item.second.received;rate.selected=completed[item.first];
      }
      diagnostic_msgs::msg::DiagnosticStatus s;
      s.name="br_tensorrt_pose/camera_stats";s.hardware_id=item.first;
      s.level=s.OK;s.message="RUNNING";
      auto add=[&](const std::string& key,const std::string& value){
        diagnostic_msgs::msg::KeyValue v;v.key=key;v.value=value;s.values.push_back(std::move(v));
      };
      add("input_frames_total",std::to_string(item.second.received));
      add("superseded_frames_total",std::to_string(item.second.superseded));
      add("stale_frames_rejected_total",std::to_string(item.second.stale_rejected));
      add("worker_selected_frames_total",std::to_string(item.second.selected));
      add("inference_frames_total",std::to_string(completed[item.first]));
      add("stale_age_drops_total",std::to_string(stale_drops[item.first]));
      add("future_timestamp_drops_total",std::to_string(future_drops[item.first]));
      add("keypoint_detections_total",std::to_string(detections[item.first]));
      add("expired_results_total",std::to_string(expired_results[item.first]));
      const auto measured=latency[item.first].summary();
      add("latency_samples",std::to_string(measured?measured->samples:0));
      if(measured){
        add("process_p50_ms",std::to_string(measured->p50_ms));
        add("process_p95_ms",std::to_string(measured->p95_ms));
        add("process_p99_ms",std::to_string(measured->p99_ms));
        add("process_max_ms",std::to_string(measured->max_ms));
      }
      const auto e2e=capture[item.first].summary();
      add("capture_to_publish_samples",std::to_string(e2e?e2e->samples:0));
      if(e2e){
        add("capture_to_publish_p50_ms",std::to_string(e2e->p50_ms));
        add("capture_to_publish_p95_ms",std::to_string(e2e->p95_ms));
        add("capture_to_publish_p99_ms",std::to_string(e2e->p99_ms));
      }
      add("input_fps",std::to_string(rate.input_fps));
      add("inference_fps",std::to_string(rate.inference_fps));
      add("gpu_admission_wait_last_ms",std::to_string(engine_->last_gpu_wait_ms.load()));
      add("gpu_stream_last_ms",std::to_string(engine_->last_gpu_stream_ms.load()));
      add("gpu_lock_hold_last_ms",std::to_string(engine_->last_gpu_lock_ms.load()));
      add("gpu_inference_total",std::to_string(engine_->gpu_inference_count.load()));
      add("gpu_free_after_load_bytes",std::to_string(engine_->gpu_free_after_bytes));
      add("gpu_total_bytes",std::to_string(engine_->gpu_total_bytes));
      out.status.push_back(std::move(s));
    }
    stats_publisher_->publish(out);
  }

  bool check_only_=false;
  double threshold_,iou_,max_inference_age_s_=.15;
  std::unique_ptr<Engine> engine_;
  std::map<std::string,uint64_t> frame_sequences_;
  nvwa::LatestCameraFrameQueue<Image::ConstSharedPtr> frame_queue_{16};
  std::mutex queue_mutex_;
  std::condition_variable queue_cv_;
  std::atomic<bool> stop_worker_{false};
  std::thread worker_;
  std::map<std::string,uint64_t> detection_count_total_,inference_completed_total_;
  std::map<std::string,uint64_t> stale_age_drops_total_,future_timestamp_drops_total_;
  std::map<std::string,RateBaseline> rate_baselines_;
  std::map<std::string,uint64_t> expired_results_total_;
  std::map<std::string,nvwa::InferenceLatency> latency_,capture_to_publish_;
  std::vector<rclcpp::Subscription<Image>::SharedPtr> subscribers_;
  rclcpp::Publisher<Keypoints>::SharedPtr publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr frame_status_publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr stats_publisher_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{auto n=std::make_shared<TensorRTPoseNode>();if(!n->checkOnly())rclcpp::spin(n);}
  catch(const std::exception& e){std::cerr<<e.what()<<"\n";rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
