#include "trt_runtime.hpp"
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#include <map>
#include <cstdint>
#include <string>
#include <utility>
using nvwa_trt::Engine;
using nvwa_trt::preprocess;
class TensorRTPoseNode final : public rclcpp::Node {
public:
  TensorRTPoseNode():Node("br_tensorrt_pose") {
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto topic=declare_parameter<std::string>("image_topic","/br/camera/color/image_raw");
    threshold_=declare_parameter<double>("confidence",.55);
    iou_=declare_parameter<double>("nms_iou",.5);
    if(!std::isfinite(threshold_)||threshold_<=0||threshold_>1||!std::isfinite(iou_)||iou_<=0||iou_>=1)
      throw std::invalid_argument("Invalid pose thresholds");
    if(path.empty())throw std::runtime_error("engine_path must be an existing TensorRT 10 engine");
    engine_=std::make_unique<Engine>(path);
    check_only_=declare_parameter<bool>("check_model_only",false);
    if(check_only_){nvwa_trt::selfCheck(*engine_,declare_parameter<int>("model_check_runs",20));return;}
    publisher_=create_publisher<nvwa_interfaces::msg::CuboidKeypoints>("/br/vision/cuboid_keypoints",10);
    frame_status_publisher_=create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
      "/br/diagnostics/cuboid_frame_status",10);
    subscriber_=create_subscription<sensor_msgs::msg::Image>(
      topic,rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image){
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
          out.status.push_back(std::move(s));frame_status_publisher_->publish(out);
        };
        try {
          auto input=preprocess(*image,engine_->width,engine_->height);
          auto raw=engine_->infer(input.chw);
          const nvwa::PoseTensorView view{raw.data(),engine_->anchors,31,engine_->channels_first};
          auto boxes=nvwa::decodeYolo11Pose(view,input.info,float(threshold_),float(iou_),100);
          uint32_t detection_index=0;
          for(const auto& b:boxes){
            nvwa_interfaces::msg::CuboidKeypoints out;
            out.header=image->header;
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
          publishFrameStatus(boxes.empty()?diagnostic_msgs::msg::DiagnosticStatus::WARN:
            diagnostic_msgs::msg::DiagnosticStatus::OK,
            boxes.empty()?"NO_DETECTIONS":"DETECTIONS_READY",static_cast<uint32_t>(boxes.size()));
        } catch(const std::exception& e){
          publishFrameStatus(diagnostic_msgs::msg::DiagnosticStatus::ERROR,"INFERENCE_ERROR",0);
          RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Inference rejected: %s",e.what());
        }
      });
    RCLCPP_INFO(get_logger(),"TensorRT 10 Pose engine loaded, raw output = 31x%zu",engine_->anchors);
  }
  bool checkOnly()const{return check_only_;}
private:
  bool check_only_=false;
  double threshold_,iou_;
  std::unique_ptr<Engine> engine_;
  std::map<std::string,uint64_t> frame_sequences_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscriber_;
  rclcpp::Publisher<nvwa_interfaces::msg::CuboidKeypoints>::SharedPtr publisher_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr frame_status_publisher_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{auto n=std::make_shared<TensorRTPoseNode>();if(!n->checkOnly())rclcpp::spin(n);}
  catch(const std::exception& e){std::cerr<<e.what()<<"\n";rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
