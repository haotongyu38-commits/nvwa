#include "trt_runtime.hpp"
#include <nvwa_interfaces/msg/cuboid_keypoints.hpp>
using nvwa_trt::Engine;
using nvwa_trt::preprocess;
class TensorRTPoseNode final : public rclcpp::Node {
public:
  TensorRTPoseNode():Node("br_tensorrt_pose") {
    const auto path=declare_parameter<std::string>("engine_path","");
    const auto topic=declare_parameter<std::string>("image_topic","/br/camera/color/image_raw");
    threshold_=declare_parameter<double>("confidence",.55);
    iou_=declare_parameter<double>("nms_iou",.5);
    if(!std::isfinite(threshold_)||threshold_<=0||threshold_>1||!std::isfinite(iou_)||iou_<=0||iou_>=1)throw std::invalid_argument("Invalid pose thresholds");
    if(path.empty())throw std::runtime_error("engine_path must be an existing TensorRT 10 engine");
    engine_=std::make_unique<Engine>(path);
    check_only_=declare_parameter<bool>("check_model_only",false);
    if(check_only_){nvwa_trt::selfCheck(*engine_,declare_parameter<int>("model_check_runs",20));return;}
    publisher_=create_publisher<nvwa_interfaces::msg::CuboidKeypoints>(
      "/br/vision/cuboid_keypoints",10);
    subscriber_=create_subscription<sensor_msgs::msg::Image>(
      topic,rclcpp::SensorDataQoS().keep_last(1),
      [this](sensor_msgs::msg::Image::ConstSharedPtr image){
        try {
          auto input=preprocess(*image,engine_->width,engine_->height);
          auto raw=engine_->infer(input.chw);
          const nvwa::PoseTensorView view{raw.data(),engine_->anchors,31,engine_->channels_first};
          auto boxes=nvwa::decodeYolo11Pose(view,input.info,
              float(threshold_),float(iou_),100);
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
        } catch(const std::exception& e){
          RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Inference rejected: %s",e.what());
        }
      });
    RCLCPP_INFO(get_logger(),"TensorRT 10 Pose engine loaded, raw output = 31x%zu",engine_->anchors);
  }
public:
  bool checkOnly()const{return check_only_;}
private:
  bool check_only_=false;
  double threshold_,iou_;
  std::unique_ptr<Engine> engine_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscriber_;
  rclcpp::Publisher<nvwa_interfaces::msg::CuboidKeypoints>::SharedPtr publisher_;
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);
  try{auto n=std::make_shared<TensorRTPoseNode>();if(!n->checkOnly())rclcpp::spin(n);}
  catch(const std::exception& e){std::cerr<<e.what()<<"\n";rclcpp::shutdown();return 1;}
  rclcpp::shutdown();return 0;
}
