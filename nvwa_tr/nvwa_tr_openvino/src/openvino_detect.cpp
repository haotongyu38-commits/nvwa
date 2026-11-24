#include <openvino/openvino.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nvwa_interfaces/msg/tr_detections.hpp>
#include <nvwa_interfaces/msg/tr_detection.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/dnn/dnn.hpp>
#include <algorithm>
#include <chrono>
#include <iostream>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

using Image=sensor_msgs::msg::Image;
using Detection=nvwa_interfaces::msg::TrDetection;
using Detections=nvwa_interfaces::msg::TrDetections;
class TrOpenVino : public rclcpp::Node {
public:
  TrOpenVino():Node("tr_openvino_detect"){
    const auto path=declare_parameter<std::string>("model_xml","");
    const auto device=declare_parameter<std::string>("device","CPU");
    const auto topic=declare_parameter<std::string>("image_topic","/tr/camera/image_raw");
    num_classes_=declare_parameter<int>("class_count",1);
    confidence_=declare_parameter<double>("confidence",0.60);
    iou_=declare_parameter<double>("nms_iou",0.50);
    if(device!="CPU")throw std::invalid_argument("TR requires Intel CPU inference");
    if(path.empty())throw std::invalid_argument("TR OpenVINO model_xml required");
    if(num_classes_<1||num_classes_>128||!std::isfinite(confidence_)||confidence_<=0||confidence_>1||
       !std::isfinite(iou_)||iou_<=0||iou_>=1)throw std::invalid_argument("invalid detector configuration");
    // No BR topics. TR never publishes motor/servo commands.
    ov::Core core;
    auto model=core.read_model(path);
    compiled_=core.compile_model(model,device);
    if(compiled_.inputs().size()!=1||compiled_.outputs().size()!=1)
      throw std::runtime_error("TR requires one raw input and one raw output");
    const auto in=compiled_.input();
    if(in.get_element_type()!=ov::element::f32)
      throw std::runtime_error("TR OpenVINO input must be float32; re-export without preprocessing");
    const auto shape=in.get_shape();
    if(shape.size()!=4||shape[0]!=1||shape[1]!=3||
       shape[2]<32||shape[3]<32||shape[2]>2048||shape[3]>2048)throw std::runtime_error("expected static NCHW [1,3,H,W]");
    h_=static_cast<int>(shape[2]);w_=static_cast<int>(shape[3]);
    request_=compiled_.create_infer_request();
    validateOutput(compiled_.output().get_element_type(),compiled_.output().get_shape());
    check_only_=declare_parameter<bool>("check_model_only",false);
    if(check_only_){selfCheck(declare_parameter<int>("model_check_runs",20));return;}
    out_pub_=create_publisher<Detections>("/tr/vision/detections",10);
    sub_=create_subscription<Image>(topic,rclcpp::SensorDataQoS().keep_last(1),
      [this](Image::ConstSharedPtr frame){process(*frame);});
    RCLCPP_INFO(get_logger(),"TR OpenVINO ready: %s device=%s input=%dx%d",
                path.c_str(),device.c_str(),w_,h_);
  }
public:
  bool checkOnly()const{return check_only_;}
private:
  size_t validateOutput(const ov::element::Type& type,const ov::Shape& shape)const{
    const size_t channels=4+num_classes_;
    if(type!=ov::element::f32||shape.size()!=3||shape[0]!=1)throw std::runtime_error("Expected raw float32 rank 3 output");
    const bool cf=shape[1]==channels,cl=shape[2]==channels;
    if(cf==cl)throw std::runtime_error("Missing or ambiguous raw Detect channel axis");
    const size_t n=cf?shape[2]:shape[1];
    if(!n||n>250000)throw std::runtime_error("Invalid anchor count");
    return n;
  }
  void selfCheck(int runs){
    if(runs<1||runs>200)throw std::invalid_argument("model_check_runs must be 1..200");
    std::vector<float> input(size_t(3)*w_*h_,114.f/255.f);
    ov::Tensor tensor(ov::element::f32,{1,3,size_t(h_),size_t(w_)},input.data());
    request_.set_input_tensor(tensor);
    auto run=[&]{
      request_.infer();const auto output=request_.get_output_tensor();
      validateOutput(output.get_element_type(),output.get_shape());
      const float* p=output.data<const float>();
      if(!std::all_of(p,p+output.get_size(),[](float v){return std::isfinite(v);}))throw std::runtime_error("Nonfinite model output");
    };
    for(int i=0;i<3;++i)run();
    std::vector<double> ms;
    for(int i=0;i<runs;++i){auto start=std::chrono::steady_clock::now();run();
      ms.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());}
    std::sort(ms.begin(),ms.end());
    std::cout<<"MODEL_CHECK_PASS OpenVINO CPU input="<<w_<<"x"<<h_<<" channels="<<4+num_classes_
      <<" runs="<<runs<<" p50_ms="<<ms[(ms.size()-1)/2]<<" p95_ms="<<ms[size_t(std::ceil(.95*ms.size()))-1]<<" max_ms="<<ms.back()<<"\n";
  }
  bool check_only_=false;
  void process(const Image& image) {
    if((image.encoding!="rgb8"&&image.encoding!="bgr8")||image.width==0||
       image.height==0||image.width>4096||image.height>4096||image.is_bigendian||image.step<3*image.width||
       image.data.size()<size_t(image.height)*image.step)return;
    try {
      cv::Mat raw(int(image.height),int(image.width),CV_8UC3,
                  const_cast<uint8_t*>(image.data.data()),image.step);
      cv::Mat bgr=image.encoding=="rgb8" ? cv::Mat() : raw;
      if(bgr.empty())cv::cvtColor(raw,bgr,cv::COLOR_RGB2BGR);
      // Letterbox preserving geometry; output coordinates mapped to original image.
      const float gain=std::min(float(w_)/bgr.cols,float(h_)/bgr.rows);
      const int rw=std::max(1,int(std::round(bgr.cols*gain)));
      const int rh=std::max(1,int(std::round(bgr.rows*gain)));
      const int dx=(w_-rw)/2,dy=(h_-rh)/2;
      cv::Mat scaled,canvas(h_,w_,CV_8UC3,cv::Scalar(114,114,114));
      cv::resize(bgr,scaled,cv::Size(rw,rh));
      scaled.copyTo(canvas(cv::Rect(dx,dy,rw,rh)));
      const size_t hw=size_t(w_)*h_;
      std::vector<float> input(hw*3);
      for(int y=0;y<h_;++y){
        const auto* row=canvas.ptr<cv::Vec3b>(y);
        for(int x=0;x<w_;++x){
          const size_t i=size_t(y)*w_+x;
          input[i]=row[x][2]/255.f;
          input[hw+i]=row[x][1]/255.f;
          input[2*hw+i]=row[x][0]/255.f;
        }
      }
      ov::Tensor tensor(ov::element::f32,{1,3,size_t(h_),size_t(w_)},input.data());
      request_.set_input_tensor(tensor);
      request_.infer();
      const auto output=request_.get_output_tensor();
      validateOutput(output.get_element_type(),output.get_shape());
      if(output.get_element_type()!=ov::element::f32)
        throw std::runtime_error("raw YOLO output must be float32");
      const auto shape=output.get_shape();
      if(shape.size()!=3||shape[0]!=1)
        throw std::runtime_error("unsupported output rank");
      const size_t channels=size_t(4+num_classes_);
      const bool cf=shape[1]==channels&&shape[2]>0;
      const bool cl=shape[2]==channels&&shape[1]>0;
      if(!cf&&!cl)throw std::runtime_error("expected raw YOLO11 Detect [1,4+nc,N] or [1,N,4+nc]; nms=False");
      const size_t anchors=cf?shape[2]:shape[1];
      if(anchors>250000)throw std::runtime_error("unreasonable anchor count");
      const float* predictions=output.data<const float>();
      auto element=[&](size_t k,size_t j){return cf?predictions[k*anchors+j]:predictions[j*channels+k];};
      std::vector<cv::Rect> boxes;
      std::vector<float> scores;
      std::vector<int> classes;
      for(size_t j=0;j<anchors;++j){
        int best=0;float prob=element(4,j);
        for(int c=1;c<num_classes_;++c){
          const float value=element(size_t(4+c),j);
          if(value>prob){prob=value;best=c;}
        }
        if(!std::isfinite(prob)||prob<confidence_||prob>1)continue;
        const float cx=element(0,j),cy=element(1,j),bw=element(2,j),bh=element(3,j);
        if(!std::isfinite(cx)||!std::isfinite(cy)||!std::isfinite(bw)||
           !std::isfinite(bh)||bw<=0||bh<=0)continue;
        const float left=(cx-bw/2-dx)/gain,top=(cy-bh/2-dy)/gain;
        const float right=(cx+bw/2-dx)/gain,bottom=(cy+bh/2-dy)/gain;
        if(!std::isfinite(left)||!std::isfinite(top)||!std::isfinite(right)||!std::isfinite(bottom))continue;
        const int x1=int(std::floor(std::clamp(left,0.f,float(image.width))));
        const int y1=int(std::floor(std::clamp(top,0.f,float(image.height))));
        const int x2=int(std::ceil(std::clamp(right,0.f,float(image.width))));
        const int y2=int(std::ceil(std::clamp(bottom,0.f,float(image.height))));
        if(x2<=x1||y2<=y1)continue;
        boxes.emplace_back(x1,y1,x2-x1,y2-y1);scores.push_back(prob);classes.push_back(best);
      }
      std::vector<int> selected;
      // Per-class NMS, not cross-class suppression.
      for(int cls=0;cls<num_classes_;++cls){
        std::vector<cv::Rect> local_boxes;
        std::vector<float> local_scores;
        std::vector<size_t> indices;
        for(size_t i=0;i<boxes.size();++i)if(classes[i]==cls){
          indices.push_back(i);local_boxes.push_back(boxes[i]);local_scores.push_back(scores[i]);
        }
        std::vector<int> kept;
        cv::dnn::NMSBoxes(local_boxes,local_scores,float(confidence_),float(iou_),kept);
        for(const int idx:kept)selected.push_back(int(indices[size_t(idx)]));
      }
      Detections msg;msg.header=image.header;msg.inference_backend="OPENVINO";
      for(int idx:selected){
        Detection d;d.class_id=static_cast<uint8_t>(classes[size_t(idx)]);
        d.confidence=scores[size_t(idx)];
        const auto& r=boxes[size_t(idx)];
        d.bbox.x_offset=r.x;d.bbox.y_offset=r.y;
        d.bbox.width=r.width;d.bbox.height=r.height;
        msg.detections.push_back(d);
      }
      out_pub_->publish(msg);
    }catch(const std::exception& e){
      RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),3000,
                             "TR OpenVINO inference failed: %s",e.what());
    }
  }
  int w_=0,h_=0,num_classes_=1;
  double confidence_=0.60,iou_=0.50;
  ov::CompiledModel compiled_;
  ov::InferRequest request_;
  rclcpp::Publisher<Detections>::SharedPtr out_pub_;
  rclcpp::Subscription<Image>::SharedPtr sub_;
};
int main(int argc,char**argv){
  rclcpp::init(argc,argv);
  try{auto n=std::make_shared<TrOpenVino>();if(!n->checkOnly())rclcpp::spin(n);}
  catch(const std::exception& e){
    RCLCPP_FATAL(rclcpp::get_logger("tr_openvino"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
