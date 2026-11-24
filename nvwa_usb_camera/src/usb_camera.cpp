#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <stdexcept>
#include <string>

class UsbCamera final:public rclcpp::Node {
public:
  UsbCamera():Node("nvwa_usb_camera"){
    path_=declare_parameter<std::string>("device","");
    frame_=declare_parameter<std::string>("optical_frame","");
    image_topic_=declare_parameter<std::string>("image_topic","/tr/camera/image_raw");
    info_topic_=declare_parameter<std::string>("info_topic","/tr/camera/camera_info");
    fps_=declare_parameter<int>("fps",30);
    width_=declare_parameter<int>("width",640);
    height_=declare_parameter<int>("height",480);
    verified_=declare_parameter<bool>("calibration_verified",false);
    fx_=declare_parameter<double>("fx",0);
    fy_=declare_parameter<double>("fy",0);
    cx_=declare_parameter<double>("cx",0);
    cy_=declare_parameter<double>("cy",0);
    k1_=declare_parameter<double>("k1",0);
    k2_=declare_parameter<double>("k2",0);
    p1_=declare_parameter<double>("p1",0);
    p2_=declare_parameter<double>("p2",0);
    k3_=declare_parameter<double>("k3",0);
    if(path_.empty()||frame_.empty()||fps_<1||fps_>120||width_<1||height_<1)
      throw std::invalid_argument("USB device/frame/fps/resolution invalid");
    if(verified_ && (!std::isfinite(fx_)||!std::isfinite(fy_)||fx_<=0||fy_<=0||
       !std::isfinite(cx_)||!std::isfinite(cy_)))
      throw std::invalid_argument("calibrated intrinsics missing");
    pub_=create_publisher<sensor_msgs::msg::Image>(image_topic_,rclcpp::SensorDataQoS());
    info_pub_=create_publisher<sensor_msgs::msg::CameraInfo>(info_topic_,rclcpp::SensorDataQoS());
    timer_=create_wall_timer(std::chrono::milliseconds(std::max(1,1000/fps_)),
      [this](){capture();});
    RCLCPP_INFO(get_logger(),"USB camera %s to %s; calibrated=%s",
                path_.c_str(),image_topic_.c_str(),verified_?"true":"false");
  }
private:
  void capture(){
    if(!cap_.isOpened()){
      if(!cap_.open(path_,cv::CAP_V4L2)){
        RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,
          "USB camera unavailable: %s",path_.c_str());
        return;
      }
      cap_.set(cv::CAP_PROP_FRAME_WIDTH,width_);
      cap_.set(cv::CAP_PROP_FRAME_HEIGHT,height_);
      cap_.set(cv::CAP_PROP_FPS,fps_);
      cap_.set(cv::CAP_PROP_BUFFERSIZE,1);
    }
    cv::Mat frame;
    if(!cap_.read(frame)||frame.empty()){cap_.release();return;}
    if(frame.type()!=CV_8UC3)return;
    sensor_msgs::msg::Image msg;
    msg.header.stamp=now();msg.header.frame_id=frame_;
    msg.height=frame.rows;msg.width=frame.cols;
    msg.encoding="bgr8";msg.is_bigendian=false;msg.step=frame.cols*3;
    msg.data.resize(size_t(msg.step)*msg.height);
    for(int y=0;y<frame.rows;++y)
      std::memcpy(msg.data.data()+size_t(y)*msg.step,frame.ptr(y),msg.step);
    pub_->publish(msg);
    if(!verified_)return; // image is usable for 2D only; NO fake calibrated CameraInfo.
    if(frame.cols!=width_||frame.rows!=height_){
      RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),4000,
        "Actual USB resolution differs from intrinsics calibration; CameraInfo suppressed");
      return;
    }
    sensor_msgs::msg::CameraInfo info;
    info.header=msg.header;info.width=msg.width;info.height=msg.height;
    info.distortion_model="plumb_bob";
    info.d={k1_,k2_,p1_,p2_,k3_};
    info.k={fx_,0.,cx_,0.,fy_,cy_,0.,0.,1.};
    info.r={1.,0.,0.,0.,1.,0.,0.,0.,1.};
    info.p={fx_,0.,cx_,0.,0.,fy_,cy_,0.,0.,0.,1.,0.};
    info_pub_->publish(info);
  }
  std::string path_,frame_,image_topic_,info_topic_;
  int width_=640,height_=480,fps_=30;bool verified_=false;
  double fx_=0,fy_=0,cx_=0,cy_=0,k1_=0,k2_=0,p1_=0,p2_=0,k3_=0;
  cv::VideoCapture cap_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char**argv) {
  rclcpp::init(argc,argv);
  try{rclcpp::spin(std::make_shared<UsbCamera>());}
  catch(const std::exception& e){
    RCLCPP_FATAL(rclcpp::get_logger("usb_camera"),"%s",e.what());
    rclcpp::shutdown();return 1;
  }
  rclcpp::shutdown();return 0;
}
