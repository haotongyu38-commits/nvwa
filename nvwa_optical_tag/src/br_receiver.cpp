#include "protocol.hpp"
#include <rclcpp/rclcpp.hpp>
#include <isaac_ros_apriltag_interfaces/msg/april_tag_detection_array.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <map>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <std_msgs/msg/header.hpp>
#include <tf2/LinearMath/Quaternion.h>
using namespace std::chrono_literals;
using Tags=isaac_ros_apriltag_interfaces::msg::AprilTagDetectionArray;
using Info=sensor_msgs::msg::CameraInfo;
using Diag=diagnostic_msgs::msg::DiagnosticArray;
using Clock=std::chrono::steady_clock;
static int64_t ns(const std_msgs::msg::Header& h){return int64_t(h.stamp.sec)*1000000000LL+h.stamp.nanosec;}
class Receiver final:public rclcpp::Node{
 std::string frame_;int width_,height_;double edge_;bool calibrated_;
 std::vector<int64_t> order_;
 std::map<int64_t,Info::ConstSharedPtr> infos_;Tags::ConstSharedPtr pending_;
 int64_t last_=0,matched_=0;Clock::time_point received_{},matched_wall_{};nvwa::optical::Consensus consensus_;
 bool active_=false;
 rclcpp::Subscription<Tags>::SharedPtr tags_;rclcpp::Subscription<Info>::SharedPtr info_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr strings_;
 rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr poses_;
 rclcpp::Publisher<Diag>::SharedPtr diagnostics_;
 rclcpp::TimerBase::SharedPtr timer_;
 bool fresh(int64_t s){const auto a=now().nanoseconds()-s;return s>0&&a>=0&&a<300000000LL;}
 void report(const std_msgs::msg::Header& h,const std::string& fixed,const std::string& dynamic,
   double dx=0.,double dy=0.,double rms=-1.){
  Diag a;a.header=h;diagnostic_msgs::msg::DiagnosticStatus s;s.name="br/optical_tag";s.hardware_id=frame_;
  s.level=(fixed=="POSE_VALID"||dynamic=="VALID")?0:1;s.message=dynamic;
  auto put=[&](const std::string& k,const std::string& v){diagnostic_msgs::msg::KeyValue q;q.key=k;q.value=v;s.values.push_back(q);};
  put("fixed",fixed);put("dynamic",dynamic);put("pixel_dx",std::to_string(dx));put("pixel_dy",std::to_string(dy));
  put("reprojection_px",std::to_string(rms));put("advisory_only","true");put("execution_authorized","false");
  a.status.push_back(s);diagnostics_->publish(a);
 }
 void stringOut(const std::optional<nvwa::optical::State>& s){
  std_msgs::msg::String o;o.data=s?nvwa::optical::payload(*s)+";VALID=1;ADVISORY=1":"STATE=UNKNOWN;VALID=0;ADVISORY=1";strings_->publish(o);
 }
 void invalid(const std::string& reason){
  consensus_.clear();pending_.reset();active_=false;matched_=0;stringOut({});std_msgs::msg::Header h;h.frame_id=frame_;h.stamp=now();report(h,reason,reason);
 }
 bool quad(const std::vector<cv::Point2f>& p)const{
  if(p.size()!=4)return false;
  for(size_t i=0;i<4;++i){const auto& q=p[i];if(!std::isfinite(q.x)||!std::isfinite(q.y)||q.x<1||q.y<1||q.x>=width_-1||q.y>=height_-1||cv::norm(q-p[(i+1)%4])<12)return false;}
  return cv::isContourConvex(p)&&std::abs(cv::contourArea(p))>=144.;
 }
 bool pose(const std::vector<cv::Point2f>& corners,const Info& info,const std_msgs::msg::Header& h,double& rms){
  if(!calibrated_)return false;
  cv::Mat K(3,3,CV_64F),D(1,int(info.d.size()),CV_64F);
  for(int i=0;i<9;++i)K.at<double>(i/3,i%3)=info.k[i];
  for(size_t i=0;i<info.d.size();++i)D.at<double>(0,int(i))=info.d[i];
  if(!cv::checkRange(K)||!cv::checkRange(D)||K.at<double>(0,0)<=0||K.at<double>(1,1)<=0||
    (info.distortion_model!="plumb_bob"&&info.distortion_model!="rational_polynomial")||
    (info.d.size()!=4&&info.d.size()!=5&&info.d.size()!=8&&info.d.size()!=12&&info.d.size()!=14))return false;
  double a=edge_/2;std::vector<cv::Point3f> obj{{float(-a),float(a),0},{float(a),float(a),0},{float(a),float(-a),0},{float(-a),float(-a),0}};
  std::vector<cv::Point2f> img;for(auto i:order_)img.push_back(corners[size_t(i)]);
  std::vector<cv::Mat> rv,tv;cv::solvePnPGeneric(obj,img,K,D,rv,tv,false,cv::SOLVEPNP_IPPE_SQUARE);
  std::vector<std::pair<double,size_t>> errors;
  for(size_t i=0;i<rv.size();++i){
    cv::Mat R;cv::Rodrigues(rv[i],R);bool front=true;
    for(const auto& p:obj)if(R.at<double>(2,0)*p.x+R.at<double>(2,1)*p.y+tv[i].at<double>(2)<=0)front=false;
    if(!front)continue;std::vector<cv::Point2f> projected;cv::projectPoints(obj,rv[i],tv[i],K,D,projected);
    double e=cv::norm(img,projected,cv::NORM_L2)/2.;if(std::isfinite(e))errors.emplace_back(e,i);
  }
  std::sort(errors.begin(),errors.end());if(errors.empty())return false;rms=errors[0].first;
  if(rms>2.||(errors.size()>1&&errors[1].first-rms<.2))return false;
  size_t i=errors[0].second;cv::Mat R;cv::Rodrigues(rv[i],R);
  tf2::Matrix3x3 m(R.at<double>(0,0),R.at<double>(0,1),R.at<double>(0,2),R.at<double>(1,0),R.at<double>(1,1),R.at<double>(1,2),R.at<double>(2,0),R.at<double>(2,1),R.at<double>(2,2));
  tf2::Quaternion q;m.getRotation(q);q.normalize();
  geometry_msgs::msg::PoseStamped p;p.header=h;p.pose.position.x=tv[i].at<double>(0);p.pose.position.y=tv[i].at<double>(1);p.pose.position.z=tv[i].at<double>(2);
  p.pose.orientation.x=q.x();p.pose.orientation.y=q.y();p.pose.orientation.z=q.z();p.pose.orientation.w=q.w();poses_->publish(p);return true;
 }
 void match(){
  if(!pending_)return;auto s=ns(pending_->header);auto it=infos_.find(s);
  if(!fresh(s)){invalid("EXPIRED");return;}if(it==infos_.end())return;
  auto msg=std::move(pending_);const auto& info=*it->second;matched_=s;matched_wall_=Clock::now();
  int fixed=0,dynamic=0,id=-1;std::vector<cv::Point2f> points;
  for(const auto& item:msg->detections){
   if(item.family!="tag36h11")continue;int tag=int(item.id);
   bool f=tag==nvwa::optical::fixed_id,d=nvwa::optical::decode(tag).has_value();if(!f&&!d)continue;
   std::vector<cv::Point2f> p;for(const auto& x:item.corners)p.emplace_back(x.x,x.y);
   if(f){++fixed;if(quad(p))points=p;else points.clear();}
   if(d){++dynamic;if(quad(p))id=tag;else id=-1;}
  }
  auto result=std::optional<nvwa::optical::State>{};
  if(dynamic==1&&id>=0){consensus_.observe(id,s);result=consensus_.current(now().nanoseconds());}
  else consensus_.clear();
  stringOut(result);
  std::string fs="NO_FIXED_TAG";double dx=0,dy=0,rms=-1;
  if(fixed==1&&points.size()==4){
    cv::Point2f c;for(auto p:points)c+=p;c*=.25f;dx=c.x-info.k[2];dy=c.y-info.k[5];fs="PIXEL_ONLY";
    try{if(pose(points,info,msg->header,rms))fs="POSE_VALID";else if(calibrated_)fs="POSE_AMBIGUOUS";}catch(const cv::Exception&){fs="POSE_INVALID";}
  }else if(fixed)fs="FIXED_AMBIGUOUS";
  report(msg->header,fs,result?"VALID":dynamic==1?"WAIT_HEARTBEAT_OR_CONSENSUS":"NO_UNIQUE_DYNAMIC_TAG",dx,dy,rms);
  active_=true;
 }
public:
 Receiver():Node("br_optical_receiver"){
  frame_=declare_parameter("optical_frame",std::string("camera"));width_=declare_parameter("image_width",320);height_=declare_parameter("image_height",240);
  edge_=declare_parameter("fixed_tag_edge_m",.12);calibrated_=declare_parameter("fixed_pose_calibrated",false);
  order_=declare_parameter<std::vector<int64_t>>("corner_order",std::vector<int64_t>{0,1,2,3});auto o=order_;std::sort(o.begin(),o.end());
  auto topic=declare_parameter("detections_topic",std::string("/tag_detections")),camera=declare_parameter("camera_info_topic",std::string("/camera_info"));
  if(frame_.empty()||width_<3||height_<3||!std::isfinite(edge_)||edge_<=0||o!=std::vector<int64_t>{0,1,2,3})throw std::runtime_error("invalid fixed tag configuration");
  strings_=create_publisher<std_msgs::msg::String>("/br/vision/optical_state_string",10);
  poses_=create_publisher<geometry_msgs::msg::PoseStamped>("/br/vision/tr_fixed_tag_pose",rclcpp::SensorDataQoS());
  diagnostics_=create_publisher<Diag>("/br/diagnostics/optical_tag",10);
  info_=create_subscription<Info>(camera,rclcpp::SensorDataQoS(),[this](Info::ConstSharedPtr m){
    auto s=ns(m->header);if(m->header.frame_id!=frame_||m->width!=unsigned(width_)||m->height!=unsigned(height_)||!fresh(s)||
    !std::all_of(m->k.begin(),m->k.end(),[](double x){return std::isfinite(x);})||m->k[0]<=0||m->k[4]<=0){infos_.clear();invalid("INVALID_CAMERA_INFO");return;}
    infos_[s]=m;while(infos_.size()>64)infos_.erase(infos_.begin());match();});
  tags_=create_subscription<Tags>(topic,rclcpp::SensorDataQoS(),[this](Tags::ConstSharedPtr m){
    auto s=ns(m->header);if(m->header.frame_id!=frame_||!fresh(s)||s<=last_){invalid("WRONG_FRAME_OR_STAMP");return;}
    last_=s;received_=Clock::now();if(m->detections.empty()){invalid("NO_TAG");return;}
    // A superseded unmatched acquisition is a missing evidence frame.
    if(pending_){consensus_.clear();stringOut({});}
    pending_=m;match();});
  timer_=create_wall_timer(20ms,[this]{
    if((active_||pending_)&&(!fresh(last_)||Clock::now()-received_>=300ms)){invalid("EXPIRED");return;}
    if(active_&&(!fresh(matched_)||Clock::now()-matched_wall_>=300ms)){
      invalid("MATCHED_CAMERA_INFO_EXPIRED");return;
    }
    if(pending_&&!active_&&Clock::now()-received_>=300ms)invalid("CAMERA_INFO_TIMEOUT");
  });
 }
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Receiver>());}catch(const std::exception& e){fprintf(stderr,"%s\n",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();}
