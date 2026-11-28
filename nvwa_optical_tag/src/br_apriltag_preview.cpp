// Desktop preview only: never publishes control commands or calibrated poses.
#include "csv_demo.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <isaac_ros_apriltag_interfaces/msg/april_tag_detection_array.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <chrono>
#include <map>
#include <cmath>
#include <algorithm>
#include <limits>
#include <sstream>
#include <iomanip>
#include <thread>
#include <cstdio>
#include <std_msgs/msg/header.hpp>
using Image=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;
using Tags=isaac_ros_apriltag_interfaces::msg::AprilTagDetectionArray;
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
static int64_t stamp(const std_msgs::msg::Header& h){return int64_t(h.stamp.sec)*1000000000LL+h.stamp.nanosec;}
template<class M> struct Sample {typename M::ConstSharedPtr msg;Clock::time_point received;};
template<class M> using Cache=std::map<int64_t,Sample<M>>;
template<class M> static void store(Cache<M>& c,typename M::ConstSharedPtr m){
 const auto s=stamp(m->header);if(s<=0)return;c[s]={m,Clock::now()};while(c.size()>12)c.erase(c.begin());
}
static bool fresh(Clock::time_point t){return Clock::now()-t<300ms;}
static std::string fmt(double x,int digits=1){std::ostringstream s;s<<std::fixed<<std::setprecision(digits)<<x;return s.str();}
static cv::Point ip(cv::Point2f p){return {cvRound(p.x),cvRound(p.y)};}
static bool center(const std::vector<cv::Point2f>& p,cv::Point2f& c){
 if(p.size()!=4||!cv::isContourConvex(p)||std::abs(cv::contourArea(p))<144)return false;
 auto a=p[2]-p[0],b=p[3]-p[1],d=p[1]-p[0];double den=a.cross(b);
 if(std::abs(den)<1e-6)return false;double t=d.cross(b)/den,u=d.cross(a)/den;
 if(t<0||t>1||u<0||u>1)return false;c=p[0]+a*float(t);return true;
}
struct Range {bool ok=false,ambiguous=false;double z=0,d=0,rms=0;};
static Range pnp(std::vector<cv::Point2f> pts,const Info& info,double edge){
 Range result;
 if(info.distortion_model!="plumb_bob"&&info.distortion_model!="rational_polynomial")return result;
 if(info.d.size()!=4&&info.d.size()!=5&&info.d.size()!=8&&info.d.size()!=12&&info.d.size()!=14)return result;
 cv::Mat K(3,3,CV_64F),D(1,int(info.d.size()),CV_64F);
 for(int i=0;i<9;++i)K.at<double>(i/3,i%3)=info.k[i];
 for(size_t i=0;i<info.d.size();++i)D.at<double>(0,int(i))=info.d[i];
 if(!cv::checkRange(K)||!cv::checkRange(D)||info.k[0]<=0||info.k[4]<=0)return result;
 float a=float(edge/2);
 // IPPE square uses cyclic corners; cyclic shifts/reversals only change the
 // square's coordinate orientation, not its center or distance.
 std::vector<cv::Point3f> obj{{-a,a,0},{a,a,0},{a,-a,0},{-a,-a,0}};
 std::vector<cv::Mat> rv,tv;std::vector<Range> candidates;
 try{
  cv::solvePnPGeneric(obj,pts,K,D,rv,tv,false,cv::SOLVEPNP_IPPE_SQUARE);
  for(size_t i=0;i<rv.size()&&i<tv.size();++i){
   cv::Mat R;cv::Rodrigues(rv[i],R);double z=tv[i].at<double>(2);
   if(!cv::checkRange(R)||!cv::checkRange(tv[i])||z<=0)continue;
   bool front=true;for(const auto& p:obj)if(R.at<double>(2,0)*p.x+R.at<double>(2,1)*p.y+z<=0)front=false;
   if(!front)continue;std::vector<cv::Point2f> projected;cv::projectPoints(obj,rv[i],tv[i],K,D,projected);
   double rms=cv::norm(pts,projected,cv::NORM_L2)/2.;
   if(std::isfinite(rms))candidates.push_back({true,false,z,cv::norm(tv[i]),rms});
  }
 }catch(const cv::Exception&){return result;}
 std::sort(candidates.begin(),candidates.end(),[](const Range& x,const Range& y){return x.rms<y.rms;});
 if(candidates.empty()||candidates[0].rms>2.)return result;
 result=candidates[0];result.ambiguous=candidates.size()>1&&candidates[1].rms-result.rms<.2;
 return result;
}
class Preview final:public rclcpp::Node{
 Cache<Image> images_;Cache<Info> infos_;Cache<Tags> tags_;
 rclcpp::Subscription<Image>::SharedPtr image_sub_;rclcpp::Subscription<Info>::SharedPtr info_sub_;rclcpp::Subscription<Tags>::SharedPtr tag_sub_;
 std::vector<nvwa::optical::CsvEntry> csv_;double edge_;bool measured_;int width_;
 static constexpr const char* window_="BR - AprilTag Live";
 const cv::Scalar fixed_{50,230,50},dynamic_{0,190,255},white_{245,245,245};
 static cv::Mat bgr(const Image& m){
  int channels=m.encoding=="mono8"?1:(m.encoding=="rgb8"||m.encoding=="bgr8"?3:0);
  if(!channels||!m.width||!m.height||size_t(m.step)<size_t(m.width)*channels||m.data.size()<size_t(m.step)*m.height)return {};
  cv::Mat raw(int(m.height),int(m.width),channels==1?CV_8UC1:CV_8UC3,const_cast<unsigned char*>(m.data.data()),m.step),out;
  if(m.encoding=="bgr8")return raw.clone();
  cv::cvtColor(raw,out,channels==1?cv::COLOR_GRAY2BGR:cv::COLOR_RGB2BGR);return out;
 }
 void label(cv::Mat& im,const std::string& s,cv::Point p,const cv::Scalar& color,double scale=.60){
  cv::putText(im,s,p,cv::FONT_HERSHEY_SIMPLEX,scale,{0,0,0},3,cv::LINE_AA);
  cv::putText(im,s,p,cv::FONT_HERSHEY_SIMPLEX,scale,color,1,cv::LINE_AA);
 }
 void panel(cv::Mat& im,const std::vector<std::pair<std::string,cv::Scalar>>& lines){
  int w=0;for(const auto& l:lines)w=std::max(w,cv::getTextSize(l.first,cv::FONT_HERSHEY_SIMPLEX,.60,1,nullptr).width);
  int h=std::min(im.rows,12+25*int(lines.size())),pw=std::min(im.cols,w+20);
  if(h<=0||pw<=0)return;
  cv::Mat roi=im(cv::Rect(0,0,pw,h));cv::Mat dark(roi.size(),roi.type(),cv::Scalar(12,12,12));
  cv::addWeighted(roi,.22,dark,.78,0,roi);
  int y=22;for(const auto& l:lines){if(y>=im.rows)break;label(im,l.first,{10,y},l.second);y+=25;}
 }
public:
 Preview():Node("br_apriltag_preview"){
  auto image=declare_parameter("image_topic",std::string("/br/wrist/color/image_raw"));
  auto info=declare_parameter("camera_info_topic",std::string("/br/wrist/color/camera_info"));
  auto tags=declare_parameter("detections_topic",std::string("/br/vision/tag_detections"));
  csv_=nvwa::optical::loadCsv(declare_parameter("csv_path",std::string("")));
  edge_=declare_parameter("fixed_tag_edge_m",.12);measured_=declare_parameter("fixed_tag_size_measured",false);
  width_=declare_parameter("window_width",960);
  if(!std::isfinite(edge_)||edge_<=0||width_<320)throw std::runtime_error("invalid preview configuration");
  image_sub_=create_subscription<Image>(image,rclcpp::SensorDataQoS(),[this](Image::ConstSharedPtr m){store<Image>(images_,m);});
  info_sub_=create_subscription<Info>(info,rclcpp::SensorDataQoS(),[this](Info::ConstSharedPtr m){store<Info>(infos_,m);});
  tag_sub_=create_subscription<Tags>(tags,rclcpp::SensorDataQoS(),[this](Tags::ConstSharedPtr m){store<Tags>(tags_,m);});
  const int x=declare_parameter("window_x",780),y=declare_parameter("window_y",80);
  cv::namedWindow(window_,cv::WINDOW_NORMAL);cv::resizeWindow(window_,width_,width_*9/16);
  if(x>=0&&y>=0){try{cv::moveWindow(window_,x,y);}catch(const cv::Exception&){}}
  RCLCPP_INFO(get_logger(),"BR AprilTag live window started; RGB=%s tags=%s",image.c_str(),tags.c_str());
 }
 bool render(){
  Image::ConstSharedPtr img;Tags::ConstSharedPtr tags;Info::ConstSharedPtr info;
  if(!images_.empty()&&fresh(images_.rbegin()->second.received))img=images_.rbegin()->second.msg;
  // Never paint old detections onto a newer image: exact acquisition stamp
  // and frame are required. If the detector stalls, return to live raw RGB.
  if(img)for(auto it=tags_.rbegin();it!=tags_.rend();++it){
   auto i=images_.find(it->first);if(i==images_.end()||!fresh(i->second.received)||!fresh(it->second.received))continue;
   if(stamp(img->header)-it->first>300000000LL||i->second.msg->header.frame_id.empty()||
      i->second.msg->header.frame_id!=it->second.msg->header.frame_id)continue;
   img=i->second.msg;tags=it->second.msg;break;
  }
  cv::Mat im=img?bgr(*img):cv::Mat();
  std::vector<std::pair<std::string,cv::Scalar>> lines;
  if(im.empty()){im=cv::Mat(720,1280,CV_8UC3,cv::Scalar(20,20,20));lines.push_back({"WAITING FOR RGB IMAGE",white_});}
  else {
   auto i=infos_.find(stamp(img->header));if(i!=infos_.end()&&i->second.msg->header.frame_id==img->header.frame_id&&
      i->second.msg->width==img->width&&i->second.msg->height==img->height&&
      std::all_of(i->second.msg->k.begin(),i->second.msg->k.end(),[](double x){return std::isfinite(x);})&&
      i->second.msg->k[0]>0&&i->second.msg->k[4]>0)info=i->second.msg;
   cv::Point2f principal;bool principal_ok=bool(info);
   if(info){principal={float(info->k[2]),float(info->k[5])};cv::drawMarker(im,ip(principal),white_,cv::MARKER_CROSS,24,2,cv::LINE_AA);}
   int fixed_count=0,dynamic_count=0;
   if(tags)for(const auto& item:tags->detections){
    if(item.family!="tag36h11")continue;
    const bool fixed=int(item.id)==nvwa::optical::fixed_id;
    const auto* entry=nvwa::optical::lookup(csv_,int(item.id));
    if(!fixed&&!entry)continue;
    if(fixed)++fixed_count;else ++dynamic_count;
   }
   lines.push_back({tags?"APRILTAG 36h11 - LIVE":"APRILTAG 36h11 - NO MATCHED DETECTIONS",white_});
   if(!tags){
    if(tags_.empty())lines.push_back({"CUDA detection topic: no messages yet",white_});
    else if(!fresh(tags_.rbegin()->second.received))lines.push_back({"CUDA detection topic: stalled",white_});
    else lines.push_back({"Detection/RGB stamp or frame mismatch",white_});
   }else lines.push_back({"Detections: "+std::to_string(tags->detections.size()),white_});
   if(tags)for(const auto& item:tags->detections){
    if(item.family!="tag36h11")continue;int id=int(item.id);bool fixed=id==nvwa::optical::fixed_id;
    const auto* entry=nvwa::optical::lookup(csv_,id);if(!fixed&&!entry)continue;
    const auto color=fixed?fixed_:dynamic_;std::vector<cv::Point2f> pts;
    for(const auto& p:item.corners)if(std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=0&&p.y>=0&&p.x<im.cols&&p.y<im.rows)pts.emplace_back(p.x,p.y);
    cv::Point2f c;if(!center(pts,c))continue;
    auto bbox=cv::boundingRect(pts);
    for(int j=0;j<4;++j){cv::line(im,ip(pts[j]),ip(pts[(j+1)%4]),color,2,cv::LINE_AA);cv::circle(im,ip(pts[j]),4,color,-1,cv::LINE_AA);}
    cv::rectangle(im,bbox,color,1);cv::drawMarker(im,ip(c),color,cv::MARKER_CROSS,18,2,cv::LINE_AA);
    label(im,(fixed?"STATIC ID ":"DYNAMIC ID ")+std::to_string(id),{bbox.x,std::max(18,bbox.y-8)},color);
    if(fixed){
     lines.push_back({"STATIC ID "+std::to_string(id)+(fixed_count>1?" (MULTIPLE)":""),color});
     lines.push_back({"Center: ("+fmt(c.x)+", "+fmt(c.y)+") px",color});
     if(principal_ok){
      lines.push_back({"Optical center: ("+fmt(principal.x)+", "+fmt(principal.y)+") px",white_});
      auto d=c-principal;cv::line(im,ip(principal),ip(c),color,2,cv::LINE_AA);
      lines.push_back({"dx="+fmt(d.x)+" dy="+fmt(d.y)+" error="+fmt(cv::norm(d))+" px",color});
     }else lines.push_back({"dx/dy: N/A (no matched CameraInfo)",color});
     Range r;if(info&&fixed_count==1)r=pnp(pts,*info,edge_);
     if(r.ok) {
      lines.push_back({std::string(measured_?"PnP ":"PnP EST. ")+"Z="+fmt(r.z,3)+" m  range="+fmt(r.d,3)+" m",color});
      lines.push_back({"Edge="+fmt(edge_,3)+" m  RMS="+fmt(r.rms,2)+" px"+(r.ambiguous?"  AMBIGUOUS":""),color});
     }else lines.push_back({"PnP: N/A (calibration / geometry / uniqueness)",color});
    }else {
     lines.push_back({"DYNAMIC ID "+std::to_string(id)+(dynamic_count>1?" (MULTIPLE)":" (observed)"),color});
     // Keep the complete CSV text readable in the upper-left panel.
     for(size_t k=0;k<entry->text.size();k+=72)lines.push_back({entry->text.substr(k,72),color});
    }
   }
   if(fixed_count==0)lines.push_back({"STATIC ID 90: NOT SEEN",fixed_});
   if(dynamic_count==0)lines.push_back({"DYNAMIC: NOT SEEN",dynamic_});
  }
  panel(im,lines);cv::imshow(window_,im);
  const int key=cv::waitKey(1)&255;return key!='q'&&key!='Q'&&key!=27;
 }
};
int main(int argc,char** argv){
 rclcpp::init(argc,argv);
 try{
  auto n=std::make_shared<Preview>();rclcpp::executors::SingleThreadedExecutor exec;exec.add_node(n);
  auto next=Clock::now();
  while(rclcpp::ok()){exec.spin_some();if(!n->render())break;next+=33ms;if(next<Clock::now())next=Clock::now();std::this_thread::sleep_until(next);}
  cv::destroyAllWindows();
 }catch(const std::exception& e){fprintf(stderr,"BR AprilTag preview: %s\n",e.what());rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
