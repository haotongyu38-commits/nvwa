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
#include <mutex>
#include <deque>
#include <exception>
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
 std::vector<nvwa::optical::CsvEntry> csv_;double edge_;bool measured_;int width_,playout_ms_;
 std::mutex cache_mutex_;
 rclcpp::CallbackGroup::SharedPtr rgb_group_,meta_group_;
 std::deque<Clock::time_point> rgb_rate_,tag_rate_,display_rate_;
 bool camera_live_=false,detector_seen_=false,detector_live_=false;
 double rgb_fps_=0.,tag_fps_=0.,display_fps_=0.;
 Clock::time_point last_draw_{};Info::ConstSharedPtr shown_info_;
 bool last_camera_live_=false,last_pair_live_=false;
 static void tick(std::deque<Clock::time_point>& q,Clock::time_point now){q.push_back(now);while(!q.empty()&&now-q.front()>1s)q.pop_front();}
 static double rate(std::deque<Clock::time_point>& q,Clock::time_point now){while(!q.empty()&&now-q.front()>1s)q.pop_front();return double(q.size());}
 Image::ConstSharedPtr shown_;Tags::ConstSharedPtr shown_tags_;Clock::time_point shown_received_{};
 cv::Mat raw_; // Always retain the last successfully decoded camera image.
 static constexpr const char* window_="BR - AprilTag Live";
 static constexpr int W=1120,H=600,S=334;
 const cv::Scalar fixed_{100,222,100},dynamic_{55,190,255},white_{240,240,240},muted_{160,170,182},bg_{25,29,36};
 struct StaticView{int count=0;bool valid=false,offset=false;cv::Point2f c{},p{},d{};Range range;};
 struct DynamicView{int count=0,id=-1;std::string text;};
 static cv::Mat bgr(const Image& m){
  int channels=m.encoding=="mono8"?1:(m.encoding=="rgb8"||m.encoding=="bgr8"?3:0);
  if(!channels||!m.width||!m.height||size_t(m.step)<size_t(m.width)*channels||m.data.size()<size_t(m.step)*m.height)return {};
  cv::Mat src(int(m.height),int(m.width),channels==1?CV_8UC1:CV_8UC3,const_cast<unsigned char*>(m.data.data()),m.step),out;
  if(m.encoding=="bgr8")return src.clone();
  cv::cvtColor(src,out,channels==1?cv::COLOR_GRAY2BGR:cv::COLOR_RGB2BGR);return out;
 }
 void text(cv::Mat& im,const std::string& s,cv::Point p,const cv::Scalar& color,double scale=.55,int thick=1){
  cv::putText(im,s,p,cv::FONT_HERSHEY_SIMPLEX,scale,color,thick,cv::LINE_AA);
 }
 void mark(cv::Mat& im,const std::string& s,cv::Point p,const cv::Scalar& color){
  cv::putText(im,s,p,cv::FONT_HERSHEY_SIMPLEX,.57,{0,0,0},3,cv::LINE_AA);text(im,s,p,color,.57);
 }
 void line(cv::Mat& im,int y,const std::string& k,const std::string& v,const cv::Scalar& color){
  text(im,k,{16,y},muted_,.47);text(im,v,{136,y},color,.53);
 }
 void section(cv::Mat& im,int y,const std::string& name,const cv::Scalar& color){
  cv::rectangle(im,{12,y-19,4,22},color,cv::FILLED);text(im,name,{24,y},color,.65,2);
 }
 bool select(){
  const auto now=Clock::now();const int64_t last=shown_?stamp(shown_->header):0;
  Sample<Image> candidate{};Tags::ConstSharedPtr tag;Info::ConstSharedPtr info;
  {
   std::lock_guard<std::mutex> lock(cache_mutex_);
   camera_live_=!images_.empty()&&fresh(images_.rbegin()->second.received);
   detector_seen_=!tags_.empty();
   detector_live_=detector_seen_&&fresh(tags_.rbegin()->second.received);
   rgb_fps_=rate(rgb_rate_,now);tag_fps_=rate(tag_rate_,now);
   // Fixed playout delay: advance on RGB alone, never wait for detections.
   // Skip superseded frames rather than draining a stale FIFO.
   if(camera_live_)for(auto i=images_.rbegin();i!=images_.rend();++i){
    if(i->first<=last)break;
    if(!fresh(i->second.received))continue;
    if(now-i->second.received<std::chrono::milliseconds(playout_ms_))continue;
    candidate=i->second;break;
   }
   const auto selected=candidate.msg?candidate.msg:shown_;
   if(selected){
    const auto s=stamp(selected->header);
    auto t=tags_.find(s);
    if(t!=tags_.end()&&fresh(t->second.received)&&!selected->header.frame_id.empty()&&
       selected->header.frame_id==t->second.msg->header.frame_id)tag=t->second.msg;
    auto i=infos_.find(s);
    if(i!=infos_.end()){
     auto m=i->second.msg;
     if(m->header.frame_id==selected->header.frame_id&&m->width==selected->width&&m->height==selected->height&&
        std::all_of(m->k.begin(),m->k.end(),[](double x){return std::isfinite(x);})&&m->k[0]>0&&m->k[4]>0)info=m;
    }
   }
  } // No conversion, drawing, PnP or GUI calls under the ROS cache lock.
  bool changed=false;
  if(candidate.msg){
   cv::Mat decoded=bgr(*candidate.msg);
   if(!decoded.empty()){
    raw_=std::move(decoded);shown_=candidate.msg;shown_received_=candidate.received;
    shown_tags_=tag;shown_info_=info;tick(display_rate_,now);changed=true;
   }
  }else if(shown_){
   if(tag&&tag!=shown_tags_){shown_tags_=tag;changed=true;}
   if(info&&info!=shown_info_){shown_info_=info;changed=true;}
  }
  display_fps_=rate(display_rate_,now);return changed;
 }
 void payload(cv::Mat& canvas,const std::string& value){
  // Fixed-size region, pixel-width wrapping, independent from detection order.
  std::string row;int y=442;bool truncated=false;
  for(char c:value){
   std::string next=row+c;
   if(c==';'||cv::getTextSize(next,cv::FONT_HERSHEY_SIMPLEX,.49,1,nullptr).width>S-32){
    if(c==';')row+=c;
    if(y>548){truncated=true;break;}
    text(canvas,row,{16,y},white_,.49);y+=20;row=c==';'?"":std::string(1,c);
   }else row=next;
  }
  if(!truncated&&!row.empty()){if(y<=548)text(canvas,row,{16,y},white_,.49);else truncated=true;}
  if(truncated)text(canvas,"... (full payload on ROS topic)",{16,568},muted_,.42);
 }
public:
 Preview():Node("br_apriltag_preview"){
  auto image=declare_parameter("image_topic",std::string("/br/wrist/color/image_raw"));
  auto info=declare_parameter("camera_info_topic",std::string("/br/wrist/color/camera_info"));
  auto tags=declare_parameter("detections_topic",std::string("/br/vision/tag_detections"));
  csv_=nvwa::optical::loadCsv(declare_parameter("csv_path",std::string("")));
  edge_=declare_parameter("fixed_tag_edge_m",.12);measured_=declare_parameter("fixed_tag_size_measured",false);
  width_=declare_parameter("window_width",1120);playout_ms_=declare_parameter("playout_delay_ms",100);
  if(!std::isfinite(edge_)||edge_<=0||width_<640||playout_ms_<0||playout_ms_>200)throw std::runtime_error("invalid preview configuration");
  rgb_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  meta_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions rgb_opts,meta_opts;
  rgb_opts.callback_group=rgb_group_;meta_opts.callback_group=meta_group_;
  image_sub_=create_subscription<Image>(image,rclcpp::SensorDataQoS().keep_last(2),[this](Image::ConstSharedPtr m){
   std::lock_guard<std::mutex> lock(cache_mutex_);store<Image>(images_,m);tick(rgb_rate_,Clock::now());
  },rgb_opts);
  info_sub_=create_subscription<Info>(info,rclcpp::SensorDataQoS().keep_last(4),[this](Info::ConstSharedPtr m){
   std::lock_guard<std::mutex> lock(cache_mutex_);store<Info>(infos_,m);
  },meta_opts);
  tag_sub_=create_subscription<Tags>(tags,rclcpp::SensorDataQoS().keep_last(4),[this](Tags::ConstSharedPtr m){
   std::lock_guard<std::mutex> lock(cache_mutex_);store<Tags>(tags_,m);tick(tag_rate_,Clock::now());
  },meta_opts);
  const int x=declare_parameter("window_x",380),y=declare_parameter("window_y",80);
  cv::namedWindow(window_,cv::WINDOW_NORMAL);cv::resizeWindow(window_,width_,width_*H/W);
  if(x>=0&&y>=0){try{cv::moveWindow(window_,x,y);}catch(const cv::Exception&){}}
  RCLCPP_INFO(get_logger(),"BR AprilTag live window started; RGB=%s tags=%s",image.c_str(),tags.c_str());
 }
 bool render(){
  const bool changed=select();
  const bool camera_live=camera_live_;
  const bool pair_live=shown_&&shown_tags_&&fresh(shown_received_)&&camera_live;
  const auto now=Clock::now();
  if(!changed&&camera_live==last_camera_live_&&pair_live==last_pair_live_&&now-last_draw_<150ms){
   const int key=cv::waitKey(1)&255;return key!='q'&&key!='Q'&&key!=27;
  }
  last_draw_=now;last_camera_live_=camera_live;last_pair_live_=pair_live;
  const auto info=shown_info_;
  const auto tags=pair_live?shown_tags_:Tags::ConstSharedPtr{};
  cv::Mat im=raw_.clone();StaticView stat;DynamicView dyn;
  if(!im.empty()&&camera_live){
   if(info)cv::drawMarker(im,ip({float(info->k[2]),float(info->k[5])}),white_,cv::MARKER_CROSS,26,2,cv::LINE_AA);
   if(tags)for(const auto& item:tags->detections){
    if(item.family!="tag36h11")continue;
    if(int(item.id)==nvwa::optical::fixed_id)++stat.count;
    else if(nvwa::optical::lookup(csv_,int(item.id)))++dyn.count;
   }
   if(tags)for(const auto& item:tags->detections){
    if(item.family!="tag36h11")continue;int id=int(item.id);bool fixed=id==nvwa::optical::fixed_id;
    const auto* entry=nvwa::optical::lookup(csv_,id);if(!fixed&&!entry)continue;
    const auto color=fixed?fixed_:dynamic_;std::vector<cv::Point2f> pts;
    for(const auto& p:item.corners)if(std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=0&&p.y>=0&&p.x<im.cols&&p.y<im.rows)pts.emplace_back(p.x,p.y);
    cv::Point2f c;if(!center(pts,c))continue;
    auto bbox=cv::boundingRect(pts);
    for(int j=0;j<4;++j){cv::line(im,ip(pts[j]),ip(pts[(j+1)%4]),color,3,cv::LINE_AA);cv::circle(im,ip(pts[j]),5,color,-1,cv::LINE_AA);}
    cv::rectangle(im,bbox,color,1);cv::drawMarker(im,ip(c),color,cv::MARKER_CROSS,22,2,cv::LINE_AA);
    mark(im,(fixed?"STATIC ":"DYNAMIC ")+std::to_string(id),{bbox.x,std::max(22,bbox.y-9)},color);
    if(fixed&&stat.count==1){
     stat.valid=true;stat.c=c;
     if(info){
      stat.p={float(info->k[2]),float(info->k[5])};stat.d=c-stat.p;stat.offset=true;
      cv::line(im,ip(stat.p),ip(c),color,2,cv::LINE_AA);stat.range=pnp(pts,*info,edge_);
     }
    }else if(!fixed&&dyn.count==1){dyn.id=id;dyn.text=entry->text;}
   }
  }
  cv::Mat canvas(H,W,CV_8UC3,bg_);
  cv::rectangle(canvas,{S,0,W-S,H},{13,16,20},cv::FILLED);
  text(canvas,"BR / APRILTAG",{16,30},white_,.76,2);
  const std::string status=!shown_?"WAITING FOR RGB":!camera_live?"RGB STALE - FRAME HELD":pair_live?"SYNCED / LIVE":"RGB LIVE / NO SYNCED TAGS";
  text(canvas,status,{16,55},camera_live&&pair_live?fixed_:muted_,.47);
  cv::line(canvas,{12,68},{S-12,68},{65,70,78},1);
  section(canvas,96,"STATIC TAG / 90",fixed_);
  line(canvas,122,"Status",stat.count>1?"MULTIPLE":stat.valid?"DETECTED":pair_live?"NOT SEEN":"NO LIVE DATA",stat.valid?fixed_:muted_);
  line(canvas,148,"Center (px)",stat.valid?fmt(stat.c.x)+", "+fmt(stat.c.y):"--",white_);
  line(canvas,174,"Principal (px)",stat.offset?fmt(stat.p.x)+", "+fmt(stat.p.y):"--",white_);
  line(canvas,200,"dx (px)",stat.offset?fmt(stat.d.x):"--",white_);
  line(canvas,226,"dy (px)",stat.offset?fmt(stat.d.y):"--",white_);
  line(canvas,252,"Error (px)",stat.offset?fmt(cv::norm(stat.d)):"--",white_);
  line(canvas,278,measured_?"Depth Z (m)":"Est. Z (m)",stat.range.ok?fmt(stat.range.z,3):"--",white_);
  line(canvas,304,measured_?"Range (m)":"Est. range (m)",stat.range.ok?fmt(stat.range.d,3):"--",white_);
  line(canvas,330,"RMS (px)",stat.range.ok?fmt(stat.range.rms,2):"--",white_);
  text(canvas,std::string(measured_?"Measured edge ":"Estimated edge ")+fmt(edge_,3)+" m",{16,352},muted_,.46);
  if(stat.range.ambiguous)text(canvas,"PnP orientation ambiguous",{16,370},dynamic_,.45);
  cv::line(canvas,{12,380},{S-12,380},{65,70,78},1);
  section(canvas,405,"DYNAMIC TAG",dynamic_);
  text(canvas,dyn.count>1?"MULTIPLE":dyn.id>=0?"ID "+std::to_string(dyn.id)+"  /  OBSERVED":pair_live?"NOT SEEN":"NO LIVE DATA",{16,424},dyn.id>=0?dynamic_:muted_,.49);
  if(dyn.id>=0)payload(canvas,dyn.text);
  text(canvas,"RGB / D455",{S+16,29},white_,.65,2);
  text(canvas,"RX "+fmt(rgb_fps_,0)+" | TAG "+fmt(tag_fps_,0)+" | VIEW "+fmt(display_fps_,0)+" FPS",{S+16,46},muted_,.45);
  if(shown_){
   auto age=std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now()-shown_received_).count();
   text(canvas,"Frame age "+std::to_string(age)+" ms",{W-230,29},muted_,.48);
  }
  if(!im.empty()){
   const int aw=W-S-24,ah=H-106;double scale=std::min(double(aw)/im.cols,double(ah)/im.rows);
   const int iw=std::max(1,cvRound(im.cols*scale)),ih=std::max(1,cvRound(im.rows*scale));
   cv::Mat resized;cv::resize(im,resized,{iw,ih},0,0,scale<1?cv::INTER_AREA:cv::INTER_LINEAR);
   resized.copyTo(canvas(cv::Rect(S+12+(aw-iw)/2,60+(ah-ih)/2,iw,ih)));
  }else text(canvas,"Waiting for first camera image",{S+120,H/2},muted_,.7);
  const std::string footer=!camera_live?"Camera paused - last RGB retained; measurements invalid":
     pair_live?"Exact acquisition match | Green: static | Orange: dynamic":
     !detector_seen_?"Waiting for CUDA detector":!detector_live_?"Detector stalled - raw video":"Waiting for matching RGB / detection stamps";
  text(canvas,footer,{S+16,H-20},muted_,.46);
  cv::imshow(window_,canvas);const int key=cv::waitKey(1)&255;
  return key!='q'&&key!='Q'&&key!=27;
 }
};
int main(int argc,char** argv){
 rclcpp::init(argc,argv);
 try{
  cv::setNumThreads(1);
  auto n=std::make_shared<Preview>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(),2);
  exec.add_node(n);
  std::exception_ptr worker_error;
  std::thread ros_worker([&]{
   try{exec.spin();}catch(...){worker_error=std::current_exception();rclcpp::shutdown();}
  });
  auto stop=[&]{
   try{exec.cancel();}catch(const std::exception&){}
   rclcpp::shutdown();
   if(ros_worker.joinable())ros_worker.join();
  };
  try{
   auto next=Clock::now();
   // HighGUI stays on the main thread; ROS reception never waits for it.
   while(rclcpp::ok()){if(!n->render())break;next+=16ms;if(next<Clock::now())next=Clock::now();std::this_thread::sleep_until(next);}
  }catch(...){stop();throw;}
  stop();
  if(worker_error)std::rethrow_exception(worker_error);
  cv::destroyAllWindows();
 }catch(const std::exception& e){fprintf(stderr,"BR AprilTag preview: %s\n",e.what());rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
