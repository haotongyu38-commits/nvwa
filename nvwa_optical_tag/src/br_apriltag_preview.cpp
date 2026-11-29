// Desktop preview only: never publishes control commands or calibrated poses.
#include "csv_demo.hpp"
#include "latest_mailbox.hpp"
#include "b54_chinese_text.hpp"
#include "raw_preview_shm.hpp"
#include "b54_aux_overlay.hpp"
#include <cstdlib>
#include <atomic>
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
// A single immutable latest slot per stage. RGB never waits for detection.
using nvwa::optical::LatestMailbox;
struct TagShape{int id;bool fixed;std::vector<cv::Point2f> pts;cv::Point2f center;};
struct Observation{
 int64_t stamp_ns=0;Clock::time_point received{};std::string frame;
 std::vector<TagShape> shapes;int fixed_count=0,dynamic_count=0,dynamic_id=-1;
 bool offset=false;cv::Point2f center{},principal{},delta{};Range range;
 int width=0,height=0;std::string payload;
};
class Preview final:public rclcpp::Node{
 std::unique_ptr<nvwa_trt::RawPreviewShm> raw_shm_;
 std::unique_ptr<b54::AuxOverlay> aux_;
 LatestMailbox<Sample<Tags>> detections_;
 LatestMailbox<Observation> observations_;
 std::mutex observations_mutex_;
 std::map<int64_t,std::shared_ptr<const Observation>> observation_cache_;
 LatestMailbox<cv::Mat> display_;
 Cache<Info> infos_;
 std::mutex info_mutex_;
 std::atomic<uint64_t> rgb_count_{0},tag_count_{0},render_count_{0},gui_count_{0};
 std::atomic<bool> stop_{false};
 std::atomic<double> gui_call_ms_{0.};
 rclcpp::CallbackGroup::SharedPtr meta_group_;
 rclcpp::Subscription<Info>::SharedPtr info_sub_;
 rclcpp::Subscription<Tags>::SharedPtr tag_sub_;
 std::vector<nvwa::optical::CsvEntry> csv_;
 double edge_;bool measured_;int width_,overlay_ms_;
 static constexpr const char* window_="BR - Auxiliary Vision";
 static constexpr int W=1440,H=600,S=334,A=350;
 const cv::Scalar green_{100,222,100},orange_{55,190,255},white_{240,240,240},muted_{160,170,182},bg_{25,29,36};
 static bool validInfo(const Info& m){
  return m.width>0&&m.height>0&&m.k[0]>0&&m.k[4]>0&&
   std::all_of(m.k.begin(),m.k.end(),[](double x){return std::isfinite(x);});
 }
 Info::ConstSharedPtr exactInfo(const Tags& tags){
  std::lock_guard<std::mutex> lock(info_mutex_);
  auto i=infos_.find(stamp(tags.header));
  if(i==infos_.end()||i->second.msg->header.frame_id!=tags.header.frame_id||!validInfo(*i->second.msg))return {};
  return i->second.msg;
 }
 Observation analyze(const Sample<Tags>& sample,const Info::ConstSharedPtr& info){
  Observation out;const auto& tags=*sample.msg;
  out.stamp_ns=stamp(tags.header);out.received=sample.received;out.frame=tags.header.frame_id;
  if(info){out.width=info->width;out.height=info->height;out.principal={float(info->k[2]),float(info->k[5])};}
  for(const auto& item:tags.detections){
   if(item.family!="tag36h11")continue;
   int id=int(item.id);bool fixed=id==nvwa::optical::fixed_id;
   if(!fixed&&!nvwa::optical::lookup(csv_,id))continue;
   if(fixed)++out.fixed_count;else ++out.dynamic_count;
   std::vector<cv::Point2f> pts;
   for(const auto& p:item.corners)if(std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=0&&p.y>=0&&
       (!info||(p.x<info->width&&p.y<info->height)))pts.emplace_back(p.x,p.y);
   cv::Point2f c;if(!center(pts,c))continue;
   out.shapes.push_back({id,fixed,std::move(pts),c});
  }
  for(const auto& shape:out.shapes){
   if(shape.fixed&&out.fixed_count==1){
    out.center=shape.center;
    if(info){out.offset=true;out.delta=out.center-out.principal;out.range=pnp(shape.pts,*info,edge_);}
   }else if(!shape.fixed&&out.dynamic_count==1){
    out.dynamic_id=shape.id;out.payload=nvwa::optical::lookup(csv_,shape.id)->text;
   }
  }
  return out;
 }
 static void put(b54::ChineseText& f,cv::Mat& im,const std::string& s,int x,int y,int size,cv::Scalar color){
  f.put(im,s,{x,y},size,color);
 }
 void kv(b54::ChineseText& f,cv::Mat& im,int y,const std::string& k,const std::string& v,cv::Scalar color){
  put(f,im,k,16,y,16,muted_);put(f,im,v,146,y,18,color);
 }
 void section(b54::ChineseText& f,cv::Mat& im,int y,const std::string& title,cv::Scalar color){
  cv::rectangle(im,{12,y-20,4,24},color,cv::FILLED);put(f,im,title,24,y,21,color);
 }
 void payload(b54::ChineseText& f,cv::Mat& panel,const std::string& value){
  // CSV values are the actual protocol bytes; only the UI labels are localized.
  std::string row;int y=455;
  for(char ch:value){
   if(ch==';'||row.size()>=34){
    if(ch==';')row+=ch;
    if(y>545){put(f,panel,"… 完整内容见通信话题",16,568,14,muted_);return;}
    put(f,panel,row,16,y,16,white_);y+=22;row.clear();
    if(ch!=';')row+=ch;
   }else row+=ch;
  }
  if(!row.empty()&&y<=545)put(f,panel,row,16,y,16,white_);
 }
 bool drawRgb(nvwa_trt::RawPreviewFrame& m,cv::Mat& area,cv::Rect& roi){
  const auto& h=m.header;
  cv::Mat src(int(h.height),int(h.width),CV_8UC3,m.pixels.data());
  const double s=std::min(double(area.cols)/h.width,double(area.rows)/h.height);
  int w=std::max(1,cvRound(h.width*s)),height=std::max(1,cvRound(h.height*s));
  roi={(area.cols-w)/2,(area.rows-height)/2,w,height};
  cv::Mat dst=area(roi);cv::resize(src,dst,dst.size(),0,0,cv::INTER_LINEAR);return true;
 }
 std::shared_ptr<const Observation> selectObservation(int64_t stamp_ns,const std::string& frame){
  std::lock_guard<std::mutex> lock(observations_mutex_);
  auto it=observation_cache_.upper_bound(stamp_ns);
  while(it!=observation_cache_.begin()){
   --it;if(stamp_ns-it->first>300000000LL)break;
   if(it->second->frame==frame)return it->second;
  }
  return {};
 }
 void drawShapes(b54::ChineseText& f,cv::Mat& im,const cv::Rect& roi,const nvwa_trt::RawPreviewHeader& image,const Observation& o,bool exact){
  auto p=[&](cv::Point2f q){return cv::Point(roi.x+cvRound(q.x*roi.width/image.source_width),roi.y+cvRound(q.y*roi.height/image.source_height));};
  if(o.offset){cv::drawMarker(im,p(o.principal),white_,cv::MARKER_CROSS,20,2,cv::LINE_AA);
   cv::line(im,p(o.principal),p(o.center),green_,1,cv::LINE_AA);}
  for(const auto& shape:o.shapes){
   auto color=shape.fixed?green_:orange_;std::vector<cv::Point> pts;
   for(auto q:shape.pts)pts.push_back(p(q));
   for(size_t j=0;j<pts.size();++j){
    cv::line(im,pts[j],pts[(j+1)%pts.size()],color,2,cv::LINE_AA);
    cv::circle(im,pts[j],3,color,-1,cv::LINE_AA);
   }
   auto box=cv::boundingRect(pts);cv::rectangle(im,box,color,1);
   cv::drawMarker(im,p(shape.center),color,cv::MARKER_CROSS,16,1,cv::LINE_AA);
   std::string label=std::string(shape.fixed?"静态码 ":"动态码 ")+std::to_string(shape.id)+(exact?"":"（延迟）");
   int x=std::clamp(box.x,0,std::max(0,im.cols-f.extent(label,15).width-4));
   int y=std::max(18,box.y-5);
   auto size=f.extent(label,15);cv::rectangle(im,{x,std::max(0,y-16),std::min(im.cols-x,size.width+4),19},{12,12,12},cv::FILLED);
   put(f,im,label,x+2,y,15,color);
  }
 }
public:
 Preview():Node("br_apriltag_preview"){
  const char* path=std::getenv("B54_RAW_PREVIEW_SHM");
  if(!path||!*path)throw std::runtime_error("Start BR via b54_camera.sh: shared raw preview path missing");
  raw_shm_=std::make_unique<nvwa_trt::RawPreviewShm>(path,false);
  aux_=std::make_unique<b54::AuxOverlay>(*this);
  auto info=declare_parameter("camera_info_topic",std::string("/br/wrist/color/camera_info"));
  auto tags=declare_parameter("detections_topic",std::string("/br/vision/tag_detections"));
  csv_=nvwa::optical::loadCsv(declare_parameter("csv_path",std::string("")));
  edge_=declare_parameter("fixed_tag_edge_m",.12);measured_=declare_parameter("fixed_tag_size_measured",false);
  width_=declare_parameter("window_width",1120);overlay_ms_=declare_parameter("max_preview_overlay_lag_ms",100);
  if(!std::isfinite(edge_)||edge_<=0||width_<640||overlay_ms_<0||overlay_ms_>150)throw std::runtime_error("invalid preview configuration");
  meta_group_=create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  rclcpp::SubscriptionOptions meta_opts;
  meta_opts.callback_group=meta_group_;
  info_sub_=create_subscription<Info>(info,rclcpp::SensorDataQoS().keep_last(4),[this](Info::ConstSharedPtr m){
   std::lock_guard<std::mutex> lock(info_mutex_);store<Info>(infos_,m);
  },meta_opts);
  tag_sub_=create_subscription<Tags>(tags,rclcpp::SensorDataQoS().keep_last(1),[this](Tags::ConstSharedPtr m){
   if(stamp(m->header)>0){detections_.publish({m,Clock::now()});++tag_count_;}
  },meta_opts);
  const int x=declare_parameter("window_x",380),y=declare_parameter("window_y",80);
  // HighGUI operations on the main thread only.
  cv::namedWindow(window_,cv::WINDOW_NORMAL);cv::resizeWindow(window_,width_,width_*H/(aux_->active()?W:W-A));
  if(x>=0&&y>=0){try{cv::moveWindow(window_,x,y);}catch(const cv::Exception&){}}
  RCLCPP_INFO(get_logger(),"BR AprilTag latest-frame preview started");
 }
 void requestStop(){stop_=true;}
 bool running()const{return !stop_.load()&&rclcpp::ok();}
 void geometryLoop(){
  uint64_t done=0;bool had_info=false;
  while(running()){
   // Wait for a new tag or for CameraInfo to arrive; never touch RGB or GUI.
   auto s=detections_.wait_after(done,15ms);if(!s.value)continue;
   if(!fresh(s.value->received)){done=s.version;had_info=false;continue;}
   auto info=exactInfo(*s.value->msg);
   if(s.version==done&&(!info||had_info))continue;
   auto out=analyze(*s.value,info);done=s.version;had_info=bool(info);
   auto snapshot=std::make_shared<const Observation>(std::move(out));
   {std::lock_guard<std::mutex> lock(observations_mutex_);
    observation_cache_[snapshot->stamp_ns]=snapshot;
    while(observation_cache_.size()>16)observation_cache_.erase(observation_cache_.begin());}
   observations_.publish(*snapshot);
  }
 }
 void renderLoop(){
  b54::ChineseText font; // worker-local glyph cache, no font work in GUI thread
  const int canvas_w=aux_->active()?W:W-A;
  cv::Mat video(H-106,canvas_w-S-(aux_->active()?A:0)-24,CV_8UC3,cv::Scalar(13,16,20)),panel(H,S,CV_8UC3,bg_),aux_panel(H,A,CV_8UC3,bg_);
  cv::Rect roi;nvwa_trt::RawPreviewFrame raw;nvwa_trt::RawPreviewHeader shown{};Clock::time_point arrival{};
  bool previous_live=false,previous_valid=false;
  std::shared_ptr<const Observation> previous_tag;
  auto last_panel=Clock::time_point{},rate_time=Clock::now();
  uint64_t r0=0,t0=0,d0=0,g0=0;double rf=0,tf=0,df=0,gf=0;
  while(running()){
   std::this_thread::sleep_for(2ms);
   bool new_frame=raw_shm_->read(raw);auto now=Clock::now();
   if(new_frame){
    const auto published=nvwa_trt::rawMonotonicNs();
    if(published<raw.header.published_ns||published-raw.header.published_ns>300000000ULL)new_frame=false;
    else{
     video.setTo(cv::Scalar(13,16,20));
     drawRgb(raw,video,roi);shown=raw.header;
     arrival=now-std::chrono::nanoseconds(published-raw.header.published_ns);++rgb_count_;
    }
   }
   const bool live=shown.sequence&&fresh(arrival);
   auto o=shown.sequence?selectObservation(shown.stamp_ns,shown.frame):nullptr;
   const bool same=shown.sequence&&o&&fresh(o->received)&&!o->frame.empty()&&o->frame==shown.frame;
   int64_t lag=same?shown.stamp_ns-o->stamp_ns:-1;
   const bool valid=live&&same&&lag>=0&&lag<=300000000LL&&
       (!o->width||(int(shown.source_width)==o->width&&int(shown.source_height)==o->height));
   const bool overlay=valid&&lag<=int64_t(overlay_ms_)*1000000LL;
   const bool exact=overlay&&lag==0;
   const double elapsed=std::chrono::duration<double>(now-rate_time).count();
   if(elapsed>=1.){
    uint64_t r=rgb_count_,t=tag_count_,d=render_count_,g=gui_count_;
    rf=(r-r0)/elapsed;tf=(t-t0)/elapsed;df=(d-d0)/elapsed;gf=(g-g0)/elapsed;
    r0=r;t0=t;d0=d;g0=g;rate_time=now;
   }
   const bool panel_dirty=now-last_panel>=100ms||live!=previous_live||valid!=previous_valid;
   // A result arriving after the current RGB frame may update that very frame;
   // do not impose another camera-period wait. No historical video buffering.
   const bool aux_changed=aux_->snapshot(shown,live);
   auto current_tag=overlay?o:nullptr;const bool tag_changed=current_tag!=previous_tag;
   if(!new_frame&&!panel_dirty&&!aux_changed&&!tag_changed)continue;
   previous_tag=current_tag;
   if(panel_dirty){
    panel.setTo(bg_);put(font,panel,"光学通信 · BR",16,32,24,white_);
    put(font,panel,!shown.sequence?"等待共享画面":!live?"相机断流 · 保留画面":valid?"相机在线 · 检测有效":"相机在线 · 等待检测",16,57,16,valid?green_:muted_);
    cv::line(panel,{12,70},{S-12,70},{65,70,78},1);
    section(font,panel,98,"静态码 / 90",green_);
    bool fixed=valid&&o->fixed_count==1&&std::any_of(o->shapes.begin(),o->shapes.end(),[](const TagShape& s){return s.fixed;});
    bool off=fixed&&o->offset;bool range=fixed&&o->range.ok;
    kv(font,panel,125,"识别状态",!valid?"无有效数据":o->fixed_count>1?"多个静态码":fixed?"已识别":"未识别",fixed?green_:muted_);
    kv(font,panel,151,"标签中心",fixed?fmt(o->center.x)+", "+fmt(o->center.y):"--",white_);
    kv(font,panel,177,"相机主点",off?fmt(o->principal.x)+", "+fmt(o->principal.y):"--",white_);
    kv(font,panel,203,"水平偏差 px",off?fmt(o->delta.x):"--",white_);
    kv(font,panel,229,"垂直偏差 px",off?fmt(o->delta.y):"--",white_);
    kv(font,panel,255,"总偏差 px",off?fmt(cv::norm(o->delta)):"--",white_);
    kv(font,panel,281,measured_?"轴向深度 m":"估算深度 m",range?fmt(o->range.z,3):"--",white_);
    kv(font,panel,307,measured_?"直线距离 m":"估算距离 m",range?fmt(o->range.d,3):"--",white_);
    kv(font,panel,333,"重投影误差",range?fmt(o->range.rms,2)+" px":"--",white_);
    put(font,panel,std::string(measured_?"实测边长 ":"假定边长 ")+fmt(edge_,3)+" m",16,354,15,muted_);
    if(range&&o->range.ambiguous)put(font,panel,"位姿存在二义性",16,373,15,orange_);
    cv::line(panel,{12,382},{S-12,382},{65,70,78},1);
    section(font,panel,409,"动态码",orange_);
    put(font,panel,!valid?"无有效数据":o->dynamic_count>1?"多个动态码":o->dynamic_id>=0?"已识别 · ID "+std::to_string(o->dynamic_id):"未识别",16,432,17,valid&&o->dynamic_id>=0?orange_:muted_);
    if(valid&&o->dynamic_id>=0)payload(font,panel,o->payload);
    if(aux_->active())aux_->panel(font,aux_panel,shown);
    last_panel=now;previous_live=live;previous_valid=valid;
   }
   cv::Mat canvas(H,canvas_w,CV_8UC3,cv::Scalar(13,16,20));panel.copyTo(canvas(cv::Rect(0,0,S,H)));
   if(aux_->active())aux_panel.copyTo(canvas(cv::Rect(canvas_w-A,0,A,H)));
   cv::Rect area(S+12,60,video.cols,video.rows);video.copyTo(canvas(area));
   cv::Mat image_area=canvas(area);
   aux_->draw(font,image_area,roi,shown);
   if(overlay)drawShapes(font,image_area,roi,shown,*o,exact);
   put(font,canvas,"辅助视觉 · 共用实时画面",S+16,28,21,white_);
   put(font,canvas,"接收 "+fmt(rf,0)+"  检测 "+fmt(tf,0)+"  渲染 "+fmt(df,0)+"  显示 "+fmt(gf,0)+" 帧/秒 | 显示调用 "+fmt(gui_call_ms_.load(),1)+" ms",S+16,49,15,muted_);
   if(!shown.sequence)put(font,canvas,"等待共享内存画面",S+200,H/2,22,muted_);
   const std::string footer=!live?"相机暂无新帧，测量失效":overlay?(exact?"同帧检测":"预览框滞后 "+std::to_string(lag/1000000)+" 毫秒，测量来自原检测帧"):valid?"检测与画面不同步，不绘制旧框":"视频独立播放，等待检测结果";
   put(font,canvas,footer,S+16,H-20,15,muted_);
   display_.publish(std::move(canvas));++render_count_;
  }
 }
 bool guiLoop(){
  uint64_t last=0;std::shared_ptr<const cv::Mat> held;
  while(running()){
   auto s=display_.wait_after(last,2ms);
   const auto gui_begin=Clock::now();bool changed=s.value&&s.version!=last;
   if(changed){held=s.value;cv::imshow(window_,*held);last=s.version;++gui_count_;}
   int key=cv::waitKey(1)&255;
   if(changed){double ms=std::chrono::duration<double,std::milli>(Clock::now()-gui_begin).count();auto old=gui_call_ms_.load();gui_call_ms_.store(old>0?.8*old+.2*ms:ms);}if(key=='q'||key=='Q'||key==27)return false;
  }
  return true;
 }
};
int main(int argc,char** argv){
 rclcpp::init(argc,argv);
 try{
  cv::setNumThreads(1);
  auto n=std::make_shared<Preview>();
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(n);
  std::mutex error_mutex;std::exception_ptr error;std::vector<std::thread> workers;
  auto launch=[&](auto fn){workers.emplace_back([&,fn]{
   try{fn();}catch(...){std::lock_guard<std::mutex> lock(error_mutex);if(!error)error=std::current_exception();n->requestStop();}
  });};
  auto stop=[&]{n->requestStop();try{exec.cancel();}catch(...){}rclcpp::shutdown();
   for(auto& t:workers)if(t.joinable())t.join();};
  try{
   launch([&]{exec.spin();});launch([&]{n->geometryLoop();});launch([&]{n->renderLoop();});
   n->guiLoop();
  }catch(...){stop();throw;}
  stop();if(error)std::rethrow_exception(error);
  cv::destroyAllWindows();
 }catch(const std::exception& e){fprintf(stderr,"BR AprilTag preview: %s\n",e.what());rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
