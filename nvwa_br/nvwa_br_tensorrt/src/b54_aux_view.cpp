#include "raw_preview_shm.hpp"
#include "b54_chinese_text.hpp"
#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <mutex>
#include <map>
#include <deque>
#include <chrono>
#include <thread>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <sstream>
#include <limits>
#include <memory>
#include <algorithm>
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
using Diag=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
static int64_t stamp(const std_msgs::msg::Header& h){return int64_t(h.stamp.sec)*1000000000LL+h.stamp.nanosec;}
struct Result {int64_t stamp_ns=0;std::string frame;Clock::time_point arrival;Status status;};
static std::string value(const Status& s,const std::string& k,const std::string& fallback="--"){
 for(auto& v:s.values)if(v.key==k)return v.value;return fallback;
}
static double num(const Status& s,const std::string& k){
 try{auto x=std::stod(value(s,k));return std::isfinite(x)?x:std::numeric_limits<double>::quiet_NaN();}
 catch(...){return std::numeric_limits<double>::quiet_NaN();}
}
static std::string fmt(double x,int n=2){if(!std::isfinite(x))return "--";std::ostringstream s;s<<std::fixed<<std::setprecision(n)<<x;return s.str();}
static bool envOn(const char* name){auto p=std::getenv(name);return p&&*p;}
class Results:public rclcpp::Node{
 std::mutex m_;std::map<std::string,std::deque<std::shared_ptr<const Result>>> cache_;
 rclcpp::Subscription<Diag>::SharedPtr sub_;
public:
 Results():Node("b54_aux_view"){
  sub_=create_subscription<Diag>("/br/diagnostics/b54_aux_preview",rclcpp::SensorDataQoS().keep_last(4),
   [this](Diag::ConstSharedPtr d){
    if(stamp(d->header)<=0||d->header.frame_id.empty())return;
    std::lock_guard<std::mutex> l(m_);
    for(auto& s:d->status){
     if((s.name!="stone"&&s.name!="logo")||value(s,"preview_only")!="true")continue;
     auto& q=cache_[s.name];q.push_back(std::make_shared<const Result>(Result{stamp(d->header),d->header.frame_id,Clock::now(),s}));
     while(q.size()>8)q.pop_front();
    }
   });
 }
 std::shared_ptr<const Result> pick(const std::string& key,const nvwa_trt::RawPreviewHeader& h){
  std::lock_guard<std::mutex> l(m_);auto i=cache_.find(key);if(i==cache_.end())return {};
  std::shared_ptr<const Result> best;
  for(auto& r:i->second){
   if(r->frame!=h.frame||r->stamp_ns>h.stamp_ns||h.stamp_ns-r->stamp_ns>400000000LL||Clock::now()-r->arrival>450ms)continue;
   if(num(r->status,"width")!=h.source_width||num(r->status,"height")!=h.source_height)continue;
   if(!best||r->stamp_ns>best->stamp_ns)best=r;
  }
  return best;
 }
};
class View{
 static constexpr int W=960,H=410,S=320;
 b54::ChineseText font_;
 cv::Scalar bg_{25,29,36},muted_{165,177,190},white_{240,245,250},green_{115,225,95},orange_{65,185,255};
 cv::Mat panel_,canvas_;
 std::string title_,key_;
 const bool logo_;
 Clock::time_point panel_at_{};
 std::shared_ptr<const Result> previous_;
 bool old_live_=false;
 void text(cv::Mat& im,const std::string& s,int x,int y,int n,cv::Scalar col){font_.put(im,s,{x,y},n,col);}
 void row(int y,const std::string& k,const std::string& v,cv::Scalar col){text(panel_,k,14,y,16,muted_);text(panel_,v,144,y,18,col);}
 std::string reason(const std::string& s){
  // Preserve full upstream reason in ROS diagnostics, concise Chinese on GUI.
  if(s=="九点平面 PnP"||s=="RGB-D 球心候选"||s=="未识别到目标"||s=="多个候选，暂不绑定唯一测量"||
     s=="缺少匹配的相机内参"||s=="缺少同采集深度"||s=="深度球面证据不足"||s=="箱体优先，辅助推理暂缓"||
     s=="GPU 忙，跳过本帧"||s=="检测结果已过期"||s=="测量不合法"||s=="单目轮廓估距"||s=="单目球径估算"||s=="少点 PnP 估距")return s;
  return "几何或推理未通过";
 }
 void drawPanel(const std::shared_ptr<const Result>& r,bool live){
  panel_.setTo(bg_);const auto col=logo_?orange_:green_;
  text(panel_,logo_?"MEIC 标志定位":"五色石定位",14,30,24,col);
  text(panel_,logo_?"九点 PnP · 只读预览":"YOLO11 · 多方案测距",14,55,16,muted_);
  cv::line(panel_,{12,66},{S-12,66},{65,70,78},1);
  if(!live){text(panel_,"相机断流，测量失效",14,95,17,orange_);return;}
  if(!r){text(panel_,"相机在线，等待检测",14,95,17,muted_);return;}
  const auto& s=r->status;bool valid=value(s,"valid")=="true",filtered=valid&&value(s,"filtered")=="true";
  bool mono=!valid&&value(s,"estimate_valid")=="true";
  bool pixel=value(s,"pixel_reference")!="--";
  text(panel_,reason(s.message),14,94,16,valid?green_:orange_);
  row(121,"候选数量",fmt(num(s,"count"),0),white_);
  row(146,"置信度",fmt(num(s,"b0_score"),2),white_);
  row(171,mono?(logo_?"少点估距 m":"单目估距 m"):"原始距离 m",valid?fmt(num(s,"range"),3):mono?fmt(num(s,"estimate_range"),3):"--",mono?orange_:white_);
  row(196,mono?"估距滤波 m":"滤波距离 m",filtered?fmt(num(s,"frange"),3):mono?fmt(num(s,"estimate_filtered_range"),3):"--",mono?orange_:green_);
  row(221,mono?"估算深度 m":"光轴深度 m",valid?fmt(num(s,"z"),3):mono?fmt(num(s,"estimate_z"),3):"--",white_);
  row(246,"水平偏差 px",pixel?fmt(num(s,"dx"),1):"--",white_);
  row(271,"垂直偏差 px",pixel?fmt(num(s,"dy"),1):"--",white_);
  row(296,logo_?"重投影 px":"球面残差 mm",valid?fmt(num(s,"rms")*(logo_?1:1000),2):"--",white_);
  row(321,logo_?"倾角二义性":"深度支持率",valid?(logo_?(value(s,"ambiguous")=="true"?"有":"无"):fmt(num(s,"coverage")*100,1)+"%"):"--",white_);
  row(346,"处理耗时 ms",fmt(num(s,"infer_ms"),1),muted_);
  if(pixel)row(369,"偏差参考",value(s,"pixel_reference")=="image_center"?"画面中心":"相机主点",muted_);
  text(panel_,"滤波仅用于显示，不授权运动",14,396,15,muted_);
 }
public:
 View(bool logo):panel_(H,S,CV_8UC3),canvas_(H,W,CV_8UC3),title_(logo?"B54 - MEIC Logo":"B54 - Stone"),key_(logo?"logo":"stone"),logo_(logo){
  cv::namedWindow(title_,cv::WINDOW_NORMAL);cv::resizeWindow(title_,W,H);
  try{cv::moveWindow(title_,logo?520:30,logo?470:450);}catch(const cv::Exception&){}
 }
 void draw(const nvwa_trt::RawPreviewFrame& frame,Results& node,bool live){
  auto r=live?node.pick(key_,frame.header):nullptr;
  auto now=Clock::now();
  if(r!=previous_||live!=old_live_||now-panel_at_>=100ms){drawPanel(r,live);previous_=r;old_live_=live;panel_at_=now;}
  canvas_.setTo(cv::Scalar(13,16,20));panel_.copyTo(canvas_(cv::Rect(0,0,S,H)));
  const auto& h=frame.header;const cv::Scalar col=logo_?orange_:green_;
  if(h.sequence&&!frame.pixels.empty()){
   cv::Mat img(h.height,h.width,CV_8UC3,const_cast<uint8_t*>(frame.pixels.data()));
   double scale=std::min(640./h.width,360./h.height);
   int w=std::max(1,cvRound(h.width*scale)),height=std::max(1,cvRound(h.height*scale));
   cv::Rect area(S+(640-w)/2,25+(360-height)/2,w,height);
   cv::Mat dest=canvas_(area);if(img.size()==dest.size())img.copyTo(dest);else cv::resize(img,dest,dest.size(),0,0,cv::INTER_LINEAR);
   // Bboxes are preview-only when the measurement frame precedes the image.
   const int64_t lag=r?h.stamp_ns-r->stamp_ns:INT64_MAX;
   if(r&&lag<=180000000LL){
    const auto& s=r->status;
    auto point=[&](double u,double v){return cv::Point(cvRound(std::clamp(u/h.source_width,0.,1.)*(w-1)),cvRound(std::clamp(v/h.source_height,0.,1.)*(height-1)));};
    auto n=num(s,"count");int count=std::isfinite(n)?int(std::clamp(n,0.,8.)):0;
    for(int i=0;i<count;++i){
     auto p="b"+std::to_string(i)+"_";double x1=num(s,p+"x1"),y1=num(s,p+"y1"),x2=num(s,p+"x2"),y2=num(s,p+"y2");
     if(!std::isfinite(x1)||!std::isfinite(y1)||!std::isfinite(x2)||!std::isfinite(y2)||x2<=x1||y2<=y1)continue;
     cv::Point a=point(x1,y1),b=point(x2,y2);
     cv::rectangle(dest,a,b,col,2,cv::LINE_AA);
     text(dest,(logo_?"标志 ":"五色石 ")+fmt(num(s,p+"score"),2),a.x,std::max(17,a.y-3),15,col);
     if(logo_)for(int k=0;k<9;++k){double u=num(s,p+"u"+std::to_string(k)),v=num(s,p+"v"+std::to_string(k));
      if(std::isfinite(u)&&std::isfinite(v)){auto q=point(u,v);cv::circle(dest,q,3,col,-1,cv::LINE_AA);text(dest,std::to_string(k),q.x+4,q.y,13,white_);}}
    }
    double cx=num(s,"cx"),cy=num(s,"cy"),u=num(s,"u"),v=num(s,"v");
    if(std::isfinite(cx)&&std::isfinite(cy))cv::drawMarker(dest,point(cx,cy),white_,cv::MARKER_CROSS,20,1,cv::LINE_AA);
    if(value(s,"pixel_reference")!="--"&&std::isfinite(u)&&std::isfinite(v)){
     cv::drawMarker(dest,point(u,v),col,cv::MARKER_CROSS,20,2,cv::LINE_AA);
     if(std::isfinite(cx)&&std::isfinite(cy))cv::line(dest,point(cx,cy),point(u,v),col,1,cv::LINE_AA);
    }
   }
   text(canvas_,!live?"相机断流 · 保留上一帧":r?"图像与检测相差 "+fmt(double(lag)/1e6,0)+" 毫秒":"视频独立播放",S+12,H-9,15,muted_);
  }else text(canvas_,"等待共享内存画面",S+165,H/2,22,muted_);
  text(canvas_,"相机 · 共享内存预览",S+12,19,16,white_);
  cv::imshow(title_,canvas_);
 }
};
int main(int argc,char** argv){
 rclcpp::init(argc,argv);cv::setNumThreads(1);
 try{
  const char* p=std::getenv("B54_RAW_PREVIEW_SHM");if(!p||!*p)throw std::runtime_error("shared preview session missing");
  nvwa_trt::RawPreviewShm reader(p,false);nvwa_trt::RawPreviewFrame frame;
  auto node=std::make_shared<Results>();rclcpp::executors::SingleThreadedExecutor ex;ex.add_node(node);
  std::unique_ptr<View> stone,logo;if(envOn("B54_STONE_ENGINE"))stone=std::make_unique<View>(false);
  if(envOn("B54_LOGO_ENGINE"))logo=std::make_unique<View>(true);
  if(!stone&&!logo){rclcpp::shutdown();return 0;}
  std::thread spin([&]{try{ex.spin();}catch(...){rclcpp::shutdown();}});
  auto stop=[&]{try{ex.cancel();}catch(...){}rclcpp::shutdown();if(spin.joinable())spin.join();};
  try{
   auto next=Clock::now();while(rclcpp::ok()){
    reader.read(frame);auto ns=nvwa_trt::rawMonotonicNs();bool live=frame.header.sequence&&ns>=frame.header.published_ns&&ns-frame.header.published_ns<300000000ULL;
    if(stone)stone->draw(frame,*node,live);if(logo)logo->draw(frame,*node,live);
    int key=cv::waitKey(1)&255;if(key==27||key=='q'||key=='Q')break;
    next+=33ms;if(next<Clock::now())next=Clock::now();std::this_thread::sleep_until(next);
   }
  }catch(...){stop();throw;}stop();cv::destroyAllWindows();
 }catch(const std::exception& e){fprintf(stderr,"B54 aux preview: %s\n",e.what());rclcpp::shutdown();return 1;}
 return 0;
}
