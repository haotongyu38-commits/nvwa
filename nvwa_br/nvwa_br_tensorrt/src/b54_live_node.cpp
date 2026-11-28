#include "b54_geometry.hpp"
#include "preview_shm.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/highgui.hpp>
#ifdef B54_FREETYPE
#include <opencv2/freetype.hpp>
#endif
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
using Image=sensor_msgs::msg::Image;
using Info=sensor_msgs::msg::CameraInfo;
using namespace b54;
template<class T> int64_t stamp(const T& m){return int64_t(m.header.stamp.sec)*1000000000LL+m.header.stamp.nanosec;}
template<class T> typename T::ConstSharedPtr nearest(const std::deque<typename T::ConstSharedPtr>& cache,const Image& rgb){
  typename T::ConstSharedPtr best;int64_t delta=12000001;
  for(const auto& x:cache){if(x->header.frame_id!=rgb.header.frame_id||stamp(*x)<=0)continue;const auto d=std::abs(stamp(*x)-stamp(rgb));if(d<delta){best=x;delta=d;}}
  return best;
}
static cv::Mat rgbMat(const Image& m){
  int channels=m.encoding=="mono8"?1:(m.encoding=="rgb8"||m.encoding=="bgr8")?3:(m.encoding=="rgba8"||m.encoding=="bgra8")?4:0;
  if(!channels||!m.width||!m.height||m.step<m.width*channels||m.data.size()<size_t(m.step)*m.height)throw std::runtime_error("invalid RGB layout");
  cv::Mat v(m.height,m.width,CV_MAKETYPE(CV_8U,channels),const_cast<uint8_t*>(m.data.data()),m.step),out;
  if(m.encoding=="bgr8")return v.clone();
  cv::cvtColor(v,out,channels==1?cv::COLOR_GRAY2BGR:channels==4?(m.encoding=="rgba8"?cv::COLOR_RGBA2BGR:cv::COLOR_BGRA2BGR):cv::COLOR_RGB2BGR);return out;
}
static cv::Mat depthMat(const Image& m){
  const int bytes=m.encoding=="16UC1"?2:m.encoding=="32FC1"?4:0;
  if(!bytes||m.is_bigendian||!m.width||!m.height||m.step<m.width*bytes||m.data.size()<size_t(m.step)*m.height)throw std::runtime_error("invalid depth layout");
  cv::Mat v(m.height,m.width,bytes==2?CV_16UC1:CV_32FC1,const_cast<uint8_t*>(m.data.data()),m.step),out;
  v.convertTo(out,CV_32F,bytes==2?.001:1.);return out;
}
class Mailbox {
  std::string path_;int fd_=-1;void* map_=MAP_FAILED;uint64_t seq_=0;
public:
  explicit Mailbox(std::string path):path_(std::move(path)){}
  ~Mailbox(){if(map_!=MAP_FAILED)::munmap(map_,nvwa_trt::PreviewShm::mapping_size);if(fd_>=0)::close(fd_);}
  bool read(cv::Mat& dst,uint64_t& time){
    if(path_.empty())return false;
    if(map_==MAP_FAILED){
      int fd=::open(path_.c_str(),O_RDONLY|O_CLOEXEC|O_NOFOLLOW);if(fd<0)return false;
      off_t bytes=::lseek(fd,0,SEEK_END);if(bytes!=off_t(nvwa_trt::PreviewShm::mapping_size)){::close(fd);return false;}
      map_=::mmap(nullptr,bytes,PROT_READ,MAP_SHARED,fd,0);if(map_==MAP_FAILED){::close(fd);return false;}fd_=fd;
    }
    if(::flock(fd_,LOCK_SH|LOCK_NB)!=0)return false;
    nvwa_trt::PreviewHeader h{};std::memcpy(&h,map_,sizeof(h));bool good=false;
    try{
      if(h.sequence&&h.sequence!=seq_&&h.width==640&&(h.height==360||h.height==720)&&h.stride==1920&&h.bytes==h.stride*h.height){
        dst=cv::Mat(int(h.height),640,CV_8UC3,static_cast<uint8_t*>(map_)+sizeof(h)).clone();seq_=h.sequence;time=h.published_ns;good=true;
      }
    }catch(...){::flock(fd_,LOCK_UN);throw;}
    ::flock(fd_,LOCK_UN);return good;
  }
};
struct Frame {Image::ConstSharedPtr rgb,depth;Info::ConstSharedPtr info;Clock::time_point arrival;};
struct Snapshot {cv::Mat rgb,depth;Result result;Clock::time_point arrival;double ms=0,skew=0;};
class Live : public rclcpp::Node{
  std::mutex m_;std::condition_variable cv_;bool stop_=false;std::thread worker_;
  std::deque<std::pair<Image::ConstSharedPtr,Clock::time_point>> rgb_;
  std::deque<Image::ConstSharedPtr> depth_;std::deque<Info::ConstSharedPtr> info_;
  std::shared_ptr<Frame> pending_;std::shared_ptr<Snapshot> latest_;
  int64_t last_=0;int stride_;V up_;bool gravity_;
  rclcpp::Subscription<Image>::SharedPtr r_,d_;rclcpp::Subscription<Info>::SharedPtr k_;
  template<class Q,class T> void push(Q& q,T x){q.push_back(std::move(x));while(q.size()>6)q.pop_front();}
  void match(){
    for(auto i=rgb_.rbegin();i!=rgb_.rend();++i){
      const auto& r=i->first;const auto s=stamp(*r);if(s<=last_||r->header.frame_id.empty())continue;
      auto d=nearest<Image>(depth_,*r);auto k=nearest<Info>(info_,*r);
      if(!d||!k||std::abs(stamp(*d)-stamp(*k))>12000000||d->width!=r->width||d->height!=r->height)continue;
      last_=s;if(pending_)++dropped;pending_=std::make_shared<Frame>(Frame{r,d,k,i->second});cv_.notify_one();break;
    }
  }
  void work(){
    for(;;){
      std::shared_ptr<Frame> f;{std::unique_lock<std::mutex> l(m_);cv_.wait(l,[&]{return stop_||pending_;});if(stop_)return;f=std::move(pending_);}
      if(Clock::now()-f->arrival>250ms){++dropped;continue;}
      try{
        const auto begin=Clock::now();auto s=std::make_shared<Snapshot>();s->arrival=f->arrival;
        s->rgb=rgbMat(*f->rgb);s->depth=depthMat(*f->depth);
        const auto& ci=*f->info;
        if(ci.width!=f->rgb->width||ci.height!=f->rgb->height||ci.k[0]<=0||ci.k[4]<=0||
          !std::all_of(ci.k.begin(),ci.k.end(),[](double x){return std::isfinite(x);})||
          !std::all_of(ci.d.begin(),ci.d.end(),[](double x){return std::isfinite(x);})||
          (ci.distortion_model!="plumb_bob"&&ci.distortion_model!="rational_polynomial"&&!ci.distortion_model.empty())||
          !(ci.d.empty()||ci.d.size()==4||ci.d.size()==5||ci.d.size()==8||ci.d.size()==12||ci.d.size()==14)||
          (ci.distortion_model.empty()&&std::any_of(ci.d.begin(),ci.d.end(),[](double x){return x!=0.;})))throw std::runtime_error("invalid CameraInfo");
        cv::Mat K(3,3,CV_64F,const_cast<double*>(ci.k.data())),D(ci.d,true);
        if(gravity_)s->result=detect(s->depth,s->rgb,K,D,up_,stride_);
        else {int valid=0,usable=0;for(int y=0;y<s->depth.rows;++y)for(int x=0;x<s->depth.cols;++x){float z=s->depth.at<float>(y,x);valid+=std::isfinite(z)&&z>0;usable+=std::isfinite(z)&&z>=.35&&z<=4.;}s->result.valid=double(valid)/s->depth.total();s->result.usable=double(usable)/s->depth.total();}
        s->ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();s->skew=(stamp(*f->depth)-stamp(*f->rgb))*1e-6;
        std::lock_guard<std::mutex> l(m_);if(Clock::now()-f->arrival>250ms){++dropped;continue;}latest_=std::move(s);++done;
      }catch(const std::exception& e){++errors;{std::lock_guard<std::mutex> l(m_);latest_.reset();}RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"geometry: %s",e.what());}
    }
  }
public:
  std::atomic<uint64_t> received{0},done{0},dropped{0},errors{0};
  Live():Node("b54_live_cpp"){
    stride_=declare_parameter<int>("stride",4);if(stride_<2||stride_>16)throw std::invalid_argument("stride 2..16");
    gravity_=declare_parameter<bool>("assume_level",false);
    up_=V(0,-1,0);auto u=declare_parameter<std::vector<double>>("optical_up",std::vector<double>{});
    if(!u.empty()){if(u.size()!=3)throw std::invalid_argument("optical_up must have 3 elements");up_=V(u[0],u[1],u[2]);if(!up_.allFinite()||up_.norm()<1e-8)throw std::invalid_argument("invalid optical_up");gravity_=true;}
    const auto qos=rclcpp::SensorDataQoS().keep_last(3);
    r_=create_subscription<Image>("/br/wrist/color/image_raw",qos,[this](Image::ConstSharedPtr x){std::lock_guard<std::mutex> l(m_);++received;push(rgb_,std::make_pair(x,Clock::now()));match();});
    d_=create_subscription<Image>("/br/wrist/aligned_depth_to_color/image_raw",qos,[this](Image::ConstSharedPtr x){std::lock_guard<std::mutex> l(m_);push(depth_,x);match();});
    k_=create_subscription<Info>("/br/wrist/color/camera_info",qos,[this](Info::ConstSharedPtr x){std::lock_guard<std::mutex> l(m_);push(info_,x);match();});
    worker_=std::thread([this]{work();});
  }
  ~Live() override{{std::lock_guard<std::mutex> l(m_);stop_=true;pending_.reset();}cv_.notify_all();if(worker_.joinable())worker_.join();}
  std::shared_ptr<Snapshot> snapshot(){std::lock_guard<std::mutex> l(m_);return latest_;}
  Image::ConstSharedPtr raw(){std::lock_guard<std::mutex> l(m_);return rgb_.empty()||Clock::now()-rgb_.back().second>250ms?nullptr:rgb_.back().first;}
  bool gravity()const{return gravity_;}
};
class Text{
#ifdef B54_FREETYPE
  cv::Ptr<cv::freetype::FreeType2> font_;
#endif
public:
  Text(){
#ifdef B54_FREETYPE
    try{font_=cv::freetype::createFreeType2();const char* p=std::getenv("B54_FONT");font_->loadFontData(p?p:"/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",p?0:2);}catch(...){font_.release();}
#endif
  }
  void put(cv::Mat& img,const std::string& zh,const std::string& en,cv::Point at,int size,cv::Scalar c){
#ifdef B54_FREETYPE
    if(font_){font_->putText(img,zh,at,size,c,-1,cv::LINE_AA,true);return;}
#endif
    (void)zh;cv::putText(img,en,at,cv::FONT_HERSHEY_SIMPLEX,size/34.,c,1,cv::LINE_AA);
  }
};
static cv::Mat annotate(const Snapshot& s,bool depth,bool all){
  cv::Mat img;
  if(depth){cv::Mat z8;s.depth.convertTo(z8,CV_8U,255./4.);cv::applyColorMap(255-z8,img,cv::COLORMAP_TURBO);cv::Mat valid;cv::compare(s.depth,0,valid,cv::CMP_GT);cv::bitwise_not(valid,valid);img.setTo(cv::Scalar(0,0,0),valid);}
  else img=s.rgb.clone();
  cv::resize(img,img,{640,360});
  auto pt=[&](cv::Point p){return cv::Point(p.x*640/s.rgb.cols,p.y*360/s.rgb.rows);};
  for(const auto& p:s.result.patches){
    if(!p.kind&&!all)continue;
    cv::Scalar col=p.kind==1?cv::Scalar(0,220,255):p.kind?(p.color==1?cv::Scalar(255,190,60):cv::Scalar(70,100,255)):cv::Scalar(130,130,130);
    std::vector<cv::Point> hull;for(auto q:p.hull)hull.push_back(pt(q));
    if(hull.size()>2)cv::polylines(img,std::vector<std::vector<cv::Point>>{hull},true,col,p.kind?2:1,cv::LINE_AA);
    const auto a=pt(p.box.tl());
    const std::string name=p.kind==1?"TOP?":p.kind==2?"BASE?":p.kind==3?"2BASE INF":"PLANE";
    cv::putText(img,name+cv::format(" %.0fx%.0f",p.width*1000,p.height*1000)+(p.horizontal?" H":""),{a.x,std::max(40,a.y-4)},cv::FONT_HERSHEY_SIMPLEX,.4,col,1,cv::LINE_AA);
    if(p.split_line.size()==2){
      auto u=pt(p.split_line[0]),v=pt(p.split_line[1]);const double len=cv::norm(v-u);
      if(len>1.)for(double k=0;k<len;k+=10.)cv::line(img,u+(v-u)*(k/len),u+(v-u)*(std::min(k+5.,len)/len),{80,210,255},1);
    }
  }
  for(const auto& t:s.result.towers){
    auto a=pt(t.box.tl()),b=pt(t.box.br());cv::Scalar col(255,220,40);
    for(int dx:{-1,1})for(int dy:{-1,1}){cv::Point q(dx==1?a.x:b.x,dy==1?a.y:b.y);
      for(auto v:{cv::Point(dx,0),cv::Point(0,dy)})for(int k=0;k<18;k+=t.inferred?6:18)cv::line(img,q+v*k,q+v*(k+(t.inferred?3:18)),col,2,cv::LINE_AA);}
    cv::putText(img,"T "+std::to_string(t.layers)+"/3"+(t.inferred?" INF":""),{a.x,std::min(350,b.y+14)},cv::FONT_HERSHEY_SIMPLEX,.5,col,2);
  }
  return img;
}
int main(int argc,char** argv){
  rclcpp::init(argc,argv);cv::setNumThreads(1);
  auto node=std::make_shared<Live>();auto path=node->declare_parameter<std::string>("preview_shm_path","");
  Mailbox mailbox(path);Text text;
  rclcpp::executors::SingleThreadedExecutor ex;ex.add_node(node);
  std::thread spin([&]{ex.spin();});
  try{
    const std::string win="MEIC_nvwa_vision_debug";cv::namedWindow(win,cv::WINDOW_NORMAL);cv::resizeWindow(win,1120,720);
    cv::Mat old,blank(360,640,CV_8UC3,cv::Scalar(12,18,24)),upper=blank.clone(),lower=blank.clone(),panel;
    uint64_t oldstamp=0,oldn=0,oldg=0;double fps=0,gfps=0;auto tick=Clock::now(),next=Clock::now();
    std::shared_ptr<Snapshot> last;Image::ConstSharedPtr rawlast;cv::Mat rawimg=blank.clone();
    bool depth=false,all=false,compare=false,seen=false,was_fresh=false;
    while(rclcpp::ok()){
      const auto begin=Clock::now();mailbox.read(old,oldstamp);
      auto raw=node->raw();if(raw&&raw!=rawlast){try{cv::resize(rgbMat(*raw),rawimg,{640,360});}catch(...){rawimg=blank.clone();}rawlast=raw;}
      struct timespec ts{};::clock_gettime(CLOCK_MONOTONIC,&ts);const auto now=uint64_t(ts.tv_sec)*1000000000ULL+uint64_t(ts.tv_nsec);
      bool oldfresh=!old.empty()&&now>=oldstamp&&now-oldstamp<=250000000ULL;
      upper=oldfresh?old(cv::Rect(0,0,640,360)).clone():raw?rawimg.clone():blank.clone();
      auto s=node->snapshot();bool fresh=s&&begin-s->arrival<=250ms;
      if(fresh&&s!=last){lower=annotate(*s,depth,all);last=s;}
      const bool old_compare=compare&&oldfresh&&old.rows==720;
      cv::Mat bottom=old_compare?old(cv::Rect(0,360,640,360)).clone():fresh?lower.clone():blank.clone();
      cv::rectangle(upper,{0,0,640,26},{18,24,32},-1);text.put(upper,oldfresh?"原始双模型（独立帧）":"实时 RGB",oldfresh?"B53 YOLO / independent frame":"LIVE RGB",{8,20},17,{230,240,245});
      cv::rectangle(bottom,{0,0,640,26},{18,24,32},-1);text.put(bottom,old_compare?"旧几何对照":fresh?"B54 局部平面与整塔候选":"等待同步 / 已过期",old_compare?"B53 geometry comparison":fresh?"B54 local planes / candidates":"WAIT RGB-D / STALE",{8,20},17,{230,240,245});
      if(begin-tick>=1s){double dt=std::chrono::duration<double>(begin-tick).count();auto n=node->received.load(),g=node->done.load();fps=(n-oldn)/dt;gfps=(g-oldg)/dt;oldn=n;oldg=g;tick=begin;}
      if(panel.empty()||begin>=next||fresh!=was_fresh){
        was_fresh=fresh;
        next=begin+200ms;panel=cv::Mat(720,480,CV_8UC3,cv::Scalar(35,25,16));
        auto p=[&](int y,std::string zh,std::string en,int size=18,cv::Scalar c={230,240,245}){text.put(panel,zh,en,{18,y},size,c);};
        p(38,"MEIC · B54 原生 C++","MEIC B54 native C++",25);p(65,"只读候选 / 非控制授权","READ ONLY / NO ACTUATION",15,{185,170,150});
        for(int y:{85,215,380})cv::rectangle(panel,{12,y,456,y==85?115:y==215?150:260},{53,39,26},-1);
        p(112,"实时性能","PERFORMANCE",20,{220,210,100});p(144,cv::format("RGB %.1f  几何 %.1f FPS",fps,gfps),cv::format("RGB %.1f GEO %.1f FPS",fps,gfps));
        p(173,"丢帧 "+std::to_string(node->dropped.load())+"  错误 "+std::to_string(node->errors.load()),"Dropped "+std::to_string(node->dropped.load())+" errors "+std::to_string(node->errors.load()),15);
        p(243,"深度与重力","DEPTH / GRAVITY",20,{220,210,100});
        p(273,node->gravity()?"外部向量或水平假设（未校验）":"缺重力：仅统计深度",node->gravity()?"Unverified up vector / level":"No gravity: quality only",15,{80,210,255});
        p(407,"物料与整塔候选","MATERIAL / TOWER",20,{220,210,100});
        if(fresh){
          p(304,cv::format("有效深度 %.1f%%  耗时 %.1f ms",s->result.valid*100,s->ms),cv::format("Valid %.1f%%  %.1f ms",s->result.valid*100,s->ms));
          p(333,cv::format("同步 %.1f ms  帧龄 %.0f ms",s->skew,std::chrono::duration<double,std::milli>(begin-s->arrival).count()),cv::format("Sync %.1f ms  age %.0f ms",s->skew,std::chrono::duration<double,std::milli>(begin-s->arrival).count()),15);
          int count=0;for(const auto& q:s->result.patches)count+=q.kind!=0;
          p(438,"尺寸候选 "+std::to_string(count)+"  整塔 "+std::to_string(s->result.towers.size()),"Size "+std::to_string(count)+" towers "+std::to_string(s->result.towers.size()));
          int row=0;for(const auto& q:s->result.patches)if(q.kind&&row<5){
            std::string name=q.kind==1?"塔顶候选":q.kind==2?"塔基候选":"双层推断";
            std::string dir=q.direction==0?" 红上?":q.direction==2?" 蓝上?":q.direction==1?" 双色上?":"";
            p(468+row*24,name+cv::format(" %.0f×%.0f mm",q.width*1000,q.height*1000)+dir,
              (q.kind==1?"TOP?":q.kind==2?"BASE?":"2BASE INF")+cv::format(" %.0fx%.0f mm",q.width*1000,q.height*1000)+(q.direction==0?" RED?":q.direction==2?" BLUE?":q.direction==1?" MIXED?":""),15);++row;
          }
        }else p(438,"当前无有效几何","No fresh geometry",18,{80,210,255});
        p(676,"D 深度  A 全平面  B 旧版  Q 退出","D depth A all B old Q quit",15);p(701,"颜色轴仅候选，未验证放平","Color axis only / flatness unverified",15);
      }
      cv::Mat left,out;cv::vconcat(upper,bottom,left);cv::hconcat(left,panel,out);cv::imshow(win,out);
      int key=cv::waitKey(1)&255;if(key==27||key=='q')break;if(key=='d'){depth=!depth;last.reset();compare=false;}if(key=='a'){all=!all;last.reset();}if(key=='b'&&old.rows==720)compare=!compare;
      double vis=cv::getWindowProperty(win,cv::WND_PROP_VISIBLE);if(seen&&vis<1)break;seen|=vis>=1;
      std::this_thread::sleep_until(begin+33ms);
    }
  }catch(const std::exception& e){RCLCPP_ERROR(node->get_logger(),"%s",e.what());ex.cancel();spin.join();rclcpp::shutdown();return 1;}
  ex.cancel();spin.join();cv::destroyAllWindows();node.reset();rclcpp::shutdown();return 0;
}
