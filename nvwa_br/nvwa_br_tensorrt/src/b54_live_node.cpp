#include <map>
#include <iomanip>
#include <fstream>
#include <cmath>
#include <vector>
#include "b54_hatch.hpp"
#include <nvwa_common/tower_team_preview.hpp>
#include "b54_geometry.hpp"
#include "preview_shm.hpp"
#include "raw_preview_shm.hpp"
#include "b54_tower_flow.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <opencv2/highgui.hpp>
#include "b54_chinese_text.hpp"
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
using Diag=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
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
  std::string path_;int fd_=-1;void* map_=MAP_FAILED;uint64_t seq_=0;size_t mapped_size_=0;
public:
  explicit Mailbox(std::string path):path_(std::move(path)){}
  ~Mailbox(){if(map_!=MAP_FAILED)::munmap(map_,mapped_size_);if(fd_>=0)::close(fd_);}
  bool read(cv::Mat& dst,uint64_t& time,Diag::ConstSharedPtr& task){
    if(path_.empty())return false;
    if(map_==MAP_FAILED){
      int fd=::open(path_.c_str(),O_RDONLY|O_CLOEXEC|O_NOFOLLOW);if(fd<0)return false;
      off_t bytes=::lseek(fd,0,SEEK_END);if(bytes!=off_t(nvwa_trt::PreviewShm::mapping_size)&&bytes!=off_t(nvwa_trt::PreviewShm::task_mapping_size)){::close(fd);return false;}
      map_=::mmap(nullptr,bytes,PROT_READ,MAP_SHARED,fd,0);if(map_==MAP_FAILED){::close(fd);return false;}fd_=fd;mapped_size_=size_t(bytes);
    }
    if(::flock(fd_,LOCK_SH|LOCK_NB)!=0)return false;
    nvwa_trt::PreviewHeader h{};std::memcpy(&h,map_,sizeof(h));bool good=false;
    std::vector<uint8_t> task_data;int64_t task_stamp=0;
    try{
      if(h.sequence&&h.sequence!=seq_&&h.width==640&&(h.height==360||h.height==720)&&h.stride==1920&&h.bytes==h.stride*h.height){
        dst=cv::Mat(int(h.height),640,CV_8UC3,static_cast<uint8_t*>(map_)+sizeof(h)).clone();seq_=h.sequence;time=h.published_ns;good=true;
        if(mapped_size_==nvwa_trt::PreviewShm::task_mapping_size){
          const auto* trailer=static_cast<const uint8_t*>(map_)+nvwa_trt::PreviewShm::mapping_size;
          nvwa_trt::PreviewTaskHeader th{};std::memcpy(&th,trailer,sizeof(th));
          if(th.sequence==h.sequence&&th.stamp_ns>0&&th.bytes>0&&th.bytes<=nvwa_trt::PreviewShm::task_capacity){
            task_data.assign(trailer+sizeof(th),trailer+sizeof(th)+th.bytes);task_stamp=th.stamp_ns;
          }
        }
      }
    }catch(...){::flock(fd_,LOCK_UN);throw;}
    ::flock(fd_,LOCK_UN);
    if(good){
      task.reset();
      if(!task_data.empty()){
        try{
          rclcpp::SerializedMessage msg(task_data.size());
          auto& buffer=msg.get_rcl_serialized_message();
          std::memcpy(buffer.buffer,task_data.data(),task_data.size());buffer.buffer_length=task_data.size();
          rclcpp::Serialization<Diag> serializer;auto decoded=std::make_shared<Diag>();
          serializer.deserialize_message(&msg,decoded.get());
          if(stamp(*decoded)==task_stamp)task=std::move(decoded);
        }catch(const std::exception&){/* Never substitute unrelated task data. */}
      }
    }
    return good;
  }
};
struct Frame {Image::ConstSharedPtr rgb,depth;Info::ConstSharedPtr info;Clock::time_point arrival;};
struct Snapshot {cv::Mat rgb,depth,K,D;Result result;std::array<double,3> up{};Clock::time_point arrival;double ms=0,skew=0;};
class Live : public rclcpp::Node{
  std::mutex m_;std::condition_variable cv_;bool stop_=false;std::thread worker_;
  std::deque<std::pair<Image::ConstSharedPtr,Clock::time_point>> rgb_;
  std::deque<Image::ConstSharedPtr> depth_;std::deque<Info::ConstSharedPtr> info_;
  std::shared_ptr<Frame> pending_;std::shared_ptr<Snapshot> latest_;
  int64_t last_=0;int stride_;V up_;bool gravity_,experimental_,geometry_diagnostics_;
  Diag::ConstSharedPtr task_,stats_;Clock::time_point task_at_{},stats_at_{};
  rclcpp::Subscription<Diag>::SharedPtr task_sub_,stats_sub_;
  rclcpp::Publisher<Diag>::SharedPtr gui_trace_;
  rclcpp::Subscription<Image>::SharedPtr r_,d_;rclcpp::Subscription<Info>::SharedPtr k_;
  template<class Q,class T> void push(Q& q,T x){q.push_back(std::move(x));while(q.size()>6)q.pop_front();}
  void match(){
    for(auto i=rgb_.rbegin();i!=rgb_.rend();++i){
      const auto& r=i->first;const auto s=stamp(*r);if(s<=last_||r->header.frame_id.empty())continue;
      auto d=nearest<Image>(depth_,*r);auto k=nearest<Info>(info_,*r);
      if(!d||!k||std::abs(stamp(*d)-stamp(*k))>12000000||d->width!=r->width||d->height!=r->height)continue;
      ++matched;last_=s;if(pending_)++dropped;pending_=std::make_shared<Frame>(Frame{r,d,k,i->second});cv_.notify_one();break;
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
        s->K=K.clone();s->D=D.clone();s->up={up_.x(),up_.y(),up_.z()};
        if(gravity_){
          s->result=detect(s->depth,s->rgb,K,D,up_,stride_);
          if(!s->result.log_summary.empty())RCLCPP_INFO_THROTTLE(get_logger(),*get_clock(),1000,"%s",s->result.log_summary.c_str());
        }
        else {int valid=0,usable=0;for(int y=0;y<s->depth.rows;++y)for(int x=0;x<s->depth.cols;++x){float z=s->depth.at<float>(y,x);valid+=std::isfinite(z)&&z>0;usable+=std::isfinite(z)&&z>=.35&&z<=4.;}s->result.valid=double(valid)/s->depth.total();s->result.usable=double(usable)/s->depth.total();}
        s->ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();s->skew=(stamp(*f->depth)-stamp(*f->rgb))*1e-6;
        std::lock_guard<std::mutex> l(m_);if(Clock::now()-f->arrival>250ms){++dropped;continue;}latest_=std::move(s);++done;
      }catch(const std::exception& e){++errors;{std::lock_guard<std::mutex> l(m_);latest_.reset();}RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"geometry: %s",e.what());}
    }
  }
public:
  std::atomic<uint64_t> received{0},depth_received{0},info_received{0},matched{0},done{0},dropped{0},errors{0};
  Live():Node("b54_live_cpp"){
    experimental_=declare_parameter<bool>("experimental_geometry",false);
    geometry_diagnostics_=declare_parameter<bool>("geometry_diagnostics",false);
    stride_=declare_parameter<int>("stride",-1);  // B131: -1 = auto
    if((stride_<2&&stride_!=-1)||stride_>16)throw std::invalid_argument("stride -1(auto) or 2..16");
    gravity_=declare_parameter<bool>("assume_level",false);
    up_=V(0,-1,0);auto u=declare_parameter<std::vector<double>>("optical_up",std::vector<double>{});
    if(!u.empty()){if(u.size()!=3)throw std::invalid_argument("optical_up must have 3 elements");up_=V(u[0],u[1],u[2]);if(!up_.allFinite()||up_.norm()<1e-8)throw std::invalid_argument("invalid optical_up");gravity_=true;}
    const auto qos=rclcpp::SensorDataQoS().keep_last(3);
    task_sub_=create_subscription<Diag>("/br/diagnostics/b53_task_preview",qos,[this](Diag::ConstSharedPtr x){
      std::lock_guard<std::mutex> l(m_);task_=std::move(x);task_at_=Clock::now();});
    stats_sub_=create_subscription<Diag>("/br/diagnostics/box_pipeline_stats",qos,[this](Diag::ConstSharedPtr x){
      std::lock_guard<std::mutex> l(m_);stats_=std::move(x);stats_at_=Clock::now();});
    if(const char* flag=std::getenv("B54_JITTER_AUDIT");flag&&std::string(flag)=="1")
      gui_trace_=create_publisher<Diag>("/br/diagnostics/b54_gui_trace",rclcpp::QoS(20).best_effort());
    RCLCPP_INFO(get_logger(),"[b54_geo_mode] experimental=%d diagnostic=%d gravity=%d stride=%d",int(experimental_),int(geometry_diagnostics_),int(gravity_),stride_);
    if(!experimental_&&!geometry_diagnostics_)return; // Normal mode has no duplicate RGB-D readers.
    if(geometry_diagnostics_&&!gravity_)RCLCPP_WARN(get_logger(),"[b54_geo_mode] no gravity reference; DSU classification will not run");
    r_=create_subscription<Image>("/br/wrist/color/image_raw",qos,[this](Image::ConstSharedPtr x){std::lock_guard<std::mutex> l(m_);++received;push(rgb_,std::make_pair(x,Clock::now()));match();});
    d_=create_subscription<Image>("/br/wrist/aligned_depth_to_color/image_raw",qos,[this](Image::ConstSharedPtr x){std::lock_guard<std::mutex> l(m_);++depth_received;push(depth_,x);match();});
    k_=create_subscription<Info>("/br/wrist/color/camera_info",qos,[this](Info::ConstSharedPtr x){std::lock_guard<std::mutex> l(m_);++info_received;push(info_,x);match();});
    worker_=std::thread([this]{work();});
  }
  ~Live() override{{std::lock_guard<std::mutex> l(m_);stop_=true;pending_.reset();}cv_.notify_all();if(worker_.joinable())worker_.join();}
  std::shared_ptr<Snapshot> snapshot(){std::lock_guard<std::mutex> l(m_);return latest_;}
  Image::ConstSharedPtr raw(){std::lock_guard<std::mutex> l(m_);return rgb_.empty()||Clock::now()-rgb_.back().second>250ms?nullptr:rgb_.back().first;}
  void traceGui(uint64_t shm_ns,bool oldfresh,bool lower_shm,int64_t task_ns,
                const std::string& sequence,const std::string& state,const std::string& context,
                const std::string& action,bool rebuilt,const std::string& segment,
                bool flow_shown,int flow_inliers,double flow_rms,int64_t flow_stamp,const std::string& flow_box,
                const std::string& flow_sequence,const std::string& flow_state,double flow_ms,bool flow_mode,
                const std::string& result_label,bool result_current,
                const std::string& result_status,const std::string& veto_sources){
    if(!gui_trace_)return;
    Diag msg;msg.header.stamp=now();Status row;row.name="b54/trace/gui";
    const auto put=[&](const std::string& k,const std::string& v){
      diagnostic_msgs::msg::KeyValue kv;kv.key=k;kv.value=v;row.values.push_back(std::move(kv));
    };
    struct timespec ts{};::clock_gettime(CLOCK_MONOTONIC,&ts);
    put("monotonic_ns",std::to_string(uint64_t(ts.tv_sec)*1000000000ULL+uint64_t(ts.tv_nsec)));
    put("shm_ns",std::to_string(shm_ns));put("upper_shm",oldfresh?"true":"false");
    put("lower_shm",lower_shm?"true":"false");put("panel_task_stamp_ns",std::to_string(task_ns));
    put("panel_task_sequence",sequence);put("panel_state",state);put("panel_context",context);
    put("panel_action",action);put("panel_rebuilt",rebuilt?"true":"false");
    put("motion_segment",segment);put("flow_shown",flow_shown?"true":"false");
    put("flow_inliers",std::to_string(flow_inliers));put("flow_rms_px",std::to_string(flow_rms));
    put("flow_target_stamp_ns",std::to_string(flow_shown?flow_stamp:0));
    put("flow_box_native",flow_box);
    put("flow_source_sequence",flow_sequence);put("flow_state",flow_state);
    put("flow_worker_ms",std::to_string(flow_ms));put("flow_mode",flow_mode?"true":"false");
    put("panel_result_label",result_label);put("panel_result_current",result_current?"true":"false");
    put("panel_result_status",result_status);put("panel_veto_sources",veto_sources);
    msg.status.push_back(std::move(row));gui_trace_->publish(msg);
  }
  bool gravity()const{return gravity_;}
  bool experimental()const{return experimental_;}
  Diag::ConstSharedPtr task(){
    std::lock_guard<std::mutex> l(m_);
    if(!task_||Clock::now()-task_at_>250ms)return {};
    const auto age=now().nanoseconds()-stamp(*task_);
    return age>=0&&age<=250000000LL?task_:nullptr;
  }
  Diag::ConstSharedPtr stats(){
    std::lock_guard<std::mutex> l(m_);
    return stats_&&Clock::now()-stats_at_<=3s?stats_:nullptr;
  }
};
class Text{
  b54::ChineseText font_;
public:
  void put(cv::Mat& img,const std::string& zh,const std::string&,cv::Point at,int size,cv::Scalar c){
    font_.put(img,zh,at,size,c);
  }
};
static std::string field(const Status& s,const std::string& key,const std::string& fallback="--"){
  for(const auto& v:s.values)if(v.key==key)return v.value;return fallback;
}
static std::string field(const Diag::ConstSharedPtr& d,const std::string& key,const std::string& fallback="--"){
  return d&&!d->status.empty()?field(d->status.front(),key,fallback):fallback;
}
// Compact competition view. Uses only the structured rows belonging to
// the same acquisition as the lower image, never cached tower summaries.
static void drawTowerCards(cv::Mat& panel,Text& text,const Diag::ConstSharedPtr& evidence,
                           const std::string& target,const std::string& rgb,const std::string& geo,
                           const std::string& pose,const std::string& seg,const std::string& depth,
                           const std::string& sync,const std::string& gravity,const std::string& xyz,
                           const std::string& rpy){
  panel.setTo(cv::Scalar(27,23,19));
  const cv::Scalar white(235,240,245),muted(160,170,180),green(105,220,120),amber(80,205,255);
  const cv::Scalar red(65,75,235),blue(240,125,45),gray(120,130,140);
  const auto put=[&](const std::string& s,int x,int y,int size,cv::Scalar c){
    text.put(panel,s,s,{x,y},size,c);
  };
  struct Card {std::string id,code,structure,source,up,relation,flip;bool current=false,top_current=false,observed_only=false,bottom_occluded=false,top_candidate=false,depth_missing=false,rgbd_pair=false,top_contact=false;
    std::array<bool,3> measured{};};
  std::vector<Card> cards;
  for(int i=0;i<32;++i){
    const auto id=field(evidence,"tower_card_id_"+std::to_string(i),"");
    if(id.empty())break;
    Card c;c.id=id;c.code=field(evidence,"tower_debug_code_"+id,"--");
    c.structure=field(evidence,"tower_debug_structure_"+id);
    c.source=field(evidence,"tower_debug_source_"+id);
    c.up=field(evidence,"tower_card_top_visual_"+id);
    c.top_current=field(evidence,"tower_card_top_current_"+id)=="true";
    c.relation=field(evidence,"tower_team_relation_"+id);
    c.flip=field(evidence,"tower_team_flip_"+id);
    c.current=field(evidence,"tower_card_current_"+id)=="true";
    c.observed_only=field(evidence,"tower_card_observed_only_"+id)=="true";
    c.bottom_occluded=field(evidence,"tower_card_bottom_occluded_"+id)=="true";
    c.rgbd_pair=field(evidence,"tower_card_rgbd_pair_"+id)=="true";
    c.top_contact=field(evidence,"tower_card_top_contact_"+id)=="true";
    c.top_candidate=field(evidence,"tower_card_top_candidate_"+id)=="true";
    c.depth_missing=field(evidence,"tower_card_depth_missing_"+id)=="true";
    std::stringstream ss(field(evidence,"tower_card_measured_"+id,"0,0,0"));
    std::string v;for(int k=0;k<3&&std::getline(ss,v,',');++k)c.measured[k]=!v.empty()&&v!="0";
    cards.push_back(std::move(c));
  }
  std::sort(cards.begin(),cards.end(),[](const Card& a,const Card& b){
    if(a.current!=b.current)return a.current>b.current;
    return a.id.size()!=b.id.size()?a.id.size()<b.id.size():a.id<b.id;
  });
  [[gnu::used]] static constexpr char card_schema[]="B123_TOWER_CARDS_V4";
  if(evidence&&field(evidence,"tower_card_schema")!=card_schema){
    put("塔卡协议不匹配",24,80,27,amber);
    put("请重新编译 B123 推理节点",24,125,20,white);
    put("V 详细数据 / Q 退出",16,703,16,muted);
    return;
  }
  const auto current=std::count_if(cards.begin(),cards.end(),[](const Card& c){return c.current;});
  const auto full=std::count_if(cards.begin(),cards.end(),[](const Card& c){return c.current&&c.structure=="FULL";});
  const auto contact=std::count_if(cards.begin(),cards.end(),[](const Card& c){return c.current&&c.top_contact;});
  // The tower count on this panel is the DISPLAYED card count. A card kept on
  // screen through a short evidence gap by the display hysteresis is shown in
  // grey and counted in "历史", never as current: the panel must not flicker
  // while still reporting exactly how much of it is fresh this frame.
  const auto displayed=int(cards.size());
  const auto far_view=field(evidence,"b131_view","");
  const bool far_pair=far_view=="PAIR_SPANS"||far_view=="PAIR_INFERRED";
  const auto reds=field(evidence,"b131_red_pairs","0"),blues=field(evidence,"b131_blue_pairs","0");
  const bool components=cards.size()<=6&&(reds!="0"||blues!="0");
  const bool far_hint=components||far_pair||far_view=="UNSPLIT";
  // All three counts are ALWAYS printed. The first line used to grow and lose a
  // whole "(当前 X)" suffix whenever a card was held, so the line changed shape
  // at exactly the moments the evidence was already shaking (2026-12-22
  // sessions: 15 and 6 hold starts; 36 and 15 first-line text changes). Only
  // the digits move now, and the hold count is labelled on the line that
  // reports the grey card, so a held card is explained rather than hidden.
  // Nothing is smoothed: "当前" stays the honest per-frame fresh count.
  const auto held_count=size_t(displayed)-size_t(current);
  put("显示 "+std::to_string(displayed)+" 座塔（当前 "+std::to_string(current)+
      " · 保持 "+std::to_string(held_count)+"）",16,34,24,white);
  put("完整 "+std::to_string(full)+"   三层接触 "+std::to_string(contact)+
      "   待确认 "+std::to_string(current-full-contact)+
      "   历史 "+std::to_string(cards.size()-size_t(current)),16,66,17,muted);
  put(target=="RED_UP"?"红队":target=="BLUE_UP"?"蓝队":"队伍未设",16,95,18,
      target=="RED_UP"?red:target=="BLUE_UP"?blue:muted);
  put("RGB "+rgb+"  GEO "+geo+" FPS",130,95,15,muted);
  cv::line(panel,{12,108},{468,108},gray,1,cv::LINE_AA);
  if(cards.empty()){
    if(!far_hint)put(evidence?"暂无确认塔体":"等待同步观测",92,205,22,amber);
  }else{
    const int n=std::min<int>(9,int(cards.size()));
    const int cols=3,rows=(n+cols-1)/cols;
    const int w=(456-(cols-1)*8)/cols,h=std::min(112,(328-(rows-1)*6)/rows);
    for(int i=0;i<n;++i){
      const auto& c=cards[size_t(i)];
      const int x=12+(i%cols)*(w+8),y=118+(i/cols)*(h+6),cx=x+w/2;
      const bool complete=c.current&&c.structure=="FULL";
      const cv::Scalar accent=!c.current?gray:c.structure=="WRONG"?red:complete?green:amber;
      cv::rectangle(panel,{x,y,w,h},{40,38,35},-1);
      cv::rectangle(panel,{x,y,w,h},accent,2,cv::LINE_AA);
      put("ID "+c.id+" "+c.code,x+6,y+17,14,white);
      // Code is bottom-to-top. For a two-layer RT/BT chain the visible base
      // is the middle slot; for RR/RB/BB it is the bottom and middle.
      const bool code_ok=c.code.size()>=1&&c.code.size()<=3&&
        std::all_of(c.code.begin(),c.code.end(),[](char ch){return ch=='R'||ch=='B'||ch=='T';});
      const int bh=std::min(22,std::max(12,(h-43)/3)),bw=std::min(w-24,bh*2);
      int bottom=y+h-22;
      if(code_ok){
        for(size_t k=0;k<c.code.size();++k){
          const char ch=c.code[k];const int slot=c.code.size()==2&&c.code.back()=='T'?int(k)+1:
            c.code.size()==1&&ch=='T'?2:int(k);
          const int ww=ch=='T'?std::max(12,bw*4/7):bw;
          const int hh=ch=='T'?std::max(8,bh*4/7):bh;
          const cv::Rect r(cx-ww/2,bottom-hh,ww,hh);
          const bool measured=c.measured[size_t(slot)]||(slot<2&&c.rgbd_pair)||(slot==2&&c.top_contact);
          if(c.current&&!measured&&!((c.observed_only&&slot<2)||(ch=='T'&&c.top_candidate))){bottom-=hh+2;continue;}
          cv::rectangle(panel,r,{26,26,26},-1);
          if(ch=='T'&&c.top_candidate&&!measured){
            cv::rectangle(panel,r,amber,2);
          }else if(ch=='T'){
            // Unknown orientation is shown as side-by-side colors plus '?',
            // never as a fabricated red-up or blue-up measurement.
            if(measured){
              if(c.up=="RED_UP"||c.up=="BLUE_UP"){
                cv::rectangle(panel,{r.x,r.y,r.width,r.height/2},c.up=="RED_UP"?red:blue,-1);
                cv::rectangle(panel,{r.x,r.y+r.height/2,r.width,r.height-r.height/2},c.up=="RED_UP"?blue:red,-1);
              }else{
                cv::rectangle(panel,{r.x,r.y,r.width/2,r.height},red,-1);
                cv::rectangle(panel,{r.x+r.width/2,r.y,r.width-r.width/2,r.height},blue,-1);
                if(c.up!="MIXED")cv::putText(panel,"?",{cx-5,r.y+r.height-3},cv::FONT_HERSHEY_SIMPLEX,.45,white,1,cv::LINE_AA);
              }
            }else{
              cv::rectangle(panel,{r.x,r.y,r.width/2,r.height},red,2);
              cv::rectangle(panel,{r.x+r.width/2,r.y,r.width-r.width/2,r.height},blue,2);
            }
          }else cv::rectangle(panel,r,ch=='R'?red:blue,measured?-1:2);
          cv::rectangle(panel,r,measured?white:gray,1,cv::LINE_AA);
          if(ch=='T'&&measured&&!c.top_current)
            cv::circle(panel,{r.x+r.width+5,r.y+3},3,amber,-1,cv::LINE_AA);
          bottom-=hh+2;
        }
      }
      std::string status=c.top_contact?"三层接触 / 待确认":c.depth_missing?"两层检出 / 深度缺测":c.top_candidate?"塔顶候选 / 待量测":c.bottom_occluded?"底层遮挡 / 已续接":c.observed_only?"已检出 / 待量测":!c.current?"历史参考":c.structure=="WRONG"?"结构异常":
        complete?(c.flip=="KEEP"?"本队 / 保持":c.flip=="HALF_TURN"?"对方 / 翻180":c.flip=="QUARTER_TURN"?"翻90":"完整 / 待定"):
        c.code.size()==2?"两层 / 待查":"待确认";
      put(status,x+5,y+h-5,12,accent);
    }
    if(cards.size()>size_t(n))put("另有 "+std::to_string(cards.size()-size_t(n))+" 座未展开",16,461,14,amber);
  }
  if(components){
    const int y=cards.size()<=3?244:361;
    cv::rectangle(panel,{12,y,456,66},cv::Scalar(44,39,32),-1);
    put("双层候选   红 "+reds+"   蓝 "+blues,26,y+26,20,white);
    put("同帧层缝观测，可能与塔卡重叠",26,y+52,16,amber);
  }else if(far_hint&&cards.size()<=6){
    const bool blue_block=field(evidence,"b131_view_color")=="1";
    const int y=cards.empty()?131:cards.size()<=3?244:361;
    const std::string label=far_pair?"双层候选":"高块候选";
    const std::string basis=far_view=="PAIR_SPANS"?"层缝与两侧跨度通过":
      far_pair?"体积拟合，分层待核":"未确认层缝";
    cv::rectangle(panel,{12,y,456,66},cv::Scalar(44,39,32),-1);
    cv::rectangle(panel,{20,y+9,6,48},blue_block?blue:red,-1);
    put(std::string(blue_block?"蓝色":"红色")+label+"   Z "+field(evidence,"b131_view_z")+" m",36,y+26,19,white);
    put(basis+"  ·  仅预览",36,y+52,16,amber);
  }
  const int shown=std::min<int>(9,int(cards.size()));
  const int summary_y=std::max(250,126+((shown+2)/3)*std::min(118,(328-(((shown+2)/3)-1)*6)/std::max(1,(shown+2)/3)+6));
  int y=std::min(470,summary_y);
  if(far_hint&&cards.size()<=6)y=std::max(y,cards.size()<=3?320:438);
  cv::line(panel,{12,y-5},{468,y-5},gray,1,cv::LINE_AA);
  for(size_t i=0;i<cards.size()&&i<3;++i){
    const auto& c=cards[i];
    const std::string dir=c.up=="RED_UP"?"红上":c.up=="BLUE_UP"?"蓝上":c.up=="MIXED"?"双色上":"方向待定";
    const std::string status=!c.current?"历史":c.structure=="FULL"?"完整":c.structure=="WRONG"?"异常":"待确认";
    put("ID"+c.id+" "+c.code+"  "+status+"  "+dir+(c.top_current?"":"(待复核)"),16,y+15,15,white);
    y+=21;
  }
  if(cards.size()>3){put("其余逐塔详情按 V",16,y+15,14,muted);y+=18;}
  y=std::max(y,538);
  put("Pose "+pose+"  Seg "+seg+" FPS",16,y+16,16,white);
  put("深度 "+depth+" ms  同步 "+sync,16,y+38,16,white);
  put("重力 "+gravity,16,y+60,14,muted);
  if(current==1&&cards.size()==1){put("XYZ "+xyz,16,y+81,14,muted);put("RPY "+rpy,16,y+100,14,muted);}
  put("实心=实测  空心=参考  D=支持段  E=双面估长",16,675,14,muted);
  put("V 详细数据   F 跟随   Q 退出",16,703,16,muted);
}
static std::string chineseSource(const std::string& s){
  if(s=="POSE+SEG+DEPTH")return "双模型+深度";
  if(s=="SEG+DEPTH")return "分割+深度";
  if(s=="POSE+RGBD")return "关键点+深度补检";
  if(s=="RGBD_ONLY")return "独立深度补检";
  if(s=="POSE+SEG")return "双模型";
  if(s=="POSE_ONLY")return "仅关键点";
  if(s=="SEG_ONLY")return "仅分割";
  return s=="--"?s:"其他来源";
}
static std::string chineseSync(const std::string& s){
  if(s=="EXACT")return "精确";
  if(s=="APPROX")return "近邻";
  if(s=="NO_DEPTH")return "缺深度";
  if(s=="NO_INFO")return "缺标定";
  if(s=="PAIR_SKEW")return "时间冲突";
  if(s=="GRID_INVALID")return "网格异常";
  if(s=="CALIB_INVALID")return "标定异常";
  return s=="--"?s:"未同步";
}
// Read-only task hint. Target color is explicit configuration, not
// inferred from the box colors. Global flip readiness is deliberately
// unchanged; local preview is explicitly bound to a track, never a site.
static std::string towerTypeLabel(std::string s){
  if(s.rfind("STANDARD ",0)==0)return "标准塔 "+s.substr(9);
  if(s.rfind("PENDING ",0)==0)return "结构待确认 "+s.substr(8);
  if(s.find(" WRONG")!=std::string::npos)return "错误塔 "+s;
  if(s.find(" PARTIAL")!=std::string::npos)return s.substr(0,s.find(" PARTIAL"))+" 底层待查";
  return s;
}
struct TaskHint {
  std::string context="目标未设置", state="等待观测", next="请保持塔体在视野内";
  cv::Scalar color{80,210,255};
};
static TaskHint taskHint(const Diag::ConstSharedPtr& evidence,bool experimental,
                         const std::string& target,const std::string& requested_tower,int64_t now_ns){
  TaskHint h;
  const bool target_ok=target=="RED_UP"||target=="BLUE_UP";
  const std::string goal=target=="RED_UP"?"红面朝上":target=="BLUE_UP"?"蓝面朝上":"未设置";
  h.context="目标："+goal+"  当前：未知";
  if(!target_ok){h.state="未配置目标颜色";h.next="设置目标红上或蓝上";return h;}
  if(experimental){h.state="实验模式 · 暂不判断";h.next="使用完整深度融合确认方向";return h;}
  if(!evidence){h.state="等待有效深度";h.next="保持观察，暂不翻转";return h;}
  const auto sync=field(evidence,"rgbd_sync");
  if(sync!="EXACT"&&sync!="APPROX"){h.state="深度证据无效";h.next="检查深度与标定同步";return h;}
  if(!requested_tower.empty()&&requested_tower!="0"){
    h.state="目标塔尚未绑定";h.next="局部Track不是正式塔号";return h;
  }
  // Per-tower structure is authoritative for DISPLAY advice only. Do not
  // fall through to an isolated-top plan when the tower is incomplete.
  const auto count=field(evidence,"tower_display_count","0");
  const auto type=field(evidence,"tower_display_type");
  const auto ds_tower=field(evidence,"tower_display_state");
  const auto legacy_action=field(evidence,"tower_display_action");
  const auto act_tower=field(evidence,"tower_display_action_current",
    field(evidence,"tower_display_current_veto")=="true"||ds_tower!="CURRENT"?"UNKNOWN":legacy_action);
  if(count!="0"&&count!="1"){
    h.state="多塔独立判断";h.next="每座塔的建议见图中标签";return h;
  }
  if(count=="1"&&!type.empty()){
    const auto category=field(evidence,"tower_display_category");
    h.context="目标："+goal+" · "+b54::towerCategoryLabel(type,category);
    h.color=b54::towerCategoryColor(category);
    if(ds_tower=="SHORT_DISPLAY_HOLD"){
      h.state="顶层待查 · 显示保持";
      h.next="等待当前 RGB-D 重新确认；不作为实测层或翻转依据";return h;
    }
    if(ds_tower=="HISTORY"){h.state=field(evidence,"tower_display_single_slot_history")=="true"?
      "单层锚定 · 历史投影":"历史塔 · 复核";h.next="非当前完整测量，不翻动";return h;}
    if(field(evidence,"tower_display_remembered_full")=="true"){
      h.state="底层出画 · 保留塔型";h.next="历史完整结构 · 不翻动";return h;
    }
    if(field(evidence,"tower_display_partial_bottom")=="true"){
      h.state="三层塔 · 底层局部";h.next="当前局部深度支持 · 不翻动";return h;
    }
    if(type.find("WRONG")!=std::string::npos){
      h.state="结构异常 · 暂无翻转建议";h.next="已观察到错误结构";return h;
    }
    if(type.find("PARTIAL")!=std::string::npos){
      h.state="塔结构待确认";h.next="可见两层 · 缺层未证实";return h;
    }
    if(field(evidence,"tower_display_projected_history")=="true"){
      h.state=field(evidence,"tower_display_missing_slot")=="2"?"塔顶缺测 · 历史投影":"底层缺测 · 历史投影";
      h.next="当前槽位未实测 · 不翻动";return h;
    }
    if(field(evidence,"tower_display_structure_history")=="true"){
      h.state="历史三层 · 当前局部";h.next="结构待复核 · 不翻动";return h;
    }
    if(field(evidence,"tower_display_current_veto")=="true"||ds_tower=="ACTION_HISTORY"){
      h.state="方向待复核";h.next="历史方向仅供参考 · 当前证据不足";return h;
    }
    if(act_tower=="NO_ACT"){h.state="暂无翻转建议";h.next="当前结构证据不足";return h;}
    if(ds_tower=="CONFIRMING"){h.state=category=="THREE_LAYER"?"三层塔 · 尺寸复核":"结构复核";h.next="保持观测";return h;}
    if(act_tower=="QUARTER_TURN"||act_tower=="HALF_TURN"||act_tower=="KEEP"){
      h.state=act_tower=="QUARTER_TURN"?"需要翻转90°":act_tower=="HALF_TURN"?"需要翻转180°":"无需翻转";
      h.next="局部建议 · 不授权动作";
      return h;
    }
    h.state="方向待查";h.next="当前无法判断方向 · 保持观测";return h;
  }
  if(field(evidence,"tower_display_count")=="0"){
    h.state="塔结构待确认";h.next="单独塔顶仅作方向候选，不翻动";return h;
  }
  const auto state=field(evidence,"flip_preview_state"),track=field(evidence,"flip_preview_track_id","0");
  const auto action=field(evidence,"flip_preview_action");
  if(track!="0")h.context="目标："+goal+" · ID "+track;
  // Display history is an explicitly non-current advisory. Its original
  // observation age includes transport/GUI time, not just geometry time.
  const auto ds=field(evidence,"flip_display_state");
  const auto da=field(evidence,"flip_display_action");
  const bool automatic=field(evidence,"flip_display_auto")=="true";
  const bool same_plan=state=="READY"&&ds=="CURRENT"&&action==da&&
    track==field(evidence,"flip_display_track_id");
  // Automatic main advice follows one spatially continuous region.
  // A strict plan may add axis detail only if it refers to that same
  // current region and agrees with the temporally filtered direction.
  if((automatic?!same_plan:state!="READY")&&field(evidence,"flip_display_target_color")==target){
    const auto label=da=="KEEP"?"无需翻转":da=="QUARTER_TURN"?"翻转90°":da=="HALF_TURN"?"翻转180°":"";
    if(ds=="CURRENT"&&label[0]){
      h.context="当前可见 ID"+field(evidence,"flip_display_track_id")+" · "+goal;
      h.state=std::string(label)+"（局部）";
      h.color=da=="KEEP"?cv::Scalar(110,220,110):cv::Scalar(70,125,255);
      h.next=field(evidence,"flip_display_association")=="MATCHED_AMONG_MULTIPLE"?
        "目标已关联":"方向已确认；动作待认证";
      return h;
    }
    if(ds=="CONFIRMING"){
      h.state="方向确认中";
      h.next="窗口支持 "+field(evidence,"flip_display_votes","0")+"/5";
      return h;
    }
    if(ds=="HOLD_MISSING"||ds=="HOLD_AMBIGUOUS"||ds=="HOLD_CONFLICT"){
      int64_t age=-1;
      try{
        const auto raw=std::stoll(field(evidence,"flip_display_age_ns","-1"));
        const auto transport=now_ns-stamp(*evidence);
        if(raw>=0&&raw<=250000000LL&&transport>=0&&transport<=250000000LL)age=raw+transport;
      }catch(...){}
      if(label[0]&&age>=0&&age<=250000000LL){
        h.context="上一确认结果 · "+goal;
        h.state=std::string(label)+" · 复核中";
        h.color={180,180,180};
        h.next=std::string(ds=="HOLD_CONFLICT"?"颜色冲突":ds=="HOLD_AMBIGUOUS"?"多候选":"短时缺证据")+
          "；历史 "+std::to_string(age/1000000)+"ms，非当前";
        return h;
      }
    }
  }
  if(automatic&&state=="READY"&&!same_plan){
    h.state="当前区域待确认";h.next="方向与计划不一致";return h;
  }
  if(state=="MULTIPLE"){
    h.state="多个塔顶，未选定";h.next="请选择目标 ID";return h;
  }
  // Color-only advisory for a unique visible physical top in automatic
  // mode. This is not the locked object's plan; never show an old axis.
  const auto visible=field(evidence,"flip_visible_track_id","0");
  const auto visible_up=field(evidence,"flip_visible_up");
  const auto visible_action=field(evidence,"flip_visible_action");
  if(ds.empty()&&state!="READY"&&visible!="0"&&field(evidence,"flip_visible_target_color")==target){
    const auto current=visible_up=="RED_UP"?"红上":visible_up=="BLUE_UP"?"蓝上":visible_up=="MIXED"?"双色上":"未知";
    h.context="当前可见 ID"+visible+" · "+goal+" / "+current;
    if(visible_action=="KEEP"){
      h.state="无需翻转（局部）";h.color={110,220,110};h.next="方向已确认，未绑定目标";
    }else if(visible_action=="QUARTER_TURN"||visible_action=="HALF_TURN"){
      h.state=visible_action=="QUARTER_TURN"?"需要翻转90°（局部）":"需要翻转180°（局部）";
      h.color={70,125,255};h.next="方向已确认，等待旋转轴";
    }else{
      h.state="方向确认中";
      h.next="可见方向共识 "+field(evidence,"flip_visible_frames","0")+"/3";
    }
    return h;
  }
  if(state=="LOST"||state=="AMBIGUOUS"){
    h.state="目标丢失 / 冲突";h.next="自动重捕获 / 手动锁定";return h;
  }
  if(state=="DISABLED"){h.state="翻转目标选择已暂停";h.next="重新设置Track ID";return h;}
  if(state!="READY"){
    h.state=state=="CONFIRMING"?"方向与动作确认中":"等待塔顶确认";
    h.next=state=="CONFIRMING"?"动作共识 "+field(evidence,"flip_preview_frames","0")+"/3":"等待几何证据";
    return h;
  }
  const Status* physical=nullptr;
  for(size_t i=1;i<evidence->status.size();++i){
    const auto& q=evidence->status[i];
    if(field(q,"track_id")==track&&field(q,"flip_preview_selected")=="true"&&
       field(q,"physical_top")=="true"&&field(q,"class_id")=="2"){
      if(physical){h.state="目标身份冲突";return h;}physical=&q;
    }
  }
  if(!physical||field(*physical,"flip_target_color")!=target||field(*physical,"flip_action")!=action){
    h.state="当前计划无效";h.next="重新确认目标与方向";return h;
  }
  const auto local=field(*physical,"local_up","UNKNOWN");
  const std::string current=local=="RED_UP"?"红上":local=="BLUE_UP"?"蓝上":local=="MIXED"?"双色上":"未知";
  h.context="ID "+track+" · "+goal+" / "+current;
  const bool body=field(*physical,"flip_base_valid")=="true";
  const auto degrees=field(*physical,"flip_angle_deg"),axis=field(*physical,"flip_axis");
  const auto motion=field(*physical,"flip_upper_motion");
  const std::map<std::string,std::string> dirs={{"FORWARD","前"},{"BACK","后"},{"LEFT","左"},{"RIGHT","右"},
    {"FRONT_LEFT","左前"},{"FRONT_RIGHT","右前"},{"REAR_LEFT","左后"},{"REAR_RIGHT","右后"}};
  const auto d=dirs.find(motion);
  if(action=="KEEP"){
    h.state="无需翻转 · 0°";h.color={110,220,110};h.next="保持朝向";
  }else if(action=="QUARTER_TURN"||action=="HALF_TURN"){
    h.state=action=="HALF_TURN"?"翻转 180°":"翻转 "+degrees+"°";h.color={70,125,255};
    h.next=body&&d!=dirs.end()?"原上表面向"+d->second+"翻（车体）":"相机轴("+axis+")；缺车体方向";
  }else{h.state="方向未确认";h.next="暂不翻转";}
  return h;
}
static std::string shortNumber(const std::string& s){
  try{const double v=std::stod(s);if(std::isfinite(v))return cv::format("%.1f",v);}catch(...){}
  return "--";
}
static cv::Mat annotate(const Snapshot& s,bool depth,bool all){
  cv::Mat img;
  if(depth){cv::Mat z8;s.depth.convertTo(z8,CV_8U,255./4.);cv::applyColorMap(255-z8,img,cv::COLORMAP_TURBO);cv::Mat valid;cv::compare(s.depth,0,valid,cv::CMP_GT);cv::bitwise_not(valid,valid);img.setTo(cv::Scalar(0,0,0),valid);}
  else img=s.rgb.clone();
  cv::resize(img,img,{640,360});
  auto pt=[&](cv::Point p){return cv::Point(p.x*640/s.rgb.cols,p.y*360/s.rgb.rows);};
  // Experimental geometry proposals are explicitly opt-in.
  if(!all)return img;
  for(const auto& p:s.result.patches){
    cv::Scalar col=p.kind==1?cv::Scalar(0,220,255):p.kind?(p.color==1?cv::Scalar(255,190,60):cv::Scalar(70,100,255)):cv::Scalar(130,130,130);
    std::vector<cv::Point> hull;for(auto q:p.hull)hull.push_back(pt(q));
    if(hull.size()>2)cv::polylines(img,std::vector<std::vector<cv::Point>>{hull},true,col,p.kind?2:1,cv::LINE_AA);
    const auto a=pt(p.box.tl());
    b54::hatchBox(img,a,pt(p.box.br()),col,6);
    const std::string name=p.kind==1?"TOP?":p.kind==2?"BASE?":p.kind==3?"2BASE INF":"PLANE";
    cv::putText(img,name+cv::format(" %.0fx%.0f",p.width*1000,p.height*1000)+(p.horizontal?" H":""),{a.x,std::max(40,a.y-4)},cv::FONT_HERSHEY_SIMPLEX,.4,col,1,cv::LINE_AA);
    if(p.split_line.size()==2){
      auto u=pt(p.split_line[0]),v=pt(p.split_line[1]);const double len=cv::norm(v-u);
      if(len>1.)for(double k=0;k<len;k+=10.)cv::line(img,u+(v-u)*(k/len),u+(v-u)*(std::min(k+5.,len)/len),{80,210,255},1);
    }
  }
  for(const auto& t:s.result.towers){
    auto a=pt(t.box.tl()),b=pt(t.box.br());cv::Scalar col(255,220,40);
    b54::hatchBox(img,a,b,col,8);
    for(int dx:{-1,1})for(int dy:{-1,1}){cv::Point q(dx==1?a.x:b.x,dy==1?a.y:b.y);
      for(auto v:{cv::Point(dx,0),cv::Point(0,dy)})for(int k=0;k<18;k+=t.inferred?6:18)cv::line(img,q+v*k,q+v*(k+(t.inferred?3:18)),col,2,cv::LINE_AA);}
    cv::putText(img,"T "+std::to_string(t.layers)+"/3"+(t.inferred?" INF":""),{a.x,std::min(350,b.y+14)},cv::FONT_HERSHEY_SIMPLEX,.5,col,2);
  }
  // Fitted tower model projected with the same intrinsics the depth detector
  // used, so the fit can be judged by eye instead of read as numbers. This is
  // the detector's own proposal and never a verification: it is drawn for
  // every assembled tower whether or not the fit is correct, and the label
  // says so. Layer heights come from the known block sizes, not from a new
  // measurement, so the rings show where the model BELIEVES the seams are.
  if(!s.K.empty()&&s.K.cols==3&&s.K.rows==3){
    const V up(s.up[0],s.up[1],s.up[2]);
    if(up.allFinite()&&up.norm()>1e-6){
      const V un=up.normalized();
      auto proj=[&](const V& q,cv::Point2d& o)->bool{
        std::vector<cv::Point3d> x{{q.x(),q.y(),q.z()}};std::vector<cv::Point2d> r;
        cv::projectPoints(x,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),s.K,s.D,r);
        if(r.size()!=1||!std::isfinite(r[0].x)||!std::isfinite(r[0].y))return false;
        o=r[0];return true;
      };
      for(const auto& t:s.result.towers){
        const Patch* top=nullptr;double best=1e9;
        for(const auto& p:s.result.patches){
          if(p.kind!=1||!p.horizontal||!p.center.allFinite())continue;
          const double d=std::abs(p.box.x+p.box.width*.5-(t.box.x+t.box.width*.5))+
            std::abs(p.box.y+p.box.height*.5-(t.box.y+t.box.height*.5));
          if(d<best){best=d;top=&p;}
        }
        if(!top||best>320.)continue;
        V a=top->axis;
        if(!a.allFinite()||a.norm()<1e-6)continue;
        a.normalize();
        V b=un.cross(a);
        if(b.norm()<1e-6)continue;
        b.normalize();
        const V c=top->center;
        if(!c.allFinite())continue;
        std::vector<std::pair<double,double>> ring;
        double acc=0.;
        for(int k=0;k<std::max(1,t.layers)&&k<3;++k){
          const double e=k==0?.20:.35;
          acc+=e;ring.push_back({acc,e*.5});
        }
        const cv::Scalar hi(60,230,255),lo(120,190,255);
        cv::Point2d last;bool have=false;
        for(size_t k=0;k<ring.size();++k){
          const V base=c-un*ring[k].first;const double h=ring[k].second;
          const V q[4]={base-a*h-b*h,base+a*h-b*h,base+a*h+b*h,base-a*h+b*h};
          std::vector<cv::Point> po;bool ok=true;
          for(int i=0;i<4;++i){
            cv::Point2d o;
            if(!proj(q[i],o)){ok=false;break;}
            po.push_back(pt(cv::Point(int(o.x),int(o.y))));
          }
          if(!ok)continue;
          cv::polylines(img,std::vector<std::vector<cv::Point>>{po},true,k==0?hi:lo,k==0?2:1,cv::LINE_AA);
          cv::Point2d o;
          if(proj(base,o)){
            const auto g=pt(cv::Point(int(o.x),int(o.y)));
            if(have)cv::line(img,last,g,lo,1,cv::LINE_AA);
            last=g;have=true;
          }
        }
        cv::Point2d tp;
        if(proj(c,tp)){
          const auto u=pt(cv::Point(int(tp.x),int(tp.y)));
          cv::circle(img,u,4,{0,0,255},-1,cv::LINE_AA);
          cv::putText(img,cv::format("FIT %dL top %.0f,%.0f,%.0f mm",t.layers,c.x()*1000,c.y()*1000,c.z()*1000),
            {u.x+8,std::max(16,u.y-8)},cv::FONT_HERSHEY_SIMPLEX,.40,hi,1,cv::LINE_AA);
        }
      }
    }
  }
  return img;
}
// Optional, display-only LK worker. Input Mats are immutable shared views;
// the worker never owns ROS task state or writes the geometry mailbox.
struct FlowFrame {int64_t stamp;std::string frame;uint32_t sw,sh;cv::Mat gray,bgr;};
struct FlowJob {
  uint64_t generation=0;
  int64_t source=0,target=0;
  std::string id,sequence;
  FlowFrame from{},to{};
  cv::Rect2d box;
};
struct FlowOutput {
  FlowJob job;
  std::optional<b54::TowerFlowResult> result;
  double ms=0.;
};
class PreviewFlowWorker {
  std::mutex m_;std::condition_variable cv_;bool stop_=false;
  std::optional<FlowJob> pending_;
  std::shared_ptr<const FlowOutput> latest_;
  std::thread thread_;
  void loop(){
    for(;;){
      FlowJob job;
      {std::unique_lock<std::mutex> lock(m_);
        cv_.wait(lock,[&]{return stop_||pending_.has_value();});
        if(stop_)return;job=std::move(*pending_);pending_.reset();}
      auto out=std::make_shared<FlowOutput>();
      out->job=std::move(job);
      const auto begin=Clock::now();
      try{out->result=b54::followTowerBox(out->job.from.gray,out->job.to.gray,out->job.box);}
      catch(const std::exception&){out->result.reset();}
      out->ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();
      {std::lock_guard<std::mutex> lock(m_);if(!stop_)latest_=std::move(out);}
    }
  }
public:
  PreviewFlowWorker():thread_([this]{loop();}){}
  ~PreviewFlowWorker(){
    {std::lock_guard<std::mutex> lock(m_);stop_=true;pending_.reset();}
    cv_.notify_one();if(thread_.joinable())thread_.join();
  }
  bool submit(FlowJob job){
    std::unique_lock<std::mutex> lock(m_,std::try_to_lock);
    if(!lock||stop_)return false;
    pending_=std::move(job);lock.unlock();cv_.notify_one();return true;
  }
  std::shared_ptr<const FlowOutput> latest(){
    std::unique_lock<std::mutex> lock(m_,std::try_to_lock);
    return lock?latest_:nullptr;
  }
};
int main(int argc,char** argv){
  rclcpp::init(argc,argv);cv::setNumThreads(1);
  auto node=std::make_shared<Live>();auto path=node->declare_parameter<std::string>("preview_shm_path","");
  Mailbox mailbox(path);
  std::unique_ptr<nvwa_trt::RawPreviewShm> raw_reader;
  if(const char* raw_path=std::getenv("B54_RAW_PREVIEW_SHM");raw_path&&*raw_path)
    raw_reader=std::make_unique<nvwa_trt::RawPreviewShm>(raw_path,false);
  std::unique_ptr<Text> chinese;
  try{chinese=std::make_unique<Text>();}
  catch(const std::exception& e){RCLCPP_ERROR(node->get_logger(),"%s",e.what());rclcpp::shutdown();return 1;}
  auto& text=*chinese;
  const char* target_env=std::getenv("B53_TARGET_UP");
  const std::string task_target=target_env?target_env:"";
  const char* tower_env=std::getenv("B53_TARGET_TOWER");
  const std::string task_tower=tower_env?tower_env:"";
  rclcpp::executors::SingleThreadedExecutor ex;ex.add_node(node);
  std::thread spin([&]{ex.spin();});
  try{
    const std::string win="MEIC - B123_TOWER_CARDS_V4";cv::namedWindow(win,cv::WINDOW_NORMAL);cv::resizeWindow(win,1120,720);
    cv::Mat old,blank(360,640,CV_8UC3,cv::Scalar(12,18,24)),upper=blank.clone(),lower=blank.clone(),panel;
    Diag::ConstSharedPtr snapshot_task;
    std::deque<FlowFrame> flow_frames;
    nvwa_trt::RawPreviewFrame raw_frame;
    bool compact_towers=true; // V switches back to the full diagnostic panel
    bool flow_enabled=false; // normal upper pane never changes source on LK success
    uint64_t flow_generation=0;
    int64_t flow_source=0,flow_target=0,flow_display_stamp=0;
    PreviewFlowWorker flow_worker;
    std::shared_ptr<const FlowOutput> flow_output;
    const char* event_mode=std::getenv("B131_CAPTURE");
    const char* capture_dir=std::getenv("B130_CAPTURE_DIR");
    const bool debug_far=event_mode&&std::string(event_mode)=="events"&&capture_dir&&*capture_dir;
    Clock::time_point marked_until{};
    std::string motion_segment="UNLABELED";
    // Upper-pane optical flow is explicitly a display estimate, never task evidence.
    uint64_t oldstamp=0,oldn=0,oldg=0;double fps=0,gfps=0;auto tick=Clock::now(),next=Clock::now();
    std::shared_ptr<Snapshot> last;Image::ConstSharedPtr rawlast;cv::Mat rawimg=blank.clone();
    bool depth=false,all=false,compare=!path.empty(),seen=false,was_fresh=false,was_task_fresh=false;
    struct NumericText{std::vector<double> values;std::string label;Clock::time_point stamp;};
    std::map<std::string,NumericText> numeric_text;
    int64_t panel_task_stamp=0;std::string panel_sequence,panel_state,panel_context,panel_action;
    std::string panel_result_label,panel_result_status,panel_veto_sources;
    bool panel_result_current=false;
    // Numeric-only hysteresis; missing/invalid measurements are never held.
    const auto stableNumbers=[&](const std::string& key,const std::string& raw,double deadband,double step){
      if(raw.empty()||raw=="--"){numeric_text.erase(key);return raw;}
      if(numeric_text.size()>128)numeric_text.clear();
      std::vector<double> values;std::stringstream in(raw);std::string item;
      try{while(std::getline(in,item,',')){size_t pos=0;double n=std::stod(item,&pos);
        if(pos!=item.size()||!std::isfinite(n))throw std::invalid_argument("number");values.push_back(n);}
      }catch(...){numeric_text.erase(key);return raw;}
      if(values.empty())return raw;
      const auto now=Clock::now();auto it=numeric_text.find(key);
      if(it!=numeric_text.end()&&it->second.values.size()==values.size()&&now-it->second.stamp<1000ms){
        bool changed=false;for(size_t i=0;i<values.size();++i)changed=changed||std::abs(values[i]-it->second.values[i])>=deadband;
        if(!changed||now-it->second.stamp<200ms){return it->second.label;}
      }
      std::ostringstream out;out<<std::fixed<<std::setprecision(step>=1.?0:1);
      for(size_t i=0;i<values.size();++i){if(i)out<<",";out<<std::round(values[i]/step)*step;}
      numeric_text[key]={values,out.str(),now};return out.str();
    };
    while(rclcpp::ok()){
      const auto begin=Clock::now();mailbox.read(old,oldstamp,snapshot_task);
      auto raw=node->raw();if(raw&&raw!=rawlast){try{cv::resize(rgbMat(*raw),rawimg,{640,360});}catch(...){rawimg=blank.clone();}rawlast=raw;}
      struct timespec ts{};::clock_gettime(CLOCK_MONOTONIC,&ts);const auto now=uint64_t(ts.tv_sec)*1000000000ULL+uint64_t(ts.tv_nsec);
      bool oldfresh=!old.empty()&&now>=oldstamp&&now-oldstamp<=250000000ULL;
      upper=oldfresh?old(cv::Rect(0,0,640,360)).clone():raw?rawimg.clone():blank.clone();
      auto s=node->snapshot();bool fresh=s&&begin-s->arrival<=250ms;
      if(node->experimental()&&!compare&&fresh&&s!=last){lower=annotate(*s,depth,all);last=s;}
      const bool old_compare=compare&&oldfresh&&old.rows==720;
      if(flow_enabled&&raw_reader&&raw_reader->read(raw_frame)){
        const auto& h=raw_frame.header;
        if(h.width==640&&h.height==360){
          if(!flow_frames.empty()&&(flow_frames.back().frame!=h.frame||flow_frames.back().sw!=h.source_width||
             flow_frames.back().sh!=h.source_height||flow_frames.back().stamp>=h.stamp_ns)){
            flow_frames.clear();flow_source=flow_target=flow_display_stamp=0;
            ++flow_generation;flow_output.reset();
          }
          FlowFrame f{h.stamp_ns,h.frame,h.source_width,h.source_height,{},{}};
          f.bgr=cv::Mat(360,640,CV_8UC3,raw_frame.pixels.data()).clone();
          cv::cvtColor(f.bgr,f.gray,cv::COLOR_BGR2GRAY);
          flow_frames.push_back(std::move(f));while(flow_frames.size()>8)flow_frames.pop_front();
        }
      }
      bool flow_shown=false;
      int flow_inliers=0;double flow_rms=0.,flow_ms=0.;
      int64_t flow_shown_stamp=0;
      std::string flow_box_native,flow_sequence,flow_state=flow_enabled?"WAIT":"OFF";
      if(flow_enabled){
        // This is an explicit RAW mode. Failed LK must NEVER switch back
        // to a differently timed, annotated model image.
        upper=blank.clone();
        if(!flow_frames.empty()){
          const auto& dst=flow_frames.back();
          const auto now_ros=node->now().nanoseconds();
          const auto age=now_ros-dst.stamp;
          if(age>=0&&age<=120000000LL){
            if(old_compare&&snapshot_task&&field(snapshot_task,"tower_display_count")=="1"&&
               field(snapshot_task,"tower_display_category")=="COMPLETE"){
              const auto origin=stamp(*snapshot_task);
              const auto src=std::find_if(flow_frames.begin(),flow_frames.end(),[&](const auto& f){
                return f.stamp==origin&&f.frame==snapshot_task->header.frame_id;});
              if(src!=flow_frames.end()&&src->frame==dst.frame&&dst.stamp>origin&&
                 dst.stamp-origin<=100000000LL&&(origin!=flow_source||dst.stamp!=flow_target)){
                std::stringstream ss(field(snapshot_task,"tower_display_box_native"));
                std::array<double,4> q{};char comma=0;bool ok=bool(ss>>q[0]);
                for(int i=1;i<4&&ok;++i)ok=bool(ss>>comma>>q[i])&&comma==',';
                if(ok){
                  const double sx=640./src->sw,sy=360./src->sh;
                  FlowJob job;job.generation=flow_generation;job.source=origin;job.target=dst.stamp;
                  job.id=field(snapshot_task,"tower_display_id");job.sequence=field(snapshot_task,"sequence");
                  job.from=*src;job.to=dst;job.box={q[0]*sx,q[1]*sy,(q[2]-q[0])*sx,(q[3]-q[1])*sy};
                  if(flow_worker.submit(std::move(job))){flow_source=origin;flow_target=dst.stamp;}
                }
              }
            }
            if(auto ready=flow_worker.latest())flow_output=std::move(ready);
            // Only show the exact clean image belonging to the completed
            // estimate. Never paint future coordinates on an old RGB image.
            // Do not go backwards in acquisition time.
            const bool usable=flow_output&&flow_output->job.generation==flow_generation&&
              flow_output->job.target>=flow_display_stamp&&
              now_ros>=flow_output->job.target&&now_ros-flow_output->job.target<=120000000LL&&
              old_compare&&snapshot_task&&field(snapshot_task,"tower_display_count")=="1"&&
              field(snapshot_task,"tower_display_category")=="COMPLETE"&&
              field(snapshot_task,"tower_display_id")==flow_output->job.id&&
              stamp(*snapshot_task)>=flow_output->job.source&&
              stamp(*snapshot_task)-flow_output->job.source<=100000000LL;
            if(usable){
              const auto& out=*flow_output;const auto& target=out.job.to;
              upper=target.bgr.clone();flow_display_stamp=target.stamp;
              flow_ms=out.ms;flow_state="NO_MATCH";
              if(out.result){
                const auto& b=out.result->box;
                dashedTowerBox(upper,{cvRound(b.x),cvRound(b.y)},
                  {cvRound(b.x+b.width),cvRound(b.y+b.height)},cv::Scalar(255,210,70));
                flow_shown=true;flow_state="ESTIMATE";flow_inliers=out.result->inliers;flow_rms=out.result->rms;
                flow_shown_stamp=target.stamp;flow_sequence=out.job.sequence;
                const double sx=target.sw/640.,sy=target.sh/360.;
                flow_box_native=cv::format("%.3f,%.3f,%.3f,%.3f",b.x*sx,b.y*sy,(b.x+b.width)*sx,(b.y+b.height)*sy);
              }
            }else{
              upper=dst.bgr.clone();flow_display_stamp=dst.stamp;
            }
          }
        }
      }
      const bool experimental_view=node->experimental()&&!compare;
      // The old image is already a same-acquisition geometry snapshot.
      // Never require the experimental worker to publish before showing it.
      cv::Mat bottom=old_compare?old(cv::Rect(0,360,640,360)).clone():
        experimental_view&&fresh?lower.clone():raw?rawimg.clone():blank.clone();
      const char* obs_mode=std::getenv("B56_OBSERVATION_MODE");
      const char* raw_candidates=std::getenv("B56_RAW_CANDIDATES");
      const bool metric_upper=old_compare&&obs_mode&&std::string(obs_mode)!="legacy"&&
        !(raw_candidates&&std::string(raw_candidates)=="1");
      cv::rectangle(upper,{0,0,640,26},{18,24,32},-1);text.put(upper,flow_enabled?(flow_shown?"实时跟随 · 光流估计":"实时跟随 · 暂无可靠框"):oldfresh?(metric_upper?"物理校验 · 同帧":"模型识别（独立帧）"):"实时 RGB",flow_enabled?(flow_shown?"LIVE FLOW / ESTIMATE":"LIVE FLOW / NO MATCH"):oldfresh?(metric_upper?"METRIC VERIFIED / SAME FRAME":"Model detections / independent frame"):"LIVE RGB",{8,20},17,{230,240,245});
      cv::rectangle(bottom,{0,0,640,26},{18,24,32},-1);text.put(bottom,
        old_compare?"RGB-D 几何融合":experimental_view&&fresh?(all?"实验局部平面候选":"实验候选关闭 · A键查看"):raw?"RGB · 等待融合":"等待融合",
        old_compare?"B53 DEPTH FUSION / EDGES / CORNERS":experimental_view&&fresh?"EXPERIMENTAL GEOMETRY":raw?"LIVE RGB / NO GEOMETRY":"WAIT DEPTH PREVIEW",
        {8,20},17,{230,240,245});
      if(begin-tick>=1s){double dt=std::chrono::duration<double>(begin-tick).count();auto n=node->received.load(),g=node->done.load();fps=(n-oldn)/dt;gfps=(g-oldg)/dt;oldn=n;oldg=g;tick=begin;}
      // In normal mode the rendered geometry and its diagnostic evidence
      // are a single mailbox acquisition. Never borrow a separate ROS task.
      auto evidence=old_compare?snapshot_task:Diag::ConstSharedPtr{};
      if(evidence){
        const auto age=node->now().nanoseconds()-stamp(*evidence);
        if(age<0||age>250000000LL)evidence.reset();
      }
      const int64_t evidence_stamp=evidence?stamp(*evidence):0;
      const bool panel_rebuilt=panel.empty()||begin>=next||fresh!=was_fresh||
        bool(evidence)!=was_task_fresh||evidence_stamp!=panel_task_stamp;
      if(panel_rebuilt){
        was_task_fresh=bool(evidence);
        if(!evidence)numeric_text.clear();
        auto stats=node->stats();
        was_fresh=fresh;
        next=begin+200ms;panel=cv::Mat(720,480,CV_8UC3,cv::Scalar(35,25,16));
        auto p=[&](int y,std::string zh,std::string en,int size=18,cv::Scalar c={230,240,245}){
          if(!compact_towers||experimental_view)text.put(panel,zh,en,{18,y},size,c);
        };
        p(38,"MEIC · 视觉识别","MEIC Vision",25);
        const bool red_team=task_target=="RED_UP",blue_team=task_target=="BLUE_UP";
        const std::string team_name=red_team?"红队":blue_team?"蓝队":"未设置";
        const cv::Scalar team_color=red_team?cv::Scalar(95,105,255):blue_team?cv::Scalar(255,175,85):cv::Scalar(185,190,195);
        p(65,"当前队伍："+team_name+"  ·  只读预览",
          red_team?"TEAM RED / READ ONLY":blue_team?"TEAM BLUE / READ ONLY":"TEAM UNSET / READ ONLY",18,team_color);
        for(int y:{85,215,380})cv::rectangle(panel,{12,y,456,y==85?115:y==215?150:260},{53,39,26},-1);
        p(112,"帧率","PERFORMANCE",20,{220,210,100});
        if(!experimental_view){
          const auto camera=shortNumber(field(stats,"camera_input_fps")),geo=shortNumber(field(stats,"geometry_fps"));
          p(144,"RGB "+camera+"  深度融合 "+geo+" FPS","RGB "+camera+" GEO "+geo+" FPS");
        }else p(144,cv::format("RGB %.1f  实验几何 %.1f FPS",fps,gfps),cv::format("RGB %.1f EXP GEO %.1f FPS",fps,gfps));
        if(!experimental_view)p(173,"Pose "+shortNumber(field(stats,"pose_completed_fps"))+"  Seg "+shortNumber(field(stats,"seg_completed_fps"))+" FPS","Pose "+shortNumber(field(stats,"pose_completed_fps"))+" Seg "+shortNumber(field(stats,"seg_completed_fps"))+" FPS",15);
        else p(173,"覆盖/过期 "+std::to_string(node->dropped.load())+"  错误 "+std::to_string(node->errors.load()),"Dropped "+std::to_string(node->dropped.load())+" errors "+std::to_string(node->errors.load()),15);
        p(243,"深度 / 塔位姿","DEPTH / TOWER POSE",20,{220,210,100});
        const auto gravity_source=field(evidence,"tower_gravity_source");
        const bool gravity_tf=field(evidence,"tower_gravity_valid")=="true"&&gravity_source=="CONFIGURED_GRAVITY_TF";
        const bool imu_measured=field(evidence,"tower_gravity_valid")=="true"&&gravity_source=="IMU_MEASURED";
        const bool imu_propagated=field(evidence,"tower_gravity_valid")=="true"&&gravity_source=="IMU_GYRO_PROPAGATED";
        const std::string tilt=field(evidence,"tower_gravity_tilt_deg","--");
        const std::string gravity_text=imu_measured?"IMU实测重力 · 倾角 "+tilt+"°":
          imu_propagated?"IMU短时陀螺外推 · "+tilt+"°":
          gravity_tf?"重力TF · XYZ相机坐标":gravity_source=="TF_UNAVAILABLE"||gravity_source=="IMU_TF_UNAVAILABLE"?"重力TF缺失 · 方向未知":
          gravity_source=="OPTICAL_LEVEL_ASSUMPTION"?"相机坐标 · 水平假设":
          gravity_source=="STALE"?"IMU证据过期 · 方向未知":
          gravity_source=="IMU_WARMUP"?"IMU静止初始化 · 方向未知":
          gravity_source=="IMU_NO_CAUSAL_SAMPLE"?"等待同步IMU · 方向未知":
          node->gravity()?"姿态参考未校验":"无重力参考";
        p(273,gravity_text,gravity_source+" "+tilt,15,(gravity_tf||imu_measured)?cv::Scalar(110,220,110):cv::Scalar(80,210,255));
        p(407,"物料 / 塔体","MATERIAL / TOWER",20,{220,210,100});
        if(!experimental_view){
          p(304,"深度计算 "+shortNumber(field(stats,"depth_preview_ms"))+" ms  同步 "+chineseSync(field(evidence,"rgbd_sync")),"Depth "+shortNumber(field(stats,"depth_preview_ms"))+" ms / "+field(evidence,"rgbd_sync"),15);
          if(field(evidence,"tower_display_count","0")!="0"&&field(evidence,"tower_display_count","0")!="1"){
            p(333,"多塔独立识别","MULTIPLE INDEPENDENT TOWERS",15);
            p(355,"不混用单塔位姿","No shared tower pose",14,{185,170,150});
          }else if(field(evidence,"tower_pose_valid")=="true"){
            const auto number=field(evidence,"tower_pose_number");
            const auto source=field(evidence,"tower_pose_source");
            const auto xyz=stableNumbers("XYZ"+field(evidence,"tower_pose_bottom_track_id"),field(evidence,"tower_pose_display_xyz_mm",field(evidence,"tower_pose_xyz_mm")),8.,5.);
            const auto rpy=stableNumbers("RPY"+field(evidence,"tower_pose_bottom_track_id"),field(evidence,"tower_pose_display_rpy_deg",field(evidence,"tower_pose_rpy_deg")),2.,1.);
            p(333,"塔"+number+" XYZ(mm) "+xyz,"T"+number+" XYZ(mm) "+xyz,15);
            const auto planes=field(evidence,"tower_pose_depth_planes");
            const auto method=field(evidence,"tower_pose_pnp_method");
            const std::string kind=planes=="1"?"单面":planes=="2"?"双面":planes=="3"?"三面":"面数待测";
            p(355,"RPY(°) "+rpy+" "+kind+(source=="DEPTH_PNP"?"融合":"深度"),
              "RPY(deg) "+rpy+" "+source+" "+method,14,{220,210,100});
          }else if(field(evidence,"tower_visible_anchor_valid")=="true"){
            const auto xyz=stableNumbers("ANCHOR_XYZ"+field(evidence,"tower_visible_anchor_track_id"),field(evidence,"tower_visible_anchor_xyz_mm"),8.,5.);
            const auto rpy=stableNumbers("ANCHOR_RPY"+field(evidence,"tower_visible_anchor_track_id"),field(evidence,"tower_visible_anchor_rpy_deg"),2.,1.);
            p(333,"可见层 XYZ(mm) "+xyz,"Visible layer XYZ(mm) "+xyz,15);
            p(355,"RPY(°) "+rpy+" 底部未测","RPY(deg) "+rpy+" bottom unknown",14,{80,210,255});
          }else{
            p(333,"D "+field(evidence,"rgbd_depth_delta_ms")+" / K "+field(evidence,"rgbd_info_delta_ms")+" ms","D "+field(evidence,"rgbd_depth_delta_ms")+" / K "+field(evidence,"rgbd_info_delta_ms")+" ms",15);
            p(355,"塔位姿待测","Tower pose unavailable",14,{185,170,150});
          }
          if(evidence){
            const auto tower_count=field(evidence,"tower_display_count","0");
            if(tower_count=="1"){
              const auto code=field(evidence,"tower_debug_code",nvwa::towerTypeCode(field(evidence,"tower_display_type")));
              const auto structure=field(evidence,"tower_debug_structure");
              const auto source=field(evidence,"tower_debug_source");
              const auto ref=field(evidence,"tower_debug_reference","--");
              p(438,"塔型："+code+"  ·  "+nvwa::towerDebugStructure(structure,true),
                "Tower "+code+" / "+nvwa::towerDebugStructure(structure,false),19,
                structure=="FULL"?cv::Scalar(110,220,110):cv::Scalar(80,210,255));
              const auto reference=ref!="--"&&ref!=code?" · 参考 "+ref:"";
              p(461,"来源："+nvwa::towerDebugSource(source,true)+reference,
                "Source: "+nvwa::towerDebugSource(source,false)+(ref!="--"&&ref!=code?" / ref "+ref:""),14);
            }else if(tower_count=="0"){
              p(438,"当前未确认塔体","NO CURRENT TOWER",18,{80,210,255});
              p(461,"等待独立塔体观测","Waiting for tower evidence",14);
            }else{
              p(438,"多塔："+tower_count+"座 · 独立判断","Multiple towers: "+tower_count,18);
              p(461,field(evidence,"tower_debug_codes","--")+" · 详见图中标签",
                field(evidence,"tower_debug_codes","--")+" / see labels",14);
            }
            int row=0;
            if(tower_count!="0"&&tower_count!="1"){
              // Do not use the scene's single best pose/action in multi-tower
              // view. Each line is emitted from one semantic display ID.
              for(int i=0;i<5;++i){
                const auto key=std::to_string(i);
                const auto line=field(evidence,"tower_debug_row_"+key,"");
                if(line.empty())break;
                p(486+row*24,line,field(evidence,"tower_debug_row_en_"+key,line),14);
                ++row;
              }
              // Material rows are not a substitute for missing tower rows.
              row=5;
            }
            std::vector<size_t> order;
            for(size_t i=1;i<evidence->status.size();++i)order.push_back(i);
            const auto rank=[&](size_t i){const auto& q=evidence->status[i];
              return field(q,"flip_preview_selected")=="true"?0:field(q,"physical_top")=="true"||field(q,"metric_top_preview")=="true"?1:2;};
            std::stable_sort(order.begin(),order.end(),[&](size_t a,size_t b){if(rank(a)!=rank(b))return rank(a)<rank(b);return field(evidence->status[a],"track_id")<field(evidence->status[b],"track_id");});
            for(size_t i:order){if(row>=5)break;
              const auto& q=evidence->status[i];if(q.name.rfind("b53/instance/",0)!=0)continue;
              const auto id=field(q,"display_class_id",field(q,"class_id")),src=field(q,"source"),mm=stableNumbers("SIZE"+field(q,"track_id"),field(q,"outline_mm"),5.,5.),up=field(q,"up","UNKNOWN");
              const std::string name=id=="0"?"红块":id=="1"?"蓝块":id=="2"?"塔顶":"未知";
              const std::string direction=up=="RED_UP"?"红上":up=="BLUE_UP"?"蓝上":up=="MIXED"?"双色上":"";
              const auto local=field(q,"local_up","");
              std::string extra=direction;
              if(extra.empty()&&(local=="RED_UP"||local=="BLUE_UP"||local=="MIXED"))extra=local=="RED_UP"?"局部红上":local=="BLUE_UP"?"局部蓝上":"局部双色";
              if(field(q,"physical_top")=="true"){
                const auto measured=field(q,"current_local_up","UNKNOWN");
                extra=measured=="RED_UP"?"实测红上":measured=="BLUE_UP"?"实测蓝上":measured=="MIXED"?"实测双色":"方向待测";
                extra+=" ID"+field(q,"track_id");
                if(field(q,"flip_preview_selected")=="true")extra+=" *";
              }
              if(field(q,"pure_red_front")=="true")extra="红面朝前 · 90°候选";
              else if(field(q,"pure_blue_front")=="true")extra="蓝面朝前 · 90°候选";
              if(field(q,"top_rejected")=="true"&&id=="2")extra="尺寸否决塔顶";
              p(486+row*24,name+" "+mm+" mm "+chineseSource(src)+" "+extra,
                (id=="0"?"RED":id=="1"?"BLUE":id=="2"?"TOP":"UNKNOWN")+std::string(" ")+mm+" mm "+src+" "+(up!="UNKNOWN"?up:local),14);
              ++row;
            }
          }else p(438,"等待当前深度证据","WAIT FRESH DEPTH EVIDENCE",16,{80,210,255});
        }else if(fresh){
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
        }else {
          p(304,"RGB/D/K "+std::to_string(node->received.load())+"/"+std::to_string(node->depth_received.load())+"/"+std::to_string(node->info_received.load()),
            "RGB/D/K "+std::to_string(node->received.load())+"/"+std::to_string(node->depth_received.load())+"/"+std::to_string(node->info_received.load()),15);
          p(333,"已同步 "+std::to_string(node->matched.load())+"  完成 "+std::to_string(node->done.load()),
            "Matched "+std::to_string(node->matched.load())+" done "+std::to_string(node->done.load()),15);
          p(438,"当前无有效实验几何","No fresh experimental geometry",18,{80,210,255});
        }
        // Use existing unused bottom space in the material card. Preserve
        // all five material rows, window dimensions and image rendering.
        const auto hint=taskHint(evidence,experimental_view,task_target,task_tower,node->now().nanoseconds());
        panel_task_stamp=evidence?stamp(*evidence):0;panel_sequence=field(evidence,"sequence");
        panel_state=hint.state;panel_context=hint.context;panel_action=hint.next;
        cv::line(panel,{22,592},{456,592},{78,66,50},1,cv::LINE_AA);
        // Stable headline: last confirmed result, never current action
        // authorization. Live evidence validity remains a separate row.
        const auto now_ns=node->now().nanoseconds();
        const auto count=field(evidence,"tower_display_count","0");
        const auto id=field(evidence,"tower_display_id","");
        const auto category=field(evidence,"tower_display_category");
        const auto current=field(evidence,"tower_display_action_current");
        const auto sync=field(evidence,"rgbd_sync");
        const bool synced=sync=="EXACT"||sync=="APPROX";
        const bool target_ok=(task_target=="RED_UP"||task_target=="BLUE_UP")&&
          (task_tower.empty()||task_tower=="0");
        const bool gravity_ok=field(evidence,"tower_gravity_valid")=="true";
        const bool contradiction=experimental_view||!synced||!target_ok||!gravity_ok||
          (count!="0"&&count!="1")||category=="WRONG"||
          field(evidence,"tower_current_structure_contradiction")=="true"||
          field(evidence,"tower_display_type").find(" WRONG")!=std::string::npos||
          field(evidence,"tower_display_missing_slot_state")=="EMPTY_CANDIDATE"||
          field(evidence,"tower_display_missing_slot_state")=="CONFIRMED_EMPTY";
        panel_veto_sources.clear();
        const auto veto=[&](bool active,const char* why){if(active){if(!panel_veto_sources.empty())panel_veto_sources+=",";panel_veto_sources+=why;}};
        veto(!evidence,"NO_FRESH_EVIDENCE");veto(experimental_view,"EXPERIMENTAL_VIEW");
        veto(!synced,"RGBD_UNSYNCED");veto(!target_ok,"TARGET_INVALID");veto(!gravity_ok,"NO_VALID_GRAVITY");
        veto(count!="1","NOT_SINGLE_TOWER");veto(id.empty(),"NO_ID");
        veto(category=="WRONG","WRONG_CATEGORY");
        veto(field(evidence,"tower_current_structure_contradiction")=="true","STRUCTURE_CONTRADICTION");
        veto(field(evidence,"tower_display_type").find(" WRONG")!=std::string::npos,"WRONG_TYPE");
        veto(field(evidence,"tower_display_missing_slot_state")=="EMPTY_CANDIDATE","EMPTY_CANDIDATE");
        veto(field(evidence,"tower_display_missing_slot_state")=="CONFIRMED_EMPTY","CONFIRMED_EMPTY");
        veto(field(evidence,"tower_display_metric_full_current")!="true","NOT_FULL_CURRENT");
        veto(field(evidence,"tower_display_current_veto")!="false","TOWER_CURRENT_VETO");
        veto(current!="KEEP"&&current!="QUARTER_TURN"&&current!="HALF_TURN","DIRECTION_UNKNOWN");
        for(const char* key:{"tower_display_state","tower_display_veto_sources","tower_display_missing_slot_state"}){
          if(!panel_veto_sources.empty())panel_veto_sources+=",";
          panel_veto_sources+=std::string(key)+"="+field(evidence,key,"UNAVAILABLE");
        }
        const auto known=[](const std::string& x){return x=="KEEP"||x=="QUARTER_TURN"||x=="HALF_TURN";};
        const auto label=[](const std::string& x)->std::string{
          if(x=="KEEP")return "无需翻转";
          if(x=="QUARTER_TURN")return "翻转90°";
          if(x=="HALF_TURN")return "翻转180°";
          return "UNKNOWN";
        };
        const bool current_known=!contradiction&&count=="1"&&!id.empty()&&
          field(evidence,"tower_display_metric_full_current")=="true"&&
          field(evidence,"tower_display_current_veto")=="false"&&known(current);
        // Consume semantic evidence from this acquisition, never cache a
        // previous GUI label or claim a dwell interval is a measurement.
        const auto semantic=field(evidence,"tower_semantic_action");
        const auto semantic_state=field(evidence,"tower_semantic_state");
        int64_t age=-1;
        try{age=std::stoll(field(evidence,"tower_semantic_age_ns","-1"));}catch(...){}
        const bool age_valid=evidence_stamp>0&&now_ns>=evidence_stamp&&
          now_ns-evidence_stamp<=250000000LL&&age>=0&&age<=1000000000LL&&
          now_ns-evidence_stamp<=1000000000LL-age;
        const bool history_ok=!contradiction&&!current_known&&count=="1"&&!id.empty()&&
          semantic_state=="HELD"&&known(semantic)&&age_valid;
        const auto completion_action=field(evidence,"tower_completion_action","UNKNOWN");
        const bool completion_ok=!contradiction&&!current_known&&count=="1"&&!id.empty()&&
          field(evidence,"tower_metric_completed")=="true"&&field(evidence,"tower_completion_id")==id&&
          evidence_stamp>0&&now_ns>=evidence_stamp&&now_ns-evidence_stamp<=250000000LL;
        // Read-only rule label, only from the matching current tower result.
        // Do not reinterpret an old/held action or use material color as owner.
        const bool team_current=current_known&&field(evidence,"tower_team_self")==
          (task_target=="RED_UP"?"RED":"BLUE")&&field(evidence,"tower_team_flip")==current;
        auto team_view=nvwa::towerTeamPreview(task_target,team_current,current);
        if(team_view.owner!=field(evidence,"tower_team_owner")||
           team_view.relation!=field(evidence,"tower_team_relation")||
           team_view.up!=field(evidence,"tower_team_top_up"))team_view={};
        const bool team_known=team_view.relation!="UNKNOWN";
        panel_result_current=current_known;
        const bool structure_confirmed=!contradiction&&count=="1"&&!id.empty()&&
          field(evidence,"tower_display_metric_full_current")=="true"&&
          field(evidence,"tower_display_type").rfind("STANDARD ",0)==0;
        const bool multi_tower=count!="0"&&count!="1";
        panel_result_label=multi_tower?"多塔独立判断":
          team_known?nvwa::towerTeamLabel(team_view,true):
          current_known?"当前确认："+label(current):
          completion_ok?"补全参考·暂不翻转":
          history_ok?"历史参考·暂不翻转":
          structure_confirmed?"结构已确认 · 方向待定":"结果待确认";
        const std::string status=multi_tower?"逐塔状态及翻转建议见上方":
          team_known?"塔顶"+
          std::string(team_view.up=="RED_UP"?"红上":team_view.up=="BLUE_UP"?"蓝上":"双色上")+" · 视觉判定，未核分":
          current_known?"当前完整实测 · 仅预览":
          completion_ok?"条件补全 · 非完整实测":
          history_ok?"历史方向："+label(semantic)+" · 非当前确认":
          structure_confirmed?"三层尺寸已实测 · 翻转方向未定":!gravity_ok?"重力参考无效 · 方向未知":hint.state;
        veto(semantic_state=="HELD"&&!age_valid,"SEMANTIC_EXPIRED");
        veto(completion_ok,"CONDITIONAL_COMPLETION_NOT_AUTHORIZED");
        panel_result_status=status;
        const auto debug_code=field(evidence,"tower_debug_code","--");
        const std::string team_context=multi_tower?"本队："+team_name+" · "+count+"座塔":
          "本队："+team_name+" · 塔型："+debug_code+
          (team_known?" · 归属："+std::string(team_view.owner=="RED"?"红队":team_view.owner=="BLUE"?"蓝队":"无"):
           " · 归属待查");
        panel_context=team_context;
        p(609,team_context,"Team "+std::string(red_team?"RED":blue_team?"BLUE":"UNSET")+
          (multi_tower?" / "+count+" towers":" / "+debug_code+
            (team_known?" / owner "+team_view.owner:" / owner unknown")),15,{185,190,195});
        p(633,panel_result_label,team_known?nvwa::towerTeamLabel(team_view,false):panel_result_label,team_known?20:23,(current_known||(!completion_ok&&history_ok))?cv::Scalar(230,240,245):cv::Scalar(80,210,255));
        p(654,status,status,14,panel_result_current?cv::Scalar(110,220,110):cv::Scalar(80,210,255));
        if(node->experimental())p(676,"B 切换融合/实验  D 深度  A 平面  Q 退出","B fusion/exp D depth A planes Q quit",15);
        else p(676,"V 小塔  F 跟随  1静止  2平稳  3快速  Q退出","V cards / F flow / 1 static / 2 smooth / 3 fast / Q",15);
        const std::string segment_zh=motion_segment=="STATIC"?"静止":
          motion_segment=="SMOOTH"?"平稳运动":motion_segment=="FAST"?"快速运动":"未标记";
        p(701,"只读 · 测试："+segment_zh+" · "+(flow_enabled?"光流模式":"识别模式"),
          "READ ONLY / "+motion_segment,15);
        if(compact_towers&&!experimental_view)
          drawTowerCards(panel,text,evidence,task_target,shortNumber(field(stats,"camera_input_fps")),
                         shortNumber(field(stats,"geometry_fps")),
                         shortNumber(field(stats,"pose_completed_fps")),shortNumber(field(stats,"seg_completed_fps")),
                         shortNumber(field(stats,"depth_preview_ms")),chineseSync(field(evidence,"rgbd_sync")),
                         field(evidence,"tower_gravity_source"),field(evidence,"tower_pose_display_xyz_mm"),
                         field(evidence,"tower_pose_display_rpy_deg"));
        if(debug_far){
          const auto count=field(evidence,"b131_capture_enqueued","--");
          const auto result=field(evidence,"b131_result","WAIT_RGBD");
          const std::string hint=begin<marked_until?"已请求抓帧":count=="48"?"采集已满":"M 标记";
          cv::rectangle(panel,cv::Rect(0,684,panel.cols,36),cv::Scalar(35,25,16),-1);
          text.put(panel,"只读 #"+panel_sequence+"  "+result+"  "+count+"/48  "+hint,
            "READ #"+panel_sequence+" "+result+" "+count+"/48  M mark",
            {12,707},14,{100,220,250});
        }
      }
      cv::Mat left,out;cv::vconcat(upper,bottom,left);cv::hconcat(left,panel,out);cv::imshow(win,out);
      node->traceGui(oldstamp,oldfresh&&!flow_enabled,old_compare,panel_task_stamp,panel_sequence,panel_state,panel_context,panel_action,panel_rebuilt,motion_segment,flow_shown,flow_inliers,flow_rms,flow_shown_stamp,flow_box_native,flow_sequence,flow_state,flow_ms,flow_enabled,panel_result_label,panel_result_current,panel_result_status,panel_veto_sources);
      int key=cv::waitKey(1)&255;if(key==27||key=='q'||key=='Q')break;
      if(debug_far&&(key=='m'||key=='M')){
        // Remember the exact GUI sequence independently of the next sensor
        // acquisition. The geometry worker saves nearby frames asynchronously.
        std::ofstream mark(std::string(capture_dir)+"/marks.tsv",std::ios::app);
        mark<<node->now().nanoseconds()<<"\t"<<panel_sequence<<"\t"<<panel_task_stamp<<"\n";
        if(field(evidence,"b131_capture_enqueued","0")!="48"){
          std::ofstream trigger(std::string(capture_dir)+"/TRIGGER",std::ios::app);
          if(trigger&&mark)marked_until=Clock::now()+1200ms;
        }
        next=Clock::now();
      }
      if(key=='v'||key=='V'){compact_towers=!compact_towers;next=Clock::now();}
      if(key=='f'||key=='F'){
        flow_enabled=!flow_enabled;++flow_generation;flow_frames.clear();flow_output.reset();
        flow_source=flow_target=flow_display_stamp=0;next=Clock::now();
      }
      if(key=='1'){motion_segment="STATIC";next=Clock::now();}
      if(key=='2'){motion_segment="SMOOTH";next=Clock::now();}
      if(key=='3'){motion_segment="FAST";next=Clock::now();}
      if(key=='0'){motion_segment="UNLABELED";next=Clock::now();}
      if(node->experimental()){
        if(key=='d'){depth=!depth;last.reset();compare=false;next=Clock::now();}
        if(key=='a'){all=!all;last.reset();}
        if(key=='b'&&old.rows==720){compare=!compare;next=Clock::now();}
      }
      double vis=cv::getWindowProperty(win,cv::WND_PROP_VISIBLE);if(seen&&vis<1)break;seen|=vis>=1;
      // Poll the latest mailbox at 60Hz, independent of inference cadence.
      std::this_thread::sleep_until(begin+16ms);
    }
  }catch(const std::exception& e){RCLCPP_ERROR(node->get_logger(),"%s",e.what());ex.cancel();spin.join();rclcpp::shutdown();return 1;}
  ex.cancel();spin.join();cv::destroyAllWindows();node.reset();rclcpp::shutdown();return 0;
}
