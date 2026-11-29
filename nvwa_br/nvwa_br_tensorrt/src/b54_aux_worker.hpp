#pragma once
// Optional BR preview worker. Shared latest input, independent model streams
// and latest-only queues; BoxPipeline callback never runs auxiliary inference.
#include "trt_runtime.hpp"
#include "b54_aux_geometry.hpp"
#include <nvwa_common/yolo_logo_decode.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <functional>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <memory>
#include <algorithm>
#include <limits>
#include <string>
#include <vector>
#include <deque>
namespace b54aux {
using Clock=std::chrono::steady_clock;
using Diag=diagnostic_msgs::msg::DiagnosticArray;
using Status=diagnostic_msgs::msg::DiagnosticStatus;
struct AuxInput {
 Image::ConstSharedPtr rgb,depth;Info::ConstSharedPtr info;
 uint64_t calibration_epoch=0;
 std::shared_ptr<const std::atomic<uint64_t>> epoch_source;
 bool current()const{return !epoch_source||epoch_source->load()==calibration_epoch;}
};
struct Config {
 std::string stone_engine,logo_engine,logo_size="small",session;
 bool standalone=false,silhouette=true,fast_gpu=true,parallel=true;
 int64_t gpu_admission_ms=10;
 double stone_hz=30,logo_hz=30,stone_conf=.5,logo_conf=.8,kpt_conf=.65,radius=.105,box_min_fps=25.;
 static Config env(){
  Config c;auto str=[](const char* k,const std::string& d){const char* v=std::getenv(k);return v&&*v?std::string(v):d;};
  auto number=[&](const char* k,double d){return std::stod(str(k,std::to_string(d)));};
  c.standalone=str("B54_AUX_STANDALONE","0")=="1";c.silhouette=str("B54_STONE_SILHOUETTE","1")=="1";
  c.session=str("B54_AUX_SESSION","");c.fast_gpu=str("B54_AUX_FAST_GPU","1")=="1";c.parallel=str("B54_AUX_PARALLEL","1")=="1";
  c.stone_engine=str("B54_STONE_ENGINE","");c.logo_engine=str("B54_LOGO_ENGINE","");c.logo_size=str("B54_LOGO_SIZE","small");
  c.stone_hz=number("B54_STONE_HZ",30);c.logo_hz=number("B54_LOGO_HZ",30);
  c.stone_conf=number("B54_STONE_CONF",.5);c.logo_conf=number("B54_LOGO_CONF",.8);c.kpt_conf=number("B54_LOGO_KPT_CONF",.65);
  const auto budget=number("B54_AUX_GPU_ADMISSION_MS",10);
  if(!std::isfinite(budget)||budget<0||budget>20||std::floor(budget)!=budget)throw std::invalid_argument("aux GPU admission budget must be integer 0..20 ms");
  c.gpu_admission_ms=static_cast<int64_t>(budget);
  c.radius=number("B54_STONE_RADIUS_M",.105);c.box_min_fps=number("B54_AUX_BOX_MIN_FPS",25.);
  if(c.stone_engine.empty()&&c.logo_engine.empty())return c;
  for(const auto& p:{c.stone_engine,c.logo_engine})if(!p.empty()&&(p.size()<7||p.substr(p.size()-7)!=".engine"))throw std::invalid_argument("B54 auxiliary inference requires .engine; CPU/ONNX fallback is forbidden");
  if(c.session.empty())throw std::invalid_argument("B54 auxiliary session missing; use scripts/b54_all_vision.sh");
  for(auto hz:{c.stone_hz,c.logo_hz})if(!std::isfinite(hz)||hz<.5||hz>30.)throw std::invalid_argument("aux inference rate must be 0.5..30 Hz");
  for(auto p:{c.stone_conf,c.logo_conf,c.kpt_conf})if(!std::isfinite(p)||p<=0||p>1.)throw std::invalid_argument("aux confidence must be in (0,1]");
  if(!std::isfinite(c.radius)||c.radius<.1035||c.radius>.1065||!std::isfinite(c.box_min_fps)||c.box_min_fps<5||c.box_min_fps>30)
   throw std::invalid_argument("aux radius or minimum box rate invalid");
  if(c.logo_size!="small"&&c.logo_size!="big")throw std::invalid_argument("logo size must be small/big");
  return c;
 }
};
struct Candidate {
 nvwa::PoseBox box;std::vector<meic_vision_servo::Point2> uv;
};
inline std::vector<Candidate> decode(const nvwa::PoseTensorView& t,const nvwa::LetterboxTransform& lb,
 int w,int h,double conf,double kpt_conf,bool logo){
 if(!t.values||t.channels!=(logo?32u:5u)||!t.anchors||!(lb.scale>0))throw std::invalid_argument("aux YOLO tensor invalid");
 std::vector<Candidate> all;
 auto x=[&](float a){return (a-lb.pad_x)/lb.scale;};auto y=[&](float a){return (a-lb.pad_y)/lb.scale;};
 for(size_t i=0;i<t.anchors;++i){
  float s=t.at(i,4),cx=t.at(i,0),cy=t.at(i,1),bw=t.at(i,2),bh=t.at(i,3);
  if(!std::isfinite(s)||s<conf||s>1||!std::isfinite(cx)||!std::isfinite(cy)||!std::isfinite(bw)||!std::isfinite(bh)||bw<=0||bh<=0)continue;
  Candidate c;c.box.x1=x(cx-bw/2);c.box.x2=x(cx+bw/2);c.box.y1=y(cy-bh/2);c.box.y2=y(cy+bh/2);c.box.score=s;c.box.class_id=0;
  if(c.box.x2-c.box.x1<4||c.box.y2-c.box.y1<4||c.box.x2<0||c.box.y2<0||c.box.x1>=w||c.box.y1>=h)continue;
  if(logo)for(int j=0;j<9;++j){
   double u=x(t.at(i,5+3*j)),v=y(t.at(i,6+3*j)),p=t.at(i,7+3*j);
   if(!std::isfinite(u)||!std::isfinite(v)||!std::isfinite(p)||p<kpt_conf||p>1||u<0||u>=w||v<0||v>=h)
    u=v=std::numeric_limits<double>::quiet_NaN();
   c.uv.push_back({u,v});
  }
  all.push_back(std::move(c));
 }
 std::sort(all.begin(),all.end(),[](auto& a,auto& b){return a.box.score>b.box.score;});
 std::vector<Candidate> out;
 for(auto& a:all){
  if(std::any_of(out.begin(),out.end(),[&](const auto& b){return nvwa::bboxIoU(a.box,b.box)>.45f;}))continue;
  out.push_back(std::move(a));if(out.size()>=8)break;
 }
 return out;
}
class Worker {
 using Pub=rclcpp::Publisher<Diag>;
 Config cfg_;
 std::unique_ptr<nvwa_trt::Engine> stone_,logo_;
 std::vector<cv::Point3f> logo_points_;
 std::function<AuxInput(Image::ConstSharedPtr)> capture_;
 std::function<int64_t()> now_ns_;
 Pub::SharedPtr pub_;
 std::mutex mutex_;std::condition_variable cv_;Image::ConstSharedPtr pending_;
 struct Ingress {Clock::time_point received{};double age_ms=0,dispatch_ms=0;AuxInput acquisition;};
 Ingress pending_ingress_;
 bool stop_=false;std::thread thread_;
 std::atomic<bool> protect_{false};int stable_box_samples_=0;
 struct Job {Image::ConstSharedPtr im;AuxInput acquisition;std::vector<Candidate> candidates;std::string error,error_code;double pre_ms=0,trt_ms=0,gpu_ms=0,decode_ms=0,geometry_ms=0;Clock::time_point begin;bool pre_shared=false;uint64_t gpu_count=0;double wait_ms=0,enqueue_ms=0,acquisition_age_ms=0,queue_ms=0;bool graph=false;double input_age_ms=0,aux_elapsed_ms=0,dispatch_wait_ms=0;};
 struct GeometrySlot {std::mutex mutex;std::condition_variable cv;std::unique_ptr<Job> pending;bool stop=false;std::thread worker;};
 GeometrySlot stone_geo_,logo_geo_;
 struct DetectInput {Image::ConstSharedPtr im;std::shared_ptr<const nvwa_trt::Letterboxed> shared;double pre_ms=0;Clock::time_point queued;Ingress ingress;};
 struct DetectSlot {std::mutex mutex;std::condition_variable cv;std::unique_ptr<DetectInput> pending;bool stop=false;std::thread worker;};
 DetectSlot stone_detect_,logo_detect_;
 std::atomic<double> stone_rate_{0},logo_rate_{0};
 std::atomic<uint64_t> input_count_{0},input_overwritten_{0},input_busy_{0};
 std::atomic<uint64_t> stone_detect_drops_{0},logo_detect_drops_{0},stone_geo_drops_{0},logo_geo_drops_{0};
 Kalman3 stone_kf_,logo_kf_,stone_mono_kf_,logo_partial_kf_;
 std::string mono_method_;
 int64_t last_stone_=0,last_logo_=0;
 uint64_t last_stone_epoch_=0,last_logo_epoch_=0;
 std::string last_stone_frame_,last_logo_frame_;
 static void field(Status& s,const std::string& k,const std::string& v){diagnostic_msgs::msg::KeyValue a;a.key=k;a.value=v;s.values.push_back(std::move(a));}
 static void number(Status& s,const std::string& k,double v){if(std::isfinite(v))field(s,k,std::to_string(v));}
 bool fresh(const Image& im)const{const auto d=now_ns_()-stamp(im.header);return stamp(im.header)>0&&d>=0&&d<300000000LL;}
 void publish(const Image& im,bool logo,const std::vector<Candidate>& candidates,const Geometry& g,const cv::Vec3d& smooth,
              bool filtered,double ms,const Info* info,const std::string& reason,const Geometry& estimate={},const cv::Vec3d& mono_filtered={},bool mono_filter_valid=false,const Job* timing=nullptr,bool detection_only=false){
  Diag out;out.header=im.header;Status s;s.name=logo?"logo":"stone";s.hardware_id=im.header.frame_id;
  s.level=g.valid?Status::OK:Status::WARN;s.message=reason;
  field(s,"preview_only","true");field(s,"valid",g.valid?"true":"false");field(s,"filtered",filtered?"true":"false");
  field(s,"ambiguous",g.ambiguous?"true":"false");number(s,"width",im.width);number(s,"height",im.height);
  number(s,"count",candidates.size());number(s,"infer_ms",ms);
  field(s,"stage",detection_only?"detect":"geometry");field(s,"backend","TensorRT");field(s,"session",cfg_.session);field(s,"engine_path",logo?cfg_.logo_engine:cfg_.stone_engine);field(s,"gpu_verified",timing&&timing->gpu_count>0&&timing->error.empty()?"true":"false");field(s,"rate_limited",protect_?"true":"false");field(s,"error",timing&&!timing->error.empty()?"true":"false");field(s,"error_code",timing?timing->error_code:"");number(s,"gpu_admission_ms",cfg_.gpu_admission_ms);
  if(timing){field(s,"gpu_count",std::to_string(timing->gpu_count));number(s,"gpu_wait_ms",timing->wait_ms);number(s,"enqueue_ms",timing->enqueue_ms);number(s,"acquisition_age_ms",timing->acquisition_age_ms);number(s,"input_age_ms",timing->input_age_ms);number(s,"aux_elapsed_ms",timing->aux_elapsed_ms);number(s,"dispatch_wait_ms",timing->dispatch_wait_ms);field(s,"cuda_graph",timing->graph?"true":"false");number(s,"detect_queue_ms",timing->queue_ms);number(s,"pre_ms",timing->pre_ms);number(s,"trt_ms",timing->trt_ms);number(s,"gpu_ms",timing->gpu_ms);number(s,"decode_ms",timing->decode_ms);number(s,"geometry_ms",timing->geometry_ms);number(s,"detect_hz",logo?logo_rate_.load():stone_rate_.load());}
  field(s,"input_count",std::to_string(input_count_.load()));field(s,"input_overwritten",std::to_string(input_overwritten_.load()));field(s,"input_busy",std::to_string(input_busy_.load()));
  field(s,"detect_overwritten",std::to_string((logo?logo_detect_drops_:stone_detect_drops_).load()));field(s,"geometry_overwritten",std::to_string((logo?logo_geo_drops_:stone_geo_drops_).load()));
  if(info){number(s,"cx",info->k[2]);number(s,"cy",info->k[5]);}
  for(size_t i=0;i<candidates.size();++i){
   auto& b=candidates[i].box;auto p="b"+std::to_string(i)+"_";
   number(s,p+"x1",b.x1);number(s,p+"y1",b.y1);number(s,p+"x2",b.x2);number(s,p+"y2",b.y2);number(s,p+"score",b.score);
   for(size_t k=0;k<candidates[i].uv.size();++k){auto& a=candidates[i].uv[k];number(s,p+"u"+std::to_string(k),a.x);number(s,p+"v"+std::to_string(k),a.y);}
  }
  field(s,"metric_source",g.valid?(logo?"logo_pnp":"sphere_rgbd"):estimate.valid?(logo?"logo_partial_pnp":estimate.reason=="单目轮廓估距"?"sphere_contour":"sphere_bbox"):"none");
  field(s,"estimate_valid",estimate.valid?"true":"false");
  if(logo&&candidates.size()==1){number(s,"visible_kpts",std::count_if(candidates.front().uv.begin(),candidates.front().uv.end(),[](const auto& p){return std::isfinite(p.x)&&std::isfinite(p.y);}));}
  if(estimate.valid){number(s,"estimate_range",cv::norm(estimate.xyz));number(s,"estimate_z",estimate.xyz[2]);
   number(s,"estimate_x",estimate.xyz[0]);number(s,"estimate_y",estimate.xyz[1]);
   if(mono_filter_valid)number(s,"estimate_filtered_range",cv::norm(mono_filtered));
  }
  // Pixel-only alignment remains useful with no metric result. Without calibrated K,
  // reference is explicitly image center, not the optical principal point.
  if(candidates.size()==1){const auto& b=candidates.front().box;
   if(b.x1>=0&&b.y1>=0&&b.x2<im.width&&b.y2<im.height){
    double u=(b.x1+b.x2)*.5,v=(b.y1+b.y2)*.5,cx=info?info->k[2]:(im.width-1)*.5,cy=info?info->k[5]:(im.height-1)*.5;
    if(!g.valid&&estimate.valid&&info){std::vector<cv::Point3d> xyz{{estimate.xyz[0],estimate.xyz[1],estimate.xyz[2]}};std::vector<cv::Point2d> px;
     try{cv::projectPoints(xyz,cv::Vec3d{},cv::Vec3d{},K(*info),D(*info),px);if(!px.empty()&&std::isfinite(px[0].x)&&std::isfinite(px[0].y)){u=px[0].x;v=px[0].y;}}catch(const cv::Exception&){}}
    std::string center_source="bbox";
    if(!g.valid&&estimate.valid&&info)center_source=logo?"partial_pnp":"sphere_projection";
    else if(logo&&!g.valid&&info&&!detection_only){try{cv::Point2d center;if(logoPixelCenter(candidates.front().uv,*info,logo_points_,center)){u=center.x;v=center.y;center_source="logo_homography";}}catch(const cv::Exception&){}}
    if(!g.valid){field(s,"center_source",center_source);field(s,"pixel_reference",info?"principal_point":"image_center");number(s,"cx",cx);number(s,"cy",cy);number(s,"u",u);number(s,"v",v);number(s,"dx",u-cx);number(s,"dy",v-cy);}
   }
  }
  if(g.valid){
   field(s,"pixel_reference","principal_point");field(s,"center_source",logo?"logo_pnp":"sphere_projection");
   number(s,"x",g.xyz[0]);number(s,"y",g.xyz[1]);number(s,"z",g.xyz[2]);number(s,"range",cv::norm(g.xyz));
   number(s,"rms",g.rms);number(s,"coverage",g.coverage);
   if(filtered){number(s,"fx",smooth[0]);number(s,"fy",smooth[1]);number(s,"fz",smooth[2]);number(s,"frange",cv::norm(smooth));}
   if(info){std::vector<cv::Point3d> p{{g.xyz[0],g.xyz[1],g.xyz[2]}};std::vector<cv::Point2d> uv;
    try{cv::projectPoints(p,cv::Vec3d{},cv::Vec3d{},K(*info),D(*info),uv);
      if(!uv.empty()){number(s,"u",uv[0].x);number(s,"v",uv[0].y);number(s,"dx",uv[0].x-info->k[2]);number(s,"dy",uv[0].y-info->k[5]);}}
    catch(const cv::Exception&){}
   }
  }
  field(s,"measurement_reason",reason);
  out.status.push_back(std::move(s));pub_->publish(out);
 }
 void process(Job job,bool logo){
  auto im=job.im;
  auto& kf=logo?logo_kf_:stone_kf_;
  auto& last=logo?last_logo_:last_stone_;auto& frame=logo?last_logo_frame_:last_stone_frame_;
  auto ts=stamp(im->header);
  if(frame==im->header.frame_id&&ts<=last)return;
  if(frame!=im->header.frame_id){kf.reset();if(logo)logo_partial_kf_.reset();else{stone_mono_kf_.reset();mono_method_.clear();}}
  last=ts;frame=im->header.frame_id;
  Geometry g,estimate;cv::Vec3d filtered{},mono_filtered{};bool mono_filter_valid=false;std::vector<Candidate> candidates=std::move(job.candidates);bool did_filter=false;
  const auto begin=job.begin,geometry_begin=Clock::now();AuxInput input;
  try{
   if(!fresh(*im))return;
   if(!job.error.empty())throw std::runtime_error(job.error);
   // Use pinned acquisition data; allow delayed depth to complete only by
   // replacing the entire match, never splicing incompatible snapshots.
   if(!candidates.empty()){
    input=job.acquisition;
    if(!input.info||(!logo&&!cfg_.standalone&&!input.depth)){
      auto late=capture_(im);
      if((late.info&&!input.info)||(late.info&&late.depth&&!input.depth))input=std::move(late);
    }
   }
   auto& epoch=logo?last_logo_epoch_:last_stone_epoch_;
   if(epoch!=input.calibration_epoch||!input.current()){
     kf.reset();if(logo)logo_partial_kf_.reset();else{stone_mono_kf_.reset();mono_method_.clear();}
     epoch=input.calibration_epoch;
   }
   if(!input.current()){input.info.reset();input.depth.reset();}
   bool calibrated=input.info&&calibration(*input.info,*im);
   if(candidates.empty())g.reason="未识别到目标";
   else if(candidates.size()!=1)g.reason="多个候选，暂不绑定唯一测量";
   else if(!calibrated)g.reason="缺少匹配的相机内参";
   else{
    const auto& c=candidates.front();auto& b=c.box;
    if(logo){g=logoPnP(c.uv,*input.info,logo_points_);if(!g.valid){estimate=logoPartialPnP(c.uv,*input.info,logo_points_);if(estimate.valid)g.reason=estimate.reason;}}
    else {
     cv::Rect2f box(b.x1,b.y1,b.x2-b.x1,b.y2-b.y1);
     estimate=stoneAngularEstimate(*input.info,box,cfg_.radius);
     if(input.depth){try{g=stoneFit(*input.depth,*input.info,box,cfg_.radius);}catch(const std::exception&){g.reason="深度球面证据不足";}}
     else g.reason="缺少同采集深度";
     if(!g.valid&&estimate.valid&&cfg_.silhouette){try{auto contour=stoneSilhouetteEstimate(*im,*input.info,box,cfg_.radius,estimate);if(contour.valid)estimate=contour;}catch(const std::exception&){/* retain independent angular estimate */}}
     if(!g.valid&&estimate.valid)g.reason=estimate.reason;
    }
   }
   if(!input.current()){g={};estimate={};input.info.reset();input.depth.reset();g.reason="标定已变更";}
   if(!fresh(*im)){g.valid=false;estimate.valid=false;g.reason="检测结果已过期";candidates.clear();}
   if(g.valid&&(!std::isfinite(g.xyz[0])||!std::isfinite(g.xyz[1])||!std::isfinite(g.xyz[2])||g.xyz[2]<=0)){g.valid=false;g.reason="测量不合法";}
   if(g.valid&&!g.ambiguous){filtered=kf.update(g.xyz,ts,frame,logo?.012:.02);did_filter=true;}
   else kf.reset();
   if(logo){if(!g.valid&&estimate.valid){mono_filtered=logo_partial_kf_.update(estimate.xyz,ts,frame,.04);mono_filter_valid=true;}else logo_partial_kf_.reset();}
   else{
    if(!g.valid&&estimate.valid){if(mono_method_!=estimate.reason)stone_mono_kf_.reset();mono_method_=estimate.reason;
     mono_filtered=stone_mono_kf_.update(estimate.xyz,ts,frame,estimate.reason=="单目轮廓估距"?.04:.07);mono_filter_valid=true;}
    else{stone_mono_kf_.reset();mono_method_.clear();}
   }
  }catch(const nvwa::GpuAdmissionTimeout&){g={};estimate={};g.reason="GPU 忙，跳过本帧";kf.reset();if(logo)logo_partial_kf_.reset();else{stone_mono_kf_.reset();mono_method_.clear();}}
   catch(const std::exception& e){g={};estimate={};g.reason=std::string("推理或几何异常: ")+e.what();kf.reset();if(logo)logo_partial_kf_.reset();else{stone_mono_kf_.reset();mono_method_.clear();}}
  if(!input.current()){
    g={};estimate={};input.info.reset();input.depth.reset();did_filter=false;mono_filter_valid=false;g.reason="标定已变更";
    kf.reset();if(logo)logo_partial_kf_.reset();else{stone_mono_kf_.reset();mono_method_.clear();}
  }
  job.geometry_ms=std::chrono::duration<double,std::milli>(Clock::now()-geometry_begin).count();
  auto ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count()+job.pre_ms*(job.pre_shared?1:0);
  publish(*im,logo,candidates,g,filtered,did_filter,ms,input.info&&calibration(*input.info,*im)?input.info.get():nullptr,g.reason,estimate,mono_filtered,mono_filter_valid,&job,false);
 }
 void enqueueGeometry(Job job,bool logo){
  auto& slot=logo?logo_geo_:stone_geo_;auto next=std::make_unique<Job>(std::move(job));
  {std::lock_guard<std::mutex> l(slot.mutex);if(slot.stop)return;if(slot.pending)++(logo?logo_geo_drops_:stone_geo_drops_);slot.pending.swap(next);}
  slot.cv.notify_one();
 }
 void geometryLoop(bool logo){
  auto& slot=logo?logo_geo_:stone_geo_;
  while(true){
   std::unique_ptr<Job> j;
   {std::unique_lock<std::mutex> l(slot.mutex);slot.cv.wait(l,[&]{return slot.stop||slot.pending;});
    if(slot.stop)return;j=std::move(slot.pending);}
   try{process(std::move(*j),logo);}catch(const std::exception&){/* next frame recovers; stale diagnostics expire */}
  }
 }
 void detect(const Image::ConstSharedPtr& im,bool logo,const nvwa_trt::Letterboxed* shared,double shared_ms,Clock::time_point queued,const Ingress& ingress){
  auto& engine=logo?logo_:stone_;
  Job job;job.im=im;job.acquisition=ingress.acquisition;job.begin=Clock::now();job.input_age_ms=ingress.age_ms;job.dispatch_wait_ms=ingress.dispatch_ms;job.queue_ms=std::chrono::duration<double,std::milli>(job.begin-queued).count();
  try{
   if(!fresh(*im))return;
   nvwa_trt::Letterboxed owned;
   if(!shared){auto t=Clock::now();owned=nvwa_trt::preprocess(*im,engine->width,engine->height);
    job.pre_ms=std::chrono::duration<double,std::milli>(Clock::now()-t).count();shared=&owned;}
   else{job.pre_ms=shared_ms;job.pre_shared=true;}
   if(!fresh(*im))return;
   auto t=Clock::now();const auto* raw=engine->inferView(shared->chw,cfg_.gpu_admission_ms,logo?"/tmp/nvwa_gpu0.logo_aux.inference.lock":"/tmp/nvwa_gpu0.stone_aux.inference.lock");
   job.trt_ms=std::chrono::duration<double,std::milli>(Clock::now()-t).count();job.gpu_ms=engine->last_gpu_stream_ms.load();job.gpu_count=engine->gpu_inference_count.load();job.wait_ms=engine->last_gpu_wait_ms.load();job.enqueue_ms=engine->last_enqueue_ms.load();job.graph=engine->graph_active.load();
   t=Clock::now();job.candidates=decode({raw,engine->anchors,engine->channels,engine->channels_first},shared->info,im->width,im->height,
       logo?cfg_.logo_conf:cfg_.stone_conf,cfg_.kpt_conf,logo);
   job.decode_ms=std::chrono::duration<double,std::milli>(Clock::now()-t).count();
   if(!fresh(*im))return;
   auto& rate=logo?logo_rate_:stone_rate_;auto& times=logo?logo_times_:stone_times_;
   auto now=Clock::now();times.push_back(now);
   while(times.size()>1&&now-times.front()>std::chrono::seconds(1))times.pop_front();
   if(times.size()>1){double span=std::chrono::duration<double>(now-times.front()).count();if(span>0)rate=(times.size()-1)/span;}
   job.acquisition_age_ms=double(now_ns_()-stamp(im->header))*1e-6;
   job.aux_elapsed_ms=std::chrono::duration<double,std::milli>(Clock::now()-ingress.received).count();
   Geometry empty;const auto ms=job.pre_ms+job.trt_ms+job.decode_ms;
   publish(*im,logo,job.candidates,empty,{},false,ms,nullptr,job.candidates.empty()?"未识别到目标":"测距计算中",{}, {},false,&job,true);
  }catch(const nvwa::GpuAdmissionTimeout&){job.error_code="GPU_ADMISSION_TIMEOUT";job.error="GPU 准入锁超时，跳过本帧";}
   catch(const std::exception& e){job.error_code="INFERENCE_ERROR";job.error=e.what();}
  if(!job.error.empty()&&fresh(*im)){Geometry empty;publish(*im,logo,{},empty,{},false,0,nullptr,job.error,{}, {},false,&job,true);}
  enqueueGeometry(std::move(job),logo);
 }
 std::deque<Clock::time_point> stone_times_,logo_times_;
 void queueDetect(bool logo,Image::ConstSharedPtr im,std::shared_ptr<const nvwa_trt::Letterboxed> shared,double pre,const Ingress& ingress){
  auto& slot=logo?logo_detect_:stone_detect_;
  auto next=std::make_unique<DetectInput>(DetectInput{std::move(im),std::move(shared),pre,Clock::now(),ingress});
  {std::lock_guard<std::mutex> l(slot.mutex);if(slot.stop)return;if(slot.pending)++(logo?logo_detect_drops_:stone_detect_drops_);slot.pending.swap(next);}
  slot.cv.notify_one();
 }
 void detectLoop(bool logo){
  auto& slot=logo?logo_detect_:stone_detect_;
  while(true){
   std::unique_ptr<DetectInput> j;
   {std::unique_lock<std::mutex> l(slot.mutex);slot.cv.wait(l,[&]{return slot.stop||slot.pending;});
    if(slot.stop)return;j=std::move(slot.pending);}
   try{detect(j->im,logo,j->shared.get(),j->pre_ms,j->queued,j->ingress);}catch(const std::exception&){/* next frame recovers */}
  }
 }
 void loop(){
  auto stone_due=Clock::now(),logo_due=stone_due;
  while(true){
   Image::ConstSharedPtr im;Ingress ingress;bool st=false,lg=false;
   {
    std::unique_lock<std::mutex> l(mutex_);
    cv_.wait_for(l,std::chrono::milliseconds(10),[&]{return stop_||pending_;});
    if(stop_)return;
    auto now=Clock::now();// At native camera rate, use each unique latest frame immediately; no artificial deadline gate.
    st=stone_&&((!protect_&&cfg_.stone_hz>=30.)||now+std::chrono::milliseconds(2)>=stone_due);
    lg=logo_&&((!protect_&&cfg_.logo_hz>=30.)||now+std::chrono::milliseconds(2)>=logo_due);
    if(!pending_||(!st&&!lg)){cv_.wait_for(l,std::chrono::milliseconds(4),[&]{return stop_;});continue;}
    im=std::move(pending_);ingress=pending_ingress_;
    ingress.dispatch_ms=std::chrono::duration<double,std::milli>(Clock::now()-ingress.received).count();
    // Degrade auxiliary rate rather than stop indefinitely on a box-rate dip.
    const auto interval=[&](double hz){return std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(1./(protect_?std::min(hz,15.):hz)));};
    // Advance on the existing cadence, not completion time. Avoid losing every
    // other 30 Hz camera frame to small arrival jitter; never replay missed jobs.
    auto advance=[&](Clock::time_point& due,double hz){auto step=interval(hz);due+=step;if(due<=now)due=now+step;};
    if(st)advance(stone_due,cfg_.stone_hz);
    if(lg)advance(logo_due,cfg_.logo_hz);
   }
   // One early capture per dispatched RGB, shared by both auxiliary models.
   // Do not move this lookup into the camera callback.
   try{ingress.acquisition=capture_(im);}catch(const std::exception&){}
   std::shared_ptr<const nvwa_trt::Letterboxed> data;double pre=0;
   if(st&&lg&&stone_->width==logo_->width&&stone_->height==logo_->height){
    try{auto t=Clock::now();data=std::make_shared<const nvwa_trt::Letterboxed>(nvwa_trt::preprocess(*im,stone_->width,stone_->height));
     pre=std::chrono::duration<double,std::milli>(Clock::now()-t).count();}catch(const std::exception&){}
   }
   // Separate context/stream and mailbox per model. Neither waits for the
   // other's CUDA event, decode, diagnostic publication or geometry.
   if(cfg_.parallel){if(st)queueDetect(false,im,data,pre,ingress);if(lg)queueDetect(true,im,data,pre,ingress);}
   else{auto ready=Clock::now();if(st)detect(im,false,data.get(),pre,ready,ingress);if(lg)detect(im,true,data.get(),pre,ready,ingress);}
  }
 }

public:
 Worker(Config c,Pub::SharedPtr pub,std::function<AuxInput(Image::ConstSharedPtr)> capture,
        std::function<int64_t()> now_ns):cfg_(std::move(c)),capture_(std::move(capture)),now_ns_(std::move(now_ns)),pub_(std::move(pub)){
  if(cfg_.standalone)protect_=false;
  if(!cfg_.stone_engine.empty())stone_=std::make_unique<nvwa_trt::Engine>(cfg_.stone_engine,5,false,"stone_aux",false,cfg_.fast_gpu);
  if(!cfg_.logo_engine.empty()){logo_points_=logoPoints(cfg_.logo_size);logo_=std::make_unique<nvwa_trt::Engine>(cfg_.logo_engine,32,false,"logo_aux",false,cfg_.fast_gpu);}
  for(const auto& entry:{std::make_pair(stone_.get(),&cfg_.stone_engine),std::make_pair(logo_.get(),&cfg_.logo_engine)})if(entry.first){
   if(cfg_.fast_gpu){std::vector<float> zero(size_t(3)*entry.first->width*entry.first->height);entry.first->infer(zero,1000,entry.first==stone_.get()?"/tmp/nvwa_gpu0.stone_aux.inference.lock":"/tmp/nvwa_gpu0.logo_aux.inference.lock");}
   std::cerr<<"[B54] AUX_RUNTIME backend=TensorRT model="<<entry.first->model_name<<" engine="<<*entry.second<<" input="<<entry.first->width<<"x"<<entry.first->height<<" channels="<<entry.first->channels<<" session="<<cfg_.session<<"\n";
  }
 }
 ~Worker(){shutdown();}
 void start(){if(stone_){stone_geo_.worker=std::thread([this]{geometryLoop(false);});if(cfg_.parallel)stone_detect_.worker=std::thread([this]{detectLoop(false);});}if(logo_){logo_geo_.worker=std::thread([this]{geometryLoop(true);});if(cfg_.parallel)logo_detect_.worker=std::thread([this]{detectLoop(true);});}thread_=std::thread([this]{loop();});}
 void shutdown(){ {std::lock_guard<std::mutex> l(mutex_);stop_=true;pending_.reset();}cv_.notify_all();if(thread_.joinable())thread_.join();
  for(auto* s:{&stone_detect_,&logo_detect_}){{std::lock_guard<std::mutex> l(s->mutex);s->stop=true;s->pending.reset();}s->cv.notify_all();if(s->worker.joinable())s->worker.join();}
  for(auto* s:{&stone_geo_,&logo_geo_}){{std::lock_guard<std::mutex> l(s->mutex);s->stop=true;s->pending.reset();}s->cv.notify_all();if(s->worker.joinable())s->worker.join();}}
 void submit(Image::ConstSharedPtr im){
  // Never wait for an inference worker. Lock only around a shared-pointer move.
  if(!im)return;
  Ingress ingress{Clock::now(),double(now_ns_()-stamp(im->header))*1e-6,0.};
  ++input_count_;Image::ConstSharedPtr old;
  std::unique_lock<std::mutex> l(mutex_,std::try_to_lock);
  if(!l){++input_busy_;return;}if(stop_)return;if(pending_)++input_overwritten_;old=std::move(pending_);pending_=std::move(im);pending_ingress_=ingress;l.unlock();cv_.notify_one();
 }
 void boxRate(double fps){
  if(!std::isfinite(fps)||fps<cfg_.box_min_fps){stable_box_samples_=0;protect_=true;}
  else if(protect_&&++stable_box_samples_>=2){stable_box_samples_=0;protect_=false;}
 }
};
}
