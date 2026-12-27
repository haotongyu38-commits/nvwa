// Paired CPU ablation on COMPLETE debug captures. Detection path only, no
// inference, CAD, hidden frames between bursts, or held cards in the counts.
#include <nvwa_common/b132_shared_crop.hpp>
#include <nvwa_common/b132_pair_material.hpp>
#include <nvwa_common/b132_top_roi.hpp>
#include <nvwa_common/b131_pair_shadow.hpp>
#include <nvwa_common/b132_observed_preview.hpp>
#include <nvwa_common/b132_card_stability.hpp>
#ifdef B132_REPLAY_FLOW
#include "b54_tower_flow.hpp"
#endif
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace nvwa;
using namespace nvwa::b132;
namespace {
std::vector<uint8_t> bytes(const std::string& path,size_t count){
  std::ifstream file(path,std::ios::binary);
  std::vector<uint8_t> data(count);
  if(!file.read(reinterpret_cast<char*>(data.data()),count)||file.peek()!=EOF)
    throw std::runtime_error("Unexpected size: "+path);
  return data;
}
struct Stream {
  int w=0,h=0,step=0;
  std::string encoding,frame;
  int64_t stamp=0;
  void read(std::istream& in,bool calibration=false){
    int64_t sec,ns;int endian=0;
    in>>w>>h;
    if(!calibration)in>>step>>std::quoted(encoding)>>endian;
    if(!(in>>sec>>ns>>std::quoted(frame))||frame.empty()||w<32||w>4096||h<32||h>4096||
       endian!=0||sec<0||sec>9000000000LL||ns<0||ns>=1000000000)
      throw std::runtime_error("Invalid image metadata");
    stamp=sec*1000000000LL+ns;
  }
};
PoseBox readBox(std::istream& in){
  PoseBox b;
  if(!(in>>b.class_id>>b.score>>b.x1>>b.y1>>b.x2>>b.y2))throw std::runtime_error("Invalid box");
  return b;
}
struct Frame {
  int seq=-1;
  int64_t stamp=0;
  Stream rgb,z,info;
  double fy=0.;
  std::vector<SegInstance> raw,children;
  std::vector<PoseBox> poses,pixels;
  bool crop[2]{};
  explicit Frame(const std::string& dir){
    std::string line,key;
    std::ifstream meta(dir+"meta.txt"),pose(dir+"poses.txt"),decisions(dir+"decisions.txt");
    if(!meta||!pose||!decisions||!std::ifstream(dir+"COMPLETE"))throw std::runtime_error("Incomplete frame");
    while(std::getline(meta,line)){
      std::istringstream in(line);in>>key;
      if(key=="sequence")in>>seq;
      if(key=="stamp_ns")in>>stamp;
      if(key=="rgb")rgb.read(in);
      if(key=="depth")z.read(in);
      if(key=="calibration")info.read(in,true);
      if(key=="K")for(int i=0;i<5;++i)if(!(in>>fy))throw std::runtime_error("Invalid intrinsics");
      if(key!="mask"&&key!="child")continue;
      auto& list=key=="mask"?raw:children;
      int index;
      if(!(in>>index)||index!=int(list.size())||index>=(key=="mask"?64:2)||!rgb.w||
         (pixels.size()+1)*size_t(rgb.w)*rgb.h>128000000)throw std::runtime_error("Invalid mask table");
      pixels.push_back(readBox(in));
      list.push_back({pixels.back(),bytes(dir+key+"_"+std::to_string(index)+".bin",size_t(rgb.w)*rgb.h)});
    }
    if(seq<0||stamp<=0||rgb.stamp!=stamp||rgb.frame!=z.frame||rgb.frame!=info.frame||
       rgb.w!=z.w||rgb.h!=z.h||rgb.w!=info.w||rgb.h!=info.h||
       !(fy>0.)||!std::isfinite(fy)||rgb.step!=3*rgb.w||z.step!=2*rgb.w||
       (rgb.encoding!="rgb8"&&rgb.encoding!="bgr8")||z.encoding!="16UC1")
      throw std::runtime_error("Expected registered packed RGB8/BGR8 and little-endian 16UC1");
    while(std::getline(pose,line)){
      std::istringstream in(line);
      if(in>>key&&key=="global")poses.push_back(readBox(in));
    }
    while(std::getline(decisions,line)){
      std::string sources;
      std::istringstream in(line);
      if(!(in>>std::quoted(key)>>std::quoted(sources))||key!="b131_pair_masks_source")continue;
      auto pos=sources.find(',');
      if(pos!=std::string::npos){
        crop[0]=sources.substr(0,pos)=="CROP_SEG";
        crop[1]=sources.substr(pos+1)=="CROP_SEG";
      }
    }
  }
};
bool enabled(const char* key){
  const char* v=std::getenv(key);
  return !v||std::string(v)!="0";
}
#ifdef B132_REPLAY_FLOW
// Same image scale and flow gates as geometryLoop. The debug dump does
// not contain the live weighted tracker's exclusion regions.
struct ReplayMotion {
  cv::Mat previous;
  PairMotion step(const Frame& f,const std::vector<uint8_t>& rgb,int64_t last,bool reset){
    const int w=f.rgb.w,h=f.rgb.h;
    const double scale=std::min(640./w,360./h);
    cv::Mat gray,work;
    cv::resize(cv::Mat(h,w,CV_8UC3,const_cast<uint8_t*>(rgb.data())),work,
               cv::Size(std::max(1,int(std::lround(w*scale))),std::max(1,int(std::lround(h*scale)))),0,0,cv::INTER_AREA);
    cv::cvtColor(work,gray,f.rgb.encoding=="rgb8"?cv::COLOR_RGB2GRAY:cv::COLOR_BGR2GRAY);
    PairMotion motion;
    if(!reset&&f.stamp-last<=120000000LL){
      const auto cam=b54::estimateTowerCameraMotion(previous,gray);
      if(cam&&cam->inliers>=50&&cam->inlier_ratio>=.30&&cam->rms<=1.8){
        const auto& A=cam->affine;
        const double sx=double(work.cols)/w,sy=double(work.rows)/h;
        motion.from=last;motion.to=f.stamp;
        motion.affine={{A(0,0),A(0,1)*sy/sx,A(0,2)/sx,A(1,0)*sx/sy,A(1,1),A(1,2)/sy}};
      }
    }
    previous=gray;
    return motion;
  }
};
#endif
struct Trial {
  ObservationTracker tracker;
  CardDisplayStability cards;
  int paired3=0,confirmed3=0,current3=0,any=0;
  int windows=0,after_current=0,drops_to_zero=0;
  bool previous_current=false;
  template<class Depth>
  void step(const Frame& f,const std::vector<PairObservation>& pairs,const std::vector<ObservedLayer>& layers,
            Depth depth,bool reset,const PairMotion& motion){
    if(reset){cards.reset();tracker.reset();}
    std::vector<TowerDisplaySample> samples;
    const auto tracks=observedTowerPreview({},samples,pairs,tracker,f.stamp,layers,f.rgb.w,f.rgb.h,depth,{},f.pixels,motion);
    const auto shown=cards.update(tracks,f.stamp);
    int current=0;std::ostringstream ids;
    for(const auto& t:shown)if(!t.held&&t.value.current){
      if(t.value.metric_full_observed||t.value.action!="NO_ACT")throw std::runtime_error("Unsafe promotion");
      if(current++)ids<<',';
      ids<<baseCode(t.value.type)<<'@'<<int((t.value.box[0]+t.value.box[2])/2)<<'#'<<t.value.id;
    }
    std::cout<<" "<<pairs.size()<<" "<<tracks.size()<<" "<<current<<" "<<(current?ids.str():"-");
    if(reset)++windows;
    else if(previous_current){++after_current;drops_to_zero+=current==0;}
    previous_current=current>0;
    paired3+=pairs.size()==3;confirmed3+=tracks.size()==3;current3+=current==3;any+=current>0;
  }
  void report(const char* name)const{
    std::cout<<name<<" pairs3="<<paired3<<" tracks3="<<confirmed3<<" current3="<<current3<<" any="<<any
             <<" windows="<<windows<<" after_current="<<after_current<<" drops_to_zero="<<drops_to_zero<<"\n";
  }
};
}
int main(int argc,char** argv){
  if(argc<2)return 2;
  Trial before,partner,combined;
#ifdef B132_REPLAY_FLOW
  cv::setNumThreads(1);
  ReplayMotion registration;
#endif
  int64_t last=0;
  int previous_w=0,previous_h=0;
  std::string previous_frame;
  std::cout<<"seq [pairs tracks current code@x#id]x3 (before, partner, combined) added corroborated conflicts surface_reject seam_reject material_changes proposed_crop_only\n";
  for(int arg=1;arg<argc;++arg)try{
    const std::string dir=std::string(argv[arg])+"/";
    const Frame f(dir);
    const int w=f.rgb.w,h=f.rgb.h;
    const auto rgb=bytes(dir+"rgb.bin",size_t(w)*h*3),z=bytes(dir+"depth.bin",size_t(w)*h*2);
    auto depth=[&](int x,int y){const auto i=2*(y*w+x);return .001*(z[i]+256*z[i+1]);};
    auto color=[&](int x,int y){
      const auto* c=rgb.data()+3*(y*w+x);const bool red=f.rgb.encoding=="rgb8";
      return std::array<int,3>{c[red?0:2],c[1],c[red?2:0]};
    };
    const bool reset=!last||f.stamp<=last||f.stamp-last>250000000LL||
                     previous_w!=w||previous_h!=h||previous_frame!=f.rgb.frame;
    PairMotion motion;
#ifdef B132_REPLAY_FLOW
    motion=registration.step(f,rgb,last,reset);
#endif
    last=f.stamp;previous_w=w;previous_h=h;previous_frame=f.rgb.frame;
    ObservationAudit audit;
    std::vector<ObservedLayer> layers;
    for(size_t i=0;i<f.raw.size();++i)
      if(auto l=observeLayer(f.raw[i],int(i),0,w,h,f.fy,depth,audit,true))layers.push_back(*l);
    for(size_t i=0;i<f.children.size();++i)if(f.crop[i])
      if(auto l=observeLayer(f.children[i],int(i),2,w,h,f.fy,depth,audit,true))layers.push_back(*l);
    auto all=associateLayers(layers,f.fy,audit);
    auto no_votes=all;
    for(auto& p:no_votes)p.contact_supported=false;
    std::cout<<f.seq;
    before.step(f,no_votes,layers,depth,reset,motion);
    PosePartnerAudit a;
    if(f.z.stamp==f.stamp&&f.info.stamp==f.stamp)
      appendPosePartners(all,layers,f.raw,f.poses,f.poses.size(),w,h,f.fy,depth,color,a);
    no_votes=all;
    for(auto& p:no_votes)p.contact_supported=false;
    partner.step(f,no_votes,layers,depth,reset,motion);
    int corrected=0;
    if(f.z.stamp==f.stamp&&enabled("B132_PAIR_RGB_CONSENSUS"))
      for(auto& p:all)corrected+=checkPairMaterial(p,f.raw,w,h,f.fy,depth,color);
    motion.allow_face_match=enabled("B132_VISIBLE_FACE_MATCH");
    combined.step(f,all,layers,depth,reset,motion);
    std::cout<<" "<<a.accepted<<" "<<a.corroborated<<" "<<a.conflicts<<" "<<a.surface_rejects<<" "<<a.seam_rejects<<" "<<corrected;
    // Counterfactual coverage only. We cannot know whether Pose would have
    // finished in time for scheduling, or what the engines would return.
    std::cout<<" ";
    bool proposed=false;
    if(sharedCropSlot(f.seq)&&f.z.stamp==f.stamp&&f.info.stamp==f.stamp){
      const auto primary=b131::selectPair(f.raw,w,h,f.fy,depth,nullptr,true,nullptr,nullptr,true);
      if(primary.valid()){
        const auto& lo=f.raw[primary.lower].box;const auto& hi=f.raw[primary.upper].box;
        if(auto base=topAwareNativeCrop(lo,hi,w,h)){
          if(auto joint=sharedPoseCrop(*base,lo,hi,f.raw,f.poses,w,h,f.fy,depth,color)){
            std::cout<<base->x<<","<<base->y<<","<<base->w<<"->"<<joint->x<<","<<joint->y<<","<<joint->w;
            proposed=true;
          }
        }
      }
    }
    if(!proposed)std::cout<<"-";
    std::cout<<"\n";
  }catch(const std::exception& e){std::cerr<<argv[arg]<<": "<<e.what()<<"\n";return 2;}
  std::cout<<"frames="<<argc-1<<"\n";
  before.report("before");partner.report("partner");combined.report("combined");
}
