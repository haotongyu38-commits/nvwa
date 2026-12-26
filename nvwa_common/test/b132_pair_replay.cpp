#include <nvwa_common/b132_native_crop.hpp>
#include <nvwa_common/b131_pair_geometry.hpp>
#include <nvwa_common/b131_measured_stack.hpp>
#include <fstream>
#include <cstdlib>
#include <sstream>
#include <iomanip>
#include <iostream>
#include <chrono>
#include <cstring>
#include <stdexcept>
using namespace nvwa;
// Standalone replay of saved native RGB-D/masks/keypoints. No model inference.
// Per-frame replay compares the geometry without a live queue or deadline.
// Usage: nvwa_b132_pair_replay frame_*/
int main(int argc,char**argv){try{
 const bool raw_cad=argc>1&&std::string(argv[1])=="--raw-cad";
 const int first=raw_cad?2:1;
 if(argc<=first)throw std::runtime_error("Pass captured frame directories");
 int evaluated=0,accepted=0,independent=0,three_proposals=0,raw_before=0,raw_after=0,contacts_before=0,contacts_after=0;
 const auto bytes=[](const std::string& file,void* destination,size_t size){
   std::ifstream in(file,std::ios::binary);
   if(!in.read(static_cast<char*>(destination),size))throw std::runtime_error("Missing/truncated input: "+file);
 };
 for(int f=first;f<argc;++f){
  std::string path=std::string(argv[f])+"/",line;
  int width=0,height=0,rgb_step=0,depth_width=0,depth_height=0,depth_step=0;
  std::string rgb_encoding,depth_encoding;
  cv::Mat K=cv::Mat::zeros(3,3,CV_64F),D=cv::Mat::zeros(1,5,CV_64F);
  bool calibrated=false;
  Eigen::Vector3d gravity(0,-1,0);int gravity_valid=0;
  bool assumed=false;
  std::vector<SegInstance> masks;
  std::array<SegInstance,2> children;
  std::ifstream meta(path+"meta.txt");
  while(std::getline(meta,line)){
   std::istringstream in(line);std::string name;in>>name;
   if(name=="rgb"){
     in>>width>>height>>rgb_step>>std::quoted(rgb_encoding);
     if(width<=0||height<=0||width>4096||height>4096||rgb_step<3*width||rgb_step>4*width||
        (rgb_encoding!="rgb8"&&rgb_encoding!="bgr8"))throw std::runtime_error("Unsupported RGB grid/encoding");
   }
   if(name=="depth")in>>depth_width>>depth_height>>depth_step>>std::quoted(depth_encoding);
   if(name=="gravity")in>>gravity_valid>>gravity.x()>>gravity.y()>>gravity.z();
   if(name=="K"){for(auto& x:cv::Mat_<double>(K))in>>x;calibrated=bool(in);}
   if(name=="D")for(auto& x:cv::Mat_<double>(D))in>>x;
   if(name=="mask"||name=="child"){
    int id;SegInstance s;auto& b=s.box;
    in>>id>>b.class_id>>b.score>>b.x1>>b.y1>>b.x2>>b.y2;
    if(id<0||id>=32||(name=="child"&&id>=2))throw std::runtime_error("Invalid mask index");
    s.mask.resize(width*height);
    bytes(path+name+"_"+std::to_string(id)+".bin",s.mask.data(),s.mask.size());
    if(name=="mask"){if(masks.size()<=size_t(id))masks.resize(id+1);masks[id]=std::move(s);}
    else children.at(id)=std::move(s);
   }
  }
  if(!calibrated||!cv::checkRange(K)||K.at<double>(0,0)<=0||K.at<double>(1,1)<=0)throw std::runtime_error("Missing valid intrinsics");
  if(!gravity_valid||!gravity.allFinite()||std::abs(gravity.norm()-1.)>1e-5)throw std::runtime_error("Missing valid gravity");
  if(width<=0||height<=0||depth_width!=width||depth_height!=height||
     depth_encoding!="16UC1"||depth_step<width*2||depth_step>width*4)
    throw std::runtime_error("Replay requires aligned 16UC1 native depth: "+path);
  std::vector<uint8_t> depth_bytes(size_t(depth_step)*height);
  bytes(path+"depth.bin",depth_bytes.data(),depth_bytes.size());
  const auto value=[&](int x,int y){uint16_t v;std::memcpy(&v,depth_bytes.data()+size_t(y)*depth_step+2*x,2);return v;};
  auto depth=[&](int x,int y){return .001*value(x,y);};
  b131::PairSearch second_proposal,third_proposal;
  const auto primary_proposal=b131::selectPair(masks,width,height,K.at<double>(1,1),depth,nullptr,true,&second_proposal,&third_proposal,true);
  three_proposals+=third_proposal.valid();
  std::cout<<"PROPOSALS "<<path<<" "<<primary_proposal.valid()+second_proposal.valid()
    <<" "<<primary_proposal.valid()+second_proposal.valid()+third_proposal.valid()<<"\n";
  std::array<std::array<PoseBox,2>,3> observations{};
  std::ifstream poses(path+"poses.txt");
  if(!poses)throw std::runtime_error("Missing saved keypoints: "+path);
  while(std::getline(poses,line)){
   std::istringstream in(line);std::string name;PoseBox b;
   in>>name>>b.class_id>>b.score>>b.x1>>b.y1>>b.x2>>b.y2;
   for(auto& k:b.keypoints)in>>k.x>>k.y>>k.confidence;
   if(name=="seg_roi_lower")observations[0][0]=b;
   if(name=="seg_roi_upper")observations[0][1]=b;
   if(name=="seg_roi_second_lower")observations[1][0]=b;
   if(name=="seg_roi_second_upper")observations[1][1]=b;
   if(name=="seg_roi_third_lower")observations[2][0]=b;
   if(name=="seg_roi_third_upper")observations[2][1]=b;
  }
  std::array<b131::PairSearch,3> pairs;
  bool exact=false,has_crop=false;
  std::ifstream decisions(path+"decisions.txt");
  if(!decisions)throw std::runtime_error("Missing saved decisions: "+path);
  while(std::getline(decisions,line)){
   if(line=="\"rgbd_sync\" \"EXACT\"")exact=true;
   // New logs record the selected scale; older ones report the input masks.
   if((line.rfind("\"b131_pair_masks_source\" ",0)==0&&line.find("CROP_SEG")!=std::string::npos)||
      line=="\"b132_pair_native_consensus\" \"true\"")has_crop=true;
   if(line.find("\"tower_gravity_source\" \"OPTICAL_LEVEL_ASSUMPTION\"")!=std::string::npos||
      line.find("\"tower_gravity_source\" \"VISUAL_ODOM_INITIAL_LEVEL")!=std::string::npos)assumed=true;
   sscanf(line.c_str(),"\"b131_pair_indices\" \"%d,%d",&pairs[0].lower,&pairs[0].upper);
   sscanf(line.c_str(),"\"b131_second_pair_indices\" \"%d,%d",&pairs[1].lower,&pairs[1].upper);
   sscanf(line.c_str(),"\"b131_third_pair_indices\" \"%d,%d",&pairs[2].lower,&pairs[2].upper);
  }
  std::vector<uint8_t> rgb_bytes(size_t(rgb_step)*height);
  bytes(path+"rgb.bin",rgb_bytes.data(),rgb_bytes.size());
  cv::Mat rgb(height,width,CV_8UC3,rgb_bytes.data(),rgb_step),hsv;
  const bool is_rgb=rgb_encoding=="rgb8";
  const double scale=std::min(640.0/width,360.0/height);
  cv::Mat display;
  cv::resize(rgb,display,{std::max(1,int(std::lround(width*scale))),
                         std::max(1,int(std::lround(height*scale)))},0.,0.,cv::INTER_AREA);
  cv::cvtColor(display,hsv,is_rgb?cv::COLOR_RGB2HSV:cv::COLOR_BGR2HSV);
  bool fixed_grid=false;
  auto sample=[&](const SegInstance& mask,int){
   const auto& b=mask.box;
   int x0=std::max(1,int(std::ceil(b.x1))),y0=std::max(1,int(std::ceil(b.y1)));
   int x1=std::min(width-1,int(std::ceil(b.x2))),y1=std::min(height-1,int(std::ceil(b.y2)));
   double area=double(x1-x0)*(y1-y0);
   int stride=area<=1600?1:std::max(2,int(std::ceil(std::sqrt(area/1000.))));
   std::vector<cv::Point2d> pixels,normal;
   std::vector<double> zs;
   auto collect=[&](int step){
    pixels.clear();zs.clear();
    const int gx=fixed_grid?step*((x0+step-1)/step):x0;
    const int gy=fixed_grid?step*((y0+step-1)/step):y0;
    for(int y=gy;y<y1;y+=step)for(int x=gx;x<x1;x+=step){
     int q=y*width+x;float z=value(x,y)*.001f;
     if(mask.mask[q]&&mask.mask[q-1]&&mask.mask[q+1]&&mask.mask[q-width]&&mask.mask[q+width]&&z>=.15f&&z<=4.f){pixels.emplace_back(x,y);zs.push_back(z);}
    }
   };
   collect(stride);
   if(stride>1&&pixels.size()<450){
    int floor=std::max(1,int(std::ceil(std::sqrt(area/24000.))));
    int next=std::max(floor,std::min(stride-1,int(std::floor(stride*std::sqrt(std::max(1.,double(pixels.size()))/650.)))));
    if(next<stride)collect(next);
   }
   if(pixels.size()>1600){
    std::vector<cv::Point2d> reduced;std::vector<double> reduced_z;
    for(size_t i=0;i<1600;++i){size_t j=i*pixels.size()/1600;reduced.push_back(pixels[j]);reduced_z.push_back(zs[j]);}
    pixels.swap(reduced);zs.swap(reduced_z);
   }
   std::vector<PhysicalSample> out;if(pixels.empty())return out;
   cv::undistortPoints(pixels,normal,K,D);
   for(size_t i=0;i<pixels.size();++i)out.push_back({{int(pixels[i].x),int(pixels[i].y)},{normal[i].x*zs[i],normal[i].y*zs[i],zs[i]}});
   return out;
  };
  if(raw_cad){
    std::array<std::vector<LocalCube>,2> candidates;
    for(size_t i=0;i<masks.size();++i){
      const auto& m=masks[i];const auto& b=m.box;
      if(b.class_id<0||b.class_id>1||b.x1<5||b.y1<5||b.x2>width-5||b.y2>height-5)continue;
      const auto cloud=physicalCloud(sample(m,0));if(cloud.size()<80)continue;
      const auto old=fitLocalCube(measureVisibleEdges(cloud),cloud,.35,false,gravity);
      auto current=old;
      if(!current)if(auto retry=recoverRawBaseConsensus(cloud,gravity))current=retry->cube;
      if(old){++raw_before;candidates[0].push_back(*old);}
      if(current){++raw_after;candidates[1].push_back(*current);}
      std::cout<<"CAD "<<path<<" "<<i<<" "<<bool(old)<<" "<<bool(current)<<"\n";
    }
    std::array<int,2> count{};
    for(size_t k=0;k<2;++k){
      const auto& cubes=candidates[k];
      for(size_t i=0;i<cubes.size();++i)for(size_t j=0;j<cubes.size();++j){
        if(i==j||(cubes[j].center-cubes[i].center).dot(gravity)<=0.)continue;
        // This diagnostic follows the optical-level preview's local-axis policy.
#ifdef NVWA_B132_REPLAY_BASELINE
        const auto local=assumed?b131::stackUp(cubes[i],cubes[j]):std::optional<Eigen::Vector3d>{};
#else
        const auto local=assumed?b131::stackUp(cubes[i],cubes[j],gravity):std::optional<Eigen::Vector3d>{};
#endif
        if(measurePreviewLayerContact(cubes[i],cubes[j],local?*local:gravity).within_limits)++count[k];
      }
    }
    contacts_before+=count[0];contacts_after+=count[1];
    std::cout<<"CONTACTS "<<path<<" "<<count[0]<<" "<<count[1]<<"\n";
  }
  for(int k=0;k<3;++k){
   auto pair=pairs[k];if(!pair.valid())continue;
#ifdef NVWA_B132_REPLAY_BASELINE
   const auto enough=[](const PoseBox& b){
     return std::count_if(b.keypoints.begin(),b.keypoints.end(),[](const auto& p){return p.confidence>=.5&&p.confidence<=1.;})>=4;
   };
   if(!enough(observations[k][0])||!enough(observations[k][1]))continue;
#else
   if(b131::pairCornerCount(observations[k][1])<4)continue;
#endif
   auto lower=k==0&&!children[0].mask.empty()?children[0]:masks.at(pair.lower);
   auto upper=k==0&&!children[1].mask.empty()?children[1]:masks.at(pair.upper);
#ifndef NVWA_B132_REPLAY_BASELINE
   const bool native_pair=!k&&exact&&has_crop&&!children[0].mask.empty()&&!children[1].mask.empty()&&
      pair.lower>=0&&pair.upper>=0&&size_t(std::max(pair.lower,pair.upper))<masks.size()&&
      b132::preferNativePair(masks[pair.lower],masks[pair.upper],lower,upper,width,height,K.at<double>(1,1),depth);
   if(native_pair){
     lower=masks[pair.lower];upper=masks[pair.upper];
   }
#endif
   b131::PairAudit audit;std::optional<b131::VerifiedPair> verified;
   const auto begin=std::chrono::steady_clock::now();
   fixed_grid=false;
   auto result=b131::checkPair(lower,upper,observations[k],rgb,hsv,is_rgb,K,D,gravity,sample,depth,[]{return true;},true,audit,&verified
#ifndef NVWA_B132_REPLAY_BASELINE
     ,assumed,true,k==0&&(!std::getenv("B132_LAYER_YAW")||std::string(std::getenv("B132_LAYER_YAW"))=="1")
#endif
   );
   const char* grid_retry="NOT_RUN";
#ifndef NVWA_B132_REPLAY_BASELINE
   if(k==0&&!verified&&!pairs[1].valid()&&!pairs[2].valid()&&
      (b131::retryPairWithFixedGrid(result)||b132::retryNativeStructure(native_pair,result))){
     fixed_grid=true;
     b131::PairAudit retry_audit;
     grid_retry=b131::checkPair(lower,upper,observations[k],rgb,hsv,is_rgb,K,D,gravity,sample,depth,
       []{return true;},true,retry_audit,&verified,assumed,true,false);
     if(verified){result=grid_retry;audit=retry_audit;}
   }
#endif
   const double ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
   ++evaluated;accepted+=bool(verified);
#ifndef NVWA_B132_REPLAY_BASELINE
   independent+=verified&&verified->measured_bases.has_value();
#endif
   std::cout<<"PAIR "<<path<<" "<<k<<" "<<result<<" "<<audit.support[0]<<","<<audit.support[1]<<" "<<audit.corners[0]<<","<<audit.corners[1]<<" "<<audit.volume_trials<<" "<<ms
     <<" "<<audit.volume_reason<<" "<<(audit.lower_seam_confirmed?"RGBD_SEAM":"--")<<" "<<grid_retry<<"\n";
  }
 }
 std::cout<<"SUMMARY frames="<<argc-first<<" evaluated="<<evaluated<<" accepted="<<accepted
   <<" three_proposals="<<three_proposals<<" independent_bases="<<independent<<"\n";
 if(raw_cad)std::cout<<"RAW_SUMMARY cad="<<raw_before<<"->"<<raw_after<<" contacts="<<contacts_before<<"->"<<contacts_after<<"\n";
 return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<"\n";return 1;}}
