#include <nvwa_common/b131_pair_geometry.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  cv::Mat K=(cv::Mat_<double>(3,3)<<700,0,320,0,700,240,0,0,1);
  const auto level_frame=b131::pairStackAxes(Eigen::Matrix3d::Identity(),Eigen::Vector3d(0,-1,0));
  assert(b130_stack::validAxes(level_frame)&&(level_frame[2]==b130_stack::V{0.,-1.,0.}));
  cv::Mat raw(480,640,CV_8UC3,cv::Scalar(160,30,20)),hsv;
  std::array<SegInstance,2> layers;
  std::array<PoseBox,2> det;
  for(int i=0;i<2;++i){
    const int y=240-i*98;
    auto& m=layers[i];
    m.box={271,float(y),369,float(y+98),.96f,1};
    m.mask.resize(raw.total());
    for(int j=y;j<y+98;++j)std::fill_n(m.mask.begin()+640*j+271,98,255);
    det[i]=m.box;
    for(int k=0;k<4;++k)det[i].keypoints[k]={k%2?271.f:369.f,float(y+98*(k/2)),.8f};
  }
  auto depth=[](int x,int y){return x>=271&&x<369&&y>=142&&y<338?2.5:3.5;};
  auto run=[&](bool allow,bool corrupt=false,bool small=false,bool joint=false,bool marginal=false,
               bool aligned_training=false){
    auto sample=[&](const SegInstance& m,int){
      std::vector<PhysicalSample> s;
      for(int y=int(m.box.y1);y<m.box.y2;y+=3)for(int x=271;x<369;x+=3){
        double z=depth(x,y);
        const unsigned hash=unsigned(x)*2654435761u+unsigned(y)*2246822519u;
        if(corrupt&&(hash>>30)==0)z+=aligned_training?.045:.6;
        if(aligned_training&&!corrupt&&(hash>>30)!=0)z+=.025;
        if(marginal&&m.box.y1>200&&(hash>>30)==0&&(hash&3u)==0)z+=.05;
        const double focal=small?1225.:700.;
        s.push_back({{x,y},{(x-320)*z/focal,(y-240)*z/focal,z}});
      }
      return s;
    };
    cv::cvtColor(raw,hsv,cv::COLOR_BGR2HSV);
    b131::PairAudit audit;
    auto intrinsics=K.clone();
    if(small)intrinsics.at<double>(0,0)=intrinsics.at<double>(1,1)=1225.;
    std::optional<b131::VerifiedPair> verified;
    std::function<double(const PhysicalSample&,int)> aligned;
    if(aligned_training)aligned=[&](const PhysicalSample& p,int){return depth(p.pixel.x,p.pixel.y);};
    std::string result=b131::checkPair(layers[0],layers[1],det,raw,hsv,false,intrinsics,{},Eigen::Vector3d(0,-1,0),
      sample,depth,[&]{return allow;},true,audit,joint?&verified:nullptr,joint,joint,false,aligned,aligned_training);
    if(joint)assert(bool(verified)==(result=="SHADOW_PAIR_SUPPORTED"));
    if(aligned_training&&!corrupt)assert(audit.temporal_samples[0]>0&&audit.temporal_samples[1]>0);
    std::cerr<<result<<"\n";
    return result;
  };
  assert(run(false)=="PAIR_BUDGET");
  assert(run(false,false,false,true)=="PAIR_BUDGET");
  assert(run(true)=="PAIR_UNKNOWN_STRUCTURE");
  assert(run(true,false,false,true)!="SHADOW_PAIR_SUPPORTED");
  assert(run(true,false,false,true,true)!="SHADOW_PAIR_SUPPORTED");
  raw.rowRange(238,242).setTo(cv::Scalar(76,15,10));
  assert(run(true)=="SHADOW_PAIR_SUPPORTED");
  assert(run(true,false,false,true)=="SHADOW_PAIR_SUPPORTED");
  const auto original_lower=det[0].keypoints;
  det[0].keypoints={};
  assert(run(true,false,false,true)=="SHADOW_PAIR_SUPPORTED");
  assert(run(true,true,false,true)!="SHADOW_PAIR_SUPPORTED");
  raw.rowRange(238,242).setTo(cv::Scalar(160,30,20));
  assert(run(true,false,false,true)!="SHADOW_PAIR_SUPPORTED");
  raw.rowRange(238,242).setTo(cv::Scalar(76,15,10));
  det[0].keypoints=original_lower;
  assert(run(true,false,false,true,true)=="SHADOW_PAIR_SUPPORTED");
  assert(run(true,false,true)=="PAIR_COMPETING_200");
  assert(run(true,false,true,true)!="SHADOW_PAIR_SUPPORTED");
  assert(run(true,true)=="PAIR_HOLDOUT");
  assert(run(true,true,false,true)!="SHADOW_PAIR_SUPPORTED");
  assert(run(true,false,false,true,false,true)=="SHADOW_PAIR_SUPPORTED");
  assert(run(true,true,false,true,false,true)!="SHADOW_PAIR_SUPPORTED");
  const auto lower_corner=det[0].keypoints[3];
  det[0].keypoints[3]={};
  assert(b131::minimumPairCorners(0,true)==3&&b131::minimumPairCorners(1,true)==4);
  assert(run(true,false,false,true)=="SHADOW_PAIR_SUPPORTED");
  assert(run(true,true,false,true)!="SHADOW_PAIR_SUPPORTED");
  raw.rowRange(238,242).setTo(cv::Scalar(160,30,20));
  assert(run(true,false,false,true)!="SHADOW_PAIR_SUPPORTED");
  det[0].keypoints[3]=lower_corner;
  raw.rowRange(238,242).setTo(cv::Scalar(76,15,10));
  layers[1].box.class_id=0;
  assert(run(true)=="PAIR_LAYER_MATERIAL");
  assert(run(true,false,false,true)!="SHADOW_PAIR_SUPPORTED");
  raw.rowRange(142,240).setTo(cv::Scalar(10,10,215));
  assert(run(true)=="SHADOW_PAIR_SUPPORTED");
  assert(run(true,false,false,true)=="SHADOW_PAIR_SUPPORTED");
  det[1].keypoints={};
  assert(run(true)=="PAIR_KPT_REPROJECTION");
  assert(run(true,false,false,true)!="SHADOW_PAIR_SUPPORTED");
}
