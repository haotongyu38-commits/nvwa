#pragma once
#include <nvwa_common/b131_pair_shadow.hpp>
#include <nvwa_common/b130_stack_preview.hpp>
#include <nvwa_common/b131_far_face.hpp>

namespace nvwa::b131 {
// No CAD, material, tracking or action outputs cross this boundary.
struct PairAudit {
  std::array<int,2> train{},held{},corners{};
  std::array<double,2> support{{-1.,-1.}};
  double single=-1.,top=-1.;
  bool contact=false,seam=false;
};

inline double supportOn(const LocalCube& c,const std::vector<PhysicalSample>& held){
  if(held.empty())return 0.;
  const double tol=rangeSupportWidth(rangeDepthBand(c.center.z()),.018);
  size_t hits=0;
  for(const auto& s:held){
    const auto d=(c.axes.transpose()*(s.point-c.center)).cwiseAbs().maxCoeff();
    if(std::abs(d-.5*c.edge)<=tol)++hits;
  }
  return double(hits)/held.size();
}

// Ignore arbitrary cyclic corner numbering. Never reuse a projected vertex.
inline int cornerSupport(const LocalCube& c,const PoseBox& det,const cv::Mat& K,const cv::Mat& D){
  std::vector<cv::Point3d> xyz;
  for(const auto& v:c.vertices()){
    if(!v.allFinite()||v.z()<=.15)return 0;
    xyz.emplace_back(v.x(),v.y(),v.z());
  }
  std::vector<cv::Point2d> uv;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
  const double limit=std::clamp(.10*std::min(det.x2-det.x1,det.y2-det.y1),4.,16.);
  std::array<bool,8> seen{};int count=0;
  for(const auto& p:det.keypoints)if(p.confidence>=.5f&&p.confidence<=1.f){
    double best=limit;int index=-1;
    for(int i=0;i<8;++i){
      const double d=std::hypot(p.x-uv[i].x,p.y-uv[i].y);
      if(d<best){best=d;index=i;}
    }
    if(index>=0&&!seen[index]){seen[index]=true;++count;}
  }
  return count;
}

template<class Sample,class Depth,class Budget>
const char* checkPair(const std::array<SegInstance,2>& layers,const std::array<PoseBox,2>& det,
    const cv::Mat& raw,const cv::Mat& hsv,bool rgb,const cv::Mat& K,const cv::Mat& D,
    const Eigen::Vector3d& up,Sample sample,Depth depth,Budget budget,bool band_step,PairAudit& a){
  if(!up.allFinite()||std::abs(up.norm()-1.)>1e-5)return "PAIR_GRAVITY";
  if(raw.empty()||hsv.empty()||layers[0].box.class_id!=layers[1].box.class_id)return "PAIR_INPUT";
  std::array<std::optional<LocalCube>,2> cubes;
  std::array<std::vector<PhysicalSample>,2> hold;
  std::vector<PhysicalSample> train;
  cv::Mat mask=cv::Mat::zeros(raw.size(),CV_8U);
  cv::Mat withheld=cv::Mat::zeros(raw.size(),CV_8U);

  for(int k=0;k<2;++k){
    if(!budget())return "PAIR_BUDGET";
    const auto& m=layers[k];const auto& b=m.box;
    if(m.mask.size()!=raw.total()||layers[1-k].mask.size()!=raw.total()||
       !(b.x1>=1&&b.y1>=1&&b.x2<=raw.cols-1&&b.y2<=raw.rows-1&&b.x2>b.x1&&b.y2>b.y1))
      return "PAIR_GRID";
    const cv::Rect bounds(int(b.x1),int(b.y1),int(std::ceil(b.x2))-int(b.x1),
                          int(std::ceil(b.y2))-int(b.y1));
    for(int y=bounds.y;y<bounds.br().y;++y)for(int x=bounds.x;x<bounds.br().x;++x)
      if(m.mask[size_t(y)*raw.cols+x])mask.at<uint8_t>(y,x)=255;
    std::vector<Eigen::Vector3d> points;
    // Spatial hash avoids a row/stride alias. Drop every shared mask pixel.
    for(const auto& s:sample(m,0)){
      const auto p=s.pixel;
      if(!bounds.contains(p)||layers[1-k].mask[size_t(p.y)*raw.cols+p.x])continue;
      const unsigned hash=unsigned(p.x)*2654435761u+unsigned(p.y)*2246822519u;
      if((hash>>30)==0){hold[k].push_back(s);withheld.at<uint8_t>(p)=1;}
      else {points.push_back(s.point);train.push_back(s);}
    }
    a.train[k]=int(points.size());a.held[k]=int(hold[k].size());
    if(points.size()<80||hold[k].size()<40)return "PAIR_SPARSE";
    const double z=medianDepth(points);
    if(!(z>=1.5&&z<=4.))return "PAIR_RANGE";
    const auto measured=measureVisibleEdges(points);
    if(!budget())return "PAIR_BUDGET";
    if(auto top=fitLocalCube(measured,points,.20,false,up)){
      a.top=supportOn(*top,hold[k]);return "PAIR_COMPETING_200";
    }
    cubes[k]=fitLocalCube(measured,points,.35,false,up);
    if(!cubes[k])cubes[k]=farFace(measured,points,up);
    if(!cubes[k]||cubes[k]->inferred)return k?"PAIR_UPPER_UNKNOWN":"PAIR_LOWER_UNKNOWN";
    a.support[k]=supportOn(*cubes[k],hold[k]);
    a.corners[k]=cornerSupport(*cubes[k],det[k],K,D);
    if(a.support[k]<.78)return "PAIR_HOLDOUT";
    if(a.corners[k]<4)return "PAIR_KPT_REPROJECTION";
  }
  if(!budget())return "PAIR_BUDGET";
  const auto& lo=*cubes[0];const auto& hi=*cubes[1];
  const auto single=[&](const LocalCube& q){
    return .5*(supportOn(q,hold[0])+supportOn(q,hold[1]));
  };
  a.single=std::max(single(lo),single(hi));
  if(train.size()>1600){
    std::vector<PhysicalSample> sub;
    for(size_t i=0;i<1600;++i)sub.push_back(train[i*train.size()/1600]);
    train.swap(sub);
  }
  const auto cloud=physicalCloud(train);
  const auto whole=measureVisibleEdges(cloud);
  if(!budget())return "PAIR_BUDGET";
  if(auto q=fitLocalCube(whole,cloud,.35,false,up))a.single=std::max(a.single,single(*q));
  if(auto q=fitLocalCube(whole,cloud,.20,false,up))a.top=single(*q);
  if(a.top>=.78)return "PAIR_COMPETING_200";
  if(a.single>=.78||a.single+.15>=.5*(a.support[0]+a.support[1]))return "PAIR_SINGLE";
  a.contact=physicalLayerContact(lo,hi,up);
  if(!a.contact)return "PAIR_CONTACT";
  if(!budget())return "PAIR_BUDGET";
  const auto fit_depth=[&](int x,int y){
    return withheld.at<uint8_t>(y,x)?0.:depth(x,y);
  };
  auto volume=b130StackPreview(train,whole,up,mask,hsv,double(hsv.cols)/raw.cols,
    double(hsv.rows)/raw.rows,K,D,cv::boundingRect(mask),layers[0].box.class_id,fit_depth,budget);
  if(!budget())return "PAIR_BUDGET";
  if(volume.cells.size()!=2)return "PAIR_VOLUME";
  for(int k=0;k<2;++k){
    if((cubes[k]->center-volume.cells[k].center).norm()>.085)return "PAIR_CENTER";
    const auto& b=volume.boxes[k];
    PoseBox box;box.x1=b[0];box.y1=b[1];box.x2=b[2];box.y2=b[3];
    if(!(bboxIoU(box,layers[k].box)>=.55))return "PAIR_PROJECTION";
    volume.evidence_samples.insert(volume.evidence_samples.end(),hold[k].begin(),hold[k].end());
  }
  volume.evidence_mask=mask;
  const auto e=b130MeasureLayerEvidence(volume,raw,hsv,rgb,layers[0].box.class_id,K,D,depth,budget,band_step);
  a.seam=e[0].extent.valid&&e[1].extent.valid&&e[0].face_axis==e[1].face_axis&&e[0].face_sign==e[1].face_sign;
  const Eigen::Vector3d delta=hi.center-lo.center;
  if(!budget())return "PAIR_BUDGET";
  if(!supportsLayers(a.seam,true,a.contact,(delta-up*delta.dot(up)).norm()))return "PAIR_UNKNOWN_STRUCTURE";
  return "SHADOW_PAIR_SUPPORTED";
}
}
