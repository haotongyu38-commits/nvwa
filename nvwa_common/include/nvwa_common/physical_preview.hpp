#pragma once
#include <nvwa_common/physical_preview_rules.hpp>
#include <nvwa_common/preview_top_orientation.hpp>
#include <nvwa_common/preview_fusion.hpp>
#include <nvwa_common/geometry.hpp>
#include <nvwa_common/layer_geometry.hpp>
#include <opencv2/imgproc.hpp>
namespace nvwa {
struct PhysicalSample {cv::Point pixel;Eigen::Vector3d point;};
struct PhysicalHint {std::string source="RAW_MASK";bool inferred=false;};
struct LocalCube {
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  Eigen::Matrix3d axes=Eigen::Matrix3d::Identity();
  double edge=0.,coverage=0.;
  bool inferred=false;
  std::array<Eigen::Vector3d,8> vertices()const {
    auto v=cuboidCorners(edge);
    for(auto& q:v)q=center+axes*(q-Eigen::Vector3d(0,0,edge*.5));
    return v;
  }
};
inline Eigen::Vector3d faceCenter(const FaceOutline& f){
  return (f.corners[0]+f.corners[1]+f.corners[2]+f.corners[3])*.25;
}
inline bool supportedFace(const FaceOutline& f){
  return std::count(f.side_supported.begin(),f.side_supported.end(),true)>=3&&
    std::count(f.corner_supported.begin(),f.corner_supported.end(),true)>=2;
}
// Independent CAD proposal from observed face dimensions. Validate against
// the same depth cloud; never turn a nominal vertex into a measured point.
inline std::optional<LocalCube> fitLocalCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,bool partial,
    const Eigen::Vector3d& up){
  std::optional<LocalCube> best;
  for(const auto& f:m.outlines){
    if(!supportedFace(f))continue;
    Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
    const double an=a.norm(),bn=b.norm();
    if(an<.045||bn<.045||std::abs(a.normalized().dot(b.normalized()))>.10)continue;
    Eigen::Vector3d x=a.normalized(),y=b.normalized(),n=x.cross(y).normalized();
    if(!n.allFinite())continue;
    Eigen::Vector3d fc=faceCenter(f);
    if(n.dot(fc)>0)n=-n;
    if(std::abs(n.dot(fc.normalized()))<.22)continue;
    bool inferred=false;
    if(!(nearSize(an,edge)&&nearSize(bn,edge))){
      if(!partial||std::abs(n.dot(up))>.30)continue;
      const bool av=std::abs(x.dot(up))>.90,bv=std::abs(y.dot(up))>.90;
      const double height=av?an:bn,width=av?bn:an;
      if(av==bv||!nearSize(width,edge)||height<.06||height>edge+.02)continue;
      const Eigen::Vector3d vertical=av?x:y;
      const Eigen::Vector3d vup=vertical.dot(up)>0?vertical:Eigen::Vector3d(-vertical);
      double hi=-INFINITY;for(const auto& pt:f.corners)hi=std::max(hi,pt.dot(vup));
      bool anchored=false;
      for(size_t k=0;k<4;++k)if(f.side_supported[k]&&
        std::abs(f.corners[k].dot(vup)-hi)<.025&&
        std::abs(f.corners[(k+1)%4].dot(vup)-hi)<.025)anchored=true;
      if(!anchored)continue;
      fc-=vup*((edge-height)*.5);inferred=true;
    }
    LocalCube q;q.edge=edge;q.inferred=inferred;
    q.center=fc-n*(edge*.5);
    q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
    size_t good=0;
    for(const auto& pt:cloud){
      const Eigen::Vector3d d=(q.axes.transpose()*(pt-q.center)).cwiseAbs();
      if(d.maxCoeff()<=edge*.5+.025&&std::abs(d.maxCoeff()-edge*.5)<=.018)++good;
    }
    if(cloud.size()<80)continue;
    q.coverage=double(good)/cloud.size();
    if(q.coverage<.78)continue;
    if(best&&(q.center-best->center).norm()>.055)return std::nullopt;
    if(!best||q.coverage>best->coverage)best=q;
  }
  return best;
}
// Repository contact metric, in a level-assumed optical coordinate frame.
inline Eigen::Isometry3d localCubeBottomPose(const LocalCube& q){
  Eigen::Matrix3d level;level<<1,0,0,0,0,1,0,-1,0;
  const Eigen::Matrix3d a=level*q.axes;
  int k=0;for(int j=1;j<3;++j)if(std::abs(a(2,j))>std::abs(a(2,k)))k=j;
  Eigen::Vector3d z=a.col(k);if(z.z()<0)z=-z;
  Eigen::Vector3d x=a.col((k+1)%3);
  Eigen::Isometry3d pose=Eigen::Isometry3d::Identity();
  pose.linear().col(0)=x;pose.linear().col(1)=z.cross(x).normalized();pose.linear().col(2)=z;
  pose.translation()=level*q.center-z*q.edge*.5;
  return pose;
}
inline bool physicalLayerContact(const LocalCube& lower,const LocalCube& upper){
  const auto contact=measureLayerContact(localCubeBottomPose(lower),lower.edge,
    localCubeBottomPose(upper),upper.edge,.2618,.045,.65);
  return contact&&contact->within_limits;
}
inline std::vector<Eigen::Vector3d> physicalCloud(const std::vector<PhysicalSample>& s){
  std::vector<Eigen::Vector3d> p;p.reserve(s.size());for(const auto& q:s)p.push_back(q.point);return p;
}
inline void physicalBounds(SegInstance& s,int width,int height){
  int x0=width,y0=height,x1=0,y1=0;
  for(int y=0;y<height;++y)for(int x=0;x<width;++x)if(s.mask[size_t(y)*width+x]){
    x0=std::min(x0,x);x1=std::max(x1,x+1);y0=std::min(y0,y);y1=std::max(y1,y+1);
  }
  s.box.x1=float(x0);s.box.y1=float(y0);s.box.x2=float(x1);s.box.y2=float(y1);
}
inline double maskAgreement(const SegInstance& a,const SegInstance& b){
  if(a.mask.size()!=b.mask.size())return 0.;
  size_t na=0,nb=0,both=0;
  for(size_t i=0;i<a.mask.size();i+=7){na+=a.mask[i]!=0;nb+=b.mask[i]!=0;both+=a.mask[i]&&b.mask[i];}
  return na&&nb?double(both)/std::max(na,nb):0.;
}
inline cv::Mat smallPhysicalMask(const SegInstance& s,int w,int h,cv::Size size){
  cv::Mat m(h,w,CV_8UC1,const_cast<uint8_t*>(s.mask.data())),out;
  cv::resize(m,out,size,0,0,cv::INTER_NEAREST);return out;
}
// Reconstruct only geometry-local masks. Raw network messages are unchanged.
// Sample callback returns undistorted metric points from the current acquisition.
template<class Sample,class Project,class Budget>
void rebuildPhysicalMasks(std::vector<SegInstance>& seg,std::vector<bool>& skip,
    std::vector<PhysicalHint>& hints,int w,int h,const cv::Mat& rgb,const cv::Mat& hsv,
    bool level,bool split_model,Sample sample,Project project,Budget budget){
  const size_t n=seg.size();hints.resize(n);
  if(n>16||w<=0||h<=0||skip.size()!=n)return;
  const Eigen::Vector3d up(0,-1,0);
  struct Part {int color=-1;std::vector<PhysicalSample> samples;MeasuredCuboid geom;};
  std::vector<Part> parts(n);
  for(size_t i=0;i<n&&budget();++i){
    if(skip[i]||!validMergeBox(seg[i].box)||seg[i].mask.size()!=size_t(w)*h)continue;
    parts[i].color=materialColor(hsv,smallPhysicalMask(seg[i],w,h,rgb.size()));
    if(parts[i].color<0)continue;
    parts[i].samples=sample(seg[i],0);
    parts[i].geom=measureVisibleEdges(physicalCloud(parts[i].samples));
  }
  // A red/blue pair must have compatible planes, true half dimensions,
  // a joined near-square face and an actual mixed-face color split.
  if(split_model)for(size_t i=0;i<n&&budget();++i)for(size_t j=i+1;j<n&&budget();++j){
    if(skip[i]||skip[j]||parts[i].color<0||parts[j].color<0||parts[i].color==parts[j].color)continue;
    if(mergeIntersection(seg[i].box,seg[j].box)>.45*std::min(mergeArea(seg[i].box),mergeArea(seg[j].box)))continue;
    bool adjacent=false;
    for(const auto& a:parts[i].geom.outlines)for(const auto& b:parts[j].geom.outlines){
      if(!supportedFace(a)||!supportedFace(b))continue;
      const Eigen::Vector3d ax=a.corners[1]-a.corners[0],ay=a.corners[3]-a.corners[0];
      const Eigen::Vector3d bx=b.corners[1]-b.corners[0],by=b.corners[3]-b.corners[0];
      const double aw=std::max(ax.norm(),ay.norm()),ah=std::min(ax.norm(),ay.norm());
      const double bw=std::max(bx.norm(),by.norm()),bh=std::min(bx.norm(),by.norm());
      const Eigen::Vector3d na=ax.cross(ay).normalized(),nb=bx.cross(by).normalized();
      if(!na.allFinite()||!nb.allFinite()||!nearSize(aw,v3_material::top_edge)||!nearSize(bw,v3_material::top_edge))continue;
      const auto delta=faceCenter(b)-faceCenter(a);
      const Eigen::Vector3d axis=ax.norm()<ay.norm()?ax.normalized():ay.normalized();
      const Eigen::Vector3d across=na.cross(axis).normalized();
      const double angle=std::acos(std::clamp(std::abs(na.dot(nb)),0.,1.))*180./3.141592653589793;
      const double span=std::abs(delta.dot(axis))+(ah+bh)*.5;
      const double gap=std::abs(delta.dot(axis))-(ah+bh)*.5;
      if(std::abs(delta.dot(na))<=.012&&std::abs(delta.dot(across))<=.035&&
        splitTopHalves(ah,bh,span,(aw+bw)*.5,gap,angle))adjacent=true;
    }
    if(!adjacent)continue;
    SegInstance joined;joined.box=seg[i].box;joined.box.class_id=2;
    joined.box.score=std::min(seg[i].box.score,seg[j].box.score);
    joined.mask=seg[i].mask;for(size_t k=0;k<joined.mask.size();++k)joined.mask[k]|=seg[j].mask[k];
    physicalBounds(joined,w,h);
    auto cloud=physicalCloud(sample(joined,0));auto geom=measureVisibleEdges(cloud);
    const auto cube=fitLocalCube(geom,cloud,v3_material::top_edge,false,up);if(!cube)continue;
    const auto mask=smallPhysicalMask(joined,w,h,rgb.size());
    bool mixed=false;
    for(const auto& f:geom.outlines){
      if(!supportedFace(f)||!nearSize((f.corners[1]-f.corners[0]).norm(),v3_material::top_edge)||
         !nearSize((f.corners[3]-f.corners[0]).norm(),v3_material::top_edge))continue;
      std::array<cv::Point2f,4> uv;bool ok=true;
      for(size_t k=0;k<4;++k){auto q=project(f.corners[k]);if(!q){ok=false;break;}uv[k]=cv::Point2f(float(q->x),float(q->y));}
      if(ok&&previewMixedFace(rgb,mask,uv).valid){mixed=true;break;}
    }
    if(!mixed||!budget())continue;
    // Do not count a duplicate whole-top mask or either constituent again.
    for(size_t k=0;k<n;++k)if(k!=i&&k!=j&&!skip[k]&&maskAgreement(joined,seg[k])>.80)skip[k]=true;
    skip[i]=skip[j]=true;seg.push_back(std::move(joined));skip.push_back(false);
    hints.push_back({"MERGED_COLOR_HALVES",false});break;
  }
  if(!level)return;
  // Split same-colored tall masks at nominal 350 mm below the supported
  // top boundary. The split is explicitly inferred, not a measured seam.
  for(size_t i=0;i<n&&budget();++i){
    if(skip[i]||parts[i].color<0||seg.size()>=24)continue;
    const auto& box=seg[i].box;
    if(box.y1<5)continue; // top anchor not observed
    const bool clipped=box.y2>=h-6;
    std::optional<Eigen::Vector3d> vertical;
    double top=0.;
    for(const auto& f:parts[i].geom.outlines){
      if(!supportedFace(f))continue;
      const Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
      if(a.norm()<.05||b.norm()<.05)continue;
      const bool av=std::abs(a.normalized().dot(up))>.90,bv=std::abs(b.normalized().dot(up))>.90;
      if(av==bv)continue;
      Eigen::Vector3d v=av?a.normalized():b.normalized();
      if(v.dot(up)<0)v=-v;
      const double height=av?a.norm():b.norm(),width=av?b.norm():a.norm();
      if(stackedBaseCount(height,width,clipped)!=2)continue;
      // Top horizontal edge must have actual support, not just a bounding box.
      double hi=-INFINITY;for(const auto& q:f.corners)hi=std::max(hi,q.dot(v));
      bool anchored=false;
      for(size_t k=0;k<4;++k)if(f.side_supported[k]&&
        std::abs(f.corners[k].dot(v)-hi)<.025&&std::abs(f.corners[(k+1)%4].dot(v)-hi)<.025)anchored=true;
      if(!anchored)continue;
      vertical=v;top=hi;break;
    }
    if(!vertical)continue;
    auto grid=sample(seg[i],4);
    SegInstance upper,lower;upper.box=lower.box=box;
    // Do not manufacture a network class vote from physical color.
    upper.box.class_id=lower.box.class_id=box.class_id;
    upper.mask.assign(size_t(w)*h,0);lower.mask.assign(size_t(w)*h,0);
    size_t counts[2]{};
    for(const auto& q:grid){
      const int layer=q.point.dot(*vertical)>=top-v3_material::base_edge?0:1;
      auto& m=layer?lower.mask:upper.mask;
      for(int y=std::max(0,q.pixel.y-2);y<std::min(h,q.pixel.y+2);++y)
        for(int x=std::max(0,q.pixel.x-2);x<std::min(w,q.pixel.x+2);++x){
          const size_t k=size_t(y)*w+x;if(seg[i].mask[k]&&!m[k]){m[k]=1;++counts[layer];}
        }
    }
    if(counts[0]<500||counts[1]<500||!budget())continue;
    physicalBounds(upper,w,h);physicalBounds(lower,w,h);
    if(!validMergeBox(upper.box)||!validMergeBox(lower.box))continue;
    const auto uc=physicalCloud(sample(upper,0)),lc=physicalCloud(sample(lower,0));
    const auto ug=measureVisibleEdges(uc),lg=measureVisibleEdges(lc);
    const auto uq=fitLocalCube(ug,uc,v3_material::base_edge,false,up);
    const auto lq=fitLocalCube(lg,lc,v3_material::base_edge,clipped,up);
    if(!uq||!lq||!physicalLayerContact(*lq,*uq)||!budget())continue;
    skip[i]=true;
    seg.push_back(std::move(upper));skip.push_back(false);hints.push_back({"INFERRED_STACK_SPLIT",true});
    seg.push_back(std::move(lower));skip.push_back(false);hints.push_back({"INFERRED_STACK_SPLIT",true});
  }
}
}
