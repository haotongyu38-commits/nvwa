#pragma once
#include <nvwa_common/physical_preview.hpp>
#include <nvwa_common/span_lattice_cubes.hpp>
#include <opencv2/calib3d.hpp>
#include <map>
#include <numeric>

namespace nvwa {
// B0: organized, sampled RGB-D adjacency, followed by local plane patches.
// No new dependency, no point removal from the original conflict cloud.
struct B129RoiSplit {
  std::vector<LocalCube> cells;
  // Exact attempted sets, only copied during opt-in offline capture.
  std::vector<std::vector<size_t>> oracle_sets;
  std::vector<std::string> oracle_kinds;
  size_t components=0,large_components=0,plane_patches=0,local_fits=0;
  size_t proposed=0,conflict_rejected=0,projection_rejected=0,overlap_rejected=0;
  size_t budget_stopped=0;
  double largest_share=0.,best_plane_share=0.,best_component_plane_share=0.;
};
inline std::vector<std::vector<size_t>> b129ConnectedSamples(
    const std::vector<PhysicalSample>& samples,int stride,
    const std::vector<size_t>& subset) {
  std::vector<std::vector<size_t>> result;
  if(stride<1||samples.size()>1600||subset.empty())return result;
  std::map<std::pair<int,int>,size_t> grid;
  for(size_t i:subset)if(i<samples.size()&&samples[i].point.allFinite())
    grid[{samples[i].pixel.x,samples[i].pixel.y}]=i;
  std::vector<size_t> parent(samples.size());
  std::iota(parent.begin(),parent.end(),0);
  auto root=[&](size_t a){while(parent[a]!=a){parent[a]=parent[parent[a]];a=parent[a];}return a;};
  for(const auto& item:grid){
    const size_t i=item.second;const auto& p=samples[i].point;
    for(const auto& delta:std::array<std::pair<int,int>,4>{{{1,0},{0,1},{1,1},{-1,1}}}){
      auto it=grid.find({item.first.first+stride*delta.first,item.first.second+stride*delta.second});
      if(it==grid.end())continue;
      const size_t j=it->second;const auto& q=samples[j].point;
      const double band=rangeDepthBand(std::min(p.z(),q.z()));
      // A depth jump separates surfaces; a 3-D gap also prevents connecting
      // a distant diagonal sample through a missing pixel.
      if(std::abs(p.z()-q.z())>std::max(.045,3.*band)||
         (p-q).norm()>std::max(.075,4.*band))continue;
      parent[root(j)]=root(i);
    }
  }
  std::map<size_t,std::vector<size_t>> by_root;
  for(const auto& item:grid)by_root[root(item.second)].push_back(item.second);
  for(auto& item:by_root)result.push_back(std::move(item.second));
  std::sort(result.begin(),result.end(),[](const auto& a,const auto& b){
    return a.size()!=b.size()?a.size()>b.size():a.front()<b.front();
  });
  return result;
}
// Oriented cube SAT: touching faces are allowed, volumetric overlap is not.
inline bool b129CubeOverlap(const LocalCube& a,const LocalCube& b){
  const Eigen::Vector3d delta=b.center-a.center;
  auto separated=[&](Eigen::Vector3d axis){
    if(axis.norm()<1e-8)return false;
    axis.normalize();
    const double r=a.edge*.5*(a.axes.transpose()*axis).cwiseAbs().sum()+
      b.edge*.5*(b.axes.transpose()*axis).cwiseAbs().sum();
    return std::abs(delta.dot(axis))>=r-.006;
  };
  for(int i=0;i<3;++i){
    if(separated(a.axes.col(i))||separated(b.axes.col(i)))return false;
    for(int j=0;j<3;++j)if(separated(a.axes.col(i).cross(b.axes.col(j))))return false;
  }
  return true;
}
// Check the *first* intersection of each observed optical ray with the
// proposed solid. A point farther than the predicted front surface is
// free-space conflict, not an acceptable rear-face observation.
inline bool b129RoiCubeCloud(const LocalCube& q,const std::vector<Eigen::Vector3d>& cloud){
  if(!q.center.allFinite()||!q.axes.allFinite()||q.center.z()<.15||
     (q.axes.transpose()*q.axes-Eigen::Matrix3d::Identity()).norm()>1e-3||
     q.axes.determinant()<.999)return false;
  const double half=q.edge*.5,band=rangeDepthBand(q.center.z());
  const Eigen::Vector3d origin=-q.axes.transpose()*q.center;
  size_t supported=0,foreign=0,free_space=0;
  for(const auto& p:cloud){
    if(!p.allFinite()||p.z()<=.15)continue;
    const Eigen::Vector3d local=q.axes.transpose()*(p-q.center);
    if(local.cwiseAbs().maxCoeff()<half-.5*band)++foreign;
    const Eigen::Vector3d ray=q.axes.transpose()*(p/p.z());
    double enter=0.,leave=std::numeric_limits<double>::infinity();
    bool hit=true;
    for(int k=0;k<3;++k){
      if(std::abs(ray[k])<1e-9){if(std::abs(origin[k])>half){hit=false;break;}continue;}
      double l=(-half-origin[k])/ray[k],h=(half-origin[k])/ray[k];
      if(l>h)std::swap(l,h);
      enter=std::max(enter,l);leave=std::min(leave,h);
      if(enter>leave){hit=false;break;}
    }
    if(!hit||enter<=.15)continue;
    const double tolerance=std::max(.020,2.*band);
    if(std::abs(p.z()-enter)<=tolerance&&
       std::abs(local.cwiseAbs().maxCoeff()-half)<=band)++supported;
    else if(p.z()>enter+tolerance)++free_space;
  }
  // Foreign is checked both globally and against local support, so a
  // large unrelated ROI cannot dilute a conflicting small hypothesis.
  return supported>=20&&double(foreign)<=.05*cloud.size()&&
    double(foreign)<=.05*(supported+foreign)&&
    double(free_space)<=.10*(supported+free_space);
}
inline bool b129RoiCubeMask(const LocalCube& q,const cv::Mat& mask,
    double sx,double sy,const cv::Mat& K,const cv::Mat& D,const cv::Mat& hsv){
  if(hsv.type()!=CV_8UC3||hsv.size()!=mask.size())return false;
  if(mask.empty()||mask.type()!=CV_8UC1||sx<=0.||sy<=0.)return false;
  std::vector<cv::Point3d> xyz;
  for(const auto& p:q.vertices()){
    if(!p.allFinite()||p.z()<=.15)return false;
    xyz.emplace_back(p.x(),p.y(),p.z());
  }
  std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
  std::vector<cv::Point> poly,hull;
  for(const auto& p:uv){
    const double x=p.x*sx,y=p.y*sy;
    if(!std::isfinite(x)||!std::isfinite(y)||x<3||y<3||
       x>=mask.cols-3||y>=mask.rows-3)return false;
    poly.emplace_back(cvRound(x),cvRound(y));
  }
  cv::convexHull(poly,hull);const auto box=cv::boundingRect(hull);
  if(box.area()<100)return false;
  for(auto& p:hull)p-=box.tl();
  cv::Mat silhouette=cv::Mat::zeros(box.size(),CV_8UC1),binary,inter;
  cv::fillConvexPoly(silhouette,hull,cv::Scalar(255));
  cv::compare(mask(box),0,binary,cv::CMP_GT);
  cv::bitwise_and(silhouette,binary,inter);
  const int area=cv::countNonZero(silhouette);
  if(area<100||double(cv::countNonZero(inter))<.85*area)return false;
  // Validate raw material on the candidate, not only on the parent ROI.
  // Red+blue union admits the split-colour top without using a class label.
  cv::Mat r1,r2,blue,material;
  cv::inRange(hsv(box),cv::Scalar(0,55,45),cv::Scalar(18,255,255),r1);
  cv::inRange(hsv(box),cv::Scalar(165,55,45),cv::Scalar(179,255,255),r2);
  cv::inRange(hsv(box),cv::Scalar(90,55,45),cv::Scalar(140,255,255),blue);
  cv::bitwise_or(r1,r2,material);cv::bitwise_or(material,blue,material);
  cv::bitwise_and(material,inter,material);
  return double(cv::countNonZero(material))>=.65*area;
}
// Refit a plane with a known local ownership set. This avoids another
// 3-plane RANSAC search for every connected component/patch.
inline std::optional<PlaneFit> b129RefitOwnedPlane(
    const std::vector<Eigen::Vector3d>& local,std::vector<size_t> ids,double band){
  if(ids.size()<40)return {};
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  for(size_t k:ids){if(k>=local.size()||!local[k].allFinite())return {};center+=local[k];}
  center/=double(ids.size());
  Eigen::Matrix3d scatter=Eigen::Matrix3d::Zero();
  for(size_t k:ids){const Eigen::Vector3d d=local[k]-center;scatter.noalias()+=d*d.transpose();}
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(scatter);
  if(eig.info()!=Eigen::Success||eig.eigenvalues()[1]<1e-10)return {};
  PlaneFit p;p.normal=eig.eigenvectors().col(0);p.offset=-p.normal.dot(center);
  double sq=0.;
  for(size_t k:ids){const double residual=signedDistance(p,local[k]);sq+=residual*residual;}
  p.rmse=std::sqrt(sq/ids.size());
  if(!std::isfinite(p.rmse)||p.rmse>rangePlaneRmsFromBand(band))return {};
  p.inliers=std::move(ids);return p;
}
template<class Budget>
inline B129RoiSplit b129SplitRoi(const std::vector<PhysicalSample>& samples,
    const std::vector<Eigen::Vector3d>& cloud,const MeasuredCuboid& measured,
    int stride,const cv::Mat& mask,double sx,double sy,const cv::Mat& K,const cv::Mat& D,
    const cv::Mat& hsv,const Eigen::Vector3d& up,bool allow_top,Budget budget,bool capture=false){
  B129RoiSplit out;
  if(samples.size()!=cloud.size()||cloud.size()<80||cloud.size()>1600||stride<1)return out;
  std::vector<size_t> all(cloud.size());std::iota(all.begin(),all.end(),0);
  const auto components=b129ConnectedSamples(samples,stride,all);
  out.components=components.size();
  if(!components.empty())out.largest_share=double(components.front().size())/cloud.size();
  for(const auto& c:components)if(c.size()>=80)++out.large_components;
  auto time=[&](){if(budget())return true;++out.budget_stopped;return false;};
  auto propose=[&](std::vector<LocalCube> cells){
    if(cells.empty()||cells.size()>4||out.cells.size()+cells.size()>4)return;
    // All-or-nothing for a lattice. Never emit a partially validated tiling.
    out.proposed+=cells.size();
    for(size_t i=0;i<cells.size();++i){
      auto& q=cells[i];
      if(!time())return;
      if((q.edge<.25&&!allow_top)||!b129RoiCubeCloud(q,cloud)){++out.conflict_rejected;return;}
      if(!b129RoiCubeMask(q,mask,sx,sy,K,D,hsv)){++out.projection_rejected;return;}
      for(const auto& old:out.cells)if(b129CubeOverlap(old,q)){++out.overlap_rejected;return;}
      for(size_t j=0;j<i;++j)if(b129CubeOverlap(cells[j],q)){++out.overlap_rejected;return;}
      q.inferred=true;q.size_status=CadSizeStatus::NOT_MEASURED;
    }
    if(time())out.cells.insert(out.cells.end(),cells.begin(),cells.end());
  };
  auto fit=[&](const MeasuredCuboid& m,const std::vector<Eigen::Vector3d>& local){
    if(!time())return;
    for(const auto& p:m.planes)out.best_plane_share=std::max(out.best_plane_share,double(p.inliers.size())/local.size());
    // Reuse the existing physical fit and lattice, never loosen dimensions.
    auto a=fitLocalCube(m,local,.35,false,up);
    auto b=allow_top?fitLocalCube(m,local,.20,false,up):std::optional<LocalCube>{};
    if(bool(a)!=bool(b)){propose({a?*a:*b});return;}
    if(a&&b)return;
    if(!time())return;
    auto cells=spanLatticeCubes(m,local,.025,.045,rangeDepthBand(medianDepth(local)));
    propose(std::move(cells));
  };
  // Spatially distinct depth regions: remeasure each independently. Keep
  // work bounded to two regions; don't refit the whole original ROI.
  size_t region_fits=0;
  for(const auto& ids:components){
    if(ids.size()<80||ids.size()>.90*cloud.size()||region_fits>=2)continue;
    if(!time())return out;
    std::vector<Eigen::Vector3d> local;local.reserve(ids.size());
    for(size_t i:ids)local.push_back(cloud[i]);
    ++region_fits;++out.local_fits;
    if(capture){out.oracle_sets.push_back(ids);out.oracle_kinds.push_back("depth");}
    MeasuredCuboid m;
    const double band=rangeDepthBand(medianDepth(local));
    std::vector<int> remap(cloud.size(),-1);
    for(size_t j=0;j<ids.size();++j)remap[ids[j]]=int(j);
    for(const auto& p:measured.planes){
      std::vector<size_t> owned;
      for(size_t k:p.inliers)if(k<remap.size()&&remap[k]>=0)owned.push_back(size_t(remap[k]));
      if(auto q=b129RefitOwnedPlane(local,std::move(owned),band))m.planes.push_back(std::move(*q));
    }
    if(m.planes.empty()&&time()){
      if(auto p=ransacPlane(local,band,80,48))m.planes.push_back(std::move(*p));
    }
    m.plane_count=m.planes.size();
    for(size_t k=0;k<m.planes.size();++k){
      if(!time())return out;
      const auto& p=m.planes[k];
      out.best_component_plane_share=std::max(out.best_component_plane_share,double(p.inliers.size())/local.size());
      if(auto f=fitVisibleOutline(local,m.planes,k,band))m.outlines.push_back(*f);
    }
    fit(m,local);
  }
  // A touching or coplanar stack need not have a depth discontinuity.
  // Split each original RANSAC plane into connected patches, then reuse
  // local outline and metric lattice fitting on up to three large patches.
  struct Patch{size_t plane;std::vector<size_t> ids;};
  std::vector<Patch> patches;
  for(size_t k=0;k<measured.planes.size();++k){
    if(!time())return out;
    const auto& p=measured.planes[k];
    for(auto& ids:b129ConnectedSamples(samples,stride,p.inliers))
      if(ids.size()>=80)patches.push_back({k,std::move(ids)});
  }
  out.plane_patches=patches.size();
  std::stable_sort(patches.begin(),patches.end(),[](const auto& a,const auto& b){return a.ids.size()>b.ids.size();});
  size_t patch_fits=0;
  for(const auto& patch:patches){
    if(patch_fits>=3||out.cells.size()>=4)break;
    if(!time())return out;
    std::vector<Eigen::Vector3d> local;local.reserve(patch.ids.size());
    for(size_t i:patch.ids)local.push_back(cloud[i]);
    // Refit a local plane from its current owned points, never borrow a
    // remote disconnected patch's outline.
    ++patch_fits;++out.local_fits;
    if(capture){out.oracle_sets.push_back(patch.ids);out.oracle_kinds.push_back("plane");}
    std::vector<size_t> owned(local.size());std::iota(owned.begin(),owned.end(),0);
    auto p=b129RefitOwnedPlane(local,std::move(owned),rangeDepthBand(medianDepth(local)));
    if(!p)continue;
    MeasuredCuboid m;m.planes.push_back(*p);m.plane_count=1;
    if(auto f=fitVisibleOutline(local,m.planes,0))m.outlines.push_back(*f);
    fit(m,local);
  }
  return out;
}
} // namespace nvwa
