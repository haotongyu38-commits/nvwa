#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
namespace nvwa {
// No detector class or history. Two independently supported planes, a
// near-full shared edge, transverse span and an independent silhouette.
inline std::optional<LocalCube> previewDualFaceCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,const cv::Mat& mask,
    double sx,double sy,const cv::Mat& K,const cv::Mat& D,std::string* reason=nullptr){
  const auto fail=[&](const char* why)->std::optional<LocalCube>{if(reason)*reason=why;return {};};
  if(cloud.size()<80||cloud.size()>1600||m.planes.size()<2)return fail("NO_TWO_PLANES");
  if(mask.empty()||mask.type()!=CV_8UC1||sx<=0||sy<=0||
     (std::abs(edge-.20)>.001&&std::abs(edge-.35)>.001))return fail("INVALID_INPUT");
  cv::Mat binary;cv::compare(mask,0,binary,cv::CMP_GT);
  const int mask_area=cv::countNonZero(binary);
  if(mask_area<400)return fail("MASK_AREA");
  const auto bounds=cv::boundingRect(binary);
  if(bounds.x<3||bounds.y<3||bounds.br().x>mask.cols-3||bounds.br().y>mask.rows-3)return fail("MASK_CLIPPED");
  std::optional<LocalCube> best;const char* last="NO_ORTHOGONAL_PAIR";
  for(const auto& seam:m.edges){
    if(seam.first>=m.planes.size()||seam.second>=m.planes.size())continue;
    const auto& a=m.planes[seam.first];const auto& b=m.planes[seam.second];
    if(a.inliers.size()<40||b.inliers.size()<40||a.rmse>.006||b.rmse>.006||
       std::abs(a.normal.dot(b.normal))>.10)continue;
    if(std::abs(seam.length()-edge)>.025){last="SEAM_LENGTH";continue;}
    const Eigen::Vector3d anchor=(seam.a+seam.b)*.5;
    if(anchor.z()<.15||!anchor.allFinite())continue;
    Eigen::Vector3d n=a.normal,t=b.normal;
    if(n.dot(anchor)>0)n=-n;if(t.dot(anchor)>0)t=-t;
    if(-n.dot(anchor.normalized())<.20||-t.dot(anchor.normalized())<.20)continue;
    t=(t-n*n.dot(t)).normalized();
    const Eigen::Vector3d line=n.cross(t).normalized();
    if(!line.allFinite())continue;
    auto span=[&](const PlaneFit& p,const Eigen::Vector3d& inward){
      std::vector<double> v;v.reserve(p.inliers.size());std::array<bool,5> bins{};
      for(size_t i:p.inliers){
        if(i>=cloud.size())continue;
        const double d=(cloud[i]-anchor).dot(inward);v.push_back(d);
        if(d>=-.01&&d<=edge+.01)bins[std::clamp(int(d/edge*5),0,4)]=true;
      }
      if(v.size()<40)return -1.;
      std::sort(v.begin(),v.end());
      if(v[v.size()/50]<-.025||v[v.size()-1-v.size()/50]>edge+.025||
         std::count(bins.begin(),bins.end(),true)<2)return -1.;
      return v[v.size()-1-v.size()/50];
    };
    const double sa=span(a,-t),sb=span(b,-n);
    if(sa<.30*edge||sb<.30*edge||std::max(sa,sb)<edge-.025){last="TRANSVERSE_SUPPORT";continue;}
    LocalCube q;q.edge=edge;q.center=anchor-(n+t)*edge*.5;
    q.axes.col(0)=n;q.axes.col(1)=t;q.axes.col(2)=line;
    size_t good=0;
    for(const auto& p:cloud){
      const Eigen::Vector3d d=(q.axes.transpose()*(p-q.center)).cwiseAbs();
      if(d.maxCoeff()<=edge*.5+.018&&std::abs(d.maxCoeff()-edge*.5)<=.012)++good;
    }
    q.coverage=double(good)/cloud.size();
    if(q.coverage<.85){last="CLOUD_COVERAGE";continue;}
    std::vector<cv::Point3d> xyz;
    for(const auto& p:q.vertices())if(p.allFinite()&&p.z()>.15)xyz.emplace_back(p.x(),p.y(),p.z());
    if(xyz.size()!=8)continue;
    std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
    std::vector<cv::Point> poly,hull;
    for(auto p:uv){
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x*sx<3||p.y*sy<3||
         p.x*sx>=mask.cols-3||p.y*sy>=mask.rows-3)break;
      poly.emplace_back(cvRound(p.x*sx),cvRound(p.y*sy));
    }
    if(poly.size()!=8){last="PROJECTED_CLIPPED";continue;}
    cv::convexHull(poly,hull);
    cv::Mat silhouette=cv::Mat::zeros(mask.size(),CV_8UC1),inter;
    cv::fillConvexPoly(silhouette,hull,cv::Scalar(255));cv::bitwise_and(silhouette,binary,inter);
    const int overlap=cv::countNonZero(inter),area=cv::countNonZero(silhouette);
    if(!area||double(overlap)/mask_area<.90||double(overlap)/(area+mask_area-overlap)<.80){
      last="SILHOUETTE_IOU";continue;
    }
    if(best&&(best->center-q.center).norm()>.025)return fail("AMBIGUOUS_PAIR");
    if(!best||q.coverage>best->coverage)best=q;
  }
  if(!best)return fail(last);
  if(reason)*reason="OK";return best;
}
// Strip a SMALL non-material appendage, e.g. a neutral floor leaking into
// a red/blue Seg mask. Actual raw cloud is still used for certification.
inline cv::Mat previewMaterialSilhouette(const cv::Mat& mask,const cv::Mat& hsv){
  if(mask.empty()||mask.type()!=CV_8UC1||hsv.type()!=CV_8UC3||mask.size()!=hsv.size())return {};
  cv::Mat r1,r2,b,material,binary;
  cv::inRange(hsv,cv::Scalar(0,55,45),cv::Scalar(18,255,255),r1);
  cv::inRange(hsv,cv::Scalar(165,55,45),cv::Scalar(179,255,255),r2);
  cv::inRange(hsv,cv::Scalar(90,55,45),cv::Scalar(140,255,255),b);
  cv::bitwise_or(r1,r2,material);cv::bitwise_or(material,b,material);
  cv::compare(mask,0,binary,cv::CMP_GT);cv::bitwise_and(material,binary,material);
  const int before=cv::countNonZero(binary),after=cv::countNonZero(material);
  if(before<400||after<.80*before||after>=before)return {};
  return material;
}
}
