#pragma once
#include <nvwa_common/preview_front_face.hpp>
namespace nvwa {
// Alternative current-frame pose evidence; dimensions are rule parameters.
// Never use a nominal outline as an observed RGB boundary.
struct NominalFaceFit {
  LocalCube cube;
  double rms_mm=0.,all_rms_mm=0.;
  std::array<double,4> edge_support{};
};
inline std::optional<NominalFaceFit> nominalFaceFromObservedQuad(
    const PlaneFit& plane,const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::vector<cv::Point2d>& observed,const cv::Mat& K,const cv::Mat& D,
    std::string& why){
  auto fail=[&](const char* s)->std::optional<NominalFaceFit>{why=s;return {};};
  if(observed.size()!=4||cloud.size()<80||cloud.size()>1600||
     (std::abs(edge-.20)>1e-9&&std::abs(edge-.35)>1e-9))return fail("INPUT");
  if(plane.rmse>.006||std::abs(plane.normal.z())<.65)return fail("PLANE");
  std::vector<cv::Point2d> rays;cv::undistortPoints(observed,rays,K,D);
  if(rays.size()!=4)return fail("RAYS");
  std::array<Eigen::Vector3d,4> p;
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  for(size_t i=0;i<4;++i){
    const Eigen::Vector3d r(rays[i].x,rays[i].y,1.);
    const double den=plane.normal.dot(r);
    if(!r.allFinite()||std::abs(den)<.30)return fail("GRAZING");
    const double z=-plane.offset/den;
    if(!std::isfinite(z)||z<.15||z>4.)return fail("RANGE");
    p[i]=r*z;center+=p[i]*.25;
  }
  Eigen::Vector3d x=(p[1]-p[0]+p[2]-p[3])*.5,y=(p[3]-p[0]+p[2]-p[1])*.5;
  if(x.norm()<.045||y.norm()<.045)return fail("DEGENERATE");
  x.normalize();y-=x*x.dot(y);
  if(y.norm()<.045)return fail("DEGENERATE");y.normalize();
  Eigen::Vector3d normal=x.cross(y).normalized();
  if(normal.dot(center)>0.)normal=-normal;
  NominalFaceFit fit;auto& q=fit.cube;
  q.edge=edge;q.center=center-normal*edge*.5;
  q.axes.col(0)=x;q.axes.col(1)=y;q.axes.col(2)=x.cross(y).normalized();
  if(!q.center.allFinite()||!q.axes.allFinite())return fail("POSE");
  const std::array<Eigen::Vector3d,4> corners{{center-(x+y)*edge*.5,
    center+(x-y)*edge*.5,center+(x+y)*edge*.5,center+(-x+y)*edge*.5}};
  std::vector<cv::Point3d> xyz;
  for(const auto& c:corners)xyz.emplace_back(c.x(),c.y(),c.z());
  std::vector<cv::Point2d> projected;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,projected);
  if(projected.size()!=4)return fail("PROJECTION");
  for(size_t i=0;i<4;++i)
    if(!std::isfinite(projected[i].x)||!std::isfinite(projected[i].y)||
       cv::norm(projected[i]-observed[i])>2.)return fail("RGB_CORNER_REPROJECTION");
  size_t good=0;double sum=0.,all=0.;std::array<bool,16> interior{};
  const double h=edge*.5;
  for(const auto& pt:cloud){
    if(!pt.allFinite())return fail("NONFINITE");
    const Eigen::Vector3d local=q.axes.transpose()*(pt-q.center);
    const Eigen::Vector3d v=local.cwiseAbs()-Eigen::Vector3d::Constant(h);
    // Euclidean distance to the FINITE cube surface, not an infinite plane.
    const double dist=std::abs(v.cwiseMax(0.).norm()+std::min(0.,v.maxCoeff()));
    all+=dist*dist;if(dist<=.006){++good;sum+=dist*dist;}
    const Eigen::Vector3d d=pt-center;const double a=d.dot(x),b=d.dot(y);
    if(std::abs(plane.normal.dot(pt)+plane.offset)<=.006&&std::abs(a)<=h&&std::abs(b)<=h)
      interior[std::clamp(int(4*(a+h)/edge),0,3)*4+std::clamp(int(4*(b+h)/edge),0,3)]=true;
  }
  q.coverage=double(good)/cloud.size();
  fit.rms_mm=good?1000.*std::sqrt(sum/good):INFINITY;
  fit.all_rms_mm=1000.*std::sqrt(all/cloud.size());
  if(q.coverage<.78)return fail("COVERAGE");
  if(fit.rms_mm>4.||fit.all_rms_mm>6.)return fail("SURFACE_RMS");
  if(std::count(interior.begin(),interior.end(),true)<12)return fail("INTERIOR");
  why="POSE_CANDIDATE";return fit;
}
template<class DepthAt>
inline std::optional<NominalFaceFit> previewNominalFaceCube(
    const MeasuredCuboid& m,const std::vector<Eigen::Vector3d>& cloud,double edge,
    const cv::Mat& rgb,const cv::Mat& K,const cv::Mat& D,DepthAt depth_at,std::string& why){
  auto fail=[&](const char* s)->std::optional<NominalFaceFit>{why=s;return {};};
  if(!m.single_face||m.outlines.empty())return fail("NO_DOMINANT_FACE");
  const auto& plane=*m.single_face;
  if(plane.rmse>.006||std::abs(plane.normal.z())<.65||rgb.empty()||rgb.type()!=CV_8UC3)return fail("PLANE");
  const auto& raw=m.outlines.front().raw_extent_corners;
  if(m.outlines.front().plane_index!=0)return fail("PLANE_ASSOCIATION");
  const Eigen::Vector3d a=raw[1]-raw[0],b=raw[3]-raw[0];
  if(!a.allFinite()||!b.allFinite()||a.norm()<.045||b.norm()<.045)return fail("RAW_EXTENT");
  const Eigen::Vector3d x=a.normalized(),y=b.normalized(),fc=(raw[0]+raw[1]+raw[2]+raw[3])*.25;
  const std::array<Eigen::Vector3d,4> seed{{fc-(x+y)*edge*.5,fc+(x-y)*edge*.5,
    fc+(x+y)*edge*.5,fc+(-x+y)*edge*.5}};
  std::vector<cv::Point3d> xyz;
  for(const auto& c:seed){if(!c.allFinite()||c.z()<.15)return fail("SEED");xyz.emplace_back(c.x(),c.y(),c.z());}
  std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
  // Existing subpixel RGB line fitter: >=18/24 inliers per edge, no
  // ambiguous competing gradient, bounded search. Seed alone is no evidence.
  const auto observed=previewRefineFrontRgbQuad(rgb,uv);
  if(observed.size()!=4)return fail("RGB_FOUR_EDGES");
  auto fit=nominalFaceFromObservedQuad(plane,cloud,edge,observed,K,D,why);
  if(!fit)return {};
  const auto& q=fit->cube;
  const Eigen::Vector3d u=q.axes.col(0),v=q.axes.col(1);
  Eigen::Vector3d normal=q.axes.col(2);if(normal.dot(q.center)>0.)normal=-normal;
  const Eigen::Vector3d center=q.center+normal*edge*.5;
  const std::array<Eigen::Vector3d,4> corners{{center-(u+v)*edge*.5,center+(u-v)*edge*.5,
    center+(u+v)*edge*.5,center+(-u+v)*edge*.5}};
  xyz.clear();for(const auto& c:corners)xyz.emplace_back(c.x(),c.y(),c.z());
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
  const auto midpoint=(uv[0]+uv[1]+uv[2]+uv[3])*.25;
  constexpr int stations=12;
  std::vector<cv::Point2d> pixels;
  for(int side=0;side<4;++side){
    const auto delta=uv[(side+1)%4]-uv[side];const double len=cv::norm(delta);
    if(!std::isfinite(len)||len<24.)return fail("SHORT_PROJECTION");
    cv::Point2d out(-delta.y/len,delta.x/len);
    if(out.dot(midpoint-(uv[side]+uv[(side+1)%4])*.5)>0.)out=-out;
    for(int j=0;j<stations;++j){
      const auto p=uv[side]+delta*(.12+.76*(j+.5)/stations);
      for(double d:{-5.,5.,-2.,2.}){
        const auto z=p+out*d;
        if(!std::isfinite(z.x)||!std::isfinite(z.y)||z.x<1||z.y<1||z.x>=rgb.cols-1||z.y>=rgb.rows-1)
          return fail("PROJECTED_CLIPPED");
        pixels.emplace_back(cvRound(z.x),cvRound(z.y));
      }
    }
  }
  std::vector<cv::Point2d> rays;cv::undistortPoints(pixels,rays,K,D);
  if(rays.size()!=pixels.size())return fail("RAYS");
  for(int side=0;side<4;++side){
    int hits=0;
    for(int j=0;j<stations;++j){
      const size_t i=4*(side*stations+j);
      const double z0=depth_at(int(pixels[i].x),int(pixels[i].y)),z1=depth_at(int(pixels[i+1].x),int(pixels[i+1].y));
      const Eigen::Vector3d r0(rays[i].x,rays[i].y,1.),r1(rays[i+1].x,rays[i+1].y,1.);
      const double den=plane.normal.dot(r1);
      if(!std::isfinite(z0)||!std::isfinite(z1)||z0<.15||z1<.15||z0>4.||z1>4.||std::abs(den)<.30)continue;
      const double expected=-plane.offset/den;
      if(std::abs(plane.normal.dot(r0*z0)+plane.offset)>.006||z1<expected+.008||
         std::abs(plane.normal.dot(r1*z1)+plane.offset)<.006)continue;
      const auto c0=rgb.at<cv::Vec3b>(int(pixels[i+2].y),int(pixels[i+2].x));
      const auto c1=rgb.at<cv::Vec3b>(int(pixels[i+3].y),int(pixels[i+3].x));
      const cv::Vec3d diff(double(c0[0])-c1[0],double(c0[1])-c1[1],double(c0[2])-c1[2]);
      if(cv::norm(diff)>=24.)++hits;
    }
    fit->edge_support[side]=double(hits)/stations;
  }
  if(*std::min_element(fit->edge_support.begin(),fit->edge_support.end())<.70)return fail("RGB_DEPTH_EDGE_SUPPORT");
  why="ACCEPTED";return fit;
}
} // namespace nvwa
