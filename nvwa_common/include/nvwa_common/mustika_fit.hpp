#pragma once
#include <nvwa_common/ball.hpp>
#include <nvwa_common/rgbd.hpp>
#include <array>
#include <string>
namespace nvwa {
struct MustikaFit {
  Eigen::Vector3d center=Eigen::Vector3d::Zero();
  double rmse_m=INFINITY,condition=INFINITY,coverage=0,occlusion=0;
  size_t samples=0,matched=0;
  bool valid=false;
  std::string reason="INVALID_INPUT";
};
// Known measured sphere radius, rectified aligned depth, original RGB box.
// Seed from the front surface, then fit actual 3D points and independently
// compare predicted FIRST surface intersections against measured optical Z.
inline MustikaFit localizeMustika(const DepthFrame& depth,const CameraIntrinsics& K,
    double x1,double y1,double x2,double y2,double radius,double tolerance=.012){
  MustikaFit out;
  if(!depth.valid()||depth.width>4096||depth.height>4096||!K.valid()||
     !std::isfinite(K.fx)||!std::isfinite(K.fy)||!std::isfinite(radius)||radius<.03||radius>.25||
     !std::isfinite(tolerance)||tolerance<=0||tolerance>.025||
     !std::isfinite(x1)||!std::isfinite(y1)||!std::isfinite(x2)||!std::isfinite(y2)||
     x1<0||y1<0||x2>=depth.width||y2>=depth.height||x2-x1<16||y2-y1<16)return out;
  const double u=(x1+x2)*.5,v=(y1+y2)*.5,rx=(x2-x1)*.5,ry=(y2-y1)*.5;
  const int stride=std::max(1,int(std::ceil(std::sqrt(4*rx*ry/3500.))));
  auto ray=[&](double x,double y){return Eigen::Vector3d((x-K.cx)/K.fx,(y-K.cy)/K.fy,1);};
  auto zAt=[&](int x,int y){return double(depth.meters[size_t(y)*depth.width+size_t(x)]);};
  auto inside=[&](int x,int y){const double a=(x-u)/rx,b=(y-v)/ry;return a*a+b*b;};
  std::vector<double> center_depth;
  for(int y=int(std::ceil(y1));y<=int(std::floor(y2));y+=stride)
    for(int x=int(std::ceil(x1));x<=int(std::floor(x2));x+=stride)
      if(inside(x,y)<=.12){const double d=zAt(x,y);if(std::isfinite(d)&&d>.05&&d<8)center_depth.push_back(d);}
  if(center_depth.size()<12){out.reason="NO_CENTER_DEPTH";return out;}
  auto mid=center_depth.begin()+center_depth.size()/2;
  std::nth_element(center_depth.begin(),mid,center_depth.end());
  const double front=*mid;
  const Eigen::Vector3d r=ray(u,v),seed=r*front+radius*r.normalized();
  std::vector<Eigen::Vector3d> pts;
  for(int y=int(std::ceil(y1));y<=int(std::floor(y2));y+=stride)
    for(int x=int(std::ceil(x1));x<=int(std::floor(x2));x+=stride){
      if(inside(x,y)>.90)continue;
      const double d=zAt(x,y);
      if(!std::isfinite(d)||d<=.05||d>=8||std::abs(d-front)>2*radius)continue;
      const Eigen::Vector3d p=ray(x,y)*d;
      if(std::abs((p-seed).norm()-radius)<=radius*.45)pts.push_back(p);
    }
  if(pts.size()<80){out.reason="INSUFFICIENT_SURFACE_POINTS";return out;}
  auto fit=fitSphere(pts,radius,seed);
  if(!fit.valid||!fit.center.allFinite()||(fit.center-seed).norm()>radius*.6){
    out.reason="SPHERE_FIT_REJECTED";return out;
  }
  std::vector<Eigen::Vector3d> inliers;
  for(const auto& p:pts)if(std::abs((p-fit.center).norm()-radius)<=tolerance)inliers.push_back(p);
  if(inliers.size()<80||double(inliers.size())/pts.size()<.75){out.reason="INSUFFICIENT_INLIERS";return out;}
  fit=fitSphere(inliers,radius,fit.center);
  if(!fit.valid||!fit.center.allFinite()||!std::isfinite(fit.condition)||fit.condition>20||
     fit.center.z()<=radius+.05||fit.residual_rmse>tolerance){out.reason="DEGENERATE_SPHERE";return out;}
  // Check that the fitted object accounts for the detector box size and location.
  // Exact pinhole tangent bounds, including off-axis sphere displacement.
  // A small fitted patch must account for most of the observed detector extent.
  // The 0.8 lower extent ratio is a conservative diagnostic gate; calibrate
  // detector-box error on held-out real captures before field acceptance.
  const double z=fit.center.z(),den=z*z-radius*radius;
  const double cx=fit.center.x(),cy=fit.center.y();
  const double px=K.fx*cx*z/den+K.cx,py=K.fy*cy*z/den+K.cy;
  const double hx=K.fx*radius*std::sqrt(cx*cx+den)/den;
  const double hy=K.fy*radius*std::sqrt(cy*cy+den)/den;
  if(!std::isfinite(px)||!std::isfinite(py)||!std::isfinite(hx)||!std::isfinite(hy)||
     std::abs(px-u)>rx*.25||std::abs(py-v)>ry*.25||
     hx/rx<.8||hx/rx>1.4||hy/ry<.8||hy/ry>1.4){
    out.reason="BOX_SPHERE_MISMATCH";return out;
  }
  double sq=0;size_t blocked=0;std::array<size_t,4> quadrants{},expected{};
  for(int y=int(std::ceil(y1));y<=int(std::floor(y2));y+=stride)
    for(int x=int(std::ceil(x1));x<=int(std::floor(x2));x+=stride){
      const Eigen::Vector3d d=ray(x,y);
      const double aa=d.squaredNorm(),bb=d.dot(fit.center),cc=fit.center.squaredNorm()-radius*radius;
      const double disc=bb*bb-aa*cc;
      // Avoid grazing rays with unstable depth at the sphere silhouette.
      if(disc<aa*radius*radius*.12)continue;
      const double pred=(bb-std::sqrt(disc))/aa;
      if(pred<=.05)continue;
      const int q=(x>=u?1:0)+(y>=v?2:0);
      ++out.samples;++expected[q];const double actual=zAt(x,y);
      if(!std::isfinite(actual)||actual<=.05)continue;
      const double error=actual-pred;
      if(error< -tolerance)++blocked;
      if(std::abs(error)<=tolerance){++out.matched;++quadrants[q];sq+=error*error;}
    }
  if(out.samples<80||out.matched<80){out.reason="NO_RAY_SUPPORT";return out;}
  out.coverage=double(out.matched)/out.samples;out.occlusion=double(blocked)/out.samples;
  out.rmse_m=std::sqrt(sq/out.matched);out.condition=fit.condition;
  for(int i=0;i<4;++i)if(expected[i]<10||double(quadrants[i])/expected[i]<.65){
    out.reason="PARTIAL_SPHERE_SUPPORT";return out;
  }
  if(out.coverage<.8||out.occlusion>.05){out.reason="DEPTH_CONTRADICTS_SPHERE";return out;}
  out.center=fit.center;out.valid=true;out.reason="SPHERE_GEOMETRY_CANDIDATE";return out;
}
}
