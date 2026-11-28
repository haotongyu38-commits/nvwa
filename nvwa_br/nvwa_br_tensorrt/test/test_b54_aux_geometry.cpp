#include "b54_aux_geometry.hpp"
#include <cassert>
#include <iostream>
#include <cstring>
#include <cmath>
int main(){
 using namespace b54aux;
 Info info;info.width=640;info.height=480;info.header.frame_id="camera";
 info.k={600,0,319.5,0,600,239.5,0,0,1};info.d={0.,0.,0.,0.,0.};info.distortion_model="plumb_bob";
 Image depth;depth.width=640;depth.height=480;depth.header.frame_id="camera";depth.encoding="32FC1";depth.step=640*4;
 depth.data.resize(size_t(depth.step)*depth.height);
 cv::Vec3d truth(.04,-.03,.8);constexpr double radius=.105;
 for(unsigned y=0;y<depth.height;++y)for(unsigned x=0;x<depth.width;++x){
  cv::Vec3d ray((x-info.k[2])/info.k[0],(y-info.k[5])/info.k[4],1.);
  double aa=ray.dot(ray),bb=ray.dot(truth),cc=truth.dot(truth)-radius*radius,disc=bb*bb-aa*cc;
  float z=disc>=0?float((bb-std::sqrt(disc))/aa):0.f;
  std::memcpy(depth.data.data()+size_t(y)*depth.step+x*4,&z,4);
 }
 double z=truth[2],den=z*z-radius*radius;
 double cx=info.k[0]*truth[0]*z/den+info.k[2],cy=info.k[4]*truth[1]*z/den+info.k[5];
 double hx=info.k[0]*radius*std::sqrt(truth[0]*truth[0]+den)/den;
 double hy=info.k[4]*radius*std::sqrt(truth[1]*truth[1]+den)/den;
 cv::Rect2f bbox(cx-hx,cy-hy,2*hx,2*hy);
 auto s=stoneFit(depth,info,bbox,radius);
 assert(s.valid&&cv::norm(s.xyz-truth)<.005);
 auto approx=stoneAngularEstimate(info,bbox,radius);
 assert(approx.valid&&cv::norm(approx.xyz-truth)<.015);
 // Synthetic RGB silhouette from the same rendered tangent geometry.
 Image rgb;rgb.width=depth.width;rgb.height=depth.height;rgb.encoding="bgr8";rgb.step=rgb.width*3;
 rgb.data.resize(size_t(rgb.step)*rgb.height,15);
 for(unsigned y=0;y<depth.height;++y)for(unsigned x=0;x<depth.width;++x){
  float z=0;std::memcpy(&z,depth.data.data()+size_t(y)*depth.step+x*4,4);
  if(z>0)for(int k=0;k<3;++k)rgb.data[size_t(y)*rgb.step+x*3+k]=220;
 }
 auto contour=stoneSilhouetteEstimate(rgb,info,bbox,radius,approx);
 assert(contour.valid&&cv::norm(contour.xyz-truth)<.03);
 std::fill(rgb.data.begin(),rgb.data.end(),15);
 assert(!stoneSilhouetteEstimate(rgb,info,bbox,radius,approx).valid);

 for(unsigned y=0;y<depth.height;++y)for(unsigned x=0;x<depth.width/2;++x){
  float zero=0;std::memcpy(depth.data.data()+size_t(y)*depth.step+x*4,&zero,4);
 }
 assert(!stoneFit(depth,info,bbox,radius).valid);
 for(auto size:{"small","big"}){
  auto model=logoPoints(size);std::vector<cv::Point2f> uv;
  cv::Vec3d rvec(3.04,.12,.10),tvec(.03,-.02,.65);
  cv::projectPoints(model,rvec,tvec,K(info),D(info),uv);
  std::vector<meic_vision_servo::Point2> points;
  for(auto p:uv)points.push_back({p.x,p.y});
  cv::Point2d center;assert(logoPixelCenter(points,info,model,center));
  std::vector<cv::Point3f> origin{{0,0,0}};std::vector<cv::Point2f> projected;
  cv::projectPoints(origin,rvec,tvec,K(info),D(info),projected);
  assert(cv::norm(center-cv::Point2d(projected.front()))<.1);
  auto fit=logoPnP(points,info,model);
  assert(fit.valid&&cv::norm(fit.xyz-tvec)<.015);
  points.resize(3);assert(!logoPixelCenter(points,info,model,center));assert(!logoPnP(points,info,model).valid);assert(!logoPartialPnP(points,info,model).valid);
 }
 Kalman3 filter;cv::Vec3d p(0,0,.8);
 assert(cv::norm(filter.update(p,1000000000LL,"camera",.02)-p)<1e-8);
 cv::Vec3d moved(0,0,.82);
 auto f=filter.update(moved,1200000000LL,"camera",.02);
 assert(f[2]>.8&&f[2]<=.82);
 filter.reset();assert(cv::norm(filter.update(moved,1400000000LL,"camera",.02)-moved)<1e-8);
 std::cout<<"PASS stone projection/depth/occlusion, both original logo point tables, Kalman reset\n";
}
