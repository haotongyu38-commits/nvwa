#pragma once
#include <opencv2/imgproc.hpp>
#include <opencv2/video/tracking.hpp>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <vector>
#include <array>
namespace b54 {
struct TowerFlowResult {cv::Rect2d box;int inliers=0;double rms=0.;};

struct TowerCameraMotionResult {
  cv::Matx23d affine{1.,0.,0.,0.,1.,0.};
  int features=0,tracked=0,inliers=0;
  double inlier_ratio=0.,rms=0.,dx=0.,dy=0.,scale=1.,angle=0.;
};
inline std::optional<TowerCameraMotionResult> estimateTowerCameraMotion(
    const cv::Mat& from,const cv::Mat& to,
    const std::vector<cv::Rect2d>& excluded={}){
  if(from.empty()||to.empty()||from.type()!=CV_8UC1||to.type()!=CV_8UC1||from.size()!=to.size())return {};
  cv::Mat mask(from.size(),CV_8UC1,cv::Scalar(255));
  mask.row(0).setTo(0);mask.row(from.rows-1).setTo(0);mask.col(0).setTo(0);mask.col(from.cols-1).setTo(0);
  const cv::Rect2d bounds(0,0,from.cols,from.rows);
  for(auto box:excluded){
    if(!std::isfinite(box.x)||!std::isfinite(box.y)||!std::isfinite(box.width)||!std::isfinite(box.height)||box.width<=0.||box.height<=0.)continue;
    const double pad=std::max(12.,.18*std::max(box.width,box.height));
    box=cv::Rect2d(box.x-pad,box.y-pad,box.width+2*pad,box.height+2*pad)&bounds;
    if(box.width>0&&box.height>0){
      const cv::Rect roi(int(std::floor(box.x)),int(std::floor(box.y)),std::max(1,int(std::ceil(box.width))),std::max(1,int(std::ceil(box.height))));
      const cv::Rect clipped=roi&cv::Rect(0,0,from.cols,from.rows);
      if(clipped.area()>0)mask(clipped).setTo(0);
    }
  }
  std::vector<cv::Point2f> p,q,back;std::vector<uchar> a,b;std::vector<float> ea,eb;
  cv::goodFeaturesToTrack(from,p,600,.005,5.,mask,5);
  if(p.size()<50)cv::goodFeaturesToTrack(from,p,900,.003,3.,mask,3);
  if(p.size()<30)return {};
  cv::calcOpticalFlowPyrLK(from,to,p,q,a,ea,{21,21},3);
  cv::calcOpticalFlowPyrLK(to,from,q,back,b,eb,{21,21},3);
  std::vector<cv::Point2f> src,dst;
  for(size_t i=0;i<p.size();++i)if(a[i]&&b[i]&&ea[i]<=40.f&&std::isfinite(q[i].x)&&std::isfinite(q[i].y)&&cv::norm(p[i]-back[i])<=1.5&&q[i].x>=0&&q[i].y>=0&&q[i].x<to.cols&&q[i].y<to.rows){src.push_back(p[i]);dst.push_back(q[i]);}
  if(src.size()<30)return {};
  cv::Mat inliers;
  const cv::Mat A=cv::estimateAffinePartial2D(src,dst,inliers,cv::RANSAC,2.5,300,.995,10);
  if(A.empty()||A.type()!=CV_64F||!cv::checkRange(A)||inliers.total()!=src.size())return {};
  const double scale=std::hypot(A.at<double>(0,0),A.at<double>(1,0));
  const double angle=std::abs(std::atan2(A.at<double>(1,0),A.at<double>(0,0)));
  if(scale<.65||scale>1.50||angle>.50)return {};
  int n=0;double err=0.;double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;std::array<bool,9> grid{};
  for(size_t i=0;i<src.size();++i)if(inliers.ptr<uchar>()[i]){
    const double x=A.at<double>(0,0)*src[i].x+A.at<double>(0,1)*src[i].y+A.at<double>(0,2);
    const double y=A.at<double>(1,0)*src[i].x+A.at<double>(1,1)*src[i].y+A.at<double>(1,2);
    const double dx=x-dst[i].x,dy=y-dst[i].y;err+=dx*dx+dy*dy;++n;
    x0=std::min(x0,double(src[i].x));y0=std::min(y0,double(src[i].y));x1=std::max(x1,double(src[i].x));y1=std::max(y1,double(src[i].y));
    const int gx=std::clamp(int(src[i].x*3./from.cols),0,2),gy=std::clamp(int(src[i].y*3./from.rows),0,2);grid[size_t(gy*3+gx)]=true;
  }
  const int cells=int(std::count(grid.begin(),grid.end(),true));const double rms=n?std::sqrt(err/n):1e9;
  const double dx=A.at<double>(0,2),dy=A.at<double>(1,2);
  if(n<30||double(n)/src.size()<.18||cells<4||x1-x0<.20*from.cols||y1-y0<.15*from.rows||rms>2.5||std::hypot(dx,dy)>.65*std::hypot(from.cols,from.rows))return {};
  TowerCameraMotionResult out;out.affine=cv::Matx23d(A.at<double>(0,0),A.at<double>(0,1),dx,A.at<double>(1,0),A.at<double>(1,1),dy);
  out.features=int(p.size());out.tracked=int(src.size());out.inliers=n;out.inlier_ratio=double(n)/src.size();out.rms=rms;out.dx=dx;out.dy=dy;out.scale=scale;out.angle=angle;return out;
}
inline std::optional<TowerFlowResult> transformTowerBox(const TowerCameraMotionResult& motion,cv::Rect2d box,cv::Size bounds_size){
  const cv::Rect2d bounds(0,0,bounds_size.width,bounds_size.height);box=box&bounds;if(box.width<8||box.height<8)return {};
  double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
  for(double u:{box.x,box.x+box.width})for(double v:{box.y,box.y+box.height}){
    const double x=motion.affine(0,0)*u+motion.affine(0,1)*v+motion.affine(0,2);
    const double y=motion.affine(1,0)*u+motion.affine(1,1)*v+motion.affine(1,2);
    x0=std::min(x0,x);y0=std::min(y0,y);x1=std::max(x1,x);y1=std::max(y1,y);
  }
  const cv::Rect2d result=cv::Rect2d(x0,y0,x1-x0,y1-y0)&bounds;
  if(result.width<8||result.height<8)return {};return TowerFlowResult{result,motion.inliers,motion.rms};
}
struct TowerRgbdMotionResult {
  cv::Matx33d rotation=cv::Matx33d::eye();cv::Vec3d translation{0.,0.,0.};
  int features=0,tracked=0,depth_valid=0,inliers=0;
  double inlier_ratio=0.,rms=0.,rotation_deg=0.,translation_m=0.;
};
inline double towerDepthAt(const cv::Mat& depth,int x,int y){
  if(x<1||y<1||x>=depth.cols-1||y>=depth.rows-1)return 0.;double values[9];int n=0;
  for(int yy=-1;yy<=1;++yy)for(int xx=-1;xx<=1;++xx){
    double z=0.;if(depth.type()==CV_16UC1)z=.001*depth.at<uint16_t>(y+yy,x+xx);else if(depth.type()==CV_32FC1)z=depth.at<float>(y+yy,x+xx);
    if(std::isfinite(z)&&z>.20&&z<5.)values[n++]=z;
  }
  if(n<3)return 0.;std::nth_element(values,values+n/2,values+n);return values[n/2];
}
inline bool towerFitRigid(const std::vector<cv::Point3d>& src,const std::vector<cv::Point3d>& dst,
    const std::vector<size_t>& ids,cv::Matx33d& rotation,cv::Vec3d& translation){
  if(ids.size()<3||src.size()!=dst.size())return false;
  cv::Vec3d ms(0,0,0),md(0,0,0);
  for(size_t i:ids){ms+=cv::Vec3d(src[i].x,src[i].y,src[i].z);md+=cv::Vec3d(dst[i].x,dst[i].y,dst[i].z);}
  ms*=1.0/ids.size();md*=1.0/ids.size();cv::Mat H=cv::Mat::zeros(3,3,CV_64F);
  for(size_t i:ids){const cv::Vec3d x(src[i].x-ms[0],src[i].y-ms[1],src[i].z-ms[2]),y(dst[i].x-md[0],dst[i].y-md[1],dst[i].z-md[2]);
    for(int r=0;r<3;++r)for(int c=0;c<3;++c)H.at<double>(r,c)+=x[r]*y[c];}
  cv::SVD svd(H,cv::SVD::FULL_UV);cv::Mat R=svd.vt.t()*svd.u.t();
  if(cv::determinant(R)<0.){cv::Mat V=svd.vt.t();V.col(2)*=-1.;R=V*svd.u.t();}
  for(int r=0;r<3;++r)for(int c=0;c<3;++c)rotation(r,c)=R.at<double>(r,c);
  translation=md-rotation*ms;return std::isfinite(cv::determinant(R))&&std::abs(cv::determinant(R)-1.)<1e-3;
}
inline std::optional<TowerRgbdMotionResult> estimateTowerRgbdMotion(
    const cv::Mat& from_gray,const cv::Mat& to_gray,const cv::Mat& from_depth,const cv::Mat& to_depth,
    const cv::Mat& camera_matrix,const cv::Mat& distortion,const std::vector<cv::Rect2d>& excluded={}){
  if(from_gray.empty()||to_gray.empty()||from_gray.type()!=CV_8UC1||to_gray.type()!=CV_8UC1||from_gray.size()!=to_gray.size()||
     from_depth.empty()||to_depth.empty()||from_depth.size()!=from_gray.size()||to_depth.size()!=to_gray.size()||
     (from_depth.type()!=CV_16UC1&&from_depth.type()!=CV_32FC1)||from_depth.type()!=to_depth.type()||
     camera_matrix.rows!=3||camera_matrix.cols!=3)return {};
  cv::Mat K;camera_matrix.convertTo(K,CV_64F);if(!cv::checkRange(K)||K.at<double>(0,0)<=1.||K.at<double>(1,1)<=1.)return {};
  cv::Mat D;if(!distortion.empty())distortion.convertTo(D,CV_64F);
  cv::Mat mask(from_gray.size(),CV_8UC1,cv::Scalar(255));mask.row(0).setTo(0);mask.row(from_gray.rows-1).setTo(0);mask.col(0).setTo(0);mask.col(from_gray.cols-1).setTo(0);
  const cv::Rect2d bounds(0,0,from_gray.cols,from_gray.rows);
  for(auto box:excluded){
    if(!std::isfinite(box.x)||!std::isfinite(box.y)||!std::isfinite(box.width)||!std::isfinite(box.height)||box.width<=0.||box.height<=0.)continue;
    const double pad=std::max(18.,.18*std::max(box.width,box.height));box=cv::Rect2d(box.x-pad,box.y-pad,box.width+2*pad,box.height+2*pad)&bounds;
    if(box.width>0&&box.height>0){const cv::Rect roi(int(std::floor(box.x)),int(std::floor(box.y)),std::max(1,int(std::ceil(box.width))),std::max(1,int(std::ceil(box.height))));
      const cv::Rect clipped=roi&cv::Rect(0,0,from_gray.cols,from_gray.rows);if(clipped.area()>0)mask(clipped).setTo(0);}
  }
  std::vector<cv::Point2f> p,q,back;std::vector<uchar> a,b;std::vector<float> ea,eb;
  cv::goodFeaturesToTrack(from_gray,p,600,.005,5.,mask,5);if(p.size()<50)cv::goodFeaturesToTrack(from_gray,p,900,.003,3.,mask,3);if(p.size()<40)return {};
  cv::calcOpticalFlowPyrLK(from_gray,to_gray,p,q,a,ea,{21,21},3);cv::calcOpticalFlowPyrLK(to_gray,from_gray,q,back,b,eb,{21,21},3);
  std::vector<cv::Point2f> pp,qq;
  for(size_t i=0;i<p.size();++i)if(a[i]&&b[i]&&ea[i]<=40.f&&std::isfinite(q[i].x)&&std::isfinite(q[i].y)&&cv::norm(p[i]-back[i])<=1.5&&q[i].x>=1&&q[i].y>=1&&q[i].x<to_gray.cols-1&&q[i].y<to_gray.rows-1){pp.push_back(p[i]);qq.push_back(q[i]);}
  if(pp.size()<40)return {};
  std::vector<cv::Point2f> n0,n1;cv::undistortPoints(pp,n0,K,D);cv::undistortPoints(qq,n1,K,D);
  std::vector<cv::Point3d> src,dst;std::vector<cv::Point2f> source_pixels;
  for(size_t i=0;i<pp.size();++i){
    const double z0=towerDepthAt(from_depth,int(std::lround(pp[i].x)),int(std::lround(pp[i].y))),z1=towerDepthAt(to_depth,int(std::lround(qq[i].x)),int(std::lround(qq[i].y)));
    if(!(z0>.20&&z0<5.&&z1>.20&&z1<5.))continue;
    src.emplace_back(n0[i].x*z0,n0[i].y*z0,z0);dst.emplace_back(n1[i].x*z1,n1[i].y*z1,z1);source_pixels.push_back(pp[i]);
  }
  if(src.size()<40)return {};
  cv::Mat src_mat(int(src.size()),3,CV_32F),dst_mat(int(dst.size()),3,CV_32F);
  for(size_t i=0;i<src.size();++i){src_mat.at<float>(int(i),0)=float(src[i].x);src_mat.at<float>(int(i),1)=float(src[i].y);src_mat.at<float>(int(i),2)=float(src[i].z);
    dst_mat.at<float>(int(i),0)=float(dst[i].x);dst_mat.at<float>(int(i),1)=float(dst[i].y);dst_mat.at<float>(int(i),2)=float(dst[i].z);}
  cv::Mat affine,inliers;if(!cv::estimateAffine3D(src_mat,dst_mat,affine,inliers,.035,.99)||affine.empty()||inliers.total()!=src.size())return {};
  std::vector<size_t> ids;for(size_t i=0;i<src.size();++i)if(inliers.ptr<uchar>()[i])ids.push_back(i);
  cv::Matx33d R;cv::Vec3d t;if(ids.size()<30||!towerFitRigid(src,dst,ids,R,t))return {};
  std::vector<size_t> final_ids;
  for(size_t i=0;i<src.size();++i){const cv::Vec3d pred=R*cv::Vec3d(src[i].x,src[i].y,src[i].z)+t,actual(dst[i].x,dst[i].y,dst[i].z);if(cv::norm(pred-actual)<=.035)final_ids.push_back(i);}
  if(final_ids.size()<30||double(final_ids.size())/src.size()<.25||!towerFitRigid(src,dst,final_ids,R,t))return {};
  double err=0.;for(size_t i:final_ids){const cv::Vec3d pred=R*cv::Vec3d(src[i].x,src[i].y,src[i].z)+t,actual(dst[i].x,dst[i].y,dst[i].z);const double e=cv::norm(pred-actual);err+=e*e;}
  const double rms=std::sqrt(err/final_ids.size()),angle=std::acos(std::clamp((R(0,0)+R(1,1)+R(2,2)-1.)*.5,-1.,1.));
  double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;std::array<bool,9> grid{};
  for(size_t i:final_ids){const auto& q=source_pixels[i];x0=std::min(x0,double(q.x));y0=std::min(y0,double(q.y));x1=std::max(x1,double(q.x));y1=std::max(y1,double(q.y));
    const int gx=std::clamp(int(q.x*3./from_gray.cols),0,2),gy=std::clamp(int(q.y*3./from_gray.rows),0,2);grid[size_t(gy*3+gx)]=true;}
  const int cells=int(std::count(grid.begin(),grid.end(),true));
  if(!std::isfinite(rms)||rms>.035||angle>.50||cv::norm(t)>.25||cells<4||x1-x0<.20*from_gray.cols||y1-y0<.15*from_gray.rows)return {};
  TowerRgbdMotionResult out;out.rotation=R;out.translation=t;out.features=int(p.size());out.tracked=int(pp.size());out.depth_valid=int(src.size());out.inliers=int(final_ids.size());
  out.inlier_ratio=double(final_ids.size())/src.size();out.rms=rms;out.rotation_deg=angle*180./CV_PI;out.translation_m=cv::norm(t);return out;
}
// Only clean, same-camera images. Never recursively propagate a predicted box.
inline std::optional<TowerFlowResult> followTowerBox(const cv::Mat& from,const cv::Mat& to,cv::Rect2d box){
  if(from.empty()||from.type()!=CV_8UC1||to.type()!=CV_8UC1||from.size()!=to.size()||
     !std::isfinite(box.x)||!std::isfinite(box.y)||!std::isfinite(box.width)||!std::isfinite(box.height))return {};
  const cv::Rect2d bounds(0,0,from.cols,from.rows);
  box=box&bounds;if(box.width<18||box.height<20)return {};
  const int x=int(std::ceil(box.x)),y=int(std::ceil(box.y));
  const cv::Rect roi(x,y,int(std::floor(box.x+box.width))-x,int(std::floor(box.y+box.height))-y);
  if(roi.width<18||roi.height<20)return {};
  cv::Mat mask=cv::Mat::zeros(from.size(),CV_8UC1);mask(roi).setTo(255);
  std::vector<cv::Point2f> p,q,back;std::vector<uchar> a,b;std::vector<float> ea,eb;
  cv::goodFeaturesToTrack(from,p,96,.01,4.,mask,3);
  if(p.size()<8)return {};
  cv::calcOpticalFlowPyrLK(from,to,p,q,a,ea,{21,21},3);
  cv::calcOpticalFlowPyrLK(to,from,q,back,b,eb,{21,21},3);
  std::vector<cv::Point2f> src,dst;
  for(size_t i=0;i<p.size();++i)if(a[i]&&b[i]&&ea[i]<=25.&&
    std::isfinite(q[i].x)&&std::isfinite(q[i].y)&&cv::norm(p[i]-back[i])<=1.25&&
    q[i].x>=0&&q[i].y>=0&&q[i].x<to.cols&&q[i].y<to.rows){
      src.push_back(p[i]);dst.push_back(q[i]);
    }
  if(src.size()<8)return {};
  cv::Mat inliers;
  const cv::Mat A=cv::estimateAffinePartial2D(src,dst,inliers,cv::RANSAC,2.,100,.99,10);
  if(A.empty()||A.type()!=CV_64F||!cv::checkRange(A)||inliers.total()!=src.size())return {};
  const double scale=std::hypot(A.at<double>(0,0),A.at<double>(1,0));
  const double angle=std::abs(std::atan2(A.at<double>(1,0),A.at<double>(0,0)));
  if(scale<.72||scale>1.38||angle>.35)return {};
  auto transform=[&](cv::Point2d p){return cv::Point2d(
    A.at<double>(0,0)*p.x+A.at<double>(0,1)*p.y+A.at<double>(0,2),
    A.at<double>(1,0)*p.x+A.at<double>(1,1)*p.y+A.at<double>(1,2));};
  int n=0;double err=0.;std::vector<cv::Point2f> spread;
  for(size_t i=0;i<src.size();++i)if(inliers.ptr<uchar>()[i]){
    const cv::Point2d d=transform(src[i])-cv::Point2d(dst[i]);err+=d.dot(d);++n;spread.push_back(src[i]);
  }
  if(n<8||n<.70*src.size())return {};
  const auto support=cv::boundingRect(spread);
  if(support.width<.30*box.width||support.height<.30*box.height)return {};
  const double rms=std::sqrt(err/n);if(rms>2.0)return {};
  const auto center=transform({box.x+box.width*.5,box.y+box.height*.5});
  if(cv::norm(center-cv::Point2d(box.x+box.width*.5,box.y+box.height*.5))>.80*std::max(box.width,box.height))return {};
  double x0=1e9,y0=1e9,x1=-1e9,y1=-1e9;
  for(double u:{box.x,box.x+box.width})for(double v:{box.y,box.y+box.height}){
    auto z=transform({u,v});x0=std::min(x0,z.x);y0=std::min(y0,z.y);x1=std::max(x1,z.x);y1=std::max(y1,z.y);
  }
  const cv::Rect2d result=cv::Rect2d(x0,y0,x1-x0,y1-y0)&bounds;
  if(result.width<18||result.height<20)return {};
  return TowerFlowResult{result,n,rms};
}
}
