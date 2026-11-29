#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/yolo_pose_decode.hpp>
#include <opencv2/core.hpp>
#include <limits>
namespace nvwa {
struct OrderedCornerAlignment {
 std::array<int,8> index{};double rms=0.,margin=0.;int count=0;
};
// Match the whole ordered keypoint set against only the 24 proper cube
// rotations. No independent swapping, mirror transform, or color-axis edit.
inline std::optional<OrderedCornerAlignment> alignOrderedCorners(
 const std::array<cv::Point2d,8>& projected,const PoseBox& pose,double gate){
 const auto canonical=cuboidCorners(2.);
 std::array<Eigen::Vector3d,8> v;
 for(int i=0;i<8;++i)v[i]=canonical[i]-Eigen::Vector3d(0,0,1);
 int n=0;for(const auto& k:pose.keypoints)if(k.confidence>=.5&&std::isfinite(k.x)&&std::isfinite(k.y))++n;
 if(n<4||!(gate>0))return std::nullopt;
 double best=std::numeric_limits<double>::infinity(),second=best;OrderedCornerAlignment result;
 const int perm[6][3]={{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
 for(const auto& p:perm)for(int a:{-1,1})for(int b:{-1,1})for(int c:{-1,1}){
  Eigen::Matrix3d R=Eigen::Matrix3d::Zero();R(p[0],0)=a;R(p[1],1)=b;R(p[2],2)=c;
  if(R.determinant()<0.)continue;
  std::array<int,8> map{};double sum=0.,weight=0.;bool ok=true;
  for(int i=0;i<8;++i){
   const Eigen::Vector3d q=R*v[i];int j=0;while(j<8&&(v[j]-q).norm()>.01)++j;
   if(j==8){ok=false;break;}map[i]=j;
   const auto& k=pose.keypoints[i];if(k.confidence<.5||!std::isfinite(k.confidence)||!std::isfinite(k.x)||!std::isfinite(k.y))continue;
   const double e=cv::norm(projected[j]-cv::Point2d(k.x,k.y));
   if(!std::isfinite(e)){ok=false;break;}
   sum+=k.confidence*e*e;weight+=k.confidence;
  }
  if(!ok||weight<=0.)continue;
  const double rms=std::sqrt(sum/weight);
  if(rms<best){second=best;best=rms;result.index=map;}else second=std::min(second,rms);
 }
 if(!std::isfinite(best)||best>gate||second-best<std::max(2.,.15*gate))return std::nullopt;
 result.rms=best;result.margin=second-best;result.count=n;return result;
}
}
