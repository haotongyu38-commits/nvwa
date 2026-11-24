#pragma once
#include <nvwa_geometry/pose_fusion.hpp>
#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>
namespace nvwa::inference {
// 内参模型属于几何层：这里转发一层，避免两套 CameraIntrinsics 定义漂移。
using nvwa::geometry::CameraIntrinsics;
struct DepthFrame {
  size_t width=0,height=0;
  std::vector<float> meters; // aligned-to-RGB depth in meters, row-major.
  bool valid() const {return width>0&&height>0&&meters.size()==width*height;}
};
struct PixelRoi {int x=0,y=0,width=0,height=0;};
struct RoiCloud {
  std::vector<Eigen::Vector3d> points_camera;
  std::vector<Eigen::Vector2d> source_pixels;
  float foreground_depth_m=std::numeric_limits<float>::quiet_NaN();
  size_t considered=0,accepted=0;
  double fraction_accepted=0;
};
inline Eigen::Vector3d backprojectDepth(float u,float v,float depth_m,
                                         const CameraIntrinsics& K) {
  if(!K.valid() || !(depth_m>0)) throw std::invalid_argument("camera/depth");
  return {(u-K.cx)*depth_m/K.fx,(v-K.cy)*depth_m/K.fy,depth_m};
}
inline RoiCloud extractForegroundRoi(
    const DepthFrame& frame,const CameraIntrinsics& K,PixelRoi bbox,
    float min_depth_m=0.1f,float max_depth_m=4.0f,
    float near_quantile=0.25f,float tolerance_m=0.08f,int stride=2) {
  if(!frame.valid()||!K.valid()||bbox.width<=0||bbox.height<=0||
     min_depth_m<=0||max_depth_m<=min_depth_m||stride<1||
     !(near_quantile>0&&near_quantile<1)||tolerance_m<=0)
     throw std::invalid_argument("invalid RGB-D inputs");
  const int x0=std::max(0,bbox.x),y0=std::max(0,bbox.y);
  const int x1=std::min(int(frame.width),bbox.x+bbox.width);
  const int y1=std::min(int(frame.height),bbox.y+bbox.height);
  RoiCloud output;
  std::vector<float> valid;
  for(int y=y0;y<y1;y+=stride)for(int x=x0;x<x1;x+=stride) {
    ++output.considered;
    float d=frame.meters[size_t(y)*frame.width+size_t(x)];
    if(std::isfinite(d)&&d>=min_depth_m&&d<=max_depth_m)valid.push_back(d);
  }
  if(valid.size()<10)return output;
  const size_t nth=std::min(valid.size()-1,size_t(valid.size()*near_quantile));
  std::nth_element(valid.begin(),valid.begin()+nth,valid.end());
  float target=valid[nth];
  output.foreground_depth_m=target;
  output.points_camera.reserve(valid.size());
  output.source_pixels.reserve(valid.size());
  for(int y=y0;y<y1;y+=stride)for(int x=x0;x<x1;x+=stride){
    float d=frame.meters[size_t(y)*frame.width+size_t(x)];
    if(!std::isfinite(d)||d<min_depth_m||d>max_depth_m||std::abs(d-target)>tolerance_m)
      continue;
    output.points_camera.push_back(backprojectDepth(float(x),float(y),d,K));
    output.source_pixels.emplace_back(x,y);
  }
  output.accepted=output.points_camera.size();
  output.fraction_accepted=double(output.accepted)/std::max<size_t>(1,output.considered);
  return output;
}
} // namespace nvwa::inference::inference
