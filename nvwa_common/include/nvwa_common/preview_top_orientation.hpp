#pragma once
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/top_face.hpp>
#include <nvwa_common/top_orientation.hpp>
namespace nvwa {
struct PreviewTop {
  std::string up="UNKNOWN",reason="NO_COMPLETE_COLOR_FACE";
  double red_angle=-1,blue_angle=-1;
  size_t color_faces=0;
};
// Diagnostic local frame: optical x=right,y=down,z=forward; assumed level
// optical -Y=up. The caller MUST opt into this assumption and split model.
// No TF/map or manipulation authority is implied.
template<class Project>
PreviewTop previewTopOrientation(const MeasuredCuboid& measured,const cv::Mat& bgr,
    Project project,bool level_assumed,bool split_assumed){
  PreviewTop out;
  if(!level_assumed||!split_assumed){out.reason="ASSUMPTIONS_NOT_ENABLED";return out;}
  if(measured.exceeds_top||measured.longest_m>.24){out.reason="SIZE_CONFLICT";return out;}
  Eigen::Vector3d red=Eigen::Vector3d::Zero();
  Eigen::Matrix3d basis=Eigen::Matrix3d::Identity();
  bool mixed=false;
  for(const auto& f:measured.outlines){
    if(!std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool x){return x;})||
       !std::all_of(f.corner_supported.begin(),f.corner_supported.end(),[](bool x){return x;}))continue;
    const Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
    // Complete-ish 200 mm face candidate; not proof of size.
    if(a.norm()<.14||a.norm()>.235||b.norm()<.14||b.norm()>.235)continue;
    std::array<cv::Point2f,4> uv;
    bool good=true;
    for(size_t i=0;i<4;++i){
      auto q=project(f.corners[i]);
      if(!q||q->x<3||q->y<3||q->x>=bgr.cols-3||q->y>=bgr.rows-3){good=false;break;}
      uv[i]=cv::Point2f(float(q->x),float(q->y));
    }
    if(!good)continue;
    const auto state=estimateTopFaceBgr(bgr,uv,64);
    if(!state.valid||state.red_fraction+state.blue_fraction<.85)continue;
    Eigen::Vector3d x=a.normalized(),z=x.cross(b).normalized(),y=z.cross(x).normalized();
    const Eigen::Vector3d center=(f.corners[0]+f.corners[1]+f.corners[2]+f.corners[3])/4.;
    if(!z.allFinite()||center.norm()<.1||std::abs(z.dot(center.normalized()))<.25)continue;
    const Eigen::Vector3d outward=z.dot(center)<0?z:Eigen::Vector3d(-z);
    Eigen::Vector3d axis=Eigen::Vector3d::Zero();
    bool is_mixed=false;
    if(state.orientation=="RED_UP")axis=outward;
    else if(state.orientation=="BLUE_UP")axis=-outward;
    else if(state.red_fraction>=.15&&state.blue_fraction>=.15){
      if(state.orientation=="RED_RIGHT")axis=x;
      else if(state.orientation=="RED_LEFT")axis=-x;
      else if(state.orientation=="RED_BOTTOM")axis=y;
      else if(state.orientation=="RED_TOP")axis=-y;
      is_mixed=axis.norm()>.9;
    }
    if(axis.norm()<.9)continue;
    if(out.color_faces&&red.dot(axis)<.95){out.reason="COLOR_AXIS_CONFLICT";return out;}
    if(!out.color_faces){red=axis;basis.col(0)=x;basis.col(1)=y;basis.col(2)=z;}
    ++out.color_faces;mixed=mixed||is_mixed;
  }
  // Pure single faces could be a cropped 350 mm base. Require mixed evidence.
  if(!mixed){out.reason="MIXED_FACE_REQUIRED";return out;}
  Eigen::Matrix3d level;level<<1,0,0,0,0,1,0,-1,0;
  const Eigen::Matrix3d R=level*basis;
  int red_face=-1;
  const auto faces=cuboidFaces();
  for(int i=0;i<6;++i)if((basis*faces[i].normal).dot(red)>.98)red_face=i;
  if(red_face<0||!upwardFace(R)){out.reason="UP_AXIS_UNCERTAIN";return out;}
  const std::vector<int> hypotheses{red_face};
  const auto color=inferredUpColor(R,hypotheses);
  const auto rp=planTopFlip(R,hypotheses,FaceColor::Red),bp=planTopFlip(R,hypotheses,FaceColor::Blue);
  if(rp.empty()||bp.empty()||color==FaceColor::Unknown){out.reason="FLIP_UNCERTAIN";return out;}
  out.up=color==FaceColor::Red?"RED_UP":color==FaceColor::Blue?"BLUE_UP":"MIXED";
  // Main algorithm may yield a 0–5 deg adjustment or ~90/180 deg.
  out.red_angle=rp.front().angle_rad*180./3.141592653589793;
  out.blue_angle=bp.front().angle_rad*180./3.141592653589793;
  out.reason="LOCAL_COLOR_GEOMETRY_CANDIDATE";return out;
}
} // namespace nvwa
