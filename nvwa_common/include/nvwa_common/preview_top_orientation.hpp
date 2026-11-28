#pragma once
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/top_face.hpp>
#include <nvwa_common/top_orientation.hpp>
namespace nvwa {
struct PreviewTop {
  std::string up="UNKNOWN",reason="NO_COMPLETE_COLOR_FACE";
  double red_angle=-1,blue_angle=-1;
  size_t color_faces=0;
  double red_fraction=0.,blue_fraction=0.;
  size_t tested_faces=0;
};
// Independent preview-only mixed-face fallback. Use the same perspective
// geometry as main, but tolerate realistic orange-red/cyan and missing pixels.
// Require both colors in opposing halves, not just two arbitrary blobs.
inline TopFaceState previewMixedFace(const cv::Mat& bgr,const cv::Mat& mask,
    const std::array<cv::Point2f,4>& uv){
  TopFaceState out;
  if(bgr.empty()||bgr.type()!=CV_8UC3||(!mask.empty()&&
      (mask.type()!=CV_8UC1||mask.size()!=bgr.size())))return out;
  for(const auto& q:uv)if(!std::isfinite(q.x)||!std::isfinite(q.y)||
      q.x<0||q.y<0||q.x>=bgr.cols||q.y>=bgr.rows)return out;
  const std::vector<cv::Point2f> contour(uv.begin(),uv.end());
  if(!cv::isContourConvex(contour)||std::abs(cv::contourArea(contour))<100)return out;
  constexpr int n=64;
  const std::array<cv::Point2f,4> dest{{{0,0},{63,0},{63,63},{0,63}}};
  const auto H=cv::getPerspectiveTransform(uv.data(),dest.data());
  if(!cv::checkRange(H))return out;
  cv::Mat warped,hsv,valid;
  cv::warpPerspective(bgr,warped,H,{n,n},cv::INTER_LINEAR);
  if(mask.empty())valid=cv::Mat(n,n,CV_8UC1,cv::Scalar(255));
  else cv::warpPerspective(mask,valid,H,{n,n},cv::INTER_NEAREST);
  cv::cvtColor(warped,hsv,cv::COLOR_BGR2HSV);
  // Ignore rim, shadow and glare. Mask may encode true as 1 or 255.
  cv::Mat r1,r2,r,b;
  cv::inRange(hsv,cv::Scalar(0,65,50),cv::Scalar(18,255,255),r1);
  cv::inRange(hsv,cv::Scalar(165,65,50),cv::Scalar(179,255,255),r2);
  cv::bitwise_or(r1,r2,r);
  cv::inRange(hsv,cv::Scalar(90,60,45),cv::Scalar(140,255,255),b);
  // Local relaxed blue only on a rectified material face. Require actual
  // blue channel dominance, and still enforce the opposing-half split.
  // Do not lower global material/background thresholds.
  if(!mask.empty())for(int y=6;y<58;++y)for(int x=6;x<58;++x){
    if(!valid.at<uint8_t>(y,x)||b.at<uint8_t>(y,x))continue;
    const auto h=hsv.at<cv::Vec3b>(y,x),v=warped.at<cv::Vec3b>(y,x);
    if(h[0]>=100&&h[0]<=140&&h[1]>=35&&h[2]>=45&&
       int(v[0])-int(v[2])>=12&&int(v[0])-int(v[1])>=8)b.at<uint8_t>(y,x)=255;
  }
  int count=0,nr=0,nb=0;
  int half[4][3]{}; // left,right,top,bottom: valid,red,blue
  for(int y=6;y<58;++y)for(int x=6;x<58;++x){
    if(!valid.at<uint8_t>(y,x))continue;
    const bool red=r.at<uint8_t>(y,x)!=0,blue=b.at<uint8_t>(y,x)!=0;
    ++count;nr+=red;nb+=blue;
    for(int side:{x<32?0:1,y<32?2:3}){
      ++half[side][0];half[side][1]+=red;half[side][2]+=blue;
    }
  }
  if(count<.75*52*52)return out;
  out.red_fraction=double(nr)/count;out.blue_fraction=double(nb)/count;
  if(out.red_fraction<.15||out.blue_fraction<.15||out.red_fraction+out.blue_fraction<.70)return out;
  auto supports=[&](int red,int blue){
    return half[red][0]>=.65*26*52&&half[blue][0]>=.65*26*52&&
      half[red][1]>=.55*half[red][0]&&half[red][2]<=.20*half[red][0]&&
      half[blue][2]>=.55*half[blue][0]&&half[blue][1]<=.20*half[blue][0];
  };
  const bool left=supports(0,1),right=supports(1,0),top=supports(2,3),bottom=supports(3,2);
  if(int(left)+int(right)+int(top)+int(bottom)!=1)return out;
  out.orientation=left?"RED_LEFT":right?"RED_RIGHT":top?"RED_TOP":"RED_BOTTOM";
  out.valid=true;out.confidence=out.red_fraction+out.blue_fraction;return out;
}
// Diagnostic local frame: optical x=right,y=down,z=forward; assumed level
// optical -Y=up. The caller MUST opt into this assumption and split model.
// No TF/map or manipulation authority is implied.
template<class Project>
PreviewTop previewTopOrientation(const MeasuredCuboid& measured,const cv::Mat& bgr,
    Project project,bool level_assumed,bool split_assumed,const cv::Mat& mask=cv::Mat()){
  PreviewTop out;
  if(!level_assumed||!split_assumed){out.reason="ASSUMPTIONS_NOT_ENABLED";return out;}
  if(measured.exceeds_top||measured.longest_m>.24){out.reason="SIZE_CONFLICT";return out;}
  Eigen::Vector3d red=Eigen::Vector3d::Zero();
  Eigen::Matrix3d basis=Eigen::Matrix3d::Identity();
  bool mixed=false;
  for(const auto& f:measured.outlines){
    const bool complete=std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool x){return x;})&&
       std::all_of(f.corner_supported.begin(),f.corner_supported.end(),[](bool x){return x;});
    if(std::count(f.side_supported.begin(),f.side_supported.end(),true)<3||
       std::count(f.corner_supported.begin(),f.corner_supported.end(),true)<2)continue;
    // A partial outline needs a matching mask for independent color support.
    if(!complete&&mask.empty())continue;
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
    ++out.tested_faces;
    const auto main_state=estimateTopFaceBgr(bgr,uv,64);
    const auto fallback=previewMixedFace(bgr,mask,uv);
    auto state=main_state;
    // Always require opposing-half evidence for a mixed direction, including
    // when main sees a split. Pure complete faces may corroborate the axis.
    if(fallback.valid)state=fallback;
    else if(!complete||!main_state.valid||main_state.red_fraction+main_state.blue_fraction<.85||
        (main_state.orientation!="RED_UP"&&main_state.orientation!="BLUE_UP")){
      if(fallback.red_fraction+fallback.blue_fraction>out.red_fraction+out.blue_fraction){
        out.red_fraction=fallback.red_fraction;out.blue_fraction=fallback.blue_fraction;
      }
      continue;
    }
    if(state.red_fraction+state.blue_fraction>out.red_fraction+out.blue_fraction){
      out.red_fraction=state.red_fraction;out.blue_fraction=state.blue_fraction;
    }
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
  if(!mixed){out.reason=out.tested_faces?"MIXED_FACE_REQUIRED":"NO_SUPPORTED_COLOR_FACE";return out;}
  Eigen::Matrix3d level;level<<1,0,0,0,0,1,0,-1,0;
  const Eigen::Matrix3d R=level*basis;
  int red_face=-1;
  const auto faces=cuboidFaces();
  for(int i=0;i<6;++i)if((basis*faces[i].normal).dot(red)>.98)red_face=i;
  if(red_face<0){out.reason="UP_AXIS_UNCERTAIN";return out;}
  if(!upwardFace(R)){
    // Local preview only: the operator's level assumption is approximate.
    // Retain the strict main API unchanged. Report actual angular offset;
    // do not imply a calibrated gravity or manipulation plan.
    const auto up=upwardFace(R,std::cos(15.*3.141592653589793/180.));
    if(!up){out.reason="UP_AXIS_UNCERTAIN";return out;}
    out.up=*up==red_face?"RED_UP":*up==(red_face^1)?"BLUE_UP":"MIXED";
    out.red_angle=std::acos(std::clamp((R*faces[red_face].normal).z(),-1.,1.))*180./3.141592653589793;
    out.blue_angle=180.-out.red_angle;
    out.reason="LOCAL_TILT_CANDIDATE";return out;
  }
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
