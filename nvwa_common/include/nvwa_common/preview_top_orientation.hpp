#pragma once
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/top_face.hpp>
#include <nvwa_common/top_orientation.hpp>
#include <nvwa_common/physical_preview_rules.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/preview_color_evidence.hpp>
namespace nvwa {
struct PreviewTop {
  std::string up="UNKNOWN",reason="NO_COMPLETE_COLOR_FACE";
  double red_angle=-1,blue_angle=-1;
  Eigen::Vector3d red_axis_optical=Eigen::Vector3d::Zero(); // signed toward pure red face; valid only on accepted orientation
  size_t color_faces=0;
  double red_fraction=0.,blue_fraction=0.;
  size_t tested_faces=0,grazing_faces=0,soft_pending_faces=0;
  double split_score=0.,split_margin=0.,axis_vote_margin=0.;
  std::string split_candidates,face_diagnostics;
  bool mixed_material=false; // identity evidence independent of gravity/direction
  bool local_horizontal_candidate=false;
  std::string local_direct_color="UNKNOWN"; // not map-verified DIRECT_TOP_FACE
};
// Independent preview-only mixed-face fallback. Use the same perspective
// geometry as main, but tolerate realistic orange-red/cyan and missing pixels.
// Require both colors in opposing halves, not just two arbitrary blobs.
inline TopFaceState previewMixedFace(const cv::Mat& bgr,const cv::Mat& mask,
    const std::array<cv::Point2f,4>& uv,double* score=nullptr,double* margin=nullptr,std::string* candidates=nullptr){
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
  int count=0,nr=0,nb=0;
  int half[4][3]{}; // left,right,top,bottom: valid,red,blue
  PreviewSplitBands horizontal{},vertical{};
  for(int y=6;y<58;++y)for(int x=6;x<58;++x){
    if(!valid.at<uint8_t>(y,x))continue;
    const auto h=hsv.at<cv::Vec3b>(y,x),v=warped.at<cv::Vec3b>(y,x);
    const int color=previewPhysicalColor(h[0],h[1],h[2],v[0],v[1],v[2],!mask.empty());
    const bool red=color==0,blue=color==1;
    ++count;nr+=red;nb+=blue;
    for(int side:{x<32?0:1,y<32?2:3}){
      ++half[side][0];half[side][1]+=red;half[side][2]+=blue;
    }
    horizontal[(y-6)/13][x<32?0:1].add(color);
    vertical[(x-6)/13][y<32?0:1].add(color);
  }
  if(count<.60*52*52)return out;
  out.red_fraction=double(nr)/count;out.blue_fraction=double(nb)/count;
  if(out.red_fraction<.15||out.blue_fraction<.15||out.red_fraction+out.blue_fraction<.55)return out;
  const bool strict_coverage=count>=.75*52*52&&out.red_fraction+out.blue_fraction>=.70;
  auto supports=[&](int red,int blue){
    return half[red][0]>=.65*26*52&&half[blue][0]>=.65*26*52&&
      half[red][1]>=.55*half[red][0]&&half[red][2]<=.20*half[red][0]&&
      half[blue][2]>=.55*half[blue][0]&&half[blue][1]<=.20*half[blue][0];
  };
  const bool left=supports(0,1)&&previewSplitCoherent(horizontal,0),
    right=supports(1,0)&&previewSplitCoherent(horizontal,1),
    top=supports(2,3)&&previewSplitCoherent(vertical,0),
    bottom=supports(3,2)&&previewSplitCoherent(vertical,1);
  // Rank four physical directions on the rectified square. Unknown pixels
  // are not opposite-color votes. Spatial support is mandatory on both sides.
  std::array<double,4> scores{};int order[4]={0,1,2,3};
  for(int h=0;h<4;++h){
    const auto& bands=h<2?horizontal:vertical;const int r=h%2;
    double sum=0.;int supported=0;
    for(const auto& band:bands){
      const auto& a=band[r];const auto& b=band[1-r];
      const int ka=a.red+a.blue,kb=b.red+b.blue;
      if(ka<100||kb<100||ka<.40*a.total||kb<.40*b.total)continue;
      const double pa=double(a.red)/ka,pb=double(b.blue)/kb;
      sum+=.5*(pa+pb);supported+=pa>=.75&&pb>=.75;
    }
    if(supported>=3)scores[h]=sum/4.;
  }
  std::sort(order,order+4,[&](int a,int b){return scores[a]>scores[b];});
  if(score)*score=scores[order[0]];if(margin)*margin=scores[order[0]]-scores[order[1]];
  const char* names[]={"RED_LEFT","RED_RIGHT","RED_TOP","RED_BOTTOM"};
  if(candidates&&scores[order[0]]>0.)*candidates=std::string(names[order[0]])+":"+std::to_string(scores[order[0]])+","+names[order[1]]+":"+std::to_string(scores[order[1]]);
  const int strict=strict_coverage?int(left)+int(right)+int(top)+int(bottom):0;
  if(strict==1)out.orientation=left?"RED_LEFT":right?"RED_RIGHT":top?"RED_TOP":"RED_BOTTOM";
  else {
    if(strict>1||scores[order[0]]<.70||scores[order[0]]-scores[order[1]]<.20||
       out.red_fraction<.20||out.blue_fraction<.20)return out;
    out.orientation=names[order[0]];
  }
  out.valid=true;out.confidence=out.red_fraction+out.blue_fraction;return out;
}
// Diagnostic local frame: optical x=right,y=down,z=forward; assumed level
// optical -Y=up. The caller MUST opt into this assumption and split model.
// No TF/map or manipulation authority is implied.
template<class Project>
PreviewTop previewTopOrientation(const MeasuredCuboid& measured,const cv::Mat& bgr,
    Project project,bool level_assumed,bool split_assumed,const cv::Mat& mask=cv::Mat(),
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0)){
  PreviewTop out;
  if(!split_assumed){out.reason="ASSUMPTIONS_NOT_ENABLED";return out;}
  if(measured.exceeds_top||measured.longest_m>.24){out.reason="SIZE_CONFLICT";return out;}
  Eigen::Vector3d red=Eigen::Vector3d::Zero();
  bool mixed=false;
  struct AxisVote{Eigen::Vector3d axis;double weight;};std::vector<AxisVote> votes;
  int direct=-1; // 0 red, 1 mixed, 2 blue; -2 conflicting visible top faces
  for(const auto& f:measured.outlines){
    const bool complete=std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool x){return x;})&&
       std::all_of(f.corner_supported.begin(),f.corner_supported.end(),[](bool x){return x;});
    if(std::count(f.side_supported.begin(),f.side_supported.end(),true)<3||
       std::count(f.corner_supported.begin(),f.corner_supported.end(),true)<2)continue;
    // A partial outline needs a matching mask for independent color support.
    if(!complete&&mask.empty())continue;
    const Eigen::Vector3d a=f.corners[1]-f.corners[0],b=f.corners[3]-f.corners[0];
    // Complete-ish 200 mm face candidate; not proof of size.
    if(!nearSize(a.norm(),v3_material::top_edge)||!nearSize(b.norm(),v3_material::top_edge))continue;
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
    double score=0.,margin=0.;std::string ranked;
    const auto fallback=previewMixedFace(bgr,mask,uv,&score,&margin,&ranked);
    if(score>out.split_score){out.split_score=score;out.split_margin=margin;out.split_candidates=ranked;}
    const Eigen::Vector3d fn=a.cross(b).normalized(),fc=(f.corners[0]+f.corners[1]+f.corners[2]+f.corners[3])*.25;
    const double visibility=fn.allFinite()&&fc.norm()>.1?std::abs(fn.dot(fc.normalized())):0.;
    if(!out.face_diagnostics.empty())out.face_diagnostics+=";";
    out.face_diagnostics+=std::to_string(out.tested_faces)+":vis="+std::to_string(visibility)+",r="+std::to_string(fallback.red_fraction)+",b="+std::to_string(fallback.blue_fraction)+",score="+std::to_string(score)+",margin="+std::to_string(margin)+",dir="+(fallback.valid?fallback.orientation:"PENDING")+",main="+main_state.orientation+(visibility<.25?",GRAZING":"");
    if(!fallback.valid&&score>0.)++out.soft_pending_faces;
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
    if(!z.allFinite()||!center.allFinite()||center.norm()<.1)continue;
    const double incidence=z.dot(center.normalized());
    const Eigen::Vector3d outward=incidence<0?z:Eigen::Vector3d(-z);
    // Low-elevation cameras can see a genuine horizontal top at grazing
    // incidence. Only a complete, masked, upward-facing patch can bypass
    // the old side-face incidence gate. Both color estimators already
    // require a convex projection with area >=100 pixels squared.
    const bool valid_mask=!mask.empty()&&mask.type()==CV_8UC1&&mask.size()==bgr.size();
    const bool grazing_top=level_assumed&&complete&&valid_mask&&
      outward.dot(up)>=std::cos(5.*3.141592653589793/180.)&&std::abs(incidence)>1e-6;
    if(std::abs(incidence)<.25&&!grazing_top){++out.grazing_faces;continue;}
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
    // An actual upward-facing, complete near-200 mm face supplies separate
    // local evidence. Require the instance mask to cover the rectified face
    // interior, so a neighboring surface cannot supply its color.
    if(level_assumed&&complete&&outward.dot(up)>=std::cos(5.*3.141592653589793/180.)&&valid_mask){
      const std::array<cv::Point2f,4> dest{{{0,0},{63,0},{63,63},{0,63}}};
      cv::Mat warped;
      cv::warpPerspective(mask,warped,cv::getPerspectiveTransform(uv.data(),dest.data()),{64,64},cv::INTER_NEAREST);
      if(cv::countNonZero(warped(cv::Rect(6,6,52,52)))>=.90*52*52){
        const int face_color=is_mixed?1:state.orientation=="RED_UP"&&state.red_fraction>=.85&&state.blue_fraction<=.05?0:
          state.orientation=="BLUE_UP"&&state.blue_fraction>=.85&&state.red_fraction<=.05?2:-1;
        if(face_color>=0){if(direct==-1)direct=face_color;else if(direct!=face_color)direct=-2;}
      }
    }
    // Only a supported mixed face establishes material identity; a pure
    // horizontal face alone could be a cropped base or an unrelated surface.
    if(axis.norm()<.9||!is_mixed)continue;
    out.mixed_material=true;
    // Current rectified mixed axes contribute by observed face quality.
    // Equal conflicting hypotheses remain pending; no forced winner.
    const double weight=std::clamp(std::abs(incidence),.20,1.)*
      std::clamp(state.red_fraction+state.blue_fraction,.55,1.)*
      std::clamp(score>0.?score:state.confidence,.55,1.);
    votes.push_back({axis.normalized(),weight});
    ++out.color_faces;mixed=mixed||is_mixed;
  }
  // Pure single faces could be a cropped 350 mm base. Require mixed evidence.
  if(!mixed){out.reason=out.tested_faces?"MIXED_FACE_REQUIRED":"NO_SUPPORTED_COLOR_FACE";return out;}
  out.mixed_material=true;
  double total=0.,best=-1.;for(const auto& v:votes)total+=v.weight;
  for(const auto& v:votes){double support=0.;for(const auto& u:votes)if(v.axis.dot(u.axis)>=.95)support+=u.weight;
    if(support>best){best=support;red=v.axis;}}
  double runner=0.;for(const auto& v:votes)if(red.dot(v.axis)<.95){double support=0.;for(const auto& u:votes)if(v.axis.dot(u.axis)>=.95)support+=u.weight;runner=std::max(runner,support);}
  out.axis_vote_margin=total>0.?(best-runner)/total:0.;
  if(best<=0.||runner>0.&&(best/total<.72||out.axis_vote_margin<.35)){out.reason="COLOR_AXIS_CONFLICT";return out;}
  if(!level_assumed){out.reason="ASSUMPTIONS_NOT_ENABLED";return out;}
  // Direct measured red-axis angle; no arbitrary face-index ordering.
  // Optical -Y remains an explicit uncalibrated level assumption.
  out.red_angle=std::acos(std::clamp(red.normalized().dot(up),-1.,1.))*180./3.141592653589793;
  out.blue_angle=180.-out.red_angle;
  const int dir=colorAxisDirection(out.red_angle);
  if(dir<0){out.reason="UP_AXIS_UNCERTAIN";return out;}
  if(direct==-2||(direct>=0&&direct!=dir)){out.reason="DIRECT_COLOR_CONFLICT";return out;}
  if(direct>=0){
    out.local_horizontal_candidate=true;
    out.local_direct_color=direct==0?"RED_UP":direct==2?"BLUE_UP":"MIXED";
  }
  out.up=dir==0?"RED_UP":dir==2?"BLUE_UP":"MIXED";
  out.red_axis_optical=red.normalized();out.reason="LOCAL_TILT_CANDIDATE";return out;
}
// Fallback uses only current, mask-supported RGB-D points on a validated
// 200 mm CAD surface. Unlike a projected nominal rectangle it cannot read
// color from an unobserved face or fill in missing depth. No flatness claim.
struct ColoredDepthPoint {Eigen::Vector3d point;int color=-1;};
// Pure camera-facing SIDE, symmetric red/blue evidence. A metric
// TOP must already exist; this never certifies mixed material or an axis.
inline int previewPureFrontColor(const LocalCube& cube,const std::vector<ColoredDepthPoint>& samples,
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0)){
 if(cube.inferred||std::abs(cube.edge-.20)>.001||cube.coverage<.78||
    !cube.center.allFinite()||!cube.axes.allFinite())return -1;
 int result=-1;
 for(int k=0;k<3;++k)for(int sign:{-1,1}){
   const Eigen::Vector3d n=sign*cube.axes.col(k),fc=cube.center+.10*n;
   if(std::abs(n.dot(up))>.32||fc.norm()<.1||n.dot(fc.normalized())>-.55)continue;
   PreviewColorCount count;unsigned bins[2]{};
   for(const auto& s:samples){
     if(!s.point.allFinite())continue;
     const Eigen::Vector3d p=cube.axes.transpose()*(s.point-cube.center);
     const int a=(k+1)%3,b=(k+2)%3;
     if(std::abs(sign*p[k]-.10)>.012||std::abs(p[a])>.09||std::abs(p[b])>.09)continue;
     count.add(s.color);
     if(s.color==0||s.color==1)bins[s.color]|=1u<<(std::clamp(int((p[a]+.10)*20),0,3)*4+std::clamp(int((p[b]+.10)*20),0,3));
   }
   const int known=count.red+count.blue;
   for(int c=0;c<2;++c){
     const int good=c==0?count.red:count.blue,bad=c==0?count.blue:count.red;
     int occupied=0;for(int i=0;i<16;++i)occupied+=(bins[c]>>i)&1u;
     // Unknown glare is not opposite-color evidence. Require distributed
     // chromatic samples and nearly pure measured color even in dark blue.
     if(count.total<60||known<48||known<.60*count.total||
        good<.95*known||bad>.05*count.total||occupied<9)continue;
     if(result>=0&&result!=c)return -1;
     result=c;
   }
 }
 return result;
}
inline bool previewPureRedFront(const LocalCube& cube,const std::vector<ColoredDepthPoint>& samples){
 return previewPureFrontColor(cube,samples)==0;
}
inline bool previewPureBlueFront(const LocalCube& cube,const std::vector<ColoredDepthPoint>& samples){
 return previewPureFrontColor(cube,samples)==1;
}
inline PreviewTop previewCadSplitOrientation(const LocalCube& cube,
    const std::vector<ColoredDepthPoint>& samples,bool level_assumed,bool split_assumed,bool allow_partial=false,
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0)){
  PreviewTop out;out.reason="CAD_SPLIT_NOT_SUPPORTED";
  if(!split_assumed||cube.inferred||!nearSize(cube.edge,v3_material::top_edge,.001)||
     cube.coverage<.78||!cube.center.allFinite()||!cube.axes.allFinite())return out;
  struct Bin {int total=0,red=0,blue=0;};
  Bin faces[6][4][4]{};
  const double half=cube.edge*.5;
  for(const auto& s:samples){
    if(!s.point.allFinite())continue;
    const Eigen::Vector3d p=cube.axes.transpose()*(s.point-cube.center);
    Eigen::Index k=0;p.cwiseAbs().maxCoeff(&k);
    if(std::abs(std::abs(p[k])-half)>.015)continue;
    const int a=(int(k)+1)%3,b=(int(k)+2)%3;
    if(std::abs(p[a])>half*.94||std::abs(p[b])>half*.94)continue;
    const int sign=p[k]>0?1:-1;
    const Eigen::Vector3d normal=sign*cube.axes.col(k),center=cube.center+half*normal;
    if(center.norm()<.1||normal.dot(center.normalized())>-.18)continue;
    const int i=std::clamp(int(4*(p[a]+half)/cube.edge),0,3);
    const int j=std::clamp(int(4*(p[b]+half)/cube.edge),0,3);
    auto& q=faces[2*int(k)+(sign>0)][i][j];
    ++q.total;q.red+=s.color==0;q.blue+=s.color==1;
  }
  Eigen::Vector3d red=Eigen::Vector3d::Zero();
  bool conflict=false,partial_used=false;
  for(int face=0;face<6;++face){
    int nr=0,nb=0,total=0;
    for(int i=0;i<4;++i)for(int j=0;j<4;++j){
      const auto& q=faces[face][i][j];total+=q.total;nr+=q.red;nb+=q.blue;
    }
    const bool strict_color=total>=32&&nr>=12&&nb>=12&&nr+nb>=.70*total;
    if(!strict_color&&!allow_partial)continue;
    Eigen::Vector3d axis=Eigen::Vector3d::Zero();int valid=0;
    for(int dim=0;strict_color&&dim<2;++dim){
      Bin halves[2]{};int bins[2]{},strips[2]{};
      for(int i=0;i<4;++i)for(int j=0;j<4;++j){
        const auto& q=faces[face][i][j];const int coord=dim?j:i,h=coord/2;
        halves[h].total+=q.total;halves[h].red+=q.red;halves[h].blue+=q.blue;
        if(q.total){++bins[h];strips[h]|=1<<(coord%2);}
      }
      for(int r=0;r<2;++r){
        const auto& x=halves[r];const auto& y=halves[1-r];
        if(x.total<12||y.total<12||bins[r]<4||bins[1-r]<4||strips[r]!=3||strips[1-r]!=3)continue;
        if(x.red<.65*x.total||x.blue>.20*x.total||y.blue<.65*y.total||y.red>.20*y.total)continue;
        // Depth fallback must also see a coherent split along the transverse
        // direction, rather than merely two disconnected colored patches.
        int transverse=0;
        for(int strip=0;strip<4;++strip){
          Bin sides[2]{};
          for(int along=0;along<4;++along){
            const auto& q=dim?faces[face][strip][along]:faces[face][along][strip];
            auto& s=sides[along/2];s.total+=q.total;s.red+=q.red;s.blue+=q.blue;
          }
          const auto& a=sides[r];const auto& b=sides[1-r];
          if(a.total>=3&&b.total>=3&&a.red>=.65*a.total&&a.blue<=.20*a.total&&
             b.blue>=.65*b.total&&b.red<=.20*b.total)++transverse;
        }
        if(transverse<3)continue;
        axis=(r?1.:-1.)*cube.axes.col((face/2+1+dim)%3);++valid;
      }
    }
    if(valid==0&&allow_partial){
      PreviewDepthSplitGrid grid{};
      for(int i=0;i<4;++i)for(int j=0;j<4;++j){
        const auto& q=faces[face][i][j];
        grid[i][j]={q.total,q.red,q.blue};
      }
      const int partial=previewPartialDepthSplit(grid);
      if(partial>=0){
        const int dim=partial/2,r=partial%2;
        axis=(r?1.:-1.)*cube.axes.col((face/2+1+dim)%3);
        valid=1;partial_used=true;
      }
    }
    if(valid!=1)continue;
    out.mixed_material=true;
    if(out.color_faces&&red.dot(axis)<.95)conflict=true;
    if(!out.color_faces)red=axis;
    ++out.color_faces;
    if(double(nr+nb)/total>out.red_fraction+out.blue_fraction){
      out.red_fraction=double(nr)/total;out.blue_fraction=double(nb)/total;
    }
  }
  if(!out.mixed_material)return out;
  if(conflict){out.reason="COLOR_AXIS_CONFLICT";return out;}
  if(!level_assumed){out.reason="ASSUMPTIONS_NOT_ENABLED";return out;}
  out.red_angle=std::acos(std::clamp(red.normalized().dot(up),-1.,1.))*180./3.141592653589793;
  out.blue_angle=180.-out.red_angle;
  const int dir=colorAxisDirection(out.red_angle);
  if(dir<0){out.reason="UP_AXIS_UNCERTAIN";return out;}
  out.up=dir==0?"RED_UP":dir==2?"BLUE_UP":"MIXED";
  out.red_axis_optical=red.normalized();out.reason=partial_used?"CAD_PARTIAL_DEPTH_COLOR_AXIS":"CAD_DEPTH_COLOR_AXIS";return out;
}
// Color-only fallback: project a validated TOP CAD face only when current
// depth actually covers that face. Dense masked RGB supplies the split when
// sparse depth color samples miss the dividing line. No synthetic depth.
template<class Project>
PreviewTop previewSupportedCadRgbSplit(const LocalCube& cube,
    const std::vector<ColoredDepthPoint>& samples,const cv::Mat& bgr,
    const cv::Mat& mask,Project project,bool level_assumed,bool split_assumed,
    const Eigen::Vector3d& up=Eigen::Vector3d(0,-1,0)){
  PreviewTop out;out.reason="CAD_RGB_SPLIT_NOT_SUPPORTED";
  if(!split_assumed||cube.inferred||!nearSize(cube.edge,.20,.001)||
     cube.coverage<.78||!cube.center.allFinite()||!cube.axes.allFinite()||
     mask.empty()||mask.type()!=CV_8UC1||mask.size()!=bgr.size())return out;
  const double h=cube.edge*.5;
  Eigen::Vector3d red=Eigen::Vector3d::Zero();
  bool conflict=false;
  for(int k=0;k<3;++k)for(int sign:{-1,1}){
    const int a=(k+1)%3,b=(k+2)%3;
    const Eigen::Vector3d normal=sign*cube.axes.col(k),center=cube.center+h*normal;
    if(center.norm()<.1||normal.dot(center.normalized())>-.30)continue;
    bool bins[4][4]{};size_t count=0;
    for(const auto& s:samples){
      if(!s.point.allFinite())continue;
      const Eigen::Vector3d p=cube.axes.transpose()*(s.point-cube.center);
      if(std::abs(p[k]-sign*h)>.012||std::abs(p[a])>h||std::abs(p[b])>h)continue;
      bins[std::clamp(int(4*(p[a]+h)/cube.edge),0,3)]
          [std::clamp(int(4*(p[b]+h)/cube.edge),0,3)]=true;
      ++count;
    }
    int occupied=0,quadrants[2][2]{};
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)if(bins[i][j]){++occupied;++quadrants[i/2][j/2];}
    if(count<48||occupied<12||quadrants[0][0]<2||quadrants[0][1]<2||
       quadrants[1][0]<2||quadrants[1][1]<2)continue;
    const Eigen::Vector3d x=cube.axes.col(a),y=cube.axes.col(b);
    const std::array<Eigen::Vector3d,4> corners{{center-h*x-h*y,center+h*x-h*y,
        center+h*x+h*y,center-h*x+h*y}};
    std::array<cv::Point2f,4> uv;bool valid=true;
    for(size_t i=0;i<4;++i){
      auto p=project(corners[i]);
      if(!p||p->x<3||p->y<3||p->x>=bgr.cols-3||p->y>=bgr.rows-3){valid=false;break;}
      uv[i]=cv::Point2f(float(p->x),float(p->y));
    }
    if(!valid)continue;
    ++out.tested_faces;
    const auto state=previewMixedFace(bgr,mask,uv);
    if(!state.valid)continue;
    Eigen::Vector3d axis=Eigen::Vector3d::Zero();
    if(state.orientation=="RED_RIGHT")axis=x;
    else if(state.orientation=="RED_LEFT")axis=-x;
    else if(state.orientation=="RED_BOTTOM")axis=y;
    else if(state.orientation=="RED_TOP")axis=-y;
    if(axis.norm()<.9)continue;
    if(out.color_faces&&red.dot(axis)<.95)conflict=true;
    if(!out.color_faces)red=axis;
    ++out.color_faces;out.mixed_material=true;
    out.red_fraction=state.red_fraction;out.blue_fraction=state.blue_fraction;
  }
  if(!out.mixed_material)return out;
  if(conflict){out.reason="COLOR_AXIS_CONFLICT";return out;}
  if(!level_assumed){out.reason="ASSUMPTIONS_NOT_ENABLED";return out;}
  out.red_angle=std::acos(std::clamp(red.normalized().dot(up),-1.,1.))*180./3.141592653589793;
  out.blue_angle=180.-out.red_angle;
  const int dir=colorAxisDirection(out.red_angle);
  if(dir<0){out.reason="UP_AXIS_UNCERTAIN";return out;}
  out.up=dir==0?"RED_UP":dir==2?"BLUE_UP":"MIXED";
  out.red_axis_optical=red.normalized();out.reason="CAD_SUPPORTED_RGB_SPLIT";return out;
}
} // namespace nvwa
