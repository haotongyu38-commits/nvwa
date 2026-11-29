#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/preview_tower_pose.hpp>
#include <opencv2/imgproc.hpp>
namespace nvwa {
// Shared metric verification for a four-corner RGB face proposal. Corners
// are ray/plane boundary estimates, not independently observed 3D vertices.
inline std::optional<LocalCube> previewFrontQuadCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::vector<cv::Point2d>& pixels,const cv::Mat& K,const cv::Mat& D,
    bool mask_boundary=false){
  if(!m.single_face||pixels.size()!=4||cloud.size()<80||cloud.size()>1600||
     (std::abs(edge-.35)>.001&&std::abs(edge-.20)>.001))return std::nullopt;
  const auto& plane=*m.single_face;
  if(std::abs(plane.normal.z())<.65||plane.rmse>.006)return std::nullopt;
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(pixels,rays,K,D);
    FaceOutline f;bool valid=true;
    for(size_t i=0;i<4;++i){
      const Eigen::Vector3d ray(rays[i].x,rays[i].y,1.);
      const double denom=plane.normal.dot(ray);
      if(std::abs(denom)<.30){valid=false;break;}
      const double z=-plane.offset/denom;
      if(!std::isfinite(z)||z<.15||z>4.){valid=false;break;}
      f.corners[i]=ray*z;
    }
    if(!valid)return std::nullopt;
    for(size_t i=0;i<4;++i)
      if(!nearSize((f.corners[(i+1)%4]-f.corners[i]).norm(),edge,.025))valid=false;
    if(!valid)return std::nullopt;
    const Eigen::Vector3d u=f.corners[1]-f.corners[0],v=f.corners[3]-f.corners[0];
    if(std::abs(u.normalized().dot(v.normalized()))>.08||
       (f.corners[2]-f.corners[1]-v).norm()>.020)return std::nullopt;
    const Eigen::Vector3d x=u.normalized(),y=v.normalized();
    const Eigen::Vector3d fc=faceCenter(f);
    const double tol=mask_boundary?std::clamp(edge*.10,.020,.026):.020;
    std::array<std::array<bool,5>,4> bins{};
    std::array<bool,16> interior{};
    size_t good=0;
    for(const auto& pt:cloud){
      if(std::abs(signedDistance(plane,pt))>.010)continue;
      const Eigen::Vector3d d=pt-fc;
      const double a=d.dot(x),b=d.dot(y),h=edge*.5;
      if(std::abs(a)>h+tol||std::abs(b)>h+tol)continue;
      ++good;
      if(std::abs(a)<=h&&std::abs(b)<=h){
        const int i=std::clamp(int(4*(a+h)/edge),0,3),j=std::clamp(int(4*(b+h)/edge),0,3);
        interior[i*4+j]=true;
      }
      for(size_t i=0;i<4;++i){
        const Eigen::Vector3d s=f.corners[(i+1)%4]-f.corners[i],q=pt-f.corners[i];
        const double t=q.dot(s)/s.squaredNorm();
        if(t>=0&&t<=1&&(q-t*s).norm()<=tol)bins[i][std::min(4,int(t*5))]=true;
      }
    }
    if(good<.85*cloud.size()||std::count(interior.begin(),interior.end(),true)<14)return std::nullopt;
    for(size_t i=0;i<4;++i)f.side_supported[i]=std::count(bins[i].begin(),bins[i].end(),true)>=4;
    if(!std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool b){return b;}))return std::nullopt;
    for(size_t i=0;i<4;++i)f.corner_supported[i]=std::count_if(cloud.begin(),cloud.end(),[&](const auto& pt){
      return (pt-f.corners[i]).norm()<=.035;
    })>=2;
    if(std::count(f.corner_supported.begin(),f.corner_supported.end(),true)<2)return std::nullopt;
    MeasuredCuboid supported;supported.plane_count=1;supported.outlines.push_back(f);
    auto cube=fitLocalCube(supported,cloud,edge,false,Eigen::Vector3d(0,-1,0));
    if(!cube)return std::nullopt;
    // Orthonormalize the axes after bounded measurement noise.
    cube->axes.col(1)=cube->axes.col(2).cross(cube->axes.col(0)).normalized();

    return cube;
}
// Recover a square face using original indexed RGB points intersected with
// the independently fitted depth plane. Require actual depth support over
// the full rectangle, not a hallucinated back face or an occluded patch.
inline std::optional<LocalCube> previewFrontFaceCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::array<TowerPoseKeypoint,8>& kp,const cv::Mat& K,const cv::Mat& D,
    int width,int height){
  if(!m.single_face||cloud.size()<80||cloud.size()>1600||
     (std::abs(edge-.35)>.001&&std::abs(edge-.20)>.001))return std::nullopt;
  const auto& plane=*m.single_face;
  if(std::abs(plane.normal.z())<.65||plane.rmse>.006)return std::nullopt;
  constexpr int faces[6][4]={{0,1,2,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
  std::optional<LocalCube> best;
  for(const auto& ids:faces){
    std::vector<cv::Point2d> pixels;
    for(int i:ids){const auto& p=kp[i];
      if(!std::isfinite(p.confidence)||p.confidence<.5||!std::isfinite(p.x)||!std::isfinite(p.y)||
         p.x<3||p.y<3||p.x>=width-3||p.y>=height-3)break;
      pixels.emplace_back(p.x,p.y);
    }
    if(pixels.size()!=4)continue;
    auto cube=previewFrontQuadCube(m,cloud,edge,pixels,K,D);
    if(!cube)continue;
    if(best&&(best->center-cube->center).norm()>.025)return std::nullopt;
    if(!best||cube->coverage>best->coverage)best=cube;
  }
  return best;
}
// Independent of YOLO Pose indices: a convex, nearly complete Seg silhouette
// supplies four ordered boundary pixels. No synthetic keypoint is passed to PnP.
inline std::vector<cv::Point2d> previewFrontMaskQuad(const cv::Mat& mask,double sx,double sy){
  if(mask.empty()||mask.type()!=CV_8UC1||!(sx>0.)||!(sy>0.))return {};
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask.clone(),contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
  if(contours.empty())return {};
  const auto it=std::max_element(contours.begin(),contours.end(),[](const auto& a,const auto& b){
    return cv::contourArea(a)<cv::contourArea(b);
  });
  const double area=cv::contourArea(*it);
  if(area<400.)return {};
  std::vector<cv::Point> hull,quad;
  cv::convexHull(*it,hull);
  const double ha=cv::contourArea(hull),perimeter=cv::arcLength(hull,true);
  if(ha<=0.||area/ha<.94)return {};
  for(double eps:{.01,.015,.02,.025,.03}){
    cv::approxPolyDP(hull,quad,eps*perimeter,true);
    if(quad.size()==4)break;
    if(quad.size()<4)return {};
  }
  if(quad.size()!=4||!cv::isContourConvex(quad))return {};
  const auto roi=cv::boundingRect(quad);
  if(roi.x<3||roi.y<3||roi.x+roi.width>mask.cols-3||roi.y+roi.height>mask.rows-3)return {};
  cv::Mat polygon=cv::Mat::zeros(roi.size(),CV_8UC1);
  std::vector<cv::Point> local;
  for(const auto& p:quad)local.push_back(p-roi.tl());
  cv::fillConvexPoly(polygon,local,cv::Scalar(255));
  cv::Mat binary,overlap;
  cv::compare(mask(roi),0,binary,cv::CMP_GT);
  cv::bitwise_and(binary,polygon,overlap);
  const int inter=cv::countNonZero(overlap),uni=cv::countNonZero(mask)+cv::countNonZero(polygon)-inter;
  if(uni<=0||double(inter)/uni<.91)return {};
  std::vector<cv::Point2d> out;
  for(const auto& p:quad)out.emplace_back(p.x/sx,p.y/sy);
  return out;
}

// Refine a certified Seg boundary proposal in the ORIGINAL color grid.
// Only the RGB ray changes: the depth plane and actual cloud are never
// synthesized or expanded. A weak, ambiguous or clipped edge gives no result.
// Work is bounded by four sides, 24 samples per side and 13 normal offsets.
inline std::vector<cv::Point2d> previewRefineFrontRgbQuad(
    const cv::Mat& color,const std::vector<cv::Point2d>& seed){
  if(color.empty()||color.type()!=CV_8UC3||seed.size()!=4)return {};
  for(const auto& p:seed)
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<9||p.y<9||
       p.x>=color.cols-9||p.y>=color.rows-9)return {};
  const auto sample=[&](const cv::Point2d& p){
    const int x=int(std::floor(p.x)),y=int(std::floor(p.y));
    const double a=p.x-x,b=p.y-y;
    const auto v=[&](int i,int j){
      const auto q=color.at<cv::Vec3b>(j,i);
      return cv::Vec3d(q[0],q[1],q[2]);
    };
    return (1-b)*((1-a)*v(x,y)+a*v(x+1,y))+
           b*((1-a)*v(x,y+1)+a*v(x+1,y+1));
  };
  std::array<cv::Point2d,4> anchors{},directions{};
  for(size_t i=0;i<4;++i){
    const cv::Point2d a=seed[i],b=seed[(i+1)%4],d=b-a;
    const double length=cv::norm(d);
    if(length<24.)return {};
    const cv::Point2d tangent=d*(1./length),normal(-tangent.y,tangent.x);
    std::vector<cv::Point2f> hits;
    for(int j=0;j<24;++j){
      const auto p=a+d*(.12+.76*j/23.);
      std::array<double,13> g{};
      for(int k=-6;k<=6;++k){
        const auto q=p+normal*double(k);
        g[k+6]=cv::norm(sample(q+normal)-sample(q-normal));
      }
      const int best=int(std::max_element(g.begin(),g.end())-g.begin());
      if(best==0||best==12||g[best]<24.)continue;
      double competing=0.;
      for(int k=0;k<13;++k)if(std::abs(k-best)>2)competing=std::max(competing,g[k]);
      if(competing>.80*g[best])continue;
      const double curvature=g[best-1]-2*g[best]+g[best+1];
      const double sub=curvature< -1e-6?
        std::clamp(.5*(g[best-1]-g[best+1])/curvature,-.5,.5):0.;
      const double shift=best-6+sub;
      const auto q=p+normal*shift;
      hits.emplace_back(float(q.x),float(q.y));
    }
    if(hits.size()<18)return {};
    cv::Vec4f line;cv::fitLine(hits,line,cv::DIST_HUBER,0,.01,.01);
    cv::Point2d t(line[0],line[1]),origin(line[2],line[3]);
    if(t.dot(tangent)<0.)t=-t;
    if(t.dot(tangent)<.995)return {};
    const cv::Point2d n(-t.y,t.x);
    size_t inliers=0;double sum=0.;
    for(const auto& h:hits){
      const double residual=std::abs((cv::Point2d(h.x,h.y)-origin).dot(n));
      if(residual<=1.25){++inliers;sum+=residual*residual;}
    }
    if(inliers<18||std::sqrt(sum/inliers)>.85)return {};
    anchors[i]=origin;directions[i]=t;
  }
  std::vector<cv::Point2d> result;
  const auto cross=[](const cv::Point2d& a,const cv::Point2d& b){return a.x*b.y-a.y*b.x;};
  for(size_t i=0;i<4;++i){
    const size_t prev=(i+3)%4;
    const double den=cross(directions[prev],directions[i]);
    if(std::abs(den)<.30)return {};
    const auto q=anchors[prev]+directions[prev]*
      (cross(anchors[i]-anchors[prev],directions[i])/den);
    if(!std::isfinite(q.x)||!std::isfinite(q.y)||cv::norm(q-seed[i])>8.||
       q.x<3||q.y<3||q.x>=color.cols-3||q.y>=color.rows-3)return {};
    result.push_back(q);
  }
  return result;
}

}
