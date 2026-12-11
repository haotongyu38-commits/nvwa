#pragma once
#include <nvwa_common/b130_pnp_depth.hpp>
#include <nvwa_common/b123_shadow_pnp.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <opencv2/imgproc.hpp>
namespace nvwa::b130_pnp {
struct Preview {
 std::optional<LocalCube> cube;DepthEvidence depth;
 const char* reason="NOT_RUN";const char* source="NONE";
 int used=0,roots=0,trials=0,depth_pass=0,mask_pass=0;
 double rms=0.,max_error=0.,iou=0.,material=0.,shift=0.,best_support=0.;
 bool partial=false,volume=false;
};
struct Projection {double rms=0.,max_error=0.,iou=0.,material=0.;bool ok=false;};
inline Projection projectEvidence(const Solid& q,const std::vector<cv::Point3d>& object,
 const std::vector<cv::Point2d>& image,const cv::Mat& mask,const cv::Mat& hsv,
 const cv::Mat& K,const cv::Mat& D,double sx,double sy,int cls,int mask_area,double gate){
 Projection e;cv::Mat R(3,3,CV_64F);for(int i=0;i<3;++i)for(int j=0;j<3;++j)R.at<double>(i,j)=q.axes(i,j);
 cv::Vec3d rv,tv(q.center.x(),q.center.y(),q.center.z());cv::Rodrigues(R,rv);
 std::vector<cv::Point2d> uv;cv::projectPoints(object,rv,tv,K,D,uv);
 if(uv.size()!=image.size())return e;
 double sum=0.;for(size_t i=0;i<uv.size();++i){double d=cv::norm(uv[i]-image[i]);if(!std::isfinite(d))return e;sum+=d*d;e.max_error=std::max(e.max_error,d);}
 e.rms=std::sqrt(sum/uv.size());if(e.rms>gate||e.max_error>2.*gate)return e;
 const auto verts=b123::cubeVertices(q.edge);std::vector<cv::Point3d> v(verts.begin(),verts.end());
 for(const auto& p:v)if((q.center+q.axes*Eigen::Vector3d(p.x,p.y,p.z)).z()<=.15)return e;
 cv::projectPoints(v,rv,tv,K,D,uv);
 std::vector<cv::Point> poly,hull;
 for(const auto& p:uv){const double x=p.x*sx,y=p.y*sy;if(!std::isfinite(x)||!std::isfinite(y)||x<2||y<2||x>=mask.cols-2||y>=mask.rows-2)return e;poly.emplace_back(cvRound(x),cvRound(y));}
 cv::convexHull(poly,hull);if(hull.size()<3)return e;
 const cv::Rect box=cv::boundingRect(hull);if(box.area()<100)return e;
 for(auto& p:hull)p-=box.tl();cv::Mat silhouette=cv::Mat::zeros(box.size(),CV_8UC1),inter,binary;
 cv::fillConvexPoly(silhouette,hull,cv::Scalar(255));cv::compare(mask(box),0,binary,cv::CMP_NE);
 cv::bitwise_and(silhouette,binary,inter);
 const int a=cv::countNonZero(silhouette),b=cv::countNonZero(inter);
 if(a<100||mask_area+a-b<=0)return e;e.iou=double(b)/(mask_area+a-b);
 if(e.iou<.80)return e;
 int red=0,blue=0;
 for(int y=0;y<box.height;++y){const auto* row=inter.ptr<uint8_t>(y);const auto* color=hsv.ptr<cv::Vec3b>(y+box.y)+box.x;
  for(int x=0;x<box.width;++x)if(row[x]&&color[x][1]>=65&&color[x][2]>=45){
   const int h=color[x][0];red+=h<=18||h>=165;blue+=h>=90&&h<=140;}}
 e.material=double(cls==0?red:cls==1?blue:red+blue)/a;
 e.ok=e.material>=.65&&(cls!=2||(red>=.08*a&&blue>=.08*a));return e;
}
// OpenCV multi-solution PnP on the verified R9 index contract, followed by
// independent same-acquisition depth rays and mask. No legacy CAD seed.
// 3-point AP3P and >=4-point SQPnP are candidate generators only.
template<class Budget> inline Preview recover(const PoseBox& pose,int cls,
 const std::vector<Eigen::Vector3d>& cloud,const MeasuredCuboid& measured,
 const cv::Mat& mask,const cv::Mat& hsv,const cv::Mat& K,const cv::Mat& D,
 int width,int height,double sx,double sy,Budget budget){
 Preview out;if(cls<0||cls>2||pose.class_id!=cls||cloud.size()<80||cloud.size()>1600||
   mask.type()!=CV_8UC1||hsv.type()!=CV_8UC3||mask.size()!=hsv.size()||
   !b123::calibrationValid(K,D)||!budget()){out.reason="INPUT_OR_BUDGET";return out;}
 const double edge=cls==2?.20:.35;const auto model=b123::indexedModel(edge,0);
 std::vector<cv::Point3d> object;std::vector<cv::Point2d> image;
 for(int i=0;i<8;++i){const auto& k=pose.keypoints[i];if(!std::isfinite(k.confidence)||k.confidence<.5||
   !std::isfinite(k.x)||!std::isfinite(k.y)||k.x<0||k.y<0||k.x>=width||k.y>=height)continue;
   object.push_back(model[i]);image.emplace_back(k.x,k.y);}
 out.used=int(object.size());if(object.size()<3){out.reason="TOO_FEW_POINTS";return out;}
 double area=0.;for(size_t i=0;i<image.size();++i)for(size_t j=i+1;j<image.size();++j)for(size_t k=j+1;k<image.size();++k)
   area=std::max(area,std::abs((image[j]-image[i]).cross(image[k]-image[i])));
 if(area<16.){out.reason="DEGENERATE_IMAGE_POINTS";return out;}
 const double diag=std::hypot(double(pose.x2-pose.x1),double(pose.y2-pose.y1));
 if(!std::isfinite(diag)||diag<12.){out.reason="SMALL_BOX";return out;}
 const double gate=std::max(7.,.10*diag);
 const int mask_area=cv::countNonZero(mask);if(mask_area<100){out.reason="SMALL_MASK";return out;}
 const PlaneFit* front=nullptr;for(const auto& p:measured.planes)
   if(p.inliers.size()>=60&&p.normal.allFinite()&&std::isfinite(p.offset)&&
      (!front||p.inliers.size()>front->inliers.size()))front=&p;
 std::vector<Eigen::Vector3d> face;
 if(front){face.reserve(front->inliers.size());for(auto i:front->inliers)if(i<cloud.size())face.push_back(cloud[i]);}
 if(!budget()){out.reason="BUDGET";return out;}
 std::vector<cv::Mat> rv,tv;
 if(object.size()==3)cv::solveP3P(object,image,K,D,rv,tv,cv::SOLVEPNP_AP3P);
 else cv::solvePnPGeneric(object,image,K,D,rv,tv,false,cv::SOLVEPNP_SQPNP);
 out.roots=int(rv.size());if(rv.empty()||rv.size()!=tv.size()){out.reason="PNP_NO_ROOT";return out;}
 double best=-1e9;std::vector<std::pair<Solid,double>> accepted;
 bool expired=false;
 for(size_t i=0;i<std::min<size_t>(rv.size(),4);++i){
  if(!budget()){expired=true;break;}
  cv::Mat R,T;cv::Rodrigues(rv[i],R);tv[i].convertTo(T,CV_64F);R.convertTo(R,CV_64F);
  if(R.rows!=3||R.cols!=3||T.total()!=3)continue;T=T.reshape(1,3);
  Solid seed;seed.edge=edge;for(int j=0;j<3;++j){seed.center[j]=T.at<double>(j,0);for(int k=0;k<3;++k)seed.axes(j,k)=R.at<double>(j,k);}
  if(!proper(seed))continue;
  const auto consider=[&](const Solid& q,const char* source){
   if(!budget()){expired=true;return;}
   if(!proper(q))return;++out.trials;const auto e=evaluate(q,cloud);out.best_support=std::max(out.best_support,e.support);
   if(!e.valid&&!e.partial)return;++out.depth_pass;
   if(!budget()){expired=true;return;}
   const auto p=projectEvidence(q,object,image,mask,hsv,K,D,sx,sy,cls,mask_area,gate);
   if(!p.ok||(!e.valid&&p.iou<.85))return;++out.mask_pass;
   const double score=(e.valid?3.:0.)+(e.partial?1.:0.)+e.support+p.iou-2.*e.foreign-2.*e.free-.03*p.rms/gate;
   accepted.emplace_back(q,score);
   if(score<=best)return;best=score;LocalCube c;c.center=q.center;c.axes=q.axes;c.edge=edge;c.coverage=e.support;
   c.inferred=true;c.size_status=CadSizeStatus::NOT_MEASURED;
   out.cube=c;out.depth=e;out.iou=p.iou;out.rms=p.rms;out.max_error=p.max_error;out.material=p.material;
   out.partial=e.span;out.volume=e.valid;out.source=source;out.shift=(q.center-seed.center).norm();
  };
  consider(seed,"PNP_ROOT");
  if(!expired)consider(correct(seed,cloud),"DEPTH_TRANSLATION");
  // An observed dominant face fixes two rotational degrees of freedom.
  // Search a short in-plane rotation range; each candidate is independently
  // ray- and mask-validated. Never assert that unseen corners were measured.
  if(front&&face.size()>=60&&front->rmse<=band(seed.center.z())&&face.size()>=.35*cloud.size()){
   for(int turn:{0,-4,4,-8,8,-12,12,-16,16}){
    if(!budget()){expired=true;break;}
    consider(anchor(seed,front->normal,front->offset,face,turn*3.141592653589793/180.),"PLANE_ANCHOR");
    if(expired)break;
   }
  }
  if(expired)break;
 }
 if(expired||!budget()){out.cube.reset();out.reason="BUDGET";return out;}
 if(!out.cube){out.reason=out.depth_pass?"MASK_COLOR_OR_REPROJECTION":"DEPTH_CONFLICT";return out;}
 // Reject geometrically different near-ties. Proper rotations of a cube
 // describe the same volume; compare signed axes up to permutation.
 for(const auto& a:accepted)if(best-a.second<=.035){
  const auto A=out.cube->axes.transpose()*a.first.axes;
  double agreement=1.;for(int j=0;j<3;++j)agreement=std::min(agreement,A.col(j).cwiseAbs().maxCoeff());
  if((a.first.center-out.cube->center).norm()>.06||agreement<.94){
   out.cube.reset();out.reason="DISTINCT_ROOT_AMBIGUOUS";return out;
  }
 }
 out.reason=out.volume?"CURRENT_VOLUME_DISPLAY_ONLY":"CURRENT_FACE_PARTIAL";
 return out;
}
} // namespace nvwa::b130_pnp
