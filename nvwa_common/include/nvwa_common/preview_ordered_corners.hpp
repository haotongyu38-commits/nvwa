#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/yolo_pose_decode.hpp>
#include <opencv2/core.hpp>
#include <opencv2/calib3d.hpp>
#include <limits>
namespace nvwa {
struct OrderedCornerAlignment {
 std::array<int,8> index{};double rms=0.,margin=0.;int count=0;
};
// Match the whole ordered keypoint set against only the 24 proper cube
// rotations. No independent swapping, mirror transform, or color-axis edit.
inline std::optional<OrderedCornerAlignment> alignOrderedCorners(
 const std::array<cv::Point2d,8>& projected,const PoseBox& pose,double gate,
 double* best_rms=nullptr,double* best_margin=nullptr,int* eligible_count=nullptr){
 const auto canonical=cuboidCorners(2.);
 std::array<Eigen::Vector3d,8> v;
 for(int i=0;i<8;++i)v[i]=canonical[i]-Eigen::Vector3d(0,0,1);
 int n=0;for(const auto& k:pose.keypoints)if(k.confidence>=.5&&std::isfinite(k.x)&&std::isfinite(k.y))++n;
 if(eligible_count)*eligible_count=n;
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
 if(best_rms&&std::isfinite(best))*best_rms=best;
 if(best_margin&&std::isfinite(second-best))*best_margin=second-best;
 if(!std::isfinite(best)||best>gate||second-best<std::max(2.,.15*gate))return std::nullopt;
 result.rms=best;result.margin=second-best;result.count=n;return result;
}
struct OrderedCadRefinement {LocalCube cube;double before_px=0.,after_px=0.,depth_before_mm=0.,depth_after_mm=0.;};
struct OrderedCadAudit {
 const char* reason="NOT_RUN";
 int eligible=0,used=0;
 double alignment_rms=-1.,alignment_margin=-1.,before=-1.,after=-1.,shift_m=-1.,angle_rad=-1.,
   depth_before=-1.,depth_after=-1.,coverage=-1.;
};
// Use ordered model corners as one rigid PnP object, initialized by the
// current depth CAD. Accept only a small correction that also respects
// the observed depth surfaces. No reflection or color-axis relabeling.
inline std::optional<OrderedCadRefinement> refineOrderedCad(
 const LocalCube& seed,const PoseBox& pose,const std::vector<Eigen::Vector3d>& cloud,
 const cv::Mat& K,const cv::Mat& D,int w,int h,OrderedCadAudit* audit=nullptr){
 OrderedCadAudit local;auto& a=audit?*audit:local;a=OrderedCadAudit{};
 const auto reject=[&](const char* reason)->std::optional<OrderedCadRefinement>{a.reason=reason;return std::nullopt;};
 if(seed.inferred||seed.coverage<.80||cloud.size()<80||cloud.size()>1600||
    !seed.center.allFinite()||!seed.axes.allFinite()||
    (seed.axes.transpose()*seed.axes-Eigen::Matrix3d::Identity()).norm()>.001||
    seed.axes.determinant()<.999)return reject("SEED_OR_CLOUD_GATE");
 auto model=cuboidCorners(seed.edge);const auto vs=seed.vertices();
 std::vector<cv::Point3d> xyz;for(const auto& p:vs){
  if(!p.allFinite()||p.z()<.20)return reject("SEED_VERTEX");
  xyz.emplace_back(p.x(),p.y(),p.z());
 }
 std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
 std::array<cv::Point2d,8> projected{};std::copy(uv.begin(),uv.end(),projected.begin());
 PoseBox valid=pose;
 for(auto& p:valid.keypoints)if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<0||p.y<0||p.x>=w||p.y>=h)p.confidence=0.;
 const auto aligned=alignOrderedCorners(projected,valid,18.,&a.alignment_rms,&a.alignment_margin,&a.eligible);
 if(!aligned||aligned->count<4)return reject(a.eligible<4?"TOO_FEW_POINTS":a.alignment_rms>18.?"ALIGNMENT_RMS":"ALIGNMENT_AMBIGUOUS");
 std::vector<cv::Point3d> object;std::vector<cv::Point2d> image;
 for(int i=0;i<8;++i){
  const auto& k=valid.keypoints[i];if(k.confidence<.60||!std::isfinite(k.confidence))continue;
  const int j=aligned->index[i];const Eigen::Vector3d p=model[j]-Eigen::Vector3d(0,0,seed.edge*.5);
  if(cv::norm(projected[j]-cv::Point2d(k.x,k.y))>20.)continue;
  object.emplace_back(p.x(),p.y(),p.z());image.emplace_back(k.x,k.y);
 }
 a.used=int(object.size());if(object.size()<4)return reject("TOO_FEW_REFINEMENT_POINTS");
 cv::Mat R(3,3,CV_64F);for(int i=0;i<3;++i)for(int j=0;j<3;++j)R.at<double>(i,j)=seed.axes(i,j);
 cv::Mat rv,tv=(cv::Mat_<double>(3,1)<<seed.center.x(),seed.center.y(),seed.center.z());cv::Rodrigues(R,rv);
 const auto rms=[&](const cv::Mat& a,const cv::Mat& b){
  std::vector<cv::Point2d> pred;cv::projectPoints(object,a,b,K,D,pred);
  double sum=0.;for(size_t i=0;i<pred.size();++i){const double e=cv::norm(pred[i]-image[i]);sum+=e*e;}
  return std::sqrt(sum/image.size());
 };
 const double before=rms(rv,tv);a.before=before;if(before<.8||!std::isfinite(before))return reject("ALREADY_SMALL_OR_INVALID_RMS");
 cv::solvePnPRefineLM(object,image,K,D,rv,tv,cv::TermCriteria(cv::TermCriteria::COUNT+cv::TermCriteria::EPS,4,1e-6));
 const double after=rms(rv,tv);a.after=after;if(!std::isfinite(after)||after>.85*before)return reject("NO_RMS_IMPROVEMENT");
 LocalCube q=seed;cv::Rodrigues(rv,R);
 for(int i=0;i<3;++i)for(int j=0;j<3;++j)q.axes(i,j)=R.at<double>(i,j);
 q.center=Eigen::Vector3d(tv.at<double>(0),tv.at<double>(1),tv.at<double>(2));
 if(!q.center.allFinite()||!q.axes.allFinite())return reject("NONFINITE_POSE");
 a.shift_m=(q.center-seed.center).norm();a.angle_rad=Eigen::AngleAxisd(q.axes*seed.axes.transpose()).angle();
 if(a.shift_m>.008||a.angle_rad>.05236)return reject("POSE_STEP_LIMIT");
 const double half=seed.edge*.5;double da=0.,db=0.;size_t used=0,good=0;
 for(const auto& p:cloud){
  if(!p.allFinite())continue;
  const Eigen::Vector3d v=seed.axes.transpose()*(p-seed.center);
  Eigen::Index k=0;v.cwiseAbs().maxCoeff(&k);const double sign=v[k]>0?1.:-1.;
  const Eigen::Vector3d normal=sign*seed.axes.col(k),fc=seed.center+half*normal;
  if(fc.norm()>.1&&normal.dot(fc.normalized())<-.25&&std::abs(sign*v[k]-half)<.015&&
     std::abs(v[(k+1)%3])<half-.008&&std::abs(v[(k+2)%3])<half-.008){
   const double a=sign*v[k]-half,b=sign*q.axes.col(k).dot(p-q.center)-half;da+=a*a;db+=b*b;++used;
  }
  const auto b=(q.axes.transpose()*(p-q.center)).cwiseAbs().eval();
  if(b.maxCoeff()<=half+.025&&std::abs(b.maxCoeff()-half)<=.018)++good;
 }
 if(used<60)return reject("DEPTH_SUPPORT_POINTS");
 da=std::sqrt(da/used);db=std::sqrt(db/used);q.coverage=double(good)/cloud.size();
 a.depth_before=da;a.depth_after=db;a.coverage=q.coverage;
 if(db>da+.0005||q.coverage<.78||q.coverage+.01<seed.coverage)return reject("DEPTH_WORSENED");
 a.reason="ACCEPTED";
 return OrderedCadRefinement{q,before,after,da*1000.,db*1000.};
}
}
