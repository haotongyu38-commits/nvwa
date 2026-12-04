#pragma once
// B123 research-only geometry. No dependency on production CAD or tracking.
#include <nvwa_common/yolo_pose_decode.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>
namespace nvwa {
namespace b123 {
inline constexpr const char* order_name="R9_CAMERA_YAW_CYCLIC";
inline constexpr const char* order_mapping="8,4,2,6,7,3,1,5"; // kpt 0..7 -> user vertex 1..8, yaw 0 representative
inline bool verifiedOrderDigest(const std::string& loaded,const std::string& expected,
    const std::string& order){
  return order==order_name&&loaded.size()==64&&loaded==expected&&
    std::all_of(loaded.begin(),loaded.end(),[](char c){return (c>='0'&&c<='9')||(c>='a'&&c<='f');});
}
inline std::array<cv::Point3d,8> cubeVertices(double e){
  const double a=e*.5;
  return {{{a,a,a},{a,a,-a},{a,-a,a},{a,-a,-a},
    {-a,a,a},{-a,a,-a},{-a,-a,a},{-a,-a,-a}}};
}
inline std::vector<cv::Point3d> indexedModel(double e,int yaw){
  const auto v=cubeVertices(e);
  constexpr int mapping[8]={7,3,1,5,6,2,0,4};
  std::vector<cv::Point3d> out;
  for(int k=0;k<8;++k)out.push_back(v[mapping[(k%4+yaw)%4+4*(k/4)]]);
  return out;
}
inline bool finite(const cv::Vec3d& v){return std::isfinite(v[0])&&std::isfinite(v[1])&&std::isfinite(v[2]);}
inline bool calibrationValid(const cv::Mat& K,const cv::Mat& D){
  return K.type()==CV_64FC1&&K.rows==3&&K.cols==3&&cv::checkRange(K)&&
    K.at<double>(0,0)>0.&&K.at<double>(1,1)>0.&&K.at<double>(0,1)==0.&&
    K.at<double>(1,0)==0.&&K.at<double>(2,0)==0.&&K.at<double>(2,1)==0.&&K.at<double>(2,2)==1.&&
    (D.empty()||(D.type()==CV_64FC1&&(D.rows==1||D.cols==1)&&
      (D.total()==5||D.total()==8)&&cv::checkRange(D)));
}
struct Result {
  bool valid=false,ambiguous=false,order_defined=false,entered_solve=false,entered_opencv=false;
  std::string reason="PNP_FAILED";
  int points_used=0,inliers=0,ransac_inliers=0,yaw_index=-1,candidates=0,worst_index=-1;
  double worst_conf=-1.,yaw_gap_pct=-1.;
  double median=-1.,maximum=-1.,mask_iou=-1.,plane_angle=-1.,solve_ms=-1.,opencv_ms=-1.;
  cv::Vec3d center{},rvec{},front_normal{};
  std::array<double,4> yaw_rms{{-1.,-1.,-1.,-1.}};
};
inline double silhouetteIoU(const std::array<cv::Point3d,8>& verts,const cv::Vec3d& rv,
    const cv::Vec3d& tv,const cv::Mat& K,const cv::Mat& D,const cv::Mat& mask){
  if(mask.empty()||mask.type()!=CV_8UC1)return -1.;
  cv::Matx33d R;cv::Rodrigues(rv,R);
  std::vector<cv::Point3d> obj(verts.begin(),verts.end());
  std::vector<cv::Point2d> uv;cv::projectPoints(obj,rv,tv,K,D,uv);
  if(uv.size()!=8)return -1.;
  for(const auto& p:uv)if(!std::isfinite(p.x)||!std::isfinite(p.y)||
    std::abs(p.x)>100000.||std::abs(p.y)>100000.)return -1.;
  // Actual six planar faces, select the camera-facing ones and rasterize
  // their union on the native RGB grid. Off-screen parts are clipped.
  const int faces[6][4]={{0,1,3,2},{4,5,7,6},{0,1,5,4},{2,3,7,6},{0,2,6,4},{1,3,7,5}};
  cv::Mat projected=cv::Mat::zeros(mask.size(),CV_8UC1);
  for(const auto& f:faces){
    cv::Vec3d fc(0,0,0);
    for(int k:f)fc+=cv::Vec3d(verts[k].x,verts[k].y,verts[k].z)*.25;
    const cv::Vec3d n=R*fc,center=n+tv;
    if(n.dot(center)>=0.)continue;
    std::array<cv::Point,4> poly;
    for(int k=0;k<4;++k)poly[k]={cvRound(uv[f[k]].x),cvRound(uv[f[k]].y)};
    cv::fillConvexPoly(projected,poly.data(),4,cv::Scalar(255),cv::LINE_8);
  }
  cv::Mat observed,inter,uni;cv::compare(mask,0,observed,cv::CMP_NE);
  cv::bitwise_and(projected,observed,inter);cv::bitwise_or(projected,observed,uni);
  const int den=cv::countNonZero(uni);
  return den?double(cv::countNonZero(inter))/den:-1.;
}
inline Result solve(const std::array<PoseKeypoint2D,8>& keypoints,double edge_mm,
    const cv::Mat& K,const cv::Mat& D,int width,int height,bool order_defined,
    const cv::Mat& mask=cv::Mat(),const cv::Vec3d* plane=nullptr){
  Result r;r.order_defined=order_defined;r.entered_solve=true;
  const auto started=std::chrono::steady_clock::now();
  auto finish=[&](){r.solve_ms=std::chrono::duration<double,std::milli>(
    std::chrono::steady_clock::now()-started).count();return r;};
  std::vector<int> ids;std::vector<cv::Point2d> image;
  for(int k=0;k<8;++k){
    const auto& p=keypoints[k];
    if(std::isfinite(p.confidence)&&p.confidence>=.5f&&p.confidence<=1.f&&
       std::isfinite(p.x)&&std::isfinite(p.y)&&p.x>=0&&p.y>=0&&p.x<width&&p.y<height){
      ids.push_back(k);image.emplace_back(p.x,p.y);
    }
  }
  r.points_used=int(ids.size());
  if(!order_defined){r.reason="KPT_ORDER_UNDEFINED";return finish();}
  if(!calibrationValid(K,D)||width<=0||height<=0){r.reason="INVALID_CALIB";return finish();}
  if(ids.size()<4){r.reason="TOO_FEW_KEYPOINTS";return finish();}
  if(edge_mm!=350.&&edge_mm!=200.){r.reason="CLASS_CONFLICT";return finish();}
  // Preserve the caller thread RNG: shadow never consumes production randomness.
  struct RngGuard {uint64_t state=cv::theRNG().state;~RngGuard(){cv::theRNG().state=state;}} guard;
  try{
    const auto canonical=indexedModel(edge_mm,0);
    std::vector<cv::Point3d> object;
    for(int k:ids)object.push_back(canonical[k]);
    cv::Vec3d rv,tv;std::vector<int> inliers;
    const int method=ids.size()==4?cv::SOLVEPNP_AP3P:cv::SOLVEPNP_EPNP;
    r.entered_opencv=true;
    const auto cv_started=std::chrono::steady_clock::now();
    bool solved=false;
    try{solved=cv::solvePnPRansac(object,image,K,D,rv,tv,false,100,3.0f,.99,inliers,method);}
    catch(const cv::Exception&){r.opencv_ms=std::chrono::duration<double,std::milli>(
      std::chrono::steady_clock::now()-cv_started).count();return finish();}
    r.opencv_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-cv_started).count();
    r.ransac_inliers=int(inliers.size());
    if(!solved||inliers.size()<4||!finite(rv)||!finite(tv))return finish();
    std::vector<cv::Point3d> io;std::vector<cv::Point2d> ii;
    for(int k:inliers)if(k>=0&&size_t(k)<object.size()){io.push_back(object[k]);ii.push_back(image[k]);}
    if(io.size()<4)return finish();
    cv::solvePnPRefineLM(io,ii,K,D,rv,tv);
    if(!finite(rv)||!finite(tv))return finish();
    cv::Matx33d R;cv::Rodrigues(rv,R);
    const auto all=cubeVertices(edge_mm);
    for(const auto& p:all)if((R*cv::Vec3d(p.x,p.y,p.z)+tv)[2]<=0.)return finish();
    std::vector<double> best_errors;
    double best=std::numeric_limits<double>::infinity(),second=best;
    cv::Vec3d best_rv=rv;int best_yaw=-1;
    // A proper yaw permutation is a coordinate change of the same cube.
    // Transform the solved rotation analytically (no random RANSAC tie
    // breaking); reproject each of the four hypotheses independently.
    for(int yaw=0;yaw<4;++yaw){
      const double th=yaw*CV_PI*.5,c=std::cos(th),s=std::sin(th);
      const cv::Matx33d inverse(c,s,0,-s,c,0,0,0,1);
      const cv::Matx33d candidate=R*inverse;
      cv::Vec3d cr;cv::Rodrigues(candidate,cr);
      const auto model=indexedModel(edge_mm,yaw);
      std::vector<cv::Point2d> projected;cv::projectPoints(model,cr,tv,K,D,projected);
      if(projected.size()!=8)continue;
      std::vector<double> errors;double sum=0.;bool ok=true;
      for(size_t k=0;k<ids.size();++k){
        const double err=cv::norm(projected[ids[k]]-image[k]);
        if(!std::isfinite(err)){ok=false;break;}
        errors.push_back(err);sum+=err*err;
      }
      if(!ok)continue;
      const double rms=std::sqrt(sum/errors.size());r.yaw_rms[yaw]=rms;++r.candidates;
      if(rms<best){second=best;best=rms;best_errors=errors;best_rv=cr;best_yaw=yaw;}
      else second=std::min(second,rms);
    }
    if(best_yaw<0||r.candidates!=4)return finish();
    r.inliers=int(std::count_if(best_errors.begin(),best_errors.end(),[](double x){return x<=3.;}));
    if(r.inliers<4)return finish();
    const auto worst=std::max_element(best_errors.begin(),best_errors.end());
    r.worst_index=ids[size_t(std::distance(best_errors.begin(),worst))];
    r.worst_conf=keypoints[size_t(r.worst_index)].confidence;
    r.yaw_gap_pct=best>1e-6?100.*(second-best)/best:
      (second-best<=1e-6?0.:-1.);
    std::sort(best_errors.begin(),best_errors.end());
    const size_t n=best_errors.size();
    r.median=n%2?best_errors[n/2]:(best_errors[n/2-1]+best_errors[n/2])*.5;
    r.maximum=best_errors.back();
    r.ambiguous=second-best<=std::max(1e-6,.10*best);
    r.center=tv;r.rvec=best_rv;r.yaw_index=best_yaw;
    r.valid=true;r.reason=r.ambiguous?"AMBIGUOUS":"OK";
    // Front = visible face with highest facing cosine, independent of
    // which yaw-equivalent index won. Compare undirected plane normals.
    cv::Matx33d B;cv::Rodrigues(best_rv,B);double facing=-1.;
    for(int k=0;k<3;++k)for(int sign:{-1,1}){
      cv::Vec3d normal(B(0,k)*sign,B(1,k)*sign,B(2,k)*sign);
      const cv::Vec3d fc=tv+normal*(edge_mm*.5);
      const double den=cv::norm(fc);
      const double score=den>0.?-normal.dot(fc)/den:-1.;
      if(score>facing){facing=score;r.front_normal=normal;}
    }
    if(plane&&finite(*plane)&&cv::norm(*plane)>1e-9&&facing>0.){
      r.plane_angle=std::acos(std::clamp(std::abs(r.front_normal.dot(*plane))/cv::norm(*plane),0.,1.))*180./CV_PI;
    }
    // Keep numerical pose validity independent of unavailable mask evidence.
    try{r.mask_iou=silhouetteIoU(all,best_rv,tv,K,D,mask);}catch(const cv::Exception&){}
  }catch(const cv::Exception&){r.valid=false;r.reason="PNP_FAILED";}
  return finish();
}
} // b123
} // nvwa
