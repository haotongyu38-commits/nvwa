#include "b54_tower_flow.hpp"
#include <nvwa_common/preview_display_kalman.hpp>
#include <cassert>
#include <iostream>
int main(){
 cv::setNumThreads(1);
 cv::Mat a(360,640,CV_8UC1,cv::Scalar(20)),b;
 cv::RNG rng(12345);
 for(int i=0;i<100;++i){cv::Point p(rng.uniform(200,320),rng.uniform(80,260));
   cv::circle(a,p,3,cv::Scalar(rng.uniform(90,255)),-1);}
 const cv::Rect2d roi(190,70,140,200);
 cv::Mat A=(cv::Mat_<double>(2,3)<<1,0,13,0,1,-8);
 cv::warpAffine(a,b,A,a.size());
 auto m=b54::followTowerBox(a,b,roi);
 assert(m&&std::abs(m->box.x-roi.x-13)<2&&std::abs(m->box.y-roi.y+8)<2);
 // A small top-block ROI must survive a camera pan larger than the old 0.35-box gate.
 cv::Mat small(360,640,CV_8UC1,cv::Scalar(20)),small_next;
 for(int i=0;i<100;++i){
   const cv::Point p(rng.uniform(280,312),rng.uniform(120,148));
   cv::circle(small,p,1,cv::Scalar(rng.uniform(90,255)),-1);
 }
 const cv::Rect2d small_roi(278,118,36,32);
 const cv::Mat pan=(cv::Mat_<double>(2,3)<<1,0,15,0,1,-5);
 cv::warpAffine(small,small_next,pan,small.size());
 const auto small_flow=b54::followTowerBox(small,small_next,small_roi);
 assert(small_flow&&std::abs(small_flow->box.x-small_roi.x-15)<2&&
   std::abs(small_flow->box.y-small_roi.y+5)<2);
 cv::Mat blank(a.size(),a.type(),cv::Scalar(20));
 assert(!b54::followTowerBox(blank,b,roi));
 assert(!b54::followTowerBox(a,blank,roi));
 cv::Mat scene(360,640,CV_8UC1,cv::Scalar(18)),scene_next;
 for(int i=0;i<650;++i){const cv::Point p(rng.uniform(8,632),rng.uniform(8,352));cv::circle(scene,p,2,cv::Scalar(rng.uniform(90,255)),-1);}
 const cv::Rect2d flat_object(275,145,42,38);cv::rectangle(scene,flat_object,cv::Scalar(130),-1);
 const cv::Mat camera_pan=(cv::Mat_<double>(2,3)<<1,0,22,0,1,-9);cv::warpAffine(scene,scene_next,camera_pan,scene.size());
 const auto camera=b54::estimateTowerCameraMotion(scene,scene_next,{flat_object});
 assert(camera&&camera->inliers>=30&&camera->inlier_ratio>=.18);
 const auto predicted=b54::transformTowerBox(*camera,flat_object,scene.size());
 assert(predicted&&std::abs(predicted->box.x-flat_object.x-22)<2&&std::abs(predicted->box.y-flat_object.y+9)<2);
 cv::Mat rgb0(720,1280,CV_8UC1,cv::Scalar(12)),rgb1(720,1280,CV_8UC1,cv::Scalar(12));
 cv::Mat dep0(720,1280,CV_16UC1,cv::Scalar(0)),dep1(720,1280,CV_16UC1,cv::Scalar(0));
 const cv::Mat K=(cv::Mat_<double>(3,3)<<632.8,0,629.3,0,632.1,376.1,0,0,1),D=cv::Mat::zeros(1,5,CV_64F);
 const cv::Mat Rvec=(cv::Mat_<double>(3,1)<<.012,-.028,.006);cv::Mat Rmat;cv::Rodrigues(Rvec,Rmat);
 const cv::Matx33d R(Rmat.at<double>(0,0),Rmat.at<double>(0,1),Rmat.at<double>(0,2),
   Rmat.at<double>(1,0),Rmat.at<double>(1,1),Rmat.at<double>(1,2),
   Rmat.at<double>(2,0),Rmat.at<double>(2,1),Rmat.at<double>(2,2));
 const cv::Vec3d trans(.012,-.006,.018);cv::RNG cloud_rng(4412);
 for(int i=0;i<700;++i){
   const cv::Point3d X(cloud_rng.uniform(-1.25,1.25),cloud_rng.uniform(-.68,.68),cloud_rng.uniform(2.0,3.8));
   const cv::Vec3d Y=R*cv::Vec3d(X.x,X.y,X.z)+trans;if(Y[2]<=.5)continue;
   const auto draw=[&](const cv::Point3d& point,cv::Mat& image,cv::Mat& depth,int intensity){
     const double u=K.at<double>(0,0)*point.x/point.z+K.at<double>(0,2),v=K.at<double>(1,1)*point.y/point.z+K.at<double>(1,2);
     const cv::Point at(int(std::lround(u)),int(std::lround(v)));if(at.x<5||at.y<5||at.x>=image.cols-5||at.y>=image.rows-5)return;
     cv::circle(image,at,3,cv::Scalar(intensity),-1);cv::circle(depth,at,3,cv::Scalar(int(std::lround(point.z*1000.))),-1);
   };
   const int intensity=cloud_rng.uniform(100,255);draw(X,rgb0,dep0,intensity);draw(cv::Point3d(Y[0],Y[1],Y[2]),rgb1,dep1,intensity);
 }
 const auto vo=b54::estimateTowerRgbdMotion(rgb0,rgb1,dep0,dep1,K,D);
 assert(vo&&vo->inliers>=30&&vo->inlier_ratio>=.25&&vo->rms<.035);
 assert(cv::norm(vo->translation-trans)<.025&&vo->rotation_deg<3.0);
 nvwa::PreviewDisplayKalman box_filter;
 nvwa::DisplayBoxSample first;first.box={100,100,150,150};first.cls=0;first.score=.95;first.valid=true;
 const auto first_track=box_filter.update({first},1000000000LL,false);
 nvwa::DisplayBoxSample second=first;second.box={122,91,172,141};
 nvwa::DisplayCameraMotion display_motion;display_motion.valid=true;display_motion.affine={{1.,0.,22.,0.,1.,-9.}};
 const auto second_track=box_filter.update({second},1033333333LL,false,display_motion);
 assert(first_track.size()==1&&second_track.size()==1&&first_track[0].id==second_track[0].id&&second_track[0].continued);
 std::cout<<"PASS RGB-D camera motion and display association\n";
}
