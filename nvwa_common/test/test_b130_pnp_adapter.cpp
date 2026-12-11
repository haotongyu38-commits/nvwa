#include <nvwa_common/b130_pnp_preview.hpp>
#include <cassert>
#include <iostream>
int main(){
 using namespace nvwa;
 const cv::Mat K=(cv::Mat_<double>(3,3)<<633.,0.,320.,0.,633.,240.,0.,0.,1.);
 const cv::Mat D;
 const auto model=b123::indexedModel(.35,0);
 std::vector<cv::Point2d> uv;
 cv::projectPoints(model,cv::Vec3d(),cv::Vec3d(0.,0.,2.),K,D,uv);
 std::vector<cv::Point> pixels,hull;for(auto p:uv)pixels.emplace_back(cvRound(p.x),cvRound(p.y));
 cv::convexHull(pixels,hull);
 cv::Mat mask=cv::Mat::zeros(480,640,CV_8UC1);
 cv::fillConvexPoly(mask,hull,cv::Scalar(255));
 cv::Mat hsv(480,640,CV_8UC3,cv::Scalar(0,220,180));
 std::vector<Eigen::Vector3d> cloud;
 MeasuredCuboid measured;PlaneFit p;p.normal=Eigen::Vector3d(0.,0.,-1.);p.offset=1.825;p.rmse=0.;
 for(int i=0;i<25;++i)for(int j=0;j<25;++j){
   p.inliers.push_back(cloud.size());cloud.emplace_back(-.17+.34*i/24.,-.17+.34*j/24.,1.825);
 }
 measured.planes.push_back(p);
 PoseBox pose;pose.class_id=0;pose.score=.99f;
 const auto box=cv::boundingRect(hull);pose.x1=box.x;pose.y1=box.y;pose.x2=box.x+box.width;pose.y2=box.y+box.height;
 for(int i=0;i<8;++i)pose.keypoints[i]={float(uv[i].x),float(uv[i].y),i<4?.99f:0.f};
 auto fit=b130_pnp::recover(pose,0,cloud,measured,mask,hsv,K,D,640,480,1.,1.,[]{return true;});
 assert(fit.cube&&fit.volume&&fit.partial&&fit.used==4);
 assert(fit.cube->inferred&&fit.cube->size_status==CadSizeStatus::NOT_MEASURED);
 assert((fit.cube->center-Eigen::Vector3d(0.,0.,2.)).norm()<.02);
 pose.keypoints[3].confidence=0.f;
 auto three=b130_pnp::recover(pose,0,cloud,measured,mask,hsv,K,D,640,480,1.,1.,[]{return true;});
 assert(three.used==3&&three.roots>0);
 // Multiple AP3P roots are legal. The validator must either recover
 // the current supported cube or explicitly reject a distinct ambiguity.
 assert(three.cube||std::string(three.reason)=="DISTINCT_ROOT_AMBIGUOUS");
 if(three.cube)assert((three.cube->center-Eigen::Vector3d(0.,0.,2.)).norm()<.04);
 pose.keypoints[2].confidence=0.f;
 assert(!b130_pnp::recover(pose,0,cloud,measured,mask,hsv,K,D,640,480,1.,1.,[]{return true;}).cube);
 pose.keypoints[2].confidence=.99f;pose.keypoints[3].confidence=.99f;
 auto behind=cloud;for(auto& x:behind)x.z()+=.5;
 MeasuredCuboid empty;
 assert(!b130_pnp::recover(pose,0,behind,empty,mask,hsv,K,D,640,480,1.,1.,[]{return true;}).cube);
 hsv.setTo(cv::Scalar(110,220,180));
 assert(!b130_pnp::recover(pose,0,cloud,measured,mask,hsv,K,D,640,480,1.,1.,[]{return true;}).cube);
 assert(!b130_pnp::recover(pose,0,cloud,measured,mask,hsv,K,D,640,480,1.,1.,[]{return false;}).cube);
 std::cout<<"PASS B130 PnP adapter: 4/3 points, wrong depth/color, budget and display-only\n";
}
