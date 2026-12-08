#include <nvwa_common/b128_metric_rect.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  const cv::Mat K=(cv::Mat_<double>(3,3)<<900.,0.,640.,0.,900.,360.,0.,0.,1.);
  const cv::Mat D;
  for(double edge:{.20,.35}){
    const double z=2.6,h=edge*.5;
    const Eigen::Vector3d x(std::cos(.23),std::sin(.23),0.);
    const Eigen::Vector3d y(-std::sin(.23),std::cos(.23),0.);
    std::vector<Eigen::Vector3d> cloud;
    for(int i=0;i<20;++i)for(int j=0;j<20;++j){
      Eigen::Vector3d p=Eigen::Vector3d(0.,0.,z)+x*(-h+edge*i/19.)+y*(-h+edge*j/19.);
      p.z()+=.003*std::sin(i*5+j*3);cloud.push_back(p);
    }
    MeasuredCuboid m;PlaneFit plane;plane.normal=Eigen::Vector3d(0.,0.,-1.);
    plane.offset=z;plane.rmse=.003;plane.inliers.resize(cloud.size());
    std::iota(plane.inliers.begin(),plane.inliers.end(),0);m.planes.push_back(plane);
    LocalCube gt;gt.center=Eigen::Vector3d(0.,0.,z+h);gt.edge=edge;
    gt.axes.col(0)=x;gt.axes.col(1)=y;gt.axes.col(2)=Eigen::Vector3d::UnitZ();
    std::vector<cv::Point3d> xyz;for(const auto& q:gt.vertices())xyz.emplace_back(q.x(),q.y(),q.z());
    std::vector<cv::Point2d> px;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,px);
    std::vector<cv::Point> poly,hull;for(const auto& q:px)poly.emplace_back(cvRound(q.x),cvRound(q.y));
    cv::convexHull(poly,hull);
    cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);cv::fillConvexPoly(mask,hull,cv::Scalar(1));
    auto r=b128MetricRect(m,cloud,mask,K,D,false);
    assert(r.cube&&r.cube->inferred&&r.cube->size_status==CadSizeStatus::NOT_MEASURED);
    assert(std::abs(r.cube->edge-edge)<.001&&(r.cube->center-gt.center).norm()<.02);
    assert(r.mask_iou>=.82&&r.cloud_coverage>=.85);
    assert(!b128MetricRect(m,cloud,cv::Mat::zeros(mask.size(),mask.type()),K,D,false).cube);
    cv::Mat merged=mask.clone();cv::rectangle(merged,{700,300},{850,420},cv::Scalar(1),cv::FILLED);
    assert(!b128MetricRect(m,cloud,merged,K,D,false).cube);
    if(edge<.25)assert(!b128MetricRect(m,cloud,mask,K,D,true).cube);
    auto near=cloud;for(auto& q:near)q.z()-=1.;
    assert(!b128MetricRect(m,near,mask,K,D,false).cube);
    auto bad=cloud;for(size_t i=0;i<bad.size()/2;++i)bad[i].z()+=.30;
    assert(!b128MetricRect(m,bad,mask,K,D,false).cube);
  }
  std::cout<<"PASS B128 metric-plane rectangle preview fixtures\n";
}
