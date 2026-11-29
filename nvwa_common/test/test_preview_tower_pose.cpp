#include <nvwa_common/preview_front_face.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  const cv::Mat K=(cv::Mat_<double>(3,3)<<650,0,640,0,650,360,0,0,1);
  const cv::Mat D=cv::Mat::zeros(1,5,CV_64F);
  Eigen::Matrix3d R;R<<1,0,0,0,0,-1,0,1,0;
  const Eigen::Vector3d center(.10,.10,1.2);
  constexpr double edge=.35;
  const auto corners=cuboidCorners(edge);
  std::vector<cv::Point3d> xyz;
  for(const auto& v:corners){
    const Eigen::Vector3d p=R*(v-Eigen::Vector3d(0,0,edge*.5))+center;
    xyz.emplace_back(p.x(),p.y(),p.z());
  }
  std::vector<cv::Point2d> uv;
  cv::projectPoints(xyz,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),K,D,uv);
  std::array<TowerPoseKeypoint,8> kp{};
  for(int i:{0,1,5,4})kp[i]={uv[i].x,uv[i].y,.95};
  std::vector<Eigen::Vector3d> cloud;
  for(int i=0;i<31;++i)for(int j=0;j<31;++j){
    const Eigen::Vector3d local(edge*(i/30.-.5),-edge*.5,edge*(j/30.-.5));
    cloud.push_back(R*local+center);
  }
  const auto m=measureVisibleEdges(cloud);
  assert(m.plane_count==1&&m.single_face&&m.corners.empty());
  const auto recovered=previewFrontFaceCube(m,cloud,edge,kp,K,D,1280,720);
  assert(recovered&&(recovered->center-center).norm()<.005);
  assert(!previewFrontFaceCube(m,cloud,.20,kp,K,D,1280,720));
  const auto pose=previewTowerPose(recovered->center,recovered->axes,edge,kp,K,D,1280,720,true);
  assert(pose.valid&&pose.source=="DEPTH_PNP"&&pose.pnp_method=="IPPE_FACE");
  assert(pose.points==4&&pose.pnp_rms<.1&&pose.center_delta<.005);
  assert((pose.bottom-(center-R.col(2)*edge*.5)).norm()<.005);
  assert(std::abs(pose.roll)<.1&&std::abs(pose.pitch)<.1&&std::abs(pose.yaw)<.1);
  auto bad=kp;bad[0].confidence=0.;
  assert(!previewFrontFaceCube(m,cloud,edge,bad,K,D,1280,720));
  const auto missing=previewTowerPose(center,R,edge,bad,K,D,1280,720,true);
  assert(missing.valid&&missing.source=="DEPTH");
  std::vector<Eigen::Vector3d> partial;
  for(const auto& p:cloud)if(p.x()>center.x())partial.push_back(p);
  assert(!previewFrontFaceCube(measureVisibleEdges(partial),partial,edge,kp,K,D,1280,720));
  // Complete nonplanar correspondences take the original EPNP path.
  for(int i=0;i<8;++i)kp[i]={uv[i].x,uv[i].y,.95};
  auto full=previewTowerPose(center,R,edge,kp,K,D,1280,720,true);
  assert(full.valid&&full.source=="DEPTH_PNP"&&full.pnp_method=="EPNP");
  // Inconsistent depth and vision must not silently average.
  auto conflict=previewTowerPose(center+Eigen::Vector3d(0,0,.20),R,edge,kp,K,D,1280,720,true);
  assert(conflict.valid&&conflict.source=="DEPTH");
  std::cout<<"PASS front-face depth support, IPPE, EPNP, insufficient corners and conflict gates\n";
}
