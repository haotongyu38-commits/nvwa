#include <nvwa_geometry/geometry.hpp>
#include <nvwa_geometry/corner_matcher.hpp>
#include <cassert>
#include <iostream>
int main() {
  const auto cad=nvwa::geometry::cuboidCorners(.35);
  nvwa::geometry::CameraIntrinsics K{700,700,640,360};
  Eigen::Isometry3d truth=Eigen::Isometry3d::Identity();
  truth.translation()=Eigen::Vector3d(.05,-.04,1.5);
  std::array<Eigen::Vector2d,8> keypoints;
  std::array<double,8> confidence{};
  for(int j=0;j<8;++j) {
    Eigen::Vector3d p=truth*cad[j];
    keypoints[j]={K.fx*p.x()/p.z()+K.cx,K.fy*p.y()/p.z()+K.cy};
    confidence[j]=1.0;
  }
  std::vector<Eigen::Vector3d> detected{truth*cad[6],truth*cad[0],truth*cad[3],truth*cad[5]};
  auto match=nvwa::geometry::associateCorners(detected,cad,keypoints,confidence,K,truth,.02,5);
  assert(match.valid && match.pairs.size()==4);
  assert(match.pairs[0].model_index==6);
  assert(match.pairs[1].model_index==0);
  assert(match.pairs[2].model_index==3);
  assert(match.pairs[3].model_index==5);
  detected[0].x()+=.4;
  assert(!nvwa::geometry::associateCorners(detected,cad,keypoints,confidence,K,truth,.02,5).valid);
  std::cout<<"One-to-one corner association tests passed\n";
}
