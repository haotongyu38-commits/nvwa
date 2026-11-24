#include <nvwa_geometry/geometry.hpp>
#include <nvwa_geometry/pose_fusion.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
int main() {
  nvwa::geometry::CameraIntrinsics K{650,650,640,360};
  Eigen::Isometry3d truth=Eigen::Isometry3d::Identity();
  truth.linear()=Eigen::AngleAxisd(0.18,Eigen::Vector3d::UnitY()).toRotationMatrix();
  truth.translation()=Eigen::Vector3d(0.12,-0.06,1.50);
  std::vector<nvwa::geometry::CornerMeasurement> measurements;
  for(auto& P:nvwa::geometry::cuboidCorners(.35)) {
    auto cam=truth*P;
    nvwa::geometry::CornerMeasurement m;
    m.point_object=P;
    m.yolo_pixel=Eigen::Vector2d(K.fx*cam.x()/cam.z()+K.cx,
                                 K.fy*cam.y()/cam.z()+K.cy);
    m.depth_corner_camera=cam;
    // Different sensors have different units. Weight 3D sufficiently to contribute.
    m.weight_2d=1;
    m.weight_3d=1e5;
    measurements.push_back(m);
  }
  Eigen::Isometry3d guess=truth;
  guess.translation()+=(Eigen::Vector3d(0.025,-0.012,0.03));
  auto fit=nvwa::geometry::refinePose(measurements,K,guess);
  assert(fit.valid);
  assert((fit.camera_object.translation()-truth.translation()).norm()<1e-4);
  assert(fit.reprojection_rmse_px<1e-3);
  assert(fit.corner_rmse_m<1e-4);
  std::cout<<"Fused 2D / 3D pose refinement test passed\n";
}
