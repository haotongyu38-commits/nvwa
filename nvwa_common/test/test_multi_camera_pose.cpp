#include <nvwa_common/multi_camera_pose.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  constexpr double edge=.35;
  Eigen::Isometry3d truth=Eigen::Isometry3d::Identity();truth.translation()=Eigen::Vector3d(.1,.05,1.2);
  std::array<CameraCubeEvidence,2> views;
  for(int i=0;i<2;++i){
    auto& v=views[i];v.K={600,600,320,240};v.map_camera.translation().x()=i*.25;
    Eigen::Isometry3d raw=truth;
    if(i){
      const Eigen::Vector3d center=truth*Eigen::Vector3d(0,0,edge/2);
      raw.linear()=Eigen::AngleAxisd(1.5707963267948966,Eigen::Vector3d::UnitY()).toRotationMatrix();
      raw.translation()=center-raw.linear()*Eigen::Vector3d(0,0,edge/2);
    }
    for(int j=0;j<8;++j){
      const Eigen::Vector3d p=raw*cuboidCorners(edge)[j],q=v.map_camera.inverse()*p;
      v.pixels[j]=Eigen::Vector2d(v.K.fx*q.x()/q.z()+v.K.cx,v.K.fy*q.y()/q.z()+v.K.cy);v.confidence[j]=.99;
      if(j==i)v.measured_map[j]=p;
    }
    v.map_object=raw;v.map_object.translation().x()+=.005;
  }
  auto result=jointCubePose(views,edge);
  assert(result.valid&&equivalentCubeGeometry(result.map_object,truth,edge,.001));
  assert(result.corner_count[0]==1&&result.corner_count[1]==1);
  auto missing=views;missing[1].measured_map={};assert(!jointCubePose(missing,edge).valid);
  auto mismatch=views;mismatch[1].map_object.translation().x()+=.1;assert(!jointCubePose(mismatch,edge).valid);
  auto bad=views;bad[1].pixels[4]->x()+=30;assert(!jointCubePose(bad,edge).valid);
  auto same=views;same[1].map_camera=same[0].map_camera;assert(!jointCubePose(same,edge).valid);
}
