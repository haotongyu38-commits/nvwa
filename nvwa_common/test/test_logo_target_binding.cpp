#include <nvwa_common/logo_target_binding.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  CameraIntrinsics K{500,500,320,240};DepthFrame d;d.width=640;d.height=480;d.meters.assign(640*480,1.);
  TargetCube c;c.index=5;c.class_id=0;c.camera_object.translation().z()=1;
  c.supported_faces=1u<<5;c.geometry_verified=true;
  const Eigen::Isometry3d map=Eigen::Isometry3d::Identity();
  Eigen::Vector3d center(0,0,1.175);LogoBox box{300,220,340,260};
  auto bind=[&](const std::vector<TargetCube>& v,const LogoBox& b=LogoBox{300,220,340,260}){
    return bindLogoTarget(v,b,d,K,map,0,center,.08);
  };
  auto ok=bind({c});assert(ok.index&&*ok.index==5&&ok.face==5);
  auto second=c;second.index=6;second.camera_object.translation().x()=.04;
  assert(!bind({c,second}).index);
  second.class_id=1;assert(!bind({c,second}).index);
  second.camera_object.translation().x()=.5;assert(bind({c,second}).index);
  assert(!bind({c},LogoBox{200,220,340,260}).index);
  auto bad=c;bad.supported_faces=1;assert(!bind({bad}).index);
  bad=c;bad.geometry_verified=false;assert(!bind({bad}).index);
  d.meters[240*640+320]=.8;assert(!bind({c}).index);
  d.meters[240*640+320]=1.;
  assert(!bindLogoTarget({c},box,d,K,map,0,center,.08,Eigen::Vector3d(.05,0,1.175)).index);
}
