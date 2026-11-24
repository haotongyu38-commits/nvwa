#include <nvwa_inference/rgbd.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
int main() {
  nvwa::inference::DepthFrame depth;
  depth.width=80;depth.height=60;
  depth.meters.assign(depth.width*depth.height,2.4f);
  // Central front-facing cuboid patch, much closer than background.
  for(int y=20;y<40;++y)for(int x=25;x<55;++x)
    depth.meters[size_t(y)*depth.width+size_t(x)]=1.2f;
  nvwa::inference::CameraIntrinsics K{80,80,40,30};
  nvwa::inference::PixelRoi roi{20,15,40,35};
  auto cloud=nvwa::inference::extractForegroundRoi(depth,K,roi,.1,4,.20,.04,1);
  assert(cloud.accepted>200);
  assert(std::abs(cloud.foreground_depth_m-1.2)<1e-4);
  for(const auto& p:cloud.points_camera)assert(std::abs(p.z()-1.2)<1e-4);
  assert(std::abs(nvwa::inference::backprojectDepth(40,30,1.2,K).x())<1e-9);
  std::cout<<"Aligned-depth foreground extraction tests passed\n";
}
