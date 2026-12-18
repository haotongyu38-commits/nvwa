#include <nvwa_common/b132_plane_consensus.hpp>
#include <cassert>
#include <fstream>
#include <iostream>
using namespace nvwa;
int main(int argc,char** argv){
  // The seed's old inlier set misses half the current face. Reclassification
  // must use the original cloud and retain the same metric residual threshold.
  std::vector<Eigen::Vector3d> cloud;
  for(int y=0;y<20;++y)for(int x=0;x<20;++x)
    cloud.emplace_back((x-9.5)*.017,(y-9.5)*.017,2.+.001*((x+y)%3-1));
  PlaneFit seed;seed.normal=Eigen::Vector3d::UnitZ();seed.offset=-2.;
  for(size_t i=0;i<200;++i)seed.inliers.push_back(i);
  seed.rmse=.001;
  const auto refined=polishPlaneConsensus(cloud,seed,.006,40);
  assert(refined.inliers.size()==400&&refined.rmse<=.006);
  for(auto i:refined.inliers)assert(std::abs(signedDistance(refined,cloud[i]))<=.006);
  // A separate parallel surface must not be swallowed by the first plane.
  for(int y=0;y<10;++y)for(int x=0;x<20;++x)
    cloud.emplace_back((x-9.5)*.017,(y-4.5)*.017,2.10);
  const auto separate=polishPlaneConsensus(cloud,seed,.006,40);
  assert(separate.inliers.size()==400);
  const auto planes=extractPlanes(cloud,3,.006,40,120,true);
  assert(planes.size()==2);
  std::vector<bool> used(cloud.size(),false);
  for(const auto& plane:planes)for(auto i:plane.inliers){
    assert(!used[i]);used[i]=true;
    assert(std::abs(signedDistance(plane,cloud[i]))<=.006);
  }

  assert(!recoverRawBaseConsensus({},Eigen::Vector3d(0,-1,0)));
  // A 200 mm object remains a competing size, even if its plane is pristine.
  cloud.clear();
  for(int y=0;y<30;++y)for(int x=0;x<30;++x)
    cloud.emplace_back(-.10+.20*x/29.,-.10+.20*y/29.,1.8);
  assert(!recoverRawBaseConsensus(cloud,Eigen::Vector3d(0,-1,0)));
  if(argc==2){
    std::ifstream in(argv[1]);size_t n=0;in>>n;assert(in&&n>=80&&n<=1600);
    cloud.resize(n);for(auto& p:cloud)in>>p.x()>>p.y()>>p.z();assert(in);
    const auto original=measureVisibleEdges(cloud);
    assert(!fitLocalCube(original,cloud,.35,false,{0,-1,0}));
    const auto recovered=recoverRawBaseConsensus(cloud,{0,-1,0});
    assert(recovered&&!recovered->cube.inferred&&recovered->cube.coverage>=.78);
    assert(std::abs(recovered->cube.edge-.35)<1e-9);
    assert(!fitLocalCube(recovered->measured,cloud,.20,false,{0,-1,0}));
    std::cout<<"PASS captured frame 2149 blue raw-depth CAD recovery\n";
  }
  std::cout<<"PASS plane membership, separated surfaces and competing 200mm\n";
}
