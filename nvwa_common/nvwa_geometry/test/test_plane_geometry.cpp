#include <nvwa_geometry/plane_geometry.hpp>
#include <cassert>
#include <cmath>
#include <iostream>
#include <random>
int main() {
  std::mt19937 gen(100);
  std::normal_distribution<double> noise(0.0,0.0004);
  std::vector<Eigen::Vector3d> points;
  for(int i=0;i<18;++i)for(int j=0;j<18;++j){
    double x=.02*i,y=.02*j;
    points.push_back({x,y,1.0+noise(gen)});         // horizontal
    points.push_back({.5+noise(gen),x,y});         // vertical X
    points.push_back({x,.6+noise(gen),y});         // vertical Y
  }
  auto fits=nvwa::geometry::extractPlanes(points,3,.003,200);
  assert(fits.size()==3);
  for(const auto& p:fits) {
    assert(p.rmse<.002);
    assert(p.inliers.size()>=200);
  }
  int bestX=-1,bestY=-1,bestZ=-1;
  for(int i=0;i<3;++i){
    auto a=fits[i].normal.cwiseAbs();
    if(a[0]>0.99)bestX=i;
    if(a[1]>0.99)bestY=i;
    if(a[2]>0.99)bestZ=i;
  }
  assert(bestX>=0 && bestY>=0 && bestZ>=0);
  auto xy=nvwa::geometry::planeIntersection(fits[bestX],fits[bestY]);
  auto yz=nvwa::geometry::planeIntersection(fits[bestY],fits[bestZ]);
  assert(xy && yz);
  auto corner=nvwa::geometry::intersectLines(*xy,*yz,.01);
  assert(corner);
  assert((*corner-Eigen::Vector3d(.5,.6,1.)).norm()<.006);
  assert(!nvwa::geometry::planeIntersection(fits[bestZ],fits[bestZ]));
  std::cout<<"RGB-D synthetic plane/line/corner tests passed\n";
}
