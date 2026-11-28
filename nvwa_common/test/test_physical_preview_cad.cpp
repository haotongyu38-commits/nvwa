#include <nvwa_common/physical_cad.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static FaceOutline face(double w,double top,double bottom,double z){
  FaceOutline f;f.side_supported.fill(true);f.corner_supported.fill(true);
  f.corners={Eigen::Vector3d(-w/2,top,z),Eigen::Vector3d(w/2,top,z),
    Eigen::Vector3d(w/2,bottom,z),Eigen::Vector3d(-w/2,bottom,z)};
  return f;
}
static std::vector<Eigen::Vector3d> cloud(const FaceOutline& f){
  std::vector<Eigen::Vector3d> pts;
  for(int i=0;i<20;++i)for(int j=0;j<20;++j)
    pts.push_back(f.corners[0]+(f.corners[1]-f.corners[0])*(i/19.)+
      (f.corners[3]-f.corners[0])*(j/19.));
  return pts;
}
int main(){
  const Eigen::Vector3d up(0,-1,0);
  MeasuredCuboid m;m.outlines={face(.35,0,.35,1.)};
  auto q=fitLocalCube(m,cloud(m.outlines[0]),.35,false,up);
  assert(q&&!q->inferred&&q->coverage>.99);
  assert((q->center-Eigen::Vector3d(0,.175,1.175)).norm()<1e-9);
  auto vertices=q->vertices();
  assert(std::abs((vertices[1]-vertices[0]).norm()-.35)<1e-9);
  assert(!fitLocalCube(m,cloud(m.outlines[0]),.20,false,up));
  m.outlines={face(.35,.35,.47,1.)};
  auto low=fitLocalCube(m,cloud(m.outlines[0]),.35,true,up);
  assert(low&&low->inferred&&physicalLayerContact(*low,*q));
  assert(!fitLocalCube(m,cloud(m.outlines[0]),.35,false,up));
  m.outlines[0].side_supported[0]=false;
  assert(!fitLocalCube(m,cloud(m.outlines[0]),.35,true,up));
  m.outlines={face(.20,-.20,0,1.075)};
  auto top=fitLocalCube(m,cloud(m.outlines[0]),.20,false,up);
  assert(top&&physicalLayerContact(*q,*top));
  top->center.x()+=.4;assert(!physicalLayerContact(*q,*top));
  m.outlines={face(.35,0,.70,1.)};
  assert(!fitLocalCube(m,cloud(m.outlines[0]),.35,false,up));
  std::cout<<"PASS physical CAD and partial layer fixtures\n";
}
