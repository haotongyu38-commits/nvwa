#include <nvwa_common/preview_geometry_kalman.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
 PreviewGeometryKalman f; LocalCube truth;truth.center={0.,0.,.8};truth.edge=.2;truth.coverage=.95;
 int64_t t=1000000000; auto step=[&](const LocalCube& q, uint64_t id=1){f.begin(t+=33333333);auto a=f.update(id,q);f.finish();return a;};
 for(int i=0;i<20;++i)step(truth);
 int rejected=0;
 for(int i=0;i<120;++i){auto q=truth;if(i%10==2||i%10==5||i%10==8){q.center.x()+=.08;q.axes=Eigen::AngleAxisd(.25,Eigen::Vector3d::UnitZ()).toRotationMatrix();}auto a=step(q);rejected+=a.pose_rejected;
 assert((a.shown.center-truth.center).norm()<1e-9); assert((a.shown.axes-truth.axes).norm()<1e-9);
 const Eigen::Vector3d va=q.center+q.axes*Eigen::Vector3d(-.1,-.1,-.1),vb=q.center+q.axes*Eigen::Vector3d(.1,-.1,-.1);
 auto edge=a.mapEdge(va,vb);assert((edge.first-(truth.center+Eigen::Vector3d(-.1,-.1,-.1))).norm()<1e-9); assert((edge.second-(truth.center+Eigen::Vector3d(.1,-.1,-.1))).norm()<1e-9);
 }
 assert(rejected==36);std::cout<<"rigid: 36/36 isolated translation/rotation outliers rejected; CAD edge endpoints consistent\n";
 auto moved=truth;moved.center.x()+=.08;auto a=step(moved);assert(a.pose_rejected);auto id=a.track_id;a=step(moved);assert(a.pose_rejected);a=step(moved);assert(!a.pose_rejected&&a.track_id==id&&(a.shown.center-moved.center).norm()<1e-9);
 std::cout<<"rigid: three consistent relocation frames accepted, identity kept\n";
 std::vector<Eigen::Vector3d> points;for(int i=0;i<11;++i)for(int j=0;j<11;++j)points.emplace_back(-.08+.016*i,-.08+.016*j,.70);
 auto raw=truth;raw.center.z()+=.004;auto tracked=trackRigidDepth(truth,raw,points);assert(tracked&&tracked->rms_mm<tracked->raw_rms_mm);std::cout<<"point-plane RMS "<<tracked->raw_rms_mm<<" -> "<<tracked->rms_mm<<" mm (synthetic exact plane)\n";
}
