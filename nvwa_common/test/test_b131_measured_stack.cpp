#include <nvwa_common/b131_measured_stack.hpp>
#include <nvwa_common/b131_far_face.hpp>
#include <cassert>
using namespace nvwa;
int main(){
  using V=Eigen::Vector3d;
  LocalCube a;a.center={0,.2,2};a.edge=.35;a.coverage=.9;
  a.axes=Eigen::AngleAxisd(.43,V::UnitX()).toRotationMatrix();
  const V up=-a.axes.col(1);
  LocalCube b=a;b.center+=.35*up;
  assert(!fitPreviewTowerModel({&a,&b,nullptr}));
  assert(b131::stackUp(a,b)->isApprox(up));
  assert(!b131::stackUp(b,a));
  std::vector<size_t> mates;std::vector<V> axes;
  b131::matchTiltedStacks({&a,&b},mates,axes);
  assert(mates[0]==1&&mates[1]==0);
  b131::matchTiltedStacks({&a,&b,&b},mates,axes);
  assert(mates[0]==3&&mates[1]==3&&mates[2]==3);
  b131::matchTiltedStacks({&a,nullptr},mates,axes);
  assert(mates[0]==2&&mates[1]==2);
  // The same stack with camera roll must give the same local contact result
  // when the level estimate is expressed in the current optical frame.
  const Eigen::Matrix3d roll=Eigen::AngleAxisd(.93,V::UnitZ()).toRotationMatrix();
  const V rolled_reference=roll*V(0,-1,0);
  auto rotated_a=a,rotated_b=b;
  for(auto* cube:{&rotated_a,&rotated_b}){
    cube->center=roll*cube->center;cube->axes=roll*cube->axes;
  }
  b131::matchTiltedStacks({&rotated_a,&rotated_b},mates,axes,rolled_reference);
  assert(mates[0]==1&&mates[1]==0&&axes[0].isApprox(roll*up));
  assert(b131::assumedStackGravity("VISUAL_ODOM_INITIAL_LEVEL"));
  assert(b131::assumedStackGravity("VISUAL_ODOM_INITIAL_LEVEL_HELD"));
  assert(!b131::assumedStackGravity("ODOM_Z_UP"));
  auto bad=b;bad.center.x()+=.06;assert(!b131::stackUp(a,bad));
  bad=b;bad.inferred=true;assert(!b131::stackUp(a,bad));
  bad=b;bad.edge=.20;assert(!b131::stackUp(a,bad));
  bad=b;bad.axes.setIdentity();assert(!b131::stackUp(a,bad));
  MeasuredCuboid m;FaceOutline face{};
  face.corners={V(-.175,-.175,2.3),V(.175,-.175,2.3),V(.175,.175,2.3),V(-.175,.175,2.3)};
  face.side_supported.fill(true);face.corner_supported.fill(true);
  m.outlines.push_back(face);
  std::vector<V> points;
  for(int i=0;i<20;++i)for(int j=0;j<20;++j)
    points.emplace_back(.017*(i-9.5),.017*(j-9.5),2.3+((i+j)%5-2)*.011);
  assert(!fitLocalCube(m,points,.35,false,{0,-1,0}));
  assert(b131::farFace(m,points,{0,-1,0}));
  m.outlines[0].side_supported.fill(false);
  assert(!b131::farFace(m,points,{0,-1,0}));
  m.outlines[0]=face;
  for(int i=0;i<80;++i)points[i].z()+=.2;
  assert(!b131::farFace(m,points,{0,-1,0}));
}
