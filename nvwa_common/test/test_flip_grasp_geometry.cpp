#include <nvwa_common/flip_grasp_geometry.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  Eigen::Isometry3d p=Eigen::Isometry3d::Identity();p.translation().z()=.7;
  FlipCandidate flip{Eigen::Vector3d::UnitX(),3.141592653589793};
  FlipGraspConfig c;c.support_z_m=.7;c.max_jaw_opening_m=.24;c.min_jaw_opening_m=.1;
  c.jaw_approach_margin_m=.01;c.rotating_envelope_radius_m=.2;c.clearance_m=.02;c.max_lift_m=.2;
  c.workspace.min=Eigen::Vector3d(-1,-1,0);c.workspace.max=Eigen::Vector3d(1,1,2);
  assert(!screenFlipGrasp(p,flip,c).feasible);
  c.measured_config=true;
  auto a=screenFlipGrasp(p,flip,c);
  assert(a.feasible&&std::abs(a.required_lift_m-.12)<1e-8);
  assert(std::abs((a.contact_a_map-a.contact_b_map).norm()-.2)<1e-8);
  c.max_lift_m=.1;assert(!screenFlipGrasp(p,flip,c).feasible);c.max_lift_m=.2;
  c.max_jaw_opening_m=.21;assert(!screenFlipGrasp(p,flip,c).feasible);c.max_jaw_opening_m=.24;
  c.obstacles.push_back({Eigen::Vector3d(.1,-.1,.8),Eigen::Vector3d(.3,.1,1.1)});
  assert(!screenFlipGrasp(p,flip,c).feasible);c.obstacles.clear();
  c.workspace.max.z()=1.1;assert(!screenFlipGrasp(p,flip,c).feasible);c.workspace.max.z()=2;
  flip.axis_map=Eigen::Vector3d(1,1,0).normalized();assert(!screenFlipGrasp(p,flip,c).feasible);
  flip.axis_map=Eigen::Vector3d::UnitX();c.support_z_m=.5;assert(!screenFlipGrasp(p,flip,c).feasible);
}
