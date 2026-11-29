#include <nvwa_common/local_top_flip.hpp>
#include <cassert>
#include <iostream>
#include <limits>
using namespace nvwa;
int main(){
 const Eigen::Vector3d x(1,0,0),y(0,1,0),z(0,0,1);
 const Eigen::Matrix3d I=Eigen::Matrix3d::Identity();
 for(bool red:{false,true}){
  const Eigen::Vector3d n=red?z:Eigen::Vector3d(-z);
  auto p=localTopFlip(n,z,red,red?0:2,&I,x);
  assert(p.action=="KEEP"&&p.options.size()==1&&p.options[0].degrees==0);
  p=localTopFlip(-n,z,red,red?2:0,&I,x);
  assert(p.action=="HALF_TURN"&&p.options.size()==4);
  assert(p.options[0].axis.isApprox(x));
  for(const auto& a:p.options){
   assert(std::abs(a.axis.dot(z))<1e-8&&a.degrees==180);
   assert((Eigen::AngleAxisd(a.degrees*3.141592653589793/180.,a.axis)*(-z)).isApprox(z,1e-8));
  }
  assert(localTopFlip(-n,z,red,red?2:0,nullptr,x).options.empty());
  for(const Eigen::Vector3d& side:std::vector<Eigen::Vector3d>{x,-x,y,-y,(x+y).normalized()}){
   Eigen::Vector3d color_axis=(red?1.:-1.)*side;
   p=localTopFlip(color_axis,z,red,1,nullptr,x);
   assert(p.action=="QUARTER_TURN"&&p.options.size()==1);
   const auto& a=p.options[0];
   assert(std::abs(a.degrees-90)<1e-8&&a.axis.isApprox(side.cross(z)));
   assert((Eigen::AngleAxisd(a.degrees*3.141592653589793/180.,a.axis)*side).isApprox(z,1e-8));
  }
 }
 // Signed motion of the old upper face is opposite the target-facing side
 // for a quarter turn; axis always follows right-hand convention.
 for(const Eigen::Vector3d& side:std::vector<Eigen::Vector3d>{x,-x,y,-y,(x+y).normalized()}){
  auto p=localTopFlip(side,z,true,1,&I,x);
  assert(p.options.size()==1);
  assert(p.options.front().upper_motion.isApprox(-side,1e-8));
 }
 assert(flipHorizontalDirection(x)=="FORWARD");
 assert(flipHorizontalDirection(-x)=="BACK");
 assert(flipHorizontalDirection(y)=="LEFT");
 assert(flipHorizontalDirection(-y)=="RIGHT");
 assert(flipHorizontalDirection(x+y)=="FRONT_LEFT");
 assert(flipHorizontalDirection(-x-y)=="REAR_RIGHT");
 assert(flipHorizontalDirection(z)=="NONE");
 assert(localTopFlip((z+.15*x).normalized(),z,true,0,&I,x).action=="UNKNOWN");
 // A real yaw offset must not be quantized into a vehicle axis.
 const Eigen::Matrix3d yaw=Eigen::AngleAxisd(.37,z).toRotationMatrix();
 auto p=localTopFlip(-z,z,true,2,&yaw,y);
 assert(p.options.size()==4&&std::abs(p.options[0].axis.dot(y))>.9);
 for(const auto& a:p.options)assert(std::abs(a.axis.dot(yaw.col(0)))>.99999||std::abs(a.axis.dot(yaw.col(1)))>.99999);
 // Optical x right, y down, z forward -> REP103 level base.
 Eigen::Matrix3d R;R<<0,0,1,-1,0,0,0,-1,0;
 p=localTopFlip(R*x,R*(-y),true,1,nullptr,x);
 assert(p.options.size()==1&&p.options[0].axis.isApprox(-x));
 assert(localTopFlip(x,z,true,0,&I,x).options.empty());
 assert(localTopFlip(Eigen::Vector3d::Zero(),z,true,1,&I,x).options.empty());
 assert(localTopFlip((x+.2*z).normalized(),z,true,1,&I,x).options.empty());
 assert(localTopFlip(Eigen::Vector3d(std::numeric_limits<double>::quiet_NaN(),0,1),z,true,0,&I,x).options.empty());
 std::cout<<"PASS shortest local flip fixtures\n";
}
