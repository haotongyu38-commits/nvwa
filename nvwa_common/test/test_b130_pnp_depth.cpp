#include <nvwa_common/b130_pnp_depth.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa::b130_pnp;
int main(){Solid c;c.edge=.35;c.center={0.,0.,2.};std::vector<Eigen::Vector3d> p;
for(int i=0;i<25;++i)for(int j=0;j<25;++j)p.emplace_back(-.17+.34*i/24,-.17+.34*j/24,1.825);
auto e=evaluate(c,p);assert(e.valid&&e.span&&e.support>.99);
Solid q=c;q.center.z()+=.045;assert(!evaluate(q,p).valid);auto fixed=correct(q,p);assert((fixed.center-c.center).norm()<1e-8);assert(evaluate(fixed,p).valid);
auto bad=p;for(auto& x:bad)x.z()+=.09;assert(!evaluate(c,bad).valid);assert(evaluate(c,bad).foreign>.8);
bad=p;for(auto& x:bad)x.z()+=.5;assert(!evaluate(c,bad).valid);assert(evaluate(c,bad).free>.9);
bad=p;bad.resize(30);assert(!evaluate(c,bad).valid);q=c;q.axes(0,0)=-1;assert(!evaluate(q,p).valid);
assert(sameDraw({0,0,100,100},{3,2,102,98},2.,2.02));assert(!sameDraw({0,0,100,100},{0,0,100,100},2.,2.2));assert(!sameDraw({0,0,100,100},{0,100,100,200},2.,2.));assert(!sameDraw({0,0,100,200},{0,0,100,100},2.,2.));
q=c;q.axes=Eigen::AngleAxisd(.16,Eigen::Vector3d::UnitX()).toRotationMatrix();q.center.z()+=.05;
auto anchored=anchor(q,Eigen::Vector3d(0.,0.,-1.),1.825,p);
assert(evaluate(anchored,p).valid);assert((anchored.center-c.center).norm()<1e-8);
assert(evaluate(anchored,p).partial);
std::cout<<"PASS 17 depth, anchor and draw assertions\n";}
