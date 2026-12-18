#include <nvwa_common/b130_stack_core.hpp>
#include <chrono>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
using namespace nvwa::b130_stack;
using Clock=std::chrono::steady_clock;
static void require(bool x,const std::string& msg){if(!x)throw std::runtime_error(msg);}
struct Scene {std::vector<V> cloud,normals;std::vector<Ray> rays;std::array<V,2> centers;};
static Scene synthetic(double z,double shift){
 Scene s;Ax axes{{{1,0,0},{0,0,1},{0,-1,0}}};s.normals={{0,0,-1},{1,0,0}};s.centers={V{-.04,z,-.18},V{-.04,z+shift,.17}};
 // Sample a fixed angular ROI containing the whole model and background.
 for(int y=0;y<70;++y)for(int x=0;x<70;++x){V r{-.32+.64*x/69.,-.35+.70*y/69.,1.};V d=local(r,axes);double t=std::min(first(d,s.centers[0]),first(d,s.centers[1]));bool hit=std::isfinite(t);s.rays.push_back({r,hit?t:4.,hit,hit,x,y});if(hit)s.cloud.push_back(mul(r,t));}
 if(s.cloud.size()>1000){auto all=s.cloud;s.cloud.clear();for(size_t i=0;i<1000;++i)s.cloud.push_back(all[i*all.size()/1000]);}
 return s;
}
static void checkLabeledFit(double range,double yaw_deg,double pitch_deg){
  const double yaw=yaw_deg*3.141592653589793/180.;
  const double pitch=pitch_deg*3.141592653589793/180.;
  const V up{0.,-std::cos(pitch),std::sin(pitch)};
  const V horizontal{1.,0.,0.};
  const V side=cross(up,horizontal);
  const V x=add(mul(horizontal,std::cos(yaw)),mul(side,std::sin(yaw)));
  const Ax axes{{x,cross(up,x),up}};
  const V midpoint=local({0.,0.,range},axes);
  const std::array<V,2> center{{sub(midpoint,{0.,0.,h}),add(midpoint,{.040,0.,h})}};
  Scene scene;
  std::vector<unsigned char> labels;
  for(int y=0;y<70;++y)for(int x=0;x<70;++x){
    const V ray{-.34+.68*x/69.,-.40+.80*y/69.,1.};
    const V local_ray=local(ray,axes);
    const double lower=first(local_ray,center[0]),upper=first(local_ray,center[1]);
    const double near=std::min(lower,upper);
    const bool hit=std::isfinite(near);
    scene.rays.push_back({ray,hit?near:4.,hit,hit,x,y});
    if(hit){scene.cloud.push_back(mul(ray,near));labels.push_back(lower<=upper?0:1);}
  }
  const auto fitted=fit(scene.cloud,axes,[]{return true;},labels);
  require(validate(fitted,scene.rays).valid,"labeled geometry failed at range/yaw");
  for(auto& label:labels)label=1-label;
  require(!fit(scene.cloud,axes,[]{return true;},labels).valid,"inverted layer observations passed");
}
static Solution run(const Scene& s){return solveStack(s.cloud,s.normals,{0,-1,0},s.rays,[]{return true;},6);}
int main(int argc,char**argv){try{
 for(double z:{1.3,1.8,2.2})for(double offset:{-.07,0.,.07}){auto s=synthetic(z,offset);auto r=run(s);require(r.evidence.valid,"stack synthetic "+std::to_string(z)+" "+std::to_string(offset)+" "+r.reason);for(int j=0;j<2;++j){auto expected=optical(s.centers[j],Ax{{{1,0,0},{0,0,1},{0,-1,0}}});auto found=optical(r.fit.c[j],r.fit.axes);auto d=sub(expected,found);require(std::sqrt(dot(d,d))<.045,"center error");}}
 for(double range:{1.6,2.3,3.0})for(double yaw:{-30.,0.,30.})checkLabeledFit(range,yaw,12.);
 auto s=synthetic(1.6,.07);auto a=s;for(auto& r:a.rays)r.material=false;require(!run(a).evidence.valid,"wrong material");a=s;for(auto& r:a.rays)if(r.mask)r.z+=.20;require(!run(a).evidence.valid,"free space");a=s;for(auto& r:a.rays)r.mask=false;require(!run(a).evidence.valid,"empty mask");a=s;a.cloud.clear();require(!run(a).evidence.valid,"empty cloud");require(!solveStack(s.cloud,s.normals,{0,-1,0},s.rays,[]{return false;}).evidence.valid,"budget");
 int evaluated=0;
 const auto recovered=solveStack(s.cloud,s.normals,{0,-1,0},s.rays,[]{return true;},6,
   [&](const Fit&,const Evidence& evidence){
     require(evidence.valid,"invalid aggregate passed to layer checks");
     return ++evaluated>=2;
   });
 require(recovered.evidence.valid&&evaluated==2,"continue after first candidate fails an independent gate");
 const auto all_rejected=solveStack(s.cloud,s.normals,{0,-1,0},s.rays,[]{return true;},6,
   [](const Fit&,const Evidence&){return false;});
 require(!all_rejected.evidence.valid,"rejected candidates must not escape the gate");
 // Pose proposals must still pass both the ray validation and consumer gate.
 const auto extra=axesCandidates(s.cloud,s.normals,{0,-1,0});
 require(solveStack(s.cloud,s.normals,{0,-1,0},s.rays,[]{return true;},0,AcceptAnyFit{},{},extra).tried==0,"zero trial limit");
 require(!solveStack(s.cloud,s.normals,{0,-1,0},s.rays,[]{return true;},6,
   [](const Fit&,const Evidence&){return false;},{},extra).evidence.valid,
   "pose candidates bypassed the independent validator");
 std::cout<<"PASS offset stacks, negative/budget cases and candidate retry\n";
 if(argc==2){std::ifstream in(argv[1]);require(bool(in),"fixture missing");int ncase=0;in>>ncase;require(ncase==12,"fixture count");for(int i=0;i<ncase;++i){std::string name;size_t n,nn,nr;in>>name>>n>>nn>>nr;require(n<=1600&&nn<=3&&nr<=5000,"fixture limits");Scene f;f.cloud.resize(n);f.normals.resize(nn);f.rays.resize(nr);for(auto& p:f.cloud)in>>p[0]>>p[1]>>p[2];for(auto& p:f.normals)in>>p[0]>>p[1]>>p[2];for(auto& r:f.rays)in>>r.direction[0]>>r.direction[1]>>r.direction[2]>>r.z>>r.mask>>r.material>>r.x>>r.y;require(bool(in),"fixture malformed");const auto begin=Clock::now();auto q=run(f);double ms=std::chrono::duration<double,std::milli>(Clock::now()-begin).count();std::cout<<name<<" "<<q.reason<<" iou="<<q.evidence.iou<<" support="<<q.evidence.support<<" free="<<q.evidence.free<<" trials="<<q.tried<<" core_ms="<<ms<<"\n";require(q.evidence.valid,name+" fixture failed");}std::cout<<"PASS 12/12 real RGB-D candidate fixtures\n";}
 return 0;}catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}}
