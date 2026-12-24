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
static void independentYaw(){
  const V up{0,-1,0};
  const auto axis=[&](double a){V x{std::cos(a),0,std::sin(a)};return Ax{x,cross(up,x),up};};
  const auto lo=axis(-.61),hi=axis(-.17);
  const auto l=local({0,.175,2.8},lo),u=local({0,-.175,2.8},hi);
  Scene scene;std::vector<unsigned char> labels;
  for(int y=-33;y<=33;++y)for(int x=-33;x<=33;++x){
    V ray{x*.005,y*.005,1.};
    double t0=first(local(ray,lo),l),t1=first(local(ray,hi),u);
    double z=std::min(t0,t1);bool hit=std::isfinite(z);
    scene.rays.push_back({ray,hit?z:4.,hit,hit,x+33,y+33});
    if(hit&&x%2==0){scene.cloud.push_back(mul(ray,z));labels.push_back(t0<=t1?0:1);}
  }
  auto attempt=[&](bool accept){
    return solveStack(scene.cloud,{{0,0,1}},up,scene.rays,[]{return true;},6,
      [=](const Fit& f,const Evidence&){return f.separate&&accept;},labels,{},true);
  };
  const auto sol=attempt(true);
  require(sol.evidence.valid&&sol.fit.separate,"different yaw not recovered");
  require(sol.tried<=3,"independent yaw must run before the shared-axis retry list");
  require(dot(sol.fit.axes[0],sol.fit.upper_axes[0])<.98,"angles collapsed");
  require(!attempt(false).evidence.valid,"separate yaw bypassed veto");
  for(auto& r:scene.rays)r.material=false;
  require(!attempt(true).evidence.valid,"separate yaw bypassed material");
}
static void measuredPairSeed(){
  const auto scene=synthetic(2.2,.03);
  const Ax axes{{{1,0,0},{0,0,1},{0,-1,0}}};
  Fit seed;
  seed.valid=true;
  seed.reason="CURRENT_MEASURED_PAIR";
  seed.axes=axes;
  seed.upper_axes=axes;
  seed.separate=true;
  seed.c=scene.centers;
  const auto pass=[](){return true;};
  const auto direct=solveStack(scene.cloud,scene.normals,{0,-1,0},scene.rays,pass,
    6,AcceptAnyFit{},{},{},false,&seed);
  require(direct.evidence.valid&&direct.tried==1&&
    std::string(direct.reason)=="CURRENT_MEASURED_PAIR","current measured pair should verify without refit");
  const auto reject=solveStack(scene.cloud,scene.normals,{0,-1,0},scene.rays,pass,6,
    [](const Fit&,const Evidence&){return false;},{},{},false,&seed);
  require(!reject.evidence.valid,"measured seed bypassed the consumer check");

  auto shifted=seed;
  shifted.c[0][0]+=.6;
  const auto retry=solveStack(scene.cloud,scene.normals,{0,-1,0},scene.rays,pass,
    6,AcceptAnyFit{},{},{},false,&shifted);
  require(retry.evidence.valid&&retry.tried>1&&
    std::string(retry.reason)!="CURRENT_MEASURED_PAIR","a contradicted seed must fall back to fitting");

  auto no_material=scene.rays;
  for(auto& r:no_material)r.material=false;
  require(!solveStack(scene.cloud,scene.normals,{0,-1,0},no_material,pass,
    6,AcceptAnyFit{},{},{},false,&seed).evidence.valid,"seed bypassed current depth/material validation");
  require(!solveStack(scene.cloud,scene.normals,{0,-1,0},scene.rays,[]{return false;},
    6,AcceptAnyFit{},{},{},false,&seed).evidence.valid,"seed bypassed budget");
}
static void lowerRegistration(){
  const auto scene=synthetic(2.8,.045);
  const Ax axes{{{1,0,0},{0,0,1},{0,-1,0}}};
  const auto middle=optical(scene.centers[1],axes);
  std::vector<V> lower;
  for(const auto& ray:scene.rays){
    const auto direction=local(ray.direction,axes);
    if(ray.x%2==0&&first(direction,scene.centers[0])<first(direction,scene.centers[1]))
      lower.push_back(mul(ray.direction,ray.z));
  }
  const auto pass=[](){return true;};
  const auto fit=fitBelowAnchor(lower,axes,middle,pass);
  require(fit.valid&&fit.c[1]==scene.centers[1],"lower registration must keep the measured middle fixed");
  require(std::abs(fit.c[0][1]-scene.centers[0][1])<.012,"current lower rays must correct the initial depth");
  require(validate(fit,scene.rays).valid,"registered lower must explain independent rays");
  require(!fitBelowAnchor({},axes,middle,pass).valid,"the middle alone cannot measure the lower");
  require(!fitBelowAnchor(lower,axes,middle,[]{return false;}).valid,"registration bypassed budget");
  auto empty_lower=scene.rays;
  for(auto& ray:empty_lower){
    const auto direction=local(ray.direction,axes);
    if(first(direction,scene.centers[0])<first(direction,scene.centers[1])){
      ray.z=4.;
      ray.mask=false;
    }
  }
  require(!validate(fit,empty_lower).valid,"independent free-space evidence must veto predicted lower");
}
int main(int argc,char**argv){try{
 measuredPairSeed();
 lowerRegistration();
 independentYaw();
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
