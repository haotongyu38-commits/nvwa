#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/preview_occluded_base.hpp>
#include <nvwa_common/preview_tower_model.hpp>
#include <nvwa_common/preview_geometry_kalman.hpp>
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
  assert(measurePreviewLayerContact(*q,*top).within_limits);
  // Optical pose rotates, not the physical tower. Permute axes to ensure
  // the raw third axis is NOT assumed to be the upward contact normal.
  for(double deg:{-14.,-10.,0.,10.,14.}){
    const auto rot=Eigen::AngleAxisd(deg*3.141592653589793/180.,Eigen::Vector3d::UnitX()).toRotationMatrix();
    auto lo=*q,hi=*top;
    lo.center=rot*lo.center;hi.center=rot*hi.center;
    lo.axes=rot*lo.axes;hi.axes=rot*hi.axes;
    auto m=measurePreviewLayerContact(lo,hi);
    assert(m.within_limits&&std::abs(m.normal_gap_m)<1e-8&&m.tangential_m<1e-8);
    // Real 60mm gap, 100mm lateral offset, reversed layer order all fail.
    auto gap=hi;gap.center+=rot*Eigen::Vector3d(0,-.06,0);
    assert(!measurePreviewLayerContact(lo,gap).within_limits);
    auto offset=hi;offset.center+=rot*Eigen::Vector3d(.10,0,0);
    assert(!measurePreviewLayerContact(lo,offset).within_limits);
    assert(!measurePreviewLayerContact(hi,lo).within_limits);
  }
  // A common nominal envelope uses identical geometry for full and either
  // partial view. Measurements remain unchanged; a real displacement fails.
  {
    auto base=*q;base.center.y()+=.35;base.inferred=false;
    const auto all=fitPreviewTowerModel({&base,&*q,&*top});
    const auto rr=fitPreviewTowerModel({&base,&*q,nullptr});
    const auto rt=fitPreviewTowerModel({nullptr,&*q,&*top});
    assert(all&&rr&&rt);
    for(int i=0;i<3;++i){
      assert((all->slots[i].center-rr->slots[i].center).norm()<1e-8);
      assert((all->slots[i].center-rt->slots[i].center).norm()<1e-8);
    }
    assert(!rr->observed[2]&&!rt->observed[0]);
    base.center.x()+=.12;
    assert(!fitPreviewTowerModel({&base,&*q,&*top}));
  }
  // A camera pitch/roll beyond the optical 15-degree gate is not a
  // tilted physical tower when an independent gravity vector is available.
  for(double deg:{-25.,-19.,19.,25.}){
    const Eigen::Matrix3d rot=Eigen::AngleAxisd(deg*3.141592653589793/180.,Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Vector3d measured_up=rot*up;
    auto bottom=*q,mid=*q,hi=*top;bottom.center.y()+=.35;
    for(auto* c:{&bottom,&mid,&hi}){c->center=rot*c->center;c->axes=rot*c->axes;}
    assert(!fitPreviewTowerModel({&bottom,&mid,&hi}));
    const auto fit=fitPreviewTowerModel({&bottom,&mid,&hi},measured_up);
    assert(fit&&fit->observed[0]&&fit->observed[1]&&fit->observed[2]);
    const auto contact=measurePreviewLayerContact(mid,hi,measured_up);
    assert(contact.within_limits&&contact.lower_tilt_rad<1e-7);
    hi.center+=rot*Eigen::Vector3d(.10,0,0);
    assert(!measurePreviewLayerContact(mid,hi,measured_up).within_limits);
    assert(!fitPreviewTowerModel({&bottom,&mid,&hi},measured_up));
  }
  top->center.x()+=.4;assert(!physicalLayerContact(*q,*top));
  m.outlines={face(.35,0,.70,1.)};
  assert(!fitLocalCube(m,cloud(m.outlines[0]),.35,false,up));
  // Near TOP only: biased CAD seed, independent visible plane samples.
  // Face count must reflect actual camera-facing support.
  LocalCube truth;truth.edge=.2;truth.coverage=1.;
  truth.center=Eigen::Vector3d(-.03,.40,.65);
  truth.axes=Eigen::AngleAxisd(38.*3.141592653589793/180.,Eigen::Vector3d::UnitY()).toRotationMatrix();
  const Eigen::Vector3d rotation(1.,-1.5,.6);
  const auto rv=rotation*(3.141592653589793/180.);
  auto seed=truth;seed.center+=Eigen::Vector3d(.003,-.002,.005);
  seed.axes=Eigen::AngleAxisd(rv.norm(),rv.normalized()).toRotationMatrix()*truth.axes;
  const std::array<std::pair<int,int>,3> faces{{{2,-1},{0,1},{1,-1}}};
  for(int n=1;n<=3;++n){
    std::vector<Eigen::Vector3d> pts;
    for(int f=0;f<n;++f){
      const int k=faces[f].first,sign=faces[f].second;
      for(int i=0;i<15;++i)for(int j=0;j<15;++j){
        Eigen::Vector3d p=Eigen::Vector3d::Zero();p[k]=sign*.10;
        p[(k+1)%3]=-.085+.17*i/14.;p[(k+2)%3]=-.085+.17*j/14.;
        pts.push_back(truth.center+truth.axes*p);
      }
    }
    auto improved=refineNearTopCube(seed,pts);
    assert(improved&&improved->faces==size_t(n));
    assert(improved->after_mm<.90*improved->before_mm);
    assert(improved->shift_mm<=12.&&improved->angle_deg<=3.001);
    if(n==3)assert((improved->cube.center-truth.center).norm()<.001);
    assert(!refineNearTopCube(truth,pts)); // already optimal
    auto wrong=seed;wrong.edge=.35;assert(!refineNearTopCube(wrong,pts));
    wrong=seed;wrong.inferred=true;assert(!refineNearTopCube(wrong,pts));
    wrong=seed;wrong.center.z()=1.3;assert(!refineNearTopCube(wrong,pts));
    assert(!refineNearTopCube(seed,std::vector<Eigen::Vector3d>(80,pts.front())));
  }
  // Occluded lower base: two independently measured side patches and
  // a supported upper edge. No hidden vertices are counted as measured.
  {
    LocalCube middle;middle.edge=.35;middle.coverage=1.;middle.center={.40,0.,1.40};
    std::vector<Eigen::Vector3d> samples;MeasuredCuboid partial;
    for(int k:{0,2}){
      PlaneFit plane;plane.normal=Eigen::Vector3d::Zero();plane.normal[k]=-1.;plane.rmse=.002;
      plane.offset=k==0?.225:1.225;
      for(int i=0;i<12;++i)for(int j=0;j<12;++j){
        const double y=.175+.14*i/11.,t=.02+.27*j/11.;
        const Eigen::Vector3d p=k==0?Eigen::Vector3d(.225,y,1.225+t):Eigen::Vector3d(.225+t,y,1.225);
        plane.inliers.push_back(samples.size());samples.push_back(p);
      }
      partial.planes.push_back(plane);
    }
    FaceOutline edge;edge.plane_index=1;
    edge.corners={Eigen::Vector3d(.245,.175,1.225),Eigen::Vector3d(.515,.175,1.225),
      Eigen::Vector3d(.515,.315,1.225),Eigen::Vector3d(.245,.315,1.225)};
    edge.side_supported[0]=true;partial.outlines.push_back(edge);
    const auto base=previewOccludedBase(middle,samples,partial,up);
    assert(base.candidate&&base.candidate->inferred&&base.planes==2&&base.coverage>.99);
    assert((base.candidate->center-Eigen::Vector3d(.40,.35,1.40)).norm()<1e-8);
    assert(base.rms_mm<1e-6&&base.center_interval_mm>0.);
    auto one=partial;one.planes.pop_back();assert(!previewOccludedBase(middle,samples,one,up).candidate);
    auto weak=partial;weak.planes[0].rmse=.007;assert(!previewOccludedBase(middle,samples,weak,up).candidate);
    auto hidden=partial;hidden.outlines.clear();assert(!previewOccludedBase(middle,samples,hidden,up).candidate);
    auto shifted=samples;for(auto& p:shifted)p.x()+=.10;
    assert(!previewOccludedBase(middle,shifted,partial,up).candidate);
    auto dirty=samples;for(size_t i=0;i<80;++i)dirty.emplace_back(.40,.35,1.40);
    assert(!previewOccludedBase(middle,dirty,partial,up).candidate);
    auto invalid_middle=middle;invalid_middle.inferred=true;
    assert(!previewOccludedBase(invalid_middle,samples,partial,up).candidate);
  }
  // Display-only geometry: equivalent 90-degree axis permutations must
  // not create a physical rotation or relocate a measured corner.
  PreviewGeometryKalman kf;
  LocalCube c;c.edge=.20;c.coverage=1.;c.center=Eigen::Vector3d(0,0,.65);
  const Eigen::Vector3d vertex=c.center+Eigen::Vector3d(.1,.1,-.1);
  kf.begin(1000000000LL);
  auto first=kf.update(1,c,{{vertex,3}});kf.finish();
  assert(!first.filtered&&(first.map(vertex)-vertex).norm()<1e-10);
  auto moved=c;moved.center.x()+=.003;
  moved.axes=Eigen::AngleAxisd(3.141592653589793/2.,Eigen::Vector3d::UnitZ()).toRotationMatrix()*c.axes;
  kf.begin(1033333333LL);
  auto next=kf.update(99,moved,{{vertex+Eigen::Vector3d(.003,0,0),3}});kf.finish();
  assert(next.filtered&&next.shown.center.x()>0.&&next.shown.center.x()<.003);
  assert((next.shown.axes-c.axes).norm()<1e-9);
  assert((next.map(vertex+Eigen::Vector3d(.003,0,0))-
    (vertex+next.shown.center-c.center)).norm()<1e-9);
  kf.begin(1066666666LL);kf.finish(); // no current measurement
  kf.begin(1099999999LL);
  auto reacquired=kf.update(1,c);kf.finish();assert(reacquired.filtered);
  std::cout<<"PASS physical CAD and partial layer fixtures\n";
}
