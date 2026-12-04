#include <nvwa_common/b121_tower_tracker.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
static PreviewTowerModel makeModel(double dx=0.,double dz=0.){
  PreviewTowerModel m;m.middle.center={.45+dx,0.,1.30+dz};m.middle.edge=.35;m.middle.coverage=1.;
  m.observed={true,true,true};
  const double offsets[3]={.35,0.,-.275};
  for(int k=0;k<3;++k){m.slots[k]=m.middle;m.slots[k].edge=k==2?.20:.35;m.slots[k].center.y()+=offsets[k];}
  return m;
}
static std::array<std::vector<Eigen::Vector3d>,3> cloud(const PreviewTowerModel& m){
  std::array<std::vector<Eigen::Vector3d>,3> out;
  for(int k=0;k<3;++k){const auto& q=m.slots[k];const double h=q.edge*.5;
    for(int a:{0,2})for(int u=0;u<12;++u)for(int v=0;v<12;++v){
      Eigen::Vector3d p=Eigen::Vector3d::Zero();p[a]=-h;
      p[(a+1)%3]=h*(-.8+1.6*u/11.);p[(a+2)%3]=h*(-.8+1.6*v/11.);
      out[k].push_back(q.center+q.axes*p);
    }
  }return out;
}
int main(){
  const B121Slots ids{1,2,3};B121TowerTracker tracker;
  auto real=makeModel();auto points=cloud(real);
  std::array<const std::vector<Eigen::Vector3d>*,3> ptr{&points[0],&points[1],&points[2]};
  int64_t t=1000000000LL;
  auto init=tracker.update(2,t,ids,real,ptr);assert(!init.accepted&&init.reason=="INITIALIZED_CURRENT_CAD");
  auto noisy=makeModel(.003,.005);
  auto fit=tracker.update(2,t+=33333333LL,ids,noisy,ptr);
  assert(fit.accepted&&fit.prior_used&&fit.support>=60);
  assert(fit.rms_mm<=fit.raw_rms_mm+.001);
  assert(fit.candidate_pose_valid);
  assert(fit.shift_optical_mm.isApprox(1000.*(fit.model.middle.center-noisy.middle.center),1e-8));
  assert(std::abs(fit.shift_optical_mm.norm()-fit.shift_mm)<1e-8);
  for(int k=0;k<3;++k){
    assert(fit.reference_counts[k]>=20&&fit.raw_slot_rms_mm[k]>=0.&&fit.candidate_slot_rms_mm[k]>=0.);
    assert(fit.slot_shift_mm[k].isApprox(1000.*(fit.model.slots[k].center-noisy.slots[k].center),1e-8));
  }
  assert((fit.model.middle.center-real.middle.center).norm()<(noisy.middle.center-real.middle.center).norm());
  for(int k=0;k<3;++k)assert(fit.model.observed[k]&&!fit.model.slots[k].inferred);
  // Same square under a proper 90-degree representative.
  const Eigen::Matrix3d rot=Eigen::AngleAxisd(1.5707963267948966,Eigen::Vector3d::UnitY()).toRotationMatrix();
  const auto aligned=b121AlignCube(rot,Eigen::Matrix3d::Identity());assert(aligned.isApprox(Eigen::Matrix3d::Identity(),1e-8));
  // Missing measurements never become observed. A matched two-slot suffix
  // can be tracked but has no independently measured bottom slot.
  auto partial=real;partial.observed[0]=false;partial.slots[0].inferred=true;
  auto partial_fit=tracker.update(2,t+=33333333LL,{0,2,3},partial,ptr);
  assert(partial_fit.accepted&&!partial_fit.model.observed[0]&&partial_fit.model.slots[0].inferred);
  // Identity conflict and expired histories reinitialize, not reuse.
  assert(!tracker.update(2,t+=33333333LL,{4,2,5},real,ptr).accepted);
  assert(!tracker.update(2,t+=200000000LL,{4,2,5},real,ptr).accepted);
  // Current evidence is mandatory for every claimed observed slot.
  auto missing=ptr;missing[0]=nullptr;
  assert(!tracker.update(2,t+=33333333LL,{4,2,5},real,missing).accepted);
  // Large actual movement must bypass stale prediction.
  tracker.reset();tracker.update(2,t,ids,real,ptr);
  auto moved=makeModel(.10,0.);
  assert(tracker.update(2,t+=33333333LL,ids,moved,ptr).reason=="RELOCALIZED_CURRENT_CAD");
  // A correctly sized tower need not be horizontally coaxial.
  auto offset=makeModel();
  offset.slots[2].center+=Eigen::Vector3d(.016,0.,-.019);
  offset.slots[2].axes=Eigen::AngleAxisd(.10,Eigen::Vector3d::UnitY()).toRotationMatrix();
  std::array<const LocalCube*,3> measured{&offset.slots[0],&offset.slots[1],&offset.slots[2]};
  const auto common=fitPreviewTowerModel(measured);assert(common);
  const auto articulated=b121ArticulatedModel(*common,measured);
  assert(articulated.slots[2].center.isApprox(offset.slots[2].center,1e-8));
  assert(articulated.slots[2].axes.isApprox(offset.slots[2].axes,1e-8));
  assert(std::abs((articulated.slots[0].center-articulated.middle.center).y()-.35)<1e-9);
  assert(std::abs((articulated.slots[2].center-articulated.middle.center).y()+.275)<1e-9);
  auto offset_points=cloud(offset);
  std::array<const std::vector<Eigen::Vector3d>*,3> offset_ptr{&offset_points[0],&offset_points[1],&offset_points[2]};
  tracker.reset();t+=33333333LL;
  tracker.update(2,t,ids,articulated,offset_ptr);
  const auto joint=tracker.update(2,t+=33333333LL,ids,articulated,offset_ptr);
  assert(joint.accepted&&joint.rms_mm<1e-5);
  // A hidden slot requires a prior complete validated observation and
  // two consistent current IDs; partial hypotheses never become measurements.
  tracker.confirmFull(2,t,ids,joint.model);
  auto top_hidden=joint.model;top_hidden.observed[2]=false;top_hidden.slots[2].inferred=true;
  const B121Slots two_bases{1,2,0};
  auto guess=tracker.missingFromFull(2,t+33333333LL,two_bases,top_hidden,2);
  assert(guess&&guess->inferred&&guess->center.isApprox(joint.model.slots[2].center,1e-8));
  auto displaced=top_hidden;displaced.slots[0].center.x()+=.020;
  assert(!tracker.missingFromFull(2,t+33333333LL,two_bases,displaced,2));
  assert(!tracker.missingFromFull(2,t+1000000001LL,two_bases,top_hidden,2));
  tracker.confirmFull(2,t,ids,joint.model);
  tracker.revokeFull(2);
  assert(!tracker.missingFromFull(2,t+33333333LL,two_bases,top_hidden,2));
  // A physically valid tower can have an off-centre and independently
  // yawed top. Nominal heights are exact; do not flatten transverse geometry.
  {
    auto truth=makeModel();
    truth.slots[2].center+=Eigen::Vector3d(.020,0.,.015);
    truth.slots[2].axes=Eigen::AngleAxisd(.18,Eigen::Vector3d::UnitY()).toRotationMatrix();
    const std::array<const LocalCube*,3> measured{&truth.slots[0],&truth.slots[1],&truth.slots[2]};
    const auto nominal=fitPreviewTowerModel(measured);assert(nominal);
    const auto articulated=b121ArticulatedModel(*nominal,measured);
    assert((nominal->slots[2].center-truth.slots[2].center).norm()>.015);
    assert(articulated.slots[2].center.isApprox(truth.slots[2].center,1e-9));
    assert(articulated.slots[2].axes.isApprox(truth.slots[2].axes,1e-9));
    assert(std::abs((articulated.slots[0].center-articulated.middle.center).y()-.35)<1e-9);
    assert(std::abs((articulated.slots[2].center-articulated.middle.center).y()+.275)<1e-9);
    const auto xyz=cloud(truth);
    const std::array<const std::vector<Eigen::Vector3d>*,3> current{&xyz[0],&xyz[1],&xyz[2]};
    B121TowerTracker multi;
    const int64_t start=2000000000LL;
    assert(multi.update(2,start,ids,articulated,current).reason=="INITIALIZED_CURRENT_CAD");
    const auto tracked=multi.update(2,start+33333333LL,ids,articulated,current);
    assert(tracked.accepted&&tracked.rms_mm<1e-6);
    multi.confirmFull(2,start+33333333LL,ids,tracked.model);
    auto pair=makeModel(.004,.002);pair.observed[2]=false;pair.slots[2].inferred=true;
    const B121Slots visible{1,2,0};
    const auto missing_top=multi.missingFromFull(2,start+66666666LL,visible,pair,2);
    assert(missing_top&&missing_top->inferred&&!pair.observed[2]);
    assert(missing_top->center.isApprox(truth.slots[2].center+Eigen::Vector3d(.004,0.,.002),1e-8));
    assert(missing_top->axes.isApprox(truth.slots[2].axes,1e-8));
    // A prediction must not refresh full history or survive a contradiction.
    assert(!multi.missingFromFull(2,start+1100000000LL,visible,pair,2));
    multi.confirmFull(2,start+1200000000LL,ids,tracked.model);
    multi.revokeFull(2);
    assert(!multi.missingFromFull(2,start+1233333333LL,visible,pair,2));
    multi.confirmFull(2,start+1300000000LL,ids,tracked.model);
    assert(!multi.missingFromFull(2,start+1333333333LL,{7,2,0},pair,2));
    // Established two-slot seed is unchanged.
    const std::array<const LocalCube*,3> two{&truth.slots[0],&truth.slots[1],nullptr};
    const auto two_nominal=fitPreviewTowerModel(two);assert(two_nominal);
    const auto two_seed=b121ArticulatedModel(*two_nominal,two);
    assert(two_seed.middle.center.isApprox(two_nominal->middle.center,1e-10)&&!two_seed.observed[2]);
  }
  // Independent full and partial stacks share an acquisition timestamp.
  // In the old code processing the second ID erased the first one's seed.
  {
    B121TowerTracker multi;
    auto a=makeModel(),b=makeModel(.50,0.);
    b.observed[2]=false;b.slots[2].inferred=true;
    auto ca=cloud(a),cb=cloud(b);
    const std::array<const std::vector<Eigen::Vector3d>*,3> pa{&ca[0],&ca[1],&ca[2]},
      pb{&cb[0],&cb[1],nullptr};
    const B121Slots ia{1,2,3},ib{11,12,0};
    int64_t ts=5000000000LL;
    assert(multi.update(2,ts,ia,a,pa).reason=="INITIALIZED_CURRENT_CAD");
    assert(multi.update(12,ts,ib,b,pb).reason=="INITIALIZED_CURRENT_CAD");
    for(int i=0;i<5;++i){
      ts+=33333333LL;
      const auto x=multi.update(i%2?12:2,ts,i%2?ib:ia,i%2?b:a,i%2?pb:pa);
      const auto y=multi.update(i%2?2:12,ts,i%2?ia:ib,i%2?a:b,i%2?pa:pb);
      assert(x.accepted&&y.accepted&&x.prior_used&&y.prior_used);
      assert((i%2?x:y).model.observed[2]==false);
    }
  }
  // Render-path invariant: acceptance/rejection may change horizontal
  // edges but can never add vertical motion relative to the current baseline.
  {
    const std::array<double,4> baseline{{100.,200.,300.,500.}};
    const std::array<double,4> candidate{{94.,180.,311.,532.}};
    const auto preview=b121HorizontalPreviewBox(baseline,candidate);
    assert(preview[0]==94.&&preview[2]==311.);
    assert(preview[1]==baseline[1]&&preview[3]==baseline[3]);
    assert(b121HorizontalPreviewBox(baseline,{300.,180.,100.,532.})==baseline);
  }
  // Layer spacing is measured along the support axis, not optical Y.
  {
    auto truth=makeModel();
    const Eigen::Matrix3d rot=Eigen::AngleAxisd(.12,Eigen::Vector3d::UnitX()).toRotationMatrix();
    const Eigen::Vector3d down=rot*Eigen::Vector3d::UnitY();
    for(auto& q:truth.slots){q.center=truth.middle.center+rot*(q.center-truth.middle.center);q.axes=rot*q.axes;}
    truth.slots[2].center+=rot*Eigen::Vector3d(.020,.006,.015);
    truth.slots[2].axes=rot*Eigen::AngleAxisd(.18,Eigen::Vector3d::UnitY()).toRotationMatrix();
    const std::array<const LocalCube*,3> measured{&truth.slots[0],&truth.slots[1],&truth.slots[2]};
    const auto nominal=fitPreviewTowerModel(measured);assert(nominal);
    const auto seed=b121ArticulatedModel(*nominal,measured);
    assert(std::abs(down.dot(seed.slots[0].center-seed.middle.center)-.35)<1e-9);
    assert(std::abs(down.dot(seed.middle.center-seed.slots[2].center)-.275)<1e-9);
    for(const auto& q:seed.slots)assert(std::abs((q.axes.transpose()*down).cwiseAbs().maxCoeff()-1.)<1e-9);
    const Eigen::Matrix3d motion=Eigen::AngleAxisd(.025,Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d moved_down=motion*down;
    assert(std::abs(moved_down.dot(motion*(seed.slots[0].center-seed.middle.center))-.35)<1e-9);
    assert(std::abs(moved_down.dot(motion*(seed.middle.center-seed.slots[2].center))-.275)<1e-9);
    B121TowerTracker cache;std::string reason;
    auto partial=seed;partial.observed[2]=false;partial.slots[2].inferred=true;
    assert(!cache.missingFromFull(2,2000000000LL,{1,2,0},partial,2,&reason)&&reason=="NO_FULL_SNAPSHOT");
    cache.confirmFull(2,2000000000LL,ids,seed);
    assert(!cache.missingFromFull(2,3100000000LL,{1,2,0},partial,2,&reason)&&reason=="FULL_SNAPSHOT_EXPIRED");
  }
  std::cout<<"PASS B121 multi-slot model tracking, symmetry, missing evidence, identity and relocalization\n";
}
