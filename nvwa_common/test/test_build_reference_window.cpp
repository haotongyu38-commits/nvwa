#include <nvwa_common/build_reference_window.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  TowerRulebook rules(true);
  rules.add({"red_base_top",{"block350_red","top200"},{"RED_UP"}});
  BuildTarget target{1,3,"build-3","red_base_top","RED_UP",{"block350_red","top200"}};
  BuildReferenceWindow w(rules);
  assert(w.start(target,10,100,5));
  BuildObservation o{3,10.1,.99,"RED_UP",target.layers,true,true,10.1};
  assert(!w.observe(o,10.1,100.1));
  BuildCompletion f{1,3,"wrong",10.2,true,true,true,true,true};
  assert(!w.completion(f,10.2,100.2));
  f.operation_id=target.operation_id;f.stopped=false;
  assert(!w.completion(f,10.3,100.3));
  f.stopped=true;f.stamp=10.3;assert(w.completion(f,10.3,100.3));
  o.stamp=10.2;assert(!w.observe(o,10.4,100.4));
  o.stamp=10.35;assert(!w.observe(o,10.35,100.35)); // accumulated evidence predates completion
  o.first_evidence_stamp=10.34;
  o.stamp=10.4;assert(!w.observe(o,10.4,100.4));
  assert(!w.observe(o,10.41,100.41));
  o.stamp=10.5;o.top="BLUE_UP";assert(!w.observe(o,10.5,100.5));
  o.top="RED_UP";o.stamp=10.6;assert(!w.observe(o,10.6,100.6));
  o.stamp=10.7;assert(!w.observe(o,10.7,100.7));
  o.stamp=10.8;assert(w.observe(o,10.8,100.8));
  assert(w.ready()&&w.phase()==BuildReferencePhase::Ready);
  assert(!w.start(target,10.9,100.9,5));
  assert(w.consume());assert(!w.start(target,11,101,5));
  target.sequence=2;assert(w.start(target,11,101,5));w.cancel();
  assert(w.phase()==BuildReferencePhase::Fault&&!w.ready());
  BuildReferenceWindow timeout(rules);assert(timeout.start(target,11,101,1));
  assert(!timeout.tick(12,102)&&timeout.phase()==BuildReferencePhase::Fault);
  BuildReferenceWindow invalid(rules);target.top="BLUE_UP";assert(!invalid.start(target,11,101,5));
}
