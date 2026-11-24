#include <nvwa_common/mission_rank.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  MissionCandidate a{"repair","t1",1,10,.9,2,3,true,true,true,true};
  MissionCandidate b{"collect","ball",0,20,.5,2,10,true,true,true,true};
  assert(rankMission({a,b},20,2,true,true)->candidate.identity=="t1");
  a.evidence_fresh=false;assert(rankMission({a,b},20,2,true,true)->candidate.identity=="ball");
  assert(!rankMission({a,b},10,2,true,true));
  assert(!rankMission({b},20,2,false,true));assert(!rankMission({b},20,2,true,false));
  b.success_probability=NAN;assert(!rankMission({b},20,2,true,true));
}
