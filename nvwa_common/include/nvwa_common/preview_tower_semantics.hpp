#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>
namespace nvwa {
struct TowerDisplaySample {
 uint64_t id=0; std::array<double,4> box{};
 std::string type,action; bool current=false;
};
struct TowerDisplayResult {TowerDisplaySample value;bool held=false,confirming=false;};
class TowerSemanticDisplay {
 struct Entry {TowerDisplaySample stable,pending;int type_votes=0,action_votes=0;int64_t seen=0;bool confirmed=false;};
 std::vector<Entry> tracks_;int64_t last_=0;
 static bool same(const TowerDisplaySample& a,const TowerDisplaySample& b){return a.type==b.type&&a.action==b.action;}
 static bool valid(const TowerDisplaySample& s){
 return s.id&&std::all_of(s.box.begin(),s.box.end(),[](double x){return std::isfinite(x);})&&s.box[2]>s.box[0]&&s.box[3]>s.box[1];}
public:
 void reset(){tracks_.clear();last_=0;}
 std::vector<TowerDisplayResult> update(const std::vector<TowerDisplaySample>& input,int64_t now){
 if(now<=0||input.size()>32){reset();return {};}
 if(now<=last_||now-last_>350000000LL)reset();last_=now;
 std::vector<Entry> next;std::vector<TowerDisplayResult> out;
 for(const auto& s:input){
 if(!valid(s)||!s.current||std::count_if(input.begin(),input.end(),[&](const auto& x){return x.id==s.id;})!=1)continue;
 Entry e;auto old=std::find_if(tracks_.begin(),tracks_.end(),[&](const auto& x){return x.stable.id==s.id;});
 if(old!=tracks_.end()&&now-old->seen<=350000000LL)e=*old;
 else {e.stable=s;e.stable.action="UNKNOWN";}
 if(e.type_votes&&e.pending.type==s.type)++e.type_votes;else e.type_votes=1;
 if(e.action_votes&&e.pending.action==s.action&&e.pending.type==s.type)++e.action_votes;
 else e.action_votes=1;
 e.pending=s;e.seen=now;
 if(e.type_votes>=3){e.stable.type=s.type;e.confirmed=true;e.type_votes=3;}
 if(e.action_votes>=3&&e.stable.type==s.type){e.stable.action=s.action;e.action_votes=3;}
 e.stable.box=s.box;
 const bool confirming=!e.confirmed||!same(e.stable,s);
 auto shown=e.stable;
 if(confirming)shown.action="UNKNOWN";
 // A measured incomplete structure immediately vetoes any old advice.
 if(s.action=="NO_ACT")shown.action="NO_ACT";
 out.push_back({shown,false,confirming});next.push_back(e);
 }
 for(auto e:tracks_){
 if(!e.confirmed||now-e.seen>350000000LL||next.size()>=32||
 std::any_of(next.begin(),next.end(),[&](const auto& x){return x.stable.id==e.stable.id;}))continue;
 const auto& a=e.stable.box;bool competing=false;
 for(const auto& s:input)if(valid(s)&&s.id!=e.stable.id){const auto& b=s.box;
 const double inter=std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));
 if(inter>.25*std::min((a[2]-a[0])*(a[3]-a[1]),(b[2]-b[0])*(b[3]-b[1])))competing=true;}
 if(competing)continue;e.type_votes=0;e.action_votes=0;auto shown=e.stable;shown.current=false;shown.action="UNKNOWN";out.push_back({shown,true,false});next.push_back(e);
 }
 tracks_=std::move(next);return out;
 }
};
// UI category only. No change to current geometry or action authorization.
inline std::string towerDisplayCategory(const std::string& type,const std::string& action,bool held,bool confirming){
 if(held)return "HISTORY";
 if(type.find(" WRONG")!=std::string::npos)return confirming?"PENDING":"WRONG";
 if(type.rfind("STANDARD ",0)==0){
   if(!confirming&&action=="KEEP")return "COMPLETE";
   return "THREE_LAYER";
 }
 return "PENDING";
}
inline std::string towerDisplayAction(bool full,int direction,bool pure_red_front,bool red_team){
 if(!full)return "NO_ACT";
 if(pure_red_front&&red_team){
  if(direction<0||direction==1)return "QUARTER_TURN";
  return "UNKNOWN"; // two current cues disagree
 }
 if(direction<0||direction>2)return "UNKNOWN";
 if(direction==1)return "QUARTER_TURN";
 return direction==(red_team?0:2)?"KEEP":"HALF_TURN";
}
}
