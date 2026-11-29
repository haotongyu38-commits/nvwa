#pragma once
#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <cstddef>
namespace nvwa::optical {
constexpr int fixed_id=90, first_id=200,last_id=519;
inline constexpr std::array<const char*,8> stages={"IDLE","COLLECTING","CARRYING","AT_TRANSFER","PLACED","COMPLETED","FAULT","STONE_READY"};
struct State {int stage=0,red=0,blue=0,top=0;};
inline bool valid(const State& s){return s.stage>=0&&s.stage<8&&s.red>=0&&s.red<=3&&s.blue>=0&&s.blue<=3&&s.top>=0&&s.top<=3&&s.red+s.blue+s.top<=3;}
inline bool same(const State& a,const State& b){return a.stage==b.stage&&a.red==b.red&&a.blue==b.blue&&a.top==b.top;}
inline constexpr std::array<State,20> inventory(){std::array<State,20> r{};std::size_t i=0;for(int a=0;a<=3;++a)for(int b=0;b<=3-a;++b)for(int c=0;c<=3-a-b;++c)r[i++]={0,a,b,c};return r;}
inline int encode(const State& s,int phase){
 if(!valid(s)||(phase!=0&&phase!=1))return -1;
 const auto inv=inventory();for(std::size_t i=0;i<inv.size();++i)if(inv[i].red==s.red&&inv[i].blue==s.blue&&inv[i].top==s.top)return first_id+2*(20*s.stage+int(i))+phase;
 return -1;
}
struct Decoded {State state;int phase;};
inline std::optional<Decoded> decode(int id){
 if(id<first_id||id>last_id)return {};
 int n=(id-first_id)/2;auto s=inventory().at(n%20);s.stage=n/20;return Decoded{s,(id-first_id)%2};
}
inline std::string payload(const State& s){return std::string("STATE=")+stages.at(s.stage)+";RED="+std::to_string(s.red)+";BLUE="+std::to_string(s.blue)+";TOP="+std::to_string(s.top);}
inline std::optional<State> parse(const std::string& x){
 if(x.size()>100)return {};
 for(int st=0;st<8;++st)for(auto s:inventory()){s.stage=st;if(payload(s)==x)return s;}return {};
}
// Distinct acquisition stamps only; require a real phase change for a
// stable payload, and expire independently of continued identical frames.
class Consensus {
 std::optional<Decoded> candidate_;int count_=0;int64_t first_=0,last_=0,phase_change_=0;
 bool toggled_=false;
public:
 void clear(){candidate_.reset();count_=0;first_=last_=phase_change_=0;toggled_=false;}
 bool observe(int id,int64_t stamp){
   auto q=decode(id);if(!q||stamp<=0||(last_&&stamp<=last_)){clear();return false;}
   if(!candidate_||!same(candidate_->state,q->state)||stamp-last_>180000000LL){
     clear();candidate_=q;first_=phase_change_=stamp;count_=1;
   }else{if(candidate_->phase!=q->phase){toggled_=true;phase_change_=stamp;}candidate_=q;if(count_<1000)++count_;}
   last_=stamp;return current(stamp).has_value();
 }
 std::optional<State> current(int64_t now)const{
   if(!candidate_||now<last_||now-last_>=300000000LL||now-phase_change_>=1500000000LL||!toggled_||count_<3||last_-first_<80000000LL)return {};
   return candidate_->state;
 }
};
}
