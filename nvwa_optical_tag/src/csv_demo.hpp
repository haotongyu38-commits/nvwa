#pragma once
#include "protocol.hpp"
#include <fstream>
#include <stdexcept>
#include <vector>
#include <set>
#include <limits>
namespace nvwa::optical {
struct CsvEntry{int id;std::string text;};
// The supplied CSV is a two-column mapping. Support quoted commas and
// doubled quotes; reject malformed, multiline or duplicate entries.
inline std::vector<std::string> csvFields(const std::string& line){
 std::vector<std::string> out;std::string s;bool quoted=false,closed=false;
 for(std::size_t i=0;i<line.size();++i){
  char c=line[i];
  if(quoted){if(c=='"'){if(i+1<line.size()&&line[i+1]=='"'){s+='"';++i;}else{quoted=false;closed=true;}}else s+=c;}
  else if(c==','){out.push_back(s);s.clear();closed=false;}
  else if(closed)throw std::runtime_error("unexpected text after CSV quote");
  else if(c=='"'){if(!s.empty())throw std::runtime_error("bad CSV quote");quoted=true;}
  else s+=c;
 }
 if(quoted)throw std::runtime_error("unclosed CSV quote");
 out.push_back(s);return out;
}
inline std::vector<CsvEntry> loadCsv(const std::string& path){
 std::ifstream f(path);if(!f)throw std::runtime_error("cannot open CSV: "+path);
 std::string line;std::vector<CsvEntry> out;std::set<int> seen;
 auto read=[&](){if(!std::getline(f,line))return false;if(!line.empty()&&line.back()=='\r')line.pop_back();return true;};
 if(!read()||csvFields(line)!=std::vector<std::string>{"tag_id","payload"})throw std::runtime_error("expected tag_id,payload header");
 while(read()){
  if(line.empty())continue;
  auto v=csvFields(line);
  if(v.size()!=2||v[0].empty()||v[1].empty()||v[1].size()>512)throw std::runtime_error("bad CSV row");
  for(unsigned char ch:v[0])if(ch<'0'||ch>'9')throw std::runtime_error("invalid tag ID");
  auto id=std::stoll(v[0]);
  if(id<0||id>586||id==fixed_id||!seen.insert(int(id)).second)throw std::runtime_error("invalid or duplicate CSV tag ID");
  out.push_back({int(id),v[1]});
 }
 if(out.empty())throw std::runtime_error("empty CSV");
 return out;
}
inline const CsvEntry* lookup(const std::vector<CsvEntry>& entries,int id){
 for(const auto& e:entries)if(e.id==id)return &e;return nullptr;
}
// TEST ONLY. No heartbeat claim. Never substitute for production consensus.
class CsvConsensus{
 int id_=-1,count_=0;int64_t first_=0,last_=0;
public:
 void clear(){id_=-1;count_=0;first_=last_=0;}
 void observe(int id,int64_t stamp){
  if(id<0||stamp<=0||(last_&&stamp<=last_)){clear();return;}
  if(id!=id_||!last_||stamp-last_>180000000LL){id_=id;count_=1;first_=stamp;}
  else if(count_<1000)++count_;
  last_=stamp;
 }
 int current(int64_t now)const{
  return count_>=3&&last_-first_>=80000000LL&&now>=last_&&now-last_<300000000LL?id_:-1;
 }
};
}
