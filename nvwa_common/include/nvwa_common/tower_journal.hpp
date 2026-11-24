#pragma once
#include <cstdint>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>
namespace nvwa {
struct JournalTower {
  int site=0;
  uint64_t version=0;
  double stamp=0, confidence=0;
  std::string top;
  std::vector<std::string> layers;
  bool trusted_this_session=false; // intentionally not persisted
};
class TowerJournal {
public:
  explicit TowerJournal(std::filesystem::path file):file_(std::move(file)) {
    if(file_.empty())throw std::invalid_argument("empty journal path");
  }
  static bool valid(const JournalTower& r) {
    if(r.site<1||r.site>8||r.version==0||!std::isfinite(r.stamp)||r.stamp<=0||
       !std::isfinite(r.confidence)||r.confidence<.8||r.confidence>1||
       (r.top!="RED_UP"&&r.top!="BLUE_UP")||
       r.layers.empty()||r.layers.size()>3||r.layers.back()!="top200")return false;
    for(size_t i=0;i+1<r.layers.size();++i)
      if(r.layers[i]!="block350_red"&&r.layers[i]!="block350_blue")return false;
    return true;
  }
  bool record(JournalTower r){
    if(!valid(r))return false;
    auto updated=entries_;
    auto it=updated.find(r.site);
    if(it!=updated.end()&&r.version<=it->second.version)return false;
    r.trusted_this_session=true;
    updated[r.site]=std::move(r);
    save(updated);
    entries_.swap(updated);
    return true;
  }
  bool load(){
    std::ifstream in(file_);
    if(!in)return false;
    std::string magic;int count=-1;
    if(!(in>>magic>>count)||magic!="NVWA_TOWER_JOURNAL_V1"||count<0||count>8)return false;
    std::map<int,JournalTower> next;
    for(int i=0;i<count;++i){
      JournalTower r;int n=-1;
      if(!(in>>r.site>>r.version>>r.stamp>>r.confidence>>std::quoted(r.top)>>n)||
         n<1||n>3)return false;
      for(int j=0;j<n;++j){
        std::string layer;
        if(!(in>>std::quoted(layer)))return false;
        r.layers.push_back(std::move(layer));
      }
      if(!valid(r)||!next.emplace(r.site,std::move(r)).second)return false;
    }
    std::string trailing;if(in>>trailing)return false;
    entries_=std::move(next);
    return true;
  }
  const std::map<int,JournalTower>& entries() const{return entries_;}
private:
  void save(const std::map<int,JournalTower>& data){
    if(!file_.parent_path().empty())
      std::filesystem::create_directories(file_.parent_path());
    const auto temp=std::filesystem::path(file_.string()+".tmp");
    try {
      std::ofstream out(temp,std::ios::binary|std::ios::trunc);
      if(!out)throw std::runtime_error("journal file cannot open");
      out<<"NVWA_TOWER_JOURNAL_V1 "<<data.size()<<"\n"<<std::setprecision(17);
      for(const auto& kv:data){
        const auto& r=kv.second;
        out<<r.site<<" "<<r.version<<" "<<r.stamp<<" "<<r.confidence<<" "
           <<std::quoted(r.top)<<" "<<r.layers.size();
        for(const auto& l:r.layers)out<<" "<<std::quoted(l);
        out<<"\n";
      }
      out.flush();if(!out)throw std::runtime_error("journal write failed");
      out.close();if(!out)throw std::runtime_error("journal close failed");
      std::filesystem::rename(temp,file_);
    }catch(...){std::error_code ec;std::filesystem::remove(temp,ec);throw;}
  }
  std::filesystem::path file_;
  std::map<int,JournalTower> entries_;
};
}
