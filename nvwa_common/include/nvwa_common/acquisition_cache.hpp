#pragma once
#include <cstdint>
#include <deque>
#include <string>
#include <algorithm>
#include <stdexcept>
#include <utility>
#include <tuple>
namespace nvwa {
// Acquisition-stamped bounded cache; never match across optical frames.
// T is a cheap-to-move payload, with optional lazy decode owned by the caller.
template<class T> class AcquisitionCache {
public:
  struct Entry {std::string frame;int64_t stamp_ns;T value;};
  explicit AcquisitionCache(size_t capacity=16):capacity_(capacity){
    if(capacity==0||capacity>128)throw std::invalid_argument("Invalid cache capacity");
  }
  bool insert(std::string frame,int64_t stamp,T value){
    if(frame.empty()||stamp<=0)return false;
    for(const auto& e:entries_)if(e.frame==frame&&e.stamp_ns==stamp)return false;
    entries_.push_back({std::move(frame),stamp,std::move(value)});
    while(entries_.size()>capacity_)entries_.pop_front();
    return true;
  }
  Entry* nearest(const std::string& frame,int64_t stamp,int64_t tolerance){
    if(frame.empty()||stamp<=0||tolerance<0)return nullptr;
    Entry* best=nullptr;int64_t distance=0;
    for(auto& e:entries_){
      if(e.frame!=frame)continue;
      const int64_t d=e.stamp_ns>stamp?e.stamp_ns-stamp:stamp-e.stamp_ns;
      if(d>tolerance)continue;
      if(!best||d<distance||(d==distance&&e.stamp_ns<best->stamp_ns)){best=&e;distance=d;}
    }
    return best;
  }
  void eraseFrame(const std::string& frame){entries_.erase(std::remove_if(entries_.begin(),entries_.end(),[&](const Entry& e){return e.frame==frame;}),entries_.end());}
  void clear(){entries_.clear();}
  size_t size()const{return entries_.size();}
  const std::deque<Entry>& entries()const{return entries_;}
private:
  size_t capacity_;std::deque<Entry> entries_;
};
 // Select a coherent RGB/depth/info triplet, not two independent nearest
 // neighbors which can lie on opposite sides of RGB. Pointers are valid
 // only until cache mutation; caller must copy payloads under its mutex.
template<class D,class K> struct AcquisitionPair {
  const typename AcquisitionCache<D>::Entry* depth=nullptr;
  const typename AcquisitionCache<K>::Entry* info=nullptr;
  bool coherent=false;
};
template<class D,class K>
AcquisitionPair<D,K> matchAcquisition(AcquisitionCache<D>& depths,AcquisitionCache<K>& infos,
    const std::string& frame,int64_t stamp,int64_t tolerance){
  AcquisitionPair<D,K> out;
  if(frame.empty()||stamp<=0||tolerance<0)return out;
  const auto distance=[](int64_t a,int64_t b){return a>=b?a-b:b-a;};
  std::tuple<int64_t,int64_t,int64_t,int64_t> best{};
  for(const auto& d:depths.entries()){
    if(d.frame!=frame||distance(d.stamp_ns,stamp)>tolerance)continue;
    for(const auto& k:infos.entries()){
      if(k.frame!=frame||distance(k.stamp_ns,stamp)>tolerance)continue;
      const auto dd=distance(d.stamp_ns,stamp),dk=distance(k.stamp_ns,stamp);
      const auto skew=distance(d.stamp_ns,k.stamp_ns);
      if(skew>tolerance)continue;
      const auto score=std::make_tuple(std::max({dd,dk,skew}),dd+dk,d.stamp_ns,k.stamp_ns);
      if(!out.coherent||score<best){out={&d,&k,true};best=score;}
    }
  }
  if(!out.coherent){
    // Preserve missing/skew diagnostics; never use these as a valid RGB-D pair.
    out.depth=depths.nearest(frame,stamp,tolerance);
    out.info=infos.nearest(frame,stamp,tolerance);
  }
  return out;
}
}
