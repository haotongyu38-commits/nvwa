#pragma once
#include <algorithm>
#include <cstddef>
#include <cmath>
#include <vector>

namespace nvwa {
struct B129RecoveryRank {
  std::size_t index;
  double z;
  std::size_t plane_hits;
};
// First chance: farthest measured candidate, with support and index ties.
// Second chance: strongest plane support, then distance. No duplicate fits.
inline std::vector<B129RecoveryRank> b129RecoveryOrder(
    std::vector<B129RecoveryRank> ranks,bool support_first){
  ranks.erase(std::remove_if(ranks.begin(),ranks.end(),[](const auto& r){
    return !std::isfinite(r.z)||r.z<=0.;
  }),ranks.end());
  std::sort(ranks.begin(),ranks.end(),[support_first](const auto& a,const auto& b){
    if(support_first&&a.plane_hits!=b.plane_hits)return a.plane_hits>b.plane_hits;
    if(a.z!=b.z)return a.z>b.z;
    if(a.plane_hits!=b.plane_hits)return a.plane_hits>b.plane_hits;
    return a.index<b.index;
  });
  return ranks;
}
inline const char* b129RecoveryBand(double z){
  return z>=2.?"FAR":z>=1.5?"MID":"NEAR";
}
inline const char* b129NearQuota(double z,std::size_t near_attempts){
  return z<1.5&&near_attempts>=2?"NEAR_QUOTA":"OK";
}
} // namespace nvwa
