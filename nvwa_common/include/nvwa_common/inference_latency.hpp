#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>

namespace nvwa {
// Bounded rolling window of measured steady-clock wall times. Not GPU kernel time.
struct LatencySummary {
  std::size_t samples=0;
  double p50_ms=0,p95_ms=0,p99_ms=0,max_ms=0;
};
class InferenceLatency {
public:
  bool record(int64_t start_ns,int64_t end_ns){
    if(start_ns<0||end_ns<start_ns)return false;
    samples_[next_]=double(end_ns-start_ns)*1e-6;
    next_=(next_+1)%samples_.size();
    size_=std::min(size_+1,samples_.size());
    return true;
  }
  std::optional<LatencySummary> summary()const{
    if(!size_)return std::nullopt;
    auto sorted=samples_;
    std::sort(sorted.begin(),sorted.begin()+size_);
    return LatencySummary{size_,sorted[(size_-1)/2],
      sorted[std::size_t(std::ceil(.95*size_))-1],
      sorted[std::size_t(std::ceil(.99*size_))-1],sorted[size_-1]};
  }
private:
  std::array<double,128> samples_{};
  std::size_t next_=0,size_=0;
};
} // namespace nvwa
