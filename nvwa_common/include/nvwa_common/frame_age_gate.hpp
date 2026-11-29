#pragma once
#include <cstdint>

namespace nvwa {
enum class FrameAgeState {Invalid,Future,Fresh,Stale};

// Use the ROS acquisition clock for freshness; steady time is reserved for
// queue deadlines and throughput. A queued frame may age while the GPU is busy.
inline FrameAgeState classifyFrameAge(int64_t acquisition_ns,int64_t now_ns,int64_t max_age_ns){
  if(acquisition_ns<=0||now_ns<=0||max_age_ns<=0)return FrameAgeState::Invalid;
  if(acquisition_ns>now_ns)return FrameAgeState::Future;
  return now_ns-acquisition_ns<=max_age_ns?FrameAgeState::Fresh:FrameAgeState::Stale;
}
}
