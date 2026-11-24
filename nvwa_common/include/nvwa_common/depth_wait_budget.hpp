#pragma once
#include <cstdint>
namespace nvwa {
// Steady-clock wait budget stays bounded even if a newer RGB image arrives.
// No frame is forced to use an unrelated depth sample.
class DepthWaitBudget {
public:
  bool ready(bool expects_depth,bool matched,int64_t steady_ns){
    if(!expects_depth||matched){reset();return true;}
    if(!waiting_||steady_ns<since_){waiting_=true;since_=steady_ns;return false;}
    return steady_ns-since_>=40000000LL;
  }
  void reset(){waiting_=false;since_=0;}
private:
  bool waiting_=false;int64_t since_=0;
};
}
