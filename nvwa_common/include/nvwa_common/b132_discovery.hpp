#pragma once
#include <nvwa_common/zoom128_tiles.hpp>
#include <optional>
namespace nvwa::b132 {
// With one native crop per acquisition, keep three opportunities out of four
// for a current pair and its top. An unpaired object still gets periodic crops.
inline bool allowUnpairedCrop(bool have_pair,unsigned long long sequence){
  return !have_pair||sequence%4==0;
}

// Discovery only: no depth requirement, masks, classes or metric certification
// are synthesized. Rotate eligible current Pose proposals to avoid starvation.
inline std::optional<zoom128::Tile> poseDiscoveryCrop(
    const std::vector<PoseBox>& poses,int width,int height,unsigned long long sequence){
  if(width<224||height<224||width>4096||height>4096)return {};
  std::vector<const PoseBox*> eligible;
  for(const auto& b:poses){
    if(b.class_id<0||b.class_id>2||!std::isfinite(b.score)||b.score<.5||b.score>1||
       !std::isfinite(b.x1)||!std::isfinite(b.x2)||!std::isfinite(b.y1)||!std::isfinite(b.y2)||
       b.x1<0||b.y1<0||b.x2>width||b.y2>height||b.x2-b.x1<8||b.y2-b.y1<8||
       b.x2-b.x1>240||b.y2-b.y1>240)continue;
    eligible.push_back(&b);
  }
  if(eligible.empty())return {};
  const auto& b=*eligible[(sequence/2)%eligible.size()];
  // Include possible adjacent base and top without requiring a depth seed.
  const int side=std::min(std::min(width,height),std::clamp(
    int(std::ceil(3.*std::max(b.x2-b.x1,b.y2-b.y1)+32)),224,640));
  const int x=std::clamp(int((b.x1+b.x2-side)*.5),0,width-side);
  const int y=std::clamp(int((b.y1+b.y2-side)*.5),0,height-side);
  return zoom128::Tile{x,y,side,side};
}
// Every other acquisition, one crop. Full six-tile coverage is 12 frames.
// Reserve one in four discovery slots for blind search even with proposals.
inline bool blindDiscoverySlot(unsigned long long sequence){return sequence%8==0;}
inline zoom128::Tile discoverySweep(int width,int height,unsigned long long sequence){
  if(sequence%2)return {};
  return zoom128::tileFor(width,height,unsigned((sequence/2)%6));
}
}
