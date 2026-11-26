#pragma once
#include <nvwa_common/pose_seg_association.hpp>
#include <charconv>
#include <map>
#include <optional>
#include <string_view>
#include <system_error>

namespace nvwa {
inline std::optional<size_t> segUnsigned(std::string_view s){
  if(s.empty()||s.size()>12)return std::nullopt;
  size_t v=0;
  const auto r=std::from_chars(s.data(),s.data()+s.size(),v);
  if(r.ec!=std::errc{}||r.ptr!=s.data()+s.size())return std::nullopt;
  return v;
}
// Canonical sorted, nonoverlapping runs; no partial return on malformed input.
inline std::optional<std::vector<uint8_t>> decodeMaskRuns(std::string_view text,size_t n){
  if(n==0||n>16777216||text.empty()||text.size()>262144)return std::nullopt;
  std::vector<uint8_t> result(n,0);
  size_t end=0,foreground=0;
  while(!text.empty()){
    const auto comma=text.find(',');
    const auto run=text.substr(0,comma);
    const auto colon=run.find(':');
    if(colon==std::string_view::npos)return std::nullopt;
    const auto start=segUnsigned(run.substr(0,colon)),len=segUnsigned(run.substr(colon+1));
    if(!start||!len||!*len||*start<end||*start>=n||*len>n-*start)return std::nullopt;
    end=*start+*len;foreground+=*len;
    std::fill(result.begin()+*start,result.begin()+end,uint8_t(1));
    if(comma==std::string_view::npos)break;
    text.remove_prefix(comma+1);
    if(text.empty())return std::nullopt;
  }
  if(foreground<16)return std::nullopt;
  return result;
}
inline bool maskInsideBox(const SegInstance& s,int w,int h){
  if(w<1||h<1||w>4096||h>4096||s.mask.size()!=size_t(w)*h)return false;
  const auto& b=s.box;
  if(!std::isfinite(b.x1)||!std::isfinite(b.y1)||!std::isfinite(b.x2)||!std::isfinite(b.y2)||
     b.x1<0||b.y1<0||b.x2>w||b.y2>h||b.x1>=b.x2||b.y1>=b.y2)return false;
  size_t support=0;
  for(size_t i=0;i<s.mask.size();++i){
    if(s.mask[i]>1)return false;
    if(!s.mask[i])continue;
    // Producer formats box floats to six decimals; tolerate rounding only.
    const double x=double(i%size_t(w))+.5,y=double(i/size_t(w))+.5;
    if(x<b.x1-1e-5||x>b.x2+1e-5||y<b.y1-1e-5||y>b.y2+1e-5)return false;
    ++support;
  }
  return support>=16;
}
} // namespace nvwa
