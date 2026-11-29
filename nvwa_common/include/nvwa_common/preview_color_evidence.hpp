#pragma once
#include <array>
#include <algorithm>
namespace nvwa {
// Only for mask-supported physical samples. Do not broaden global
// background or recovery thresholds with these local color priors.
inline int previewPhysicalColor(int h,int s,int v,int b,int g,int r,bool local){
 if(s>=65&&v>=50&&(h<=18||h>=165))return 0;
 if(s>=60&&v>=45&&h>=90&&h<=140)return 1;
 if(!local)return -1;
 if(h>=100&&h<=140&&s>=35&&v>=45&&b-r>=12&&b-g>=8)return 1;
 // Dark but chromatic material: reject black, gray and weak channel differences.
 if(v>=30&&s>=90){
   if((h<=18||h>=165)&&r-b>=12&&r-g>=12)return 0;
   if(h>=95&&h<=140&&b-r>=12&&b-g>=12)return 1;
 }
 return -1;
}
struct PreviewColorCount {
 int total=0,red=0,blue=0;
 void add(int c){++total;red+=c==0;blue+=c==1;}
 int pure()const{
   if(total<80)return -1;
   if(red>=.85*total&&blue<=.05*total)return 0;
   if(blue>=.85*total&&red<=.05*total)return 1;
   return -1;
 }
};
// Additional spatial gate for rectified mixed faces. Both halves must
// retain the same color polarity across at least three of four transverse
// bands. This rejects disconnected corner patches and checker-like masks;
// a physical size/plane gate is still mandatory.
using PreviewSplitBands=std::array<std::array<PreviewColorCount,2>,4>;
inline bool previewSplitCoherent(const PreviewSplitBands& bands,int red_half){
 if(red_half!=0&&red_half!=1)return false;
 int supported=0;
 for(const auto& band:bands){
   const auto& r=band[red_half];const auto& b=band[1-red_half];
   if(r.total>=220&&b.total>=220&&r.red>=.55*r.total&&r.blue<=.20*r.total&&
      b.blue>=.55*b.total&&b.red<=.20*b.total)++supported;
 }
 return supported>=3;
}
}
