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
// Unknown/specular pixels are not votes for either material. This is a
// fallback for an already metrically supported base, never a size test.
inline int previewChromaticBase(const PreviewColorCount& c){
 const int known=c.red+c.blue;
 if(c.total<80||known<48||known<.45*c.total)return -1;
 if(c.red>=.95*known&&c.blue<=.025*c.total)return 0;
 if(c.blue>=.95*known&&c.red<=.025*c.total)return 1;
 return -1;
}
// On a validated 200 mm face, recognize a coherent red/blue split even
// when glare/occlusion leaves some cells unknown. Each transverse strip
// requires observed chromatic support on BOTH sides; two separated blobs
// or one pure half cannot pass. Counts refer to actual RGB-D samples.
using PreviewDepthSplitGrid=std::array<std::array<PreviewColorCount,4>,4>;
inline int previewPartialDepthSplit(const PreviewDepthSplitGrid& grid){
 PreviewColorCount total;
 for(const auto& row:grid)for(const auto& c:row){
   total.total+=c.total;total.red+=c.red;total.blue+=c.blue;
 }
 if(total.total<64||total.red<16||total.blue<16||
    total.red+total.blue<.55*total.total)return -1;
 int winner=-1;
 for(int dim=0;dim<2;++dim)for(int red_half=0;red_half<2;++red_half){
   int supported=0,contradicted=0;PreviewColorCount halves[2]{};
   for(int strip=0;strip<4;++strip){
     PreviewColorCount side[2]{};
     for(int along=0;along<4;++along){
       const auto& c=dim?grid[strip][along]:grid[along][strip];
       auto& a=side[along/2];a.total+=c.total;a.red+=c.red;a.blue+=c.blue;
     }
     for(int k=0;k<2;++k){
       halves[k].total+=side[k].total;halves[k].red+=side[k].red;halves[k].blue+=side[k].blue;
     }
     const auto& a=side[red_half];const auto& b=side[1-red_half];
     const int ka=a.red+a.blue,kb=b.red+b.blue;
     if(ka>=5&&kb>=5){
       if(a.red>=.90*ka&&b.blue>=.90*kb&&ka>=.45*a.total&&kb>=.45*b.total)
         ++supported;
       else if(a.blue>=.35*ka||b.red>=.35*kb)++contradicted;
     }
   }
   const auto& a=halves[red_half];const auto& b=halves[1-red_half];
   if(supported<3||contradicted||a.red<.90*(a.red+a.blue)||
      b.blue<.90*(b.red+b.blue))continue;
   if(winner>=0)return -1;
   winner=2*dim+red_half;
 }
 return winner;
}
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
