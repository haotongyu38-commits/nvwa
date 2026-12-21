#include <nvwa_common/b132_top_roi.hpp>
#include <cassert>
#include <nvwa_common/b132_card_stability.hpp>
int main(){
 assert(nvwa::b132::CardDisplayStability::layerCode("STANDARD RRT")=="RRT");
 nvwa::PoseBox lo{500,390,640,530,.95,0},hi{500,250,640,390,.95,0};
 auto tile=nvwa::b132::topAwareNativeCrop(lo,hi,1280,720);
 assert(tile&&tile->y<=145&&tile->y+tile->h>=530);
 nvwa::SegInstance top;
 top.box={530,170,610,250,.90,2};top.mask.resize(1280*720);
 for(int y=170;y<250;++y)for(int x=530;x<610;++x)top.mask[y*1280+x]=1;
 assert(nvwa::b132::currentRoiTop(top,hi,1280,720,600,[](int,int){return 1.5;}));
 assert(!nvwa::b132::currentRoiTop(top,hi,1280,720,600,[](int,int){return 0.;}));
 auto bad=top;bad.box.class_id=0;
 assert(!nvwa::b132::currentRoiTop(bad,hi,1280,720,600,[](int,int){return 1.5;}));
 bad=top;bad.box.y1=100;bad.box.y2=390;
 assert(!nvwa::b132::currentRoiTop(bad,hi,1280,720,600,[](int,int){return 1.5;}));
 bad=top;bad.box.x1=900;bad.box.x2=980;
 assert(!nvwa::b132::currentRoiTop(bad,hi,1280,720,600,[](int,int){return 1.5;}));
 assert(!nvwa::b132::currentRoiTop(top,hi,1280,720,600,
   [](int x,int){return x<570?1.0:2.5;}));
}
