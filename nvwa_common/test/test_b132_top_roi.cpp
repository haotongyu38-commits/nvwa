#include <nvwa_common/b132_top_roi.hpp>
#include <cassert>
#include <string>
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
 const nvwa::PoseBox pose{530,170,610,250,.95,2};
 const auto surface=[](int x,int y){
   return ((x>=530&&x<610&&y>=170&&y<250)||
           (x>=500&&x<640&&y>=250&&y<390))?1.5:3.0;
 };
 const char* why="";
 auto depth_top=nvwa::b132::poseDepthTop(pose,hi,1280,720,600,surface,&why);
 assert(depth_top&&std::string(why)=="POSE_DEPTH_TOP");
 assert(depth_top->mask[size_t(200)*1280+550]&&
   !depth_top->mask[size_t(100)*1280+550]);
 assert(!nvwa::b132::poseDepthTop(pose,hi,1280,720,600,[](int,int){return 0.;}));
 assert(!nvwa::b132::poseDepthTop(pose,hi,1280,720,600,[](int,int){return 1.5;}));
 auto false_top=pose;false_top.class_id=0;
 assert(!nvwa::b132::poseDepthTop(false_top,hi,1280,720,600,surface));
 false_top=lo;false_top.class_id=2;false_top.score=.95;
 assert(!nvwa::b132::poseDepthTop(false_top,hi,1280,720,600,surface));
 // A current Pose+depth mask can refine an under-segmented TOP mask, but
 // a larger mask with little overlap must not replace a different instance.
 nvwa::SegInstance raw_top,depth_mask_top;
 raw_top.box={449,302,501,333,.65f,2};
 raw_top.mask.resize(1280*720);
 for(int y=302;y<333;++y)for(int x=449;x<501;++x)
   raw_top.mask[size_t(y)*1280+x]=1;
 depth_mask_top.box={443,281,503,334,.95f,2};
 depth_mask_top.mask.resize(1280*720);
 for(int y=282;y<334;++y)for(int x=443;x<503;++x)
   depth_mask_top.mask[size_t(y)*1280+x]=1;
 assert(nvwa::b132::preferPoseDepthTopReplacement(depth_mask_top,raw_top,1280,720));
 auto not_better=depth_mask_top;not_better.mask=raw_top.mask;
 assert(!nvwa::b132::preferPoseDepthTopReplacement(not_better,raw_top,1280,720));
 auto unrelated=depth_mask_top;unrelated.mask.assign(1280*720,0);
 for(int y=282;y<334;++y)for(int x=700;x<760;++x)
   unrelated.mask[size_t(y)*1280+x]=1;
 assert(!nvwa::b132::preferPoseDepthTopReplacement(unrelated,raw_top,1280,720));
 unrelated=depth_mask_top;unrelated.box.class_id=0;
 assert(!nvwa::b132::preferPoseDepthTopReplacement(unrelated,raw_top,1280,720));
 assert(nvwa::b132::currentTopPose(pose,hi,1280,720));
 assert(!nvwa::b132::currentTopPose(false_top,hi,1280,720));
 auto low_pose=pose;low_pose.score=.89;
 assert(!nvwa::b132::currentTopPose(low_pose,hi,1280,720));
}
