#include <nvwa_common/b132_discovery.hpp>
#include <cassert>
#include <set>
#include <limits>
int main(){
  using namespace nvwa;using namespace nvwa::b132;
  int paired_slots=0;
  for(unsigned i=0;i<12;++i){
    assert(allowUnpairedCrop(false,i));
    paired_slots+=!allowUnpairedCrop(true,i);
  }
  assert(paired_slots==9);
  std::set<std::pair<int,int>> tiles;int old_count=0,new_count=0;
  for(unsigned i=0;i<48;++i){
    auto t=discoverySweep(1280,720,i);
    if(t.w){++new_count;tiles.insert({t.x,t.y});}
    if(i%8==0)++old_count;
  }
  assert(tiles.size()==6&&new_count==24&&old_count==6);
  tiles.clear();for(unsigned i=0;i<12;++i){auto t=discoverySweep(1280,720,i);if(t.w)tiles.insert({t.x,t.y});}
  assert(tiles.size()==6);
  tiles.clear();for(unsigned i=0;i<48;++i)if(blindDiscoverySlot(i)){
    auto t=zoom128::tileFor(1280,720,unsigned((i/8)%6));tiles.insert({t.x,t.y});
  }
  assert(tiles.size()==6); // proposals cannot starve half of the blind tiles
  PoseBox b;b.class_id=0;b.score=.8;b.x1=1000;b.x2=1050;b.y1=300;b.y2=350;
  auto t=poseDiscoveryCrop({b},1280,720,2);assert(t&&t->x<=b.x1&&t->x+t->w>=b.x2&&t->w<640);
  assert(!poseDiscoveryCrop({},1280,720,0));
  auto bad=b;bad.x1=std::numeric_limits<float>::quiet_NaN();assert(!poseDiscoveryCrop({bad},1280,720,0));
  bad=b;bad.class_id=3;assert(!poseDiscoveryCrop({bad},1280,720,0));
  bad=b;bad.score=.49;assert(!poseDiscoveryCrop({bad},1280,720,0));
  bad=b;bad.x2=1300;assert(!poseDiscoveryCrop({bad},1280,720,0));
  auto c=b;c.x1=200;c.x2=250;
  auto a=poseDiscoveryCrop({b,c},1280,720,2),d=poseDiscoveryCrop({b,c},1280,720,4);
  assert(a&&d&&a->x!=d->x&&blindDiscoverySlot(8));
}
