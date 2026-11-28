#include <nvwa_common/seg_mask_wire.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  auto mask=decodeMaskRuns("22:4,32:4,42:4,52:4",100);
  assert(mask&&std::count(mask->begin(),mask->end(),uint8_t(1))==16);
  SegInstance inst;inst.mask=*mask;inst.box.x1=2;inst.box.y1=2;inst.box.x2=6;inst.box.y2=6;
  assert(maskInsideBox(inst,10,10));
  assert(!maskInsideBox(inst,20,5));
  inst.mask[0]=1;assert(!maskInsideBox(inst,10,10));
  inst.mask[0]=2;assert(!maskInsideBox(inst,10,10));
  for(const auto* bad:{"", "0:0", "0:101", "100:16", "-1:20", "0:16,15:16", "20:16,0:16", "0:16,", "0:16,,20:16", "0:16x", "0:16:2", "0:15", "9999999999999:16"})
    assert(!decodeMaskRuns(bad,100));
  assert(!decodeMaskRuns("0:16",0));
  assert(!decodeMaskRuns("0:16",16777217));
  assert(decodeMaskRuns("84:16",100));
  std::cout<<"PASS RLE bounds, overlap, malformed fields and original-grid mask containment\n";
}
