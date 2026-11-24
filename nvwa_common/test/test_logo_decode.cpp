#include <nvwa_common/yolo_logo_decode.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  float v[]={320,320,100,60,.99, 321,320,100,60,.95};
  auto d=decodeLogo({v,2,5,false},{1,0,80},640,480);
  assert(d.valid&&d.box.x1==270&&d.box.y1==210&&d.box.y2==270);
  v[5]=500;assert(decodeLogo({v,2,5,false},{1,0,80},640,480).reason=="AMBIGUOUS_LOGO");
  v[9]=.1;v[0]=10;assert(decodeLogo({v,2,5,false},{1,0,80},640,480).reason=="CLIPPED_LOGO");
  v[4]=.1;assert(!decodeLogo({v,2,5,false},{1,0,80},640,480).valid);
  float c[]={320,320,100,60,.99};assert(decodeLogo({c,1,5,true},{1,0,80},640,480).valid);
}
