#include <nvwa_common/yolo_led_decode.hpp>
#include <cassert>
#include <iostream>
#include <limits>
using namespace nvwa;
int main(){
  auto decode=[](const std::vector<float>& raw,std::size_t n,bool cf=false){
    return decodeLed(raw,n,3,cf,1,0,0,640,480);
  };
  std::vector<float> red={100,100,50,30,.92f,.02f,.01f};
  std::vector<float> blue={100,100,50,30,.02f,.01f,.93f};
  auto result=decode(red,1);
  assert(result.valid&&result.boxes.size()==1&&result.boxes[0].color==0);
  assert(result.boxes[0].x1==75&&result.boxes[0].y2==115);
  assert(decode(blue,1).boxes[0].color==2);
  auto pair=red;pair.insert(pair.end(),red.begin(),red.end());
  assert(decode(pair,2).boxes.size()==1);
  std::vector<float> transposed;
  for(int c=0;c<7;++c)for(int a=0;a<2;++a)transposed.push_back(pair[a*7+c]);
  assert(decode(transposed,2,true).boxes.size()==1);
  pair=red;pair.insert(pair.end(),blue.begin(),blue.end());
  assert(decode(pair,2).reason=="COLOR_CONFLICT");
  pair[7]=400;
  assert(decode(pair,2).boxes.size()==2);
  auto ambiguous=red;ambiguous[5]=.85f;
  assert(decode(ambiguous,1).reason=="COLOR_AMBIGUOUS");
  auto clipped=red;clipped[0]=10;
  assert(decode(clipped,1).reason=="CLIPPED_LED");
  auto invalid=red;invalid[4]=std::numeric_limits<float>::quiet_NaN();
  assert(decode(invalid,1).reason=="INVALID_PROBABILITY");
  invalid=red;invalid[2]=-1;
  assert(decode(invalid,1).reason=="INVALID_BOX");
  invalid=red;invalid[4]=.1f;
  assert(decode(invalid,1).reason=="NO_LED");
  assert(decode(red,2).reason=="INVALID_LAYOUT_OR_CONFIG");
  auto scaled=decodeLed(red,1,3,false,.5f,10,20,640,480);
  assert(scaled.valid&&scaled.boxes[0].x1==130&&scaled.boxes[0].y1==130);
  std::cout<<"PASS multiclass LED decoder: layout, mapping, NMS, ambiguity, clipping, letterbox\n";
}
