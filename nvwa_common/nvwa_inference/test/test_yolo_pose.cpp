#include <nvwa_inference/yolo_pose_decode.hpp>
#include <cassert>
#include <iostream>
#include <vector>
int main(){
  // 2 anchors, 31 channels, channel-major [31,N].
  std::vector<float> raw(31*2,0.0f);
  auto set=[&](int anchor,int channel,float value){raw[channel*2+anchor]=value;};
  for(int i=0;i<2;++i){
    set(i,0,200+i);set(i,1,250);
    set(i,2,80);set(i,3,90);
    set(i,4,.92f-i*.02f);
    for(int k=0;k<8;++k){
      set(i,7+k*3,200+k);
      set(i,8+k*3,220+k);
      set(i,9+k*3,.9f);
    }
  }
  nvwa::inference::PoseTensorView tensor{raw.data(),2,31,true};
  auto boxes=nvwa::inference::decodeYolo11Pose(tensor,{.5f,10.f,20.f},.5,.5);
  assert(boxes.size()==1); // duplicate bbox suppressed
  assert(boxes[0].class_id==0);
  assert(std::abs(boxes[0].keypoints[0].x-380.f)<1e-3);
  assert(std::abs(boxes[0].keypoints[0].y-400.f)<1e-3);
  std::cout<<"YOLO11-Pose 31-channel decoding + NMS tests passed\n";
}
