#include <nvwa_common/zoom128_tiles.hpp>
#include <nvwa_common/pose_seg_association.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa;
int main(){
  {
    using namespace nvwa::zoom128;
    auto t=tileFor(1280,720,5);
    assert(t.x==640&&t.y==240&&t.w==640&&t.h==480);
    nvwa::SegInstance m;m.box.x1=20;m.box.y1=30;m.box.x2=40;m.box.y2=50;
    m.box.class_id=2;m.box.score=.9f;m.mask.resize(size_t(t.w)*t.h,0);
    for(int y=30;y<50;++y)for(int x=20;x<40;++x)m.mask[size_t(y)*t.w+x]=1;
    auto clipped=m;clipped.mask[0]=1;assert(!liftMask(clipped,t,1280,720));
    assert(liftMask(m,t,1280,720));
    assert(m.box.x1==660&&m.box.y1==270&&m.mask[size_t(270)*1280+660]==1);
    assert(std::count(m.mask.begin(),m.mask.end(),1)==400);
    auto b=m.box;b.class_id=0;assert(conflicts(m.box,b));
    b.x1+=20;b.x2+=20;assert(!conflicts(m.box,b));
    for(unsigned i=0;i<6;++i){auto q=tileFor(1280,720,i);assert(q.x>=0&&q.y>=0&&q.x+q.w<=1280&&q.y+q.h<=720);}
  }
  {
    using namespace nvwa::zoom128;
    const int w=100,h=100;
    auto rectangle=[&](int x0,int y0,int x1,int y1){
      SegInstance s;s.box={float(x0),float(y0),float(x1),float(y1),.9f,0,{}};
      s.mask.assign(w*h,0);
      for(int y=y0;y<y1;++y)for(int x=x0;x<x1;++x)s.mask[y*w+x]=1;
      return s;
    };
    const auto p=rectangle(10,10,50,90),a=rectangle(10,10,50,49),b=rectangle(10,51,50,90);
    auto e=splitMaskEvidence(p,a,b,w,h);
    assert(e.valid&&e.parent_coverage>.95&&e.sibling_overlap==0);
    assert(!splitMaskEvidence(p,a,a,w,h).valid);
    auto wrong=b;wrong.box.class_id=2;assert(!splitMaskEvidence(p,a,wrong,w,h).valid);
    auto sparse=b;std::fill(sparse.mask.begin(),sparse.mask.end(),0);
    assert(!splitMaskEvidence(p,a,sparse,w,h).valid);
    auto shifted=rectangle(30,51,70,90);
    assert(!splitMaskEvidence(p,a,shifted,w,h).valid);
  }
  // Image 20x16, padded to 20x20, prototype 5x5; two classes and two masks.
  std::vector<float> raw={10,10,12,12,.9f,.1f,1,0};
  std::vector<float> proto(50,-1.f);
  std::fill(proto.begin(),proto.begin()+25,1.f);
  auto run=[&](const std::vector<float>& d,const std::vector<float>& p){
    return decodeSeg({d.data(),1,8,false},p,2,2,5,5,20,20,20,16,{1,0,2});
  };
  assert(decodeSegBuffer(raw,1,2,2,false,proto,5,5,20,20,20,16,{1,0,2}).reason=="SEG_CANDIDATES");
  auto truncated=raw;truncated.pop_back();
  assert(decodeSegBuffer(truncated,1,2,2,false,proto,5,5,20,20,20,16,{1,0,2}).reason=="INVALID_LAYOUT");
  auto s=run(raw,proto);
  assert(s.reason=="SEG_CANDIDATES"&&s.instances.size()==1);
  const auto& inst=s.instances[0];
  assert(inst.box.class_id==0&&inst.box.x1==4&&inst.box.y1==2);
  assert(inst.mask[8*20+10]==1&&inst.mask[0]==0);
  assert(std::count(inst.mask.begin(),inst.mask.end(),uint8_t(1))==144);
  auto negative=raw;negative[6]=0;negative[7]=1;
  assert(run(negative,proto).reason=="INSUFFICIENT_MASK");
  auto bad=proto;bad[0]=std::numeric_limits<float>::quiet_NaN();
  assert(run(raw,bad).reason=="INVALID_PROTOTYPES");
  assert(run(raw,std::vector<float>(25)).reason=="INVALID_LAYOUT");
  auto clipped=raw;clipped[0]=2;
  assert(run(clipped,proto).reason=="CLIPPED_INSTANCE");
  auto preview=[&](const std::vector<float>& d){
    return decodeSegBuffer(d,d.size()/8,2,2,false,proto,5,5,20,20,20,16,
      {1,0,2},.5f,.5f,SegDecodePolicy::Preview);
  };
  auto partial=preview(clipped);
  assert(partial.reason=="PREVIEW_CLIPPED_INSTANCE"&&partial.strict_rejection=="CLIPPED_INSTANCE");
  assert(partial.instances.size()==1&&partial.instances[0].box.x1==0);
  assert(std::count(partial.instances[0].mask.begin(),partial.instances[0].mask.end(),uint8_t(1))==96);
  // A completely unrelated clipped box must not erase a visible candidate.
  auto outside=raw;outside[0]=-20;
  auto mixed=raw;mixed.insert(mixed.end(),outside.begin(),outside.end());
  assert(decodeSegBuffer(mixed,2,2,2,false,proto,5,5,20,20,20,16,{1,0,2}).reason=="CLIPPED_INSTANCE");
  auto kept=preview(mixed);
  assert(kept.instances.size()==1&&kept.strict_rejection=="CLIPPED_INSTANCE");
  assert(kept.instances[0].mask==inst.mask);
  auto other_class=raw;other_class[4]=.1f;other_class[5]=.95f;
  auto conflict=raw;conflict.insert(conflict.end(),other_class.begin(),other_class.end());
  assert(decodeSegBuffer(conflict,2,2,2,false,proto,5,5,20,20,20,16,{1,0,2}).reason=="CLASS_CONFLICT");
  auto both=preview(conflict);
  assert(both.instances.size()==2&&both.strict_rejection=="CLASS_CONFLICT");
  assert(preview(raw).strict_rejection.empty());
  assert(preview(negative).reason=="PREVIEW_INSUFFICIENT_MASK");
  auto duplicate=raw;duplicate.insert(duplicate.end(),raw.begin(),raw.end());
  auto d=decodeSeg({duplicate.data(),2,8,false},proto,2,2,5,5,20,20,20,16,{1,0,2});
  assert(d.instances.size()==1);
  std::vector<float> cf;
  for(size_t c=0;c<8;++c)for(size_t a=0;a<2;++a)cf.push_back(duplicate[a*8+c]);
  assert(decodeSeg({cf.data(),2,8,true},proto,2,2,5,5,20,20,20,16,{1,0,2}).instances.size()==1);
  PixelAcquisition frame{"wrist",100,20,16,"rectified-v1"};
  auto pose=inst.box;pose.class_id=1; // explicit mapping, not numeric equality.
  assert(associatePoseSeg(frame,frame,{pose},s.instances,{1,0}).pairs.size()==1);
  assert(associatePoseSeg(frame,frame,{pose},s.instances,{0,1}).reason=="CLASS_CONFLICT");
  assert(associatePoseSeg(frame,frame,{pose},s.instances,{-1,-1}).pairs.empty());
  assert(associatePoseSeg(frame,frame,{pose,pose},s.instances,{1,0}).pairs.empty());
  auto other=frame;other.camera="head";
  assert(associatePoseSeg(frame,other,{pose},s.instances,{1,0}).reason=="ACQUISITION_MISMATCH");
  other=frame;other.stamp_ns++;
  assert(associatePoseSeg(frame,other,{pose},s.instances,{1,0}).pairs.empty());
  other=frame;other.pixel_grid="raw";
  assert(associatePoseSeg(frame,other,{pose},s.instances,{1,0}).pairs.empty());
  std::vector<float> depth(320,1.f);
  auto md=selectMaskDepth(frame,frame,inst.mask,depth);
  assert(md.reason=="MASK_DEPTH_CANDIDATE"&&md.interior==100&&md.valid==100);
  assert(std::isnan(md.meters[2*20+4])&&md.meters[8*20+10]==1.f);
  std::fill(depth.begin(),depth.end(),0.f);
  assert(selectMaskDepth(frame,frame,inst.mask,depth).reason=="INSUFFICIENT_MASK_DEPTH");
  assert(selectMaskDepth(frame,other,inst.mask,depth).reason=="INVALID_INPUT");
  std::cout<<"PASS Seg decoder, explicit association and mask-depth erosion\n";
}
