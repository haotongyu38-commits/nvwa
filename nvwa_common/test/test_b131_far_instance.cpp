#include <nvwa_common/b131_stability.hpp>
#include <nvwa_common/b131_pair_shadow.hpp>
#include <nvwa_common/b131_capture.hpp>
#include <cassert>
#include <atomic>
#include <iostream>
#include <limits>
using namespace nvwa;
constexpr int W=1280,H=720;
static SegInstance rect(int x,int y,int w,int h,int c=1){
  SegInstance s;s.box={float(x),float(y),float(x+w),float(y+h),.92f,c};
  s.mask.resize(W*H);
  for(int j=y;j<y+h;++j)std::fill_n(s.mask.begin()+W*j+x,w,1);
  return s;
}
int main(){
  {
    const auto lo=rect(600,310,92,90),hi=rect(605,220,92,90);
    auto depth=[](int,int){return 2.5;};
    const auto request=b131::selectPair({hi,lo},W,H,635,depth);
    assert(request.valid()&&request.lower==1&&request.upper==0);
    assert(request.target.parent<0&&request.target.tile.w>=384);
    assert(!b131::selectPair({lo},W,H,635,depth).valid());
    auto weak_hi=hi;
    weak_hi.box.score=.34f;
    const std::vector<SegInstance> weak{weak_hi};
    const auto weak_request=b131::selectPair({lo},W,H,635,depth,&weak);
    assert(weak_request.valid()&&weak_request.lower==0&&weak_request.upper==1);
    assert(!b131::selectPair({},W,H,635,depth,&weak).valid());
    assert(!b131::selectPair({hi},W,H,635,depth,&weak).valid());
    // A full-frame lower layer and an independently inferred crop upper
    // layer use the same native grid and can trigger the verified path.
    const std::vector<SegInstance> crop{hi};
    const auto global_crop=b131::selectPair({lo},W,H,635,depth,&crop,true);
    assert(global_crop.valid()&&global_crop.lower==0&&global_crop.upper==1);
    const std::vector<SegInstance> crop_duplicate{lo};
    assert(!b131::selectPair({lo},W,H,635,depth,&crop_duplicate,true).valid());
    assert(!b131::selectPair({lo},W,H,635,
      [](int,int y){return y<310?2.1:2.5;},&crop,true).valid());
    auto mixed_lo=lo;
    mixed_lo.box.class_id=0;
    assert(b131::selectPair({hi,mixed_lo},W,H,635,depth,nullptr,true).valid());

    assert(!b131::selectPair({hi,rect(600,310,92,90,0)},W,H,635,depth).valid());
    assert(!b131::selectPair({hi,rect(700,310,92,90)},W,H,635,depth).valid());
    assert(!b131::selectPair({hi,lo},W,H,635,[](int,int y){return y<310?2.5:0.;}).valid());
    assert(!b131::selectPair({hi,lo},W,H,635,[](int,int y){return y<310?2.5:2.9;}).valid());
    b131::PairSearch second;
    const auto other_hi=rect(900,220,92,90),other_lo=rect(900,310,92,90,0);
    const auto first=b131::selectPair({hi,lo,other_hi,other_lo},W,H,635,depth,nullptr,true,&second);
    assert(first.valid()&&second.valid());
    assert((first.lower==1&&second.lower==3)||(first.lower==3&&second.lower==1));
    b131::selectPair({hi,lo,hi,lo},W,H,635,depth,nullptr,true,&second);
    assert(!second.valid());
    // Three physical stacks must all receive disjoint ROI requests. Adding
    // duplicate masks cannot manufacture a fourth (or a third from two).
    b131::PairSearch third;
    const auto left_hi=rect(300,220,92,90,0),left_lo=rect(300,310,92,90);
    const std::vector<SegInstance> six{hi,lo,other_hi,other_lo,left_hi,left_lo};
    const auto primary=b131::selectPair(six,W,H,635,depth,nullptr,true,&second,&third);
    assert(primary.valid()&&second.valid()&&third.valid());
    std::array<bool,6> seen{};
    for(const auto& p:{primary,second,third})for(int i:{p.lower,p.upper}){
      assert(i>=0&&i<6&&!seen[i]);seen[i]=true;
    }
    b131::selectPair({hi,lo,other_hi,other_lo,hi,lo},W,H,635,depth,nullptr,true,&second,&third);
    assert(second.valid()&&!third.valid());
    b131::selectPair({hi,lo},W,H,635,depth,nullptr,true,&second,&third);
    assert(!second.valid()&&!third.valid());
    // A valid 1.25 m pair gets the same verification opportunity as distant
    // pairs. The legacy selector still keeps its original range policy.
    const auto near_hi=rect(600,80,176,176),near_lo=rect(600,256,176,176);
    auto near_depth=[](int,int){return 1.25;};
    assert(!b131::selectPair({near_hi,near_lo},W,H,635,near_depth).valid());
    assert(b131::selectPair({near_hi,near_lo},W,H,635,near_depth,
      nullptr,true,nullptr,nullptr,true).valid());
    assert(!b131::selectPair({near_hi,near_lo},W,H,635,[](int,int){return .7;},
      nullptr,true,nullptr,nullptr,true).valid());
    const auto match=[&](std::vector<int> indices){
      return b131::associatePair(request,{hi,lo},{lo,hi},{hi.box,lo.box},indices,W,H);
    };
    const auto pair=match({1,0});
    assert(pair.lower==0&&pair.upper==1);
    assert(!match({0,0}).valid()&&!match({1,-1}).valid());
    // The crop detector can misclassify a correctly separated Seg layer.
    auto wrong=hi.box;
    wrong.class_id=2;
    assert(!b131::associatePair(request,{hi,lo},{lo,hi},{wrong,lo.box},{1,0},W,H).valid());
    const std::array<int,2> crop_both{{0,1}}, raw_lower{{-1,0}}, raw_both{{-1,-1}};
    assert(b131::pairCropMasks(request,{hi,lo},{lo,hi},W,H)==crop_both);
    assert(b131::pairCropMasks(request,{hi,lo},{hi,lo,lo},W,H)==raw_lower);
    const auto merged=rect(600,220,97,180);
    assert(b131::pairCropMasks(request,{hi,lo},{merged},W,H)==raw_both);

    assert(!b131::associatePair(request,{hi,lo},{lo,hi,lo},
      {lo.box,hi.box,lo.box},{0,1,2},W,H).valid());
  }
  {
    // Two blue faces at 2.5 m. A plain wall, gradual gradient, small
    // accent or unsupported lower face must not be split at mid-height.
    auto sample=[](int x,int y){
      if(x<600||x>=696||y<224||y>=416)return b131::PixelEvidence{0,-1};
      return b131::PixelEvidence{2.5,1,std::abs(y-316)<3?105:130};
    };
    auto scan=[](auto fn){
      return b131::scanSingles(W,H,634,634,fn,true);
    };
    auto pair=scan(sample);
    assert(pair.size()==2&&std::abs(pair[0].seam-316)<=3&&pair[0].seam==pair[1].seam);
    assert(b131::scanSingles(W,H,634,634,sample).empty());
    for(int mode=0;mode<5;++mode){
      auto bad=scan([&](int x,int y){
        auto v=sample(x,y);
        if(mode==0)v.value=120;
        if(mode==1)v.value=y;
        if(mode==2&&x>630)v.value=130;
        if(mode==3&&y>320)v.z=0;
        if(mode==4)v.z=1.2;
        return v;
      });
      for(auto& v:bad)assert(!v.seam);
    }
    auto bright=scan([&](int x,int y){
      auto v=sample(x,y);v.value=130;v.sat=190;
      if(x>=648&&std::abs(y-316)<3){v.value=150;v.sat=164;}
      return v;
    });
    assert(bright.size()==2&&bright[0].seam);
    auto tall=rect(600,224,96,192);
    auto recovered=b131::recoverComponents(pair,{tall},{false},{true},W,H,sample);
    assert(recovered.size()==2&&recovered[0].mask[260*W+620]&&!recovered[1].mask[260*W+620]);
    assert(b131::recoverComponents(pair,{tall},{false},{false},W,H,sample).empty());
    assert(b131::recoverComponents(pair,{},{},{},W,H,sample).empty());
    auto different=[](int x,int y){
      if(x<600||x>=696||y<224||y>=416)return b131::PixelEvidence{0,-1};
      return b131::PixelEvidence{2.5,y<320?0:1};
    };
    auto mixed=scan(different);
    tall.box.class_id=2;
    auto red=rect(600,224,96,96,0);
    auto both=b131::recoverComponents(mixed,{tall},{false},{true},W,H,different);
    assert(both.size()==2&&both[0].box.class_id==0&&both[1].box.class_id==1);
    auto one=b131::recoverComponents(mixed,{tall,red},{false,false},{true,false},W,H,different);
    assert(one.size()==1&&one[0].box.class_id==1);
    auto alone=b131::recoverComponents(mixed,{red},{false},{false},W,H,different);
    assert(alone.size()==1&&alone[0].box.class_id==1);
    assert(b131::recoverComponents(mixed,{},{},{},W,H,different).empty());
    auto upper=rect(600,224,96,92),lower=rect(600,316,96,100);
    auto recover=[&](std::vector<SegInstance> segs){
      return b131::missingLayer(pair.data(),segs,std::vector<bool>(segs.size()),W,H,sample);
    };
    auto m=recover({lower});
    assert(m&&m->mask[265*W+640]&&!m->mask[370*W+640]&&!m->mask[265*W+580]);
    auto n=recover({upper});
    assert(n&&!n->mask[265*W+640]&&n->mask[370*W+640]);
    assert(!recover({})&&!recover({upper,lower})&&!recover({rect(600,224,96,192)}));
    auto empty=lower;
    std::fill(empty.mask.begin(),empty.mask.end(),0);
    assert(!recover({empty}));
    lower.box.class_id=0;
    assert(!recover({lower}));
  }

  {
    const PoseBox near{214,334,485,553,.93f,1},far{848,312,1015,442,.86f,2};
    auto test=[](PoseBox box,double z,int c){
      return b131::checkSingle(box,W,H,633,633,[=](int,int){return b131::PixelEvidence{z,c};}).color;
    };
    assert(test(near,1.14,1)==1&&test(far,2.04,1)==1);
    assert(test(near,1.14,0)<0&&test(far,2.04,-1)<0);
    assert(test(far,NAN,1)<0&&test(far,1.,1)<0);
    assert(test({848,312,912,376,.96f,2},2.,1)<0);
    auto weak=near;weak.score=.69f;assert(test(weak,1.14,1)<0);
    auto split=b131::checkSingle(far,W,H,633,633,[](int x,int){
      return b131::PixelEvidence{x<915?1.:2.,1};
    });
    assert(split.color<0);
  }
  {
    // The first row of a lower block may straddle the upper red block.
    PoseBox b{200,344,480,576,.94f,1};
    for(int red_end:{360,440}){
      auto hint=b131::checkSingle(b,W,H,633,633,[&](int,int y){
        return b131::PixelEvidence{1.1,y<red_end?0:1};
      });
      assert((hint.color==1)==(red_end==360));
    }
    for(int frame=0;frame<6;++frame){
      auto found=b131::scanSingles(W,H,633,633,[&](int x,int y){
        if(x>=200&&x<480&&y>=120&&y<568)return b131::PixelEvidence{1.1,y<344?0:1};
        if(frame<5&&x>=840&&x<992&&y>=328&&y<448)return b131::PixelEvidence{2.08,1};
        return b131::PixelEvidence{0,-1};
      });
      assert(found.size()==(frame<5?3u:2u));
    }
    for(double z:{0.,1.,2.}){
      auto bad=b131::scanSingles(W,H,633,633,[=](int x,int y){
        return b131::PixelEvidence{z,(x<128&&y>=320&&y<448)||(x>=560&&x<624&&y>=320&&y<384)?1:-1};
      });
      assert(bad.empty());
    }
  }
  {
    b131::OverlayFilter layers;
    PoseBox upper{600,160,720,260,.95f,1},lower{600,260,720,360,.95f,1};
    layers.begin(1,W,H);
    auto top=upper;top.class_id=2;top.y2+=40;
    assert(layers.update(upper,{top}).y2==260);
    layers.update(lower,{});
    layers.begin(33333334,W,H);
    lower.y1+=4;
    assert(layers.update(lower,{}).y1<262);
    upper.x1+=22;upper.x2+=22;upper.y2+=6;
    auto moved=layers.update(upper,{});
    assert(moved.x1>=617&&moved.y2<262);
    assert(layers.update(upper,{}).y2==266); // prior track consumed once
    layers.begin(33333334,W,H);
    assert(layers.update(top,{}).y2==300);
    b131::OverlayFilter filter;
    PoseBox b{200,100,480,320,.95f,0};
    filter.begin(1,W,H);
    assert(filter.update(b,{}).x1==200);
    filter.begin(33333334,W,H);
    auto jitter=b;jitter.x1+=10;
    auto stable=filter.update(jitter,{});
    assert(stable.x1>200&&stable.x1<206);
    jitter.class_id=1;
    assert(filter.update(jitter,{}).x1==210);
    filter.begin(70000000,W,H); // no observation
    filter.begin(100000000,W,H);
    assert(filter.update(b,{}).x1==200);
    filter.begin(300000000,W,H);
    jitter.class_id=0;
    assert(filter.update(jitter,{}).x1==210);
    auto parent=rect(200,100,280,440,2);
    std::vector<PoseBox> det{b,{200,320,480,540,.92f,1}};
    auto run=[&](double z){
      return b131::separatePair(parent,det,W,H,633,633,[&](int,int y){
        return b131::PixelEvidence{z,y<320?0:1};
      });
    };
    auto pair=run(1.05);
    parent.box.class_id=1; // merged blue Seg in capture #446
    assert(run(1.05).size()==2);
    assert(pair.size()==2&&pair[0].mask[200*W+300]&&!pair[1].mask[200*W+300]);
    assert(pair[1].mask[400*W+300]&&!pair[0].mask[400*W+300]);
    assert(run(.61).empty()&&run(NAN).empty());
    det.push_back(b);assert(run(1.05).empty());det.pop_back();
    det[1].class_id=0;assert(run(1.05).empty());det[1].class_id=1;
    parent.mask.assign(W*H,0);assert(run(1.05).empty());
  }
  using b131::replacesPlaceholder;
  assert(replacesPlaceholder(2,2,true,false,1,1,.35,.35,.0142,.0033));
  assert(!replacesPlaceholder(2,2,true,true,1,1,.35,.35,.0142,.0033));
  assert(!replacesPlaceholder(2,1,true,false,1,1,.35,.35,.0142,.0033));
  assert(!replacesPlaceholder(2,2,false,false,1,1,.35,.35,.0142,.0033));
  assert(!replacesPlaceholder(2,2,true,false,1,0,.35,.35,.0142,.0033));
  assert(!replacesPlaceholder(2,2,true,false,1,1,.35,.20,.0142,.0033));
  assert(!replacesPlaceholder(2,2,true,false,1,1,.35,.35,.3247,.046));
  assert(!replacesPlaceholder(2,2,true,false,1,1,.35,.35,.071,.070));
  assert(!replacesPlaceholder(2,2,true,false,1,1,.35,.35,NAN,.0033));
  auto p=rect(530,270,134,204);
  const auto find=[&](const SegInstance& s,double z){
    return b131::select({s},W,H,632,[&](int,int){return z;});
  };
  auto t=find(p,2.31);
  SegInstance crop;
  crop.box={20.f,30.f,60.f,90.f,.9f,1};
  crop.mask.assign(size_t(t.tile.w)*t.tile.h,0);
  for(int y=30;y<90;++y)std::fill_n(crop.mask.begin()+y*t.tile.w+20,40,1);
  assert(zoom128::liftMask(crop,t.tile,W,H));
  assert(crop.box.x1==20+t.tile.x&&crop.box.y2==90+t.tile.y);
  assert(crop.mask[(t.tile.y+30)*W+t.tile.x+20]&&crop.mask.size()==W*H);
  assert(t.parent==0&&t.tile.w==384&&t.tile.y<220&&t.tile.y+t.tile.h>474);
  assert(find(p,1.2).parent<0&&find(p,0).parent<0&&find(p,5).parent<0);
  assert(find(p,std::numeric_limits<double>::quiet_NaN()).parent<0);
  assert(find(rect(2,270,130,204),2.31).parent<0);
  assert(find(rect(530,270,134,204,2),2.31).parent<0);
  assert(find(rect(530,270,134,105),2.31).parent<0);
  auto sparse=p;sparse.mask.assign(W*H,0);assert(find(sparse,2.31).parent<0);
  auto malformed=p;malformed.mask.pop_back();assert(find(malformed,2.31).parent<0);
  assert(b131::select({p},W,H,632,[](int x,int){return x<596?1.7:3.1;}).parent<0);
  auto upper=rect(530,270,134,102),lower=rect(530,372,134,102);
  const auto ok=[](){return true;};
  auto a=b131::children(p,{upper,lower},W,H,ok);
  assert(a.valid()&&a.lower==1&&a.upper==0&&a.evidence.parent_coverage==1.);
  {
    std::vector<SegInstance> masks{upper,lower};
    for(int layer=0;layer<2;++layer){
      assert(b131::allowSegRoi(true,a,masks,layer,-1));
      assert(!b131::allowSegRoi(false,a,masks,layer,-1));
      assert(!b131::allowSegRoi(true,a,masks,layer,0));
    }
    assert(!b131::allowSegRoi(true,{},masks,0,-1));
    auto bad=a;bad.evidence.valid=false;
    assert(!b131::allowSegRoi(true,bad,masks,0,-1));
    masks[0].box.class_id=2;
    assert(!b131::allowSegRoi(true,a,masks,0,-1));
    masks[1].box.class_id=2;
    assert(!b131::allowSegRoi(true,a,masks,1,-1));
    masks.clear();
    assert(!b131::allowSegRoi(true,a,masks,0,-1));
  }
  std::array<std::array<double,4>,2> boxes{{{{530,372,664,474}},{{530,270,664,372}}}};
  assert(b131::agrees(a,{upper,lower},boxes));
  std::swap(boxes[0],boxes[1]);assert(!b131::agrees(a,{upper,lower},boxes));
  assert(!b131::children(p,{upper,lower},W,H,[](){return false;}).valid());
  assert(!b131::children(p,{upper,lower,upper},W,H,ok).valid());
  assert(!b131::children(p,{upper},W,H,ok).valid());
  assert(!b131::children(p,{upper,rect(530,372,134,102,2)},W,H,ok).valid());
  assert(!b131::children(p,{upper,rect(530,372,134,102,0)},W,H,ok).valid());
  assert(!b131::children(p,{rect(530,270,67,204),rect(597,270,67,204)},W,H,ok).valid());
  // A selection never carries a mask or evidence into the next acquisition.
  assert(b131::select({},W,H,632,[](int,int){return 2.31;}).parent<0);
  auto e=find(rect(1088,512,125,190),2.3);
  assert(e.parent==0&&e.tile.x+e.tile.w<=W&&e.tile.y+e.tile.h<=H);
  assert(!b131::supportsLayers(false,true,true,0.));
  assert(!b131::supportsLayers(false,true,false,.05));
  assert(b131::supportsLayers(false,true,true,.05));
  assert(b131::supportsLayers(true,false,false,0.));
  std::atomic<int> completed{0};
  std::vector<int> written;
  {
    b131::Capture recorder(true);
    for(int i=0;i<7;++i)
      recorder.offer(i*33000000LL,i==3,false,[&,i]{written.push_back(i);++completed;});
    assert(recorder.count()==5&&recorder.dropped()==0);
    // Let the bounded writer drain before the independent manual burst.
    while(completed.load()<5)std::this_thread::yield();
    assert(recorder.wants());
    recorder.offer(900000000LL,true,false,[&]{written.push_back(7);});
    assert(recorder.count()==5); // cooldown, retained only for a manual mark
    recorder.offer(1000000000LL,false,true,[&]{written.push_back(8);});
  }
  assert((written==std::vector<int>{1,2,3,4,5,6,7,8}));
  {
    std::atomic<int> done{0};
    b131::Capture recorder(true);
    for(int i=0;i<9;++i)
      recorder.offer(i*33000000LL,true,false,[&]{++done;},i>=3);
    // A split inside the high-box cooldown gets a burst of its own, once.
    assert(recorder.count()==6&&recorder.dropped()==0);
  }
  {
    std::atomic<int> done{0};
    b131::Capture recorder(true);
    for(int i=0;i<40;++i)
      recorder.offer(i*33000000LL,false,true,[&]{++done;});
    assert(recorder.count()==3);
    recorder.offer(1600000000LL,false,true,[&]{++done;});
    assert(recorder.count()==6);
  }
  b131::Capture disabled(false);assert(!disabled.wants());
  std::cout<<"PASS B131 target, layer order, ambiguity, frame isolation, capture and drain\n";
}
