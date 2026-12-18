#pragma once
#include <nvwa_common/b131_far_instance.hpp>
namespace nvwa::b131 {
struct PairSearch {
  int lower=-1,upper=-1;
  Target target{};
  bool valid()const{return lower>=0&&upper>=0&&lower!=upper;}
};

// A crop request only. The two raw instance indices must survive unchanged.
template<class Depth>
PairSearch selectPair(const std::vector<SegInstance>& masks,int w,int h,double fy,Depth depth,
                      const std::vector<SegInstance>* weak=nullptr,bool allow_mixed=false,
                      PairSearch* second=nullptr,PairSearch* third=nullptr,bool include_near=false){
  PairSearch out;
  if(second)*second={};
  if(third)*third={};
  if(w<384||h<384||w>4096||h>4096||!(fy>0.)||!std::isfinite(fy)||masks.size()>32)return out;
  const size_t strong=masks.size();
  const size_t count=strong+std::min(32-strong,weak?weak->size():size_t(0));
  const auto maskAt=[&](size_t i)->const SegInstance&{
    return i<strong?masks[i]:weak->at(i-strong);
  };
  std::vector<double> z(count);
  for(size_t i=0;i<count;++i){
    const auto& m=maskAt(i);const auto& b=m.box;
    if(i>=strong&&std::any_of(masks.begin(),masks.end(),[&](const auto& accepted){
      return accepted.box.class_id<2&&bboxIoU(accepted.box,b)>.45;
    }))continue;
    if(m.mask.size()!=size_t(w)*h||b.class_id<0||b.class_id>1||!std::isfinite(b.score)||
       !(b.x1>=5&&b.y1>=5&&b.x2<=w-5&&b.y2<=h-5&&b.x2-b.x1>=12&&b.y2-b.y1>=12))continue;
    const int step=std::max(1,int(std::ceil(std::sqrt(zoom128::area(b)/320.))));
    std::vector<double> samples;int probes=0;
    for(int y=int(b.y1);y<b.y2;y+=step)for(int x=int(b.x1);x<b.x2;x+=step){
      if(!m.mask[size_t(y)*w+x])continue;
      ++probes;const double v=depth(x,y);
      if(v>.15&&v<=4.)samples.push_back(v);
    }
    if(samples.size()<48||samples.size()<.65*probes)continue;
    auto mid=samples.begin()+samples.size()/2;
    std::nth_element(samples.begin(),mid,samples.end());
    const double d=*mid,height=(b.y2-b.y1)*d/fy;
    if(d<(include_near?1.:1.5)||d>4.||height<.23||height>.52)continue;
    if(std::count_if(samples.begin(),samples.end(),[d](double v){return std::abs(v-d)<.28;})<.75*samples.size())continue;
    z[i]=d;
  }
  double best=-1.;
  std::vector<std::pair<double,PairSearch>> alternatives;
  for(size_t i=0;i<count;++i)for(size_t j=0;j<count;++j){
    if((i>=strong)==(j>=strong)&&weak)continue; // second pass needs one accepted Seg
    if(!z[i]||!z[j]||std::abs(z[i]-z[j])>.18)continue;
    const auto& a=maskAt(i).box;const auto& b=maskAt(j).box;
    const double d=.5*(z[i]+z[j]),dy=.5*(a.y1+a.y2-b.y1-b.y2)*d/fy;
    const double width=std::min(a.x2-a.x1,b.x2-b.x1);
    if((!allow_mixed&&a.class_id!=b.class_id)||dy<.24||dy>.46||
       std::abs(a.x1+a.x2-b.x1-b.x2)>.65*width||
       std::max(a.x2-a.x1,b.x2-b.x1)>1.6*width||
       zoom128::intersectionArea(a,b)>.22*std::min(zoom128::area(a),zoom128::area(b)))continue;
    const double left=std::min(a.x1,b.x1),right=std::max(a.x2,b.x2);
    const double height=a.y2-b.y1;
    const int side=std::min({w,h,std::clamp(int(std::ceil(1.4*std::max(height,right-left))),384,640)});
    const int x=std::clamp(int(.5*(left+right-side)),0,w-side);
    const int y=std::clamp(int(.5*(a.y2+b.y1-side)),0,h-side);
    if(left<x+5||right>x+side-5||b.y1<y+5||a.y2>y+side-5)continue;
    const double score=a.score+b.score-std::abs(dy-.35)-std::abs(z[i]-z[j]);
    const PairSearch candidate{int(i),int(j),{-1,d,height*d/fy,{x,y,side,side}}};
    if(score>best){out=candidate;best=score;}
    if((second||third)&&i<strong&&j<strong)alternatives.emplace_back(score,candidate);
  }
  if((second||third)&&out.valid()){
    const auto distinct=[&](int a,int b){
      if(a==b)return false;
      const auto& x=maskAt(a).box;
      const auto& y=maskAt(b).box;
      return zoom128::intersectionArea(x,y)<.25*std::min(zoom128::area(x),zoom128::area(y));
    };
    PairSearch runner;
    double second_score=-1.;
    for(const auto& [score,pair]:alternatives)
      if(score>second_score&&distinct(pair.lower,out.lower)&&distinct(pair.lower,out.upper)&&
         distinct(pair.upper,out.lower)&&distinct(pair.upper,out.upper)){
        runner=pair;
        second_score=score;
      }
    if(second)*second=runner;
    if(third&&runner.valid()){
      double score_best=-1.;
      for(const auto& [score,pair]:alternatives)
        if(score>score_best&&distinct(pair.lower,out.lower)&&distinct(pair.lower,out.upper)&&
           distinct(pair.upper,out.lower)&&distinct(pair.upper,out.upper)&&
           distinct(pair.lower,runner.lower)&&distinct(pair.lower,runner.upper)&&
           distinct(pair.upper,runner.lower)&&distinct(pair.upper,runner.upper)){
          *third=pair;score_best=score;
        }
    }
  }
  return out;
}

// Each raw instance provides its own layer anchor. Only take a unique
// same-class local mask that agrees with this anchor and excludes its sibling.
inline std::array<int,2> pairCropMasks(const PairSearch& pair,const std::vector<SegInstance>& raw,
    const std::vector<SegInstance>& local,int w,int h,
    const std::vector<SegInstance>* weak=nullptr){
  std::array<int,2> selected{{-1,-1}};
  if(!pair.valid()||size_t(std::max(pair.lower,pair.upper))>=raw.size()+(weak?weak->size():0)||
     local.size()>16||w<=0||h<=0)return selected;
  const auto boxAt=[&](size_t i)->const PoseBox&{
    return i<raw.size()?raw[i].box:weak->at(i-raw.size()).box;
  };
  const int indices[]={pair.lower,pair.upper};
  for(int k=0;k<2;++k){
    const auto& anchor=boxAt(indices[k]);
    const auto& other=boxAt(indices[1-k]);
    for(size_t i=0;i<local.size();++i){
      const auto& mask=local[i];
      if(mask.mask.size()!=size_t(w)*h||mask.box.class_id!=anchor.class_id||
         !(bboxIoU(mask.box,anchor)>=.60)||!(bboxIoU(mask.box,other)<=.20))continue;
      if(selected[k]>=0){selected[k]=-1;break;}
      selected[k]=int(i);
    }
  }
  return selected;
}

inline Children associatePair(const PairSearch& pair,const std::vector<SegInstance>& raw,
    const std::vector<SegInstance>& local,const std::vector<PoseBox>& det,
    const std::vector<int>& matches,int w,int h){
  Children fail;fail.reason="PAIR_NO_UNIQUE_MATCH";
  if(!pair.valid()||size_t(std::max(pair.lower,pair.upper))>=raw.size()||
     local.size()!=matches.size()||local.size()>16||w<=0||h<=0)return fail;
  std::array<int,2> ids{{-1,-1}};
  for(int k=0;k<2;++k){
    const auto& src=raw[k?pair.upper:pair.lower];
    for(size_t i=0;i<local.size();++i){
      const auto& m=local[i];const int pi=matches[i];
      if(pi<0||size_t(pi)>=det.size()||m.box.class_id!=src.box.class_id||
         det[pi].class_id!=src.box.class_id||m.mask.size()!=size_t(w)*h||
         !(bboxIoU(src.box,m.box)>=.50)||!(bboxIoU(det[pi],m.box)>=.45))continue;
      if(ids[k]>=0)return fail;
      ids[k]=int(i);
    }
  }
  if(ids[0]<0||ids[1]<0||matches[ids[0]]==matches[ids[1]])return fail;
  return {ids[0],ids[1],{},"PAIR_DET_SEG"};
}
}
