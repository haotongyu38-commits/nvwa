#pragma once
#include <nvwa_common/yolo_seg_decode.hpp>
#include <nvwa_common/preview_assignment.hpp>
#include <algorithm>
#include <cmath>
#include <array>
#include <cstdint>
#include <functional>
#include <numeric>
#include <optional>
#include <string>
#include <vector>
namespace nvwa::b132 {
using Box=std::array<double,4>;
inline double area(const Box& b){return std::max(0.,b[2]-b[0])*std::max(0.,b[3]-b[1]);}
inline double intersection(const Box& a,const Box& b){return std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));}
inline double iou(const Box& a,const Box& b){const double n=intersection(a,b);return n/std::max(1.,area(a)+area(b)-n);}
inline Box joined(const Box& a,const Box& b){return {std::min(a[0],b[0]),std::min(a[1],b[1]),std::max(a[2],b[2]),std::max(a[3],b[3])};}
inline constexpr int kPoseRgbdSource=5; // global Pose index with a current RGB-D seam
struct ObservedLayer {
 int index=-1,color=-1,source=0; // 0 raw Seg, 1 weak Seg, 2 crop Seg
 Box box{};double score=0.,depth=0.,valid_fraction=0.,coherent_fraction=0.;
 int points=0;bool vertical_clipped=false;
 // Native-image columns shared across all masks. Each entry spans foreground only.
 int first_column=0;
 std::vector<std::array<int,2>> column_span{};
};
struct PairObservation {
 std::array<ObservedLayer,2> layer; // lower, upper; real current instances
 Box box{};std::string code;double score=0.,depth=0.;bool bottom_occluded=false,depth_unavailable=false,foreground_seam=false;
 bool contact_supported=false; // measured across the seam, never inferred from box overlap
 bool native_contact=false; // same-frame full-image masks, independent of the early card vote
 bool material_checked=false; // this pair alone has two independently sampled uniform masks
};
struct ObservationAudit {int masks=0,depth_rejected=0,size_rejected=0,duplicates=0,edges=0,ambiguous=0,recovery_layers=0,native_contacts=0;};
template<class Depth>
std::optional<ObservedLayer> observeLayer(const SegInstance& m,int index,int source,int w,int h,double fy,Depth depth,ObservationAudit& audit,bool allow_recovery=false){
 ++audit.masks;const auto& b=m.box;
 if(w<32||h<32||w>4096||h>4096||!(fy>0.)||!std::isfinite(fy)||
    m.mask.size()!=size_t(w)*h||b.class_id<0||b.class_id>1||
    !(b.score>=.30f&&b.score<=1.f)||!std::isfinite(b.x1)||!std::isfinite(b.y1)||
    !std::isfinite(b.x2)||!std::isfinite(b.y2)||b.x1<0||b.y1<0||b.x2>w||b.y2>h||
    b.x2-b.x1<16||b.y2-b.y1<16)return {};
 const int x0=std::max(1,int(std::ceil(b.x1))),y0=std::max(1,int(std::ceil(b.y1)));
 const int x1=std::min(w-1,int(std::ceil(b.x2))),y1=std::min(h-1,int(std::ceil(b.y2)));
 const int step=std::max(1,int(std::ceil(std::sqrt(double((x1-x0)*(y1-y0))/400.))));
 std::vector<double> z;int probes=0;
 for(int y=y0;y<y1;y+=step)for(int x=x0;x<x1;x+=step){
   const size_t p=size_t(y)*w+x;
   if(!m.mask[p]||!m.mask[p-1]||!m.mask[p+1]||!m.mask[p-w]||!m.mask[p+w])continue;
   ++probes;const double value=depth(x,y);
   if(std::isfinite(value)&&value>=.30&&value<=4.)z.push_back(value);
 }
 if(z.size()<24||z.size()<(allow_recovery?.25:.60)*probes){++audit.depth_rejected;return {};}
 bool recovery=z.size()<.60*probes;
 std::sort(z.begin(),z.end());const double median=z[z.size()/2];
 const auto coherent=std::count_if(z.begin(),z.end(),[&](double v){return std::abs(v-median)<=.25;});
 if(coherent<.80*z.size()){++audit.depth_rejected;return {};}
 const bool vc=b.y1<3||b.y2>h-3,hc=b.x1<3||b.x2>w-3;
 const double mh=(b.y2-b.y1)*median/fy,mw=(b.x2-b.x1)*median/fy;
 if(mh<(vc?.10:(allow_recovery?.18:.23))||mh>.56||mw<(hc?.035:.13)||mw>.64){++audit.size_rejected;return {};}
 recovery=recovery||(!vc&&mh<.23);
 if(recovery)++audit.recovery_layers;
 ObservedLayer layer{index,b.class_id,source,{b.x1,b.y1,b.x2,b.y2},recovery?std::min(double(b.score),.49):double(b.score),median,
   double(z.size())/std::max(1,probes),double(coherent)/z.size(),int(z.size()),vc};
 constexpr int stride=8;
 layer.first_column=(x0+stride-1)/stride;
 for(int column=layer.first_column;column*stride<x1;++column){
   const int x=column*stride;
   int top=y0,bottom=y1-1;
   while(top<y1&&!m.mask[size_t(top)*w+x])++top;
   while(bottom>top&&!m.mask[size_t(bottom)*w+x])--bottom;
   layer.column_span.push_back({top,bottom});
 }
 return layer;
}
// Oblique cube edges can overlap in bounding-box coordinates even when
// adjacent masks meet cleanly at the same x. Require distributed support.
inline bool maskContact(const ObservedLayer& lo,const ObservedLayer& hi,double metres_per_pixel){
 const int begin=std::max(lo.first_column,hi.first_column);
 const int end=std::min(lo.first_column+int(lo.column_span.size()),
                        hi.first_column+int(hi.column_span.size()));
 int supported=0;
 for(int c=begin;c<end;++c){
   const auto& lower=lo.column_span[c-lo.first_column];
   const auto& upper=hi.column_span[c-hi.first_column];
   if((lower[1]-lower[0])*metres_per_pixel<.10||
      (upper[1]-upper[0])*metres_per_pixel<.10)continue;
   const double gap=(lower[0]-upper[1]-1)*metres_per_pixel;
   if(gap>=-.035&&gap<=.055)++supported;
 }
 return supported>=4&&supported*3>=2*(end-begin);
}
inline bool duplicateLayer(const ObservedLayer& l,const ObservedLayer& k){
 return iou(l.box,k.box)>.60||
   (intersection(l.box,k.box)>.85*std::min(area(l.box),area(k.box))&&
    std::min(l.box[3]-l.box[1],k.box[3]-k.box[1])>.65*std::max(l.box[3]-l.box[1],k.box[3]-k.box[1]));
}
inline double observedPairWeight(const ObservedLayer& a,const ObservedLayer& b,double fy,bool require_contact=false){
   const auto& lo=a.box[1]>b.box[1]?a:b;const auto& hi=a.box[1]>b.box[1]?b:a;
   const double width=std::min(lo.box[2]-lo.box[0],hi.box[2]-hi.box[0]);
   const double horizontal=std::max(0.,std::min(lo.box[2],hi.box[2])-std::max(lo.box[0],hi.box[0]))/width;
   const double z=.5*(lo.depth+hi.depth),gap=(lo.box[1]-hi.box[3])*z/fy;
   const double span=(lo.box[3]-hi.box[1])*z/fy;
   if(horizontal<.55||std::abs(lo.depth-hi.depth)>.28||gap>.10||
      span<((lo.vertical_clipped||hi.vertical_clipped)?.28:.48)||span>.90)return -1.;
   if((require_contact||gap<-.09||intersection(lo.box,hi.box)>.22*std::min(area(lo.box),area(hi.box)))&&
      !maskContact(lo,hi,z/fy))return -1.;
   return 2.+std::min(lo.score,hi.score)+.35*horizontal-2.*std::abs(gap)-std::abs(lo.depth-hi.depth);
}

// A higher-scoring crop may span the seam and suppress a good native mask.
// Reconsider only isolated vertices, never competing or already paired ones.
inline void retryNativeContacts(const std::vector<ObservedLayer>& layers,std::vector<ObservedLayer>& kept,
    double fy,std::vector<std::vector<double>>& weight,ObservationAudit& audit){
 const int n=int(kept.size());
 if(n<2||n>=32||layers.size()==kept.size()||
    std::none_of(kept.begin(),kept.end(),[](const auto& x){return x.source==2;}))return;
 struct Group {const ObservedLayer* raw=nullptr;bool crop=false,blocked=false;int partner=-1;};
 std::vector<Group> groups(n);
 std::vector<int> owner(layers.size(),-1);
 for(size_t k=0;k<layers.size();++k){
   const auto& l=layers[k];
   for(int i=0;i<n;++i)if(duplicateLayer(l,kept[i])){
     if(owner[k]>=0)return; // a suppressed box overlaps two distinct objects
     owner[k]=i;
   }
   if(owner[k]<0)return;
   const auto& best=kept[owner[k]];auto& g=groups[owner[k]];
   if(l.color!=best.color||iou(l.box,best.box)<.75||std::abs(l.depth-best.depth)>.08)g.blocked=true;
   if(l.source==0&&!g.raw)g.raw=&l;
   else if(l.source==2&&!g.crop)g.crop=true;
   else g.blocked=true; // weak source or more than one detection per source
 }
 for(int i=0;i<n;++i){
   auto& g=groups[i];
   if(g.blocked||!g.raw||g.raw->score<.70||
      std::any_of(weight[i].begin(),weight[i].end(),[](double w){return w>0.;}))continue;
   // Check all original proposals, even ones that lost suppression.
   for(size_t k=0;k<layers.size();++k)if(owner[k]!=i&&observedPairWeight(*g.raw,layers[k],fy)>0.){
     if(g.partner>=0&&g.partner!=owner[k]){g.partner=-1;break;}
     g.partner=owner[k];
   }
 }
 for(int i=0;i<n;++i){
   const int j=groups[i].partner;
   if(j<=i||groups[j].partner!=i||(kept[i].source!=2&&kept[j].source!=2))continue;
   const auto& a=*groups[i].raw;const auto& b=*groups[j].raw;
   const double score=observedPairWeight(a,b,fy,true);
   if(a.index==b.index||!(score>0.))continue;
   kept[i]=a;kept[j]=b;weight[i][j]=weight[j][i]=score;
   ++audit.edges;++audit.native_contacts;
 }
}
// Pair only current independent YOLO instances. Resolve each small connected
// component jointly; no instance can belong to two towers. Ties are UNKNOWN.
inline std::vector<PairObservation> associateLayers(std::vector<ObservedLayer> layers,double fy,ObservationAudit& audit){
 std::vector<PairObservation> out;if(layers.size()>64||!(fy>0.))return out;
 std::stable_sort(layers.begin(),layers.end(),[](const auto& a,const auto& b){return a.score>b.score;});
 std::vector<ObservedLayer> kept;
 for(const auto& l:layers){
   bool duplicate=false;
   for(const auto& k:kept)if(duplicateLayer(l,k)){duplicate=true;break;}
   if(duplicate)++audit.duplicates;else if(kept.size()<32)kept.push_back(l);
 }
 const int n=int(kept.size());
 std::vector<std::vector<double>> weight(n,std::vector<double>(n,-1.));
 for(int i=0;i<n;++i)for(int j=i+1;j<n;++j){
   const double score=observedPairWeight(kept[i],kept[j],fy);
   if(score>0.){weight[i][j]=weight[j][i]=score;++audit.edges;}
 }
 retryNativeContacts(layers,kept,fy,weight,audit);
 std::vector<bool> visited(n);
 for(int root=0;root<n;++root)if(!visited[root]){
   std::vector<int> c{root};visited[root]=true;
   for(size_t k=0;k<c.size();++k)for(int j=0;j<n;++j)
     if(!visited[j]&&weight[c[k]][j]>0){visited[j]=true;c.push_back(j);}
   if(c.size()<2)continue;
   if(c.size()>10){++audit.ambiguous;continue;} // bounded CPU, no greedy overflow
   const int count=1<<c.size();
   auto solve=[&](int ban_a,int ban_b,std::vector<int>* choice){
     std::vector<double> dp(count,-1.);std::vector<int> pick(count,-1);dp[0]=0.;
     std::function<double(int)> best=[&](int mask){
       if(dp[mask]>=0)return dp[mask];
       int a=0;while(!(mask&(1<<a)))++a;
       double score=best(mask^(1<<a));
       for(int b=a+1;b<int(c.size());++b)if((mask&(1<<b))&&weight[c[a]][c[b]]>0&&
           !((a==ban_a&&b==ban_b)||(b==ban_a&&a==ban_b))){
         const double value=weight[c[a]][c[b]]+best(mask^(1<<a)^(1<<b));
         if(value>score){score=value;pick[mask]=b;}
       }
       return dp[mask]=score;
     };
     const double value=best(count-1);if(choice)*choice=std::move(pick);return value;
   };
   std::vector<int> pick;const double best=solve(-1,-1,&pick);
   std::vector<std::array<int,2>> selected;
   for(int mask=count-1;mask;){int a=0;while(!(mask&(1<<a)))++a;int b=pick[mask];mask^=1<<a;if(b>=0){mask^=1<<b;selected.push_back({a,b});}}
   bool ambiguous=false;
   for(const auto& p:selected)if(best-solve(p[0],p[1],nullptr)<.15){ambiguous=true;break;}
   if(ambiguous){++audit.ambiguous;continue;}
   for(const auto& p:selected){auto a=kept[c[p[0]]],b=kept[c[p[1]]];if(a.box[1]<b.box[1])std::swap(a,b);
     out.push_back({{a,b},joined(a.box,b.box),std::string{a.color?'B':'R',b.color?'B':'R'},std::min(a.score,b.score),.5*(a.depth+b.depth)});
     const bool contact=a.source!=1&&b.source!=1&&!a.vertical_clipped&&!b.vertical_clipped&&
       out.back().score>=.50&&maskContact(a,b,out.back().depth/fy);
     out.back().contact_supported=contact&&out.back().score>=.80;
     out.back().native_contact=contact&&a.source==0&&b.source==0;
   }
 }
 std::sort(out.begin(),out.end(),[](const auto& a,const auto& b){return a.box[0]<b.box[0];});
 return out;
}
struct UnpairedRoi {int parent=-1,x=0,y=0,side=0;double depth=0.,height=0.;};
// An unpaired real instance must not be starved by already separated neighbors.
// This is a real crop inference request, never a synthetic split detection.
template<class Depth>
std::optional<UnpairedRoi> unpairedRoi(const std::vector<SegInstance>& masks,
    const std::vector<int>& paired,int w,int h,double fy,Depth depth){
 if(w<384||h<384||w>4096||h>4096||masks.size()>32||!(fy>0.)||!std::isfinite(fy))return {};
 std::optional<UnpairedRoi> result;double best=-1.;
 for(size_t i=0;i<masks.size();++i){
   const auto& m=masks[i];const auto& b=m.box;
   if(std::find(paired.begin(),paired.end(),int(i))!=paired.end()||
      m.mask.size()!=size_t(w)*h||b.class_id<0||b.class_id>1||!(b.score>=.50&&b.score<=1.)||
      !(b.x1>=0&&b.y1>=0&&b.x2<=w&&b.y2<=h)||b.x2-b.x1<20||b.y2-b.y1<20)continue;
   const int step=std::max(1,int(std::ceil(std::sqrt(double((b.x2-b.x1)*(b.y2-b.y1))/256.))));
   std::vector<double> z;int count=0;
   for(int y=int(b.y1);y<b.y2;y+=step)for(int x=int(b.x1);x<b.x2;x+=step){
     if(!m.mask[size_t(y)*w+x])continue;
     ++count;const double value=depth(x,y);
     if(std::isfinite(value)&&value>=.30&&value<=4.)z.push_back(value);
   }
   // This only requests inference. Sparse depth is NOT admitted as a tower.
   if(z.size()<32||z.size()<.25*count)continue;
   std::sort(z.begin(),z.end());const double median=z[z.size()/2],height=(b.y2-b.y1)*median/fy;
   if(height<.20||height>.95||std::count_if(z.begin(),z.end(),[&](double v){return std::abs(v-median)<.28;})<.8*z.size())continue;
   const double score=b.score-std::min(std::abs(height-.35),std::abs(height-.70));
   if(score<=best)continue;
   const double partner=height<.48?.40*fy/median:0.;
   const int side=std::min({w,h,std::max(384,int(std::ceil(1.2*std::max(double(b.x2-b.x1),b.y2-b.y1+partner))))});
   const int x=std::clamp(int((b.x1+b.x2-side)*.5),0,w-side),y=std::clamp(int((b.y1+b.y2-side)*.5),0,h-side);
   if(b.x1<x||b.x2>x+side||b.y1<y||b.y2>y+side)continue;
   result=UnpairedRoi{int(i),x,y,side,median,height};best=score;
 }
 return result;
}
struct ViewObservation {Box box{};std::string code;double score=0.,depth=0.;bool geometric=false;uint64_t geometric_identity=0;std::optional<PairObservation> pair;};
struct ViewTrack {size_t observation=0;uint64_t id=0;bool weak=false,reacquired=false,motion_matched=false,consecutive_contact=false;};
// Optional global image motion between consecutive acquisitions. Matrix
// maps native pixels to native pixels. It is never applied to output boxes.
struct PairMotion {
 int64_t from=0,to=0;
 std::array<double,6> affine{};
 bool allow_face_match=false;
 bool usable(int64_t previous,int64_t current)const{
   if(from<=0||to<=from||to-from>120000000LL||from!=previous||to!=current)return false;
   const auto& a=affine;
   if(!std::all_of(a.begin(),a.end(),[](double v){return std::isfinite(v);}))return false;
   const double det=a[0]*a[4]-a[1]*a[3];
   return det>=.64&&det<=1.44&&a[0]>.7&&a[4]>.7&&
     std::abs(a[1])<.32&&std::abs(a[3])<.32;
 }
 Box project(const Box& b)const{
   Box out{{1e9,1e9,-1e9,-1e9}};
   for(double x:{b[0],b[2]})for(double y:{b[1],b[3]}){
     const auto& a=affine;
     const double u=a[0]*x+a[1]*y+a[2],v=a[3]*x+a[4]*y+a[5];
     out[0]=std::min(out[0],u);out[1]=std::min(out[1],v);
     out[2]=std::max(out[2],u);out[3]=std::max(out[3],v);
   }
   return out;
 }
};
// ByteTrack-style two-stage association. Only a current observation is output.
// Predicted positions and unmatched tracks are association memory, never boxes.
class ObservationTracker {
 struct Entry {uint64_t id;ViewObservation observation;int64_t seen;int streak;bool confirmed;double vx=0.,vy=0.;bool needs_pair=false;};
 std::vector<Entry> entries_;uint64_t serial_=0;int64_t last_=0;
 static bool valid(const ViewObservation& o){return area(o.box)>0&&
   std::all_of(o.box.begin(),o.box.end(),[](double v){return std::isfinite(v);})&&
   !o.code.empty()&&o.code.size()<=3&&std::all_of(o.code.begin(),o.code.end(),[&](char c){return c=='R'||c=='B'||(o.geometric&&c=='T');})&&
   std::isfinite(o.depth)&&o.depth>.0&&std::isfinite(o.score)&&o.score>=.30&&o.score<=1.;}
 static bool strongPair(const ViewObservation& o,bool allow_pose=false){
   if(!o.pair||!valid(o)||o.score<.50)return false;
   const auto& p=*o.pair;
   if(p.bottom_occluded||p.depth_unavailable||p.code.size()!=2||p.code!=o.code||
      !(p.score>=.50&&p.score<=1.&&p.depth>=.30&&p.depth<=4.))return false;
   for(int k=0;k<2;++k){
     const auto& l=p.layer[k];
     const bool pose=allow_pose&&k==0&&l.source==kPoseRgbdSource&&p.contact_supported&&
                     p.layer[1].source==0&&p.layer[1].color!=l.color;
     if(l.source<0||(l.source>2&&!pose)||!(l.score>=.50&&l.score<=1.)||
        !(l.depth>=.30&&l.depth<=4.)||!(area(l.box)>0.)||
        (l.color!=0&&l.color!=1)||p.code[k]!=(l.color?'B':'R'))return false;
   }
   return true;
 }
 static bool samePair(const ViewObservation& a,const ViewObservation& b,const PairMotion* motion=nullptr,bool allow_pose=false){
   if(!strongPair(a,allow_pose)||!strongPair(b,allow_pose)||a.code!=b.code||std::abs(a.pair->depth-b.pair->depth)>.15)return false;
   for(int k=0;k<2;++k){
     const auto& x=a.pair->layer[k];const auto& y=b.pair->layer[k];
     if(!(iou(x.box,motion?motion->project(y.box):y.box)>=.50)||std::abs(x.depth-y.depth)>.18)return false;
   }
   return true;
 }
 // A native mask can change from two visible faces to a single face.
 // Only continue an already confirmed, unambiguous image track. The upper
 // layer must register well and the lower must retain both horizontal
 // boundaries and the *same* outer edge as the upper in both frames.
 static bool sameVisibleFace(const ViewObservation& cur,const ViewObservation& prev,const PairMotion& motion){
   if(!motion.allow_face_match||cur.geometric||prev.geometric||
      !strongPair(cur)||!strongPair(prev)||cur.code!=prev.code||
      !cur.pair->native_contact||!prev.pair->native_contact||
      cur.pair->material_checked||prev.pair->material_checked||
      cur.pair->foreground_seam||prev.pair->foreground_seam)return false;
   const auto& a=cur.pair->layer;const auto& b=prev.pair->layer;
   for(int k=0;k<2;++k){
     if(a[k].source!=0||b[k].source!=0||a[k].vertical_clipped||b[k].vertical_clipped||
        b[k].score<.80||std::abs(a[k].depth-b[k].depth)>.12)return false;
   }
   const Box lo=motion.project(b[0].box),hi=motion.project(b[1].box);
   const Box& l=a[0].box;const Box& u=a[1].box;
   const double width=l[2]-l[0],height=l[3]-l[1],old_width=lo[2]-lo[0];
   if(a[1].score<.80||iou(u,hi)<.80||width<24.||height<24.||
      width<.45*old_width||width>.75*old_width||intersection(l,lo)<.90*area(l)||
      std::abs(l[1]-lo[1])>.10*height||std::abs(l[3]-lo[3])>.10*height||
      std::abs(width-(u[2]-u[0]))>.20*width)return false;
   for(int side:{0,2}){
     if(std::abs(l[side]-lo[side])<=.10*width&&std::abs(lo[side]-hi[side])<=.15*width&&
        std::abs(l[side]-u[side])<=.15*width)return true;
   }
   return false;
 }
 // The tracker has already seen two independent frames by the time
 // it emits its first pair. Count both only for unique, measured contacts.
 static bool contactVote(const ViewObservation& o){
   return !o.geometric&&o.pair&&o.pair->contact_supported;
 }
 public:
 // A silent world origin change does not interrupt the optical stream.
 // Drop the geometry namespace so a recycled world ID cannot bypass color.
 void clearGeometryIds(){
   for(auto& e:entries_){e.observation.geometric_identity=0;e.observation.geometric=false;}
 }
 // A local VO restart invalidates every world estimate. Keep only a one-shot
 // image-space identity match, never a position prediction or a hold.
 void resetReference(int64_t now){
   if(now<=last_){reset();return;}
   entries_.erase(std::remove_if(entries_.begin(),entries_.end(),[&](const Entry& e){
     return !e.confirmed||now-e.seen>150000000LL||!strongPair(e.observation);
   }),entries_.end());
   for(auto& e:entries_){
     e.needs_pair=true;e.vx=e.vy=0.;e.streak=0;
     e.observation.geometric=false;e.observation.geometric_identity=0;
     e.observation.box=e.observation.pair->box;e.observation.depth=e.observation.pair->depth;
   }
 }
 template<class Depth>
 std::vector<PairObservation> recoverPixelPair(const std::vector<PairObservation>& current,
     std::vector<PoseBox> pixels,int w,int h,Depth depth,int64_t now)const{
   std::vector<PairObservation> out;
   if(pixels.size()>96||w<32||h<32||now<=last_)return out;
   std::stable_sort(pixels.begin(),pixels.end(),[](const auto& a,const auto& b){return a.score>b.score;});
   std::vector<PoseBox> boxes;
   for(const auto& p:pixels){
     if(p.class_id<0||p.class_id>1||p.score<.50||p.score>1.||
        !std::isfinite(p.x1)||!std::isfinite(p.y1)||!std::isfinite(p.x2)||!std::isfinite(p.y2)||
        p.x1<0||p.y1<0||p.x2>w||p.y2>h||p.x2-p.x1<16||p.y2-p.y1<16)continue;
     bool duplicate=false;
     for(const auto& q:boxes)if(iou({p.x1,p.y1,p.x2,p.y2},{q.x1,q.y1,q.x2,q.y2})>.60)duplicate=true;
     if(!duplicate&&boxes.size()<32)boxes.push_back(p);
   }
   std::vector<std::array<int,2>> used;
   for(const auto& e:entries_){
     if(e.needs_pair||!e.confirmed||!e.observation.pair||now-e.seen>1500000000LL)continue;
     bool present=false;
     for(const auto& p:current)if(iou(p.box,e.observation.box)>.30)present=true;
     if(present)continue;
     const auto& previous=*e.observation.pair;
     if(previous.material_checked||previous.layer[0].source==kPoseRgbdSource)continue;
     std::array<int,2> match{{-1,-1}};bool ambiguous=false;
     for(int k=0;k<2;++k){
       const auto& old=previous.layer[k];
       double best=.45,second=0.;
       for(size_t i=0;i<boxes.size();++i){
         const auto& b=boxes[i];if(b.class_id!=old.color)continue;
         const double overlap=iou({b.x1,b.y1,b.x2,b.y2},old.box);
         const double ratio=double((b.x2-b.x1)*(b.y2-b.y1))/std::max(1.,area(old.box));
         if(ratio<.5||ratio>2.)continue;
         if(overlap>best){second=best;best=overlap;match[k]=int(i);}
         else second=std::max(second,overlap);
       }
       if(match[k]<0||best-second<.10)ambiguous=true;
     }
     if(ambiguous||match[0]==match[1]||boxes[match[0]].y1<=boxes[match[1]].y1)continue;
     auto pair=previous;bool missing=false,conflict=false;double observed_z=0.;int measured=0;
     for(int k=0;k<2;++k){
       const auto& b=boxes[match[k]];std::vector<double> values;
       for(int y=0;y<3;++y)for(int x=0;x<3;++x){
         const double z=depth(int(b.x1+(.3+.2*x)*(b.x2-b.x1)),int(b.y1+(.3+.2*y)*(b.y2-b.y1)));
         if(std::isfinite(z)&&z>=.30&&z<=4.)values.push_back(z);
       }
       if(values.size()<5)missing=true;
       else{
         std::sort(values.begin(),values.end());const double z=values[values.size()/2];
         if(std::abs(z-e.observation.depth)>.30)conflict=true;
         observed_z+=z;++measured;
       }
       auto& layer=pair.layer[k];layer.box={b.x1,b.y1,b.x2,b.y2};
       layer.index=match[k];layer.source=4;layer.score=b.score;
       layer.points=0;layer.column_span.clear();
     }
     if(!missing||conflict)continue;
     pair.box=joined(pair.layer[0].box,pair.layer[1].box);
     pair.score=.49;pair.depth=measured?observed_z/measured:e.observation.depth;
     pair.bottom_occluded=false;pair.depth_unavailable=true;pair.foreground_seam=false;
     out.push_back(std::move(pair));used.push_back(match);
   }
   std::vector<PairObservation> unique;
   for(size_t i=0;i<out.size();++i){
     bool shared=false;
     for(size_t j=0;j<out.size();++j)if(i!=j)
       for(int a:used[i])for(int b:used[j])if(a==b)shared=true;
     if(!shared)unique.push_back(std::move(out[i]));
   }
   return unique;
 }
 template<class Depth>
 std::vector<PairObservation> recoverBottom(const std::vector<PairObservation>& current,
     const std::vector<ObservedLayer>& layers,int w,int h,Depth depth,int64_t now)const{
   std::vector<PairObservation> recovered;
   if(w<32||h<32||layers.size()>64||now<=last_)return recovered;
   struct Candidate {size_t layer;PairObservation pair;};
   std::vector<Candidate> candidates;
   for(const auto& e:entries_){
     if(e.needs_pair||!e.confirmed||!e.observation.pair||now-e.seen>1500000000LL)continue;
     const auto& previous=*e.observation.pair;
     if(previous.material_checked||previous.layer[0].source==kPoseRgbdSource)continue;
     bool paired=false;
     for(const auto& p:current)if(iou(p.box,e.observation.box)>.30){paired=true;break;}
     if(paired)continue;
     std::optional<Candidate> candidate;
     bool ambiguous=false;
     std::array<bool,3> seen_source{};
     for(size_t i=0;i<layers.size();++i){
       const auto& upper=layers[i];const auto& old=previous.layer[1];
       if(upper.color!=old.color||upper.score<.50||std::abs(upper.depth-old.depth)>.20||
          iou(upper.box,old.box)<.45)continue;
       bool used=false;
       for(const auto& p:current)for(const auto& l:p.layer)
         if(iou(l.box,upper.box)>.60)used=true;
       if(used)continue;
       const double scale=(upper.box[2]-upper.box[0])/(old.box[2]-old.box[0]);
       const double height_scale=(upper.box[3]-upper.box[1])/(old.box[3]-old.box[1]);
       if(scale<.75||scale>1.33||height_scale<.75||height_scale>1.33)continue;
       auto lower=previous.layer[0];
       for(int k=0;k<4;++k)
         lower.box[k]=upper.box[k%2]+scale*(lower.box[k]-old.box[k%2]);
       int probes=0,near=0;
       const auto& b=lower.box;
       for(int gy=0;gy<8;++gy)for(int gx=0;gx<8;++gx){
         const int x=int(b[0]+(.15+.70*(gx+.5)/8)*(b[2]-b[0]));
         const int y=int(b[1]+(.15+.70*(gy+.5)/8)*(b[3]-b[1]));
         if(x<0||y<0||x>=w||y>=h)continue;
         ++probes;const double z=depth(x,y);
         if(std::isfinite(z)&&z>.15&&z<upper.depth-.15)++near;
       }
       if(probes<24||near<.55*probes)continue;
       if(upper.source<0||size_t(upper.source)>=seen_source.size()||seen_source[upper.source]){
         ambiguous=true;break;
       }
       seen_source[upper.source]=true;
       lower.index=-1;lower.source=3;lower.points=0;lower.column_span.clear();
       PairObservation p{{lower,upper},joined(lower.box,upper.box),previous.code,.49,upper.depth,true};
       if(candidate){
         // The full-frame and crop networks can see the same middle block.
         // Never merge competing instances from the same detector.
         const auto& other=layers[candidate->layer];
         if(iou(other.box,upper.box)<.80||
            std::abs(other.depth-upper.depth)>.08)ambiguous=true;
         else if(upper.score>other.score)candidate=Candidate{i,std::move(p)};
       }else candidate=Candidate{i,std::move(p)};
     }
     if(candidate&&!ambiguous)candidates.push_back(std::move(*candidate));
   }
   for(size_t i=0;i<candidates.size();++i){
     bool shared=false;
     for(size_t j=0;j<candidates.size();++j)if(i!=j&&
       (candidates[i].layer==candidates[j].layer||
        iou(candidates[i].pair.layer[1].box,candidates[j].pair.layer[1].box)>.60))shared=true;
     if(!shared)recovered.push_back(std::move(candidates[i].pair));
   }
   return recovered;
 }
 void reset(){entries_.clear();last_=0;}
 std::vector<ViewTrack> update(const std::vector<ViewObservation>& observations,int64_t now,const PairMotion& motion={}){
   std::vector<ViewTrack> out;
   if(now<=0||observations.size()>32)return out;
   const int64_t previous_frame=last_;
   if(last_&&now<=last_){reset();return out;}last_=now;
   entries_.erase(std::remove_if(entries_.begin(),entries_.end(),[&](const auto& e){return now-e.seen>(e.needs_pair?150000000LL:1500000000LL);}),entries_.end());
   std::vector<bool> used(entries_.size()),assigned(observations.size());
   for(int phase=0;phase<2;++phase){
     std::vector<size_t> indices;
     for(size_t i=0;i<observations.size();++i){const auto& o=observations[i];
       if(!assigned[i]&&valid(o)&&
          o.score>=(phase?.30:.50)&&(phase?o.score<.50:true))indices.push_back(i);
     }
     std::vector<std::vector<double>> costs(indices.size(),std::vector<double>(entries_.size(),1e6));
     std::vector<std::vector<bool>> compensated(indices.size(),std::vector<bool>(entries_.size()));
     for(size_t i=0;i<indices.size();++i)for(size_t j=0;j<entries_.size();++j)if(!used[j]){
       const auto& o=observations[indices[i]];const auto& e=entries_[j];
       const auto motion_match=[&](){
         if(phase||!e.confirmed||!motion.usable(e.seen,now))return;
         if(!samePair(o,e.observation,&motion)&&
            (e.needs_pair||e.seen!=previous_frame||!sameVisibleFace(o,e.observation,motion)))return;
         costs[i][j]=.5;
         compensated[i][j]=true;
       };
       if(e.needs_pair){
         if(!phase&&samePair(o,e.observation))costs[i][j]=0.;
         else motion_match();
         continue;
       }
       const bool same_geometry=o.geometric&&e.observation.geometric&&o.geometric_identity&&
         o.geometric_identity==e.observation.geometric_identity;
       if((o.code!=e.observation.code&&!same_geometry)||std::abs(o.depth-e.observation.depth)>.40||(phase&&!e.confirmed))continue;
       Box predicted=e.observation.box;const double dt=std::min(.15,(now-e.seen)*1e-9);
       for(int k=0;k<4;++k)predicted[k]+=std::clamp(k%2?e.vy*dt:e.vx*dt,-80.,80.);
       const double overlap=std::max(iou(o.box,predicted),iou(o.box,e.observation.box));
       if(overlap<.30){motion_match();continue;}
       costs[i][j]=1.-overlap+.3*std::abs(o.depth-e.observation.depth);
     }
     // Require mutual uniqueness before assignment. Neither observation order
     // nor a tie breaker may decide which of two adjacent towers inherits an ID.
     std::vector<int> rows(indices.size()),cols(entries_.size());
     if(!phase){
       for(size_t i=0;i<indices.size();++i)for(size_t j=0;j<entries_.size();++j)
         if(costs[i][j]<1.){++rows[i];++cols[j];}
       for(size_t i=0;i<indices.size();++i)for(size_t j=0;j<entries_.size();++j)
         if((entries_[j].needs_pair||compensated[i][j])&&(rows[i]!=1||cols[j]!=1))costs[i][j]=1e6;
     }
     const auto match=previewAssignment(costs,1.0);
     for(size_t i=0;i<indices.size();++i){
       const size_t index=indices[i];const auto& o=observations[index];int found=match[i];
       if(found>=0){
         auto& e=entries_[found];used[found]=true;assigned[index]=true;
         const double dt=(now-e.seen)*1e-9;
         const bool consecutive=!phase&&!e.confirmed&&!e.needs_pair&&e.seen==previous_frame&&
           now-e.seen<=100000000LL&&rows[i]==1&&cols[found]==1&&
           contactVote(o)&&contactVote(e.observation)&&samePair(o,e.observation,nullptr,true);
         const bool reacquired=e.needs_pair;e.needs_pair=false;
         const bool moved=compensated[i][found];
         if(moved)e.vx=e.vy=0.; // do not extrapolate the camera displacement
         if(!moved&&!reacquired&&dt>0&&dt<.20){e.vx=std::clamp(.5*(o.box[0]+o.box[2]-e.observation.box[0]-e.observation.box[2])/dt,-1600.,1600.);e.vy=std::clamp(.5*(o.box[1]+o.box[3]-e.observation.box[1]-e.observation.box[3])/dt,-1600.,1600.);}
         e.streak=now-e.seen<=150000000LL?e.streak+1:1;
         e.confirmed=e.confirmed||o.geometric||(!phase&&e.streak>=2);e.observation=o;e.seen=now;
         if(e.confirmed)out.push_back({index,e.id,bool(phase),reacquired,moved,consecutive});
       }
     }
   }
   entries_.erase(std::remove_if(entries_.begin(),entries_.end(),
     [](const Entry& e){return e.needs_pair;}),entries_.end());
   for(size_t i=0;i<observations.size();++i)if(!assigned[i]&&valid(observations[i])&&observations[i].score>=.50){
     const auto& o=observations[i];entries_.push_back({++serial_,o,now,1,o.geometric});
     if(o.geometric)out.push_back({i,serial_,false});
   }
   return out;
 }
};
} // namespace nvwa::b132
