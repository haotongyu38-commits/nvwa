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
// Resource ceilings are far above the competition field's eight fixed tower
// sites. They bound association work; they are not a three-tower assumption.
inline constexpr size_t kMaxObservedLayers=128;
inline constexpr size_t kMaxObservedGroups=64;
using Box=std::array<double,4>;
inline double area(const Box& b){return std::max(0.,b[2]-b[0])*std::max(0.,b[3]-b[1]);}
inline double intersection(const Box& a,const Box& b){return std::max(0.,std::min(a[2],b[2])-std::max(a[0],b[0]))*std::max(0.,std::min(a[3],b[3])-std::max(a[1],b[1]));}
inline double iou(const Box& a,const Box& b){const double n=intersection(a,b);return n/std::max(1.,area(a)+area(b)-n);}
inline Box joined(const Box& a,const Box& b){return {std::min(a[0],b[0]),std::min(a[1],b[1]),std::max(a[2],b[2]),std::max(a[3],b[3])};}
struct ObservedLayer {
 int index=-1,color=-1,source=0; // 0 raw Seg, 1 weak Seg, 2 crop Seg
 Box box{};double score=0.,depth=0.,valid_fraction=0.,coherent_fraction=0.;
 int points=0;bool vertical_clipped=false;
};
struct PairObservation {
 std::array<ObservedLayer,2> layer; // lower, upper; real current instances
 Box box{};std::string code;double score=0.,depth=0.;
};
// Geometry cards may temporarily include/exclude a top marker. Treat T as an
// unknown slot, but never merge contradictory measured R/B layer colors.
inline bool compatibleTowerCode(const std::string& a,const std::string& b){
 if(a.empty()||b.empty()||a[0]!=b[0])return false;
 if(a.size()>1&&b.size()>1&&a[1]!='T'&&b[1]!='T'&&a[1]!=b[1])return false;
 return true;
}
struct ObservationAudit {
 int masks=0,depth_rejected=0,size_rejected=0,duplicates=0,edges=0,ambiguous=0;
 int max_component_size=0,non_bipartite=0,capacity_rejected=0;
};
template<class Depth>
std::optional<ObservedLayer> observeLayer(const SegInstance& m,int index,int source,int w,int h,double fy,Depth depth,ObservationAudit& audit){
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
 if(z.size()<24||z.size()<.60*probes){++audit.depth_rejected;return {};}
 std::sort(z.begin(),z.end());const double median=z[z.size()/2];
 const auto coherent=std::count_if(z.begin(),z.end(),[&](double v){return std::abs(v-median)<=.25;});
 if(coherent<.80*z.size()){++audit.depth_rejected;return {};}
 const bool vc=b.y1<3||b.y2>h-3,hc=b.x1<3||b.x2>w-3;
 const double mh=(b.y2-b.y1)*median/fy,mw=(b.x2-b.x1)*median/fy;
 if(mh<(vc?.10:.23)||mh>.56||mw<(hc?.035:.13)||mw>.64){++audit.size_rejected;return {};}
 return ObservedLayer{index,b.class_id,source,{b.x1,b.y1,b.x2,b.y2},b.score,median,
   double(z.size())/std::max(1,probes),double(coherent)/z.size(),int(z.size()),vc};
}
// Pair only current independent YOLO instances. Resolve every connected
// component with polynomial-time bipartite assignment. The old subset-DP
// rejected an entire component above ten nodes, which silently made dense
// multi-tower scenes disappear. Ambiguous endpoints are removed locally;
// independent, well-supported pairs in the same component remain available.
inline std::vector<PairObservation> associateLayers(std::vector<ObservedLayer> layers,double fy,ObservationAudit& audit){
 std::vector<PairObservation> out;if(!(fy>0.)||!std::isfinite(fy))return out;
 std::stable_sort(layers.begin(),layers.end(),[](const auto& a,const auto& b){return a.score>b.score;});
 std::vector<ObservedLayer> kept;kept.reserve(std::min(layers.size(),kMaxObservedLayers));
 for(const auto& l:layers){
   bool duplicate=false;
   for(const auto& k:kept)if(iou(l.box,k.box)>.60||
       (intersection(l.box,k.box)>.85*std::min(area(l.box),area(k.box))&&
        std::min(l.box[3]-l.box[1],k.box[3]-k.box[1])>.65*std::max(l.box[3]-l.box[1],k.box[3]-k.box[1]))){duplicate=true;break;}
   if(duplicate){++audit.duplicates;continue;}
   if(kept.size()<kMaxObservedLayers)kept.push_back(l);
   else ++audit.capacity_rejected;
 }
 const int n=int(kept.size());
 std::vector<std::vector<double>> weight(n,std::vector<double>(n,-1.));
 for(int i=0;i<n;++i)for(int j=i+1;j<n;++j){
   const auto& a=kept[i];const auto& b=kept[j];
   const auto& lo=a.box[1]>b.box[1]?a:b;const auto& hi=a.box[1]>b.box[1]?b:a;
   const double width=std::min(lo.box[2]-lo.box[0],hi.box[2]-hi.box[0]);
   if(!(width>0.))continue;
   const double horizontal=std::max(0.,std::min(lo.box[2],hi.box[2])-std::max(lo.box[0],hi.box[0]))/width;
   const double z=.5*(lo.depth+hi.depth),gap=(lo.box[1]-hi.box[3])*z/fy;
   const double span=(lo.box[3]-hi.box[1])*z/fy;
   if(horizontal<.55||std::abs(lo.depth-hi.depth)>.28||gap<-.09||gap>.10||
      span<((lo.vertical_clipped||hi.vertical_clipped)?.28:.48)||span>.90||
      intersection(lo.box,hi.box)>.22*std::min(area(lo.box),area(hi.box)))continue;
   const double score=2.+std::min(lo.score,hi.score)+.35*horizontal-2.*std::abs(gap)-std::abs(lo.depth-hi.depth);
   weight[i][j]=weight[j][i]=score;++audit.edges;
 }
 std::vector<int> color(n,-1);
 for(int root=0;root<n;++root)if(color[root]<0){
   std::vector<int> component{root};color[root]=0;bool bipartite=true;
   for(size_t k=0;k<component.size();++k){
     const int a=component[k];
     for(int b=0;b<n;++b)if(weight[a][b]>0.){
       if(color[b]<0){color[b]=1-color[a];component.push_back(b);}
       else if(color[b]==color[a])bipartite=false;
     }
   }
   audit.max_component_size=std::max(audit.max_component_size,int(component.size()));
   if(component.size()<2)continue;
   if(!bipartite){++audit.non_bipartite;++audit.ambiguous;continue;}
   std::vector<int> left,right;
   for(const int i:component)(color[i]==0?left:right).push_back(i);
   const auto solve=[&](const std::vector<int>& lhs,const std::vector<int>& rhs,
                        int ban_a,int ban_b,std::vector<std::array<int,2>>* selected){
     std::vector<std::vector<double>> cost(lhs.size(),std::vector<double>(rhs.size(),1e6));
     for(size_t i=0;i<lhs.size();++i)for(size_t j=0;j<rhs.size();++j){
       const int a=lhs[i],b=rhs[j];
       if(weight[a][b]>0.&&!((a==ban_a&&b==ban_b)||(a==ban_b&&b==ban_a)))
         cost[i][j]=-weight[a][b];
     }
     const auto assignment=previewAssignment(cost,1.0);
     double total=0.;
     if(selected)selected->clear();
     for(size_t i=0;i<assignment.size();++i)if(assignment[i]>=0){
       const int a=lhs[i],b=rhs[size_t(assignment[i])];
       total+=weight[a][b];
       if(selected)selected->push_back({a,b});
     }
     return total;
   };
   std::vector<bool> excluded(n,false);bool ambiguity_recorded=false;
   for(;;){
     std::vector<int> active_left,active_right;
     for(const int i:left)if(!excluded[i])active_left.push_back(i);
     for(const int i:right)if(!excluded[i])active_right.push_back(i);
     if(active_left.empty()||active_right.empty())break;
     std::vector<std::array<int,2>> selected;
     const double best=solve(active_left,active_right,-1,-1,&selected);
     if(selected.empty())break;
     std::vector<int> ambiguous_nodes;
     for(const auto& edge:selected){
       const double alternative=solve(active_left,active_right,edge[0],edge[1],nullptr);
       if(best-alternative<.15){
         ambiguous_nodes.push_back(edge[0]);ambiguous_nodes.push_back(edge[1]);
       }
     }
     if(!ambiguous_nodes.empty()){
       std::sort(ambiguous_nodes.begin(),ambiguous_nodes.end());
       ambiguous_nodes.erase(std::unique(ambiguous_nodes.begin(),ambiguous_nodes.end()),ambiguous_nodes.end());
       for(const int i:ambiguous_nodes)excluded[i]=true;
       if(!ambiguity_recorded){++audit.ambiguous;ambiguity_recorded=true;}
       continue;
     }
     for(const auto& edge:selected){
       auto a=kept[edge[0]],b=kept[edge[1]];
       if(a.box[1]<b.box[1])std::swap(a,b);
       out.push_back({{a,b},joined(a.box,b.box),std::string{a.color?'B':'R',b.color?'B':'R'},
         std::min(a.score,b.score),.5*(a.depth+b.depth)});
     }
     break;
   }
 }
 std::sort(out.begin(),out.end(),[](const auto& a,const auto& b){
   if(a.box[0]!=b.box[0])return a.box[0]<b.box[0];
   return a.box[1]<b.box[1];
 });
 return out;
}
// A local orphan crop is strictly lower priority than either a raw or weak
// two-layer pair crop. Keep this policy testable outside the ROS node.
inline bool unpairedRoiMayRun(bool raw_pair_valid,bool weak_pair_valid){
 return !raw_pair_valid&&!weak_pair_valid;
}
struct UnpairedRoi {
 int parent=-1,x=0,y=0,side=0;double depth=0.,height=0.,priority=0.;
 int eligible_count=0,schedule_rank=0;
};
// One real crop is scheduled per frame. Rotate across all eligible unpaired
// instances so a repeatedly high-scoring orphan cannot starve the others.
template<class Depth>
std::optional<UnpairedRoi> unpairedRoi(const std::vector<SegInstance>& masks,
    const std::vector<int>& paired,int w,int h,double fy,Depth depth,uint64_t sequence=0){
 if(w<384||h<384||w>4096||h>4096||!(fy>0.)||!std::isfinite(fy))return {};
 std::vector<UnpairedRoi> candidates;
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
   if(z.size()<32||z.size()<.25*count)continue;
   std::sort(z.begin(),z.end());const double median=z[z.size()/2],height=(b.y2-b.y1)*median/fy;
   if(height<.20||height>.95||std::count_if(z.begin(),z.end(),[&](double v){return std::abs(v-median)<.28;})<.8*z.size())continue;
   const double priority=b.score-std::min(std::abs(height-.35),std::abs(height-.70));
   const double partner=height<.48?.40*fy/median:0.;
   const int side=std::min({w,h,std::max(384,int(std::ceil(1.2*std::max(double(b.x2-b.x1),b.y2-b.y1+partner))))});
   const int x=std::clamp(int((b.x1+b.x2-side)*.5),0,w-side),y=std::clamp(int((b.y1+b.y2-side)*.5),0,h-side);
   if(b.x1<x||b.x2>x+side||b.y1<y||b.y2>y+side)continue;
   candidates.push_back({int(i),x,y,side,median,height,priority,0,0});
 }
 if(candidates.empty())return {};
 std::stable_sort(candidates.begin(),candidates.end(),[](const auto& a,const auto& b){
   if(a.priority!=b.priority)return a.priority>b.priority;
   return a.parent<b.parent;
 });
 const size_t slot=sequence?size_t((sequence-1)%candidates.size()):0;
 auto selected=candidates[slot];
 selected.eligible_count=int(candidates.size());selected.schedule_rank=int(slot);
 return selected;
}
struct ViewObservation {Box box{};std::string code;double score=0.,depth=0.;bool geometric=false;uint64_t geometric_identity=0;};
struct ViewTrack {size_t observation=0;uint64_t id=0;bool weak=false;};
// ByteTrack-style two-stage association. Only a current observation is output.
// Predicted positions and unmatched tracks are association memory, never boxes.
class ObservationTracker {
 struct Entry {uint64_t id;ViewObservation observation;int64_t seen;int streak;bool confirmed;double vx=0.,vy=0.;};
 std::vector<Entry> entries_;uint64_t serial_=0;int64_t last_=0;
 static bool valid(const ViewObservation& o){return area(o.box)>0&&
   std::all_of(o.box.begin(),o.box.end(),[](double v){return std::isfinite(v);})&&
   !o.code.empty()&&o.code.size()<=3&&std::all_of(o.code.begin(),o.code.end(),[&](char c){return c=='R'||c=='B'||(o.geometric&&c=='T');})&&
   std::isfinite(o.depth)&&o.depth>.0&&std::isfinite(o.score)&&o.score>=.30&&o.score<=1.;}
 public:
 void reset(){entries_.clear();last_=0;}
 std::vector<ViewTrack> update(const std::vector<ViewObservation>& observations,int64_t now){
   std::vector<ViewTrack> out;
   if(now<=0||observations.size()>kMaxObservedGroups)return out;
   if(last_&&now<=last_){reset();return out;}last_=now;
   entries_.erase(std::remove_if(entries_.begin(),entries_.end(),[&](const auto& e){return now-e.seen>1500000000LL;}),entries_.end());
   std::vector<bool> used(entries_.size()),assigned(observations.size());
   for(int phase=0;phase<2;++phase){
     std::vector<size_t> indices;
     for(size_t i=0;i<observations.size();++i){const auto& o=observations[i];
       if(!assigned[i]&&valid(o)&&
          o.score>=(phase?.30:.50)&&(phase?o.score<.50:true))indices.push_back(i);
     }
     std::vector<std::vector<double>> costs(indices.size(),std::vector<double>(entries_.size(),1e6));
     for(size_t i=0;i<indices.size();++i)for(size_t j=0;j<entries_.size();++j)if(!used[j]){
       const auto& o=observations[indices[i]];const auto& e=entries_[j];
       const bool same_geometry=o.geometric&&e.observation.geometric&&o.geometric_identity&&
         o.geometric_identity==e.observation.geometric_identity;
       if((!compatibleTowerCode(o.code,e.observation.code)&&!same_geometry)||
          std::abs(o.depth-e.observation.depth)>.40||(phase&&!e.confirmed))continue;
       Box predicted=e.observation.box;const double dt=std::min(.15,(now-e.seen)*1e-9);
       for(int k=0;k<4;++k)predicted[k]+=std::clamp(k%2?e.vy*dt:e.vx*dt,-80.,80.);
       const double overlap=std::max(iou(o.box,predicted),iou(o.box,e.observation.box));
       if(overlap<.30)continue;
       costs[i][j]=1.-overlap+.3*std::abs(o.depth-e.observation.depth);
     }
     const auto match=previewAssignment(costs,1.0);
     for(size_t i=0;i<indices.size();++i){
       const size_t index=indices[i];const auto& o=observations[index];int found=match[i];
       if(found>=0){
         auto& e=entries_[found];used[found]=true;assigned[index]=true;
         const double dt=(now-e.seen)*1e-9;
         if(dt>0&&dt<.20){e.vx=std::clamp(.5*(o.box[0]+o.box[2]-e.observation.box[0]-e.observation.box[2])/dt,-1600.,1600.);e.vy=std::clamp(.5*(o.box[1]+o.box[3]-e.observation.box[1]-e.observation.box[3])/dt,-1600.,1600.);}
         e.streak=now-e.seen<=150000000LL?e.streak+1:1;
         e.confirmed=e.confirmed||o.geometric||(!phase&&e.streak>=2);e.observation=o;e.seen=now;
         if(e.confirmed)out.push_back({index,e.id,bool(phase)});
       }
     }
   }
   for(size_t i=0;i<observations.size();++i)if(!assigned[i]&&valid(observations[i])&&observations[i].score>=.50){
     const auto& o=observations[i];entries_.push_back({++serial_,o,now,1,o.geometric});
     if(o.geometric)out.push_back({i,serial_,false});
   }
   return out;
 }
};
} // namespace nvwa::b132
