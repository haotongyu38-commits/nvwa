#include <nvwa_common/b132_observed_preview.hpp>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <cstring>
#include <stdexcept>
using namespace nvwa;
int main(int argc,char**argv){
 if(argc<3)throw std::runtime_error("Use scripts/b132_observed_replay.py SESSION");
 b132::ObservationTracker tracker;
 int eligible3=0,baseline3=0,total=0,eligibleTotal=0,oldTotal=0,shownTotal=0,fused3=0,roiTotal=0;
 int new_changes=0,new_links=0,old_changes=0,old_links=0;int64_t previous_stamp=0;
 std::vector<TowerDisplayResult> previous_new,previous_old;
 const auto compare=[](const auto& previous,const auto& current,int& links,int& changes){
   for(const auto& a:previous){int matches=0;const TowerDisplayResult* found=nullptr;
     for(const auto& b:current)if(b132::baseCode(a.value.type)==b132::baseCode(b.value.type)&&b132::iou(a.value.box,b.value.box)>=.60){++matches;found=&b;}
     if(matches!=1)continue;
     int reverse=0;for(const auto& b:previous)if(b132::baseCode(b.value.type)==b132::baseCode(found->value.type)&&b132::iou(b.value.box,found->value.box)>=.60)++reverse;
     if(reverse==1){++links;changes+=a.value.id!=found->value.id;}
   }
 };
 for(int f=2;f<argc;++f){
  std::string path=std::string(argv[f])+"/",line;int w=0,h=0,step=0,old=0,seq=0;double fy=0.;int64_t stamp=0;std::string encoding;
  std::vector<SegInstance> masks;std::ifstream meta(path+"meta.txt");
  while(std::getline(meta,line)){
   std::istringstream in(line);std::string tag;in>>tag;
   if(tag=="sequence")in>>seq;
   if(tag=="rgb")in>>w>>h;
   if(tag=="stamp_ns")in>>stamp;
   if(tag=="depth"){int ww,hh;in>>ww>>hh>>step>>std::quoted(encoding);}
   if(tag=="K"){double v;for(int k=0;k<9;++k){in>>v;if(k==4)fy=v;}}
   if(tag=="mask"){
    int id;SegInstance m;auto& b=m.box;in>>id>>b.class_id>>b.score>>b.x1>>b.y1>>b.x2>>b.y2;
    if(w<32||h<32||w>4096||h>4096||id<0||id>=64)throw std::runtime_error("Invalid mask metadata");
    m.mask.resize(size_t(w)*h);
    if(!std::ifstream(path+"mask_"+std::to_string(id)+".bin",std::ios::binary).read((char*)m.mask.data(),m.mask.size()))throw std::runtime_error("Truncated mask");
    if(masks.size()<=size_t(id))masks.resize(id+1);
    masks[id]=std::move(m);
   }
  }
  const int bytes=encoding=="16UC1"?2:encoding=="32FC1"?4:0;
  if(!bytes||w<32||h<32||w>4096||h>4096||step<w*bytes||step>w*bytes+4096)throw std::runtime_error("Invalid depth metadata");
  std::vector<uint8_t> depth(size_t(step)*h);if(!std::ifstream(path+"depth.bin",std::ios::binary).read((char*)depth.data(),depth.size()))throw std::runtime_error("Truncated depth");
  auto value=[&](int x,int y)->double{const auto* p=depth.data()+size_t(y)*step+bytes*x;
    if(bytes==2){uint16_t z;std::memcpy(&z,p,2);return .001*z;}float z;std::memcpy(&z,p,4);return z;};
  b132::ObservationAudit audit;std::vector<b132::ObservedLayer> layers;
  for(size_t i=0;i<masks.size();++i)if(auto l=b132::observeLayer(masks[i],i,0,w,h,fy,value,audit))layers.push_back(*l);
  const auto pairs=b132::associateLayers(layers,fy,audit);
  std::vector<TowerDisplayResult> geometry;std::vector<TowerDisplaySample> current;
  std::ifstream original(std::string(argv[1])+"/"+std::to_string(seq)+".tsv");
  TowerDisplayResult g;
  while(original>>g.value.id>>g.current_source_id>>g.value.type>>g.value.box[0]>>g.value.box[1]>>g.value.box[2]>>g.value.box[3]
      >>g.value.anchor[0]>>g.value.anchor[1]>>g.value.anchor[2]){
    g.value.current=true;g.value.anchor_valid=true;geometry.push_back(g);current.push_back(g.value);
  }
  const auto shown=b132::observedTowerPreview(geometry,current,pairs,tracker,stamp);
  std::vector<int> paired;for(const auto& p:pairs)for(const auto& l:p.layer)paired.push_back(l.index);
  const auto roi=b132::unpairedRoi(masks,paired,w,h,fy,value);
  roiTotal+=bool(roi);fused3+=shown.size()>=3;
  if(previous_stamp&&stamp>previous_stamp&&stamp-previous_stamp<=150000000LL){
    compare(previous_new,shown,new_links,new_changes);compare(previous_old,geometry,old_links,old_changes);
  }
  previous_stamp=stamp;previous_new=shown;previous_old=geometry;
  std::ifstream decisions(path+"decisions.txt");while(std::getline(decisions,line))sscanf(line.c_str(),"\"tower_display_count\" \"%d",&old);
  ++total;eligible3+=pairs.size()>=3;baseline3+=old>=3;eligibleTotal+=pairs.size();oldTotal+=old;shownTotal+=shown.size();
  std::cout<<path<<" old="<<old<<" raw_pairs="<<pairs.size()<<" confirmed="<<shown.size()<<" rejected="<<audit.depth_rejected<<","<<audit.size_rejected<<","<<audit.ambiguous;
  for(const auto& p:pairs)std::cout<<" "<<p.layer[0].index<<","<<p.layer[1].index<<":"<<p.code;
  std::cout<<" roi="<<(roi?roi->parent:-1)<<"\n";
 }
 std::cout<<"TOTAL frames="<<total<<" baseline3="<<baseline3<<" raw3="<<eligible3<<" old="<<oldTotal<<" raw="<<eligibleTotal<<" confirmed="<<shownTotal<<" fused3="<<fused3<<" unpaired_roi="<<roiTotal<<" current_id_changes="<<new_changes<<"/"<<new_links<<" old_id_changes="<<old_changes<<"/"<<old_links<<"\n";
}
