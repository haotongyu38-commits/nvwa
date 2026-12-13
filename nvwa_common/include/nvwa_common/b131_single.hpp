#pragma once
#include <nvwa_common/rgbd_recovery_regions.hpp>
#include <nvwa_common/yolo_pose_decode.hpp>

namespace nvwa::b131 {
// Preview evidence only. A detector rectangle supplies neither a mask nor a pose.
struct PixelEvidence { double z; int color; }; // -1 unknown, 0 red, 1 blue
struct SingleHint {
  PoseBox box;
  int color=-1;
  double z=0;
  const char* reason="BOX";
};

template<class Sample>
SingleHint checkSingle(const PoseBox& b,int width,int height,double fx,double fy,Sample sample,bool component=false){
  SingleHint out{b};
  const double w=b.x2-b.x1,h=b.y2-b.y1;
  if(!((component?(b.class_id==0||b.class_id==1):(b.score>=.70f&&b.score<=1&&b.class_id>=0&&b.class_id<=2))&&
       b.x1>=2&&b.y1>=2&&b.x2<=width-2&&b.y2<=height-2&&
       w>=24&&h>=24&&w>=.70*h&&w<=1.80*h&&fx>0&&fy>0))return out;
  constexpr int n=15,N=n*n;
  std::array<PixelEvidence,N> grid{};
  int votes[2]={},interior[2]={};
  for(int i=0;i<N;++i){
    auto& v=grid[i];
    v=sample(int(b.x1+(i%n+.5)*w/n),int(b.y1+(i/n+.5)*h/n));
    if(v.color==0||v.color==1){
      ++votes[v.color];
      if(i%n>0&&i%n<n-1&&i/n>0&&i/n<n-1)++interior[v.color];
    }
  }
  const int c=votes[1]>votes[0];
  out.reason="COLOR";
  if(votes[c]<.60*N||votes[1-c]>.14*N||interior[1-c]>.05*(n-2)*(n-2)||(b.class_id!=2&&b.class_id!=c))return out;
  std::array<double,N> depth{};
  int count=0;
  for(auto v:grid)if(v.color==c&&v.z>=.60&&v.z<=4.)depth[count++]=v.z;
  out.reason="DEPTH";
  if(count<.55*N)return out;
  std::nth_element(depth.begin(),depth.begin()+count/2,depth.begin()+count);
  out.z=depth[count/2];
  int cells[9]={},left=n,right=-1,top=n,bottom=-1,support=0;
  for(int i=0;i<N;++i){
    const auto v=grid[i];
    if(v.color!=c||!(std::abs(v.z-out.z)<=.23))continue;
    const int x=i%n,y=i/n;
    ++cells[y/5*3+x/5];++support;
    left=std::min(left,x);right=std::max(right,x);
    top=std::min(top,y);bottom=std::max(bottom,y);
  }
  out.reason="COVERAGE";
  if(support<.55*N||*std::min_element(cells,cells+9)<4)return out;
  // Use supported spans, not the full detector rectangle. Reject small TOPs.
  const double wm=(right-left)*w*out.z/(n*fx),hm=(bottom-top)*h*out.z/(n*fy);
  out.reason="SIZE";
  if(!(wm>=.27&&wm<=.62&&hm>=.27&&hm<=.49))return out;
  out.color=c;out.reason="OK";
  return out;
}

// Independent of Detect and Seg. Color isolates search windows only, never a
// verified physical seam. Keep the union of colors in the actual cube fitter.
template<class Sample>
std::vector<SingleHint> scanSingles(int width,int height,double fx,double fy,Sample sample){
  std::vector<SingleHint> out;
  if(width<32||height<32||width>16384||height>16384)return out;
  const int step=std::max(4,(std::max(width,height)+159)/160);
  const int w=width/step,h=height/step;
  std::vector<RecoveryCell> grids[2];
  for(auto& grid:grids)grid.resize(w*h);
  for(int y=0;y<h;++y)for(int x=0;x<w;++x){
    const auto v=sample(x*step+step/2,y*step+step/2);
    if(v.color==0||v.color==1)grids[v.color][y*w+x]={float(v.z),true};
  }
  for(int c=0;c<2;++c){
    for(const auto& r:rgbdRecoveryRegions(grids[c],w,h,.055f)){
      if(r.x0==0||r.y0==0||r.x1==w-1||r.y1==h-1)continue;
      const int area=(r.x1-r.x0+1)*(r.y1-r.y0+1);
      if(r.cells.size()<48||r.cells.size()<.65*area)continue;
      PoseBox b{float(r.x0*step),float(r.y0*step),float((r.x1+1)*step),float((r.y1+1)*step),0.f,c};
      auto hint=checkSingle(b,width,height,fx,fy,sample,true);
      if(hint.color<0)continue;
      out.push_back(hint);
      if(out.size()==8)return out;
    }
  }
  return out;
}
}
