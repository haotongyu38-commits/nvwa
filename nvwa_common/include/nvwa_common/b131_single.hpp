#pragma once
#include <nvwa_common/rgbd_recovery_regions.hpp>
#include <nvwa_common/yolo_pose_decode.hpp>

namespace nvwa::b131 {
// Preview evidence only. A detector rectangle supplies neither a mask nor a pose.
struct PixelEvidence { double z; int color; int value=0,sat=0; }; // -1 unknown, 0 red, 1 blue
struct SingleHint {
  PoseBox box;
  int color=-1;
  double z=0;
  const char* reason="BOX";
  int seam=0,slope=0;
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

// A single connected component may contain both layers. Look for a coherent
// transverse intensity transition, not just a tall box or a nominal midpoint.
template<class Sample>
std::vector<SingleHint> sameColorLayers(const RecoveryRegion& r,int stride,int step,int c,
    int width,int height,double fx,double fy,Sample sample){
  const int rows=r.y1-r.y0+1,cols=r.x1-r.x0+1;
  if(rows<12||rows<1.1*cols||rows>2.6*cols||r.cells.size()<.55*rows*cols)return {};
  // Ignore thin side branches (a nearby object at nearly the same depth).
  std::vector<int> counts(cols);
  for(int i:r.cells)++counts[i%stride-r.x0];
  int l=0,u=cols;
  while(l<u&&counts[l]<rows*.35)++l;
  while(u>l&&counts[u-1]<rows*.35)--u;
  int x0=(r.x0+l)*step,x1=(r.x0+u)*step,y0=r.y0*step,y1=(r.y1+1)*step;
  const int w=x1-x0,h=y1-y0;
  if(w<40||h<1.18*w||h>2.45*w)return {};
  const int d=std::clamp(h/32,5,10);
  int best=0,cut=0,tilt=0;
  for(int y=y0+int(.40*h);y<=y0+int(.60*h);++y){
    for(int slope=-4;slope<=4;++slope){
      int score=0,hits[3]={},up=0,down=0,glints=0;
      for(int j=0;j<15;++j){
        int x=x0+w*(j+3)/20,yy=y+slope*(j-7)/2;
        auto a=sample(x,yy-d),b=sample(x,yy),e=sample(x,yy+d);
        if(a.color!=c||b.color!=c||e.color!=c)continue;
        const int delta=a.value-e.value;
        // A narrow reflection along a joint can be brighter and less
        // saturated than both faces. Require both changes at the same pixel.
        const int glint=std::min(b.value-std::max(a.value,e.value),std::min(a.sat,e.sat)-b.sat);
        const int valley=std::max(std::min(a.value,e.value)-b.value,glint);
        if(glint>=7)++glints;
        if(std::abs(delta)<7&&valley<4)continue;
        if(valley<4){
          // Reject a smooth lighting gradient with no localized change.
          const int flank=sample(x,yy-2*d).value-sample(x,yy+2*d).value;
          if(3*std::abs(delta)<=2*std::abs(flank))continue;
          if(delta>0)++up;else ++down;
        }
        ++hits[j/5];
        score+=std::min(20,std::abs(delta))+std::clamp(2*valley,0,32);
      }
      const int n=hits[0]+hits[1]+hits[2];
      const bool broad=n>=10&&*std::min_element(hits,hits+3)>=2;
      const bool ridge=glints>=6&&n>=7&&hits[1]>=2&&std::max(hits[0],hits[2])>=3;
      if((!broad&&!ridge)||score<=best)continue;
      if(std::min(up,down)>2)continue;
      best=score;cut=y;tilt=slope;
    }
  }
  if(!best)return {};
  std::vector<SingleHint> pair;
  for(int i=0;i<2;++i){
    PoseBox box{float(x0),float(i?cut:y0),float(x1),float(i?y1:cut),0.f,c};
    auto a=checkSingle(box,width,height,fx,fy,sample,true);
    if(a.color!=c||a.z<1.5||a.z>3.6)return {};
    a.seam=cut;a.slope=tilt;a.reason="RGBD_SEAM";
    pair.push_back(a);
  }
  const double z=.5*(pair[0].z+pair[1].z);
  if(std::abs(pair[0].z-pair[1].z)>.14||h*z/fy<.60||h*z/fy>.83||w*z/fx>.58)return {};
  return pair;
}

// Independent of Detect and Seg. Color isolates search windows only, never a
// verified physical seam. Keep the union of colors in the actual cube fitter.
template<class Sample>
std::vector<SingleHint> scanSingles(int width,int height,double fx,double fy,Sample sample,bool layers=false){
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
      if(r.cells.size()<48)continue;
      if(layers&&out.size()<=6){
        auto pair=sameColorLayers(r,w,step,c,width,height,fx,fy,sample);
        if(!pair.empty()){
          out.insert(out.end(),pair.begin(),pair.end());
          if(out.size()==8)return out;
          continue;
        }
      }
      if(r.cells.size()<.65*area)continue;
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
