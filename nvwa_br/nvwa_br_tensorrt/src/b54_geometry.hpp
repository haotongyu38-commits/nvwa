#pragma once
#include <Eigen/Dense>
#include <nvwa_common/physical_preview_rules.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <vector>
#include <string>
#include <limits>
#include <sstream>  // B131: log_summary
#include <array>
namespace b54 {
using V=Eigen::Vector3d;
struct Patch {
  cv::Rect box; std::vector<cv::Point> hull,split_line;
  V center=V::Zero(),normal=V::Zero(),axis=V::Zero();
  double width=0,height=0,lo=0,hi=0,residual=0,red=0,blue=0;
  int count=0,kind=0,color=-1,direction=-1; bool clipped=false,inferred=false,horizontal=false;
};
struct Tower {cv::Rect box;int layers=0;bool inferred=false;int direction=-1;bool horizontal_top_candidate=false;int direct_color_candidate=-1;};
struct Result {std::vector<Patch> patches;std::vector<Tower> towers;double valid=0,usable=0;int components=0;std::string log_summary;};  // B131: per-frame structured diagnostic
inline bool near(double x,double y,double t){return std::abs(x-y)<=t;}
struct DSU {
  std::vector<int> p,sz;
  explicit DSU(int n):p(n),sz(n,1){std::iota(p.begin(),p.end(),0);}
  int root(int a){while(p[a]!=a){p[a]=p[p[a]];a=p[a];}return a;}
  void join(int a,int b){a=root(a);b=root(b);if(a==b)return;if(sz[a]<sz[b])std::swap(a,b);p[b]=a;sz[a]+=sz[b];}
};
inline double quant(std::vector<double> a,double q){
  const size_t i=size_t(q*(a.size()-1));std::nth_element(a.begin(),a.begin()+i,a.end());return a[i];
}
inline void assemble(Result& out,const V& up){
  out.towers.clear();
  struct Block {V center;double lo,hi,edge;int layers,dir;cv::Rect box;bool inf;bool horizontal_top=false;int direct_color=-1;};
  std::vector<Block> blocks;
  for(const auto& p:out.patches){
    if(p.kind<1||!p.center.allFinite()||!p.normal.allFinite())continue;
    // A horizontal face's in-plane dimensions are NOT height coordinates.
    // Only an upward-facing, complete 200 mm patch may propose a top block.
    // Its underside/center are nominal hypotheses, not measured faces.
    if(p.horizontal&&(p.kind!=1||p.clipped||p.normal.dot(up)<.94))continue;
    // Keep nominal merged layers inferred; no independently measured seam.
    const double edge=p.kind==1?nvwa::v3_material::top_edge:nvwa::v3_material::base_edge;
    const double hi=p.horizontal?p.center.dot(up):p.hi;
    const double lo=p.horizontal?hi-edge:p.clipped&&p.inferred?hi-edge*p.count:p.lo;
    V c=p.center;
    if(!p.horizontal)c-=p.normal*(edge*.5);
    c-=up*c.dot(up);
    const bool direct=p.horizontal&&p.normal.dot(up)>=std::cos(5.*3.141592653589793/180.)&&p.residual<=.012;
    const int direct_color=direct?(p.red>=.85&&p.blue<=.05?0:p.blue>=.85&&p.red<=.05?2:-1):-1;
    bool dupe=false;
    // Prefer side+top corroboration only when exactly one existing block matches.
    size_t matches=0,index=0;
    for(size_t i=0;i<blocks.size();++i){const auto& b=blocks[i];
      if(near(b.edge,edge,.001)&&b.layers==p.count&&(b.center-c).norm()<.07&&near(b.hi,hi,.045)&&near(b.lo,lo,.065)){++matches;index=i;}
    }
    if(matches==1){
      auto& b=blocks[index];b.box|=p.box;b.inf|=p.inferred;
      if(b.dir==-1)b.dir=p.direction;else if(b.dir>=0&&p.direction>=0&&b.dir!=p.direction)b.dir=-2;
      b.horizontal_top|=direct;
      if(b.direct_color==-1)b.direct_color=direct_color;
      else if(b.direct_color>=0&&direct_color>=0&&b.direct_color!=direct_color)b.direct_color=-2;
      if(b.direct_color>=0&&b.dir>=0&&b.direct_color!=b.dir)b.dir=-2;
      dupe=true;
    }
    if(!dupe&&matches==0)blocks.push_back({c,lo,hi,edge,p.count,p.direction,p.box,p.horizontal||p.inferred||p.count>1,direct,direct_color});
  }
  auto contact=[&](size_t a,size_t b){return a!=b&&blocks[a].edge>.3&&near(blocks[a].hi,blocks[b].lo,.065)&&(blocks[a].center-blocks[b].center).norm()<=.10;};
  for(size_t i=0;i<blocks.size();++i){
    bool upper=false;for(size_t j=0;j<blocks.size();++j)upper|=contact(i,j);if(upper)continue;
    const auto& b=blocks[i];Tower t{b.box,b.layers,b.inf,b.dir,b.horizontal_top,b.direct_color};
    size_t current=i;bool ambiguous=false;int bases=b.edge>.3?b.layers:0;
    while(t.layers<3){
      std::vector<size_t> matches;
      for(size_t j=0;j<blocks.size();++j)if(contact(j,current)&&bases+blocks[j].layers<=2)matches.push_back(j);
      if(matches.size()!=1){ambiguous=matches.size()>1;break;}
      const auto j=matches.front();int uses=0;for(size_t k=0;k<blocks.size();++k)uses+=contact(j,k);
      if(uses!=1){ambiguous=true;break;}
      t.layers+=blocks[j].layers;bases+=blocks[j].layers;t.box|=blocks[j].box;t.inferred|=blocks[j].inf;current=j;
    }
    if(!ambiguous&&t.layers>=2)out.towers.push_back(t);
  }
}
// Organized local normal/plane graph. No global top-N plane competition.
// The grid is a bounded sampling resolution, not a limit on plane count.
inline Result detect(const cv::Mat& depth,const cv::Mat& bgr,const cv::Mat& K,const cv::Mat& D,V up,int stride=-1){
  Result out;if(depth.empty()||depth.type()!=CV_32FC1||!up.allFinite()||up.norm()<1e-8)return out;
  // B131 auto-stride: 中值深度 >1.5m 时用 stride=2 保住侧面采样密度
  if(stride<0){
    const int cx=depth.cols/2;
    std::vector<float> cd;cd.reserve(size_t(depth.rows));
    for(int y=0;y<depth.rows;++y){
      float z=depth.at<float>(y,cx);
      if(std::isfinite(z)&&z>0.f)cd.push_back(z);
    }
    if(!cd.empty()){
      std::nth_element(cd.begin(),cd.begin()+ptrdiff_t(cd.size()/2),cd.end());
      stride=cd[cd.size()/2]>1.5f?2:4;
    }else stride=4;
  }
  if(stride<2||stride>16)return out;
  up.normalize();const int w=depth.cols,h=depth.rows,gw=(w+stride-1)/stride,gh=(h+stride-1)/stride,N=gw*gh;
  int valid=0,usable=0;
  for(int y=0;y<h;++y){const float* row=depth.ptr<float>(y);for(int x=0;x<w;++x){float z=row[x];valid+=std::isfinite(z)&&z>0;usable+=std::isfinite(z)&&z>=.35&&z<=4.;}}
  out.valid=double(valid)/(w*h);out.usable=double(usable)/(w*h);
  std::vector<cv::Point2d> uv,rays;uv.reserve(N);
  for(int y=0;y<gh;++y)for(int x=0;x<gw;++x)uv.emplace_back(x*stride,y*stride);
  cv::undistortPoints(uv,rays,K,D);
  const double nan=std::numeric_limits<double>::quiet_NaN();
  std::vector<V> p(N,V(nan,nan,nan)),n(N,V(nan,nan,nan));
  for(int i=0;i<N;++i){const float z=depth.at<float>((i/gw)*stride,(i%gw)*stride);if(std::isfinite(z)&&z>=.35&&z<=4.)p[i]=V(rays[i].x*z,rays[i].y*z,z);}
  auto ok=[&](int i){return i>=0&&i<N&&p[i].allFinite();};
  auto diff=[&](int i,int a,int b)->V{
    V u=V::Constant(nan),v=u;if(ok(a))u=p[i]-p[a];if(ok(b))v=p[b]-p[i];
    const bool ua=u.allFinite()&&u.norm()<.075,va=v.allFinite()&&v.norm()<.075;
    if(ua&&va){if((u-v).norm()<.025)return (u+v)*.5;return u.norm()<v.norm()?u:v;}
    if(ua)return u;if(va)return v;return V::Constant(nan);
  };
  for(int i=0;i<N;++i)if(ok(i)){
    const int x=i%gw,y=i/gw;
    V a=diff(i,x?i-1:-1,x+1<gw?i+1:-1),b=diff(i,y?i-gw:-1,y+1<gh?i+gw:-1);
    if(!a.allFinite()||!b.allFinite())continue;
    V q=a.cross(b);if(q.norm()>1e-8)n[i]=q.normalized();
  }
  DSU ds(N);
  auto compatible=[&](int i,int j,double distance){
    if(!ok(i)||!ok(j)||!n[i].allFinite()||!n[j].allFinite())return false;
    const V d=p[j]-p[i];
    return d.norm()<distance&&std::abs(n[i].dot(n[j]))>=.92&&std::abs(n[i].dot(d))<.012&&std::abs(n[j].dot(d))<.012;
  };
  for(int i=0;i<N;++i)if(ok(i)){
    const int x=i%gw,y=i/gw;
    if(x+1<gw&&compatible(i,i+1,.075))ds.join(i,i+1);
    if(y+1<gh&&compatible(i,i+gw,.075))ds.join(i,i+gw);
    // Bridge only a missing sample, never a valid contradictory surface.
    if(x+2<gw&&!ok(i+1)&&compatible(i,i+2,.10))ds.join(i,i+2);
    if(y+2<gh&&!ok(i+gw)&&compatible(i,i+2*gw,.10))ds.join(i,i+2*gw);
  }
  // Counting sort of valid indices by DSU root: contiguous storage, no
  // per-component heap allocation or vector object for each sampled pixel.
  std::vector<int> roots(N,-1),offsets(N+1,0);
  for(int i=0;i<N;++i)if(ok(i)&&n[i].allFinite()){roots[i]=ds.root(i);++offsets[roots[i]+1];}
  std::partial_sum(offsets.begin(),offsets.end(),offsets.begin());
  std::vector<int> cursor=offsets,indices(offsets.back());
  for(int i=0;i<N;++i)if(roots[i]>=0)indices[cursor[roots[i]]++]=i;
  cv::Mat hsv;
  if(!bgr.empty()&&bgr.size()==depth.size()&&bgr.type()==CV_8UC3)cv::cvtColor(bgr,hsv,cv::COLOR_BGR2HSV);
  for(int root=0;root<N;++root){
    const int first=offsets[root],last=offsets[root+1],count=last-first;
    if(count<30)continue;
    ++out.components;
    V c=V::Zero();for(int k=first;k<last;++k)c+=p[indices[k]];c/=double(count);
    Eigen::Matrix3d cov=Eigen::Matrix3d::Zero();for(int k=first;k<last;++k){V v=p[indices[k]]-c;cov.noalias()+=v*v.transpose();}
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov/double(count));
    if(eig.info()!=Eigen::Success||eig.eigenvalues()[1]<1e-5)continue;
    V normal=eig.eigenvectors().col(0);if(normal.dot(c)>0)normal=-normal;
    if(std::sqrt(std::max(0.,eig.eigenvalues()[0]))>.018)continue;
    const double tilt=std::abs(normal.dot(up));const bool horizontal=tilt>.94;
    if(!horizontal&&tilt>.30)continue;
    V axis=horizontal?V(eig.eigenvectors().col(2)):V(normal.cross(up).normalized());
    V vertical=horizontal?V(normal.cross(axis).normalized()):up;
    std::vector<double> aa,bb;std::vector<cv::Point> px;std::vector<cv::Point2f> planepts;
    V cr=V::Zero(),cb=V::Zero();int nr=0,nb=0;
    for(int k=first;k<last;++k){const int i=indices[k];
      if(std::abs((p[i]-c).dot(normal))>.018)continue;
      const int x=i%gw*stride,y=i/gw*stride;const double a=p[i].dot(axis),b=p[i].dot(vertical);
      aa.push_back(a);bb.push_back(b);px.emplace_back(x,y);
      if(horizontal)planepts.emplace_back(float(a),float(b));
      if(!hsv.empty()){
        const auto v=hsv.at<cv::Vec3b>(y,x);
        if(v[1]>=50&&v[2]>=45){
          if(v[0]<=18||v[0]>=165){++nr;cr+=p[i];}
          else if(v[0]>=90&&v[0]<=140){++nb;cb+=p[i];}
        }
      }
    }
    if(px.size()<30)continue;
    Patch q;q.normal=normal;q.axis=axis;q.horizontal=horizontal;
    const double a0=quant(aa,.01),a1=quant(aa,.99),b0=quant(bb,.01),b1=quant(bb,.99);
    q.width=a1-a0;q.height=b1-b0;q.lo=b0;q.hi=b1;
    q.center=c+axis*((a0+a1)*.5-c.dot(axis))+vertical*((b0+b1)*.5-c.dot(vertical));
    if(horizontal){const auto rect=cv::minAreaRect(planepts);q.width=rect.size.width;q.height=rect.size.height;
      q.lo=q.hi=q.center.dot(up); // actual optical up-coordinate, not in-plane extent
    }
    if(std::min(q.width,q.height)<.08||q.width>.80||q.height>1.05)continue;
    q.box=cv::boundingRect(px);cv::convexHull(px,q.hull);
    const bool left=q.box.x<=stride,top=q.box.y<=stride,right=q.box.br().x>=w-2*stride,bottom=q.box.br().y>=h-2*stride;
    q.clipped=left||top||right||bottom;q.residual=std::sqrt(std::max(0.,eig.eigenvalues()[0]));
    q.red=double(nr)/px.size();q.blue=double(nb)/px.size();
    if(q.red>.65&&q.blue<.10)q.color=0;else if(q.blue>.65&&q.red<.10)q.color=1;
    if(!q.clipped&&near(q.width,nvwa::v3_material::top_edge,.035)&&near(q.height,nvwa::v3_material::top_edge,.035)){q.kind=1;q.count=1;}
    else if(!q.clipped&&near(q.width,nvwa::v3_material::base_edge,.045)&&near(q.height,nvwa::v3_material::base_edge,.045)){q.kind=2;q.count=1;}
    else if(!horizontal&&!q.clipped&&near(q.width,nvwa::v3_material::base_edge,.045)&&near(q.height,2*nvwa::v3_material::base_edge,.065)){q.kind=3;q.count=2;q.inferred=true;}
    else if(!horizontal&&bottom&&!left&&!right&&!top&&up.y()<-.95&&near(q.width,nvwa::v3_material::base_edge,.045)&&q.height>=.12&&q.height<=.76){
      q.kind=q.height>.395?3:2;q.count=q.kind==3?2:1;q.inferred=true;
    }
    // Color evidence is independent of size. Only a mixed supported side
    // may suggest a color axis; pure horizontal face alone is not a tower.
    if(q.kind==1&&!horizontal&&q.red>.20&&q.blue>.20&&q.red+q.blue>.70&&nr&&nb){
      V a=cr/double(nr)-cb/double(nb);a-=normal*a.dot(normal);
      if(a.norm()>.065){
        a.normalize();double u=a.dot(up),side=std::abs(a.dot(axis));
        if(u>.965)q.direction=0;else if(u<-.965)q.direction=2;else if(std::abs(u)<.26&&side>.965)q.direction=1;
      }
    }
    if(q.kind==3&&!horizontal&&q.hi-nvwa::v3_material::base_edge>=q.lo){
      // Nominal seam projected in 3D, not the midpoint of a clipped box.
      const double seam=q.hi-nvwa::v3_material::base_edge;
      V mid=q.center+up*(seam-q.center.dot(up));
      V x0=mid+axis*(a0-mid.dot(axis)),x1=mid+axis*(a1-mid.dot(axis));
      if(x0.z()>.05&&x1.z()>.05){
        std::vector<cv::Point3d> xyz{{x0.x(),x0.y(),x0.z()},{x1.x(),x1.y(),x1.z()}};
        std::vector<cv::Point2d> pixels;
        cv::projectPoints(xyz,cv::Vec3d(0,0,0),cv::Vec3d(0,0,0),K,D,pixels);
        if(pixels.size()==2&&std::isfinite(pixels[0].x)&&std::isfinite(pixels[0].y)&&
          std::isfinite(pixels[1].x)&&std::isfinite(pixels[1].y)&&
          std::abs(pixels[0].x)<4*w&&std::abs(pixels[1].x)<4*w&&
          std::abs(pixels[0].y)<4*h&&std::abs(pixels[1].y)<4*h)
          q.split_line={cv::Point(pixels[0]),cv::Point(pixels[1])};
      }
    }
    out.patches.push_back(std::move(q));
  }
  assemble(out,up);
  // B131 structured INFO log in the independent DSU worker.
  {
    int k1=0,k2=0,k3=0,ki=0;
    // Classified patch counts, NOT raw DSU component counts.
    // z bins: <1.5,1.5-2,2-2.5,2.5-3,3-4; all/top/base/merged/inferred/unclassified.
    std::array<std::array<int,6>,5> ranges{};
    for(auto&q:out.patches){
      if(q.kind==1)++k1;else if(q.kind==2)++k2;else if(q.kind==3)++k3;
      if(q.inferred)++ki;
      const double z=q.center.z();
      if(!std::isfinite(z)||z<=0.||z>4.)continue;
      auto& row=ranges[z<1.5?0:z<2.?1:z<2.5?2:z<3.?3:4];
      ++row[0];++row[q.kind>=1&&q.kind<=3?q.kind:5];if(q.inferred)++row[4];
    }
    std::ostringstream ss;
    ss<<"[b54_geo] stride="<<stride
      <<" comp="<<out.components
      <<" top="<<k1<<" base="<<k2<<" merged="<<k3<<" inf="<<ki
      <<" towers="<<out.towers.size()
      <<" usable="<<int(out.usable*100)<<"%";
    for(size_t i=0;i<ranges.size();++i){
      ss<<" patches_z"<<i<<"=";
      for(size_t j=0;j<ranges[i].size();++j)ss<<(j?",":"")<<ranges[i][j];
    }
    for(auto&t:out.towers)
      ss<<" [L"<<t.layers<<(t.inferred?"i":"")
        <<" dir="<<t.direction<<"]";
    out.log_summary=ss.str();
  }
  return out;
}
} // namespace b54
