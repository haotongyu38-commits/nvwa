#pragma once
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <cstdint>

namespace nvwa::b131 {
// One geometry worker. Only current supported sides are ever drawn.
// Associate rectangular faces, not individual endpoints or segmentation indices.
class FacePreview {
  using V=Eigen::Vector3d;
  using Quad=std::array<V,4>;
  struct Entry {int color; uint64_t id; V center; Quad offsets;};
  std::vector<Entry> previous_,current_;
  int64_t stamp_=0;
public:
  void begin(int64_t stamp){
    previous_.clear();
    if(stamp>stamp_&&stamp-stamp_<=100000000)previous_.swap(current_);
    current_.clear();stamp_=stamp;
  }
  Quad update(int color,uint64_t id,Quad q){
    const V c=(q[0]+q[2])*.5;
    const double side=std::min((q[1]-q[0]).norm(),(q[3]-q[0]).norm());
    if(color<0||color>2||!c.allFinite()||!(side>.08))return q;
    Entry fresh{color,id,c,{}};
    for(int i=0;i<4;++i)fresh.offsets[i]=q[i]-c;
    double best=std::min(.055,.20*side);
    auto match=previous_.end();
    Quad aligned{};
    for(auto it=previous_.begin();it!=previous_.end();++it){
      if(color!=it->color||(id&&it->id&&it->id!=id))continue;
      const double motion=(it->center-c).norm();
      if(motion>std::min(.11,.45*side))continue;
      // Plane normals and the first corner can reverse between frames.
      for(int start=0;start<4;++start)for(int step:{1,3}){
        Quad candidate;
        double worst=0;
        for(int i=0;i<4;++i){
          candidate[i]=it->offsets[(start+step*i)%4];
          worst=std::max(worst,(candidate[i]-fresh.offsets[i]).norm());
        }
        if(worst+.15*motion<best){best=worst+.15*motion;match=it;aligned=candidate;}
      }
    }
    if(match!=previous_.end()){
      // Blend small center changes as one rigid translation. Large changes
      // follow the new observation promptly, and a bounded correction keeps
      // the overlay near the current face during camera movement.
      const V delta=c-match->center;
      const double noise=std::clamp(.035*side,.003,.012);
      const double weight=std::clamp(delta.norm()/noise,.25,1.);
      V center=match->center+weight*delta;
      const V correction=center-c;
      const double bound=std::clamp(.035*side,.003,.012);
      if(correction.norm()>bound)center=c+correction*(bound/correction.norm());
      fresh.center=center;
      // Re-orthogonalize the two axes together so a noisy corner cannot
      // shear a rectangle.
      const auto half=[&](int k)->V{
        const V now=(q[k]-q[0])*.5,old=(aligned[k]-aligned[0])*.5;
        return .30*now+.70*old;
      };
      const V u=half(1),v=half(3);
      const V w=(v-u*(u.dot(v)/u.squaredNorm())).normalized()*v.norm();
      fresh.offsets={-u-w,u-w,u+w,w-u};
      for(int i=0;i<4;++i)q[i]=fresh.center+fresh.offsets[i];
      previous_.erase(match);
    }
    current_.push_back(fresh);
    return q;
  }
};

// D measures the common depth strip, which may be shorter than the edge.
// Estimate both endpoints independently from two agreeing face boundaries.
// No CAD length, class or previous measurement is used.
inline std::optional<double> boundaryLength(const MeasuredCuboid& m,const MeasuredEdge& edge){
  if(!(edge.length()>.08)||edge.first==edge.second)return {};
  const Eigen::Vector3d axis=(edge.b-edge.a).normalized();
  const auto interval=[&](size_t plane)->std::optional<std::array<double,2>>{
    for(const auto& face:m.outlines)if(face.plane_index==plane){
      for(int i=0;i<4;++i){
        const int j=(i+1)%4;
        if(!face.side_supported[i]||!face.corner_supported[i]||!face.corner_supported[j])continue;
        const Eigen::Vector3d a=face.corners[i]-edge.a,b=face.corners[j]-edge.a;
        const double x=a.dot(axis),y=b.dot(axis);
        if((a-x*axis).norm()>.025||(b-y*axis).norm()>.025)continue;
        const double lo=std::min(x,y),hi=std::max(x,y);
        if(std::abs(lo)>.045||std::abs(hi-edge.length())>.045||lo>.012||hi<edge.length()-.012)continue;
        return std::array<double,2>{lo,hi};
      }
    }
    return {};
  };
  auto a=interval(edge.first),b=interval(edge.second);
  if(!a||!b||std::abs((*a)[0]-(*b)[0])>.018||std::abs((*a)[1]-(*b)[1])>.018)return {};
  return .5*((*a)[1]-(*a)[0]+(*b)[1]-(*b)[0]);
}
}
