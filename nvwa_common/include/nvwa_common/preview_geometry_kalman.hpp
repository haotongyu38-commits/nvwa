#pragma once
#include <nvwa_common/preview_display_kalman.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <Eigen/Geometry>

namespace nvwa {
// Display-only rigid cube filtering. Match square/cube symmetries before
// applying a local angular constant-velocity Kalman update. No rotation
// component is averaged across a different physical cube size or target.
struct DisplayCubeEstimate {
  LocalCube raw,shown;
  bool filtered=false;
  Eigen::Vector3d map(const Eigen::Vector3d& p)const{
    if(!filtered)return p;
    return shown.center+shown.axes*(raw.axes.transpose()*(p-raw.center));
  }
};
class PreviewGeometryKalman {
  struct Entry {
    uint64_t id=0;int64_t stamp=0;double edge=0.;
    Eigen::Vector3d raw_center=Eigen::Vector3d::Zero();
    Eigen::Matrix3d raw_axes=Eigen::Matrix3d::Identity(),rotation=Eigen::Matrix3d::Identity();
    std::array<DisplayKalmanAxis,3> center,angle;
  };
  std::vector<Entry> last_,next_;
  int64_t stamp_=0;
  static Eigen::Matrix3d align(const Eigen::Matrix3d& raw,const Eigen::Matrix3d& ref){
    Eigen::Matrix3d best=raw;double score=-1e9;
    const int permutations[6][3]={{0,1,2},{0,2,1},{1,0,2},{1,2,0},{2,0,1},{2,1,0}};
    for(const auto& p:permutations)for(int a:{-1,1})for(int b:{-1,1})for(int c:{-1,1}){
      Eigen::Matrix3d q;q.col(0)=a*raw.col(p[0]);q.col(1)=b*raw.col(p[1]);q.col(2)=c*raw.col(p[2]);
      if(q.determinant()<0.)continue;
      const double s=(ref.transpose()*q).trace();if(s>score){score=s;best=q;}
    }
    return best;
  }
  static Eigen::Vector3d log(const Eigen::Matrix3d& r){
    const Eigen::AngleAxisd a(r);return a.angle()*a.axis();
  }
  static Eigen::Matrix3d exp(const Eigen::Vector3d& v){
    if(v.norm()<1e-12)return Eigen::Matrix3d::Identity();
    return Eigen::AngleAxisd(v.norm(),v.normalized()).toRotationMatrix();
  }
public:
  void reset(){last_.clear();next_.clear();stamp_=0;}
  void begin(int64_t stamp){
    if(stamp<=stamp_||stamp-stamp_>120000000LL)reset();
    stamp_=stamp;next_.clear();
  }
  void finish(){last_=std::move(next_);next_.clear();}
  DisplayCubeEstimate update(uint64_t id,const LocalCube& raw){
    DisplayCubeEstimate out{raw,raw,false};
    if(!id||stamp_<=0||raw.inferred||raw.coverage<.78||!raw.center.allFinite()||!raw.axes.allFinite()||
       (raw.axes.transpose()*raw.axes-Eigen::Matrix3d::Identity()).norm()>.001||
       raw.axes.determinant()<.999)return out;
    if(std::any_of(next_.begin(),next_.end(),[&](const auto& e){return e.id==id;}))return out;
    Entry e;e.id=id;e.stamp=stamp_;e.edge=raw.edge;
    const auto it=std::find_if(last_.begin(),last_.end(),[&](const auto& x){return x.id==id;});
    bool cont=it!=last_.end()&&std::abs(it->edge-raw.edge)<.001&&
      (it->raw_center-raw.center).norm()<.035&&stamp_>it->stamp&&stamp_-it->stamp<=120000000LL;
    Eigen::Matrix3d aligned=raw.axes;
    if(cont){
      aligned=align(raw.axes,it->raw_axes);
      if(log(it->raw_axes.transpose()*aligned).norm()>.14)cont=false;
    }
    if(cont)e=*it;
    else aligned=raw.axes;
    const double dt=cont?(stamp_-e.stamp)*1e-9:0.;
    const double sigma=.003+.009*(1.-std::clamp(raw.coverage,0.,1.));
    const Eigen::Matrix3d basis=cont?e.rotation:aligned;
    const Eigen::Vector3d innovation=log(basis.transpose()*aligned);
    Eigen::Vector3d corrected,ang;
    for(int k=0;k<3;++k){
      corrected[k]=e.center[k].update(raw.center[k],dt,sigma,.8,.08,.035);
      // Each angular block is re-centered on the last filtered orientation.
      // This is a local error-coordinate KF, not a full coupled SE(3) EKF.
      auto& a=e.angle[k];if(cont)a.x=0.;
      ang[k]=a.update(innovation[k],dt,.022,3.,.25,.14);
    }
    e.rotation=basis*exp(ang);
    if((corrected-raw.center).norm()>.012||log(e.rotation.transpose()*aligned).norm()>.055){
      corrected=raw.center;e.rotation=aligned;e.center={};e.angle={};
    }
    // Map with the SAME symmetry representative for both input and output,
    // otherwise a 90-degree CAD relabeling would rotate observed corners.
    out.raw.axes=aligned;out.shown.center=corrected;out.shown.axes=e.rotation;
    out.filtered=cont;
    e.raw_center=raw.center;e.raw_axes=aligned;e.stamp=stamp_;next_.push_back(std::move(e));
    return out;
  }
};
} // namespace nvwa
