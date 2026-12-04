#pragma once
#include <nvwa_common/preview_tower_model.hpp>
#include <Eigen/Cholesky>
#include <Eigen/Eigenvalues>
#include <array>
#include <map>
#include <cstdint>
#include <vector>
#include <string>
namespace nvwa {
// B121: model-based corresponding geometry, inspired by ICG/M3T (see
// docs/b121_tracking.md). This is an independent Eigen implementation,
// not imported M3T code. Current points only; historical states are seeds.
// Strict CAD, tower classification, contacts and task advice are untouched.
using B121Slots=std::array<uint64_t,3>;
struct B121TrackResult {
  PreviewTowerModel model;
  std::string reason="NOT_RUN";
  bool accepted=false,prior_used=false;
  int rank=0,iterations=0;
  size_t support=0;
  double rms_mm=-1.,raw_rms_mm=-1.,shift_mm=-1.,angle_deg=-1.;
  // Diagnostic only: signed camera-optical corrections, including failed
  // candidates that reached the final pose. Never used as measurement.
  bool candidate_pose_valid=false;
  Eigen::Vector3d shift_optical_mm=Eigen::Vector3d::Zero();
  Eigen::Vector3d rotation_optical_deg=Eigen::Vector3d::Zero();
  std::array<Eigen::Vector3d,3> slot_shift_mm{
    Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero(),Eigen::Vector3d::Zero()};
  std::array<int,3> reference_counts{};
  std::array<double,3> raw_slot_rms_mm{{-1.,-1.,-1.}},candidate_slot_rms_mm{{-1.,-1.,-1.}};
  std::array<double,3> raw_slot_signed_mm{{-1.,-1.,-1.}},candidate_slot_signed_mm{{-1.,-1.,-1.}};
  std::array<double,6> eigenvalues{};
};
inline Eigen::Matrix3d b121AlignCube(const Eigen::Matrix3d& r,const Eigen::Matrix3d& ref){
  Eigen::Matrix3d best=r;double score=-1e9;
  for(int a=0;a<3;++a)for(int b=0;b<3;++b)if(a!=b)for(int x:{-1,1})for(int y:{-1,1}){
    Eigen::Matrix3d q;q.col(0)=x*r.col(a);q.col(1)=y*r.col(b);q.col(2)=q.col(0).cross(q.col(1));
    const double s=(ref.transpose()*q).trace();if(s>score){score=s;best=q;}
  }
  return best;
}
inline bool b121CompatibleSlots(const B121Slots& a,const B121Slots& b){
  int matches=0;
  for(int k=0;k<3;++k)if(a[k]&&b[k]){if(a[k]!=b[k])return false;++matches;}
  // Two shared slot tracks with no disagreement already identify the same
  // physical stack. Requiring the middle slot specifically made every frame
  // incompatible whenever that layer was occluded, which forced a re-seed on
  // each frame and dropped the tracked extent.
  return matches>=2;
}
// Conservative rendering ablation: preserve the legacy current-frame
// vertical envelope exactly. Not a new 3-D pose or measurement.
inline std::array<double,4> b121HorizontalPreviewBox(
    const std::array<double,4>& baseline,const std::array<double,4>& tracked){
  if(!std::isfinite(tracked[0])||!std::isfinite(tracked[2])||tracked[2]<=tracked[0])return baseline;
  return {tracked[0],baseline[1],tracked[2],baseline[3]};
}
class B121TowerTracker {
  struct State {PreviewTowerModel model; B121Slots slots{}; int64_t stamp=0; Eigen::Vector3d velocity=Eigen::Vector3d::Zero();};
  std::map<uint64_t,State> tracks_;
  // Full current depth-validated snapshots only. A partial projection never
  // refreshes this timestamp, and a reset invalidates both caches.
  std::map<uint64_t,State> full_;
public:
  void reset(){tracks_.clear();full_.clear();}
  void erase(uint64_t id){tracks_.erase(id);}
  void revokeFull(uint64_t id){full_.erase(id);}
  void confirmFull(uint64_t id,int64_t stamp,const B121Slots& ids,const PreviewTowerModel& model){
    if(id&&stamp>0&&ids[0]&&ids[1]==id&&ids[2]&&model.observed[0]&&model.observed[1]&&model.observed[2]){
      State s;s.model=model;s.slots=ids;s.stamp=stamp;full_[id]=s;
    }
  }
  std::optional<LocalCube> missingFromFull(uint64_t id,int64_t stamp,const B121Slots& ids,
      const PreviewTowerModel& current,int missing,std::string* reason=nullptr){
    const auto fail=[&](const char* why)->std::optional<LocalCube>{if(reason)*reason=why;return std::nullopt;};
    auto it=full_.find(id);if(it==full_.end())return fail("NO_FULL_SNAPSHOT");
    const auto& old=it->second;
    if(stamp<=old.stamp){full_.erase(it);return fail("FULL_SNAPSHOT_NONCAUSAL");}
    if(stamp-old.stamp>1000000000LL){full_.erase(it);return fail("FULL_SNAPSHOT_EXPIRED");}
    if(!b121CompatibleSlots(ids,old.slots)){full_.erase(it);return fail("FULL_SNAPSHOT_ID_MISMATCH");}
    if((missing!=0&&missing!=2)||ids[missing]||current.observed[missing]||
       !current.observed[1]||!current.observed[2-missing])return fail("INVALID_MISSING_SLOT");
    const Eigen::Matrix3d aligned=b121AlignCube(old.model.middle.axes,current.middle.axes);
    const Eigen::Matrix3d motion=current.middle.axes*aligned.transpose();
    if(Eigen::AngleAxisd(motion).angle()>.12)return fail("FULL_SNAPSHOT_ROTATION_MISMATCH");
    const int other=2-missing;
    const auto transported=[&](const LocalCube& q)->Eigen::Vector3d{
      return current.middle.center+motion*(q.center-old.model.middle.center);
    };
    if((transported(old.model.slots[other])-current.slots[other].center).norm()>.012)return fail("FULL_SNAPSHOT_RELATIVE_CENTER_MISMATCH");
    const auto other_axes=motion*old.model.slots[other].axes;
    if(Eigen::AngleAxisd(b121AlignCube(other_axes,current.slots[other].axes).transpose()*current.slots[other].axes).angle()>.0523598776)return fail("FULL_SNAPSHOT_RELATIVE_AXIS_MISMATCH");
    LocalCube q=old.model.slots[missing];q.center=transported(q);q.axes=motion*q.axes;q.inferred=true;
    if(!q.center.allFinite()||!q.axes.allFinite())return fail("FULL_SNAPSHOT_INVALID_POSE");
    if(reason)*reason="COMPATIBLE_FULL_SNAPSHOT";
    return q;
  }
  B121TrackResult update(uint64_t id,int64_t stamp,const B121Slots& ids,
      const PreviewTowerModel& raw,const std::array<const std::vector<Eigen::Vector3d>*,3>& clouds){
    B121TrackResult out;out.model=raw;
    auto reject=[&](const std::string& reason){out.reason=reason;erase(id);return out;};
    if(!id||stamp<=0||ids[1]!=id||!raw.observed[1]||!raw.middle.center.allFinite()||!raw.middle.axes.allFinite())
      return reject("INVALID_ANCHOR");
    for(auto it=tracks_.begin();it!=tracks_.end();){
      // Different towers are updated sequentially from the SAME RGB-D
      // acquisition. Equal timestamp for another ID is not time reversal.
      if(stamp<it->second.stamp||(stamp==it->second.stamp&&it->first==id)||
         stamp-it->second.stamp>120000000LL)it=tracks_.erase(it);else ++it;
    }
    for(auto it=full_.begin();it!=full_.end();){
      if(stamp<it->second.stamp||stamp-it->second.stamp>1000000000LL)it=full_.erase(it);else ++it;
    }
    auto saved=full_.find(id);
    if(saved!=full_.end()&&!b121CompatibleSlots(ids,saved->second.slots))full_.erase(saved);
    auto old=tracks_.find(id);
    const bool compatible=old!=tracks_.end()&&b121CompatibleSlots(ids,old->second.slots);
    const auto remember=[&](const PreviewTowerModel& model){
      State next;next.model=model;next.slots=ids;next.stamp=stamp;
      if(compatible){
        const double dt=(stamp-old->second.stamp)*1e-9;
        if(dt>0.){next.velocity=(model.middle.center-old->second.model.middle.center)/dt;
          if(next.velocity.norm()>1.5)next.velocity.setZero();}
      }
      tracks_[id]=next;
    };
    if(!compatible){remember(raw);out.reason="INITIALIZED_CURRENT_CAD";return out;}
    // Prediction lives in camera coordinates, not a static world assumption.
    // It is bounded against current CAD; fast motion reinitializes.
    const auto& prev=old->second;const double dt=(stamp-prev.stamp)*1e-9;
    Eigen::Vector3d predicted=prev.model.middle.center+dt*prev.velocity;
    Eigen::Matrix3d prior_axes=b121AlignCube(prev.model.middle.axes,raw.middle.axes);
    if((predicted-raw.middle.center).norm()>.040||
       Eigen::AngleAxisd(prior_axes.transpose()*raw.middle.axes).angle()>.12){
      remember(raw);out.reason="RELOCALIZED_CURRENT_CAD";return out;
    }
    // Match current points to visible cube faces; ignore grazing/back
    // surfaces and ambiguous edges. Recompute correspondences at each step.
    struct Hit{Eigen::Vector3d p,origin,n;double half;int slot;};
    auto hitsFor=[&](const Eigen::Vector3d& c,const Eigen::Matrix3d& R){
      std::vector<Hit> hits;hits.reserve(480);
      const Eigen::Matrix3d delta=R*raw.middle.axes.transpose();
      for(int k=0;k<3;++k){
        if(!raw.observed[k]||!clouds[k]||clouds[k]->size()<80)continue;
        const auto& slot=raw.slots[k];const Eigen::Vector3d origin=c+delta*(slot.center-raw.middle.center);
        const Eigen::Matrix3d axes=delta*slot.axes;
        const double half=slot.edge*.5;
        const auto& points=*clouds[k];const size_t stride=std::max<size_t>(1,(points.size()+159)/160);
        for(size_t j=0;j<points.size();j+=stride){
          const auto& p=points[j];if(!p.allFinite())continue;
          const Eigen::Vector3d v=axes.transpose()*(p-origin);
          Eigen::Index a=0;v.cwiseAbs().maxCoeff(&a);
          const double sign=v[a]>=0.?1.:-1.;
          const Eigen::Vector3d n=sign*axes.col(a),face=origin+half*n;
          if(face.norm()<.15||n.dot(face.normalized())>-.25||
             std::abs(sign*v[a]-half)>.018||std::abs(v[(a+1)%3])>half-.008||
             std::abs(v[(a+2)%3])>half-.008)continue;
          hits.push_back({p,origin,n,half,k});
        }
      }
      return hits;
    };
    // Independent raw correspondences fix the evaluation set; optimizing
    // cannot improve RMS merely by dropping difficult samples.
    const auto reference=hitsFor(raw.middle.center,raw.middle.axes);
    std::array<int,3> ref_counts{};double raw_sq=0.;
    for(const auto& h:reference){++ref_counts[h.slot];const double e=h.n.dot(h.p-h.origin)-h.half;raw_sq+=e*e;}
    out.reference_counts=ref_counts;
    for(int k=0;k<3;++k)if(raw.observed[k]&&ref_counts[k]<20)
      return reject("INSUFFICIENT_CURRENT_SLOT_SUPPORT slot="+std::to_string(k)+" n="+std::to_string(ref_counts[k]));
    if(reference.size()<60)return reject("INSUFFICIENT_CURRENT_POINTS");
    out.raw_rms_mm=1000.*std::sqrt(raw_sq/reference.size());out.support=reference.size();
    Eigen::Vector3d c=predicted;Eigen::Matrix3d R=prior_axes;out.prior_used=true;
    using M=Eigen::Matrix<double,6,6>;using V=Eigen::Matrix<double,6,1>;
    constexpr double lever=.35; // normalize angular columns into metre scale
    for(int iter=0;iter<3;++iter){
      const auto hits=hitsFor(c,R);
      std::array<int,3> counts{};for(const auto& h:hits)++counts[h.slot];
      for(int k=0;k<3;++k)if(raw.observed[k]&&counts[k]<20)return reject("LOST_SLOT_CORRESPONDENCE");
      M H=M::Zero();V g=V::Zero();
      for(const auto& h:hits){
        const double e=h.n.dot(h.p-h.origin)-h.half;
        const double w=std::min(1.,.006/std::max(1e-9,std::abs(e)))/counts[h.slot];
        V J;J.head<3>()=-h.n;J.tail<3>()=h.n.cross(h.p-c)/lever;
        H.noalias()+=w*J*J.transpose();g.noalias()+=w*J*e;
      }
      Eigen::SelfAdjointEigenSolver<M> eig(H);
      if(eig.info()!=Eigen::Success||eig.eigenvalues()[5]<=1e-9)return reject("DEGENERATE");
      for(int j=0;j<6;++j)out.eigenvalues[j]=eig.eigenvalues()[j];
      const double threshold=.015*eig.eigenvalues()[5];out.rank=0;
      V step=V::Zero();
      for(int j=0;j<6;++j)if(eig.eigenvalues()[j]>threshold){
        ++out.rank;const auto v=eig.eigenvectors().col(j);
        step-=v*(v.dot(g)/(eig.eigenvalues()[j]+.02));
      }
      // A single planar view cannot determine full translation/rotation.
      // Do not let the prediction invent any null-space motion: anchor
      // unobservable components back to the independent current raw fit.
      if(out.rank<3)return reject("UNOBSERVABLE");
      V raw_delta;raw_delta.head<3>()=raw.middle.center-c;
      const Eigen::AngleAxisd aa(raw.middle.axes*R.transpose());
      raw_delta.tail<3>()=lever*aa.angle()*aa.axis();
      for(int j=0;j<6;++j)if(eig.eigenvalues()[j]<=threshold){
        const auto v=eig.eigenvectors().col(j);step+=v*v.dot(raw_delta);
      }
      if(!step.allFinite())return reject("NONFINITE_STEP");
      const double tr=step.head<3>().norm(),rot=step.tail<3>().norm()/lever;
      if(tr>.012)step.head<3>()*=.012/tr;
      if(rot>.05)step.tail<3>()*=.05/rot;
      c+=step.head<3>();const Eigen::Vector3d w=step.tail<3>()/lever;
      if(w.norm()>1e-10)R=Eigen::AngleAxisd(w.norm(),w.normalized()).toRotationMatrix()*R;
      ++out.iterations;if(step.norm()<1e-5)break;
    }
    const Eigen::Matrix3d delta=R*raw.middle.axes.transpose();
    out.shift_mm=1000.*(c-raw.middle.center).norm();
    out.angle_deg=57.295779513*Eigen::AngleAxisd(delta).angle();
    out.candidate_pose_valid=c.allFinite()&&delta.allFinite();
    out.shift_optical_mm=1000.*(c-raw.middle.center);
    const Eigen::AngleAxisd rotation(delta);
    out.rotation_optical_deg=57.295779513*rotation.angle()*rotation.axis();
    for(int k=0;k<3;++k)if(raw.observed[k])
      out.slot_shift_mm[k]=1000.*(c+delta*(raw.slots[k].center-raw.middle.center)-raw.slots[k].center);
    if(out.shift_mm>12.||out.angle_deg>3.)return reject("CURRENT_CAD_DISAGREEMENT");
    double sq=0.;std::array<double,3> old_sq{},new_sq{},old_sum{},new_sum{};
    for(const auto& h:reference){
      const Eigen::Vector3d n=delta*h.n,origin=c+delta*(h.origin-raw.middle.center);
      const double e=n.dot(h.p-origin)-h.half,old_e=h.n.dot(h.p-h.origin)-h.half;
      sq+=e*e;new_sq[h.slot]+=e*e;old_sq[h.slot]+=old_e*old_e;
      old_sum[h.slot]+=old_e;new_sum[h.slot]+=e;
    }
    out.rms_mm=1000.*std::sqrt(sq/reference.size());
    for(int k=0;k<3;++k)if(ref_counts[k]){
      out.raw_slot_rms_mm[k]=1000.*std::sqrt(old_sq[k]/ref_counts[k]);
      out.candidate_slot_rms_mm[k]=1000.*std::sqrt(new_sq[k]/ref_counts[k]);
      out.raw_slot_signed_mm[k]=1000.*old_sum[k]/ref_counts[k];
      out.candidate_slot_signed_mm[k]=1000.*new_sum[k]/ref_counts[k];
    }
    if(!std::isfinite(out.rms_mm)||out.rms_mm>6.||out.rms_mm>out.raw_rms_mm+1.){
      char b[96];
      std::snprintf(b,sizeof(b),"CURRENT_SURFACE_RMS rms=%.2f raw=%.2f limit=%.2f",
        out.rms_mm,out.raw_rms_mm,std::min(6.,out.raw_rms_mm+1.));
      return reject(b);
    }
    for(int k=0;k<3;++k)if(raw.observed[k]&&
      std::sqrt(new_sq[k]/ref_counts[k])>std::min(.008,std::sqrt(old_sq[k]/ref_counts[k])+.0015))
      return reject("SLOT_RESIDUAL_REGRESSION");
    out.model.middle.center=c;out.model.middle.axes=R;
    for(auto& slot:out.model.slots){slot.center=c+delta*(slot.center-raw.middle.center);slot.axes=delta*slot.axes;}
    out.accepted=true;out.reason="CURRENT_DEPTH_TRACKED";
    // Caller must explicitly discard state if current image/depth projection
    // rejects this candidate. No inferred slot is ever promoted to observed.
    remember(out.model);return out;
  }
};
} // namespace nvwa
