#pragma once
#include <nvwa_common/preview_display_kalman.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/preview_rigid_depth_track.hpp>
#include <Eigen/Geometry>

namespace nvwa {
// Display-only rigid cube filtering. Match square/cube symmetries before
// applying a local angular constant-velocity Kalman update. No rotation
// component is averaged across a different physical cube size or target.
struct DisplayObservedCorner {Eigen::Vector3d point;int kind=0;};
struct DisplayCubeEstimate {
  LocalCube raw,shown;
  bool filtered=false;
  bool depth_tracked=false,pose_rejected=false;double depth_rms_mm=0.,raw_rms_mm=0.;uint64_t track_id=0;
  std::array<Eigen::Vector3d,8> anchors{},corrections{};
  std::array<bool,8> supported{};
  const char* trace_reason="NOT_RUN";int trace_matches=0;
  Eigen::Vector3d map(const Eigen::Vector3d& p)const{
    if(!filtered)return p;
    return shown.center+shown.axes*(raw.axes.transpose()*(p-raw.center));
  }
  Eigen::Vector3d mapMeasured(const Eigen::Vector3d& p)const{
    Eigen::Vector3d q=map(p);
    if(!filtered)return q;
    double best=.012;int index=-1;
    for(int i=0;i<8;++i)if(supported[i]){
      const double d=(p-anchors[i]).norm();
      if(d<best){best=d;index=i;}
    }
    if(index>=0)q+=corrections[size_t(index)];
    return q;
  }
  // Project an observed segment onto a single rigid CAD edge if both
  // endpoints support it. Never extend a short measured segment to a full edge.
  std::pair<Eigen::Vector3d,Eigen::Vector3d> mapEdge(const Eigen::Vector3d& a,const Eigen::Vector3d& b)const{
    if(!filtered)return {a,b};
    Eigen::Vector3d x=raw.axes.transpose()*(a-raw.center),y=raw.axes.transpose()*(b-raw.center);
    const double h=raw.edge*.5;Eigen::Index along=0;(y-x).cwiseAbs().maxCoeff(&along);
    for(int k=0;k<3;++k)if(k!=along){
      const double face=x[k]>=0?h:-h;
      if(std::abs(x[k]-face)>.018||std::abs(y[k]-face)>.018)return {mapMeasured(a),mapMeasured(b)};
      x[k]=y[k]=face;
    }
    for(auto* v:{&x,&y}){if(std::abs(std::abs((*v)[along])-h)<.022)(*v)[along]=(*v)[along]>0?h:-h;}
    return {shown.center+shown.axes*x,shown.center+shown.axes*y};
  }
};
class PreviewGeometryKalman {
  struct Entry {
    uint64_t id=0,source=0;int64_t stamp=0;double edge=0.;
    LocalCube shown,pending_pose;int pending_count=0;
    Eigen::Vector3d raw_center=Eigen::Vector3d::Zero();
    Eigen::Matrix3d raw_axes=Eigen::Matrix3d::Identity(),rotation=Eigen::Matrix3d::Identity();
    std::array<DisplayKalmanAxis,3> center,angle;
    std::array<std::array<DisplayKalmanAxis,3>,8> corner;
    std::array<int,8> corner_kind{};
    std::array<int64_t,8> corner_stamp{};
  };
  std::vector<Entry> last_,next_;
  int64_t stamp_=0;uint64_t next_id_=0;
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
    if(stamp<=stamp_||stamp-stamp_>450000000LL)reset();
    stamp_=stamp;next_.clear();
  }
  void finish(){
    // Retain a briefly missed identity for reacquisition, never draw it.
    for(auto& e:last_)if(stamp_-e.stamp<=450000000LL&&next_.size()<100&&
      std::none_of(next_.begin(),next_.end(),[&](const auto& v){return v.id==e.id;}))
      next_.push_back(std::move(e));
    last_=std::move(next_);next_.clear();
  }
  DisplayCubeEstimate update(uint64_t id,const LocalCube& raw,
      const std::vector<DisplayObservedCorner>& observed={},const std::vector<Eigen::Vector3d>& cloud={}){
    DisplayCubeEstimate out{raw,raw,false};
    for(auto& p:out.anchors)p.setZero();
    for(auto& p:out.corrections)p.setZero();
    if(stamp_<=0||raw.inferred||raw.coverage<.78||!raw.center.allFinite()||!raw.axes.allFinite()||
       (raw.axes.transpose()*raw.axes-Eigen::Matrix3d::Identity()).norm()>.001||
       raw.axes.determinant()<.999){
      out.trace_reason=stamp_<=0?"NO_STAMP":raw.inferred?"INFERRED":raw.coverage<.78?"LOW_COVERAGE":"INVALID_POSE_BASIS";
      return out;
    }
    Entry e;e.source=id;e.stamp=stamp_;e.edge=raw.edge;
    auto compatible=[&](const Entry& x){return std::abs(x.edge-raw.edge)<.001&&
      ((x.raw_center-raw.center).norm()<.055||(id&&id==x.source&&(x.shown.center-raw.center).norm()<.12))&&stamp_>x.stamp&&stamp_-x.stamp<=450000000LL;};
    auto consumed=[&](const Entry& x){return std::any_of(next_.begin(),next_.end(),[&](const auto& v){return v.id==x.id;});};
    // Prefer the unique current upstream identity, then nearest metric
    // observation. Do not mint a duplicate on every dormant competing ID:
    // those duplicate tracks were causing an ambiguity feedback loop.
    auto it=last_.end(),same=last_.end();int matches=0,same_count=0;
    double best=1e9,second=1e9;
    for(auto p=last_.begin();p!=last_.end();++p)if(compatible(*p)&&!consumed(*p)){
      ++matches;
      if(id&&p->source==id){same=p;++same_count;}
      const double distance=(p->raw_center-raw.center).norm();
      if(distance<best){second=best;best=distance;it=p;}else second=std::min(second,distance);
    }
    bool cont=matches==1||same_count==1||(matches>1&&second-best>.012);
    if(same_count==1)it=same;
    out.trace_matches=matches;
    out.trace_reason=matches==0?"NO_MATCH":cont?"CONTINUED":"AMBIGUOUS_MATCH";
    if(matches>1&&!cont){
      // No identity or history is assigned to an unresolved observation.
      // Keep the measured CAD visible, but do not create another dormant
      // track in the same cluster or steal another material's posterior.
      return out;
    }
    Eigen::Matrix3d aligned=raw.axes;
    if(cont){
      aligned=align(raw.axes,it->raw_axes);
      if(log(it->raw_axes.transpose()*aligned).norm()>.65){cont=false;out.trace_reason="ROTATION_GATE";}
    }
    if(cont)e=*it;else {aligned=raw.axes;e.id=++next_id_;}
    e.source=id;
    out.track_id=e.id;
    // Gate the entire rigid observation before any coordinate is updated.
    // An isolated bad fit must not reset a track or pull the overlay toward
    // the bad raw fit via the later correction bounds.
    if(cont){
      const double distance=(raw.center-e.shown.center).norm();
      const double angle=log(e.shown.axes.transpose()*aligned).norm();
      if(distance>.035||angle>.16){
        if(e.pending_count&&(raw.center-e.pending_pose.center).norm()<.035&&
           log(e.pending_pose.axes.transpose()*aligned).norm()<.14)++e.pending_count;
        else e.pending_count=1;
        e.pending_pose=raw;e.pending_pose.axes=aligned;
        if(e.pending_count<3){
          out.raw.axes=aligned;out.shown=e.shown;out.filtered=true;out.pose_rejected=true;out.trace_reason="POSE_OUTLIER_HELD";
          e.stamp=stamp_;next_.push_back(std::move(e));return out;
        }
        // Coherent new pose for three acquisitions: reacquire, keep ID.
        e.center={};e.angle={};e.corner={};e.corner_stamp={};e.corner_kind={};
        cont=false;out.trace_reason="COHERENT_REACQUIRE";
      }
    }
    e.pending_count=0;
    const double dt=cont?std::min(.10,(stamp_-e.stamp)*1e-9):0.;
    LocalCube measurement=raw;measurement.axes=aligned;
    if(cont&&!cloud.empty()){
      if(auto tracked=trackRigidDepth(e.shown,measurement,cloud)){
        measurement=tracked->cube;out.depth_tracked=true;
        out.depth_rms_mm=tracked->rms_mm;out.raw_rms_mm=tracked->raw_rms_mm;
      }
    }
    const double sigma=.004+.012*(1.-std::clamp(raw.coverage,0.,1.));
    const Eigen::Matrix3d basis=cont?e.rotation:aligned;
    const Eigen::Vector3d innovation=log(basis.transpose()*measurement.axes);
    Eigen::Vector3d corrected,ang;
    for(int k=0;k<3;++k){
      corrected[k]=e.center[k].update(measurement.center[k],dt,sigma,.22,.06,.060);
      // Each angular block is re-centered on the last filtered orientation.
      // This is a local error-coordinate KF, not a full coupled SE(3) EKF.
      auto& a=e.angle[k];if(cont)a.x=0.;
      ang[k]=a.update(innovation[k],dt,.045,.65,.18,.35);
    }
    e.rotation=basis*exp(ang);
    // Bound a correction smoothly instead of snapping all axes back to raw
    // and discarding covariance on a single noisy frame.
    const Eigen::Vector3d shift=corrected-raw.center;
    if(shift.norm()>.025)corrected=raw.center+shift*(.025/shift.norm());
    const Eigen::Vector3d dr=log(aligned.transpose()*e.rotation);
    if(dr.norm()>.12)e.rotation=aligned*exp(dr*(.12/dr.norm()));
    // Map with the SAME symmetry representative for both input and output,
    // otherwise a 90-degree CAD relabeling would rotate observed corners.
    out.raw.axes=aligned;out.shown.center=corrected;out.shown.axes=e.rotation;
    out.filtered=cont;
    // Stabilize residual jitter of actually observed corners in local CAD
    // coordinates, using the same symmetry-aligned basis. Missing corners
    // reset immediately; a lower-quality boundary cannot inherit a triple
    // plane intersection's filter. The nominal CAD itself is never warped.
    std::array<int,8> selected{};selected.fill(-1);
    for(size_t j=0;j<observed.size();++j){
      const auto& p=observed[j];if(!p.point.allFinite()||p.kind<1||p.kind>3)continue;
      const Eigen::Vector3d local=aligned.transpose()*(p.point-raw.center);
      const Eigen::Vector3d nominal((local.x()>0?1.:-1.)*raw.edge*.5,
        (local.y()>0?1.:-1.)*raw.edge*.5,(local.z()>0?1.:-1.)*raw.edge*.5);
      if((local-nominal).norm()>.025)continue;
      const int i=(local.x()>0?1:0)+(local.y()>0?2:0)+(local.z()>0?4:0);
      if(selected[i]<0||p.kind>observed[size_t(selected[i])].kind)selected[i]=int(j);
    }
    for(int i=0;i<8;++i){
      if(selected[i]<0){
        if(stamp_-e.corner_stamp[i]>450000000LL){e.corner[i]={};e.corner_kind[i]=0;e.corner_stamp[i]=0;}
        continue;
      }
      const auto& p=observed[size_t(selected[i])];
      const Eigen::Vector3d local=aligned.transpose()*(p.point-raw.center);
      if(e.corner_kind[i]!=p.kind&&e.corner[i][0].valid){
        const Eigen::Vector3d prev(e.corner[i][0].x,e.corner[i][1].x,e.corner[i][2].x);
        if((prev-local).norm()>.025)e.corner[i]={};
      }
      const double corner_dt=e.corner_stamp[i]>0?std::min(.10,(stamp_-e.corner_stamp[i])*1e-9):0.;
      Eigen::Vector3d smoothed;
      const double sigma=p.kind==3?.005:p.kind==2?.008:.011;
      for(int k=0;k<3;++k)smoothed[k]=e.corner[i][k].update(local[k],corner_dt,sigma,.10,.025,.040);
      Eigen::Vector3d delta=e.rotation*(smoothed-local);
      if(delta.norm()>.012)delta*=.012/delta.norm();
      out.anchors[i]=p.point;out.corrections[i]=delta;out.supported[i]=true;
      e.corner_kind[i]=p.kind;e.corner_stamp[i]=stamp_;
    }
    e.raw_center=raw.center;e.raw_axes=aligned;e.stamp=stamp_;e.shown=out.shown;next_.push_back(std::move(e));
    return out;
  }
};
} // namespace nvwa
