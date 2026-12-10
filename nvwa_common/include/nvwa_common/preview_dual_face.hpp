#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
namespace nvwa {
// R1: two independent denominators plus a full-ROI conflict veto.
// "assigned" here means inside the spatial envelope, NOT RANSAC ownership.
struct DualFaceScaleCoverage {
  double assigned=0.,surface=0.,foreign=0.,legacy=0.;
};
inline DualFaceScaleCoverage dualFaceScaleCoverage(const LocalCube& q,
    const std::vector<Eigen::Vector3d>& cloud,double band){
  DualFaceScaleCoverage out;
  if(cloud.empty()||!std::isfinite(band)||band<=0.||q.edge<=0.)return out;
  size_t assigned=0,good=0,foreign=0,legacy=0;
  const double half=q.edge*.5;
  for(const auto& p:cloud){
    if(!p.allFinite())continue;
    const double extent=(q.axes.transpose()*(p-q.center)).cwiseAbs().maxCoeff();
    if(extent<=half+band){
      ++assigned;
      if(std::abs(extent-half)<=band)++good;
    }
    if(extent<half-.5*band)++foreign;
    if(extent<=half+.018&&std::abs(extent-half)<=.012)++legacy;
  }
  out.assigned=double(assigned)/cloud.size();
  out.surface=assigned?double(good)/assigned:0.;
  out.foreign=double(foreign)/cloud.size();
  out.legacy=double(legacy)/cloud.size();
  return out;
}
struct DualFaceScaleAudit {
  size_t seams=0,rms_rejected=0,angle_rejected=0,support_rejected=0;
  size_t pair_pass=0,coverage_evaluated=0,projection_evaluated=0;
  // T1: producer accounting is separate from the consumer. A pair inside
  // the measured angle window is delegated, not claimed as a measured seam.
  size_t producer_pairs=0,producer_delegated=0,producer_quality_rejected=0;
  size_t producer_angle_rejected=0,producer_intersection_rejected=0;
  size_t producer_strip_rejected=0,producer_interval_rejected=0;
  size_t producer_bins_rejected=0,producer_added=0,producer_measured_seams=0;
  // Each visited consumer seam has exactly one terminal outcome.
  size_t available_seams=0,index_rejected=0,anchor_rejected=0;
  size_t seam_length_rejected=0,grazing_rejected=0,axes_rejected=0,transverse_rejected=0;
  size_t unexplained_rejected=0,foreign_rejected=0,coverage_rejected=0;
  size_t vertices_rejected=0,projected_clipped_rejected=0,silhouette_rejected=0;
  size_t accepted_seams=0,ambiguity_events=0;
  bool consumer_complete=false;
  // T2 sub-stage counters (not additional terminal outcomes).
  size_t joint_size_pass=0,joint_center_attempts=0,joint_center_candidates=0;
  size_t joint_center_infeasible=0,joint_face_rejected=0,joint_accepted=0;
  double joint_shift_mm=0.,joint_interval_mm=0.,joint_owned_share=0.;
  double joint_face_support=0.,joint_before_assigned=0.,joint_after_assigned=0.;
  size_t rejectedSeams() const {
    return index_rejected+anchor_rejected+support_rejected+angle_rejected+rms_rejected+
      seam_length_rejected+grazing_rejected+axes_rejected+transverse_rejected+
      unexplained_rejected+foreign_rejected+coverage_rejected+vertices_rejected+
      projected_clipped_rejected+silhouette_rejected;
  }
  size_t producerOutcomes() const {
    return producer_delegated+producer_quality_rejected+producer_angle_rejected+
      producer_intersection_rejected+producer_strip_rejected+producer_interval_rejected+
      producer_bins_rejected+producer_added;
  }
  double band=0.,assigned=0.,surface=0.,foreign=0.,legacy_coverage=0.;
};
// R2 preview-only gates; never relax the legacy measured path.
inline bool dualPreviewSeamLength(double length,double edge,double band){
  return std::isfinite(length)&&length>=edge-(.025+band)&&length<=edge+.025;
}
inline bool dualPreviewTransverse(double a,double b,double edge){
  return std::max(a,b)>=edge-.025&&std::min(a,b)>=.15*edge;
}
// Joint size evidence: measured supports are noisy partial extents, not
// certified lower bounds. A large span cannot compensate an oversized or
// unsupported second face. No changes to the strict measured predicates.
inline bool dualJointSize(double seam,double a,double b,double edge,double band){
  const std::array<double,3> x{{seam,a,b}};
  if(!std::isfinite(seam)||!std::isfinite(a)||!std::isfinite(b)||
     seam<.04||std::min(a,b)<.15*edge)return false;
  if(*std::max_element(x.begin(),x.end())>edge+.025)return false;
  if(*std::max_element(x.begin(),x.end())<edge-std::max(.030,2.*band))return false;
  return std::count_if(x.begin(),x.end(),[&](double v){
    return v>=edge-std::max(.060,3.*band);
  })>=2;
}
struct DualJointCenter {
  LocalCube cube;
  DualFaceScaleCoverage cov;
  double face_support=0.,owned_share=0.,interval=0.,shift=0.;
  size_t evaluated=0;
};
// Keep both observed plane offsets, then search only along their common
// edge. Quantile bounds of BOTH inlier sets constrain a feasible center.
// Test at most five centers, all against the original unfiltered ROI.
// No extrapolated points, no ownership-based change of denominator.
inline std::optional<DualJointCenter> dualJointFit(const LocalCube& seed,
    const Eigen::Vector3d& anchor,const MeasuredEdge& seam,
    const PlaneFit& a,const PlaneFit& b,
    const std::vector<Eigen::Vector3d>& cloud,double band){
  const double half=seed.edge*.5;
  const Eigen::Vector3d n=seed.axes.col(0),t=seed.axes.col(1),line=seed.axes.col(2);
  std::vector<double> along[2],offset[2];
  std::vector<unsigned char> owners(cloud.size(),0);
  const PlaneFit* planes[2]={&a,&b};
  for(int face=0;face<2;++face){
    const Eigen::Vector3d axis=face==0?n:t;
    for(size_t k:planes[face]->inliers){
      if(k>=cloud.size()||!cloud[k].allFinite())continue;
      const Eigen::Vector3d d=cloud[k]-anchor;
      along[face].push_back(d.dot(line));offset[face].push_back(d.dot(axis));
      owners[k]|=static_cast<unsigned char>(1u<<face);
    }
    if(along[face].size()<40)return {};
    std::sort(along[face].begin(),along[face].end());
    std::sort(offset[face].begin(),offset[face].end());
  }
  // The small offset correction compensates for orthogonalization of the
  // two noisy normals. It is bounded by the existing depth noise band.
  const double dn=offset[0][offset[0].size()/2],dt=offset[1][offset[1].size()/2];
  if(std::abs(dn)>band||std::abs(dt)>band)return {};
  double lo=std::min((seam.a-anchor).dot(line),(seam.b-anchor).dot(line));
  double hi=std::max((seam.a-anchor).dot(line),(seam.b-anchor).dot(line));
  for(int face=0;face<2;++face){
    const auto& v=along[face];
    lo=std::min(lo,v[v.size()/50]);hi=std::max(hi,v[v.size()-1-v.size()/50]);
  }
  const double lower=std::max(-half,hi-half-band);
  const double upper=std::min(half,lo+half+band);
  if(!std::isfinite(lower)||!std::isfinite(upper)||lower>upper)return {};
  const double preferred=std::clamp((lo+hi)*.5,lower,upper);
  const std::array<double,5> shifts{{preferred,std::clamp(0.,lower,upper),
    lower,upper,(lower+upper)*.5}};
  DualJointCenter best;double best_score=-1e9;bool have=false;
  size_t evaluated=0;
  const double owned=double(std::count_if(owners.begin(),owners.end(),
    [](unsigned char x){return x!=0;}))/cloud.size();
  for(size_t j=0;j<shifts.size();++j){
    bool duplicate=false;
    for(size_t k=0;k<j;++k)if(std::abs(shifts[j]-shifts[k])<1e-6)duplicate=true;
    if(duplicate)continue;
    LocalCube q=seed;q.center+=dn*n+dt*t+shifts[j]*line;
    const auto cov=dualFaceScaleCoverage(q,cloud,band);
    size_t good[2]={0,0},total[2]={0,0};
    for(size_t k=0;k<cloud.size();++k){
      if(!owners[k])continue;
      const Eigen::Vector3d p=q.axes.transpose()*(cloud[k]-q.center);
      for(int f=0;f<2;++f)if(owners[k]&(1u<<f)){
        ++total[f];
        if(std::abs(p[f]-half)<=band&&p.cwiseAbs().maxCoeff()<=half+band)++good[f];
      }
    }
    const double face_support=std::min(total[0]?double(good[0])/total[0]:0.,
      total[1]?double(good[1])/total[1]:0.);
    ++evaluated;
    const bool pass=cov.assigned>=.70&&cov.surface>=.85&&cov.foreign<=.05&&face_support>=.85;
    // Prefer a candidate that passes all independent gates; the score
    // otherwise ranks diagnostics only, never overrides a hard veto.
    const double score=(pass?10.:0.)+cov.assigned+cov.surface+face_support-2.*cov.foreign;
    if(!have||score>best_score+1e-9){
      have=true;best_score=score;best.cube=q;best.cov=cov;
      best.face_support=face_support;best.owned_share=owned;
      best.interval=upper-lower;best.shift=(q.center-seed.center).norm();
    }
  }
  if(!have)return {};
  best.evaluated=evaluated;return best;
}
// The measured producer rejects |dot|>.15. Reuse its planes, but generate
// the missing .15..sin(10deg) seams independently for inferred preview.
// The same RMS, strip support, shared interval and five-bin rules apply.
// No mutation of MeasuredCuboid, longest_m, corners or size evidence.
inline std::vector<MeasuredEdge> dualPreviewSeams(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,DualFaceScaleAudit* audit=nullptr){
  auto seams=m.edges;
  if(audit)audit->producer_measured_seams=m.edges.size();
  const double band=rangeDepthBand(medianDepth(cloud));
  const double rms=rangePlaneRmsFromBand(band);
  const double strip=rangeSupportWidth(band,.035);
  for(size_t i=0;i<m.planes.size();++i)for(size_t j=i+1;j<m.planes.size();++j){
    const auto& a=m.planes[i];const auto& b=m.planes[j];
    if(audit)++audit->producer_pairs;
    if(!a.normal.allFinite()||!b.normal.allFinite()||
       !std::isfinite(a.rmse)||!std::isfinite(b.rmse)||
       a.rmse>rms||b.rmse>rms||a.inliers.size()<40||b.inliers.size()<40){
      if(audit)++audit->producer_quality_rejected;continue;
    }
    const double dot=std::abs(a.normal.dot(b.normal));
    if(dot<=.15){if(audit)++audit->producer_delegated;continue;}
    if(dot>std::sin(10.*3.141592653589793/180.)){
      if(audit)++audit->producer_angle_rejected;continue;
    }
    auto line=planeIntersection(a,b,.9);
    if(!line){if(audit)++audit->producer_intersection_rejected;continue;}
    auto support=[&](const PlaneFit& p){
      std::vector<double> ts;ts.reserve(p.inliers.size());
      for(size_t k:p.inliers){
        if(k>=cloud.size()||!cloud[k].allFinite())continue;
        const Eigen::Vector3d d=cloud[k]-line->point;
        const double t=d.dot(line->direction);
        if((d-t*line->direction).norm()<=strip)ts.push_back(t);
      }
      std::sort(ts.begin(),ts.end());return ts;
    };
    const auto u=support(a),v=support(b);
    if(u.size()<8||v.size()<8){if(audit)++audit->producer_strip_rejected;continue;}
    const double lo=std::max(u[u.size()/50],v[v.size()/50]);
    const double hi=std::min(u[u.size()-1-u.size()/50],v[v.size()-1-v.size()/50]);
    if(!std::isfinite(lo)||!std::isfinite(hi)||hi-lo<.04){if(audit)++audit->producer_interval_rejected;continue;}
    auto covered=[&](const std::vector<double>& ts){
      std::array<bool,5> bins{};
      for(double x:ts)if(x>=lo&&x<=hi)
        bins[std::min(4,int((x-lo)/(hi-lo)*5))]=true;
      return std::all_of(bins.begin(),bins.end(),[](bool b){return b;});
    };
    if(!covered(u)||!covered(v)){if(audit)++audit->producer_bins_rejected;continue;}
    seams.push_back({line->point+lo*line->direction,line->point+hi*line->direction,i,j});
    if(audit)++audit->producer_added;
  }
  return seams;
}
// No detector class or history. Two independently supported planes, a
// near-full shared edge, transverse span and an independent silhouette.
inline std::optional<LocalCube> previewDualFaceCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,const cv::Mat& mask,
    double sx,double sy,const cv::Mat& K,const cv::Mat& D,std::string* reason=nullptr,
    bool scale_preview=false,bool allow_legacy=true,DualFaceScaleAudit* audit=nullptr,
    bool joint_preview=false){
  joint_preview=joint_preview&&scale_preview;
  const auto fail=[&](const char* why)->std::optional<LocalCube>{if(reason)*reason=why;return {};};
  if(cloud.size()<80||cloud.size()>1600||m.planes.size()<2)return fail("NO_TWO_PLANES");
  if(mask.empty()||mask.type()!=CV_8UC1||sx<=0||sy<=0||
     (std::abs(edge-.20)>.001&&std::abs(edge-.35)>.001))return fail("INVALID_INPUT");
  cv::Mat binary;cv::compare(mask,0,binary,cv::CMP_GT);
  const int mask_area=cv::countNonZero(binary);
  if(mask_area<400)return fail("MASK_AREA");
  const auto bounds=cv::boundingRect(binary);
  if(bounds.x<3||bounds.y<3||bounds.br().x>mask.cols-3||bounds.br().y>mask.rows-3)return fail("MASK_CLIPPED");
  std::optional<LocalCube> best,scaled_best;
  bool scaled_ambiguous=false;
  const char* last="NO_ORTHOGONAL_PAIR";
  const auto seams=scale_preview?dualPreviewSeams(m,cloud,audit):m.edges;
  if(audit)audit->available_seams=seams.size();
  for(const auto& seam:seams){
    if(audit)++audit->seams;
    if(seam.first>=m.planes.size()||seam.second>=m.planes.size()){
      if(audit)++audit->index_rejected;continue;
    }
    const auto& a=m.planes[seam.first];const auto& b=m.planes[seam.second];
    const Eigen::Vector3d anchor=(seam.a+seam.b)*.5;
    if(anchor.z()<.15||!anchor.allFinite()){if(audit)++audit->anchor_rejected;continue;}
    const double band=rangeDepthBand(anchor.z());
    // Only consume measured, supported seams. The upstream measurement's
    // own range-aware RMS and angle checks remain intact.
    if(a.inliers.size()<40||b.inliers.size()<40){if(audit)++audit->support_rejected;continue;}
    const double dot=std::abs(a.normal.dot(b.normal));
    const double angle_limit=scale_preview?std::sin(10.*3.141592653589793/180.):.10;
    if(!a.normal.allFinite()||!b.normal.allFinite()||
       !std::isfinite(dot)||dot>angle_limit){if(audit)++audit->angle_rejected;continue;}
    if(!std::isfinite(a.rmse)||!std::isfinite(b.rmse)){if(audit)++audit->rms_rejected;continue;}
    const bool legacy_pair=allow_legacy&&dot<=.10&&a.rmse<=.006&&b.rmse<=.006;
    const bool scaled_pair=scale_preview&&a.rmse<=2.*band&&b.rmse<=2.*band;
    if(!legacy_pair&&!scaled_pair){if(audit)++audit->rms_rejected;continue;}
    if(audit){++audit->pair_pass;audit->band=band;}
    const bool legacy_seam=legacy_pair&&std::abs(seam.length()-edge)<=.025;
    const bool scaled_seam=scaled_pair&&dualPreviewSeamLength(seam.length(),edge,band);
    if(!legacy_seam&&!scaled_seam&&!(joint_preview&&scaled_pair)){if(audit)++audit->seam_length_rejected;last="SEAM_LENGTH";continue;}
    Eigen::Vector3d n=a.normal,t=b.normal;
    if(n.dot(anchor)>0)n=-n;if(t.dot(anchor)>0)t=-t;
    if(-n.dot(anchor.normalized())<.20||-t.dot(anchor.normalized())<.20){if(audit)++audit->grazing_rejected;continue;}
    t=(t-n*n.dot(t)).normalized();
    const Eigen::Vector3d line=n.cross(t).normalized();
    if(!line.allFinite()){if(audit)++audit->axes_rejected;continue;}
    auto span=[&](const PlaneFit& p,const Eigen::Vector3d& inward){
      std::vector<double> v;v.reserve(p.inliers.size());std::array<bool,5> bins{};
      for(size_t i:p.inliers){
        if(i>=cloud.size())continue;
        const double d=(cloud[i]-anchor).dot(inward);v.push_back(d);
        if(d>=-.01&&d<=edge+.01)bins[std::clamp(int(d/edge*5),0,4)]=true;
      }
      if(v.size()<40)return -1.;
      std::sort(v.begin(),v.end());
      if(v[v.size()/50]<-.025||v[v.size()-1-v.size()/50]>edge+.025||
         std::count(bins.begin(),bins.end(),true)<2)return -1.;
      return v[v.size()-1-v.size()/50];
    };
    const double sa=span(a,-t),sb=span(b,-n);
    const bool legacy_span=legacy_seam&&sa>=.30*edge&&sb>=.30*edge&&std::max(sa,sb)>=edge-.025;
    const bool scaled_span=scaled_seam&&dualPreviewTransverse(sa,sb,edge);
    const bool joint_size=joint_preview&&scaled_pair&&dualJointSize(seam.length(),sa,sb,edge,band);
    if(joint_size&&audit)++audit->joint_size_pass;
    if(!legacy_span&&!scaled_span&&!joint_size){
      if(!legacy_seam&&!scaled_seam){if(audit)++audit->seam_length_rejected;last="SEAM_LENGTH";}
      else{if(audit)++audit->transverse_rejected;last="TRANSVERSE_SUPPORT";}
      continue;
    }
    LocalCube q;q.edge=edge;q.center=anchor-(n+t)*edge*.5;
    q.axes.col(0)=n;q.axes.col(1)=t;q.axes.col(2)=line;
    auto cov=dualFaceScaleCoverage(q,cloud,band);
    const bool legacy_ok=legacy_span&&cov.legacy>=.85;
    const bool old_scaled_ok=scaled_span&&cov.assigned>=.70&&cov.surface>=.85&&cov.foreign<=.05;
    bool joint_used=false,joint_face_ok=false;
    // Never replace an existing strict or R2 geometrically supported seed.
    // Joint search is a fallback for otherwise failing hypotheses.
    if(joint_size&&!legacy_ok&&!old_scaled_ok){
      if(audit){++audit->joint_center_attempts;audit->joint_before_assigned=cov.assigned;}
      if(auto fit=dualJointFit(q,anchor,seam,a,b,cloud,band)){
        q=fit->cube;cov=fit->cov;joint_used=true;joint_face_ok=fit->face_support>=.85;
        if(audit){
          audit->joint_center_candidates+=fit->evaluated;
          audit->joint_shift_mm=1000.*fit->shift;audit->joint_interval_mm=1000.*fit->interval;
          audit->joint_owned_share=fit->owned_share;audit->joint_face_support=fit->face_support;
          audit->joint_after_assigned=cov.assigned;
          if(!joint_face_ok)++audit->joint_face_rejected;
        }
      }else if(audit)++audit->joint_center_infeasible;
    }
    if(audit){
      ++audit->coverage_evaluated;
      audit->assigned=cov.assigned;audit->surface=cov.surface;
      audit->foreign=cov.foreign;audit->legacy_coverage=cov.legacy;
    }
    const bool scaled_ok=old_scaled_ok||(joint_used&&joint_face_ok&&
      cov.assigned>=.70&&cov.surface>=.85&&cov.foreign<=.05);
    if(!legacy_ok&&!scaled_ok){
      last=scaled_pair&&cov.assigned<.70?"CLOUD_UNEXPLAINED":
        scaled_pair&&cov.foreign>.05?"CLOUD_FOREIGN":"CLOUD_COVERAGE";
      if(audit){
        if(scaled_pair&&cov.assigned<.70)++audit->unexplained_rejected;
        else if(scaled_pair&&cov.foreign>.05)++audit->foreign_rejected;
        else ++audit->coverage_rejected;
      }
      continue;
    }
    if(audit)++audit->projection_evaluated;
    std::vector<cv::Point3d> xyz;
    for(const auto& p:q.vertices())if(p.allFinite()&&p.z()>.15)xyz.emplace_back(p.x(),p.y(),p.z());
    if(xyz.size()!=8){if(audit)++audit->vertices_rejected;continue;}
    std::vector<cv::Point2d> uv;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
    std::vector<cv::Point> poly,hull;
    for(auto p:uv){
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x*sx<3||p.y*sy<3||
         p.x*sx>=mask.cols-3||p.y*sy>=mask.rows-3)break;
      poly.emplace_back(cvRound(p.x*sx),cvRound(p.y*sy));
    }
    if(poly.size()!=8){if(audit)++audit->projected_clipped_rejected;last="PROJECTED_CLIPPED";continue;}
    cv::convexHull(poly,hull);
    cv::Mat silhouette=cv::Mat::zeros(mask.size(),CV_8UC1),inter;
    cv::fillConvexPoly(silhouette,hull,cv::Scalar(255));cv::bitwise_and(silhouette,binary,inter);
    const int overlap=cv::countNonZero(inter),area=cv::countNonZero(silhouette);
    if(!area||double(overlap)/mask_area<.90||double(overlap)/(area+mask_area-overlap)<.80){
      if(audit)++audit->silhouette_rejected;last="SILHOUETTE_IOU";continue;
    }
    if(audit){++audit->accepted_seams;if(joint_used)++audit->joint_accepted;}
    if(legacy_ok){
      LocalCube old=q;old.coverage=cov.legacy;
      if(best&&(best->center-old.center).norm()>.025){
        if(audit)++audit->ambiguity_events;
        return fail("AMBIGUOUS_PAIR");
      }
      if(!best||old.coverage>best->coverage)best=old;
    }
    if(scaled_ok){
      q.coverage=cov.surface;
      q.inferred=true;q.size_status=CadSizeStatus::NOT_MEASURED;
      if(scaled_best&&(scaled_best->center-q.center).norm()>.025){scaled_ambiguous=true;if(audit)++audit->ambiguity_events;}
      if(!scaled_best||q.coverage>scaled_best->coverage)scaled_best=q;
    }
  }
  if(audit)audit->consumer_complete=true;
  // Strict legacy success retains its original grade; the experiment
  // cannot promote or replace it. Expanded candidates are display only.
  if(best){if(reason)*reason="OK";return best;}
  if(scaled_ambiguous)return fail("AMBIGUOUS_PAIR");
  if(!scaled_best)return fail(last);
  if(reason)*reason="OK";return scaled_best;
}
// Strip a SMALL non-material appendage, e.g. a neutral floor leaking into
// a red/blue Seg mask. Actual raw cloud is still used for certification.
inline cv::Mat previewMaterialSilhouette(const cv::Mat& mask,const cv::Mat& hsv){
  if(mask.empty()||mask.type()!=CV_8UC1||hsv.type()!=CV_8UC3||mask.size()!=hsv.size())return {};
  cv::Mat r1,r2,b,material,binary;
  cv::inRange(hsv,cv::Scalar(0,55,45),cv::Scalar(18,255,255),r1);
  cv::inRange(hsv,cv::Scalar(165,55,45),cv::Scalar(179,255,255),r2);
  cv::inRange(hsv,cv::Scalar(90,55,45),cv::Scalar(140,255,255),b);
  cv::bitwise_or(r1,r2,material);cv::bitwise_or(material,b,material);
  cv::compare(mask,0,binary,cv::CMP_GT);cv::bitwise_and(material,binary,material);
  const int before=cv::countNonZero(binary),after=cv::countNonZero(material);
  if(before<400||after<.80*before||after>=before)return {};
  return material;
}
}
