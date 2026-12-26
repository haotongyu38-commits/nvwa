#pragma once
#include <nvwa_common/b131_pair_shadow.hpp>
#include <nvwa_common/b130_stack_preview.hpp>
#include <nvwa_common/b131_far_face.hpp>
#include <nvwa_common/b132_plane_consensus.hpp>
#include <functional>
#include <string_view>

namespace nvwa::b131 {
inline int minimumPairCorners(int layer,bool current_recovery){
  return layer==0&&current_recovery?3:4;
}

inline int pairCornerCount(const PoseBox& pose){
  return int(std::count_if(pose.keypoints.begin(),pose.keypoints.end(),[](const auto& p){
    return std::isfinite(p.x)&&std::isfinite(p.y)&&p.confidence>=.5f&&p.confidence<=1.f;
  }));
}

inline b130_stack::Ax pairStackAxes(const Eigen::Matrix3d& measured,const Eigen::Vector3d& up){
  Eigen::Index vertical=0;
  (measured.transpose()*up).cwiseAbs().maxCoeff(&vertical);
  Eigen::Vector3d z=measured.col(vertical);
  if(z.dot(up)<0.)z=-z;
  const Eigen::Vector3d x=measured.col((vertical+1)%3),y=z.cross(x);
  return {{{x.x(),x.y(),x.z()},{y.x(),y.y(),y.z()},{z.x(),z.y(),z.z()}}};
}

// The verified pair contains two current base layers and no TOP evidence.
struct VerifiedPair {
  std::array<PoseBox,2> boxes;
  LocalCube upper_cube;
  // Both CADs were measured separately and passed the original strict
  // current-depth/contact checks. Joint refits stay on the preview path.
  std::optional<std::array<LocalCube,2>> measured_bases;
};
struct PairAudit {
  std::array<int,2> train{},held{},corners{};
  std::array<double,2> support{{-1.,-1.}},raw_support{{-1.,-1.}};
  std::array<int,2> temporal_samples{};
  double single=-1.,top=-1.;
  int rejected_layer=-1;double rejected_support=-1.;int rejected_corners=-1;
  int volume_trials=0,pose_hypotheses=0;
  const char* volume_reason="NOT_RUN";
  bool contact=false,seam=false,contact_refit=false,independent_fit_missing=false,local_contact_axis=false;
  bool lower_seam_confirmed=false;
  bool lower_measured_without_corners=false;
};

inline bool retryPairWithFixedGrid(std::string_view verdict){
  return verdict=="PAIR_REFIT_HOLDOUT_OR_KPT"||verdict=="PAIR_NO_MEASURED_SEAM"||verdict=="PAIR_JOINT_FIT";
}

inline double supportOn(const LocalCube& c,const std::vector<PhysicalSample>& held){
  if(held.empty())return 0.;
  const double tol=rangeSupportWidth(rangeDepthBand(c.center.z()),.018);
  size_t hits=0;
  for(const auto& s:held){
    const auto d=(c.axes.transpose()*(s.point-c.center)).cwiseAbs().maxCoeff();
    if(std::abs(d-.5*c.edge)<=tol)++hits;
  }
  return double(hits)/held.size();
}

// Ignore arbitrary cyclic corner numbering. Never reuse a projected vertex.
inline int cornerSupport(const LocalCube& c,const PoseBox& det,const cv::Mat& K,const cv::Mat& D){
  std::vector<cv::Point3d> xyz;
  for(const auto& v:c.vertices()){
    if(!v.allFinite()||v.z()<=.15)return 0;
    xyz.emplace_back(v.x(),v.y(),v.z());
  }
  std::vector<cv::Point2d> uv;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
  const double limit=std::clamp(.10*std::min(det.x2-det.x1,det.y2-det.y1),4.,16.);
  // Maximum one-to-one matching within the original reprojection gate.
  // With near-coincident projected vertices, nearest-only assignment can
  // discard a second valid point and reject the whole measured layer.
  std::array<int,8> vertex_owner;
  vertex_owner.fill(-1);
  auto assign=[&](const auto& self,int kp,std::array<bool,8>& visited)->bool{
    const auto& p=det.keypoints[kp];
    for(int i=0;i<8;++i){
      if(visited[i]||!(std::hypot(p.x-uv[i].x,p.y-uv[i].y)<limit))continue;
      visited[i]=true;
      if(vertex_owner[i]<0||self(self,vertex_owner[i],visited)){
        vertex_owner[i]=kp;
        return true;
      }
    }
    return false;
  };
  int count=0;
  for(int kp=0;kp<8;++kp){
    const auto confidence=det.keypoints[kp].confidence;
    if(!(confidence>=.5f&&confidence<=1.f))continue;
    std::array<bool,8> visited{};
    if(assign(assign,kp,visited))++count;
  }
  return count;
}

// Refer to the original masks so a second pair needs no full-frame mask copies.
template<class Sample,class Depth,class Budget>
const char* checkPair(const SegInstance& lower,const SegInstance& upper,const std::array<PoseBox,2>& det,
    const cv::Mat& raw,const cv::Mat& hsv,bool rgb,const cv::Mat& K,const cv::Mat& D,
    const Eigen::Vector3d& up,Sample sample,Depth depth,Budget budget,bool band_step,PairAudit& a,
    std::optional<VerifiedPair>* verified=nullptr,bool optical_level_assumed=false,bool current_recovery=false,bool separate_yaw=false,
    const std::function<double(const PhysicalSample&,int)>& temporal_depth={},
    bool training_depth_only=false){
  if(verified)verified->reset();
  if(!up.allFinite()||std::abs(up.norm()-1.)>1e-5)return "PAIR_GRAVITY";
  if(raw.empty()||hsv.empty())return "PAIR_INPUT";
  const SegInstance* const layer_refs[]{&lower,&upper};
  const auto layers=[&](int k)->const SegInstance&{return *layer_refs[k];};
  for(int k=0;k<2;++k)if(layers(k).box.class_id<0||layers(k).box.class_id>1)return "PAIR_INPUT";
  const bool need_measured_lower=current_recovery&&pairCornerCount(det[0])<minimumPairCorners(0,true);
  const bool mixed=layers(0).box.class_id!=layers(1).box.class_id;
  std::array<std::optional<LocalCube>,2> cubes;
  std::array<std::vector<PhysicalSample>,2> hold,raw_hold;
  std::vector<PhysicalSample> train;
  std::vector<b130_stack::V> lower_training;
  cv::Mat mask=cv::Mat::zeros(raw.size(),CV_8U);
  std::array<cv::Rect,2> support_bounds;
  std::array<cv::Mat,2> withheld;

  for(int k=0;k<2;++k){
    if(!budget())return "PAIR_BUDGET";
    const auto& m=layers(k);const auto& b=m.box;
    if(m.mask.size()!=raw.total()||layers(1-k).mask.size()!=raw.total()||
       !(b.x1>=1&&b.y1>=1&&b.x2<=raw.cols-1&&b.y2<=raw.rows-1&&b.x2>b.x1&&b.y2>b.y1))
      return "PAIR_GRID";
    const cv::Rect bounds(int(b.x1),int(b.y1),int(std::ceil(b.x2))-int(b.x1),
                          int(std::ceil(b.y2))-int(b.y1));
    cv::Mat source(raw.size(),CV_8UC1,const_cast<uint8_t*>(m.mask.data()));
    auto combined=mask(bounds);
    combined.setTo(255,source(bounds));
    support_bounds[k]=bounds;
    withheld[k]=cv::Mat::zeros(bounds.size(),CV_8U);
    std::vector<Eigen::Vector3d> points;
    // Spatial hash avoids a row/stride alias. Drop every shared mask pixel.
    for(const auto& s:sample(m,0)){
      const auto p=s.pixel;
      if(!bounds.contains(p)||layers(1-k).mask[size_t(p.y)*raw.cols+p.x])continue;
      const unsigned hash=unsigned(p.x)*2654435761u+unsigned(p.y)*2246822519u;
      const bool reserved=(hash>>30)==0;
      auto observation=s;
      if(temporal_depth&&(!training_depth_only||!reserved)){
        if(reserved)raw_hold[k].push_back(s);
        const double z=temporal_depth(s,k);
        if(std::isfinite(z)&&z>=.25&&z<=4.&&s.point.z()>.25&&std::abs(z-s.point.z())<=.065&&
           std::abs(z-s.point.z())>1e-5){
          observation.point*=z/s.point.z();
          ++a.temporal_samples[k];
        }
      }
      if(reserved){
        hold[k].push_back(observation);
        withheld[k].at<uint8_t>(p-bounds.tl())=1;
      }else {
        points.push_back(observation.point);
        train.push_back(observation);
        if(k==0&&current_recovery){
          const auto& p3=training_depth_only?observation.point:s.point;
          lower_training.push_back({p3.x(),p3.y(),p3.z()});
        }
      }
    }
    a.train[k]=int(points.size());a.held[k]=int(hold[k].size());
    if(points.size()<80||hold[k].size()<40)return "PAIR_SPARSE";
    if(mixed){
      const int color=b.class_id;
      const auto matches=std::count_if(hold[k].begin(),hold[k].end(),[&](const auto& sample){
        const int x=sample.pixel.x*hsv.cols/raw.cols,y=sample.pixel.y*hsv.rows/raw.rows;
        const auto v=hsv.at<cv::Vec3b>(y,x);
        return v[1]>=85&&v[2]>=45&&(color==0?(v[0]<19||v[0]>164):(v[0]>=90&&v[0]<=140));
      });
      if(matches<.75*hold[k].size())return "PAIR_LAYER_MATERIAL";
    }
    const double z=medianDepth(points);
    if(!(z>=(current_recovery?1.:1.5)&&z<=4.))return "PAIR_RANGE";
    const auto measured=measureVisibleEdges(points);
    if(!budget())return "PAIR_BUDGET";
    if(auto top=fitLocalCube(measured,points,.20,false,up)){
      // A fit to training data alone may cover only a fragment of a 350 mm
      // layer. Apply the same independent check as the whole-stack veto.
      const double competing_support=supportOn(*top,hold[k]);
      if(!current_recovery||competing_support>=.78){
        a.top=competing_support;return "PAIR_COMPETING_200";
      }
    }
    cubes[k]=fitLocalCube(measured,points,.35,false,up);
    if(!cubes[k])cubes[k]=farFace(measured,points,up);
    if(current_recovery&&!(k==0&&need_measured_lower)&&(!cubes[k]||cubes[k]->inferred||
        supportOn(*cubes[k],hold[k])<.78||cornerSupport(*cubes[k],det[k],K,D)<4)){
      const auto refined=recoverRawBaseConsensus(points,up);
      if(refined&&supportOn(refined->cube,hold[k])>=.78&&
         cornerSupport(refined->cube,det[k],K,D)>=4)cubes[k]=refined->cube;
    }
    if(!cubes[k]||cubes[k]->inferred){
      if(k==0&&need_measured_lower)return "PAIR_LOWER_MEASUREMENT_REQUIRED";
      if(!verified)return k?"PAIR_UPPER_UNKNOWN":"PAIR_LOWER_UNKNOWN";
      cubes[k].reset(); // joint fit must subsequently verify this layer's own measurements
      continue;
    }
    a.support[k]=supportOn(*cubes[k],hold[k]);
    a.corners[k]=cornerSupport(*cubes[k],det[k],K,D);
    const bool measured_lower=need_measured_lower&&k==0&&z>=1.5&&a.corners[k]<4&&
      cubes[k]->size_status==CadSizeStatus::MEASURED&&a.support[k]>=.86&&
      (!temporal_depth||training_depth_only);
    a.lower_measured_without_corners=measured_lower||a.lower_measured_without_corners;
    if(a.support[k]<.78||(a.corners[k]<4&&!measured_lower)){
      if(k==0&&need_measured_lower)return "PAIR_LOWER_MEASUREMENT_REQUIRED";
      if(!verified)return a.support[k]<.78?"PAIR_HOLDOUT":"PAIR_KPT_REPROJECTION";
      cubes[k].reset();
    }
  }
  if(!budget())return "PAIR_BUDGET";
  const bool missing_fit=!cubes[0]||!cubes[1];
  const auto single=[&](const LocalCube& q){
    return .5*(supportOn(q,hold[0])+supportOn(q,hold[1]));
  };
  for(const auto& cube:cubes)if(cube)a.single=std::max(a.single,single(*cube));
  if(train.size()>1600){
    std::vector<PhysicalSample> sub;
    for(size_t i=0;i<1600;++i)sub.push_back(train[i*train.size()/1600]);
    train.swap(sub);
  }
  const auto cloud=physicalCloud(train);
  const auto whole=measureVisibleEdges(cloud);
  if(!budget())return "PAIR_BUDGET";
  if(auto q=fitLocalCube(whole,cloud,.35,false,up))a.single=std::max(a.single,single(*q));
  if(auto q=fitLocalCube(whole,cloud,.20,false,up))a.top=single(*q);
  if(a.top>=.78)return "PAIR_COMPETING_200";
  if(a.single>=.78||(!missing_fit&&a.single+.15>=.5*(a.support[0]+a.support[1])))return "PAIR_SINGLE";
  a.contact=!missing_fit&&physicalLayerContact(*cubes[0],*cubes[1],up);
  const bool refit=!a.contact;
  if(refit&&(!verified||a.lower_measured_without_corners))return "PAIR_CONTACT";
  if(!budget())return "PAIR_BUDGET";
  const auto fit_depth=[&](int x,int y){
    const cv::Point p(x,y);
    for(int k=0;k<2;++k)
      if(support_bounds[k].contains(p)&&withheld[k].at<uint8_t>(p-support_bounds[k].tl()))return 0.;
    return depth(x,y);
  };
  const StackUpperMaterial upper_layer_material{cv::Mat(raw.size(),CV_8UC1,const_cast<uint8_t*>(layers(1).mask.data())),
    layers(1).box.class_id};
  const auto* upper_material=mixed?&upper_layer_material:nullptr;
  const cv::Mat lower_mask(raw.size(),CV_8UC1,const_cast<uint8_t*>(lower.mask.data()));
  const char* rejected=nullptr;
  const auto validate_layers=[&](const B130StackPreview& volume)->bool{
    // An optical-level assumption is not a measured gravity direction.
    // A current labelled joint fit may supply its own local contact frame;
    // calibrated gravity/IMU callers always retain their reference.
    Eigen::Vector3d contact_up=up;
    if(optical_level_assumed&&volume.cells.size()==2){
      const Eigen::Vector3d axis=volume.cells[0].axes.col(2);
      if(axis.dot(up)>=.90)contact_up=axis;
    }
    if(refit&&!physicalLayerContact(volume.cells[0],volume.cells[1],contact_up)){
      rejected="PAIR_REFIT_CONTACT";return false;
    }
    auto support=a.support;
    auto corners=a.corners;
    bool lower_seam_fallback=false;
    for(int k=0;k<2;++k){
      if(cubes[k]&&(cubes[k]->center-volume.cells[k].center).norm()>.085){
        rejected="PAIR_CENTER";return false;
      }
      if(refit){
        support[k]=supportOn(volume.cells[k],hold[k]);
        corners[k]=cornerSupport(volume.cells[k],det[k],K,D);
        // Far lower corners can be weak at the table boundary. Permit a
        // single missing match, or a modest far-depth support deficit, only
        // if a measured RGB seam and two metric face extents confirm the pair.
        const bool use_seam=current_recovery&&k==0&&
          ((volume.cells[0].center.z()>=1.5&&corners[0]==3&&support[0]>=.82)||
           (volume.cells[0].center.z()>=2.&&corners[0]>=4&&support[0]>=.74&&support[0]<.78));
        lower_seam_fallback=lower_seam_fallback||use_seam;
        if((support[k]<.78||corners[k]<4)&&!use_seam){
          a.rejected_layer=k;a.rejected_support=support[k];a.rejected_corners=corners[k];
          rejected="PAIR_REFIT_HOLDOUT_OR_KPT";
          a.support=support;a.corners=corners;
          return false;
        }
      }
      if(temporal_depth&&!training_depth_only){
        // The temporal cloud must still explain the directly observed layer.
        // Keep the native current-ray mask, free-space, corners and contact
        // tests in addition to the independent denoised holdout.
        a.raw_support[k]=supportOn(refit?volume.cells[k]:*cubes[k],raw_hold[k]);
        const double min_raw_support=k==0&&lower_seam_fallback ? .82 : .68;
        if(a.raw_support[k]<min_raw_support){
          rejected="PAIR_CURRENT_DEPTH";return false;
        }
      }
      if(temporal_depth&&training_depth_only)a.raw_support[k]=support[k];
      const auto& b=volume.boxes[k];
      PoseBox box;box.x1=b[0];box.y1=b[1];box.x2=b[2];box.y2=b[3];
      const double min_iou=k==0&&lower_seam_fallback ? .68 : .55;
      if(!(bboxIoU(box,layers(k).box)>=min_iou)){
        rejected="PAIR_PROJECTION";return false;
      }
    }
    double single_support=a.single;
    if(refit)for(const auto& cell:volume.cells)single_support=std::max(single_support,single(cell));
    if(single_support+.15>=.5*(support[0]+support[1])){rejected="PAIR_SINGLE";return false;}
    B130StackPreview seam_input;
    seam_input.cells=volume.cells;
    for(const auto& layer:hold)
      seam_input.evidence_samples.insert(seam_input.evidence_samples.end(),layer.begin(),layer.end());
    seam_input.evidence_mask=mask;
    const auto e=b130MeasureLayerEvidence(seam_input,raw,hsv,rgb,layers(0).box.class_id,
      K,D,depth,budget,band_step,upper_material);
    const bool seam=e[0].extent.valid&&e[1].extent.valid&&
      e[0].face_axis==e[1].face_axis&&e[0].face_sign==e[1].face_sign;
    if((refit||mixed||a.lower_measured_without_corners)&&!seam){
      rejected="PAIR_NO_MEASURED_SEAM";return false;
    }
    const Eigen::Vector3d delta=refit?volume.cells[1].center-volume.cells[0].center:
      cubes[1]->center-cubes[0]->center;
    if(!supportsLayers(seam,true,a.contact,(delta-contact_up*delta.dot(contact_up)).norm())){
      rejected="PAIR_UNKNOWN_STRUCTURE";return false;
    }
    if(!budget())return false;
    a.support=support;a.corners=corners;a.single=single_support;a.seam=seam;
    a.lower_seam_confirmed=lower_seam_fallback;
    a.local_contact_axis=!contact_up.isApprox(up,1e-5);
    return true;
  };
  const auto extent=support_bounds[0]|support_bounds[1];
  auto occupied=cv::boundingRect(mask(extent));
  occupied+=extent.tl();
  // ROI keypoints propose rigid orientations only. Depth fitting and all
  // original independent validation still decide whether they describe a pair.
  std::vector<b130_stack::Ax> orientations;
  for(const auto& pose:det){
    if(!budget())break;
    std::vector<cv::Point3d> object;std::vector<cv::Point2d> pixels;
    const auto model=cuboidCorners(.35);
    for(int i=0;i<8;++i){
      const auto& k=pose.keypoints[i];
      if(!(k.confidence>=.5&&k.confidence<=1.)||!std::isfinite(k.x)||!std::isfinite(k.y)||
         k.x<0||k.y<0||k.x>=raw.cols||k.y>=raw.rows)continue;
      const auto p=model[i];object.emplace_back(p.x(),p.y(),p.z()-.175);pixels.emplace_back(k.x,k.y);
    }
    if(object.size()<4)continue;
    try{
      cv::Mat rv,tv,R;
      if(!cv::solvePnP(object,pixels,K,D,rv,tv,false,cv::SOLVEPNP_EPNP))continue;
      if(!cv::checkRange(rv)||!cv::checkRange(tv))continue;
      cv::solvePnPRefineLM(object,pixels,K,D,rv,tv,cv::TermCriteria(cv::TermCriteria::COUNT+cv::TermCriteria::EPS,4,1e-6));
      cv::Rodrigues(rv,R);
      Eigen::Matrix3d axes;for(int i=0;i<3;++i)for(int j=0;j<3;++j)axes(i,j)=R.at<double>(i,j);
      if(!axes.allFinite())continue;
      const auto frame=pairStackAxes(axes,up);
      if(b130_stack::dot(frame[2],{up.x(),up.y(),up.z()})<.90)continue;
      orientations.push_back(frame);
    }catch(const cv::Exception&){continue;}
  }
  a.pose_hypotheses=int(orientations.size());
  std::optional<b130_stack::Fit> measured_seed;
  if(current_recovery&&a.contact){
    // Both independent fits already passed their own holdout, corner and
    // contact checks. Verify their joint silhouette/free-space directly.
    b130_stack::Fit fit;
    fit.separate=true;
    fit.reason="CURRENT_MEASURED_PAIR";
    for(int i=0;i<2;++i){
      const auto& cube=*cubes[i];
      auto& axes=i?fit.upper_axes:fit.axes;
      axes=pairStackAxes(cube.axes,up);
      const auto& c=cube.center;
      fit.c[i]=b130_stack::local({c.x(),c.y(),c.z()},axes);
    }
    fit.valid=b130_stack::validAxes(fit.axes)&&b130_stack::validAxes(fit.upper_axes)&&
      b130_stack::finite(fit.c[0])&&b130_stack::finite(fit.c[1]);
    if(fit.valid)measured_seed=fit;
  }else if(current_recovery&&cubes[1]&&budget()){
    const auto& middle=*cubes[1];
    const auto axes=pairStackAxes(middle.axes,up);
    if(b130_stack::dot(axes[2],{up.x(),up.y(),up.z()})>=.90){
      const auto& c=middle.center;
      auto fit=b130_stack::fitBelowAnchor(lower_training,axes,{c.x(),c.y(),c.z()},budget);
      // Refine the lower yaw independently using training points only.
      // The middle's measured pose remains fixed in its original frame.
      for(double degrees:{-6.,6.,-12.,12.}){
        if(!budget())break;
        const double angle=degrees*.017453292519943295;
        const auto x_axis=b130_stack::add(b130_stack::mul(axes[0],std::cos(angle)),
          b130_stack::mul(axes[1],std::sin(angle)));
        const b130_stack::Ax lower_axes{x_axis,b130_stack::cross(axes[2],x_axis),axes[2]};
        auto candidate=b130_stack::fitBelowAnchor(lower_training,lower_axes,{c.x(),c.y(),c.z()},budget);
        if(candidate.valid&&(!fit.valid||candidate.cost<fit.cost)){
          candidate.separate=true;
          candidate.upper_axes=axes;
          candidate.c[1]=b130_stack::local({c.x(),c.y(),c.z()},axes);
          candidate.reason="CURRENT_ANCHORED_LOWER_YAW";
          fit=candidate;
        }
      }
      if(fit.valid)measured_seed=fit;
    }
  }
  const auto volume=b130StackPreview(train,whole,up,mask,hsv,double(hsv.cols)/raw.cols,
    double(hsv.rows)/raw.rows,K,D,occupied,layers(0).box.class_id,
    fit_depth,budget,3,&upper_layer_material,validate_layers,lower_mask,orientations,separate_yaw&&refit,
    measured_seed?&*measured_seed:nullptr);
  a.volume_trials=volume.trials;
  a.volume_reason=volume.reason;
  if(!budget())return "PAIR_BUDGET";
  if(volume.cells.size()!=2){
    if(rejected)return rejected;
    return missing_fit?"PAIR_JOINT_FIT":refit?"PAIR_CONTACT":"PAIR_VOLUME";
  }
  a.contact=true;
  a.contact_refit=refit;
  a.independent_fit_missing=missing_fit;
  if(verified){
    const auto& upper_cube=refit?volume.cells[1]:*cubes[1];
    VerifiedPair result{{layers(0).box,layers(1).box},upper_cube,{}};
    if(!refit&&!a.lower_measured_without_corners&&(!temporal_depth||training_depth_only)&&
       std::all_of(cubes.begin(),cubes.end(),[](const auto& cube){
         return cube&&cube->size_status==CadSizeStatus::MEASURED;
       })&&measurePreviewLayerContact(*cubes[0],*cubes[1],up).within_limits)
      result.measured_bases=std::array<LocalCube,2>{*cubes[0],*cubes[1]};
    *verified=std::move(result);
  }
  return "SHADOW_PAIR_SUPPORTED";
}
}
