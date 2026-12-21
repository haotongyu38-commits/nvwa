#pragma once
// Tower-top 0.20 m layer derived from the verified 0.35 m base layer.
//
// The head camera is nearly horizontal, so the rays to a 200 mm token's top
// face are nearly parallel to that face and its independent face fit is
// rejected as RAY_GRAZING / PLANE_GRAZING. The token nevertheless sits ON the
// 350 mm block, whose own layer may already be verified: its top plane gives
// the only stable reference. This derives the 0.20 cube from that base plane
// instead of demanding the second independent fit.
//
// The derived cube is INFERRED: it comes from another layer's measured plane
// plus this layer's own depth cloud, never from an independently fitted face
// of the 200 layer itself. It is therefore a candidate observation with
// explicit evidence, never a verified CAD cube, and every caller must keep the
// independent failure reason (RAY_GRAZING / PLANE_GRAZING / EDGE_LENGTH) next
// to it.
//
// Two triggers, one contract:
//   GRAZING   the layer's own fit failed with RAY_GRAZING / PLANE_GRAZING; the
//             geometry is edge-on but the cloud footprint is still a full
//             footprint, so the in-plane CAD edge test remains the acceptance.
//   EDGE_LENGTH the layer's own fit failed with EDGE_LENGTH: the quad's own
//             in-plane edges no longer equal the CAD edge because the surface
//             is seen foreshortened (a level camera sees the token's vertical
//             faces and almost nothing of its top). Recorded replay evidence
//             over 475 far-mask evaluations: far_mask_200=EDGE_LENGTH 40 times,
//             RAY_GRAZING 0 times, so this is the trigger that actually occurs.
//             Under foreshortening the *cloud footprint* is compressed along
//             the viewing direction, so an in-plane edge-length test is the
//             wrong instrument; the surviving constraint is the projected
//             silhouette, which is checked by an explicit forward model.
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/range_noise.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <limits>
#include <string>
#include <vector>
namespace nvwa {
// --- Which face of a cube is its TOP face --------------------------------
//
// A LocalCube carries three orthonormal axes and no stored "up": only an
// orientation. Two different producers fill them differently, and both are
// legitimate measurements:
//
//   NEAR (fitLocalCube on the block's own top face, e.g. the v3 stack path)
//     axes.col(2) is the measured TOP-face normal, so col(2) is up.
//   FAR  (fitLocalCube / previewFrontQuadCube on the block's FRONT face, the
//     b132 far-mask path)
//     axes.col(2) is the measured FRONT-face normal, i.e. the DEPTH axis into
//     the block, and the vertical axis is whichever in-face tangent is closest
//     to gravity: col(0) in one mask, col(1) in the next.
//
// Assuming col(2) is up is therefore only valid for the near producer. On the
// far path it makes the "top plane" the block's BACK face: frame_2081/0 has
// col(2) = (0.057,-0.027,0.998) and col(1) = (-0.003,0.997,0.074), so
// center + col(2)*0.175 lands at z = 2.660 while the measured front face is at
// z = 2.485 and the real top plane is 0.347 m above the optical axis. Every
// 0.20 layer then measures 0.33-0.39 m BELOW the assumed plane and the
// height window refuses it before the derivation is even attempted: recorded
// replay evidence over 475 far masks is top_from_base derived 0/475.
//
// The selection below is the same rule the rest of the pipeline already uses
// for an unoriented cube (localCubeBottomPose in physical_cad.hpp, the
// vertical-axis scan in preview_tower_model.hpp and preview_occluded_base.hpp,
// b131_pair_geometry.hpp): take the column with the largest |axis . gravity|
// and sign it to point up. It is made explicit here - the chosen column, its
// alignment and the runner-up are reported - so a caller can record and audit
// which face was called the top, and so an ambiguous or non-upright cube is
// refused rather than resolved to a wrong face.
struct BaseTopPlane {
  bool ok=false;
  // Index of the base cube column used as the vertical axis (0, 1 or 2), the
  // unit up vector (signed so up . world_up > 0), and the centre of the face
  // the token rests on: base.center + up * base.edge/2.
  int axis=-1;
  Eigen::Vector3d up=Eigen::Vector3d::Zero(),point=Eigen::Vector3d::Zero();
  // |axis . world_up| of the chosen column and of the best of the other two.
  // A large margin is what makes the choice unambiguous.
  double alignment=0.,runner_up=0.;
  // OK, BASE_EDGE, BASE_NOT_VERIFIED, NO_GRAVITY, BASE_UP_AMBIGUOUS or
  // BASE_NOT_UPRIGHT.
  const char* reason="NOT_ATTEMPTED";
};
// Existing repo constant: cos(15 deg), the same floor the stacked-preview
// geometry already demands of an "upright" tower block
// (preview_occluded_base.hpp, MIDDLE_NOT_UPRIGHT).
inline constexpr double baseUpMinAlignment=0.9659;
// Two columns this close to gravity means the cube's own orientation cannot
// say which face is the top one: 45 deg of roll cannot happen to a block
// resting on the ground, so it is a refusal, never a coin flip.
inline constexpr double baseUpMinMargin=0.20;
inline BaseTopPlane baseTopPlane(const LocalCube& base,
    const Eigen::Vector3d& world_up=Eigen::Vector3d(0.,-1.,0.)){
  BaseTopPlane out;
  const auto fail=[&](const char* why){out.reason=why;return out;};
  if(!std::isfinite(base.edge)||!(base.edge>0.))return fail("BASE_EDGE");
  if(!base.center.allFinite()||!base.axes.allFinite())return fail("BASE_NOT_VERIFIED");
  // Same orthonormality gate the derivation itself applies to its base.
  if((base.axes.transpose()*base.axes-Eigen::Matrix3d::Identity()).norm()>.001||
     std::abs(base.axes.determinant()-1.)>.001)return fail("BASE_NOT_VERIFIED");
  if(!world_up.allFinite()||!(world_up.norm()>1e-9))return fail("NO_GRAVITY");
  const Eigen::Vector3d w=world_up.normalized();
  double best=-1.,second=-1.;
  int k=-1;
  for(int j=0;j<3;++j){
    const double d=std::abs(base.axes.col(j).normalized().dot(w));
    if(d>best){second=best;best=d;k=j;}
    else if(d>second)second=d;
  }
  out.axis=k;out.alignment=best;out.runner_up=std::max(0.,second);
  if(best-second<baseUpMinMargin)return fail("BASE_UP_AMBIGUOUS");
  if(best<baseUpMinAlignment)return fail("BASE_NOT_UPRIGHT");
  Eigen::Vector3d up=base.axes.col(k).normalized();
  if(up.dot(w)<0.)up=-up;
  out.up=up;
  out.point=base.center+up*(base.edge*.5);
  out.ok=true;out.reason="OK";
  return out;
}
struct TopFromBasePlane {
  bool available=false;
  LocalCube cube;                       // edge .20, inferred = derived, not fitted
  // TOP_FROM_BASE_PLANE (grazing trigger) or TOP_FROM_BASE_PLANE_EDGE_LENGTH
  // (foreshortened trigger). Otherwise the refusal, kept for the record.
  std::string reason="NOT_ATTEMPTED";
  // Which independent failure made the layer eligible: GRAZING or EDGE_LENGTH.
  std::string trigger="--";
  // Measured height of the layer's own cloud above the base top plane.
  double height_m=0.,edge_a_m=0.,edge_b_m=0.;
  // Measured footprint extent in the base's own in-plane frame, in metres, and
  // how far it reaches past the base's top face (0 when it sits inside). The
  // OFF_BASE gate is a statement about exactly these numbers, so they are
  // recorded for an accepted AND a refused derivation alike.
  double a_min_m=0.,a_max_m=0.,b_min_m=0.,b_max_m=0.,footprint_overhang_m=0.;
  // Measured footprint edge over the base edge, against the 0.20/0.35 CAD ratio.
  double ratio=0.,tolerance_m=0.,high_tolerance_m=0.;
  // Smallest |up . ray| over the layer's four silhouette corner rays. Reported
  // and used only to scale the boundary rim; it is the reason of the refusal.
  double grazing=1.,coverage=0.,support=0.,band_m=0.;
  size_t points=0,in_slab=0;
  // Forward model (EDGE_LENGTH trigger): the largest distance, in pixels, from
  // either silhouette's vertices to the other silhouette's boundary, and the
  // acceptance window it was compared against. silhouette_px is reported for
  // the traversed hypothesis even when it is refused.
  double silhouette_px=0.,silhouette_tolerance_px=0.;
  // Which lateral centre the hypothesis used: MEASURED / BASE / ALIGNED.
  std::string hypothesis="--";
  double hypothesis_a_m=0.,hypothesis_b_m=0.;
  // Which column of the base cube became the vertical axis, and the gravity
  // alignment that decided it (see baseTopPlane). `up` is that unit axis,
  // signed to point up; u and v are the other two columns, so the derived
  // 0.20 cube keeps the base's own axes and its col(2) - the base's fitted
  // face normal, the DEPTH axis on the far path - untouched.
  int up_axis=-1;
  Eigen::Vector3d up=Eigen::Vector3d::Zero();
  double up_alignment=0.,up_runner_up=0.;
  // --- Visibility-aware attempt (topFromBaseVisibleShell) ------------------
  // The visible shell of the CAD 0.20 token: the part of its surface the camera
  // can actually see, i.e. facing the camera and not hidden behind the verified
  // base cube. All of these are zero / NOT_ATTEMPTED when the visibility model
  // was not reached, and a refused attempt keeps its measured numbers so the
  // verdict can be audited in metres and pixels.
  std::string visible_reason="NOT_ATTEMPTED";
  // Which lateral-centre candidate the visible shell was built for.
  std::string visible_hypothesis="--";
  double visible_a_m=0.,visible_b_m=0.;
  // Visibility of the hypothesis for this camera: the fraction of the token's
  // projected silhouette that is not hidden behind the base cube, and the
  // fraction of the expected visible silhouette the observed mask covers.
  double visible_fraction=0.,visible_covered_fraction=0.;
  // Fraction of the depth cloud that lies within the noise band of the VISIBLE
  // shell, and the two counts behind it. 0.78 is the floor.
  double visible_shell_coverage=0.;
  size_t visible_points=0,visible_on_shell=0;
  // Observed-mask silhouette against the expected visible silhouette: IoU, the
  // boundary residual of the observed mask's own contour, the acceptance window
  // and the two pixel areas. The window is the lateral tolerance at the layer's
  // own distance, exactly as on the in-plane path.
  double visible_silhouette_iou=0.,visible_residual_px=0.,visible_tolerance_px=0.;
  double visible_expected_px=0.,visible_observed_px=0.;
  // The occlusion line: the height above the base top plane at which the base's
  // own top edge starts hiding the token (0 = nothing of the token is hidden at
  // the bottom), and the height range of the visible strip itself.
  double visible_occlusion_height_m=0.,visible_strip_bottom_m=0.,visible_strip_top_m=0.;
  // Extents of the VISIBLE shell in the base's in-plane frame, in metres.
  double visible_width_m=0.,visible_depth_m=0.;
  // Fraction of the observed mask that could equally be a pixel of the base's
  // own silhouette: 1 means the mask is entirely explainable by the base.
  double visible_mask_on_base=0.;
  // One line per lateral-centre candidate tried, in the order tried, with the
  // verdict each one reached: the audit trail for a refused derivation.
  std::string visible_trace="--";
};
// Distance from a pixel to the boundary of a convex pixel polygon.
inline double topFromBasePlaneBoundaryDistance(const cv::Point2d& p,
    const std::vector<cv::Point2f>& poly){
  if(poly.size()<3)return std::numeric_limits<double>::max();
  double best=std::numeric_limits<double>::max();
  for(size_t i=0;i<poly.size();++i){
    const cv::Point2d s(poly[i].x,poly[i].y);
    const cv::Point2d e(poly[(i+1)%poly.size()].x,poly[(i+1)%poly.size()].y);
    const cv::Point2d d=e-s,q=p-s;
    const double length2=d.dot(d);
    const double t=length2>1e-12?std::clamp(q.dot(d)/length2,0.,1.):0.;
    best=std::min(best,cv::norm(q-d*t));
  }
  return best;
}
// Symmetric silhouette residual in pixels: the largest distance of either
// silhouette's vertices to the other silhouette's boundary. Both directions are
// required, so a hypothesis that is too small, too large, shifted, or
// foreshortened by the wrong amount all count against it.
inline double topFromBasePlaneSilhouetteResidual(
    const std::vector<cv::Point2d>& observed,
    const std::vector<cv::Point2f>& predicted){
  if(observed.size()<3||predicted.size()<3)return std::numeric_limits<double>::max();
  std::vector<cv::Point2f> observed_f;
  observed_f.reserve(observed.size());
  for(const auto& p:observed){
    if(!std::isfinite(p.x)||!std::isfinite(p.y))return std::numeric_limits<double>::max();
    observed_f.emplace_back(float(p.x),float(p.y));
  }
  double worst=0.;
  for(const auto& p:observed)
    worst=std::max(worst,topFromBasePlaneBoundaryDistance(p,predicted));
  for(const auto& p:predicted)
    worst=std::max(worst,topFromBasePlaneBoundaryDistance(cv::Point2d(p.x,p.y),observed_f));
  return worst;
}
// `base` must be a VERIFIED 0.35 cube. `failed_edge` is the CAD edge of the
// layer that failed, `top_failure` its own independent failure reason. Only a
// grazing failure or a foreshortened (EDGE_LENGTH) failure of the 0.20 layer is
// eligible; every other refusal keeps the previous behaviour and returns
// NOT_ATTEMPTED.
inline TopFromBasePlane topFromBasePlane(const LocalCube& base,double failed_edge,
    const char* top_failure,const std::vector<Eigen::Vector3d>& cloud,
    const std::vector<cv::Point2d>& quad,const cv::Mat& K,const cv::Mat& D,
    double band_m){
  TopFromBasePlane out;
  const auto fail=[&](const char* why){out.reason=why;return out;};
  // Only the 0.20 layer, and only when its own fit failed for grazing or for a
  // foreshortened quad. Every other reason (OK, ORTHO, support, coverage,
  // CAD_FIT, ...) keeps the previous refusal.
  if(!(std::abs(failed_edge-.20)<=.001))return fail("NOT_TOP200");
  const std::string failure=top_failure?top_failure:"";
  const bool grazing_failure=failure=="RAY_GRAZING"||failure=="PLANE_GRAZING";
  const bool foreshortened_failure=failure=="EDGE_LENGTH";
  if(!grazing_failure&&!foreshortened_failure)return fail("NOT_GRAZING_FAILURE");
  out.trigger=grazing_failure?"GRAZING":"EDGE_LENGTH";
  // The reference must be a verified 0.35 base cube of the same object. A
  // derived, unverified or differently sized base is refused outright.
  if(!(std::abs(base.edge-.35)<=.001))return fail("BASE_EDGE");
  if(base.inferred)return fail("BASE_NOT_VERIFIED");
  if(!base.center.allFinite()||!base.axes.allFinite())return fail("BASE_NOT_VERIFIED");
  if((base.axes.transpose()*base.axes-Eigen::Matrix3d::Identity()).norm()>.001)
    return fail("BASE_NOT_VERIFIED");
  // .78 is the CAD surface coverage the shared fitter already demands.
  if(!(base.coverage>=.78))return fail("BASE_NOT_VERIFIED");
  if(cloud.size()<80||cloud.size()>1600)return fail("POINT_COUNT");
  out.points=cloud.size();
  if(!(band_m>0.))band_m=rangeSupportWidth(rangeDepthBand(medianDepth(cloud)),.010);
  if(!(band_m>0.))return fail("BAND");
  out.band_m=band_m;
  const double fx=K.empty()||K.type()!=CV_64F?635.:K.at<double>(0,0);
  // Which face of the base cube is its TOP face is decided by gravity, not by
  // a column index: the far path measures the block's FRONT face, so col(2)
  // there is the depth axis and the vertical axis is one of the two in-face
  // tangents. See baseTopPlane above.
  const auto top_plane=baseTopPlane(base);
  out.up_axis=top_plane.axis;
  out.up=top_plane.up;
  out.up_alignment=top_plane.alignment;
  out.up_runner_up=top_plane.runner_up;
  if(!top_plane.ok)return fail(top_plane.reason);
  const Eigen::Vector3d up=top_plane.up;
  // The two in-plane axes name the same two things the near path already
  // measures: u is the face's left-right (horizontal) edge and v its depth
  // direction. For a NEAR base (up = col(2)) that is exactly col(0),col(1) as
  // before. For a FAR base the up axis is an in-face tangent, so the in-plane
  // pair is the other tangent (u) and the base's fitted-face normal, which is
  // its depth axis col(2) (v). The table is explicit because the far producer
  // can put the vertical tangent in either column.
  const int u_axis=top_plane.axis==2?0:(top_plane.axis==0?1:0);
  const int v_axis=top_plane.axis==2?1:2;
  const Eigen::Vector3d u=base.axes.col(u_axis).normalized();
  const Eigen::Vector3d v=base.axes.col(v_axis).normalized();
  // The base cube's own top face: this is the plane the token rests on.
  const Eigen::Vector3d plane=top_plane.point;
  // How edge-on that plane is to the layer's own silhouette rays. This is the
  // geometry that killed the independent fit, so it is measured and kept.
  double grazing=1.;
  const bool usable_intrinsics=!K.empty()&&K.type()==CV_64F&&K.at<double>(0,0)>0.;
  if(usable_intrinsics&&quad.size()>=3){
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(quad,rays,K,D);
    for(const auto& r:rays){
      const Eigen::Vector3d d(r.x,r.y,1.);
      if(!d.allFinite())continue;
      grazing=std::min(grazing,std::abs(up.dot(d.normalized())));
    }
  }
  out.grazing=grazing;
  // A 200 mm token is a slab [0, 0.20] above that plane: nothing of it may be
  // below the plane (inside the block) or above the CAD height. The band is
  // the shared range-aware depth noise, floored at the historical 10 mm.
  const double slab=rangeSupportWidth(band_m,.010);
  std::vector<double> heights;heights.reserve(cloud.size());
  double amin=1e9,amax=-1e9,bmin=1e9,bmax=-1e9;
  size_t in_slab=0;
  for(const auto& p:cloud){
    if(!p.allFinite())return fail("NONFINITE");
    const double h=up.dot(p-plane);
    heights.push_back(h);
    if(h< -slab||h>failed_edge+slab)continue;
    ++in_slab;
    const double a=u.dot(p-plane),b=v.dot(p-plane);
    amin=std::min(amin,a);amax=std::max(amax,a);bmin=std::min(bmin,b);bmax=std::max(bmax,b);
  }
  out.in_slab=in_slab;
  out.support=double(in_slab)/double(cloud.size());
  if(in_slab<80)return fail("SLAB_SUPPORT_LOW");
  if(out.support<.85)return fail("SLAB_COVERAGE");
  // Measured footprint extents in the base's own yaw frame, and the measured
  // height of the layer's surface above the base plane.
  const double edge_a=amax-amin,edge_b=bmax-bmin;
  std::nth_element(heights.begin(),heights.begin()+heights.size()/2,heights.end());
  out.height_m=heights[heights.size()/2];
  out.edge_a_m=edge_a;out.edge_b_m=edge_b;
  out.ratio=std::min(edge_a,edge_b)/base.edge;
  // CAD validation. The tolerance is the shared range noise model plus the
  // boundary rim, scaled by how edge-on the plane is observed: one pixel of
  // silhouette error maps to a lateral error divided by the grazing sine. It
  // is capped at 3 rims so that at 3-4 m the accepted window stays below
  // 350 - 25 = 325 mm and the two CAD edges cannot be confused.
  const double rim=rangeBoundaryRim(band_m,fx);
  const double scale=std::clamp(1./std::max(grazing,.35),1.,3.);
  out.tolerance_m=rangeSizeTolerance(band_m,.025,fx)+rim*scale;
  // A mask silhouette is biased large, never small, so only the over-measure
  // side carries the extra rim above.
  out.high_tolerance_m=out.tolerance_m+rim*scale;
  // Support: the footprint must lie on the base's top face, not beside it. This
  // gate is kept for both triggers: foreshortening only ever shrinks the
  // measured footprint, so it stays a conservative bound.
  const double half=base.edge*.5;
  out.a_min_m=amin;out.a_max_m=amax;out.b_min_m=bmin;out.b_max_m=bmax;
  out.footprint_overhang_m=std::max(std::max(-half-amin,amax-half),
    std::max(-half-bmin,bmax-half));
  const bool off_base=amin< -half-out.tolerance_m||amax>half+out.tolerance_m||
    bmin< -half-out.tolerance_m||bmax>half+out.tolerance_m;
  double ac=.5*(amin+amax),bc=.5*(bmin+bmax);
  if(grazing_failure){
    // Grazing trigger: unchanged in-plane acceptance.
    if(edge_a<failed_edge-out.tolerance_m||edge_a>failed_edge+out.high_tolerance_m||
       edge_b<failed_edge-out.tolerance_m||edge_b>failed_edge+out.high_tolerance_m)
      return fail("EDGE_LENGTH");
    // The measured footprint over the base edge must reproduce the CAD ratio
    // 0.20/0.35 = 0.5714 within the same scaled window, not merely be "small".
    const double ratio_lo=(failed_edge-out.tolerance_m)/base.edge;
    const double ratio_hi=(failed_edge+out.high_tolerance_m)/base.edge;
    if(out.ratio<ratio_lo||out.ratio>ratio_hi)return fail("CAD_RATIO");
    if(off_base)return fail("OFF_BASE");
    if(out.height_m< -slab||out.height_m>failed_edge+slab)return fail("HEIGHT");
  }else{
    // Foreshortened trigger. The in-plane edge length is no longer a
    // measurement of the CAD edge, so only the over-measure direction is a
    // physical impossibility (a footprint wider than the CAD token plus the
    // mask rim cannot be that token) and the projected-silhouette forward
    // model below decides the rest.
    if(edge_a>failed_edge+out.high_tolerance_m||edge_b>failed_edge+out.high_tolerance_m)
      return fail("FOOTPRINT_TOO_LARGE");
    if(off_base)return fail("OFF_BASE");
    if(out.height_m< -slab||out.height_m>failed_edge+slab)return fail("HEIGHT");
    // Forward model. Under foreshortening the layer's own in-plane edge length
    // is not a measurement of the CAD edge, so the constraint that survives is
    // the *projected silhouette*: the CAD 0.20 cube resting on the verified base
    // top plane must project onto the observed mask quad. Both silhouettes are
    // compared in pixels through the same K/D as the mask, and the window is the
    // lateral tolerance already derived above, converted to pixels at the
    // layer's own measured distance:
    //     residual_px <= tolerance_m * fx / z
    // A lateral error e at range z displaces a pixel by at most fx*e/z, so this
    // window is the same physical acceptance as the in-plane size window (no
    // new constant) and stays below half the 200-to-350 pixel gap, so a 350 mm
    // mask silhouette still cannot be read as a 200 mm token.
    const double z_layer=medianDepth(cloud);
    if(!usable_intrinsics||quad.size()!=4||!std::isfinite(z_layer)||!(z_layer>.1))
      return fail("QUAD");
    out.silhouette_tolerance_px=out.tolerance_m*fx/z_layer;
    const double half_cad=failed_edge*.5;
    // Convex hull of the projected 8 corners of the hypothesis cube.
    const auto project=[&](double a,double b,std::vector<cv::Point2f>& hull)->bool{
      std::vector<cv::Point3d> xyz;
      xyz.reserve(8);
      for(int sx=-1;sx<=1;sx+=2)for(int sy=-1;sy<=1;sy+=2)for(int sz=0;sz<=1;++sz){
        const Eigen::Vector3d c=plane+u*(a+half_cad*sx)+v*(b+half_cad*sy)+up*(failed_edge*sz);
        xyz.emplace_back(c.x(),c.y(),c.z());
      }
      std::vector<cv::Point2d> pixels;
      cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,pixels);
      std::vector<cv::Point2f> image;
      image.reserve(pixels.size());
      for(const auto& p:pixels){
        if(!std::isfinite(p.x)||!std::isfinite(p.y))return false;
        image.emplace_back(float(p.x),float(p.y));
      }
      cv::convexHull(image,hull);
      return hull.size()>=3;
    };
    // Lateral centre candidates for the hypothesis, all in the base's own yaw
    // frame: the measured footprint centre, the base's own centre (a token
    // centred on the block), and the centre that puts the projected silhouette
    // centroid on the observed quad centroid. The last is a bounded Newton step
    // (at most 3) on the projection's own Jacobian, and cannot slide the
    // hypothesis off the base: every candidate is still required to lie inside
    // the base top face within the same tolerance.
    struct Candidate{const char* name;double a,b;};
    std::vector<Candidate> candidates{{"MEASURED",ac,bc},{"BASE",0.,0.}};
    {
      cv::Point2d target(0.,0.);
      for(const auto& p:quad)target+=p;
      target*=.25;
      const auto centrePx=[&](double a,double b,cv::Point2d& out_px){
        const Eigen::Vector3d c=plane+u*a+v*b+up*half_cad;
        std::vector<cv::Point3d> one{{c.x(),c.y(),c.z()}};
        std::vector<cv::Point2d> pixels;
        cv::projectPoints(one,cv::Vec3d(),cv::Vec3d(),K,D,pixels);
        if(!std::isfinite(pixels[0].x)||!std::isfinite(pixels[0].y))return false;
        out_px=cv::Point2d(pixels[0].x,pixels[0].y);
        return true;
      };
      double a=ac,b=bc;
      for(int iteration=0;iteration<3;++iteration){
        std::vector<cv::Point2f> hull;
        if(!project(a,b,hull))break;
        cv::Point2d centroid(0.,0.);
        for(const auto& p:hull)centroid+=cv::Point2d(p.x,p.y);
        centroid*=(1./double(hull.size()));
        const cv::Point2d error=target-centroid;
        cv::Point2d p0,pa,pb;
        if(!centrePx(a,b,p0)||!centrePx(a+half_cad,b,pa)||!centrePx(a,b+half_cad,pb))break;
        // Finite differences over one CAD half edge, the cube's own scale.
        const double j00=(pa.x-p0.x)/half_cad,j10=(pa.y-p0.y)/half_cad;
        const double j01=(pb.x-p0.x)/half_cad,j11=(pb.y-p0.y)/half_cad;
        const double det=j00*j11-j01*j10;
        if(!std::isfinite(det)||std::abs(det)<1e-9)break;
        const double da=(error.x*j11-error.y*j01)/det;
        const double db=(-error.x*j10+error.y*j00)/det;
        if(!std::isfinite(da)||!std::isfinite(db))break;
        a+=da;b+=db;
        if(std::abs(da)<1e-4&&std::abs(db)<1e-4)break;
      }
      candidates.push_back({"ALIGNED",a,b});
    }
    double best=std::numeric_limits<double>::max();
    const Candidate* chosen=nullptr;
    for(const auto& candidate:candidates){
      if(std::abs(candidate.a)>half+out.tolerance_m||std::abs(candidate.b)>half+out.tolerance_m)
        continue;
      std::vector<cv::Point2f> hull;
      if(!project(candidate.a,candidate.b,hull))continue;
      const double residual=topFromBasePlaneSilhouetteResidual(quad,hull);
      if(residual<best){best=residual;chosen=&candidate;}
    }
    if(!chosen)return fail("HYPOTHESIS_OFF_BASE");
    out.silhouette_px=best;
    out.hypothesis=chosen->name;
    out.hypothesis_a_m=chosen->a;out.hypothesis_b_m=chosen->b;
    if(!std::isfinite(best)||best>out.silhouette_tolerance_px)
      return fail("SILHOUETTE_RESIDUAL");
    ac=chosen->a;bc=chosen->b;
  }
  LocalCube cube=base;                  // same yaw and up axis as the base
  cube.edge=failed_edge;
  cube.center=plane+u*ac+v*bc+up*(failed_edge*.5);
  cube.inferred=true;                   // derived, never an independently fitted cube
  cube.size_status=CadSizeStatus::NOT_MEASURED;
  size_t good=0;const double h=failed_edge*.5;
  for(const auto& p:cloud){
    const Eigen::Vector3d d=(cube.axes.transpose()*(p-cube.center)).cwiseAbs();
    if(d.maxCoeff()<=h+slab&&std::abs(d.maxCoeff()-h)<=slab)++good;
  }
  cube.coverage=double(good)/double(cloud.size());
  out.coverage=cube.coverage;
  if(out.coverage<.78)return fail("CAD_COVERAGE");
  out.cube=cube;out.available=true;
  out.reason=grazing_failure?"TOP_FROM_BASE_PLANE":"TOP_FROM_BASE_PLANE_EDGE_LENGTH";
  return out;
}
// ============================================================================
// Visibility-aware top-token verification
// ============================================================================
//
// The in-plane derivation above compares the layer's cloud with the shell of a
// WHOLE CAD 0.20 cube. Over the 475 recorded far masks that is refused 12 times
// without a single acceptance (top_from_base derived 0/475), and the five
// masks that DO have a same-frame verified 0.35 base and DO sit in the layer's
// height window measure 0.21-0.25 m across, 0.096-0.154 m tall and 0.06-0.10 m
// above the base's top plane: they are not a whole cube's shell, so
// top_coverage is 0.000-0.007 and CAD_COVERAGE refuses them by construction.
//
// This second attempt compares the layer against what the camera can actually
// SEE of that CAD token instead: the VISIBLE SHELL.
//
// Frame. The three columns of base.axes, ordered (u, v, up) by the caller, are
// an orthonormal basis, and in it the verified base cube and the CAD 0.20 token
// resting on its top face are both AXIS-ALIGNED boxes - the derived cube keeps
// the base's own axes and yaw. With h = base.edge/2 and e = 0.20 the base is
// [-h,h]^3 around the base cube's centre and the token is [-e/2,e/2]^3 around
// (a, b, h + e/2) for a lateral centre (a, b), both centred on the same origin.
// That makes the occlusion test an exact slab test on two nested boxes rather
// than a sampled one.
//
// Visible shell. A surface point p of the token with the outward face normal n
// is visible iff
//   (V1) n . (C - p) > 0        it faces the camera. A convex body's visible
//                               surface is exactly its front-facing half, so
//                               the token's own back faces need no other test;
//   (V2) the open segment C -> p misses the base box, i.e. the ray/box entry
//                               parameter along that segment is not below 1.
//                               The verified base is the only occluder, and it
//                               is tested exactly, not by its silhouette'.
//
// Expected visible silhouette. Rasterised: for every pixel p of the window the
// ray is undistorted through the same K/D as the mask and tested against both
// boxes; the pixel is an expected VISIBLE token pixel iff the token is hit and
// either the base is not hit or the token is hit first. The expected FULL
// silhouette is the same raster without the occlusion term, so
//     visible_fraction = |visible silhouette| / |full silhouette|
// is the visibility of the hypothesis for this camera, and
//     covered_fraction = |observed mask and visible| / |visible silhouette|
// is how much of that visible shell the segmentation actually observed.
//
// Gates (every tolerance is the one the in-plane derivation already derives):
//   VISIBLE_SHELL_COVERAGE      the fraction of the cloud within `slab` of the
//                               VISIBLE shell must reach .78, the same CAD
//                               surface coverage the shared fitter demands;
//   VISIBLE_SILHOUETTE_OVERREACH the observed mask's contour must not leave the
//                               expected visible silhouette by more than the
//                               pixel window tolerance_m*fx/z, the same physical
//                               acceptance the in-plane forward model uses;
//   VISIBLE_STRIP_WIDTH         the cloud's horizontal extent must be the CAD
//                               0.20 edge inside the derived size window, so a
//                               350 block or a sliver is never a token;
//   VISIBLE_STRIP_DEPTH         the cloud's depth extent must not exceed the
//                               visible shell's own depth extent plus the
//                               over-measure window;
//   VISIBLE_STRIP_HEIGHT        the cloud's heights must lie in the visible
//                               strip (the occlusion line up to the CAD top)
//                               plus one slab, so a blob taller than the
//                               visible strip of the token is refused;
//   OCCLUDED_STRIP_AMBIGUOUS    the observed mask must not be explainable by
//                               the base's own projected silhouette: a mask
//                               inside it (within the 2 px boundary rim) could
//                               be the base's own face and is refused;
//   OCCLUDED_STRIP_EMPTY        fewer than the mask extractor's own 400 px of
//                               expected visible silhouette means the camera
//                               cannot see the token at all.
// The result stays an INFERRED candidate: inferred=true,
// size_status=NOT_MEASURED, never promoted to a verified cube.

// The CAD surface coverage floor the shared fitter already demands
// (fitLocalCube / previewFrontQuadCube use .78): the fraction of a layer's cloud
// that must lie on the accepted shell. Used unchanged on the visible shell.
inline constexpr double topFromBaseShellCoverageFloor=.78;
// How much of the expected visible silhouette the observed mask must cover
// before the depth cloud is allowed to speak for it. The recorded far class-2
// masks of a real 0.20 token cover 0.44-0.62 of it: the segmentation returns the
// token's lower half while the depth image still shows its upper half (see
// docs/b132_far_token_visibility.md). A floor of 0.35 sits below every recorded
// real token and refuses a sliver that only grazes the shell.
inline constexpr double topFromBaseStripCoveredFloor=.35;

// First intersection parameter of the ray origin + t*dir (t >= 0) with the
// axis-aligned box of half extent `half` around `centre`, both expressed in the
// base cube's own frame. +inf when the ray misses the box.
inline double topFromBaseRayBox(const Eigen::Vector3d& origin,
    const Eigen::Vector3d& dir,const Eigen::Vector3d& centre,double half){
  const double inf=std::numeric_limits<double>::infinity();
  if(!origin.allFinite()||!dir.allFinite()||!centre.allFinite()||!(half>0.))return inf;
  double lo=-inf,hi=inf;
  for(int k=0;k<3;++k){
    const double od=dir(static_cast<Eigen::Index>(k));
    const double oc=origin(static_cast<Eigen::Index>(k))-centre(static_cast<Eigen::Index>(k));
    if(std::abs(od)<1e-15){
      if(std::abs(oc)>half)return inf;      // parallel and outside the slab
      continue;
    }
    double enter=(-half-oc)/od,leave=(half-oc)/od;
    if(enter>leave)std::swap(enter,leave);
    lo=std::max(lo,enter);hi=std::min(hi,leave);
    if(lo>hi)return inf;
  }
  if(hi<0.)return inf;                      // the box is behind the origin
  return lo>0.?lo:0.;
}
// The two nested boxes of the visibility model, in the base cube's own frame.
struct TopFromBaseVisibilityFrame {
  Eigen::Matrix3d axes=Eigen::Matrix3d::Identity();   // columns: base axes
  Eigen::Vector3d camera=Eigen::Vector3d::Zero();     // the optical centre
  int u_axis=0,v_axis=1,up_axis=2;
  // baseTopPlane signs `up` to point up but leaves the base's own column as it
  // measured it, so the local coordinate along that column runs DOWN when the
  // two disagree. Every local coordinate below is a base column, so the sign is
  // carried explicitly: without it the token hypothesis is placed on the wrong
  // side of the base's top plane (measured: OCCLUDED_STRIP_EMPTY everywhere).
  double up_sign=1.;
  double base_half=0.,token_half=0.;
  Eigen::Vector3d tokenCentre(double a,double b) const{
    Eigen::Vector3d c=Eigen::Vector3d::Zero();
    c(static_cast<Eigen::Index>(u_axis))=a;
    c(static_cast<Eigen::Index>(v_axis))=b;
    c(static_cast<Eigen::Index>(up_axis))=up_sign*(base_half+token_half);
    return c;
  }
};
// One lateral-centre hypothesis, evaluated against the visible shell.
struct TopFromBaseVisibleEval {
  bool usable=false,accepted=false;
  std::string reason="--",name;
  double a=0.,b=0.;
  double coverage=0.,covered_fraction=0.,visible_fraction=0.;
  double iou=0.,residual_px=0.,tolerance_px=0.;
  double strip_bottom=0.,strip_top=0.,width=0.,depth=0.,mask_on_base=0.;
  double expected_px=0.,observed_px=0.;
  double edge_a=0.,edge_b=0.,h_min=0.,h_max=0.;
  size_t points=0,on_shell=0;
};
// Visibility-aware derivation of the CAD 0.20 token resting on a verified 0.35
// base's top face. `mask` is the segmentation mask of the layer in the SAME
// cropped coordinates as `quad` and `K`. The returned TopFromBasePlane carries
// the visible_* evidence whether the derivation is accepted or refused; a
// refusal never sets `available`.
inline TopFromBasePlane topFromBaseVisibleShell(const LocalCube& base,
    double failed_edge,const std::vector<Eigen::Vector3d>& cloud,
    const std::vector<cv::Point2d>& quad,const cv::Mat& mask,const cv::Mat& K,
    const cv::Mat& D,double band_m){
  TopFromBasePlane out;
  out.visible_reason="NOT_ATTEMPTED";
  const auto fail=[&](const char* why){out.visible_reason=why;return out;};
  // --- the same preconditions as the in-plane derivation -------------------
  if(!(std::abs(failed_edge-.20)<=.001))return fail("NOT_TOP200");
  if(!(std::abs(base.edge-.35)<=.001))return fail("BASE_EDGE");
  if(base.inferred)return fail("BASE_NOT_VERIFIED");
  if(!base.center.allFinite()||!base.axes.allFinite())return fail("BASE_NOT_VERIFIED");
  if((base.axes.transpose()*base.axes-Eigen::Matrix3d::Identity()).norm()>.001)
    return fail("BASE_NOT_VERIFIED");
  if(!(base.coverage>=topFromBaseShellCoverageFloor))return fail("BASE_NOT_VERIFIED");
  if(cloud.size()<80||cloud.size()>1600)return fail("POINT_COUNT");
  out.points=cloud.size();
  if(!(band_m>0.))band_m=rangeSupportWidth(rangeDepthBand(medianDepth(cloud)),.010);
  if(!(band_m>0.))return fail("BAND");
  out.band_m=band_m;
  const bool usable_intrinsics=!K.empty()&&K.type()==CV_64F&&K.at<double>(0,0)>0.;
  if(!usable_intrinsics||quad.size()!=4)return fail("QUAD");
  if(mask.empty()||mask.type()!=CV_8UC1||mask.rows<3||mask.cols<3)return fail("MASK");
  const double fx=K.at<double>(0,0);
  const auto top_plane=baseTopPlane(base);
  out.up_axis=top_plane.axis;
  out.up=top_plane.up;
  out.up_alignment=top_plane.alignment;out.up_runner_up=top_plane.runner_up;
  if(!top_plane.ok)return fail(top_plane.reason);
  const Eigen::Vector3d up=top_plane.up;
  const int u_axis=top_plane.axis==2?0:(top_plane.axis==0?1:0);
  const int v_axis=top_plane.axis==2?1:2;
  const Eigen::Vector3d u=base.axes.col(u_axis).normalized();
  const Eigen::Vector3d v=base.axes.col(v_axis).normalized();
  const Eigen::Vector3d plane=top_plane.point;
  // The grazing angle of the layer's own silhouette rays, scaled exactly as the
  // in-plane path scales it: it is the term that widens the lateral tolerance of
  // an edge-on plane, and therefore the pixel window below.
  double grazing=1.;
  {
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(quad,rays,K,D);
    for(const auto& r:rays){
      const Eigen::Vector3d d(r.x,r.y,1.);
      if(!d.allFinite())continue;
      grazing=std::min(grazing,std::abs(up.dot(d.normalized())));
    }
  }
  out.grazing=grazing;
  const double rim=rangeBoundaryRim(band_m,fx);
  const double scale=std::clamp(1./std::max(grazing,.35),1.,3.);
  out.tolerance_m=rangeSizeTolerance(band_m,.025,fx)+rim*scale;
  out.high_tolerance_m=out.tolerance_m+rim*scale;
  const double slab=rangeSupportWidth(band_m,.010);
  // --- the slab and the measured footprint, unchanged -----------------------
  const double edge_e=failed_edge;
  std::vector<double> heights;heights.reserve(cloud.size());
  double amin=1e9,amax=-1e9,bmin=1e9,bmax=-1e9;
  size_t in_slab=0;
  for(const auto& p:cloud){
    if(!p.allFinite())return fail("NONFINITE");
    const double h=up.dot(p-plane);
    heights.push_back(h);
    if(h< -slab||h>edge_e+slab)continue;
    ++in_slab;
    const double a=u.dot(p-plane),b=v.dot(p-plane);
    amin=std::min(amin,a);amax=std::max(amax,a);bmin=std::min(bmin,b);bmax=std::max(bmax,b);
  }
  out.in_slab=in_slab;
  out.support=double(in_slab)/double(cloud.size());
  if(in_slab<80)return fail("SLAB_SUPPORT_LOW");
  if(out.support<.85)return fail("SLAB_COVERAGE");
  const double edge_a=amax-amin,edge_b=bmax-bmin;
  std::nth_element(heights.begin(),heights.begin()+heights.size()/2,heights.end());
  out.height_m=heights[heights.size()/2];
  out.edge_a_m=edge_a;out.edge_b_m=edge_b;
  out.ratio=std::min(edge_a,edge_b)/base.edge;
  out.a_min_m=amin;out.a_max_m=amax;out.b_min_m=bmin;out.b_max_m=bmax;
  const double half_base=base.edge*.5;
  out.footprint_overhang_m=std::max(std::max(-half_base-amin,amax-half_base),
    std::max(-half_base-bmin,bmax-half_base));
  // --- the visibility frame -------------------------------------------------
  TopFromBaseVisibilityFrame frame;
  frame.axes=base.axes;
  frame.camera=-base.axes.transpose()*base.center;      // the optical centre
  frame.u_axis=u_axis;frame.v_axis=v_axis;frame.up_axis=top_plane.axis;
  frame.base_half=half_base;frame.token_half=edge_e*.5;
  frame.up_sign=up.dot(base.axes.col(top_plane.axis))<0.?-1.:1.;
  // Window: the observed mask's own bounding box union the token's projected
  // bounding box, so no part of the expectation can fall outside it.
  cv::Rect observed_box=cv::boundingRect(mask);
  if(observed_box.width<1||observed_box.height<1)return fail("MASK_EMPTY");
  const double z_layer=medianDepth(cloud);
  if(!std::isfinite(z_layer)||!(z_layer>.1))return fail("DEPTH_RANGE");
  out.silhouette_tolerance_px=out.tolerance_m*fx/z_layer;
  // Every lateral centre tried: the measured footprint centre, the base's own
  // centre (a token centred on the block), and the centre that puts the token's
  // NEAR face on the nearest observed surface - the visible-shell reading of
  // "where the token is", which a partially segmented mask needs because its
  // own footprint centre is pulled towards whichever part was segmented.
  struct Candidate{const char* name;double a,b;};
  // The front-face placement. The face of the token the camera sees the most of
  // is the dense MODE of the cloud's depth distribution, so the token's near
  // face belongs there and its centre half a token behind it. The window is two
  // slabs wide, which is the width at which the noise band already says two
  // samples cannot be told apart; a face's own samples then fall inside one
  // window, so the window's centre is the face plane and not its near tail (the
  // nearest single sample measured 2.4-4.2 cm in front of the bulk in the
  // recorded masks, which is why a percentile of the minimum placed the token
  // inside its own surface and refused them). The lateral centre comes from the
  // same window's own samples.
  double face_b=bmin,face_a=.5*(amin+amax);
  {
    const double width=2.*slab;
    size_t best_count=0;
    double best_lo=bmin;
    for(double lo=bmin;lo<=bmax-width+1e-12;lo+=width*.5){
      size_t count=0;
      for(const auto& p:cloud){
        const double h=up.dot(p-plane);
        if(h< -slab||h>edge_e+slab)continue;
        const double b=v.dot(p-plane);
        if(b>=lo&&b<lo+width)++count;
      }
      if(count>best_count){best_count=count;best_lo=lo;}
    }
    double alo=1e9,ahi=-1e9;
    for(const auto& p:cloud){
      const double h=up.dot(p-plane);
      if(h< -slab||h>edge_e+slab)continue;
      const double b=v.dot(p-plane);
      if(b<best_lo||b>=best_lo+width)continue;
      const double a=u.dot(p-plane);
      alo=std::min(alo,a);ahi=std::max(ahi,a);
    }
    face_b=best_lo+width*.5;
    if(alo<=ahi)face_a=.5*(alo+ahi);
  }
  const std::vector<Candidate> candidates{{
      "MEASURED",.5*(amin+amax),.5*(bmin+bmax)},
    {"BASE",0.,0.},
    {"NEAR",face_a,face_b+edge_e*.5}};
  // A token whose footprint rests on the base's top face cannot have its centre
  // further off the base's centre than one half base minus one half token, plus
  // the same lateral tolerance every other size gate here uses.
  const double centre_limit=(half_base-edge_e*.5)+out.tolerance_m;
  // Camera-frame point to the base cube's own frame.
  const auto localOf=[&](const Eigen::Vector3d& p)->Eigen::Vector3d{
    return base.axes.transpose()*(p-base.center);
  };
  // (V2): the segment from the camera to a surface point meets the base box
  // before it reaches the point. Both arguments are in the base frame.
  const auto occluded=[&](const Eigen::Vector3d& local)->bool{
    const Eigen::Vector3d dir=local-frame.camera;
    const double t=topFromBaseRayBox(frame.camera,dir,
      Eigen::Vector3d::Zero(),frame.base_half);
    return t<1.;
  };
  // The cloud's own height range inside the layer's slab, for the strip test.
  double cloud_h_min=1e9,cloud_h_max=-1e9;
  for(const auto& p:cloud){
    const double h=up.dot(p-plane);
    if(h< -slab||h>edge_e+slab)continue;
    cloud_h_min=std::min(cloud_h_min,h);cloud_h_max=std::max(cloud_h_max,h);
  }
  // The pixel-space boundary rim: rangeBoundaryRim is 2 px per side by
  // construction, so converting it back to pixels is exactly that allowance.
  const int rim_px=std::max(1,int(std::ceil(rim*fx/z_layer)));
  TopFromBaseVisibleEval best;
  best.reason="NOT_ATTEMPTED";
  std::string trace;
  for(const auto& candidate:candidates){
    TopFromBaseVisibleEval ev;
    ev.name=candidate.name;
    ev.a=candidate.a;ev.b=candidate.b;ev.usable=true;
    ev.points=cloud.size();
    ev.tolerance_px=out.silhouette_tolerance_px;
    ev.edge_a=edge_a;ev.edge_b=edge_b;
    ev.h_min=cloud_h_min;ev.h_max=cloud_h_max;
    const auto reject=[&](const char* why){
      ev.usable=false;ev.reason=why;
      if(!trace.empty())trace+=";";
      trace+=std::string(candidate.name)+":"+why;
      // Report the candidate that got furthest, not the first one tried: the
      // evidence line has to show the closest hypothesis, otherwise a refusal
      // reads as if only the worst placement had been considered.
      if(!best.accepted&&(best.reason=="NOT_ATTEMPTED"||ev.coverage>best.coverage))best=ev;
    };
    // (a) The hypothesis places the token ON the base's top face.
    if(!std::isfinite(candidate.a)||!std::isfinite(candidate.b)||
       std::abs(candidate.a)>centre_limit||std::abs(candidate.b)>centre_limit){
      reject("VISIBLE_HYPOTHESIS_OFF_BASE");
      continue;
    }
    const Eigen::Vector3d token_centre=plane+u*candidate.a+v*candidate.b+up*(edge_e*.5);
    const Eigen::Vector3d token_local=frame.tokenCentre(candidate.a,candidate.b);
    // (b) The visible shell itself, sampled. The spacing is half the depth band,
    // so the shell is resolved finer than the noise that measures it and no new
    // constant enters. Every sample must pass (V1) and (V2).
    const int n=std::clamp(int(std::ceil(edge_e/std::max(band_m*.5,1e-3))),2,64);
    double strip_bottom=1e9,strip_top=-1e9,wmin=1e9,wmax=-1e9,dmin=1e9,dmax=-1e9;
    size_t shell_samples=0;
    for(int axis=0;axis<3;++axis)for(int sign=-1;sign<=1;sign+=2){
      Eigen::Vector3d normal=Eigen::Vector3d::Zero();
      normal(static_cast<Eigen::Index>(axis))=(sign>0?1.:-1.);
      if(normal.dot(-token_centre)<0.)continue;              // (V1) back face
      const int i0=(axis+1)%3,i1=(axis+2)%3;
      for(int i=0;i<n;++i)for(int j=0;j<n;++j){
        Eigen::Vector3d d=normal*frame.token_half;
        d(static_cast<Eigen::Index>(i0))=(-1.+2.*(i+.5)/n)*frame.token_half;
        d(static_cast<Eigen::Index>(i1))=(-1.+2.*(j+.5)/n)*frame.token_half;
        const Eigen::Vector3d local=token_local+d;
        if(occluded(local))continue;                         // (V2) hidden
        ++shell_samples;
        const Eigen::Vector3d p=base.center+base.axes*local;
        const double h=up.dot(p-plane);
        strip_bottom=std::min(strip_bottom,h);strip_top=std::max(strip_top,h);
        const Eigen::Vector3d rel=p-plane;
        const double a=u.dot(rel),b=v.dot(rel);
        wmin=std::min(wmin,a);wmax=std::max(wmax,a);
        dmin=std::min(dmin,b);dmax=std::max(dmax,b);
      }
    }
    if(!shell_samples){reject("OCCLUDED_STRIP_EMPTY");continue;}
    ev.strip_bottom=strip_bottom;ev.strip_top=strip_top;
    ev.width=wmax-wmin;ev.depth=dmax-dmin;
    // (c) The cloud against the VISIBLE shell: the same max-norm shell test and
    // the same slab the shared fitter uses (a point counts when its largest
    // local coordinate lies within one slab of the half edge), plus the
    // requirement that the face it lies on is a face the camera sees. Points on
    // the invisible faces - the top face seen edge-on, the back, the bottom that
    // rests on the base - do NOT count, which is the whole point of the model.
    size_t on_shell=0;
    for(const auto& p:cloud){
      const Eigen::Vector3d local=localOf(p);
      const Eigen::Vector3d d=local-token_local;
      // A point on a face's rim is on two faces, and which one the largest
      // coordinate picks is a coin toss that has nothing to do with what the
      // camera sees (measured: 95 of 837 recorded mask points were thrown out as
      // "back facing" purely because their lateral offset beat their depth
      // offset). The test is therefore over all six faces: the point lies on the
      // visible shell iff SOME face within one slab of it is a face the camera
      // sees and the point is not hidden behind the base.
      bool on_visible=false;
      for(int axis=0;axis<3&&!on_visible;++axis)for(int sign=-1;sign<=1&&!on_visible;sign+=2){
        const Eigen::Index k=static_cast<Eigen::Index>(axis);
        if(std::abs(d(k)-frame.token_half*sign)>slab)continue;
        bool inside=true;
        for(int other=0;other<3;++other){
          if(other==axis)continue;
          if(std::abs(d(static_cast<Eigen::Index>(other)))>frame.token_half+slab){inside=false;break;}
        }
        if(!inside)continue;
        Eigen::Vector3d normal=Eigen::Vector3d::Zero();
        normal(k)=sign>0?1.:-1.;
        // The face normal is in the base's frame and the point is in the
        // camera's, so the facing test rotates the normal back into the camera
        // frame: a column of `axes`, not the column index.
        if((base.axes*normal).dot(-p)<0.)continue;           // (V1) back face
        if(occluded(local))continue;                         // (V2) hidden
        on_visible=true;
      }
      if(on_visible)++on_shell;
    }
    ev.on_shell=on_shell;
    ev.coverage=double(on_shell)/double(cloud.size());
    // (d) The expected visible silhouette, rasterised through the SAME K/D as
    // the mask. Window: the observed mask's box union the token's projected box,
    // so no part of the expectation can fall outside the raster.
    std::vector<cv::Point3d> corners;
    corners.reserve(8);
    for(int sx=-1;sx<=1;sx+=2)for(int sy=-1;sy<=1;sy+=2)for(int sz=-1;sz<=1;sz+=2){
      const Eigen::Vector3d c=token_centre+u*(frame.token_half*sx)+
        v*(frame.token_half*sy)+up*(frame.token_half*sz);
      corners.emplace_back(c.x(),c.y(),c.z());
    }
    std::vector<cv::Point2d> projected;
    cv::projectPoints(corners,cv::Vec3d(),cv::Vec3d(),K,D,projected);
    double px0=1e18,px1=-1e18,py0=1e18,py1=-1e18;
    bool projectable=true;
    for(const auto& p:projected){
      if(!std::isfinite(p.x)||!std::isfinite(p.y)){projectable=false;break;}
      px0=std::min(px0,p.x);px1=std::max(px1,p.x);
      py0=std::min(py0,p.y);py1=std::max(py1,p.y);
    }
    if(!projectable){reject("VISIBLE_SILHOUETTE_PROJECTION");continue;}
    const int wx0=int(std::floor(std::min(px0,double(observed_box.x))))-1;
    const int wy0=int(std::floor(std::min(py0,double(observed_box.y))))-1;
    const int wx1=int(std::ceil(std::max(px1,double(observed_box.x+observed_box.width))))+1;
    const int wy1=int(std::ceil(std::max(py1,double(observed_box.y+observed_box.height))))+1;
    const int ww=wx1-wx0,wh=wy1-wy0;
    if(ww<3||wh<3||ww>4000||wh>4000){reject("VISIBLE_SILHOUETTE_WINDOW");continue;}
    std::vector<cv::Point2d> pixels;
    pixels.reserve(size_t(ww)*wh);
    for(int y=0;y<wh;++y)for(int x=0;x<ww;++x)
      pixels.emplace_back(double(wx0+x),double(wy0+y));
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(pixels,rays,K,D);
    cv::Mat visible=cv::Mat::zeros(wh,ww,CV_8UC1);
    cv::Mat observed=cv::Mat::zeros(wh,ww,CV_8UC1);
    cv::Mat base_mask=cv::Mat::zeros(wh,ww,CV_8UC1);
    size_t full_px=0,visible_px=0,observed_px=0,both_px=0;
    for(int y=0;y<wh;++y)for(int x=0;x<ww;++x){
      const auto& r=rays[size_t(y)*ww+x];
      if(!std::isfinite(r.x)||!std::isfinite(r.y))continue;
      const Eigen::Vector3d dir=base.axes.transpose()*Eigen::Vector3d(r.x,r.y,1.);
      const double t_token=topFromBaseRayBox(frame.camera,dir,token_local,frame.token_half);
      const double t_base=topFromBaseRayBox(frame.camera,dir,
        Eigen::Vector3d::Zero(),frame.base_half);
      const bool token_hit=std::isfinite(t_token);
      const bool base_hit=std::isfinite(t_base);
      const int ix=wx0+x,iy=wy0+y;
      const bool obs=(ix>=0&&iy>=0&&ix<mask.cols&&iy<mask.rows&&mask.at<uint8_t>(iy,ix)!=0);
      if(obs){observed.at<uint8_t>(y,x)=1;++observed_px;}
      if(base_hit)base_mask.at<uint8_t>(y,x)=1;
      if(token_hit)++full_px;
      if(token_hit&&(!base_hit||t_token<t_base)){   // the token is seen FIRST
        visible.at<uint8_t>(y,x)=1;++visible_px;
        if(obs)++both_px;
      }
    }
    if(full_px<1||visible_px<400){reject("OCCLUDED_STRIP_EMPTY");continue;}
    ev.expected_px=double(visible_px);ev.observed_px=double(observed_px);
    ev.visible_fraction=double(visible_px)/double(full_px);
    ev.covered_fraction=double(both_px)/double(visible_px);
    ev.iou=double(both_px)/double(observed_px+visible_px-both_px);
    // The observed mask's own contour: the distance from each of its boundary
    // pixels to the nearest expected-visible pixel. That is the boundary
    // residual, one-directional because an occlusion leaves the expected
    // silhouette LARGER than the observed one by design.
    {
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(observed.clone(),contours,cv::RETR_EXTERNAL,
        cv::CHAIN_APPROX_NONE);
      // distanceTransform measures to the nearest ZERO pixel, and `visible`
      // holds 1 (not 255), so the inversion has to be a real 255/0 flip rather
      // than bitwise_not: a 254 is still a non-zero source pixel and every
      // distance came back as the unreachable sentinel.
      cv::Mat inverted;
      cv::compare(visible,0,inverted,cv::CMP_EQ);
      cv::Mat dist;
      cv::distanceTransform(inverted,dist,cv::DIST_L2,3);
      double worst=0.;
      const auto largest=contours.empty()?contours.end():
        std::max_element(contours.begin(),contours.end(),[](const auto& a,const auto& b){
          return cv::contourArea(a)<cv::contourArea(b);});
      if(largest!=contours.end())
        for(const auto& p:*largest)
          if(p.x>=0&&p.y>=0&&p.x<ww&&p.y<wh)
            worst=std::max(worst,double(dist.at<float>(p.y,p.x)));
      ev.residual_px=worst;
    }
    // (e) Ambiguity. A mask that could be a pixel of the base's own silhouette
    // (inside it within the boundary rim) is evidence about the BASE, not about
    // a token standing on it: refuse rather than explain it as a token.
    {
      cv::Mat dilated;
      cv::dilate(base_mask,dilated,cv::getStructuringElement(cv::MORPH_ELLIPSE,
        cv::Size(2*rim_px+1,2*rim_px+1)));
      size_t on_base_rim=0;
      for(int y=0;y<wh;++y)for(int x=0;x<ww;++x)
        if(observed.at<uint8_t>(y,x)&&dilated.at<uint8_t>(y,x))++on_base_rim;
      ev.mask_on_base=observed_px?double(on_base_rim)/double(observed_px):1.;
    }
    // --- the gates, in the order the in-plane derivation applies them ------
    if(ev.mask_on_base>=1.){reject("OCCLUDED_STRIP_AMBIGUOUS");continue;}
    if(ev.residual_px>ev.tolerance_px){reject("VISIBLE_SILHOUETTE_OVERREACH");continue;}
    if(ev.coverage<topFromBaseShellCoverageFloor){reject("VISIBLE_SHELL_COVERAGE");continue;}
    if(ev.covered_fraction<topFromBaseStripCoveredFloor){reject("VISIBLE_STRIP_TOO_SMALL");continue;}
    // The CAD 0.20 edge across the token's horizontal axis, in the derived size
    // window: a 350 block's width or a sliver is never a token.
    if(edge_a<edge_e-out.tolerance_m||edge_a>edge_e+out.high_tolerance_m){
      reject("VISIBLE_STRIP_WIDTH");continue;
    }
    // The cloud may not be deeper than the visible shell is.
    if(edge_b>ev.depth+out.high_tolerance_m){reject("VISIBLE_STRIP_DEPTH");continue;}
    // Nor taller: the visible strip runs from the occlusion line up to the CAD
    // top, one slab of measurement slack on each side.
    if(cloud_h_min<ev.strip_bottom-slab||cloud_h_max>ev.strip_top+slab){
      reject("VISIBLE_STRIP_HEIGHT");continue;
    }
    ev.accepted=true;ev.reason="TOP_FROM_BASE_PLANE_VISIBLE_SHELL";
    if(!trace.empty())trace+=";";
    trace+=std::string(candidate.name)+":OK";
    if(!best.accepted)best=ev;
    break;        // the first candidate that satisfies every gate is the result
  }
  // --- evidence, whether the derivation is accepted or refused -------------
  out.visible_trace=trace.empty()?"--":trace;
  out.visible_hypothesis=best.name.empty()?"--":best.name;
  out.visible_a_m=best.a;out.visible_b_m=best.b;
  out.visible_fraction=best.visible_fraction;
  out.visible_covered_fraction=best.covered_fraction;
  out.visible_shell_coverage=best.coverage;
  out.visible_points=best.points;out.visible_on_shell=best.on_shell;
  out.visible_silhouette_iou=best.iou;
  out.visible_residual_px=best.residual_px;
  out.visible_tolerance_px=best.tolerance_px;
  out.visible_expected_px=best.expected_px;out.visible_observed_px=best.observed_px;
  out.visible_occlusion_height_m=best.strip_bottom;
  out.visible_strip_bottom_m=best.strip_bottom;out.visible_strip_top_m=best.strip_top;
  out.visible_width_m=best.width;out.visible_depth_m=best.depth;
  out.visible_mask_on_base=best.mask_on_base;
  out.coverage=best.coverage;
  out.silhouette_px=best.residual_px;
  out.hypothesis_a_m=best.a;out.hypothesis_b_m=best.b;
  if(!best.accepted)return fail(best.reason.c_str());
  LocalCube cube=base;                  // same yaw and up axis as the base
  cube.edge=edge_e;
  cube.center=plane+u*best.a+v*best.b+up*(edge_e*.5);
  cube.inferred=true;                   // derived, never an independently fitted cube
  cube.size_status=CadSizeStatus::NOT_MEASURED;
  cube.coverage=best.coverage;
  out.cube=cube;out.available=true;
  out.visible_reason="TOP_FROM_BASE_PLANE_VISIBLE_SHELL";
  return out;
}
} // namespace nvwa
