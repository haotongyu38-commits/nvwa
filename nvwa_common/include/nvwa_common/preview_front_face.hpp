#pragma once
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/preview_tower_pose.hpp>
#include <nvwa_common/range_noise.hpp>
#include <nvwa_common/span_lattice_cubes.hpp>
#include <opencv2/imgproc.hpp>
namespace nvwa {
// Diagnostic probe only. B129_SIZE_PROBE raises the upper span gate so the
// quads that measure ~0.69 m (two 350 mm blocks) can be inspected instead of
// silently rejected. It is never a production value and writes nothing.
inline double& sizeGateM(){static double v=.40;return v;}
// Shared metric verification for a four-corner RGB face proposal. Corners
// are ray/plane boundary estimates, not independently observed 3D vertices.
inline std::optional<LocalCube> previewFrontQuadCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::vector<cv::Point2d>& pixels,const cv::Mat& K,const cv::Mat& D,
    bool mask_boundary=false,std::string* reason=nullptr,
    double plane_rms_limit=-1.,double depth_band=-1.,FaceOutline* face_out=nullptr){
  const auto fail=[&](const char* why)->std::optional<LocalCube>{if(reason)*reason=why;return std::nullopt;};
  // A negative limit selects the range-aware default. The fixed near-range
  // constants are reproduced exactly, so near-range acceptance does not move.
  if(!(depth_band>0.))depth_band=rangeSupportWidth(rangeDepthBand(medianDepth(cloud)),.010);
  if(!(plane_rms_limit>0.))plane_rms_limit=rangePlaneRmsFromBand(depth_band);
  if(!m.single_face)return fail("NO_FACE");
  if(pixels.size()!=4)return fail("QUAD_COUNT");
  if(cloud.size()<80)return fail("POINTS_LOW");
  if(cloud.size()>1600)return fail("POINTS_HIGH");
  if(std::abs(edge-.35)>.001&&std::abs(edge-.20)>.001)return fail("EDGE_UNSUPPORTED");
  const auto& plane=*m.single_face;
  // The independent mask boundary may be oblique; indexed Pose retains
  // .65. All ray, size, plane residual and cloud support gates remain.
  if(std::abs(plane.normal.z())<(mask_boundary?.45:.65))return fail("PLANE_GRAZING");
  if(!std::isfinite(plane.rmse)||plane.rmse>plane_rms_limit)return fail("PLANE_RMSE");
    std::vector<cv::Point2d> rays;
    cv::undistortPoints(pixels,rays,K,D);
    FaceOutline f;bool valid=true;
    for(size_t i=0;i<4;++i){
      const Eigen::Vector3d ray(rays[i].x,rays[i].y,1.);
      const double denom=plane.normal.dot(ray);
      if(std::abs(denom)<.30)return fail("RAY_GRAZING");
      const double z=-plane.offset/denom;
      if(!std::isfinite(z)||z<.15||z>4.)return fail("DEPTH_RANGE");
      f.corners[i]=ray*z;
    }
    if(face_out)*face_out=f;
    // The quad came from a segmentation boundary, so its extent carries the
    // boundary's pixel uncertainty. The tolerance is the historical 25 mm below
    // the 10 mm band and adds the rim above it, still far from the 75 mm gap
    // between the two CAD edges.
    const double size_tol=rangeSizeTolerance(depth_band,.025,K.at<double>(0,0));
    // A mask boundary is biased large: it takes in part of the block's own side
    // face as well as its pixel rim, and it is never biased small. The recorded
    // failures are 233 x 201 mm for a 200 mm block. Under-measurement keeps the
    // historical 25 mm, over-measurement gets 45 mm, and 200+45 stays far below
    // the 75 mm gap to the 350 mm edge, so the two sizes cannot be confused.
    // A mask quad is the block's silhouette, not its front face: the side face it
    // takes in projects up to (sqrt(2)-1) * edge wider. Near range is nearly
    // frontal so this barely moves; the recorded far rejections are 250-320 mm
    // for a 200 mm block, which the flat 45 mm window refused.
    // .55 rather than the geometric 1.41 limit: the recorded 298-325 mm gap held
    // faces whose depth extent is 209-247 mm, i.e. 200 mm blocks whose mask also
    // took in a neighbour. 1.55*200 = 310 stays below 350-25 = 325, so the two
    // sizes remain separable, and the CAD coverage test decides inside the window.
    const double size_hi=rangeSizeTolerance(depth_band,0.,K.at<double>(0,0))+.55*edge;
    const double closure_tol=.020+rangeBoundaryRim(depth_band,K.at<double>(0,0));
    double over_meas=0.;
    for(size_t i=0;i<4;++i){
      const double len=(f.corners[(i+1)%4]-f.corners[i]).norm();
      if(mask_boundary){
        if(len<edge-size_tol||len>edge+size_hi)valid=false;
        over_meas=std::max(over_meas,len-edge);
      }else if(!nearSize(len,edge,size_tol))valid=false;
    }
    if(!valid)return fail("EDGE_LENGTH");
    const Eigen::Vector3d u=f.corners[1]-f.corners[0],v=f.corners[3]-f.corners[0];
    if(std::abs(u.normalized().dot(v.normalized()))>.08||
       (f.corners[2]-f.corners[1]-v).norm()>closure_tol)return fail("ORTHO");
    const Eigen::Vector3d x=u.normalized(),y=v.normalized();
    const Eigen::Vector3d fc=faceCenter(f);
    // Lateral support tolerances are the near-range constants plus the same
    // boundary rim: asking for 20-35 mm of edge/corner support at 3 m while the
    // boundary itself is uncertain by 9 mm made a 15 mm over-reaching mask fail
    // every far face. Below the 10 mm band the rim is zero, so nothing moves.
    const double rim=depth_band>.010?rangeBoundaryRim(depth_band,K.at<double>(0,0)):0.;
    // A silhouette's corner is not the block's corner: the mask includes the side
    // face, so the quad corner sits in empty space up to the over-measurement
    // away from the face. Support is therefore measured with that offset allowed,
    // and the interior 4x4 grid plus the CAD coverage stay the real evidence.
    const double slack=.7*over_meas;
    const double tol=(mask_boundary?std::clamp(edge*.10,.020,.026):.020)+rim+.5*over_meas;
    const double corner_radius=.035+rim+slack;
    std::array<std::array<bool,5>,4> bins{};
    std::array<bool,16> interior{};
    size_t good=0,in_band=0;
    for(const auto& pt:cloud){
      if(std::abs(signedDistance(plane,pt))>depth_band)continue;
      ++in_band;
      // For the bounded far-mask caller, separate normal-axis sensor noise
      // from tangential boundary support. Legacy callers remain unchanged.
      const Eigen::Vector3d support_pt=depth_band>.010?
        Eigen::Vector3d(pt-signedDistance(plane,pt)*plane.normal):pt;
      const Eigen::Vector3d d=support_pt-fc;
      const double a=d.dot(x),b=d.dot(y),h=edge*.5;
      if(std::abs(a)>h+tol||std::abs(b)>h+tol)continue;
      ++good;
      if(std::abs(a)<=h&&std::abs(b)<=h){
        const int i=std::clamp(int(4*(a+h)/edge),0,3),j=std::clamp(int(4*(b+h)/edge),0,3);
        interior[i*4+j]=true;
      }
      for(size_t i=0;i<4;++i){
        const Eigen::Vector3d s=f.corners[(i+1)%4]-f.corners[i],q=support_pt-f.corners[i];
        const double t=q.dot(s)/s.squaredNorm();
        if(t>=0&&t<=1&&(q-t*s).norm()<=tol)bins[i][std::min(4,int(t*5))]=true;
      }
    }
    // The square must explain the face's own supported points. For a mask that
    // holds a single face this is exactly the previous whole-cloud test; for a
    // mask that legitimately shows two or three faces it no longer requires one
    // face to dominate the mask, which is the standard the working near-range
    // planes already satisfy. A stray coplanar sliver is still rejected.
    if(in_band<80)return fail("PLANE_SUPPORT_LOW");
    if(good<.85*double(in_band))return fail("CLOUD_COVERAGE");
    if(double(in_band)<.30*double(cloud.size()))return fail("MASK_DOMINANCE");
    if(std::count(interior.begin(),interior.end(),true)<14)return fail("INTERIOR_SUPPORT");
    for(size_t i=0;i<4;++i)f.side_supported[i]=std::count(bins[i].begin(),bins[i].end(),true)>=4;
    if(!std::all_of(f.side_supported.begin(),f.side_supported.end(),[](bool b){return b;}))return fail("SIDE_SUPPORT");
    for(size_t i=0;i<4;++i)f.corner_supported[i]=std::count_if(cloud.begin(),cloud.end(),[&](const auto& pt){
      if(depth_band<=.010)return (pt-f.corners[i]).norm()<=corner_radius;
      const double normal=signedDistance(plane,pt);
      return std::abs(normal)<=depth_band&&
        (pt-normal*plane.normal-f.corners[i]).norm()<=corner_radius;
    })>=2;
    if(std::count(f.corner_supported.begin(),f.corner_supported.end(),true)<2)return fail("CORNER_SUPPORT");
    if(depth_band>.010){
      f.untrimmed_width_m=.5*((f.corners[1]-f.corners[0]).norm()+(f.corners[2]-f.corners[3]).norm());
      f.untrimmed_height_m=.5*((f.corners[3]-f.corners[0]).norm()+(f.corners[2]-f.corners[1]).norm());
    }
    MeasuredCuboid supported;supported.plane_count=1;supported.outlines.push_back(f);
    auto cube=fitLocalCube(supported,cloud,edge,false,Eigen::Vector3d(0,-1,0),-1.,mask_boundary);
    if(!cube)return fail("CAD_FIT");
    // Orthonormalize the axes after bounded measurement noise.
    cube->axes.col(1)=cube->axes.col(2).cross(cube->axes.col(0)).normalized();

    if(reason)*reason="OK";
    return cube;
}
// Recover a square face using original indexed RGB points intersected with
// the independently fitted depth plane. Require actual depth support over
// the full rectangle, not a hallucinated back face or an occluded patch.
inline std::optional<LocalCube> previewFrontFaceCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::array<TowerPoseKeypoint,8>& kp,const cv::Mat& K,const cv::Mat& D,
    int width,int height,std::string* reason=nullptr,double plane_rms_limit=-1.){
  const auto fail=[&](const char* why)->std::optional<LocalCube>{if(reason)*reason=why;return std::nullopt;};
  if(!m.single_face)return fail("NO_FACE");
  if(cloud.size()<80)return fail("POINTS_LOW");
  if(cloud.size()>1600)return fail("POINTS_HIGH");
  if(std::abs(edge-.35)>.001&&std::abs(edge-.20)>.001)return fail("EDGE_UNSUPPORTED");
  const auto& plane=*m.single_face;
  if(std::abs(plane.normal.z())<.65)return fail("PLANE_GRAZING");
  // A negative limit selects the range-aware plane residual acceptance; the
  // near-range constant is reproduced exactly, the grazing gate is unchanged.
  if(!(plane_rms_limit>0.))plane_rms_limit=rangePlaneRmsFromBand(rangeDepthBand(medianDepth(cloud)));
  if(plane.rmse>plane_rms_limit)return fail("PLANE_RMSE");
  constexpr int faces[6][4]={{0,1,2,3},{4,5,6,7},{0,1,5,4},{1,2,6,5},{2,3,7,6},{3,0,4,7}};
  std::optional<LocalCube> best;
  std::string failures;
  for(const auto& ids:faces){
    std::vector<cv::Point2d> pixels;
    for(int i:ids){const auto& p=kp[i];
      if(!std::isfinite(p.confidence)||p.confidence<.5||!std::isfinite(p.x)||!std::isfinite(p.y)||
         p.x<3||p.y<3||p.x>=width-3||p.y>=height-3)break;
      pixels.emplace_back(p.x,p.y);
    }
    if(pixels.size()!=4)continue;
    std::string why;
    auto cube=previewFrontQuadCube(m,cloud,edge,pixels,K,D,false,reason?&why:nullptr,
      plane_rms_limit);
    if(!cube){if(reason){if(!failures.empty())failures+="|";failures+=why;}continue;}
    if(best&&(best->center-cube->center).norm()>.025)return fail("AMBIGUOUS_FACE");
    if(!best||cube->coverage>best->coverage)best=cube;
  }
  if(reason)*reason=best?"OK":failures.empty()?"NO_VALID_INDEXED_FACE":failures;
  return best;
}
// Independent of YOLO Pose indices: a convex, nearly complete Seg silhouette
// supplies four ordered boundary pixels. No synthetic keypoint is passed to PnP.
inline std::vector<cv::Point2d> previewFrontMaskQuad(const cv::Mat& mask,double sx,double sy,std::string* reason=nullptr){
  const auto fail=[&](const char* why)->std::vector<cv::Point2d>{if(reason)*reason=why;return {};};
  if(mask.empty()||mask.type()!=CV_8UC1||!(sx>0.)||!(sy>0.))return fail("MASK_INVALID");
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask.clone(),contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
  if(contours.empty())return fail("MASK_EMPTY");
  const auto it=std::max_element(contours.begin(),contours.end(),[](const auto& a,const auto& b){
    return cv::contourArea(a)<cv::contourArea(b);
  });
  const double area=cv::contourArea(*it);
  if(area<400.)return fail("MASK_AREA");
  std::vector<cv::Point> hull,quad;
  cv::convexHull(*it,hull);
  const double ha=cv::contourArea(hull),perimeter=cv::arcLength(hull,true);
  if(ha<=0.||area/ha<.94)return fail("MASK_CONCAVITY");
  for(double eps:{.01,.015,.02,.025,.03,.035,.04,.045}){
    cv::approxPolyDP(hull,quad,eps*perimeter,true);
    if(quad.size()==4)break;
    if(quad.size()<4)return fail("MASK_QUAD_FAIL");
  }
  if(quad.size()!=4||!cv::isContourConvex(quad))return fail("MASK_QUAD_FAIL");
  const auto roi=cv::boundingRect(quad);
  if(roi.x<3||roi.y<3||roi.x+roi.width>mask.cols-3||roi.y+roi.height>mask.rows-3)return fail("MASK_CLIPPED");
  cv::Mat polygon=cv::Mat::zeros(roi.size(),CV_8UC1);
  std::vector<cv::Point> local;
  for(const auto& p:quad)local.push_back(p-roi.tl());
  cv::fillConvexPoly(polygon,local,cv::Scalar(255));
  cv::Mat binary,overlap;
  cv::compare(mask(roi),0,binary,cv::CMP_GT);
  cv::bitwise_and(binary,polygon,overlap);
  const int inter=cv::countNonZero(overlap),uni=cv::countNonZero(mask)+cv::countNonZero(polygon)-inter;
  if(uni<=0||double(inter)/uni<.91)return fail("MASK_IOU");
  std::vector<cv::Point2d> out;
  for(const auto& p:quad)out.emplace_back(p.x/sx,p.y/sy);
  if(reason)*reason="OK";
  return out;
}

// Recover a square in metric plane coordinates, never an image-space
// bounding rectangle. Retain the independent mask IoU and depth gates.
inline std::vector<cv::Point2d> previewRectifiedMaskQuad(const MeasuredCuboid& m,
    const cv::Mat& mask,double sx,double sy,const cv::Mat& K,const cv::Mat& D,double plane_rms_limit=.006){
  if(!m.single_face||mask.empty()||mask.type()!=CV_8UC1||sx<=0||sy<=0)return {};
  const auto& plane=*m.single_face;
  if(std::abs(plane.normal.z())<.45||!std::isfinite(plane.rmse)||plane.rmse>plane_rms_limit)return {};
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask.clone(),contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
  if(contours.empty())return {};
  const auto& c=*std::max_element(contours.begin(),contours.end(),[](const auto& a,const auto& b){
    return cv::contourArea(a)<cv::contourArea(b);});
  if(c.size()<4||c.size()>2048||cv::contourArea(c)<400.)return {};
  const auto roi=cv::boundingRect(c);
  if(roi.x<3||roi.y<3||roi.br().x>mask.cols-3||roi.br().y>mask.rows-3)return {};
  const Eigen::Vector3d n=plane.normal,u=n.unitOrthogonal(),v=n.cross(u).normalized(),origin=-plane.offset*n;
  std::vector<cv::Point2d> px,rays;
  for(const auto& p:c)px.emplace_back(p.x/sx,p.y/sy);
  cv::undistortPoints(px,rays,K,D);
  std::vector<cv::Point2f> xy;
  for(const auto& p:rays){
    Eigen::Vector3d ray(p.x,p.y,1.);const double d=n.dot(ray);
    if(std::abs(d)<.30)return {};
    const double z=-plane.offset/d;if(!std::isfinite(z)||z<.15||z>4.)return {};
    const Eigen::Vector3d q=ray*z-origin;xy.emplace_back(float(u.dot(q)),float(v.dot(q)));
  }
  const auto rect=cv::minAreaRect(xy);
  if(rect.size.width<.15||rect.size.height<.15||
     rect.size.width>sizeGateM()||rect.size.height>sizeGateM())return {};
  cv::Point2f corners[4];rect.points(corners);
  std::vector<cv::Point3d> xyz;
  for(auto p:corners){const Eigen::Vector3d q=origin+p.x*u+p.y*v;xyz.emplace_back(q.x(),q.y(),q.z());}
  std::vector<cv::Point2d> out;cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,out);
  std::vector<cv::Point> poly;
  for(auto p:out){
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x*sx<3||p.y*sy<3||
       p.x*sx>=mask.cols-3||p.y*sy>=mask.rows-3)return {};
    poly.emplace_back(cvRound(p.x*sx),cvRound(p.y*sy));
  }
  cv::Mat predicted=cv::Mat::zeros(mask.size(),CV_8UC1),binary,inter;
  cv::fillConvexPoly(predicted,poly,cv::Scalar(255));
  cv::compare(mask,0,binary,cv::CMP_GT);cv::bitwise_and(predicted,binary,inter);
  const int both=cv::countNonZero(inter),total=cv::countNonZero(predicted)+cv::countNonZero(binary)-both;
  return total>0&&double(both)/total>=.91?out:std::vector<cv::Point2d>{};
}

// Independent far-range fallback. The original native RGB mask supplies
// the boundary, not a nominal square. Refit one dominant current plane
// with bounded range-dependent normal noise; retain raw-cloud CAD coverage,
// size tolerance, four-side and interior support, and near-range path.
struct FarMaskCubeResult {
  std::optional<LocalCube> cube;
  // Two-cell readings of a face the size gates refuse: inferred, never verified.
  std::vector<LocalCube> cells;
  std::string reason="NOT_ATTEMPTED",base_reason="--",top_reason="--",quad_reason="--";
  double distance_m=0.,band_m=0.,rms_m=0.,inlier_fraction=0.;
  // T1 telemetry only. Input is the already mask-filtered sampled cloud.
  size_t mask_cloud_points=0,plane_hits=0;
  // Raw mask pixel count inside the ROI, before any depth filtering. If this
  // is zero the detector produced no mask at all; if it is large while
  // mask_cloud_points is zero, the mask was fine and the depth was empty.
  // Those two failures need completely different fixes.
  size_t mask_pixels=0;
  bool plane_hits_available=false;
};
inline FarMaskCubeResult previewFarMaskCube(
    const std::vector<Eigen::Vector3d>& cloud,const cv::Mat& native_mask,
    const cv::Mat& K,const cv::Mat& D,const cv::Rect& roi,bool reject_top){
  FarMaskCubeResult out;
  out.mask_cloud_points=cloud.size();
  if(!native_mask.empty()&&native_mask.type()==CV_8UC1&&
     roi.x>=0&&roi.y>=0&&roi.width>=1&&roi.height>=1&&
     roi.br().x<=native_mask.cols&&roi.br().y<=native_mask.rows)
    out.mask_pixels=size_t(cv::countNonZero(native_mask(roi)));
  if(cloud.size()<80||cloud.size()>1600){out.reason="POINT_COUNT";return out;}
  std::vector<double> zs;zs.reserve(cloud.size());
  for(const auto& p:cloud){if(!p.allFinite()){out.reason="NONFINITE";return out;}zs.push_back(p.z());}
  std::nth_element(zs.begin(),zs.begin()+zs.size()/2,zs.end());out.distance_m=zs[zs.size()/2];
  if(out.distance_m<1.5||out.distance_m>4.){out.reason="RANGE";return out;}
  if(native_mask.empty()||native_mask.type()!=CV_8UC1||K.empty()||K.type()!=CV_64F||
     roi.x<0||roi.y<0||roi.width<1||roi.height<1||
     roi.br().x>native_mask.cols||roi.br().y>native_mask.rows){out.reason="ROI";return out;}
  // RANSAC normal residual grows approximately with range squared for
  // stereo depth. This is an initial bounded engineering noise model,
  // not a calibrated sensor uncertainty or a relaxed physical size gate.
  out.band_m=std::clamp(.0032*out.distance_m*out.distance_m,.010,.024);
  const double rms_limit=rangePlaneRmsFromBand(out.band_m);
  auto plane=ransacPlane(cloud,out.band_m,80,100,43);
  if(!plane){out.reason="NO_PLANE";return out;}
  // Re-evaluate membership against the REFINED plane, not the original
  // RANSAC sample. Background/second surfaces remain in the denominator.
  size_t n=0;double sum=0.;
  for(const auto& p:cloud){
    const double e=signedDistance(*plane,p);
    if(std::abs(e)<=out.band_m){++n;sum+=e*e;}
  }
  out.plane_hits=n;out.plane_hits_available=true;
  out.inlier_fraction=double(n)/cloud.size();
  out.rms_m=n?std::sqrt(sum/n):1.;
  // An absolute support floor only: whether this plane may carry a square is
  // decided by the shared support and size gates below, which the working
  // near-range path also uses. A per-mask dominance ratio is not a property of
  // a face and rejected every far multi-face view.
  if(n<80){out.reason="NOT_DOMINANT";return out;}
  if(out.rms_m>rms_limit||!std::isfinite(out.rms_m)){out.reason="PLANE_RMS";return out;}
  if(std::abs(plane->normal.z())<.45){out.reason="PLANE_GRAZING";return out;}
  plane->rmse=out.rms_m;
  MeasuredCuboid m;m.single_face=*plane;
  // Native mask ROI avoids losing the TOP boundary in the 640x360 debug
  // image. Principal point is translated consistently with the crop.
  cv::Mat localK=K.clone();
  localK.at<double>(0,2)-=roi.x;localK.at<double>(1,2)-=roi.y;
  const cv::Mat mask=native_mask(roi);
  auto quad=previewFrontMaskQuad(mask,1.,1.,&out.quad_reason);
  if(quad.empty()&&out.quad_reason!="MASK_CLIPPED"){
    quad=previewRectifiedMaskQuad(m,mask,1.,1.,localK,D,rms_limit);
    if(!quad.empty())out.quad_reason="RECTIFIED_OK";
  }
  if(quad.empty()){out.reason=out.quad_reason;return out;}
  // Each size is tested independently against the SAME observed rays.
  FaceOutline faced;
  auto base=previewFrontQuadCube(m,cloud,.35,quad,localK,D,true,&out.base_reason,rms_limit,out.band_m,&faced);
  auto top=reject_top?std::optional<LocalCube>{}:
    previewFrontQuadCube(m,cloud,.20,quad,localK,D,true,&out.top_reason,rms_limit,out.band_m,&faced);
  if(reject_top)out.top_reason="SIZE_VETO";
  if(bool(base)==bool(top)){
    out.reason=base?"AMBIGUOUS_SIZE":"NO_VERIFIED_SQUARE";
    // A verified quad whose extents are a two-cell CAD lattice is two blocks in
    // one mask: no depth step splits them, so the extents are the only reading.
    if(!base&&!top)
      out.cells=spanCellsFromFace(faced,*plane,cloud,.025,
        .045+rangeBoundaryRim(out.band_m,K.at<double>(0,0)),out.band_m);
    return out;
  }
  out.cube=base?base:top;
  // The dimensions are obtained from mask rays on the measured plane,
  // not direct measured corners. Preserve this provenance in downstream logs.
  out.cube->size_status=CadSizeStatus::NOT_MEASURED;
  out.reason="OK";return out;
}

// Refine a certified Seg boundary proposal in the ORIGINAL color grid.
// Only the RGB ray changes: the depth plane and actual cloud are never
// synthesized or expanded. A weak, ambiguous or clipped edge gives no result.
// Work is bounded by four sides, 24 samples per side and 13 normal offsets.
inline std::vector<cv::Point2d> previewRefineFrontRgbQuad(
    const cv::Mat& color,const std::vector<cv::Point2d>& seed){
  if(color.empty()||color.type()!=CV_8UC3||seed.size()!=4)return {};
  for(const auto& p:seed)
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<9||p.y<9||
       p.x>=color.cols-9||p.y>=color.rows-9)return {};
  const auto sample=[&](const cv::Point2d& p){
    const int x=int(std::floor(p.x)),y=int(std::floor(p.y));
    const double a=p.x-x,b=p.y-y;
    const auto v=[&](int i,int j){
      const auto q=color.at<cv::Vec3b>(j,i);
      return cv::Vec3d(q[0],q[1],q[2]);
    };
    return (1-b)*((1-a)*v(x,y)+a*v(x+1,y))+
           b*((1-a)*v(x,y+1)+a*v(x+1,y+1));
  };
  std::array<cv::Point2d,4> anchors{},directions{};
  for(size_t i=0;i<4;++i){
    const cv::Point2d a=seed[i],b=seed[(i+1)%4],d=b-a;
    const double length=cv::norm(d);
    if(length<24.)return {};
    const cv::Point2d tangent=d*(1./length),normal(-tangent.y,tangent.x);
    std::vector<cv::Point2f> hits;
    for(int j=0;j<24;++j){
      const auto p=a+d*(.12+.76*j/23.);
      std::array<double,13> g{};
      for(int k=-6;k<=6;++k){
        const auto q=p+normal*double(k);
        g[k+6]=cv::norm(sample(q+normal)-sample(q-normal));
      }
      const int best=int(std::max_element(g.begin(),g.end())-g.begin());
      if(best==0||best==12||g[best]<24.)continue;
      double competing=0.;
      for(int k=0;k<13;++k)if(std::abs(k-best)>2)competing=std::max(competing,g[k]);
      if(competing>.80*g[best])continue;
      const double curvature=g[best-1]-2*g[best]+g[best+1];
      const double sub=curvature< -1e-6?
        std::clamp(.5*(g[best-1]-g[best+1])/curvature,-.5,.5):0.;
      const double shift=best-6+sub;
      const auto q=p+normal*shift;
      hits.emplace_back(float(q.x),float(q.y));
    }
    if(hits.size()<18)return {};
    cv::Vec4f line;cv::fitLine(hits,line,cv::DIST_HUBER,0,.01,.01);
    cv::Point2d t(line[0],line[1]),origin(line[2],line[3]);
    if(t.dot(tangent)<0.)t=-t;
    if(t.dot(tangent)<.995)return {};
    const cv::Point2d n(-t.y,t.x);
    size_t inliers=0;double sum=0.;
    for(const auto& h:hits){
      const double residual=std::abs((cv::Point2d(h.x,h.y)-origin).dot(n));
      if(residual<=1.25){++inliers;sum+=residual*residual;}
    }
    if(inliers<18||std::sqrt(sum/inliers)>.85)return {};
    anchors[i]=origin;directions[i]=t;
  }
  std::vector<cv::Point2d> result;
  const auto cross=[](const cv::Point2d& a,const cv::Point2d& b){return a.x*b.y-a.y*b.x;};
  for(size_t i=0;i<4;++i){
    const size_t prev=(i+3)%4;
    const double den=cross(directions[prev],directions[i]);
    if(std::abs(den)<.30)return {};
    const auto q=anchors[prev]+directions[prev]*
      (cross(anchors[i]-anchors[prev],directions[i])/den);
    if(!std::isfinite(q.x)||!std::isfinite(q.y)||cv::norm(q-seed[i])>8.||
       q.x<3||q.y<3||q.x>=color.cols-3||q.y>=color.rows-3)return {};
    result.push_back(q);
  }
  return result;
}


// Experimental, independently implemented sparse RGB/depth refinement.
// Inspiration: DLR ICG/M3T region + depth modalities and ViSP moving edges.
// No third-party source copied. Keep orientation from the existing depth
// fit: first stage solves translation only, not a new six-DoF tracker.
// A fixed set of observed silhouette correspondences and depth samples is
// evaluated both before and after. No filled or historical depth accepted.
struct PreviewJointTop {
  LocalCube cube;
  double rgb_before_px=0.,rgb_after_px=0.,depth_before_mm=0.,depth_after_mm=0.;
  size_t edges=0,hits=0;
};
template<class DepthAt>
inline std::optional<PreviewJointTop> previewJointTopTranslation(
    const LocalCube& seed,const std::vector<Eigen::Vector3d>& cloud,
    const cv::Mat& rgb,const cv::Mat& mask,const cv::Mat& K,const cv::Mat& D,
    DepthAt depth_at,double min_surface_z=.35){
  if(seed.inferred||std::abs(seed.edge-.20)>.001||seed.coverage<.78||
     !seed.center.allFinite()||!seed.axes.allFinite()||seed.center.z()>1.15||
     cloud.size()<80||cloud.size()>1600||rgb.type()!=CV_8UC3||
     mask.type()!=CV_8UC1||rgb.empty()||mask.size()!=rgb.size()||
     (seed.axes.transpose()*seed.axes-Eigen::Matrix3d::Identity()).norm()>.001)
    return std::nullopt;
  constexpr double h=.10;
  const auto vertices=seed.vertices();
  std::vector<cv::Point3d> xyz;
  for(const auto& v:vertices){
    if(!v.allFinite()||v.z()<min_surface_z)return std::nullopt;
    xyz.emplace_back(v.x(),v.y(),v.z());
  }
  std::vector<cv::Point2d> uv;
  cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,uv);
  std::vector<cv::Point2f> hull_input;
  cv::Point2d image_center(0,0);
  for(const auto& p:uv){
    if(!std::isfinite(p.x)||!std::isfinite(p.y)||p.x<15||p.y<15||
       p.x>=rgb.cols-15||p.y>=rgb.rows-15)return std::nullopt;
    hull_input.emplace_back(float(p.x),float(p.y));image_center+=p*(1./8.);
  }
  std::vector<int> hull;
  cv::convexHull(hull_input,hull,false,false);
  if(hull.size()<4||hull.size()>6)return std::nullopt;
  // Each sample comes from a real CAD silhouette segment, not a hidden edge.
  struct Match{cv::Point3d p;cv::Point2d n,target;};
  std::vector<Match> matches;
  size_t edge_count=0;
  const auto at=[&](const cv::Point2d& p){return cv::Point(cvRound(p.x),cvRound(p.y));};
  const auto inside=[&](cv::Point p){return p.x>=0&&p.y>=0&&p.x<rgb.cols&&p.y<rgb.rows;};
  for(size_t e=0;e<hull.size();++e){
    const int i=hull[e],j=hull[(e+1)%hull.size()];
    const cv::Point2d delta=uv[j]-uv[i];const double len=cv::norm(delta);
    if(len<32.)continue;
    cv::Point2d n(-delta.y/len,delta.x/len);
    if(n.dot(image_center-(uv[i]+uv[j])*.5)>0.)n=-n;
    std::vector<cv::Point3d> segment;
    for(int k=0;k<12;++k){
      const double t=.15+.70*k/11.;
      const auto p=xyz[i]*(1.-t)+xyz[j]*t;segment.push_back(p);
    }
    std::vector<cv::Point2d> projected;
    cv::projectPoints(segment,cv::Vec3d(),cv::Vec3d(),K,D,projected);
    std::vector<Match> local;
    for(size_t k=0;k<segment.size();++k){
      const auto p=projected[k];
      double best=0.,second=0.;int best_shift=0;
      std::array<double,17> scores{};
      for(int shift=-8;shift<=8;++shift){
        const auto q=p+n*double(shift);
        const auto a=at(q-n*3.),b=at(q+n*3.),d=at(q-n*7.);
        if(!inside(a)||!inside(b)||!inside(d)||
           !mask.at<uint8_t>(a)||mask.at<uint8_t>(b)||!mask.at<uint8_t>(d))continue;
        const double z=depth_at(d.x,d.y);
        if(!std::isfinite(z)||z<min_surface_z||std::abs(z-segment[k].z)>.035)continue;
        const auto u=rgb.at<cv::Vec3b>(a),v=rgb.at<cv::Vec3b>(b);
        const cv::Vec3d c(double(u[0])-v[0],double(u[1])-v[1],double(u[2])-v[2]);
        // Favor a mask transition centered on the candidate, not the
        // whole 6-pixel plateau of a strong step.
        const auto aa=at(q-n),bb=at(q+n);
        if(!inside(aa)||!inside(bb)||!mask.at<uint8_t>(aa)||mask.at<uint8_t>(bb))continue;
        scores[shift+8]=cv::norm(c);
        if(scores[shift+8]>best){best=scores[shift+8];best_shift=shift;}
      }
      for(int shift=-8;shift<=8;++shift)if(std::abs(shift-best_shift)>2)
        second=std::max(second,scores[shift+8]);
      if(best<25.||second>.80*best||std::abs(best_shift)==8)continue;
      local.push_back({segment[k],n,p+n*double(best_shift)});
    }
    if(local.size()<7)continue;
    ++edge_count;matches.insert(matches.end(),local.begin(),local.end());
  }
  if(edge_count<3||matches.size()<21)return std::nullopt;
  // Depth observations assigned once to a real camera-facing face interior.
  struct DepthHit{Eigen::Vector3d point,normal;};
  std::vector<DepthHit> dh;
  for(const auto& p:cloud){
    if(!p.allFinite()||p.z()<min_surface_z)continue;
    const Eigen::Vector3d v=seed.axes.transpose()*(p-seed.center);
    int axis=-1,sgn=0;double best=.012;
    for(int k=0;k<3;++k)for(int sign:{-1,1}){
      const Eigen::Vector3d n=sign*seed.axes.col(k),fc=seed.center+h*n;
      if(n.dot(fc.normalized())>-.25||std::abs(v[(k+1)%3])>h-.008||
         std::abs(v[(k+2)%3])>h-.008)continue;
      const double d=std::abs(sign*v[k]-h);
      if(d<best){best=d;axis=k;sgn=sign;}
    }
    if(axis>=0)dh.push_back({p,sgn*seed.axes.col(axis)});
  }
  if(dh.size()<60)return std::nullopt;
  std::vector<cv::Point3d> object;for(const auto& m:matches)object.push_back(m.p);
  const auto residuals=[&](const Eigen::Vector3d& t){
    std::vector<cv::Point2d> pred;
    cv::projectPoints(object,cv::Vec3d(),cv::Vec3d(t.x(),t.y(),t.z()),K,D,pred);
    double a=0.,b=0.;
    for(size_t i=0;i<matches.size();++i){const double e=matches[i].n.dot(pred[i]-matches[i].target);a+=e*e;}
    for(const auto& hit:dh){const double e=hit.normal.dot(hit.point-seed.center-t)-h;b+=e*e;}
    return std::pair<double,double>{std::sqrt(a/matches.size()),std::sqrt(b/dh.size())};
  };
  const auto before=residuals(Eigen::Vector3d::Zero());
  if(before.first<.75)return std::nullopt;
  Eigen::Vector3d t=Eigen::Vector3d::Zero();
  for(int iteration=0;iteration<2;++iteration){
    std::vector<cv::Point2d> pred;cv::Mat jac;
    cv::projectPoints(object,cv::Vec3d(),cv::Vec3d(t.x(),t.y(),t.z()),K,D,pred,jac);
    Eigen::Matrix3d H=Eigen::Matrix3d::Zero();Eigen::Vector3d g=Eigen::Vector3d::Zero();
    const auto accumulate=[&](const Eigen::Vector3d& j,double e,double count){
      const double w=std::min(1.,1.5/std::max(1e-9,std::abs(e)))/count;
      H.noalias()+=w*j*j.transpose();g.noalias()+=w*j*e;
    };
    for(size_t i=0;i<matches.size();++i){
      const auto n=matches[i].n;
      Eigen::Vector3d j;
      for(int k=0;k<3;++k)j[k]=(n.x*jac.at<double>(2*i,k+3)+n.y*jac.at<double>(2*i+1,k+3))/2.;
      accumulate(j,n.dot(pred[i]-matches[i].target)/2.,double(matches.size()));
    }
    for(const auto& hit:dh)accumulate(-hit.normal/.002,
      (hit.normal.dot(hit.point-seed.center-t)-h)/.002,double(dh.size()));
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(H);
    if(eig.info()!=Eigen::Success||eig.eigenvalues()[0]<1e-3*eig.eigenvalues()[2])return std::nullopt;
    const Eigen::Vector3d step=-H.ldlt().solve(g);
    if(!step.allFinite()||step.norm()>.008)return std::nullopt;
    t+=step;
  }
  const auto after=residuals(t);
  if(!t.allFinite()||t.norm()>.008||std::abs(t.z())>.003||
     !std::isfinite(after.first)||!std::isfinite(after.second)||
     after.first>.80*before.first||after.second>before.second+.0005)return std::nullopt;
  LocalCube q=seed;q.center+=t;
  size_t good=0;
  for(const auto& p:cloud){
    const Eigen::Vector3d d=(q.axes.transpose()*(p-q.center)).cwiseAbs();
    if(d.maxCoeff()<=h+.025&&std::abs(d.maxCoeff()-h)<=.018)++good;
  }
  q.coverage=double(good)/cloud.size();
  if(q.coverage<.78||q.coverage+.01<seed.coverage)return std::nullopt;
  return PreviewJointTop{q,before.first,after.first,before.second*1000.,after.second*1000.,edge_count,matches.size()};
}

}
