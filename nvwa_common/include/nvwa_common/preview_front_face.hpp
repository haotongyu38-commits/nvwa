#pragma once
#include <nvwa_common/far_cloud_fusion.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <nvwa_common/preview_tower_pose.hpp>
#include <nvwa_common/range_noise.hpp>
#include <nvwa_common/span_lattice_cubes.hpp>
#include <nvwa_common/top_from_base_plane.hpp>
#include <opencv2/imgproc.hpp>
namespace nvwa {
// Shared metric verification for a four-corner RGB face proposal. Corners
// are ray/plane boundary estimates, not independently observed 3D vertices.
inline std::optional<LocalCube> previewFrontQuadCube(const MeasuredCuboid& m,
    const std::vector<Eigen::Vector3d>& cloud,double edge,
    const std::vector<cv::Point2d>& pixels,const cv::Mat& K,const cv::Mat& D,
    bool mask_boundary=false,std::string* reason=nullptr,
    double plane_rms_limit=-1.,double depth_band=-1.,FaceOutline* face_out=nullptr,
    bool face_deconvolved=false){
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
    // A deconvolved square - one measured from the mask by inverting the block's
    // own projection, see fitFarSilhouetteSquare - is the face's edge already,
    // so it may not use the silhouette's +55% over-measurement window: a 0.45 m
    // square must not pass as a 0.35 m one. It keeps the same derived size
    // tolerance on the over side that the tight near-range path uses.
    const double size_hi=rangeSizeTolerance(depth_band,0.,K.at<double>(0,0))+
      (face_deconvolved?0.:.55*edge);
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
inline std::vector<cv::Point2d> previewFrontMaskQuad(const cv::Mat& mask,double sx,double sy,
    std::string* reason=nullptr,double* iou_out=nullptr){
  if(iou_out)*iou_out=-1.;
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
  if(ha<=0.)return fail("MASK_CONCAVITY");
  // A Seg boundary is only resolved to about two pixels per side; that is the
  // d=2 rim rangeBoundaryRim() converts to metres, and it is the only noise
  // term a pixel-space mask test may carry. The mask is sampled at (sx,sy)
  // original pixels per mask pixel (a coordinate maps back as p/sx), so the
  // same rim is 2*sx along a horizontal and 2*sy along a vertical boundary, and
  // the band it covers is rim_band below. A
  // convex deficit no larger than that band, and a quad whose symmetric
  // difference is no larger than the band plus that deficit, are both within
  // the boundary's own resolution: an occluder notch that shallow leaves no
  // evidence that anything occludes. Both floors are clamped to the historical
  // .94 / .91 constants so nothing that passed before is refused now.
  const double rim_band=.5*perimeter*(2.*sx+2.*sy);
  const double deficit=std::max(0.,ha-area);
  if(area/ha<std::min(.94,1.-rim_band/ha))return fail("MASK_CONCAVITY");
  for(double eps:{.01,.015,.02,.025,.03,.035,.04,.045}){
    cv::approxPolyDP(hull,quad,eps*perimeter,true);
    if(quad.size()==4)break;
    if(quad.size()<4){quad.clear();break;}
  }
  if(quad.size()!=4||!cv::isContourConvex(quad))quad.clear();
  // The mask/quad overlap of one candidate, scored exactly as the historical
  // single candidate was scored; false means it leaves the unclipped border.
  const auto score=[&](const std::vector<cv::Point>& q,double* out_iou){
    const auto roi=cv::boundingRect(q);
    if(roi.x<3||roi.y<3||roi.x+roi.width>mask.cols-3||roi.y+roi.height>mask.rows-3)return false;
    cv::Mat polygon=cv::Mat::zeros(roi.size(),CV_8UC1);
    std::vector<cv::Point> local;
    for(const auto& p:q)local.push_back(p-roi.tl());
    cv::fillConvexPoly(polygon,local,cv::Scalar(255));
    cv::Mat binary,overlap;
    cv::compare(mask(roi),0,binary,cv::CMP_GT);
    cv::bitwise_and(binary,polygon,overlap);
    const int inter=cv::countNonZero(overlap),uni=cv::countNonZero(mask)+cv::countNonZero(polygon)-inter;
    *out_iou=uni>0?double(inter)/uni:0.;
    return uni>0;
  };
  double iou=0.;
  // A quad that leaves the unclipped border is a clipped mask, not a shape to
  // re-estimate: that verdict is unchanged.
  if(quad.size()==4){
    if(!score(quad,&iou))return fail("MASK_CLIPPED");
    // Historical acceptance first: bit-identical for every mask that passes today.
    if(iou>=.91){
      if(iou_out)*iou_out=iou;
      std::vector<cv::Point2d> out;
      for(const auto& p:quad)out.emplace_back(p.x/sx,p.y/sy);
      if(reason)*reason="OK";
      return out;
    }
  }
  // Otherwise estimate the quad from the silhouette instead of accepting the
  // first polyline chunk of the hull. approxPolyDP may cut eps*perimeter off a
  // corner (13 px on a 300 px hull), and a far silhouette's corners are its
  // most rounded part, so the single candidate both mis-places the corners and
  // under-reports the overlap. Every convex quadrilateral candidate that stays
  // inside this mask is scored, and the one that explains the mask is kept.
  // The quad still has to cover the mask to within the boundary rim, so this
  // is a better estimate, not a looser shape test.
  std::vector<std::vector<cv::Point>> candidates;
  for(double eps:{.01,.015,.02,.025,.03,.035,.04,.045}){
    std::vector<cv::Point> c;
    cv::approxPolyDP(hull,c,eps*perimeter,true);
    if(c.size()==4&&cv::isContourConvex(c))candidates.push_back(c);
  }
  {
    cv::Point2f corner[4];
    cv::minAreaRect(hull).points(corner);
    std::vector<cv::Point> c;
    for(int i=0;i<4;++i)
      c.emplace_back(int(std::lround(corner[i].x)),int(std::lround(corner[i].y)));
    if(cv::isContourConvex(c))candidates.push_back(c);
  }
  double best_iou=iou;
  std::vector<cv::Point> best=quad;
  for(const auto& c:candidates){
    double c_iou=0.;
    if(!score(c,&c_iou))continue;
    if(c_iou>best_iou){best_iou=c_iou;best=c;}
  }
  if(iou_out)*iou_out=best_iou;
  if(best.empty())return fail("MASK_QUAD_FAIL");
  if(best_iou<std::min(.91,1.-(rim_band+deficit)/area))return fail("MASK_IOU");
  std::vector<cv::Point2d> out;
  for(const auto& p:best)out.emplace_back(p.x/sx,p.y/sy);
  if(reason)*reason="OK_BOUNDARY_RIM";
  return out;
}

// Recover a square in metric plane coordinates, never an image-space
// bounding rectangle. Retain the independent mask IoU and depth gates.
inline std::vector<cv::Point2d> previewRectifiedMaskQuad(const MeasuredCuboid& m,
    const cv::Mat& mask,double sx,double sy,const cv::Mat& K,const cv::Mat& D,
    double plane_rms_limit=.006,double* iou_out=nullptr){
  if(iou_out)*iou_out=-1.;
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
  if(rect.size.width<.15||rect.size.height<.15||rect.size.width>.40||rect.size.height>.40)return {};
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
  const double iou=total>0?double(both)/total:0.;
  if(iou_out)*iou_out=iou;
  return total>0&&iou>=.91?out:std::vector<cv::Point2d>{};
}

// Overlap of one convex polygon with a whole mask, in the mask's own pixels.
// The polygon may leave the mask: both are placed on the union canvas, so a
// hypothesis that is too large is scored down instead of scoring nothing (a
// vanished score leaves the search with no direction to move in).
inline double maskPolygonIou(const cv::Mat& mask,const std::vector<cv::Point>& poly){
  if(poly.size()<3||mask.empty()||mask.type()!=CV_8UC1)return 0.;
  const cv::Rect canvas=cv::boundingRect(poly)|cv::Rect(0,0,mask.cols,mask.rows);
  cv::Mat polygon=cv::Mat::zeros(canvas.size(),CV_8UC1),binary=cv::Mat::zeros(canvas.size(),CV_8UC1);
  std::vector<cv::Point> local;
  for(const auto& p:poly)local.push_back(p-canvas.tl());
  cv::fillConvexPoly(polygon,local,cv::Scalar(255));
  cv::compare(mask,0,binary(cv::Rect(-canvas.x,-canvas.y,mask.cols,mask.rows)),cv::CMP_GT);
  cv::Mat overlap;
  cv::bitwise_and(binary,polygon,overlap);
  const int inter=cv::countNonZero(overlap),
    uni=cv::countNonZero(binary)+cv::countNonZero(polygon)-inter;
  return uni>0?double(inter)/uni:0.;
}

// A far Seg silhouette is the projection of a BLOCK, not of its front face: at
// 3 m a 0.35 m blade whose own side and top faces are visible projects to
// 0.407 x 0.384 m on its measured front plane (0.35*(cos+sin) at ~10 deg yaw),
// and the projection of the back face is scaled by (z+edge)/z about the optical
// axis. So the mask boundary cannot be intersected with the plane and read as a
// square: the quad it yields is neither a parallelogram nor the face, which is
// why the recorded far blades stop at ORTHO, SIDE_SUPPORT or CAD_FIT even when
// the plane is sound (rms 10-14 mm at a 24 mm band, 358-424 inliers).
// The measurement below inverts the projection instead: a square of MEASURED
// edge, at a measured in-plane position and yaw, extruded by its own edge away
// from the camera, whose projected silhouette explains the mask. The four
// front-face corners it returns are then handed to the unchanged layer gates
// (plane residual, orthogonality, size, four-side/interior/corner support, CAD
// coverage), so nothing is verified on the strength of the fit alone.
struct FarSilhouetteSquare {
  bool ok=false;
  // Front-face corners on the measured plane, in the caller's pixel frame.
  std::vector<cv::Point2d> quad;
  double edge_m=0.,centre_a=0.,centre_b=0.,yaw_rad=0.;
  double mask_iou=0.,iou_floor=0.;
  std::string reason="NOT_ATTEMPTED";
};
inline FarSilhouetteSquare fitFarSilhouetteSquare(const MeasuredCuboid& m,
    const cv::Mat& mask,const cv::Mat& K,const cv::Mat& D,
    double band,double rms_limit,double sx=1.,double sy=1.){
  FarSilhouetteSquare out;
  if(!m.single_face||mask.empty()||mask.type()!=CV_8UC1||K.empty()||!(sx>0.)||!(sy>0.))
    {out.reason="MASK_INVALID";return out;}
  const auto& plane=*m.single_face;
  if(std::abs(plane.normal.z())<.45||!std::isfinite(plane.rmse)||plane.rmse>rms_limit)
    {out.reason="PLANE";return out;}
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(mask.clone(),contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE);
  if(contours.empty()){out.reason="MASK_EMPTY";return out;}
  const auto& c=*std::max_element(contours.begin(),contours.end(),[](const auto& a,const auto& b){
    return cv::contourArea(a)<cv::contourArea(b);});
  const double area=cv::contourArea(c);
  if(area<400.||c.size()<4){out.reason="MASK_AREA";return out;}
  // The prediction is compared with a boundary that is only resolved to two
  // pixels, and the square being scored was itself measured from that same
  // boundary, so each side of the comparison may be off by the rim band
  // (rangeBoundaryRim is that 2-px rim in metres). Two bands is the whole
  // allowance; clamped to the historical .91 so a large near mask, where the
  // band is a fraction of a percent, keeps the unchanged constant.
  const double perimeter=cv::arcLength(c,true);
  const double rim_band=.5*perimeter*(2.*sx+2.*sy);
  out.iou_floor=std::clamp(1.-2.*rim_band/std::max(area,1.),0.,.91);
  const Eigen::Vector3d n=plane.normal.normalized(),
    u=n.unitOrthogonal(),v=n.cross(u).normalized();
  // The plane point on the optical axis: the projection of the face behind the
  // front one is scaled about the camera, so the search is parameterised from
  // this point and the square centre is measured from it.
  const Eigen::Vector3d pivot(0.,0.,-plane.offset/n.z());
  // Predicted mask silhouette of one square hypothesis. Positive signed
  // distance is away from the camera, so the block extends by +edge along n
  // behind its front face; its silhouette is the hull of the eight vertices.
  std::vector<cv::Point> hull;
  const auto score=[&](double a,double b,double yaw,double e){
    const Eigen::Vector3d ex=std::cos(yaw)*u+std::sin(yaw)*v,
      ey=-std::sin(yaw)*u+std::cos(yaw)*v;
    const Eigen::Vector3d centre=pivot+a*u+b*v;
    const double h=e*.5;
    std::vector<cv::Point3d> xyz;
    xyz.reserve(8);
    for(int i=0;i<4;++i){
      const double sa=(i==0||i==3)?-1.:1.,sb=(i<2)?-1.:1.;
      const Eigen::Vector3d p=centre+ex*(h*sa)+ey*(h*sb);
      if(!p.allFinite())return 0.;
      xyz.emplace_back(p.x(),p.y(),p.z());
      const Eigen::Vector3d q=p+n*e;
      xyz.emplace_back(q.x(),q.y(),q.z());
    }
    std::vector<cv::Point2d> projected;
    cv::projectPoints(xyz,cv::Vec3d(),cv::Vec3d(),K,D,projected);
    std::vector<cv::Point> pts;
    for(const auto& p:projected){
      if(!std::isfinite(p.x)||!std::isfinite(p.y)||
         std::abs(p.x)>1e4||std::abs(p.y)>1e4)return 0.;
      pts.emplace_back(cvRound(p.x*sx),cvRound(p.y*sy));
    }
    cv::convexHull(pts,hull);
    return maskPolygonIou(mask,hull);
  };
  // Seed from the mask's own in-plane extent: the silhouette is the front
  // square plus the projection of the face behind it, so the face is smaller
  // than the bbox and centred near it.
  std::vector<cv::Point2d> px,rays;
  for(const auto& p:c)px.emplace_back(p.x/sx,p.y/sy);
  cv::undistortPoints(px,rays,K,D);
  double a_lo=1e9,a_hi=-1e9,b_lo=1e9,b_hi=-1e9;
  for(const auto& p:rays){
    const Eigen::Vector3d ray(p.x,p.y,1.);
    const double d=n.dot(ray);
    if(std::abs(d)<.30)continue;
    const double z=-plane.offset/d;
    if(!std::isfinite(z)||z<.15||z>4.)continue;
    const Eigen::Vector3d q=ray*z-pivot;
    const double a=u.dot(q),b=v.dot(q);
    a_lo=std::min(a_lo,a);a_hi=std::max(a_hi,a);
    b_lo=std::min(b_lo,b);b_hi=std::max(b_hi,b);
  }
  if(!(a_lo<a_hi&&b_lo<b_hi)){out.reason="MASK_SPAN";return out;}
  const double a0=.5*(a_lo+a_hi),b0=.5*(b_lo+b_hi),
    span_a=a_hi-a_lo,span_b=b_hi-b_lo;
  double best=-1.,ba=a0,bb=b0,byaw=0.,be=.20;
  auto consider=[&](double a,double b,double yaw,double e){
    if(!(e>=.15&&e<=.40))return;
    const double s=score(a,b,yaw,e);
    if(s>best){best=s;ba=a;bb=b;byaw=yaw;be=e;}
  };
  // Seeds: both CAD edges, six yaws (a square repeats every 90 degrees and the
  // plane frame's own axes are oblique to the camera's) and the in-plane bbox
  // centre both as measured and scaled back by the projection of the face
  // behind it. The edge is then refined freely: it is measured, not held.
  const double axis_z=std::max(pivot.norm(),.05);
  for(const double e:{.20,.35})
    for(const double yaw:{0.,.2618,.5236,.7854,1.0472,1.3090})
      for(const double k:{1.,axis_z/(axis_z+e)})consider(a0*k,b0*k,yaw,e);
  // Pattern search: move while the silhouette agreement improves, then halve
  // the steps. One coordinate descent pass is not enough: the edge and the
  // in-plane position trade against each other, and a single pass stops on the
  // first plateau instead of on the silhouette's real best square.
  for(int round=0;round<6;++round){
    const double f=std::pow(.5,round);
    const double a_step=.10*span_a*f,b_step=.10*span_b*f,
      yaw_step=.16*f,e_step=.05*f;
    for(int pass=0;pass<3;++pass){
      const double a_=ba,b_=bb,yaw_=byaw,e_=be;
      consider(a_+a_step,b_,yaw_,e_);consider(a_-a_step,b_,yaw_,e_);
      consider(a_,b_+b_step,yaw_,e_);consider(a_,b_-b_step,yaw_,e_);
      consider(a_,b_,yaw_+yaw_step,e_);consider(a_,b_,yaw_-yaw_step,e_);
      consider(a_,b_,yaw_,e_+e_step);consider(a_,b_,yaw_,e_-e_step);
      if(a_==ba&&b_==bb&&yaw_==byaw&&e_==be)break;
    }
  }
  out.mask_iou=best;out.centre_a=ba;out.centre_b=bb;out.yaw_rad=byaw;out.edge_m=be;
  if(best<out.iou_floor){out.reason="SILHOUETTE_IOU";return out;}
  const Eigen::Vector3d ex=std::cos(byaw)*u+std::sin(byaw)*v,
    ey=-std::sin(byaw)*u+std::cos(byaw)*v;
  const Eigen::Vector3d centre=pivot+ba*u+bb*v;
  const double h=be*.5;
  std::vector<cv::Point3d> front;
  for(int i=0;i<4;++i){
    const double sa=(i==0||i==3)?-1.:1.,sb=(i<2)?-1.:1.;
    const Eigen::Vector3d p=centre+ex*(h*sa)+ey*(h*sb);
    front.emplace_back(p.x(),p.y(),p.z());
  }
  std::vector<cv::Point2d> corners;
  cv::projectPoints(front,cv::Vec3d(),cv::Vec3d(),K,D,corners);
  for(const auto& p:corners)
    if(!std::isfinite(p.x)||!std::isfinite(p.y)){out.reason="SILHOUETTE_PROJECTION";return out;}
  out.quad=corners;
  out.ok=true;
  out.reason="SILHOUETTE_SQUARE";
  return out;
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
  // Option 2: the 0.20 layer derived from a verified 0.35 base layer's top
  // plane instead of an independent face fit. A candidate with explicit
  // evidence, never a verified cube; top_reason keeps the independent failure.
  bool top_from_base=false;
  std::string top_from_base_reason="NOT_ATTEMPTED";
  std::optional<LocalCube> top_from_base_cube;
  double top_from_base_height_m=0.,top_from_base_edge_m=0.,top_from_base_ratio=0.,
         top_from_base_tolerance_m=0.,top_from_base_grazing=0.;
  // Which independent failure made the layer eligible (GRAZING / EDGE_LENGTH)
  // and, for the foreshortened trigger, the projected-silhouette forward model:
  // its pixel residual, its pixel window and the lateral centre it used.
  std::string top_from_base_trigger="--";
  double top_from_base_silhouette_px=0.,top_from_base_tolerance_px=0.;
  std::string top_from_base_hypothesis="--";
  // Which column of the supplied verified base cube was used as the vertical
  // axis for the derivation, the unit up vector itself and the gravity
  // alignment that decided it (see baseTopPlane in top_from_base_plane.hpp).
  // The far base cube's col(2) is its fitted FRONT-face normal - the depth
  // axis - so the top face is chosen by gravity alignment and recorded here
  // rather than assumed from a column index. up_axis is -1 when no base was
  // supplied or the base was refused before an axis was chosen.
  int top_from_base_up_axis=-1;
  Eigen::Vector3d top_from_base_up=Eigen::Vector3d::Zero();
  double top_from_base_up_alignment=0.,top_from_base_up_runner_up=0.;
  // The derivation's own refusal metrics, recorded for a refused attempt too:
  // the 0.20 cube's shell coverage of the layer's cloud, the fraction of that
  // cloud inside the [0, 0.20] slab above the base top plane, and the two point
  // counts. Zero when the derivation refused before measuring the cloud.
  double top_from_base_coverage=0.,top_from_base_support=0.;
  size_t top_from_base_points=0,top_from_base_in_slab=0;
  // The measured in-plane footprint extent (metres, in the base's own frame)
  // and how far it reaches past the base's top face.
  double top_from_base_a_min_m=0.,top_from_base_a_max_m=0.,
    top_from_base_b_min_m=0.,top_from_base_b_max_m=0.,
    top_from_base_overhang_m=0.;
  // The lateral centre the forward model chose, in the base's in-plane frame.
  double top_from_base_hypothesis_a_m=0.,top_from_base_hypothesis_b_m=0.;
  // Visibility-aware second attempt (topFromBaseVisibleShell): the same CAD
  // 0.20 token compared against the VISIBLE shell - the part of its surface the
  // camera can see, i.e. facing the camera and not hidden behind the verified
  // base cube - instead of against a whole cube's shell. A DISTINCT verdict:
  // top_from_base_reason keeps the in-plane/forward model's own refusal, this
  // carries the visible-shell path's, and top_from_base is true when either
  // accepts the candidate. Every number below is recorded for a refused attempt
  // too, so the verdict can be audited in metres and pixels.
  std::string top_from_base_visible_reason="NOT_ATTEMPTED";
  std::string top_from_base_visible_hypothesis="--";
  double top_from_base_visible_a_m=0.,top_from_base_visible_b_m=0.;
  // Visibility of the hypothesis for this camera (the fraction of the token's
  // projected silhouette not hidden behind the base) and how much of that
  // visible silhouette the observed mask covers.
  double top_from_base_visible_fraction=0.,top_from_base_visible_covered=0.;
  // Fraction of the depth cloud on the visible shell, and the two counts.
  double top_from_base_visible_coverage=0.;
  size_t top_from_base_visible_points=0,top_from_base_visible_on_shell=0;
  // Observed mask against the expected visible silhouette: IoU, the boundary
  // residual of the mask's own contour, its pixel window and the two areas.
  double top_from_base_visible_iou=0.,top_from_base_visible_residual_px=0.,
         top_from_base_visible_tolerance_px=0.;
  double top_from_base_visible_expected_px=0.,top_from_base_visible_observed_px=0.;
  // The occlusion line (the height above the base top plane at which the base's
  // own top edge starts hiding the token, 0 = nothing hidden at the bottom) and
  // the visible strip's own height range, plus the visible shell's in-plane
  // extents in metres.
  double top_from_base_visible_occlusion_m=0.,top_from_base_visible_strip_bottom_m=0.,
         top_from_base_visible_strip_top_m=0.;
  double top_from_base_visible_width_m=0.,top_from_base_visible_depth_m=0.;
  // Fraction of the observed mask explainable by the base's own silhouette.
  double top_from_base_visible_mask_on_base=0.;
  // One line per lateral-centre candidate tried and the verdict it reached.
  std::string top_from_base_visible_trace="--";
  double distance_m=0.,band_m=0.,rms_m=0.,inlier_fraction=0.;
  // Diagnostic only: preserve the measured IoU for both unchanged quad gates.
  double quad_iou=-1.,rectified_iou=-1.;
  // The mask-boundary quad is the projection of the whole block, not of its
  // front face. When both layers refuse it, the face is measured as the square
  // whose own projected silhouette explains the mask (fitFarSilhouetteSquare)
  // and that square is put through the same layer gates. silhouette_reason is
  // the fit verdict, *_base_reason/_top_reason the layer verdicts on it, and
  // the edge/IoU/window are kept so the measurement can be audited.
  std::string silhouette_reason="NOT_ATTEMPTED";
  std::string silhouette_base_reason="--",silhouette_top_reason="--";
  double silhouette_iou=-1.,silhouette_iou_floor=-1.,silhouette_edge_m=0.;
  // The mask-quad verdicts that a later candidate face supersedes.
  std::string mask_quad_reason="--",mask_quad_base_reason="--",mask_quad_top_reason="--";
  // Multi-frame cloud support (see far_cloud_fusion.hpp). A cloud verdict is
  // final for the frame it was measured on; when the SAME gates are re-run on
  // the fused cloud of the frames that observed this same detection and they
  // verify the 0.35 base, that is recorded here as a distinct evidence class.
  // SINGLE is every pre-existing path, byte for byte. The fused cube is still
  // a measured cube with CadSizeStatus::NOT_MEASURED, never inferred.
  std::string cloud_evidence="SINGLE";
  // The single-frame 350 verdict that the fused evidence superseded.
  std::string single_base_reason="--";
  // Fusion verdict (OK_MULTI_FRAME or the TRACK_* / FUSION_* refusal) and the
  // fused layer's own gate verdict, kept so a reader can audit both.
  std::string fusion_reason="NOT_ATTEMPTED",fused_base_reason="--";
  int fused_frames=0;
  size_t fused_points=0;
  double fused_span_ms=0.,fused_offset_m=0.,fused_agreement=0.,fused_coverage=0.;
  std::string fused_sequences="--";
  // T1 telemetry only. Input is the already mask-filtered sampled cloud.
  size_t mask_cloud_points=0,plane_hits=0;
  bool plane_hits_available=false;
};
inline FarMaskCubeResult previewFarMaskCube(
    const std::vector<Eigen::Vector3d>& cloud,const cv::Mat& native_mask,
    const cv::Mat& K,const cv::Mat& D,const cv::Rect& roi,bool reject_top,
    const LocalCube* verified_base=nullptr,const FarCloudFusion* fusion=nullptr){
  FarMaskCubeResult out;
  // Fusion evidence is reported even when the single-frame gates already
  // decided, so the record shows which cloud the verdict came from.
  if(fusion){
    out.fusion_reason=fusion->reason;
    out.fused_frames=fusion->frames;
    out.fused_points=fusion->fused_points;
    out.fused_span_ms=fusion->span_ms;
    out.fused_offset_m=fusion->offset_max_m;
    out.fused_agreement=fusion->agreement_mean;
    out.fused_sequences=fusion->sequences;
  }
  out.mask_cloud_points=cloud.size();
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
  auto quad=previewFrontMaskQuad(mask,1.,1.,&out.quad_reason,&out.quad_iou);
  if(quad.empty()&&out.quad_reason!="MASK_CLIPPED"){
    quad=previewRectifiedMaskQuad(m,mask,1.,1.,localK,D,rms_limit,&out.rectified_iou);
    if(!quad.empty())out.quad_reason="RECTIFIED_OK";
  }
  // Each size is tested independently against the SAME observed rays. Every
  // candidate quad below ends in these same gates: a better boundary estimate
  // only gets a face in front of the plane residual, orthogonality, size,
  // four-side/interior/corner support, CAD coverage and the side/coast rules.
  FaceOutline faced;
  std::optional<LocalCube> base,top;
  bool verified=false;
  // A re-estimated face may only be tried for a layer whose own verdict was
  // about the outline (see outline_only below); a layer refused for its CLOUD
  // is not retried at all.
  const auto try_quad=[&](const std::vector<cv::Point2d>& q,bool deconvolved,
      std::string& br,std::string& tr,bool allow_base=true,bool allow_top=true){
    br.clear();tr.clear();
    FaceOutline outline;
    std::optional<LocalCube> b=allow_base?
      previewFrontQuadCube(m,cloud,.35,q,localK,D,true,
        &br,rms_limit,out.band_m,&outline,deconvolved):std::nullopt;
    if(!allow_base)br="NOT_REESTIMATED";
    std::optional<LocalCube> t=(reject_top||!allow_top)?std::optional<LocalCube>{}:
      previewFrontQuadCube(m,cloud,.20,q,localK,D,true,&tr,rms_limit,out.band_m,&outline,
        deconvolved);
    if(reject_top)tr="SIZE_VETO";
    else if(!allow_top)tr="NOT_REESTIMATED";
    if(bool(b)==bool(t))return false;     // both or neither: no size is claimed
    base=b;top=t;verified=true;faced=outline;
    return true;
  };
  if(!quad.empty())try_quad(quad,false,out.base_reason,out.top_reason);
  // Which verdicts may a better FACE ESTIMATE overturn? Only the ones about the
  // outline itself: its shape (ORTHO), its size (EDGE_LENGTH) and its clipped
  // border. A verdict about the CLOUD - the CAD shell coverage, the plane
  // residual and support, the size dominance, the grazing angles - says the
  // measured points do not support a cube there, and no better quad may
  // override that. So the two re-estimations below are reachable only when the
  // mask quad was refused for its own outline.
  const auto outline_only=[&](const std::string& r){
    return r=="EDGE_LENGTH"||r=="ORTHO"||r=="MASK_CLIPPED"||r=="--";
  };
  const bool redo_base=outline_only(out.base_reason),
    redo_top=!reject_top&&outline_only(out.top_reason);
  const bool may_reestimate=redo_base||redo_top;
  // The mask-boundary quad can be a sound boundary and still fail as a face
  // silhouette; the metric plane rectangle is an independent estimate of the
  // same face, so it is retried rather than skipped once a quad exists. Its
  // verdict is kept separately so the evidence says which face was measured.
  if(!verified&&may_reestimate&&!quad.empty()){
    double rect_iou=-1.;
    const auto rect=previewRectifiedMaskQuad(m,mask,1.,1.,localK,D,rms_limit,&rect_iou);
    out.rectified_iou=rect_iou;
    if(!rect.empty()){
      std::string rect_base,rect_top;
      if(try_quad(rect,false,rect_base,rect_top,redo_base,redo_top)){
        out.mask_quad_reason=out.quad_reason;
        out.mask_quad_base_reason=out.base_reason;
        out.mask_quad_top_reason=out.top_reason;
        out.quad_reason="RECTIFIED_OK";
        out.base_reason=rect_base;
        out.top_reason=rect_top;
      }
    }
  }
  // A far Seg silhouette is the projection of the BLOCK, so the quad cut from
  // it is not the front face and can be neither a parallelogram nor a square
  // even when the plane is sound - it may not even be extractable as a quad.
  // Measure the face directly by inverting that projection, and put the
  // measured square through the same gates.
  if(!verified&&may_reestimate){
    const auto fit=fitFarSilhouetteSquare(m,mask,localK,D,out.band_m,rms_limit);
    out.silhouette_reason=fit.reason;
    out.silhouette_iou=fit.mask_iou;
    out.silhouette_iou_floor=fit.iou_floor;
    out.silhouette_edge_m=fit.edge_m;
    if(fit.ok){
      if(try_quad(fit.quad,true,out.silhouette_base_reason,out.silhouette_top_reason,
          redo_base,redo_top)){
        out.mask_quad_reason=out.quad_reason;
        out.mask_quad_base_reason=out.base_reason;
        out.mask_quad_top_reason=out.top_reason;
        out.quad_reason="SILHOUETTE_SQUARE";
        out.base_reason=base?"OK_SILHOUETTE_SQUARE":out.silhouette_base_reason;
        out.top_reason=top?"OK_SILHOUETTE_SQUARE":out.silhouette_top_reason;
      }
    }
  }
  // No face at all: keep the first blocker as the reason, as before.
  if(!verified&&quad.empty()){out.reason=out.quad_reason;return out;}
  // Option 2, 0.20 layer only: a nearly horizontal head camera makes the
  // token's top face grazing, so its independent fit is refused for exactly
  // that reason. When a verified 0.35 base layer is supplied, derive the
  // 0.20 cube from the base's top plane instead, keeping the CAD edge, ratio,
  // support and coverage gates and keeping the independent failure on record.
  // A foreshortened quad (EDGE_LENGTH) is the trigger the recorded sessions
  // actually produce, and is accepted only through the projected-silhouette
  // forward model of topFromBasePlane.
  if(verified_base&&out.top_reason!="OK")
    {
      const auto derived=topFromBasePlane(*verified_base,.20,out.top_reason.c_str(),
        cloud,quad,localK,D,out.band_m);
      out.top_from_base_reason=derived.reason;
      out.top_from_base_trigger=derived.trigger;
      out.top_from_base_silhouette_px=derived.silhouette_px;
      out.top_from_base_tolerance_px=derived.silhouette_tolerance_px;
      out.top_from_base_hypothesis=derived.hypothesis;
      // Recorded even when the derivation was refused, so the evidence shows
      // which base face was called the top and how strongly gravity chose it.
      out.top_from_base_up_axis=derived.up_axis;
      out.top_from_base_up=derived.up;
      out.top_from_base_up_alignment=derived.up_alignment;
      out.top_from_base_up_runner_up=derived.up_runner_up;
      // The measured refusal metrics are forwarded whether the derivation was
      // accepted or refused: a verdict that cannot be audited is not evidence.
      // They are zero only when the derivation refused before measuring the
      // cloud (an ineligible trigger, base or point count).
      out.top_from_base_height_m=derived.height_m;
      out.top_from_base_edge_m=.5*(derived.edge_a_m+derived.edge_b_m);
      out.top_from_base_ratio=derived.ratio;
      out.top_from_base_tolerance_m=derived.tolerance_m;
      out.top_from_base_grazing=derived.grazing;
      out.top_from_base_coverage=derived.coverage;
      out.top_from_base_support=derived.support;
      out.top_from_base_points=derived.points;
      out.top_from_base_in_slab=derived.in_slab;
      out.top_from_base_a_min_m=derived.a_min_m;
      out.top_from_base_a_max_m=derived.a_max_m;
      out.top_from_base_b_min_m=derived.b_min_m;
      out.top_from_base_b_max_m=derived.b_max_m;
      out.top_from_base_overhang_m=derived.footprint_overhang_m;
      out.top_from_base_hypothesis_a_m=derived.hypothesis_a_m;
      out.top_from_base_hypothesis_b_m=derived.hypothesis_b_m;
      if(derived.available){
        out.top_from_base=true;
        out.top_from_base_cube=derived.cube;
      }
    }
  // Visibility-aware second attempt. The in-plane derivation compares the layer
  // with the shell of a WHOLE 0.20 cube; the recorded far class-2 masks are not
  // that shell (they measure 0.21-0.25 m across but only 0.096-0.154 m of the
  // token's 0.20 m height, so its shell coverage is 0.000-0.007), so the second
  // path compares them with the part of the token the camera can actually see.
  // Reached only when a verified 0.35 base was supplied, the layer is the 0.20
  // layer, and the in-plane derivation refused for a verdict about the cloud or
  // the outline - never to overturn a verified cube or a base refusal.
  if(verified_base&&!out.top_from_base&&
     (out.top_from_base_reason=="CAD_COVERAGE"||out.top_from_base_reason=="OFF_BASE"||
      out.top_from_base_reason=="SILHOUETTE_RESIDUAL"||
      out.top_from_base_reason=="FOOTPRINT_TOO_LARGE"||
      out.top_from_base_reason=="CAD_RATIO"||out.top_from_base_reason=="EDGE_LENGTH")){
    const auto visible=topFromBaseVisibleShell(*verified_base,.20,cloud,quad,mask,
      localK,D,out.band_m);
    out.top_from_base_visible_reason=visible.visible_reason;
    out.top_from_base_visible_hypothesis=visible.visible_hypothesis;
    out.top_from_base_visible_a_m=visible.visible_a_m;
    out.top_from_base_visible_b_m=visible.visible_b_m;
    out.top_from_base_visible_fraction=visible.visible_fraction;
    out.top_from_base_visible_covered=visible.visible_covered_fraction;
    out.top_from_base_visible_coverage=visible.visible_shell_coverage;
    out.top_from_base_visible_points=visible.visible_points;
    out.top_from_base_visible_on_shell=visible.visible_on_shell;
    out.top_from_base_visible_iou=visible.visible_silhouette_iou;
    out.top_from_base_visible_residual_px=visible.visible_residual_px;
    out.top_from_base_visible_tolerance_px=visible.visible_tolerance_px;
    out.top_from_base_visible_expected_px=visible.visible_expected_px;
    out.top_from_base_visible_observed_px=visible.visible_observed_px;
    out.top_from_base_visible_occlusion_m=visible.visible_occlusion_height_m;
    out.top_from_base_visible_strip_bottom_m=visible.visible_strip_bottom_m;
    out.top_from_base_visible_strip_top_m=visible.visible_strip_top_m;
    out.top_from_base_visible_width_m=visible.visible_width_m;
    out.top_from_base_visible_depth_m=visible.visible_depth_m;
    out.top_from_base_visible_mask_on_base=visible.visible_mask_on_base;
    out.top_from_base_visible_trace=visible.visible_trace;
    if(visible.available){
      out.top_from_base=true;
      out.top_from_base_cube=visible.cube;
    }
  }
  // Multi-frame cloud support. The 350 layer may be refused for two entirely
  // different reasons: the face OUTLINE it measured (EDGE_LENGTH, ORTHO,
  // MASK_CLIPPED) or the CLOUD under it (coverage, side/interior/corner
  // support, CAD shell). Only the second kind is a statement about depth noise,
  // and at 2.6-3.1 m the noise (sigma 24-40 mm) is larger than the 24 mm band
  // the shell test is derived from, so the 0.78 coverage gate measures the
  // sensor rather than the geometry. When the current frame is refused on such
  // a cloud verdict and the caller supplies the fused cloud of the frames that
  // observed this same detection, the SAME verifier is re-run on that cloud -
  // same mask, same quad, same band, same 0.78 shell, same 4-of-5 side bins,
  // same CAD size window - and only the 0.35 base layer may be verified there.
  // The single-frame verdicts stay on record. A fused cube is a measured cube.
  const auto cloud_verdict=[](const std::string& r){
    return r=="PLANE_SUPPORT_LOW"||r=="CLOUD_COVERAGE"||r=="MASK_DOMINANCE"||
      r=="INTERIOR_SUPPORT"||r=="SIDE_SUPPORT"||r=="CORNER_SUPPORT"||r=="CAD_FIT";
  };
  if(fusion&&fusion->usable&&!base&&!top&&
     (cloud_verdict(out.base_reason)||cloud_verdict(out.silhouette_base_reason))){
    const auto fused=previewFarMaskCube(fusion->cloud,native_mask,K,D,roi,reject_top,
      nullptr,nullptr);
    out.fused_base_reason=fused.base_reason;
    out.fused_coverage=fused.cube?fused.cube->coverage:0.;
    if(fused.cube&&(fused.base_reason=="OK"||fused.base_reason=="OK_SILHOUETTE_SQUARE")&&
       !fused.cube->inferred&&std::abs(fused.cube->edge-.35)<=.001){
      out.single_base_reason=out.base_reason;
      base=fused.cube;
      out.base_reason="OK_MULTI_FRAME";
      out.cloud_evidence="MULTI_FRAME";
    }
  }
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
