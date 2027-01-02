#pragma once
#include <nvwa_common/preview_front_face.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <cmath>
#include <algorithm>
#include <array>
#include <optional>

namespace nvwa::b132 {
struct SurfaceRefit {
  std::optional<LocalCube> cube;
  const char* reason = "NOT_ATTEMPTED";
  double coverage = 0, material = 0;
  double iou = 0, support = 0, median_error_m = -1;
  int held = 0, tiles = 0;
};

// Called after previewFarMaskCube. Never reinterpret an ambiguous size, a
// split/stack, a top candidate or a failed plane as an observed 350 mm block.
inline bool canRefitSurface(const FarMaskCubeResult& f, int cls, double score,
                            bool raw, bool rejects_top) {
  if (!raw || !rejects_top || (cls != 0 && cls != 1) || !(score >= .55) ||
      f.cube || !f.cells.empty() || f.top_from_base_cube ||
      !(f.distance_m >= 1.5 && f.distance_m <= 3.5)) return false;
  return f.reason == "MASK_CONCAVITY" || f.reason == "MASK_IOU" ||
         f.reason == "MASK_QUAD_FAIL" ||
         (f.reason == "NO_VERIFIED_SQUARE" &&
          (f.base_reason == "EDGE_LENGTH" || f.base_reason == "ORTHO" ||
           f.base_reason == "SIDE_SUPPORT"));
}

namespace surface_detail {
using V = Eigen::Vector3d;
using R = Eigen::Matrix3d;
constexpr double half = .175;
struct Model { V t; R r; };
inline std::array<V,8> corners(const Model& m) {
  std::array<V,8> result;
  for (int i=0; i<8; ++i)
    result[i] = m.t + m.r * V(i&1 ? half : -half, i&2 ? half : -half, i&4 ? half : -half);
  return result;
}

// Entry depth, not nearest arbitrary face. A point on the back of the box
// cannot validate a solid cube between the sensor and that point.
inline double entry(const V& p, const V& center, const R& axes) {
  const V ray = axes.transpose()*p / p.z();
  double near = 0, far = 10;
  for (int i=0; i<3; ++i) {
    if (std::abs(ray[i]) < 1e-9) {
      if (std::abs(center[i]) > half) return -1;
      continue;
    }
    double a=(center[i]-half)/ray[i], b=(center[i]+half)/ray[i];
    near=std::max(near,std::min(a,b));
    far=std::min(far,std::max(a,b));
  }
  return near <= far ? near : -1;
}
struct Direction { double x,y,extent; };
using Outline = std::array<Direction,16>;

// Fixed-size normal equations with Huber weights. Axis perturbations are in
// camera coordinates about the cube center. No change to the nominal edge.
struct System {
  cv::Matx<double,6,6> h=cv::Matx<double,6,6>::zeros();
  double b[6]{}, cost=0;
  void add(const V& dt, const V& dr, double e, double weight, double band) {
    const double j[6]={dt.x(),dt.y(),dt.z(),dr.x(),dr.y(),dr.z()};
    const double a=std::abs(e);
    cost += weight*(a<=band ? e*e : band*(2*a-band));
    if (a>band) weight*=band/a;
    for (int i=0;i<6;++i) {
      b[i]-=weight*j[i]*e;
      for (int k=0;k<=i;++k) h(i,k)+=weight*j[i]*j[k];
    }
  }
  void update(Model& m) {
    for (int i=0;i<6;++i) h(i,i)+= i<3 ? .005 : .0008;
    for (int i=0;i<6;++i) for (int k=0;k<i;++k) h(k,i)=h(i,k);
    cv::Vec<double,6> step;
    if (!cv::solve(h,cv::Vec<double,6>(b),step,cv::DECOMP_CHOLESKY)) return;
    V dt(step[0],step[1],step[2]), dr(step[3],step[4],step[5]);
    m.t += dt/std::max(1.,dt.norm()/.04);
    if (dr.norm()>1e-9)
      m.r = Eigen::AngleAxisd(std::min(.10,dr.norm()),dr.normalized())*m.r;
  }
};
inline System linearize(const Model& m, const std::vector<V>& fit, const Outline& outline, const V& up) {
  System sys;
  const V center=m.r.transpose()*m.t;
  for (const V& p:fit) {
    const V q=m.r.transpose()*(p-m.t);
    int face=-1;
    double residual=-1e6, sign=0;
    for (int a=0;a<3;++a) {
      if (std::abs(center[a]) <= half) continue;
      double s=center[a]>0 ? -1. : 1.;
      double e=s*q[a]-half;
      if (e>residual) {residual=e; face=a; sign=s;}
    }
    if (face>=0 && std::abs(residual)<.14) {
      V n=sign*m.r.col(face);
      sys.add(-n,n.cross(p-m.t),residual,1./fit.size(),.016);
    } else sys.cost+=.004/fit.size();
  }
  // Gravity may be the nominal optical vertical. Use it as a soft tilt prior.
  const V delta=up.cross(m.r.col(2));
  for (int a=0;a<3;++a)
    sys.add(V::Zero(),V::Unit(a)-up[a]*up,delta[a],.0025,.35);
  const auto v=corners(m);
  for (const auto& d:outline) {
    int best=0;
    double mx=-1e6;
    for (int i=0;i<8;++i) {
      double proj=(d.x*v[i].x()+d.y*v[i].y())/v[i].z();
      if (proj>mx) {best=i; mx=proj;}
    }
    V n=V(d.x,d.y,-mx)*(m.t.z()/v[best].z());
    sys.add(n,(v[best]-m.t).cross(n),(mx-d.extent)*m.t.z(),.29/outline.size(),.016);
  }
  return sys;
}
}  // namespace surface_detail

// The caller supplies only current, calibrated samples from this instance.
// Every third sample is excluded from seeding and optimization. Validation
// below tests the withheld rays across the mask, including silhouette misses.
inline SurfaceRefit refitBaseSurface(const std::vector<Eigen::Vector3d>& points,
    const cv::Mat& mask, const cv::Mat& K, const cv::Mat& D, cv::Rect roi,
    const Eigen::Vector3d& up, const cv::Mat& color, bool rgb,
    int cls, const cv::Mat& depth) {
  using namespace surface_detail;
  SurfaceRefit out;
  auto fail=[&](const char* why){out.reason=why; return out;};
  if ((cls!=0 && cls!=1) || color.type()!=CV_8UC3 || color.size()!=mask.size() ||
      (depth.type()!=CV_16UC1 && depth.type()!=CV_32FC1) || depth.size()!=mask.size() ||
      points.size()<150 || points.size()>1600 || mask.empty() || mask.type()!=CV_8UC1 ||
      roi.width<10 || roi.height<10 || roi.width>640 || roi.height>640 || (roi & cv::Rect({},mask.size()))!=roi ||
      K.type()!=CV_64F || K.rows!=3 || K.cols!=3 || !cv::checkRange(K) ||
      !(K.at<double>(0,0)>0 && K.at<double>(1,1)>0) ||
      !up.allFinite() || up.norm()<.9 || up.norm()>1.1 || std::abs(up.normalized().z())>.7)
    return fail("INPUT");
  std::vector<V> train,hold;
  std::vector<double> z;
  for (size_t i=0;i<points.size();++i) {
    const auto& p=points[i];
    if (!p.allFinite() || p.z()<.15 || p.z()>4.) return fail("DEPTH");
    if (i%3==2) hold.push_back(p);
    else {train.push_back(p); z.push_back(p.z());}
  }
  out.held=int(hold.size());
  std::nth_element(z.begin(),z.begin()+z.size()/2,z.end());
  const double range=z[z.size()/2];
  if (range<1.5 || range>3.5) return fail("RANGE");
  const cv::Mat local=mask(roi);
  const auto rect=cv::boundingRect(local);
  if (rect.area()<400 || rect.x==0 || rect.y==0 ||
      rect.br().x>=roi.width || rect.br().y>=roi.height) return fail("CLIPPED");
  const int area=cv::countNonZero(local);
  if (area<.55*rect.area()) return fail("SPARSE");
  // Recheck actual color and veto coplanar background continuing on both
  // sides (e.g. a colored patch on a wall). Missing depth is never a vote.
  int colored=0,total=0;
  int neighbors[2]={},coplanar[2]={};
  auto read=[&](int y,int x)->double {
    return depth.type()==CV_16UC1 ? depth.at<uint16_t>(y,x)*.001 : depth.at<float>(y,x);
  };
  for (int y=rect.y; y<rect.br().y; y+=3) {
    const int v=roi.y+y;
    for (int x=rect.x; x<rect.br().x; x+=3) {
      if (!local.at<uint8_t>(y,x)) continue;
      const auto c=color.at<cv::Vec3b>(v,roi.x+x);
      const int channel=(cls==0)==rgb ? 0 : 2;
      const double primary=c[channel], other=std::max(c[1],c[2-channel]);
      ++total;
      if (primary>=32 && primary-other>=14 && primary>1.16*other) ++colored;
    }
    for (int side=0;side<2;++side) {
      const int dx=side?1:-1;
      const int edge=side?rect.br().x-1:rect.x;
      const int u=roi.x+edge+dx*std::max(6,rect.width/10);
      const int ix=edge-dx*(rect.width/8);
      if (u<0 || u>=depth.cols || !local.at<uint8_t>(y,ix)) continue;
      const double a=read(v,u), b=read(v,roi.x+ix);
      if (!(a>.15 && b>.15 && std::isfinite(a+b))) continue;
      ++neighbors[side];
      if (std::abs(a-b)<.050) ++coplanar[side];
    }
  }
  out.material=double(colored)/std::max(1,total);
  if (total<30 || out.material<.52) return fail("MATERIAL");
  if (neighbors[0]>=5 && neighbors[1]>=5 &&
      coplanar[0]>.75*neighbors[0] && coplanar[1]>.75*neighbors[1]) return fail("BACKGROUND");
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(local,contours,cv::RETR_EXTERNAL,cv::CHAIN_APPROX_SIMPLE,roi.tl());
  if (contours.empty()) return fail("EMPTY");
  const auto& contour=*std::max_element(contours.begin(),contours.end(),
    [](const auto& a,const auto& b){return cv::contourArea(a)<cv::contourArea(b);});
  if (cv::contourArea(contour)<.85*area) return fail("FRAGMENTS");
  std::vector<cv::Point2f> uv(contour.begin(),contour.end()), rays;
  cv::undistortPoints(uv,rays,K,D);
  Outline outline;
  for (size_t i=0;i<outline.size();++i) {
    double a=i*2*CV_PI/outline.size();
    auto& d=outline[i];
    d={std::cos(a),std::sin(a),-1e6};
    for (const auto& ray:rays) {
      if (!std::isfinite(ray.x) || !std::isfinite(ray.y)) return fail("RAY");
      d.extent=std::max(d.extent,d.x*ray.x+d.y*ray.y);
    }
  }
  const double w=(outline[0].extent+outline[8].extent)*range;
  const double h=(outline[4].extent+outline[12].extent)*range;
  if (w<.265 || w>.555 || h<.26 || h>.51) return fail("EXTENT");
  const V dir((outline[0].extent-outline[8].extent)*.5,
              (outline[4].extent-outline[12].extent)*.5,1.);
  if (train.size()>256) {
    for (size_t i=0;i<256;i++) train[i]=train[i*train.size()/256];
    train.resize(256);
  }
  const V axis=up.normalized();
  R axes;
  axes.col(0)=V::UnitZ().cross(axis).normalized();
  axes.col(1)=axis.cross(axes.col(0));
  axes.col(2)=axis;
  Model best{dir*(range+half),axes};
  double min_cost=1e6;
  // Search one period of the square. No orientation is copied from a neighbor.
  for (int i=0;i<6;++i) {
    Model m{dir*(range+half),axes*Eigen::AngleAxisd(i*CV_PI/12,V::UnitZ())};
    for (int j=0;j<6;++j) {
      auto eq=linearize(m,train,outline,axis);
      if (eq.cost<min_cost) {min_cost=eq.cost; best=m;}
      if (j!=5) eq.update(m);
    }
  }
  if (!best.t.allFinite() || !best.r.allFinite() || best.r.col(2).dot(axis)<.9659)
    return fail("TILT");
  std::vector<cv::Point3d> xyz;
  for (const auto& v:corners(best)) xyz.emplace_back(v.x(),v.y(),v.z());
  std::vector<cv::Point2d> image;
  cv::projectPoints(xyz,cv::Vec3d::all(0),cv::Vec3d::all(0),K,D,image);
  std::vector<cv::Point> pixels,hull;
  for (const auto& q:image) {
    if (!(q.x>=1 && q.x<mask.cols-1 && q.y>=1 && q.y<mask.rows-1)) return fail("BORDER");
    pixels.push_back(cv::Point(q)-roi.tl());
  }
  cv::convexHull(pixels,hull);
  // Count the whole predicted silhouette, including any spill outside the ROI.
  const cv::Rect canvas=cv::boundingRect(hull) | cv::Rect({},roi.size());
  cv::Mat pred=cv::Mat::zeros(canvas.size(),CV_8U);
  for (auto& p:hull) p-=canvas.tl();
  cv::fillConvexPoly(pred,hull,255);
  cv::Mat overlap;
  cv::bitwise_and(pred(cv::Rect(-canvas.tl(),roi.size())),local,overlap);
  const int common=cv::countNonZero(overlap);
  out.iou=double(common)/(area+cv::countNonZero(pred)-common);
  if (out.iou<.75) return fail("SILHOUETTE");
  const V c=best.r.transpose()*best.t;
  // Axial depth and normal-to-surface residuals have different units of
  // error on oblique faces. This bounded axial window is a heuristic.
  const double band=std::clamp(.012+.004*best.t.z()*best.t.z(),.022,.046);
  std::vector<double> errors;
  std::array<int,9> bins{};
  int hits=0;
  for (const auto& p:hold) {
    const double e=std::abs(entry(p,c,best.r)-p.z());
    errors.push_back(e);
    if (e>band) continue;
    int x=int(1.5+3*(p.x()/p.z()-dir.x())*range/w);
    int y=int(1.5+3*(p.y()/p.z()-dir.y())*range/h);
    if (x>=0 && x<3 && y>=0 && y<3) {++bins[3*y+x]; ++hits;}
  }
  std::nth_element(errors.begin(),errors.begin()+errors.size()/2,errors.end());
  out.median_error_m=errors[errors.size()/2];
  out.support=double(hits)/hold.size();
  out.tiles=std::count_if(bins.begin(),bins.end(),[](int n){return n>=2;});
  if (out.tiles<7 || out.support<.65 || out.median_error_m>.67*band)
    return fail("HELD_DEPTH");
  // Preserve B132's raw-cloud CAD coverage convention. The held-out ray
  // score is distinct and cannot inflate coverage for downstream gates.
  const double thickness=rangeSupportWidth(rangeDepthBand(medianDepth(points)),.018);
  int shell=0;
  for (const auto& p:points) {
    V q=best.r.transpose()*(p-best.t);
    if (std::abs(q.cwiseAbs().maxCoeff()-half)<=thickness) ++shell;
  }
  out.coverage=double(shell)/points.size();
  // A surface fit can support preview without qualifying for the existing
  // .78 strong-coverage gates. Never modify those gates or the raw fraction.
  if (out.coverage<.55) return fail("RAW_COVERAGE");
  LocalCube cube;
  cube.center=best.t; cube.axes=best.r; cube.edge=.35; cube.coverage=out.coverage;
  cube.size_status=CadSizeStatus::NOT_MEASURED;
  out.cube=cube; out.reason="VERIFIED";
  return out;
}
}  // namespace nvwa::b132
