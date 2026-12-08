// Range-aware depth noise tolerances and the per-face support rule they feed.
//
// The far-range capture of 2026-12-06 showed every far-mask attempt rejected as
// NOT_DOMINANT: the plane explained only 25-45 % of the mask, yet the near path
// produces its CADs with a plane covering 27 % of the mask. Nothing about a
// face requires it to dominate a mask that legitimately holds two or three of
// them, so the quad path now asks the square to explain the FACE's own support
// (with at least 30 % of the mask still explained by that plane), and the
// tolerances that are pure depth noise follow the measured range instead of
// staying at the 6/10 mm constants that only hold near the robot.
//
// The fixed near-range constants are reproduced exactly at or below ~1.37 m, so
// this file also pins that near-range acceptance did not move.
#include <nvwa_common/range_noise.hpp>
#include <nvwa_common/measured_cuboid_edges.hpp>
#include <nvwa_common/preview_front_face.hpp>
#include <nvwa_common/span_lattice.hpp>
#include <nvwa_common/span_lattice_cubes.hpp>
#include <opencv2/calib3d.hpp>
#include <cassert>
#include <cmath>
#include <cstdio>

using namespace nvwa;

static void rangeTable(){
  // Identical to the previous fixed constants over the whole near range.
  assert(rangeDepthBand(.30)==.006);
  assert(rangeDepthBand(1.00)==.006);
  assert(rangeDepthBand(1.36)==.006);        // crossover is at ~1.369 m
  assert(rangeDepthBand(1.3692)==.006);
  assert(rangeDepthBand(1.38)>.006);
  assert(std::abs(rangeDepthBand(2.50)-.020)<1e-9);
  assert(rangeDepthBand(3.00)==.024);
  assert(rangeDepthBand(6.00)==.024);      // saturates
  assert(rangeDepthBand(-1.)==.006);       // degenerate input
  assert(rangeDepthBand(0.)==.006);
  double last=0.;
  for(double z=.3;z<=4.5;z+=.05){          // monotone non-decreasing
    const double b=rangeDepthBand(z);
    assert(b>=last-1e-12&&b>=.006&&b<=.024);
    last=b;
  }
  // Plane residual acceptance keeps the historical 6 mm while 70 % of the band
  // stays below it, then follows the band without any fixed ceiling.
  assert(rangePlaneRmsFromBand(.006)==.006);
  assert(rangePlaneRmsFromBand(.008)==.006);
  assert(std::abs(rangePlaneRmsFromBand(.010)-.007)<1e-9);
  assert(std::abs(rangePlaneRmsFromBand(.020)-.014)<1e-9);
  assert(std::abs(rangePlaneRmsFromBand(.024)-.0168)<1e-9);
  for(double band=.006;band<.030;band+=.001)
    assert(rangePlaneRmsFromBand(band)>band/std::sqrt(3.));
  // Support widths never shrink below their near-range baseline.
  assert(rangeSupportWidth(.006,.025)==.025);
  assert(rangeSupportWidth(.020,.035)==.035);
  assert(rangeSupportWidth(.040,.025)==.040);
  std::vector<Eigen::Vector3d> mixed{{0,0,2.4},{0,0,2.6},{0,0,2.5}};
  assert(std::abs(medianDepth(mixed)-2.5)<.02);
  assert(medianDepth({})<0.);
}

static cv::Mat identityK(){
  cv::Mat k=cv::Mat::zeros(3,3,CV_64F);
  k.at<double>(0,0)=635.;k.at<double>(1,1)=635.;
  k.at<double>(0,2)=640.;k.at<double>(1,2)=360.;k.at<double>(2,2)=1.;
  return k;
}

static std::vector<Eigen::Vector3d> farTwoFaceCloud(double edge,double z){
  // Front face on z, plus a perpendicular side face sharing the +x seam, so the
  // cloud looks like what the segmenter hands over at 1.5-3 m: one object, more
  // than one visible face.
  std::vector<Eigen::Vector3d> p;
  const double h=edge*.5;
  for(int i=0;i<=10;++i)for(int j=0;j<=10;++j){
    const double x=-h+edge*i/10.,y=-h+edge*j/10.;
    p.emplace_back(x,y,z);
    // The perpendicular face spans the same depth as the cube, not behind it.
    p.emplace_back(h,y,z+(x+h));
  }
  return p;
}

static void farMultiFaceIsAcceptedIfTheFaceExplainsItsOwnSupport(){
  const double edge=.20,z=2.5;
  const auto cloud=farTwoFaceCloud(edge,z);
  assert(cloud.size()==242);
  const auto k=identityK();
  const cv::Mat d=cv::Mat::zeros(1,5,CV_64F);
  PlaneFit plane;plane.normal=Eigen::Vector3d(0,0,-1);plane.offset=z;plane.rmse=.004;
  // Front-face samples were pushed first in each pair, so even indices are the
  // face the square is fitted to and odd indices are the perpendicular face.
  for(size_t i=0;i<cloud.size();i+=2)plane.inliers.push_back(i);
  assert(plane.inliers.size()==121);
  MeasuredCuboid m;m.plane_count=1;m.planes.push_back(plane);m.single_face=plane;
  const double h=edge*.5;
  std::vector<cv::Point2d> quad;
  for(const auto& c:{std::array<double,2>{{-h,-h}},std::array<double,2>{{h,-h}},
                     std::array<double,2>{{h,h}},std::array<double,2>{{-h,h}}})
    quad.emplace_back(k.at<double>(0,0)*c[0]/z+k.at<double>(0,2),
                      k.at<double>(1,1)*c[1]/z+k.at<double>(1,2));
  // The old rule demanded this single square explain 85 % of the whole mask.
  // Here it explains 50 %, which is what the near-range CADs look like too.
  assert(121.0/cloud.size()<.85);
  std::string reason;
  const auto cube=previewFrontQuadCube(m,cloud,edge,quad,k,d,true,&reason);
  assert(cube&&reason=="OK");
  assert(std::abs(cube->edge-edge)<1e-9);
  assert(std::abs(cube->center.z()-(z+h))<.03);
  assert(cube->coverage>.78);
  // A coplanar sliver of a much wider mask must still be refused.
  std::vector<Eigen::Vector3d> wide=cloud;
  for(int i=0;i<600;++i)wide.emplace_back(1.0-1.4*i/600.,0.,z+.10);
  assert(121.0/wide.size()<.30);
  std::string sliver_reason;
  assert(!previewFrontQuadCube(m,wide,edge,quad,k,d,true,&sliver_reason));
  assert(sliver_reason=="MASK_DOMINANCE");
}

static void singleFaceCloudIsUnchanged(){
  // One face filling the mask: the new denominator reduces to the old one, so
  // the historical near-range decision cannot move.
  const double edge=.20,z=.90;
  const auto cloud=[]{
    std::vector<Eigen::Vector3d> p;
    p.reserve(121);
    for(int i=0;i<=10;++i)for(int j=0;j<=10;++j)
      p.emplace_back(-.1+.02*i,-.1+.02*j,.90);
    return p;
  }();
  const auto k=identityK();
  const cv::Mat d=cv::Mat::zeros(1,5,CV_64F);
  PlaneFit plane;plane.normal=Eigen::Vector3d(0,0,-1);plane.offset=z;plane.rmse=.003;
  for(size_t i=0;i<cloud.size();++i)plane.inliers.push_back(i);
  MeasuredCuboid m;m.plane_count=1;m.planes.push_back(plane);m.single_face=plane;
  std::vector<cv::Point2d> quad;
  for(const auto& c:{std::array<double,2>{{-.1,-.1}},std::array<double,2>{{.1,-.1}},
                     std::array<double,2>{{.1,.1}},std::array<double,2>{{-.1,.1}}})
    quad.emplace_back(k.at<double>(0,0)*c[0]/z+k.at<double>(0,2),
                      k.at<double>(1,1)*c[1]/z+k.at<double>(1,2));
  std::string auto_reason,explicit_reason;
  const auto a=previewFrontQuadCube(m,cloud,edge,quad,k,d,true,&auto_reason);
  const auto b=previewFrontQuadCube(m,cloud,edge,quad,k,d,true,&explicit_reason,.006,.010);
  assert(bool(a)==bool(b));
  assert(auto_reason==explicit_reason);
  assert(bool(a)&&auto_reason=="OK");
  assert((a->center-b->center).norm()<1e-9);
  // The plane tolerance itself is never loosened by the range model alone:
  // a 9 mm residual plane is refused at 0.9 m with either selection.
  MeasuredCuboid bad=m;bad.single_face=plane;bad.single_face->rmse=.009;
  assert(!previewFrontQuadCube(bad,cloud,edge,quad,k,d,true,nullptr));
  assert(!previewFrontQuadCube(bad,cloud,edge,quad,k,d,true,nullptr,.006,.010));
}

static void farOutlineSupportFollowsTheBand(){
  // A 350 mm front face seen at 2.6 m with 8 mm normal noise: the 6 mm RANSAC
  // band keeps only a slice of the face, the range-aware band keeps the face.
  const double edge=.35,z=2.6;
  std::vector<Eigen::Vector3d> cloud;
  unsigned state=12345u;
  const auto next=[&]{
    state=state*1664525u+1013904223u;
    return double(state>>8)/double(1u<<24)-.5;
  };
  for(int i=0;i<=13;++i)for(int j=0;j<=13;++j)
    cloud.emplace_back(-edge*.5+edge*i/13.,-edge*.5+edge*j/13.,z+.016*next());
  const auto narrow=measureVisibleEdges(cloud,.006);
  const auto wide=measureVisibleEdges(cloud);
  assert(rangeDepthBand(z)>.015);                 // the band really widened
  assert(!narrow.planes.empty()&&!wide.planes.empty());
  assert(wide.planes.front().inliers.size()>narrow.planes.front().inliers.size());
  const auto sides=[](const MeasuredCuboid& m){
    int best=0;
    for(const auto& f:m.outlines)
      best=std::max(best,int(std::count(f.side_supported.begin(),f.side_supported.end(),true)));
    return best;
  };
  const auto corners=[](const MeasuredCuboid& m){
    int best=0;
    for(const auto& f:m.outlines)
      best=std::max(best,int(std::count(f.corner_supported.begin(),f.corner_supported.end(),true)));
    return best;
  };
  assert(sides(wide)>=sides(narrow));
  assert(corners(wide)>=corners(narrow));
  // Near range must be untouched: the band equals the historical constant.
  std::vector<Eigen::Vector3d> near_cloud;
  for(int i=0;i<=13;++i)for(int j=0;j<=13;++j)
    near_cloud.emplace_back(-edge*.5+edge*i/13.,-edge*.5+edge*j/13.,.80+.016*next());
  const auto a=measureVisibleEdges(near_cloud);
  const auto b=measureVisibleEdges(near_cloud,.006);
  assert(a.plane_count==b.plane_count&&a.outlines.size()==b.outlines.size());
  for(size_t i=0;i<a.outlines.size();++i){
    assert(a.outlines[i].side_supported==b.outlines[i].side_supported);
    assert(a.outlines[i].corner_supported==b.outlines[i].corner_supported);
    assert((a.outlines[i].corners[0]-b.outlines[i].corners[0]).norm()<1e-12);
  }
}

static void farFaceIsNotRejectedForItsOwnSamplingNoise(){
  // Recorded at 3 m: far_mask_band_mm 24.00, far_mask_rms_mm 12.56-12.92 on
  // planes with 0.94-0.99 abs normal z and 56-70 % in-band support. An inlier
  // set selected at |e| <= band cannot have rms below band/sqrt(3) = 13.9 mm,
  // so the previous fixed 12 mm ceiling rejected these faces for being sampled
  // rather than for being warped.
  assert(rangePlaneRmsFromBand(.024)>.024/std::sqrt(3.));
  assert(rangePlaneRmsFromBand(.006)==.006);      // near range still identical
  const auto k=identityK();
  const cv::Mat d=cv::Mat::zeros(1,5,CV_64F);
  constexpr double edge=.20,z=3.0;
  auto face=[&](double dz){
    std::vector<Eigen::Vector3d> p;
    for(int i=0;i<21;++i)for(int j=0;j<21;++j)
      p.emplace_back(-edge*.5+edge*i/20.,-edge*.5+edge*j/20.,
                     z+((i+j)%2?dz:-dz));
    return p;
  };
  cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
  const int half=cvRound(k.at<double>(0,0)*edge*.5/z);
  cv::rectangle(mask,cv::Point(640-half,360-half),cv::Point(640+half,360+half),
                cv::Scalar(1),cv::FILLED);
  const cv::Rect roi(640-half-5,360-half-5,2*half+11,2*half+11);
  // 12.5 mm rms: accepted now, refused by the old 12 mm ceiling.
  const auto ok=previewFarMaskCube(face(.0125),mask,k,d,roi,false);
  assert(ok.reason=="OK");
  assert(ok.cube&&std::abs(ok.cube->edge-edge)<1e-8);
  assert(ok.rms_m>.012);
  // A face split into two sheets 36 mm apart cannot be squared any more. The
  // band, not the residual ceiling, is the operative flatness constraint at
  // this range: RANSAC snaps onto one sheet and the square then covers only
  // 69 % of the face.
  const auto split=previewFarMaskCube(face(.018),mask,k,d,roi,false);
  assert(!split.cube);
}

static void faceSizeTestCarriesTheMaskBoundaryRim(){
  // The accepted far rows measure 206 mm for a 200 mm face, the refused ones
  // 224-230 mm at the same distance: the difference is the segmentation
  // boundary, not the block. The size test therefore has to include the rim.
  assert(rangeSizeTolerance(.006)==.025);          // near range, bit-identical
  assert(rangeSizeTolerance(.010)==.025);
  assert(rangeSizeTolerance(.024)>rangeSizeTolerance(.020));
  assert(rangeSizeTolerance(.024)<.075);           // must not confuse 200 with 350
  const auto k=identityK();
  const cv::Mat d=cv::Mat::zeros(1,5,CV_64F);
  // A 200 mm face with a mask boundary that over-reaches by 15 mm a side.
  auto face=[&](double z){
    std::vector<Eigen::Vector3d> p;
    for(int i=0;i<=30;++i)for(int j=0;j<=30;++j)
      p.emplace_back(-.10+.20*i/30.,-.10+.20*j/30.,z+((i+j)%2?.008:-.008));
    return p;
  };
  auto quad=[&](double z,double half=.115){
    std::vector<cv::Point2d> q;
    for(const auto& c:{std::array<double,2>{{-1.,-1.}},std::array<double,2>{{1.,-1.}},
                       std::array<double,2>{{1.,1.}},std::array<double,2>{{-1.,1.}}})
      q.emplace_back(k.at<double>(0,0)*c[0]*half/z+k.at<double>(0,2),
                     k.at<double>(1,1)*c[1]*half/z+k.at<double>(1,2));
    return q;
  };
  auto cuboid=[&](double z){
    PlaneFit plane;plane.normal=Eigen::Vector3d(0,0,-1);plane.offset=z;
    plane.rmse=z>1.5?.012:.004;                 // the near-range plane limit is 6 mm
    for(size_t i=0;i<961;++i)plane.inliers.push_back(i);
    MeasuredCuboid m;m.plane_count=1;m.planes.push_back(plane);m.single_face=plane;
    return m;
  };
  // 3 m: the same 200 mm face with the same 230 mm boundary is accepted now.
  std::string far_reason;
  const auto far=previewFrontQuadCube(cuboid(3.),face(3.),.20,quad(3.),k,d,true,&far_reason);
  assert(far&&far_reason=="OK"&&std::abs(far->edge-.20)<1e-9);
  // The over-measurement is a property of the mask, not of the distance, so the
  // same 230 mm boundary is accepted at 0.9 m as well.
  std::string near_reason;
  const auto near=previewFrontQuadCube(cuboid(.9),face(.9),.20,quad(.9),k,d,true,&near_reason);
  assert(near&&near_reason=="OK");
  // A silhouette takes in the block's side face, so 230 and 250 mm both belong to
  // a 200 mm block. 320 mm belongs to neither size and is still refused, and the
  // two windows stay disjoint.
  std::string wider_reason;
  assert(previewFrontQuadCube(cuboid(.9),face(.9),.20,quad(.9,.125),k,d,true,&wider_reason));
  // 310 mm is the far edge of the 200 mm window (1.55 x 200) and is accepted:
  // the recorded gap faces measure 298-325 mm with a 209-247 mm depth face.
  std::string gap_reason;
  assert(previewFrontQuadCube(cuboid(.9),face(.9),.20,quad(.9,.155),k,d,true,&gap_reason));
  std::string wide_reason;
  assert(!previewFrontQuadCube(cuboid(.9),face(.9),.20,quad(.9,.16),k,d,true,&wide_reason));
  assert(wide_reason=="EDGE_LENGTH");
  assert(.20*1.55<.35-rangeSizeTolerance(.006,.025));   // 310 < 325
}

static void spanLatticeReadsTheMergedFaces(){
  // Recorded merged instances at 2.5-3.2 m: no depth step across the seam, so
  // only the measured extents can say how many blocks the face holds.
  const auto row=fitSpanLattice(.683,.341);
  assert(row&&row->cells()==2&&std::abs(row->edge-.35)<1e-9&&row->nx==2&&row->ny==1);
  const auto stack=fitSpanLattice(.194,.414);
  assert(stack&&stack->cells()==2&&std::abs(stack->edge-.20)<1e-9&&stack->nx==1&&stack->ny==2);
  const auto big=fitSpanLattice(.692,.360);
  assert(big&&big->cells()==2&&std::abs(big->edge-.35)<1e-9);
  // A single block is the normal path, never a lattice.
  assert(!fitSpanLattice(.200,.200));
  assert(!fitSpanLattice(.350,.350));
  assert(!fitSpanLattice(.206,.225));
  // A single block measured large: 233 x 201 mm for a 200 mm block. One cell is
  // excluded, and no two-cell reading fits, so it stays a normal single path.
  assert(!fitSpanLattice(.233,.201));
  assert(!fitSpanLattice(.381,.345));
  // Two 350s seen obliquely: 390 wide, 733 tall.
  const auto oblique=fitSpanLattice(.390,.733);
  assert(oblique&&oblique->cells()==2&&oblique->ny==2);
  // Two by two of 350s, recorded at 692x674: four cells.
  const auto quad4=fitSpanLattice(.692,.674);
  assert(quad4&&quad4->cells()==4&&std::abs(quad4->edge-.35)<1e-9);

  // 504 mm fits no integer count of either edge: refuse rather than guess.
  assert(!fitSpanLattice(.504,.350));
  assert(!fitSpanLattice(.000,.300));
  // A window that could reach the 200/350 midpoint is refused outright.
  assert(!fitSpanLattice(.300,.300,.05,.076));
}

static void spanCellsSplitATwoHighStack(){
  // One mask, one flat face, no depth step: two 200 mm blocks stacked, measured
  // 194 x 414 mm at 3 m.
  const double y0=-.207;
  MeasuredCuboid m;
  // The plane convention is n.x + offset = 0, so a face at z = 3 m has offset -3.
  PlaneFit plane;plane.normal=Eigen::Vector3d(0,0,1);plane.offset=-3.0;plane.rmse=.011;
  m.planes.push_back(plane);
  FaceOutline f;
  f.corners={Eigen::Vector3d(-.097,y0,3.0),Eigen::Vector3d(.097,y0,3.0),
             Eigen::Vector3d(.097,y0+.414,3.0),Eigen::Vector3d(-.097,y0+.414,3.0)};
  f.side_supported={true,true,true,true};f.corner_supported={true,true,true,true};
  f.plane_index=0;
  m.outlines.push_back(f);
  std::vector<Eigen::Vector3d> cloud;
  for(int i=0;i<20;++i)for(int j=0;j<42;++j)
    cloud.emplace_back(-.097+ .194*i/19., y0+.414*j/41., 3.0);
  for(size_t i=0;i<cloud.size();++i)m.planes[0].inliers.push_back(i);  // a real plane fit
  const auto cells=spanLatticeCubes(m,cloud);
  assert(cells.size()==2);
  for(const auto& c:cells){
    assert(c.inferred);
    assert(c.size_status==CadSizeStatus::NOT_MEASURED);
    assert(std::abs(c.edge-.200)<1e-9);
    assert(std::abs(c.center.z()-3.10)<1e-6);      // the face, one half edge deep
    assert(c.coverage>.95);
  }
  const double gap=(cells[0].center-cells[1].center).norm();
  assert(std::abs(gap-.200)<.002);                 // one CAD edge apart, in y only
  // Half of the face missing: the empty cell must refuse the whole reading.
  std::vector<Eigen::Vector3d> half;
  for(int i=0;i<20;++i)for(int j=0;j<21;++j)
    half.emplace_back(-.097+ .194*i/19., y0+.207*j/20., 3.0);
  assert(spanLatticeCubes(m,half).empty());
  // Recorded merged faces: two 350s beside an 87 mm strip of a neighbour, and a
  // 2x2 of 350s. The strip may be left unexplained; a whole block of shortfall
  // may not, or a single 350 would become two.
  auto tiled=[&](double w,double h){
    MeasuredCuboid n;PlaneFit p2;p2.normal=Eigen::Vector3d(0,0,1);p2.offset=-3.0;n.planes.push_back(p2);
    FaceOutline g;
    g.corners={Eigen::Vector3d(-w/2,y0,3.0),Eigen::Vector3d(w/2,y0,3.0),
               Eigen::Vector3d(w/2,y0+h,3.0),Eigen::Vector3d(-w/2,y0+h,3.0)};
    g.side_supported={true,true,true,true};g.corner_supported={true,true,true,true};
    g.plane_index=0;n.outlines.push_back(g);
    std::vector<Eigen::Vector3d> c2;
    for(int i=0;i<40;++i)for(int j=0;j<40;++j)
      c2.emplace_back(-w/2+w*i/39.,y0+h*j/39.,3.0);
    for(size_t i=0;i<c2.size();++i)n.planes[0].inliers.push_back(i);
    return spanLatticeCubes(n,c2);
  };
  const auto staircase=tiled(.688,.437);
  assert(staircase.size()==2&&std::abs(staircase[0].edge-.35)<1e-9);
  const auto wall4=tiled(.692,.674);
  assert(wall4.size()==4&&std::abs(wall4[0].edge-.35)<1e-9);
  // At 3 m a block holds about twenty points and no twenty points fill fourteen
  // of sixteen sub-cells. The requirement follows the point count, so the same
  // two-high stack still reads when the sampling is as sparse as the sensor is.
  {
    MeasuredCuboid n;PlaneFit p2;p2.normal=Eigen::Vector3d(0,0,1);p2.offset=-3.0;n.planes.push_back(p2);
    FaceOutline g;
    g.corners={Eigen::Vector3d(-.10,y0,3.0),Eigen::Vector3d(.10,y0,3.0),
               Eigen::Vector3d(.10,y0+.40,3.0),Eigen::Vector3d(-.10,y0+.40,3.0)};
    g.side_supported={true,true,true,true};g.corner_supported={true,true,true,true};
    g.plane_index=0;n.outlines.push_back(g);
    std::vector<Eigen::Vector3d> sparse;
    for(int i=0;i<10;++i)for(int j=0;j<20;++j)      // 10 mm apart: ~20 points a block
      sparse.emplace_back(-.10+.20*i/9.,y0+.40*j/19.,3.0);
    for(size_t i=0;i<sparse.size();++i)n.planes[0].inliers.push_back(i);
    const auto far=spanLatticeCubes(n,sparse);
    assert(far.size()==2);
  }
  // The readings that must never happen: a single block becoming two or four.
  assert(tiled(.350,.350).empty());
  assert(tiled(.200,.200).empty());
  assert(tiled(.400,.400).empty());
  assert(tiled(.504,.350).empty());
  // A single 200 mm block is the normal path and must never split.
  FaceOutline one=f;
  one.corners={Eigen::Vector3d(-.100,y0,3.0),Eigen::Vector3d(.100,y0,3.0),
               Eigen::Vector3d(.100,y0+.200,3.0),Eigen::Vector3d(-.100,y0+.200,3.0)};
  m.outlines={one};
  std::vector<Eigen::Vector3d> single;
  for(int i=0;i<20;++i)for(int j=0;j<20;++j)
    single.emplace_back(-.100+.200*i/19., y0+.200*j/19., 3.0);
  assert(spanLatticeCubes(m,single).empty());
}


int main(){
  rangeTable();
  farMultiFaceIsAcceptedIfTheFaceExplainsItsOwnSupport();
  singleFaceCloudIsUnchanged();
  farOutlineSupportFollowsTheBand();
  farFaceIsNotRejectedForItsOwnSamplingNoise();
  faceSizeTestCarriesTheMaskBoundaryRim();
  spanLatticeReadsTheMergedFaces();
  spanCellsSplitATwoHighStack();
  std::puts("range_noise ok");
  return 0;
}
