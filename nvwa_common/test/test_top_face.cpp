#include <nvwa_common/top_face.hpp>
#include <nvwa_common/physical_cad.hpp>
#include <cassert>
#include <iostream>
int main(){
  cv::Mat top(128,128,CV_8UC3,cv::Scalar(255,0,0)); // blue BGR
  cv::rectangle(top,cv::Rect(0,0,64,128),cv::Scalar(0,0,255),cv::FILLED);
  std::array<cv::Point2f,4> corners{{{0,0},{127,0},{127,127},{0,127}}};
  auto a=nvwa::estimateTopFaceBgr(top,corners);
  assert(a.valid && a.orientation=="RED_LEFT");
  cv::Mat flipped(128,128,CV_8UC3,cv::Scalar(0,0,255));
  cv::rectangle(flipped,cv::Rect(0,0,64,128),cv::Scalar(255,0,0),cv::FILLED);
  auto b=nvwa::estimateTopFaceBgr(flipped,corners);
  assert(b.valid && b.orientation=="RED_RIGHT");
  cv::Mat uncertain(128,128,CV_8UC3,cv::Scalar(128,128,128));
  auto c=nvwa::estimateTopFaceBgr(uncertain,corners);
  assert(!c.valid && c.orientation=="UNKNOWN");
  // Missing corner: observed extent must not be replaced by nominal size.
  for(double edge:{.20,.35}){
    nvwa::MeasuredCuboid m;
    nvwa::PlaneFit plane;plane.normal=Eigen::Vector3d(0,0,1);plane.offset=-1.;plane.rmse=0.;
    std::vector<Eigen::Vector3d> cloud;
    const double observed=edge-.040,half=observed*.5;
    for(int y=0;y<20;++y)for(int x=0;x<20;++x){
      plane.inliers.push_back(cloud.size());
      cloud.emplace_back(-half+observed*x/19.,-half+observed*y/19.,1.);
    }
    m.planes.push_back(plane);m.plane_count=1;
    nvwa::FaceOutline f;
    f.plane_index=0;
    f.corners={Eigen::Vector3d(-half,-half,1),Eigen::Vector3d(half,-half,1),
      Eigen::Vector3d(half,half,1),Eigen::Vector3d(-half,half,1)};
    f.untrimmed_width_m=observed;f.untrimmed_height_m=observed;
    f.corner_supported={true,true,false,false};
    f.side_supported={true,true,false,true};m.outlines={f};
    assert(!nvwa::fitLocalCube(m,cloud,edge,false,Eigen::Vector3d(0,-1,0)));
    auto q=nvwa::fitSizeUnknownCube(m,cloud,edge);
    assert(q&&q->inferred&&q->size_status==nvwa::CadSizeStatus::NOT_MEASURED);
    assert(q->size_corner_support==2&&q->size_side_support==3);
    assert(std::abs(q->edge-edge)<1e-9&&std::abs(q->size_raw_width_m-observed)<1e-9);
    assert((q->center-Eigen::Vector3d(0,0,1.+edge*.5)).norm()<1e-9);
    m.outlines[0].corner_supported={true,true,true,true};
    m.outlines[0].side_supported={true,true,true,true};
    assert(!nvwa::fitSizeUnknownCube(m,cloud,edge));
    assert(!nvwa::fitLocalCube(m,cloud,edge,false,Eigen::Vector3d(0,-1,0)));
    // Full, correct dimensions retain the original measured fit.
    for(int k=0;k<4;++k)m.outlines[0].corners[k].head<2>()*=edge/observed;
    m.outlines[0].untrimmed_width_m=edge;m.outlines[0].untrimmed_height_m=edge;
    auto complete=nvwa::fitLocalCube(m,cloud,edge,false,Eigen::Vector3d(0,-1,0));
    assert(complete&&!complete->inferred&&complete->size_status==nvwa::CadSizeStatus::MEASURED);
    // No current corner support means no pose hypothesis.
    m.outlines[0].corner_supported={false,false,false,false};
    assert(!nvwa::fitSizeUnknownCube(m,cloud,edge));
  }
  std::cout<<"Top-face red/blue rectification and reversal tests passed\n";
}
