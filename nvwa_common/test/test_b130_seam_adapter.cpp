#include <nvwa_common/b130_stack_preview.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa;
  B130StackPreview f;
  constexpr int width=640,height=480;
  constexpr double fx=633.,z=1.825,cx=320.,cy=240.;
  cv::Mat raw(height,width,CV_8UC3,cv::Scalar(40,40,40));
  f.evidence_mask=cv::Mat::zeros(height,width,CV_8UC1);
  for(int y=119;y<=361;++y)for(int x=260;x<=380;++x){
    raw.at<cv::Vec3b>(y,x)=cv::Vec3b(160,40,20);
    f.evidence_mask.at<uint8_t>(y,x)=255;
    if(x%4==0&&y%4==0)
      f.evidence_samples.push_back({cv::Point(x,y),Eigen::Vector3d((x-cx)*z/fx,(y-cy)*z/fx,z)});
  }
  for(int x=260;x<=380;++x)raw.at<cv::Vec3b>(240,x)=cv::Vec3b(70,16,8);
  for(int j=0;j<2;++j){
    LocalCube c;c.edge=.35;c.inferred=true;
    c.size_status=CadSizeStatus::NOT_MEASURED;
    c.center=Eigen::Vector3d(0.,j==0?.175:-.175,2.);
    c.axes.col(0)=Eigen::Vector3d(1.,0.,0.);
    c.axes.col(1)=Eigen::Vector3d(0.,0.,1.);
    c.axes.col(2)=Eigen::Vector3d(0.,-1.,0.);
    f.cells.push_back(c);
  }
  const cv::Mat K=(cv::Mat_<double>(3,3)<<fx,0.,cx,0.,fx,cy,0.,0.,1.);
  const cv::Mat D;
  cv::Mat hsv;cv::cvtColor(raw,hsv,cv::COLOR_BGR2HSV);
  const auto depth=[&](int x,int y)->double{
    if(x<0||y<0||x>=width||y>=height)return 0.;
    return f.evidence_mask.at<uint8_t>(y,x)?z:4.;
  };
  auto both=b130MeasureLayerEvidence(f,raw,hsv,false,1,K,D,depth,[]{return true;});
  assert(both[0].extent.valid&&both[1].extent.valid);
  assert(both[0].seam.hits>=9&&both[1].seam.hits>=9);
  assert(f.cells[0].inferred&&f.cells[1].inferred);
  for(int x=260;x<=380;++x)raw.at<cv::Vec3b>(240,x)=cv::Vec3b(160,40,20);
  cv::cvtColor(raw,hsv,cv::COLOR_BGR2HSV);
  auto none=b130MeasureLayerEvidence(f,raw,hsv,false,1,K,D,depth,[]{return true;});
  assert(!none[0].extent.valid&&!none[1].extent.valid);
  auto budget=b130MeasureLayerEvidence(f,raw,hsv,false,1,K,D,depth,[]{return false;});
  assert(!budget[0].extent.valid&&!budget[1].extent.valid);
  std::cout<<"PASS native RGB-D seam adapter positive, uniform and budget cases\n";
}
