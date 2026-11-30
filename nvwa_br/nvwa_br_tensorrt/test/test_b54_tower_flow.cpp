#include "b54_tower_flow.hpp"
#include <cassert>
#include <iostream>
int main(){
 cv::setNumThreads(1);
 cv::Mat a(360,640,CV_8UC1,cv::Scalar(20)),b;
 cv::RNG rng(12345);
 for(int i=0;i<100;++i){cv::Point p(rng.uniform(200,320),rng.uniform(80,260));
   cv::circle(a,p,3,cv::Scalar(rng.uniform(90,255)),-1);}
 const cv::Rect2d roi(190,70,140,200);
 cv::Mat A=(cv::Mat_<double>(2,3)<<1,0,13,0,1,-8);
 cv::warpAffine(a,b,A,a.size());
 auto m=b54::followTowerBox(a,b,roi);
 assert(m&&std::abs(m->box.x-roi.x-13)<2&&std::abs(m->box.y-roi.y+8)<2);
 cv::Mat blank(a.size(),a.type(),cv::Scalar(20));
 assert(!b54::followTowerBox(blank,b,roi));
 assert(!b54::followTowerBox(a,blank,roi));
 std::cout<<"PASS bounded tower LK flow\n";
}
