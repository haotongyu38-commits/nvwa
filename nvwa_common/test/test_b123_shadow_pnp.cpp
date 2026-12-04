#include <nvwa_common/b123_shadow_pnp.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa::b123;
  const std::string digest(64,'a'), replacement(64,'b');
  assert(verifiedOrderDigest(digest,digest,order_name));
  assert(!verifiedOrderDigest(replacement,digest,order_name));
  assert(!verifiedOrderDigest(digest,"",order_name));
  assert(!verifiedOrderDigest(digest,digest,"UNDEFINED"));
  const cv::Mat K=(cv::Mat_<double>(3,3)<<900,0,640,0,900,360,0,0,1);
  const cv::Mat D;const cv::Vec3d rv(.23,-.32,.11),tv(35,-20,1100);
  for(double edge:{200.,350.}){
    const auto obj=indexedModel(edge,0);
    std::vector<cv::Point2d> uv;cv::projectPoints(obj,rv,tv,K,D,uv);
    std::array<nvwa::PoseKeypoint2D,8> k{};
    for(int i=0;i<8;++i)k[i]={float(uv[i].x),float(uv[i].y),.95f};
    cv::Mat mask=cv::Mat::zeros(720,1280,CV_8UC1);
    std::vector<cv::Point> pixels,hull;
    for(const auto& p:uv)pixels.emplace_back(cvRound(p.x),cvRound(p.y));
    cv::convexHull(pixels,hull);cv::fillConvexPoly(mask,hull,cv::Scalar(1));
    auto exact=solve(k,edge,K,D,1280,720,true,mask);
    assert(exact.valid&&exact.points_used==8&&exact.candidates==4&&exact.ambiguous);
    assert(exact.median<.1&&exact.maximum<.1&&cv::norm(exact.center-tv)<.5);
    assert(exact.entered_solve&&exact.entered_opencv&&exact.opencv_ms>=0.);
    assert(exact.ransac_inliers>=4&&exact.worst_index>=0&&exact.worst_index<8);
    assert(exact.reason=="AMBIGUOUS"&&exact.yaw_gap_pct<10.);
    Result skipped;assert(!skipped.entered_solve&&!skipped.entered_opencv&&skipped.solve_ms<0.);
    auto corrupt=k;corrupt[6].x+=22.f;
    auto qbad=solve(corrupt,edge,K,D,1280,720,true);
    assert(qbad.valid&&qbad.worst_index==6&&qbad.maximum>10.&&qbad.ransac_inliers<8);
    assert(exact.mask_iou>.98);
    const float dx[8]={1,-1,1,-1,-1,1,-1,1},dy[8]={0,1,-1,0,1,0,0,-1};
    for(int i=0;i<8;++i){k[i].x+=dx[i];k[i].y+=dy[i];}
    auto noisy=solve(k,edge,K,D,1280,720,true);
    assert(noisy.valid&&noisy.median>.1&&noisy.median<2.&&noisy.maximum<3.);
    for(int count=7;count>=4;--count){
      k[count].confidence=0.f;auto q=solve(k,edge,K,D,1280,720,true);
      assert(q.points_used==count);
      // Four-point configurations may be planar/ambiguous; never fake a solution.
      if(q.valid)assert(q.inliers>=4&&q.median<=3.);
    }
    k[3].confidence=0.f;
    auto few=solve(k,edge,K,D,1280,720,true);
    assert(!few.valid&&few.reason=="TOO_FEW_KEYPOINTS"&&few.points_used==3&&few.entered_solve&&!few.entered_opencv&&few.opencv_ms<0.);
    auto unknown=solve(k,edge,K,D,1280,720,false);
    assert(!unknown.valid&&unknown.reason=="KPT_ORDER_UNDEFINED");
    auto bad=solve(k,edge,cv::Mat(),D,1280,720,true);
    assert(!bad.valid&&bad.reason=="INVALID_CALIB");
  }
  std::cout<<"B123 synthetic numerical tests passed (not physical validation)\n";
}
