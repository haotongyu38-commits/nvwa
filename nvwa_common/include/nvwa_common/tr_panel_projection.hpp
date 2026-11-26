#pragma once
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <vector>

namespace nvwa {
using TagImageQuad=std::array<cv::Point2f,4>;
using PanelZoneLayout=std::array<TagImageQuad,4>;
struct TrPanelProjection {
  bool valid=false;
  std::string reason="INVALID_INPUT";
  PanelZoneLayout image_zones{};
};
inline bool panelConvexQuad(const TagImageQuad& q,double min_edge,
                            double min_area,int width,int height){
  std::vector<cv::Point2f> p(q.begin(),q.end());
  for(const auto& v:p)
    if(!std::isfinite(v.x)||!std::isfinite(v.y))return false;
  if(width>0&&height>0)for(const auto& v:p)
    if(v.x<0||v.y<0||v.x>=width||v.y>=height)return false;
  if(!cv::isContourConvex(p)||std::abs(cv::contourArea(p))<min_area)return false;
  for(size_t i=0;i<4;++i)
    if(cv::norm(p[(i+1)%4]-p[i])<min_edge)return false;
  return true;
}
inline bool panelPolygonsOverlap(const TagImageQuad& a,const TagImageQuad& b,
                                 double tolerance_px2=.5){
  std::vector<cv::Point2f> intersection;
  const std::vector<cv::Point2f> pa(a.begin(),a.end()),pb(b.begin(),b.end());
  const float area=cv::intersectConvexConvex(pa,pb,intersection,true);
  return std::isfinite(area)&&area>tolerance_px2;
}
inline TrPanelProjection projectTrPanelZones(
    const TagImageQuad& fixed_tag_corners_px,
    const PanelZoneLayout& zones_tag_m,double tag_edge_m,
    int image_width,int image_height,bool corner_order_verified,
    double min_tag_edge_px=8.,double min_tag_area_px=64.,
    double min_zone_edge_px=2.,double min_zone_area_px=16.){
  TrPanelProjection out;
  if(!corner_order_verified){out.reason="CORNER_ORDER_UNVERIFIED";return out;}
  if(image_width<16||image_height<16||image_width>8192||image_height>8192||
     !std::isfinite(tag_edge_m)||tag_edge_m<.01||tag_edge_m>1.||
     !std::isfinite(min_tag_edge_px)||min_tag_edge_px<=0||
     !std::isfinite(min_tag_area_px)||min_tag_area_px<=0||
     !std::isfinite(min_zone_edge_px)||min_zone_edge_px<=0||
     !std::isfinite(min_zone_area_px)||min_zone_area_px<=0){
    out.reason="INVALID_LAYOUT_CONFIG";return out;
  }
  if(!panelConvexQuad(fixed_tag_corners_px,min_tag_edge_px,min_tag_area_px,
                      image_width,image_height)){
    out.reason="INVALID_FIXED_TAG_QUAD";return out;
  }
  const float h=float(tag_edge_m*.5);
  const std::array<cv::Point2f,4> tag_plane{{
    {-h,h},{h,h},{h,-h},{-h,-h}}};
  const cv::Mat H=cv::getPerspectiveTransform(tag_plane.data(),
                                               fixed_tag_corners_px.data());
  if(H.empty()||H.rows!=3||H.cols!=3||!cv::checkRange(H)||
     std::abs(cv::determinant(H))<1e-12){
    out.reason="DEGENERATE_TAG_HOMOGRAPHY";return out;
  }
  for(size_t i=0;i<4;++i){
    if(!panelConvexQuad(zones_tag_m[i],1e-5,1e-7,0,0)){
      out.reason="INVALID_ZONE_LAYOUT";return out;
    }
    std::vector<cv::Point2f> src(zones_tag_m[i].begin(),zones_tag_m[i].end()),dst;
    cv::perspectiveTransform(src,dst,H);
    if(dst.size()!=4){out.reason="ZONE_PROJECTION_FAILED";return out;}
    std::copy(dst.begin(),dst.end(),out.image_zones[i].begin());
    if(!panelConvexQuad(out.image_zones[i],min_zone_edge_px,min_zone_area_px,
                        image_width,image_height)){
      out.reason="ZONE_OUTSIDE_OR_DEGENERATE";return out;
    }
    if(panelPolygonsOverlap(out.image_zones[i],fixed_tag_corners_px)){
      out.reason="ZONE_OVERLAPS_FIXED_TAG";return out;
    }
    for(size_t j=0;j<i;++j)if(panelPolygonsOverlap(out.image_zones[i],out.image_zones[j])){
      out.reason="LED_ZONES_OVERLAP";return out;
    }
  }
  out.valid=true;out.reason="PROJECTED_PANEL_ZONES";return out;
}
} // namespace nvwa
