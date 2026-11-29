#pragma once
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <string>
namespace b54 {
inline cv::Scalar towerCategoryColor(const std::string& category){
  if(category=="COMPLETE")return {80,220,90}; // BGR green
  if(category=="THREE_LAYER")return {0,155,255}; // BGR orange
  if(category=="WRONG")return {185,105,255}; // BGR pink
  return {155,155,155}; // uncertain / historical
}
inline std::string towerCategoryLabel(const std::string& type,const std::string& category){
  if(category=="HISTORY")return "历史塔 "+type;
  if(type.rfind("STANDARD ",0)==0){
    const std::string name=category=="COMPLETE"?"完全塔 ":category=="THREE_LAYER"?"三层塔 ":"结构待确认 ";
    return name+type.substr(9);
  }
  if(type.rfind("PENDING ",0)==0)return "结构待确认 "+type.substr(8);
  if(type.find(" WRONG")!=std::string::npos)return (category=="WRONG"?"错误塔 ":"错误待复核 ")+type;
  if(type.find(" PARTIAL")!=std::string::npos)return type.substr(0,type.find(" PARTIAL"))+" 底层待查";
  return type;
}

// Lightweight, clipped hatch. Blend only the line color, never fill the ROI.
inline void hatchBox(cv::Mat& im,cv::Point a,cv::Point b,const cv::Scalar& color,int spacing=6){
  if(im.empty()||im.type()!=CV_8UC3)return;
  const int x0=std::max(0,std::min(a.x,b.x)),x1=std::min(im.cols-1,std::max(a.x,b.x));
  const int y0=std::max(0,std::min(a.y,b.y)),y1=std::min(im.rows-1,std::max(a.y,b.y));
  if(x1<=x0||y1<=y0)return;
  spacing=std::max(4,spacing);
  const cv::Rect r(x0,y0,x1-x0+1,y1-y0+1);
  // Direct sparse pixels avoid allocating a full-frame mask per detection.
  for(int y=y0;y<=y1;++y){
    auto* row=im.ptr<cv::Vec3b>(y);
    int x=x0+(spacing-((x0+y)%spacing))%spacing;
    for(;x<=x1;x+=spacing)for(int k=0;k<3;++k)
      row[x][k]=cv::saturate_cast<unsigned char>(.62*row[x][k]+.38*color[k]);
  }
  cv::rectangle(im,r,color,1,cv::LINE_AA);
}
}
