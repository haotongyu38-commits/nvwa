#pragma once
// Compact metadata only. Shared by the joint optical viewer and RGB-only viewer.
#include "b54_chinese_text.hpp"
#include "b54_hatch.hpp"
#include "raw_preview_shm.hpp"
#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <mutex>
#include <map>
#include <deque>
#include <memory>
#include <cmath>
#include <limits>
#include <cstdlib>
#include <iomanip>
#include <sstream>
#include <algorithm>
#include <array>
namespace b54 {
class AuxOverlay {
 using Clock=std::chrono::steady_clock;
 using Diag=diagnostic_msgs::msg::DiagnosticArray;
 struct Record{
  int64_t stamp=0;std::string frame,reason;Clock::time_point arrival;
  std::map<std::string,std::string> values;
  std::string get(const std::string& key)const{auto i=values.find(key);return i==values.end()?"":i->second;}
  double num(const std::string& key)const{try{auto v=std::stod(get(key));if(std::isfinite(v))return v;}catch(...){}return std::numeric_limits<double>::quiet_NaN();}
 };
 using Ptr=std::shared_ptr<const Record>;
 struct Pair {Ptr detect,geometry;};
 std::mutex mutex_;
 std::map<std::string,std::deque<Ptr>> records_;
 rclcpp::Subscription<Diag>::SharedPtr sub_;
 const bool stone_,logo_;
 const std::string session_;
 static bool enabled(const char* k){auto p=std::getenv(k);return p&&*p;}
 static std::string fmt(double v,int digits=1){if(!std::isfinite(v))return "--";std::ostringstream s;s<<std::fixed<<std::setprecision(digits)<<v;return s.str();}
 static const cv::Scalar& color(bool logo){static const cv::Scalar stone(245,200,55),mark(225,95,240);return logo?mark:stone;}
 static void put(ChineseText& f,cv::Mat& m,const std::string& s,int x,int y,int size,cv::Scalar c){f.put(m,s,{x,y},size,c);}
 Pair select(bool logo,const nvwa_trt::RawPreviewHeader& h,bool live){
  Pair p;if(!live)return p;
  auto now=Clock::now();std::lock_guard<std::mutex> lock(mutex_);
  auto it=records_.find(logo?"logo":"stone");if(it==records_.end())return p;
  for(const auto& r:it->second){
   if(r->frame!=h.frame||r->stamp>h.stamp_ns||h.stamp_ns-r->stamp>250000000LL||
      now-r->arrival>std::chrono::milliseconds(300)||r->num("width")!=h.source_width||r->num("height")!=h.source_height)continue;
   const bool geo=r->get("stage")!="detect";
   if(!p.detect||r->stamp>p.detect->stamp||(r->stamp==p.detect->stamp&&geo))p.detect=r;
   if(geo&&(!p.geometry||r->stamp>=p.geometry->stamp))p.geometry=r;
  }
  if(p.detect&&p.geometry){
   // Never present an older metric for a different target. Preview association
   // needs spatial agreement in addition to a short timestamp gap.
   auto& d=*p.detect;auto& g=*p.geometry;
   double x=d.num("b0_x1"),y=d.num("b0_y1"),xx=d.num("b0_x2"),yy=d.num("b0_y2");
   double gx=g.num("b0_x1"),gy=g.num("b0_y1"),gxx=g.num("b0_x2"),gyy=g.num("b0_y2");
   double inter=std::max(0.,std::min(xx,gxx)-std::max(x,gx))*std::max(0.,std::min(yy,gyy)-std::max(y,gy));
   double uni=(xx-x)*(yy-y)+(gxx-gx)*(gyy-gy)-inter;
   if(d.num("count")!=1||g.num("count")!=1||d.stamp-g.stamp>120000000LL||
      (d.stamp!=g.stamp&&(!(uni>0)||!(inter/uni>=.5))))p.geometry.reset();
  }
  return p;
 }
 void drawBox(ChineseText& f,cv::Mat& im,const cv::Rect& roi,const nvwa_trt::RawPreviewHeader& h,const Pair& p,bool logo){
  if(!p.detect||h.stamp_ns-p.detect->stamp>50000000LL||!h.source_width||!h.source_height)return;
  const auto& r=*p.detect;const auto col=color(logo);
  auto pt=[&](double x,double y){return cv::Point(roi.x+cvRound(std::clamp(x/double(h.source_width),0.,1.)*(roi.width-1)),roi.y+cvRound(std::clamp(y/double(h.source_height),0.,1.)*(roi.height-1)));};
  double n=r.num("count");int count=std::isfinite(n)?int(std::clamp(n,0.,8.)):0;
  for(int i=0;i<count;++i){
   auto k="b"+std::to_string(i)+"_";double x=r.num(k+"x1"),y=r.num(k+"y1"),xx=r.num(k+"x2"),yy=r.num(k+"y2");
   // Display-only threshold: preserve detection, geometry and tracking.
   const double score=r.num(k+"score");
   if(!logo&&(!std::isfinite(score)||score<.75))continue;
   if(!std::isfinite(x)||!std::isfinite(y)||!std::isfinite(xx)||!std::isfinite(yy)||xx<=x||yy<=y)continue;
   auto a=pt(x,y),b=pt(xx,yy);
   cv::Scalar shown=col;
   // Stone TRT has one class; use a small current central ROI, not an
   // invented five-class neural output. Low saturation stays neutral.
   if(!logo){
     const cv::Rect rect=cv::Rect(a,b)&cv::Rect(0,0,im.cols,im.rows);
     if(rect.width>=8&&rect.height>=8){
       const cv::Rect center(rect.x+rect.width/4,rect.y+rect.height/4,
         std::max(1,rect.width/2),std::max(1,rect.height/2));
       cv::Mat tiny,hsv;cv::resize(im(center),tiny,{16,16},0,0,cv::INTER_AREA);
       cv::cvtColor(tiny,hsv,cv::COLOR_BGR2HSV);
       int votes[5]{};
       for(int yy=0;yy<hsv.rows;++yy)for(int xx=0;xx<hsv.cols;++xx){
         const auto p=hsv.at<cv::Vec3b>(yy,xx);if(p[1]<65||p[2]<55)continue;
         const int h=p[0];int k=h<12||h>=168?0:h<38?1:h<88?2:h<139?3:4;
         ++votes[k];
       }
       const int k=int(std::max_element(votes,votes+5)-votes);
       const cv::Scalar colors[5]={{65,65,255},{0,230,255},{70,225,70},{255,125,40},{225,70,225}};
       if(votes[k]>=140)shown=colors[k];
     }
   }
   b54::hatchBox(im,a,b,shown,6);
   put(f,im,std::string(logo?"标志 ":"五色石 ")+fmt(r.num(k+"score"),2),a.x,std::max(16,a.y-4),15,shown);
   if(logo){
    static const std::array<cv::Scalar,9> kp{{{60,60,255},{45,175,255},{30,240,255},{50,235,75},{230,220,30},{255,130,30},{255,60,140},{235,60,235},{245,245,245}}};
    for(int j=0;j<9;++j){double u=r.num(k+"u"+std::to_string(j)),v=r.num(k+"v"+std::to_string(j));if(std::isfinite(u)&&std::isfinite(v)){
      auto q=pt(u,v);cv::circle(im,q,4,{15,15,15},-1,cv::LINE_AA);cv::circle(im,q,3,kp[j],-1,cv::LINE_AA);
      cv::putText(im,std::to_string(j),q+cv::Point(5,-3),cv::FONT_HERSHEY_SIMPLEX,.40,kp[j],1,cv::LINE_AA);
    }}
   }
  }
  // Only project a measured center on the same detection acquisition.
  if(logo&&p.geometry&&p.geometry->stamp==r.stamp){
   auto& g=*p.geometry;double u=g.num("u"),v=g.num("v"),cx=g.num("cx"),cy=g.num("cy");
   if(std::isfinite(cx)&&std::isfinite(cy)){auto q=pt(cx,cy);cv::drawMarker(im,q,{240,240,240},cv::MARKER_CROSS,16,1);cv::line(im,{q.x,roi.y},{q.x,roi.y+roi.height-1},{180,180,180},1);cv::line(im,{roi.x,q.y},{roi.x+roi.width-1,q.y},{180,180,180},1); }
   if(std::isfinite(u)&&std::isfinite(v)){cv::drawMarker(im,pt(u,v),col,cv::MARKER_CROSS,18,2);if(std::isfinite(cx)&&std::isfinite(cy))cv::line(im,pt(cx,cy),pt(u,v),col,1);}
  }
 }
 void panelSection(ChineseText& f,cv::Mat& im,int y,bool logo,const Pair& p,const nvwa_trt::RawPreviewHeader& h){
  const auto col=color(logo);const cv::Scalar white(240,240,240),muted(160,170,182);
  auto line=[&](int dy,const std::string& key,const std::string& value){put(f,im,key,12,y+dy,15,muted);put(f,im,value,132,y+dy,16,white);};
  put(f,im,logo?"MEIC 标志":"五色石",12,y,22,col);
  if(!(logo?logo_:stone_)){put(f,im,"未启用",12,y+25,16,muted);return;}
  if(!p.detect){put(f,im,"等待检测 / 结果过期",12,y+25,16,muted);return;}
  const auto& d=*p.detect;
  if(d.get("gpu_verified")!="true"){put(f,im,"GPU 未验证 / 推理失败",12,y+25,16,{65,185,255});return;}
  line(25,"检测频率",fmt(d.num("detect_hz"))+" Hz"+(d.get("rate_limited")=="true"?" · 降载":"")+(d.get("cuda_graph")=="true"?" · 图":""));
  line(47,"显卡 / 推理",fmt(d.num("gpu_ms"),2)+" / "+fmt(d.num("trt_ms"),2)+" ms");
  line(69,"预处理 / 解码",fmt(d.num("pre_ms"),2)+" / "+fmt(d.num("decode_ms"),2)+" ms");
  line(91,"目标数 / 置信",fmt(d.num("count"),0)+" / "+fmt(d.num("b0_score"),2));
  line(113,"采集→检测",fmt(d.num("acquisition_age_ms"),1)+" ms");
  if(p.geometry){
   const auto& g=*p.geometry;bool valid=g.get("valid")=="true",est=g.get("estimate_valid")=="true";
   const auto src=g.get("metric_source");
   std::string mode=src=="sphere_rgbd"?"深度球面":src=="sphere_contour"?"轮廓估算":src=="sphere_bbox"?"球径估算":src=="logo_pnp"?"九点 PnP":src=="logo_partial_pnp"?"少点估算":"无有效测距";
   if(logo&&!valid&&!est){
    const auto why=g.get("measurement_reason");
    if(why=="INSUFFICIENT_POINTS")mode="有效点不足";
    else if(why=="LOW_COVERAGE")mode="点分布不足";
    else if(why=="REPROJECTION_EXCEEDED")mode="重投影超限";
    else if(why=="PLANAR_AMBIGUOUS")mode="平面二义性";
    else if(why=="RANSAC_INLIERS_LOW")mode="内点不足";
    else if(why=="缺少匹配的相机内参")mode="缺少内参";
    else if(why=="PNP_FAILED")mode="PnP 求解失败";
   }
   line(135,"测量方式",mode);
   line(157,"距离 / 滤波 m",fmt(g.num(valid?"range":"estimate_range"),3)+" / "+fmt(g.num(valid?"frange":"estimate_filtered_range"),3));
   if(logo){
    line(179,"中心 / 主点 px",fmt(g.num("u"),0)+","+fmt(g.num("v"),0)+" / "+fmt(g.num("cx"),0)+","+fmt(g.num("cy"),0));
    line(201,"水平 / 垂直 px",fmt(g.num("dx"))+" / "+fmt(g.num("dy")));
    auto src=g.get("center_source");line(223,"中心来源 / 点数",(src=="logo_pnp"?"PnP":src=="partial_pnp"?"少点":src=="logo_homography"?"单应":src=="bbox"?"框中心":"--")+std::string(" / ")+fmt(g.num("visible_kpts"),0));
   }else{
    line(179,"相对 X / Y m",fmt(g.num(valid?"x":"estimate_x"),3)+" / "+fmt(g.num(valid?"y":"estimate_y"),3));
    line(201,"相对 Z m",fmt(g.num(valid?"z":"estimate_z"),3));
    line(223,"几何 / 总耗时",fmt(g.num("geometry_ms"),1)+" / "+fmt(g.num("infer_ms"),1)+" ms");
   }
   (void)est;
  }else{put(f,im,d.get("error")=="true"?"推理异常 / 查看诊断":d.num("count")==0?"未识别到目标":"测距独立计算中",12,y+143,16,muted);}
 }
 Pair stone_result_,logo_result_;
public:
 explicit AuxOverlay(rclcpp::Node& n):stone_(enabled("B54_STONE_ENGINE")),logo_(enabled("B54_LOGO_ENGINE")),session_(std::getenv("B54_AUX_SESSION")?std::getenv("B54_AUX_SESSION"):""){
  if(!stone_&&!logo_)return;
  sub_=n.create_subscription<Diag>("/br/diagnostics/b54_aux_preview",rclcpp::SensorDataQoS().keep_last(8),[this](Diag::ConstSharedPtr m){
   int64_t ts=int64_t(m->header.stamp.sec)*1000000000LL+m->header.stamp.nanosec;
   if(ts<=0||m->header.frame_id.empty())return;
   for(const auto& s:m->status){
    if(s.name!="stone"&&s.name!="logo")continue;
    auto r=std::make_shared<Record>();r->stamp=ts;r->frame=m->header.frame_id;r->arrival=Clock::now();r->reason=s.message;
    for(auto& v:s.values)r->values.emplace(v.key,v.value);
    if(r->get("preview_only")!="true"||session_.empty()||r->get("session")!=session_||r->get("backend")!="TensorRT")continue;
    std::lock_guard<std::mutex> lock(mutex_);auto& q=records_[s.name];q.push_back(r);while(q.size()>20)q.pop_front();
   }
  });
 }
 bool active()const{return stone_||logo_;}
 bool snapshot(const nvwa_trt::RawPreviewHeader& h,bool live){auto st=select(false,h,live),lg=select(true,h,live);bool changed=st.detect!=stone_result_.detect||st.geometry!=stone_result_.geometry||lg.detect!=logo_result_.detect||lg.geometry!=logo_result_.geometry;stone_result_=std::move(st);logo_result_=std::move(lg);return changed;}
 void draw(ChineseText& f,cv::Mat& im,const cv::Rect& roi,const nvwa_trt::RawPreviewHeader& h){
  if(roi.width<=0||roi.height<=0)return;
  drawBox(f,im,roi,h,stone_result_,false);drawBox(f,im,roi,h,logo_result_,true);
 }
 void panel(ChineseText& f,cv::Mat& im,const nvwa_trt::RawPreviewHeader& h){
  im.setTo(cv::Scalar(25,29,36));
  put(f,im,"辅助视觉 · TensorRT",12,30,22,{240,240,240});
  panelSection(f,im,62,false,stone_result_,h);
  cv::line(im,{12,300},{im.cols-12,300},{65,70,78},1);
  panelSection(f,im,332,true,logo_result_,h);
 }
};
}
