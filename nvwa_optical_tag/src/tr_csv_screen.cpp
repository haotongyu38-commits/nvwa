#include "csv_demo.hpp"
#include <rclcpp/rclcpp.hpp>
#include <opencv2/aruco.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <chrono>
#include <cstdio>
#include <algorithm>
using Clock=std::chrono::steady_clock;
int main(int argc,char** argv){
 rclcpp::init(argc,argv);
 try{
  auto n=std::make_shared<rclcpp::Node>("tr_csv_screen");
  const auto path=n->declare_parameter("csv_path",std::string(""));
  const int hold=n->declare_parameter("hold_seconds",10),edge=n->declare_parameter("tag_edge_px",240);
  const bool full=n->declare_parameter("fullscreen",false);
  const bool console_stats=n->declare_parameter("console_stats",false);
  if(hold<1||hold>3600||edge<80||edge>800||edge%8)throw std::runtime_error("invalid display configuration");
  const auto entries=nvwa::optical::loadCsv(path);
  auto dict=cv::aruco::getPredefinedDictionary(cv::aruco::DICT_APRILTAG_36h11);
  const int border=edge/8,panel=edge+2*border,w=2*panel+60,h=panel+140;
  auto tag=[&](int id){cv::Mat m;cv::aruco::drawMarker(dict,id,edge,m,1);
    cv::copyMakeBorder(m,m,border,border,border,border,cv::BORDER_CONSTANT,255);return m;};
  const auto fixed=tag(nvwa::optical::fixed_id);
  const std::string window="TR - Fixed + CSV AprilTag";
  cv::namedWindow(window,full?cv::WINDOW_NORMAL:cv::WINDOW_AUTOSIZE);
  if(full)cv::setWindowProperty(window,cv::WND_PROP_FULLSCREEN,cv::WINDOW_FULLSCREEN);
  RCLCPP_INFO(n->get_logger(),"Live AprilTag screen: Q/Esc or Ctrl-C to exit");
  auto start=Clock::now();std::size_t shown=entries.size();cv::Mat dynamic;
  for(;rclcpp::ok();){
   const auto elapsed=std::chrono::duration_cast<std::chrono::seconds>(Clock::now()-start).count();
   const auto i=std::size_t(elapsed/hold)%entries.size();const auto& e=entries[i];
   if(i!=shown){shown=i;dynamic=tag(e.id);if(console_stats)RCLCPP_INFO(n->get_logger(),"CSV %zu/%zu | ID=%d | %s",i+1,entries.size(),e.id,e.text.c_str());}
   cv::Mat img(h,w,CV_8UC3,cv::Scalar(32,32,32));
   auto draw=[&](const cv::Mat& m,int x){cv::Mat bgr;cv::cvtColor(m,bgr,cv::COLOR_GRAY2BGR);bgr.copyTo(img(cv::Rect(x,45,panel,panel)));};
   draw(fixed,20);draw(dynamic,panel+40);
   const auto white=cv::Scalar(240,240,240);
   cv::putText(img,"FIXED ID 90",{20,30},cv::FONT_HERSHEY_SIMPLEX,.7,white,1,cv::LINE_AA);
   cv::putText(img,"CSV ID "+std::to_string(e.id),{panel+40,30},cv::FONT_HERSHEY_SIMPLEX,.7,white,1,cv::LINE_AA);
   cv::putText(img,"Row "+std::to_string(i+1)+"/"+std::to_string(entries.size())+"   Next: "+std::to_string(hold-elapsed%hold)+" s",{20,panel+78},cv::FONT_HERSHEY_SIMPLEX,.6,white,1,cv::LINE_AA);
   // Wrap payload instead of shrinking the scannable tags. Full string is
   // also printed to the terminal on each change.
   int y=panel+103;std::string line;
   for(char ch:e.text){
    line+=ch;if(cv::getTextSize(line,cv::FONT_HERSHEY_SIMPLEX,.47,1,nullptr).width>w-40){
     line.pop_back();if(y<h-8)cv::putText(img,line,{20,y},cv::FONT_HERSHEY_SIMPLEX,.47,white,1,cv::LINE_AA);y+=18;line=std::string(1,ch);
    }
   }
   if(y<h-8)cv::putText(img,line,{20,y},cv::FONT_HERSHEY_SIMPLEX,.47,white,1,cv::LINE_AA);
   cv::imshow(window,img);const int key=cv::waitKey(30)&255;
   // GTK/other HighGUI backends may return -1 for WND_PROP_VISIBLE,
   // including while the window is being realized. Do not interpret that
   // as a close request: keep displaying until Q, Escape or ROS shutdown.
   if(key=='q'||key=='Q'||key==27)break;
  }
  cv::destroyAllWindows();
 }catch(const std::exception& e){fprintf(stderr,"TR CSV: %s\n",e.what());rclcpp::shutdown();return 1;}
 rclcpp::shutdown();return 0;
}
