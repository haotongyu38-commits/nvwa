// RGB-only desktop: the same metadata overlay as the joint AprilTag viewer.
// One SHM read, one canvas, one HighGUI window; no image subscription.
#include "b54_aux_overlay.hpp"
#include <opencv2/highgui.hpp>
#include <atomic>
#include <thread>
#include <chrono>
#include <cstdio>
using Clock=std::chrono::steady_clock;
using namespace std::chrono_literals;
int main(int argc,char** argv){
 rclcpp::init(argc,argv);cv::setNumThreads(1);
 try{
  const char* p=std::getenv("B54_RAW_PREVIEW_SHM");
  if(!p||!*p)throw std::runtime_error("shared preview session missing");
  nvwa_trt::RawPreviewShm reader(p,false);nvwa_trt::RawPreviewFrame frame;
  auto node=std::make_shared<rclcpp::Node>("b54_aux_view");
  b54::AuxOverlay aux(*node);if(!aux.active()){rclcpp::shutdown();return 0;}
  rclcpp::executors::SingleThreadedExecutor ex;ex.add_node(node);
  constexpr int W=1100,H=600,A=350;
  const char* title="BR - Auxiliary Vision";
  b54::ChineseText font;
  cv::Mat canvas(H,W,CV_8UC3,cv::Scalar(13,16,20)),panel(H,A,CV_8UC3,cv::Scalar(25,29,36));
  cv::namedWindow(title,cv::WINDOW_NORMAL);cv::resizeWindow(title,W,H);
  std::thread spin([&]{try{ex.spin();}catch(...){rclcpp::shutdown();}});
  auto stop=[&]{try{ex.cancel();}catch(...){}rclcpp::shutdown();if(spin.joinable())spin.join();};
  try{
   auto last_panel=Clock::time_point{};bool old_live=false;
   while(rclcpp::ok()){
    bool changed=reader.read(frame);
    auto ns=nvwa_trt::rawMonotonicNs();auto now=Clock::now();
    bool live=frame.header.sequence&&ns>=frame.header.published_ns&&ns-frame.header.published_ns<300000000ULL;
    bool dirty=now-last_panel>=100ms||live!=old_live;
    if(changed||dirty){
     aux.snapshot(frame.header,live);
     if(dirty){aux.panel(font,panel,frame.header);last_panel=now;old_live=live;}
     canvas.setTo(cv::Scalar(13,16,20));
     panel.copyTo(canvas(cv::Rect(W-A,0,A,H)));
     font.put(canvas,live?"相机 · 实时预览":"等待相机 / 保留最后画面",{12,28},21,{240,240,240});
     if(frame.header.sequence&&!frame.pixels.empty()){
      auto& h=frame.header;cv::Mat src(h.height,h.width,CV_8UC3,frame.pixels.data());
      double s=std::min(double(W-A-24)/h.width,double(H-80)/h.height);
      int w=std::max(1,cvRound(h.width*s)),height=std::max(1,cvRound(h.height*s));
      cv::Rect roi((W-A-w)/2,45+(H-80-height)/2,w,height);
      cv::Mat dst=canvas(roi);cv::resize(src,dst,dst.size(),0,0,cv::INTER_LINEAR);
      aux.draw(font,canvas,roi,h);
     }
     cv::imshow(title,canvas);
    }
    int key=cv::waitKey(1)&255;if(key==27||key=='q'||key=='Q')break;
    std::this_thread::sleep_for(8ms);
   }
  }catch(...){stop();throw;}
  stop();cv::destroyAllWindows();
 }catch(const std::exception& e){fprintf(stderr,"B54 aux preview: %s\n",e.what());rclcpp::shutdown();return 1;}
 return 0;
}
