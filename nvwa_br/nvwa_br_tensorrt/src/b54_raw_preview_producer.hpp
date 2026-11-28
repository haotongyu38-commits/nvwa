#pragma once
// One camera-derived preview for all auxiliary windows. Independent of
// inference and GUI; an overwritten frame is never queued or replayed.
#include "raw_preview_shm.hpp"
#include <sensor_msgs/msg/image.hpp>
#include <opencv2/imgproc.hpp>
#include <atomic>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <memory>
#include <chrono>
#include <algorithm>
#include <cmath>
namespace b54 {
class RawPreviewProducer {
 using Image=sensor_msgs::msg::Image;
 nvwa_trt::RawPreviewShm shm_;
 std::mutex mutex_;std::condition_variable cv_;Image::ConstSharedPtr pending_;
 std::chrono::steady_clock::time_point pending_at_{};
 bool stop_=false;std::thread worker_;
 std::atomic<uint64_t> written_{0},dropped_{0},errors_{0};
 void loop(){
  cv::Mat resized,bgr;int64_t last_stamp=0;std::string last_frame;
  for(;;){
   Image::ConstSharedPtr im;std::chrono::steady_clock::time_point arrival;
   {std::unique_lock<std::mutex> l(mutex_);cv_.wait(l,[&]{return stop_||pending_;});
    if(stop_)return;im=std::move(pending_);arrival=pending_at_;}
   if(std::chrono::steady_clock::now()-arrival>std::chrono::milliseconds(150)){++dropped_;continue;}
   try{
    if(!im||!im->width||!im->height||im->width>4096||im->height>4096||
       im->step<size_t(im->width)*3||im->data.size()<size_t(im->step)*im->height||
       (im->encoding!="rgb8"&&im->encoding!="bgr8")){++errors_;continue;}
    const auto scale=std::min(640./im->width,360./im->height);
    int w=std::max(1,cvRound(im->width*scale)),h=std::max(1,cvRound(im->height*scale));
    cv::Mat src(im->height,im->width,CV_8UC3,const_cast<uint8_t*>(im->data.data()),im->step);
    cv::resize(src,resized,{w,h},0,0,cv::INTER_LINEAR);
    const cv::Mat* out=&resized;
    if(im->encoding=="rgb8"){cv::cvtColor(resized,bgr,cv::COLOR_RGB2BGR);out=&bgr;}
    const auto stamp=int64_t(im->header.stamp.sec)*1000000000LL+im->header.stamp.nanosec;
    if((im->header.frame_id==last_frame&&stamp<=last_stamp)||std::chrono::steady_clock::now()-arrival>std::chrono::milliseconds(150)){++dropped_;continue;}
    if(shm_.write(out->data,w,h,im->width,im->height,stamp,im->header.frame_id)){++written_;last_stamp=stamp;last_frame=im->header.frame_id;}
    else ++dropped_;
   }catch(const std::exception&){++errors_;}
  }
 }
public:
 explicit RawPreviewProducer(const std::string& path):shm_(path,true){}
 ~RawPreviewProducer(){shutdown();}
 void start(){worker_=std::thread([this]{loop();});}
 void shutdown(){ {std::lock_guard<std::mutex> l(mutex_);stop_=true;pending_.reset();}cv_.notify_all();if(worker_.joinable())worker_.join();}
 void submit(Image::ConstSharedPtr im){
  Image::ConstSharedPtr old;
  std::unique_lock<std::mutex> l(mutex_,std::try_to_lock);
  if(!l||stop_){++dropped_;return;}
  if(pending_){++dropped_;old=std::move(pending_);}
  pending_=std::move(im);pending_at_=std::chrono::steady_clock::now();l.unlock();cv_.notify_one();
 }
 uint64_t written()const{return written_.load();}
 uint64_t dropped()const{return dropped_.load();}
 uint64_t errors()const{return errors_.load();}
};
}
