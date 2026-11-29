#pragma once
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <nvwa_common/yolo_pose_decode.hpp>
#include <nvwa_common/gpu_execution_gate.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/core.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <array>
#include <cmath>
#include <cstring>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace nvwa_trt {
// B53 launcher explicitly sets this to 0 by default. Other launchers
// retain their existing telemetry behavior when the variable is unset.
inline bool periodicGpuConsoleEnabled(){
  const char* flag=std::getenv("B53_CONSOLE_STATS");
  return !flag||std::string(flag)=="1";
}
class Logger final : public nvinfer1::ILogger {
  void log(Severity s,const char* msg) noexcept override {
    if(s<=Severity::kWARNING) std::cerr<<"[TensorRT] "<<msg<<"\n";
  }
};
inline void checkCuda(cudaError_t e,const char* label) {
  if(e!=cudaSuccess) throw std::runtime_error(std::string(label)+": "+cudaGetErrorString(e));
}
struct GpuBuffer {
  void* pointer=nullptr;
  size_t bytes=0;
  explicit GpuBuffer(size_t size):bytes(size) {checkCuda(cudaMalloc(&pointer,size),"cudaMalloc");}
  ~GpuBuffer(){if(pointer)cudaFree(pointer);}
  GpuBuffer(const GpuBuffer&)=delete;GpuBuffer& operator=(const GpuBuffer&)=delete;
};
// Persistent page-locked staging: async copies do not depend on pageable
// memory staging performed by the CUDA driver. Allocated once per aux engine.
struct PinnedBuffer {
  void* pointer=nullptr;
  explicit PinnedBuffer(size_t bytes){checkCuda(cudaMallocHost(&pointer,bytes),"cudaMallocHost");}
  ~PinnedBuffer(){if(pointer)cudaFreeHost(pointer);}
  PinnedBuffer(const PinnedBuffer&)=delete;PinnedBuffer& operator=(const PinnedBuffer&)=delete;
};
struct Engine {
  Logger logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  std::unique_ptr<GpuBuffer> input,output;
  std::string input_name,output_name;
  int width=0,height=0;
  size_t anchors=0,channels=0;
  bool channels_first=false;
  cudaStream_t stream=nullptr;
  cudaEvent_t gpu_start_event=nullptr,gpu_end_event=nullptr;
  std::unique_ptr<PinnedBuffer> host_input,host_output;
  std::vector<float> reusable_output;
  cudaGraphExec_t graph_exec=nullptr;
  bool graph_requested=false,graph_attempted=false;
  std::atomic<bool> graph_active{false};
  std::atomic<double> last_enqueue_ms{0};
  std::string model_name="unknown";
  size_t gpu_free_before_bytes=0,gpu_free_after_bytes=0,gpu_total_bytes=0;
  std::atomic<double> last_gpu_wait_ms{0},last_gpu_stream_ms{0},last_gpu_lock_ms{0};
  std::atomic<uint64_t> gpu_inference_count{0};
  ~Engine(){
    if(stream)cudaStreamSynchronize(stream);
    if(graph_exec)cudaGraphExecDestroy(graph_exec);
    if(gpu_start_event)cudaEventDestroy(gpu_start_event);
    if(gpu_end_event)cudaEventDestroy(gpu_end_event);
    if(stream)cudaStreamDestroy(stream);
  }
  explicit Engine(const std::string& path,size_t channel_count=31,bool multiclass_detect=false,
      const std::string& model="unknown",bool low_priority=false,bool fast_aux=false):channels(channel_count),graph_requested(fast_aux),model_name(model) {
    if(multiclass_detect ? (channels<6||channels>20) : (channels!=31&&channels!=5&&channels!=32))
      throw std::invalid_argument("Unsupported raw tensor channel count");
    std::ifstream file(path,std::ios::binary|std::ios::ate);
    if(!file)throw std::runtime_error("Cannot open TensorRT engine: "+path);
    checkCuda(cudaMemGetInfo(&gpu_free_before_bytes,&gpu_total_bytes),"GPU memory before engine load");
    auto length=file.tellg();
    if(length<=0||length>std::streamoff(1ULL<<30))throw std::runtime_error("Empty or oversized engine");
    std::vector<char> serialized(static_cast<size_t>(length));
    file.seekg(0);file.read(serialized.data(),serialized.size());
    if(!file)throw std::runtime_error("Engine read error");
    runtime.reset(nvinfer1::createInferRuntime(logger));
    if(!runtime)throw std::runtime_error("createInferRuntime failed");
    // Identify the Ultralytics JSON prefix before the first deserialize.
    size_t plan_offset=0;
    if(serialized.size()>6){
      const auto* b=reinterpret_cast<const unsigned char*>(serialized.data());
      const uint32_t n=uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);
      if(n>=2&&n<=1048576&&size_t(n)+4<serialized.size()&&serialized[4]=='{'&&serialized[3+n]=='}')
        plan_offset=size_t(n)+4;
    }
    engine.reset(runtime->deserializeCudaEngine(serialized.data()+plan_offset,serialized.size()-plan_offset));
    if(!engine)throw std::runtime_error("TensorRT deserialize failed (version/GPU mismatch?)");
    if(engine->getNbIOTensors()!=2)
      throw std::runtime_error("Expected exactly 1 input and 1 raw output tensor");
    for(int i=0;i<engine->getNbIOTensors();++i){
      const std::string name=engine->getIOTensorName(i);
      const auto mode=engine->getTensorIOMode(name.c_str());
      const auto dtype=engine->getTensorDataType(name.c_str());
      if(engine->getTensorLocation(name.c_str())!=nvinfer1::TensorLocation::kDEVICE||engine->getTensorFormat(name.c_str())!=nvinfer1::TensorFormat::kLINEAR)
        throw std::runtime_error("Expected linear device I/O");
      if(dtype!=nvinfer1::DataType::kFLOAT)
        throw std::runtime_error("I/O must be float32 bindings; rebuild engine or add dtype adapter");
      if(mode==nvinfer1::TensorIOMode::kINPUT)input_name=name;
      else output_name=name;
    }
    if(input_name.empty()||output_name.empty())throw std::runtime_error("I/O tensor names missing");
    auto dims=engine->getTensorShape(input_name.c_str());
    if(dims.nbDims!=4 || dims.d[0]!=1 || dims.d[1]!=3 ||
       dims.d[2]<=0 || dims.d[3]<=0)
      throw std::runtime_error("Require static NCHW float32 [1,3,H,W] engine");
    if(dims.d[2]>2048||dims.d[3]>2048)throw std::runtime_error("Input dimensions exceed runtime budget");
    height=int(dims.d[2]);width=int(dims.d[3]);
    context.reset(engine->createExecutionContext());
    if(!context)throw std::runtime_error("createExecutionContext failed");
    auto output_dims=context->getTensorShape(output_name.c_str());
    if(output_dims.nbDims!=3 || output_dims.d[0]!=1)
      throw std::runtime_error("Require rank-3 raw output tensor");
    if(output_dims.d[1]==static_cast<int64_t>(channels)&&output_dims.d[2]==static_cast<int64_t>(channels))throw std::runtime_error("Ambiguous output axes");
    if(output_dims.d[1]==static_cast<int64_t>(channels) && output_dims.d[2]>0){
      channels_first=true;anchors=size_t(output_dims.d[2]);
    }else if(output_dims.d[2]==static_cast<int64_t>(channels) && output_dims.d[1]>0){
      channels_first=false;anchors=size_t(output_dims.d[1]);
    }else throw std::runtime_error("Output shape not expected raw YOLO layout");
    if(anchors>100000)throw std::runtime_error("Output anchor count exceeds runtime budget");
    input=std::make_unique<GpuBuffer>(size_t(3)*height*width*sizeof(float));
    output=std::make_unique<GpuBuffer>(channels*anchors*sizeof(float));
    if(!context->setTensorAddress(input_name.c_str(),input->pointer) ||
       !context->setTensorAddress(output_name.c_str(),output->pointer))
      throw std::runtime_error("setTensorAddress failed");
    if(low_priority){int least=0,greatest=0;checkCuda(cudaDeviceGetStreamPriorityRange(&least,&greatest),"CUDA priority range");
      checkCuda(cudaStreamCreateWithPriority(&stream,cudaStreamNonBlocking,least),"low priority auxiliary stream");}
    else checkCuda(cudaStreamCreateWithFlags(&stream,fast_aux?cudaStreamNonBlocking:cudaStreamDefault),"cudaStreamCreate");
    if(fast_aux){host_input=std::make_unique<PinnedBuffer>(input->bytes);host_output=std::make_unique<PinnedBuffer>(output->bytes);}
    checkCuda(cudaEventCreate(&gpu_start_event),"cudaEventCreate start");
    checkCuda(cudaEventCreate(&gpu_end_event),"cudaEventCreate end");
    size_t total_after=0;
    checkCuda(cudaMemGetInfo(&gpu_free_after_bytes,&total_after),"GPU memory after engine load");
    if(total_after)gpu_total_bytes=total_after;
    std::cerr<<"NVWA_GPU_MEMORY model="<<model_name<<" total_bytes="<<gpu_total_bytes
      <<" free_before_bytes="<<gpu_free_before_bytes<<" free_after_bytes="<<gpu_free_after_bytes
      <<" load_delta_bytes="<<(gpu_free_before_bytes>gpu_free_after_bytes?
        gpu_free_before_bytes-gpu_free_after_bytes:0)<<"\n";
  }
  // Fixed binding addresses and static shapes. Capture only enqueueV3;
  // transfers and timing events remain outside the graph. One context/stream
  // is owned by one inference worker, and no graph is shared across engines.
  void prepareGraph(){
    if(!graph_requested||graph_attempted)return;
    graph_attempted=true;
    if(!context->enqueueV3(stream))throw std::runtime_error("TensorRT graph warmup failed");
    checkCuda(cudaStreamSynchronize(stream),"graph warmup sync");
    auto begin=cudaStreamBeginCapture(stream,cudaStreamCaptureModeThreadLocal);
    if(begin==cudaSuccess){
      bool enqueued=context->enqueueV3(stream);
      cudaGraph_t graph=nullptr;auto end=cudaStreamEndCapture(stream,&graph);
      if(enqueued&&end==cudaSuccess&&graph){
        // CUDA 12 removed the old error-node/log-buffer overload.
#if CUDART_VERSION >= 12000
        auto made=cudaGraphInstantiate(&graph_exec,graph,0ULL);
#else
        auto made=cudaGraphInstantiate(&graph_exec,graph,nullptr,nullptr,0);
#endif
        if(made==cudaSuccess)graph_active=true;
        else if(graph_exec){cudaGraphExecDestroy(graph_exec);graph_exec=nullptr;}
      }
      if(graph)cudaGraphDestroy(graph);
    }
    if(!graph_active){
      // Unsupported graph capture is not a CPU fallback: ordinary enqueueV3.
      (void)cudaGetLastError();
      checkCuda(cudaStreamSynchronize(stream),"recover from graph capture");
      std::cerr<<"[TensorRT] "<<model_name<<" CUDA graph unavailable; using enqueueV3\n";
    }
  }
  const float* execute(const std::vector<float>& chw,std::vector<float>& values,int64_t gpu_wait_budget_ms,
      const std::string& gpu_lock_path) {
    if(chw.size()!=size_t(3)*height*width)throw std::runtime_error("input size mismatch");
    if(!host_output)values.resize(channels*anchors);
    nvwa::GpuExecutionGuard admission(gpu_wait_budget_ms,gpu_lock_path);
    last_gpu_wait_ms.store(double(admission.waitNs())*1e-6);
    try{
      const void* src=chw.data();void* dst=values.data();
      if(host_input){std::memcpy(host_input->pointer,chw.data(),input->bytes);src=host_input->pointer;dst=host_output->pointer;}
      if(graph_requested&&!graph_attempted){
        checkCuda(cudaMemcpyAsync(input->pointer,src,input->bytes,cudaMemcpyHostToDevice,stream),"graph warmup input");
        prepareGraph();
      }
      checkCuda(cudaEventRecord(gpu_start_event,stream),"GPU event start");
      checkCuda(cudaMemcpyAsync(input->pointer,src,input->bytes,
                   cudaMemcpyHostToDevice,stream),"copy H2D");
      auto enq=std::chrono::steady_clock::now();
      if(graph_active)checkCuda(cudaGraphLaunch(graph_exec,stream),"CUDA graph launch");
      else if(!context->enqueueV3(stream))throw std::runtime_error("enqueueV3 failed");
      last_enqueue_ms.store(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-enq).count());
      checkCuda(cudaMemcpyAsync(dst,output->pointer,output->bytes,
                   cudaMemcpyDeviceToHost,stream),"copy D2H");
      checkCuda(cudaEventRecord(gpu_end_event,stream),"GPU event end");
      checkCuda(cudaEventSynchronize(gpu_end_event),"GPU event synchronize");
      float elapsed_ms=0;
      checkCuda(cudaEventElapsedTime(&elapsed_ms,gpu_start_event,gpu_end_event),"GPU event elapsed");
      last_gpu_stream_ms.store(elapsed_ms);
      // End event is after D2H; a second stream synchronization is redundant.
    }catch(...){cudaStreamSynchronize(stream);throw;}
    last_gpu_lock_ms.store(double(admission.holdNs())*1e-6);
    const auto count=gpu_inference_count.fetch_add(1)+1;
    if(count%100==0&&periodicGpuConsoleEnabled())std::cerr<<"NVWA_GPU_INFERENCE model="<<model_name<<" count="<<count
      <<" wait_ms="<<last_gpu_wait_ms.load()<<" stream_ms="<<last_gpu_stream_ms.load()
      <<" lock_hold_ms="<<last_gpu_lock_ms.load()<<"\n";
    return host_output?static_cast<const float*>(host_output->pointer):values.data();
  }
  // View is valid until next inference/destruction. Caller must own the engine
  // exclusively and finish decode before enqueueing the next image.
  const float* inferView(const std::vector<float>& chw,int64_t budget,const std::string& lock){
    return execute(chw,reusable_output,budget,lock);
  }
  std::vector<float> infer(const std::vector<float>& chw,int64_t budget=1000,const std::string& lock={}){
    std::vector<float> values;
    auto ptr=execute(chw,values,budget,lock);
    if(host_output)values.assign(ptr,ptr+channels*anchors);
    return values;
  }
};
inline void selfCheck(Engine& e,int runs){
  if(runs<1||runs>200)throw std::invalid_argument("model_check_runs must be 1..200");
  std::vector<float> input(size_t(3)*e.width*e.height,114.f/255.f);
  auto run=[&]{auto y=e.infer(input,-1);if(y.size()!=e.channels*e.anchors||
      !std::all_of(y.begin(),y.end(),[](float v){return std::isfinite(v);}))throw std::runtime_error("Nonfinite model output");};
  for(int i=0;i<3;++i)run();
  std::vector<double> ms;
  for(int i=0;i<runs;++i){
    auto start=std::chrono::steady_clock::now();run();
    ms.push_back(std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-start).count());
  }
  std::sort(ms.begin(),ms.end());
  std::cout<<"MODEL_CHECK_PASS model="<<e.model_name<<" TensorRT input="<<e.width<<"x"<<e.height<<" channels="<<e.channels
           <<" anchors="<<e.anchors<<" runs="<<runs<<" p50_ms="<<ms[(ms.size()-1)/2]
           <<" p95_ms="<<ms[size_t(std::ceil(.95*ms.size()))-1]<<" max_ms="<<ms.back()
           <<" gpu_wait_last_ms="<<e.last_gpu_wait_ms.load()
           <<" gpu_stream_last_ms="<<e.last_gpu_stream_ms.load()
           <<" gpu_lock_hold_last_ms="<<e.last_gpu_lock_ms.load()
           <<" gpu_free_after_load_bytes="<<e.gpu_free_after_bytes
           <<" gpu_total_bytes="<<e.gpu_total_bytes<<"\n";
}
struct Letterboxed {
  std::vector<float> chw;
  nvwa::LetterboxTransform info;
};
inline Letterboxed preprocess(const sensor_msgs::msg::Image& m,int netW,int netH) {
  if(m.is_bigendian||m.width==0||m.height==0||m.width>4096||m.height>4096 ||
    (m.encoding!="bgr8"&&m.encoding!="rgb8") ||
    m.step<m.width*3u || m.data.size()<size_t(m.step)*m.height)
    throw std::runtime_error("Only valid RGB8/BGR8 images supported");
  cv::Mat raw(int(m.height),int(m.width),CV_8UC3,
              const_cast<uint8_t*>(m.data.data()),m.step);
  cv::Mat rgb;
  if(m.encoding=="bgr8")cv::cvtColor(raw,rgb,cv::COLOR_BGR2RGB);
  else rgb=raw;
  const float scale=std::min(float(netW)/m.width,float(netH)/m.height);
  const int resizedW=std::max(1,int(std::round(m.width*scale)));
  const int resizedH=std::max(1,int(std::round(m.height*scale)));
  const int left=(netW-resizedW)/2, top=(netH-resizedH)/2;
  cv::Mat resized,letterboxed(netH,netW,CV_8UC3,cv::Scalar(114,114,114));
  cv::resize(rgb,resized,cv::Size(resizedW,resizedH),0,0,cv::INTER_LINEAR);
  resized.copyTo(letterboxed(cv::Rect(left,top,resizedW,resizedH)));
  Letterboxed out;
  out.info={scale,float(left),float(top)};
  const int plane=netW*netH;
  out.chw.resize(3*size_t(plane));
  // Split the independent rows across OpenCV's CPU parallel backend. The
  // former per-pixel Mat::at loop serialized all 2.7M channel writes.
  constexpr float inv255=1.0f/255.0f;
  cv::parallel_for_(cv::Range(0,netH),[&](const cv::Range& rows){
    for(int y=rows.start;y<rows.end;++y){
      const auto* src=letterboxed.ptr<cv::Vec3b>(y);
      float* r=out.chw.data()+size_t(y)*netW;
      float* g=out.chw.data()+size_t(plane)+size_t(y)*netW;
      float* b=out.chw.data()+size_t(2)*plane+size_t(y)*netW;
      for(int x=0;x<netW;++x){
        r[x]=src[x][0]*inv255;
        g[x]=src[x][1]*inv255;
        b[x]=src[x][2]*inv255;
      }
    }
  });
  return out;
}
}
