#pragma once
#include "trt_runtime.hpp"
#include <nvwa_common/yolo_seg_decode.hpp>
#include <set>

namespace nvwa_trt {
// Independent three-binding raw segmentation runtime. Manifest must provide
// exact tensor names, class count and prototype count; no Pose fallback.
class SegEngine {
  struct Stream {
    cudaStream_t value=nullptr;
    Stream(){checkCuda(cudaStreamCreate(&value),"seg stream");}
    ~Stream(){if(value)cudaStreamDestroy(value);}
    Stream(const Stream&)=delete;
    Stream& operator=(const Stream&)=delete;
  };
  Logger logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  std::unique_ptr<GpuBuffer> in_,det_,proto_;
  std::unique_ptr<Stream> stream_;
  cudaEvent_t gpu_start_event_=nullptr,gpu_end_event_=nullptr;
  size_t gpu_free_before_bytes_=0,gpu_free_after_bytes_=0,gpu_total_bytes_=0;
  double last_gpu_wait_ms_=0,last_gpu_stream_ms_=0,last_gpu_lock_ms_=0;
  uint64_t gpu_inference_count_=0;
  size_t classes_,masks_,anchors_=0,channels_=0;
  bool channels_first_=false;
  int pw_=0,ph_=0;
public:
  int width=0,height=0;
  bool isR9Layout() const {return width==640&&height==640&&anchors_==8400&&channels_first_&&channels_==39&&pw_==160&&ph_==160;}
  SegEngine(const std::string& path,const std::string& input_name,
      const std::string& detection_name,const std::string& prototype_name,
      size_t classes,size_t masks):classes_(classes),masks_(masks){
    if(path.empty()||input_name.empty()||detection_name.empty()||prototype_name.empty()||
       std::set<std::string>{input_name,detection_name,prototype_name}.size()!=3||
       classes<1||classes>128||masks<1||masks>64)
      throw std::invalid_argument("Explicit Seg tensor manifest required");
    channels_=4+classes+masks;
    checkCuda(cudaMemGetInfo(&gpu_free_before_bytes_,&gpu_total_bytes_),"Seg GPU memory before load");
    std::ifstream f(path,std::ios::binary|std::ios::ate);
    if(!f)throw std::runtime_error("Cannot open Seg engine");
    auto len=f.tellg();
    if(len<=0||len>std::streamoff(1ULL<<30))throw std::runtime_error("Invalid Seg engine size");
    std::vector<char> data(static_cast<size_t>(len));
    f.seekg(0);f.read(data.data(),data.size());
    if(!f)throw std::runtime_error("Seg engine read error");
    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if(!runtime_)throw std::runtime_error("Seg runtime creation failed");
    size_t plan_offset=0;
    if(data.size()>6){
      const auto* b=reinterpret_cast<const unsigned char*>(data.data());
      const uint32_t n=uint32_t(b[0])|(uint32_t(b[1])<<8)|(uint32_t(b[2])<<16)|(uint32_t(b[3])<<24);
      if(n>=2&&n<=1048576&&size_t(n)+4<data.size()&&data[4]=='{'&&data[3+n]=='}')
        plan_offset=size_t(n)+4;
    }
    engine_.reset(runtime_->deserializeCudaEngine(data.data()+plan_offset,data.size()-plan_offset));
    if(!engine_||engine_->getNbIOTensors()!=3)throw std::runtime_error("Require one input and two Seg outputs");
    std::set<std::string> seen;
    for(int i=0;i<engine_->getNbIOTensors();++i){
      const std::string name=engine_->getIOTensorName(i);
      if(name!=input_name&&name!=detection_name&&name!=prototype_name)
        throw std::runtime_error("Unexpected Seg tensor name");
      seen.insert(name);
      const auto mode=engine_->getTensorIOMode(name.c_str());
      if(mode!=(name==input_name?nvinfer1::TensorIOMode::kINPUT:nvinfer1::TensorIOMode::kOUTPUT)||
         engine_->getTensorDataType(name.c_str())!=nvinfer1::DataType::kFLOAT||
         engine_->getTensorLocation(name.c_str())!=nvinfer1::TensorLocation::kDEVICE||
         engine_->getTensorFormat(name.c_str())!=nvinfer1::TensorFormat::kLINEAR)
        throw std::runtime_error("Seg requires named linear float32 device bindings");
    }
    if(seen.size()!=3)throw std::runtime_error("Duplicate Seg tensor");
    const auto id=engine_->getTensorShape(input_name.c_str());
    const auto dd=engine_->getTensorShape(detection_name.c_str());
    const auto pd=engine_->getTensorShape(prototype_name.c_str());
    if(id.nbDims!=4||id.d[0]!=1||id.d[1]!=3||id.d[2]<1||id.d[2]>2048||id.d[3]<1||id.d[3]>2048||
       dd.nbDims!=3||dd.d[0]!=1||pd.nbDims!=4||pd.d[0]!=1||
       pd.d[1]!=static_cast<int64_t>(masks_)||pd.d[2]<1||pd.d[2]>512||pd.d[3]<1||pd.d[3]>512)
      throw std::runtime_error("Seg static batch-1 NCHW contract mismatch");
    height=int(id.d[2]);width=int(id.d[3]);ph_=int(pd.d[2]);pw_=int(pd.d[3]);
    const auto c=static_cast<int64_t>(channels_);
    if(dd.d[1]==c&&dd.d[2]==c)throw std::runtime_error("Ambiguous Seg detection axes");
    if(dd.d[1]==c&&dd.d[2]>0){channels_first_=true;anchors_=size_t(dd.d[2]);}
    else if(dd.d[2]==c&&dd.d[1]>0){anchors_=size_t(dd.d[1]);}
    else throw std::runtime_error("Seg detection channel mismatch");
    if(anchors_>100000)throw std::runtime_error("Seg anchor budget exceeded");
    context_.reset(engine_->createExecutionContext());
    if(!context_)throw std::runtime_error("Seg context creation failed");
    in_=std::make_unique<GpuBuffer>(size_t(3)*height*width*sizeof(float));
    det_=std::make_unique<GpuBuffer>(channels_*anchors_*sizeof(float));
    proto_=std::make_unique<GpuBuffer>(masks_*size_t(pw_)*ph_*sizeof(float));
    if(!context_->setTensorAddress(input_name.c_str(),in_->pointer)||
       !context_->setTensorAddress(detection_name.c_str(),det_->pointer)||
       !context_->setTensorAddress(prototype_name.c_str(),proto_->pointer))
      throw std::runtime_error("Seg tensor address setup failed");
    stream_=std::make_unique<Stream>();
    checkCuda(cudaEventCreate(&gpu_start_event_),"Seg event create start");
    checkCuda(cudaEventCreate(&gpu_end_event_),"Seg event create end");
    size_t total_after=0;
    checkCuda(cudaMemGetInfo(&gpu_free_after_bytes_,&total_after),"Seg GPU memory after load");
    if(total_after)gpu_total_bytes_=total_after;
    std::cerr<<"NVWA_GPU_MEMORY model=seg total_bytes="<<gpu_total_bytes_
      <<" free_before_bytes="<<gpu_free_before_bytes_<<" free_after_bytes="<<gpu_free_after_bytes_
      <<" load_delta_bytes="<<(gpu_free_before_bytes_>gpu_free_after_bytes_?
        gpu_free_before_bytes_-gpu_free_after_bytes_:0)<<"\n";
  }
  ~SegEngine(){
    if(gpu_start_event_)cudaEventDestroy(gpu_start_event_);
    if(gpu_end_event_)cudaEventDestroy(gpu_end_event_);
  }
  struct Output{std::vector<float> detections,prototypes;};
  Output infer(const std::vector<float>& chw,int64_t gpu_wait_budget_ms=1000,
      const std::string& gpu_lock_path={}){
    if(chw.size()!=size_t(3)*height*width)throw std::runtime_error("Seg input length mismatch");
    Output o{std::vector<float>(channels_*anchors_),std::vector<float>(masks_*size_t(pw_)*ph_)};
    const auto stream=stream_->value;
    nvwa::GpuExecutionGuard admission(gpu_wait_budget_ms,gpu_lock_path);
    last_gpu_wait_ms_=double(admission.waitNs())*1e-6;
    try{
      checkCuda(cudaEventRecord(gpu_start_event_,stream),"Seg event start");
      checkCuda(cudaMemcpyAsync(in_->pointer,chw.data(),in_->bytes,cudaMemcpyHostToDevice,stream),"Seg H2D");
      if(!context_->enqueueV3(stream))throw std::runtime_error("Seg enqueue failed");
      checkCuda(cudaMemcpyAsync(o.detections.data(),det_->pointer,det_->bytes,cudaMemcpyDeviceToHost,stream),"Seg detections D2H");
      checkCuda(cudaMemcpyAsync(o.prototypes.data(),proto_->pointer,proto_->bytes,cudaMemcpyDeviceToHost,stream),"Seg prototypes D2H");
      checkCuda(cudaEventRecord(gpu_end_event_,stream),"Seg event end");
      checkCuda(cudaEventSynchronize(gpu_end_event_),"Seg event synchronize");
      float elapsed_ms=0;
      checkCuda(cudaEventElapsedTime(&elapsed_ms,gpu_start_event_,gpu_end_event_),"Seg event elapsed");
      last_gpu_stream_ms_=elapsed_ms;
      checkCuda(cudaStreamSynchronize(stream),"Seg sync");
    }catch(...){cudaStreamSynchronize(stream);throw;}
    last_gpu_lock_ms_=double(admission.holdNs())*1e-6;
    ++gpu_inference_count_;
    if(gpu_inference_count_%100==0&&periodicGpuConsoleEnabled())std::cerr<<"NVWA_GPU_INFERENCE model=seg count="<<gpu_inference_count_
      <<" wait_ms="<<last_gpu_wait_ms_<<" stream_ms="<<last_gpu_stream_ms_
      <<" lock_hold_ms="<<last_gpu_lock_ms_<<"\n";
    return o;
  }
  double lastGpuWaitMs()const{return last_gpu_wait_ms_;}
  double lastGpuStreamMs()const{return last_gpu_stream_ms_;}
  double lastGpuLockHoldMs()const{return last_gpu_lock_ms_;}
  size_t gpuFreeAfterLoadBytes()const{return gpu_free_after_bytes_;}
  size_t gpuTotalBytes()const{return gpu_total_bytes_;}
  nvwa::SegFrame decode(const Output& o,nvwa::LetterboxTransform lb,int iw,int ih,float conf=.5f,float iou=.5f,
      nvwa::SegDecodePolicy policy=nvwa::SegDecodePolicy::Strict,float proposal_max_conf=0.f)const{
    return nvwa::decodeSegBuffer(o.detections,anchors_,classes_,masks_,channels_first_,
      o.prototypes,pw_,ph_,width,height,iw,ih,lb,conf,iou,policy,proposal_max_conf);
  }
};
} // namespace nvwa_trt
