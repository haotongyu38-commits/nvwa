#pragma once
#include "trt_runtime.hpp"
#include "r9_roi_observation.hpp"
#ifdef NVWA_B123_HAS_SHA256
#include <openssl/sha.h>
#endif
namespace nvwa_trt {
// Dedicated raw trtexec plan. Dynamic input shape is set on every batch;
// max-size pinned host and device buffers are allocated once.
class R9RoiEngine {
  struct Stream {
    cudaStream_t value=nullptr;
    Stream(){checkCuda(cudaStreamCreateWithFlags(&value,cudaStreamNonBlocking),"R9 ROI stream");}
    ~Stream(){if(value)cudaStreamDestroy(value);}
  };
  Logger logger_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  Stream stream_;
  std::unique_ptr<GpuBuffer> input_,output_;
  std::unique_ptr<PinnedBuffer> host_in_,host_out_;
  std::string input_name_,output_name_;
  static bool inputShape(const nvinfer1::Dims& d,int b){
    return d.nbDims==4&&d.d[0]==b&&d.d[1]==3&&d.d[2]==r9_size&&d.d[3]==r9_size;
  }
  static bool outputShape(const nvinfer1::Dims& d,int b){
    return d.nbDims==3&&d.d[0]==b&&d.d[1]==r9_channels&&d.d[2]==r9_anchors;
  }
public:
  double wall_ms=0.,wait_ms=0.;
  std::string loaded_sha256;
  explicit R9RoiEngine(const std::string& path,bool audit_hash=false){
    std::ifstream file(path,std::ios::binary|std::ios::ate);
    if(!file)throw std::runtime_error("Cannot open R9 ROI engine: "+path);
    const auto len=file.tellg();
    if(len<=0||len>std::streamoff(1ULL<<30))throw std::runtime_error("Invalid R9 ROI engine size");
    std::vector<char> data(static_cast<size_t>(len));file.seekg(0);file.read(data.data(),data.size());
    if(!file)throw std::runtime_error("R9 ROI engine read failed");
#ifdef NVWA_B123_HAS_SHA256
    if(audit_hash){
      unsigned char digest[SHA256_DIGEST_LENGTH];
      if(SHA256(reinterpret_cast<const unsigned char*>(data.data()),data.size(),digest)){
        constexpr char hex[]="0123456789abcdef";
        for(unsigned char b:digest){loaded_sha256+=hex[b>>4];loaded_sha256+=hex[b&15];}
      }
    }
#else
    (void)audit_hash;
#endif
    runtime_.reset(nvinfer1::createInferRuntime(logger_));
    if(!runtime_)throw std::runtime_error("R9 ROI runtime failed");
    engine_.reset(runtime_->deserializeCudaEngine(data.data(),data.size()));
    if(!engine_||engine_->getNbIOTensors()!=2||engine_->getNbOptimizationProfiles()!=1)
      throw std::runtime_error("R9 ROI expects raw TensorRT plan with one dynamic profile and two I/O tensors");
    for(int i=0;i<engine_->getNbIOTensors();++i){
      const std::string name=engine_->getIOTensorName(i);
      if(engine_->getTensorDataType(name.c_str())!=nvinfer1::DataType::kFLOAT||
         engine_->getTensorLocation(name.c_str())!=nvinfer1::TensorLocation::kDEVICE||
         engine_->getTensorFormat(name.c_str())!=nvinfer1::TensorFormat::kLINEAR)
        throw std::runtime_error("R9 ROI requires FP32 linear device bindings");
      const auto mode=engine_->getTensorIOMode(name.c_str());
      if(mode==nvinfer1::TensorIOMode::kINPUT)input_name_=name;
      else if(mode==nvinfer1::TensorIOMode::kOUTPUT)output_name_=name;
    }
    if(input_name_!="images"||output_name_.empty())throw std::runtime_error("R9 ROI tensor names mismatch");
    using S=nvinfer1::OptProfileSelector;
    if(!inputShape(engine_->getProfileShape(input_name_.c_str(),0,S::kMIN),1)||
       !inputShape(engine_->getProfileShape(input_name_.c_str(),0,S::kOPT),4)||
       !inputShape(engine_->getProfileShape(input_name_.c_str(),0,S::kMAX),8))
      throw std::runtime_error("R9 ROI profile must be 1/4/8 x3x384x384");
    context_.reset(engine_->createExecutionContext());
    if(!context_||!context_->setOptimizationProfileAsync(0,stream_.value))
      throw std::runtime_error("R9 ROI context/profile failed");
    checkCuda(cudaStreamSynchronize(stream_.value),"R9 ROI profile sync");
    input_=std::make_unique<GpuBuffer>(r9_max_batch*r9_input_elements*sizeof(float));
    output_=std::make_unique<GpuBuffer>(r9_max_batch*r9_output_elements*sizeof(float));
    host_in_=std::make_unique<PinnedBuffer>(input_->bytes);
    host_out_=std::make_unique<PinnedBuffer>(output_->bytes);
    if(!context_->setTensorAddress(input_name_.c_str(),input_->pointer)||
       !context_->setTensorAddress(output_name_.c_str(),output_->pointer))
      throw std::runtime_error("R9 ROI binding failed");
    // Validate every allowed batch, not just the optimization batch.
    for(int b=1;b<=r9_max_batch;++b)if(!context_->setInputShape(input_name_.c_str(),nvinfer1::Dims4(b,3,r9_size,r9_size))||
       !outputShape(context_->getTensorShape(output_name_.c_str()),b))
      throw std::runtime_error("R9 ROI output must be [B,29,3024]");
    std::cerr<<"R9_ROI_ENGINE_READY profile=1/4/8 input=images output="<<output_name_<<"\n";
  }
  ~R9RoiEngine(){cudaStreamSynchronize(stream_.value);}
  float* input(int batch_index){return static_cast<float*>(host_in_->pointer)+size_t(batch_index)*r9_input_elements;}
  const float* infer(int b,int64_t timeout_ms){
    if(b<1||b>r9_max_batch)throw std::invalid_argument("R9 ROI batch");
    const auto begin=std::chrono::steady_clock::now();
    nvwa::GpuExecutionGuard guard(timeout_ms,"/tmp/nvwa_gpu0.r9_roi.inference.lock");
    wait_ms=double(guard.waitNs())*1e-6;
    if(!context_->setInputShape(input_name_.c_str(),nvinfer1::Dims4(b,3,r9_size,r9_size))||
       !outputShape(context_->getTensorShape(output_name_.c_str()),b))
      throw std::runtime_error("R9 ROI shape failed");
    try{
      checkCuda(cudaMemcpyAsync(input_->pointer,host_in_->pointer,size_t(b)*r9_input_elements*sizeof(float),
        cudaMemcpyHostToDevice,stream_.value),"R9 ROI H2D");
      if(!context_->enqueueV3(stream_.value))throw std::runtime_error("R9 ROI enqueue failed");
      checkCuda(cudaMemcpyAsync(host_out_->pointer,output_->pointer,size_t(b)*r9_output_elements*sizeof(float),
        cudaMemcpyDeviceToHost,stream_.value),"R9 ROI D2H");
      checkCuda(cudaStreamSynchronize(stream_.value),"R9 ROI sync");
    }catch(...){cudaStreamSynchronize(stream_.value);throw;}
    wall_ms=std::chrono::duration<double,std::milli>(std::chrono::steady_clock::now()-begin).count();
    return static_cast<const float*>(host_out_->pointer);
  }
};
}
