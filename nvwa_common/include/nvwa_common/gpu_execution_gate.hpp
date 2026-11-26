#pragma once
#include <cerrno>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <stdexcept>
#include <string>
#include <sys/file.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
namespace nvwa {
class GpuAdmissionTimeout final : public std::runtime_error {
public:
  GpuAdmissionTimeout():std::runtime_error("GPU_ADMISSION_TIMEOUT"){}
};
// Host-local cross-process admission gate for a single CUDA device.
// The kernel releases flock automatically if a process exits while holding it.
class GpuExecutionGuard {
public:
  explicit GpuExecutionGuard(int64_t timeout_ms=1000,const std::string& requested_path={}) {
    if(timeout_ms < -1)throw std::invalid_argument("GPU lock timeout must be -1 or nonnegative");
    path_=requested_path;
    if(path_.empty()){
      const char* configured=std::getenv("NVWA_GPU_LOCK_PATH");
      path_=(configured&&*configured)?configured:"/tmp/nvwa_gpu0.inference.lock";
    }
    fd_=::open(path_.c_str(),O_CREAT|O_RDWR|O_CLOEXEC|O_NOFOLLOW,0660);
    if(fd_<0)throw std::runtime_error(std::string("GPU_LOCK_OPEN: ")+std::strerror(errno));
    struct stat st{};
    const int stat_result=::fstat(fd_,&st);
    if(stat_result!=0||!S_ISREG(st.st_mode)){
      const int error=stat_result!=0?errno:0;
      ::close(fd_);fd_=-1;
      throw std::runtime_error(std::string("GPU_LOCK_FILE_INVALID: ")+
        (error?std::strerror(error):"not a regular file"));
    }
    const auto begin=std::chrono::steady_clock::now();
    const auto deadline=timeout_ms<0?std::chrono::steady_clock::time_point::max():
      begin+std::chrono::milliseconds(timeout_ms);
    for(;;){
      if(::flock(fd_,LOCK_EX|LOCK_NB)==0){
        acquired_=std::chrono::steady_clock::now();
        wait_ns_=std::chrono::duration_cast<std::chrono::nanoseconds>(acquired_-begin).count();
        return;
      }
      const int error=errno;
      if(error==EINTR)continue;
      if(error!=EWOULDBLOCK&&error!=EAGAIN){
        ::close(fd_);fd_=-1;
        throw std::runtime_error(std::string("GPU_LOCK_ACQUIRE: ")+std::strerror(error));
      }
      if(timeout_ms>=0&&std::chrono::steady_clock::now()>=deadline){
        ::close(fd_);fd_=-1;
        throw GpuAdmissionTimeout();
      }
      std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
  }
  ~GpuExecutionGuard(){if(fd_>=0){::flock(fd_,LOCK_UN);::close(fd_);}}
  GpuExecutionGuard(const GpuExecutionGuard&)=delete;
  GpuExecutionGuard& operator=(const GpuExecutionGuard&)=delete;
  int64_t waitNs()const{return wait_ns_;}
  int64_t holdNs()const{
    if(fd_<0)return 0;
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::steady_clock::now()-acquired_).count();
  }
  const std::string& path()const{return path_;}
private:
  int fd_=-1;
  int64_t wait_ns_=0;
  std::string path_;
  std::chrono::steady_clock::time_point acquired_{};
};
} // namespace nvwa
