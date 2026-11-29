#pragma once
// Local debug-only latest-frame mailbox. No ROS transport or control inputs.
// Linux x86_64, little endian: 32-byte header followed by packed BGR8.
#include <cstdint>
#include <cstddef>
#include <cstring>
#include <cerrno>
#include <stdexcept>
#include <system_error>
#include <string>
#include <fcntl.h>
#include <unistd.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <time.h>

namespace nvwa_trt {
struct PreviewHeader {
  uint64_t sequence, published_ns;
  uint32_t width,height,stride,bytes;
};
static_assert(sizeof(PreviewHeader)==32,"preview wire header must be 32 bytes");
struct PreviewTaskHeader { uint64_t sequence; int64_t stamp_ns; uint32_t bytes,reserved; };
static_assert(sizeof(PreviewTaskHeader)==24,"task trailer wire layout");
class PreviewShm {
public:
  static constexpr size_t capacity=640u*720u*3u;
  static constexpr size_t mapping_size=sizeof(PreviewHeader)+capacity;
  static constexpr size_t task_capacity=256u*1024u;
  static constexpr size_t task_mapping_size=mapping_size+sizeof(PreviewTaskHeader)+task_capacity;
  explicit PreviewShm(const std::string& path,bool with_task=false):size_(with_task?task_mapping_size:mapping_size) {
    fd_=::open(path.c_str(),O_RDWR|O_CREAT|O_EXCL|O_CLOEXEC|O_NOFOLLOW,0600);
    if(fd_<0)fail("open preview");
    if(::ftruncate(fd_,size_)!=0) {
      const int e=errno;::close(fd_);fd_=-1;errno=e;fail("resize preview");
    }
    void* m=::mmap(nullptr,size_,PROT_READ|PROT_WRITE,MAP_SHARED,fd_,0);
    if(m==MAP_FAILED) {
      const int e=errno;::close(fd_);fd_=-1;errno=e;fail("map preview");
    }
    data_=static_cast<uint8_t*>(m);
    // ftruncate on a newly created file gives a zero-filled header.
  }
  ~PreviewShm(){if(data_)::munmap(data_,size_);if(fd_>=0)::close(fd_);}
  PreviewShm(const PreviewShm&)=delete;
  PreviewShm& operator=(const PreviewShm&)=delete;
  bool write(const uint8_t* pixels,uint32_t width,uint32_t height,uint32_t stride,
      int64_t task_stamp=0,const uint8_t* task=nullptr,size_t task_bytes=0) {
    const uint64_t bytes=uint64_t(stride)*height;
    if(!pixels||!width||!height||width>640||height>720||
       stride!=width*3u||bytes>capacity)throw std::invalid_argument("invalid preview dimensions");
    if(::flock(fd_,LOCK_EX|LOCK_NB)!=0) {
      if(errno==EWOULDBLOCK||errno==EAGAIN||errno==EINTR)return false;
      fail("lock preview");
    }
    struct timespec ts{};
    if(::clock_gettime(CLOCK_MONOTONIC,&ts)!=0) {
      const int e=errno;::flock(fd_,LOCK_UN);errno=e;fail("preview clock");
    }
    PreviewHeader h{++sequence_,uint64_t(ts.tv_sec)*1000000000ull+uint64_t(ts.tv_nsec),
                    width,height,stride,static_cast<uint32_t>(bytes)};
    std::memcpy(data_+sizeof(h),pixels,bytes);
    if(size_==task_mapping_size){
      const uint32_t n=task&&task_stamp>0&&task_bytes<=task_capacity?static_cast<uint32_t>(task_bytes):0;
      PreviewTaskHeader th{h.sequence,n?task_stamp:0,n,0};
      if(n)std::memcpy(data_+mapping_size+sizeof(th),task,n);
      std::memcpy(data_+mapping_size,&th,sizeof(th));
    }
    std::memcpy(data_,&h,sizeof(h));
    last_published_ns_=h.published_ns;
    if(::flock(fd_,LOCK_UN)!=0)fail("unlock preview");
    return true;
  }
  uint64_t lastPublishedNs() const {return last_published_ns_;} // writer thread only
private:
  [[noreturn]] static void fail(const char* what){throw std::system_error(errno,std::generic_category(),what);}
  size_t size_;
  int fd_=-1;
  uint8_t* data_=nullptr;
  uint64_t sequence_=0,last_published_ns_=0;
};
} // namespace nvwa_trt
