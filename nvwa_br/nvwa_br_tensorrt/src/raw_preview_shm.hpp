#pragma once
// Local, debug-only BGR8 preview. One writer, multiple readers; never blocks on a
// busy peer. Acquisition metadata is preserved separately from display size.
#include <cstdint>
#include <cstring>
#include <cerrno>
#include <string>
#include <vector>
#include <stdexcept>
#include <system_error>
#include <fcntl.h>
#include <unistd.h>
#include <sys/file.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <time.h>
namespace nvwa_trt {
struct RawPreviewHeader {
 uint64_t sequence=0,published_ns=0;
 int64_t stamp_ns=0;
 uint32_t width=0,height=0,source_width=0,source_height=0,bytes=0;
 char frame[128]{};
};
struct RawPreviewFrame {RawPreviewHeader header;std::vector<uint8_t> pixels;};
inline uint64_t rawMonotonicNs(){
 timespec t{};if(clock_gettime(CLOCK_MONOTONIC,&t)!=0)return 0;
 return uint64_t(t.tv_sec)*1000000000ULL+uint64_t(t.tv_nsec);
}
class RawPreviewShm {
public:
 static constexpr size_t capacity=640u*720u*3u,mapping_size=sizeof(RawPreviewHeader)+capacity;
 explicit RawPreviewShm(std::string path,bool writer):path_(std::move(path)),writer_(writer){
  if(writer_){
   fd_=::open(path_.c_str(),O_RDWR|O_CREAT|O_EXCL|O_CLOEXEC|O_NOFOLLOW,0600);
   if(fd_<0)fail("create raw preview");
   if(::ftruncate(fd_,mapping_size)!=0){int e=errno;::close(fd_);fd_=-1;errno=e;fail("resize raw preview");}
   map_=::mmap(nullptr,mapping_size,PROT_READ|PROT_WRITE,MAP_SHARED,fd_,0);
   if(map_==MAP_FAILED){int e=errno;::close(fd_);fd_=-1;errno=e;fail("map raw preview");}
  }
 }
 ~RawPreviewShm(){if(map_!=MAP_FAILED)::munmap(map_,mapping_size);if(fd_>=0)::close(fd_);}
 RawPreviewShm(const RawPreviewShm&)=delete;RawPreviewShm& operator=(const RawPreviewShm&)=delete;
 bool write(const uint8_t* data,uint32_t w,uint32_t h,uint32_t sw,uint32_t sh,int64_t stamp,const std::string& frame){
  if(!writer_||!data||!w||!h||w>640||h>720||!sw||!sh||stamp<=0||frame.empty()||frame.size()>=128)return false;
  if(::flock(fd_,LOCK_EX|LOCK_NB)!=0)return false;
  RawPreviewHeader x{};x.sequence=++seq_;x.published_ns=rawMonotonicNs();x.stamp_ns=stamp;
  x.width=w;x.height=h;x.source_width=sw;x.source_height=sh;x.bytes=w*h*3u;
  std::memcpy(x.frame,frame.data(),frame.size());
  std::memcpy(static_cast<uint8_t*>(map_)+sizeof(x),data,x.bytes);
  std::memcpy(map_,&x,sizeof(x));::flock(fd_,LOCK_UN);return true;
 }
 bool read(RawPreviewFrame& out){
  if(writer_||!connect()||::flock(fd_,LOCK_SH|LOCK_NB)!=0)return false;
  RawPreviewHeader h{};std::memcpy(&h,map_,sizeof(h));
  bool good=h.sequence&&h.sequence!=seq_&&h.width&&h.height&&h.width<=640&&h.height<=720&&
   h.source_width&&h.source_height&&h.bytes==h.width*h.height*3u&&h.bytes<=capacity&&
   h.stamp_ns>0&&h.frame[0]&&std::memchr(h.frame,0,sizeof(h.frame));
  try{if(good){out.pixels.resize(h.bytes);std::memcpy(out.pixels.data(),static_cast<uint8_t*>(map_)+sizeof(h),h.bytes);out.header=h;seq_=h.sequence;}}
  catch(...){::flock(fd_,LOCK_UN);throw;}
  ::flock(fd_,LOCK_UN);return good;
 }
private:
 bool connect(){
  if(map_!=MAP_FAILED)return true;
  int f=::open(path_.c_str(),O_RDONLY|O_CLOEXEC|O_NOFOLLOW);if(f<0)return false;
  struct stat st{};if(::fstat(f,&st)||st.st_size!=off_t(mapping_size)){::close(f);return false;}
  void* p=::mmap(nullptr,mapping_size,PROT_READ,MAP_SHARED,f,0);if(p==MAP_FAILED){::close(f);return false;}
  fd_=f;map_=p;return true;
 }
 [[noreturn]] static void fail(const char* what){throw std::system_error(errno,std::generic_category(),what);}
 std::string path_;bool writer_;int fd_=-1;void* map_=MAP_FAILED;uint64_t seq_=0;
};
}
