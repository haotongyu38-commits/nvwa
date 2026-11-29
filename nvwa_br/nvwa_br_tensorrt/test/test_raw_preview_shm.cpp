#include "raw_preview_shm.hpp"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <vector>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
int main(){
 char dir[]="/tmp/nvwa_raw_preview_XXXXXX";assert(mkdtemp(dir));
 std::string path=std::string(dir)+"/rgb";
 {
  nvwa_trt::RawPreviewShm reader(path,false);nvwa_trt::RawPreviewFrame frame;
  assert(!reader.read(frame));
  nvwa_trt::RawPreviewShm writer(path,true);
  assert(!reader.read(frame));
  std::vector<uint8_t> data(640*360*3,17);
  assert(writer.write(data.data(),640,360,1280,720,1234,"wrist_color_optical_frame"));
  assert(reader.read(frame));assert(frame.header.stamp_ns==1234);
  assert(frame.header.source_width==1280&&frame.header.source_height==720);
  assert(frame.pixels==data);assert(!reader.read(frame));
  for(int i=0;i<100;++i){
   data[0]=uint8_t(i);
   assert(writer.write(data.data(),640,360,1280,720,1235+i,"wrist_color_optical_frame"));
  }
  assert(reader.read(frame));assert(frame.header.sequence==101&&frame.pixels[0]==99);
  int fd=open(path.c_str(),O_RDONLY);assert(fd>=0);
  assert(flock(fd,LOCK_SH|LOCK_NB)==0);
  assert(!writer.write(data.data(),640,360,1280,720,9999,"wrist_color_optical_frame"));
  assert(flock(fd,LOCK_UN)==0);close(fd);
  assert(writer.write(data.data(),640,360,1280,720,9999,"wrist_color_optical_frame"));
  assert(reader.read(frame)&&frame.header.stamp_ns==9999);
 }
 assert(unlink(path.c_str())==0);assert(rmdir(dir)==0);
 std::puts("PASS raw SHM metadata, latest-only delivery, nonblocking contention, cleanup");
}
