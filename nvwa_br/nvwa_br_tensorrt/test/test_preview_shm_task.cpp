#include "preview_shm.hpp"
#include <cassert>
#include <cstdio>
#include <vector>
#include <thread>
#include <atomic>
#include <sys/stat.h>
using namespace nvwa_trt;
int main(){
 const auto path=std::string("/tmp/b54-shm-test-")+std::to_string(getpid());
 const auto legacy=path+"-legacy";
 std::vector<uint8_t> pixels(640*720*3,1);
 {
   PreviewShm old(legacy);
   struct stat st{};assert(stat(legacy.c_str(),&st)==0&&size_t(st.st_size)==PreviewShm::mapping_size);
   assert(old.write(pixels.data(),640,720,1920));
 }
 unlink(legacy.c_str());
 PreviewShm writer(path,true);
 int fd=open(path.c_str(),O_RDONLY);assert(fd>=0);
 auto* mem=static_cast<const uint8_t*>(mmap(nullptr,PreviewShm::task_mapping_size,PROT_READ,MAP_SHARED,fd,0));assert(mem!=MAP_FAILED);
 auto check=[&](uint64_t seq,int64_t stamp,uint32_t n){PreviewHeader h;PreviewTaskHeader t;memcpy(&h,mem,sizeof(h));memcpy(&t,mem+PreviewShm::mapping_size,sizeof(t));assert(h.sequence==seq&&t.sequence==seq&&t.stamp_ns==stamp&&t.bytes==n);};
 const uint8_t msg[]={4,5,6,7};assert(writer.write(pixels.data(),640,720,1920,100,msg,sizeof(msg)));check(1,100,4);assert(memcmp(mem+PreviewShm::mapping_size+sizeof(PreviewTaskHeader),msg,4)==0);
 assert(flock(fd,LOCK_SH)==0);assert(!writer.write(pixels.data(),640,720,1920,101,msg,sizeof(msg)));check(1,100,4);assert(flock(fd,LOCK_UN)==0);
 assert(writer.write(pixels.data(),640,720,1920));check(2,0,0);
 assert(writer.write(pixels.data(),640,720,1920,102,msg,PreviewShm::task_capacity+1));check(3,0,0);
 std::atomic<bool> done{false};std::atomic<int> reads{0};
 std::thread reader([&]{while(!done){if(flock(fd,LOCK_SH|LOCK_NB))continue;PreviewHeader h;PreviewTaskHeader t;memcpy(&h,mem,sizeof(h));memcpy(&t,mem+PreviewShm::mapping_size,sizeof(t));assert(h.sequence==t.sequence);if(t.bytes){uint64_t id=0;memcpy(&id,mem+PreviewShm::mapping_size+sizeof(t),sizeof(id));assert(id==uint64_t(t.stamp_ns));assert(mem[sizeof(h)]==uint8_t(id));++reads;}flock(fd,LOCK_UN);std::this_thread::yield();}});
 for(uint64_t k=1;k<=500;++k){pixels[0]=uint8_t(k);while(!writer.write(pixels.data(),640,720,1920,k,reinterpret_cast<uint8_t*>(&k),sizeof(k)))std::this_thread::yield();}
 done=true;reader.join();assert(reads>0);munmap(const_cast<uint8_t*>(mem),PreviewShm::task_mapping_size);close(fd);unlink(path.c_str());printf("PASS legacy layout, invalid/absent task clearing, lock contention, 500 writes, %d matched reads\n",reads.load());
}
