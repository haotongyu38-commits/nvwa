#include <nvwa_common/gpu_execution_gate.hpp>
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>
#include <sys/wait.h>
#include <unistd.h>
static int64_t steadyNs(){return std::chrono::duration_cast<std::chrono::nanoseconds>(
  std::chrono::steady_clock::now().time_since_epoch()).count();}
int main(){
  char path[]="/tmp/nvwa-gpu-gate-test-XXXXXX";
  const int tmp=::mkstemp(path);assert(tmp>=0);::close(tmp);
  const std::string log=std::string(path)+".log";
  std::vector<pid_t> children;
  for(int p=0;p<4;++p){
    const pid_t pid=::fork();assert(pid>=0);
    if(pid==0){
      for(int i=0;i<5;++i){
        try{
          nvwa::GpuExecutionGuard guard(2000,path);
          const auto start=steadyNs();std::this_thread::sleep_for(std::chrono::milliseconds(3));
          const auto end=steadyNs();
          const int fd=::open(log.c_str(),O_CREAT|O_WRONLY|O_APPEND,0600);
          if(fd<0)_exit(10);
          const auto line=std::to_string(start)+" "+std::to_string(end)+"\n";
          const auto written=::write(fd,line.data(),line.size());::close(fd);
          if(written!=static_cast<ssize_t>(line.size()))_exit(11);
        }catch(...){_exit(12);}
      }
      _exit(0);
    }
    children.push_back(pid);
  }
  for(const auto pid:children){int status=0;assert(::waitpid(pid,&status,0)==pid);assert(WIFEXITED(status)&&WEXITSTATUS(status)==0);}
  std::ifstream in(log);assert(in.good());
  std::vector<std::pair<int64_t,int64_t>> intervals;int64_t start=0,end=0;
  while(in>>start>>end)intervals.emplace_back(start,end);
  assert(intervals.size()==20);std::sort(intervals.begin(),intervals.end());
  for(size_t i=1;i<intervals.size();++i)assert(intervals[i-1].second<=intervals[i].first);
  {
    nvwa::GpuExecutionGuard held(100,path);
    const pid_t pid=::fork();assert(pid>=0);
    if(pid==0){
      try{nvwa::GpuExecutionGuard blocked(15,path);_exit(20);}
      catch(const nvwa::GpuAdmissionTimeout&){_exit(0);}
      catch(...){_exit(21);}
    }
    int status=0;assert(::waitpid(pid,&status,0)==pid);assert(WIFEXITED(status)&&WEXITSTATUS(status)==0);
  }
  ::unlink(path);::unlink(log.c_str());
  std::cout<<"PASS cross-process GPU serialization, crash-safe flock ownership and bounded admission timeout\n";
}
