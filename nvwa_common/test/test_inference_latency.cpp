#include <nvwa_common/inference_latency.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::InferenceLatency a,b;
  assert(!a.summary());
  assert(!a.record(-1,0)&&!a.record(10,9));
  for(int i=1;i<=100;++i)assert(a.record(0,int64_t(i)*1000000));
  auto s=a.summary();assert(s&&s->samples==100&&s->p50_ms==50&&s->p95_ms==95&&s->p99_ms==99&&s->max_ms==100);
  for(int i=0;i<128;++i)assert(a.record(100,2000100));
  s=a.summary();assert(s&&s->samples==128&&s->p50_ms==2&&s->p95_ms==2&&s->p99_ms==2&&s->max_ms==2);
  assert(!b.summary());assert(b.record(0,5000000));
  assert(b.summary()->p95_ms==5&&a.summary()->p95_ms==2);
  std::cout<<"PASS bounded per-camera rolling latency, invalid clocks and quantiles\n";
}
