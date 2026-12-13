#include <nvwa_common/b130_seam_core.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa::b130_seam;
int main(){
 Profile p{};for(auto& row:p)for(auto& a:row)a={80.,true};
 assert(!findSeam(p).valid);
 for(auto& a:p[12])a.luma=55.;
 auto s=findSeam(p);assert(s.valid&&s.offset==0&&s.hits==15);
 for(auto& row:p)for(auto& a:row)a={80.,true};
 for(int k=14;k<25;++k)for(auto& a:p[k])a.luma=100.;
 assert(findSeam(p).valid);
 for(int k=0;k<25;++k)for(int j=0;j<stations;++j)p[k][j]={k>=14?(j%2?100.:60.):80.,true};
 assert(!findSeam(p).valid); // incoherent texture
 for(auto& row:p)for(auto& a:row)a={80.,true};
 for(auto& a:p[12])a.luma=55.;for(auto& a:p[15])a.valid=false;
 // Another offset may see the same groove, so invalidate the whole far side.
 for(int k=13;k<25;++k)for(auto& a:p[k])a.valid=false;
 assert(!findSeam(p).valid);
 std::vector<std::array<double,2>> pts;for(int i=0;i<20;++i)for(int j=0;j<20;++j)pts.push_back({.35*i/19,.35*j/19});
 assert(extent(pts).valid);
 for(auto& a:pts)a[1]*=.5;
 assert(!extent(pts).valid);
 pts.resize(30);assert(!extent(pts).valid);
  // Spread across several pixels at +7 px, outside the original narrow search.
  for(int k=0;k<offsets;++k)for(auto& a:p[k])a={60.+std::clamp(2.*(k-17),0.,8.),true};
  assert(!findSeam(p).valid);
  auto wide=findBandStep(p);assert(wide.valid&&wide.band_step&&wide.hits==15);
  for(int k=0;k<offsets;++k)for(int i=0;i<stations;++i){
    if(i<5)p[k][i].valid=false;
  }
  assert(!findBandStep(p).valid); // missing one third
  for(int k=0;k<offsets;++k)for(auto& a:p[k])a={60.+k*2.,true};
  assert(!findBandStep(p).valid); // lighting ramp
  for(int k=0;k<offsets;++k)for(int i=0;i<stations;++i)p[k][i]={60.+(k>=18?(i%2?12.:-12.):0.),true};
  assert(!findBandStep(p).valid);
  for(auto& row:p)for(auto& a:row)a={60.,true};
  assert(!findBandStep(p).valid);
  std::cout<<"PASS narrow and band seam/extent assertions\n";
}
