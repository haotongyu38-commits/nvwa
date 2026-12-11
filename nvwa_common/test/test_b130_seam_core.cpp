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
 std::cout<<"PASS 8 seam/extent assertions\n";
}
