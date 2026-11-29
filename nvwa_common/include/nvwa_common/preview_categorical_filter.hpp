#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
namespace nvwa {
// Sticky categorical forward filter. Missing evidence is not a contrary
// observation. This is a display posterior with engineering likelihoods,
// not a calibrated probability of physical correctness.
template<std::size_t N> struct PreviewCategoricalFilter {
 static_assert(N>=2);
 std::array<double,N> p{};
 int observations=0;
 PreviewCategoricalFilter(){reset();}
 void reset(){p.fill(1./N);observations=0;}
 void observe(int state,double reliability=.72,double stay=.98){
   if(state<0||std::size_t(state)>=N)return;
   reliability=std::clamp(reliability,1./N+.001,.99);
   stay=std::clamp(stay,1./N,.9999);
   double sum=0.;
   for(std::size_t i=0;i<N;++i){
     const double prediction=stay*p[i]+(1.-stay)*(1.-p[i])/(N-1);
     p[i]=prediction*(int(i)==state?reliability:(1.-reliability)/(N-1));
     sum+=p[i];
   }
   if(!std::isfinite(sum)||sum<=0.){reset();return;}
   for(auto& x:p)x/=sum;
   observations=std::min(observations+1,1000000);
 }
 int best()const{return int(std::max_element(p.begin(),p.end())-p.begin());}
 bool supports(int state,double threshold=.92,int minimum=3)const{
   return state>=0&&std::size_t(state)<N&&observations>=minimum&&best()==state&&p[state]>=threshold;
 }
};
}
