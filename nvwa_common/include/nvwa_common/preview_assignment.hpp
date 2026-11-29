#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
namespace nvwa {
// Rectangular minimum-cost one-to-one assignment, with a private unmatched
// column per observation. Infinite/invalid costs are never assigned.
inline std::vector<int> previewAssignment(const std::vector<std::vector<double>>& cost,double unmatched=1.25){
 const int n=int(cost.size()),m=n?int(cost[0].size()):0,k=m+n;
 std::vector<int> result(n,-1);
 if(!n||!m)return result;
 std::vector<double> u(n+1),v(k+1);
 std::vector<int> p(k+1),way(k+1);
 auto at=[&](int i,int j){
   if(j>=m)return unmatched;
   const double c=cost[i][j];
   return std::isfinite(c)&&c<unmatched?c:1e6;
 };
 for(int i=1;i<=n;++i){
   p[0]=i;int j0=0;
   std::vector<double> minv(k+1,1e9);std::vector<bool> used(k+1,false);
   do{
     used[j0]=true;const int i0=p[j0];double delta=1e9;int j1=0;
     for(int j=1;j<=k;++j)if(!used[j]){
       const double cur=at(i0-1,j-1)-u[i0]-v[j];
       if(cur<minv[j]){minv[j]=cur;way[j]=j0;}
       if(minv[j]<delta){delta=minv[j];j1=j;}
     }
     for(int j=0;j<=k;++j)if(used[j]){u[p[j]]+=delta;v[j]-=delta;}else minv[j]-=delta;
     j0=j1;
   }while(p[j0]);
   do{const int j1=way[j0];p[j0]=p[j1];j0=j1;}while(j0);
 }
 for(int j=1;j<=m;++j)if(p[j]&&at(p[j]-1,j-1)<unmatched)result[p[j]-1]=j-1;
 return result;
}
}
