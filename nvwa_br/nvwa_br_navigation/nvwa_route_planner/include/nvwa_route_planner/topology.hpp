#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <queue>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>
namespace nvwa::navigation {
struct RouteEdge {
  std::string from,to;
  double cost=0;
  bool permitted=false,bidirectional=false;
};
struct RouteResult {std::vector<std::string> nodes;double cost=INFINITY;};
inline RouteResult shortestRoute(const std::vector<RouteEdge>& edges,
                                const std::string& start,const std::string& goal) {
  using Arc=std::pair<std::string,double>;
  std::map<std::string,std::vector<Arc>> graph;
  for(const auto& e:edges){
    if(!e.permitted)continue;
    if(e.cost<=0 || !std::isfinite(e.cost))throw std::invalid_argument("edge cost");
    graph[e.from].emplace_back(e.to,e.cost);
    if(e.bidirectional)graph[e.to].emplace_back(e.from,e.cost);
  }
  using Entry=std::pair<double,std::string>;
  std::priority_queue<Entry,std::vector<Entry>,std::greater<Entry>> pq;
  std::map<std::string,double> dist;
  std::map<std::string,std::string> prev;
  pq.emplace(0.0,start);dist[start]=0;
  while(!pq.empty()){
    auto [d,node]=pq.top();pq.pop();
    if(d>dist[node])continue;
    if(node==goal)break;
    for(auto [next,cost]:graph[node]){
      double test=d+cost;
      if(!dist.count(next) || test<dist[next]){
        dist[next]=test;prev[next]=node;pq.emplace(test,next);
      }
    }
  }
  if(!dist.count(goal))return {};
  RouteResult r;r.cost=dist[goal];
  for(std::string n=goal;;n=prev.at(n)){
    r.nodes.push_back(n);
    if(n==start)break;
  }
  std::reverse(r.nodes.begin(),r.nodes.end());
  return r;
}
} // namespace nvwa::navigation::navigation
