#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>
#include "nvwa_common/field_localization.hpp"
namespace nvwa::field {
struct Polygon {std::vector<Vec2> vertices;};
struct FieldMapSpec {
 double width_m=0,height_m=0,resolution_m=.05;
 Vec2 origin{};
 Polygon boundary;
 std::vector<Polygon> obstacles;
};
struct OccupancyMap {
 int width=0,height=0;
 double resolution_m=0;
 Vec2 origin{};
 // Nav2 trinary PGM convention: white=free, black=occupied, gray=unknown.
 std::vector<std::uint8_t> cells;
 std::uint8_t at(int x,int y)const{
  if(x<0||y<0||x>=width||y>=height)throw std::out_of_range("map pixel");
  return cells[static_cast<std::size_t>(y)*width+x];
 }
};
inline bool insidePolygon(const Polygon&polygon,Vec2 point){
 const auto&v=polygon.vertices;if(v.size()<3)return false;
 bool inside=false;
 for(std::size_t i=0,j=v.size()-1;i<v.size();j=i++){
  const auto&a=v[j];const auto&b=v[i];
  double cross=(b.x-a.x)*(point.y-a.y)-(b.y-a.y)*(point.x-a.x);
  double minx=std::min(a.x,b.x),maxx=std::max(a.x,b.x);
  double miny=std::min(a.y,b.y),maxy=std::max(a.y,b.y);
  if(std::abs(cross)<1e-10&&point.x>=minx-1e-10&&point.x<=maxx+1e-10&&
     point.y>=miny-1e-10&&point.y<=maxy+1e-10)return true;
  bool straddles=(a.y>point.y)!=(b.y>point.y);
  if(straddles){
   double cut=a.x+(point.y-a.y)*(b.x-a.x)/(b.y-a.y);
   if(point.x<cut)inside=!inside;
  }
 }
 return inside;
}
inline OccupancyMap rasterizeFieldMap(const FieldMapSpec&spec){
 if(!(spec.width_m>0&&spec.height_m>0&&spec.resolution_m>0)||
    spec.boundary.vertices.size()<3)
  throw std::invalid_argument("official V3 field geometry is incomplete");
 double w=std::ceil(spec.width_m/spec.resolution_m);
 double h=std::ceil(spec.height_m/spec.resolution_m);
 if(w>20000||h>20000||w*h>50000000)
  throw std::invalid_argument("unreasonable map memory bounds");
 OccupancyMap map;
 map.width=static_cast<int>(w);map.height=static_cast<int>(h);
 map.resolution_m=spec.resolution_m;map.origin=spec.origin;
 map.cells.assign(static_cast<std::size_t>(map.width)*map.height,205);
 for(int row=0;row<map.height;++row){
  double y=spec.origin.y+(map.height-row-.5)*spec.resolution_m;
  for(int column=0;column<map.width;++column){
   double x=spec.origin.x+(column+.5)*spec.resolution_m;
   Vec2 cell{x,y};
   if(!insidePolygon(spec.boundary,cell))continue;
   bool occupied=false;
   for(const auto&obstacle:spec.obstacles)if(insidePolygon(obstacle,cell)){
    occupied=true;break;
   }
   map.cells[static_cast<std::size_t>(row)*map.width+column]=occupied?0:254;
  }
 }
 return map;
}
inline void saveNav2Map(const OccupancyMap&map,const std::string&pgm_path,
 const std::string&yaml_path,const std::string&image_filename="nvwa_field.pgm"){
 if(map.width<=0||map.height<=0||
    map.cells.size()!=std::size_t(map.width)*map.height)
  throw std::invalid_argument("invalid occupancy map");
 std::ofstream pgm(pgm_path,std::ios::binary);
 if(!pgm)throw std::runtime_error("Cannot write PGM");
 pgm<<"P5\n"<<map.width<<" "<<map.height<<"\n255\n";
 pgm.write(reinterpret_cast<const char*>(map.cells.data()),
           static_cast<std::streamsize>(map.cells.size()));
 if(!pgm.good())throw std::runtime_error("PGM write failed");
 std::ofstream yaml(yaml_path);
 if(!yaml)throw std::runtime_error("Cannot write YAML");
 yaml<<"image: "<<image_filename<<"\nmode: trinary\nresolution: "<<map.resolution_m
     <<"\norigin: ["<<map.origin.x<<", "<<map.origin.y<<", 0.0]\nnegate: 0\n"
     <<"occupied_thresh: 0.65\nfree_thresh: 0.196\n";
 if(!yaml.good())throw std::runtime_error("YAML write failed");
}
} // namespace nvwa::field
