#include <nvwa_common/field_map.hpp>
#include <cassert>
#include <iostream>
using namespace nvwa::field;
int main(){
 FieldMapSpec invalid;bool rejected=false;
 try{auto map=rasterizeFieldMap(invalid);(void)map;}
 catch(const std::invalid_argument&){rejected=true;}
 assert(rejected);
 FieldMapSpec scene;
 scene.width_m=5;scene.height_m=5;scene.resolution_m=.1;
 scene.boundary.vertices={{0,0},{5,0},{5,5},{0,5}};
 scene.obstacles.push_back({{{2,2},{3,2},{3,3},{2,3}}});
 auto map=rasterizeFieldMap(scene);
 assert(map.width==50&&map.height==50);
 assert(map.at(25,25)==0);
 assert(map.at(1,1)==254);
 std::cout<<"C++ field map generation tests passed\n";
}