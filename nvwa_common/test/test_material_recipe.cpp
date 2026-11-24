#include <nvwa_common/material_recipe.hpp>
#include <cassert>
int main(){
  using namespace nvwa;
  MaterialRecipe p{"BUILD_TOWER","goal:b","b","rule","RED_UP",1,{"block350_red","top200"},{"red","top"}};
  MaterialSourceLedger l;assert(validMaterialRecipe(p)&&l.claim(p)&&!l.claim(p));
  auto q=p;q.goal="c";q.identity="goal:c";q.source_ids={"red","other"};assert(!l.available(q));
  q.source_ids={"new","new"};assert(!validMaterialRecipe(q));
  q.source_ids={"new","other"};assert(l.claim(q));
  q.task="TRANSFER";q.objects={"block350_blue"};q.source_ids={"blue"};q.top.clear();assert(l.claim(q));
  q.task="COLLECT_MUSTIKA";q.objects={"mustika"};q.source_ids={"ball"};assert(!validMaterialRecipe(q));
  q.destination="measured-region";q.measured_destination=true;q.radius=.105;q.max={1,1,1};
  assert(validMaterialRecipe(q)&&l.claim(q)&&!l.claim(q));
  q.max[0]=.1;assert(!validMaterialRecipe(q));
  q.max[0]=1;q.radius=INFINITY;assert(!validMaterialRecipe(q));
  q.radius=.105;q.measured_destination=false;assert(!validMaterialRecipe(q));
  p.identity="wrong";assert(!validMaterialRecipe(p));
  p.identity="goal:b";p.objects={"top200","block350_red"};assert(!validMaterialRecipe(p));
}
