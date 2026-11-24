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
  q.task="COLLECT_MUSTIKA";assert(!validMaterialRecipe(q));
  p.identity="wrong";assert(!validMaterialRecipe(p));
  p.identity="goal:b";p.objects={"top200","block350_red"};assert(!validMaterialRecipe(p));
}
