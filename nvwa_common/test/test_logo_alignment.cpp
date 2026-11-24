#include <nvwa_common/logo_alignment.hpp>
#include <cassert>
int main(){
  using V=Eigen::Vector2d;
  std::array<V,4> p{V(100,100),V(200,100),V(200,200),V(100,200)};
  auto c=nvwa::logoCenter(p,640,480);assert(c&&c->isApprox(V(150,150)));
  p={V(100,100),V(300,100),V(250,200),V(150,200)};
  c=nvwa::logoCenter(p,640,480);assert(c&&c->isApprox(V(200,166.6666666667),1e-8));
  std::swap(p[1],p[2]);assert(!nvwa::logoCenter(p,640,480));
  p[0].x()=-1;assert(!nvwa::logoCenter(p,640,480));
}
