#include <nvwa_common/logo_alignment.hpp>
#include <nvwa_common/logo_camera_binding.hpp>
#include <cassert>
#include <limits>
int main(){
  using V=Eigen::Vector2d;
  assert(nvwa::validLogoTargetPixel(-1.0));
  assert(nvwa::validLogoTargetPixel(0.0));
  assert(nvwa::validLogoTargetPixel(127.5));
  assert(!nvwa::validLogoTargetPixel(-0.5));
  assert(!nvwa::validLogoTargetPixel(-2.0));
  assert(!nvwa::validLogoTargetPixel(std::numeric_limits<double>::quiet_NaN()));
  std::array<V,4> p{V(100,100),V(200,100),V(200,200),V(100,200)};
  auto c=nvwa::logoCenter(p,640,480);assert(c&&c->isApprox(V(150,150)));
  p={V(100,100),V(300,100),V(250,200),V(150,200)};
  c=nvwa::logoCenter(p,640,480);assert(c&&c->isApprox(V(200,166.6666666667),1e-8));
  std::swap(p[1],p[2]);assert(!nvwa::logoCenter(p,640,480));
  p[0].x()=-1;assert(!nvwa::logoCenter(p,640,480));

  nvwa::LogoCameraBinding binding;binding.setExpectedFrame("front_optical");
  assert(binding.update("rear_optical",640,480,100)==nvwa::LogoCameraInfoUpdate::Ignored);
  assert(!binding.ready());
  assert(binding.update("front_optical",640,480,100)==nvwa::LogoCameraInfoUpdate::Ready);
  assert(binding.matches("front_optical",640,480));
  assert(binding.acceptsObservation("front_optical",100));
  assert(binding.update("rear_optical",1280,720,200)==nvwa::LogoCameraInfoUpdate::Ignored);
  assert(binding.matches("front_optical",640,480));
  assert(binding.update("front_optical",1280,720,200)==nvwa::LogoCameraInfoUpdate::ResolutionChanged);
  assert(binding.matches("front_optical",1280,720));
  assert(!binding.acceptsObservation("front_optical",199));
  assert(binding.acceptsObservation("front_optical",200));
  assert(binding.update("front_optical",0,720,300)==nvwa::LogoCameraInfoUpdate::Invalid);
  assert(!binding.ready());
}
