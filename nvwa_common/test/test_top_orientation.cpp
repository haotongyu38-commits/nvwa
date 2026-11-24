#include <nvwa_common/top_orientation.hpp>
#include <cassert>
#include <set>
int main(){
  using namespace nvwa;
  const Eigen::Matrix3d R=Eigen::Matrix3d::Identity();
  assert(upwardFace(R)==4);
  auto red=redFaceHypotheses({{4,FaceColor::Red}});
  assert(red.size()==1&&red[0]==4);
  assert(planTopFlip(R,red,FaceColor::Red)[0].angle_rad==0);
  auto flip=planTopFlip(R,red,FaceColor::Blue);
  assert(flip.size()==2&&std::abs(flip[0].angle_rad-3.141592653589793)<1e-8);
  red=redFaceHypotheses({{0,FaceColor::Red}});
  flip=planTopFlip(R,red,FaceColor::Red);
  assert(flip.size()==1&&std::abs(flip[0].angle_rad-1.570796326794897)<1e-8);
  auto next=Eigen::AngleAxisd(flip[0].angle_rad,flip[0].axis_map)*Eigen::Vector3d::UnitX();
  assert(next.isApprox(Eigen::Vector3d::UnitZ()));
  auto ambiguous=redFaceHypotheses({{0,FaceColor::Mixed}});
  assert(ambiguous.size()==4&&planTopFlip(R,ambiguous,FaceColor::Red).empty());
  assert(inferredUpColor(R,ambiguous)==FaceColor::Unknown);
  assert(redFaceHypotheses({{0,FaceColor::Red},{4,FaceColor::Blue}}).empty());
  for(int face=0;face<6;++face){
    std::set<int> directions;
    for(const auto* name:{"RED_LEFT","RED_RIGHT","RED_TOP","RED_BOTTOM"}){
      auto dir=mixedRedDirection(face,name);
      assert(dir&&*dir!=face&&*dir!=(face^1));
      directions.insert(*dir);
      auto h=redFaceHypotheses({{face,FaceColor::Mixed,*dir}});
      assert(h.size()==1&&h.front()==*dir);
    }
    assert(directions.size()==4);
  }
  assert(mixedRedDirection(3,"RED_TOP")==5);
  assert(inferredUpColor(R,redFaceHypotheses({{3,FaceColor::Mixed,5}}))==FaceColor::Blue);
  assert(redFaceHypotheses({{3,FaceColor::Mixed,5},{4,FaceColor::Red}}).empty());
  Eigen::Isometry3d camera=Eigen::Isometry3d::Identity();camera.translation().z()=1;
  assert(faceVisibilityCos(camera,5,.2)>.99);
  assert(faceVisibilityCos(camera,4,.2)<0);
}
