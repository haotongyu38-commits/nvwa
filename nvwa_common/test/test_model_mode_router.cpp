#include <nvwa_common/model_mode_router.hpp>
#include <cassert>
#include <iostream>
#include <string>
int main(){
  using namespace nvwa;
  const auto h=CameraRole::Head,w=CameraRole::Wrist;
  assert(parseVisionMode("ALL")==VisionMode::All);
  assert(modelsFor(VisionMode::All,h)==31&&modelsFor(VisionMode::All,w)==31);
  ModelModeRouter all(10,50);
  assert(all.setMode(VisionMode::All,100));
  assert(all.route(VisionMode::All,h,101,101).models==31);
  assert(all.route(VisionMode::All,w,101,101).models==31);
  assert(!all.route(VisionMode::All,h,102,102).models);
  assert(all.route(VisionMode::All,h,111,111).models==31);
  assert(parseVisionMode("BUILD_TOWER")==VisionMode::Build);
  assert(parseVisionMode("unknown")==VisionMode::Idle);
  assert(modelsFor(VisionMode::Survey,h)==PoseModel&&modelsFor(VisionMode::Survey,w)==0);
  assert(modelsFor(VisionMode::Build,h)==(PoseModel|SegModel));
  assert(modelsFor(VisionMode::Repair,w)==(PoseModel|SegModel));
  assert(modelsFor(VisionMode::Transfer,h)==(PoseModel|SegModel|LedModel));
  assert(modelsFor(VisionMode::Transfer,w)==(PoseModel|SegModel|LogoModel));
  assert(modelsFor(VisionMode::Mustika,h)==MustikaModel&&modelsFor(VisionMode::Logo,w)==LogoModel);
  ModelModeRouter r(10,50);
  assert(!r.route(VisionMode::Idle,h,100,100).models);
  assert(std::string(r.route(VisionMode::Build,h,101,102).reason)=="BEFORE_MODE_EPOCH");
  assert(r.route(VisionMode::Build,h,103,103).models==(PoseModel|SegModel));
  assert(r.route(VisionMode::Build,w,103,103).models==(PoseModel|SegModel));
  assert(!r.route(VisionMode::Build,h,104,104).models);
  assert(!r.route(VisionMode::Build,h,1000,105).models);
  assert(r.route(VisionMode::Build,h,113,113).models==(PoseModel|SegModel));
  assert(!r.route(VisionMode::Build,h,113,114).models);
  assert(r.route(VisionMode::Transfer,w,115,115).models==(PoseModel|SegModel|LogoModel));
  assert(!r.route(VisionMode::Transfer,h,114,116).models);
  assert(r.route(VisionMode::Transfer,h,116,116).models==(PoseModel|SegModel|LedModel));
  assert(!r.route(VisionMode::Idle,h,117,117).models);
  assert(!r.route(VisionMode::Build,w,120,171).models);
  assert(!r.route(VisionMode::Build,w,170,170).models);
  assert(std::string(r.route(VisionMode::Build,w,180,180).reason)=="CLOCK_REVERSED_RESTART");
  ModelModeRouter flip(10,50);
  assert(flip.setMode(VisionMode::Build,100));
  assert(flip.setMode(VisionMode::Idle,110));
  assert(flip.setMode(VisionMode::Build,120));
  assert(!flip.route(VisionMode::Build,h,115,121).models);
  assert(flip.route(VisionMode::Build,h,122,122).models==(PoseModel|SegModel));
  std::cout<<"PASS mode matrix, paired routing, independent rates, epoch, replay, future and clock fault\n";
}
