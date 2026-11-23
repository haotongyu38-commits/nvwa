#include <nvwa_common/serial_protocol.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::serial::Telemetry t;
  t.valid=nvwa::serial::ODOM|nvwa::serial::CUBOID|nvwa::serial::TOWERS;
  t.sequence=3;t.cuboid_class=2;t.cuboid.x=1.2f;
  t.towers[0].site_id=1;t.towers[0].observation_valid=1;
  auto bytes=nvwa::serial::encode(t);
  assert(bytes.size()>200 && bytes[0]==0x5a && bytes[1]==0xa5);
  nvwa::serial::Feedback f;f.sequence=7;f.operation=1;
  f.command_received=1;f.actuator_stopped=1;f.controller_healthy=1;
  auto frame=nvwa::serial::encode(f);
  assert(frame.size()==20);
  nvwa::serial::Feedback decoded;
  assert(nvwa::serial::decodeFeedback(frame,decoded));
  assert(decoded.sequence==7 && decoded.actuator_stopped==1);
  frame[9]^=0x01;
  assert(!nvwa::serial::decodeFeedback(frame,decoded));
  std::cout<<"Serial wire format CRC and feedback decode passed\n";
}
