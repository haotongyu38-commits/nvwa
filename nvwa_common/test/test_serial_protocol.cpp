#include <nvwa_common/serial_protocol.hpp>
#include <cassert>
#include <iostream>
int main(){
  nvwa::serial::Telemetry t;
  t.valid=nvwa::serial::ODOM|nvwa::serial::CUBOID|nvwa::serial::TOWERS;
  t.sequence=3;t.cuboid_class=2;t.cuboid.x=1.2f;
  t.controller_command_sequence=100;t.controller_operation=1;
  t.towers[0].site_id=1;t.towers[0].observation_valid=1;
  const auto bytes=nvwa::serial::encode(t);
  assert(bytes.size()==352);
  assert(bytes[0]=='M'&&bytes[1]=='E'&&bytes[2]=='I'&&bytes[3]=='C');
  nvwa::serial::Feedback f;f.sequence=7;f.operation=1;
  f.command_received=1;f.actuator_stopped=1;f.controller_healthy=1;
  const auto frame=nvwa::serial::encode(f);
  assert(frame.size()==20);
  nvwa::serial::Feedback decoded;
  assert(nvwa::serial::decodeFeedback(frame,decoded));
  assert(decoded.sequence==7&&decoded.actuator_stopped==1);
  nvwa::serial::FeedbackDeframer stream;
  const uint8_t noise[]={0x11,0x22,'M','E'};
  stream.append(noise,sizeof(noise));
  stream.append(frame.data(),7);
  assert(!stream.next(decoded));
  stream.append(frame.data()+7,frame.size()-7);
  assert(stream.next(decoded)&&decoded.sequence==7);
  assert(!stream.next(decoded));
  auto invalid=frame;invalid[5]=0x7F;
  stream.append(invalid.data(),invalid.size());
  assert(!stream.next(decoded));
  std::cout<<"MEIC literal 4-byte header, no CRC, partial receive tests passed\n";
}
