#include <nvwa_common/serial_protocol.hpp>
#include <cassert>
#include <iostream>
int main(){
  using namespace nvwa::serial;
  Telemetry telemetry;
  telemetry.valid=ODOM|CUBOID|TOWERS;
  telemetry.sequence=3;
  telemetry.cuboid_class=2;
  telemetry.cuboid.x=1.2f;
  telemetry.controller_command_sequence=7;
  telemetry.controller_operation=1;
  telemetry.towers[0].site_id=1;
  telemetry.towers[0].observation_valid=1;
  auto bytes=encode(telemetry);
  assert(bytes.size()==352);
  assert(bytes[0]=='M' && bytes[1]=='E' && bytes[2]=='I' && bytes[3]=='C');
  assert(bytes[4]==1 && bytes[5]==kTelemetryType);
  assert(bytes[6]==((352-8)&0xff));
  Feedback feedback;
  feedback.sequence=7;feedback.operation=1;
  feedback.command_received=1;feedback.actuator_stopped=1;
  feedback.controller_healthy=1;
  auto frame=encode(feedback);
  assert(frame.size()==20);
  Feedback decoded;
  assert(decodeFeedback(frame,decoded));
  assert(decoded.sequence==7 && decoded.actuator_stopped==1);
  frame[0]='X';
  assert(!decodeFeedback(frame,decoded));
  frame=encode(feedback);
  FrameParser parser;
  const uint8_t noise[]{0,0,77,0,1};
  parser.push(noise,sizeof(noise));
  parser.push(frame.data(),7);
  assert(!parser.nextFeedback(decoded));
  parser.push(frame.data()+7,frame.size()-7);
  assert(parser.nextFeedback(decoded) && decoded.sequence==7);
  assert(!parser.nextFeedback(decoded));
  std::cout<<"MEIC four-byte header, no-CRC parser tests passed\n";
}
