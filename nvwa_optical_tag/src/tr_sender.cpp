#include "protocol.hpp"
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/string.hpp>
#include <chrono>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <regex>
#include <cerrno>
#include <cstdio>
#include <stdexcept>
using namespace std::chrono_literals;
using Clock=std::chrono::steady_clock;
class Sender final:public rclcpp::Node {
 int fd_=-1,base_=0,blank_=0,last_pic_=-1;std::string port_,component_;
 bool enabled_=false;int baud_=115200;
 std::optional<nvwa::optical::State> state_;Clock::time_point seen_{},sent_{},start_=Clock::now(),retry_{};
 rclcpp::Subscription<std_msgs::msg::String>::SharedPtr sub_;
 rclcpp::TimerBase::SharedPtr timer_;
 rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
 void closePort(){if(fd_>=0)::close(fd_);fd_=-1;last_pic_=-1;retry_=Clock::now()+1s;}
 bool openPort(){
  if(fd_>=0)return true;if(Clock::now()<retry_)return false;
  fd_=::open(port_.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);if(fd_<0){closePort();return false;}
  termios t{};if(tcgetattr(fd_,&t)<0){closePort();return false;}
  cfmakeraw(&t);t.c_cflag|=CLOCAL|CREAD;t.c_cflag&=~CRTSCTS;
  auto speed=baud_==9600?B9600:baud_==57600?B57600:B115200;
  cfsetispeed(&t,speed);cfsetospeed(&t,speed);
  if(tcsetattr(fd_,TCSANOW,&t)<0){closePort();return false;}return true;
 }
 bool picture(int pic){
  if(!openPort())return false;
  // Frame terminators also clear any incomplete previous command.
  std::string data="\xff\xff\xff"+component_+".pic="+std::to_string(pic)+"\xff\xff\xff";
  auto n=::write(fd_,data.data(),data.size());
  if(n!=static_cast<ssize_t>(data.size())){closePort();return false;}
  return true; // kernel accepted bytes, NOT proof that screen rendered
 }
 void tick(){
  auto now=Clock::now();bool fresh=state_&&now-seen_<750ms;
  int id=fresh?nvwa::optical::encode(*state_,int(std::chrono::duration_cast<std::chrono::milliseconds>(now-start_).count()/500%2)):-1;
  int pic=id<0?blank_:base_+id-nvwa::optical::first_id;
  bool sent=false;
  if(enabled_&&(pic!=last_pic_||now-sent_>=1s)){
    sent=picture(pic);if(sent){last_pic_=pic;sent_=now;}
  }
  std_msgs::msg::String out;
  out.data="TAG_ID="+std::to_string(id)+";PIC="+std::to_string(pic)+";"+(fresh?nvwa::optical::payload(*state_):std::string("STATE=UNKNOWN"))+
    ";UART="+(enabled_?(fd_>=0?"OPEN_UNVERIFIED":"DISCONNECTED"):"DISABLED");
  pub_->publish(out);
 }
public:
 Sender():Node("tr_optical_sender"){
  enabled_=declare_parameter("serial_enabled",false);port_=declare_parameter("serial_device",std::string(""));
  component_=declare_parameter("screen_component",std::string("pic0"));baud_=declare_parameter("baud",115200);
  base_=declare_parameter("first_picture_id",0);blank_=declare_parameter("blank_picture_id",320);
  if(!std::regex_match(component_,std::regex("[A-Za-z][A-Za-z0-9_]{0,31}"))||
    base_<0||base_>65000||blank_<0||blank_>65535||(blank_>=base_&&blank_<base_+320)||
    (baud_!=9600&&baud_!=57600&&baud_!=115200)||(enabled_&&port_.empty()))throw std::runtime_error("invalid screen config");
  pub_=create_publisher<std_msgs::msg::String>("/tr/diagnostics/optical_screen",10);
  sub_=create_subscription<std_msgs::msg::String>("/tr/local/optical_state",rclcpp::QoS(1).best_effort(),
    [this](std_msgs::msg::String::ConstSharedPtr m){state_=nvwa::optical::parse(m->data);seen_=Clock::now();});
  timer_=create_wall_timer(100ms,[this]{tick();});
 }
 ~Sender()override{if(enabled_&&fd_>=0)picture(blank_);closePort();}
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Sender>());}catch(const std::exception& e){fprintf(stderr,"%s\n",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();}
