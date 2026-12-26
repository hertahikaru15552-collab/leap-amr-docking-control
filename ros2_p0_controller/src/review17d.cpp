// Only built with P0_REVIEW=ON. No velocity publisher or service client.
#include "config.hpp"
#include "guard.hpp"
#include <iostream>
using namespace p0;
void parameter_cases(){
  auto read=[](std::vector<rclcpp::Parameter> overrides){
    rclcpp::NodeOptions opts;
    opts.start_parameter_services(false).start_parameter_event_publisher(false)
        .enable_rosout(false).parameter_overrides(overrides);
    rclcpp::Node n("limits17d",opts);
    return settings(n);
  };
  auto d=read({});
  need(d.odom_t==.45 && d.imu_t==.45 && d.scan_t==.55 && d.change_t==.70,"defaults");
  auto c=read({{"scan_timeout",.65},{"changed_timeout",.80},{"odom_timeout",.55},{"imu_timeout",.55}});
  need(c.odom_t==.55&&c.imu_t==.55&&c.scan_t==.65&&c.change_t==.80,"upper_limits");
  for(auto p:std::vector<rclcpp::Parameter>{{"scan_timeout",.65001},{"changed_timeout",.80001},
             {"odom_timeout",.55001},{"imu_timeout",.55001},{"scan_timeout",.179},
             {"changed_timeout",.24},{"odom_timeout",.079},{"imu_timeout",.099}}){
    bool blocked=false;
    try{read({p});}catch(const std::runtime_error& e){
      blocked=std::string(e.what())=="unsafe parameter "+p.get_name();
    }
    need(blocked,"range check "+p.get_name());
  }
}
void test_tail(const std::string &mode){
  int writes=0,zeros=0;
  Guard guard([&](V v){
    if(v.zero()){++zeros;if(mode=="zero_failure" && zeros==2)throw std::runtime_error("injected");}
    else {++writes;if(mode=="send_failure")throw std::runtime_error("injected");}
  },-1);
  guard.engage(1.);
  guard.request({.06,0,0},1,now()+.8,now()+.8);
  const double limit=now()+.5;
  while(now()<limit&&guard.reason().empty())std::this_thread::sleep_for(std::chrono::milliseconds(1));
  guard.finish("test_deadline");
  guard.join();
  need(writes>0 && zeros>=3,"terminal zero burst");
  need(guard.reason()==(mode=="send_failure"?"publish_exception":"command_watchdog"),"latched cause");
  need(guard.tail_ok()==(mode=="guard_expiry"),"failed sends not counted as a good stop");
  need(guard.tail_count()==(mode=="zero_failure"?2:3),"published count");
  const auto sent=guard.snapshot();
  for(auto &s:sent)if(s.steady>=guard.stopped())need(s.v.zero(),"nonzero after exit");
}
int main(int argc,char** argv){
  const std::string mode=argc>=2?argv[1]:"";
  if(mode=="parameters"){
    rclcpp::init(0,nullptr);
    parameter_cases();
    rclcpp::shutdown();
  } else test_tail(mode);
  std::cout<<"PASS "<<mode<<std::endl;
}
