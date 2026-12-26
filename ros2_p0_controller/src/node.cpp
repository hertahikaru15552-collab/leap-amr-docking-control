#include <cstdio>
// LEAP P0, ROS 2 Humble, Linux. Never starts SLAM/Nav2 or modifies the vehicle.
#include "config.hpp"
#include "guard.hpp"
#include "permit.hpp"
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <filesystem>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <ctime>
#include <fcntl.h>
#include <sys/file.h>
#include <cstring>
#include <memory>
#include <optional>
#ifdef P0_HISTORY
#include <net/if.h>
#endif
namespace fs=std::filesystem;
namespace p0{
using Twist=geometry_msgs::msg::Twist;
using Odom=nav_msgs::msg::Odometry;
using IMU=sensor_msgs::msg::Imu;
using Scan=sensor_msgs::msg::LaserScan;
using TF=tf2_msgs::msg::TFMessage;
#ifdef P0_HISTORY
constexpr const char* topic="/p0_history/command_probe";
constexpr const char* origin="HISTORY";
#else
constexpr const char* topic="/cmd_vel";
constexpr const char* origin="LIVE_REQUESTED";
#endif
inline int64_t ns(const builtin_interfaces::msg::Time &s){return int64_t(s.sec)*1000000000LL+s.nanosec;}
inline double unix_s(){return std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();}
inline V velocity(const Twist& u){return {u.linear.x,u.linear.y,u.angular.z};}
inline void triple(std::ostream& f,V u){f<<u.x<<','<<u.y<<','<<u.w;}
inline double middle(std::vector<double> a){
  if(a.empty())return NaN;
  std::sort(a.begin(),a.end());
  return .5*(a[(a.size()-1)/2]+a[a.size()/2]);
}
struct Recorder {
  fs::path dir;
  double zero=now();
  std::ofstream cmd,odom,imu,raw,scan,ranges,echo,tf,events;
  std::vector<std::ofstream*> all;
  size_t sent=0;
  explicit Recorder(const std::string& name){
    auto* root=std::getenv("P0_LOG_ROOT");
    need(root&&*root,"missing_log_root");
    std::time_t tm=std::time(nullptr);
    std::ostringstream id;id<<std::put_time(std::gmtime(&tm),"%Y%m%dT%H%M%SZ")<<"_"<<name<<"_"<<getpid();
    dir=fs::path(root)/id.str();
    fs::create_directories(dir.parent_path());need(fs::create_directory(dir),"existing_run");
    need(fs::space(dir).available>32ULL*1024*1024,"low_disk");
    auto start=[&](std::ofstream& f,const char* file,const char* fields){
      f.open(dir/file);need(f.good(),"log_open");f<<std::setprecision(16)<<fields<<'\n';all.push_back(&f);
    };
    start(cmd,"cmd.csv","t,unix_ns,stage,vx,vy,wz");
    start(echo,"echo.csv","t,vx,vy,wz");
    start(odom,"odom.csv","t,stamp_ns,vx,vy,wz,px,py,qz,qw");
    const char* imuh="t,stamp_ns,wx,wy,wz,ax,ay,az,cov0";
    start(imu,"imu.csv",imuh);start(raw,"imu_raw.csv",imuh);
    start(scan,"scan.csv","t,stamp_ns,phase,unique,valid,reason,front_m,right_m,front_yaw,right_yaw,front_n,right_n,front_rms,right_rms,nearest,dx,dy,dyaw,vx,vy,wz,odom_vx,odom_vy,odom_wz,imu_wz,odom_t,imu_t,odom_stamp_ns,imu_stamp_ns,front_ok,right_ok,loss_count,imu_source");
    start(ranges,"ranges.csv","t,stamp_ns,angle_min,angle_increment,range_min,range_max,ranges_m_semicolon");
    start(tf,"tf.csv","t,parent,child,x,y,z,qx,qy,qz,qw");
    start(events,"events.csv","t,event");
    std::cout<<"LOG "<<dir.string()<<std::endl;
  }
  bool flush(Guard& guard){
    auto out=guard.snapshot();
    for(;sent<out.size();sent++){
      const auto &v=out[sent];cmd<<v.steady-zero<<','<<v.unix_ns<<','<<v.stage<<',';
      triple(cmd,v.v);cmd<<'\n';
    }
    for(auto*f:all){f->flush();if(!f->good())return false;}
    return true;
  }
};

class Session {
  rclcpp::Node& n;
  const std::string mode,arg;
  const bool live,rotate;
  const Config c;
  Recorder &log;
  Guard &guard;
  Permit permit;
  bool neutral_started=false;
  bool stop_ack=true;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subs;
  Stream od,raw,im,ls;
  Loss loss;
  bool use_raw=false,source_changed=false,raw_flagged=false;
  std::string graph_detail;
  const char* imu_name()const{return use_raw?"/imu":"/imu/ekf_input";}
  bool update(Stream& s,double t,int64_t stamp,const char* label){
    double wall=unix_s();
    if(s.update(t,stamp,wall,c.max_clock_skew_s))return true;
    halt(label);
    std::cerr<<label<<" stamp_ns="<<stamp<<" prior_ns="<<s.stamp
             <<" wall_delta_s="<<wall-double(stamp)*1e-9<<std::endl;
    return false;
  }
  Mount mount{};bool laser_tf=false,imu_tf=false,foot_tf=false;
  V measured{},requested{};
  double gyro=0,bias=0,unique_t=0,stationary=0,active_at=0;
  double deadline=0,rest_end=0,previous=0,progress_at=0,best=1e6,settled=0,verified=0;
  double last_observation=0,dt_odom=0,travel=0,turn=0,gyro_turn=0,valid_since=0,last_graph=0;
  int stage=0,votes=0;bool moving=false,started=false,confirming=false;
  std::string state="startup";
  Obs obs;
  std::vector<float> last_ranges;
  std::vector<double> zbase;
  std::vector<std::pair<double,V>> residuals;
  V initial{NaN,NaN,NaN};
  double t0(){return now()-log.zero;}
  void event(const std::string& item){log.events<<t0()<<','<<item<<'\n';}
  void halt(const char *reason){guard.finish(reason);}
  bool stationary_now(double t) const{
    return measured.still() && std::abs(gyro-bias)<.040 && stationary>0 && t-stationary>=.32;
  }
  bool common(double t) const{
    return laser_tf&&imu_tf&&foot_tf&&od.count>8&&im.count>8&&raw.count>8&&ls.count>=3&&unique_t>0&&
      t-od.at<c.odom_t&&t-im.at<c.imu_t&&t-raw.at<c.imu_t&&t-ls.at<c.scan_t;
  }
  void tf_callback(const TF &msg){
    for(const auto& x:msg.transforms){
      const auto &a=x.header.frame_id,&b=x.child_frame_id;
      bool laser=a=="base_link"&&b=="laser_frame",gyro_link=a=="base_link"&&b=="imu_link";
      bool foot=a=="base_footprint"&&b=="base_link";
      if(!laser&&!gyro_link&&!foot)continue;
      const auto &p=x.transform.translation;const auto &q=x.transform.rotation;
      log.tf<<t0()<<','<<a<<','<<b<<','<<p.x<<','<<p.y<<','<<p.z<<','<<q.x<<','<<q.y<<','<<q.z<<','<<q.w<<'\n';
      if(!inside(std::hypot(p.x,p.y),0,.25)||!inside(p.z,-.25,.25)||
         !inside(q.w*q.w+q.x*q.x+q.y*q.y+q.z*q.z,.99,1.01)||
         !inside(std::hypot(q.x,q.y),0,.04)){halt("invalid_tf");return;}
      const double ang=std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));
      if(std::abs(ang)>.20){halt("tf_axis");return;}
      if(laser){
        if(laser_tf&&(std::hypot(mount.x-p.x,mount.y-p.y)>.0001||std::abs(ang-mount.yaw)>.0001)){
          halt("tf_changed");return;
        }
        mount={p.x,p.y,ang};laser_tf=true;
      }
      if(gyro_link)imu_tf=true;
      if(foot)foot_tf=true;
    }
  }
  void odom_callback(const Odom& a){
    double t=now();auto before=od.at;measured=velocity(a.twist.twist);
    if(!measured.valid()||a.header.frame_id!="odom"||a.child_frame_id!="base_link"){
      halt("invalid_odom");return;
    }
    bool ok=update(od,t,ns(a.header.stamp),"odom_time");
    log.odom<<t-log.zero<<','<<ns(a.header.stamp)<<',';triple(log.odom,measured);
    const auto &p=a.pose.pose;log.odom<<','<<p.position.x<<','<<p.position.y<<','<<p.orientation.z<<','<<p.orientation.w<<'\n';
    if(!ok||(started&&t-before>=c.odom_t)){halt("odom_time");return;}
    if(measured.still()){if(!stationary)stationary=t;}else stationary=0;
    if(started&&live){
      dt_odom=t-before;
      travel+=dt_odom*measured.speed();turn+=dt_odom*std::abs(measured.w);
      if(measured.speed()>odom_speed_trip||std::abs(measured.w)>odom_yaw_trip)halt("odom_overspeed");
      if(travel>travel_budget||turn>turn_budget)halt("motion_budget");
    }
  }
  void imu_callback(const IMU& a,bool is_raw){
    const double t=now();const int64_t stamp=ns(a.header.stamp);
    auto& u=a.angular_velocity;auto& z=a.linear_acceleration;
    const double cov=a.angular_velocity_covariance[0];
    auto record=[&](std::ostream& f){
      f<<t-log.zero<<','<<stamp<<','<<u.x<<','<<u.y<<','<<u.z<<','<<z.x<<','<<z.y<<','<<z.z<<','<<cov<<'\n';
    };
    if(is_raw){
      record(log.raw);const double prior=raw.at;
      if(!update(raw,t,stamp,"imu_raw_time")||(started&&t-prior>=c.imu_t)){halt("imu_raw_time");return;}
    }
    if(a.header.frame_id!="imu_link"||!std::isfinite(u.z)||!std::isfinite(cov)||
       (cov<0 && !(is_raw&&cov==-1))){
      halt("invalid_imu");return;}
    if(is_raw!=use_raw)return;
    if(is_raw&&cov==-1&&!raw_flagged){
      raw_flagged=true;
      std::cerr<<"WARNING /imu angular_velocity_covariance[0]=-1: LEAP-specific raw z, not a valid ROS estimate. Verify stationary bias."<<std::endl;
      event("raw_covariance_minus_one");
    }
    const double old=im.at;
    record(log.imu);
    if(!update(im,t,stamp,"imu_time")||(started&&t-old>=c.imu_t)){halt("imu_time");return;}
    gyro=u.z;
    if(!started&&measured.still())zbase.push_back(gyro);
    if(started&&live){
      gyro_turn+=(t-old)*std::abs(gyro-bias);
      if(std::abs(gyro-bias)>imu_yaw_trip)halt("imu_overspeed");
      if(gyro_turn>turn_budget)halt("motion_budget");
    }
  }
  void scan_callback(const Scan &a){
    double t=now(),old=ls.at;
    bool good=update(ls,t,ns(a.header.stamp),"scan_time");
    if(!good||(started&&t-old>=c.scan_t))halt("scan_time");
    if(a.header.frame_id!="laser_frame"||a.ranges.size()!=360){halt("scan_frame");return;}
    const bool distinct=last_ranges.size()!=360||
      std::memcmp(a.ranges.data(),last_ranges.data(),360*sizeof(float))!=0;
    if(distinct){
      last_ranges=a.ranges;
      if(started&&mode!="lift"&&t-unique_t>=c.change_t)halt("scan_frozen");
      unique_t=t;
    }
    if(laser_tf)obs=measure(a.ranges,a.angle_min,a.angle_increment,a.range_min,a.range_max,mount,c,
                      (mode=="align"||mode=="check")?arg:"corner");
    else {obs=Obs{};obs.why="waiting_tf";}
    if(confirmed_layout_bad())halt("scan_layout");
    if(live&&started&&mode!="lift"&&obs.nearest<c.clearance)halt("near_return");
    const bool valid=good&&laser_tf&&obs.valid();
    if(started&&mode=="align"&&guard.reason().empty()){
      if(!valid){
        requested={};guard.hold_zero();
        votes=0;settled=0;verified=0;confirming=false;state="ref_wait";
        if(obs.why=="outside_capture")halt("outside_capture");
        else if(!loss.frame(t,false))halt("reference_lost");
        else event("ref_wait_"+obs.why);
      }else if(distinct&&loss.count){
        if(!loss.frame(t,true))halt("reference_lost");
        else{state="align";event("reference_recovered");}
      }
    }
    if(live&&started&&mode!="lift"&&!requested.zero()&&
       !coverage_limit(obs,requested,c,mode=="align"))halt("insufficient_coverage");
    if(!valid)valid_since=0;else if(distinct&&!valid_since)valid_since=t;
    auto& f=log.scan;
    f<<t-log.zero<<','<<ls.stamp<<','<<state<<','<<distinct<<','<<valid<<','<<obs.why<<','
     <<obs.front.d<<','<<obs.right.d<<','<<obs.front.a<<','<<obs.right.a<<','
     <<obs.front.count<<','<<obs.right.count<<','<<obs.front.rms<<','<<obs.right.rms<<','<<obs.nearest<<',';
    if(valid)triple(f,obs.error);else f<<"nan,nan,nan";
    f<<',';triple(f,guard.command());f<<',';triple(f,measured);
    f<<','<<gyro<<','<<od.at-log.zero<<','<<im.at-log.zero<<','<<od.stamp<<','<<im.stamp
     <<','<<obs.front.ok<<','<<obs.right.ok<<','<<loss.count<<','<<imu_name()<<'\n';
    log.ranges<<t-log.zero<<','<<ls.stamp<<','<<a.angle_min<<','<<a.angle_increment<<','<<a.range_min<<','<<a.range_max<<',';
    for(size_t i=0;i<a.ranges.size();i++)log.ranges<<(i?";":"")<<a.ranges[i];
    log.ranges<<'\n';
    if(!started||mode!="align"||!guard.reason().empty())return;
    if(!valid||loss.count)return;
    if(!distinct)return;
    const auto e=obs.error;
    if(last_observation>0&&(std::hypot(e.x-prev_error.x,e.y-prev_error.y)>.055||
         std::abs(wrap(e.w-prev_error.w))>5.*deg)){halt("reference_jump");return;}
    if(t-last_observation>.26){
      if(confirming){halt("confirmation_gap");return;}
      votes=0;settled=0;
    }
    last_observation=t;prev_error=e;
    residuals.push_back({t,e});
    bool near=e.speed()<=c.tol&&std::abs(e.w)<=c.atol;
    if(near&&stationary_now(t)){
      if(!votes)settled=t;
      votes++;
      if(votes>=c.confirmations&&t-settled>=.5&&!confirming){
        confirming=true;verified=t;state="verify";event("confirmed_hold");}
      if(confirming&&votes>=c.confirmations&&t-verified>=.60)halt("converged");
    }else{
      if(confirming){halt("settle_lost");return;}
      votes=0;settled=0;
    }
    double cost=std::hypot(e.speed(),.25*std::abs(e.w));
    if(cost<best-.0025){best=cost;progress_at=t;}
  }
  V prev_error{};
  bool confirmed_layout_bad()const{return obs.why=="scan_layout";}
  bool graph(){
    std::string issues;
    auto issue=[&](const std::string& what){if(!issues.empty())issues+=";";issues+=what;};
    auto source=[&](const char* name,const char* node,const char* type,bool reliable,bool optional=false){
      auto x=n.get_publishers_info_by_topic(name);
      if(x.empty()){
        if(!optional)issue(std::string(name)+" missing publisher "+node);
        return false;
      }
      if(x.size()!=1)issue(std::string(name)+" publisher count="+std::to_string(x.size()));
      for(const auto& ep:x){
        if(ep.node_name()!=node)issue(std::string(name)+" unexpected node="+ep.node_name()+" expected="+node);
        if(ep.topic_type()!=type)issue(std::string(name)+" unexpected type="+ep.topic_type());
        if(ep.qos_profile().get_rmw_qos_profile().reliability!=
           (reliable?RMW_QOS_POLICY_RELIABILITY_RELIABLE:RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT))
          issue(std::string(name)+(reliable?" expected RELIABLE":" expected BEST_EFFORT"));
      }
      return true; // a conflicting publisher is never treated as an absent adapter
    };
    source("/odom","leap_ros_max","nav_msgs/msg/Odometry",false);
    source("/scan","leap_ros_max","sensor_msgs/msg/LaserScan",false);
    const bool have_raw=source("/imu","leap_ros_max","sensor_msgs/msg/Imu",false);
    const bool adapter=source("/imu/ekf_input","ekf_input_adapter","sensor_msgs/msg/Imu",true,
                              c.allow_raw_imu_fallback&&(!started||use_raw));
    if(!started&&have_raw&&issues.empty()){
      const bool fallback=!adapter&&c.allow_raw_imu_fallback;
      if(use_raw!=fallback){
        use_raw=fallback;source_changed=true;
        // A late-discovered adapter must earn a fresh quiet interval and baseline.
        zbase.clear();gyro=0.;im.at=0.;im.stamp=0;
        event(use_raw?"imu_fallback_raw":"imu_adapter_selected");
        std::cerr<<(use_raw?"WARNING /imu/ekf_input absent; using /imu angular_velocity.z (LEAP fallback)"
                            :"IMU adapter available; restarting preflight on /imu/ekf_input")<<std::endl;
      }
    }
    auto writers=n.get_publishers_info_by_topic(topic);
    const char *fatal=nullptr;
    if(live&&writers.empty())issue(std::string(topic)+" missing local writer");
    for(const auto& ep:writers)if(!live||writers.size()>1||ep.node_name()!=n.get_name()){
      issue(std::string(topic)+" conflicting publisher="+ep.node_name());fatal="velocity_conflict";
    }
    int controllers=0;
    for(const auto& ep:n.get_subscriptions_info_by_topic(topic)){
      if(ep.node_name()==n.get_name())continue;
      if(ep.node_name()!="leap_ros_max"||ep.topic_type()!="geometry_msgs/msg/Twist"||
         ep.qos_profile().get_rmw_qos_profile().reliability!=RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT){
        issue(std::string(topic)+" unexpected subscriber="+ep.node_name()+" type="+ep.topic_type()+" expected leap_ros_max/Twist/BEST_EFFORT");
        // Discovery may report unnamed entities before the graph identifies the node.
        // Fail closed: graph_ok stays false. Waiting is allowed only before any command.
        const bool transient=ep.node_name()=="_NODE_NAME_UNKNOWN_"||
                             ep.node_name()=="_CREATED_BY_BARE_DDS_APP_";
        if(live && (!transient||permit.attempted()||started))fatal="unexpected_consumer";
      }else ++controllers;
    }
    if(controllers!=1)issue(std::string(topic)+" leap_ros_max subscriber count="+std::to_string(controllers));
    graph_detail=issues;
    if(fatal)halt(fatal);
    if(fatal||(started&&!issues.empty()))std::cerr<<"graph=0 ["<<issues<<"]"<<std::endl;
    return issues.empty();
  }
public:
  Session(rclcpp::Node& node,std::string op,std::string input,const Config& config,Recorder& l,Guard& g):
      n(node),mode(op),arg(input),live(mode!="check"),rotate(arg=="cw"||arg=="ccw"),c(config),log(l),guard(g),permit(node,live,[this](const std::string& s){event(s);}){
    auto sensor=rclcpp::SensorDataQoS().keep_last(10);
    subs.emplace_back(n.create_subscription<TF>("/tf_static",rclcpp::QoS(10).reliable().transient_local(),[this](TF::ConstSharedPtr msg){tf_callback(*msg);}));
    subs.emplace_back(n.create_subscription<Odom>("/odom",sensor,[this](Odom::ConstSharedPtr msg){odom_callback(*msg);}));
    subs.emplace_back(n.create_subscription<IMU>("/imu",sensor,[this](IMU::ConstSharedPtr a){imu_callback(*a,true);}));
    subs.emplace_back(n.create_subscription<IMU>("/imu/ekf_input",rclcpp::QoS(10).reliable(),[this](IMU::ConstSharedPtr a){imu_callback(*a,false);}));
    subs.emplace_back(n.create_subscription<Scan>("/scan",rclcpp::SensorDataQoS().keep_last(2),[this](Scan::ConstSharedPtr a){scan_callback(*a);}));
    if(live)subs.emplace_back(n.create_subscription<Twist>(topic,rclcpp::SensorDataQoS().keep_last(16),[this](Twist::ConstSharedPtr msg){
      log.echo<<t0()<<',';triple(log.echo,velocity(*msg));log.echo<<'\n';
    }));
  }
  void run(rclcpp::Executor &exec);
  void report(const std::string &reason);
  std::string shutdown_sequence(rclcpp::Executor& exec);
};
} // namespace p0

namespace p0 {
void Session::run(rclcpp::Executor& exec){
  bool graph_ok=false;
  double good_at=0,next_log=0,gui=0,graph_wait=0;
  const auto& steps=rotate?c.yaw_levels:c.levels;
  const double length=mode=="lift"?c.pulse:c.plateau;
  auto pulse=[&](double t){
    stage++;moving=true;state="pulse";deadline=t+length;rest_end=deadline+c.rest;
    requested=direction(arg,mode=="lift"?(rotate?c.yaw:c.lift):steps.at(stage-1));
    event("pulse_"+std::to_string(stage));
  };
  while(guard.reason().empty()){
    exec.spin_some(std::chrono::milliseconds(4));
    if(!rclcpp::ok()){halt("context_lost");break;}
    double t=now();
    if(!guard.reason().empty())break;
    if(t-last_graph>=.14){
      last_graph=t;graph_ok=graph();
      if(source_changed){good_at=0;source_changed=false;}
      if((started||permit.attempted())&&!graph_ok){halt("graph_changed");break;}
    }
    if(t-next_log>=.15){next_log=t;if(!log.flush(guard)){halt("disk_error");break;}}
    if(t-gui>=1.0){
      gui=t;
      std::cout<<state<<" graph="<<graph_ok<<" tf="<<(laser_tf&&imu_tf&&foot_tf)
               <<" odom="<<od.count<<" imu="<<im.count<<" scan="<<ls.count
               <<" front="<<obs.front.d<<" right="<<obs.right.d<<" ref="<<obs.why;
      std::cout<<" imu_source="<<imu_name();
      if(!graph_ok)std::cout<<" ["<<graph_detail<<"]";
      if(!laser_tf)std::cout<<" missing /tf_static:base_link->laser_frame";
      if(!imu_tf)std::cout<<" missing /tf_static:base_link->imu_link";
      if(!foot_tf)std::cout<<" missing /tf_static:base_footprint->base_link";
      if(!im.count||t-im.at>=c.imu_t)std::cout<<" stale "<<imu_name();
      if(!od.count||t-od.at>=c.odom_t)std::cout<<" stale /odom";
      if(!ls.count||t-ls.at>=c.scan_t)std::cout<<" stale /scan";
      if(obs.valid()){
        V proposed=dock(obs.error,c);
        const bool visible=enough(obs,proposed);
        const bool permitted=coverage_limit(obs,proposed,c,mode=="align"||mode=="check");
        std::cout<<" dx="<<obs.error.x<<" dy="<<obs.error.y<<" yaw_deg="<<obs.error.w/deg
                 <<" translation_coverage="<<visible<<" align_permitted="<<permitted;
        if(permitted&&!visible)std::cout<<" BLIND_REVERSE_LIMIT_0.04";
      }
      std::cout<<std::endl;
    }
    t=now();
    if(!started){
      if(permit.attempted()&&!common(t)){halt("permit_sensor_loss");break;}
      if(!common(t)||!graph_ok){good_at=0;zbase.clear();}
      else if(!good_at){good_at=t;graph_wait=t;zbase.clear();}
      if(t-log.zero>=18.){halt(graph_wait?"unstable_preflight":"preflight_timeout");break;}
      if(good_at&&t-good_at>=1.60&&zbase.size()>=35){
        bias=middle(zbase);
        if(!inside(bias,-.12,.12)||!stationary_now(t)){halt("not_stationary");break;}
        if(live&&mode!="lift"&&(obs.nearest<c.clearance||t-unique_t>=c.change_t)){halt("unsafe_clearance");break;}
        if(mode=="align"&&(!obs.valid()||!valid_since||t-valid_since<.50)){
          halt("reference_not_ready");break;}
        if(mode=="align"){
          V goal=dock(obs.error,c);
          if(!coverage_limit(obs,goal,c,true)){halt("insufficient_coverage");break;}
          if(!enough(obs,goal))event("blind_reverse_limited");
        }
        if(mode=="step"&&!enough(obs,direction(arg,steps.front()))){halt("insufficient_coverage");break;}
        if(live){
          if(auto reason=permit.poll(guard)){halt(reason);break;}
          if(!neutral_started && permit.needs_neutral()){
            guard.engage(4.0+(mode=="align"?c.timeout+.1:(mode=="lift"?length+c.rest+1.:(length+c.rest)*steps.size()+1.)));
            neutral_started=true;
          }
          if(!permit.ready()){
            state="await_permit";
            guard.request({},0,t,std::min({od.at+c.odom_t,im.at+c.imu_t,raw.at+c.imu_t,ls.at+c.scan_t}));
            std::this_thread::sleep_for(std::chrono::milliseconds(4));
            continue;
          }
          // Timers for the pulse and response analysis exclude the zero command handshake.
          t=now();
        }
        started=true;active_at=t;progress_at=t;previous=t;
        event("ready");
        if(mode=="check"){state="observing";deadline=t+c.check;}
        else {
          if(mode=="align"){
            initial=obs.error;state="align";last_observation=0;deadline=t+c.timeout;
          }else pulse(t);

        }
      }
    }
    if(started&&guard.reason().empty()){
      if(!common(t)){halt("sensor_timeout");break;}
      if(mode=="check"){if(t>=deadline)halt("checked");}
      else{
        if(auto reason=permit.poll(guard)){halt(reason);break;}
        t=now();
        double expiry=std::min({od.at+c.odom_t,im.at+c.imu_t,raw.at+c.imu_t,ls.at+c.scan_t});
        if(mode!="lift"){
          expiry=std::min(expiry,unique_t+c.change_t);
          if(t>=expiry||obs.nearest<c.clearance){halt("clearance_or_freshness");break;}
        }
        if(mode=="align"){
          if(t>=deadline){halt("align_timeout");break;}
          if(loss.expired(t)){halt("reference_lost");break;}
          if(t-progress_at>=c.progress&&!confirming){halt("no_progress");break;}
          V goal{};
          if(!loss.count&&obs.valid()){
            goal=dock(obs.error,c);
            if(!coverage_limit(obs,goal,c,true)){halt("insufficient_coverage");break;}
          }
          stage=1;
          if(!last_observation||goal.zero()||confirming)requested={};
          else requested=ramp(requested,goal,std::clamp(t-previous,0.,.04),c);
          previous=t;
        }else{
          if(moving&&t>=deadline){
            moving=false;requested={};state="rest";event("pulse_end");
          }
          if(!moving&&t>=rest_end){
            if(!stationary_now(t)){halt("failed_to_settle");break;}
            if(mode=="lift"||stage==static_cast<int>(steps.size())){halt("completed");break;}
            pulse(t);
          }
        }
        if(mode!="lift"&&!requested.zero()&&!coverage_limit(obs,requested,c,mode=="align")){
          halt("insufficient_coverage");break;
        }
        guard.request(requested,stage,deadline,expiry);
      }
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(4));
  }
}
std::string Session::shutdown_sequence(rclcpp::Executor& exec){
  // Single path for normal completion, Guard fault/key/signal, and exceptions.
  // Guard latches in its own thread, owns all zero writes, then terminates.
  guard.finish("internal");
  guard.join();
  const auto reason=guard.reason();
  if(live && permit.attempted()){
    try{stop_ack=permit.verify_stop(exec,guard.last_attempt_done());}
    catch(...){stop_ack=false;}
    if(!stop_ack)event("permit_stop_unverified");
    if(!guard.tail_ok())event("terminal_zero_failed");
    if(started && stop_ack && permit.state_at_stop()!=2)event("stop_state_unexpected");
  }
  event(reason);
  if(live&&!started)std::cout<<"Motion never started. Inspect events.csv."<<std::endl;
  // Retain the original observation window; no command writes or service
  // polling in this tail. Do not let delayed callbacks suppress STOP.
  bool drain_ok=true;
  try{
    const double end=guard.stopped()+.80;
    if(live&&(started||neutral_started))while(now()<end&&rclcpp::ok()){
      exec.spin_some(std::chrono::milliseconds(5));std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
  }catch(...){drain_ok=false;event("observation_drain_error");}
  if(!stop_ack)return "permit_stop_unverified";
  if(!guard.tail_ok())return "terminal_zero_failed";
  if(!drain_ok)return "observation_drain_error";
  if(started&&live&&permit.state_at_stop()!=2&&(reason=="completed"||reason=="converged"))
    return "permit_state_changed";
  return reason;
}
void Session::report(const std::string& reason){
  std::string result=reason.empty()?"unhandled":reason;
  std::vector<double> xs,ys,as;
  const double stop=guard.stopped();
  for(auto& p:residuals)if(p.first>=stop-.65&&p.first<=stop){
    xs.push_back(p.second.x);ys.push_back(p.second.y);as.push_back(p.second.w);}
  const double dx=middle(xs),dy=middle(ys),angle=middle(as);
  const bool aligned=result=="converged"&&votes>=c.confirmations&&xs.size()>=3&&std::hypot(dx,dy)<=.020&&std::abs(angle)<=2*deg;
  const bool full=arg=="corner";
  auto val=[](double v){if(!std::isfinite(v))return std::string("null");
    std::ostringstream s;s<<std::setprecision(13)<<v;return s.str();};
  std::ofstream meta(log.dir/"result.json");
  meta<<"{\"schema\":1,\"version\":\"17d\",\"source\":\""<<(live?origin:"OBSERVE")<<"\",\"mode\":\""<<mode<<"\",\"arg\":\""<<arg
      <<"\",\"started\":"<<(started?"true":"false")<<",\"reason\":\""<<result<<"\",\"start_s\":"<<val(started?active_at-log.zero:NaN)
      <<",\"stop_s\":"<<val(stop-log.zero)<<",\"duration_s\":"<<val(started?stop-active_at:NaN)
      <<",\"target_front\":"<<c.front<<",\"target_right\":"<<c.right<<",\"yaw_trim_deg\":"<<c.trim/deg
      <<",\"hard_v\":"<<hard_v<<",\"hard_w\":"<<hard_w<<",\"vmax\":"<<c.v<<",\"wmax\":"<<c.w
      <<",\"min_v\":"<<c.min_v<<",\"min_w\":"<<c.min_w
      <<",\"line_rms_max\":"<<c.line_rms_max<<",\"line_inlier_ratio\":"<<c.line_inlier_ratio
      <<",\"max_clock_skew_s\":"<<c.max_clock_skew_s<<",\"imu_source\":\""<<imu_name()<<"\""
      <<",\"raw_covariance_flagged\":"<<(raw_flagged?"true":"false")
      <<",\"allow_blind_reverse_in_align\":"<<(c.allow_blind_reverse_in_align?"true":"false")
      <<",\"rest_s\":"<<c.rest<<",\"plateau_s\":"<<c.plateau<<",\"pulse_s\":"<<c.pulse
      <<",\"initial_dx\":"<<val(initial.x)<<",\"initial_dy\":"<<val(initial.y)<<",\"initial_yaw\":"<<val(initial.w)
      <<",\"final_dx\":"<<val(dx)<<",\"final_dy\":"<<val(dy)<<",\"final_yaw\":"<<val(angle)
      <<",\"final_scans\":"<<xs.size()<<",\"aligned_observed\":"<<(aligned?"true":"false")
      <<",\"votes\":"<<votes<<",\"imu_bias\":"<<val(started?bias:NaN)<<",\"cmd_count\":"<<log.sent
      <<",\"odom_count\":"<<od.count<<",\"imu_count\":"<<im.count<<",\"scan_count\":"<<ls.count
      <<",\"status_timeouts\":"<<permit.timeouts()<<",\"status_retries\":"<<permit.retries()
      <<",\"stop_confirmed\":"<<(permit.attempted()&&stop_ack?"true":"false")
      <<",\"state_at_stop\":"<<permit.state_at_stop()<<",\"tail_zeros\":"<<guard.tail_count()
      <<",\"quiet_ms\":"<<val(permit.silent_ms())
      <<",\"scan_timeout\":"<<c.scan_t<<",\"changed_timeout\":"<<c.change_t
      <<",\"imu_timeout\":"<<c.imu_t<<",\"odom_timeout\":"<<c.odom_t
      <<",\"stages\":"<<stage<<",\"topic\":\""<<topic<<"\",\"unverified_drive\":true}\n";
  meta.close();
  std::ofstream r(log.dir/"report.md");
  r<<"# LEAP P0 / "<<mode<<" / "<<arg<<"\n\nSource "<<(live?origin:"OBSERVE")<<" · exit "<<result
   <<"\n\nElapsed (s) "<<val(started?stop-active_at:NaN)<<" · /odom "<<od.count<<" · "<<imu_name()<<" "<<im.count
   <<" · /scan "<<ls.count<<" · published "<<log.sent<<"\n\n";
  if(mode=="align"){
    r<<"Laser reference only. "<<(full?"XY + yaw":"Normal distance + yaw; tangent unobserved.")
     <<"\n\n|Stage|Distance mm|Yaw deg|\n|---|---:|---:|\n|Before|"<<val(initial.speed()*1000)<<"|"<<val(initial.w/deg)
     <<"|\n|Last window|"<<val(std::hypot(dx,dy)*1000)<<"|"<<val(angle/deg)
     <<"|\n\nMulti-frame check "<<(aligned?"PASS":"NOT PASSED")<<" · votes "<<votes<<".\n\n";
  }
  r<<"Commands are local publish records. Delivery, physical stop, wheel polarity and absolute accuracy require independent evidence.\n";
  r.close();need(meta.good()&&r.good(),"report_write");
  if(live)std::cout<<"17d | STATUS timeouts="<<permit.timeouts()<<" retries="<<permit.retries()
      <<" | zero tail="<<guard.tail_count()<<" quiet_ms="<<permit.silent_ms()
      <<" | Manual="<<(permit.attempted()&&stop_ack?"confirmed":"UNVERIFIED")<<std::endl;
  std::cout<<"END "<<result<<" | samples "<<od.count<<" | commands "<<log.sent<<" | "<<log.dir.string()<<std::endl;
}
}
int main(int argc,char**argv){
  using namespace p0;
  if(argc<3){std::cerr<<"usage: p0 check|align corner|front|right OR lift|step forward|back|left|right|ccw|cw [--live]\n";return 2;}
  try{
    const std::string mode=argv[1],arg=argv[2];
    const bool live=mode!="check";
    need(!live||mode=="lift"||mode=="step"||mode=="align","unknown_mode");
    if(mode=="check"||mode=="align")need(arg=="front"||arg=="right"||arg=="corner","unknown_reference");
    else (void)direction(arg,0.);
#ifdef P0_HISTORY
    struct if_nameindex *ports=if_nameindex();
    need(ports&&ports[0].if_index&&std::string(ports[0].if_name)=="lo"&&!ports[1].if_index,"loopback_only");
    if_freenameindex(ports);
    need(std::getenv("ROS_LOCALHOST_ONLY")&&std::string(std::getenv("ROS_LOCALHOST_ONLY"))=="1","localhost_only");
#else
    if(live){
      need(argc>=4&&std::string(argv[3])=="--live","explicit_--live_required");
      need(isatty(STDIN_FILENO)&&tcgetpgrp(STDIN_FILENO)==getpgrp(),"foreground_tty_required");
    }
#endif
    need(argc>=3&&argc<=7,"arguments");
    int ix=3;
    if(ix<argc&&std::string(argv[ix])=="--live"){need(live,"check_only");++ix;}
    need(ix+3==argc&&std::string(argv[ix])=="--ros-args"&&std::string(argv[ix+1])=="--params-file","params_required");
    const int lockfd=open(P_tmpdir "/leap_p0_singleton.lock",O_CREAT|O_WRONLY|O_NOFOLLOW,0600);
    need(lockfd>=0&&flock(lockfd,LOCK_EX|LOCK_NB)==0,"another_p0_process");
    handlers();
    rclcpp::init(argc,argv,rclcpp::InitOptions(),rclcpp::SignalHandlerOptions::None);
    auto node=std::make_shared<rclcpp::Node>("leap_p0",rclcpp::NodeOptions().start_parameter_services(false).enable_rosout(false));
    Config c=settings(*node);
    need(!node->get_parameter("use_sim_time").as_bool(),"no_sim_clock");
    Recorder log(mode+"_"+arg);
    fs::copy_file(argv[ix+2],log.dir/"parameters.yaml");
    std::ofstream(log.dir/"intent.json")<<"{\"source\":\""<<(live?origin:"OBSERVE")<<"\",\"mode\":\""<<mode<<"\",\"arg\":\""<<arg<<"\"}\n";
    Terminal terminal(live);
    rclcpp::Publisher<Twist>::SharedPtr pub;
    if(live)pub=node->create_publisher<Twist>(topic,rclcpp::QoS(1).best_effort().durability_volatile());
    Guard guard([&](V v){
      Twist msg;msg.linear.x=v.x;msg.linear.y=v.y;msg.angular.z=v.w;pub->publish(msg);
    },terminal.fd());
    Session session(*node,mode,arg,c,log,guard);
    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(node);
    std::cout<<(live?"P0 17d | Verify lock and grant, then no in-motion STATUS. Any key requests stop.":"OBSERVE ONLY: no command publisher.")<<std::endl;
    try{session.run(exec);}
    catch(...){guard.finish("exception");}
    auto reason=session.shutdown_sequence(exec);
    if(!log.flush(guard))reason="disk_error";
    session.report(reason);
    exec.remove_node(node);rclcpp::shutdown();
    return (reason=="completed"||reason=="converged"||reason=="checked")?0:3;
  }catch(const std::exception& e){
    std::cerr<<"P0 refused or aborted: "<<e.what()<<std::endl;
    if(rclcpp::ok())rclcpp::shutdown();
    return 2;
  }
}
