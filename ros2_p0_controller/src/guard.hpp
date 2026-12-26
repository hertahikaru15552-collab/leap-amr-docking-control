#pragma once
#include "core.hpp"
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <csignal>
#include <atomic>
#include <mutex>
#include <thread>
#include <functional>
namespace p0 {
inline volatile std::sig_atomic_t caught_signal=0;
inline void catch_signal(int sig){caught_signal=sig;}
inline void handlers(){
  struct sigaction sa{};sa.sa_handler=catch_signal;
  sigemptyset(&sa.sa_mask);
  for(int s:{SIGINT,SIGTERM,SIGHUP,SIGQUIT,SIGTSTP,SIGPIPE})sigaction(s,&sa,nullptr);
}
class Terminal {
  termios old_{};bool active_=false;
public:
  explicit Terminal(bool must){
    if(!isatty(STDIN_FILENO)){need(!must,"interactive_tty_required");return;}
    need(tcgetattr(STDIN_FILENO,&old_)==0,"tty_get");
    auto t=old_;
    t.c_lflag&=~(ICANON|ECHO|IEXTEN);t.c_iflag&=~(IXON|IXOFF);
    t.c_cc[VMIN]=1;t.c_cc[VTIME]=0;
    need(tcsetattr(STDIN_FILENO,TCSANOW,&t)==0,"tty_set");
    active_=true;
  }
  ~Terminal(){if(active_)tcsetattr(STDIN_FILENO,TCSANOW,&old_);}
  int fd()const{return active_?STDIN_FILENO:-1;}
};
struct Sent {double steady;int64_t unix_ns;int stage;V v;};
// This is the ONLY publisher thread. No ROS callbacks, file I/O or graph queries here.
class Guard{
  using Fn=std::function<void(V)>;
  Fn send_;
  int fd_;
  mutable std::mutex mu_;
  std::thread task_;
  bool engaged_=false,pending_zero_=false;
  std::string why_;
  V requested_{},last_{};
  double lease_=0,deadline_=0,stop_at_=0,limit_=0;
  // The publishing thread owns this tail. Main reads it only after join().
  int zero_attempts_=0,zero_ok_=0;
  double last_attempt_done_=0;
  bool publish_error_=false;
  int stage_=0;
  double neutral_sent_=0.;
  std::vector<Sent> records_;
  void latch(const std::string& why,double t){
    if(!why_.empty())return;
    why_=why;stop_at_=t;requested_={};deadline_=t;lease_=t;
  }
  void loop(){
    double next=0;
    bool notified=false;
    while(true){
      pollfd f{notified?-1:fd_,POLLIN,0};
      int n=poll(&f,1,3);
      std::lock_guard<std::mutex> lock(mu_);
      const double t=now();
      if(caught_signal)latch("signal_stop",t);
      else if(n>0 && (f.revents&POLLIN)){
        latch("key_stop",t);
        // Never block in read(2) on the stop path. Discard keys only after zeroing.
      }else if((n>0 && f.revents)|| (n<0 && errno!=EINTR))latch("terminal_lost",t);
      if(engaged_&&why_.empty()){
        if(t>=limit_)latch("hard_timeout",t);
        if(t>=lease_)latch("command_watchdog",t);
        if(t>=deadline_)requested_={};
      }
      bool stop=!why_.empty();
      if(stop && !notified){notified=true;next=0;}
      // Pace only stage 0. Restore the normal cadence immediately on arm or stop.
      const bool first_active=stage_>0&&!records_.empty()&&records_.back().stage==0;
      if(engaged_&&(pending_zero_||first_active||t>=next||(!last_.zero()&&requested_.zero()))){
        V u=(stop||pending_zero_)?V{}:bound(requested_,hard_v,hard_w);
        pending_zero_=false;
        try{
          send_(u);
          if(stop)++zero_ok_;
          int64_t wall=std::chrono::duration_cast<std::chrono::nanoseconds>(
              std::chrono::system_clock::now().time_since_epoch()).count();
          last_=u;
          if(!stop && stage_==0 && u.zero())neutral_sent_=now();
          if(records_.size()<5000)records_.push_back({t,wall,stage_,u});
          else latch("command_log_overflow",t);
        }catch(...){publish_error_=true;latch("publish_exception",t);}
        last_attempt_done_=now();
        if(stop)++zero_attempts_;
        next=(!stop && stage_==0)?now()+.060:t+.019;
      }
      if(stop&&(!engaged_||zero_attempts_>=tail_frames)){if(fd_>=0)tcflush(fd_,TCIFLUSH);return;}
    }
  }
public:
  Guard(Fn send,int fd):send_(std::move(send)),fd_(fd){
    records_.reserve(5000);task_=std::thread([this](){loop();});
  }
  Guard(const Guard&)=delete;
  void engage(double timeout){
    std::lock_guard<std::mutex> lock(mu_);
    if(!why_.empty()||engaged_)return;
    double t=now();limit_=t+timeout;lease_=t+.10;deadline_=t;engaged_=true;
  }
  void request(V v,int stage,double deadline,double freshness){
    std::lock_guard<std::mutex> lock(mu_);
    if(!engaged_||!why_.empty())return;
    double t=now();
    if(t>=lease_||t>=limit_){latch("command_watchdog",t);return;}
    if(!v.valid()||!std::isfinite(deadline)||!std::isfinite(freshness)||
       v.speed()>hard_v+1e-8||std::abs(v.w)>hard_w+1e-8){latch("invalid_request",t);return;}
    stage_=stage;
    lease_=std::min(t+.095,freshness);
    if(t>=lease_){latch("stale_input",t);return;}
    deadline_=deadline;
    requested_=t<deadline?v:V{};
  }
  // Request an immediate zero even if a valid scan is queued behind a bad one.
  // This never extends a command lease or clears a latched fault.
  void hold_zero(){
    std::lock_guard<std::mutex> lock(mu_);
    if(engaged_&&why_.empty()){requested_={};pending_zero_=true;}
  }
  // During arming, use only the middle of a zero-heartbeat interval for an RPC.
  // Do not sleep, hold the publisher lock across a service call, or renew a lease.
  bool neutral_slot(double after)const{
    std::lock_guard<std::mutex> lock(mu_);
    const double age=now()-neutral_sent_;
    return why_.empty() && engaged_ && stage_==0 && last_.zero() &&
           neutral_sent_>after && age>=.020 && age<=.035;
  }
  void finish(const std::string &why){
    std::lock_guard<std::mutex> lock(mu_);latch(why,now());
  }
  V command()const{std::lock_guard<std::mutex> l(mu_);return last_;}
  std::string reason()const{std::lock_guard<std::mutex> l(mu_);return why_;}
  double stopped()const{std::lock_guard<std::mutex> l(mu_);return stop_at_;}
  std::vector<Sent> snapshot()const{std::lock_guard<std::mutex> l(mu_);return records_;}
  static constexpr int tail_frames=3;
  // Preserve an independent exit even on a publisher exception. Never
  // retry a failed nonzero publication. Dispatch STOP even if zeros failed.
  bool tail_ok()const{return !engaged_ || (!publish_error_&&zero_ok_==tail_frames);}
  int tail_count()const{return zero_ok_;}
  double last_attempt_done()const{return last_attempt_done_;}
  void join(){if(task_.joinable())task_.join();}
  ~Guard(){finish("scope_exit");join();}
};
} // namespace p0
