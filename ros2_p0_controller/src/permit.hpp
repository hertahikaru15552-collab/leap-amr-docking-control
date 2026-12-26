#pragma once
#include <rclcpp/rclcpp.hpp>
#include <leap_interfaces/srv/motion_permit.hpp>
#include <functional>
#include <future>

namespace p0 {
// SingleThreadedExecutor owns the state machine. Never wait on a service in Guard.
class Permit {
  using S=leap_interfaces::srv::MotionPermit;
  using Client=rclcpp::Client<S>;
  static constexpr uint32_t READY=1, ENABLED=2, MANUAL=8; // 07B Reason
  static constexpr uint8_t STATUS=0, STOP=1, REQUEST=2;
  enum Phase { idle, reset, wait_lock, neutral, offer, requested, confirming, running, failed };
  Phase phase=idle;
  rclcpp::Node& node;
  Client::SharedPtr client;
  std::function<void(const std::string&)> event;
  Client::SharedFuture pending;
  uint8_t operation=0;
  uint32_t ticket=0;
  double begin=0, sent=0, due=0, next_check=0;
  bool retrying=false;
  int state_at_stop_=-1;
  double silent_ms_=-1;
  unsigned status_timeouts_=0,status_retries_=0;
  void timeout(){if(operation==STATUS)++status_timeouts_;record("timeout");}
  double last_rpc=0, neutral_start=0;
  static const char* label(uint8_t op){return op==STOP?"stop":op==REQUEST?"request":"status";}
  void record(const char* kind,int state=-1) {
    event(std::string("rpc_")+label(operation)+"_"+kind+
      (state<0?"":"_state_"+std::to_string(state))+"_ms_"+std::to_string((now()-sent)*1000.));
  }
  int64_t pending_id=0;
#ifdef P0_HISTORY
  static constexpr const char* name="/p0_history/motion_permit";
#else
  static constexpr const char* name="/motion_permit";
#endif
  static constexpr double response_limit=.500;
  void discard(){
    if(pending.valid()){
      client->remove_pending_request(pending_id);
      pending=Client::SharedFuture();
    }
  }
  bool unique_server(){
    if(!client->service_is_ready())return false;
    int count=0;
    for(const auto& p:node.get_node_graph_interface()->get_node_names_and_namespaces()){
      const auto services=node.get_service_names_and_types_by_node(p.first,p.second);
      auto it=services.find(name);
      if(it==services.end())continue;
      if(p.first!="leap_ros_max"||p.second!="/"||
         it->second!=std::vector<std::string>{"leap_interfaces/srv/MotionPermit"})return false;
      ++count;
    }
    return count==1;
  }
  void send(uint8_t op,uint32_t id=0){
    discard();
    auto q=std::make_shared<S::Request>();
    q->operation=operation=op;q->ticket=id;
    sent=now();
    auto req=client->async_send_request(q);
    pending_id=req.request_id;
    pending=req.share();last_rpc=sent;
    event(std::string("rpc_")+label(operation)+"_sent");
  }
  const char* fail(const char* reason){phase=failed;return reason;}
public:
  Permit(rclcpp::Node& n,bool active,std::function<void(const std::string&)> cb):
    node(n),event(std::move(cb)){if(active)client=node.create_client<S>(name);}
  bool attempted()const{return begin>0;}
  bool ready()const{return phase==running;}
  bool needs_neutral()const{return phase==neutral;}
  int state_at_stop()const{return state_at_stop_;}
  double silent_ms()const{return silent_ms_;}
  unsigned timeouts()const{return status_timeouts_;}
  unsigned retries()const{return status_retries_;}
  // Fail closed. No retries of REQUEST and no transition back into an active session.
  const char* poll(const Guard& guard){
    if(!client||phase==failed)return fail("permit_blocked");
    const double t=now();
    if(t>=next_check){
      if(!unique_server())return fail("permit_service_missing");
      next_check=t+.100;
    }
    // Keep local graph supervision, including service ownership. This
    // branch never transmits an RPC (also applies to inter-stage rests).
    if(phase==running)return nullptr;
    if(phase==idle){
      begin=t;phase=reset;event("permit_reset");send(STOP);return nullptr;
    }
    if(phase!=running && t-begin>3.8)return fail("permit_handshake_timeout");
    if(phase==offer){
      // A new stage-0 heartbeat separates the READY reply from the one grant attempt.
      if(!guard.neutral_slot(due))return nullptr;
      if(!unique_server())return fail("permit_service_missing");
      if(!guard.neutral_slot(due))return nullptr;
      phase=requested;send(REQUEST,ticket);event("permit_request");
      return nullptr;
    }
    if(pending.valid()){
      if(t-sent>=response_limit){
        timeout();
        // Never replay a STOP or a grant request as a status retry.
        if(operation!=STATUS||retrying)return fail("permit_reply_timeout");
        if(!unique_server())return fail("permit_service_missing");
        retrying=true;++status_retries_;
        event("permit_status_retry");
        discard();due=now();
        if(phase!=neutral && phase!=confirming)send(STATUS);
        return nullptr;
      }
      if(pending.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return nullptr;
      const auto r=pending.get();pending=Client::SharedFuture();
      if(!r)return fail("permit_empty");
      record(r->queued?"queued":"reply",r->state);
      if(operation==STATUS && r->queued)return fail("permit_unexpected_queue");
      if(retrying){event("permit_status_retry_replied");retrying=false;}
      if(operation==STOP){
        if(!r->queued)return fail("permit_stop_rejected");
        phase=wait_lock;
      }else if(operation==REQUEST){
        if(!r->queued)return fail("permit_denied");
        phase=confirming;event("permit_queued");
      }else if(phase==wait_lock){
        if(r->state==MANUAL&&r->ticket==0){phase=neutral;neutral_start=now();event("permit_locked");}
        else if(r->ticket || r->state==ENABLED || r->state==READY)return fail("permit_lock_inconsistent");
      }else if(phase==neutral){
        if(r->state==READY&&r->ticket){
          ticket=r->ticket;phase=offer;due=now();event("permit_ready_seen");
          return nullptr;
        }
        if(r->state!=MANUAL)return fail("permit_neutral_fault");
      }else if(phase==confirming){
        if(r->state==ENABLED&&!r->ticket){
          // pending was consumed above. No outstanding call crosses this point.
          phase=running;event("permit_enabled");return nullptr;
        }else if(r->state!=READY||r->ticket!=ticket)return fail("permit_unconfirmed");
      }
      due=t+.020;
    }
    if(!pending.valid()&&t>=due){
      // No polling while the board is accumulating its mandatory 300 ms of neutral.
      if(phase==neutral && t-neutral_start<.320)return nullptr;
      if((phase==neutral||phase==confirming) && !guard.neutral_slot(last_rpc))return nullptr;
      send(STATUS);
    }
    return nullptr;
  }
  // Called once after the publisher has terminated. The final quiet
  // interval starts at completion of the last publish, NOT at exit request.
  bool verify_stop(rclcpp::Executor& exec,double last_tx){
    if(!client||!attempted())return true;
    phase=failed;
    discard();
    if(!unique_server())return false;
    if(last_tx>0.){
      const double until=last_tx+.070;
      while(now()<until)std::this_thread::sleep_for(std::chrono::duration<double>(until-now()));
    }
    send(STOP);
    if(last_tx>0.)silent_ms_=(sent-last_tx)*1000.;
    event("permit_stop_sent");
    const double end=now()+2.;
    bool tried=false;
    while(now()<end){
      exec.spin_some(std::chrono::milliseconds(3));
      if(now()-sent>=response_limit){
        timeout();
        if(operation!=STATUS||tried||!unique_server())return false;
        ++status_retries_;event("permit_final_status_retry");tried=true;send(STATUS);continue;
      }
      if(pending.wait_for(std::chrono::milliseconds(0))==std::future_status::ready){
        auto r=pending.get();
        if(!r||(operation==STOP&&!r->queued))return false;
        // On 07B this is the state read in the STOP callback. Manual
        // still needs its own later STATUS reply, with ticket zero.
        if(operation==STOP)state_at_stop_=static_cast<int>(r->state);
        record(r->queued?"queued":"reply",r->state);
        if(operation==STATUS&&r->queued)return false;
        if(operation==STATUS&&r->state==MANUAL&&!r->ticket){
          event("permit_stop_confirmed");return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(12));send(STATUS);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(3));
    }
    return false;
  }
};
} // namespace p0
