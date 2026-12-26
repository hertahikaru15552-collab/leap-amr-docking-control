#pragma once
#include "core.hpp"
#include <rclcpp/rclcpp.hpp>
namespace p0 {
inline Config settings(rclcpp::Node& n){
  Config c;
  auto val=[&](const std::string& name,double d,double lo,double hi){
    double v=n.declare_parameter<double>(name,d);
    need(inside(v,lo,hi),"unsafe parameter "+name);return v;
  };
  c.front=val("target_front",.55,.36,.85); c.right=val("target_right",.55,.36,.85);
  c.trim=deg*val("laser_yaw_trim_deg",0.,-5.,5.);
  c.k=val("gain_xy",.75,.10,1.3);c.kw=val("gain_yaw",.95,.1,1.6);
  c.v=val("vmax",c.v,.006,hard_v);c.w=val("wmax",c.w,.02,hard_w);
  c.min_v=val("min_v",0.,0.,.08);c.min_w=val("min_w",0.,0.,.25);
  c.line_rms_max=val("line_rms_max",c.line_rms_max,.001,.030);
  c.line_inlier_ratio=val("line_inlier_ratio",c.line_inlier_ratio,.30,1.);
  c.max_clock_skew_s=val("max_clock_skew_s",2.,0.,60.);
  c.allow_blind_reverse_in_align=n.declare_parameter<bool>("allow_blind_reverse_in_align",true);
  c.allow_raw_imu_fallback=n.declare_parameter<bool>("allow_raw_imu_fallback",true);
  c.acc=val("accel",.08,.02,.16);c.aw=val("angular_accel",.24,.05,.5);
  c.tol=val("tolerance_m",.013,.003,.020);c.atol=deg*val("tolerance_deg",1.25,.25,2.);
  auto k=n.declare_parameter<int>("confirmations",6);need(k>=5&&k<=16,"confirmations");c.confirmations=k;
  c.progress=val("progress_timeout",c.progress,1.,4.);c.timeout=val("align_timeout",c.timeout,5.,25.);
  c.lift=val("lift_speed",c.lift,.003,hard_v);c.yaw=val("lift_yaw",c.yaw,.015,hard_w);
  c.pulse=val("pulse_s",c.pulse,.1,.50);c.plateau=val("plateau_s",1.2,.65,1.5);
  c.rest=val("rest_s",1.25,1.,2.5);c.check=val("check_s",5.,2.,25.);
  c.clearance=val("clearance_m",.27,.25,.40);c.ortho=deg*val("perpendicular_deg",4.,1.,6.);
  c.scan_t=val("scan_timeout",c.scan_t,.18,.65);c.change_t=val("changed_timeout",c.change_t,.25,.80);
  c.odom_t=val("odom_timeout",c.odom_t,.08,.55);c.imu_t=val("imu_timeout",c.imu_t,.1,.55);
  c.levels=n.declare_parameter<std::vector<double>>("levels",c.levels);
  c.yaw_levels=n.declare_parameter<std::vector<double>>("yaw_levels",c.yaw_levels);
  validate_steps(c.levels,hard_v,c.plateau,step_budget_m);
  validate_steps(c.yaw_levels,hard_w,c.plateau,step_budget_rad);
  return c;
}
} // namespace p0
