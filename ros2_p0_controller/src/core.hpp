#pragma once
// Coordinates: base_link x forward, y left, positive yaw CCW. All lengths in m.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <vector>
#include <stdexcept>
namespace p0 {
constexpr double pi=3.141592653589793, deg=pi/180., NaN=std::numeric_limits<double>::quiet_NaN();
constexpr double hard_v=.15, hard_w=.45, blind_cap=.04;
constexpr double travel_budget=.90, turn_budget=2.4;
constexpr double odom_speed_trip=.24, odom_yaw_trip=.72, imu_yaw_trip=.75;
constexpr double step_budget_m=.65, step_budget_rad=2.0;
inline double now(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
inline bool inside(double a,double lo,double hi){return std::isfinite(a)&&a>=lo&&a<=hi;}
inline void need(bool ok,const std::string &why){if(!ok)throw std::runtime_error(why);}
inline double wrap(double a){return std::atan2(std::sin(a),std::cos(a));}
struct V {
  double x=0,y=0,w=0;
  double speed()const{return std::hypot(x,y);}
  bool valid()const{return std::isfinite(speed())&&std::isfinite(w);}
  bool zero()const{return x==0&&y==0&&w==0;}
  bool still()const{return valid()&&speed()<=.006&&std::abs(w)<=.025;}
};
inline V bound(V v,double lim,double yaw){
  if(!v.valid()||!inside(lim,0,hard_v)||!inside(yaw,0,hard_w))return {};
  double s=lim/std::max(lim,v.speed());
  if(lim==0)s=0.;
  return {s*v.x,s*v.y,std::clamp(v.w,-yaw,yaw)};
}
inline V direction(const std::string &s,double u){
  if(s=="forward")return {u,0,0};
  if(s=="back")return {-u,0,0};
  if(s=="left")return {0,u,0};
  if(s=="right")return {0,-u,0};
  if(s=="ccw")return {0,0,u};
  if(s=="cw")return {0,0,-u};
  throw std::runtime_error("invalid_direction");
}
struct Config {
  double front=.55,right=.55,trim=0,k=.75,kw=.95,v=.08,w=.25,acc=.08,aw=.24;
  double tol=.013,atol=1.25*deg,progress=3.5,timeout=22.,lift=.06,yaw=.20,pulse=.40;
  double min_v=0.,min_w=0.,line_rms_max=.015,line_inlier_ratio=.50,max_clock_skew_s=2.;
  bool allow_blind_reverse_in_align=true,allow_raw_imu_fallback=true;
  double plateau=1.2,rest=1.25,check=5,clearance=.27,ortho=4*deg,scan_t=.55,change_t=.70,odom_t=.45,imu_t=.45;
  int confirmations=6;
  std::vector<double> levels{.015,.030,.050,.075,.100,.125},yaw_levels{.05,.10,.16,.22,.30,.38};
};
struct Stream {
  double at=0.;int64_t stamp=0;unsigned count=0;
  bool update(double t,int64_t s,double wall,double skew){
    // An equal header stamp is allowed, but reception deadlines remain independent.
    if(!std::isfinite(t)||(count && t<=at)||s<0||s<stamp||
       (skew!=0 && (!std::isfinite(wall)||s==0||std::abs(wall-double(s)*1e-9)>skew)))return false;
    at=t;stamp=s;++count;return true;
  }
};
struct Loss {
  unsigned count=0;
  double since=0;
  bool expired(double t)const{return count>=3 || (count && t>=since+.45);}
  bool frame(double t,bool good){
    if(expired(t))return false;
    if(good){count=0;since=0.;return true;}
    if(!count)since=t;
    ++count;return !expired(t);
  }
};
inline void validate_steps(const std::vector<double>& levels,double cap,double seconds,double budget){
  need(!levels.empty()&&levels.size()<=8,"level_count");
  double prev=0.,sum=0.;
  for(double u:levels){need(inside(u,.001,cap)&&u>prev,"step_limits");prev=u;sum+=seconds*u;}
  need(sum<=budget+1e-12,"total_step_budget");
}
struct Mount {double x=0,y=0,yaw=0;};
struct P {double x,y;};
struct Line {bool ok=false;double d=NaN,a=NaN,rms=NaN,span=0;int count=0;};
// Rotate front-facing sector by -90 degrees into the right-side convention.
// In both cases the normal equation is x*sin(a) - y*cos(a) = d.
// Deterministic robust line candidates followed by orthogonal TLS on inliers.
inline Line fit(const std::vector<P>& pts,const Config& cfg){
  Line bad;
  if(pts.size()<18)return bad;
  const auto required=std::max<size_t>(18,std::ceil(cfg.line_inlier_ratio*pts.size()-1e-12));
  // An inlier band narrower than the RMS threshold silently negates its adjustment.
  const double band=std::max(.014,1.75*cfg.line_rms_max);
  int best=0;double best_err=1e9,angle=0,dist=0;
  for(size_t i=0;i<pts.size();++i)for(size_t j=0;j<pts.size();++j){
    double dx=pts[j].x-pts[i].x,dy=pts[j].y-pts[i].y;
    if(dx<.14)continue;
    double a=std::atan2(dy,dx);if(std::abs(a)>23*deg)continue;
    double s=std::sin(a),c=std::cos(a),d=pts[i].x*s-pts[i].y*c;
    int n=0;double error=0;
    for(auto p:pts){double e=std::abs(p.x*s-p.y*c-d);if(e<band){n++;error+=e;}}
    if(n>best||(n==best&&error<best_err)){best=n;angle=a;dist=d;best_err=error;}
  }
  if(static_cast<size_t>(best)<required)return bad;
  Line z;
  for(int pass=0;pass<2;pass++){
    double x=0,y=0,lo=1e8,hi=-1e8;std::vector<P> q;
    for(auto p:pts)if(std::abs(p.x*std::sin(angle)-p.y*std::cos(angle)-dist)<band){
      q.push_back(p);x+=p.x;y+=p.y;lo=std::min(lo,p.x);hi=std::max(hi,p.x);
    }
    if(q.size()<required||hi-lo<.15)return bad;
    x/=q.size();y/=q.size();
    double xx=0,yy=0,xy=0;
    for(auto p:q){xx+=(p.x-x)*(p.x-x);yy+=(p.y-y)*(p.y-y);xy+=(p.x-x)*(p.y-y);}
    angle=.5*std::atan2(2*xy,xx-yy);
    dist=x*std::sin(angle)-y*std::cos(angle);
    double e2=0;
    for(auto p:q){double e=p.x*std::sin(angle)-p.y*std::cos(angle)-dist;e2+=e*e;}
    z={true,dist,angle,std::sqrt(e2/q.size()),hi-lo,static_cast<int>(q.size())};
  }
  z.ok=inside(z.d,.245,1.25)&&inside(z.a,-21*deg,21*deg)&&inside(z.rms,0,cfg.line_rms_max);
  return z;
}
struct Obs {
  Line front,right;
  double laser_yaw=0;
  double nearest=1e6;
  int rays=0;
  std::array<int,12> sectors{};
  std::array<bool,360> hit{};
  V error{};
  std::string why="no_reference";
  bool valid()const{return why=="ok";}
};
inline void resolve(Obs &o,const Config& c,const std::string& mode){
  auto &f=o.front;auto&r=o.right;
  if(mode=="corner"){
    if(!f.ok||!r.ok){o.why="need_two_planes";return;}
    if(std::abs(wrap(f.a-r.a))>c.ortho){o.why="not_square";return;}
    o.error={f.d-c.front,c.right-r.d,(f.a+r.a)/2};
  } else if(mode=="front"){
    if(!f.ok){o.why="no_front";return;}
    o.error={f.d-c.front,0.,f.a};
  } else if(mode=="right"){
    if(!r.ok){o.why="no_right";return;}
    o.error={0.,c.right-r.d,r.a};
  } else {o.why="bad_mode";return;}
  if(o.error.speed()>.30||std::abs(o.error.w)>18*deg){o.why="outside_capture";return;}
  o.why="ok";
}
inline Obs measure(const std::vector<float>& ranges,double start,double inc,double rmin,double rmax,
                   const Mount& m,const Config& c,const std::string& mode){
  Obs o;std::vector<P> f,r;
  if(ranges.size()!=360||!inside(start,-.01,.01)||!inside(inc,deg-1e-6,deg+1e-6)||
      !inside(rmin,0,.15)||!inside(rmax,1.,100.)){o.why="scan_layout";return o;}
  for(size_t i=0;i<ranges.size();i++){
    const double d=ranges[i];if(!inside(d,rmin,rmax)||d<=0)continue;
    double a=start+i*inc+m.yaw+c.trim;
    P p{m.x+d*std::cos(a),m.y+d*std::sin(a)};
    double l=std::hypot(p.x,p.y);
    o.nearest=std::min(l,o.nearest);o.rays++;
    int j=(int(std::floor((wrap(a)+pi/12)/(pi/6)))+12)%12;
    ++o.sectors[j];
    o.hit[(int(std::lround(a/deg))+720)%360]=true;
    if(std::abs(wrap(a))<=24.2*deg)f.push_back({p.y,-p.x});
    if(std::abs(wrap(a+pi/2))<=24.2*deg)r.push_back(p);
  }
  o.laser_yaw=m.yaw+c.trim;
  o.front=fit(f,c);o.right=fit(r,c);resolve(o,c,mode);return o;
}
inline bool basic_coverage(const Obs&o){
  return o.rays>=145 && o.sectors[0]>=10 && o.sectors[9]>=10;
}
inline bool enough(const Obs &o,const V& v) {
  // No obstacle-avoidance claim. Historical scans only cover 234..359 and 0..90.
  // In-place yaw requires a manually cleared swept footprint.
  if(!basic_coverage(o))return false;
  if(v.x!=0. || v.y!=0.){
    int j=int(std::lround(std::atan2(v.y,v.x)/deg));
    int rays=0;
    for(int i=-10;i<=10;++i)rays+=o.hit[(j+i+720)%360];
    if(!o.hit[(j+720)%360]||rays<10)return false;
  }
  return true;
}
// Apply to both the desired direction and the ramped vector. Do not infer free
// space from a missing ray in the normally visible sector.
inline bool coverage_limit(const Obs&o,V& v,const Config&cfg,bool aligning){
  if(!v.valid()||!basic_coverage(o)||o.nearest<cfg.clearance)return false;
  if(aligning&&cfg.allow_blind_reverse_in_align&&v.x<0.){
    const double a=wrap(std::atan2(v.y,v.x)-o.laser_yaw);
    const int j=(int(std::lround(a/deg))+360)%360;
    if(j>=91&&j<=233){
      v=bound(v,std::min(blind_cap,cfg.v),cfg.w);
      return true;
    }
  }
  return enough(o,v);
}
// 10/dock.cpp: station-frame correction, rotated back to base_link before limiting.
inline V dock(const V&e,const Config& c){
  if(!e.valid()||e.speed()>.30||std::abs(e.w)>18*deg)return {};
  if(e.speed()<=c.tol&&std::abs(e.w)<=c.atol)return {};
  const double a=e.w,co=std::cos(a),si=std::sin(a);
  double x=c.k*e.x,y=c.k*e.y;
  V want{co*x-si*y,si*x+co*y,c.kw*a};
  const double speed=want.speed();
  if(e.speed()>c.tol&&speed>0.&&speed<c.min_v){
    want.x=want.x/speed*c.min_v;want.y=want.y/speed*c.min_v;
  }
  if(std::abs(a)>c.atol&&want.w!=0.&&std::abs(want.w)<c.min_w)
    want.w=std::copysign(c.min_w,want.w);
  return bound(want,c.v,c.w);
}
inline V ramp(V cur,V want,double dt,const Config&c){
  auto delta=bound({want.x-cur.x,want.y-cur.y,want.w-cur.w},c.acc*dt,c.aw*dt);
  return bound({cur.x+delta.x,cur.y+delta.y,cur.w+delta.w},c.v,c.w);
}
}  // namespace p0
