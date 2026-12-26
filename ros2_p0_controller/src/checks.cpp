#include "core.hpp"
#include <iostream>
using namespace p0;
void directions(){
  Config c;
  int count=0;
  for(double yaw:{-15.,-10.,0.,10.,15.})for(double x:{-.20,0.,.20})for(double y:{-.20,0.,.20}){
    Obs o;o.front={true,c.front+x,yaw*deg,.002,.5,40};o.right={true,c.right-y,yaw*deg,.002,.5,40};
    resolve(o,c,"corner");need(o.valid(),"geometry");
    const V v=dock(o.error,c);
    double s=std::sin(o.error.w),co=std::cos(o.error.w);
    need(inside(v.speed(),0,c.v+1e-9)&&inside(std::abs(v.w),0,c.w+1e-10),"cap");
    need(x==0?std::abs(co*v.x+s*v.y)<1e-7:(co*v.x+s*v.y)*x>0,"forward");
    need(y==0?std::abs(-s*v.x+co*v.y)<1e-7:(-s*v.x+co*v.y)*y>0,"lateral");
    need(yaw==0?v.w==0.:yaw*v.w>0,"yaw");
    ++count;
  }
  need(direction("left",1).y>0&&direction("ccw",1).w>0&&direction("forward",1).x>0,"positive");
  need(direction("right",1).y<0&&direction("cw",1).w<0&&direction("back",1).x<0,"negative");
  Obs f;f.front={true,.75,.1,.001,.3,30};resolve(f,c,"corner");need(!f.valid(),"unobservable");
  resolve(f,c,"front");need(f.valid()&&f.error.y==0&&f.error.x>0,"front only");
  f.right={true,.45,-.20,.002,.5,30};resolve(f,c,"corner");need(!f.valid(),"non orthogonal");
  resolve(f,c,"right");need(f.valid()&&f.error.y>0&&f.error.x==0,"right only");
  need(bound({NaN,0,0},.04,.1).zero(),"nan");need(bound({.1,0,0},.151,.1).zero(),"bad bound");
  need(dock({0,0,0},c).zero(),"settle");
  Obs blind;blind.rays=216;blind.sectors.fill(10);blind.hit.fill(true);
  for(int i=91;i<=233;i++)blind.hit[i]=false;
  need(!enough(blind,{-.000000001,0,0}),"first nonzero toward blind sector");
  need(!enough(blind,{-.000274,.000194,.001}),"regression tiny ramp");
  need(enough(blind,{.001,-.002,.005}),"visible forward-right");
  std::cout<<count<<" signed controller cases and boundary checks passed\n";
}
void speeds(){
  Config c;
  need(hard_v==.15&&hard_w==.45&&c.v==.08&&c.w==.25&&c.min_v==0&&c.min_w==0,"levels");
  need(c.pulse==.4&&c.lift==.06&&c.yaw==.2&&c.progress==3.5&&c.timeout==22.,"pulse");
  need(c.levels==std::vector<double>({.015,.03,.05,.075,.1,.125}),"levels_v");
  need(c.yaw_levels==std::vector<double>({.05,.10,.16,.22,.30,.38}),"levels_w");
  validate_steps(c.levels,hard_v,c.plateau,step_budget_m);
  validate_steps(c.yaw_levels,hard_w,c.plateau,step_budget_rad);
  bool caught=false;
  try{validate_steps({.12,.13,.14,.15},hard_v,1.5,step_budget_m);}catch(const std::runtime_error&){caught=true;}
  need(caught,"over budget");
  auto raw=dock({-.018,.024,-.04},c);
  c.min_v=.065;c.min_w=.18;
  auto raised=dock({-.018,.024,-.04},c);
  need(std::abs(raised.speed()-.065)<1e-9 && raised.w==-.18,"floors");
  need(std::abs(raw.x*raised.y-raw.y*raised.x)<1e-12&&raw.x*raised.x>0,"angle");
  need(dock({.005,.006,.01},c).zero(),"inside_tol");
  auto pure=dock({0,0,.03},c);
  need(pure.x==0 && pure.y==0 && pure.w==.18,"pure yaw");
  need(dock({0,.018,0},c).w==0,"pure translate");
  c.v=.03;c.w=.085;auto sat=dock({.015,0,.04},c);
  need(std::abs(sat.speed()-.03)<1e-10&&sat.w==.085,"floor capped");
  need(dock({0,.001,.05},c).speed()<.002,"small axis not boosted");
  need(dock({.025,0,.003},c).w<.01,"small angle not boosted");
}
void coverage(){
  Config c;Obs o;o.rays=216;o.sectors.fill(14);o.hit.fill(true);
  for(int i=91;i<=233;i++)o.hit[i]=false;
  V v{-.08,0,.10};
  need(!coverage_limit(o,v,c,false),"step must never use exception");
  need(coverage_limit(o,v,c,true)&&v.x==-.04&&v.w==.10,"rear cap");
  V d{-.04,.06,-.16};
  need(coverage_limit(o,d,c,true)&&std::abs(d.speed()-.04)<1e-9&&std::abs(d.y/d.x+1.5)<1e-10,"diagonal");
  V small{-.0001,.0002,0};
  need(coverage_limit(o,small,c,true)&&small.x==-.0001,"small reverse");
  V front{.08,0,0};o.hit[0]=false;need(!coverage_limit(o,front,c,true),"front hole");
  o.hit[0]=true;need(coverage_limit(o,front,c,true)&&front.x==.08,"normal visible");
  V ramped=ramp({-.067,-.020,0},{-.03,0,0},.02,c);
  need(coverage_limit(o,ramped,c,true)&&ramped.speed()<.040001,"ramp cap");
  o.nearest=.22;need(!coverage_limit(o,d,c,true),"near");
  o.nearest=.45;o.rays=135;need(!coverage_limit(o,d,c,true),"point count");
  o.rays=216;o.sectors[9]=0;need(!coverage_limit(o,d,c,true),"right sector");
  o.sectors[9]=20;c.allow_blind_reverse_in_align=false;
  need(!coverage_limit(o,d,c,true),"disabled");
}
void planes(){
  Config c;std::vector<P> pts;
  for(int i=0;i<18;i++)pts.push_back({.01*i,-.55});
  need(fit(pts,c).ok,"18 points");pts.pop_back();need(!fit(pts,c).ok,"17 points");
  pts.clear();for(int i=0;i<20;i++)pts.push_back({.0077*i,-.55});
  need(!fit(pts,c).ok,"short span");
  pts.clear();for(int i=0;i<30;i++)pts.push_back({.015*i,-.55+(i%2?.010:-.010)});
  // Endpoints on the centre line keep the same inlier set in both RMS checks.
  pts.front().y=pts.back().y=-.55;
  need(fit(pts,c).ok,"noisy straight line");
  c.line_rms_max=.008;need(!fit(pts,c).ok,"strict RMS");
  pts.clear();for(int i=0;i<20;i++)pts.push_back({.012*i,-.55});
  for(int i=0;i<16;i++)pts.push_back({.012*i,-1.0});
  c.line_rms_max=.015;need(fit(pts,c).ok,"50 percent");
  c.line_inlier_ratio=.67;need(!fit(pts,c).ok,"67 percent");
}
void gaps(){
  Loss s;
  need(s.frame(1.,false)&&s.count==1,"one bad");
  need(s.frame(1.1,true)&&s.count==0,"recover");
  need(s.frame(1.2,false)&&s.frame(1.3,false)&&!s.frame(1.4,false),"third bad");
  need(!s.frame(1.45,true),"latched");
  Loss z;
  need(z.frame(2.,false)&&!z.expired(2.449)&&z.expired(2.45)&&!z.frame(2.46,true),"loss duration");
}
void clocks(){
  Stream s;
  need(s.update(1.,1000000000,1.,2.)&&s.update(1.01,1000000000,1.01,2.),"duplicate");
  need(!s.update(1.02,999999999,1.,2.),"regression");
  need(!s.update(1.03,1000000000,3.1,2.),"skew");
  need(s.update(1.04,1000000000,301.,0.),"ignore skew");
  need(!s.update(1.,2000000000,301.,0.),"steady clock");
  need(!s.update(1.05,800000000,301.,0.),"still reject regression");
}
int main(int argc,char**argv){
  const std::string k=argc>1?argv[1]:"all";
  if(k=="all"||k=="directions")directions();
  if(k=="all"||k=="speeds")speeds();
  if(k=="all"||k=="coverage")coverage();
  if(k=="all"||k=="planes")planes();
  if(k=="all"||k=="loss")gaps();
  if(k=="all"||k=="clocks")clocks();
}
