#pragma once
// PC numerical experiment only. No vehicle interface. core.hpp is included read-only from 17d.
#include "core.hpp"
namespace sim19 {
using p0::V;
constexpr double dt=.020;
constexpr int D=1,F=2,L=4;
inline double hat(double v,double a,double b,double c){
    return std::max(0.,std::min((v-a)/(b-a),(c-v)/(c-b)));
}
inline double ff(double vy){
    return std::copysign(.036*hat(std::abs(vy),.015,.030,.060),vy);
}
// e = goal minus actual in station axes. imu = bias-corrected, in rad/s.
// mask 0 is the original 17d law, including immediate zero inside the stop window.
inline V control(V e,V prev,double imu,int mask,const p0::Config& c){
    V goal=p0::dock(e,c);
    if(goal.zero()||!std::isfinite(imu))return {};
    const double speed=goal.speed();
    if((mask&L) && speed>0){
        const double gain=1+.003*hat(speed,.006,.012,.024)/speed;
        goal.x*=gain;goal.y*=gain;
    }
    auto next=p0::ramp(prev,goal,dt,c);
    if(mask&D) goal.w-=.16*imu;
    if(mask&F) goal.w+=ff(next.y);
    return p0::ramp(prev,p0::bound(goal,c.v,c.w),dt,c);
}
}