#pragma once
#include "control.hpp"
#include <fstream>
#include <cassert>
namespace sim19 {
struct Path {
    double knee,low,high; int delay; double tau;
    double map(double v) const {
        double u=std::abs(v);
        return std::copysign(low*std::min(u,knee)+high*std::max(0.,u-knee),v);
    }
};
struct Cal {
    Path x{},y{};
    double gain,cap,loss0,slope; int delay; double tau;
    double bias,peak,firstBias,firstPeak;
    Cal(){
        std::ifstream in("data/model.txt");
        for(auto p:{&x,&y})in>>p->knee>>p->low>>p->high>>p->delay>>p->tau;
        in>>gain>>cap>>loss0>>slope>>delay>>tau>>bias>>peak>>firstBias>>firstPeak;
        assert(in && peak>0 && cap>0);
        for(auto d:{x.delay,y.delay,delay})assert(d>0&&d<128);
    }
};
// Geometry and wheel ordering FL, FR, BL, BR follow 09/world.py.
using Wheels=std::array<double,4>;
constexpr double K=(.175+.170)/2,R=.040,h=.001;
inline Wheels inverse(V v){
    auto [x,y,w]=v;double k=K*w;
    return {(x-y-k)/R,(x+y+k)/R,(x+y-k)/R,(x-y+k)/R};
}
inline V forward(Wheels q){
    auto [a,b,c,d]=q;
    return {(a+b+c+d)*R/4,(-a+b+c-d)*R/4,(-a+b-c+d)*R/(4*K)};
}
inline void lag(double& out,double target,double tau){
    out+=(target-out)*(-std::expm1(-h/tau));
}
struct Plant{
    const Cal& m;
    V queue[128]{},pole{},odom{},actual{};
    int ptr=0;
    double coupling=0,groundTurn=0;
    Wheels wheel{};
    explicit Plant(const Cal& model):m(model){}
    void step(V cmd,double factor,bool trainOnly=false){
        queue[ptr]=cmd;
        double x=queue[(ptr+128-m.x.delay)%128].x;
        double y=queue[(ptr+128-m.y.delay)%128].y;
        double w=queue[(ptr+128-m.delay)%128].w;
        ptr=(ptr+1)%128;
        const double wx=m.x.map(x),wy=m.y.map(y),ww=std::clamp(w*m.gain,-m.cap,m.cap);
        // Shorter rise at low command. Hold last time constant on the falling edge.
        if(x!=0)tx=m.x.tau*std::clamp(std::abs(x)/.030,.5,1.);
        if(y!=0)ty=m.y.tau*std::clamp(std::abs(y)/.030,.5,1.);
        if(w!=0)tw=m.tau*std::clamp(std::abs(w)/.10,.5,1.);
        lag(pole.x,wx,tx);lag(pole.y,wy,ty);lag(pole.w,ww,tw);
        wheel=inverse(pole);
        double top=23.;for(double z:wheel)top=std::max(top,std::abs(z));
        for(double &z:wheel)z*=23./top;
        odom=forward(wheel);
        const double u=std::abs(y),a=trainOnly?m.firstBias:m.bias,b=trainOnly?m.firstPeak:m.peak;
        const double curve=a*std::min(1.,u/.015)+b*hat(u,.015,.030,.075);
        lag(coupling,-factor*std::copysign(curve,y),ty);
        const double loss=std::clamp(m.loss0+m.slope*std::max(0.,std::abs(w)-.22),0.,.5);
        lag(groundTurn,ww*(1-loss),tw);
        actual={odom.x,odom.y,groundTurn*23./top+coupling};
    }
private:
    double tx=.05,ty=.05,tw=.05;
};
}