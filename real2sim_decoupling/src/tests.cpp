#include "plant.hpp"
#include <iostream>
#include <random>
#include <limits>
using namespace sim19;
double dist(V a,V b){return std::hypot(a.x-b.x,a.y-b.y,a.w-b.w);}
int main(){
    Cal m;p0::Config c;std::mt19937 rng(2026);
    std::uniform_real_distribution<double> u(-1.,1.);
    assert(c.k==.75 && c.kw==.95 && c.tol==.013 && c.atol==1.25*p0::deg && c.v==.08&&c.acc==.08 && c.aw==.24 && c.w==.25);
    for(int i=0;i<10000;i++){
        V e{.18*u(rng),.18*u(rng),.3*u(rng)},v=p0::bound({u(rng),u(rng),u(rng)},.08,.25);
        V aim=p0::dock(e,c),ref=aim.zero()?V{}:p0::ramp(v,aim,dt,c);
        assert(dist(ref,control(e,v,.03,0,c))<1e-12);
        assert(dist(e,forward(inverse(e)))<1e-12);
    }
    for(int mask=0;mask<8;mask++){
        assert(control({},V{.01,.01,.01},.02,mask,c).zero());
        assert(control({.301,0,0},{},0,mask,c).zero());
        assert(control({.1,0,0},{},NAN,mask,c).zero());
    }
    for(double y:{-.085,-.03,-.02,.0,.01,.032,.071})assert(std::abs(ff(y)+ff(-y))<1e-14);
    assert(ff(.03)==.036 && ff(.015)==0 && ff(.060)==0);
    V e{0,.04,0},p{0,.03,0};
    assert(control(e,p,.1,D,c).w<0 && control(e,p,.1,F,c).w>0);
    assert(control({0,.016,0},{0,.012,0},0,L,c).y>.012);
    assert(dist(control(e,p,0,L,c),control(e,p,0,0,c))==0);
    Plant l(m),r(m),reverse(m),silent(m);
    for(int i=0;i<1500;i++){
        l.step(p,1);r.step({0,-.03,0},1);reverse.step(p,-1);silent.step(p,0);
        if(i<m.y.delay)assert(l.odom.speed()==0 && l.actual.w==0);
        assert(std::abs(l.actual.w+r.actual.w)<1e-12 && l.actual.w== -reverse.actual.w && silent.actual.w==0);
    }
    assert(l.actual.w<-.045 && l.actual.w>-.075);
    std::cout<<"PASS | 10000 baseline equivalence and wheel transform tests; limits, zero, sign, switch, delay tests\n";
}