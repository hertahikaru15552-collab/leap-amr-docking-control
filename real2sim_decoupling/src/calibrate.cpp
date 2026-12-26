#include "plant.hpp"
#include <iomanip>
#include <iostream>
using namespace sim19;
// Held-out mixed commands: feed recorded velocities only, never feed later errors.
void validation(const Cal& m){
    std::ifstream file("data/a01.txt");V e,u{},next{};
    double end,t;
    file>>e.x>>e.y>>e.w>>end;
    assert(file && end>5);
    auto advance=[&](){if(!(file>>t>>next.x>>next.y>>next.w))t=1e8;};
    advance();
    std::ofstream a("data/a01_open_loop.csv");a<<"t_s,ex_mm,ey_mm,yaw_deg,r_mm\n"<<std::setprecision(11);
    Plant p(m);
    for(int k=0;k<=std::lround(end/h);k++){
        a<<k*h<<','<<1000*e.x<<','<<1000*e.y<<','<<e.w/p0::deg<<','<<1000*e.speed()<<'\n';
        while(k*h>=t){u=next;advance();}
        p.step(u,1);
        auto [x,y,w]=p.actual;
        double angle=e.w-.5*h*w;
        e.x-=h*(x*std::cos(angle)+y*std::sin(angle));
        e.y-=h*(-x*std::sin(angle)+y*std::cos(angle));e.w-=h*w;
    }
    assert(a);
}
int main(){
    Cal m;
    std::ifstream input("data/steps.txt");
    std::ofstream out("data/replay.csv"),trace("data/replay_trace.csv");
    out<<"row,duration_ms,onset_ms,wheel_area,ground_area,ground_deg,firstfit_deg,odom_deg,plateau\n"<<std::setprecision(12);
    trace<<"row,t_s,command,odom,yaw_deg\n"<<std::setprecision(9);
    int id,axis,count=0;double u,duration,threshold;
    while(input>>id>>axis>>u>>duration>>threshold){
        Plant p(m),valid(m);
        V pulse{axis==0?u:0,axis==1?u:0,axis==2?u:0};
        int n=std::lround(duration/h),above=0,onset=-1;
        double a=0,b=0,yaw=0,yaw1=0,odYaw=0;std::vector<double> late;
        for(int k=1;k<=n+500;k++){
            V cmd=k<=n?pulse:V{};
            p.step(cmd,1);valid.step(cmd,1,true);
            double v=axis==0?p.odom.x:axis==1?p.odom.y:p.odom.w;
            above=v>=threshold?above+1:0;
            if(above==3 && onset<0)onset=k-2;
            if(k>=n*.70 && k<=n)late.push_back(v);
            a+=v*h;b+=(axis==0?p.actual.x:axis==1?p.actual.y:p.actual.w)*h;
            yaw+=p.actual.w*h/p0::deg;yaw1+=valid.actual.w*h/p0::deg;odYaw+=p.odom.w*h/p0::deg;
            if(k%5==0)trace<<id<<','<<k*h<<','<<(k<=n?u:0)<<','<<v<<','<<yaw<<'\n';
        }
        assert(onset>0&&onset<n&&id==count);
        std::sort(late.begin(),late.end());
        out<<id<<','<<n<<','<<onset<<','<<a<<','<<b<<','<<yaw<<','<<yaw1<<','<<odYaw<<','<<late[late.size()/2]<<'\n';
        ++count;
    }
    assert(count==24 && trace && out);
    validation(m);
    std::cout<<"PASS | 18 primary + 6 repeated pulse replays, 1 ms integration\n";
}