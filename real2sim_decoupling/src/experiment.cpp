#include "plant.hpp"
#include <iostream>
#include <iomanip>
#include <random>
#include <map>
using namespace sim19;
using std::string;
bool filtered=true;
struct Scenario {string group,id;int seed;V start;};
struct Snap {int k; V e,u;double imu,yawRate,disturb;};
struct Result {
    std::vector<Snap> frames;
    string reason="timeout";
    V lastObs{};bool quiet=false;
    double tv=0,tvxy=0,peak=0,iae=0,rebound=0;
    double yaw(int k)const{return frames[std::min(k,int(frames.size())-1)].e.w;}
};
Result trial(const Cal& m,const Scenario& s,double factor,int mask){
    Plant car(m);p0::Config c;
    V e=s.start,obs{},cmd{};Result r;
    int stationary=0,votes=0,confirm=-1,progress=0;
    double lp=0,best=1e6,minAngle=std::abs(e.w);
    std::mt19937 rng(s.seed);std::normal_distribution<double> gaussian;
    // Random draws depend on time only, never on a controller branch.
    for(int k=0;k<=1100;k++){
        double gyro=car.actual.w+.004*gaussian(rng);
        lp+=.2*(gyro-lp); // 20 ms / (80 ms + 20 ms)
        if(!car.odom.still())stationary=k;
        if(k%5==0){ // 10 Hz virtual measurements, held between scans
            obs={e.x+.0005*gaussian(rng),e.y+.0005*gaussian(rng),e.w+.12*p0::deg*gaussian(rng)};
            if(obs.speed()>.30||std::abs(obs.w)>18*p0::deg)r.reason="capture";
            bool still=car.odom.still() && k-stationary>=16 && std::abs(gyro)<.04;
            r.lastObs=obs;r.quiet=still;
            bool near=obs.speed()<=c.tol&&std::abs(obs.w)<=c.atol;
            if(near && still){
                if(++votes>=c.confirmations && confirm<0)confirm=k;
                if(confirm>=0 && k-confirm>=30)r.reason="converged";
            }else{
                if(confirm>=0)r.reason="settle_lost";
                votes=0;
            }
            double cost=std::hypot(obs.speed(),.25*obs.w);
            if(cost<best-.0025){best=cost;progress=k;}
        }
        if(k-progress>=175 && confirm<0 && r.reason=="timeout")r.reason="no_progress";
        bool done=(r.reason!="timeout"||k==1100);
        V next=done||confirm>=0?V{}:control(obs,cmd,filtered?lp:gyro,mask,c);
        assert(next.valid() && next.speed()<=c.v+1e-9 && std::abs(next.w)<=c.w+1e-9);
        if(!next.zero()){
            assert(std::hypot(next.x-cmd.x,next.y-cmd.y)<=dt*c.acc+1e-9);
            assert(std::abs(next.w-cmd.w)<=dt*c.aw+1e-9);
        }
        r.tv+=std::abs(next.w-cmd.w);r.tvxy+=std::hypot(next.x-cmd.x,next.y-cmd.y);
        cmd=next;
        r.frames.push_back({k,e,cmd,gyro,car.actual.w,car.coupling});
        r.peak=std::max(r.peak,std::abs(e.w));
        minAngle=std::min(minAngle,std::abs(e.w));
        r.rebound=std::max(r.rebound,std::abs(e.w)-minAngle);
        if(done)break;
        for(int j=0;j<20;j++){
            car.step(cmd,factor);
            auto [x,y,w]=car.actual;
            const double a=e.w-.5*h*w,co=std::cos(a),si=std::sin(a);
            // actual to station is R(-alpha); e is desired minus actual.
            e.x-=h*(co*x+si*y);e.y-=h*(-si*x+co*y);e.w-=h*w;
            r.iae+=h*std::abs(e.w);
        }
    }
    return r;
}
int main(int argc,char**argv){
    if(argc==2 && string(argv[1])=="raw")filtered=false;
    Cal m;std::ifstream input("data/initial.txt");
    std::ofstream out(filtered?"data/trials.csv":"audit/raw_imu_trials.csv"),tr(filtered?"data/trace.csv":"audit/raw_imu_trace.csv");
    out<<std::setprecision(10)<<"group,case,seed,factor,mask,reason,pass,position_mm,yaw_deg,elapsed_s,peak_coupling_deg,rebound_deg,max_yaw_deg,iae_deg_s,tv_w,tv_xy,geometry,obs_mm,obs_deg,quiet\n";
    tr<<std::setprecision(8)<<"group,case,mask,t_s,ex_mm,ey_mm,alpha_deg,vx,vy,wz,imu,actual_wz,disturbance,ref_deg\n";
    Scenario s;int n=0;
    while(input>>s.group>>s.id>>s.seed>>s.start.x>>s.start.y>>s.start.w){
        std::map<int,Result> clean;
        for(int i:{0,D,L,D|L})clean[i]=trial(m,s,0,i);
        for(auto [group,factor]:std::vector<std::pair<string,double>>{{s.group,1.},{"C05",.5},{"C15",1.5},{"Cneg",-1.},{"C0",0.}}){
            if(s.group=="A" && group!="A")continue;
            for(int mask=0;mask<8;mask++){
                Result r=trial(m,s,factor,mask);
                const Result& ref=clean.at(mask&~F);
                double peakDiff=0;
                for(int k=0;k<int(std::max(ref.frames.size(),r.frames.size()));k++)
                    peakDiff=std::max(peakDiff,std::abs(r.yaw(k)-ref.yaw(k)));
                auto last=r.frames.back();
                double pos=last.e.speed()*1000,yaw=std::abs(last.e.w)/p0::deg;
                bool pass=r.reason=="converged"&&pos<=20&&yaw<=2;
                out<<group<<','<<s.id<<','<<s.seed<<','<<factor<<','<<mask<<','<<r.reason<<','<<pass<<','
                   <<pos<<','<<yaw<<','<<last.k*dt<<','<<peakDiff/p0::deg<<','<<r.rebound/p0::deg<<','
                   <<r.peak/p0::deg<<','<<r.iae/p0::deg<<','<<r.tv<<','<<r.tvxy<<','<<(pos<=20&&yaw<=2)<<','<<1000*r.lastObs.speed()<<','<<std::abs(r.lastObs.w)/p0::deg<<','<<r.quiet<<'\n';
                if(mask==0||mask==7)for(const auto& z:r.frames){
                    tr<<group<<','<<s.id<<','<<mask<<','<<z.k*dt<<','<<z.e.x*1000<<','<<z.e.y*1000<<','
                      <<z.e.w/p0::deg<<','<<z.u.x<<','<<z.u.y<<','<<z.u.w<<','<<z.imu<<','<<z.yawRate<<','
                      <<z.disturb<<','<<ref.yaw(z.k)/p0::deg<<'\n';
                }
                n++;
            }
        }
    }
    assert(n==1440 && out && tr);
    std::cout<<"PASS | "<<n<<" scored runs plus 240 matching references; limits respected\n";
}