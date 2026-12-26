// Desktop simulation only. Extension of the 05-A transverse/yaw feedback law.
// Input errors are measured by two independent laser planes, not by simulator coordinates.
#include <cmath>
#include <algorithm>
#include <cstdint>
namespace {
constexpr double rad=3.141592653589793/180.;
double limit(double x,double m){return std::clamp(x,-m,m);}
}
extern "C" int dock_step(double ex,double ey,double alpha,double vx,double vy,double wz,
                         double *out){
    if(!out)return -1;
    out[0]=out[1]=out[2]=0.;
    for(double value:{ex,ey,alpha,vx,vy,wz}) if(!std::isfinite(value))return -1;
    if(std::hypot(ex,ey)>.25 || std::abs(alpha)>16*rad) return -1;
    // Return zero for a settling sample. The supervisor requires repeated fresh confirmations.
    if(std::hypot(ex,ey)<=.007 && std::abs(alpha)<=.55*rad)
        return std::hypot(vx,vy)<.010 && std::abs(wz)<.012?2:1;
    const double c=std::cos(alpha),s=std::sin(alpha);
    const double forward=limit(1.15*ex,.065),left=limit(1.15*ey,.060);
    const double scale=std::max(1.,std::hypot(forward,left)/.080);
    out[0]=(c*forward-s*left)/scale;
    out[1]=(s*forward+c*left)/scale;
    out[2]=limit(1.5*alpha,.16);
    return 0;
}
