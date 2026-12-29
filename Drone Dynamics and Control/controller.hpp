// Pure numerical reference port of model.js controller; offline study only.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace offline_quad {
using State = std::array<double,12>;
struct Parameters {
    double m=2,L=.1524,Ixx=.0078125,Iyy=.0078125,Izz=.015625,k=.0002,b=.0000002,g=9.81;
    double Kx=.11,Ky=.11,Kv=.5,Kp=50,Kd=5,Kw=5,kpz=.5,kdz=1;
    double tilt=.4,gammaMax=49050,azDown=.3,azUp=.5,alphaRP=40,alphaYaw=.25;
    double xRef=100,yRef=100,zRef=20;
};
struct Result {
    std::array<double,4> gamma{},speed{};
    bool saturated=false,tiltLimited=false,azLimited=false;
};
inline double clip(double x,double lo,double hi) { return std::min(hi,std::max(lo,x)); }

// State order: x,y,z,vx,vy,vz,roll,pitch,yaw,p,q,r. SI units/radians.
// Returns modeled squared speed and speed only, not an actuator interface.
inline Result controller(const State& s,const Parameters& P=Parameters{}) {
    for(double v:s) if(!std::isfinite(v)) throw std::invalid_argument("Invalid state");
    for(double v:{P.m,P.L,P.Ixx,P.Iyy,P.Izz,P.k,P.b,P.g,P.gammaMax})
        if(!std::isfinite(v)||v<=0) throw std::invalid_argument("Physical parameters must be finite and positive");
    for(double v:{P.Kx,P.Ky,P.Kv,P.Kp,P.Kd,P.Kw,P.kpz,P.kdz,P.tilt,P.azDown,P.azUp,P.alphaRP,P.alphaYaw})
        if(!std::isfinite(v)||v<0) throw std::invalid_argument("Gains and limits must be finite and nonnegative");
    for(double v:{P.xRef,P.yRef,P.zRef}) if(!std::isfinite(v)) throw std::invalid_argument("Invalid reference");
    if(P.tilt>=1.2||P.azDown>=1) throw std::invalid_argument("Invalid limits");

    const auto& [x,y,z,vx,vy,vz,f,t,yaw,p,q,r]=s;
    const double cf=std::cos(f),sf=std::sin(f),ct=std::cos(t),st=std::sin(t);
    const double tilt=cf*ct;
    if(tilt<=.05) throw std::domain_error("Outside valid tilt envelope");
    if(std::abs(ct)<.05) throw std::domain_error("Euler chart near singularity");
    const double raw0=-P.Kv*(P.Ky*(P.yRef-y)-vy),raw1=P.Kv*(P.Kx*(P.xRef-x)-vx);
    const double ref0=clip(raw0,-P.tilt,P.tilt),ref1=clip(raw1,-P.tilt,P.tilt);
    const double d=(q*sf+r*cf)/ct;
    const double a=P.Kp*(ref0-f)-P.Kd*(p+st*d);
    const double c=P.Kp*(ref1-t)-P.Kd*(q*cf-r*sf);
    const double h=P.Kp*std::atan2(std::sin(-yaw),std::cos(-yaw))-P.Kd*d;
    const std::array<double,3> wr={a-st*h,cf*c+ct*sf*h,-sf*c+ct*cf*h};
    const std::array<double,3> gy={(P.Iyy-P.Izz)*q*r/P.Ixx,(P.Izz-P.Ixx)*p*r/P.Iyy,(P.Ixx-P.Iyy)*p*q/P.Izz};
    std::array<double,3> al{};
    for(unsigned i=0;i<3;++i) {
        const double lim=i==2?P.alphaYaw:P.alphaRP;
        al[i]=clip(P.Kw*(wr[i]-s[9+i])-gy[i],-lim,lim);
    }
    const double azRaw=P.kpz*(P.zRef-z)-P.kdz*vz,az=clip(azRaw,-P.azDown*P.g,P.azUp*P.g);
    const double common=P.m*(P.g+az)/(4*P.k*tilt);
    const double dx=P.Ixx*al[0]/(2*P.L*P.k),dy=P.Iyy*al[1]/(2*P.L*P.k),dz=P.Izz*al[2]/(4*P.b);
    const std::array<double,4> u={common+dx+dz,common+dy-dz,common-dx+dz,common-dy-dz};
    Result result{};
    result.tiltLimited=raw0<-P.tilt||raw0>P.tilt||raw1<-P.tilt||raw1>P.tilt;
    result.azLimited=azRaw<-P.azDown*P.g||azRaw>P.azUp*P.g;
    for(unsigned i=0;i<4;++i) {
        if(!std::isfinite(u[i])) throw std::domain_error("Nonfinite modeled output");
        result.gamma[i]=clip(u[i],0,P.gammaMax);
        result.speed[i]=std::sqrt(result.gamma[i]);
        result.saturated=result.saturated||u[i]<0||u[i]>P.gammaMax;
    }
    return result;
}
} // namespace offline_quad
