#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <complex>

namespace lle2026_dfsm {
constexpr double h=0.001, pi=3.14159265358979323846;
constexpr int ramp=2500, count=20000;
using Four=std::array<double,4>;
using Coeff=std::array<double,9>;
constexpr Coeff hip{21.512,19.001,-3.136,-2.851,-1.094,-0.608,1.993,-0.468,-0.123};
constexpr Coeff knee{-23.336,1.033,24.393,17.376,-5.320,2.236,-5.523,2.016,-0.929};
constexpr int gain[5][5]={{4,4,3,2,1},{4,3,2,1,2},{3,2,0,2,3},{2,1,2,3,4},{1,2,3,4,4}};
constexpr int layer[5][5]={{0,0,0,1,1},{1,1,1,2,2},{2,3,4,3,2},{2,2,1,1,1},{1,1,0,0,0}};

inline double centroid(double u, double v, const int rules[5][5]){
  double x=std::clamp(2*u+2,0.,4.), y=std::clamp(2*v+2,0.,4.);
  int i=std::min(int(x),3), j=std::min(int(y),3);
  double heights[5]={};
  for(int m=i;m<=i+1;m++) for(int n=j;n<=j+1;n++){
    auto &z=heights[rules[m][n]];
    z=std::max(z,std::min(1.-std::abs(x-m),1.-std::abs(y-n)));
  }
  double mass=0.,moment=0.;
  for(int m=0;m<=100;m++){
    double p=m/100., f=0.;
    for(int n=0;n<5;n++) f=std::max(f,std::min(heights[n],1.-std::abs(4*p-n)));
    if(m==0||m==100) f*=.5;
    mass+=f; moment+=p*f;
  }
  return moment/mass;
}

// Analytic WBDS01 reference, with the derivatives of the start/end envelope.
inline Four reference(int joint, int tick){
  const auto &c=joint%2 ? knee : hip;
  double t=tick*h, duration=h*ramp;
  if(tick<=-ramp || tick>=count+ramp) return {};
  Four r{c[0],0.,0.,0.};
  for(int m=1;m<=4;m++){
    std::complex<double> jw(0.,2*pi*m/2.5);
    auto term=std::complex<double>(c[2*m-1],-c[2*m])*std::exp(jw*(t+(joint>=2?1.25:0.)));
    for(int k=0;k<4;k++){r[k]+=term.real(); term*=jw;}
  }
  if(tick>=0 && tick<count) return r;
  double x=tick<0 ? 1.+t/duration : 1.-(t-count*h)/duration;
  double rate=(tick<0 ? 1.:-1.)/duration;
  double w=x*x*x*x*(35.+x*(-84.+x*(70.-20.*x)));
  double d=140*std::pow(x*(1-x),3)*rate;
  double dd=420*x*x*(1-x)*(1-x)*(1-2*x)*rate*rate;
  double ddd=840*x*(1-x)*(1-5*x+5*x*x)*rate*rate*rate;
  return {w*r[0],w*r[1]+d*r[0],w*r[2]+2*d*r[1]+dd*r[0],
          w*r[3]+3*d*r[2]+3*dd*r[1]+ddd*r[0]};
}

struct Drive {
  double k_t, ratio, eta, time_constant, max_i, max_v, hip_scale, knee_scale, max_tau;
};
struct Row {
  Four ref;
  double q,v,a,e,s,k,phi,raw,volt,current,tau,observed;
};
struct Loop {
  bool initial=true;
  double previous_v=0.,fs=0.,fe=0.,current=0.;
  Row step(int joint,int tick,double position,double velocity,double reported,
           const Four &box,const Drive &d,bool dual) {
    const bool is_knee=joint%2;
    const Four r=reference(joint,tick);
    const double q=position*180/pi,v=velocity*180/pi;
    const double a=initial?0.:(v-previous_v)/h;
    previous_v=v;
    const double e=r[0]-q, de=r[1]-v, dde=r[2]-a;
    const double s=dde+50.*de+625.*e;
    if(initial){fs=s;fe=e;initial=false;}
    double ds=50.*(s-fs),df=50.*(e-fe);
    fs+=h*ds;fe+=h*df;
    const double k=dual?box[0]+(box[1]-box[0])*centroid(.0512*s,.0000256*ds,gain):8.;
    const double phi=dual?box[2]+(box[3]-box[2])*centroid(50.*e,.05*df,layer):200.;
    const double alpha2=is_knee?32.5:118.5,alpha1=is_knee?283.:803.5,
                 alpha0=is_knee?866.5:2330.5,beta=is_knee?12995.5:13229.5;
    const double H=r[3]+alpha2*a+alpha1*v+alpha0*q+50.*dde+625.*de;
    const double raw=H/beta+k*std::clamp(s/phi,-1.,1.);
    const double volt=std::clamp(raw,-d.max_v,d.max_v);
    const double setpoint=std::clamp((is_knee?d.knee_scale:d.hip_scale)*volt,-d.max_i,d.max_i);
    current+=(1.-std::exp(-h/d.time_constant))*(setpoint-current);
    const double tau=std::clamp(d.eta*d.ratio*d.k_t*current,-d.max_tau,d.max_tau);
    return {r,q,v,a,e,s,k,phi,raw,volt,current,tau,reported};
  }
};
} // namespace
