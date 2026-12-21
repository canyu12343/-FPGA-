// Per-scan-line detector integration under an opaque parcel.
// Fits the foreground level and slope anew for every offset. No object
// dimensions, stored camera pixels or right-eye correspondence search.
#include <cmath>
#include <algorithm>
#include <array>
#include <cstddef>

namespace {
constexpr int k=13;
constexpr double invsqrt2=0.7071067811865475244;
constexpr double normal=0.39894228040143267794;
struct Fit { double cost,level,slope,contrast; };

Fit evaluate(const double *q,double at,double sigma,double noise,double texture) {
    double p=0.,b=0.,c=0.,d=0.,e=0.,r=0.,ld=0.,base=0.,mass=0.;
    // The line texture is profiled locally. Its variance is largest when
    // the complete detector footprint lies on the unknown face.
    c=1./(noise*noise+texture*texture*.25);
    for(int i=0;i<k;++i,q+=4) {
        const double t=q[0]-at,z=t/sigma;
        const double a=.5*std::erfc(-z*invsqrt2);
        const double phi=normal*std::exp(-.5*z*z);
        const double l=t*a+sigma*phi;
        const double obs=q[1]-(1.-a)*q[2]+q[3]*sigma*phi;
        const double var=noise*noise+(a*texture)*(a*texture);
        const double w=1./var;
        p+=w*a*a; b+=w*a*l; c+=w*l*l;
        d+=w*a*obs; e+=w*l*obs; r+=w*obs*obs;
        ld+=std::log(var);
        base+=phi*q[2]; mass+=phi;
    }
    const double det=p*c-b*b;
    if(!(det>1.e-18) || mass<1.e-6)return {1.e60,0.,0.,0.};
    const double u=(c*d-b*e)/det,v=(p*e-b*d)/det;
    return {ld+std::max(0.,r-d*u-e*v),u,v,u-base/mass};
}

void estimate(const double *q,double *out,const double *cfg) {
    constexpr int side=7;
    constexpr double step=.5;
    std::array<Fit,2*side+1> f;
    int best=0;
    for(int j=0;j<=2*side;++j) {
        f[j]=evaluate(q,(j-side)*step,cfg[0],cfg[1],cfg[2]);
        if(f[j].cost<f[best].cost)best=j;
    }
    std::fill(out,out+5,0.);
    if(best==0 || best==2*side)return;
    double x=step*(best-side),h=step,curve=0.;
    const double a=f[best-1].cost,b=f[best].cost,c=f[best+1].cost;
    curve=a+c-2.*b;
    if(!(curve>1.e-8))return;
    x+=.5*h*(a-c)/curve;
    h=.1;
    const double l=evaluate(q,x-h,cfg[0],cfg[1],cfg[2]).cost;
    const double r=evaluate(q,x+h,cfg[0],cfg[1],cfg[2]).cost;
    const auto mid=evaluate(q,x,cfg[0],cfg[1],cfg[2]);
    curve=l+r-2.*mid.cost;
    if(!(curve>1.e-8) || mid.level<0. || mid.level>255.)return;
    out[0]=x+std::clamp(.5*h*(l-r)/curve,-.2,.2);
    out[1]=std::sqrt(2.*h*h/curve);
    out[2]=mid.contrast;
    out[3]=mid.level;
    out[4]=mid.slope;
}
}

extern "C" __declspec(dllexport) int profile_v11(
    const double *q,size_t nq,const double *cfg,size_t nc,double *out,size_t no) noexcept {
    if(!q||!cfg||!out||nc!=3||nq%(4*k)||!nq||nq>4*k*4096||no!=5*(nq/(4*k)))return 1;
    if(!(cfg[0]>.38 && cfg[0]<1.95 && cfg[1]>=1. && cfg[1]<=48. &&
         cfg[2]>=0. && cfg[2]<=255.))return 2;
    for(size_t i=0;i<nq;++i)if(!std::isfinite(q[i]))return 3;
    for(size_t i=0;i<nq/(4*k);++i)estimate(q+i*4*k,out+i*5,cfg);
    return 0;
}
