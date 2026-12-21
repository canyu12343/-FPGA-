// Optical integration at a calibrated workbench. The input is a local
// strip from one eye. The table uses normalized coordinate z=(x-x0)/sigma.
// The weights, foreground fit, likelihood, thresholds and search interval
// are the same as optical_profile.cpp.
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <algorithm>
#include <vector>
#include <array>

namespace {
constexpr int cells=256;
constexpr int cap=10;
constexpr int k=13;
constexpr size_t rows=2*cap*cells+1;

struct Kernel { double a,phi,w,ld; };

inline Kernel read(const double *q,double z) {
    double at=std::clamp(z+cap,0.,2.*cap)*cells;
    int j=std::min(int(rows)-2,int(at));
    double u=at-j,v=1.-u,lo=(1.+2.*u)*v*v,hi=(1.+2.*v)*u*u;
    double da=u*v*v,db=-v*u*u;
    q+=8*j;
    auto sample=[&](int i) {
        return lo*q[i]+hi*q[i+8]+da*q[i+4]+db*q[i+12];
    };
    return {sample(0),sample(1),sample(2),sample(3)};
}

struct Fit { double cost,level,slope,contrast; };
inline Fit evaluate(const double *q,double at,const double *cfg,const double *tab) {
    const double sigma=cfg[0],inv=1./sigma;
    double p=0.,b=0.,c=cfg[1],d=0.,e=0.,r=0.,ld=0.,base=0.,mass=0.;
    for(int i=0;i<k;++i,q+=4) {
        const double t=q[0]-at;
        const auto y=read(tab,t*inv);
        const double a=y.a,phi=y.phi,w=y.w;
        const double l=t*a+sigma*phi;
        const double obs=q[1]-(1.-a)*q[2]+q[3]*sigma*phi;
        p+=w*a*a; b+=w*a*l; c+=w*l*l;
        d+=w*a*obs; e+=w*l*obs; r+=w*obs*obs;
        ld+=y.ld;
        base+=phi*q[2]; mass+=phi;
    }
    const double det=p*c-b*b;
    if(!(det>1.e-18) || mass<1.e-6)return {1.e60,0.,0.,0.};
    const double u=(c*d-b*e)/det,v=(p*e-b*d)/det;
    return {ld+std::max(0.,r-d*u-e*v),u,v,u-base/mass};
}

void estimate(const double *q,double *out,const double *cfg,const double *tab) {
    constexpr int side=7;
    constexpr double step=.5;
    std::array<Fit,2*side+1> f;
    int best=0;
    for(int j=0;j<=2*side;++j) {
        f[j]=evaluate(q,(j-side)*step,cfg,tab);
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
    const double l=evaluate(q,x-h,cfg,tab).cost;
    const double r=evaluate(q,x+h,cfg,tab).cost;
    const auto mid=evaluate(q,x,cfg,tab);
    curve=l+r-2.*mid.cost;
    if(!(curve>1.e-8) || mid.level<0. || mid.level>255.)return;
    out[0]=x+std::clamp(.5*h*(l-r)/curve,-.2,.2);
    out[1]=std::sqrt(2.*h*h/curve);
    out[2]=mid.contrast;
    out[3]=mid.level;
    out[4]=mid.slope;
}
}

extern "C" __declspec(dllexport) int table_v11(
    const double *q,size_t nq,const double *cfg,size_t nc,const double *tab,
    size_t nt,double *out,size_t no) noexcept {
    if(!q||!cfg||!tab||!out||nc!=2||nt!=8*rows||nq%(4*k)||!nq||nq>4*k*4096||no!=5*(nq/(4*k)))return 1;
    if(!(cfg[0]>.38 && cfg[0]<1.95 && cfg[1]>0. && cfg[1]<=1.))return 2;
    for(size_t i=0;i<nq;++i)if(!std::isfinite(q[i]))return 3;
    for(size_t i=0;i<nq/(4*k);++i)estimate(q+i*4*k,out+i*5,cfg,tab);
    return 0;
}

extern "C" __declspec(dllexport) int solid_v11(
    const uint16_t *q,size_t nq,const uint8_t *c,size_t nc,
    const double *args,size_t na,double *out,size_t no) noexcept {
    // Bounds, calibrated rays and oriented half lengths are supplied
    // explicitly. The final 7x7 erosion is an integer prefix sum test.
    if(!q||!c||!args||!out||na!=27||no!=4||nq!=nc)return 1;
    for(size_t k0=0;k0<na;++k0)if(!std::isfinite(args[k0]))return 1;
    if(!(args[0]>=1 && args[1]>=1 && args[0]<=2048 && args[1]<=2048))return 1;
    const int W=int(args[0]),H=int(args[1]);
    if(nq!=size_t(W*H))return 1;
    if(!(args[2]>=0 && args[3]>=0 && args[4]<=W && args[5]<=H &&
         args[2]<args[4] && args[3]<args[5] && args[6]>0 && args[7]>0 && args[10]>0))return 1;
    const int l=int(args[2]),t=int(args[3]),w=int(args[4])-l,h=int(args[5])-t;
    if(w<=6||h<=6)return 2;
    const double *axis=args+12,*lower=args+21,*upper=args+24;
    try{
        std::vector<int> prefix((w+1)*(h+1));
        std::vector<double> expected(w*h);
        for(int py=0;py<h;++py){
            const double y=(py+t-args[9])/args[7];
            int n=0;
            for(int px=0;px<w;++px){
                const double x=(px+l-args[8])/args[6];
                double z=0.,back=1.e300;
                for(int k0=0;k0<3;++k0){
                    const double *a=axis+k0*3;
                    double div=x*a[0]+y*a[1]+a[2];
                    if(std::abs(div)<=1.e-9)div=1.e-9;
                    const double lo=lower[k0]/div,hi=upper[k0]/div;
                    z=std::max(z,std::min(lo,hi));
                    back=std::min(back,std::max(lo,hi));
                }
                if(z>0&&z<back){
                    ++n;
                    expected[py*w+px]=args[10]/z;
                }
                prefix[(py+1)*(w+1)+px+1]=prefix[py*(w+1)+px+1]+n;
            }
        }
        int valid=0,tiles[9]={};
        std::vector<double> errors;
        errors.reserve(w*h);
        for(int y=3;y<h-3;++y){
            const int *a=prefix.data()+(y-3)*(w+1),*b=a+7*(w+1);
            for(int x=3;x<w-3;++x){
                const int p=(y+t)*W+x+l;
                if(q[p]==0||q[p]>=6144||(c[p]&0x12)!=2)continue;
                if(b[x+4]-a[x+4]-b[x-3]+a[x-3]!=49)continue;
                double diff=std::abs(q[p]/64.-args[11]-expected[y*w+x]);
                errors.push_back(diff);
                if(diff<1.){++valid;tiles[x*3/w+3*(y*3/h)]=1;}
            }
        }
        int occupied=0;
        for(int v:tiles)occupied+=v;
        if(errors.size()<24)return 2;
        if(valid*2<=int(errors.size())||occupied<4)return 3;
        auto mid=errors.begin()+errors.size()/2;
        std::nth_element(errors.begin(),mid,errors.end());
        out[0]=double(errors.size());out[1]=valid;out[2]=occupied;
        out[3]=errors.size()%2?*mid:(*mid+*std::max_element(errors.begin(),mid))*.5;
        return 0;
    }catch(...){return 4;}
}
