// Current-frame optical verification. No image files, network or scene metadata.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>
#include <array>
#include <limits>
using std::vector;
using std::size_t;
#if defined(_WIN32)
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C"
#endif

namespace {
template<class T> double median(vector<T>& a) {
    const int n=int(a.size());
    if (!n) return 0.;
    auto m=a.begin()+n/2;
    std::nth_element(a.begin(),m,a.end());
    if (n&1) return *m;
    return .5*(double(*m)+double(*std::max_element(a.begin(),m)));
}
double mad(vector<double> a) {
    const double m=median(a);
    for(double &v:a) v=std::abs(v-m);
    return 1.4826*median(a);
}
bool invert(const double g[4][4],double h[4][4]) {
    double a[4][8]={};
    for(int i=0;i<4;++i) {
        for (int j=0;j<4;++j) a[i][j]=g[i][j];
        a[i][4+i]=1.;
    }
    for (int i=0;i<4;++i) {
        int k=i;
        for(int j=i+1;j<4;++j) if(std::abs(a[j][i])>std::abs(a[k][i])) k=j;
        if(std::abs(a[k][i])<1.e-10) return false;
        if(k!=i) std::swap(a[k],a[i]);
        const double s=1./a[i][i];
        for(int j=0;j<8;++j) a[i][j]*=s;
        for(int r=0;r<4;++r) if(r!=i) {
            const double f=a[r][i];
            for(int j=0;j<8;++j) a[r][j]-=f*a[i][j];
        }
    }
    for(int i=0;i<4;++i) for(int j=0;j<4;++j) h[i][j]=a[i][j+4];
    return true;
}
struct Obs { double f[4],v,w,res; int id; };
struct Estimate { double x[4],coeff[4],blocks,error,sigma; };
// IRLS fit with a cluster sandwich term. A single Q6 window is not
// independent evidence at every observed pixel.
bool fit(vector<Obs>& a,int nblocks,Estimate& z) {
    double inv[4][4]={};
    vector<double> e;
    e.reserve(a.size());
    for(int iter=0;iter<3;++iter) {
        double g[4][4]={},rhs[4]={};
        g[0][0]=g[1][1]=1.;g[2][2]=.1;g[3][3]=.01;
        for(auto &r:a) for(int i=0;i<4;++i) {
            const double t=r.w*r.f[i];
            rhs[i]+=t*r.v;
            for(int j=0;j<4;++j) g[i][j]+=t*r.f[j];
        }
        if(!invert(g,inv)) return false;
        for(int i=0;i<4;++i) {
            z.x[i]=0.;
            for(int j=0;j<4;++j) z.x[i]+=inv[i][j]*rhs[j];
        }
        e.clear();
        for(auto &r:a) {
            double y=r.v;
            for(int i=0;i<4;++i) y-=r.f[i]*z.x[i];
            r.res=y;
            e.push_back(y);
        }
        z.sigma=std::max(.6,mad(e));
        if(iter<2) for(auto &r:a) {
            const double t=r.res/(2.5*z.sigma);
            r.w=1./std::sqrt(1.+t*t);
        }
    }
    vector<double> influence(nblocks),information(nblocks);
    for(auto &r:a) {
        double k=0.;
        for(int i=0;i<4;++i) k+=inv[0][i]*r.f[i];
        k*=r.w;
        influence[r.id]+=k*r.res;
        information[r.id]+=k*k;
    }
    double a1=0,a2=0,b=0;
    for(int i=0;i<nblocks;++i) {
        a1+=information[i];a2+=information[i]*information[i];b+=influence[i]*influence[i];
    }
    z.blocks=a1*a1/std::max(1.e-20,a2);
    z.error=std::sqrt(b+z.sigma*z.sigma*a1);
    return std::isfinite(z.error) && std::isfinite(z.x[0]);
}
}

// Rank candidate support planes without allocating a pixel-by-plane matrix.
API int osc_rank(const float* rays,const float* d,const float* planes,const double* wt,
                 const double* tol,int n,int m) {
    if(!rays || !d || !planes || !wt || !tol || n<1 || n>65536 || m<1 || m>512) return -1;
    double best=-1.;
    int result=-1;
    for(int k=0;k<m;++k) {
        const float *p=planes+3*k;
        double score=0.;
        for(int i=0;i<n;++i) {
            const float *r=rays+3*i;
            const double e=(r[0]*p[0]+r[1]*p[1]+r[2]*p[2]-d[i])/tol[i];
            score+=wt[i]*std::max(0.,1.-e*e);
        }
        if(score>best) {result=k;best=score;}
    }
    return result;
}

// a,b are already warped and smoothed, gx/gy are Sobel derivatives of their mean.
API int osc_motion(const float *a,const float *b,const float *gx,const float *gy,
                   const uint8_t *mask,int h,int w,double sigma,double *out) try {
    if(h<1 || w<1 || h>2048 || w>4096 || !(sigma>=.5 && sigma<=5) ||
       !a || !b || !gx || !gy || !mask || !out) return -1;
    vector<float> power;
    power.reserve(w*h);
    const int area=h*w;
    for(int i=0;i<area;++i) if(mask[i]) power.push_back(gx[i]*gx[i]+gy[i]*gy[i]);
    int n=int(power.size());
    if(n<70) return -2;
    const double x=.97*(n-1);
    const int j=int(x);
    std::nth_element(power.begin(),power.begin()+j,power.end());
    const double t=power[j],next=*std::min_element(power.begin()+j+1,power.end());
    const double limit=std::max(1.44/(sigma*sigma),.018*(t+(x-j)*(next-t)));
    vector<int> use;
    use.reserve(n);
    for(int i=0;i<area;++i) if(mask[i] && gx[i]*gx[i]+gy[i]*gy[i]>limit) use.push_back(i);
    n=int(use.size());
    if(n<32) return -3;
    const int used=std::min(n,1800);
    const int patch=std::max(5,int(std::nearbyint(4*sigma)));
    const int stride=w/patch+1;
    vector<Obs> obs;
    obs.reserve(used);
    double mean=0.,square=0.,xpower=0.;
    const double step=double(n-1)/(used-1);
    for(int k=0;k<used;++k) {
        const int i=use[k+1==used?n-1:int(step*k)];
        const double c=.5*(a[i]+b[i]);
        mean+=c;square+=c*c;xpower+=gx[i]*gx[i];
        const int block=(i%w)/patch+stride*(i/w/patch);
        obs.push_back({{-gx[i],gy[i],1.,c},a[i]-b[i],1.,0.,block});
    }
    if(xpower<used/(sigma*sigma)) return -4;
    mean/=used;
    const double scale=std::sqrt(std::max(0.,square/used-mean*mean));
    for(auto &r:obs) r.f[3]=(r.f[3]-mean)/std::max(1.,scale);
    Estimate est{};
    if(!fit(obs,stride*(1+h/patch),est)) return -5;
    out[0]=est.x[0];out[1]=est.x[1];out[2]=est.error;out[3]=est.sigma;
    out[4]=scale;out[5]=est.blocks;out[6]=used;out[7]=est.x[3]/std::max(1.,scale);
    return 0;
} catch(...) {return -6;}


namespace {
constexpr double PI=3.14159265358979323846;
template<int R> struct Filter {
    double s[2*R+1],g[2*R+1];
    explicit Filter(double shift) {
        double sum=0.,ds=0.;
        for (int j=-R;j<=R;++j) {
            const double x=shift-j;
            double v=0.,dv=0.;
            if(std::abs(x)<R) {
                const double a=x*(PI/R);
                const double win=.42+.5*std::cos(a)+.08*std::cos(2*a);
                const double dw=-(PI/R)*(.5*std::sin(a)+.16*std::sin(2*a));
                const double f=std::abs(x)>1.e-12?std::sin(PI*x)/(PI*x):1.;
                const double df=std::abs(x)>1.e-8?(std::cos(PI*x)-f)/x:0.;
                v=win*f;dv=dw*f+win*df;
            }
            s[j+R]=v;g[j+R]=dv;
            sum+=v;ds+=dv;
        }
        for(int j=0;j<=2*R;++j) {s[j]/=sum;g[j]=(g[j]-ds*s[j])/sum;}
    }
};
// Samples of the shifted horizontal filter, linearly interpolated at 1/1024 pixel.
// The vertical shift is shared by the entire annulus or foreground.
const vector<Filter<6>>& table() {
    static const vector<Filter<6>> filters=[] {
        vector<Filter<6>> v;
        v.reserve(3073);
        for (int k=-1536;k<=1536;++k) v.emplace_back(k/1024.);
        return v;
    }();
    return filters;
}
struct Light { double value=0.,dx=0.,dy=0.; };
inline Light sample(const uint8_t *src,int width,const Filter<4>& y,double x) {
    const double i=x*1024.+1536.;
    const int k=std::min(3071,std::max(0,int(i)));
    const auto &a=table()[k],&b=table()[k+1];
    double wx[13],gx[13];
    for(int j=0;j<13;++j) {
        wx[j]=a.s[j]+(i-k)*(b.s[j]-a.s[j]);
        gx[j]=a.g[j]+(i-k)*(b.g[j]-a.g[j]);
    }
    Light r;
    for (int m=0;m<9;++m) {
        const auto row=src+(m-4)*width-6;
        double level=0.,grad=0.;
        for (int j=0;j<13;++j) {level+=wx[j]*row[j];grad+=gx[j]*row[j];}
        r.value+=y.s[m]*level;r.dx+=y.s[m]*grad;r.dy+=y.g[m]*level;
    }
    return r;
}
}
API int osc_phase(const uint8_t *left,const uint8_t *right,int h,int w,const int32_t *xyk,
                  const double *base,int n,double slope_x,double slope_y,double *out) try {
    if(!left || !right || !xyk || !base || !out || n<50 || n>640 || h>2048 || w>4096 ||
       h<11 || w<17 || !std::isfinite(slope_x) || !std::isfinite(slope_y) ||
       std::abs(slope_x)>=1. || std::abs(slope_y)>=2.) return -1;
    vector<Light> a(n),b(n);
    vector<Obs> obs(n);
    const int stride=w/5+1;
    double dx=0.,dy=0.,sig=0.,rho=0.,iv[4][4]={};
    for (int it=0;it<3;++it) {
        const Filter<4> yl(-.5*dy),yr(.5*dy);
        double la=0.,lb=0.,la2=0.,lb2=0.,both=0.;
        for(int k=0;k<n;++k) {
            const int x=xyk[3*k],y=xyk[3*k+1],d=xyk[3*k+2];
            if(x<7 || x>=w-7 || y<5 || y>=h-5 || d<=0 || d>x-7) return -2;
            const double s=(base[k]+dx-.5*dy*slope_y)/(2.-slope_x);
            if(!std::isfinite(s) || std::abs(s)>1.5) return -3;
            a[k]=sample(left+y*w+x,w,yl,s);
            b[k]=sample(right+y*w+x-d,w,yr,-s);
            const double l=a[k].value,r=b[k].value;
            la+=l;lb+=r;la2+=l*l;lb2+=r*r;both+=l*r;
            obs[k].id=x/5+stride*(y/5);
        }
        la/=n;lb/=n;
        const double sa=std::sqrt(std::max(0.,la2/n-la*la)),sb=std::sqrt(std::max(0.,lb2/n-lb*lb));
        if(std::min(sa,sb)<3.) return -4;
        const double gain=std::clamp(sa/sb,.65,1.55);
        rho=(both/n-la*lb)/(sa*sb);
        vector<double> e;
        e.reserve(n);
        for(int k=0;k<n;++k) {
            Obs &o=obs[k];
            o.f[0]=(a[k].dx+gain*b[k].dx)/(2.-slope_x);
            o.f[1]=-.5*(o.f[0]*slope_y+a[k].dy+gain*b[k].dy);
            o.f[2]=1.;
            o.f[3]=b[k].value-lb;
            o.v=a[k].value-gain*b[k].value;
            e.push_back(o.v);
        }
        const double level=median(e),dev=std::max(.8,mad(e));
        double g[4][4]={},rhs[4]={};
        for(auto &o:obs) {
            o.v-=level;
            const double u=o.v/(dev*2.5);
            o.w=1./std::sqrt(1.+u*u);
            for (int i=0;i<4;++i) {
                const double p=o.w*o.f[i];
                rhs[i]-=p*o.v;
                for(int j=0;j<4;++j) g[i][j]+=p*o.f[j];
            }
        }
        if(!invert(g,iv)) return -5;
        double step[4]={},norm=0.,inorm=0.;
        for(int i=0;i<4;++i) {
            double aa=0.,bb=0.;
            for(int j=0;j<4;++j) {
                step[i]+=iv[i][j]*rhs[j];aa+=std::abs(g[i][j]);bb+=std::abs(iv[i][j]);
            }
            norm=std::max(aa,norm);inorm=std::max(bb,inorm);
        }
        if(norm*inorm>1.e7) return -5;
        e.clear();
        for(auto &o:obs) {
            o.res=o.v;
            for(int i=0;i<4;++i) o.res+=o.f[i]*step[i];
            e.push_back(o.res);
        }
        sig=std::max(.6,mad(e));
        dx+=step[0];dy+=step[1];
        if(std::abs(dx)>.65 || std::abs(dy)>.45) return -6;
        if(std::max(std::abs(step[0]),std::abs(step[1]))<.001) break;
    }
    if(rho<.75 || !std::isfinite(rho)) return -7;
    vector<double> b1(stride*(h/5+1)),b2(stride*(h/5+1));
    for(auto &o:obs) {
        double z=0.;
        for(int i=0;i<4;++i) z+=iv[0][i]*o.f[i];
        z*=o.w;
        b1[o.id]+=z*o.res;b2[o.id]+=z*z;
    }
    double e=0.,l=0.,m=0.;
    for (size_t i=0;i<b1.size();++i) {e+=b1[i]*b1[i];l+=b2[i];m+=b2[i]*b2[i];}
    out[0]=dx;out[1]=dy;out[2]=std::sqrt(e+sig*sig*l);
    out[3]=l*l/std::max(1.e-18,m);out[4]=rho;out[5]=n;out[6]=sig;
    return 0;
} catch(...) {return -8;}
