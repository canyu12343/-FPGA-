// Symmetric subpixel registration of one observed work surface. The task is
// to evaluate exactly two *specified* projections, never a disparity search.
// Derivatives use the same normalized 9 x 13 windowed-sinc approximation.
#include <cmath>
#include <cstdint>
#include <cstddef>
#ifdef _WIN32
#define OUT __declspec(dllexport)
#else
#define OUT __attribute__((visibility("default")))
#endif

namespace {
constexpr int Width=640,Height=480,Pixels=Width*Height;
constexpr double Pi=3.14159265358979323846;
constexpr int R=6,Y=4;
constexpr int Div=256,Limit=2*Div;

template<int Radius> struct Weight {
    static constexpr int Span=2*Radius+1;
    double w[Span]{},d[Span]{};
    void compute(double x){
        double sum=0.,grad=0.;
        const double omega=Pi/Radius;
        for(int j=0;j<Span;j++){
            const double t=x-(j-Radius);
            if(std::abs(t)>=Radius)continue;
            const double u=omega*t;
            const double win=.42+.5*std::cos(u)+.08*std::cos(2.*u);
            const double dw=-omega*(.5*std::sin(u)+.16*std::sin(2.*u));
            const double sx=t?std::sin(Pi*t)/(Pi*t):1.;
            const double ds=t?(std::cos(Pi*t)-sx)/t:0.;
            sum+=(w[j]=win*sx);
            grad+=(d[j]=win*ds+dw*sx);
        }
        for(int j=0;j<Span;j++){
            w[j]/=sum;
            d[j]=(d[j]-w[j]*grad)/sum;
        }
    }
};

template<int Radius> struct Bank {
    using Row=Weight<Radius>;
    Row lut[2*Limit+1]{};
    Bank(){
        for(int k=-Limit;k<=Limit;k++)lut[k+Limit].compute(double(k)/Div);
    }
    Row operator()(double t)const{
        double phase=(t+2.)*Div;
        int i=int(phase);
        const double u=phase-i;
        Row r{};
        for(int j=0;j<Row::Span;j++){
            r.w[j]=(1.-u)*lut[i].w[j]+u*lut[i+1].w[j];
            r.d[j]=(1.-u)*lut[i].d[j]+u*lut[i+1].d[j];
        }
        return r;
    }
};

// Avoid mutable shared caches between simultaneous capture and display.
const Bank<R> bx;
const Bank<Y> by;

inline void evaluate(const std::uint8_t* frame,int x,int y,const Weight<R> &a,
                     const Weight<Y> &b,double *out){
    double p[2*R+1]{},v[2*R+1]{};
    for(int r=0;r<=2*Y;r++){
        const auto row=frame+(y-Y+r)*Width+(x-R);
        for(int j=0;j<=2*R;j++){
            p[j]+=row[j]*b.w[r];
            v[j]+=row[j]*b.d[r];
        }
    }
    double level=0.,dx=0.,dy=0.;
    for(int j=0;j<=2*R;j++){
        level+=p[j]*a.w[j];dx+=p[j]*a.d[j];dy+=v[j]*a.w[j];
    }
    out[0]=level;out[1]=dx;out[2]=dy;
}
}

extern "C" OUT int pg_pair_surface(const std::uint8_t *l,std::size_t nl,const std::uint8_t *r,
            std::size_t nr,const std::int32_t *p,std::size_t np,const double *shift,
            std::size_t count,double *out,std::size_t values){
    if(!l||!r||!p||!shift||!out||nl!=Pixels||nr!=Pixels||count<2||count>8193||
       np!=3*(count-1)||values!=6*(count-1))return 1;
    const double dy=shift[0]*.5;
    if(!(std::abs(dy)<=.375))return 2;
    const auto row0=by(-dy),row1=by(dy);
    for(std::size_t j=0;j<count-1;j++){
        const int y=p[3*j],x=p[3*j+1],x1=p[3*j+2];
        if(x<R||x>=Width-R||x1<R||x1>=Width-R||y<Y||y>=Height-Y)return 1;
        const double u=shift[1+j];
        if(!(std::abs(u)<=1.5))return 2;
        evaluate(l,x,y,bx(u),row0,out+j*6);
        evaluate(r,x1,y,bx(-u),row1,out+j*6+3);
    }
    return 0;
}

// The same spatial selection as desk_registration_v9.sites. A flat bucket
// per cell avoids sorting every eligible pixel. Equal distances keep the
// first pixel in raster order. The caller takes its evenly spaced subset.
extern "C" OUT int pg_support_cells(const std::uint16_t *q,std::size_t nq,const std::uint8_t *c,
       std::size_t nc,const std::uint8_t *inside,std::size_t nm,const double *cal,
       std::size_t nk,std::int32_t *indices,std::size_t length){
    if(!q||!c||!inside||!cal||!indices||nq!=Pixels||nc!=nq||nm!=nq||length!=nq||nk!=10)return -1;
    for(int j=0;j<10;j++)if(!std::isfinite(cal[j]))return -1;
    const double fx=cal[0],fy=cal[1],cx=cal[2],cy=cal[3],fb=fx*cal[4],dc=cal[5];
    if(fx<=1.||fy<=1.||fb<=0.||cal[9]<0.)return -1;
    const double ax=cal[6]/fx,ay=cal[7]/fy,z=cal[8],t=5.*cal[9]>.12?5.*cal[9]:.12;
    // Reuse the caller's scratch buffer for one byte of support and one
    // byte of eroded membership. The first quarter stays free for results.
    auto *keep=reinterpret_cast<unsigned char*>(indices+Pixels/4);
    auto *active=keep+Pixels;
    for(int y=0;y<Height;y++)for(int x=0;x<Width;x++){
        const int j=y*Width+x;
        const double a=(x-cx)*ax+(y-cy)*ay+z;
        keep[j]=q[j]>0&&q[j]<6144&&(c[j]&18)==2&&a>fb/12000.&&a<fb/120.&&
              std::abs(q[j]/64.-dc-a)<(.025*a>t?.025*a:t);
    }
    int total=0;
    for(int y=5;y<Height-5;y++)for(int x=7;x<Width-7;x++){
        const int j=y*Width+x;
        const double right=x-((x-cx)*ax+(y-cy)*ay+z)-dc;
        bool ok=!inside[j]&&right>=7.&&right<Width-7.;
        for(int k=j-Width;ok&&k<=j+Width;k+=Width)ok=keep[k-1]&&keep[k]&&keep[k+1];
        active[j]=ok;
        total+=ok;
    }
    if(total<500)return 0;
    int tile=int(std::sqrt(double(total)/2400.));
    if(tile<3)tile=3;
    int used=0;
    for(int y=0;y<Height;y+=tile)for(int x=0;x<Width;x+=tile){
        int near=-1,distance=3*tile*tile;
        for(int r=y;r<y+tile&&r<Height-5;r++){
            if(r<5)continue;
            for(int p=x;p<x+tile&&p<Width-7;p++){
                if(p<7||!active[r*Width+p])continue;
                const int u=p-x-tile/2,v=r-y-tile/2,d=u*u+v*v;
                if(d<distance){near=r*Width+p;distance=d;}
            }
        }
        if(near>=0)indices[used++]=near;
    }
    return used;
}
