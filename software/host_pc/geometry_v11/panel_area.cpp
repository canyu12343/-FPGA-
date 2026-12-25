// Area and derivative of a projected convex face after isotropic
// Gaussian blur. All coordinates in rectified pixels. There is no depth
// estimate here. The quadrilaterals come from one proposed 3-D cuboid.
#include <cmath>
#include <cstddef>
#include <algorithm>
#if defined(_WIN32)
#define PG_EXPORT __declspec(dllexport)
#else
#define PG_EXPORT __attribute__((visibility("default")))
#endif

namespace {
constexpr int S=64,A=8*S,T=256,B=8*T;
constexpr int Knots=(A+1)*(A+1),Count=Knots+2*(B+1);
constexpr double InvTau=.15915494309189533577;
struct Edge {
    double x,y,tx,ty,span;
};
struct Distribution {
    const double *area,*prob,*rho;
    explicit Distribution(const double* p):area(p),prob(p+Knots),rho(prob+B+1){}
    double normal(double x,const double *a)const{
        if(x>=8.)return a[B];
        const double t=x*T;
        const auto j=int(t);
        return a[j]+(t-j)*(a[j+1]-a[j]);
    }
    double cdf(double x)const{
        const double q=normal(std::abs(x),prob);
        return x<0?1.-q:q;
    }
    double pdf(double x)const{return normal(std::abs(x),rho);}
    // Signed sector between the inward perpendicular and one endpoint.
    // For an endpoint beyond eight sigma the Owen tail saturates. In
    // particular this does not truncate the distant angular contribution.
    double sector(double h,double t)const{
        const double a=std::abs(h),b=std::abs(t);
        double value;
        if(a>=8.||b>=8.){
            value=std::atan2(b,a)*InvTau-.5*(1.-normal(a,prob));
        }else{
            const int i=int(a*S),j=int(b*S);
            const auto p=area+i*(A+1)+j;
            const double u=a*S-i,v=b*S-j;
            value=(1.-u)*(p[0]*(1.-v)+p[1]*v)+u*(p[A+1]*(1.-v)+p[A+2]*v);
        }
        return (h<0.)!=(t<0.)?-value:value;
    }
};

void terms(const Distribution &lut,const Edge *edge,const double *p,double inv,double *out){
    // Output layout: occupancy, blur derivative, four (dx,dy) pairs.
    double z[4],lo[4];
    int small=0,which=0;
    for(int m=0;m<4;m++){
        const auto &a=edge[m];
        const double x=(p[0]-a.x)*inv,y=(p[1]-a.y)*inv;
        z[m]=y*a.tx-x*a.ty;
        if(z[m]<-8.)return;
        if(z[m]<8.){small++;which=m;}
        lo[m]=-x*a.tx-y*a.ty;
    }
    if(!small){out[0]=1.;return;}
    if(small==1)out[0]=lut.cdf(z[which]);
    for(int m=0;m<4;m++){
        const auto &a=edge[m];
        const double h=z[m],b=lo[m],c=b+a.span;
        if(small>1)out[0]+=lut.sector(h,c)-lut.sector(h,b);
        if(h>=8.||b>=8.||c<=-8.)continue;
        const double mass=lut.cdf(c)-lut.cdf(b);
        const double raw=lut.pdf(h)*inv;
        const double g=raw*mass;
        const double rear=raw*(lut.pdf(b)-lut.pdf(c)-b*mass)/a.span;
        const int r=2+2*m,s=2+2*((m+1)&3);
        out[1]-=h*g;
        out[r]+=(g-rear)*a.ty;
        out[r+1]-=(g-rear)*a.tx;
        out[s]+=rear*a.ty;
        out[s+1]-=rear*a.tx;
    }
}
}
extern "C" PG_EXPORT int pg_panel_areas(const double* points,std::size_t npts,
    const double *polys,std::size_t np,const double* table,std::size_t entries,
    double* output,std::size_t nout,double blur){
    if(!points||!polys||!table||!output||entries!=Count||npts%2||npts==0||npts>65536||
       np%8||!np||np>24||nout!=npts/2*np/8*10||!(blur>=.25&&blur<=4.))return 1;
    for(std::size_t i=0;i<npts;i++)if(!(std::abs(points[i])<16384.))return 1;
    for(std::size_t i=0;i<np;i++)if(!(std::abs(polys[i])<16384.))return 1;
    const Distribution lut(table);
    std::fill_n(output,nout,0.);
    for(std::size_t k=0;k<np;k+=8){
        const auto p=polys+k;
        Edge e[4];
        for(int j=0;j<4;j++){
            const double x=p[j*2],y=p[j*2+1],u=p[(j*2+2)&7]-x,v=p[(j*2+3)&7]-y;
            const double length=std::sqrt(u*u+v*v);
            if(!(length>.10))return 2;
            const double area=u*(p[(j*2+5)&7]-y)-v*(p[(j*2+4)&7]-x);
            if(!(area>0.))return 2;
            e[j]={x,y,u/length,v/length,length/blur};
        }
        for(std::size_t i=0;i<npts;i+=2)terms(lut,e,points+i,1./blur,output+((k/8)*(npts/2)+i/2)*10);
    }
    return 0;
}
