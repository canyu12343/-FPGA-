// Gaussian coverage and derivatives of all visible panels, including the
// removed affine background. The dimension of pose + blur is seven.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstddef>

namespace {
constexpr double inv2pi=.15915494309189533577,invnorm=.39894228040143267794;
constexpr int grid=1024, bound=10;
struct Pair { double x,y; };
// Gauss-Legendre quadrature on [0,1].
constexpr Pair rule[]={
    {0.0024063900014893447,0.0061706148999935454},
    {0.012635722014345263,0.014265694314466872},
    {0.030862723998633601,0.022138719408709776},
    {0.05679223649779952,0.029649292457718371},
    {0.089999007013048526,0.036673240705540205},
    {0.12993790421072282,0.043095080765976644},
    {0.17595317403151223,0.048809326052057032},
    {0.22728926430558022,0.053722135057982803},
    {0.28310324618697746,0.057752834026862807},
    {0.3424786601519183,0.06083523646390171},
    {0.40444056626319186,0.062918728173414151},
    {0.46797155356869719,0.063969097673376107},
    {0.53202844643130276,0.063969097673376107},
    {0.5955594337368082,0.062918728173414151},
    {0.6575213398480817,0.06083523646390171},
    {0.71689675381302254,0.057752834026862807},
    {0.77271073569441984,0.053722135057982803},
    {0.82404682596848777,0.048809326052057032},
    {0.87006209578927718,0.043095080765976644},
    {0.91000099298695147,0.036673240705540205},
    {0.94320776350220048,0.029649292457718371},
    {0.96913727600136634,0.022138719408709776},
    {0.98736427798565474,0.014265694314466872},
    {0.99759360999851066,0.0061706148999935454}
};
struct Gaussian {
    Pair t[grid*bound+1];
    Gaussian() {
        for(int i=0;i<=grid*bound;++i){
            const double x=double(i)/grid;
            t[i]={.5*std::erfc(x/std::sqrt(2.)),invnorm*std::exp(-.5*x*x)};
        }
    }
    // Return Phi(-|x|) and phi(x). Hermite interpolation avoids subtracting
    // two large, very similar tail probabilities for pixels outside an edge.
    Pair tail(double x) const {
        double q=std::abs(x)*grid;
        if(!(q<grid*bound))return {0.,0.};
        int j=int(q);
        const double u=q-j,v=1.-u,a=v*v*(1.+2.*u),b=u*u*(1.+2.*v);
        const double c=u*v*v/grid,d=-u*u*v/grid;
        const auto l=t[j],r=t[j+1];
        return {a*l.x+b*r.x-c*l.y-d*r.y,
                a*l.y+b*r.y-c*l.y*(double(j)/grid)-d*r.y*(double(j+1)/grid)};
    }
};
const Gaussian norm;

// Signed sector area. For a segment at signed distance z, its contribution
// is z/(2*pi) times the integral of (1-exp(-r^2/2))/r^2. This form has a
// continuous limit at a point ON an edge. Outside the footprint only the
// angular part still varies, and the Gaussian tail is analytic.
double direct(double z,double t) {
    if(z==0.||t==0.)return 0.;
    if(std::abs(z)>=10.)return inv2pi*std::atan(t/z);
    if(std::abs(t)>=10.)
        return inv2pi*std::atan(t/z)-.5*std::copysign(norm.tail(z).x,z*t);
    double integral=0.;
    for(const auto &node:rule) {
        double u=t*node.x,r=z*z+u*u;
        double k=r<1.e-4?.5-r*(.125-r*(1./48.-r/384.)):(1.-std::exp(-.5*r))/r;
        integral+=k*node.y;
    }
    return z*t*inv2pi*integral;
}

// The smooth integral above has a continuous odd extension along each axis.
// Cache its values in units of sigma, independent of any box or calibration.
// Eight-point interpolation keeps the interior corner terms local.
struct Sector {
    static constexpr int div=24,n=10*div,span=n+8;
    double x[span][span];
    Sector() {
        for(int j=0;j<span;j++)for(int i=0;i<span;i++)
            x[j][i]=direct((j-3.)/div,(i-3.)/div);
    }
    static int weights(double q,double *w) {
        q*=div;
        int i=int(q);
        const double u=q-i;
        static constexpr double inv[]={-1./5040.,1./720.,-1./240.,1./144.,
                                        -1./144.,1./240.,-1./720.,1./5040.};
        double p=1.;
        for(int k=0;k<8;k++){
            w[k]=p*inv[k];
            p*=u+3.-k;
        }
        p=1.;
        for(int k=7;k>=0;k--){
            w[k]*=p;
            p*=u+3.-k;
        }
        return i;
    }
    double sample(double z,double t) const {
        double a[8],b[8],v=0.;
        int j=weights(std::abs(z),a);
        int i=weights(std::abs(t),b);
        for(int y=0;y<8;y++){
            double d=0.;
            for(int k=0;k<8;k++)d+=b[k]*x[j+y][i+k];
            v+=a[y]*d;
        }
        return std::copysign(v,t*z);
    }
};
const Sector table;
inline double primitive(double z,double t) {
    if(std::abs(z)<10.&&std::abs(t)<10.)return table.sample(z,t);
    return direct(z,t);
}

struct Segment {
    double x,y,tx,ty,nx,ny,length,L,j0[6],j1[6];
    bool init(const double *a,const double *b,double sigma) {
        x=a[0];y=a[1];
        tx=b[0]-x;ty=b[1]-y;
        length=std::sqrt(tx*tx+ty*ty);
        if(!(length>=.1 && length<1.e6))return false;
        L=length/sigma;
        nx=-ty/length;ny=tx/length;
        for(int k=0;k<6;k++){
            j0[k]=nx*a[2+k]+ny*a[8+k];
            j1[k]=nx*b[2+k]+ny*b[8+k];
        }
        return true;
    }
};
template<bool desk>
int polygon(const double *cam,const int32_t *ids,int n,const double *points,size_t count,
            double *output,int stride) {
    const double sigma=cam[112];
    Segment edges[8];
    for(int i=0;i<n;i++){
        if(!edges[i].init(cam+14*ids[i],cam+14*ids[(i+1)%n],sigma))return 2;
    }
    for(size_t k=0;k<count;++k){
        const double *p=points+5*k;
        double *r=output+k*stride;
        double z[8],lo[8],minz=1.e100;
        int near=0;
        for(int j=0;j<n;j++){
            const auto &e=edges[j];
            const double x=p[0]-e.x,y=p[1]-e.y;
            z[j]=(x*e.nx+y*e.ny)/sigma;
            minz=std::min(minz,z[j]);
            near+=z[j]<7.;
            lo[j]=-(x*e.tx+y*e.ty)/(sigma*e.length);
        }
        double area=0.;
        if(minz> -7. && near>1) {
            for(int j=0;j<n;j++)
                area+=primitive(z[j],lo[j]+edges[j].L)-primitive(z[j],lo[j]);
        }else{
            const double t=norm.tail(minz).x;
            area=minz>=0.?1.-t:t;
        }
        r[0]=(desk?p[2]:1.)*area;
        std::fill(r+1,r+8,0.);
        if(minz< -10.)continue;
        for(int j=0;j<n;j++){
            const auto &e=edges[j];
            const double d=z[j],l=lo[j],h=l+e.L;
            if(std::abs(d)>=10.||l>=10.||h<=-10.)continue;
            const Pair a=norm.tail(l),b=norm.tail(h);
            const double mass=(l>0.?a.x-b.x:(h<0.?b.x-a.x:1.-a.x-b.x));
            const double mean=mass>1.e-13?(a.y-b.y)/mass:0.;
            const double scale=norm.tail(d).y/sigma,g=scale*mass;
            const double u=-l/e.L,t=(mean-l)/e.L;
            double first=g*(1.-t),last=g*t;
            if constexpr(desk) {
                const double gn=p[3]*e.nx+p[4]*e.ny,gt=p[3]*e.tx+p[4]*e.ty;
                const double tail=scale*(l*a.y-h*b.y);
                const double variance=std::max(0.,(g+tail)/(e.L*e.L)-g*(t-u)*(t-u));
                const double value=p[2]+gt*(t-u)-sigma*d*gn;
                first=first*value-gt*variance;
                last=last*value+gt*variance;
                r[0]+=sigma*sigma*g*gn;
                r[7]+=-p[2]*d*g+sigma*gn*(g*(1.+d*d)+tail);
            }else r[7]-=d*g;
            for(int i=0;i<6;i++)r[i+1]-=first*e.j0[i]+last*e.j1[i];
        }
    }
    return 0;
}
}

extern "C" __declspec(dllexport)
int cover_v11(const double *xy,size_t size,const double *cam,size_t nc,
              const int32_t *faces,size_t nf,double *out,size_t no) {
    if(!xy||!cam||!faces||!out||!size||size%5||size>500000||nc!=113||nf<9||nf>22)return 1;
    int count=faces[0],hull=faces[1];
    if(count<1||count>3||hull<3||hull>8||nf!=size_t(2+4*count+hull)||
       no!=size/5*8*(count+1)||!(cam[112]>.38&&cam[112]<1.95))return 1;
    for(size_t k=2;k<nf;k++)if(faces[k]<0||faces[k]>=8)return 1;
    for(size_t k=0;k<size;k++)if(!std::isfinite(xy[k]))return 1;
    for(size_t k=0;k<nc;k++)if(!std::isfinite(cam[k]))return 1;
    const int stride=8*(count+1);
    for(int j=0;j<count;j++){
        int code=polygon<false>(cam,faces+2+4*j,4,xy,size/5,out+8*j,stride);
        if(code)return code;
    }
    return polygon<true>(cam,faces+2+4*count,hull,xy,size/5,out+8*count,stride);
}
