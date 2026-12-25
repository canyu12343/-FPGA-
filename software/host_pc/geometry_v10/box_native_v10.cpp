// Optional Windows CPU kernels. No camera, no temporal state, no inferred depth.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>
#include <limits>
using U=unsigned;
namespace {
constexpr U max_live=214*160;
inline bool check(U n) noexcept {return n>=3 && n<=max_live;}
inline double select(double *data,U n,double p) {
    const double x=p*(n-1);
    const U k=static_cast<U>(x);
    std::nth_element(data,data+k,data+n);
    const double a=data[k];
    if(x==k || k==n-1)return a;
    const double b=*std::min_element(data+k+1,data+n);
    return a+(b-a)*(x-k);
}
}
extern "C" __declspec(dllexport) int plane_v10(const double* xyz,U n,double* result) noexcept {
    if(!xyz || !result || !check(n))return -1;
    double dx=0,dy=0,dc=0;
    for(int iter=0;iter<=4;iter++){
        double sw=0,x0=0,y0=0,z0=0,xx=0,xy=0,yy=0,xz=0,yz=0;
        for(U k=0;k<n;k++){
            const double x=xyz[k],y=xyz[n+k],z=xyz[n+n+k];
            const double r=(dx*x+dy*y+dc-z)*2.5;
            const double a=iter?1./std::max(1.,r*r):1.;
            const double w=a*a;
            const double wx=w*x,wy=w*y;
            sw+=w;x0+=wx;y0+=wy;z0+=w*z;
            xx+=wx*x;xy+=wx*y;yy+=wy*y;xz+=wx*z;yz+=wy*z;
        }
        if(!(sw>0))return -2;
        const double u=x0/sw,v=y0/sw;
        xx-=x0*u;xy-=x0*v;yy-=y0*v;
        xz-=u*z0;yz-=v*z0;
        const double det=xx*yy-xy*xy;
        if(!(det>1.e-9*std::max(1.,xx*yy)))return -3;
        dx=(xz*yy-yz*xy)/det;dy=(yz*xx-xz*xy)/det;dc=z0/sw-u*dx-v*dy;
    }
    if(!std::isfinite(dx+dy+dc))return -4;
    result[0]=dx;result[1]=dy;result[2]=dc;
    return 0;
}
// A proposal is selected by the same trimmed rectangle criterion as NumPy.
// No edges, points, poses or box dimensions are cached between observations.
extern "C" __declspec(dllexport) int angle_v10(const double* points,U n,
        const double* axes,U size,double lo,double hi) noexcept {
    if(!points||!axes||!check(n)||!size||size>80||!(lo>=0&&lo<hi&&hi<=1))return -1;
    try{
        int selected=-1;
        double smallest=std::numeric_limits<double>::max();
        std::vector<double> buf(n*2);
        auto x=buf.data();
        auto y=x+n;
        for(U i=0;i<size;i++){
            const auto R=axes+4*i;
            for(U k=0;k<n;k++){
                auto p=points+2*k;
                x[k]=p[0]*R[0]+p[1]*R[2];
                y[k]=p[0]*R[1]+p[1]*R[3];
            }
            const double xmin=select(x,n,lo),ymin=select(y,n,lo);
            const double xmax=select(x,n,hi),ymax=select(y,n,hi);
            const double area=(xmax-xmin)*(ymax-ymin);
            if(area<smallest){smallest=area;selected=int(i);}
        }
        return selected;
    }catch(...){return -1;}
}
