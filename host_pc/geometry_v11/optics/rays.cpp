// Pure native reductions for one fixed OSC9 VGA burst. No device or file I/O.
// All strides and sizes are checked on entry. Depth answers are order
// statistics of real Q6 words, never interpolated, fitted, or spatially filled.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <emmintrin.h>

namespace {
using Word=std::uint16_t;
using Byte=std::uint8_t;
constexpr std::size_t N=640*480;
using Group=std::array<int,8>;
template <int i,int j> inline void step(Group &v){
    const auto a=v[i],b=v[j];
    v[i]=std::min(a,b); v[j]=std::max(a,b);
}
inline void rank(Group &r){
    step<0,1>(r);step<2,3>(r);step<4,5>(r);step<6,7>(r);
    step<0,2>(r);step<1,3>(r);step<4,6>(r);step<5,7>(r);
    step<1,2>(r);step<5,6>(r);
}
inline void merge(Group &r){
    std::swap(r[4],r[7]);std::swap(r[5],r[6]);
    step<0,4>(r);step<1,5>(r);step<2,6>(r);step<3,7>(r);
    step<0,2>(r);step<1,3>(r);step<4,6>(r);step<5,7>(r);
    step<0,1>(r);step<2,3>(r);step<4,5>(r);step<6,7>(r);
}
template <int k,int start,int end>
inline int vote(const Group &sorted,const Group &raw,const Group &strong,
                Word* med,Byte* masks,std::size_t p){
    int n=0,hits=0,pairs=0;
    for(int i=start;i<end;++i){
        n+=strong[i]<65535;
        hits+=std::abs(raw[end-1]-raw[i])<16;
    }
    int pick=sorted[start+n/2];
    for(int i=start;i<end;++i)pairs+=std::abs(strong[i]-pick)<=16;
    med[k*N+p]=static_cast<Word>(pick);
    masks[k*N+p]=(n>0 && pairs>=(end-start)/2);
    masks[(3+k)*N+p]=(strong[end-1]<65535 && hits>=3)?hits:0;
    return pick;
}
inline Byte mean8(unsigned x){
    // Match numpy.rint of an exact multiple of 1/8, including ties to even.
    return static_cast<Byte>((x+3+((x>>3)&1))>>3);
}
}

extern "C" __declspec(dllexport) int burst_evidence(
    const Byte* const* frames, std::size_t bytes, Word* med, std::size_t words,
    Byte* masks, std::size_t count) {
    if(!frames || !med || !masks || words!=3*N || count!=9*N || bytes!=7*N)return 1;
    for(int t=0;t<8;++t)if(!frames[t])return 2;
    for(std::size_t p=0;p<N;++p){
        std::array<int,8> q{}, strong{};
        unsigned sumL=0, sumR=0;
        for(int t=0;t<8;++t){
            const auto f=frames[t]+p*7;
            sumL+=f[2];sumR+=f[3];
            int v=f[4]+(f[5]<<8);
            const bool ok=v>0 && v<6144 && (f[6]&0x12)==2;
            q[t]=ok?v:-65536;
            strong[t]=ok && (f[6]&192)==192 ? v:65535;
        }
        masks[7*N+p]=mean8(sumL);
        masks[8*N+p]=mean8(sumR);
        Group sorted=strong;
        rank(sorted);
        vote<1,0,4>(sorted,q,strong,med,masks,p);
        vote<2,4,8>(sorted,q,strong,med,masks,p);
        merge(sorted);
        int pick=vote<0,0,8>(sorted,q,strong,med,masks,p);
        int u=0,v=0;
        for(int j=0;j<4;++j){
            u+=std::abs(strong[j]-pick)<=24;
            v+=std::abs(strong[j+4]-pick)<=24;
        }
        masks[6*N+p]=(pick<65535 && u>0 && v>0 && u+v>=3);
    }
    return 0;
}

extern "C" __declspec(dllexport) int calibrated_scan(
    const double* model, std::size_t fields, const Byte* img, std::size_t pixels,
    const double* x,const double* y,const double* a,std::size_t n,
    double* values,std::size_t m, Byte* valid,std::size_t k){
    if(!model || fields!=14 || pixels!=N || !img || !x || !y || !a || !values ||
       !valid || n!=m || n!=k || !n || n>16777216)return 1;
    // Keep the same order of operations as projecting onto the calibrated
    // rectified pair. Interpolate *intensity* on the OpenCV 1/32 px grid.
    for(std::size_t i=0;i<n;i++){
        double rx=x[i]*model[0]-y[i]*model[3]+model[6]-a[i]*model[13];
        double ry=x[i]*model[1]-y[i]*model[4]+model[7];
        double rz=x[i]*model[2]-y[i]*model[5]+model[8];
        if(!(rz>0.))return 2;
        float u=static_cast<float>(rx/rz*model[9]+model[11]);
        float v=static_cast<float>(ry/rz*model[10]+model[12]);
        valid[i]=(u>1.f && u<638.f && v>1.f && v<478.f);
        if(!(u>-1.f && u<640.f && v>-1.f && v<480.f)){
            values[i]=0.;continue;
        }
        int sx=_mm_cvtss_si32(_mm_set_ss(u*32.f));
        int sy=_mm_cvtss_si32(_mm_set_ss(v*32.f));
        int ix=(sx+32)/32-1, iy=(sy+32)/32-1;
        int fx=sx-ix*32, fy=sy-iy*32;
        auto at=[img](int a0,int b0)->int{
            if(a0<0||a0>=640||b0<0||b0>=480)return 0;
            return img[b0*640+a0];
        };
        int lo=(32-fx)*at(ix,iy)+fx*at(ix+1,iy);
        int hi=(32-fx)*at(ix,iy+1)+fx*at(ix+1,iy+1);
        values[i]=((32-fy)*lo+fy*hi+512)/1024;
    }
    return 0;
}

extern "C" __declspec(dllexport) int normal_terms(
    const double* rows, std::size_t n, std::size_t scalars,
    const double* p, std::size_t dims, double* result, std::size_t out){
    // rows: normalized x,y, measured d, band, tile number, area priority.
    constexpr int Cells=54*40;
    if(!rows || !p || !result || n==0 || n>N || n*6!=scalars || dims!=3 || out!=9)return 1;
    std::array<double,Cells> density{};
    std::fill(result,result+9,0.);
    auto score=[p](const double* a) -> double {
        const double d=(a[0]*p[0]+a[1]*p[1]+p[2]-a[2])/(2.5*a[3]);
        if(std::abs(d)>=1.)return 0.;
        return (1.-d*d)*(1.-d*d);
    };
    for(std::size_t i=0;i<n;++i){
        const double* a=rows+6*i;
        if(!(a[4]>=0. && a[4]<Cells))return 2;
        density[static_cast<int>(a[4])]+=score(a);
    }
    for(std::size_t i=0;i<n;++i){
        const double* a=rows+6*i;
        const double s=score(a);
        if(!s)continue;
        const double w=a[5]*s/std::max(12.,density[static_cast<int>(a[4])]);
        double wx=w*a[0], wy=w*a[1];
        result[0]+=wx*a[0];result[1]+=wx*a[1];result[2]+=wx;
        result[3]+=wy*a[1];result[4]+=wy;result[5]+=w;
        result[6]+=wx*a[2];result[7]+=wy*a[2];result[8]+=w*a[2];
    }
    return 0;
}

// Refine a ranked sequence of disparity lines using the same four inlier
// updates and duplicate tests as field_face.planes. Each observation is
// one occupied strip. Centering explicitly avoids a large, ill-conditioned
// normal equation and repeated construction of two-column SVDs.
namespace {
inline double quantile(const double* a, int n, double q) {
    double rank=q*(n-1);
    int i=static_cast<int>(rank);
    double f=rank-i;
    if (i>=n-1) return a[n-1];
    double diff=a[i+1]-a[i];
    return f<.5 ? a[i]+diff*f : a[i+1]-diff*(1.-f);
}
}

extern "C" __declspec(dllexport) int fit_walls(
    const double* obs,std::size_t n,std::size_t scalars,const double* seeds,
    std::size_t k,std::size_t size,double* output,std::size_t count){
    constexpr std::size_t Max=1024;
    if(!obs || n>Max || n<3 || scalars!=4*n || !seeds || k>Max*Max ||
        size!=4*k || !output || count!=43) return 1;
    std::size_t answers=0;
    std::array<double, Max> level, xs;
    auto distinct=[&](double m,double b) {
        for(std::size_t j=0;j<answers;++j){
            const double* w=output+1+6*j;
            if(150.*std::abs(w[0]-m)+std::abs(w[1]-b)<.65)return false;
        }
        return true;
    };
    for(std::size_t j=0;j<k && answers<7;++j){
        const double* seed=seeds+4*j;
        double m=seed[0],b=seed[1],h=seed[2];
        if (seed[3]<180.)break;
        if (!distinct(m,b))continue;
        bool ok=true;
        int r=0;
        for(int iter=0;iter<4;++iter){
            double lo=0.,hi=0.,sw=0.,mx=0.,my=0.,xx=0.,xy=0.;
            r=0;
            for(std::size_t i=0;i<n;++i){
                const auto a=obs+4*i;
                if (std::abs(m*a[0]+b-a[1])>=.30 || std::abs(std::log(a[2]/h))>=.32)continue;
                lo=r?std::min(lo,a[0]):a[0];
                hi=r?std::max(hi,a[0]):a[0];
                xs[r]=a[0];
                level[r++]=a[2];
                double w=a[3],dx=a[0]-mx,dy=a[1]-my;
                sw+=w;
                mx+=dx*(w/sw);
                my+=dy*(w/sw);
                xx+=w*dx*(a[0]-mx);
                xy+=w*dx*(a[1]-my);
            }
            if(r<3 || hi-lo<55. || !(xx>0.)){ok=false;break;}
            std::sort(level.begin(),level.begin()+r);
            h=.5*(level[(r-1)/2]+level[r/2]);
            m=xy/xx;
            b=my-m*mx;
        }
        if(!ok || !(b>0.) || !distinct(m,b))continue;
        double* solution=output+1+(answers++)*6;
        std::sort(xs.begin(),xs.begin()+r);
        solution[0]=m;
        solution[1]=b;
        solution[2]=quantile(xs.data(),r,.02);
        solution[3]=quantile(xs.data(),r,.98);
        solution[4]=h;
        solution[5]=seed[3];
    }
    output[0]=static_cast<double>(answers);
    return 0;
}
