// Batched intensity probes and grouping of native samples. No camera I/O.
// The projector follows optics/rays.cpp exactly, including the invalid halo.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <emmintrin.h>

namespace {
using byte=std::uint8_t;
using size=std::size_t;
constexpr size pixels=640*480;

inline int intensity(const byte* img,float u,float v) {
    if (!(u>-1.f && u<640.f && v>-1.f && v<480.f)) return 0;
    const int sx=_mm_cvtss_si32(_mm_set_ss(u*32.f)), sy=_mm_cvtss_si32(_mm_set_ss(v*32.f));
    const int ix=(sx+32)/32-1, iy=(sy+32)/32-1;
    const int fx=sx-ix*32, fy=sy-iy*32;
    if (unsigned(ix)<639 && unsigned(iy)<479) {
        const byte* a=img+640*iy+ix;
        const int lo=(32-fx)*a[0]+fx*a[1], hi=(32-fx)*a[640]+fx*a[641];
        return ((32-fy)*lo+fy*hi+512)/1024;
    }
    auto at=[img](int x,int y) {
        return unsigned(x)<640 && unsigned(y)<480 ? int(img[y*640+x]) : 0;
    };
    const int lo=(32-fx)*at(ix,iy)+fx*at(ix+1,iy);
    const int hi=(32-fx)*at(ix,iy+1)+fx*at(ix+1,iy+1);
    return ((32-fy)*lo+fy*hi+512)/1024;
}

struct Pair { int left, right; bool inside_left, inside_right; };
inline bool project(const double* model, const byte* l, const byte* r,
                    double x, double y, double a, Pair& result) {
    const double rx=x*model[0]-y*model[3]+model[6];
    const double ry=x*model[1]-y*model[4]+model[7];
    const double rz=x*model[2]-y*model[5]+model[8];
    if (!(rz>0.)) return false;
    // The two eyes differ only by the horizontal correction and principal point.
    const float v=float(ry/rz*model[10]+model[12]);
    const float u0=float((rx-a*model[13])/rz*model[9]+model[11]);
    const float u1=float((rx-a*model[27])/rz*model[9]+model[25]);
    const bool inside=v>1.f && v<478.f;
    result={intensity(l,u0,v),intensity(r,u1,v),
            inside && u0>1.f && u0<638.f,inside && u1>1.f && u1<638.f};
    return true;
}

inline double middle(double* begin, double* end) {
    const size n=size(end-begin);
    auto center=begin+n/2;
    std::nth_element(begin,center,end);
    if (n&1u) return 0.+*center;
    return (0.+*std::max_element(begin,center)+*center)*.5;
}
}

// A leading or trailing dimension can be singleton, but pointers must be
// contiguous after any materialization at the ABI boundary.
extern "C" __declspec(dllexport) int stereo_delta(
        const double* model, size fields, const byte* l, size nl, const byte* r, size nr,
        const double* x, size nx, const double* y, size ny, const double* a, size na,
        double offset, size width, double* result, size count) {
    if (!model || fields!=28 || !l || !r || nl!=pixels || nr!=pixels ||
        !x || !y || !a || !result || !width || !ny || ny%width || ny>16777216 ||
        count!=2*ny || (nx!=width && nx!=ny) || (na!=width && na!=ny)) return 1;
    for (size i=0; i<14; ++i) {
        if (i!=11 && i!=13 && model[i]!=model[14+i]) return 1;
    }
    for (size b=0; b<ny; b+=width) {
        const double* xb=x+(nx==ny ? b : 0);
        const double* ab=a+(na==ny ? b : 0);
        for (size j=0; j<width; ++j) {
            Pair p{},q{};
            if (!project(model,l,r,xb[j],y[b+j]+offset,ab[j],p) ||
                !project(model,l,r,xb[j],y[b+j]-offset,ab[j],q)) return 2;
            result[b+j]=double(p.left-q.left)*(p.inside_left && q.inside_left);
            result[ny+b+j]=double(p.right-q.right)*(p.inside_right && q.inside_right);
        }
    }
    return 0;
}

// The two vertical scans in field_edges.vertical (61 rows) and
// uprights.transitions (51). Interpolated intensities are integer valued.
// For odd sample counts, the sign of the median is the majority of the
// strictly positive or strictly negative differences, zero otherwise.
extern "C" __declspec(dllexport) int stereo_columns(
        const double* model, size fields, const byte* l, size nl, const byte* r, size nr,
        const double* x, size width, const double* y, size ny, const double* a, size na,
        double level, double* result, size count) {
    const bool vertical=na==1;
    const size rows=vertical ? 61 : 51, step=vertical ? 8 : 4;
    if (!model || fields!=28 || !l || !r || nl!=pixels || nr!=pixels ||
        !x || !y || !a || !result || !(level>0.) || width<=step || width>=32767 ||
        ny!=(vertical ? rows : rows*width) || (!vertical && na!=width) ||
        count!=6*(width-step)) return 1;
    for (size i=0; i<14; ++i) {
        if (i!=11 && i!=13 && model[i]!=model[14+i]) return 1;
    }
    // Keep only the preceding eight columns. The full VGA inputs remain
    // separate, original rectified image buffers.
    Pair ring[9][61];
    for (size j=0; j<width; ++j) {
        Pair* current=ring[j%9];
        for (size i=0; i<rows; ++i)
            if (!project(model,l,r,x[j],y[vertical ? i : i*width+j],a[vertical ? 0 : j],
                         current[i])) return 2;
        if (j<step) continue;
        const Pair *prev=ring[(j-step)%9], *center=ring[(j-step/2)%9];
        const Pair *lo=ring[(j-step+2)%9], *hi=ring[(j-2)%9];
        for (int eye=0; eye<2; ++eye) {
            auto intensity_at=[eye](const Pair& p){ return eye ? p.right : p.left; };
            auto inside=[eye](const Pair& p){ return eye ? p.inside_right : p.inside_left; };
            int delta[61], value[61];
            size pos=0,neg=0;
            for (size i=0; i<rows; ++i) {
                delta[i]=intensity_at(current[i])-intensity_at(prev[i]);
                pos+=delta[i]>0; neg+=delta[i]<0;
            }
            const int polarity=pos>rows/2 ? 1 : neg>rows/2 ? -1 : 0;
            double sum=0.;
            size positive=0;
            if (vertical) {
                for (size i=0; i<rows; ++i) {
                    sum+=delta[i]*polarity>level && inside(center[i]);
                    value[i]=std::max(0,(intensity_at(hi[i])-intensity_at(lo[i]))*polarity);
                    positive+=value[i]>0;
                }
            } else {
                for (size i=0; i<rows; ++i) {
                    value[i]=inside(current[i]) && inside(prev[i]) ?
                             std::max(delta[i]*polarity,0) : 0;
                    positive+=value[i]>0;
                    sum+=std::min(1.,value[i]/level);
                }
            }
            // Keep the original sequential axis-0 reduction. Never sum
            // integer steps before division in the 51-row energy pass.
            double median=0.;
            if (positive>rows/2) {
                std::nth_element(value,value+rows/2,value+rows);
                median=vertical ? value[rows/2] : std::min(1.,value[rows/2]/level);
            }
            const size stride=width-step;
            double* out=result+3*eye*stride+j-step;
            out[0]=polarity;
            out[stride]=sum/rows;
            out[2*stride]=median;
        }
    }
    return 0;
}

// Use the exact native pixels retained by field_lid.observations, preserving
// empty strips and the ordering of negative and positive 5-pixel bins.
extern "C" __declspec(dllexport) int stereo_strips(
        const double* x, size n, const double* a, size na,
        const std::int64_t* key, size nk, size minimum,
        double* scratch, size nw, double* out, size no) {
    constexpr int half=4096, bins=half*2;
    if (!x || n>pixels || !a || na!=n || !key || nk!=n || !minimum ||
        !scratch || nw!=2*n || !out || no<2*size(bins)) return -1;
    int slots[bins+1]{};
    int lo=bins, hi=-1;
    for (size i=0; i<n; ++i) {
        if (key[i]<-half || key[i]>=half ||
            !std::isfinite(x[i]) || !std::isfinite(a[i])) return -1;
        int bin=int(key[i])+half;
        ++slots[bin+1];
        lo=std::min(lo,bin);
        hi=std::max(hi,bin);
    }
    if (lo>hi) return 0;
    for (int j=lo+1; j<=hi+1; ++j) slots[j]+=slots[j-1];
    for (size i=0; i<n; ++i) {
        int j=slots[key[i]+half]++;
        scratch[j]=x[i]; scratch[n+j]=a[i];
    }
    int count=0, start=0;
    for (int j=lo; j<=hi; ++j) {
        int stop=slots[j];
        if (size(stop-start)>=minimum) {
            out[2*count]=middle(scratch+start,scratch+stop);
            out[2*count+1]=middle(scratch+n+start,scratch+n+stop);
            ++count;
        }
        start=stop;
    }
    return count;
}

// Replace bincount and two scatter reductions, leaving all grid selection
// and morphology unchanged. Every elevation comes from one native sample.
extern "C" __declspec(dllexport) int stereo_stack(
        const std::int64_t* key, size n, const double* rise, size nr,
        float* acc, size na, float* lo, size nl, float* hi, size nh) {
    if (!key || n>pixels || !rise || nr!=n || !acc || !lo || !hi ||
        na!=720*384 || na!=nl || na!=nh) return 1;
    for (size i=0; i<n; ++i) {
        if (key[i]<0 || size(key[i])>=na || !std::isfinite(rise[i])) return 1;
        const size j=size(key[i]);
        const float v=float(rise[i]);
        acc[j]+=1.f;
        lo[j]=std::min(lo[j],v);
        hi[j]=std::max(hi[j],v);
    }
    return 0;
}

// Two polarities of a 49-point intensity scan. The final weighted position
// and normalization stay in NumPy so the reductions keep their original order.
extern "C" __declspec(dllexport) int stereo_offsets(
        const double* model, size fields, const byte* image, size np,
        const double* x, size n, const double* y, size ny, const double* a, size na,
        const double* offsets, size nt, const double* gaussian, size ng,
        const double* settings, size nk, double* weights, size nw, byte* flags, size nf) {
    if (!model || fields!=14 || !image || np!=pixels || !x || !y || !a ||
        !n || n>=32767 || ny!=n || na!=n || !offsets || nt!=49 || !gaussian || ng!=43 ||
        !settings || nk!=4 || !weights || nw!=ng*n || !flags || nf!=2*n) return 1;
    for (size i=0; i<n; ++i) {
        int values[49];
        bool inside=true;
        for (size j=0; j<nt; ++j) {
            const double v=y[i]+offsets[j];
            const double rx=x[i]*model[0]-v*model[3]+model[6]-a[i]*model[13];
            const double ry=x[i]*model[1]-v*model[4]+model[7];
            const double rz=x[i]*model[2]-v*model[5]+model[8];
            if (!(rz>0.)) return 2;
            const float u=float(rx/rz*model[9]+model[11]);
            const float row=float(ry/rz*model[10]+model[12]);
            inside&=(u>1.f && u<638.f && row>1.f && row<478.f);
            values[j]=intensity(image,u,row);
        }
        int delta[43];
        double best[2]{};
        size index[2]{};
        for (size j=0; j<ng; ++j) {
            delta[j]=values[j+6]-values[j];
            const int s=delta[j]>0;
            const double energy=std::abs(delta[j])*gaussian[j];
            if (energy>best[s]) {
                best[s]=energy;
                index[s]=j;
            }
        }
        double accepted[2]{};
        for (int s=0; s<2; ++s)
            if (inside && std::abs(offsets[index[s]+3])<settings[0] && best[s]>settings[1])
                accepted[s]=best[s];
        const int s=accepted[1]>accepted[0];
        flags[i]=byte(s);
        flags[i+n]=byte(accepted[0]+accepted[1]>0.);
        const double peak=offsets[index[s]+3];
        const double level=settings[2]*best[s];
        for (size j=0; j<ng; ++j) {
            const double v=std::max(0.,(s ? delta[j] : -delta[j])-level);
            weights[i*ng+j]=std::abs(offsets[j+3]-peak)<settings[3] ? v*v : 0.;
        }
    }
    return 0;
}
