// Offline study of information already inside the PG200 11x11 correlator.
// Fixed integer locations only. Never compute a replacement disparity map.
// Validate the log-domain optimum of every refined sample before comparing
// pressure on the central subset. All input data are simulated RTL exposures.
#include <algorithm>
#include <cstdint>
#include <cstdlib>

namespace {
constexpr int w=640, h=480;
constexpr int floor_t=-566484;
inline int lg(int x,const int32_t* rom) {
    unsigned e=31u-__builtin_clz(static_cast<unsigned>(x));
    unsigned m=(static_cast<unsigned>(x)<<(30u-e))>>14;
    unsigned i=(m>>8)&255u;
    return (e<<16)+rom[i]+(((rom[i+1]-rom[i])*(m&255u)+128u)>>8);
}

struct Moments {
    int l=0, r=0, a=0, b=0, c=0;
    inline void add(int x,int y){
        l+=x; r+=y; a+=x*x; b+=y*y; c+=x*y;
    }
    inline void finish(int n){
        a=n*a-l*l; b=n*b-r*r; c=n*c-l*r;
    }
    inline int log_corr(const int32_t* rom) const {
        return std::min({a,b,c})<=0 ? floor_t :
            std::max(floor_t,2*lg(c,rom)-lg(a,rom)-lg(b,rom));
    }
    // 2*C/(A+B) measures similarity of zero-mean signals, including contrast.
    inline bool similar(int num,int den) const {
        return c>0 && 2LL*den*c>=static_cast<long long>(num)*(a+b);
    }
};

int probe(const uint8_t *l,const uint8_t *r,int pos,int d,int q,bool peak,
          const int32_t* rom,int &mask) {
    if(d<=0 || d>=96 || pos%w<=d+5 || pos%w>=w-6 ||
       pos/w<5 || pos/w>=h-5)return 1;
    Moments all[3],core;
    for(int v=-5;v<=5;v++){
        const uint8_t *a=l+pos+v*w, *b=r+pos+v*w-d;
        for(int u=-5;u<=5;u++) {
            all[0].add(a[u],b[u+1]);
            all[1].add(a[u],b[u]);
            all[2].add(a[u],b[u-1]);
        }
        if(std::abs(v)<=2)
            for(int u=-2;u<=2;u++)core.add(a[u],b[u]);
    }
    for(auto &a:all)a.finish(121);
    core.finish(25);
    const auto &full=all[1];
    int lo=all[0].log_corr(rom), mid=full.log_corr(rom), hi=all[2].log_corr(rom);
    int den=2*mid-lo-hi, dif=hi-lo;
    bool refined=mid>=lo && mid>=hi && den>1891;
    if(mid< -81460 || peak!=refined)return 2;
    if(peak) {
        int n=64*dif+den;
        int inc=n<0 ? -((-n+2*den-1)/(2*den)) : n/(2*den);
        if(q!=d*64+inc)return 3;
    }
    // Consecutive candidates are one pixel apart. Relative to uncertainty
    // from residual energy, curvature tests the observability of horizontal
    // translation. The second patch is testing support, not choosing d.
    bool contrast=std::min(full.a,full.b)>=121*121*4*4;
    bool local=core.similar(1,2);
    bool inside=core.similar(3,4);
    bool coherent=std::abs(25*(full.l-full.r)-121*(core.l-core.r))<=25*121*12;
    bool strength=full.similar(7,8);
    bool sharp=den>std::max(1891,-mid);
    bool low_noise=mid>=-19924;
    bool medium=full.similar(3,4);
    bool grain=std::min(core.a,core.b)>=25*25*3*3;
    mask=(1<<1) | (peak<<2) | (low_noise<<3) | (strength<<4) |
         ((medium&&local)<<5) | ((contrast&&local&&coherent)<<6) |
         ((peak&&sharp)<<7) | ((strength&&inside&&grain)<<8) |
         ((peak&&strength&&coherent)<<9) |
         ((low_noise||(sharp&&local))<<10) |
         ((contrast&&coherent&&medium)<<11) |
         ((strength&&coherent&&(local||!grain))<<12) |
         ((peak&&sharp&&contrast&&coherent&&(local||!grain))<<13) |
         ((peak&&local&&coherent)<<14) | (coherent<<15);
    return 0;
}
}

extern "C" __declspec(dllexport) int coverage_v11(
    const uint8_t *l,const uint8_t *r,const uint16_t *q,const uint8_t *c,
    const int32_t *rom,uint16_t *out,int32_t *counts,int n) {
    if(n!=w*h || !l || !r || !q || !c || !rom || !out || !counts)return -1;
    for (int i=0;i<n;i++){
        bool ok=q[i]>0 && q[i]<6144 && (c[i]&0x12)==2;
        out[i]=ok;
        if(!(c[i]&64)) {
            if(c[i]&128)return -2;
            continue;
        }
        int flags=0;
        int d=(q[i]+32)>>6;
        int result=probe(l,r,i,d,q[i],(c[i]&128)!=0,rom,flags);
        if(result && (c[i]&128) && (q[i]&63)==32){
            // A refined -/+ 0.5 px can lie on the rounding boundary.
            result=probe(l,r,i,d-1,q[i],true,rom,flags);
            if(!result)counts[4]++;
        }
        else if(!result && (c[i]&128) && (q[i]&63)==32){
            int second=0;
            // On a quantized plateau both adjacent centres may agree.
            if(!probe(l,r,i,d-1,q[i],true,rom,second)){
                counts[5]++;
                if(second!=flags)counts[6]++;
            }
        }
        counts[result]++;
        if(ok && !result)out[i]|=flags;
    }
    return 0;
}
