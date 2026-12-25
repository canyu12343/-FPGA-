// Independent E99 monitor. Input consists entirely of the seven bytes already
// received per physical pixel. No UART status, boxes, learned data or estimates
// from a previous image are used here. One invocation owns its entire workspace.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <memory>
#include <new>
#ifdef _WIN32
#define API extern "C" __declspec(dllexport)
#else
#define API extern "C"
#endif
namespace {
constexpr int W=640, H=480, N=W*H, ROW=7*W, WORDS=24+4*9;
using Byte=std::uint8_t;
using Word=std::uint16_t;
using Int=std::int64_t;
struct Work {
    Word q[N];
    Byte c[N], good[N], seed[N];
    int pending[N];
};
struct Rail {
    int median,spread;
    bool valid;
};
Rail rail(const Word *d,const Byte *c,int center) {
    int values[16]={},n=0;
    for (int x=center-30;x<=center+30;x+=4) {
        if ((c[x]&18)==2 && d[x]>=64 && d[x]<=6080) values[n++]=d[x];
    }
    if(n<6) return {0,0,false};
    // The upper median and floor((3*n-1)/4) cut are part of the port contract.
    for(int i=1;i<n;++i) {
        int v=values[i],j=i;
        for(;j && values[j-1]>v;--j) values[j]=values[j-1];
        values[j]=v;
    }
    return {values[n/2],values[(3*n-1)/4]-values[n/4],true};
}
struct Eye {
    int sum=0, clipped=0, run=0;
    bool hot[H]={}, pair[H]={};
    void step(int y, int v) {
        sum+=v;
        clipped+=v>=248;
        run=v>=248 ? run+1 : 0;
        if(run>=22) {
            hot[y]=true;
            if(y && hot[y-1]) pair[y-1]=true;
        }
    }
};
struct Region {
    int first=0, x0=W, y0=H, x1=-1, y1=-1, size=0;
    Int xsum=0, ysum=0, qsum=0;
    void add(int i, int d) {
        const int x=i%W, y=i/W;
        if(!size)first=x;
        ++size;
        x0=std::min(x0,x);x1=std::max(x1,x);
        y0=std::min(y0,y);y1=std::max(y1,y);
        xsum+=x;ysum+=y;qsum+=d;
    }
    bool accepted() const {
        return x0>158 && x1<482 && y0>8 && y1<471 &&
               x1-x0>=6 && y1-y0>=6 && size>=484;
    }
};
void label(Work &w,Int *res) {
    Region best[4];
    for(int start=0;start<N;++start) {
        if(!w.seed[start]) continue;
        Region r;
        int end=0;
        auto put=[&](int i) {
            if(w.seed[i]) {
                w.seed[i]=0;
                w.pending[end++]=i;
            }
        };
        put(start);
        for(int j=0;j<end;++j) {
            int i=w.pending[j];
            r.add(i,w.q[i]);
            // x in [9,631], y in [8,471] at seed generation. Border is zero.
            put(i-1);put(i+1);put(i-W);put(i+W);
        }
        ++res[0];
        res[1]+=r.size;
        if(!r.accepted()) continue;
        ++res[2];
        // Strict > keeps the first raster encounter on equal areas.
        for(auto &s:best) if(r.size>s.size) std::swap(r,s);
    }
    for(int i=0;i<4;i++) {
        const Region &r=best[i];
        if(!r.size) break;
        Int *p=res+24+9*i;
        p[0]=r.first;p[1]=r.x0;p[2]=r.y0;p[3]=r.x1;p[4]=r.y1;
        p[5]=r.size;p[6]=r.xsum;p[7]=r.ysum;p[8]=r.qsum;
    }
}
bool axis(const Work &w,int center,int d,int k) {
    if(!w.good[center-k] || !w.good[center+k])return false;
    const int a=w.q[center-k],b=w.q[center+k];
    return std::abs(a-d)<=128 && std::abs(b-d)<=128 && std::abs(a+b-2*d)<=32;
}
void candidates(Work &w,Int *res) {
    for(int y=0;y<H;++y) {
        const int off=y*W;
        const auto a=rail(w.q+off,w.c+off,128);
        const auto b=rail(w.q+off,w.c+off,512);
        const int spread=std::max(a.spread,b.spread);
        const bool supported=a.valid && b.valid && spread<=48 && std::abs(a.median-b.median)<=384;
        res[3]+=supported;
        bool previous=false;
        for(int x=0;x<W;++x) {
            const int i=off+x, v=w.q[i], conf=w.c[i];
            const bool active=y>=8 && y<472 && x<632 && v>=64 && v<=6080 &&
                              (conf&18)==2 && 64*(x-8)>=v;
            w.seed[i]=0;
            if(!supported) {
                w.seed[i]=active && conf>=128;
                continue;
            }
            const int margin=384*v-a.median*(512-x)-b.median*(x-128);
            const bool present=active && margin>=384*std::max(spread,4);
            if(previous && present) w.seed[i-1]=w.seed[i]=1;
            previous=present;
        }
    }
}
} // namespace

API int panel_regions(const Byte *raw,std::size_t bytes,int fb,Int *out,std::size_t count) {
    if(!raw || bytes!=N*7 || !out || count!=WORDS || fb<1 || fb>100000000) return -1;
    std::unique_ptr<Work> temp(new(std::nothrow) Work);
    if(!temp)return -2;
    Work &w=*temp;
    std::fill_n(out,WORDS,0);
    Eye left,right;
    int trusted=0,nearby[5]={},farther[5]={};
    const int lo=(fb+1199)/1200,hi=(fb+599)/600;
    for(int y=0;y<H;y++) {
        left.run=right.run=0;
        const Byte *src=raw+y*ROW;
        for(int x=0;x<W;x++,src+=7) {
            const int i=y*W+x,d=src[4]+256*src[5], c=src[6];
            if(d>=6144 && d!=65535) return -3;
            w.q[i]=Word(d);w.c[i]=Byte(c);
            w.good[i]=d>0 && d<6144 && (c&82)==66;
            if(d>0 && d<6144 && (c&18)==2) {
                ++trusted;
                nearby[x/128]+=d>=hi;
                farther[x/128]+=d>=lo;
            }
            if(y>=48 && y<432 && x>=64 && x<576) {
                left.step(y,src[0]);right.step(y,src[1]);
            }
        }
    }
    for(int y=0;y<H;y++) for(int x=0;x<W;x++) {
        const int i=y*W+x,d=w.q[i];
        bool accepted=false;
        if(w.good[i] && y>=4 && y<H-4 && x>=4 && x<W-4) {
            const int hits=axis(w,i,d,4)+axis(w,i,d,4*W)+axis(w,i,d,4*W-4)+axis(w,i,d,4*W+4);
            accepted=hits>=2;
        }
        if(accepted!=bool(w.c[i]&1))return -4;
        out[4]+=accepted;
    }
    for(int k=0;k<5;k++) {
        out[6+k]=nearby[k]>=24 ? 2 : farther[k]>=24 ? 1 : 0;
        out[5]=std::max(out[5],out[6+k]);
    }
    if(trusted<4096 && out[5]!=2)out[5]=3;
    out[11]=left.sum;out[12]=right.sum;
    out[13]=left.clipped;out[14]=right.clipped;
    for(int y=48;y<431;y++)if(left.pair[y]) {
        for(int r=y-5;r<=y+5;r++) if(right.pair[r])out[15]=1;
    }
    candidates(w,out);
    label(w,out);
    return 0;
}
