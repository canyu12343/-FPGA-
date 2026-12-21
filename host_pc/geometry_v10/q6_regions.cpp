// Sample one fixed hardware correspondence per four-by-four cell.
// This function can only veto selection. No disparity search or reassignment.
#include <cstdint>
#include <cstddef>
#include <algorithm>
#include <cstring>
#include <emmintrin.h>
namespace {
constexpr int S=324;
inline bool good(unsigned q,unsigned c) noexcept{
    return (q-1u<6143u) & ((c&18u)==2u);
}
inline bool near(int a,int b) noexcept{
    return (unsigned(a-b+64)<=128u);
}
inline bool similar(int a,int b,unsigned c) noexcept{
    return good(b,c)&near(a,b);
}
inline bool ncc(int s,int t,int u,int num,int denom) noexcept{
    // For N=49, N^2*(255^2)/4 < 4e7 for either variance term.
    // Therefore even 8^2 times the squared covariance fits int64_t.
    return u>0 && int64_t(u)*u*denom*denom>=int64_t(s)*t*num*num;
}
// Win64 baseline SSE2. Each lane looks up its own centre q; the
// four nearby anchors are witnesses, never candidate disparities.
using Vec=__m128i;
inline Vec load8(const uint16_t *p) noexcept{
    return _mm_loadu_si128(reinterpret_cast<const Vec*>(p));
}
inline Vec load_bytes(const uint8_t *p) noexcept{
    return _mm_unpacklo_epi8(_mm_loadl_epi64(reinterpret_cast<const Vec*>(p)),_mm_setzero_si128());
}
inline Vec is_valid(Vec q,Vec c) noexcept{
    Vec a=_mm_and_si128(_mm_cmpgt_epi16(q,_mm_setzero_si128()),_mm_cmpgt_epi16(_mm_set1_epi16(6144),q));
    return _mm_and_si128(a,_mm_cmpeq_epi16(_mm_and_si128(c,_mm_set1_epi16(18)),_mm_set1_epi16(2)));
}
inline Vec within(Vec q,Vec p) noexcept{
    const Vec d=_mm_sub_epi16(p,q);
    return _mm_and_si128(_mm_cmpgt_epi16(_mm_set1_epi16(65),d),_mm_cmpgt_epi16(d,_mm_set1_epi16(-65)));
}
inline Vec neighbour(Vec v,const uint16_t *q,const uint8_t *c,int i) noexcept{
    const Vec p=load8(q+i);
    return _mm_and_si128(is_valid(p,load_bytes(c+i)),within(v,p));
}
inline Vec lookup_grid(Vec v,const uint16_t *p) noexcept{
    // x starts at 2 mod 8. Repeat each of the first two 16-bit entries 4 times.
    uint32_t pair;
    std::memcpy(&pair,p,sizeof(pair));
    const Vec g=_mm_cvtsi32_si128(int(pair));
    const Vec q2=_mm_unpacklo_epi16(g,g);
    const Vec g4=_mm_unpacklo_epi16(q2,q2);
    const Vec match=_mm_and_si128(_mm_cmpgt_epi16(g4,_mm_setzero_si128()),
                     within(v,_mm_and_si128(g4,_mm_set1_epi16(8191))));
    return _mm_and_si128(match,_mm_add_epi16(_mm_set1_epi16(1),
        _mm_and_si128(_mm_srli_epi16(g4,11),_mm_set1_epi16(8))));
}
inline void vote8(int x,int y,int w,const uint16_t *q,const uint8_t *c,uint8_t *bits,const uint16_t *grid) noexcept{
    const int i=y*w+x;
    const Vec v=load8(q+i);
    const Vec centre=is_valid(v,load_bytes(c+i));
    if(!_mm_movemask_epi8(centre))return;
    const int k=((y+2)>>2)*S+((x+2)>>2);
    Vec vote=_mm_add_epi16(_mm_add_epi16(lookup_grid(v,grid+k),lookup_grid(v,grid+k+1)),
                           _mm_add_epi16(lookup_grid(v,grid+k+S),lookup_grid(v,grid+k+S+1)));
    const Vec left_right=_mm_add_epi16(neighbour(v,q,c,i-1),neighbour(v,q,c,i+1));
    const Vec up_down=_mm_add_epi16(neighbour(v,q,c,i-w),neighbour(v,q,c,i+w));
    const Vec pop=_mm_sub_epi16(_mm_setzero_si128(),_mm_add_epi16(left_right,up_down));
    const Vec n=_mm_slli_epi16(_mm_min_epi16(pop,_mm_set1_epi16(3)),6);
    vote=_mm_and_si128(centre,_mm_or_si128(vote,n));
    if(x<96){
        const Vec limit=_mm_add_epi16(_mm_set1_epi16(short(x<<6)),_mm_set_epi16(448,384,320,256,192,128,64,0));
        vote=_mm_andnot_si128(_mm_cmpgt_epi16(v,limit),vote);
    }
    _mm_storel_epi64(reinterpret_cast<Vec*>(bits+i),_mm_packus_epi16(vote,vote));
}
}
extern "C" __declspec(dllexport) int cell_bits(
    const uint8_t *l,const uint8_t *r,const uint16_t *q,const uint8_t *c,
    int w,int h,uint8_t *bits,std::size_t bytes,int scalar) noexcept {
    if(!l || !r || !q || !c || !bits || w<16 || w>1280 || h<16 || h>720 ||
       std::size_t(w)*std::size_t(h)!=bytes)return -1;
    // Alternatives are marked by flags. The original centre q remains unchanged.
    uint16_t grid[S*184]={};
    for(int y=6;y<h-6;y+=4)for(int x=6;x<w-6;x+=4){
        const int i=y*w+x;
        const int v=q[i],rx=(x<<6)-v;
        if(!good(v,c[i]) || rx<(6<<6) || rx>=((w-7)<<6))continue;
        const int frac=rx&63;
        int agree=0,lu=0,lv=0,uu=0,vv=0,uv=0;
        for(int a=-6;a<=6;a+=2){
            const int t=i+a*w;
            const int j=(y+a)*w+(rx>>6);
            for(int b=-6;b<=6;b+=2){
                const int A=l[t+b];
                const int B=(int(r[j+b])*(64-frac)+int(r[j+b+1])*frac+32)>>6;
                agree+=similar(v,q[t+b],c[t+b]);
                lu+=A;lv+=B;uu+=A*A;vv+=B*B;uv+=A*B;
            }
        }
        const int m=49*uu-lu*lu,n=49*vv-lv*lv,cs=49*uv-lu*lv;
        const int variance=std::min(m,n);
        // Standard deviation >= 2 with strong or >= 1.25 with broader support.
        const bool strong=agree>=14 && variance>=9604 && ncc(m,n,cs,5,8);
        const bool soft=agree>=25 && variance>=3752 && ncc(m,n,cs,3,8);
        const bool wide=agree>=39 && variance>=3752 && ncc(m,n,cs,1,8);
        if(strong || soft || wide)
            grid[(y/4+1)*S+x/4+1]=uint16_t(v+(strong?0x4000:0x2000));
    }
    std::fill_n(bits,bytes,uint8_t(0));
    for(int y=1;y<h-1;++y){
        const int row=((y+2)>>2)*S;
        int x=1;
        while(x<w-1){
            if(!scalar && x>=2 && x+8<w){
                vote8(x,y,w,q,c,bits,grid);
                x+=8;
                continue;
            }
            const int i=y*w+x,v=q[i];
            if(!good(v,c[i]) || v>(x<<6)){++x;continue;}
            const int k=row+((x+2)>>2);
            int vote=0,strong=0;
            for(int a=0;a<2;++a)for(int b=0;b<2;++b){
                const unsigned p=grid[k+a*S+b];
                const int flag=near(v,p&8191u)&(p!=0);
                vote+=flag;
                strong+=flag&int(p>>14);
            }
            const int n=similar(v,q[i-w],c[i-w])+similar(v,q[i+w],c[i+w])+
                        similar(v,q[i-1],c[i-1])+similar(v,q[i+1],c[i+1]);
            bits[i]=uint8_t(vote|(strong<<3)|(std::min(n,3)<<6));
            ++x;
        }
    }
    return 0;
}
