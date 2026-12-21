// Read-only verification of FPGA Q6. One disparity hypothesis per pixel.
// No search or refinement: triangles, brightness, and fills never supply a q.
// The bits are individually inspectable; threshold tests use integers only.
#include <cstddef>
#include <cstdint>
namespace {
inline bool credible(unsigned q,unsigned c) noexcept {
    return q>0 && q<6144 && (c&18u)==2u;
}
inline bool textured(int a,int b,int ab,int sigma,int num,int den) noexcept{
    if(a<81*sigma*sigma || b<81*sigma*sigma || ab<=0)return false;
    return int64_t(ab)*ab*den*den>=int64_t(a)*b*num*num;
}
}
extern "C" __declspec(dllexport) int q6_bits(
    const uint8_t* l,const uint8_t* r,const uint16_t* q,const uint8_t* c,
    int w,int h,uint8_t* out,std::size_t bytes) noexcept {
    if(!l || !r || !q || !c || !out || w<8 || w>1280 || h<8 || h>720 ||
        std::size_t(w)*std::size_t(h)!=bytes)return -1;
    for(int i=0;i<w*h;++i)out[i]=0;
    // A complete 5x5 neighbourhood and both x samples must exist in both eyes.
    for(int y=2;y<h-2;++y)for(int x=2;x<w-2;++x){
        const int i=y*w+x,v=q[i];
        if(!credible(v,c[i]))continue;
        const int rx64=(x<<6)-v;
        if(rx64<128 || rx64>=((w-3)<<6))continue;
        const int t=rx64&63;
        const int ri=y*w+(rx64>>6);
        int pop=0,inner=0,fine=0;
        for(int a=-2;a<=2;++a)for(int b=-2;b<=2;++b){
            const int j=i+a*w+b;
            bool ok=credible(q[j],c[j]) && unsigned(int(q[j])-v+80)<=160u;
            pop+=ok;
            inner+=ok && (a>-2 && a<2 && b>-2 && b<2);
            fine+=ok && (c[j]&128);
        }
        out[i]=1u | ((c[i]&128) ? 8u:0u) | (fine>=2 ? 16u:0u);
        if(pop<11 || inner<5)continue;
        out[i]|=2u | ((pop>=18 && inner>=7) ? 4u:0u);
        // Nine independent luminance comparisons centred exactly at d=Q6/64.
        int s=0,u=0,vv=0,ss=0,uu=0;
        for(int a=-2;a<=2;a+=2)for(int b=-2;b<=2;b+=2){
            int p=i+a*w+b, z=ri+a*w+b;
            int L=l[p],R=(int(r[z])*(64-t)+int(r[z+1])*t+32)>>6;
            s+=L;u+=R;ss+=L*L;uu+=R*R;vv+=L*R;
        }
        const int m=9*ss-s*s,n=9*uu-u*u,cross=9*vv-s*u;
        if(textured(m,n,cross,2,2,3))out[i]|=32u;
        if(textured(m,n,cross,3,7,8))out[i]|=64u;
        if(m>=81*25 && n>=81*25)out[i]|=128u;
    }
    return 0;
}
