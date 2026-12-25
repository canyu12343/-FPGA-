// OSR1 640x480 only. Decompress deterministic luma, never Q6 or confidence.
// The recorded hardware CRC is checked over the *original* 56-bit tuples.
// Inputs and outputs are disjoint caller-owned, exact-size buffers.
#include <cstdint>
#include <cstddef>
extern "C" __declspec(dllexport) int osr1_unpack(
        const std::uint8_t *src, std::size_t n,
        const std::int16_t *grid, std::size_t words,
        std::uint8_t *target, std::size_t cap) noexcept {
    using U=unsigned;
    constexpr U W=640,H=480,N=W*H;
    if(!src || !grid || !target || n!=N/4*21 || words!=41*31*4 || cap!=N*7) return -1;
    for(int y=0;y<=30;y++)for(int x=0;x<=40;x++){
        const auto a=grid+4*(y*41+x);
        if(a[0]!=256*x||a[2]!=256*x||a[1]!=256*y||
            a[3]<a[1]-64||a[3]>a[1]+64)return -2;
    }
    for(U i=0;i<N;i+=4){
        auto p=src+(i/4)*21;
        for(U k=0;k<4;k++,p+=5){
            auto v=target+(i+k)*7;
            v[0]=p[0];v[1]=p[1];
            v[4]=p[2];v[5]=p[3];v[6]=p[4];
        }
    }
    int bad=0;
    for(int y=0;y<int(H);y++){
        const int t=y%16;
        for(int x=0;x<int(W);x++){
            const int s=x%16;
            const auto a=grid+4*(41*(y/16)+x/16)+3;
            // Bilinear displacement around identity in Q4, rounded
            // once *after* two linear combinations. Negative -> black.
            const int u=a[0]*(16-t)+a[164]*t;
            const int v=a[4]*(16-t)+a[168]*t;
            const int m=u*(16-s)+v*s+128;
            const U ix=y*W+x;
            auto out=target+ix*7;
            const bool in_col=x<int(W)-1;
            out[2]=(in_col && y<int(H)-1)?out[0]:0;
            out[3]=0;
            if(in_col && m>=0 && m<4096*(int(H)-1)){
                const U k=U(m)/256, row=k>>4, f=k&15;
                const auto z=target+7*(W*row+x);
                out[3]=std::uint8_t((z[1]*(16-f)+z[1+7*W]*f+8)>>4);
            }
            if((ix&3)==3 && src[(ix/4)*21+20]!=out[3])bad++;
        }
    }
    return bad;
}
