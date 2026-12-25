// Diagnostic only. Every received luma is checked against the ORIGINAL
// camera bytes and the fixed signed Q4 nodes. No disparity is computed.
#include <cstdint>
#include <cstddef>

extern "C" __declspec(dllexport) int verify_osc9_rows(
        const uint8_t *buf, std::size_t bytes,
        const int16_t *nodes, std::size_t count) noexcept {
    constexpr int width=640,height=480;
    if(!buf || !nodes || bytes!=width*height*7 || count!=41*31*4)return -1;
    for(int by=0;by<=30;++by)for(int bx=0;bx<=40;++bx){
        auto *p=nodes+4*(by*41+bx);
        if(p[0]!=bx*256 || p[1]!=by*256 || p[2]!=bx*256 ||
           p[3]<p[1]-64 || p[3]>p[1]+64)return -2;
    }
    int diff=0;
    for(int y=0;y<height;++y){
        const int b=y&15;
        const auto *row=nodes+4*(y>>4)*41;
        for(int x=0;x<width;++x){
            const int a=x&15;
            const auto *p=row+4*(x>>4)+3;
            const int top=p[0]*(16-a)+p[4]*a;
            const int bottom=p[164]*(16-a)+p[168]*a;
            const int v=(top*(16-b)+bottom*b+128);
            const auto *q=buf+7*(width*y+x);
            const unsigned left=(x<639 && y<479) ? q[0] : 0;
            unsigned right=0;
            if(v>=0 && x<639 && v<479*4096){
                const unsigned offset=unsigned(v)/256;
                const unsigned j=offset/16;
                const unsigned t=offset&15;
                const auto *r=buf+7*(width*j+x)+1;
                right=(r[0]*(16-t)+r[7*width]*t+8)/16;
            }
            diff+=(left!=q[2])+(right!=q[3]);
        }
    }
    return diff;
}
