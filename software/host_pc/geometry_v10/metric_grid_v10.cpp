// Re-evaluate every Q12.4 grid and grayscale interpolation on each physical
// OSC9 frame. No photometric search and no host disparity replacement.
#include <cstdint>
#include <cstddef>
namespace {
constexpr int width = 640, height = 480, stride = 7;
int project(const int16_t* p, int x, int y) {
    const int high = p[0]*(16-x) + p[4]*x;
    const int low  = p[164]*(16-x) + p[168]*x;
    const int s = high*(16-y) + low*y + 128;
    return s<0 ? -1 : (s>>8);
}
int luma(const uint8_t* raw, int u, int v) {
    if (u<0 || v<0 || u>=16*(width-1) || v>=16*(height-1)) return 0;
    const auto* p = raw+stride*((v>>4)*width+(u>>4));
    int a = u&15, b = v&15;
    int hi = p[0]*(16-a)+p[stride]*a;
    int lo = p[stride*width]*(16-a)+p[stride*(width+1)]*a;
    return (hi*(16-b)+lo*b+128)>>8;
}
}
extern "C" __declspec(dllexport) int verify_metric_pair(
        const uint8_t* buf, std::size_t bytes,const int16_t* grid,std::size_t n) noexcept {
    if(!buf || bytes!=width*height*stride || !grid || n!=31*41*4) return -1;
    int errors=0;
    for(int y=0;y<height;y++){
        auto* row = grid+4*(y>>4)*41;
        for (int x=0;x<width;x++){
            const auto* pixel=buf+(y*width+x)*stride;
            for (int e=0;e<2;e++) {
                auto* p=row+4*(x>>4)+2*e;
                int u=project(p,x&15,y&15),v=project(p+1,x&15,y&15);
                errors+=(pixel[2+e]!=luma(buf+e,u,v));
            }
        }
    }
    return errors;
}
