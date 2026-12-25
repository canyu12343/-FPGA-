// Exact OSC9 VGA remap verifier. Cache only the integer calibration geometry.
// No disparity matching, image buffer, camera state or tolerance here.
#include <cstddef>
#include <cstdint>
namespace {
constexpr int w=640,h=480,n=w*h,stride=7;
constexpr uint32_t outside=0xffffffffu;
inline int interpolate(const int16_t *v,int ax,int ay) {
    int first=int(v[0])*(16-ax)+int(v[4])*ax;
    int last=int(v[164])*(16-ax)+int(v[168])*ax;
    int sum=first*(16-ay)+last*ay+128;
    return sum<0 ? -1 : sum>>8;
}
inline unsigned eval(const uint8_t* eye,uint32_t m) {
    if(m==outside)return 0;
    unsigned i=m>>8;
    // Reject a corrupt plan before forming any pointer.
    if(i>=unsigned(n-w-1))return 256;
    auto p=eye+stride*i;
    int x=int(m&15u), y=int((m>>4)&15u);
    int a=16*p[0]+x*(int(p[stride])-p[0]);
    int b=16*p[stride*w]+x*(int(p[stride*(w+1)])-p[stride*w]);
    return unsigned((a*(16-y)+b*y+128)>>8);
}
}

extern "C" __declspec(dllexport) int build_plan(const int16_t *grid,std::size_t count,
                  uint32_t *out,std::size_t size) noexcept {
    if(!grid || count!=31*41*4 || !out || size!=2*n)return -1;
    for(int y=0;y<h;++y)for(int x=0;x<w;++x)for(int eye=0;eye<2;++eye){
        const auto cell=grid+4*((y>>4)*41+(x>>4))+2*eye;
        int u=interpolate(cell,x&15,y&15);
        int v=interpolate(cell+1,x&15,y&15);
        uint32_t value=outside;
        if(u>=0&&v>=0&&u<16*(w-1)&&v<16*(h-1)){
            unsigned i=unsigned(w*(v>>4)+(u>>4));
            value=(i<<8)|(unsigned(v&15)<<4)|unsigned(u&15);
        }
        *out++=value;
    }
    return 0;
}

extern "C" __declspec(dllexport) int validate_rectified(const uint8_t* data,std::size_t bytes,
                  const uint32_t* plan,std::size_t size) noexcept {
    if(!data || bytes!=n*stride || !plan || size!=2*n)return -1;
    int errors=0;
    for(int i=0;i<n;i++){
        errors+=(eval(data,plan[2*i])!=data[stride*i+2]);
        errors+=(eval(data+1,plan[2*i+1])!=data[stride*i+3]);
    }
    return errors;
}
