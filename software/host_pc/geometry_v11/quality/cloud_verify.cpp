// E99 receive-side checks only. No point synthesis, display or networking.
// The native datagram reader presents a little-endian 16-byte envelope.
#include <cstdint>
#include <cmath>
#include <cstring>

namespace {
struct Packet { double seconds; uint32_t size, peer; uint8_t data[1440]; };
static_assert(sizeof(Packet)==1456 && sizeof(double)==8, "packet ABI");
inline uint16_t be(const uint8_t* b) {
    return uint16_t(256u*b[0]+b[1]);
}
inline uint16_t code(const uint8_t* p) {
    return uint16_t(256u*p[5]+p[4]);
}
inline uint16_t project(int64_t v, int q) {
    // Signed rounding is defined on magnitudes, including exact ties.
    const auto r=((v<0?-v:v)+128*q)/(256*q);
    return uint16_t(v<0?-r:r);
}
}

extern "C" __declspec(dllexport) unsigned xyz_span(
    const void* source, unsigned count, const uint8_t* expected,
    unsigned index, double start, double timeout) noexcept {
    if(!source || !expected || count>256 || !index || index>=1599 || index+count>1599 ||
       !std::isfinite(start) || !(timeout>=.02 && timeout<=.65))return 0;
    unsigned i=0;
    auto packets=static_cast<const Packet*>(source);
    for(;i<count;i++){
        const auto& r=packets[i];
        if(r.peer!=1 || r.size!=1440 || !(r.seconds>=start && r.seconds-start<=timeout)
           || be(r.data+8)!=index+i || std::memcmp(r.data,expected,8)!=0
           || std::memcmp(r.data+10,expected+10,22)!=0)break;
    }
    return i;
}

extern "C" __declspec(dllexport) int xyz_verify(
    const uint8_t* raw, unsigned nraw, const uint8_t* slots, unsigned nslots,
    uint32_t step, uint32_t x0, uint32_t y0, uint32_t fb) noexcept {
    if(!raw || !slots || nraw!=640*480*7 || nslots!=1599*64 ||
       !step || !x0 || !y0 || !fb)return -1;
    int valid=0;
    const int probe[4]={9,15,3,21};
    for(int cell=0;cell<1599*8;++cell,slots+=8){
        const int first=cell*24;
        int best=-1, choose=-1;
        for(int j:probe){
            const auto p=raw+(first+j)*7;
            const int q=code(p), c=p[6];
            if(q<128 || q>=6144 || (c & 18)!=2)continue;
            const int rank=(c&1)*4+(c>>6);
            if(rank>best){best=rank;choose=first+j;}
        }
        if(choose<0){
            if(slots[0]!=255)return -2;
            for(int j=1;j<8;j++)if(slots[j])return -2;
            continue;
        }
        const auto p=raw+choose*7;
        int q=code(p);
        if(slots[0]!=choose%192 || slots[1]!=p[6] ||
           be(slots+2)!=project(int64_t(choose%640)*step-x0,q) ||
           be(slots+4)!=project(int64_t(choose/640)*step-y0,q) ||
           be(slots+6)!=project(fb,q))return -3;
        ++valid;
    }
    return valid;
}
