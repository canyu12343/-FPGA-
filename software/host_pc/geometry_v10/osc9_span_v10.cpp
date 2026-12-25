// Verify contiguous interior OSC9 blocks. No socket, CRC, frame boundary
// or acceptance logic is implemented here. Any discrepancy ends the span.
#include <cstdint>
#include <cstring>
#include <cmath>
namespace {
struct Packet {
    double seconds;
    uint32_t size;
    uint32_t peer;
    uint8_t data[1440];
};
static_assert(sizeof(Packet)==1456 && sizeof(double)==8,"Win64 packet ABI");
}
extern "C" __declspec(dllexport) unsigned osc9_span(
    const void* source, unsigned count, const uint8_t* expected,
    unsigned index, double start, double timeout) noexcept {
    if(!source || !expected || count>256 || !index || index+count>1599 ||
       index>=1599 || !std::isfinite(start) || !(timeout>=.02 && timeout<=.65))return 0;
    auto packets=static_cast<const Packet*>(source);
    unsigned i=0;
    for(;i<count;i++){
        const auto& r=packets[i];
        const uint8_t* b=r.data;
        if(r.peer!=1 || r.size!=1440 || !(r.seconds>=start && r.seconds-start<=timeout)
           || (unsigned(b[8])*256+b[9])!=index+i ||
           std::memcmp(b,expected,8)!=0 || std::memcmp(b+10,expected+10,86)!=0)break;
    }
    return i;
}
