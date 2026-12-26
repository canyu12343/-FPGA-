// No OS calls or wire state. Input envelopes come from the existing Win64
// OSC9 queue. Compare the exact locked header except for the running index.
// Only copy checked interior datagrams. First, terminal, split or conflicting
// datagrams must pass the Python state machine.
#include <cstdint>
#include <cstring>
#include <cmath>

namespace {
constexpr unsigned N=640*480;
struct Datagram { double t; uint32_t size, peer; uint8_t data[1440]; };
static_assert(sizeof(Datagram)==1456 && sizeof(double)==8, "packet ABI");
inline unsigned sample(const uint8_t *raw, uint32_t m) {
    if (m==0xffffffffu) return 0;
    auto i=m>>8;
    if (i>=N-641 || i%640==639) return 256;
    auto f=raw+7*i;
    const int x=int(m&15u), y=int((m>>4)&15u);
    int a=16*f[0]+x*(int(f[7])-f[0]);
    int b=16*f[4480]+x*(int(f[4487])-f[4480]);
    return (a*(16-y)+b*y+128)>>8;
}
}

extern "C" __declspec(dllexport) unsigned pg_span(
    const Datagram *input, unsigned n, const uint8_t *header, unsigned start,
    double t0, double limit, uint8_t *body, unsigned len, uint8_t *points,
    unsigned side_len, uint8_t *seen, unsigned blocks) noexcept {
    // Both formats carry exactly the same 12,792 eight-byte points.
    // The final 16 bytes of OSR2 are copied in the single-packet path.
    if (!input || !header || !body || !points || !seen || n>256 ||
        (blocks!=1600 && blocks!=1280) ||
        (len!=N*5 && !(blocks==1600 && len==N*7)) || side_len!=12792*8 ||
        !start || start>=blocks-1 || start+n>blocks-1 ||
        !std::isfinite(t0) || !(limit>=.02 && limit<=.65)) return 0;
    const unsigned bytes = len/blocks;
    const unsigned side = blocks==1280?80:64;
    const unsigned prefix = 32+side;
    unsigned k=0;
    for (;k<n;++k) {
        const auto &one=input[k];
        unsigned i=k+start;
        if (one.size!=prefix+bytes || one.peer!=1 || seen[i] ||
            !(one.t>=t0 && one.t-t0<=limit) ||
            ((one.data[8]<<8u)|unsigned(one.data[9]))!=i ||
            std::memcmp(one.data,header,8) || std::memcmp(one.data+10,header+10,22)) break;
        std::memcpy(points+side*i,one.data+32,side);
        std::memcpy(body+bytes*i,one.data+prefix,bytes);
        seen[i]=1;
    }
    return k;
}

extern "C" __declspec(dllexport) int pg_restore(
    const uint8_t *packed, unsigned bytes, const uint32_t *plan, unsigned entries,
    uint8_t *out, unsigned size) noexcept {
    if (!packed || !plan || !out || bytes!=N*5 || size!=N*7 || entries!=2*N) return -1;
    // Full-frame read-before-remap. A source tap can be in a later UDP packet.
    for (unsigned i=0;i<N;++i) {
        const auto p=packed+5*i;
        auto q=out+7*i;
        q[0]=p[0]; q[1]=p[1]; q[4]=p[2]; q[5]=p[3]; q[6]=p[4];
    }
    for (unsigned i=0;i<N;++i) {
        unsigned a=sample(out,plan[2*i]);
        unsigned b=sample(out+1,plan[2*i+1]);
        if (a>255u || b>255u) return -2;
        out[7*i+2]=uint8_t(a);
        out[7*i+3]=uint8_t(b);
    }
    return 0;
}
