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

// Each source tap comes directly from the immutable five-byte packet body.
// Do not use the destination as a source. A map may point far ahead.
static inline unsigned tap5(const uint8_t *raw, uint32_t m) noexcept {
    if(m==0xffffffffu)return 0;
    unsigned i=m>>8;
    if(i>=N-641 || i%640==639)return 256;
    const uint8_t *p=raw+5*i;
    int fx=int(m&15), fy=int((m>>4)&15);
    int a=int(p[0])*16+fx*(int(p[5])-int(p[0]));
    int b=int(p[3200])*16+fx*(int(p[3205])-int(p[3200]));
    return unsigned(a*(16-fy)+b*fy+128)>>8;
}

extern "C" __declspec(dllexport) int pg_restore_summary(
    const uint8_t *packed, unsigned bytes, const uint32_t *plan, unsigned entries,
    uint8_t *out, unsigned size, uint32_t *summary, unsigned count) noexcept {
    if(!packed||!plan||!out||!summary||bytes!=N*5||size!=N*7||entries!=2*N||count!=6)return -1;
    unsigned illegal=0, coded=0, reliable=0, best=0, pos=0;
    for(unsigned i=0;i<N;++i){
        auto p=packed+5*i;
        auto dst=out+7*i;
        unsigned a=tap5(packed,plan[2*i]);
        unsigned b=tap5(packed+1,plan[2*i+1]);
        if((a|b)>255)return -2;
        dst[0]=p[0]; dst[1]=p[1]; dst[2]=uint8_t(a); dst[3]=uint8_t(b);
        dst[4]=p[2]; dst[5]=p[3]; dst[6]=p[4];
        const unsigned q=unsigned(p[2])+(unsigned(p[3])<<8);
        illegal|=unsigned(q>=6144 && q!=65535);
        const unsigned active=unsigned(q-1u<6143u);
        const unsigned trust=active & unsigned((p[4]&0x12u)==2u);
        coded+=active;
        reliable+=trust;
        // Preserve the FIRST occurrence exactly as numpy.argmax. For no
        // reliable point the reference returns (0,0,0), including all invalid codes.
        if(trust*q>best){best=q;pos=i;}
    }
    summary[0]=illegal; summary[1]=N-coded; summary[2]=N-reliable;
    summary[3]=best; summary[4]=pos%640; summary[5]=pos/640;
    return 0;
}
