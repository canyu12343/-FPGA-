// Compact the public LIVE fields from a single verified seven-byte exposure.
// This is host-side replay code. No raw/still-only data reaches the selector.
#include <cstdint>
using byte = std::uint8_t;
using u32 = std::uint32_t;
static constexpr u32 samples=1280*720;

extern "C" __declspec(dllexport) int project7(
    const byte *in, u32 bytes, std::uint16_t *q, byte *confidence,
    byte *keep, byte *preview, u32 n, u32 *totals, u32 count) {
    if (!in || !q || !confidence || !keep || !preview || !totals ||
        n != samples || bytes != samples*7 || count != 2) return -1;
    u32 bad=0, rejected=0, invalid=0;
    for (u32 k=0; k<n; ++k, in+=7) {
        const unsigned v = unsigned(in[4]) + 256u*in[5];
        const byte c = in[6] & 0x92u;
        const unsigned valid = (v-1u)<6143u;
        const unsigned trusted = valid & ((c & 0x12u)==0x02u);
        bad |= (v>=6144u) & (v!=65535u);
        q[k]=std::uint16_t(v);
        confidence[k]=c;
        preview[k]=byte((in[2]>>4)*17u);
        keep[k]=byte(trusted);
        invalid+=1u-valid;
        rejected+=1u-trusted;
    }
    totals[0]=invalid;
    totals[1]=rejected;
    return bad ? 1 : 0;
}
