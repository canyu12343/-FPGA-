// OSR3 erasure experiment. Recreate a single column from the *current*
// receiver's five bytes per pixel, with no extra frame buffer. This never
// parses a socket or writes the authenticated image. Only the owner thread
// may call it, while the decoder is idle and its admission bitmap is pinned.
#include <stdint.h>
#include <string.h>

namespace {
using u8 = uint8_t;
constexpr unsigned Size=1424, Count=1067, Last=1066, Cols=16, Prefix=128;
constexpr unsigned Packed=640*480*5, Side=Last*96;
static_assert(Last*1440+960 == Packed && Prefix+144*9 == Size, "OSR3");

inline bool code(const u8* p, unsigned& symbol) noexcept {
    const unsigned q=unsigned(p[2]) | (unsigned(p[3])<<8), c=p[4];
    if (c&1) {
        if (!q || q>=6144 || (c&0x52)!=0x42) return false;
        symbol=0xe0000U | (q<<4) | ((c&128)>>4) | ((c&32)>>3) | ((c&12)>>2);
    } else {
        if (q>=6144 && q!=65535) return false;
        symbol=((q==65535 ? 6144U : q)<<7) | (c>>1);
    }
    return true;
}

inline bool pairs(const u8* src, unsigned count, u8* dst) noexcept {
    for (unsigned i=0; i<count; ++i, src+=10, dst+=9) {
        unsigned lo, hi;
        if (!code(src,lo) || !code(src+5,hi)) return false;
        // Two little-endian 36-bit words. Byte 4 straddles the pair.
        dst[0]^=src[0];
        dst[1]^=src[1];
        dst[2]^=u8(lo);
        dst[3]^=u8(lo>>8);
        dst[4]^=u8((lo>>16)|(src[5]<<4));
        dst[5]^=u8((src[5]>>4)|(src[6]<<4));
        dst[6]^=u8((src[6]>>4)|(hi<<4));
        dst[7]^=u8(hi>>4);
        dst[8]^=u8(hi>>12);
    }
    return true;
}

inline void fold(u8* d, const u8* s, unsigned len) noexcept {
    for (unsigned j=0; j<len; ++j) d[j]^=s[j];
}
} // namespace

extern "C" __declspec(dllexport) int pg_o3_column(
    const u8* packed, unsigned len, const u8* points, unsigned side_len,
    const u8* seen, unsigned blocks, const u8* first, unsigned header_len,
    const u8* terminal, unsigned terminal_len, uint32_t crc, unsigned missing,
    const u8* parity, unsigned parity_len, u8* out, unsigned capacity) noexcept {
    if (!packed || !points || !seen || !first || !parity || !out ||
        len!=Packed || side_len!=Side || blocks!=Count || header_len!=32 ||
        missing>=Count || parity_len!=Size || capacity!=Size ||
        memcmp(first,"OSR3",4) || first[8] || first[9] || first[28]&1 ||
        first[24] || first[25] || first[26] || first[27] ||
        first[30]!=9 || first[31]!=5 || seen[missing]!=0) return -1;
    const unsigned col=missing%Cols;
    memcpy(out,parity,Size);
    for (unsigned i=col; i<Count; i+=Cols) {
        if (i==missing) continue;
        if (seen[i]!=1) return -2; // Never touch an unowned/stale slot.
        fold(out,first,32);
        out[8]^=u8(i>>8);
        out[9]^=u8(i);
        if (i==Last) {
            if (!terminal || terminal_len!=64) return -3;
            out[28]^=1;
            for (unsigned j=0;j<4;++j) out[24+j]^=u8(crc>>(24-8*j));
            fold(out+32,terminal,64);
        } else {
            fold(out+32,points+96*i,96);
        }
        if (!pairs(packed+1440*i, i==Last ? 96 : 144, out+Prefix)) return -4;
    }
    return 0;
}
