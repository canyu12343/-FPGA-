// OSH4 LIVE is exactly 1800 blocks of 1280 bytes, 5 bytes for each pair.
// x86-64, little endian. Input and four destinations must be disjoint.
// The public function performs only payload restoration, never authorization.
#include <cstdint>
#include <tmmintrin.h>
#include <cpuid.h>

namespace {
using u8 = std::uint8_t;
using u32 = std::uint32_t;
constexpr u32 count = 1280 * 720;
constexpr u32 bytes = count / 2 * 5;
static_assert(count % 8 == 0, "eight-pixel blocks");

inline u32 sum(__m128i a) {
    a = _mm_add_epi32(a, _mm_srli_si128(a, 8));
    a = _mm_add_epi32(a, _mm_srli_si128(a, 4));
    return static_cast<u32>(_mm_cvtsi128_si32(a));
}

__attribute__((target("ssse3"),noinline))
int expand(const u8* src, u8* q, u8* c, u8* keep, u8* preview,
           u32 invalid, u32 excluded) {
    const auto zero = _mm_setzero_si128();
    const auto one = _mm_set1_epi16(1);
    const auto stop = _mm_set1_epi16(6144);
    const auto low = _mm_setr_epi8(0,1,2,3,5,6,7,8, -1,-1,-1,-1,-1,-1,-1,-1);
    const auto high = _mm_setr_epi8(6,7,8,9,11,12,13,14, -1,-1,-1,-1,-1,-1,-1,-1);
    const auto gray = _mm_setr_epi8(0,0,5,5,10,10,15,15, -1,-1,-1,-1,-1,-1,-1,-1);
    __m128i good = zero, accepted = zero, illegal = zero;
    for (u32 i = 0; i < count; i += 8, src += 20) {
        // Two overlapping unaligned loads. In the final iteration the last
        // byte touched is exactly the last byte of the input, no guard pad.
        const auto a = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src));
        const auto b = _mm_loadu_si128(reinterpret_cast<const __m128i*>(src + 4));
        const auto w = _mm_unpacklo_epi64(_mm_shuffle_epi8(a, low), _mm_shuffle_epi8(b, high));
        const auto x = _mm_and_si128(w, _mm_set1_epi16(8191));
        const auto is_null = _mm_cmpeq_epi16(x, stop);
        illegal = _mm_or_si128(illegal, _mm_cmpgt_epi16(x, stop));
        const auto valid = _mm_and_si128(_mm_cmpgt_epi16(x,zero), _mm_cmpgt_epi16(stop,x));
        const auto strong = _mm_cmpeq_epi16(_mm_and_si128(w,_mm_set1_epi16(0x6000)),
                                            _mm_set1_epi16(0x2000));
        const auto allow = _mm_and_si128(strong, valid);
        // True is -1 in each lane. Sum pairs into 32-bit accumulators.
        good = _mm_sub_epi32(good, _mm_madd_epi16(valid,one));
        accepted = _mm_sub_epi32(accepted, _mm_madd_epi16(allow,one));
        _mm_storeu_si128(reinterpret_cast<__m128i*>(q + 2*i), _mm_or_si128(is_null, x));
        auto flags = _mm_and_si128(_mm_srli_epi16(w,12),_mm_set1_epi16(2));
        flags = _mm_or_si128(flags,_mm_and_si128(_mm_srli_epi16(w,10),_mm_set1_epi16(16)));
        flags = _mm_or_si128(flags,_mm_and_si128(_mm_srli_epi16(w,8),_mm_set1_epi16(128)));
        _mm_storel_epi64(reinterpret_cast<__m128i*>(c+i), _mm_packus_epi16(flags,zero));
        _mm_storel_epi64(reinterpret_cast<__m128i*>(keep+i),
                         _mm_packus_epi16(_mm_and_si128(allow,one),zero));
        const auto y = _mm_shuffle_epi8(b,gray);
        const auto nibbles = _mm_or_si128(_mm_and_si128(y,_mm_set1_epi16(15)),
                           _mm_and_si128(_mm_srli_epi16(y,4),_mm_set1_epi16(0x0f00)));
        _mm_storel_epi64(reinterpret_cast<__m128i*>(preview+i),
                         _mm_or_si128(nibbles,_mm_slli_epi16(nibbles,4)));
    }
    if (_mm_movemask_epi8(illegal)) return 1;
    return count-sum(good) != invalid || count-sum(accepted) != excluded ? 2 : 0;
}
} // namespace

extern "C" __declspec(dllexport) int live8_supported() {
    unsigned a, b, c, d;
    return __get_cpuid(1,&a,&b,&c,&d) && (c & bit_SSSE3) != 0;
}

extern "C" __declspec(dllexport) int live8(
    const u8* src, u32 size, u8* q, u8* c, u8* keep, u8* preview,
    u32 n, u32 invalid, u32 excluded) {
    if (!src || size != bytes || !q || !c || !keep || !preview || n != count) return -1;
    static const bool available = live8_supported() != 0;
    if (!available) return -1;
    return expand(src,q,c,keep,preview,invalid,excluded);
}
