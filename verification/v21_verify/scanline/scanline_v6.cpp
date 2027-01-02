// scanline_v6.cpp — OmniStereo V21 Low-Memory Single-Threaded 5-Path Scanline Stereo Engine
// Bit-exact C++17 reference implementation of verification/sim_python/stereo_v6_golden.run_stereo_v6
// (strict Q6, STRICT_MASK=True, STRICT_C63=True, uniq=4, LRC=1, 5-path u7 SGM, ZNCC11 enabled).
// Working buffers are strictly O(W * D) and O(W); no H * W * D 3D volumes are allocated.

#include "scanline_v6.h"

#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <type_traits>

namespace {

constexpr int32_t kMaxDim = 16384;
constexpr int32_t kMaxDmax = 255;
constexpr uint16_t kInvalidQ = 0xFFFFu;
constexpr uint8_t kSgmSentinel = 247u; // 247 + 8 = 255 >= max(m + p2) = 151
constexpr int32_t kUniqMargin = 4;
constexpr int32_t kLrcThresh = 1;
constexpr int32_t kFrac = 6;

constexpr int64_t kZnccThreshQ16 = -81460;
constexpr int64_t kZnccFloorQ16 = -566484;
constexpr int64_t kZnccDenMin = 1891;

// Exact 257-entry Q16 log2(1 + j/256) ROM matching stereo_v5_golden.LOG2_Q16_ROM
constexpr int32_t kLog2Q16Rom[257] = {
    0,     369,   736,   1102,  1466,  1829,  2190,  2551,  2909,  3267,  3623,  3978,  4331,
    4683,  5034,  5384,  5732,  6079,  6425,  6769,  7112,  7454,  7795,  8134,  8473,  8810,
    9146,  9480,  9814,  10146, 10477, 10807, 11136, 11464, 11791, 12116, 12440, 12764, 13086,
    13407, 13727, 14046, 14363, 14680, 14996, 15310, 15624, 15937, 16248, 16559, 16868, 17177,
    17484, 17791, 18096, 18401, 18704, 19007, 19308, 19609, 19909, 20207, 20505, 20802, 21098,
    21393, 21687, 21980, 22272, 22564, 22854, 23144, 23433, 23720, 24007, 24293, 24579, 24863,
    25146, 25429, 25711, 25992, 26272, 26551, 26830, 27108, 27384, 27660, 27936, 28210, 28484,
    28757, 29029, 29300, 29571, 29840, 30109, 30378, 30645, 30912, 31178, 31443, 31707, 31971,
    32234, 32496, 32758, 33019, 33279, 33538, 33797, 34055, 34312, 34569, 34825, 35080, 35334,
    35588, 35841, 36094, 36346, 36597, 36847, 37097, 37346, 37595, 37842, 38090, 38336, 38582,
    38827, 39072, 39316, 39559, 39802, 40044, 40286, 40527, 40767, 41006, 41246, 41484, 41722,
    41959, 42196, 42432, 42667, 42902, 43137, 43370, 43603, 43836, 44068, 44300, 44530, 44761,
    44990, 45220, 45448, 45676, 45904, 46131, 46357, 46583, 46809, 47034, 47258, 47482, 47705,
    47928, 48150, 48372, 48593, 48813, 49034, 49253, 49472, 49691, 49909, 50127, 50344, 50560,
    50776, 50992, 51207, 51422, 51636, 51850, 52063, 52276, 52488, 52700, 52911, 53122, 53332,
    53542, 53751, 53960, 54169, 54377, 54584, 54791, 54998, 55204, 55410, 55615, 55820, 56025,
    56229, 56432, 56635, 56838, 57040, 57242, 57443, 57644, 57845, 58045, 58245, 58444, 58643,
    58841, 59039, 59237, 59434, 59631, 59827, 60023, 60219, 60414, 60609, 60803, 60997, 61190,
    61384, 61576, 61769, 61961, 62152, 62343, 62534, 62725, 62915, 63104, 63294, 63483, 63671,
    63859, 64047, 64234, 64421, 64608, 64794, 64980, 65166, 65351, 65536
};

template <typename T>
class ScopedBuffer {
    static_assert(std::is_trivial<T>::value, "ScopedBuffer requires trivial POD type");
public:
    ScopedBuffer() = default;
    ~ScopedBuffer() { std::free(ptr_); }

    ScopedBuffer(const ScopedBuffer&) = delete;
    ScopedBuffer& operator=(const ScopedBuffer&) = delete;

    bool alloc(size_t count) {
        std::free(ptr_);
        ptr_ = nullptr;
        size_ = 0;
        if (count == 0) {
            return true;
        }
        if (count > (std::numeric_limits<size_t>::max() / sizeof(T))) {
            return false;
        }
        ptr_ = static_cast<T*>(std::malloc(count * sizeof(T)));
        if (!ptr_) {
            return false;
        }
        size_ = count;
        return true;
    }

    T* data() { return ptr_; }
    const T* data() const { return ptr_; }
    T& operator[](size_t i) { return ptr_[i]; }
    const T& operator[](size_t i) const { return ptr_[i]; }

private:
    T* ptr_ = nullptr;
    size_t size_ = 0;
};

inline bool safe_mul_size(size_t a, size_t b, size_t* out) {
    if (a != 0 && b > (std::numeric_limits<size_t>::max() / a)) {
        return false;
    }
    *out = a * b;
    return true;
}

inline int32_t iabs32(int32_t v) {
    return v < 0 ? -v : v;
}

// Standards-portable arithmetic right shift by 1 for diff in [-255, 255]
inline int32_t grad_asr1(int32_t diff) {
    return ((diff + 512) >> 1) - 256;
}

inline int32_t popcount64(uint64_t x) {
#if defined(__GNUC__) || defined(__clang__)
    return __builtin_popcountll(x);
#else
    x = x - ((x >> 1) & 0x5555555555555555ULL);
    x = (x & 0x3333333333333333ULL) + ((x >> 2) & 0x3333333333333333ULL);
    return static_cast<int32_t>((((x + (x >> 4)) & 0x0F0F0F0F0F0F0F0FULL) * 0x0101010101010101ULL) >> 56);
#endif
}

inline uint8_t compute_p2(uint8_t cur_luma, uint8_t prev_luma) {
    int32_t dl = iabs32(static_cast<int32_t>(cur_luma) - static_cast<int32_t>(prev_luma)) >> 1;
    int32_t p2 = 44 - dl;
    return static_cast<uint8_t>(p2 < 12 ? 12 : p2);
}

// Compute 7x7 cross-mean census code for one scanline y.
void compute_census_row(
    const uint8_t* img,
    int32_t H,
    int32_t W,
    int32_t y,
    uint64_t* cen_row
) {
    const bool interior_y = (y >= 3 && y < H - 3);
    const uint8_t* row_c = img + static_cast<size_t>(y) * static_cast<size_t>(W);

    auto census_border_px = [&](int32_t x) -> uint64_t {
        int32_t xm1 = (x > 0) ? static_cast<int32_t>(row_c[x - 1]) : 0;
        int32_t xp1 = (x + 1 < W) ? static_cast<int32_t>(row_c[x + 1]) : 0;
        int32_t ym1 = (y > 0) ? static_cast<int32_t>(img[static_cast<size_t>(y - 1) * static_cast<size_t>(W) + x]) : 0;
        int32_t yp1 = (y + 1 < H) ? static_cast<int32_t>(img[static_cast<size_t>(y + 1) * static_cast<size_t>(W) + x]) : 0;
        int32_t c = static_cast<int32_t>(row_c[x]);
        int32_t ref = (4 * c + ym1 + yp1 + xm1 + xp1 + 4) >> 3;

        uint64_t bits = 0;
        uint32_t bidx = 0;
        for (int32_t dr = -3; dr <= 3; ++dr) {
            int32_t ry = y + dr;
            const bool y_inb = (ry >= 0 && ry < H);
            const uint8_t* rptr = y_inb ? (img + static_cast<size_t>(ry) * static_cast<size_t>(W)) : nullptr;
            for (int32_t dc = -3; dc <= 3; ++dc) {
                if (dr == 0 && dc == 0) {
                    continue;
                }
                int32_t rx = x + dc;
                int32_t p = (y_inb && rx >= 0 && rx < W) ? static_cast<int32_t>(rptr[rx]) : 0;
                if (p < ref) {
                    bits |= (1ULL << bidx);
                }
                ++bidx;
            }
        }
        return bits;
    };

    if (!interior_y || W < 7) {
        for (int32_t x = 0; x < W; ++x) {
            cen_row[x] = census_border_px(x);
        }
        return;
    }

    for (int32_t x = 0; x < 3; ++x) {
        cen_row[x] = census_border_px(x);
    }

    const uint8_t* r_m3 = img + static_cast<size_t>(y - 3) * static_cast<size_t>(W);
    const uint8_t* r_m2 = img + static_cast<size_t>(y - 2) * static_cast<size_t>(W);
    const uint8_t* r_m1 = img + static_cast<size_t>(y - 1) * static_cast<size_t>(W);
    const uint8_t* r_0  = row_c;
    const uint8_t* r_p1 = img + static_cast<size_t>(y + 1) * static_cast<size_t>(W);
    const uint8_t* r_p2 = img + static_cast<size_t>(y + 2) * static_cast<size_t>(W);
    const uint8_t* r_p3 = img + static_cast<size_t>(y + 3) * static_cast<size_t>(W);

    for (int32_t x = 3; x < W - 3; ++x) {
        int32_t ref = (4 * static_cast<int32_t>(r_0[x]) +
                       static_cast<int32_t>(r_m1[x]) +
                       static_cast<int32_t>(r_p1[x]) +
                       static_cast<int32_t>(r_0[x - 1]) +
                       static_cast<int32_t>(r_0[x + 1]) + 4) >> 3;

        uint64_t bits = 0;
        const uint8_t* p;

        p = r_m3 + (x - 3);
        bits |= (static_cast<uint64_t>(p[0] < ref) << 0);
        bits |= (static_cast<uint64_t>(p[1] < ref) << 1);
        bits |= (static_cast<uint64_t>(p[2] < ref) << 2);
        bits |= (static_cast<uint64_t>(p[3] < ref) << 3);
        bits |= (static_cast<uint64_t>(p[4] < ref) << 4);
        bits |= (static_cast<uint64_t>(p[5] < ref) << 5);
        bits |= (static_cast<uint64_t>(p[6] < ref) << 6);

        p = r_m2 + (x - 3);
        bits |= (static_cast<uint64_t>(p[0] < ref) << 7);
        bits |= (static_cast<uint64_t>(p[1] < ref) << 8);
        bits |= (static_cast<uint64_t>(p[2] < ref) << 9);
        bits |= (static_cast<uint64_t>(p[3] < ref) << 10);
        bits |= (static_cast<uint64_t>(p[4] < ref) << 11);
        bits |= (static_cast<uint64_t>(p[5] < ref) << 12);
        bits |= (static_cast<uint64_t>(p[6] < ref) << 13);

        p = r_m1 + (x - 3);
        bits |= (static_cast<uint64_t>(p[0] < ref) << 14);
        bits |= (static_cast<uint64_t>(p[1] < ref) << 15);
        bits |= (static_cast<uint64_t>(p[2] < ref) << 16);
        bits |= (static_cast<uint64_t>(p[3] < ref) << 17);
        bits |= (static_cast<uint64_t>(p[4] < ref) << 18);
        bits |= (static_cast<uint64_t>(p[5] < ref) << 19);
        bits |= (static_cast<uint64_t>(p[6] < ref) << 20);

        p = r_0 + (x - 3);
        bits |= (static_cast<uint64_t>(p[0] < ref) << 21);
        bits |= (static_cast<uint64_t>(p[1] < ref) << 22);
        bits |= (static_cast<uint64_t>(p[2] < ref) << 23);
        bits |= (static_cast<uint64_t>(p[4] < ref) << 24);
        bits |= (static_cast<uint64_t>(p[5] < ref) << 25);
        bits |= (static_cast<uint64_t>(p[6] < ref) << 26);

        p = r_p1 + (x - 3);
        bits |= (static_cast<uint64_t>(p[0] < ref) << 27);
        bits |= (static_cast<uint64_t>(p[1] < ref) << 28);
        bits |= (static_cast<uint64_t>(p[2] < ref) << 29);
        bits |= (static_cast<uint64_t>(p[3] < ref) << 30);
        bits |= (static_cast<uint64_t>(p[4] < ref) << 31);
        bits |= (static_cast<uint64_t>(p[5] < ref) << 32);
        bits |= (static_cast<uint64_t>(p[6] < ref) << 33);

        p = r_p2 + (x - 3);
        bits |= (static_cast<uint64_t>(p[0] < ref) << 34);
        bits |= (static_cast<uint64_t>(p[1] < ref) << 35);
        bits |= (static_cast<uint64_t>(p[2] < ref) << 36);
        bits |= (static_cast<uint64_t>(p[3] < ref) << 37);
        bits |= (static_cast<uint64_t>(p[4] < ref) << 38);
        bits |= (static_cast<uint64_t>(p[5] < ref) << 39);
        bits |= (static_cast<uint64_t>(p[6] < ref) << 40);

        p = r_p3 + (x - 3);
        bits |= (static_cast<uint64_t>(p[0] < ref) << 41);
        bits |= (static_cast<uint64_t>(p[1] < ref) << 42);
        bits |= (static_cast<uint64_t>(p[2] < ref) << 43);
        bits |= (static_cast<uint64_t>(p[3] < ref) << 44);
        bits |= (static_cast<uint64_t>(p[4] < ref) << 45);
        bits |= (static_cast<uint64_t>(p[5] < ref) << 46);
        bits |= (static_cast<uint64_t>(p[6] < ref) << 47);

        cen_row[x] = bits;
    }

    for (int32_t x = W - 3; x < W; ++x) {
        cen_row[x] = census_border_px(x);
    }
}

// Update sliding 7-row column zero counts and produce row 7x7 strict validity mask in O(W).
void update_win_ok7_row(
    const uint8_t* ok_mask,
    int32_t H,
    int32_t W,
    int32_t y,
    uint8_t* col_bad,
    uint8_t* win_ok_row
) {
    if (!ok_mask) {
        std::memset(win_ok_row, 1, static_cast<size_t>(W));
        return;
    }
    if (y == 0) {
        std::memset(col_bad, 0, static_cast<size_t>(W));
        int32_t ry_end = (H - 1 < 3) ? (H - 1) : 3;
        for (int32_t ry = 0; ry <= ry_end; ++ry) {
            const uint8_t* rptr = ok_mask + static_cast<size_t>(ry) * static_cast<size_t>(W);
            for (int32_t x = 0; x < W; ++x) {
                col_bad[x] = static_cast<uint8_t>(col_bad[x] + (rptr[x] == 0 ? 1u : 0u));
            }
        }
    } else {
        int32_t y_out = y - 4;
        int32_t y_in = y + 3;
        if (y_out >= 0) {
            const uint8_t* rptr = ok_mask + static_cast<size_t>(y_out) * static_cast<size_t>(W);
            for (int32_t x = 0; x < W; ++x) {
                col_bad[x] = static_cast<uint8_t>(col_bad[x] - (rptr[x] == 0 ? 1u : 0u));
            }
        }
        if (y_in < H) {
            const uint8_t* rptr = ok_mask + static_cast<size_t>(y_in) * static_cast<size_t>(W);
            for (int32_t x = 0; x < W; ++x) {
                col_bad[x] = static_cast<uint8_t>(col_bad[x] + (rptr[x] == 0 ? 1u : 0u));
            }
        }
    }

    int32_t win_bad = 0;
    int32_t rx_end = (W - 1 < 3) ? (W - 1) : 3;
    for (int32_t rx = 0; rx <= rx_end; ++rx) {
        win_bad += static_cast<int32_t>(col_bad[rx]);
    }
    win_ok_row[0] = (win_bad == 0) ? 1u : 0u;
    for (int32_t x = 1; x < W; ++x) {
        if (x - 4 >= 0) {
            win_bad -= static_cast<int32_t>(col_bad[x - 4]);
        }
        if (x + 3 < W) {
            win_bad += static_cast<int32_t>(col_bad[x + 3]);
        }
        win_ok_row[x] = (win_bad == 0) ? 1u : 0u;
    }
}

// Compute u6 AD-Census-Grad cost for one scanline y into cost_row[W * D].
void compute_cost_row(
    const uint8_t* l_row,
    const uint8_t* r_row,
    const uint64_t* cl_row,
    const uint64_t* cr_row,
    const uint8_t* wl_ok,
    const uint8_t* wr_ok,
    int16_t* gr_row,
    int32_t W,
    int32_t D,
    uint8_t* cost_row
) {
    for (int32_t j = 0; j < W; ++j) {
        int32_t e = (j > 0) ? static_cast<int32_t>(r_row[j - 1]) : 0;
        int32_t f = (j + 1 < W) ? static_cast<int32_t>(r_row[j + 1]) : 0;
        gr_row[j] = static_cast<int16_t>(grad_asr1(f - e));
    }

    for (int32_t x = 0; x < W; ++x) {
        uint8_t* dst = cost_row + static_cast<size_t>(x) * static_cast<size_t>(D);
        if (wl_ok[x] == 0) {
            std::memset(dst, 63, static_cast<size_t>(D));
            continue;
        }
        const int32_t v = static_cast<int32_t>(l_row[x]);
        const int32_t a = (x > 0) ? static_cast<int32_t>(l_row[x - 1]) : 0;
        const int32_t b = (x + 1 < W) ? static_cast<int32_t>(l_row[x + 1]) : 0;
        const int32_t gl = grad_asr1(b - a);
        const uint64_t cl_x = cl_row[x];
        const int32_t lim = (D < (x + 1)) ? D : (x + 1);

        for (int32_t d = 0; d < lim; ++d) {
            const int32_t j = x - d;
            if (wr_ok[j] == 0) {
                dst[d] = 63u;
                continue;
            }
            const int32_t u = static_cast<int32_t>(r_row[j]);
            const int32_t gr = static_cast<int32_t>(gr_row[j]);
            int32_t pc = popcount64(cl_x ^ cr_row[j]);
            if (pc > 32) {
                pc = 32;
            }
            int32_t ad = iabs32(v - u) >> 4;
            int32_t gd = iabs32(gl - gr) >> 2;
            if (gd > 15) {
                gd = 15;
            }
            int32_t val = pc + gd + ad;
            dst[d] = static_cast<uint8_t>(val > 62 ? 62 : val);
        }
        if (lim < D) {
            std::memset(dst + lim, 63, static_cast<size_t>(D - lim));
        }
    }
}

// One SGM path step: reads prev_pad[0..D+1] (sentinels at 0 and D+1),
// writes dst_pad[1..D], and assigns s5_dst[0..D-1] = lv (if AssignS5) or += lv.
template <bool AssignS5>
inline void sgm_step_padded(
    const uint8_t* __restrict__ cost,
    const uint8_t* __restrict__ prev_pad,
    uint8_t* __restrict__ dst_pad,
    uint16_t* __restrict__ s5_dst,
    int32_t D,
    uint8_t p2
) {
    uint8_t m = prev_pad[1];
    for (int32_t d = 1; d < D; ++d) {
        uint8_t v = prev_pad[d + 1];
        if (v < m) {
            m = v;
        }
    }
    const uint8_t mp2 = static_cast<uint8_t>(m + p2);
    uint8_t* __restrict__ out = dst_pad + 1;

    for (int32_t d = 0; d < D; ++d) {
        uint8_t q = prev_pad[d + 1];
        if (mp2 < q) {
            q = mp2;
        }
        uint8_t pm = static_cast<uint8_t>(prev_pad[d] + 8u);
        if (pm < q) {
            q = pm;
        }
        uint8_t pp = static_cast<uint8_t>(prev_pad[d + 2] + 8u);
        if (pp < q) {
            q = pp;
        }
        uint8_t lv = static_cast<uint8_t>(cost[d] + static_cast<uint8_t>(q - m));
        out[d] = lv;
        if constexpr (AssignS5) {
            s5_dst[d] = static_cast<uint16_t>(lv);
        } else {
            s5_dst[d] = static_cast<uint16_t>(s5_dst[d] + static_cast<uint16_t>(lv));
        }
    }
}

// Per-pixel WTA + reverse diagonal Right WTA + non-adjacent uniqueness + Q6 subpixel.
inline void wta_pixel_step(
    const uint16_t* __restrict__ s5_px,
    const uint8_t* __restrict__ c_px,
    int32_t x,
    int32_t W,
    int32_t D,
    int32_t dmax_q,
    int32_t* __restrict__ rq_c,
    int32_t* __restrict__ rq_d,
    uint16_t* best_d_out,
    uint16_t* disp_q_out,
    uint8_t* uniq_out,
    uint8_t* hasv_out,
    uint16_t* r_best_out
) {
    int32_t mc = 1023;
    int32_t bd = 255;

    // Fused Left WTA + Right Diagonal WTA (in-place update of rq_c/rq_d for d = 0..D-1)
    const bool is_last_x = (x == W - 1);
    for (int32_t d = 0; d < D; ++d) {
        const bool lv = (c_px[d] != 63u);
        const int32_t sc = static_cast<int32_t>(s5_px[d]);

        if (lv) {
            if (sc < mc || (sc == mc && d < bd)) {
                mc = sc;
                bd = d;
            }
        }

        int32_t cand_c;
        int32_t cand_d;
        if (d <= x && lv) {
            cand_c = sc;
            cand_d = d;
        } else {
            cand_c = 1023;
            cand_d = 255;
        }

        int32_t prev_c;
        int32_t prev_d;
        if (is_last_x || d == D - 1) {
            prev_c = 1023;
            prev_d = 255;
        } else {
            prev_c = rq_c[d + 1];
            prev_d = rq_d[d + 1];
        }

        if (cand_c < prev_c || (cand_c == prev_c && cand_d <= prev_d)) {
            rq_c[d] = cand_c;
            rq_d[d] = cand_d;
        } else {
            rq_c[d] = prev_c;
            rq_d[d] = prev_d;
        }
    }
    *r_best_out = static_cast<uint16_t>(rq_d[0]);

    const bool has_v = (bd != 255) && (bd < D);
    *hasv_out = has_v ? 1u : 0u;
    *best_d_out = static_cast<uint16_t>(bd);

    if (!has_v) {
        *uniq_out = 0u;
        *disp_q_out = kInvalidQ;
        return;
    }

    // Non-adjacent second min (masked by C != 63)
    int32_t sec = 1023;
    const int32_t lo_end = (bd - 1 > 0) ? (bd - 1) : 0;
    for (int32_t d = 0; d < lo_end; ++d) {
        if (c_px[d] != 63u) {
            int32_t sc = static_cast<int32_t>(s5_px[d]);
            if (sc < sec) {
                sec = sc;
            }
        }
    }
    for (int32_t d = bd + 2; d < D; ++d) {
        if (c_px[d] != 63u) {
            int32_t sc = static_cast<int32_t>(s5_px[d]);
            if (sc < sec) {
                sec = sc;
            }
        }
    }

    if (kUniqMargin == 0 || sec == 1023 || (sec >= mc && (sec - mc) >= kUniqMargin)) {
        *uniq_out = 1u;
    } else {
        *uniq_out = 0u;
    }

    // Q6 equiangular subpixel interpolation with neighbor validity guard
    bool nb_ok = (bd > 0 && bd < D - 1) && (c_px[bd - 1] != 63u) && (c_px[bd + 1] != 63u);
    if (nb_ok) {
        int32_t cm = static_cast<int32_t>(s5_px[bd - 1]);
        int32_t c0 = static_cast<int32_t>(s5_px[bd]);
        int32_t cp = static_cast<int32_t>(s5_px[bd + 1]);
        int32_t cmax = (cm >= cp) ? cm : cp;
        int32_t g = (cmax >= c0) ? (cmax - c0) : 0;
        bool neg = (cm < cp);
        int32_t abs_d = neg ? (cp - cm) : (cm - cp);
        int32_t mag = 0;
        if (g > 0) {
            int32_t rem = (abs_d << (kFrac - 1)) + (g >> 1);
            mag = rem / g;
        }
        int32_t dc = neg ? ((bd << kFrac) - mag) : ((bd << kFrac) + mag);
        if (dc < 0) {
            dc = 0;
        } else if (dc > dmax_q) {
            dc = dmax_q;
        }
        *disp_q_out = static_cast<uint16_t>(dc);
    } else {
        *disp_q_out = static_cast<uint16_t>(bd << kFrac);
    }
}

void compute_median5_v6(
    const uint16_t* raw_q,
    uint16_t* med_q,
    uint8_t* sgm_conf, // input bits [3:2] hold stashed (uniq_m << 3) | (lrc_m << 2)
    int32_t H,
    int32_t W
) {
    int32_t buf[25];
    for (int32_t y = 0; y < H; ++y) {
        const int32_t y0 = (y >= 2) ? (y - 2) : 0;
        const int32_t y1 = (y + 2 < H) ? (y + 2) : (H - 1);
        const size_t row_off = static_cast<size_t>(y) * static_cast<size_t>(W);
        for (int32_t x = 0; x < W; ++x) {
            const int32_t x0 = (x >= 2) ? (x - 2) : 0;
            const int32_t x1 = (x + 2 < W) ? (x + 2) : (W - 1);
            int32_t n = 0;
            for (int32_t ry = y0; ry <= y1; ++ry) {
                const uint16_t* rptr = raw_q + static_cast<size_t>(ry) * static_cast<size_t>(W);
                for (int32_t rx = x0; rx <= x1; ++rx) {
                    uint16_t v = rptr[rx];
                    if (v != kInvalidQ) {
                        buf[n++] = static_cast<int32_t>(v);
                    }
                }
            }
            uint16_t mval = kInvalidQ;
            if (n >= 5) {
                for (int32_t i = 1; i < n; ++i) {
                    int32_t key = buf[i];
                    int32_t j = i - 1;
                    while (j >= 0 && buf[j] > key) {
                        buf[j + 1] = buf[j];
                        --j;
                    }
                    buf[j + 1] = key;
                }
                int32_t m = n >> 1;
                if (n >= 7) {
                    mval = static_cast<uint16_t>((buf[m - 1] + 2 * buf[m] + buf[m + 1] + 2) >> 2);
                } else {
                    mval = static_cast<uint16_t>(buf[m]);
                }
            }
            const size_t idx = row_off + static_cast<size_t>(x);
            med_q[idx] = mval;
            const uint8_t med_ok = (mval != kInvalidQ) ? 1u : 0u;
            const uint8_t raw_ok = (raw_q[idx] != kInvalidQ) ? 1u : 0u;
            const uint8_t filled = (med_ok == 1u && raw_ok == 0u) ? 1u : 0u;
            const uint8_t sup_hi = (n >= 13) ? 1u : 0u;
            const uint8_t lrc_uniq_bits = static_cast<uint8_t>(sgm_conf[idx] & 0x0Cu);
            sgm_conf[idx] = static_cast<uint8_t>(
                (sup_hi << 5) |
                (filled << 4) |
                lrc_uniq_bits |
                (raw_ok << 1) |
                med_ok
            );
        }
    }
}

inline int64_t log2_q16(int64_t val) {
    if (val <= 0) {
        return -1000000000LL;
    }
    uint64_t uval = static_cast<uint64_t>(val);
#if defined(__GNUC__) || defined(__clang__)
    int32_t k = 63 - __builtin_clzll(uval);
#else
    int32_t k = 0;
    uint64_t tmp = uval;
    while (tmp >= 2ULL) {
        tmp >>= 1;
        ++k;
    }
#endif
    uint64_t rem16;
    if (k >= 16) {
        rem16 = (uval >> (k - 16)) & 0xFFFFULL;
    } else {
        rem16 = (uval << (16 - k)) & 0xFFFFULL;
    }
    int32_t idx = static_cast<int32_t>((rem16 >> 8) & 0xFFULL);
    int64_t frac = static_cast<int64_t>(rem16 & 0xFFULL);
    int64_t y0 = static_cast<int64_t>(kLog2Q16Rom[idx]);
    int64_t y1 = static_cast<int64_t>(kLog2Q16Rom[idx + 1]);
    int64_t interp = y0 + (((y1 - y0) * frac + 128LL) >> 8);
    return (static_cast<int64_t>(k) << 16) + interp;
}

int32_t compute_zncc11_v6(
    const uint8_t* left,
    const uint8_t* right,
    const uint8_t* ok_l,
    const uint8_t* ok_r,
    const uint16_t* med_q,
    const uint8_t* sgm_conf,
    int32_t H,
    int32_t W,
    int32_t D,
    uint16_t* ref_q,
    uint8_t* ref_conf,
    uint8_t* refined,
    uint8_t* rect_inv
) {
    const size_t total_px = static_cast<size_t>(H) * static_cast<size_t>(W);
    std::memcpy(ref_q, med_q, total_px * sizeof(uint16_t));
    std::memset(refined, 0, total_px);
    std::memset(rect_inv, 0, total_px);

    if (H < 11 || W < 13) {
        for (size_t i = 0; i < total_px; ++i) {
            ref_conf[i] = static_cast<uint8_t>(sgm_conf[i] & 0x3Fu);
        }
        return V21_OK;
    }

    // Top 5 and bottom 5 border rows
    for (int32_t y = 0; y < 5; ++y) {
        const size_t off = static_cast<size_t>(y) * static_cast<size_t>(W);
        for (int32_t x = 0; x < W; ++x) {
            ref_conf[off + x] = static_cast<uint8_t>(sgm_conf[off + x] & 0x3Fu);
        }
    }
    for (int32_t y = H - 5; y < H; ++y) {
        const size_t off = static_cast<size_t>(y) * static_cast<size_t>(W);
        for (int32_t x = 0; x < W; ++x) {
            ref_conf[off + x] = static_cast<uint8_t>(sgm_conf[off + x] & 0x3Fu);
        }
    }

    // O(W) sliding column and 11-wide window buffers
    ScopedBuffer<int32_t> col_l, col_l2, col_r, col_r2;
    ScopedBuffer<int32_t> win_l, win_l2, win_r, win_r2;
    ScopedBuffer<uint8_t> col_bad_l, col_bad_r;
    ScopedBuffer<uint16_t> win_bad_l, win_bad_r;

    const size_t w_sz = static_cast<size_t>(W);
    if (!col_l.alloc(w_sz) || !col_l2.alloc(w_sz) || !col_r.alloc(w_sz) || !col_r2.alloc(w_sz) ||
        !win_l.alloc(w_sz) || !win_l2.alloc(w_sz) || !win_r.alloc(w_sz) || !win_r2.alloc(w_sz)) {
        return V21_ERR_ALLOC;
    }
    if (ok_l && (!col_bad_l.alloc(w_sz) || !win_bad_l.alloc(w_sz))) {
        return V21_ERR_ALLOC;
    }
    if (ok_r && (!col_bad_r.alloc(w_sz) || !win_bad_r.alloc(w_sz))) {
        return V21_ERR_ALLOC;
    }

    std::memset(col_l.data(), 0, w_sz * sizeof(int32_t));
    std::memset(col_l2.data(), 0, w_sz * sizeof(int32_t));
    std::memset(col_r.data(), 0, w_sz * sizeof(int32_t));
    std::memset(col_r2.data(), 0, w_sz * sizeof(int32_t));
    if (ok_l) {
        std::memset(col_bad_l.data(), 0, w_sz);
    }
    if (ok_r) {
        std::memset(col_bad_r.data(), 0, w_sz);
    }

    // Seed column sums for y = 5 (rows 0..10)
    for (int32_t ry = 0; ry < 11; ++ry) {
        const uint8_t* lp = left + static_cast<size_t>(ry) * w_sz;
        const uint8_t* rp = right + static_cast<size_t>(ry) * w_sz;
        for (int32_t x = 0; x < W; ++x) {
            int32_t lv = static_cast<int32_t>(lp[x]);
            int32_t rv = static_cast<int32_t>(rp[x]);
            col_l[x] += lv;
            col_l2[x] += lv * lv;
            col_r[x] += rv;
            col_r2[x] += rv * rv;
        }
        if (ok_l) {
            const uint8_t* olp = ok_l + static_cast<size_t>(ry) * w_sz;
            for (int32_t x = 0; x < W; ++x) {
                col_bad_l[x] = static_cast<uint8_t>(col_bad_l[x] + (olp[x] == 0 ? 1u : 0u));
            }
        }
        if (ok_r) {
            const uint8_t* orp = ok_r + static_cast<size_t>(ry) * w_sz;
            for (int32_t x = 0; x < W; ++x) {
                col_bad_r[x] = static_cast<uint8_t>(col_bad_r[x] + (orp[x] == 0 ? 1u : 0u));
            }
        }
    }

    for (int32_t y = 5; y < H - 5; ++y) {
        if (y > 5) {
            const uint8_t* lp_out = left + static_cast<size_t>(y - 6) * w_sz;
            const uint8_t* lp_in  = left + static_cast<size_t>(y + 5) * w_sz;
            const uint8_t* rp_out = right + static_cast<size_t>(y - 6) * w_sz;
            const uint8_t* rp_in  = right + static_cast<size_t>(y + 5) * w_sz;
            for (int32_t x = 0; x < W; ++x) {
                int32_t lo = static_cast<int32_t>(lp_out[x]);
                int32_t li = static_cast<int32_t>(lp_in[x]);
                int32_t ro = static_cast<int32_t>(rp_out[x]);
                int32_t ri = static_cast<int32_t>(rp_in[x]);
                col_l[x]  += li - lo;
                col_l2[x] += li * li - lo * lo;
                col_r[x]  += ri - ro;
                col_r2[x] += ri * ri - ro * ro;
            }
            if (ok_l) {
                const uint8_t* ol_out = ok_l + static_cast<size_t>(y - 6) * w_sz;
                const uint8_t* ol_in  = ok_l + static_cast<size_t>(y + 5) * w_sz;
                for (int32_t x = 0; x < W; ++x) {
                    col_bad_l[x] = static_cast<uint8_t>(
                        col_bad_l[x] + (ol_in[x] == 0 ? 1u : 0u) - (ol_out[x] == 0 ? 1u : 0u)
                    );
                }
            }
            if (ok_r) {
                const uint8_t* or_out = ok_r + static_cast<size_t>(y - 6) * w_sz;
                const uint8_t* or_in  = ok_r + static_cast<size_t>(y + 5) * w_sz;
                for (int32_t x = 0; x < W; ++x) {
                    col_bad_r[x] = static_cast<uint8_t>(
                        col_bad_r[x] + (or_in[x] == 0 ? 1u : 0u) - (or_out[x] == 0 ? 1u : 0u)
                    );
                }
            }
        }

        // Sliding 11-wide horizontal sums for x in [5 .. W-6]
        int32_t sl = 0, sl2 = 0, sr = 0, sr2 = 0;
        for (int32_t k = 0; k < 11; ++k) {
            sl += col_l[k];
            sl2 += col_l2[k];
            sr += col_r[k];
            sr2 += col_r2[k];
        }
        win_l[5] = sl;
        win_l2[5] = sl2;
        win_r[5] = sr;
        win_r2[5] = sr2;
        for (int32_t x = 6; x < W - 5; ++x) {
            sl  += col_l[x + 5] - col_l[x - 6];
            sl2 += col_l2[x + 5] - col_l2[x - 6];
            sr  += col_r[x + 5] - col_r[x - 6];
            sr2 += col_r2[x + 5] - col_r2[x - 6];
            win_l[x] = sl;
            win_l2[x] = sl2;
            win_r[x] = sr;
            win_r2[x] = sr2;
        }

        if (ok_l) {
            uint16_t sbl = 0;
            for (int32_t k = 0; k < 11; ++k) {
                sbl = static_cast<uint16_t>(sbl + col_bad_l[k]);
            }
            win_bad_l[5] = sbl;
            for (int32_t x = 6; x < W - 5; ++x) {
                sbl = static_cast<uint16_t>(sbl + col_bad_l[x + 5] - col_bad_l[x - 6]);
                win_bad_l[x] = sbl;
            }
        }
        if (ok_r) {
            uint16_t sbr = 0;
            for (int32_t k = 0; k < 13; ++k) {
                sbr = static_cast<uint16_t>(sbr + col_bad_r[k]);
            }
            win_bad_r[6] = sbr;
            for (int32_t x = 7; x < W - 6; ++x) {
                sbr = static_cast<uint16_t>(sbr + col_bad_r[x + 6] - col_bad_r[x - 7]);
                win_bad_r[x] = sbr;
            }
        }

        const size_t row_off = static_cast<size_t>(y) * w_sz;
        for (int32_t x = 0; x < 6; ++x) {
            ref_conf[row_off + x] = static_cast<uint8_t>(sgm_conf[row_off + x] & 0x3Fu);
        }
        for (int32_t x = W - 6; x < W; ++x) {
            ref_conf[row_off + x] = static_cast<uint8_t>(sgm_conf[row_off + x] & 0x3Fu);
        }

        for (int32_t x = 6; x < W - 6; ++x) {
            const size_t idx = row_off + static_cast<size_t>(x);
            const uint8_t base_conf = static_cast<uint8_t>(sgm_conf[idx] & 0x3Fu);
            const int32_t q = static_cast<int32_t>(med_q[idx]);
            if (q == static_cast<int32_t>(kInvalidQ)) {
                ref_conf[idx] = base_conf;
                continue;
            }
            const int32_t d = (q + 32) >> 6;
            if (d == 0 || x <= d + 5 || d >= D) {
                ref_conf[idx] = base_conf;
                continue;
            }

            if ((ok_l && win_bad_l[x] != 0) || (ok_r && win_bad_r[x - d] != 0)) {
                rect_inv[idx] = 1u;
                ref_conf[idx] = base_conf;
                continue;
            }

            const int64_t sumL = static_cast<int64_t>(win_l[x]);
            const int64_t sumL2 = static_cast<int64_t>(win_l2[x]);
            const int64_t vl = 121LL * sumL2 - sumL * sumL;
            const int64_t log_vl = (vl > 0) ? log2_q16(vl) : 0LL;

            // Compute cross-correlations for dk = d+1 (sum_p), d (sum_0), d-1 (sum_m) in one pass
            int32_t sum_p = 0; // ki = 2, dk = d + 1, rx_start = x - d - 6
            int32_t sum_0 = 0; // ki = 1, dk = d,     rx_start = x - d - 5
            int32_t sum_m = 0; // ki = 0, dk = d - 1, rx_start = x - d - 4

            const uint8_t* lp = left + static_cast<size_t>(y - 5) * w_sz + static_cast<size_t>(x - 5);
            const uint8_t* rp = right + static_cast<size_t>(y - 5) * w_sz + static_cast<size_t>(x - d - 6);
            for (int32_t dy = 0; dy < 11; ++dy) {
                for (int32_t j = 0; j < 11; ++j) {
                    const int32_t lv = static_cast<int32_t>(lp[j]);
                    sum_p += lv * static_cast<int32_t>(rp[j]);
                    sum_0 += lv * static_cast<int32_t>(rp[j + 1]);
                    sum_m += lv * static_cast<int32_t>(rp[j + 2]);
                }
                lp += W;
                rp += W;
            }

            const int64_t sumLR_arr[3] = {
                static_cast<int64_t>(sum_m),
                static_cast<int64_t>(sum_0),
                static_cast<int64_t>(sum_p)
            };
            const int32_t xr_arr[3] = { x - d + 1, x - d, x - d - 1 };

            int64_t T[3];
            for (int32_t ki = 0; ki < 3; ++ki) {
                const int32_t xr = xr_arr[ki];
                const int64_t sumR = static_cast<int64_t>(win_r[xr]);
                const int64_t sumR2 = static_cast<int64_t>(win_r2[xr]);
                const int64_t vr = 121LL * sumR2 - sumR * sumR;
                const int64_t kk = 121LL * sumLR_arr[ki] - sumL * sumR;
                if (vl > 0 && vr > 0 && kk > 0) {
                    int64_t val_t = 2LL * log2_q16(kk) - log_vl - log2_q16(vr);
                    T[ki] = (val_t > kZnccFloorQ16) ? val_t : kZnccFloorQ16;
                } else {
                    T[ki] = kZnccFloorQ16;
                }
            }

            const int64_t tm = T[0];
            const int64_t t0 = T[1];
            const int64_t tp = T[2];
            const uint8_t tex_ok = (t0 >= kZnccThreshQ16) ? 1u : 0u;
            const int64_t den = 2LL * t0 - tm - tp;
            const bool do_ref = (t0 >= kZnccThreshQ16) && (t0 >= tm) && (t0 >= tp) && (den > kZnccDenMin);
            if (do_ref) {
                const int64_t diff = tp - tm;
                if (diff >= 0) {
                    int64_t num = 64LL * diff + den;
                    int64_t mag = num / (2LL * den);
                    ref_q[idx] = static_cast<uint16_t>(64LL * d + mag);
                } else {
                    int64_t num = 64LL * (-diff) + den - 1LL;
                    int64_t mag = num / (2LL * den);
                    ref_q[idx] = static_cast<uint16_t>(64LL * d - mag);
                }
                refined[idx] = 1u;
            }
            ref_conf[idx] = static_cast<uint8_t>(((do_ref ? 1u : 0u) << 7) | (tex_ok << 6) | base_conf);
        }
    }

    return V21_OK;
}

} // namespace

extern "C" {

V21_API uint32_t v21_scanline_abi_version(void) {
    return V21_SCANLINE_ABI_VERSION;
}

V21_API int32_t v21_scanline_match_v6(
    const uint8_t* left,
    const uint8_t* right,
    const uint8_t* ok_l,
    const uint8_t* ok_r,
    int32_t height,
    int32_t width,
    int32_t dmax,
    uint16_t* raw_q,
    uint16_t* med_q,
    uint8_t* sgm_conf,
    uint16_t* ref_q,
    uint8_t* ref_conf,
    uint8_t* refined,
    uint8_t* rect_inv
) {
    if (!left || !right || !raw_q || !med_q || !sgm_conf || !ref_q || !ref_conf || !refined || !rect_inv) {
        return V21_ERR_NULL_PTR;
    }
    if (height <= 0 || width <= 0 || dmax <= 0 || dmax > kMaxDmax) {
        return V21_ERR_BAD_DIM;
    }
    if (height > kMaxDim || width > kMaxDim) {
        return V21_ERR_OVERFLOW;
    }

    const size_t h_sz = static_cast<size_t>(height);
    const size_t w_sz = static_cast<size_t>(width);
    const size_t d_sz = static_cast<size_t>(dmax);
    const size_t s_sz = d_sz + 2u;

    size_t total_px = 0;
    size_t wd_sz = 0;
    size_t ws_sz = 0;
    if (!safe_mul_size(h_sz, w_sz, &total_px) ||
        !safe_mul_size(w_sz, d_sz, &wd_sz) ||
        !safe_mul_size(w_sz, s_sz, &ws_sz)) {
        return V21_ERR_OVERFLOW;
    }
    if (total_px > static_cast<size_t>(std::numeric_limits<int32_t>::max())) {
        return V21_ERR_OVERFLOW;
    }

    // O(W) per-row buffers
    ScopedBuffer<uint64_t> cl_row, cr_row;
    ScopedBuffer<uint8_t> wl_ok, wr_ok, col_bad_l, col_bad_r;
    ScopedBuffer<int16_t> gr_row;
    ScopedBuffer<uint16_t> best_d_row, disp_q_row, r_best_row;
    ScopedBuffer<uint8_t> uniq_row, hasv_row;

    // O(W * D) scanline cost, aggregated S5, and 3 vertical/diagonal SGM path buffers
    ScopedBuffer<uint8_t> cost_row, l2_row, l3_row, l4_row;
    ScopedBuffer<uint16_t> s5_row;

    if (!cl_row.alloc(w_sz) || !cr_row.alloc(w_sz) ||
        !wl_ok.alloc(w_sz) || !wr_ok.alloc(w_sz) ||
        !col_bad_l.alloc(w_sz) || !col_bad_r.alloc(w_sz) ||
        !gr_row.alloc(w_sz) ||
        !best_d_row.alloc(w_sz) || !disp_q_row.alloc(w_sz) || !r_best_row.alloc(w_sz) ||
        !uniq_row.alloc(w_sz) || !hasv_row.alloc(w_sz) ||
        !cost_row.alloc(wd_sz) || !s5_row.alloc(wd_sz) ||
        !l2_row.alloc(ws_sz) || !l3_row.alloc(ws_sz) || !l4_row.alloc(ws_sz)) {
        return V21_ERR_ALLOC;
    }

    // Pre-initialize left/right padding sentinels on every pixel slot of L2, L3, L4
    for (size_t x = 0; x < w_sz; ++x) {
        const size_t base = x * s_sz;
        l2_row[base] = kSgmSentinel;
        l2_row[base + d_sz + 1u] = kSgmSentinel;
        l3_row[base] = kSgmSentinel;
        l3_row[base + d_sz + 1u] = kSgmSentinel;
        l4_row[base] = kSgmSentinel;
        l4_row[base + d_sz + 1u] = kSgmSentinel;
    }

    // Stack-allocated O(D) temporary path & WTA buffers (D <= 255 -> <= 258 bytes)
    uint8_t l0_buf_a[kMaxDmax + 2];
    uint8_t l0_buf_b[kMaxDmax + 2];
    uint8_t l1_buf_a[kMaxDmax + 2];
    uint8_t l1_buf_b[kMaxDmax + 2];
    uint8_t l2_tmp[kMaxDmax + 2];
    int32_t rq_c[kMaxDmax];
    int32_t rq_d[kMaxDmax];

    l0_buf_a[0] = kSgmSentinel; l0_buf_a[d_sz + 1u] = kSgmSentinel;
    l0_buf_b[0] = kSgmSentinel; l0_buf_b[d_sz + 1u] = kSgmSentinel;
    l1_buf_a[0] = kSgmSentinel; l1_buf_a[d_sz + 1u] = kSgmSentinel;
    l1_buf_b[0] = kSgmSentinel; l1_buf_b[d_sz + 1u] = kSgmSentinel;
    l2_tmp[0]   = kSgmSentinel; l2_tmp[d_sz + 1u]   = kSgmSentinel;

    const int32_t dmax_q = (dmax << kFrac) - 1;

    // Main scanline streaming loop: Census -> Cost -> 5-Path SGM -> WTA/Uniq/Subpix/LRC
    for (int32_t y = 0; y < height; ++y) {
        const uint8_t* l_row = left + static_cast<size_t>(y) * w_sz;
        const uint8_t* r_row = right + static_cast<size_t>(y) * w_sz;
        const uint8_t* l_prev_row = (y > 0) ? (left + static_cast<size_t>(y - 1) * w_sz) : nullptr;

        compute_census_row(left, height, width, y, cl_row.data());
        compute_census_row(right, height, width, y, cr_row.data());
        update_win_ok7_row(ok_l, height, width, y, col_bad_l.data(), wl_ok.data());
        update_win_ok7_row(ok_r, height, width, y, col_bad_r.data(), wr_ok.data());

        compute_cost_row(
            l_row, r_row, cl_row.data(), cr_row.data(),
            wl_ok.data(), wr_ok.data(), gr_row.data(),
            width, dmax, cost_row.data()
        );

        uint8_t* l0_prev = l0_buf_a;
        uint8_t* l0_cur = l0_buf_b;
        uint8_t* l1_prev = l1_buf_a;
        uint8_t* l1_cur = l1_buf_b;

        // Forward pass (x = 0 .. W-1): Paths 0 (0 deg), 2 (90 deg), 4 (135 deg)
        if (y == 0) {
            for (int32_t x = 0; x < width; ++x) {
                const uint8_t* c_px = cost_row.data() + static_cast<size_t>(x) * d_sz;
                uint16_t* s5_px = s5_row.data() + static_cast<size_t>(x) * d_sz;
                const size_t x_s = static_cast<size_t>(x) * s_sz;

                // Path 0 (0 deg) initializes s5_px
                if (x == 0) {
                    std::memcpy(l0_prev + 1, c_px, d_sz);
                    for (int32_t d = 0; d < dmax; ++d) {
                        s5_px[d] = static_cast<uint16_t>(c_px[d]);
                    }
                } else {
                    uint8_t p2 = compute_p2(l_row[x], l_row[x - 1]);
                    sgm_step_padded<true>(c_px, l0_prev, l0_cur, s5_px, dmax, p2);
                    uint8_t* tmp = l0_prev; l0_prev = l0_cur; l0_cur = tmp;
                }

                // Paths 2, 3, 4 are all top-boundary at y == 0
                std::memcpy(l2_row.data() + x_s + 1, c_px, d_sz);
                std::memcpy(l3_row.data() + x_s + 1, c_px, d_sz);
                std::memcpy(l4_row.data() + x_s + 1, c_px, d_sz);
                for (int32_t d = 0; d < dmax; ++d) {
                    s5_px[d] = static_cast<uint16_t>(s5_px[d] + 3u * static_cast<uint16_t>(c_px[d]));
                }
            }
        } else {
            for (int32_t x = 0; x < width; ++x) {
                const uint8_t* c_px = cost_row.data() + static_cast<size_t>(x) * d_sz;
                uint16_t* s5_px = s5_row.data() + static_cast<size_t>(x) * d_sz;
                const size_t x_s = static_cast<size_t>(x) * s_sz;

                // Path 0 (dx=+1, dy=0) initializes s5_px
                if (x == 0) {
                    std::memcpy(l0_prev + 1, c_px, d_sz);
                    for (int32_t d = 0; d < dmax; ++d) {
                        s5_px[d] = static_cast<uint16_t>(c_px[d]);
                    }
                } else {
                    uint8_t p2 = compute_p2(l_row[x], l_row[x - 1]);
                    sgm_step_padded<true>(c_px, l0_prev, l0_cur, s5_px, dmax, p2);
                    uint8_t* tmp = l0_prev; l0_prev = l0_cur; l0_cur = tmp;
                }

                // Path 2 (dx=0, dy=+1) reads L2[x] (row y-1), updates L2[x] (row y)
                {
                    uint8_t p2 = compute_p2(l_row[x], l_prev_row[x]);
                    uint8_t* l2_px = l2_row.data() + x_s;
                    sgm_step_padded<false>(c_px, l2_px, l2_tmp, s5_px, dmax, p2);
                    std::memcpy(l2_px + 1, l2_tmp + 1, d_sz);
                }

                // Path 4 (dx=-1, dy=+1) reads L4[x+1] (row y-1), writes L4[x] (row y)
                if (x == width - 1) {
                    std::memcpy(l4_row.data() + x_s + 1, c_px, d_sz);
                    for (int32_t d = 0; d < dmax; ++d) {
                        s5_px[d] = static_cast<uint16_t>(s5_px[d] + static_cast<uint16_t>(c_px[d]));
                    }
                } else {
                    uint8_t p2 = compute_p2(l_row[x], l_prev_row[x + 1]);
                    sgm_step_padded<false>(
                        c_px,
                        l4_row.data() + static_cast<size_t>(x + 1) * s_sz,
                        l4_row.data() + x_s,
                        s5_px,
                        dmax,
                        p2
                    );
                }
            }
        }

        // Initialize Reverse Diagonal Right WTA queue
        for (int32_t d = 0; d < dmax; ++d) {
            rq_c[d] = 1023;
            rq_d[d] = 255;
        }

        // Backward pass (x = W-1 .. 0): Path 1 (180 deg), Path 3 (45 deg, if y > 0), and fused WTA
        for (int32_t x = width - 1; x >= 0; --x) {
            const uint8_t* c_px = cost_row.data() + static_cast<size_t>(x) * d_sz;
            uint16_t* s5_px = s5_row.data() + static_cast<size_t>(x) * d_sz;

            // Path 1 (dx=-1, dy=0)
            if (x == width - 1) {
                std::memcpy(l1_prev + 1, c_px, d_sz);
                for (int32_t d = 0; d < dmax; ++d) {
                    s5_px[d] = static_cast<uint16_t>(s5_px[d] + static_cast<uint16_t>(c_px[d]));
                }
            } else {
                uint8_t p2 = compute_p2(l_row[x], l_row[x + 1]);
                sgm_step_padded<false>(c_px, l1_prev, l1_cur, s5_px, dmax, p2);
                uint8_t* tmp = l1_prev; l1_prev = l1_cur; l1_cur = tmp;
            }

            // Path 3 (dx=+1, dy=+1) for y > 0: reads L3[x-1] (row y-1), writes L3[x] (row y)
            if (y > 0) {
                const size_t x_s = static_cast<size_t>(x) * s_sz;
                if (x == 0) {
                    std::memcpy(l3_row.data() + x_s + 1, c_px, d_sz);
                    for (int32_t d = 0; d < dmax; ++d) {
                        s5_px[d] = static_cast<uint16_t>(s5_px[d] + static_cast<uint16_t>(c_px[d]));
                    }
                } else {
                    uint8_t p2 = compute_p2(l_row[x], l_prev_row[x - 1]);
                    sgm_step_padded<false>(
                        c_px,
                        l3_row.data() + static_cast<size_t>(x - 1) * s_sz,
                        l3_row.data() + x_s,
                        s5_px,
                        dmax,
                        p2
                    );
                }
            }

            // s5_px is now complete and hot in L1 cache: run WTA + Right Diagonal + Uniq + Subpixel
            wta_pixel_step(
                s5_px, c_px, x, width, dmax, dmax_q,
                rq_c, rq_d,
                &best_d_row[x], &disp_q_row[x], &uniq_row[x], &hasv_row[x], &r_best_row[x]
            );
        }

        // Forward LRC check for row y; stash (uniq << 3) | (lrc << 2) into sgm_conf[y, x]
        const size_t row_off = static_cast<size_t>(y) * w_sz;
        for (int32_t x = 0; x < width; ++x) {
            const int32_t dl = static_cast<int32_t>(best_d_row[x]);
            const int32_t xr = (dl != 255 && x >= dl) ? (x - dl) : 0;
            const int32_t dr = static_cast<int32_t>(r_best_row[xr]);
            const bool lrc_ok_px = (
                hasv_row[x] != 0u &&
                dl != 255 &&
                dr != 255 &&
                x >= dl &&
                dl > 0 &&
                iabs32(dl - dr) <= kLrcThresh
            );
            const size_t idx = row_off + static_cast<size_t>(x);
            const uint8_t lrc_bit = lrc_ok_px ? 1u : 0u;
            const uint8_t uniq_bit = uniq_row[x];
            sgm_conf[idx] = static_cast<uint8_t>((uniq_bit << 3) | (lrc_bit << 2));
            if (lrc_ok_px && uniq_bit != 0u) {
                raw_q[idx] = disp_q_row[x];
            } else {
                raw_q[idx] = kInvalidQ;
            }
        }
    }

    // 5x5 1-2-1 trimmed median + sgm_conf assembly
    compute_median5_v6(raw_q, med_q, sgm_conf, height, width);

    // 11x11 3-candidate fixed-point log2-ZNCC refiner
    return compute_zncc11_v6(
        left, right, ok_l, ok_r, med_q, sgm_conf,
        height, width, dmax,
        ref_q, ref_conf, refined, rect_inv
    );
}

} // extern "C"
