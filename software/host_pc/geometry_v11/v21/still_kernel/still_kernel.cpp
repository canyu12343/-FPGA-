#define STILL_KERNEL_BUILD_DLL 1
#include "still_kernel.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <new>

#if defined(__FAST_MATH__)
#  error "still_kernel.cpp must NOT be compiled with -ffast-math"
#endif

#if defined(__FMA__)
#  error "still_kernel.cpp must NOT be compiled with FMA enabled"
#endif

static_assert(sizeof(void*) == 8, "still_kernel requires 64-bit pointers");
static_assert(sizeof(float) == 4, "still_kernel requires 32-bit float");
static_assert(sizeof(double) == 8, "still_kernel requires 64-bit double");

namespace {

constexpr float kInv36 = 1.0f / 36.0f;

template <typename T>
struct ScopedBuf {
    T* ptr = nullptr;
    explicit ScopedBuf(size_t n) noexcept : ptr(new (std::nothrow) T[n]) {}
    ~ScopedBuf() noexcept { delete[] ptr; }
    ScopedBuf(const ScopedBuf&) = delete;
    ScopedBuf& operator=(const ScopedBuf&) = delete;
};

inline float norm_sum(int32_t s) noexcept {
    return static_cast<float>(s) * kInv36;
}

// Exact float32 median for even sample counts (VGA: 8480, HD: 25560).
static float median_even_f32(float* buf, size_t n) noexcept {
    float* mid = buf + (n / 2u);
    std::nth_element(buf, mid, buf + n);
    float lo = *std::max_element(buf, mid);
    return (lo + *mid) * 0.5f;
}

static double finish_eye(
    int32_t min_s,
    int32_t max_s,
    int16_t* sparse_s,
    float* dev_f32,
    size_t n_sparse) noexcept {
    // norm_sum(s) is strictly monotonic in integer s in [-9180, +9180], so
    // integer order statistics yield the exact two middle float32 values.
    int16_t* mid = sparse_s + (n_sparse / 2u);
    std::nth_element(sparse_s, mid, sparse_s + n_sparse);
    const int16_t s_lo = *std::max_element(sparse_s, mid);
    const int16_t s_hi = *mid;

    const float center_f32 = (norm_sum(s_lo) + norm_sum(s_hi)) * 0.5f;
    for (size_t i = 0; i < n_sparse; ++i) {
        dev_f32[i] = std::fabs(norm_sum(sparse_s[i]) - center_f32);
    }
    const float mad_f32 = median_even_f32(dev_f32, n_sparse);

    const double center = static_cast<double>(center_f32);
    const double sigma = 1.4826 * static_cast<double>(mad_f32);
    const double peak = std::max(
        static_cast<double>(norm_sum(max_s)) - center,
        center - static_cast<double>(norm_sum(min_s)));
    const double common = std::fabs(center) / 4.0;
    const double local = peak / (9.0 * std::max(1.0, sigma));
    return std::max(common, local);
}

static inline void reduce_row_minmax(
    const int16_t* r0,
    const int16_t* r1,
    const int16_t* r2,
    size_t cols,
    int32_t& min_v,
    int32_t& max_v) noexcept {
    int32_t mn = min_v;
    int32_t mx = max_v;
    for (size_t x = 0; x < cols; ++x) {
        const int32_t s = static_cast<int32_t>(r0[x]) + r1[x] + r2[x];
        if (s < mn) mn = s;
        if (s > mx) mx = s;
    }
    min_v = mn;
    max_v = mx;
}

static inline void reduce_row_sampled(
    const int16_t* r0,
    const int16_t* r1,
    const int16_t* r2,
    size_t cols,
    int32_t& min_v,
    int32_t& max_v,
    int16_t* sparse_out,
    size_t& k) noexcept {
    int32_t mn = min_v;
    int32_t mx = max_v;
    size_t x = 0;
    for (; x + 2u < cols; x += 3u) {
        const int32_t s0 = static_cast<int32_t>(r0[x]) + r1[x] + r2[x];
        const int32_t s1 = static_cast<int32_t>(r0[x + 1u]) + r1[x + 1u] + r2[x + 1u];
        const int32_t s2 = static_cast<int32_t>(r0[x + 2u]) + r1[x + 2u] + r2[x + 2u];
        sparse_out[k++] = static_cast<int16_t>(s0);
        if (s0 < mn) mn = s0;
        if (s0 > mx) mx = s0;
        if (s1 < mn) mn = s1;
        if (s1 > mx) mx = s1;
        if (s2 < mn) mn = s2;
        if (s2 > mx) mx = s2;
    }
    if (x < cols) {
        const int32_t s0 = static_cast<int32_t>(r0[x]) + r1[x] + r2[x];
        sparse_out[k++] = static_cast<int16_t>(s0);
        if (s0 < mn) mn = s0;
        if (s0 > mx) mx = s0;
        for (++x; x < cols; ++x) {
            const int32_t s = static_cast<int32_t>(r0[x]) + r1[x] + r2[x];
            if (s < mn) mn = s;
            if (s > mx) mx = s;
        }
    }
    min_v = mn;
    max_v = mx;
}

}  // namespace

extern "C" {

STILL_KERNEL_API uint32_t still_kernel_abi_version(void) {
    return STILL_KERNEL_ABI_VERSION;
}

STILL_KERNEL_API uint32_t still_kernel_pointer_bits(void) {
    return static_cast<uint32_t>(sizeof(void*) * 8u);
}

STILL_KERNEL_API uint32_t still_kernel_ieee_flags(void) {
    return STILL_KERNEL_FLAG_STRICT_IEEE
         | STILL_KERNEL_FLAG_NO_FMA
         | STILL_KERNEL_FLAG_NO_FASTMATH;
}

STILL_KERNEL_API int32_t still_kernel_compare_u8x7(
    const uint8_t* frame_a,
    const uint8_t* frame_b,
    size_t height,
    size_t width,
    size_t byte_len,
    double* out_scores) {
    if (!frame_a || !frame_b || !out_scores) {
        return STILL_KERNEL_ERR_NULL;
    }
    const bool valid_shape =
        (height == 480u && width == 640u) || (height == 720u && width == 1280u);
    if (!valid_shape) {
        return STILL_KERNEL_ERR_SHAPE;
    }
    const size_t expected_bytes = height * width * STILL_KERNEL_PIXEL_STRIDE;
    if (byte_len != expected_bytes) {
        return STILL_KERNEL_ERR_SIZE;
    }

    const size_t half_h = height / 2u;
    const size_t half_w = width / 2u;
    const size_t rows = half_h - 2u;
    const size_t cols = half_w - 2u;
    const size_t n_sparse = ((rows + 2u) / 3u) * ((cols + 2u) / 3u);
    const size_t row_bytes = width * STILL_KERNEL_PIXEL_STRIDE;

    // Small single heap allocation (~150 KiB for HD, ~50 KiB for VGA).
    ScopedBuf<int16_t> work_i16(2u * half_w + 6u * cols + 2u * n_sparse);
    ScopedBuf<float> work_f32(n_sparse);
    if (!work_i16.ptr || !work_f32.ptr) {
        return STILL_KERNEL_ERR_ALLOC;
    }

    int16_t* bl = work_i16.ptr;
    int16_t* br = bl + half_w;
    int16_t* hl[3] = {
        br + half_w,
        br + half_w + cols,
        br + half_w + 2u * cols,
    };
    int16_t* hr[3] = {
        hl[2] + cols,
        hl[2] + 2u * cols,
        hl[2] + 3u * cols,
    };
    int16_t* sparse_l = hr[2] + cols;
    int16_t* sparse_r = sparse_l + n_sparse;

    int32_t min_l = 100000, max_l = -100000;
    int32_t min_r = 100000, max_r = -100000;
    size_t kl = 0u, kr = 0u;

    for (size_t pr = 0u; pr < half_h; ++pr) {
        const uint8_t* a0 = frame_a + (2u * pr) * row_bytes;
        const uint8_t* a1 = a0 + row_bytes;
        const uint8_t* b0 = frame_b + (2u * pr) * row_bytes;
        const uint8_t* b1 = b0 + row_bytes;

        for (size_t pc = 0u; pc < half_w; ++pc) {
            const int32_t dl = (static_cast<int32_t>(a0[0]) - static_cast<int32_t>(b0[0]))
                             + (static_cast<int32_t>(a0[7]) - static_cast<int32_t>(b0[7]))
                             + (static_cast<int32_t>(a1[0]) - static_cast<int32_t>(b1[0]))
                             + (static_cast<int32_t>(a1[7]) - static_cast<int32_t>(b1[7]));
            const int32_t dr = (static_cast<int32_t>(a0[1]) - static_cast<int32_t>(b0[1]))
                             + (static_cast<int32_t>(a0[8]) - static_cast<int32_t>(b0[8]))
                             + (static_cast<int32_t>(a1[1]) - static_cast<int32_t>(b1[1]))
                             + (static_cast<int32_t>(a1[8]) - static_cast<int32_t>(b1[8]));
            bl[pc] = static_cast<int16_t>(dl);
            br[pc] = static_cast<int16_t>(dr);
            a0 += 14u;
            a1 += 14u;
            b0 += 14u;
            b1 += 14u;
        }

        const size_t slot = pr % 3u;
        int16_t* hl_cur = hl[slot];
        int16_t* hr_cur = hr[slot];
        for (size_t rx = 0u; rx < cols; ++rx) {
            hl_cur[rx] = static_cast<int16_t>(bl[rx] + bl[rx + 1u] + bl[rx + 2u]);
            hr_cur[rx] = static_cast<int16_t>(br[rx] + br[rx + 1u] + br[rx + 2u]);
        }

        if (pr >= 2u) {
            const size_t ry = pr - 2u;
            if ((ry % 3u) == 0u) {
                reduce_row_sampled(hl[0], hl[1], hl[2], cols, min_l, max_l, sparse_l, kl);
                reduce_row_sampled(hr[0], hr[1], hr[2], cols, min_r, max_r, sparse_r, kr);
            } else {
                reduce_row_minmax(hl[0], hl[1], hl[2], cols, min_l, max_l);
                reduce_row_minmax(hr[0], hr[1], hr[2], cols, min_r, max_r);
            }
        }
    }

    out_scores[0] = finish_eye(min_l, max_l, sparse_l, work_f32.ptr, n_sparse);
    out_scores[1] = finish_eye(min_r, max_r, sparse_r, work_f32.ptr, n_sparse);
    return STILL_KERNEL_OK;
}

}  // extern "C"
