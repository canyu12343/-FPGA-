#define FLOOR_KERNEL_BUILD_DLL 1
#include "floor_kernel.h"

#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <immintrin.h>

#if defined(__FAST_MATH__)
#  error "floor_kernel.cpp must NOT be compiled with -ffast-math"
#endif

#if defined(__FMA__)
#  error "floor_kernel.cpp must NOT be compiled with FMA enabled"
#endif

static_assert(sizeof(void*) == 8, "floor_kernel requires 64-bit pointers");
static_assert(sizeof(float) == 4, "floor_kernel requires 32-bit IEEE float");
static_assert(sizeof(double) == 8, "floor_kernel requires 64-bit IEEE double");

namespace {

inline bool check_dims(size_t n_rows, size_t k_cols) noexcept {
    return (n_rows != 0) && (k_cols != 0) && (k_cols <= FLOOR_KERNEL_MAX_K);
}

inline bool check_mul_overflow(size_t a, size_t b, size_t* out) noexcept {
    if (a != 0 && b > (static_cast<size_t>(-1) / a)) {
        return true;
    }
    *out = a * b;
    return false;
}

inline bool ranges_overlap(const void* a, size_t a_bytes,
                           const void* b, size_t b_bytes) noexcept {
    const uintptr_t a0 = reinterpret_cast<uintptr_t>(a);
    const uintptr_t b0 = reinterpret_cast<uintptr_t>(b);
    if (a0 > (static_cast<uintptr_t>(-1) - a_bytes) ||
        b0 > (static_cast<uintptr_t>(-1) - b_bytes)) {
        return true;
    }
    const uintptr_t a1 = a0 + a_bytes;
    const uintptr_t b1 = b0 + b_bytes;
    return (a0 < b1) && (b0 < a1);
}

inline bool is_finite_f32_scalar(float x) noexcept {
    uint32_t bits = 0;
    std::memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000u) != 0x7F800000u;
}

inline bool is_finite_f64_scalar(double x) noexcept {
    uint64_t bits = 0;
    std::memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7FF0000000000000ull) != 0x7FF0000000000000ull;
}

inline bool all_finite_f32_scalar(const float* p, size_t count) noexcept {
    for (size_t i = 0; i < count; ++i) {
        if (!is_finite_f32_scalar(p[i])) {
            return false;
        }
    }
    return true;
}

inline bool all_pos_finite_f32_scalar(const float* p, size_t count) noexcept {
    for (size_t i = 0; i < count; ++i) {
        const float x = p[i];
        if (!is_finite_f32_scalar(x) || !(x > 0.0f)) {
            return false;
        }
    }
    return true;
}

static void fuse_tile_f32_scalar(float* tile,
                                 const float* cols,
                                 const float* errs,
                                 size_t n_rows,
                                 size_t k_cols) noexcept {
    for (size_t i = 0; i < n_rows; ++i) {
        const float c = cols[i];
        const float e = errs[i];
        float* row = tile + i * k_cols;
        for (size_t j = 0; j < k_cols; ++j) {
            float v = row[j];
            v = v - c;
            v = v / e;
            v = v * v;
            v = 1.0f - v;
            v = (v > 0.0f || v != v) ? v : 0.0f;
            row[j] = v;
        }
    }
}

#if defined(__x86_64__) || defined(_M_X64)
static bool runtime_has_avx2() noexcept {
    static std::atomic<int> cached{0};
    int state = cached.load(std::memory_order_relaxed);
    if (state == 0) {
        __builtin_cpu_init();
        state = (__builtin_cpu_supports("avx2") != 0) ? 2 : 1;
        cached.store(state, std::memory_order_relaxed);
    }
    return state == 2;
}

__attribute__((target("avx2,no-fma")))
static bool all_finite_f32_avx2(const float* p, size_t count) noexcept {
    const __m256i exp_mask = _mm256_set1_epi32(0x7F800000);
    __m256i bad_acc = _mm256_setzero_si256();
    size_t i = 0;
    for (; i + 32u <= count; i += 32u) {
        const __m256i v0 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + i));
        const __m256i v1 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + i + 8u));
        const __m256i v2 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + i + 16u));
        const __m256i v3 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + i + 24u));
        const __m256i b0 = _mm256_cmpeq_epi32(_mm256_and_si256(v0, exp_mask), exp_mask);
        const __m256i b1 = _mm256_cmpeq_epi32(_mm256_and_si256(v1, exp_mask), exp_mask);
        const __m256i b2 = _mm256_cmpeq_epi32(_mm256_and_si256(v2, exp_mask), exp_mask);
        const __m256i b3 = _mm256_cmpeq_epi32(_mm256_and_si256(v3, exp_mask), exp_mask);
        bad_acc = _mm256_or_si256(bad_acc, _mm256_or_si256(_mm256_or_si256(b0, b1), _mm256_or_si256(b2, b3)));
    }
    for (; i + 8u <= count; i += 8u) {
        const __m256i v = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + i));
        const __m256i b = _mm256_cmpeq_epi32(_mm256_and_si256(v, exp_mask), exp_mask);
        bad_acc = _mm256_or_si256(bad_acc, b);
    }
    if (_mm256_movemask_epi8(bad_acc) != 0) {
        return false;
    }
    for (; i < count; ++i) {
        if (!is_finite_f32_scalar(p[i])) {
            return false;
        }
    }
    return true;
}

__attribute__((target("avx2,no-fma")))
static bool all_pos_finite_f32_avx2(const float* p, size_t count) noexcept {
    const __m256i exp_mask = _mm256_set1_epi32(0x7F800000);
    const __m256 vzero = _mm256_setzero_ps();
    __m256i nonfin_acc = _mm256_setzero_si256();
    __m256i nonpos_acc = _mm256_setzero_si256();
    size_t i = 0;
    for (; i + 8u <= count; i += 8u) {
        const __m256 vf = _mm256_loadu_ps(p + i);
        const __m256i vi = _mm256_castps_si256(vf);
        const __m256i nf = _mm256_cmpeq_epi32(_mm256_and_si256(vi, exp_mask), exp_mask);
        const __m256 np = _mm256_cmp_ps(vf, vzero, _CMP_NGT_UQ);
        nonfin_acc = _mm256_or_si256(nonfin_acc, nf);
        nonpos_acc = _mm256_or_si256(nonpos_acc, _mm256_castps_si256(np));
    }
    if (_mm256_movemask_epi8(_mm256_or_si256(nonfin_acc, nonpos_acc)) != 0) {
        return false;
    }
    for (; i < count; ++i) {
        const float x = p[i];
        if (!is_finite_f32_scalar(x) || !(x > 0.0f)) {
            return false;
        }
    }
    return true;
}

__attribute__((target("avx2,no-fma")))
static inline __m256 fuse_vec8(__m256 v, __m256 vc, __m256 ve, __m256 vone, __m256 vzero) noexcept {
    v = _mm256_sub_ps(v, vc);
    v = _mm256_div_ps(v, ve);
    v = _mm256_mul_ps(v, v);
    v = _mm256_sub_ps(vone, v);
    return _mm256_max_ps(vzero, v);
}

__attribute__((target("avx2,no-fma")))
static inline __m128 fuse_vec4(__m128 v, __m128 vc, __m128 ve, __m128 vone, __m128 vzero) noexcept {
    v = _mm_sub_ps(v, vc);
    v = _mm_div_ps(v, ve);
    v = _mm_mul_ps(v, v);
    v = _mm_sub_ps(vone, v);
    return _mm_max_ps(vzero, v);
}

__attribute__((target("avx2,no-fma")))
static void fuse_tile_f32_avx2(float* tile,
                               const float* cols,
                               const float* errs,
                               size_t n_rows,
                               size_t k_cols) noexcept {
    const __m256 vone = _mm256_set1_ps(1.0f);
    const __m256 vzero = _mm256_setzero_ps();

    if (k_cols >= 8u) {
        const bool has_tail = (k_cols & 7u) != 0u;
        const size_t tail_off = k_cols - 8u;
        for (size_t i = 0; i < n_rows; ++i) {
            const __m256 vc = _mm256_set1_ps(cols[i]);
            const __m256 ve = _mm256_set1_ps(errs[i]);
            float* row = tile + i * k_cols;

            __m256 vtail = vzero;
            if (has_tail) {
                vtail = _mm256_loadu_ps(row + tail_off);
            }

            size_t j = 0;
            for (; j + 32u <= k_cols; j += 32u) {
                __m256 v0 = _mm256_loadu_ps(row + j);
                __m256 v1 = _mm256_loadu_ps(row + j + 8u);
                __m256 v2 = _mm256_loadu_ps(row + j + 16u);
                __m256 v3 = _mm256_loadu_ps(row + j + 24u);

                v0 = _mm256_sub_ps(v0, vc);
                v1 = _mm256_sub_ps(v1, vc);
                v2 = _mm256_sub_ps(v2, vc);
                v3 = _mm256_sub_ps(v3, vc);

                v0 = _mm256_div_ps(v0, ve);
                v1 = _mm256_div_ps(v1, ve);
                v2 = _mm256_div_ps(v2, ve);
                v3 = _mm256_div_ps(v3, ve);

                v0 = _mm256_mul_ps(v0, v0);
                v1 = _mm256_mul_ps(v1, v1);
                v2 = _mm256_mul_ps(v2, v2);
                v3 = _mm256_mul_ps(v3, v3);

                v0 = _mm256_sub_ps(vone, v0);
                v1 = _mm256_sub_ps(vone, v1);
                v2 = _mm256_sub_ps(vone, v2);
                v3 = _mm256_sub_ps(vone, v3);

                v0 = _mm256_max_ps(vzero, v0);
                v1 = _mm256_max_ps(vzero, v1);
                v2 = _mm256_max_ps(vzero, v2);
                v3 = _mm256_max_ps(vzero, v3);

                _mm256_storeu_ps(row + j, v0);
                _mm256_storeu_ps(row + j + 8u, v1);
                _mm256_storeu_ps(row + j + 16u, v2);
                _mm256_storeu_ps(row + j + 24u, v3);
            }
            for (; j + 8u <= k_cols; j += 8u) {
                __m256 v = _mm256_loadu_ps(row + j);
                v = fuse_vec8(v, vc, ve, vone, vzero);
                _mm256_storeu_ps(row + j, v);
            }
            if (has_tail) {
                vtail = fuse_vec8(vtail, vc, ve, vone, vzero);
                _mm256_storeu_ps(row + tail_off, vtail);
            }
        }
        return;
    }

    if (k_cols == 1u && n_rows >= 8u) {
        const bool has_tail = (n_rows & 7u) != 0u;
        const size_t tail_off = n_rows - 8u;
        __m256 vt_tail = vzero;
        __m256 vc_tail = vzero;
        __m256 ve_tail = vzero;
        if (has_tail) {
            vt_tail = _mm256_loadu_ps(tile + tail_off);
            vc_tail = _mm256_loadu_ps(cols + tail_off);
            ve_tail = _mm256_loadu_ps(errs + tail_off);
        }
        size_t i = 0;
        for (; i + 16u <= n_rows; i += 16u) {
            __m256 v0 = _mm256_loadu_ps(tile + i);
            __m256 v1 = _mm256_loadu_ps(tile + i + 8u);
            const __m256 c0 = _mm256_loadu_ps(cols + i);
            const __m256 c1 = _mm256_loadu_ps(cols + i + 8u);
            const __m256 e0 = _mm256_loadu_ps(errs + i);
            const __m256 e1 = _mm256_loadu_ps(errs + i + 8u);
            v0 = fuse_vec8(v0, c0, e0, vone, vzero);
            v1 = fuse_vec8(v1, c1, e1, vone, vzero);
            _mm256_storeu_ps(tile + i, v0);
            _mm256_storeu_ps(tile + i + 8u, v1);
        }
        for (; i + 8u <= n_rows; i += 8u) {
            __m256 v = _mm256_loadu_ps(tile + i);
            const __m256 c = _mm256_loadu_ps(cols + i);
            const __m256 e = _mm256_loadu_ps(errs + i);
            v = fuse_vec8(v, c, e, vone, vzero);
            _mm256_storeu_ps(tile + i, v);
        }
        if (has_tail) {
            vt_tail = fuse_vec8(vt_tail, vc_tail, ve_tail, vone, vzero);
            _mm256_storeu_ps(tile + tail_off, vt_tail);
        }
        return;
    }

    if (k_cols == 4u) {
        const __m128 vone4 = _mm_set1_ps(1.0f);
        const __m128 vzero4 = _mm_setzero_ps();
        for (size_t i = 0; i < n_rows; ++i) {
            const __m128 vc = _mm_set1_ps(cols[i]);
            const __m128 ve = _mm_set1_ps(errs[i]);
            float* row = tile + i * 4u;
            __m128 v = _mm_loadu_ps(row);
            v = fuse_vec4(v, vc, ve, vone4, vzero4);
            _mm_storeu_ps(row, v);
        }
        return;
    }

    if (k_cols > 4u) {
        // k_cols in {5, 6, 7}: two overlapping 4-wide SSE vectors loaded before either store.
        const __m128 vone4 = _mm_set1_ps(1.0f);
        const __m128 vzero4 = _mm_setzero_ps();
        const size_t tail_off = k_cols - 4u;
        for (size_t i = 0; i < n_rows; ++i) {
            const __m128 vc = _mm_set1_ps(cols[i]);
            const __m128 ve = _mm_set1_ps(errs[i]);
            float* row = tile + i * k_cols;
            __m128 v0 = _mm_loadu_ps(row);
            __m128 v1 = _mm_loadu_ps(row + tail_off);
            v0 = fuse_vec4(v0, vc, ve, vone4, vzero4);
            v1 = fuse_vec4(v1, vc, ve, vone4, vzero4);
            _mm_storeu_ps(row, v0);
            _mm_storeu_ps(row + tail_off, v1);
        }
        return;
    }

    fuse_tile_f32_scalar(tile, cols, errs, n_rows, k_cols);
}
#else
static bool runtime_has_avx2() noexcept {
    return false;
}
#endif

}  // namespace

extern "C" {

FLOOR_KERNEL_API uint32_t floor_kernel_abi_version(void) {
    return FLOOR_KERNEL_ABI_VERSION;
}

FLOOR_KERNEL_API uint32_t floor_kernel_pointer_bits(void) {
    return static_cast<uint32_t>(sizeof(void*) * 8u);
}

FLOOR_KERNEL_API uint32_t floor_kernel_simd_flags(void) {
    uint32_t flags = FLOOR_KERNEL_FLAG_STRICT_IEEE_F32
                   | FLOOR_KERNEL_FLAG_NO_FMA
                   | FLOOR_KERNEL_FLAG_NO_FASTMATH;
#if defined(__x86_64__) || defined(_M_X64)
    flags |= FLOOR_KERNEL_FLAG_AVX2_COMPILED;
    if (runtime_has_avx2()) {
        flags |= FLOOR_KERNEL_FLAG_AVX2_RUNTIME;
    }
#endif
    return flags;
}

FLOOR_KERNEL_API int32_t floor_kernel_validate_inputs_f32_f64(
    const float* r,
    const double* pv,
    const float* cols,
    const float* errs,
    const float* wt,
    size_t n_rows,
    size_t k_cols) {
    if (!r || !pv || !cols || !errs || !wt) {
        return FLOOR_KERNEL_ERR_NULL;
    }
    if (!check_dims(n_rows, k_cols)) {
        return FLOOR_KERNEL_ERR_SHAPE;
    }
    size_t r_count = 0;
    size_t pv_count = 0;
    size_t tile_count = 0;
    size_t tile_bytes = 0;
    if (check_mul_overflow(n_rows, 3u, &r_count) ||
        check_mul_overflow(k_cols, 3u, &pv_count) ||
        check_mul_overflow(n_rows, k_cols, &tile_count) ||
        check_mul_overflow(tile_count, sizeof(float), &tile_bytes)) {
        return FLOOR_KERNEL_ERR_OVERFLOW;
    }

    for (size_t i = 0; i < pv_count; ++i) {
        if (!is_finite_f64_scalar(pv[i])) {
            return FLOOR_KERNEL_ERR_NONFINITE;
        }
    }

#if defined(__x86_64__) || defined(_M_X64)
    if (runtime_has_avx2()) {
        if (!all_finite_f32_avx2(r, r_count) ||
            !all_finite_f32_avx2(cols, n_rows) ||
            !all_finite_f32_avx2(wt, n_rows)) {
            return FLOOR_KERNEL_ERR_NONFINITE;
        }
        if (!all_pos_finite_f32_avx2(errs, n_rows)) {
            return FLOOR_KERNEL_ERR_BAD_ERRS;
        }
        return FLOOR_KERNEL_OK;
    }
#endif

    if (!all_finite_f32_scalar(r, r_count) ||
        !all_finite_f32_scalar(cols, n_rows) ||
        !all_finite_f32_scalar(wt, n_rows)) {
        return FLOOR_KERNEL_ERR_NONFINITE;
    }
    if (!all_pos_finite_f32_scalar(errs, n_rows)) {
        return FLOOR_KERNEL_ERR_BAD_ERRS;
    }
    return FLOOR_KERNEL_OK;
}

FLOOR_KERNEL_API int32_t floor_kernel_fuse_tile_f32(
    float* tile,
    const float* cols,
    const float* errs,
    size_t n_rows,
    size_t k_cols) {
    if (!tile || !cols || !errs) {
        return FLOOR_KERNEL_ERR_NULL;
    }
    if (!check_dims(n_rows, k_cols)) {
        return FLOOR_KERNEL_ERR_SHAPE;
    }
    size_t tile_count = 0;
    size_t tile_bytes = 0;
    size_t vec_bytes = 0;
    if (check_mul_overflow(n_rows, k_cols, &tile_count) ||
        check_mul_overflow(tile_count, sizeof(float), &tile_bytes) ||
        check_mul_overflow(n_rows, sizeof(float), &vec_bytes)) {
        return FLOOR_KERNEL_ERR_OVERFLOW;
    }
    if (ranges_overlap(tile, tile_bytes, cols, vec_bytes) ||
        ranges_overlap(tile, tile_bytes, errs, vec_bytes)) {
        return FLOOR_KERNEL_ERR_ALIAS;
    }

#if defined(__x86_64__) || defined(_M_X64)
    if (runtime_has_avx2()) {
        fuse_tile_f32_avx2(tile, cols, errs, n_rows, k_cols);
        return FLOOR_KERNEL_OK;
    }
#endif
    fuse_tile_f32_scalar(tile, cols, errs, n_rows, k_cols);
    return FLOOR_KERNEL_OK;
}

}  // extern "C"
