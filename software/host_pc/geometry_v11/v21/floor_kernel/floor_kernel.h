#ifndef OMNISTEREOV21_FLOOR_KERNEL_H
#define OMNISTEREOV21_FLOOR_KERNEL_H

#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
#  ifdef FLOOR_KERNEL_BUILD_DLL
#    define FLOOR_KERNEL_API __declspec(dllexport)
#  else
#    define FLOOR_KERNEL_API __declspec(dllimport)
#  endif
#else
#  define FLOOR_KERNEL_API
#endif

#define FLOOR_KERNEL_ABI_VERSION 1u
#define FLOOR_KERNEL_POINTER_BITS 64u
#define FLOOR_KERNEL_MAX_K 192u

/* SIMD / numerical compliance flags returned by floor_kernel_simd_flags() */
#define FLOOR_KERNEL_FLAG_STRICT_IEEE_F32 (1u << 0)
#define FLOOR_KERNEL_FLAG_NO_FMA          (1u << 1)
#define FLOOR_KERNEL_FLAG_NO_FASTMATH     (1u << 2)
#define FLOOR_KERNEL_FLAG_AVX2_COMPILED   (1u << 3)
#define FLOOR_KERNEL_FLAG_AVX2_RUNTIME    (1u << 4)

/* Status codes */
#define FLOOR_KERNEL_OK               0
#define FLOOR_KERNEL_ERR_NULL        -1
#define FLOOR_KERNEL_ERR_SHAPE       -2
#define FLOOR_KERNEL_ERR_OVERFLOW    -3
#define FLOOR_KERNEL_ERR_ALIAS       -4
#define FLOOR_KERNEL_ERR_NONFINITE   -5
#define FLOOR_KERNEL_ERR_BAD_ERRS    -6

#ifdef __cplusplus
extern "C" {
#endif

FLOOR_KERNEL_API uint32_t floor_kernel_abi_version(void);
FLOOR_KERNEL_API uint32_t floor_kernel_pointer_bits(void);
FLOOR_KERNEL_API uint32_t floor_kernel_simd_flags(void);

/*
 * Validate all five score() input buffers:
 * - r:    n_rows x 3 float32, finite
 * - pv:   k_cols x 3 float64, finite
 * - cols: n_rows float32, finite
 * - errs: n_rows float32, finite and strictly > 0.0f
 * - wt:   n_rows float32, finite
 */
FLOOR_KERNEL_API int32_t floor_kernel_validate_inputs_f32_f64(
    const float* r,
    const double* pv,
    const float* cols,
    const float* errs,
    const float* wt,
    size_t n_rows,
    size_t k_cols);

/*
 * In-place fused single-pass IEEE-754 float32 transformation on C-contiguous
 * tile[n_rows][k_cols], equivalent bit-for-bit to:
 *   tile -= cols
 *   tile /= errs
 *   tile *= tile
 *   np.subtract(1., tile, out=tile)
 *   np.maximum(0., tile, out=tile)
 */
FLOOR_KERNEL_API int32_t floor_kernel_fuse_tile_f32(
    float* tile,
    const float* cols,
    const float* errs,
    size_t n_rows,
    size_t k_cols);

#ifdef __cplusplus
}
#endif

#endif /* OMNISTEREOV21_FLOOR_KERNEL_H */
