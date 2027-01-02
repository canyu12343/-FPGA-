#ifndef OMNISTEREOV21_STILL_KERNEL_H
#define OMNISTEREOV21_STILL_KERNEL_H

#include <stddef.h>
#include <stdint.h>

#ifdef _WIN32
#  ifdef STILL_KERNEL_BUILD_DLL
#    define STILL_KERNEL_API __declspec(dllexport)
#  else
#    define STILL_KERNEL_API __declspec(dllimport)
#  endif
#else
#  define STILL_KERNEL_API
#endif

#define STILL_KERNEL_ABI_VERSION  1u
#define STILL_KERNEL_POINTER_BITS 64u
#define STILL_KERNEL_PIXEL_STRIDE 7u

#define STILL_KERNEL_FLAG_STRICT_IEEE (1u << 0)
#define STILL_KERNEL_FLAG_NO_FMA      (1u << 1)
#define STILL_KERNEL_FLAG_NO_FASTMATH (1u << 2)

#define STILL_KERNEL_OK             0
#define STILL_KERNEL_ERR_NULL      -1
#define STILL_KERNEL_ERR_SHAPE     -2
#define STILL_KERNEL_ERR_SIZE      -3
#define STILL_KERNEL_ERR_ALLOC     -4

#ifdef __cplusplus
extern "C" {
#endif

STILL_KERNEL_API uint32_t still_kernel_abi_version(void);
STILL_KERNEL_API uint32_t still_kernel_pointer_bits(void);
STILL_KERNEL_API uint32_t still_kernel_ieee_flags(void);

/*
 * Compare raw_left (byte 0) and raw_right (byte 1) of two C-contiguous
 * 7-byte-per-pixel structured frames (480x640 or 720x1280).
 * Writes (left_score, right_score) to out_scores[0..1].
 */
STILL_KERNEL_API int32_t still_kernel_compare_u8x7(
    const uint8_t* frame_a,
    const uint8_t* frame_b,
    size_t height,
    size_t width,
    size_t byte_len,
    double* out_scores);

#ifdef __cplusplus
}
#endif

#endif /* OMNISTEREOV21_STILL_KERNEL_H */
