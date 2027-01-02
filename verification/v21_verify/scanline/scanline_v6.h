#ifndef V21_SCANLINE_V6_H
#define V21_SCANLINE_V6_H

#include <stdint.h>

#ifdef _WIN32
#define V21_API __declspec(dllexport)
#else
#define V21_API __attribute__((visibility("default")))
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum V21ScanlineStatus {
    V21_OK = 0,
    V21_ERR_NULL_PTR = -1,
    V21_ERR_BAD_DIM = -2,
    V21_ERR_OVERFLOW = -3,
    V21_ERR_ALLOC = -4
};

#define V21_SCANLINE_ABI_VERSION 0x00010001u
#define V21_SCANLINE_INVALID_Q   0xFFFFu

V21_API uint32_t v21_scanline_abi_version(void);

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
);

#ifdef __cplusplus
}
#endif

#endif /* V21_SCANLINE_V6_H */
