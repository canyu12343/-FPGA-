// Two-eye projected normals. Emit the float32 maps that cv2.remap receives.
#include <algorithm>
#include <cmath>
#include <cstdint>

namespace {
using Byte = std::uint8_t;
constexpr int R = 35;
}

// Project the exact same 35 3D positions, including the different position
// formula in lines.extract. Division precedes multiplication by the focal
// length. The caller keeps NumPy's endpoint, facing and parallel tests.
extern "C" __declspec(dllexport) int positions(
    const double* vertices, const std::int64_t* pairs, int n, const double* t,
    const double* camera, int lines, double* points) {
    if (!vertices || !pairs || !t || !camera || !points || n < 1 || n > 12) return -1;
    for (int i = 0; i < n; ++i) {
        const auto a = pairs[2*i], b = pairs[2*i+1];
        if (a < 0 || a > 7 || b < 0 || b > 7) return -1;
        for (int j = 0; j < R; ++j) {
            double world[3];
            for (int k = 0; k < 3; ++k) {
                const double x = vertices[3*a+k], y = vertices[3*b+k];
                world[k] = lines ? x*(1.-t[j])+y*t[j] : x+(y-x)*t[j];
            }
            for (int eye = 0; eye < 2; ++eye) {
                double* p = points + 2*((eye*n+i)*R+j);
                p[0] = (world[0]-camera[4]*eye)/world[2]*camera[0]+(camera[2]-eye*camera[5]);
                p[1] = world[1]/world[2]*camera[1]+camera[3];
                if (!std::isfinite(p[0]) || !std::isfinite(p[1])) return 1;
            }
        }
    }
    return 0;
}

extern "C" __declspec(dllexport) int grid(
    const double* centers, const double* geometry, const Byte* same,
    const double* offsets, int count, int width, int w, int h,
    float* maps, Byte* valid) {
    const bool lines = width == 25;
    if (!centers || !geometry || !offsets || !maps || count < 1 || count > 12 ||
        (!lines && (width != 13 || count != 7)) ||
        (lines && (!same || !valid)) || w <= 0 || h <= 0) return -1;
    const int fields = lines ? 7 : 2;
    for (int eye = 0; eye < 2; ++eye) {
        for (int i = 0; i < count; ++i) {
            const int line = eye*count + i;
            const double* n = geometry + fields*line;
            for (int j = 0; j < R; ++j) {
                const int p = line*R + j;
                const double x = centers[2*p], y = centers[2*p+1];
                float* dst = maps + 2*width*p;
                for (int k = 0; k < width; ++k) {
                    dst[2*k]   = float(x + n[0]*offsets[k]);
                    dst[2*k+1] = float(y + n[1]*offsets[k]);
                }
                if (!lines) continue;
                // A linear progression with round-to-nearest multiplication
                // and addition is monotone. Test its two extrema in double,
                // never the float32 maps used for interpolation.
                bool ok = n[6] > 8.;
                for (int end : {0, 24}) {
                    const double a = x + n[0]*offsets[end];
                    const double b = y + n[1]*offsets[end];
                    ok &= a > 1. && b > 1. && a < w-2. && b < h-2.;
                }
                // Suppress the union of overlaps in either eye. 'same' is
                // computed by the original BLAS expression in the caller.
                for (int k = 0; ok && k < count; ++k) {
                    if (!same[i*count+k]) continue;
                    const double* other = geometry + 7*(eye*count+k);
                    const double dx = x-other[4], dy = y-other[5];
                    const double gap = std::abs(dx*other[0] + dy*other[1]);
                    const double alpha = (dx*other[2] + dy*other[3])/
                                         std::max(1., other[6]*other[6]);
                    if (gap < 3.25 && alpha >= -.01 && alpha <= 1.01) ok = false;
                }
                const int at = i*R+j;
                valid[at] = Byte(ok && (!eye || valid[at]));
            }
        }
    }
    return 0;
}

// The two responses are 8-bit intensities from OpenCV itself. For matching
// polarity their minimum contrast indexes an exact, NumPy-generated table.
extern "C" __declspec(dllexport) int outline_energy(
    const Byte* signal, const double* table, double* energy) {
    if (!signal || !table || !energy) return -1;
    constexpr int points = 7*R;
    for (int j = 0; j < points; ++j) {
        const Byte* l = signal + j*13;
        const Byte* r = l + points*13;
        double best = 0.;
        for (int k = 0; k < 8; ++k) {
            const int a = l[k+5] - l[k], b = r[k+5] - r[k];
            const int index = a*b > 0 ? std::min(std::abs(a), std::abs(b)) : 0;
            best = std::max(best, table[8*index+k]);
        }
        energy[j] = best;
    }
    return 0;
}
