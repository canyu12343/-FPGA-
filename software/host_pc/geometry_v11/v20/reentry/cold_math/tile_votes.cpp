// Restricted to the E99 ground.sample VGA path. No image state survives a call.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace {
constexpr int W = 640, H = 480, Step = 12;
constexpr int Cells = ((W + Step - 1)/Step)*(H/2/Step);
using Code = std::uint16_t;
using Byte = std::uint8_t;
}

extern "C" __declspec(dllexport) int tile_votes(
    const Code *codes, std::size_t words, const Byte *mask, std::size_t pixels,
    const double *lookup, std::size_t entries, double *votes, std::size_t scalars,
    int *occupied) {
    if (!codes || !mask || !lookup || !votes || !occupied || words != W*H ||
        pixels != W*H || entries != 65536 || scalars != 3*Cells) return -1;
    int kept = 0;
    *occupied = 0;
    for (int top = H/2; top < H; top += Step) {
        for (int left = 0; left < W; left += Step) {
            const int right = std::min(left + Step, W);
            int n = 0;
            struct Point { double x, y, d; };
            Point points[Step*Step];
            std::uint32_t keys[Step*Step];
            for (int y = top; y < top + Step; ++y) {
                for (int x = left; x < right; ++x) {
                    const int i = y*W + x;
                    if (!mask[i]) continue;
                    const Code q = codes[i];
                    const double d = lookup[q];
                    if (!std::isfinite(d)) continue;
                    points[n] = {double(x), double(y), d};
                    // Lookup is strictly increasing on eligible codes. Stable
                    // raster tie order, including in the last four columns.
                    keys[n] = (std::uint32_t(q) << 8) | std::uint32_t(n);
                    ++n;
                }
            }
            if (!n) continue;
            ++*occupied;
            // At most unit weight per point. Fewer than three cannot survive.
            if (n < 3) continue;
            const int mid = (n - 1)/2;
            std::nth_element(keys, keys + mid, keys + n);
            const double center = points[keys[mid] & 255u].d;
            const double cutoff = 2.*std::clamp(.013*center, .12, .50);
            double total = 0., sx = 0., sy = 0., sd = 0.;
            // Each bincount visits this tile's points in exactly this order.
            for (int i = 0; i < n; ++i) {
                const Point &p = points[i];
                const double error = (p.d - center)/cutoff;
                const double inlier = std::max(0., 1. - error*error);
                const double weight = inlier*inlier;
                total += weight;
                sx += p.x*weight;
                sy += p.y*weight;
                sd += p.d*weight;
            }
            if (total >= 3.) {
                votes[kept] = sx/total;
                votes[Cells + kept] = sy/total;
                votes[2*Cells + kept] = sd/total;
                ++kept;
            }
        }
    }
    return kept;
}
