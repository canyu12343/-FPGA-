// Optional binary mask accelerator. The detector's only input channels are
// the two packed 8-bit raw camera planes, read together from each OS frame.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace {
using U8 = std::uint8_t;
using U32 = std::uint32_t;
constexpr int W = 640, H = 480, W2 = W/2-2, H2 = H/2-2;
constexpr int N = W2*H2, K = ((W2+2)/3)*((H2+2)/3), MAX_SUM = 36*255;
static_assert(MAX_SUM < 65536 && K%2 == 0, "sum or median width");

inline U32 pair(const U8* src) {
    return U32(src[0]) | (U32(src[1]) << 16);
}

// All 6x6 windows start at even coordinates. First reduce 2x2 cells, then
// sum 3x3 cells in a line buffer. Each lane is at most 9180, so no carry
// can cross the 16-bit camera boundary.
template<class Visit>
void scan(const U8* data, Visit visit) {
    U32 buffer[3][W2];
    for (int y = 0; y < H/2; ++y) {
        auto row = buffer[y%3];
        U32 cells[W/2];
        for (int x = 0; x < W/2; ++x) {
            const U8* pixel = data+(y*W+x)*14;
            cells[x] = pair(pixel)+pair(pixel+7)+pair(pixel+W*7)+pair(pixel+W*7+7);
        }
        for (int x = 0; x < W2; ++x)
            row[x] = cells[x]+cells[x+1]+cells[x+2];
        if (y >= 2)
            for (int x = 0; x < W2; ++x)
                visit((y-2)*W2+x, buffer[0][x]+buffer[1][x]+buffer[2][x]);
    }
}

float median(float* data) {
    float* middle = data+K/2;
    std::nth_element(data, middle, data+K);
    return .5f*(*middle + *std::max_element(data, middle));
}

int threshold(const float* samples, U8* mask) {
    float sparse[K];
    int count = 0;
    for (int y = 0; y < H2; y += 3)
        for (int x = 0; x < W2; x += 3)
            sparse[count++] = samples[y*W2+x];
    const float center = median(sparse);
    if (std::abs(center) > 4.f)
        return -2;
    for (float& v : sparse)
        v = std::abs(v-center);
    const double bound = 9.*std::max(1., 1.4826*median(sparse));
    int hit = 0;
    for (int y = 0; y < H2; ++y)
        for (int x = 0; x < W2; ++x) {
            const double err = double(samples[y*W2+x])-double(center);
            const bool hot = std::abs(err)/bound > 1.;
            mask[(y*2+3)*W+x*2+3] = U8(hot);
            hit |= int(hot);
        }
    return hit;
}
}

extern "C" __declspec(dllexport)
int pg200_anchor(const U8* raw, std::size_t bytes, U32* out, std::size_t n) {
    if (!raw || !out || bytes != W*H*7 || n != N)
        return -1;
    scan(raw, [out](int i, U32 z) { out[i] = z; });
    return 0;
}

extern "C" __declspec(dllexport)
int pg200_changes(const U8* raw, std::size_t bytes, const U32* anchor, std::size_t n,
                  const float* table, std::size_t length, float* work, std::size_t count,
                  U8* masks, std::size_t n_mask) {
    if (!raw || !anchor || !table || !work || !masks || bytes != W*H*7 ||
        n != N || length != 2*MAX_SUM+1 || count != 2*N || n_mask != 2*W*H)
        return -1;
    std::memset(masks, 0, n_mask);
    bool valid = true;
    scan(raw, [&](int i, U32 z) {
        const int a = int(anchor[i] & 0xffff), b = int(anchor[i] >> 16);
        if (a > MAX_SUM || b > MAX_SUM) {
            valid = false;
            return;
        }
        work[i] = table[MAX_SUM+a-int(z & 0xffff)];
        work[N+i] = table[MAX_SUM+b-int(z >> 16)];
    });
    if (!valid)
        return -1;
    int left = threshold(work, masks);
    if (left < 0)
        return left;
    int right = threshold(work+N, masks+W*H);
    return right < 0 ? right : left+2*right;
}
