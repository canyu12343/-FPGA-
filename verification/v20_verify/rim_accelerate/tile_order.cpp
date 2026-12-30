// Private differential experiment. Select exactly the stable upper median
// of measured residuals in every 7x7 VGA cell, including ties across rows.
#include <algorithm>
#include <cmath>
#include <cstdint>

extern "C" __declspec(dllexport) int tile_order(
        const std::int64_t* x, const std::int64_t* y, const double* residual,
        const unsigned char* good, int n, std::int64_t* out, int capacity) {
    constexpr int groups=(640+6)/7, side=7;
    if (!x || !y || !residual || !good || !out || n<1 || n>640*480 || capacity<0)
        return -1;
    int counts[groups]{}, cells[groups][side*side], row=-1, count=0;
    auto less=[residual](int a, int b) {
        return residual[a]<residual[b] || (residual[a]==residual[b] && a<b);
    };
    // np.nonzero provides row-major indices. Flush in ascending tile order.
    for (int i=0; i<=n; ++i) {
        if (i<n && (x[i]<0 || x[i]>=640 || y[i]<0 || y[i]>=480)) return -1;
        const int current=i<n ? int(y[i]/side) : 480;
        if (current<row) return -1;
        if (current!=row) {
            for (int j=0; j<groups; ++j) {
                const int size=counts[j];
                if (size>=3) {
                    if (count>=capacity) return -1;
                    int* a=cells[j];
                    std::nth_element(a,a+size/2,a+size,less);
                    out[count++]=a[size/2];
                }
                counts[j]=0;
            }
            row=current;
        }
        if (i<n && good[i]) {
            const int j=int(x[i]/side);
            if (counts[j]>=side*side || !std::isfinite(residual[i])) return -1;
            cells[j][counts[j]++]=i;
        }
    }
    return count;
}
