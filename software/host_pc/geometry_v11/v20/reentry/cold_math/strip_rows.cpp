// Same VGA projection as the measured-floor nomination. Never a tracker.
#include "cold_scan.cpp"

namespace {
constexpr int width = 56;

// For the even middle pair a 28/28 split requires the two values nearest zero.
int median_sign(const int* x) {
    int pos=0, neg=0;
    for (int j=0; j<width; ++j) {
        pos += x[j]>0;
        neg += x[j]<0;
    }
    if (pos!=28 || neg!=28) return (pos>=28)-(neg>=28);
    int low=-256, high=256;
    for (int j=0; j<width; ++j) {
        if (x[j]<0) low = std::max(low,x[j]);
        else high = std::min(high,x[j]);
    }
    return (low+high>0)-(low+high<0);
}

double strength(const int* left, const int* right) {
    const int median=median_sign(left);
    // Keep NumPy's contiguous, 56-element pairwise reduction.
    double sum[8]{};
    for (int j=0; j<width; ++j) {
        const int l=left[j], r=right[j];
        const int sign=(l>0)-(l<0);
        const double value = l*r>0 ? std::min(1.,std::min(std::abs(l),std::abs(r))/24.) : 0.;
        sum[j&7] += value*(sign==median ? 1. : .88);
    }
    const double low=(sum[0]+sum[1])+(sum[2]+sum[3]);
    const double high=(sum[4]+sum[5])+(sum[6]+sum[7]);
    return (low+high)/width;
}
}

extern "C" __declspec(dllexport) int strip_boundary(
        const double* model, const byte* l, const byte* r,
        const double* x, const double* front, const double* back,
        const double* level, const double* prior, int rows, int upper,
        double baseline, double* selected) {
    if (!model || !l || !r || !x || !front || !back || !level || !prior ||
        rows<1 || rows>101 || !selected || !(baseline>0.)) return -1;
    for (int k=0; k<14; ++k)
        if (k!=11 && k!=13 && model[k]!=model[k+14]) return -1;
    int choice=rows;
    double best=-1.;
    for (int i=0; i<rows; ++i) {
        // Visit the strongest prior first. Preserve argmax's original tie order.
        const int k=rows/2+((i&1) ? -(i+1)/2 : i/2);
        const double* a=upper && level[k]>0. ? back : front;
        // Omitting intensity work must never hide a ray behind the camera.
        // Since the response is a mean of values in [0,1], prior[k] is a
        // rigorous upper bound even for an ideal edge.
        if (prior[k]<best || (prior[k]==best && k>choice)) {
            for (int j=0; j<width; ++j) {
                const double y=level[k]*a[j]/baseline;
                if (!(x[j]*model[2]-(y+1.45)*model[5]+model[8]>0.) ||
                    !(x[j]*model[2]-(y-1.45)*model[5]+model[8]>0.)) return -2;
            }
            continue;
        }
        int left[width], right[width];
        for (int j=0; j<width; ++j) {
            const double y=level[k]*a[j]/baseline;
            Pair p{},q{};
            if (!project(model,l,r,x[j],y+1.45,a[j],p) ||
                !project(model,l,r,x[j],y-1.45,a[j],q)) return -2;
            left[j]=(p.inside_left && q.inside_left) ? p.left-q.left : 0;
            right[j]=(p.inside_right && q.inside_right) ? p.right-q.right : 0;
        }
        const double score=strength(left,right)*prior[k];
        if (score>best || (score==best && k<choice)) {
            best=score;
            choice=k;
        }
    }
    *selected=best;
    return choice;
}
