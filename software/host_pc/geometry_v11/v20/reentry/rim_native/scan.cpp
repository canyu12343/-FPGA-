// Use exactly the existing VGA stereo projection, rounding and validity halo.
#include "cold_scan.cpp"

namespace {
constexpr int rows=51;
struct Column {
    int positive=0, negative=0;
    int delta[rows];
    void sample(int row, int diff, bool valid) {
        // The sign is measured before masking in the original column scan.
        positive += diff>0;
        negative += diff<0;
        delta[row] = valid ? diff : 0;
    }
    int sign() const {
        return (positive>rows/2)-(negative>rows/2);
    }
    double response(int side, const double* levels) const {
        int bins[21]{};
        double sum=0.;
        for (int v:delta) {
            const int k=std::clamp(side*v,0,20);
            ++bins[k];
            sum+=levels[k];
        }
        // Odd row count. Values have already been clipped to 21 possibilities.
        int k=0, count=bins[0];
        while (count<=rows/2) count+=bins[++k];
        return std::sqrt(levels[k]*(sum/rows));
    }
};
constexpr int segments=7, samples=35, offsets=13;
}

extern "C" __declspec(dllexport) int rim_transitions(
        const double* model, const byte* left, const byte* right,
        const double* x, const double* disparity, const double* level,
        double baseline, int columns, int reach, double* scores) {
    if (!model || !left || !right || !x || !disparity || !level || !scores ||
        !(baseline>0.) || columns<5 || columns>=32767 || reach<0 || reach>6) return 1;
    for (int i=0; i<14; ++i)
        if (i!=11 && i!=13 && model[i]!=model[14+i]) return 1;
    double levels[21];
    for (int k=0; k<=20; ++k) levels[k]=k/20.;
    Pair ring[5][rows];
    for (int shift=-reach; shift<=reach; ++shift) {
        for (int j=0; j<columns; ++j) {
            const double a=disparity[j]+shift;
            Pair* current=ring[j%5];
            for (int i=0; i<rows; ++i)
                if (!project(model,left,right,x[j],level[i]*a/baseline,a,current[i])) return 2;
            if (j<4) continue;
            const Pair* old=ring[(j-4)%5];
            Column l,r;
            for (int i=0; i<rows; ++i) {
                l.sample(i,current[i].left-old[i].left,
                         current[i].inside_left && old[i].inside_left);
                r.sample(i,current[i].right-old[i].right,
                         current[i].inside_right && old[i].inside_right);
            }
            const int sign=l.sign();
            if (sign && sign==r.sign()) {
                const double first=l.response(sign,levels);
                if (first>scores[j-4])
                    scores[j-4]=std::max(scores[j-4],std::min(first,r.response(sign,levels)));
            }
        }
    }
    return 0;
}

// Project 35 points per edge along both normals. OpenCV still does the
// actual interpolation with BORDER_REPLICATE, using the same float32 maps.
extern "C" __declspec(dllexport) int rim_grid(
        const double* vertices, const std::int64_t* edges, const double* camera,
        const double* alpha, const double* normals, float* maps) {
    if (!vertices || !edges || !camera || !alpha || !normals || !maps) return 1;
    for (int edge=0; edge<segments; ++edge) {
        const auto i=edges[2*edge], j=edges[2*edge+1];
        if (i<0 || i>7 || j<0 || j>7) return 1;
        for (int k=0; k<samples; ++k) {
            double p[3];
            for (int d=0; d<3; ++d) {
                const double start=vertices[i*3+d];
                p[d]=start+(vertices[j*3+d]-start)*alpha[k];
            }
            if (!(p[2]>0.)) return 1;
            for (int eye=0; eye<2; ++eye) {
                const double u=(p[0]-camera[4]*eye)/p[2]*camera[0]+(camera[2]-eye*camera[5]);
                const double v=p[1]/p[2]*camera[1]+camera[3];
                const int index=eye*segments+edge;
                const double* n=normals+index*2;
                float* dst=maps+2*(index*samples+k)*offsets;
                for (int m=0; m<offsets; ++m) {
                    const double d=-3.+.5*m;
                    dst[2*m]=float(u+d*n[0]);
                    dst[2*m+1]=float(v+d*n[1]);
                }
            }
        }
    }
    return 0;
}

// All 256 possible binocular contrasts use the exact NumPy-generated prior.
extern "C" __declspec(dllexport) int rim_energy(
        const byte* input, const double* prior, double* output) {
    if (!input || !prior || !output) return 1;
    constexpr int points=segments*samples;
    for (int i=0; i<points; ++i) {
        const byte* l=input+i*offsets;
        const byte* r=l+points*offsets;
        double best=0.;
        for (int j=0; j<offsets-5; ++j) {
            const int a=l[j+5]-l[j], b=r[j+5]-r[j];
            if (a*b>0)
                best=std::max(best,prior[8*std::min(std::abs(a),std::abs(b))+j]);
        }
        output[i]=best;
    }
    return 0;
}
