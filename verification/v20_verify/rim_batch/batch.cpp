// Standalone verifier only. Keep the production projection, interpolation
// and valid halo. The original stereo_columns entry is a differential oracle.
#include "strip_rows.cpp"

namespace {
// NumPy's contiguous double reduction: eight lanes per leaf, split on
// multiples of eight. Never strip zero-weight positions from these sums.
double reduce(const double *a, int n) {
    if (n > 128) {
        const int mid = (n/2) & ~7;
        return reduce(a, mid) + reduce(a+mid, n-mid);
    }
    double s = -0.;
    int i = 0;
    if (n >= 8) {
        double u[8];
        for (int j=0; j<8; ++j) u[j]=a[j];
        for (i=8; i+7<n; i+=8)
            for (int j=0; j<8; ++j) u[j]+=a[i+j];
        s=((u[0]+u[1])+(u[2]+u[3]))+((u[4]+u[5])+(u[6]+u[7]));
    }
    for (; i<n; ++i) s+=a[i];
    return s;
}
constexpr int capacity=384, angles=19, limit=220;
struct Key { int mid, left, right; };
constexpr int rows=51;

// The median has a definite sign only if at least 26 differences carry it.
// The original test also needs at least 26 valid, agreeing derivatives
// per eye for the median energy to be nonzero.
double strength(const int *diff, int sign, const double *levels) {
    int hist[21]{};
    double sum=0.;
    for (int i=0;i<rows;++i) {
        const int v=std::min(20,std::max(0,diff[i]*sign));
        ++hist[v];
        sum+=levels[v];
    }
    int k=0, count=hist[0];
    while (count<=rows/2) count+=hist[++k];
    return std::sqrt(levels[k]*(sum/rows));
}
}

extern "C" __declspec(dllexport) int batch_profiles(
        const double* x, const double* weights, int n, const double* triples,
        const int* groups, int m, int unique, const double* factor,
        const double* implied, double* output) {
    if (n<6 || n>capacity || m<1 || m>limit || unique<1 || unique>12) return -1;
    Key keys[limit];
    int saved=0;
    for (int j=0; j<m; ++j) {
        const int g=groups[j];
        if (g<0 || g>=unique) return -1;
        const double a=triples[3*j]+2., b=triples[3*j+1], c=triples[3*j+2]-2.;
        int nl=0, nr=0, active[capacity];
        double w[capacity];
        for (int i=0;i<n;++i) {
            const bool left=x[i]>a && x[i]<=b, right=x[i]>b && x[i]<c;
            w[i]=left || right ? weights[i] : 0.;
            if (left || right) active[nl+nr]=i;
            nl+=left; nr+=right;
        }
        // At a fixed middle each side's eligible subsets are nested. Equal
        // counts give equal ordered masks, including equal-x duplicates.
        keys[j]={g,nl,nr};
        int r=0;
        while (r<j && (keys[r].mid!=g || keys[r].left!=nl || keys[r].right!=nr)) ++r;
        double* dest=output+3*angles*j;
        if (r<j) {
            std::copy_n(output+3*angles*r, 3*angles, dest);
            ++saved;
            continue;
        }
        double u[capacity], v[capacity];
        for (int k=0;k<angles;++k) {
            const double* f=factor+(g*angles+k)*n;
            const double* d=implied+(g*angles+k)*n;
            const int used=nl+nr;
            for (int h=0;h<used;++h) u[h]=d[active[h]];
            // Outside the mask the reference uses 1e4. The caller verifies
            // every implied disparity is below that sentinel before entry.
            if (used) std::nth_element(u,u+used/2,u+used);
            double peak=used ? u[used/2] : 1.e4;
            for (int pass=0;pass<2;++pass) {
                for (int i=0;i<n;++i) {
                    const double residual=(peak*f[i]-x[n+i])/.18;
                    u[i]=w[i]/(1.+residual*residual);
                    v[i]=d[i]*u[i];
                }
                peak=reduce(v,n)/std::max(.01,reduce(u,n));
            }
            for (int i=0;i<n;++i) {
                const double residual=std::abs(peak*f[i]-x[n+i])/.43;
                const double t=std::max(0.,1.-residual*residual);
                const double mass=t*t*w[i];
                u[i]=x[i]<=b ? mass : 0.;
                v[i]=x[i]>b ? mass : 0.;
            }
            dest[k]=reduce(u,n);
            dest[angles+k]=reduce(v,n);
            dest[2*angles+k]=peak;
        }
    }
    return saved;
}

extern "C" __declspec(dllexport) int batch_transitions(
        const double* model, const byte* l, const byte* r, const double* x,
        const double* z, const double* level, double baseline, int width,
        int reach, double* scores) {
    if (width<5 || width>=32767 || reach<0 || reach>6 || !(baseline>0.)) return 1;
    for (int k=0;k<14;++k)
        if (k!=11 && k!=13 && model[k]!=model[k+14]) return 1;
    double energies[21];
    for (int k=0;k<=20;++k) energies[k]=k/20.;
    Pair ring[5][rows];
    for (int shift=-reach;shift<=reach;++shift) {
        for (int j=0;j<width;++j) {
            Pair* current=ring[j%5];
            const double a=z[j]+shift;
            for (int i=0;i<rows;++i)
                if (!project(model,l,r,x[j],level[i]*a/baseline,a,current[i])) return 2;
            if (j<4 || scores[j-4]>=1.) continue;
            const Pair* prev=ring[(j-4)%5];
            int dl[rows], dr[rows], pl=0,nl=0,pr=0,nr=0;
            for (int i=0;i<rows;++i) {
                const int left=current[i].left-prev[i].left;
                const int right=current[i].right-prev[i].right;
                pl+=left>0; nl+=left<0; pr+=right>0; nr+=right<0;
                dl[i]=(current[i].inside_left && prev[i].inside_left) ? left : 0;
                dr[i]=(current[i].inside_right && prev[i].inside_right) ? right : 0;
            }
            const int sign=pl>25 && pr>25 ? 1 : (nl>25 && nr>25 ? -1 : 0);
            if (!sign) continue;
            const double left=strength(dl,sign,energies);
            if (left>scores[j-4])
                scores[j-4]=std::max(scores[j-4],std::min(left,strength(dr,sign,energies)));
        }
    }
    return 0;
}
