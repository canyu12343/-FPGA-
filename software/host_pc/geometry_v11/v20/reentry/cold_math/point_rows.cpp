// VGA optical nomination. Keep the original double-precision operation order
// including divisions by the same residual scale and separate products.
#include <cmath>
#include <cstddef>
#include <cstring>

namespace {
struct Pose {
    double axes[3][3], points[8][3], jac[8][3][9], dv[3][3][3], vertical[3], x[9];
};
struct Pixel {
    double coord[2], derivative[2][9];
};
inline double dot(const double* a, const double* b) {
    // The three-column 'ij,ij->i' contraction reduces the two SSE2 lanes.
    // The strided 'ij,ijk->ik' contraction below instead visits 0,1,2.
    return (a[0]*b[0]+a[2]*b[2])+a[1]*b[1];
}
}

extern "C" __declspec(dllexport) int point_rows(
        const double* model, const double* edges, std::size_t ne,
        const double* rays, std::size_t nr, const double* packed,
        double* residual, double (*jac)[9]) {
    if (!model || !edges || !rays || !packed || !residual || !jac) return 1;
    static_assert(sizeof(Pose) == 288*sizeof(double), "unexpected pose padding");
    Pose frame;
    std::memcpy(&frame, packed, sizeof(frame));
    const Pose* pose = &frame;
    const double b = model[5], fb = model[0]*b;
    for (int eye=0; eye<2; ++eye) {
        Pixel p[8];
        for (int i=0; i<8; ++i) {
            const double* pt = pose->points[i];
            for (int d=0; d<2; ++d) {
                const double center = model[2+d]-(d==0 ? eye*model[4] : 0.);
                const double uv = (pt[d]-(d==0 ? eye*b : 0.))/pt[2]*model[d] + center;
                p[i].coord[d] = uv;
                for (int k=0; k<9; ++k)
                    p[i].derivative[d][k] = (pose->jac[i][d][k]*model[d]
                               -(uv-center)*pose->jac[i][2][k])/pt[2];
            }
        }
        for (std::size_t n=0; n<ne; ++n) {
            const double* edge = edges+7*n;
            const int a = static_cast<int>(edge[0]), z = static_cast<int>(edge[1]);
            if (a<0 || a>7 || z<0 || z>7) return 1;
            const double vx = p[z].coord[0]-p[a].coord[0];
            const double vy = p[z].coord[1]-p[a].coord[1];
            const double dx = edge[2+2*eye]-p[a].coord[0];
            const double dy = edge[3+2*eye]-p[a].coord[1];
            const double norm = std::sqrt(vx*vx+vy*vy);
            const double length = norm<1.e-10 ? 1.e-10 : norm;
            const double nx = -vy/length, ny = vx/length;
            const double along = (dx*vx+dy*vy)/(length*length);
            const auto row = eye*ne+n;
            residual[row] = (dx*nx+dy*ny)/edge[6];
            for (int k=0; k<9; ++k) {
                const double gx = p[a].derivative[0][k];
                const double gy = p[a].derivative[1][k];
                const double ux = gx + (p[z].derivative[0][k]-gx)*along;
                const double uy = gy + (p[z].derivative[1][k]-gy)*along;
                jac[row][k] = -(nx*ux+ny*uy)/edge[6];
            }
        }
    }
    double distance[3], dg[3][9];
    for (int j=0; j<3; ++j) {
        const int i = static_cast<int>(model[6+j]);
        if (i<0 || i>7) return 1;
        const double* norm = pose->axes[j];
        const double* p = pose->points[i];
        distance[j] = dot(p,norm);
        for (int k=0; k<9; ++k) {
            const auto& v = pose->jac[i];
            dg[j][k] = (norm[0]*v[0][k]+norm[1]*v[1][k])+norm[2]*v[2][k];
        }
        for (int k=0; k<3; ++k) {
            const auto& v = pose->dv[j];
            // Original dv is strided (72,8,24): the reduced axis is contiguous.
            dg[j][3+k] += (p[0]*v[0][k]+p[2]*v[2][k])+p[1]*v[1][k];
        }
    }
    for (std::size_t n=0; n<nr; ++n) {
        const double* r = rays+6*n;
        const int j = static_cast<int>(r[3]);
        if (j<0 || j>2) return 1;
        if (!(std::abs(distance[j])>1.)) return 2;
        const double code = fb*dot(r,pose->axes[j])/distance[j];
        const auto row = 2*ne+n;
        residual[row] = (code-r[4])*r[5];
        for (int k=0; k<9; ++k) {
            double g = -code*dg[j][k];
            if (k>=3 && k<6) {
                const auto& v = pose->dv[j];
                const int i = k-3;
                g += fb*((r[0]*v[0][i]+r[2]*v[2][i])+r[1]*v[1][i]);
            }
            jac[row][k] = g/distance[j]*r[5];
        }
    }
    const std::size_t prior = 2*ne+nr;
    const double* v = pose->vertical;
    const double* n = model+9;
    const auto& d = pose->dv[0];
    for (int i=0; i<3; ++i) {
        const int a=(i+1)%3, z=(i+2)%3;
        residual[prior+i] = (v[a]*n[z]-v[z]*n[a])/.0087;
        for (int k=0; k<3; ++k)
            jac[prior+i][k+3] = (d[a][k]*n[z]-d[z][k]*n[a])/.0087;
    }
    // The floor mean and BLAS dot products stay on the original Python path.
    residual[prior+4] = pose->x[2]/.22;
    for (int i=0; i<2; ++i) residual[prior+5+i] = pose->x[i]/3.;
    for (int i=0; i<3; ++i) {
        residual[prior+7+i] = pose->x[3+i]/model[12];
        residual[prior+10+i] = pose->x[6+i]/5.;
    }
    return 0;
}
