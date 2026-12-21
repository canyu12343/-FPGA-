// Current-frame metric surface localisation. Reference: anchored.py and panels.py.
// Read the immutable packed OSC9 pixels directly. No acquisition, state or temporal fill.
// C++17. All exported functions validate the extent of every external buffer.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>
#if defined(_WIN32)
#define PGAPI __declspec(dllexport)
#else
#define PGAPI __attribute__((visibility("default")))
#endif

namespace {
constexpr int W=640,H=480,Stride=7;
constexpr double Pi=3.14159265358979323846;
constexpr std::size_t Input=W*H*Stride, State=48;
using std::min;
using std::max;
using Bytes=const unsigned char*;
enum Fault { InputInvalid=1, TooSparse, Mixed, Split, Unstable, EdgeOn,
             Small, WeakRim, FewPoints, Silhouette, Far, Print, Flat, Degenerate, Failure };
inline void need(bool ok,Fault error) { if (!ok) throw error; }
struct P { double x=0,y=0,z=0; };
P operator+(P a,P b) { return {a.x+b.x,a.y+b.y,a.z+b.z}; }
P operator-(P a,P b) { return {a.x-b.x,a.y-b.y,a.z-b.z}; }
P operator*(P a,double b) { return {a.x*b,a.y*b,a.z*b}; }
double dot(P a,P b) { return a.x*b.x+a.y*b.y+a.z*b.z; }
P cross(P a,P b) { return {a.y*b.z-a.z*b.y,a.z*b.x-a.x*b.z,a.x*b.y-a.y*b.x}; }
double length(P a) { return std::sqrt(dot(a,a)); }
P unit(P a) {
    const double s=length(a);
    need(s>1.e-9 && std::isfinite(s),Degenerate);
    return a*(1./s);
}
P read3(const double* a) { return {a[0],a[1],a[2]}; }
void save(double* r,P p) { r[0]=p.x; r[1]=p.y; r[2]=p.z; }

inline bool legal(int x,int y) { return x>=0 && x<W && y>=0 && y<H; }

struct Model {
    double fx,fy,cx,cy,B,dc,fb;
    Bytes image;
    Model(const double* cal,Bytes raw):
        fx(cal[0]),fy(cal[1]),cx(cal[2]),cy(cal[3]),B(cal[4]),dc(cal[5]),fb(fx*B),image(raw) {
        need(1.<fx && fx<1.e5 && 1.<fy && fy<1.e5 && std::abs(cx)<W*2 &&
             std::abs(cy)<H*2 && B>0. && B<2000. && std::abs(dc)<W,InputInvalid);
    }
    P ray(double x,double y) const {return {(x-cx)/fx,(y-cy)/fy,1.};}
    P project(P a,int eye=0) const {
        need(a.z>1.e-8,EdgeOn);
        return {(a.x-eye*B)/a.z*fx+cx-eye*dc,a.y/a.z*fy+cy,1.};
    }
    double q(int x,int y) const {
        if(!legal(x,y))return 0.;
        const auto b=image+Stride*(y*W+x);
        const int code=b[4]+256*b[5];
        return code>0 && code<6144 && (b[6]&18)==2 ? code/64. : 0.;
    }
    // Match cv::remap linear interpolation: coordinates are evaluated as
    // float, 5 fractional address bits, with integer luma rounding.
    int grey(P a,int eye) const {
        const float x=float(a.x),y=float(a.y);
        if(!(x>=1 && y>=1 && x<W-2 && y<H-2))return -1;
        const int j=int(std::lrint(x*32)),k=int(std::lrint(y*32)),u=j&31,v=k&31;
        const auto p=image+2+eye+Stride*(W*(k>>5)+(j>>5));
        const auto b=p+W*Stride;
        return ((32-v)*((32-u)*p[0]+u*p[Stride])+v*((32-u)*b[0]+u*b[Stride])+512)>>10;
    }
};

// Small dense systems only. Reject singular or non-finite fits.
template<int N>
void solve(double (&A)[N][N],double (&v)[N]) {
    for(int i=0;i<N;++i){
        int j=i;
        for(int r=i+1;r<N;++r)if(std::abs(A[r][i])>std::abs(A[j][i]))j=r;
        need(std::abs(A[j][i])>1.e-11,Degenerate);
        if(i!=j){
            for(int m=i;m<N;++m)std::swap(A[i][m],A[j][m]);
            std::swap(v[i],v[j]);
        }
        for(int k=i+1;k<N;++k){
            const double scale=A[k][i]/A[i][i];
            for(int m=i+1;m<N;++m)A[k][m]-=scale*A[i][m];
            v[k]-=scale*v[i];
        }
    }
    for(int i=N-1;i>=0;--i){
        for(int j=i+1;j<N;++j)v[i]-=A[i][j]*v[j];
        v[i]/=A[i][i];
        need(std::isfinite(v[i]),Degenerate);
    }
}
double quantile(std::vector<double>& a,double p) {
    need(!a.empty(),FewPoints);
    const double x=p*double(a.size()-1);
    const auto i=std::size_t(x);
    std::nth_element(a.begin(),a.begin()+i,a.end());
    const double first=a[i];
    if(x==i || i+1==a.size())return first;
    return first+(x-i)*(*std::min_element(a.begin()+i+1,a.end())-first);
}
struct Sample {
    int x,y;
    P ray;
    double d;
};
struct Plane {
    P n;
    double offset,noise;
};
Plane fit(const std::vector<Sample>& samples,const Model& cam) {
    std::vector<double> w(samples.size(),1.),errors(samples.size());
    P beta;
    double sigma=0.;
    for(int it=0;it<5;++it){
        double A[3][3]{},b[3]{};
        for(std::size_t i=0;i<samples.size();++i){
            const auto& v=samples[i];
            const double a[]={v.ray.x,v.ray.y,1.};
            for(int j=0;j<3;++j){
                const double t=w[i]*a[j];
                b[j]+=t*(v.d-cam.dc);
                for(int k=0;k<3;++k)A[j][k]+=t*a[k];
            }
        }
        solve(A,b);
        beta=read3(b);
        for(std::size_t i=0;i<samples.size();++i)
            errors[i]=std::abs(samples[i].d-cam.dc-dot(beta,samples[i].ray));
        sigma=max(.065,1.4826*quantile(errors,.5));
        if(it==4)break;
        for(std::size_t i=0;i<samples.size();++i){
            const double r=(samples[i].d-cam.dc-dot(beta,samples[i].ray))/(2.25*sigma);
            const double t=1./(1.+r*r);
            w[i]=t*t;
        }
    }
    Plane p{unit(beta),cam.fb/length(beta),sigma};
    need(p.n.z>.22,EdgeOn);
    return p;
}

struct Patch {
    std::vector<Sample> samples;
    std::vector<P> points;
    Plane plane;
    P u,v;
    double scale=0.,lo[2]{},hi[2]{};
};
void select(const Model& cam,const int* roi,Patch& rect) {
    const int x=roi[0],y=roi[1],X=roi[2],Y=roi[3];
    need(legal(x,y)&&legal(X,Y)&&X>x&&Y>y&&roi[4]>0,InputInvalid);
    const int step=max(1,int(std::sqrt((X-x+1)*(Y-y+1)/2600.)));
    const double reference=cam.fb/roi[4];
    int total=0;
    auto& pts=rect.samples;
    for(int j=y;j<=Y;j+=step)for(int i=x;i<=X;i+=step){
        const double d=cam.q(i,j);
        ++total;
        if(d>0 && std::abs(d-reference)<max(2.,.13*reference))pts.push_back({i,j,cam.ray(i,j),d});
    }
    need(pts.size()>=48 && double(pts.size())>=.24*total,TooSparse);
    const Plane first=fit(pts,cam);
    need(first.noise<.6,Mixed);
    pts.clear();
    const int l=max(x-22,0),t=max(y-22,0),r=min(X+22,W-1),b=min(Y+22,H-1);
    const int w=1+(r-l)/step,h=1+(b-t)/step;
    std::vector<unsigned char> mark(w*h);
    for(int j=0;j<h;++j)for(int i=0;i<w;++i){
        const int a=l+i*step,k=t+j*step;
        const double d=cam.q(a,k);
        const double pred=cam.fb*dot(cam.ray(a,k),first.n)/first.offset+cam.dc;
        mark[j*w+i]=(d>0 && std::abs(d-pred)<max(.45,3.*first.noise));
    }
    // Eight-connected components of a 3x3 dilation are equivalent to
    // connecting observed samples within three Chebyshev grid steps.
    std::vector<int> work,best;
    int nmax=0;
    for(int i=0;i<w*h;++i)if(mark[i]){
        int count=0;
        work.clear();work.push_back(i);mark[i]=0;
        for(std::size_t cur=0;cur<work.size();++cur){
            const int u=work[cur]%w,v=work[cur]/w;
            const int m=l+u*step,n=t+v*step;
            count+=(x<=m && m<=X && y<=n && n<=Y);
            for(int a=max(v-3,0);a<=min(v+3,h-1);++a)
                for(int z=max(u-3,0);z<=min(u+3,w-1);++z)
                    if(mark[a*w+z]){work.push_back(a*w+z);mark[a*w+z]=0;}
        }
        if(count>nmax){best=work;nmax=count;}
    }
    need(nmax>=48,Split);
    int x0=W,y0=H,x1=0,y1=0;
    std::sort(best.begin(),best.end());
    for(int k:best){
        const int i=l+(k%w)*step,j=t+(k/w)*step;
        pts.push_back({i,j,cam.ray(i,j),cam.q(i,j)});
        x0=min(x0,i); x1=max(x1,i); y0=min(y0,j); y1=max(y1,j);
    }
    auto& p=rect.plane;
    p=fit(pts,cam);
    need(p.noise<.50 && min(x1-x0,y1-y0)>=16,Unstable);
    std::vector<double> z;
    for(auto& a:pts){
        const double factor=dot(a.ray,p.n);
        need(factor>.08,EdgeOn);
        rect.points.push_back(a.ray*(p.offset/factor));
        z.push_back(p.offset/factor);
    }
    rect.scale=quantile(z,.5)/cam.fx;
}

void rectangle(Patch& r) {
    const auto n=r.plane.n;
    const P V=unit(cross(n,{1,0,0})),U=cross(V,n);
    std::vector<double> x(r.points.size()),y(x.size());
    auto fill=[&](P u,P v){
        for(std::size_t i=0;i<x.size();++i){x[i]=dot(r.points[i],u);y[i]=dot(r.points[i],v);}
    };
    double area=std::numeric_limits<double>::max();
    for(int k=-20;k<=20;++k){
        const double t=Pi*k/80.,co=std::cos(t),si=std::sin(t);
        const P u=U*co+V*si,v=V*co-U*si;
        fill(u,v);
        const double a=quantile(x,.0125),b=quantile(y,.0125);
        const double score=(quantile(x,.9875)-a)*(quantile(y,.9875)-b);
        if(score<area){area=score;r.u=u;r.v=v;}
    }
    need(area>0 && area<std::numeric_limits<double>::max(),Small);
    fill(r.u,r.v);
    r.lo[0]=quantile(x,.01);r.lo[1]=quantile(y,.01);
    r.hi[0]=quantile(x,.99);r.hi[1]=quantile(y,.99);
}

// Combine signed paired gradients as in panels.rim. For a correspondence
// supported by just one camera, the joint weight must be zero.
int rim(const Model& cam,const Patch& r,int j,double (&A)[5][5],double (&b)[5]) {
    constexpr int N=45, M=56, K=M-4;
    const int axis=j/2,sign=(j&1)?1:-1;
    const P B[]={r.u,r.v};
    const double s=r.scale,step=s<1. ? std::clamp(s*.6,.2,.7):s*.65;
    const double first=sign<0?r.lo[axis]:r.hi[axis];
    const int o=1-axis;
    const P line=r.plane.n*r.plane.offset+B[axis]*first;
    double grad[N][K]{},sum[K]{},coord[N]{};
    int valid[K]{};
    auto offset=[&](int i){return step*(i-18);};
    for(int i=0;i<N;++i){
        const double t=.08+.84*i/(N-1);
        coord[i]=r.lo[o]+t*(r.hi[o]-r.lo[o]);
        const auto a=line+B[o]*coord[i];
        int l[M],d[M];
        for(int k=0;k<M;++k){
            const auto f=a+B[axis]*(sign*step*(k-20));
            if(f.z<=0.){l[k]=d[k]=-1;continue;}
            l[k]=cam.grey(cam.project(f),0);
            d[k]=cam.grey(cam.project(f,1),1);
        }
        for(int k=0;k<K;++k){
            auto diff=[k](int* p){
                if(p[k]<0 || p[k+4]<0 || p[k+1]<0 || p[k+3]<0)return 0;
                return p[k+4]+2*p[k+3]-2*p[k+1]-p[k];
            };
            const int u=diff(l),v=diff(d);
            const double g=u*v>0 ? .25*min(std::abs(u),std::abs(v)):0.;
            grad[i][k]=g;
            sum[k]+=min(1.,g/24.);
            valid[k]+=g>=4.;
        }
    }
    double best=-1.,score=0.,x=0.;
    for(int k=0;k<K;++k){
        const double mass=(.65*sum[k]+.35*valid[k])/N;
        const double ratio=offset(k)/(15.*s);
        const double metric=mass/(1.+ratio*ratio);
        if(metric>best){best=metric;score=mass;x=offset(k);}
    }
    double w[N]{},target[N]{};
    int seen=0;
    for(int i=0;i<N;++i){
        double num=0.,den=0.,peak=0.;
        for(int k=0;k<K;++k)if(std::abs(offset(k)-x)<max(s*2.25,2.*step)){
            double g=grad[i][k];
            num+=g*g*offset(k);
            den+=g*g;
            peak=max(peak,g);
        }
        if(peak>4.){
            ++seen;
            w[i]=min(1.,std::sqrt(den)/28.);
            target[i]=sign*num/max(.01,den);
        }
    }
    if(score>=.26 && seen>=14)for(int i=0;i<N;++i){
        const double z=coord[i]-.5*(r.hi[o]+r.lo[o]);
        double row[5]={axis==0?z:-z,0.,0.,0.,0.};
        row[j+1]=1.;
        for(int m=0;m<5;++m){
            const double u=w[i]*row[m];
            b[m]+=u*target[i];
            for(int k=0;k<5;++k)A[m][k]+=u*row[k];
        }
    }
    return (score>=.3 && seen>=.48*N)?1:0;
}
void refine(const Model& cam,Patch& r) {
    int supported=0;
    for(int step=0;step<3;++step){
        double A[5][5]{},b[5]{};
        supported=0;
        for(int j=0;j<4;++j)supported+=rim(cam,r,j,A,b);
        const double maxspan=max(r.hi[0]-r.lo[0],r.hi[1]-r.lo[1]);
        A[0][0]+=.4*maxspan*maxspan;
        for(int k=1;k<5;++k)A[k][k]+=.08;
        solve(A,b);
        const double t=-std::clamp(b[0],-.05,.05),co=std::cos(t),si=std::sin(t);
        const double x=.5*(r.lo[0]+r.hi[0]),y=.5*(r.lo[1]+r.hi[1]);
        const double dx=x*co+y*si-x,dy=y*co-x*si-y;
        P u=r.u,v=r.v;
        r.u=u*co+v*si;
        r.v=v*co-u*si;
        r.lo[0]+=b[1]+dx;r.hi[0]+=b[2]+dx;
        r.lo[1]+=b[3]+dy;r.hi[1]+=b[4]+dy;
    }
    need(supported==4,WeakRim);
    need(min(r.hi[0]-r.lo[0],r.hi[1]-r.lo[1])>max(3.,10.*r.scale),Small);
}

// Store only bounded, transient geometry. A second call checks the dense
// support on an OpenCV polygon using the same rasterisation as the reference.
void summarise(const Model& cam,const Patch& r,double* out) {
    const P a=r.plane.n*r.plane.offset+r.u*r.lo[0]+r.v*r.lo[1];
    const P x=r.u*(r.hi[0]-r.lo[0]),y=r.v*(r.hi[1]-r.lo[1]);
    const P corners[]={a,a+x,a+x+y,a+y};
    for(int j=0;j<4;++j){
        for(int eye=0;eye<2;++eye){
            const auto pos=cam.project(corners[j],eye);
            need(pos.x>=4 && pos.x<=W-5 && pos.y>=4 && pos.y<=H-5,WeakRim);
        }
        save(out+3*j,corners[j]);
    }
    P xy,xyz;
    int count=0;
    for(std::size_t i=0;i<r.samples.size();++i){
        const auto& s=r.samples[i];
        const double u=dot(r.points[i],r.u),v=dot(r.points[i],r.v);
        if(u<r.lo[0]||u>r.hi[0]||v<r.lo[1]||v>r.hi[1])continue;
        need(s.d>cam.dc,EdgeOn);
        const double z=cam.fb/(s.d-cam.dc);
        xyz=xyz+s.ray*z;
        xy=xy+P{double(s.x),double(s.y),0.};
        ++count;
    }
    need(count>=80,FewPoints);
    need(count>=.90*r.samples.size(),WeakRim);
    save(out+12,r.plane.n);save(out+15,xyz*(1./count));
    out[18]=xy.x/count;out[19]=xy.y/count;out[20]=count;
    out[21]=r.plane.offset;out[22]=r.plane.noise;out[23]=r.scale;
}

void support(const Model& cam,double* out,Bytes mask) {
    const P n=read3(out+12),a=read3(out);
    const double offset=out[21],sig=out[22];
    const P u=read3(out+3)-a,v=read3(out+9)-a;
    const double lu=dot(u,u),lv=dot(v,v);
    need(offset>0 && lu>1.e-9 && lv>1.e-9,Degenerate);
    bool tile[60]{};
    int count=0,cells=0,total=0;
    for(int k=0;k<W*H;++k)if(mask[k]){
        ++total;
        const int x=k%W,y=k/W;
        const double d=cam.q(x,y);
        if(!d)continue;
        const auto ray=cam.ray(x,y);
        const double z=dot(ray,n);
        if(!(z>1.e-9) || std::abs(cam.fb*z/offset+cam.dc-d)>=max(.45,3.*sig))continue;
        const auto xyz=ray*(offset/z)-a;
        const int cx=int(std::clamp(10.*dot(xyz,u)/lu,0.,9.));
        const int cy=int(std::clamp(6.*dot(xyz,v)/lv,0.,5.));
        if(!tile[cy*10+cx]){tile[cy*10+cx]=true;++cells;}
        ++count;
    }
    need(cells>=36 && count>.20*total,WeakRim);
    out[24]=cells/60.;out[25]=double(count)/total;
}

void exterior(const Model& cam,double* out) {
    const auto n=read3(out+12);
    const double s=out[23],lim=max(.6,3.5*out[22]);
    int inner=0,farther=0;
    for(int i=0;i<4;++i){
        const auto a=read3(out+i*3),edge=read3(out+(i+1)%4*3)-a;
        const auto outside=unit(cross(edge,n));
        int seen=0,unknown=0,behind=0;
        for(int j=0;j<49;++j){
            const auto at=a+edge*(.1+.8*j/48.);
            bool hit=false,repeated=false,far=false;
            for(int k : {-9,-6,12,17,22}){
                const auto pos=cam.project(at+outside*(s*k));
                if(!(pos.x>-1 && pos.x<W && pos.y>-1 && pos.y<H))continue;
                const int x=int(std::nearbyint(pos.x)),y=int(std::nearbyint(pos.y));
                const double d=cam.q(x,y);
                if(!d)continue;
                const double diff=d-cam.dc-cam.fb*dot(cam.ray(x,y),n)/out[21];
                if(k<0)hit|=std::abs(diff)<=lim;
                else {repeated|=std::abs(diff)<=lim;far|=diff<-lim;}
            }
            seen+=hit;unknown+=repeated;behind+=far;
        }
        need(unknown<.5*49,Flat);
        out[26+3*i]=seen/49.;out[27+3*i]=unknown/49.;out[28+3*i]=behind/49.;
        inner+=seen>=.20*49;
        farther+=behind>=.25*49;
    }
    need(farther>=2,Far);
    need(inner>=3,Print);
}
} // namespace

// raw byte count, calibration scalars, and result scalars are independent.
// Observation remains read-only even for stale camera input or invalid disparity.
extern "C" PGAPI int face_v11(Bytes raw,std::size_t size,const double* camera,std::size_t ncam,
                         const int* roi,std::size_t nroi,double* out,std::size_t count) noexcept {
    if(!raw||!camera||!roi||!out||size!=Input||ncam!=6||nroi!=5||count!=State)return InputInvalid;
    try{
        Model cam(camera,raw);
        Patch r;
        select(cam,roi,r);
        rectangle(r);
        refine(cam,r);
        summarise(cam,r,out);
        return 0;
    }catch(Fault e){return e;}catch(...){return Failure;}
}
extern "C" PGAPI int verify_v11(Bytes raw,std::size_t size,const double* camera,std::size_t ncam,
                         double* out,std::size_t count,Bytes mask,std::size_t bytes) noexcept {
    if(!raw||!camera||!mask||!out||size!=Input||ncam!=6||count!=State||bytes!=W*H)return InputInvalid;
    try{
        Model cam(camera,raw);
        for(int i=0;i<24;++i)need(std::isfinite(out[i])&&std::abs(out[i])<1.e8,InputInvalid);
        support(cam,out,mask);
        exterior(cam,out);
        return 0;
    }catch(Fault e){return e;}catch(...){return Failure;}
}
