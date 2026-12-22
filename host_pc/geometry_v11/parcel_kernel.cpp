// VGA/D96 rigid geometry on an already validated OSC9 exposure. All distance
// evidence is FPGA Q6. Luma guides boundaries, never disparity generation.
// Local types, checked pixel access and linear solver follow face_v11.cpp.
#include <numeric>
#include <utility>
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
constexpr std::size_t Input=W*H*Stride, State=112;
using std::min;
using std::max;
using Bytes=const unsigned char*;
enum Fault { InputInvalid=1, TooSparse, Mixed, Split, Unstable, EdgeOn,
             Small, WeakRim, FewPoints, Silhouette, Far, Print, Flat, Degenerate, Failure,
             Table, Vertical, Roof, Cut, Adjacent, Back, Occlusion, Interior };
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

using Values=std::vector<double>;
using Steps=std::vector<Sample>;
inline double sq(double a){return a*a;}
inline double sigma(Values &v){
    const double m=quantile(v,.5);
    for(double &a:v)a=std::abs(a-m);
    return max(1./64.,1.4826*quantile(v,.5));
}
struct Least {
    double A[3][3]{},b[3]{};
    int total=0;
    void add(P a,double d,double w=1.){
        double v[]={a.x,a.y,a.z};
        for(int j=0;j<3;j++){
            b[j]+=v[j]*(w*d);
            for(int k=0;k<3;k++)A[j][k]+=v[j]*v[k]*w;
        }
        ++total;
    }
    P result(){solve(A,b);return {b[0],b[1],b[2]};}
};
struct Desk {P n;double b,sd;int inliers;};
double thresh(double d){return std::clamp(d*.008,.10,.36);}
double prior(const Sample &s){return .65+.6*(s.y>H*.56)+.2*(std::abs(s.x-W*.5)>W*.33);}
Desk floor_fit(const Model &c){
    Steps a;
    for(int y=5;y<H;y+=10)for(int x=5;x<W;x+=10){
        const double q=c.q(x,y),d=q-c.dc;
        if(q>0&&d>c.fb/9000.&&d<c.fb/135.)a.push_back({x,y,c.ray(x,y),d});
    }
    need(a.size()>=215,Table);
    // Deterministic triples. Scan spatially separated hypotheses only.
    std::uint32_t rng=741;
    auto pick=[&]()->const Sample&{
        rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;
        return a[(std::uint64_t(rng)*a.size())>>32];
    };
    double best=0.;P h;
    const auto stride=max(std::size_t(1),a.size()/750);
    for(int j=0;j<196;j++){
        const Sample &i=pick(),&k=pick(),&l=pick();
        const P t=cross(k.ray,l.ray);
        const double det=dot(i.ray,t);
        if(std::abs(det)<.008)continue;
        const P p=(t*i.d+cross(l.ray,i.ray)*k.d+cross(i.ray,k.ray)*l.d)*(1./det);
        const double m=length(p);
        if(p.y<=.35*m||p.z<=.04*m||std::abs(p.x)>.55*m)continue;
        double score=0.;
        for(std::size_t o=0;o<a.size();o+=stride){
            const auto &s=a[o];
            const double f=1.-sq((dot(s.ray,p)-s.d)/thresh(s.d));
            if(f>0.)score+=prior(s)*f;
        }
        if(score>best){best=score;h=p;}
    }
    need(best>0.,Table);
    Values errs;errs.reserve(a.size());
    double sd=0.;
    for(int step=0;step<5;step++){
        errs.clear();
        int l=W,r=0,t=H,b=0,lower=0;
        for(auto &s:a){
            double e=dot(s.ray,h)-s.d;
            if(std::abs(e)>=thresh(s.d))continue;
            errs.push_back(e);l=min(l,s.x);r=max(r,s.x);t=min(t,s.y);b=max(b,s.y);
            lower+=s.y>H*.55;
        }
        need(errs.size()>=50&&errs.size()>=.12*a.size()&&r-l>W*.42&&b-t>H*.19&&lower>=30,Table);
        sd=sigma(errs);
        if(step==4)break;
        double scale=std::clamp(2.6*sd,.035,.21);
        Least fit;
        for(const auto &s:a){
            double residual=dot(s.ray,h)-s.d;
            if(std::abs(residual)<thresh(s.d))
                fit.add(s.ray,s.d,prior(s)/(1.+sq(residual/scale)));
        }
        h=fit.result();
    }
    const P before=h;
    // Keep support tied to the measured floor, never to the lowest room point.
    Steps dense;
    const double range=max(.125,5.*sd),scale=max(.0625,1.7*sd);
    dense.reserve(12000);
    for(int y=0;y<H;y+=3)for(int x=0;x<W;x+=3){
        double q=c.q(x,y),d=q-c.dc;
        if(q<=0.||d<=0.)continue;
        P r=c.ray(x,y);
        if(std::abs(dot(r,h)-d)<2.*range)dense.push_back({x,y,r,d});
    }
    int area=0;
    for(int step=0;step<6;step++){
        Least fit;
        for(const auto &s:dense){
            double e=s.d-dot(s.ray,h);
            if(std::abs(e)<range)fit.add(s.ray,s.d,1./sq(1.+sq(e/scale)));
        }
        need(fit.total>=100,Table);
        area=fit.total;h=fit.result();
    }
    P n=unit(h)*-1.;
    need(dot(n,unit(before))<-.995&&std::abs(length(before)/length(h)-1.)<.08&&n.y<-.35&&n.z<0.,Table);
    return {n,c.fb/length(h),sd,area};
}


// Fast optical candidates are deliberately independent of the FPGA's
// nearest connected component. A cable or table corner may be nearer.
struct Rect {double l,t,r,b,score;};
using Rects=std::vector<Rect>;
Rects proposals(const Model &c){
    constexpr int S=3,w=W/S,h=H/S,N=w*h;
    std::vector<unsigned char> y(N);
    std::array<int,256> hist{},mid{};
    int flat=0;
    double all=0.;
    for(int j=0;j<h;j++)for(int i=0;i<w;i++){
        const auto p=c.image+7*(3*j*W+3*i)+2;
        int z=0;
        for(int k=0;k<3;k++){
            const auto b=p+k*7*W;
            z+=b[0]+b[7]+b[14];
        }
        const int v=(z+4)/9;
        y[j*w+i]=v;hist[v]++;all+=v;
        if(i>=w/3&&i<w*2/3&&j>=h/3&&j<h*2/3){mid[v]++;flat++;}
    }
    int n=0,otsu=0;
    double sum=0.,best=0.;
    for(int k=0;k<256;++k){
        n+=hist[k];sum+=hist[k]*k;
        if(n==0||n>=N)continue;
        double val=sq(n*all-N*sum)/(double(n)*(N-n));
        if(val>best){best=val;otsu=k;}
    }
    auto percentile=[](const std::array<int,256>& v,int a){
        int j=0;
        while(j<255&&a>v[j]){a-=v[j];++j;}
        return j;
    };
    const int bright=percentile(hist,96*N/100);
    const int dark=percentile(hist,4*N/100);
    const int centre=percentile(mid,flat/2);
    // One level per sign is usually enough. Group runs instead of flood
    // filling every pixel of the background separately at every threshold.
    int thresholds[]={centre,otsu,(centre+bright)/2,(centre+dark)/2,bright,dark,
                      percentile(mid,9*flat/10),percentile(mid,flat/10)};
    struct Node {int link,x0,x1,y0,y1,area;};
    Rects items;
    std::vector<Node> nodes;
    nodes.reserve(8192);
    auto root=[&](int j){
        while(nodes[j].link!=j){
            nodes[j].link=nodes[nodes[j].link].link;
            j=nodes[j].link;
        }
        return j;
    };
    for(int l=0;l<int(sizeof(thresholds)/sizeof(thresholds[0]));l++){
        const int th=thresholds[l];
        bool seen=false;
        for(int k=0;k<l;k++)if(std::abs(th-thresholds[k])<3)seen=true;
        if(seen||th<=2||th>=253)continue;
        for(int sign:{0,1}){
            nodes.clear();
            std::array<int,w> prev{},cur{};
            prev.fill(-1);
            for(int j=0;j<h;j++){
                cur.fill(-1);
                const auto p=y.data()+j*w;
                int x=0;
                while(x<w){
                    if((p[x]>th)!=sign){++x;continue;}
                    const int x0=x;
                    while(x<w&&(p[x]>th)==sign)++x;
                    const int x1=x-1;
                    int id=-1;
                    for(int k=max(0,x0-1);k<=min(w-1,x1+1);k++){
                        if(prev[k]<0)continue;
                        int r=root(prev[k]);
                        if(id<0){id=r;continue;}
                        if(id==r)continue;
                        Node &a=nodes[id],&b=nodes[r];
                        a.x0=min(a.x0,b.x0);a.y0=min(a.y0,b.y0);
                        a.x1=max(a.x1,b.x1);a.y1=max(a.y1,b.y1);
                        a.area+=b.area;b.link=id;
                    }
                    if(id<0){
                        id=int(nodes.size());
                        nodes.push_back({id,x0,x1,j,j,0});
                    }
                    Node &a=nodes[id];
                    a.x0=min(a.x0,x0);a.x1=max(a.x1,x1);
                    a.y1=j;a.area+=x-x0;
                    std::fill(cur.begin()+x0,cur.begin()+x,id);
                }
                prev=cur;
            }
            for(int k=0;k<int(nodes.size());k++){
                const Node &a=nodes[k];
                if(a.link!=k||a.x0<2||a.y0<2||a.x1>=w-2||a.y1>=h-2)continue;
                int dx=a.x1-a.x0+1,dy=a.y1-a.y0+1,area=dx*dy;
                if(min(dx,dy)<6||max(dx,dy)>9*min(dx,dy)||a.area<area*.55||
                    a.x0>=w*2/3||a.x1<w/3||a.y0>=h*2/3||a.y1<h/3)continue;
                double d2=sq(((a.x0+a.x1+1)*.5-w*.5)/w)+sq(((a.y0+a.y1+1)*.5-h*.5)/h);
                const double score=sq(double(a.area)/area)*std::sqrt(area)/(1.+18.*d2);
                items.push_back({double(a.x0*S),double(a.y0*S),
                                 double((a.x1+1)*S-1),double((a.y1+1)*S-1),score});
            }
        }
    }
    std::sort(items.begin(),items.end(),[](const Rect &a,const Rect &b){return a.score>b.score;});
    Rects out;
    for(auto &r:items){
        bool same=false;
        for(auto &j:out)if(max({std::abs(j.l-r.l),std::abs(j.r-r.r),
                              std::abs(j.t-r.t),std::abs(j.b-r.b)})<=max(5.,.09*min(r.r-r.l,r.b-r.t)))same=true;
        if(!same)out.push_back(r);
        if(out.size()>=6)break;
    }
    return out;
}


struct Frame {
    P o,u,v,w;
    double step,left,right,top,offset,residual,lowU,highU,highV;
    P map(double x,double y,double z=0.) const{return o+u*x+v*y+w*z;}
};
Frame panel(const Model &c,const Desk &d,Rect r){
    const int border=std::clamp(int(std::min(r.r-r.l,r.b-r.t)*.10),4,10);
    P v=d.n,ez=unit(cross(v,{1.,0.,0.})),ex=unit(cross(ez,v));
    Steps samples;
    int inside=0;
    const int stride=std::clamp(int(std::sqrt((r.r-r.l)*(r.b-r.t)/2000.)),1,9);
    for(int y=int(r.t)+border;y<=r.b-border;y+=stride){
        for(int x=int(r.l)+border;x<=r.r-border;x+=stride){
            ++inside;
            const double q=c.q(x,y);
            if(q<=0.||q<=c.dc)continue;
            P ray=c.ray(x,y);
            const double a=q-c.dc;
            samples.push_back({x,y,ray,a});
        }
    }
    need(samples.size()>=36&&samples.size()>=inside*.20,TooSparse);
    Values err(samples.size());
    P t{};
    double scale=1.;
    // Only two coefficients since the plane contains the vertical direction.
    for(int step=0;step<=6;step++){
        double A[2][2]{},b[2]{};
        for(std::size_t j=0;j<samples.size();j++){
            const auto &s=samples[j];
            const double a=dot(s.ray,ex),z=dot(s.ray,ez);
            const double wt=step>0?1./sq(1.+sq((s.d-dot(s.ray,t))/(scale*2.5))):1.;
            A[0][0]+=a*a*wt;A[0][1]+=a*z*wt;A[1][1]+=z*z*wt;
            b[0]+=wt*a*s.d;b[1]+=wt*z*s.d;
        }
        A[1][0]=A[0][1];solve(A,b);
        t=ex*b[0]+ez*b[1];
        for(std::size_t k=0;k<samples.size();k++)
            err[k]=std::abs(samples[k].d-dot(samples[k].ray,t));
        scale=max(.06,1.4826*quantile(err,.5));
    }
    need(scale<=.6,Mixed);
    P w=unit(t),u=unit(cross(w,v));
    double offset=c.fb/length(t);
    need(w.z>.18,Vertical);
    Least test;
    int relief=0;double low=1.e10,high=-1.e10;
    for(const auto &s:samples){
        if(std::abs(s.d-dot(s.ray,t))>=max(.25,3.*scale))continue;
        test.add(s.ray,s.d);
        const double h=dot(s.ray,v)*c.fb/s.d+d.b;
        low=min(low,h);high=max(high,h);
        if(s.d>(-c.fb/d.b)*dot(s.ray,v)+max(.12,2*d.sd))++relief;
    }
    need(test.total>=samples.size()*.58&&relief>.55*test.total,Mixed);
    need(std::abs(dot(v,unit(test.result())))<.25,Vertical);
    P o=w*offset-v*d.b;
    double a=1.e10,b=-1.e10,h=-1.e10;
    for(double x:{r.l,r.r})for(double y:{r.t,r.b}){
        P ray=c.ray(x,y);
        need(dot(ray,w)>.1,EdgeOn);
        P pt=ray*(offset/dot(ray,w))-o;
        a=min(a,dot(pt,u));b=max(b,dot(pt,u));h=max(h,dot(pt,v));
    }
    double mid=.5*(a+b);
    o=o+u*mid;
    double size=o.z/c.fx;
    need(size>0&&min(b-a,h)>16.*size&&high-low>.24*h,Small);
    // The corners of an axis-aligned image proposal can lie on the
    // desk, lid or a return face. Test the recovered span against
    // independent Q6 inliers of this plane instead of those corners.
    Values xs,ys;
    for(const auto &s:samples){
        if(std::abs(s.d-dot(s.ray,t))>=max(.25,3.*scale))continue;
        const double scale_ray=dot(s.ray,w);
        if(scale_ray<=.10)continue;
        P r=s.ray*(offset/scale_ray)-o;
        xs.push_back(dot(r,u));
        ys.push_back(dot(r,v));
    }
    need(xs.size()>=20,TooSparse);
    return {o,u,v,w,size,a-mid,b-mid,h,offset,scale,
            quantile(xs,.03),quantile(xs,.97),quantile(ys,.97)};
}
struct Peak {double pos,score,fraction;};
using Peaks=std::vector<Peak>;
// Sample signed gradient profiles across the same physical line in both eyes.
// Alternate polarity is allowed on different strips, never between the two eyes.
Peaks scan(const Model &c,P a,P b,P n,double lo,double hi,double step,int count=45){
    need(step>1.e-8&&hi-lo>6*step&&hi-lo<1500*step&&count>=12&&count<=67,WeakRim);
    const int width=int(std::ceil((hi-lo)/step));
    Values score(width),levels(width);
    std::vector<unsigned char> energy(width*count);
    std::vector<int> grey(2*(width+4));
    for(int j=0;j<count;++j){
        P start=a+(b-a)*(.08+.84*j/(count-1.));
        for(int k=0;k<width+4;++k){
            P z=start+n*(lo+(k-2)*step);
            for(int eye=0;eye<2;++eye){
                grey[2*k+eye]=z.z<=0?-1:c.grey(c.project(z,eye),eye);
            }
        }
        for(int k=0;k<width;k++){
            const int *x=grey.data()+k*2;
            if(min(min(x[0],x[1]),min(x[8],x[9]))<0)continue;
            int l=x[8]+2*x[6]-2*x[2]-x[0],r=x[9]+2*x[7]-2*x[3]-x[1];
            if(l*r<=0)continue;
            int g=min(std::abs(l),std::abs(r));
            energy[k*count+j]=static_cast<unsigned char>(min(255,g));
            score[k]+=.65*min(g/96.,1.)+(g>=16?.35:0.);
            levels[k]+=(g>16);
        }
    }
    std::vector<int> peaks;
    for(int i=1;i<width-1;i++){
        if(score[i]>=score[i-1]&&score[i]>score[i+1]&&score[i]>=.24*count&&levels[i]>=.32*count)
           peaks.push_back(i);
    }
    std::stable_sort(peaks.begin(),peaks.end(),[&](int i,int j){return score[i]>score[j];});
    Peaks results;
    for(int i:peaks){
        Values shifts;
        for(int j=0;j<count;++j){
            if(energy[i*count+j]<=16)continue;
            double sx=0.,sw=0.;
            for(int k=max(0,i-2);k<=min(width-1,i+2);++k){
                double w=sq(energy[k*count+j]);
                sx+=w*k;sw+=w;
            }
            shifts.push_back(sx/sw);
        }
        results.push_back({lo+step*quantile(shifts,.5),score[i]/count,levels[i]/count});
        if(results.size()>=6)break;
    }
    need(!results.empty(),WeakRim);return results;
}
double joint(const Model &c,const Peaks &a,double step,P u,P v,P n){
    const auto &p=a[0];
    for(const auto &k:a){
        const double w=std::abs(k.pos-p.pos);
        if(k.score<.60*p.score||min(p.fraction,k.fraction)<.5||w<=1.5*step||w>8*step)continue;
        const double ds=min(.75*step,.28*w);
        int signs[2]{};
        for(int i=0;i<41;i++){
            const P h=u+(v-u)*(.1+.8*i/40.);
            for(int eye=0;eye<2;eye++){
                auto val=[&](double f){
                    return c.grey(c.project(h+n*f,eye),eye);
                };
                const int v0=val(k.pos-ds),v1=val(k.pos+ds),v2=val(p.pos-ds),v3=val(p.pos+ds);
                if(min(min(v0,v1),min(v2,v3))>=0&&(v0-v1)*(v2-v3)<-12)signs[eye]++;
            }
        }
        if(min(signs[0],signs[1])>=21)return (k.pos+p.pos)*.5;
    }
    return p.pos;
}


// All vertex orderings use bit 0 for vertical, bit 1 for the visible span,
// bit 2 for the measured thickness direction. Hot loop checks remain in C++.
struct Parcel {
    P A,u,v,w;
    double L,Ht,D;
    P corner(int i)const{return A+u*((i&2)?L:0.)+v*((i&1)?Ht:0.)+w*((i&4)?D:0.);}
};
struct Range {
    int x0=W,y0=H,x1=0,y1=0;
    void add(P t){
        need(t.x>=3&&t.x<W-3&&t.y>=3&&t.y<H-3,Cut);
        x0=min(x0,int(std::floor(t.x)));y0=min(y0,int(std::floor(t.y)));
        x1=max(x1,int(std::ceil(t.x)));y1=max(y1,int(std::ceil(t.y)));
    }
};
Range region(const Model &c,const Parcel &p,int lo,int hi,int stride=1){
    Range a;
    for(int i=lo;i<hi;i+=stride){
        auto x=p.corner(i);
        a.add(c.project(x));auto v=c.project(x,1);
        need(v.x>=3&&v.x<W-3&&v.y>=3&&v.y<H-3,Cut);
    }
    return a;
}
int verify_face(const Model &c,const Parcel &p,double *out){
    const Range a=region(c,p,0,4);
    const double z=dot(p.A,p.w),pad=4.*p.A.z/c.fx;
    int actual=0,used=0,ok=0,cells[3][3]{};
    const double ux=dot(p.A,p.u),vy=dot(p.A,p.v);
    for(int y=a.y0;y<=a.y1;y++)for(int x=a.x0;x<=a.x1;x++){
        const P r=c.ray(x,y);
        const double g=dot(r,p.w);
        if(g<=.05)continue;
        const double k=z/g,s=dot(r,p.u)*k-ux,t=dot(r,p.v)*k-vy;
        if(s<pad||s>=p.L-pad||t<pad||t>=p.Ht-pad)continue;
        ++actual;
        const double q=c.q(x,y);
        if(!q||q<=c.dc)continue;
        ++used;
        if(std::abs((q-c.dc)-c.fb/k)<1.){
            ++ok;cells[int(s*3./p.L)][int(t*3./p.Ht)]++;
        }
    }
    need(actual>=80&&used>=max(40.,actual*.20)&&ok>=max(40.,used*.55),FewPoints);
    int support=0,cols=0,rows=0;
    for(int i=0;i<3;i++)for(int j=0;j<3;j++)if(cells[i][j]>=3){
        ++support;cols|=1<<i;rows|=1<<j;
    }
    need(support>=5&&cols==7&&rows==7,Split);

    // Reject an internal rectangle when the measured front continues
    // beyond the proposed left/right boundary. Use disjoint rows.
    for(int sign:{-1,1}){
        int visible=0,still=0;
        const P on=p.A+p.u*(sign<0?0.:p.L);
        for(int k=0;k<27;k++){
            P base=on+p.v*(p.Ht*(.1+.8*k/26.));
            int n=0,coplanar=0;
            for(double jump:{9.,13.,17.}){
                P pt=base+p.u*(sign*jump*base.z/c.fx);
                if(pt.z<=0)continue;
                auto uv=c.project(pt);
                const int x=int(std::lrint(uv.x)),y=int(std::lrint(uv.y));
                double q=c.q(x,y);if(q<=0.||q<=c.dc)continue;
                n++;coplanar+=std::abs(q-c.dc-c.fb*dot(c.ray(x,y),p.w)/z)<.50;
            }
            visible+=n>0;
            still+=coplanar>=2;
        }
        out[sign<0?82:83]=still;
        need(visible<12||2*still<=visible,Interior);
    }
    for(int i=0;i<4;i++)save(out+3*i,p.corner(i));
    out[24]=p.L;out[25]=p.Ht;out[27]=ok;out[28]=used;
    return ok;
}
Parcel visible_panel(const Model &c,const Frame &f,double *out,Peaks &crest,bool use_plane){
    double s=f.step,r=min(.35*(f.right-f.left),max(18.*s,.15*(f.right-f.left)));
    auto edge=[&](double x){
        Peaks p=scan(c,f.o,f.map(0,f.top),f.u,x-r,x+r,.55*s);
        need(p[0].fraction>.40,WeakRim);
        return p[0].pos;
    };
    const double l=edge(f.left),h=edge(f.right);
    const double width=h-l;
    if(out[66]==1){out[72]=f.left;out[73]=f.right;out[74]=l;out[75]=h;out[76]=s;out[77]=f.top;}
    double tolerance=2.*s;
    out[84]=f.lowU;out[85]=f.highU;out[86]=f.highV;
    if(use_plane){
        need(l<=f.lowU+tolerance&&h>=f.highU-tolerance&&width>16*s,Interior);
    }else{
        need(l<=f.left+.10*(f.right-f.left)&&h>=f.right-.10*(f.right-f.left)&&width>16*s,Interior);
    }
    const P a=f.map(l,0),b=f.map(h,0);
    Peaks foot=scan(c,a,b,f.v,-10*s,10*s,.55*s);
    crest=scan(c,a,b,f.v,use_plane?min(f.top*.77,f.highV-2*s):f.top*.77,f.top+max(.24*f.top,20*s),.55*s);
    need(min(foot[0].fraction,crest[0].fraction)>.40,WeakRim);
    const double base=joint(c,foot,s,a,b,f.v),top=joint(c,crest,s,a,b,f.v);

    need(top-base>=16*s&&std::abs(base)<min(9*s,.15*(top-base)),Adjacent);
    out[29]=base;out[30]=top;out[31]=s;out[32]=f.residual;
    Parcel p={f.map(l,base),f.u,f.v,f.w,width,top-base,0.};
    verify_face(c,p,out);
    return p;
}
double response(const Model &c,const Parcel &p){
    const P k=(p.corner(1)+p.corner(3))*.5;
    const double scale=k.z/c.fx;
    need(k.z>0&&dot(k,p.v)<0,Roof);
    const double slope=length(c.project(k+p.w*scale)-c.project(k));
    need(slope>.1,Roof);
    return scale/slope;
}
void initial_roof(const Model &c,Parcel &p,double *out){
    double u=response(c,p);
    auto rear=scan(c,p.corner(1),p.corner(3),p.w,6.6*u,2*max(p.Ht,p.L),.55*u);
    need(rear[0].fraction>.45&&(rear.size()<2||rear[1].score<.88*rear[0].score),Back);
    p.D=rear[0].pos;
    out[33]=u;out[34]=rear[0].fraction;out[35]=p.D;
}
void refine_roof(const Model &c,Parcel &p,double *out){
    // Independent 11x11 tiles avoid overcounting a single ZNCC window.
    Range a=region(c,p,1,8,2);
    const P start=p.corner(1);
    const double s=start.z/c.fx;
    const int stride=1+a.x1/11-a.x0/11;
    std::vector<Values> tiles((1+a.y1/11-a.y0/11)*stride);
    int n=0;double lo=1.,hi=0.;
    const double roof=dot(start,p.v),k0=dot(start,p.u),k1=dot(start,p.w);
    for(int y=a.y0;y<=a.y1;++y)for(int x=a.x0;x<=a.x1;++x){
        const double q=c.q(x,y);if(!q||q<=c.dc)continue;
        P ray=c.ray(x,y);
        const double g=dot(ray,p.v);if(g>=-.01)continue;
        const double t=roof/g;
        P delta=ray*t-start;
        const double i=dot(delta,p.u),j=dot(delta,p.w);
        if(i<2.*s||p.L-i<2.*s||j<2.*out[33]||p.D-j<2.*out[33])continue;
        P real=ray*(c.fb/(q-c.dc));
        double dh=dot(real,p.v)-roof;
        double x0=(dot(real,p.u)-k0)/p.L,x1=(dot(real,p.w)-k1)/p.D;
        if(std::abs(dh)>=min(.16*p.Ht,8*s)||x0<0.||x0>1.||x1<=0.||x1>=1.25)continue;
        tiles[(y/11-a.y0/11)*stride+x/11-a.x0/11].push_back(dh);
        lo=min(lo,x0);hi=max(hi,x0);++n;
    }
    Values centers;
    for(auto &tile:tiles)if(tile.size()>=3)centers.push_back(quantile(tile,.5));
    need(n>=24&&centers.size()>=4&&hi-lo>.5,Roof);
    const double shift=quantile(centers,.5);
    for(auto &a:centers)a=std::abs(a-shift);
    const double mad=quantile(centers,.5);
    need(mad<3*s,Roof);
    p.Ht+=shift;
    const double v=response(c,p);
    auto r=scan(c,p.corner(1),p.corner(3),p.w,max(3*v,p.D*.5),p.D*1.6,.5*v);
    need(r[0].fraction>.45&&r[0].pos>0.,Back);
    p.D=r[0].pos;
    out[33]=v;out[34]=r[0].fraction;
    out[36]=centers.size();out[37]=shift;out[38]=mad;
}


// Foreground-vs-table and absolute depth support in non-overlapping cells.
// Empty/eroded borders never count as positive evidence.
void solid(const Model &c,const Desk &desk,const Parcel &p,double *out){
    const Range a=region(c,p,0,8);
    const int dx=a.x1-a.x0+1,dy=a.y1-a.y0+1;
    need(dx>=10&&dy>=10&&p.D>0.,Small);
    const double base[]={dot(p.A,p.u),dot(p.A,p.v),dot(p.A,p.w)};
    const double size[]={p.L,p.Ht,p.D};
    std::vector<float> expect(dx*dy);
    for(int y=a.y0;y<=a.y1;++y)for(int x=a.x0;x<=a.x1;++x){
        P ray=c.ray(x,y);double g[]={dot(ray,p.u),dot(ray,p.v),dot(ray,p.w)};
        double front=0.,back=1.e20;
        for(int k=0;k<3&&front<back;k++){
            if(std::abs(g[k])<1.e-10)g[k]=std::copysign(1.e-10,g[k]);
            const double l=base[k]/g[k],h=(base[k]+size[k])/g[k];
            front=max(front,min(l,h));back=min(back,max(l,h));
        }
        if(front>0.&&front<back)expect[(y-a.y0)*dx+x-a.x0]=float(c.fb/front);
    }
    int valid=0,good=0,all=0,sep=0,votes=0;
    int counts[9]{},rise[9]{},seen[9]{};
    const double sigma=max(2./64.,desk.sd);
    Values diff;diff.reserve(dx*dy/2);
    for(int y=3;y<dy-3;++y)for(int x=3;x<dx-3;++x){
        const float *ptr=expect.data()+y*dx+x;
        if(!*ptr||!ptr[3*dx-3]||!ptr[3*dx+3]||!ptr[-3*dx-3]||!ptr[-3*dx+3])continue;
        double q=c.q(a.x0+x,a.y0+y);if(!q||q<=c.dc)continue;
        double d=q-c.dc,delta=std::abs(d-*ptr);
        int t=3*(y*3/dy)+x*3/dx;
        valid++;diff.push_back(delta);
        if(delta<1.){good++;counts[t]++;}
        const double floor=-c.fb*dot(c.ray(a.x0+x,a.y0+y),desk.n)/desk.b;
        if(floor<=0.)continue;
        all++;
        if(*ptr-floor<2*sigma)continue;
        sep++;seen[t]++;
        if(d-floor>=2*sigma&&d-floor>.5*(*ptr-floor)&&delta<1.){rise[t]++;votes++;}
    }
    int cells=0,wins=0,r=0,l=0;
    for(int i=0;i<9;i++){
        cells+=counts[i]>0;
        if(seen[i]>=3&&rise[i]*2>seen[i]){wins++;r|=1<<(i/3);l|=1<<(i%3);}
    }
    need(valid>=24&&good*2>valid&&cells>=4,Silhouette);
    need(sep>=max(24,all/4)&&votes*2>sep&&wins>=4&&(r&(r-1))&&(l&(l-1)),Flat);
    out[40]=valid;out[41]=good;out[42]=cells;out[43]=quantile(diff,.5);
    out[44]=all;out[45]=sep;out[46]=votes;out[47]=wins;
}
void top_test(const Model &c,const Parcel &p,double *out){
    Range a=region(c,p,1,8,2);
    P pt=p.corner(1);
    double h=dot(pt,p.v);
    const double inset=3.*pt.z/c.fx;
    Values error;int good=0,tile[8]{};
    for(int y=a.y0;y<=a.y1;y++)for(int x=a.x0;x<=a.x1;x++){
        const double q=c.q(x,y);if(!q||q<=c.dc)continue;
        P ray=c.ray(x,y);
        double g=dot(ray,p.v);if(g>=-.01)continue;
        double z=h/g;P delta=ray*z-pt;
        double t=dot(delta,p.u),s=dot(delta,p.w);
        if(t<inset||p.L-t<inset||s<3.*out[33]||p.D-s<3.*out[33])continue;
        double diff=std::abs(q-c.dc-c.fb/z);
        error.push_back(diff);
        if(diff<1.){++good;++tile[int(t*4./p.L)+4*int(s>.5*p.D)];}
    }
    int cells=0,rear=0;
    for(int j=0;j<8;++j){
        cells+=tile[j]>=3;
        if(j>=4)rear+=tile[j]>=3;
    }
    int confirmed=0,conflict=0,known=0;
    for(int i=0;i<53;i++){
        const P t=p.corner(5)+p.u*(p.L*(.08+i*.84/52.));
        const P uv=c.project(t);
        const P v=unit(c.project(t+p.w*(.1*p.D))-uv);
        bool far=false,near=false;
        for(double k:{10.,15.,20.}){
            const P probe=uv+v*k;
            double q=c.q(int(std::lrint(probe.x)),int(std::lrint(probe.y)));
            if(!q||q<=c.dc)continue;
            if(c.fb/t.z+c.dc-q>1.)far=true;
            else near=true;
        }
        confirmed+=far;known+=near||far;conflict+=near&&!far;
    }
    out[48]=error.size();out[49]=good;out[50]=cells;out[51]=rear;
    out[52]=confirmed/53.;out[53]=error.empty()?0.:quantile(error,.5);
    out[54]=known;out[55]=conflict;
    need(good>=20&&good>=.20*error.size()&&cells>=4&&rear>=2&&confirmed>.30*53,Occlusion);
}
void locate(const Model &c,double *out,int mode){
    Desk d=floor_fit(c);
    save(out+60,d.n);out[63]=d.b;out[64]=d.sd;out[65]=d.inliers;
    const Rects hints=proposals(c);
    need(!hints.empty(),Silhouette);
    int visits=0;Fault lost=TooSparse;
    for(auto r:hints){
        visits++;
        if(visits==1){out[78]=r.l;out[79]=r.t;out[80]=r.r;out[81]=r.b;}
        try{
            Frame f=panel(c,d,r);
            out[66]=visits;out[67]=r.l;out[68]=r.t;out[69]=r.r;out[70]=r.b;
            Peaks peaks;
            Parcel base=visible_panel(c,f,out,peaks,mode>=2);
            out[71]=1.;
            Fault why=WeakRim;
            Values starts{base.Ht};
            if(mode>=2)for(const auto &k:peaks)if(k.fraction>.40 && k.pos>=f.highV-2.*f.step &&
                 std::abs(k.pos-(base.Ht+out[29]))>f.step)starts.push_back(k.pos-out[29]);
            // A roof can create two strong horizontal edges. Each proposed
            // front crease must still pass all binocular and Q6 checks on
            // its own. Never promote the outer silhouette directly to a box.
            std::array<double,State> winner;
            bool found=false,conflict=false;
            int valid=0;
            for(size_t j=0;j<starts.size();++j){
                std::array<double,State> trial;
                std::copy_n(out,State,trial.begin());
                double *t=trial.data();
                try{
                    Parcel body=base;
                    body.Ht=starts[j];
                    need(body.Ht>=16.*f.step,Small);
                    initial_roof(c,body,t);
                    if(mode)refine_roof(c,body,t);
                    top_test(c,body,t);
                    solid(c,d,body,t);
                    verify_face(c,body,t);
                    for(int i=4;i<8;i++)save(t+3*i,body.corner(i));
                    t[26]=body.D;
                    t[71]=2.;
                    t[87]=double(starts.size());
                    t[88]=double(j);
                    t[89]=starts[j]+t[29];
                    // Two peaks may converge to the same physical fold.
                    // A disagreement exceeding two pixels is unresolved.
                    if(found&&(std::abs(t[25]-winner[25])>2*f.step||
                        std::abs(t[26]-winner[26])>2*max(t[33],winner[33])))conflict=true;
                    if(!found||t[53]<winner[53])winner=trial;
                    found=true;++valid;
                }catch(Fault failure){why=failure;}
            }
            if(!found)throw why;
            need(!conflict,Back);
            winner[90]=valid;
            std::copy_n(winner.begin(),State,out);
            return;
        }catch(Fault reason){
            if(out[71]>0.)throw;
            if(visits==1)lost=reason;
        }
    }
    throw lost;
}
}
extern "C" PGAPI int parcel_now(const std::uint8_t *raw,std::size_t size,
        const double *cal,std::size_t nc,double *output,std::size_t len,int mode){
    if(!raw||!cal||!output||size!=Input||nc!=6||len!=State||mode<0||mode>2)return InputInvalid;
    std::fill_n(output,State,0.);
    try{
        const Model c(cal,raw);
        locate(c,output,mode);
        return 0;
    }catch(Fault e){return int(e);}
    catch(...){return Failure;}
}
