// Estimate a support plane and select a measured point using only XYZ8 records.
// The decoder has already verified the full frame and its paired cloud.
// This function has no image, model, nominal pose, size, past frame or label input.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace {
using Vec = std::array<double,3>;
constexpr int N = 8*1599;
constexpr int NX = 32, NY = 24;  // 20x20 pixel cells
constexpr int BINS = NX*NY;
constexpr int RECORD = 32;
constexpr double sq(double x){ return x*x; }
double dot(const Vec& p,const Vec& q){
    return p[0]*q[0]+p[1]*q[1]+p[2]*q[2];
}

struct Point {
    double x,y,z,d,h;
    int u,v,slot,cell;
    bool refined;
    double residual(const Vec& p) const {return d-(x*p[0]+y*p[1]+p[2]);}
};
struct Acc {
    double x=0.,y=0.,xx=0.,xy=0.,yy=0.,d=0.,xd=0.,yd=0.,w=0.;
    void add(double a,double b,double f,double t=1.){
        x+=a*t; y+=b*t; xx+=a*a*t; xy+=a*b*t; yy+=b*b*t;
        d+=f*t; xd+=a*f*t; yd+=b*f*t; w+=t;
    }
    bool solve(Vec& p) const {
        if(!(w>0.))return false;
        double aa=xx-x*x/w,bb=xy-x*y/w,cc=yy-y*y/w;
        double a=xd-x*d/w,b=yd-y*d/w;
        double det=aa*cc-bb*bb;
        if(!(det>1.e-12 && det>.02*aa*cc))return false;
        double h=(a*cc-b*bb)/det,v=(b*aa-a*bb)/det;
        p={h,v,(d-h*x-v*y)/w};
        return std::isfinite(p[2]);
    }
};
uint16_t word(const uint8_t* p){
    return (uint16_t(p[0])<<8)|uint16_t(p[1]);
}
int16_t coord(const uint8_t* p){
    return static_cast<int16_t>(word(p));
}
struct Product {
    std::vector<int> group;
    double score=0.,lo=0.,hi=0.,z=0.;
    int u0=640,v0=480,u1=0,v1=0;
};

struct Detector {
    std::vector<Point> pts;
    std::vector<int> anchors;
    Vec plane{};
    double fx,fb,height=0.;
    bool clear_zone;
    int vote=0;
    explicit Detector(double f,double b,bool zone):fx(f),fb(f*b),clear_zone(zone){}
    bool read(const uint8_t* bytes){
        std::array<int,BINS> central;
        central.fill(-1);
        std::array<int,BINS> dist;
        dist.fill(1000);
        pts.reserve(N);
        for(int i=0;i<N;++i){
            const uint8_t* s=bytes+8*i;
            if(s[0]==255)continue;
            const int col=s[0]%24;
            if(s[0]/24!=i%8 || (col!=3&&col!=9&&col!=15&&col!=21) ||
               (s[1]&18)!=2 || word(s+6)==0)return false;
            if((s[1]&0x53)!=0x43)continue; // bit 0 is the axial witness
            const int k=192*(i/8)+s[0], u=k%640, v=k/640;
            double z=word(s+6)*.25;
            if(z<170. || z>5300.)continue;
            double x=coord(s+2)*.25/z,y=coord(s+4)*.25/z;
            const int id=(v/20)*NX+u/20;
            const int merit=int(sq(u%20-10)+sq(v%20-10))+((s[1]&128)?0:36);
            if(merit<dist[id]){
                dist[id]=merit;central[id]=int(pts.size());
            }
            pts.push_back({x,y,z,fb/z,0.,u,v,i,id,(s[1]&128)!=0});
        }
        for(int k:central)if(k>=0)anchors.push_back(k);
        return true;
    }
    bool physical(const Vec& p) const {
        // y is positive down. A visible support has an upward-facing normal,
        // possibly tilted by the roll of the camera. Rule out upright walls.
        const double n2=dot(p,p);
        return p[1]>0. && p[1]*p[1]>.20*n2 && p[0]*p[0]<.17*n2 &&
               p[2]>-.10*p[1] && n2>sq(fb/2000.) && n2<sq(fb/60.);
    }
    bool support(){
        if(anchors.size()<64)return false;
        uint32_t state=0xb85729d3u;
        auto pick=[&]()->const Point&{
            state=1664525u*state+1013904223u;
            return pts[anchors[(uint64_t(state)*anchors.size())>>32]];
        };
        double best=0.;
        for(int j=0;j<192;++j){
            const auto& a=pick();
            const auto& b=pick();
            const auto& c=pick();
            const double ux=b.x-a.x,uy=b.y-a.y,vx=c.x-a.x,vy=c.y-a.y;
            const double det=ux*vy-uy*vx;
            if(std::abs(det)*fx*fx<4800.)continue;
            const double h=((b.d-a.d)*vy-(c.d-a.d)*uy)/det;
            const double v=((c.d-a.d)*ux-(b.d-a.d)*vx)/det;
            Vec p{h,v,a.d-h*a.x-v*a.y};
            if(!physical(p))continue;
            double count=0.;
            for(int i:anchors){
                const Point& t=pts[i];
                const double r=t.residual(p)/(.24+.006*t.d);
                if(std::abs(r)<1.)count+=1.-r*r;
            }
            if(count>best){plane=p;best=count;}
        }
        if(best<36.)return false;
        for(int step=0;step<4;++step){
            Acc acc;
            for(const Point& t:pts){
                const double e=t.residual(plane)/(.25+.006*t.d);
                if(std::abs(e)<1.)acc.add(t.x,t.y,t.d,sq(1.-e*e));
            }
            if(!acc.solve(plane) || !physical(plane))return false;
        }
        int u0=640,u1=0,v0=480,v1=0;
        for(int i:anchors){
            const Point& t=pts[i];
            if(std::abs(t.residual(plane))>.24+.006*t.d)continue;
            ++vote;
            u0=std::min(t.u,u0); u1=std::max(t.u,u1);
            v0=std::min(t.v,v0); v1=std::max(t.v,v1);
        }
        if(vote<50 || 6*vote<int(anchors.size()) || u1-u0<220 || v1-v0<84)return false;
        height=fb/std::sqrt(dot(plane,plane));
        return true;
    }

    struct Union {
        std::vector<int> link;
        explicit Union(size_t n):link(n,-1){}
        int root(int i){
            int j=i;
            while(link[j]>=0)j=link[j];
            while(i!=j){int k=link[i];link[i]=j;i=k;}
            return j;
        }
        void join(int a,int b){
            a=root(a);b=root(b);
            if(a==b)return;
            if(link[a]>link[b])std::swap(a,b);
            link[a]+=link[b];link[b]=a;
        }
    };

    double quant(std::vector<double>& x,double fraction) const {
        auto ix=x.begin()+int(fraction*(x.size()-1));
        std::nth_element(x.begin(),ix,x.end());
        return *ix;
    }
    bool evaluate(Product& p){
        if(p.group.size()<18)return false;
        std::vector<double> zs,hs;
        zs.reserve(p.group.size());hs.reserve(p.group.size());
        double x0=640.;
        for(int k:p.group){
            const Point& t=pts[k];
            p.u0=std::min(p.u0,t.u);p.u1=std::max(p.u1,t.u);
            p.v0=std::min(p.v0,t.v);p.v1=std::max(p.v1,t.v);
            x0=std::min(x0,t.u-t.d);
            zs.push_back(t.z);hs.push_back(t.h);
        }
        int w=p.u1+1-p.u0,h=p.v1+1-p.v0;
        if(x0<9. || p.u1>630 || p.v0<9 || p.v1>470 ||
           std::min(w,h)<16 || std::max(w,h)>8*std::min(w,h))return false;
        const double fill=(24.*p.group.size())/(w*h);
        if(fill<.115)return false;
        p.lo=quant(hs,.05);
        p.hi=quant(hs,.90);
        p.z=quant(zs,.50);
        double dz=quant(zs,.95);
        double near=quant(zs,.05);
        if(p.hi<18. || dz>2.2*near)return false;
        // A visible item standing on the support must have an observed lower part.
        // Include a disparity allowance near the floor contact, where it can vanish.
        const double gap=height*p.z/fb;
        if(clear_zone){
            // A diagnostic search for a standing parcel within the 0.5-3 m cell.
            // Preserve the full occupied extent when checking for a crop. The
            // correspondence needs the image guard, ZNCC and axial support radii.
            const double guard=8.+5.+4.;
            if(x0<guard || p.u1>639.-guard || p.v0<guard || p.v1>479.-guard)return false;
            // Do not classify a distant wall as an item on the measuring surface.
            // The additional 5 percent is an acquisition tolerance, not an accuracy claim.
            if(p.z>3000.*1.05)return false;
            // A vertical extent has to clear the residual uncertainty at both ends.
            // gap is the visible height in mm corresponding to one disparity pixel.
            if(p.hi-p.lo<.75*gap)return false;
        }
        if(p.lo>.35*p.hi+gap*.8 || p.hi-p.lo<std::max(8.,gap*.25))return false;
        int low=0,high=0;
        for(int k:p.group) {
            const Point& t=pts[k];
            low+=2*t.u<p.u0+p.u1;
            high+=2*t.v<p.v0+p.v1;
        }
        const int count=int(p.group.size());
        if(6*std::min({low,high,count-low,count-high})<count)return false;
        p.score=std::sqrt(p.group.size())*std::min(1.,fill);
        return true;
    }
    std::vector<Product> groups(){
        // Spatial hash, single view. No resampled or filled points.
        Union sets(pts.size());
        std::array<int,BINS> head;
        head.fill(-1);
        std::vector<int> next(pts.size(),-1);
        for(int i=0;i<int(pts.size());++i){
            auto& p=pts[i];
            double residual=p.residual(plane);
            p.h=height*residual/p.d;
            if(residual<.42+.009*p.d || p.h<8. || p.h>1500. || p.z>4350.)continue;
            const int u=p.u/20,v=p.v/20;
            for(int j=std::max(0,v-1);j<=std::min(v+1,NY-1);++j){
                for(int k=std::max(0,u-1);k<=std::min(u+1,NX-1);++k){
                    for(int q=head[j*NX+k];q>=0;q=next[q]){
                        const auto& t=pts[q];
                        if(sq(t.u-p.u)+sq(t.v-p.v)>18*18 ||
                           std::abs(t.z-p.z)>20.+.04*(p.z+t.z))continue;
                        sets.join(i,q);
                    }
                }
            }
            next[i]=head[p.cell];head[p.cell]=i;
        }
        std::vector<int> label(pts.size(),-1);
        std::vector<Product> bins,good;
        for(int k:head){
            for(int i=k;i>=0;i=next[i]){
                const int r=sets.root(i);
                if(-sets.link[r]<18)continue;
                if(label[r]==-1){label[r]=int(bins.size());bins.emplace_back();}
                bins[label[r]].group.push_back(i);
            }
        }
        for(auto& c:bins)if(evaluate(c))good.emplace_back(std::move(c));
        std::sort(good.begin(),good.end(),[](const Product& a,const Product& b){
            if(a.score!=b.score)return a.score>b.score;
            return a.group.front()<b.group.front();
        });
        return good;
    }

    bool observe(const Product& g,double* out){
        const double cx=.5*(g.u0+g.u1),cy=.5*(g.v0+g.v1);
        const double a=2./(g.u1-g.u0+1),b=2./(g.v1-g.v0+1);
        auto proximity=[&](int i){
            return sq((pts[i].u-cx)*a)+sq((pts[i].v-cy)*b);
        };
        std::vector<int> candidates=g.group;
        int keep=std::min<int>(int(candidates.size()),24);
        std::partial_sort(candidates.begin(),candidates.begin()+keep,candidates.end(),
            [&](int i,int j){
                double x=proximity(i),y=proximity(j);
                return x==y ? i<j : x<y;
            });
        // The point being tested cannot contribute to its own depth fit.
        std::vector<Vec> local;
        local.reserve(96);
        int winner=-1,votes=0,used=0;
        double cost=1.e10,error=0.,noise=0.;
        for(int i=0;i<keep;++i){
            const int k=candidates[i];
            const auto& t=pts[k];
            const auto dist=proximity(k);
            if(dist>.58 || dist>cost)break;
            if(!t.refined)continue;
            local.clear();
            Acc fit;
            for(int ix:g.group){
                const Point& p=pts[ix];
                double dx=p.u-t.u,dy=p.v-t.v;
                double r=sq(dx)+sq(dy);
                if(r<36. || r>22.*22.)continue;
                local.push_back({dx,dy,p.d});
                fit.add(dx,dy,p.d);
            }
            Vec q{};
            if(local.size()<8 || !fit.solve(q))continue;
            for(int iter=0;iter<3;++iter){
                Acc update;
                for(const Vec& p:local){
                    double diff=p[2]-q[0]*p[0]-q[1]*p[1]-q[2];
                    update.add(p[0],p[1],p[2],1./(1.+sq(diff/.18)));
                }
                if(!update.solve(q))break;
            }
            const double limit=std::clamp(.0125*t.d,.08,.24);
            if(std::abs(t.d-q[2])>limit)continue;
            double e=0.;
            int total=0;
            bool sectors[4]={};
            for(const Vec& p:local){
                double diff=p[2]-q[0]*p[0]-q[1]*p[1]-q[2];
                if(std::abs(diff)>.30)continue;
                ++total;e+=diff*diff;
                sectors[(p[0]>=0.)+2*(p[1]>=0.)]=true;
            }
            if(total<8 || total<.67*local.size() ||
               int(sectors[0])+sectors[1]+sectors[2]+sectors[3]<3)continue;
            const double sigma=std::sqrt(e/total);
            if(sigma>.18)continue;
            const double merit=dist+.07*sq((t.d-q[2])/limit)+.04*sq(sigma/.18);
            if(merit<cost){
                winner=k;cost=merit;votes=total;used=int(local.size());
                error=t.d-q[2];noise=sigma;
            }
        }
        if(winner<0)return false;
        const auto& p=pts[winner];
        out[16]=p.slot;out[17]=p.u;out[18]=p.v;out[19]=p.h;
        out[20]=votes;out[21]=used;out[22]=error;out[23]=noise;
        return true;
    }
    int run(const uint8_t* src,double* out){
        if(!read(src))return -1;
        out[0]=double(pts.size());out[1]=double(anchors.size());
        if(!support())return 1;
        out[2]=double(vote);out[3]=height;
        for(int j=0;j<3;++j)out[4+j]=plane[j]*height/fb;
        auto bins=groups();
        out[7]=double(bins.size());
        if(bins.empty())return 2;
        if(bins.size()>1 && bins[1].score>=.60*bins[0].score)return 3;
        const auto& g=bins[0];
        out[8]=g.u0;out[9]=g.v0;out[10]=g.u1;out[11]=g.v1;
        out[12]=double(g.group.size());out[13]=g.lo;out[14]=g.hi;out[15]=g.z;
        return observe(g,out) ? 0 : 4;
    }
};
}

#ifdef _WIN32
#define EXPOSE extern "C" __declspec(dllexport)
#else
#define EXPOSE extern "C"
#endif
EXPOSE int cargo_v13(const uint8_t* src,int length,double fx,double base,int cell,double* output,int size){
    if(!src||length!=8*N||!output||size!=RECORD||cell<0||cell>1||!(fx>50.&&fx<5000.)||
       !(base>1.&&base<1000.))return -1;
    std::fill_n(output,size,0.);
    try {
        Detector run(fx,base,cell==1);
        return run.run(src,output);
    } catch(...) { return -2; }
}
