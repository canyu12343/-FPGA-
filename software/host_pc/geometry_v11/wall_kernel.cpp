// Upright Q6 votes on a calibrated desk. Alternative to scanning all
// components in Python on exposures with no confirmed optical proposal.
// Only read seven-byte original pixels. No other frame or reference image.
#include "roof_kernel.cpp"

namespace {
constexpr int Gap=2, Cols=W/Gap, Rows=H/Gap;
struct Vote {
    Sample s;
    double u,v,weight;
    int grid;
};
struct Hypothesis {
    double score;
    P estimate;
};
using Votes=std::vector<Vote>;
using IDs=std::vector<int>;
struct Basis {
    P v,u;
    double band;
};
Basis axes(const Desk &desk){
    P v=unit(cross(desk.n,{1.,0.,0.}));
    return {v,unit(cross(v,desk.n)),std::clamp(2.*desk.sd,.15,.60)};
}
Votes elevated(const Model &c,const Desk &desk,const Basis &b){
    Votes a;
    a.reserve(8192);
    const double lower=max(.12,3.*desk.sd);
    P flat=desk.n*(-c.fb/desk.b);
    for(int j=0;j<Rows;j++)for(int i=0;i<Cols;i++){
        const int x=i*Gap,y=j*Gap;
        const double q=c.q(x,y);
        if(q<=0.||q<=c.dc)continue;
        const P r=c.ray(x,y);
        const double d=q-c.dc,plane=dot(r,flat);
        if(plane<=0.||d<=plane+lower)continue;
        const double w=1./(1.+18.*(sq(double(x)/W-.5)+sq(double(y)/H-.5)));
        a.push_back({{x,y,r,d},dot(r,b.u),dot(r,b.v),w,j*Cols+i});
    }
    need(a.size()>=32,TooSparse);
    return a;
}

std::vector<Hypothesis> winners(const Votes &a,const Basis &b){
    std::vector<Hypothesis> answers;
    const size_t every=max(size_t(1),a.size()/4800);
    // Bound the histogram to the representable disparity search. A malformed
    // camera must not choose an allocation size or produce unbounded indices.
    Values hist(4096,0.);
    for(int deg=-72;deg<=72;deg+=4){
        const double rad=deg*3.14159265358979323846/180.;
        const double ca=std::cos(rad),sa=std::sin(rad);
        std::fill(hist.begin(),hist.end(),0.);
        int voters=0,hi=0;
        for(size_t i=0;i<a.size();i+=every){
            const auto &v=a[i];
            const double along=v.u*sa+v.v*ca;
            if(along<=.30)continue;
            const double key=v.s.d/(along*b.band);
            if(!(key>=0.&&key<double(hist.size()-2)))continue;
            const int k=int(std::lrint(key));
            hist[k]+=v.weight;hi=max(hi,k);voters++;
        }
        if(voters<24||hi<1)continue;
        double score=0.;
        int peak=0;
        for(int i=1;i<=hi;i++){
            const double x=hist[i]+.5*(hist[i-1]+hist[i+1]);
            if(x>score){score=x;peak=i;}
        }
        if(peak>0)answers.push_back({score,(b.u*sa+b.v*ca)*(peak*b.band)});
    }
    std::stable_sort(answers.begin(),answers.end(),[](const auto& x,const auto& y){
        return x.score>y.score;
    });
    return answers;
}

// Mark nearby measured rays by a small square neighbourhood. The label grid
// does not store or generate any depths. Components use 8-neighbour adjacency.
struct Cluster {
    std::vector<int> grid;
    int chosen;
};
Cluster select_group(const Votes &v,const IDs &index){
    std::vector<int> tag(Cols*Rows);
    for(int i:index){
        const auto &p=v[i];
        int x=p.grid%Cols,y=p.grid/Cols;
        for(int r=max(0,y-2);r<=min(Rows-1,y+2);r++)
            std::fill(tag.data()+r*Cols+max(0,x-2),tag.data()+r*Cols+min(Cols,x+3),-1);
    }
    IDs q;
    int nd=0;
    for(int k=0;k<Cols*Rows;k++)if(tag[k]<0){
        q.clear();q.push_back(k);
        ++nd;tag[k]=nd;
        for(size_t j=0;j<q.size();++j){
            const int a=q[j];
            const int x=a%Cols,y=a/Cols;
            for(int r=max(0,y-1);r<=min(Rows-1,y+1);r++)
                for(int u=max(0,x-1);u<=min(Cols-1,x+1);u++){
                    const int nx=r*Cols+u;
                    if(tag[nx]<0){tag[nx]=nd;q.push_back(nx);}
                }
        }
    }
    need(nd>0,Split);
    Values counts(nd+1);
    for(int i:index)counts[tag[v[i].grid]]+=v[i].weight;
    int largest=int(std::max_element(counts.begin()+1,counts.end())-counts.begin());
    return {std::move(tag),largest};
}

struct FitWall {
    P beta;
    IDs hits;
    double residual,tilt;
};
FitWall wall_plane(const Votes &v,const IDs &index,const Desk &d,const Basis &b,P start){
    need(index.size()>=32,FewPoints);
    Values err(index.size());
    P t=start;
    double spread=0.;
    for(int pass=(dot(t,t)>0.?0:-1);pass<7;++pass){
        if(pass>=0){
            for(size_t j=0;j<index.size();++j){
                const auto &s=v[index[j]].s;
                err[j]=std::abs(s.d-dot(s.ray,t));
            }
            spread=max(.06,1.4826*quantile(err,.5));
        }
        double A[2][2]{},k[2]{};
        for(int i:index){
            const auto &p=v[i];
            const double r=p.s.d-dot(p.s.ray,t);
            const double a=pass<0?1.:1./sq(1.+sq(r/(2.5*spread)));
            A[0][0]+=p.u*p.u*a;A[0][1]+=p.u*p.v*a;A[1][1]+=p.v*p.v*a;
            k[0]+=p.u*p.s.d*a;k[1]+=p.v*p.s.d*a;
        }
        A[1][0]=A[0][1];
        solve(A,k);
        t=b.u*k[0]+b.v*k[1];
    }
    need(spread<=.6&&unit(t).z>.18,Mixed);
    Least free;
    IDs hits;
    for(int i:index){
        const auto &s=v[i].s;
        if(std::abs(s.d-dot(s.ray,t))<=max(.25,3.*spread)){
            free.add(s.ray,s.d);
            hits.push_back(i);
        }
    }
    need(hits.size()>.58*index.size(),Mixed);
    const double off=std::abs(dot(d.n,unit(free.result())));
    need(off<.25,Vertical);
    return {t,std::move(hits),spread,off};
}

Frame outline(const Model &c,const Votes &a,const Desk &d,const FitWall &w){
    const P normal=unit(w.beta),u=unit(cross(normal,d.n));
    const double distance=c.fb/length(w.beta);
    P o=normal*distance-d.n*d.b;
    Values x,y;
    for(int i:w.hits){
        const P r=a[i].s.ray;
        const double g=dot(r,normal);
        need(g>.10,EdgeOn);
        const P point=r*(distance/g)-o;
        x.push_back(dot(u,point));y.push_back(dot(d.n,point));
    }
    const double lo=quantile(x,.03),hi=quantile(x,.97),top=quantile(y,.96);
    const double mid=(lo+hi)*.5;
    o=o+u*mid;
    const double s=o.z/c.fx;
    need(s>0.&&min(hi-lo,top)>16.*s,Small);
    need(quantile(y,1.)-quantile(y,0.)>.24*top&&quantile(y,.10)<.57*top&&
         quantile(y,.50)>.12*top,Adjacent);
    return {o,u,d.n,normal,s,lo-mid,hi-mid,top,distance,w.residual,lo-mid,hi-mid,top};
}

constexpr size_t WallPrior=286, WallN=18;
Frame find_wall(const Model &c,const Desk &desk,double *proof){
    const auto b=axes(desk);
    auto points=elevated(c,desk,b);
    auto list=winners(points,b);
    proof[0]=points.size();
    std::vector<IDs> seen;
    std::vector<unsigned char> membership(points.size());
    Fault reason=TooSparse;
    for(auto &h:list){
        IDs hit;
        for(size_t j=0;j<points.size();j++){
            const auto& z=points[j].s;
            const bool yes=std::abs(z.d-dot(z.ray,h.estimate))<2.*b.band;
            membership[j]=yes;
            if(yes)hit.push_back(int(j));
        }
        if(hit.size()<32)continue;
        bool duplicate=false;
        for(auto& past:seen){
            size_t same=0;
            for(int i:past)same+=membership[i];
            if(same>.55*hit.size()){duplicate=true;break;}
        }
        if(duplicate)continue;
        if(seen.size()==4)break;
        seen.push_back(std::move(hit));
        auto& last=seen.back();
        try{
            auto cc=select_group(points,last);
            IDs chosen;
            Values x,y;
            for(int j:last)if(cc.grid[points[j].grid]==cc.chosen){
                chosen.push_back(j);x.push_back(points[j].s.x);y.push_back(points[j].s.y);
            }
            need(chosen.size()>=32,Split);
            const double mx=quantile(x,.5)/W,my=quantile(y,.5)/H;
            need(max(std::abs(mx-.5),std::abs(my-.5))<.34,Far);
            auto rough=wall_plane(points,chosen,desk,b,h.estimate);
            IDs exact;
            for(size_t i=0;i<points.size();i++){
                const auto &p=points[i];
                if(cc.grid[p.grid]==cc.chosen&&
                   std::abs(p.s.d-dot(p.s.ray,rough.beta))<max(.32,b.band))
                    exact.push_back(int(i));
            }
            auto fit=wall_plane(points,exact,desk,b,P{});
            Frame f=outline(c,points,desk,fit);
            proof[1]=seen.size();proof[2]=last.size();proof[3]=chosen.size();
            proof[4]=exact.size();proof[5]=fit.hits.size();proof[6]=b.band;
            proof[7]=fit.residual;proof[8]=fit.tilt;
            proof[9]=mx;proof[10]=my;proof[11]=f.left;proof[12]=f.right;
            proof[13]=f.top;proof[14]=f.step;proof[15]=f.w.z;
            return f;
        }catch(Fault e){
            if(e==InputInvalid||e==Failure)throw;
            reason=e;
        }
    }
    throw reason;
}

void complete_wall(const Model &c,const Desk &d,const Frame &f,double *t,int mode){
    // Use only the first independently supported vertical face. Do not
    // accept a smaller interior panel after an adverse edge or solid test.
    t[66]=1.;
    Peaks peaks;
    Parcel p=visible_panel(c,f,t,peaks,false);
    const double l=dot(p.A-f.o,p.u),r=l+p.L;
    const double tolerance=.10*(f.right-f.left);
    need(l<=f.left+tolerance&&r>=f.right-tolerance,Interior);
    t[71]=1.;
    initial_roof(c,p,t,mode!=0);
    refine_roof(c,p,t,mode!=0);
    top_test(c,p,t);solid(c,d,p,t);verify_face(c,p,t);
    for(int j=4;j<8;j++)save(t+3*j,p.corner(j));
    t[26]=p.D;t[87]=1.;t[90]=1.;t[89]=t[30];
    if(mode){
        check_jump(c,t,t+277);
        try{balance(c,t,t+261,false,5);}
        catch(Fault e){
            if(e==InputInvalid||e==Failure)throw;
            std::fill_n(t+261,16,0.);
        }
        try{recover(c,t,t+State,t+2*State);}
        catch(Fault e){
            if(e==InputInvalid||e==Failure)throw;
            t[244]=double(e);
        }
    }else t[244]=WeakRim;
    t[71]=2.;t[WallPrior+17]=1.;
}
} // namespace

extern "C" PGAPI int upright_wall(const std::uint8_t* raw,size_t bytes,
                  const double* cal,size_t nc,double* output,size_t len,int mode){
    if(!raw||!cal||!output||bytes!=Input||nc!=6||len!=WallPrior+WallN||
       mode<0||mode>1)return InputInvalid;
    std::fill_n(output,len,0.);
    try{
        const Model c(cal,raw);
        const Desk d=floor_fit(c);
        save(output+60,d.n);output[63]=d.b;output[64]=d.sd;output[65]=d.inliers;
        const Frame f=find_wall(c,d,output+WallPrior);
        output[WallPrior+16]=mode;
        complete_wall(c,d,f,output,mode);
        return 0;
    }catch(Fault e){return int(e);}
    catch(...){return Failure;}
}
