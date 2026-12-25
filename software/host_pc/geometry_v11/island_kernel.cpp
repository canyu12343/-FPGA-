// Same-exposure Q6 proposals for boxes that join their background in luma.
// The established desk, edge, side, roof and physical tests remain unchanged.
#include "roof_kernel.cpp"

namespace {
constexpr int Pixel=3, NX=W/Pixel, NY=H/Pixel, Count=NX*NY;
struct Patch {
    Rect hint;
    int cells=0,interior=0,area=0;
};
struct SampleGrid {
    std::vector<float> disparity;
    std::vector<unsigned char> flags;
    SampleGrid():disparity(Count),flags(Count){}
};

std::vector<Patch> islands(const Model& c,const Desk& desk){
    SampleGrid g;
    const P flat=desk.n*(-c.fb/desk.b);
    const double raise=max(.25,4.*desk.sd);
    // At least four original measured samples per 3x3 cell. A median is
    // only used for adjacency: all subsequent fits see the original codes.
    for(int j=0;j<NY;++j)for(int i=0;i<NX;++i){
        const int x=Pixel*i,y=Pixel*j;
        const double limit=dot(c.ray(x+1,y+1),flat)+raise;
        double a[Pixel*Pixel];
        int n=0;
        for(int v=0;v<Pixel;++v)for(int u=0;u<Pixel;++u){
            const double q=c.q(x+u,y+v);
            if(q>0.&&q>c.dc&&q-c.dc>limit)a[n++]=q;
        }
        if(n<4)continue;
        std::nth_element(a,a+n/2,a+n);
        g.disparity[j*NX+i]=float(a[n/2]);
    }
    // Only thick support can join regions. Opening removes isolated runs
    // of cable-like points. A jump in Q6 still breaks a connected mask.
    for(int j=1;j<NY-1;j++)for(int i=1;i<NX-1;i++){
        const int k=j*NX+i;
        bool full=true;
        for(int d=-1;d<=1;d++)for(int v=-1;v<=1;v++)
            full=full&&g.disparity[k+d*NX+v]>0.;
        if(full)for(int d=-1;d<=1;d++)for(int v=-1;v<=1;v++)g.flags[k+d*NX+v]=1;
    }
    std::vector<int> current;
    std::vector<Patch> candidates;
    for(int k=0;k<Count;++k){
        if(g.flags[k]!=1)continue;
        current.clear();
        current.push_back(k);
        g.flags[k]=2;
        int x0=NX,y0=NY,x1=0,y1=0;
        for(size_t t=0;t<current.size();++t){
            int at=current[t],x=at%NX,y=at/NX;
            x0=min(x0,x);x1=max(x1,x);y0=min(y0,y);y1=max(y1,y);
            for(int b:{at-NX,at+NX,at-1,at+1}){
                if(b<0||b>=Count||g.flags[b]!=1||std::abs(b%NX-x)>1||
                        std::abs(g.disparity[b]-g.disparity[at])>1.5f)continue;
                g.flags[b]=2;current.push_back(b);
            }
        }
        int dx=x1-x0+1,dy=y1-y0+1,area=dx*dy,qty=int(current.size());
        if(qty<64||min(dx,dy)<8||max(dx,dy)>9*min(dx,dy)||2*qty<area||
           x0<2||y0<2||x1>=NX-2||y1>=NY-2||x0>=NX*2/3||x1<NX/3||
           y0>=NY*2/3||y1<NY/3)continue;
        // Robust extent. Do not require the most distant boundary sample
        // to be correct after the 7x7 and 11x11 FPGA matching windows.
        Values xs,ys;
        xs.reserve(qty);ys.reserve(qty);
        for(int id:current){
            xs.push_back(Pixel*(id%NX)+1);
            ys.push_back(Pixel*(id/NX)+1);
        }
        double l=quantile(xs,.02),r=quantile(xs,.98),t=quantile(ys,.02),b=quantile(ys,.98);
        if(min(r-l,b-t)<18.)continue;
        int inner=0;
        for(int id:current){
            double x=Pixel*(id%NX)+1,y=Pixel*(id/NX)+1;
            inner+=x>=l&&x<=r&&y>=t&&y<=b;
        }
        if(5*inner<4*qty)continue;
        const double center=sq((l+r-W)/(2.*W))+sq((t+b-H)/(2.*H));
        const double weight=sq(double(qty)/area)*std::sqrt(area)/(1.+18.*center);
        candidates.push_back({{l,t,r,b,weight},qty,inner,area});
    }
    std::sort(candidates.begin(),candidates.end(),[](const Patch &a,const Patch &b){
        return a.hint.score>b.hint.score;
    });
    return candidates;
}

// Over a convex box the top comes towards the cameras as y increases,
// then the upright wall recedes. A broad two-sided maximum in disparity
// locates the fold even when a bright band joins the object to its desk.
// Only constrain the initialization. No label, size or optical edge is
// inferred from this y coordinate. The final support covers the whole island.
struct CreaseProposal {
    Rect front;
    int columns=0;
    double spread=0.;
};
CreaseProposal front_band(const Model &c,const Desk &d,Rect r){
    CreaseProposal view{r,0,0.};
    if(r.b-r.t<30.||r.r-r.l<30.)return view;
    const P flat=d.n*(-c.fb/d.b);
    const double margin=max(.25,4.*d.sd);
    Values ridges;
    for(int n=0;n<19;n++){
        int x=int(std::lrint(r.l+(r.r-r.l)*(.15+.7*n/18.)));
        Values ys,qs;
        for(int y=int(std::ceil(r.t));y<=int(r.b);y+=2){
            double a[9];
            int m=0;
            const double level=dot(flat,c.ray(x,y))+margin;
            for(int i=-1;i<=1;i++)for(int k=-1;k<=1;k++){
                const double q=c.q(x+i,y+k);
                if(q>0.&&q>c.dc&&q-c.dc>level)a[m++]=q;
            }
            if(m<5)continue;
            std::nth_element(a,a+m/2,a+m);
            ys.push_back(y);
            qs.push_back(a[m/2]);
        }
        const int samples=int(qs.size());
        if(samples<12||ys.back()-ys.front()<.6*(r.b-r.t))continue;
        // Use a running median to reject isolated speckle and contrast loss.
        Values local;
        for(int i=1;i+1<samples;i++){
            const double a=qs[i-1],b=qs[i],e=qs[i+1];
            local.push_back(max(min(a,b),min(max(a,b),e)));
        }
        const int peak=1+int(std::max_element(local.begin(),local.end())-local.begin());
        if(peak<3||peak>samples-6||ys.back()-ys[peak]<18.)continue;
        const double value=local[peak-1];
        Values a(qs.begin(),qs.begin()+peak/2+1),b(qs.begin()+(peak+samples)/2,qs.end());
        if(value-quantile(a,.5)<margin||value-quantile(b,.5)<margin)continue;
        ridges.push_back(ys[peak]);
    }
    if(ridges.size()<10)return view;
    const double y=quantile(ridges,.5);
    for(auto &v:ridges)v=std::abs(v-y);
    const double delta=quantile(ridges,.5);
    // Cover inliers from both extremes. The optical scan still tests the
    // foot, the fold and every candidate back edge in both photographs.
    const double start=y-max(2.,2.*delta);
    if(delta>.12*(r.b-r.t)||start<=r.t+4.||start>=r.b-18.)return view;
    view.front.t=start;view.spread=delta;view.columns=int(ridges.size());
    return view;
}

constexpr size_t Prior=286, Extra=21;
using Trial=std::array<double,Prior>;
void fit_patch(const Model &c,const Desk &d,Rect r,Trial &x) {
    double *t=x.data();
    save(t+60,d.n);t[63]=d.b;t[64]=d.sd;t[65]=d.inliers;
    t[66]=1.;t[67]=r.l;t[68]=r.t;t[69]=r.r;t[70]=r.b;
    const Frame f=panel(c,d,r);
    Peaks peaks;
    const Parcel base=visible_panel(c,f,t,peaks,true);
    t[71]=1.;
    Values starts{base.Ht};
    for(const auto &k:peaks)
        if(k.fraction>.40&&k.pos>=f.highV-2.*f.step&&
           std::abs(k.pos-(base.Ht+t[29]))>f.step)starts.push_back(k.pos-t[29]);
    std::vector<LidSolution> accepted;
    for(size_t j=0;j<starts.size();++j){
        try{
            std::array<double,State> state;
            std::copy_n(t,State,state.begin());
            auto a=state.data();
            Parcel p=base;
            p.Ht=starts[j];
            need(p.Ht>=16.*f.step,Small);
            initial_roof(c,p,a,true);
            refine_roof(c,p,a,true);
            top_test(c,p,a);solid(c,d,p,a);verify_face(c,p,a);
            for(int n=4;n<8;++n)save(a+3*n,p.corner(n));
            a[26]=p.D;a[71]=2.;a[87]=double(starts.size());a[88]=double(j);a[89]=starts[j]+t[29];
            accepted.push_back({{starts[j],a[25],a[26],a[33],a[36],a[38]},p,state,j});
        }catch(Fault reason){
            if(reason==InputInvalid||reason==Failure)throw;
        }
    }
    need(!accepted.empty()&&accepted.size()<=2,Back);
    const bool pair=accepted.size()==2;
    if(pair){
        const auto &a=accepted[0].obs,&b=accepted[1].obs;
        need(std::abs(a.height-b.height)<=2.*f.step,Back);
        if(std::abs(a.depth-b.depth)>2.*max(a.scale,b.scale)){
            reconstruct(c,t,t,t+245);
            return;
        }
    }
    auto winner=accepted.begin();
    if(pair&&accepted[1].state[53]<winner->state[53])++winner;
    std::copy_n(winner->state.begin(),State,t);
    t[90]=accepted.size();
    if(pair){
        const auto &a=accepted[0].obs,&b=accepted[1].obs;
        try{
            auto s=winner->state;
            double* v=s.data();
            Parcel p=base;
            p.Ht=paired_fold(c,base,f.step,a,b,5);
            const double u=response(c,p),center=.5*(a.depth+b.depth);
            auto edges=scan(c,p.corner(1),p.corner(3),p.w,max(3.*u,.5*center),center*1.6,.5*u);
            const auto e=select_rear(c,p,edges,u,false);
            need(e.fraction>.45,Back);
            p.D=e.pos;
            for(const auto &k:accepted)
                need(std::abs(p.D-k.obs.depth)<=2*max(u,k.obs.scale),Back);
            v[33]=u;v[34]=e.fraction;
            top_test(c,p,v);solid(c,d,p,v);verify_face(c,p,v);
            for(int n=4;n<8;n++)save(v+3*n,p.corner(n));
            v[26]=p.D;v[90]=2.;v[91]=1.;v[92]=p.Ht-t[25];v[93]=p.D-t[26];
            v[94]=std::abs(a.ridge-b.ridge);v[95]=std::abs(a.height-b.height);
            v[37]+=v[92];
            std::copy_n(v,State,t);
        }catch(Fault reason){
            if(reason==InputInvalid||reason==Failure)throw;
        }
    }
    check_jump(c,t,t+277);
    try{balance(c,t,t+261,false,5);}
    catch(Fault e){
        if(e==Failure||e==InputInvalid)throw;
        std::fill_n(t+261,16,0.);
    }
}

void verify_patch(const Model &c,const Patch &a,const double *out,double *proof){
    const auto r=a.hint;
    const auto p=parcel_from(out);
    const auto bbox=region(c,p,0,8);
    const double x=max(0.,min(double(bbox.x1),r.r)-max(double(bbox.x0),r.l));
    const double y=max(0.,min(double(bbox.y1),r.b)-max(double(bbox.y0),r.t));
    const double coverage=min(1.,x*y/((r.r-r.l)*(r.b-r.t)));
    const double explained=min(1.,x*y/max(1.,double((bbox.x1-bbox.x0)*(bbox.y1-bbox.y0))));
    need(coverage>.65&&explained>.60,Interior);
    need(out[50]>=5.&&out[51]>=2.&&out[53]<1.&&out[52]>.5,Occlusion);
    proof[2]=a.cells;proof[3]=a.interior;proof[4]=a.area;
    proof[5]=r.l;proof[6]=r.t;proof[7]=r.r;proof[8]=r.b;
    proof[9]=coverage;proof[10]=explained;
    proof[11]=out[27];proof[12]=out[28];proof[13]=out[50];proof[14]=out[51];
    proof[15]=out[53];proof[16]=out[52];proof[20]=1.;
}
} // namespace

// Always run the original detector first. A failed second attempt leaves
// the original status and proof intact. No optical disagreement is erased.
extern "C" PGAPI int integrated_island(const std::uint8_t* raw,size_t bytes,
        const double* cal,size_t nc,double* output,size_t len){
    if(!output||len!=Prior+Extra)return InputInvalid;
    std::fill_n(output,len,0.);
    const int rc=integrated_roof(raw,bytes,cal,nc,output,Prior);
    if(!rc||output[71]!=0.||rc==Failure||rc==InputInvalid||rc==Table||output[65]<100.)return rc;
    try{
        const Model c(cal,raw);
        const Desk d{P{output[60],output[61],output[62]},output[63],output[64],int(output[65])};
        const auto hints=islands(c,d);
        double* proof=output+Prior;
        proof[0]=rc;proof[1]=hints.size();
        if(hints.empty())return rc;
        if(hints.size()>1&&hints[1].hint.score>=.8*hints.front().hint.score)return rc;
        Trial fresh{};
        const auto view=front_band(c,d,hints.front().hint);
        fit_patch(c,d,view.front,fresh);
        auto t=fresh.data();
        try{recover(c,t,t+State,t+2*State);}
        catch(Fault e){
            if(e==Failure||e==InputInvalid)return int(e);
            t[244]=double(e);
        }
        // Both the original and re-observed pose must pass. Publish the
        // acceptance flag only after the last check, also on exception paths.
        std::array<double,Extra> evidence{};
        evidence[0]=proof[0];evidence[1]=proof[1];
        evidence[17]=view.front.t;evidence[18]=view.columns;evidence[19]=view.spread;
        verify_patch(c,hints.front(),t,evidence.data());
        if(t[244]==0.)verify_patch(c,hints.front(),t+State,evidence.data());
        std::copy_n(t,Prior,output);
        std::copy_n(evidence.begin(),Extra,proof);
        return 0;
    }catch(Fault e){
        if(e==Failure||e==InputInvalid)return int(e);
        output[Prior+2]=-double(e);
        return rc;
    }catch(...){return Failure;}
}
