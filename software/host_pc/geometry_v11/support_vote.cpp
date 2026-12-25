// Alternative support estimator for the two-coefficient upright solver.
// The desk is measured anew. The three sampling strata are not a pose prior.
#include "wall_kernel.cpp"

namespace {
constexpr size_t Inside=WallPrior+WallN, Details=18;
Desk broad_table(const Model &c,double *meta){
    Steps sparse;
    std::array<IDs,3> regions;
    for(int y=4;y<H;y+=8)for(int x=4;x<W;x+=8){
        const double q=c.q(x,y),d=q-c.dc;
        if(!q||d<c.fb/9000.||d>c.fb/135.)continue;
        const int k=int(sparse.size());
        sparse.push_back({x,y,c.ray(x,y),d});
        if(y>=H/3){
            if(x<W/2-W/24)regions[0].push_back(k);
            if(x>W/2+W/24)regions[1].push_back(k);
        }
        if(y>=2*H/3)regions[2].push_back(k);
    }
    need(sparse.size()>=215,Table);
    for(auto &r:regions)need(r.size()>=12,Table);
    std::uint32_t rng=1274777;
    auto draw=[&](int i)->const Sample&{
        rng^=rng<<13;rng^=rng>>17;rng^=rng<<5;
        const auto &group=regions[i];
        return sparse[group[(std::uint64_t(rng)*group.size())>>32]];
    };
    double best=0.;
    P h{};
    // Score only widely separated, well-conditioned hypotheses. Fit the
    // two-dimensional distribution afterwards on independent original rays.
    const size_t stride=1+sparse.size()/960;
    for(int i=0;i<768;i++){
        const auto &a=draw(0),&b=draw(1),&g=draw(2);
        P k=cross(b.ray,g.ray);
        const double det=dot(a.ray,k);
        if(std::abs(det)<.012)continue;
        P t=(k*a.d+cross(g.ray,a.ray)*b.d+cross(a.ray,b.ray)*g.d)*(1./det);
        const double m=length(t);
        if(t.y<=.35*m||t.z<=.04*m||std::abs(t.x)>.55*m)continue;
        double score=0.;
        for(size_t j=0;j<sparse.size();j+=stride){
            const auto &s=sparse[j];
            const double u=1.-sq((dot(s.ray,t)-s.d)/(2.*thresh(s.d)));
            if(u>0.)score+=prior(s)*u;
        }
        if(score>best){best=score;h=t;}
    }
    need(best>0.,Table);
    const P first=h;
    for(int j=0;j<5;j++){
        Least ls;
        for(const auto &s:sparse){
            const double scaled=(s.d-dot(s.ray,h))/thresh(s.d);
            if(std::abs(scaled)<3.)ls.add(s.ray,s.d,prior(s)/sq(1.+sq(scaled/1.5)));
        }
        need(ls.total>=96,Table);
        h=ls.result();
    }
    Values residual;
    std::array<int,20> coarse{};
    int lower=0,tiles=0;
    for(const auto &s:sparse){
        double e=s.d-dot(h,s.ray);
        if(std::abs(e)>=2.*thresh(s.d))continue;
        residual.push_back(e);
        coarse[(s.y*4/H)*5+s.x*5/W]++;
        if(s.y>H*.55)lower++;
    }
    int cols=0,rows=0;
    for(int k=0;k<20;k++)if(coarse[k]>=8){
        ++tiles;cols|=1<<(k%5);rows|=1<<(k/5);
    }
    // Dense agreement from adjacent pixels alone would also accept
    // texture on a small object. Check multiple rows and separated columns.
    need(residual.size()>=96&&residual.size()>=.12*sparse.size()&&lower>=48&&
         tiles>=5&&(cols&3)&&(cols&24)&&(rows&8)&&(rows&7),Table);
    double spread=sigma(residual);
    const double width=std::clamp(2.2*spread,.07,.72);
    Steps dense;
    for(int y=0;y<H;y+=3)for(int x=0;x<W;x+=3){
        double q=c.q(x,y),d=q-c.dc;
        if(!q||d<=0.)continue;
        auto r=c.ray(x,y);
        if(std::abs(d-dot(h,r))<2.5*width)dense.push_back({x,y,r,d});
    }
    int supported=0;
    for(int j=0;j<6;++j){
        Least fit;
        for(const auto &s:dense){
            double a=(s.d-dot(h,s.ray))/width;
            if(std::abs(a)<2.)fit.add(s.ray,s.d,1./sq(1.+sq(a)));
        }
        need(fit.total>=100,Table);
        supported=fit.total;h=fit.result();
    }
    const P up=unit(h)*(-1.);
    const double cosine=-dot(up,unit(first));
    const double bias=std::abs(length(first)/length(h)-1.);
    need(cosine>.995&&bias<.08&&up.y<-.35&&up.z<0.,Table);
    meta[0]=sparse.size();meta[1]=residual.size();meta[2]=lower;
    meta[3]=cols;meta[4]=rows;meta[5]=tiles;meta[6]=cosine;meta[7]=bias;
    // Restrict wall votes to an interior estimate of the dispersion.
    // No cut-offs on an individual face or rim change with this estimate.
    return {up,c.fb/length(h),min(.30,spread),supported};
}

using Geometry=std::array<double,WallPrior>;


// A bright silhouette belongs to the OUTER edge of the return face.
// Compare the two planes on either side of each proposed vertical crease.
// All rewards use Q6 measurements on the original left pixel lattice.
struct SplitScore {
    int interior=0,away=0,available=0,fore=0;
    double value=0.;
};
SplitScore profile_break(const Model &c,const Frame &f,double x,int sign){
    const P p=f.map(x,0.);
    const double across=dot(f.u,p),along=dot(f.w,p);
    SplitScore a;
    if(sign*across>=-.08*p.z||along<=0.)return a;
    const P e=unit(c.project(p+f.v*f.top)-c.project(p));
    P n={e.y,-e.x,0.};
    if(dot(n,c.project(p+f.u*(sign*f.step))-c.project(p))<0.)n=n*(-1.);
    if(dot(n,c.project(p+f.w*f.step)-c.project(p))<.06)return a;
    for(int j=0;j<25;++j){
        const P loc=c.project(p+f.v*(f.top*(.16+.68*j/24.)));
        int in=0,seen=0,out=0,wrong=0;
        for(int k:{-9,-6,-4,4,6,9}){
            P uv=loc+n*double(k);
            const int u=int(std::lrint(uv.x)),v=int(std::lrint(uv.y));
            const double q=c.q(u,v);
            if(!q||q<=c.dc)continue;
            P r=c.ray(u,v);
            double front=c.fb*dot(f.w,r)/along;
            double side=c.fb*dot(f.u,r)/across;
            double diff=std::abs(q-c.dc-front);
            if(k<0){in+=diff<.75;continue;}
            if(side<=0||front-side<.25)continue;
            double other=std::abs(q-c.dc-side);
            ++seen;
            out+=other<1.&&other<diff;
            wrong+=diff<.55&&diff<other;
        }
        a.interior+=in>=2;
        a.away+=out>=2;
        a.fore+=wrong>=2;
        a.available+=seen>=2;
    }
    if(a.interior>=12&&a.away>=10&&2*a.away>a.available&&a.fore<=5)
        a.value=(a.interior+a.away-a.fore)/50.;
    return a;
}
double upright_edge(const Model &c,const Frame &f,double pos,int sign,double radius){
    const auto peaks=scan(c,f.o,f.map(0,f.top),f.u,pos-radius,pos+radius,.55*f.step);
    double best=-1.,at=0.;
    for(const auto &peak:peaks){
        if(peak.fraction<=.40)continue;
        auto evidence=profile_break(c,f,peak.pos,sign);
        double score=peak.score;
        if(evidence.value>0.)score=1.+evidence.value+.1*peak.score;
        if(score>best){best=score;at=peak.pos;}
    }
    need(best>=0.,WeakRim);
    return at;
}
Parcel edge_panel(const Model &c,const Frame &f,double *out,Peaks &crest){
    double s=f.step,r=min(.35*(f.right-f.left),max(18.*s,.15*(f.right-f.left)));
    const double l=upright_edge(c,f,f.left,-1,r);
    const double h=upright_edge(c,f,f.right,1,r);
    out[72]=f.left;out[73]=f.right;out[74]=l;out[75]=h;out[76]=s;out[77]=f.top;
    out[84]=f.lowU;out[85]=f.highU;out[86]=f.highV;
    need(l<=f.left+.10*(f.right-f.left)&&h>=f.right-.10*(f.right-f.left)&&h-l>16*s,Interior);
    const P a=f.map(l,0),b=f.map(h,0);
    auto foot=scan(c,a,b,f.v,-10*s,10*s,.55*s);
    crest=scan(c,a,b,f.v,.77*f.top,f.top+max(.24*f.top,20*s),.55*s);
    need(min(foot[0].fraction,crest[0].fraction)>.40,WeakRim);
    double base=joint(c,foot,s,a,b,f.v),top=joint(c,crest,s,a,b,f.v);
    need(top-base>=16*s&&std::abs(base)<min(9*s,.15*(top-base)),Adjacent);
    out[29]=base;out[30]=top;out[31]=s;out[32]=f.residual;
    Parcel p={f.map(l,base),f.u,f.v,f.w,h-l,top-base,0.};
    verify_face(c,p,out);
    return p;
}

// Verify that the visible return face really occupies its projection. Sample
// only within the silhouette, at least three pixels from the measured crease
// and the receding contour. Do not require a side at a frontal pose.
void return_face(const Model &c,const Parcel &p,double *proof){
    std::fill_n(proof,10,0.);
    for(int j:{0,2}){
        const auto a=p.corner(j);
        const double along=dot(a,p.w),across=dot(a,p.u),sign=j?1.:-1.;
        if(sign*across>=0.)continue;
        const auto origin=c.project(a);
        auto t=unit(c.project(p.corner(j+1))-origin);
        const double width=std::abs(dot(c.project(p.corner(j+4))-origin,P{t.y,-t.x,0.}));
        proof[0]=width;
        proof[1]=j?1.:-1.;
        if(width<8.)continue;
        const double vert=dot(a,p.v);
        Range r;
        for(int k:{0,1,4,5})r.add(c.project(p.corner(j+k)));
        const double mx=3.*p.D/width,my=3.*a.z/c.fy;
        int seen=0,known=0,votes=0,bins[4]{};
        Values errors;
        for(int y=r.y0;y<=r.y1;++y)for(int x=r.x0;x<=r.x1;++x){
            const auto ray=c.ray(x,y);
            const double cost=dot(ray,p.u)/across;
            if(cost<=0.)continue;
            const double u=dot(ray,p.w)/cost-along;
            const double v=dot(ray,p.v)/cost-vert;
            if(u<mx||u>=p.D-mx||v<my||v>=p.Ht-my)continue;
            const double side=c.fb*cost,front=c.fb*dot(ray,p.w)/along;
            if(front-side<.25)continue;
            ++seen;
            const double q=c.q(x,y);
            if(!q||q<=c.dc)continue;
            ++known;
            const double delta=std::abs(q-c.dc-side);
            errors.push_back(delta);
            if(delta<1.&&delta<std::abs(q-c.dc-front)){
                ++votes;bins[int(4.*v/p.Ht)]++;
            }
        }
        int layers=0;
        for(auto b:bins)layers+=b>=3;
        proof[2]=seen;proof[3]=known;proof[4]=votes;proof[5]=layers;
        proof[6]=errors.empty()?0.:quantile(errors,.5);
        need(seen>=24&&known>=.25*seen&&votes>=24&&votes*2>known&&layers>=3,Adjacent);
        proof[7]=1.;
    }
    proof[8]=1.;
}

void folded_wall(const Model &c,const Desk &d,const Frame &f,double *o,double *ev,bool sides=false){
    Peaks peaks;
    o[66]=1.;
    Parcel face=sides?edge_panel(c,f,o,peaks):visible_panel(c,f,o,peaks,false);
    const double l=dot(face.A-f.o,face.u);
    const double tolerance=.10*(f.right-f.left);
    need(l<=f.left+tolerance&&l+face.L>=f.right-tolerance,Interior);
    o[71]=1.;
    // A single ridge may explain the projected rear edge much better than
    // the crease. Verify both hypotheses without changing any side test.
    Values starts{face.Ht};
    for(auto k:peaks)if(k.fraction>.40&&k.pos>=f.highV-2*f.step&&
            std::abs(k.pos-(face.Ht+o[29]))>f.step)starts.push_back(k.pos-o[29]);
    o[96]=starts.size();
    Fault failed=Back;
    std::vector<Geometry> found;
    for(size_t j=0;j<starts.size();++j){
        try{
            Geometry storage{};
            double *t=storage.data();
            std::copy_n(o,State,t);
            auto p=face;p.Ht=starts[j];
            need(p.Ht>=16.*f.step,Small);
            initial_roof(c,p,t,true);
            refine_roof(c,p,t,true);
            top_test(c,p,t);solid(c,d,p,t);verify_face(c,p,t);
            for(int i=4;i<8;i++)save(t+3*i,p.corner(i));
            t[26]=p.D;t[71]=2.;t[87]=starts.size();t[88]=j;t[89]=starts[j]+o[29];
            check_jump(c,t,t+277);
            try{balance(c,t,t+261,false,5);}
            catch(Fault e){
                if(e==Failure||e==InputInvalid)throw;
                std::fill_n(t+261,16,0.);
            }
            if(sides)return_face(c,parcel_from(t),t+245);
            found.push_back(storage);
        }catch(Fault e){
            if(e==Failure||e==InputInvalid)throw;
            if(j<5)o[97+j]=e;
            failed=e;
        }
    }
    need(!found.empty(),failed);
    double dz=0.,dw=0.;
    for(const auto& a:found)for(const auto& b:found){
        dz=max(dz,std::abs(a[25]-b[25])/f.step);
        dw=max(dw,std::abs(a[26]-b[26])/max(a[33],b[33]));
    }
    need(dz<=2.&&dw<=2.,Back);
    auto best=std::min_element(found.begin(),found.end(),[](const auto &a,const auto &b){
        if(a[276]!=b[276])return a[276]>b[276];
        return a[53]<b[53];
    });
    std::copy_n(best->data(),WallPrior,o);
    o[90]=found.size();
    try{
        recover(c,o,o+State,o+2*State);
        if(sides){
            std::array<double,10> proof{};
            return_face(c,parcel_from(o+State),proof.data());
            std::copy_n(proof.data(),10,o+245);
        }
    }
    catch(Fault e){
        if(e==Failure||e==InputInvalid)throw;
        o[244]=e;
    }
    ev[8]=starts.size();ev[9]=found.size();ev[10]=o[88];
    ev[11]=dz;ev[12]=dw;ev[13]=o[29];ev[14]=o[31];
    ev[15]=o[32];ev[16]=o[36];ev[17]=1.;
}

// One broad surface at the back of a desk can outvote a much closer box.
// Keep separate spatial components from different orientations. Do not
// resubmit a coplanar subrectangle when a face has failed the extent test.
constexpr size_t MaxWalls=4, TraceLength=48;
using Measurement=std::array<double,Inside+Details>;
using Serial=std::array<double,TraceLength>;
using Report=std::array<Serial,MaxWalls>;

struct RegionPeak {
    P beta;
    double amount;
    IDs hits;
};

// Split a fitted Q6 layer using locally supported pixels only. Sparse rays
// from a cable or the back wall can form a bridge after mask dilation.
// They must not set either extent of the front.
IDs dense_patch(const Votes &v,const IDs &on){
    std::vector<int> position(Rows*Cols,-1);
    IDs seeds;
    for(auto j:on)position[v[j].grid]=j;
    std::vector<unsigned char> valid(Rows*Cols,0);
    for(auto j:on){
        const int t=v[j].grid,x=t%Cols,y=t/Cols;
        int n=0;
        for(int a=max(0,y-1);a<=min(y+1,Rows-1);a++)
            for(int z=max(0,x-1);z<=min(x+1,Cols-1);z++)
                n+=position[a*Cols+z]>=0;
        if(n>=4){seeds.push_back(t);valid[t]=1;}
    }
    IDs current,best;
    double score=0.;
    for(auto start:seeds)if(valid[start]){
        current.clear();valid[start]=0;
        current.push_back(start);
        double wt=0.;
        for(size_t j=0;j<current.size();++j){
            int t=current[j];
            wt+=v[position[t]].weight;
            int x=t%Cols,y=t/Cols;
            for(int a=max(0,y-2);a<=min(y+2,Rows-1);a++)
                for(int z=max(0,x-2);z<=min(x+2,Cols-1);z++){
                    int u=a*Cols+z;
                    if(valid[u]){
                        current.push_back(u);valid[u]=0;
                    }
                }
        }
        if(wt>score){best=current;score=wt;}
    }
    for(int &j:best)j=position[j];
    return best;
}
std::vector<RegionPeak> spatial_modes(const Votes &v,const Basis &b,bool cores){
    auto peaks=winners(v,b);
    std::vector<RegionPeak> out;
    std::vector<unsigned char> member(v.size());
    Values sx,sy;
    for(const auto &peak:peaks){
        IDs on;
        for(size_t j=0;j<v.size();j++){
            auto &s=v[j].s;
            if(std::abs(s.d-dot(peak.estimate,s.ray))<2.*b.band)on.push_back(int(j));
        }
        if(on.size()<32)continue;
        IDs selected;
        if(cores){
            selected=dense_patch(v,on);
        }else{
            auto label=select_group(v,on);
            for(int j:on)if(label.grid[v[j].grid]==label.chosen)selected.push_back(j);
        }
        sx.clear();sy.clear();
        std::fill(member.begin(),member.end(),0);
        double amount=0.;
        for(int j:selected){
            member[j]=1;
            amount+=v[j].weight;
            sx.push_back(v[j].s.x);sy.push_back(v[j].s.y);
        }
        if(selected.size()<32)continue;
        const double x=quantile(sx,.5)/W,y=quantile(sy,.5)/H;
        if(max(std::abs(x-.5),std::abs(y-.5))>=.34)continue;
        bool same=false;
        for(auto &old:out){
            size_t common=0;
            for(int i:old.hits)common+=member[i];
            if(common>.50*min(old.hits.size(),selected.size())){same=true;break;}
        }
        if(same)continue;
        // The area in Q6 tells us how precisely the patch can be fit.
        // Cap its effect on the search order. The final decision still
        // requires binocular edges, lid support and foreground separation.
        const double quality=std::sqrt(amount)/(1.+12.*(sq(x-.5)+sq(y-.5)));
        out.push_back({peak.estimate,quality,std::move(selected)});
        if(out.size()>=MaxWalls)break;
    }
    std::stable_sort(out.begin(),out.end(),[](const auto &a,const auto &b){
        return a.amount>b.amount;
    });
    return out;
}
Frame fitted_mode(const Model &c,const Desk &desk,const Votes &v,const Basis &b,
                  const RegionPeak &g,int index,double *proof,bool cores){
    auto rough=wall_plane(v,g.hits,desk,b,g.beta);
    IDs exact;
    Values x,y;
    for(int j:g.hits){
        auto &s=v[j].s;
        if(std::abs(s.d-dot(s.ray,rough.beta))<max(.32,b.band)){
            exact.push_back(j);x.push_back(s.x);y.push_back(s.y);
        }
    }
    if(cores){
        auto cluster=dense_patch(v,exact);
        need(cluster.size()>=32,Split);
        exact=std::move(cluster);
        x.clear();y.clear();
        for(int i:exact){x.push_back(v[i].s.x);y.push_back(v[i].s.y);}
    }
    auto fit=wall_plane(v,exact,desk,b,rough.beta);
    Frame f=outline(c,v,desk,fit);
    const double mx=quantile(x,.5)/W,my=quantile(y,.5)/H;
    need(max(std::abs(mx-.5),std::abs(my-.5))<.34,Far);
    proof[0]=v.size();proof[1]=index+1;proof[2]=g.hits.size();proof[3]=g.hits.size();
    proof[4]=exact.size();proof[5]=fit.hits.size();proof[6]=b.band;
    proof[7]=fit.residual;proof[8]=fit.tilt;
    proof[9]=mx;proof[10]=my;proof[11]=f.left;proof[12]=f.right;
    proof[13]=f.top;proof[14]=f.step;proof[15]=f.w.z;proof[16]=1.;
    return f;
}

// Two adjacent walls can both be visible. Match entire rigid cuboids in 3D
// (including the hidden vertices), allowing a cyclic change of front. Keep
// one complete observation, never mix sizes or fill corners between them.
double disagreement(const double *a,const double *b){
    double error=0.;
    const double unit_step=min(a[31],b[31]);
    for(int i=0;i<8;i++){
        double distance=1.e15;
        for(int j=(i&1);j<8;j+=2){
            const auto u=a+3*i;const auto v=b+3*j;
            distance=min(distance,std::sqrt(sq(u[0]-v[0])+sq(u[1]-v[1])+sq(u[2]-v[2])));
        }
        error=max(error,distance/unit_step);
    }
    return error;
}

void ranked(const Model &c,const Desk &d,double *out,int mode,Report *report){
    auto b=axes(d);
    if(mode>=3)b.band=min(.32,b.band);
    auto points=elevated(c,d,b);
    auto groups=spatial_modes(points,b,mode>=4);
    Fault reason=TooSparse;
    int strongest=-1;
    Measurement best{};
    int complete=0;
    double mismatch=0.;
    for(size_t j=0;j<groups.size();++j){
        Measurement trial{};
        std::copy_n(out,Inside+8,trial.data());
        Serial note{};
        note[0]=groups[j].amount;
        note[1]=groups[j].hits.size();
        int status=0;
        try{
            auto f=fitted_mode(c,d,points,b,groups[j],int(j),trial.data()+WallPrior,mode>=4);
            save(note.data()+3,f.o);save(note.data()+6,f.w);
            // Only for operator guidance on a failed estimate.
            save(trial.data()+102,f.o);save(trial.data()+105,f.u);
            folded_wall(c,d,f,trial.data(),trial.data()+Inside,mode>=5);
            if(complete){
                mismatch=max(mismatch,max(disagreement(trial.data(),best.data()),
                                          disagreement(best.data(),trial.data())));
            }
            trial[WallPrior+17]=1.;
            complete++;
        }catch(Fault e){
            if(e==Failure||e==InputInvalid)throw;
            status=int(e);
        }
        if(report){
            note[2]=status;
            std::copy_n(trial.data()+WallPrior+5,11,note.data()+9);
            std::copy_n(trial.data()+71,7,note.data()+20);
            std::copy_n(trial.data()+24,15,note.data()+27);
            std::copy_n(trial.data()+96,6,note.data()+42);
            (*report)[j]=note;
        }
        const int grade=int(trial[71])*2+int(trial[66]);
        if(grade>strongest||(grade==5&&strongest==5&&trial[27]>best[27])){
            strongest=grade;
            best=trial;
            if(status)reason=Fault(status);
        }
    }
    // Two different panels are not a licence to choose a convenient answer.
    // In particular never return a complete record on a disagreement.
    need(complete<2||(mode>=5&&mismatch<=2.),Back);
    if(mode>=5&&complete){best[254]=complete;best[255]=mismatch;}
    if(strongest>=0)std::copy_n(best.data(),best.size(),out);
    need(complete>=1,reason);
}
} // namespace

extern "C" PGAPI int inspect_walls(const std::uint8_t *raw,size_t bytes,
                  const double* cal,size_t nc,double* output,size_t len,int mode){
    if(!raw||!cal||!output||bytes!=Input||nc!=6||len!=MaxWalls*TraceLength||
       mode<2||mode>6)return InputInvalid;
    std::fill_n(output,len,0.);
    Report rows{};
    int status=0;
    try{
        const Model c(cal,raw);
        Measurement state{};
        const Desk d=mode==6?floor_fit(c):broad_table(c,state.data()+Inside);
        save(state.data()+60,d.n);state[63]=d.b;state[64]=d.sd;state[65]=d.inliers;
        ranked(c,d,state.data(),mode,&rows);
    }catch(Fault e){status=int(e);}
    catch(...){return Failure;}
    for(auto &r:rows)output=std::copy_n(r.data(),r.size(),output);
    return status;
}

// Modes 1 to 5 use the wide sampling scheme. 6 retains the narrow desk.
// The same-exposure optical solve always checks every credible front peak.
extern "C" PGAPI int fitted_wall(const std::uint8_t *raw,size_t bytes,
                  const double* cal,size_t nc,double* output,size_t len,int mode){
    if(!raw||!cal||!output||bytes!=Input||nc!=6||len!=Inside+Details||
       mode<0||mode>6)return InputInvalid;
    std::fill_n(output,len,0.);
    try{
        const Model c(cal,raw);
        auto *proof=output+Inside;
        const Desk d=mode&&mode!=6?broad_table(c,proof):floor_fit(c);
        save(output+60,d.n);output[63]=d.b;output[64]=d.sd;output[65]=d.inliers;
        if(mode>=2){ranked(c,d,output,mode,nullptr);return 0;}
        const Frame f=find_wall(c,d,output+WallPrior);
        output[WallPrior+16]=1.;
        folded_wall(c,d,f,output,proof);
        output[WallPrior+17]=1.;
        return 0;
    }catch(Fault e){return int(e);}
    catch(...){return Failure;}
}
