// This companion translation unit leaves the sealed edge and parcel kernels intact.
#include "crease_kernel.cpp"
namespace {
struct LidSolution {
    Solution obs;
    Parcel body;
    std::array<double,State> state;
    size_t index;
};

// Compare the two projected BACK lines. A change of top plane height moves
// the inferred metric depth, even if both proposals hit the very same edge.
struct Coincidence {
    double normal=0.,along=0.;
    void compare(const Model &c,const Parcel &a,const Parcel &b){
        for(int eye=0;eye<2;++eye){
            P l=c.project(a.corner(5),eye), r=c.project(a.corner(7),eye);
            P t=unit(r-l), n{t.y,-t.x,0.};
            for(int k:{5,7}){
                P delta=c.project(b.corner(k),eye)-(k==5?l:r);
                normal=max(normal,std::abs(dot(n,delta)));
                along=max(along,std::abs(dot(t,delta))/length(r-l));
            }
        }
    }
    void both(const Model &c,const Parcel &a,const Parcel &b){
        compare(c,a,b);compare(c,b,a);
    }
};


// Integrate a single signed step across the projected normal. This avoids
// choosing the last point on a saturated gradient maximum. Projection gains
// and brightness endpoints belong to each eye and to each individual ray.
struct Crossing {
    double shift,disparity,scatter,scale;
    int support;
};

Crossing crossing(const Model &c,P a,P b,P axis,double unit_step){
    double shift[2],scatter[2],sign[2],scales[2];
    int accepted=51;
    for(int eye=0;eye<2;++eye){
        P dir=unit(c.project(b,eye)-c.project(a,eye));
        P normal{dir.y,-dir.x,0.};
        if(dot(c.project(a+axis*unit_step,eye)-c.project(a,eye),normal)<0.)normal=normal*(-1.);
        Values offsets[2],steps[2];
        int mask[2]{};
        for(int i=0;i<51;++i){
            P real=a+(b-a)*(.1+.8*i/50.);
            const P uv=c.project(real,eye);
            const double gain=dot(c.project(real+axis*unit_step,eye)-uv,normal);
            if(gain<.15)continue;
            std::array<int,37> grey;
            for(int j=0;j<37;++j)grey[j]=c.grey(uv+normal*((j-18)*.25),eye);
            if(*std::min_element(grey.begin(),grey.end())<0)continue;
            Values near(grey.begin(),grey.begin()+5),far(grey.end()-5,grey.end());
            const double level=quantile(near,.5),amp=quantile(far,.5)-level;
            if(std::abs(amp)<15.)continue;
            double area=0.,reverse=0.,prior=0.;
            for(const auto &g:grey){
                double step=std::clamp((g-level)/amp,0.,1.);
                area+=step;
                reverse+=max(0.,prior-step);
                prior=step;
            }
            if(reverse>.25)continue;
            const double delta=.25*(18.5-area);
            if(std::abs(delta)>1.8)continue;
            const int idx=amp<0.;
            mask[idx]|=1<<(i*4/51);
            offsets[idx].push_back(delta*unit_step/gain);
            steps[idx].push_back(unit_step/gain);
        }
        const int idx=offsets[0].size()<offsets[1].size();
        auto &d=offsets[idx];
        const int n=int(d.size());
        need(n>=23&&mask[idx]==15,WeakRim);
        accepted=min(n,accepted);
        shift[eye]=quantile(d,.5);sign[eye]=idx;scales[eye]=quantile(steps[idx],.5);
        for(auto &v:d)v=std::abs(v-shift[eye]);
        scatter[eye]=quantile(d,.5)/scales[eye];
    }
    const double scale=.5*(scales[0]+scales[1]);
    const double gap=std::abs(shift[0]-shift[1])/scale;
    const double spread=max(scatter[0],scatter[1]);
    need(sign[0]==sign[1]&&gap<.55&&spread<.55,WeakRim);
    return {.5*(shift[0]+shift[1]),gap,spread,scale,accepted};
}

struct Height {
    double shift,scatter;
    int spans,pairs;
};
Height balanced_height(const Model &c,const Parcel &p,double step){
    const P top=p.corner(1);
    const double roof=dot(top,p.v);
    Range r=region(c,p,1,8,2);
    Values bands[4][6];
    for(int y=r.y0;y<=r.y1;y++)for(int x=r.x0;x<=r.x1;x++){
        const double q=c.q(x,y);
        if(q<=0.||q<=c.dc)continue;
        P ray=c.ray(x,y);
        const double h=dot(ray,p.v);
        if(h>=-.01)continue;
        P local=ray*(roof/h)-top;
        double s=dot(local,p.u)/p.L,t=dot(local,p.w)/p.D;
        if(s<=.05||s>=.95||t<=.2||t>=.8)continue;
        double delta=h*c.fb/(q-c.dc)-roof;
        if(std::abs(delta)>=5.*step)continue;
        bands[int(4*s)][min(5,int((t-.2)*10.))].push_back(delta);
    }
    // Equal front and rear support, irrespective of holes or high texture
    // on one side. Each spatial pair can contribute only a single vote.
    Values votes;
    int count=0;
    for(auto &band:bands){
        Values temp;
        for(int k=0;k<3;++k){
            auto &l=band[k];auto &h=band[5-k];
            if(l.size()<4||h.size()<4)continue;
            temp.push_back(.5*(quantile(l,.5)+quantile(h,.5)));
        }
        if(temp.size()<2)continue;
        count+=int(temp.size());
        votes.push_back(quantile(temp,.5));
    }
    need(votes.size()>=3&&count>=7,Roof);
    const double shift=quantile(votes,.5);
    for(auto &v:votes)v=std::abs(v-shift);
    const double scatter=quantile(votes,.5)/step;
    need(scatter<.9&&std::abs(shift)<1.5*step,Roof);
    return {shift,scatter,int(votes.size()),count};
}

void balance(const Model &c,double *out,double *proof,bool resolving,int mode){
    auto get=[&](int j){return P{out[j*3],out[3*j+1],out[3*j+2]};};
    auto a=get(0);
    Parcel p{a,unit(get(2)-a),unit(get(1)-a),unit(get(4)-a),out[24],out[25],out[26]};
    Desk desk{P{out[60],out[61],out[62]},out[63],out[64],int(out[65])};
    double step=out[31];
    const auto rim=crossing(c,p.corner(5),p.corner(7),p.w,out[33]);
    // The old detector scans a half-pixel lattice. An apparent subpixel
    // shift larger than the aperture plus half a sample often indicates
    // a second transition (e.g. a printed stripe) inside the plateau.
    need(std::abs(rim.shift)<=.75*rim.scale,Interior);
    proof[0]=rim.shift;proof[1]=rim.scale;proof[2]=rim.disparity;
    proof[3]=rim.scatter;proof[4]=rim.support;
    if(mode&1)p.D+=rim.shift;
    if(mode&2){
        const auto adj=balanced_height(c,p,step);
        proof[5]=adj.shift;proof[6]=adj.scatter;proof[7]=adj.spans;proof[8]=adj.pairs;
        const P rear=(p.corner(5)+p.corner(7))*.5;
        // Each lateral strip votes once. When these disagree, shrink the
        // geometric increment toward the independently located fold.
        const double variance=sq(1.4826*1.2533*adj.scatter)/adj.spans;
        const double optical=.25/12.;
        const double delta=adj.shift*optical/(optical+variance);
        proof[5]=delta;
        p.Ht+=delta;
        p.D+=dot(rear,p.w)*delta/dot(rear,p.v);
    }
    if(mode&4){
        try{
            const auto foot=crossing(c,p.corner(0),p.corner(2),p.v,step);
            need(std::abs(foot.shift)<foot.scale,Adjacent);
            p.A=p.A+p.v*foot.shift;
            p.Ht-=foot.shift;
            proof[9]=foot.shift;
            proof[10]=foot.scale;
        }catch(Fault e){if(e==InputInvalid||e==Failure)throw;}
    }
    proof[11]=(p.D-out[26])/out[33];
    proof[12]=(p.Ht-out[25])/step;
    need(p.D>0&&p.Ht>0&&std::abs(proof[11])<=2.&&std::abs(proof[12])<=2.,Back);
    std::array<double,State> copy;
    std::copy_n(out,State,copy.begin());
    double *t=copy.data();
    t[33]=response(c,p);t[26]=p.D;t[29]+=proof[9];t[37]+=proof[5];
    top_test(c,p,t);solid(c,desk,p,t);verify_face(c,p,t);
    if(resolving){
        need(t[53]<1.&&t[52]>.5&&t[50]>=5&&t[51]>=2,Occlusion);
        need(transition(probe_rear(c,p,p.D,0.)),Occlusion);
    }
    for(int j=4;j<8;++j)save(t+3*j,p.corner(j));
    proof[13]=step;proof[14]=out[33];proof[15]=1.;
    std::copy_n(t,State,out);
}


// A near-parallel printed line can outrank the rear silhouette on a second
// scan. Detect a jump in image space after compensating the height change.
Parcel parcel_from(const double *s){
    auto get=[&](int j){return P{s[j*3],s[j*3+1],s[j*3+2]};};
    P a=get(0);
    return {a,unit(get(2)-a),unit(get(1)-a),unit(get(4)-a),s[24],s[25],s[26]};
}
struct Departure{
    int supported=0,known=0,continuing=0,departed=0,mask=0;
};
Departure separation(const Model &c,const Parcel &p){
    P uv=c.project(p.corner(5));
    P line=unit(c.project(p.corner(7))-uv);
    P n={line.y,-line.x,0.};
    if(dot(uv-c.project(p.corner(1)),n)<0.)n=n*(-1.);
    double h=dot(p.v,p.corner(1));
    Departure a;
    for(int j=0;j<33;++j){
        P focus=c.project(p.corner(5)+p.u*(p.L*(.1+.8*j/32.)));
        auto diff=[&](double d){
            P f=focus+n*d;
            int x=int(std::lrint(f.x)),y=int(std::lrint(f.y));
            double q=c.q(x,y);
            return q>c.dc&&q>0.?q-c.dc-c.fb*dot(c.ray(x,y),p.v)/h:1.e9;
        };
        if(std::abs(diff(-1.5))>.55||std::abs(diff(-2.5))>.55)continue;
        ++a.supported;
        const double u=diff(1.5),v=diff(2.5);
        if(u>1.e8||v>1.e8)continue;
        ++a.known;
        if(std::abs(u)<.55&&std::abs(v)<.55){
            ++a.continuing;
            a.mask|=1<<(4*j/33);
        }
        if(u< -1.5&&v< -1.5)++a.departed;
    }
    return a;
}
void check_jump(const Model &c,double *out,double *proof){
    const Parcel ref=parcel_from(out);
    const double d=out[35],shift=out[37];
    Parcel s=ref;
    s.D=d;s.Ht-=shift;
    Coincidence mismatch;
    mismatch.both(c,ref,s);
    proof[0]=mismatch.normal;
    if(mismatch.normal<1.)return;
    auto a=separation(c,ref);
    proof[1]=a.known;proof[2]=a.continuing;proof[3]=a.departed;proof[4]=a.mask;
    // Revise only with positive continuation evidence across the current peak.
    if(a.continuing<17||a.continuing*4<3*a.known||a.mask!=15)return;
    P rear=(s.corner(5)+s.corner(7))*.5;
    const double center=d+dot(rear,s.w)*shift/dot(rear,s.v);
    Parcel p=ref;
    const double step=out[33];
    need(center>5.*step,Interior);
    auto peaks=scan(c,p.corner(1),p.corner(3),p.w,center-2.5*step,center+2.5*step,.4*step);
    need(peaks[0].fraction>.5,Interior);
    p.D=peaks[0].pos;
    Coincidence match;match.both(c,p,s);
    proof[5]=match.normal;
    need(match.normal<=1.,Interior);
    const auto b=separation(c,p);
    proof[6]=b.known;proof[7]=b.departed;
    need(b.departed>=17&&b.departed*4>=3*b.known&&b.continuing<=4,Interior);
    need(transition(probe_rear(c,p,p.D,0.)),Interior);
    Desk desk{P{out[60],out[61],out[62]},out[63],out[64],int(out[65])};
    out[26]=p.D;out[34]=peaks[0].fraction;
    top_test(c,p,out);solid(c,desk,p,out);verify_face(c,p,out);
    for(int j=4;j<8;++j)save(out+3*j,p.corner(j));
    proof[8]=1.;
}

void reconstruct(const Model &c,const double *old,double *final,double *proof){
    need(old[71]==1.&&old[66]>0.,Back);
    const Desk d{P{old[60],old[61],old[62]},old[63],old[64],int(old[65])};
    Frame f=panel(c,d,{old[67],old[68],old[69],old[70],0.});
    std::array<double,State> seed;
    std::copy_n(old,State,seed.begin());
    Peaks peaks;
    Parcel base=visible_panel(c,f,seed.data(),peaks,true);
    Values starts{base.Ht};
    for(const auto &k:peaks)
        if(k.fraction>.40&&k.pos>=f.highV-2.*f.step&&
           std::abs(k.pos-(base.Ht+seed[29]))>f.step)starts.push_back(k.pos-seed[29]);
    std::vector<LidSolution> passed;
    for(size_t i=0;i<starts.size();++i){
        try{
            auto state=seed;
            double *t=state.data();
            Parcel body=base;
            body.Ht=starts[i];
            need(body.Ht>=16.*f.step,Small);
            initial_roof(c,body,t,true);
            refine_roof(c,body,t,true);
            top_test(c,body,t);
            solid(c,d,body,t);
            verify_face(c,body,t);
            passed.push_back({{starts[i],t[25],body.D,t[33],t[36],t[38]},body,state,i});
        }catch(Fault fault){
            if(fault==Failure||fault==InputInvalid)throw;
        }
    }
    proof[0]=passed.size();
    need(passed.size()==2,Back);
    auto &x=passed[0],&y=passed[1];
    auto &a=x.obs,&b=y.obs;
    proof[1]=std::abs(a.height-b.height)/f.step;
    proof[2]=std::abs(a.depth-b.depth)/max(a.scale,b.scale);
    need(proof[1]<=2.&&proof[2]>2.,Back);
    Coincidence agreement;
    agreement.both(c,x.body,y.body);
    proof[3]=agreement.normal;proof[4]=agreement.along;
    need(agreement.normal<=1.&&agreement.along<=.05,Back);
    Parcel h=base;
    h.Ht=paired_fold(c,base,f.step,a,b,5);
    proof[5]=1.;
    const double u=response(c,h);
    const double center=.5*(a.depth+b.depth);
    Peaks edges=scan(c,h.corner(1),h.corner(3),h.w,max(3*u,center*.5),center*1.6,.5*u);
    Peak e=select_rear(c,h,edges,u,false);
    need(e.fraction>.45&&e.pos>0.,Back);
    h.D=e.pos;
    proof[6]=std::abs(h.D-a.depth)/max(u,a.scale);
    proof[7]=std::abs(h.D-b.depth)/max(u,b.scale);
    for(const auto &v:passed){
        need(std::abs(h.Ht-v.body.Ht)<=2*f.step&&
            std::abs(h.D-v.body.D)<=2*max(u,v.obs.scale),Back);
        agreement.both(c,v.body,h);
    }
    proof[3]=agreement.normal;proof[4]=agreement.along;
    need(agreement.normal<=1.&&agreement.along<=.05,Back);
    Boundary boundary=probe_rear(c,h,h.D,0.);
    proof[8]=boundary.inside;proof[9]=boundary.known;proof[10]=boundary.same;
    proof[11]=boundary.split;proof[12]=boundary.lateral;
    need(transition(boundary),Occlusion);
    auto &winner=x.state[53]<y.state[53]?x:y;
    auto state=winner.state;
    double *t=state.data();
    t[33]=u;t[34]=e.fraction;
    top_test(c,h,t);solid(c,d,h,t);verify_face(c,h,t);
    need(t[53]<1.&&t[52]>.5&&t[50]>=5&&t[51]>=2,Occlusion);
    for(int j=4;j<8;++j)save(t+3*j,h.corner(j));
    t[26]=h.D;t[71]=2.;
    t[87]=starts.size();t[88]=winner.index;t[89]=starts[winner.index]+t[29];t[90]=2.;
    t[91]=1.;t[92]=h.Ht-winner.obs.height;t[93]=h.D-winner.obs.depth;
    t[94]=std::abs(a.ridge-b.ridge);t[95]=std::abs(a.height-b.height);
    t[37]+=t[92];
    // Estimate the final top from spatially balanced Q6 before releasing.
    balance(c,t,proof+16,true,7);
    h=parcel_from(t);
    agreement.both(c,x.body,h);agreement.both(c,y.body,h);
    proof[3]=agreement.normal;proof[4]=agreement.along;
    proof[6]=max(proof[6],std::abs(h.D-a.depth)/max(t[33],a.scale));
    proof[7]=max(proof[7],std::abs(h.D-b.depth)/max(t[33],b.scale));
    need(agreement.normal<=1.&&agreement.along<=.05&&max(proof[6],proof[7])<=2.,Back);
    boundary=probe_rear(c,h,h.D,0.);
    proof[8]=boundary.inside;proof[9]=boundary.known;proof[10]=boundary.same;
    proof[11]=boundary.split;proof[12]=boundary.lateral;
    need(transition(boundary),Occlusion);
    proof[13]=t[52];proof[14]=t[53];proof[15]=1.;
    std::copy_n(t,State,final);
}
} // namespace

// 245 original outputs, followed by 16 doublet, 16 integration and 9
// print-disambiguation fields. No Q6 code is interpolated or substituted.
extern "C" PGAPI int integrated_roof(const std::uint8_t* raw,size_t bytes,
        const double* cal,size_t nc,double* output,size_t len){
    constexpr size_t edge=2*State+21;
    if(!output||len!=edge+41)return InputInvalid;
    std::fill_n(output,len,0.);
    const int rc=parcel_now(raw,bytes,cal,nc,output,State,5);
    if(rc&&rc!=Back)return rc;
    try{
        Model c(cal,raw);
        if(rc==Back)reconstruct(c,output,output,output+edge);
        else{
            // Only the optical phase and foot shift change on a directly
            // verified roof. A noisy Q6 height must not overwrite it.
            check_jump(c,output,output+edge+32);
            try{balance(c,output,output+edge+16,false,5);}
            catch(Fault e){
                if(e==Failure||e==InputInvalid)return int(e);
                std::fill_n(output+edge+16,16,0.);
            }
        }
        try{recover(c,output,output+State,output+2*State);}
        catch(Fault e){
            if(e==Failure||e==InputInvalid)return int(e);
            output[2*State+20]=double(e);
        }
        return 0;
    }catch(Fault e){
        if(e==Failure||e==InputInvalid)return int(e);
        // A demonstrated stripe continuation invalidates a previously
        // plausible box. Keep just the verified front of this exposure.
        output[71]=1.;
        std::fill_n(output+edge,41,0.);
        return Back;
    }catch(...){return Failure;}
}
