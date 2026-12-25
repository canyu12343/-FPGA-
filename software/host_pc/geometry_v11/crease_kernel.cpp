// One-dimensional binocular optical fit and a final Q6 proof.
// Reuse the sealed parcel implementation for camera, desk and solid checks.
#include "parcel_kernel.cpp"

namespace {

struct CDF {
    static constexpr int steps=2048;
    std::array<double,8*steps+1> table{};
    CDF(){
        for (int j=0;j<=8*steps;++j)
            table[j]=.5*std::erfc(double(j)/(std::sqrt(2.)*steps));
    }
    double operator()(double t)const{
        if (t<=-8.)return 0.;
        if (t>= 8.)return 1.;
        const double a=std::abs(t)*steps;
        const int i=int(a);
        const double y=table[i]+(a-i)*(table[i+1]-table[i]);
        return t>0?1.-y:y;
    }
};

struct Grade {
    double energy=1.e10,sigma=0.,contrast=0.,average=0.,worst=0.;
};

Grade match_side(const double* grid,const double* observations,int n,
                 double step,const double* par,double blur,const CDF &cdf){
    // The rear transition is a projection of the actual, common side wall.
    // Its offset differs between the two eyes and can even be zero in one.
    double transitions[2]{};
    for(int e=0;e<2;++e)
        transitions[e]=step+max(0.,par[e]-step)*par[e+2];
    const bool single=transitions[0]==step && transitions[1]==step;
    double norm=0.,cross_term=0.;
    std::array<double,768> diff,delta;
    for(int i=0;i<n;++i){
        const double g=cdf((grid[i]-step)/blur);
        for(int e=0;e<2;++e){
            const double h=single?g:cdf((grid[i]-transitions[e])/blur);
            const int j=i+n*e;
            diff[j]=observations[j]-h;
            delta[j]=g-h;
            cross_term+=diff[j]*delta[j];
            norm+=sq(delta[j]);
        }
    }
    double alpha=norm==0.?1.:std::clamp(cross_term/max(1.e-9,norm),-.25,1.25);
    double loss=0.,eye[2]{};
    for(int j=0;j<2*n;++j){
        const double d=sq(diff[j]-alpha*delta[j]);
        eye[j>=n]+=d;
        loss+=std::sqrt(.0064+d)-.08;
    }
    return {loss/(2*n),blur,alpha,std::sqrt((eye[0]+eye[1])/(2*n)),std::sqrt(max(eye[0],eye[1])/n)};
}

void check_values(const double* x,size_t n){
    for(size_t i=0;i<n;++i)need(std::isfinite(x[i])&&std::abs(x[i])<1.e6,InputInvalid);
}

} // namespace

extern "C" PGAPI int fit_profiles(const double* x,size_t n,const double* obs,size_t m,
        const double* p,size_t params,double* out,size_t length_out){
    if(!x||!obs||!p||!out||n<20||n>384||m!=2*n||params!=5||length_out!=7)return InputInvalid;
    try{
        check_values(x,n);check_values(obs,m);check_values(p,params);
        need(p[4]==0.||(p[4]>=.5&&p[4]<3.),InputInvalid);
        double extent=0.;
        for(int e=0;e<2;++e){
            need(p[2+e]>0.&&p[2+e]<1.,InputInvalid);
            extent=max(extent,p[e]*p[e+2]/(1.-p[e+2]));
        }
        need(extent<=36.,EdgeOn);
        const int start=-28-int(std::ceil(8.*extent));
        int chosen=start;
        static const CDF cdf;
        Grade best;
        Values costs;
        costs.reserve(29-start);
        const int count=p[4]==0.?13:1;
        for(int j=start;j<=28;++j){
            double value=1.e10;
            for(int t=0;t<count;++t){
                const double blur=p[4]==0.?.6+.15*t:p[4];
                Grade trial=match_side(x,obs,int(n),.125*j,p,blur,cdf);
                if (trial.energy<best.energy){best=trial;chosen=j;}
                value=min(value,trial.energy);
            }
            costs.push_back(value);
        }
        need(chosen>start+1&&chosen<27,WeakRim);
        double second=1.e10;
        for(int j=start;j<=28;++j)
            if(std::abs(j-chosen)>=8)second=min(second,costs[j-start]);
        const int i=chosen-start;
        const double a=costs[i-1],b=costs[i],c=costs[i+1];
        out[0]=.125*chosen+.0625*(a-c)/max(1.e-10,a+c-2*b);
        out[1]=best.contrast;out[2]=best.sigma;
        out[3]=best.average;out[4]=best.worst;
        out[5]=second-b;out[6]=b;
        return 0;
    }catch(Fault e){return int(e);}
    catch(...){return Failure;}
}

extern "C" PGAPI int confirm_crease(const std::uint8_t* raw,size_t bytes,
        const double* cal,size_t nc,const double* pts,size_t np,double* result,size_t len){
    if(!raw||!cal||!pts||!result||bytes!=Input||nc!=6||np!=24||len!=State)return InputInvalid;
    std::fill_n(result,State,0.);
    try{
        check_values(pts,np); check_values(cal,nc);
        Model c(cal,raw);
        auto get=[&](int k){return P{pts[3*k],pts[3*k+1],pts[3*k+2]};};
        P a=get(0),u=get(2)-a,v=get(1)-a,w=get(4)-a;
        Parcel trial{a,unit(u),unit(v),unit(w),length(u),length(v),length(w)};
        need(std::abs(dot(trial.u,trial.v))<1.e-5 &&
             std::abs(dot(trial.v,trial.w))<1.e-5 &&
             std::abs(dot(trial.w,trial.u))<1.e-5 &&
             dot(cross(trial.v,trial.u),trial.w)>.9999,Degenerate);
        for(int i=0;i<8;++i)need(length(trial.corner(i)-get(i))<.001,InputInvalid);
        const Desk d=floor_fit(c);
        need(dot(trial.v,d.n)>.9999,Vertical);
        result[33]=response(c,trial);
        verify_face(c,trial,result);
        top_test(c,trial,result);
        solid(c,d,trial,result);
        return 0;
    }catch(Fault e){return int(e);}
    catch(...){return Failure;}
}

// Integrate the current candidate on the sensor lattice. Keep the old and
// revised estimates separate until both per-camera and Q6 checks complete.
namespace {
struct SideStrip {
    Values x,obs;
    std::array<double,5> par{};
    double scale=0.,gap[2]{};
};

SideStrip strip(const Model &c,const Parcel &b,int j){
    SideStrip o;
    const P a=b.corner(2*j),out=b.u*(2*j-1.);
    const double scale=(a+b.v*(b.Ht*.5)).z/c.fx;
    need(scale>0.&&std::isfinite(scale),Small);
    o.scale=scale;
    double extent=0.,largest=0.,cut0=.15,cut1=.85;
    for(int e=0;e<2;++e){
        const P t=P{c.B*e,0.,0.}-a;
        double front=-dot(t,b.w);
        need(front>0.&&b.D>0.,EdgeOn);
        double fraction=b.D/(front+b.D);
        double exit=dot(t,out)/scale;
        o.par[e]=exit;
        o.par[e+2]=fraction;
        o.gap[e]=fraction*max(0.,exit);
        largest=max(largest,o.gap[e]);
        extent=max(extent,o.gap[e]/(1.-fraction));
        double cut=dot(t,b.v)*fraction/b.Ht;
        cut0=max(cut0,cut+.07);
        cut1=min(cut1,1.-fraction+cut-.07);
    }
    const double limit=min(7.,.24*b.L/scale);
    need(limit>=5.&&b.Ht/scale>=16.,Small);
    need(extent<min(.43*b.L/scale,36.),EdgeOn);
    const double low=largest>0.?cut0:.17;
    const double high=largest>0.?cut1:.83;
    need((high-low)*b.Ht>=8.*scale,EdgeOn);
    for(double d=-limit-extent;d<limit+largest+.125;d+=.25)o.x.push_back(d);
    const int n=int(o.x.size());
    need(n>=20&&n<=384,WeakRim);
    o.obs.resize(2*n);
    constexpr int M=37;
    Values grey(M*n);
    auto median=[](const double* p){
        std::array<double,7> window;
        std::copy_n(p,7,window.begin());
        std::nth_element(window.begin(),window.begin()+3,window.end());
        return window[3];
    };
    for(int e=0;e<2;++e){
        Values step(M),level(M);
        for(int row=0;row<M;++row){
            P pt=a+b.v*(b.Ht*(low+(high-low)*row/(M-1.)));
            const auto offset=row*n;
            for(int k=0;k<n;++k){
                int val=c.grey(c.project(pt+out*(o.x[k]*scale),e),e);
                need(val>=0,Cut);
                grey[offset+k]=val;
            }
            level[row]=median(grey.data()+offset);
            step[row]=median(grey.data()+offset+n-7)-level[row];
        }
        Values tmp=step;
        const double contrast=quantile(tmp,.5);
        need(std::abs(contrast)>16.,WeakRim);
        std::vector<int> keep;
        for(int row=0;row<M;++row)
            if((contrast>0?1.:-1.)*step[row]>max(12.,.35*std::abs(contrast)))keep.push_back(row);
        need(keep.size()>=20,WeakRim);
        tmp.resize(keep.size());
        for(int k=0;k<n;++k){
            size_t i=0;
            for(int r:keep)tmp[i++]=double(float(grey[r*n+k]-level[r])/float(step[r]));
            o.obs[e*n+k]=double(float(quantile(tmp,.5)));
        }
    }
    return o;
}

void recover(const Model &c,const double* old,double* now,double* summary){
    auto get=[&](int i){return P{old[3*i],old[3*i+1],old[3*i+2]};};
    P a=get(0);
    Parcel b{a,unit(get(2)-a),unit(get(1)-a),unit(get(4)-a),old[24],old[25],old[26]};
    const Desk desk{P{old[60],old[61],old[62]},old[63],old[64],int(old[65])};
    need(dot(b.v,desk.n)>.9999&&std::abs(dot(b.u,b.w))<1.e-5,Degenerate);
    SideStrip views[2]={strip(c,b,0),strip(c,b,1)};
    const int first=int(max(views[1].gap[0],views[1].gap[1])<max(views[0].gap[0],views[0].gap[1]));
    double shift[2]{},sigma=0.;
    for(int i:{first,1-first}){
        auto &s=views[i];
        s.par[4]=sigma;
        double *out=summary+10*i;
        const int rc=fit_profiles(s.x.data(),s.x.size(),s.obs.data(),s.obs.size(),s.par.data(),5,out,7);
        if(rc)throw Fault(rc);
        sigma=out[2];
        out[7]=s.gap[0];out[8]=s.gap[1];out[9]=s.scale*out[0];
        need(out[4]<.09&&out[5]>.003,WeakRim);
        if(std::abs(out[0])>2.75)need(out[0]<0.&&out[1]>.1&&out[1]<.9,Interior);
        shift[i]=out[9];
    }
    b.A=b.A-b.u*shift[0];
    b.L+=shift[0]+shift[1];
    need(b.L>0.,Small);
    std::copy_n(old,State,now);
    now[33]=response(c,b);
    verify_face(c,b,now);
    top_test(c,b,now);
    solid(c,desk,b,now);
    for(int j=4;j<8;++j)save(now+3*j,b.corner(j));
}
} // namespace

// Layout: [baseline 112, updated 112, left/right 10 each, status].
// The pre-existing solution is retained verbatim when an optical band is
// ambiguous. An internal error is not a normal geometry rejection.
extern "C" PGAPI int integrated_crease(const std::uint8_t* raw,size_t bytes,
        const double* cal,size_t nc,double* output,size_t len){
    if(!raw||!cal||!output||bytes!=Input||nc!=6||len!=2*State+21)return InputInvalid;
    std::fill_n(output,len,0.);
    const int rc=parcel_now(raw,bytes,cal,nc,output,State,5);
    if(rc)return rc;
    try{
        Model c(cal,raw);
        recover(c,output,output+State,output+2*State);
        return 0;
    }catch(Fault e){
        if(e==Failure||e==InputInvalid)return int(e);
        output[2*State+20]=double(e);
        return 0;
    }catch(...){return Failure;}
}
