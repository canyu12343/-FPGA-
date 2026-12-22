// Two verticals and two independent lid edges, all in one exposure.
// A projected return is accepted only when the board measures a second
// surface in that very region. No front appearance or dimensions are stored.
#include "support_vote.cpp"

namespace {
constexpr size_t Layer=State+WallN;
constexpr size_t Arm=Layer+8, Closure=Arm+10, Total=Closure+31;
using Observation=std::array<double,Total>;

double normal_mm(const Model &c,P a,P b,P dir,double scale){
    P tangent=unit(c.project(b)-c.project(a));
    P n={tangent.y,-tangent.x,0.};
    P t=(a+b)*.5;
    double gain=std::abs(dot(n,c.project(t+dir*scale)-c.project(t)));
    need(gain>.09,EdgeOn);
    return scale/gain;
}

struct Junction {
    double front,side,merit;
};
// Require independent evidence of the same top plane in both directions.
// A line across the rear of the lid is a poor explanation for the front
// crease if it doesn't intersect the side at the same physical height.
Junction meet(const Peaks &front,const Peaks &side,const Frame &f,double base){
    Junction best{};
    for(const auto &l:front){
        if(l.fraction<.5||l.pos<f.highV-3.*f.step)continue;
        for(const auto &r:side){
            if(r.fraction<.5)continue;
            double error=std::abs(r.pos+base-l.pos)/f.step;
            if(error>=2.5)continue;
            double score=std::sqrt(l.score*r.score*l.fraction*r.fraction)/(1.+.18*sq(error));
            if(score>best.merit)best={l.pos-base,r.pos,score};
        }
    }
    need(best.merit>=.20,Adjacent);
    return best;
}

void measure_corner(const Model &c,const Desk &desk,const Frame &f,double *t){
    double *m=t+Closure;
    t[66]=1.;
    m[0]=1.;
    Peaks rim;
    Parcel p=edge_panel(c,f,t,rim);
    m[0]=2.;
    int j=dot(p.A,p.u)>0.?0:2;
    double sign=j?1.:-1.,s=f.step;
    P origin=p.corner(j);
    for(int eye=0;eye<2;eye++)
        need(sign*dot(origin-P{eye*c.B,0.,0.},p.u)<-.13*origin.z,EdgeOn);
    const double projected=f.highV-t[29];
    need(projected>16.*s,Small);
    const P up=origin+f.v*projected;
    const double normal=normal_mm(c,origin,up,p.w,s);
    m[0]=3.;
    auto edges=scan(c,origin,up,p.w,8.*normal,2.*max(projected,p.L),.55*normal);
    need(edges[0].fraction>.6,WeakRim);
    const auto edge=edges.front();
    m[1]=edge.pos;m[2]=edge.fraction;
    P end=origin+p.w*edge.pos;
    m[0]=4.;
    const auto detail=crossing(c,end,end+p.v*projected,p.w,normal);
    need(std::abs(detail.shift)<1.5*detail.scale,WeakRim);
    m[3]=detail.shift;m[4]=detail.scale;m[5]=detail.support;
    m[6]=detail.scatter;m[7]=detail.disparity;
    const double span=edge.pos+detail.shift;
    p.D=span;
    m[8]=span;
    need(span>10.*detail.scale,EdgeOn);
    end=origin+p.w*span;
    m[0]=5.;
    const auto bottom=scan(c,origin,end,p.v,-10*s,10*s,.55*s);
    need(bottom[0].fraction>.55,Adjacent);
    const double foot=joint(c,bottom,s,origin,end,p.v);
    m[9]=foot/s;m[10]=bottom[0].fraction;
    need(std::abs(foot)<3.*s,Adjacent);
    m[0]=6.;
    const auto side=scan(c,origin,end,p.v,projected*.77,projected+max(.24*projected,20*s),.55*s);
    const auto k=meet(rim,side,f,t[29]);
    m[11]=k.front;m[12]=k.side;m[13]=k.merit;
    m[14]=(k.front-k.side)/s;
    p.Ht=.5*(k.front+k.side);
    t[33]=response(c,p);t[35]=p.D;
    m[0]=7.;
    verify_face(c,p,t);
    return_face(c,p,t+Arm);
    need(t[Arm+7]==1.,Adjacent);
    m[0]=8.;
    // Use independent 11x11 Q6 tiles on the roof. The second optical
    // scan below can only check the measured side, never set its length.
    refine_roof(c,p,t,false);
    need(std::abs(t[37])<2.5*s,Roof);
    m[15]=p.D;
    m[16]=p.Ht;
    m[17]=t[37]/s;
    m[0]=9.;
    m[18]=normal_mm(c,p.corner(5),p.corner(7),p.w,s);
    const double gap=(p.D-span)/m[18];
    m[19]=gap;
    need(std::abs(gap)<1.75,Back);
    // The same rear ray moves in depth as the lid height changes. Reconcile
    // the two observations, limiting displacement on both verticals.
    P point=(p.corner(5)+p.corner(7))*.5;
    double range=dot(point,p.w);
    need(range>0.,Back);
    double delta=(span-p.D)*dot(point,p.v)/range;
    m[20]=delta/s;
    need(std::abs(delta)<1.75*s,Roof);
    p.Ht+=delta;
    double contact=.5*foot;
    p.A=p.A+p.v*contact;
    p.Ht-=contact;
    p.D=span;
    t[29]+=contact;t[37]+=delta;
    t[30]=t[29]+p.Ht;
    t[26]=span;t[33]=response(c,p);
    m[0]=10.;
    verify_face(c,p,t);
    return_face(c,p,t+Arm);
    need(t[Arm+7]==1.,Adjacent);
    m[0]=11.;
    top_test(c,p,t);
    m[0]=12.;
    solid(c,desk,p,t);
    for(int i=4;i<8;i++)save(t+3*i,p.corner(i));
    m[21]=p.L;m[22]=p.Ht;m[23]=t[36];m[24]=t[27];m[25]=t[51];m[26]=t[29];
    m[27]=s;m[28]=t[34];m[29]=t[53];m[30]=1.;
    t[71]=2.;t[87]=1.;t[90]=1.;t[89]=t[30];t[State+17]=1.;
    m[0]=13.;
}


// Classify directions on a small deterministic subset. Expensive
// connectivity operates only after nonmaximum suppression. Final fitting,
// support counts and all optical tests still use the original lattice.
std::vector<RegionPeak> shortlist(const Votes &cloud,const Basis &b){
    const auto peaks=winners(cloud,b);
    const size_t every=max(size_t(1),cloud.size()/2200);
    std::vector<IDs> previous;
    std::vector<RegionPeak> out;
    std::vector<unsigned char> inside(1+cloud.size()/every);
    for(const auto &peak:peaks){
        IDs coarse;
        for(size_t i=0,k=0;i<cloud.size();i+=every,k++){
            const auto &s=cloud[i].s;
            inside[k]=std::abs(s.d-dot(s.ray,peak.estimate))<2.*b.band;
            if(inside[k])coarse.push_back(int(k));
        }
        if(coarse.size()<8)continue;
        bool duplicate=false;
        for(const auto &last:previous){
            size_t matches=0;
            for(int k:last)matches+=inside[k];
            if(matches>.50*min(coarse.size(),last.size())){duplicate=true;break;}
        }
        if(duplicate)continue;
        previous.push_back(std::move(coarse));
        IDs selected;
        for(size_t i=0;i<cloud.size();i++){
            const auto &s=cloud[i].s;
            if(std::abs(s.d-dot(s.ray,peak.estimate))<2.*b.band)selected.push_back(int(i));
        }
        if(selected.size()<32)continue;
        auto hits=dense_patch(cloud,selected);
        if(hits.size()<32)continue;
        Values xs,ys;
        double w=0.;
        for(int j:hits){
            const auto &s=cloud[j];
            w+=s.weight;xs.push_back(s.s.x);ys.push_back(s.s.y);
        }
        const double x=quantile(xs,.5)/W,y=quantile(ys,.5)/H;
        if(max(std::abs(x-.5),std::abs(y-.5))>=.34)continue;
        out.push_back({peak.estimate,std::sqrt(w)/(1.+12.*(sq(x-.5)+sq(y-.5))),std::move(hits)});
        if(out.size()>=MaxWalls)break;
    }
    std::stable_sort(out.begin(),out.end(),[](const auto &x,const auto &y){
        return x.amount>y.amount;
    });
    return out;
}

void corners(const Model &c,double *out,int mode){
    const auto desk=(mode&1)?broad_table(c,out+Layer):floor_fit(c);
    save(out+60,desk.n);out[63]=desk.b;out[64]=desk.sd;out[65]=desk.inliers;
    auto axis=axes(desk);
    axis.band=min(.32,axis.band);
    const auto pts=elevated(c,desk,axis);
    const auto groups=(mode&2)?shortlist(pts,axis):spatial_modes(pts,axis,true);
    Fault failure=TooSparse;
    double grade=-1.;
    Observation m{};
    for(size_t i=0;i<groups.size();i++){
        Observation one{};
        std::copy_n(out,Total,one.data());
        Fault status=TooSparse;
        try{
            Frame front=fitted_mode(c,desk,pts,axis,groups[i],int(i),one.data()+State,true);
            measure_corner(c,desk,front,one.data());
            std::copy_n(one.data(),Total,out);
            return;
        }catch(Fault e){
            if(e==InputInvalid||e==Failure)throw;
            status=e;
        }
        if(one[Closure]>grade){
            grade=one[Closure];
            m=one;failure=status;
        }
    }
    if(grade>=0.)std::copy_n(m.data(),Total,out);
    throw failure;
}
} // namespace

extern "C" PGAPI int measured_corner(const std::uint8_t *raw,size_t bytes,const double *cal,
              size_t nc,double *output,size_t n,int mode){
    if(!raw||!cal||!output||bytes!=Input||nc!=6||n!=Total||(mode<0||mode>3))return InputInvalid;
    std::fill_n(output,n,0.);
    try{
        const Model c(cal,raw);
        corners(c,output,mode);
        return 0;
    }catch(Fault e){return int(e);}
    catch(...){return Failure;}
}
