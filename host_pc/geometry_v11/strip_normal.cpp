// Student-t line likelihood for one camera. Every iteration eliminates
// the nuisance radiances for the CURRENT projection. No temporal state,
// extrapolation of range or dimension prior lives in this kernel.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#if defined(_WIN32)
#define PG_EXPORT __declspec(dllexport)
#else
#define PG_EXPORT __attribute__((visibility("default")))
#endif

namespace {
constexpr int N=9, P=7, MaxStrips=768;
constexpr double Nu=7.;
using Index=std::int32_t;

template<int M>
bool invert(double (&a)[M][M],double &logDet) {
    // L and its inverse share the lower triangle. Positive definiteness
    // is mandatory. Never substitute the identity on a failed solve.
    for(int i=0;i<M;++i) {
        for(int j=0;j<=i;++j) {
            double t=a[i][j];
            for(int k=0;k<j;++k)t-=a[i][k]*a[j][k];
            if(j==i) {
                if(!(t>1.e-14))return false;
                logDet+=std::log(t);
                a[i][j]=1./std::sqrt(t);
            } else a[i][j]=t*a[j][j];
        }
    }
    for(int i=1;i<M;++i)for(int j=0;j<i;++j){
        double val=0.;
        for(int k=j;k<i;++k)val+=a[i][k]*a[k][j];
        a[i][j]=-val*a[i][i];
    }
    for(int i=0;i<M;++i)for(int j=i;j<M;++j){
        double val=0.;
        for(int k=j;k<M;++k)val+=a[k][i]*a[k][j];
        a[i][j]=val;
    }
    for(int i=1;i<M;++i)for(int j=0;j<i;++j)a[i][j]=a[j][i];
    return true;
}

template<int F>
struct Line {
    static constexpr int K=F+3;
    double a[N][K],inv[N][N],invA[N][K],diag[N],gram[K][K],rhs[K];
    double power,weight,z[N];
    bool init(const double *fractions,const double *pos,const double *texture,
              const Index *ids,const double *y,double &logDet) {
        for(int j=0;j<N;++j) {
            double sum=0.;
            for(int f=0;f<F;++f)sum+=(a[j][f]=fractions[ids[j]*F+f]);
            a[j][F]=1.-sum;
            a[j][F+1]=sum*pos[2*ids[j]];
            a[j][F+2]=sum*pos[2*ids[j]+1];
        }
        for(int j=0;j<N;++j) {
            for(int k=0;k<=j;++k) {
                double value=j==k?2.5:0.;
                for(int f=0;f<=F;++f)value+=texture[(f*N+j)*N+k]*a[j][f]*a[k][f];
                inv[j][k]=value;
            }
            diag[j]=inv[j][j];
        }
        if(!invert(inv,logDet))return false;
        for(int j=0;j<N;++j)for(int f=0;f<K;++f) {
            double t=0.;
            for(int k=0;k<N;++k)t+=inv[j][k]*a[k][f];
            invA[j][f]=t;
        }
        for(int i=0;i<K;++i) {
            for(int j=0;j<K;++j) {
                double t=0.;
                for(int k=0;k<N;++k)t+=a[k][i]*invA[k][j];
                gram[i][j]=t;
            }
            double t=0.;
            for(int k=0;k<N;++k)t+=y[k]*invA[k][i];
            rhs[i]=t;
        }
        weight=1.;
        return true;
    }
    void update(const double *beta,const double *y,double *err) {
        for(int j=0;j<N;++j){
            double t=-y[j];
            for(int f=0;f<K;++f)t+=a[j][f]*beta[f];
            err[j]=t;
        }
        power=0.;
        for(int j=0;j<N;++j){
            double t=0.;
            for(int k=0;k<N;++k)t+=inv[j][k]*err[k];
            z[j]=t;
            power+=t*err[j];
        }
        weight=(Nu+N)/(Nu+power);
    }
};

struct Cluster {
    double score[P]{};
    double nuisance[6]{};
};

template<int F>
int evaluate(int n,const double *fractions,const double *deriv,const double *pos,
             const Index *idx,const Index *group,const double *texture,const double *y,
             const double *mean,const double *prior,double *out) {
    constexpr int K=F+3;
    std::vector<Line<F>> lines(n);
    std::vector<double> errors(n*N);
    double logdet=0.;
    for(int i=0;i<n;++i) {
        if(!lines[i].init(fractions,pos,texture+i*(F+1)*N*N,idx+i*N,y+i*N,logdet))return 2;
    }
    double beta[K],change=0.,H[K][K]{};
    std::copy_n(mean,K,beta);
    for(int pass=0;pass<24;++pass) {
        double rhs[K];
        for(int f=0;f<K;++f) {
            for(int g=0;g<K;++g)H[f][g]=f==g?prior[f]:0.;
            rhs[f]=prior[f]*mean[f];
        }
        for(const auto &line:lines)for(int f=0;f<K;++f) {
            for(int g=0;g<K;++g)H[f][g]+=line.weight*line.gram[f][g];
            rhs[f]+=line.weight*line.rhs[f];
        }
        double ignored=0.;
        if(!invert(H,ignored))return 2;
        change=0.;
        for(int f=0;f<K;++f) {
            double t=0.;
            for(int g=0;g<K;++g)t+=H[f][g]*rhs[g];
            change=std::max(change,std::abs(t-beta[f]));
            beta[f]=t;
        }
        for(int i=0;i<n;++i)lines[i].update(beta,y+i*N,errors.data()+i*N);
        if(change<1.e-4)break;
    }
    if(!(change<.04))return 3;
    double value=logdet;
    for(int f=0;f<K;++f)value+=prior[f]*(beta[f]-mean[f])*(beta[f]-mean[f]);
    double info[P][P]{},grad[P]{},link[K][P]{},normal[K][K]{};
    std::vector<Cluster> blocks(n);
    for(int f=0;f<K;++f)normal[f][f]=prior[f];
    for(int i=0;i<n;++i) {
        const auto &line=lines[i];
        const auto a=line.a;
        auto &block=blocks[group[i]];
        const auto Kf=texture+i*(F+1)*N*N;
        const double w=line.weight;
        value+=(Nu+N)*std::log1p(line.power/Nu);
        double J[N][P]{},scale[N][P]{},motion[N][P]{};
        for(int j=0;j<N;++j) {
            const int p=idx[i*N+j];
            const auto D=deriv+p*(F*P);
            const double slope=pos[p*2]*beta[F+1]+pos[p*2+1]*beta[F+2];
            // Derivative of the covariance includes both the desk
            // occluded by the carton and all visible object surfaces.
            double Z[F+1]{},diag[F+1];
            for(int f=0;f<=F;++f) {
                auto cov=Kf+(f*N+j)*N;
                for(int k=0;k<N;++k)
                    Z[f]+=(line.inv[j][k]-w*line.z[j]*line.z[k])*cov[k]*a[k][f];
                diag[f]=cov[j]*a[j][f]/line.diag[j];
            }
            for(int f=0;f<F;++f)for(int t=0;t<P;++t) {
                const double d=D[f*P+t];
                J[j][t]+=d*(beta[f]-beta[F]+slope);
                scale[j][t]+=d*(diag[f]-diag[F]);
                motion[j][t]+=d*(Z[f]-Z[F]);
            }
            for(int t=0;t<P;++t) {
                const double g=w*line.z[j]*J[j][t]+motion[j][t];
                grad[t]+=g;
                block.score[t]+=g;
            }
            for(int f=0;f<K;++f) {
                block.nuisance[f]+=w*a[j][f]*line.z[j];
                for(int t=0;t<P;++t)link[f][t]+=w*line.invA[j][f]*J[j][t];
            }
        }
        for(int f=0;f<K;++f)for(int g=0;g<K;++g)normal[f][g]+=w*line.gram[f][g];
        for(int j=0;j<N;++j) {
            double row[P]{};
            for(int k=0;k<N;++k)for(int t=0;t<P;++t)row[t]+=line.inv[j][k]*J[k][t];
            for(int t=0;t<P;++t)for(int k=0;k<=t;++k)
                info[t][k]+=w*J[j][t]*row[k]+2.*scale[j][t]*scale[j][k];
        }
    }
    // The last robust weights need not match the ones used in the
    // brightness solve. Keep the full residualized normal matrix.
    double step[K][P]{},adjust[K][P]{};
    for(int f=0;f<K;++f)for(int g=0;g<K;++g)for(int t=0;t<P;++t)
        step[f][t]+=H[f][g]*link[g][t];
    for(int f=0;f<K;++f)for(int g=0;g<K;++g)for(int t=0;t<P;++t)
        adjust[f][t]+=normal[f][g]*step[g][t];
    for(int t=0;t<P;++t)for(int k=0;k<=t;++k) {
        for(int f=0;f<K;++f)info[t][k]+=step[f][t]*(adjust[f][k]-link[f][k])-link[f][t]*step[f][k];
        info[k][t]=info[t][k];
    }
    double cluster[P][P]{};
    for(auto &b:blocks){
        for(int f=0;f<K;++f)for(int t=0;t<P;++t)b.score[t]-=step[f][t]*b.nuisance[f];
        for(int t=0;t<P;++t)for(int k=0;k<P;++k)cluster[t][k]+=b.score[t]*b.score[k];
    }
    for(double &err:errors)err=std::abs(err);
    auto it=errors.begin()+errors.size()/2;
    std::nth_element(errors.begin(),it,errors.end());
    const double noise=errors.size()%2?*it:(*it+*std::max_element(errors.begin(),it))*.5;
    out[0]=value*.5;
    out[1]=noise;
    out[2]=change;
    std::copy_n(beta,K,out+3);
    std::copy_n(grad,P,out+3+K);
    for(int j=0;j<P;++j) {
        std::copy_n(info[j],P,out+3+K+P+j*P);
        std::copy_n(cluster[j],P,out+3+K+P+P*P+j*P);
    }
    for(int j=0;j<3+K+P+2*P*P;++j)if(!std::isfinite(out[j]))return 4;
    return 0;
}
bool bounded(const double *a,std::size_t n,double limit) {
    if(!a)return false;
    for(std::size_t i=0;i<n;++i)if(!(std::abs(a[i])<limit))return false;
    return true;
}
}

extern "C" PG_EXPORT int pg_strip_normal(
    const double *faces,std::size_t nf,const double *grad,std::size_t ng,
    const double *pos,std::size_t np,const Index *idx,std::size_t ni,
    const Index *group,std::size_t n,const double *texture,std::size_t nt,
    const double *y,std::size_t ny,const double *mean,std::size_t k,
    const double *prior,std::size_t nprior,double *out,std::size_t no) {
    if(k<4||k>6||!np||np%2||np>65536||!n||n>MaxStrips||!out||!idx||!group||
       nf!=(k-3)*(np/2)||ng!=nf*P||ni!=n*N||nt!=n*N*N*(k-2)||ny!=ni||
       nprior!=k||no!=3+k+P+2*P*P)return 1;
    if(!bounded(faces,nf,1.001)||!bounded(grad,ng,1.e7)||!bounded(pos,np,100.)||
       !bounded(texture,nt,1.e6)||!bounded(y,ny,256.)||!bounded(mean,k,256.)||
       !bounded(prior,k,100.))return 1;
    for(std::size_t j=0;j<ni;++j)if(idx[j]<0||std::size_t(idx[j])>=np/2)return 1;
    for(std::size_t j=0;j<n;++j)if(group[j]<0||std::size_t(group[j])>=n)return 1;
    for(std::size_t j=0;j<k;++j)if(prior[j]<=0.)return 1;
    try {
        if(k==6)return evaluate<3>(int(n),faces,grad,pos,idx,group,texture,y,mean,prior,out);
        if(k==5)return evaluate<2>(int(n),faces,grad,pos,idx,group,texture,y,mean,prior,out);
        return evaluate<1>(int(n),faces,grad,pos,idx,group,texture,y,mean,prior,out);
    } catch(...) {return 5;}
}
