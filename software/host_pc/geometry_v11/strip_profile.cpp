// Profile out two sensor gains on the image plane and a level per face.
// Nine-pixel strips have correlated foreground radiance. Pose and blur are
// optimized jointly by the host. C++ provides a checked numerical kernel.
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstddef>
#include <vector>

namespace {
constexpr int pixels=9,params=7,levels=5;
constexpr double df=8.;
template<int Max>
bool inverse(double (&matrix)[Max][Max],int n,double &logdet) {
    double L[Max][Max]{},W[Max][Max]{};
    logdet=0.;
    for(int i=0;i<n;i++){
        for(int j=0;j<=i;j++){
            double d=matrix[i][j];
            for(int k=0;k<j;k++)d-=L[i][k]*L[j][k];
            if(i==j){
                if(!(d>0.)||!std::isfinite(d))return false;
                logdet+=std::log(d);
                L[i][j]=std::sqrt(d);
            }else L[i][j]=d/L[j][j];
        }
        W[i][i]=1./L[i][i];
        for(int j=0;j<i;j++){
            double d=0.;
            for(int k=j;k<i;k++)d+=L[i][k]*W[k][j];
            W[i][j]=-d*W[i][i];
        }
    }
    for(int i=0;i<n;i++)for(int j=0;j<=i;j++){
        double d=0.;
        for(int k=i;k<n;k++)d+=W[k][i]*W[k][j];
        matrix[j][i]=matrix[i][j]=d;
    }
    return true;
}

struct Strip {
    double V[pixels][pixels],X[pixels][levels],M[pixels][levels],y[pixels],diag[pixels];
    double G[levels][levels],b[levels],norm,w;
    const double *data[pixels],*K;
    int group;
    double energy(const double *beta,int n) const {
        double power=norm;
        for(int i=0;i<n;i++){
            double d=-2.*b[i];
            for(int j=0;j<n;j++)d+=G[i][j]*beta[j];
            power+=beta[i]*d;
        }
        return std::max(0.,power);
    }
};
struct Cluster {double raw[params],level[levels];};

int evaluate(const double *data,int count,const int32_t *ids,const double *cfg,
             const int n,const int groups,const double sigma,const int m,double *out) {
    const int l=n+2, stride=8*(n+1)+2;
    const double *mean=cfg,*prior=mean+l,*obs=prior+l*l,*cov=obs+m*pixels;
    std::vector<Strip> rows(m);
    double loss=0.;
    for(int r=0;r<m;r++){
        Strip &u=rows[r];
        u.group=ids[10*r];
        if(u.group<0||u.group>=groups)return 1;
        u.K=cov+pixels*pixels*r;
        u.w=1.;
        for(int i=0;i<pixels;i++){
            int ix=ids[10*r+i+1];
            if(ix<0||ix>=count)return 1;
            auto p=u.data[i]=data+ix*stride;
            double area=0.;
            for(int f=0;f<n;f++){
                if(p[f*8]<-1.e-5)return 2;
                u.X[i][f]=p[f*8]; area+=p[f*8];
            }
            if(area>1.00001)return 2;
            u.X[i][n]=area*p[stride-2];
            u.X[i][n+1]=area*p[stride-1];
            u.y[i]=obs[r*pixels+i]+p[8*n];
        }
        for(int i=0;i<pixels;i++)for(int j=0;j<=i;j++){
            double d=0.;
            for(int f=0;f<n;f++)d+=u.X[i][f]*u.X[j][f];
            u.V[i][j]=u.K[i*pixels+j]*d+(i==j?sigma*sigma:0.);
            if(i==j)u.diag[i]=u.V[i][j];
        }
        double det;
        if(!inverse(u.V,pixels,det))return 3;
        loss+=det;
        for(int i=0;i<pixels;i++)for(int j=0;j<pixels;j++){
            const double v=u.V[i][j];
            u.norm+=v*u.y[i]*u.y[j];
            for(int a=0;a<l;a++)u.M[i][a]+=v*u.X[j][a];
        }
        for(int i=0;i<pixels;i++)for(int a=0;a<l;a++){
            u.b[a]+=u.M[i][a]*u.y[i];
            for(int b=0;b<l;b++)u.G[a][b]+=u.M[i][a]*u.X[i][b];
        }
    }
    double beta[levels]{},H[levels][levels]{},diff=0.;
    std::copy(mean,mean+l,beta);
    for(int step=0;step<36;step++){
        double rhs[levels]{};
        for(int a=0;a<l;a++)for(int b=0;b<l;b++){
            H[a][b]=prior[a*l+b];
            rhs[a]+=H[a][b]*mean[b];
        }
        for(const Strip &u:rows)for(int a=0;a<l;a++){
            rhs[a]+=u.w*u.b[a];
            for(int b=0;b<l;b++)H[a][b]+=u.w*u.G[a][b];
        }
        double ldet;
        if(!inverse(H,l,ldet))return 4;
        diff=0.;
        for(int a=0;a<l;a++){
            double next=0.;
            for(int b=0;b<l;b++)next+=H[a][b]*rhs[b];
            diff=std::max(diff,std::abs(beta[a]-next));
            beta[a]=next;
        }
        for(auto &u:rows)u.w=(df+pixels)/(df+u.energy(beta,l));
        if(diff<.00002)break;
    }
    if(!(diff<.02))return 5;
    for(int a=0;a<l;a++)for(int b=0;b<l;b++)
        loss+=(beta[a]-mean[a])*prior[a*l+b]*(beta[b]-mean[b]);
    // Refresh G with the final weights: the last IRLS step changes them,
    // so the exact projected Hessian also includes this small difference.
    double G[levels][levels]{},slope[levels][params]{},tilt[levels][params]{};
    for(int a=0;a<l;a++)for(int b=0;b<l;b++)G[a][b]=prior[a*l+b];
    std::vector<Cluster> blocks(groups);
    double *grad=out+1,*H0=grad+params,*S=H0+params*params,*values=S+params*params;
    std::copy(beta,beta+l,values);
    values+=l;
    for(int r=0;r<m;r++){
        const Strip &u=rows[r];
        auto &block=blocks[u.group];
        double raw[pixels][params]{},z[pixels]{},err[pixels]{},power=0.;
        for(int i=0;i<pixels;i++){
            err[i]=-u.y[i];
            for(int a=0;a<l;a++)err[i]+=u.X[i][a]*beta[a];
            values[r*10+i]=err[i];
        }
        for(int i=0;i<pixels;i++){
            for(int j=0;j<pixels;j++)z[i]+=u.V[i][j]*err[j];
            power+=err[i]*z[i];
        }
        values[r*10+9]=power;
        loss+=(df+pixels)*std::log1p(power/df);
        double w=(df+pixels)/(df+power);
        for(int a=0;a<l;a++)for(int b=0;b<l;b++)G[a][b]+=w*u.G[a][b];
        for(int i=0;i<pixels;i++){
            const double *p=u.data[i];
            const double drift=p[stride-2]*beta[n]+p[stride-1]*beta[n+1];
            double dvar[params]{},dc[params]{},Z[3]{};
            for(int j=0;j<pixels;j++){
                double v=(u.V[i][j]-w*z[i]*z[j])*u.K[pixels*i+j];
                for(int f=0;f<n;f++)Z[f]+=v*u.X[j][f];
            }
            for(int f=0;f<n;f++){
                double a=u.K[i*pixels+i]*u.X[i][f]/u.diag[i];
                for(int j=0;j<params;j++){
                    const double d=p[f*8+1+j];
                    dc[j]+=Z[f]*d;
                    dvar[j]+=a*d;
                    raw[i][j]+=(beta[f]+drift)*d;
                }
            }
            for(int a=0;a<l;a++)block.level[a]+=w*u.X[i][a]*z[i];
            for(int j=0;j<params;j++){
                raw[i][j]-=p[n*8+1+j];
                double d=w*raw[i][j]*z[i]+dc[j];
                grad[j]+=d;
                block.raw[j]+=d;
                for(int a=0;a<l;a++)slope[a][j]+=w*u.M[i][a]*raw[i][j];
                for(int b=0;b<params;b++)H0[j*params+b]+=2.*dvar[j]*dvar[b];
            }
        }
        for(int i=0;i<pixels;i++){
            double y[params]{};
            for(int j=0;j<pixels;j++)for(int b=0;b<params;b++)y[b]+=u.V[i][j]*raw[j][b];
            for(int a=0;a<params;a++)for(int b=0;b<params;b++)
                H0[a*params+b]+=w*raw[i][a]*y[b];
        }
    }
    for(int a=0;a<l;a++)for(int b=0;b<l;b++)
        for(int j=0;j<params;j++)tilt[a][j]+=H[a][b]*slope[b][j];
    for(int i=0;i<params;i++)for(int j=0;j<params;j++){
        double correction=0.;
        for(int a=0;a<l;a++){
            correction-=tilt[a][i]*slope[a][j]+tilt[a][j]*slope[a][i];
            for(int b=0;b<l;b++)correction+=tilt[a][i]*G[a][b]*tilt[b][j];
        }
        H0[i*params+j]+=correction;
    }
    for(auto &block:blocks){
        for(int i=0;i<params;i++)for(int a=0;a<l;a++)
            block.raw[i]-=tilt[a][i]*block.level[a];
        for(int i=0;i<params;i++)for(int j=0;j<params;j++)
            S[i*params+j]+=block.raw[i]*block.raw[j];
    }
    out[0]=.5*loss;
    return 0;
}
}

extern "C" __declspec(dllexport)
int profile_v11(const double *x,size_t nx,const int32_t *index,size_t ni,const double *config,
                size_t nc,double *out,size_t no) {
    if(!x||!index||!config||!out||nc<5||nc>500000||nx>2000000||ni>40960)return 1;
    for(size_t k=0;k<nc;k++)if(!std::isfinite(config[k]))return 1;
    for(size_t k=0;k<nx;k++)if(!std::isfinite(x[k]))return 1;
    for(int k=0;k<4;k++)if(!(config[k]>=1.&&config[k]<=50000.&&
                                 std::floor(config[k])==config[k]))return 1;
    int n=int(config[0]),count=int(config[1]),m=int(config[2]),groups=int(config[3]);
    if(n>3||m>4096||groups>m||nx!=size_t(count*(8*(n+1)+2))||ni!=size_t(m*10)||
       nc!=size_t(5+(n+2)*(n+3)+90*m)||no!=size_t(106+n+2+10*m)||config[4]<=0.)return 1;
    std::fill(out,out+no,0.);
    try{return evaluate(x,count,index,config+5,n,groups,config[4],m,out);}
    catch(...){return 6;}
}
