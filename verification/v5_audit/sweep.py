"""Run with python -s -B verification/v5_audit/sweep.py [base|more|temporal|check|holdout].
Fast integer reference, matching v4 SGM. No changes to original probes."""
import os,sys,site,inspect,csv
from pathlib import Path
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS'):os.environ[k]='1'
import numpy as np
from numba import njit
sys.path.append(site.getusersitepackages())
import cv2
cv2.setNumThreads(1)
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'verification/sim_python'))
import honest_blind_benchmark as h, stereo_golden as g
OUT=ROOT/'.sim_out/v5_audit'
OUT.mkdir(exist_ok=True,parents=True)
# identical random texture per burst, only noise RNG changes
src=inspect.getsource(h.render_blind_pair)
assert src.count('seed + 77')==1
exec(src.replace('seed + 77','seed + 77 + noise_id'),globals())
noise_id=0

@njit
def cost(l,r,cl,cr,D,robust):
    H,W=l.shape
    c=np.full((H,W,D),63,np.uint8)
    for y in range(H):
        for x in range(W):
            v=np.int32(l[y,x])
            a=np.int32(l[y,x-1]) if x else 0
            b=np.int32(l[y,x+1]) if x+1<W else 0
            gl=(b-a)>>1
            for d in range(min(D,x+1)):
                j=x-d
                u=np.int32(r[y,j])
                e=np.int32(r[y,j-1]) if j else 0
                f=np.int32(r[y,j+1]) if j+1<W else 0
                gr=(f-e)>>1
                t=cl[y,x]^cr[y,j]
                pc=0
                while t:
                    pc+=1
                    t=t&(t-np.uint64(1))
                ad=abs(v-u)>>4
                if robust: ad=min(15,abs((2*v-a-b)-(2*u-e-f))>>4)
                c[y,x,d]=min(pc,32)+min(15,abs(gl-gr)>>2)+ad
    return c

@njit
def paths(l,c,n):
    H,W,D=c.shape
    s=np.zeros(c.shape,np.uint16)
    b=np.zeros((2,W,D),np.int16)
    for p in range(n):
        dx=(1,-1,0,1,-1,0,1,-1)[p]
        dy=(0,0,1,1,1,-1,-1,-1)[p]
        for t in range(H):
            y=t if dy>=0 else H-1-t
            for i in range(W):
                x=i if dx>=0 else W-1-i
                u=x-dx
                v=y-dy
                a=b[y%2,x]
                if u<0 or u>=W or v<0 or v>=H:
                    for d in range(D):
                        a[d]=c[y,x,d]
                        s[y,x,d]+=a[d]
                    continue
                prev=b[v%2,u]
                m=prev.min()
                p2=max(12,44-(abs(np.int32(l[y,x])-np.int32(l[v,u]))>>1))
                for d in range(D):
                    q=min(prev[d],m+p2)
                    if d: q=min(q,prev[d-1]+8)
                    if d+1<D: q=min(q,prev[d+1]+8)
                    a[d]=c[y,x,d]+q-m
                    s[y,x,d]+=a[d]
    return s

@njit
def refine(s,F):
    H,W,D=s.shape
    raw=np.full((H,W),65535,np.uint16)
    rd=np.zeros(W,np.int32)
    for y in range(H):
        for x in range(W):
            best=65535
            for d in range(min(D,W-x)):
                if s[y,x+d,d]<best:
                    best=np.int32(s[y,x+d,d])
                    rd[x]=d
        for x in range(W):
            v=s[y,x]
            d=np.argmin(v)
            if d==0 or x<d or abs(rd[x-d]-d)>1:continue
            m=np.int32(v[d])
            sec=65535
            for j in range(D):
                if abs(d-j)>=2:sec=min(sec,np.int32(v[j]))
            if sec-m<4:continue
            q=d<<F
            if d+1<D:
                a,b=np.int32(v[d-1]),np.int32(v[d+1])
                den=2*(max(a,b)-m)
                if den:q+=(1 if a>=b else -1)*(((abs(a-b)<<F)+den//2)//den)
            raw[y,x]=q
    return raw

@njit
def trim(raw):
    H,W=raw.shape
    out=np.full((H,W),65535,np.uint16)
    win=np.empty(25,np.int32)
    for y in range(H):
        for x in range(W):
            n=0
            for j in range(max(0,y-2),min(H,y+3)):
                for i in range(max(0,x-2),min(W,x+3)):
                    a=raw[j,i]
                    if a!=65535:
                        k=n
                        while k and win[k-1]>a:
                            win[k]=win[k-1]
                            k-=1
                        win[k]=a
                        n+=1
            m=n//2
            if n>=7:out[y,x]=(win[m-1]+2*win[m]+win[m+1]+2)//4
            elif n>=5:out[y,x]=win[m]
    return out

def predict(l,r,D=96,n=5,robust=False):
    c=cost(l,r,g.census7_crossmean_fixed(l),g.census7_crossmean_fixed(r),D,robust)
    return paths(l,c,n)
def check():
    for D in [32,64,96,128]:
        rng=np.random.default_rng(172+D)
        l,r=rng.integers(0,256,(2,17,145),dtype=np.uint8)
        r[:,:-7]=l[:,7:]
        s=predict(l,r,D)
        t=g.sgm_5path_omni_7bit_fixed(l,g.ad_census7_omni_cost6(l,r,D))
        assert np.array_equal(s,t),np.count_nonzero(s!=t)
        raw,med,_=g.subpixel_equiangular_lrc_trim_fixed(t,uniq_margin=4)
        assert np.array_equal(raw,refine(s,4)) and np.array_equal(med,trim(raw))
        print('bit-exact S5/raw/med D',D,'elements',s.size,'PASS')
def render(z,w,seed=2026,yaw=28,light='normal',idx=0,box=(180.,120.,80.)):
    global noise_id
    noise_id=idx
    fx=586*w/640
    H={640:480,960:540,1280:720}[w]
    return render_blind_pair(z,box,yaw,light,fx,30,w,H,seed)
def measure(med,l,fx):
    H,W=med.shape
    pts,_=h.disparity_q4_to_pointcloud(med,l,fx,fx,W/2,H/2,30,z_min_mm=250,z_max_mm=3500)
    p,t,g=h.estimate_blind_metrology_params(pts,fx,30)
    n,d,_=h.ransac_fit_plane(pts,iters=300,dist_thresh_mm=p,seed=2026)
    m=h.measure_object_pca_and_volume(pts,n,d,height_min_mm=t,grid_step_mm=g)
    if m is None:return np.full(4,np.nan)
    return np.array([m[k] for k in ['L_mm','W_mm','H_mm']]+[m['volume_cm3']*1000])
def score(tag,z,l,gt,q,F,box=(180.,120.,80.)):
    ok=(q>0)&(q<65535)
    val=q.astype(np.float32)/(1<<F)
    diff=np.abs(val[ok]-gt[ok])
    pred=measure(np.where(ok,val*16,65535),l,586*l.shape[1]/640)
    err=np.abs(pred/np.r_[box,np.prod(box)]-1)*100
    row=[tag,z,*np.round([diff.mean(),100*ok.mean(),100*(diff>1).mean(),*err],5),int(np.all(err<{500:1,1000:1.5,2000:2,3000:3}[z]))]
    print(*row,sep=',',flush=True)
    return row
def main(mode):
    if mode=='check':return check()
    print('tag,z,mae,coverage,bad1,L,W,H,V,pass',flush=True)
    for w in [640,960,1280]:
        D=64 if w==640 else 96
        for z in [500,1000,2000,3000]:
            l,r,gt,*_=render(z,w)
            if mode=='base':
                s=predict(l,r,D)
                for F in [4,6]:
                    q=trim(refine(s,F))
                    np.save(OUT/f'm{w}_{z}_{F}.npy',q)
                    score(f'w{w}d{D}q{F}',z,l,gt,q,F)
                del s
            elif mode=='more' and w==1280:
                for name,d,n,b in [('D128',128,5,False),('eight',96,8,False),('robust',96,5,True)]:
                    q=trim(refine(predict(l,r,d,n,b),6))
                    score(name,z,l,gt,q,6)
if __name__=='__main__':main(sys.argv[1])

