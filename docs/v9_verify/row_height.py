"""Diagnostic models for a table-relative, one-frame PG200 candidate.

TRAIN-only. All selection uses Q6 and the same pair of rectified images. No
absolute depth, dimensions, position or texture supplied by the renderer.
Integer comparison of clipped left/right differences on either every other
or every fourth sensor row. Rules are fixed before scoring.
"""
from support_hw import np,cv2,layout,fit,filtered,objects,bounds
from functools import lru_cache

@lru_cache(None)
def pairs():
    # 9 antipodal pairs. Linear disparity ramps cancel in each sum. Its
    # order is a hardware-friendly outer product across symmetric rows.
    x,y,t=layout()
    dx,dy=np.meshgrid(np.asarray([-20,0,20]),np.asarray([4,13,22]))
    u=x[:,None]+dx.ravel()
    v=y[:,None]+dy.ravel()
    return u,v,2*x[:,None]-u,2*y[:,None]-v


def median(a,m,axis=-1):
    p=np.where(m,a,32767)
    n=m.sum(axis=axis)
    v=np.take_along_axis(np.sort(p,axis=axis),np.expand_dims(n>>1,axis),axis=axis).squeeze(axis=axis)
    return v,n


def anchors(q,c):
    a,b,d,e=pairs()
    ok=lambda v,u:(q[v,u]>=128)&(q[v,u]<=6080)&((c[v,u]&18)==2)
    m=ok(b,a)&ok(e,d)
    z=((q[b,a].astype("i4")+q[e,d]+1)>>1)
    centers,n=median(z,m)
    good=n>=4
    return np.where(good,centers,0),z,m


def stable(q,c):
    centers,z,m=anchors(q,c)
    x,y,t=layout()
    # use the 48 medians in the same plane scorer as the first candidate
    u=np.zeros_like(q);u[y,x]=centers
    p=fit(u,np.full_like(c,2))
    est=(p["c"]+p["gx"]*x+p["gy"]*y+128)>>8
    err=abs(z-est[:,None])
    good=m&(abs(est-centers)[:,None]<max(16,p["gy"]>>5))
    s,r=median(err.ravel(),good.ravel())
    p["noise"]=int(min(128,s))
    return p

def process(q,c,p):
    z=q[1::2,1::2]
    y,x=np.ogrid[1:480:2,1:640:2]
    pred=(p['c']+p['gy']*y+p['gx']*x+128)>>8
    ctr=(p['c']+p['gy']*240+p['gx']*320+128)>>8
    good=(z>=254)&(z<=6080)&((c[1::2,1::2]&18)==2)&(pred>=16)
    e=z-pred
    return z,good,e,ctr


def field(q,c,p):
    z,m,e,ctr=process(q,c,p)
    span=max(32,min(160,p["noise"]*12))
    table=m&(abs(e)<span)
    center,n=median(e,table,axis=1)
    center=np.where(n>=64,center,0)[:,None]
    local,k=median(abs(e-center),table,axis=1)
    return z,m&(n[:,None]>=64),e-center,ctr,local[:,None]


def row_test(q,c):
    p=stable(q,c)
    z,m,e,ctr,local=field(q,c,p)
    threshold=np.maximum(max(5,p['gy']>>6,2*p["noise"]),local*3)
    fg=m&(e>threshold)&(e<(p['gy']+(ctr>>1)))
    if not p["accepted"]:fg[:]=False
    topology=filtered(fg,10)
    use=fg&topology
    data=objects(topology,z,48,measured=fg)
    return p,z,z-e,data,use


def warp(im,x,y,q):
    # Q6 linear interpolator. Bounds are checked in the caller.
    u=x-(q>>6)
    a=im[y,u].astype("i4")
    b=im[y,u-1].astype("i4")
    return a+(((b-a)*(q&63)+32)>>6)


def gains(left,right,z,desk,x,y):
    # Grey difference is truncated to reduce leverage of occluded rays.
    # Alternative first-derivative test cancels an additive camera offset.
    u=x*2+1
    v=y*2+1
    a=z[y,x].astype("i4")
    b=desk[y,x].astype("i4")
    grey=left[v,u].astype("i4")
    h=left[v,u+1].astype("i4")-left[v,u-1]
    def error(q):
        c=warp(right,u,v,q)
        g=warp(right,u+1,v,q)-warp(right,u-1,v,q)
        return np.minimum(abs(c-grey),32),np.minimum(abs(h-g),32)
    g0,h0=error(b)
    g1,h1=error(a)
    return g0-g1,h0-h1


def statistics(values):
    n=len(values)
    t=int(values.sum())
    ss=int(values@values)
    return [n,t,ss]


def passes(score,gain=1,k=3):
    # A vote requires a positive average grey benefit and a standardized
    # margin above zero. This is a diagnostic, not a confidence interval.
    n,t,ss=score
    return n>=16 and t>n*gain and t*t*(n-1)>k*k*(n*ss-t*t)


def compare(left,right,z,desk,use,data):
    candidates=[]
    if data["overflow"]:return candidates
    for j,row in enumerate(data["rows"]):
        if bounds(dict(rows=[row])) is None:continue
        x,y,X,Y,n,*_=row
        yy,xx=np.nonzero(use[y:Y+1,x:X+1])
        yy+=y
        xx+=x
        m=(xx*128+64>=np.maximum(z[yy,xx],desk[yy,xx])+128)&(xx<319)&(desk[yy,xx]>0)
        xx=xx[m]
        yy=yy[m]
        g,h=gains(left,right,z,desk,xx,yy)
        r=dict(rank=j)
        for tag,a in (("full",yy>=0),("half",yy%2==0),("quarter",(yy%2==0)&(xx%2==0))):
            r[tag]=dict(grey=statistics(g[a]),gradient=statistics(h[a]))
        candidates.append(r)
    return candidates


def decide(obs):
    out={"row":obs[0]["rank"] if obs else None}
    for tag in ("full","half","quarter"):
        for metric in ("grey","gradient","both"):
            def accepted(r):
                if metric=="both":return all(passes(v) for v in r[tag].values())
                return passes(r[tag][metric])
            out[tag+"_"+metric]=next((r["rank"] for r in obs if accepted(r)),None)
    return out


def inference(left,right,q,c):
    p,z,desk,data,use=row_test(q,c)
    stats=compare(left,right,z,desk,use,data)
    return dict(plane=p,ccl=data,stats=stats,pick=decide(stats))

