"""Current-frame CCL proposal -> one measured planar sample.

This branch is for upright textured surfaces when no floor or full rectangle
is visible. It cannot certify a physical outline, dimensions or a cuboid.
No depth search. Both photometric measurements use the original disparity.
"""
from collections import deque
import math
import numpy as np
from ..panels import need
from ..field_lab import panel
from ..quality import cloud_profile as xyz
from . import surface_slot, cadence


def stereo(data,cam,patch):
    # Predict the disparity only to reject non-coplanar raw samples.
    left,right,q,c=data
    x,y=patch.samples[:,:2].astype(np.int32).T
    d=q[y,x]/64.
    mask=(x-d>4.)&(x<635)&(y>4)&(y<475)&((c[y,x]&0xd3)==0xc3)
    need(mask.sum()>=54,"weak_patch")
    x,y,d=x[mask],y[mask],d[mask]
    pred=cam["fx"]*cam["baseline_mm"]/patch.distance*patch.normal
    slopes=pred[:2]/[cam["fx"],cam["fy"]]
    inv=np.r_[slopes,pred[2]+cam["d_cx"]-slopes@[cam["cx"],cam["cy"]]]
    err=d-(inv[0]*x+inv[1]*y+inv[2])
    ok=abs(err)<np.clip(d*.0125,.12,.28)
    need(ok.sum()>=45 and ok.mean()>=.55,"unstable_patch")
    x,y,d=x[ok],y[ok],d[ok]
    lo,hi=np.percentile(np.column_stack([x,y]),[2,98],axis=0)
    wh=hi-lo
    need(wh.min()>=24. and lo[0]>8. and hi[0]<631. and lo[1]>8. and hi[1]<471. and
         np.percentile(x-d,2)>8.,"cropped_patch")
    ref=np.median(np.column_stack([x,y]),axis=0)
    # A reported point needs binocular appearance evidence within its own patch.
    u=x-d
    i=u.astype(np.int32)
    z=u-i
    b=right[y,i]*(1.-z)+right[y,i+1]*z
    a=left[y,x].astype(float)
    delta=a-b
    med=np.median(delta)
    good=abs(delta-med)<max(12.,3.*np.median(abs(delta-med)))
    need(good.mean()>=.65,"stereo_residual")
    a=a[good]-a[good].mean()
    b=b[good]-b[good].mean()
    need(min(a@a,b@b)>len(a)*16.,"low_texture")
    corr=float((a@b)/np.sqrt((a@a)*(b@b)))
    need(corr>.68,"different_eyes")
    return ref,lo,hi,inv,corr


def isolation(data,ref,lo,hi,inv):
    # A picture inside a wall continues at the same depth on both sides.
    # Look for background beyond both flanks and veto foreground occluders.
    # No inferred boundary is used as a measured dimension.
    q,c=data[2:]
    span=hi-lo
    half=int(min(270,max(span[0]*1.4,65.)))
    x=np.arange(max(4,int(ref[0])-half),min(636,int(ref[0])+half+1))
    y=np.unique(np.rint(np.linspace(lo[1]+.16*span[1],hi[1]-.16*span[1],19)).astype(int))
    part=np.ix_(y,x)
    d=q[part]/64.
    ok=((c[part]&18)==2)&(d>=2.)&(d<96.)
    pred=inv[0]*x+inv[1]*y[:,None]+inv[2]
    tol=np.clip(pred*.034,.44,1.25)
    core=(x>lo[0]+.10*span[0])&(x<hi[0]-.10*span[0])
    need(core.any(),"patch_empty")
    near=ok&(d>pred+tol*2.)
    conflict=np.sum(near[:,core],axis=1)
    need(float(np.mean(conflict>.12*core.sum()))<.26,"interrupted_patch")
    rows=[]
    for sign in (-1.,1.):
        bound=lo[0] if sign<0. else hi[0]
        flank=(x-bound)*sign
        samples=(flank>=5.)&(flank<=max(35.,.60*span[0]))
        need(samples.sum()>=12,"patch_margin")
        behind=np.count_nonzero((ok&(d+tol<pred))[:,samples],axis=1)
        ahead=np.count_nonzero(near[:,samples],axis=1)
        seats=int(np.sum((behind>=5)&(behind>=.20*samples.sum())&(ahead<behind)))
        need(seats>=.38*len(y),"unverified_flank")
        rows.append(seats)
    return [*rows,len(y)]


def choose(data,cam,wire,ref,lo,hi,inv):
    q,c=data[2:]
    need(len(wire)==xyz.SIZE,"xyz_length")
    cloud=np.frombuffer(wire,xyz.POINT)
    x0,y0=ref
    w,h=hi-lo
    radius=min(42.,max(14.,.4*min(w,h)))
    a=max(0,int(y0-radius)*640//24)
    b=min(len(cloud),int(y0+radius+1)*640//24+1)
    chunk=cloud[a:b]
    ids=np.flatnonzero((chunk["conf"]&0xd3)==0xc3)+a
    y,x=np.divmod((ids//8)*192+cloud["slot"][ids],640)
    dist=(x-x0)**2+(y-y0)**2
    disk=(dist<=radius**2)&(abs(x-x0)<w*.4)&(abs(y-y0)<h*.4)
    need(disk.sum()>=10,"few_patch_records")
    x,y,ids,dist=(v[disk] for v in (x,y,ids,dist))
    d=q[y,x]/64.
    e=d-(inv[0]*x+inv[1]*y+inv[2])
    good=(abs(e)<np.clip(.02*d,.17,.39))&(c[y,x]==cloud["conf"][ids])&(x-d>8.)
    need(good.mean()>=.70 and good.sum()>=9,"patch_mixed_layers")
    err=float(np.median(e[good]))
    dev=float(np.median(abs(e[good]-err)))
    need(abs(err)<.13 and dev<.14,"patch_drift")
    take=good&(abs(e)<=np.clip(.0125*d,.08,.24))&(abs(e-err)<.12)
    need(take.sum()>=3,"few_inliers")
    idx=np.flatnonzero(take)
    order=idx[np.argsort(dist[idx]/(radius**2)+.07*(e[idx]/.12)**2)]
    support=None
    for k in order[:6]:
        # Measured neighbours on both axes protect against selecting a single
        # speckle beyond the actually seen patch or in front of it.
        dx=x[good]-x[k]
        dy=y[good]-y[k]
        if sum(int((t>0).sum()>=2) for t in (dx,-dx,dy,-dy))==4:
            support=k
            break
    need(support is not None,"unbounded_sample")
    r=surface_slot.details(cloud,int(ids[support]),q,c,xyz.coefficients(cam))
    return dict(r,support=int(good.sum()),considered=int(len(e)),
                residual_px=float(e[support]),spread_px=dev)


def observe(data,cam,wire,seed):
    need(seed,"no_seed")
    p=panel.points(data,cam,seed)
    need(abs(p.normal[1])<.55 and p.normal[2]>.35 and p.error<.24,"not_upright")
    ref,lo,hi,inv,corr=stereo(data,cam,p)
    flank=isolation(data,ref,lo,hi,inv)
    record=choose(data,cam,wire,ref,lo,hi,inv)
    return dict(record=record,normal=p.normal.tolist(),edge_counts=flank,correlation=corr,
                component=dict(window=np.r_[np.floor(lo),np.ceil(hi)].astype(int).tolist()))


class Continuity:
    def __init__(self):
        self.recent=deque(maxlen=4)
        self.last=None

    def reset(self):
        self.recent.clear()
        self.last=None

    def update(self,candidate,frame,tick,identity,*,kind=30):
        identity=(identity,kind)
        if self.last is not None:
            f,t,key=self.last
            delta=(int(frame)-f)&0xffffffff
            ticks=(int(tick)-t)&0xffffffffffffffff
            if (key!=identity or delta not in (1,2) or not
                    cadence.interval(ticks,delta,kind,.024,.045)):
                self.reset()
        self.last=int(frame),int(tick),identity
        stamp=None
        answer=None
        if candidate:
            rec=candidate["record"]
            x,y=rec["uv"]
            z=rec["xyz_mm"][2]
            n=candidate["normal"]
            votes=1
            for old in self.recent:
                if not old:continue
                t,u,v,e,d=old
                if (0<((int(frame)-t)&0xffffffff)<=4 and
                    abs(z/e-1.)<.04 and math.dist((x,y),(u,v))<16. and math.dist(d,n)<.14):
                    votes+=1
            stamp=int(frame),x,y,z,n
            if votes>=3:answer=dict(candidate,votes=votes)
        self.recent.append(stamp)
        return answer
