"""Propose an upright face by light or measured elevation, fit in two variables.

The desk fixes the vertical in a calibrated rig. Any vertical plane then
has disparity d-d_cx = (ray dot e1)*a + (ray dot e2)*b, with e1,e2
orthogonal to that vertical. No yaw, distance or size template is needed.
"""
import cv2
import numpy as np
from udp_contest_v9 import reliable
from . import facet_edges as edge,measure as m,panels as p,front_fit
from .panels import need,unit

SOURCES=("light","depth")
FITS=("ridge","lid")


def upright(uv,disp,table,cam,initial=None):
    n,b,T,cal=table
    need(len(disp)>=32,"insufficient_front")
    r=p.rays(uv,cam)
    A=r@T
    if initial is None:
        t=np.linalg.lstsq(A,disp,rcond=None)[0]
    else:t=initial
    for _ in range(7):
        residual=disp-A@t
        sigma=max(.06,1.4826*np.median(abs(residual)))
        weight=(1.+(residual/(2.5*sigma))**2)**-2
        t=np.linalg.solve((A.T*weight)@A,(A.T*weight)@disp)
    normal=unit(T@t)
    z=cam["fx"]*cam["baseline_mm"]/np.linalg.norm(t)
    hit=abs(disp-A@t)<=max(.25,3.*sigma)
    need(sigma<=.6 and np.mean(hit)>.58 and normal[2]>.18,"not_one_wall")
    # Compare with an unconstrained fit to reject slanted posters and roof islands.
    check=np.linalg.lstsq(r[hit],disp[hit],rcond=None)[0]
    need(abs(n@unit(check))<.25,"nonvertical")
    return normal,z,hit


def local(cor,wall,table,cam,sample,*,photo):
    n,b,_,_=table
    normal,offset,keep=wall
    u=unit(np.cross(normal,n))
    R=np.stack((u,n,normal),axis=1)
    O=normal*offset-n*b
    def lift(uv):
        a=p.rays(uv,cam)
        proj=a@normal
        need(proj.min()>.1,"grazing")
        return (a*(offset/proj)[:,None]-O)@R
    actual=lift(sample[keep])
    if photo:
        coords=lift(cor)
        left,right=coords[:,0].min(),coords[:,0].max()
        top=coords[:,1].max()
    else:
        left,right=np.percentile(actual[:,0],[3,97])
        top=np.percentile(actual[:,1],96)
    middle=.5*(left+right)
    O+=u*middle
    sc=O[2]/cam["fx"]
    need(sc>0 and min(right-left,top)>16*sc and O[2]>0,"small_face")
    need(np.ptp(actual[:,1])>.24*top and np.ptp(actual[:,0])>.26*(right-left)
         and np.percentile(actual[:,1],10)<.57*top and np.median(actual[:,1])>.12*top,"insufficient_extent")
    return O,R,sc,np.array([left-middle,right-middle,top])


def light(data,cam,table):
    q,c=data[2:]
    for corners in front_fit.proposals(data[0]):
        try:
            lo=np.floor(corners.min(0)).astype(int)
            hi=np.ceil(corners.max(0)).astype(int)
            need((lo>=0).all() and (hi+1<=q.shape[::-1]).all(),"truncated")
            size=tuple(hi[::-1]-lo[::-1]+1)
            border=min(5,int(min(size)*.13))
            mask=cv2.fillConvexPoly(np.zeros(size,"u1"),np.rint(corners-lo).astype("i"),1)
            core=cv2.erode(mask,np.ones((2*border+1,)*2,"u1"),borderValue=0)
            y,x=np.nonzero(core)
            y+=lo[1];x+=lo[0]
            hit=reliable(q[y,x],c[y,x])
            need(hit.mean()>.12,"insufficient_front")
            x,y=x[hit],y[hit]
            stride=max(1,len(x)//3500)
            uv=np.column_stack((x,y))[::stride]
            d=q[y[::stride],x[::stride]]/64.-cam["d_cx"]
            wall=upright(uv,d,table,cam)
            yield local(corners,wall,table,cam,uv,photo=True)
        except m.NUMERIC:continue


def depth(data,cam,table,noise):
    q,c=data[2:]
    n,b,T,cal=table
    step=2
    y,x=np.nonzero(reliable(q[::step,::step],c[::step,::step]))
    x*=step; y*=step
    fb=cam["fx"]*cam["baseline_mm"]
    ray=p.rays(np.column_stack((x,y)),cam)
    d=q[y,x]/64.-cam["d_cx"]
    bare=-fb*(ray@n)/b
    good=(d>bare+max(.12,3*noise))&(bare>0.)&(d>0.)
    # Two-dimensional voting in plane coordinates. Contributions are
    # independent measured depths. Dilation only names a connected component.
    x=x[good];y=y[good];d=d[good];A=ray[good]@T
    need(len(d)>=32,"too_little_relief")
    h,w=q.shape
    prior=1./(1.+18*((x/w-.5)**2+(y/h-.5)**2))
    band=min(.6,max(.15,2.*noise))
    angles=np.deg2rad(np.arange(-72.,73.,4.))
    axes=np.column_stack([np.sin(angles),np.cos(angles)])
    # Table tangents have no prescribed sign; use the direction toward +Z.
    if (T@axes[len(angles)//2])[2]<0:axes*=-1
    test=np.arange(0,len(x),max(1,len(x)//4800))
    hits=[]
    for direction in axes:
        a=A[test]@direction
        passband=a>.30
        if passband.sum()<24:continue
        k=np.rint(d[test[passband]]/a[passband]/band).astype(int)
        hist=np.bincount(k,prior[test[passband]])
        blurred=np.convolve(hist,[.5,1.,.5],mode="same")
        pk=1+np.argmax(blurred[1:])
        hits.append((blurred[pk],direction*pk*band))
    seeds=[]
    for _,beta in sorted(hits,key=lambda a:-a[0]):
        raw=abs(d-A@beta)<2.*band
        if raw.sum()<32 or any(np.sum(old&raw)>.55*np.sum(raw) for old in seeds):continue
        seeds.append(raw)
        if len(seeds)>=5:break
        grid=np.zeros_like(q[::step,::step],"u1")
        grid[y[raw]//step,x[raw]//step]=1
        num,idx=cv2.connectedComponents(cv2.dilate(grid,np.ones((5,5),"u1")))
        labels=idx[y//step,x//step]
        cnt=np.bincount(labels[raw],prior[raw],minlength=num)
        top=1+np.argmax(cnt[1:])
        choose=raw&(labels==top)
        try:
            uv=np.column_stack((x[choose],y[choose]))
            need(max(abs(np.median(uv,axis=0)/[w,h]-.5))<.34,"peripheral")
            wall=upright(uv,d[choose],table,cam,initial=beta)
            direction,off,_=wall
            close=abs(d-A@(T.T@direction*(fb/off)))<max(.32,band)
            accept=close&(labels==top)
            uv=np.column_stack((x[accept],y[accept]))
            wall=upright(uv,d[accept],table,cam)
            yield local(None,wall,table,cam,uv,photo=False)
        except m.NUMERIC:continue


def roof(data,cam,table,box):
    """Resolve the upper plane from actual accepted Q6 samples on the lid.

    A reflection creates two ridges on a folded edge. Reject disparity
    outliers by independent tiles. Reintersect the far edge on both eyes.
    """
    n,b,_,_=table
    pts=np.array(box["corners"])
    q,c=data[2:]
    f0=pts[0]
    old=pts[1]
    ex=pts[2]-f0; ez=pts[4]-f0
    width=np.linalg.norm(ex);depth=np.linalg.norm(ez)
    v=ez/depth
    uv=np.asarray(box["left"])[[1,3,7,5]]
    mask=cv2.fillConvexPoly(np.zeros(q.shape,"u1"),np.rint(uv).astype("i"),1)
    core=cv2.erode(mask,np.ones((5,5),"u1"),borderValue=0)
    y,x=np.nonzero(core)
    trusted=reliable(q[y,x],c[y,x])
    x,y=x[trusted],y[trusted]
    need(len(x)>=32,"sparse_lid")
    d=q[y,x]/64.-cam["d_cx"]
    fb=cam["fx"]*cam["baseline_mm"]
    rays=p.rays(np.column_stack((x,y)),cam)
    xyz=rays*(fb/d)[:,None]
    t=(xyz-old)@ex/(width*width)
    z=(xyz-old)@v/depth
    dy=(xyz-old)@n
    px=float(np.median(xyz[:,2])/cam["fx"])
    ok=(z>0.)&(z<1.25)&(t>=0.)&(t<=1.)&(abs(dy)<min(.16*box["dims"][2],8.*px))
    need(ok.sum()>=24,"inconsistent_lid")
    group=(y[ok]//11)*(1+q.shape[1]//11)+x[ok]//11
    order=np.argsort(group)
    end=np.flatnonzero(np.diff(group[order]))+1
    med=np.array([np.median(a) for a in np.split(dy[ok][order],end) if len(a)>=3])
    need(len(med)>=4 and np.ptp(t[ok])>.5,"localized_lid")
    offset=float(np.median(med))
    mad=float(np.median(abs(med-offset)))
    need(mad<3.*px,"dispersed_roof")
    top=old+n*offset
    slope=np.linalg.norm(p.project(top+ex*.5+px*v,cam)-p.project(top+ex*.5,cam))
    need(slope>.10,"unobservable_rear")
    step=.50*px/slope
    x=edge.scan(data,cam,top,top+ex,v,(max(6*step,.5*depth),1.6*depth),step)
    new,_,fraction=x[0]
    need(fraction>.45 and new>0.,"unverified_rear")
    h=box["dims"][2]+offset
    corners=pts+np.array([(i&1)*n*offset+bool(i&4)*v*(new-depth) for i in range(8)])
    fit=m.geometry([width,new,h],corners,cam,sensor=q.shape[::-1])
    return fit,dict(tiles=len(med),correction=offset,mad=mad,
                    rear_support=fraction,mm_per_image_pixel=float(px/slope))


def run(data,cam,source,mode,*,desk=None):
    need(source in SOURCES and mode in FITS,"upright_mode")
    table,noise=edge.table_fit(data,cam) if desk is None else desk
    iterator=light(data,cam,table) if source=="light" else depth(data,cam,table,noise)
    reasons=[]
    for base in iterator:
        try:
            box,info=edge.proposal(data,cam,base,"ridge")
            if mode=="lid":
                box,extra=roof(data,cam,table,box)
                info=dict(info,lid_fit=extra)
            proof=edge.assess(box,data,cam,table,noise)
            return dict(box=box,checks=info,method=source+"_"+mode,
                accuracy_verified=False,inherited_dimensions=False,**proof)
        except m.NUMERIC as exc:reasons.append(str(exc)[:72])
    raise ValueError(reasons[0] if reasons else "no_wall_candidate")
