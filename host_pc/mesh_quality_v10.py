"""Optional, nested display masks. The centroid always uses the complete evidence.

A disparity surface of a plane is affine in image space. Checking differences
of its residual across adjacent rays avoids rejecting a slanted top as a depth
jump. Estimated geometry is used to veto, never to fill or alter any Q6 code.
"""
from sampled_mesh_v10 import visible,unpack,need,np
from silhouette_seed_v10 import project_jacobian,bounds

def layers(v,position,detail):
    raw=np.ones(len(v),bool)
    name=position["source"]
    if name not in ("observed","outline"):
        need(np.all(v["side"]==255),"unexpected_face")
        return dict(samples=raw,quarter=raw,adjacent=raw,core=raw,strict=raw)
    record=detail["options"][name]
    table=unpack(record["seed"]["table"])
    par=np.asarray(record["poses"][position["selected"]])
    a,b,A,D=bounds(project_jacobian(par,*table,0)[0])
    need([a,b,A,D]==position["position"]["box"],"shape_mismatch")
    x,y=v["u"].astype(int),v["v"].astype(int)
    need(((x>=a)&(y>=b)&(x<=A)&(y<=D)).all(),"point_outside")
    yy,xx=np.mgrid[b:D+1,a:A+1]
    valid,depth,side=visible(table,par,xx.ravel(),yy.ravel(),0)
    loc=(y-b)*(A-a+1)+x-a
    need(valid[loc].all() and np.array_equal(side[loc],v["side"]),"wrong_surface")
    fx,_,_,_,B,dc=table[-1]
    d=v["q"]/64.-dc
    err=d-fx*B/depth[loc]
    # 12 codes leave room for both Q6 rounding and residual alignment.
    quarter=abs(err)<=12./64.
    grid=np.full((D-b+3,A-a+3),-1,dtype=int)
    grid[y-b+1,x-a+1]=np.arange(len(v))
    border=np.zeros(grid.shape,bool)
    border[1:-1,1:-1]=valid.reshape(xx.shape)
    count=np.zeros(len(v),int)
    interior=raw.copy()
    for u,t in ((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,-1),(1,-1),(-1,1)):
        sel=(y-b+1+t,x-a+1+u)
        j=grid[sel]
        interior&=border[sel]
        count+=(j>=0)&quarter[j]&(v["side"]==v["side"][j])&(abs(err-err[j])<=.125)
    adjacent=quarter&(count>=3)
    core=adjacent&interior
    strict=core&(abs(err)<=.125)
    return dict(samples=raw,quarter=quarter,adjacent=adjacent,core=core,strict=strict)
