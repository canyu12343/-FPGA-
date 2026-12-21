"""A binocular flat-print challenge, independent of the box dimensions.

Align the measured table. In that coordinate system the two flanks of a
bright, elevated target have opposite signed photometric innovations.
No intensity estimate becomes an XYZ. Both flanks, the table ring and
trusted Q6 samples have to be present even when the optical fit is strong.
"""
from silhouette_seed_v10 import np,cv2,reliable,need,geometry,project_jacobian,unpack,bounds
from parallax_field_v9 import grid
from area_center_v9 import weights,visible
from scipy.ndimage import map_coordinates,spline_filter

def mad(x):
    return float(1.4826*np.median(abs(x-np.median(x))))


def desk_warp(images,g,dy,dc):
    y,x=g["y"],g["x"]
    ur=x-g["flat"]-dc
    x0=int(np.floor(min(x.min(),ur.min())))-6
    y0=int(y.min())-6
    x1=int(np.ceil(max(x.max(),ur.max())))+7
    y1=int(y.max())+7
    h,w=images[0].shape
    need(0<=x0<x1<=w and 0<=y0<y1<=h and abs(dy)<.5,"clipped_support")
    l,r=[cv2.GaussianBlur(im[y0:y1,x0:x1].astype(float),(5,5),.70) for im in images]
    left=l[y-y0,x-x0]
    # Floating coefficients avoid the 1/32-pixel phase rounding of remap.
    right=map_coordinates(spline_filter(r,order=3),(y+dy-y0,ur-x0),order=3,prefilter=False)
    return left,right


def test_motion(left,right,g,sign):
    core=g["inside"]>0.
    edge=(g["inside"]<=2.4)&(g["outside"]<=1.6)
    ring=g["outside"]>=4.
    ring[:2,:]=ring[-2:,:]=False
    ring[:,:2]=ring[:,-2:]=False
    need(np.count_nonzero(ring)>80,"no_desk_control")
    mean=(right+left)*.5
    diff=right-left
    xx=cv2.Sobel(mean,-1,1,0,ksize=3,scale=.125)
    yy=cv2.Sobel(mean,-1,0,1,ksize=3,scale=.125)
    band=core|edge
    # Low circular frequency of a desk texture must not gain spurious
    # confidence just because there are many pixels in one correlation cell.
    active=band|ring
    v,u=np.nonzero(active)
    blocks=np.unique((v//5)*(mean.shape[1]+1)+u//5,return_inverse=True)[1]
    score=xx[active]
    fore=band[active].astype(float)
    direction=(score*sign>0.)
    terms=np.column_stack((np.ones(len(v)),(mean[active]-np.mean(mean[active]))/40.,fore,
                           yy[active],score*(1.-fore),score*fore*direction,score*fore*~direction))
    prior=np.diag([.01,1.,.5,100.,.1,.01,.01])
    w=np.ones(len(v))
    for i in range(5):
        A=terms.T*w
        C=np.linalg.inv(A@terms+prior)
        coef=C@(A@diff[active])
        err=diff[active]-terms@coef
        sigma=max(.8,mad(err))
        w=1./np.sqrt(1.+(err/(2.*sigma))**2)
    S=np.zeros((blocks.max()+1,len(coef)))
    np.add.at(S,blocks,terms*(w*err)[:,None])
    influence=S@C
    # Robust spatial covariance plus a floor for a shift shared by a tile.
    cov=influence.T@influence
    shifts=[]
    for a,b in ((1.,0.),(0.,1.),(.5,.5)):
        p=np.array([0.,0.,0.,0.,-1.,a,b])
        se=max(.006,float(np.sqrt(max(0.,p@cov@p, sigma*sigma*(p@C@p)))))
        shifts.append([float(coef@p),se])
    return dict(flank=shifts,correction=float(coef[4]),vertical=float(coef[3]),residual=sigma,
                contrast=float(sign*(np.median(mean[core])-np.median(mean[ring]))),
                bright=float(coef[2]),ring=int(ring.sum()),edges=int(edge.sum()))


def raw_test(q,c,g,table,pose,sigma):
    fx,fy,cx,cy,B,dc=table[-1]
    y,x=g["y"],g["x"]
    good=reliable(q[y,x],c[y,x])
    d=q[y,x]/64.-dc
    rise=d-g["flat"]
    active=good&(d>fx*B/4500.)&(d<fx*B/135.)
    ring=(g["outside"]>4.)&active
    need(np.count_nonzero(ring)>=48,"no_q6_table")
    floor=float(np.median(rise[ring]))
    noise=max(1./64.,mad(rise[ring]),sigma*.5)
    core=(g["inside"]>=2.)&active
    need(np.count_nonzero(core)>=24,"sparse_q6")
    raw=rise[core]-floor
    high=float(np.median(raw))
    # One vote per region rather than a ratio of correlated pixel counts.
    tile=(y[core]//6)*(q.shape[1]+1)+x[core]//6
    _,idx=np.unique(tile,return_inverse=True)
    counts=np.bincount(idx)
    local=np.bincount(idx,np.clip(raw,-noise,noise*4))/counts
    scores=local[counts>=4]
    need(len(scores)>=3,"not_distributed")
    return dict(raw=high,center=float(np.median(scores)),sigma=noise,control=floor,
                tiles=int(len(scores)),occupied=int(np.sum(scores>0.)),
                raised=int((raw>noise).sum()),positive=float(np.mean(raw>0.)),
                coverage=float(core.sum()/np.sum(g["inside"]>=2.)),samples=len(raw))


def point(q,c,table,pose,g,sigma):
    fx,fy,cx,cy,B,dc=table[-1]
    box=bounds(project_jacobian(pose,*table,0)[0])
    a,b,A,D=box
    y,x=g["y"][g["on"]],g["x"][g["on"]]
    _,z,face=visible(table,pose,x,y,0)
    d=q[y,x]/64.-dc
    foreground=fx*B/z
    ground=g["flat"][g["on"]]
    scale=np.maximum(np.clip(2.*sigma,2./64.,.25),.004*foreground)
    keep=(reliable(q[y,x],c[y,x])&(d>fx*B/4500.)&(d<fx*B/135.)&
          (abs(d-foreground)<2.*scale))
    ids=np.flatnonzero(keep)
    need(len(ids)>=24,"no_spatial_support")
    xr=x[ids]-d[ids]-dc
    ok,right_z,other=visible(table,pose,xr,y[ids],1)
    same=(ok&(xr>0.)&(xr<q.shape[1])&(other==face[ids])&
          (abs(d[ids]-fx*B/np.maximum(135.,right_z))<2.*scale[ids]))
    k=ids[same]
    need(len(k)>=24 and len(k)>=.08*len(x),"few_common_samples")
    bins=face*36+(y-b)*6//(D-b+1)*6+(x-a)*6//(A-a+1)
    total=np.bincount(bins,minlength=216)
    residual=(d[k]-foreground[k])/scale[k]
    pop=np.column_stack((x,y,z))
    remaining=np.ones(len(x),bool)
    remaining[k]=False
    _,w,mass=weights(residual,bins[k],total,np.vstack((pop[k],pop[remaining])))
    zz=fx*B/d[k]
    xyz=np.column_stack(((x[k]-cx)*zz/fx,(y[k]-cy)*zz/fy,zz))
    X,Y,Z=w@xyz
    u,v=fx*X/Z+cx,fy*Y/Z+cy
    need(a<=u<=A and b<=v<=D and min(w)>0 and abs(sum(w)-1.)<1e-6,"invalid_centroid")
    return dict(box=box.tolist(),xyz_mm=[float(X),float(Y),float(Z)],u=float(u),v=float(v),
                effective=float(1./(w@w)),peak=float(w.max()),mass=mass,matched=len(k),
                delta=float(np.median(d[k]-foreground[k])),
                high=int((d[k]>ground[k]+sigma).sum()),area=len(x))


def diagnostics(images,q,c,record,pose):
    table=unpack(record["table"])
    p=np.asarray(pose,float)
    g=grid(p,table,q.shape,0.)
    dy=record["desk"]["shift_y_px"]
    left,right=desk_warp(images,g,dy,table[-1][-1])
    photo=test_motion(left,right,g,record["polarity"])
    test=raw_test(q,c,g,table,p,record["sigma"])
    xyz=point(q,c,table,p,g,record["sigma"])
    return dict(photo=photo,depth=test,position=xyz)
