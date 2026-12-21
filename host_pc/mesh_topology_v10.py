"""An observed grid only. No extrapolation, snapping or vertex interpolation.

Candidates are halves of elementary 2 by 2 pixel cells. All three depths
come directly from the raw evidence. Compare both diagonals with the visible
panel normal without ever replacing its measured XYZ or its geometric normal.
"""
from silhouette_seed_v10 import need,np,unpack,rot

def normals(model):
    n,_,basis,_=unpack(model["table"])
    axes=np.column_stack((basis@rot(model["pose"][2]),n))
    result=np.stack((-axes.T,axes.T),axis=1).reshape(6,3)
    need(np.allclose(axes.T@axes,np.eye(3),atol=1.e-6),"bad_normals")
    return result

def area(v,idx):
    p=v["xyz"][idx].astype(float)
    a=np.cross(p[:,1]-p[:,0],p[:,2]-p[:,0])
    return a,np.linalg.norm(a,axis=1)

def checks(v,ids,shape):
    if not len(ids):return
    need(ids.ndim==2 and ids.shape[1]==3 and ids.min()>=0 and ids.max()<len(v),"range")
    x,y=v["u"][ids].astype(int),v["v"][ids].astype(int)
    valid=(np.ptp(x,axis=1)==1)&(np.ptp(y,axis=1)==1)&(np.ptp(v["side"][ids],axis=1)==0)
    need(valid.all() and x.max()<shape[1] and y.max()<shape[0],"nonadjacent_face")
    twice=(x[:,1]-x[:,0])*(y[:,2]-y[:,0])-(x[:,2]-x[:,0])*(y[:,1]-y[:,0])
    need((twice==-1).all(),"flipped_or_degenerate_face")
    a,k=area(v,ids)
    need((k>0).all() and (np.einsum("ij,ij->i",a,v["xyz"][ids[:,0]])<0).all(),"invalid_winding")

def layout(v,shape,model):
    if len(v)<3 or model is None:return None
    h,w=shape
    fx,fy,_,_,B,_=unpack(model["table"])[-1]
    need((v["side"]<6).all() and np.all(v["u"]<w) and np.all(v["v"]<h),"bad_facet")
    # Cells are limited to the bounding rectangle of the retained samples.
    u=v["u"].astype(int)-int(v["u"].min())
    t=v["v"].astype(int)-int(v["v"].min())
    grid=np.full((1+max(t),1+max(u)),-1,dtype="i")
    grid[t,u]=np.arange(len(t))
    need(np.sum(grid>=0)==len(t),"duplicate_rays")
    c=np.stack((grid[:-1,:-1],grid[:-1,1:],grid[1:,:-1],grid[1:,1:]),axis=-1)
    c=c[np.sum(c>=0,axis=2)>=3]
    if not len(c):return None
    triangles=c[:,[[0,2,3],[0,3,1],[0,2,1],[1,2,3]]]
    flat=triangles.reshape(-1,3)
    ok=np.all(flat>=0,axis=1)&(np.ptp(v["side"][flat],axis=1)==0)
    a,size=area(v,flat)
    outward=normals(model)[v["side"][flat[:,0]]]
    dot=np.einsum("ij,ij->i",a,outward)/np.maximum(1.e-9,size)
    z=v["xyz"][flat,2].astype(float)
    mean=z.mean(1)
    # Allow a steep but unbroken facet plus one code of axial round-off.
    reach=6.*mean/min(fx,fy)+mean**2/(64.*fx*B)
    ok&=(np.ptp(z,axis=1)<=reach)&(size>1.e-6)
    k=dot.reshape(-1,2,2)
    return dict(ids=triangles.reshape(-1,2,2,3),possible=ok.reshape(k.shape),agreement=k)

def choose(trial,min_cos=.5,complete=False):
    if trial is None:return np.empty((0,3),dtype="<i4")
    ok=trial["possible"]&(trial["agreement"]>=min_cos)
    if complete:ok=ok&ok.all(axis=2,keepdims=True)
    # Prefer more supported halves, then alignment. Never use both diagonals.
    score=np.sum(ok*(3.+trial["agreement"]),axis=2)
    j=np.argmax(score,axis=1)
    i=np.arange(len(j))
    return np.array(trial["ids"][i,j][ok[i,j]],dtype="<i4")

def build(v,shape,model,min_cos=.5):
    candidate=choose(layout(v,shape,model),min_cos)
    checks(v,candidate,shape)
    return candidate

