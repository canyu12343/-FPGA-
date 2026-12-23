"""Metric identities, analytic corners, signed bends and one-plane controls.

Known geometry only enters these unit tests. The trial entry point has its
own acquisition from raw hardware pixels and never imports this module.
"""
from types import SimpleNamespace
from dev_pixels import np,cv2,require
from geometry_v11 import field_corner,panels
from geometry_v11.joint import lines
import contact_triangle as ct
import handling_rig as rig


def raster(c,state,flat=False):
    # Render a simple two-arm binary contact independently via the visible
    # affine coordinates. Flat continuation is a competing explanation.
    left,middle,right,b,t,angle,p=state
    z=ct.hf.vertices(c,state)
    s=z@c.t
    edges=c.F*(z@c.u)/s
    cols=ct.columns(state[:3],42)
    rows=-c.F*(z@c.n)/s
    ids=[2,4] if flat else [2,0,4]
    y=np.interp(cols,edges[ids],rows[ids])
    grid=np.arange(y.min()-7.,y.max()+7.,.25)
    readings=grid[:,None,None]-y[None,:,None]-np.array([0.,.31])
    sig=np.exp(-.5*(readings/.99)**2)*np.where(cols<middle,-.72,.28)[None,:,None]
    band=ct.OpticalBand(cols,sig.astype("f"),float(grid[0]),.25)
    d=np.interp(state[:3],edges[[2,0,4]],c.B*c.F/s[[2,0,4]])
    if flat:
        # A shallow spurious fold centred on a long straight segment.
        y0=np.interp(cols,edges[[2,0,4]],rows[[2,0,4]])
        straight_grid=np.arange(y0.min()-10.,y0.max()+7.,.25)
        datum=np.mean(y0)
        plane=straight_grid[:,None,None]-datum-np.array([0.,.31])
        profile=np.broadcast_to(np.exp(-.5*(plane/.99)**2),(len(straight_grid),len(cols),2))
        band=ct.OpticalBand(cols,profile.astype("f"),float(straight_grid[0]),.25)
    return ct.bend(c,state[:3],d,angle+.012,b+.2,band)


def measurements(c,state,q_shift=0.):
    # Invert a linear equation per wall using the plane basis, not the
    # angular formula under test. Nothing here supplies data to a trial.
    z=ct.hf.vertices(c,state)
    valid=np.zeros((480,640),"u1")
    q=np.zeros_like(valid,"u2")
    uv=lines.projection(z,c.cam)[0]
    for edge,axis in ((2,4),(4,2)):
        mask=np.zeros_like(valid)
        cv2.fillConvexPoly(mask,np.rint(uv[[0,1,edge+1,edge]]).astype("i"),1)
        y,x=np.nonzero(mask)
        raw=panels.rays(np.c_[x,y],c.cam)
        normal=z[axis]-z[0]
        code=c.F*c.B*(raw@normal)/(z[0]@normal)+c.cam["d_cx"]+q_shift
        q[y,x]=np.rint(code*64.).astype("u2")
        valid[y,x]=1
    return SimpleNamespace(observed=(q,valid.astype(bool)))


def run():
    errors=[]
    for i in range(4):
        scene=rig.world(i)
        c=field_corner.Chart((scene["up"],scene["high"]),rig.CAM)
        b=c.F*c.h/rig.RANGE[i]
        p=c.B*b/c.h
        state=np.array([-63.,-1.,78.,b,.29*b,.71,p])
        theta,bottom,offset,diag=raster(c,state)
        raw=dict(diag,peak=p+.03)
        estimated=ct.patch_depth(c,measurements(c,state),state,raw)
        err=np.array([abs(bottom-b),abs(theta-state[5]),abs(offset-.31),abs(estimated-p)])
        require(np.all(err<[.073,.004,.051,.004]) and min(diag["flat_gain"])>.5,"bias")
        mismatch=dict(diag,peak=p+.03)
        ct.patch_depth(c,measurements(c,state,.70),state,mismatch)
        require(abs(mismatch["contact_error"])>.55,"range independent of Q6")
        errors.append(err)
    state[:3]=[-14.,0.,13.]
    straight=raster(c,state,True)[3]
    require(max(straight["flat_gain"])<0.,"single slope")
    print("PASS four intervals max errors",np.max(errors,axis=0),"flat",straight["flat_gain"])


if __name__=="__main__":
    run()
