"""Rigid contact alternatives. Inputs in mm in the left camera coordinate system.

Do not scale a cuboid from a plane-height residual. Compare three ways to
place the *unchanged* measured solid on the observed support.
"""
import numpy as np
from geometry_v11 import measure
from geometry_v11.panels import need
from geometry_v11.joint import lines
from geometry_v11.v20.floor_single.geometry import Contact

PLACEMENTS=('foot','center','pixels')


def visible(points,cam):
    ids=sorted({i for a,b,_ in lines.visible(points,cam) for i in (a,b)})
    need(len(ids)>=4,'invisible')
    return np.array(ids)


def linearize(xyz,cam):
    """Both cameras, n corner locations, image u/v, left-space XYZ."""
    jac=np.zeros((2,len(xyz),2,3))
    f=np.array([cam['fx'],cam['fy']])
    for i in (0,1):
        local=xyz-np.array([i*cam['baseline_mm'],0.,0.])
        z=local[:,2,None]
        need(np.all(z>0),'behind_camera')
        jac[i,:,:,:2]=np.eye(2)*f/z[:,:,None]
        jac[i,:,:,2]=-f*local[:,:2]/(z*z)
    return jac


def relocate(g,mode):
    n=g.n
    pts=g.points
    foot=pts[::2].mean(axis=0)
    gap=g.midpoint_height-g.bottom_depth
    if mode in ('foot','center'):
        direction=(foot if mode=='foot' else pts.mean(0))-g.middle
        need(direction@n<0,'grazing')
        return -gap*direction/(n@direction)
    need(mode=='pixels','unknown_policy')
    # Its normal component is fixed by the plane. Minimize the displacement
    # of both eyes' visible corners with two in-plane degrees of freedom.
    seed=np.eye(3)[np.argmin(np.abs(n))]
    ax=np.cross(n,seed)
    ax/=np.linalg.norm(ax)
    tangent=np.stack((ax,np.cross(n,ax)),axis=1)
    present=pts[visible(pts,g.cam)]
    target=lines.projection(present,g.cam)
    step=-gap*n
    for _ in range(5):
        q=present+step
        jac=linearize(q,g.cam).reshape(-1,3)@tangent
        delta=(target-lines.projection(q,g.cam)).ravel()
        ds,_,rank,_=np.linalg.lstsq(jac,delta,rcond=1.e-10)
        need(rank==2 and np.isfinite(ds).all(),'unresolved')
        step+=tangent@ds
        if ds@ds < 1.e-16:
            break
    return step


def place(cam,n,h,source,mode):
    g=Contact.build(cam,n,h,source)
    t=relocate(g,mode)
    a=g.points+t
    out=measure.geometry(source['dims'],a,cam)
    need(np.allclose(a[::2].mean(axis=0)@n,-h,rtol=0.,atol=1.e-6)
         and np.max(np.abs(a[::2]@n+h))<=2.*g.sigma,'support')
    need(np.array_equal(lines.facing(a,cam),lines.facing(g.points,cam)),'face_change')
    dq=cam['fx']*cam['baseline_mm']*(1./a[:,2]-1./g.points[:,2])
    need(np.max(np.abs(dq))<=.75,'range_step')
    shift=lines.projection(a,cam)-lines.projection(g.points,cam)
    need(np.linalg.norm(shift,axis=2).max()<=4.,'shape_step')
    need(out['volume_cm3']==source['volume_cm3'] and out['dims']==source['dims'],
         'changed_size')
    return out
