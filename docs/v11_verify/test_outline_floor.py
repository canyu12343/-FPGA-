"""Analytic projection, shadow-on-floor and wrong-depth checks without files."""
from types import SimpleNamespace
from dev_pixels import require, np
from geometry_v11 import field_corner, panels, measure
from geometry_v11.joint import outline_floor as f
from scipy.spatial.transform import Rotation


def fixture(degrees, turn):
    n = Rotation.from_euler("xz", [degrees, 3.],degrees=True).apply([0.,-1.,0.])
    cam = dict(fx=604.,fy=615.,baseline_mm=31.6,d_cx=-.29,cx=315.7,cy=247.4)
    chart=field_corner.Chart((n,610.),cam)
    p=np.array([.04,.12,np.deg2rad(turn),np.log(.94),np.log(.40),np.log(.62)])
    solver=f.Fit.__new__(f.Fit)
    solver.cam=cam
    solver.chart=chart
    solver.s=240.
    solver.x=15.
    solver.z=1150.
    solver.offset=np.array([cam["cx"],cam["cy"]])
    solver.shift=np.array([cam["d_cx"],0.])
    solver.dim=np.array([cam["fx"],cam["fy"]])
    solver.fb=chart.F*chart.B
    verts,axes,sizes=solver.shape(p)
    solid=measure.geometry(sizes,verts,cam)
    eyes=solver.silhouette(verts)
    require(max(abs(eyes-np.array([solid["left"],solid["right"]])).ravel())<1.e-9,"binocular rays")
    # Independently compute full slab intersections in local [0,1]^3.
    k=np.linalg.inv(verts[[1,2,4]]-verts[0])
    pivot=verts[0]@k
    gx,gy=np.meshgrid(np.arange(0.,640.,3.),np.arange(0.,480.,3.))
    xy=np.column_stack((gx.ravel(),gy.ravel()))
    rays=panels.rays(xy,cam)
    a=pivot/(rays@k)
    b=(pivot+1.)/(rays@k)
    first=np.minimum(a,b).max(1)
    last=np.maximum(a,b).min(1)
    hit=(first>0.)&(first<last)
    require(hit.sum()>100,"view coverage")
    solver.rays=rays[hit]
    solver.q=solver.fb/first[hit]
    require(max(abs(solver.residual(verts,axes)))<1.e-9,"front face")
    solver.q+=1.5
    require(np.allclose(solver.residual(verts,axes),-1.5),"range shift")
    need=np.allclose(verts[::2]@n,-chart.h) and np.allclose(verts[1::2]@n,-chart.h+sizes[2])
    require(need,"contact or height")
    return chart


def floor(chart):
    y,x=np.mgrid[200:420,250:380]
    xy=np.column_stack((x.ravel(),y.ravel()))
    v=-panels.rays(xy,chart.cam)@chart.n
    d=chart.F*chart.B*v/chart.h + chart.cam["d_cx"]
    valid=np.zeros((480,640),bool)
    valid[y,x]=True
    q=np.zeros((480,640),"u2")
    q[y,x]=np.rint(d.reshape(x.shape)*64).astype("u2")
    left=SimpleNamespace(mask=valid)
    require(f.observed(left,(q,valid),chart,.04) is None,"ink on floor")
    q[y,x]+=96
    require(f.observed(left,(q,valid),chart,.04) is not None,"measurable elevation")
    require(f.observed(left,(q,np.zeros_like(valid)),chart,.04) is None,"missing range")


if __name__=="__main__":
    for pitch in (16.,22.,30.,36.):
        for yaw in (2.,12.,26.,44.,61.,77.,88.):
            floor(fixture(pitch,yaw))
    print("PASS 28 tilted projection pairs, full ray slab check, ground-only, offset and missing samples")
