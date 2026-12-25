"""Binocular outer lines constrained by measured support and an exterior.

The projection of an edge is searched along a SURFACE coordinate. There is
no search in disparity. Both cameras must support the same physical edge.
A printed interior line can be strong, but it lacks an outside transition.
"""
import cv2
import numpy as np
from .. import panels as p,field_edges
from ..field_lab import panel
from ..panels import need


def signal(data,cam,chart,rotation,lo,hi,axis,side):
    """Contrast in two registered views. Search over the edge, not the depth."""
    other=1-axis
    tangent=hi[other]-lo[other]
    origin=lo[axis] if side<0 else hi[axis]
    # Allow missing stereo in a margin of a largely untextured face.
    radius=int(np.clip(.42*tangent,20,64))
    at=origin+np.arange(-10.,radius+14.,.75)*side
    line=np.linspace(lo[other],hi[other],47)[2:-2]
    xy=np.empty((len(line),len(at),2),dtype="d")
    xy[:,:,axis]=at
    xy[:,:,other]=line[:,None]
    xyz=chart.center+chart.scale*xy@(chart.basis@rotation).T
    gradients=[]
    projections=[]
    for i,img in enumerate(data[:2]):
        uv=p.project(xyz,cam,i).astype("f")
        projections.append(uv)
        gray=cv2.remap(img,uv,None,cv2.INTER_LINEAR).astype("f")
        valid=(uv[:,:,0]>2.)&(uv[:,:,0]<637.)&(uv[:,:,1]>2.)&(uv[:,:,1]<477.)
        gradients.append((gray[:,4:]-gray[:,:-4])*valid[:,4:]*valid[:,:-4])
    g,h=gradients
    both=np.sign(g)*np.minimum(abs(g),abs(h))*(g*h>0.)
    contrast=np.maximum(*(np.mean(np.clip(both*s/22.,0.,1.),axis=0) for s in (-1.,1.)))
    coords=at[2:-2]
    delta=side*(coords-origin)
    # Predict disparity only for a residual test. No sensor sample is replaced.
    x,y=np.rint(projections[0]).astype(int).transpose(2,0,1)
    q,c=data[2:]
    keep=(x>=0)&(y>=0)&(x<640)&(y<480)
    x=np.clip(x,0,639)
    y=np.clip(y,0,479)
    disp=q[y,x]/64.
    valid=keep&((c[y,x]&210)==194)&(disp>0.)&(disp<96.)
    prediction=cam["fx"]*cam["baseline_mm"]/xyz[:,:,2]+cam["d_cx"]
    error=disp-prediction
    bound=np.clip(.03*prediction,.35,.7)
    same=(valid&(abs(error)<bound)).mean(0)
    apart=(valid&(abs(error)>2.*bound)).mean(0)
    # A visible transition to other depths soon after the line helps
    # distinguish the silhouette from the border of a printed label.
    far=np.convolve(apart,np.ones(8)/8.,mode="valid")
    beyond=np.r_[far[4:],np.zeros(7)]
    more=np.maximum.accumulate(same[::-1])[::-1]
    over=np.r_[more[9:],np.zeros(5)]
    prior=1.+(np.maximum(delta,0.)/radius)**2+(np.minimum(delta,0.)/4.)**2
    rank=contrast*(.36+.64*beyond)/(prior*(1.+3.*over))
    peaks=field_edges.peak_list(rank,delta,(delta<=radius)&(delta>=-6.)&(contrast>.2),2.,4)
    need(peaks,"no_silhouette")
    need(len(peaks)==1 or peaks[1][1]<.85*peaks[0][1],"competing_edges")
    return origin+side*peaks[0][0]


def expand(data,cam,patch,rotation,lo,hi):
    """Solve four offsets independently, then refine slopes in short windows."""
    order=((0,-1),(0,1),(1,-1),(1,1))
    l,r,t,b=[signal(data,cam,patch,rotation,lo,hi,i,d) for i,d in order]
    need(min(r-l,b-t)>18.,"narrow_envelope")
    low=np.array([l,t])
    high=np.array([r,b])
    return [panel.scan(data,cam,patch,rotation,low,high,i,d,4.) for i,d in order]


def covers(face,chart):
    """A local fallback cannot override an observed continuation of the same plane."""
    corners=np.asarray(face["corners"])
    n=np.asarray(face["normal"])
    if abs(n@chart.normal)<.96:return False
    axes=corners[[1,3]]-corners[0]
    wh=np.linalg.norm(axes,axis=1)
    world=chart.center+chart.scale*chart.xy@chart.basis.T
    rel=(world-corners[0])@(axes/wh[:,None]).T
    residual=abs((world-corners[0])@n)
    scale=chart.scale
    good=(residual<np.maximum(3.*scale,.018*chart.distance))
    outside=((rel< -3.*scale)|(rel>wh+3.*scale)).any(1)
    return bool(good.mean()>=.78 and np.mean(good&outside)<=.05)
