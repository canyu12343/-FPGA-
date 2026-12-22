"""Solve several static binocular observations as a collection of rigid poses.

Only lengths are shared. Each pose has its own rotation and translation.
The caller is responsible for confirming physical identity and a common
upright direction. No cross-shot matching based on measured sizes.
"""
from dataclasses import dataclass
import numpy as np
from .. import measure
from ..joint import lines, bundle
from ..optics import adjust, edgels, projective as geo
from ..panels import need


@dataclass(frozen=True)
class Snapshot:
    packet: adjust.Packet
    pose: geo.Pose
    order: np.ndarray

    @classmethod
    def observe(cls, chart, eyes, codes, good, candidate, *,
                search=edgels.extract, normal_std=.004, radius=5., samples=bundle.quantized_observations):
        points = np.array(candidate["corners"],float)
        pose = geo.Pose.read(points,chart.cam)
        edge = search(eyes,points,chart.cam,radius)
        inside = samples(chart.cam,points,codes,good)
        packet = adjust.Packet(edge,inside,chart,normal_std)
        order = np.array([1,2,0]) if pose.side[1]>=pose.side[2] else np.array([2,1,0])
        return cls(packet,pose,order)

    def residual(self, pose, mix):
        # e = projected edge residual, quantized interior and floor prior
        e,j,w,soft = self.packet.linearize(pose,mix)
        return e,j,w*w/np.sqrt(1.+(e/soft)**2)

    def lengths(self, pose):
        return pose.side[self.order]

    def extent_jac(self, pose):
        # Physical side change per increment of the 9D local pose. The
        # disparity-scale column moves all dimensions as well as the centre.
        unit = pose.displacement()
        matrix = np.zeros((3,9))
        matrix[:,2] = -unit*pose.side/pose.cam["baseline_mm"]
        matrix[:,6:]=np.eye(3)*unit
        return matrix[self.order]


def stats(view,pose):
    d = view.residual(pose,(1.,1.,1.))[0]
    split = view.packet.stroke.target.size//2
    return [float(np.median(abs(v))) for v in (d[:split],d[split:-4])]+[float(np.linalg.norm(d[-4:]))]


def solve(views, *, mix=(1.,1.,1.), loops=12):
    """IRLS. Gradually tie the estimates before enforcing metric equality."""
    need(1<=len(views)<=12,"view_count")
    poses = [v.pose for v in views]
    scale = np.array([p.displacement() for p in poses])
    n = len(views)
    common = np.median([v.lengths(p) for v,p in zip(views,poses)],axis=0)
    prior,history = np.array([6.,6.,.35,.10,.10,.10,8.,8.,8.]),np.zeros((n,9))
    target = np.array([1.,1.,.1,.01,.01,.01,1.,1.,1.])
    init = [stats(v,p) for v,p in zip(views,poses)]
    for k in range(loops):
        matrix = np.zeros((9*n+3,9*n+3))
        gradient = np.zeros(9*n+3)
        # Start with 2 native image pixels per view, then converge to the
        # same rigid object. The cooling schedule is independent of distance.
        tight = max(.008, 2.*.34**k)
        for i,(v,p) in enumerate(zip(views,poses)):
            sl = slice(i*9,i*9+9)
            e,j,w = v.residual(p,mix)
            matrix[sl,sl] = (j.T*w)@j+np.diag(prior**-2)
            gradient[sl] = (j.T*w)@e+history[i]/prior**2
            a = np.zeros((3,9*n+3))
            a[:,sl] = v.extent_jac(p)
            a[:,-3:] = -np.eye(3)
            weight = 1./(tight*scale[i])**2
            matrix += weight*(a.T@a)
            gradient += weight*a.T@(v.lengths(p)-common)
        dx = np.linalg.solve(matrix,-gradient)
        common += dx[-3:]
        step = dx[:-3].reshape(n,9)
        history += step
        poses = [p.step(s) for p,s in zip(poses,step)]
        if (n==1 or tight<=.008) and np.max(abs(step/target))<.0004:
            break
    out = []
    for i,(p,v) in enumerate(zip(poses,views)):
        size = common[np.argsort(v.order)]
        need(np.max(abs((size-p.side)/scale[i]))<.025, "view_consensus")
        rigid = geo.Pose(p.center,p.axes,size,p.cam)
        uv = lines.projection(rigid.points(),p.cam)
        expected = lines.projection(v.pose.points(),p.cam)
        delta = np.linalg.norm(uv-expected,axis=2)
        details = dict(before=init[i],after=stats(v,rigid),move=float(delta.max()),
                       ratio=(common/v.lengths(v.pose)).tolist(),tiles=v.packet.samples.counts)
        out.append((measure.geometry(size[[1,2,0]],rigid.points(),p.cam),details))
    return out
