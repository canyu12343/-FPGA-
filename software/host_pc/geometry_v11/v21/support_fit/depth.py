"""Independent interior supports from current FPGA Q6, one residual per cell."""
from dataclasses import dataclass
import numpy as np
import cv2
from .kinematic import lines, require, panels


@dataclass(frozen=True)
class Depth:
    ray: np.ndarray
    axis: np.ndarray
    side: np.ndarray
    code: np.ndarray
    sigma: np.ndarray
    mass: np.ndarray
    validation: np.ndarray

    @classmethod
    def observe(cls, rig, q, valid):
        require(q.shape == valid.shape and q.ndim == 2 and q.dtype == np.uint16 and
                valid.dtype == bool, 'unbound_q6')
        p, cam = rig.start, rig.cam
        xyz = p.xyz
        uv = panels.project(xyz, cam)
        faces = lines.facing(xyz, cam)
        out = []
        for side, k in np.argwhere(faces):
            idx = lines.BITS[k]
            a, b = lines.BITS[lines.BITS!=idx]
            face = side*idx+np.array([0,a,a+b,b])
            poly = uv[face]
            lo = np.maximum(np.floor(poly.min(0)).astype(int)-2, 0)
            hi = np.minimum(np.ceil(poly.max(0)).astype(int)+3, q.shape[::-1])
            if (hi-lo).min() < 14:
                continue
            mask = np.zeros(tuple((hi-lo)[::-1]), 'u1')
            cv2.fillConvexPoly(mask, np.rint((poly-lo)*16.).astype('i'), 1, shift=4)
            # The window includes the candidate offset and the zero-th order
            # boundary is unreliable. Release no estimate from a sliver.
            distance = cv2.distanceTransform(mask, cv2.DIST_L2, 5)
            y, x = np.nonzero(distance >= np.clip(.6*distance.max(), 6.5, 11.))
            x, y = x+lo[0], y+lo[1]
            good = valid[y,x] & (q[y,x] > 0) & (q[y,x] < 65535)
            x, y = x[good], y[good]
            if len(x)<9:
                continue
            ray = panels.rays(np.c_[x,y], cam)
            n = p.axes[k]
            level = n@xyz[face[0]]
            if abs(level) < 1.:
                continue
            dot = ray@n
            z = level / np.where(abs(dot)>1.e-8, dot, 1.e-8)
            nominal = rig.fb*dot/level
            measured = q[y, x]/64.-cam['d_cx']
            residual = measured-nominal
            # Support both apertures. The right image can clip nearer to
            # an occluder than the left image in which Q6 is indexed.
            pr = panels.project(xyz[face], cam, 1)
            vec = np.roll(pr,-1,0)-pr
            inward = vec[:, ::-1]*[-1., 1.]/np.maximum(.01, np.linalg.norm(vec,axis=1))[:,None]
            inward *= np.sign(((pr.mean(0)-pr)*inward).sum(1))[:, None]
            right = np.c_[x-nominal-cam['d_cx'], y]
            gap = (right@inward.T-(pr*inward).sum(1))
            use = ((z>0) & (abs(residual)<1.5) & (measured>0) &
                   np.all(gap>=np.abs(inward)@[6.5, 5.5],axis=1))
            if use.sum() < max(9, .28*len(x)):
                continue
            delta = residual[use]
            mad = 1.4826*np.median(abs(delta-np.median(delta)))
            sigma = np.clip(np.hypot(.064, .6*mad), .074, .33)
            tile = (y//8)*((q.shape[1]+7)//8)+x//8
            order = np.lexsort((residual, tile))
            take = order[use[order]]
            _, first, n = np.unique(tile[take],return_index=True,return_counts=True)
            part = take[(first+n//2)[n>=4]]
            if len(part)<5:
                continue
            if len(part)>240:
                part = part[np.linspace(0,len(part)-1,240,dtype=int)]
            # Spread the independent fold throughout the surface. No sampling
            # based on error after fitting; seeds are shared by all branches.
            hold = (x[part]//8+2*(y[part]//8))%4 == 0
            if hold.all() or not hold.any():
                hold = np.arange(len(part))%4==0
            mass = min(1., 50./len(part))*np.clip(np.median(abs(dot[part]))/.48,.14,1.)
            out.append(np.column_stack((ray[part], np.tile([k,side-.5],(len(part),1)),
                                         measured[part], np.tile([sigma,mass],(len(part),1)),hold)))
        require(len(out)>0, 'empty_native_face')
        m = np.concatenate(out, axis=0)
        return cls(m[:, :3], m[:, 3].astype(int), m[:, 4], m[:, 5], m[:, 6],
                   m[:, 7], m[:, 8].astype(bool))

    def linear(self, rig, p, deriv):
        dc, du, ds, _ = deriv
        k, side = self.axis, self.side
        # Intersection with a face at a fixed registered left pixel.
        height = (p.axes@p.center)[k] + side*p.spans[k]
        require(np.min(abs(height))>1., 'singular_plane')
        inv = rig.fb/height
        pred = (p.axes[k]*self.ray).sum(1)*inv
        dh = (p.axes@dc+np.einsum('i,kij->kj',p.center,du))[k]+side[:, None]*ds[k]
        proj = np.einsum('mi,mij->mj',self.ray,du[k])
        j = inv[:, None]*proj - (pred/height)[:, None]*dh
        return pred-self.code, j
