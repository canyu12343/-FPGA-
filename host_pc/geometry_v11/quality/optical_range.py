"""Sensitivity of a rectified pair to changes in raw-camera intrinsic models.

For offline diagnostics only. All transforms here use millimetres in the
left camera frame. No board map, native Q6 pixel or live binding is edited.
"""
from dataclasses import dataclass
import cv2
import numpy as np


@dataclass(frozen=True)
class Pair:
    K: tuple
    D: tuple
    R: np.ndarray
    T: np.ndarray
    rms: float

    @classmethod
    def load(cls,record):
        x,y,a,b,r,t=(np.asarray(record[k],float) for k in ("K1","D1","K2","D2","R","T"))
        return cls((x,a),(y,b),r,t.reshape(3),float(record["rms"]))

    @staticmethod
    def fit(samples, corners, *, radial3=False, square=False, symmetric=False):
        """Start from new per-eye calibrations in each fold. No held-out pose
        is used to initialize the fit. Equal aspect is per eye, not a shared f.
        """
        flags = cv2.CALIB_USE_LU
        if not radial3:
            flags |= cv2.CALIB_FIX_K3
        if square:
            flags |= cv2.CALIB_FIX_ASPECT_RATIO
        if symmetric:
            flags |= cv2.CALIB_ZERO_TANGENT_DIST
        objects = [np.ascontiguousarray(corners,'f')]*len(samples)
        size = (640,480)
        criteria = (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,65,1.e-8)
        eyes = [np.ascontiguousarray(samples[:,i],"f") for i in (0,1)]
        pars = []
        for x in eyes:
            _,k,d,_,_=cv2.calibrateCamera(objects,x,size,None,None,flags=flags,criteria=criteria)
            pars.extend((k,d))
        res = cv2.stereoCalibrate(objects,*eyes,*pars,size,
                                  flags=flags|cv2.CALIB_USE_INTRINSIC_GUESS,criteria=criteria)
        err,a,b,c,d,r,t = res[:7]
        return Pair((a,c),(b,d),r,t.reshape(3),float(err))

    def project(self, pts):
        cloud = np.ascontiguousarray(pts,dtype='d').reshape(-1,3)
        raw = (cloud,cloud@self.R.T+self.T)
        return np.stack([cv2.projectPoints(x,np.zeros(3),np.zeros(3),k,d)[0].reshape(*pts.shape[:-1],2)
                         for x,k,d in zip(raw,self.K,self.D)])

    def reconstruct(self, eyes):
        xy = []
        for x,k,d in zip(eyes,self.K,self.D):
            p = np.ascontiguousarray(x,dtype='d').reshape(-1,1,2)
            xy.append(cv2.undistortPointsIter(p,k,d,None,None,(3,16,1.e-10)).reshape(-1,2).T.copy())
        a = np.column_stack((np.eye(3),np.zeros(3)))
        b = np.column_stack((self.R,self.T))
        z = cv2.triangulatePoints(a,b,*xy).T
        if not np.isfinite(z).all() or min(abs(z[:,3]))<1.e-10:
            raise ValueError("invalid ray")
        return (z[:,:3]/z[:,3:]).reshape(*eyes.shape[1:-1],3)

    def check(self, samples, board, pitch):
        """Evaluate the two spans in held-out poses and differential residual
        after solving that pose from its left-eye corners alone.
        """
        cloud = self.reconstruct(samples.transpose(1,0,2,3)).reshape(len(samples),6,9,3)
        dx = np.linalg.norm(cloud[:,:,0]-cloud[:,:,-1],axis=2).mean(1)/(8.*pitch)-1.
        dy = np.linalg.norm(cloud[:,0]-cloud[:,-1],axis=2).mean(1)/(5.*pitch)-1.
        residual=[]
        for observed in samples:
            ok,v,t = cv2.solvePnP(board,np.ascontiguousarray(observed[0]),self.K[0],self.D[0])
            if not ok:
                raise ValueError("PnP failed")
            model = self.project(board@cv2.Rodrigues(v)[0].T+t.reshape(3))
            left,right = model-observed
            residual.append(right-left)
        res = np.asarray(residual)
        return np.column_stack((dx*100.,dy*100.,res.mean(1),abs(res).mean(1)))


def sensitivity(record, pairs, pixels, depth):
    """Same nominal raw correspondences, triangulated under each alternative.
    This measures sensitivity to refitting. It is not an error bound.
    """
    P = np.asarray(record["P1"])[:3,:3]
    rot = np.asarray(record["R1"])
    local = np.column_stack((pixels,np.ones(len(pixels))))@np.linalg.inv(P).T*depth
    main = Pair.load(record)
    raw = main.project(local@rot)
    def back(projection):
        xyz = projection.reconstruct(raw)@rot.T
        if xyz[:,2].min()<=0. or not np.isfinite(xyz).all():
            raise ValueError("out of domain")
        return xyz[:,2]
    if not np.allclose(back(main),depth,atol=.0001,rtol=1.e-7):
        raise ValueError("nominal reprojection inconsistent")
    valid = np.all((raw>=0.)&(raw<[640.,480.]),axis=(0,2))
    return 100.*(np.stack([back(m) for m in pairs])/depth-1.),valid
