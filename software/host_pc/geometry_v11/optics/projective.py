"""Differential stereo cuboid geometry in left-eye millimetres.

Three centres/scale parameters, three object rotations, three angular spans.
A scale step keeps *every* left pixel fixed. Only the other eye, measured
depths and support constrain this degree of freedom. No assumed box sizes.
"""
from dataclasses import dataclass
import math
import numpy as np
import cv2
from ..joint import lines
from ..panels import need

UNIT = np.eye(3)
# One infinitesimal rotation vector around each camera axis.
BITS = lines.COEFFICIENTS-.5
EPS = 1.e-10


@dataclass
class Pose:
    center: np.ndarray
    axes: np.ndarray
    side: np.ndarray
    cam: dict

    @classmethod
    def read(cls, points, cam):
        pts = np.asarray(points, float)
        need(pts.shape == (8,3) and np.isfinite(pts).all() and pts[:,2].min()>60., "invalid_vertices")
        axes, side = lines.basis(pts)
        obj = cls(pts.mean(0), axes, side, cam)
        need(np.max(abs(axes@axes.T-UNIT)) < 1.e-4 and
             np.max(abs(obj.points()-pts)) < .02, "non_rectangular")
        return obj

    def points(self):
        return self.center + (BITS*self.side)@self.axes

    def displacement(self):
        return self.center[2]/self.cam["fx"]

    def step(self, x):
        scale = self.displacement()
        turn = cv2.Rodrigues(np.asarray(x[3:6], float))[0]
        size = self.side + x[6:9]*scale
        center = self.center + scale*np.array([x[0], x[1], 0.])
        factor = 1./(1.+x[2]*scale/self.cam["baseline_mm"])
        need(size.min()>1. and .75<factor<1.34, "beyond_linear_model")
        return Pose(center*factor, self.axes@turn.T, size*factor, self.cam)

    def differential(self):
        """XYZ vertices and dXYZ/dx. x is in px, px, disparity px, radians, px."""
        points = self.points()
        offsets = points-self.center
        scale = self.displacement()
        jac = np.zeros((8,3,9))
        jac[:,:,:2] = UNIT[:,:2]*scale
        jac[:,:,2] = -points*(scale/self.cam["baseline_mm"])
        jac[:,:,3:6] = np.cross(UNIT[None,:,:], offsets[:,None,:]).transpose(0,2,1)
        jac[:,:,6:] = scale*self.axes.T*BITS[:,None,:]
        d_axes = np.cross(UNIT[None,:,:], self.axes[:,None,:]).transpose(0,2,1)
        return points, jac, d_axes


def optical(cam, points, jac):
    """Subpixel projection including the calibrated principal point offset."""
    uv = lines.projection(points, cam)
    center = np.array([[cam["cx"],cam["cy"]],[cam["cx"]-cam["d_cx"],cam["cy"]]])
    dx = jac[None,:,:2,:]*np.asarray([cam["fx"],cam["fy"]])[:,None]
    duv = (dx-(uv-center[:,None,:])[:,:,:,None]*jac[None,:,2:3,:])/points[None,:,2:,None]
    return uv, duv


def strokes(edges, uv, duv):
    """Signed point-to-line residual including derivatives of line direction."""
    a, b = edges.edges.T
    vec = uv[:,b]-uv[:,a]
    d = edges.target-uv[:,a]
    length = np.maximum(EPS, np.linalg.norm(vec, axis=2))
    normal = vec[:,:,[1,0]]*[-1.,1.]/length[:,:,None]
    error = np.einsum("ijk,ijk->ij", d, normal)
    fraction = np.einsum("ijk,ijk->ij", d, vec)/length**2
    g = duv[:,a]+(duv[:,b]-duv[:,a])*fraction[:,:,None,None]
    return error, -np.einsum("ijk,ijkl->ijl", normal, g)


def native(pose, observation, points, jac, d_axes):
    """In a slanted face disparity is affine in the calibrated optical ray."""
    chosen = observation.index
    axis = observation.ray[:,3].astype(int)
    ray = observation.ray[:,:3]
    normal = pose.axes
    place = points[chosen]
    distance = np.einsum("ij,ij->i", place, normal)
    need(np.all(abs(distance[axis])>1.), "degenerate_face")
    norm = normal[axis]
    fb = pose.cam["fx"]*pose.cam["baseline_mm"]
    code = fb*np.einsum("ij,ij->i", ray, norm)/distance[axis]
    dg = np.einsum("ij,ijk->ik", normal, jac[chosen])
    dg[:,3:6] += np.einsum("ij,ijk->ik", place, d_axes)
    g = -code[:,None]*dg[axis]
    g[:,3:6] += fb*np.einsum("ij,ijk->ik", ray, d_axes[axis])
    return code-observation.code, g/distance[axis,None]


def ground(chart, pose, points, jac, d_axes, *, direction=.007, uncertainty=None):
    """One measurement of gravity and one elevation, not four observations."""
    n = chart.n
    need(n@pose.axes[0]>.8, "axis_not_upright")
    d = points[::2].mean(0)
    ang = (pose.axes[0]-n)/direction
    height_std = uncertainty if uncertainty else math.hypot(2., .004*d[2])
    g = np.zeros((4,9))
    g[:3,3:6] = d_axes[0]/direction
    v = jac[::2].mean(0)
    g[3] = n@v/height_std
    elevation = (d@n+chart.h)/height_std
    if not uncertainty:
        g[3] -= elevation*.004**2*d[2]*v[2]/height_std**2
    return np.r_[ang,elevation], g
