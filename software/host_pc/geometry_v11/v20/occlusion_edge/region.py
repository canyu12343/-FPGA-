"""One observed upright, one signed physical width change. All samples are fixed."""
from dataclasses import dataclass

import numpy as np
from scipy.special import ndtr

from ... import measure
from ...joint import lines
from ...panels import need
from ..resection import ends


ZERO = 32
BLUR = (.50, .80, 1.15)  # existing edgephoto blur bracket, central model .80
PROBE = np.arange(-1, 2)
BANDS = 8


@dataclass(frozen=True, repr=False)
class Region:
    cam: dict
    original: np.ndarray
    wall: ends.Side
    target: int
    sign: int
    y: np.ndarray
    edges: np.ndarray       # eye x bands x rows x displacement
    slopes: np.ndarray      # eye x displacement
    changes: np.ndarray     # signed mm along the short wall
    direction: np.ndarray

    @classmethod
    def build(cls, cam, model):
        vertices = np.asarray(model["corners"], float)
        base = measure.geometry(model["dims"], vertices, cam, model["xyz"])
        axes, lengths = lines.basis(vertices)
        axis = int(np.argmin(lengths[1:]))+1
        wall = ends.side(cam, vertices, axis, radius=4.)
        width = lengths[axis]
        # Both signs share one symmetric physical interval. Leave the visible
        # fold, long side, height, floor, yaw, and label of the short axis fixed.
        span = min(-wall.shift(-2.), wall.shift(2.), width*(1.-1./1.08),
                   base["dims"][0]-width)
        need(span > 0., "ambiguous_short_axis")
        delta = np.linspace(-span, span, 2*ZERO+1)
        direction = wall.sign*axes[axis]
        ends3 = wall.corners[:, np.argmin(abs(wall.samples))]
        coords = ends3[None]+delta[:, None, None]*direction
        projection = lines.projection(coords, cam)
        line = projection[:, :, 1]-projection[:, :, 0]
        need(np.min(abs(line[..., 1])) > 14., "short_upright")
        slopes = line[..., 0]/line[..., 1]
        need(abs(slopes).max() <= .5, "oblique_epipolar")
        lower = projection[..., 1].min(-1).max()
        upper = projection[..., 1].max(-1).min()
        inset = max(6., .12*(upper-lower))
        low, high = int(np.ceil(lower+inset)), int(np.floor(upper-inset))
        count = min(BANDS, (high-low)//13+1)
        need(count >= 4, "short_coverage")
        # Three rows per band. Even and odd bands are separated by at least
        # eleven rows, including the nearest pair of samples.
        y = np.rint(np.linspace(low, high, count)).astype(int)[:, None]+np.arange(-1, 2)
        start = projection[:, None, None, :, 0]
        edges = start[..., 0]+slopes[:, None, None]*(y[None, :, :, None]-start[..., 1])
        signs = np.sign(edges[..., -1]-edges[..., 0])
        need(np.all(signs == signs.flat[0]) and abs(edges[..., -1]-edges[..., 0]).min() > .5,
             "unobservable_width")
        sign = int(signs.flat[0])
        # Right exterior: right camera sees extra background, left is mixed.
        # Left exterior: the roles reverse.
        target = int(sign < 0)
        return cls(cam, vertices, wall, target, sign, y, edges, slopes, delta, direction)

    def sites(self, eye, offsets):
        return (np.rint(self.edges[eye, ..., ZERO]).astype(int)[..., None]
                + self.sign*np.asarray(offsets))

    def coverage(self, blur):
        x = self.sites(self.target, PROBE)
        distance = self.sign*(self.edges[self.target, :, :, None, :]-x[..., None])
        normal = np.hypot(1., self.slopes[self.target])
        # Gaussian approximation to a PSF plus unit-square pixel aperture.
        return ndtr(distance/normal/np.sqrt(blur**2+1./12.))

    def model(self, idx):
        need(0 < idx < len(self.changes)-1 and idx != ZERO, "unresolved_endpoint")
        moved = ((np.arange(8) & self.wall.bit) > 0) == (self.wall.sign > 0)
        xyz = self.original.copy()
        xyz[moved] += self.direction*self.changes[idx]
        need(np.array_equal(lines.facing(xyz, self.cam), lines.facing(self.original, self.cam)),
             "changed_visible_face")
        delta = lines.projection(xyz, self.cam)-lines.projection(self.original, self.cam)
        need(np.linalg.norm(delta, axis=-1).max() <= 4., "outside_projection")
        lengths = lines.basis(xyz)[1]
        need(lengths[self.wall.index] < lengths[3-self.wall.index], "axis_swap")
        return measure.geometry(lengths[[1, 2, 0]], xyz, self.cam)
