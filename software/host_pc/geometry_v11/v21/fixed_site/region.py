"""An image difference may choose an area but cannot supply any disparity."""
from dataclasses import dataclass

import cv2
import numpy as np

from ...panels import need


@dataclass(frozen=True)
class Region:
    area: tuple
    mask: np.ndarray
    pixels: int
    seed: int

    def summary(self):
        return dict(xywh=list(self.area), pixels=self.pixels, changed=self.seed)


def locate(s, q, valid, changes):
    """Locate paired changes supported in front of a measured ground plane."""
    above, _ = s.foreground(q,valid)
    h,w = q.shape
    need(len(changes)==2 and all(m.shape==(h//2,w//2) and
         m.dtype==np.float32 and np.isfinite(m).all() for m in changes), 'bad_changes')
    a,b = changes
    # Only confident native correspondences may cast a stereo vote.
    y,x = np.nonzero(above)
    xr = np.rint(x-q[y,x]/64.).astype(int)
    rows = y//2
    point = np.minimum(a[rows,x//2], b[rows,xr//2])
    eligible = point > .18
    votes = np.zeros_like(above,'u1')
    votes[y[eligible],x[eligible]] = 1
    # Candidates are grown on thumbnails for connectivity only.
    down = cv2.resize(votes.astype('f4'), (w//2,h//2), interpolation=cv2.INTER_AREA)
    density = cv2.blur(down,(5,5))
    potential = ((a>.30) & (density>.048)).astype('u1')
    radius = max(2,w//210)
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE,(1+2*radius,)*2)
    linked = cv2.morphologyEx(potential,cv2.MORPH_CLOSE,kernel,iterations=2)
    _,labels,stats,_ = cv2.connectedComponentsWithStats(linked)
    entries = []
    for k in np.argsort(-stats[1:,4])[:12]+1:
        x0,y0,dx,dy,size = map(int,stats[k])
        if min(dx,dy)<6 or size<45 or size<.18*dx*dy:
            continue
        block = np.s_[y0:y0+dy,x0:x0+dx]
        score = int(np.sum(down[block][labels[block]==k])*4.)
        if score>=60:
            entries.append((score,k))
    need(entries,'no_paired_change')
    entries.sort(reverse=True)
    first, k = entries[0]
    need(len(entries)<2 or entries[1][0]<.25*first, 'multiple_changes')
    x0,y0,dx,dy = (int(i)*2 for i in stats[k,:4])
    need(min(x0,y0,w-x0-dx,h-y0-dy)>3, 'touches_margin')
    linked = (labels==k).astype('u1')
    points = cv2.findNonZero(linked).reshape(-1,2)
    border = cv2.convexHull(points)
    mask = np.zeros((h,w),np.uint8)
    cv2.fillConvexPoly(mask,2*border,1)
    mask = cv2.dilate(mask,np.ones((5,5),np.uint8)).astype(bool)
    n = int(np.count_nonzero(above & mask))
    need(n > 0, 'missing_depth')
    return Region((x0,y0,dx,dy), mask, n, first)
