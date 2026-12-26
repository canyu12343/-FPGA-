"""Face and line evidence held apart by acquisition half and by pixel cell."""
from dataclasses import dataclass

import cv2
import numpy as np

from ..joint import bundle, lines
from ..panels import need


@dataclass(frozen=True)
class Interior:
    index: np.ndarray
    records: list

    def subset(self, part):
        use = [p for p in self.records if part is None or p[0] == part]
        need(use, "empty_native_fold")
        obs = np.vstack([p[2] for p in use])
        axis = obs[:, 3].astype(int)
        counts = np.bincount(axis, minlength=3)
        # A plane shares texture and calibration error across tiles and time.
        # Doubling the number of observations cannot duplicate its information.
        w = obs[:, 5] / np.sqrt(1.+counts[axis]*(.035*obs[:, 5])**2)
        return bundle.Interior(self.index, obs[:, :4], obs[:, 4], w, tuple(map(int, counts)))


def samples(ev, pose):
    """Use the hull to select cells, without filtering by predicted depth."""
    p, cam = pose.points(), pose.cam
    visible = lines.facing(p, cam)
    idx = np.where(visible[1], lines.BITS, 0)
    projected = lines.projection(p, cam)[0]
    fb = cam["fx"]*cam["baseline_mm"]
    groups = []
    for axis, bit in enumerate(lines.BITS):
        if not visible[:, axis].any():
            continue
        x0, y0 = lines.BITS[lines.BITS != bit]
        region = projected[idx[axis]+np.array([0, x0, x0+y0, y0])]
        left, top = np.maximum(0, np.floor(region.min(0)).astype(int)-1)
        right, bottom = np.minimum(ev.med.shape[1:][::-1], np.ceil(region.max(0)).astype(int)+2)
        if min(right-left, bottom-top) < 12:
            continue
        rect = np.zeros((bottom-top, right-left), "u1")
        cv2.fillConvexPoly(rect, np.rint((region-[left, top])*32.).astype("i"), 1, shift=5)
        mask = cv2.erode(rect, np.ones((11, 11), "u1"), borderValue=0).view(bool)
        if not mask.any():
            continue
        for part in (1, 2):
            m = ev.med[part, top:bottom, left:right]
            y, x = np.nonzero(mask & ev.pairs[part, top:bottom, left:right] &
                              (m > 0) & (m < 64*96) & (m > 64.*cam["d_cx"]))
            if len(x) < 16:
                continue
            disp = m[y, x]/64. - cam["d_cx"]
            x, y = x+left, y+top
            rays = np.column_stack([(x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"],
                                    np.ones(len(x))])
            # Median signed distance along the candidate normal *within* a
            # window. Never force a point onto the current plane or clip far
            # returns simply because they disagree with a previous estimate.
            dot = rays@pose.axes[axis]
            key = (y//11)*640 + x//11
            order = np.lexsort((dot/disp, key))
            _, first, count = np.unique(key[order], return_index=True, return_counts=True)
            centers = order[first[count >= 3] + count[count >= 3]//2]
            if len(centers) < 4:
                continue
            q = disp[centers]
            view = dot[centers]
            metric = fb*np.median(view/q)
            if abs(metric) < 1.:
                continue
            errors = q - fb*view/metric
            spread = 1.4826*np.median(abs(errors-np.median(errors)))
            sigma = np.hypot(max(1./64., spread), .065)
            weight = np.sqrt(min(1., np.median(abs(view))/.45))/sigma
            data = np.column_stack([rays[centers], np.full_like(q, axis), q, np.full_like(q, weight)])
            groups.append((part, axis, data))
    return Interior(idx, groups)


def _bearing(stroke, cam, origin):
    """Intersect a measured optical line with its calibrated midpoint normal."""
    centers = np.array([[cam["cx"], cam["cy"]], [cam["cx"]-cam["d_cx"], cam["cy"]]])
    n = stroke.normals
    q = np.einsum("ij,ij->i", origin, n[:, :2])+n[:, 2]
    xy = origin - q[:, None]*n[:, :2]
    return np.c_[(xy-centers)/[cam["fx"], cam["fy"]], np.ones(2)]


def plane_from_line(stroke, cam, up):
    """Wall normal from a horizontal edge and measured gravity in each eye."""
    c = np.array([[cam["cx"], cam["cy"]], [cam["cx"]-cam["d_cx"], cam["cy"]]])
    line = stroke.normals
    n = np.column_stack([line[:, :2]*[cam["fx"], cam["fy"]],
                         np.sum(line[:, :2]*c, axis=-1)+line[:, 2]])
    horizontal = n-(n@up)[:, None]*up
    length = np.linalg.norm(horizontal, axis=1)
    need((length/np.linalg.norm(n, axis=1)).min() > .06, "line_near_horizon")
    return horizontal/length[:, None]


def intersections(strokes, cam, up):
    """Reconstruct endpoints from rays only. No Q6, support offset or pose.

    These intersections are especially sensitive to occlusion and edge
    spread. They are an independent diagnostic, not the accepted shape.
    """
    found = {s.ends: s for s in strokes}
    fb = cam["fx"]*cam["baseline_mm"]
    result = []
    for ends, foot in found.items():
        a, b = ends
        if (a | b) & 1 or (a+1, b+1) not in found:
            continue
        upper = found[(a+1, b+1)]
        pair = []
        for i in ends:
            if (i, i+1) not in found:
                continue
            edge = found[(i, i+1)]
            x, y, z = edge.normals.T
            if abs(x).min() < .1:
                continue
            vs = []
            for horizontal in (foot, upper):
                pt = np.cross(edge.normals, horizontal.normals)
                if abs(pt[:, 2]).min() < .2:
                    break
                vs.append(pt[:, 1]/pt[:, 2])
            if len(vs) != 2:
                continue
            v = np.array(vs)
            row = v.mean(1)
            u = -(row[:, None]*y + z) / x
            d = u[:, 0]-u[:, 1]-cam["d_cx"]
            if d.min() <= 0. or d.max() >= 96.:
                continue
            ray = np.c_[(u[:, 0]-cam["cx"])/cam["fx"],
                        (row-cam["cy"])/cam["fy"], np.ones(2)]
            points = ray*(fb/d)[:, None]
            vec = points[1]-points[0]
            height = vec@up
            if height <= 0.:
                continue
            # A line and its projection should remain parallel to the
            # measured floor normal. The residual is reported, never hidden.
            pair.append(dict(rail=i, height_mm=float(height),
                             transverse_mm=float(np.linalg.norm(vec-height*up)),
                             vertical_px=float(np.max(abs(v[:, 1]-v[:, 0]))),
                             distance_mm=float(points.mean(0)[2])))
        if pair:
            result.append(dict(base=list(ends), estimates=pair))
    return result


def height_votes(interior, strokes, pose, up, *, independent=True):
    """Infer height from a wall plane and two measured image edges.

    Only the vertical direction comes from the floor. Its intercept, the
    thickness of the roof and the model's absolute height are not used.
    """
    found = {s.ends: s for s in strokes}
    fb = pose.cam["fx"]*pose.cam["baseline_mm"]
    p = pose.points()
    origins = np.array([[0., 0., 0.], [pose.cam["baseline_mm"], 0., 0.]])
    votes = []
    for phase, axis, data in interior.records:
        if not axis or len(data) < 8:
            continue
        low = int(interior.index[axis])
        far = low | (1 << (3-axis))
        if (low, far) not in found or (low+1, far+1) not in found:
            continue
        if independent:
            try:
                rays = plane_from_line(found[(low, far)], pose.cam, up)
            except ValueError:
                continue
            if abs(rays[0]@rays[1]) < .99:
                continue
            n = rays[0]+np.sign(rays[0]@rays[1])*rays[1]
        else:
            n = pose.axes[axis] - (pose.axes[axis]@up)*up
        n /= np.linalg.norm(n)
        dist = fb*np.median((data[:, :3]@n)/data[:, 4])
        if abs(dist) < 1.:
            continue
        hp = []
        for lift in (0, 1):
            a, b = low+lift, far+lift
            origin = lines.projection((p[a:a+1]+p[b:b+1])*.5, pose.cam)[:, 0]
            ray = _bearing(found[(a, b)], pose.cam, origin)
            div = ray@n
            if abs(div).min() < .15:
                break
            depth = (dist - origins@n)/div
            if depth.min() < 0.:
                break
            hp.append((origins+ray*depth[:, None])@up)
        if len(hp) == 2:
            err = abs(data[:, 4] - (data[:, :3]@n)*fb/dist)
            votes.append(dict(axis=int(axis), half=phase, cells=len(data),
                              median_px=float(np.median(err)), height_mm=(hp[1]-hp[0]).tolist(),
                              bottom_mm=hp[0].tolist(), top_mm=hp[1].tolist()))
    return votes


def span_votes(interior, strokes, pose):
    """Opposed lines on the *same* visible plane, conditioned on orientation.

    Determine the signed plane offset independently from each half. Translate
    both image lines into millimetres on that plane. Every span has two eye
    readings per time slice. No measured dimension or contact offset is used.
    """
    found = {s.ends: s for s in strokes}
    fb = pose.cam["fx"]*pose.cam["baseline_mm"]
    p = pose.points()
    origins = np.array([[0., 0., 0.], [pose.cam["baseline_mm"], 0., 0.]])
    votes = []
    for phase, axis, data in interior.records:
        if len(data) < 8:
            continue
        start = int(interior.index[axis])
        n = pose.axes[axis]
        dot = data[:, :3]@n
        dist = fb*np.median(dot/data[:, 4])
        if abs(dist) < 1.:
            continue
        errors = abs(data[:, 4]-dot*fb/dist)
        for target in range(3):
            if target == axis:
                continue
            bit, rim = 1 << target, 1 << (3-axis-target)
            position, scale = [], []
            for low in (start, start+bit):
                a, b = low, low+rim
                if (a, b) not in found:
                    break
                stroke = found[(a, b)]
                origin = lines.projection((p[a:a+1]+p[b:b+1])*.5, pose.cam)[:, 0]
                def intersect(uv):
                    ray = np.column_stack([
                        (uv[:, 0]-[pose.cam["cx"], pose.cam["cx"]-pose.cam["d_cx"]])/pose.cam["fx"],
                        (uv[:, 1]-pose.cam["cy"])/pose.cam["fy"], np.ones(2)])
                    z = (dist-origins@n)/(ray@n)
                    return (origins+ray*z[:, None]) @ pose.axes[target]
                ray = _bearing(stroke, pose.cam, origin)
                dot2 = ray@n
                if abs(dot2).min() < .06 or (dot2*dist <= 0.).any():
                    break
                pos = (origins+ray*((dist-origins@n)/dot2)[:, None]) @ pose.axes[target]
                measured = origin-(np.einsum("ij,ij->i", stroke.normals[:, :2], origin)+
                                    stroke.normals[:, 2])[:, None]*stroke.normals[:, :2]
                deriv = intersect(measured+stroke.normals[:, :2])-pos
                weight = min(12., stroke.length/11., float(stroke.valid.sum()))
                scale.append((deriv*stroke.sigma)**2/weight)
                position.append(pos)
            if len(position) == 2:
                size = position[1]-position[0]
                if size.min() <= 0.:
                    continue
                resolution = np.sqrt(np.sum(scale, axis=0))
                votes.append(dict(half=phase, face=int(axis), axis=target, cells=len(data),
                                  median_px=float(np.median(errors)),
                                  mm=size.tolist(), optical_mm=resolution.tolist()))
    return votes
