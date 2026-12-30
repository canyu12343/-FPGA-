"""Split the source-bound ground.fit at its first use of the two dense fits.

Keep the arithmetic literal until the common implementation can be factored
out of ground.py without invalidating two deployed DLL identities. The trial
checks that file's digest and the test compares these statements to it.
"""
import numpy as np

from .... import field_support, panels
from ....optics import native
from ....panels import need


def table(evidence, cam):
    fb = cam["fx"] * cam["baseline_mm"]
    h, w = evidence.med.shape[1:]
    q = evidence.med[0].astype(float)/64. - cam["d_cx"]
    y, x = np.nonzero(evidence.pairs[0] & field_support.measurable(q, fb))
    need(len(x) >= 120, "too_few_floor_returns")
    z = q[y, x]
    band = np.clip(.013*z, .12, .50)
    tile = (y//12)*((w+11)//12) + x//12
    region = .65 + .6*(y > h*.55) + .2*(abs(x-cam["cx"]) > w*.33)
    rows = np.column_stack(((x-cam["cx"])/cam["fx"], (y-cam["cy"])/cam["fy"],
                            z, band, tile, region))
    return fb, h, w, y, x, z, band, tile, rows


def finish(evidence, cam, motion, provider, halves, prepared):
    plane = (halves[0][0] + halves[1][0]) * .5
    fb, h, w, y, x, z, band, tile, rows = prepared.result()
    for _ in range(8):
        gram, rhs = native.equations(rows, plane)
        need(np.linalg.cond(gram) < 1.e5, "floor_ill_conditioned")
        proposal = np.linalg.solve(gram, rhs)
        change = np.linalg.norm(proposal-plane)
        plane = proposal
        if change < 1.e-4:
            break
    norm = np.linalg.norm(plane)
    need(plane[1] > .45*norm and plane[2] > .04*norm and abs(plane[0]) < .45*norm
         and fb/4500. < norm < fb/60., "wall_or_ceiling")
    pred = rows[:, 0]*plane[0] + rows[:, 1]*plane[1] + plane[2]
    good = (abs(z-pred) < band) & field_support.measurable(pred, fb)
    cells = len(np.unique(tile[good]))
    need(cells >= 50 and np.ptp(x[good]) > w*.42 and np.ptp(y[good]) > h*.19
         and len(np.unique(tile[good & (y > h*.55)])) >= 30, "partial_floor")
    need((np.histogram(x[good], 6, (0, w))[0] >= 4).sum() >= 4, "no_horizontal_span")
    u, v, d, _ = provider.sample(evidence, 0, cam)
    prediction = panels.rays(np.column_stack((u, v)), cam) @ plane
    eligible = field_support.measurable(prediction, fb)
    supported = eligible & (abs(d-prediction) < np.clip(.013*d, .12, .50))
    need(supported.sum() >= max(50, eligible.sum()*.12), "weak_floor_consensus")
    residual = (z-pred)[good]
    sigma = max(1./64., 1.4826*float(np.median(abs(residual - np.median(residual)))))
    rays = panels.rays(np.array([[a, b] for a in (0., w-1.) for b in (h*.5, h-1.)]), cam)
    error = [float(np.max(abs(rays @ (p-plane)))) for p, _ in halves]
    need(max(error) <= max(.50, 3.*sigma), "inconsistent_floor")
    stats = dict(height_mm=float(fb/norm), down_deg=float(np.rad2deg(np.arcsin(plane[2]/norm))),
                 normal=(-plane/norm).tolist(), cells=cells, sigma_px=sigma,
                 split_error_px=error, motion=float(motion))
    return native.Chart((stats["normal"], stats["height_mm"]), cam), stats
