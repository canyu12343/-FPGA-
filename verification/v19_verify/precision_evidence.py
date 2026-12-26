"""Post-prediction roof diagnostics on E97 observations, without using dimensions.

The sealed hull selects a visible region only. No measured point is removed for
disagreeing with the model. This is a consistency check using the same bursts,
not a second calibration, a ground-truth estimate or a new measurement route.
"""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import dev_roll as d
from dev_roll import cv2, np
from geometry_v11.joint import lines
from geometry_v11.optics import native
from precision_benchmark import samples, source


def roof(frames, camera, model, plane):
    corners = np.asarray(model["corners"])
    normal = np.asarray(plane["normal"])
    height = plane["height_mm"]
    base = corners[::2]@normal+height
    status = model.get("review", {}).get("checks", {}).get("roof_evidence")
    report = dict(base_mm=base.tolist(), spans_mm=model["dims"], proof=status)
    if not lines.facing(corners, camera)[1, 0]:
        return dict(report, reason="occluded")
    polygon = lines.projection(corners, camera)[0, [1, 3, 7, 5]]
    area = np.zeros((480, 640), "u1")
    cv2.fillConvexPoly(area, np.rint(32.*polygon).astype("i"), 1, shift=5)
    # Centring the complete hardware matching footprint within the projected
    # roof avoids corner and background mixing as much as possible.
    inside = cv2.erode(area, np.ones((11, 11), "u1"), borderValue=0).astype(bool)
    report["interior_pixels"] = int(inside.sum())
    if not inside.any():
        return dict(report, reason="no_11x11_interior")
    ev = native.Evidence(frames)
    halves = []
    for time in (1, 2):
        q = ev.med[time]
        disp = q/64.-camera["d_cx"]
        yy, xx = np.nonzero(inside & ev.pairs[time] & (q > 0) & (q < 6144) & (disp > 0.))
        if not len(xx):
            halves.append(dict(points=0, cells=0))
            continue
        ray = np.c_[(xx-camera["cx"])/camera["fx"], (yy-camera["cy"])/camera["fy"], np.ones(len(xx))]
        z = camera["fx"]*camera["baseline_mm"]/disp[yy, xx]
        distance = (ray@normal)*z+height
        group = (yy//11)*640+xx//11
        order = np.lexsort([distance, group])
        _, index, count = np.unique(group[order], return_index=True, return_counts=True)
        med = .5*(distance[order[index+count//2]]+distance[order[index+(count-1)//2]])
        halves.append(dict(points=len(xx), cells=len(med),
                           cell_height_mm=np.percentile(med, [25, 50, 75]).tolist(),
                           pixel_height_mm=np.percentile(distance, [25, 50, 75]).tolist()))
    return dict(report, halves=halves)


def main(name):
    pack = d.read(name)
    d.require(pack["type"] == "precision_predictions" and pack["development_only"]
              and not pack["blind"] and not pack["board"] and not pack["accuracy_verified"]
              and pack["source"] == source(), "unapproved or stale predictions")
    rows = {}
    d.require(native.connect(), "geometry acceleration unavailable")
    for key, frames, camera in samples():
        observed = pack["rows"][key]
        shape = observed["refine"]
        if "dims" not in shape:
            rows[key] = dict(reason=shape["reason"])
            continue
        data = roof(frames, camera, shape, observed["trace"]["floor"])
        rows[key] = data
        groups = data.get("halves", [])
        print(key[:6], data.get("proof"), "H", round(shape["dims"][2], 1),
              "base range", np.round([min(data["base_mm"]), max(data["base_mm"])], 1),
              data.get("reason", ""),
              [(s["points"], s["cells"], np.round(s.get("cell_height_mm", []), 1).tolist())
               for s in groups])
    d.require(rows.keys() == pack["rows"].keys() and pack["source"] == source(),
              "mixed sources or missing groups")
    d.save("precision_evidence", dict(type="development_roof_diagnostic",
           predictions=sha256(d.path(name).read_bytes()).hexdigest(), rows=rows,
           source=sha256(Path(__file__).read_bytes()).hexdigest(), development_only=True,
           board=False, blind=False, accuracy_verified=False))


if __name__ == "__main__":
    parser = ArgumentParser()
    parser.add_argument("name")
    main(parser.parse_args().name)
