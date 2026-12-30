"""One immutable fit-only input, 26 deterministic delete-one calibrations."""
from hashlib import sha256
import json
from limits import start, room

if __name__ == "__main__":
    start()

import calibration_envelope as source
from ipad_fit_v10 import fit
from disparity import camera, cv2, evaluate, grid, need, np, slope

# Same training calibration and deployed VGA node order as grid_replay.
FIT = "5362d60a841cd2634ab592927bb4df616387697732d25e995c214cc5058dcf01"
GRID = "de11f9d8e58bc74c124f582e7d95cc528e060aebf8681fda652e60bc16f29695"


def span(a):
    return [float(np.min(a)), float(np.max(a))]


def statistics(samples):
    med = np.array([np.median(v) for v in samples])
    return dict(median=float(np.median(med)), pose_range=span(med),
                positive=int((med > 0.).sum()), negative=int((med < 0.).sum()),
                absolute_pose_median=float(np.median(abs(med))),
                absolute_corner_p95=float(np.percentile(abs(np.concatenate(samples)), 95)))


def summarize(rows, masks):
    out = dict(left_rms_max=max(r["rms"] for r in rows),
               near_tie_max_d_px=max(r["gap"] for r in rows),
               pose_z_mm=span([np.median(r["z"]) for r in rows]),
               point_z_mm=span([r["z"] for r in rows]))
    for i, key in enumerate(("optical", "q4")):
        chosen = masks if i else [np.ones(54, bool) for _ in rows]
        data = [(r, m) for r, m in zip(rows, chosen, strict=True) if np.any(m)]
        need(len(data) >= 6, "insufficient_observations")
        dx = [r["error"][i, m, 0] for r, m in data]
        dy = [r["error"][i, m, 1] for r, m in data]
        d = [r["expected"][m] for r, m in data]
        z_error = [-100.*e/(q+e) for q, e in zip(d, dx, strict=True)]
        x, y = [np.array([np.median(v) for v in group]) for group in (d, dx)]
        block = dict(poses=len(data), corners=sum(map(len, dx)), median_d_span_px=span(x),
                     signed_d_px=statistics(dx), signed_y_px=statistics(dy),
                     apparent_z_pct=statistics(z_error), slope=slope(x, y),
                     slope_with_xy=slope(x, y, [r["position"] for r, _ in data]))
        if i:
            block["q4_minus_optical_d_px"] = statistics([
                r["error"][1, m, 0]-r["error"][0, m, 0] for r, m in data])
        out[key] = block
    return out


def training():
    need(source.DIGEST == FIT and cv2.getNumThreads() == 1, "wrong_source")
    installed, pairs, board = source.load()  # sole data access
    ids = installed["fit_ids"]
    need(ids == [i for i in range(1, 33) if i % 5] and len(pairs) == 26
         and installed["square_mm"] == 18. and installed["saved_photos"] == 0
         and installed["mono_model"] == "pinhole_k1_k2_p1_p2", "fit_protocol_changed")
    need(np.all((pairs >= 0.) & (pairs < [640., 480.]))
         and np.all(pairs[:, :, 8, 0] > pairs[:, :, 0, 0])
         and np.all(pairs[:, :, 45, 1] > pairs[:, :, 0, 1]), "corner_order")
    pairs.flags.writeable = board.flags.writeable = False
    views = [(n, *(np.ascontiguousarray(x, "f").reshape(54, 1, 2) for x in pair))
             for n, pair in zip(ids, pairs, strict=True)]
    return installed, pairs, board, views


def run():
    room()
    installed, pairs, board, views = training()
    c = camera(installed)
    nodes = grid(c)
    need(sha256(nodes.tobytes()).hexdigest() == GRID, "unexpected_registered_grid")
    # Refit all 26 once to identify runner drift before taking differences.
    pitch = installed["square_mm"]
    replay = camera(fit(views, pitch))
    need(all(np.allclose(c[k], replay[k], rtol=1.e-6, atol=1.e-6) for k in c),
         "full_refit_differs")
    known, held, focal, baseline = [], [], [], []
    for i, pair in enumerate(pairs):
        room()
        others = views[:i] + views[i+1:]
        new = fit(others, pitch)  # independent fresh intrinsics and extrinsics
        need(new["train"] == 25 and new["fit_ids"] == [v[0] for v in others]
             and views[i][0] not in new["fit_ids"], "overlap")
        candidate = camera(new)
        known.append(evaluate(board, pair, c, nodes))
        held.append(evaluate(board, pair, candidate, grid(candidate)))
        focal.append(new["fx"])
        baseline.append(new["baseline_mm"])
    masks = [a["q4_mask"] & b["q4_mask"] for a, b in zip(known, held, strict=True)]
    report = dict(train_only=True, opencv=cv2.__version__, numpy=np.__version__, grid=GRID,
                  fit=FIT, nominal_pitch_mm=pitch, raw_y_max=pairs[..., 1].max(axis=(0, 2)).tolist(),
                  refit_focal_span=span(focal), refit_baseline_span=span(baseline),
                  common_q4_full_poses=sum(int(m.all()) for m in masks),
                  deployed=summarize(known, masks), leave_one=summarize(held, masks),
                  paired_optical_delta_d_px=statistics([b["error"][0, :, 0] - a["error"][0, :, 0]
                                                       for a, b in zip(known, held, strict=True)]))
    report["peak_mib"] = room()
    return report


if __name__ == "__main__":
    def rounded(x):
        if isinstance(x, dict):
            return {k: rounded(v) for k, v in x.items()}
        if isinstance(x, list):
            return [rounded(v) for v in x]
        return round(x, 7) if isinstance(x, float) else x
    print(json.dumps(rounded(run()), ensure_ascii=True, allow_nan=False, sort_keys=True))
