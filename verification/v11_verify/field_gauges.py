"""Stress the real estimator under two alternative checkerboard hypotheses.

A near upright checker alone cannot identify a stereo zero error separately
from a metric scale error. Both hypotheses are diagnostics. The bound
camera, hardware grid, Q6 pixels and all ruler records stay immutable.
"""
import argparse
from collections import defaultdict
from dev_pixels import Path, get, store, sha, stamp, np, cv2, require
from field_registration import bursts, current, field, m
from field_receipts import session, local
from field_predict import versions, record, select, data_hash, wall, lid

CONDITIONS = ("bound", "similarity", "offset")


def hypothesize(cam, rows, pitch):
    """Weight each image region equally. Use the longer horizontal grid span.

    At near-constant board depth, transverse length is inversely proportional
    to effective disparity. The *same* pitch observation can be explained by
    a shift in d_cx or by a proportional change in B.
    """
    require(np.isfinite(pitch) and pitch > 0., "invalid pitch")
    fb = cam["fx"]*cam["baseline_mm"]
    buckets = defaultdict(list)
    for region, pitch_x, z in rows:
        require(region in {"left", "center", "right"} and np.isfinite([pitch_x, z]).all()
                and z > 0. and abs(pitch_x/pitch-1.) < .05, "invalid pitch observation")
        buckets[region].append([pitch/pitch_x, fb/z*(pitch_x/pitch-1.)])
    require(len(buckets) == 3 and min(map(len, buckets.values())) >= 3, "limited spatial support")
    centers = {k: np.median(v, axis=0) for k, v in sorted(buckets.items())}
    scale, bias = np.median(list(centers.values()), axis=0)
    variants = dict(bound=dict(cam),
                    similarity=dict(cam, baseline_mm=cam["baseline_mm"]*float(scale)),
                    offset=dict(cam, d_cx=cam["d_cx"]-float(bias)))
    evidence = dict(pitch_mm=pitch, scale=float(scale), add_px=float(bias),
                    counts={k: len(v) for k, v in buckets.items()},
                    region_medians={k: v.tolist() for k, v in centers.items()})
    return variants, evidence


def checkerboards(directory):
    _, geom, _ = current()
    _, cal = field.manifest()
    rows, sources, ids = [], {}, set()
    for p in sorted(local(directory/"alignment").glob("*.json")):
        c = get(local(p))
        sources[p.name] = sha(p)
        require(c["fit"] == cal["fit_sha256"] and c["wire"] == geom.wire.calib_id
                and c["declared_pitch_mm"] == 24, "other grid")
        for r in c["rows"]:
            require(r["frame"] not in ids and r["hardware"]["status"] == r["status"] == "OK",
                    "unusable grid record")
            ids.add(r["frame"])
            z = r["hardware"]
            rows.append((r["region"], z["pitch_x_mm"], z["median_z_mm"]))
    models, info = hypothesize(m.camera(geom), rows, 24.)
    return models, dict(info, sources=sources)


def predict(folder, blank_folder):
    cv2.setNumThreads(1)
    base, other = session(folder), session(blank_folder)
    cams, proof = checkerboards(other)
    print(proof, flush=True)
    before = versions()
    source = sha(Path(__file__))
    refs = [r for p in (other, base) for r in bursts(p, "empty_ref")]
    rows = {}
    prepared = {a: {k: wall.Background(frames, cam) for k, frames, _ in refs}
                for a, cam in cams.items()}

    def one(key, frames, actual):
        require(actual == cams["bound"] and key not in rows, "missing or mixed inputs")
        digest = data_hash(frames)
        require(not any(v["sensor_sha256"] == digest for v in rows.values()), "duplicate frame batch")
        result = dict(sensor_sha256=digest)
        for tag, cam in cams.items():
            backgrounds = [v for k, v in prepared[tag].items() if k != key]
            pair = record(lambda: wall.solve(frames, cam, backgrounds))
            top = record(lambda: lid.solve(frames, cam))
            result[tag] = dict(select(pair, top), wall=pair, lid=top)
        require(data_hash(frames) == digest, "changed burst")
        rows[key] = result
        print(key[:8], *[result[c].get("method", "-") for c in CONDITIONS], flush=True)

    for batch in refs:
        one(*batch)
    for batch in bursts(base, "dev_tune"):
        one(*batch)
    require(checkerboards(other) == (cams, proof) and before == versions()
            and sha(Path(__file__)) == source, "changed source")
    path = local(base/"diagnostics"/("field_gauges_"+stamp()+".json"))
    digest = store(path, dict(versions=before, runner=source, methods=CONDITIONS, rows=rows,
                              blanks=sorted(r[0] for r in refs), cameras=cams, checkerboard=proof,
                              development_only=True, accuracy_verified=False, blind_opened=False))
    store(local(path.with_suffix(".seal.json")), dict(sha256=digest, methods=CONDITIONS))
    print(path.name, digest)


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("folder")
    cli.add_argument("blank_folder")
    predict(**vars(cli.parse_args()))
