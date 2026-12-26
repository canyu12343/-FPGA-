"""Post-seal comparison. No labels or adjustments are supplied to the workstation."""
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import dev_roll as d
from dev_roll import np


def compare(halves, truth, elevation=None):
    """Given planar normals facing into a rectangular box, the centre must lie
    half a dimension further along each axis. Use the smaller horizontal side
    on both axes to avoid any reliance on predicting which face was selected.
    Compare two disjoint halves. Noise can still bias both identically.
    """
    use=[]
    audits=[]
    for a,b in zip(*halves,strict=True):
        k=a["face"]
        d.require(k==b["face"] and k in (0,1,2),"wrong face correspondence")
        if "reason" in a or "reason" in b:
            audits.append(dict(face=k,reason="insufficient_support"))
            continue
        swing=float(np.rad2deg(np.arccos(np.clip(np.dot(a["axis"],b["axis"]),-1.,1.))))
        angle=max(swing,a["orthogonal_correction_deg"],b["orthogonal_correction_deg"])
        if angle>3.:
            audits.append(dict(face=k,reason="suggests_tilt_or_noise",degrees=angle))
            continue
        # At exact measurements this is a necessary geometric inequality.
        # On experimental data Q25 is only a conservative diagnostic.
        length=truth[2] if k==0 else min(truth[:2])
        projection=min(v["distance_mm"][0] for v in (a,b))+.5*length
        audits.append(dict(face=k, assumption_mm=length, degrees=angle, projected_min_mm=projection))
        use.append(max(0.,projection))
    if not use:
        return dict(audit=audits,reason="no_stable_pair")
    if elevation is not None:
        d.require(len(use)<=2 and all(v["face"] for v in audits),"wrong support axes")
        # With two walls one of the two dimensions is L. Giving the longer
        # dimension to the smaller projection minimizes the range.
        if len(use)==2:
            use[np.argmin(use)]+=.5*abs(truth[0]-truth[1])
        use.append(abs(elevation-.5*truth[2]))
    minimum=float(np.linalg.norm(use))
    return dict(audit=audits,axes=len(use),min_mm=minimum,delta_mm=minimum-truth[4])


def run(observations,scores):
    faces,s=d.read(observations),d.read(scores)
    d.require(faces["type"]=="face_plane_check" and s["type"]=="precision_development_score"
              and s["source"]==faces["prediction"] and len(s["rows"])==27
              and all(v["development_only"] and not v["board"] and not v["blind"]
                      and not v["accuracy_verified"] for v in (s,faces)) and
              set(faces["rows"])=={t["source"] for t in s["rows"]},"incompatible checks")
    rows={}
    for i,r in enumerate(s["rows"]):
        if r["role"]!="measured":
            continue
        entry=faces["rows"][r["source"]]
        check=dict(reason="no_estimate")
        if "halves" in entry and "truth" in r["refine"]:
            check=compare(entry["halves"],r["refine"]["truth"])
            if "upright" in entry:
                check["standing"]=compare(entry["upright"],r["refine"]["truth"],entry["elevation_mm"])
        rows[r["source"]]=check
        def delta(rule):
            return round(rule["delta_mm"],2) if "delta_mm" in rule else "--"
        print(i,r["tier"],"projection minus reference (mm), free/upright",delta(check),
              delta(check.get("standing",{})))
    d.require(len(rows)==10,"incomplete record")
    d.save("face_range_scores",dict(type="post_seal_face_check",rows=rows,
           development_only=True,blind=False,board=False,accuracy_verified=False,
           code=sha256(Path(__file__).read_bytes()).hexdigest(),
           evidence=sha256(d.path(observations).read_bytes()).hexdigest(),
           grade=sha256(d.path(scores).read_bytes()).hexdigest()))


if __name__=="__main__":
    p=ArgumentParser()
    p.add_argument("observations")
    p.add_argument("scores")
    run(**vars(p.parse_args()))
