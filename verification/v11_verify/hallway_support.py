"""Compare existing support fits with two disjoint time halves on accepted groups."""
import argparse
from hallway_replay import groups,RESULTS,Path,sha,m,np,cv2
from dev_pixels import stamp,store
from geometry_v11 import field_support as fs,upright,panels
from collections import Counter
import silhouette_seed_v10 as seed


def evaluate(frames,cam,probe=False):
    baseline=[]
    for frame in frames:
        try:
            (n,h,_,_),sd,k=seed.support(frame["disp_q"],frame["conf"],cam)
            baseline.append(dict(height_mm=float(h),down_deg=float(np.rad2deg(np.arcsin(-n[2]))),
                                 selected=int(k),sigma_px=float(sd)))
        except m.NUMERIC as err:baseline.append(dict(reason=str(err)[:90]))
    row=dict(baseline=baseline,accuracy_verified=False)
    try:
        (n,h,_,v),noise,result=fs.estimate(frames,cam)
        row["temporal"]=result
    except m.NUMERIC as err:
        row["temporal"]=dict(reason=str(err)[:90])
        return row
    if probe:
        # This solver uses the lateral-first frame. Rebuild the basis only.
        desk=((n,h,panels.tangent(n),v),noise)
        row["downstream"]={}
        for source in upright.SOURCES:
            try:
                result=upright.run(m.planes(frames[-1]),cam,source,"ridge",desk=desk)
                box=result["box"]
                r={k:box[k] for k in ("rig_range_mm","dims","volume_cm3")}
            except m.NUMERIC as err:r=dict(reason=str(err)[:90])
            row["downstream"][source]=r
    return row


def main(session,probe):
    cv2.setNumThreads(1)
    rows=[]
    for key,frames,cam in groups(session):
        row=dict(group=key,**evaluate(frames,cam,probe))
        rows.append(row)
        v=row["temporal"]
        print(key[:12],sum("reason" not in b for b in row["baseline"]),
              v.get("reason") or (round(v["height_mm"],1),round(v["down_deg"],2)),
              row.get("downstream",""),flush=True)
    path=RESULTS/session/"diagnostics"/("support_"+stamp()+".json")
    digest=store(path,dict(development_only=True,group_count=len(rows),
          old_failures=Counter(k["reason"] for a in rows for k in a["baseline"] if "reason" in k),
          temporal_count=sum("reason" not in a["temporal"] for a in rows),
          accuracy_verified=False,rows=rows,code={p.name:sha(p) for p in (
              Path(__file__),Path(fs.__file__),Path(seed.__file__),Path(upright.__file__))}))
    print(path.name,digest)


if __name__=="__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session")
    parser.add_argument("--probe",action="store_true")
    main(**vars(parser.parse_args()))
